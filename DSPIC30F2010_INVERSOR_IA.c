//=============================================================================
// Inversor puente H - modulacion SPWM UNIPOLAR (3 niveles) - dsPIC30F2010
// Referencia: documento "Diseno, simulacion e implementacion de un inversor
// monofasico", seccion 3.3 (Figura 7 y Tabla 2).
//
// Las dos ramas comparten la misma portadora triangular (PWM centro-alineado),
// pero reciben referencias de control opuestas (desfase de 180 grados):
//   Rama izquierda (PWM1H/PWM1L): referencia +Vsen -> PDC1 = PTPER + mod
//   Rama derecha   (PWM2H/PWM2L): referencia -Vsen -> PDC2 = PTPER + mod_b
// donde mod_b = -mod. Cada rama es un par complementario con tiempo muerto.
//
// Estados de conmutacion (Tabla 2):
//   S1 S2 S3 S4 | V_AB
//    1  0  1  0 | +Vdc   (rama A arriba, rama B abajo)
//    0  1  0  1 | -Vdc   (rama A abajo, rama B arriba)
//    1  1  0  0 |  0     (ambos interruptores superiores)
//    0  0  1  1 |  0     (ambos interruptores inferiores)
// Con ello V_AB solo toma +Vdc, 0 y -Vdc y los armonicos principales de la
// tension de salida aparecen al doble de la frecuencia de conmutacion (2*ftri).
//
// PWM centro-alineado a ~20 kHz con tiempo muerto en cada rama.
// Cristal 10 MHz + PLL8 = Fosc 80 MHz, Fcy 20 MHz.
//=============================================================================
#include <30F2010.h>
#device ADC=10
#fuses XT_PLL8
#fuses NOWDT
#fuses PROTECT
#fuses BROWNOUT
#fuses PUT4
#fuses NOWRT
#fuses NODEBUG
#fuses noMCLR

#use delay(crystal=10mhz, clock=80mhz)

// Registros del modulo Motor Control PWM
#word PTCON   = 0x01C0
#word PTPER   = 0x01C4
#word PWMCON1 = 0x01C8
#word PWMCON2 = 0x01CA
#word DTCON1  = 0x01CC
#word FLTACON = 0x01D0
#word OVDCON  = 0x01D4
#word PDC1    = 0x01D6
#word PDC2    = 0x01D8
#word PDC3    = 0x01DA

#define FOSC_HZ            80000000UL
#define FCY_HZ             (FOSC_HZ / 4UL)
#define PWM_PERIOD         499
#define FREQ_MIN_MHZ       5000
#define FREQ_MAX_MHZ       60000
#define AMP_MIN_Q15        3277
#define AMP_MAX_Q15        29490
#define PWM_DEADTIME       40
#define ADC_AVERAGE_SAMPLES 4

#define PHASE_STEP_int     214UL
#define PHASE_STEP_NUM     64099UL
#define PHASE_STEP_DEN     100000UL
#define PHASE_STEP_MIN     (FREQ_MIN_MHZ * PHASE_STEP_int + \
                            (FREQ_MIN_MHZ*PHASE_STEP_NUM+(PHASE_STEP_DEN/2UL))/PHASE_STEP_DEN)

#define SINE_MIDPOINT      32768
#define SINE_TABLE_BITS    7
#define SINE_INDEX_SHIFT   (8 - SINE_TABLE_BITS)
#define DUTY_GAIN_MIN      ((((unsigned int32)AMP_MIN_Q15 * PWM_PERIOD) + 8192UL) / 16384UL)
// Maxima desviacion de PDC respecto al 50%: mod_max = (AMP_MAX_Q15/32768)*PWM_PERIOD
#define MOD_MAX_COUNTS     (((AMP_MAX_Q15 * 1UL * PWM_PERIOD) + 16384UL) / 32768UL)

#if (PWM_PERIOD < 1) || (PWM_PERIOD > 0x7FFF)
   #error "PWM_PERIOD fuera de rango(1..32767)"
#endif
#if (MOD_MAX_COUNTS >= PWM_PERIOD)
   #error "AMP_MAX_Q15 excede el rango de modulacion lineal del PWM"
#endif
#if (PWM_DEADTIME < 0) || (PWM_DEADTIME > 63)
   #error "PWM_DEADTIME debe caber en 6 bits"
#endif
#if (FREQ_MAX_MHZ <= FREQ_MIN_MHZ)
   #error "FREQ_MAX_MHZ debe ser mayor que FREQ_MIN_MHZ"
#endif
#if (AMP_MIN_Q15 < 0) || (AMP_MAX_Q15 > 32767) || (AMP_MAX_Q15 <= AMP_MIN_Q15)
   #error "Rango de amplitud Q15 invalido"
#endif
#if (ADC_AVERAGE_SAMPLES < 1) || (ADC_AVERAGE_SAMPLES > 64)
   #error "ADC_AVERAGE_SAMPLES debe estar entre 1 y 64"
#endif

#define DTCON1_VALUE       ((((unsigned int16)PWM_DEADTIME & 0x003F) << 8) | \
                            ((unsigned int16)PWM_DEADTIME & 0x003F))

// Tabla de senos de 128 puntos, formato desplazado binario
const unsigned int16 sine_table_128[128] =
{
   32768,34376,35980,37576,39161,40730,42280,43807,
   45307,46778,48214,49614,50972,52287,53555,54773,
   55938,57047,58097,59087,60013,60873,61666,62389,
   63041,63620,64124,64553,64905,65180,65377,65496,
   65535,65496,65377,65180,64905,64553,64124,63620,
   63041,62389,61666,60873,60013,59087,58097,57047,
   55938,54773,53555,52287,50972,49614,48214,46778,
   45307,43807,42280,40730,39161,37576,35980,34376,
   32768,31160,29556,27960,26375,24806,23256,21729,
   20229,18758,17322,15922,14564,13249,11981,10763,
   9598,8489,7439,6449,5523,4663,3870,3147,
   2495,1916,1412,983,631,356,159,40,
   1,40,159,356,631,983,1412,1916,
   2495,3147,3870,4663,5523,6449,7439,8489,
   9598,10763,11981,13249,14564,15922,17322,18758,
   20229,21729,23256,24806,26375,27960,29556,31160
};

typedef union
{
   unsigned int32 value;
   unsigned int8 bytes[4];
} phase_union_t;

// Acumulador de fase unico (Q0.32): genera la senal moduladora Vsen.
volatile phase_union_t phase_acc;
volatile unsigned int32 phase_step = PHASE_STEP_MIN;
// Ganancia de modulacion: mod = (Vsen_Q15 * mod_gain_q16) >> 16
volatile unsigned int16 mod_gain_q16 = (unsigned int16)DUTY_GAIN_MIN;

//=============================================================================
// ISR PWM: una vez por periodo, a ~20 kHz
// Modulacion unipolar (seccion 3.3 del documento):
//   - una sola portadora triangular compartida por las dos ramas;
//   - la rama izquierda compara +Vsen contra la portadora;
//   - la rama derecha compara -Vsen (180 grados) contra la misma portadora.
// Cada rama se controla de forma independiente con su propio PDC y su propio
// par complementario PWMxH/PWMxL. La diferencia entre ramas produce V_AB de
// tres niveles (+Vdc, 0, -Vdc) y frecuencia de rizo 2*ftri.
//=============================================================================
#int_PWM1
void PWM_ISR()
{
   unsigned int8 idx;
   signed int16 s;
   signed int16 mod_a;
   signed int16 mod_b;

   // Avance del acumulador de fase y lectura de la tabla senoidal (Q15)
   phase_acc.value += phase_step;
   idx = phase_acc.bytes[3] >> SINE_INDEX_SHIFT;
   s = (signed int16)(sine_table_128[idx] ^ 0x8000);

   // Rama izquierda: moduladora +Vsen
   mod_a = (signed int16)((_mul(s, (signed int16)mod_gain_q16) + 32768) >> 16);

   // Rama derecha: moduladora -Vsen (desfase de 180 grados)
   mod_b = (signed int16)(-mod_a);

   // PDC = PTPER + desviacion: PTPER equivale al 50 % de ciclo de trabajo.
   // Rama izquierda:  PDC1 > PTPER en el semiciclo positivo.
   // Rama derecha:    PDC2 < PTPER en el semiciclo positivo.
   PDC1 = PWM_PERIOD + mod_a;
   PDC2 = PWM_PERIOD + mod_b;
}

void SetupADC()
{
   setup_adc_ports(sAN0 | sAN1);
   setup_adc(ADC_CLOCK_INTERNAL);
}

unsigned int16 ReadAverageADC(unsigned int8 channel)
{
   unsigned int16 sum = 0;
   unsigned int8 i;

   for(i = 0; i < ADC_AVERAGE_SAMPLES; i++)
   {
      set_adc_channel(channel);
      delay_us(20);
      sum += read_adc();
   }

   return((sum+(ADC_AVERAGE_SAMPLES/2))/ADC_AVERAGE_SAMPLES);
}

void ProcessAnalogInputs()
{
   unsigned int16 adc_frequency;
   unsigned int16 adc_amplitude;
   unsigned int32 frequency_mhz;
   unsigned int32 temp;
   unsigned int32 new_step;
   unsigned int16 new_gain;

   adc_frequency = ReadAverageADC(0);
   adc_amplitude = ReadAverageADC(1);

   frequency_mhz = FREQ_MIN_MHZ;
   temp = ((unsigned int32)adc_frequency*(FREQ_MAX_MHZ-FREQ_MIN_MHZ));
   frequency_mhz += temp/1023UL;

   new_step = frequency_mhz*PHASE_STEP_int
            + (frequency_mhz*PHASE_STEP_NUM+(PHASE_STEP_DEN/2UL))/PHASE_STEP_DEN;

   temp = AMP_MIN_Q15;
   temp += ((unsigned int32)adc_amplitude*(AMP_MAX_Q15-AMP_MIN_Q15))/1023UL;

   new_gain = (unsigned int16)(((unsigned int32)temp*(unsigned int32)PWM_PERIOD+8192UL)/16384UL);

   disable_interrupts(int_PWM1);
   phase_step = new_step;
   mod_gain_q16 = new_gain;
   enable_interrupts(int_PWM1);
}

void SetupPWM()
{
   PTCON = 0x0000;

   // Habilita solo las patillas de los pares PWM1 y PWM2 (modo complementario
   // con tiempo muerto). P3 no se usa.
   // Equivalencia con la Tabla 2 del documento:
   //   S1 = PWM1H (rama izquierda, lado alto)   S4 = PWM1L (lado bajo)
   //   S2 = PWM2H (rama derecha, lado alto)     S3 = PWM2L (lado bajo)
   PWMCON1 = 0x0033;
   PWMCON2 = 0x0000;
   DTCON1 = DTCON1_VALUE;
   FLTACON = 0x0000;

   // Habilita salidas P1H/P1L/P2H/P2L; P3 no se usa.
   OVDCON = 0x0F00;
   PTPER = PWM_PERIOD;
   PDC1 = PWM_PERIOD;
   PDC2 = PWM_PERIOD;
   PDC3 = PWM_PERIOD;

   // Condicion inicial simetrica: ambas ramas al 50% => V_AB = 0 V.
   phase_acc.value = 0;

   // Up/down continuo (PWM centro-alineado, portadora compartida)
   PTCON = 0x8002;
}

void main()
{
   SetupADC();
   SetupPWM();
   ProcessAnalogInputs();
   clear_interrupt(int_PWM1);
   enable_interrupts(int_PWM1);
   enable_interrupts(GLOBAL);

   while(TRUE)
   {
      ProcessAnalogInputs();
      delay_ms(5);
   }
}
