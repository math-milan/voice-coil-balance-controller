/*
 * pwm_config.h
 *
 * H-Bruecke (TIM1, Center-Aligned) und ADC-Triggerpunkte.
 * 1 Timer-Tick = 1 / 72 MHz = 13,889 ns.
 */
#ifndef PWM_CONFIG_H_
#define PWM_CONFIG_H_

/* TIM1-Periode (Center-Aligned, 10 kHz): Duty-Werte beziehen sich auf PWM_ARR. */
#define PWM_ARR               3600u

/* Grenzen des Compare-Werts (Set_HalfBridgeX_Duty begrenzt auf PWM_CCR_MAX;
 * PWM_CCR_MIN wird derzeit nicht verwendet). */
#define PWM_CCR_MIN            100u
#define PWM_CCR_MAX           2800u

/* Totzeit: 22 Timer-Ticks * 13,889 ns = 305,6 ns */
#define PWM_DEADTIME_REG        22u

/* Trigger-Positionen in TIM1-Ticks; ARR = 3600 = Spitze */
#define ADC_SAMPLE_TICKS       333u  /* 55,5 ADC-Takte = 4,625 us */
#define ADC_LATENCY_TICKS       14u  /* Schaetzwert, per Edge-Scan kalibrieren */
#define SHUNT_LEAD_TICKS      (ADC_SAMPLE_TICKS + ADC_LATENCY_TICKS)
#define CCR4_SHUNT_TRIGGER    (PWM_ARR - SHUNT_LEAD_TICKS)   /* PWM2: steigende Flanke beim Hochzaehlen */
#define CCR3_REG_TRIGGER      (PWM_ARR - 125u)               /* PWM1: steigende Flanke beim Herunterzaehlen */

#if PWM_CCR_MAX >= PWM_ARR
#error "PWM_CCR_MAX must be below PWM_ARR"
#endif
#if PWM_CCR_MIN >= PWM_CCR_MAX
#error "PWM_CCR_MIN must be below PWM_CCR_MAX"
#endif

#endif /* PWM_CONFIG_H_ */
