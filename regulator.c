#ifndef F_CPU
#define F_CPU 1000000UL /* Internal RC oscillator 8 MHz / 8 (CKDIV8) */
#endif

#include <avr/io.h>
#include <avr/sleep.h>
#include <avr/power.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <avr/interrupt.h>
#include <stdint.h>

/*
 * Hardware calibration constants.
 * Measure actual VCC, D3 forward voltage drop, and divider resistors
 * (R5/R6 on the schematic) with a multimeter under load for best accuracy.
 */
#define REF_VOLTAGE      5.0   /* Actual VCC in Volts (U1 LM7805 output) */
#define DIODE_DROP       0.65  /* Forward voltage drop across D3 (1N4007) at ~8 mA (V) */
#define R1               15.0  /* Upper divider resistor R5 (kOhm, VDD -> ADC2) */
#define R2               3.3   /* Lower divider resistor R6 (kOhm, ADC2 -> GND) */

/*
 * 12 V AGM / Gel battery charging thresholds (nominal 20-25 C).
 * 14.2 V is safe for both AGM and Gel; adjust to 14.4 V if battery datasheet allows.
 */
#define V_ABSORPTION     14.2  /* Absorption regulation target (V) */
#define V_ABSORB_HOLD    14.0  /* Minimum voltage to count absorption time (V) */
#define V_FLOAT          13.6  /* Float regulation target (V) */
#define V_REBULK         12.7  /* Return to Bulk if below this for REBULK_DELAY_SEC (V) */
#define V_EMERGENCY      15.0  /* Immediate 100% dump load override (V) */

/* Convert battery terminal voltage (before D3) to rounded 10-bit ADC count (0..1023) */
#define VOLTAGE_TO_ADC(v) \
	((uint16_t)((((v) - DIODE_DROP) * R2 / (R1 + R2)) * (1024.0 / REF_VOLTAGE) + 0.5))

#define ADC_ABSORPTION   VOLTAGE_TO_ADC(V_ABSORPTION)
#define ADC_ABSORB_HOLD  VOLTAGE_TO_ADC(V_ABSORB_HOLD)
#define ADC_FLOAT        VOLTAGE_TO_ADC(V_FLOAT)
#define ADC_REBULK       VOLTAGE_TO_ADC(V_REBULK)
#define ADC_EMERGENCY    VOLTAGE_TO_ADC(V_EMERGENCY)

/*
 * Timing constants:
 * Timer0 Phase-Correct PWM, prescaler /8 -> f_PWM = 1 MHz / (8 * 510) = 245.1 Hz
 * Timer0 overflow period = 4.08 ms; control loop runs every 16 overflows = 65.28 ms (~15.3 Hz).
 */
#define PWM_OVFS_PER_TICK      16U
#define TICKS_PER_SEC          15U    /* 15 * 65.28 ms = 0.98 s */
#define ABSORPTION_ENTRY_SEC   5U     /* Sustained time near absorption before entering Absorption */
#define ABSORPTION_TIME_SEC    3600U  /* 1 hour absorption stage */
#define REBULK_DELAY_SEC       60U    /* 60 s below V_REBULK to restart Bulk */

enum charge_stage {
	CHARGE_BULK,
	CHARGE_ABSORPTION,
	CHARGE_FLOAT
};

static volatile uint8_t control_tick = 0;

ISR(TIMER0_OVF_vect)
{
	static uint8_t ovf_count = 0;

	if (++ovf_count >= PWM_OVFS_PER_TICK) {
		ovf_count = 0;
		control_tick = 1;
	}
}

static inline void led_on(void)
{
	PORTB |= _BV(PB1);
}

static inline void led_off(void)
{
	PORTB &= (uint8_t)~_BV(PB1);
}

static void init_io_and_timer(void)
{
	/*
	 * PB0 (OC0A): output, MOSFET gate (active HIGH, start OFF)
	 * PB1:        output, status LED D2 (active HIGH, start OFF)
	 * PB2, PB3:   unused inputs with internal pull-ups to reduce power
	 * PB4 (ADC2): analog input, no pull-up, digital input buffer disabled
	 * PB5 (RST):  reset pin
	 */
	PORTB = _BV(PB2) | _BV(PB3) | _BV(PB5);
	DDRB = _BV(PB0) | _BV(PB1);
	DIDR0 = _BV(ADC2D);

	/*
	 * Timer0: Phase-Correct PWM (WGM00), non-inverting on OC0A (COM0A1).
	 * In Phase-Correct PWM, OCR0A = 0 is true 0% (continuously LOW) and
	 * OCR0A = 255 is true 100% (continuously HIGH) with no glitch pulses.
	 * Prescaler /8 -> 245.1 Hz PWM, overflow interrupt at BOTTOM every 4.08 ms.
	 */
	OCR0A = 0;
	TCCR0A = _BV(COM0A1) | _BV(WGM00);
	TCCR0B = _BV(CS01);
	TIMSK = _BV(TOIE0);
}

static void init_adc(void)
{
	/* VCC reference (REFS2:0 = 000), right-adjusted 10-bit result (ADLAR = 0), channel ADC2 (PB4) */
	ADMUX = _BV(MUX1);
	ADCSRA = 0;
}

static uint16_t read_adc_sum16(void)
{
	uint16_t sum = 0;

	/* Enable ADC with /8 prescaler: 1 MHz / 8 = 125 kHz (within 50-200 kHz datasheet spec) */
	ADCSRA = _BV(ADEN) | _BV(ADPS1) | _BV(ADPS0);

	/* Discard first conversion after enabling ADC */
	ADCSRA |= _BV(ADSC);
	while (ADCSRA & _BV(ADSC)) {
	}
	(void)ADC;

	/*
	 * Take 16 samples spaced across ~1 full 245 Hz PWM period (4.08 ms)
	 * to average out PWM switching ripple (104 us conv + 150 us ~= 254 us * 16 = 4.06 ms).
	 */
	for (uint8_t i = 0; i < 16U; i++) {
		ADCSRA |= _BV(ADSC);
		while (ADCSRA & _BV(ADSC)) {
		}
		sum += ADC;
		_delay_us(150);
	}

	/* Disable ADC between measurements to save power during sleep */
	ADCSRA = 0;

	return sum;
}

static void update_led(enum charge_stage stage, uint8_t emergency, uint8_t tick_counter, uint8_t *reset_blink_ticks)
{
	/* Non-blocking reset blink: 5 fast flashes while regulation is already active */
	if (*reset_blink_ticks > 0U) {
		(*reset_blink_ticks)--;
		if (*reset_blink_ticks & 0x02U) {
			led_on();
		} else {
			led_off();
		}
		return;
	}

	if (emergency) {
		led_on();
		return;
	}

	switch (stage) {
		case CHARGE_BULK:
			/* Slow heartbeat (~1 s ON / ~1 s OFF) */
			if (tick_counter & 0x10U) {
				led_on();
			} else {
				led_off();
			}
			break;

		case CHARGE_ABSORPTION:
			/* Fast blink (~0.26 s ON / ~0.26 s OFF) */
			if (tick_counter & 0x04U) {
				led_on();
			} else {
				led_off();
			}
			break;

		case CHARGE_FLOAT:
			/* Brief pulse every ~2 s */
			if ((tick_counter & 0x1FU) < 2U) {
				led_on();
			} else {
				led_off();
			}
			break;
	}
}

int main(void)
{
	enum charge_stage stage = CHARGE_BULK;
	uint8_t pwm_duty = 0;
	uint8_t tick_counter = 0;
	uint8_t subsec_ticks = 0;
	uint8_t entry_sec = 0;
	uint8_t rebulk_sec = 0;
	uint16_t absorb_sec = 0;
	uint8_t reset_blink_ticks = 20U; /* 5 flashes (4 ticks per flash ~= 1.3 s) */
	uint8_t filter_initialized = 0;
	uint16_t filt_sum = 0;

	/* Clear reset flags (including WDRF) and enable 1 s watchdog */
	MCUSR = 0;
	wdt_enable(WDTO_1S);

	power_all_disable();
	power_adc_enable();
	power_timer0_enable();

	init_io_and_timer();
	init_adc();
	set_sleep_mode(SLEEP_MODE_IDLE);

	sei();

	while (1) {
		/* Race-free sleep until next 65.28 ms control tick */
		cli();
		while (!control_tick) {
			sleep_enable();
			sei();
			sleep_cpu();
			sleep_disable();
			cli();
		}
		control_tick = 0;
		sei();

		wdt_reset();

		/* Measure 16-sample average across one PWM cycle and apply IIR low-pass filter */
		uint16_t adc_sum = read_adc_sum16();
		uint16_t adc_raw = (uint16_t)((adc_sum + 8U) >> 4);

		if (!filter_initialized) {
			filt_sum = adc_sum;
			filter_initialized = 1;
		} else {
			/* 16 * 1023 * 4 + 2 = 65474 <= 65535 (fits safely in uint16_t) */
			filt_sum = (uint16_t)((filt_sum * 3U + adc_sum + 2U) >> 2);
		}
		uint16_t adc_filt = (uint16_t)((filt_sum + 8U) >> 4);

		/* Update 1-second stage timers */
		subsec_ticks++;
		if (subsec_ticks >= TICKS_PER_SEC) {
			subsec_ticks = 0;

			switch (stage) {
				case CHARGE_BULK:
					if (adc_filt >= ADC_ABSORB_HOLD) {
						if (++entry_sec >= ABSORPTION_ENTRY_SEC) {
							stage = CHARGE_ABSORPTION;
							absorb_sec = 0;
							entry_sec = 0;
							rebulk_sec = 0;
						}
					} else {
						entry_sec = 0;
					}
					break;

				case CHARGE_ABSORPTION:
					if (adc_filt >= ADC_ABSORB_HOLD) {
						rebulk_sec = 0;
						if (++absorb_sec >= ABSORPTION_TIME_SEC) {
							stage = CHARGE_FLOAT;
							rebulk_sec = 0;
						}
					} else if (adc_filt < ADC_REBULK) {
						if (++rebulk_sec >= REBULK_DELAY_SEC) {
							stage = CHARGE_BULK;
							absorb_sec = 0;
							rebulk_sec = 0;
						}
					} else {
						rebulk_sec = 0;
					}
					break;

				case CHARGE_FLOAT:
					if (adc_filt < ADC_REBULK) {
						if (++rebulk_sec >= REBULK_DELAY_SEC) {
							stage = CHARGE_BULK;
							absorb_sec = 0;
							rebulk_sec = 0;
						}
					} else {
						rebulk_sec = 0;
					}
					break;
			}
		}

		/* Select target voltage for current charging stage */
		uint16_t target_adc = (stage == CHARGE_FLOAT) ? ADC_FLOAT : ADC_ABSORPTION;

		/* Emergency overvoltage check uses unfiltered reading for fast gust response */
		uint8_t emergency = (adc_raw >= ADC_EMERGENCY);
		if (emergency) {
			pwm_duty = 255U;
		} else {
			/*
			 * Incremental integral PWM controller with +/-1 LSB (+/-27 mV) deadband.
			 * Naturally anti-windup and monotonically stable against battery ESR.
			 */
			int16_t err = (int16_t)adc_filt - (int16_t)target_adc;
			if (err > 1 || err < -1) {
				int16_t next = (int16_t)pwm_duty + err;
				if (next < 0) {
					next = 0;
				} else if (next > 255) {
					next = 255;
				}
				pwm_duty = (uint8_t)next;
			}
		}

		OCR0A = pwm_duty;

		tick_counter++;
		update_led(stage, emergency, tick_counter, &reset_blink_ticks);
	}

	return 0;
}
