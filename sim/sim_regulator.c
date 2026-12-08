/*
 * simavr hardware-in-the-loop testbench for the ATtiny45 Wind Turbine
 * Battery Charge Regulator (build/regulator.elf).
 *
 * Features:
 *   - Runs the exact compiled ATtiny45 firmware at 1 MHz (5.0 V VCC)
 *   - Injects realistic ADC2 (PB4) divider voltages including D3 (1N4007) drop
 *   - Monitors PB0 (OC0A PWM), OCR0A, PB1 (active-HIGH status LED), and WDT
 *   - Includes open-loop verification scenarios and a closed-loop wind/battery/
 *     dump-load physical plant model
 *   - Optional CSV telemetry export and GTKWave VCD waveform capture
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sim_avr.h"
#include "sim_cycle_timers.h"
#include "sim_elf.h"
#include "sim_irq.h"
#include "sim_vcd_file.h"
#include "avr_adc.h"
#include "avr_ioport.h"
#include "avr_timer.h"

/* Hardware constants matching regulator.c & hw/kicad-project/regulator.kicad_sch */
#define MCU_NAME        "attiny45"
#define F_CPU_HZ        1000000U
#define VCC_MV          5000U
#define DIODE_DROP_V    0.65
#define R_TOP_KOHM      15.0
#define R_BOT_KOHM      3.3

/* ATtiny45 I/O register data-space addresses (_SFR_IO8(x) -> x + 0x20) */
#define REG_OCR0A_ADDR  (0x29 + 0x20)

/* Fast no-op sleep so SLEEP_MODE_IDLE runs at maximum host speed */
static void fast_sleep(avr_t *avr, avr_cycle_count_t how_long)
{
	(void)avr;
	(void)how_long;
}

/* Suppress verbose simavr startup chatter unless errors occur */
static void quiet_logger(avr_t *avr, const int level, const char *format, va_list ap)
{
	(void)avr;
	if (level <= LOG_ERROR) {
		vfprintf(stderr, format, ap);
	}
}

typedef enum {
	PLANT_OPEN_LOOP = 0,
	PLANT_CLOSED_LOOP
} plant_mode_t;

typedef struct {
	avr_t *avr;
	avr_irq_t *adc_irq_in;
	avr_irq_t *adc_irq_out;
	avr_irq_t *pb0_irq;
	avr_irq_t *pb1_irq;

	/* Circuit / plant state */
	plant_mode_t mode;
	double v_bat_open;       /* Open-loop battery DC voltage (V) */
	double ripple_vpp;       /* Optional square ripple peak-to-peak (V) */
	double ripple_freq_hz;

	/* Closed-loop physical model parameters */
	double v_oc;             /* Battery open-circuit voltage (V) */
	double r_esr;            /* Battery internal resistance (Ohm) */
	double r_dump;           /* Dump load resistance (Ohm) */
	double cap_ah;           /* Effective battery capacity for SoC integration (Ah) */
	double i_wind;           /* Wind turbine charging current (A) */
	double i_house;          /* External DC load current (A) */
	double v_bat_actual;     /* Cycle-averaged battery terminal voltage (V) */
	double i_dump_avg;       /* Cycle-averaged dump load current (A) */

	/* Observed MCU outputs */
	uint8_t pb0_state;
	uint8_t pb1_state;
	uint64_t pb0_edges;
	uint64_t pb1_rising_edges;
	uint64_t pb1_high_cycles;
	uint64_t pb1_last_change_cycle;
	uint64_t adc_conversions;
	uint8_t wdt_reset_seen;

	/* Optional logging */
	FILE *csv_fp;
	uint32_t plant_step_us;
	double csv_period_s;
	double next_csv_s;
	avr_vcd_t vcd;
	int vcd_active;
} sim_ctx_t;

static double sim_time_s(const sim_ctx_t *ctx)
{
	return (double)ctx->avr->cycle / (double)F_CPU_HZ;
}

static uint8_t sim_ocr0a(const sim_ctx_t *ctx)
{
	return ctx->avr->data[REG_OCR0A_ADDR];
}

/*
 * True MOSFET gate state:
 * In real ATtiny45 Phase-Correct PWM (WGM00), OCR0A = 0 is true 0% (always LOW)
 * and OCR0A = 255 is true 100% (always HIGH). simavr approximates FCPWM8 as
 * single-slope Fast PWM (which adds a 1-tick edge at 0/255), so we clamp the
 * endpoints while using the real live PB0 pin waveform for 1..254.
 */
static uint8_t mosfet_gate_on(const sim_ctx_t *ctx)
{
	uint8_t ocr = sim_ocr0a(ctx);
	if (ocr == 0U) {
		return 0U;
	}
	if (ocr == 255U) {
		return 1U;
	}
	return ctx->pb0_state;
}

/* Compute instantaneous battery voltage (V) seen by ADC2 at current cycle */
static double compute_v_bat_inst(sim_ctx_t *ctx)
{
	if (ctx->mode == PLANT_CLOSED_LOOP) {
		uint8_t on = mosfet_gate_on(ctx);
		double v_unloaded = ctx->v_oc + (ctx->i_wind - ctx->i_house) * ctx->r_esr;
		if (on && ctx->r_dump > 0.0) {
			double v = v_unloaded / (1.0 + ctx->r_esr / ctx->r_dump);
			return (v > 0.0) ? v : 0.0;
		}
		return (v_unloaded > 0.0) ? v_unloaded : 0.0;
	}

	double v = ctx->v_bat_open;
	if (ctx->ripple_vpp > 0.0 && ctx->ripple_freq_hz > 0.0) {
		double t = sim_time_s(ctx);
		double phase = fmod(t * ctx->ripple_freq_hz, 1.0);
		v += (phase < 0.5) ? (0.5 * ctx->ripple_vpp) : (-0.5 * ctx->ripple_vpp);
	}
	ctx->v_bat_actual = v;
	return v;
}

/* Compute voltage divider output in millivolts after D3 forward drop */
static uint32_t v_bat_to_adc_mv(double v_bat)
{
	double v_dd = v_bat - DIODE_DROP_V;
	if (v_dd < 0.0) {
		v_dd = 0.0;
	}
	double v_div = v_dd * R_BOT_KOHM / (R_TOP_KOHM + R_BOT_KOHM);
	if (v_div < 0.0) {
		v_div = 0.0;
	}
	if (v_div > (double)VCC_MV / 1000.0) {
		v_div = (double)VCC_MV / 1000.0;
	}
	return (uint32_t)(v_div * 1000.0 + 0.5);
}

/* IRQ callback: firmware triggered an ADC conversion */
static void on_adc_trigger(avr_irq_t *irq, uint32_t value, void *param)
{
	(void)irq;
	(void)value;
	sim_ctx_t *ctx = (sim_ctx_t *)param;

	double v_bat = compute_v_bat_inst(ctx);
	uint32_t mv = v_bat_to_adc_mv(v_bat);
	ctx->adc_conversions++;
	avr_raise_irq(ctx->adc_irq_in, mv);
}

/* IRQ callback: PB0 (OC0A MOSFET PWM gate) state changed */
static void on_pb0_change(avr_irq_t *irq, uint32_t value, void *param)
{
	(void)irq;
	sim_ctx_t *ctx = (sim_ctx_t *)param;
	uint8_t next = (uint8_t)(value ? 1U : 0U);
	if (next != ctx->pb0_state) {
		ctx->pb0_state = next;
		ctx->pb0_edges++;
	}
}

/* IRQ callback: PB1 (Active-HIGH status LED D2) state changed */
static void on_pb1_change(avr_irq_t *irq, uint32_t value, void *param)
{
	(void)irq;
	sim_ctx_t *ctx = (sim_ctx_t *)param;
	uint8_t next = (uint8_t)(value ? 1U : 0U);
	uint64_t now = ctx->avr->cycle;

	if (ctx->pb1_state) {
		ctx->pb1_high_cycles += (now - ctx->pb1_last_change_cycle);
	}
	if (!ctx->pb1_state && next) {
		ctx->pb1_rising_edges++;
	}
	ctx->pb1_state = next;
	ctx->pb1_last_change_cycle = now;
}

/* Periodic plant integration & CSV telemetry callback */
static avr_cycle_count_t on_plant_tick(avr_t *avr, avr_cycle_count_t when, void *param)
{
	sim_ctx_t *ctx = (sim_ctx_t *)param;
	double dt = (double)ctx->plant_step_us * 1e-6;

	if (ctx->mode == PLANT_CLOSED_LOOP) {
		double duty = (double)sim_ocr0a(ctx) / 255.0;
		double v_unloaded = ctx->v_oc + (ctx->i_wind - ctx->i_house) * ctx->r_esr;
		double v_on = (ctx->r_dump > 0.0) ? (v_unloaded / (1.0 + ctx->r_esr / ctx->r_dump)) : v_unloaded;
		double v_avg = duty * v_on + (1.0 - duty) * v_unloaded;
		double i_dump = (ctx->r_dump > 0.0) ? (duty * v_on / ctx->r_dump) : 0.0;
		double i_net = ctx->i_wind - ctx->i_house - i_dump;

		ctx->v_bat_actual = v_avg;
		ctx->i_dump_avg = i_dump;

		/* Simplified lead-acid V_oc SoC drift (2.4 V across 0..100% SoC) */
		if (ctx->cap_ah > 0.0) {
			double dsoc = (i_net * dt) / (ctx->cap_ah * 3600.0);
			ctx->v_oc += dsoc * 2.4;
			if (ctx->v_oc < 10.5) {
				ctx->v_oc = 10.5;
			} else if (ctx->v_oc > 14.6) {
				ctx->v_oc = 14.6;
			}
		}
	} else {
		ctx->v_bat_actual = ctx->v_bat_open;
	}

	if (ctx->csv_fp) {
		double t = (double)avr->cycle / (double)F_CPU_HZ;
		if (t + 1e-9 >= ctx->next_csv_s) {
			uint8_t ocr = sim_ocr0a(ctx);
			double v_bat = ctx->v_bat_actual;
			double v_dd = (v_bat > DIODE_DROP_V) ? (v_bat - DIODE_DROP_V) : 0.0;
			double v_div = v_dd * R_BOT_KOHM / (R_TOP_KOHM + R_BOT_KOHM);
			fprintf(ctx->csv_fp, "%.4f,%.3f,%.3f,%.3f,%u,%.1f,%u,%u,%.2f,%.2f\n",
			        t, v_bat, v_dd, v_div, ocr, (ocr * 100.0) / 255.0,
			        mosfet_gate_on(ctx), ctx->pb1_state, ctx->i_wind, ctx->i_dump_avg);
			ctx->next_csv_s += ctx->csv_period_s;
		}
	}

	return when + ctx->plant_step_us; /* F_CPU = 1 MHz -> 1 cycle = 1 us */
}

/*
 * Work around a simavr attiny45 core quirk (sim_tinyx5.c):
 *   1. timer0.wgm_op[1] (WGM00=1, 8-bit Phase-Correct PWM, TOP=0xFF) is left
 *      zeroed (kind=0, size=0), causing continuous TOV0 storms.
 *   2. simavr models AVR_TIMER_WGM_FCPWM8 as single-slope (256 steps instead of
 *      dual-slope 510 steps), which runs 2x too fast at prescaler /8. Setting
 *      cs_div[2] = 4 (/16 -> 256 * 16 = 4096 us) matches real ATtiny45 silicon
 *      (510 * 8 = 4080 us, 245.1 Hz) to within 0.39%.
 */
static void patch_simavr_attiny45_timer0(avr_t *avr)
{
	for (avr_io_t *io = avr->io_port; io != NULL; io = io->next) {
		if (strcmp(io->kind, "timer") == 0) {
			avr_timer_t *t = (avr_timer_t *)io;
			if (t->name == '0' && t->wgm_op[1].kind == avr_timer_wgm_none) {
				t->wgm_op[1] = (avr_timer_wgm_t)AVR_TIMER_WGM_FCPWM8();
				t->cs_div[2] = 4; /* /16 single-slope ~= /8 dual-slope */
			}
		}
	}
}

static int sim_init(sim_ctx_t *ctx, const char *elf_path, plant_mode_t mode,
                    const char *csv_path, double csv_period_s, const char *vcd_path)
{
	memset(ctx, 0, sizeof(*ctx));
	ctx->mode = mode;

	elf_firmware_t f;
	memset(&f, 0, sizeof(f));
	if (elf_read_firmware(elf_path, &f) != 0) {
		fprintf(stderr, "ERROR: Failed to read ELF firmware '%s'\n", elf_path);
		return -1;
	}

	avr_global_logger_set(quiet_logger);
	avr_t *avr = avr_make_mcu_by_name(MCU_NAME);
	if (!avr) {
		fprintf(stderr, "ERROR: simavr does not support MCU '%s'\n", MCU_NAME);
		return -1;
	}

	avr->frequency = F_CPU_HZ;
	avr_init(avr);
	patch_simavr_attiny45_timer0(avr);

	avr->vcc = VCC_MV;
	avr->avcc = VCC_MV;
	avr->aref = VCC_MV;
	avr->sleep = fast_sleep;
	avr_load_firmware(avr, &f);

	ctx->avr = avr;
	ctx->adc_irq_in = avr_io_getirq(avr, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_ADC2);
	ctx->adc_irq_out = avr_io_getirq(avr, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_OUT_TRIGGER);
	ctx->pb0_irq = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), IOPORT_IRQ_PIN0);
	ctx->pb1_irq = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), IOPORT_IRQ_PIN1);

	if (!ctx->adc_irq_in || !ctx->adc_irq_out || !ctx->pb0_irq || !ctx->pb1_irq) {
		fprintf(stderr, "ERROR: Failed to bind simavr peripheral IRQs\n");
		avr_terminate(avr);
		return -1;
	}

	avr_irq_register_notify(ctx->adc_irq_out, on_adc_trigger, ctx);
	avr_irq_register_notify(ctx->pb0_irq, on_pb0_change, ctx);
	avr_irq_register_notify(ctx->pb1_irq, on_pb1_change, ctx);

	if (csv_path) {
		ctx->csv_fp = fopen(csv_path, "w");
		if (!ctx->csv_fp) {
			perror("fopen csv");
			avr_terminate(avr);
			return -1;
		}
		ctx->csv_period_s = (csv_period_s > 0.0) ? csv_period_s : 0.1;
		ctx->next_csv_s = 0.0;
		fprintf(ctx->csv_fp,
		        "time_s,v_bat,v_dd,v_div,ocr0a,pwm_pct,pb0,pb1_led,i_wind,i_dump\n");
	}

	/* Register periodic plant/telemetry callback only as fast as needed */
	if (mode == PLANT_CLOSED_LOOP) {
		ctx->plant_step_us = 5000U; /* 5 ms plant integration step */
		avr_cycle_timer_register_usec(avr, ctx->plant_step_us, on_plant_tick, ctx);
	} else if (ctx->csv_fp) {
		uint32_t step = (uint32_t)(ctx->csv_period_s * 1e6 + 0.5);
		ctx->plant_step_us = (step >= 1000U) ? step : 1000U;
		avr_cycle_timer_register_usec(avr, ctx->plant_step_us, on_plant_tick, ctx);
	}

	if (vcd_path) {
		if (avr_vcd_init(avr, vcd_path, &ctx->vcd, 10000) == 0) {
			avr_vcd_add_signal(&ctx->vcd, ctx->pb0_irq, 1, "PB0_PWM");
			avr_vcd_add_signal(&ctx->vcd, ctx->pb1_irq, 1, "PB1_LED");
			avr_vcd_add_signal(&ctx->vcd, ctx->adc_irq_in, 16, "ADC2_mV");
			avr_vcd_start(&ctx->vcd);
			ctx->vcd_active = 1;
		} else {
			fprintf(stderr, "WARNING: Could not open VCD output '%s'\n", vcd_path);
		}
	}

	return 0;
}

static void sim_deinit(sim_ctx_t *ctx)
{
	if (ctx->vcd_active) {
		avr_vcd_stop(&ctx->vcd);
		avr_vcd_close(&ctx->vcd);
		ctx->vcd_active = 0;
	}
	if (ctx->csv_fp) {
		fclose(ctx->csv_fp);
		ctx->csv_fp = NULL;
	}
	if (ctx->avr) {
		avr_terminate(ctx->avr);
		ctx->avr = NULL;
	}
}

/* Advance simulation by duration_s seconds of virtual ATtiny45 time */
static int sim_run_for(sim_ctx_t *ctx, double duration_s)
{
	avr_cycle_count_t target = ctx->avr->cycle + (avr_cycle_count_t)(duration_s * (double)F_CPU_HZ);
	while (ctx->avr->cycle < target) {
		int state = avr_run(ctx->avr);
		if (state == cpu_Crashed) {
			ctx->wdt_reset_seen = 1;
			fprintf(stderr, "  [FAIL] CPU crashed / watchdog reset at t=%.3fs\n", sim_time_s(ctx));
			return -1;
		}
		if (state == cpu_Done) {
			break;
		}
	}
	return 0;
}

/* Helper to measure LED duty & transitions over a measurement window */
typedef struct {
	uint64_t rising_edges;
	double duty_cycle;
} led_stats_t;

static led_stats_t measure_led(sim_ctx_t *ctx, double window_s)
{
	uint64_t start_cycle = ctx->avr->cycle;
	uint64_t start_edges = ctx->pb1_rising_edges;

	if (ctx->pb1_state) {
		ctx->pb1_high_cycles += (start_cycle - ctx->pb1_last_change_cycle);
	}
	ctx->pb1_last_change_cycle = start_cycle;
	uint64_t start_high = ctx->pb1_high_cycles;

	sim_run_for(ctx, window_s);

	uint64_t end_cycle = ctx->avr->cycle;
	if (ctx->pb1_state) {
		ctx->pb1_high_cycles += (end_cycle - ctx->pb1_last_change_cycle);
	}
	ctx->pb1_last_change_cycle = end_cycle;

	led_stats_t st;
	st.rising_edges = ctx->pb1_rising_edges - start_edges;
	st.duty_cycle = (double)(ctx->pb1_high_cycles - start_high) / (double)(end_cycle - start_cycle);
	return st;
}

#define CHECK(cond, fmt, ...)                                                   \
	do {                                                                        \
		if (!(cond)) {                                                          \
			fprintf(stderr, "  [FAIL] " fmt "\n", ##__VA_ARGS__);               \
			ok = 0;                                                             \
		}                                                                       \
	} while (0)

/* --------------------------------------------------------------------------
 * Scenario 1: Startup reset blink & immediate non-blocking PWM regulation
 * -------------------------------------------------------------------------- */
static int scenario_startup(const char *elf_path, const char *csv_path, const char *vcd_path)
{
	printf("=== Scenario 1: startup (reset blink + non-blocking regulation) ===\n");
	sim_ctx_t ctx;
	if (sim_init(&ctx, elf_path, PLANT_OPEN_LOOP, csv_path, 0.02, vcd_path) != 0) {
		return 1;
	}

	int ok = 1;
	ctx.v_bat_open = 14.5; /* Above 14.2 V target right at startup */

	/* Measure first 1.32 s (20 control ticks -> 5 fast active-HIGH flashes) */
	led_stats_t boot_led = measure_led(&ctx, 1.32);
	uint8_t ocr_after_boot = sim_ocr0a(&ctx);
	double pwm_hz = (double)ctx.pb0_edges / (2.0 * sim_time_s(&ctx));
	printf("  Boot 1.32s: PB1 flashes=%llu (duty=%.2f), OCR0A=%u, PB0 freq=%.1f Hz\n",
	       (unsigned long long)boot_led.rising_edges, boot_led.duty_cycle,
	       ocr_after_boot, pwm_hz);

	CHECK(boot_led.rising_edges == 5, "Expected 5 reset flashes, got %llu",
	      (unsigned long long)boot_led.rising_edges);
	CHECK(ocr_after_boot > 100, "Expected non-blocking PWM ramp during startup, OCR0A=%u",
	      ocr_after_boot);
	CHECK(pwm_hz > 235.0 && pwm_hz < 255.0, "Expected ~245 Hz PWM on PB0, got %.1f Hz", pwm_hz);
	CHECK(!ctx.wdt_reset_seen, "Unexpected watchdog reset");

	/* Drop to 13.0 V -> PWM ramps down to 0 (MOSFET OFF) */
	ctx.v_bat_open = 13.0;
	sim_run_for(&ctx, 1.5);
	printf("  At 13.0V:   OCR0A=%u, MOSFET gate=%u\n", sim_ocr0a(&ctx), mosfet_gate_on(&ctx));
	CHECK(sim_ocr0a(&ctx) == 0, "Expected OCR0A=0 at 13.0V, got %u", sim_ocr0a(&ctx));
	CHECK(mosfet_gate_on(&ctx) == 0, "Expected MOSFET gate OFF at OCR0A=0");

	sim_deinit(&ctx);
	printf("  Result: %s\n\n", ok ? "PASS" : "FAIL");
	return ok ? 0 : 1;
}

/* --------------------------------------------------------------------------
 * Scenario 2: Emergency overvoltage braking (>= 15.0 V immediate 100% PWM)
 * -------------------------------------------------------------------------- */
static int scenario_emergency(const char *elf_path, const char *csv_path, const char *vcd_path)
{
	printf("=== Scenario 2: emergency (fast >=15.0 V overvoltage braking) ===\n");
	sim_ctx_t ctx;
	if (sim_init(&ctx, elf_path, PLANT_OPEN_LOOP, csv_path, 0.02, vcd_path) != 0) {
		return 1;
	}

	int ok = 1;
	ctx.v_bat_open = 13.2;
	sim_run_for(&ctx, 2.0); /* Clear reset blink */
	CHECK(sim_ocr0a(&ctx) == 0, "Expected OCR0A=0 at 13.2V, got %u", sim_ocr0a(&ctx));

	/* Sudden overvoltage gust to 15.1 V */
	ctx.v_bat_open = 15.1;
	sim_run_for(&ctx, 0.08); /* ~1 control tick (65.5 ms) */
	uint8_t ocr_emerg = sim_ocr0a(&ctx);
	uint8_t led_emerg = ctx.pb1_state;
	printf("  80 ms after 15.1V spike: OCR0A=%u, MOSFET=%u, PB1(LED)=%u\n",
	       ocr_emerg, mosfet_gate_on(&ctx), led_emerg);
	CHECK(ocr_emerg == 255, "Expected immediate OCR0A=255 on 15.1V spike, got %u", ocr_emerg);
	CHECK(led_emerg == 1, "Expected PB1 LED solid ON during emergency, got %u", led_emerg);

	/* Verify LED stays solid ON for 1 s */
	led_stats_t emerg_led = measure_led(&ctx, 1.0);
	printf("  During 1s emergency:     PB1 duty=%.2f, OCR0A=%u\n",
	       emerg_led.duty_cycle, sim_ocr0a(&ctx));
	CHECK(emerg_led.duty_cycle > 0.99, "Expected solid ON LED (duty~1.0), got %.2f",
	      emerg_led.duty_cycle);

	/* Recover back to 13.2 V -> PWM should smoothly ramp down to 0 */
	ctx.v_bat_open = 13.2;
	sim_run_for(&ctx, 0.20);
	uint8_t ocr_mid = sim_ocr0a(&ctx);
	sim_run_for(&ctx, 1.5);
	uint8_t ocr_end = sim_ocr0a(&ctx);
	printf("  Recovery at 13.2V:       OCR0A after 200ms=%u, after 1.7s=%u\n", ocr_mid, ocr_end);
	CHECK(ocr_mid > 0 && ocr_mid < 255, "Expected smooth ramp-down, got mid OCR0A=%u", ocr_mid);
	CHECK(ocr_end == 0, "Expected OCR0A=0 after recovery, got %u", ocr_end);

	sim_deinit(&ctx);
	printf("  Result: %s\n\n", ok ? "PASS" : "FAIL");
	return ok ? 0 : 1;
}

/* --------------------------------------------------------------------------
 * Scenario 3: Full 3-stage charging cycle (Bulk -> Absorption -> Float -> Bulk)
 * -------------------------------------------------------------------------- */
static int scenario_charge_cycle(const char *elf_path, const char *csv_path, const char *vcd_path)
{
	printf("=== Scenario 3: charge_cycle (full >1h Bulk -> Absorption -> Float -> Re-bulk) ===\n");
	sim_ctx_t ctx;
	if (sim_init(&ctx, elf_path, PLANT_OPEN_LOOP, csv_path, 5.0, vcd_path) != 0) {
		return 1;
	}

	int ok = 1;

	/* 1) Bulk stage at 13.2 V */
	ctx.v_bat_open = 13.2;
	sim_run_for(&ctx, 2.0); /* Clear reset blink */
	led_stats_t bulk_led = measure_led(&ctx, 4.2);
	printf("  [Bulk @ 13.2V]       OCR0A=%3u, LED duty=%.2f, edges=%llu\n",
	       sim_ocr0a(&ctx), bulk_led.duty_cycle, (unsigned long long)bulk_led.rising_edges);
	CHECK(sim_ocr0a(&ctx) == 0, "Bulk at 13.2V should have OCR0A=0");
	CHECK(bulk_led.rising_edges >= 1 && bulk_led.rising_edges <= 3 &&
	      bulk_led.duty_cycle > 0.35 && bulk_led.duty_cycle < 0.65,
	      "Expected slow ~50%% Bulk blink, got edges=%llu duty=%.2f",
	      (unsigned long long)bulk_led.rising_edges, bulk_led.duty_cycle);

	/* 2) Short 2s glitch to 14.1 V (< 5s entry threshold) must stay in Bulk */
	ctx.v_bat_open = 14.1;
	sim_run_for(&ctx, 2.0);
	ctx.v_bat_open = 13.5;
	led_stats_t still_bulk = measure_led(&ctx, 4.2);
	CHECK(still_bulk.rising_edges <= 3, "Short 2s spike should not enter Absorption (edges=%llu)",
	      (unsigned long long)still_bulk.rising_edges);

	/* 3) Hold 14.1 V for 6.5 s -> enters Absorption (fast blink ~0.26s ON/OFF) */
	ctx.v_bat_open = 14.1;
	sim_run_for(&ctx, 6.5);
	led_stats_t abs_led = measure_led(&ctx, 4.2);
	printf("  [Absorption @ 14.1V] OCR0A=%3u, LED duty=%.2f, edges=%llu\n",
	       sim_ocr0a(&ctx), abs_led.duty_cycle, (unsigned long long)abs_led.rising_edges);
	CHECK(abs_led.rising_edges >= 6 && abs_led.rising_edges <= 10 &&
	      abs_led.duty_cycle > 0.35 && abs_led.duty_cycle < 0.65,
	      "Expected fast ~2Hz Absorption blink, got edges=%llu duty=%.2f",
	      (unsigned long long)abs_led.rising_edges, abs_led.duty_cycle);

	/* Confirm Absorption regulates around 14.2 V (not 13.6 V) */
	ctx.v_bat_open = 13.9;
	sim_run_for(&ctx, 1.0);
	CHECK(sim_ocr0a(&ctx) == 0, "Absorption target is 14.2V; at 13.9V OCR0A should be 0, got %u",
	      sim_ocr0a(&ctx));
	ctx.v_bat_open = 14.35;
	sim_run_for(&ctx, 1.0);
	CHECK(sim_ocr0a(&ctx) > 40, "Absorption at 14.35V should ramp PWM up, got OCR0A=%u",
	      sim_ocr0a(&ctx));

	/* 4) Hold >= 14.0 V for 1 full hour (3600 s) -> transitions to Float */
	ctx.v_bat_open = 14.1;
	printf("  Advancing 3600s (1 hour) of virtual Absorption time...\n");
	sim_run_for(&ctx, 3600.0);

	/* Now at 13.9 V (above 13.6 V Float target), PWM must ramp up! */
	ctx.v_bat_open = 13.9;
	sim_run_for(&ctx, 1.5);
	uint8_t ocr_float_high = sim_ocr0a(&ctx);
	led_stats_t float_led = measure_led(&ctx, 4.2);
	printf("  [Float @ 13.9V]      OCR0A=%3u, LED duty=%.2f, edges=%llu\n",
	       ocr_float_high, float_led.duty_cycle, (unsigned long long)float_led.rising_edges);
	CHECK(ocr_float_high > 50, "Expected Float target 13.6V -> PWM active at 13.9V, got OCR0A=%u",
	      ocr_float_high);
	CHECK(float_led.duty_cycle > 0.02 && float_led.duty_cycle < 0.15,
	      "Expected brief Float LED pulse (duty ~6%%), got %.2f", float_led.duty_cycle);

	/* Drop to 13.4 V (below 13.6 V Float target; -7 LSB/tick needs ~2.5s from 255) -> PWM ramps to 0 */
	ctx.v_bat_open = 13.4;
	sim_run_for(&ctx, 3.0);
	CHECK(sim_ocr0a(&ctx) == 0, "Float at 13.4V should have OCR0A=0, got %u", sim_ocr0a(&ctx));

	/* 5) Brief dip to 12.5 V for 20 s (< 60 s) -> stays in Float */
	ctx.v_bat_open = 12.5;
	sim_run_for(&ctx, 20.0);
	ctx.v_bat_open = 13.9;
	sim_run_for(&ctx, 1.5);
	CHECK(sim_ocr0a(&ctx) > 50, "20s dip <12.7V should stay in Float (OCR0A=%u)", sim_ocr0a(&ctx));

	/* 6) Sustained dip to 12.5 V for 65 s (> 60 s) -> returns to Bulk */
	ctx.v_bat_open = 12.5;
	sim_run_for(&ctx, 65.0);
	ctx.v_bat_open = 13.9; /* Below 14.2 V Bulk target, above 13.6 V Float target */
	sim_run_for(&ctx, 2.0);
	led_stats_t rebulk_led = measure_led(&ctx, 4.2);
	printf("  [Re-bulk @ 13.9V]    OCR0A=%3u, LED duty=%.2f, edges=%llu (t=%.1fs)\n",
	       sim_ocr0a(&ctx), rebulk_led.duty_cycle,
	       (unsigned long long)rebulk_led.rising_edges, sim_time_s(&ctx));
	CHECK(sim_ocr0a(&ctx) == 0, "After re-bulk, target is 14.2V so OCR0A at 13.9V must be 0, got %u",
	      sim_ocr0a(&ctx));
	CHECK(rebulk_led.duty_cycle > 0.35 && rebulk_led.duty_cycle < 0.65,
	      "Expected Bulk slow blink after re-bulk, got duty=%.2f", rebulk_led.duty_cycle);
	CHECK(!ctx.wdt_reset_seen, "Unexpected watchdog reset over >1h simulation");

	sim_deinit(&ctx);
	printf("  Result: %s\n\n", ok ? "PASS" : "FAIL");
	return ok ? 0 : 1;
}

/* --------------------------------------------------------------------------
 * Scenario 4: 245.1 Hz PWM ripple rejection by 16-sample synchronous ADC avg
 * -------------------------------------------------------------------------- */
static int scenario_ripple_rejection(const char *elf_path, const char *csv_path, const char *vcd_path)
{
	printf("=== Scenario 4: ripple_rejection (16-sample avg across 245.1 Hz PWM ripple) ===\n");
	sim_ctx_t ctx;
	if (sim_init(&ctx, elf_path, PLANT_OPEN_LOOP, csv_path, 0.02, vcd_path) != 0) {
		return 1;
	}

	int ok = 1;
	/*
	 * Set DC battery voltage to 14.19 V (ADC=500, exact Absorption setpoint)
	 * with +/- 0.9 V (1.8 Vpp!) 245.1 Hz square-wave ripple.
	 * Instantaneous peaks reach 15.09 V (> 15.0 V emergency!), yet the true
	 * average over one PWM cycle is 14.19 V -> averaging must reject it!
	 */
	ctx.v_bat_open = 14.19;
	ctx.ripple_vpp = 1.8;
	ctx.ripple_freq_hz = 1000000.0 / (8.0 * 510.0); /* 245.098 Hz */

	sim_run_for(&ctx, 5.0);
	uint8_t ocr = sim_ocr0a(&ctx);
	printf("  DC=14.19V + 1.8Vpp @ 245.1Hz (peaks=15.09V): OCR0A=%u (expected <= 2)\n", ocr);
	CHECK(ocr <= 2, "Ripple was not rejected: OCR0A=%u", ocr);

	/* Bump DC slightly to 14.40 V with same ripple -> PWM must ramp up smoothly */
	ctx.v_bat_open = 14.40;
	sim_run_for(&ctx, 2.0);
	uint8_t ocr_high = sim_ocr0a(&ctx);
	printf("  DC=14.40V + 1.8Vpp @ 245.1Hz:                OCR0A=%u (expected > 100)\n", ocr_high);
	CHECK(ocr_high > 100, "Expected smooth PWM ramp at 14.40V DC + ripple, got OCR0A=%u", ocr_high);

	sim_deinit(&ctx);
	printf("  Result: %s\n\n", ok ? "PASS" : "FAIL");
	return ok ? 0 : 1;
}

/* --------------------------------------------------------------------------
 * Scenario 5: Closed-loop wind turbine + 12 V AGM battery + dump load physics
 * -------------------------------------------------------------------------- */
static int scenario_closed_loop(const char *elf_path, const char *csv_path, const char *vcd_path)
{
	printf("=== Scenario 5: closed_loop (wind turbine + 12V AGM battery + dump load) ===\n");
	sim_ctx_t ctx;
	if (sim_init(&ctx, elf_path, PLANT_CLOSED_LOOP, csv_path, 0.1, vcd_path) != 0) {
		return 1;
	}

	int ok = 1;
	ctx.v_oc = 13.6;       /* Nearly charged 12 V AGM battery */
	ctx.r_esr = 0.04;      /* 40 mOhm battery internal resistance */
	ctx.r_dump = 0.35;     /* ~40.5 A dump resistor at 14.2 V (~575 W) */
	ctx.cap_ah = 20.0;     /* 20 Ah AGM battery */
	ctx.i_house = 0.5;     /* 0.5 A standby load */

	/* Phase A: Calm wind (2 A) -> battery below target, PWM = 0 */
	ctx.i_wind = 2.0;
	sim_run_for(&ctx, 3.0);
	printf("  [Calm 2A]        V_bat=%.2fV (V_oc=%.2fV), OCR0A=%3u (%.1f%%), I_dump=%.1fA\n",
	       ctx.v_bat_actual, ctx.v_oc, sim_ocr0a(&ctx),
	       sim_ocr0a(&ctx) * 100.0 / 255.0, ctx.i_dump_avg);
	CHECK(sim_ocr0a(&ctx) == 0, "Calm wind should have OCR0A=0, got %u", sim_ocr0a(&ctx));

	/* Phase B: Strong steady wind (22 A) -> closed-loop settles right at 14.2 V */
	ctx.i_wind = 22.0;
	sim_run_for(&ctx, 10.0);
	double v_steady = ctx.v_bat_actual;
	uint8_t ocr_steady = sim_ocr0a(&ctx);
	printf("  [Wind 22A]       V_bat=%.2fV (V_oc=%.2fV), OCR0A=%3u (%.1f%%), I_dump=%.1fA\n",
	       v_steady, ctx.v_oc, ocr_steady, ocr_steady * 100.0 / 255.0, ctx.i_dump_avg);
	CHECK(v_steady >= 14.08 && v_steady <= 14.32,
	      "Expected closed-loop regulation near 14.2V, got %.2fV", v_steady);
	CHECK(ocr_steady > 20 && ocr_steady < 230,
	      "Expected partial PWM duty regulating 22A wind, got OCR0A=%u", ocr_steady);

	/* Phase C: Sudden storm gust (38 A) -> verify bounded overshoot & regulation */
	ctx.i_wind = 38.0;
	double v_peak = 0.0;
	for (int i = 0; i < 100; i++) {
		sim_run_for(&ctx, 0.1);
		if (ctx.v_bat_actual > v_peak) {
			v_peak = ctx.v_bat_actual;
		}
	}
	printf("  [Storm gust 38A] V_bat=%.2fV (peak=%.2fV), OCR0A=%3u (%.1f%%), I_dump=%.1fA\n",
	       ctx.v_bat_actual, v_peak, sim_ocr0a(&ctx),
	       sim_ocr0a(&ctx) * 100.0 / 255.0, ctx.i_dump_avg);
	CHECK(v_peak < 15.3, "Storm gust peak voltage too high: %.2fV", v_peak);
	CHECK(ctx.v_bat_actual >= 14.08 && ctx.v_bat_actual <= 14.35,
	      "Expected storm regulation near 14.2V, got %.2fV", ctx.v_bat_actual);
	CHECK(sim_ocr0a(&ctx) > ocr_steady, "Expected higher PWM duty during 38A gust");

	/* Phase D: Wind drops back to 4 A -> PWM smoothly backs off to 0 */
	ctx.i_wind = 4.0;
	sim_run_for(&ctx, 8.0);
	printf("  [Lull 4A]        V_bat=%.2fV (V_oc=%.2fV), OCR0A=%3u (%.1f%%), I_dump=%.1fA\n",
	       ctx.v_bat_actual, ctx.v_oc, sim_ocr0a(&ctx),
	       sim_ocr0a(&ctx) * 100.0 / 255.0, ctx.i_dump_avg);
	CHECK(sim_ocr0a(&ctx) == 0, "Expected PWM=0 during wind lull, got OCR0A=%u", sim_ocr0a(&ctx));
	CHECK(!ctx.wdt_reset_seen, "Unexpected watchdog reset in closed-loop test");

	sim_deinit(&ctx);
	printf("  Result: %s\n\n", ok ? "PASS" : "FAIL");
	return ok ? 0 : 1;
}

static void print_usage(const char *prog)
{
	printf("Usage: %s [options]\n\n", prog);
	printf("Options:\n");
	printf("  --elf <path>       Path to ATtiny45 ELF firmware (default: build/regulator.elf)\n");
	printf("  --scenario <name>  Scenario to run: all (default), startup, emergency,\n");
	printf("                     charge_cycle, ripple_rejection, closed_loop\n");
	printf("  --csv <path>       Export telemetry CSV (use with a single --scenario)\n");
	printf("  --vcd <path>       Export GTKWave VCD waveform (use with a single --scenario)\n");
	printf("  --list             List available scenarios\n");
	printf("  -h, --help         Show this help\n");
}

int main(int argc, char **argv)
{
	const char *elf_path = "build/regulator.elf";
	const char *scenario = "all";
	const char *csv_path = NULL;
	const char *vcd_path = NULL;

	for (int i = 1; i < argc; i++) {
		if (strcmp(argv[i], "--elf") == 0 && i + 1 < argc) {
			elf_path = argv[++i];
		} else if (strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) {
			scenario = argv[++i];
		} else if (strcmp(argv[i], "--csv") == 0 && i + 1 < argc) {
			csv_path = argv[++i];
		} else if (strcmp(argv[i], "--vcd") == 0 && i + 1 < argc) {
			vcd_path = argv[++i];
		} else if (strcmp(argv[i], "--list") == 0) {
			printf("Available scenarios:\n");
			printf("  startup          - Reset blink sequence and non-blocking PWM startup\n");
			printf("  emergency        - Immediate 100%% dump load on >=15.0 V overvoltage\n");
			printf("  charge_cycle     - Full >1h Bulk -> Absorption -> Float -> Re-bulk cycle\n");
			printf("  ripple_rejection - 16-sample synchronous ADC averaging of 245.1 Hz ripple\n");
			printf("  closed_loop      - Wind turbine + 12V AGM battery + dump load physics\n");
			return 0;
		} else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
			print_usage(argv[0]);
			return 0;
		} else {
			fprintf(stderr, "Unknown option: %s\n", argv[i]);
			print_usage(argv[0]);
			return 2;
		}
	}

	if (strcmp(scenario, "all") == 0 && (csv_path || vcd_path)) {
		fprintf(stderr, "ERROR: --csv and --vcd require selecting a single --scenario\n");
		return 2;
	}

	int failures = 0;
	int ran = 0;

	if (strcmp(scenario, "all") == 0 || strcmp(scenario, "startup") == 0) {
		failures += scenario_startup(elf_path, csv_path, vcd_path);
		ran++;
	}
	if (strcmp(scenario, "all") == 0 || strcmp(scenario, "emergency") == 0) {
		failures += scenario_emergency(elf_path, csv_path, vcd_path);
		ran++;
	}
	if (strcmp(scenario, "all") == 0 || strcmp(scenario, "charge_cycle") == 0) {
		failures += scenario_charge_cycle(elf_path, csv_path, vcd_path);
		ran++;
	}
	if (strcmp(scenario, "all") == 0 || strcmp(scenario, "ripple_rejection") == 0) {
		failures += scenario_ripple_rejection(elf_path, csv_path, vcd_path);
		ran++;
	}
	if (strcmp(scenario, "all") == 0 || strcmp(scenario, "closed_loop") == 0) {
		failures += scenario_closed_loop(elf_path, csv_path, vcd_path);
		ran++;
	}

	if (ran == 0) {
		fprintf(stderr, "ERROR: Unknown scenario '%s'\n", scenario);
		print_usage(argv[0]);
		return 2;
	}

	printf("Summary: %d/%d scenarios passed.\n", ran - failures, ran);
	return failures ? 1 : 0;
}
