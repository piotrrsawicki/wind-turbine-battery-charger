#include <stdio.h>
#include <stdint.h>

#define REF_VOLTAGE   5.0
#define DIODE_DROP    0.65
#define R1            15.0
#define R2            3.3

#define V_ABSORPTION  14.2
#define V_ABSORB_HOLD 14.0
#define V_FLOAT       13.6
#define V_REBULK      12.7
#define V_EMERGENCY   15.0

#define VOLTAGE_TO_ADC(v) \
	((uint16_t)((((v) - DIODE_DROP) * R2 / (R1 + R2)) * (1024.0 / REF_VOLTAGE) + 0.5))

static void print_level(const char *name, double v)
{
	uint16_t adc = VOLTAGE_TO_ADC(v);
	double v_dd = v - DIODE_DROP;
	double v_div = v_dd * R2 / (R1 + R2);
	double v_quant = ((double)adc * REF_VOLTAGE / 1024.0) * (R1 + R2) / R2 + DIODE_DROP;
	printf("%-12s %5.2f V (VDD = %5.2f V) -> Vdiv = %.3f V -> ADC = %3u (0x%03x, actual %.3f V)\n",
	       name, v, v_dd, v_div, adc, adc, v_quant);
}

int main(void)
{
	print_level("REBULK",      V_REBULK);
	print_level("FLOAT",       V_FLOAT);
	print_level("ABSORB_HOLD", V_ABSORB_HOLD);
	print_level("ABSORPTION",  V_ABSORPTION);
	print_level("EMERGENCY",   V_EMERGENCY);
	return 0;
}
