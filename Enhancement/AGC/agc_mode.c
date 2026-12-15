#include "agc_mode.h"
#include "../../Pipeline/menu.h"

#include <stdio.h>

#include "agc_histogram_p1_p99.h"
#include "agc_weighted.h"

static AGC_MODE g_agc_mode = AGC_MODE_OFF;
static int g_requested_mode = -1;

void agc_mode_begin_session(void)
{
    __atomic_store_n(&g_requested_mode, -1, __ATOMIC_RELEASE);
}

/* The RAW worker applies the latest selection at a completed frame boundary. */
int agc_mode_request(AGC_MODE mode)
{
    if (mode != AGC_MODE_OFF && mode != AGC_MODE_HISTOGRAM_P1_P99_CPU &&
        mode != AGC_MODE_WEIGHTED) return -1;
    __atomic_store_n(&g_requested_mode, (int)mode, __ATOMIC_RELEASE);
    return 0;
}

int agc_mode_take_request(void)
{
    if (__atomic_load_n(&g_requested_mode, __ATOMIC_RELAXED) < 0)
        return -1;
    return __atomic_exchange_n(&g_requested_mode, -1, __ATOMIC_ACQ_REL);
}

int agc_mode_set(AGC_MODE mode)
{
	if (mode != AGC_MODE_OFF &&
	    mode != AGC_MODE_HISTOGRAM_P1_P99_CPU && mode != AGC_MODE_WEIGHTED) {
		return -1;
	}

	__atomic_store_n(&g_agc_mode, mode, __ATOMIC_RELEASE);
	return 0;
}

AGC_MODE agc_mode_get(void)
{
	return __atomic_load_n(&g_agc_mode, __ATOMIC_ACQUIRE);
}

const char *agc_mode_name(AGC_MODE mode)
{
	switch (mode) {
	case AGC_MODE_HISTOGRAM_P1_P99_CPU:
		return "Histogram P1/P99 AGC";
	case AGC_MODE_WEIGHTED:
		return "Weighted Mapping AGC";
	case AGC_MODE_OFF:
	default:
		return "off";
	}
}

int agc_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
		printf("----------------------------------------\n");
		printf("AGC menu\n");
		printf("1. Histogram P1/P99\n");
		printf("2. Weighted Mapping\n");
		printf("3. Disable all AGC\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("selected runtime AGC: %s\n",
		       agc_mode_name(agc_mode_get()));
		printf("Settings: CFG Setting -> AGC setting\n");

		option = menu_read_option();
		switch (option) {
		case 1:
			ret = agc_histogram_p1_p99_menu_run();
			break;

		case 2: {
			AGC_WEIGHTED_PARAMS params;
			agc_weighted_get_params(&params);
			printf("Weighted Mapping: %s, bins=4096, histogram redistribution=on, RAW12, CDF=%s\n",
				agc_weighted_is_enabled() ? "on" : "off", params.cdf_mode == AGC_WEIGHTED_CDF_HE ? "HE" : "Weighted");
			printf("Clip=%.1f, Gain High=%.1f, Low=%.1f, High Span=%u DN\n",
				params.clip_tenths / 10.0, params.gain_limit_tenths / 10.0,
				params.gain_limit_low_tenths / 10.0, params.gain_limit_high_span_dn);
			printf("Adaptive Gain=%u, Min=%.1f, Max=%.1f, LUT Redistribution=%u (Adaptive only)\n",
				params.adaptive_gain_enable, params.adaptive_min_tenths / 10.0,
				params.adaptive_max_tenths / 10.0, params.lut_redistribution_enable);
			printf("Settings: CFG Setting -> AGC setting -> Weighted Mapping\n");
			break;
		}
		case 3:
			agc_mode_request(AGC_MODE_OFF);
			printf("AGC off requested for next RAW frame\n");
			printf("Saved CFG is unchanged; a Liveview restart may restore it\n");
			break;

		case 0:
		case -1:
			running = 0;
			break;

		case MENU_OPTION_REFRESH:
			break;

		default:
			printf("Invalid option\n");
			break;
		}
	}

	return ret;
}
