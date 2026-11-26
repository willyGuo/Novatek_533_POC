#include "ffc.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "vendor_gfx.h"

#define SHUTTER_DEFAULT_INTERVAL_SEC 60U
#define FFC_GAIN_SHIFT 8U
#define MENU_OPTION_REFRESH (-2)

typedef struct {
	UINTPTR b_plus_va;
	UINTPTR b_minus_va;
	UINT32 table_size;
	UINT32 shutter_interval_sec;
	FFC_TEST_CB run_test;
	int enabled;
	int table_ready;
} FFC_CONTEXT;

static FFC_CONTEXT g_ffc = {
	.shutter_interval_sec = SHUTTER_DEFAULT_INTERVAL_SEC,
	.enabled = 1,
};

static int ffc_read_option(void)
{
	char buf[32];
	char *end;
	unsigned long value;

	printf(">> ");
	if (fgets(buf, sizeof(buf), stdin) == 0) {
		return -1;
	}

	if (buf[0] == 'q' || buf[0] == 'Q') {
		return -1;
	}

	value = strtoul(buf, &end, 0);
	if (end == buf) {
		if (buf[0] != '\n' && buf[0] != '\r') {
			printf("Invalid option\n");
		}
		return MENU_OPTION_REFRESH;
	}
	while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') {
		end++;
	}
	if (*end != '\0' || value > INT_MAX) {
		printf("Invalid option\n");
		return MENU_OPTION_REFRESH;
	}

	return (int)value;
}

static UINT16 ffc_store_b(INT32 value)
{
	if (value < -32768) {
		value = -32768;
	} else if (value > 32767) {
		value = 32767;
	}

	return (UINT16)(short)value;
}

static UINT16 ffc_clip_output(long long value)
{
	if (value <= 0) {
		return 0;
	}
	if (value > 65535) {
		return 65535;
	}

	return (UINT16)value;
}

void ffc_bind_test_callback(FFC_TEST_CB run_test)
{
	g_ffc.run_test = run_test;
}

void ffc_bind_runtime(UINTPTR b_plus_va, UINTPTR b_minus_va, UINT32 table_size)
{
	g_ffc.b_plus_va = b_plus_va;
	g_ffc.b_minus_va = b_minus_va;
	g_ffc.table_size = table_size;
}

int ffc_init_table(void)
{
	if (g_ffc.table_size == 0 || g_ffc.b_plus_va == 0 || g_ffc.b_minus_va == 0) {
		printf("FFC runtime buffer is not ready\n");
		return -1;
	}

	memset((void *)g_ffc.b_plus_va, 0, g_ffc.table_size);
	memset((void *)g_ffc.b_minus_va, 0, g_ffc.table_size);

	hd_common_mem_flush_cache((void *)g_ffc.b_plus_va, g_ffc.table_size);
	hd_common_mem_flush_cache((void *)g_ffc.b_minus_va, g_ffc.table_size);

	g_ffc.table_ready = 0;
	return 0;
}

int ffc_update_table_from_raw(UINTPTR raw_va,
			      UINT32 lineoffset,
			      UINT32 active_x,
			      UINT32 active_y,
			      UINT32 active_w,
			      UINT32 active_h)
{
	UINT16 *b_plus_tbl;
	UINT16 *b_minus_tbl;
	UINT16 *row;
	UINT32 raw_width;
	UINT32 i, j;
	UINT64 sum = 0;
	UINT32 mean;
	UINT32 table_x, table_y;
	UINT32 pixel;
	INT32 offset;
	INT32 b_value;

	if (raw_va == 0 || lineoffset == 0) {
		printf("FFC raw buffer is invalid\n");
		return -1;
	}
	if (g_ffc.table_size == 0 || g_ffc.b_plus_va == 0 || g_ffc.b_minus_va == 0) {
		printf("FFC runtime buffer is not ready\n");
		return -1;
	}

	raw_width = lineoffset / 2;
	if ((active_y + active_h) * raw_width * 2 > g_ffc.table_size) {
		printf("FFC active area over table size\n");
		return -1;
	}

	for (i = 0; i < active_h; i++) {
		row = (UINT16 *)(raw_va + lineoffset * (i + active_y));

		for (j = 0; j < active_w; j++) {
			sum += row[active_x + j];
		}
	}

	mean = (UINT32)(sum / active_w / active_h);
	printf("FFC dark frame mean=%u\n", mean);

	memset((void *)g_ffc.b_plus_va, 0, g_ffc.table_size);
	memset((void *)g_ffc.b_minus_va, 0, g_ffc.table_size);
	b_plus_tbl = (UINT16 *)g_ffc.b_plus_va;
	b_minus_tbl = (UINT16 *)g_ffc.b_minus_va;
	for (i = 0; i < active_h; i++) {
		row = (UINT16 *)(raw_va + lineoffset * (i + active_y));
		table_y = i + active_y;

		for (j = 0; j < active_w; j++) {
			table_x = j + active_x;
			offset = (INT32)row[active_x + j] - (INT32)mean;

			pixel = table_y * raw_width + table_x;
			b_value = (INT16)ffc_store_b(offset);

			/* GFX subtracts positive offsets and adds negative magnitudes. */
			if (b_value > 0) {
				b_plus_tbl[pixel] = (UINT16)b_value;
			} else if (b_value < 0) {
				b_minus_tbl[pixel] = (UINT16)(-b_value);
			}
		}
	}

	hd_common_mem_flush_cache((void *)g_ffc.b_plus_va, g_ffc.table_size);
	hd_common_mem_flush_cache((void *)g_ffc.b_minus_va, g_ffc.table_size);
	g_ffc.table_ready = 1;
	printf("FFC table updated\n");
	return 0;
}

void ffc_set_enabled(int enable)
{
	g_ffc.enabled = enable ? 1 : 0;
	printf("FFC %s\n", g_ffc.enabled ? "on" : "off");
}

int ffc_is_enabled(void)
{
	return g_ffc.enabled;
}

void ffc_set_shutter_interval_sec(UINT32 interval_sec)
{
	if (interval_sec == 0) {
		printf("Shutter interval must be greater than 0 sec\n");
		return;
	}

	g_ffc.shutter_interval_sec = interval_sec;
	printf("Shutter interval=%u sec\n",
	       g_ffc.shutter_interval_sec);
}

UINT32 ffc_get_shutter_interval_sec(void)
{
	return g_ffc.shutter_interval_sec;
}

int ffc_table_is_ready(void)
{
	return g_ffc.table_ready;
}

int ffc_compare_gfx_samples(UINTPTR input_va,
			    // UINTPTR k_va,
			    UINTPTR output_va,
			    UINT32 lineoffset,
			    UINT32 active_x,
			    UINT32 active_y,
			    UINT32 active_w,
			    UINT32 active_h,
			    UINT32 sample_count)
{
	UINT16 *input;
	// UINT16 *k_tbl;
	UINT16 *b_plus_tbl;
	UINT16 *b_minus_tbl;
	UINT16 *output;
	UINT32 raw_width;
	UINT32 active_pixels;
	UINT32 sample;
	UINT32 pass_count = 0;

	if (input_va == 0  || output_va == 0 ||
	    lineoffset == 0 || (lineoffset & 1U) != 0 ||
	    active_w == 0 || active_h == 0 || sample_count == 0) {
		printf("FFC GFX sample buffer or layout is invalid\n");
		return -1;
	}
	if (g_ffc.b_plus_va == 0 || g_ffc.b_minus_va == 0 || g_ffc.table_size == 0 ||
	    !g_ffc.table_ready) {
		printf("FFC table is not ready for GFX sample compare\n");
		return -1;
	}

	raw_width = lineoffset / sizeof(UINT16);
	if (active_x >= raw_width || active_w > raw_width - active_x ||
	    (active_y + active_h) * lineoffset > g_ffc.table_size) {
		printf("FFC GFX sample active area is invalid\n");
		return -1;
	}

	active_pixels = active_w * active_h;
	if (sample_count > active_pixels) {
		sample_count = active_pixels;
	}

	input = (UINT16 *)input_va;
	// k_tbl = (UINT16 *)k_va;
	b_plus_tbl = (UINT16 *)g_ffc.b_plus_va;
	b_minus_tbl = (UINT16 *)g_ffc.b_minus_va;
	output = (UINT16 *)output_va;

	printf("FFC GFX test samples (first %u active pixels)\n", sample_count);
	printf(" idx  (x,y)  avg_input  B_plus  B_minus  expected  actual_gfx  diff  result\n");
	for (sample = 0; sample < sample_count; sample++) {
		UINT32 x = active_x + sample % active_w;
		UINT32 y = active_y + sample / active_w;
		UINT32 pixel = y * raw_width + x;
		UINT16 input_value = input[pixel];
		// UINT16 k_value = k_tbl[pixel];
		// INT16 b_value = (INT16)b_tbl[pixel];
		// long long scaled = (long long)k_value *
		// 	((long long)input_value - (long long)b_value);
		// UINT16 expected = ffc_clip_output(
		// 	scaled > 0 ? scaled >> FFC_GAIN_SHIFT : scaled);

		INT16 b_plus_value = (INT16)b_plus_tbl[pixel];
		INT16 b_minus_value = (INT16)b_minus_tbl[pixel];
		long long scaled = (long long)input_value - (long long)b_plus_value + (long long)b_minus_value;
		UINT16 expected = ffc_clip_output(scaled);
		UINT16 actual = output[pixel];
		INT32 diff = (INT32)actual - (INT32)expected;
		int pass = diff == 0;

		if (pass) {
			pass_count++;
		}
		printf(" %3u  (%u,%u)  %9u  %6d  %6d  %8u  %10u  %4d  %s\n",
		       sample, x, y, input_value, b_plus_value, b_minus_value,
		       expected, actual, diff, pass ? "PASS" : "FAIL");
	}

	printf("FFC GFX compare: %u/%u PASS\n", pass_count, sample_count);
	return pass_count == sample_count ? 0 : -1;
}

HD_RESULT ffc_accumulate_frame(UINTPTR raw_pa,
			       UINTPTR sum_pa,
			       UINTPTR out_pa,
				   UINTPTR zero_pa,
			       UINT32 raw_width,
			       UINT32 raw_height,
			       UINT32 shift)
{
	VENDOR_GFX_GRPH_TRIGGER_PARAM param = {0};
	HD_RESULT ret;

	param.command = VENDOR_GFX_GRPH_CMD_PLUS_SHF;
	param.format = VENDOR_GFX_GRPH_FORMAT_16BITS;
	param.property[0].en = 1;
	param.property[0].id = VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL;
	param.property[0].data.property = VENDOR_GFX_GRPH_PLUS_PROPTY(0);

	param.images[0].img_id = VENDOR_GFX_GRPH_IMG_ID_A;
	param.images[0].dram_addr = raw_pa;
	param.images[0].lineoffset = raw_width * 2;
	param.images[0].width = raw_width * 2;
	param.images[0].height = raw_height;

	param.images[1].img_id = VENDOR_GFX_GRPH_IMG_ID_B;
	param.images[1].dram_addr = sum_pa;
	param.images[1].lineoffset = raw_width * 2;

	param.images[2].img_id = VENDOR_GFX_GRPH_IMG_ID_C;
	param.images[2].dram_addr = out_pa;
	param.images[2].lineoffset = raw_width * 2;

	ret = vendor_gfx_grph_trigger(0, &param);
	if (ret != HD_OK) {
		printf("FFC accumulate frame fail=%d\n", ret);
	}

	// Tim FFC
	if (shift == 2){
		param.command = VENDOR_GFX_GRPH_CMD_PLUS_SHF;
		param.format = VENDOR_GFX_GRPH_FORMAT_16BITS;
		param.property[0].en = 1;
		param.property[0].id = VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL;
		param.property[0].data.property = VENDOR_GFX_GRPH_PLUS_PROPTY(shift);

		param.images[0].img_id = VENDOR_GFX_GRPH_IMG_ID_A;
		param.images[0].dram_addr = zero_pa;
		param.images[0].lineoffset = raw_width * 2;
		param.images[0].width = raw_width * 2;
		param.images[0].height = raw_height;

		param.images[1].img_id = VENDOR_GFX_GRPH_IMG_ID_B;
		param.images[1].dram_addr = out_pa;
		param.images[1].lineoffset = raw_width * 2;

		param.images[2].img_id = VENDOR_GFX_GRPH_IMG_ID_C;
		param.images[2].dram_addr = sum_pa;
		param.images[2].lineoffset = raw_width * 2;

		ret = vendor_gfx_grph_trigger(0, &param);
		if (ret != HD_OK) {
			printf("FFC divide 4 frame fail=%d\n", ret);
		}
		printf("FFC divide 4 frame done\n");
	}

	return ret;
}

int ffc_menu_run(void)
{
	int option;
	int running = 1;

	while (running) {
		printf("----------------------------------------\n");
		printf("FFC status\n");
		printf(" 1. Run FFC test\n");
		printf(" 0. Back\n");
		printf("----------------------------------------\n");
		printf("runtime: %s, table=%s, shutter interval=%u sec\n",
		       g_ffc.enabled ? "on" : "off",
		       g_ffc.table_ready ? "ready" : "not ready",
		       g_ffc.shutter_interval_sec);
		printf("Settings: CFG Setting -> Shutter / FFC setting\n");

		option = ffc_read_option();
		switch (option) {
		case 1:
			if (g_ffc.run_test == 0) {
				printf("Run FFC test unavailable\n");
				break;
			}
			printf("Run FFC test requested\n");
			printf("Run FFC test %s\n",
			       g_ffc.run_test() == 0 ? "PASS" : "FAIL");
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

	return 0;
}

HD_RESULT ffc_apply(HD_VIDEO_FRAME *in_frame,
		    HD_VIDEO_FRAME *out_frame,
		    UINTPTR b_plus_pa,
		    UINTPTR b_minus_pa,
		    UINTPTR ffc_interval_pa,
		    UINTPTR out_pa,
		    HD_COMMON_MEM_VB_BLK out_blk,
		    UINT32 raw_width,
		    UINT32 raw_height)
{
	VENDOR_GFX_GRPH_TRIGGER_PARAM param_minus = {0};
	VENDOR_GFX_GRPH_TRIGGER_PARAM param_plus = {0};
	HD_RESULT ret;

	memcpy(out_frame, in_frame, sizeof(HD_VIDEO_FRAME));

	// (x-b) = x- (+b)
	param_minus.command = VENDOR_GFX_GRPH_CMD_MINUS_SHF;
	param_minus.format = VENDOR_GFX_GRPH_FORMAT_16BITS;
	param_minus.property[0].en = 1;
	param_minus.property[0].id = VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL;
	param_minus.property[0].data.property = 0;

	param_minus.images[0].img_id = VENDOR_GFX_GRPH_IMG_ID_A;
	param_minus.images[0].dram_addr = in_frame->phy_addr[0];
	param_minus.images[0].lineoffset = raw_width * 2;
	param_minus.images[0].width = raw_width * 2;
	param_minus.images[0].height = raw_height;

	param_minus.images[1].img_id = VENDOR_GFX_GRPH_IMG_ID_B;
	param_minus.images[1].dram_addr = b_plus_pa;
	param_minus.images[1].lineoffset = raw_width * 2;

	param_minus.images[2].img_id = VENDOR_GFX_GRPH_IMG_ID_C;
	param_minus.images[2].dram_addr = ffc_interval_pa;
	param_minus.images[2].lineoffset = raw_width * 2;

	ret = vendor_gfx_grph_trigger(0, &param_minus);
	if (ret != HD_OK) {
		printf("FFC Minus frame fail=%d\n", ret);
	}


	// (x+b) = x - (-b)
	param_plus.command = VENDOR_GFX_GRPH_CMD_PLUS_SHF;
	param_plus.format = VENDOR_GFX_GRPH_FORMAT_16BITS;
	param_plus.property[0].en = 1;
	param_plus.property[0].id = VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL;
	param_plus.property[0].data.property = 0;

	param_plus.images[0].img_id = VENDOR_GFX_GRPH_IMG_ID_A;
	param_plus.images[0].dram_addr = ffc_interval_pa;
	param_plus.images[0].lineoffset = raw_width * 2;
	param_plus.images[0].width = raw_width * 2;
	param_plus.images[0].height = raw_height;

	param_plus.images[1].img_id = VENDOR_GFX_GRPH_IMG_ID_B;
	param_plus.images[1].dram_addr = b_minus_pa;
	param_plus.images[1].lineoffset = raw_width * 2;

	param_plus.images[2].img_id = VENDOR_GFX_GRPH_IMG_ID_C;
	param_plus.images[2].dram_addr = out_pa;
	param_plus.images[2].lineoffset = raw_width * 2;


	ret = vendor_gfx_grph_trigger(0, &param_plus);
	if (ret != HD_OK) {
		printf("FFC Plus frame fail=%d\n", ret);
	}


	out_frame->phy_addr[0] = out_pa;
	out_frame->blk = out_blk;

	return ret;
}
