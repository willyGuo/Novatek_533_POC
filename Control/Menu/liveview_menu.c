/**
	@brief Thermal camera liveview menu.

	@file liveview_menu.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "menu.h"
#include "../../Device/CPLD/cpld.h"
#include "../../Pipeline/liveview.h"
#include "../../Pipeline/Diagnostics/pipeline_profile.h"
#include "../../Pipeline/Export/export_status.h"
#include "../../Pipeline/Output/output_route.h"
#include "../../Pipeline/Processing/test_pattern.h"

#include <inttypes.h>
#include <stdio.h>

static int liveview_request_snapshot(void) { return liveview_remote_snapshot(-1,0); }

static int liveview_control_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
		printf("----------------------------------------\n");
		printf("Liveview control\n");
		printf("1. Start\n");
		printf("2. Stop\n");
		printf("3. Restart\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("runtime: Liveview=%s\n",
		       liveview_is_running() ? "running" : "stopped");

		option = menu_read_option();
		switch (option) {
		case 1:
			ret = liveview_start();
			printf("Liveview start %s\n", ret == 0 ? "ok" : "fail");
			break;

		case 2:
			ret = liveview_stop();
			if (ret == HD_OK) printf("Liveview stopped\n");
			else printf("Liveview cleanup incomplete (%d); retry Stop\n", ret);
			break;

		case 3:
			ret = liveview_restart();
			printf("Liveview restart %s\n", ret == 0 ? "ok" : "fail");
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

static void print_cpld_status(void)
{
	CPLD_STATUS status;
	cpld_control(NULL, &status);
	printf("CPLD Reset L_GPIO(3)  Mode=%s  Level=%s  Delay=%u ms  Pending=%s\n",
	       status.mode, status.level, status.delay_ms, status.pending ? "yes" : "no");
}

static void cpld_menu_run(void)
{
	static const char *const modes[] = { "AUTO", "LOW", "HIGH" };
	for (;;) {
		printf("----------------------------------------\nCPLD Reset control\n");
		print_cpld_status();
		printf("1. Auto\n2. Force LOW\n3. Force HIGH\n0. Back\n");
		int option = menu_read_option();
		if (!option || option == -1) return;
		if (option == MENU_OPTION_REFRESH) continue;
		if (option < 1 || option > 3) {
			printf("Invalid option\n");
			continue;
		}
		CPLD_STATUS status;
		const char *error = cpld_control(modes[option - 1], &status);
		if (error) printf("CPLD Reset failed (%s)\n", error);
	}
}

static int liveview_shutter_control_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
		printf("----------------------------------------\n");
		printf("Shutter control\n");
		printf("1. Open\n");
		printf("2. Close\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");

		option = menu_read_option();
		switch (option) {
		case 1:
			ret = liveview_manual_shutter_command(1);
			printf("Shutter open %s\n", ret == 0 ? "ok" : "fail");
			break;

		case 2:
			ret = liveview_manual_shutter_command(0);
			printf("Shutter close %s\n", ret == 0 ? "ok" : "fail");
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

static void raw_recording_toggle(int type,int frames)
{
    if (raw_recording_is_busy()) {
        liveview_remote_record_stop();
        return;
    }
    int result = liveview_remote_record_start(type,(unsigned)frames,0);
    if (result == LIVEVIEW_RAW_START_AGC_DISABLED)
        printf("AGC Output RAW unavailable: enable Histogram AGC or Weighted Mapping AGC\n");
    else if (result != LIVEVIEW_RAW_START_OK)
        printf("RAW recording unavailable: connect Toolkit Virtual COM and check the selected stage\n");
}

static int liveview_raw_type_menu_run(int selected_raw_type)
{
	int option;

	for (;;) {
		printf("----------------------------------------\n");
		printf("Select RAW type\n");
		printf("1. Original RAW\n");
		printf("2. Corrected RAW\n");
		printf("3. AGC output RAW\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		option = menu_read_option();
		if (option >= 1 && option <= RAW_STAGE_COUNT) {
			return option - 1;
		}
		if (option == 0 || option == -1) {
			return selected_raw_type;
		}
		if (option != MENU_OPTION_REFRESH) {
			printf("Invalid option\n");
		}
	}
}

static int liveview_raw_recording_menu_run(void)
{
	static int selected_raw_type = 0;
	static int recording_frame_count = 30;
	static const char * const raw_type_names[RAW_STAGE_COUNT] = {
		"Original RAW", "Corrected RAW", "AGC output RAW"
	};
	int option;

	for (;;) {
		printf("----------------------------------------\n");
		printf("Recording RAW\n");
		printf("1. Select RAW type\n");
		printf("2. Set recording image count\n");
		printf("3. Start / Stop recording\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("Selected: %s\n", raw_type_names[selected_raw_type]);
		printf("Target: %d images\n", recording_frame_count);
		raw_recording_print_status();
		printf("Transfer selected RAW to Toolkit PC only; frames may be skipped. Counts advance after PC saves and acknowledges.\n");
		printf("AGC output RAW requires Histogram or Weighted Mapping.\n");

		option = menu_read_option();
		switch (option) {
		case 1:
			if (raw_recording_is_busy()) {
				printf("Stop recording before changing RAW type\n");
				break;
			}
			selected_raw_type = liveview_raw_type_menu_run(selected_raw_type);
			break;
		case 2:
			if (raw_recording_is_busy()) {
				printf("Stop recording before changing image count\n");
				break;
			}
			printf("Enter recording image count (positive integer, q to cancel)\n");
			option = menu_read_option();
			if (option > 0) {
				recording_frame_count = option;
			} else if (option != -1) {
				printf("Image count unchanged: enter a positive integer\n");
			}
			break;
		case 3:
			raw_recording_toggle(selected_raw_type, recording_frame_count);
			break;
		case 0:
		case -1:
			return 0;
		case MENU_OPTION_REFRESH:
			break;
		default:
			printf("Invalid option\n");
			break;
		}
	}
}

int liveview_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
		printf("----------------------------------------\n");
		printf("Liveview menu\n");
		printf("1. Status\n");
		printf("2. Liveview control\n");
		printf("3. Shutter control\n");
		printf("4. Snapshot RAW\n");
		printf("5. Recording RAW\n");
		printf("6. Test pattern\n");
		printf("7. Read current Tone Curve\n");
		printf("8. CPLD Reset control\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("Settings: CFG Setting -> Liveview setting\n");
		raw_recording_print_status();

		option = menu_read_option();
		switch (option) {
		case 1:
			printf("Liveview: %s, result=%d, shutter_fault=%s, fps=%u, startup_skip=%u\n",
			       liveview_is_running() ? "running" : "stopped",
			       liveview_get_result(),
			       liveview_get_shutter_fault() ? "yes" : "no", liveview_get_fps(),
			       liveview_get_startup_skip_frames());
			{
				OUTPUT_ROUTE_STATUS status = output_route_status();
				printf("Output=%d (0 UVC, 1 MIPI DSI, 2 Both), DSI submitted=%u dropped=%u overruns=%u restarts=%u error=%d\n",
				       status.route, status.submitted, status.dropped, status.overruns, status.restarts, status.error);
				printf("MIPI source=%u, RAW skipped=%u\n", status.mipi_source, status.raw_skipped);
				printf("Test pattern=%u (0 Off)\n", display_test_pattern_get());
				print_cpld_status();
			}
			raw_profile_print();
			break;

		case 2:
			ret = liveview_control_menu_run();
			break;

		case 3:
			ret = liveview_shutter_control_menu_run();
			break;

		case 4:
			ret = liveview_request_snapshot();
			printf("Snapshot request %s\n", ret == 0 ? "ok" : "fail");
			break;

		case 5:
			ret = liveview_raw_recording_menu_run();
			break;

		case 6: {
			printf("Test pattern (0 Off, 1-%u switches all outputs to video, q to cancel)\n",
			       LIVEVIEW_TEST_PATTERN_MAX);
			int pattern = menu_read_option();
			if (pattern < 0) break;
			const char *error = liveview_remote_test_pattern((unsigned)pattern);
			if (error) printf("%s\n", error);
			else printf("Test pattern set to %d (0 Off)\n", pattern);
			break;
		}

        case 7: {
            LIVEVIEW_TONE_CURVE curve;
            const char *error = liveview_read_tone_curve(&curve);
            if (error) {
                printf("%s\n", error);
                break;
            }
            printf("Tone Curve ISP API readback, pipeline=%u, enable=%u, mode=%u, auto_sel=%u\n",
                (unsigned)curve.pipeline_id, curve.enabled, curve.mode, curve.auto_select);
            printf("AGC=%s, revision=%" PRIu64 ", manual LUT active=%s\n", curve.agc,
                curve.revision, curve.enabled && curve.manual ? "yes" : "no");
            if (curve.enabled && curve.manual && curve.revision)
                printf("Input normalization: u12=clamp((RAW12-%u)*%u,0,4095), packed x16\n",
                    curve.normalization_offset_dn, curve.normalization_gain);
            printf("Input Y/V blend (0=Y, 63=V):");
            for (unsigned i = 0; i < 9; ++i) printf(" %u", (unsigned)curve.input_yv_blend[i]);
            printf("\nManual LUT, X in normalized RAW12 coordinates (before x16), Y in 0..4095\n");
            printf("Table  Index     X     Y\n");
            for (unsigned i = 0; i < 65; ++i)
                printf("Left   %5u %5u %5u\n", i, i * 32U, (unsigned)curve.left[i]);
            for (unsigned i = 0; i < 17; ++i)
                printf("Right  %5u %5u %5u\n", i, 2048U + i * 128U, (unsigned)curve.right[i]);
            break;
        }

		case 8:
			cpld_menu_run();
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
