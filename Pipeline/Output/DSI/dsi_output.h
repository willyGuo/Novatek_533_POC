#ifndef DSI_OUTPUT_H
#define DSI_OUTPUT_H

#include "hdal.h"
#include "../output_types.h"

/* Read-only probe of the active module, independent of the saved source. */
enum { DSI_PANEL_MISSING = -1, DSI_PANEL_UNREADABLE = -2 };
int dsi_output_panel_mode(void);
HD_RESULT dsi_output_check_panel(OUTPUT_ERROR *error);

/* Serialized by output_route. Stop releases partial starts and can be retried. */
HD_RESULT dsi_output_start(int raw, OUTPUT_ERROR *error);
HD_RESULT dsi_output_stop(void);
int dsi_output_started(void);
HD_RESULT dsi_output_push(const HD_VIDEO_FRAME *frame, unsigned pattern);

#endif
