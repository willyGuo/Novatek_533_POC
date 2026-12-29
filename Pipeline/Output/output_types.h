#ifndef OUTPUT_TYPES_H
#define OUTPUT_TYPES_H

/* Stored in CFG and shared by the menu and Virtual COM. */
enum {
    LIVEVIEW_OUTPUT_UVC = 0,
    LIVEVIEW_OUTPUT_DSI = 1,
    LIVEVIEW_OUTPUT_BOTH = 2
};

enum {
    LIVEVIEW_MIPI_VIDEO, LIVEVIEW_MIPI_SENSOR, LIVEVIEW_MIPI_TDC,
    LIVEVIEW_MIPI_NUC, LIVEVIEW_MIPI_FFC, LIVEVIEW_MIPI_BPR
};

/* One ticket per capture. The low bits select the source and the upper
 * bits invalidate queued frames after a route or source change. */
enum { MIPI_SOURCE_MASK = 7, MIPI_GENERATION = MIPI_SOURCE_MASK + 1 };

/* Owned by one settings request. Rollback and subsequent video submissions
 * must not replace the reason returned to the caller. */
typedef struct {
    const char *code;
    int result;
    unsigned width, height;
} OUTPUT_ERROR;

#endif
