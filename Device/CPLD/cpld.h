#ifndef DEVICE_CPLD_H
#define DEVICE_CPLD_H

/* The application owns the active-low reset line across Liveview restarts. */
int cpld_init(void);
void cpld_deinit(void);

typedef struct {
    const char *mode, *level;
    unsigned delay_ms;
    int pending;
} CPLD_STATUS;

/* NULL reads state. AUTO/LOW/HIGH change the mode and return the same
 * locked snapshot. A failed write leaves the previous mode in charge. */
const char *cpld_control(const char *request, CPLD_STATUS *status);

/* Serialized by the DSI output path. Source changes keep the same timer. */
int cpld_dsi_start(void);
void cpld_frame_submitted(void);
int cpld_reset_failed(void);
int cpld_dsi_stop(void);

#endif
