#ifndef ENHANCEMENT_GAMMA_CONTROL_H
#define ENHANCEMENT_GAMMA_CONTROL_H

/* Values use hundredths. Zero denotes an automatic, separate or custom LUT. */
typedef struct {
    int enabled, value;
    int saved_enabled, saved_value;
    int restart_required;
} GAMMA_STATUS;

int gamma_curve_status(GAMMA_STATUS *status);
const char *gamma_edit_curve(const char *value, const char *enable, int persist,
                             GAMMA_STATUS *status);
/* Called under the Liveview lock after a successful ISP FILE END. */
void gamma_config_uploaded(void);

#endif
