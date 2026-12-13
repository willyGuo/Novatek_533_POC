#ifndef APP_CONFIG_H
#define APP_CONFIG_H
#include <stddef.h>
#include <stdint.h>

typedef struct {
    const char *key, *group, *apply;
    double minimum, maximum, step;
} APP_CONFIG_SETTING;
size_t app_config_setting_count(void);
const APP_CONFIG_SETTING *app_config_setting(size_t index);
int app_config_get_text(const char *key,char *out,size_t capacity);
int app_config_update_text(const char *key,const char *value);
int app_config_set_remote(const char *key,const char *value);
const char *app_config_path(void);
#define APP_CONFIG_INVALID_FPS (-2)
/* Reject invalid fps before replacing the CFG. Apply saved values at startup. */
int app_config_install_file(const char *temporary);
int app_config_load(void);
int app_config_save(void);
/* Returns -1 when the CFG does not request a startup GSK override. */
int app_config_startup_gsk(void);
/* Apply and save GSK, returning NULL on success or an application error name. */
const char *app_config_set_sensor_gsk(uint16_t value);
int app_config_menu_run(void);
int app_config_update_int(const char *key, int value);
int app_config_get_int(const char *key, int *value);
void app_config_print_restart_required(void);

#endif
