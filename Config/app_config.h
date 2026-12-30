#ifndef APP_CONFIG_H
#define APP_CONFIG_H
#include <stddef.h>
#include <stdint.h>
#include "../Pipeline/Output/output_types.h"
#include "../Device/Sensor/ATTO640/atto640_register.h"

typedef struct {
    const char *key, *group, *apply;
    double minimum, maximum, step;
} APP_CONFIG_SETTING;
size_t app_config_setting_count(void);
const APP_CONFIG_SETTING *app_config_setting(size_t index);
int app_config_get_text(const char *key,char *out,size_t capacity);
int app_config_update_text(const char *key,const char *value);
int app_config_set_remote(const char *key,const char *value,OUTPUT_ERROR *error);
const char *app_config_path(void);
#define APP_CONFIG_INVALID_FPS (-2)
#define APP_CONFIG_INVALID_SENSOR (-3)
#define APP_CONFIG_INVALID_SETTING (-4)
/* Validate known settings and limits before replacing the CFG. */
int app_config_install_file(const char *temporary);
int app_config_load(void);
unsigned app_config_temporal_nr_strength(void);
unsigned app_config_spatial_nr_strength(void);
int app_config_save(void);
/* -1 means keep the sensor's initialized value. */
int app_config_startup_sensor(ATTO_SENSOR_FIELD field);
/* Return NULL on success, otherwise the sensor error suffix. */
const char *app_config_set_sensor(ATTO_SENSOR_FIELD field, uint16_t value, int persist);
int app_config_menu_run(void);
int app_config_disable_agc(void);
int app_config_update_int(const char *key, int value);
int app_config_get_int(const char *key, int *value);
void app_config_print_restart_required(void);

#endif
