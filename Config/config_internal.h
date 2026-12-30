#ifndef CONFIG_CONFIG_INTERNAL_H
#define CONFIG_CONFIG_INTERNAL_H

#include "config_view.h"

#define SENSOR_OVERRIDE_OFF (-1)

/* Access mutable configuration under cfg_lock. The UART uses cfg_snapshot. */
extern APP_CONFIG_VALUES g_app_config;
extern int g_app_config_uploaded;
void cfg_lock(void);
void cfg_unlock(void);
size_t cfg_setting_index(const char *key);
int cfg_histogram_index(const char *key);
char *cfg_trim(char *str);
int cfg_parse_switch(const char *text, int *enabled);
int cfg_parse_tdc_reference_temperature(const char *text, int *temperature);
int cfg_store_pair(APP_CONFIG_VALUES *config, const char *key, const char *value);
void cfg_reset_sensor_overrides(APP_CONFIG_VALUES *config);
void cfg_initialize_from_runtime(void);
void cfg_profile_defaults(APP_CONFIG_VALUES *config);
int cfg_apply_runtime(const APP_CONFIG_VALUES *config);
int cfg_save_if_changed(const APP_CONFIG_VALUES *previous);
int cfg_update_text(const char *key, const char *value, OUTPUT_ERROR *error);
int app_config_update_text_impl(const char *key, const char *value_text, OUTPUT_ERROR *error);

#endif
