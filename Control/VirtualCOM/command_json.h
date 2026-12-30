#ifndef CONTROL_VIRTUALCOM_COMMAND_JSON_H
#define CONTROL_VIRTUALCOM_COMMAND_JSON_H

#include "../../Config/app_config.h"
#include "../API/application_command.h"
int app_append(char *out,size_t capacity,size_t *used,const char *format,...);
const APP_CONFIG_SETTING *app_cfg_descriptor(const char *key);
const char *app_gamma_json(const VCOM_APP_COMMAND *cmd, char *out, size_t capacity);
const char *app_cpld_json(const char *request, char *out, size_t capacity);
int app_runtime_value(const char *module,char *value,size_t capacity);
int app_list_settings(const char *module,char *out,size_t capacity);
int app_list_item(char *out,size_t capacity,size_t *used,int *first,const char *text);
int app_list_commands(const char *module,char *out,size_t capacity);
const char *app_tone_curve_json(char *out, size_t capacity);
const char *app_tdc_diagnostic_json(char *out, size_t capacity);
int app_status_json(const char *module,char *out,size_t capacity);

#endif
