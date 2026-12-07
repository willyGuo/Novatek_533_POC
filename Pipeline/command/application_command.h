#ifndef VCOM_APPLICATION_COMMAND_H
#define VCOM_APPLICATION_COMMAND_H

#include <stddef.h>
#include <stdint.h>
#include "command.h"

typedef struct { const char *module, *parameter, *key; } VCOM_APP_SETTING;
typedef struct { const char *module, *operation, *legacy; unsigned minimum, maximum; } VCOM_APP_EXEC;
typedef enum {
    VCOM_APP_LEGACY, VCOM_APP_INVALID, VCOM_APP_CFG_GET, VCOM_APP_CFG_SET,
    VCOM_APP_STATUS, VCOM_APP_GAMMA_GET, VCOM_APP_GAMMA_SET,
    VCOM_APP_SHUTTER_GET, VCOM_APP_SHUTTER_SET,
    VCOM_APP_SENSOR_TEMPERATURE, VCOM_APP_LENS_TEMPERATURE,
    VCOM_APP_GSK_GET, VCOM_APP_GSK_SET,
    VCOM_APP_LIST_MODULES, VCOM_APP_LIST_COMMANDS, VCOM_APP_LIST_SETTINGS,
    VCOM_APP_EXECUTE
} VCOM_APP_KIND;
typedef struct {
    VCOM_APP_KIND kind;
    const VCOM_APP_SETTING *setting;
    const char *module, *parameter, *value, *error;
    char legacy[COMMAND_LINE_MAX + 1U];
} VCOM_APP_COMMAND;

extern const VCOM_APP_SETTING vcom_app_settings[];
extern const size_t vcom_app_setting_count;
extern const VCOM_APP_EXEC vcom_app_operations[];
extern const size_t vcom_app_operation_count;
extern const char *const vcom_app_modules[];
extern const size_t vcom_app_module_count;
int vcom_app_module_exists(const char *module);
int parse_gsk_hex(const char *text, uint16_t *value);
/* Mutates body; decoded token pointers remain valid while body exists. */
void vcom_app_parse(char *body, VCOM_APP_COMMAND *command);

#endif
