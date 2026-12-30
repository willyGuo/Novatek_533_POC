#ifndef VCOM_APPLICATION_COMMAND_H
#define VCOM_APPLICATION_COMMAND_H

#include <stddef.h>
#include <stdint.h>
#include "../../Device/Sensor/ATTO640/atto640_register.h"

typedef struct { const char *module, *parameter, *key; } VCOM_APP_SETTING;
typedef enum {
    VCOM_OP_RAW_SNAPSHOT, VCOM_OP_RAW_RECORD, VCOM_OP_RAW_STOP,
    VCOM_OP_NUC_START, VCOM_OP_NUC_CAPTURE, VCOM_OP_NUC_FINISH, VCOM_OP_NUC_CANCEL,
    VCOM_OP_TDC_CAPTURE, VCOM_OP_TDC_RELOAD,
    VCOM_OP_FFC_RUN_RAW, VCOM_OP_FFC_RUN, VCOM_OP_FFC_SHADING,
    VCOM_OP_LIVEVIEW_RESTART, VCOM_OP_LIVEVIEW_TEST_PATTERN, VCOM_OP_FIRMWARE_DFU
} VCOM_APP_OPERATION;
typedef struct {
    const char *module, *operation;
    VCOM_APP_OPERATION action;
    unsigned minimum, maximum;
} VCOM_APP_EXEC;
typedef enum {
    VCOM_APP_INVALID, VCOM_APP_HELLO, VCOM_APP_FILE, VCOM_APP_CFG_GET, VCOM_APP_CFG_SET,
    VCOM_APP_STATUS, VCOM_APP_TONE_CURVE, VCOM_APP_TDC_DIAGNOSTIC, VCOM_APP_RAW_POINTS,
    VCOM_APP_GAMMA_GET, VCOM_APP_GAMMA_SET,
    VCOM_APP_GAMMA_VALUE, VCOM_APP_GAMMA_PREVIEW, VCOM_APP_GAMMA_WRITE,
    VCOM_APP_SHUTTER_GET, VCOM_APP_SHUTTER_SET,
    VCOM_APP_CPLD_GET, VCOM_APP_CPLD_SET,
    VCOM_APP_SENSOR_TEMPERATURE, VCOM_APP_LENS_TEMPERATURE, VCOM_APP_SENSOR_VTEMP,
    VCOM_APP_SENSOR_GET, VCOM_APP_SENSOR_SET,
    VCOM_APP_LIST_MODULES, VCOM_APP_LIST_COMMANDS, VCOM_APP_LIST_SETTINGS,
    VCOM_APP_EXECUTE
} VCOM_APP_KIND;
typedef struct {
    VCOM_APP_KIND kind;
    ATTO_SENSOR_FIELD sensor;
    const VCOM_APP_SETTING *setting;
    const char *module, *parameter, *value, *error;
    const VCOM_APP_EXEC *operation;
    char *arguments[3];
} VCOM_APP_COMMAND;

extern const VCOM_APP_SETTING vcom_app_settings[];
extern const size_t vcom_app_setting_count;
extern const VCOM_APP_EXEC vcom_app_operations[];
extern const size_t vcom_app_operation_count;
extern const char *const vcom_app_modules[];
extern const size_t vcom_app_module_count;
int parse_sensor_hex(const char *text, ATTO_SENSOR_FIELD field, unsigned fps, uint16_t *value);
/* Mutates body; decoded token pointers remain valid while body exists. */
void vcom_app_parse(char *body, VCOM_APP_COMMAND *command);

#endif
