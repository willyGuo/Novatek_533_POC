/* Application vocabulary. CFG keys and runtime entry points remain unchanged. */
#include "application_command.h"
#include <stdlib.h>
#include <string.h>

int parse_sensor_hex(const char *text, ATTO_SENSOR_FIELD field, unsigned fps, uint16_t *value)
{
    if (text[0] == '0' && (text[1] == 'x' || text[1] == 'X'))
        text += 2;

    size_t digits = strspn(text, "0123456789abcdefABCDEF");
    if (!digits || digits > 4 || text[digits])
        return -1;

    unsigned long parsed = strtoul(text, NULL, 16);
    if (!atto_sensor_valid(field, (long)parsed, fps))
        return -1;

    *value = (uint16_t)parsed;
    return 0;
}

const VCOM_APP_SETTING vcom_app_settings[] = {

#define CFG_SETTING(index, module, param, key, group, apply, low, high, step) \
    [index] = {#module, #param, #key},
#include "../../Config/config_settings.def"
#undef CFG_SETTING
};
const size_t vcom_app_setting_count = sizeof(vcom_app_settings)/sizeof(vcom_app_settings[0]);
const VCOM_APP_EXEC vcom_app_operations[] = {
    {"raw", "SNAPSHOT", VCOM_OP_RAW_SNAPSHOT, 0, 1},
    {"raw", "RECORD", VCOM_OP_RAW_RECORD, 2, 3},
    {"raw", "STOP", VCOM_OP_RAW_STOP, 0, 0},
    {"nuc", "START", VCOM_OP_NUC_START, 0, 0},
    {"nuc", "CAPTURE", VCOM_OP_NUC_CAPTURE, 1, 1},
    {"nuc", "FINISH", VCOM_OP_NUC_FINISH, 1, 1},
    {"nuc", "CANCEL", VCOM_OP_NUC_CANCEL, 0, 0},
    {"tdc", "CAPTURE", VCOM_OP_TDC_CAPTURE, 0, 1},
    {"tdc", "RELOAD", VCOM_OP_TDC_RELOAD, 0, 0},
    {"ffc", "RUN RAW", VCOM_OP_FFC_RUN_RAW, 0, 0},
    {"ffc", "RUN", VCOM_OP_FFC_RUN, 0, 0},
    {"ffc", "SHADING", VCOM_OP_FFC_SHADING, 0, 0},
    {"liveview", "RESTART", VCOM_OP_LIVEVIEW_RESTART, 0, 0},
    {"liveview", "TEST PATTERN", VCOM_OP_LIVEVIEW_TEST_PATTERN, 1, 1},
    {"firmware", "ENTER DFU", VCOM_OP_FIRMWARE_DFU, 0, 0},
};
const size_t vcom_app_operation_count = sizeof(vcom_app_operations)/sizeof(vcom_app_operations[0]);
const char *const vcom_app_modules[] = {
    "system", "liveview", "weighted_mapping", "percentile_linear",
    "bpr", "nuc", "ffc", "tdc",
    "gamma", "shutter", "cpld", "sensor", "lens", "raw", "firmware", "file"
};
const size_t vcom_app_module_count = sizeof(vcom_app_modules)/sizeof(vcom_app_modules[0]);
static int vcom_app_module_exists(const char *module)
{
    for (size_t i=0;i<vcom_app_module_count;++i)
        if (!strcmp(module,vcom_app_modules[i])) return 1;
    return 0;
}
static unsigned prefix_tokens(const char *prefix, char *const *words, unsigned count)
{
    unsigned matched=0;
    while (*prefix) {
        const char *end=strchr(prefix,' ');
        size_t size=end ? (size_t)(end-prefix) : strlen(prefix);
        if (matched==count || strlen(words[matched])!=size || strncmp(words[matched],prefix,size)) return 0;
        ++matched;
        if (!end) return matched;
        prefix=end+1;
    }
    return matched;
}
void vcom_app_parse(char *body,VCOM_APP_COMMAND *out)
{
    char *words[9],*save=NULL;
    unsigned count=0;
    *out = (VCOM_APP_COMMAND){.error = "BAD_REQUEST"};
    char *action=strtok_r(body," \t",&save);
    if (!action) return;
    if (!strcmp(action,"HELLO")) {
        if (!strtok_r(NULL," \t",&save)) out->kind=VCOM_APP_HELLO;
        return;
    }
    if (!strcmp(action,"FILE")) {
        out->kind=VCOM_APP_FILE;out->arguments[0]=save;return;
    }
    if (strcmp(action,"GET") && strcmp(action,"SET") && strcmp(action,"EXEC") && strcmp(action,"LIST")) {
        out->error="UNKNOWN_COMMAND";return;
    }
    words[count++]=action;
    for (char *p=strtok_r(NULL," \t",&save);p;p=strtok_r(NULL," \t",&save)) {
        if (count==sizeof(words)/sizeof(words[0])) return;
        words[count++]=p;
    }
    if (count<2U) return;
    out->module=words[1];
    if (!vcom_app_module_exists(out->module)) { out->error="UNKNOWN_MODULE";return; }
    if (!strcmp(words[0],"EXEC")) {
        for (size_t i=0;i<vcom_app_operation_count;++i) {
            const VCOM_APP_EXEC *op=&vcom_app_operations[i];
            if (strcmp(op->module,out->module)) continue;
            unsigned matched=prefix_tokens(op->operation,words+2,count-2U);
            if (!matched || count-2U-matched<op->minimum || count-2U-matched>op->maximum) continue;
            out->operation=op;
            unsigned argument_count = count - 2U - matched;
            for (unsigned j = 0; j < argument_count; ++j)
                out->arguments[j] = words[2U + matched + j];
            out->kind=VCOM_APP_EXECUTE;return;
        }
        return;
    }
    if (count<3U) return;
    out->parameter=words[2];
    if (!strcmp(words[0],"LIST")) {
        if (count!=3U) return;
        if (!strcmp(words[2],"settings")) out->kind=VCOM_APP_LIST_SETTINGS;
        else if (!strcmp(words[2],"commands")) out->kind=VCOM_APP_LIST_COMMANDS;
        else if (!strcmp(out->module,"system") && !strcmp(words[2],"modules")) out->kind=VCOM_APP_LIST_MODULES;
        else out->error="UNKNOWN_PARAMETER";
        return;
    }
    int writing=!strcmp(words[0],"SET");
    if (!strcmp(out->module,"gamma")) {
        int curve = !strcmp(out->parameter,"value");
        if (!writing && curve && count == 3U) {
            out->kind = VCOM_APP_GAMMA_VALUE;
            return;
        }
        if (writing && (curve || !strcmp(out->parameter,"preview"))) {
            if (count != 4U && count != 5U) return;
            out->kind = curve ? VCOM_APP_GAMMA_WRITE : VCOM_APP_GAMMA_PREVIEW;
            out->value = words[3];
            out->arguments[0] = count == 5U ? words[4] : NULL;
            return;
        }
    }
    if (count!=(writing ? 4U : 3U)) return;
    if (writing) out->value=words[3];
    for (size_t i=0;i<vcom_app_setting_count;++i) {
        const VCOM_APP_SETTING *setting=&vcom_app_settings[i];
        if (!strcmp(setting->module,out->module) && !strcmp(setting->parameter,out->parameter)) {
            out->setting=setting;out->kind=writing ? VCOM_APP_CFG_SET : VCOM_APP_CFG_GET;return;
        }
    }
    if (!strcmp(out->module,"gamma") && !strcmp(out->parameter,"enable"))
        out->kind=writing ? VCOM_APP_GAMMA_SET : VCOM_APP_GAMMA_GET;
    else if (!strcmp(out->module,"shutter") && !strcmp(out->parameter,"state"))
        out->kind=writing ? VCOM_APP_SHUTTER_SET : VCOM_APP_SHUTTER_GET;
    else if (!strcmp(out->module,"cpld") && !strcmp(out->parameter,"reset"))
        out->kind=writing ? VCOM_APP_CPLD_SET : VCOM_APP_CPLD_GET;
    else if (!writing && !strcmp(out->parameter,"status") &&
        (!strcmp(out->module,"system") || !strcmp(out->module,"liveview") || !strcmp(out->module,"nuc") ||
         !strcmp(out->module,"tdc") ||
         !strcmp(out->module,"ffc") || !strcmp(out->module,"raw"))) out->kind=VCOM_APP_STATUS;
    else if (!writing && !strcmp(out->module,"raw") && !strcmp(out->parameter,"points"))
        out->kind=VCOM_APP_RAW_POINTS;
    else if (!writing && !strcmp(out->module,"tdc") && !strcmp(out->parameter,"diagnostic"))
        out->kind=VCOM_APP_TDC_DIAGNOSTIC;
    else if (!writing && !strcmp(out->module,"liveview") && !strcmp(out->parameter,"tone_curve"))
        out->kind=VCOM_APP_TONE_CURVE;
    else if (!writing && !strcmp(out->parameter,"vtemp") && !strcmp(out->module,"sensor")) out->kind=VCOM_APP_SENSOR_VTEMP;
    else if (!writing && !strcmp(out->parameter,"temperature") && !strcmp(out->module,"sensor")) out->kind=VCOM_APP_SENSOR_TEMPERATURE;
    else if (!writing && !strcmp(out->parameter,"temperature") && !strcmp(out->module,"lens")) out->kind=VCOM_APP_LENS_TEMPERATURE;
    else if (!strcmp(out->module,"sensor")) {
        for (unsigned i = 0; i < ATTO_SENSOR_COUNT; ++i) {
            if (!strcmp(out->parameter, atto_sensor_specs[i].name)) {
                out->sensor = i;
                out->kind = writing ? VCOM_APP_SENSOR_SET : VCOM_APP_SENSOR_GET;
                return;
            }
        }
        out->error = "UNKNOWN_PARAMETER";
    } else out->error="UNKNOWN_PARAMETER";
}
