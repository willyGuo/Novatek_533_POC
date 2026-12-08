/* Application vocabulary. CFG keys and runtime entry points remain unchanged. */
#include "application_command.h"
#include "../../Driver/I2C/i2c.h"
#include <stdlib.h>
#include <string.h>

int parse_gsk_hex(const char *text, uint16_t *value)
{
    if (text[0] == '0' && (text[1] == 'x' || text[1] == 'X'))
        text += 2;

    size_t digits = strspn(text, "0123456789abcdefABCDEF");
    if (!digits || digits > 4 || text[digits])
        return -1;

    unsigned long parsed = strtoul(text, NULL, 16);
    if (parsed > ATTO_GSK_MAX)
        return -1;

    *value = (uint16_t)parsed;
    return 0;
}

const VCOM_APP_SETTING vcom_app_settings[] = {
    {"liveview", "fps", "fps"},
    {"liveview", "output_mode", "output_mode"},
    {"liveview", "mirror", "liveview_mirror"},
    {"liveview", "pseudo_color_mode", "pseudo_color_mode"},
    {"liveview", "startup_skip_frames", "startup_skip_frames"},
    {"liveview", "runtime_skip_frames", "runtime_skip_frames"},
    {"weighted_mapping", "enable", "agc_weighted_enable"},
    {"weighted_mapping", "clip_limit", "agc_weighted_clip_limit"},
    {"weighted_mapping", "gain_limit", "agc_weighted_gain_limit"},
    {"weighted_mapping", "gain_limit_low", "agc_weighted_gain_limit_low"},
    {"weighted_mapping", "gain_limit_high_span_dn", "agc_weighted_gain_limit_high_span_dn"},
    {"weighted_mapping", "fast_optimize_enable", "agc_weighted_fast_optimize_enable"},
    {"weighted_mapping", "fast_optimize_strength_percent", "agc_weighted_fast_optimize_strength_percent"},
    {"weighted_mapping", "band_weight", "agc_weighted_band_weight"},
    {"weighted_mapping", "band_low_percentile", "agc_weighted_band_low_percentile"},
    {"weighted_mapping", "band_high_percentile", "agc_weighted_band_high_percentile"},
    {"percentile_linear", "enable", "agc_histogram_p1_p99_enable"},
    {"percentile_linear", "percentile_low", "agc_histogram_p1_p99_percentile_low"},
    {"percentile_linear", "percentile_high", "agc_histogram_p1_p99_percentile_high"},
    {"percentile_linear", "temporal_previous_percent", "agc_histogram_p1_p99_temporal_previous_percent"},
    {"percentile_linear", "minimum_span_dn", "agc_histogram_p1_p99_minimum_span_dn"},
    {"spatial_mean", "enable", "raw_temporal_denoise_spatial_enable"},
    {"spatial_mean", "kernel_size", "raw_temporal_denoise_spatial_kernel_size"},
    {"temporal_basic", "enable", "raw_temporal_denoise_legacy_enable"},
    {"temporal_basic", "threshold_dn", "raw_temporal_denoise_threshold_dn"},
    {"temporal_basic", "history_shift", "raw_temporal_denoise_history_shift"},
    {"temporal_basic", "history_limit_dn", "raw_temporal_denoise_legacy_history_limit_dn"},
    {"temporal_motion", "enable", "raw_temporal_denoise_motion_protection_enable"},
    {"temporal_motion", "history_permille", "raw_temporal_denoise_motion_history_permille"},
    {"temporal_motion", "strong_threshold_dn", "raw_temporal_denoise_motion_strong_threshold_dn"},
    {"temporal_motion", "hysteresis_dn", "raw_temporal_denoise_motion_hysteresis_dn"},
    {"temporal_motion", "hold_frames", "raw_temporal_denoise_motion_hold_frames"},
    {"temporal_motion", "history_limit_dn", "raw_temporal_denoise_motion_history_limit_dn"},
    {"bpr", "enable", "bpr_correction"},
    {"bpr", "threshold", "bpr_threshold"},
    {"nuc", "enable", "nuc_correction"},
    {"ffc", "enable", "ffc_correction"},
    {"ffc", "startup_enable", "ffc_startup_enable"},
    {"ffc", "shading_enable", "ffc_shading_enable"},
    {"ffc", "interval_sec", "shutter_interval_sec"},
    {"ffc", "close_wait_ms", "shutter_close_wait_ms"},
    {"tdc", "sensor_enable", "tdc_sensor_enable"},
    {"tdc", "lens_enable", "tdc_lens_enable"},
    {"tdc", "interval_sec", "tdc_interval_sec"},
    {"tdc", "sensor_reference_temperature_c", "tdc_sensor_reference_temperature_c"},
    {"tdc", "lens_reference_temperature_c", "tdc_lens_reference_temperature_c"},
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
    {"tdc", "CAPTURE", VCOM_OP_TDC_CAPTURE, 0, 0},
    {"tdc", "RELOAD", VCOM_OP_TDC_RELOAD, 0, 0},
    {"ffc", "RUN RAW", VCOM_OP_FFC_RUN_RAW, 0, 0},
    {"ffc", "RUN", VCOM_OP_FFC_RUN, 0, 0},
    {"ffc", "SHADING", VCOM_OP_FFC_SHADING, 0, 0},
    {"liveview", "RESTART", VCOM_OP_LIVEVIEW_RESTART, 0, 0},
    {"firmware", "ENTER DFU", VCOM_OP_FIRMWARE_DFU, 0, 0},
};
const size_t vcom_app_operation_count = sizeof(vcom_app_operations)/sizeof(vcom_app_operations[0]);
const char *const vcom_app_modules[] = {
    "system", "liveview", "weighted_mapping", "percentile_linear", "spatial_mean",
    "temporal_basic", "temporal_motion", "bpr", "nuc", "ffc", "tdc",
    "gamma", "shutter", "sensor", "lens", "raw", "firmware", "file"
};
const size_t vcom_app_module_count = sizeof(vcom_app_modules)/sizeof(vcom_app_modules[0]);
int vcom_app_module_exists(const char *module)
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
    memset(out,0,sizeof(*out));
    out->kind=VCOM_APP_INVALID;out->error="BAD_REQUEST";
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
        if (count==9U) { out->kind=VCOM_APP_INVALID;out->error="BAD_REQUEST";return; }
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
            out->argument_count=count-2U-matched;
            for (unsigned j=0;j<out->argument_count;++j)
                out->arguments[j]=words[2U+matched+j];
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
    else if (!writing && !strcmp(out->parameter,"status") &&
        (!strcmp(out->module,"system") || !strcmp(out->module,"liveview") || !strcmp(out->module,"nuc") ||
         !strcmp(out->module,"tdc") ||
         !strcmp(out->module,"ffc") || !strcmp(out->module,"raw"))) out->kind=VCOM_APP_STATUS;
    else if (!writing && !strcmp(out->module,"tdc") && !strcmp(out->parameter,"diagnostic"))
        out->kind=VCOM_APP_TDC_DIAGNOSTIC;
    else if (!writing && !strcmp(out->parameter,"temperature") && !strcmp(out->module,"sensor")) out->kind=VCOM_APP_SENSOR_TEMPERATURE;
    else if (!writing && !strcmp(out->parameter,"temperature") && !strcmp(out->module,"lens")) out->kind=VCOM_APP_LENS_TEMPERATURE;
    else if (!strcmp(out->parameter,"gsk") && !strcmp(out->module,"sensor"))
        out->kind=writing ? VCOM_APP_GSK_SET : VCOM_APP_GSK_GET;
    else out->error="UNKNOWN_PARAMETER";
}
