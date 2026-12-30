#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "virtual_com.h"
#include "vcom_protocol.h"

#include "../API/application_command.h"

#include "../../Config/app_config.h"
#include "../../Device/CPLD/cpld.h"

#include "../../Correction/TDC/tdc_diagnostic.h"

#include "../../Pipeline/liveview.h"
#include "../../app.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <inttypes.h>
#include <time.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdarg.h>
#include "command_json.h"
#include "../../Enhancement/Gamma/gamma_control.h"

int app_append(char *out,size_t capacity,size_t *used,const char *format,...)
{
    va_list args;
    va_start(args,format);
    int n=vsnprintf(out+*used,capacity-*used,format,args);
    va_end(args);
    if (n<0 || (size_t)n>=capacity-*used) return -1;
    *used+=(size_t)n;
    return 0;
}
static int app_json_value(const char *json,const char *key,char *out,size_t capacity)
{
    char pattern[64];
    snprintf(pattern,sizeof(pattern),"\"%s\":",key);
    const char *begin=strstr(json,pattern);
    if (!begin) return -1;
    begin+=strlen(pattern);
    const char *end=begin;
    if (*end=='"') {
        ++end;
        while (*end && *end!='"') { if (*end=='\\' && end[1]) ++end; ++end; }
        if (*end!='"') return -1;
        ++end;
    } else while (*end && *end!=',' && *end!='}') ++end;
    size_t size=(size_t)(end-begin);
    if (!size || size>=capacity) return -1;
    memcpy(out,begin,size);out[size]=0;return 0;
}
const APP_CONFIG_SETTING *app_cfg_descriptor(const char *key)
{
    for (size_t i=0;i<app_config_setting_count();++i) {
        const APP_CONFIG_SETTING *d=app_config_setting(i);
        if (!strcmp(d->key,key)) return d;
    }
    return NULL;
}
int app_runtime_value(const char *module,char *value,size_t capacity)
{
    char snapshot[1024],scalar[32];
    if (liveview_remote_status(snapshot,sizeof(snapshot)) ||
        app_json_value(snapshot,module,scalar,sizeof(scalar))) return -1;
    if (!strcmp(module,"gamma")) {
        if (strcmp(scalar,"true") && strcmp(scalar,"false")) return -1;
        return snprintf(value,capacity,"%s",!strcmp(scalar,"true") ? "1" : "0")<0 ? -1 : 0;
    }
    if (strcmp(scalar,"\"open\"") && strcmp(scalar,"\"closed\"") && strcmp(scalar,"\"unknown\"")) return -1;
    size_t size=strlen(scalar)-2U;
    if (size>=capacity) return -1;
    memcpy(value,scalar+1,size);value[size]=0;return 0;
}
static int app_setting_json(char *out,size_t capacity,size_t *used,const VCOM_APP_SETTING *s,int *first)
{
    const APP_CONFIG_SETTING *d=app_cfg_descriptor(s->key);
    char value[48];
    if (!d || app_config_get_text(s->key,value,sizeof(value))) return -1;
    if (app_append(out,capacity,used,
        "%s{\"key\":\"%s\",\"module\":\"%s\",\"parameter\":\"%s\",\"group\":\"%s\","
        "\"value\":\"%s\",\"min\":%.1f,\"max\":%.1f,\"step\":%.1f,\"apply\":\"%s\",\"persistent\":true%s}",
        *first ? "" : ",",s->key,s->module,s->parameter,d->group,value,
        d->minimum,d->maximum,d->step,d->apply,
        !strcmp(s->key,"bpr_correction") ? ",\"scope\":\"static\"" : "")) return -1;
    *first=0;return 0;
}
static void gamma_number(char *out, size_t size, int value)
{
    if (value) snprintf(out, size, "%d.%02d", value / 100, value % 100);
    else snprintf(out, size, "null");
}

static int append_gamma_curve(char *out, size_t capacity, size_t *used, const GAMMA_STATUS *s)
{
    char active[16], saved[16];
    gamma_number(active, sizeof(active), s->value);
    gamma_number(saved, sizeof(saved), s->saved_value);
    return app_append(out, capacity, used,
        ",\"curve\":{\"enabled\":%d,\"value\":%s,\"saved_enabled\":%d,\"saved_value\":%s,"
        "\"restart_required\":%s}", s->enabled, active, s->saved_enabled, saved,
        s->restart_required ? "true" : "false");
}

const char *app_gamma_json(const VCOM_APP_COMMAND *cmd, char *out, size_t capacity)
{
    GAMMA_STATUS status;
    int persist = cmd->kind == VCOM_APP_GAMMA_WRITE;
    if (cmd->kind == VCOM_APP_GAMMA_VALUE) {
        if (!gamma_curve_status(&status)) return "GAMMA_FAILED_OR_UNAVAILABLE";
        if (status.restart_required) return "GAMMA_RESTART_REQUIRED";
    } else {
        const char *error = gamma_edit_curve(cmd->value, cmd->arguments[0], persist, &status);
        if (error) return error;
    }
    size_t used = 0;
    int preview = cmd->kind == VCOM_APP_GAMMA_PREVIEW;
    char value[16];
    gamma_number(value, sizeof(value), preview ? status.value : status.saved_value);
    if (app_append(out,capacity,&used,
                   "{\"ok\":true,\"module\":\"gamma\",\"parameter\":\"%s\",\"value\":%s,"
                   "\"persistent\":%s",cmd->parameter,value,preview ? "false" : "true") ||
        append_gamma_curve(out,capacity,&used,&status) ||
        app_append(out,capacity,&used,"}")) return "GAMMA_RESPONSE_TOO_LARGE";
    return NULL;
}

/* GET, SET and the settings list share one atomic mode/level snapshot. */
static int append_cpld_fields(char *out,size_t capacity,size_t *used,const CPLD_STATUS *s)
{
    return app_append(out,capacity,used,
        "\"key\":\"cpld_reset\",\"module\":\"cpld\",\"parameter\":\"reset\","
        "\"value\":\"%s\",\"mode\":\"%s\",\"level\":\"%s\",\"delay_ms\":%u,"
        "\"pending\":%s,\"apply\":\"runtime_only\",\"persistent\":false",
        s->mode,s->mode,s->level,s->delay_ms,s->pending ? "true" : "false");
}

const char *app_cpld_json(const char *request,char *out,size_t capacity)
{
    CPLD_STATUS status;
    const char *error = cpld_control(request,&status);
    if (error) return error;
    size_t used=0;
    if (app_append(out,capacity,&used,"{\"ok\":true,") ||
        append_cpld_fields(out,capacity,&used,&status) ||
        app_append(out,capacity,&used,"}")) return "CPLD_RESPONSE_FAILED";
    return NULL;
}

static int app_runtime_json(char *out,size_t capacity,size_t *used,const char *module,int *first)
{
    char value[32];
    if (app_runtime_value(module,value,sizeof(value))) return -1;
    if (app_append(out,capacity,used,
        "%s{\"key\":\"%s\",\"module\":\"%s\",\"parameter\":\"%s\",\"group\":\"%s\","
        "\"value\":\"%s\",\"min\":0,\"max\":1,\"step\":1,\"apply\":\"runtime_only\",\"persistent\":false",
        *first ? "" : ",",module,module,!strcmp(module,"gamma") ? "enable" : "state",
        !strcmp(module,"gamma") ? "Display" : "Shutter",value)) return -1;
    GAMMA_STATUS status;
    if (!strcmp(module, "gamma") && gamma_curve_status(&status) &&
        append_gamma_curve(out, capacity, used, &status)) return -1;
    if (app_append(out, capacity, used, "}")) return -1;
    *first=0;return 0;
}
int app_list_settings(const char *module,char *out,size_t capacity)
{
    size_t used=0;int first=1,all=!strcmp(module,"system");
    if (app_append(out,capacity,&used,"{\"ok\":true,\"settings\":[")) return -1;
    for (size_t i=0;i<vcom_app_setting_count;++i) {
        const VCOM_APP_SETTING *s=&vcom_app_settings[i];
        if ((all || !strcmp(module,s->module)) && app_setting_json(out,capacity,&used,s,&first)) return -1;
    }
    if ((all || !strcmp(module,"gamma")) && app_runtime_json(out,capacity,&used,"gamma",&first)) return -1;
    if ((all || !strcmp(module,"shutter")) && app_runtime_json(out,capacity,&used,"shutter",&first)) return -1;
    if (all || !strcmp(module,"cpld")) {
        CPLD_STATUS status;
        cpld_control(NULL,&status);
        if (app_append(out,capacity,&used,"%s{\"group\":\"Liveview\",\"min\":0,\"max\":2,\"step\":1,",first ? "" : ",") ||
            append_cpld_fields(out,capacity,&used,&status) || app_append(out,capacity,&used,"}")) return -1;
    }
    return app_append(out,capacity,&used,"]}");
}
static const char *const app_read_commands[] = {
    "GET system status", "GET liveview status", "GET nuc status", "GET tdc status", "GET ffc status", "GET raw status",
    "GET raw points", "GET tdc diagnostic", "GET liveview tone_curve",
    "GET gamma value", "SET gamma preview <value|keep> [enable]", "SET gamma value <value|keep> [enable]",
    "GET gamma enable", "SET gamma enable <value>", "GET shutter state", "SET shutter state <value>",
    "GET cpld reset", "SET cpld reset <AUTO|LOW|HIGH>",
    "GET sensor temperature", "GET sensor vtemp", "GET lens temperature",
};
static const char *const app_file_commands[] = {
    "FILE BEGIN <type> <size> <crc32>", "FILE DATA <upload_id> <sequence> <hex>", "FILE END <upload_id>",
    "FILE GET <type>", "FILE READ <download_id> <sequence>", "FILE DONE <download_id>", "FILE ABORT <transfer_id>"
};
int app_list_item(char *out,size_t capacity,size_t *used,int *first,const char *text)
{
    if (app_append(out,capacity,used,"%s\"%s\"",*first ? "" : ",",text)) return -1;
    *first=0;return 0;
}
int app_list_commands(const char *module,char *out,size_t capacity)
{
    size_t used=0;int first=1,all=!strcmp(module,"system");char text[256];
    if (app_append(out,capacity,&used,"{\"ok\":true,\"commands\":[")) return -1;
    for (size_t i=0;i<vcom_app_setting_count;++i) {
        const VCOM_APP_SETTING *s=&vcom_app_settings[i];
        if (!all && strcmp(module,s->module)) continue;
        snprintf(text,sizeof(text),"GET %s %s",s->module,s->parameter);
        if (app_list_item(out,capacity,&used,&first,text)) return -1;
        snprintf(text,sizeof(text),"SET %s %s <value>",s->module,s->parameter);
        if (app_list_item(out,capacity,&used,&first,text)) return -1;
    }
    for (size_t i=0;i<sizeof(app_read_commands)/sizeof(app_read_commands[0]);++i) {
        const char *command=app_read_commands[i],*m=strchr(command,' ')+1;
        if ((all || (!strncmp(m,module,strlen(module)) && m[strlen(module)]==' ')) &&
            app_list_item(out,capacity,&used,&first,command)) return -1;
    }
    if (all || !strcmp(module, "sensor")) {
        for (unsigned i = 0; i < ATTO_SENSOR_COUNT; ++i) {
            const ATTO_SENSOR_SPEC *spec = &atto_sensor_specs[i];
            snprintf(text, sizeof(text), "GET sensor %s", spec->name);
            if (app_list_item(out, capacity, &used, &first, text)) return -1;
            snprintf(text, sizeof(text), "SET sensor %s <0x%04X-0x%04X>",
                     spec->name, (unsigned)spec->minimum, atto_sensor_max(i, LIVEVIEW_CAPTURE_FPS));
            if (app_list_item(out, capacity, &used, &first, text)) return -1;
        }
    }
    for (size_t i=0;i<vcom_app_operation_count;++i) {
        const VCOM_APP_EXEC *op=&vcom_app_operations[i];
        if (!all && strcmp(module,op->module)) continue;
        const char *arguments="";
        if (!strcmp(op->operation,"SNAPSHOT")) arguments=" [stage]";
        else if (!strcmp(op->operation,"RECORD")) arguments=" <stage> <count> [BPR]";
        else if (op->action == VCOM_OP_NUC_CAPTURE || op->action == VCOM_OP_NUC_FINISH) arguments=" <LOW|HIGH>";
        else if (op->action == VCOM_OP_LIVEVIEW_TEST_PATTERN) arguments=" <0-10>";
        snprintf(text,sizeof(text),"EXEC %s %s%s",op->module,op->operation,arguments);
        if (app_list_item(out,capacity,&used,&first,text)) return -1;
    }
    if (all || !strcmp(module,"file"))
        for (size_t i=0;i<sizeof(app_file_commands)/sizeof(app_file_commands[0]);++i)
            if (app_list_item(out,capacity,&used,&first,app_file_commands[i])) return -1;
    snprintf(text,sizeof(text),"LIST %s settings",module);
    if (app_list_item(out,capacity,&used,&first,text)) return -1;
    snprintf(text,sizeof(text),"LIST %s commands",module);
    if (app_list_item(out,capacity,&used,&first,text)) return -1;
    if (all && (app_list_item(out,capacity,&used,&first,"LIST system modules") ||
        app_list_item(out,capacity,&used,&first,"HELLO") ||
        app_list_item(out,capacity,&used,&first,"@0 ACK <transfer_id> OK|ERROR|RETRY"))) return -1;
    return app_append(out,capacity,&used,"]}");
}
const char *app_tone_curve_json(char *out, size_t capacity)
{
    LIVEVIEW_TONE_CURVE curve;
    const char *error = liveview_read_tone_curve(&curve);
    if (error) return error;
    size_t used = 0;
    if (app_append(out, capacity, &used,
        "{\"ok\":true,\"module\":\"liveview\",\"parameter\":\"tone_curve\",\"readback\":\"isp_api\","
        "\"pipeline_id\":%u,\"agc\":\"%s\",\"revision\":%" PRIu64 ",\"enabled\":%s,\"mode\":%u,"
        "\"manual_lut_active\":%s,\"auto_select\":%u,\"input_scale\":%s,"
        "\"normalization_offset_dn\":%u,\"normalization_gain\":%u,"
        "\"x_domain\":\"normalized_raw12_before_x16\",\"y_max\":4095,\"input_yv_blend\":[",
        (unsigned)curve.pipeline_id, curve.agc, curve.revision,
        curve.enabled ? "true" : "false", curve.mode,
        curve.enabled && curve.manual ? "true" : "false", curve.auto_select,
        curve.enabled && curve.manual && curve.revision ? "16" : "null",
        curve.normalization_offset_dn, curve.normalization_gain))
        return "TONE_CURVE_RESPONSE_TOO_LARGE";
    for (unsigned i = 0; i < 9; ++i)
        if (app_append(out, capacity, &used, "%s%u", i ? "," : "", (unsigned)curve.input_yv_blend[i]))
            return "TONE_CURVE_RESPONSE_TOO_LARGE";
    if (app_append(out, capacity, &used, "],\"manual_left\":[")) return "TONE_CURVE_RESPONSE_TOO_LARGE";
    for (unsigned i = 0; i < 65; ++i)
        if (app_append(out, capacity, &used, "%s[%u,%u]", i ? "," : "", i * 32U, (unsigned)curve.left[i]))
            return "TONE_CURVE_RESPONSE_TOO_LARGE";
    if (app_append(out, capacity, &used, "],\"manual_right\":[")) return "TONE_CURVE_RESPONSE_TOO_LARGE";
    for (unsigned i = 0; i < 17; ++i)
        if (app_append(out, capacity, &used, "%s[%u,%u]", i ? "," : "", 2048U + i * 128U, (unsigned)curve.right[i]))
            return "TONE_CURVE_RESPONSE_TOO_LARGE";
    return app_append(out, capacity, &used, "]}") ? "TONE_CURVE_RESPONSE_TOO_LARGE" : NULL;
}

const char *app_tdc_diagnostic_json(char *out, size_t capacity)
{
    TDC_DIAGNOSTIC result;
    const char *error = liveview_run_tdc_diagnostic(&result);
    if (error) return error;
    size_t used = 0;
    if (app_append(out, capacity, &used,
        "{\"ok\":true,\"diagnostic\":\"tdc_math\",\"synthetic\":true,\"gfx\":true,"
        "\"reference_c\":%g,\"sensor_c\":%g,\"lens_c\":%g,\"raw_in_dn\":%d,"
        "\"passed\":%u,\"total\":%u,\"points\":[",
        result.reference_c, result.sensor_c, result.lens_c, result.raw_in_dn,
        result.passed, TDC_DIAGNOSTIC_POINTS)) return "TDC_DIAGNOSTIC_RESPONSE_FAILED";
    for (unsigned i = 0; i < TDC_DIAGNOSTIC_POINTS; ++i) {
        const TDC_DIAGNOSTIC_POINT *p = &result.points[i];
        if (app_append(out, capacity, &used,
            "%s{\"point\":%u,\"sensor_k\":%g,\"lens_k\":%g,\"drift_dn\":%g,"
            "\"expected_drift_dn\":%g,\"correction_dn\":%d,\"expected_dn\":%d,"
            "\"predicted_raw_dn\":%d,\"gfx_raw_dn\":%d,\"pass\":%s}",
            i ? "," : "", i + 1, p->sensor_k, p->lens_k, p->drift_dn, p->expected_drift_dn,
            p->correction_dn, p->expected_dn, result.raw_in_dn - p->correction_dn,
            p->gfx_raw_dn, p->passed ? "true" : "false")) return "TDC_DIAGNOSTIC_RESPONSE_FAILED";
    }
    return app_append(out, capacity, &used, "]}") ? "TDC_DIAGNOSTIC_RESPONSE_FAILED" : NULL;
}

int app_status_json(const char *module,char *out,size_t capacity)
{
    if (!strcmp(module,"tdc")) return liveview_tdc_status(out,capacity);
    char snapshot[1024],value[256];size_t used=0;
    if (liveview_remote_status(snapshot,sizeof(snapshot))) return -1;
    if (!strcmp(module,"system")) {
        int n=snprintf(out,capacity,"{\"firmware\":\"%s\",%s",app_get_version(),snapshot+1);
        return n<0 || (size_t)n>=capacity ? -1 : 0;
    }
    const char *const liveview[]={"liveview","fps","liveview_mirror","pseudo_color_mode",
        "output_route_active","dsi_submitted","dsi_dropped","dsi_overruns","dsi_restarts","dsi_error","test_pattern",
        "mipi_source_active","mipi_raw_skipped","cpld_mode","cpld_level","cpld_pending",NULL};
    const char *const nuc[]={"nuc_active","nuc_table_loaded","nuc_phase",NULL};
    const char *const ffc[]={"ffc","ffc_ready","shutter_calibrating",NULL};
    const char *const raw[]={"capture_busy","recording","saved","skipped","target","reason",NULL};
    const char *const *keys=!strcmp(module,"liveview") ? liveview : !strcmp(module,"nuc") ? nuc : !strcmp(module,"ffc") ? ffc : raw;
    if (app_append(out,capacity,&used,"{\"ok\":true,\"module\":\"%s\"",module)) return -1;
    for (;*keys;++keys)
        if (!app_json_value(snapshot,*keys,value,sizeof(value)) && app_append(out,capacity,&used,",\"%s\":%s",*keys,value)) return -1;
    return app_append(out,capacity,&used,"}");
}
