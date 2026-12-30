"""Actual C Application API 2 parsing, dispatch and framing with host adapters."""
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import tempfile
import zlib

from test_virtual_com import HARNESS, ROOT, TDC_DIAGNOSTIC_SOURCE

CONFIG = r'''
#include "Control/API/application_command.h"
#define CFG_SETTING_COUNT 36
static APP_CONFIG_SETTING fixture_settings[CFG_SETTING_COUNT];
static char fixture_values[CFG_SETTING_COUNT][48], last_key[128];
static int gamma_enabled;
static const char *shutter_value="open";
size_t app_config_setting_count(void) { return CFG_SETTING_COUNT; }
const APP_CONFIG_SETTING *app_config_setting(size_t i) { assert(i<CFG_SETTING_COUNT);return fixture_settings+i; }
int app_config_get_text(const char *key,char *p,size_t n) {
    for (size_t i=0;i<CFG_SETTING_COUNT;++i) if (!strcmp(key,fixture_settings[i].key)) {
        snprintf(p,n,"%s",fixture_values[i]);return 0;
    }
    return -1;
}
int app_config_set_remote(const char *key,const char *value,OUTPUT_ERROR *error) {
    if (!strcmp(key,"mipi_source") && !strcmp(value,"5")) {
        *error=(OUTPUT_ERROR){"MIPI_OUTPUT_SIZE_MISMATCH",-1,640,480};
        return -1;
    }
    for (size_t i=0;i<CFG_SETTING_COUNT;++i) if (!strcmp(key,fixture_settings[i].key)) {
        char *end;double parsed=strtod(value,&end);
        if (end==value || *end || parsed<fixture_settings[i].minimum || parsed>fixture_settings[i].maximum) return -1;
        snprintf(fixture_values[i],sizeof(fixture_values[i]),"%s",value);
        snprintf(last_key,sizeof(last_key),"%s",key);return 0;
    }
    return -1;
}
'''
STATUS = r'''
static unsigned test_pattern;
static int pattern_liveview_running = 1;
const char *liveview_remote_test_pattern(unsigned pattern) {
    if (pattern > LIVEVIEW_TEST_PATTERN_MAX) return "INVALID_TEST_PATTERN";
    if (!pattern_liveview_running) return "LIVEVIEW_REQUIRED";
    test_pattern = pattern;
    return NULL;
}
int liveview_remote_status(char *p,size_t n) {
    snprintf(p,n,"{\"ok\":true,\"liveview\":true,\"fps\":30,\"liveview_mirror\":0,\"pseudo_color_mode\":0,"
        "\"output_route_active\":2,\"dsi_submitted\":123,\"dsi_dropped\":4,\"dsi_overruns\":3,\"dsi_restarts\":1,\"dsi_error\":0,\"test_pattern\":%u,\"mipi_source_active\":3,\"mipi_raw_skipped\":6,"
        "\"agc\":\"weighted\",\"gamma\":%s,\"ffc\":true,\"ffc_ready\":true,\"capture_busy\":false,"
        "\"nuc_active\":true,\"nuc_table_loaded\":true,\"nuc_phase\":%d,\"recording\":false,"
        "\"shutter\":\"%s\",\"shutter_calibrating\":false,\"saved\":0,\"skipped\":0,\"target\":30,\"reason\":\"\"}",
        test_pattern,gamma_enabled ? "true" : "false",nuc_phase,shutter_value);
    return 0;
}
'''
TEST = r'''
#include "Enhancement/Gamma/gamma.h"
#include "Enhancement/Gamma/gamma_profile.h"
#include "vendor_isp.h"
#include <math.h>
static int sensor_failure,lens_failure,sensor_reads,lens_reads;
static float sensor_value=31.125f,lens_value=-5.0625f;
int sensor_temp_read(float *out) { ++sensor_reads;*out=sensor_value;return sensor_failure; }
int lens_temp_read(float *out) { ++lens_reads;*out=lens_value;return lens_failure; }
int main(int argc,char **argv)
{
    assert(argc==2 && vcom_app_setting_count==CFG_SETTING_COUNT);
    GAMMA_PROFILE base = {.enable=1};
    gamma_generate(&base,70);
    mock_isp.gamma.enable=1;
    mock_isp.gamma.mode=IQ_OP_TYPE_MANUAL;
    memcpy(mock_isp.gamma.manual_lut,base.lut,sizeof(base.lut));
    assert(gamma_init_from_isp()==HD_OK);
    for (size_t i=0;i<CFG_SETTING_COUNT;++i) {
        fixture_settings[i]=(APP_CONFIG_SETTING){vcom_app_settings[i].key,"Test","frame",0,4095,1};
        if (!strcmp(vcom_app_settings[i].key,"tdc_sensor_reference_temperature_c") ||
            !strcmp(vcom_app_settings[i].key,"tdc_lens_reference_temperature_c"))
            fixture_settings[i]=(APP_CONFIG_SETTING){vcom_app_settings[i].key,"TDC","immediate",-40,125,0.1};
        if (!strcmp(vcom_app_settings[i].key,"tdc_sensor_enable") || !strcmp(vcom_app_settings[i].key,"tdc_lens_enable"))
            fixture_settings[i]=(APP_CONFIG_SETTING){vcom_app_settings[i].key,"TDC","immediate",0,1,1};
        if (!strcmp(vcom_app_settings[i].key,"output_route"))
            fixture_settings[i]=(APP_CONFIG_SETTING){vcom_app_settings[i].key,"Liveview","frame",0,2,1};
        if (!strcmp(vcom_app_settings[i].key,"temporal_nr_strength") || !strcmp(vcom_app_settings[i].key,"spatial_nr_strength"))
            fixture_settings[i]=(APP_CONFIG_SETTING){vcom_app_settings[i].key,"Display","frame",0,3,1};
        if (!strcmp(vcom_app_settings[i].module,"bpr"))
            fixture_settings[i]=(APP_CONFIG_SETTING){vcom_app_settings[i].key,"BPR","immediate",0,1,1};
        strcpy(fixture_values[i],"1");
    }
    assert(!cpld_init());
    assert(!virtual_com_start());virtual_com_link_up();
    rx("@6700 SET cpld reset HIGH\r\n");wait_reply(6700,"HELLO_REQUIRED");assert(!mock_reset);
    rx("@1 GET sensor temperature\r\n");wait_reply(1,"HELLO_REQUIRED");
    assert(!sensor_reads && !lens_reads);
    rx("@2 HELLO\r\n");wait_reply(2,"\"protocol\":1");assert(!strstr(reply,"command_api"));
    assert(strstr(reply,"\"sensor_temperature\":true") && strstr(reply,"\"lens_temperature\":true"));
    assert(strstr(reply,"\"tdc_raw_calibration\":true") && strstr(reply,"\"tdc_sensor\":"));
    assert(strstr(reply,"\"tdc_capture_component\":true"));
    assert(strstr(reply,"\"sensor_vtemp\":true"));
    rx("@6701 GET cpld reset\r\n");wait_reply(6701,"\"mode\":\"AUTO\"");
    rx("@6702 SET cpld reset HIGH\r\n");wait_reply(6702,"\"level\":\"HIGH\"");assert(mock_reset);
    uart_reset_option=2; cpld_menu_run(); assert(!mock_reset);
    rx("@6703 GET cpld reset\r\n");wait_reply(6703,"\"mode\":\"LOW\"");
    mock_gpio_fault=1;
    rx("@6704 SET cpld reset HIGH\r\n");wait_reply(6704,"CPLD_GPIO_FAILED");
    mock_gpio_fault=0;
    rx("@6705 SET cpld reset high\r\n");wait_reply(6705,"INVALID_CPLD_MODE");
    rx("@6706 SET cpld reset LOW extra\r\n");wait_reply(6706,"BAD_REQUEST");
    rx("@6707 GET cpld reset\r\n");wait_reply(6707,"\"mode\":\"LOW\"");assert(!mock_reset);
    uart_reset_option=3; cpld_menu_run(); assert(mock_reset);
    rx("@6708 GET cpld reset\r\n");wait_reply(6708,"\"mode\":\"HIGH\"");
    rx("@6709 SET cpld reset LOW\r\n");wait_reply(6709,"\"level\":\"LOW\"");assert(!mock_reset);
    rx("@6710 SET cpld reset AUTO\r\n");wait_reply(6710,"\"mode\":\"AUTO\"");
    rx("@6711 LIST cpld commands\r\n");wait_reply(6711,"GET cpld reset");
    rx("@6712 LIST cpld settings\r\n");wait_reply(6712,"cpld_reset");
    rx("@760 LIST sensor commands\r\n");wait_reply(760,"GET sensor vtemp");
    rx("@761 GET sensor vtemp\r\n");wait_reply(761,"\"value\":49.2180");
    assert(strstr(reply,"\"parameter\":\"vtemp\"") && strstr(reply,"\"unit\":\"C\""));
    assert(strstr(reply,"\"frames\":30") && strstr(reply,"\"age_ms\":12"));
    vtemp_failure=1;
    rx("@762 GET sensor vtemp\r\n");wait_reply(762,"VTEMP_UNAVAILABLE");
    assert(!strstr(reply,"\"value\"") && !sensor_reads && !lens_reads);
    rx("@763 SET sensor vtemp 1\r\n");wait_reply(763,"UNKNOWN_PARAMETER");
    rx("@764 GET sensor vtemp extra\r\n");wait_reply(764,"BAD_REQUEST");
    rx("@170 LIST tdc commands\r\n");wait_reply(170,"EXEC tdc CAPTURE");
    assert(!strstr(reply,"EXEC tdc CAPTURE <LOW|HIGH>"));
    assert(strstr(reply,"GET tdc diagnostic"));
    rx("@174 GET tdc diagnostic\r\n");wait_reply(174,"\"passed\":10");
    rx("@175 GET tdc diagnostic extra\r\n");wait_reply(175,"BAD_REQUEST");
    mock_gfx_fault=1;
    rx("@176 GET tdc diagnostic\r\n");wait_reply(176,"\"passed\":9");
    mock_gfx_fault=0;
    mock_tdc_ready=0;
    rx("@177 GET tdc diagnostic\r\n");wait_reply(177,"TDC_DIAGNOSTIC_LIVEVIEW_REQUIRED");
    mock_tdc_ready=1;
    rx("@6000 LIST liveview commands\r\n");wait_reply(6000,"GET liveview tone_curve");
    assert(strstr(reply,"EXEC liveview TEST PATTERN <0-10>"));
    rx("@6110 EXEC liveview TEST PATTERN 7\r\n");wait_reply(6110,"\"test_pattern\":7");
    assert(strstr(reply,"\"persistent\":false"));
    rx("@6111 GET liveview status\r\n");wait_reply(6111,"\"test_pattern\":7");
    rx("@6112 EXEC liveview TEST PATTERN 11\r\n");wait_reply(6112,"INVALID_TEST_PATTERN");
    rx("@6113 EXEC liveview TEST PATTERN a\r\n");wait_reply(6113,"INVALID_TEST_PATTERN");
    rx("@6114 EXEC liveview TEST PATTERN\r\n");wait_reply(6114,"BAD_REQUEST");
    rx("@6115 EXEC liveview TEST PATTERN 0\r\n");wait_reply(6115,"\"test_pattern\":0");
    pattern_liveview_running=0;
    rx("@6116 EXEC liveview TEST PATTERN 10\r\n");wait_reply(6116,"LIVEVIEW_REQUIRED");
    pattern_liveview_running=1;
    rx("@6101 GET liveview performance\r\n");wait_reply(6101,"UNKNOWN_PARAMETER");
    rx("@6001 GET liveview tone_curve\r\n");wait_reply(6001,"\"manual_right\"");
    tone_read_state=1;
    rx("@6002 GET liveview tone_curve\r\n");wait_reply(6002,"TONE_CURVE_LIVEVIEW_REQUIRED");
    tone_read_state=2;
    rx("@6003 GET liveview tone_curve\r\n");wait_reply(6003,"TONE_CURVE_READ_FAILED");
    tone_read_state=3;
    rx("@6004 GET liveview tone_curve\r\n");wait_reply(6004,"\"manual_lut_active\":false");
    tone_read_state=4;
    rx("@6005 GET liveview tone_curve\r\n");wait_reply(6005,"\"manual_lut_active\":false");
    tone_read_state=0;
    rx("@6006 GET liveview tone_curve extra\r\n");wait_reply(6006,"BAD_REQUEST");
    rx("@6007 SET liveview tone_curve 1\r\n");wait_reply(6007,"UNKNOWN_PARAMETER");
    rx("@171 GET tdc status\r\n");wait_reply(171,"\"tdc_active\":false");
    rx("@172 EXEC tdc CAPTURE\r\n");wait_reply(172,"\"sensor_c\":31.125");
    assert(strstr(reply,"\"lens_c\":-5.0625"));
    rx("@178 EXEC tdc CAPTURE SENSOR\r\n");wait_reply(178,"\"sensor_c\":31.125");
    assert(strstr(reply,"\"lens_c\":null"));
    rx("@179 EXEC tdc CAPTURE LENS\r\n");wait_reply(179,"\"lens_c\":-5.0625");
    assert(strstr(reply,"\"sensor_c\":null"));
    rx("@180 EXEC tdc CAPTURE BOTH\r\n");wait_reply(180,"BAD_TDC_REQUEST");
    rx("@173 EXEC tdc RELOAD\r\n");wait_reply(173,"\"apply\":\"loaded\"");
    rx("@9011 SET liveview mipi_source 5\r\n");wait_reply(9011,"MIPI_OUTPUT_SIZE_MISMATCH");
    rx("@9012 SET liveview mipi_raw_fps 30\r\n");wait_reply(9012,"UNKNOWN_PARAMETER");
    char line[1025],expected[256];uint32_t id=200;
    for (size_t i=0;i<CFG_SETTING_COUNT;++i) {
        const VCOM_APP_SETTING *s=&vcom_app_settings[i];
        snprintf(line,sizeof(line),"@%u SET %s %s %s\r\n",++id,s->module,s->parameter,!strcmp(s->key,"fps")?"60":"1");
        rx(line);wait_reply(id,"\"persistent\":true");assert(!strcmp(last_key,s->key));
        snprintf(line,sizeof(line),"@%u GET %s %s\r\n",++id,s->module,s->parameter);
        snprintf(expected,sizeof(expected),"\"key\":\"%s\"",s->key);
        rx(line);wait_reply(id,expected);
    }
    rx("@6034 SET bpr enable 0\r\n");wait_reply(6034,"\"key\":\"bpr_correction\"");
    rx("@6035 GET bpr runtime_enable\r\n");wait_reply(6035,"\"value\":\"1\"");
    rx("@6030 SET bpr runtime_enable 0\r\n");wait_reply(6030,"\"apply\":\"immediate\"");
    assert(!strcmp(last_key,"runtime_bpr_enable"));
    rx("@6031 GET bpr runtime_enable\r\n");wait_reply(6031,"\"value\":\"0\"");
    rx("@6032 SET bpr threshold 15\r\n");wait_reply(6032,"UNKNOWN_PARAMETER");
    rx("@6033 GET bpr threshold\r\n");wait_reply(6033,"UNKNOWN_PARAMETER");
    rx("@6020 SET liveview runtime_skip_frames 1\r\n");wait_reply(6020,"UNKNOWN_PARAMETER");
    rx("@6021 GET liveview runtime_skip_frames\r\n");wait_reply(6021,"UNKNOWN_PARAMETER");
    rx("@152 SET liveview sensor_fps 60\r\n");wait_reply(152,"UNKNOWN_PARAMETER");
    rx("@153 GET liveview sensor_fps\r\n");wait_reply(153,"UNKNOWN_PARAMETER");
    rx("@187 SET liveview output_mode 1\r\n");wait_reply(187,"UNKNOWN_PARAMETER");
    rx("@188 GET weighted_mapping fast_optimize_enable\r\n");wait_reply(188,"UNKNOWN_PARAMETER");
    rx("@189 SET weighted_mapping fast_optimize_strength_percent 100\r\n");wait_reply(189,"UNKNOWN_PARAMETER");
    rx("@6010 GET weighted_mapping lut_update_interval_frames\r\n");wait_reply(6010,"UNKNOWN_PARAMETER");
    rx("@6011 SET percentile_linear lut_update_interval_frames 8\r\n");wait_reply(6011,"UNKNOWN_PARAMETER");
    rx("@100 LIST system modules\r\n");wait_reply(100,"weighted_mapping");
    rx("@101 LIST system settings\r\n");wait_reply(101,"\"persistent\":false");
    rx("@702 SET weighted_mapping cdf_mode 1\r\n");wait_reply(702,"UNKNOWN_PARAMETER");
    rx("@703 GET weighted_mapping cdf_mode\r\n");wait_reply(703,"UNKNOWN_PARAMETER");
    rx("@704 SET weighted_mapping lut_redistribution_enable 0\r\n");wait_reply(704,"UNKNOWN_PARAMETER");
    rx("@705 GET weighted_mapping lut_redistribution_enable\r\n");wait_reply(705,"UNKNOWN_PARAMETER");
    rx("@178 SET tdc sensor_reference_temperature_c -10.5\r\n");wait_reply(178,"\"apply\":\"immediate\"");
    rx("@179 SET tdc lens_reference_temperature_c 32.5\r\n");wait_reply(179,"\"apply\":\"immediate\"");
    rx("@180 GET tdc sensor_reference_temperature_c\r\n");wait_reply(180,"\"value\":\"-10.5\"");
    rx("@181 GET tdc lens_reference_temperature_c\r\n");wait_reply(181,"\"value\":\"32.5\"");
    rx("@182 SET tdc reference_temperature_c 25.0\r\n");wait_reply(182,"UNKNOWN_PARAMETER");
    rx("@183 SET tdc sensor_enable 0\r\n");wait_reply(183,"\"apply\":\"immediate\"");
    rx("@184 GET tdc lens_enable\r\n");wait_reply(184,"\"value\":\"1\"");
    rx("@185 GET tdc enable\r\n");wait_reply(185,"UNKNOWN_PARAMETER");
    rx("@102 LIST system commands\r\n");wait_reply(102,"EXEC firmware ENTER DFU");
    assert(strstr(reply,"GET sensor temperature") && !strstr(reply,"TDC TEMPERATURE"));
    rx("@103 LIST percentile_linear settings\r\n");wait_reply(103,"agc_histogram_p1_p99_temporal_previous_percent");
    assert(!strstr(reply,"agc_weighted_"));
    rx("@6012 LIST temporal_basic settings\r\n");wait_reply(6012,"UNKNOWN_MODULE");
    rx("@6013 GET spatial_mean enable\r\n");wait_reply(6013,"UNKNOWN_MODULE");
    rx("@6014 SET temporal_motion enable 1\r\n");wait_reply(6014,"UNKNOWN_MODULE");
    rx("@104 LIST sensor commands\r\n");wait_reply(104,"GET sensor temperature");
    assert(!strstr(reply,"GET lens temperature"));
    assert(strstr(reply,"GET sensor gsk") && strstr(reply,"SET sensor gsk"));
    rx("@160 GET sensor gsk\r\n");wait_reply(160,"0x0200");
    rx("@161 SET sensor gsk 0x016d\r\n");wait_reply(161,"0x016D");
    assert(sensor_writes==1 && sensor_values[ATTO_GSK]==0x016D);
    rx("@162 SET sensor gsk 0x0400\r\n");wait_reply(162,"INVALID_GSK_VALUE");
    rx("@163 SET sensor gsk 016D\r\n");wait_reply(163,"INVALID_GSK_VALUE");
    rx("@164 SET sensor gsk 0x\r\n");wait_reply(164,"INVALID_GSK_VALUE");
    assert(sensor_writes==1);
    rx("@165 GET sensor gsk\r\n");wait_reply(165,"0x016D");
    sensor_write_error=1;
    rx("@166 SET sensor gsk 0x0000\r\n");wait_reply(166,"SENSOR_GSK_WRITE_FAILED");
    sensor_read_error=1;
    rx("@167 GET sensor gsk\r\n");wait_reply(167,"SENSOR_GSK_READ_FAILED");
    sensor_save_error=1;
    rx("@186 SET sensor gsk 0x02AB\r\n");wait_reply(186,"SENSOR_GSK_CFG_SAVE_FAILED");
    assert(sensor_values[ATTO_GSK]==0x016D);
    sensor_save_error=sensor_read_error=sensor_write_error=0;
    rx("@6200 GET sensor gfid\r\n");wait_reply(6200,"0x00AE");
    rx("@6201 SET sensor gfid 0Xb1\r\n");wait_reply(6201,"0x00B1");
    rx("@6202 SET sensor gfid 0x17\r\n");wait_reply(6202,"INVALID_GFID_VALUE");
    rx("@6203 SET sensor gfid 0xDE\r\n");wait_reply(6203,"INVALID_GFID_VALUE");
    rx("@6204 GET sensor tint\r\n");wait_reply(6204,"0x0273");
    rx("@6205 SET sensor tint 0x05D6\r\n");wait_reply(6205,"0x05D6");
    rx("@6206 SET sensor tint 0x0009\r\n");wait_reply(6206,"INVALID_TINT_VALUE");
    rx("@6207 SET sensor tint 0x05D7\r\n");wait_reply(6207,"INVALID_TINT_VALUE");
    rx("@6208 GET sensor cint\r\n");wait_reply(6208,"0x0005");
    rx("@6209 SET sensor cint 0x0\r\n");wait_reply(6209,"0x0000");
    rx("@6210 SET sensor cint 0x6\r\n");wait_reply(6210,"INVALID_CINT_VALUE");
    rx("@6211 SET sensor cint 0x50\r\n");wait_reply(6211,"INVALID_CINT_VALUE");
    rx("@6212 SET sensor tint 0273\r\n");wait_reply(6212,"INVALID_TINT_VALUE");
    rx("@6213 SET sensor gfid 0xffeeff\r\n");wait_reply(6213,"INVALID_GFID_VALUE");
    rx("@6214 GET sensor gain\r\n");wait_reply(6214,"UNKNOWN_PARAMETER");
    assert(sensor_values[ATTO_GFID]==0xB1 && sensor_values[ATTO_TINT]==0x5D6 && sensor_values[ATTO_CINT]==0);
    active_fps=60;
    rx("@6215 LIST sensor commands\r\n");wait_reply(6215,"SET sensor tint <0x000A-0x05D6>");
    rx("@6216 SET sensor tint 0x05d6\r\n");wait_reply(6216,"0x05D6");
    rx("@6217 SET sensor tint 0x05D7\r\n");wait_reply(6217,"INVALID_TINT_VALUE");
    active_fps=30;
    sensor_read_error=1;
    rx("@6218 GET sensor cint\r\n");wait_reply(6218,"SENSOR_CINT_READ_FAILED");
    sensor_read_error=0;
    sensor_save_error=1;
    rx("@6219 SET sensor gfid 0xAE\r\n");wait_reply(6219,"SENSOR_GFID_CFG_SAVE_FAILED");
    sensor_save_error=0;
    rx("@105 GET sensor temperature\r\n");wait_reply(105,"\"value\":31.1250");
    assert(sensor_reads==1 && !lens_reads);
    rx("@106 GET lens temperature\r\n");wait_reply(106,"\"value\":-5.0625");
    assert(sensor_reads==1 && lens_reads==1);
    sensor_failure=1;
    rx("@107 GET sensor temperature\r\n");wait_reply(107,"SENSOR_TEMPERATURE_READ_FAILED");
    assert(lens_reads==1);
    lens_value=NAN;
    rx("@108 GET lens temperature\r\n");wait_reply(108,"LENS_TEMPERATURE_READ_FAILED");
    rx("@109 GET tdc temperatures\r\n");wait_reply(109,"UNKNOWN_PARAMETER");
    rx("@110 SET sensor temperature 20\r\n");wait_reply(110,"UNKNOWN_PARAMETER");
    rx("@111 SET gamma enable 1\r\n");wait_reply(111,"runtime_only");assert(gamma_enabled);
    rx("@112 GET gamma enable\r\n");wait_reply(112,"\"value\":\"1\"");
    rx("@6301 GET gamma value\r\n");wait_reply(6301,"\"saved_value\":0.70");
    rx("@6302 SET gamma preview 1.50 1\r\n");wait_reply(6302,"\"persistent\":false");
    assert(mock_isp.gamma.manual_lut[64] == 644);
    rx("@6303 GET gamma value\r\n");wait_reply(6303,"\"saved_value\":0.70");
    /* Toolkit Read restores the saved ISP curve only after the read-only query. */
    assert(mock_isp.gamma.manual_lut[64] == 644);
    rx("@6311 SET gamma preview keep 1\r\n");wait_reply(6311,"\"persistent\":false");
    assert(mock_isp.gamma.enable && !memcmp(mock_isp.gamma.manual_lut,base.lut,sizeof(base.lut)));
    rx("@6304 SET gamma value 1.50 1\r\n");wait_reply(6304,"\"saved_value\":1.50");
    rx("@6305 SET gamma value 1.53 1\r\n");wait_reply(6305,"GAMMA_INVALID_VALUE");
    rx("@6306 SET gamma value 1.5 3\r\n");wait_reply(6306,"GAMMA_INVALID_VALUE");
    rx("@6307 SET gamma preview 0.5\r\n");wait_reply(6307,"\"persistent\":false");
    rx("@6308 GET gamma value\r\n");wait_reply(6308,"\"saved_value\":1.50");
    rx("@113 SET shutter state CLOSE\r\n");wait_reply(113,"\"value\":\"closed\"");
    rx("@114 GET shutter state\r\n");wait_reply(114,"\"value\":\"closed\"");
    rx("@115 GET liveview status\r\n");wait_reply(115,"\"fps\":30");assert(!strstr(reply,"nuc_phase"));
    assert(!strstr(reply,"sensor_fps"));
    rx("@116 GET nuc status\r\n");wait_reply(116,"nuc_phase");assert(!strstr(reply,"fps"));
    rx("@117 GET ffc status\r\n");wait_reply(117,"ffc_ready");
    rx("@118 GET raw status\r\n");wait_reply(118,"saved");
    rx("@1181 LIST raw commands\r\n");wait_reply(1181,"GET raw points");
    rx("@1182 GET raw points\r\n");wait_reply(1182,"\"center\":{\"x\":320,\"y\":240,\"value\":19283}");
    points_busy=1;
    rx("@1183 GET raw points\r\n");wait_reply(1183,"CALIBRATION_BUSY");
    points_busy=0;
    rx("@1184 SET raw points 1\r\n");wait_reply(1184,"UNKNOWN_PARAMETER");
    rx("@1185 GET raw points 1\r\n");wait_reply(1185,"BAD_REQUEST");
    rx("@119 GET system status\r\n");wait_reply(119,"\"firmware\":\"host-test\"");
    rx("@772 SET weighted_mapping linear_blend_percent 25\r\n");wait_reply(772,"UNKNOWN_PARAMETER");
    rx("@773 GET weighted_mapping linear_blend_percent\r\n");wait_reply(773,"UNKNOWN_PARAMETER");
    rx("@770 SET weighted_mapping histogram_power 0.75\r\n");wait_reply(770,"UNKNOWN_PARAMETER");
    rx("@771 GET weighted_mapping histogram_power\r\n");wait_reply(771,"UNKNOWN_PARAMETER");
    rx("@780 SET weighted_mapping hot_memory_enable 0\r\n");wait_reply(780,"\"value\":\"0\"");
    rx("@781 GET weighted_mapping hot_memory_enable\r\n");wait_reply(781,"\"value\":\"0\"");
    rx("@120 GET weighted clip_limit\r\n");wait_reply(120,"UNKNOWN_MODULE");
    rx("@121 GET weighted_mapping clip_limit extra\r\n");wait_reply(121,"BAD_REQUEST");
    rx("@122 EXEC firmware ENTER DFU extra\r\n");wait_reply(122,"BAD_REQUEST");assert(!dfu_requests);
    rx("@123 SET liveview fps invalid\r\n");wait_reply(123,"SETTING_REJECTED");
    rx("@124 EXEC raw SNAPSHOT original\r\n");wait_reply(124,"snapshot");assert(stage==0);
    rx("@125 EXEC raw RECORD corrected 30\r\n");wait_reply(125,"recording");assert(stage==1 && count==30);
    rx("@126 EXEC raw RECORD original 12 BPR\r\n");wait_reply(126,"recording");assert(stage==10 && count==12);
    rx("@127 EXEC raw STOP\r\n");wait_reply(127,"record_stop");assert(stopped==1);
    rx("@128 EXEC ffc RUN\r\n");wait_reply(128,"completed");assert(stage==0);
    rx("@129 EXEC ffc SHADING\r\n");wait_reply(129,"completed");assert(stage==1);
    rx("@130 EXEC liveview RESTART\r\n");wait_reply(130,"reconnect_required");
    rx("@131 EXEC nuc START\r\n");wait_reply(131,"\"nuc_phase\":1");
    int reads=sensor_reads;
    rx("@132 GET sensor temperature\r\n");wait_reply(132,"NUC_BUSY");assert(sensor_reads==reads);
    rx("@133 SET weighted_mapping enable 1\r\n");wait_reply(133,"NUC_BUSY");
    rx("@6713 SET cpld reset HIGH\r\n");wait_reply(6713,"NUC_BUSY");
    rx("@6714 GET cpld reset\r\n");wait_reply(6714,"\"level\":\"LOW\"");
    rx("@134 GET nuc enable\r\n");wait_reply(134,"\"value\":\"1\"");
    rx("@135 GET nuc status\r\n");wait_reply(135,"\"nuc_phase\":1");
    assert(nuc_phase==1);
    rx("@136 EXEC nuc CAPTURE LOW\r\n");wait_reply(136,"\"nuc_phase\":1");
    rx("@137 EXEC nuc FINISH LOW\r\n");wait_reply(137,"\"nuc_phase\":2");
    rx("@138 EXEC nuc CAPTURE HIGH\r\n");wait_reply(138,"\"nuc_phase\":2");
    rx("@139 EXEC nuc FINISH HIGH\r\n");wait_reply(139,"\"nuc_phase\":3");
    unsigned char *pair=calloc(2,NUC_TABLE_BYTES);assert(pair);
    for (size_t i=0;i<NUC_TABLE_BYTES;i+=2) pair[i]=128;
    upload_table("nuc_kb_x8",pair,2U*NUC_TABLE_BYTES,NUC_DIR,"nuc_kb_upload","loaded");
    free(pair);assert(nuc_applies==1 && nuc_phase==0);
    rx("@140 EXEC nuc START\r\n");wait_reply(140,"\"nuc_phase\":1");
    rx("@141 EXEC nuc CANCEL\r\n");wait_reply(141,"\"nuc_phase\":0");
    rx("@142 LIST system commands\r\n");wait_reply(142,"GET weighted_mapping clip_limit");
    ffc_reopen=1;
    int before_raw=ends;
    rx("@146 EXEC ffc RUN RAW\r\n");wait_reply(146,"ffc_raw");
    struct timespec ffc_until;clock_gettime(CLOCK_REALTIME,&ffc_until);ffc_until.tv_sec+=5;
    pthread_mutex_lock(&lock);
    while(ffc_raw_event!=146) assert(!pthread_cond_timedwait(&cond,&lock,&ffc_until));
    assert(ends==before_raw+8);pthread_mutex_unlock(&lock);
    rx("@147 FILE BEGIN nuc_kb_x8 1228800 1\r\n");wait_reply(147,"upload_id");
    unsigned upload_token;
    assert(sscanf(strstr(reply,"\"upload_id\":"),"\"upload_id\":%u",&upload_token)==1);
    int lens_before=lens_reads;
    rx("@148 GET lens temperature\r\n");wait_reply(148,"CFG_UPLOAD_BUSY");assert(lens_reads==lens_before);
    rx("@6309 SET gamma preview 1.50 1\r\n");wait_reply(6309,"CFG_UPLOAD_BUSY");
    rx("@6310 SET gamma value 1.50 1\r\n");wait_reply(6310,"CFG_UPLOAD_BUSY");
    rx("@149 SET liveview fps 30\r\n");wait_reply(149,"CFG_UPLOAD_BUSY");
    rx("@6715 SET cpld reset HIGH\r\n");wait_reply(6715,"CFG_UPLOAD_BUSY");assert(!mock_reset);
    rx("@150 GET liveview fps\r\n");wait_reply(150,"\"value\":\"60\"");
    assert(virtual_com_upload_busy());
    snprintf(line,sizeof(line),"@151 FILE ABORT %u\r\n",upload_token);
    rx(line);wait_reply(151,"upload_abort");
    /* Retired commands must fail without changing settings or runtime state. */
    const char *const retired[]={
        "GET fps", "SET fps 60", "LIST", "HELP", "STATUS", "GAMMA 0", "SHUTTER OPEN",
        "NUC START", "NUC CAPTURE LOW", "NUC CAPTURE HIGH", "NUC FINISH LOW", "NUC FINISH HIGH", "NUC CANCEL",
        "FFC RUN", "FFC RUN RAW", "FFC SHADING", "SNAPSHOT all", "RECORD START original 12 BPR",
        "RECORD STOP", "LIVEVIEW RESTART", "FIRMWARE ENTER_DFU"
    };
    int prior_actions=actions,prior_stopped=stopped,prior_reads=sensor_reads+lens_reads;
    for (size_t i=0;i<sizeof(retired)/sizeof(retired[0]);++i) {
        snprintf(line,sizeof(line),"@%u %s\r\n",200U+(unsigned)i,retired[i]);
        rx(line);wait_reply(200U+(unsigned)i,"\"ok\":false");
        assert(actions==prior_actions && stopped==prior_stopped && !nuc_phase && !dfu_requests);
        assert(gamma_enabled && sensor_reads+lens_reads==prior_reads);
        assert(!strcmp(fixture_values[0],"60") && !strcmp(shutter_value,"closed"));
    }
    rx("@143 GET liveview fps\r\n");wait_reply(143,"\"value\":\"60\"");
    rx("@144 GET system status\r\n");wait_reply(144,"liveview");
    uint32_t prior_session=virtual_com_session();
    rx("@230 HELLO extra\r\n");wait_reply(230,"BAD_REQUEST");
    assert(virtual_com_session()==prior_session);
    rx("@231 FILE\r\n");wait_reply(231,"BAD_FILE_REQUEST");
    rx("@232 EXEC nuc CAPTURE low\r\n");wait_reply(232,"BAD_NUC_REQUEST");
    rx("@233 EXEC nuc START 4\r\n");wait_reply(233,"BAD_REQUEST");
    rx("@234 EXEC raw STOP extra\r\n");wait_reply(234,"BAD_REQUEST");
    assert(actions==prior_actions && stopped==prior_stopped && !nuc_phase);
    dfu_available=1;dfu_result=-1;
    rx("@145 EXEC firmware ENTER DFU\r\n");wait_reply(145,"firmware_dfu");
    struct timespec until;clock_gettime(CLOCK_REALTIME,&until);until.tv_sec+=3;
    pthread_mutex_lock(&lock);
    while(dfu_failed_event!=145) assert(!pthread_cond_timedwait(&cond,&lock,&until));
    assert(dfu_requests==1);pthread_mutex_unlock(&lock);
    virtual_com_stop();
    cpld_deinit();
    FILE *out=fopen(argv[1],"wb");assert(out);assert(fwrite(wire,1,used,out)==used);fclose(out);
    puts("PASS: Application API 2 registry, settings, status, independent temperatures, workflows and rejection of retired commands");
    return 0;
}
'''


TONE_READBACK_PREFIX = r'''
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "Pipeline/liveview.h"
#include "Enhancement/AGC/agc_mode.h"
#include "Enhancement/AGC/agc_weighted.h"
#define IQ_TONE_LEFT_NUM 65
#define IQ_TONE_RIGHT_NUM 17
#define IQ_TONE_INPUT_YV_BLD_NUM 9
#define IQ_OP_TYPE_MANUAL 1
#define IQT_ITEM_TONE_PARAM 70
#define HD_OK 0
typedef struct {
    uint32_t id;
    struct {
        int enable, mode, auto_sel;
        uint16_t manual_lut_left[65], manual_lut_right[17];
        uint8_t tone_in_yv_blend_lut[9];
    } tone;
} IQT_TONE_PARAM;
static struct {
    int running;
#define liveview_is_stopping(s) ((s)->stop_requested)
    struct { int stop_requested; uint64_t weighted_tone_revision; AGC_WEIGHTED_TONE weighted_tone; } stream[1];
} g_liveview;
static uint32_t g_thermal_pipeline_id = 3;
static int g_manual_calibration_lock, lifecycle_locked, reads, failure;
static AGC_MODE mode = AGC_MODE_WEIGHTED;
static IQT_TONE_PARAM fixture;
void liveview_control_lock(void) { assert(!lifecycle_locked); lifecycle_locked = 1; }
void liveview_control_unlock(void) {
    assert(lifecycle_locked && !g_manual_calibration_lock); lifecycle_locked = 0;
}
int pthread_mutex_lock(int *lock) { assert(lifecycle_locked && !*lock); *lock = 1; return 0; }
int pthread_mutex_unlock(int *lock) { assert(lifecycle_locked && *lock); *lock = 0; return 0; }
AGC_MODE agc_mode_get(void) { assert(g_manual_calibration_lock); return mode; }
static int vendor_isp_get_iq(int item, IQT_TONE_PARAM *out) {
    assert(item == IQT_ITEM_TONE_PARAM && out->id == 3);
    assert(lifecycle_locked && g_manual_calibration_lock);
    ++reads;
    *out = fixture;
    return failure;
}
'''
TONE_READBACK_MAIN = r'''
int main(void) {
    LIVEVIEW_TONE_CURVE out;
    assert(!strcmp(liveview_read_tone_curve(&out), "TONE_CURVE_LIVEVIEW_REQUIRED"));
    assert(reads == 0 && out.agc == NULL && out.revision == 0);
    g_liveview.running = 1;
    g_liveview.stream[0].stop_requested = 1;
    assert(!strcmp(liveview_read_tone_curve(&out), "TONE_CURVE_LIVEVIEW_REQUIRED"));
    assert(reads == 0);
    g_liveview.stream[0].stop_requested = 0;
    fixture.id = 3;
    fixture.tone.enable = 1;
    fixture.tone.mode = IQ_OP_TYPE_MANUAL;
    fixture.tone.auto_sel = 4;
    for (unsigned i = 0; i < 65; ++i) fixture.tone.manual_lut_left[i] = 31 + i * 17;
    for (unsigned i = 0; i < 17; ++i) fixture.tone.manual_lut_right[i] = 2021 + i * 43;
    for (unsigned i = 0; i < 9; ++i) fixture.tone.tone_in_yv_blend_lut[i] = i * 7;
    g_liveview.stream[0].weighted_tone_revision = UINT64_C(4294967301);
    g_liveview.stream[0].weighted_tone.input_offset_dn = 2380;
    g_liveview.stream[0].weighted_tone.input_gain_shift = 5;
    assert(liveview_read_tone_curve(&out) == NULL);
    assert(reads == 1 && !lifecycle_locked && !g_manual_calibration_lock);
    assert(out.pipeline_id == 3 && out.enabled && out.manual && out.mode == 1 && out.auto_select == 4);
    assert(out.revision == UINT64_C(4294967301) && !strcmp(out.agc, "weighted_mapping"));
    assert(out.normalization_offset_dn == 2380 && out.normalization_gain == 32);
    assert(!memcmp(out.left, fixture.tone.manual_lut_left, sizeof(out.left)));
    assert(!memcmp(out.right, fixture.tone.manual_lut_right, sizeof(out.right)));
    assert(!memcmp(out.input_yv_blend, fixture.tone.tone_in_yv_blend_lut, sizeof(out.input_yv_blend)));
    /* A later SDK read must be returned, rather than a cached worker curve. */
    fixture.tone.manual_lut_left[3] = 4090;
    fixture.tone.enable = 0;
    fixture.tone.mode = 0;
    mode = AGC_MODE_HISTOGRAM_P1_P99;
    assert(liveview_read_tone_curve(&out) == NULL);
    assert(out.left[3] == 4090 && !out.enabled && !out.manual && !strcmp(out.agc, "percentile_linear"));
    failure = -1;
    assert(!strcmp(liveview_read_tone_curve(&out), "TONE_CURVE_READ_FAILED"));
    assert(out.agc == NULL && out.revision == 0 && out.left[3] == 0);
    assert(!lifecycle_locked && !g_manual_calibration_lock);
    failure = 0;
    mode = AGC_MODE_OFF;
    assert(liveview_read_tone_curve(&out) == NULL && !strcmp(out.agc, "off"));
    puts("PASS: current ISP tables, complete copy, 64-bit revision, lock ordering, stopped and failed reads");
}
'''


def check_tone_readback(cc, env):
    source = (ROOT / "Pipeline/Processing/tone_control.c").read_text(encoding="utf-8")
    function = re.search(r"^const char \*liveview_read_tone_curve\(.*?^\}", source, re.M | re.S).group(0)
    with tempfile.TemporaryDirectory(prefix="tone_readback_") as folder:
        unit, exe = Path(folder) / "readback.c", Path(folder) / "readback.exe"
        unit.write_text(TONE_READBACK_PREFIX + function + TONE_READBACK_MAIN, encoding="utf-8")
        subprocess.run([cc, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT), str(unit), "-o", str(exe)], check=True, env=env)
        subprocess.run([str(exe)], check=True, env=env, timeout=10)


def main():
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    assert compiler
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    check_tone_readback(compiler, env)
    harness = HARNESS.split("int main(int argc,char **argv)", 1)[0]
    harness = harness.replace("wire[8*1024*1024]", "wire[16*1024*1024]")
    harness = harness.replace('#include "Pipeline/frame_trace.h"', '')
    harness = harness.replace('int liveview_remote_replay_set(int enabled) { return replay_trace_set(enabled); }', '')
    a = harness.index('static const APP_CONFIG_SETTING setting=')
    b = harness.index('int liveview_is_running', a)
    harness = harness[:a] + CONFIG + harness[b:]
    a = harness.index('int liveview_remote_status(')
    b = harness.index('const char *liveview_remote_nuc', a)
    harness = harness[:a] + STATUS + harness[b:]
    menu = (ROOT / "Control/Menu/liveview_menu.c").read_text(encoding="utf-8")
    assert "8. CPLD Reset control" in menu
    uart = menu[menu.index("static void print_cpld_status"):menu.index("static int liveview_shutter_control")]
    harness += r'''
#include "Control/Menu/menu.h"
static int uart_reset_option;
static int read_uart_reset(void) {
    int option=uart_reset_option;
    uart_reset_option=0;
    return option;
}
''' + uart.replace("menu_read_option()", "read_uart_reset()")
    harness = harness.replace('int liveview_remote_gamma(int enabled) {stage=enabled;++actions;return 0;}',
                              'int liveview_remote_gamma(int enabled) {gamma_enabled=enabled;stage=enabled;++actions;return 0;}')
    harness = harness.replace('int liveview_remote_shutter(int open) {stage=open;++actions;return 0;}',
                              'int liveview_remote_shutter(int open) {shutter_value=open ? "open" : "closed";stage=open;++actions;return 0;}')
    with tempfile.TemporaryDirectory(prefix="vcom_app_") as directory:
        tmp = Path(directory)
        (tmp / "nuc").mkdir()
        unit, exe, wire = tmp / "application.c", tmp / "application.exe", tmp / "wire.bin"
        unit.write_text(harness + TDC_DIAGNOSTIC_SOURCE + TEST, encoding="utf-8")
        profile = ROOT / "Config/Profiles/WeightedMapping/isp_atto640_0.cfg"
        isp = tmp / "isp.cfg"
        isp.write_bytes(profile.read_bytes())
        sources = ["Enhancement/Gamma/gamma.c", "Enhancement/Gamma/gamma_profile.c",
                   "tests/mocks/isp_gamma.c", "Control/VirtualCOM/virtual_com.c", "Control/VirtualCOM/command_json.c", "Control/API/application_command.c",
                   "Control/VirtualCOM/command.c", "Control/VirtualCOM/vcom_protocol.c", "Device/CPLD/cpld.c",
                   "Control/VirtualCOM/cfg_upload.c", "Config/config_file.c"]
        subprocess.run([compiler, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                        f'-DNUC_DIR="{tmp.as_posix()}/nuc"', f'-DBPR_DPC_PATH="{tmp.as_posix()}/dpc.bin"',
                        f'-DFFC_SHADING_DIR="{tmp.as_posix()}"',
                        "-I", str(ROOT / "tests/mocks"), f'-DTHERMAL_ISP_CONFIG_PATH="{isp.as_posix()}"',
                        "-I", str(ROOT), str(unit), *(str(ROOT / path) for path in sources),
                        "-pthread", "-lm", "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe), str(wire)], env=env, check=True, timeout=20)
        stream = wire.read_bytes()
        replies = {}
        while stream:
            header = stream[:32]
            magic, version, kind, flags, request, transfer, sequence, size, crc, header_crc = struct.unpack("<4sBBH6I", header)
            assert magic == b"NVC1" and version == 1 and flags == 0
            assert zlib.crc32(header[:28]) == header_crc
            data, stream = stream[32:32 + size], stream[32 + size:]
            assert len(data) == size and zlib.crc32(data) == crc
            if kind == 1:
                replies[request] = json.loads(data)
        assert replies[9011] == dict(ok=False,error="MIPI_OUTPUT_SIZE_MISMATCH",result=-1,width=640,height=480)
        assert replies[115]["mipi_source_active"] == 3 and replies[115]["mipi_raw_skipped"] == 6
        assert [replies[115][k] for k in ("output_route_active", "dsi_submitted", "dsi_dropped", "dsi_overruns", "dsi_restarts", "dsi_error")] == [2, 123, 4, 3, 1, 0]
        assert (tmp / "isp.cfg.bak").read_bytes() == profile.read_bytes()
        assert replies[6302]["curve"]["value"] == 1.5 and not replies[6302]["persistent"]
        assert replies[6303]["value"] == 0.7 and replies[6303]["curve"]["value"] == 1.5
        assert replies[6311]["curve"]["value"] == replies[6311]["curve"]["saved_value"] == 0.7
        assert replies[6304]["persistent"] and replies[6304]["curve"]["saved_value"] == 1.5
        assert replies[6308]["value"] == 1.5 and replies[6308]["curve"]["value"] == 0.5
        schema = replies[101]["settings"]
        assert next(s for s in schema if s["key"] == "gamma")["curve"]["saved_value"] == 0.7
        assert next(s for s in schema if s["key"] == "bpr_correction")["scope"] == "static"
        assert len(schema) == 39 and sum(item["persistent"] for item in schema) == 36
        assert "cpld" in replies[100]["modules"]
        reset = next(s for s in schema if s["key"] == "cpld_reset")
        assert replies[6712]["settings"] == [reset] and reset["group"] == "Liveview"
        reset_commands = {"GET cpld reset", "SET cpld reset <AUTO|LOW|HIGH>"}
        assert set(replies[6711]["commands"]) == reset_commands | {"LIST cpld commands", "LIST cpld settings"}
        assert reset_commands.issubset(replies[102]["commands"])
        for request, mode, level in ((6701,"AUTO","LOW"), (6702,"HIGH","HIGH"), (6703,"LOW","LOW"),
                                     (6708,"HIGH","HIGH"), (6709,"LOW","LOW"), (6710,"AUTO","LOW")):
            state = replies[request]
            assert state["value"] == state["mode"] == mode and state["level"] == level
            assert state["delay_ms"] == 100 and not state["pending"] and not state["persistent"]
            assert state["apply"] == "runtime_only" and state["key"] == "cpld_reset"
        assert {item["key"] for item in schema if item["key"].startswith("mipi_")} == {"mipi_source"}
        route = next(item for item in schema if item["key"] == "output_route")
        assert (route["module"], route["parameter"], route["min"], route["max"], route["apply"]) == ("liveview","output_route",0,2,"frame")
        for name in ("temporal_nr_strength", "spatial_nr_strength"):
            nr = next(item for item in schema if item["key"] == name)
            assert (nr["module"], nr["parameter"], nr["min"], nr["max"], nr["apply"]) == (
                "liveview", name, 0, 3, "frame")
            assert nr["persistent"]
        assert {item["key"] for item in schema if item["key"].startswith(("bpr_", "runtime_bpr_"))} == {
            "bpr_correction", "runtime_bpr_enable",
        }
        for request in (102, 6000):
            assert "GET liveview performance" not in replies[request]["commands"]
        retired_modules = {"spatial_mean", "temporal_basic", "temporal_motion"}
        assert retired_modules.isdisjoint(replies[100]["modules"])
        assert all(retired_modules.isdisjoint(cmd.split()) for cmd in replies[102]["commands"])
        assert all(replies[i]["error"] == "UNKNOWN_MODULE" for i in (6012, 6013, 6014))
        for component in ("sensor", "lens"):
            reference = next(item for item in schema if item["key"] == f"tdc_{component}_reference_temperature_c")
            assert (reference["min"], reference["max"], reference["step"], reference["apply"]) == (-40, 125, 0.1, "immediate")
        definitions = (ROOT / "Config/config_settings.def").read_text(encoding="utf-8")
        keys = {row.split(",")[3].strip() for row in definitions.splitlines() if row.startswith("CFG_SETTING(")}
        assert keys == {item["key"] for item in schema if item["persistent"]}
        assert replies[103]["settings"] == [s for s in schema if s["module"] == "percentile_linear"]
        assert all(replies[request]["error"] == "UNKNOWN_PARAMETER" for request in (152, 153, 187, 188, 189))
        diagnostic = replies[174]
        tone = replies[6001]
        assert tone["readback"] == "isp_api" and tone["pipeline_id"] == 2
        assert tone["revision"] == 4294967301 and tone["agc"] == "weighted_mapping"
        assert tone["enabled"] and tone["manual_lut_active"] and tone["input_scale"] == 16
        assert tone["normalization_offset_dn"] == 2380 and tone["normalization_gain"] == 32
        assert tone["manual_left"] == [[i * 32, i * 32] for i in range(65)]
        assert tone["manual_right"] == [[2048 + i * 128, min(4095, 2048 + i * 128)] for i in range(17)]
        assert tone["input_yv_blend"] == list(range(0, 57, 7))
        assert not replies[6004]["enabled"] and replies[6004]["input_scale"] is None
        assert replies[6005]["enabled"] and replies[6005]["input_scale"] is None
        assert not replies[6005]["manual_lut_active"]
        assert diagnostic["synthetic"] and diagnostic["gfx"] and diagnostic["passed"] == diagnostic["total"] == 10
        assert len(diagnostic["points"]) == 10 and all(point["pass"] for point in diagnostic["points"])
        sixth = diagnostic["points"][5]
        assert sixth["drift_dn"] == sixth["expected_drift_dn"] == 4.5
        assert sixth["correction_dn"] == sixth["expected_dn"] == 5
        assert sixth["predicted_raw_dn"] == sixth["gfx_raw_dn"] == 1995
        mismatch = replies[176]["points"][0]
        assert not mismatch["pass"] and mismatch["predicted_raw_dn"] == 1990 and mismatch["gfx_raw_dn"] == 1991
        assert replies[105]["module"] == "sensor" and replies[106]["module"] == "lens"
        assert replies[161] == {"ok": True, "module": "sensor", "parameter": "gsk",
                                "value": "0x016D", "apply": "immediate", "persistent": True}
        assert replies[165]["apply"] == "runtime_only" and replies[165]["persistent"] is False
        assert replies[186]["ok"] is False
        for name, limits, request in (("gfid", "0x0018-0x00DD", 6200), ("tint", "0x000A-0x05D6", 6204),
                                      ("cint", "0x0000-0x0005", 6208)):
            for listing in (102, 104):
                assert f"GET sensor {name}" in replies[listing]["commands"]
                assert f"SET sensor {name} <{limits}>" in replies[listing]["commands"]
            for write in (0, 1):
                result = replies[request + write]
                assert result["module"] == "sensor" and result["parameter"] == name
                assert result["persistent"] is bool(write)
                assert result["apply"] == ("immediate" if write else "runtime_only")
        print("PASS: ATTO640 sensor commands, timing limits, replies and error names")
        print("PASS: UART and Virtual COM CPLD control, 39 settings, exact 36-CFG coverage and binary CRC/header")


if __name__ == "__main__":
    main()
