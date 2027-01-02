"""Application CFG parsing, persistence and live updates with host adapters.

Linux fsync and unrelated runtime controls are outside this host test.
"""
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

PREFIX = r'''
#include <stdio.h>
#include <errno.h>
#include <sys/stat.h>
#ifdef _WIN32
#include <windows.h>
#include <direct.h>
static int host_mkdir(const char *path, int mode) { (void)mode; return _mkdir(path); }
#define mkdir host_mkdir
#endif
static int fail_rename, rename_calls;
static int host_apply_calls;
static unsigned host_fps=30;
static int host_tdc_sensor_reference_temperature_tenths;
static int host_tdc_lens_reference_temperature_tenths;
static int host_tdc_sensor_enable, host_tdc_lens_enable;
static int host_rename(const char *a, const char *b) {
    ++rename_calls;
    if (fail_rename) { fail_rename=0; errno=EIO; return -1; }
#ifdef _WIN32
    return MoveFileExA(a, b, MOVEFILE_REPLACE_EXISTING) ? 0 : -1;
#else
    return rename(a,b);
#endif
}
#define rename host_rename
'''

HARNESS = r'''
#include <assert.h>
/* These UART branches are not reachable in this fixture. */
int tdc_get_correction_status(float *a,float *b,unsigned *c) { (void)a; (void)b; (void)c; abort(); }
const char *pseudo_mode_name(int mode) { (void)mode; abort(); }
int ffc_shading_is_ready(void) { abort(); }
int ffc_shading_is_active(void) { abort(); }
int videoproc_isp_menu_run(void) { abort(); }
static int shading_requested, startup_requested, ffc_requested;
static int route, routed_source, reject_panel, route_changes, pattern;
void liveview_clear_test_pattern(void) { pattern=0; }
int liveview_is_running(void) { return 1; }
int liveview_get_output_route(void) { return route; }
static OUTPUT_ERROR last_error;
static int set_remote(const char *key,const char *value) {
    return app_config_set_remote(key,value,&last_error);
}
int liveview_set_output_route(int next, int source, OUTPUT_ERROR *error) {
    if (reject_panel && next) {
        *error=(OUTPUT_ERROR){"MIPI_FULL_RANGE_REQUIRED", -1, 0, 0};
        return -1;
    }
    ++route_changes;
    route=next;
    routed_source=source;
    return 0;
}
void liveview_control_lock(void) {}
void liveview_control_unlock(void) {}
static uint16_t host_sensor[ATTO_SENSOR_COUNT] = {0x0200, 0xAE, 0x0273, 5};
static int fail_sensor_value = -1;
static unsigned host_sensor_writes;
int liveview_read_sensor(ATTO_SENSOR_FIELD field, uint16_t *value) { *value=host_sensor[field]; return 0; }
int liveview_write_sensor(ATTO_SENSOR_FIELD field, uint16_t value) {
    ++host_sensor_writes;
    if ((int)value == fail_sensor_value) {
        host_sensor[field] = (value & 0x3f00) | (host_sensor[field] & 0x00ff);
        return -1;
    }
    host_sensor[field]=value;
    return 0;
}
int liveview_get_mirror(void) { return 1; }
unsigned liveview_get_shutter_close_wait_ms(void) { return 200; }
int pseudo_get_mode(void) { return 0; }
static int host_nuc_enabled=1, reject_correction, stopped;
int nuc_is_enabled(void) { return host_nuc_enabled; }
static int host_bpr_enabled = 1, host_runtime_bpr = 1;
int bpr_runtime_is_enabled(void) { return host_runtime_bpr; }
void bpr_set_runtime_enabled(int enabled) { host_runtime_bpr = enabled; }
void liveview_set_runtime_bpr_enabled(int enabled) { bpr_set_runtime_enabled(enabled); }
int bpr_is_enabled(void) { return host_bpr_enabled; }
int ffc_is_enabled(void) { return 1; }
int ffc_is_startup_enabled(void) { return 1; }
int ffc_is_shading_enabled(void) { return 0; }
UINT32 ffc_get_shutter_interval_sec(void) { return 60; }
UINT32 tdc_get_interval_sec(void) { return 60; }
unsigned liveview_get_fps(void) { return host_fps; }
int liveview_set_fps(unsigned fps) { ++host_apply_calls; host_fps=fps; return 0; }
void liveview_set_mirror(int enabled) { (void)enabled; }
void liveview_set_startup_skip_frames(unsigned frames) { (void)frames; }
void liveview_set_shutter_close_wait_ms(unsigned wait) { (void)wait; }
int pseudo_set_mode(int mode) { (void)mode; return 0; }
void nuc_set_enabled(int enabled) { host_nuc_enabled=enabled; }
int bpr_set_enabled(int enabled) { host_bpr_enabled = enabled; return 0; }
void ffc_set_shutter_interval_sec(UINT32 interval) { (void)interval; }
void ffc_set_enabled(int enabled) { (void)enabled; }
void tdc_set_interval_sec(UINT32 interval) { (void)interval; }
unsigned liveview_get_startup_skip_frames(void) { return 0; }
static unsigned shutter_interval, shutter_wait;
void ffc_set_startup_enabled(int enabled) { startup_requested=enabled; }
int liveview_set_ffc_enabled(int enabled) { ffc_requested=enabled; return enabled ? 2 : 0; }
int liveview_set_shutter_interval_sec(unsigned interval) { shutter_interval=interval; return 0; }
int liveview_apply_shutter_close_wait_ms(unsigned wait) { shutter_wait=wait; return 0; }
void ffc_set_shading_enabled(int enabled) { assert(enabled==0 || enabled==1); shading_requested=enabled; }
int liveview_set_bpr_enabled(int enabled) {
    if (stopped) return 1;
    return reject_correction ? -1 : bpr_set_enabled(enabled);
}
int liveview_set_nuc_enabled(int enabled) {
    if (stopped) return 1;
    if (reject_correction && enabled) return -1;
    nuc_set_enabled(enabled);
    return 0;
}
int pseudo_request_mode(int mode) { (void)mode; assert(0); return -1; }
void tdc_set_parameters(int sensor_enabled, int lens_enabled, int sensor, int lens) {
    host_tdc_sensor_enable = sensor_enabled;
    host_tdc_lens_enable = lens_enabled;
    host_tdc_sensor_reference_temperature_tenths = sensor;
    host_tdc_lens_reference_temperature_tenths = lens;
}
static void load_profile(const char *profile) {
    FILE *fp = fopen(APP_CONFIG_PATH,"w");
    assert(fp && fputs(profile,fp) != EOF && fclose(fp)==0);
    assert(app_config_load()==0);
}
static void check_spatial_nr_migration(void) {
    load_profile("mesh_filter_strength=2\n");
    assert(app_config_spatial_nr_strength()==2 && !app_config_save());
    FILE *migrated=fopen(APP_CONFIG_PATH,"r"); assert(migrated);
    char row[512]; int found=0;
    while (fgets(row,sizeof(row),migrated)) {
        assert(!strstr(row,"mesh_filter_strength="));
        if (!strcmp(row,"spatial_nr_strength=2\n")) ++found;
    }
    assert(!fclose(migrated) && found==1);
    assert(!app_config_load() && app_config_spatial_nr_strength()==2);
    load_profile("spatial_nr_strength=0\nmesh_filter_strength=3\n");
    assert(app_config_spatial_nr_strength()==0);
    load_profile("mesh_filter_strength=0\nspatial_nr_strength=3\n");
    assert(app_config_spatial_nr_strength()==3);
}
static void check_early_usb_fps(void) {
    APP_CONFIG_VALUES startup;
    cfg_read_startup(&startup);
    assert(startup.fps==30);
    assert(!rename(APP_CONFIG_PATH,APP_CONFIG_PATH ".base"));
    assert(!cfg_read_startup(&startup) && !startup.fps);
    const char *rows[]={"# fps=60\nsensor_fps=60\n", "fps=60\nfps=45\n",
        "\xef\xbb\xbf  fps = 60 \r\n", "fps=60\nfps=30", "fps=30\nfps=60\n",
        "fps=60junk\n"};
    const unsigned expected[]={0,0,60,30,60,0};
    for (unsigned i=0;i<sizeof(expected)/sizeof(expected[0]);++i) {
        FILE *fp=fopen(APP_CONFIG_PATH,"wb");
        assert(fp && fputs(rows[i],fp)!=EOF && !fclose(fp));
        assert(!cfg_read_startup(&startup) && startup.fps==expected[i]);
        assert(!host_apply_calls && host_fps==30 && !g_app_config.fps);
    }
    const char *tail[]={"sensor_gsk=0x0167\n", "sensor_gsk=bogus\n",
                        "ffc_startup_enable=0\n", "shutter_close_wait_ms=0\n",
                        "startup_skip_frames=-1\n", "bad line\n"};
    for (unsigned i=0;i<sizeof(tail)/sizeof(tail[0]);++i) {
        FILE *fp=fopen(APP_CONFIG_PATH,"wb");
        assert(fp && fputs("fps=60\nstartup_skip_frames=30\nffc_startup_enable=1\n"
                           "shutter_close_wait_ms=200\n",fp)!=EOF);
        assert(fputs(tail[i],fp)!=EOF && !fclose(fp));
        assert(cfg_read_startup(&startup)==(i==0) && startup.fps==60);
        if (!i) {
            assert(startup.sensor[ATTO_GSK]==0x0167 && startup.sensor[ATTO_GFID]==-1);
            assert(startup.startup_skip_frames==30 && startup.shutter_close_wait_ms==200);
        }
        assert(!host_apply_calls && !g_app_config.fps);
    }
    assert(!remove(APP_CONFIG_PATH));
    assert(!rename(APP_CONFIG_PATH ".base",APP_CONFIG_PATH));
    puts("PASS: early USB FPS uses the CFG parser without applying settings");
}
int main(void) {
    int value;
    check_early_usb_fps();
    cfg_initialize_from_runtime();
    assert(!g_app_config.tdc_sensor_enable && !g_app_config.tdc_lens_enable);
    assert(app_config_load()==0);
    assert(!host_tdc_sensor_enable && !host_tdc_lens_enable);
    assert(app_config_startup_sensor(ATTO_GSK)==-1);
    assert(g_app_config.histogram_p1_p99.temporal_previous_percent==90);
    assert(app_config_temporal_nr_strength()==3);
    assert(app_config_spatial_nr_strength()==1);
    assert(!app_config_get_int("spatial_nr_strength",&value) && value==1);
    assert(!app_config_get_int("output_route",&value) && value==0);
    assert(!app_config_get_int("mipi_source",&value) && !value);
    assert(app_config_get_int("mipi_raw_fps",&value)<0);
    assert(set_remote("mipi_source","6")<0);
    assert(set_remote("mipi_raw_fps","30")<0);
    assert(!set_remote("mipi_source","5"));
    assert(!app_config_load() && g_app_config.mipi_source==5);
    for (int mode=0;mode<=2;++mode) {
        char text[2]={(char)('0'+mode),0}, saved[12];
        assert(!set_remote("output_route",text) && route==mode && routed_source==5);
        assert(!app_config_load() && g_app_config.output_route==mode);
        assert(!app_config_get_text("output_route",saved,sizeof(saved)) && !strcmp(saved,text));
    }
    for (const char **bad=(const char*[]){"-1","3","1.5","1e0",NULL}; *bad; ++bad)
        assert(set_remote("output_route",*bad)<0 && route==2);
    fail_rename=1;
    assert(set_remote("output_route","0")<0 && route==2 && routed_source==5);
    assert(!strcmp(last_error.code,"OUTPUT_CFG_SAVE_FAILED"));
    assert(!app_config_load() && g_app_config.output_route==2);
    assert(!set_remote("output_route","0"));
    reject_panel=1;
    assert(set_remote("output_route","1")<0 && !route);
    assert(!app_config_load() && !g_app_config.output_route);
    reject_panel=0;
    assert(!app_config_update_int("output_route",2));
    pattern=4;
    assert(!set_remote("output_route","2") && pattern==4);
    assert(!set_remote("mipi_source","0") && !pattern);
    int before_repeat=rename_calls;
    for (int i=0;i<3;i++) {
        assert(!set_remote("output_route","2"));
        assert(!set_remote("mipi_source","0"));
    }
    assert(rename_calls==before_repeat);
    pattern=4;
    assert(!set_remote("mipi_source","0") && !pattern && rename_calls==before_repeat);
    route=0; /* Hardware fallback, CFG still requests dual. */
    reject_panel=1;
    assert(set_remote("output_route","2")<0 && !strcmp(last_error.code,"MIPI_FULL_RANGE_REQUIRED"));
    reject_panel=0;
    assert(!set_remote("output_route","2") && route==2 && rename_calls==before_repeat);
    assert(!remove(APP_CONFIG_PATH));
    assert(!set_remote("output_route","2") && rename_calls==before_repeat+1);
    puts("PASS: identical writes preserve flash, clear patterns, retry output and restore missing CFG");
    pattern=7;
    fail_rename=1;
    int before_failed_save=route_changes;
    assert(set_remote("mipi_source","3")<0 && pattern==7 && !g_app_config.mipi_source);
    assert(route_changes==before_failed_save+2 && route==2 && !routed_source);
    assert(!strcmp(last_error.code,"OUTPUT_CFG_SAVE_FAILED"));
    reject_panel=1;
    assert(set_remote("mipi_source","5")<0 && !strcmp(last_error.code,"MIPI_FULL_RANGE_REQUIRED"));
    assert(!app_config_load() && g_app_config.output_route==2 && g_app_config.mipi_source==0);
    reject_panel=0;
    assert(pattern==7);
    assert(!set_remote("mipi_source","5") && routed_source==5 && !last_error.code && !pattern);
    assert(!app_config_load() && g_app_config.mipi_source==5);
    /* The camera fell back to UVC. Exiting RAW must not reopen the missing panel. */
    route=0;
    reject_panel=1;
    assert(!set_remote("mipi_source","0") && !route && g_app_config.output_route==2);
    reject_panel=0;
    load_profile("output_mode=1\nfps=60\nmipi_raw_fps=30\n");
    assert(g_app_config.fps==60 && !g_app_config.output_route && !g_app_config.mipi_source);
    route=0;
    for (unsigned level=0;level<4;++level) {
        char text[2]={(char)('0'+level),0}, saved[12];
        assert(!set_remote("temporal_nr_strength",text));
        assert(app_config_temporal_nr_strength()==level);
        assert(!app_config_load() && app_config_temporal_nr_strength()==level);
        assert(!app_config_get_text("temporal_nr_strength",saved,sizeof(saved)) && !strcmp(saved,text));
    }
    assert(set_remote("temporal_nr_strength","4")<0);
    assert(set_remote("temporal_nr_strength","-1")<0);
    assert(set_remote("temporal_nr_strength","1.5")<0);
    assert(set_remote("temporal_nr_threshold_low","1")<0);
    assert(app_config_temporal_nr_strength()==3);
    assert(app_config_spatial_nr_strength()==0); /* Missing from the legacy profile. */
    check_spatial_nr_migration();
    for (unsigned level=0;level<4;++level) {
        char text[2]={(char)('0'+level),0}, saved[12];
        assert(!set_remote("spatial_nr_strength",text));
        assert(app_config_spatial_nr_strength()==level);
        assert(!app_config_load() && app_config_spatial_nr_strength()==level);
        assert(!app_config_get_text("spatial_nr_strength",saved,sizeof(saved)) && !strcmp(saved,text));
        assert(app_config_temporal_nr_strength()==3);
    }
    for (const char **bad=(const char*[]){"-1","4","1.5","161","2junk",NULL}; *bad; ++bad)
        assert(set_remote("spatial_nr_strength",*bad)<0 && app_config_spatial_nr_strength()==3);
    fail_rename=1;
    assert(set_remote("spatial_nr_strength","0")<0 && app_config_spatial_nr_strength()==3);
    assert(!app_config_load() && app_config_spatial_nr_strength()==3);
    assert(!set_remote("temporal_nr_strength","0") && app_config_spatial_nr_strength()==3);
    load_profile("temporal_nr_strength=0\n");
    assert(app_config_temporal_nr_strength()==0 && app_config_spatial_nr_strength()==0);
    assert(bpr_runtime_is_enabled());
    load_profile("bpr_correction=1\nruntime_bpr_enable=0\n");
    assert(app_config_temporal_nr_strength()==3); /* Legacy profile. */
    assert(bpr_is_enabled() && !bpr_runtime_is_enabled());
    load_profile("bpr_correction=0\n");
    assert(bpr_runtime_is_enabled()); /* Legacy profile, after a previous off setting. */
    assert(bpr_is_enabled()==0);
    assert(!app_config_get_int("bpr_correction",&value) && value==0);
    load_profile("bpr_correction=0\nnuc_correction=0\n");
    reject_correction=1;
    assert(set_remote("bpr_correction","1")<0 && !strcmp(last_error.code,"BPR_APPLY_FAILED"));
    assert(set_remote("nuc_correction","1")<0 && !strcmp(last_error.code,"NUC_APPLY_FAILED"));
    assert(!bpr_is_enabled() && !nuc_is_enabled() && !g_app_config.nuc_correction && !g_app_config.bpr_correction);
    assert(!app_config_load() && !bpr_is_enabled() && !nuc_is_enabled());
    reject_correction=0;
    fail_rename=1;
    assert(set_remote("bpr_correction","1")<0 && !strcmp(last_error.code,"CORRECTION_CFG_SAVE_FAILED"));
    fail_rename=1;
    assert(set_remote("nuc_correction","1")<0 && !strcmp(last_error.code,"CORRECTION_CFG_SAVE_FAILED"));
    assert(!bpr_is_enabled() && !nuc_is_enabled());
    assert(!app_config_load() && !bpr_is_enabled() && !nuc_is_enabled());
    stopped=1;
    assert(!set_remote("nuc_correction","1") && !nuc_is_enabled() && g_app_config.nuc_correction);
    stopped=0;
    /* Saved On, runtime Off. Reapply the saved preference without saving it again. */
    before_repeat=rename_calls;
    assert(!set_remote("nuc_correction","1") && nuc_is_enabled() && rename_calls==before_repeat);
    fail_rename=1;
    assert(set_remote("nuc_correction","0")<0 && nuc_is_enabled() && g_app_config.nuc_correction);
    assert(!app_config_load() && nuc_is_enabled());
    puts("PASS: NUC and BPR rejected writes, failed persistence and stopped Liveview");
    load_profile("bpr_correction=1\n");
    assert(bpr_is_enabled()==1);
    assert(!app_config_get_int("bpr_correction",&value) && value==1);
    load_profile("tdc_sensor_enable=1\ntdc_lens_enable=1\n");
    assert(host_tdc_sensor_enable && host_tdc_lens_enable);
    assert(remove(APP_CONFIG_PATH)==0);
    assert(app_config_load()==0 && !host_tdc_sensor_enable && !host_tdc_lens_enable);
    assert(remove(APP_CONFIG_PATH)==0);
    const char legacy_profile[]="\xef\xbb\xbf" "fps=30\r\nsensor_fps=60\r\n";
    FILE *legacy=fopen(APP_CONFIG_LEGACY_PATH,"wb");assert(legacy);
    assert(fwrite(legacy_profile,1,sizeof(legacy_profile)-1,legacy)==sizeof(legacy_profile)-1);
    assert(!fclose(legacy));
    assert(app_config_load()==0 && g_app_config.fps==30);
    char migrated_profile[sizeof(legacy_profile)];
    FILE *migrated=fopen(APP_CONFIG_PATH,"rb");assert(migrated);
    assert(fread(migrated_profile,1,sizeof(migrated_profile),migrated)==sizeof(legacy_profile)-1);
    fclose(migrated);
    assert(!memcmp(migrated_profile,legacy_profile,sizeof(legacy_profile)-1));
    assert(app_config_startup_sensor(ATTO_GSK)==-1);
    load_profile("fps=30\nsensor_gsk=0x016d\n");
    assert(app_config_startup_sensor(ATTO_GSK)==0x016D);
    assert(set_remote("fps","60")==0);
    assert(app_config_load()==0 && app_config_startup_sensor(ATTO_GSK)==0x016D);
    assert(app_config_set_sensor(ATTO_GSK, 0x02AB, 1)==NULL && host_sensor[ATTO_GSK]==0x02AB);
    assert(app_config_load()==0 && app_config_startup_sensor(ATTO_GSK)==0x02AB && host_fps==60);
    before_repeat=rename_calls;
    host_sensor[ATTO_GSK]=0x0123;
    assert(!app_config_set_sensor(ATTO_GSK, 0x02AB, 1) && host_sensor[ATTO_GSK]==0x02AB);
    assert(rename_calls==before_repeat);
    host_sensor[ATTO_GSK]=0x0123;
    fail_rename=1;
    assert(!strcmp(app_config_set_sensor(ATTO_GSK, 0, 1), "CFG_SAVE_FAILED"));
    assert(host_sensor[ATTO_GSK]==0x0123 && app_config_startup_sensor(ATTO_GSK)==0x02AB);
    assert(app_config_load()==0 && app_config_startup_sensor(ATTO_GSK)==0x02AB);
    fail_sensor_value=0x03FF;
    assert(!strcmp(app_config_set_sensor(ATTO_GSK, 0x03FF, 1), "WRITE_FAILED"));
    assert(host_sensor[ATTO_GSK]==0x0123 && app_config_startup_sensor(ATTO_GSK)==0x02AB);
    fail_sensor_value=-1;
    load_profile("sensor_gsk=0x0000\n");
    assert(app_config_startup_sensor(ATTO_GSK)==0);
    load_profile("sensor_gsk=0x03FF\n");
    assert(app_config_startup_sensor(ATTO_GSK)==0x03FF);
    load_profile("sensor_gsk=0x0400\n");
    assert(app_config_startup_sensor(ATTO_GSK)==-1);
    load_profile("sensor_gsk=0x\n");
    assert(app_config_startup_sensor(ATTO_GSK)==-1);
    load_profile("sensor_gfid=0x0018\nsensor_tint=0x05d6\nsensor_cint=0x0000\nfps=60\nsensor_gsk=0x0167\n");
    assert(app_config_startup_sensor(ATTO_GFID)==0x18 && app_config_startup_sensor(ATTO_TINT)==0x5d6);
    assert(app_config_startup_sensor(ATTO_CINT)==0 && app_config_startup_sensor(ATTO_GSK)==0x0167);
    assert(set_remote("fps","30")==0 && host_fps==60);
    assert(app_config_set_sensor(ATTO_TINT,0x05D6,1)==NULL);
    assert(app_config_load()==0 && host_fps==30 && app_config_startup_sensor(ATTO_TINT)==0x05D6);
    assert(app_config_set_sensor(ATTO_TINT,0x02D7,0)==NULL);
    assert(app_config_set_sensor(ATTO_GFID,0xDD,1)==NULL);
    assert(app_config_set_sensor(ATTO_TINT,10,1)==NULL);
    assert(app_config_set_sensor(ATTO_CINT,5,1)==NULL);
    assert(!strcmp(app_config_set_sensor(ATTO_TINT,0x05D7,1),"INVALID_VALUE"));
    assert(app_config_load()==0 && host_fps==30);
    assert(app_config_startup_sensor(ATTO_GFID)==0xDD && app_config_startup_sensor(ATTO_TINT)==10);
    assert(app_config_startup_sensor(ATTO_CINT)==5 && app_config_startup_sensor(ATTO_GSK)==0x0167);
    assert(app_config_set_sensor(ATTO_TINT,0x123,0)==NULL && app_config_startup_sensor(ATTO_TINT)==10);
    fail_sensor_value=0x0273;
    assert(!strcmp(app_config_set_sensor(ATTO_TINT,0x273,1),"WRITE_FAILED"));
    assert(host_sensor[ATTO_TINT]==0x123 && app_config_startup_sensor(ATTO_TINT)==10);
    fail_sensor_value=-1;
    for (unsigned i=ATTO_GFID;i<ATTO_SENSOR_COUNT;++i) {
        int saved=app_config_startup_sensor(i);
        uint16_t previous=host_sensor[i];
        uint16_t changed=atto_sensor_specs[i].minimum;
        if (saved==changed) ++changed;
        fail_rename=1;
        const char *failure=app_config_set_sensor(i,changed,1);
        assert(failure && !strcmp(failure,"CFG_SAVE_FAILED"));
        assert(host_sensor[i]==previous && app_config_startup_sensor(i)==saved);
        assert(app_config_load()==0 && app_config_startup_sensor(i)==saved);
    }
    load_profile("sensor_gfid=0x00DE\nsensor_tint=0x05d7\nfps=30\nsensor_cint=0x06\n");
    for (unsigned i=0;i<ATTO_SENSOR_COUNT;++i) assert(app_config_startup_sensor(i)==-1);
    load_profile("sensor_gfid=0xAE\nsensor_tint=0x273\nsensor_cint=0x3\n");
    load_profile("sensor_gfid=off\nsensor_tint=off\n");
    for (unsigned i=0;i<ATTO_SENSOR_COUNT;++i) assert(app_config_startup_sensor(i)==-1);
    puts("PASS: sensor CFG overrides, timing, trial write, rollback, off and missing keys");
    sensor_menu_run();
    assert(host_sensor[ATTO_GSK]==0x123 && app_config_startup_sensor(ATTO_GSK)==-1);
    assert(host_sensor[ATTO_GFID]==0xA0 && app_config_startup_sensor(ATTO_GFID)==0xA0);
    assert(host_sensor[ATTO_TINT]==0x273 && app_config_startup_sensor(ATTO_TINT)==-1);
    assert(host_sensor[ATTO_CINT]==3 && app_config_startup_sensor(ATTO_CINT)==3);
    puts("PASS: UART sensor selection, temporary and persistent writes");
    load_profile("sensor_gsk=0x016D\n");
    assert(app_config_startup_sensor(ATTO_GSK)==0x016D);
    assert(!host_tdc_sensor_enable && !host_tdc_lens_enable);
    load_profile("tdc_correction=1\n");
    assert(host_tdc_sensor_enable && host_tdc_lens_enable);
    load_profile("tdc_correction=1\ntdc_lens_enable=0\n");
    assert(host_tdc_sensor_enable && !host_tdc_lens_enable);
    load_profile("tdc_lens_enable=1\n");
    assert(!host_tdc_sensor_enable && host_tdc_lens_enable);
    load_profile("tdc_sensor_enable=bad\ntdc_lens_enable=2\ntdc_correction=-1\n");
    assert(!host_tdc_sensor_enable && !host_tdc_lens_enable);
    load_profile("fps=30\ntdc_correction=0\n");
    assert(app_config_startup_sensor(ATTO_GSK)==-1);
    assert(!host_tdc_sensor_enable && !host_tdc_lens_enable);
    load_profile("fps=30\ntdc_sensor_enable=1\ntdc_correction=0\n");
    assert(host_tdc_sensor_enable && !host_tdc_lens_enable);
    fail_rename=1;
    assert(set_remote("tdc_sensor_enable","0")<0 && host_tdc_sensor_enable);
    assert(set_remote("tdc_lens_enable","2")<0 && !host_tdc_lens_enable);
    assert(set_remote("tdc_lens_enable","1")==0 && host_tdc_lens_enable);
    assert(set_remote("tdc_sensor_enable","0")==0 && !host_tdc_sensor_enable);
    assert(set_remote("tdc_correction","1")<0);
    assert(app_config_load()==0 && !host_tdc_sensor_enable && host_tdc_lens_enable);
    puts("PASS: legacy master migrates to both component switches, whose writes apply independently after save");
    const char *sensor_reference_key="tdc_sensor_reference_temperature_c";
    const char *lens_reference_key="tdc_lens_reference_temperature_c";
    char reference_value[32];
    assert(host_tdc_sensor_reference_temperature_tenths==250 && host_tdc_lens_reference_temperature_tenths==250);
    load_profile("fps=30\ntdc_reference_temperature_c=27.5\n");
    assert(host_tdc_sensor_reference_temperature_tenths==275 && host_tdc_lens_reference_temperature_tenths==275);
    load_profile("fps=30\ntdc_sensor_reference_temperature_c=28.5\ntdc_reference_temperature_c=27.5\n");
    assert(host_tdc_sensor_reference_temperature_tenths==285 && host_tdc_lens_reference_temperature_tenths==275);
    load_profile("fps=30\ntdc_reference_temperature_c=27.5\ntdc_lens_reference_temperature_c=30.5\n");
    assert(host_tdc_sensor_reference_temperature_tenths==275 && host_tdc_lens_reference_temperature_tenths==305);
    fail_rename=1;
    assert(set_remote(sensor_reference_key,"-10.5")<0);
    assert(host_tdc_sensor_reference_temperature_tenths==275 && host_tdc_lens_reference_temperature_tenths==305);
    assert(set_remote(sensor_reference_key,"-10.5")==0);
    assert(host_tdc_sensor_reference_temperature_tenths==-105 && host_tdc_lens_reference_temperature_tenths==305);
    assert(app_config_load()==0);
    assert(host_tdc_sensor_reference_temperature_tenths==-105 && host_tdc_lens_reference_temperature_tenths==305);
    const char *invalid_references[]={"-40.1","125.1","20.55","nan","inf"," "};
    for (unsigned i=0; i<sizeof(invalid_references)/sizeof(invalid_references[0]); ++i) {
        assert(set_remote(sensor_reference_key,invalid_references[i])<0);
        assert(set_remote(lens_reference_key,invalid_references[i])<0);
    }
    assert(app_config_get_text(sensor_reference_key,reference_value,sizeof(reference_value))==0);
    assert(!strcmp(reference_value,"-10.5"));
    assert(app_config_get_text(lens_reference_key,reference_value,sizeof(reference_value))==0);
    assert(!strcmp(reference_value,"30.5"));
    FILE *references = fopen(APP_CONFIG_PATH, "r");
    assert(references);
    char reference_line[512];
    while (fgets(reference_line, sizeof(reference_line), references)) {
        assert(!strstr(reference_line, "tdc_reference_temperature_c="));
        assert(!strstr(reference_line, "tdc_correction="));
    }
    fclose(references);
    load_profile("fps=30\n");
    assert(host_tdc_sensor_reference_temperature_tenths==250 && host_tdc_lens_reference_temperature_tenths==250);
    puts("PASS: successful TDC saves request an immediate update and persist, with legacy and default fallback");
    assert(set_remote("fps","30")==0);
    assert(app_config_load()==0 && g_app_config.fps==30);
    assert(set_remote("fps","60")==0 && host_fps==30);
    assert(app_config_get_int("fps", &value)==0 && value==60);
    assert(app_config_load()==0 && host_fps==60);
    assert(set_remote("fps","30")==0);
    assert(app_config_load()==0 && host_fps==30);
    load_profile("fps=61\n");
    assert(g_app_config.fps==30 && host_fps==30);
    load_profile("fps=0\n");
    assert(g_app_config.fps==30 && host_fps==30);
    assert(app_config_update_int("fps",61)<0 && g_app_config.fps==30);
    assert(app_config_liveview_menu_run()<0 && g_app_config.fps==30);
    assert(app_config_liveview_menu_run()<0 && g_app_config.fps==30);
    assert(app_config_liveview_menu_run()==0 && g_app_config.fps==60 && host_fps==30);
    assert(!app_config_liveview_menu_run() && app_config_temporal_nr_strength()==2);
    assert(!app_config_liveview_menu_run() && route==2 && g_app_config.output_route==2);
    assert(!app_config_liveview_menu_run() && app_config_spatial_nr_strength()==3);
    assert(!app_config_load() && app_config_temporal_nr_strength()==2 && app_config_spatial_nr_strength()==3);
    assert(app_config_load()==0 && host_fps==60);
    assert(set_remote("fps","45")<0 && g_app_config.fps==60 && host_fps==60);
    load_profile("fps=45\n");
    assert(g_app_config.fps==30 && host_fps==30);
    load_profile("fps=60\n");
    load_profile("fps=bad\n");
    assert(g_app_config.fps==30 && host_fps==30);
    load_profile("fps=30\nruntime_skip_frames=3\n");
    assert(g_app_config.fps==30 && host_fps==30);
    puts("PASS: CFG, direct update and UART menu enforce the two output rates and restart semantics");
    assert(set_remote("runtime_skip_frames","2")<0);
    assert(app_config_get_int("runtime_skip_frames",&value)<0);
    assert(set_remote("sensor_fps","60")<0);
    assert(app_config_get_int("sensor_fps", &value)<0);
    load_profile("fps=30\nsensor_fps=0\n");
    assert(host_fps==30);
    assert(app_config_get_int("ffc_startup_enable", &value)==0 && value==1);
    assert(startup_requested);
    assert(app_config_update_int("ffc_startup_enable",0)==0 && startup_requested);
    assert(app_config_get_int("ffc_startup_enable", &value)==0 && value==0);
    assert(app_config_load()==0 && !startup_requested);
    assert(set_remote("ffc_startup_enable","1")==0 && !startup_requested);
    assert(app_config_load()==0 && startup_requested);
    assert(app_config_update_int("shutter_interval_sec",0)==0 && shutter_interval==0);
    assert(app_config_update_int("shutter_close_wait_ms",321)==0 && shutter_wait==321);
    assert(app_config_update_int("ffc_correction",1)==0 && ffc_requested==1);
    assert(app_config_update_int("agc_histogram_p1_p99_percentile_low",5)==0);
    assert(app_config_update_int("agc_histogram_p1_p99_percentile_high",95)==0);
    assert(app_config_update_int("agc_histogram_p1_p99_minimum_span_dn",100)==0);
    assert(app_config_update_int("agc_histogram_p1_p99_percentile_low",95)<0);
    assert(app_config_update_int("agc_histogram_p1_p99_minimum_span_dn",4096)<0);
    AGC_HISTOGRAM_P1_P99_PARAMS histogram;
    agc_histogram_p1_p99_get_params(&histogram);
    assert(histogram.percentile_low==5 && histogram.percentile_high==95 && histogram.minimum_span_dn==100);
    assert(app_config_update_int("agc_histogram_p1_p99_lut_apply_mode",2)<0);
    assert(set_remote("agc_histogram_p1_p99_lut_update_interval_frames","8")<0);
    assert(app_config_get_int("agc_histogram_p1_p99_lut_update_interval_frames",&value)<0);
    assert(set_remote("agc_histogram_p1_p99_lut_apply_mode","0")<0);
    assert(app_config_load()==0);
    agc_histogram_p1_p99_get_params(&histogram);
    assert(app_config_get_int("ffc_shading_enable", &value)==0 && value==0);
    assert(app_config_update_int("ffc_shading_enable",1)==0 && shading_requested==1);
    assert(app_config_update_int("ffc_shading_enable",2)<0);
    assert(app_config_get_int("ffc_shading_enable", &value)==0 && value==1);
    assert(app_config_load()==0 && g_app_config.ffc_shading_enable==1);
    const char *retired_raw_keys[] = {
        "raw_temporal_denoise_enable", "raw_temporal_denoise_dual_speed_enable",
        "raw_temporal_denoise_spatial_enable", "raw_temporal_denoise_legacy_enable",
        "raw_temporal_denoise_motion_protection_enable"
    };
    FILE *fp=fopen(APP_CONFIG_PATH,"w"); assert(fp);
    for (size_t i=0; i<sizeof(retired_raw_keys)/sizeof(retired_raw_keys[0]); ++i) {
        const char *key=retired_raw_keys[i];
        assert(app_config_get_int(key,&value)<0);
        assert(set_remote(key,"1")<0);
        assert(app_config_update_int(key,1)<0);
        fprintf(fp,"%s=1\n",key);
    }
    fprintf(fp,"agc_histogram_p1_p99_temporal_previous_percent=83\n");
    assert(!fclose(fp) && app_config_load()==0);
    agc_histogram_p1_p99_get_params(&histogram);
    assert(histogram.temporal_previous_percent==83);
    assert(app_config_save()==0);
    fp=fopen(APP_CONFIG_PATH,"r"); assert(fp);
    char saved_line[512];
    while (fgets(saved_line,sizeof(saved_line),fp))
        assert(!strstr(saved_line,"raw_temporal_denoise_"));
    assert(!ferror(fp) && !fclose(fp));
    fp=fopen(APP_CONFIG_PATH,"w"); assert(fp);
    fprintf(fp,"agc_histogram_p1_p99_percentile_low=96\n");
    fprintf(fp,"agc_histogram_p1_p99_percentile_high=99\n"); fclose(fp);
    assert(app_config_load()==0 && g_app_config.histogram_p1_p99.percentile_low==96);
    assert(g_app_config.histogram_p1_p99.percentile_high==99);
    AGC_HISTOGRAM_P1_P99_PARAMS old_histogram=g_app_config.histogram_p1_p99;
    fp=fopen(APP_CONFIG_PATH,"w"); assert(fp);
    fprintf(fp,"agc_histogram_p1_p99_percentile_high=90\n"); fclose(fp);
    assert(app_config_load()==0);
    assert(!memcmp(&old_histogram,&g_app_config.histogram_p1_p99,sizeof(old_histogram)));
    char value_text[48];
    assert(app_config_setting_count()==36);
    const APP_CONFIG_SETTING *fps_setting=NULL;
    unsigned required_settings=0;
    for (size_t i=0; i<app_config_setting_count(); ++i) {
        const APP_CONFIG_SETTING *setting=app_config_setting(i);
        assert(strcmp(setting->key,"sensor_fps"));
        assert(strncmp(setting->key,"mipi_",5) || !strcmp(setting->key,"mipi_source"));
        if (!strcmp(setting->key,"temporal_nr_strength") || !strcmp(setting->key,"spatial_nr_strength")) {
            assert(!strcmp(setting->group,"Display") && !strcmp(setting->apply,"frame"));
            assert(setting->minimum==0 && setting->maximum==3 && setting->step==1);
        }
        if (!strcmp(setting->key,"runtime_bpr_enable")) {
            assert(!strcmp(setting->group,"BPR") && !strcmp(setting->apply,"immediate"));
            assert(setting->minimum==0 && setting->maximum==1 && setting->step==1);
            required_settings|=2;
        }
        assert(!strstr(setting->key,"raw_temporal_denoise_"));
        if (!strcmp(setting->key,"bpr_correction")) required_settings|=1;
        assert(strcmp(setting->key,"bpr_threshold"));
        if (!strcmp(setting->key,"fps")) fps_setting=setting;
        assert(strcmp(setting->key,"runtime_skip_frames"));
    }
    assert(fps_setting && !strcmp(fps_setting->apply,"restart"));
    assert(fps_setting->minimum==30 && fps_setting->maximum==60 && fps_setting->step==30);
    assert(required_settings==3);
    assert(app_config_bpr_menu_run()==0 && !bpr_is_enabled() && !bpr_runtime_is_enabled());
    assert(app_config_load()==0 && !bpr_is_enabled() && !bpr_runtime_is_enabled());
    assert(!app_config_get_text("runtime_bpr_enable",value_text,sizeof(value_text)) && !strcmp(value_text,"0"));
    assert(!set_remote("runtime_bpr_enable","1") && bpr_runtime_is_enabled());
    assert(app_config_load()==0 && !bpr_is_enabled() && bpr_runtime_is_enabled());
    assert(!set_remote("bpr_correction","1") && bpr_is_enabled());
    assert(app_config_load()==0 && bpr_is_enabled() && bpr_runtime_is_enabled());
    assert(!app_config_get_int("runtime_bpr_enable",&value) && value==1);
    assert(set_remote("runtime_bpr_enable","2")<0);
    assert(set_remote("runtime_bpr_enable","0.5")<0);
    assert(set_remote("runtime_bpr_threshold","15")<0);
    assert(set_remote("bpr_threshold","15")<0);
    assert(app_config_get_text("bpr_threshold",value_text,sizeof(value_text))<0);
    assert(app_config_get_int("bpr_threshold",&value)<0);
    assert(app_config_load()==0 && bpr_runtime_is_enabled());
    assert(set_remote(NULL,"1")<0 && set_remote("fps",NULL)<0);
    assert(set_remote("fps","0")<0 && set_remote("fps","61")<0);
    assert(set_remote("fps","nan")<0 && set_remote("fps","1.5")<0);

    assert(set_remote("agc_weighted_clip_limit","2.3")==0);
    assert(app_config_get_text("agc_weighted_clip_limit",value_text,sizeof(value_text))==0);
    assert(!strcmp(value_text,"2.3"));
    assert(set_remote("agc_weighted_clip_limit","2.35")<0);
    assert(set_remote("agc_weighted_lut_apply_mode","2")<0);
    assert(set_remote("agc_weighted_lut_apply_mode","0")<0);
    assert(set_remote("agc_weighted_cdf_mode","1")<0);
    assert(app_config_get_text("agc_weighted_cdf_mode",value_text,sizeof(value_text))<0);
    assert(set_remote("agc_weighted_lut_redistribution_enable","0")<0);
    assert(app_config_get_text("agc_weighted_lut_redistribution_enable",value_text,sizeof(value_text))<0);
    assert(g_app_config.weighted.adaptive_gain_enable==1);
    assert(g_app_config.weighted.adaptive_min_tenths==20 && g_app_config.weighted.adaptive_max_tenths==80);
    assert(g_app_config.weighted.adaptive_target_span==160);
    assert(set_remote("agc_weighted_adaptive_gain_target_span","0")<0);
    assert(set_remote("agc_weighted_adaptive_gain_target_span","256")<0);
    assert(set_remote("agc_weighted_adaptive_gain_target_span","1.5")<0);
    assert(set_remote("agc_weighted_adaptive_gain_target_span","140")==0);
    assert(app_config_get_text("agc_weighted_adaptive_gain_target_span",value_text,sizeof(value_text))==0);
    assert(!strcmp(value_text,"140"));
    assert(set_remote("agc_weighted_linear_blend_percent","20")<0);
    assert(set_remote("agc_weighted_histogram_power","0.75")<0);
    assert(g_app_config.weighted.hot_memory_enable==1);
    assert(set_remote("agc_weighted_hot_memory_enable","2")<0);
    assert(set_remote("agc_weighted_hot_memory_enable","-1")<0);
    assert(set_remote("agc_weighted_hot_memory_enable","0")==0);
    assert(app_config_get_text("agc_weighted_hot_memory_enable",value_text,sizeof(value_text))==0);
    assert(!strcmp(value_text,"0"));
    assert(app_config_weighted_menu_run()==0);
    assert(g_app_config.weighted.hot_memory_enable==1);
    assert(!g_app_config.weighted.adaptive_gain_enable);
    assert(g_app_config.weighted.adaptive_min_tenths==15 && g_app_config.weighted.adaptive_max_tenths==48);
    assert(set_remote("agc_weighted_adaptive_gain_min","5.1")<0);
    assert(set_remote("agc_weighted_adaptive_gain_max","1.3")<0);
    assert(set_remote("agc_weighted_adaptive_gain_min","1.45")<0);
    assert(set_remote("agc_weighted_adaptive_gain_max","255.1")<0);
    assert(set_remote("agc_weighted_adaptive_gain_enable","2")<0);
    assert(set_remote("agc_weighted_adaptive_gain_enable","0")==0);
    assert(set_remote("agc_weighted_adaptive_gain_min","1.7")==0);
    assert(set_remote("agc_weighted_adaptive_gain_max","6.1")==0);
    assert(app_config_get_text("agc_weighted_adaptive_gain_min",value_text,sizeof(value_text))==0);
    assert(!strcmp(value_text,"1.7"));
    AGC_WEIGHTED_PARAMS live_weighted;
    agc_weighted_get_params(&live_weighted);
    assert(!live_weighted.adaptive_gain_enable);
    assert(live_weighted.adaptive_target_span==150);
    assert(live_weighted.adaptive_min_tenths==17 && live_weighted.adaptive_max_tenths==61);
    assert(app_config_get_text("agc_weighted_lut_apply_mode",value_text,sizeof(value_text))<0);
    assert(app_config_get_text("agc_histogram_p1_p99_lut_apply_mode",value_text,sizeof(value_text))<0);
    assert(set_remote("agc_weighted_lut_update_interval_frames","8")<0);
    assert(app_config_get_text("agc_weighted_lut_update_interval_frames",value_text,sizeof(value_text))<0);
    const char *retired_band_keys[] = {"agc_weighted_band_weight",
        "agc_weighted_band_low_percentile", "agc_weighted_band_high_percentile"};
    for (size_t i=0;i<sizeof(retired_band_keys)/sizeof(retired_band_keys[0]);++i) {
        assert(set_remote(retired_band_keys[i],"1")<0);
        assert(app_config_get_text(retired_band_keys[i],value_text,sizeof(value_text))<0);
    }
    fp=fopen(APP_CONFIG_PATH,"w"); assert(fp);
    fprintf(fp,"agc_weighted_band_weight=1.5\n");
    fprintf(fp,"agc_weighted_band_low_percentile=99\n");
    fprintf(fp,"agc_weighted_fast_optimize_enable=1\nagc_weighted_fast_optimize_strength_percent=100\n");
    fprintf(fp,"agc_weighted_adaptive_gain_min=6.5\nagc_weighted_adaptive_gain_max=7.0\n");
    fprintf(fp,"agc_weighted_adaptive_gain_target_span=175\n");
    fprintf(fp,"agc_weighted_adaptive_gain_enable=1\nagc_weighted_lut_redistribution_enable=0\n");
    fprintf(fp,"agc_weighted_cdf_mode=1\n");
    fprintf(fp,"agc_weighted_clip_limit=2.5\nagc_weighted_hot_memory_enable=0\nagc_weighted_histogram_power=0.65\nagc_weighted_linear_blend_percent=35\n");
    fprintf(fp,"agc_weighted_lut_apply_mode=0\nagc_histogram_p1_p99_lut_apply_mode=0\n");
    fprintf(fp,"agc_weighted_lut_update_interval_frames=12\n");
    fprintf(fp,"agc_histogram_p1_p99_lut_update_interval_frames=4\n");
    fprintf(fp,"agc_weighted_band_high_percentile=100\n");
    fclose(fp);
    assert(app_config_load()==0);
    assert(g_app_config.weighted.clip_tenths==25);
    /* Reject invalid FPS before replacing the original or its backup. */
    assert(app_config_save()==0);
    char old_file[16384],current_file[16384];
    FILE *original=fopen(APP_CONFIG_PATH,"rb");assert(original);
    size_t old_size=fread(old_file,1,sizeof(old_file)-1,original);fclose(original);old_file[old_size]=0;
    assert(!strstr(old_file,"lut_apply_mode"));
    assert(strstr(old_file,"agc_weighted_adaptive_gain_min=6.5"));
    assert(strstr(old_file,"agc_weighted_adaptive_gain_max=7.0"));
    assert(strstr(old_file,"agc_weighted_adaptive_gain_target_span=175"));
    assert(strstr(old_file,"agc_weighted_hot_memory_enable=0"));
    assert(!strstr(old_file,"agc_weighted_histogram_power="));
    assert(!strstr(old_file,"agc_weighted_linear_blend_percent="));
    assert(strstr(old_file,"agc_weighted_adaptive_gain_enable=1"));
    assert(!strstr(old_file,"agc_weighted_lut_redistribution_enable"));
    assert(!strstr(old_file,"agc_weighted_cdf_mode"));
    assert(!strstr(old_file,"raw_temporal_denoise_"));
    assert(strstr(old_file,"agc_histogram_p1_p99_temporal_previous_percent=83"));
    assert(!strstr(old_file,"sensor_fps="));
    assert(!strstr(old_file,"mipi_raw_"));
    assert(!strstr(old_file,"agc_weighted_fast_optimize_"));
    assert(!strstr(old_file,"agc_weighted_band_"));
    assert(!strstr(old_file,"_lut_update_interval_frames="));
    const char profile[]="\xef\xbb\xbf" "fps=60\r\nruntime_skip_frames=2\r\noutput_mode=1\r\nbpr_threshold=15\r\n# old profile\r\nunknown_setting=1\r\n";
    char staged[512];snprintf(staged,sizeof(staged),"%s/import.cfg",APP_CONFIG_DIR);
    int before_apply=host_apply_calls;
    assert(app_config_install_file(staged)==-1);
    assert(!cfg_validate_upload(APP_CONFIG_PATH));
    /* Strict upload and tolerant startup use the same legacy precedence. */
    const char *mixed[]={
        "spatial_nr_strength=1\nmesh_filter_strength=2\ntdc_correction=1\ntdc_sensor_enable=0\n"
        "tdc_sensor_reference_temperature_c=20.5\ntdc_reference_temperature_c=25.5\n",
        "mesh_filter_strength=2\nspatial_nr_strength=1\ntdc_sensor_enable=0\ntdc_correction=1\n"
        "tdc_reference_temperature_c=25.5\ntdc_sensor_reference_temperature_c=20.5\n"};
    for (unsigned i=0; i<2; ++i) {
        FILE *file=fopen(staged,"wb"); assert(file);
        assert(fputs(mixed[i],file)!=EOF && !fclose(file));
        for (int mode=CFG_STARTUP;mode<=CFG_UPLOAD;++mode) {
            APP_CONFIG_VALUES parsed;
            file=cfg_open_read(staged); assert(file);
            assert(!cfg_read_profile(file,&parsed,mode) && !fclose(file));
            assert(parsed.spatial_nr_strength==1 && !parsed.tdc_sensor_enable && parsed.tdc_lens_enable);
            assert(parsed.tdc_sensor_reference_temperature_tenths==205);
            assert(parsed.tdc_lens_reference_temperature_tenths==255);
        }
    }
    const char *bad_settings[]={"nuc_correction=2", "bpr_correction=-1", "ffc_correction=3",
        "ffc_startup_enable=2", "liveview_mirror=2", "pseudo_color_mode=4", "shutter_close_wait_ms=0",
        "tdc_correction=-1", "tdc_reference_temperature_c=nan", "tdc_sensor_enable=5",
        "agc_histogram_p1_p99_enable=2", "agc_histogram_p1_p99_temporal_previous_percent=100",
        "agc_histogram_p1_p99_percentile_low=90\nagc_histogram_p1_p99_percentile_high=10",
        "agc_weighted_clip_limit=100.1", "startup_skip_frames=-1", "mipi_source=6",
        "fps=60\nmissing_equals", "fps=30\n=1", "", "# blank", "unknown_setting=1"};
    for (size_t i=0;i<sizeof(bad_settings)/sizeof(bad_settings[0]);++i) {
        FILE *invalid=fopen(staged,"wb"); assert(invalid);
        assert(fputs(bad_settings[i],invalid)!=EOF && !fclose(invalid));
        assert(app_config_install_file(staged)==APP_CONFIG_INVALID_SETTING && !g_app_config_uploaded);
    }
    FILE *broken=fopen(staged,"wb"); assert(broken);
    assert(fprintf(broken,"fps=60\nnuc_correction=1%c2\n",0)>0 && !fclose(broken));
    assert(app_config_install_file(staged)<0 && !g_app_config_uploaded);
    broken=fopen(staged,"wb"); assert(broken);
    assert(fprintf(broken,"fps=60\nnuc_correction=1%0600d\n",0)>0 && !fclose(broken));
    assert(app_config_install_file(staged)<0 && !g_app_config_uploaded);
    const char *bad_sensor[]={"sensor_cint=0x06", "sensor_tint=0x5d7\nfps=30", "sensor_gfid=AE"};
    for (unsigned i=0;i<3;++i) {
        FILE *invalid=fopen(staged,"wb");assert(invalid);
        assert(fputs(bad_sensor[i],invalid)!=EOF && !fclose(invalid));
        assert(app_config_install_file(staged)==APP_CONFIG_INVALID_SENSOR && !g_app_config_uploaded);
    }
    FILE *bad_route=fopen(staged,"wb");assert(bad_route);
    assert(fputs("output_route=3\n",bad_route)!=EOF);
    assert(!fclose(bad_route) && app_config_install_file(staged)<0 && !g_app_config_uploaded);
    FILE *bad_nr=fopen(staged,"wb");assert(bad_nr);
    assert(fputs("temporal_nr_strength=90\n",bad_nr)!=EOF);
    assert(!fclose(bad_nr) && app_config_install_file(staged)<0 && !g_app_config_uploaded);
    for (const char **invalid=(const char*[]){"spatial_nr_strength=4\n","mesh_filter_strength=4\n",NULL};
         *invalid; ++invalid) {
        FILE *bad_spatial_nr=fopen(staged,"wb");assert(bad_spatial_nr);
        assert(fputs(*invalid,bad_spatial_nr)!=EOF);
        assert(!fclose(bad_spatial_nr) && app_config_install_file(staged)<0 && !g_app_config_uploaded);
    }
    FILE *bad_runtime=fopen(staged,"wb");assert(bad_runtime);
    assert(fputs("runtime_bpr_enable=2\n",bad_runtime)!=EOF);
    assert(!fclose(bad_runtime) && app_config_install_file(staged)<0 && !g_app_config_uploaded);
    FILE *bad_gain=fopen(staged,"wb");assert(bad_gain);
    assert(fputs("agc_weighted_adaptive_gain_max=1.4\nagc_weighted_adaptive_gain_min=5.0\n",bad_gain)!=EOF);
    assert(!fclose(bad_gain) && app_config_install_file(staged)<0 && !g_app_config_uploaded);
    const char *invalid_profiles[]={"\xef\xbb\xbf" " fps = 45\r\n", "fps=\n", "fps=bad\n",
                                    "fps=30\nfps=61\n", "fps=0\nfps=60\n", "fps=60.0"};
    for (size_t i=0;i<sizeof(invalid_profiles)/sizeof(invalid_profiles[0]);++i) {
        FILE *invalid=fopen(staged,"wb");assert(invalid);
        assert(fputs(invalid_profiles[i],invalid)!=EOF && !fclose(invalid));
        assert(app_config_install_file(staged)==APP_CONFIG_INVALID_FPS);
        assert(!g_app_config_uploaded && g_app_config.fps==30 && host_apply_calls==before_apply);
        original=fopen(APP_CONFIG_PATH,"rb");assert(original);
        size_t unchanged=fread(current_file,1,sizeof(current_file),original);fclose(original);
        assert(unchanged==old_size && !memcmp(current_file,old_file,old_size));
    }
    FILE *incoming=fopen(staged,"wb");assert(incoming);
    fwrite(profile,1,sizeof(profile)-1,incoming);fclose(incoming);
    assert(app_config_install_file(staged)==0 && g_app_config.fps==30 && host_apply_calls==before_apply);
    int before_switch=route_changes;
    assert(app_config_update_int("output_route",1)<0 && route_changes==before_switch);
    unsigned before_gsk_writes=host_sensor_writes;
    assert(!strcmp(app_config_set_sensor(ATTO_GSK, 0x016D, 1), "CFG_RESTART_REQUIRED"));
    for (unsigned i=ATTO_GFID;i<ATTO_SENSOR_COUNT;++i)
        assert(!strcmp(app_config_set_sensor(i,atto_sensor_specs[i].minimum,1),"CFG_RESTART_REQUIRED"));
    assert(host_sensor_writes==before_gsk_writes);
    assert(access(staged,F_OK)!=0);
    char backup[512];snprintf(backup,sizeof(backup),"%s.bak",APP_CONFIG_PATH);
    original=fopen(backup,"rb");assert(original);
    size_t backup_size=fread(current_file,1,sizeof(current_file),original);fclose(original);
    assert(backup_size==old_size && !memcmp(current_file,old_file,old_size));
    assert(app_config_save()<0 && set_remote("fps","30")<0 && g_app_config.fps==30);
    assert(set_remote("mipi_source","5")<0 && !strcmp(last_error.code,"OUTPUT_CFG_RESTART_REQUIRED"));
    assert(set_remote("nuc_correction","0")<0 && !strcmp(last_error.code,"CFG_RESTART_REQUIRED"));
    assert(set_remote("runtime_skip_frames","1")<0);
    original=fopen(APP_CONFIG_PATH,"rb");assert(original);
    size_t new_size=fread(current_file,1,sizeof(current_file),original);fclose(original);
    assert(new_size==sizeof(profile)-1 && !memcmp(current_file,profile,new_size));
    assert(app_config_load()==0 && g_app_config.fps==60 && host_apply_calls==before_apply+1);
    assert(app_config_get_int("runtime_skip_frames",&value)<0);
    assert(set_remote("fps","30")==0 && g_app_config.fps==30);
    original=fopen(APP_CONFIG_PATH,"rb");assert(original);
    new_size=fread(current_file,1,sizeof(current_file)-1,original);fclose(original);current_file[new_size]=0;
    assert(strstr(current_file,"fps=30") && !strstr(current_file,"output_mode="));
    assert(!strstr(current_file,"runtime_skip_frames="));
    assert(!strstr(current_file,"bpr_threshold=") && strstr(current_file,"runtime_bpr_enable=1"));
    assert(set_remote("tdc_sensor_enable","1")==0);
    assert(set_remote("tdc_lens_enable","1")==0);
    incoming=fopen(staged,"wb");assert(incoming);
    assert(fputs("# fps=45\nunknown=1\nruntime_skip_frames=5\nsensor_tint=0x05D6\nfps=30\n",incoming)!=EOF && !fclose(incoming));
    assert(app_config_install_file(staged)==0);
    assert(host_tdc_sensor_enable && host_tdc_lens_enable);
    assert(app_config_load()==0 && host_fps==30);
    assert(app_config_startup_sensor(ATTO_TINT)==0x05D6);
    assert(!host_tdc_sensor_enable && !host_tdc_lens_enable);
    puts("PASS: restart defaults omitted TDC switches to off after whole-file upload");
    /* A cold start and a restart from 60 FPS must agree on a hand-edited invalid file. */
    memset(&g_app_config,0,sizeof(g_app_config));
    host_fps=0;
    load_profile("fps=45\n");
    assert(g_app_config.fps==30 && host_fps==30);
    /* Startup defaults must not be mistaken for values already saved to disk. */
    int repairs=rename_calls;
    assert(!set_remote("fps","30") && rename_calls==repairs+1);
    assert(!app_config_load() && !set_remote("fps","30") && rename_calls==repairs+1);
    load_profile("fps=30\n");
    assert(!set_remote("output_route","0") && rename_calls==repairs+2);
    assert(!set_remote("output_route","0") && rename_calls==repairs+2);
    assert(!app_config_save() && rename_calls==repairs+3);
    puts("PASS: repeated writes skip complete CFG files but repair startup defaults and honor explicit Save");
    assert(set_remote("agc_weighted_enable","1") == 0);
    assert(agc_mode_take_request() == AGC_MODE_WEIGHTED);
    fail_rename = 1;
    assert(app_config_disable_agc() < 0 && cfg_snapshot().agc_weighted_enable);
    assert(agc_mode_take_request() == -1);
    assert(app_config_disable_agc() == 0 && agc_mode_take_request() == AGC_MODE_OFF);
    assert(!cfg_snapshot().agc_weighted_enable && !cfg_snapshot().agc_histogram_p1_p99_enable);
    puts("PASS: application CFG migrates once, remote SET replaces values, and restart prefers new path");
    puts("PASS: whole-file CFG upload, byte-exact backup, protection until restart and normal CFG loading");
    puts("PASS: 36 persistent Virtual COM settings, retired keys ignored on load and omitted on save");
    puts("PASS: legacy sensor_fps loads safely, is omitted on save and is unavailable for GET or SET");
    puts("PASS: startup FFC deferred, interval/wait/FFC immediate and Histogram cross-field bounds");
    puts("PASS: previous RAW filter keys ignored, Histogram smoothing preserved across save and reload");
}
'''


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="app_cfg_") as name:
        tmp = Path(name)
        (tmp / "hdal.h").write_text((ROOT / "tests/mocks/hdal.h").read_text(encoding="utf-8"), encoding="utf-8")
        path = ROOT / "Config/app_config.c"
        source = ('#define APP_CONFIG_DIR "' + tmp.as_posix() + '"\n'
                  '#define APP_CONFIG_PATH APP_CONFIG_DIR "/settings.cfg"\n'
                  '#define APP_CONFIG_LEGACY_PATH APP_CONFIG_DIR "/legacy.cfg"\n'
                  '#undef __LINUX\n'
                  '#include "Config/app_config.c"\n'
                  '#include "Control/Menu/config_menu.c"\n'
                  '#include "Control/Menu/sensor_menu.c"\n')
        shutil.copyfile(ROOT / "Config/Profiles/tiffany_thermal_default.cfg", tmp / "settings.cfg")
        unit = tmp / "cfg.c"
        unit.write_text(PREFIX + source + HARNESS, encoding="utf-8")
        exe = tmp / "cfg.exe"
        subprocess.run([cc, "-std=c11", "-D__LINUX", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-Wno-unused-function", "-Wno-unused-variable", "-ffunction-sections",
                        "-Wl,--gc-sections", "-I", str(tmp), "-I", str(ROOT), str(unit),
                        str(ROOT / "Config/config_schema.c"),
                        str(ROOT / "Config/config_apply.c"),
                        str(ROOT / "Config/config_defaults.c"),
                        str(ROOT / "Control/Menu/menu_input.c"),
                        str(ROOT / "Control/API/application_command.c"),
                        str(ROOT / "Enhancement/Noise/nr_worker.c"),
                        str(ROOT / "Enhancement/Noise/Temporal_NR/temporal_nr.c"),
                        str(ROOT / "Enhancement/AGC/agc_histogram_p1_p99.c"),
                        str(ROOT / "Enhancement/AGC/agc_weighted.c"),
                        str(ROOT / "Enhancement/AGC/agc_lut_worker.c"),
                        str(ROOT / "Enhancement/AGC/agc_tone_fit.c"),
                        str(ROOT / "Enhancement/Preview/preview_pack.c"),
                        str(ROOT / "Config/config_file.c"),
                        str(ROOT / "Enhancement/AGC/agc_mode.c"), "-pthread", "-lm", "-o", str(exe)],
                       env=env, check=True)
        # Reject 61 and 45 before selecting 60.
        sensor_input = b"w\n0123\n2\ns\nA0\n3\nw\n0273\n4\ns\n3\ns\n6\nr\nq\n"
        subprocess.run([str(exe)], input=sensor_input + b"1\n61\n0\n1\n45\n0\n1\n60\n0\n3\n2\n0\n4\n2\n0\n5\n3\n0\n1\n0\n2\n0\n0\n6\n0\n7\n1.5\n8\n4.8\n9\n1\n10\n150\n0\n", env=env, check=True)


if __name__ == "__main__":
    main()
