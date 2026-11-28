#ifndef HARDWARE_CONFIG_H
#define HARDWARE_CONFIG_H

// #define THERMAL_ISP_CONFIG_PATH "/mnt/userdata/isp_ty640_0.cfg"
#ifndef THERMAL_ISP_CONFIG_PATH
#define THERMAL_ISP_CONFIG_PATH "/mnt/userdata/isp_atto640_0.cfg"
#define THERMAL_ISP_CONFIG_LEGACY_PATH "/mnt/app/isp/isp_atto640_0.cfg"
#endif

/*
 * Shared HDAL and Vendor ISP route ID for the thermal pipeline.
 * VCAP, VideoProc ISP, Gamma, and BPR/DPC must all use this value.
 */
extern const unsigned int g_thermal_pipeline_id;

#endif
