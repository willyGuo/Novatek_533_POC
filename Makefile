MODULE_NAME = Tiffany_thermal_533
# DIRs
VOS_DRIVER_DIR = $(NVT_VOS_DIR)/drivers
HDAL_SAMPLE_DIR = $(NVT_HDAL_DIR)/samples
OUTPUT_DIR = $(HDAL_SAMPLE_DIR)/output
# INCs
VOS_INC_PATH = $(VOS_DRIVER_DIR)/include
HDAL_INC_PATH = $(NVT_HDAL_DIR)/include
HDAL_LIB_PATH = $(NVT_HDAL_DIR)/output
VOS_LIB_PATH = $(NVT_VOS_DIR)/output
# INC FLAGs
EXTRA_INCLUDE += \
	-I$(NVT_HDAL_DIR)/vendor/cv/include \
	-I$(HDAL_INC_PATH) \
	-I$(VOS_INC_PATH) \
	-I$(NVT_VOS_DIR)/include \
	-I$(LIBRARY_DIR)/include \
	-I$(NVT_DRIVER_DIR)/include \
	-I$(NVT_HDAL_DIR)/vendor/media/include \
	-I$(NVT_HDAL_DIR)/vendor/isp/include \

###############################################################################
# Linux Makefile                                                              #
###############################################################################
ifeq ($(NVT_PRJCFG_CFG),Linux)
EXTRA_CFLAGS += $(NVT_ASAN)
EXTRA_LDFLAGS = \
	$(NVT_ASAN) \
	-L$(HDAL_LIB_PATH) -lhdal -lm -lpthread \
	-L$(NVT_HDAL_DIR)/vendor/output -lvendor_media -lvendor_isp \
	-L$(NVT_HDAL_DIR)/vendor/output -lprebuilt_isp \
	-L$(NVT_HDAL_DIR)/vendor/output -lvendor_cv -lprebuilt_cv \
	-L$(VOS_LIB_PATH) -lvos \
	-L$(LIBRARY_DIR)/output \
	-L$(NVT_DRIVER_DIR)/output \
	-Wl,--start-group \
	-l:libuvac.a -l:libuvcp.a \
	-l:libusb2dev.a \
	-l:libutility.a -l:libSxTimer.a -l:libfwsrv.a \
	-l:libfdt.a -l:libzlib.a -l:libstrg.a \
	-l:libmsdcnvt.a -l:libumsd.a \
	-l:libFileSys.a -l:libFsLinux.a \
	-Wl,--end-group -lrt -lstdc++
SRC += \
	main.c \
	app.c \
	Config/app_config.c \
	Config/config_apply.c \
	Config/config_defaults.c \
	Config/config_file.c \
	Config/config_schema.c \
	Config/hardware_config.c \
	Control/API/application_command.c \
	Control/API/liveview_control.c \
	Control/FirmwareUpdate/dfu_update.c \
	Control/Menu/config_menu.c \
	Control/Menu/isp_menu.c \
	Control/Menu/liveview_menu.c \
	Control/Menu/menu.c \
	Control/Menu/menu_input.c \
	Control/Menu/sensor_menu.c \
	Control/Menu/videoproc_menu.c \
	Control/VirtualCOM/cfg_upload.c \
	Control/VirtualCOM/command.c \
	Control/VirtualCOM/command_json.c \
	Control/VirtualCOM/vcom_protocol.c \
	Control/VirtualCOM/virtual_com.c \
	Correction/BPR/bpr.c \
	Correction/BPR/bpr_cpu.c \
	Correction/FFC/ffc.c \
	Correction/NUC/nuc.c \
	Correction/TDC/tdc.c \
	Device/CPLD/cpld.c \
	Device/Sensor/ATTO640/atto640_register.c \
	Device/SensorTemp/sensor_temp.c \
	Device/SensorTemp/vtemp_d.c \
	Device/Shutter/shutter.c \
	Driver/CDC/cdc.c \
	Driver/GPIO/gpio_control.c \
	Driver/I2C/i2c.c \
	Enhancement/AGC/agc_histogram_p1_p99.c \
	Enhancement/AGC/agc_lut_worker.c \
	Enhancement/AGC/agc_mode.c \
	Enhancement/AGC/agc_tone_fit.c \
	Enhancement/AGC/agc_weighted.c \
	Enhancement/Gamma/gamma.c \
	Enhancement/Gamma/gamma_profile.c \
	Enhancement/Noise/nr_worker.c \
	Enhancement/Noise/Temporal_NR/temporal_nr.c \
	Enhancement/Preview/preview_pack.c \
	ISP/Pseudo/pseudo.c \
	ISP/VPE/vpe_mirror.c \
	Pipeline/Buffer/buffer_pool.c \
	Pipeline/Buffer/frame_sync.c \
	Pipeline/Buffer/raw_buffer.c \
	Pipeline/Buffer/thermal_buffer.c \
	Pipeline/Calibration/calibration_control.c \
	Pipeline/Calibration/ffc_sequence.c \
	Pipeline/Diagnostics/pipeline_profile.c \
	Pipeline/Export/raw_points.c \
	Pipeline/Export/raw_transfer.c \
	Pipeline/Export/recording.c \
	Pipeline/Export/snapshot.c \
	Pipeline/Input/atto640_input.c \
	Pipeline/Input/video_capture.c \
	Pipeline/Output/DSI/dsi_frame.c \
	Pipeline/Output/DSI/dsi_output.c \
	Pipeline/Output/DSI/dsi_video.c \
	Pipeline/Output/DSI/mipi_raw.c \
	Pipeline/Output/UVC/uvc_output.c \
	Pipeline/Output/output_route.c \
	Pipeline/Processing/display_pipeline.c \
	Pipeline/Processing/raw_pipeline.c \
	Pipeline/Processing/test_pattern.c \
	Pipeline/Processing/tone_control.c \
	Pipeline/liveview.c

###############################################################################
# rtos Makefile                                                               #
###############################################################################
else ifeq ($(NVT_PRJCFG_CFG),rtos)
# DIRs
RTOS_KERNEL_DIR = $(KERNELDIR)/lib/FreeRTOS
RTOS_LIB_DIR = $(KERNELDIR)/lib
RTOS_CURR_DEMO_DIR = $(KERNELDIR)/demos/novatek/$(SDK_CODENAME)
RTOS_POSIX_DIR = $(KERNELDIR)/lib/FreeRTOS-Plus-POSIX
RTOS_POSIX_SRC_DIR = $(RTOS_POSIX_DIR)/source

#INCs for EXTRA_CFLAGS

EXTRA_INCLUDE += \
	-I$(RTOS_LIB_DIR) \
	-I$(RTOS_KERNEL_DIR)/portable/GCC/ARM_CA9  \
	-I$(RTOS_KERNEL_DIR)/include \
	-I$(RTOS_KERNEL_DIR)/include/private \
	-I$(RTOS_CURR_DEMO_DIR)/include \
	-I$(RTOS_POSIX_DIR)/include \
	-I$(RTOS_POSIX_DIR)/include/portable/novatek \
	-I$(LIBRARY_DIR)/include

EXTRA_CFLAGS += -Wno-format

endif

include $(NVT_HDAL_DIR)/executable.mk
