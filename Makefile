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
ifeq ($(RAW_STAGE_TIMING),1)
EXTRA_CFLAGS += -DRAW_STAGE_TIMING
endif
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
	Pipeline/menu.c \
	Config/app_config.c \
	Config/config_file.c \
	Config/hardware_config.c \
	Pipeline/liveview.c \
	ISP/Pseudo/pseudo.c \
	ISP/VPE/vpe_mirror.c \
	Pipeline/Output/video_output.c \
	Pipeline/UVC/uvc_output.c \
	Pipeline/command/command.c \
	Pipeline/command/vcom_protocol.c \
	Pipeline/command/virtual_com.c \
	Pipeline/command/application_command.c \
	Pipeline/command/cfg_upload.c \
	Pipeline/command/dfu_update.c \
	Driver/CDC/cdc.c \
	Pipeline/RTSP/rtsp_output.c \
	Correction/BPR/bpr.c \
	Correction/NUC/nuc.c \
	Correction/FFC/ffc.c \
	Correction/TDC/tdc.c \
	Enhancement/AGC/agc_mode.c \
	Enhancement/AGC/agc_histogram_p1_p99.c \
	Enhancement/AGC/agc_weighted.c \
	Enhancement/Denoise/raw_temporal_denoise.c \
	Enhancement/Denoise/Spatial/raw_spatial_denoise.c \
	Enhancement/Denoise/Temporal/raw_temporal_kernel.c \
	Enhancement/Gamma/gamma.c \
	ISP/menu.c \
	ISP/videoproc/videoproc_isp.c \
	Driver/GPIO/gpio_control.c \
	Driver/SPI/spi.c \
	Driver/I2C/i2c.c \
	Device/FOS/fos.c \
	Device/SensorTemp/sensor_temp.c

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
