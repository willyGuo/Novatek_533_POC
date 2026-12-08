#ifndef TDC_FILES_H
#define TDC_FILES_H

#ifndef TDC_DIR
#define TDC_DIR "/mnt/userdata/thermal_op"
#endif
#define TDC_FILE_DCC TDC_DIR "/DCC_value.bin"
#define TDC_FILE_LC TDC_DIR "/LC_value.bin"
#define TDC_RAW_WIDTH 640U
#define TDC_RAW_HEIGHT 480U
#define TDC_RAW_PIXELS (TDC_RAW_WIDTH * TDC_RAW_HEIGHT)
#define TDC_RAW_BYTES (TDC_RAW_PIXELS * 2U)
#define TDC_TABLE_BYTES (TDC_RAW_PIXELS * 4U)

#endif
