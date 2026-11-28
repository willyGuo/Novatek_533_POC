#ifndef FFC_FILES_H
#define FFC_FILES_H

#ifndef FFC_SHADING_DIR
#define FFC_SHADING_DIR "/mnt/userdata/thermal_op"
#endif
#define FFC_SHADING_PATH FFC_SHADING_DIR "/ffc_shading.bin"
#define FFC_SHADING_WIDTH 640U
#define FFC_SHADING_HEIGHT 480U
#define FFC_SHADING_HEADER_WORDS 8U
#define FFC_SHADING_FILE_BYTES (FFC_SHADING_HEADER_WORDS * 4U + FFC_SHADING_WIDTH * FFC_SHADING_HEIGHT * 2U)

/* Validate before commit, then publish to the running correction stage if bound. */
const char *ffc_install_shading_file(const char *path);
int ffc_shading_is_ready(void);

#endif
