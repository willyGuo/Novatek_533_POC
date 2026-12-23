#ifndef NUC_FILES_H
#define NUC_FILES_H

#ifndef NUC_DIR
#define NUC_DIR "/mnt/userdata/thermal_op"
#endif
#define NUC_TABLE_BYTES (640U * 480U * 2U)

enum { NUC_IDLE, NUC_WAIT_LOW, NUC_WAIT_HIGH, NUC_WAIT_PAIR };

/* Recover before starting file transfers or loading either correction table. */
int nuc_recover_pending_tables(void);

/* Call with the Liveview control lock held. */
int nuc_calibration_phase(void);
int nuc_calibration_frame_sent(int high);
const char *nuc_install_table_pair(const char *path, int activate);
const char *nuc_install_calibration_bundle(const char *path);

#endif
