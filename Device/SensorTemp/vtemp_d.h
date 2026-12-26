#ifndef VTEMP_D_H
#define VTEMP_D_H

#include <stdint.h>

/* ATTO640 provides four stable samples at the end of each received row. */
#define VTEMP_D_ROWS 480U
#define VTEMP_D_SAMPLES_PER_ROW 4U

/* One capture owner supplies a validated view into the current frame.
 * No pointers to capture memory survive this call. Reset after joining it. */
void vtemp_d_add_frame(const uint8_t *first_samples, unsigned stride_bytes);
void vtemp_d_reset(void);

/* Separate from the ADC used by TDC and calibration. No stale or fallback values. */
typedef struct {
	float celsius;
	unsigned frames, age_ms;
} VTEMP_D_READING;

int vtemp_d_read(VTEMP_D_READING *out);

#endif
