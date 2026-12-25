#ifndef SENSOR_TEMP_H
#define SENSOR_TEMP_H

/* Separate from the ADC used by TDC and calibration. No stale or fallback values. */
typedef struct {
	float celsius;
	unsigned frames, age_ms;
} VTEMP_D_READING;

int vtemp_d_read(VTEMP_D_READING *out);

int sensor_temp_read(float *temp_c);
int lens_temp_read(float *temp_c);

#endif
