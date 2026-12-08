#ifndef TDC_DIAGNOSTIC_H
#define TDC_DIAGNOSTIC_H

#define TDC_DIAGNOSTIC_POINTS 10U

typedef struct {
	float sensor_k;
	float lens_k;
	float drift_dn;
	float expected_drift_dn;
	int correction_dn;
	int expected_dn;
	int gfx_raw_dn;
	int passed;
} TDC_DIAGNOSTIC_POINT;

typedef struct {
	float reference_c;
	float sensor_c;
	float lens_c;
	int raw_in_dn;
	unsigned passed;
	TDC_DIAGNOSTIC_POINT points[TDC_DIAGNOSTIC_POINTS];
} TDC_DIAGNOSTIC;

/* Call through Liveview so the GFX engine stays initialized and serialized. */
const char *tdc_run_diagnostic(TDC_DIAGNOSTIC *result);

#endif
