#ifndef ATTO640_REGISTER_H
#define ATTO640_REGISTER_H

#include <stdint.h>

/* A failed register transaction could not restore the complete hardware state. */
#define ATTO_RESTORE_FAILED (-2)

typedef enum {
    ATTO_GSK, ATTO_GFID, ATTO_TINT, ATTO_CINT, ATTO_SENSOR_COUNT
} ATTO_SENSOR_FIELD;

typedef struct {
    const char *name, *label;
    uint16_t minimum, maximum;
} ATTO_SENSOR_SPEC;

/* UG038 issue 06, Tables 10, 15, 22, 27 and 28. CINT is the unshifted
 * GAIN code (0..5 = 1..6 pF). Keep the existing GSK command range. */
static const ATTO_SENSOR_SPEC atto_sensor_specs[ATTO_SENSOR_COUNT] = {
    [ATTO_GSK]  = {"gsk",  "GSK",  0,    0x03FF},
    [ATTO_GFID] = {"gfid", "GFID", 0x18, 0x00DD},
    [ATTO_TINT] = {"tint", "TINT", 10,   0x3FFF},
    [ATTO_CINT] = {"cint", "CINT", 0,    5},
};

/* UG038 Table 4, full width and USER_INTERLINE=0 in both driver modes.
 * Below 628 the row takes 665 clocks, otherwise TINT+41. Limit the
 * connection time to 80 us using the selected driver's PSYNC frequency. */
static inline unsigned atto_row_limit(unsigned fps)
{
    unsigned pclk = fps == 60 ? 19191919U : 9595960U;
    return pclk * 80U / 1000000U;
}

static inline unsigned atto_sensor_max(ATTO_SENSOR_FIELD field, unsigned fps)
{
    return field == ATTO_TINT ? atto_row_limit(fps) - 41U : atto_sensor_specs[field].maximum;
}

static inline int atto_sensor_valid(ATTO_SENSOR_FIELD field, long value, unsigned fps)
{
    return (unsigned)field < ATTO_SENSOR_COUNT &&
           value >= atto_sensor_specs[field].minimum && value <= (long)atto_sensor_max(field, fps);
}

int atto_sensor_read(ATTO_SENSOR_FIELD field, uint16_t *value);
int atto_sensor_write(ATTO_SENSOR_FIELD field, uint16_t value, unsigned fps);

#endif
