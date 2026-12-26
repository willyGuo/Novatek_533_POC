#ifndef ENHANCEMENT_GAMMA_PROFILE_H
#define ENHANCEMENT_GAMMA_PROFILE_H

#include <stddef.h>
#include <stdint.h>

enum { GAMMA_POINTS = 129, GAMMA_MIN = 10, GAMMA_MAX = 300, GAMMA_STEP = 5 };

/* Gamma in hundredths. Zero identifies a curve without an exact scalar match. */
typedef struct {
    int enable, manual, separate;
    uint32_t lut[GAMMA_POINTS];
} GAMMA_PROFILE;

int gamma_parse_value(const char *text);
int gamma_identify(const GAMMA_PROFILE *profile);
void gamma_generate(GAMMA_PROFILE *profile, int hundredths);
/* The caller serializes ISP edits and commits or removes the staged file. */
const char *gamma_profile_stage(const char *path, const GAMMA_PROFILE *saved,
                                const GAMMA_PROFILE *next, int replace_lut,
                                char *temporary, size_t capacity);

#endif
