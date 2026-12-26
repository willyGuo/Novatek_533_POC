#include "gamma_profile.h"
#include "../../Config/config_file.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

int gamma_parse_value(const char *text)
{
    if (!text || text[0] < '0' || text[0] > '3') return -1;
    int value = (*text++ - '0') * 100;
    if (*text == '.') {
        ++text;
        if (*text < '0' || *text > '9') return -1;
        value += (*text++ - '0') * 10;
        if (*text >= '0' && *text <= '9') value += *text++ - '0';
    }
    if (*text || value < GAMMA_MIN || value > GAMMA_MAX || value % GAMMA_STEP)
        return -1;
    return value;
}

static uint32_t gamma_point(unsigned index, int hundredths)
{
    return (uint32_t)(1023.0 * pow(index / 128.0, 100.0 / hundredths) + 0.5);
}

void gamma_generate(GAMMA_PROFILE *profile, int hundredths)
{
    profile->manual = 1;
    profile->separate = 0;
    for (unsigned i = 0; i < GAMMA_POINTS; ++i)
        profile->lut[i] = gamma_point(i, hundredths);
}

int gamma_identify(const GAMMA_PROFILE *profile)
{
    if (!profile->manual || profile->separate) return 0;
    for (int value = GAMMA_MIN; value <= GAMMA_MAX; value += GAMMA_STEP) {
        if (profile->lut[64] != gamma_point(64, value)) continue;
        unsigned i = 0;
        while (i < GAMMA_POINTS && profile->lut[i] == gamma_point(i, value)) ++i;
        if (i == GAMMA_POINTS) return value;
    }
    return 0;
}

/* Preserve all bytes outside the value spans, including comments and CRLF. */
enum field { ENABLE, MODE, SEPARATE, LUT, FIELD_COUNT };
typedef struct {
    const char *begin, *end;
    enum field field;
} SPAN;

static const char *skip_space(const char *p, const char *end)
{
    while (p < end && (*p == ' ' || *p == '\t')) ++p;
    return p;
}

static int matches(const char *p, const char *end, const char *key)
{
    return (size_t)(end - p) == strlen(key) && !memcmp(p, key, end - p);
}

static int read_value(SPAN span, GAMMA_PROFILE *profile)
{
    const char *p = span.begin;
    unsigned count = span.field == LUT ? GAMMA_POINTS : 1;
    for (unsigned i = 0; i < count; ++i) {
        p = skip_space(p, span.end);
        if (p == span.end || *p < '0' || *p > '9') return -1;
        unsigned value = 0;
        while (p < span.end && *p >= '0' && *p <= '9') {
            value = value * 10 + (unsigned)(*p++ - '0');
            if (value > (span.field == LUT ? 1023U : 1U)) return -1;
        }
        if (span.field == LUT) profile->lut[i] = value;
        else if (span.field == ENABLE) profile->enable = value;
        else if (span.field == MODE) profile->manual = value;
        else profile->separate = value;
        p = skip_space(p, span.end);
        if (i + 1 < count && (p == span.end || *p++ != ',')) return -1;
    }
    return p == span.end ? 0 : -1;
}

static int find_fields(const char *data, size_t length, SPAN *spans, GAMMA_PROFILE *profile)
{
    static const char *const keys[] = {"enable", "mode", "manual_separate_enable", "manual_lut"};
    const char *p = data, *end = data + length;
    unsigned seen = 0;
    int inside = 0, sections = 0, count = 0;
    if (length >= 3 && !memcmp(p, "\xef\xbb\xbf", 3)) p += 3;
    while (p < end) {
        const char *eol = memchr(p, '\n', end - p);
        if (!eol) eol = end;
        const char *start = skip_space(p, eol);
        p = eol < end ? eol + 1 : end;
        if (start == eol || (!inside && *start != '[')) continue;
        for (const char *q = start; q < eol; ++q) {
            if (*q == '#' || *q == ';' || (*q == '/' && q + 1 < eol && q[1] == '/')) {
                eol = q;
                break;
            }
        }
        while (eol > start && (eol[-1] == '\r' || eol[-1] == ' ' || eol[-1] == '\t')) --eol;
        if (start == eol) continue;
        if (*start == '[') {
            inside = matches(start, eol, "[GAMMA]");
            if (inside && ++sections > 1) return -1;
            continue;
        }
        const char *eq = memchr(start, '=', eol - start);
        if (!eq) return -1;
        const char *key_end = eq;
        while (key_end > start && (key_end[-1] == ' ' || key_end[-1] == '\t')) --key_end;
        for (unsigned k = 0; k < FIELD_COUNT; ++k) {
            if (!matches(start, key_end, keys[k])) continue;
            if (seen & (1U << k)) return -1;
            seen |= 1U << k;
            SPAN span = {skip_space(eq + 1, eol), eol, (enum field)k};
            if (read_value(span, profile)) return -1;
            spans[count++] = span;
            break;
        }
    }
    return (seen | (1U << SEPARATE)) == (1U << FIELD_COUNT) - 1U ? count : -1;
}

static int write_profile(FILE *out, const char *data, size_t length, const SPAN *spans,
                         int count, const GAMMA_PROFILE *next, int replace_lut)
{
    const char *p = data;
    for (int i = 0; i < count; ++i) {
        enum field field = spans[i].field;
        if (field != ENABLE && !replace_lut) continue;
        size_t size = (size_t)(spans[i].begin - p);
        if (fwrite(p, 1, size, out) != size) return -1;
        if (field == LUT) {
            for (unsigned j = 0; j < GAMMA_POINTS; ++j)
                if (fprintf(out, "%s%u", j ? "," : "", (unsigned)next->lut[j]) < 0)
                    return -1;
        } else {
            int value = field == ENABLE ? next->enable : field == MODE ? next->manual : next->separate;
            if (fprintf(out, "%d", value) < 0) return -1;
        }
        p = spans[i].end;
    }
    size_t remaining = (size_t)(data + length - p);
    if (fwrite(p, 1, remaining, out) != remaining) return -1;
    return config_file_sync(out);
}

const char *gamma_profile_stage(const char *path, const GAMMA_PROFILE *saved,
                                const GAMMA_PROFILE *next, int replace_lut,
                                char *temporary, size_t capacity)
{
    FILE *input = fopen(path, "rb");
    if (!input) return "GAMMA_CFG_READ_FAILED";
    const char *error = "GAMMA_CFG_READ_FAILED";
    char *data = NULL;
    if (fseek(input, 0, SEEK_END)) goto done;
    long length = ftell(input);
    if (length <= 0 || length > 2L * 1024 * 1024 || fseek(input, 0, SEEK_SET)) goto done;
    data = malloc((size_t)length);
    if (!data || fread(data, 1, length, input) != (size_t)length ||
        fgetc(input) != EOF || ferror(input)) goto done;
    SPAN spans[FIELD_COUNT];
    GAMMA_PROFILE actual = {0};
    int count = find_fields(data, length, spans, &actual);
    error = "GAMMA_CFG_INVALID";
    if (count < 0 || memchr(data, 0, length)) goto done;
    error = "GAMMA_RESTART_REQUIRED";
    if (actual.enable != saved->enable || actual.manual != saved->manual ||
        actual.separate != saved->separate || memcmp(actual.lut, saved->lut, sizeof(actual.lut)))
        goto done;
    error = "GAMMA_CFG_SAVE_FAILED";
    FILE *out = config_file_stage(path, temporary, capacity);
    if (!out) goto done;
    int result = write_profile(out, data, length, spans, count, next, replace_lut);
    if (fclose(out) || result) remove(temporary);
    else error = NULL;
done:
    free(data);
    fclose(input);
    return error;
}
