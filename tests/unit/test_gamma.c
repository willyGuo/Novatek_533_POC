#include "Enhancement/Gamma/gamma.h"
#include "Enhancement/Gamma/gamma_control.h"
#include "Enhancement/Gamma/gamma_profile.h"
#include "vendor_isp.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static int locked, running = 1;
void liveview_control_lock(void) { assert(!locked); locked = 1; }
void liveview_control_unlock(void) { assert(locked); locked = 0; }
int liveview_is_running(void) { return running; }

static void check_levels(void)
{
    GAMMA_PROFILE profile = {0};
    for (int level = GAMMA_MIN; level <= GAMMA_MAX; level += GAMMA_STEP) {
        gamma_generate(&profile, level);
        assert(gamma_identify(&profile) == level);
        assert(profile.lut[0] == 0 && profile.lut[128] == 1023);
        for (int i = 1; i < GAMMA_POINTS; ++i)
            assert(profile.lut[i] >= profile.lut[i - 1]);
        profile.lut[127]--;
        assert(!gamma_identify(&profile));
    }
    const char *bad[] = {"", " 1", "1.", "1e0", "nan", "inf", "0.05", "3.05",
                         "-1", "1.16", "1.555", "0.701", "0", "2.5x", "1,50"};
    for (unsigned i = 0; i < sizeof(bad)/sizeof(*bad); ++i)
        assert(gamma_parse_value(bad[i]) < 0);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    check_levels();
    const char *test = argv[1];
    GAMMA_PROFILE original = {.enable = 1};
    gamma_generate(&original, 70);
    if (!strcmp(test, "custom")) original.lut[1]++;
    mock_isp.gamma.enable = 1;
    mock_isp.gamma.auto_sel = 2;
    mock_isp.gamma.mode = !strcmp(test, "auto") ? 0 : IQ_OP_TYPE_MANUAL;
    mock_isp.gamma.manual_separate_enable = !strcmp(test, "rgb");
    mock_isp.gamma.manual_lut_r[5] = 88;
    memcpy(mock_isp.gamma.manual_lut, original.lut, sizeof(original.lut));
    GAMMA_STATUS s;
    assert(!gamma_curve_status(&s));
    assert(gamma_init_from_isp() == HD_OK);
    assert(gamma_curve_status(&s) && s.enabled && s.saved_enabled);
    if (!strcmp(test, "custom") || !strcmp(test, "auto") || !strcmp(test, "rgb"))
        assert(!s.value && !s.saved_value);
    else assert(s.saved_value == 70 && s.value == 70);
    const char *error = NULL;
    if (!strcmp(test, "custom")) {
        assert(!gamma_edit_curve("keep", "0", 1, &s));
        assert(!s.enabled && !s.saved_enabled && s.saved_value == 0);
        assert(!memcmp(mock_isp.gamma.manual_lut, original.lut, sizeof(original.lut)));
    } else if (!strcmp(test, "preview")) {
        assert(!gamma_edit_curve("1.50", "1", 0, &s));
        assert(mock_isp.gamma.manual_lut[64] == 644 && s.value == 150 && s.saved_value == 70);
        assert(!gamma_edit_curve("keep", "1", 0, &s));
        assert(s.value == 70 && mock_isp.gamma.manual_lut[64] == 380);
        running = 0;
        assert(gamma_edit_curve("1", "1", 1, &s));
        running = 1;
        gamma_config_uploaded();
        assert(!strcmp(gamma_edit_curve("1", "1", 1, &s), "GAMMA_RESTART_REQUIRED"));
        assert(gamma_init_from_isp() == HD_OK && gamma_curve_status(&s) && !s.restart_required);
    } else if (!strcmp(test, "bad") || !strcmp(test, "stale")) {
        error = gamma_edit_curve("1.5", "1", 1, &s);
        assert(error && !strcmp(error, !strcmp(test, "bad") ? "GAMMA_CFG_INVALID" : "GAMMA_RESTART_REQUIRED"));
        assert(!mock_isp_sets);
    } else if (!strcmp(test, "fail_apply")) {
        mock_fail_set = 1;
        error = gamma_edit_curve("1.5", "1", 1, &s);
        assert(error && !strcmp(error, "GAMMA_APPLY_FAILED"));
        assert(gamma_curve_status(&s) && s.value == 70 && s.saved_value == 70);
    } else if (!strcmp(test, "fail_commit") || !strcmp(test, "fail_restore")) {
        assert(!gamma_edit_curve("1.20", "1", 0, &s));
        IQT_GAMMA_PARAM preview = mock_isp;
        if (!strcmp(test, "fail_restore")) mock_fail_set = 3;
        error = gamma_edit_curve("1.5", "0", 1, &s);
        assert(error && gamma_curve_status(&s) && s.saved_value == 70);
        if (mock_fail_set) {
            assert(!strcmp(error, "GAMMA_RESTORE_FAILED") && s.restart_required);
        } else {
            assert(!strcmp(error, "GAMMA_CFG_SAVE_FAILED") && s.enabled && s.value == 120);
            assert(!memcmp(&preview, &mock_isp, sizeof(preview)));
        }
    } else {
        assert(!gamma_edit_curve("1.50", "0", 1, &s));
        assert(!s.enabled && !s.saved_enabled && s.value == 150 && s.saved_value == 150);
        assert(mock_isp.gamma.mode == IQ_OP_TYPE_MANUAL && !mock_isp.gamma.manual_separate_enable);
        assert(mock_isp.gamma.auto_sel == 2 && mock_isp.gamma.manual_lut_r[5] == 88);
        gamma_reset();
        assert(!gamma_curve_status(&s));
        assert(gamma_init_from_isp() == HD_OK && gamma_curve_status(&s));
        assert(!s.enabled && s.value == 150 && s.saved_value == 150);
    }
    assert(!locked);
    return 0;
}
