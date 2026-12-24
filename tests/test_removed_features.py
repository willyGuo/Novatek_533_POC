"""Host regression for the remaining CFG parser and AGC mode state machine."""
import os
from pathlib import Path
import runpy
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def main():
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    if not compiler:
        raise RuntimeError("A host C compiler is required")
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="remaining_features_") as directory:
        tmp = Path(directory)
        # Existing host type declarations cover the correction module headers.
        types = runpy.run_path(str(ROOT / "tests/test_nuc_two_point.py"))["HDAL"]
        (tmp / "hdal.h").write_text(types, encoding="utf-8")
        source_path = ROOT / "Config/app_config.c"
        source = source_path.read_text(encoding="utf-8")
        source = source[:source.index("static int cfg_apply_runtime")]
        import re
        source = re.sub(r'#include "([^"]+)"', lambda m:
            '#include "' + (source_path.parent / m[1]).resolve().as_posix() + '"'
            if (source_path.parent / m[1]).exists() else m[0], source)
        prefix = "#include <direct.h>\n#define mkdir(path, mode) _mkdir(path)\n" if os.name == "nt" else ""
        harness = r'''
#include <assert.h>
int main(void) {
    APP_CONFIG_VALUES c = {0};
    FILE *fp = fopen("default.cfg", "r");
    char line[256]; int count = 0;
    assert(fp);
    while (fgets(line, sizeof(line), fp)) {
        char *key = cfg_trim(line), *equal = strchr(key, '=');
        if (!equal || *key == '#') continue;
        *equal = 0;
        assert(cfg_store_pair(&c, cfg_trim(key), cfg_trim(equal+1)) == 0);
        count++;
    }
    fclose(fp); assert(count >= 15);
    assert(c.fps == 30 && c.nuc_correction == 1);
    AGC_WEIGHTED_PARAMS defaults;
    agc_weighted_get_params(&defaults);
    assert(defaults.gain_limit_tenths == 10 && defaults.gain_limit_high_span_dn == 0);
    assert(c.weighted.gain_limit_tenths == defaults.gain_limit_tenths);
    assert(c.weighted.gain_limit_high_span_dn == defaults.gain_limit_high_span_dn);
    assert(cfg_store_pair(&c, "agc_histogram_p1_p99_enable", "1") == 0);
    assert(c.agc_histogram_p1_p99_enable == 1);
    assert(cfg_store_pair(&c, "agc_weighted_enable", "1") == 0);
    assert(c.agc_weighted_enable == 1 && c.agc_histogram_p1_p99_enable == 0);
    assert(cfg_store_pair(&c, "agc_histogram_p1_p99_enable", "1") == 0);
    assert(c.agc_histogram_p1_p99_enable == 1 && c.agc_weighted_enable == 0);
    assert(cfg_store_pair(&c, "agc_weighted_gain_limit_low", "0.7") == 0);
    assert(c.weighted.gain_limit_low_tenths == 7);
    assert(cfg_store_pair(&c, "agc_weighted_clip_limit", "2.5") == 0);
    assert(c.weighted.clip_tenths == 25);
    assert(cfg_store_pair(&c, "agc_weighted_clip_limit", "2.55") == -1);
    assert(c.weighted.clip_tenths == 25);
    assert(cfg_store_pair(&c, "agc_weighted_gain_limit", "nan") == -1);
    assert(cfg_store_pair(&c, "agc_weighted_gain_limit", "4.1") == 0);
    assert(c.weighted.gain_limit_tenths == 41);
    assert(cfg_store_pair(&c, "agc_weighted_gain_limit_low", "8.5") == 0);
    assert(c.weighted.gain_limit_low_tenths == 85);
    assert(cfg_store_pair(&c, "agc_weighted_gain_limit", "429496729.5") == 0);
    assert(c.weighted.gain_limit_tenths == UINT32_MAX);
    assert(cfg_store_pair(&c, "agc_weighted_gain_limit", "429496729.6") == -1);
    assert(cfg_store_pair(&c, "agc_weighted_gain_limit_low", "8.55") == -1);
    assert(c.weighted.gain_limit_tenths == UINT32_MAX && c.weighted.gain_limit_low_tenths == 85);
    assert(cfg_store_pair(&c, "agc_weighted_gain_limit_high_span_dn", "4096") == -1);
    assert(cfg_store_pair(&c, "agc_weighted_fast_optimize_enable", "1") == 1);
    assert(cfg_store_pair(&c, "agc_weighted_fast_optimize_strength_percent", "100") == 1);
    assert(cfg_store_pair(&c, "agc_weighted_redistribute", "0") == 1);
    assert(cfg_store_pair(&c, "agc_weighted_histogram_mode", "0") == 1);
    assert(cfg_store_pair(&c, "agc_histogram_p1_p99_temporal_previous_percent", "99") == 0);
    assert(cfg_store_pair(&c, "agc_histogram_p1_p99_temporal_previous_percent", "100") == -1);
    assert(c.histogram_p1_p99.temporal_previous_percent == 99);
    assert(cfg_store_pair(&c, "fps", "bad") == -1 && c.fps == 30);
    assert(cfg_store_pair(&c, "pseudo_color_mode", "3") == 0);
    assert(cfg_store_pair(&c, "pseudo_color_mode", "4") == -1);
    assert(cfg_store_pair(&c,"runtime_bpr_enable","0")==0 && !c.runtime_bpr_enable);
    assert(cfg_store_pair(&c,"runtime_bpr_enable","1")==0 && c.runtime_bpr_enable);
    assert(cfg_store_pair(&c,"runtime_bpr_enable","2")==-1 && c.runtime_bpr_enable);
    const char *removed[] = {"output_mode", "cfg_boot_load", "clahe_enable", "dde_enable",
        "agc_fieldscale_enable", "agc_min_max_tone_curve_enable",
        "videoproc_af_enable", "videoproc_wdr_enable",
        "videoproc_defog_enable", "videoproc_3dnr_enable",
        "bpr_threshold", "runtime_bpr_threshold"};
    for (unsigned int i=0; i<sizeof(removed)/sizeof(removed[0]); i++)
        assert(cfg_store_pair(&c, removed[i], "1") == 1);
    puts("PASS: default CFG, Weighted decimals/ranges, AGC mutual exclusion, retired/fixed keys ignored");
    return 0;
}
'''
        unit = tmp / "cfg.c"
        unit.write_text(prefix + source + harness, encoding="utf-8")
        shutil.copyfile(ROOT / "Config/tiffany_thermal_default.cfg", tmp / "default.cfg")
        exe = tmp / ("cfg.exe" if os.name == "nt" else "cfg")
        subprocess.run([compiler, "-std=c11", "-O2", "-D__LINUX", "-pthread", "-Wall", "-Wextra", "-Werror",
                        "-Wno-unused-function", "-Wno-unused-variable", "-ffunction-sections",
                        "-Wl,--gc-sections", "-I", str(tmp), str(unit),
                        str(ROOT / "Pipeline/menu_input.c"),
                        str(ROOT / "Enhancement/AGC/agc_histogram_p1_p99.c"),
                        str(ROOT / "Enhancement/AGC/agc_mode.c"),
                        str(ROOT / "Enhancement/AGC/agc_weighted.c"), "-lm", "-o", str(exe)],
                       env=env, check=True)
        subprocess.run([str(exe)], cwd=tmp, env=env, check=True)
        unit.write_text(r'''
#include <assert.h>
#include <stdio.h>
#include "Enhancement/AGC/agc_mode.h"
int main(void) {
    assert(agc_mode_set((AGC_MODE)3) == -1);
    assert(agc_mode_set(AGC_MODE_HISTOGRAM_P1_P99) == 0);
    agc_mode_begin_session();
    assert(agc_mode_request(AGC_MODE_OFF) == 0);
    assert(agc_mode_take_request() == AGC_MODE_OFF);
    assert(agc_mode_take_request() == -1);
    assert(agc_mode_set(AGC_MODE_OFF) == 0);
    assert(agc_mode_request(AGC_MODE_HISTOGRAM_P1_P99) == 0);
    assert(agc_mode_take_request() == AGC_MODE_HISTOGRAM_P1_P99);
    assert(agc_mode_request(AGC_MODE_WEIGHTED)==0);
    assert(agc_mode_take_request()==AGC_MODE_WEIGHTED);
    assert(agc_mode_request(AGC_MODE_OFF)==0);
    assert(agc_mode_request(AGC_MODE_HISTOGRAM_P1_P99)==0);
    assert(agc_mode_take_request()==AGC_MODE_HISTOGRAM_P1_P99);
    assert(agc_mode_request((AGC_MODE)3)<0);
    puts("PASS: Histogram/Weighted/off live requests and removed AGC mode rejection");
    return 0;
}
''', encoding="utf-8")
        subprocess.run([compiler, "-std=c11", "-D__LINUX", "-Wall", "-Wextra", "-Werror", "-pthread",
                        "-I", str(ROOT), str(unit), str(ROOT / "Enhancement/AGC/agc_mode.c"),
                        str(ROOT / "Pipeline/menu_input.c"),
                        str(ROOT / "Enhancement/AGC/agc_histogram_p1_p99.c"),
                        str(ROOT / "Enhancement/AGC/agc_weighted.c"), "-lm", "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True)


if __name__ == "__main__":
    main()
