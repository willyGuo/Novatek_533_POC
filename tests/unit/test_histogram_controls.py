"""Independent percentile ranks and numeric invariants for NT533 RAW12 Histogram."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HARNESS = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "Enhancement/AGC/agc_histogram_p1_p99.h"
#include "Enhancement/AGC/agc_mode.h"
#include "Enhancement/AGC/agc_weighted.c"
#include "Enhancement/Preview/preview_pack.c"
AGC_MODE agc_mode_get(void) { return AGC_MODE_HISTOGRAM_P1_P99; }
const char *agc_mode_name(AGC_MODE mode) { (void)mode; return "Histogram"; }
int agc_mode_set(AGC_MODE mode) { (void)mode; return 0; }
static int apply_histogram(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, unsigned width, unsigned height,
    uint32_t *histogram, AGC_HISTOGRAM_P1_P99_STATE *state, uint16_t *low, uint16_t *high)
{
    static AGC_WEIGHTED_WORKSPACE workspace;
    AGC_HISTOGRAM_P1_P99_PARAMS params;
    agc_histogram_p1_p99_get_params(&params);
    const AGC_FRAME_VIEW frame = {input, input_stride, width, height, AGC_INPUT_U16};
    weighted_histogram(&workspace, &frame);
    memcpy(histogram, workspace.histogram, sizeof(workspace.histogram));
    int status = agc_histogram_p1_p99_build_lut(histogram, histogram,
        (uint64_t)width * height, &params, state, low, high);
    assert(status >= 0);
    for (unsigned i = 0; i < AGC_WEIGHTED_BINS; ++i)
        workspace.lut[i] = status == AGC_HISTOGRAM_P1_P99_STATUS_FLAT_RANGE ? i : histogram[i];
    assert(agc_weighted_apply_lut_u12(input, input_stride, output, output_stride,
        width, height, workspace.lut) == 0);
    return status;
}
static void test_corrected_uint16_domain(void) {
    uint16_t input[2][7]={{0,4000,4095,4096,65535,0x1234,0x5678},
                          {4100,4096,4095,1,2,0x9abc,0xdef0}};
    uint16_t original[2][7], output[2][8], low, high;
    uint32_t histogram[4096];
    AGC_HISTOGRAM_P1_P99_STATE state={0};
    AGC_HISTOGRAM_P1_P99_PARAMS p=AGC_HISTOGRAM_P1_P99_DEFAULT_PARAMS;
    p.temporal_previous_percent=0;
    p.percentile_low=0;
    p.percentile_high=100;
    memcpy(original,input,sizeof(input));
    memset(output,0xa5,sizeof(output));
    assert(agc_histogram_p1_p99_set_params(&p)==0);
    assert(apply_histogram(&input[0][0],sizeof(input[0]),
        &output[0][0],sizeof(output[0]),5,2,histogram,&state,&low,&high)==0);
    assert(low==0 && high==4095);
    for (unsigned y=0; y<2; ++y) {
        for (unsigned x=0; x<5; ++x)
            assert(output[y][x]==(input[y][x]>4095 ? 4095 : input[y][x]));
        for (unsigned x=5; x<8; ++x) assert(output[y][x]==0xa5a5);
    }
    assert(!memcmp(input,original,sizeof(input)));
    /* The fifth of these ten samples is 4095 only after saturation. */
    p.percentile_low=50;
    assert(agc_histogram_p1_p99_set_params(&p)==0);
    assert(apply_histogram(&input[0][0],sizeof(input[0]),
        &output[0][0],sizeof(output[0]),5,2,histogram,&state,&low,&high)==1);
    assert(low==4095 && high==4095);

    /* The same saturation feeds the minimum-span LUT and its brightness statistic. */
    uint16_t narrow[7]={4000,4095,4096,4100,65535,0x1234,0x5678};
    uint16_t narrow_out[8];
    memset(narrow_out,0xa5,sizeof(narrow_out));
    p.percentile_low=0;
    p.minimum_span_dn=200;
    assert(agc_histogram_p1_p99_set_params(&p)==0);
    agc_histogram_p1_p99_state_reset(&state);
    assert(apply_histogram(narrow,sizeof(narrow),narrow_out,
        sizeof(narrow_out),5,1,histogram,&state,&low,&high)==2);
    assert(low==4000 && high==4095);
    /* Independent integer result: mean stretched output=4*4095/5,
       brightness_q8=838656, minimum-span offset=344080. */
    assert(narrow_out[0]==1720);
    for (unsigned x=1; x<5; ++x) assert(narrow_out[x]==3665);
    for (unsigned x=5; x<8; ++x) assert(narrow_out[x]==0xa5a5);

    /* Flat high corrected input saturates even in place; padding is not data. */
    uint16_t flat[7]={4095,4096,4100,65535,4096,0x1234,0x5678};
    agc_histogram_p1_p99_state_reset(&state);
    assert(apply_histogram(flat,sizeof(flat),flat,sizeof(flat),
        5,1,histogram,&state,&low,&high)==1);
    assert(low==4095 && high==4095 && histogram[4095]==5 && histogram[0]==0);
    for (unsigned x=0; x<5; ++x) assert(flat[x]==4095);
    assert(flat[5]==0x1234 && flat[6]==0x5678);

    /* Exhaust all native RAW12 values with different padded input/output strides. */
    uint16_t native[64][67], native_out[64][68];
    memset(native,0xa5,sizeof(native));
    memset(native_out,0x5a,sizeof(native_out));
    for (unsigned y=0; y<64; ++y)
        for (unsigned x=0; x<64; ++x) native[y][x]=(uint16_t)(y*64+x);
    p.minimum_span_dn=0;
    assert(agc_histogram_p1_p99_set_params(&p)==0);
    agc_histogram_p1_p99_state_reset(&state);
    assert(apply_histogram(&native[0][0],sizeof(native[0]),
        &native_out[0][0],sizeof(native_out[0]),64,64,histogram,&state,&low,&high)==0);
    assert(low==0 && high==4095);
    for (unsigned y=0; y<64; ++y) {
        for (unsigned x=0; x<64; ++x) {
            assert(native_out[y][x]==y*64+x && native[y][x]==y*64+x);
        }
        for (unsigned x=64; x<67; ++x) assert(native[y][x]==0xa5a5);
        for (unsigned x=64; x<68; ++x) assert(native_out[y][x]==0x5a5a);
    }
    puts("PASS: corrected UINT16 saturation in histogram/linear/minimum-span/flat paths, all RAW12 values and unequal row strides");
}
static void test_exact_linear_spans(void) {
    uint32_t histogram[4096]={0}, lut[4096];
    AGC_HISTOGRAM_P1_P99_STATE state={0};
    AGC_HISTOGRAM_P1_P99_PARAMS params=AGC_HISTOGRAM_P1_P99_DEFAULT_PARAMS;
    params.temporal_previous_percent=0;
    params.percentile_low=0;
    params.percentile_high=100;
    for (unsigned span=1; span<=4095; ++span) {
        unsigned low=(4095-span)/2, high=low+span;
        histogram[low]=histogram[high]=1;
        assert(agc_histogram_p1_p99_build_lut(histogram,lut,2,&params,&state,NULL,NULL)==0);
        for (unsigned bin=0; bin<=4095; ++bin) {
            unsigned expected=bin<=low ? 0 : bin>=high ? 4095 : (bin-low)*4095/span;
            assert(lut[bin]==expected);
        }
        histogram[low]=histogram[high]=0;
    }
    puts("PASS: all 4095 RAW12 linear spans match direct integer division");
}

int main(void) {
    uint16_t input[20][54], original[20][54], output[20][54], low, high;
    uint32_t histogram[4096];
    AGC_HISTOGRAM_P1_P99_STATE state={0};
    AGC_HISTOGRAM_P1_P99_PARAMS p;
    agc_histogram_p1_p99_get_params(&p);
    assert(p.percentile_low==1 && p.percentile_high==99 && p.minimum_span_dn==0);
    memset(input,0xa5,sizeof(input)); memset(output,0xa5,sizeof(output));
    for (unsigned y=0; y<20; ++y) for (unsigned x=0; x<50; ++x) input[y][x]=1000+y*50+x;
    memcpy(original,input,sizeof(input));
    p.temporal_previous_percent=0;
    for (unsigned lo=0; lo<=20; lo+=5) {
        for (unsigned hi=80; hi<=100; hi+=5) {
            p.percentile_low=lo; p.percentile_high=hi;
            assert(agc_histogram_p1_p99_set_params(&p)==0);
            assert(apply_histogram(&input[0][0],sizeof(input[0]),&output[0][0],sizeof(output[0]),
                50,20,histogram,&state,&low,&high)==0);
            unsigned low_count=1000*lo/100, high_count=1000*(100-hi)/100;
            if (!low_count) low_count=1;
            if (!high_count) high_count=1;
            assert(low==1000+low_count-1 && high==2000-high_count);
            for (unsigned y=0; y<20; ++y) {
                for (unsigned x=0; x<50; ++x) {
                    unsigned v=input[y][x], expected=v<=low ? 0 : v>=high ? 4095 : (v-low)*4095/(high-low);
                    assert(output[y][x]==expected);
                }
                for (unsigned x=50; x<54; ++x) assert(output[y][x]==0xa5a5);
            }
        }
    }
    assert(!memcmp(input,original,sizeof(input)));
    p.percentile_low=0; p.percentile_high=100; p.minimum_span_dn=2000;
    assert(agc_histogram_p1_p99_set_params(&p)==0);
    assert(apply_histogram(&input[0][0],sizeof(input[0]),&output[0][0],sizeof(output[0]),
        50,20,histogram,&state,&low,&high)==2);
    unsigned span=output[19][49]-output[0][0];
    assert(span>=2045 && span<=2048 && output[0][0]>1000 && output[19][49]<3100);
    for (unsigned i=1; i<1000; ++i) assert(output[i/50][i%50]>=output[(i-1)/50][(i-1)%50]);
    p.minimum_span_dn=100;
    assert(agc_histogram_p1_p99_set_params(&p)==0);
    assert(apply_histogram(&input[0][0],sizeof(input[0]),&output[0][0],sizeof(output[0]),
        50,20,histogram,&state,&low,&high)==0);
    p.percentile_low=100; assert(agc_histogram_p1_p99_set_params(&p)<0);
    p.percentile_low=0; p.minimum_span_dn=4096; assert(agc_histogram_p1_p99_set_params(&p)<0);
    p.minimum_span_dn=0; assert(agc_histogram_p1_p99_set_params(&p)==0);
    for (unsigned y=0; y<20; ++y) for (unsigned x=0; x<50; ++x) input[y][x]=1234;
    assert(apply_histogram(&input[0][0],sizeof(input[0]),&input[0][0],sizeof(input[0]),
        50,20,histogram,&state,&low,&high)==1);
    assert(input[0][0]==1234 && input[19][49]==1234 && input[19][53]==0xa5a5);
    test_corrected_uint16_domain();
    test_exact_linear_spans();
    puts("PASS: independent RAW12 percentile ranks/linear mapping, minimum-span contrast cap, flat input, padding and validation");
}
'''


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="hist_controls_") as name:
        tmp = Path(name)
        unit = tmp / "hist.c"
        unit.write_text(HARNESS, encoding="utf-8")
        exe = tmp / "hist.exe"
        subprocess.run([cc, "-std=c11", "-D__LINUX", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT), str(unit),
                        str(ROOT / "Control/Menu/menu_input.c"),
                        str(ROOT / "Enhancement/Noise/nr_worker.c"),
                        str(ROOT / "Enhancement/Noise/Temporal_NR/temporal_nr.c"),
                        str(ROOT / "Enhancement/AGC/agc_histogram_p1_p99.c"),
                        "-pthread", "-lm", "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True)


if __name__ == "__main__":
    main()
