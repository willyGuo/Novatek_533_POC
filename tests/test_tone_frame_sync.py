"""Exercise the matching SDK's actual immediate/queued IQ dispatch on host.

This validates source ordering, not hardware register timing or board FPS.
"""
import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile


def function(source, signature):
    start = source.index(signature)
    brace = source.index("{", start)
    depth = 1
    end = brace + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


PREFIX = r'''
#include <assert.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
typedef unsigned UINT32;
typedef struct { int marker; } ISP_IQ_SIE_TRIG_OBJ;
typedef struct { int marker; } ISP_IQ_IPP_TRIG_OBJ;
typedef struct { int marker; } ISP_IQ_ENC_TRIG_OBJ;
enum { ISP_TRIG_IQ_SIE, ISP_TRIG_IQ_SIE_IMM, ISP_TRIG_IQ_IPP,
       ISP_TRIG_IQ_IPP_IMM, ISP_TRIG_IQ_ENC, ISP_TRIG_IQ_ENC_IMM };
enum { IQ_TASK_STATUS_START, IQ_TASK_STATUS_PAUSE, IQ_STATUS_TASK_FAIL,
       FLGPTN_IDLE, FLGPTN_PROC_SIE, FLGPTN_PROC_IPP, FLGPTN_PROC_ENC };
typedef struct {
    int msg;
    ISP_IQ_SIE_TRIG_OBJ sie;
    ISP_IQ_IPP_TRIG_OBJ ipp;
    ISP_IQ_ENC_TRIG_OBJ enc;
} ISP_IQ_TRIG_OBJ;
typedef struct { unsigned flag_id; } TASK_OBJ;
typedef struct {
    unsigned id;
    TASK_OBJ *task_obj;
    int task_status;
    ISP_IQ_TRIG_OBJ trig_obj;
} IQ_TASK_CTRL_OBJ;
static TASK_OBJ task;
static IQ_TASK_CTRL_OBJ ctrl = {.task_obj=&task, .task_status=IQ_TASK_STATUS_START};
static int active_curve, queued, errors, immediate_calls;
static int iq_check_id_max(unsigned id) { return id == 0; }
static IQ_TASK_CTRL_OBJ *iq_task_get_ctrl_obj(unsigned id) { (void)id; return &ctrl; }
static void iq_set_status(int status) { (void)status; ++errors; }
#define PRINT_IQ_WRN(...) ((void)0)
static void clr_flg(unsigned id, unsigned flag) { (void)id; (void)flag; }
static void set_flg(unsigned id, unsigned flag) {
    (void)id;
    if (flag == FLGPTN_PROC_IPP) queued = 1;
}
static void iq_task_proc_event_with_msg(int msg, IQ_TASK_CTRL_OBJ *state) {
    assert(msg == ISP_TRIG_IQ_IPP);
    active_curve = state->trig_obj.ipp.marker;
    ++immediate_calls;
}
'''

MAIN = r'''
static void next_preview_iq(void) {
    assert(queued);
    active_curve = ctrl.trig_obj.ipp.marker;
    queued = 0;
}
int main(void) {
    ISP_IQ_TRIG_OBJ event={.msg=ISP_TRIG_IQ_IPP};
    /* RAWALL CFGEND queues a task. Its return is not an IQ-apply fence. */
    event.ipp.marker=1;
    iq_task_trig(0, &event);
    assert(active_curve == 0 && queued && immediate_calls == 0);
    next_preview_iq();
    assert(active_curve == 1);
    /* RAWCAP CFGSTART_IMM runs the same IQ process inline. Changes to the
       coordinate/curve pair are visible before the callback returns. */
    event.msg=ISP_TRIG_IQ_IPP_IMM;
    for (int revision=2; revision<=100; ++revision) {
        event.ipp.marker=revision;
        iq_task_trig(0, &event);
        assert(active_curve == revision && !queued);
    }
    assert(immediate_calls == 99 && !errors);
    puts("PASS: SDK RAWALL IQ dispatch is queued; RAWCAP immediate dispatch applies each curve inline");
    return 0;
}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sdk", type=Path, required=True, help="matching SDK root")
    args = parser.parse_args()
    base = args.sdk / "code/hdal/vendor/isp/drivers/source"
    task_source = (base / "iq/iq_task/iq_task.c").read_text(encoding="utf-8")
    api_source = (base / "isp/isp_api.c").read_text(encoding="utf-8")
    flow_source = (base / "iq/iq_flow/iq_flow.c").read_text(encoding="utf-8")
    # Confirm that capture selects the exact dispatch exercised below, and
    # that SDK initialization does not skip alternate IPP IQ updates.
    for event, message in (("ISP_EVENT_IPP_CFGEND", "ISP_TRIG_IQ_IPP"),
                           ("ISP_EVENT_IPP_CFGSTART_IMM", "ISP_TRIG_IQ_IPP_IMM")):
        branch = function(api_source, f"else if (evt & {event})")
        assert f"iq_trig_obj.msg = {message};" in branch, (event, message)
    assert "iq_info->ipp_skip_frame = 1;" in flow_source
    pipe_source = (args.sdk / "code/hdal/drivers/k_flow/include/kflow_videoprocess/isf_vdoprc.h").read_text(encoding="utf-8")
    assert re.search(r"#define\s+VDOPRC_PIPE_RAWCAP\s+\(VDOPRC_PIPE_RAWALL\|VDOPRC_PIPE_CAPTURE\)", pipe_source)
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc, "gcc is required"
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="tone_frame_sync_") as directory:
        tmp = Path(directory)
        unit = tmp / "dispatch.c"
        unit.write_text(PREFIX + function(task_source, "void iq_task_trig(UINT32 id, void *arg)") + MAIN,
                        encoding="utf-8")
        exe = tmp / ("dispatch.exe" if os.name == "nt" else "dispatch")
        subprocess.run([cc, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
                        str(unit), "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True)
    print("PASS: matching SDK capture callback selection, capture pipe flag and default per-frame IQ processing")


if __name__ == "__main__":
    main()
