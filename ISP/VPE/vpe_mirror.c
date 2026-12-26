#include "vpe_mirror.h"
#include "vendor_vpe.h"
#include "../../Pipeline/Buffer/frame_lease.h"
#include <stdio.h>

/* Device 0 remains RAWALL. Vendor VPE channel 0 is independent of RAW ISP id. */
#define MIRROR_VPE_ID 0

typedef struct {
 HD_COMMON_MEM_VB_BLK block;
 FRAME_LEASE output;
 int reserved, displayed;
} VPE_MIRROR_SLOT;

static HD_PATH_ID control, path;
static VPE_MIRROR_SLOT output_slots[VPE_MIRROR_BUFFER_COUNT];
static UINT32 output_size;
static int vendor_ready, started, output_failed;

HD_RESULT vpe_mirror_stop(void)
{
 HD_RESULT ret;
 if (started) {
  /* Liveview has already stopped JPEG. Retry any VPE descriptors still held. */
  for (unsigned int i = 0; i < VPE_MIRROR_BUFFER_COUNT; ++i) {
   ret = frame_lease_release(&output_slots[i].output, hd_videoproc_release_out_buf, path);
   if (ret != HD_OK)
    printf("VPE release during Stop failed=%d; closing path\n", ret);
  }
  ret = hd_videoproc_stop(path);
  if (ret != HD_OK) return ret;
  started = 0;
 }
 if (path) {
  ret = hd_videoproc_close(path);
  if (ret != HD_OK) return ret;
  path = 0;
 }
 if (control) {
  ret = hd_videoproc_close(control);
  if (ret != HD_OK) return ret;
  control = 0;
 }
 if (vendor_ready) {
  ret = vendor_vpe_uninit();
  if (ret != HD_OK) return ret;
  vendor_ready = 0;
 }
 for (unsigned int i = 0; i < VPE_MIRROR_BUFFER_COUNT; ++i) {
  VPE_MIRROR_SLOT *slot = &output_slots[i];
  if (slot->block) {
   ret = hd_common_mem_release_block(slot->block);
   if (ret != HD_OK) return ret;
  }
  *slot = (VPE_MIRROR_SLOT){0};
 }
 output_failed = 0;
 return HD_OK;
}

HD_RESULT vpe_mirror_start(UINT32 width, UINT32 height, UINT32 buffer_size)
{
 HD_VIDEOPROC_DEV_CONFIG cfg = {0};
 HD_VIDEOPROC_CTRL ctrl = {0};
 HD_VIDEOPROC_OUT out = {0};
 VPET_DCE_CTL_PARAM dce = {0};
 VPET_FLIP_ROT_PARAM flip = {0};
 HD_RESULT ret;
 const char *step = "vendor init";
 if (path || control || vendor_ready) return HD_ERR_NG;
 for (unsigned int i = 0; i < VPE_MIRROR_BUFFER_COUNT; ++i)
  if (output_slots[i].block) return HD_ERR_NG;
 ret = vendor_vpe_init();
 if (ret != HD_OK) goto fail;
 vendor_ready = 1;
 step = "open device 1 control";
 ret = hd_videoproc_open(0, (HD_OUT_ID)HD_VIDEOPROC_1_CTRL, &control);
 if (ret != HD_OK) goto fail;
 cfg.pipe = HD_VIDEOPROC_PIPE_VPE;
 cfg.isp_id = MIRROR_VPE_ID;
 cfg.in_max.dim.w = width;
 cfg.in_max.dim.h = height;
 cfg.in_max.pxlfmt = HD_VIDEO_PXLFMT_YUV420;
 cfg.in_max.frc = HD_VIDEO_FRC_RATIO(1,1);
 step = "configure VPE pipe";
 ret = hd_videoproc_set(control, HD_VIDEOPROC_PARAM_DEV_CONFIG, &cfg);
 if (ret != HD_OK) goto fail;
 ret = hd_videoproc_set(control, HD_VIDEOPROC_PARAM_CTRL, &ctrl);
 if (ret != HD_OK) goto fail;
 step = "open VPE output";
 ret = hd_videoproc_open(HD_VIDEOPROC_1_IN_0, HD_VIDEOPROC_1_OUT_0, &path);
 if (ret != HD_OK) goto fail;
 out.dim.w = width;
 out.dim.h = height;
 out.pxlfmt = HD_VIDEO_PXLFMT_YUV420;
 out.dir = HD_VIDEO_DIR_NONE;
 out.frc = HD_VIDEO_FRC_RATIO(1,1);
 out.depth = 1;
 ret = hd_videoproc_set(path, HD_VIDEOPROC_PARAM_OUT, &out);
 if (ret != HD_OK) goto fail;
 step = "disable VPE DCE";
 dce.id = MIRROR_VPE_ID;
 ret = vendor_vpe_get_cmd(VPET_ITEM_DCE_CTL_PARAM, &dce);
 if (ret != HD_OK) goto fail;
 dce.dce_ctl.enable = 0;
 ret = vendor_vpe_set_cmd(VPET_ITEM_DCE_CTL_PARAM, &dce);
 if (ret != HD_OK) goto fail;
 step = "set horizontal flip";
 flip.id = MIRROR_VPE_ID;
 ret = vendor_vpe_get_cmd(VPET_ITEM_FLIP_ROT_PARAM, &flip);
 if (ret != HD_OK) goto fail;
 flip.flip_rot.flip_rot_mode = VPE_ISP_H_FLIP_ROTATE_0;
 ret = vendor_vpe_set_cmd(VPET_ITEM_FLIP_ROT_PARAM, &flip);
 if (ret != HD_OK) goto fail;
 output_size = buffer_size;
 step = "start";
 ret = hd_videoproc_start(path);
 if (ret != HD_OK) goto fail;
 started = 1;
 printf("VPE mirror started: device=1, isp_id=%u, %ux%u, horizontal flip\n",
  MIRROR_VPE_ID, width, height);
 return HD_OK;
fail:
 printf("VPE mirror %s failed=%d\n", step, ret);
 /* Caller also runs stop during failed-start cleanup. */
 return ret;
}

HD_RESULT vpe_mirror_process(HD_VIDEO_FRAME *input, HD_VIDEO_FRAME **output,
 int *separate_output)
{
 HD_VIDEO_FRAME requested = {0}, completed = {0};
 VPE_MIRROR_SLOT *slot = NULL;
 HD_RESULT ret;

 if (!started || output_failed) return HD_ERR_NG;
 for (unsigned int i = 0; i < VPE_MIRROR_BUFFER_COUNT; ++i) {
  if (output_slots[i].output.held) return HD_ERR_NG;
  if (!slot && !output_slots[i].reserved) slot = &output_slots[i];
 }
 if (!slot) return HD_ERR_NG;

 /* UVC-only reuses the two blocks. A block handed to VideoOut must be
  * obtained from the pool again after all consumers have released it. */
 if (!slot->block) {
  HD_COMMON_MEM_VB_BLK block =
   hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, output_size, DDR_ID0);
  if (block == 0 || block == HD_COMMON_MEM_VB_INVALID_BLK) return HD_ERR_NG;
  slot->block = block;
 }
 requested.sign = MAKEFOURCC('V','F','R','M');
 requested.blk = slot->block;
 requested.reserved[0] = output_size;
 slot->reserved = 1;
 ret = hd_videoproc_push_in_buf(path, input, &requested, 0);
 if (ret != HD_OK) goto fail;

 ret = frame_lease_pull(&slot->output, hd_videoproc_pull_out_buf, path, &completed, 1000);
 if (ret != HD_OK) goto fail;

 /* An outstanding JPEG must own a different block and planes. */
 for (unsigned int i = 0; i < VPE_MIRROR_BUFFER_COUNT; ++i) {
  const VPE_MIRROR_SLOT *other = &output_slots[i];
  if (other == slot || !other->reserved) continue;
  if (completed.blk == other->output.frame.blk ||
      completed.phy_addr[0] == other->output.frame.phy_addr[0] ||
      completed.phy_addr[1] == other->output.frame.phy_addr[1]) {
   ret = HD_ERR_NG;
   goto fail;
  }
 }

 *separate_output = completed.blk == slot->block && completed.blk != input->blk &&
  completed.phy_addr[0] && completed.phy_addr[0] != input->phy_addr[0] &&
  completed.phy_addr[1] && completed.phy_addr[1] != input->phy_addr[1];
 if (*separate_output) {
  /* The application reference pins the pixels for JPEG. Return the VPE
   * descriptor now so the next mirror can use the same pull queue. */
  ret = frame_lease_release(&slot->output, hd_videoproc_release_out_buf, path);
  if (ret != HD_OK) goto fail;
 }
 *output = &slot->output.frame;
 return HD_OK;
fail:
 /* Stop keeps all reserved blocks, even if an error arrived after push. */
 output_failed = 1;
 return ret;
}

void vpe_mirror_mark_displayed(const HD_VIDEO_FRAME *output)
{
 for (unsigned int i = 0; i < VPE_MIRROR_BUFFER_COUNT; ++i) {
  VPE_MIRROR_SLOT *slot = &output_slots[i];
  if (output == &slot->output.frame && slot->reserved && output->blk == slot->block)
   slot->displayed = 1;
 }
}

HD_RESULT vpe_mirror_release(HD_VIDEO_FRAME *output)
{
 for (unsigned int i = 0; i < VPE_MIRROR_BUFFER_COUNT; ++i) {
  VPE_MIRROR_SLOT *slot = &output_slots[i];
  if (output != &slot->output.frame || !slot->reserved) continue;
  HD_RESULT ret = frame_lease_release(&slot->output, hd_videoproc_release_out_buf, path);
  if (ret == HD_OK && slot->displayed) {
   ret = hd_common_mem_release_block(slot->block);
   if (ret == HD_OK) {
    slot->block = 0;
    slot->displayed = 0;
   }
  }
  if (ret == HD_OK)
   slot->reserved = 0;
  else
   output_failed = 1;
  return ret;
 }
 return HD_ERR_NG;
}
