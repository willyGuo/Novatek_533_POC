#include "dsi_frame.h"

HD_RESULT dsi_frame_release(DSI_FRAME *out)
{
    /* Preserve failed releases for retry on the next acquisition or Stop. */
    if (out->pixels) {
        HD_RESULT ret = hd_common_mem_munmap(out->pixels, MIPI_NV12_BYTES);
        if (ret != HD_OK) return ret;
        out->pixels = NULL;
    }
    if (out->frame.blk) {
        HD_RESULT ret = hd_common_mem_release_block(out->frame.blk);
        if (ret != HD_OK) return ret;
        out->frame.blk = 0;
    }
    return HD_OK;
}

HD_RESULT dsi_frame_acquire(DSI_FRAME *out)
{
    /* Never overwrite pixels that LCD0 could still be scanning out. */
    HD_RESULT ret = dsi_frame_release(out);
    if (ret != HD_OK) return ret;
    HD_COMMON_MEM_VB_BLK block = hd_common_mem_get_block(
        HD_COMMON_MEM_COMMON_POOL, MIPI_NV12_BYTES, DDR_ID0);
    if (!block || block == HD_COMMON_MEM_VB_INVALID_BLK) return HD_ERR_NG;
    out->frame.blk = block;
    UINTPTR pa = hd_common_mem_blk2pa(block);
    if (!pa) goto fail;
    void *pixels = hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, pa, MIPI_NV12_BYTES);
    if (!pixels || (UINTPTR)pixels == (UINTPTR)-1) goto fail;

    out->pixels = pixels;
    out->frame = (HD_VIDEO_FRAME){
        .sign = MAKEFOURCC('V','F','R','M'), .ddr_id = DDR_ID0,
        .pxlfmt = HD_VIDEO_PXLFMT_YUV420, .dim = {MIPI_WIDTH, MIPI_HEIGHT},
        .pw = {MIPI_WIDTH, MIPI_WIDTH}, .ph = {MIPI_HEIGHT, MIPI_HEIGHT / 2},
        .loff = {MIPI_WIDTH, MIPI_WIDTH}, .blk = block,
        .phy_addr = {pa, pa + MIPI_Y_BYTES}
    };
    return HD_OK;

fail:
    (void)dsi_frame_release(out);
    return HD_ERR_NG;
}
