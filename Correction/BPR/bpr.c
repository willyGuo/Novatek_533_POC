#include "bpr.h"
#include "../../Config/hardware_config.h"
#include "vendor_isp.h"

_Static_assert(sizeof(((IQT_DPC_PARAM *)0)->dpc.table) == BPR_DPC_TABLE_BYTES,
    "DPC file size must match the ISP SDK");

/* The ISP CFG may request hardware correction. Keep raw capture unpatched
 * even when the CPU switch is off or calibration needs original samples. */
int bpr_disable_isp(void)
{
    IQT_DPC_PARAM param = {0};
    param.id = g_thermal_pipeline_id;
    if (vendor_isp_get_iq(IQT_ITEM_DPC_PARAM, &param) < 0)
        return -1;
    if (!param.dpc.enable)
        return 0;
    param.dpc.enable = 0;
    if (vendor_isp_set_iq(IQT_ITEM_DPC_PARAM, &param) < 0)
        return -1;
    param.dpc.enable = 1;
    if (vendor_isp_get_iq(IQT_ITEM_DPC_PARAM, &param) < 0 || param.dpc.enable)
        return -1;
    return 0;
}
