#include "vendor_isp.h"
#include <assert.h>

const unsigned int g_thermal_pipeline_id = 2;
IQT_GAMMA_PARAM mock_isp;
int mock_isp_sets, mock_fail_set;

HD_RESULT vendor_isp_get_iq(int item, IQT_GAMMA_PARAM *data)
{
    assert(item == IQT_ITEM_GAMMA_PARAM && data->id == g_thermal_pipeline_id);
    data->gamma = mock_isp.gamma;
    return HD_OK;
}

HD_RESULT vendor_isp_set_iq(int item, IQT_GAMMA_PARAM *data)
{
    assert(item == IQT_ITEM_GAMMA_PARAM && data->id == g_thermal_pipeline_id);
    if (++mock_isp_sets == mock_fail_set) return HD_ERR_NG;
    mock_isp = *data;
    return HD_OK;
}

int menu_read_option(void) { return -1; }
