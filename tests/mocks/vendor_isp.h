#ifndef TEST_VENDOR_ISP_H
#define TEST_VENDOR_ISP_H
#include "hdal.h"

#define HD_ERR_NG (-1)
#define IQ_GAMMA_LEN 129
enum { IQT_ITEM_GAMMA_PARAM = 35, IQ_OP_TYPE_MANUAL = 1 };
typedef struct {
    int enable, mode, auto_sel, manual_separate_enable;
    UINT32 manual_lut[IQ_GAMMA_LEN], manual_lut_r[IQ_GAMMA_LEN], manual_lut_b[IQ_GAMMA_LEN];
} IQ_GAMMA_PARAM;
typedef struct {
    unsigned id;
    IQ_GAMMA_PARAM gamma;
} IQT_GAMMA_PARAM;
extern IQT_GAMMA_PARAM mock_isp;
extern int mock_isp_sets, mock_fail_set;
HD_RESULT vendor_isp_get_iq(int item, IQT_GAMMA_PARAM *data);
HD_RESULT vendor_isp_set_iq(int item, IQT_GAMMA_PARAM *data);
#endif
