#if defined(__KERNEL__)
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/slab.h>
#else
#include "plat/gpio.h"
#endif
#include "kwrap/error_no.h"
#include "kwrap/type.h"
#include "kwrap/util.h"
#include <kwrap/verinfo.h>
#include "kflow_videocapture/ctl_sen.h"
#include "isp_api.h"

#include "sen_cfg.h"
#include "sen_common.h"
#include "sen_inc.h"

//=============================================================================
//Module parameter : Set module parameters when insert the module
//=============================================================================
#if defined(__KERNEL__)
char *sen_cfg_path = "null";
module_param_named(sen_cfg_path, sen_cfg_path, charp, S_IRUGO | S_IWUSR);
MODULE_PARM_DESC(sen_cfg_path, "Path of cfg file");

#ifdef DEBUG
unsigned int sen_debug_level = THIS_DBGLVL;
module_param_named(sen_debug_level, sen_debug_level, int, S_IRUGO | S_IWUSR);
MODULE_PARM_DESC(sen_debug_level, "Debug message level");
#endif
#endif

//=============================================================================
// version
//=============================================================================
VOS_MODULE_VERSION(nvt_sen_atto640, 1, 02, 000, 00);

//=============================================================================
// information
//=============================================================================
#define SEN_ATTO640_MODULE_NAME     "sen_atto640"
#define SEN_MAX_MODE               2

#define SEN_I2C_ADDR 0x26>>1 //I2CAD pull high
// #define SEN_I2C_ADDR 0x24>>1 //I2CAD pull low

#define SEN_I2C_COMPATIBLE "nvt,sen_atto640"

#include "sen_i2c.c"

//=============================================================================
// function declaration
//=============================================================================
static CTL_SEN_DRV_TAB *sen_get_drv_tab_atto640(void);
static void sen_pwr_ctrl_atto640(CTL_SEN_ID id, CTL_SEN_PWR_CTRL_FLAG flag, CTL_SEN_CLK_CB clk_cb);
static ER sen_open_atto640(CTL_SEN_ID id);
static ER sen_close_atto640(CTL_SEN_ID id);
static ER sen_sleep_atto640(CTL_SEN_ID id);
static ER sen_wakeup_atto640(CTL_SEN_ID id);
static ER sen_write_reg_atto640(CTL_SEN_ID id, CTL_SEN_CMD *cmd);
static ER sen_read_reg_atto640(CTL_SEN_ID id, CTL_SEN_CMD *cmd);
static ER sen_chg_mode_atto640(CTL_SEN_ID id, CTL_SENDRV_CHGMODE_OBJ chgmode_obj);
static ER sen_chg_fps_atto640(CTL_SEN_ID id, UINT32 fps);
static ER sen_set_info_atto640(CTL_SEN_ID id, CTL_SENDRV_CFGID drv_cfg_id, void *data);
static ER sen_get_info_atto640(CTL_SEN_ID id, CTL_SENDRV_CFGID drv_cfg_id, void *data);
static void sen_get_mode_basic_atto640(CTL_SENDRV_GET_MODE_BASIC_PARAM *mode_basic);
static void sen_get_attr_basic_atto640(CTL_SENDRV_GET_ATTR_BASIC_PARAM *data);
static void sen_get_attr_signal_atto640(CTL_SENDRV_GET_ATTR_SIGNAL_PARAM *data);
static ER sen_get_attr_cmdif_atto640(CTL_SEN_ID id, CTL_SENDRV_GET_ATTR_CMDIF_PARAM *data);
static ER sen_get_attr_if_atto640(CTL_SENDRV_GET_ATTR_IF_PARAM *data);
static void sen_get_fps_atto640(CTL_SEN_ID id, CTL_SENDRV_GET_FPS_PARAM *data);
static void sen_get_speed_atto640(CTL_SEN_ID id, CTL_SENDRV_GET_SPEED_PARAM *data);
static ER sen_get_modesel_atto640(CTL_SENDRV_GET_MODESEL_PARAM *data);
static void sen_get_mode_para_atto640(CTL_SENDRV_GET_MODE_PARA_PARAM *data);
static void sen_get_rowtime_atto640(CTL_SEN_ID id, CTL_SENDRV_GET_MODE_ROWTIME_PARAM *data);
static void sen_get_thermal_para_atto640(CTL_SENDRV_GET_THERMAL_PARAM *data);

//=============================================================================
// global variable
//=============================================================================
static UINT32 sen_map = SEN_PATH_1;

static SEN_PRESET sen_preset[CTL_SEN_ID_MAX] = {
	{10000, 1000},
	{10000, 1000},
	{10000, 1000},
	{10000, 1000},
	{10000, 1000},
	{10000, 1000},
	{10000, 1000},
	{10000, 1000}
};

static SEN_DIRECTION sen_direction[CTL_SEN_ID_MAX] = {
	{FALSE, FALSE},
	{FALSE, FALSE},
	{FALSE, FALSE},
	{FALSE, FALSE},
	{FALSE, FALSE},
	{FALSE, FALSE},
	{FALSE, FALSE},
	{FALSE, FALSE}
};

static SEN_POWER sen_power[CTL_SEN_ID_MAX] = {
	//C_GPIO:+0x0; P_GPIO:+0x20; S_GPIO:+0x40; L_GPIO:+0x60; D_GPIO:0x80; H_GPIO:+0xA0; A_GPIO:0xC0; D_GPIO:0xE0
	{CTL_SEN_CLK_SEL_SIEMCLK, CTL_SEN_IGNORE, 0x66, 100, 100},
	{CTL_SEN_CLK_SEL_SIEMCLK2, CTL_SEN_IGNORE, 0x45, 1, 1},
	{CTL_SEN_CLK_SEL_SIEMCLK2, CTL_SEN_IGNORE, 0x45, 1, 1},
	{CTL_SEN_CLK_SEL_SIEMCLK2, CTL_SEN_IGNORE, 0x45, 1, 1},
	{CTL_SEN_CLK_SEL_SIEMCLK2, CTL_SEN_IGNORE, 0x45, 1, 1},
	{CTL_SEN_CLK_SEL_SIEMCLK2, CTL_SEN_IGNORE, 0x45, 1, 1},
	{CTL_SEN_CLK_SEL_SIEMCLK2, CTL_SEN_IGNORE, 0x45, 1, 1},
	{CTL_SEN_CLK_SEL_SIEMCLK2, CTL_SEN_IGNORE, 0x45, 1, 1}
};

static SEN_I2C sen_i2c[CTL_SEN_ID_MAX] = {
	{SEN_I2C_ID_1, SEN_I2C_ADDR},
	{SEN_I2C_ID_2, SEN_I2C_ADDR},
	{SEN_I2C_ID_2, SEN_I2C_ADDR},
	{SEN_I2C_ID_2, SEN_I2C_ADDR},
	{SEN_I2C_ID_2, SEN_I2C_ADDR},
	{SEN_I2C_ID_2, SEN_I2C_ADDR},
	{SEN_I2C_ID_2, SEN_I2C_ADDR},
	{SEN_I2C_ID_2, SEN_I2C_ADDR}
};

static CTL_SENDRV_GET_ATTR_BASIC_PARAM basic_param = {
	SEN_ATTO640_MODULE_NAME,
	CTL_SEN_VENDOR_OTHERS,
	SEN_MAX_MODE,
	CTL_SEN_SUPPORT_PROPERTY_NONE,
	0
};

static CTL_SENDRV_GET_ATTR_SIGNAL_PARAM signal_param = {
	CTL_SEN_SIGNAL_MASTER,
	{CTL_SEN_ACTIVE_HIGH, CTL_SEN_ACTIVE_LOW, CTL_SEN_PHASE_RISING, CTL_SEN_PHASE_RISING, CTL_SEN_PHASE_RISING}
};

static CTL_SENDRV_I2C i2c = {
	{
		{CTL_SEN_I2C_W_ADDR_DFT,     0x26},
		{CTL_SEN_I2C_W_ADDR_OPTION1, 0xFF},
		{CTL_SEN_I2C_W_ADDR_OPTION2, 0xFF},
		{CTL_SEN_I2C_W_ADDR_OPTION3, 0xFF},
		{CTL_SEN_I2C_W_ADDR_OPTION4, 0xFF},
		{CTL_SEN_I2C_W_ADDR_OPTION5, 0xFF}
	}
};

/* Both rates receive 640 image pixels and eight VTEMP_D interline clocks per row. */
#define ATTO640_RX_WIDTH 648U

static const struct {
	UINT32 fps_x100;
	CTL_SENDRV_GET_SPEED_PARAM speed;
} atto640_modes[SEN_MAX_MODE] = {
	[CTL_SEN_MODE_1] = {3000, {CTL_SEN_MODE_1, CTL_SEN_SIEMCLK_SRC_DFT, 38383838, 9595960, 9595960}},
	[CTL_SEN_MODE_2] = {6000, {CTL_SEN_MODE_2, CTL_SEN_SIEMCLK_SRC_DFT, 76767676, 19191919, 9595960}},
};

static const CTL_SENDRV_GET_MODE_BASIC_PARAM atto640_format = {
	.if_type = CTL_SEN_IF_TYPE_PARALLEL,
	.data_fmt = CTL_SEN_DATA_FMT_Y_ONLY,
	.mode_type = CTL_SEN_MODE_THERMAL,
	.frame_num = 1,
	.stpix = CTL_SEN_STPIX_Y_ONLY,
	.pixel_depth = CTL_SEN_PIXDEPTH_12BIT,
	.fmt = CTL_SEN_FMT_POGRESSIVE,
	.valid_size = {ATTO640_RX_WIDTH, 480},
	.act_size = {{0, 0, ATTO640_RX_WIDTH, 480}},
	.crp_size = {ATTO640_RX_WIDTH, 480},
	.signal_info = {0, 100, 0, 100},
	.ratio_h_v = CTL_SEN_RATIO(5,4),
	.gain = {1000, 1000},
	.bining_ratio = 100,
};

/* Queries during power-on use the default clock before a mode is selected. */
static UINT32 atto640_query_mode(UINT32 mode)
{
	return mode < SEN_MAX_MODE ? mode : CTL_SEN_MODE_1;
}

static const CTL_SENDRV_GET_MODE_PARA_PARAM mode_param[SEN_MAX_MODE] = {
	{CTL_SEN_MODE_1, {1}},
	{CTL_SEN_MODE_2, {1}},
};

static const CTL_SEN_CMD atto640_mode_init[] = {
   {SEN_CMD_DELAY, 1, {10, 0}},  // UG038 Table 32: at least 1.6 ms after NRST
   {0x005C, 1, {0x01, 0x0}},//Enable I2C Diffusion, CONFIG_B
   {0x005E, 1, {0x02, 0x0}},//Initialize Registers, CONFIG_E
   {0x005A, 1, {0x03, 0x0}},//Configure ADC, ADC_CONFIG_A
   {0x00C8, 1, {0x0A, 0x0}},//Configure ADC, ADC_CONFIG_E
   {0x009F, 1, {0x0E, 0x0}},//Configure ADC, ADC_CONFIG_B
   {0x00A1, 1, {0xFC, 0x0}},//Configure ADC, ADC_CONFIG_C
   {SEN_CMD_DELAY, 1, {110, 0}}, // 1.6 ms without I2C, then at least 99 ms
   {0x0041, 1, {0xE0, 0x0}},//Start the 1st ADC calibration process, DIGITAL OUTPUT
   {SEN_CMD_DELAY, 1, {20, 0}},  // 200,000 MCLK cycles take <= 5.22 ms at 30/60 fps
   {0x0041, 1, {0x60, 0x0}},//Stop the ADC Calibration process, DIGITAL OUTPUT
   {0x0041, 1, {0xE0, 0x0}},//Start the 2nd ADC calibration process, DIGITAL OUTPUT
   {SEN_CMD_DELAY, 1, {20, 0}},  // Same interval for the second ADC calibration
   {0x0041, 1, {0x60, 0x0}},//Stop the ADC calibration process, DITIAL OUTPUT
   {0x00C8, 1, {0x20, 0x0}},//Configure ADC, ADC_CONFIG_E    
   {SEN_CMD_DELAY, 1, {190, 0}}, // At least 170 ms after ADC_CONFIG_E
   {0x0040, 1, {0x57, 0x0}},//Default = 0xD3, bit7 : TRIGGER_1, (bit6~bit4) : GAIN[3:1], bit2 : VTEMP_D_CORR_EN
   {0x0045, 1, {0x01, 0x0}},//Set Y MAX [8]
   {0x0046, 1, {0xDF, 0x0}},//Set Y MAX[7:0]
   {0x0049, 1, {0x02, 0x0}},//Set X MAX[9:8]
   {0x004A, 1, {0x7F, 0x0}},//Set X MAX[7:0]
   {0x0056, 1, {0x00, 0x0}},//Set User Interframe
   // {0x0062, 1, {0x1C, 0x0}},//Set User Interline
   {0x0062, 1, {0x00, 0x0}},//Set User Interline
   // {0x004B, 1, {0xAE, 0x0}},//Set DAC_GFID[7:0]
   {0x004C, 1, {0x01, 0x0}},//Set DAC_GSK[9:8]
   {0x004D, 1, {0x67, 0x0}},//Set DAC_GSK[7:0]
   {0x005C, 1, {0x05, 0x0}},//Set START_SEQ to 1(bit2), WINDOW(bit1) = 0, and Disable I2C Diffusion(bit0)
   {SEN_CMD_DELAY, 1, {10, 0}},  // Settle after START_SEQ before the status read
};

static UINT32 cur_sen_mode[CTL_SEN_ID_MAX]; /* CTL_SEN_MODE_1 is zero. */
static UINT32 cur_fps[CTL_SEN_ID_MAX] = {0};
static UINT32 power_ctrl_mclk[CTL_SEN_CLK_SEL_MAX] = {0};
static UINT32 reset_ctrl_count[CTL_SEN_ID_MAX] = {0};
static UINT32 pwdn_ctrl_count[CTL_SEN_ID_MAX] = {0};
// static ISP_SENSOR_PRESET_CTRL preset_ctrl[CTL_SEN_ID_MAX] = {0};
static BOOL i2c_valid[CTL_SEN_ID_MAX];

static CTL_SEN_DRV_TAB atto640_sen_drv_tab = {
	sen_open_atto640,
	sen_close_atto640,
	sen_sleep_atto640,
	sen_wakeup_atto640,
	sen_write_reg_atto640,
	sen_read_reg_atto640,
	sen_chg_mode_atto640,
	sen_chg_fps_atto640,
	sen_set_info_atto640,
	sen_get_info_atto640,
};

static CTL_SEN_DRV_TAB *sen_get_drv_tab_atto640(void)
{
	return &atto640_sen_drv_tab;
}

static void sen_pwr_ctrl_atto640(CTL_SEN_ID id, CTL_SEN_PWR_CTRL_FLAG flag, CTL_SEN_CLK_CB clk_cb)
{
	UINT32 i = 0;
	UINT32 reset_count = 0, pwdn_count = 0;	
	DBG_IND("enter flag %d \r\n", flag);

	if (flag == CTL_SEN_PWR_CTRL_TURN_ON) {

		if (sen_power[id].pwdn_pin != CTL_SEN_IGNORE) {
			for ( i = 0; i < CTL_SEN_ID_MAX ; i++ ) {
				if ( pwdn_ctrl_count[i] == (sen_power[id].pwdn_pin)) {
					pwdn_count++;
				}
			}
			pwdn_ctrl_count[id] = (sen_power[id].pwdn_pin);			

			if (!pwdn_count) {
				gpio_direction_output((sen_power[id].pwdn_pin), 0);
				gpio_set_value((sen_power[id].pwdn_pin), 0);
				gpio_set_value((sen_power[id].pwdn_pin), 1);
			}
		}

		if (clk_cb != NULL) {
			if (sen_power[id].mclk != CTL_SEN_IGNORE) {
				for (i = CTL_SEN_CLK_SEL_SIEMCLK; i < CTL_SEN_CLK_SEL_MAX; i++) {
					if (sen_power[id].mclk == i) {
						power_ctrl_mclk[i] += 1;
						break;
					}
				}
				if (1 == (power_ctrl_mclk[sen_power[id].mclk])) {
					clk_cb(sen_power[id].mclk, TRUE);
				}
			}
		}

		if (sen_power[id].rst_pin != CTL_SEN_IGNORE) {
			vos_util_delay_ms(sen_power[id].stable_time);
			for ( i = 0; i < CTL_SEN_ID_MAX ; i++ ) {
				if ( reset_ctrl_count[i] == (sen_power[id].rst_pin)) {
					reset_count++;
				}
			}
			reset_ctrl_count[id] = (sen_power[id].rst_pin);

			if (!reset_count) {
				gpio_direction_output((sen_power[id].rst_pin), 0);
				gpio_set_value((sen_power[id].rst_pin), 0);
				vos_util_delay_ms(sen_power[id].rst_time);
				gpio_set_value((sen_power[id].rst_pin), 1);
				vos_util_delay_ms(sen_power[id].stable_time);
			}
		}
	}

	if (flag == CTL_SEN_PWR_CTRL_TURN_OFF) {
		
		if (sen_power[id].pwdn_pin != CTL_SEN_IGNORE) {
			pwdn_ctrl_count[id] = 0;

			for ( i = 0; i < CTL_SEN_ID_MAX ; i++ ) {
				if ( pwdn_ctrl_count[i] == (sen_power[id].pwdn_pin)) {
					pwdn_count++;
				}
			}

			if (!pwdn_count) {
				gpio_direction_output((sen_power[id].pwdn_pin), 0);
				gpio_set_value((sen_power[id].pwdn_pin), 0);
			}
		}

		if (sen_power[id].rst_pin != CTL_SEN_IGNORE) {
			reset_ctrl_count[id] = 0;

			for ( i = 0; i < CTL_SEN_ID_MAX ; i++ ) {
				if ( reset_ctrl_count[i] == (sen_power[id].rst_pin)) {
					reset_count++;
				}
			}

			if (!reset_count) {
				gpio_direction_output((sen_power[id].rst_pin), 0);
				gpio_set_value((sen_power[id].rst_pin), 0);
				vos_util_delay_ms(sen_power[id].stable_time);
			}
		}

		if (clk_cb != NULL) {
			if (sen_power[id].mclk != CTL_SEN_IGNORE) {
				for (i = CTL_SEN_CLK_SEL_SIEMCLK; i < CTL_SEN_CLK_SEL_MAX; i++) {
					if (sen_power[id].mclk == i) {
						power_ctrl_mclk[i] -= 1;
						break;
					}
				}
				if (!power_ctrl_mclk[sen_power[id].mclk]) {	
					clk_cb(sen_power[id].mclk, FALSE);
				}
			}
		}
	}
}

#if defined(__KERNEL__)
static void sen_load_cfg_from_compatible_atto640(struct device_node *of_node)
{
	DBG_DUMP("compatible valid, using peri-dev.dtsi \r\n");
	sen_common_load_cfg_preset_compatible(of_node, &sen_preset);
	sen_common_load_cfg_direction_compatible(of_node, &sen_direction);
	sen_common_load_cfg_power_compatible(of_node, &sen_power);
	sen_common_load_cfg_i2c_compatible(of_node, &sen_i2c);
}
#endif

static ER sen_open_atto640(CTL_SEN_ID id)
{
	ER rt = E_OK;

	#if defined(__KERNEL__)
	sen_i2c_reg_cb(sen_load_cfg_from_compatible_atto640);
	#endif

	rt = sen_i2c_init_driver(id, &sen_i2c[id]);

	if (rt != E_OK) {
		i2c_valid[id] = FALSE;

		DBG_ERR("init. i2c driver fail (%d) \r\n", id);
	} else {
		i2c_valid[id] = TRUE;
	}

	return rt;
}

static ER sen_close_atto640(CTL_SEN_ID id)
{
	if (i2c_valid[id]) {
		sen_i2c_remove_driver(id);
		i2c_valid[id] = FALSE;
	}

	return E_OK;
}

static ER sen_sleep_atto640(CTL_SEN_ID id)
{
	DBG_IND("enter \r\n");
	return E_OK;
}

static ER sen_wakeup_atto640(CTL_SEN_ID id)
{
	DBG_IND("enter \r\n");
	return E_OK;
}

static ER sen_write_reg_atto640(CTL_SEN_ID id, CTL_SEN_CMD *cmd)
{
	struct i2c_msg msgs;
	unsigned char buf[3];

	if (!i2c_valid[id]) {
		return E_NOSPT;
	}

	buf[0]     = (cmd->addr >> 8) & 0xFF;
	buf[1]     = cmd->addr & 0xFF;
	buf[2]     = cmd->data[0] & 0xFF;
	msgs.addr  = sen_i2c[id].addr;
	msgs.flags = 0;
	msgs.len   = 3;
	msgs.buf   = buf;

	if (sen_i2c_transfer(id, &msgs, 1) != 0)
		return E_SYS;

	return E_OK;
}

static ER sen_read_reg_atto640(CTL_SEN_ID id, CTL_SEN_CMD *cmd)
{
	struct i2c_msg  msgs[2];
	unsigned char   tmp[2], tmp2[2];

	if (!i2c_valid[id]) {
		return E_NOSPT;
	}

	tmp[0]        = (cmd->addr >> 8) & 0xFF;
	tmp[1]        = cmd->addr & 0xFF;
	msgs[0].addr  = sen_i2c[id].addr;
	msgs[0].flags = 0;
	msgs[0].len   = 2;
	msgs[0].buf   = tmp;

	tmp2[0]       = 0;
	msgs[1].addr  = sen_i2c[id].addr;
	msgs[1].flags = 1;
	msgs[1].len   = 1;
	msgs[1].buf   = tmp2;

	if (sen_i2c_transfer(id, msgs, 2) != 0)
		return E_SYS;

	cmd->data[0] = tmp2[0];

	return E_OK;
}

static ER sen_chg_mode_atto640(CTL_SEN_ID id, CTL_SENDRV_CHGMODE_OBJ chgmode_obj)
{
	CTL_SEN_CMD status = {0x0063, 1, {0, 0}};
	const UINT32 cmd_num = sizeof(atto640_mode_init) / sizeof(atto640_mode_init[0]);
	UINT32 idx, delay_ms, fps;
	ER rt;

	if ((UINT32)id >= CTL_SEN_ID_MAX || (UINT32)chgmode_obj.mode >= SEN_MAX_MODE)
		return E_NOSPT;

	fps = atto640_modes[chgmode_obj.mode].fps_x100;
	if (chgmode_obj.frame_rate && chgmode_obj.frame_rate != CTL_SEN_IGNORE &&
	    chgmode_obj.frame_rate != fps) {
		DBG_ERR("ATTO640 mode %u does not support fps x100 = %u\r\n",
			(UINT32)chgmode_obj.mode, chgmode_obj.frame_rate);
		return E_NOSPT;
	}

	for (idx = 0; idx < cmd_num; idx++) {
		CTL_SEN_CMD cmd = atto640_mode_init[idx];
		if (cmd.addr == SEN_CMD_DELAY) {
			delay_ms = (cmd.data[0] & 0xFF) | ((cmd.data[1] & 0xFF) << 8);
			if (delay_ms <= 2) {
				vos_util_delay_us_polling(delay_ms * 1000);
			} else {
				vos_util_delay_ms(delay_ms);
			}
		} else {
			rt = sen_write_reg_atto640(id, &cmd);
			if (rt != E_OK) {
				DBG_ERR("ATTO640 write 0x%04X failed: %d\r\n", cmd.addr, (INT)rt);
				return rt;
			}
		}
	}

	/* Publish the new mode only after the final I2C read succeeds. */
	rt = sen_read_reg_atto640(id, &status);
	if (rt != E_OK) {
		DBG_ERR("read register 0x0063 error %d \r\n", (INT)rt);
		return rt;
	}

	cur_sen_mode[id] = chgmode_obj.mode;
	cur_fps[id] = fps;
	DBG_WRN("ATTO640 mode index %u, %u fps, MCLK %u Hz, RX %ux%u\r\n",
		(UINT32)chgmode_obj.mode, fps / 100, atto640_modes[chgmode_obj.mode].speed.mclk,
		(UINT32)atto640_format.valid_size.w, (UINT32)atto640_format.valid_size.h);
	return E_OK;
}

static ER sen_chg_fps_atto640(CTL_SEN_ID id, UINT32 fps)
{
	/* Switching clocks requires a mode change. */
	if ((UINT32)id >= CTL_SEN_ID_MAX || !fps || fps != cur_fps[id])
		return E_NOSPT;
	return E_OK;
}

static ER sen_set_info_atto640(CTL_SEN_ID id, CTL_SENDRV_CFGID drv_cfg_id, void *data)
{
	switch (drv_cfg_id) {
	default:
		return E_NOSPT;
	}
	return E_OK;
}

static ER sen_get_info_atto640(CTL_SEN_ID id, CTL_SENDRV_CFGID drv_cfg_id, void *data)
{
	ER rt = E_OK;

	switch (drv_cfg_id) {
	case CTL_SENDRV_CFGID_GET_ATTR_BASIC:
		sen_get_attr_basic_atto640((CTL_SENDRV_GET_ATTR_BASIC_PARAM *)(data));
		break;
	case CTL_SENDRV_CFGID_GET_ATTR_SIGNAL:
		sen_get_attr_signal_atto640((CTL_SENDRV_GET_ATTR_SIGNAL_PARAM *)(data));
		break;
	case CTL_SENDRV_CFGID_GET_ATTR_CMDIF:
		rt = sen_get_attr_cmdif_atto640(id, (CTL_SENDRV_GET_ATTR_CMDIF_PARAM *)(data));
		break;
	case CTL_SENDRV_CFGID_GET_ATTR_IF:
		rt = sen_get_attr_if_atto640((CTL_SENDRV_GET_ATTR_IF_PARAM *)(data));
		break;
	case CTL_SENDRV_CFGID_GET_FPS:
		sen_get_fps_atto640(id, (CTL_SENDRV_GET_FPS_PARAM *)(data));
		break;
	case CTL_SENDRV_CFGID_GET_SPEED:
		sen_get_speed_atto640(id, (CTL_SENDRV_GET_SPEED_PARAM *)(data));
		break;
	case CTL_SENDRV_CFGID_GET_MODE_BASIC:
		sen_get_mode_basic_atto640((CTL_SENDRV_GET_MODE_BASIC_PARAM *)(data));
		break;
	case CTL_SENDRV_CFGID_GET_MODESEL:
		rt = sen_get_modesel_atto640((CTL_SENDRV_GET_MODESEL_PARAM *)(data));
		break;
	case CTL_SENDRV_CFGID_GET_MODE_THERMAL:
		sen_get_thermal_para_atto640((CTL_SENDRV_GET_THERMAL_PARAM *)(data));
		break;
	case CTL_SENDRV_CFGID_GET_MODE_ROWTIME:
		sen_get_rowtime_atto640(id, (CTL_SENDRV_GET_MODE_ROWTIME_PARAM *)(data));
		break;
	case CTL_SENDRV_CFGID_GET_MODE_PARA:
		sen_get_mode_para_atto640((CTL_SENDRV_GET_MODE_PARA_PARAM *)(data));
		break;
	default:
		rt = E_NOSPT;
	}
	return rt;
}

static void sen_get_mode_basic_atto640(CTL_SENDRV_GET_MODE_BASIC_PARAM *mode_basic)
{
	UINT32 mode = atto640_query_mode(mode_basic->mode);

	*mode_basic = atto640_format;
	mode_basic->mode = mode;
	mode_basic->dft_fps = atto640_modes[mode].fps_x100;
}

static void sen_get_attr_basic_atto640(CTL_SENDRV_GET_ATTR_BASIC_PARAM *data)
{
	memcpy(data, &basic_param, sizeof(CTL_SENDRV_GET_ATTR_BASIC_PARAM));
}

static void sen_get_attr_signal_atto640(CTL_SENDRV_GET_ATTR_SIGNAL_PARAM *data)
{
	memcpy(data, &signal_param, sizeof(CTL_SENDRV_GET_ATTR_SIGNAL_PARAM));
}

static ER sen_get_attr_cmdif_atto640(CTL_SEN_ID id, CTL_SENDRV_GET_ATTR_CMDIF_PARAM *data)
{
	data->type = CTL_SEN_CMDIF_TYPE_I2C;
	memcpy(&data->info, &i2c, sizeof(CTL_SENDRV_I2C));
	data->info.i2c.ch = sen_i2c[id].id;
	data->info.i2c.w_addr_info[0].w_addr = sen_i2c[id].addr;
	data->info.i2c.cur_w_addr_info.w_addr_sel = data->info.i2c.w_addr_info[0].w_addr_sel;
	data->info.i2c.cur_w_addr_info.w_addr = data->info.i2c.w_addr_info[0].w_addr;
	return E_OK;
}

static ER sen_get_attr_if_atto640(CTL_SENDRV_GET_ATTR_IF_PARAM *data)
{
	return data->type == CTL_SEN_IF_TYPE_PARALLEL ? E_OK : E_NOSPT;
}

static void sen_get_fps_atto640(CTL_SEN_ID id, CTL_SENDRV_GET_FPS_PARAM *data)
{
	data->cur_fps = cur_fps[id];
	data->chg_fps = data->cur_fps;
}

static void sen_get_speed_atto640(CTL_SEN_ID id, CTL_SENDRV_GET_SPEED_PARAM *data)
{
	UINT32 i;
	UINT32 mode = atto640_query_mode(data->mode);

	*data = atto640_modes[mode].speed;

	for (i = CTL_SEN_CLK_SEL_SIEMCLK; i < CTL_SEN_CLK_SEL_MAX; i++) {
		if (sen_power[id].mclk == i) {
			data->mclk_src = (CTL_SEN_SIEMCLK_SRC)(CTL_SEN_SIEMCLK_SRC_MCLK + i);
			break;
		} else if (sen_power[id].mclk == CTL_SEN_IGNORE) {
			data->mclk_src = CTL_SEN_SIEMCLK_SRC_IGNORE;
			break;
		}
	}

	if (i == CTL_SEN_CLK_SEL_MAX) {
		DBG_ERR("mclk source is fail \r\n");
	}
}

static void sen_get_thermal_para_atto640(CTL_SENDRV_GET_THERMAL_PARAM *data)
{
	UINT32 mode = atto640_query_mode(data->mode);

	memset(data, 0, sizeof(*data));
	data->mode = mode;
	data->rx_mode = CTL_SEN_THERMAL_RX_DECODE_MODE_DVP_14BIT;
	data->out_fmt = CTL_SEN_THERMAL_RX_OUT_FMT_LSB;
	data->two_byte_r_shift = 1;
}

static void sen_get_mode_para_atto640(CTL_SENDRV_GET_MODE_PARA_PARAM *data)
{
	*data = mode_param[atto640_query_mode(data->mode)];
}

static ER sen_get_modesel_atto640(CTL_SENDRV_GET_MODESEL_PARAM *data)
{
	UINT32 mode;

	if (data->frame_num != 1)
		return E_NOSPT;
	for (mode = 0; mode < SEN_MAX_MODE; ++mode) {
		if (!data->frame_rate || data->frame_rate == CTL_SEN_IGNORE ||
		    data->frame_rate == atto640_modes[mode].fps_x100) {
			data->mode = mode;
			return E_OK;
		}
	}
	return E_NOSPT;
}

static void sen_get_rowtime_atto640(CTL_SEN_ID id, CTL_SENDRV_GET_MODE_ROWTIME_PARAM *data)
{
	UINT32 mode = data->mode;

	if (mode >= SEN_MAX_MODE)
		mode = cur_sen_mode[id];
	data->row_time_step = 1;
	data->row_time = 100 * atto640_format.signal_info.hd_period /
		(atto640_modes[mode].speed.pclk / 100000);
}

#if defined(__FREERTOS)
int sen_init_atto640(SENSOR_DTSI_INFO *info)
{
	CTL_SEN_REG_OBJ reg_obj;
	CHAR node_path[64];
	CHAR compatible[64];
	ER rt = E_OK;

	snprintf(compatible, sizeof(compatible), "nvt,sen_atto640");
	if (sen_common_check_compatible(compatible)) {
		DBG_DUMP("compatible valid, using peri-dev.dtsi \r\n");
		sen_common_load_cfg_preset_compatible(compatible, &sen_preset);
		sen_common_load_cfg_direction_compatible(compatible, &sen_direction);
		sen_common_load_cfg_power_compatible(compatible, &sen_power);
		sen_common_load_cfg_i2c_compatible(compatible, &sen_i2c);
	} else if (info->addr != NULL) {
		DBG_DUMP("compatible not valid, using sensor.dtsi \r\n");
		snprintf(node_path, sizeof(node_path), "/sensor/sen_cfg/sen_atto640");
		sen_common_load_cfg_map(info->addr, node_path, &sen_map);
		sen_common_load_cfg_preset(info->addr, node_path, &sen_preset);
		sen_common_load_cfg_direction(info->addr, node_path, &sen_direction);
		sen_common_load_cfg_power(info->addr, node_path, &sen_power);
		sen_common_load_cfg_i2c(info->addr, node_path, &sen_i2c);
	} else {
		DBG_WRN("DTSI addr is NULL \r\n");
	}

	memset((void *)(&reg_obj), 0, sizeof(CTL_SEN_REG_OBJ));
	reg_obj.pwr_ctrl = sen_pwr_ctrl_atto640;
	reg_obj.det_plug_in = NULL;
	reg_obj.drv_tab = sen_get_drv_tab_atto640();
	rt = ctl_sen_reg_sendrv("nvt_sen_atto640", &reg_obj);
	if (rt != E_OK) {
		DBG_WRN("register sensor driver fail \r\n");
	}

	return rt;
}

void sen_exit_atto640(void)
{
	ctl_sen_unreg_sendrv("nvt_sen_atto640");
}

#else
static int __init sen_init_atto640(void)
{
	INT8 cfg_path[MAX_PATH_NAME_LENGTH+1] = { '\0' };
	CFG_FILE_FMT *pcfg_file;
	CTL_SEN_REG_OBJ reg_obj;
	ER rt = E_OK;

	// Parsing cfc file if exist
	if ((strstr(sen_cfg_path, "null")) || (strstr(sen_cfg_path, "NULL"))) {
		DBG_WRN("cfg file no exist \r\n");
		cfg_path[0] = '\0';
	} else {
		if ((sen_cfg_path != NULL) && (strnlen(sen_cfg_path, sizeof(cfg_path)) <= MAX_PATH_NAME_LENGTH)) {
			strncpy((char *)cfg_path, sen_cfg_path, MAX_PATH_NAME_LENGTH);
		}

		if ((pcfg_file = sen_common_open_cfg(cfg_path)) != NULL) {
			DBG_MSG("load %s success \r\n", sen_cfg_path);
			sen_common_load_cfg_map(pcfg_file, &sen_map);
			sen_common_load_cfg_preset(pcfg_file, &sen_preset);
			sen_common_load_cfg_direction(pcfg_file, &sen_direction);
			sen_common_load_cfg_power(pcfg_file, &sen_power);
			sen_common_load_cfg_i2c(pcfg_file, &sen_i2c);
			sen_common_close_cfg(pcfg_file);
		} else {
			DBG_WRN("load cfg fail \r\n");
		}
	}

	memset((void *)(&reg_obj), 0, sizeof(CTL_SEN_REG_OBJ));
	reg_obj.pwr_ctrl = sen_pwr_ctrl_atto640;
	reg_obj.det_plug_in = NULL;
	reg_obj.drv_tab = sen_get_drv_tab_atto640();
	rt = ctl_sen_reg_sendrv("nvt_sen_atto640", &reg_obj);
	if (rt != E_OK) {
		DBG_WRN("register sensor driver fail \r\n");
	}

	return rt;
}

static void __exit sen_exit_atto640(void)
{
	ctl_sen_unreg_sendrv("nvt_sen_atto640");
}

module_init(sen_init_atto640);
module_exit(sen_exit_atto640);

MODULE_AUTHOR("Novatek Corp.");
MODULE_DESCRIPTION(SEN_ATTO640_MODULE_NAME);
MODULE_LICENSE("GPL");
#endif

