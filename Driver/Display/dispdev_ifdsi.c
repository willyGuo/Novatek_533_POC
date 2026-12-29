/*
    Display device object for the DSI panel

    @file       dispdev_ifdsi.c
    @ingroup
    @note       Nothing

    Copyright   Novatek Microelectronics Corp. 2011.  All rights reserved.
*/
#include "dispdev_ifdsi.h"

#ifdef __KERNEL__
extern T_LCD_PARAM nt35510_raw_panel;
static DEFINE_SPINLOCK(my_lock);
#define loc_cpu(flags)   spin_lock_irqsave(&my_lock, flags)
#define unl_cpu(flags)   spin_unlock_irqrestore(&my_lock, flags)
#else
#if defined(__FREERTOS)
#include <kwrap/spinlock.h>
static  VK_DEFINE_SPINLOCK(my_lock);
#define loc_cpu(flags) vk_spin_lock_irqsave(&my_lock, flags)
#define unl_cpu(flags) vk_spin_unlock_irqrestore(&my_lock, flags)
#define DISPDEV_IFDSI_TYPE     DISPDEV_IFDSI_NT35510
#else
#define DISPDEV_IFDSI_TYPE     DISPDEV_IFDSI_NT35510
#endif
#endif

#define PORCH_ALIGN  20
static BOOL b_te_on = FALSE;
static BOOL b_te_ext_pin = FALSE;

static void     disp_device_init(T_LCD_PARAM *p_mode);

static ER       dispdev_open_if_dsi(void);
static ER       dispdev_close_if_dsi(void);
static ER       dispdev_set_device_rotate(DISPDEV_LCD_ROTATE rot);
static void     dispdev_write_lcd_reg(UINT32 ui_addr, UINT32 ui_value);
static UINT32   dispdev_read_lcd_reg(UINT32 ui_addr);
static void     dispdev_set_if_dsi_ioctrl(FP p_io_ctrl_func);
static ER       dispdev_get_lcd_dsi_size(PDISPDEV_GET_PRESIZE t_lcd_size);

#define MAX_DSI_CMD         200
static UINT8    dsi_cmd_param[MAX_DSI_CMD];

#define LOG_DSI_CFG_MSG DISABLE

#if LOG_DSI_CFG_MSG == ENABLE
#define DSI_CFG_MSG(...)      DBG_IND(__VA_ARGS__)
#define DSI_ERR_MSG(...)      DBG_ERR(__VA_ARGS__)
#define DSI_IND_MSG(...)      DBG_IND(__VA_ARGS__)
#else
#define DSI_CFG_MSG(...)
#define DSI_ERR_MSG(...)
#define DSI_IND_MSG(...)
#endif

/*
    Exporting display device object
*/
static DISPDEV_OBJ     disp_dev_ifdsi_obj_lcd1 = { dispdev_open_if_dsi, dispdev_close_if_dsi, dispdev_set_device_rotate, dispdev_write_lcd_reg, dispdev_read_lcd_reg, dispdev_get_lcd_dsi_size, dispdev_set_if_dsi_ioctrl, {NULL, NULL, NULL} };
static volatile DISPDEV_IOCTRL  p_ifdsi_io_control1;

#ifndef __KERNEL__
static UINT32   disp_dev_src_freq;
#endif

/* DSI long command checksum covers the command byte and parameters. */
static UINT8 dsi_cmd_payload[210];
static UINT32 ecc_poly[6] = {0xF12CB7, 0xF2555B, 0x749A6D, 0xB8E38E, 0xDF03F0, 0xEFFC00};

static UINT32 dsi_gen_ecc(UINT32 ui_pkt_hdr)
{
	UINT32  csi_pkt_hdr;
	UINT32  i, j;
	BOOL    tmp;

	csi_pkt_hdr = 0;

	ui_pkt_hdr &= 0xFFFFFF;

	for (j = 0; j < 6; j++) {
		tmp = 0;
		for (i = 0; i < 24; i++) {
			tmp ^= ((ui_pkt_hdr >> i) & 0x1 & (ecc_poly[j] >> i));
		}
		csi_pkt_hdr |= (tmp << (j));
	}

	return csi_pkt_hdr;
}

#define DSI_CRCPOLY 0x8408
static UINT16 dsi_gen_crc(char *data_p, UINT16 length)
{
	unsigned char   i;
	unsigned int    data;
	unsigned int    crc = 0xffff;

	if (length == 0) {
		return (UINT16)(crc);
	}

	do {
		for (i = 0, data = (unsigned int)0xff & *data_p++; i < 8; i++, data >>= 1) {
			if ((crc & 0x0001) ^ (data & 0x0001)) {
				crc = (crc >> 1) ^ DSI_CRCPOLY;
			} else {
				crc >>= 1;
			}
		}

	} while (--length);

	return (UINT16)((crc) & 0xFFFF);
}

static ER dsi_lp_write_cmd(DSI_LANESEL ui_data_lane, UINT32 ui_dsc_cmd, UINT8 *param, UINT32 param_no, DSI_PACKET_TYPE pkt_type, BOOL b_eot)
{
	UINT32 ui_pkt_hd = 0;
	UINT32 ui_trans_data;
	UINT32 ui_param_cnt;
	UINT32 ui_ecc_code;

	DBG_DUMP("[%d]Low power Cmd => 0x%02x\r\n", (int)pkt_type, (unsigned int)ui_dsc_cmd);
	if (pkt_type == DSI_SHORT_PACKET) {
		if (param_no >= 2) {
			DBG_ERR("Low power DT param exceed 1 => %d\r\n", (int)param_no);
			return E_SYS;
		}

		if (param_no == 0) {
			ui_pkt_hd = DATA_TYPE_SHORT_WRITE_NO_PARAM;
		} else {
			ui_pkt_hd = DATA_TYPE_SHORT_WRITE_1_PARAM;
		}

#if (DISPDEV_IFDSI_TYPE == DISPDEV_IFDSI_NT35410)
		if (ui_dsc_cmd == 0x32) {
			ui_pkt_hd = 0x32;
		}
#endif
		ui_pkt_hd |= (ui_dsc_cmd << 8);
		for (ui_param_cnt = 0; ui_param_cnt < param_no; ui_param_cnt++) {
			ui_pkt_hd |= (param[ui_param_cnt] << 16);
		}

		ui_ecc_code = (dsi_gen_ecc(ui_pkt_hd) & 0xFF);

		ui_pkt_hd |= (ui_ecc_code << 24);

		DSI_IND_MSG("emu_dsiLPWriteCmd = 0x%08x\r\n", (uint)ui_pkt_hd);

		dsi_set_escape_entry(ui_data_lane, (UINT32)ULPS_ENTRY_CMD_LPDT, FALSE);

		for (ui_param_cnt = 0; ui_param_cnt < 3; ui_param_cnt++) {
			ui_trans_data = ((ui_pkt_hd >> (ui_param_cnt * 8)) & 0xFF);
			dsi_set_escape_transmission(ui_data_lane, ui_trans_data, DSI_SET_ESC_NOT_STOP);
		}
		ui_trans_data = ((ui_pkt_hd >> 24) & 0xFF);

		if (b_eot == FALSE) {
			dsi_set_escape_transmission(ui_data_lane, ui_trans_data, DSI_SET_ESC_STOP_WITH_ESC_CMD);
		} else {
			dsi_set_escape_transmission(ui_data_lane, ui_trans_data, DSI_SET_ESC_NOT_STOP);
			//keep sending EoT packet
			dsi_set_escape_transmission(ui_data_lane, 0x08, DSI_SET_ESC_NOT_STOP);
			dsi_set_escape_transmission(ui_data_lane, 0x0F, DSI_SET_ESC_NOT_STOP);
			dsi_set_escape_transmission(ui_data_lane, 0x0F, DSI_SET_ESC_NOT_STOP);
			ui_pkt_hd = 0x000F0F08;
			ui_ecc_code = (dsi_gen_ecc(ui_pkt_hd) & 0xFF);
			dsi_set_escape_transmission(ui_data_lane, ui_ecc_code, DSI_SET_ESC_STOP_WITH_ESC_CMD);
		}
	} else {
		ui_pkt_hd = DATA_TYPE_LONG_WRITE;
		ui_pkt_hd |= ((param_no + 1) << 8);
		ui_ecc_code = (dsi_gen_ecc(ui_pkt_hd) & 0xFF);

		ui_pkt_hd |= (ui_ecc_code << 24);

		DSI_IND_MSG("emu_dsiLPWriteCmd Packet header = 0x%08x\r\n", (uint)ui_pkt_hd);

		DSI_IND_MSG("   [ DI] [0x%02x]\r\n", (uint)(ui_pkt_hd & 0xFF));
		DSI_IND_MSG("   [WC0] [0x%02x]\r\n", (uint)((ui_pkt_hd & 0xFF00) >> 8));
		DSI_IND_MSG("   [WC1] [0x%02x]\r\n", (uint)((ui_pkt_hd & 0xFF0000) >> 16));
		DSI_IND_MSG("   [ECC] [0x%02x]\r\n", (uint)((ui_pkt_hd & 0xFF000000) >> 24));
		dsi_set_escape_entry(ui_data_lane, (UINT32)ULPS_ENTRY_CMD_LPDT, FALSE);

		//1. Packet Header
		for (ui_param_cnt = 0; ui_param_cnt <= 3; ui_param_cnt++) {
			ui_trans_data = ((ui_pkt_hd >> (ui_param_cnt * 8)) & 0xFF);
			dsi_set_escape_transmission(ui_data_lane, ui_trans_data, DSI_SET_ESC_NOT_STOP);
		}

		//2. DCS command always be 1st byte of packet data in long packet
		dsi_set_escape_transmission(ui_data_lane, ui_dsc_cmd, DSI_SET_ESC_NOT_STOP);

		DSI_IND_MSG(" [Data00] : [0x%02x]\r\n", (uint)ui_dsc_cmd);

		dsi_cmd_payload[0] = ui_dsc_cmd;

		//3. Send remain data 1 ~ n
		for (ui_param_cnt = 0; ui_param_cnt < param_no; ui_param_cnt++) {
			dsi_set_escape_transmission(ui_data_lane, param[ui_param_cnt], DSI_SET_ESC_NOT_STOP);
			DSI_IND_MSG(" [Data%02d] : [0x%02x]\r\n", (uint)ui_param_cnt + 1, param[ui_param_cnt]);
			dsi_cmd_payload[ui_param_cnt + 1] = param[ui_param_cnt];
		}

		//4. Final generate 2 bytes Checksum data
		ui_trans_data = dsi_gen_crc((CHAR *)&dsi_cmd_payload[0], (UINT16)(param_no + 1));

		DSI_IND_MSG("    CRC   : [0x%04x]\r\n", (uint)ui_trans_data);

		dsi_set_escape_transmission(ui_data_lane, (ui_trans_data & 0xFF), DSI_SET_ESC_NOT_STOP);

		dsi_set_escape_transmission(ui_data_lane, ((ui_trans_data >> 8) & 0xFF), DSI_SET_ESC_STOP_WITH_ESC_CMD);
	}

	return E_OK;
}

static ER dsi_lp_read_cmd(DSI_LANESEL ui_data_lane, UINT32 ui_dsc_cmd, UINT8 * param, UINT32 param_no, DSI_PACKET_TYPE pkt_type, BOOL b_eot)
{
    UINT32 ui_pkt_hd = 0;
    UINT32 ui_trans_data;
    UINT32 ui_param_cnt;
    UINT32 ui_ecc_code;

    DSI_IND_MSG("[%d]Low power Cmd => 0x%02x\r\n", (int)pkt_type, (uint)ui_dsc_cmd);
    if(pkt_type == DSI_SHORT_PACKET)
    {
        if(param_no >= 2)
        {
            DSI_ERR_MSG("Low power DT param exceed 1 => %d\r\n", (int)param_no);
            return E_SYS;
        }

        if(param_no == 0)
            ui_pkt_hd = DATA_TYPE_SHORT_READ_NO_PARAM;

        ui_pkt_hd |= (ui_dsc_cmd<<8);
        for(ui_param_cnt = 0; ui_param_cnt < param_no; ui_param_cnt++)
        {
            ui_pkt_hd |= (param[ui_param_cnt] << 16);
        }

        ui_ecc_code = (dsi_gen_ecc(ui_pkt_hd) & 0xFF);

        ui_pkt_hd |= (ui_ecc_code << 24);

        DSI_IND_MSG("dsi_LPWReadCmd = 0x%08x\r\n", (uint)ui_pkt_hd);

        dsi_set_escape_entry(ui_data_lane, (UINT32)ULPS_ENTRY_CMD_LPDT, FALSE);

        for(ui_param_cnt = 0; ui_param_cnt < 3; ui_param_cnt++)
        {
            ui_trans_data = ((ui_pkt_hd >> (ui_param_cnt * 8))& 0xFF);
            dsi_set_escape_transmission(ui_data_lane, ui_trans_data, DSI_SET_ESC_NOT_STOP);
        }
        ui_trans_data = ((ui_pkt_hd >> 24)& 0xFF);

        if(b_eot == FALSE)
        {
            dsi_set_escape_transmission(ui_data_lane, ui_trans_data, DSI_SET_ESC_STOP_WITH_ESC_CMD);
        }
        else
        {
            dsi_set_escape_transmission(ui_data_lane, ui_trans_data, DSI_SET_ESC_NOT_STOP);
            //keep sending EoT packet
            dsi_set_escape_transmission(ui_data_lane, 0x08, DSI_SET_ESC_NOT_STOP);
            dsi_set_escape_transmission(ui_data_lane, 0x0F, DSI_SET_ESC_NOT_STOP);
            dsi_set_escape_transmission(ui_data_lane, 0x0F, DSI_SET_ESC_NOT_STOP);
            ui_pkt_hd = 0x000F0F08;
            ui_ecc_code = (dsi_gen_ecc(ui_pkt_hd) & 0xFF);
            dsi_set_escape_transmission(ui_data_lane, ui_ecc_code, DSI_SET_ESC_STOP_WITH_ESC_CMD);
        }
    }
    return E_OK;
}

static void disp_device_init(T_LCD_PARAM *p_mode)
{
	DSI_CMD_RW_CTRL_PARAM   dcs_context;
	DSI_CMD_CTRL_PARAM      dcs_ctrl_context;
	UINT32                  i, data_cnt;
	DISPDEV_IOCTRL_PARAM    dev_io_ctrl;
	DISPDEV_IOCTRL          p_disp_dev_control = p_ifdsi_io_control1;
	BOOL                    b_eopt = TRUE;

	b_te_on = FALSE;
	b_te_ext_pin = FALSE;
	dcs_context.b_bta_en = FALSE;
	dcs_context.b_bta_only = FALSE;
	p_disp_dev_control(DISPDEV_IOCTRL_GET_PANEL_ADJUST, &dev_io_ctrl);

	dcs_ctrl_context.ui_param_cnt = 0;

	if (dev_io_ctrl.SEL.GET_PANEL_ADJUST.pfp_adjust != NULL) {
		dev_io_ctrl.SEL.GET_PANEL_ADJUST.pfp_adjust();
	} else if (p_mode->p_cmd_queue != NULL) {
		for (i = 0; i < p_mode->n_cmd;) {
			if (p_mode->p_cmd_queue[i].ui_address == CMDDELAY_MS) {
				dispdev_platform_delay_ms(p_mode->p_cmd_queue[i].ui_value);
				i++;
			} else if (p_mode->p_cmd_queue[i].ui_address == CMDDELAY_US) {
				dispdev_platform_delay_us(p_mode->p_cmd_queue[i].ui_value);
				i++;
			} else if (p_mode->p_cmd_queue[i].ui_address == CMDBTA) {
				DSI_CFG_MSG(" Issue BTA\r\n");
				dcs_context.b_bta_en = TRUE;
				dcs_context.b_bta_only = TRUE;
				dcs_context.ui_cmd_no = 1;
				dcs_context.ui_sram_ofs = 0x80;
				dcs_context.b_eot_en = FALSE;

				dcs_ctrl_context.ui_data_type = DATA_TYPE_SHORT_READ_NO_PARAM;
				dcs_ctrl_context.ui_packet_type = DSI_SHORT_PACKET;
				dcs_ctrl_context.ui_virtual_channel = 0;
				dcs_ctrl_context.ui_dcs_cmd = 0x00;
				dcs_ctrl_context.ui_param = NULL;
				dcs_ctrl_context.ui_param_cnt = 0;

				dcs_context.p_dsi_cmd_ctx = &dcs_ctrl_context;
				dsi_set_hs_dcs_command(&dcs_context);
				i++;
			} else if (p_mode->p_cmd_queue[i].ui_address == CMDTEON) {
				if (dsi_set_config(DSI_CONFIG_ID_SYNC_EN, (BOOL)p_mode->p_cmd_queue[i].ui_value) != E_OK) {
					DSI_ERR_MSG(" Configure pixel TE fail\r\n");
				} else {
					DSI_CFG_MSG(" Configure pixel TE %d success\r\n", (BOOL)p_mode->p_cmd_queue[i].ui_value);
				}
				b_te_on = TRUE;
				i++;
			} else if (p_mode->p_cmd_queue[i].ui_address == CMDTEEXTPIN) {
				if (dsi_set_config(DSI_CONFIG_ID_SYNC_SRC, (BOOL)p_mode->p_cmd_queue[i].ui_value) != E_OK) {
					DSI_ERR_MSG(" Configure pixel TE ext pin fail\r\n");
				} else {
					DSI_CFG_MSG(" Configure pixel TE ext pin %d success\r\n", (BOOL)p_mode->p_cmd_queue[i].ui_value);
				}
				b_te_ext_pin = TRUE;
				i++;
			} else if (p_mode->p_cmd_queue[i].ui_address == CMDTEONEACHFRAME) {
				if (dsi_set_config(DSI_CONFIG_ID_SYNC_WITH_SETTEON, (BOOL)p_mode->p_cmd_queue[i].ui_value) != E_OK) {
					DSI_ERR_MSG(" Configure pixel TE ON each frame fail\r\n");
				} else {
					DSI_CFG_MSG(" Configure pixel TE TE ON each frame %d success\r\n", (BOOL)p_mode->p_cmd_queue[i].ui_value);
				}
				i++;
			} else if (p_mode->p_cmd_queue[i].ui_address == CMDTEONEACHFRAMERTY) {
				if (dsi_set_config(DSI_CONFIG_ID_SYNC_WITH_SETTEON_RTY, (BOOL)p_mode->p_cmd_queue[i].ui_value) != E_OK) {
					DSI_ERR_MSG(" Configure pixel TE ON each frame retry fail\r\n");
				} else {
					DSI_CFG_MSG(" Configure pixel TE TE ON each frame %d retry success\r\n", (BOOL)p_mode->p_cmd_queue[i].ui_value);
				}
				i++;
			} else if (p_mode->p_cmd_queue[i].ui_address == CMDTEONEACHFRAMERTYTWICE) {
				if (dsi_set_config(DSI_CONFIG_ID_SYNC_WITH_SETTEON_RTY_TWICEBTA, (BOOL)p_mode->p_cmd_queue[i].ui_value) != E_OK) {
					DSI_ERR_MSG(" Configure pixel TE ON each frame retry twice fail\r\n");
				} else {
					DSI_CFG_MSG(" Configure pixel TE TE ON each frame %d retry twice success\r\n", (BOOL)p_mode->p_cmd_queue[i].ui_value);
				}
				i++;
			} else if (p_mode->p_cmd_queue[i].ui_address == DSICMD_CMD) {
				dcs_context.ui_cmd_no = 1;
				dcs_context.b_eot_en = FALSE;
				dcs_context.b_bta_only = FALSE;
				dcs_ctrl_context.ui_param_cnt = 0;
				dcs_ctrl_context.ui_virtual_channel = 0;
				dcs_context.ui_sram_ofs = 128;
				dcs_ctrl_context.ui_dcs_cmd = p_mode->p_cmd_queue[i].ui_value;

				for (data_cnt = i + 1; data_cnt < p_mode->n_cmd; data_cnt++) {
					if (p_mode->p_cmd_queue[data_cnt].ui_address != DSICMD_DATA) {
						break;
					}
					if (p_mode->p_cmd_queue[data_cnt].ui_value > 0xFF) {
						DSI_ERR_MSG("MIPI command exceed 1 bytes error 0x%08x\r\n", (uint)p_mode->p_cmd_queue[data_cnt].ui_value);
					} else {
						DSI_CFG_MSG("  [Data%02d]=[0x%02x]\r\n", (int)(data_cnt - (i + 1)), (uint)p_mode->p_cmd_queue[data_cnt].ui_value);
					}
					if (dcs_ctrl_context.ui_param_cnt > (MAX_DSI_CMD - 1)) {
						DSI_ERR_MSG("DSI data exceed [%03d] %03d\r\n", MAX_DSI_CMD, (int)dcs_ctrl_context.ui_param_cnt);
						break;
					}
					dsi_cmd_param[dcs_ctrl_context.ui_param_cnt] = p_mode->p_cmd_queue[data_cnt].ui_value;
					dcs_ctrl_context.ui_param_cnt++;

				}
				if (dcs_ctrl_context.ui_param_cnt == 0) {
					dcs_ctrl_context.ui_packet_type = DSI_SHORT_PACKET;
					dcs_ctrl_context.ui_data_type = DATA_TYPE_SHORT_WRITE_NO_PARAM;
					dcs_ctrl_context.ui_param = NULL;
					dsi_cmd_param[0] = 0x0;
					dsi_lp_write_cmd(DSI_DATA_LANE_0, dcs_ctrl_context.ui_dcs_cmd, dsi_cmd_param, 0, DSI_SHORT_PACKET, b_eopt);
				} else if (dcs_ctrl_context.ui_param_cnt == 1) {
					dcs_ctrl_context.ui_packet_type = DSI_SHORT_PACKET;
					dcs_ctrl_context.ui_data_type = DATA_TYPE_SHORT_WRITE_1_PARAM;
					dcs_ctrl_context.ui_param = (UINT8 *)&dsi_cmd_param;
					dsi_lp_write_cmd(DSI_DATA_LANE_0, dcs_ctrl_context.ui_dcs_cmd, dsi_cmd_param, 1, DSI_SHORT_PACKET, b_eopt);
				} else {
					dcs_ctrl_context.ui_packet_type = DSI_LONG_PACKET;
					dcs_ctrl_context.ui_data_type = DATA_TYPE_LONG_WRITE;
					dcs_ctrl_context.ui_param = (UINT8 *)&dsi_cmd_param[0];
					dsi_lp_write_cmd(DSI_DATA_LANE_0, dcs_ctrl_context.ui_dcs_cmd, dsi_cmd_param, dcs_ctrl_context.ui_param_cnt, DSI_LONG_PACKET, b_eopt);
				}

				i += (dcs_ctrl_context.ui_param_cnt + 1);
			} else {
				i += (dcs_ctrl_context.ui_param_cnt + 1);
			}
		}
	}
}

/*
    Display Device API of open LCD with DSI interface

    Display Device API of open LCD with DSI interface

    @param[in] p_devif   Please refer to dispdevctrl.h for details.

    @return
     - @b E_PAR:    Error p_devif content.
     - @b E_NOSPT:  Driver without supporting the specified LCD mode.
     - @b E_OK:     LCD Open done and success.
*/

static ER dispdev_open_if_dsi(void)
{
	T_LCD_PARAM              *p_mode      = NULL;
	T_LCD_PARAM              *p_config_mode = NULL;
	UINT32                  mode_number;
	DSI_CONFIG              dsi_config;
	PINMUX_FUNC_ID          pin_func_id;
	DISPDEV_IOCTRL          p_disp_dev_control = p_ifdsi_io_control1;
#ifndef __KERNEL__
	PINMUX_LCDINIT          lcd_mode;
	DISPDEV_IOCTRL_PARAM    dev_io_ctrl;
#endif

	DSI_PIXEL_FORMATSEL     ui_pixel_fmt          = DSI_PIXEL_RGB_565;
	DSI_VIDEOPKT_TYPESEL    ui_video_sync_mode     = DSI_VIDEOPKT_TYPE_SYNC_EVENT;
	DSI_PIXPKT_MODESEL      ui_pixel_pkt_mode_sel   = DSI_PIXMODE_VIDEO_MODE;
	UINT32                  ui_lane_cnt;

	UINT32                  ui_hact_byte_count;
	UINT32                  ui_hfp_byte_count = 0;
	UINT32                  ui_hbp_byte_count = 0;
	UINT32                  ui_bllp_byte_count;
	UINT32                  ui_hsa, ui_vsa;

#ifndef __KERNEL__
	UINT32                  cur_freq;

	PLL_ID                  src_pll;
#endif

	dispanl_debug(("^GopenIFDsi START\r\n"));

	ui_hsa = 0;

	if (p_disp_dev_control == NULL) {
		return E_PAR;
	}

	pin_func_id = PINMUX_FUNC_ID_LCD;
#ifndef __KERNEL__
	lcd_mode = pinmux_get_dispmode(pin_func_id);
#endif
	p_config_mode = dispdev_get_config_mode_dsi(&mode_number);

	if (p_config_mode != NULL) {
		p_mode = (T_LCD_PARAM *)&p_config_mode[0];
	}
	if (p_mode == NULL) {
#ifndef __KERNEL__
		DBG_ERR("lcd_mode=%d not support\r\n", lcd_mode);
#endif
		return E_NOSPT;
	}

	if (dsi_is_opened()) {
		dsi_close();
	}

	if (dsi_open() != 0) return E_NOSPT;

	// Config & Enable Display physical engine (ide engine)
	if (dispdev_set_display(p_disp_dev_control, T_LCD_INF_MIPI_DSI, p_mode, pin_func_id) != E_OK) {
		dsi_close();
		return E_SYS;
	}
#ifdef __KERNEL__
	if (p_mode == &nt35510_raw_panel) {
		/* Keep the same YCbCr-to-RGB conversion as video. With neutral
		 * Cb/Cr each RAW byte should appear equally in R, G and B.
		 * Check the request here because dispdev_set_display ignores its result. */
		DISPDEV_IOCTRL_PARAM ctrl = {0};
		ctrl.SEL.SET_ICST_EN.b_en = TRUE;
		ctrl.SEL.SET_ICST_EN.select = CST_YCBCR2RGB;
		if (p_disp_dev_control(DISPDEV_IOCTRL_SET_ICST_EN, &ctrl) != E_OK) {
			dsi_close();
			return E_SYS;
		}
		ctrl.SEL.SET_GAMMA_EN.b_en = FALSE;
		if (p_disp_dev_control(DISPDEV_IOCTRL_SET_GAMMA_EN, &ctrl) != E_OK) {
			dsi_close();
			return E_SYS;
		}
	}
#endif

	if (dsi_is_running()) {
		return E_OK;
	}

	dispdev_set_dsi_config(&dsi_config);

	if (dsi_set_config(DSI_CONFIG_ID_MODE, DSI_MODE_MANUAL_MODE) != E_OK) {
		DSI_ERR_MSG("Configure manual mode fail\r\n");
	}

	if ((p_mode->panel.lcd_mode >= PINMUX_DSI_1_LANE_CMD_MODE_RGB565) && (p_mode->panel.lcd_mode <= PINMUX_DSI_1_LANE_VDO_SYNC_EVENT_RGB888)) {
		if (p_mode->panel.lcd_mode <= PINMUX_DSI_1_LANE_CMD_MODE_RGB888) {
			ui_pixel_pkt_mode_sel = DSI_PIXMODE_COMMAND_MODE;
			DSI_CFG_MSG(" panel is command mode\r\n");
		} else {
			ui_pixel_pkt_mode_sel = DSI_PIXMODE_VIDEO_MODE;
			DSI_CFG_MSG(" panel is video mode\r\n");
		}
		DSI_CFG_MSG(" panel is one lane configuration\r\n");
		if (dsi_set_config(DSI_CONFIG_ID_DATALANE_NO, DSI_DATA_LANE_0)) {
			DSI_ERR_MSG("DSI_CONFIG_ID_DATALANE_NO fail\r\n");
		}
		ui_lane_cnt = 1;
	}

	// Config & Enable display device, send manual mode command
	disp_device_init(p_mode);

	DSI_CFG_MSG("=====ide configuration====== \r\n");
	DSI_CFG_MSG("=VSyncBackPorch      = %04d=\r\n", (int)p_mode->panel.ui_vsync_back_porch_odd);
	DSI_CFG_MSG("=VSyncTotalPeriod    = %04d=\r\n", (int)p_mode->panel.ui_vsync_total_period);
	DSI_CFG_MSG("=HSyncTotalPeriod    = %04d=\r\n", (int)p_mode->panel.ui_hsync_total_period);
	DSI_CFG_MSG("=HSyncBackPorch      = %04d=\r\n", (int)p_mode->panel.ui_hsync_back_porch);
	DSI_CFG_MSG("=HSyncActivePeriod   = %04d=\r\n", (int)p_mode->panel.ui_hsync_active_period);
	DSI_CFG_MSG("=VSyncActivePeriod   = %04d=\r\n", (int)p_mode->panel.ui_vsync_active_period);
	DSI_CFG_MSG("=====ide configuration====== \r\n");

	if ((p_mode->panel.lcd_mode >= PINMUX_DSI_2_LANE_CMD_MODE_RGB565) && (p_mode->panel.lcd_mode <= PINMUX_DSI_2_LANE_VDO_SYNC_EVENT_RGB888)) {
		if (p_mode->panel.lcd_mode <= PINMUX_DSI_2_LANE_CMD_MODE_RGB888) {
			ui_pixel_pkt_mode_sel = DSI_PIXMODE_COMMAND_MODE;
			DSI_CFG_MSG(" panel is command mode\r\n");
		} else {
			ui_pixel_pkt_mode_sel = DSI_PIXMODE_VIDEO_MODE;
			DSI_CFG_MSG(" panel is video mode\r\n");
		}
		DSI_CFG_MSG(" panel is two lane configuration\r\n");
		if (dsi_set_config(DSI_CONFIG_ID_DATALANE_NO, DSI_DATA_LANE_1)) {
			DSI_ERR_MSG("DSI_CONFIG_ID_DATALANE_NO fail\r\n");
		}
		ui_lane_cnt = 2;
	}

	if ((p_mode->panel.lcd_mode >= PINMUX_DSI_4_LANE_CMD_MODE_RGB565) && (p_mode->panel.lcd_mode <= PINMUX_DSI_4_LANE_VDO_SYNC_EVENT_RGB888)) {
		if (p_mode->panel.lcd_mode <= PINMUX_DSI_4_LANE_CMD_MODE_RGB888) {
			ui_pixel_pkt_mode_sel = DSI_PIXMODE_COMMAND_MODE;
			DSI_CFG_MSG(" panel is command mode\r\n");
		} else {
			ui_pixel_pkt_mode_sel = DSI_PIXMODE_VIDEO_MODE;
			DSI_CFG_MSG(" panel is video mode\r\n");
		}
		DSI_CFG_MSG(" panel is four lane configuration\r\n");
		if (dsi_set_config(DSI_CONFIG_ID_DATALANE_NO, DSI_DATA_LANE_3)) {
			DSI_ERR_MSG("DSI_CONFIG_ID_DATALANE_NO fail\r\n");
		}
		ui_lane_cnt = 4;
	}

	switch (p_mode->panel.lcd_mode) {
	case PINMUX_DSI_1_LANE_CMD_MODE_RGB565:
	case PINMUX_DSI_2_LANE_CMD_MODE_RGB565:
	case PINMUX_DSI_4_LANE_CMD_MODE_RGB565:
	case PINMUX_DSI_1_LANE_VDO_SYNC_PULSE_RGB565:
	case PINMUX_DSI_2_LANE_VDO_SYNC_PULSE_RGB565:
	case PINMUX_DSI_4_LANE_VDO_SYNC_PULSE_RGB565:
	case PINMUX_DSI_1_LANE_VDO_SYNC_EVENT_RGB565:
	case PINMUX_DSI_2_LANE_VDO_SYNC_EVENT_RGB565:
	case PINMUX_DSI_4_LANE_VDO_SYNC_EVENT_RGB565:
		ui_pixel_fmt = DSI_PIXEL_RGB_565;
		DSI_CFG_MSG(" panel is RGB565 configuration\r\n");
		break;

	case PINMUX_DSI_1_LANE_CMD_MODE_RGB666P:
	case PINMUX_DSI_2_LANE_CMD_MODE_RGB666P:
	case PINMUX_DSI_4_LANE_CMD_MODE_RGB666P:
	case PINMUX_DSI_1_LANE_VDO_SYNC_PULSE_RGB666P:
	case PINMUX_DSI_1_LANE_VDO_SYNC_EVENT_RGB666P:
	case PINMUX_DSI_2_LANE_VDO_SYNC_PULSE_RGB666P:
	case PINMUX_DSI_2_LANE_VDO_SYNC_EVENT_RGB666P:
	case PINMUX_DSI_4_LANE_VDO_SYNC_PULSE_RGB666P:
	case PINMUX_DSI_4_LANE_VDO_SYNC_EVENT_RGB666P:
		if (dsi_get_config(DSI_CONFIG_ID_CHIP_VER) == DSI_DRV_CHIPVER_A) {
			if ((p_mode->panel.ui_hsync_active_period % 16) != 0) {
				DBG_ERR("RGB666P must be 16-pixel alignment\r\n");
			}
		}
		ui_pixel_fmt = DSI_PIXEL_RGB_666_PACKETED;
		DSI_CFG_MSG(" panel is RGB666P configuration\r\n");
		break;

	case PINMUX_DSI_1_LANE_CMD_MODE_RGB666L:
	case PINMUX_DSI_2_LANE_CMD_MODE_RGB666L:
	case PINMUX_DSI_4_LANE_CMD_MODE_RGB666L:
	case PINMUX_DSI_1_LANE_VDO_SYNC_PULSE_RGB666L:
	case PINMUX_DSI_1_LANE_VDO_SYNC_EVENT_RGB666L:
	case PINMUX_DSI_2_LANE_VDO_SYNC_PULSE_RGB666L:
	case PINMUX_DSI_2_LANE_VDO_SYNC_EVENT_RGB666L:
	case PINMUX_DSI_4_LANE_VDO_SYNC_PULSE_RGB666L:
	case PINMUX_DSI_4_LANE_VDO_SYNC_EVENT_RGB666L:
		ui_pixel_fmt = DSI_PIXEL_RGB_666_LOOSELY;
		DSI_CFG_MSG(" panel is RGB666L configuration\r\n");
		break;

	case PINMUX_DSI_1_LANE_CMD_MODE_RGB888:
	case PINMUX_DSI_1_LANE_VDO_SYNC_PULSE_RGB888:
	case PINMUX_DSI_1_LANE_VDO_SYNC_EVENT_RGB888:
	case PINMUX_DSI_2_LANE_CMD_MODE_RGB888:
	case PINMUX_DSI_2_LANE_VDO_SYNC_PULSE_RGB888:
	case PINMUX_DSI_2_LANE_VDO_SYNC_EVENT_RGB888:
	case PINMUX_DSI_4_LANE_CMD_MODE_RGB888:
	case PINMUX_DSI_4_LANE_VDO_SYNC_PULSE_RGB888:
	case PINMUX_DSI_4_LANE_VDO_SYNC_EVENT_RGB888:
		ui_pixel_fmt = DSI_PIXEL_RGB_888;
		DSI_CFG_MSG(" panel is RGB888 configuration\r\n");
		break;
	default:
		DSI_CFG_MSG(" Unknow DSI pixel format mode\r\n");
		break;
	}

	if (ui_pixel_pkt_mode_sel == DSI_PIXMODE_VIDEO_MODE) {
		switch (p_mode->panel.lcd_mode) {
		case PINMUX_DSI_1_LANE_VDO_SYNC_PULSE_RGB565:
		case PINMUX_DSI_2_LANE_VDO_SYNC_PULSE_RGB565:
		case PINMUX_DSI_4_LANE_VDO_SYNC_PULSE_RGB565:
		case PINMUX_DSI_1_LANE_VDO_SYNC_PULSE_RGB666P:
		case PINMUX_DSI_2_LANE_VDO_SYNC_PULSE_RGB666P:
		case PINMUX_DSI_4_LANE_VDO_SYNC_PULSE_RGB666P:
		case PINMUX_DSI_1_LANE_VDO_SYNC_PULSE_RGB666L:
		case PINMUX_DSI_2_LANE_VDO_SYNC_PULSE_RGB666L:
		case PINMUX_DSI_4_LANE_VDO_SYNC_PULSE_RGB666L:
		case PINMUX_DSI_1_LANE_VDO_SYNC_PULSE_RGB888:
		case PINMUX_DSI_2_LANE_VDO_SYNC_PULSE_RGB888:
		case PINMUX_DSI_4_LANE_VDO_SYNC_PULSE_RGB888:
			ui_video_sync_mode = DSI_VIDEOPKT_TYPE_SYNC_PULSE;
			DSI_CFG_MSG(" panel is sync pulse configuration\r\n");
			break;

		case PINMUX_DSI_1_LANE_VDO_SYNC_EVENT_RGB565:
		case PINMUX_DSI_2_LANE_VDO_SYNC_EVENT_RGB565:
		case PINMUX_DSI_4_LANE_VDO_SYNC_EVENT_RGB565:
		case PINMUX_DSI_1_LANE_VDO_SYNC_EVENT_RGB666P:
		case PINMUX_DSI_2_LANE_VDO_SYNC_EVENT_RGB666P:
		case PINMUX_DSI_4_LANE_VDO_SYNC_EVENT_RGB666P:
		case PINMUX_DSI_1_LANE_VDO_SYNC_EVENT_RGB666L:
		case PINMUX_DSI_2_LANE_VDO_SYNC_EVENT_RGB666L:
		case PINMUX_DSI_4_LANE_VDO_SYNC_EVENT_RGB666L:
		case PINMUX_DSI_1_LANE_VDO_SYNC_EVENT_RGB888:
		case PINMUX_DSI_2_LANE_VDO_SYNC_EVENT_RGB888:
		case PINMUX_DSI_4_LANE_VDO_SYNC_EVENT_RGB888:
			ui_video_sync_mode = DSI_VIDEOPKT_TYPE_SYNC_EVENT;
			DSI_CFG_MSG(" panel is sync event configuration\r\n");
			break;
		default:
			DSI_CFG_MSG(" Unknow DSI sync mode\r\n");
			break;
		}
	}

	if (dsi_set_config(DSI_CONFIG_ID_PIXEL_FMT, ui_pixel_fmt) != E_OK) {
		DSI_ERR_MSG(" Configure pixel format fail\r\n");
	} else {
		DSI_CFG_MSG(" Configure pixel format 0x%02x success\r\n", (uint)ui_pixel_fmt);
	}

	if (ui_pixel_pkt_mode_sel == DSI_PIXMODE_COMMAND_MODE) {
		if (dsi_set_config(DSI_CONFIG_ID_BLANK_CTRL, TRUE)) {
			DSI_ERR_MSG("DSI_CONFIG_ID_BLANK_CTRL fail\r\n");
		}

		if (dsi_set_config(DSI_CONFIG_ID_INTER_PKT_LP, TRUE)) {
			DSI_ERR_MSG("DSI_CONFIG_ID_INTER_PKT_LP fail\r\n");
		}
		if (ui_pixel_fmt == DSI_PIXEL_RGB_666_PACKETED) {
			ui_hact_byte_count = (p_mode->panel.ui_hsync_active_period * 9) / 4 ;
			ui_hfp_byte_count = (p_mode->panel.ui_hsync_back_porch * 9) / 4;
			ui_hbp_byte_count = (p_mode->panel.ui_hsync_back_porch * 9) / 4;
			ui_bllp_byte_count = (p_mode->panel.ui_hsync_total_period * 9) / 4;

		} else if (ui_pixel_fmt == DSI_PIXEL_RGB_565) {
			ui_hact_byte_count = (p_mode->panel.ui_hsync_active_period) * 2;
			ui_hfp_byte_count = p_mode->panel.ui_hsync_back_porch * 2;
			ui_hbp_byte_count = p_mode->panel.ui_hsync_back_porch * 2;

			ui_bllp_byte_count = ui_hact_byte_count + ui_hfp_byte_count + ui_hbp_byte_count;
		}
		// DSI_PIXEL_RGB_666_LOOSELY & DSI_PIXEL_RGB_888
		else {
			ui_hact_byte_count = (p_mode->panel.ui_hsync_active_period) * 3;
			ui_hfp_byte_count = p_mode->panel.ui_hsync_back_porch * 3;
			ui_hbp_byte_count = p_mode->panel.ui_hsync_back_porch * 3;
			ui_bllp_byte_count = ui_hact_byte_count + ui_hfp_byte_count + ui_hbp_byte_count;
		}

		if (dsi_set_config(DSI_CONFIG_ID_HFP, ui_hfp_byte_count) != E_OK) {
			DSI_ERR_MSG(" Configure HFP as 0x%08x error\r\n", (uint)ui_hfp_byte_count);
		} else {
			DSI_CFG_MSG(" Configure HFP as %03d success\r\n", (int)ui_hfp_byte_count);
		}

		if (dsi_set_config(DSI_CONFIG_ID_HBP, ui_hbp_byte_count) != E_OK) {
			DSI_ERR_MSG(" Configure HPB as 0x%08x error\r\n", (uint)ui_hbp_byte_count);
		} else {
			DSI_CFG_MSG(" Configure HPB as %03d success\r\n", (int)ui_hbp_byte_count);
		}

		if (dsi_set_config(DSI_CONFIG_ID_HACT, ui_hact_byte_count) != E_OK) {
			DSI_ERR_MSG(" Configure HACT as %3d fail\r\n", (int)ui_hact_byte_count);
		} else {
			DSI_CFG_MSG(" Configure HACT as %03d success\r\n", (int)ui_hact_byte_count);
		}

		if (dsi_set_config(DSI_CONFIG_ID_VSA, p_mode->panel.ui_vsync_back_porch_even) != E_OK) {
			DSI_ERR_MSG(" Configure VSA as 0x%08x\r\n", (uint)p_mode->panel.ui_vsync_back_porch_even);
		}

		if (dsi_set_config(DSI_CONFIG_ID_PIXPKT_PH_DT, DATA_TYPE_LONG_WRITE) != E_OK) {
			DSI_ERR_MSG(" Configure pkt packet header data type fail\r\n");
		}

		if (dsi_set_config(DSI_CONFIG_ID_PIXPKT_PH_VC, 0) != E_OK) {
			DSI_ERR_MSG(" Configure pkt packet header vc fail\r\n");
		}

		if (dsi_set_config(DSI_CONFIG_ID_DCS_CT0, DCS_CMD_MEMORY_WRITE) != E_OK) {
			DSI_ERR_MSG(" Configure CT0 as mem write fail\r\n");
		}

		if (dsi_set_config(DSI_CONFIG_ID_DCS_CT1, DCS_CMD_MEMORY_WRITE_CONT) != E_OK) {
			DSI_ERR_MSG(" Configure CT1 as mem write cont fail\r\n");
		}

		if (dsi_set_config(DSI_CONFIG_ID_VTOTAL, p_mode->panel.ui_vsync_total_period + 10 * PORCH_ALIGN) != E_OK) {
			DSI_ERR_MSG(" Configure VTotal as %03d\r\n", (int)p_mode->panel.ui_vsync_total_period);
		} else {
			DSI_CFG_MSG(" Configure VTotal as %03d success\r\n", (int)p_mode->panel.ui_vsync_total_period);
		}

		if (dsi_set_config(DSI_CONFIG_ID_VVALID_START, p_mode->panel.ui_vsync_back_porch_even + PORCH_ALIGN) != E_OK) {
			DSI_ERR_MSG(" Configure VStart as 0x%08x error\r\n", (uint)p_mode->panel.ui_vsync_back_porch_even);
		} else {
			DSI_CFG_MSG(" Configure VStart as %03d success\r\n", (int)p_mode->panel.ui_vsync_back_porch_even);
		}

		if (dsi_set_config(DSI_CONFIG_ID_VVALID_END, (p_mode->panel.ui_vsync_active_period + p_mode->panel.ui_vsync_back_porch_even + PORCH_ALIGN) - 1) != E_OK) {
			DSI_ERR_MSG(" Configure VEnd as %03d error\r\n", (int)((p_mode->panel.ui_vsync_active_period + p_mode->panel.ui_vsync_back_porch_even + PORCH_ALIGN) - 1));
		} else {
			DSI_CFG_MSG(" Configure VEnd as %03d success\r\n", (int)((p_mode->panel.ui_vsync_active_period + p_mode->panel.ui_vsync_back_porch_even + PORCH_ALIGN) - 1));
		}
	}

	else {
		if ((p_mode->panel.lcd_mode >= PINMUX_DSI_4_LANE_VDO_SYNC_PULSE_RGB565) &&
			((p_mode->panel.lcd_mode <= PINMUX_DSI_4_LANE_VDO_SYNC_EVENT_RGB888))) {
			if (dsi_set_config(DSI_CONFIG_ID_BLANK_CTRL, TRUE)) {
				DSI_ERR_MSG("DSI_CONFIG_ID_BLANK_CTRL fail\r\n");
			}
		} else {
			if (dsi_set_config(DSI_CONFIG_ID_BLANK_CTRL, FALSE)) {
				DSI_ERR_MSG("DSI_CONFIG_ID_BLANK_CTRL fail\r\n");
			}
		}

		if (dsi_set_config(DSI_CONFIG_ID_INTER_PKT_LP, FALSE)) {
			DSI_ERR_MSG("DSI_CONFIG_ID_INTER_PKT_LP fail\r\n");
		}

		ui_vsa = p_mode->panel.ui_vsync_back_porch_odd / 2;

		if (ui_pixel_fmt == DSI_PIXEL_RGB_666_PACKETED) {
			if (ui_video_sync_mode == DSI_VIDEOPKT_TYPE_SYNC_PULSE) {
				ui_hact_byte_count = (p_mode->panel.ui_hsync_active_period * 9) / 4 ;
				ui_hfp_byte_count = (p_mode->panel.ui_hsync_back_porch * 9) / 4;
				ui_hbp_byte_count = (p_mode->panel.ui_hsync_back_porch * 9) / 4;
				ui_bllp_byte_count = ui_hact_byte_count + ui_hfp_byte_count + ui_hbp_byte_count + 12;
				if (ui_hbp_byte_count % 2 != 0) {
					ui_hsa = ui_hbp_byte_count / 2;
					ui_hbp_byte_count = ui_hbp_byte_count / 2 + 1;
				} else {
					ui_hsa = ui_hbp_byte_count / 2;
					ui_hbp_byte_count = ui_hbp_byte_count / 2;
				}
			} else {
				ui_hact_byte_count = (p_mode->panel.ui_hsync_active_period * 9) / 4 ;
				ui_hfp_byte_count = (p_mode->panel.ui_hsync_back_porch * 9) / 4;
				ui_hbp_byte_count = (p_mode->panel.ui_hsync_back_porch * 9) / 4;
				ui_bllp_byte_count = ui_hact_byte_count + ui_hfp_byte_count + ui_hbp_byte_count + 12;
			}
			if (dsi_set_config(DSI_CONFIG_ID_PIXPKT_PH_DT, DATA_TYPE_PACKET_STREAM_RGB_666_PACKED) != E_OK) {
				DSI_ERR_MSG(" Configure pixel packet header error [0x%02x]\r\n", (uint)DATA_TYPE_PACKET_STREAM_RGB_565_PACKED);
			} else {
				DSI_CFG_MSG(" Configure pixel packet header success [0x%02x]\r\n", (uint)DATA_TYPE_PACKET_STREAM_RGB_565_PACKED);
			}
		} else if (ui_pixel_fmt == DSI_PIXEL_RGB_565) {
			if (ui_video_sync_mode == DSI_VIDEOPKT_TYPE_SYNC_PULSE) {
				ui_hact_byte_count = p_mode->panel.ui_hsync_active_period * 2;
				ui_hfp_byte_count = (p_mode->panel.ui_hsync_back_porch + PORCH_ALIGN) * 2;
				ui_hbp_byte_count = (p_mode->panel.ui_hsync_back_porch + PORCH_ALIGN) * 2;

				ui_hsa = ui_hbp_byte_count / 2;
				ui_hbp_byte_count = ui_hbp_byte_count / 2;

				ui_bllp_byte_count = ui_hact_byte_count + ui_hfp_byte_count + ui_hbp_byte_count + 12;
			} else {
				ui_hact_byte_count = p_mode->panel.ui_hsync_active_period * 2;
				ui_hfp_byte_count = (p_mode->panel.ui_hsync_back_porch + PORCH_ALIGN) * 2;
				ui_hbp_byte_count = (p_mode->panel.ui_hsync_back_porch + PORCH_ALIGN) * 2;
				ui_bllp_byte_count = ui_hact_byte_count + ui_hfp_byte_count + ui_hbp_byte_count + 12;
			}
			if (dsi_set_config(DSI_CONFIG_ID_PIXPKT_PH_DT, DATA_TYPE_PACKET_STREAM_RGB_565_PACKED) != E_OK) {
				DSI_ERR_MSG(" Configure pixel packet header error [0x%02x]\r\n", (uint)DATA_TYPE_PACKET_STREAM_RGB_565_PACKED);
			} else {
				DSI_CFG_MSG(" Configure pixel packet header success [0x%02x]\r\n", (uint)DATA_TYPE_PACKET_STREAM_RGB_565_PACKED);
			}
		} else {
			UINT32 ui_hbp_hfp_sum;

			//*********************************************************************************************************
			//((Htotal + X) * DSI_CLK)/IDE_CLK = (22+HBP+HFP+HACT)/2
			//((ui_hsync_total_period + X) * DSI_CLK)/IDE_CLK * LANENUM - 22 - HACT(byteCount) = HBP+HFP
			//*********************************************************************************************************

			//DSI_VIDEOPKT_TYPE_SYNC_EVENT
			ui_hact_byte_count = p_mode->panel.ui_hsync_active_period * 3;             //HACT

			ui_hbp_hfp_sum = ((p_mode->panel.ui_hsync_total_period) * 3) - ui_hact_byte_count - 22;

			DSI_CFG_MSG("ui_hsync_total_period = %d\r\n", (int)p_mode->panel.ui_hsync_total_period * 3);
			DSI_CFG_MSG("ui_hact_byte_count= %d, ui_hbp_hfp_sum = %d\r\n", (int)ui_hact_byte_count, (int)ui_hbp_hfp_sum);

			if (ui_hbp_hfp_sum % 2) {
				DBG_ERR("ui_hbp_hfp_sum = %d MUST be even number\r\n", (int)ui_hbp_hfp_sum);
			}
			ui_hbp_byte_count = (ui_hbp_hfp_sum >> 1);
			ui_hfp_byte_count = (ui_hbp_hfp_sum >> 1);

			if (ui_hbp_byte_count % 4) {
				DBG_ERR("ui_hbp_byte_count = %d MUST be 4x number\r\n", (int)ui_hbp_byte_count);
				ui_hbp_byte_count = (ui_hbp_byte_count >> 2) << 2;
				ui_hfp_byte_count = (ui_hfp_byte_count >> 2) << 2;
			}

			ui_bllp_byte_count = ui_hbp_byte_count + ui_hfp_byte_count + ui_hact_byte_count + 22 - 10;

			if (ui_video_sync_mode == DSI_VIDEOPKT_TYPE_SYNC_PULSE) {
				ui_hsa = ui_hbp_byte_count / 2;
				ui_hbp_byte_count = ui_hbp_byte_count - ui_hsa - 10;
			}

			if (ui_pixel_fmt == DSI_PIXEL_RGB_666_LOOSELY) {
				if (dsi_set_config(DSI_CONFIG_ID_PIXPKT_PH_DT, DATA_TYPE_PACKET_STREAM_RGB_666_LOOSELY) != E_OK) {
					DSI_ERR_MSG(" Configure pixel packet header error [0x%02x]\r\n", (uint)DATA_TYPE_PACKET_STREAM_RGB_666_LOOSELY);
				} else {
					DSI_CFG_MSG(" Configure pixel packet header success [0x%02x]\r\n", (uint)DATA_TYPE_PACKET_STREAM_RGB_666_LOOSELY);
				}
			} else {
				if (dsi_set_config(DSI_CONFIG_ID_PIXPKT_PH_DT, DATA_TYPE_PACKET_STREAM_RGB_888_PACKED) != E_OK) {
					DSI_ERR_MSG(" Configure pixel packet header error [0x%02x]\r\n", (uint)DATA_TYPE_PACKET_STREAM_RGB_888_PACKED);
				} else {
					DSI_CFG_MSG(" Configure pixel packet header success [0x%02x]\r\n", (uint)DATA_TYPE_PACKET_STREAM_RGB_888_PACKED);
				}
			}
			if ((p_mode->panel.lcd_mode >= PINMUX_DSI_4_LANE_VDO_SYNC_EVENT_RGB565) &&
				((p_mode->panel.lcd_mode <= PINMUX_DSI_4_LANE_VDO_SYNC_EVENT_RGB888))) {
				{
					ui_hbp_byte_count = ui_hbp_byte_count / ui_lane_cnt;
					ui_hfp_byte_count = ui_hfp_byte_count / ui_lane_cnt;
					ui_bllp_byte_count = ui_bllp_byte_count / ui_lane_cnt;
				}
			}
		}

		if (dsi_set_config(DSI_CONFIG_ID_VTOTAL, p_mode->panel.ui_vsync_total_period) != E_OK) {
			DSI_ERR_MSG(" Configure VTotal as %03d error\r\n", (int)p_mode->panel.ui_vsync_total_period);
		} else {
			DSI_CFG_MSG(" Configure VTotal as %03d success\r\n", (int)p_mode->panel.ui_vsync_total_period);
		}

		if (dsi_set_config(DSI_CONFIG_ID_VVALID_START, p_mode->panel.ui_vsync_back_porch_even + 2) != E_OK) {
			DSI_ERR_MSG(" Configure VStart as 0x%08x error\r\n", (uint) p_mode->panel.ui_vsync_back_porch_even + 2);
		} else {
			DSI_CFG_MSG(" Configure VStart as %03d success\r\n", (int)p_mode->panel.ui_vsync_back_porch_even + 2);
		}

		if (dsi_set_config(DSI_CONFIG_ID_VVALID_END, (p_mode->panel.ui_vsync_active_period + p_mode->panel.ui_vsync_back_porch_even + 2) - 1) != E_OK) {
			DSI_ERR_MSG(" Configure VEnd as %03d error\r\n", (int)(p_mode->panel.ui_vsync_active_period + p_mode->panel.ui_vsync_back_porch_even + 2) - 1);
		} else {
			DSI_CFG_MSG(" Configure VEnd as %03d success\r\n", (int)(p_mode->panel.ui_vsync_active_period + p_mode->panel.ui_vsync_back_porch_even + 2) - 1);
		}

		if (dsi_set_config(DSI_CONFIG_ID_VDOPKT_TYPE, ui_video_sync_mode) != E_OK) {
			DSI_ERR_MSG(" Configure video sync mode [%d] fail\r\n", (int)ui_video_sync_mode);
		} else {
			DSI_CFG_MSG(" Configure video sync mode [%d] success\r\n", (int)ui_video_sync_mode);
		}
		if (ui_video_sync_mode == DSI_VIDEOPKT_TYPE_SYNC_PULSE) {
			if (dsi_set_config(DSI_CONFIG_ID_VSA, ui_vsa) != E_OK) {
				DSI_ERR_MSG(" Configure VSA as %03d fail\r\n", (int)ui_vsa);
			} else {
				DSI_CFG_MSG(" Configure VSA as %03d success\r\n", (int)ui_vsa);
			}

			if (dsi_set_config(DSI_CONFIG_ID_HSA, ui_hsa) != E_OK) {
				DSI_CFG_MSG(" Configure HSA as %3d fail\r\n", (int)ui_hsa);
			} else {
				DSI_CFG_MSG(" Configure HSA as %03d success\r\n", (int)ui_hsa);
			}
		} else {
			if (dsi_set_config(DSI_CONFIG_ID_SYNCEVT_NULL_LEN, 0x20)) {
				DSI_ERR_MSG("DSI_CONFIG_ID_SYNCEVT_NULL_LEN fail\r\n");
			}

			if (dsi_set_config(DSI_CONFIG_ID_SYNCEVT_SLICE_NO, 0)) {
				DSI_ERR_MSG("DSI_CONFIG_ID_SYNCEVT_SLICE_NO fail\r\n");
			}

		}

		if (dsi_set_config(DSI_CONFIG_ID_HBP, ui_hbp_byte_count) != E_OK) {
			DSI_ERR_MSG(" Configure HPB as 0x%08x error\r\n", (uint)ui_hbp_byte_count);
		} else {
			DSI_CFG_MSG(" Configure HPB as %03d success\r\n", (int)ui_hbp_byte_count);
		}

		if (dsi_set_config(DSI_CONFIG_ID_HFP, ui_hfp_byte_count) != E_OK) {
			DSI_ERR_MSG(" Configure HFP as 0x%08x error\r\n", (uint)ui_hfp_byte_count);
		} else {
			DSI_CFG_MSG(" Configure HFP as %03d success\r\n", (int)ui_hfp_byte_count);
		}

		if (dsi_set_config(DSI_CONFIG_ID_HACT, ui_hact_byte_count) != E_OK) {
			DSI_ERR_MSG(" Configure HACT as %3d fail\r\n", (int)ui_hact_byte_count);
		} else {
			DSI_CFG_MSG(" Configure HACT as %03d success\r\n", (int)ui_hact_byte_count);
		}
	}

	if (dsi_set_config(DSI_CONFIG_ID_IDEHVALID, p_mode->panel.ui_hsync_active_period) != E_OK) {
		DSI_ERR_MSG(" Configure IDEHVALID as %03d error\r\n", (int)(p_mode->panel.ui_hsync_active_period));
	} else {
		DSI_CFG_MSG(" Configure IDEHVALID as %03d success\r\n", (int)(p_mode->panel.ui_hsync_active_period));
	}

	if (dsi_set_config(DSI_CONFIG_ID_PIXPKT_MODE, ui_pixel_pkt_mode_sel) != E_OK) {
		DSI_ERR_MSG(" Configure pixel mode [%d] mode fail => (0:video/1:command)\r\n", (int)ui_pixel_pkt_mode_sel);
	} else {
		DSI_CFG_MSG(" Configure pixel mode [%d] mode success => (0:video/1:command)\r\n", (int)ui_pixel_pkt_mode_sel);
	}

	if (dsi_set_config(DSI_CONFIG_ID_BLLP, ui_bllp_byte_count) != E_OK) {
		DSI_ERR_MSG(" Configure BLLP as 0x%08x error\r\n", (uint)ui_bllp_byte_count);
	} else {
		DSI_CFG_MSG(" Configure BLLP as %03d success\r\n", (int)ui_bllp_byte_count);
	}

	if (dsi_set_config(DSI_CONFIG_ID_MODE, DSI_MODE_AUTO_MODE2) != E_OK) {
		DSI_ERR_MSG(" Configure auto mode 2 fail\r\n");
	}

#ifndef __KERNEL__
	p_disp_dev_control(DISPDEV_IOCTRL_GET_SRCCLK, &dev_io_ctrl);

	switch (dev_io_ctrl.SEL.GET_SRCCLK.src_clk) {
	case DISPCTRL_SRCCLK_PLL1: {
			src_pll = PLL_ID_1;
		}
		break;

	case DISPCTRL_SRCCLK_PLL4: {
			src_pll = PLL_ID_4;
		}
		break;

	case DISPCTRL_SRCCLK_PLL6: {
			src_pll = PLL_ID_6;
		}
		break;

	case DISPCTRL_SRCCLK_PLL9: {
			src_pll = PLL_ID_9;
		}
		break;

	default: {
			DBG_ERR("Error source clock %d\r\n", dev_io_ctrl.SEL.GET_SRCCLK.src_clk);
			return E_SYS;
		}

	}

	cur_freq = pll_getPLLFreq(src_pll) / 1000000;

	if (src_pll != PLL_ID_1) {
		DBG_IND("Original src_clk(%d)Mhz\r\n", (int)cur_freq);
		disp_dev_src_freq = cur_freq;
		DBG_IND("DEVDSI: Chg PLL%d to(%d)Mhz\r\n", (int)(src_pll + 1), (int)(pll_getPLLFreq(src_pll) / 1000000));
	} else {
		disp_dev_src_freq = 0;
		DBG_IND("Original src_clk already PLL1(%d)Mhz\r\n", (int)cur_freq);
	}

	pll_setPLLEn(PLL_ID_9,    TRUE);
	pll_setPLLEn(PLL_ID_13,    TRUE);
#endif

	if (b_te_on == TRUE && b_te_ext_pin == TRUE) {
#ifndef __KERNEL__
		//switch PINMUX
		UINT32 ui_reg;

		ui_reg = *(UINT32 *)0xF0010008;
		ui_reg &= ~(0x40F);
		ui_reg |= 0x409;

		*(UINT32 *)0xF0010008 = ui_reg;
#endif
	}

	dsi_set_tx_en(TRUE, TRUE);

	dispanl_debug(("^GopenIFDsi Done\r\n"));

	return E_OK;
}

/*
    Close LCD display panel.

    Call this api to close the LCD panel device.

    @param[in] p_devif Please refer to dispdevctrl.h for details.

    @return
     - @b E_OK:     LCD Close done and success.
*/
static ER dispdev_close_if_dsi(void)
{
	UINT32                  i, cmd_number, data_cnt;
	T_PANEL_CMD              *p_standby = NULL;
	DISPDEV_IOCTRL_PARAM    dev_io_ctrl;
	DSI_CMD_CTRL_PARAM      dcs_ctrl_context;
	DISPDEV_IOCTRL          p_disp_dev_control = p_ifdsi_io_control1;

	BOOL                    b_eopt = TRUE;
#ifndef __KERNEL__
	UINT32                  src_pll;
#endif
	unsigned long           flags;

	dispanl_debug(("^GcloseIFDsi START\r\n"));

	dev_io_ctrl.SEL.SET_ENABLE.b_en = FALSE;
	{
		loc_cpu(flags);
		p_disp_dev_control(DISPDEV_IOCTRL_SET_ENABLE, &dev_io_ctrl); //Disable ide
		dsi_set_tx_en(FALSE, FALSE);                              //Disable DSI
		unl_cpu(flags);
		p_disp_dev_control(DISPDEV_IOCTRL_WAIT_FRAMEEND, NULL);
		p_disp_dev_control(DISPDEV_IOCTRL_WAIT_FRAMEEND, NULL);

		dev_io_ctrl.SEL.SET_DEVICE.disp_dev_type = DISPDEV_TYPE_RGB_SERIAL; //switch to display format 0
		p_disp_dev_control(DISPDEV_IOCTRL_SET_DEVICE, &dev_io_ctrl);

	}
	dev_io_ctrl.SEL.SET_CLK_EN.b_clk_en = FALSE;
	p_disp_dev_control(DISPDEV_IOCTRL_SET_CLK_EN, &dev_io_ctrl);

	p_standby = dispdev_get_standby_cmd_dsi(&cmd_number);

	dcs_ctrl_context.ui_param_cnt = 0;

	if (p_standby != NULL) {
		if (dsi_set_config(DSI_CONFIG_ID_MODE, DSI_MODE_MANUAL_MODE) != E_OK) {
			DSI_ERR_MSG("^R Configure manual mode fail\r\n");
		}

		// Set display device into Standby or powerdown.
		for (i = 0; i < cmd_number;) {
			if (p_standby[i].ui_address == CMDDELAY_MS) {
				dispdev_platform_delay_ms(p_standby[i].ui_value);
				i++;
			} else if (p_standby[i].ui_address == CMDDELAY_US) {
				dispdev_platform_delay_us(p_standby[i].ui_value);
				i++;
			} else if (p_standby[i].ui_address == DSICMD_CMD) {
				dcs_ctrl_context.ui_param_cnt = 0;
				dcs_ctrl_context.ui_virtual_channel = 0;

				dcs_ctrl_context.ui_dcs_cmd = p_standby[i].ui_value;

				for (data_cnt = i + 1; data_cnt < cmd_number; data_cnt++) {
					if (p_standby[data_cnt].ui_address != DSICMD_DATA) {
						break;
					}
					if (p_standby[data_cnt].ui_value > 0xFF) {
						DSI_ERR_MSG("MIPI command exceed 1 bytes error 0x%08x\r\n", (uint)p_standby[data_cnt].ui_value);
					}
					dsi_cmd_param[dcs_ctrl_context.ui_param_cnt] = p_standby[data_cnt].ui_value;
					dcs_ctrl_context.ui_param_cnt++;

				}
				if (dcs_ctrl_context.ui_param_cnt == 0) {
					dcs_ctrl_context.ui_packet_type = DSI_SHORT_PACKET;
					dcs_ctrl_context.ui_data_type = DATA_TYPE_SHORT_WRITE_NO_PARAM;
					dcs_ctrl_context.ui_param = NULL;
					dsi_cmd_param[0] = 0x0;
					dsi_lp_write_cmd(DSI_DATA_LANE_0, dcs_ctrl_context.ui_dcs_cmd, dsi_cmd_param, 0, DSI_SHORT_PACKET, b_eopt);

				} else if (dcs_ctrl_context.ui_param_cnt == 1) {
					dcs_ctrl_context.ui_packet_type = DSI_SHORT_PACKET;
					dcs_ctrl_context.ui_data_type = DATA_TYPE_SHORT_WRITE_1_PARAM;
					dcs_ctrl_context.ui_param = (UINT8 *)&dsi_cmd_param;
					dsi_cmd_param[0] = 0x0;
					dsi_lp_write_cmd(DSI_DATA_LANE_0, dcs_ctrl_context.ui_dcs_cmd, dsi_cmd_param, 1, DSI_SHORT_PACKET, b_eopt);
				} else {
					dcs_ctrl_context.ui_packet_type = DSI_LONG_PACKET;
					dcs_ctrl_context.ui_data_type = DATA_TYPE_LONG_WRITE;
					dcs_ctrl_context.ui_param = (UINT8 *)&dsi_cmd_param;
					dsi_cmd_param[0] = 0x0;
					dsi_lp_write_cmd(DSI_DATA_LANE_0, dcs_ctrl_context.ui_dcs_cmd, dsi_cmd_param, dcs_ctrl_context.ui_param_cnt, DSI_LONG_PACKET, b_eopt);
				}

				i += (dcs_ctrl_context.ui_param_cnt + 1);
			} else {
				i += (dcs_ctrl_context.ui_param_cnt + 1);
			}
		}
	}

	dsi_close();

#ifndef __KERNEL__
	p_disp_dev_control(DISPDEV_IOCTRL_GET_SRCCLK, &dev_io_ctrl);

	switch (dev_io_ctrl.SEL.GET_SRCCLK.src_clk) {
	case DISPCTRL_SRCCLK_PLL1: {
			src_pll = PLL_ID_1;
		}
		break;

	case DISPCTRL_SRCCLK_PLL4: {
			src_pll = PLL_ID_4;
		}
		break;

	case DISPCTRL_SRCCLK_PLL6: {
			src_pll = PLL_ID_6;
		}
		break;

	case DISPCTRL_SRCCLK_PLL9: {
			src_pll = PLL_ID_9;
		}
		break;

	default:
		DBG_ERR("Unknow src clock = %d\r\n", (int)(dev_io_ctrl.SEL.GET_SRCCLK.src_clk));
		return E_SYS;
	}

	if (disp_dev_src_freq != 0) {
		DBG_IND("DEVDSI: Chg PLL%d from (%d)MHz to(%d)MHz\r\n", (int)(src_pll + 1), (int)(pll_getPLLFreq(src_pll) / 1000000), (int)disp_dev_src_freq);
		pll_setPLLEn(src_pll, FALSE);
		pll_setPLL(src_pll, (disp_dev_src_freq * 131072 / 12));
		pll_setPLLEn(src_pll,    TRUE);
		DBG_IND("DEVDSI: Chg PLL%d to(%d)Mhz done\r\n", (int)(src_pll + 1), (int)(pll_getPLLFreq(src_pll) / 1000000));
	}
#endif
	dispanl_debug(("^GcloseIFDsi Done\r\n"));
	return E_OK;
}

/*
    Write LCD Register

    Write LCD Register

    @param[in] p_devif   Please refer to dispdevctrl.h for details.
    @param[in] ui_addr   LCD Register Offset.
    @param[in] ui_value  Assigned LCD Register value

    @return void
*/
static void dispdev_write_lcd_reg(UINT32 ui_addr, UINT32 ui_value)
{
}

/* Issue the register request on lane 0, then request bus turnaround. */
static UINT32 dispdev_read_lcd_reg(UINT32 ui_addr)
{
	DSI_CMD_CTRL_PARAM command = {
		.ui_data_type = DATA_TYPE_SHORT_READ_NO_PARAM,
		.ui_packet_type = DSI_SHORT_PACKET,
	};
	DSI_CMD_RW_CTRL_PARAM request = {
		.ui_cmd_no = 1,
		.b_bta_en = TRUE,
		.b_bta_only = TRUE,
		.ui_sram_ofs = 0x80,
		.p_dsi_cmd_ctx = &command,
	};

	dsi_cmd_param[0] = 0;
	dsi_lp_read_cmd(DSI_DATA_LANE_0, ui_addr, dsi_cmd_param, 0, DSI_SHORT_PACKET, TRUE);
	dsi_set_hs_dcs_command(&request);
	return 0;
}

/*
    PreGet LCD size

    PreGet LCD size

    @param[in] p_devif   Please refer to dispdevctrl.h for details.
    @param[in] ui_addr   LCD Register Offset.
    @param[in] ui_value  Assigned LCD Register value

    @return void
*/
static ER dispdev_get_lcd_dsi_size(DISPDEV_GET_PRESIZE *t_size)
{
	T_LCD_PARAM              *p_mode      = NULL;
	T_LCD_PARAM              *p_config_mode = NULL;
#ifndef __KERNEL__
	PINMUX_LCDINIT          lcd_mode;
#endif
	UINT32                  mode_number;
	PINMUX_FUNC_ID          pin_func_id;
	DISPDEV_IOCTRL          p_disp_dev_control = p_ifdsi_io_control1;

	dispanl_debug(("^GgetLcdSize START\r\n"));

	if (p_disp_dev_control == NULL) {
		return E_PAR;
	}

	t_size->ui_buf_width = 0;
	t_size->ui_buf_height = 0;
	t_size->ui_win_width = 0;
	t_size->ui_win_height = 0;

	pin_func_id = PINMUX_FUNC_ID_LCD;
#ifndef __KERNEL__
	lcd_mode = pinmux_get_dispmode(pin_func_id);
#endif
	p_config_mode = dispdev_get_config_mode_dsi(&mode_number);
	if (p_config_mode != NULL) {
		p_mode = (T_LCD_PARAM *)&p_config_mode[0];
	}
	if (p_mode == NULL) {
#ifndef __KERNEL__
		DBG_ERR("lcd_mode=%d not support\r\n", lcd_mode);
#endif
		return E_NOSPT;
	}

	t_size->ui_buf_width = p_mode->panel.ui_buffer_width;
	t_size->ui_buf_height = p_mode->panel.ui_buffer_height;
	t_size->ui_win_width = p_mode->panel.ui_window_width;
	t_size->ui_win_height = p_mode->panel.ui_window_height;

	return E_OK;
}

/*
    Set TV Display Device IOCTRL function pointer
*/
static void dispdev_set_if_dsi_ioctrl(FP p_io_ctrl_func)
{
	p_ifdsi_io_control1 = (DISPDEV_IOCTRL)p_io_ctrl_func;
}

/*
    Set LCD rotation
*/
static ER dispdev_set_device_rotate(DISPDEV_LCD_ROTATE rot)
{
	return E_NOSPT;
}

/**
    Get LCD 1 Device Object

    Get LCD 1 Device Object. This Object is used to control the LCD Device.

    @return The pointer of LCD Display Device object.
*/
PDISPDEV_OBJ dispdev_get_lcd1_dev_obj(void)
{
	return &disp_dev_ifdsi_obj_lcd1;
}

DISPDEV_IOCTRL dispdev_get_lcd1_dev_io_ctrl(void)
{
	return p_ifdsi_io_control1;
}
