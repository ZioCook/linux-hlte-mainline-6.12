// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm WCD9320 (Taiko) SLIMbus audio codec driver for mainline Linux 6.12
 * Based on downstream MSM8974 WCD9320 register definitions and mainline WCD9335
 * ASoC/SLIMbus conventions.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/workqueue.h>
#include <linux/gpio/consumer.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/slimbus.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/tlv.h>

#include "wcd9320.h"

#define WCD9320_RATES_MASK (SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | \
			    SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_48000 | \
			    SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_192000)
#define WCD9320_FORMATS_S16_S24_LE (SNDRV_PCM_FMTBIT_S16_LE | \
				    SNDRV_PCM_FMTBIT_S24_LE)

#define WCD9320_MCLK_CLK_9P6MHZ		9600000
#define WCD9320_MCLK_CLK_12P288MHZ	12288000

#define SLAVE_PORT_WATER_MARK_12BYTES	2
#define SLAVE_PORT_WATER_MARK_SHIFT	1
#define SLAVE_PORT_ENABLE		1
#define WCD9320_SLIM_WATER_MARK_VAL \
	((SLAVE_PORT_WATER_MARK_12BYTES << SLAVE_PORT_WATER_MARK_SHIFT) | \
	 SLAVE_PORT_ENABLE)

#define WCD9320_NUM_INTERPOLATORS	7
#define WCD9320_NUM_DECIMATORS		10
#define WCD9320_SLIM_CH_START		128
#define WCD9320_MAX_REGISTER		0x3FF

enum {
	COMPANDER_0 = 0,
	COMPANDER_1,
	COMPANDER_2,
	COMPANDER_MAX,
};

struct wcd9320_slim_ch {
	u32 ch_num;
	u16 port;
	u16 shift;
	struct list_head list;
};

struct wcd9320_dai_data {
	struct list_head slim_ch_list;
	struct slim_stream_config sconfig;
	struct slim_stream_runtime *sruntime;
	bool slim_started;
	bool hw_rx_clk;
	u32 active_port_mask;
};

struct wcd9320_reg_mask_val {
	u16 reg;
	u8 mask;
	u8 val;
};

struct wcd9320_priv {
	struct device *dev;
	struct slim_device *slim;
	struct slim_device *slim_ifc;
	struct regmap *regmap;
	struct regmap *if_regmap;
	struct snd_soc_component *component;

	struct clk *mclk;
	u32 mclk_rate;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *mainmic_bias_gpio;
	struct gpio_desc *earmic_bias_gpio;
	bool ear_active;
	int hph_active;
	struct regulator_bulk_data supplies[7];
	struct regulator *spkdrv_reg;

	struct mutex clk_lock;
	int clk_users;
	int bg_users;
	int rx_bias_users;
	int adc_users;
	int buck_users;
	int ncp_users;

	u8 chip_version;
	bool is_v1;
	int comp_enabled[COMPANDER_MAX];

	struct wcd9320_slim_ch rx_chs[TAIKO_RX_MAX];
	struct wcd9320_slim_ch tx_chs[TAIKO_TX_MAX];
	u32 num_rx_port;
	u32 num_tx_port;

	struct wcd9320_dai_data dai[WCD9320_NUM_DAIS];
	struct delayed_work tx_diag_work;
	struct slim_stream_runtime *wire_tx_rt;
	struct slim_stream_runtime *wire_rx_rt;
	bool wire_started;
	bool hw_tx_clk;
};

static const char * const wcd9320_supply_names[] = {
	"vdd-buck",
	"vdd-tx-h",
	"vdd-rx-h",
	"vddpx-1",
	"vdd-a-1p2v",
	"vddcx-1",
	"vddcx-2",
};

static const struct wcd9320_slim_ch wcd9320_rx_chs_init[TAIKO_RX_MAX] = {
	{ .port = TAIKO_RX_PORT_START_NUMBER + 0,  .shift = 0 },
	{ .port = TAIKO_RX_PORT_START_NUMBER + 1,  .shift = 1 },
	{ .port = TAIKO_RX_PORT_START_NUMBER + 2,  .shift = 2 },
	{ .port = TAIKO_RX_PORT_START_NUMBER + 3,  .shift = 3 },
	{ .port = TAIKO_RX_PORT_START_NUMBER + 4,  .shift = 4 },
	{ .port = TAIKO_RX_PORT_START_NUMBER + 5,  .shift = 5 },
	{ .port = TAIKO_RX_PORT_START_NUMBER + 6,  .shift = 6 },
	{ .port = TAIKO_RX_PORT_START_NUMBER + 7,  .shift = 7 },
	{ .port = TAIKO_RX_PORT_START_NUMBER + 8,  .shift = 8 },
	{ .port = TAIKO_RX_PORT_START_NUMBER + 9,  .shift = 9 },
	{ .port = TAIKO_RX_PORT_START_NUMBER + 10, .shift = 10 },
	{ .port = TAIKO_RX_PORT_START_NUMBER + 11, .shift = 11 },
	{ .port = TAIKO_RX_PORT_START_NUMBER + 12, .shift = 12 },
};

static const struct wcd9320_slim_ch wcd9320_tx_chs_init[TAIKO_TX_MAX] = {
	{ .port = 0,  .shift = 0 },  { .port = 1,  .shift = 1 },
	{ .port = 2,  .shift = 2 },  { .port = 3,  .shift = 3 },
	{ .port = 4,  .shift = 4 },  { .port = 5,  .shift = 5 },
	{ .port = 6,  .shift = 6 },  { .port = 7,  .shift = 7 },
	{ .port = 8,  .shift = 8 },  { .port = 9,  .shift = 9 },
	{ .port = 10, .shift = 10 }, { .port = 11, .shift = 11 },
	{ .port = 12, .shift = 12 }, { .port = 13, .shift = 13 },
	{ .port = 14, .shift = 14 }, { .port = 15, .shift = 15 },
};

static int wcd9320_slim_reg_read(void *context, unsigned int reg, unsigned int *val)
{
	struct slim_device *sdev = context;
	u8 v = 0;
	int ret;

	ret = slim_read(sdev, WCD9320_SLIM_REG_OFFSET + reg, 1, &v);
	if (ret < 0)
		return ret;
	*val = v;
	return 0;
}

static int wcd9320_slim_reg_write(void *context, unsigned int reg, unsigned int val)
{
	struct slim_device *sdev = context;
	u8 v = val & 0xff;

	return slim_write(sdev, WCD9320_SLIM_REG_OFFSET + reg, 1, &v);
}

static const struct regmap_config wcd9320_regmap_config = {
	.name = "wcd9320-pgd",
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = WCD9320_MAX_REGISTER,
	.reg_read = wcd9320_slim_reg_read,
	.reg_write = wcd9320_slim_reg_write,
	.cache_type = REGCACHE_NONE,
};

static const struct regmap_config wcd9320_ifc_regmap_config = {
	.name = "wcd9320-ifd",
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = WCD9320_MAX_REGISTER,
	.reg_read = wcd9320_slim_reg_read,
	.reg_write = wcd9320_slim_reg_write,
	.cache_type = REGCACHE_NONE,
};

static const struct wcd9320_reg_mask_val wcd9320_defaults[] = {
	{ TAIKO_A_CHIP_CTL, 0xFF, 0x02 },
	{ TAIKO_A_CDC_CLK_POWER_CTL, 0xFF, 0x03 },
	{ TAIKO_A_RX_EAR_CMBUFF, 0xFF, 0x05 },
	{ TAIKO_A_CDC_RX1_B5_CTL, 0xFF, 0x78 },
	{ TAIKO_A_CDC_RX2_B5_CTL, 0xFF, 0x78 },
	{ TAIKO_A_CDC_RX3_B5_CTL, 0xFF, 0x78 },
	{ TAIKO_A_CDC_RX4_B5_CTL, 0xFF, 0x78 },
	{ TAIKO_A_CDC_RX5_B5_CTL, 0xFF, 0x78 },
	{ TAIKO_A_CDC_RX6_B5_CTL, 0xFF, 0x78 },
	{ TAIKO_A_CDC_RX7_B5_CTL, 0xFF, 0x78 },
	{ TAIKO_A_CDC_RX1_B6_CTL, 0xFF, 0xA0 },
	{ TAIKO_A_CDC_RX2_B6_CTL, 0xFF, 0xA0 },
	{ TAIKO_A_CDC_RX3_B6_CTL, 0xFF, 0x80 },
	{ TAIKO_A_CDC_RX4_B6_CTL, 0xFF, 0x80 },
	{ TAIKO_A_CDC_RX5_B6_CTL, 0xFF, 0x80 },
	{ TAIKO_A_CDC_RX6_B6_CTL, 0xFF, 0x80 },
	{ TAIKO_A_CDC_RX7_B6_CTL, 0xFF, 0x80 },
	{ TAIKO_A_CDC_CLK_OTHR_RESET_B1_CTL, 0xFF, 0x00 },
	{ TAIKO_A_CDC_CLK_OTHR_CTL, 0xFF, 0x00 },
	{ WCD9XXX_A_BUCK_CTRL_CCL_4, 0xFF, 0x51 },
	{ WCD9XXX_A_BUCK_CTRL_CCL_1, 0xFF, 0x5B },
};

static const struct wcd9320_reg_mask_val wcd9320_v2_defaults[] = {
	{ TAIKO_A_CDC_TX_1_GAIN, 0xFF, 0x02 },
	{ TAIKO_A_CDC_TX_2_GAIN, 0xFF, 0x02 },
	{ TAIKO_A_CDC_TX_1_2_ADC_IB, 0xFF, 0x44 },
	{ TAIKO_A_CDC_TX_3_GAIN, 0xFF, 0x02 },
	{ TAIKO_A_CDC_TX_4_GAIN, 0xFF, 0x02 },
	{ TAIKO_A_CDC_TX_3_4_ADC_IB, 0xFF, 0x44 },
	{ TAIKO_A_CDC_TX_5_GAIN, 0xFF, 0x02 },
	{ TAIKO_A_CDC_TX_6_GAIN, 0xFF, 0x02 },
	{ TAIKO_A_CDC_TX_5_6_ADC_IB, 0xFF, 0x44 },
	{ WCD9XXX_A_BUCK_MODE_3, 0xFF, 0xCE },
	{ WCD9XXX_A_BUCK_CTRL_VCL_1, 0xFF, 0x08 },
	{ TAIKO_A_NCP_DTEST, 0xFF, 0x10 },
	{ TAIKO_A_RX_HPH_CHOP_CTL, 0xFF, 0xA4 },
	{ TAIKO_A_RX_HPH_BIAS_PA, 0xFF, 0x7A },
	{ TAIKO_A_RX_HPH_OCP_CTL, 0xFF, 0x6B },
	{ TAIKO_A_RX_HPH_CNP_WG_CTL, 0xFF, 0xDA },
	{ TAIKO_A_RX_HPH_CNP_WG_TIME, 0xFF, 0x15 },
	{ TAIKO_A_RX_EAR_BIAS_PA, 0xFF, 0x76 },
	{ TAIKO_A_RX_EAR_CNP, 0xFF, 0xC0 },
	{ TAIKO_A_RX_LINE_BIAS_PA, 0xFF, 0x7A },
	{ TAIKO_A_SPKR_DRV_OCP_CTL, 0xFF, 0x97 },
	{ TAIKO_A_SPKR_DRV_CLIP_DET, 0xFF, 0x01 },
	{ TAIKO_A_SPKR_DRV_IEC, 0xFF, 0x00 },
	{ TAIKO_A_CDC_TX1_MUX_CTL, 0xFF, 0x48 },
	{ TAIKO_A_CDC_TX2_MUX_CTL, 0xFF, 0x48 },
	{ TAIKO_A_CDC_TX3_MUX_CTL, 0xFF, 0x48 },
	{ TAIKO_A_CDC_TX4_MUX_CTL, 0xFF, 0x48 },
	{ TAIKO_A_CDC_TX5_MUX_CTL, 0xFF, 0x48 },
	{ TAIKO_A_CDC_TX6_MUX_CTL, 0xFF, 0x48 },
	{ TAIKO_A_CDC_RX1_B4_CTL, 0xFF, 0x08 },
	{ TAIKO_A_CDC_RX2_B4_CTL, 0xFF, 0x08 },
	{ TAIKO_A_CDC_RX3_B4_CTL, 0xFF, 0x08 },
	{ TAIKO_A_CDC_RX4_B4_CTL, 0xFF, 0x08 },
	{ TAIKO_A_CDC_RX5_B4_CTL, 0xFF, 0x08 },
	{ TAIKO_A_CDC_RX6_B4_CTL, 0xFF, 0x08 },
	{ TAIKO_A_CDC_RX7_B4_CTL, 0xFF, 0x08 },
};

static const struct wcd9320_reg_mask_val wcd9320_init_vals[] = {
	{ TAIKO_A_RX_HPH_OCP_CTL, 0xE1, 0x61 },
	{ TAIKO_A_RX_COM_OCP_COUNT, 0xFF, 0xFF },
	{ TAIKO_A_RX_HPH_L_TEST, 0x01, 0x01 },
	{ TAIKO_A_RX_HPH_R_TEST, 0x01, 0x01 },
	{ TAIKO_A_RX_HPH_CNP_WG_CTL, 0xFF, 0xDB },
	{ TAIKO_A_RX_HPH_CNP_WG_TIME, 0xFF, 0x58 },
	{ TAIKO_A_RX_HPH_BIAS_WG_OCP, 0xFF, 0x1A },
	{ TAIKO_A_RX_HPH_CHOP_CTL, 0xFF, 0x24 },
	{ TAIKO_A_RX_HPH_L_GAIN, 0x20, 0x20 },
	{ TAIKO_A_RX_HPH_R_GAIN, 0x20, 0x20 },
	{ TAIKO_A_RX_LINE_1_GAIN, 0x20, 0x20 },
	{ TAIKO_A_RX_LINE_2_GAIN, 0x20, 0x20 },
	{ TAIKO_A_RX_LINE_3_GAIN, 0x20, 0x20 },
	{ TAIKO_A_RX_LINE_4_GAIN, 0x20, 0x20 },
	{ TAIKO_A_SPKR_DRV_GAIN, 0x04, 0x04 },
	{ TAIKO_A_SPKR_DRV_EN, 0xFF, 0x6F },
	/* 16-bit SLIMbus TX word length for TX1..TX10 */
	{ TAIKO_A_CDC_CONN_TX_SB_B1_CTL, 0x30, 0x20 },
	{ TAIKO_A_CDC_CONN_TX_SB_B2_CTL, 0x30, 0x20 },
	{ TAIKO_A_CDC_CONN_TX_SB_B3_CTL, 0x30, 0x20 },
	{ TAIKO_A_CDC_CONN_TX_SB_B4_CTL, 0x30, 0x20 },
	{ TAIKO_A_CDC_CONN_TX_SB_B5_CTL, 0x30, 0x20 },
	{ TAIKO_A_CDC_CONN_TX_SB_B6_CTL, 0x30, 0x20 },
	{ TAIKO_A_CDC_CONN_TX_SB_B7_CTL, 0x60, 0x40 },
	{ TAIKO_A_CDC_CONN_TX_SB_B8_CTL, 0x60, 0x40 },
	{ TAIKO_A_CDC_CONN_TX_SB_B9_CTL, 0x60, 0x40 },
	{ TAIKO_A_CDC_CONN_TX_SB_B10_CTL, 0x60, 0x40 },
	/* HPF enable for TX */
	{ TAIKO_A_CDC_TX1_MUX_CTL, 0x08, 0x00 },
	{ TAIKO_A_CDC_TX2_MUX_CTL, 0x08, 0x00 },
	{ TAIKO_A_CDC_TX3_MUX_CTL, 0x08, 0x00 },
	{ TAIKO_A_CDC_TX4_MUX_CTL, 0x08, 0x00 },
	{ TAIKO_A_CDC_TX5_MUX_CTL, 0x08, 0x00 },
	{ TAIKO_A_CDC_TX6_MUX_CTL, 0x08, 0x00 },
	/* Compander zones */
	{ TAIKO_A_CDC_COMP0_B4_CTL, 0x3F, 0x37 },
	{ TAIKO_A_CDC_COMP1_B4_CTL, 0x3F, 0x37 },
	{ TAIKO_A_CDC_COMP2_B4_CTL, 0x3F, 0x37 },
	{ TAIKO_A_CDC_COMP0_B5_CTL, 0x7F, 0x7F },
	{ TAIKO_A_CDC_COMP1_B5_CTL, 0x7F, 0x7F },
	{ TAIKO_A_CDC_COMP2_B5_CTL, 0x7F, 0x7F },
	{ TAIKO_A_NCP_CLK, 0xFF, 0xFC },
	{ TAIKO_A_BIAS_CURR_CTL_2, 0xFF, 0x04 },
	{ TAIKO_A_CDC_CLK_POWER_CTL, 0xFF, 0x03 },
	{ TAIKO_A_CDC_MAD_AUDIO_CTL_2, 0xFF, 0x03 },
	{ TAIKO_A_CDC_CONN_MAD, 0x0F, 0x08 },
	{ TAIKO_A_CDC_TX7_MUX_CTL, 0x08, 0x00 },
	{ TAIKO_A_CDC_TX8_MUX_CTL, 0x08, 0x00 },
	{ TAIKO_A_CDC_TX9_MUX_CTL, 0x08, 0x00 },
	{ TAIKO_A_CDC_TX10_MUX_CTL, 0x08, 0x00 },
};

static unsigned int use_rcosc;
module_param(use_rcosc, uint, 0644);
static unsigned int tx_test_mode;
module_param(tx_test_mode, uint, 0644);
static unsigned int wire_lb;
module_param(wire_lb, uint, 0644);
static unsigned int clsh_static = 0;
module_param(clsh_static, uint, 0644);

static void wcd9320_enable_bg_clk(struct wcd9320_priv *wcd, bool enable)
{
	struct regmap *rm = wcd->regmap;

	mutex_lock(&wcd->clk_lock);
	if (enable) {
		if (++wcd->bg_users == 1) {
			regmap_update_bits(rm, WCD9XXX_A_BIAS_CENTRAL_BG_CTL,
					   0x80, 0x80);
			regmap_update_bits(rm, WCD9XXX_A_BIAS_CENTRAL_BG_CTL,
					   0x04, 0x04);
			regmap_update_bits(rm, WCD9XXX_A_BIAS_CENTRAL_BG_CTL,
					   0x01, 0x01);
			usleep_range(1000, 1200);
			regmap_update_bits(rm, WCD9XXX_A_BIAS_CENTRAL_BG_CTL,
					   0x80, 0x00);
		}
		if (++wcd->clk_users == 1) {
			if (use_rcosc) {
				regmap_update_bits(rm, TAIKO_A_CHIP_CTL, 0x07, 0x03);
				regmap_write(rm, WCD9XXX_A_CLK_BUFF_EN2, 0x02);
				regmap_update_bits(rm, WCD9XXX_A_RC_OSC_FREQ, 0x10, 0x00);
				regmap_write(rm, WCD9XXX_A_BIAS_OSC_BG_CTL, 0x17);
				usleep_range(50, 100);
				regmap_update_bits(rm, WCD9XXX_A_RC_OSC_FREQ, 0x80, 0x80);
				regmap_update_bits(rm, WCD9XXX_A_RC_OSC_TEST, 0x80, 0x80);
				usleep_range(20, 50);
				regmap_update_bits(rm, WCD9XXX_A_RC_OSC_TEST, 0x80, 0x00);
				usleep_range(10000, 12000);
				regmap_update_bits(rm, WCD9XXX_A_CLK_BUFF_EN1, 0x08, 0x08);
			} else {
				if (wcd->mclk)
					clk_prepare_enable(wcd->mclk);
				regmap_update_bits(rm, TAIKO_A_CHIP_CTL, 0x07, 0x03);
				regmap_update_bits(rm, WCD9XXX_A_CLK_BUFF_EN1, 0x08, 0x00);
				regmap_update_bits(rm, WCD9XXX_A_CLK_BUFF_EN1, 0x0C, 0x04);
			}
			regmap_update_bits(rm, WCD9XXX_A_CLK_BUFF_EN1, 0x01, 0x01);
			usleep_range(1000, 1200);
			regmap_update_bits(rm, WCD9XXX_A_CLK_BUFF_EN2, 0x02, 0x00);
			regmap_update_bits(rm, WCD9XXX_A_CLK_BUFF_EN2, 0x04, 0x04);
			regmap_update_bits(rm, WCD9XXX_A_CDC_CLK_MCLK_CTL,
					   0x01, 0x01);
			regmap_write(rm, TAIKO_A_CDC_CLK_POWER_CTL, 0x03);
			usleep_range(50, 100);
			{
				unsigned int v314 = 0, v311 = 0;
				regmap_read(rm, TAIKO_A_CDC_CLK_POWER_CTL, &v314);
				regmap_read(rm, WCD9XXX_A_CDC_CLK_MCLK_CTL, &v311);
			}
		}
	} else {
		if (wcd->clk_users > 0 && --wcd->clk_users == 0) {
			if (!wcd->ncp_users)
				regmap_update_bits(rm, WCD9XXX_A_NCP_EN, 0x01, 0x00);
			if (!wcd->buck_users)
				regmap_update_bits(rm, WCD9XXX_A_BUCK_MODE_1, 0x80, 0x00);
			if (!wcd->rx_bias_users)
				regmap_update_bits(rm, WCD9XXX_A_RX_COM_BIAS, 0x80, 0x00);
			regmap_update_bits(rm, TAIKO_A_LDO_H_MODE_1, 0x80, 0x00);
			regmap_update_bits(rm, TAIKO_A_CDC_CLK_RX_B2_CTL, 0x10, 0x00);
			regmap_update_bits(rm, WCD9XXX_A_CDC_CLK_OTHR_CTL, 0x04, 0x00);
			regmap_update_bits(rm, WCD9XXX_A_CLK_BUFF_EN2, 0x04, 0x00);
			usleep_range(50, 100);
			regmap_update_bits(rm, WCD9XXX_A_CLK_BUFF_EN2, 0x02, 0x02);
			regmap_update_bits(rm, WCD9XXX_A_CLK_BUFF_EN1, 0x05, 0x00);
			usleep_range(50, 100);
			if (!use_rcosc && wcd->mclk)
				clk_disable_unprepare(wcd->mclk);
		}
		if (wcd->bg_users > 0 && --wcd->bg_users == 0) {
			regmap_update_bits(rm, WCD9XXX_A_BIAS_CENTRAL_BG_CTL,
					   0x03, 0x00);
			usleep_range(100, 150);
		}
	}
	mutex_unlock(&wcd->clk_lock);
}

static void wcd9320_cfg_clsh_params(struct regmap *rm)
{
	static const u8 k_hph[] = { 0x11, 0x02, 0x9B, 0x02, 0x15, 0x01, 0x1C, 0x01 };
	static const u8 k_ear[] = { 0x1B, 0x00, 0x2D, 0x00, 0x36, 0x00, 0x37, 0x00 };
	int i;

	/* Common Class-H parameters (from 3.4 wcd9xxx_cfg_clsh_param_common) */
	regmap_update_bits(rm, WCD9XXX_A_CDC_CLSH_BUCK_NCP_VARS, 0x1F, 0x04);
	regmap_write(rm, WCD9XXX_A_CDC_CLSH_B2_CTL, 0x35);
	regmap_write(rm, WCD9XXX_A_CDC_CLSH_B3_CTL, 0x3B);

	/* HPH parameters (16 ohm load) */
	regmap_update_bits(rm, WCD9XXX_A_CDC_CLSH_V_PA_HD_HPH, 0x3F, 0x0D);
	regmap_update_bits(rm, WCD9XXX_A_CDC_CLSH_V_PA_MIN_HPH, 0x3F, 0x1D);
	regmap_update_bits(rm, WCD9XXX_A_CDC_CLSH_IDLE_HPH_THSD, 0x3F, 0x04);
	regmap_update_bits(rm, WCD9XXX_A_CDC_CLSH_FCLKONLY_HPH_THSD, 0x1F, 0x0C);
	regmap_write(rm, WCD9XXX_A_CDC_CLSH_I_PA_FACT_HPH_L, 0x46);
	regmap_write(rm, WCD9XXX_A_CDC_CLSH_I_PA_FACT_HPH_U, 0x04);
	regmap_write(rm, WCD9XXX_A_CDC_CLSH_K_ADDR, 0x00);
	for (i = 0; i < ARRAY_SIZE(k_hph); i++)
		regmap_write(rm, WCD9XXX_A_CDC_CLSH_K_DATA, k_hph[i]);

	/* EAR parameters (10.7 ohm load) */
	regmap_update_bits(rm, WCD9XXX_A_CDC_CLSH_V_PA_HD_EAR, 0x3F, 0x0D);
	regmap_update_bits(rm, WCD9XXX_A_CDC_CLSH_V_PA_MIN_EAR, 0x3F, 0x3A);
	regmap_update_bits(rm, WCD9XXX_A_CDC_CLSH_IDLE_EAR_THSD, 0x3F, 0x26);
	regmap_update_bits(rm, WCD9XXX_A_CDC_CLSH_FCLKONLY_EAR_THSD, 0x3F, 0x2C);
	regmap_write(rm, WCD9XXX_A_CDC_CLSH_I_PA_FACT_EAR_L, 0xA9);
	regmap_write(rm, WCD9XXX_A_CDC_CLSH_I_PA_FACT_EAR_U, 0x07);
	regmap_write(rm, WCD9XXX_A_CDC_CLSH_K_ADDR, 0x08);
	for (i = 0; i < ARRAY_SIZE(k_ear); i++)
		regmap_write(rm, WCD9XXX_A_CDC_CLSH_K_DATA, k_ear[i]);

	/* Clear bit 7 (EAR) & bit 6 (HPH), set bit 5 (common) + bit 1 (ANC delay) + bit 0 (CLSH EN) */
	regmap_update_bits(rm, TAIKO_A_CDC_CLSH_B1_CTL, 0xE3, 0x23);
}

static void wcd9320_buck_ncp_ctrl(struct wcd9320_priv *wcd, bool enable)
{
	struct regmap *rm = wcd->regmap;

	if (enable) {
		if (++wcd->buck_users == 1) {
			regmap_update_bits(rm, WCD9XXX_A_BUCK_MODE_1, 0x80, 0x80);
			regmap_update_bits(rm, WCD9XXX_A_BUCK_MODE_5, 0x02, 0x02);
			regmap_write(rm, WCD9XXX_A_BUCK_MODE_4, 0xFF);
			regmap_update_bits(rm, WCD9XXX_A_BUCK_MODE_1, 0x04, 0x04);
			regmap_update_bits(rm, WCD9XXX_A_BUCK_MODE_3, 0x0C, 0x00);
			wcd9320_cfg_clsh_params(rm);
			regmap_update_bits(rm, TAIKO_A_CDC_CLK_OTHR_CTL, 0x01, 0x01);
			usleep_range(50, 80);
		}
		if (++wcd->ncp_users == 1) {
			regmap_update_bits(rm, WCD9XXX_A_NCP_STATIC, 0x3F, 0x28);
			regmap_update_bits(rm, WCD9XXX_A_NCP_EN, 0x01, 0x01);
			usleep_range(1000, 1200);
		}
	} else {
		if (wcd->ncp_users > 0 && --wcd->ncp_users == 0)
			regmap_update_bits(rm, WCD9XXX_A_NCP_EN, 0x01, 0x00);
		if (wcd->buck_users > 0 && --wcd->buck_users == 0) {
			regmap_write(rm, TAIKO_A_CDC_CLSH_B1_CTL, 0x00);
			regmap_update_bits(rm, TAIKO_A_CDC_CLK_OTHR_CTL, 0x01, 0x00);
			regmap_update_bits(rm, WCD9XXX_A_BUCK_MODE_3, 0x0C, 0x0C);
			regmap_update_bits(rm, WCD9XXX_A_BUCK_MODE_5, 0x02, 0x00);
			regmap_update_bits(rm, WCD9XXX_A_BUCK_MODE_1, 0x80, 0x00);
		}
	}
}

static void wcd9320_clsh_post_pa(struct wcd9320_priv *wcd)
{
	struct regmap *rm = wcd->regmap;

	if (clsh_static || (wcd->ear_active && wcd->hph_active > 0)) {
		regmap_write(rm, WCD9XXX_A_BUCK_MODE_5, 0x03);
		regmap_write(rm, WCD9XXX_A_BUCK_MODE_4, 0xFF);
		regmap_update_bits(rm, WCD9XXX_A_BUCK_MODE_3, 0x08, 0x00);
		regmap_write(rm, WCD9XXX_A_NCP_STATIC, 0x38);
		return;
	}

	regmap_update_bits(rm, WCD9XXX_A_BUCK_MODE_5, 0x02, 0x00);
	regmap_update_bits(rm, WCD9XXX_A_NCP_STATIC, 0x20, 0x00);
	regmap_update_bits(rm, WCD9XXX_A_BUCK_MODE_3, 0x0C, 0x0C);
}

/* TLV definitions */
static const DECLARE_TLV_DB_SCALE(digital_gain, -8400, 100, -8400);
static const DECLARE_TLV_DB_SCALE(line_gain, 0, -150, 0);
static const DECLARE_TLV_DB_SCALE(analog_gain, 0, 150, 0);

static const char * const rx_mix1_text[] = {
	"ZERO", "SRC1", "SRC2", "IIR1", "IIR2",
	"RX1", "RX2", "RX3", "RX4", "RX5", "RX6", "RX7"
};

static const char * const rx_mix2_text[] = {
	"ZERO", "SRC1", "SRC2", "IIR1", "IIR2"
};

static const char * const class_h_dsm_text[] = {
	"ZERO", "DSM_HPHL_RX1", "DSM_SPKR_RX7"
};

static const char * const dec4_mux_text[] = { "ZERO", "DMIC4", "ADC3" };
static const char * const dec5_mux_text[] = { "ZERO", "DMIC5", "ADC2" };
static const char * const dec6_mux_text[] = { "ZERO", "DMIC6", "ADC1" };

static const char * const sb_tx_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC1", "DEC2", "DEC3", "DEC4", "DEC5", "DEC6"
};

static const char * const sb_tx1_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7", "DEC1"
};

static const char * const sb_tx4_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7", "DEC4"
};

static const char * const sb_tx5_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7", "DEC5"
};

static const char * const sb_tx6_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7", "DEC6"
};

static const char * const sb_tx7_to_tx10_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC1", "DEC2", "DEC3", "DEC4", "DEC5", "DEC6", "DEC7", "DEC8",
	"DEC9", "DEC10"
};

static const char * const ear_pa_gain_text[] = {
	"POS_6_DB", "POS_4P5_DB", "POS_3_DB", "POS_1P5_DB",
	"POS_0_DB", "NEG_2P5_DB", "UNDEFINED", "NEG_12_DB"
};

static const struct soc_enum class_h_dsm_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_CLSH_CTL, 4, 3, class_h_dsm_text);
static const struct soc_enum ear_pa_gain_enum =
	SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(ear_pa_gain_text), ear_pa_gain_text);

static const struct soc_enum rx1_mix1_inp1_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX1_B1_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx1_mix1_inp2_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX1_B1_CTL, 4, 12, rx_mix1_text);
static const struct soc_enum rx1_mix1_inp3_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX1_B2_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx2_mix1_inp1_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX2_B1_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx2_mix1_inp2_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX2_B1_CTL, 4, 12, rx_mix1_text);
static const struct soc_enum rx3_mix1_inp1_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX3_B1_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx3_mix1_inp2_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX3_B1_CTL, 4, 12, rx_mix1_text);
static const struct soc_enum rx4_mix1_inp1_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX4_B1_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx4_mix1_inp2_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX4_B1_CTL, 4, 12, rx_mix1_text);
static const struct soc_enum rx5_mix1_inp1_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX5_B1_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx5_mix1_inp2_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX5_B1_CTL, 4, 12, rx_mix1_text);
static const struct soc_enum rx6_mix1_inp1_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX6_B1_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx6_mix1_inp2_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX6_B1_CTL, 4, 12, rx_mix1_text);
static const struct soc_enum rx7_mix1_inp1_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX7_B1_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx7_mix1_inp2_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX7_B1_CTL, 4, 12, rx_mix1_text);

static const struct soc_enum rx1_mix2_inp1_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX1_B3_CTL, 0, 5, rx_mix2_text);
static const struct soc_enum rx1_mix2_inp2_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX1_B3_CTL, 3, 5, rx_mix2_text);
static const struct soc_enum rx2_mix2_inp1_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX2_B3_CTL, 0, 5, rx_mix2_text);
static const struct soc_enum rx2_mix2_inp2_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX2_B3_CTL, 3, 5, rx_mix2_text);
static const struct soc_enum rx7_mix2_inp1_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX7_B3_CTL, 0, 5, rx_mix2_text);
static const struct soc_enum rx7_mix2_inp2_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_RX7_B3_CTL, 3, 5, rx_mix2_text);

static const struct soc_enum dec4_mux_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_TX_B1_CTL, 6, 3, dec4_mux_text);
static const struct soc_enum dec5_mux_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_TX_B2_CTL, 0, 3, dec5_mux_text);
static const struct soc_enum dec6_mux_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_TX_B2_CTL, 2, 3, dec6_mux_text);

static const struct soc_enum sb_tx1_mux_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_TX_SB_B1_CTL, 0, 9, sb_tx1_mux_text);
static const struct soc_enum sb_tx4_mux_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_TX_SB_B4_CTL, 0, 9, sb_tx4_mux_text);
static const struct soc_enum sb_tx5_mux_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_TX_SB_B5_CTL, 0, 9, sb_tx5_mux_text);
static const struct soc_enum sb_tx6_mux_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_TX_SB_B6_CTL, 0, 9, sb_tx6_mux_text);
static const struct soc_enum sb_tx7_mux_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_TX_SB_B7_CTL, 0, 18, sb_tx7_to_tx10_mux_text);
static const struct soc_enum sb_tx8_mux_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_TX_SB_B8_CTL, 0, 18, sb_tx7_to_tx10_mux_text);

static const char * const slim_rx_mux_text[] = {
	"ZERO", "AIF1_PB", "AIF2_PB", "AIF3_PB"
};
static const struct soc_enum slim_rx_mux_enum =
	SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(slim_rx_mux_text), slim_rx_mux_text);

static int wcd9320_slim_rx_mux_get(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_dapm(kcontrol);
	struct snd_soc_component *comp = snd_soc_dapm_to_component(dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);
	int port_idx = dapm->card ? 0 : 0; /* unused */
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_widget(kcontrol);
	int i;

	(void)port_idx;
	ucontrol->value.enumerated.item[0] = 0;
	for (i = 0; i < WCD9320_NUM_DAIS; i++) {
		struct wcd9320_slim_ch *ch;
		list_for_each_entry(ch, &wcd->dai[i].slim_ch_list, list) {
			if (ch->shift == w->shift) {
				if (i == AIF1_PB)
					ucontrol->value.enumerated.item[0] = 1;
				else if (i == AIF2_PB)
					ucontrol->value.enumerated.item[0] = 2;
				else if (i == AIF3_PB)
					ucontrol->value.enumerated.item[0] = 3;
				return 0;
			}
		}
	}
	return 0;
}

static int wcd9320_slim_rx_mux_put(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_widget(kcontrol);
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_dapm(kcontrol);
	struct snd_soc_component *comp = snd_soc_dapm_to_component(dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);
	struct soc_enum *e = (struct soc_enum *)kcontrol->private_value;
	int val = ucontrol->value.enumerated.item[0];
	int port_idx = w->shift;
	int dai_id = -1;

	if (val == 1)
		dai_id = AIF1_PB;
	else if (val == 2)
		dai_id = AIF2_PB;
	else if (val == 3)
		dai_id = AIF3_PB;

	list_del_init(&wcd->rx_chs[port_idx].list);
	if (dai_id >= 0)
		list_add_tail(&wcd->rx_chs[port_idx].list,
			      &wcd->dai[dai_id].slim_ch_list);

	return snd_soc_dapm_mux_update_power(dapm, kcontrol, val, e, NULL);
}

static int wcd9320_slim_tx_mixer_get(struct snd_kcontrol *kcontrol,
				     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_widget(kcontrol);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_dapm(kcontrol);
	struct snd_soc_component *comp = snd_soc_dapm_to_component(dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);
	struct wcd9320_slim_ch *ch;

	ucontrol->value.integer.value[0] = 0;
	list_for_each_entry(ch, &wcd->dai[w->shift].slim_ch_list, list) {
		if (ch->port == mc->shift) {
			ucontrol->value.integer.value[0] = 1;
			break;
		}
	}
	return 0;
}

static int wcd9320_slim_tx_mixer_put(struct snd_kcontrol *kcontrol,
				     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_widget(kcontrol);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_dapm(kcontrol);
	struct snd_soc_component *comp = snd_soc_dapm_to_component(dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);
	int enable = ucontrol->value.integer.value[0];
	u32 port_id = mc->shift;

	list_del_init(&wcd->tx_chs[port_id].list);
	if (enable)
		list_add_tail(&wcd->tx_chs[port_id].list,
			      &wcd->dai[w->shift].slim_ch_list);

	return snd_soc_dapm_mixer_update_power(dapm, kcontrol, enable, NULL);
}

static int wcd9320_ear_pa_gain_get(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_soc_kcontrol_component(kcontrol);
	unsigned int val = snd_soc_component_read(comp, TAIKO_A_RX_EAR_GAIN);

	ucontrol->value.enumerated.item[0] = (val >> 5) & 0x7;
	return 0;
}

static int wcd9320_ear_pa_gain_put(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_soc_kcontrol_component(kcontrol);
	u8 val = (ucontrol->value.enumerated.item[0] & 0x7) << 5;

	return snd_soc_component_update_bits(comp, TAIKO_A_RX_EAR_GAIN, 0xE0, val);
}

static int wcd9320_get_compander(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_soc_kcontrol_component(kcontrol);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);
	int c = ((struct soc_mixer_control *)kcontrol->private_value)->shift;

	ucontrol->value.integer.value[0] = wcd->comp_enabled[c];
	return 0;
}

static int wcd9320_set_compander(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_soc_kcontrol_component(kcontrol);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);
	int c = ((struct soc_mixer_control *)kcontrol->private_value)->shift;

	wcd->comp_enabled[c] = ucontrol->value.integer.value[0];
	return 0;
}

static const struct snd_kcontrol_new wcd9320_snd_controls[] = {
	SOC_ENUM_EXT("EAR PA Gain", ear_pa_gain_enum,
		     wcd9320_ear_pa_gain_get, wcd9320_ear_pa_gain_put),
	SOC_SINGLE_TLV("HPHL Volume", TAIKO_A_RX_HPH_L_GAIN, 0, 20, 1, line_gain),
	SOC_SINGLE_TLV("HPHR Volume", TAIKO_A_RX_HPH_R_GAIN, 0, 20, 1, line_gain),
	SOC_SINGLE_TLV("LINEOUT1 Volume", TAIKO_A_RX_LINE_1_GAIN, 0, 20, 1, line_gain),
	SOC_SINGLE_TLV("LINEOUT2 Volume", TAIKO_A_RX_LINE_2_GAIN, 0, 20, 1, line_gain),
	SOC_SINGLE_TLV("SPK DRV Volume", TAIKO_A_SPKR_DRV_GAIN, 3, 8, 1, line_gain),

	SOC_SINGLE_S8_TLV("RX1 Digital Volume", TAIKO_A_CDC_RX1_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX2 Digital Volume", TAIKO_A_CDC_RX2_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX3 Digital Volume", TAIKO_A_CDC_RX3_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX4 Digital Volume", TAIKO_A_CDC_RX4_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX5 Digital Volume", TAIKO_A_CDC_RX5_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX6 Digital Volume", TAIKO_A_CDC_RX6_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX7 Digital Volume", TAIKO_A_CDC_RX7_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),

	SOC_SINGLE_TLV("ADC1 Volume", TAIKO_A_CDC_TX_1_GAIN, 2, 19, 0, analog_gain),
	SOC_SINGLE_TLV("ADC2 Volume", TAIKO_A_CDC_TX_2_GAIN, 2, 19, 0, analog_gain),
	SOC_SINGLE_TLV("ADC3 Volume", TAIKO_A_CDC_TX_3_GAIN, 2, 19, 0, analog_gain),

	SOC_SINGLE_S8_TLV("DEC4 Volume", TAIKO_A_CDC_TX4_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC5 Volume", TAIKO_A_CDC_TX5_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC6 Volume", TAIKO_A_CDC_TX6_VOL_CTL_GAIN,
			  -84, 40, digital_gain),

	SOC_SINGLE_EXT("COMP0 Switch", SND_SOC_NOPM, COMPANDER_0, 1, 0,
		       wcd9320_get_compander, wcd9320_set_compander),
	SOC_SINGLE_EXT("COMP1 Switch", SND_SOC_NOPM, COMPANDER_1, 1, 0,
		       wcd9320_get_compander, wcd9320_set_compander),
	SOC_SINGLE_EXT("COMP2 Switch", SND_SOC_NOPM, COMPANDER_2, 1, 0,
		       wcd9320_get_compander, wcd9320_set_compander),
};

static const struct snd_kcontrol_new slim_rx_mux[7] = {
	SOC_DAPM_ENUM_EXT("SLIM RX1 Mux", slim_rx_mux_enum,
			  wcd9320_slim_rx_mux_get, wcd9320_slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX2 Mux", slim_rx_mux_enum,
			  wcd9320_slim_rx_mux_get, wcd9320_slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX3 Mux", slim_rx_mux_enum,
			  wcd9320_slim_rx_mux_get, wcd9320_slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX4 Mux", slim_rx_mux_enum,
			  wcd9320_slim_rx_mux_get, wcd9320_slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX5 Mux", slim_rx_mux_enum,
			  wcd9320_slim_rx_mux_get, wcd9320_slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX6 Mux", slim_rx_mux_enum,
			  wcd9320_slim_rx_mux_get, wcd9320_slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX7 Mux", slim_rx_mux_enum,
			  wcd9320_slim_rx_mux_get, wcd9320_slim_rx_mux_put),
};

static const struct snd_kcontrol_new aif_cap_mixer[] = {
	SOC_SINGLE_EXT("SLIM TX1", SND_SOC_NOPM, 0, 1, 0,
		       wcd9320_slim_tx_mixer_get, wcd9320_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX2", SND_SOC_NOPM, 1, 1, 0,
		       wcd9320_slim_tx_mixer_get, wcd9320_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX3", SND_SOC_NOPM, 2, 1, 0,
		       wcd9320_slim_tx_mixer_get, wcd9320_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX4", SND_SOC_NOPM, 3, 1, 0,
		       wcd9320_slim_tx_mixer_get, wcd9320_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX5", SND_SOC_NOPM, 4, 1, 0,
		       wcd9320_slim_tx_mixer_get, wcd9320_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX6", SND_SOC_NOPM, 5, 1, 0,
		       wcd9320_slim_tx_mixer_get, wcd9320_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX7", SND_SOC_NOPM, 6, 1, 0,
		       wcd9320_slim_tx_mixer_get, wcd9320_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX8", SND_SOC_NOPM, 7, 1, 0,
		       wcd9320_slim_tx_mixer_get, wcd9320_slim_tx_mixer_put),
};

static const struct snd_kcontrol_new class_h_dsm_mux =
	SOC_DAPM_ENUM("CLASS_H_DSM MUX Mux", class_h_dsm_enum);
static const struct snd_kcontrol_new dac1_switch[] = {
	SOC_DAPM_SINGLE("Switch", TAIKO_A_RX_EAR_EN, 5, 1, 0),
};
static const struct snd_kcontrol_new hphl_switch[] = {
	SOC_DAPM_SINGLE("Switch", TAIKO_A_RX_HPH_L_DAC_CTL, 6, 1, 0),
};

static const struct snd_kcontrol_new rx1_mix1_inp1_mux = SOC_DAPM_ENUM("RX1 MIX1 INP1 Mux", rx1_mix1_inp1_enum);
static const struct snd_kcontrol_new rx1_mix1_inp2_mux = SOC_DAPM_ENUM("RX1 MIX1 INP2 Mux", rx1_mix1_inp2_enum);
static const struct snd_kcontrol_new rx1_mix1_inp3_mux = SOC_DAPM_ENUM("RX1 MIX1 INP3 Mux", rx1_mix1_inp3_enum);
static const struct snd_kcontrol_new rx2_mix1_inp1_mux = SOC_DAPM_ENUM("RX2 MIX1 INP1 Mux", rx2_mix1_inp1_enum);
static const struct snd_kcontrol_new rx2_mix1_inp2_mux = SOC_DAPM_ENUM("RX2 MIX1 INP2 Mux", rx2_mix1_inp2_enum);
static const struct snd_kcontrol_new rx3_mix1_inp1_mux = SOC_DAPM_ENUM("RX3 MIX1 INP1 Mux", rx3_mix1_inp1_enum);
static const struct snd_kcontrol_new rx3_mix1_inp2_mux = SOC_DAPM_ENUM("RX3 MIX1 INP2 Mux", rx3_mix1_inp2_enum);
static const struct snd_kcontrol_new rx4_mix1_inp1_mux = SOC_DAPM_ENUM("RX4 MIX1 INP1 Mux", rx4_mix1_inp1_enum);
static const struct snd_kcontrol_new rx4_mix1_inp2_mux = SOC_DAPM_ENUM("RX4 MIX1 INP2 Mux", rx4_mix1_inp2_enum);
static const struct snd_kcontrol_new rx5_mix1_inp1_mux = SOC_DAPM_ENUM("RX5 MIX1 INP1 Mux", rx5_mix1_inp1_enum);
static const struct snd_kcontrol_new rx5_mix1_inp2_mux = SOC_DAPM_ENUM("RX5 MIX1 INP2 Mux", rx5_mix1_inp2_enum);
static const struct snd_kcontrol_new rx6_mix1_inp1_mux = SOC_DAPM_ENUM("RX6 MIX1 INP1 Mux", rx6_mix1_inp1_enum);
static const struct snd_kcontrol_new rx6_mix1_inp2_mux = SOC_DAPM_ENUM("RX6 MIX1 INP2 Mux", rx6_mix1_inp2_enum);
static const struct snd_kcontrol_new rx7_mix1_inp1_mux = SOC_DAPM_ENUM("RX7 MIX1 INP1 Mux", rx7_mix1_inp1_enum);
static const struct snd_kcontrol_new rx7_mix1_inp2_mux = SOC_DAPM_ENUM("RX7 MIX1 INP2 Mux", rx7_mix1_inp2_enum);

static const struct snd_kcontrol_new rx1_mix2_inp1_mux = SOC_DAPM_ENUM("RX1 MIX2 INP1 Mux", rx1_mix2_inp1_enum);
static const struct snd_kcontrol_new rx1_mix2_inp2_mux = SOC_DAPM_ENUM("RX1 MIX2 INP2 Mux", rx1_mix2_inp2_enum);
static const struct snd_kcontrol_new rx2_mix2_inp1_mux = SOC_DAPM_ENUM("RX2 MIX2 INP1 Mux", rx2_mix2_inp1_enum);
static const struct snd_kcontrol_new rx2_mix2_inp2_mux = SOC_DAPM_ENUM("RX2 MIX2 INP2 Mux", rx2_mix2_inp2_enum);
static const struct snd_kcontrol_new rx7_mix2_inp1_mux = SOC_DAPM_ENUM("RX7 MIX2 INP1 Mux", rx7_mix2_inp1_enum);
static const struct snd_kcontrol_new rx7_mix2_inp2_mux = SOC_DAPM_ENUM("RX7 MIX2 INP2 Mux", rx7_mix2_inp2_enum);

static const struct snd_kcontrol_new dec4_mux = SOC_DAPM_ENUM("DEC4 MUX Mux", dec4_mux_enum);
static const struct snd_kcontrol_new dec5_mux = SOC_DAPM_ENUM("DEC5 MUX Mux", dec5_mux_enum);
static const struct snd_kcontrol_new dec6_mux = SOC_DAPM_ENUM("DEC6 MUX Mux", dec6_mux_enum);
static const struct snd_kcontrol_new sb_tx1_mux = SOC_DAPM_ENUM("SLIM TX1 MUX Mux", sb_tx1_mux_enum);
static const struct snd_kcontrol_new sb_tx4_mux = SOC_DAPM_ENUM("SLIM TX4 MUX Mux", sb_tx4_mux_enum);
static const struct snd_kcontrol_new sb_tx5_mux = SOC_DAPM_ENUM("SLIM TX5 MUX Mux", sb_tx5_mux_enum);
static const struct snd_kcontrol_new sb_tx6_mux = SOC_DAPM_ENUM("SLIM TX6 MUX Mux", sb_tx6_mux_enum);
static const struct snd_kcontrol_new sb_tx7_mux = SOC_DAPM_ENUM("SLIM TX7 MUX Mux", sb_tx7_mux_enum);
static const struct snd_kcontrol_new sb_tx8_mux = SOC_DAPM_ENUM("SLIM TX8 MUX Mux", sb_tx8_mux_enum);

static const char * const iir_inp1_text[] = {
	"ZERO", "DEC1", "DEC2", "DEC3", "DEC4", "DEC5", "DEC6", "DEC7", "DEC8",
	"DEC9", "DEC10", "RX1", "RX2", "RX3", "RX4", "RX5", "RX6", "RX7"
};
static const struct soc_enum iir1_inp1_mux_enum =
	SOC_ENUM_SINGLE(TAIKO_A_CDC_CONN_EQ1_B1_CTL, 0, 18, iir_inp1_text);
static const struct snd_kcontrol_new iir1_inp1_mux =
	SOC_DAPM_ENUM("IIR1 INP1 MUX Mux", iir1_inp1_mux_enum);

/* DAPM Event handlers */
static int wcd9320_mclk_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);

	if (event & SND_SOC_DAPM_PRE_PMU)
		wcd9320_enable_bg_clk(wcd, true);
	else if (event & SND_SOC_DAPM_POST_PMD)
		wcd9320_enable_bg_clk(wcd, false);
	return 0;
}

static int wcd9320_rx_bias_event(struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);

	if (event & SND_SOC_DAPM_PRE_PMU) {
		if (++wcd->rx_bias_users == 1)
			regmap_update_bits(wcd->regmap, WCD9XXX_A_RX_COM_BIAS,
					   0x80, 0x80);
	} else if (event & SND_SOC_DAPM_POST_PMD) {
		if (wcd->rx_bias_users > 0 && --wcd->rx_bias_users == 0)
			regmap_update_bits(wcd->regmap, WCD9XXX_A_RX_COM_BIAS,
					   0x80, 0x00);
	}
	return 0;
}

static int wcd9320_ldo_h_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);

	if (event & SND_SOC_DAPM_PRE_PMU) {
		regmap_update_bits(wcd->regmap, TAIKO_A_LDO_H_MODE_1, 0x80, 0x80);
		usleep_range(1000, 1100);
	} else if (event & SND_SOC_DAPM_POST_PMD) {
		regmap_update_bits(wcd->regmap, TAIKO_A_LDO_H_MODE_1, 0x80, 0x00);
	}
	return 0;
}

static int wcd9320_interp_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	u16 vol_reg;

	switch (w->shift) {
	case 0: vol_reg = TAIKO_A_CDC_RX1_VOL_CTL_B2_CTL; break;
	case 1: vol_reg = TAIKO_A_CDC_RX2_VOL_CTL_B2_CTL; break;
	case 2: vol_reg = TAIKO_A_CDC_RX3_VOL_CTL_B2_CTL; break;
	case 3: vol_reg = TAIKO_A_CDC_RX4_VOL_CTL_B2_CTL; break;
	case 4: vol_reg = TAIKO_A_CDC_RX5_VOL_CTL_B2_CTL; break;
	case 5: vol_reg = TAIKO_A_CDC_RX6_VOL_CTL_B2_CTL; break;
	case 6: vol_reg = TAIKO_A_CDC_RX7_VOL_CTL_B2_CTL; break;
	default: return 0;
	}

	if (event & SND_SOC_DAPM_PRE_PMU) {
		snd_soc_component_update_bits(comp, TAIKO_A_CDC_CLK_RX_RESET_CTL,
					      BIT(w->shift), BIT(w->shift));
		snd_soc_component_update_bits(comp, TAIKO_A_CDC_CLK_RX_RESET_CTL,
					      BIT(w->shift), 0);
	} else if (event & SND_SOC_DAPM_POST_PMU) {
		unsigned int v = snd_soc_component_read(comp, vol_reg);
		snd_soc_component_write(comp, vol_reg, v);
	}
	return 0;
}

static int wcd9320_spk_pa_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		if (wcd->spkdrv_reg) {
			int ret = regulator_enable(wcd->spkdrv_reg);
			if (ret)
				return ret;
		}
		if (wcd->is_v1)
			regmap_update_bits(wcd->regmap, TAIKO_A_SPKR_DRV_DBG_PWRSTG,
					   0x24, 0x00);
		regmap_update_bits(wcd->regmap, TAIKO_A_LDO_H_MODE_1, 0x80, 0x80);
		regmap_update_bits(wcd->regmap, WCD9XXX_A_RX_COM_BIAS, 0x80, 0x80);
		regmap_write(wcd->regmap, TAIKO_A_CDC_CLSH_B1_CTL, 0x00);
		regmap_update_bits(wcd->regmap, WCD9XXX_A_BUCK_MODE_3, 0x0C, 0x0C);
		regmap_update_bits(wcd->regmap, WCD9XXX_A_BUCK_MODE_5, 0x02, 0x00);
		regmap_update_bits(wcd->regmap, WCD9XXX_A_BUCK_MODE_1, 0x84, 0x84);
		regmap_write(wcd->regmap, WCD9XXX_A_BUCK_MODE_4, 0xFF);
		regmap_update_bits(wcd->regmap, WCD9XXX_A_NCP_STATIC, 0x3F, 0x08);
		regmap_update_bits(wcd->regmap, WCD9XXX_A_NCP_EN, 0x01, 0x01);
		regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLK_RX_B2_CTL, 0x10, 0x10);
		regmap_update_bits(wcd->regmap, WCD9XXX_A_CDC_CLK_OTHR_CTL, 0x04, 0x04);
		regmap_update_bits(wcd->regmap, TAIKO_A_SPKR_DRV_GAIN,
				   0x04, 0x00);
		regmap_update_bits(wcd->regmap, TAIKO_A_SPKR_DRV_EN,
				   0x80, 0x80);
		break;

	case SND_SOC_DAPM_POST_PMD:
		regmap_update_bits(wcd->regmap, TAIKO_A_SPKR_DRV_EN,
				   0x80, 0x00);
		if (wcd->is_v1)
			regmap_update_bits(wcd->regmap, TAIKO_A_SPKR_DRV_DBG_PWRSTG,
					   0x24, 0x24);
		regmap_update_bits(wcd->regmap, TAIKO_A_SPKR_DRV_GAIN,
				   0x04, 0x04);
		if (!wcd->ncp_users)
			regmap_update_bits(wcd->regmap, WCD9XXX_A_NCP_EN,
					   0x01, 0x00);
		if (wcd->spkdrv_reg)
			regulator_disable(wcd->spkdrv_reg);
		break;
	}

	return 0;
}

static int wcd9320_ear_pa_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);

	if (event & SND_SOC_DAPM_PRE_PMU) {
		wcd->ear_active = true;
		wcd9320_buck_ncp_ctrl(wcd, true);
		regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLSH_B1_CTL,
				   0x10, 0x10);
		regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLK_RDAC_CLK_EN_CTL,
				   0x01, 0x01);
	} else if (event & SND_SOC_DAPM_POST_PMU) {
		usleep_range(5000, 6000);
		wcd9320_clsh_post_pa(wcd);
	} else if (event & SND_SOC_DAPM_POST_PMD) {
		usleep_range(5000, 6000);
		regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLSH_B1_CTL,
				   0x10, 0x00);
		regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLK_RDAC_CLK_EN_CTL,
				   0x01, 0x00);
		wcd->ear_active = false;
		wcd9320_buck_ncp_ctrl(wcd, false);
	}
	return 0;
}

static int wcd9320_hph_dac_event(struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);
	u8 bit = (w->reg == TAIKO_A_RX_HPH_R_DAC_CTL) ? 0x04 : 0x02;
	u8 clsh_bit = (w->reg == TAIKO_A_RX_HPH_R_DAC_CTL) ? 0x04 : 0x08;

	if (event & SND_SOC_DAPM_PRE_PMU) {
		wcd->hph_active++;
		wcd9320_buck_ncp_ctrl(wcd, true);
		regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLSH_B1_CTL,
				   clsh_bit, clsh_bit);
		regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLK_RDAC_CLK_EN_CTL,
				   bit, bit);
		if (bit == 0x04)
			regmap_update_bits(wcd->regmap, TAIKO_A_RX_HPH_R_DAC_CTL,
					   0x40, 0x40);
	} else if (event & SND_SOC_DAPM_POST_PMD) {
		if (bit == 0x04)
			regmap_update_bits(wcd->regmap, TAIKO_A_RX_HPH_R_DAC_CTL,
					   0x40, 0x00);
		regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLK_RDAC_CLK_EN_CTL,
				   bit, 0x00);
		regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLSH_B1_CTL,
				   clsh_bit, 0x00);
	}
	return 0;
}

static int wcd9320_hph_pa_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);
	if (event & SND_SOC_DAPM_PRE_PMU) {
		u8 rdac_bit = (w->shift == 4) ? 0x04 : 0x02;

		regmap_update_bits(wcd->regmap, TAIKO_A_LDO_H_MODE_1, 0x80, 0x80);
		regmap_update_bits(wcd->regmap, TAIKO_A_RX_COM_BIAS, 0x80, 0x80);
		regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLK_RDAC_CLK_EN_CTL,
				   rdac_bit, rdac_bit);
		regmap_update_bits(wcd->regmap, TAIKO_A_RX_HPH_L_GAIN, 0x20, 0x20);
		regmap_update_bits(wcd->regmap, TAIKO_A_RX_HPH_R_GAIN, 0x20, 0x20);
	} else if (event & SND_SOC_DAPM_POST_PMU) {
		usleep_range(20000, 21000);
		wcd9320_clsh_post_pa(wcd);
	} else if (event & SND_SOC_DAPM_POST_PMD) {
		usleep_range(20000, 21000);
		if (wcd->hph_active > 0)
			wcd->hph_active--;
		wcd9320_buck_ncp_ctrl(wcd, false);
	}
	return 0;
}

static int wcd9320_adc_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);
	u16 test_reg = TAIKO_A_TX_1_2_TEST_CTL;
	u8 bit = 0x80;

	if (w->reg == TAIKO_A_CDC_TX_2_GAIN)
		bit = 0x40;
	else if (w->reg == TAIKO_A_CDC_TX_3_GAIN) {
		test_reg = TAIKO_A_TX_3_4_TEST_CTL;
		bit = 0x80;
	}

	if (event & SND_SOC_DAPM_PRE_PMU) {
		if (++wcd->adc_users == 1)
			regmap_update_bits(wcd->regmap, WCD9XXX_A_CDC_CLK_OTHR_CTL,
					   0x02, 0x02);
		regmap_update_bits(wcd->regmap, test_reg, bit, bit);
	} else if (event & SND_SOC_DAPM_POST_PMU) {
		regmap_update_bits(wcd->regmap, test_reg, bit, 0x00);
	} else if (event & SND_SOC_DAPM_POST_PMD) {
		if (wcd->adc_users > 0 && --wcd->adc_users == 0)
			regmap_update_bits(wcd->regmap, WCD9XXX_A_CDC_CLK_OTHR_CTL,
					   0x02, 0x00);
	}
	return 0;
}

static int wcd9320_dec_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	int dec_idx = w->shift + 1;
	u16 vol_cfg = TAIKO_A_CDC_TX1_VOL_CTL_CFG + 8 * (dec_idx - 1);
	u16 vol_gain = TAIKO_A_CDC_TX1_VOL_CTL_GAIN + 8 * (dec_idx - 1);

	if (event & SND_SOC_DAPM_PRE_PMU) {
		snd_soc_component_update_bits(comp, vol_cfg, 0x01, 0x01);
		snd_soc_component_update_bits(comp, TAIKO_A_CDC_CLK_TX_RESET_B1_CTL,
					      BIT(w->shift), BIT(w->shift));
		snd_soc_component_update_bits(comp, TAIKO_A_CDC_CLK_TX_RESET_B1_CTL,
					      BIT(w->shift), 0x00);
	} else if (event & SND_SOC_DAPM_POST_PMU) {
		unsigned int g;

		snd_soc_component_update_bits(comp, vol_cfg, 0x01, 0x00);
		g = snd_soc_component_read(comp, vol_gain);
		snd_soc_component_write(comp, vol_gain, g);
	}
	return 0;
}

static int wcd9320_micbias_event(struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);
	u16 cfilt_reg = TAIKO_A_MICB_CFILT_1_CTL;
	u16 ctl_reg = TAIKO_A_MICB_1_CTL;
	u16 int_reg = TAIKO_A_MICB_1_INT_RBIAS;

	if (w->shift == 2) {
		cfilt_reg = TAIKO_A_MICB_CFILT_2_CTL;
		ctl_reg = TAIKO_A_MICB_2_CTL;
		int_reg = TAIKO_A_MICB_2_INT_RBIAS;
	} else if (w->shift == 3) {
		cfilt_reg = TAIKO_A_MICB_CFILT_3_CTL;
		ctl_reg = TAIKO_A_MICB_3_CTL;
		int_reg = TAIKO_A_MICB_3_INT_RBIAS;
	}

	if (event & SND_SOC_DAPM_PRE_PMU) {
		regmap_update_bits(wcd->regmap, cfilt_reg, 0x80, 0x80);
		regmap_update_bits(wcd->regmap, ctl_reg, 0x80, 0x80);
		usleep_range(10000, 12000);
	} else if (event & SND_SOC_DAPM_POST_PMD) {
		regmap_update_bits(wcd->regmap, ctl_reg, 0x80, 0x00);
		regmap_update_bits(wcd->regmap, int_reg, 0x80, 0x00);
		regmap_update_bits(wcd->regmap, cfilt_reg, 0x80, 0x00);
	}
	return 0;
}

static int wcd9320_dsm_mux_event(struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);
	unsigned int val = 0;

	if (event & SND_SOC_DAPM_POST_PMU) {
		regmap_read(wcd->regmap, TAIKO_A_CDC_CONN_CLSH_CTL, &val);
		if ((val & 0x30) == 0x10)
			regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CONN_CLSH_CTL,
					   0x0C, 0x04);
		else if ((val & 0x30) == 0x20)
			regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CONN_CLSH_CTL,
					   0x0C, 0x08);
	} else if (event & SND_SOC_DAPM_POST_PMD) {
		regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CONN_CLSH_CTL,
				   0x0C, 0x00);
	}
	return 0;
}

static int wcd9320_earmic_bias_event(struct snd_soc_dapm_widget *w,
				     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);

	if (event & SND_SOC_DAPM_PRE_PMU) {
		if (wcd->earmic_bias_gpio) {
			gpiod_set_value_cansleep(wcd->earmic_bias_gpio, 1);
			msleep(20);
		}
	} else if (event & SND_SOC_DAPM_POST_PMD) {
		if (wcd->earmic_bias_gpio)
			gpiod_set_value_cansleep(wcd->earmic_bias_gpio, 0);
	}
	return 0;
}

static int wcd9320_mainmic_bias_event(struct snd_soc_dapm_widget *w,
				      struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);

	if (event & SND_SOC_DAPM_PRE_PMU) {
		if (wcd->mainmic_bias_gpio) {
			gpiod_set_value_cansleep(wcd->mainmic_bias_gpio, 1);
			msleep(200);
		}
	} else if (event & SND_SOC_DAPM_POST_PMD) {
		if (wcd->mainmic_bias_gpio)
			gpiod_set_value_cansleep(wcd->mainmic_bias_gpio, 0);
	}
	return 0;
}


static int wcd9320_set_decimator_rate(struct wcd9320_priv *wcd,
				      struct wcd9320_dai_data *dai_data,
				      u32 rate);
static int wcd9320_slim_set_hw_params(struct wcd9320_priv *wcd,
				      struct wcd9320_dai_data *dai_data,
				      int direction);

static void wcd9320_codec_enable_int_port(struct wcd9320_dai_data *dai,
					 struct snd_soc_component *component)
{
	int port_num = 0;
	unsigned short reg = 0;
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(component);
	struct wcd9320_slim_ch *ch;
	unsigned int val = 0;

	list_for_each_entry(ch, &dai->slim_ch_list, list) {
		if (ch->port >= TAIKO_RX_PORT_START_NUMBER) {
			port_num = ch->port - TAIKO_RX_PORT_START_NUMBER;
			reg = TAIKO_SLIM_PGD_PORT_INT_EN0 + (port_num / 8);
		} else {
			port_num = ch->port;
			reg = TAIKO_SLIM_PGD_PORT_INT_TX_EN0 + (port_num / 8);
		}

		regmap_read(wcd->if_regmap, reg, &val);
		if (!(val & BIT(port_num % 8)))
			regmap_write(wcd->if_regmap, reg, val | BIT(port_num % 8));
	}
}

static int wcd9320_codec_enable_slim(struct snd_soc_dapm_widget *w,
				     struct snd_kcontrol *kc,
				     int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);
	struct wcd9320_dai_data *dai = &wcd->dai[w->shift];

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		wcd9320_codec_enable_int_port(dai, comp);
		break;
	}
	return 0;
}

static const struct snd_soc_dapm_widget wcd9320_dapm_widgets[] = {

	/* Supplies */
	SND_SOC_DAPM_SUPPLY("MCLK", SND_SOC_NOPM, 0, 0, wcd9320_mclk_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("RX_BIAS", SND_SOC_NOPM, 0, 0, wcd9320_rx_bias_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("LDO_H", SND_SOC_NOPM, 7, 0, wcd9320_ldo_h_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("CDC_CONN", WCD9XXX_A_CDC_CLK_OTHR_CTL, 2, 0, NULL, 0),

	/* AIF interfaces */
	SND_SOC_DAPM_AIF_IN_E("AIF1 PB", "AIF1 Playback", 0, SND_SOC_NOPM, AIF1_PB, 0,
			      wcd9320_codec_enable_slim, SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_AIF_IN_E("AIF2 PB", "AIF2 Playback", 0, SND_SOC_NOPM, AIF2_PB, 0,
			      wcd9320_codec_enable_slim, SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_AIF_IN_E("AIF3 PB", "AIF3 Playback", 0, SND_SOC_NOPM, AIF3_PB, 0,
			      wcd9320_codec_enable_slim, SND_SOC_DAPM_POST_PMU),

	SND_SOC_DAPM_AIF_OUT_E("AIF1 CAP", "AIF1 Capture", 0, SND_SOC_NOPM, AIF1_CAP, 0,
			       wcd9320_codec_enable_slim,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MIXER("AIF1_CAP Mixer", SND_SOC_NOPM, AIF1_CAP, 0,
			   aif_cap_mixer, ARRAY_SIZE(aif_cap_mixer)),

	/* SLIM RX Muxes */
	SND_SOC_DAPM_MUX("SLIM RX1 MUX", SND_SOC_NOPM, 0, 0, &slim_rx_mux[0]),
	SND_SOC_DAPM_MUX("SLIM RX2 MUX", SND_SOC_NOPM, 1, 0, &slim_rx_mux[1]),
	SND_SOC_DAPM_MUX("SLIM RX3 MUX", SND_SOC_NOPM, 2, 0, &slim_rx_mux[2]),
	SND_SOC_DAPM_MUX("SLIM RX4 MUX", SND_SOC_NOPM, 3, 0, &slim_rx_mux[3]),
	SND_SOC_DAPM_MUX("SLIM RX5 MUX", SND_SOC_NOPM, 4, 0, &slim_rx_mux[4]),
	SND_SOC_DAPM_MUX("SLIM RX6 MUX", SND_SOC_NOPM, 5, 0, &slim_rx_mux[5]),
	SND_SOC_DAPM_MUX("SLIM RX7 MUX", SND_SOC_NOPM, 6, 0, &slim_rx_mux[6]),

	SND_SOC_DAPM_MIXER("SLIM RX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX2", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX3", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX4", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX5", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX6", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX7", SND_SOC_NOPM, 0, 0, NULL, 0),

	/* Interpolator Mixers */
	SND_SOC_DAPM_MIXER("RX1 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX2 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX3 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX4 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX5 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX6 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX7 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),

	SND_SOC_DAPM_MIXER_E("RX1 MIX2", TAIKO_A_CDC_CLK_RX_B1_CTL, 0, 0, NULL, 0,
			     wcd9320_interp_event,
			     SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MIXER_E("RX2 MIX2", TAIKO_A_CDC_CLK_RX_B1_CTL, 1, 0, NULL, 0,
			     wcd9320_interp_event,
			     SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MIXER_E("RX7 MIX2", TAIKO_A_CDC_CLK_RX_B1_CTL, 6, 0, NULL, 0,
			     wcd9320_interp_event,
			     SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),

	SND_SOC_DAPM_MUX("RX1 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx1_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX1 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx1_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX1 MIX1 INP3", SND_SOC_NOPM, 0, 0, &rx1_mix1_inp3_mux),
	SND_SOC_DAPM_MUX("RX2 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx2_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX2 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx2_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX3 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx3_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX3 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx3_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX4 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx4_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX4 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx4_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX5 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx5_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX5 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx5_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX6 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx6_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX6 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx6_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX7 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx7_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX7 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx7_mix1_inp2_mux),

	SND_SOC_DAPM_MUX("RX1 MIX2 INP1", SND_SOC_NOPM, 0, 0, &rx1_mix2_inp1_mux),
	SND_SOC_DAPM_MUX("RX1 MIX2 INP2", SND_SOC_NOPM, 0, 0, &rx1_mix2_inp2_mux),
	SND_SOC_DAPM_MUX("RX2 MIX2 INP1", SND_SOC_NOPM, 0, 0, &rx2_mix2_inp1_mux),
	SND_SOC_DAPM_MUX("RX2 MIX2 INP2", SND_SOC_NOPM, 0, 0, &rx2_mix2_inp2_mux),
	SND_SOC_DAPM_MUX("RX7 MIX2 INP1", SND_SOC_NOPM, 0, 0, &rx7_mix2_inp1_mux),
	SND_SOC_DAPM_MUX("RX7 MIX2 INP2", SND_SOC_NOPM, 0, 0, &rx7_mix2_inp2_mux),

	SND_SOC_DAPM_MIXER("RX1 CHAIN", TAIKO_A_CDC_RX1_B6_CTL, 5, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX2 CHAIN", TAIKO_A_CDC_RX2_B6_CTL, 5, 0, NULL, 0),

	SND_SOC_DAPM_MUX_E("CLASS_H_DSM MUX", SND_SOC_NOPM, 0, 0, &class_h_dsm_mux,
			   wcd9320_dsm_mux_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_POST_PMD),

	/* Outputs: Speaker, Headphones, Earpiece */
	SND_SOC_DAPM_OUTPUT("SPK_OUT"),
	SND_SOC_DAPM_OUTPUT("HEADPHONE"),
	SND_SOC_DAPM_OUTPUT("EAR"),

	SND_SOC_DAPM_PGA_E("SPK PA", SND_SOC_NOPM, 0, 0, NULL, 0,
			   wcd9320_spk_pa_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_DAC("SPK DAC", NULL, SND_SOC_NOPM, 0, 0),

	SND_SOC_DAPM_PGA_E("EAR PA", TAIKO_A_RX_EAR_EN, 4, 0, NULL, 0,
			   wcd9320_ear_pa_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			   SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MIXER("DAC1", TAIKO_A_RX_EAR_EN, 6, 0,
			   dac1_switch, ARRAY_SIZE(dac1_switch)),

	SND_SOC_DAPM_PGA_E("HPHL", TAIKO_A_RX_HPH_CNP_EN, 5, 0, NULL, 0,
			   wcd9320_hph_pa_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("HPHR", TAIKO_A_RX_HPH_CNP_EN, 4, 0, NULL, 0,
			   wcd9320_hph_pa_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MIXER_E("HPHL DAC", TAIKO_A_RX_HPH_L_DAC_CTL, 7, 0,
			     hphl_switch, ARRAY_SIZE(hphl_switch),
			     wcd9320_hph_dac_event,
			     SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_DAC_E("HPHR DAC", NULL, TAIKO_A_RX_HPH_R_DAC_CTL, 7, 0,
			   wcd9320_hph_dac_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	/* Inputs & TX capture */
	SND_SOC_DAPM_INPUT("AMIC1"),
	SND_SOC_DAPM_INPUT("AMIC2"),
	SND_SOC_DAPM_INPUT("AMIC3"),

	SND_SOC_DAPM_SUPPLY("MIC BIAS1 External", SND_SOC_NOPM, 1, 0,
			    wcd9320_micbias_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("MIC BIAS2 External", SND_SOC_NOPM, 2, 0,
			    wcd9320_micbias_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("MIC BIAS3 External", SND_SOC_NOPM, 3, 0,
			    wcd9320_micbias_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("Main Mic Bias", SND_SOC_NOPM, 0, 0,
			    wcd9320_mainmic_bias_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("Ear Mic Bias", SND_SOC_NOPM, 0, 0,
			    wcd9320_earmic_bias_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_ADC_E("ADC1", NULL, TAIKO_A_CDC_TX_1_GAIN, 7, 0,
			   wcd9320_adc_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			   SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_ADC_E("ADC2", NULL, TAIKO_A_CDC_TX_2_GAIN, 7, 0,
			   wcd9320_adc_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			   SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_ADC_E("ADC3", NULL, TAIKO_A_CDC_TX_3_GAIN, 7, 0,
			   wcd9320_adc_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			   SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_MUX_E("DEC4 MUX", TAIKO_A_CDC_CLK_TX_CLK_EN_B1_CTL, 3, 0,
			   &dec4_mux, wcd9320_dec_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MUX_E("DEC5 MUX", TAIKO_A_CDC_CLK_TX_CLK_EN_B1_CTL, 4, 0,
			   &dec5_mux, wcd9320_dec_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MUX_E("DEC6 MUX", TAIKO_A_CDC_CLK_TX_CLK_EN_B1_CTL, 5, 0,
			   &dec6_mux, wcd9320_dec_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),

	SND_SOC_DAPM_MUX("SLIM TX1 MUX", SND_SOC_NOPM, 0, 0, &sb_tx1_mux),
	SND_SOC_DAPM_MUX("SLIM TX4 MUX", SND_SOC_NOPM, 0, 0, &sb_tx4_mux),
	SND_SOC_DAPM_MUX("SLIM TX5 MUX", SND_SOC_NOPM, 0, 0, &sb_tx5_mux),
	SND_SOC_DAPM_MUX("SLIM TX6 MUX", SND_SOC_NOPM, 0, 0, &sb_tx6_mux),
	SND_SOC_DAPM_MUX("SLIM TX7 MUX", SND_SOC_NOPM, 0, 0, &sb_tx7_mux),
	SND_SOC_DAPM_MUX("SLIM TX8 MUX", SND_SOC_NOPM, 0, 0, &sb_tx8_mux),

	SND_SOC_DAPM_MUX("IIR1 INP1 MUX", SND_SOC_NOPM, 0, 0, &iir1_inp1_mux),
	SND_SOC_DAPM_MIXER("IIR1", TAIKO_A_CDC_CLK_SD_CTL, 0, 0, NULL, 0),
};

static const struct snd_soc_dapm_route wcd9320_audio_map[] = {
	{"RX_BIAS", NULL, "MCLK"},
	{"LDO_H", NULL, "MCLK"},
	{"AIF1 CAP", NULL, "MCLK"},

	{"SLIM RX1 MUX", "AIF1_PB", "AIF1 PB"},
	{"SLIM RX2 MUX", "AIF1_PB", "AIF1 PB"},
	{"SLIM RX3 MUX", "AIF1_PB", "AIF1 PB"},
	{"SLIM RX4 MUX", "AIF1_PB", "AIF1 PB"},
	{"SLIM RX5 MUX", "AIF1_PB", "AIF1 PB"},
	{"SLIM RX6 MUX", "AIF1_PB", "AIF1 PB"},
	{"SLIM RX7 MUX", "AIF1_PB", "AIF1 PB"},

	{"SLIM RX1 MUX", "AIF2_PB", "AIF2 PB"},
	{"SLIM RX2 MUX", "AIF2_PB", "AIF2 PB"},
	{"SLIM RX3 MUX", "AIF3_PB", "AIF3 PB"},

	{"SLIM RX1", NULL, "SLIM RX1 MUX"},
	{"SLIM RX2", NULL, "SLIM RX2 MUX"},
	{"SLIM RX3", NULL, "SLIM RX3 MUX"},
	{"SLIM RX4", NULL, "SLIM RX4 MUX"},
	{"SLIM RX5", NULL, "SLIM RX5 MUX"},
	{"SLIM RX6", NULL, "SLIM RX6 MUX"},
	{"SLIM RX7", NULL, "SLIM RX7 MUX"},

	{"RX1 MIX1 INP1", "RX1", "SLIM RX1"},
	{"RX1 MIX1 INP1", "RX2", "SLIM RX2"},
	{"RX1 MIX1 INP1", "RX7", "SLIM RX7"},
	{"RX1 MIX1 INP1", "IIR1", "IIR1"},
	{"RX1 MIX1 INP2", "RX1", "SLIM RX1"},
	{"RX1 MIX1 INP2", "RX2", "SLIM RX2"},
	{"RX2 MIX1 INP1", "RX1", "SLIM RX1"},
	{"RX2 MIX1 INP1", "RX2", "SLIM RX2"},
	{"RX2 MIX1 INP2", "RX1", "SLIM RX1"},
	{"RX2 MIX1 INP2", "RX2", "SLIM RX2"},
	{"RX7 MIX1 INP1", "RX1", "SLIM RX1"},
	{"RX7 MIX1 INP1", "RX2", "SLIM RX2"},
	{"RX7 MIX1 INP1", "RX7", "SLIM RX7"},
	{"RX7 MIX1 INP1", "IIR1", "IIR1"},
	{"IIR1 INP1 MUX", "DEC4", "DEC4 MUX"},
	{"IIR1 INP1 MUX", "DEC5", "DEC5 MUX"},
	{"IIR1 INP1 MUX", "DEC6", "DEC6 MUX"},
	{"IIR1", NULL, "IIR1 INP1 MUX"},
	{"RX7 MIX1 INP2", "RX1", "SLIM RX1"},
	{"RX7 MIX1 INP2", "RX2", "SLIM RX2"},

	{"RX1 MIX1", NULL, "RX1 MIX1 INP1"},
	{"RX1 MIX1", NULL, "RX1 MIX1 INP2"},
	{"RX1 MIX1", NULL, "RX1 MIX1 INP3"},
	{"RX2 MIX1", NULL, "RX2 MIX1 INP1"},
	{"RX2 MIX1", NULL, "RX2 MIX1 INP2"},
	{"RX7 MIX1", NULL, "RX7 MIX1 INP1"},
	{"RX7 MIX1", NULL, "RX7 MIX1 INP2"},

	{"RX1 MIX2", NULL, "RX1 MIX1"},
	{"RX1 MIX2", NULL, "RX1 MIX2 INP1"},
	{"RX1 MIX2", NULL, "RX1 MIX2 INP2"},
	{"RX2 MIX2", NULL, "RX2 MIX1"},
	{"RX2 MIX2", NULL, "RX2 MIX2 INP1"},
	{"RX2 MIX2", NULL, "RX2 MIX2 INP2"},
	{"RX7 MIX2", NULL, "RX7 MIX1"},
	{"RX7 MIX2", NULL, "RX7 MIX2 INP1"},
	{"RX7 MIX2", NULL, "RX7 MIX2 INP2"},

	{"RX1 CHAIN", NULL, "RX1 MIX2"},
	{"RX2 CHAIN", NULL, "RX2 MIX2"},

	{"CLASS_H_DSM MUX", "DSM_HPHL_RX1", "RX1 CHAIN"},

	{"DAC1", "Switch", "CLASS_H_DSM MUX"},
	{"DAC1", NULL, "RX_BIAS"},
	{"EAR PA", NULL, "DAC1"},
	{"EAR", NULL, "EAR PA"},

	{"HPHL DAC", "Switch", "CLASS_H_DSM MUX"},
	{"HPHL DAC", NULL, "RX_BIAS"},
	{"HPHL DAC", NULL, "LDO_H"},
	{"HPHL", NULL, "HPHL DAC"},
	{"HEADPHONE", NULL, "HPHL"},

	{"HPHR DAC", NULL, "RX2 CHAIN"},
	{"HPHR DAC", NULL, "RX_BIAS"},
	{"HPHR DAC", NULL, "LDO_H"},
	{"HPHR", NULL, "HPHR DAC"},
	{"HEADPHONE", NULL, "HPHR"},

	{"SPK DAC", NULL, "RX7 MIX2"},
	{"SPK DAC", NULL, "RX_BIAS"},
	{"SPK PA", NULL, "SPK DAC"},
	{"SPK_OUT", NULL, "SPK PA"},

	/* Capture paths */
	{"ADC1", NULL, "MCLK"},
	{"ADC2", NULL, "MCLK"},
	{"ADC3", NULL, "MCLK"},
	{"ADC1", NULL, "LDO_H"},
	{"ADC2", NULL, "LDO_H"},
	{"ADC3", NULL, "LDO_H"},
	{"ADC1", NULL, "AMIC1"},
	{"ADC2", NULL, "AMIC2"},
	{"ADC3", NULL, "AMIC3"},
	{"MIC BIAS1 External", NULL, "LDO_H"},
	{"MIC BIAS2 External", NULL, "LDO_H"},
	{"MIC BIAS3 External", NULL, "LDO_H"},
	{"AMIC2", NULL, "MIC BIAS2 External"},
	{"AMIC3", NULL, "MIC BIAS3 External"},

	{"DEC4 MUX", "ADC3", "ADC3"},
	{"DEC5 MUX", "ADC2", "ADC2"},
	{"DEC6 MUX", "ADC1", "ADC1"},
	{"DEC4 MUX", NULL, "CDC_CONN"},
	{"DEC5 MUX", NULL, "CDC_CONN"},
	{"DEC6 MUX", NULL, "CDC_CONN"},

	{"SLIM TX1 MUX", "RMIX7", "RX7 MIX1"},
	{"SLIM TX1 MUX", NULL, "CDC_CONN"},
	{"SLIM TX4 MUX", "DEC4", "DEC4 MUX"},
	{"SLIM TX5 MUX", "DEC5", "DEC5 MUX"},
	{"SLIM TX6 MUX", "DEC6", "DEC6 MUX"},
	{"SLIM TX7 MUX", "DEC4", "DEC4 MUX"},
	{"SLIM TX7 MUX", "DEC5", "DEC5 MUX"},
	{"SLIM TX7 MUX", "DEC6", "DEC6 MUX"},
	{"SLIM TX7 MUX", "RMIX1", "RX1 MIX1"},
	{"SLIM TX7 MUX", "RMIX7", "RX7 MIX1"},
	{"SLIM TX7 MUX", NULL, "CDC_CONN"},
	{"SLIM TX8 MUX", "DEC4", "DEC4 MUX"},
	{"SLIM TX8 MUX", "DEC5", "DEC5 MUX"},
	{"SLIM TX8 MUX", "DEC6", "DEC6 MUX"},

	{"AIF1_CAP Mixer", "SLIM TX1", "SLIM TX1 MUX"},
	{"AIF1_CAP Mixer", "SLIM TX4", "SLIM TX4 MUX"},
	{"AIF1_CAP Mixer", "SLIM TX5", "SLIM TX5 MUX"},
	{"AIF1_CAP Mixer", "SLIM TX6", "SLIM TX6 MUX"},
	{"AIF1_CAP Mixer", "SLIM TX7", "SLIM TX7 MUX"},
	{"AIF1_CAP Mixer", "SLIM TX8", "SLIM TX8 MUX"},
	{"AIF1 CAP", NULL, "AIF1_CAP Mixer"},
};

static int wcd9320_set_interpolator_rate(struct wcd9320_priv *wcd,
					 struct wcd9320_dai_data *dai_data,
					 u32 rate)
{
	u8 rx_fs;
	struct wcd9320_slim_ch *ch;
	static const u16 mix_reg_1[] = {
		TAIKO_A_CDC_CONN_RX1_B1_CTL, TAIKO_A_CDC_CONN_RX2_B1_CTL,
		TAIKO_A_CDC_CONN_RX3_B1_CTL, TAIKO_A_CDC_CONN_RX4_B1_CTL,
		TAIKO_A_CDC_CONN_RX5_B1_CTL, TAIKO_A_CDC_CONN_RX6_B1_CTL,
		TAIKO_A_CDC_CONN_RX7_B1_CTL,
	};
	int j;

	switch (rate) {
	case 8000:   rx_fs = 0x00; break;
	case 16000:  rx_fs = 0x20; break;
	case 32000:  rx_fs = 0x40; break;
	case 48000:  rx_fs = 0x60; break;
	case 96000:  rx_fs = 0x80; break;
	case 192000: rx_fs = 0xA0; break;
	default:     return -EINVAL;
	}

	list_for_each_entry(ch, &dai_data->slim_ch_list, list) {
		u8 inp = ch->shift + 5; /* RX1 starts at index 5 in rx_mix1_text */

		for (j = 0; j < WCD9320_NUM_INTERPOLATORS; j++) {
			unsigned int v1 = 0, v2 = 0;

			regmap_read(wcd->regmap, mix_reg_1[j], &v1);
			regmap_read(wcd->regmap, mix_reg_1[j] + 1, &v2);
			if ((v1 & 0x0F) == inp || ((v1 >> 4) & 0x0F) == inp ||
			    (v2 & 0x0F) == inp) {
				regmap_update_bits(wcd->regmap,
						   TAIKO_A_CDC_RX1_B5_CTL + 8 * j,
						   0xE0, rx_fs);
			}
		}
	}
	return 0;
}

static int wcd9320_set_decimator_rate(struct wcd9320_priv *wcd,
				      struct wcd9320_dai_data *dai_data,
				      u32 rate)
{
	u8 tx_fs;
	struct wcd9320_slim_ch *ch;

	switch (rate) {
	case 8000:   tx_fs = 0x00; break;
	case 16000:  tx_fs = 0x01; break;
	case 32000:  tx_fs = 0x02; break;
	case 48000:  tx_fs = 0x03; break;
	case 96000:  tx_fs = 0x04; break;
	case 192000: tx_fs = 0x05; break;
	default:     return -EINVAL;
	}

	list_for_each_entry(ch, &dai_data->slim_ch_list, list) {
		unsigned int sel = 0;
		int dec = -1;

		if (ch->port < 6) {
			regmap_read(wcd->regmap,
				    TAIKO_A_CDC_CONN_TX_SB_B1_CTL + ch->port, &sel);
			if ((sel & 0x0F) == 0x08)
				dec = ch->port;
		} else if (ch->port >= 6 && ch->port < 10) {
			regmap_read(wcd->regmap,
				    TAIKO_A_CDC_CONN_TX_SB_B1_CTL + ch->port, &sel);
			sel &= 0x1F;
			if (sel >= 0x08 && sel <= 0x11)
				dec = sel - 0x08;
		}
		if (dec >= 0) {
			regmap_update_bits(wcd->regmap,
					   TAIKO_A_CDC_TX1_CLK_FS_CTL + 8 * dec,
					   0x07, tx_fs);
		}
	}
	return 0;
}

static int wcd9320_slim_set_hw_params(struct wcd9320_priv *wcd,
				      struct wcd9320_dai_data *dai_data,
				      int direction)
{
	struct slim_stream_config *cfg = &dai_data->sconfig;
	struct wcd9320_slim_ch *ch;
	u16 payload = 0;
	int i = 0, ret;

	cfg->ch_count = 0;
	cfg->direction = direction;
	cfg->port_mask = 0;

	list_for_each_entry(ch, &dai_data->slim_ch_list, list) {
		cfg->ch_count++;
		payload |= BIT(ch->shift);
		cfg->port_mask |= BIT(ch->port);
	}

	if (!cfg->ch_count)
		return -EINVAL;

	kfree(cfg->chs);
	cfg->chs = kcalloc(cfg->ch_count, sizeof(unsigned int), GFP_KERNEL);
	if (!cfg->chs)
		return -ENOMEM;

	dai_data->active_port_mask = cfg->port_mask;
	{
		unsigned long pmask = cfg->port_mask;
		int pid;
		for_each_set_bit(pid, &pmask, 32) {
			list_for_each_entry(ch, &dai_data->slim_ch_list, list) {
				if (ch->port == pid) {
					cfg->chs[i++] = ch->ch_num;
					break;
				}
			}
		}
	}
	list_for_each_entry(ch, &dai_data->slim_ch_list, list) {
		if (direction == SNDRV_PCM_STREAM_PLAYBACK) {
			u32 port_rx = ch->port - TAIKO_RX_PORT_START_NUMBER;

			ret = regmap_write(wcd->if_regmap,
					   WCD9320_SB_PGD_RX_PORT_MULTI_CH_0(ch->port),
					   payload);
			if (ret)
				goto err;
			ret = regmap_write(wcd->if_regmap,
					   WCD9320_SB_PGD_PORT_RX_CFG(ch->port),
					   WCD9320_SLIM_WATER_MARK_VAL);
			if (ret)
				goto err;
			ret = regmap_update_bits(wcd->if_regmap,
						 TAIKO_SLIM_PGD_PORT_INT_EN0 + (port_rx / 8),
						 BIT(port_rx % 8), BIT(port_rx % 8));
			if (ret)
				goto err;
		} else {
			ret = regmap_write(wcd->if_regmap,
					   WCD9320_SB_PGD_TX_PORT_MULTI_CH_0(ch->port),
					   payload & 0xFF);
			if (ret)
				goto err;
			ret = regmap_write(wcd->if_regmap,
					   WCD9320_SB_PGD_TX_PORT_MULTI_CH_1(ch->port),
					   (payload >> 8) & 0xFF);
			if (ret)
				goto err;
			ret = regmap_write(wcd->if_regmap,
					   WCD9320_SB_PGD_PORT_TX_CFG(ch->port),
					   WCD9320_SLIM_WATER_MARK_VAL);
			if (ret)
				goto err;
			ret = regmap_write(wcd->if_regmap,
					   TAIKO_SLIM_PGD_PORT_INT_TX_EN0 + (ch->port / 8),
					   BIT(ch->port % 8));
			if (ret)
				goto err;
		}
	}

	if (!dai_data->sruntime)
		dai_data->sruntime = slim_stream_allocate(wcd->slim, "WCD9320-SLIM");

	return IS_ERR(dai_data->sruntime) ? PTR_ERR(dai_data->sruntime) : 0;

err:
	kfree(cfg->chs);
	cfg->chs = NULL;
	return ret;
}

static void wcd9320_slim_stop_stream(struct wcd9320_priv *wcd,
				     struct wcd9320_dai_data *dai_data,
				     int stream)
{
	struct wcd9320_slim_ch *ch;

	if (dai_data->slim_started && dai_data->sruntime &&
	    !IS_ERR(dai_data->sruntime)) {
		int r1 = slim_stream_disable(dai_data->sruntime);
		int r2 = slim_stream_unprepare(dai_data->sruntime);
		dev_dbg(wcd->dev, "slim_stop(%s): disable=%d unprepare=%d active_mask=0x%x\n",
			 stream == SNDRV_PCM_STREAM_CAPTURE ? "CAP" : "PB",
			 r1, r2, dai_data->active_port_mask);
		dai_data->slim_started = false;
	}

	{
		unsigned long pmask = dai_data->active_port_mask;
		int pid;
		list_for_each_entry(ch, &dai_data->slim_ch_list, list)
			pmask |= BIT(ch->port);
		for_each_set_bit(pid, &pmask, 32) {
			if (stream == SNDRV_PCM_STREAM_CAPTURE) {
				regmap_write(wcd->if_regmap,
					     WCD9320_SB_PGD_PORT_TX_CFG(pid), 0x00);
				regmap_write(wcd->if_regmap,
					     WCD9320_SB_PGD_TX_PORT_MULTI_CH_0(pid), 0x00);
				regmap_write(wcd->if_regmap,
					     WCD9320_SB_PGD_TX_PORT_MULTI_CH_1(pid), 0x00);
				regmap_update_bits(wcd->if_regmap,
						   TAIKO_SLIM_PGD_PORT_INT_TX_EN0 + (pid / 8),
						   BIT(pid % 8), 0x00);
			} else {
				regmap_write(wcd->if_regmap,
					     WCD9320_SB_PGD_PORT_RX_CFG(pid), 0x00);
				regmap_write(wcd->if_regmap,
					     WCD9320_SB_PGD_RX_PORT_MULTI_CH_0(pid), 0x00);
			}
		}
		if (stream == SNDRV_PCM_STREAM_CAPTURE) {
			regmap_write(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_CLR_TX_0, 0xFF);
			regmap_write(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_CLR_TX_1, 0xFF);
		}
		dai_data->active_port_mask = 0;
	}
}

static int wcd9320_hw_free(struct snd_pcm_substream *substream,
			   struct snd_soc_dai *dai)
{
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(dai->component);
	struct wcd9320_dai_data *dai_data = &wcd->dai[dai->id];

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK && wcd->wire_started) {
		unsigned int st34=0, src61=0, st36=0, src76=0;
		regmap_read(wcd->if_regmap, 0x034, &st34);
		regmap_read(wcd->if_regmap, 0x061, &src61);
		regmap_read(wcd->if_regmap, 0x036, &st36);
		regmap_read(wcd->if_regmap, 0x076, &src76);
		slim_stream_disable(wcd->wire_tx_rt);
		slim_stream_disable(wcd->wire_rx_rt);
		slim_stream_unprepare(wcd->wire_tx_rt);
		slim_stream_unprepare(wcd->wire_rx_rt);
		regmap_write(wcd->if_regmap, WCD9320_SB_PGD_PORT_TX_CFG(6), 0x00);
		regmap_write(wcd->if_regmap, WCD9320_SB_PGD_PORT_RX_CFG(16), 0x00);
		regmap_write(wcd->if_regmap, WCD9320_SB_PGD_PORT_RX_CFG(17), 0x00);
		wcd->wire_started = false;
	}
	wcd9320_slim_stop_stream(wcd, dai_data, substream->stream);
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		regmap_write(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_CLR_TX_0, 0xFF);
	kfree(dai_data->sconfig.chs);
	dai_data->sconfig.chs = NULL;
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK && dai_data->hw_rx_clk) {
		wcd9320_enable_bg_clk(wcd, false);
		dai_data->hw_rx_clk = false;
	}
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE && wcd->hw_tx_clk) {
		regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLK_TX_CLK_EN_B1_CTL, BIT(5), 0x00);
		regmap_update_bits(wcd->regmap, WCD9XXX_A_CDC_CLK_OTHR_CTL, 0x04, 0x00);
		wcd9320_enable_bg_clk(wcd, false);
		wcd->hw_tx_clk = false;
	}

	return 0;
}

static void wcd9320_tx_diag_work_fn(struct work_struct *work)
{
}

static int wcd9320_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(dai->component);
	struct wcd9320_dai_data *dai_data = &wcd->dai[dai->id];
	int ret;

	if (dai_data->slim_started && dai_data->sruntime &&
	    !IS_ERR(dai_data->sruntime)) {
		slim_stream_disable(dai_data->sruntime);
		slim_stream_unprepare(dai_data->sruntime);
		dai_data->slim_started = false;
	}

	dai_data->sconfig.bps = params_width(params);
	dai_data->sconfig.rate = params_rate(params);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		u8 rx_clk_mask = (params_channels(params) >= 2) ? 0x43 : 0x41;
		struct wcd9320_slim_ch *ch;
		u8 sb_fmt = (params_width(params) == 16) ? 0x02 : 0x00;
		unsigned int r3ae = 0;

		if (wire_lb != 2 && !dai_data->hw_rx_clk) {
			wcd9320_enable_bg_clk(wcd, true);
			dai_data->hw_rx_clk = true;
		}
		ret = wcd9320_set_interpolator_rate(wcd, dai_data, params_rate(params));
		if (ret)
			return ret;
		list_for_each_entry(ch, &dai_data->slim_ch_list, list) {
			u32 idx = ch->port - TAIKO_RX_PORT_START_NUMBER;
			if (idx < 4)
				regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CONN_RX_SB_B1_CTL,
						   0x03 << (idx * 2), sb_fmt << (idx * 2));
			else if (idx < 7)
				regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CONN_RX_SB_B2_CTL,
						   0x03 << ((idx - 4) * 2), sb_fmt << ((idx - 4) * 2));
		}
		regmap_read(wcd->regmap, TAIKO_A_CDC_CONN_RX_SB_B1_CTL, &r3ae);
		if (wire_lb != 2) {
			regmap_update_bits(wcd->regmap, WCD9XXX_A_CDC_CLK_OTHR_CTL, 0x04, 0x04);
			regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLK_RX_B1_CTL, rx_clk_mask, rx_clk_mask);
			regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLK_RX_B2_CTL, 0x10, 0x10);
			ret = wcd9320_slim_set_hw_params(wcd, dai_data, substream->stream);
			if (ret) {
				wcd9320_enable_bg_clk(wcd, false);
				dai_data->hw_rx_clk = false;
				return ret;
			}
			dev_dbg(wcd->dev, "hw_params PB: rate=%u width=%u pcm_ch=%u slim_ch=%u port_mask=0x%lx ch0=%u ch1=%u 3ae=0x%02x\n",
				 params_rate(params), params_width(params), params_channels(params),
				 dai_data->sconfig.ch_count, dai_data->sconfig.port_mask,
				 dai_data->sconfig.ch_count > 0 ? dai_data->sconfig.chs[0] : 0,
				 dai_data->sconfig.ch_count > 1 ? dai_data->sconfig.chs[1] : 0,
				 r3ae);
			regmap_write(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_CLR_RX_0, 0xFF);
			if (dai_data->sruntime && !IS_ERR(dai_data->sruntime)) {
				ret = slim_stream_prepare(dai_data->sruntime, &dai_data->sconfig);
				if (!ret) {
					ret = slim_stream_enable(dai_data->sruntime);
					if (ret)
						slim_stream_unprepare(dai_data->sruntime);
					else
						dai_data->slim_started = true;
				}
			}
			if (ret && dai_data->hw_rx_clk) {
				wcd9320_enable_bg_clk(wcd, false);
				dai_data->hw_rx_clk = false;
			}
		}
		if (!ret && wire_lb) {
			static unsigned int ch_134 = 134;
			u32 rx_port = (wire_lb == 2) ? 16 : 17;
			u32 rx_bit = rx_port - 16;
			struct slim_stream_config tx_cfg = {
				.rate = 48000, .bps = 16, .ch_count = 1,
				.direction = SNDRV_PCM_STREAM_CAPTURE,
				.port_mask = BIT(6), .chs = &ch_134,
			};
			struct slim_stream_config rx_cfg = {
				.rate = 48000, .bps = 16, .ch_count = 1,
				.direction = SNDRV_PCM_STREAM_PLAYBACK,
				.port_mask = BIT(rx_port), .chs = &ch_134,
			};
			int rp1, rp2, ren;
			if (!wcd->wire_tx_rt)
				wcd->wire_tx_rt = slim_stream_allocate(wcd->slim, "WCD-WIRE-TX");
			if (!wcd->wire_rx_rt)
				wcd->wire_rx_rt = slim_stream_allocate(wcd->slim, "WCD-WIRE-RX");
			regmap_write(wcd->if_regmap, WCD9320_SB_PGD_TX_PORT_MULTI_CH_0(6), 0x40);
			regmap_write(wcd->if_regmap, WCD9320_SB_PGD_TX_PORT_MULTI_CH_1(6), 0x00);
			regmap_write(wcd->if_regmap, WCD9320_SB_PGD_PORT_TX_CFG(6), 0x05);
			regmap_update_bits(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_TX_EN0, BIT(6), BIT(6));
			regmap_write(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_CLR_TX_0, 0xFF);
			regmap_write(wcd->if_regmap, WCD9320_SB_PGD_RX_PORT_MULTI_CH_0(rx_port), (wire_lb == 2) ? 0x01 : 0x40);
			regmap_write(wcd->if_regmap, WCD9320_SB_PGD_RX_PORT_MULTI_CH_0(rx_port) + 1, 0x00);
			regmap_write(wcd->if_regmap, WCD9320_SB_PGD_PORT_RX_CFG(rx_port), 0x05);
			regmap_update_bits(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_EN0, BIT(rx_bit), BIT(rx_bit));
			regmap_write(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_CLR_RX_0, 0xFF);
			rp1 = slim_stream_prepare(wcd->wire_tx_rt, &tx_cfg);
			rp2 = slim_stream_prepare(wcd->wire_rx_rt, &rx_cfg);
			ren = slim_stream_enable(wcd->wire_rx_rt);
			if (!ren)
				ren = slim_stream_enable(wcd->wire_tx_rt);
			if (!rp1 && !rp2 && !ren)
				wcd->wire_started = true;
		}
		return ret;
	}

	if (!wcd->hw_tx_clk) {
		wcd9320_enable_bg_clk(wcd, true);
		wcd->hw_tx_clk = true;
	}
	regmap_update_bits(wcd->regmap, WCD9XXX_A_CDC_CLK_OTHR_CTL, 0x04, 0x04);
	wcd9320_set_decimator_rate(wcd, dai_data, params_rate(params));
	regmap_write(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_CLR_TX_0, 0xFF);
	ret = wcd9320_slim_set_hw_params(wcd, dai_data, substream->stream);
	if (ret) {
		wcd9320_enable_bg_clk(wcd, false);
		wcd->hw_tx_clk = false;
		return ret;
	}
	if (dai_data->sruntime && !IS_ERR(dai_data->sruntime)) {
		int r_prep, r_en = 0;
		r_prep = slim_stream_prepare(dai_data->sruntime, &dai_data->sconfig);
		if (!r_prep) {
			r_en = slim_stream_enable(dai_data->sruntime);
			if (r_en)
				slim_stream_unprepare(dai_data->sruntime);
			else
				dai_data->slim_started = true;
		}
		ret = r_prep ? r_prep : r_en;
		dev_dbg(wcd->dev, "hw_params CAP: rate=%u ch=%u port_mask=0x%lx ch0=%u prep=%d en=%d\n",
			 params_rate(params), dai_data->sconfig.ch_count,
			 dai_data->sconfig.port_mask,
			 dai_data->sconfig.ch_count > 0 ? dai_data->sconfig.chs[0] : 0,
			 r_prep, r_en);
	}
	if (ret && wcd->hw_tx_clk) {
		wcd9320_enable_bg_clk(wcd, false);
		wcd->hw_tx_clk = false;
	}
	return ret;
}

static int wcd9320_trigger(struct snd_pcm_substream *substream, int cmd,
			   struct snd_soc_dai *dai)
{
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(dai->component);
	struct wcd9320_dai_data *dai_data = &wcd->dai[dai->id];

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
			unsigned int r80 = 0, r88 = 0, r2b4 = 0, r2f4 = 0, if80 = 0, if96 = 0;
			regmap_write(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_CLR_RX_0, 0xFF);
			regmap_read(wcd->regmap, WCD9XXX_A_CDC_CTL, &r80);
			regmap_read(wcd->regmap, WCD9XXX_A_LEAKAGE_CTL, &r88);
			regmap_read(wcd->regmap, TAIKO_A_CDC_RX1_B5_CTL, &r2b4);
			regmap_read(wcd->regmap, TAIKO_A_CDC_RX7_B5_CTL, &r2f4);
			regmap_read(wcd->if_regmap, 0x080, &if80);
			regmap_read(wcd->if_regmap, 0x096, &if96);
			if (wire_lb && wcd->wire_started) {
				regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLK_RX_B1_CTL, 0x43, 0x43);
				regmap_update_bits(wcd->regmap, WCD9XXX_A_CDC_CLK_OTHR_CTL, 0x06, 0x06);
				regmap_write(wcd->regmap, TAIKO_A_CDC_RX1_B5_CTL, 0x78);
				regmap_write(wcd->regmap, TAIKO_A_CDC_RX2_B5_CTL, 0x78);
				regmap_update_bits(wcd->regmap, TAIKO_A_CDC_RX2_B6_CTL, 0x08, 0x08);
				regmap_write(wcd->regmap, TAIKO_A_CDC_RX7_B5_CTL, 0x78);
				if (wire_lb == 1) {
					regmap_write(wcd->regmap, TAIKO_A_CDC_CONN_RX1_B1_CTL, 0x05); /* RX1 -> RMIX1 */
					regmap_write(wcd->regmap, TAIKO_A_CDC_CONN_TX_SB_B7_CTL, 0x41); /* 16b RMIX1 -> SLIM TX7 */
					regmap_write(wcd->regmap, TAIKO_A_CDC_CONN_RX7_B1_CTL, 0x06); /* RX2 -> RX7 MIX1 INP1 */
				} else {
					regmap_write(wcd->regmap, TAIKO_A_CDC_CONN_RX7_B1_CTL, 0x05); /* RX1 -> RX7 MIX1 INP1 */
				}
				regmap_write(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_CLR_RX_0, 0xFF);
				regmap_write(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_CLR_TX_0, 0xFF);
			}
		} else {
			unsigned int r80 = 0, r88 = 0, r24a = 0, r309 = 0, r396 = 0, pre36 = 0, pre76 = 0, pre70 = 0;
			regmap_read(wcd->if_regmap, 0x036, &pre36);
			regmap_read(wcd->if_regmap, 0x076, &pre76);
			regmap_read(wcd->if_regmap, 0x070, &pre70);
			if (tx_test_mode & 4096) {
				regmap_write(wcd->regmap, TAIKO_A_CDC_TX6_MUX_CTL, 0x48);
				regmap_write(wcd->regmap, TAIKO_A_CDC_TX6_VOL_CTL_GAIN, 0x0C);
			}
			regmap_write(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_CLR_TX_0, 0xFF);
			regmap_read(wcd->regmap, WCD9XXX_A_CDC_CTL, &r80);
			regmap_read(wcd->regmap, WCD9XXX_A_LEAKAGE_CTL, &r88);
			regmap_read(wcd->regmap, TAIKO_A_CDC_TX6_CLK_FS_CTL, &r24a);
			regmap_read(wcd->regmap, TAIKO_A_CDC_CLK_TX_CLK_EN_B1_CTL, &r309);
			regmap_read(wcd->regmap, TAIKO_A_CDC_CONN_TX_SB_B7_CTL, &r396);
			{
				unsigned int r153 = 0, r12b = 0, r30c = 0, r248 = 0, r249 = 0, r381 = 0, if118 = 0, if56 = 0;
				regmap_update_bits(wcd->regmap, WCD9XXX_A_CDC_CLK_OTHR_CTL, 0x04, 0x04);
				regmap_read(wcd->regmap, TAIKO_A_CDC_TX_1_GAIN, &r153);
				regmap_read(wcd->regmap, TAIKO_A_MICB_1_CTL, &r12b);
				regmap_read(wcd->regmap, WCD9XXX_A_CDC_CLK_OTHR_CTL, &r30c);
				regmap_read(wcd->regmap, TAIKO_A_CDC_TX6_VOL_CTL_CFG, &r248);
				regmap_read(wcd->regmap, TAIKO_A_CDC_TX6_VOL_CTL_GAIN, &r249);
				regmap_read(wcd->regmap, TAIKO_A_CDC_CONN_TX_B2_CTL, &r381);
				regmap_read(wcd->if_regmap, WCD9320_SB_PGD_TX_PORT_MULTI_CH_0(6), &if118);
				regmap_read(wcd->if_regmap, WCD9320_SB_PGD_PORT_TX_CFG(6), &if56);
				if (tx_test_mode & 1)
					regmap_write(wcd->if_regmap, 0x046, 0x05);
				if (tx_test_mode & 2)
					regmap_write(wcd->regmap, WCD9XXX_A_CDC_CLK_OTHR_CTL, 0x07);
				if (tx_test_mode & 4)
					regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CONN_TX_SB_B7_CTL, 0x60, 0x60);
				{
					unsigned int r300 = 0, r301 = 0, r302 = 0, r303 = 0, r307 = 0, r308 = 0, r309b = 0, r30b = 0, r312 = 0;
					unsigned int if46 = 0, if66 = 0, if76 = 0, if36 = 0;
					regmap_read(wcd->regmap, 0x300, &r300);
					regmap_read(wcd->regmap, 0x301, &r301);
					regmap_read(wcd->regmap, 0x302, &r302);
					regmap_read(wcd->regmap, 0x303, &r303);
					regmap_read(wcd->regmap, 0x307, &r307);
					regmap_read(wcd->regmap, 0x308, &r308);
					regmap_read(wcd->regmap, 0x309, &r309b);
					regmap_read(wcd->regmap, 0x30B, &r30b);
					regmap_read(wcd->regmap, 0x312, &r312);
					regmap_read(wcd->if_regmap, 0x036, &if36);
					regmap_read(wcd->if_regmap, 0x046, &if46);
					regmap_read(wcd->if_regmap, 0x066, &if66);
					regmap_read(wcd->if_regmap, 0x076, &if76);
					regmap_read(wcd->regmap, WCD9XXX_A_CDC_CLK_OTHR_CTL, &r30c);
					regmap_read(wcd->regmap, TAIKO_A_CDC_CONN_TX_SB_B7_CTL, &r396);
					{
				unsigned int r314 = 0, r3e3 = 0, r3b2 = 0;
				regmap_read(wcd->regmap, TAIKO_A_CDC_CLK_POWER_CTL, &r314);
				regmap_read(wcd->regmap, TAIKO_A_CDC_MAD_AUDIO_CTL_2, &r3e3);
				regmap_read(wcd->regmap, TAIKO_A_CDC_CONN_MAD, &r3b2);
			}

				}
			schedule_delayed_work(&wcd->tx_diag_work, msecs_to_jiffies(400));
			}
		}
		if (!dai_data->slim_started) {
			int r_hw = 0, r_prep = -1, r_en = -1;

			if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
				if (dai_data->sconfig.rate)
					wcd9320_set_decimator_rate(wcd, dai_data,
								   dai_data->sconfig.rate);
				regmap_write(wcd->if_regmap,
					     TAIKO_SLIM_PGD_PORT_INT_CLR_TX_0,
					     0xFF);
				r_hw = wcd9320_slim_set_hw_params(wcd, dai_data,
								  SNDRV_PCM_STREAM_CAPTURE);
			}
			if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK && wire_lb != 2) {
				unsigned int c30c = 0, c30f = 0, c310 = 0, c311 = 0, c313 = 0, c38e = 0, c3ae = 0;
				unsigned int pre80 = 0, pre60 = 0;
				regmap_update_bits(wcd->regmap, WCD9XXX_A_CDC_CLK_OTHR_CTL, 0x04, 0x04);
				regmap_update_bits(wcd->regmap, TAIKO_A_CDC_CLK_RX_B2_CTL, 0x10, 0x10);
				regmap_read(wcd->regmap, WCD9XXX_A_CDC_CLK_OTHR_CTL, &c30c);
				regmap_read(wcd->regmap, TAIKO_A_CDC_CLK_RX_B1_CTL, &c30f);
				regmap_read(wcd->regmap, TAIKO_A_CDC_CLK_RX_B2_CTL, &c310);
				regmap_read(wcd->regmap, TAIKO_A_CDC_CLK_MCLK_CTL, &c311);
				regmap_read(wcd->regmap, TAIKO_A_CDC_CLK_OTHR_RESET_B1_CTL, &c313);
				regmap_read(wcd->regmap, TAIKO_A_CDC_CONN_RX7_B1_CTL, &c38e);
				regmap_read(wcd->regmap, TAIKO_A_CDC_CONN_RX_SB_B1_CTL, &c3ae);
				r_hw = wcd9320_slim_set_hw_params(wcd, dai_data, SNDRV_PCM_STREAM_PLAYBACK);
				regmap_write(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_CLR_RX_0, 0xFF);
				regmap_read(wcd->if_regmap, 0x080, &pre80);
				regmap_read(wcd->if_regmap, 0x060, &pre60);
			}
			if (!r_hw && dai_data->sruntime &&
			    !IS_ERR(dai_data->sruntime) &&
			    !(substream->stream == SNDRV_PCM_STREAM_PLAYBACK && wire_lb == 2)) {
				r_prep = slim_stream_prepare(dai_data->sruntime,
							     &dai_data->sconfig);
				r_en = slim_stream_enable(dai_data->sruntime);
				if (!r_prep && !r_en)
					dai_data->slim_started = true;
				if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
					unsigned int post80 = 0, post60 = 0;
					regmap_read(wcd->if_regmap, 0x080, &post80);
					regmap_read(wcd->if_regmap, 0x060, &post60);
				}
			}
			if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
				unsigned int clk_311 = 0, dec_30a = 0;
				unsigned int adc_153 = 0, tx6_24c = 0;
				unsigned int cfg56 = 0, st36 = 0, src76 = 0;

				regmap_read(wcd->regmap,
					    WCD9XXX_A_CDC_CLK_MCLK_CTL, &clk_311);
				regmap_read(wcd->regmap,
					    TAIKO_A_CDC_CLK_TX_CLK_EN_B1_CTL, &dec_30a);
				regmap_read(wcd->regmap,
					    TAIKO_A_CDC_TX_1_GAIN, &adc_153);
				regmap_read(wcd->regmap,
					    TAIKO_A_CDC_TX1_CLK_FS_CTL + 8 * 5, &tx6_24c);
				regmap_read(wcd->if_regmap,
					    WCD9320_SB_PGD_PORT_TX_CFG(6), &cfg56);
				regmap_read(wcd->if_regmap,
					    TAIKO_SLIM_PGD_PORT_INT_STATUS_TX_0, &st36);
				regmap_read(wcd->if_regmap,
					    TAIKO_SLIM_PGD_PORT_INT_TX_SOURCE0 + 6, &src76);
				{
					unsigned int r381 = 0, r3a9 = 0, r249 = 0, r24a = 0, r24b = 0;
					unsigned int r154 = 0, r158 = 0, r12b = 0;
					unsigned int if118 = 0, if119 = 0, if32 = 0;

					regmap_read(wcd->regmap, TAIKO_A_CDC_CONN_TX_B2_CTL, &r381);
					regmap_read(wcd->regmap, TAIKO_A_CDC_CONN_TX_SB_B7_CTL, &r3a9);
					regmap_read(wcd->regmap, TAIKO_A_CDC_TX6_VOL_CTL_GAIN, &r249);
					regmap_read(wcd->regmap, TAIKO_A_CDC_TX6_VOL_CTL_CFG, &r24a);
					regmap_read(wcd->regmap, TAIKO_A_CDC_TX6_MUX_CTL, &r24b);
					regmap_read(wcd->regmap, TAIKO_A_TX_1_2_TEST_EN, &r154);
					regmap_read(wcd->regmap, TAIKO_A_TX_1_2_TEST_CTL, &r158);
					regmap_read(wcd->regmap, TAIKO_A_MICB_1_CTL, &r12b);
					regmap_read(wcd->if_regmap, WCD9320_SB_PGD_TX_PORT_MULTI_CH_0(6), &if118);
					regmap_read(wcd->if_regmap, WCD9320_SB_PGD_TX_PORT_MULTI_CH_1(6), &if119);
					regmap_read(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_TX_EN0, &if32);
					{
						unsigned int r308 = 0, r30c = 0, r127 = 0;
						regmap_read(wcd->regmap, TAIKO_A_CDC_CLK_POWER_CTL, &r308);
						regmap_read(wcd->regmap, WCD9XXX_A_CDC_CLK_OTHR_CTL, &r30c);
						regmap_read(wcd->regmap, TAIKO_A_LDO_H_MODE_1, &r127);
					}
				}
			} else {
				unsigned int r1bc = 0, r1bd = 0, r30f = 0, r311 = 0, r314 = 0, r2b5 = 0;
				unsigned int if40 = 0, if180 = 0, if34 = 0, if60 = 0;
				regmap_read(wcd->regmap, TAIKO_A_RX_EAR_EN, &r1bc);
				regmap_read(wcd->regmap, TAIKO_A_RX_EAR_GAIN, &r1bd);
				regmap_read(wcd->regmap, TAIKO_A_CDC_CLK_RX_B1_CTL, &r30f);
				regmap_read(wcd->regmap, WCD9XXX_A_CDC_CLK_MCLK_CTL, &r311);
				regmap_read(wcd->regmap, TAIKO_A_CDC_CLK_POWER_CTL, &r314);
				regmap_read(wcd->regmap, TAIKO_A_CDC_RX1_B6_CTL, &r2b5);
				regmap_read(wcd->if_regmap, WCD9320_SB_PGD_PORT_RX_CFG(16), &if40);
				regmap_read(wcd->if_regmap, WCD9320_SB_PGD_RX_PORT_MULTI_CH_0(16), &if180);
				regmap_read(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_STATUS_RX_0, &if34);
				regmap_read(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_RX_SOURCE0, &if60);
				{
					unsigned int r000 = 0, r101 = 0, r102 = 0;
					regmap_read(wcd->regmap, TAIKO_A_CHIP_CTL, &r000);
					regmap_read(wcd->regmap, WCD9XXX_A_CLK_BUFF_EN1, &r101);
					regmap_read(wcd->regmap, WCD9XXX_A_CLK_BUFF_EN2, &r102);
					{
						unsigned int bg = 0, ldoh = 0, b1 = 0, ncp = 0, rxb = 0;
						regmap_read(wcd->regmap, WCD9XXX_A_BIAS_CENTRAL_BG_CTL, &bg);
						regmap_read(wcd->regmap, TAIKO_A_LDO_H_MODE_1, &ldoh);
						regmap_read(wcd->regmap, WCD9XXX_A_BUCK_MODE_1, &b1);
						regmap_read(wcd->regmap, WCD9XXX_A_NCP_EN, &ncp);
						regmap_read(wcd->regmap, WCD9XXX_A_RX_COM_BIAS, &rxb);
						{
							unsigned int v1b = 0, v1v = 0, v7b = 0, v7v = 0, rdac = 0, rst = 0, c1 = 0, c7 = 0, spke = 0, spkg = 0, ears = 0;
							regmap_read(wcd->regmap, TAIKO_A_CDC_RX1_VOL_CTL_B1_CTL, &v1b);
							regmap_read(wcd->regmap, TAIKO_A_CDC_RX1_VOL_CTL_B2_CTL, &v1v);
							regmap_read(wcd->regmap, TAIKO_A_CDC_RX7_VOL_CTL_B1_CTL, &v7b);
							regmap_read(wcd->regmap, TAIKO_A_CDC_RX7_VOL_CTL_B2_CTL, &v7v);
							regmap_read(wcd->regmap, TAIKO_A_CDC_CLK_RDAC_CLK_EN_CTL, &rdac);
							regmap_read(wcd->regmap, TAIKO_A_CDC_CLK_RX_RESET_CTL, &rst);
							regmap_read(wcd->regmap, TAIKO_A_CDC_CONN_RX1_B1_CTL, &c1);
							regmap_read(wcd->regmap, TAIKO_A_CDC_CONN_RX7_B1_CTL, &c7);
							regmap_read(wcd->regmap, TAIKO_A_SPKR_DRV_EN, &spke);
							regmap_read(wcd->regmap, TAIKO_A_SPKR_DRV_GAIN, &spkg);
							regmap_read(wcd->regmap, TAIKO_A_RX_EAR_STATUS, &ears);

						}
					}
				}
			}
		}
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
			unsigned int st36 = 0, src76 = 0;
			cancel_delayed_work(&wcd->tx_diag_work);
			regmap_read(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_STATUS_TX_0, &st36);
			regmap_read(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_TX_SOURCE0 + 6, &src76);
		} else {
			unsigned int st34 = 0, src60 = 0, src66 = 0;
			regmap_read(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_STATUS_RX_0, &st34);
			regmap_read(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_RX_SOURCE0, &src60);
			regmap_read(wcd->if_regmap, TAIKO_SLIM_PGD_PORT_INT_RX_SOURCE0 + 6, &src66);
		}
		wcd9320_slim_stop_stream(wcd, dai_data, substream->stream);
		break;
	default:
		break;
	}
	return 0;
}

static int wcd9320_set_channel_map(struct snd_soc_dai *dai,
				   unsigned int tx_num, const unsigned int *tx_slot,
				   unsigned int rx_num, const unsigned int *rx_slot)
{
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(dai->component);
	int i;

	if (!tx_slot || !rx_slot)
		return -EINVAL;

	wcd->num_rx_port = min_t(unsigned int, rx_num, TAIKO_RX_MAX);
	for (i = 0; i < wcd->num_rx_port; i++) {
		wcd->rx_chs[i].ch_num = rx_slot[i];
		INIT_LIST_HEAD(&wcd->rx_chs[i].list);
	}

	wcd->num_tx_port = min_t(unsigned int, tx_num, TAIKO_TX_MAX);
	for (i = 0; i < wcd->num_tx_port; i++) {
		wcd->tx_chs[i].ch_num = tx_slot[i];
		INIT_LIST_HEAD(&wcd->tx_chs[i].list);
	}
	return 0;
}

static int wcd9320_get_channel_map(const struct snd_soc_dai *dai,
				   unsigned int *tx_num, unsigned int *tx_slot,
				   unsigned int *rx_num, unsigned int *rx_slot)
{
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(dai->component);
	struct wcd9320_slim_ch *ch;
	int i = 0;

	switch (dai->id) {
	case AIF1_PB:
	case AIF2_PB:
	case AIF3_PB:
		if (!rx_slot || !rx_num)
			return -EINVAL;
		list_for_each_entry(ch, &wcd->dai[dai->id].slim_ch_list, list)
			rx_slot[i++] = ch->ch_num;
		*rx_num = i;
		break;
	case AIF1_CAP:
	case AIF2_CAP:
	case AIF3_CAP:
		if (!tx_slot || !tx_num)
			return -EINVAL;
		list_for_each_entry(ch, &wcd->dai[dai->id].slim_ch_list, list)
			tx_slot[i++] = ch->ch_num;
		*tx_num = i;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct snd_soc_dai_ops wcd9320_dai_ops = {
	.hw_params = wcd9320_hw_params,
	.hw_free = wcd9320_hw_free,
	.trigger = wcd9320_trigger,
	.set_channel_map = wcd9320_set_channel_map,
	.get_channel_map = wcd9320_get_channel_map,
};

static struct snd_soc_dai_driver wcd9320_slim_dais[] = {
	[0] = {
		.name = "wcd9320_rx1",
		.id = AIF1_PB,
		.playback = {
			.stream_name = "AIF1 Playback",
			.rates = WCD9320_RATES_MASK,
			.formats = WCD9320_FORMATS_S16_S24_LE,
			.rate_min = 8000,
			.rate_max = 192000,
			.channels_min = 1,
			.channels_max = 2,
		},
		.ops = &wcd9320_dai_ops,
	},
	[1] = {
		.name = "wcd9320_tx1",
		.id = AIF1_CAP,
		.capture = {
			.stream_name = "AIF1 Capture",
			.rates = WCD9320_RATES_MASK,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.rate_min = 8000,
			.rate_max = 192000,
			.channels_min = 1,
			.channels_max = 4,
		},
		.ops = &wcd9320_dai_ops,
	},
	[2] = {
		.name = "wcd9320_rx2",
		.id = AIF2_PB,
		.playback = {
			.stream_name = "AIF2 Playback",
			.rates = WCD9320_RATES_MASK,
			.formats = WCD9320_FORMATS_S16_S24_LE,
			.rate_min = 8000,
			.rate_max = 192000,
			.channels_min = 1,
			.channels_max = 2,
		},
		.ops = &wcd9320_dai_ops,
	},
	[3] = {
		.name = "wcd9320_tx2",
		.id = AIF2_CAP,
		.capture = {
			.stream_name = "AIF2 Capture",
			.rates = WCD9320_RATES_MASK,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.rate_min = 8000,
			.rate_max = 192000,
			.channels_min = 1,
			.channels_max = 4,
		},
		.ops = &wcd9320_dai_ops,
	},
	[4] = {
		.name = "wcd9320_rx3",
		.id = AIF3_PB,
		.playback = {
			.stream_name = "AIF3 Playback",
			.rates = WCD9320_RATES_MASK,
			.formats = WCD9320_FORMATS_S16_S24_LE,
			.rate_min = 8000,
			.rate_max = 192000,
			.channels_min = 1,
			.channels_max = 2,
		},
		.ops = &wcd9320_dai_ops,
	},
	[5] = {
		.name = "wcd9320_tx3",
		.id = AIF3_CAP,
		.capture = {
			.stream_name = "AIF3 Capture",
			.rates = WCD9320_RATES_MASK,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.rate_min = 8000,
			.rate_max = 48000,
			.channels_min = 1,
			.channels_max = 2,
		},
		.ops = &wcd9320_dai_ops,
	},
};

static int wcd9320_bring_up(struct wcd9320_priv *wcd)
{
	struct regmap *rm = wcd->regmap;
	unsigned int id[4] = {0}, ver = 0;
	int i, ret;

	ret = regmap_write(rm, WCD9XXX_A_LEAKAGE_CTL, 0x04);
	if (ret)
		return ret;
	regmap_write(rm, WCD9XXX_A_CDC_CTL, 0x00);
	usleep_range(5000, 6000);
	regmap_write(rm, WCD9XXX_A_CDC_CTL, 0x03);
	regmap_write(rm, WCD9XXX_A_LEAKAGE_CTL, 0x03);

	for (i = 0; i < 4; i++)
		regmap_read(rm, WCD9XXX_A_CHIP_ID_BYTE_0 + i, &id[i]);
	regmap_read(rm, WCD9XXX_A_CHIP_VERSION, &ver);

	wcd->chip_version = (ver & 0x1F) ? (ver & 0x1F) : ((ver >> 5) & 0x07);
	wcd->is_v1 = (wcd->chip_version == 0 && id[3] == 0x00);
	dev_info(wcd->dev, "WCD9320 ID: %02x:%02x:%02x:%02x ver=0x%02x (%s)\n",
		 id[0], id[1], id[2], id[3], ver, wcd->is_v1 ? "v1.0" : "v2.0");

	for (i = 0; i < ARRAY_SIZE(wcd9320_defaults); i++)
		regmap_write(rm, wcd9320_defaults[i].reg, wcd9320_defaults[i].val);

	for (i = 0; i < ARRAY_SIZE(wcd9320_v2_defaults); i++)
		regmap_write(rm, wcd9320_v2_defaults[i].reg, wcd9320_v2_defaults[i].val);

	for (i = 0; i < ARRAY_SIZE(wcd9320_init_vals); i++)
		regmap_update_bits(rm, wcd9320_init_vals[i].reg,
				   wcd9320_init_vals[i].mask,
				   wcd9320_init_vals[i].val);

	/* 9.6 MHz MCLK mode */
	regmap_update_bits(rm, TAIKO_A_CHIP_CTL, 0x06, 0x02);

	/* Configure LDOH=3.0V and CFILT1=1.8V, CFILT2=2.7V, CFILT3=2.7V */
	regmap_update_bits(rm, TAIKO_A_LDO_H_MODE_1, 0x0C, 0x0C);
	regmap_update_bits(rm, TAIKO_A_MICB_CFILT_1_VAL, 0xFC, (24 << 2));
	regmap_update_bits(rm, TAIKO_A_MICB_CFILT_2_VAL, 0xFC, (38 << 2));
	regmap_update_bits(rm, TAIKO_A_MICB_CFILT_3_VAL, 0xFC, (38 << 2));
	regmap_update_bits(rm, TAIKO_A_MICB_1_CTL, 0x7E, (0 << 5));
	regmap_update_bits(rm, TAIKO_A_MICB_2_CTL, 0x7E, (1 << 5));
	regmap_update_bits(rm, TAIKO_A_MICB_3_CTL, 0x7E, (2 << 5));
	regmap_update_bits(rm, TAIKO_A_MICB_4_CTL, 0x7E, (2 << 5));

	return 0;
}

static int wcd9320_codec_probe(struct snd_soc_component *comp)
{
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);

	wcd->component = comp;
	snd_soc_component_init_regmap(comp, wcd->regmap);
	return 0;
}

static int wcd9320_codec_set_sysclk(struct snd_soc_component *comp,
				    int clk_id, int source,
				    unsigned int freq, int dir)
{
	struct wcd9320_priv *wcd = snd_soc_component_get_drvdata(comp);

	wcd->mclk_rate = freq;
	if (freq == WCD9320_MCLK_CLK_9P6MHZ)
		snd_soc_component_update_bits(comp, TAIKO_A_CHIP_CTL, 0x06, 0x02);
	else if (freq == WCD9320_MCLK_CLK_12P288MHZ)
		snd_soc_component_update_bits(comp, TAIKO_A_CHIP_CTL, 0x06, 0x00);

	return wcd->mclk ? clk_set_rate(wcd->mclk, freq) : 0;
}

static const struct snd_soc_component_driver wcd9320_component_drv = {
	.probe = wcd9320_codec_probe,
	.set_sysclk = wcd9320_codec_set_sysclk,
	.controls = wcd9320_snd_controls,
	.num_controls = ARRAY_SIZE(wcd9320_snd_controls),
	.dapm_widgets = wcd9320_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(wcd9320_dapm_widgets),
	.dapm_routes = wcd9320_audio_map,
	.num_dapm_routes = ARRAY_SIZE(wcd9320_audio_map),
	.endianness = 1,
};

static int wcd9320_slim_probe(struct slim_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct wcd9320_priv *wcd;
	int i, ret;

	/* Interface device has dev_index == 0; PGD codec device has dev_index == 1 */
	if (sdev->e_addr.dev_index == 0)
		return 0;

	wcd = devm_kzalloc(dev, sizeof(*wcd), GFP_KERNEL);
	if (!wcd)
		return -ENOMEM;

	wcd->dev = dev;
	wcd->slim = sdev;
	wcd->mclk_rate = WCD9320_MCLK_CLK_9P6MHZ;
	mutex_init(&wcd->clk_lock);
	INIT_DELAYED_WORK(&wcd->tx_diag_work, wcd9320_tx_diag_work_fn);

	memcpy(wcd->rx_chs, wcd9320_rx_chs_init, sizeof(wcd->rx_chs));
	memcpy(wcd->tx_chs, wcd9320_tx_chs_init, sizeof(wcd->tx_chs));
	for (i = 0; i < TAIKO_RX_MAX; i++)
		INIT_LIST_HEAD(&wcd->rx_chs[i].list);
	for (i = 0; i < TAIKO_TX_MAX; i++)
		INIT_LIST_HEAD(&wcd->tx_chs[i].list);
	for (i = 0; i < WCD9320_NUM_DAIS; i++)
		INIT_LIST_HEAD(&wcd->dai[i].slim_ch_list);

	for (i = 0; i < ARRAY_SIZE(wcd9320_supply_names); i++)
		wcd->supplies[i].supply = wcd9320_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(wcd9320_supply_names),
				      wcd->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get WCD9320 supplies\n");

	ret = regulator_bulk_enable(ARRAY_SIZE(wcd9320_supply_names), wcd->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable WCD9320 supplies\n");

	wcd->spkdrv_reg = devm_regulator_get_optional(dev, "vdd-spkdrv");
	if (IS_ERR(wcd->spkdrv_reg)) {
		if (PTR_ERR(wcd->spkdrv_reg) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		wcd->spkdrv_reg = NULL;
	}

	wcd->mclk = devm_clk_get_optional(dev, "mclk");
	if (IS_ERR(wcd->mclk))
		return dev_err_probe(dev, PTR_ERR(wcd->mclk), "Failed to get mclk\n");
	if (wcd->mclk)
		clk_set_rate(wcd->mclk, wcd->mclk_rate);
	dev_info(dev, "WCD9320 mclk=%p rate=%lu\n",
		 wcd->mclk, wcd->mclk ? clk_get_rate(wcd->mclk) : 0UL);

	wcd->mainmic_bias_gpio = devm_gpiod_get_optional(dev, "mainmic-bias",
							 GPIOD_OUT_LOW);
	wcd->earmic_bias_gpio = devm_gpiod_get_optional(dev, "earmic-bias",
							GPIOD_OUT_LOW);
	if (IS_ERR(wcd->mainmic_bias_gpio))
		return dev_err_probe(dev, PTR_ERR(wcd->mainmic_bias_gpio),
				     "Failed to get mainmic-bias gpio\n");

	wcd->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(wcd->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(wcd->reset_gpio),
				     "Failed to get reset gpio\n");

	if (wcd->reset_gpio) {
		gpiod_set_value_cansleep(wcd->reset_gpio, 0);
		msleep(20);
		gpiod_set_value_cansleep(wcd->reset_gpio, 1);
		msleep(20);
	}

	dev_set_drvdata(dev, wcd);
	return 0;
}

static int wcd9320_slim_status(struct slim_device *sdev,
			       enum slim_device_status status)
{
	struct device *dev = &sdev->dev;
	struct wcd9320_priv *wcd = dev_get_drvdata(dev);
	struct device_node *ifc_np;
	int ret;

	if (sdev->e_addr.dev_index == 0 || !wcd)
		return 0;

	if (status != SLIM_DEVICE_STATUS_UP)
		return 0;

	if (wcd->regmap)
		return 0;

	ifc_np = of_parse_phandle(dev->of_node, "slim-ifc-dev", 0);
	if (!ifc_np) {
		dev_err(dev, "Missing slim-ifc-dev phandle\n");
		return -EINVAL;
	}

	wcd->slim_ifc = of_slim_get_device(sdev->ctrl, ifc_np);
	of_node_put(ifc_np);
	if (!wcd->slim_ifc) {
		dev_err(dev, "Failed to find SLIM interface device\n");
		return -ENODEV;
	}

	ret = slim_get_logical_addr(wcd->slim_ifc);
	if (ret) {
		dev_err(dev, "Failed to get IFD logical address: %d\n", ret);
		return ret;
	}

	wcd->regmap = devm_regmap_init(dev, NULL, sdev, &wcd9320_regmap_config);
	if (IS_ERR(wcd->regmap))
		return PTR_ERR(wcd->regmap);

	wcd->if_regmap = devm_regmap_init(dev, NULL, wcd->slim_ifc,
					  &wcd9320_ifc_regmap_config);
	if (IS_ERR(wcd->if_regmap))
		return PTR_ERR(wcd->if_regmap);

	{
		unsigned int if20 = 0, if21 = 0;
		regmap_read(wcd->if_regmap, 0x020, &if20);
		regmap_read(wcd->if_regmap, 0x021, &if21);
	}
	ret = wcd9320_bring_up(wcd);
	if (ret) {
		dev_err(dev, "WCD9320 bringup failed: %d\n", ret);
		return ret;
	}

	return devm_snd_soc_register_component(dev, &wcd9320_component_drv,
					       wcd9320_slim_dais,
					       ARRAY_SIZE(wcd9320_slim_dais));
}

static const struct slim_device_id wcd9320_slim_id[] = {
	{ 0x0217, 0x00A0, 1, 0 },
	{ 0x0217, 0x00A0, 0, 0 },
	{}
};
MODULE_DEVICE_TABLE(slim, wcd9320_slim_id);

static struct slim_driver wcd9320_slim_driver = {
	.driver = {
		.name = "wcd9320-slim",
	},
	.probe = wcd9320_slim_probe,
	.device_status = wcd9320_slim_status,
	.id_table = wcd9320_slim_id,
};
module_slim_driver(wcd9320_slim_driver);

MODULE_DESCRIPTION("Qualcomm WCD9320 (Taiko) SLIMbus codec driver");
MODULE_LICENSE("GPL");
