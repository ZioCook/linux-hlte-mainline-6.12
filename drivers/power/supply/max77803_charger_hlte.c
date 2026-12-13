// SPDX-License-Identifier: GPL-2.0-only
/*
 * MAX77803 PMIC / Charger / MUIC driver for Samsung Galaxy Note 3 (hlte)
 *
 * Manages PMIC/Charger (0x66), MUIC (0x25), extcon cable events (USB/CDP/DCP/OTG),
 * CHGIN input current UVLO ramp, 4.35V CV float regulation, and shared PMIC register
 * access for the haptic vibrator (LSCNFG).
 */

#include <linux/delay.h>
#include <linux/extcon-provider.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/mfd/max77803-hlte.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#define MAX77803_MUIC_I2C_ADDR		0x25

/* PMIC / TOPSYS registers (slave 0x66) */
#define MAX77803_REG_PMIC_ID1		0x20
#define MAX77803_REG_PMIC_ID2		0x21
#define MAX77803_REG_INTSRC		0x22
#define MAX77803_REG_INTSRC_MASK	0x23
#define MAX77803_REG_TOPSYS_INT		0x24
#define MAX77803_REG_TOPSYS_INT_MASK	0x26
#define MAX77803_REG_LSCNFG		0x2B

#define MAX77803_IRQSRC_CHG		BIT(0)
#define MAX77803_IRQSRC_TOP		BIT(1)
#define MAX77803_IRQSRC_FLASH		BIT(2)
#define MAX77803_IRQSRC_MUIC		BIT(3)

/* Charger registers (slave 0x66) */
#define MAX77803_REG_CHG_INT		0xB0
#define MAX77803_REG_CHG_INT_MASK	0xB1
#define MAX77803_REG_CHG_INT_OK		0xB2
#define MAX77803_REG_CHG_DTLS_00	0xB3
#define MAX77803_REG_CHG_DTLS_01	0xB4
#define MAX77803_REG_CHG_DTLS_02	0xB5
#define MAX77803_REG_CHG_CNFG_00	0xB7
#define MAX77803_REG_CHG_CNFG_01	0xB8
#define MAX77803_REG_CHG_CNFG_02	0xB9
#define MAX77803_REG_CHG_CNFG_03	0xBA
#define MAX77803_REG_CHG_CNFG_04	0xBB
#define MAX77803_REG_CHG_CNFG_06	0xBD
#define MAX77803_REG_CHG_CNFG_09	0xC0
#define MAX77803_REG_CHG_CNFG_12	0xC3

#define MAX77803_CHG_INT_BYP		BIT(0)
#define MAX77803_CHG_INT_BATP		BIT(2)
#define MAX77803_CHG_INT_BAT		BIT(3)
#define MAX77803_CHG_INT_CHG		BIT(4)
#define MAX77803_CHG_INT_WCIN		BIT(5)
#define MAX77803_CHG_INT_CHGIN		BIT(6)

#define MAX77803_CHG_OK_BYP		BIT(0)
#define MAX77803_CHG_OK_BATP		BIT(2)
#define MAX77803_CHG_OK_BAT		BIT(3)
#define MAX77803_CHG_OK_CHG		BIT(4)
#define MAX77803_CHG_OK_WCIN		BIT(5)
#define MAX77803_CHG_OK_CHGIN		BIT(6)

#define MAX77803_DTLS00_CHGIN_MASK	GENMASK(6, 5)
#define MAX77803_DTLS00_CHGIN_SHIFT	5
#define MAX77803_CHGIN_VALID		0x03
#define MAX77803_CHGIN_OVLO		0x02

#define MAX77803_DTLS01_CHG_MASK	GENMASK(3, 0)
#define MAX77803_DTLS01_BAT_MASK	GENMASK(6, 4)
#define MAX77803_DTLS01_BAT_SHIFT	4
#define MAX77803_DTLS02_BYP_OVERCUR	BIT(0)

#define MAX77803_CNFG00_CHGR		BIT(0)
#define MAX77803_CNFG00_OTG		BIT(1)
#define MAX77803_CNFG00_BUCK		BIT(2)
#define MAX77803_CNFG00_BOOST		BIT(3)
#define MAX77803_CNFG00_DIS_MUIC_CTRL	BIT(5)

#define MAX77803_CNFG02_CC_MASK		GENMASK(5, 0)
#define MAX77803_CNFG02_OTG_ILIM_900MA	BIT(7)
#define MAX77803_CNFG04_CV_MASK		GENMASK(4, 0)
#define MAX77803_CNFG04_CV_4350MV	0x1D
#define MAX77803_CNFG06_CHGPROT_MASK	GENMASK(3, 2)
#define MAX77803_CNFG06_UNLOCK		0x0C
#define MAX77803_CNFG09_ILIM_MASK	GENMASK(6, 0)
#define MAX77803_CNFG12_CHGINSEL	BIT(5)

/* MUIC registers (slave 0x25) */
#define MAX77803_MUIC_REG_ID		0x00
#define MAX77803_MUIC_REG_INT1		0x01
#define MAX77803_MUIC_REG_INT2		0x02
#define MAX77803_MUIC_REG_INT3		0x03
#define MAX77803_MUIC_REG_STATUS1	0x04
#define MAX77803_MUIC_REG_STATUS2	0x05
#define MAX77803_MUIC_REG_STATUS3	0x06
#define MAX77803_MUIC_REG_INTMASK1	0x07
#define MAX77803_MUIC_REG_INTMASK2	0x08
#define MAX77803_MUIC_REG_INTMASK3	0x09
#define MAX77803_MUIC_REG_CTRL1		0x0C
#define MAX77803_MUIC_REG_CTRL3		0x0E

#define MAX77803_STATUS1_ADC_MASK	GENMASK(4, 0)
#define MAX77803_STATUS1_ADC1K		BIT(7)
#define MAX77803_STATUS2_CHGTYP_MASK	GENMASK(2, 0)
#define MAX77803_STATUS2_VBVOLT		BIT(6)

#define MAX77803_CTRL1_SW_MASK		GENMASK(5, 0)
#define MAX77803_CTRL1_SW_OPEN		0x00
#define MAX77803_CTRL1_SW_AP_USB	((1 << 3) | 1)

/* ADC / CHGTYP values */
#define MAX77803_ADC_GND		0x00
#define MAX77803_ADC_JIG_USB_OFF	0x18
#define MAX77803_ADC_JIG_USB_ON		0x19
#define MAX77803_ADC_OPEN		0x1F

enum max77803_chgtyp {
	CHGTYP_NO_VOLTAGE = 0,
	CHGTYP_USB = 1,
	CHGTYP_CDP = 2,
	CHGTYP_DCP = 3,
	CHGTYP_500MA = 4,
	CHGTYP_1A = 5,
	CHGTYP_RFU = 6,
	CHGTYP_DB_100MA = 7,
};

struct max77803_hlte {
	struct device *dev;
	struct i2c_client *pmic_client;
	struct i2c_client *muic_client;
	struct regmap *pmic_regmap;
	struct regmap *muic_regmap;
	struct extcon_dev *edev;
	struct power_supply *psy;
	struct power_supply_desc psy_desc;
	struct mutex lock;

	int irq;
	u8 pmic_ver;
	u32 input_step_ma;
	u32 cc_step_ua;
	u32 float_uv;
	u32 input_limit_ua;
	u32 charge_current_ua;
	enum power_supply_usb_type usb_type;
	bool otg_boost;
};

static DEFINE_MUTEX(max77803_global_lock);
static struct max77803_hlte *max77803_global_dev;

static const unsigned int max77803_extcon_cables[] = {
	EXTCON_USB,
	EXTCON_USB_HOST,
	EXTCON_CHG_USB_SDP,
	EXTCON_CHG_USB_DCP,
	EXTCON_CHG_USB_CDP,
	EXTCON_CHG_USB_FAST,
	EXTCON_CHG_USB_SLOW,
	EXTCON_JIG,
	EXTCON_NONE,
};

static const struct regmap_config max77803_pmic_regmap_cfg = {
	.name = "max77803-pmic",
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xCF,
};

static const struct regmap_config max77803_muic_regmap_cfg = {
	.name = "max77803-muic",
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x1F,
};

int max77803_hlte_pmic_read(struct i2c_adapter *adap, u8 reg, u8 *val)
{
	struct max77803_hlte *chip;
	unsigned int rval = 0;
	int ret;

	mutex_lock(&max77803_global_lock);
	chip = max77803_global_dev;
	if (!chip || (adap && chip->pmic_client->adapter != adap)) {
		mutex_unlock(&max77803_global_lock);
		return -EPROBE_DEFER;
	}
	mutex_lock(&chip->lock);
	ret = regmap_read(chip->pmic_regmap, reg, &rval);
	mutex_unlock(&chip->lock);
	mutex_unlock(&max77803_global_lock);

	if (!ret)
		*val = (u8)rval;
	return ret;
}
EXPORT_SYMBOL_GPL(max77803_hlte_pmic_read);

int max77803_hlte_pmic_update(struct i2c_adapter *adap, u8 reg, u8 mask, u8 val)
{
	struct max77803_hlte *chip;
	int ret;

	mutex_lock(&max77803_global_lock);
	chip = max77803_global_dev;
	if (!chip || (adap && chip->pmic_client->adapter != adap)) {
		mutex_unlock(&max77803_global_lock);
		return -EPROBE_DEFER;
	}
	mutex_lock(&chip->lock);
	ret = regmap_update_bits(chip->pmic_regmap, reg, mask, val);
	mutex_unlock(&chip->lock);
	mutex_unlock(&max77803_global_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(max77803_hlte_pmic_update);

static int max77803_chg_unlock(struct max77803_hlte *chip)
{
	unsigned int val = 0;
	int ret;

	ret = regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_06, &val);
	if (ret)
		return ret;
	if ((val & MAX77803_CNFG06_CHGPROT_MASK) == MAX77803_CNFG06_UNLOCK)
		return 0;

	return regmap_update_bits(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_06,
				  MAX77803_CNFG06_CHGPROT_MASK,
				  MAX77803_CNFG06_UNLOCK);
}

static int max77803_set_charge_current_locked(struct max77803_hlte *chip, u32 ua)
{
	u32 step_reg = 0;
	int ret;

	if (ua > 0) {
		step_reg = clamp_t(u32, ua / chip->cc_step_ua, 1,
				   MAX77803_CNFG02_CC_MASK);
	}

	ret = regmap_write(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_02,
			   MAX77803_CNFG02_OTG_ILIM_900MA |
			   (step_reg & MAX77803_CNFG02_CC_MASK));
	if (!ret)
		chip->charge_current_ua = step_reg * chip->cc_step_ua;
	return ret;
}

static int max77803_set_input_current_locked(struct max77803_hlte *chip, u32 ua,
					     bool check_uvlo)
{
	unsigned int cur_reg = 0, dtls00 = 0;
	u32 target_reg, floor_reg, step_delta;
	int ret;

	if (ua == 0)
		return 0;

	target_reg = clamp_t(u32, (ua / 1000) / chip->input_step_ma, 4,
			     MAX77803_CNFG09_ILIM_MASK);
	floor_reg = clamp_t(u32, 300 / chip->input_step_ma, 4, target_reg);

	if (!check_uvlo || target_reg <= (500 / chip->input_step_ma)) {
		ret = regmap_write(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_09,
				   target_reg);
		if (!ret)
			chip->input_limit_ua = target_reg * chip->input_step_ma * 1000;
		return ret;
	}

	/* Soft-start ramp from current/500mA up to target checking VBUS UVLO */
	ret = regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_09, &cur_reg);
	if (ret)
		return ret;
	cur_reg &= MAX77803_CNFG09_ILIM_MASK;
	if (cur_reg < floor_reg)
		cur_reg = floor_reg;

	step_delta = max_t(u32, 100 / chip->input_step_ma, 2);

	while (cur_reg < target_reg) {
		cur_reg = min_t(u32, cur_reg + step_delta, target_reg);
		ret = regmap_write(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_09,
				   cur_reg);
		if (ret)
			return ret;
		msleep(40);

		ret = regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_DTLS_00,
				  &dtls00);
		if (ret)
			return ret;
		dtls00 = (dtls00 & MAX77803_DTLS00_CHGIN_MASK) >>
			 MAX77803_DTLS00_CHGIN_SHIFT;
		if (dtls00 < MAX77803_CHGIN_VALID) {
			/* VBUS drooped under load: back off by one step */
			cur_reg = (cur_reg > floor_reg + step_delta) ?
				  (cur_reg - step_delta) : floor_reg;
			regmap_write(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_09,
				     cur_reg);
			dev_info(chip->dev,
				 "VBUS droop during input ramp, capped at %u mA\n",
				 cur_reg * chip->input_step_ma);
			break;
		}
	}

	chip->input_limit_ua = cur_reg * chip->input_step_ma * 1000;
	return 0;
}

static int max77803_apply_charger_init_locked(struct max77803_hlte *chip)
{
	int ret;

	ret = max77803_chg_unlock(chip);
	if (ret)
		return ret;

	/* Disable watchdog/fast-charge timer lockout; keep prequal active */
	ret = regmap_write(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_01, 0x30);
	if (ret)
		return ret;

	/* Top-off threshold 200 mA, timer 40 min */
	ret = regmap_write(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_03, 0x24);
	if (ret)
		return ret;

	/* Set CV float voltage 4.35V (0x1D), preserve MINVSYS bits */
	ret = regmap_update_bits(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_04,
				 MAX77803_CNFG04_CV_MASK,
				 MAX77803_CNFG04_CV_4350MV);
	if (ret)
		return ret;

	/* Select wired CHGIN input path */
	return regmap_update_bits(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_12,
				  MAX77803_CNFG12_CHGINSEL,
				  MAX77803_CNFG12_CHGINSEL);
}

static void max77803_set_extcon_cables(struct max77803_hlte *chip,
				       bool usb, bool usb_host,
				       bool sdp, bool dcp, bool cdp,
				       bool fast, bool slow, bool jig)
{
	extcon_set_state_sync(chip->edev, EXTCON_USB, usb);
	extcon_set_state_sync(chip->edev, EXTCON_USB_HOST, usb_host);
	extcon_set_state_sync(chip->edev, EXTCON_CHG_USB_SDP, sdp);
	extcon_set_state_sync(chip->edev, EXTCON_CHG_USB_DCP, dcp);
	extcon_set_state_sync(chip->edev, EXTCON_CHG_USB_CDP, cdp);
	extcon_set_state_sync(chip->edev, EXTCON_CHG_USB_FAST, fast);
	extcon_set_state_sync(chip->edev, EXTCON_CHG_USB_SLOW, slow);
	extcon_set_state_sync(chip->edev, EXTCON_JIG, jig);
}

static int max77803_sync_state(struct max77803_hlte *chip)
{
	u8 status[2] = {};
	bool adc1k, vbvolt;
	u8 adc, chgtyp;
	bool usb = false, host = false, sdp = false, dcp = false;
	bool cdp = false, fast = false, slow = false, jig = false;
	u8 sw_path = MAX77803_CTRL1_SW_OPEN;
	u32 input_ua = 460000, cc_ua = 480000;
	bool enable_chg = false, enable_otg = false;
	int ret;

	mutex_lock(&chip->lock);

	ret = regmap_bulk_read(chip->muic_regmap, MAX77803_MUIC_REG_STATUS1,
			       status, sizeof(status));
	if (ret) {
		mutex_unlock(&chip->lock);
		return ret;
	}

	adc = status[0] & MAX77803_STATUS1_ADC_MASK;
	adc1k = !!(status[0] & MAX77803_STATUS1_ADC1K);
	chgtyp = status[1] & MAX77803_STATUS2_CHGTYP_MASK;
	vbvolt = !!(status[1] & MAX77803_STATUS2_VBVOLT);

	if (adc == MAX77803_ADC_GND && !adc1k) {
		/* Micro-USB OTG ID grounded */
		host = true;
		sw_path = MAX77803_CTRL1_SW_AP_USB;
		if (!vbvolt) {
			enable_otg = true;
			chip->psy_desc.type = POWER_SUPPLY_TYPE_USB;
			chip->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		} else {
			/* Powered OTG / Y-cable with VBUS */
			enable_chg = true;
			dcp = true;
			chip->psy_desc.type = POWER_SUPPLY_TYPE_USB_DCP;
			chip->usb_type = POWER_SUPPLY_USB_TYPE_DCP;
			input_ua = 1000000;
			cc_ua = 1000000;
		}
	} else if (vbvolt) {
		enable_chg = true;
		if (adc == MAX77803_ADC_JIG_USB_OFF ||
		    adc == MAX77803_ADC_JIG_USB_ON) {
			jig = true;
			usb = true;
			sdp = true;
			sw_path = MAX77803_CTRL1_SW_AP_USB;
			chip->psy_desc.type = POWER_SUPPLY_TYPE_USB;
			chip->usb_type = POWER_SUPPLY_USB_TYPE_SDP;
			input_ua = 500000;
			cc_ua = 480000;
		} else {
			switch (chgtyp) {
			case CHGTYP_USB:
			case CHGTYP_DB_100MA:
				usb = true;
				sdp = true;
				sw_path = MAX77803_CTRL1_SW_AP_USB;
				chip->psy_desc.type = POWER_SUPPLY_TYPE_USB;
				chip->usb_type = POWER_SUPPLY_USB_TYPE_SDP;
				input_ua = (chgtyp == CHGTYP_DB_100MA) ? 100000 : 500000;
				cc_ua = 480000;
				break;
			case CHGTYP_CDP:
				usb = true;
				cdp = true;
				sw_path = MAX77803_CTRL1_SW_AP_USB;
				chip->psy_desc.type = POWER_SUPPLY_TYPE_USB_CDP;
				chip->usb_type = POWER_SUPPLY_USB_TYPE_CDP;
				input_ua = 1000000;
				cc_ua = 1000000;
				break;
			case CHGTYP_500MA:
				slow = true;
				chip->psy_desc.type = POWER_SUPPLY_TYPE_USB_DCP;
				chip->usb_type = POWER_SUPPLY_USB_TYPE_DCP;
				input_ua = 500000;
				cc_ua = 480000;
				break;
			case CHGTYP_1A:
				fast = true;
				fallthrough;
			case CHGTYP_DCP:
			default:
				dcp = true;
				chip->psy_desc.type = POWER_SUPPLY_TYPE_USB_DCP;
				chip->usb_type = POWER_SUPPLY_USB_TYPE_DCP;
				input_ua = 1800000;
				cc_ua = 2100000;
				break;
			}
		}
	} else {
		chip->psy_desc.type = POWER_SUPPLY_TYPE_USB;
		chip->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	}

	regmap_update_bits(chip->muic_regmap, MAX77803_MUIC_REG_CTRL1,
			   MAX77803_CTRL1_SW_MASK, sw_path);

	max77803_chg_unlock(chip);

	if (enable_otg) {
		chip->otg_boost = true;
		regmap_write(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_00,
			     MAX77803_CNFG00_OTG | MAX77803_CNFG00_BOOST |
			     MAX77803_CNFG00_DIS_MUIC_CTRL);
	} else {
		chip->otg_boost = false;
		max77803_set_charge_current_locked(chip, enable_chg ? cc_ua : 0);
		regmap_write(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_00,
			     MAX77803_CNFG00_BUCK |
			     (enable_chg ? MAX77803_CNFG00_CHGR : 0));
		if (enable_chg) {
			max77803_set_input_current_locked(chip, input_ua,
							  input_ua > 500000);
		} else {
			/* Reset CHGIN limit to safe default on unplug */
			max77803_set_input_current_locked(chip, 500000, false);
		}
	}

	dev_info(chip->dev,
		 "MUIC state: adc=0x%02x chgtyp=%u vb=%d -> %s (in=%umA cc=%umA)\n",
		 adc, chgtyp, vbvolt,
		 enable_otg ? "OTG-HOST" : (enable_chg ? "CHARGING" : "DISCONNECTED"),
		 enable_chg ? chip->input_limit_ua / 1000 : 0,
		 enable_chg ? chip->charge_current_ua / 1000 : 0);

	mutex_unlock(&chip->lock);

	max77803_set_extcon_cables(chip, usb, host, sdp, dcp, cdp, fast, slow, jig);
	if (chip->psy)
		power_supply_changed(chip->psy);

	return 0;
}

static irqreturn_t max77803_hlte_irq_thread(int irq, void *data)
{
	struct max77803_hlte *chip = data;
	unsigned int src = 0, chg_int = 0, dtls02 = 0;
	u8 muic_int[3] = {};
	bool need_sync = false;
	bool psy_update = false;

	mutex_lock(&chip->lock);
	regmap_read(chip->pmic_regmap, MAX77803_REG_INTSRC, &src);

	if (src & MAX77803_IRQSRC_MUIC) {
		regmap_bulk_read(chip->muic_regmap, MAX77803_MUIC_REG_INT1,
				 muic_int, sizeof(muic_int));
		need_sync = true;
	}

	if (src & MAX77803_IRQSRC_CHG) {
		regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_INT, &chg_int);
		if (chg_int & MAX77803_CHG_INT_BYP) {
			regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_DTLS_02,
				    &dtls02);
			if ((dtls02 & MAX77803_DTLS02_BYP_OVERCUR) && chip->otg_boost) {
				dev_warn(chip->dev,
					 "OTG bypass overcurrent, disabling 5V boost\n");
				regmap_write(chip->pmic_regmap,
					     MAX77803_REG_CHG_CNFG_00,
					     MAX77803_CNFG00_BUCK);
				chip->otg_boost = false;
			}
		}
		if (chg_int & (MAX77803_CHG_INT_CHGIN | MAX77803_CHG_INT_CHG |
			       MAX77803_CHG_INT_BAT | MAX77803_CHG_INT_BATP))
			psy_update = true;
	}
	mutex_unlock(&chip->lock);

	if (need_sync)
		max77803_sync_state(chip);
	else if (psy_update && chip->psy)
		power_supply_changed(chip->psy);

	return IRQ_HANDLED;
}

static int max77803_chg_get_status(struct max77803_hlte *chip, int *val)
{
	unsigned int dtls01 = 0, int_ok = 0;
	int ret;

	ret = regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_INT_OK, &int_ok);
	if (ret)
		return ret;
	if (!(int_ok & MAX77803_CHG_OK_CHGIN)) {
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	ret = regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_DTLS_01, &dtls01);
	if (ret)
		return ret;

	switch (dtls01 & MAX77803_DTLS01_CHG_MASK) {
	case 0x00:
	case 0x01:
	case 0x02:
		*val = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case 0x03:
	case 0x04:
		*val = POWER_SUPPLY_STATUS_FULL;
		break;
	case 0x05:
	case 0x06:
	case 0x07:
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case 0x08:
	case 0x0A:
	case 0x0B:
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		break;
	default:
		*val = POWER_SUPPLY_STATUS_UNKNOWN;
		break;
	}
	return 0;
}

static int max77803_chg_get_charge_type(struct max77803_hlte *chip, int *val)
{
	unsigned int dtls01 = 0;
	int ret;

	ret = regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_DTLS_01, &dtls01);
	if (ret)
		return ret;

	switch (dtls01 & MAX77803_DTLS01_CHG_MASK) {
	case 0x00:
	case 0x03:
		*val = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case 0x01:
	case 0x02:
		*val = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	case 0x04:
	case 0x05:
	case 0x06:
	case 0x07:
	case 0x08:
	case 0x0A:
	case 0x0B:
		*val = POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	default:
		*val = POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
		break;
	}
	return 0;
}

static int max77803_chg_get_health(struct max77803_hlte *chip, int *val)
{
	unsigned int dtls00 = 0, dtls01 = 0;
	int ret;

	ret = regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_DTLS_00, &dtls00);
	if (ret)
		return ret;
	if (((dtls00 & MAX77803_DTLS00_CHGIN_MASK) >>
	     MAX77803_DTLS00_CHGIN_SHIFT) == MAX77803_CHGIN_OVLO) {
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		return 0;
	}

	ret = regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_DTLS_01, &dtls01);
	if (ret)
		return ret;

	switch ((dtls01 & MAX77803_DTLS01_BAT_MASK) >> MAX77803_DTLS01_BAT_SHIFT) {
	case 0x00:
		*val = POWER_SUPPLY_HEALTH_NO_BATTERY;
		break;
	case 0x01:
	case 0x03:
	case 0x04:
		*val = POWER_SUPPLY_HEALTH_GOOD;
		break;
	case 0x02:
		*val = POWER_SUPPLY_HEALTH_DEAD;
		break;
	case 0x05:
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		break;
	case 0x06:
		*val = POWER_SUPPLY_HEALTH_OVERCURRENT;
		break;
	default:
		*val = POWER_SUPPLY_HEALTH_UNKNOWN;
		break;
	}
	return 0;
}

static int max77803_chg_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct max77803_hlte *chip = power_supply_get_drvdata(psy);
	unsigned int regval = 0;
	int ret = 0;

	mutex_lock(&chip->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		ret = max77803_chg_get_status(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = max77803_chg_get_charge_type(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		ret = max77803_chg_get_health(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		ret = regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_INT_OK,
				  &regval);
		if (!ret)
			val->intval = !!(regval & MAX77803_CHG_OK_BATP);
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		ret = regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_INT_OK,
				  &regval);
		if (!ret)
			val->intval = !!(regval & MAX77803_CHG_OK_CHGIN);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		ret = regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_09,
				  &regval);
		if (!ret)
			val->intval = (regval & MAX77803_CNFG09_ILIM_MASK) *
				      chip->input_step_ma * 1000;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_CNFG_02,
				  &regval);
		if (!ret)
			val->intval = (regval & MAX77803_CNFG02_CC_MASK) *
				      chip->cc_step_ua;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = chip->float_uv;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = chip->usb_type;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "MAX77803";
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Maxim Integrated";
		break;
	default:
		ret = -EINVAL;
		break;
	}

	mutex_unlock(&chip->lock);
	return ret;
}

static enum power_supply_property max77803_chg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static int max77803_hlte_probe(struct i2c_client *client)
{
	struct max77803_hlte *chip;
	struct power_supply_config psy_cfg = {};
	unsigned int id1 = 0, muic_id = 0, dummy = 0;
	u8 muic_int[3] = {};
	int ret;

	chip = devm_kzalloc(&client->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &client->dev;
	chip->pmic_client = client;
	chip->irq = client->irq;
	chip->float_uv = 4350000;
	mutex_init(&chip->lock);
	i2c_set_clientdata(client, chip);

	chip->pmic_regmap = devm_regmap_init_i2c(client, &max77803_pmic_regmap_cfg);
	if (IS_ERR(chip->pmic_regmap))
		return PTR_ERR(chip->pmic_regmap);

	ret = regmap_read(chip->pmic_regmap, MAX77803_REG_PMIC_ID1, &id1);
	if (ret)
		return dev_err_probe(&client->dev, ret, "read PMIC_ID1\n");

	chip->pmic_ver = id1 & 0x0F;
	if (chip->pmic_ver == 0x04) {
		chip->input_step_ma = 25;
		chip->cc_step_ua = 40000;
	} else {
		chip->input_step_ma = 20;
		chip->cc_step_ua = 33300;
	}

	chip->muic_client = devm_i2c_new_dummy_device(&client->dev,
						      client->adapter,
						      MAX77803_MUIC_I2C_ADDR);
	if (IS_ERR(chip->muic_client))
		return dev_err_probe(&client->dev, PTR_ERR(chip->muic_client),
				     "register MUIC client 0x25\n");

	chip->muic_regmap = devm_regmap_init_i2c(chip->muic_client,
						 &max77803_muic_regmap_cfg);
	if (IS_ERR(chip->muic_regmap))
		return PTR_ERR(chip->muic_regmap);

	ret = regmap_read(chip->muic_regmap, MAX77803_MUIC_REG_ID, &muic_id);
	if (ret)
		return dev_err_probe(&client->dev, ret, "read MUIC_ID\n");

	chip->edev = devm_extcon_dev_allocate(&client->dev, max77803_extcon_cables);
	if (IS_ERR(chip->edev))
		return PTR_ERR(chip->edev);

	ret = devm_extcon_dev_register(&client->dev, chip->edev);
	if (ret)
		return dev_err_probe(&client->dev, ret, "register extcon\n");

	/* Expose PMIC regmap helper before haptic or charger clients query it */
	mutex_lock(&max77803_global_lock);
	max77803_global_dev = chip;
	mutex_unlock(&max77803_global_lock);

	mutex_lock(&chip->lock);
	ret = max77803_apply_charger_init_locked(chip);
	mutex_unlock(&chip->lock);
	if (ret)
		goto err_clear_global;

	/* Set MUIC ADC debounce to 25ms (0x20) without touching JIGSET/BTLDSET */
	regmap_write(chip->muic_regmap, MAX77803_MUIC_REG_CTRL3, 0x20);

	chip->psy_desc.name = "max77803-charger";
	chip->psy_desc.type = POWER_SUPPLY_TYPE_USB;
	chip->psy_desc.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
				   BIT(POWER_SUPPLY_USB_TYPE_SDP) |
				   BIT(POWER_SUPPLY_USB_TYPE_DCP) |
				   BIT(POWER_SUPPLY_USB_TYPE_CDP);
	chip->psy_desc.properties = max77803_chg_props;
	chip->psy_desc.num_properties = ARRAY_SIZE(max77803_chg_props);
	chip->psy_desc.get_property = max77803_chg_get_property;

	psy_cfg.drv_data = chip;
	psy_cfg.of_node = client->dev.of_node;

	chip->psy = devm_power_supply_register(&client->dev, &chip->psy_desc,
					       &psy_cfg);
	if (IS_ERR(chip->psy)) {
		ret = dev_err_probe(&client->dev, PTR_ERR(chip->psy),
				    "register power_supply\n");
		chip->psy = NULL;
		goto err_clear_global;
	}

	/* Synchronize current cable/charger state before unmasking IRQs */
	max77803_sync_state(chip);

	/* Clear pending interrupts and unmask CHG + MUIC sources */
	regmap_bulk_read(chip->muic_regmap, MAX77803_MUIC_REG_INT1,
			 muic_int, sizeof(muic_int));
	regmap_read(chip->pmic_regmap, 0x0E, &dummy); /* FLASH_INT */
	regmap_read(chip->pmic_regmap, MAX77803_REG_CHG_INT, &dummy);
	regmap_read(chip->pmic_regmap, MAX77803_REG_TOPSYS_INT, &dummy);

	/* MUIC INTMASK: 1 = unmasked (ADC1K | ADC, VBVOLT | CHGTYP) */
	regmap_write(chip->muic_regmap, MAX77803_MUIC_REG_INTMASK1, 0x09);
	regmap_write(chip->muic_regmap, MAX77803_MUIC_REG_INTMASK2, 0x11);
	regmap_write(chip->muic_regmap, MAX77803_MUIC_REG_INTMASK3, 0x00);

	/* PMIC/CHG INTMASK: 0 = unmasked (mask WCIN wireless bit 5) */
	regmap_write(chip->pmic_regmap, MAX77803_REG_TOPSYS_INT_MASK, 0xFF);
	regmap_write(chip->pmic_regmap, MAX77803_REG_CHG_INT_MASK, 0xA2);
	regmap_write(chip->pmic_regmap, MAX77803_REG_INTSRC_MASK,
		     ~(MAX77803_IRQSRC_CHG | MAX77803_IRQSRC_MUIC));

	if (chip->irq) {
		ret = devm_request_threaded_irq(&client->dev, chip->irq, NULL,
						max77803_hlte_irq_thread,
						IRQF_ONESHOT,
						"max77803-hlte", chip);
		if (ret) {
			dev_err_probe(&client->dev, ret, "request IRQ %d\n",
				      chip->irq);
			goto err_clear_global;
		}
		device_init_wakeup(&client->dev, true);
	}

	dev_info(&client->dev,
		 "probed MAX77803 (PMIC ID1=0x%02x ver=0x%x, MUIC ID=0x%02x, irq=%d)\n",
		 id1, chip->pmic_ver, muic_id, chip->irq);

	return 0;

err_clear_global:
	mutex_lock(&max77803_global_lock);
	if (max77803_global_dev == chip)
		max77803_global_dev = NULL;
	mutex_unlock(&max77803_global_lock);
	return ret;
}

static void max77803_hlte_remove(struct i2c_client *client)
{
	struct max77803_hlte *chip = i2c_get_clientdata(client);

	mutex_lock(&max77803_global_lock);
	if (max77803_global_dev == chip)
		max77803_global_dev = NULL;
	mutex_unlock(&max77803_global_lock);
}

#ifdef CONFIG_PM_SLEEP
static int max77803_hlte_suspend(struct device *dev)
{
	struct max77803_hlte *chip = dev_get_drvdata(dev);

	if (device_may_wakeup(dev) && chip->irq)
		enable_irq_wake(chip->irq);
	return 0;
}

static int max77803_hlte_resume(struct device *dev)
{
	struct max77803_hlte *chip = dev_get_drvdata(dev);

	if (device_may_wakeup(dev) && chip->irq)
		disable_irq_wake(chip->irq);
	max77803_sync_state(chip);
	return 0;
}
#endif

static SIMPLE_DEV_PM_OPS(max77803_hlte_pm_ops, max77803_hlte_suspend,
			 max77803_hlte_resume);

static const struct of_device_id max77803_hlte_of_match[] = {
	{ .compatible = "maxim,max77803-hlte" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77803_hlte_of_match);

static const struct i2c_device_id max77803_hlte_id[] = {
	{ "max77803-hlte" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max77803_hlte_id);

static struct i2c_driver max77803_hlte_driver = {
	.driver = {
		.name = "max77803-hlte",
		.of_match_table = max77803_hlte_of_match,
		.pm = &max77803_hlte_pm_ops,
	},
	.probe = max77803_hlte_probe,
	.remove = max77803_hlte_remove,
	.id_table = max77803_hlte_id,
};
module_i2c_driver(max77803_hlte_driver);

MODULE_DESCRIPTION("MAX77803 Charger and MUIC driver for Samsung Galaxy Note 3 (hlte)");
MODULE_LICENSE("GPL");
