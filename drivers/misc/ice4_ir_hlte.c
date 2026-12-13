// SPDX-License-Identifier: GPL-2.0-only
/*
 * Lattice iCE40 FPGA IR Blaster / Mobeam Barcode Emulator and Samsung Light HAL
 * LED bridge driver for Samsung Galaxy Note 3 (SM-N9005 / hlte).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/leds.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/sec_class_hlte.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "ice4_ir_hlte.h"

#define ICE4_IR_I2C_ADDR		0x50
#define ICE4_BARCODE_I2C_ADDR		0x6c
#define ICE4_FW_VER_REG			0x80
#define ICE4_BEAM_STATUS_REG		0xfe
#define ICE4_STOP_BEAMING		0x00
#define ICE4_MAX_IR_BUF			2048

struct ice4_ir_hlte {
	struct device *dev;
	struct clk *mclk;
	struct regulator *vdd;
	struct led_classdev *status_led;

	struct gpio_desc *cresetb;
	struct gpio_desc *rst_n;
	struct gpio_desc *scl;
	struct gpio_desc *sda;
	struct gpio_desc *irq;
	struct gpio_desc *ir_led_en;

	struct mutex lock;
	struct mutex pwr_lock;
	int pwr_ref;
	bool fw_loaded;
	bool is_beaming;
	int ack_number;

	u32 ir_freq;
	u8 *ir_buf;
	int ir_count;

	/* /sys/class/sec devices */
	struct device *sec_led_dev;
	struct device *sec_ir_dev;
	struct device *sec_barcode_dev;

	/* Cached RGB LED state */
	u8 led_r;
	u8 led_g;
	u8 led_b;
	u32 led_pattern;
	u8 led_lowpower;

	struct delayed_work fw_work;
};

/* --- Open-drain software I2C helpers on shared SCL/SDA pins --- */

static inline void ice4_scl_high(struct ice4_ir_hlte *d)
{
	gpiod_direction_input(d->scl);
}

static inline void ice4_scl_low(struct ice4_ir_hlte *d)
{
	gpiod_direction_output(d->scl, 0);
}

static inline void ice4_sda_high(struct ice4_ir_hlte *d)
{
	gpiod_direction_input(d->sda);
}

static inline void ice4_sda_low(struct ice4_ir_hlte *d)
{
	gpiod_direction_output(d->sda, 0);
}

static void ice4_i2c_wait_scl_high(struct ice4_ir_hlte *d)
{
	int tries = 50;

	ice4_scl_high(d);
	while (tries-- > 0 && !gpiod_get_value_cansleep(d->scl))
		udelay(5);
}

static void ice4_i2c_start(struct ice4_ir_hlte *d)
{
	ice4_sda_high(d);
	ice4_i2c_wait_scl_high(d);
	udelay(5);
	ice4_sda_low(d);
	udelay(5);
	ice4_scl_low(d);
	udelay(5);
}

static void ice4_i2c_stop(struct ice4_ir_hlte *d)
{
	ice4_sda_low(d);
	udelay(5);
	ice4_i2c_wait_scl_high(d);
	udelay(5);
	ice4_sda_high(d);
	udelay(5);
}

static int ice4_i2c_write_byte(struct ice4_ir_hlte *d, u8 byte)
{
	int i, ack;

	for (i = 7; i >= 0; i--) {
		if ((byte >> i) & 1)
			ice4_sda_high(d);
		else
			ice4_sda_low(d);
		udelay(4);
		ice4_i2c_wait_scl_high(d);
		udelay(5);
		ice4_scl_low(d);
		udelay(3);
	}

	ice4_sda_high(d);
	udelay(4);
	ice4_i2c_wait_scl_high(d);
	udelay(5);
	ack = !gpiod_get_value_cansleep(d->sda);
	ice4_scl_low(d);
	udelay(3);

	return ack ? 0 : -ENXIO;
}

static u8 ice4_i2c_read_byte(struct ice4_ir_hlte *d, bool send_ack)
{
	u8 val = 0;
	int i;

	ice4_sda_high(d);
	for (i = 7; i >= 0; i--) {
		udelay(4);
		ice4_i2c_wait_scl_high(d);
		udelay(5);
		if (gpiod_get_value_cansleep(d->sda))
			val |= BIT(i);
		ice4_scl_low(d);
		udelay(3);
	}

	if (send_ack)
		ice4_sda_low(d);
	else
		ice4_sda_high(d);
	udelay(4);
	ice4_i2c_wait_scl_high(d);
	udelay(5);
	ice4_scl_low(d);
	ice4_sda_high(d);
	udelay(3);

	return val;
}

static int ice4_i2c_write(struct ice4_ir_hlte *d, u8 addr7,
			  const u8 *buf, size_t len)
{
	size_t i;
	int ret;

	ice4_i2c_start(d);
	ret = ice4_i2c_write_byte(d, (addr7 << 1) | 0);
	if (ret)
		goto out_stop;

	for (i = 0; i < len; i++) {
		ret = ice4_i2c_write_byte(d, buf[i]);
		if (ret)
			goto out_stop;
	}

out_stop:
	ice4_i2c_stop(d);
	return ret;
}

static int ice4_i2c_read_reg(struct ice4_ir_hlte *d, u8 addr7, u8 reg,
			     u8 *val, size_t len)
{
	size_t i;
	int ret;

	ice4_i2c_start(d);
	ret = ice4_i2c_write_byte(d, (addr7 << 1) | 0);
	if (ret)
		goto out_stop;

	ret = ice4_i2c_write_byte(d, reg);
	if (ret)
		goto out_stop;

	ice4_i2c_start(d);
	ret = ice4_i2c_write_byte(d, (addr7 << 1) | 1);
	if (ret)
		goto out_stop;

	for (i = 0; i < len; i++)
		val[i] = ice4_i2c_read_byte(d, i + 1 < len);

out_stop:
	ice4_i2c_stop(d);
	return ret;
}

static int ice4_i2c_read_raw(struct ice4_ir_hlte *d, u8 addr7, u8 *val, size_t len)
{
	size_t i;
	int ret;

	ice4_i2c_start(d);
	ret = ice4_i2c_write_byte(d, (addr7 << 1) | 1);
	if (ret)
		goto out_stop;

	for (i = 0; i < len; i++)
		val[i] = ice4_i2c_read_byte(d, i + 1 < len);

out_stop:
	ice4_i2c_stop(d);
	return ret;
}

/* --- FPGA Power, Clock, and Bitbang Firmware Loader --- */

static int ice4_power_enable(struct ice4_ir_hlte *d, bool on, bool drive_rst_low)
{
	int ret = 0;

	mutex_lock(&d->pwr_lock);
	if (on) {
		if (d->pwr_ref == 0) {
			if (!IS_ERR_OR_NULL(d->vdd)) {
				regulator_set_voltage(d->vdd, 3300000, 3300000);
				ret = regulator_enable(d->vdd);
				if (ret)
					dev_warn(d->dev, "vdd enable failed: %d\n", ret);
			}
			if (!IS_ERR_OR_NULL(d->mclk)) {
				ret = clk_prepare_enable(d->mclk);
				if (ret)
					dev_warn(d->dev, "mclk enable failed: %d\n", ret);
			}
			if (drive_rst_low && d->rst_n)
				gpiod_direction_output(d->rst_n, 0);
			usleep_range(1000, 2000);
		}
		d->pwr_ref++;
	} else {
		if (d->pwr_ref > 0)
			d->pwr_ref--;
		if (d->pwr_ref == 0 && !d->is_beaming) {
			usleep_range(2000, 2500);
			if (d->rst_n)
				gpiod_direction_output(d->rst_n, 1);
			if (!IS_ERR_OR_NULL(d->mclk))
				clk_disable_unprepare(d->mclk);
			if (!IS_ERR_OR_NULL(d->vdd))
				regulator_disable(d->vdd);
		}
	}
	mutex_unlock(&d->pwr_lock);
	return ret;
}

static void ice4_send_fw_bitbang(struct ice4_ir_hlte *d, const u8 *fw, size_t len)
{
	size_t i;
	int bit;

	gpiod_direction_output(d->scl, 0);
	gpiod_direction_output(d->sda, 0);

	for (i = 0; i < len; i++) {
		u8 b = fw[i];

		for (bit = 7; bit >= 0; bit--) {
			gpiod_set_value_cansleep(d->scl, 0);
			gpiod_set_value_cansleep(d->sda, !!(b & BIT(bit)));
			gpiod_set_value_cansleep(d->scl, 1);
		}
	}

	/* At least 49 dummy clocks per Lattice iCE40 configuration spec */
	for (i = 0; i < 100; i++) {
		gpiod_set_value_cansleep(d->scl, 0);
		gpiod_set_value_cansleep(d->sda, 0);
		gpiod_set_value_cansleep(d->scl, 1);
	}
	gpiod_set_value_cansleep(d->scl, 0);
}

static void ice4_upload_firmware(struct ice4_ir_hlte *d, const u8 *fw, size_t len)
{
	int retry;

	mutex_lock(&d->lock);
	ice4_power_enable(d, true, false);

	for (retry = 0; retry < 2; retry++) {
		gpiod_direction_output(d->rst_n, 0);
		gpiod_direction_output(d->cresetb, 0);
		usleep_range(35, 60);

		gpiod_direction_output(d->cresetb, 1);
		usleep_range(1000, 1300);

		ice4_send_fw_bitbang(d, fw, len);
		usleep_range(50, 80);

		d->fw_loaded = true;
		break;
	}

	/* Release shared SPI pins to open-drain input for SW I2C */
	gpiod_direction_input(d->sda);
	gpiod_direction_input(d->scl);
	usleep_range(10000, 12000);

	ice4_power_enable(d, false, false);
	mutex_unlock(&d->lock);

	dev_info(d->dev, "Lattice iCE40 FPGA firmware uploaded (%zu bytes)\n", len);
}

static void ice4_fw_work_fn(struct work_struct *work)
{
	struct ice4_ir_hlte *d = container_of(work, struct ice4_ir_hlte, fw_work.work);

	ice4_upload_firmware(d, ice4_fpga_fw, sizeof(ice4_fpga_fw));
}

/* --- Samsung Light HAL Bridge: /sys/class/sec/led --- */

static void ice4_apply_status_led(struct ice4_ir_hlte *d, u8 r, u8 g, u8 b,
				  unsigned long delay_on, unsigned long delay_off)
{
	struct led_classdev *cdev = d->status_led;
	unsigned int intensity[3];
	unsigned int max_b;

	if (IS_ERR_OR_NULL(cdev))
		return;

	d->led_r = r;
	d->led_g = g;
	d->led_b = b;

	if (r == 0 && g == 0 && b == 0) {
		led_set_brightness(cdev, 0);
		return;
	}

	max_b = cdev->max_brightness ? cdev->max_brightness : 255;
	intensity[0] = DIV_ROUND_CLOSEST((unsigned int)r * max_b, 255);
	intensity[1] = DIV_ROUND_CLOSEST((unsigned int)g * max_b, 255);
	intensity[2] = DIV_ROUND_CLOSEST((unsigned int)b * max_b, 255);

	led_mc_set_brightness(cdev, intensity, 3, max_b);
	if (delay_on > 0 && delay_off > 0)
		led_blink_set(cdev, &delay_on, &delay_off);
}

static ssize_t led_blink_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);
	u32 argb = ((u32)d->led_r << 16) | ((u32)d->led_g << 8) | d->led_b;

	return sysfs_emit(buf, "0x%08x\n", argb);
}

static ssize_t led_blink_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);
	unsigned int argb = 0;
	unsigned long on_ms = 0, off_ms = 0;
	int parsed;

	parsed = sscanf(buf, "%i %lu %lu", &argb, &on_ms, &off_ms);
	if (parsed < 1)
		return -EINVAL;

	ice4_apply_status_led(d, (argb >> 16) & 0xff, (argb >> 8) & 0xff,
			      argb & 0xff, on_ms, off_ms);
	return count;
}

static ssize_t led_channel_show(u8 val, char *buf)
{
	return sysfs_emit(buf, "%u\n", val);
}

static ssize_t led_r_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);

	return led_channel_show(d->led_r, buf);
}

static ssize_t led_r_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);
	u8 val;

	if (kstrtou8(buf, 0, &val))
		return -EINVAL;
	ice4_apply_status_led(d, val, d->led_g, d->led_b, 0, 0);
	return count;
}

static ssize_t led_g_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);

	return led_channel_show(d->led_g, buf);
}

static ssize_t led_g_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);
	u8 val;

	if (kstrtou8(buf, 0, &val))
		return -EINVAL;
	ice4_apply_status_led(d, d->led_r, val, d->led_b, 0, 0);
	return count;
}

static ssize_t led_b_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);

	return led_channel_show(d->led_b, buf);
}

static ssize_t led_b_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);
	u8 val;

	if (kstrtou8(buf, 0, &val))
		return -EINVAL;
	ice4_apply_status_led(d, d->led_r, d->led_g, val, 0, 0);
	return count;
}

static ssize_t led_pattern_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", d->led_pattern);
}

static ssize_t led_pattern_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);
	u32 pat;

	if (kstrtou32(buf, 0, &pat))
		return -EINVAL;
	d->led_pattern = pat;

	switch (pat) {
	case 0:
		ice4_apply_status_led(d, 0, 0, 0, 0, 0);
		break;
	case 1: /* charging red */
		ice4_apply_status_led(d, 0x30, 0, 0, 0, 0);
		break;
	case 2: /* missed notification blue */
		ice4_apply_status_led(d, 0, 0, 0x80, 500, 5000);
		break;
	case 3: /* low battery red blink */
		ice4_apply_status_led(d, 0x80, 0, 0, 500, 5000);
		break;
	case 4: /* fully charged green */
		ice4_apply_status_led(d, 0, 0x30, 0, 0, 0);
		break;
	default:
		break;
	}
	return count;
}

static ssize_t led_lowpower_show(struct device *dev, struct device_attribute *attr,
				 char *buf)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", d->led_lowpower);
}

static ssize_t led_lowpower_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);
	u8 val;

	if (kstrtou8(buf, 0, &val))
		return -EINVAL;
	d->led_lowpower = !!val;
	return count;
}

static DEVICE_ATTR_RW(led_blink);
static DEVICE_ATTR_RW(led_r);
static DEVICE_ATTR_RW(led_g);
static DEVICE_ATTR_RW(led_b);
static DEVICE_ATTR_RW(led_pattern);
static DEVICE_ATTR_RW(led_lowpower);

static struct attribute *sec_led_attrs[] = {
	&dev_attr_led_blink.attr,
	&dev_attr_led_r.attr,
	&dev_attr_led_g.attr,
	&dev_attr_led_b.attr,
	&dev_attr_led_pattern.attr,
	&dev_attr_led_lowpower.attr,
	NULL,
};
ATTRIBUTE_GROUPS(sec_led);

/* --- /sys/class/sec/sec_ir --- */

static ssize_t ir_send_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);
	int i, pos = 0;

	mutex_lock(&d->lock);
	for (i = 6; i < d->ir_count && pos < PAGE_SIZE - 16; i++)
		pos += scnprintf(buf + pos, PAGE_SIZE - pos, "%u,", d->ir_buf[i]);
	mutex_unlock(&d->lock);
	pos += scnprintf(buf + pos, PAGE_SIZE - pos, "\n");
	return pos;
}

static ssize_t ir_send_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t size)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);
	const char *p = buf;
	const char *end = buf + size;
	unsigned long ir_sum = 0;
	u32 freq = 0;
	u32 factor = 1;
	int data_len = 2; /* [0]=addr(0x00), [1..2]=len, [3..5]=freq */
	int payload_cnt = 2;
	int emission_ms;
	int ret, retry;

	mutex_lock(&d->lock);
	if (!d->fw_loaded) {
		mutex_unlock(&d->lock);
		ice4_upload_firmware(d, ice4_fpga_fw, sizeof(ice4_fpga_fw));
		mutex_lock(&d->lock);
	}

	memset(d->ir_buf, 0, ICE4_MAX_IR_BUF + 3);
	d->ir_buf[0] = 0x00;
	payload_cnt = 2;

	while (p < end) {
		unsigned long val = 0;
		char *next;

		while (p < end && (*p < '0' || *p > '9'))
			p++;
		if (p >= end)
			break;

		val = simple_strtoul(p, &next, 10);
		p = next;
		if (val == 0)
			break;

		if (payload_cnt == 2) {
			freq = (u32)val;
			factor = max(1U, 1000000U / freq);
			d->ir_freq = freq;
			d->ir_buf[1 + 2] = (freq >> 16) & 0xff;
			d->ir_buf[1 + 3] = (freq >> 8) & 0xff;
			d->ir_buf[1 + 4] = freq & 0xff;
			payload_cnt += 3;
		} else {
			u32 ticks = (u32)val / factor;

			if (1 + payload_cnt + 2 >= ICE4_MAX_IR_BUF)
				break;
			ir_sum += ticks;
			d->ir_buf[1 + payload_cnt] = (ticks >> 8) & 0xff;
			d->ir_buf[1 + payload_cnt + 1] = ticks & 0xff;
			payload_cnt += 2;
		}
	}

	if (payload_cnt <= 5 || freq == 0) {
		d->ack_number = 0;
		mutex_unlock(&d->lock);
		return -EINVAL;
	}

	d->ir_buf[1] = (payload_cnt >> 8) & 0xff;
	d->ir_buf[2] = payload_cnt & 0xff;
	data_len = 1 + payload_cnt + 2;
	d->ir_count = data_len;

	if (d->ir_led_en)
		gpiod_set_value_cansleep(d->ir_led_en, 1);

	ice4_power_enable(d, true, true);

	for (retry = 0; retry < 2; retry++) {
		ret = ice4_i2c_write(d, ICE4_IR_I2C_ADDR, d->ir_buf, data_len);
		if (ret == 0)
			break;
	}
	if (ret)
		dev_warn(d->dev, "ir_send i2c write err=%d (len=%d)\n", ret, data_len);

	usleep_range(10000, 12000);
	d->ack_number = (!d->irq || !gpiod_get_value_cansleep(d->irq)) ? 2 : 1;

	emission_ms = (int)div_u64((u64)ir_sum * factor, 1000);
	if (emission_ms > 0)
		msleep(min(emission_ms, 2000));

	d->ack_number += (!d->irq || gpiod_get_value_cansleep(d->irq)) ? 4 : 2;
	if (ret < 0)
		d->ack_number = 0;

	ice4_power_enable(d, false, false);
	if (d->ir_led_en)
		gpiod_set_value_cansleep(d->ir_led_en, 0);

	mutex_unlock(&d->lock);
	return size;
}

static ssize_t ir_send_result_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", d->ack_number == 6 ? 1 : 0);
}

static ssize_t irda_test_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	return sysfs_emit(buf, "%d\n", 0);
}

static ssize_t irda_test_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t size)
{
	static const u8 bsr_data[141] = {
		0x00, /* reg addr */
		0x8d, 0x00, 0x96, 0x00, 0x01, 0x50, 0x00, 0xa8,
		0x00, 0x15, 0x00, 0x15, 0x00, 0x15, 0x00, 0x15,
		0x00, 0x15, 0x00, 0x3f, 0x00, 0x15, 0x00, 0x15,
		0x00, 0x15, 0x00, 0x15, 0x00, 0x15, 0x00, 0x15,
		0x00, 0x15, 0x00, 0x15, 0x00, 0x15, 0x00, 0x15,
		0x00, 0x15, 0x00, 0x3f, 0x00, 0x15, 0x00, 0x3f,
		0x00, 0x15, 0x00, 0x15, 0x00, 0x15, 0x00, 0x3f,
		0x00, 0x15, 0x00, 0x3f, 0x00, 0x15, 0x00, 0x3f,
		0x00, 0x15, 0x00, 0x3f, 0x00, 0x15, 0x00, 0x3f,
		0x00, 0x15, 0x00, 0x15, 0x00, 0x15, 0x00, 0x3f,
		0x00, 0x15, 0x00, 0x15, 0x00, 0x15, 0x00, 0x15,
		0x00, 0x15, 0x00, 0x15, 0x00, 0x15, 0x00, 0x15,
		0x00, 0x15, 0x00, 0x15, 0x00, 0x15, 0x00, 0x15,
		0x00, 0x15, 0x00, 0x3f, 0x00, 0x15, 0x00, 0x15,
		0x00, 0x15, 0x00, 0x3f, 0x00, 0x15, 0x00, 0x3f,
		0x00, 0x15, 0x00, 0x3f, 0x00, 0x15, 0x00, 0x3f,
		0x00, 0x15, 0x00, 0x3f, 0x00, 0x15, 0x00, 0x3f,
		0x00, 0x15, 0x00, 0x3f
	};
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&d->lock);
	ice4_power_enable(d, true, true);
	ret = ice4_i2c_write(d, ICE4_IR_I2C_ADDR, bsr_data, sizeof(bsr_data));
	if (ret)
		ice4_i2c_write(d, ICE4_IR_I2C_ADDR, bsr_data, sizeof(bsr_data));
	ice4_power_enable(d, false, false);
	mutex_unlock(&d->lock);
	return size;
}

static ssize_t check_ir_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);
	u8 rx[8] = { };
	int ret, dev_id = 0;

	mutex_lock(&d->lock);
	ice4_power_enable(d, true, true);
	msleep(20);
	ret = ice4_i2c_read_raw(d, ICE4_IR_I2C_ADDR, rx, sizeof(rx));
	ice4_power_enable(d, false, false);
	mutex_unlock(&d->lock);

	if (ret == 0)
		dev_id = (rx[2] << 8) | rx[3];

	return sysfs_emit(buf, "%d\n", dev_id);
}

static DEVICE_ATTR_RW(ir_send);
static DEVICE_ATTR_RO(ir_send_result);
static DEVICE_ATTR_RW(irda_test);
static DEVICE_ATTR_RO(check_ir);

static struct attribute *sec_ir_attrs[] = {
	&dev_attr_ir_send.attr,
	&dev_attr_ir_send_result.attr,
	&dev_attr_irda_test.attr,
	&dev_attr_check_ir.attr,
	NULL,
};
ATTRIBUTE_GROUPS(sec_ir);

/* --- /sys/class/sec/sec_barcode_emul --- */

static ssize_t barcode_send_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", d->is_beaming ? 1 : 0);
}

static ssize_t barcode_send_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t size)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);
	int ret;

	if (size == 0)
		return 0;

	mutex_lock(&d->lock);
	ice4_power_enable(d, true, true);
	ret = ice4_i2c_write(d, ICE4_BARCODE_I2C_ADDR, (const u8 *)buf, size);
	if (ret)
		ret = ice4_i2c_write(d, ICE4_BARCODE_I2C_ADDR, (const u8 *)buf, size);

	if (size >= 2 && (u8)buf[0] == 0xff) {
		if ((u8)buf[1] != ICE4_STOP_BEAMING)
			d->is_beaming = true;
		else
			d->is_beaming = false;
	}
	ice4_power_enable(d, false, false);
	mutex_unlock(&d->lock);
	return size;
}

static ssize_t barcode_led_status_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);
	u8 status = 0;

	mutex_lock(&d->lock);
	ice4_power_enable(d, true, true);
	ice4_i2c_read_reg(d, ICE4_BARCODE_I2C_ADDR, ICE4_BEAM_STATUS_REG,
			  &status, 1);
	ice4_power_enable(d, false, false);
	mutex_unlock(&d->lock);

	return sysfs_emit(buf, "%d\n", status & 0x1);
}

static ssize_t barcode_ver_check_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);
	u8 ver = 0;

	mutex_lock(&d->lock);
	ice4_power_enable(d, true, true);
	ice4_i2c_read_reg(d, ICE4_BARCODE_I2C_ADDR, ICE4_FW_VER_REG, &ver, 1);
	ice4_power_enable(d, false, false);
	mutex_unlock(&d->lock);

	ver = (ver >> 5) & 0x7;
	return sysfs_emit(buf, "%u\n", ver + 14);
}

static ssize_t barcode_test_send_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "0\n");
}

static ssize_t barcode_test_send_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t size)
{
	static const u8 test_pkt[15] = {
		0x00, 0xff, 0xac, 0xdb, 0x36, 0x42, 0x85, 0x0a,
		0xa8, 0xd1, 0xa3, 0x46, 0xc5, 0xda, 0xff
	};
	static const u8 start_pkt[2] = { 0xff, 0x0e };
	static const u8 stop_pkt[2] = { 0xff, 0x00 };
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);

	if (size == 0)
		return 0;

	mutex_lock(&d->lock);
	ice4_power_enable(d, true, true);
	if (buf[0] == '1' || buf[0] == 49) {
		ice4_i2c_write(d, ICE4_BARCODE_I2C_ADDR, test_pkt, sizeof(test_pkt));
		ice4_i2c_write(d, ICE4_BARCODE_I2C_ADDR, start_pkt, sizeof(start_pkt));
		d->is_beaming = true;
	} else {
		ice4_i2c_write(d, ICE4_BARCODE_I2C_ADDR, stop_pkt, sizeof(stop_pkt));
		d->is_beaming = false;
	}
	ice4_power_enable(d, false, false);
	mutex_unlock(&d->lock);
	return size;
}

static ssize_t barcode_fw_update_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", d->fw_loaded ? 1 : 0);
}

static ssize_t barcode_fw_update_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t size)
{
	struct ice4_ir_hlte *d = dev_get_drvdata(dev);

	ice4_upload_firmware(d, ice4_fpga_fw, sizeof(ice4_fpga_fw));
	return size;
}

static DEVICE_ATTR_RW(barcode_send);
static DEVICE_ATTR_RO(barcode_led_status);
static DEVICE_ATTR_RO(barcode_ver_check);
static DEVICE_ATTR_RW(barcode_test_send);
static DEVICE_ATTR_RW(barcode_fw_update);

static struct attribute *sec_barcode_attrs[] = {
	&dev_attr_barcode_send.attr,
	&dev_attr_barcode_led_status.attr,
	&dev_attr_barcode_ver_check.attr,
	&dev_attr_barcode_test_send.attr,
	&dev_attr_barcode_fw_update.attr,
	NULL,
};
ATTRIBUTE_GROUPS(sec_barcode);

static int ice4_ir_hlte_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ice4_ir_hlte *d;
	struct class *sec_cls;
	int ret;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;

	d->dev = dev;
	mutex_init(&d->lock);
	mutex_init(&d->pwr_lock);
	INIT_DELAYED_WORK(&d->fw_work, ice4_fw_work_fn);

	d->ir_buf = devm_kzalloc(dev, ICE4_MAX_IR_BUF + 3, GFP_KERNEL);
	if (!d->ir_buf)
		return -ENOMEM;

	d->status_led = devm_of_led_get(dev, 0);
	if (IS_ERR(d->status_led)) {
		if (PTR_ERR(d->status_led) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_warn(dev, "status LED unavailable (%ld), sec/led will be no-op\n",
			 PTR_ERR(d->status_led));
		d->status_led = NULL;
	}

	d->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(d->vdd)) {
		if (PTR_ERR(d->vdd) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		d->vdd = NULL;
	}

	d->mclk = devm_clk_get_optional(dev, "mclk");
	if (IS_ERR(d->mclk)) {
		if (PTR_ERR(d->mclk) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_warn(dev, "mclk unavailable: %ld\n", PTR_ERR(d->mclk));
		d->mclk = NULL;
	} else if (d->mclk) {
		ret = clk_set_rate(d->mclk, 24000000);
		if (ret)
			dev_warn(dev, "failed to set mclk to 24 MHz: %d\n", ret);
	}

	d->cresetb = devm_gpiod_get(dev, "cresetb", GPIOD_OUT_LOW);
	if (IS_ERR(d->cresetb))
		return dev_err_probe(dev, PTR_ERR(d->cresetb), "cresetb gpio\n");

	d->rst_n = devm_gpiod_get(dev, "rst-n", GPIOD_OUT_LOW);
	if (IS_ERR(d->rst_n))
		return dev_err_probe(dev, PTR_ERR(d->rst_n), "rst-n gpio\n");

	d->scl = devm_gpiod_get(dev, "scl", GPIOD_IN);
	if (IS_ERR(d->scl))
		return dev_err_probe(dev, PTR_ERR(d->scl), "scl gpio\n");

	d->sda = devm_gpiod_get(dev, "sda", GPIOD_IN);
	if (IS_ERR(d->sda))
		return dev_err_probe(dev, PTR_ERR(d->sda), "sda gpio\n");

	d->irq = devm_gpiod_get_optional(dev, "irq", GPIOD_IN);
	if (IS_ERR(d->irq))
		return dev_err_probe(dev, PTR_ERR(d->irq), "irq gpio\n");

	d->ir_led_en = devm_gpiod_get_optional(dev, "ir-led-en", GPIOD_OUT_LOW);
	if (IS_ERR(d->ir_led_en))
		return dev_err_probe(dev, PTR_ERR(d->ir_led_en), "ir-led-en gpio\n");

	sec_cls = sec_class_hlte_get();
	if (IS_ERR(sec_cls))
		return PTR_ERR(sec_cls);

	d->sec_led_dev = device_create_with_groups(sec_cls, dev, 0, d,
						   sec_led_groups, "led");
	if (IS_ERR(d->sec_led_dev))
		return PTR_ERR(d->sec_led_dev);

	d->sec_ir_dev = device_create_with_groups(sec_cls, dev, 0, d,
						  sec_ir_groups, "sec_ir");
	if (IS_ERR(d->sec_ir_dev)) {
		device_unregister(d->sec_led_dev);
		return PTR_ERR(d->sec_ir_dev);
	}

	d->sec_barcode_dev = device_create_with_groups(sec_cls, dev, 0, d,
						       sec_barcode_groups,
						       "sec_barcode_emul");
	if (IS_ERR(d->sec_barcode_dev)) {
		device_unregister(d->sec_ir_dev);
		device_unregister(d->sec_led_dev);
		return PTR_ERR(d->sec_barcode_dev);
	}

	platform_set_drvdata(pdev, d);
	schedule_delayed_work(&d->fw_work, msecs_to_jiffies(20));

	dev_info(dev, "hlte iCE40 IR/Mobeam & Light HAL bridge probed\n");
	return 0;
}

static void ice4_ir_hlte_remove(struct platform_device *pdev)
{
	struct ice4_ir_hlte *d = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&d->fw_work);
	if (!IS_ERR_OR_NULL(d->sec_barcode_dev))
		device_unregister(d->sec_barcode_dev);
	if (!IS_ERR_OR_NULL(d->sec_ir_dev))
		device_unregister(d->sec_ir_dev);
	if (!IS_ERR_OR_NULL(d->sec_led_dev))
		device_unregister(d->sec_led_dev);
}

static const struct of_device_id ice4_ir_hlte_of_match[] = {
	{ .compatible = "samsung,ice4-ir-hlte" },
	{ }
};
MODULE_DEVICE_TABLE(of, ice4_ir_hlte_of_match);

static struct platform_driver ice4_ir_hlte_driver = {
	.driver = {
		.name = "ice4-ir-hlte",
		.of_match_table = ice4_ir_hlte_of_match,
	},
	.probe = ice4_ir_hlte_probe,
	.remove = ice4_ir_hlte_remove,
};
module_platform_driver(ice4_ir_hlte_driver);

MODULE_DESCRIPTION("Samsung Galaxy Note 3 iCE40 IR/Barcode & Light HAL driver");
MODULE_LICENSE("GPL");
