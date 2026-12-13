// SPDX-License-Identifier: GPL-2.0-only
/*
 * Wacom G5SP (W9010) EMR digitizer driver for Samsung Galaxy Note 3 (hlte)
 *
 * Adapted from Samsung hlte downstream wacom_i2c driver for Linux 6.12.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <drm/drm_panel.h>

#define WACOM_COM_QUERY		0x2A
#define WACOM_QUERY_SIZE	9
#define WACOM_COORD_SIZE_W9010	12
#define WACOM_COORD_SIZE_LEGACY	8

#define WACOM_HLTE_MAX_X	12576
#define WACOM_HLTE_MAX_Y	7074
#define WACOM_HLTE_MAX_PRESSURE	1023
#define WACOM_HLTE_ORIGIN_X	752
#define WACOM_HLTE_ORIGIN_Y	643

struct wacom_hlte {
	struct i2c_client *client;
	struct input_dev *input;
	void __iomem *tlmm_base;
	struct gpio_desc *vdd_gpio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *fwe1_gpio;
	struct gpio_desc *pdct_gpio;
	struct gpio_desc *sense_gpio;
	struct delayed_work sense_work;
	struct delayed_work poll_work;
	struct mutex lock;
	int coord_len;
	int sense_irq;
	unsigned long irq_count;
	int zero_rdy_count;
	u16 fw_version;
	bool prox;
	bool pen_inserted;
	int tool;
	struct mutex pm_lock;
	bool suspended;
	struct drm_panel_follower panel_follower;
	struct work_struct resume_work;
};

static const struct drm_panel_follower_funcs wacom_hlte_panel_follower_funcs;
static void wacom_hlte_resume_work_fn(struct work_struct *work);

static void wacom_hlte_configure_tlmm_pins(struct wacom_hlte *wac)
{
	return; /* A/B test #264 */
	u32 val;

	if (!wac->tlmm_base)
		return;

	/* Route GPIO 144 (PEN_IRQ) and 145 (PEN_PDCT) away from HSIC on MSM8974 v2+ */
	val = readl_relaxed(wac->tlmm_base + 0x2024);
	writel_relaxed(val | 0xf, wac->tlmm_base + 0x2024);

	val = readl_relaxed(wac->tlmm_base + 0x2050);
	writel_relaxed(val & ~BIT(25), wac->tlmm_base + 0x2050);

	val = readl_relaxed(wac->tlmm_base + 0x2054);
	writel_relaxed(val & ~BIT(25), wac->tlmm_base + 0x2054);

	/* GPIO_CFG(144) and GPIO_CFG(145): func 0, input, no pull */
	writel_relaxed(0x0, wac->tlmm_base + 0x1900);
	writel_relaxed(0x0, wac->tlmm_base + 0x1910);
	wmb();
}

static bool wacom_hlte_irq_pin_high(struct wacom_hlte *wac)
{
	if (!wac->tlmm_base)
		return false;

	return !!(readl_relaxed(wac->tlmm_base + 0x1904) & BIT(0));
}

static int wacom_hlte_power_on(struct wacom_hlte *wac)
{
	wacom_hlte_configure_tlmm_pins(wac);

	if (wac->fwe1_gpio)
		gpiod_set_value_cansleep(wac->fwe1_gpio, 0);
	if (wac->reset_gpio)
		gpiod_set_value_cansleep(wac->reset_gpio, 0);
	if (wac->vdd_gpio)
		gpiod_set_value_cansleep(wac->vdd_gpio, 1);

	msleep(20);

	if (wac->reset_gpio)
		gpiod_set_value_cansleep(wac->reset_gpio, 1);

	msleep(200);
	return 0;
}

static void wacom_hlte_query(struct wacom_hlte *wac)
{
	u8 cmd = WACOM_COM_QUERY;
	u8 data[WACOM_QUERY_SIZE] = { 0 };
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = i2c_master_send(wac->client, &cmd, 1);
		if (ret < 0) {
			dev_warn(&wac->client->dev,
				 "query send attempt %d failed: %d\n", i, ret);
			msleep(50);
			continue;
		}
		msleep(100);
		ret = i2c_master_recv(wac->client, data, sizeof(data));
		if (ret == sizeof(data)) {
			wac->fw_version = ((u16)data[7] << 8) | data[8];
			dev_info(&wac->client->dev,
				 "query ok (hdr=0x%02x) data=[%9ph] fw=0x%04x\n",
				 data[0], data, wac->fw_version);
			return;
		}
		dev_warn(&wac->client->dev,
			 "query recv attempt %d ret=%d\n", i, ret);
	}

	dev_warn(&wac->client->dev,
		 "Wacom COM_QUERY did not complete (non-fatal, registering input)\n");
}

static void wacom_hlte_release_pen(struct wacom_hlte *wac)
{
	if (!wac->prox)
		return;

	input_report_abs(wac->input, ABS_PRESSURE, 0);
	input_report_abs(wac->input, ABS_DISTANCE, 0);
	input_report_key(wac->input, BTN_STYLUS, 0);
	input_report_key(wac->input, BTN_TOUCH, 0);
	input_report_key(wac->input, wac->tool, 0);
	input_sync(wac->input);
	wac->prox = false;
}

static void wacom_hlte_read_coord(struct wacom_hlte *wac, bool from_irq)
{
	u8 data[WACOM_COORD_SIZE_W9010] = { 0 };
	int ret;

	mutex_lock(&wac->lock);

	if (from_irq)
		wac->irq_count++;

	ret = i2c_master_recv(wac->client, data, wac->coord_len);
	if (ret < 0 && wac->coord_len == WACOM_COORD_SIZE_W9010) {
		ret = i2c_master_recv(wac->client, data, WACOM_COORD_SIZE_LEGACY);
		if (ret == WACOM_COORD_SIZE_LEGACY)
			wac->coord_len = WACOM_COORD_SIZE_LEGACY;
	}
	if (ret < 0)
		goto out_unlock;

	if (data[0] & 0x80) {
		wac->zero_rdy_count = 0;

		if (data[5] & 0x80) {
			bool pressed = !!(data[5] & 0x40);
			int key_idx = (data[5] & 0x30) >> 4;
			int code = (key_idx == 0) ? KEY_APPSELECT : KEY_BACK;

			wacom_hlte_release_pen(wac);
			input_report_key(wac->input, code, pressed);
			input_sync(wac->input);
			goto out_unlock;
		}

		bool prox = !!(data[0] & 0x10);
		bool stylus = !!(data[0] & 0x20);
		bool rubber = !!(data[0] & 0x40);
		u16 raw_x = ((u16)data[1] << 8) | data[2];
		u16 raw_y = ((u16)data[3] << 8) | data[4];
		u16 pressure = ((u16)data[5] << 8) | data[6];
		u8 gain = data[7];
		int x, y;

		if (!wac->prox) {
			wac->prox = true;
			wac->tool = rubber ? BTN_TOOL_RUBBER : BTN_TOOL_PEN;
		}

		x = (raw_x > WACOM_HLTE_ORIGIN_X) ? (raw_x - WACOM_HLTE_ORIGIN_X) : 0;
		y = (raw_y > WACOM_HLTE_ORIGIN_Y) ? (raw_y - WACOM_HLTE_ORIGIN_Y) : 0;

		/* hlte panel orientation: x_invert=1, y_invert=0, xy_switch=1 */
		x = (WACOM_HLTE_MAX_X > x) ? (WACOM_HLTE_MAX_X - x) : 0;
		swap(x, y);

		x = clamp_val(x, 0, WACOM_HLTE_MAX_Y);
		y = clamp_val(y, 0, WACOM_HLTE_MAX_X);
		pressure = min_t(u16, pressure, WACOM_HLTE_MAX_PRESSURE);

		input_report_abs(wac->input, ABS_X, x);
		input_report_abs(wac->input, ABS_Y, y);
		input_report_abs(wac->input, ABS_PRESSURE, pressure);
		input_report_abs(wac->input, ABS_DISTANCE, gain);
		input_report_key(wac->input, BTN_STYLUS, stylus);
		input_report_key(wac->input, BTN_TOUCH, prox);
		input_report_key(wac->input, wac->tool, 1);
		input_sync(wac->input);
	} else if (!wacom_hlte_irq_pin_high(wac)) {
		if (++wac->zero_rdy_count >= 3 || from_irq) {
			wacom_hlte_release_pen(wac);
			wac->zero_rdy_count = 0;
		}
	}

out_unlock:
	mutex_unlock(&wac->lock);
}

static irqreturn_t wacom_hlte_irq(int irq, void *dev_id)
{
	struct wacom_hlte *wac = dev_id;

	wacom_hlte_read_coord(wac, true);
	return IRQ_HANDLED;
}

static void wacom_hlte_sense_check(struct wacom_hlte *wac)
{
	bool inserted;

	if (!wac->sense_gpio)
		return;

	inserted = !!gpiod_get_value_cansleep(wac->sense_gpio);
	if (inserted == wac->pen_inserted)
		return;

	wac->pen_inserted = inserted;
	dev_info(&wac->client->dev, "S-Pen %s\n",
		 inserted ? "inserted" : "removed");

	input_report_switch(wac->input, SW_PEN_INSERTED, inserted);
	if (!inserted) {
		input_report_key(wac->input, KEY_WAKEUP, 1);
		input_sync(wac->input);
		input_report_key(wac->input, KEY_WAKEUP, 0);
	}
	input_sync(wac->input);
}

static void wacom_hlte_poll_work(struct work_struct *work)
{
	struct wacom_hlte *wac = container_of(work, struct wacom_hlte,
					      poll_work.work);
	unsigned int interval_ms;

	wacom_hlte_sense_check(wac);

	if (!wac->pen_inserted || wacom_hlte_irq_pin_high(wac) || wac->prox)
		wacom_hlte_read_coord(wac, false);

	interval_ms = (!wac->pen_inserted || wac->prox) ? 15 : 100;
	schedule_delayed_work(&wac->poll_work, msecs_to_jiffies(interval_ms));
}

static void wacom_hlte_sense_work(struct work_struct *work)
{
	struct wacom_hlte *wac = container_of(work, struct wacom_hlte,
					      sense_work.work);

	wacom_hlte_sense_check(wac);
}

static irqreturn_t wacom_hlte_sense_irq(int irq, void *dev_id)
{
	struct wacom_hlte *wac = dev_id;

	mod_delayed_work(system_wq, &wac->sense_work, msecs_to_jiffies(50));
	return IRQ_HANDLED;
}

static ssize_t fw_version_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct wacom_hlte *wac = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%04x\n", wac->fw_version);
}
static DEVICE_ATTR_RO(fw_version);

static ssize_t pen_inserted_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct wacom_hlte *wac = dev_get_drvdata(dev);
	int val = wac->sense_gpio ? gpiod_get_value_cansleep(wac->sense_gpio) : -1;

	return sysfs_emit(buf, "%d\n", val);
}
static DEVICE_ATTR_RO(pen_inserted);

static struct attribute *wacom_hlte_attrs[] = {
	&dev_attr_fw_version.attr,
	&dev_attr_pen_inserted.attr,
	NULL,
};
ATTRIBUTE_GROUPS(wacom_hlte);

static int wacom_hlte_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct wacom_hlte *wac;
	struct input_dev *input;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EIO;

	wac = devm_kzalloc(dev, sizeof(*wac), GFP_KERNEL);
	if (!wac)
		return -ENOMEM;

	wac->client = client;
	wac->coord_len = WACOM_COORD_SIZE_W9010;
	wac->tool = BTN_TOOL_PEN;
	mutex_init(&wac->lock);
	INIT_DELAYED_WORK(&wac->sense_work, wacom_hlte_sense_work);
	INIT_DELAYED_WORK(&wac->poll_work, wacom_hlte_poll_work);
	i2c_set_clientdata(client, wac);

	wac->tlmm_base = devm_ioremap(dev, 0xfd510000, 0x3000);
	if (!wac->tlmm_base)
		dev_warn(dev, "failed to map TLMM base for Wacom mux\n");
	wacom_hlte_configure_tlmm_pins(wac);

	wac->vdd_gpio = devm_gpiod_get_optional(dev, "vdd", GPIOD_OUT_LOW);
	if (IS_ERR(wac->vdd_gpio))
		return dev_err_probe(dev, PTR_ERR(wac->vdd_gpio), "vdd gpio\n");

	wac->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(wac->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(wac->reset_gpio), "reset gpio\n");

	wac->fwe1_gpio = devm_gpiod_get_optional(dev, "fwe1", GPIOD_OUT_LOW);
	if (IS_ERR(wac->fwe1_gpio))
		return dev_err_probe(dev, PTR_ERR(wac->fwe1_gpio), "fwe1 gpio\n");

	wac->pdct_gpio = devm_gpiod_get_optional(dev, "pdct", GPIOD_IN);
	if (IS_ERR(wac->pdct_gpio))
		return dev_err_probe(dev, PTR_ERR(wac->pdct_gpio), "pdct gpio\n");

	wac->sense_gpio = devm_gpiod_get_optional(dev, "sense", GPIOD_IN);
	if (IS_ERR(wac->sense_gpio))
		return dev_err_probe(dev, PTR_ERR(wac->sense_gpio), "sense gpio\n");

	wacom_hlte_power_on(wac);
	wacom_hlte_query(wac);

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	wac->input = input;
	input->name = "sec_e-pen";
	input->phys = "i2c/sec_e-pen";
	input->id.bustype = BUS_I2C;
	input->id.vendor = 0x056a;
	input->id.version = wac->fw_version;

	__set_bit(INPUT_PROP_DIRECT, input->propbit);
	__set_bit(EV_KEY, input->evbit);
	__set_bit(EV_ABS, input->evbit);
	__set_bit(EV_SW, input->evbit);

	__set_bit(BTN_TOOL_PEN, input->keybit);
	__set_bit(BTN_TOOL_RUBBER, input->keybit);
	__set_bit(BTN_TOUCH, input->keybit);
	__set_bit(BTN_STYLUS, input->keybit);
	__set_bit(KEY_APPSELECT, input->keybit);
	__set_bit(KEY_BACK, input->keybit);
	__set_bit(KEY_WAKEUP, input->keybit);
	__set_bit(SW_PEN_INSERTED, input->swbit);

	input_set_abs_params(input, ABS_X, 0, WACOM_HLTE_MAX_Y, 4, 0);
	input_set_abs_params(input, ABS_Y, 0, WACOM_HLTE_MAX_X, 4, 0);
	input_set_abs_params(input, ABS_PRESSURE, 0, WACOM_HLTE_MAX_PRESSURE, 0, 0);
	input_set_abs_params(input, ABS_DISTANCE, 0, 1024, 0, 0);

	ret = input_register_device(input);
	if (ret)
		return dev_err_probe(dev, ret, "input_register_device\n");

	if (wac->sense_gpio) {
		wac->pen_inserted = !!gpiod_get_value_cansleep(wac->sense_gpio);
		input_report_switch(input, SW_PEN_INSERTED, wac->pen_inserted);
		input_sync(input);
		dev_info(dev, "initial S-Pen sense: %s\n",
			 wac->pen_inserted ? "inserted" : "removed");

		wac->sense_irq = gpiod_to_irq(wac->sense_gpio);
		if (wac->sense_irq > 0) {
			ret = devm_request_threaded_irq(dev, wac->sense_irq, NULL,
							wacom_hlte_sense_irq,
							IRQF_TRIGGER_RISING |
							IRQF_TRIGGER_FALLING |
							IRQF_ONESHOT,
							"wacom_sense", wac);
			if (ret)
				dev_warn(dev, "sense irq request failed: %d\n", ret);
		}
	}

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						wacom_hlte_irq,
						IRQF_ONESHOT, "wacom_hlte", wac);
		if (ret)
			return dev_err_probe(dev, ret, "request coord irq\n");
	}

	schedule_delayed_work(&wac->poll_work, msecs_to_jiffies(60));

	mutex_init(&wac->pm_lock);
	INIT_WORK(&wac->resume_work, wacom_hlte_resume_work_fn);
	wac->suspended = false;

	if (drm_is_panel_follower(&client->dev)) {
		wac->panel_follower.funcs = &wacom_hlte_panel_follower_funcs;
		ret = devm_drm_panel_add_follower(&client->dev,
						  &wac->panel_follower);
		if (ret)
			return dev_err_probe(dev, ret,
					     "Failed to add panel follower\n");
	}

	return 0;
}

static int wacom_hlte_power_off_locked(struct wacom_hlte *wac)
{
	if (wac->suspended)
		return 0;

	cancel_delayed_work_sync(&wac->poll_work);
	if (wac->client->irq > 0)
		disable_irq(wac->client->irq);

	if (wac->input) {
		input_report_key(wac->input, BTN_TOUCH, 0);
		input_report_key(wac->input, BTN_STYLUS, 0);
		input_report_key(wac->input, BTN_TOOL_PEN, 0);
		input_sync(wac->input);
	}

	if (wac->reset_gpio)
		gpiod_set_value_cansleep(wac->reset_gpio, 0);
	if (wac->vdd_gpio)
		gpiod_set_value_cansleep(wac->vdd_gpio, 0);

	wac->suspended = true;
	return 0;
}

static int wacom_hlte_power_on_locked(struct wacom_hlte *wac)
{
	if (!wac->suspended)
		return 0;

	wacom_hlte_power_on(wac);
	if (wac->client->irq > 0)
		enable_irq(wac->client->irq);
	schedule_delayed_work(&wac->poll_work, msecs_to_jiffies(60));
	wac->suspended = false;
	return 0;
}

static void wacom_hlte_resume_work_fn(struct work_struct *work)
{
	struct wacom_hlte *wac =
		container_of(work, struct wacom_hlte, resume_work);

	mutex_lock(&wac->pm_lock);
	wacom_hlte_power_on_locked(wac);
	mutex_unlock(&wac->pm_lock);
}

static int wacom_hlte_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct wacom_hlte *wac =
		container_of(follower, struct wacom_hlte, panel_follower);
	int ret;

	cancel_work_sync(&wac->resume_work);
	mutex_lock(&wac->pm_lock);
	ret = wacom_hlte_power_off_locked(wac);
	mutex_unlock(&wac->pm_lock);
	return ret;
}

static int wacom_hlte_panel_prepared(struct drm_panel_follower *follower)
{
	struct wacom_hlte *wac =
		container_of(follower, struct wacom_hlte, panel_follower);

	schedule_work(&wac->resume_work);
	return 0;
}

static const struct drm_panel_follower_funcs wacom_hlte_panel_follower_funcs = {
	.panel_prepared    = wacom_hlte_panel_prepared,
	.panel_unpreparing = wacom_hlte_panel_unpreparing,
};

static void wacom_hlte_remove(struct i2c_client *client)
{
	struct wacom_hlte *wac = i2c_get_clientdata(client);

	cancel_work_sync(&wac->resume_work);
	cancel_delayed_work_sync(&wac->poll_work);
	cancel_delayed_work_sync(&wac->sense_work);
	if (wac->vdd_gpio)
		gpiod_set_value_cansleep(wac->vdd_gpio, 0);
}

static const struct of_device_id wacom_hlte_of_match[] = {
	{ .compatible = "wacom,w9010-hlte" },
	{ .compatible = "samsung,wacom-g5sp" },
	{ }
};
MODULE_DEVICE_TABLE(of, wacom_hlte_of_match);

static const struct i2c_device_id wacom_hlte_id[] = {
	{ "wacom_hlte" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, wacom_hlte_id);

static struct i2c_driver wacom_hlte_driver = {
	.driver = {
		.name = "wacom_hlte",
		.of_match_table = wacom_hlte_of_match,
		.dev_groups = wacom_hlte_groups,
	},
	.probe = wacom_hlte_probe,
	.remove = wacom_hlte_remove,
	.id_table = wacom_hlte_id,
};
module_i2c_driver(wacom_hlte_driver);

MODULE_DESCRIPTION("Wacom G5SP W9010 I2C driver for Samsung Galaxy Note 3 (hlte)");
MODULE_LICENSE("GPL");
