// SPDX-License-Identifier: GPL-2.0-only
/*
 * MAX77803 Haptic + CAMSS_GP1 PWM vibrator driver for Samsung Galaxy Note 3 (hlte)
 *
 * Exposes both /sys/class/leds/vibrator (with transient trigger support for
 * Android AIDL/HIDL LED-trigger vibrator HAL) and /sys/class/timed_output/vibrator/enable.
 */

#include <linux/clk.h>
#include <linux/device.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/leds.h>
#include <linux/mfd/max77803-hlte.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#define MAX77803_PMIC_ADDR		0x66
#define MAX77803_PMIC_REG_LSCNFG	0x2B
#define MAX77803_LSCNFG_HAPTIC_EN	0x80

#define MAX77803_HAPTIC_REG_CONFIG2	0x02
#define MAX77803_HAPTIC_CFG2_ON		0xC2	/* LRA | MOTOR_EN | EXT_PWM | DIV_128 */
#define MAX77803_HAPTIC_CFG2_OFF	0x82	/* LRA | DIV_128 */

#define MAX77803_GP1_PWM_RATE_HZ	26087
#define MAX77803_MAX_TIMEOUT_MS		10000

struct max77803_haptic {
	struct i2c_client *haptic_client;
	struct i2c_client *pmic_client;
	struct clk *pwm_clk;
	struct regulator *vdd;
	struct led_classdev led;
	struct class *timed_class;
	struct device *timed_dev;
	struct hrtimer timer;
	struct work_struct timer_work;
	struct mutex lock;
	bool active;
	bool clk_on;
	bool vdd_on;
};

static int max77803_i2c_read_reg(struct i2c_client *client, u8 reg, u8 *val)
{
	s32 ret = i2c_smbus_read_byte_data(client, reg);

	if (ret < 0)
		return ret;
	*val = (u8)ret;
	return 0;
}

static int max77803_i2c_write_reg(struct i2c_client *client, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(client, reg, val);
}

static int max77803_i2c_update_reg(struct i2c_client *client, u8 reg, u8 mask, u8 val)
{
	u8 cur = 0;
	int ret;

	ret = max77803_i2c_read_reg(client, reg, &cur);
	if (ret)
		return ret;
	cur = (cur & ~mask) | (val & mask);
	return max77803_i2c_write_reg(client, reg, cur);
}

static int max77803_pmic_read_lscnfg(struct max77803_haptic *vib, u8 *val)
{
	if (vib->pmic_client)
		return max77803_i2c_read_reg(vib->pmic_client,
					     MAX77803_PMIC_REG_LSCNFG, val);
	return max77803_hlte_pmic_read(vib->haptic_client->adapter,
				       MAX77803_PMIC_REG_LSCNFG, val);
}

static int max77803_pmic_set_haptic(struct max77803_haptic *vib, bool enable)
{
	u8 val = enable ? MAX77803_LSCNFG_HAPTIC_EN : 0;

	if (vib->pmic_client)
		return max77803_i2c_update_reg(vib->pmic_client,
					       MAX77803_PMIC_REG_LSCNFG,
					       MAX77803_LSCNFG_HAPTIC_EN, val);
	return max77803_hlte_pmic_update(vib->haptic_client->adapter,
					 MAX77803_PMIC_REG_LSCNFG,
					 MAX77803_LSCNFG_HAPTIC_EN, val);
}

static int max77803_haptic_set_state(struct max77803_haptic *vib, bool enable)
{
	int ret = 0;

	mutex_lock(&vib->lock);
	if (enable == vib->active)
		goto out;

	if (enable) {
		if (!vib->vdd_on && vib->vdd) {
			ret = regulator_enable(vib->vdd);
			if (ret) {
				dev_err(&vib->haptic_client->dev,
					"vdd regulator_enable failed: %d\n", ret);
				goto out;
			}
			vib->vdd_on = true;
		}
		if (!vib->clk_on) {
			ret = clk_prepare_enable(vib->pwm_clk);
			if (ret) {
				dev_err(&vib->haptic_client->dev,
					"clk_prepare_enable failed: %d\n", ret);
				goto err_off_vdd;
			}
			vib->clk_on = true;
			ret = clk_set_duty_cycle(vib->pwm_clk, 92, 100);
			if (ret)
				dev_warn(&vib->haptic_client->dev,
					 "clk_set_duty_cycle failed: %d\n", ret);
		}
		ret = max77803_pmic_set_haptic(vib, true);
		if (ret) {
			dev_err(&vib->haptic_client->dev,
				"PMIC 0x66 LSCNFG enable failed: %d\n", ret);
			goto err_off_clk;
		}
		ret = max77803_i2c_write_reg(vib->haptic_client,
					     MAX77803_HAPTIC_REG_CONFIG2,
					     MAX77803_HAPTIC_CFG2_ON);
		if (ret) {
			dev_err(&vib->haptic_client->dev,
				"HAPTIC 0x48 CONFIG2 enable failed: %d\n", ret);
			max77803_pmic_set_haptic(vib, false);
			goto err_off_clk;
		}
		vib->active = true;
	} else {
		ret = max77803_i2c_write_reg(vib->haptic_client,
					     MAX77803_HAPTIC_REG_CONFIG2,
					     MAX77803_HAPTIC_CFG2_OFF);
		if (ret)
			dev_warn(&vib->haptic_client->dev,
				 "HAPTIC 0x48 CONFIG2 disable failed: %d\n", ret);
		ret = max77803_pmic_set_haptic(vib, false);
		if (ret)
			dev_warn(&vib->haptic_client->dev,
				 "PMIC 0x66 LSCNFG disable failed: %d\n", ret);
		if (vib->clk_on) {
			clk_disable_unprepare(vib->pwm_clk);
			vib->clk_on = false;
		}
		if (vib->vdd_on && vib->vdd) {
			regulator_disable(vib->vdd);
			vib->vdd_on = false;
		}
		vib->active = false;
	}

out:
	mutex_unlock(&vib->lock);
	return ret;

err_off_clk:
	if (vib->clk_on) {
		clk_disable_unprepare(vib->pwm_clk);
		vib->clk_on = false;
	}
err_off_vdd:
	if (vib->vdd_on && vib->vdd) {
		regulator_disable(vib->vdd);
		vib->vdd_on = false;
	}
	mutex_unlock(&vib->lock);
	return ret;
}

static int max77803_led_brightness_set(struct led_classdev *cdev,
				       enum led_brightness value)
{
	struct max77803_haptic *vib = container_of(cdev, struct max77803_haptic, led);

	return max77803_haptic_set_state(vib, value != LED_OFF);
}

static void max77803_timer_work(struct work_struct *work)
{
	struct max77803_haptic *vib = container_of(work, struct max77803_haptic,
						   timer_work);

	max77803_haptic_set_state(vib, false);
}

static enum hrtimer_restart max77803_timer_cb(struct hrtimer *timer)
{
	struct max77803_haptic *vib = container_of(timer, struct max77803_haptic,
						   timer);

	schedule_work(&vib->timer_work);
	return HRTIMER_NORESTART;
}

static ssize_t enable_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct max77803_haptic *vib = dev_get_drvdata(dev);
	int ms = 0;

	if (hrtimer_active(&vib->timer)) {
		ktime_t rem = hrtimer_get_remaining(&vib->timer);

		ms = max_t(int, 0, (int)ktime_to_ms(rem));
	}
	return sysfs_emit(buf, "%d\n", ms);
}

static ssize_t enable_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct max77803_haptic *vib = dev_get_drvdata(dev);
	int value;
	int ret;

	ret = kstrtoint(buf, 10, &value);
	if (ret)
		return ret;

	hrtimer_cancel(&vib->timer);
	cancel_work_sync(&vib->timer_work);

	if (value <= 0) {
		max77803_haptic_set_state(vib, false);
	} else {
		if (value > MAX77803_MAX_TIMEOUT_MS)
			value = MAX77803_MAX_TIMEOUT_MS;
		ret = max77803_haptic_set_state(vib, true);
		if (!ret)
			hrtimer_start(&vib->timer, ms_to_ktime(value),
				      HRTIMER_MODE_REL);
	}

	return count;
}
static DEVICE_ATTR_RW(enable);

static struct attribute *timed_vib_attrs[] = {
	&dev_attr_enable.attr,
	NULL,
};
ATTRIBUTE_GROUPS(timed_vib);

static int max77803_haptic_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct max77803_haptic *vib;
	u8 lscnfg = 0, cfg2 = 0;
	int ret;

	vib = devm_kzalloc(dev, sizeof(*vib), GFP_KERNEL);
	if (!vib)
		return -ENOMEM;

	vib->haptic_client = client;
	mutex_init(&vib->lock);
	INIT_WORK(&vib->timer_work, max77803_timer_work);
	hrtimer_init(&vib->timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	vib->timer.function = max77803_timer_cb;
	i2c_set_clientdata(client, vib);

	vib->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(vib->vdd))
		return dev_err_probe(dev, PTR_ERR(vib->vdd), "get vdd regulator\n");
	ret = regulator_set_voltage(vib->vdd, 2825000, 2825000);
	if (ret)
		dev_warn(dev, "vdd set_voltage(2825000) returned %d\n", ret);

	vib->pwm_clk = devm_clk_get(dev, "pwm");
	if (IS_ERR(vib->pwm_clk))
		return dev_err_probe(dev, PTR_ERR(vib->pwm_clk), "get pwm clk\n");

	ret = clk_set_rate(vib->pwm_clk, MAX77803_GP1_PWM_RATE_HZ);
	if (ret)
		dev_warn(dev, "clk_set_rate(%d) returned %d (actual=%lu)\n",
			 MAX77803_GP1_PWM_RATE_HZ, ret, clk_get_rate(vib->pwm_clk));

	if (!IS_ENABLED(CONFIG_CHARGER_MAX77803_HLTE)) {
		vib->pmic_client = i2c_new_dummy_device(client->adapter,
							MAX77803_PMIC_ADDR);
		if (IS_ERR(vib->pmic_client))
			return dev_err_probe(dev, PTR_ERR(vib->pmic_client),
					     "register dummy PMIC client 0x66\n");
	}

	ret = max77803_pmic_read_lscnfg(vib, &lscnfg);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret)
		dev_warn(dev, "PMIC 0x66 initial read failed: %d\n", ret);
	ret = max77803_i2c_read_reg(vib->haptic_client, MAX77803_HAPTIC_REG_CONFIG2, &cfg2);
	if (ret)
		dev_warn(dev, "Haptic 0x48 initial read failed: %d\n", ret);
	dev_info(dev, "probed MAX77803 haptic (clk=%lu Hz, LSCNFG=0x%02x, CFG2=0x%02x)\n",
		 clk_get_rate(vib->pwm_clk), lscnfg, cfg2);

	vib->led.name = "vibrator";
	vib->led.max_brightness = LED_FULL;
	vib->led.default_trigger = "transient";
	vib->led.brightness_set_blocking = max77803_led_brightness_set;

	ret = devm_led_classdev_register(dev, &vib->led);
	if (ret) {
		i2c_unregister_device(vib->pmic_client);
		return dev_err_probe(dev, ret, "led_classdev_register\n");
	}

	vib->timed_class = class_create("timed_output");
	if (IS_ERR(vib->timed_class)) {
		dev_warn(dev, "timed_output class_create failed: %ld\n",
			 PTR_ERR(vib->timed_class));
		vib->timed_class = NULL;
	} else {
		vib->timed_dev = device_create_with_groups(vib->timed_class, dev, 0,
							   vib, timed_vib_groups,
							   "vibrator");
		if (IS_ERR(vib->timed_dev)) {
			dev_warn(dev, "timed_output device create failed: %ld\n",
				 PTR_ERR(vib->timed_dev));
			vib->timed_dev = NULL;
		}
	}

	return 0;
}

static void max77803_haptic_remove(struct i2c_client *client)
{
	struct max77803_haptic *vib = i2c_get_clientdata(client);

	hrtimer_cancel(&vib->timer);
	cancel_work_sync(&vib->timer_work);
	max77803_haptic_set_state(vib, false);

	if (vib->timed_dev)
		device_unregister(vib->timed_dev);
	if (vib->timed_class)
		class_destroy(vib->timed_class);
	if (vib->pmic_client)
		i2c_unregister_device(vib->pmic_client);
}

static const struct of_device_id max77803_haptic_of_match[] = {
	{ .compatible = "maxim,max77803-haptic-hlte" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77803_haptic_of_match);

static const struct i2c_device_id max77803_haptic_id[] = {
	{ "max77803-haptic" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max77803_haptic_id);

static struct i2c_driver max77803_haptic_driver = {
	.driver = {
		.name = "max77803-haptic-hlte",
		.of_match_table = max77803_haptic_of_match,
	},
	.probe = max77803_haptic_probe,
	.remove = max77803_haptic_remove,
	.id_table = max77803_haptic_id,
};
module_i2c_driver(max77803_haptic_driver);

MODULE_DESCRIPTION("MAX77803 Haptic Vibrator driver for Samsung Galaxy Note 3 (hlte)");
MODULE_LICENSE("GPL");
