// SPDX-License-Identifier: GPL-2.0
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define S5K6B2_WIDTH       1936
#define S5K6B2_HEIGHT      1090
#define S5K6B2_PIXEL_RATE  58560000ULL

struct s5k6b2_reg {
	u16 reg;
	u8 val;
};

static const struct s5k6b2_reg s5k6b2_init_regs[] = {
	{ 0x31d3, 0x01 }, { 0x3426, 0x3a }, { 0x340d, 0x30 }, { 0x3067, 0x25 },
	{ 0x307d, 0x08 }, { 0x307e, 0x08 }, { 0x307f, 0x08 }, { 0x3080, 0x04 },
	{ 0x3073, 0x73 }, { 0x3074, 0x45 }, { 0x3075, 0xd4 }, { 0x3085, 0xf0 },
	{ 0x3068, 0x55 }, { 0x3069, 0x00 }, { 0x3063, 0x08 }, { 0x3064, 0x00 },
	{ 0x3010, 0x04 }, { 0x3247, 0x11 }, { 0x3083, 0x00 }, { 0x3084, 0x10 },
};

static const struct s5k6b2_reg s5k6b2_res0_regs[] = {
	{ 0x0306, 0x00 }, { 0x0307, 0xb7 }, { 0x3351, 0x02 }, { 0x3352, 0xdc },
	{ 0x3353, 0x00 }, { 0x3354, 0x00 }, { 0x7339, 0x03 }, { 0x0202, 0x04 },
	{ 0x0203, 0x5c }, { 0x0204, 0x00 }, { 0x0205, 0x22 }, { 0x0340, 0x04 },
	{ 0x0341, 0x6d }, { 0x0344, 0x00 }, { 0x0345, 0x00 }, { 0x0346, 0x00 },
	{ 0x0347, 0x02 }, { 0x0348, 0x07 }, { 0x0349, 0x8f }, { 0x034a, 0x04 },
	{ 0x034b, 0x43 }, { 0x034c, 0x07 }, { 0x034d, 0x90 }, { 0x034e, 0x04 },
	{ 0x034f, 0x42 },
};

struct s5k6b2 {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *test_pattern;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
	struct clk *xclk;
	struct regulator *vdd;
	struct regulator *vio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *stby_gpio;
	struct gpio_desc *vana_gpio;
	struct gpio_desc *vio_gpio;
	bool streaming;
	bool hw_on;
};

static inline struct s5k6b2 *to_s5k6b2(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k6b2, sd);
}

static int s5k6b2_read16(struct i2c_client *c, u16 reg, u16 *val)
{
	u8 w[2] = { reg >> 8, reg & 0xff };
	u8 r[2] = { 0, 0 };
	struct i2c_msg m[2] = {
		{ .addr = c->addr, .flags = 0, .len = 2, .buf = w },
		{ .addr = c->addr, .flags = I2C_M_RD, .len = 2, .buf = r },
	};
	int ret = i2c_transfer(c->adapter, m, 2);
	if (ret != 2) return ret < 0 ? ret : -EIO;
	*val = ((u16)r[0] << 8) | r[1];
	return 0;
}

static int s5k6b2_write8(struct i2c_client *c, u16 reg, u8 val)
{
	u8 b[3] = { reg >> 8, reg & 0xff, val };
	int ret = i2c_master_send(c, b, 3);
	return ret == 3 ? 0 : (ret < 0 ? ret : -EIO);
}

static int s5k6b2_write_table(struct i2c_client *c, const struct s5k6b2_reg *tbl, size_t n)
{
	size_t i;
	int ret;

	for (i = 0; i < n; i++) {
		ret = s5k6b2_write8(c, tbl[i].reg, tbl[i].val);
		if (ret) return ret;
	}
	return 0;
}

static int s5k6b2_power_on(struct s5k6b2 *s)
{
	int ret;

	gpiod_set_value_cansleep(s->reset_gpio, 0);
	gpiod_set_value_cansleep(s->stby_gpio, 0);
	if (s->vdd) {
		ret = regulator_enable(s->vdd);
		if (ret) return ret;
		msleep(5);
	}
	if (s->vana_gpio) { gpiod_set_value_cansleep(s->vana_gpio, 1); msleep(5); }
	if (s->vio_gpio)  { gpiod_set_value_cansleep(s->vio_gpio, 1);  msleep(5); }
	if (s->vio) {
		ret = regulator_enable(s->vio);
		if (ret) return ret;
		msleep(5);
	}
	ret = clk_prepare_enable(s->xclk);
	if (ret) return ret;
	ret = clk_set_rate(s->xclk, 19200000);
	dev_info(&s->client->dev, "xclk set 19.2M ret=%d rate=%lu Hz\n", ret, clk_get_rate(s->xclk));
	msleep(5);
	gpiod_set_value_cansleep(s->reset_gpio, 1);
	msleep(20);
	return 0;
}

static void s5k6b2_power_off(struct s5k6b2 *s)
{
	clk_disable_unprepare(s->xclk);
	gpiod_set_value_cansleep(s->reset_gpio, 0);
	if (s->vio) regulator_disable(s->vio);
	if (s->vio_gpio)  gpiod_set_value_cansleep(s->vio_gpio, 0);
	if (s->vana_gpio) gpiod_set_value_cansleep(s->vana_gpio, 0);
	if (s->vdd) regulator_disable(s->vdd);
}

static int s5k6b2_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct s5k6b2 *s = to_s5k6b2(sd);
	struct i2c_client *c = s->client;
	int ret;

	if (enable == s->streaming)
		return 0;

	if (enable) {
		u16 id = 0, fc1 = 0, fc2 = 0;
		ret = s5k6b2_power_on(s);
		if (ret) return ret;
		ret = s5k6b2_read16(c, 0x0000, &id);
		dev_info(&c->dev, "s_stream power_on ID=0x%04x ret=%d\n", id, ret);
		if (ret) { s5k6b2_power_off(s); return ret; }

		ret = s5k6b2_write_table(c, s5k6b2_init_regs, ARRAY_SIZE(s5k6b2_init_regs));
		if (ret) { dev_err(&c->dev, "init_regs failed: %d\n", ret); s5k6b2_power_off(s); return ret; }
		ret = s5k6b2_write_table(c, s5k6b2_res0_regs, ARRAY_SIZE(s5k6b2_res0_regs));
		if (ret) { dev_err(&c->dev, "res0_regs failed: %d\n", ret); s5k6b2_power_off(s); return ret; }
		s->hw_on = true;
		ret = v4l2_ctrl_handler_setup(&s->ctrls);
		if (ret) { dev_err(&c->dev, "ctrl setup failed: %d\n", ret); s->hw_on = false; s5k6b2_power_off(s); return ret; }
		ret = s5k6b2_write8(c, 0x0100, 0x01); /* STREAM ON */
		if (ret) { s->hw_on = false; s5k6b2_power_off(s); return ret; }
		s->streaming = true;
		msleep(100);
		s5k6b2_read16(c, 0x0004, &fc1);
		msleep(100);
		s5k6b2_read16(c, 0x0004, &fc2);
		dev_info(&c->dev, "s5k6b2yx: STREAM ON (1936x1090 RAW10 1-lane) FRAME_CNT: t1=0x%02x t2=0x%02x\n",
			 fc1 & 0xff, fc2 & 0xff);
	} else {
		s5k6b2_write8(c, 0x0100, 0x00);
		msleep(5);
		s->hw_on = false;
		s5k6b2_power_off(s);
		s->streaming = false;
		dev_info(&c->dev, "s5k6b2yx: STREAM OFF\n");
	}
	return 0;
}

static int s5k6b2_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0) return -EINVAL;
	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	return 0;
}

static int s5k6b2_get_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	fmt->format.width = S5K6B2_WIDTH;
	fmt->format.height = S5K6B2_HEIGHT;
	fmt->format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	return 0;
}

static const struct v4l2_subdev_video_ops s5k6b2_video_ops = {
	.s_stream = s5k6b2_s_stream,
};

static const struct v4l2_subdev_pad_ops s5k6b2_pad_ops = {
	.enum_mbus_code = s5k6b2_enum_mbus_code,
	.get_fmt = s5k6b2_get_fmt,
	.set_fmt = s5k6b2_get_fmt,
};

static const struct v4l2_subdev_ops s5k6b2_subdev_ops = {
	.video = &s5k6b2_video_ops,
	.pad = &s5k6b2_pad_ops,
};

static const char * const s5k6b2_tp_menu[] = {
	"Disabled", "Solid Color", "Color Bars"
};

static int s5k6b2_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k6b2 *s = container_of(ctrl->handler, struct s5k6b2, ctrls);
	struct i2c_client *c = s->client;
	bool hold = s->streaming;
	int ret = 0;

	if (!s->hw_on)
		return 0;

	if (hold) {
		ret = s5k6b2_write8(c, 0x0104, 0x01); /* group hold on */
		if (ret)
			return ret;
	}
	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = s5k6b2_write8(c, 0x0202, (ctrl->val >> 8) & 0xff);
		if (!ret)
			ret = s5k6b2_write8(c, 0x0203, ctrl->val & 0xff);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = s5k6b2_write8(c, 0x0204, (ctrl->val >> 8) & 0xff);
		if (!ret)
			ret = s5k6b2_write8(c, 0x0205, ctrl->val & 0xff);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = s5k6b2_write8(c, 0x0601, ctrl->val);
		break;
	}
	if (hold)
		s5k6b2_write8(c, 0x0104, 0x00); /* group hold off */
	return ret;
}

static const struct v4l2_ctrl_ops s5k6b2_ctrl_ops = {
	.s_ctrl = s5k6b2_s_ctrl,
};

static int s5k6b2_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k6b2 *s;
	u16 chip_id = 0;
	int ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s) return -ENOMEM;
	s->client = client;

	s->xclk = devm_clk_get(dev, "xclk");
	if (IS_ERR(s->xclk)) return PTR_ERR(s->xclk);

	s->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(s->vdd)) {
		if (PTR_ERR(s->vdd) == -EPROBE_DEFER) return -EPROBE_DEFER;
		s->vdd = NULL;
	}
	s->vio = devm_regulator_get_optional(dev, "vio");
	if (IS_ERR(s->vio)) {
		if (PTR_ERR(s->vio) == -EPROBE_DEFER) return -EPROBE_DEFER;
		s->vio = NULL;
	}

	s->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	s->stby_gpio  = devm_gpiod_get_optional(dev, "standby", GPIOD_OUT_LOW);
	s->vana_gpio  = devm_gpiod_get_optional(dev, "vana", GPIOD_OUT_LOW);
	s->vio_gpio   = devm_gpiod_get_optional(dev, "vio", GPIOD_OUT_LOW);

	ret = s5k6b2_power_on(s);
	if (ret) return ret;
	ret = s5k6b2_read16(client, 0x0000, &chip_id);
	s5k6b2_power_off(s);
	if (ret || chip_id != 0x6b20) {
		dev_err(dev, "s5k6b2yx ID mismatch: 0x%04x (ret=%d)\n", chip_id, ret);
		return -ENODEV;
	}
	dev_info(dev, "s5k6b2yx detected (ID=0x%04x)\n", chip_id);

	v4l2_i2c_subdev_init(&s->sd, client, &s5k6b2_subdev_ops);
	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret) return ret;

	v4l2_ctrl_handler_init(&s->ctrls, 4);
	s->pixel_rate = v4l2_ctrl_new_std(&s->ctrls, &s5k6b2_ctrl_ops,
					  V4L2_CID_PIXEL_RATE,
					  S5K6B2_PIXEL_RATE, S5K6B2_PIXEL_RATE, 1,
					  S5K6B2_PIXEL_RATE);
	s->test_pattern = v4l2_ctrl_new_std_menu_items(&s->ctrls, &s5k6b2_ctrl_ops,
						       V4L2_CID_TEST_PATTERN,
						       ARRAY_SIZE(s5k6b2_tp_menu) - 1,
						       0, 0, s5k6b2_tp_menu);
	s->exposure = v4l2_ctrl_new_std(&s->ctrls, &s5k6b2_ctrl_ops,
					V4L2_CID_EXPOSURE, 4, 1600, 1, 0x045c);
	s->gain = v4l2_ctrl_new_std(&s->ctrls, &s5k6b2_ctrl_ops,
				    V4L2_CID_ANALOGUE_GAIN, 32, 512, 1, 0x0040);
	s->sd.ctrl_handler = &s->ctrls;
	if (s->ctrls.error) return s->ctrls.error;

	return v4l2_async_register_subdev(&s->sd);
}

static const struct of_device_id s5k6b2_of_match[] = {
	{ .compatible = "samsung,s5k6b2yx" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k6b2_of_match);

static struct i2c_driver s5k6b2_driver = {
	.driver = {
		.name = "s5k6b2yx",
		.of_match_table = s5k6b2_of_match,
	},
	.probe = s5k6b2_probe,
};
module_i2c_driver(s5k6b2_driver);
MODULE_LICENSE("GPL");
