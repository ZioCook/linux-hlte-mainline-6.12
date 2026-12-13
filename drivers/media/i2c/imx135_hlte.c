// SPDX-License-Identifier: GPL-2.0
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/io.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define IMX135_WIDTH       2104
#define IMX135_HEIGHT      1560
#define IMX135_PIXEL_RATE  144000000ULL /* 180 MHz * (19.2/24.0) */

struct imx135_reg {
	u16 reg;
	u8 val;
};

static const struct imx135_reg imx135_init_regs[] = {
	{ 0x0101, 0x00 }, { 0x0105, 0x01 }, { 0x0110, 0x00 }, { 0x0220, 0x01 },
	{ 0x3302, 0x11 }, { 0x3833, 0x20 }, { 0x3893, 0x00 }, { 0x3906, 0x08 },
	{ 0x3907, 0x01 }, { 0x391b, 0x01 }, { 0x3c09, 0x01 }, { 0x600a, 0x00 },
	{ 0x3008, 0xb0 }, { 0x320a, 0x01 }, { 0x320d, 0x10 }, { 0x3216, 0x2e },
	{ 0x322c, 0x02 }, { 0x3409, 0x0c }, { 0x340c, 0x2d }, { 0x3411, 0x39 },
	{ 0x3414, 0x1e }, { 0x3427, 0x04 }, { 0x3480, 0x1e }, { 0x3484, 0x1e },
	{ 0x3488, 0x1e }, { 0x348c, 0x1e }, { 0x3490, 0x1e }, { 0x3494, 0x1e },
	{ 0x3511, 0x8f }, { 0x364f, 0x2d }, { 0x380a, 0x00 }, { 0x380b, 0x00 },
	{ 0x4103, 0x00 }, { 0x4243, 0x9a }, { 0x4330, 0x01 }, { 0x4331, 0x90 },
	{ 0x4332, 0x02 }, { 0x4333, 0x58 }, { 0x4334, 0x03 }, { 0x4335, 0x20 },
	{ 0x4336, 0x03 }, { 0x4337, 0x84 }, { 0x433c, 0x01 }, { 0x4340, 0x02 },
	{ 0x4341, 0x58 }, { 0x4342, 0x03 }, { 0x4343, 0x52 }, { 0x4364, 0x0b },
	{ 0x4368, 0x00 }, { 0x4369, 0x0f }, { 0x436a, 0x03 }, { 0x436b, 0xa8 },
	{ 0x436c, 0x00 }, { 0x436d, 0x00 }, { 0x436e, 0x00 }, { 0x436f, 0x06 },
	{ 0x4281, 0x21 }, { 0x4282, 0x18 }, { 0x4283, 0x04 }, { 0x4284, 0x08 },
	{ 0x4287, 0x7f }, { 0x4288, 0x08 }, { 0x428b, 0x7f }, { 0x428c, 0x08 },
	{ 0x428f, 0x7f }, { 0x4297, 0x00 }, { 0x4298, 0x7e }, { 0x4299, 0x7e },
	{ 0x429a, 0x7e }, { 0x42a4, 0xfb }, { 0x42a5, 0x7e }, { 0x42a6, 0xdf },
	{ 0x42a7, 0xb7 }, { 0x42af, 0x03 }, { 0x4207, 0x03 }, { 0x4216, 0x08 },
	{ 0x4217, 0x08 }, { 0x4218, 0x00 }, { 0x421b, 0x20 }, { 0x421f, 0x04 },
	{ 0x4222, 0x02 }, { 0x4223, 0x22 }, { 0x422e, 0x54 }, { 0x422f, 0xfb },
	{ 0x4230, 0xff }, { 0x4231, 0xfe }, { 0x4232, 0xff }, { 0x4235, 0x58 },
	{ 0x4236, 0xf7 }, { 0x4237, 0xfd }, { 0x4239, 0x4e }, { 0x423a, 0xfc },
	{ 0x423b, 0xfd }, { 0x4300, 0x00 }, { 0x4316, 0x12 }, { 0x4317, 0x22 },
	{ 0x4318, 0x00 }, { 0x4319, 0x00 }, { 0x431a, 0x00 }, { 0x4324, 0x03 },
	{ 0x4325, 0x20 }, { 0x4326, 0x03 }, { 0x4327, 0x84 }, { 0x4328, 0x03 },
	{ 0x4329, 0x20 }, { 0x432a, 0x03 }, { 0x432b, 0x20 }, { 0x432c, 0x01 },
	{ 0x432d, 0x01 }, { 0x4338, 0x02 }, { 0x4339, 0x00 }, { 0x433a, 0x00 },
	{ 0x433b, 0x02 }, { 0x435a, 0x03 }, { 0x435b, 0x84 }, { 0x435e, 0x01 },
	{ 0x435f, 0xff }, { 0x4360, 0x01 }, { 0x4361, 0xf4 }, { 0x4362, 0x03 },
	{ 0x4363, 0x84 }, { 0x437b, 0x01 }, { 0x4401, 0x03 }, { 0x4402, 0xff },
	{ 0x4404, 0x13 }, { 0x4405, 0x26 }, { 0x4406, 0x07 }, { 0x4408, 0x20 },
	{ 0x4409, 0xe5 }, { 0x440a, 0xfb }, { 0x440c, 0xf6 }, { 0x440d, 0xea },
	{ 0x440e, 0x20 }, { 0x4410, 0x00 }, { 0x4411, 0x00 }, { 0x4412, 0x3f },
	{ 0x4413, 0xff }, { 0x4414, 0x1f }, { 0x4415, 0xff }, { 0x4416, 0x20 },
	{ 0x4417, 0x00 }, { 0x4418, 0x1f }, { 0x4419, 0xff }, { 0x441a, 0x20 },
	{ 0x441b, 0x00 }, { 0x441d, 0x40 }, { 0x441e, 0x1e }, { 0x441f, 0x38 },
	{ 0x4420, 0x01 }, { 0x4444, 0x00 }, { 0x4445, 0x00 }, { 0x4446, 0x1d },
	{ 0x4447, 0xf9 }, { 0x4452, 0x00 }, { 0x4453, 0xa0 }, { 0x4454, 0x08 },
	{ 0x4455, 0x00 }, { 0x4456, 0x0f }, { 0x4457, 0xff }, { 0x4458, 0x18 },
	{ 0x4459, 0x18 }, { 0x445a, 0x3f }, { 0x445b, 0x3a }, { 0x445c, 0x00 },
	{ 0x445d, 0x28 }, { 0x445e, 0x01 }, { 0x445f, 0x90 }, { 0x4460, 0x00 },
	{ 0x4461, 0x60 }, { 0x4462, 0x00 }, { 0x4463, 0x00 }, { 0x4464, 0x00 },
	{ 0x4465, 0x00 }, { 0x446c, 0x00 }, { 0x446d, 0x00 }, { 0x446e, 0x00 },
	{ 0x452a, 0x02 }, { 0x0712, 0x01 }, { 0x0713, 0x00 }, { 0x0714, 0x01 },
	{ 0x0715, 0x00 }, { 0x0716, 0x01 }, { 0x0717, 0x00 }, { 0x0718, 0x01 },
	{ 0x0719, 0x00 }, { 0x4500, 0x1f },
};

static const struct imx135_reg imx135_res_2104x1560_regs[] = {
	{ 0x011e, 0x18 }, { 0x011f, 0x00 }, { 0x0301, 0x05 }, { 0x0303, 0x01 },
	{ 0x0305, 0x03 }, { 0x0309, 0x05 }, { 0x030b, 0x02 }, { 0x030c, 0x00 },
	{ 0x030d, 0x71 }, { 0x030e, 0x01 }, { 0x3a06, 0x12 }, { 0x0108, 0x03 },
	{ 0x0112, 0x0a }, { 0x0113, 0x0a }, { 0x0381, 0x01 }, { 0x0383, 0x01 },
	{ 0x0385, 0x01 }, { 0x0387, 0x01 }, { 0x0390, 0x01 }, { 0x0391, 0x22 },
	{ 0x0392, 0x00 }, { 0x0401, 0x00 }, { 0x0404, 0x00 }, { 0x0405, 0x10 },
	{ 0x4082, 0x01 }, { 0x4083, 0x01 }, { 0x7006, 0x04 }, { 0x0700, 0x00 },
	{ 0x3a63, 0x00 }, { 0x4100, 0xe0 }, { 0x4203, 0xff }, { 0x4344, 0x00 },
	{ 0x441c, 0x01 }, { 0x0340, 0x0a }, { 0x0341, 0x40 }, { 0x0342, 0x11 },
	{ 0x0343, 0xdc }, { 0x0344, 0x00 }, { 0x0345, 0x00 }, { 0x0346, 0x00 },
	{ 0x0347, 0x00 }, { 0x0348, 0x10 }, { 0x0349, 0x6f }, { 0x034a, 0x0c },
	{ 0x034b, 0x2f }, { 0x034c, 0x08 }, { 0x034d, 0x38 }, { 0x034e, 0x06 },
	{ 0x034f, 0x18 }, { 0x0350, 0x00 }, { 0x0351, 0x00 }, { 0x0352, 0x00 },
	{ 0x0353, 0x00 }, { 0x0354, 0x08 }, { 0x0355, 0x38 }, { 0x0356, 0x06 },
	{ 0x0357, 0x18 }, { 0x301d, 0x30 }, { 0x3310, 0x08 }, { 0x3311, 0x38 },
	{ 0x3312, 0x06 }, { 0x3313, 0x18 }, { 0x331c, 0x00 }, { 0x331d, 0x52 },
	{ 0x4084, 0x00 }, { 0x4085, 0x00 }, { 0x4086, 0x00 }, { 0x4087, 0x00 },
	{ 0x4400, 0x00 }, { 0x0830, 0x67 }, { 0x0831, 0x27 }, { 0x0832, 0x47 },
	{ 0x0833, 0x27 }, { 0x0834, 0x27 }, { 0x0835, 0x1f }, { 0x0836, 0x87 },
	{ 0x0837, 0x2f }, { 0x0839, 0x1f }, { 0x083a, 0x17 }, { 0x083b, 0x02 },
	{ 0x0202, 0x00 }, { 0x0203, 0x2e }, { 0x0205, 0x00 }, { 0x020e, 0x01 },
	{ 0x020f, 0x00 }, { 0x0210, 0x01 }, { 0x0211, 0x00 }, { 0x0212, 0x01 },
	{ 0x0213, 0x00 }, { 0x0214, 0x01 }, { 0x0215, 0x00 }, { 0x0230, 0x00 },
	{ 0x0231, 0x00 }, { 0x0233, 0x00 }, { 0x0234, 0x00 }, { 0x0235, 0x40 },
	{ 0x0238, 0x00 }, { 0x0239, 0x04 }, { 0x023b, 0x00 }, { 0x023c, 0x01 },
	{ 0x33b0, 0x04 }, { 0x33b1, 0x00 }, { 0x33b3, 0x00 }, { 0x33b4, 0x00 },
	{ 0x3800, 0x00 },
};

struct imx135 {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
	struct clk *xclk;
	struct regulator *vdd;
	struct regulator *vdig;
	struct regulator *vio;
	struct regulator *vaf;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *vana_gpio;
	bool streaming;
	bool hw_on;
};

static inline struct imx135 *to_imx135(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx135, sd);
}

static int imx135_read16(struct i2c_client *c, u16 reg, u16 *val)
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

static int imx135_write8(struct i2c_client *c, u16 reg, u8 val)
{
	u8 b[3] = { reg >> 8, reg & 0xff, val };
	int ret = i2c_master_send(c, b, 3);
	return ret == 3 ? 0 : (ret < 0 ? ret : -EIO);
}

static int imx135_write_table(struct i2c_client *c, const struct imx135_reg *tbl, size_t n)
{
	size_t i;
	int ret;

	for (i = 0; i < n; i++) {
		ret = imx135_write8(c, tbl[i].reg, tbl[i].val);
		if (ret) return ret;
	}
	return 0;
}

static int imx135_power_on(struct imx135 *s)
{
	int ret;

	gpiod_set_value_cansleep(s->reset_gpio, 0);
	if (s->vdd) { ret = regulator_enable(s->vdd); if (ret) return ret; msleep(10); }
	if (s->vana_gpio) { gpiod_set_value_cansleep(s->vana_gpio, 1); msleep(10); }
	if (s->vdig) { ret = regulator_enable(s->vdig); if (ret) return ret; msleep(10); }
	if (s->vio) { ret = regulator_enable(s->vio); if (ret) return ret; msleep(10); }
	if (s->vaf) { ret = regulator_enable(s->vaf); if (ret) return ret; msleep(10); }
	ret = clk_prepare_enable(s->xclk);
	if (ret) return ret;
	clk_set_rate(s->xclk, 19200000);
	msleep(5);
	gpiod_set_value_cansleep(s->reset_gpio, 1);
	msleep(20);
	return 0;
}

static void imx135_power_off(struct imx135 *s)
{
	clk_disable_unprepare(s->xclk);
	gpiod_set_value_cansleep(s->reset_gpio, 0);
	if (s->vaf) regulator_disable(s->vaf);
	if (s->vio) regulator_disable(s->vio);
	if (s->vdig) regulator_disable(s->vdig);
	if (s->vana_gpio) gpiod_set_value_cansleep(s->vana_gpio, 0);
	if (s->vdd) regulator_disable(s->vdd);
}

static int imx135_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx135 *s = to_imx135(sd);
	struct i2c_client *c = s->client;
	int ret;

	if (enable == s->streaming)
		return 0;

	if (enable) {
		u16 id = 0, fc1 = 0, fc2 = 0;
		ret = imx135_power_on(s);
		if (ret) return ret;
		ret = imx135_read16(c, 0x0016, &id);
		if (ret == -ETIMEDOUT) {
			dev_warn(&c->dev, "first ID read timed out, retrying\n");
			ret = imx135_read16(c, 0x0016, &id);
		}
		if (ret < 0)
			dev_err(&c->dev, "ID read failed: %d\n", ret);
		else
			dev_dbg(&c->dev, "s_stream ID=0x%04x\n", id);
		if (ret) { imx135_power_off(s); return ret; }

		ret = imx135_write_table(c, imx135_init_regs, ARRAY_SIZE(imx135_init_regs));
		if (ret) { dev_err(&c->dev, "init_regs failed: %d\n", ret); imx135_power_off(s); return ret; }
		ret = imx135_write_table(c, imx135_res_2104x1560_regs, ARRAY_SIZE(imx135_res_2104x1560_regs));
		if (ret) { dev_err(&c->dev, "res_regs failed: %d\n", ret); imx135_power_off(s); return ret; }

		s->hw_on = true;
		ret = v4l2_ctrl_handler_setup(&s->ctrls);
		if (ret) { dev_err(&c->dev, "ctrl setup failed: %d\n", ret); s->hw_on = false; imx135_power_off(s); return ret; }

		ret = imx135_write8(c, 0x0100, 0x01); /* STREAM ON */
		if (ret) { s->hw_on = false; imx135_power_off(s); return ret; }
		s->streaming = true;
		msleep(100);
		imx135_read16(c, 0x0004, &fc1);
		msleep(100);
		imx135_read16(c, 0x0004, &fc2);
		dev_info(&c->dev, "imx135: STREAM ON (2104x1560 RAW10 4-lane) FRAME_CNT: t1=0x%02x t2=0x%02x\n",
			 fc1 & 0xff, fc2 & 0xff);
	} else {
		imx135_write8(c, 0x0100, 0x00);
		msleep(5);
		s->hw_on = false;
		imx135_power_off(s);
		s->streaming = false;
		dev_info(&c->dev, "imx135: STREAM OFF\n");
	}
	return 0;
}

static int imx135_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0) return -EINVAL;
	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	return 0;
}

static int imx135_get_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	fmt->format.width = IMX135_WIDTH;
	fmt->format.height = IMX135_HEIGHT;
	fmt->format.code = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	return 0;
}

static const struct v4l2_subdev_video_ops imx135_video_ops = {
	.s_stream = imx135_s_stream,
};

static const struct v4l2_subdev_pad_ops imx135_pad_ops = {
	.enum_mbus_code = imx135_enum_mbus_code,
	.get_fmt = imx135_get_fmt,
	.set_fmt = imx135_get_fmt,
};

static const struct v4l2_subdev_ops imx135_subdev_ops = {
	.video = &imx135_video_ops,
	.pad = &imx135_pad_ops,
};

static int imx135_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx135 *s = container_of(ctrl->handler, struct imx135, ctrls);
	struct i2c_client *c = s->client;
	bool hold = s->streaming;
	int ret = 0;

	if (!s->hw_on)
		return 0;

	/* Exposure max (2600) is below frame_length_lines (0x0a40) - 4: no FLL change needed */
	if (hold) {
		ret = imx135_write8(c, 0x0104, 0x01); /* group hold on */
		if (ret)
			return ret;
	}
	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = imx135_write8(c, 0x0202, (ctrl->val >> 8) & 0xff);
		if (!ret)
			ret = imx135_write8(c, 0x0203, ctrl->val & 0xff);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = imx135_write8(c, 0x0205, ctrl->val & 0xff);
		break;
	}
	if (hold)
		imx135_write8(c, 0x0104, 0x00); /* group hold off */
	return ret;
}

static const struct v4l2_ctrl_ops imx135_ctrl_ops = {
	.s_ctrl = imx135_s_ctrl,
};

static int imx135_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx135 *s;
	u16 chip_id = 0;
	int ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s) return -ENOMEM;
	s->client = client;

	s->xclk = devm_clk_get(dev, "xclk");
	if (IS_ERR(s->xclk)) return PTR_ERR(s->xclk);

	s->vdd  = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(s->vdd)) { if (PTR_ERR(s->vdd) == -EPROBE_DEFER) return -EPROBE_DEFER; s->vdd = NULL; }
	s->vdig = devm_regulator_get_optional(dev, "vdig");
	if (IS_ERR(s->vdig)) { if (PTR_ERR(s->vdig) == -EPROBE_DEFER) return -EPROBE_DEFER; s->vdig = NULL; }
	s->vio  = devm_regulator_get_optional(dev, "vio");
	if (IS_ERR(s->vio)) { if (PTR_ERR(s->vio) == -EPROBE_DEFER) return -EPROBE_DEFER; s->vio = NULL; }
	s->vaf  = devm_regulator_get_optional(dev, "vaf");
	if (IS_ERR(s->vaf)) { if (PTR_ERR(s->vaf) == -EPROBE_DEFER) return -EPROBE_DEFER; s->vaf = NULL; }

	s->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	s->vana_gpio  = devm_gpiod_get_optional(dev, "vana", GPIOD_OUT_LOW);

	ret = imx135_power_on(s);
	if (ret) return ret;
	ret = imx135_read16(client, 0x0016, &chip_id);
	imx135_power_off(s);
	if (ret || chip_id != 0x0135) {
		dev_err(dev, "imx135 ID mismatch: 0x%04x (ret=%d)\n", chip_id, ret);
		return -ENODEV;
	}
	dev_info(dev, "imx135 detected (ID=0x%04x)\n", chip_id);

	v4l2_i2c_subdev_init(&s->sd, client, &imx135_subdev_ops);
	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret) return ret;

	v4l2_ctrl_handler_init(&s->ctrls, 3);
	s->pixel_rate = v4l2_ctrl_new_std(&s->ctrls, &imx135_ctrl_ops,
					  V4L2_CID_PIXEL_RATE,
					  IMX135_PIXEL_RATE, IMX135_PIXEL_RATE, 1,
					  IMX135_PIXEL_RATE);
	s->exposure = v4l2_ctrl_new_std(&s->ctrls, &imx135_ctrl_ops,
					V4L2_CID_EXPOSURE, 4, 2600, 1, 0x0300);
	s->gain = v4l2_ctrl_new_std(&s->ctrls, &imx135_ctrl_ops,
				    V4L2_CID_ANALOGUE_GAIN, 0, 224, 1, 0x80);
	s->sd.ctrl_handler = &s->ctrls;
	if (s->ctrls.error) return s->ctrls.error;

	return v4l2_async_register_subdev_sensor(&s->sd);
}

static const struct of_device_id imx135_of_match[] = {
	{ .compatible = "sony,imx135-hlte" },
	{ }
};
MODULE_DEVICE_TABLE(of, imx135_of_match);

static struct i2c_driver imx135_driver = {
	.driver = {
		.name = "imx135_hlte",
		.of_match_table = imx135_of_match,
	},
	.probe = imx135_probe,
};
module_i2c_driver(imx135_driver);
MODULE_LICENSE("GPL");
