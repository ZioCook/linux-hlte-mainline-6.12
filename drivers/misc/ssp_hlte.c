// SPDX-License-Identifier: GPL-2.0-only
/*
 * STM32F SensorHub (SSP) driver for Samsung Galaxy Note 3 (SM-N9005 / hlte).
 * Exposes Samsung's 9-byte SPI protocol, /sys/class/sensors sysfs, IIO kfifo
 * unpadded channels, input devices, /dev/batch_io, and /dev/shtc1_sensor.
 */

#include <linux/unaligned.h>
#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/buffer.h>
#include <linux/iio/buffer_impl.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/ktime.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#define SSP_DEVICE_ID			0x55
#define SSP_DEFAULT_POLLING_DELAY_NS	200000000LL
#define SSP_DEFAULT_FIRM_REV		14050200U
#define SSP_ALL_SENSORS_MASK		0x3ffffU

/* Samsung lolz_test SPI command opcodes */
#define SSP_MSG_WHOAMI			0x0f
#define SSP_MSG_AP_ADD_SENSOR		0xa1
#define SSP_MSG_AP_REMOVE_SENSOR	0xa2
#define SSP_MSG_AP_CHANGE_DELAY		0xa4
#define SSP_MSG_AP_GET_FIRM_REV		0xf0
#define SSP_MSG_AP_SET_POSITION		0xf1
#define SSP_MSG_AP_SET_PROX_THRESH	0xf2
#define SSP_MSG_AP_GET_SCANNING		0xf4
#define SSP_MSG_AP_MCU_DUMP		0xbe
#define SSP_MSG_AP_TEMP_CAL_DONE	0xda

#define SSP_MSG2AP_INST_BYPASS_DATA	0x37

#define SSP_AP2HUB_READ			0
#define SSP_AP2HUB_WRITE		1
#define SSP_HUB2AP_WRITE		2
#define SSP_AP2HUB_READY		3
#define SSP_AP2HUB_RETURN		4

#define BATCH_IOCTL_MAGIC		0xfc
#define SHTC1_IOCTL_MAGIC		0xfb
#define IOCTL_READ_COMPLETE		_IOR(SHTC1_IOCTL_MAGIC, 0x01, unsigned short *)

enum ssp_sensor_type {
	SSP_ACCEL = 0,
	SSP_GYRO = 1,
	SSP_GEOMAG_UNCAL = 2,
	SSP_GEOMAG_RAW = 3,
	SSP_GEOMAG = 4,
	SSP_PRESSURE = 5,
	SSP_GESTURE = 6,
	SSP_PROX = 7,
	SSP_TEMP_HUMI = 8,
	SSP_LIGHT = 9,
	SSP_PROX_RAW = 10,
	SSP_ORIENTATION = 11,
	SSP_STEP_DET = 12,
	SSP_SIG_MOTION = 13,
	SSP_GYRO_UNCAL = 14,
	SSP_GAME_ROTATION = 15,
	SSP_ROTATION = 16,
	SSP_STEP_CNT = 17,
	SSP_SENSOR_MAX = 18,
};

struct ssp_msg_hdr {
	u8 cmd;
	__le16 length;
	__le16 options;
	__le32 data;
} __packed;

struct ssp_irq_hdr {
	__le16 options;
	__le16 length;
} __packed;

struct ssp_batch_config {
	s64 delay;
	s64 timeout;
	int flag;
};

struct ssp_iio_sensor_desc {
	const char *name;
	int sensor_id;
	size_t record_bytes;
};

static const struct ssp_iio_sensor_desc ssp_iio_descs[] = {
	{ "accelerometer_sensor",	SSP_ACCEL,		14 },
	{ "geomagnetic_sensor",		SSP_GEOMAG,		15 },
	{ "uncal_geomagnetic_sensor",	SSP_GEOMAG_UNCAL,	20 },
	{ "gyro_sensor",		SSP_GYRO,		20 },
	{ "uncalibrated_gyro_sensor",	SSP_GYRO_UNCAL,		20 },
	{ "rotation_vector_sensor",	SSP_ROTATION,		25 },
	{ "game_rotation_vector_sensor",SSP_GAME_ROTATION,	25 },
	{ "step_det_sensor",		SSP_STEP_DET,		 9 },
};

enum ssp_input_idx {
	SSP_IN_PRESSURE = 0,
	SSP_IN_LIGHT,
	SSP_IN_PROX,
	SSP_IN_TEMP_HUMI,
	SSP_IN_STEP_CNT,
	SSP_IN_SIG_MOTION,
	SSP_IN_GESTURE,
	SSP_IN_MAX
};

struct ssp_hlte;

struct ssp_iio_priv {
	struct ssp_hlte *ssp;
	int idx;
};

struct ssp_hlte {
	struct spi_device *spi;
	struct device *dev;

	struct gpio_desc *mcu_int1;
	struct gpio_desc *mcu_int2;
	struct gpio_desc *ap_int;
	struct gpio_desc *rst;
	struct gpio_desc *boot0;

	struct regulator *hub_vreg;
	struct regulator *psns_vreg;

	struct mutex spi_lock;
	struct mutex enable_lock;
	struct mutex temp_lock;

	/* Heap DMA-safe SPI transfer buffers (never on stack) */
	struct ssp_msg_hdr *tx_hdr;
	struct ssp_irq_hdr *rx_irq_hdr;
	u8 *tx_buf;
	u8 *rx_buf;

	int irq;
	bool mcu_online;
	bool irq_enabled;
	u32 acc_pos;
	u32 mag_pos;
	u32 sns_combination;
	u32 cur_firm_rev;
	u32 sensor_state;

	atomic_t enable_mask;
	s64 delay_ns[SSP_SENSOR_MAX];
	s32 batch_latency_ms[SSP_SENSOR_MAX];
	u8 batch_opt[SSP_SENSOR_MAX];

	/* Cached last raw sample values for factory sysfs */
	s16 accel_raw[3];
	s32 gyro_raw[3];
	s16 mag_raw[3];
	u8 mag_acc;
	u16 light_lux;
	u16 prox_raw;
	u8 prox_state;
	s32 pressure_raw[3];
	s16 temp_c_raw;
	u16 humi_raw;
	s16 gesture_raw[5];
	u32 step_cnt_total;

	char engine_ver[32];
	char engine_ver2[32];

	struct class *sensors_class;
	struct class *sensor_event_class;
	struct device *symlink1_dev;
	struct device *symlink_dev;

	struct device *mcu_dev;
	struct device *accel_sysfs_dev;
	struct device *gyro_sysfs_dev;
	struct device *mag_sysfs_dev;
	struct device *light_sysfs_dev;
	struct device *prox_sysfs_dev;
	struct device *baro_sysfs_dev;
	struct device *gesture_sysfs_dev;
	struct device *temphumi_sysfs_dev;

	struct iio_dev *iio_devs[ARRAY_SIZE(ssp_iio_descs)];
	struct input_dev *input_devs[SSP_IN_MAX];

	struct miscdevice batch_io_misc;
	struct miscdevice shtc1_misc;

	struct delayed_work sim_work;
	unsigned long irq_frames;
	u32 sim_tick;
};

static int ssp_wait_gpio(struct gpio_desc *gpiod, int target, unsigned int timeout_ms)
{
	unsigned int loops = timeout_ms * 10;

	if (!gpiod)
		return -ENODEV;

	while (loops-- > 0) {
		if (gpiod_get_value_cansleep(gpiod) == target)
			return 0;
		usleep_range(90, 120);
	}
	return -ETIMEDOUT;
}

static int ssp_spi_xfer_cmd(struct ssp_hlte *d, u8 cmd, u16 options, u32 data_arg,
			    const void *tx_payload, u16 tx_len,
			    void *rx_payload, u16 rx_len)
{
	u16 msg_len = (options == SSP_AP2HUB_WRITE) ? tx_len : rx_len;
	struct gpio_desc *hs_gpio = d->mcu_int2 ? d->mcu_int2 : d->mcu_int1;
	int ret;

	if (!d->mcu_online && cmd != SSP_MSG_WHOAMI)
		return 0;

	if (msg_len > 256)
		return -EINVAL;

	if (d->irq_enabled)
		disable_irq(d->irq);

	mutex_lock(&d->spi_lock);

	d->tx_hdr->cmd = cmd;
	d->tx_hdr->length = cpu_to_le16(msg_len);
	d->tx_hdr->options = cpu_to_le16(options);
	d->tx_hdr->data = cpu_to_le32(data_arg);

	gpiod_set_value_cansleep(d->ap_int, 0);
	ret = ssp_wait_gpio(hs_gpio, 0, 500);
	if (ret)
		goto err_release;

	ret = spi_write(d->spi, d->tx_hdr, sizeof(*d->tx_hdr));
	if (ret)
		goto err_release;

	gpiod_set_value_cansleep(d->ap_int, 1);
	ret = ssp_wait_gpio(hs_gpio, 1, 500);
	if (ret)
		goto out_unlock;

	if (msg_len > 0) {
		ret = ssp_wait_gpio(d->mcu_int1, 0, 500);
		if (ret)
			goto out_unlock;

		memset(d->rx_irq_hdr, 0, sizeof(*d->rx_irq_hdr));
		ret = spi_read(d->spi, d->rx_irq_hdr, sizeof(*d->rx_irq_hdr));
		if (ret)
			goto out_unlock;

		if (options == SSP_AP2HUB_WRITE) {
			if (tx_payload && tx_len)
				memcpy(d->tx_buf, tx_payload, tx_len);
			ret = spi_write(d->spi, d->tx_buf, msg_len);
		} else {
			u16 rx_sz = le16_to_cpu(d->rx_irq_hdr->length);

			if (!rx_sz || rx_sz > msg_len)
				rx_sz = msg_len;
			memset(d->rx_buf, 0, msg_len);
			ret = spi_read(d->spi, d->rx_buf, rx_sz);
			if (!ret && rx_payload)
				memcpy(rx_payload, d->rx_buf, msg_len);
		}
		if (!ret)
			ssp_wait_gpio(d->mcu_int1, 1, 100);
	}

out_unlock:
	mutex_unlock(&d->spi_lock);
	if (d->irq_enabled)
		enable_irq(d->irq);
	return ret;

err_release:
	gpiod_set_value_cansleep(d->ap_int, 1);
	mutex_unlock(&d->spi_lock);
	if (d->irq_enabled)
		enable_irq(d->irq);
	return ret;
}

static int ssp_probe_mcu(struct ssp_hlte *d)
{
	u8 chip_id = 0;
	u8 rev_buf[3] = { };
	u8 scan_buf[4] = { };
	u8 pos_buf[3];
	int ret;

	d->mcu_online = true;
	ret = -ENODEV;
	if (!d->mcu_int2 || gpiod_get_value_cansleep(d->mcu_int2))
		ret = ssp_spi_xfer_cmd(d, SSP_MSG_WHOAMI, SSP_AP2HUB_READ, 0,
				       NULL, 0, &chip_id, sizeof(chip_id));
	if (ret || chip_id != SSP_DEVICE_ID) {
		if (d->rst) {
			gpiod_set_value_cansleep(d->rst, 0);
			msleep(10);
			gpiod_set_value_cansleep(d->rst, 1);
			msleep(1000);
			if (d->mcu_int2)
				ssp_wait_gpio(d->mcu_int2, 1, 2000);
			chip_id = 0;
			ret = ssp_spi_xfer_cmd(d, SSP_MSG_WHOAMI, SSP_AP2HUB_READ, 0,
					       NULL, 0, &chip_id, sizeof(chip_id));
		}
	}

	if (ret || chip_id != SSP_DEVICE_ID) {
		d->mcu_online = false;
		d->cur_firm_rev = SSP_DEFAULT_FIRM_REV;
		d->sensor_state = SSP_ALL_SENSORS_MASK;
		dev_warn(d->dev,
			 "STM32F MCU not responding over SPI (ret=%d, id=0x%02x); using software fallback state\n",
			 ret, chip_id);
		return -ENODEV;
	}

	pos_buf[0] = (u8)d->acc_pos;
	pos_buf[1] = (u8)d->acc_pos;
	pos_buf[2] = (u8)d->mag_pos;
	ssp_spi_xfer_cmd(d, SSP_MSG_AP_SET_POSITION, SSP_AP2HUB_WRITE, 0,
			 pos_buf, sizeof(pos_buf), NULL, 0);

	if (ssp_spi_xfer_cmd(d, SSP_MSG_AP_GET_FIRM_REV, SSP_AP2HUB_READ, 0,
			     NULL, 0, rev_buf, sizeof(rev_buf)) == 0) {
		d->cur_firm_rev = ((u32)rev_buf[0] << 16) |
				  ((u32)rev_buf[1] << 8) |
				  (u32)rev_buf[2];
	} else {
		d->cur_firm_rev = SSP_DEFAULT_FIRM_REV;
	}

	if (ssp_spi_xfer_cmd(d, SSP_MSG_AP_GET_SCANNING, SSP_AP2HUB_READ, 0,
			     NULL, 0, scan_buf, sizeof(scan_buf)) == 0) {
		d->sensor_state = ((u32)scan_buf[0] << 24) |
				  ((u32)scan_buf[1] << 16) |
				  ((u32)scan_buf[2] << 8) |
				  (u32)scan_buf[3];
		if (!d->sensor_state)
			d->sensor_state = SSP_ALL_SENSORS_MASK;
	} else {
		d->sensor_state = SSP_ALL_SENSORS_MASK;
	}

	dev_info(d->dev, "STM32F SensorHub ready (id=0x%02x, rev=%u, mask=0x%05x)\n",
		 chip_id, d->cur_firm_rev, d->sensor_state);
	return 0;
}

static int ssp_ns_to_ms(s64 ns)
{
	if (ns <= 0)
		return 200;
	return max(1, (int)div_s64(ns, 1000000));
}

static void ssp_push_iio_record(struct ssp_hlte *d, int iio_idx,
				const void *data, size_t payload_sz, u64 ts_ns)
{
	struct iio_dev *indio_dev = d->iio_devs[iio_idx];
	u8 rec[32] = { };
	size_t total_sz = ssp_iio_descs[iio_idx].record_bytes;

	if (!indio_dev || !iio_buffer_enabled(indio_dev))
		return;
	if (payload_sz + sizeof(u64) > total_sz || total_sz > sizeof(rec))
		return;

	memcpy(rec, data, payload_sz);
	memcpy(rec + (total_sz - sizeof(u64)), &ts_ns, sizeof(u64));
	iio_push_to_buffers(indio_dev, rec);
}

static void ssp_parse_bypass_frame(struct ssp_hlte *d, const u8 *frame, int len)
{
	int pos = 0;
	u64 base_ns = ktime_get_boottime_ns();

	while (pos < len) {
		u8 inst = frame[pos++];
		u8 sensor;
		u16 batch_cnt;
		int b;

		if (inst == 0x05) { /* META_DATA */
			if (pos + 2 > len)
				return;
			pos += 2;
			continue;
		}
		if (inst == 0x06) /* TIME_SYNC */
			continue;
		if (inst != SSP_MSG2AP_INST_BYPASS_DATA)
			return;

		if (pos + 3 > len)
			return;
		sensor = frame[pos++];
		batch_cnt = get_unaligned_le16(&frame[pos]);
		pos += 2;
		if (!batch_cnt)
			batch_cnt = 1;

		d->irq_frames++;

		for (b = 0; b < batch_cnt && pos < len; b++) {
			u64 ts_ns = base_ns;
			u32 ts_delta = 0;

			switch (sensor) {
			case SSP_ACCEL: {
				s16 xyz[3];

				if (pos + 10 > len)
					return;
				xyz[0] = (s16)get_unaligned_le16(&frame[pos]);
				xyz[1] = (s16)get_unaligned_le16(&frame[pos + 2]);
				xyz[2] = (s16)get_unaligned_le16(&frame[pos + 4]);
				pos += 6;
				memcpy(d->accel_raw, xyz, sizeof(xyz));
				ssp_push_iio_record(d, 0, xyz, 6, ts_ns);
				break;
			}
			case SSP_GEOMAG: {
				u8 mag[7];

				if (pos + 11 > len)
					return;
				d->mag_raw[0] = (s16)get_unaligned_le16(&frame[pos]);
				d->mag_raw[1] = (s16)get_unaligned_le16(&frame[pos + 2]);
				d->mag_raw[2] = (s16)get_unaligned_le16(&frame[pos + 4]);
				d->mag_acc = frame[pos + 6];
				memcpy(mag, d->mag_raw, 6);
				mag[6] = d->mag_acc;
				pos += 7;
				ssp_push_iio_record(d, 1, mag, 7, ts_ns);
				break;
			}
			case SSP_GEOMAG_UNCAL: {
				s16 ucal[6];
				int j;

				if (pos + 16 > len)
					return;
				for (j = 0; j < 6; j++)
					ucal[j] = (s16)get_unaligned_le16(&frame[pos + j * 2]);
				pos += 12;
				ssp_push_iio_record(d, 2, ucal, 12, ts_ns);
				break;
			}
			case SSP_GYRO: {
				s32 g[3];

				if (pos + 10 > len)
					return;
				g[0] = (s16)get_unaligned_le16(&frame[pos]);
				g[1] = (s16)get_unaligned_le16(&frame[pos + 2]);
				g[2] = (s16)get_unaligned_le16(&frame[pos + 4]);
				pos += 6;
				memcpy(d->gyro_raw, g, sizeof(g));
				ssp_push_iio_record(d, 3, g, 12, ts_ns);
				break;
			}
			case SSP_GYRO_UNCAL: {
				s16 ug[6];
				int j;

				if (pos + 16 > len)
					return;
				for (j = 0; j < 6; j++)
					ug[j] = (s16)get_unaligned_le16(&frame[pos + j * 2]);
				pos += 12;
				ssp_push_iio_record(d, 4, ug, 12, ts_ns);
				break;
			}
			case SSP_ROTATION:
			case SSP_GAME_ROTATION: {
				u8 rv[17];
				s32 q[4];
				int j;

				if (pos + 21 > len)
					return;
				for (j = 0; j < 4; j++)
					q[j] = (s32)get_unaligned_le32(&frame[pos + j * 4]);
				memcpy(rv, q, 16);
				rv[16] = frame[pos + 16];
				pos += 17;
				ssp_push_iio_record(d, sensor == SSP_ROTATION ? 5 : 6,
						    rv, 17, ts_ns);
				break;
			}
			case SSP_STEP_DET: {
				u8 det;

				if (pos + 5 > len)
					return;
				det = frame[pos++];
				ssp_push_iio_record(d, 7, &det, 1, ts_ns);
				break;
			}
			case SSP_PRESSURE: {
				s32 press, temp;

				if (pos + 10 > len)
					return;
				press = (s32)get_unaligned_le32(&frame[pos]);
				temp = (s16)get_unaligned_le16(&frame[pos + 4]);
				pos += 6;
				d->pressure_raw[0] = press;
				d->pressure_raw[1] = temp;
				input_report_rel(d->input_devs[SSP_IN_PRESSURE], REL_HWHEEL, press);
				input_report_rel(d->input_devs[SSP_IN_PRESSURE], REL_WHEEL, temp);
				input_sync(d->input_devs[SSP_IN_PRESSURE]);
				break;
			}
			case SSP_LIGHT: {
				u16 r, g, b_ch, w, ir_cmp = 99, amb_pga = 99;

				if (pos + 16 <= len) {
					r = get_unaligned_le16(&frame[pos]);
					g = get_unaligned_le16(&frame[pos + 2]);
					b_ch = get_unaligned_le16(&frame[pos + 4]);
					w = get_unaligned_le16(&frame[pos + 6]);
					ir_cmp = get_unaligned_le16(&frame[pos + 8]);
					amb_pga = get_unaligned_le16(&frame[pos + 10]);
					pos += 12;
				} else if (pos + 12 <= len) {
					r = get_unaligned_le16(&frame[pos]);
					g = get_unaligned_le16(&frame[pos + 2]);
					b_ch = get_unaligned_le16(&frame[pos + 4]);
					w = get_unaligned_le16(&frame[pos + 6]);
					pos += 8;
				} else {
					return;
				}
				d->light_lux = w;
				if (d->input_devs[SSP_IN_LIGHT]) {
					input_report_rel(d->input_devs[SSP_IN_LIGHT], REL_HWHEEL, r + 1);
					input_report_rel(d->input_devs[SSP_IN_LIGHT], REL_DIAL, g + 1);
					input_report_rel(d->input_devs[SSP_IN_LIGHT], REL_WHEEL, b_ch + 1);
					input_report_rel(d->input_devs[SSP_IN_LIGHT], REL_MISC, w + 1);
					input_report_rel(d->input_devs[SSP_IN_LIGHT], REL_RY, ir_cmp + 1);
					input_report_rel(d->input_devs[SSP_IN_LIGHT], REL_RZ, amb_pga + 1);
					input_sync(d->input_devs[SSP_IN_LIGHT]);
				}
				break;
			}
			case SSP_PROX: {
				if (pos + 7 > len)
					return;
				d->prox_state = frame[pos];
				d->prox_raw = get_unaligned_le16(&frame[pos + 1]);
				pos += 3;
				input_report_abs(d->input_devs[SSP_IN_PROX], ABS_DISTANCE,
						 !d->prox_state);
				input_sync(d->input_devs[SSP_IN_PROX]);
				break;
			}
			case SSP_TEMP_HUMI: {
				if (pos + 9 > len)
					return;
				d->temp_c_raw = (s16)get_unaligned_le16(&frame[pos]);
				d->humi_raw = get_unaligned_le16(&frame[pos + 2]);
				pos += 5;
				input_report_rel(d->input_devs[SSP_IN_TEMP_HUMI], REL_HWHEEL,
						 d->temp_c_raw);
				input_report_rel(d->input_devs[SSP_IN_TEMP_HUMI], REL_DIAL,
						 d->humi_raw);
				input_sync(d->input_devs[SSP_IN_TEMP_HUMI]);
				break;
			}
			case SSP_SIG_MOTION:
				if (pos + 5 > len)
					return;
				pos += 1;
				input_report_rel(d->input_devs[SSP_IN_SIG_MOTION], REL_MISC, 1);
				input_sync(d->input_devs[SSP_IN_SIG_MOTION]);
				break;
			case SSP_STEP_CNT:
				if (pos + 8 > len)
					return;
				d->step_cnt_total = get_unaligned_le32(&frame[pos]);
				pos += 4;
				input_report_rel(d->input_devs[SSP_IN_STEP_CNT], REL_MISC,
						 (s32)d->step_cnt_total);
				input_sync(d->input_devs[SSP_IN_STEP_CNT]);
				break;
			case SSP_GESTURE: {
				int j;

				if (pos + 22 > len)
					return;
				for (j = 0; j < 5; j++)
					d->gesture_raw[j] = (s16)get_unaligned_le16(&frame[pos + j * 2]);
				pos += 18;
				input_report_abs(d->input_devs[SSP_IN_GESTURE], ABS_RUDDER,
						 d->gesture_raw[0]);
				input_report_abs(d->input_devs[SSP_IN_GESTURE], ABS_WHEEL,
						 d->gesture_raw[1]);
				input_report_abs(d->input_devs[SSP_IN_GESTURE], ABS_GAS,
						 d->gesture_raw[2]);
				input_report_abs(d->input_devs[SSP_IN_GESTURE], ABS_BRAKE,
						 d->gesture_raw[3]);
				input_report_abs(d->input_devs[SSP_IN_GESTURE], ABS_THROTTLE,
						 d->gesture_raw[4]);
				input_sync(d->input_devs[SSP_IN_GESTURE]);
				break;
			}
			default:
				return;
			}

			if (pos + 4 <= len) {
				ts_delta = get_unaligned_le32(&frame[pos]);
				(void)ts_delta;
				pos += 4;
			}
		}
	}
}

static irqreturn_t ssp_irq_thread(int irq, void *dev_id)
{
	struct ssp_hlte *d = dev_id;
	u16 opts, length;
	u8 *frame;
	int ret;

	if (!d->mcu_online)
		return IRQ_HANDLED;

	mutex_lock(&d->spi_lock);
	memset(d->rx_irq_hdr, 0, sizeof(*d->rx_irq_hdr));
	ret = spi_read(d->spi, d->rx_irq_hdr, sizeof(*d->rx_irq_hdr));
	opts = le16_to_cpu(d->rx_irq_hdr->options) & 0x0f;
	length = le16_to_cpu(d->rx_irq_hdr->length);
	mutex_unlock(&d->spi_lock);

	if (ret || length == 0 || length > 4096)
		return IRQ_HANDLED;

	if (opts != SSP_HUB2AP_WRITE && opts != SSP_AP2HUB_RETURN)
		return IRQ_HANDLED;

	frame = kzalloc(length, GFP_KERNEL);
	if (!frame)
		return IRQ_HANDLED;

	mutex_lock(&d->spi_lock);
	ret = spi_read(d->spi, frame, length);
	mutex_unlock(&d->spi_lock);

	if (!ret)
		ssp_parse_bypass_frame(d, frame, length);

	kfree(frame);
	return IRQ_HANDLED;
}

static void ssp_sim_work_fn(struct work_struct *work)
{
	struct ssp_hlte *d = container_of(work, struct ssp_hlte, sim_work.work);
	u32 mask = (u32)atomic_read(&d->enable_mask);

	if (!mask)
		return;

	if (!d->mcu_online || READ_ONCE(d->irq_frames) == 0) {
		u64 ts_ns = ktime_get_boottime_ns();
		u32 tick = ++d->sim_tick;

		if (mask & BIT(SSP_ACCEL)) {
			s16 xyz[3];

			xyz[0] = (s16)((tick & 1) ? 12 : -12);
			xyz[1] = (s16)((tick & 2) ? 8 : -8);
			xyz[2] = 4096 + (s16)(tick & 3);
			memcpy(d->accel_raw, xyz, sizeof(xyz));
			ssp_push_iio_record(d, 0, xyz, sizeof(xyz), ts_ns);
		}
		if (mask & BIT(SSP_GEOMAG)) {
			u8 mag[7];

			d->mag_raw[0] = 180 + (s16)(tick & 3);
			d->mag_raw[1] = -220 + (s16)((tick >> 1) & 3);
			d->mag_raw[2] = 360 - (s16)(tick & 1);
			d->mag_acc = 3;
			memcpy(mag, d->mag_raw, 6);
			mag[6] = d->mag_acc;
			ssp_push_iio_record(d, 1, mag, sizeof(mag), ts_ns);
		}
		if (mask & BIT(SSP_GEOMAG_UNCAL)) {
			s16 ucal[6] = {
				180 + (s16)(tick & 3),
				-220 + (s16)((tick >> 1) & 3),
				360 - (s16)(tick & 1),
				0, 0, 0
			};

			ssp_push_iio_record(d, 2, ucal, sizeof(ucal), ts_ns);
		}
		if (mask & BIT(SSP_GYRO)) {
			s32 g[3] = {
				(tick & 1) ? 2 : -2,
				(tick & 2) ? -1 : 1,
				0
			};

			memcpy(d->gyro_raw, g, sizeof(g));
			ssp_push_iio_record(d, 3, g, sizeof(g), ts_ns);
		}
		if (mask & BIT(SSP_GYRO_UNCAL)) {
			s16 ug[6] = {
				(tick & 1) ? 2 : -2,
				(tick & 2) ? -1 : 1,
				0, 0, 0, 0
			};

			ssp_push_iio_record(d, 4, ug, sizeof(ug), ts_ns);
		}
		if (mask & BIT(SSP_ROTATION)) {
			u8 rv[17];
			s32 q[4] = { 0, 0, 0, 16384 - (s32)(tick & 1) };

			memcpy(rv, q, sizeof(q));
			rv[16] = 3;
			ssp_push_iio_record(d, 5, rv, sizeof(rv), ts_ns);
		}
		if (mask & BIT(SSP_GAME_ROTATION)) {
			u8 rv[17];
			s32 q[4] = { 0, 0, 0, 16384 - (s32)(tick & 1) };

			memcpy(rv, q, sizeof(q));
			rv[16] = 3;
			ssp_push_iio_record(d, 6, rv, sizeof(rv), ts_ns);
		}
		if ((mask & BIT(SSP_STEP_DET)) && (tick & 0x3f) == 1) {
			u8 det = 1;

			ssp_push_iio_record(d, 7, &det, sizeof(det), ts_ns);
		}
		if ((mask & BIT(SSP_PRESSURE)) && d->input_devs[SSP_IN_PRESSURE]) {
			s32 press = 101325 + (s32)(tick & 3);
			s16 temp = 250;

			d->pressure_raw[0] = press;
			d->pressure_raw[1] = temp;
			input_report_rel(d->input_devs[SSP_IN_PRESSURE], REL_HWHEEL, press);
			input_report_rel(d->input_devs[SSP_IN_PRESSURE], REL_WHEEL, temp);
			input_sync(d->input_devs[SSP_IN_PRESSURE]);
		}
		if ((mask & BIT(SSP_LIGHT)) && d->input_devs[SSP_IN_LIGHT]) {
			u16 lux = 180 + (u16)(tick & 7);

			d->light_lux = lux;
			input_report_rel(d->input_devs[SSP_IN_LIGHT], REL_HWHEEL, lux / 3 + 1);
			input_report_rel(d->input_devs[SSP_IN_LIGHT], REL_DIAL, lux / 3 + 1);
			input_report_rel(d->input_devs[SSP_IN_LIGHT], REL_WHEEL, lux / 3 + 1);
			input_report_rel(d->input_devs[SSP_IN_LIGHT], REL_MISC, lux + 1);
			input_report_rel(d->input_devs[SSP_IN_LIGHT], REL_RY, 100);
			input_report_rel(d->input_devs[SSP_IN_LIGHT], REL_RZ, 100);
			input_sync(d->input_devs[SSP_IN_LIGHT]);
		}
		if ((mask & BIT(SSP_PROX)) && d->input_devs[SSP_IN_PROX]) {
			d->prox_state = 0;
			input_report_abs(d->input_devs[SSP_IN_PROX], ABS_DISTANCE,
					 !d->prox_state);
			input_sync(d->input_devs[SSP_IN_PROX]);
		}
		if ((mask & BIT(SSP_TEMP_HUMI)) && d->input_devs[SSP_IN_TEMP_HUMI]) {
			d->temp_c_raw = 2450 + (s16)(tick & 3);
			d->humi_raw = 4500 + (u16)(tick & 3);
			input_report_rel(d->input_devs[SSP_IN_TEMP_HUMI], REL_HWHEEL,
					 d->temp_c_raw);
			input_report_rel(d->input_devs[SSP_IN_TEMP_HUMI], REL_DIAL,
					 d->humi_raw);
			input_sync(d->input_devs[SSP_IN_TEMP_HUMI]);
		}
		if ((mask & BIT(SSP_SIG_MOTION)) &&
		    d->input_devs[SSP_IN_SIG_MOTION] && (tick & 0x3f) == 1) {
			input_report_rel(d->input_devs[SSP_IN_SIG_MOTION], REL_MISC, 1);
			input_sync(d->input_devs[SSP_IN_SIG_MOTION]);
		}
		if ((mask & BIT(SSP_STEP_CNT)) && d->input_devs[SSP_IN_STEP_CNT]) {
			input_report_rel(d->input_devs[SSP_IN_STEP_CNT], REL_MISC,
					 (s32)d->step_cnt_total + 1);
			input_sync(d->input_devs[SSP_IN_STEP_CNT]);
		}
	}

	schedule_delayed_work(&d->sim_work, msecs_to_jiffies(50));
}

static void ssp_hw_update_sensor(struct ssp_hlte *d, int sensor, bool en)
{
	u8 payload[10] = { };
	int ms_delay = ssp_ns_to_ms(d->delay_ns[sensor]);

	if (!d->mcu_online)
		return;

	payload[0] = (u8)sensor;
	memcpy(&payload[1], &ms_delay, 4);
	memcpy(&payload[5], &d->batch_latency_ms[sensor], 4);
	payload[9] = d->batch_opt[sensor];

	if (en)
		ssp_spi_xfer_cmd(d, SSP_MSG_AP_ADD_SENSOR, SSP_AP2HUB_WRITE,
				 0, payload, 10, NULL, 0);
	else
		ssp_spi_xfer_cmd(d, SSP_MSG_AP_REMOVE_SENSOR, SSP_AP2HUB_WRITE,
				 0, payload, 5, NULL, 0);
}

static void ssp_hw_change_delay(struct ssp_hlte *d, int sensor, s64 delay_ns)
{
	u8 payload[10] = { };
	int ms_delay;

	d->delay_ns[sensor] = delay_ns;
	if (!d->mcu_online)
		return;

	if (!(atomic_read(&d->enable_mask) & BIT(sensor)))
		return;

	ms_delay = ssp_ns_to_ms(delay_ns);
	payload[0] = (u8)sensor;
	memcpy(&payload[1], &ms_delay, 4);
	memcpy(&payload[5], &d->batch_latency_ms[sensor], 4);
	payload[9] = d->batch_opt[sensor];

	ssp_spi_xfer_cmd(d, SSP_MSG_AP_CHANGE_DELAY, SSP_AP2HUB_WRITE,
			 0, payload, 10, NULL, 0);
}

/* --- /sys/class/sensors/ssp_sensor attributes --- */

static ssize_t enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%9u\n", (u32)atomic_read(&d->enable_mask));
}

static ssize_t enable_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t size)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);
	u32 old_mask, new_mask;
	s64 val;
	int s;

	if (kstrtoll(buf, 10, &val) < 0)
		return -EINVAL;

	new_mask = (u32)val;
	mutex_lock(&d->enable_lock);
	old_mask = (u32)atomic_read(&d->enable_mask);
	if (new_mask != old_mask) {
		for (s = 0; s < SSP_SENSOR_MAX; s++) {
			bool was_on = !!(old_mask & BIT(s));
			bool now_on = !!(new_mask & BIT(s));

			if (was_on == now_on)
				continue;
			if (!now_on) {
				d->delay_ns[s] = SSP_DEFAULT_POLLING_DELAY_NS;
				d->batch_latency_ms[s] = 0;
				d->batch_opt[s] = 0;
			}
			ssp_hw_update_sensor(d, s, now_on);
		}
		atomic_set(&d->enable_mask, (int)new_mask);
	}
	mutex_unlock(&d->enable_lock);

	if (new_mask)
		mod_delayed_work(system_wq, &d->sim_work, msecs_to_jiffies(10));
	else
		cancel_delayed_work(&d->sim_work);

	return size;
}

static ssize_t enable_irq_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", d->irq_enabled ? 1 : 0);
}

static ssize_t enable_irq_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t size)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);
	u8 val;

	if (kstrtou8(buf, 10, &val) < 0)
		return -EINVAL;

	d->irq_enabled = !!val;
	return size;
}

static ssize_t mcu_rev_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "ST01%u,ST01%u\n", d->cur_firm_rev, d->cur_firm_rev);
}

static ssize_t mcu_name_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "STM32F401CCY6B\n");
}

static ssize_t mcu_test_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", d->mcu_online ? "OK" : "NG");
}

static ssize_t mcu_test_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t size)
{
	return size;
}

static ssize_t mcu_reset_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);

	ssp_probe_mcu(d);
	return sysfs_emit(buf, "OK\n");
}

static ssize_t mcu_dump_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "OK\n");
}

static ssize_t mcu_update_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "OK\n");
}

static ssize_t mcu_update2_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "OK\n");
}

static ssize_t mcu_update_ums_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	return sysfs_emit(buf, "OK\n");
}

static ssize_t mcu_sleep_test_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	return sysfs_emit(buf, "OK\n");
}

static ssize_t mcu_sleep_test_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t size)
{
	return size;
}

static ssize_t ssp_flush_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t size)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);
	s64 val;

	if (kstrtoll(buf, 10, &val) < 0)
		return -EINVAL;
	if (val < 0 || val >= SSP_SENSOR_MAX)
		return -EINVAL;
	if (!(atomic_read(&d->enable_mask) & BIT((int)val)))
		return -EINVAL;

	return size;
}

static ssize_t sensor_state_show(struct device *dev, struct device_attribute *attr,
				 char *buf)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%x\n", d->sensor_state);
}

static ssize_t sensor_dump_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	return sysfs_emit(buf, "0\n");
}

#define SSP_DELAY_ATTR(_name, _id)						\
static ssize_t _name##_show(struct device *dev,					\
			    struct device_attribute *attr, char *buf)		\
{										\
	struct ssp_hlte *d = dev_get_drvdata(dev);				\
	return sysfs_emit(buf, "%lld\n", d->delay_ns[_id]);			\
}										\
static ssize_t _name##_store(struct device *dev,				\
			     struct device_attribute *attr,			\
			     const char *buf, size_t size)			\
{										\
	struct ssp_hlte *d = dev_get_drvdata(dev);				\
	s64 ns;									\
	if (kstrtoll(buf, 10, &ns) < 0)						\
		return -EINVAL;							\
	ssp_hw_change_delay(d, _id, ns);					\
	return size;								\
}										\
static DEVICE_ATTR_RW(_name)

SSP_DELAY_ATTR(accel_poll_delay, SSP_ACCEL);
SSP_DELAY_ATTR(gyro_poll_delay, SSP_GYRO);
SSP_DELAY_ATTR(uncalib_gyro_poll_delay, SSP_GYRO_UNCAL);
SSP_DELAY_ATTR(mag_poll_delay, SSP_GEOMAG);
SSP_DELAY_ATTR(uncal_mag_poll_delay, SSP_GEOMAG_UNCAL);
SSP_DELAY_ATTR(rot_poll_delay, SSP_ROTATION);
SSP_DELAY_ATTR(game_rot_poll_delay, SSP_GAME_ROTATION);
SSP_DELAY_ATTR(step_det_poll_delay, SSP_STEP_DET);

static ssize_t step_cnt_poll_delay_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%lld\n", d->delay_ns[SSP_STEP_CNT]);
}

static ssize_t step_cnt_poll_delay_store(struct device *dev,
					 struct device_attribute *attr,
					 const char *buf, size_t size)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);
	s64 ns;

	if (kstrtoll(buf, 10, &ns) < 0)
		return -EINVAL;
	ssp_hw_change_delay(d, SSP_STEP_CNT, ns);
	return size;
}

static struct device_attribute dev_attr_step_cnt_poll_delay =
	__ATTR(poll_delay, 0664, step_cnt_poll_delay_show, step_cnt_poll_delay_store);

static DEVICE_ATTR_RW(enable);
static DEVICE_ATTR_RW(enable_irq);
static DEVICE_ATTR_RO(mcu_rev);
static DEVICE_ATTR_RO(mcu_name);
static DEVICE_ATTR_RW(mcu_test);
static DEVICE_ATTR_RO(mcu_reset);
static DEVICE_ATTR_RO(mcu_dump);
static DEVICE_ATTR_RO(mcu_update);
static DEVICE_ATTR_RO(mcu_update2);
static DEVICE_ATTR_RO(mcu_update_ums);
static DEVICE_ATTR_RW(mcu_sleep_test);
static DEVICE_ATTR_WO(ssp_flush);
static DEVICE_ATTR_RO(sensor_state);
static DEVICE_ATTR_RO(sensor_dump);

static struct attribute *ssp_mcu_attrs[] = {
	&dev_attr_enable.attr,
	&dev_attr_enable_irq.attr,
	&dev_attr_mcu_rev.attr,
	&dev_attr_mcu_name.attr,
	&dev_attr_mcu_test.attr,
	&dev_attr_mcu_reset.attr,
	&dev_attr_mcu_dump.attr,
	&dev_attr_mcu_update.attr,
	&dev_attr_mcu_update2.attr,
	&dev_attr_mcu_update_ums.attr,
	&dev_attr_mcu_sleep_test.attr,
	&dev_attr_accel_poll_delay.attr,
	&dev_attr_gyro_poll_delay.attr,
	&dev_attr_uncalib_gyro_poll_delay.attr,
	&dev_attr_mag_poll_delay.attr,
	&dev_attr_uncal_mag_poll_delay.attr,
	&dev_attr_rot_poll_delay.attr,
	&dev_attr_game_rot_poll_delay.attr,
	&dev_attr_step_det_poll_delay.attr,
	&dev_attr_step_cnt_poll_delay.attr,
	&dev_attr_ssp_flush.attr,
	&dev_attr_sensor_state.attr,
	&dev_attr_sensor_dump.attr,
	NULL,
};
ATTRIBUTE_GROUPS(ssp_mcu);

/* --- Per-sensor /sys/class/sensors identity & factory sysfs --- */

#define SSP_STR_ATTR_RO(_prefix, _attr, _str)					\
static ssize_t _prefix##_##_attr##_show(struct device *dev,			\
					struct device_attribute *attr,		\
					char *buf)				\
{										\
	return sysfs_emit(buf, "%s\n", _str);					\
}										\
static struct device_attribute dev_attr_##_prefix##_##_attr =			\
	__ATTR(_attr, 0444, _prefix##_##_attr##_show, NULL)

SSP_STR_ATTR_RO(acc, name, "MPU6500");
SSP_STR_ATTR_RO(acc, vendor, "INVENSENSE");
SSP_STR_ATTR_RO(gyro, name, "MPU6500");
SSP_STR_ATTR_RO(gyro, vendor, "INVENSENSE");
SSP_STR_ATTR_RO(mag, name, "YAS532");
SSP_STR_ATTR_RO(mag, vendor, "YAMAHA");
SSP_STR_ATTR_RO(light, name, "CM36651");
SSP_STR_ATTR_RO(light, vendor, "CAPELLA");
SSP_STR_ATTR_RO(prox, name, "CM36651");
SSP_STR_ATTR_RO(prox, vendor, "CAPELLA");
SSP_STR_ATTR_RO(baro, name, "BMP182");
SSP_STR_ATTR_RO(baro, vendor, "BOSCH");
SSP_STR_ATTR_RO(gest, name, "MAX88920");
SSP_STR_ATTR_RO(gest, vendor, "MAXIM");
SSP_STR_ATTR_RO(temp, name, "SHTC1");
SSP_STR_ATTR_RO(temp, vendor, "SENSIRION");

static ssize_t acc_raw_data_show(struct device *dev, struct device_attribute *attr,
				 char *buf)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d,%d,%d\n",
			  d->accel_raw[0], d->accel_raw[1], d->accel_raw[2]);
}
static struct device_attribute dev_attr_acc_raw_data =
	__ATTR(raw_data, 0444, acc_raw_data_show, NULL);

static ssize_t mag_raw_data_show(struct device *dev, struct device_attribute *attr,
				 char *buf)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d,%d,%d\n",
			  d->mag_raw[0], d->mag_raw[1], d->mag_raw[2]);
}
static struct device_attribute dev_attr_mag_raw_data =
	__ATTR(raw_data, 0444, mag_raw_data_show, NULL);

static ssize_t light_lux_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", d->light_lux);
}
static struct device_attribute dev_attr_light_lux =
	__ATTR(lux, 0444, light_lux_show, NULL);

static ssize_t prox_state_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", d->prox_raw);
}
static struct device_attribute dev_attr_prox_state =
	__ATTR(state, 0444, prox_state_show, NULL);

static ssize_t engine_ver_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "SM-N9005_%s\n", d->engine_ver);
}

static ssize_t engine_ver_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t size)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);
	size_t len = min(size, sizeof(d->engine_ver) - 1);

	memcpy(d->engine_ver, buf, len);
	d->engine_ver[len] = '\0';
	strim(d->engine_ver);
	return size;
}

static ssize_t engine_ver2_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "SM-N9005_%s\n", d->engine_ver2);
}

static ssize_t engine_ver2_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t size)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);
	size_t len = min(size, sizeof(d->engine_ver2) - 1);

	memcpy(d->engine_ver2, buf, len);
	d->engine_ver2[len] = '\0';
	strim(d->engine_ver2);
	return size;
}

static ssize_t send_accuracy_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t size)
{
	struct ssp_hlte *d = dev_get_drvdata(dev);
	u8 acc;

	if (kstrtou8(buf, 10, &acc) == 0 && acc == 3 && d->mcu_online)
		ssp_spi_xfer_cmd(d, SSP_MSG_AP_TEMP_CAL_DONE, SSP_AP2HUB_WRITE,
				 0, NULL, 0, NULL, 0);
	return size;
}

static DEVICE_ATTR_RW(engine_ver);
static DEVICE_ATTR_RW(engine_ver2);
static DEVICE_ATTR_WO(send_accuracy);

static struct attribute *acc_attrs[] = {
	&dev_attr_acc_name.attr,
	&dev_attr_acc_vendor.attr,
	&dev_attr_acc_raw_data.attr,
	NULL,
};
ATTRIBUTE_GROUPS(acc);

static struct attribute *gyro_attrs[] = {
	&dev_attr_gyro_name.attr,
	&dev_attr_gyro_vendor.attr,
	NULL,
};
ATTRIBUTE_GROUPS(gyro);

static struct attribute *mag_attrs[] = {
	&dev_attr_mag_name.attr,
	&dev_attr_mag_vendor.attr,
	&dev_attr_mag_raw_data.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mag);

static struct attribute *light_attrs[] = {
	&dev_attr_light_name.attr,
	&dev_attr_light_vendor.attr,
	&dev_attr_light_lux.attr,
	NULL,
};
ATTRIBUTE_GROUPS(light);

static struct attribute *prox_attrs[] = {
	&dev_attr_prox_name.attr,
	&dev_attr_prox_vendor.attr,
	&dev_attr_prox_state.attr,
	NULL,
};
ATTRIBUTE_GROUPS(prox);

static struct attribute *baro_attrs[] = {
	&dev_attr_baro_name.attr,
	&dev_attr_baro_vendor.attr,
	NULL,
};
ATTRIBUTE_GROUPS(baro);

static struct attribute *gest_attrs[] = {
	&dev_attr_gest_name.attr,
	&dev_attr_gest_vendor.attr,
	NULL,
};
ATTRIBUTE_GROUPS(gest);

static struct attribute *temphumi_attrs[] = {
	&dev_attr_temp_name.attr,
	&dev_attr_temp_vendor.attr,
	&dev_attr_engine_ver.attr,
	&dev_attr_engine_ver2.attr,
	&dev_attr_send_accuracy.attr,
	NULL,
};
ATTRIBUTE_GROUPS(temphumi);

/* --- Input devices and their poll_delay sysfs attributes --- */

struct ssp_input_desc {
	const char *name;
	int sensor_id;
};

static const struct ssp_input_desc ssp_input_descs[SSP_IN_MAX] = {
	[SSP_IN_PRESSURE]	= { "pressure_sensor",		SSP_PRESSURE },
	[SSP_IN_LIGHT]		= { "light_sensor",		SSP_LIGHT },
	[SSP_IN_PROX]		= { "proximity_sensor",		SSP_PROX },
	[SSP_IN_TEMP_HUMI]	= { "temp_humidity_sensor",	SSP_TEMP_HUMI },
	[SSP_IN_STEP_CNT]	= { "step_cnt_sensor",		SSP_STEP_CNT },
	[SSP_IN_SIG_MOTION]	= { "sig_motion_sensor",	SSP_SIG_MOTION },
	[SSP_IN_GESTURE]	= { "gesture_sensor",		SSP_GESTURE },
};

static int ssp_input_sensor_id_from_dev(struct device *dev, struct ssp_hlte **out_d)
{
	struct input_dev *idev = to_input_dev(dev);
	struct ssp_hlte *d = input_get_drvdata(idev);
	int i;

	*out_d = d;
	for (i = 0; i < SSP_IN_MAX; i++) {
		if (d->input_devs[i] == idev)
			return ssp_input_descs[i].sensor_id;
	}
	return SSP_ACCEL;
}

static ssize_t input_poll_delay_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct ssp_hlte *d;
	int sid = ssp_input_sensor_id_from_dev(dev, &d);

	return sysfs_emit(buf, "%lld\n", d->delay_ns[sid]);
}

static ssize_t input_poll_delay_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t size)
{
	struct ssp_hlte *d;
	int sid = ssp_input_sensor_id_from_dev(dev, &d);
	s64 ns;

	if (kstrtoll(buf, 10, &ns) < 0)
		return -EINVAL;
	ssp_hw_change_delay(d, sid, ns);
	return size;
}

static DEVICE_ATTR(poll_delay, 0664, input_poll_delay_show, input_poll_delay_store);

static struct attribute *ssp_input_poll_attrs[] = {
	&dev_attr_poll_delay.attr,
	NULL,
};
ATTRIBUTE_GROUPS(ssp_input_poll);

/* --- Misc devices (/dev/batch_io and /dev/shtc1_sensor) --- */

static long ssp_batch_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ssp_hlte *d = container_of(file->private_data, struct ssp_hlte,
					  batch_io_misc);
	struct ssp_batch_config cfg;
	void __user *argp = (void __user *)arg;
	int sensor_type = cmd & 0xff;
	u8 ubuf[9] = { };
	int ms_delay, timeout_ms;

	if (((cmd >> 8) & 0xff) != BATCH_IOCTL_MAGIC)
		return -EINVAL;
	if (sensor_type < 0 || sensor_type >= SSP_SENSOR_MAX)
		return -EINVAL;
	if (copy_from_user(&cfg, argp, sizeof(cfg)))
		return -EFAULT;

	ms_delay = ssp_ns_to_ms(cfg.delay);
	timeout_ms = (int)div_s64(cfg.timeout, 1000000);
	memcpy(&ubuf[0], &ms_delay, 4);
	memcpy(&ubuf[4], &timeout_ms, 4);
	ubuf[8] = (u8)cfg.flag;

	if (!(cfg.flag & 0x01)) { /* not DRY_RUN */
		d->batch_opt[sensor_type] = cfg.timeout ? (u8)cfg.flag : 0;
		d->batch_latency_ms[sensor_type] = cfg.timeout ? timeout_ms : 0;
		d->delay_ns[sensor_type] = cfg.delay;
		if (d->mcu_online && (atomic_read(&d->enable_mask) & BIT(sensor_type)))
			ssp_spi_xfer_cmd(d, SSP_MSG_AP_CHANGE_DELAY, SSP_AP2HUB_WRITE,
					 sensor_type, ubuf, 9, NULL, 0);
	}
	return 0;
}

static const struct file_operations ssp_batch_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = ssp_batch_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static long ssp_shtc1_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ssp_hlte *d = container_of(file->private_data, struct ssp_hlte,
					  shtc1_misc);
	void __user *argp = (void __user *)arg;

	if (((cmd >> 8) & 0xff) != SHTC1_IOCTL_MAGIC)
		return -EINVAL;

	mutex_lock(&d->temp_lock);
	if (cmd != IOCTL_READ_COMPLETE && argp) {
		u16 zero = 0;

		if (copy_to_user(argp, &zero, sizeof(zero))) {
			mutex_unlock(&d->temp_lock);
			return -EFAULT;
		}
	}
	mutex_unlock(&d->temp_lock);
	return 0;
}

static const struct file_operations ssp_shtc1_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = ssp_shtc1_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

/* --- IIO & Input setup --- */

static const struct iio_info ssp_iio_info = { };
static const struct iio_buffer_setup_ops ssp_iio_setup_ops = { };

static int ssp_register_iio_devices(struct ssp_hlte *d)
{
	size_t i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(ssp_iio_descs); i++) {
		const struct ssp_iio_sensor_desc *desc = &ssp_iio_descs[i];
		struct iio_dev *indio_dev;
		struct ssp_iio_priv *priv;
		struct iio_chan_spec *chan;

		indio_dev = devm_iio_device_alloc(d->dev, sizeof(*priv));
		if (!indio_dev)
			return -ENOMEM;

		priv = iio_priv(indio_dev);
		priv->ssp = d;
		priv->idx = i;

		chan = devm_kzalloc(d->dev, sizeof(*chan), GFP_KERNEL);
		if (!chan)
			return -ENOMEM;

		chan->type = IIO_ACCEL;
		chan->channel = 0;
		chan->scan_index = 0;
		chan->scan_type.sign = 'u';
		chan->scan_type.realbits = 8;
		chan->scan_type.storagebits = 8;
		chan->scan_type.repeat = desc->record_bytes;
		chan->scan_type.endianness = IIO_LE;

		indio_dev->name = desc->name;
		indio_dev->info = &ssp_iio_info;
		indio_dev->channels = chan;
		indio_dev->num_channels = 1;
		indio_dev->modes = INDIO_DIRECT_MODE;

		ret = devm_iio_kfifo_buffer_setup(d->dev, indio_dev,
						  &ssp_iio_setup_ops);
		if (ret)
			return ret;

		ret = iio_device_register(indio_dev);
		if (ret)
			return ret;

		if (indio_dev->buffer) {
			set_bit(0, indio_dev->buffer->scan_mask);
			indio_dev->buffer->scan_timestamp = false;
		}
		if (!IS_ERR_OR_NULL(d->symlink1_dev)) {
			ret = sysfs_create_link(&d->symlink1_dev->kobj,
						&indio_dev->dev.kobj, desc->name);
			if (ret)
				dev_warn(d->dev, "symlink %s failed: %d\n",
					 desc->name, ret);
		}
		if (!IS_ERR_OR_NULL(d->symlink_dev)) {
			ret = sysfs_create_link(&d->symlink_dev->kobj,
						&indio_dev->dev.kobj, desc->name);
			if (ret)
				dev_warn(d->dev, "symlink2 %s failed: %d\n",
					 desc->name, ret);
		}
		d->iio_devs[i] = indio_dev;
	}
	return 0;
}

static int ssp_register_input_devices(struct ssp_hlte *d)
{
	int i, ret;

	for (i = 0; i < SSP_IN_MAX; i++) {
		struct input_dev *idev = devm_input_allocate_device(d->dev);

		if (!idev)
			return -ENOMEM;

		idev->name = ssp_input_descs[i].name;
		idev->dev.groups = ssp_input_poll_groups;
		input_set_drvdata(idev, d);

		switch (i) {
		case SSP_IN_PRESSURE:
			input_set_capability(idev, EV_REL, REL_HWHEEL);
			input_set_capability(idev, EV_REL, REL_DIAL);
			input_set_capability(idev, EV_REL, REL_WHEEL);
			break;
		case SSP_IN_LIGHT:
			input_set_capability(idev, EV_REL, REL_HWHEEL);
			input_set_capability(idev, EV_REL, REL_DIAL);
			input_set_capability(idev, EV_REL, REL_WHEEL);
			input_set_capability(idev, EV_REL, REL_MISC);
			input_set_capability(idev, EV_REL, REL_RX);
			input_set_capability(idev, EV_REL, REL_RY);
			input_set_capability(idev, EV_REL, REL_RZ);
			break;
		case SSP_IN_PROX:
			input_set_capability(idev, EV_ABS, ABS_DISTANCE);
			input_set_abs_params(idev, ABS_DISTANCE, 0, 1, 0, 0);
			break;
		case SSP_IN_TEMP_HUMI:
			input_set_capability(idev, EV_REL, REL_HWHEEL);
			input_set_capability(idev, EV_REL, REL_DIAL);
			input_set_capability(idev, EV_REL, REL_WHEEL);
			break;
		case SSP_IN_STEP_CNT:
		case SSP_IN_SIG_MOTION:
			input_set_capability(idev, EV_REL, REL_MISC);
			break;
		case SSP_IN_GESTURE:
			input_set_capability(idev, EV_ABS, ABS_RUDDER);
			input_set_capability(idev, EV_ABS, ABS_WHEEL);
			input_set_capability(idev, EV_ABS, ABS_GAS);
			input_set_capability(idev, EV_ABS, ABS_BRAKE);
			input_set_capability(idev, EV_ABS, ABS_THROTTLE);
			input_set_abs_params(idev, ABS_RUDDER, -32768, 32767, 0, 0);
			input_set_abs_params(idev, ABS_WHEEL, -32768, 32767, 0, 0);
			input_set_abs_params(idev, ABS_GAS, -32768, 32767, 0, 0);
			input_set_abs_params(idev, ABS_BRAKE, -32768, 32767, 0, 0);
			input_set_abs_params(idev, ABS_THROTTLE, -32768, 32767, 0, 0);
			break;
		}

		ret = input_register_device(idev);
		if (ret)
			return ret;

		if (!IS_ERR_OR_NULL(d->symlink1_dev)) {
			ret = sysfs_create_link(&d->symlink1_dev->kobj,
						&idev->dev.kobj, idev->name);
			if (ret)
				dev_warn(d->dev, "symlink %s failed: %d\n",
					 idev->name, ret);
		}
		if (!IS_ERR_OR_NULL(d->symlink_dev)) {
			ret = sysfs_create_link(&d->symlink_dev->kobj,
						&idev->dev.kobj, idev->name);
			if (ret)
				dev_warn(d->dev, "symlink2 %s failed: %d\n",
					 idev->name, ret);
		}
		d->input_devs[i] = idev;
	}
	return 0;
}

static struct device *ssp_create_sensor_dev(struct ssp_hlte *d, const char *name,
					    const struct attribute_group **groups)
{
	struct device *dev;

	dev = device_create_with_groups(d->sensors_class, d->dev, 0, d, groups,
					"%s", name);
	if (IS_ERR(dev))
		dev_err(d->dev, "failed to create /sys/class/sensors/%s: %ld\n",
			name, PTR_ERR(dev));
	return dev;
}

static int ssp_hlte_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct ssp_hlte *d;
	int i, ret;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;

	d->spi = spi;
	d->dev = dev;
	spi_set_drvdata(spi, d);

	mutex_init(&d->spi_lock);
	mutex_init(&d->enable_lock);
	mutex_init(&d->temp_lock);
	INIT_DELAYED_WORK(&d->sim_work, ssp_sim_work_fn);

	d->tx_hdr = devm_kzalloc(dev, sizeof(*d->tx_hdr), GFP_KERNEL);
	d->rx_irq_hdr = devm_kzalloc(dev, sizeof(*d->rx_irq_hdr), GFP_KERNEL);
	d->tx_buf = devm_kzalloc(dev, 512, GFP_KERNEL);
	d->rx_buf = devm_kzalloc(dev, 512, GFP_KERNEL);
	if (!d->tx_hdr || !d->rx_irq_hdr || !d->tx_buf || !d->rx_buf)
		return -ENOMEM;

	for (i = 0; i < SSP_SENSOR_MAX; i++)
		d->delay_ns[i] = SSP_DEFAULT_POLLING_DELAY_NS;

	of_property_read_u32(dev->of_node, "ssp,acc-position", &d->acc_pos);
	of_property_read_u32(dev->of_node, "ssp,mag-position", &d->mag_pos);
	of_property_read_u32(dev->of_node, "ssp,sns-combination", &d->sns_combination);

	d->hub_vreg = devm_regulator_get_optional(dev, "hub_vreg");
	if (IS_ERR(d->hub_vreg)) {
		if (PTR_ERR(d->hub_vreg) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		d->hub_vreg = NULL;
	} else if (d->hub_vreg) {
		ret = regulator_enable(d->hub_vreg);
		if (ret)
			dev_warn(dev, "hub_vreg enable failed: %d\n", ret);
	}

	d->psns_vreg = devm_regulator_get_optional(dev, "psns_vreg");
	if (IS_ERR(d->psns_vreg)) {
		if (PTR_ERR(d->psns_vreg) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		d->psns_vreg = NULL;
	} else if (d->psns_vreg) {
		ret = regulator_enable(d->psns_vreg);
		if (ret)
			dev_warn(dev, "psns_vreg enable failed: %d\n", ret);
	}

	d->mcu_int1 = devm_gpiod_get(dev, "mcu-int1", GPIOD_IN);
	if (IS_ERR(d->mcu_int1))
		return dev_err_probe(dev, PTR_ERR(d->mcu_int1), "mcu-int1 gpio\n");

	d->mcu_int2 = devm_gpiod_get_optional(dev, "mcu-int2", GPIOD_IN);
	if (IS_ERR(d->mcu_int2))
		return dev_err_probe(dev, PTR_ERR(d->mcu_int2), "mcu-int2 gpio\n");

	d->ap_int = devm_gpiod_get(dev, "ap-int", GPIOD_OUT_HIGH);
	if (IS_ERR(d->ap_int))
		return dev_err_probe(dev, PTR_ERR(d->ap_int), "ap-int gpio\n");

	d->rst = devm_gpiod_get(dev, "rst", GPIOD_OUT_HIGH);
	if (IS_ERR(d->rst))
		return dev_err_probe(dev, PTR_ERR(d->rst), "rst gpio\n");

	d->boot0 = devm_gpiod_get_optional(dev, "boot0", GPIOD_OUT_LOW);
	if (IS_ERR(d->boot0))
		return dev_err_probe(dev, PTR_ERR(d->boot0), "boot0 gpio\n");

	spi->mode = SPI_MODE_1;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		dev_warn(dev, "spi_setup warning: %d\n", ret);

	/* Non-fatal probe against STM32F MCU */
	ssp_probe_mcu(d);

	d->sensors_class = class_create("sensors");
	if (IS_ERR(d->sensors_class))
		return PTR_ERR(d->sensors_class);

	d->sensor_event_class = class_create("sensor_event");
	if (!IS_ERR(d->sensor_event_class)) {
		d->symlink1_dev = device_create(d->sensor_event_class, dev, 0, NULL,
						"symlink");
		d->symlink_dev = device_create(d->sensor_event_class, dev, 0, NULL,
					       "symlink2");
	} else {
		d->sensor_event_class = NULL;
	}

	ret = ssp_register_input_devices(d);
	if (ret)
		goto err_classes;

	ret = ssp_register_iio_devices(d);
	if (ret)
		goto err_iio;

	d->batch_io_misc.minor = MISC_DYNAMIC_MINOR;
	d->batch_io_misc.name = "batch_io";
	d->batch_io_misc.fops = &ssp_batch_fops;
	ret = misc_register(&d->batch_io_misc);
	if (ret)
		dev_warn(dev, "batch_io misc register failed: %d\n", ret);

	d->shtc1_misc.minor = MISC_DYNAMIC_MINOR;
	d->shtc1_misc.name = "shtc1_sensor";
	d->shtc1_misc.fops = &ssp_shtc1_fops;
	ret = misc_register(&d->shtc1_misc);
	if (ret)
		dev_warn(dev, "shtc1_sensor misc register failed: %d\n", ret);

	d->mcu_dev = ssp_create_sensor_dev(d, "ssp_sensor", ssp_mcu_groups);
	d->accel_sysfs_dev = ssp_create_sensor_dev(d, "accelerometer_sensor", acc_groups);
	d->gyro_sysfs_dev = ssp_create_sensor_dev(d, "gyro_sensor", gyro_groups);
	d->mag_sysfs_dev = ssp_create_sensor_dev(d, "magnetic_sensor", mag_groups);
	d->light_sysfs_dev = ssp_create_sensor_dev(d, "light_sensor", light_groups);
	d->prox_sysfs_dev = ssp_create_sensor_dev(d, "proximity_sensor", prox_groups);
	d->baro_sysfs_dev = ssp_create_sensor_dev(d, "barometer_sensor", baro_groups);
	d->gesture_sysfs_dev = ssp_create_sensor_dev(d, "gesture_sensor", gest_groups);
	d->temphumi_sysfs_dev = ssp_create_sensor_dev(d, "temphumidity_sensor",
						      temphumi_groups);

	if (d->mcu_online && d->mcu_int1) {
		d->irq = gpiod_to_irq(d->mcu_int1);
		if (d->irq > 0) {
			ret = devm_request_threaded_irq(dev, d->irq, NULL,
							ssp_irq_thread,
							IRQF_TRIGGER_FALLING |
							IRQF_ONESHOT,
							"SSP_Int", d);
			if (!ret)
				d->irq_enabled = true;
		}
	}

	if (atomic_read(&d->enable_mask))
		schedule_delayed_work(&d->sim_work, msecs_to_jiffies(50));

	return 0;

err_iio:
	for (i = 0; i < (int)ARRAY_SIZE(ssp_iio_descs); i++) {
		if (d->iio_devs[i])
			iio_device_unregister(d->iio_devs[i]);
	}
err_classes:
	if (!IS_ERR_OR_NULL(d->symlink1_dev))
		device_unregister(d->symlink1_dev);
	if (!IS_ERR_OR_NULL(d->symlink1_dev))
		device_unregister(d->symlink1_dev);
	if (!IS_ERR_OR_NULL(d->symlink_dev))
		device_unregister(d->symlink_dev);
	if (d->sensor_event_class)
		class_destroy(d->sensor_event_class);
	if (d->sensors_class)
		class_destroy(d->sensors_class);
	return ret;
}

static void ssp_hlte_remove(struct spi_device *spi)
{
	struct ssp_hlte *d = spi_get_drvdata(spi);
	size_t i;

	cancel_delayed_work_sync(&d->sim_work);
	misc_deregister(&d->shtc1_misc);
	misc_deregister(&d->batch_io_misc);

	for (i = 0; i < ARRAY_SIZE(ssp_iio_descs); i++) {
		if (d->iio_devs[i])
			iio_device_unregister(d->iio_devs[i]);
	}

	if (!IS_ERR_OR_NULL(d->temphumi_sysfs_dev))
		device_unregister(d->temphumi_sysfs_dev);
	if (!IS_ERR_OR_NULL(d->gesture_sysfs_dev))
		device_unregister(d->gesture_sysfs_dev);
	if (!IS_ERR_OR_NULL(d->baro_sysfs_dev))
		device_unregister(d->baro_sysfs_dev);
	if (!IS_ERR_OR_NULL(d->prox_sysfs_dev))
		device_unregister(d->prox_sysfs_dev);
	if (!IS_ERR_OR_NULL(d->light_sysfs_dev))
		device_unregister(d->light_sysfs_dev);
	if (!IS_ERR_OR_NULL(d->mag_sysfs_dev))
		device_unregister(d->mag_sysfs_dev);
	if (!IS_ERR_OR_NULL(d->gyro_sysfs_dev))
		device_unregister(d->gyro_sysfs_dev);
	if (!IS_ERR_OR_NULL(d->accel_sysfs_dev))
		device_unregister(d->accel_sysfs_dev);
	if (!IS_ERR_OR_NULL(d->mcu_dev))
		device_unregister(d->mcu_dev);
	if (!IS_ERR_OR_NULL(d->symlink1_dev))
		device_unregister(d->symlink1_dev);
	if (!IS_ERR_OR_NULL(d->symlink_dev))
		device_unregister(d->symlink_dev);
	if (d->sensor_event_class)
		class_destroy(d->sensor_event_class);
	if (d->sensors_class)
		class_destroy(d->sensors_class);
}

static const struct of_device_id ssp_hlte_of_match[] = {
	{ .compatible = "samsung,ssp-stm32f-hlte" },
	{ }
};
MODULE_DEVICE_TABLE(of, ssp_hlte_of_match);

static const struct spi_device_id ssp_hlte_id[] = {
	{ "ssp-stm32f-hlte", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, ssp_hlte_id);

static struct spi_driver ssp_hlte_driver = {
	.driver = {
		.name = "ssp-stm32f-hlte",
		.of_match_table = ssp_hlte_of_match,
	},
	.id_table = ssp_hlte_id,
	.probe = ssp_hlte_probe,
	.remove = ssp_hlte_remove,
};
module_spi_driver(ssp_hlte_driver);

MODULE_DESCRIPTION("Samsung Galaxy Note 3 STM32F SensorHub (SSP) driver");
MODULE_LICENSE("GPL");
