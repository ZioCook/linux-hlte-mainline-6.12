// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom BCM2079x NFC I2C misc character driver for Samsung Galaxy Note 3 (hlte)
 *
 * Exposes /dev/bcm2079x compatible with Android nfc_nci.bcm2079x.default.so.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define BCMNFC_MAGIC			0xFA
#define BCMNFC_POWER_CTL		_IO(BCMNFC_MAGIC, 0x01)
#define BCMNFC_CHANGE_ADDR		_IO(BCMNFC_MAGIC, 0x02)
#define BCMNFC_READ_FULL_PACKET		_IO(BCMNFC_MAGIC, 0x03)
#define BCMNFC_SET_WAKE_ACTIVE_STATE	_IO(BCMNFC_MAGIC, 0x04)
#define BCMNFC_WAKE_CTL			_IO(BCMNFC_MAGIC, 0x05)
#define BCMNFC_READ_MULTI_PACKETS	_IO(BCMNFC_MAGIC, 0x06)

#define MAX_BUFFER_SIZE			780
#define PACKET_HEADER_SIZE_NCI		4
#define PACKET_HEADER_SIZE_HCI		3
#define PACKET_TYPE_NCI			16
#define PACKET_TYPE_HCIEV		4
#define ALIAS_ADDRESS			0x79

struct bcm2079x_dev {
	wait_queue_head_t read_wq;
	struct mutex read_mutex;
	struct i2c_client *client;
	struct miscdevice bcm2079x_device;
	struct gpio_desc *wake_gpio;
	struct gpio_desc *en_gpio;
	bool irq_enabled;
	bool irq_wake_enabled;
	spinlock_t irq_enabled_lock;
	unsigned int count_read;
	unsigned int count_irq;
};

static void bcm2079x_enable_irq(struct bcm2079x_dev *bcm)
{
	unsigned long flags;

	spin_lock_irqsave(&bcm->irq_enabled_lock, flags);
	if (!bcm->irq_enabled) {
		bcm->irq_enabled = true;
		enable_irq(bcm->client->irq);
		if (!enable_irq_wake(bcm->client->irq))
			bcm->irq_wake_enabled = true;
	}
	spin_unlock_irqrestore(&bcm->irq_enabled_lock, flags);
}

static void bcm2079x_disable_irq(struct bcm2079x_dev *bcm)
{
	unsigned long flags;

	spin_lock_irqsave(&bcm->irq_enabled_lock, flags);
	if (bcm->irq_enabled) {
		if (bcm->irq_wake_enabled) {
			disable_irq_wake(bcm->client->irq);
			bcm->irq_wake_enabled = false;
		}
		disable_irq_nosync(bcm->client->irq);
		bcm->irq_enabled = false;
	}
	spin_unlock_irqrestore(&bcm->irq_enabled_lock, flags);
}

static void change_client_addr(struct bcm2079x_dev *bcm, int addr)
{
	struct i2c_client *client = bcm->client;
	char addr_data[] = {
		0xFA, 0xF2, 0x00, 0x00,
		0x00, 0x38, 0x00, 0x00, 0x00, 0x2A
	};
	int offset = 1;
	int i, ret, sum = 0;

	if (client->flags & I2C_CLIENT_TEN) {
		client->addr = ALIAS_ADDRESS;
		client->flags &= ~I2C_CLIENT_TEN;
		offset = 0;
	}

	addr_data[5] = addr & 0xFF;
	for (i = 1; i < (int)sizeof(addr_data) - 1; ++i)
		sum += addr_data[i];
	addr_data[sizeof(addr_data) - 1] = sum & 0xFF;

	ret = i2c_master_send(client, addr_data + offset,
			      sizeof(addr_data) - offset);
	if (ret != sizeof(addr_data) - offset) {
		client->addr = ALIAS_ADDRESS;
		client->flags &= ~I2C_CLIENT_TEN;
		ret = i2c_master_send(client, addr_data, sizeof(addr_data));
	}
	client->addr = addr_data[5];
	dev_info(&client->dev, "client addr changed to 0x%02x (ret=%d)\n",
		 client->addr, ret);
}

static irqreturn_t bcm2079x_dev_irq_handler(int irq, void *dev_id)
{
	struct bcm2079x_dev *bcm = dev_id;
	unsigned long flags;

	spin_lock_irqsave(&bcm->irq_enabled_lock, flags);
	bcm->count_irq++;
	spin_unlock_irqrestore(&bcm->irq_enabled_lock, flags);
	wake_up(&bcm->read_wq);
	pm_wakeup_dev_event(&bcm->client->dev, 2000, false);

	return IRQ_HANDLED;
}

static __poll_t bcm2079x_dev_poll(struct file *filp, poll_table *wait)
{
	struct bcm2079x_dev *bcm = filp->private_data;
	unsigned long flags;
	__poll_t mask = 0;

	poll_wait(filp, &bcm->read_wq, wait);

	spin_lock_irqsave(&bcm->irq_enabled_lock, flags);
	if (bcm->count_irq > 0)
		mask |= EPOLLIN | EPOLLRDNORM;
	spin_unlock_irqrestore(&bcm->irq_enabled_lock, flags);

	return mask;
}

static ssize_t bcm2079x_dev_read(struct file *filp, char __user *buf,
				 size_t count, loff_t *offset)
{
	struct bcm2079x_dev *bcm = filp->private_data;
	unsigned char tmp[MAX_BUFFER_SIZE];
	unsigned long flags;
	int total = 0, len = 0, ret;

	spin_lock_irqsave(&bcm->irq_enabled_lock, flags);
	if (bcm->count_irq > 0)
		bcm->count_irq--;
	spin_unlock_irqrestore(&bcm->irq_enabled_lock, flags);

	bcm->count_read++;
	if (count > MAX_BUFFER_SIZE)
		count = MAX_BUFFER_SIZE;
	if (count < 4)
		return -EINVAL;

	mutex_lock(&bcm->read_mutex);
	ret = i2c_master_recv(bcm->client, tmp, 4);
	if (ret == 4) {
		total = ret;
		switch (tmp[0]) {
		case PACKET_TYPE_NCI:
			len = tmp[PACKET_HEADER_SIZE_NCI - 1];
			break;
		case PACKET_TYPE_HCIEV:
			len = tmp[PACKET_HEADER_SIZE_HCI - 1];
			if (len == 0)
				total--;
			else
				len--;
			break;
		default:
			len = 0;
			break;
		}
		if (len > 0 && (len + total) <= (int)count) {
			ret = i2c_master_recv(bcm->client, tmp + total, len);
			if (ret == len)
				total += len;
		}
	}
	mutex_unlock(&bcm->read_mutex);

	if (total > (int)count || copy_to_user(buf, tmp, total))
		return -EFAULT;

	return total;
}

static ssize_t bcm2079x_dev_write(struct file *filp, const char __user *buf,
				  size_t count, loff_t *offset)
{
	struct bcm2079x_dev *bcm = filp->private_data;
	char tmp[MAX_BUFFER_SIZE];
	int ret;

	if (count > MAX_BUFFER_SIZE)
		return -ENOMEM;

	if (copy_from_user(tmp, buf, count))
		return -EFAULT;

	mutex_lock(&bcm->read_mutex);
	ret = i2c_master_send(bcm->client, tmp, count);
	if (ret != (int)count) {
		dev_err(&bcm->client->dev, "i2c_master_send failed: %d\n", ret);
		ret = -EIO;
	}
	mutex_unlock(&bcm->read_mutex);

	return ret;
}

static int bcm2079x_dev_open(struct inode *inode, struct file *filp)
{
	struct bcm2079x_dev *bcm = container_of(filp->private_data,
						struct bcm2079x_dev,
						bcm2079x_device);
	unsigned long flags;

	filp->private_data = bcm;
	spin_lock_irqsave(&bcm->irq_enabled_lock, flags);
	bcm->count_irq = 0;
	spin_unlock_irqrestore(&bcm->irq_enabled_lock, flags);
	bcm->count_read = 0;
	bcm2079x_enable_irq(bcm);

	return 0;
}

static int bcm2079x_dev_release(struct inode *inode, struct file *filp)
{
	struct bcm2079x_dev *bcm = filp->private_data;

	bcm2079x_disable_irq(bcm);
	return 0;
}

static long bcm2079x_dev_unlocked_ioctl(struct file *filp,
					unsigned int cmd, unsigned long arg)
{
	struct bcm2079x_dev *bcm = filp->private_data;

	switch (cmd) {
	case BCMNFC_READ_FULL_PACKET:
	case BCMNFC_READ_MULTI_PACKETS:
	case BCMNFC_SET_WAKE_ACTIVE_STATE:
		break;
	case BCMNFC_CHANGE_ADDR:
		change_client_addr(bcm, arg);
		break;
	case BCMNFC_POWER_CTL:
		gpiod_set_value_cansleep(bcm->en_gpio, arg ? 1 : 0);
		break;
	case BCMNFC_WAKE_CTL:
		gpiod_set_value_cansleep(bcm->wake_gpio, arg ? 1 : 0);
		break;
	default:
		dev_dbg(&bcm->client->dev, "unknown ioctl cmd 0x%x\n", cmd);
		break;
	}

	return 0;
}

static const struct file_operations bcm2079x_dev_fops = {
	.owner = THIS_MODULE,
	.llseek = noop_llseek,
	.poll = bcm2079x_dev_poll,
	.read = bcm2079x_dev_read,
	.write = bcm2079x_dev_write,
	.open = bcm2079x_dev_open,
	.release = bcm2079x_dev_release,
	.unlocked_ioctl = bcm2079x_dev_unlocked_ioctl,
};

static int bcm2079x_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct bcm2079x_dev *bcm;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	bcm = devm_kzalloc(dev, sizeof(*bcm), GFP_KERNEL);
	if (!bcm)
		return -ENOMEM;

	bcm->client = client;
	init_waitqueue_head(&bcm->read_wq);
	mutex_init(&bcm->read_mutex);
	spin_lock_init(&bcm->irq_enabled_lock);
	i2c_set_clientdata(client, bcm);

	bcm->en_gpio = devm_gpiod_get(dev, "en", GPIOD_OUT_LOW);
	if (IS_ERR(bcm->en_gpio))
		return dev_err_probe(dev, PTR_ERR(bcm->en_gpio), "en gpio\n");

	bcm->wake_gpio = devm_gpiod_get(dev, "wake", GPIOD_OUT_HIGH);
	if (IS_ERR(bcm->wake_gpio))
		return dev_err_probe(dev, PTR_ERR(bcm->wake_gpio), "wake gpio\n");

	device_init_wakeup(dev, true);

	bcm->bcm2079x_device.minor = MISC_DYNAMIC_MINOR;
	bcm->bcm2079x_device.name = "bcm2079x";
	bcm->bcm2079x_device.fops = &bcm2079x_dev_fops;

	ret = misc_register(&bcm->bcm2079x_device);
	if (ret)
		return dev_err_probe(dev, ret, "misc_register\n");

	if (client->irq > 0) {
		ret = request_irq(client->irq, bcm2079x_dev_irq_handler,
				  IRQF_TRIGGER_RISING | IRQF_NO_SUSPEND | IRQF_NO_AUTOEN,
				  client->name, bcm);
		if (ret) {
			misc_deregister(&bcm->bcm2079x_device);
			return dev_err_probe(dev, ret, "request_irq\n");
		}
	}

	{
		char probe_cmd[5] = { 0x10, 0x20, 0x00, 0x01, 0x00 };

		gpiod_set_value_cansleep(bcm->en_gpio, 1);
		msleep(50);
		ret = i2c_master_send(client, probe_cmd, sizeof(probe_cmd));
		dev_info(dev, "BCM2079x power-on I2C ping (0x%02x) ret=%d\n",
			 client->addr, ret);
		msleep(10);
		gpiod_set_value_cansleep(bcm->en_gpio, 0);
	}

	dev_info(dev, "probing bcm2079x driver exited successfully\n");
	return 0;
}

static void bcm2079x_remove(struct i2c_client *client)
{
	struct bcm2079x_dev *bcm = i2c_get_clientdata(client);

	bcm2079x_disable_irq(bcm);
	if (client->irq > 0)
		free_irq(client->irq, bcm);
	misc_deregister(&bcm->bcm2079x_device);
	gpiod_set_value_cansleep(bcm->en_gpio, 0);
	mutex_destroy(&bcm->read_mutex);
}

static const struct of_device_id bcm2079x_of_match[] = {
	{ .compatible = "broadcom,bcm2079x-i2c" },
	{ .compatible = "nfc,bcm2079x-i2c" },
	{ .compatible = "bcm2079x-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm2079x_of_match);

static const struct i2c_device_id bcm2079x_id[] = {
	{ "bcm2079x-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bcm2079x_id);

static struct i2c_driver bcm2079x_driver = {
	.driver = {
		.name = "bcm2079x-i2c",
		.of_match_table = bcm2079x_of_match,
	},
	.probe = bcm2079x_probe,
	.remove = bcm2079x_remove,
	.id_table = bcm2079x_id,
};
module_i2c_driver(bcm2079x_driver);

MODULE_DESCRIPTION("Broadcom BCM2079x NFC I2C driver for Samsung Galaxy Note 3 (hlte)");
MODULE_LICENSE("GPL");
