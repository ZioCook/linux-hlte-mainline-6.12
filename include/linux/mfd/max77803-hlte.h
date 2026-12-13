/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_MFD_MAX77803_HLTE_H
#define __LINUX_MFD_MAX77803_HLTE_H

#include <linux/i2c.h>
#include <linux/types.h>

#if IS_ENABLED(CONFIG_CHARGER_MAX77803_HLTE)
int max77803_hlte_pmic_read(struct i2c_adapter *adap, u8 reg, u8 *val);
int max77803_hlte_pmic_update(struct i2c_adapter *adap, u8 reg, u8 mask, u8 val);
#else
static inline int max77803_hlte_pmic_read(struct i2c_adapter *adap, u8 reg, u8 *val)
{
	return -ENODEV;
}

static inline int max77803_hlte_pmic_update(struct i2c_adapter *adap, u8 reg,
					    u8 mask, u8 val)
{
	return -ENODEV;
}
#endif

#endif /* __LINUX_MFD_MAX77803_HLTE_H */
