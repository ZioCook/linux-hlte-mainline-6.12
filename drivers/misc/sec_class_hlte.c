// SPDX-License-Identifier: GPL-2.0-only
/*
 * Shared /sys/class/sec class singleton for Samsung Galaxy Note 3 (hlte).
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/export.h>
#include <linux/mutex.h>
#include <linux/sec_class_hlte.h>

static struct class *sec_class_hlte;
static DEFINE_MUTEX(sec_class_lock);

struct class *sec_class_hlte_get(void)
{
	struct class *cls;

	mutex_lock(&sec_class_lock);
	if (!sec_class_hlte) {
		cls = class_create("sec");
		if (!IS_ERR(cls))
			sec_class_hlte = cls;
	} else {
		cls = sec_class_hlte;
	}
	mutex_unlock(&sec_class_lock);

	return cls;
}
EXPORT_SYMBOL_GPL(sec_class_hlte_get);
