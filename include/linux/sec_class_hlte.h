/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_SEC_CLASS_HLTE_H
#define _LINUX_SEC_CLASS_HLTE_H

#include <linux/err.h>

struct class;

#if IS_ENABLED(CONFIG_SEC_CLASS_HLTE)
struct class *sec_class_hlte_get(void);
#else
static inline struct class *sec_class_hlte_get(void)
{
	return ERR_PTR(-ENODEV);
}
#endif

#endif /* _LINUX_SEC_CLASS_HLTE_H */
