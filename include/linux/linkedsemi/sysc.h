/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_LINKEDSEMI_SYSC_H
#define _LINUX_LINKEDSEMI_SYSC_H

#include <linux/io.h>
#include <linux/spinlock.h>
#include <linux/types.h>

struct device;
struct resource;

void __iomem *linkedsemi_sysc_map_resource(struct device *dev,
					   const struct resource *res);
void __iomem *linkedsemi_sysc_map_phandle(struct device *dev,
					  const char *prop);
spinlock_t *linkedsemi_sysc_lock(void);

#endif
