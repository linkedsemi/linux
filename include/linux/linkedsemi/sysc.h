/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_LINKEDSEMI_SYSC_H
#define _LINUX_LINKEDSEMI_SYSC_H

#include <linux/io.h>
#include <linux/spinlock.h>
#include <linux/types.h>

struct device;
struct resource;
struct regmap;

void __iomem *linkedsemi_sysc_map_resource(struct device *dev,
					   const struct resource *res);
void __iomem *linkedsemi_sysc_map_phandle(struct device *dev,
					  const char *prop);
spinlock_t *linkedsemi_sysc_lock(void);
int linkedsemi_sysc_update_bits(struct regmap *map, unsigned int reg,
				unsigned int mask, unsigned int val);
int linkedsemi_sysc_enable_top_dig_apb_gates(struct device *dev);

#endif
