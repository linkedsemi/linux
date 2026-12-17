// SPDX-License-Identifier: GPL-2.0-only
#include <linux/device.h>
#include <linux/err.h>
#include <linux/export.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/linkedsemi/sysc.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#define LINKEDSEMI_SYSC_MAX_MAPS	32

struct linkedsemi_sysc_map {
	phys_addr_t start;
	resource_size_t size;
	void __iomem *base;
	unsigned int refs;
};

struct linkedsemi_sysc_ref {
	phys_addr_t start;
	resource_size_t size;
};

static DEFINE_MUTEX(linkedsemi_sysc_mutex);
static struct linkedsemi_sysc_map linkedsemi_sysc_maps[LINKEDSEMI_SYSC_MAX_MAPS];
static DEFINE_SPINLOCK(linkedsemi_sysc_spinlock);

spinlock_t *linkedsemi_sysc_lock(void)
{
	return &linkedsemi_sysc_spinlock;
}
EXPORT_SYMBOL_GPL(linkedsemi_sysc_lock);

static void linkedsemi_sysc_unmap(phys_addr_t start, resource_size_t size)
{
	struct linkedsemi_sysc_map *slot = NULL;
	unsigned int i;

	mutex_lock(&linkedsemi_sysc_mutex);
	for (i = 0; i < LINKEDSEMI_SYSC_MAX_MAPS; i++) {
		if (linkedsemi_sysc_maps[i].base &&
		    linkedsemi_sysc_maps[i].start == start &&
		    linkedsemi_sysc_maps[i].size == size) {
			slot = &linkedsemi_sysc_maps[i];
			break;
		}
	}

	if (slot && slot->refs && !--slot->refs) {
		iounmap(slot->base);
		memset(slot, 0, sizeof(*slot));
	}
	mutex_unlock(&linkedsemi_sysc_mutex);
}

static void linkedsemi_sysc_unmap_action(void *data)
{
	struct linkedsemi_sysc_ref *ref = data;

	linkedsemi_sysc_unmap(ref->start, ref->size);
	kfree(ref);
}

void __iomem *linkedsemi_sysc_map_resource(struct device *dev,
					   const struct resource *res)
{
	struct linkedsemi_sysc_map *slot = NULL;
	struct linkedsemi_sysc_ref *ref;
	resource_size_t size;
	phys_addr_t start;
	void __iomem *base = NULL;
	unsigned int i;
	int ret;

	if (!dev || !res) {
		return ERR_PTR(-EINVAL);
	}

	start = res->start;
	size = resource_size(res);
	if (!size) {
		return ERR_PTR(-EINVAL);
	}

	mutex_lock(&linkedsemi_sysc_mutex);
	for (i = 0; i < LINKEDSEMI_SYSC_MAX_MAPS; i++) {
		if (linkedsemi_sysc_maps[i].base &&
		    linkedsemi_sysc_maps[i].start == start &&
		    linkedsemi_sysc_maps[i].size == size) {
			slot = &linkedsemi_sysc_maps[i];
			slot->refs++;
			base = slot->base;
			break;
		}
	}
	if (!base) {
		for (i = 0; i < LINKEDSEMI_SYSC_MAX_MAPS; i++) {
			if (!linkedsemi_sysc_maps[i].base) {
				slot = &linkedsemi_sysc_maps[i];
				break;
			}
		}
		if (!slot) {
			mutex_unlock(&linkedsemi_sysc_mutex);
			return ERR_PTR(-ENOMEM);
		}
		base = ioremap(start, size);
		if (!base) {
			mutex_unlock(&linkedsemi_sysc_mutex);
			return ERR_PTR(-ENOMEM);
		}
		slot->start = start;
		slot->size = size;
		slot->base = base;
		slot->refs = 1;
	}
	mutex_unlock(&linkedsemi_sysc_mutex);

	ref = kzalloc(sizeof(*ref), GFP_KERNEL);
	if (!ref) {
		linkedsemi_sysc_unmap(start, size);
		return ERR_PTR(-ENOMEM);
	}
	ref->start = start;
	ref->size = size;
	ret = devm_add_action(dev, linkedsemi_sysc_unmap_action, ref);
	if (ret) {
		linkedsemi_sysc_unmap(start, size);
		kfree(ref);
		return ERR_PTR(ret);
	}

	return base;
}
EXPORT_SYMBOL_GPL(linkedsemi_sysc_map_resource);

void __iomem *linkedsemi_sysc_map_phandle(struct device *dev,
					  const char *prop)
{
	struct device_node *np;
	struct resource res;
	int ret;

	np = of_parse_phandle(dev->of_node, prop, 0);
	if (!np) {
		return ERR_PTR(-ENODEV);
	}
	ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (ret) {
		return ERR_PTR(ret);
	}

	return linkedsemi_sysc_map_resource(dev, &res);
}
EXPORT_SYMBOL_GPL(linkedsemi_sysc_map_phandle);

MODULE_DESCRIPTION("Linkedsemi shared system controller register mapping");
MODULE_LICENSE("GPL");
