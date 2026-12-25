// SPDX-License-Identifier: GPL-2.0
/*
 * Linkedsemi LS2010 PCIe helper functions
 *
 * The DMA channels are obtained from the pcie0_dma/pcie1_dma
 * controllers described in the device tree through dma_request_chan(),
 * using the consumer node's "dmas" and "dma-names" properties. The MSI
 * helpers read the target address and data from syscon registers and
 * raise interrupts by writing the data to the mapped target address.
 */

#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dmaengine.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/limits.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/types.h>

#include "linkedsemi-pcie-helper.h"

#define LS_PCIE_ATU_MAX_REGIONS			32
#define LS_PCIE_ATU_REGION_STRIDE		0x200
#define LS_PCIE_ATU_INBOUND_OFFSET		0x100

#define LS_PCIE_ATU_REGION_CTRL1		0x000
#define LS_PCIE_ATU_REGION_CTRL2		0x004
#define LS_PCIE_ATU_LOWER_BASE			0x008
#define LS_PCIE_ATU_UPPER_BASE			0x00c
#define LS_PCIE_ATU_LIMIT			0x010
#define LS_PCIE_ATU_LOWER_TARGET		0x014
#define LS_PCIE_ATU_UPPER_TARGET		0x018
#define LS_PCIE_ATU_UPPER_LIMIT			0x020

#define LS_PCIE_ATU_ENABLE			BIT(31)
#define LS_PCIE_ATU_INCREASE_REGION_SIZE	BIT(13)
#define LS_PCIE_ATU_FUNC_NUM_SHIFT		20
#define LS_PCIE_ATU_OUTBOUND_HEADER_SUBSTITUTE_EN	BIT(23)
#define LS_PCIE_ATU_OUTBOUND_DMA_BYPASS		BIT(27)
#define LS_PCIE_ATU_OUTBOUND_TAG_MASK		GENMASK(15, 8)
#define LS_PCIE_ATU_OUTBOUND_TAG_SHIFT		8
#define LS_PCIE_ATU_OUTBOUND_TAG_SUBSTITUTE_EN	BIT(16)

#define LS_PCIE_ATU_TYPE_MSG			0x10

int linkedsemi_pcie_atu_info_init(struct device *dev,
				  struct pcie_atu_info *info,
				  const char *propname)
{
	unsigned int args[2];
	struct regmap *syscon_atu;
	struct device_node *np;
	int ret;

	if (!dev || !info || !propname || !dev->of_node)
		return -EINVAL;

	np = dev->of_node;

	syscon_atu = syscon_regmap_lookup_by_phandle_args(np, propname, 2,
							  args);
	if (IS_ERR(syscon_atu)) {
		ret = PTR_ERR(syscon_atu);
		return dev_err_probe(dev, ret,
				     "failed to get %s syscon\n", propname);
	}

	if (args[0] > U8_MAX || args[1] > 1)
		return dev_err_probe(dev, -EINVAL,
				     "invalid ATU info in %s\n", propname);

	info->syscon_atu = syscon_atu;
	info->atu_idx = args[0];
	info->inbound = args[1];

	return 0;
}
EXPORT_SYMBOL_GPL(linkedsemi_pcie_atu_info_init);

static int linkedsemi_pcie_atu_program(struct pcie_atu_info *info,
				       u32 ctrl1, u32 ctrl2,
				       u64 base_addr, u64 limit_addr,
				       u64 target_addr)
{
	struct regmap *map;
	unsigned int base;
	int ret;

	if (!info || !info->syscon_atu ||
	    info->atu_idx >= LS_PCIE_ATU_MAX_REGIONS)
		return -EINVAL;

	map = info->syscon_atu;
	base = info->atu_idx * LS_PCIE_ATU_REGION_STRIDE;
	if (info->inbound)
		base += LS_PCIE_ATU_INBOUND_OFFSET;

	ret = regmap_write(map, base + LS_PCIE_ATU_REGION_CTRL2, 0);
	if (ret)
		return ret;
	ret = regmap_write(map, base + LS_PCIE_ATU_LOWER_BASE,
			   lower_32_bits(base_addr));
	if (ret)
		return ret;
	ret = regmap_write(map, base + LS_PCIE_ATU_UPPER_BASE,
			   upper_32_bits(base_addr));
	if (ret)
		return ret;
	ret = regmap_write(map, base + LS_PCIE_ATU_LIMIT,
			   lower_32_bits(limit_addr));
	if (ret)
		return ret;
	ret = regmap_write(map, base + LS_PCIE_ATU_LOWER_TARGET,
			   lower_32_bits(target_addr));
	if (ret)
		return ret;
	ret = regmap_write(map, base + LS_PCIE_ATU_UPPER_TARGET,
			   upper_32_bits(target_addr));
	if (ret)
		return ret;
	ret = regmap_write(map, base + LS_PCIE_ATU_UPPER_LIMIT,
			   upper_32_bits(limit_addr));
	if (ret)
		return ret;
	ret = regmap_write(map, base + LS_PCIE_ATU_REGION_CTRL1, ctrl1);
	if (ret)
		return ret;

	return regmap_write(map, base + LS_PCIE_ATU_REGION_CTRL2, ctrl2);
}

int linkedsemi_pcie_atu_config_inbound(struct pcie_atu_info *info,
				       u32 ctrl1, u32 ctrl2,
				       u64 target_addr, u64 base_addr,
				       u64 limit_addr)
{
	if (!info || !info->inbound)
		return -EINVAL;

	return linkedsemi_pcie_atu_program(info, ctrl1,
					   ctrl2 | LS_PCIE_ATU_ENABLE,
					   base_addr, limit_addr, target_addr);
}
EXPORT_SYMBOL_GPL(linkedsemi_pcie_atu_config_inbound);

int linkedsemi_pcie_atu_config_outbound(struct pcie_atu_info *info,
					u8 function, u32 type, u8 code,
					u64 local_addr, u64 pcie_addr,
					u64 size)
{
	u64 limit_addr;
	u32 ctrl1, ctrl2;

	if (!info || info->inbound || !size || function > 7)
		return -EINVAL;

	limit_addr = local_addr + size - 1;
	if (limit_addr < local_addr)
		return -EINVAL;

	ctrl1 = type | ((u32)function << LS_PCIE_ATU_FUNC_NUM_SHIFT);
	if (upper_32_bits(limit_addr) > upper_32_bits(local_addr))
		ctrl1 |= LS_PCIE_ATU_INCREASE_REGION_SIZE;

	ctrl2 = LS_PCIE_ATU_ENABLE;
	if (type & LS_PCIE_ATU_TYPE_MSG)
		ctrl2 |= LS_PCIE_ATU_OUTBOUND_HEADER_SUBSTITUTE_EN | code;
	else
		ctrl2 |= LS_PCIE_ATU_OUTBOUND_DMA_BYPASS;

	return linkedsemi_pcie_atu_program(info, ctrl1, ctrl2, local_addr,
					   limit_addr, pcie_addr);
}
EXPORT_SYMBOL_GPL(linkedsemi_pcie_atu_config_outbound);

int linkedsemi_pcie_atu_update_outbound_msg(struct pcie_atu_info *info,
					    u32 type, u64 target_addr, u8 tag)
{
	struct regmap *map;
	unsigned int base;
	u32 ctrl1, ctrl2;
	int ret;

	if (!info || !info->syscon_atu || info->inbound ||
	    info->atu_idx >= LS_PCIE_ATU_MAX_REGIONS)
		return -EINVAL;

	map = info->syscon_atu;
	base = info->atu_idx * LS_PCIE_ATU_REGION_STRIDE;

	ret = regmap_read(map, base + LS_PCIE_ATU_REGION_CTRL1, &ctrl1);
	if (ret)
		return ret;
	ctrl1 = (ctrl1 & ~0x1f) | (type & 0x1f);
	ret = regmap_write(map, base + LS_PCIE_ATU_REGION_CTRL1, ctrl1);
	if (ret)
		return ret;

	ret = regmap_write(map, base + LS_PCIE_ATU_LOWER_TARGET,
			   lower_32_bits(target_addr));
	if (ret)
		return ret;
	ret = regmap_write(map, base + LS_PCIE_ATU_UPPER_TARGET,
			   upper_32_bits(target_addr));
	if (ret)
		return ret;

	ret = regmap_read(map, base + LS_PCIE_ATU_REGION_CTRL2, &ctrl2);
	if (ret)
		return ret;
	ctrl2 &= ~(LS_PCIE_ATU_OUTBOUND_TAG_MASK |
		   LS_PCIE_ATU_OUTBOUND_TAG_SUBSTITUTE_EN);
	/*
	 * Tag 0 is a legal PCIe tag. Always enable substitution so the
	 * caller-supplied tag (including 0) is what reaches the TLP header;
	 * otherwise the DMA engine's default tag is used for tag 0.
	 */
	ctrl2 |= ((u32)tag << LS_PCIE_ATU_OUTBOUND_TAG_SHIFT) |
		 LS_PCIE_ATU_OUTBOUND_TAG_SUBSTITUTE_EN;

	return regmap_write(map, base + LS_PCIE_ATU_REGION_CTRL2, ctrl2);
}
EXPORT_SYMBOL_GPL(linkedsemi_pcie_atu_update_outbound_msg);

int linkedsemi_pcie_atu_disable(struct pcie_atu_info *info)
{
	unsigned int base;

	if (!info || !info->syscon_atu ||
	    info->atu_idx >= LS_PCIE_ATU_MAX_REGIONS)
		return -EINVAL;

	base = info->atu_idx * LS_PCIE_ATU_REGION_STRIDE;
	if (info->inbound)
		base += LS_PCIE_ATU_INBOUND_OFFSET;

	return regmap_write(info->syscon_atu,
			    base + LS_PCIE_ATU_REGION_CTRL2, 0);
}
EXPORT_SYMBOL_GPL(linkedsemi_pcie_atu_disable);

int linkedsemi_pcie_msi_info_init(struct device *dev, struct pcie_msi_info *info)
{
	struct regmap *syscon_msi_addr, *syscon_msi_data;
	unsigned int msi_addr_reg_offset, msi_data_reg_offset;
	struct device_node *np;
	int ret;

	if (!dev || !info || !dev->of_node)
		return -EINVAL;

	np = dev->of_node;

	syscon_msi_addr = syscon_regmap_lookup_by_phandle_args(np,
							       "msi-addr-syscon", 1,
							       &msi_addr_reg_offset);
	if (IS_ERR(syscon_msi_addr)) {
		ret = PTR_ERR(syscon_msi_addr);
		return dev_err_probe(dev, ret,
				     "failed to get msi-addr-syscon\n");
	}

	syscon_msi_data = syscon_regmap_lookup_by_phandle_args(np,
							       "msi-data-syscon", 1,
							       &msi_data_reg_offset);
	if (IS_ERR(syscon_msi_data)) {
		ret = PTR_ERR(syscon_msi_data);
		return dev_err_probe(dev, ret,
				     "failed to get msi-data-syscon\n");
	}

	if (msi_addr_reg_offset > U16_MAX || msi_data_reg_offset > U16_MAX)
		return dev_err_probe(dev, -EINVAL,
				     "MSI register offset out of range\n");

	info->syscon_msi_addr = syscon_msi_addr;
	info->msi_addr_reg_offset = msi_addr_reg_offset;
	info->syscon_msi_data = syscon_msi_data;
	info->msi_data_reg_offset = msi_data_reg_offset;

	return 0;
}
EXPORT_SYMBOL_GPL(linkedsemi_pcie_msi_info_init);

int linkedsemi_pcie_msi_raise_irq(struct pcie_msi_info *info)
{
	u32 msi_addr_phys, msi_data;
	int ret;

	if (!info || !info->syscon_msi_addr || !info->syscon_msi_data)
		return -EINVAL;

	ret = regmap_read(info->syscon_msi_addr, info->msi_addr_reg_offset,
			  &msi_addr_phys);
	if (ret)
		return ret;

	if (!msi_addr_phys)
		return 0;

	if (msi_addr_phys != info->msi_addr_phys) {
		if (info->msi_addr_virt)
			iounmap(info->msi_addr_virt);

		info->msi_addr_virt = ioremap(msi_addr_phys, sizeof(msi_data));
		if (!info->msi_addr_virt) {
			info->msi_addr_phys = 0;
			return -ENOMEM;
		}
		info->msi_addr_phys = msi_addr_phys;
	}

	ret = regmap_read(info->syscon_msi_data, info->msi_data_reg_offset,
			  &msi_data);
	if (ret)
		return ret;

	writel(msi_data, info->msi_addr_virt);

	return 0;
}
EXPORT_SYMBOL_GPL(linkedsemi_pcie_msi_raise_irq);

void linkedsemi_pcie_msi_clean_up(struct pcie_msi_info *info)
{
	if (!info)
		return;

	if (info->msi_addr_virt) {
		iounmap(info->msi_addr_virt);
		info->msi_addr_virt = NULL;
	}
	info->msi_addr_phys = 0;
}
EXPORT_SYMBOL_GPL(linkedsemi_pcie_msi_clean_up);

struct dma_chan *linkedsemi_pcie_dma_request_chan_by_name(struct device *dev,
							  const char *name)
{
	struct dma_chan *chan;

	if (!dev || !name)
		return ERR_PTR(-EINVAL);

	chan = dma_request_chan(dev, name);
	if (IS_ERR(chan))
		dev_err_probe(dev, PTR_ERR(chan),
			      "failed to request PCIe DMA %s channel\n", name);

	return chan;
}
EXPORT_SYMBOL_GPL(linkedsemi_pcie_dma_request_chan_by_name);

struct dma_chan *linkedsemi_pcie_dma_request_chan(struct device *dev,
						  bool write)
{
	return linkedsemi_pcie_dma_request_chan_by_name(dev,
							write ? "tx" : "rx");
}
EXPORT_SYMBOL_GPL(linkedsemi_pcie_dma_request_chan);

void linkedsemi_pcie_dma_release_chan(struct dma_chan *chan)
{
	if (IS_ERR_OR_NULL(chan))
		return;

	dmaengine_terminate_sync(chan);
	dma_release_channel(chan);
}
EXPORT_SYMBOL_GPL(linkedsemi_pcie_dma_release_chan);

static void linkedsemi_pcie_dma_complete(void *param)
{
	complete(param);
}

int linkedsemi_pcie_dma_transfer(struct dma_chan *chan, phys_addr_t dst,
				 phys_addr_t src, size_t len,
				 dma_async_tx_callback callback,
				 void *callback_param,
				 struct completion *completion_ptr)
{
	struct dma_device *dma;
	struct dma_slave_config config = {
		.dst_addr = dst,
		.src_addr = src,
	};
	struct dma_slave_caps caps;
	struct dma_async_tx_descriptor *tx;
	dma_cookie_t cookie;
	int ret;

	if (!chan || IS_ERR(chan))
		return -EINVAL;

	dma = chan->device;

	ret = dma_get_slave_caps(chan, &caps);
	if (ret) {
		dev_err(dma->dev, "Failed to get DMA channel capabilities\n");
		return ret;
	}

	if (!(caps.directions & (BIT(DMA_DEV_TO_MEM) | BIT(DMA_MEM_TO_DEV)))) {
		dev_err(dma->dev, "Unsupported DMA channel direction\n");
		return -EINVAL;
	}

	ret = dmaengine_slave_config(chan, &config);
	if (ret) {
		dev_err(dma->dev, "Failed to configure DMA channel\n");
		return ret;
	}

	if (caps.directions & BIT(DMA_DEV_TO_MEM))
		tx = dmaengine_prep_slave_single(chan, dst, len,
						 DMA_DEV_TO_MEM, 0);
	else
		tx = dmaengine_prep_slave_single(chan, src, len,
						 DMA_MEM_TO_DEV, 0);
	if (!tx) {
		dev_err(dma->dev, "Failed to prepare DMA transaction\n");
		return -EIO;
	}

	if (completion_ptr) {
		init_completion(completion_ptr);
		tx->callback = linkedsemi_pcie_dma_complete;
		tx->callback_param = completion_ptr;
	} else {
		tx->callback = callback;
		tx->callback_param = callback_param;
	}

	cookie = dmaengine_submit(tx);
	if (dma_submit_error(cookie)) {
		dev_err(dma->dev, "Failed to submit DMA transaction\n");
		return -EIO;
	}

	dma_async_issue_pending(chan);

	if (completion_ptr)
		wait_for_completion(completion_ptr);

	return 0;
}
EXPORT_SYMBOL_GPL(linkedsemi_pcie_dma_transfer);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("linkedsemi pcie helper");
