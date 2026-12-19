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
