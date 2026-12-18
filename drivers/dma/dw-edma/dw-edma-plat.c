// SPDX-License-Identifier: GPL-2.0
/*
 * Synopsys DesignWare eDMA platform driver
 */

#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/dma/edma.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_dma.h>
#include <linux/platform_device.h>
#include <linux/property.h>

#include "dw-edma-core.h"

#define DW_EDMA_PLAT_LL_SIZE	PAGE_SIZE

static int dw_edma_plat_irq_vector(struct device *dev, unsigned int nr)
{
	struct platform_device *pdev = to_platform_device(dev);
	char name[16];
	int irq;

	if (nr >= EDMA_MAX_WR_CH + EDMA_MAX_RD_CH)
		return -EINVAL;

	/*
	 * A single "dma" interrupt is shared by all the channels, otherwise
	 * the per-channel interrupts are named "dma0" .. "dmaN", with the
	 * write channels placed before the read ones.
	 */
	irq = platform_get_irq_byname_optional(pdev, "dma");
	if (irq > 0)
		return irq;

	snprintf(name, sizeof(name), "dma%u", nr);
	irq = platform_get_irq_byname_optional(pdev, name);
	if (irq > 0)
		return irq;

	return platform_get_irq(pdev, nr);
}

static const struct dw_edma_plat_ops dw_edma_plat_ops = {
	.irq_vector = dw_edma_plat_irq_vector,
};

static struct dma_chan *
dw_edma_plat_of_xlate(struct of_phandle_args *dma_spec, struct of_dma *ofdma)
{
	struct dw_edma_chip *chip = ofdma->of_dma_data;
	struct dw_edma *dw = chip->dw;
	struct dma_chan *chan;
	unsigned int ch;

	if (dma_spec->args_count != 1)
		return NULL;

	/*
	 * Channel number is in the eDMA end-to-end order: write (Tx)
	 * channels come first, followed by the read (Rx) channels.
	 * With 8 write and 8 read channels, 0-7 are write channels and
	 * 8-15 are read channels.
	 */
	ch = dma_spec->args[0];
	if (ch >= dw->wr_ch_cnt + dw->rd_ch_cnt)
		return NULL;

	chan = &dw->chan[ch].vc.chan;

	return dma_get_slave_channel(chan);
}

static int dw_edma_plat_alloc_ll(struct dw_edma_chip *chip)
{
	struct device *dev = chip->dev;
	struct dw_edma_region *ll;
	dma_addr_t paddr;
	int i;

	for (i = 0; i < chip->ll_wr_cnt; i++) {
		ll = &chip->ll_region_wr[i];
		ll->sz = DW_EDMA_PLAT_LL_SIZE;
		ll->vaddr.mem = dmam_alloc_coherent(dev, ll->sz, &paddr,
						    GFP_KERNEL);
		if (!ll->vaddr.mem)
			return -ENOMEM;

		ll->paddr = paddr;
	}

	for (i = 0; i < chip->ll_rd_cnt; i++) {
		ll = &chip->ll_region_rd[i];
		ll->sz = DW_EDMA_PLAT_LL_SIZE;
		ll->vaddr.mem = dmam_alloc_coherent(dev, ll->sz, &paddr,
						    GFP_KERNEL);
		if (!ll->vaddr.mem)
			return -ENOMEM;

		ll->paddr = paddr;
	}

	return 0;
}

static int dw_edma_plat_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dw_edma_chip *chip;
	u32 wr_ch_cnt, rd_ch_cnt;
	int nr_irqs, ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = dev;

	chip->reg_base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(chip->reg_base))
		return PTR_ERR(chip->reg_base);

	ret = device_property_read_u32(dev, "dma-wr-channels", &wr_ch_cnt);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to read dma-wr-channels\n");

	ret = device_property_read_u32(dev, "dma-rd-channels", &rd_ch_cnt);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to read dma-rd-channels\n");

	if (!wr_ch_cnt || wr_ch_cnt > EDMA_MAX_WR_CH ||
	    !rd_ch_cnt || rd_ch_cnt > EDMA_MAX_RD_CH)
		return dev_err_probe(dev, -EINVAL,
				     "invalid channel counts: write=%u, read=%u\n",
				     wr_ch_cnt, rd_ch_cnt);

	nr_irqs = platform_irq_count(pdev);
	if (nr_irqs < 0)
		return dev_err_probe(dev, nr_irqs,
				     "failed to count interrupts\n");
	if (!nr_irqs)
		return dev_err_probe(dev, -EINVAL, "no interrupts defined\n");
	if (nr_irqs > wr_ch_cnt + rd_ch_cnt)
		return dev_err_probe(dev, -EINVAL,
				     "too many interrupts: %d for %u channels\n",
				     nr_irqs, wr_ch_cnt + rd_ch_cnt);

	chip->nr_irqs = nr_irqs;
	chip->ops = &dw_edma_plat_ops;
	chip->mf = EDMA_MF_HDMA_NATIVE;
	chip->flags = DW_EDMA_CHIP_LOCAL;
	chip->ll_wr_cnt = wr_ch_cnt;
	chip->ll_rd_cnt = rd_ch_cnt;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));

	if (ret)
		return dev_err_probe(dev, ret, "failed to set DMA mask\n");

	ret = dw_edma_plat_alloc_ll(chip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to allocate LLP memory\n");

	ret = dw_edma_probe(chip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to probe eDMA\n");

	ret = of_dma_controller_register(dev->of_node,
					 dw_edma_plat_of_xlate, chip);
	if (ret) {
		dw_edma_remove(chip);
		return dev_err_probe(dev, ret,
				     "failed to register OF DMA controller\n");
	}

	platform_set_drvdata(pdev, chip);

	dev_info(dev, "eDMA HDMA native: %u write, %u read channels, %d IRQs\n",
		 wr_ch_cnt, rd_ch_cnt, nr_irqs);

	return 0;
}

static void dw_edma_plat_remove(struct platform_device *pdev)
{
	struct dw_edma_chip *chip = platform_get_drvdata(pdev);
	int ret;

	of_dma_controller_free(pdev->dev.of_node);

	ret = dw_edma_remove(chip);
	if (ret)
		dev_warn(&pdev->dev, "failed to remove eDMA: %d\n", ret);
}

static const struct of_device_id dw_edma_plat_of_match[] = {
	{ .compatible = "linkedsemi,dw-edma" },
	{ }
};
MODULE_DEVICE_TABLE(of, dw_edma_plat_of_match);

static struct platform_driver dw_edma_plat_driver = {
	.probe = dw_edma_plat_probe,
	.remove = dw_edma_plat_remove,
	.driver = {
		.name = "dw-edma-plat",
		.of_match_table = dw_edma_plat_of_match,
	},
};
module_platform_driver(dw_edma_plat_driver);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("linkedsemi pcie dma platform driver");
