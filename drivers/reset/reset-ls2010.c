// SPDX-License-Identifier: GPL-2.0-only
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/reset-controller.h>

struct ls2010_reset_domain {
	const char *name;
	u32 rst_off;
	u32 rst_mask;
};

struct ls2010_reset {
	struct reset_controller_dev rcdev;
	void __iomem *base;
	u32 rst_off;
	u32 rst_mask;
};

static const struct ls2010_reset_domain ls2010_cpu0_reset_data = {
	.name = "cpu0",
	.rst_off = 0x120,
	.rst_mask = GENMASK(26, 0),
};

static const struct ls2010_reset_domain ls2010_cpu1_reset_data = {
	.name = "cpu1",
	.rst_off = 0x84,
	.rst_mask = GENMASK(9, 0),
};

static const struct ls2010_reset_domain ls2010_ddr_reset_data = {
	.name = "ddr",
	.rst_off = 0x3c,
	.rst_mask = GENMASK(4, 0),
};

static const struct ls2010_reset_domain ls2010_periph_reset_data = {
	.name = "periph",
	.rst_off = 0x180,
	.rst_mask = GENMASK(5, 0),
};

static const struct ls2010_reset_domain ls2010_pipe_reset_data = {
	.name = "pipe",
	.rst_off = 0x110,
	.rst_mask = GENMASK(22, 0),
};

static inline struct ls2010_reset *to_ls2010_reset(struct reset_controller_dev *rcdev)
{
	return container_of(rcdev, struct ls2010_reset, rcdev);
}

static int ls2010_reset_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct ls2010_reset *rst = to_ls2010_reset(rcdev);
	u32 val;

	if (!(rst->rst_mask & BIT(id)))
		return -EINVAL;

	val = readl(rst->base + rst->rst_off);
	val &= ~BIT(id);
	writel(val, rst->base + rst->rst_off);
	return 0;
}

static int ls2010_reset_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct ls2010_reset *rst = to_ls2010_reset(rcdev);
	u32 val;

	if (!(rst->rst_mask & BIT(id)))
		return -EINVAL;

	val = readl(rst->base + rst->rst_off);
	val |= BIT(id);
	writel(val, rst->base + rst->rst_off);
	return 0;
}

static int ls2010_reset_status(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct ls2010_reset *rst = to_ls2010_reset(rcdev);
	u32 val;

	if (!(rst->rst_mask & BIT(id)))
		return -EINVAL;

	val = readl(rst->base + rst->rst_off);
	return !(val & BIT(id));
}

static const struct reset_control_ops ls2010_reset_ops = {
	.assert = ls2010_reset_assert,
	.deassert = ls2010_reset_deassert,
	.status = ls2010_reset_status,
};

static int ls2010_reset_probe(struct platform_device *pdev)
{
	const struct ls2010_reset_domain *domain;
	struct ls2010_reset *rst;

	struct resource *res;
	domain = device_get_match_data(&pdev->dev);
	if (!domain)
		return -ENODEV;

	rst = devm_kzalloc(&pdev->dev, sizeof(*rst), GFP_KERNEL);
	if (!rst)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;

	rst->base = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!rst->base)
		return -ENOMEM;

	rst->rst_off = domain->rst_off;
	rst->rst_mask = domain->rst_mask;
	rst->rcdev.owner = THIS_MODULE;
	rst->rcdev.ops = &ls2010_reset_ops;
	rst->rcdev.dev = &pdev->dev;
	rst->rcdev.of_node = pdev->dev.of_node;
	rst->rcdev.nr_resets = fls(domain->rst_mask);

	return devm_reset_controller_register(&pdev->dev, &rst->rcdev);
}

static const struct of_device_id ls2010_reset_match[] = {
	{ .compatible = "linkedsemi,ls2010-cpu0-reset", .data = &ls2010_cpu0_reset_data },
	{ .compatible = "linkedsemi,ls2010-cpu1-reset", .data = &ls2010_cpu1_reset_data },
	{ .compatible = "linkedsemi,ls2010-ddr-reset", .data = &ls2010_ddr_reset_data },
	{ .compatible = "linkedsemi,ls2010-periph-reset", .data = &ls2010_periph_reset_data },
	{ .compatible = "linkedsemi,ls2010-pipe-reset", .data = &ls2010_pipe_reset_data },
	{ }
};
MODULE_DEVICE_TABLE(of, ls2010_reset_match);

static struct platform_driver ls2010_reset_driver = {
	.probe = ls2010_reset_probe,
	.driver = {
		.name = "reset-ls2010",
		.of_match_table = ls2010_reset_match,
	},
};
module_platform_driver(ls2010_reset_driver);

MODULE_DESCRIPTION("LinkedSemi LS2010 reset driver");
MODULE_LICENSE("GPL");
