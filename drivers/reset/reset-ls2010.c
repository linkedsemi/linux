// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/linkedsemi/sysc.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset-controller.h>
#include <linux/spinlock.h>

struct ls2010_reset_domain {
	const char *name;
	u32 rst_off;
	u32 rst_mask;
	u32 pair_set_off;
	u32 pair_clr_off;
	u32 pair_id_base;
	u32 pair_bit_base;
	u32 pair_count;
	u32 nr_resets;
};

struct ls2010_reset {
	struct reset_controller_dev rcdev;
	const struct ls2010_reset_domain *domain;
	struct regmap *base;
	struct regmap *base_top;
	struct clk *clk;
	spinlock_t *lock;
	u32 rst_off;
	u32 rst_mask;
	u32 pair_set_off;
	u32 pair_clr_off;
	u32 pair_id_base;
	u32 pair_bit_base;
	u32 pair_count;
};

struct ls2010_reset_reg {
	struct regmap *map;
	u32 off;
	u32 clr_off;
	u32 bit;
	bool pair;
};

#define LS2010_AGGR_AXI_TOP_RST_OFF	0xac
#define LS2010_AGGR_AXI_TOP_RST_BIT	5
#define LS2010_AGGR_AHB_TOP_RST_OFF	0xbc
#define LS2010_AGGR_AHB_TOP_RST_BIT	1

#define LS2010_PIPE_RESET_AXI_TOP	23
#define LS2010_PIPE_RESET_AHB_TOP	24

static const struct ls2010_reset_domain ls2010_cpu0_reset_data = {
	.name = "cpu0",
	.rst_off = 0x120,
	.rst_mask = GENMASK(26, 0),
	.pair_set_off = 0x138,
	.pair_clr_off = 0x13c,
	.pair_id_base = 27,
	.pair_bit_base = 10,
	.pair_count = 4,
	.nr_resets = 31,
};

static const struct ls2010_reset_domain ls2010_cpu1_reset_data = {
	.name = "cpu1",
	.rst_off = 0x84,
	.rst_mask = GENMASK(9, 0),
	.nr_resets = 10,
};

static const struct ls2010_reset_domain ls2010_ddr_reset_data = {
	.name = "ddr",
	.rst_off = 0x3c,
	.rst_mask = GENMASK(4, 0),
	.nr_resets = 5,
};

static const struct ls2010_reset_domain ls2010_periph_reset_data = {
	.name = "periph",
	.rst_off = 0x180,
	.rst_mask = GENMASK(5, 0),
	.pair_set_off = 0x78,
	.pair_clr_off = 0x7c,
	.pair_id_base = 6,
	.pair_bit_base = 5,
	.pair_count = 12,
	.nr_resets = 18,
};

static const struct ls2010_reset_domain ls2010_pipe_reset_data = {
	.name = "pipe",
	.rst_off = 0x110,
	.rst_mask = GENMASK(22, 0),
	.nr_resets = 25,
};

static inline struct ls2010_reset *to_ls2010_reset(struct reset_controller_dev *rcdev)
{
	return container_of(rcdev, struct ls2010_reset, rcdev);
}

static int ls2010_reset_resolve(struct ls2010_reset *rst, unsigned long id,
				struct ls2010_reset_reg *reg)
{
	if (rst->domain == &ls2010_pipe_reset_data &&
	    id == LS2010_PIPE_RESET_AXI_TOP) {
		if (!rst->base_top) {
			return -EINVAL;
		}
		reg->map = rst->base_top;
		reg->off = LS2010_AGGR_AXI_TOP_RST_OFF;
		reg->clr_off = LS2010_AGGR_AXI_TOP_RST_OFF;
		reg->bit = BIT(LS2010_AGGR_AXI_TOP_RST_BIT);
		reg->pair = false;
		return 0;
	}
	if (rst->domain == &ls2010_pipe_reset_data &&
	    id == LS2010_PIPE_RESET_AHB_TOP) {
		if (!rst->base_top) {
			return -EINVAL;
		}
		reg->map = rst->base_top;
		reg->off = LS2010_AGGR_AHB_TOP_RST_OFF;
		reg->clr_off = LS2010_AGGR_AHB_TOP_RST_OFF;
		reg->bit = BIT(LS2010_AGGR_AHB_TOP_RST_BIT);
		reg->pair = false;
		return 0;
	}
	if (rst->pair_count && id >= rst->pair_id_base &&
	    id < rst->pair_id_base + rst->pair_count) {
		reg->map = rst->base;
		reg->off = rst->pair_set_off;
		reg->clr_off = rst->pair_clr_off;
		reg->bit = BIT(rst->pair_bit_base + id - rst->pair_id_base);
		reg->pair = true;
		return 0;
	}
	if (id >= BITS_PER_TYPE(rst->rst_mask) || !(rst->rst_mask & BIT(id))) {
		return -EINVAL;
	}
	reg->map = rst->base;
	reg->off = rst->rst_off;
	reg->clr_off = rst->rst_off;
	reg->bit = BIT(id);
	reg->pair = false;
	return 0;
}

static int ls2010_reset_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct ls2010_reset *rst = to_ls2010_reset(rcdev);
	struct ls2010_reset_reg reg;
	unsigned long flags;
	int ret;

	ret = ls2010_reset_resolve(rst, id, &reg);
	if (ret) {
		return ret;
	}

	spin_lock_irqsave(rst->lock, flags);
	if (reg.pair) {
		ret = regmap_write(reg.map, reg.clr_off, reg.bit);
	} else {
		ret = regmap_update_bits(reg.map, reg.off, reg.bit, 0);
	}
	spin_unlock_irqrestore(rst->lock, flags);
	return ret;
}

static int ls2010_reset_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct ls2010_reset *rst = to_ls2010_reset(rcdev);
	struct ls2010_reset_reg reg;
	unsigned long flags;
	int ret;

	ret = ls2010_reset_resolve(rst, id, &reg);
	if (ret) {
		return ret;
	}

	spin_lock_irqsave(rst->lock, flags);
	if (reg.pair) {
		ret = regmap_write(reg.map, reg.off, reg.bit);
	} else {
		ret = regmap_update_bits(reg.map, reg.off, reg.bit, reg.bit);
	}
	spin_unlock_irqrestore(rst->lock, flags);
	return ret;
}

static int ls2010_reset_status(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct ls2010_reset *rst = to_ls2010_reset(rcdev);
	struct ls2010_reset_reg reg;
	u32 val;
	int ret;

	ret = ls2010_reset_resolve(rst, id, &reg);
	if (ret) {
		return ret;
	}

	ret = regmap_read(reg.map, reg.off, &val);
	if (ret) {
		return ret;
	}
	return !(val & reg.bit);
}

static const struct reset_control_ops ls2010_reset_ops = {
	.assert = ls2010_reset_assert,
	.deassert = ls2010_reset_deassert,
	.status = ls2010_reset_status,
};

static void ls2010_reset_clk_disable(void *data)
{
	clk_disable_unprepare(data);
}

static int ls2010_reset_probe(struct platform_device *pdev)
{
	const struct ls2010_reset_domain *domain;
	struct ls2010_reset *rst;
	const char *sys_prop;
	int ret;

	domain = device_get_match_data(&pdev->dev);
	if (!domain) {
		return -ENODEV;
	}

	rst = devm_kzalloc(&pdev->dev, sizeof(*rst), GFP_KERNEL);
	if (!rst) {
		return -ENOMEM;
	}
	rst->domain = domain;
	if (domain == &ls2010_cpu0_reset_data) {
		sys_prop = "linkedsemi,cpu0-sys";
	} else if (domain == &ls2010_cpu1_reset_data) {
		sys_prop = "linkedsemi,cpu1-sys";
	} else if (domain == &ls2010_ddr_reset_data) {
		sys_prop = "linkedsemi,ddr-sys";
	} else if (domain == &ls2010_periph_reset_data) {
		sys_prop = "linkedsemi,periph-sys";
	} else {
		sys_prop = "linkedsemi,pipe-sys";
	}

	rst->base = syscon_regmap_lookup_by_phandle(pdev->dev.of_node, sys_prop);
	if (IS_ERR(rst->base)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(rst->base),
				     "failed to look up %s regmap\n", sys_prop);
	}
	if (domain == &ls2010_pipe_reset_data) {
		rst->base_top = syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							       "linkedsemi,aggr-sys");
		if (IS_ERR(rst->base_top)) {
			return dev_err_probe(&pdev->dev, PTR_ERR(rst->base_top),
					     "failed to look up linkedsemi,aggr-sys regmap\n");
		}
	}

	rst->clk = devm_clk_get_optional(&pdev->dev, "apb");
	if (IS_ERR(rst->clk)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(rst->clk),
				     "failed to get reset clock\n");
	}
	if (rst->clk) {
		ret = clk_prepare_enable(rst->clk);
		if (ret) {
			return dev_err_probe(&pdev->dev, ret,
					     "failed to enable reset clock\n");
		}
		ret = devm_add_action_or_reset(&pdev->dev,
					       ls2010_reset_clk_disable,
					       rst->clk);
		if (ret) {
			return ret;
		}
	}

	rst->lock = linkedsemi_sysc_lock();
	rst->rst_off = domain->rst_off;
	rst->rst_mask = domain->rst_mask;
	rst->pair_set_off = domain->pair_set_off;
	rst->pair_clr_off = domain->pair_clr_off;
	rst->pair_id_base = domain->pair_id_base;
	rst->pair_bit_base = domain->pair_bit_base;
	rst->pair_count = domain->pair_count;
	rst->rcdev.owner = THIS_MODULE;
	rst->rcdev.ops = &ls2010_reset_ops;
	rst->rcdev.dev = &pdev->dev;
	rst->rcdev.of_node = pdev->dev.of_node;
	rst->rcdev.nr_resets = domain->nr_resets;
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
