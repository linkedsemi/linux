// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bits.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset-controller.h>
#include <dt-bindings/reset/linkedsemi,ls2010-reset.h>

struct ls2010_reset_domain {
	u32 rst_off;
	u32 rst_clr_off;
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
	struct regmap *cpu1_base;
};

struct ls2010_reset_reg {
	struct regmap *map;
	u32 off;
	u32 clr_off;
	u32 bit;
	bool pair;
};

#define LS2010_PIPE_AXI_TOP_RST_SET_OFF	0x164
#define LS2010_PIPE_AXI_TOP_RST_CLR_OFF	0x168
#define LS2010_PIPE_AXI_TOP_RST_BIT	5
#define LS2010_PIPE_AHB_TOP_RST_SET_OFF	0x174
#define LS2010_PIPE_AHB_TOP_RST_CLR_OFF	0x178
#define LS2010_PIPE_AHB_TOP_RST_BIT	1

#define LS2010_CPU0_RESET_OFF		0x120
#define LS2010_CPU0_RESET_CLR_OFF	0x124
#define LS2010_CPU0_RESET_MASK		GENMASK(26, 0)
#define LS2010_CPU0_PAIR_SET_OFF	0x138
#define LS2010_CPU0_PAIR_CLR_OFF	0x13c
#define LS2010_CPU0_PAIR_ID_BASE	27
#define LS2010_CPU0_PAIR_BIT_BASE	10
#define LS2010_CPU0_PAIR_COUNT		4
#define LS2010_CPU0_SGETH0_AHB_TOP_SET_OFF	0x338
#define LS2010_CPU0_SGETH0_AHB_TOP_CLR_OFF	0x33c
#define LS2010_CPU0_SGETH0_AHB_TOP_BIT		2
#define LS2010_CPU0_SGETH0_PLL_TOP_SET_OFF	0x340
#define LS2010_CPU0_SGETH0_PLL_TOP_CLR_OFF	0x344
#define LS2010_CPU0_SGETH0_PLL_TOP_BIT		8
#define LS2010_CPU0_NR_RESETS			33

#define LS2010_CPU1_RESET_OFF		0x84
#define LS2010_CPU1_RESET_CLR_OFF	0x88
#define LS2010_CPU1_RESET_MASK		GENMASK(9, 0)
#define LS2010_CPU1_NR_RESETS		10

#define LS2010_DDR_RESET_OFF		0x3c
#define LS2010_DDR_RESET_CLR_OFF	0x40
#define LS2010_DDR_RESET_MASK		GENMASK(4, 0)
#define LS2010_DDR_NR_RESETS		5

#define LS2010_PERIPH_RESET_OFF		0x180
#define LS2010_PERIPH_RESET_MASK	GENMASK(5, 0)
#define LS2010_PERIPH_PAIR_SET_OFF	0x78
#define LS2010_PERIPH_PAIR_CLR_OFF	0x7c
#define LS2010_PERIPH_PAIR_ID_BASE	6
#define LS2010_PERIPH_PAIR_BIT_BASE	5
#define LS2010_PERIPH_PAIR_COUNT	12
#define LS2010_PERIPH_ETH0_AXI_TOP_SET_OFF	0x70
#define LS2010_PERIPH_ETH0_AXI_TOP_CLR_OFF	0x74
#define LS2010_PERIPH_ETH0_AXI_TOP_BIT		5
#define LS2010_PERIPH_ETH0_AHB_TOP_SET_OFF	0x88
#define LS2010_PERIPH_ETH0_AHB_TOP_CLR_OFF	0x8c
#define LS2010_PERIPH_ETH0_AHB_TOP_BIT		1
#define LS2010_PERIPH_NR_RESETS			20

#define LS2010_PIPE_RESET_OFF		0x110
#define LS2010_PIPE_RESET_MASK		GENMASK(22, 0)
#define LS2010_PIPE_NR_RESETS		25

static const struct ls2010_reset_domain ls2010_cpu0_reset_data = {
	.rst_off = LS2010_CPU0_RESET_OFF,
	.rst_clr_off = LS2010_CPU0_RESET_CLR_OFF,
	.rst_mask = LS2010_CPU0_RESET_MASK,
	.pair_set_off = LS2010_CPU0_PAIR_SET_OFF,
	.pair_clr_off = LS2010_CPU0_PAIR_CLR_OFF,
	.pair_id_base = LS2010_CPU0_PAIR_ID_BASE,
	.pair_bit_base = LS2010_CPU0_PAIR_BIT_BASE,
	.pair_count = LS2010_CPU0_PAIR_COUNT,
	.nr_resets = LS2010_CPU0_NR_RESETS,
};

static const struct ls2010_reset_domain ls2010_cpu1_reset_data = {
	.rst_off = LS2010_CPU1_RESET_OFF,
	.rst_clr_off = LS2010_CPU1_RESET_CLR_OFF,
	.rst_mask = LS2010_CPU1_RESET_MASK,
	.nr_resets = LS2010_CPU1_NR_RESETS,
};

static const struct ls2010_reset_domain ls2010_ddr_reset_data = {
	.rst_off = LS2010_DDR_RESET_OFF,
	.rst_clr_off = LS2010_DDR_RESET_CLR_OFF,
	.rst_mask = LS2010_DDR_RESET_MASK,
	.nr_resets = LS2010_DDR_NR_RESETS,
};

static const struct ls2010_reset_domain ls2010_periph_reset_data = {
	.rst_off = LS2010_PERIPH_RESET_OFF,
	.rst_mask = LS2010_PERIPH_RESET_MASK,
	.pair_set_off = LS2010_PERIPH_PAIR_SET_OFF,
	.pair_clr_off = LS2010_PERIPH_PAIR_CLR_OFF,
	.pair_id_base = LS2010_PERIPH_PAIR_ID_BASE,
	.pair_bit_base = LS2010_PERIPH_PAIR_BIT_BASE,
	.pair_count = LS2010_PERIPH_PAIR_COUNT,
	.nr_resets = LS2010_PERIPH_NR_RESETS,
};

static const struct ls2010_reset_domain ls2010_pipe_reset_data = {
	.rst_off = LS2010_PIPE_RESET_OFF,
	.rst_mask = LS2010_PIPE_RESET_MASK,
	.nr_resets = LS2010_PIPE_NR_RESETS,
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
		reg->map = rst->base;
		reg->off = LS2010_PIPE_AXI_TOP_RST_SET_OFF;
		reg->clr_off = LS2010_PIPE_AXI_TOP_RST_CLR_OFF;
		reg->bit = BIT(LS2010_PIPE_AXI_TOP_RST_BIT);
		reg->pair = true;
		return 0;
	}
	if (rst->domain == &ls2010_pipe_reset_data &&
	    id == LS2010_PIPE_RESET_AHB_TOP) {
		reg->map = rst->base;
		reg->off = LS2010_PIPE_AHB_TOP_RST_SET_OFF;
		reg->clr_off = LS2010_PIPE_AHB_TOP_RST_CLR_OFF;
		reg->bit = BIT(LS2010_PIPE_AHB_TOP_RST_BIT);
		reg->pair = true;
		return 0;
	}
	if (rst->domain == &ls2010_periph_reset_data &&
	    id == LS2010_PERIPH_RESET_ETH0_AXI_TOP) {
		reg->map = rst->base;
		reg->off = LS2010_PERIPH_ETH0_AXI_TOP_SET_OFF;
		reg->clr_off = LS2010_PERIPH_ETH0_AXI_TOP_CLR_OFF;
		reg->bit = BIT(LS2010_PERIPH_ETH0_AXI_TOP_BIT);
		reg->pair = true;
		return 0;
	}
	if (rst->domain == &ls2010_periph_reset_data &&
	    id == LS2010_PERIPH_RESET_ETH0_AHB_TOP) {
		reg->map = rst->base;
		reg->off = LS2010_PERIPH_ETH0_AHB_TOP_SET_OFF;
		reg->clr_off = LS2010_PERIPH_ETH0_AHB_TOP_CLR_OFF;
		reg->bit = BIT(LS2010_PERIPH_ETH0_AHB_TOP_BIT);
		reg->pair = true;
		return 0;
	}
	if (rst->domain == &ls2010_cpu0_reset_data &&
	    id == LS2010_CPU0_RESET_SGETH0_AHB_TOP) {
		reg->map = rst->cpu1_base;
		reg->off = LS2010_CPU0_SGETH0_AHB_TOP_SET_OFF;
		reg->clr_off = LS2010_CPU0_SGETH0_AHB_TOP_CLR_OFF;
		reg->bit = BIT(LS2010_CPU0_SGETH0_AHB_TOP_BIT);
		reg->pair = true;
		return 0;
	}
	if (rst->domain == &ls2010_cpu0_reset_data &&
	    id == LS2010_CPU0_RESET_SGETH0_PLL_TOP) {
		reg->map = rst->cpu1_base;
		reg->off = LS2010_CPU0_SGETH0_PLL_TOP_SET_OFF;
		reg->clr_off = LS2010_CPU0_SGETH0_PLL_TOP_CLR_OFF;
		reg->bit = BIT(LS2010_CPU0_SGETH0_PLL_TOP_BIT);
		reg->pair = true;
		return 0;
	}
	if (rst->domain->pair_count && id >= rst->domain->pair_id_base &&
	    id < rst->domain->pair_id_base + rst->domain->pair_count) {
		reg->map = rst->base;
		reg->off = rst->domain->pair_set_off;
		reg->clr_off = rst->domain->pair_clr_off;
		reg->bit = BIT(rst->domain->pair_bit_base +
			       id - rst->domain->pair_id_base);
		reg->pair = true;
		return 0;
	}
	if (id >= BITS_PER_TYPE(rst->domain->rst_mask) ||
	    !(rst->domain->rst_mask & BIT(id))) {
		return -EINVAL;
	}
	reg->map = rst->base;
	reg->off = rst->domain->rst_off;
	reg->clr_off = rst->domain->rst_clr_off ?
		       rst->domain->rst_clr_off :
		       rst->domain->rst_off;
	reg->bit = BIT(id);
	reg->pair = rst->domain->rst_clr_off != 0;
	return 0;
}

static int ls2010_reset_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct ls2010_reset *rst = to_ls2010_reset(rcdev);
	struct ls2010_reset_reg reg;
	int ret;

	ret = ls2010_reset_resolve(rst, id, &reg);
	if (ret) {
		return ret;
	}

	if (reg.pair) {
		ret = regmap_write(reg.map, reg.clr_off, reg.bit);
	} else {
		ret = regmap_update_bits(reg.map, reg.off, reg.bit, 0);
	}
	return ret;
}

static int ls2010_reset_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct ls2010_reset *rst = to_ls2010_reset(rcdev);
	struct ls2010_reset_reg reg;
	int ret;

	ret = ls2010_reset_resolve(rst, id, &reg);
	if (ret) {
		return ret;
	}

	if (reg.pair) {
		ret = regmap_write(reg.map, reg.off, reg.bit);
	} else {
		ret = regmap_update_bits(reg.map, reg.off, reg.bit, reg.bit);
	}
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

static int ls2010_reset_probe(struct platform_device *pdev)
{
	const struct ls2010_reset_domain *domain;
	struct ls2010_reset *rst;
	const char *sys_prop;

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

	if (domain == &ls2010_cpu0_reset_data) {
		rst->cpu1_base = syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
								 "linkedsemi,cpu1-sys");
		if (IS_ERR(rst->cpu1_base)) {
			return dev_err_probe(&pdev->dev, PTR_ERR(rst->cpu1_base),
					     "missing linkedsemi,cpu1-sys\n");
		}
	}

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
