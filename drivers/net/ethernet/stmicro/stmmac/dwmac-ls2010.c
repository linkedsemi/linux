// SPDX-License-Identifier: GPL-2.0

#include <linux/bitops.h>
#include <linux/clk-provider.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/stmmac.h>

#include "stmmac_platform.h"

#define LS2010_PERIPH_SYS_ETH0_CTRL		0x5c
#define LS2010_PERIPH_SYS_ETH_DLY_CTRL		0x64
#define LS2010_PERIPH_SYS_CRG_AXI_TOP_RST	0x70
#define LS2010_PERIPH_SYS_CRG_AHB_TOP_RST	0x88
#define LS2010_PERIPH_SYS_SOFT_RST_N		0x180
#define LS2010_PERIPH_SYS_SOFT_RST_N_CLR	0x184
#define LS2010_PERIPH_SYS_CLK_ETH0_RX_SW		0xbc
#define LS2010_PERIPH_SYS_CLK_ETH0_RX_DIV	0xc0
#define LS2010_PERIPH_SYS_CLK_ETH0_RMII_CG	0xdc
#define LS2010_PERIPH_SYS_ETH0_AXI_TOP_BIT	5
#define LS2010_PERIPH_SYS_ETH0_AHB_TOP_BIT	1
#define LS2010_PERIPH_SYS_ETH0_AXI_RST_BIT	5
#define LS2010_PERIPH_SYS_ETH0_AHB_RST_BIT	1
#define LS2010_PERIPH_SYS_ETH0_RMII_RST_BIT	4
#define LS2010_PERIPH_SYS_ETH0_TX_RST_BIT	0
#define LS2010_PERIPH_SYS_ETH0_RX_RST_BIT	2

#define LS2010_CPU1_SYS_DDR_SYS_CFG_REG2	0x27c
#define LS2010_CPU1_SYS_PERIPH_SYS_CFG_REG1	0x28c
#define LS2010_CPU1_SYS_PERIPH_SYS_CFG_REG4	0x298
#define LS2010_CPU1_SYS_TOP_SYS_CFG_REG1	0x29c
#define LS2010_CPU1_SYS_DDR_AXI_DMC_GATE	BIT(12)
#define LS2010_CPU1_SYS_DDR_AXI_SRAM_GATE	BIT(13)
#define LS2010_CPU1_SYS_ETH0_AXI_GATE		16
#define LS2010_CPU1_SYS_ETH0_AHB_GATE		12
#define LS2010_CPU1_SYS_ANA_PIPE_APB_GATE	BIT(12)
#define LS2010_CPU1_SYS_PCIE2_PHY_APB_GATE	BIT(17)

#define LS2010_CPU0_SYS_AHB_TOP_RST		0x158
#define LS2010_CPU0_SYS_PLL_CPU_TOP_RST	0x160
#define LS2010_CPU0_SYS_CFG_REG1		0x190
#define LS2010_CPU0_SYS_CFG_REG2		0x194
#define LS2010_CPU0_SYS_AHB_TOP_RST_BIT	BIT(2)
#define LS2010_CPU0_SYS_PLL_CPU_TOP_RST_BIT	BIT(8)
#define LS2010_CPU0_SYS_SGETH0_AHB_GATE	13
#define LS2010_CPU0_SYS_SGETH0_AXI_GATE	25

#define LS2010_SERDES_ANA_PIPE_BASE		0xa0000000
#define LS2010_SERDES_ANA_PIPE_SIZE		0x1000
#define LS2010_SERDES_PCIE2_PHY_BASE		0xa0006000
#define LS2010_SERDES_PCIE2_PHY_SIZE		0x1000
#define LS2010_SYSC_AWO_BASE			0xa0003000
#define LS2010_SYSC_AWO_SIZE			0x1000
#define LS2010_SYS_AWO_GPJTAGMS_O		0xe8
#define LS2010_SYS_AWO_GPJTAGMS_OE		0x10c
#define LS2010_SYS_AWO_GPJTAGMS_ODE		0x19c
#define LS2010_SYS_AWO_GPEYZ_AE		0x514
#define LS2010_SYS_AWO_PHY_ENABLE		BIT(9)
#define LS2010_SYS_AWO_PHY_ENABLE_AE		BIT(20)

#define LS2010_SERDES_CTL0			0x58
#define LS2010_SERDES_CTL1			0x5c
#define LS2010_SERDES_STATUS			0x60
#define LS2010_SERDES_PLL_DIV			0x104
#define LS2010_SERDES_CTL0_VAL			0x10cbc071
#define LS2010_SERDES_CTL1_VAL			0x01404000
#define LS2010_SERDES_CTL0_RELEASE		0x00000302
#define LS2010_SERDES_PLL_DIV_VAL		0x00036400
#define LS2010_SERDES_PLL_LOCK			BIT(1)

#define LS2010_MAC_DMA_SYSBUS_MODE		0x1004
#define LS2010_MAC_MTL_RXQ_DMA_MAP0		0x0c30
#define LS2010_MAC_DMA_SYSBUS_MODE_VAL	0x0103080e
#define LS2010_MAC_MTL_RXQ_DMA_MAP0_VAL	0x03020100
#define LS2010_MAC_PCS_AN_CTRL		0x0e0
#define LS2010_MAC_PCS_AN_STATUS		0x0e4
#define LS2010_MAC_PHYIF_STATUS		0x0f8
#define LS2010_MAC_PCS_AN_START		0x00001200
#define LS2010_MAC_PCS_AN_DONE		BIT(5)
#define LS2010_MAC_PHYIF_LINK_UP		BIT(16)
#define LS2010_MAC_PHYIF_LINK_UP_BIT	19

#define LS2010_RGMII_CTRL_1000		0x1801c220
#define LS2010_RGMII_CTRL_OTHER		0x1801c226
#define LS2010_RGMII_DLY_1000		0x100e
#define LS2010_RGMII_DLY_OTHER		0x3b
#define LS2010_RGMII_RX_SRC_PAD		BIT(2)
#define LS2010_RGMII_SOFT_RST_CLEAR	0x5
#define LS2010_RGMII_SOFT_RST_RELEASE	0x3f

#define LS2010_SPEED_125M		125000000UL
#define LS2010_SPEED_25M		25000000UL
#define LS2010_SPEED_2P5M		2500000UL

struct ls2010_dwmac {
	struct device *dev;
	void __iomem *mac;
	bool is_sgmii;
	struct regmap *periph_sys;
	struct regmap *cpu1_sys;
	struct regmap *cpu0_sys;
	void __iomem *ana_pipe;
	void __iomem *pcie2_phy;
	void __iomem *sysc_awo;
	struct clk *stmmac_clk;
	struct clk *pclk;
	struct clk *tx_clk;
	struct clk *rx_clk;
	struct clk *tx125_clk;
	struct clk *rx125_clk;
	struct clk *tx_mux;
	struct clk *rx_mux;
	struct clk *tx125_mux;
	struct clk *rx125_mux;
	struct reset_control *tx_rst;
	struct reset_control *rx_rst;
	struct reset_control *tx125_rst;
	struct reset_control *rx125_rst;
};

static void ls2010_clk_action(void *data)
{
	clk_disable_unprepare(data);
}


static int ls2010_prepare_clk(struct ls2010_dwmac *dwmac, struct clk *clk)
{
	int ret;

	if (!clk)
		return 0;

	ret = clk_prepare_enable(clk);
	if (ret) {
		dev_err(dwmac->dev, "failed to enable clock: %d\n", ret);
		return ret;
	}

	return devm_add_action_or_reset(dwmac->dev, ls2010_clk_action, clk);
}

static int ls2010_deassert_reset(struct ls2010_dwmac *dwmac,
				 struct reset_control *rst)
{
	int ret;

	if (!rst)
		return 0;

	ret = reset_control_deassert(rst);
	if (ret)
		dev_err(dwmac->dev, "failed to deassert reset: %d\n", ret);

	return ret;
}

static int ls2010_mac_preinit(struct ls2010_dwmac *dwmac)
{
	writel(LS2010_MAC_DMA_SYSBUS_MODE_VAL,
	       dwmac->mac + LS2010_MAC_DMA_SYSBUS_MODE);
	writel(LS2010_MAC_MTL_RXQ_DMA_MAP0_VAL,
	       dwmac->mac + LS2010_MAC_MTL_RXQ_DMA_MAP0);

	return 0;
}

static int ls2010_rgmii_regmap_init(struct ls2010_dwmac *dwmac)
{
	u32 val;
	int ret;

	ret = regmap_update_bits(dwmac->periph_sys,
				 LS2010_PERIPH_SYS_CRG_AXI_TOP_RST,
				 BIT(LS2010_PERIPH_SYS_ETH0_AXI_TOP_BIT),
				 BIT(LS2010_PERIPH_SYS_ETH0_AXI_TOP_BIT));
	if (ret)
		return ret;

	ret = regmap_update_bits(dwmac->periph_sys,
				 LS2010_PERIPH_SYS_CRG_AHB_TOP_RST,
				 BIT(LS2010_PERIPH_SYS_ETH0_AHB_TOP_BIT),
				 BIT(LS2010_PERIPH_SYS_ETH0_AHB_TOP_BIT));
	if (ret)
		return ret;

	val = BIT(LS2010_CPU1_SYS_ETH0_AXI_GATE);
	ret = regmap_update_bits(dwmac->cpu1_sys,
				 LS2010_CPU1_SYS_PERIPH_SYS_CFG_REG1, val, val);
	if (ret)
		return ret;

	val = BIT(LS2010_CPU1_SYS_ETH0_AHB_GATE);
	ret = regmap_update_bits(dwmac->cpu1_sys,
				 LS2010_CPU1_SYS_PERIPH_SYS_CFG_REG4, val, val);
	if (ret)
		return ret;

	val = LS2010_CPU1_SYS_DDR_AXI_DMC_GATE |
	      LS2010_CPU1_SYS_DDR_AXI_SRAM_GATE;
	ret = regmap_update_bits(dwmac->cpu1_sys,
				 LS2010_CPU1_SYS_DDR_SYS_CFG_REG2, val, val);
	if (ret)
		return ret;

	ret = regmap_write(dwmac->periph_sys,
			   LS2010_PERIPH_SYS_CLK_ETH0_RX_SW,
			   LS2010_RGMII_RX_SRC_PAD);
	if (ret)
		return ret;

	ret = regmap_write(dwmac->periph_sys,
			   LS2010_PERIPH_SYS_CLK_ETH0_RX_DIV, 0);
	if (ret)
		return ret;

	return regmap_write(dwmac->periph_sys,
			    LS2010_PERIPH_SYS_CLK_ETH0_RMII_CG, 1);
}

static int ls2010_rgmii_set_speed(struct ls2010_dwmac *dwmac, unsigned long rate,
				  u32 ctrl, u32 dly)
{
	int ret;

	ret = regmap_write(dwmac->periph_sys,
			   LS2010_PERIPH_SYS_SOFT_RST_N_CLR,
			   LS2010_RGMII_SOFT_RST_CLEAR);
	if (ret)
		return ret;

	ret = clk_set_rate(dwmac->tx_clk, rate);
	if (ret)
		return ret;

	ret = regmap_write(dwmac->periph_sys,
			   LS2010_PERIPH_SYS_ETH_DLY_CTRL, dly);
	if (ret)
		return ret;

	ret = regmap_write(dwmac->periph_sys,
			   LS2010_PERIPH_SYS_ETH0_CTRL, ctrl);
	if (ret)
		return ret;

	return regmap_write(dwmac->periph_sys,
			    LS2010_PERIPH_SYS_SOFT_RST_N,
			    LS2010_RGMII_SOFT_RST_RELEASE);
}

static int ls2010_rgmii_set_speed_value(struct ls2010_dwmac *dwmac, int speed)
{
	switch (speed) {
	case 1000:
		return ls2010_rgmii_set_speed(dwmac, LS2010_SPEED_125M,
					      LS2010_RGMII_CTRL_1000,
					      LS2010_RGMII_DLY_1000);
	case 100:
		return ls2010_rgmii_set_speed(dwmac, LS2010_SPEED_25M,
					      LS2010_RGMII_CTRL_OTHER,
					      LS2010_RGMII_DLY_OTHER);
	case 10:
		return ls2010_rgmii_set_speed(dwmac, LS2010_SPEED_2P5M,
					      LS2010_RGMII_CTRL_OTHER,
					      LS2010_RGMII_DLY_OTHER);
	default:
		return -EINVAL;
	}
}

static int ls2010_sgmii_phy_release(struct ls2010_dwmac *dwmac)
{
	u32 val;

	val = readl(dwmac->sysc_awo + LS2010_SYS_AWO_GPEYZ_AE);
	writel(val & ~LS2010_SYS_AWO_PHY_ENABLE_AE,
	       dwmac->sysc_awo + LS2010_SYS_AWO_GPEYZ_AE);

	val = readl(dwmac->sysc_awo + LS2010_SYS_AWO_GPJTAGMS_ODE);
	writel(val & ~LS2010_SYS_AWO_PHY_ENABLE,
	       dwmac->sysc_awo + LS2010_SYS_AWO_GPJTAGMS_ODE);

	val = readl(dwmac->sysc_awo + LS2010_SYS_AWO_GPJTAGMS_O);
	writel(val | LS2010_SYS_AWO_PHY_ENABLE,
	       dwmac->sysc_awo + LS2010_SYS_AWO_GPJTAGMS_O);

	val = readl(dwmac->sysc_awo + LS2010_SYS_AWO_GPJTAGMS_OE);
	writel(val | LS2010_SYS_AWO_PHY_ENABLE,
	       dwmac->sysc_awo + LS2010_SYS_AWO_GPJTAGMS_OE);

	msleep(100);

	return 0;
}

static int ls2010_sgmii_serdes_init(struct ls2010_dwmac *dwmac)
{
	u32 val = LS2010_CPU1_SYS_ANA_PIPE_APB_GATE |
		  LS2010_CPU1_SYS_PCIE2_PHY_APB_GATE;
	u32 status;
	int ret;

	ret = regmap_update_bits(dwmac->cpu1_sys,
				 LS2010_CPU1_SYS_TOP_SYS_CFG_REG1, val, val);
	if (ret)
		return ret;

	writel(0, dwmac->ana_pipe + LS2010_SERDES_CTL0);
	writel(0, dwmac->ana_pipe + LS2010_SERDES_CTL1);
	writel(LS2010_SERDES_PLL_DIV_VAL,
	       dwmac->pcie2_phy + LS2010_SERDES_PLL_DIV);
	writel(LS2010_SERDES_CTL0_VAL,
	       dwmac->ana_pipe + LS2010_SERDES_CTL0);
	writel(LS2010_SERDES_CTL1_VAL,
	       dwmac->ana_pipe + LS2010_SERDES_CTL1);
	udelay(10);
	writel(LS2010_SERDES_CTL0_VAL | LS2010_SERDES_CTL0_RELEASE,
	       dwmac->ana_pipe + LS2010_SERDES_CTL0);
	udelay(2500);

	ret = readl_poll_timeout(dwmac->ana_pipe + LS2010_SERDES_STATUS,
				 status, status & LS2010_SERDES_PLL_LOCK,
				 100, 20000);
	if (ret)
		return ret;

	return 0;
}

static int ls2010_sgmii_clock_init(struct ls2010_dwmac *dwmac)
{
	u32 val;
	int ret;

	val = BIT(LS2010_CPU0_SYS_SGETH0_AHB_GATE);
	ret = regmap_update_bits(dwmac->cpu0_sys, LS2010_CPU0_SYS_CFG_REG1,
				 val, val);
	if (ret)
		return ret;

	val = BIT(LS2010_CPU0_SYS_SGETH0_AXI_GATE);
	ret = regmap_update_bits(dwmac->cpu0_sys, LS2010_CPU0_SYS_CFG_REG2,
				 val, val);
	if (ret)
		return ret;

	val = LS2010_CPU0_SYS_AHB_TOP_RST_BIT;
	ret = regmap_update_bits(dwmac->cpu0_sys,
				 LS2010_CPU0_SYS_AHB_TOP_RST, val, val);
	if (ret)
		return ret;

	val = LS2010_CPU0_SYS_PLL_CPU_TOP_RST_BIT;
	return regmap_update_bits(dwmac->cpu0_sys,
				  LS2010_CPU0_SYS_PLL_CPU_TOP_RST, val, val);
}

static int ls2010_sgmii_pcs_start(struct ls2010_dwmac *dwmac)
{
	u32 val;
	int ret;

	writel(LS2010_MAC_PCS_AN_START,
	       dwmac->mac + LS2010_MAC_PCS_AN_CTRL);

	ret = readl_poll_timeout(dwmac->mac + LS2010_MAC_PCS_AN_STATUS,
				 val, val & LS2010_MAC_PCS_AN_DONE,
				 1000, 1500000);
	if (ret) {
		dev_warn(dwmac->dev, "PCS AN timeout, status 0x%08x\n", val);
		return 0;
	}

	ret = readl_poll_timeout(dwmac->mac + LS2010_MAC_PHYIF_STATUS,
				 val, val & BIT(LS2010_MAC_PHYIF_LINK_UP_BIT),
				 1000, 1500000);
	if (ret) {
		dev_warn(dwmac->dev, "PCS link timeout, status 0x%08x\n", val);
		return 0;
	}

	return 0;
}

static int ls2010_sgmii_set_speed(struct ls2010_dwmac *dwmac, unsigned long rate)
{
	int ret;

	ret = clk_set_rate(dwmac->tx_clk, rate);
	if (ret)
		return ret;

	ret = clk_set_rate(dwmac->rx_clk, rate);
	if (ret)
		return ret;

	if (dwmac->tx125_clk) {
		ret = clk_set_rate(dwmac->tx125_clk, LS2010_SPEED_125M);
		if (ret)
			return ret;
	}

	if (dwmac->rx125_clk) {
		ret = clk_set_rate(dwmac->rx125_clk, LS2010_SPEED_125M);
		if (ret)
			return ret;
	}

	return 0;
}

static int ls2010_sgmii_speed_value(struct ls2010_dwmac *dwmac, int speed)
{
	switch (speed) {
	case 1000:
		return ls2010_sgmii_set_speed(dwmac, LS2010_SPEED_125M);
	case 100:
		return ls2010_sgmii_set_speed(dwmac, LS2010_SPEED_25M);
	case 10:
		return ls2010_sgmii_set_speed(dwmac, LS2010_SPEED_2P5M);
	default:
		return -EINVAL;
	}
}

static int ls2010_dwmac_init(struct platform_device *pdev, void *priv)
{
	struct ls2010_dwmac *dwmac = priv;
	int ret;

	if (!dwmac->is_sgmii) {
		ret = ls2010_rgmii_regmap_init(dwmac);
		if (ret)
			return ret;

		ret = ls2010_rgmii_set_speed_value(dwmac, 1000);
		if (ret)
			return ret;

		return ls2010_mac_preinit(dwmac);
	}

	ret = ls2010_sgmii_phy_release(dwmac);
	if (ret)
		return ret;

	ret = ls2010_sgmii_serdes_init(dwmac);
	if (ret)
		return ret;

	ret = ls2010_sgmii_clock_init(dwmac);
	if (ret)
		return ret;

	ret = ls2010_sgmii_speed_value(dwmac, 1000);
	if (ret)
		return ret;

	ret = ls2010_mac_preinit(dwmac);
	if (ret)
		return ret;

	return ls2010_sgmii_pcs_start(dwmac);
}

static int ls2010_set_clk_tx_rate(void *bsp_priv, struct clk *clk_tx_i,
				  phy_interface_t interface, int speed)
{
	struct ls2010_dwmac *dwmac = bsp_priv;

	(void)clk_tx_i;
	(void)interface;

	if (!dwmac->is_sgmii)
		return ls2010_rgmii_set_speed_value(dwmac, speed);

	return ls2010_sgmii_speed_value(dwmac, speed);
}

static struct clk *ls2010_get_clk_by_name(struct ls2010_dwmac *dwmac,
					  const char *name)
{
	struct clk *clk;

	clk = __clk_lookup(name);
	if (!clk) {
		dev_err(dwmac->dev, "failed to get clock %s\n", name);
		return ERR_PTR(-ENOENT);
	}

	return clk;
}

static int ls2010_setup_mux(struct ls2010_dwmac *dwmac, const char *mux_name,
			    const char *parent_name)
{
	struct clk *mux;
	struct clk *parent;
	int ret;

	mux = ls2010_get_clk_by_name(dwmac, mux_name);
	if (IS_ERR(mux))
		return PTR_ERR(mux);

	parent = ls2010_get_clk_by_name(dwmac, parent_name);
	if (IS_ERR(parent))
		return PTR_ERR(parent);

	ret = clk_set_parent(mux, parent);
	if (ret)
		dev_err(dwmac->dev, "failed to set parent of %s to %s: %d\n",
			mux_name, parent_name, ret);

	return ret;
}

static int ls2010_dwmac_probe(struct platform_device *pdev)
{
	struct stmmac_resources stmmac_res;
	struct plat_stmmacenet_data *plat;
	struct ls2010_dwmac *dwmac;
	int ret;

	ret = stmmac_get_platform_resources(pdev, &stmmac_res);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to get resources\n");

	plat = devm_stmmac_probe_config_dt(pdev, stmmac_res.mac);
	if (IS_ERR(plat))
		return dev_err_probe(&pdev->dev, PTR_ERR(plat),
				     "dt configuration failed\n");

	dwmac = devm_kzalloc(&pdev->dev, sizeof(*dwmac), GFP_KERNEL);
	if (!dwmac)
		return -ENOMEM;

	dwmac->dev = &pdev->dev;
	dwmac->mac = stmmac_res.addr;
	dwmac->is_sgmii = (uintptr_t)of_device_get_match_data(&pdev->dev) != 0;

	if (dwmac->is_sgmii) {
		dwmac->cpu1_sys =
			syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							"linkedsemi,cpu1-sys");
		if (IS_ERR(dwmac->cpu1_sys))
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->cpu1_sys),
					     "failed to get linkedsemi,cpu1-sys\n");

		dwmac->cpu0_sys =
			syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							"linkedsemi,cpu0-sys");
		if (IS_ERR(dwmac->cpu0_sys))
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->cpu0_sys),
					     "failed to get linkedsemi,cpu0-sys\n");

		dwmac->ana_pipe = devm_ioremap(&pdev->dev,
					      LS2010_SERDES_ANA_PIPE_BASE,
					      LS2010_SERDES_ANA_PIPE_SIZE);
		if (!dwmac->ana_pipe)
			return -ENOMEM;

		dwmac->pcie2_phy = devm_ioremap(&pdev->dev,
					       LS2010_SERDES_PCIE2_PHY_BASE,
					       LS2010_SERDES_PCIE2_PHY_SIZE);
		if (!dwmac->pcie2_phy)
			return -ENOMEM;

		dwmac->sysc_awo = devm_ioremap(&pdev->dev, LS2010_SYSC_AWO_BASE,
					      LS2010_SYSC_AWO_SIZE);
		if (!dwmac->sysc_awo)
			return -ENOMEM;
	} else {
		dwmac->periph_sys =
			syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							"linkedsemi,periph-sys");
		if (IS_ERR(dwmac->periph_sys))
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->periph_sys),
					     "failed to get linkedsemi,periph-sys\n");

		dwmac->cpu1_sys =
			syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							"linkedsemi,cpu1-sys");
		if (IS_ERR(dwmac->cpu1_sys))
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->cpu1_sys),
					     "failed to get linkedsemi,cpu1-sys\n");
	}

	dwmac->stmmac_clk = devm_clk_get(&pdev->dev, "stmmaceth");
	if (IS_ERR(dwmac->stmmac_clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->stmmac_clk),
				     "failed to get stmmaceth clock\n");

	dwmac->pclk = devm_clk_get(&pdev->dev, "pclk");
	if (IS_ERR(dwmac->pclk))
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->pclk),
				     "failed to get pclk clock\n");

	dwmac->tx_clk = devm_clk_get(&pdev->dev, "tx");
	if (IS_ERR(dwmac->tx_clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->tx_clk),
				     "failed to get tx clock\n");

	dwmac->rx_clk = devm_clk_get(&pdev->dev, "rx");
	if (IS_ERR(dwmac->rx_clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->rx_clk),
				     "failed to get rx clock\n");

	dwmac->tx125_clk = devm_clk_get_optional(&pdev->dev, "tx125");
	if (IS_ERR(dwmac->tx125_clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->tx125_clk),
				     "failed to get tx125 clock\n");

	dwmac->rx125_clk = devm_clk_get_optional(&pdev->dev, "rx125");
	if (IS_ERR(dwmac->rx125_clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->rx125_clk),
				     "failed to get rx125 clock\n");

	dwmac->tx_rst = devm_reset_control_get_exclusive(&pdev->dev, "tx");
	if (IS_ERR(dwmac->tx_rst))
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->tx_rst),
				     "failed to get tx reset\n");

	dwmac->rx_rst = devm_reset_control_get_exclusive(&pdev->dev, "rx");
	if (IS_ERR(dwmac->rx_rst))
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->rx_rst),
				     "failed to get rx reset\n");

	dwmac->tx125_rst =
		devm_reset_control_get_optional_exclusive(&pdev->dev, "tx125");
	if (IS_ERR(dwmac->tx125_rst))
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->tx125_rst),
				     "failed to get tx125 reset\n");

	dwmac->rx125_rst =
		devm_reset_control_get_optional_exclusive(&pdev->dev, "rx125");
	if (IS_ERR(dwmac->rx125_rst))
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->rx125_rst),
				     "failed to get rx125 reset\n");

	if (!dwmac->is_sgmii) {
		ret = ls2010_setup_mux(dwmac, "clk_eth0_tx_mux",
				       "clk_bpll_125m");
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "failed to configure eth0 tx mux\n");
	} else {
		ret = ls2010_setup_mux(dwmac, "clk_sgeth0_tx_mux",
				       "sgeth0_pipe_clk");
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "failed to configure sgeth0 tx mux\n");

		ret = ls2010_setup_mux(dwmac, "clk_sgeth0_rx_mux",
				       "sgeth0_rx_clk");
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "failed to configure sgeth0 rx mux\n");

		ret = ls2010_setup_mux(dwmac, "clk_sgeth0_125_tx_mux",
				       "sgeth0_pipe_clk");
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "failed to configure sgeth0 125 tx mux\n");

		ret = ls2010_setup_mux(dwmac, "clk_sgeth0_125_rx_mux",
				       "sgeth0_rx_clk");
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "failed to configure sgeth0 125 rx mux\n");
	}

	ret = ls2010_prepare_clk(dwmac, dwmac->tx_clk);
	if (ret)
		return ret;

	ret = ls2010_prepare_clk(dwmac, dwmac->rx_clk);
	if (ret)
		return ret;

	ret = ls2010_prepare_clk(dwmac, dwmac->tx125_clk);
	if (ret)
		return ret;

	ret = ls2010_prepare_clk(dwmac, dwmac->rx125_clk);
	if (ret)
		return ret;

	ret = ls2010_deassert_reset(dwmac, dwmac->tx_rst);
	if (ret)
		return ret;

	ret = ls2010_deassert_reset(dwmac, dwmac->rx_rst);
	if (ret)
		return ret;

	ret = ls2010_deassert_reset(dwmac, dwmac->tx125_rst);
	if (ret)
		return ret;

	ret = ls2010_deassert_reset(dwmac, dwmac->rx125_rst);
	if (ret)
		return ret;

	plat->bsp_priv = dwmac;
	plat->stmmac_clk = dwmac->stmmac_clk;
	plat->pclk = dwmac->pclk;
	plat->clk_tx_i = dwmac->tx_clk;
	plat->set_clk_tx_rate = ls2010_set_clk_tx_rate;
	plat->init = ls2010_dwmac_init;

	return devm_stmmac_pltfr_probe(pdev, plat, &stmmac_res);
}

static const struct of_device_id ls2010_dwmac_match[] = {
	{ .compatible = "linkedsemi,ls2010-dwmac-rgmii", .data = (void *)0 },
	{ .compatible = "linkedsemi,ls2010-dwmac-sgmii", .data = (void *)1 },
	{ }
};
MODULE_DEVICE_TABLE(of, ls2010_dwmac_match);

static struct platform_driver ls2010_dwmac_driver = {
	.probe = ls2010_dwmac_probe,
	.driver = {
		.name = "dwmac-ls2010",
		.pm = &stmmac_pltfr_pm_ops,
		.of_match_table = ls2010_dwmac_match,
	},
};
module_platform_driver(ls2010_dwmac_driver);

MODULE_DESCRIPTION("LinkedSemi LS2010 DWMAC platform driver");
MODULE_LICENSE("GPL");
