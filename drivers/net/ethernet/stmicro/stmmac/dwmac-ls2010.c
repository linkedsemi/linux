// SPDX-License-Identifier: GPL-2.0

#include <linux/bitops.h>
#include <linux/clk-provider.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/linkedsemi/sysc.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/stmmac.h>

#include "stmmac_platform.h"

#define LS2010_PERIPH_SYS_ETH0_CTRL		0x5c
#define LS2010_PERIPH_SYS_ETH_DLY_CTRL		0x64
#define LS2010_PERIPH_SYS_CLK_ETH0_RX_SW	0xbc
#define LS2010_PERIPH_SYS_CLK_ETH0_RX_DIV	0xc0
#define LS2010_PERIPH_SYS_ETH_DLY_MASK		GENMASK(15, 0)

#define LS2010_CPU1_SYS_TOP_SYS_CFG_REG1	0x29c
#define LS2010_CPU1_SYS_ANA_PIPE_APB_GATE	BIT(12)
#define LS2010_CPU1_SYS_PCIE2_PHY_APB_GATE	BIT(17)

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
#define LS2010_SERDES_CTL0_RST_N_SEL		BIT(1)
#define LS2010_SERDES_CTL0_RST_N		BIT(8)
#define LS2010_SERDES_CTL0_TX_ELECIDLE		BIT(9)
#define LS2010_SERDES_CTL0_RELEASE		(LS2010_SERDES_CTL0_RST_N_SEL | \
						 LS2010_SERDES_CTL0_RST_N | \
						 LS2010_SERDES_CTL0_TX_ELECIDLE)
#define LS2010_SERDES_PLL_DIV_VAL		0x00036400
#define LS2010_SERDES_PLL_LOCK			BIT(1)
#define LS2010_SERDES_SETTLE_US		10
#define LS2010_SERDES_LOCK_POLL_US		100
#define LS2010_SERDES_LOCK_TIMEOUT_US		20000

#define LS2010_MAC_PCS_AN_CTRL		0x0e0
#define LS2010_MAC_PCS_AN_STATUS		0x0e4
#define LS2010_MAC_PHYIF_STATUS		0x0f8
#define LS2010_MAC_PCS_AN_RESTART		BIT(9)
#define LS2010_MAC_PCS_AN_ENABLE		BIT(12)
#define LS2010_MAC_PCS_AN_START		(LS2010_MAC_PCS_AN_RESTART | \
						 LS2010_MAC_PCS_AN_ENABLE)
#define LS2010_MAC_PCS_AN_DONE		BIT(5)
#define LS2010_MAC_PHYIF_LINK_UP_BIT	19
#define LS2010_PCS_AN_POLL_US		1000
#define LS2010_PCS_AN_TIMEOUT_US		1500000
#define LS2010_PCS_LINK_POLL_US		1000
#define LS2010_PCS_LINK_TIMEOUT_US		1500000

#define LS2010_ETH0_CTRL_PHY_INTF_SEL_MASK	GENMASK(7, 5)
#define LS2010_ETH0_CTRL_PHY_INTF_SEL_RGMII	(1u << 5)
#define LS2010_ETH0_CTRL_RGMII_PHY_SEL	BIT(9)
#define LS2010_ETH0_CTRL_RX_INV_EN		BIT(17)
#define LS2010_ETH0_CTRL_RX_DLY_EN		BIT(27)
#define LS2010_ETH0_CTRL_TX_DLY_EN		BIT(28)
#define LS2010_ETH0_CTRL_CFG_MASK		(LS2010_ETH0_CTRL_PHY_INTF_SEL_MASK | \
						 LS2010_ETH0_CTRL_RGMII_PHY_SEL | \
						 LS2010_ETH0_CTRL_RX_INV_EN | \
						 LS2010_ETH0_CTRL_RX_DLY_EN | \
						 LS2010_ETH0_CTRL_TX_DLY_EN)
#define LS2010_RGMII_CTRL_CFG		(LS2010_ETH0_CTRL_PHY_INTF_SEL_RGMII | \
						 LS2010_ETH0_CTRL_RGMII_PHY_SEL | \
						 LS2010_ETH0_CTRL_RX_DLY_EN | \
						 LS2010_ETH0_CTRL_TX_DLY_EN)
#define LS2010_RGMII_DLY_1000			0x100e
#define LS2010_RGMII_DLY_OTHER			0x3b
#define LS2010_RGMII_RX_FIELD_MASK		GENMASK(6, 0)
#define LS2010_RGMII_RX_SRC_PAD		BIT(2)

#define LS2010_SPEED_125M		125000000UL
#define LS2010_SPEED_25M		25000000UL
#define LS2010_SPEED_2P5M		2500000UL

struct ls2010_dwmac {
	struct device *dev;
	void __iomem *mac;
	bool is_sgmii;
	bool link_failed;
	spinlock_t pcs_lock;
	spinlock_t *sysc_lock;
	struct regmap *periph_sys;
	struct regmap *cpu1_sys;
	struct regmap *cpu0_sys;
	struct regmap *ana_pipe;
	struct regmap *pcie2_phy;
	struct regmap *sysc_awo;
	struct clk *stmmac_clk;
	struct clk *pclk;
	struct clk *tx_clk;
	struct clk *rx_clk;
	struct clk *tx125_clk;
	struct clk *rx125_clk;
	struct clk *rmii_ref_clk;
	struct reset_control *tx_rst;
	struct reset_control *rx_rst;
	struct reset_control *tx125_rst;
	struct reset_control *rx125_rst;
};

static void ls2010_clk_action(void *data)
{
	clk_disable_unprepare(data);
}

static int ls2010_sysc_write(struct ls2010_dwmac *dwmac, struct regmap *map,
			     unsigned int reg, unsigned int val)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(dwmac->sysc_lock, flags);
	ret = regmap_write(map, reg, val);
	spin_unlock_irqrestore(dwmac->sysc_lock, flags);
	return ret;
}

static int ls2010_sysc_update_bits(struct ls2010_dwmac *dwmac,
				   struct regmap *map, unsigned int reg,
				   unsigned int mask, unsigned int val)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(dwmac->sysc_lock, flags);
	ret = regmap_update_bits(map, reg, mask, val);
	spin_unlock_irqrestore(dwmac->sysc_lock, flags);
	return ret;
}

static int ls2010_prepare_clk(struct ls2010_dwmac *dwmac, struct clk *clk)
{
	int ret;

	if (!clk) {
		return 0;
	}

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

	if (!rst) {
		return 0;
	}

	ret = reset_control_deassert(rst);
	if (ret) {
		dev_err(dwmac->dev, "failed to deassert reset: %d\n", ret);
	}

	return ret;
}

static int ls2010_deassert_resets(struct ls2010_dwmac *dwmac)
{
	struct reset_control *resets[] = {
		dwmac->tx_rst, dwmac->rx_rst,
		dwmac->tx125_rst, dwmac->rx125_rst,
	};
	int i, j, ret;

	for (i = 0; i < ARRAY_SIZE(resets); i++) {
		ret = ls2010_deassert_reset(dwmac, resets[i]);
		if (!ret) {
			continue;
		}
		for (j = 0; j < i; j++) {
			int aerr = resets[j] ? reset_control_assert(resets[j]) : 0;

			if (aerr) {
				dev_err(dwmac->dev,
					"failed to roll back reset: %d\n", aerr);
			}
		}
		return ret;
	}
	return 0;
}

static void ls2010_assert_resets(struct ls2010_dwmac *dwmac)
{
	struct reset_control *resets[] = {
		dwmac->tx_rst, dwmac->rx_rst,
		dwmac->tx125_rst, dwmac->rx125_rst,
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(resets); i++) {
		if (!resets[i]) {
			continue;
		}
		ret = reset_control_assert(resets[i]);
		if (ret) {
			dev_err(dwmac->dev, "failed to assert reset: %d\n", ret);
		}
	}
}

static int ls2010_rgmii_regmap_init(struct ls2010_dwmac *dwmac)
{
	int ret;

	ret = ls2010_sysc_update_bits(dwmac, dwmac->periph_sys,
				      LS2010_PERIPH_SYS_CLK_ETH0_RX_SW,
				      LS2010_RGMII_RX_FIELD_MASK,
				      LS2010_RGMII_RX_SRC_PAD);
	if (ret) {
		return ret;
	}

	return ls2010_sysc_update_bits(dwmac, dwmac->periph_sys,
				       LS2010_PERIPH_SYS_CLK_ETH0_RX_DIV,
				       LS2010_RGMII_RX_FIELD_MASK, 0);
}


static int ls2010_rgmii_set_speed(struct ls2010_dwmac *dwmac,
				  struct clk *clk_tx_i,
				  unsigned long rate, u32 ctrl, u32 dly)
{
	struct clk *tx_clk = clk_tx_i ?: dwmac->tx_clk;
	int ret;

	ret = reset_control_assert(dwmac->tx_rst);
	if (ret) {
		dev_err(dwmac->dev, "failed to assert tx reset: %d\n", ret);
		return ret;
	}

	ret = reset_control_assert(dwmac->rx_rst);
	if (ret) {
		dev_err(dwmac->dev, "failed to assert rx reset: %d\n", ret);
		goto err_assert_tx;
	}

	ret = clk_set_rate(tx_clk, rate);
	if (ret) {
		dev_err(dwmac->dev, "failed to set tx clock %lu: %d\n",
			rate, ret);
		goto err_rollback;
	}

	ret = ls2010_sysc_update_bits(dwmac, dwmac->periph_sys,
				      LS2010_PERIPH_SYS_ETH_DLY_CTRL,
				      LS2010_PERIPH_SYS_ETH_DLY_MASK, dly);
	if (ret) {
		goto err_rollback;
	}

	ret = ls2010_sysc_update_bits(dwmac, dwmac->periph_sys,
				      LS2010_PERIPH_SYS_ETH0_CTRL,
				      LS2010_ETH0_CTRL_CFG_MASK, ctrl);
	if (ret) {
		goto err_rollback;
	}

	ret = reset_control_deassert(dwmac->tx_rst);
	if (ret) {
		dev_err(dwmac->dev, "failed to deassert tx reset: %d\n", ret);
		goto err_rollback;
	}

	ret = reset_control_deassert(dwmac->rx_rst);
	if (ret) {
		dev_err(dwmac->dev, "failed to deassert rx reset: %d\n", ret);
		goto err_rollback;
	}

	return 0;

err_rollback:
	reset_control_assert(dwmac->tx_rst);
	reset_control_assert(dwmac->rx_rst);
	return ret;
err_assert_tx:
	reset_control_assert(dwmac->tx_rst);
	return ret;
}

static int ls2010_rgmii_set_speed_value(struct ls2010_dwmac *dwmac,
					struct clk *clk_tx_i, int speed)
{
	switch (speed) {
	case 1000:
		return ls2010_rgmii_set_speed(dwmac, clk_tx_i,
					      LS2010_SPEED_125M,
					      LS2010_RGMII_CTRL_CFG,
					      LS2010_RGMII_DLY_1000);
	case 100:
		return ls2010_rgmii_set_speed(dwmac, clk_tx_i,
					      LS2010_SPEED_25M,
					      LS2010_RGMII_CTRL_CFG,
					      LS2010_RGMII_DLY_OTHER);
	case 10:
		return ls2010_rgmii_set_speed(dwmac, clk_tx_i,
					      LS2010_SPEED_2P5M,
					      LS2010_RGMII_CTRL_CFG,
					      LS2010_RGMII_DLY_OTHER);
	default:
		return -EINVAL;
	}
}

static int ls2010_sgmii_phy_release(struct ls2010_dwmac *dwmac)
{
	int ret;

	ret = ls2010_sysc_update_bits(dwmac, dwmac->sysc_awo,
				      LS2010_SYS_AWO_GPEYZ_AE,
				      LS2010_SYS_AWO_PHY_ENABLE_AE, 0);
	if (ret) {
		return ret;
	}

	ret = ls2010_sysc_update_bits(dwmac, dwmac->sysc_awo,
				      LS2010_SYS_AWO_GPJTAGMS_ODE,
				      LS2010_SYS_AWO_PHY_ENABLE, 0);
	if (ret) {
		return ret;
	}

	ret = ls2010_sysc_update_bits(dwmac, dwmac->sysc_awo,
				      LS2010_SYS_AWO_GPJTAGMS_O,
				      LS2010_SYS_AWO_PHY_ENABLE,
				      LS2010_SYS_AWO_PHY_ENABLE);
	if (ret) {
		return ret;
	}

	ret = ls2010_sysc_update_bits(dwmac, dwmac->sysc_awo,
				      LS2010_SYS_AWO_GPJTAGMS_OE,
				      LS2010_SYS_AWO_PHY_ENABLE,
				      LS2010_SYS_AWO_PHY_ENABLE);
	if (ret) {
		return ret;
	}

	return 0;
}

static int ls2010_sgmii_serdes_init(struct ls2010_dwmac *dwmac)
{
	u32 val = LS2010_CPU1_SYS_ANA_PIPE_APB_GATE |
		  LS2010_CPU1_SYS_PCIE2_PHY_APB_GATE;
	u32 status;
	int ret;

	ret = ls2010_sysc_update_bits(dwmac, dwmac->cpu1_sys,
				      LS2010_CPU1_SYS_TOP_SYS_CFG_REG1, val, val);
	if (ret) {
		return ret;
	}

	ret = ls2010_sysc_write(dwmac, dwmac->ana_pipe, LS2010_SERDES_CTL0, 0);
	if (ret) {
		return ret;
	}
	ret = ls2010_sysc_write(dwmac, dwmac->ana_pipe, LS2010_SERDES_CTL1, 0);
	if (ret) {
		return ret;
	}
	ret = ls2010_sysc_write(dwmac, dwmac->pcie2_phy, LS2010_SERDES_PLL_DIV,
				LS2010_SERDES_PLL_DIV_VAL);
	if (ret) {
		return ret;
	}
	ret = ls2010_sysc_write(dwmac, dwmac->ana_pipe, LS2010_SERDES_CTL0,
				LS2010_SERDES_CTL0_VAL);
	if (ret) {
		return ret;
	}
	ret = ls2010_sysc_write(dwmac, dwmac->ana_pipe, LS2010_SERDES_CTL1,
				LS2010_SERDES_CTL1_VAL);
	if (ret) {
		return ret;
	}
	udelay(LS2010_SERDES_SETTLE_US);
	ret = ls2010_sysc_write(dwmac, dwmac->ana_pipe, LS2010_SERDES_CTL0,
				LS2010_SERDES_CTL0_VAL |
				LS2010_SERDES_CTL0_RELEASE);
	if (ret) {
		return ret;
	}

	ret = regmap_read_poll_timeout(dwmac->ana_pipe, LS2010_SERDES_STATUS,
				       status, status & LS2010_SERDES_PLL_LOCK,
				       LS2010_SERDES_LOCK_POLL_US,
				       LS2010_SERDES_LOCK_TIMEOUT_US);
	if (ret) {
		return ret;
	}

	return 0;
}

static int ls2010_sgmii_pcs_start(struct ls2010_dwmac *dwmac)
{
	unsigned long flags;
	u32 val;
	int ret;

	spin_lock_irqsave(&dwmac->pcs_lock, flags);
	val = readl(dwmac->mac + LS2010_MAC_PCS_AN_CTRL);
	val &= ~LS2010_MAC_PCS_AN_START;
	val |= LS2010_MAC_PCS_AN_START;
	writel(val, dwmac->mac + LS2010_MAC_PCS_AN_CTRL);
	spin_unlock_irqrestore(&dwmac->pcs_lock, flags);

	ret = readl_poll_timeout(dwmac->mac + LS2010_MAC_PCS_AN_STATUS,
				 val, val & LS2010_MAC_PCS_AN_DONE,
				 LS2010_PCS_AN_POLL_US,
				 LS2010_PCS_AN_TIMEOUT_US);
	if (ret) {
		dev_warn(dwmac->dev, "PCS AN timeout, status 0x%08x\n", val);
		return -ETIMEDOUT;
	}

	ret = readl_poll_timeout(dwmac->mac + LS2010_MAC_PHYIF_STATUS,
				 val, val & BIT(LS2010_MAC_PHYIF_LINK_UP_BIT),
				 LS2010_PCS_LINK_POLL_US,
				 LS2010_PCS_LINK_TIMEOUT_US);
	if (ret) {
		dev_warn(dwmac->dev, "PCS link timeout, status 0x%08x\n", val);
		return -ETIMEDOUT;
	}

	return 0;
}

static int ls2010_sgmii_set_speed(struct ls2010_dwmac *dwmac,
				  struct clk *clk_tx_i,
				  unsigned long rate)
{
	struct clk *tx_clk = clk_tx_i ?: dwmac->tx_clk;
	unsigned long old_tx, old_rx, old_tx125 = 0, old_rx125 = 0;
	int ret, err;

	old_tx = clk_get_rate(tx_clk);
	old_rx = clk_get_rate(dwmac->rx_clk);
	if (dwmac->tx125_clk) {
		old_tx125 = clk_get_rate(dwmac->tx125_clk);
	}
	if (dwmac->rx125_clk) {
		old_rx125 = clk_get_rate(dwmac->rx125_clk);
	}

	ret = clk_set_rate(tx_clk, rate);
	if (ret) {
		dev_err(dwmac->dev, "failed to set tx clock %lu: %d\n", rate, ret);
		return ret;
	}

	ret = clk_set_rate(dwmac->rx_clk, rate);
	if (ret) {
		dev_err(dwmac->dev, "failed to set rx clock %lu: %d\n", rate, ret);
		goto rollback;
	}

	if (dwmac->tx125_clk) {
		ret = clk_set_rate(dwmac->tx125_clk, LS2010_SPEED_125M);
		if (ret) {
			dev_err(dwmac->dev, "failed to set tx125 clock: %d\n", ret);
			goto rollback;
		}
	}

	if (dwmac->rx125_clk) {
		ret = clk_set_rate(dwmac->rx125_clk, LS2010_SPEED_125M);
		if (ret) {
			dev_err(dwmac->dev, "failed to set rx125 clock: %d\n", ret);
			goto rollback;
		}
	}

	return 0;

rollback:
	err = clk_set_rate(tx_clk, old_tx);
	if (err) {
		dev_err(dwmac->dev, "failed to restore tx clock %lu: %d\n",
			old_tx, err);
	}
	err = clk_set_rate(dwmac->rx_clk, old_rx);
	if (err) {
		dev_err(dwmac->dev, "failed to restore rx clock %lu: %d\n",
			old_rx, err);
	}
	if (dwmac->tx125_clk) {
		err = clk_set_rate(dwmac->tx125_clk, old_tx125);
		if (err) {
			dev_err(dwmac->dev, "failed to restore tx125 clock %lu: %d\n",
				old_tx125, err);
		}
	}
	if (dwmac->rx125_clk) {
		err = clk_set_rate(dwmac->rx125_clk, old_rx125);
		if (err) {
			dev_err(dwmac->dev, "failed to restore rx125 clock %lu: %d\n",
				old_rx125, err);
		}
	}

	return ret;
}

static int ls2010_sgmii_speed_value(struct ls2010_dwmac *dwmac,
				    struct clk *clk_tx_i, int speed)
{
	switch (speed) {
	case 1000:
		return ls2010_sgmii_set_speed(dwmac, clk_tx_i,
					      LS2010_SPEED_125M);
	case 100:
		return ls2010_sgmii_set_speed(dwmac, clk_tx_i,
					      LS2010_SPEED_25M);
	case 10:
		return ls2010_sgmii_set_speed(dwmac, clk_tx_i,
					      LS2010_SPEED_2P5M);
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
		if (ret) {
			return ret;
		}

		return ls2010_rgmii_set_speed_value(dwmac, dwmac->tx_clk,
						    1000);
	}

	ret = ls2010_sgmii_phy_release(dwmac);
	if (ret) {
		return ret;
	}

	ret = ls2010_sgmii_serdes_init(dwmac);
	if (ret) {
		return ret;
	}

	return ls2010_sgmii_speed_value(dwmac, dwmac->tx_clk, 1000);
}

static int ls2010_sgmii_mac_finish(struct net_device *ndev, void *priv,
				   unsigned int mode, phy_interface_t interface)
{
	struct ls2010_dwmac *dwmac = priv;
	int ret;

	if (!dwmac->is_sgmii) {
		return 0;
	}

	if (dwmac->link_failed) {
		ret = ls2010_deassert_resets(dwmac);
		if (ret) {
			return ret;
		}
		dwmac->link_failed = false;
	}

	ret = ls2010_sgmii_pcs_start(dwmac);
	if (ret) {
		dev_err(dwmac->dev, "failed to start SGMII PCS: %d\n", ret);
		ls2010_assert_resets(dwmac);
		dwmac->link_failed = true;
		netif_carrier_off(ndev);
	} else {
		dwmac->link_failed = false;
	}

	return ret;
}

static int ls2010_set_clk_tx_rate(void *bsp_priv, struct clk *clk_tx_i,
				  phy_interface_t interface, int speed)
{
	struct ls2010_dwmac *dwmac = bsp_priv;

	if (!dwmac->is_sgmii) {
		if (interface != PHY_INTERFACE_MODE_RGMII &&
		    interface != PHY_INTERFACE_MODE_RGMII_ID &&
		    interface != PHY_INTERFACE_MODE_RGMII_RXID &&
		    interface != PHY_INTERFACE_MODE_RGMII_TXID) {
			return -EOPNOTSUPP;
		}
		return ls2010_rgmii_set_speed_value(dwmac, clk_tx_i, speed);
	}

	if (interface != PHY_INTERFACE_MODE_SGMII) {
		return -EOPNOTSUPP;
	}
	return ls2010_sgmii_speed_value(dwmac, clk_tx_i, speed);
}


static int ls2010_dwmac_probe(struct platform_device *pdev)
{
	struct stmmac_resources stmmac_res;
	struct plat_stmmacenet_data *plat;
	struct ls2010_dwmac *dwmac;
	int ret;

	ret = stmmac_get_platform_resources(pdev, &stmmac_res);
	if (ret) {
		return dev_err_probe(&pdev->dev, ret,
				     "failed to get resources\n");
	}

	plat = devm_stmmac_probe_config_dt(pdev, stmmac_res.mac);
	if (IS_ERR(plat)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(plat),
				     "dt configuration failed\n");
	}

	plat->core_type = DWMAC_CORE_GMAC4;
	plat->pmt = 1;

	dwmac = devm_kzalloc(&pdev->dev, sizeof(*dwmac), GFP_KERNEL);
	if (!dwmac) {
		return -ENOMEM;
	}

	dwmac->dev = &pdev->dev;
	dwmac->mac = stmmac_res.addr;
	dwmac->is_sgmii = (uintptr_t)of_device_get_match_data(&pdev->dev) != 0;
	spin_lock_init(&dwmac->pcs_lock);
	dwmac->sysc_lock = linkedsemi_sysc_lock();

	if (dwmac->is_sgmii) {
		dwmac->cpu1_sys =
			syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							"linkedsemi,cpu1-sys");
		if (IS_ERR(dwmac->cpu1_sys)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->cpu1_sys),
					     "failed to get linkedsemi,cpu1-sys\n");
		}

		dwmac->cpu0_sys =
			syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							"linkedsemi,cpu0-sys");
		if (IS_ERR(dwmac->cpu0_sys)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->cpu0_sys),
					     "failed to get linkedsemi,cpu0-sys\n");
		}

		dwmac->ana_pipe =
			syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							"linkedsemi,ana-pipe-sys");
		if (IS_ERR(dwmac->ana_pipe)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->ana_pipe),
					     "failed to get linkedsemi,ana-pipe-sys\n");
		}

		dwmac->pcie2_phy =
			syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							"linkedsemi,pcie2-phy-sys");
		if (IS_ERR(dwmac->pcie2_phy)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->pcie2_phy),
					     "failed to get linkedsemi,pcie2-phy-sys\n");
		}

		dwmac->sysc_awo =
			syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							"linkedsemi,awo-sys");
		if (IS_ERR(dwmac->sysc_awo)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->sysc_awo),
					     "failed to get linkedsemi,awo-sys\n");
		}
	} else {
		dwmac->periph_sys =
			syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							"linkedsemi,periph-sys");
		if (IS_ERR(dwmac->periph_sys)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->periph_sys),
					     "failed to get linkedsemi,periph-sys\n");
		}

		dwmac->cpu1_sys =
			syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							"linkedsemi,cpu1-sys");
		if (IS_ERR(dwmac->cpu1_sys)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->cpu1_sys),
					     "failed to get linkedsemi,cpu1-sys\n");
		}
	}

	dwmac->stmmac_clk = devm_clk_get(&pdev->dev, "stmmaceth");
	if (IS_ERR(dwmac->stmmac_clk)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->stmmac_clk),
				     "failed to get stmmaceth clock\n");
	}

	dwmac->pclk = devm_clk_get(&pdev->dev, "pclk");
	if (IS_ERR(dwmac->pclk)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->pclk),
				     "failed to get pclk clock\n");
	}

	dwmac->tx_clk = devm_clk_get(&pdev->dev, "tx");
	if (IS_ERR(dwmac->tx_clk)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->tx_clk),
				     "failed to get tx clock\n");
	}

	dwmac->rx_clk = devm_clk_get(&pdev->dev, "rx");
	if (IS_ERR(dwmac->rx_clk)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->rx_clk),
				     "failed to get rx clock\n");
	}

	dwmac->tx125_clk = devm_clk_get_optional(&pdev->dev, "tx125");
	if (IS_ERR(dwmac->tx125_clk)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->tx125_clk),
				     "failed to get tx125 clock\n");
	}

	dwmac->rx125_clk = devm_clk_get_optional(&pdev->dev, "rx125");
	if (IS_ERR(dwmac->rx125_clk)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->rx125_clk),
				     "failed to get rx125 clock\n");
	}

	dwmac->rmii_ref_clk = devm_clk_get_optional(&pdev->dev, "rmii_ref");
	if (IS_ERR(dwmac->rmii_ref_clk)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->rmii_ref_clk),
				     "failed to get rmii_ref clock\n");
	}

	dwmac->tx_rst = devm_reset_control_get_exclusive(&pdev->dev, "tx");
	if (IS_ERR(dwmac->tx_rst)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->tx_rst),
				     "failed to get tx reset\n");
	}

	dwmac->rx_rst = devm_reset_control_get_exclusive(&pdev->dev, "rx");
	if (IS_ERR(dwmac->rx_rst)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->rx_rst),
				     "failed to get rx reset\n");
	}

	dwmac->tx125_rst =
		devm_reset_control_get_optional_exclusive(&pdev->dev, "tx125");
	if (IS_ERR(dwmac->tx125_rst)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->tx125_rst),
				     "failed to get tx125 reset\n");
	}

	dwmac->rx125_rst =
		devm_reset_control_get_optional_exclusive(&pdev->dev, "rx125");
	if (IS_ERR(dwmac->rx125_rst)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->rx125_rst),
				     "failed to get rx125 reset\n");
	}


	ret = ls2010_prepare_clk(dwmac, dwmac->tx_clk);
	if (ret) {
		return ret;
	}

	ret = ls2010_prepare_clk(dwmac, dwmac->rx_clk);
	if (ret) {
		return ret;
	}

	ret = ls2010_prepare_clk(dwmac, dwmac->tx125_clk);
	if (ret) {
		return ret;
	}

	ret = ls2010_prepare_clk(dwmac, dwmac->rx125_clk);
	if (ret) {
		return ret;
	}

	ret = ls2010_prepare_clk(dwmac, dwmac->rmii_ref_clk);
	if (ret) {
		return ret;
	}

	ret = ls2010_deassert_resets(dwmac);
	if (ret) {
		return ret;
	}

	plat->bsp_priv = dwmac;
	plat->stmmac_clk = dwmac->stmmac_clk;
	plat->pclk = dwmac->pclk;
	plat->clk_tx_i = dwmac->tx_clk;
	plat->set_clk_tx_rate = ls2010_set_clk_tx_rate;
	plat->mac_finish = ls2010_sgmii_mac_finish;
	plat->init = ls2010_dwmac_init;

	ret = stmmac_pltfr_probe(pdev, plat, &stmmac_res);
	if (ret) {
		ls2010_assert_resets(dwmac);
	}
	return ret;
}

static void ls2010_dwmac_remove(struct platform_device *pdev)
{
	struct ls2010_dwmac *dwmac = get_stmmac_bsp_priv(&pdev->dev);

	stmmac_pltfr_remove(pdev);
	if (dwmac) {
		ls2010_assert_resets(dwmac);
	}
}

static const struct of_device_id ls2010_dwmac_match[] = {
	{ .compatible = "linkedsemi,ls2010-dwmac-rgmii", .data = (void *)0 },
	{ .compatible = "linkedsemi,ls2010-dwmac-sgmii", .data = (void *)1 },
	{ }
};
MODULE_DEVICE_TABLE(of, ls2010_dwmac_match);

static struct platform_driver ls2010_dwmac_driver = {
	.probe = ls2010_dwmac_probe,
	.remove = ls2010_dwmac_remove,
	.driver = {
		.name = "dwmac-ls2010",
		.pm = &stmmac_pltfr_pm_ops,
		.of_match_table = ls2010_dwmac_match,
	},
};
module_platform_driver(ls2010_dwmac_driver);

MODULE_AUTHOR("LinkedSemi");
MODULE_DESCRIPTION("LinkedSemi LS2010 DWMAC platform driver");
MODULE_LICENSE("GPL");
