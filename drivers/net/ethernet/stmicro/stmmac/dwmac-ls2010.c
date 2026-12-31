// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/linkedsemi/clk.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/stmmac.h>
#include <linux/time.h>
#include <linux/units.h>

#include "dwmac4.h"
#include "stmmac.h"
#include "stmmac_pcs.h"
#include "stmmac_platform.h"

#define LS2010_PERIPH_SYS_ETH0_CTRL		0x5c
#define LS2010_PERIPH_SYS_ETH_DLY_CTRL		0x64
#define LS2010_PERIPH_SYS_ETH_DLY_MASK		GENMASK(15, 0)
#define LS2010_RGMII_DLY_TAP_MASK		GENMASK(6, 0)
#define LS2010_RGMII_DLY_TAP_UPDATE		BIT(7)
#define LS2010_RGMII_DLY_RX_MASK		GENMASK(15, 8)
#define LS2010_RGMII_DLY_TX_MASK		GENMASK(7, 0)
#define LS2010_RGMII_DLY_BYTE(tap)		\
	FIELD_PREP(LS2010_RGMII_DLY_TAP_MASK, (tap))
#define LS2010_RGMII_DLY_PRELOAD_BYTE(tap)	\
	(LS2010_RGMII_DLY_TAP_UPDATE | LS2010_RGMII_DLY_BYTE(tap))
#define LS2010_RGMII_DLY_PACK(rx, tx)		\
	(FIELD_PREP(LS2010_RGMII_DLY_RX_MASK, (rx)) | \
	 FIELD_PREP(LS2010_RGMII_DLY_TX_MASK, (tx)))
#define LS2010_RGMII_DLY_VALUE(rx, tx)		\
	LS2010_RGMII_DLY_PACK(LS2010_RGMII_DLY_BYTE(rx), \
			      LS2010_RGMII_DLY_BYTE(tx))
#define LS2010_RGMII_DLY_PRELOAD(rx, tx)	\
	LS2010_RGMII_DLY_PACK(LS2010_RGMII_DLY_PRELOAD_BYTE(rx), \
			      LS2010_RGMII_DLY_PRELOAD_BYTE(tx))
#define LS2010_RGMII_RX_TAP_1000M		16u
#define LS2010_RGMII_TX_TAP_1000M		14u
#define LS2010_RGMII_RX_TAP_100M_10M	0u
#define LS2010_RGMII_TX_TAP_100M_10M	59u
#define LS2010_RGMII_DLL_SETTLE_US		1100

#define LS2010_SERDES_CTL0			0x58
#define LS2010_SERDES_CTL1			0x5c
#define LS2010_SGPHY_CTL2			0x60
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
#define LS2010_SERDES_PLL_LOCK_MASK		GENMASK(14, 11)
#define LS2010_SERDES_PLL_LOCK_EXPECTED		0x1
#define LS2010_SERDES_SETTLE_US		20
#define LS2010_SERDES_LOCK_POLL_US		100
#define LS2010_SERDES_LOCK_TIMEOUT_US		(200 * USEC_PER_MSEC)

#define LS2010_PCS_POLL_US		USEC_PER_MSEC
#define LS2010_PCS_TIMEOUT_US		(1500 * USEC_PER_MSEC)

#define LS2010_TOP_DIG_SYS_APB_GATE_REG	0x20
#define LS2010_TOP_DIG_SYS_ANA_PIPE_APB_GATE	BIT(12)
#define LS2010_TOP_DIG_SYS_PCIE2_PHY_APB_GATE	BIT(17)

#define LS2010_ETH0_CTRL_PHY_INTF_SEL_MASK	GENMASK(7, 5)
#define LS2010_ETH0_CTRL_PHY_INTF_SEL_RGMII	\
	FIELD_PREP_CONST(LS2010_ETH0_CTRL_PHY_INTF_SEL_MASK, 1u)
#define LS2010_ETH0_CTRL_RGMII_PHY_SEL	BIT(9)
#define LS2010_ETH0_CTRL_RX_DLY_EN		BIT(27)
#define LS2010_ETH0_CTRL_TX_DLY_EN		BIT(28)
#define LS2010_ETH0_CTRL_CFG_MASK		(LS2010_ETH0_CTRL_PHY_INTF_SEL_MASK | \
						 LS2010_ETH0_CTRL_RGMII_PHY_SEL | \
						 LS2010_ETH0_CTRL_RX_DLY_EN | \
						 LS2010_ETH0_CTRL_TX_DLY_EN)
#define LS2010_RGMII_ETH0_CTRL_BASE	(LS2010_ETH0_CTRL_PHY_INTF_SEL_RGMII | \
					 LS2010_ETH0_CTRL_RGMII_PHY_SEL)
#define LS2010_SPEED_125M		(125 * MEGA)
#define LS2010_SPEED_25M		(25 * MEGA)
#define LS2010_SPEED_2P5M		(25 * MEGA / 10)

struct ls2010_speed_entry {
	unsigned long rate;
	int speed;
	u8 rx_tap;
	u8 tx_tap;
};

static const struct ls2010_speed_entry ls2010_speeds[] = {
	{ LS2010_SPEED_125M, 1000, LS2010_RGMII_RX_TAP_1000M,
	  LS2010_RGMII_TX_TAP_1000M },
	{ LS2010_SPEED_25M, 100, LS2010_RGMII_RX_TAP_100M_10M,
	  LS2010_RGMII_TX_TAP_100M_10M },
	{ LS2010_SPEED_2P5M, 10, LS2010_RGMII_RX_TAP_100M_10M,
	  LS2010_RGMII_TX_TAP_100M_10M },
};

static const struct ls2010_speed_entry *ls2010_speed_lookup(int speed)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(ls2010_speeds); i++) {
		if (ls2010_speeds[i].speed == speed) {
			return &ls2010_speeds[i];
		}
	}
	return NULL;
}

struct ls2010_dwmac {
	struct device *dev;
	struct regmap *periph_sys;
	struct regmap *ana_pipe;
	struct regmap *pcie2_phy;
	struct regmap *top_dig;
	struct clk *tx_clk;
	struct clk *rx_clk;
	struct clk *tx125_clk;
	struct clk *rx125_clk;
	struct clk *stmmaceth_clk;
	struct clk *pclk;
	struct reset_control *tx_rst;
	struct reset_control *rx_rst;
	struct reset_control *tx125_rst;
	struct reset_control *rx125_rst;
	struct reset_control *axi_top_rst;
	struct reset_control *ahb_top_rst;
	struct reset_control *pll_top_rst;
	phy_interface_t phy_interface;
	bool is_sgmii;
};

static int ls2010_enable_top_dig_apb_gates(struct ls2010_dwmac *dwmac)
{
	u32 gates = LS2010_TOP_DIG_SYS_ANA_PIPE_APB_GATE |
		    LS2010_TOP_DIG_SYS_PCIE2_PHY_APB_GATE;

	return regmap_update_bits(dwmac->top_dig,
				  LS2010_TOP_DIG_SYS_APB_GATE_REG,
				  gates, gates);
}

static int ls2010_dwmac_bus_gate_off(struct ls2010_dwmac *dwmac)
{
	int ret;

	ret = ls2010_clk_gate_force(dwmac->stmmaceth_clk, false);
	if (ret) {
		return ret;
	}
	ret = ls2010_clk_gate_force(dwmac->pclk, false);
	if (ret) {
		return ret;
	}
	return 0;
}

static int ls2010_dwmac_bus_gate_on(struct ls2010_dwmac *dwmac)
{
	int ret;

	ret = ls2010_clk_gate_force(dwmac->stmmaceth_clk, true);
	if (ret) {
		return ret;
	}
	ret = ls2010_clk_gate_force(dwmac->pclk, true);
	if (ret) {
		return ret;
	}
	return 0;
}

static int ls2010_rgmii_ctrl_cfg(phy_interface_t interface, u32 *ctrl)
{
	u32 cfg = LS2010_RGMII_ETH0_CTRL_BASE;

	switch (interface) {
	case PHY_INTERFACE_MODE_RGMII:
		cfg |= LS2010_ETH0_CTRL_RX_DLY_EN |
		       LS2010_ETH0_CTRL_TX_DLY_EN;
		break;
	case PHY_INTERFACE_MODE_RGMII_ID:
		break;
	case PHY_INTERFACE_MODE_RGMII_RXID:
		cfg |= LS2010_ETH0_CTRL_TX_DLY_EN;
		break;
	case PHY_INTERFACE_MODE_RGMII_TXID:
		cfg |= LS2010_ETH0_CTRL_RX_DLY_EN;
		break;
	default:
		return -EOPNOTSUPP;
	}

	*ctrl = cfg;
	return 0;
}

static int ls2010_rgmii_dll_init(struct ls2010_dwmac *dwmac, u32 ctrl,
				 u32 preload)
{
	int ret;

	ret = regmap_update_bits(dwmac->periph_sys,
				 LS2010_PERIPH_SYS_ETH_DLY_CTRL,
				 LS2010_PERIPH_SYS_ETH_DLY_MASK,
				 preload);
	if (ret) {
		dev_err(dwmac->dev, "failed to preload RGMII delay line: %d\n",
			ret);
		return ret;
	}
	ret = regmap_update_bits(dwmac->periph_sys,
				 LS2010_PERIPH_SYS_ETH0_CTRL,
				 LS2010_ETH0_CTRL_CFG_MASK, ctrl);
	if (ret) {
		dev_err(dwmac->dev, "failed to program ETH0_CTRL: %d\n", ret);
	}
	return ret;
}

static int ls2010_rgmii_dll_commit(struct ls2010_dwmac *dwmac, u32 dly)
{
	int ret;

	ret = regmap_update_bits(dwmac->periph_sys,
				 LS2010_PERIPH_SYS_ETH_DLY_CTRL,
				 LS2010_PERIPH_SYS_ETH_DLY_MASK, dly);
	if (ret) {
		dev_err(dwmac->dev, "failed to write RGMII delay line: %d\n",
			ret);
		return ret;
	}
	msleep(DIV_ROUND_UP(LS2010_RGMII_DLL_SETTLE_US, USEC_PER_MSEC));
	return 0;
}

static int ls2010_rgmii_set_speed(struct ls2010_dwmac *dwmac,
				  phy_interface_t interface,
				  unsigned long rate,
				  const struct ls2010_speed_entry *entry)
{
	u32 ctrl = 0, dly = 0, preload = 0;
	u32 rx_tap, tx_tap;
	bool use_dll;
	int ret;

	ret = ls2010_rgmii_ctrl_cfg(interface, &ctrl);
	if (ret) {
		return ret;
	}
	use_dll = (ctrl & (LS2010_ETH0_CTRL_RX_DLY_EN |
			   LS2010_ETH0_CTRL_TX_DLY_EN)) != 0;
	if (use_dll) {
		rx_tap = (ctrl & LS2010_ETH0_CTRL_RX_DLY_EN) ?
			 entry->rx_tap : 0;
		tx_tap = (ctrl & LS2010_ETH0_CTRL_TX_DLY_EN) ?
			 entry->tx_tap : 0;
		preload = LS2010_RGMII_DLY_PRELOAD(rx_tap, tx_tap);
		dly = LS2010_RGMII_DLY_VALUE(rx_tap, tx_tap);
	}

	clk_disable_unprepare(dwmac->tx_clk);
	clk_disable_unprepare(dwmac->rx_clk);
	ret = ls2010_clk_gate_force(dwmac->tx_clk, false);
	if (ret) {
		dev_err(dwmac->dev, "failed to force off tx clock: %d\n", ret);
		return ret;
	}
	ret = ls2010_clk_gate_force(dwmac->rx_clk, false);
	if (ret) {
		dev_err(dwmac->dev, "failed to force off rx clock: %d\n", ret);
		return ret;
	}

	ret = reset_control_assert(dwmac->tx_rst);
	if (ret) {
		dev_err(dwmac->dev, "failed to assert tx reset: %d\n", ret);
		return ret;
	}
	ret = reset_control_assert(dwmac->rx_rst);
	if (ret) {
		dev_err(dwmac->dev, "failed to assert rx reset: %d\n", ret);
		return ret;
	}

	ret = clk_set_rate(dwmac->tx_clk, rate);
	if (ret) {
		dev_err(dwmac->dev, "failed to set tx clock %lu: %d\n",
			rate, ret);
		return ret;
	}

	if (use_dll) {
		ret = ls2010_rgmii_dll_init(dwmac, ctrl, preload);
		if (ret) {
			return ret;
		}
	} else {
		ret = regmap_update_bits(dwmac->periph_sys,
					 LS2010_PERIPH_SYS_ETH0_CTRL,
					 LS2010_ETH0_CTRL_CFG_MASK, ctrl);
		if (ret) {
			dev_err(dwmac->dev,
				"failed to program ETH0_CTRL: %d\n", ret);
			return ret;
		}
	}

	ret = reset_control_deassert(dwmac->tx_rst);
	if (ret) {
		dev_err(dwmac->dev, "failed to deassert tx reset: %d\n", ret);
		return ret;
	}
	ret = reset_control_deassert(dwmac->rx_rst);
	if (ret) {
		dev_err(dwmac->dev, "failed to deassert rx reset: %d\n", ret);
		return ret;
	}

	ret = clk_prepare_enable(dwmac->tx_clk);
	if (ret) {
		dev_err(dwmac->dev, "failed to enable tx clock: %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(dwmac->rx_clk);
	if (ret) {
		dev_err(dwmac->dev, "failed to enable rx clock: %d\n", ret);
		return ret;
	}

	if (use_dll) {
		ret = ls2010_rgmii_dll_commit(dwmac, dly);
		if (ret) {
			return ret;
		}
	}
	return 0;
}

static int ls2010_sgmii_serdes_start(struct ls2010_dwmac *dwmac)
{
	int ret;

	ret = ls2010_enable_top_dig_apb_gates(dwmac);
	if (ret) {
		return ret;
	}

	ret = regmap_write(dwmac->ana_pipe, LS2010_SERDES_CTL0, 0);
	if (ret) {
		return ret;
	}
	ret = regmap_write(dwmac->ana_pipe, LS2010_SERDES_CTL1, 0);
	if (ret) {
		return ret;
	}
	ret = regmap_write(dwmac->pcie2_phy, LS2010_SERDES_PLL_DIV,
			   LS2010_SERDES_PLL_DIV_VAL);
	if (ret) {
		return ret;
	}
	ret = regmap_write(dwmac->ana_pipe, LS2010_SERDES_CTL0,
			   LS2010_SERDES_CTL0_VAL);
	if (ret) {
		return ret;
	}
	ret = regmap_write(dwmac->ana_pipe, LS2010_SERDES_CTL1,
			   LS2010_SERDES_CTL1_VAL);
	if (ret) {
		return ret;
	}
	udelay(LS2010_SERDES_SETTLE_US);
	return regmap_write(dwmac->ana_pipe, LS2010_SERDES_CTL0,
			    LS2010_SERDES_CTL0_VAL |
			    LS2010_SERDES_CTL0_RELEASE);
}

static int ls2010_sgmii_serdes_wait(struct ls2010_dwmac *dwmac)
{
	ktime_t timeout = ktime_add_us(ktime_get(), LS2010_SERDES_LOCK_TIMEOUT_US);
	u32 status = 0;
	int ret;

	for (;;) {
		ret = regmap_read(dwmac->ana_pipe, LS2010_SGPHY_CTL2,
				  &status);
		if (ret) {
			dev_err(dwmac->dev, "failed to read sgphy_ctl2: %d\n", ret);
			return ret;
		}
		if (FIELD_GET(LS2010_SERDES_PLL_LOCK_MASK, status) ==
		    LS2010_SERDES_PLL_LOCK_EXPECTED) {
			return 0;
		}
		if (ktime_compare(ktime_get(), timeout) >= 0) {
			dev_err(dwmac->dev,
				"SerDes PLL lock timeout, sgphy_ctl2 0x%08x\n",
				status);
			return -ETIMEDOUT;
		}
		udelay(LS2010_SERDES_LOCK_POLL_US);
	}
}

static int ls2010_sgmii_pcs_wait(struct net_device *ndev)
{
	struct stmmac_priv *stpriv = netdev_priv(ndev);
	void __iomem *ioaddr = stpriv->ioaddr;
	u32 val;
	int ret;

	ret = readl_poll_timeout(ioaddr + GMAC_AN_STATUS(GMAC_PCS_BASE),
				 val, val & GMAC_AN_STATUS_ANC,
				 LS2010_PCS_POLL_US,
				 LS2010_PCS_TIMEOUT_US);
	if (ret) {
		netdev_warn(ndev, "PCS AN timeout, status 0x%08x\n", val);
		return -ETIMEDOUT;
	}

	ret = readl_poll_timeout(ioaddr + GMAC_PHYIF_CONTROL_STATUS,
				 val, val & GMAC_PHYIF_CTRLSTATUS_LNKSTS,
				 LS2010_PCS_POLL_US,
				 LS2010_PCS_TIMEOUT_US);
	if (ret) {
		netdev_warn(ndev, "PCS link timeout, status 0x%08x\n", val);
		return -ETIMEDOUT;
	}

	return 0;
}

static int ls2010_sgmii_set_rates(struct ls2010_dwmac *dwmac,
				  unsigned long rate)
{
	int ret;

	ret = clk_set_rate(dwmac->tx_clk, rate);
	if (ret) {
		dev_err(dwmac->dev, "failed to set tx clock %lu: %d\n",
			rate, ret);
		return ret;
	}
	ret = clk_set_rate(dwmac->rx_clk, rate);
	if (ret) {
		dev_err(dwmac->dev, "failed to set rx clock %lu: %d\n",
			rate, ret);
		return ret;
	}
	ret = clk_set_rate(dwmac->tx125_clk, LS2010_SPEED_125M);
	if (ret) {
		dev_err(dwmac->dev, "failed to set tx125 clock: %d\n", ret);
		return ret;
	}
	ret = clk_set_rate(dwmac->rx125_clk, LS2010_SPEED_125M);
	if (ret) {
		dev_err(dwmac->dev, "failed to set rx125 clock: %d\n", ret);
		return ret;
	}
	return 0;
}

static int ls2010_sgmii_set_speed(struct ls2010_dwmac *dwmac,
				  unsigned long rate)
{
	int ret;

	clk_disable_unprepare(dwmac->rx125_clk);
	clk_disable_unprepare(dwmac->tx125_clk);
	clk_disable_unprepare(dwmac->rx_clk);
	clk_disable_unprepare(dwmac->tx_clk);
	ret = ls2010_clk_gate_force(dwmac->tx_clk, false);
	if (ret) {
		dev_err(dwmac->dev, "failed to force off tx clock: %d\n", ret);
		return ret;
	}
	ret = ls2010_clk_gate_force(dwmac->rx_clk, false);
	if (ret) {
		dev_err(dwmac->dev, "failed to force off rx clock: %d\n", ret);
		return ret;
	}
	ret = ls2010_clk_gate_force(dwmac->tx125_clk, false);
	if (ret) {
		dev_err(dwmac->dev, "failed to force off tx125 clock: %d\n",
			ret);
		return ret;
	}
	ret = ls2010_clk_gate_force(dwmac->rx125_clk, false);
	if (ret) {
		dev_err(dwmac->dev, "failed to force off rx125 clock: %d\n",
			ret);
		return ret;
	}

	ret = ls2010_sgmii_set_rates(dwmac, rate);
	if (ret) {
		return ret;
	}

	ret = clk_prepare_enable(dwmac->tx_clk);
	if (ret) {
		dev_err(dwmac->dev, "failed to enable tx clock: %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(dwmac->rx_clk);
	if (ret) {
		dev_err(dwmac->dev, "failed to enable rx clock: %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(dwmac->tx125_clk);
	if (ret) {
		dev_err(dwmac->dev, "failed to enable tx125 clock: %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(dwmac->rx125_clk);
	if (ret) {
		dev_err(dwmac->dev, "failed to enable rx125 clock: %d\n", ret);
		return ret;
	}
	return 0;
}

static int ls2010_set_speed_value(struct ls2010_dwmac *dwmac,
				  phy_interface_t interface, int speed)
{
	const struct ls2010_speed_entry *entry;

	entry = ls2010_speed_lookup(speed);
	if (!entry) {
		return -EINVAL;
	}
	if (dwmac->is_sgmii) {
		if (interface != PHY_INTERFACE_MODE_SGMII) {
			return -EOPNOTSUPP;
		}
		return ls2010_sgmii_set_speed(dwmac, entry->rate);
	}
	return ls2010_rgmii_set_speed(dwmac, interface, entry->rate, entry);
}

static int ls2010_dwmac_init(struct platform_device *pdev, void *priv)
{
	struct ls2010_dwmac *dwmac = priv;
	int ret;

	if (!dwmac->is_sgmii) {
		return ls2010_set_speed_value(dwmac,
					      dwmac->phy_interface, 1000);
	}

	clk_disable_unprepare(dwmac->rx125_clk);
	clk_disable_unprepare(dwmac->tx125_clk);
	clk_disable_unprepare(dwmac->rx_clk);
	clk_disable_unprepare(dwmac->tx_clk);
	ret = ls2010_clk_gate_force(dwmac->tx_clk, false);
	if (ret) {
		dev_err(dwmac->dev, "failed to force off tx clock: %d\n", ret);
		return ret;
	}
	ret = ls2010_clk_gate_force(dwmac->rx_clk, false);
	if (ret) {
		dev_err(dwmac->dev, "failed to force off rx clock: %d\n", ret);
		return ret;
	}
	ret = ls2010_clk_gate_force(dwmac->tx125_clk, false);
	if (ret) {
		dev_err(dwmac->dev, "failed to force off tx125 clock: %d\n",
			ret);
		return ret;
	}
	ret = ls2010_clk_gate_force(dwmac->rx125_clk, false);
	if (ret) {
		dev_err(dwmac->dev, "failed to force off rx125 clock: %d\n",
			ret);
		return ret;
	}

	ret = ls2010_dwmac_bus_gate_off(dwmac);
	if (ret) {
		dev_err(dwmac->dev, "failed to force off bus clocks: %d\n",
			ret);
		return ret;
	}

	ret = reset_control_assert(dwmac->ahb_top_rst);
	if (ret) {
		dev_err(dwmac->dev, "failed to assert ahb-top reset: %d\n",
			ret);
		return ret;
	}
	ret = reset_control_assert(dwmac->pll_top_rst);
	if (ret) {
		dev_err(dwmac->dev, "failed to assert pll-top reset: %d\n",
			ret);
		return ret;
	}

	ret = ls2010_sgmii_serdes_start(dwmac);
	if (ret) {
		return ret;
	}

	ret = ls2010_sgmii_set_rates(dwmac, LS2010_SPEED_125M);
	if (ret) {
		return ret;
	}

	ret = reset_control_deassert(dwmac->ahb_top_rst);
	if (ret) {
		dev_err(dwmac->dev, "failed to deassert ahb-top reset: %d\n",
			ret);
		return ret;
	}
	ret = reset_control_deassert(dwmac->pll_top_rst);
	if (ret) {
		dev_err(dwmac->dev, "failed to deassert pll-top reset: %d\n",
			ret);
		return ret;
	}

	ret = ls2010_dwmac_bus_gate_on(dwmac);
	if (ret) {
		dev_err(dwmac->dev, "failed to force on bus clocks: %d\n",
			ret);
		return ret;
	}

	ret = clk_prepare_enable(dwmac->tx_clk);
	if (ret) {
		dev_err(dwmac->dev, "failed to enable tx clock: %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(dwmac->rx_clk);
	if (ret) {
		dev_err(dwmac->dev, "failed to enable rx clock: %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(dwmac->tx125_clk);
	if (ret) {
		dev_err(dwmac->dev, "failed to enable tx125 clock: %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(dwmac->rx125_clk);
	if (ret) {
		dev_err(dwmac->dev, "failed to enable rx125 clock: %d\n", ret);
		return ret;
	}

	return ls2010_sgmii_serdes_wait(dwmac);
}

static int ls2010_sgmii_mac_finish(struct net_device *ndev, void *priv,
				   unsigned int mode, phy_interface_t interface)
{
	struct stmmac_priv *stpriv = netdev_priv(ndev);
	struct ls2010_dwmac *dwmac = priv;
	int ret;

	if (!dwmac->is_sgmii) {
		return 0;
	}
	if (!stpriv->hw->pcs) {
		stmmac_pcs_ctrl_ane(stpriv, true, false, false);
	}

	ret = ls2010_sgmii_pcs_wait(ndev);
	if (ret) {
		netdev_err(ndev, "failed to wait for SGMII PCS link: %d\n", ret);
		netif_carrier_off(ndev);
	}
	return ret;
}

static int ls2010_set_clk_tx_rate(void *bsp_priv, struct clk *clk_tx_i,
				  phy_interface_t interface, int speed)
{
	struct ls2010_dwmac *dwmac = bsp_priv;

	(void)clk_tx_i;
	if (!dwmac->is_sgmii) {
		if (!phy_interface_mode_is_rgmii(interface)) {
			return -EOPNOTSUPP;
		}
		dwmac->phy_interface = interface;
		return ls2010_set_speed_value(dwmac, interface, speed);
	}

	if (interface != PHY_INTERFACE_MODE_SGMII) {
		return -EOPNOTSUPP;
	}
	dwmac->phy_interface = interface;
	return ls2010_set_speed_value(dwmac, interface, speed);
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
	dwmac->phy_interface = plat->phy_interface;
	if (plat->phy_interface == PHY_INTERFACE_MODE_SGMII) {
		dwmac->is_sgmii = true;
	} else if (phy_interface_mode_is_rgmii(plat->phy_interface)) {
		dwmac->is_sgmii = false;
	} else {
		return dev_err_probe(&pdev->dev, -EOPNOTSUPP,
				     "unsupported phy-mode: %s\n",
				     phy_modes(plat->phy_interface));
	}

	if (dwmac->is_sgmii) {
		dwmac->top_dig =
			syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							"linkedsemi,top-dig-sys");
		if (IS_ERR(dwmac->top_dig)) {
			return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->top_dig),
					     "failed to get linkedsemi,top-dig-sys\n");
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

	} else {
		dwmac->periph_sys =
			syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							"linkedsemi,periph-sys");
		if (IS_ERR(dwmac->periph_sys)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->periph_sys),
					     "failed to get linkedsemi,periph-sys\n");
		}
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

	dwmac->stmmaceth_clk = devm_clk_get(&pdev->dev, "stmmaceth");
	if (IS_ERR(dwmac->stmmaceth_clk)) {
		return dev_err_probe(&pdev->dev,
				     PTR_ERR(dwmac->stmmaceth_clk),
				     "failed to get stmmaceth clock\n");
	}
	dwmac->pclk = devm_clk_get(&pdev->dev, "pclk");
	if (IS_ERR(dwmac->pclk)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(dwmac->pclk),
				     "failed to get pclk clock\n");
	}

	if (dwmac->is_sgmii) {
		dwmac->tx125_clk = devm_clk_get(&pdev->dev, "tx125");
		if (IS_ERR(dwmac->tx125_clk)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->tx125_clk),
					     "failed to get tx125 clock\n");
		}

		dwmac->rx125_clk = devm_clk_get(&pdev->dev, "rx125");
		if (IS_ERR(dwmac->rx125_clk)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->rx125_clk),
					     "failed to get rx125 clock\n");
		}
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

	if (dwmac->is_sgmii) {
		dwmac->tx125_rst =
			devm_reset_control_get_exclusive(&pdev->dev, "tx125");
		if (IS_ERR(dwmac->tx125_rst)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->tx125_rst),
					     "failed to get tx125 reset\n");
		}

		dwmac->rx125_rst =
			devm_reset_control_get_exclusive(&pdev->dev, "rx125");
		if (IS_ERR(dwmac->rx125_rst)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->rx125_rst),
					     "failed to get rx125 reset\n");
		}

		dwmac->ahb_top_rst = devm_reset_control_get_exclusive(&pdev->dev,
								      "ahb-top");
		if (IS_ERR(dwmac->ahb_top_rst)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->ahb_top_rst),
					     "failed to get ahb-top reset\n");
		}

		dwmac->pll_top_rst = devm_reset_control_get_exclusive(&pdev->dev,
								      "pll-top");
		if (IS_ERR(dwmac->pll_top_rst)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->pll_top_rst),
					     "failed to get pll-top reset\n");
		}
	} else {
		dwmac->axi_top_rst = devm_reset_control_get_exclusive(&pdev->dev,
								      "axi-top");
		if (IS_ERR(dwmac->axi_top_rst)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->axi_top_rst),
					     "failed to get axi-top reset\n");
		}

		dwmac->ahb_top_rst = devm_reset_control_get_exclusive(&pdev->dev,
								      "ahb-top");
		if (IS_ERR(dwmac->ahb_top_rst)) {
			return dev_err_probe(&pdev->dev,
					     PTR_ERR(dwmac->ahb_top_rst),
					     "failed to get ahb-top reset\n");
		}
	}

	ret = ls2010_clk_gate_force(dwmac->tx_clk, false);
	if (ret) {
		dev_err(&pdev->dev, "failed to force off tx clock: %d\n", ret);
		return ret;
	}
	ret = ls2010_clk_gate_force(dwmac->rx_clk, false);
	if (ret) {
		dev_err(&pdev->dev, "failed to force off rx clock: %d\n", ret);
		return ret;
	}
	if (dwmac->is_sgmii) {
		ret = ls2010_clk_gate_force(dwmac->tx125_clk, false);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to force off tx125 clock: %d\n", ret);
			return ret;
		}
		ret = ls2010_clk_gate_force(dwmac->rx125_clk, false);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to force off rx125 clock: %d\n", ret);
			return ret;
		}
	}

	if (!dwmac->is_sgmii) {
		ret = ls2010_dwmac_bus_gate_off(dwmac);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to force off bus clocks: %d\n", ret);
			return ret;
		}
	}

	if (!dwmac->is_sgmii) {
		ret = reset_control_assert(dwmac->axi_top_rst);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to assert axi-top reset: %d\n", ret);
			return ret;
		}
		ret = reset_control_assert(dwmac->ahb_top_rst);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to assert ahb-top reset: %d\n", ret);
			return ret;
		}
	}
	ret = reset_control_assert(dwmac->tx_rst);
	if (ret) {
		dev_err(&pdev->dev, "failed to assert tx reset: %d\n", ret);
		return ret;
	}
	ret = reset_control_assert(dwmac->rx_rst);
	if (ret) {
		dev_err(&pdev->dev, "failed to assert rx reset: %d\n", ret);
		return ret;
	}
	if (dwmac->is_sgmii) {
		ret = reset_control_assert(dwmac->tx125_rst);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to assert tx125 reset: %d\n", ret);
			return ret;
		}
		ret = reset_control_assert(dwmac->rx125_rst);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to assert rx125 reset: %d\n", ret);
			return ret;
		}
	}

	if (!dwmac->is_sgmii) {
		ret = reset_control_deassert(dwmac->axi_top_rst);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to deassert axi-top reset: %d\n", ret);
			return ret;
		}
		ret = reset_control_deassert(dwmac->ahb_top_rst);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to deassert ahb-top reset: %d\n", ret);
			return ret;
		}
	}
	ret = reset_control_deassert(dwmac->tx_rst);
	if (ret) {
		dev_err(&pdev->dev, "failed to deassert tx reset: %d\n", ret);
		return ret;
	}
	ret = reset_control_deassert(dwmac->rx_rst);
	if (ret) {
		dev_err(&pdev->dev, "failed to deassert rx reset: %d\n", ret);
		return ret;
	}
	if (dwmac->is_sgmii) {
		ret = reset_control_deassert(dwmac->tx125_rst);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to deassert tx125 reset: %d\n", ret);
			return ret;
		}
		ret = reset_control_deassert(dwmac->rx125_rst);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to deassert rx125 reset: %d\n", ret);
			return ret;
		}
	}

	if (!dwmac->is_sgmii) {
		ret = ls2010_dwmac_bus_gate_on(dwmac);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to force on bus clocks: %d\n", ret);
			return ret;
		}
	}

	ret = clk_prepare_enable(dwmac->tx_clk);
	if (ret) {
		dev_err(&pdev->dev, "failed to enable tx clock: %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(dwmac->rx_clk);
	if (ret) {
		dev_err(&pdev->dev, "failed to enable rx clock: %d\n", ret);
		return ret;
	}
	if (dwmac->is_sgmii) {
		ret = clk_prepare_enable(dwmac->tx125_clk);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to enable tx125 clock: %d\n", ret);
			return ret;
		}
		ret = clk_prepare_enable(dwmac->rx125_clk);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to enable rx125 clock: %d\n", ret);
			return ret;
		}
	}

	plat->bsp_priv = dwmac;
	plat->clk_tx_i = dwmac->tx_clk;
	plat->set_clk_tx_rate = ls2010_set_clk_tx_rate;
	plat->mac_finish = ls2010_sgmii_mac_finish;
	plat->init = ls2010_dwmac_init;

	ret = stmmac_pltfr_probe(pdev, plat, &stmmac_res);
	if (ret) {
		return ret;
	}
	return 0;
}

static void ls2010_dwmac_remove(struct platform_device *pdev)
{
	struct ls2010_dwmac *dwmac = get_stmmac_bsp_priv(&pdev->dev);
	int err;

	stmmac_pltfr_remove(pdev);

	if (dwmac->is_sgmii) {
		clk_disable_unprepare(dwmac->rx125_clk);
		clk_disable_unprepare(dwmac->tx125_clk);
	}
	clk_disable_unprepare(dwmac->rx_clk);
	clk_disable_unprepare(dwmac->tx_clk);
	err = ls2010_dwmac_bus_gate_off(dwmac);
	if (err) {
		dev_err(&pdev->dev, "failed to force off bus clocks: %d\n",
			err);
	}
	err = reset_control_assert(dwmac->tx_rst);
	if (err) {
		dev_err(&pdev->dev, "failed to assert tx reset: %d\n", err);
	}
	err = reset_control_assert(dwmac->rx_rst);
	if (err) {
		dev_err(&pdev->dev, "failed to assert rx reset: %d\n", err);
	}
	if (dwmac->is_sgmii) {
		err = reset_control_assert(dwmac->tx125_rst);
		if (err) {
			dev_err(&pdev->dev, "failed to assert tx125 reset: %d\n",
				err);
		}
		err = reset_control_assert(dwmac->rx125_rst);
		if (err) {
			dev_err(&pdev->dev, "failed to assert rx125 reset: %d\n",
				err);
		}
		err = reset_control_assert(dwmac->ahb_top_rst);
		if (err) {
			dev_err(&pdev->dev, "failed to assert ahb-top reset: %d\n",
				err);
		}
		err = reset_control_assert(dwmac->pll_top_rst);
		if (err) {
			dev_err(&pdev->dev, "failed to assert pll-top reset: %d\n",
				err);
		}
	} else {
		err = reset_control_assert(dwmac->axi_top_rst);
		if (err) {
			dev_err(&pdev->dev, "failed to assert axi-top reset: %d\n",
				err);
		}
		err = reset_control_assert(dwmac->ahb_top_rst);
		if (err) {
			dev_err(&pdev->dev, "failed to assert ahb-top reset: %d\n",
				err);
		}
	}
}

static const struct of_device_id ls2010_dwmac_match[] = {
	{ .compatible = "linkedsemi,dwmac-5.20" },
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
