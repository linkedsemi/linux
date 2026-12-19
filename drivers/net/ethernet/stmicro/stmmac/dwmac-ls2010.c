// SPDX-License-Identifier: GPL-2.0

#include <linux/bitfield.h>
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
#define LS2010_RGMII_RX_TAP_OTHER		0u
#define LS2010_RGMII_TX_TAP_OTHER		59u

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
#define LS2010_SERDES_SETTLE_US		10
#define LS2010_SERDES_LOCK_POLL_US		100
#define LS2010_SERDES_LOCK_TIMEOUT_US		200000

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
#define LS2010_ETH0_CTRL_RX_DLY_EN		BIT(27)
#define LS2010_ETH0_CTRL_TX_DLY_EN		BIT(28)
#define LS2010_ETH0_CTRL_CFG_MASK		(LS2010_ETH0_CTRL_PHY_INTF_SEL_MASK | \
						 LS2010_ETH0_CTRL_RGMII_PHY_SEL | \
						 LS2010_ETH0_CTRL_RX_DLY_EN | \
						 LS2010_ETH0_CTRL_TX_DLY_EN)
#define LS2010_RGMII_ETH0_CTRL_BASE	(LS2010_ETH0_CTRL_PHY_INTF_SEL_RGMII | \
					 LS2010_ETH0_CTRL_RGMII_PHY_SEL)
#define LS2010_RGMII_DLL_SETTLE_US		1100
#define LS2010_RGMII_DLL_SETTLE_RANGE_US	100
#define LS2010_RGMII_DLL_RETRY		3
#define LS2010_SPEED_125M		125000000UL
#define LS2010_SPEED_25M		25000000UL
#define LS2010_SPEED_2P5M		2500000UL

struct ls2010_speed_entry {
	int speed;
	unsigned long rate;
	u8 rx_tap;
	u8 tx_tap;
};

static const struct ls2010_speed_entry ls2010_speeds[] = {
	{ 1000, LS2010_SPEED_125M, LS2010_RGMII_RX_TAP_1000M,
	  LS2010_RGMII_TX_TAP_1000M },
	{ 100, LS2010_SPEED_25M, LS2010_RGMII_RX_TAP_OTHER,
	  LS2010_RGMII_TX_TAP_OTHER },
	{ 10, LS2010_SPEED_2P5M, LS2010_RGMII_RX_TAP_OTHER,
	  LS2010_RGMII_TX_TAP_OTHER },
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
	void __iomem *mac;
	bool is_sgmii;
	phy_interface_t phy_interface;
	bool link_failed;
	spinlock_t pcs_lock;
	struct regmap *periph_sys;
	struct regmap *ana_pipe;
	struct regmap *pcie2_phy;
	struct clk *stmmac_clk;
	struct clk *pclk;
	struct clk *tx_clk;
	struct clk *rx_clk;
	struct clk *tx125_clk;
	struct clk *rx125_clk;
	struct reset_control *tx_rst;
	struct reset_control *rx_rst;
	struct reset_control *tx125_rst;
	struct reset_control *rx125_rst;
};

static void ls2010_clk_action(void *data)
{
	clk_disable_unprepare(data);
}

static int ls2010_sysc_write(struct regmap *map, unsigned int reg,
			     unsigned int val)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(linkedsemi_sysc_lock(), flags);
	ret = regmap_write(map, reg, val);
	spin_unlock_irqrestore(linkedsemi_sysc_lock(), flags);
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

static int ls2010_assert_resets(struct ls2010_dwmac *dwmac)
{
	struct reset_control *resets[] = {
		dwmac->tx_rst, dwmac->rx_rst,
		dwmac->tx125_rst, dwmac->rx125_rst,
	};
	int i, ret, first = 0;

	for (i = 0; i < ARRAY_SIZE(resets); i++) {
		if (!resets[i]) {
			continue;
		}
		ret = reset_control_assert(resets[i]);
		if (ret) {
			dev_err(dwmac->dev, "failed to assert reset: %d\n", ret);
			if (!first) {
				first = ret;
			}
		}
	}
	return first;
}

static int ls2010_resets_status(struct ls2010_dwmac *dwmac,
				bool *asserted)
{
	struct reset_control *resets[] = {
		dwmac->tx_rst, dwmac->rx_rst,
		dwmac->tx125_rst, dwmac->rx125_rst,
	};
	int i, ret;

	*asserted = false;
	for (i = 0; i < ARRAY_SIZE(resets); i++) {
		if (!resets[i])
			continue;
		ret = reset_control_status(resets[i]);
		if (ret < 0) {
			dev_err(dwmac->dev, "failed to read reset status: %d\n",
				ret);
			return ret;
		}
		if (ret)
			*asserted = true;
	}
	return 0;
}

static void ls2010_rgmii_clks_disable(struct ls2010_dwmac *dwmac)
{
	clk_disable_unprepare(dwmac->tx_clk);
	clk_disable_unprepare(dwmac->rx_clk);
	if (dwmac->tx125_clk) {
		clk_disable_unprepare(dwmac->tx125_clk);
	}
	if (dwmac->rx125_clk) {
		clk_disable_unprepare(dwmac->rx125_clk);
	}
}

static int ls2010_rgmii_clks_enable(struct ls2010_dwmac *dwmac)
{
	int ret;

	ret = clk_prepare_enable(dwmac->tx_clk);
	if (ret) {
		dev_err(dwmac->dev, "failed to enable tx clock: %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(dwmac->rx_clk);
	if (ret) {
		dev_err(dwmac->dev, "failed to enable rx clock: %d\n", ret);
		goto err_tx;
	}
	if (dwmac->tx125_clk) {
		ret = clk_prepare_enable(dwmac->tx125_clk);
		if (ret) {
			dev_err(dwmac->dev,
				"failed to enable tx125 clock: %d\n", ret);
			goto err_rx;
		}
	}
	if (dwmac->rx125_clk) {
		ret = clk_prepare_enable(dwmac->rx125_clk);
		if (ret) {
			dev_err(dwmac->dev,
				"failed to enable rx125 clock: %d\n", ret);
			goto err_tx125;
		}
	}
	return 0;

err_tx125:
	if (dwmac->tx125_clk) {
		clk_disable_unprepare(dwmac->tx125_clk);
	}
err_rx:
	clk_disable_unprepare(dwmac->rx_clk);
err_tx:
	clk_disable_unprepare(dwmac->tx_clk);
	return ret;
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

static int ls2010_rgmii_restore_ctrl(struct ls2010_dwmac *dwmac,
				     u32 old_ctrl)
{
	int ret;

	ret = linkedsemi_sysc_update_bits(dwmac->periph_sys,
					  LS2010_PERIPH_SYS_ETH0_CTRL,
					  LS2010_ETH0_CTRL_CFG_MASK, old_ctrl);
	if (ret) {
		dev_err(dwmac->dev, "failed to restore ETH0_CTRL: %d\n", ret);
	}
	return ret;
}

static int ls2010_rgmii_dll_restore(struct ls2010_dwmac *dwmac,
				    u32 old_ctrl, u32 old_dly)
{
	int ret, err;

	ret = linkedsemi_sysc_update_bits(dwmac->periph_sys,
					  LS2010_PERIPH_SYS_ETH_DLY_CTRL,
					  LS2010_PERIPH_SYS_ETH_DLY_MASK,
					  old_dly);
	if (ret) {
		dev_err(dwmac->dev, "failed to restore ETH_DLY_CTRL: %d\n", ret);
	}
	err = ls2010_rgmii_restore_ctrl(dwmac, old_ctrl);
	return ret ?: err;
}

static int ls2010_rgmii_dll_init(struct ls2010_dwmac *dwmac, u32 ctrl,
				 u32 preload)
{
	int ret;

	ret = linkedsemi_sysc_update_bits(dwmac->periph_sys,
					  LS2010_PERIPH_SYS_ETH_DLY_CTRL,
					  LS2010_PERIPH_SYS_ETH_DLY_MASK,
					  preload);
	if (ret) {
		dev_err(dwmac->dev, "failed to preload RGMII delay line: %d\n",
			ret);
		return ret;
	}
	ret = linkedsemi_sysc_update_bits(dwmac->periph_sys,
					  LS2010_PERIPH_SYS_ETH0_CTRL,
					  LS2010_ETH0_CTRL_CFG_MASK, ctrl);
	if (ret) {
		dev_err(dwmac->dev, "failed to program ETH0_CTRL: %d\n", ret);
	}
	return ret;
}

static int ls2010_rgmii_dll_commit(struct ls2010_dwmac *dwmac, u32 ctrl,
				   u32 dly)
{
	u32 ctrl_val = 0;
	u32 dly_val = 0;
	int ret;

	ret = linkedsemi_sysc_update_bits(dwmac->periph_sys,
					  LS2010_PERIPH_SYS_ETH_DLY_CTRL,
					  LS2010_PERIPH_SYS_ETH_DLY_MASK, dly);
	if (ret) {
		dev_err(dwmac->dev, "failed to write RGMII delay line: %d\n",
			ret);
		return ret;
	}
	usleep_range(LS2010_RGMII_DLL_SETTLE_US,
		     LS2010_RGMII_DLL_SETTLE_US +
		     LS2010_RGMII_DLL_SETTLE_RANGE_US);
	ret = regmap_read(dwmac->periph_sys, LS2010_PERIPH_SYS_ETH_DLY_CTRL,
			  &dly_val);
	if (ret) {
		dev_err(dwmac->dev, "failed to read RGMII delay line: %d\n", ret);
		return ret;
	}
	ret = regmap_read(dwmac->periph_sys, LS2010_PERIPH_SYS_ETH0_CTRL,
			  &ctrl_val);
	if (ret) {
		dev_err(dwmac->dev, "failed to read ETH0_CTRL: %d\n", ret);
		return ret;
	}
	if ((dly_val & LS2010_PERIPH_SYS_ETH_DLY_MASK) != dly ||
	    (ctrl_val & LS2010_ETH0_CTRL_CFG_MASK) != ctrl) {
		dev_warn(dwmac->dev,
			 "RGMII delay mismatch: ctrl 0x%x/0x%x dly 0x%x/0x%x\n",
			 (u32)(ctrl_val & LS2010_ETH0_CTRL_CFG_MASK),
			 (u32)ctrl,
			 (u32)(dly_val & LS2010_PERIPH_SYS_ETH_DLY_MASK),
			 (u32)dly);
		return -EIO;
	}
	return 0;
}

static int ls2010_rgmii_set_speed(struct ls2010_dwmac *dwmac,
				  struct clk *clk_tx_i,
				  phy_interface_t interface,
				  unsigned long rate,
				  const struct ls2010_speed_entry *entry)
{
	struct clk *tx_clk = clk_tx_i ?: dwmac->tx_clk;
	u32 ctrl = 0, dly = 0, preload = 0, old_ctrl = 0, old_dly = 0;
	u32 rx_tap, tx_tap;
	unsigned int attempt;
	bool use_dll;
	bool clks_on = false;
	bool regs_saved = false;
	bool tx_rate_changed = false;
	bool resets_asserted = false;
	bool restore_resets_asserted = false;
	unsigned long old_tx_rate;
	int ret, err;

	ret = ls2010_rgmii_ctrl_cfg(interface, &ctrl);
	if (ret) {
		return ret;
	}
	ret = ls2010_resets_status(dwmac, &resets_asserted);
	if (ret)
		return ret;
	restore_resets_asserted = resets_asserted;
	old_tx_rate = clk_get_rate(tx_clk);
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

	ls2010_rgmii_clks_disable(dwmac);

	ret = ls2010_assert_resets(dwmac);
	if (ret) {
		dev_err(dwmac->dev, "failed to assert RGMII resets: %d\n", ret);
		goto err_restore;
	}
	resets_asserted = true;
	ret = clk_set_rate(tx_clk, rate);
	if (ret) {
		dev_err(dwmac->dev, "failed to set tx clock %lu: %d\n",
			rate, ret);
		goto err_restore;
	}
	tx_rate_changed = true;
	ret = regmap_read(dwmac->periph_sys, LS2010_PERIPH_SYS_ETH0_CTRL,
			  &old_ctrl);
	if (ret) {
		dev_err(dwmac->dev, "failed to read ETH0_CTRL: %d\n", ret);
		goto err_restore;
	}
	if (use_dll) {
		ret = regmap_read(dwmac->periph_sys,
				  LS2010_PERIPH_SYS_ETH_DLY_CTRL, &old_dly);
		if (ret) {
			dev_err(dwmac->dev,
				"failed to read ETH_DLY_CTRL: %d\n", ret);
			goto err_restore;
		}
	}
	regs_saved = true;

	for (attempt = 0; attempt < LS2010_RGMII_DLL_RETRY; attempt++) {
		if (use_dll) {
			ret = ls2010_rgmii_dll_init(dwmac, ctrl, preload);
		} else {
			ret = linkedsemi_sysc_update_bits(dwmac->periph_sys,
							  LS2010_PERIPH_SYS_ETH0_CTRL,
							  LS2010_ETH0_CTRL_CFG_MASK,
							  ctrl);
			if (ret) {
				dev_err(dwmac->dev,
					"failed to program ETH0_CTRL: %d\n", ret);
			}
		}
		if (ret) {
			goto err_restore;
		}

		ret = ls2010_rgmii_clks_enable(dwmac);
		if (ret) {
			goto err_restore;
		}
		clks_on = true;

		ret = ls2010_deassert_resets(dwmac);
		if (ret) {
			goto err_restore;
		}
		resets_asserted = false;

		if (!use_dll) {
			return 0;
		}
		ret = ls2010_rgmii_dll_commit(dwmac, ctrl, dly);
		if (!ret) {
			return 0;
		}
		dev_err(dwmac->dev,
			"RGMII delay commit failed on attempt %u: %d\n",
			attempt + 1, ret);
		ls2010_rgmii_clks_disable(dwmac);
		clks_on = false;
		err = ls2010_assert_resets(dwmac);
		if (err) {
			dev_err(dwmac->dev,
				"failed to assert RGMII resets for retry: %d\n",
				err);
			goto err_restore;
		}
		resets_asserted = true;
	}
	ret = -EIO;

err_restore:
	if (clks_on) {
		ls2010_rgmii_clks_disable(dwmac);
		clks_on = false;
	}
	if (!resets_asserted) {
		err = ls2010_assert_resets(dwmac);
		if (err) {
			dev_err(dwmac->dev,
				"failed to assert RGMII resets during restore: %d\n",
				err);
		} else {
			resets_asserted = true;
		}
	}
	if (regs_saved) {
		if (use_dll) {
			err = ls2010_rgmii_dll_restore(dwmac, old_ctrl, old_dly);
		} else {
			err = ls2010_rgmii_restore_ctrl(dwmac, old_ctrl);
		}
		if (err) {
			dev_err(dwmac->dev,
				"failed to restore RGMII control: %d\n", err);
		}
	}
	if (tx_rate_changed) {
		err = clk_set_rate(tx_clk, old_tx_rate);
		if (err) {
			dev_err(dwmac->dev,
				"failed to restore tx clock %lu: %d\n",
				old_tx_rate, err);
		}
	}
	err = ls2010_rgmii_clks_enable(dwmac);
	if (err) {
		dev_err(dwmac->dev,
			"failed to restore RGMII clocks: %d\n", err);
	}
	if (restore_resets_asserted) {
		if (!resets_asserted) {
			dev_err(dwmac->dev,
				"RGMII resets could not be restored asserted\n");
		}
	} else {
		err = ls2010_deassert_resets(dwmac);
		if (err) {
			dev_err(dwmac->dev,
				"failed to deassert RGMII resets during restore: %d\n",
				err);
		} else {
			resets_asserted = false;
		}
	}
	return ret;
}

static int ls2010_sgmii_serdes_start(struct ls2010_dwmac *dwmac)
{
	int ret;

	ret = linkedsemi_sysc_enable_top_dig_apb_gates(dwmac->dev);
	if (ret) {
		return ret;
	}

	ret = ls2010_sysc_write(dwmac->ana_pipe, LS2010_SERDES_CTL0, 0);
	if (ret) {
		return ret;
	}
	ret = ls2010_sysc_write(dwmac->ana_pipe, LS2010_SERDES_CTL1, 0);
	if (ret) {
		return ret;
	}
	ret = ls2010_sysc_write(dwmac->pcie2_phy, LS2010_SERDES_PLL_DIV,
				LS2010_SERDES_PLL_DIV_VAL);
	if (ret) {
		return ret;
	}
	ret = ls2010_sysc_write(dwmac->ana_pipe, LS2010_SERDES_CTL0,
				LS2010_SERDES_CTL0_VAL);
	if (ret) {
		return ret;
	}
	ret = ls2010_sysc_write(dwmac->ana_pipe, LS2010_SERDES_CTL1,
				LS2010_SERDES_CTL1_VAL);
	if (ret) {
		return ret;
	}
	udelay(LS2010_SERDES_SETTLE_US);
	return ls2010_sysc_write(dwmac->ana_pipe, LS2010_SERDES_CTL0,
				  LS2010_SERDES_CTL0_VAL |
				  LS2010_SERDES_CTL0_RELEASE);
}

static int ls2010_sgmii_serdes_wait(struct ls2010_dwmac *dwmac)
{
	u32 status = 0;
	int ret;

	ret = regmap_read_poll_timeout(dwmac->ana_pipe, LS2010_SGPHY_CTL2,
				       status,
				       FIELD_GET(LS2010_SERDES_PLL_LOCK_MASK,
						 status) ==
				       LS2010_SERDES_PLL_LOCK_EXPECTED,
				       LS2010_SERDES_LOCK_POLL_US,
				       LS2010_SERDES_LOCK_TIMEOUT_US);
	if (ret) {
		dev_err(dwmac->dev,
			"SerDes PLL lock timeout, sgphy_ctl2 0x%08x\n",
			status);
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

static int ls2010_set_speed_value(struct ls2010_dwmac *dwmac,
				  struct clk *clk_tx_i,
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
		return ls2010_sgmii_set_speed(dwmac, clk_tx_i, entry->rate);
	}
	return ls2010_rgmii_set_speed(dwmac, clk_tx_i, interface, entry->rate,
				      entry);
}

static int ls2010_dwmac_init(struct platform_device *pdev, void *priv)
{
	struct ls2010_dwmac *dwmac = priv;
	int ret;

	if (!dwmac->is_sgmii) {
		return ls2010_set_speed_value(dwmac, dwmac->tx_clk,
					      dwmac->phy_interface, 1000);
	}

	ret = ls2010_sgmii_serdes_start(dwmac);
	if (ret) {
		return ret;
	}

	ret = ls2010_set_speed_value(dwmac, dwmac->tx_clk,
				     dwmac->phy_interface, 1000);
	if (ret) {
		return ret;
	}

	return ls2010_sgmii_serdes_wait(dwmac);
}

static int ls2010_sgmii_mac_finish(struct net_device *ndev, void *priv,
				   unsigned int mode, phy_interface_t interface)
{
	struct ls2010_dwmac *dwmac = priv;
	int ret, aerr;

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
		aerr = ls2010_assert_resets(dwmac);
		if (aerr) {
			dev_err(dwmac->dev,
				"failed to assert resets after PCS failure: %d\n",
				aerr);
		}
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
		if (!phy_interface_mode_is_rgmii(interface)) {
			return -EOPNOTSUPP;
		}
		dwmac->phy_interface = interface;
		return ls2010_set_speed_value(dwmac, clk_tx_i, interface, speed);
	}

	if (interface != PHY_INTERFACE_MODE_SGMII) {
		return -EOPNOTSUPP;
	}
	dwmac->phy_interface = interface;
	return ls2010_set_speed_value(dwmac, clk_tx_i, interface, speed);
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
	spin_lock_init(&dwmac->pcs_lock);

	if (dwmac->is_sgmii) {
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
		int aerr = ls2010_assert_resets(dwmac);

		if (aerr) {
			dev_err(&pdev->dev, "failed to assert resets: %d\n", aerr);
		}
	}
	return ret;
}

static void ls2010_dwmac_remove(struct platform_device *pdev)
{
	struct ls2010_dwmac *dwmac = get_stmmac_bsp_priv(&pdev->dev);
	int err;

	stmmac_pltfr_remove(pdev);
	if (dwmac) {
		err = ls2010_assert_resets(dwmac);
		if (err) {
			dev_err(&pdev->dev, "failed to assert resets: %d\n", err);
		}
	}
}

static const struct of_device_id ls2010_dwmac_match[] = {
	{ .compatible = "linkedsemi,ls2010-dwmac" },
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
