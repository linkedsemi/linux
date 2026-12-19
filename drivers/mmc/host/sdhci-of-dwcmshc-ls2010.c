// SPDX-License-Identifier: GPL-2.0

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/linkedsemi/sysc.h>
#include <linux/mfd/syscon.h>
#include <linux/mmc/mmc.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/sizes.h>

#include "sdhci-pltfm.h"

#define SDHCI_DWCMSHC_ARG2_STUFF	GENMASK(31, 16)

#define DWCMSHC_LS_MSHC_CTRL_R		0x508
#define DWCMSHC_LS_CMD_CONFLICT_CHECK	BIT(0)
#define DWCMSHC_LS_EMMC_CTRL_R		0x52C
#define DWCMSHC_LS_EMMC_CTL0		0x138
#define DWCMSHC_LS_EMMC_CTL0_STABLE_MASK	GENMASK(25, 21)
#define DWCMSHC_LS_EMMC_CTL0_OVERRIDE_MASK	GENMASK(29, 26)
#define DWCMSHC_LS_EMMC_CTL0_STABLE	(BIT(21) | BIT(22) | BIT(23) | BIT(24) | BIT(25))
#define DWCMSHC_LS_EMMC_CTL0_OVERRIDE	(BIT(26) | BIT(28))
#define DWCMSHC_LS_EMMC_CTL0_MASK	(DWCMSHC_LS_EMMC_CTL0_STABLE_MASK | \
					 DWCMSHC_LS_EMMC_CTL0_OVERRIDE_MASK)
#define DWCMSHC_LS_EMMC_CTL0_VALUE	(DWCMSHC_LS_EMMC_CTL0_STABLE | \
					 DWCMSHC_LS_EMMC_CTL0_OVERRIDE)

#define DWCMSHC_CARD_IS_EMMC		BIT(0)
#define DWCMSHC_EMMC_RST_N		BIT(2)
#define DWCMSHC_EMMC_RST_N_OE		BIT(3)

#define DWCMSHC_LS_PIPE_TX_CFG		0x144
#define DWCMSHC_LS_PIPE_TAP		0x148
#define DWCMSHC_LS_PIPE_CTRL		0x14c
#define DWCMSHC_LS_TAP_PRELOAD		(BIT(18) | BIT(7))
#define DWCMSHC_LS_PIPE_TX_CFG_MASK	GENMASK(26, 24)
#define DWCMSHC_LS_PIPE_TAP_MASK	GENMASK(18, 0)
#define DWCMSHC_LS_PIPE_CTRL_MASK	GENMASK(9, 8)
#define DWCMSHC_LS_PIPE_DLL_LOCK		BIT(0)
#define DWCMSHC_LS_PIPE_DLL_IN_SEL		BIT(14)
#define DWCMSHC_LS_PIPE_DLL_HALF_CLK_MODE	BIT(13)
#define DWCMSHC_LS_PIPE_DLL_PHASE_DETECT_MASK	GENMASK(10, 8)
#define DWCMSHC_LS_PIPE_TX_DLL_SEL		BIT(24)
#define DWCMSHC_LS_PIPE_DLL_EN_MASK		DWCMSHC_LS_PIPE_TX_DLL_SEL
#define DWCMSHC_LS_PIPE_TX_CFG_WRITE_MASK	(DWCMSHC_LS_PIPE_TX_CFG_MASK | \
						 DWCMSHC_LS_PIPE_DLL_IN_SEL | \
						 DWCMSHC_LS_PIPE_DLL_HALF_CLK_MODE | \
						 DWCMSHC_LS_PIPE_DLL_PHASE_DETECT_MASK)
#define DWCMSHC_LS_PIPE_DLL_LOCK_POLL_US	100
#define DWCMSHC_LS_PIPE_DLL_LOCK_TIMEOUT_US	10000
#define DWCMSHC_LS_TAP_MAX		127u
#define DWCMSHC_LS_TAP_ENABLE		BIT(10)
#define DWCMSHC_LS_TAP_RX_MASK		GENMASK(17, 11)
#define DWCMSHC_LS_TAP_TX_MASK		GENMASK(6, 0)
#define DWCMSHC_LS_TAP_RX(v)		FIELD_PREP(DWCMSHC_LS_TAP_RX_MASK, (v))
#define DWCMSHC_LS_TAP_TX(v)		FIELD_PREP(DWCMSHC_LS_TAP_TX_MASK, (v))
#define DWCMSHC_LS_TAP_RX_CONST(v)	\
	FIELD_PREP_CONST(DWCMSHC_LS_TAP_RX_MASK, (v))
#define DWCMSHC_LS_TAP_TX_CONST(v)	\
	FIELD_PREP_CONST(DWCMSHC_LS_TAP_TX_MASK, (v))
#define DWCMSHC_LS_TAP_VALUE(rx, tx)	(DWCMSHC_LS_TAP_RX(rx) | \
					 DWCMSHC_LS_TAP_ENABLE | \
					 DWCMSHC_LS_TAP_TX(tx))
#define DWCMSHC_LS_TAP_VALUE_CONST(rx, tx) \
	(DWCMSHC_LS_TAP_RX_CONST(rx) | \
	 DWCMSHC_LS_TAP_ENABLE | \
	 DWCMSHC_LS_TAP_TX_CONST(tx))
#define DWCMSHC_LS_INIT_HZ		400000u
#define DWCMSHC_LS_RESET_PULSE_US	1
#define DWCMSHC_LS_RST_LOW_MIN_US	1000
#define DWCMSHC_LS_RST_LOW_MAX_US	2000
#define DWCMSHC_LS_VQMMC_UV		1800000
#define DWCMSHC_LS_INT_STABLE_POLL_US	10
#define DWCMSHC_LS_INT_STABLE_TIMEOUT_US	20000
#define DWCMSHC_LS_TAP_SETTLE_US	1100
#define DWCMSHC_LS_TAP_SETTLE_RANGE_US	100

#define FLAG_IO_FIXED_1V8		BIT(0)

#define BOUNDARY_OK(addr, len) \
	((addr | (SZ_128M - 1)) == ((addr + len - 1) | (SZ_128M - 1)))

struct linkedsemi_priv {
	bool vendor_init_done;
	bool clks_enabled;
	bool parents_changed;
	bool clk_saved;
	u8 ddr52_tx;
	u8 ddr52_rx;
	struct regmap *pipe;
	spinlock_t *lock;
	u8 rst_state[6];
	struct clk_bulk_data clks[6];
	struct reset_control *rst[6];
	struct clk *cpll_clk;
	struct clk *pad_clk;
	struct clk *xtal_clk;
	struct clk *tx_mux;
	struct clk *rx_mux;
	struct clk *core_mux;
	struct clk *tm_mux;
	struct clk *old_tx_parent;
	struct clk *old_rx_parent;
	struct clk *old_core_parent;
	struct clk *old_tm_parent;
	unsigned long old_tx_rate;
	unsigned long old_rx_rate;
	unsigned long old_core_rate;
	unsigned long old_tm_rate;
	u16 saved_clk_ctrl;
	u32 saved_max_clk;
	u32 saved_actual_clock;
	struct clk *saved_tx_parent;
	struct clk *saved_rx_parent;
	struct clk *saved_core_parent;
	struct clk *saved_tm_parent;
};

struct dwcmshc_priv {
	void *priv;
	u16 flags;
};

struct dwcmshc_ls_gear {
	unsigned int max_hz;
	u32 tx_cfg;
	u32 tap;
	u32 rx_src;
	u32 rx_div;
};

static const char * const dwcmshc_ls_clk_names[] = {
	"axi", "ahb", "core", "tm", "tx", "rx",
};

static const char * const dwcmshc_ls_rst_names[] = {
	"axi", "ahb", "core", "tx", "tm", "rx",
};

#define DWCMSHC_LS_GEAR_25M_MAX_HZ	25000000u
#define DWCMSHC_LS_GEAR_52M_MAX_HZ	52000000u
#define DWCMSHC_LS_GEAR_25M_TX_CFG	FIELD_PREP_CONST(DWCMSHC_LS_PIPE_TX_CFG_MASK, 2u)
#define DWCMSHC_LS_GEAR_25M_TAP		0u
#define DWCMSHC_LS_GEAR_25M_RX_SRC	4u
#define DWCMSHC_LS_GEAR_25M_RX_DIV	0u
#define DWCMSHC_LS_GEAR_50M_TX_CFG	FIELD_PREP_CONST(DWCMSHC_LS_PIPE_TX_CFG_MASK, 4u)
#define DWCMSHC_LS_GEAR_50M_RX_TAP	64u
#define DWCMSHC_LS_GEAR_50M_TX_TAP	54u
#define DWCMSHC_LS_GEAR_50M_TAP		DWCMSHC_LS_TAP_VALUE_CONST( \
						DWCMSHC_LS_GEAR_50M_RX_TAP, \
						DWCMSHC_LS_GEAR_50M_TX_TAP)
#define DWCMSHC_LS_GEAR_50M_RX_SRC	2u
#define DWCMSHC_LS_GEAR_50M_RX_DIV	3u

static const struct dwcmshc_ls_gear dwcmshc_ls_gears[] = {
	{ DWCMSHC_LS_GEAR_25M_MAX_HZ, DWCMSHC_LS_GEAR_25M_TX_CFG,
	  DWCMSHC_LS_GEAR_25M_TAP, DWCMSHC_LS_GEAR_25M_RX_SRC,
	  DWCMSHC_LS_GEAR_25M_RX_DIV },
	{ DWCMSHC_LS_GEAR_52M_MAX_HZ, DWCMSHC_LS_GEAR_50M_TX_CFG,
	  DWCMSHC_LS_GEAR_50M_TAP, DWCMSHC_LS_GEAR_50M_RX_SRC,
	  DWCMSHC_LS_GEAR_50M_RX_DIV },
};

static const struct dwcmshc_ls_gear *dwcmshc_ls_gear(unsigned int hz)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(dwcmshc_ls_gears); i++) {
		if (hz <= dwcmshc_ls_gears[i].max_hz) {
			return &dwcmshc_ls_gears[i];
		}
	}

	return NULL;
}

static void dwcmshc_adma_write_desc(struct sdhci_host *host, void **desc,
				    dma_addr_t addr, int len, unsigned int cmd)
{
	int tmplen, offset;

	if (likely(!len || BOUNDARY_OK(addr, len))) {
		sdhci_adma_write_desc(host, desc, addr, len, cmd);
		return;
	}

	offset = addr & (SZ_128M - 1);
	tmplen = SZ_128M - offset;
	sdhci_adma_write_desc(host, desc, addr, tmplen, cmd);

	addr += tmplen;
	len -= tmplen;
	sdhci_adma_write_desc(host, desc, addr, len, cmd);
}

static void dwcmshc_reset(struct sdhci_host *host, u8 mask)
{
	sdhci_reset(host, mask);

	if (mask & SDHCI_RESET_CMD) {
		sdhci_writel(host, SDHCI_INT_RESPONSE, SDHCI_INT_STATUS);
	}
}

static void dwcmshc_ls_vendor_init(struct sdhci_host *host,
				   struct dwcmshc_priv *dwc_priv)
{
	struct linkedsemi_priv *priv = dwc_priv->priv;
	u16 mshc_ctrl, emmc_ctrl;

	mshc_ctrl = sdhci_readw(host, DWCMSHC_LS_MSHC_CTRL_R);
	sdhci_writew(host, mshc_ctrl & ~DWCMSHC_LS_CMD_CONFLICT_CHECK,
		     DWCMSHC_LS_MSHC_CTRL_R);

	emmc_ctrl = sdhci_readw(host, DWCMSHC_LS_EMMC_CTRL_R);
	emmc_ctrl |= DWCMSHC_CARD_IS_EMMC | DWCMSHC_EMMC_RST_N_OE;
	if (!priv->vendor_init_done) {
		sdhci_writew(host, emmc_ctrl & ~DWCMSHC_EMMC_RST_N,
			     DWCMSHC_LS_EMMC_CTRL_R);
		usleep_range(DWCMSHC_LS_RST_LOW_MIN_US,
			     DWCMSHC_LS_RST_LOW_MAX_US);
	}
	emmc_ctrl |= DWCMSHC_EMMC_RST_N;
	sdhci_writew(host, emmc_ctrl, DWCMSHC_LS_EMMC_CTRL_R);

	{
		unsigned long flags;
		int err, rd_err;
		u32 ctl0 = 0;

		spin_lock_irqsave(priv->lock, flags);
		err = regmap_update_bits(priv->pipe, DWCMSHC_LS_EMMC_CTL0,
					 DWCMSHC_LS_EMMC_CTL0_MASK,
					 DWCMSHC_LS_EMMC_CTL0_VALUE);
		rd_err = 0;
		if (!err) {
			rd_err = regmap_read(priv->pipe, DWCMSHC_LS_EMMC_CTL0,
					      &ctl0);
		}
		spin_unlock_irqrestore(priv->lock, flags);

		if (err) {
			dev_err(mmc_dev(host->mmc),
				"failed to set EMMC_CTL0 soft signals: %d\n", err);
		} else if (rd_err) {
			dev_err(mmc_dev(host->mmc),
				"failed to read EMMC_CTL0 soft signals\n");
		} else if ((ctl0 & DWCMSHC_LS_EMMC_CTL0_MASK) !=
			   DWCMSHC_LS_EMMC_CTL0_VALUE) {
			dev_err(mmc_dev(host->mmc),
				"EMMC_CTL0 soft-signal mismatch: 0x%08x\n", ctl0);
		}
	}

	if (!priv->vendor_init_done) {
		priv->vendor_init_done = true;
	}
}

static void dwcmshc_ls_sdhci_reset(struct sdhci_host *host, u8 mask)
{
	struct sdhci_pltfm_host *pltfm_host = sdhci_priv(host);
	struct dwcmshc_priv *dwc_priv = sdhci_pltfm_priv(pltfm_host);

	dwcmshc_reset(host, mask);

	if (dwc_priv->flags & FLAG_IO_FIXED_1V8) {
		u16 ctrl_2 = sdhci_readw(host, SDHCI_HOST_CONTROL2);

		if (!(ctrl_2 & SDHCI_CTRL_VDD_180)) {
			ctrl_2 |= SDHCI_CTRL_VDD_180;
			sdhci_writew(host, ctrl_2, SDHCI_HOST_CONTROL2);
		}
	}

	if (mask & SDHCI_RESET_ALL) {
		dwcmshc_ls_vendor_init(host, dwc_priv);
	}
}

static int dwcmshc_ls_pipe_tap_preload_locked(struct linkedsemi_priv *priv,
					      u32 tap)
{
	return regmap_update_bits(priv->pipe, DWCMSHC_LS_PIPE_TAP,
				  DWCMSHC_LS_PIPE_TAP_MASK,
				  tap | DWCMSHC_LS_TAP_PRELOAD);
}

static int dwcmshc_ls_pipe_tap_commit_locked(struct linkedsemi_priv *priv,
					     u32 tap)
{
	int ret;

	ret = regmap_update_bits(priv->pipe, DWCMSHC_LS_PIPE_TAP,
				 DWCMSHC_LS_PIPE_TAP_MASK, tap);
	if (!ret) {
		ret = regmap_update_bits(priv->pipe, DWCMSHC_LS_PIPE_CTRL,
					 DWCMSHC_LS_PIPE_CTRL_MASK, 0);
	}
	return ret;
}

static u32 dwcmshc_ls_phy_tap(struct linkedsemi_priv *priv,
			      const struct dwcmshc_ls_gear *gear,
			      unsigned int timing)
{
	if (timing == MMC_TIMING_MMC_DDR52) {
		u32 tap = DWCMSHC_LS_TAP_VALUE(priv->ddr52_rx,
					       priv->ddr52_tx);

		return tap;
	}
	return gear->tap;
}

static int dwcmshc_ls_phy_preload(struct device *dev,
				  struct linkedsemi_priv *priv,
				  const struct dwcmshc_ls_gear *gear,
				  unsigned int timing)
{
	struct regmap *pipe = priv->pipe;
	unsigned long flags;
	u32 tap = dwcmshc_ls_phy_tap(priv, gear, timing);
	int ret;

	spin_lock_irqsave(priv->lock, flags);
	ret = regmap_update_bits(pipe, DWCMSHC_LS_PIPE_TX_CFG,
				 DWCMSHC_LS_PIPE_TX_CFG_WRITE_MASK,
				 gear->tx_cfg);
	if (!ret) {
		ret = dwcmshc_ls_pipe_tap_preload_locked(priv, tap);
	}
	spin_unlock_irqrestore(priv->lock, flags);
	if (ret) {
		dev_err(dev, "delay line preload failed: %d\n", ret);
	}
	return ret;
}

static int dwcmshc_ls_phy_commit(struct device *dev,
				 struct linkedsemi_priv *priv,
				 const struct dwcmshc_ls_gear *gear,
				 unsigned int timing)
{
	struct regmap *pipe = priv->pipe;
	unsigned long flags;
	u32 tap = dwcmshc_ls_phy_tap(priv, gear, timing);
	u32 val = 0;
	u32 tap_val = 0;
	u32 tx_cfg_val = 0;
	u32 dll_status = 0;
	bool dll_enabled = false;
	bool tap_mismatch = false;
	bool tx_cfg_mismatch = false;
	int ret;

	spin_lock_irqsave(priv->lock, flags);
	ret = dwcmshc_ls_pipe_tap_commit_locked(priv, tap);
	spin_unlock_irqrestore(priv->lock, flags);
	if (ret) {
		dev_err(dev, "delay line apply failed: %d\n", ret);
		return ret;
	}
	usleep_range(DWCMSHC_LS_TAP_SETTLE_US,
		     DWCMSHC_LS_TAP_SETTLE_US +
		     DWCMSHC_LS_TAP_SETTLE_RANGE_US);
	spin_lock_irqsave(priv->lock, flags);
	ret = regmap_read(pipe, DWCMSHC_LS_PIPE_TAP, &val);
	if (!ret && (val & DWCMSHC_LS_PIPE_TAP_MASK) != tap) {
		tap_mismatch = true;
		tap_val = val & DWCMSHC_LS_PIPE_TAP_MASK;
		ret = -EIO;
	}
	if (!ret) {
		ret = regmap_read(pipe, DWCMSHC_LS_PIPE_TX_CFG, &val);
		if (!ret) {
			tx_cfg_val = val & DWCMSHC_LS_PIPE_TX_CFG_MASK;
			dll_enabled = (val & DWCMSHC_LS_PIPE_DLL_EN_MASK) != 0;
		}
	}
	if (!ret && tx_cfg_val != gear->tx_cfg) {
		tx_cfg_mismatch = true;
		ret = -EIO;
	}
	spin_unlock_irqrestore(priv->lock, flags);
	if (tap_mismatch) {
		dev_err(dev, "delay line tap mismatch: 0x%x (expected 0x%x)\n",
			tap_val, tap);
	}
	if (tx_cfg_mismatch) {
		dev_err(dev, "delay line tx cfg mismatch: 0x%x (expected 0x%x)\n",
			tx_cfg_val, gear->tx_cfg);
	}
	if (!ret && dll_enabled) {
		ret = regmap_read_poll_timeout(pipe, DWCMSHC_LS_PIPE_CTRL,
					       dll_status,
					       dll_status & DWCMSHC_LS_PIPE_DLL_LOCK,
					       DWCMSHC_LS_PIPE_DLL_LOCK_POLL_US,
					       DWCMSHC_LS_PIPE_DLL_LOCK_TIMEOUT_US);
		if (ret) {
			dev_err(dev,
				"delay line DLL lock timeout: ctrl 0x%x\n",
				dll_status);
		}
	}
	if (ret) {
		dev_err(dev, "delay line apply failed: %d\n", ret);
		return ret;
	}
	return 0;
}

static void dwcmshc_ls_pipe_restore(struct device *dev,
				    struct linkedsemi_priv *priv,
				    u32 tx_cfg, u32 tap, u32 ctrl)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(priv->lock, flags);
	ret = regmap_update_bits(priv->pipe, DWCMSHC_LS_PIPE_TX_CFG,
				 DWCMSHC_LS_PIPE_TX_CFG_WRITE_MASK, tx_cfg);
	if (!ret) {
		ret = regmap_update_bits(priv->pipe, DWCMSHC_LS_PIPE_TAP,
					 DWCMSHC_LS_PIPE_TAP_MASK, tap);
	}
	if (!ret) {
		ret = regmap_update_bits(priv->pipe, DWCMSHC_LS_PIPE_CTRL,
					 DWCMSHC_LS_PIPE_CTRL_MASK, ctrl);
	}
	spin_unlock_irqrestore(priv->lock, flags);
	if (ret) {
		dev_err(dev, "failed to restore delay line registers: %d\n", ret);
	}
}

static void dwcmshc_ls_restore_clock(struct sdhci_host *host,
				    struct linkedsemi_priv *priv,
				    struct clk *old_rx_parent,
				    unsigned long old_tx_rate,
				    unsigned long old_rx_rate)
{
	struct clk *tx_clk = priv->clks[4].clk;
	struct clk *rx_clk = priv->clks[5].clk;
	int err;

	if (old_rx_parent) {
		err = clk_set_parent(priv->rx_mux, old_rx_parent);
		if (err) {
			dev_err(mmc_dev(host->mmc),
				"failed to restore rx mux parent: %d\n", err);
		}
	}
	err = clk_set_rate(tx_clk, old_tx_rate);
	if (err) {
		dev_err(mmc_dev(host->mmc), "failed to restore tx rate: %d\n", err);
	}
	err = clk_set_rate(rx_clk, old_rx_rate);
	if (err) {
		dev_err(mmc_dev(host->mmc), "failed to restore rx rate: %d\n", err);
	}
	err = clk_prepare_enable(tx_clk);
	if (err) {
		dev_err(mmc_dev(host->mmc), "failed to re-enable tx clk: %d\n", err);
	}
	err = clk_prepare_enable(rx_clk);
	if (err) {
		dev_err(mmc_dev(host->mmc), "failed to re-enable rx clk: %d\n", err);
	}
}

static void dwcmshc_ls_set_clock(struct sdhci_host *host, unsigned int clock)
{
	struct sdhci_pltfm_host *pltfm_host = sdhci_priv(host);
	struct dwcmshc_priv *dwc_priv = sdhci_pltfm_priv(pltfm_host);
	struct linkedsemi_priv *priv = dwc_priv->priv;
	const struct dwcmshc_ls_gear *gear = NULL;
	struct clk *tx_clk, *rx_clk, *old_rx_parent = NULL;
	unsigned long old_tx_rate = 0, old_rx_rate = 0;
	unsigned long rx_hz = 0;
	unsigned int base = 0;
	unsigned int old_max_clk = host->max_clk;
	unsigned long flags;
	u32 old_actual_clock = host->mmc->actual_clock;
	u16 old_clk_ctrl = sdhci_readw(host, SDHCI_CLOCK_CONTROL);
	bool clks_on = false;
	bool pipe_saved = false;
	u32 old_pipe_tx_cfg = 0;
	u32 old_pipe_tap = 0;
	u32 old_pipe_ctrl = 0;
	u16 clk_ctrl;
	int err = 0;

	if (!priv || !clock) {
		sdhci_set_clock(host, clock);
		return;
	}

	tx_clk = priv->clks[4].clk;
	rx_clk = priv->clks[5].clk;
	old_rx_parent = clk_get_parent(priv->rx_mux);
	if (IS_ERR_OR_NULL(old_rx_parent)) {
		dev_err(mmc_dev(host->mmc), "failed to get rx mux parent\n");
		old_rx_parent = NULL;
	}
	old_tx_rate = clk_get_rate(tx_clk);
	old_rx_rate = clk_get_rate(rx_clk);

	clk_disable_unprepare(tx_clk);
	clk_disable_unprepare(rx_clk);
	clks_on = false;

	err = clk_set_rate(tx_clk, clock);
	if (err) {
		dev_err(mmc_dev(host->mmc),
			"tx clk rate %u failed: %d\n", clock, err);
		goto fail;
	}
	base = clk_get_rate(tx_clk);
	if (!base) {
		err = -EINVAL;
		dev_err(mmc_dev(host->mmc), "tx clk rate is zero\n");
		goto fail;
	}
	dev_dbg(mmc_dev(host->mmc), "tx clock requested %u Hz, actual %u Hz\n",
		clock, base);
	gear = dwcmshc_ls_gear(base);
	if (!gear) {
		err = base > DWCMSHC_LS_GEAR_52M_MAX_HZ ?
		      -EOPNOTSUPP : -EINVAL;
		dev_err(mmc_dev(host->mmc),
			"requested %u Hz, actual %u Hz unsupported (DDR52 limit %u Hz): %d\n",
			clock, base, DWCMSHC_LS_GEAR_52M_MAX_HZ, err);
		goto fail;
	}

	if (gear->rx_src == 2u) {
		err = clk_set_parent(priv->rx_mux, priv->cpll_clk);
		if (err) {
			dev_err(mmc_dev(host->mmc),
				"rx mux select failed: %d\n", err);
			goto fail;
		}
		rx_hz = clk_get_rate(priv->cpll_clk) /
			(gear->rx_div + 1u);
	} else {
		err = clk_set_parent(priv->rx_mux, priv->pad_clk);
		if (err) {
			dev_err(mmc_dev(host->mmc),
				"rx mux select failed: %d\n", err);
			goto fail;
		}
		rx_hz = clk_get_rate(priv->pad_clk);
	}
	if (!rx_hz) {
		err = -EINVAL;
		dev_err(mmc_dev(host->mmc), "rx clk rate is zero\n");
		goto fail;
	}
	err = clk_set_rate(rx_clk, rx_hz);
	if (err) {
		dev_err(mmc_dev(host->mmc),
			"rx clk rate %lu failed: %d\n", rx_hz, err);
		goto fail;
	}

	sdhci_writew(host, 0, SDHCI_CLOCK_CONTROL);
	sdhci_writew(host, SDHCI_CLOCK_INT_EN | SDHCI_CLOCK_PLL_EN,
		     SDHCI_CLOCK_CONTROL);
	if (priv->pipe) {
		spin_lock_irqsave(priv->lock, flags);
		err = regmap_read(priv->pipe, DWCMSHC_LS_PIPE_TX_CFG,
				  &old_pipe_tx_cfg);
		if (!err) {
			err = regmap_read(priv->pipe, DWCMSHC_LS_PIPE_TAP,
					  &old_pipe_tap);
		}
		if (!err) {
			err = regmap_read(priv->pipe, DWCMSHC_LS_PIPE_CTRL,
					  &old_pipe_ctrl);
		}
		spin_unlock_irqrestore(priv->lock, flags);
		if (err) {
			dev_err(mmc_dev(host->mmc),
				"failed to read delay line registers: %d\n", err);
			goto fail;
		}
		pipe_saved = true;
		err = dwcmshc_ls_phy_preload(mmc_dev(host->mmc), priv, gear,
					     host->timing);
		if (err) {
			dev_err(mmc_dev(host->mmc),
				"failed to preload delay line: %d\n", err);
			goto fail;
		}
	}
	err = clk_prepare_enable(tx_clk);
	if (err) {
		dev_err(mmc_dev(host->mmc),
			"tx clk enable failed: %d\n", err);
		goto fail;
	}
	err = clk_prepare_enable(rx_clk);
	if (err) {
		clk_disable_unprepare(tx_clk);
		dev_err(mmc_dev(host->mmc),
			"rx clk enable failed: %d\n", err);
		goto fail;
	}
	clks_on = true;

	host->max_clk = base;
	host->mmc->actual_clock = base;

	if (priv->pipe) {
		err = dwcmshc_ls_phy_commit(mmc_dev(host->mmc), priv, gear,
					    host->timing);
		if (err) {
			goto fail;
		}
	}

	sdhci_writew(host, SDHCI_CLOCK_INT_EN | SDHCI_CLOCK_CARD_EN |
			    SDHCI_CLOCK_PLL_EN,
		     SDHCI_CLOCK_CONTROL);
	err = readw_poll_timeout(host->ioaddr + SDHCI_CLOCK_CONTROL,
				 clk_ctrl,
				 clk_ctrl & SDHCI_CLOCK_INT_STABLE,
				 DWCMSHC_LS_INT_STABLE_POLL_US,
				 DWCMSHC_LS_INT_STABLE_TIMEOUT_US);
	if (err) {
		dev_err(mmc_dev(host->mmc),
			"clock stable poll failed: %d\n", err);
		goto fail;
	}
	return;

fail:
	if (clks_on) {
		clk_disable_unprepare(tx_clk);
		clk_disable_unprepare(rx_clk);
		clks_on = false;
	}
	if (priv->pipe && pipe_saved) {
		dwcmshc_ls_pipe_restore(mmc_dev(host->mmc), priv,
					old_pipe_tx_cfg, old_pipe_tap,
					old_pipe_ctrl);
	}
	dwcmshc_ls_restore_clock(host, priv, old_rx_parent, old_tx_rate,
				 old_rx_rate);
	host->max_clk = old_max_clk;
	host->mmc->actual_clock = old_actual_clock;
	sdhci_writew(host, old_clk_ctrl, SDHCI_CLOCK_CONTROL);
}

static void dwcmshc_ls_deinit(struct device *dev, struct dwcmshc_priv *dwc_priv)
{
	struct linkedsemi_priv *priv = dwc_priv ? dwc_priv->priv : NULL;
	int i, err;

	if (!priv) {
		return;
	}

	for (i = 0; i < 6; i++) {
		if (!priv->rst_state[i] || IS_ERR_OR_NULL(priv->rst[i])) {
			continue;
		}
		err = reset_control_assert(priv->rst[i]);
		if (err) {
			dev_warn(dev, "failed to assert reset %s: %d\n",
				 dwcmshc_ls_rst_names[i], err);
		} else {
			priv->rst_state[i] = 0;
		}
	}

	if (priv->clks_enabled) {
		clk_bulk_disable_unprepare(6, priv->clks);
		priv->clks_enabled = false;
	}

	if (priv->parents_changed) {
		if (priv->tx_mux && priv->old_tx_parent) {
			err = clk_set_parent(priv->tx_mux, priv->old_tx_parent);
			if (err) {
				dev_warn(dev, "failed to restore tx mux parent: %d\n",
					 err);
			}
		}
		if (priv->core_mux && priv->old_core_parent) {
			err = clk_set_parent(priv->core_mux, priv->old_core_parent);
			if (err) {
				dev_warn(dev, "failed to restore core mux parent: %d\n",
					 err);
			}
		}
		if (priv->tm_mux && priv->old_tm_parent) {
			err = clk_set_parent(priv->tm_mux, priv->old_tm_parent);
			if (err) {
				dev_warn(dev, "failed to restore tm mux parent: %d\n",
					 err);
			}
		}
		if (priv->rx_mux && priv->old_rx_parent) {
			err = clk_set_parent(priv->rx_mux, priv->old_rx_parent);
			if (err) {
				dev_warn(dev, "failed to restore rx mux parent: %d\n",
					 err);
			}
		}
		if (priv->clks[4].clk && priv->old_tx_rate) {
			err = clk_set_rate(priv->clks[4].clk, priv->old_tx_rate);
			if (err) {
				dev_warn(dev, "failed to restore tx rate: %d\n", err);
			}
		}
		if (priv->clks[5].clk && priv->old_rx_rate) {
			err = clk_set_rate(priv->clks[5].clk, priv->old_rx_rate);
			if (err) {
				dev_warn(dev, "failed to restore rx rate: %d\n", err);
			}
		}
		if (priv->clks[2].clk && priv->old_core_rate) {
			err = clk_set_rate(priv->clks[2].clk, priv->old_core_rate);
			if (err) {
				dev_warn(dev, "failed to restore core rate: %d\n", err);
			}
		}
		if (priv->clks[3].clk && priv->old_tm_rate) {
			err = clk_set_rate(priv->clks[3].clk, priv->old_tm_rate);
			if (err) {
				dev_warn(dev, "failed to restore tm rate: %d\n", err);
			}
		}
		priv->old_tx_parent = NULL;
		priv->old_core_parent = NULL;
		priv->old_tm_parent = NULL;
		priv->old_rx_parent = NULL;
		priv->parents_changed = false;
	}

}

static int dwcmshc_ls_init(struct device *dev, struct sdhci_host *host,
			   struct dwcmshc_priv *dwc_priv)
{
	struct linkedsemi_priv *priv;
	unsigned long core_hz, tm_hz, rx_init_hz;
	int i, err;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv) {
		return -ENOMEM;
	}

	priv->lock = linkedsemi_sysc_lock();
	dwc_priv->priv = priv;
	{
		struct regulator *vqmmc;
		bool fixed_1v8 = false;

		vqmmc = devm_regulator_get_optional(dev, "vqmmc");
		if (!IS_ERR(vqmmc)) {
			int volt = regulator_get_voltage(vqmmc);

			if (volt < 0) {
				dev_warn(dev, "failed to read vqmmc voltage: %d\n", volt);
			} else if (volt == DWCMSHC_LS_VQMMC_UV) {
				fixed_1v8 = true;
			} else {
				dev_warn(dev, "vqmmc voltage %d uV is not 1.8 V\n", volt);
			}
		} else if (PTR_ERR(vqmmc) != -ENODEV) {
			dev_warn(dev, "failed to get vqmmc regulator: %ld\n",
				 PTR_ERR(vqmmc));
		}

		if (fixed_1v8) {
			dwc_priv->flags |= FLAG_IO_FIXED_1V8;
			host->flags &= ~SDHCI_SIGNALING_330;
			host->flags |= SDHCI_SIGNALING_180;
		} else {
			dwc_priv->flags &= ~FLAG_IO_FIXED_1V8;
		}
	}

	for (i = 0; i < 6; i++) {
		priv->clks[i].id = dwcmshc_ls_clk_names[i];
	}
	err = devm_clk_bulk_get(dev, 6, priv->clks);
	if (err) {
		dev_err(dev, "failed to get eMMC clocks: %d\n", err);
		goto err;
	}

	for (i = 0; i < 6; i++) {
		priv->rst[i] = devm_reset_control_get_exclusive(dev,
							      dwcmshc_ls_rst_names[i]);
		if (IS_ERR(priv->rst[i])) {
			err = PTR_ERR(priv->rst[i]);
			dev_err(dev, "failed to get reset %s: %d\n",
				dwcmshc_ls_rst_names[i], err);
			goto err;
		}
	}

	priv->cpll_clk = devm_clk_get(dev, "cpll200");
	if (IS_ERR(priv->cpll_clk)) {
		err = PTR_ERR(priv->cpll_clk);
		dev_err(dev, "failed to get cpll 200m: %d\n", err);
		goto err;
	}
	priv->xtal_clk = devm_clk_get(dev, "xtal25");
	if (IS_ERR(priv->xtal_clk)) {
		err = PTR_ERR(priv->xtal_clk);
		dev_err(dev, "failed to get xtal 25m: %d\n", err);
		goto err;
	}
	priv->pad_clk = devm_clk_get(dev, "pad");
	if (IS_ERR(priv->pad_clk)) {
		err = PTR_ERR(priv->pad_clk);
		dev_err(dev, "failed to get emmc pad clock: %d\n", err);
		goto err;
	}
	priv->tx_mux = devm_clk_get(dev, "tx_mux");
	if (IS_ERR(priv->tx_mux)) {
		err = PTR_ERR(priv->tx_mux);
		dev_err(dev, "failed to get emmc tx mux: %d\n", err);
		goto err;
	}
	priv->rx_mux = devm_clk_get(dev, "rx_mux");
	if (IS_ERR(priv->rx_mux)) {
		err = PTR_ERR(priv->rx_mux);
		dev_err(dev, "failed to get emmc rx mux: %d\n", err);
		goto err;
	}
	priv->core_mux = devm_clk_get(dev, "core_mux");
	if (IS_ERR(priv->core_mux)) {
		err = PTR_ERR(priv->core_mux);
		dev_err(dev, "failed to get emmc core mux: %d\n", err);
		goto err;
	}
	priv->tm_mux = devm_clk_get(dev, "tm_mux");
	if (IS_ERR(priv->tm_mux)) {
		err = PTR_ERR(priv->tm_mux);
		dev_err(dev, "failed to get emmc tm mux: %d\n", err);
		goto err;
	}

	priv->old_tx_rate = clk_get_rate(priv->clks[4].clk);
	priv->old_rx_rate = clk_get_rate(priv->clks[5].clk);
	priv->old_core_rate = clk_get_rate(priv->clks[2].clk);
	priv->old_tm_rate = clk_get_rate(priv->clks[3].clk);

	for (i = 0; i < 6; i++) {
		err = reset_control_assert(priv->rst[i]);
		if (err) {
			dev_err(dev, "failed to assert reset %s: %d\n",
				dwcmshc_ls_rst_names[i], err);
			goto err;
		}
		priv->rst_state[i] = 1;
	}
	udelay(DWCMSHC_LS_RESET_PULSE_US);

	priv->old_tx_parent = clk_get_parent(priv->tx_mux);
	priv->old_core_parent = clk_get_parent(priv->core_mux);
	priv->old_tm_parent = clk_get_parent(priv->tm_mux);
	priv->old_rx_parent = clk_get_parent(priv->rx_mux);
	priv->parents_changed = true;

	err = clk_set_parent(priv->tx_mux, priv->cpll_clk);
	if (err) {
		dev_err(dev, "failed to select tx mux: %d\n", err);
		goto err;
	}
	err = clk_set_parent(priv->core_mux, priv->cpll_clk);
	if (err) {
		dev_err(dev, "failed to select core mux: %d\n", err);
		goto err;
	}
	err = clk_set_parent(priv->tm_mux, priv->xtal_clk);
	if (err) {
		dev_err(dev, "failed to select tm mux: %d\n", err);
		goto err;
	}
	err = clk_set_parent(priv->rx_mux, priv->pad_clk);
	if (err) {
		dev_err(dev, "failed to select rx mux: %d\n", err);
		goto err;
	}

	core_hz = clk_get_rate(priv->cpll_clk);
	if (!core_hz) {
		err = -EINVAL;
		dev_err(dev, "cpll200 clock rate is zero\n");
		goto err;
	}
	tm_hz = clk_get_rate(priv->xtal_clk);
	if (!tm_hz) {
		err = -EINVAL;
		dev_err(dev, "xtal clock rate is zero\n");
		goto err;
	}
	rx_init_hz = clk_get_rate(priv->pad_clk);
	if (!rx_init_hz) {
		err = -EINVAL;
		dev_err(dev, "pad clock rate is zero\n");
		goto err;
	}

	err = clk_set_rate(priv->clks[2].clk, core_hz);
	if (err) {
		dev_err(dev, "failed to set core clock: %d\n", err);
		goto err;
	}
	err = clk_set_rate(priv->clks[3].clk, tm_hz);
	if (err) {
		dev_err(dev, "failed to set tm clock: %d\n", err);
		goto err;
	}
	err = clk_set_rate(priv->clks[4].clk, DWCMSHC_LS_INIT_HZ);
	if (err) {
		dev_err(dev, "failed to set tx clock: %d\n", err);
		goto err;
	}
	err = clk_set_rate(priv->clks[5].clk, rx_init_hz);
	if (err) {
		dev_err(dev, "failed to set rx clock: %d\n", err);
		goto err;
	}

	err = clk_bulk_prepare_enable(6, priv->clks);
	if (err) {
		dev_err(dev, "failed to enable eMMC clocks: %d\n", err);
		goto err;
	}
	priv->clks_enabled = true;

	for (i = 0; i < 6; i++) {
		err = reset_control_deassert(priv->rst[i]);
		if (err) {
			dev_err(dev, "failed to deassert reset %s: %d\n",
				dwcmshc_ls_rst_names[i], err);
			goto err;
		}
		priv->rst_state[i] = 2;
	}

	priv->pipe = syscon_regmap_lookup_by_phandle(dev->of_node,
						     "linkedsemi,pipe-sys");
	if (IS_ERR(priv->pipe)) {
		err = PTR_ERR(priv->pipe);
		dev_err_probe(dev, err, "failed to get linkedsemi,pipe-sys\n");
		goto err;
	}

	return 0;

err:
	dwcmshc_ls_deinit(dev, dwc_priv);
	return err;
}

static void dwcmshc_ls_postinit(struct sdhci_host *host,
				struct dwcmshc_priv *dwc_priv)
{
	struct linkedsemi_priv *priv = dwc_priv->priv;
	struct device *dev = mmc_dev(host->mmc);
	bool has_ddr18;

	if (!priv) {
		return;
	}

	has_ddr18 = device_property_read_bool(dev, "mmc-ddr-1_8v");

	host->mmc->caps &= ~(MMC_CAP_SD_HIGHSPEED | MMC_CAP_UHS);
	host->mmc->caps2 &= ~(MMC_CAP2_HS200 | MMC_CAP2_HS400 | MMC_CAP2_HS400_ES);
	if (has_ddr18) {
		host->mmc->caps &= ~(MMC_CAP_3_3V_DDR | MMC_CAP_1_2V_DDR);
		host->mmc->caps |= MMC_CAP_1_8V_DDR;
	} else {
		host->mmc->caps &= ~MMC_CAP_DDR;
	}
}

static unsigned int dwcmshc_get_max_clock(struct sdhci_host *host)
{
	struct sdhci_pltfm_host *pltfm_host = sdhci_priv(host);

	if (pltfm_host->clk) {
		return sdhci_pltfm_clk_get_max_clock(host);
	} else {
		return pltfm_host->clock;
	}
}

static void dwcmshc_check_auto_cmd23(struct mmc_host *mmc,
				     struct mmc_request *mrq)
{
	struct sdhci_host *host = mmc_priv(mmc);

	if (mrq->sbc && (mrq->sbc->arg & SDHCI_DWCMSHC_ARG2_STUFF)) {
		host->flags &= ~SDHCI_AUTO_CMD23;
	} else {
		host->flags |= SDHCI_AUTO_CMD23;
	}
}

static void dwcmshc_request(struct mmc_host *mmc, struct mmc_request *mrq)
{
	dwcmshc_check_auto_cmd23(mmc, mrq);

	sdhci_request(mmc, mrq);
}

static void dwcmshc_ls_set_uhs_signaling(struct sdhci_host *host,
					 unsigned int timing)
{
	struct sdhci_pltfm_host *pltfm_host = sdhci_priv(host);
	struct dwcmshc_priv *priv = sdhci_pltfm_priv(pltfm_host);
	u16 ctrl_2;

	if (timing != MMC_TIMING_LEGACY &&
	    timing != MMC_TIMING_MMC_HS &&
	    timing != MMC_TIMING_MMC_DDR52) {
		dev_err(mmc_dev(host->mmc),
			"unsupported timing %u, falling back to legacy\n",
			timing);
		timing = MMC_TIMING_LEGACY;
	}

	ctrl_2 = sdhci_readw(host, SDHCI_HOST_CONTROL2);
	ctrl_2 &= ~SDHCI_CTRL_UHS_MASK;
	if (timing == MMC_TIMING_MMC_HS) {
		ctrl_2 |= SDHCI_CTRL_UHS_SDR25;
	} else if (timing == MMC_TIMING_MMC_DDR52) {
		ctrl_2 |= SDHCI_CTRL_UHS_DDR50;
	} else {
		ctrl_2 |= SDHCI_CTRL_UHS_SDR12;
	}

	if (priv->flags & FLAG_IO_FIXED_1V8) {
		ctrl_2 |= SDHCI_CTRL_VDD_180;
	}
	sdhci_writew(host, ctrl_2, SDHCI_HOST_CONTROL2);
}

static const struct sdhci_ops sdhci_dwcmshc_ls_ops = {
	.set_clock		= dwcmshc_ls_set_clock,
	.set_bus_width		= sdhci_set_bus_width,
	.set_uhs_signaling	= dwcmshc_ls_set_uhs_signaling,
	.get_max_clock		= dwcmshc_get_max_clock,
	.reset			= dwcmshc_ls_sdhci_reset,
	.adma_write_desc	= dwcmshc_adma_write_desc,
};

static const struct sdhci_pltfm_data sdhci_dwcmshc_ls_pdata = {
	.ops = &sdhci_dwcmshc_ls_ops,
	.quirks = SDHCI_QUIRK_CAP_CLOCK_BASE_BROKEN,
	.quirks2 = SDHCI_QUIRK2_PRESET_VALUE_BROKEN,
};

static void dwcmshc_ls_disable_card_clk(struct sdhci_host *host)
{
	u16 ctrl;

	ctrl = sdhci_readw(host, SDHCI_CLOCK_CONTROL);
	if (ctrl & SDHCI_CLOCK_CARD_EN) {
		ctrl &= ~SDHCI_CLOCK_CARD_EN;
		sdhci_writew(host, ctrl, SDHCI_CLOCK_CONTROL);
	}
}

static void dwcmshc_ls_enable_card_clk(struct sdhci_host *host)
{
	u16 ctrl;

	ctrl = sdhci_readw(host, SDHCI_CLOCK_CONTROL);
	if ((ctrl & SDHCI_CLOCK_INT_EN) && !(ctrl & SDHCI_CLOCK_CARD_EN)) {
		ctrl |= SDHCI_CLOCK_CARD_EN;
		sdhci_writew(host, ctrl, SDHCI_CLOCK_CONTROL);
	}
}

static int dwcmshc_ls_runtime_suspend(struct device *dev)
{
	struct sdhci_host *host = dev_get_drvdata(dev);

	dwcmshc_ls_disable_card_clk(host);

	return 0;
}

static int dwcmshc_ls_runtime_resume(struct device *dev)
{
	struct sdhci_host *host = dev_get_drvdata(dev);

	dwcmshc_ls_enable_card_clk(host);

	return 0;
}

static int dwcmshc_ls_suspend(struct device *dev)
{
	struct sdhci_host *host = dev_get_drvdata(dev);
	struct sdhci_pltfm_host *pltfm_host = sdhci_priv(host);
	struct dwcmshc_priv *dwc_priv = sdhci_pltfm_priv(pltfm_host);
	struct linkedsemi_priv *priv = dwc_priv->priv;
	int ret;

	ret = pm_runtime_resume(dev);
	if (ret < 0) {
		return ret;
	}

	priv->saved_clk_ctrl = sdhci_readw(host, SDHCI_CLOCK_CONTROL);
	priv->saved_max_clk = host->max_clk;
	priv->saved_actual_clock = host->mmc->actual_clock;
	priv->saved_tx_parent = clk_get_parent(priv->tx_mux);
	priv->saved_rx_parent = clk_get_parent(priv->rx_mux);
	priv->saved_core_parent = clk_get_parent(priv->core_mux);
	priv->saved_tm_parent = clk_get_parent(priv->tm_mux);
	priv->clk_saved = true;
	dwcmshc_ls_disable_card_clk(host);

	ret = sdhci_suspend_host(host);
	if (ret) {
		dwcmshc_ls_enable_card_clk(host);
		priv->clk_saved = false;
		return ret;
	}

	if (priv->clks_enabled) {
		clk_bulk_disable_unprepare(6, priv->clks);
		priv->clks_enabled = false;
	}

	return 0;
}

enum {
	DWCMSHC_LS_PIPE_SAVE_TX_CFG,
	DWCMSHC_LS_PIPE_SAVE_TAP,
	DWCMSHC_LS_PIPE_SAVE_CTRL,
	DWCMSHC_LS_PIPE_SAVE_NUM,
};

static int dwcmshc_ls_pipe_save(struct linkedsemi_priv *priv, u32 *vals)
{
	static const u32 regs[DWCMSHC_LS_PIPE_SAVE_NUM] = {
		[DWCMSHC_LS_PIPE_SAVE_TX_CFG] = DWCMSHC_LS_PIPE_TX_CFG,
		[DWCMSHC_LS_PIPE_SAVE_TAP] = DWCMSHC_LS_PIPE_TAP,
		[DWCMSHC_LS_PIPE_SAVE_CTRL] = DWCMSHC_LS_PIPE_CTRL,
	};
	unsigned long flags;
	unsigned int i;
	int ret = 0;

	spin_lock_irqsave(priv->lock, flags);
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = regmap_read(priv->pipe, regs[i], &vals[i]);
		if (ret) {
			vals[i] = 0;
			break;
		}
	}
	spin_unlock_irqrestore(priv->lock, flags);
	return ret;
}

static void dwcmshc_ls_resume_phy_fail(struct device *dev,
				       struct linkedsemi_priv *priv,
				       const u32 *old_vals, bool pipe_saved,
				       bool tx_on, bool rx_on)
{
	struct clk *tx_clk = priv->clks[4].clk;
	struct clk *rx_clk = priv->clks[5].clk;
	int clk_ret;

	if (tx_on) {
		clk_disable_unprepare(tx_clk);
		tx_on = false;
	}
	if (rx_on) {
		clk_disable_unprepare(rx_clk);
		rx_on = false;
	}
	if (pipe_saved) {
		dwcmshc_ls_pipe_restore(dev, priv,
					old_vals[DWCMSHC_LS_PIPE_SAVE_TX_CFG],
					old_vals[DWCMSHC_LS_PIPE_SAVE_TAP],
					old_vals[DWCMSHC_LS_PIPE_SAVE_CTRL]);
	}
	if (!tx_on) {
		clk_ret = clk_prepare_enable(tx_clk);
		tx_on = !clk_ret;
		if (clk_ret) {
			dev_err(dev, "failed to re-enable tx clk: %d\n", clk_ret);
		}
	}
	if (!rx_on) {
		clk_ret = clk_prepare_enable(rx_clk);
		rx_on = !clk_ret;
		if (clk_ret) {
			dev_err(dev, "failed to re-enable rx clk: %d\n", clk_ret);
		}
	}
}

static void dwcmshc_ls_resume_phy(struct device *dev,
				 struct linkedsemi_priv *priv,
				 const struct dwcmshc_ls_gear *gear,
				 unsigned int timing)
{
	struct clk *tx_clk = priv->clks[4].clk;
	struct clk *rx_clk = priv->clks[5].clk;
	u32 old_vals[DWCMSHC_LS_PIPE_SAVE_NUM] = { 0, 0, 0 };
	bool tx_on = false;
	bool rx_on = false;
	bool pipe_saved;
	int ret;

	ret = dwcmshc_ls_pipe_save(priv, old_vals);
	if (ret) {
		dev_warn(dev, "failed to save delay line: %d\n", ret);
		pipe_saved = false;
	} else {
		pipe_saved = true;
	}

	clk_disable_unprepare(tx_clk);
	clk_disable_unprepare(rx_clk);
	ret = dwcmshc_ls_phy_preload(dev, priv, gear, timing);
	if (!ret) {
		ret = clk_prepare_enable(tx_clk);
		tx_on = !ret;
		if (ret) {
			dev_err(dev, "failed to re-enable tx clk: %d\n", ret);
			tx_on = false;
		}
	}
	if (!ret) {
		ret = clk_prepare_enable(rx_clk);
		rx_on = !ret;
		if (ret) {
			dev_err(dev, "failed to re-enable rx clk: %d\n", ret);
			clk_disable_unprepare(tx_clk);
			tx_on = false;
		}
	}
	if (ret) {
		dev_warn(dev, "failed to restore delay line: %d\n", ret);
		dwcmshc_ls_resume_phy_fail(dev, priv, old_vals, pipe_saved,
					   tx_on, rx_on);
		return;
	}
	ret = dwcmshc_ls_phy_commit(dev, priv, gear, timing);
	if (ret) {
		dev_warn(dev, "failed to restore delay line: %d\n", ret);
		dwcmshc_ls_resume_phy_fail(dev, priv, old_vals, pipe_saved,
					   tx_on, rx_on);
	}
}

static int dwcmshc_ls_resume(struct device *dev)
{
	struct sdhci_host *host = dev_get_drvdata(dev);
	struct sdhci_pltfm_host *pltfm_host = sdhci_priv(host);
	struct dwcmshc_priv *dwc_priv = sdhci_pltfm_priv(pltfm_host);
	struct linkedsemi_priv *priv = dwc_priv->priv;
	int ret;

	ret = clk_bulk_prepare_enable(6, priv->clks);
	if (ret) {
		return ret;
	}
	priv->clks_enabled = true;

	ret = sdhci_resume_host(host);
	if (ret) {
		goto disable_clks;
	}

	if (priv->clk_saved) {
		host->max_clk = priv->saved_max_clk;
		host->mmc->actual_clock = priv->saved_actual_clock;
		sdhci_writew(host, priv->saved_clk_ctrl, SDHCI_CLOCK_CONTROL);
		priv->clk_saved = false;

		if (priv->saved_tx_parent) {
			ret = clk_set_parent(priv->tx_mux, priv->saved_tx_parent);
			if (ret) {
				dev_warn(mmc_dev(host->mmc),
					 "failed to restore tx mux parent: %d\n", ret);
			}
		}
		if (priv->saved_rx_parent) {
			ret = clk_set_parent(priv->rx_mux, priv->saved_rx_parent);
			if (ret) {
				dev_warn(mmc_dev(host->mmc),
					 "failed to restore rx mux parent: %d\n", ret);
			}
		}
		if (priv->saved_core_parent) {
			ret = clk_set_parent(priv->core_mux, priv->saved_core_parent);
			if (ret) {
				dev_warn(mmc_dev(host->mmc),
					 "failed to restore core mux parent: %d\n", ret);
			}
		}
		if (priv->saved_tm_parent) {
			ret = clk_set_parent(priv->tm_mux, priv->saved_tm_parent);
			if (ret) {
				dev_warn(mmc_dev(host->mmc),
					 "failed to restore tm mux parent: %d\n", ret);
			}
		}
		if (priv->pipe) {
			unsigned long tx_rate = clk_get_rate(priv->clks[4].clk);
			const struct dwcmshc_ls_gear *gear;

			gear = dwcmshc_ls_gear(tx_rate);
			if (gear) {
				dwcmshc_ls_resume_phy(mmc_dev(host->mmc), priv, gear,
						      host->timing);
			}
		}
	}

	return 0;

disable_clks:
	clk_bulk_disable_unprepare(6, priv->clks);
	priv->clks_enabled = false;
	return ret;
}

static const struct dev_pm_ops dwcmshc_ls_pmops = {
	SYSTEM_SLEEP_PM_OPS(dwcmshc_ls_suspend, dwcmshc_ls_resume)
	RUNTIME_PM_OPS(dwcmshc_ls_runtime_suspend, dwcmshc_ls_runtime_resume, NULL)
};

static int dwcmshc_ls_parse_ddr52_delay(struct device *dev,
					struct linkedsemi_priv *priv)
{
	u32 vals[2];
	int count;
	int ret;

	if (!device_property_present(dev, "mmc-ddr52-delay")) {
		return dev_err_probe(dev, -EINVAL,
				     "missing mmc-ddr52-delay property\n");
	}
	count = device_property_count_u32(dev, "mmc-ddr52-delay");
	if (count != 2) {
		return dev_err_probe(dev, -EINVAL,
				     "mmc-ddr52-delay must contain two values\n");
	}
	ret = device_property_read_u32_array(dev, "mmc-ddr52-delay", vals, 2);
	if (ret) {
		return dev_err_probe(dev, ret,
				     "failed to read mmc-ddr52-delay\n");
	}
	if (vals[0] > DWCMSHC_LS_TAP_MAX ||
	    vals[1] > DWCMSHC_LS_TAP_MAX) {
		return dev_err_probe(dev, -EINVAL,
				     "mmc-ddr52-delay value out of range\n");
	}
	priv->ddr52_tx = vals[0];
	priv->ddr52_rx = vals[1];
	return 0;
}

static int dwcmshc_ls_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sdhci_pltfm_host *pltfm_host;
	struct sdhci_host *host;
	struct dwcmshc_priv *priv;
	struct linkedsemi_priv *ls_priv;
	u32 extra, caps;
	int err;

	host = sdhci_pltfm_init(pdev, &sdhci_dwcmshc_ls_pdata,
				sizeof(struct dwcmshc_priv));
	if (IS_ERR(host)) {
		return PTR_ERR(host);
	}

	extra = DIV_ROUND_UP_ULL(dma_get_required_mask(dev), SZ_128M);
	if (extra > SDHCI_MAX_SEGS) {
		extra = SDHCI_MAX_SEGS;
	}
	host->adma_table_cnt += extra;

	pltfm_host = sdhci_priv(host);
	priv = sdhci_pltfm_priv(pltfm_host);

	err = mmc_of_parse(host->mmc);
	if (err) {
		return err;
	}

	sdhci_get_of_property(pdev);

	host->mmc_host_ops.request = dwcmshc_request;

	err = dwcmshc_ls_init(dev, host, priv);
	if (err) {
		return err;
	}

	ls_priv = priv->priv;
	err = dwcmshc_ls_parse_ddr52_delay(dev, ls_priv);
	if (err) {
		goto err_res;
	}
	pltfm_host->clk = ls_priv->clks[2].clk;

	caps = sdhci_readl(host, SDHCI_CAPABILITIES);
	if (caps & SDHCI_CAN_64BIT_V4) {
		sdhci_enable_v4_mode(host);
	}

	host->mmc->caps |= MMC_CAP_WAIT_WHILE_BUSY;

	pm_runtime_get_noresume(dev);
	err = pm_runtime_set_active(dev);
	if (err) {
		pm_runtime_put_noidle(dev);
		goto err_res;
	}
	pm_runtime_enable(dev);

	err = sdhci_setup_host(host);
	if (err) {
		goto err_rpm;
	}

	dwcmshc_ls_postinit(host, priv);

	err = __sdhci_add_host(host);
	if (err) {
		goto err_setup_host;
	}

	err = pm_runtime_put(dev);
	if (err) {
		dev_warn(dev, "runtime PM put failed: %d\n", err);
	}

	return 0;

err_setup_host:
	sdhci_cleanup_host(host);
err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_res:
	dwcmshc_ls_deinit(dev, priv);
	return err;
}

static void dwcmshc_ls_remove(struct platform_device *pdev)
{
	struct sdhci_host *host = platform_get_drvdata(pdev);
	struct sdhci_pltfm_host *pltfm_host = sdhci_priv(host);
	struct dwcmshc_priv *priv = sdhci_pltfm_priv(pltfm_host);
	int err;

	err = pm_runtime_get_sync(&pdev->dev);
	if (err < 0) {
		dev_err(&pdev->dev, "failed to resume device: %d\n", err);
	}
	pm_runtime_disable(&pdev->dev);
	pm_runtime_put_noidle(&pdev->dev);

	sdhci_remove_host(host, 0);

	dwcmshc_ls_disable_card_clk(host);
	dwcmshc_ls_deinit(&pdev->dev, priv);
}

static const struct of_device_id sdhci_dwcmshc_ls_dt_ids[] = {
	{
		.compatible = "linkedsemi,dwcmshc-sdhci",
	},
	{},
};
MODULE_DEVICE_TABLE(of, sdhci_dwcmshc_ls_dt_ids);

static struct platform_driver sdhci_dwcmshc_ls_driver = {
	.driver	= {
		.name		= "sdhci-dwcmshc-ls2010",
		.probe_type	= PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table	= sdhci_dwcmshc_ls_dt_ids,
		.pm		= pm_ptr(&dwcmshc_ls_pmops),
	},
	.probe	= dwcmshc_ls_probe,
	.remove	= dwcmshc_ls_remove,
};
module_platform_driver(sdhci_dwcmshc_ls_driver);

MODULE_DESCRIPTION("SDHCI platform driver for Linkedsemi LS2010 DWC MSHC");
MODULE_LICENSE("GPL");
