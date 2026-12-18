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
#define DWCMSHC_LS_TX_SRC_HZ		200000000u
#define DWCMSHC_LS_INIT_HZ		400000u
#define DWCMSHC_LS_RESET_PULSE_US	1
#define DWCMSHC_LS_RST_LOW_MIN_US	1000
#define DWCMSHC_LS_RST_LOW_MAX_US	2000
#define DWCMSHC_LS_VQMMC_UV		1800000
#define DWCMSHC_LS_INT_STABLE_POLL_US	10
#define DWCMSHC_LS_INT_STABLE_TIMEOUT_US	20000
#define DWCMSHC_LS_DDR52_DEFAULT_TX	54u
#define DWCMSHC_LS_DDR52_DEFAULT_RX	16u
#define DWCMSHC_LS_HS200_TX_TAP		54u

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
	u32 hs200_tap;
	bool hs200_tap_valid;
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
	bool ddr;
};

static const char * const dwcmshc_ls_clk_names[] = {
	"axi", "ahb", "core", "tm", "tx", "rx",
};

static const char * const dwcmshc_ls_rst_names[] = {
	"axi", "ahb", "core", "tx", "tm", "rx",
};

#define DWCMSHC_LS_GEAR_25M_TX_CFG	0x02000000u
#define DWCMSHC_LS_GEAR_25M_TAP		0x00000000u
#define DWCMSHC_LS_GEAR_25M_RX_SRC	4u
#define DWCMSHC_LS_GEAR_25M_RX_DIV	0u
#define DWCMSHC_LS_GEAR_50M_TX_CFG	0x04000000u
#define DWCMSHC_LS_GEAR_50M_TAP		0x00020436u
#define DWCMSHC_LS_GEAR_50M_RX_SRC	2u
#define DWCMSHC_LS_GEAR_50M_RX_DIV	3u
#define DWCMSHC_LS_GEAR_DDR52_50M_TX_CFG	0x04000000u
#define DWCMSHC_LS_GEAR_DDR52_50M_TAP		0x00008436u
#define DWCMSHC_LS_GEAR_DDR52_50M_RX_SRC	2u
#define DWCMSHC_LS_GEAR_DDR52_50M_RX_DIV	3u

static const struct dwcmshc_ls_gear dwcmshc_ls_gears[] = {
	{ 25000000u, DWCMSHC_LS_GEAR_25M_TX_CFG, DWCMSHC_LS_GEAR_25M_TAP,
	  DWCMSHC_LS_GEAR_25M_RX_SRC, DWCMSHC_LS_GEAR_25M_RX_DIV, false },
	{ 50000000u, DWCMSHC_LS_GEAR_50M_TX_CFG, DWCMSHC_LS_GEAR_50M_TAP,
	  DWCMSHC_LS_GEAR_50M_RX_SRC, DWCMSHC_LS_GEAR_50M_RX_DIV, false },
	{ 50000000u, DWCMSHC_LS_GEAR_DDR52_50M_TX_CFG,
	  DWCMSHC_LS_GEAR_DDR52_50M_TAP, DWCMSHC_LS_GEAR_DDR52_50M_RX_SRC,
	  DWCMSHC_LS_GEAR_DDR52_50M_RX_DIV, true },
};

static const struct dwcmshc_ls_gear *dwcmshc_ls_gear(unsigned int hz,
						     unsigned int timing)
{
	bool ddr = timing == MMC_TIMING_MMC_DDR52;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(dwcmshc_ls_gears); i++) {
		if (dwcmshc_ls_gears[i].ddr != ddr) {
			continue;
		}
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

	if (!priv->pipe) {
		dev_warn_once(mmc_dev(host->mmc),
			      "PIPE_SYS unavailable, EMMC_CTL0 soft signals skipped\n");
	} else {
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

static int dwcmshc_ls_pipe_tap_apply(struct linkedsemi_priv *priv, u32 tap)
{
	struct regmap *pipe = priv->pipe;
	unsigned long flags;
	u32 val;
	int ret;

	spin_lock_irqsave(priv->lock, flags);
	ret = regmap_write(pipe, DWCMSHC_LS_PIPE_TAP,
			   tap | DWCMSHC_LS_TAP_PRELOAD);
	if (!ret) {
		ret = regmap_write(pipe, DWCMSHC_LS_PIPE_TAP, tap);
	}
	if (!ret) {
		ret = regmap_write(pipe, DWCMSHC_LS_PIPE_CTRL, 0);
	}
	if (!ret) {
		ret = regmap_read(pipe, DWCMSHC_LS_PIPE_TAP, &val);
	}
	spin_unlock_irqrestore(priv->lock, flags);
	if (ret) {
		return ret;
	}
	if (val != tap) {
		return -EIO;
	}
	return 0;
}

static int dwcmshc_ls_phy_load(struct device *dev,
				struct linkedsemi_priv *priv,
				const struct dwcmshc_ls_gear *gear,
				unsigned int timing)
{
	struct regmap *pipe = priv->pipe;
	unsigned long flags;
	u32 tap = gear->tap;
	u32 val;
	int ret;

	if (timing == MMC_TIMING_MMC_DDR52) {
		tap = ((u32)priv->ddr52_rx << 11) | BIT(10) | priv->ddr52_tx;
	} else if (timing == MMC_TIMING_MMC_HS200 && priv->hs200_tap_valid) {
		tap = priv->hs200_tap;
	}

	spin_lock_irqsave(priv->lock, flags);
	ret = regmap_write(pipe, DWCMSHC_LS_PIPE_TX_CFG, gear->tx_cfg);
	if (ret) {
		dev_err(dev, "delay line tx cfg write failed: %d\n", ret);
		goto out;
	}
	ret = regmap_write(pipe, DWCMSHC_LS_PIPE_TAP,
			   tap | DWCMSHC_LS_TAP_PRELOAD);
	if (ret) {
		dev_err(dev, "delay line preload write failed: %d\n", ret);
		goto out;
	}
	ret = regmap_write(pipe, DWCMSHC_LS_PIPE_TAP, tap);
	if (ret) {
		dev_err(dev, "delay line tap write failed: %d\n", ret);
		goto out;
	}
	ret = regmap_write(pipe, DWCMSHC_LS_PIPE_CTRL, 0);
	if (ret) {
		dev_err(dev, "delay line ctrl write failed: %d\n", ret);
		goto out;
	}

	ret = regmap_read(pipe, DWCMSHC_LS_PIPE_TX_CFG, &val);
	if (ret) {
		dev_err(dev, "delay line tx cfg read failed: %d\n", ret);
		goto out;
	}
	if (val != gear->tx_cfg) {
		dev_err(dev, "delay line tx cfg mismatch: 0x%x\n", val);
		ret = -EIO;
		goto out;
	}
	ret = regmap_read(pipe, DWCMSHC_LS_PIPE_TAP, &val);
	if (ret) {
		dev_err(dev, "delay line tap read failed: %d\n", ret);
		goto out;
	}
	if (val != tap) {
		dev_err(dev, "delay line tap mismatch: 0x%x\n", val);
		ret = -EIO;
	}

out:
	spin_unlock_irqrestore(priv->lock, flags);
	return ret;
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
	u32 old_actual_clock = host->mmc->actual_clock;
	u16 old_clk_ctrl = sdhci_readw(host, SDHCI_CLOCK_CONTROL);
	bool clks_on = false;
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
	gear = dwcmshc_ls_gear(base, host->timing);
	if (!gear) {
		err = -EINVAL;
		dev_err(mmc_dev(host->mmc),
			"unsupported tx clock %u Hz\n", base);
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
		err = dwcmshc_ls_phy_load(mmc_dev(host->mmc), priv, gear,
					  host->timing);
		if (err) {
			goto fail;
		}
	}

	sdhci_writew(host, SDHCI_CLOCK_INT_EN | SDHCI_CLOCK_CARD_EN |
			    SDHCI_CLOCK_PLL_EN,
		     SDHCI_CLOCK_CONTROL);
	{
		u16 clk_ctrl;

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
	}
	return;

fail:
	if (clks_on) {
		clk_disable_unprepare(tx_clk);
		clk_disable_unprepare(rx_clk);
		clks_on = false;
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
		bool fixed_1v8;

		fixed_1v8 = device_property_read_bool(dev, "linkedsemi,io-fixed-1v8");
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

	for (i = 0; i < 6; i++)
		priv->clks[i].id = dwcmshc_ls_clk_names[i];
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
		core_hz = DWCMSHC_LS_TX_SRC_HZ;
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
		dev_warn(dev, "no linkedsemi,pipe-sys, vendor PHY registers unavailable\n");
		priv->pipe = NULL;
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
	bool has_hs200;

	if (!priv) {
		return;
	}

	has_ddr18 = device_property_read_bool(dev, "mmc-ddr-1_8v");
	has_hs200 = device_property_read_bool(dev, "mmc-hs200-1_8v");

	host->mmc->caps &= ~(MMC_CAP_SD_HIGHSPEED | MMC_CAP_UHS);
	host->mmc->caps2 &= ~(MMC_CAP2_HS400 | MMC_CAP2_HS400_ES);
	if (has_hs200) {
		host->mmc->caps2 &= ~MMC_CAP2_HS200_1_2V_SDR;
		host->mmc->caps2 |= MMC_CAP2_HS200_1_8V_SDR;
	} else {
		host->mmc->caps2 &= ~MMC_CAP2_HS200;
	}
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
	    timing != MMC_TIMING_MMC_DDR52 &&
	    timing != MMC_TIMING_MMC_HS200) {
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
	} else if (timing == MMC_TIMING_MMC_HS200) {
		ctrl_2 |= SDHCI_CTRL_UHS_SDR104;
	} else {
		ctrl_2 |= SDHCI_CTRL_UHS_SDR12;
	}

	if (priv->flags & FLAG_IO_FIXED_1V8) {
		ctrl_2 |= SDHCI_CTRL_VDD_180;
	}
	sdhci_writew(host, ctrl_2, SDHCI_HOST_CONTROL2);
}

static int dwcmshc_ls_execute_tuning(struct sdhci_host *host, u32 opcode)
{
	struct sdhci_pltfm_host *pltfm_host = sdhci_priv(host);
	struct dwcmshc_priv *dwc_priv = sdhci_pltfm_priv(pltfm_host);
	struct linkedsemi_priv *priv = dwc_priv ? dwc_priv->priv : NULL;
	const struct dwcmshc_ls_gear *gear;
	unsigned int timing = host->timing;
	int best_start = 0;
	int best_len = 0;
	int cur_start = 0;
	int cur_len = 0;
	int restore_ret;
	int rx;
	int ret;
	u32 tap;
	u32 final_tap;
	u32 restore_tap;

	if (opcode != MMC_SEND_TUNING_BLOCK_HS200) {
		return -EINVAL;
	}
	host->mmc->retune_period = 0;
	if (!priv || !priv->pipe) {
		return -EIO;
	}

	for (rx = 0; rx < 128; rx++) {
		tap = ((u32)rx << 11) | BIT(10) | DWCMSHC_LS_HS200_TX_TAP;
		ret = dwcmshc_ls_pipe_tap_apply(priv, tap);
		if (ret) {
			goto restore;
		}
		if (!mmc_send_tuning(host->mmc, opcode, NULL)) {
			if (!cur_len) {
				cur_start = rx;
			}
			cur_len++;
			if (cur_len > best_len) {
				best_len = cur_len;
				best_start = cur_start;
			}
		} else {
			cur_len = 0;
		}
	}

	if (!best_len) {
		ret = -EIO;
		goto restore;
	}

	rx = best_start + best_len / 2;
	final_tap = ((u32)rx << 11) | BIT(10) | DWCMSHC_LS_HS200_TX_TAP;
	ret = dwcmshc_ls_pipe_tap_apply(priv, final_tap);
	if (ret) {
		goto restore;
	}
	priv->hs200_tap = final_tap;
	priv->hs200_tap_valid = true;
	return 0;

restore:
	priv->hs200_tap_valid = false;
	gear = dwcmshc_ls_gear(clk_get_rate(priv->clks[4].clk), timing);
	restore_tap = gear ? gear->tap : DWCMSHC_LS_GEAR_50M_TAP;
	restore_ret = dwcmshc_ls_pipe_tap_apply(priv, restore_tap);
	if (restore_ret) {
		ret = restore_ret;
	}
	return ret;
}

static const struct sdhci_ops sdhci_dwcmshc_ls_ops = {
	.set_clock		= dwcmshc_ls_set_clock,
	.set_bus_width		= sdhci_set_bus_width,
	.set_uhs_signaling	= dwcmshc_ls_set_uhs_signaling,
	.get_max_clock		= dwcmshc_get_max_clock,
	.reset			= dwcmshc_ls_sdhci_reset,
	.adma_write_desc	= dwcmshc_adma_write_desc,
	.platform_execute_tuning = dwcmshc_ls_execute_tuning,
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
			const struct dwcmshc_ls_gear *gear;
			unsigned long tx_rate = clk_get_rate(priv->clks[4].clk);

			gear = dwcmshc_ls_gear(tx_rate, host->timing);
			if (gear) {
				ret = dwcmshc_ls_phy_load(mmc_dev(host->mmc), priv,
							  gear,
							  host->timing);
				if (ret) {
					dev_warn(mmc_dev(host->mmc),
						 "failed to restore delay line: %d\n",
						 ret);
				}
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

	priv->ddr52_tx = DWCMSHC_LS_DDR52_DEFAULT_TX;
	priv->ddr52_rx = DWCMSHC_LS_DDR52_DEFAULT_RX;
	if (!device_property_present(dev, "mmc-ddr52-delay")) {
		return 0;
	}
	count = device_property_count_u32(dev, "mmc-ddr52-delay");
	if (count != 2) {
		return -EINVAL;
	}
	ret = device_property_read_u32_array(dev, "mmc-ddr52-delay", vals, 2);
	if (ret) {
		return -EINVAL;
	}
	if (vals[0] > 127u || vals[1] > 127u) {
		return -EINVAL;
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
MODULE_LICENSE("GPL v2");
