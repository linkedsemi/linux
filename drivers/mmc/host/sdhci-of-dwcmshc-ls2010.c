// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/linkedsemi/clk.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/time.h>
#include <linux/units.h>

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
#define DWCMSHC_LS_PIPE_TX_CFG_MASK	GENMASK(26, 24)
#define DWCMSHC_LS_TX_CFG_INV		FIELD_PREP_CONST(DWCMSHC_LS_PIPE_TX_CFG_MASK, 2u)
#define DWCMSHC_LS_PIPE_TAP_MASK	GENMASK(18, 0)
#define DWCMSHC_LS_TAP_PRELOAD		(BIT(18) | BIT(7))
#define DWCMSHC_LS_PIPE_CTRL_AUTO_TUNING_UPDATE	BIT(9)
#define DWCMSHC_LS_PIPE_CTRL_AUTO_TUNING		BIT(8)
#define DWCMSHC_LS_PIPE_CTRL_MASK	(DWCMSHC_LS_PIPE_CTRL_AUTO_TUNING_UPDATE | \
					 DWCMSHC_LS_PIPE_CTRL_AUTO_TUNING)
#define DWCMSHC_LS_INIT_HZ		(400 * KILO)
#define DWCMSHC_LS_MAX_HZ		(50 * MEGA)
#define DWCMSHC_LS_RELOAD		2u
#define DWCMSHC_LS_INT_STABLE_POLL_US	10
#define DWCMSHC_LS_INT_STABLE_TIMEOUT_US	(20 * USEC_PER_MSEC)
#define DWCMSHC_LS_INHIBIT_POLL_US	100
#define DWCMSHC_LS_INHIBIT_TIMEOUT_US	(100 * USEC_PER_MSEC)
#define DWCMSHC_LS_TAP_SETTLE_US	1100

#define BOUNDARY_OK(addr, len) \
	((addr | (SZ_128M - 1)) == ((addr + len - 1) | (SZ_128M - 1)))

struct linkedsemi_priv {
	struct regmap *pipe;
	struct clk *axi_clk;
	struct clk *ahb_clk;
	struct clk *core_clk;
	struct clk *tm_clk;
	struct clk *tx_clk;
	struct clk *rx_clk;
	struct reset_control *axi_rst;
	struct reset_control *ahb_rst;
	struct reset_control *core_rst;
	struct reset_control *tx_rst;
	struct reset_control *tm_rst;
	struct reset_control *rx_rst;
	struct clk *cpll_clk;
	struct clk *pad_clk;
	struct clk *xtal_clk;
	struct clk *tx_mux;
	struct clk *rx_mux;
	struct clk *core_mux;
	struct clk *tm_mux;
	u32 saved_max_clk;
	u32 saved_actual_clock;
	u16 saved_clk_ctrl;
	bool vendor_init_done;
	bool clk_saved;
};

struct dwcmshc_priv {
	void *priv;
};

struct dwcmshc_ls_gear {
	unsigned int max_hz;
	u32 tx_cfg;
	u32 tap;
	u32 rx_src;
	u32 rx_div;
};

#define DWCMSHC_LS_GEAR_25M_MAX_HZ	(25 * MEGA)
#define DWCMSHC_LS_GEAR_52M_MAX_HZ	(52 * MEGA)
#define DWCMSHC_LS_GEAR_25M_RX_SRC	4u
#define DWCMSHC_LS_GEAR_25M_RX_DIV	0u
#define DWCMSHC_LS_GEAR_50M_RX_SRC	2u
#define DWCMSHC_LS_GEAR_50M_RX_DIV	3u

static const struct dwcmshc_ls_gear dwcmshc_ls_gears[] = {
	{ DWCMSHC_LS_GEAR_25M_MAX_HZ, DWCMSHC_LS_TX_CFG_INV, 0,
	  DWCMSHC_LS_GEAR_25M_RX_SRC, DWCMSHC_LS_GEAR_25M_RX_DIV },
	{ DWCMSHC_LS_GEAR_52M_MAX_HZ, DWCMSHC_LS_TX_CFG_INV, 0,
	  DWCMSHC_LS_GEAR_50M_RX_SRC, DWCMSHC_LS_GEAR_50M_RX_DIV },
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
	int err;

	mshc_ctrl = sdhci_readw(host, DWCMSHC_LS_MSHC_CTRL_R);
	sdhci_writew(host, mshc_ctrl & ~DWCMSHC_LS_CMD_CONFLICT_CHECK,
		     DWCMSHC_LS_MSHC_CTRL_R);

	emmc_ctrl = sdhci_readw(host, DWCMSHC_LS_EMMC_CTRL_R);
	emmc_ctrl |= DWCMSHC_CARD_IS_EMMC | DWCMSHC_EMMC_RST_N_OE;
	if (!priv->vendor_init_done) {
		sdhci_writew(host, emmc_ctrl & ~DWCMSHC_EMMC_RST_N,
			     DWCMSHC_LS_EMMC_CTRL_R);
		msleep(1);
	}
	emmc_ctrl |= DWCMSHC_EMMC_RST_N;
	sdhci_writew(host, emmc_ctrl, DWCMSHC_LS_EMMC_CTRL_R);

	err = regmap_update_bits(priv->pipe, DWCMSHC_LS_EMMC_CTL0,
				 DWCMSHC_LS_EMMC_CTL0_MASK,
				 DWCMSHC_LS_EMMC_CTL0_VALUE);

	if (err) {
		dev_err(mmc_dev(host->mmc),
			"failed to set EMMC_CTL0 soft signals: %d\n", err);
		return;
	}
	priv->vendor_init_done = true;
}

static void dwcmshc_ls_sdhci_reset(struct sdhci_host *host, u8 mask)
{
	struct sdhci_pltfm_host *pltfm_host = sdhci_priv(host);
	struct dwcmshc_priv *dwc_priv = sdhci_pltfm_priv(pltfm_host);

	dwcmshc_reset(host, mask);

	if (mask & SDHCI_RESET_ALL) {
		dwcmshc_ls_vendor_init(host, dwc_priv);
	}
}

static int dwcmshc_ls_phy_write_tx_cfg(struct linkedsemi_priv *priv,
				      u32 tx_cfg)
{
	return regmap_update_bits(priv->pipe, DWCMSHC_LS_PIPE_TX_CFG,
				  DWCMSHC_LS_PIPE_TX_CFG_MASK, tx_cfg);
}

static int dwcmshc_ls_pipe_tap_preload(struct linkedsemi_priv *priv, u32 tap)
{
	return regmap_update_bits(priv->pipe, DWCMSHC_LS_PIPE_TAP,
				  DWCMSHC_LS_PIPE_TAP_MASK,
				  tap | DWCMSHC_LS_TAP_PRELOAD);
}

static int dwcmshc_ls_pipe_tap_commit(struct linkedsemi_priv *priv, u32 tap)
{
	return regmap_update_bits(priv->pipe, DWCMSHC_LS_PIPE_TAP,
				  DWCMSHC_LS_PIPE_TAP_MASK, tap);
}

static int dwcmshc_ls_phy_preload(struct device *dev,
				  struct linkedsemi_priv *priv,
				  const struct dwcmshc_ls_gear *gear)
{
	int ret;

	ret = regmap_update_bits(priv->pipe, DWCMSHC_LS_PIPE_CTRL,
				 DWCMSHC_LS_PIPE_CTRL_MASK, 0);
	if (ret) {
		dev_err(dev, "disable tuning failed: %d\n", ret);
		return ret;
	}
	ret = dwcmshc_ls_phy_write_tx_cfg(priv, gear->tx_cfg);
	if (!ret) {
		ret = dwcmshc_ls_pipe_tap_preload(priv, gear->tap);
	}
	if (ret) {
		dev_err(dev, "delay line preload failed: %d\n", ret);
	}
	return ret;
}

static int dwcmshc_ls_phy_commit(struct device *dev,
				 struct linkedsemi_priv *priv,
				 const struct dwcmshc_ls_gear *gear)
{
	int ret;

	ret = dwcmshc_ls_pipe_tap_commit(priv, gear->tap);
	if (ret) {
		dev_err(dev, "delay line apply failed: %d\n", ret);
		return ret;
	}
	msleep(DIV_ROUND_UP(DWCMSHC_LS_TAP_SETTLE_US, USEC_PER_MSEC));
	return 0;
}

static void dwcmshc_ls_set_clock(struct sdhci_host *host, unsigned int clock)
{
	struct sdhci_pltfm_host *pltfm_host = sdhci_priv(host);
	struct dwcmshc_priv *dwc_priv = sdhci_pltfm_priv(pltfm_host);
	struct linkedsemi_priv *priv = dwc_priv->priv;
	const struct dwcmshc_ls_gear *gear = NULL;
	struct clk *tx_clk, *rx_clk;
	unsigned long rx_hz = 0;
	unsigned int base = 0;
	unsigned int reload;
	u32 present_state;
	u16 clk_ctrl;
	int err = 0;

	if (!clock) {
		sdhci_set_clock(host, clock);
		return;
	}

	if (clock > DWCMSHC_LS_MAX_HZ) {
		dev_err(mmc_dev(host->mmc),
			"requested clock %u Hz exceeds %lu Hz\n",
			clock, DWCMSHC_LS_MAX_HZ);
		return;
	}

	tx_clk = priv->tx_clk;
	rx_clk = priv->rx_clk;

	err = readl_poll_timeout(host->ioaddr + SDHCI_PRESENT_STATE,
				 present_state,
				 !(present_state & (SDHCI_CMD_INHIBIT |
						    SDHCI_DATA_INHIBIT)),
				 DWCMSHC_LS_INHIBIT_POLL_US,
				 DWCMSHC_LS_INHIBIT_TIMEOUT_US);
	if (err) {
		dev_err(mmc_dev(host->mmc), "card inhibit timeout: %d\n", err);
		return;
	}

	for (reload = 0; reload < DWCMSHC_LS_RELOAD; reload++) {
		sdhci_writew(host, 0, SDHCI_CLOCK_CONTROL);
		clk_disable_unprepare(tx_clk);
		clk_disable_unprepare(rx_clk);
		msleep(1);

		err = clk_set_rate(tx_clk, clock);
		if (err) {
			dev_err(mmc_dev(host->mmc),
				"tx clk rate %u failed: %d\n", clock, err);
			return;
		}
		base = clk_get_rate(tx_clk);
		if (!base) {
			dev_err(mmc_dev(host->mmc), "tx clk rate is zero\n");
			return;
		}
		dev_dbg(mmc_dev(host->mmc), "tx clock requested %u Hz, actual %u Hz\n",
			clock, base);
		gear = dwcmshc_ls_gear(base);
		if (!gear) {
			dev_err(mmc_dev(host->mmc),
				"requested %u Hz, actual %u Hz unsupported (max %lu Hz)\n",
				clock, base, DWCMSHC_LS_MAX_HZ);
			return;
		}

		if (gear->rx_src == DWCMSHC_LS_GEAR_50M_RX_SRC) {
			err = clk_set_parent(priv->rx_mux, priv->cpll_clk);
			if (err) {
				dev_err(mmc_dev(host->mmc),
					"rx mux select failed: %d\n", err);
				return;
			}
			rx_hz = clk_get_rate(priv->cpll_clk) /
				(gear->rx_div + 1u);
		} else {
			err = clk_set_parent(priv->rx_mux, priv->pad_clk);
			if (err) {
				dev_err(mmc_dev(host->mmc),
					"rx mux select failed: %d\n", err);
				return;
			}
			rx_hz = clk_get_rate(priv->pad_clk);
		}
		if (!rx_hz) {
			dev_err(mmc_dev(host->mmc), "rx clk rate is zero\n");
			return;
		}
		err = clk_set_rate(rx_clk, rx_hz);
		if (err) {
			dev_err(mmc_dev(host->mmc),
				"rx clk rate %lu failed: %d\n", rx_hz, err);
			return;
		}

		sdhci_writew(host, SDHCI_CLOCK_INT_EN | SDHCI_CLOCK_PLL_EN,
			     SDHCI_CLOCK_CONTROL);
		err = readw_poll_timeout(host->ioaddr + SDHCI_CLOCK_CONTROL,
					 clk_ctrl,
					 clk_ctrl & SDHCI_CLOCK_INT_STABLE,
					 DWCMSHC_LS_INT_STABLE_POLL_US,
					 DWCMSHC_LS_INT_STABLE_TIMEOUT_US);
		if (err) {
			dev_err(mmc_dev(host->mmc),
				"clock stable poll failed: %d\n", err);
			return;
		}
		err = dwcmshc_ls_phy_preload(mmc_dev(host->mmc), priv, gear);
		if (err) {
			dev_err(mmc_dev(host->mmc),
				"failed to preload delay line: %d\n", err);
			return;
		}
		err = dwcmshc_ls_phy_commit(mmc_dev(host->mmc), priv, gear);
		if (err) {
			return;
		}
		err = clk_prepare_enable(tx_clk);
		if (err) {
			dev_err(mmc_dev(host->mmc),
				"tx clk enable failed: %d\n", err);
			return;
		}
		err = clk_prepare_enable(rx_clk);
		if (err) {
			dev_err(mmc_dev(host->mmc),
				"rx clk enable failed: %d\n", err);
			return;
		}

		err = readw_poll_timeout(host->ioaddr + SDHCI_CLOCK_CONTROL,
					 clk_ctrl,
					 clk_ctrl & SDHCI_CLOCK_INT_STABLE,
					 DWCMSHC_LS_INT_STABLE_POLL_US,
					 DWCMSHC_LS_INT_STABLE_TIMEOUT_US);
		if (err) {
			dev_err(mmc_dev(host->mmc),
				"clock stable poll failed: %d\n", err);
			return;
		}

		sdhci_writew(host, SDHCI_CLOCK_INT_EN | SDHCI_CLOCK_CARD_EN |
			    SDHCI_CLOCK_PLL_EN, SDHCI_CLOCK_CONTROL);
		msleep(1);
		sdhci_writeb(host, 0x0e, SDHCI_TIMEOUT_CONTROL);
	}

	host->max_clk = base;
	host->mmc->actual_clock = base;
}

static int dwcmshc_ls_select_parent(struct device *dev, struct clk *mux,
				    struct clk *parent, const char *name)
{
	int ret;

	ret = clk_set_parent(mux, parent);
	if (ret) {
		dev_err(dev, "failed to select %s mux: %d\n", name, ret);
	}

	return ret;
}

static void dwcmshc_ls_deinit(struct device *dev,
			      struct dwcmshc_priv *dwc_priv)
{
	struct linkedsemi_priv *priv = dwc_priv->priv;
	int err;

	clk_disable_unprepare(priv->rx_clk);
	clk_disable_unprepare(priv->tx_clk);
	clk_disable_unprepare(priv->tm_clk);
	clk_disable_unprepare(priv->core_clk);
	clk_disable_unprepare(priv->ahb_clk);
	clk_disable_unprepare(priv->axi_clk);

	err = reset_control_assert(priv->axi_rst);
	if (err) {
		dev_warn(dev, "failed to assert axi reset: %d\n", err);
	}
	err = reset_control_assert(priv->ahb_rst);
	if (err) {
		dev_warn(dev, "failed to assert ahb reset: %d\n", err);
	}
	err = reset_control_assert(priv->core_rst);
	if (err) {
		dev_warn(dev, "failed to assert core reset: %d\n", err);
	}
	err = reset_control_assert(priv->tx_rst);
	if (err) {
		dev_warn(dev, "failed to assert tx reset: %d\n", err);
	}
	err = reset_control_assert(priv->tm_rst);
	if (err) {
		dev_warn(dev, "failed to assert tm reset: %d\n", err);
	}
	err = reset_control_assert(priv->rx_rst);
	if (err) {
		dev_warn(dev, "failed to assert rx reset: %d\n", err);
	}
}

static int dwcmshc_ls_init_framework(struct device *dev,
				     struct dwcmshc_priv *dwc_priv)
{
	struct linkedsemi_priv *priv = dwc_priv->priv;
	unsigned long core_hz, tm_hz, rx_init_hz;
	int err;

	priv->pipe = syscon_regmap_lookup_by_phandle(dev->of_node,
						     "linkedsemi,pipe-sys");
	if (IS_ERR(priv->pipe)) {
		return dev_err_probe(dev, PTR_ERR(priv->pipe),
				     "failed to get linkedsemi,pipe-sys\n");
	}

	priv->axi_clk = devm_clk_get(dev, "axi");
	if (IS_ERR(priv->axi_clk)) {
		return dev_err_probe(dev, PTR_ERR(priv->axi_clk),
				     "failed to get axi clock\n");
	}
	priv->ahb_clk = devm_clk_get(dev, "ahb");
	if (IS_ERR(priv->ahb_clk)) {
		return dev_err_probe(dev, PTR_ERR(priv->ahb_clk),
				     "failed to get ahb clock\n");
	}
	priv->core_clk = devm_clk_get(dev, "core");
	if (IS_ERR(priv->core_clk)) {
		return dev_err_probe(dev, PTR_ERR(priv->core_clk),
				     "failed to get core clock\n");
	}
	priv->tm_clk = devm_clk_get(dev, "tm");
	if (IS_ERR(priv->tm_clk)) {
		return dev_err_probe(dev, PTR_ERR(priv->tm_clk),
				     "failed to get tm clock\n");
	}
	priv->tx_clk = devm_clk_get(dev, "tx");
	if (IS_ERR(priv->tx_clk)) {
		return dev_err_probe(dev, PTR_ERR(priv->tx_clk),
				     "failed to get tx clock\n");
	}
	priv->rx_clk = devm_clk_get(dev, "rx");
	if (IS_ERR(priv->rx_clk)) {
		return dev_err_probe(dev, PTR_ERR(priv->rx_clk),
				     "failed to get rx clock\n");
	}

	priv->axi_rst = devm_reset_control_get_exclusive(dev, "axi");
	if (IS_ERR(priv->axi_rst)) {
		return dev_err_probe(dev, PTR_ERR(priv->axi_rst),
				     "failed to get reset axi\n");
	}
	priv->ahb_rst = devm_reset_control_get_exclusive(dev, "ahb");
	if (IS_ERR(priv->ahb_rst)) {
		return dev_err_probe(dev, PTR_ERR(priv->ahb_rst),
				     "failed to get reset ahb\n");
	}
	priv->core_rst = devm_reset_control_get_exclusive(dev, "core");
	if (IS_ERR(priv->core_rst)) {
		return dev_err_probe(dev, PTR_ERR(priv->core_rst),
				     "failed to get reset core\n");
	}
	priv->tx_rst = devm_reset_control_get_exclusive(dev, "tx");
	if (IS_ERR(priv->tx_rst)) {
		return dev_err_probe(dev, PTR_ERR(priv->tx_rst),
				     "failed to get reset tx\n");
	}
	priv->tm_rst = devm_reset_control_get_exclusive(dev, "tm");
	if (IS_ERR(priv->tm_rst)) {
		return dev_err_probe(dev, PTR_ERR(priv->tm_rst),
				     "failed to get reset tm\n");
	}
	priv->rx_rst = devm_reset_control_get_exclusive(dev, "rx");
	if (IS_ERR(priv->rx_rst)) {
		return dev_err_probe(dev, PTR_ERR(priv->rx_rst),
				     "failed to get reset rx\n");
	}

	priv->cpll_clk = devm_clk_get(dev, "cpll200");
	if (IS_ERR(priv->cpll_clk)) {
		return dev_err_probe(dev, PTR_ERR(priv->cpll_clk),
				     "failed to get cpll 200m\n");
	}
	priv->xtal_clk = devm_clk_get(dev, "xtal25");
	if (IS_ERR(priv->xtal_clk)) {
		return dev_err_probe(dev, PTR_ERR(priv->xtal_clk),
				     "failed to get xtal 25m\n");
	}
	priv->pad_clk = devm_clk_get(dev, "pad");
	if (IS_ERR(priv->pad_clk)) {
		return dev_err_probe(dev, PTR_ERR(priv->pad_clk),
				     "failed to get emmc pad clock\n");
	}
	priv->tx_mux = devm_clk_get(dev, "tx_mux");
	if (IS_ERR(priv->tx_mux)) {
		return dev_err_probe(dev, PTR_ERR(priv->tx_mux),
				     "failed to get emmc tx mux\n");
	}
	priv->rx_mux = devm_clk_get(dev, "rx_mux");
	if (IS_ERR(priv->rx_mux)) {
		return dev_err_probe(dev, PTR_ERR(priv->rx_mux),
				     "failed to get emmc rx mux\n");
	}
	priv->core_mux = devm_clk_get(dev, "core_mux");
	if (IS_ERR(priv->core_mux)) {
		return dev_err_probe(dev, PTR_ERR(priv->core_mux),
				     "failed to get emmc core mux\n");
	}
	priv->tm_mux = devm_clk_get(dev, "tm_mux");
	if (IS_ERR(priv->tm_mux)) {
		return dev_err_probe(dev, PTR_ERR(priv->tm_mux),
				     "failed to get emmc tm mux\n");
	}

	err = ls2010_clk_gate_force(priv->axi_clk, false);
	if (err) {
		dev_err(dev, "failed to force off %s clock: %d\n", "axi", err);
		return err;
	}
	err = ls2010_clk_gate_force(priv->ahb_clk, false);
	if (err) {
		dev_err(dev, "failed to force off %s clock: %d\n", "ahb", err);
		return err;
	}
	err = ls2010_clk_gate_force(priv->core_clk, false);
	if (err) {
		dev_err(dev, "failed to force off %s clock: %d\n", "core", err);
		return err;
	}
	err = ls2010_clk_gate_force(priv->tm_clk, false);
	if (err) {
		dev_err(dev, "failed to force off %s clock: %d\n", "tm", err);
		return err;
	}
	err = ls2010_clk_gate_force(priv->tx_clk, false);
	if (err) {
		dev_err(dev, "failed to force off %s clock: %d\n", "tx", err);
		return err;
	}
	err = ls2010_clk_gate_force(priv->rx_clk, false);
	if (err) {
		dev_err(dev, "failed to force off %s clock: %d\n", "rx", err);
		return err;
	}

	err = dwcmshc_ls_select_parent(dev, priv->tx_mux, priv->cpll_clk, "tx");
	if (err) {
		return err;
	}
	err = dwcmshc_ls_select_parent(dev, priv->core_mux, priv->cpll_clk,
				       "core");
	if (err) {
		return err;
	}
	err = dwcmshc_ls_select_parent(dev, priv->tm_mux, priv->xtal_clk, "tm");
	if (err) {
		return err;
	}
	err = dwcmshc_ls_select_parent(dev, priv->rx_mux, priv->pad_clk, "rx");
	if (err) {
		return err;
	}

	core_hz = clk_get_rate(priv->cpll_clk);
	if (!core_hz) {
		dev_err(dev, "cpll200 clock rate is zero\n");
		return -EINVAL;
	}
	tm_hz = clk_get_rate(priv->xtal_clk);
	if (!tm_hz) {
		dev_err(dev, "xtal clock rate is zero\n");
		return -EINVAL;
	}
	rx_init_hz = clk_get_rate(priv->pad_clk);
	if (!rx_init_hz) {
		dev_err(dev, "pad clock rate is zero\n");
		return -EINVAL;
	}

	err = clk_set_rate(priv->core_clk, core_hz);
	if (err) {
		dev_err(dev, "failed to set core clock: %d\n", err);
		return err;
	}
	err = clk_set_rate(priv->tm_clk, tm_hz);
	if (err) {
		dev_err(dev, "failed to set tm clock: %d\n", err);
		return err;
	}
	err = clk_set_rate(priv->tx_clk, DWCMSHC_LS_INIT_HZ);
	if (err) {
		dev_err(dev, "failed to set tx clock: %d\n", err);
		return err;
	}
	err = clk_set_rate(priv->rx_clk, rx_init_hz);
	if (err) {
		dev_err(dev, "failed to set rx clock: %d\n", err);
		return err;
	}

	err = reset_control_assert(priv->axi_rst);
	if (err) {
		dev_err(dev, "failed to assert reset axi: %d\n", err);
		return err;
	}
	err = reset_control_assert(priv->ahb_rst);
	if (err) {
		dev_err(dev, "failed to assert reset ahb: %d\n", err);
		return err;
	}
	err = reset_control_assert(priv->core_rst);
	if (err) {
		dev_err(dev, "failed to assert reset core: %d\n", err);
		return err;
	}
	err = reset_control_assert(priv->tx_rst);
	if (err) {
		dev_err(dev, "failed to assert reset tx: %d\n", err);
		return err;
	}
	err = reset_control_assert(priv->tm_rst);
	if (err) {
		dev_err(dev, "failed to assert reset tm: %d\n", err);
		return err;
	}
	err = reset_control_assert(priv->rx_rst);
	if (err) {
		dev_err(dev, "failed to assert reset rx: %d\n", err);
		return err;
	}

	err = reset_control_deassert(priv->axi_rst);
	if (err) {
		dev_err(dev, "failed to deassert reset axi: %d\n", err);
		return err;
	}
	err = reset_control_deassert(priv->ahb_rst);
	if (err) {
		dev_err(dev, "failed to deassert reset ahb: %d\n", err);
		return err;
	}
	err = reset_control_deassert(priv->core_rst);
	if (err) {
		dev_err(dev, "failed to deassert reset core: %d\n", err);
		return err;
	}
	err = reset_control_deassert(priv->tx_rst);
	if (err) {
		dev_err(dev, "failed to deassert reset tx: %d\n", err);
		return err;
	}
	err = reset_control_deassert(priv->tm_rst);
	if (err) {
		dev_err(dev, "failed to deassert reset tm: %d\n", err);
		return err;
	}
	err = reset_control_deassert(priv->rx_rst);
	if (err) {
		dev_err(dev, "failed to deassert reset rx: %d\n", err);
		return err;
	}

	err = clk_prepare_enable(priv->axi_clk);
	if (err) {
		dev_err(dev, "failed to enable axi clock: %d\n", err);
		return err;
	}
	err = clk_prepare_enable(priv->ahb_clk);
	if (err) {
		dev_err(dev, "failed to enable ahb clock: %d\n", err);
		return err;
	}
	err = clk_prepare_enable(priv->core_clk);
	if (err) {
		dev_err(dev, "failed to enable core clock: %d\n", err);
		return err;
	}
	err = clk_prepare_enable(priv->tm_clk);
	if (err) {
		dev_err(dev, "failed to enable tm clock: %d\n", err);
		return err;
	}
	err = clk_prepare_enable(priv->tx_clk);
	if (err) {
		dev_err(dev, "failed to enable tx clock: %d\n", err);
		return err;
	}
	err = clk_prepare_enable(priv->rx_clk);
	if (err) {
		dev_err(dev, "failed to enable rx clock: %d\n", err);
		return err;
	}

	return 0;
}

static int dwcmshc_ls_init(struct device *dev,
			    struct dwcmshc_priv *dwc_priv)
{
	struct linkedsemi_priv *priv;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv) {
		return -ENOMEM;
	}

	dwc_priv->priv = priv;

	return dwcmshc_ls_init_framework(dev, dwc_priv);
}

static void dwcmshc_ls_postinit(struct sdhci_host *host)
{
	host->mmc->caps &= ~(MMC_CAP_SD_HIGHSPEED | MMC_CAP_UHS | MMC_CAP_DDR);
	host->mmc->caps2 &= ~(MMC_CAP2_HS200 | MMC_CAP2_HS400 |
			      MMC_CAP2_HS400_ES);
}

static unsigned int dwcmshc_get_max_clock(struct sdhci_host *host)
{
	return sdhci_pltfm_clk_get_max_clock(host);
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
	u16 ctrl_2;

	if (timing != MMC_TIMING_LEGACY && timing != MMC_TIMING_MMC_HS) {
		dev_err(mmc_dev(host->mmc),
			"unsupported timing %u, falling back to legacy\n",
			timing);
		timing = MMC_TIMING_LEGACY;
	}

	ctrl_2 = sdhci_readw(host, SDHCI_HOST_CONTROL2);
	ctrl_2 &= ~SDHCI_CTRL_UHS_MASK;
	if (timing == MMC_TIMING_MMC_HS) {
		ctrl_2 |= SDHCI_CTRL_UHS_SDR25;
	} else {
		ctrl_2 |= SDHCI_CTRL_UHS_SDR12;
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
	priv->clk_saved = true;
	dwcmshc_ls_disable_card_clk(host);

	ret = sdhci_suspend_host(host);
	if (ret) {
		dwcmshc_ls_enable_card_clk(host);
		priv->clk_saved = false;
		return ret;
	}

	clk_disable_unprepare(priv->rx_clk);
	clk_disable_unprepare(priv->tx_clk);
	clk_disable_unprepare(priv->tm_clk);
	clk_disable_unprepare(priv->core_clk);
	clk_disable_unprepare(priv->ahb_clk);
	clk_disable_unprepare(priv->axi_clk);

	return 0;
}

static int dwcmshc_ls_resume(struct device *dev)
{
	struct sdhci_host *host = dev_get_drvdata(dev);
	struct sdhci_pltfm_host *pltfm_host = sdhci_priv(host);
	struct dwcmshc_priv *dwc_priv = sdhci_pltfm_priv(pltfm_host);
	struct linkedsemi_priv *priv = dwc_priv->priv;
	const struct dwcmshc_ls_gear *gear;
	unsigned long tx_rate;
	u32 clk_ctrl;
	int ret;

	ret = clk_prepare_enable(priv->axi_clk);
	if (ret) {
		return ret;
	}
	ret = clk_prepare_enable(priv->ahb_clk);
	if (ret) {
		return ret;
	}
	ret = clk_prepare_enable(priv->core_clk);
	if (ret) {
		return ret;
	}
	ret = clk_prepare_enable(priv->tm_clk);
	if (ret) {
		return ret;
	}

	ret = sdhci_resume_host(host);
	if (ret) {
		return ret;
	}

	if (!priv->clk_saved) {
		return 0;
	}

	host->max_clk = priv->saved_max_clk;
	host->mmc->actual_clock = priv->saved_actual_clock;

	sdhci_writew(host, 0, SDHCI_CLOCK_CONTROL);

	msleep(1);

	tx_rate = clk_get_rate(priv->tx_clk);
	gear = dwcmshc_ls_gear(tx_rate);
	if (!tx_rate || !gear) {
		dev_warn(mmc_dev(host->mmc),
			 "unsupported tx rate %lu on resume\n", tx_rate);
		return -EINVAL;
	}

	sdhci_writew(host, SDHCI_CLOCK_INT_EN | SDHCI_CLOCK_PLL_EN,
		     SDHCI_CLOCK_CONTROL);
	ret = readw_poll_timeout(host->ioaddr + SDHCI_CLOCK_CONTROL,
				 clk_ctrl,
				 clk_ctrl & SDHCI_CLOCK_INT_STABLE,
				 DWCMSHC_LS_INT_STABLE_POLL_US,
				 DWCMSHC_LS_INT_STABLE_TIMEOUT_US);
	if (ret) {
		dev_err(mmc_dev(host->mmc),
			"clock stable poll failed: %d\n", ret);
		return ret;
	}
	ret = dwcmshc_ls_phy_preload(mmc_dev(host->mmc), priv, gear);
	if (ret) {
		return ret;
	}
	ret = dwcmshc_ls_phy_commit(mmc_dev(host->mmc), priv, gear);
	if (ret) {
		return ret;
	}
	ret = clk_prepare_enable(priv->tx_clk);
	if (ret) {
		dev_err(mmc_dev(host->mmc),
			"failed to re-enable tx clk: %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(priv->rx_clk);
	if (ret) {
		dev_err(mmc_dev(host->mmc),
			"failed to re-enable rx clk: %d\n", ret);
		return ret;
	}

	ret = readw_poll_timeout(host->ioaddr + SDHCI_CLOCK_CONTROL,
				 clk_ctrl,
				 clk_ctrl & SDHCI_CLOCK_INT_STABLE,
				 DWCMSHC_LS_INT_STABLE_POLL_US,
				 DWCMSHC_LS_INT_STABLE_TIMEOUT_US);
	if (ret) {
		dev_err(mmc_dev(host->mmc),
			"clock stable poll failed: %d\n", ret);
		return ret;
	}
	sdhci_writew(host, priv->saved_clk_ctrl, SDHCI_CLOCK_CONTROL);
	msleep(1);
	priv->clk_saved = false;
	return 0;
}

static const struct dev_pm_ops dwcmshc_ls_pmops = {
	SYSTEM_SLEEP_PM_OPS(dwcmshc_ls_suspend, dwcmshc_ls_resume)
	RUNTIME_PM_OPS(dwcmshc_ls_runtime_suspend, dwcmshc_ls_runtime_resume, NULL)
};

static int dwcmshc_ls_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sdhci_pltfm_host *pltfm_host;
	struct sdhci_host *host;
	struct dwcmshc_priv *priv;
	struct linkedsemi_priv *ls_priv;
	u32 extra;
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
	if (!host->mmc->f_max) {
		host->mmc->f_max = DWCMSHC_LS_MAX_HZ;
	}
	if (host->mmc->f_max > DWCMSHC_LS_MAX_HZ) {
		return dev_err_probe(dev, -EOPNOTSUPP,
				     "max-frequency %u Hz exceeds %lu Hz\n",
				     host->mmc->f_max, DWCMSHC_LS_MAX_HZ);
	}

	sdhci_get_of_property(pdev);

	host->mmc_host_ops.request = dwcmshc_request;

	err = dwcmshc_ls_init(dev, priv);
	if (err) {
		return err;
	}

	ls_priv = priv->priv;
	pltfm_host->clk = ls_priv->core_clk;

	pm_runtime_get_noresume(dev);
	err = pm_runtime_set_active(dev);
	if (err) {
		pm_runtime_put_noidle(dev);
		return err;
	}
	pm_runtime_enable(dev);

	host->quirks |= SDHCI_QUIRK_NO_LED;

	err = sdhci_setup_host(host);
	if (err) {
		pm_runtime_disable(dev);
		pm_runtime_put_noidle(dev);
		return err;
	}

	dwcmshc_ls_postinit(host);

	err = __sdhci_add_host(host);
	if (err) {
		sdhci_cleanup_host(host);
		pm_runtime_disable(dev);
		pm_runtime_put_noidle(dev);
		return err;
	}

	err = pm_runtime_put(dev);
	if (err) {
		dev_warn(dev, "runtime PM put failed: %d\n", err);
	}

	return 0;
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
