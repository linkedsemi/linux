// SPDX-License-Identifier: GPL-2.0
/*
 * Linux I3C master driver for the Linkedsemi LS2010 I3C controller.
 *
 * Implements bus init/cleanup, DAA, broadcast and directed CCCs, private
 * and I2C-compatible transfers, IBI, open-drain speed control and CCC
 * capability reporting.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/i3c/master.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/sprintf.h>
#include <linux/string.h>

#define DRV_NAME	"linkedsemi-i3c-master"
/* ------------------------------------------------------------------ */
/* Register offsets */
/* ------------------------------------------------------------------ */
#define I3C_CFGR		0x00
#define I3C_SCONFIG		0x04
#define I3C_SCAPABILITIES	0x60
#define I3C_TIMINGR0		0x80
#define I3C_TIMINGR1		0x84
#define I3C_TIMINGR2		0x88
#define I3C_CR			0x8c
#define I3C_SR			0x90
#define I3C_TDR			0x94
#define I3C_RDR			0x98
#define I3C_DEVRX(n)		(0x140 + 4 * (n))
#define I3C_IER			0x150
#define I3C_CEVR		0x154
#define I3C_EVR			0x158
#define I3C_IBIDR		0x15c
#define I3C_SER			0x160
#define I3C_RMR			0x164
#define I3C_SCONFIG2		0x16c

/* CFGR
 * Bit names follow the vendor M_CFG register description.  Bit 1 is
 * crr_10_11 (Control Role Request version selection), not CE3_ENABLE.
 */
#define CFGR_MASTER_EN		BIT(0)
#define CFGR_CRR_10_11		BIT(1)
#define CFGR_NOARBH		BIT(2)
#define CFGR_RSTPTRN		BIT(3)
#define CFGR_EXITPTRN		BIT(4)
#define CFGR_HKSDAEN		BIT(5)
#define CFGR_HJACK		BIT(7)
#define CFGR_RXFLUSH		BIT(9)
#define CFGR_TXFLUSH		BIT(13)
#define CFGR_TXTHRES		BIT(14)
#define CFGR_SFLUSH		BIT(17)
#define CFGR_SMODE		BIT(18)
#define CFGR_CFLUSH		BIT(21)
#define CFGR_STOP_MODE		BIT(22)

/* SCONFIG */
#define SCONFIG_SLVENA		BIT(0)

/*
 * M_SLAVE_EN (0x16C):
 *   [4]   s_pattern_delay: reserved, must stay 0
 *   [3:2] sda_scl_async:   reserved, must stay 0
 *   [1]   cf_master_accr:  ACCCR command enable
 *   [0]   slave_en:        slave clock enable (not used in master mode)
 */
#define SCONFIG2_SLAVE_EN		BIT(0)
#define SCONFIG2_CF_MASTER_ACCR		BIT(1)
#define SCONFIG2_S_PATTERN_DELAY	BIT(4)

/* TIMINGR0 */
#define TIMINGR0_SCLH_I2C(x)	(FIELD_PREP(GENMASK(31, 24), (x)))
#define TIMINGR0_SCLL_OD(x)	(FIELD_PREP(GENMASK(23, 16), (x)))
#define TIMINGR0_SCLH_I3C(x)	(FIELD_PREP(GENMASK(15, 8), (x)))
#define TIMINGR0_SCLL_PP(x)	(FIELD_PREP(GENMASK(7, 0), (x)))

/* TIMINGR1 */
/*
 * SDA_HD uses TIMINGR1[31:28] as four independent one-hot bits,
 * sda_hold3..0, which cannot be combined.  Valid values are 0, 1, 2,
 * 4 and 8 (bit28..31).
 */
#define TIMINGR1_SDA_HD(x)	(FIELD_PREP(GENMASK(31, 28), (x)))
#define TIMINGR1_FREE(x)	(FIELD_PREP(GENMASK(22, 16), (x)))
#define TIMINGR1_ASNCR(x)	(FIELD_PREP(GENMASK(9, 8), (x)))
#define TIMINGR1_AVAL(x)	(FIELD_PREP(GENMASK(7, 0), (x)))

/* TIMINGR2 */
#define TIMINGR2_STALL(x)	(FIELD_PREP(GENMASK(15, 8), (x)))
#define TIMINGR2_STALLA		BIT(3)

/* SCAPABILITIES: slave capability register (MASTER means controller-capable target) */
#define SCAP_DMA		BIT(31)
#define SCAP_INT		BIT(30)
#define SCAP_FIFORX(x)		FIELD_GET(GENMASK(29, 28), (x))
#define SCAP_FIFOTX(x)		FIELD_GET(GENMASK(27, 26), (x))
#define SCAP_MASTER		BIT(9)

/* Additional CFGR bits */
#define CFGR_TSFSET		BIT(30)

/* CR: command register */
#define CR_DCNT(x)		FIELD_PREP(GENMASK(15, 0), (x))
#define CR_RNW			BIT(16)
#define CR_ADD(x)		FIELD_PREP(GENMASK(23, 17), (x))
#define CR_CCC(x)		FIELD_PREP(GENMASK(23, 16), (x))
#define CR_MTYPE(x)		FIELD_PREP(GENMASK(30, 27), (x))
#define CR_MEND			BIT(31)

#define MTYPE_PRIVATE		0x2
#define MTYPE_DIRECT		0x3
#define MTYPE_LEGACY_I2C	0x4
#define MTYPE_CCC		0x6

/* SR */
#define SR_XDCNT(x)		FIELD_GET(GENMASK(15, 0), (x))
#define SR_ABT			BIT(17)
#define SR_DIR			BIT(18)

/* EVR: event register */
#define EVR_CFEF		BIT(0)
#define EVR_TXFEF		BIT(1)
#define EVR_CFNFF		BIT(2)
#define EVR_CFFF		BIT(6)
#define EVR_TXFF		BIT(7)
#define EVR_SFNEF		BIT(3)
#define EVR_TXFNFF		BIT(4)
#define EVR_RXFNEF		BIT(5)
#define EVR_FCF			BIT(9)
#define EVR_RXTGTENDF		BIT(10)
#define EVR_ERRF		BIT(11)
#define EVR_BUSY		BIT(12)
#define EVR_IBIF		BIT(15)
#define EVR_CRF			BIT(17)
#define EVR_HJF			BIT(19)

/* CEVR: write 1 to clear event bits */
#define CEVR_CFCF		BIT(9)
#define CEVR_RXTGTEND		BIT(10)
#define CEVR_CERRF		BIT(11)

/* SER: controller error status */
#define SER_CODERR		GENMASK(3, 0)
#define SER_PERR		BIT(4)
#define SER_DOVR		BIT(6)
#define SER_COVR		BIT(7)
#define SER_ANACK		BIT(8)
#define SER_DNACK		BIT(9)

/* CODERR values */
#define CODERR_CE1		0x1	/* bus data differs from expected */
#define CODERR_CE2		0x2	/* broadcast address 0x7E not acknowledged */

/* M_RMR (0x164): IBI receive information */
#define RMR_RADD(x)		FIELD_GET(GENMASK(23, 17), (x))
#define RMR_IBIRDCNT(x)		FIELD_GET(GENMASK(2, 0), (x))

/* M_RIBIDATA (0x15c): IBI payload, up to 4 bytes; byte 0 is the MDB */
#define APB_I3C_IBI_MAX_PAYLOAD	4

/* M_DEVR1..4: device address table (master mode) */
#define DEVRX_DADDR(x)		FIELD_PREP(GENMASK(7, 1), (x))
#define DEVRX_IBIACK		BIT(16)
#define DEVRX_CRACK		BIT(17)
#define DEVRX_IBI_EN		BIT(18)
#define DEVRX_DIS		BIT(31)
#define APB_I3C_MAX_DEVS	4

/* IBI bit shared by M_INTR_CLR and M_INTR_RAW */
#define INTR_IBI		BIT(15)

/* M_IER: interrupt enable, bit layout matches M_EVR */
#define IER_IBIF		BIT(15)

/* Polling timeout in microseconds */
#define APB_I3C_POLL_US		2000

/* Per-stage polling budgets: short for register readiness, long for frames */
#define APB_I3C_CF_WAIT_US	(APB_I3C_POLL_US / 5)
#define APB_I3C_CCC_BUDGET_US	(APB_I3C_POLL_US * 20)
#define APB_I3C_DAA_BUDGET_US	(APB_I3C_POLL_US * 50)
#define APB_I3C_MSG_BUDGET_US	(APB_I3C_POLL_US * 50)

/* I3C timing minimums (ns) */
#define SCLL_OD_MIN_I3C_NS	200ull
#define SCLH_I3C_MIN_NS		32ull
#define SCLL_PP_MIN_NS		32ull

/* I2C-compatible timing minimums (ns) */
#define SCLL_OD_MIN_FM_NS	1320ull
#define SCLL_OD_MIN_FMP_NS	500ull
#define SCLH_I2C_MIN_FM_NS	600ull
#define SCLH_I2C_MIN_FMP_NS	260ull

/* Slow open-drain rate required before RSTDAA/ENTDAA */
#define APB_I3C_SLOW_OD_HZ	100000u

/* Default TIMINGR1[31:28] SDA_HD: bit29 (2x tI3CCLK/2) */
#define APB_I3C_DEFAULT_SDA_HD	2u

/* Controller TX FIFO depth (bytes) */
#define APB_I3C_TX_FIFO		16

/*
 * Internal counting clock is twice FCLK (both-edge sampling).  The
 * module parameter below is a fallback when the clock rate is unavailable.
 */
static unsigned int clock_rate_mhz;
module_param(clock_rate_mhz, uint, 0444);
MODULE_PARM_DESC(clock_rate_mhz,
		 "fallback core clock rate in MHz if DT and clk framework are unavailable (0 = disabled)");

/*
 * Timing parameters come from DT first; module parameters provide
 * overrides/defaults (0 means unspecified).  A DT value of 0 for
 * scl-od-hz leaves the open-drain low time unconstrained.
 */
static unsigned int scl_i3c_hz;
module_param(scl_i3c_hz, uint, 0444);
MODULE_PARM_DESC(scl_i3c_hz, "override: I3C SDR SCL rate in Hz (0 = DT/default)");

/*
 * Target SCL rate for open-drain phases.  TIMINGR0 shares sclh_i3c
 * between open-drain and push-pull, so lowering the open-drain rate is
 * done by extending scll_od; this results in an asymmetric waveform.
 */
static unsigned int scl_od_hz;
module_param(scl_od_hz, uint, 0444);
MODULE_PARM_DESC(scl_od_hz, "override: open-drain phase SCL rate in Hz (0 = DT/default)");

/*
 * I3C SCL high time in ns.  It is shared by open-drain and push-pull
 * phases; the driver enforces at least 50% low time (high <= low).
 */
static unsigned int sclh_ns;
module_param(sclh_ns, uint, 0444);
MODULE_PARM_DESC(sclh_ns, "override: I3C SCL high time in ns (0 = DT/default)");

/*
 * TIMINGR1[31:28] sda_hold3..0, reset 0.  The four bits are independent
 * one-hot selections (cannot be combined): 1->bit28 (1x), 2->bit29 (2x),
 * 4->bit30 (3x), 8->bit31 (4x), in units of tI3CCLK/2; 0 selects none.
 * Default is 2 (bit29, 2x); -1 uses the DT/default value.
 */
static int sda_hd = -1;
module_param(sda_hd, int, 0444);
MODULE_PARM_DESC(sda_hd, "override: TIMINGR1[31:28] sda_hold one-hot value 0/1/2/4/8 (-1 = DT/default 2)");

/*
 * M_CFG.noarb: skip the 0x7E broadcast header that normally precedes
 * controller-initiated transfers.  The header is enabled by default;
 * skipping it is only safe when no IBI or controller-role request can
 * occur concurrently on the bus (e.g. legacy I2C-only targets).
 */
static bool noarb;
module_param(noarb, bool, 0444);
MODULE_PARM_DESC(noarb, "override: skip the 0x7E broadcast header (M_CFG.noarb, default 0 = header enabled)");

struct apb_i3c_master {
	/* Must be embedded: the I3C core uses this sub-object */
	struct i3c_master_controller base;

	void __iomem	*regs;
	struct clk	*clk;
	u32		clk_hz;		/* core clock rate, resolved at probe */
	int		irq;

	/* timing policy parsed by apb_i3c_parse_timing() */
	u32		scl_i3c_hz;
	u32		scl_i2c_hz;
	u32		scl_od_hz;
	u32		sclh_ns;
	int		sda_hd;
	bool		noarb;

	/*
	 * Serialize normal transfers.  i3c_bus_normaluse_lock() protects bus
	 * state but does not serialize normal transfers, so the master driver
	 * must provide its own lock to avoid concurrent FIFO/CR/TDR access.
	 */
	struct mutex	xfer_lock;

	/* Hardware provides four M_DEVR slots for IBI */
	spinlock_t		ibi_lock;
	struct i3c_dev_desc	*ibi_devs[APB_I3C_MAX_DEVS];
};

static inline struct apb_i3c_master *
to_apb_i3c(struct i3c_master_controller *master)
{
	return container_of(master, struct apb_i3c_master, base);
}

/* ------------------------------------------------------------------ */
/* Timing calculation */
/* ------------------------------------------------------------------ */

/*
 * Calculate SCLL_OD and SCLH_I2C for I2C-compatible timing.  The
 * minimum low/high times depend on whether the rate is FM or FM+;
 * return false if the values cannot be encoded in the 8-bit fields.
 */
static bool apb_i3c_calc_i2c_timing(u64 cnt_clk, u32 rate,
				    u64 *scll_od, u64 *sclh_i2c)
{
	bool fmp = rate > 400000;
	u64 min_od = DIV_ROUND_UP_ULL((fmp ? SCLL_OD_MIN_FMP_NS : SCLL_OD_MIN_FM_NS) *
				      cnt_clk, 1000000000ull) - 1;
	u64 min_h = DIV_ROUND_UP_ULL((fmp ? SCLH_I2C_MIN_FMP_NS : SCLH_I2C_MIN_FM_NS) *
				     cnt_clk, 1000000000ull) - 1;
	u64 period = DIV_ROUND_UP_ULL(cnt_clk, rate);
	s64 high;

	if (min_od > 0xff)
		return false;
	high = (s64)period - (s64)min_od - 2;
	if (high < (s64)min_h || high > 0xff)
		return false;

	*scll_od = min_od;
	*sclh_i2c = (u64)high;
	return true;
}

/**
 * apb_i3c_set_timing - program TIMINGR0/1/2 for the counting clock
 * @priv: controller
 * @cnt_clk: internal counting clock rate (Hz), FCLK * 2
 * @od_hz: open-drain phase rate; 0 leaves low time unconstrained
 * @quiet: suppress normal-path logging (set_speed/recovery path)
 * @slow_od: temporarily extend open-drain low time before RSTDAA/ENTDAA
 *
 * When i2c-scl-hz is configured, SCLL_OD/SCLH_I2C are calculated for
 * I2C-compatible timing.  I3C open-drain shares SCLL_OD with legacy I2C
 * and SCLH_I3C with push-pull.  If the requested I2C rate cannot be
 * encoded, fall back to 1 MHz (FM+).
 */
static int apb_i3c_set_timing(struct apb_i3c_master *priv, u64 cnt_clk,
			      u32 od_hz, bool quiet, bool slow_od)
{
	struct device *dev = priv->base.dev.parent;
	u64 scll_od, sclh_i2c, sclh_i3c, scll_pp;
	u64 min_h, min_od, min_pp;
	u32 tim0, tim1, tim2;
	u32 i2c_hz = priv->scl_i2c_hz;

	/* Convert I3C minimums to "clock cycles - 1" */
	min_h  = DIV_ROUND_UP_ULL(SCLH_I3C_MIN_NS * cnt_clk, 1000000000ull) - 1;
	min_od = DIV_ROUND_UP_ULL(SCLL_OD_MIN_I3C_NS * cnt_clk, 1000000000ull) - 1;
	min_pp = DIV_ROUND_UP_ULL(SCLL_PP_MIN_NS * cnt_clk, 1000000000ull) - 1;

	/*
	 * SCLH_I3C is shared by open-drain and push-pull; program it from
	 * sclh_ns and keep it above the I3C minimum.
	 */
	if (priv->sclh_ns)
		sclh_i3c = DIV_ROUND_UP_ULL((u64)priv->sclh_ns * cnt_clk, 1000000000ull) - 1;
	else
		sclh_i3c = min_h;
	if (sclh_i3c < min_h)
		sclh_i3c = min_h;

	if (i2c_hz) {
		u64 i2c_od, i2c_high;

		if (!apb_i3c_calc_i2c_timing(cnt_clk, i2c_hz, &i2c_od, &i2c_high)) {
			u32 fallback = 1000000u;

			if (i2c_hz != fallback &&
			    apb_i3c_calc_i2c_timing(cnt_clk, fallback, &i2c_od, &i2c_high)) {
				if (!quiet)
					dev_warn(dev,
						 "I2C SCL %uHz not encodable at %lluHz counter clock, use %uHz\n",
						 i2c_hz, cnt_clk, fallback);
				else
					dev_dbg(dev,
						"I2C SCL %uHz not encodable at %lluHz counter clock, use %uHz\n",
						i2c_hz, cnt_clk, fallback);
				i2c_hz = fallback;
			} else {
				dev_err(dev,
					"I2C SCL %uHz not encodable at %lluHz counter clock\n",
					i2c_hz, cnt_clk);
				return -EINVAL;
			}
		}

		scll_od = i2c_od;
		sclh_i2c = i2c_high;

		/*
		 * The core requires slow open-drain phases before RSTDAA; extend
		 * SCLL_OD temporarily.  No legacy I2C transfer is active yet, and
		 * set_speed(NORMAL) restores the I2C timing afterwards.
		 */
		if (slow_od) {
			u64 period = DIV_ROUND_UP_ULL(cnt_clk,
						      od_hz ? od_hz : APB_I3C_SLOW_OD_HZ);
			u64 slow_scll;

			if (period < 2 * (sclh_i3c + 1))
				period = 2 * (sclh_i3c + 1);
			slow_scll = period - sclh_i3c - 2;
			if (slow_scll > scll_od)
				scll_od = slow_scll;
		}
	} else {
		/* Pure I3C bus: open-drain and push-pull share the same high time */
		sclh_i2c = sclh_i3c;
		scll_od = 0;
		if (od_hz) {
			u64 period = DIV_ROUND_UP_ULL(cnt_clk, od_hz);

			/*
			 * Duty cycle <= 50% (high <= low): the high phase occupies
			 * (sclh_i3c + 1) cycles, so the period must be at least
			 * 2 * (sclh_i3c + 1) cycles; expand it if needed.
			 */
			if (period < 2 * (sclh_i3c + 1))
				period = 2 * (sclh_i3c + 1);
			scll_od = period - sclh_i3c - 2;
		}
		if (scll_od < min_od)
			scll_od = min_od;
		if (scll_od < sclh_i3c)
			scll_od = sclh_i3c;
	}

	/* Push-pull phase low time */
	if (!priv->scl_i3c_hz || (u64)priv->scl_i3c_hz > cnt_clk)
		return -EINVAL;
	{
		u64 period = DIV_ROUND_UP_ULL(cnt_clk, priv->scl_i3c_hz);

		if (period < 2 * (sclh_i3c + 1))
			period = 2 * (sclh_i3c + 1);
		scll_pp = period - sclh_i3c - 2;
	}
	if (scll_pp < min_pp)
		scll_pp = min_pp;
	if (scll_pp < sclh_i3c)
		scll_pp = sclh_i3c;

	/*
	 * All four fields are 8 bits and FIELD_PREP silently truncates
	 * overflows.  A high-time overflow is a configuration error; a
	 * low-time overflow means the requested rate is not representable,
	 * so clamp to the maximum value (slowest rate) and warn.
	 */
	if (sclh_i2c > 0xff || sclh_i3c > 0xff) {
		dev_err(dev,
			"SCL high time overflow (max 255): sclh_i2c=%llu sclh_i3c=%llu\n",
			sclh_i2c, sclh_i3c);
		return -EINVAL;
	}
	if (scll_od > 0xff) {
		if (!quiet)
			dev_warn(dev, "OD low time %llu > 255, clamped\n", scll_od);
		else
			dev_dbg(dev, "OD low time %llu > 255, clamped\n", scll_od);
		scll_od = 0xff;
	}
	if (scll_pp > 0xff) {
		if (!quiet)
			dev_warn(dev, "PP low time %llu > 255, clamped\n", scll_pp);
		else
			dev_dbg(dev, "PP low time %llu > 255, clamped\n", scll_pp);
		scll_pp = 0xff;
	}

	tim0 = TIMINGR0_SCLH_I2C(sclh_i2c) | TIMINGR0_SCLL_OD(scll_od) |
	       TIMINGR0_SCLH_I3C(sclh_i3c) | TIMINGR0_SCLL_PP(scll_pp);

	/*
	 * FREE is programmed as 0x7f following the hardware programming guide.
	 * SDA_HD defaults to 2 (bit29, 2x tI3CCLK/2); valid values are 0/1/2/4/8.
	 * AVAL = ceil(1us * cnt_clk / 1e9) - 1.
	 */
	{
		u64 aval = DIV_ROUND_UP_ULL(1000ull * cnt_clk, 1000000000ull) - 1;
		u32 hd;

		if (aval > 0xff) {
			dev_err(dev, "AVAL overflow: %llu (max 255) at %lluHz\n",
				aval, cnt_clk);
			return -EINVAL;
		}
		if (priv->sda_hd < 0)
			hd = APB_I3C_DEFAULT_SDA_HD;
		else
			hd = priv->sda_hd;
		if (hd != 0 && hd != 1 && hd != 2 && hd != 4 && hd != 8) {
			dev_err(dev, "invalid sda_hd %u (valid: 0/1/2/4/8)\n", hd);
			return -EINVAL;
		}
		tim1 = TIMINGR1_SDA_HD(hd) | TIMINGR1_FREE(0x7f) |
		       TIMINGR1_ASNCR(0) | TIMINGR1_AVAL(aval);
	}

	tim2 = TIMINGR2_STALL(2) | TIMINGR2_STALLA;

	writel(tim0, priv->regs + I3C_TIMINGR0);
	writel(tim1, priv->regs + I3C_TIMINGR1);
	writel(tim2, priv->regs + I3C_TIMINGR2);

	dev_dbg(dev,
		"timing: cnt_clk=%llu TIMINGR0=0x%08x TIMINGR1=0x%08x TIMINGR2=0x%08x\n",
		cnt_clk, tim0, tim1, tim2);

	if (!quiet) {
		if (i2c_hz)
			dev_info(dev,
				 "timing: I2C=%lluHz OD=%lluHz PP=%lluHz TIMINGR0=0x%08x TIMINGR1=0x%08x\n",
				 div_u64(cnt_clk, (u32)(scll_od + sclh_i2c + 2)),
				 div_u64(cnt_clk, (u32)(scll_od + sclh_i3c + 2)),
				 div_u64(cnt_clk, (u32)(scll_pp + sclh_i3c + 2)),
				 tim0, tim1);
		else
			dev_info(dev, "timing: OD=%lluHz PP=%lluHz TIMINGR0=0x%08x TIMINGR1=0x%08x\n",
				 div_u64(cnt_clk, (u32)(scll_od + sclh_i3c + 2)),
				 div_u64(cnt_clk, (u32)(scll_pp + sclh_i3c + 2)),
				 tim0, tim1);
	}

	return 0;
}

/* ------------------------------------------------------------------ */
/* i3c_master_controller_ops                                          */
/* ------------------------------------------------------------------ */

#define APB_I3C_DEFAULT_SCL_I3C_HZ	12500000u
#define APB_I3C_DEFAULT_SCL_OD_HZ	400000u
#define APB_I3C_DEFAULT_SCLH_NS		40u

/*
 * apb_i3c_parse_timing - parse timing parameters from DT and parameters
 *
 * DT properties: i3c-scl-hz, i2c-scl-hz, linkedsemi,scl-i3c-hz,
 * linkedsemi,scl-od-hz, linkedsemi,sclh-ns, linkedsemi,sda-hd,
 * linkedsemi,noarb.  A DT scl-od-hz value of 0 leaves the open-drain low
 * time unconstrained.
 */
static void apb_i3c_parse_timing(struct apb_i3c_master *priv, struct device *dev)
{
	u32 v;

	priv->scl_i3c_hz = APB_I3C_DEFAULT_SCL_I3C_HZ;
	if (!device_property_read_u32(dev, "i3c-scl-hz", &v) && v)
		priv->scl_i3c_hz = v;
	else if (!device_property_read_u32(dev, "linkedsemi,scl-i3c-hz", &v) && v)
		priv->scl_i3c_hz = v;
	if (scl_i3c_hz)
		priv->scl_i3c_hz = scl_i3c_hz;

	priv->scl_i2c_hz = 0;
	if (!device_property_read_u32(dev, "i2c-scl-hz", &v))
		priv->scl_i2c_hz = v;

	priv->scl_od_hz = APB_I3C_DEFAULT_SCL_OD_HZ;
	if (!device_property_read_u32(dev, "linkedsemi,scl-od-hz", &v))
		priv->scl_od_hz = v;
	if (scl_od_hz)
		priv->scl_od_hz = scl_od_hz;

	priv->sclh_ns = APB_I3C_DEFAULT_SCLH_NS;
	if (!device_property_read_u32(dev, "linkedsemi,sclh-ns", &v) && v)
		priv->sclh_ns = v;
	if (sclh_ns)
		priv->sclh_ns = sclh_ns;

	priv->sda_hd = APB_I3C_DEFAULT_SDA_HD;
	if (!device_property_read_u32(dev, "linkedsemi,sda-hd", &v))
		priv->sda_hd = v;
	if (sda_hd >= 0)
		priv->sda_hd = sda_hd;

	priv->noarb = device_property_read_bool(dev, "linkedsemi,noarb") || noarb;

	dev_dbg(dev, "timing cfg: scl_i3c=%uHz scl_i2c=%uHz scl_od=%uHz sclh=%uns sda_hd=%d noarb=%d\n",
		priv->scl_i3c_hz, priv->scl_i2c_hz, priv->scl_od_hz,
		priv->sclh_ns, priv->sda_hd, priv->noarb);
}

/*
 * Basic controller configuration: CFGR FIFO/mode bits and disable slave
 * mode.  MASTER_EN is handled by the caller.  Also used to restore
 * configuration after a soft reset toggling MASTER_EN.
 */
static void apb_i3c_hw_config(struct apb_i3c_master *priv)
{
	u32 val;

	val = readl(priv->regs + I3C_CFGR);
	val |= CFGR_TXTHRES | CFGR_EXITPTRN | CFGR_RSTPTRN;
	val &= ~(CFGR_SMODE | CFGR_CRR_10_11);	/* normal mode + CRR 1.0 */
	if (priv->noarb)
		val |= CFGR_NOARBH;
	else
		val &= ~CFGR_NOARBH;
	writel(val, priv->regs + I3C_CFGR);

	/*
	 * M_SLAVE_EN (0x16C): disable slave mode.  s_pattern_delay (bit 4)
	 * is reserved and must be kept 0.
	 */
	val = readl(priv->regs + I3C_SCONFIG2);
	val &= ~(SCONFIG2_SLAVE_EN | SCONFIG2_S_PATTERN_DELAY);
	writel(val, priv->regs + I3C_SCONFIG2);

	val = readl(priv->regs + I3C_SCONFIG);
	val &= ~SCONFIG_SLVENA;
	writel(val, priv->regs + I3C_SCONFIG);
}

static int apb_i3c_bus_init(struct i3c_master_controller *master)
{
	struct apb_i3c_master *priv = to_apb_i3c(master);
	struct device *dev = master->dev.parent;
	struct i3c_device_info info = { };
	u64 cnt_clk;
	u32 val;
	int ret;

	/* Internal counting clock is core clock * 2 (both-edge sampling) */
	cnt_clk = (u64)priv->clk_hz * 2;

	apb_i3c_parse_timing(priv, dev);

	/* Read capability register to verify the IP responds */
	val = readl(priv->regs + I3C_SCAPABILITIES);
	if (val == 0 || val == 0xffffffff) {
		dev_err(dev, "invalid SCAPABILITIES=0x%08x, no IP at this address\n",
			val);
		return -ENODEV;
	}
	dev_info(dev, "SCAPABILITIES=0x%08x master_cap=%u int_cap=%u fifo_tx=%u fifo_rx=%u\n",
		 val, !!(val & SCAP_MASTER), !!(val & SCAP_INT),
		 (u32)SCAP_FIFOTX(val), (u32)SCAP_FIFORX(val));

	apb_i3c_hw_config(priv);

	ret = apb_i3c_set_timing(priv, cnt_clk, priv->scl_od_hz, false, false);
	if (ret)
		return ret;

	/*
	 * Allocate a dynamic address for the master itself.  It cannot be 0
	 * because i3c_master_set_info() validates dyn_addr through
	 * i3c_bus_dev_addr_is_avail().
	 */
	ret = i3c_master_get_free_addr(master, 0);
	if (ret < 0)
		return ret;

	info.dyn_addr = ret;

	/*
	 * This controller has no device-role registers and does not support
	 * HDR, IBI or hot-join as a target, so bcr/dcr/pid are 0.
	 */
	info.bcr = 0;
	info.dcr = 0;
	info.pid = 0;

	/*
	 * i3c_master_set_info() must be called here; the core checks
	 * master->this after bus_init and rejects the controller otherwise.
	 */
	ret = i3c_master_set_info(master, &info);
	if (ret)
		return ret;

	/*
	 * Enable the controller last so a failed bus_init does not leave
	 * MASTER_EN set on the bus.
	 */
	val = readl(priv->regs + I3C_CFGR);
	writel(val | CFGR_MASTER_EN, priv->regs + I3C_CFGR);

	dev_info(dev, "bus_init done, master addr=0x%02x, master_en=1\n",
		 info.dyn_addr);

	return 0;
}

static void apb_i3c_bus_cleanup(struct i3c_master_controller *master)
{
	struct apb_i3c_master *priv = to_apb_i3c(master);

	/* Disable the controller so the bus is released on module unload */
	writel(readl(priv->regs + I3C_CFGR) & ~CFGR_MASTER_EN,
	       priv->regs + I3C_CFGR);

	dev_info(master->dev.parent, "bus_cleanup, master_en=0\n");
}

/*
 * apb_i3c_set_speed - switch open-drain speed before the first address
 *
 * Only the open-drain low time (SCLL_OD) changes; push-pull parameters
 * stay unchanged.  Slow open-drain is required before RSTDAA/ENTDAA.
 */
static int apb_i3c_set_speed(struct i3c_master_controller *master,
			     enum i3c_open_drain_speed speed)
{
	struct apb_i3c_master *priv = to_apb_i3c(master);
	bool slow = (speed == I3C_OPEN_DRAIN_SLOW_SPEED);
	u32 od_hz = slow ? APB_I3C_SLOW_OD_HZ : priv->scl_od_hz;
	int ret;

	ret = apb_i3c_set_timing(priv, (u64)priv->clk_hz * 2, od_hz, true, slow);
	if (ret)
		return ret;

	/* Log the programmed open-drain timing. */
	dev_info(master->dev.parent,
		 "set_speed %s: OD target %uHz TIMINGR0=0x%08x\n",
		 slow ? "slow" : "normal", od_hz,
		 readl(priv->regs + I3C_TIMINGR0));

	return 0;
}

/* Defined after the transfer primitives, which use wait/read helpers */
static int apb_i3c_do_daa(struct i3c_master_controller *master);

/* ------------------------------------------------------------------ */
/* Transfer primitives (polling implementation) */
/* Ops callbacks run under the I3C bus lock; transfers are completed
 * synchronously using bounded polling.
 */
/* ------------------------------------------------------------------ */

static int apb_i3c_wait_evr(struct apb_i3c_master *priv, u32 mask, u32 want,
			    unsigned int timeout_us)
{
	unsigned int i;

	for (i = 0; i < timeout_us; i++) {
		if ((readl(priv->regs + I3C_EVR) & mask) == want)
			return 0;
		udelay(1);
	}
	return -ETIMEDOUT;
}

/*
 * apb_i3c_wait_cf_empty - wait until the control FIFO is empty
 *
 * CFEF (empty) is used rather than CFNFF (not full) because the
 * hardware CFNFF indication is unreliable; the FIFO is empty whenever
 * CR can be written.
 */
static int apb_i3c_wait_cf_empty(struct apb_i3c_master *priv,
				 unsigned int timeout_us)
{
	return apb_i3c_wait_evr(priv, EVR_CFEF, EVR_CFEF, timeout_us);
}

/**
 * apb_i3c_prefill_tx - prefill the TX FIFO up to its capacity
 * @priv: controller
 * @data: data buffer
 * @len: total data length
 * @max: maximum bytes to prefill (normally FIFO depth)
 *
 * TXFF (FIFO full) is used as the space check; TXFNFF is a request
 * handshake that is 0 while idle and cannot indicate available space.
 * Chained transfers may still contain data from the previous message,
 * so writing blindly up to FIFO depth would overflow (SER.DOVR).
 *
 * Returns the number of bytes written.
 */
static unsigned int apb_i3c_prefill_tx(struct apb_i3c_master *priv,
				       const u8 *data, unsigned int len,
				       unsigned int max)
{
	unsigned int n = 0;

	while (data && n < len && n < max) {
		if (readl(priv->regs + I3C_EVR) & EVR_TXFF)
			break;
		writel(data[n++], priv->regs + I3C_TDR);
	}
	return n;
}

/**
 * apb_i3c_xfer_reset - clear stale status flags and flush FIFOs
 * @priv: controller
 *
 * FCF/ERRF from the previous frame can remain visible due to
 * cross-clock-domain synchronization and be mistaken for completion of
 * the next frame, so flush all state before every transfer.
 */
static void apb_i3c_xfer_reset(struct apb_i3c_master *priv)
{
	unsigned int i;
	u32 evr, cfgr;
	int ret;

	/* Wait for bus idle; soft reset the controller on timeout */
	for (i = 0; i < APB_I3C_POLL_US; i++) {
		if (!(readl(priv->regs + I3C_EVR) & EVR_BUSY))
			break;
		udelay(1);
	}
	if (i == APB_I3C_POLL_US) {
		cfgr = readl(priv->regs + I3C_CFGR);
		writel(cfgr & ~CFGR_MASTER_EN, priv->regs + I3C_CFGR);

		/*
		 * The hardware does not specify whether toggling MASTER_EN resets
		 * CFGR/timings, so reprogram them; this is idempotent.
		 */
		apb_i3c_hw_config(priv);
		ret = apb_i3c_set_timing(priv, (u64)priv->clk_hz * 2,
					 priv->scl_od_hz, true, false);
		if (ret)
			dev_err(priv->base.dev.parent,
				"failed to restore timing after reset: %d\n", ret);
		writel(readl(priv->regs + I3C_CFGR) | CFGR_MASTER_EN,
		       priv->regs + I3C_CFGR);
	}

	for (i = 0; i < APB_I3C_POLL_US; i++) {
		evr = readl(priv->regs + I3C_EVR);
		if (!(evr & (EVR_FCF | EVR_RXTGTENDF | EVR_ERRF)))
			break;
		if (evr & EVR_FCF)
			writel(CEVR_CFCF, priv->regs + I3C_CEVR);
		if (evr & EVR_RXTGTENDF)
			writel(CEVR_RXTGTEND, priv->regs + I3C_CEVR);
		if (evr & EVR_ERRF)
			writel(CEVR_CERRF, priv->regs + I3C_CEVR);
		udelay(1);
	}

	writel(readl(priv->regs + I3C_CFGR) | CFGR_SFLUSH, priv->regs + I3C_CFGR);

	for (i = 0; i < APB_I3C_POLL_US; i++) {
		if (!(readl(priv->regs + I3C_EVR) & EVR_RXFNEF))
			break;
		writel(readl(priv->regs + I3C_CFGR) | CFGR_RXFLUSH,
		       priv->regs + I3C_CFGR);
		udelay(1);
	}
	for (i = 0; i < APB_I3C_POLL_US &&
	     (readl(priv->regs + I3C_EVR) & EVR_RXFNEF); i++)
		(void)readl(priv->regs + I3C_RDR);

	for (i = 0; i < APB_I3C_POLL_US; i++) {
		if (readl(priv->regs + I3C_EVR) & EVR_TXFEF)
			break;
		writel(readl(priv->regs + I3C_CFGR) | CFGR_TXFLUSH,
		       priv->regs + I3C_CFGR);
		udelay(1);
	}

	for (i = 0; i < APB_I3C_POLL_US; i++) {
		if (readl(priv->regs + I3C_EVR) & EVR_CFEF)
			break;
		writel(readl(priv->regs + I3C_CFGR) | CFGR_CFLUSH,
		       priv->regs + I3C_CFGR);
		udelay(1);
	}
}

/* PERR protocol error codes */
static const char *apb_i3c_ce_str(u32 coderr)
{
	switch (coderr) {
	case 0:
		return "CE0(illegally formatted CCC)";
	case 1:
		return "CE1(bus data differs from expected)";
	case 2:
		return "CE2(broadcast address NACK, likely empty bus)";
	case 3:
		return "CE3(controller-role handoff failed)";
	case 8:
		return "CE4(no STOP detected)";
	default:
		return "CE?(reserved)";
	}
}

/**
 * apb_i3c_report_error - translate M_SER/M_SR into readable errors
 * @priv: controller
 * @id: address/CCC byte from I3C_CR[23:16]
 *
 * Called after a failed frame.  SER COVR/DOVR encode both TX and RX
 * conditions; direction is selected by M_SR.dir:
 *   COVR = C-FIFO underrun (write) or S-FIFO overrun (read)
 *   DOVR = TX-FIFO underrun (write) or RX-FIFO overrun (read)
 */
static void apb_i3c_report_error(struct apb_i3c_master *priv, u8 id)
{
	struct device *dev = priv->base.dev.parent;
	u32 ser = readl(priv->regs + I3C_SER);
	u32 sr = readl(priv->regs + I3C_SR);
	bool rd = sr & SR_DIR;
	char desc[192];
	int n = 0;

	if (ser & SER_ANACK)
		n += scnprintf(desc + n, sizeof(desc) - n,
			       "ANACK(address 0x%02x not acknowledged) ", id & 0x7f);
	if (ser & SER_DNACK)
		n += scnprintf(desc + n, sizeof(desc) - n,
			       "DNACK(data byte not acknowledged) ");
	if (ser & SER_COVR)
		n += scnprintf(desc + n, sizeof(desc) - n, "COVR(%s) ",
			       rd ? "S-FIFO overrun"
				  : "C-FIFO underrun: no control word when a restart was due");
	if (ser & SER_DOVR)
		n += scnprintf(desc + n, sizeof(desc) - n, "DOVR(%s) ",
			       rd ? "RX-FIFO overrun"
				  : "TX-FIFO underrun: no data byte when one was due");
	if (ser & SER_PERR)
		n += scnprintf(desc + n, sizeof(desc) - n, "PERR:%s ",
			       apb_i3c_ce_str(FIELD_GET(SER_CODERR, ser)));
	if (!n)
		scnprintf(desc, sizeof(desc), "unknown");

	if ((ser & SER_PERR) && FIELD_GET(SER_CODERR, ser) == CODERR_CE2)
		dev_dbg(dev,
			"id=0x%02x bus error SER=0x%08x: %s(SR: mid=%u dir=%s%s xdcnt=%u)\n",
			id, ser, desc,
			(u32)FIELD_GET(GENMASK(31, 24), sr), rd ? "read" : "write",
			(sr & SR_ABT) ? " abt=target-ended-read" : "", (u32)SR_XDCNT(sr));
	else
		dev_err(dev,
			"id=0x%02x bus error SER=0x%08x: %s(SR: mid=%u dir=%s%s xdcnt=%u)\n",
			id, ser, desc,
			(u32)FIELD_GET(GENMASK(31, 24), sr), rd ? "read" : "write",
			(sr & SR_ABT) ? " abt=target-ended-read" : "", (u32)SR_XDCNT(sr));
}

/**
 * apb_i3c_broadcast_ccc - issue a broadcast CCC
 * @priv: controller
 * @id: CCC command code
 * @data: optional additional data
 * @len: length of additional data
 *
 * Sequence:
 *   1. flush FIFOs and clear flags
 *   2. set CFGR.TSFSET to let the hardware accept a control word
 *   3. wait for EVR.CFEF (control FIFO empty), then prefill TX FIFO and
 *      write CR
 *   4. feed remaining data (checking TXFF for space) while polling FCF/ERRF
 */
static int apb_i3c_broadcast_ccc(struct apb_i3c_master *priv, u8 id,
				 const u8 *data, u16 len)
{
	struct device *dev = priv->base.dev.parent;
	unsigned int i = 0, us;
	u32 evr;
	int ret;

	apb_i3c_xfer_reset(priv);

	/*
	 * Keep the CR-write to data-feed window free of slow operations
	 * (especially dev_info) to avoid TX-FIFO underrun.  Prefill data and
	 * keep diagnostics at dev_dbg.
	 */
	dev_dbg(dev, "CCC[0x%02x]: after reset EVR=0x%08x CFGR=0x%08x\n",
		id, readl(priv->regs + I3C_EVR), readl(priv->regs + I3C_CFGR));

	writel(readl(priv->regs + I3C_CFGR) | CFGR_TSFSET, priv->regs + I3C_CFGR);

	/* Wait for the control FIFO to become empty */
	ret = apb_i3c_wait_cf_empty(priv, APB_I3C_CF_WAIT_US);
	if (ret) {
		dev_err(dev, "CCC[0x%02x]: control FIFO not empty after TSFSET\n",
			id);
		return ret;
	}

	/*
	 * Prefill the TX FIFO before writing CR.  The frame starts as soon as
	 * CR is written; an empty TX FIFO immediately raises TX-FIFO underrun
	 * (SER.dovr).
	 */
	/* Fill up to FIFO full; the remainder is fed by the loop below */
	i = apb_i3c_prefill_tx(priv, data, len, APB_I3C_TX_FIFO);

	writel(CR_CCC(id) | CR_DCNT(len) | CR_MTYPE(MTYPE_CCC) | CR_MEND,
	       priv->regs + I3C_CR);

	dev_dbg(dev, "CCC[0x%02x]: after CR write EVR=0x%08x (prefilled=%u)\n",
		id, readl(priv->regs + I3C_EVR), i);

	for (us = 0; us < APB_I3C_POLL_US; us++) {
		evr = readl(priv->regs + I3C_EVR);

		if ((evr & EVR_TXFEF) && i < len) {
			/*
			 * M_WDATA (0x94) is a 32-bit register and the APB bridge only
			 * supports 32-bit accesses; byte writes are dropped and cause
			 * TX underrun.
			 */
			writel(data[i++], priv->regs + I3C_TDR);
			continue;
		}

		if (evr & (EVR_FCF | EVR_ERRF))
			break;

		udelay(1);
	}

	if (i < len)
		dev_dbg(dev, "CCC[0x%02x]: only %u/%u bytes fed\n", id, i, len);

	evr = readl(priv->regs + I3C_EVR);

	if (evr & EVR_ERRF) {
		apb_i3c_report_error(priv, id);
		return -EIO;
	}
	if (!(evr & EVR_FCF)) {
		dev_err(dev, "CCC[0x%02x]: frame-complete timeout (EVR=0x%08x CFGR=0x%08x SR=0x%08x)\n",
			id, evr, readl(priv->regs + I3C_CFGR),
			readl(priv->regs + I3C_SR));
		return -ETIMEDOUT;
	}

	return 0;
}

/*
 * apb_i3c_read_bytes - read n bytes from the RX FIFO with bounded polling
 */
static int apb_i3c_read_bytes(struct apb_i3c_master *priv, u8 *buf, int n)
{
	unsigned int i, us;

	for (i = 0; i < n; i++) {
		for (us = 0; us < APB_I3C_POLL_US; us++) {
			if (readl(priv->regs + I3C_EVR) & EVR_RXFNEF)
				break;
			udelay(1);
		}
		if (us >= APB_I3C_POLL_US)
			return -ETIMEDOUT;
		buf[i] = readl(priv->regs + I3C_RDR);
	}
	return 0;
}

/*
 * apb_i3c_do_daa - ENTDAA dynamic address assignment
 *
 * Send a single ENTDAA broadcast CCC (0x07), collect each target's
 * PID/BCR/DCR and write back its assigned dynamic address (shifted left
 * by one per I3C encoding).  After the frame completes, call
 * i3c_master_add_i3c_dev_locked() for each target; it issues
 * GETPID/GETBCR/GETDCR and must not run inside the DAA frame.
 *
 * An empty bus (no target response) is treated as success with zero
 * targets; otherwise i3c_master_register() would fail.
 */
static int apb_i3c_do_daa(struct i3c_master_controller *master)
{
	struct apb_i3c_master *priv = to_apb_i3c(master);
	struct device *dev = master->dev.parent;
	u8 addrs[16];			/* DAA targets (independent of DEVR slots) */
	u8 info[16][8];			/* PID+BCR+DCR per target, printed after frame end */
	u8 buf[8];
	int naddr = 0;
	unsigned int us, i;
	unsigned int budget = APB_I3C_DAA_BUDGET_US;
	u8 last_addr = 0;
	u32 evr;
	int ret = 0, err = 0, addr;
	bool bus_err = false, timed_out = false;

	mutex_lock(&priv->xfer_lock);

	apb_i3c_xfer_reset(priv);
	writel(readl(priv->regs + I3C_CFGR) | CFGR_TSFSET, priv->regs + I3C_CFGR);

	ret = apb_i3c_wait_cf_empty(priv, APB_I3C_CF_WAIT_US);
	if (ret) {
		mutex_unlock(&priv->xfer_lock);
		dev_err(dev, "DAA: control FIFO not ready after TSFSET\n");
		return ret;
	}

	/* ENTDAA is broadcast CCC 0x07 with no payload */
	writel(CR_CCC(0x07) | CR_MTYPE(MTYPE_CCC) | CR_MEND,
	       priv->regs + I3C_CR);

	for (us = 0; us < budget; us++) {
		evr = readl(priv->regs + I3C_EVR);

		if (evr & EVR_ERRF) {
			bus_err = true;
			break;
		}
		if (evr & EVR_FCF)
			break;

		if (!(evr & EVR_RXFNEF) || naddr >= (int)ARRAY_SIZE(addrs)) {
			udelay(1);
			continue;
		}

		/* Each target returns 8 bytes: PID[5:0] + BCR + DCR */
		if (apb_i3c_read_bytes(priv, buf, 8)) {
			dev_err(dev, "DAA: RX timeout while reading PID\n");
			err = -ETIMEDOUT;
			break;
		}

		/*
		 * Start after the previous assigned address.  During the DAA frame
		 * the core has not yet marked addresses used (that happens in
		 * add_i3c_dev_locked() after the frame), so starting from 0 would
		 * assign the same dynamic address to multiple targets.
		 */
		addr = i3c_master_get_free_addr(master, last_addr + 1);
		if (addr < 0) {
			dev_err(dev, "DAA: no free dynamic address\n");
			err = addr;
			break;
		}
		last_addr = addr;

		/*
		 * Write the assigned dynamic address in bits [7:1].  Bit 0 is the
		 * address parity bit and is generated/ignored by this controller
		 * during DAA, so write 0.
		 */
		if (apb_i3c_wait_evr(priv, EVR_TXFEF, EVR_TXFEF,
				     APB_I3C_POLL_US)) {
			dev_err(dev, "DAA: TX not ready to send address\n");
			err = -ETIMEDOUT;
			break;
		}
		writel((u32)addr << 1, priv->regs + I3C_TDR);

		/*
		 * Avoid printing during the frame; store results and emit logs after
		 * the frame completes.
		 */
		memcpy(info[naddr], buf, sizeof(info[naddr]));
		addrs[naddr++] = addr;
	}

	if (us >= budget && !(readl(priv->regs + I3C_EVR) & (EVR_FCF | EVR_ERRF)))
		timed_out = true;

	mutex_unlock(&priv->xfer_lock);

	u32 ser = readl(priv->regs + I3C_SER);
	bool ce2 = (ser & SER_PERR) && FIELD_GET(SER_CODERR, ser) == CODERR_CE2;

	/* Fatal errors during the frame take precedence over add failures */
	if (err)
		return err;

	/* Frame complete: print results */
	for (i = 0; i < (unsigned int)naddr; i++)
		dev_info(dev,
			 "DAA: pid=0x%02x%02x%02x%02x%02x%02x bcr=0x%02x dcr=0x%02x -> addr=0x%02x\n",
			 info[i][0], info[i][1], info[i][2], info[i][3],
			 info[i][4], info[i][5], info[i][6], info[i][7],
			 addrs[i]);

	/*
	 * Only CE2 (broadcast address 0x7E not acknowledged) is the normal
	 * empty-bus response.  CE1, CE4 and other errors are real faults and
	 * must not be treated as an empty bus.
	 */
	if (!naddr && ce2) {
		dev_info(dev, "DAA: no device on bus (CE2)\n");
		return 0;
	}
	if (bus_err) {
		apb_i3c_report_error(priv, 0x07);
		return -EIO;
	}
	if (timed_out) {
		dev_err(dev, "DAA: no response within %uus (EVR=0x%08x)\n",
			budget, readl(priv->regs + I3C_EVR));
		return -ETIMEDOUT;
	}
	if (!naddr && ser) {
		apb_i3c_report_error(priv, 0x07);
		return -EIO;
	}

	/*
	 * Frame complete: issue GETPID/GETBCR/GETDCR to create devices.
	 */
	for (i = 0; i < (unsigned int)naddr; i++) {
		ret = i3c_master_add_i3c_dev_locked(master, addrs[i]);
		if (ret) {
			/*
			 * Do not abort: the device may already have been created
			 * through a DT node and SETDASA, so continue with the rest.
			 */
			dev_warn(dev, "DAA: add dev 0x%02x failed: %d (ignored, continuing)\n",
				 addrs[i], ret);
		}
	}

	return 0;
}

/**
 * apb_i3c_direct_ccc - issue a direct CCC using two messages
 * @priv: controller
 * @id: CCC code (bit 7 set for direct CCC)
 * @addr: target dynamic address
 * @rnw: true for read
 * @data: source buffer for write, receive buffer for read
 * @len: data length
 *
 * The hardware requires two messages linked by a repeated START:
 *   1. MTYPE=0110 (CCC), CCC[7]=1, DCNT=0, MEND=0 -> ends with Sr
 *   2. MTYPE=0011 (direct), ADD/RNW/DCNT, MEND=1 -> ends with P
 * The direct CCC payload (new address for SETDASA, event bits for ENEC,
 * GETPID data) belongs to the second message after the target address.
 */
static int apb_i3c_direct_ccc(struct apb_i3c_master *priv, u8 id, u8 addr,
			      bool rnw, u8 *data, u16 len)
{
	struct device *dev = priv->base.dev.parent;
	unsigned int tx, rx, us;
	unsigned int budget = APB_I3C_CCC_BUDGET_US;
	u32 evr;
	int ret;

	apb_i3c_xfer_reset(priv);
	writel(readl(priv->regs + I3C_CFGR) | CFGR_TSFSET, priv->regs + I3C_CFGR);

	/* First message: CCC code (no payload) */
	ret = apb_i3c_wait_cf_empty(priv, APB_I3C_CF_WAIT_US);
	if (ret) {
		dev_err(dev, "CCC[0x%02x]: seg1 control FIFO timeout (EVR=0x%08x)\n",
			id, readl(priv->regs + I3C_EVR));
		return ret;
	}

	/* MEND=0: this message ends with a repeated START */
	writel(CR_CCC(id | 0x80) | CR_DCNT(0) | CR_MTYPE(MTYPE_CCC),
	       priv->regs + I3C_CR);

	/* Second message: target address + data */
	ret = apb_i3c_wait_cf_empty(priv, APB_I3C_CF_WAIT_US);
	if (ret) {
		dev_err(dev, "CCC[0x%02x]: seg2 control FIFO timeout (EVR=0x%08x)\n",
			id, readl(priv->regs + I3C_EVR));
		return ret;
	}

	/*
	 * The payload of a direct write CCC follows the target address.  Putting it in
	 * the first message would make the target act before being addressed
	 * (for example SETDASA changes address before the second message,
	 * which would then NACK).  Prefill the TX FIFO because the frame starts
	 * when CR is written; feed any remaining bytes during the frame.
	 */
	tx = rnw ? 0 : apb_i3c_prefill_tx(priv, data, len, APB_I3C_TX_FIFO);

	writel(CR_ADD(addr) | (rnw ? CR_RNW : 0) | CR_DCNT(len) |
	       CR_MTYPE(MTYPE_DIRECT) | CR_MEND, priv->regs + I3C_CR);

	for (rx = 0, us = 0; us < budget; us++) {
		evr = readl(priv->regs + I3C_EVR);

		if (rnw) {
			if (rx < len && (evr & EVR_RXFNEF)) {
				data[rx++] = readl(priv->regs + I3C_RDR);
				continue;
			}
		} else if (tx < len && (evr & EVR_TXFEF)) {
			writel(data[tx++], priv->regs + I3C_TDR);
			continue;
		}

		if (evr & EVR_ERRF) {
			apb_i3c_report_error(priv, id);
			return -EIO;
		}
		if (evr & EVR_FCF)
			break;
		udelay(1);
	}
	if (us >= budget) {
		dev_err(dev, "CCC[0x%02x]: seg2 timeout (tx=%u rx=%u/%u EVR=0x%08x)\n",
			id, tx, rx, len, evr);
		return -ETIMEDOUT;
	}

	/* Collect bytes that land after FCF at the end of the frame */
	for (us = 0; rnw && rx < len && us < 64; us++) {
		if (!(readl(priv->regs + I3C_EVR) & EVR_RXFNEF))
			break;
		data[rx++] = readl(priv->regs + I3C_RDR);
	}

	if (rnw && rx < len) {
		dev_warn(dev, "CCC[0x%02x]: short read %u/%u\n", id, rx, len);
		return -EIO;
	}

	return 0;
}

static int apb_i3c_send_ccc_cmd(struct i3c_master_controller *master,
				struct i3c_ccc_cmd *cmd)
{
	struct apb_i3c_master *priv = to_apb_i3c(master);
	struct i3c_ccc_cmd_dest *dest;
	u32 ser;
	int ret;

	if (cmd->ndests != 1)
		return -EOPNOTSUPP;

	dest = &cmd->dests[0];

	/*
	 * Normal transfers are not serialized by the core; read SER under the
	 * driver lock because concurrent transfers can overwrite it.
	 */
	mutex_lock(&priv->xfer_lock);
	if (dest->addr != I3C_BROADCAST_ADDR)
		ret = apb_i3c_direct_ccc(priv, cmd->id, dest->addr, cmd->rnw,
					 dest->payload.data, dest->payload.len);
	else
		ret = apb_i3c_broadcast_ccc(priv, cmd->id, dest->payload.data,
					    dest->payload.len);
	ser = readl(priv->regs + I3C_SER);
	mutex_unlock(&priv->xfer_lock);

	if (ret) {
		/*
		 * Translate controller errors to I3C protocol errors:
		 *   CE2: broadcast address 0x7E not acknowledged; normal on an empty
		 *        bus and tolerated by the core during RSTDAA/DISEC as
		 *        I3C_ERROR_M2.
		 *   ANACK: target address not acknowledged -> M1.
		 */
		if ((ser & SER_PERR) &&
		    FIELD_GET(SER_CODERR, ser) == CODERR_CE2)
			cmd->err = I3C_ERROR_M2;
		else if (ser & SER_ANACK)
			cmd->err = I3C_ERROR_M1;
		else
			cmd->err = I3C_ERROR_UNKNOWN;
	}

	if (ret && cmd->err == I3C_ERROR_M2)
		dev_dbg(master->dev.parent,
			"CCC[0x%02x] %s addr=0x%02x rnw=%u len=%u no target (M2, SER=0x%08x)\n",
			cmd->id, dest->addr == I3C_BROADCAST_ADDR ? "bcast" : "direct",
			dest->addr, cmd->rnw, dest->payload.len, ser);
	else if (ret)
		dev_err(master->dev.parent,
			"CCC[0x%02x] %s addr=0x%02x rnw=%u len=%u FAILED (err=%d SER=0x%08x)\n",
			cmd->id, dest->addr == I3C_BROADCAST_ADDR ? "bcast" : "direct",
			dest->addr, cmd->rnw, dest->payload.len,
			cmd->err, ser);
	else
		dev_dbg(master->dev.parent,
			"CCC[0x%02x] %s addr=0x%02x rnw=%u len=%u ok\n",
			cmd->id, dest->addr == I3C_BROADCAST_ADDR ? "bcast" : "direct",
			dest->addr, cmd->rnw, dest->payload.len);

	return ret;
}

/*
 * HDR mode (ENTHDR 0x20-0x2F and HDR exit sequence) is not supported by
 * this controller; all other CCCs are handled by send_ccc_cmd.
 */
static bool apb_i3c_supports_ccc_cmd(struct i3c_master_controller *master,
				     const struct i3c_ccc_cmd *cmd)
{
	u8 id = cmd->id & ~I3C_CCC_DIRECT;

	return !(id >= 0x20 && id <= 0x2f);
}

/* ------------------------------------------------------------------ */
/* Multi-message transfers (shared by priv_xfers and i2c_xfers) */
/* ------------------------------------------------------------------ */

struct apb_i3c_msg {
	u32		cr;
	const u8	*tx;
	u16		txlen;
	u8		*rx;
	u16		rxlen;
	bool		final;		/* last message: MEND=1, ends with STOP */
};

/**
 * apb_i3c_stream_tx - push write data into the TX FIFO across messages
 * @priv: controller
 * @msg: message array
 * @n: number of messages
 * @idx: write stream cursor (message index, preserved across calls)
 * @off: write stream cursor (offset within current message)
 *
 * TX FIFO is a byte stream; each message's DCNT tells how many bytes the
 * hardware consumes, so data can be prefilled across messages.  Use TXFF
 * (FIFO full) to check space; TXFNFF is a request handshake that is 0
 * while idle and cannot be used as a level indicator.
 *
 * Returns the number of bytes written.
 */
static unsigned int apb_i3c_stream_tx(struct apb_i3c_master *priv,
				      struct apb_i3c_msg *msg, int n,
				      int *idx, unsigned int *off)
{
	unsigned int written = 0;

	while (!(readl(priv->regs + I3C_EVR) & EVR_TXFF)) {
		while (*idx < n &&
		       (!msg[*idx].tx || *off >= msg[*idx].txlen)) {
			(*idx)++;
			*off = 0;
		}
		if (*idx >= n)
			break;
		writel(msg[*idx].tx[(*off)++], priv->regs + I3C_TDR);
		written++;
	}

	return written;
}

/*
 * apb_i3c_run_msgs - issue N messages chained with repeated START
 *
 * Timing constraints:
 *   - The first control word is written after prefilling data.
 *   - Subsequent control words must be queued in the C-FIFO while the
 *     current message is still in progress, otherwise the hardware raises
 *     C-FIFO underrun (SER.covr) at the Sr boundary.
 *   - Write data is fed continuously across messages up to TXFF (full).
 *
 * The last message has MEND=1, ends with STOP, and is completed on FCF.
 */
static int apb_i3c_run_msgs(struct apb_i3c_master *priv,
			    struct apb_i3c_msg *msg, int n)
{
	struct device *dev = priv->base.dev.parent;
	unsigned int rx, us;
	unsigned int budget = APB_I3C_MSG_BUDGET_US;
	int ti = 0;			/* TX stream: message index */
	unsigned int toff = 0;		/* TX stream: offset in message */
	int next = 1;			/* next control word to issue */
	u32 evr = 0;
	int i;

	apb_i3c_xfer_reset(priv);
	writel(readl(priv->regs + I3C_CFGR) | CFGR_TSFSET, priv->regs + I3C_CFGR);

	if (apb_i3c_wait_cf_empty(priv, APB_I3C_CF_WAIT_US)) {
		dev_err(dev, "msg 0: control FIFO not ready (EVR=0x%08x)\n",
			readl(priv->regs + I3C_EVR));
		return -ETIMEDOUT;
	}

	/* The frame starts when CR is written, so prefill first */
	apb_i3c_stream_tx(priv, msg, n, &ti, &toff);
	writel(msg[0].cr, priv->regs + I3C_CR);

	for (i = 0; i < n; i++) {
		rx = 0;
		for (us = 0; us < budget; us++) {
			bool did = false, data_done;

			evr = readl(priv->regs + I3C_EVR);

			if (evr & EVR_ERRF) {
				unsigned int txd = (ti > i) ? msg[i].txlen :
						   (ti == i) ? toff : 0;

				dev_err(dev,
					"msg %d: ERRF (tx=%u/%u rx=%u/%u EVR=0x%08x CR=0x%08x)\n",
					i, txd, msg[i].txlen, rx, msg[i].rxlen,
					evr, msg[i].cr);
				apb_i3c_report_error(priv,
						     (u8)(msg[i].cr >> 16));
				return -EIO;
			}

			/* Queue the next control word when the C-FIFO is empty */
			if (next < n && (evr & EVR_CFEF)) {
				apb_i3c_stream_tx(priv, msg, n, &ti, &toff);
				writel(msg[next].cr, priv->regs + I3C_CR);
				next++;
				did = true;
			}

			/*
			 * Keep feeding write data across messages.  stream_tx() limits
			 * by TXFF, so data can be added before the FIFO drains
			 * completely, avoiding TX underrun at high clock rates.
			 */
			did |= apb_i3c_stream_tx(priv, msg, n,
						 &ti, &toff) > 0;

			/* Receive current message */
			if (msg[i].rx && rx < msg[i].rxlen &&
			    (evr & EVR_RXFNEF)) {
				msg[i].rx[rx++] = readl(priv->regs + I3C_RDR);
				did = true;
			}

			if (msg[i].rx)
				data_done = rx >= msg[i].rxlen;
			else
				data_done = ti > i ||
					    (ti == i && toff >= msg[i].txlen);

			if (data_done) {
				if (msg[i].final) {
					if (evr & EVR_FCF)
						break;
				} else if (next > i) {
					/* Next control word queued: this message ends at Sr */
					break;
				}
			}

			/* Target ended read early: FCF asserted before all bytes received */
			if ((evr & EVR_FCF) && msg[i].final && msg[i].rx &&
			    rx < msg[i].rxlen) {
				dev_err(dev, "msg %d: short read %u/%u\n",
					i, rx, msg[i].rxlen);
				return -EIO;
			}

			if (!did)
				udelay(1);
		}

		if (us >= budget) {
			unsigned int txd = (ti > i) ? msg[i].txlen :
					   (ti == i) ? toff : 0;

			dev_err(dev,
				"msg %d: timeout (tx=%u/%u rx=%u/%u EVR=0x%08x SR=0x%08x)\n",
				i, txd, msg[i].txlen, rx, msg[i].rxlen, evr,
				readl(priv->regs + I3C_SR));
			return -ETIMEDOUT;
		}
	}

	if (apb_i3c_wait_evr(priv, EVR_FCF, EVR_FCF, APB_I3C_POLL_US * 5)) {
		evr = readl(priv->regs + I3C_EVR);
		if (evr & EVR_ERRF) {
			apb_i3c_report_error(priv, (u8)(msg[n - 1].cr >> 16));
			return -EIO;
		}
		dev_err(dev, "frame-complete timeout (EVR=0x%08x SR=0x%08x)\n",
			evr, readl(priv->regs + I3C_SR));
		return -ETIMEDOUT;
	}

	return 0;
}

static int apb_i3c_priv_xfers(struct i3c_dev_desc *dev,
			      struct i3c_priv_xfer *xfers, int nxfers)
{
	struct apb_i3c_master *priv = to_apb_i3c(i3c_dev_get_master(dev));
	struct apb_i3c_msg *msg;
	u32 ser;
	int i, ret;

	if (!nxfers)
		return 0;

	msg = kcalloc(nxfers, sizeof(*msg), GFP_KERNEL);
	if (!msg)
		return -ENOMEM;

	for (i = 0; i < nxfers; i++) {
		bool last = (i == nxfers - 1);

		msg[i].cr = CR_ADD(dev->info.dyn_addr) |
			    (xfers[i].rnw ? CR_RNW : 0) |
			    CR_DCNT(xfers[i].len) |
			    CR_MTYPE(MTYPE_PRIVATE) |
			    (last ? CR_MEND : 0);
		if (xfers[i].rnw) {
			msg[i].rx = xfers[i].data.in;
			msg[i].rxlen = xfers[i].len;
		} else {
			msg[i].tx = xfers[i].data.out;
			msg[i].txlen = xfers[i].len;
		}
		msg[i].final = last;
	}

	mutex_lock(&priv->xfer_lock);
	ret = apb_i3c_run_msgs(priv, msg, nxfers);
	ser = readl(priv->regs + I3C_SER);	/* read under lock */
	mutex_unlock(&priv->xfer_lock);
	/* Do not log success per transfer; failures include CR */
	if (ret)
		dev_err(priv->base.dev.parent,
			"priv_xfers addr=0x%02x n=%d ret=%d SER=0x%08x cr0=0x%08x\n",
			dev->info.dyn_addr, nxfers, ret, ser, msg[0].cr);
	else
		dev_dbg(priv->base.dev.parent, "priv_xfers addr=0x%02x n=%d ok\n",
			dev->info.dyn_addr, nxfers);
	kfree(msg);

	return ret;
}

static int apb_i3c_i2c_xfers(struct i2c_dev_desc *dev,
			     struct i2c_msg *msgs, int nmsgs)
{
	struct apb_i3c_master *priv = to_apb_i3c(i2c_dev_get_master(dev));
	struct apb_i3c_msg *msg;
	u32 ser;
	int i, ret;

	if (!nmsgs)
		return 0;

	/* This controller only supports 7-bit addresses and normal START semantics */
	if (dev->addr > 0x7f)
		return -EOPNOTSUPP;
	for (i = 0; i < nmsgs; i++) {
		if (msgs[i].flags & (I2C_M_TEN | I2C_M_NOSTART |
				     I2C_M_RECV_LEN))
			return -EOPNOTSUPP;
	}

	msg = kcalloc(nmsgs, sizeof(*msg), GFP_KERNEL);
	if (!msg)
		return -ENOMEM;

	for (i = 0; i < nmsgs; i++) {
		bool rd = !!(msgs[i].flags & I2C_M_RD);
		bool last = (i == nmsgs - 1);

		msg[i].cr = CR_ADD(dev->addr) |
			    (rd ? CR_RNW : 0) |
			    CR_DCNT(msgs[i].len) |
			    CR_MTYPE(MTYPE_LEGACY_I2C) |
			    (last ? CR_MEND : 0);
		if (rd) {
			msg[i].rx = msgs[i].buf;
			msg[i].rxlen = msgs[i].len;
		} else {
			msg[i].tx = msgs[i].buf;
			msg[i].txlen = msgs[i].len;
		}
		msg[i].final = last;
	}

	mutex_lock(&priv->xfer_lock);
	ret = apb_i3c_run_msgs(priv, msg, nmsgs);
	ser = readl(priv->regs + I3C_SER);
	mutex_unlock(&priv->xfer_lock);
	if (ret)
		dev_err(priv->base.dev.parent,
			"i2c_xfers addr=0x%02x n=%d ret=%d SER=0x%08x\n",
			dev->addr, nmsgs, ret, ser);
	else
		dev_dbg(priv->base.dev.parent, "i2c_xfers addr=0x%02x n=%d ok\n",
			dev->addr, nmsgs);
	kfree(msg);

	return ret;
}

/* ------------------------------------------------------------------ */
/* IBI (target-initiated interrupt) */
/* ------------------------------------------------------------------ */

struct apb_i3c_devdata {
	struct i3c_generic_ibi_pool	*ibi_pool;
	int				ibi_slot;	/* M_DEVR index */
	u32				max_payload_len;	/* client requested payload limit */
	bool				enabled;
};

/* Caller must hold priv->ibi_lock */
static bool apb_i3c_any_ibi_enabled(struct apb_i3c_master *priv)
{
	int i;

	for (i = 0; i < APB_I3C_MAX_DEVS; i++) {
		struct apb_i3c_devdata *dd;

		if (!priv->ibi_devs[i])
			continue;
		dd = i3c_dev_get_master_data(priv->ibi_devs[i]);
		if (dd && dd->enabled)
			return true;
	}
	return false;
}

static int apb_i3c_request_ibi(struct i3c_dev_desc *dev,
			       const struct i3c_ibi_setup *req)
{
	struct apb_i3c_master *priv = to_apb_i3c(i3c_dev_get_master(dev));
	struct apb_i3c_devdata *dd;
	unsigned long flags;
	int i;

	/*
	 * Without an IRQ line, IBIF cannot be cleared and remains asserted;
	 * reject IBI explicitly so device drivers do not assume it is usable.
	 */
	if (!priv->irq)
		return -EOPNOTSUPP;

	dd = kzalloc(sizeof(*dd), GFP_KERNEL);
	if (!dd)
		return -ENOMEM;

	dd->ibi_pool = i3c_generic_ibi_alloc_pool(dev, req);
	if (IS_ERR(dd->ibi_pool)) {
		kfree(dd);
		return PTR_ERR(dd->ibi_pool);
	}
	dd->max_payload_len = req->max_payload_len;

	/*
	 * Attach master_data before publishing to the global table so the IRQ
	 * handler always sees valid devdata once it finds dev.
	 */
	i3c_dev_set_master_data(dev, dd);

	spin_lock_irqsave(&priv->ibi_lock, flags);
	for (i = 0; i < APB_I3C_MAX_DEVS; i++) {
		if (!priv->ibi_devs[i]) {
			priv->ibi_devs[i] = dev;
			dd->ibi_slot = i;
			break;
		}
	}
	spin_unlock_irqrestore(&priv->ibi_lock, flags);

	if (i == APB_I3C_MAX_DEVS) {
		i3c_dev_set_master_data(dev, NULL);
		i3c_generic_ibi_free_pool(dd->ibi_pool);
		kfree(dd);
		return -ENOSPC;
	}

	return 0;
}

static void apb_i3c_free_ibi(struct i3c_dev_desc *dev)
{
	struct apb_i3c_master *priv = to_apb_i3c(i3c_dev_get_master(dev));
	struct apb_i3c_devdata *dd = i3c_dev_get_master_data(dev);
	unsigned long flags;

	if (!dd)
		return;

	spin_lock_irqsave(&priv->ibi_lock, flags);
	dd->enabled = false;
	if (dd->ibi_slot >= 0 && dd->ibi_slot < APB_I3C_MAX_DEVS)
		priv->ibi_devs[dd->ibi_slot] = NULL;
	spin_unlock_irqrestore(&priv->ibi_lock, flags);

	i3c_generic_ibi_free_pool(dd->ibi_pool);
	i3c_dev_set_master_data(dev, NULL);
	kfree(dd);
}

static int apb_i3c_enable_ibi(struct i3c_dev_desc *dev)
{
	struct i3c_master_controller *master = i3c_dev_get_master(dev);
	struct apb_i3c_master *priv = to_apb_i3c(master);
	struct apb_i3c_devdata *dd = i3c_dev_get_master_data(dev);
	unsigned long flags;
	u32 ier;
	int ret;

	if (!dd)
		return -EINVAL;

	/* Register the device slot: address and IBI ACK, then enable SIR */
	writel(DEVRX_DADDR(dev->info.dyn_addr) | DEVRX_IBIACK | DEVRX_IBI_EN,
	       priv->regs + I3C_DEVRX(dd->ibi_slot));

	/* Enable controller IBI interrupt (M_IER matches M_EVR bits) */
	spin_lock_irqsave(&priv->ibi_lock, flags);
	ier = readl(priv->regs + I3C_IER);
	writel(ier | IER_IBIF, priv->regs + I3C_IER);
	dd->enabled = true;
	spin_unlock_irqrestore(&priv->ibi_lock, flags);

	ret = i3c_master_enec_locked(master, dev->info.dyn_addr,
				     I3C_CCC_EVENT_SIR);
	if (ret) {
		spin_lock_irqsave(&priv->ibi_lock, flags);
		dd->enabled = false;
		if (!apb_i3c_any_ibi_enabled(priv)) {
			ier = readl(priv->regs + I3C_IER);
			writel(ier & ~IER_IBIF, priv->regs + I3C_IER);
		}
		spin_unlock_irqrestore(&priv->ibi_lock, flags);
		writel(0, priv->regs + I3C_DEVRX(dd->ibi_slot));
	}

	return ret;
}

static int apb_i3c_disable_ibi(struct i3c_dev_desc *dev)
{
	struct i3c_master_controller *master = i3c_dev_get_master(dev);
	struct apb_i3c_master *priv = to_apb_i3c(master);
	struct apb_i3c_devdata *dd = i3c_dev_get_master_data(dev);
	unsigned long flags;
	u32 ier;
	int ret;

	if (!dd)
		return -EINVAL;

	/* Disable target SIR first (DISEC), then local hardware */
	ret = i3c_master_disec_locked(master, dev->info.dyn_addr,
				      I3C_CCC_EVENT_SIR);
	if (ret)
		dev_warn(master->dev.parent,
			 "DISEC(SIR) failed: %d, local IBI still disabled\n",
			 ret);

	/*
	 * Once ibiack has been enabled, hardware sets DEVRx.dis (bit 31) and
	 * may keep the slot locked until controller reset; clear it here anyway.
	 * This callback must return 0: the core only clears ibi->enabled on
	 * success, and the free_ibi path would warn otherwise.
	 */
	writel(0, priv->regs + I3C_DEVRX(dd->ibi_slot));

	/* Disable global IBIF only when this was the last enabled IBI */
	spin_lock_irqsave(&priv->ibi_lock, flags);
	dd->enabled = false;
	if (!apb_i3c_any_ibi_enabled(priv)) {
		ier = readl(priv->regs + I3C_IER);
		writel(ier & ~IER_IBIF, priv->regs + I3C_IER);
	}
	spin_unlock_irqrestore(&priv->ibi_lock, flags);

	return 0;
}

static void apb_i3c_recycle_ibi_slot(struct i3c_dev_desc *dev,
				     struct i3c_ibi_slot *slot)
{
	struct apb_i3c_devdata *dd = i3c_dev_get_master_data(dev);

	if (dd)
		i3c_generic_ibi_recycle_slot(dd->ibi_pool, slot);
}

static irqreturn_t apb_i3c_irq(int irq, void *data)
{
	struct apb_i3c_master *priv = data;
	struct i3c_ibi_slot *slot;
	struct apb_i3c_devdata *dd;
	struct i3c_dev_desc *dev = NULL;
	unsigned long flags;
	u32 evr, rmr, ibi;
	unsigned int cnt;
	u8 addr;
	int i;

	evr = readl(priv->regs + I3C_EVR);
	if (!(evr & INTR_IBI))
		return IRQ_NONE;

	/* Clear status first to avoid re-entering on the same IBI */
	writel(INTR_IBI, priv->regs + I3C_CEVR);

	rmr = readl(priv->regs + I3C_RMR);
	addr = RMR_RADD(rmr);
	cnt = RMR_IBIRDCNT(rmr);
	ibi = readl(priv->regs + I3C_IBIDR);

	/*
	 * Lookup, devdata, slot and delivery must happen in one critical section:
	 * free_ibi() clears the table entry and enabled flag under the same lock,
	 * and the spinlock orders teardown after any in-flight handler.
	 */
	spin_lock_irqsave(&priv->ibi_lock, flags);

	for (i = 0; i < APB_I3C_MAX_DEVS; i++) {
		if (priv->ibi_devs[i] &&
		    priv->ibi_devs[i]->info.dyn_addr == addr) {
			dev = priv->ibi_devs[i];
			break;
		}
	}
	if (!dev)
		goto out_unlock;

	dd = i3c_dev_get_master_data(dev);
	if (!dd)
		goto out_unlock;

	slot = i3c_generic_ibi_get_free_slot(dd->ibi_pool);
	if (!slot)
		goto out_unlock;

	/*
	 * Client payload length may be smaller than the hardware limit;
	 * max_payload_len == 0 means no payload buffer (slot->data == NULL).
	 */
	if (cnt > APB_I3C_IBI_MAX_PAYLOAD)
		cnt = APB_I3C_IBI_MAX_PAYLOAD;
	if (cnt > dd->max_payload_len)
		cnt = dd->max_payload_len;
	if (cnt && slot->data) {
		/* Little-endian: RIBIDATA[7:0] is the first byte (MDB) */
		memcpy(slot->data, &ibi, cnt);
		slot->len = cnt;
	} else {
		slot->len = 0;
	}
	i3c_master_queue_ibi(dev, slot);

out_unlock:
	spin_unlock_irqrestore(&priv->ibi_lock, flags);
	return IRQ_HANDLED;
}

static const struct i3c_master_controller_ops apb_i3c_master_ops = {
	.bus_init	= apb_i3c_bus_init,
	.bus_cleanup	= apb_i3c_bus_cleanup,
	.do_daa		= apb_i3c_do_daa,
	.supports_ccc_cmd = apb_i3c_supports_ccc_cmd,
	.send_ccc_cmd	= apb_i3c_send_ccc_cmd,
	.set_speed	= apb_i3c_set_speed,
	.priv_xfers	= apb_i3c_priv_xfers,
	.i2c_xfers	= apb_i3c_i2c_xfers,
	.request_ibi	= apb_i3c_request_ibi,
	.free_ibi	= apb_i3c_free_ibi,
	.enable_ibi	= apb_i3c_enable_ibi,
	.disable_ibi	= apb_i3c_disable_ibi,
	.recycle_ibi_slot = apb_i3c_recycle_ibi_slot,
};

/* ------------------------------------------------------------------ */
/* platform driver */
/* ------------------------------------------------------------------ */

static int apb_i3c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apb_i3c_master *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	mutex_init(&priv->xfer_lock);
	spin_lock_init(&priv->ibi_lock);

	priv->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->regs))
		return dev_err_probe(dev, PTR_ERR(priv->regs),
				     "failed to map registers\n");

	/* Resolve core clock; non-fatal if unavailable, with fallback below */
	priv->clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to get/enable clock\n");

	/*
	 * Clock rate resolution order:
	 *   1. DT "clock-frequency" override
	 *   2. clk framework clk_get_rate()
	 *   3. module parameter clock_rate_mhz fallback
	 */
	if (!device_property_read_u32(dev, "clock-frequency", &priv->clk_hz)) {
		if (!priv->clk_hz)
			return dev_err_probe(dev, -EINVAL,
					     "invalid clock-frequency\n");
		dev_info(dev, "clock from DT clock-frequency = %u Hz\n",
			 priv->clk_hz);
	} else if (priv->clk && clk_get_rate(priv->clk)) {
		priv->clk_hz = (u32)clk_get_rate(priv->clk);
		dev_info(dev, "clock from clk framework = %u Hz\n", priv->clk_hz);
	} else if (clock_rate_mhz) {
		u64 hz = (u64)clock_rate_mhz * 1000000;

		if (hz > UINT_MAX)
			return dev_err_probe(dev, -EINVAL,
					     "clock_rate_mhz out of range\n");
		priv->clk_hz = hz;
		dev_info(dev, "clock from module param = %u Hz\n", priv->clk_hz);
	} else {
		return dev_err_probe(dev, -EINVAL,
				     "no clock: add 'clocks' or 'clock-frequency' to DT\n");
	}

	/* IBI uses an optional interrupt; continue without it if absent */
	priv->irq = platform_get_irq_optional(pdev, 0);
	if (priv->irq == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (priv->irq < 0) {
		dev_info(dev, "no IRQ described, continuing without one\n");
		priv->irq = 0;
	} else {
		ret = devm_request_irq(dev, priv->irq, apb_i3c_irq, 0,
				       dev_name(dev), priv);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request IRQ %d\n", priv->irq);
	}

	platform_set_drvdata(pdev, priv);

	ret = i3c_master_register(&priv->base, dev, &apb_i3c_master_ops, false);
	if (ret)
		return dev_err_probe(dev, ret, "i3c_master_register failed\n");

	dev_info(dev, "registered as i3c master (irq=%d)\n", priv->irq);

	return 0;
}

static void apb_i3c_remove(struct platform_device *pdev)
{
	struct apb_i3c_master *priv = platform_get_drvdata(pdev);

	i3c_master_unregister(&priv->base);

	/*
	 * Remaining resources (regs, clk, memory) are devm-managed; no manual
	 * cleanup is required.
	 */
}

static const struct of_device_id apb_i3c_of_match[] = {
	/* LS2010 SoC node */
	{ .compatible = "linkedsemi,i3c" },
	/* Older-DTB compatible string */
	{ .compatible = "linkedsemi,apb-i3c" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, apb_i3c_of_match);

static struct platform_driver apb_i3c_driver = {
	.probe		= apb_i3c_probe,
	.remove		= apb_i3c_remove,
	.driver		= {
		.name		= DRV_NAME,
		.of_match_table	= apb_i3c_of_match,
	},
};
module_platform_driver(apb_i3c_driver);

MODULE_AUTHOR("sdarling");
MODULE_DESCRIPTION("Linkedsemi I3C master driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:" DRV_NAME);
