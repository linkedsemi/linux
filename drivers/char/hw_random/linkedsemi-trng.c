// SPDX-License-Identifier: GPL-2.0
/*
 * Linkedsemi LS2010 true random number generator driver.
 *
 * The TRNG returns 128 bits of random data per GEN_RANDOM command. The
 * internal state must be advanced every 2^19 generated bits. Command
 * completion is interrupt-driven when an interrupt is described in DT,
 * otherwise ISTAT.DONE is polled.
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/container_of.h>
#include <linux/hw_random.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/string.h>

#define DRV_NAME		"linkedsemi-trng"

/* Register offsets */
#define LS_TRNG_CTRL		0x00
#define LS_TRNG_SMODE		0x08
#define LS_TRNG_STAT		0x0c
#define LS_TRNG_IE		0x10
#define LS_TRNG_ISTAT		0x14
#define LS_TRNG_ALARMS		0x18
#define LS_TRNG_RAND		0x24

/* CTRL commands */
#define LS_TRNG_CMD_GEN_NOISE		0x1
#define LS_TRNG_CMD_CREATE_STATE	0x3
#define LS_TRNG_CMD_GEN_RANDOM		0x6
#define LS_TRNG_CMD_ADVANCE_STATE	0x7
#define LS_TRNG_CMD_ZEROIZE		0xf

#define LS_TRNG_SMODE_NONCE	BIT(0)

#define LS_TRNG_IE_GLBL		BIT(31)
#define LS_TRNG_IE_DONE		BIT(4)

#define LS_TRNG_STAT_BUSY	BIT(31)
#define LS_TRNG_ISTAT_ZEROIZE	BIT(0)
#define LS_TRNG_ISTAT_DONE	BIT(4)
#define LS_TRNG_ISTAT_ALL	GENMASK(4, 0)
/* Databook §4.1.7: write 1 to ILLEGAL_CMD_SEQ[4] and 4'b1111 to FAILED_TEST_ID[3:0]. */
#define LS_TRNG_ALARMS_CLEAR	GENMASK(4, 0)

#define LS_TRNG_BITS_PER_CMD	128
#define LS_TRNG_BYTES_PER_CMD	(LS_TRNG_BITS_PER_CMD / 8)
#define LS_TRNG_RAND_WORDS	(LS_TRNG_BYTES_PER_CMD / sizeof(u32))
#define LS_TRNG_MAX_BITS_PER_REQUEST	BIT(19)

#define LS_TRNG_TIMEOUT_US	1000000
#define LS_TRNG_POLL_US		10
#define LS_TRNG_QUALITY		900

struct ls_trng {
	struct device		*dev;
	struct hwrng		rng;
	void __iomem		*base;
	struct completion	cmd_done;
	u32			req_bits;
	int			irq;
	bool			use_irq;
};

static irqreturn_t ls_trng_irq(int irq, void *data)
{
	struct ls_trng *trng = data;
	u32 istat;

	istat = readl(trng->base + LS_TRNG_ISTAT);
	if (!(istat & LS_TRNG_ISTAT_DONE)) {
		return IRQ_NONE;
	}

	writel(LS_TRNG_ISTAT_DONE, trng->base + LS_TRNG_ISTAT);
	complete(&trng->cmd_done);

	return IRQ_HANDLED;
}

static int ls_trng_recover(struct ls_trng *trng)
{
	u32 val;

	disable_irq_nosync(trng->irq);
	writel(0, trng->base + LS_TRNG_IE);
	synchronize_irq(trng->irq);

	if (readl_poll_timeout(trng->base + LS_TRNG_STAT, val, !(val & LS_TRNG_STAT_BUSY), LS_TRNG_POLL_US, LS_TRNG_TIMEOUT_US)) {
		trng->use_irq = false;
		enable_irq(trng->irq);
		return -EIO;
	}

	writel(LS_TRNG_ISTAT_DONE, trng->base + LS_TRNG_ISTAT);
	writel(LS_TRNG_IE_GLBL | LS_TRNG_IE_DONE, trng->base + LS_TRNG_IE);
	enable_irq(trng->irq);

	return 0;
}

static int ls_trng_command(struct ls_trng *trng, u32 cmd)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(trng->base + LS_TRNG_STAT, val, !(val & LS_TRNG_STAT_BUSY), LS_TRNG_POLL_US, LS_TRNG_TIMEOUT_US);
	if (ret) {
		return ret;
	}

	writel(LS_TRNG_ISTAT_DONE, trng->base + LS_TRNG_ISTAT);

	if (!trng->use_irq) {
		writel(cmd, trng->base + LS_TRNG_CTRL);

		ret = readl_poll_timeout(trng->base + LS_TRNG_ISTAT, val, val & LS_TRNG_ISTAT_DONE, LS_TRNG_POLL_US, LS_TRNG_TIMEOUT_US);
		if (ret) {
			u32 alarms = readl(trng->base + LS_TRNG_ALARMS);

			if (alarms)
				dev_err(trng->dev, "cmd 0x%x failed, ALARMS=0x%x\n", cmd, alarms);
			return ret;
		}

		writel(LS_TRNG_ISTAT_DONE, trng->base + LS_TRNG_ISTAT);
		return 0;
	}

	reinit_completion(&trng->cmd_done);
	writel(cmd, trng->base + LS_TRNG_CTRL);

	if (!wait_for_completion_timeout(&trng->cmd_done, usecs_to_jiffies(LS_TRNG_TIMEOUT_US))) {
		u32 alarms = readl(trng->base + LS_TRNG_ALARMS);

		if (alarms)
			dev_err(trng->dev, "cmd 0x%x timed out, ALARMS=0x%x\n", cmd, alarms);
		ret = ls_trng_recover(trng);
		return ret ? ret : -ETIMEDOUT;
	}

	return 0;
}

static int ls_trng_generate_block(struct ls_trng *trng, u32 rand[LS_TRNG_RAND_WORDS])
{
	int i, ret;

	if (trng->req_bits + LS_TRNG_BITS_PER_CMD > LS_TRNG_MAX_BITS_PER_REQUEST) {
		ret = ls_trng_command(trng, LS_TRNG_CMD_ADVANCE_STATE);
		if (ret) {
			return ret;
		}
		trng->req_bits = 0;
	}

	ret = ls_trng_command(trng, LS_TRNG_CMD_GEN_RANDOM);
	if (ret) {
		return ret;
	}

	for (i = 0; i < LS_TRNG_RAND_WORDS; i++) {
		rand[i] = readl(trng->base + LS_TRNG_RAND + 4 * i);
	}
	trng->req_bits += LS_TRNG_BITS_PER_CMD;

	return 0;
}

/*
 * req_bits only enforces the 2^19-bit limit per generate request. The
 * NIST SP800-90A reseed interval (2^48 requests) is not tracked; it is
 * far beyond any realistic number of hwrng reads.
 */
static int ls_trng_read(struct hwrng *rng, void *data, size_t max, bool wait)
{
	struct ls_trng *trng = container_of(rng, struct ls_trng, rng);
	u8 *buf = data;
	size_t done = 0;
	int ret = 0;

	/* No free-running ready sample; let the core report -EAGAIN. */
	if (!wait) {
		return 0;
	}

	while (done < max) {
		u32 rand[LS_TRNG_RAND_WORDS];
		size_t chunk;

		ret = ls_trng_generate_block(trng, rand);
		if (ret) {
			break;
		}

		chunk = min_t(size_t, max - done, sizeof(rand));
		memcpy(buf + done, rand, chunk);
		done += chunk;
	}

	if (done) {
		return done;
	}

	return ret ? ret : -EIO;
}

static int ls_trng_reset_state(struct ls_trng *trng)
{
	u32 val, alarms, smode;
	int ret;

	/* Mask interrupts during probe-time polling setup. */
	writel(0, trng->base + LS_TRNG_IE);

	ret = readl_poll_timeout(trng->base + LS_TRNG_STAT, val,
				 !(val & LS_TRNG_STAT_BUSY),
				 LS_TRNG_POLL_US, LS_TRNG_TIMEOUT_US);
	if (ret)
		return ret;

	/*
	 * Clear any latched hardware alarms before issuing commands.
	 * Per DWC TRNG 2.00a Databook §4.1.7, clearing requires writing 1 to
	 * ILLEGAL_CMD_SEQ and 4'b1111 to FAILED_TEST_ID (0x1f); writing any
	 * other value to FAILED_TEST_ID has no effect. Clearing ISTAT.ALARMS
	 * also deasserts O_alarm (§4.1.6).
	 */
	alarms = readl(trng->base + LS_TRNG_ALARMS);
	if (alarms) {
		dev_warn(trng->dev, "clearing stale TRNG alarms: 0x%x\n", alarms);
		writel(LS_TRNG_ALARMS_CLEAR, trng->base + LS_TRNG_ALARMS);
	}
	writel(LS_TRNG_ISTAT_ALL, trng->base + LS_TRNG_ISTAT);

	/*
	 * Ensure internal noise seeding (non-nonce mode) while idle (§4.1.3).
	 * Changing SMODE.NONCE triggers an automatic zeroize, so re-poll BUSY.
	 */
	smode = readl(trng->base + LS_TRNG_SMODE);
	if (smode & LS_TRNG_SMODE_NONCE) {
		writel(smode & ~LS_TRNG_SMODE_NONCE, trng->base + LS_TRNG_SMODE);
		ret = readl_poll_timeout(trng->base + LS_TRNG_STAT, val,
					 !(val & LS_TRNG_STAT_BUSY),
					 LS_TRNG_POLL_US, LS_TRNG_TIMEOUT_US);
		if (ret)
			return ret;
	}

	/*
	 * Zeroize the DRBG state (§3.2.9 / §9.4) so module reload or warm
	 * reboot without a hardware reset line does not trigger ILLEGAL_CMD_SEQ.
	 */
	writel(LS_TRNG_CMD_ZEROIZE, trng->base + LS_TRNG_CTRL);
	ret = readl_poll_timeout(trng->base + LS_TRNG_ISTAT, val,
				 val & LS_TRNG_ISTAT_ZEROIZE,
				 LS_TRNG_POLL_US, LS_TRNG_TIMEOUT_US);
	if (ret)
		return ret;

	ret = readl_poll_timeout(trng->base + LS_TRNG_STAT, val,
				 !(val & LS_TRNG_STAT_BUSY),
				 LS_TRNG_POLL_US, LS_TRNG_TIMEOUT_US);
	if (ret)
		return ret;

	writel(LS_TRNG_ISTAT_ALL, trng->base + LS_TRNG_ISTAT);

	return 0;
}

static void ls_trng_disable_ie(void *data)
{
	struct ls_trng *trng = data;

	writel(0, trng->base + LS_TRNG_IE);
}

static int ls_trng_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct ls_trng *trng;
	struct clk *clk;
	int irq, ret;

	trng = devm_kzalloc(dev, sizeof(*trng), GFP_KERNEL);
	if (!trng) {
		return -ENOMEM;
	}
	trng->dev = dev;

	trng->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(trng->base)) {
		return PTR_ERR(trng->base);
	}

	clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(clk)) {
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get clock\n");
	}

	rst = devm_reset_control_get_optional_exclusive(dev, NULL);
	if (IS_ERR(rst)) {
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get reset\n");
	}

	if (rst) {
		ret = reset_control_reset(rst);
		if (ret) {
			return dev_err_probe(dev, ret, "failed to reset\n");
		}
	}

	irq = platform_get_irq_optional(pdev, 0);
	if (irq == -EPROBE_DEFER) {
		return irq;
	}
	if (irq < 0) {
		if (irq != -ENXIO) {
			return dev_err_probe(dev, irq, "failed to get irq\n");
		}
		irq = 0;
	}

	/* Return hardware to clean unseeded state before seeding. */
	ret = ls_trng_reset_state(trng);
	if (ret)
		return dev_err_probe(dev, ret, "failed to zeroize TRNG\n");

	/* Seed with polling first, matching the Zephyr driver. */
	ret = ls_trng_command(trng, LS_TRNG_CMD_GEN_NOISE);
	if (ret) {
		return dev_err_probe(dev, ret, "failed to generate noise\n");
	}

	ret = ls_trng_command(trng, LS_TRNG_CMD_CREATE_STATE);
	if (ret) {
		return dev_err_probe(dev, ret, "failed to create state\n");
	}

	if (irq > 0) {
		init_completion(&trng->cmd_done);
		ret = devm_request_irq(dev, irq, ls_trng_irq, 0, DRV_NAME, trng);
		if (ret) {
			return dev_err_probe(dev, ret, "failed to request irq\n");
		}

		trng->use_irq = true;
		trng->irq = irq;
		writel(LS_TRNG_IE_GLBL | LS_TRNG_IE_DONE, trng->base + LS_TRNG_IE);

		ret = devm_add_action_or_reset(dev, ls_trng_disable_ie, trng);
		if (ret) {
			return ret;
		}
	}

	trng->rng.name = DRV_NAME;
	trng->rng.quality = LS_TRNG_QUALITY;
	trng->rng.read = ls_trng_read;

	ret = devm_hwrng_register(dev, &trng->rng);
	if (ret) {
		return dev_err_probe(dev, ret, "failed to register hwrng\n");
	}

	dev_info(dev, "Linkedsemi TRNG at %pR\n", &pdev->resource[0]);

	return 0;
}

static const struct of_device_id ls_trng_of_match[] = {
	{ .compatible = "linkedsemi,ls-dwtrng" },
	{ }
};
MODULE_DEVICE_TABLE(of, ls_trng_of_match);

static struct platform_driver ls_trng_driver = {
	.probe = ls_trng_probe,
	.driver = {
		.name = DRV_NAME,
		.of_match_table = ls_trng_of_match,
	},
};
module_platform_driver(ls_trng_driver);

MODULE_DESCRIPTION("Linkedsemi LS2010 true random number generator driver");
MODULE_LICENSE("GPL");
