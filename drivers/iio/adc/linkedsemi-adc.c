// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2025 Linkedsemi Corporation.
 *
 * CMU910 10-bit IIO voltage and on-chip temperature ADC.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>

#include <linux/iio/iio.h>

/* Analog reference and input buffers */
#define LS_ADC_ADCH_TRIM	(GENMASK(31, 16) | BIT(8))
#define LS_ADC_ADR_TRIM		(GENMASK(20, 16) | GENMASK(13, 12))
#define LS_ADC_ADR_EN_INBUF_A	BIT(22)
#define LS_ADC_ADR_EN_INBUF_B	BIT(21)
#define LS_ADC_ADR_VREFBUF_EN	BIT(15)
#define LS_ADC_ADR_BP		BIT(14)
#define LS_ADC_ADR_VCM_EN	BIT(8)
#define LS_ADC_ADR_VREF_EN	BIT(7)
#define LS_ADC_ADR_VRSEL	GENMASK(6, 4)
#define LS_ADC_ADR_CONFIG	(LS_ADC_ADR_EN_INBUF_A | LS_ADC_ADR_EN_INBUF_B | \
				 LS_ADC_ADR_VREFBUF_EN | LS_ADC_ADR_BP | \
				 LS_ADC_ADR_VCM_EN | LS_ADC_ADR_VREF_EN | \
				 LS_ADC_ADR_VRSEL)

/* Trigger delay, watchdog and sequence controls */
#define LS_ADC_MISC_TRIG_DLY	GENMASK(19, 12)
#define LS_ADC_AWD_REG_EN	BIT(12)
#define LS_ADC_AWD_INJ_EN	BIT(8)
#define LS_ADC_REG_CTRL0_SEQ00	GENMASK(3, 0)
#define LS_ADC_INJ_CTRL_REG_SEQLEN	GENMASK(23, 20)
#define LS_ADC_RSI_CTRL_EN	BIT(0)
#define LS_ADC_DISC_CTRL_NUM	GENMASK(11, 8)
#define LS_ADC_DISC_CTRL_INJ_EN	BIT(4)
#define LS_ADC_DISC_CTRL_REG_EN	BIT(0)

/* Conversion control and software triggers */
#define LS_ADC_MISC_CTRL_DIV	GENMASK(24, 16)
#define LS_ADC_MISC_CTRL_DMA_INJ_EN	BIT(14)
#define LS_ADC_MISC_CTRL_DMA_RGL_EN	BIT(13)
#define LS_ADC_MISC_CTRL_DMA_EN	BIT(12)
#define LS_ADC_MISC_CTRL_DATA_ALIGN	BIT(8)
#define LS_ADC_MISC_CTRL_RES	GENMASK(5, 4)
#define LS_ADC_MISC_CTRL_SCAN	BIT(2)
#define LS_ADC_MISC_CTRL_AUTO_INJ	BIT(1)
#define LS_ADC_MISC_CTRL_EN	BIT(0)
#define LS_ADC_TRIG_INJ		BIT(4)
#define LS_ADC_TRIG_REG		BIT(0)

/* Channel selection and group assignment */
#define LS_ADC_CH_CFG_CHANNEL	GENMASK(15, 0)
#define LS_ADC_CH_CFG_GROUP	GENMASK(31, 16)
#define LS_ADC_CH_CFG_GROUP_B_MASK	GENMASK(23, 20)

/* Interrupt status, mask and clear bits */
#define LS_ADC_INTR_REG_ERR	BIT(6)
#define LS_ADC_INTR_REG_END	BIT(2)
#define LS_ADC_INTR_ALL		GENMASK(8, 0)
#define LS_ADC_INTR_REG		(LS_ADC_INTR_REG_END | LS_ADC_INTR_REG_ERR)

/* ADC2 address and system control fields */
#define LS_ADC_BASE2		0x6050d000
#define LS_ADC_PHY_EN_REG	0x0
#define LS_ADC_TRIG_EN		BIT(3)
#define LS_ADC_VBE_EN		BIT(0)

/* Reference selection, sampling window and sensor clock */
#define LS_ADC_RESOLUTION_BITS	10
#define LS_ADC_VBE_CHANNEL	7
#define LS_ADC_VBE_CLK_HZ	82345
#define LS_ADC_VBE_CLK_TOL_HZ	1000
#define LS_ADC_TSMP		3
#define LS_ADC_REF_INTERNAL	4
#define LS_ADC_REF_EXTERNAL	5

/* Maximum wait for the conversion interrupt. */
#define LS_ADC_TIMEOUT_US	100000

/* STAT reports the current conversion request and ADC state machine. */
#define LS_ADC_STAT_REQ		GENMASK(7, 4)
#define LS_ADC_STAT_FSM		GENMASK(2, 0)
#define LS_ADC_IDLE_TIMEOUT_US	10000

/* MMIO register layout. Access fields with readl() and writel(). */
struct ls_adc_regs {
	u32 ADCH;
	u32 ADR;
	u32 unused1;
	u32 MISC;
	u32 TSMP;
	u32 AWD;
	u32 unused2[7];
	u32 REG_CTRL0;
	u32 unused3;
	u32 INJ_CTRL;
	u32 RSI_CTRL;
	u32 unused4;
	u32 DISC_CTRL;
	u32 MISC_CTRL;
	u32 TRIG;
	u32 CLK_CFG;
	u32 BYP_CFG;
	u32 CH_CFG;
	u32 INTR_M;
	u32 INTR_C;
	u32 INTR_S;
	u32 INTR_R;
	u32 REG_DAT00;
	u32 unused5[21];
	u32 STAT;
};

struct ls_adc_config {
	struct clk *ccfg;
	struct ls_adc_regs __iomem *reg;
	int irq_num;
	unsigned long apb_rate;
	u32 adc_clk_div;
	u32 reference;
	u8 clk_cfg;
};

struct ls_adc_data {
	struct completion ctx;
	spinlock_t irq_lock; /* Serialize arm, cancellation and IRQ completion. */
	struct device *dev;
	struct ls_adc_config config;
	struct mutex lock; /* Serialize IIO conversions and fault handling. */
	struct regmap *temp_map;
	u32 temp_reg;
	u32 reference_settle_us;
	u32 channel_mask;
	u32 vref_uv;
	u32 irq_status;
	u32 adr_saved;
	struct ls_adc_syscon *phy;
	struct ls_adc_syscon *trigger;
	u32 adch_trim;
	u32 adr_trim;
	bool suspended;
	bool active;
	bool recovery_pending;
	bool vbe_restore_pending;
	u32 vbe_saved;
};

static_assert(offsetof(struct ls_adc_regs, STAT) == 0xc8);
static_assert(offsetof(struct ls_adc_regs, REG_DAT00) == 0x70);
static_assert(offsetof(struct ls_adc_regs, INTR_C) == 0x64);
static_assert(offsetof(struct ls_adc_regs, MISC_CTRL) == 0x4c);

/* Use only on readable registers with ordinary read/write semantics. */
static void ls_adc_update_bits(u32 __iomem *reg, u32 mask, u32 value)
{
	writel((readl(reg) & ~mask) | (value & mask), reg);
}

struct ls_adc_syscon {
	struct device *dev;
	struct regmap *map;
	u32 reg;
	u32 mask;
	u32 saved;
	u32 value;
};

/* Restore the probe-time field when managed resources are released. */
static void ls_adc_restore(void *arg)
{
	struct ls_adc_syscon *field = arg;
	int ret;

	/* Managed teardown cannot return an error to the caller. */
	ret = regmap_update_bits(field->map, field->reg, field->mask, field->saved);
	if (ret)
		dev_err(field->dev, "failed to restore syscon %#x mask %#x: %d\n",
			field->reg, field->mask, ret);
}

/* Apply the requested bits without changing the saved firmware state. */
static int ls_adc_apply_field(struct ls_adc_syscon *field)
{
	return regmap_update_bits(field->map, field->reg, field->mask, field->value);
}

/**
 * ls_adc_save_field() - apply a syscon field and register its cleanup
 * @dev: ADC platform device
 * @out: field retained for subsequent resume operations
 * @map: shared system register map
 * @reg: register offset in bytes
 * @mask: bits owned by this instance
 * @value: desired bits in register position
 *
 * Keep the probe-time value for unbind, separate from the temporary
 * snapshot used to undo a failed resume.
 *
 * Return: 0 on success or a negative error code.
 */
static int ls_adc_save_field(struct device *dev, struct ls_adc_syscon **out,
			     struct regmap *map, u32 reg, u32 mask, u32 value)
{
	struct ls_adc_syscon *field;
	int ret;

	field = devm_kzalloc(dev, sizeof(*field), GFP_KERNEL);
	if (!field)
		return -ENOMEM;

	field->dev = dev;
	field->map = map;
	field->reg = reg;
	field->mask = mask;
	field->value = value;
	ret = regmap_read(map, reg, &field->saved);
	if (ret)
		return ret;

	/* Save the firmware state only once, even across multiple resumes. */
	ret = ls_adc_apply_field(field);
	if (ret)
		return ret;
	*out = field;
	return devm_add_action_or_reset(dev, ls_adc_restore, field);
}

/**
 * ls_adc_prepare() - configure the PHY and software trigger gate
 * @data: ADC instance
 *
 * Return: 0 on success or a negative error code.
 */
static int ls_adc_prepare(struct ls_adc_data *data)
{
	struct device *dev = data->dev;
	struct regmap *map;
	u32 mask, offset;
	int ret;

	/* The analog phandle supplies the active-low PHY enable mask. */
	map = syscon_regmap_lookup_by_phandle_args(dev->of_node, "linkedsemi,ana-syscon",
						   1, &mask);
	if (IS_ERR(map))
		return PTR_ERR(map);
	if (!is_power_of_2(mask) || !(mask & GENMASK(2, 0)))
		return -EINVAL;
	ret = ls_adc_save_field(dev, &data->phy, map, LS_ADC_PHY_EN_REG, mask, 0);
	if (ret)
		return ret;

	/* The trigger phandle supplies the offset of this ADC's start gate. */
	map = syscon_regmap_lookup_by_phandle_args(dev->of_node, "linkedsemi,trigger-syscon",
						   1, &offset);
	if (IS_ERR(map))
		return PTR_ERR(map);
	return ls_adc_save_field(dev, &data->trigger, map, offset,
				 LS_ADC_TRIG_EN, LS_ADC_TRIG_EN);
}

/* Change only the buffer and bypass bits for this input. */
static void ls_adc_set_path(struct ls_adc_data *data, u8 channel_id)
{
	u32 mask = BIT(channel_id) | BIT(16 + channel_id);
	u32 path = BIT(16 + channel_id);

	/* Only ADC2 VBE bypasses the buffer. ADC0/1 CH7 are voltage inputs. */
	if (data->temp_map && channel_id == LS_ADC_VBE_CHANNEL)
		path = mask;
	ls_adc_update_bits(&data->config.reg->BYP_CFG, mask, path);
}

static void ls_adc_set_channel(struct ls_adc_regs __iomem *reg, u8 channel_id)
{
	/* Bits 23:20 assign CH4..7 to group B. Bits 15:0 select one input. */
	ls_adc_update_bits(&reg->CH_CFG, LS_ADC_CH_CFG_GROUP | LS_ADC_CH_CFG_CHANNEL,
			   LS_ADC_CH_CFG_GROUP_B_MASK | BIT(channel_id));
}

/**
 * ls_adc_channel_setup() - configure one regular conversion rank
 * @data: ADC instance with the conversion mutex held
 * @channel_id: local input enabled in the channel mask
 *
 * Return: 0 on success or -EINVAL for an unavailable input.
 */
static int ls_adc_channel_setup(struct ls_adc_data *data, u8 channel_id)
{
	const struct ls_adc_config *config = &data->config;
	u32 shift;

	if (channel_id >= 16 || !(data->channel_mask & BIT(channel_id)))
		return -EINVAL;

	shift = 2 * channel_id;
	ls_adc_set_path(data, channel_id);
	ls_adc_update_bits(&config->reg->CLK_CFG, 3U << shift,
			   (u32)config->clk_cfg << shift);
	ls_adc_update_bits(&config->reg->TSMP, 3U << shift,
			   (u32)LS_ADC_TSMP << shift);
	ls_adc_set_channel(config->reg, channel_id);
	/* Capture one regular rank in REG_DAT00. */
	ls_adc_update_bits(&config->reg->INJ_CTRL, LS_ADC_INJ_CTRL_REG_SEQLEN, 0);
	ls_adc_update_bits(&config->reg->REG_CTRL0, LS_ADC_REG_CTRL0_SEQ00, channel_id);
	return 0;
}

/**
 * ls_adc_stop() - cancel the request and disable the converter
 * @data: ADC instance
 *
 * The IRQ lock excludes result publication. Call ls_adc_stop_sync()
 * when the caller also needs to drain any running handler.
 */
static void ls_adc_stop(struct ls_adc_data *data)
{
	struct ls_adc_regs __iomem *reg = data->config.reg;
	unsigned long flags;

	/* Exclude an ISR publishing a result while cancelling this request. */
	spin_lock_irqsave(&data->irq_lock, flags);
	writel(0, &reg->INTR_M);
	readl(&reg->INTR_M);
	data->active = false;
	spin_unlock_irqrestore(&data->irq_lock, flags);

	ls_adc_update_bits(&reg->MISC_CTRL, LS_ADC_MISC_CTRL_EN, 0);
	readl(&reg->MISC_CTRL);
	/* Clear LOOP as well as the software trigger. */
	writel(0, &reg->TRIG);
	readl(&reg->TRIG);
	/* INTR_C is write-only W1C: never read or perform a read-modify-write. */
	writel(LS_ADC_INTR_ALL, &reg->INTR_C);
}

/**
 * ls_adc_stop_sync() - stop conversions and drain the IRQ handler
 * @data: ADC instance
 *
 * Context: Sleepable context without the IRQ lock held.
 */
static void ls_adc_stop_sync(struct ls_adc_data *data)
{
	/* Drain handlers outside irq_lock on abort, recovery and shutdown. */
	ls_adc_stop(data);
	synchronize_irq(data->config.irq_num);
}

/**
 * ls_adc_restore_vbe() - restore the saved sensor enable bit
 * @data: ADC instance
 *
 * Return: 0 on success or a negative error code with a retry pending.
 */
static int ls_adc_restore_vbe(struct ls_adc_data *data)
{
	int ret;

	/* Preserve the original enable bit across failed restore attempts. */
	ret = regmap_update_bits(data->temp_map, data->temp_reg, LS_ADC_VBE_EN,
				 data->vbe_saved);
	/* Retry on every request, but log only changes in recovery state. */
	if (ret && !data->vbe_restore_pending)
		dev_err(data->dev, "failed to restore VBE enable: %d\n", ret);
	else if (!ret && data->vbe_restore_pending)
		dev_info(data->dev, "VBE enable state restored\n");

	data->vbe_restore_pending = !!ret;
	return ret;
}

/**
 * ls_adc_recover() - drain a failed conversion before reusing its completion
 * @data: ADC instance with the conversion mutex held
 *
 * Return: 0 when ready, or a negative errno to retry on the next read.
 */
static int ls_adc_recover(struct ls_adc_data *data)
{
	struct ls_adc_regs __iomem *reg = data->config.reg;
	u32 stat;
	int ret;

	/* Retry a failed sensor restore before taking another VBE snapshot. */
	if (data->vbe_restore_pending) {
		ret = ls_adc_restore_vbe(data);
		if (ret)
			return ret;
	}
	if (!data->recovery_pending)
		return 0;

	/* Drain the old handler and wait for the disabled converter to go idle. */
	ls_adc_stop_sync(data);
	/* Sleep between polls while holding only this instance mutex. */
	ret = readl_poll_timeout(&reg->STAT, stat,
				 !(stat & (LS_ADC_STAT_REQ | LS_ADC_STAT_FSM)),
				 10, LS_ADC_IDLE_TIMEOUT_US);
	if (ret || (readl(&reg->TRIG) & (LS_ADC_TRIG_REG | LS_ADC_TRIG_INJ))) {
		dev_err_ratelimited(data->dev, "ADC not idle, STAT=%#x\n", stat);
		return ret ?: -EIO;
	}

	/* An aborted conversion may have latched END or ERR after the first clear. */
	writel(LS_ADC_INTR_ALL, &reg->INTR_C);
	if (readl(&reg->INTR_R) & LS_ADC_INTR_REG) {
		dev_err_ratelimited(data->dev, "ADC interrupt still pending\n");
		return -EIO;
	}
	data->recovery_pending = false;
	return 0;
}

/**
 * ls_adc_isr() - complete the active regular conversion
 * @irq: dedicated ADC interrupt
 * @arg: ADC instance registered with the IRQ core
 *
 * Return: IRQ_HANDLED for an active end or error event, IRQ_NONE otherwise.
 */
static irqreturn_t ls_adc_isr(int irq, void *arg)
{
	struct ls_adc_data *data = arg;
	struct ls_adc_regs __iomem *reg = data->config.reg;
	irqreturn_t ret = IRQ_NONE;
	unsigned long flags;
	u32 status;

	/* Never carry a status snapshot across cancellation or a new trigger. */
	spin_lock_irqsave(&data->irq_lock, flags);
	if (!data->active)
		goto out;
	status = readl(&reg->INTR_S) & LS_ADC_INTR_REG;
	if (!status)
		goto out;

	/* Claim this conversion once, before waking a reader on another CPU. */
	writel(0, &reg->INTR_M);
	readl(&reg->INTR_M);
	writel(status, &reg->INTR_C);
	data->active = false;
	data->irq_status = status;
	complete(&data->ctx);
	ret = IRQ_HANDLED;
out:
	spin_unlock_irqrestore(&data->irq_lock, flags);
	return ret;
}

/**
 * ls_adc_trigger() - arm the completion and start one conversion
 * @data: ADC instance with the conversion mutex held
 *
 * The IRQ lock keeps cancellation and interrupt handling from observing
 * a partially armed request.
 */
static void ls_adc_trigger(struct ls_adc_data *data)
{
	struct ls_adc_regs __iomem *reg = data->config.reg;
	unsigned long flags;

	/* Publish a fresh completion and issue the trigger as one IRQ transaction. */
	spin_lock_irqsave(&data->irq_lock, flags);
	reinit_completion(&data->ctx);
	data->irq_status = 0;
	writel(LS_ADC_INTR_ALL, &reg->INTR_C);
	/* Read INTR_R to flush the INTR_C write before unmasking the IRQ. */
	readl(&reg->INTR_R);
	data->active = true;
	writel(LS_ADC_INTR_REG, &reg->INTR_M);
	writel(LS_ADC_TRIG_REG, &reg->TRIG);
	spin_unlock_irqrestore(&data->irq_lock, flags);
}

/**
 * ls_adc_convert() - collect one result with ADC_EN already set
 * @data: ADC instance with the conversion mutex held
 * @value: raw conversion result on success
 *
 * The caller owns the enable window and must abort it on failure.
 *
 * Return: 0 on success or a negative error code.
 */
static int ls_adc_convert(struct ls_adc_data *data, u16 *value)
{
	struct ls_adc_regs __iomem *reg = data->config.reg;
	unsigned long timeout = usecs_to_jiffies(LS_ADC_TIMEOUT_US);
	long remaining;
	u32 status;

	/* Arm a fresh completion for each single regular trigger. */
	ls_adc_trigger(data);
	remaining = wait_for_completion_interruptible_timeout(&data->ctx, timeout);
	if (remaining <= 0)
		return remaining ? (int)remaining : -ETIMEDOUT;

	/* Reject an error even when hardware reports END at the same time. */
	status = data->irq_status | (readl(&reg->INTR_R) & LS_ADC_INTR_REG_ERR);
	if ((status & LS_ADC_INTR_REG_ERR) || !(status & LS_ADC_INTR_REG_END))
		return -EIO;

	*value = readl(&reg->REG_DAT00) & GENMASK(LS_ADC_RESOLUTION_BITS - 1, 0);
	return 0;
}

/**
 * ls_adc_read_pair() - perform two conversions in one enable window
 * @data: ADC instance
 * @channel_id: local channel number
 * @value: second result, valid only on success
 *
 * Configure and settle the channel once. Discard the first sample and keep
 * ADC_EN asserted until the second conversion completes or either fails.
 * Each successful read incurs one settling delay and two conversion waits.
 *
 * Context: Process context with the conversion mutex held. May sleep.
 *
 * Return: 0 on success or a negative error code.
 */
static int ls_adc_read_pair(struct ls_adc_data *data, u8 channel_id, u16 *value)
{
	struct ls_adc_regs __iomem *reg = data->config.reg;
	u16 discard;
	int ret;

	/* Mask this instance before changing the channel. */
	ls_adc_stop(data);
	if (readl(&reg->TRIG) & (LS_ADC_TRIG_REG | LS_ADC_TRIG_INJ)) {
		ret = -EIO;
		goto fault;
	}
	ret = ls_adc_channel_setup(data, channel_id);
	if (ret)
		return ret;
	ls_adc_update_bits(&reg->MISC_CTRL, LS_ADC_MISC_CTRL_EN, LS_ADC_MISC_CTRL_EN);
	usleep_range(data->reference_settle_us,
		     data->reference_settle_us + max(1U, data->reference_settle_us / 10));

	ret = ls_adc_convert(data, &discard);
	if (ret)
		goto fault;
	ret = ls_adc_convert(data, value);
	if (ret)
		goto fault;

	ls_adc_stop(data);
	return 0;

fault:
	/* Return the original errno and defer idle checks to the next reader. */
	data->recovery_pending = true;
	ls_adc_stop_sync(data);
	/* A signal interrupted the caller, not the hardware. */
	if (ret != -ERESTARTSYS)
		dev_err_ratelimited(data->dev, "channel %u conversion failed: %d\n",
				    channel_id, ret);
	return ret;
}

/**
 * ls_adc_vbe_clock() - choose a local divider for the VBE input
 * @data: ADC instance
 * @divider: divisor for MISC_CTRL
 * @cfg: per-channel clock prescaler exponent
 *
 * Return: 0 on success or -ERANGE if the target rate cannot be met.
 */
static int ls_adc_vbe_clock(struct ls_adc_data *data, u32 *divider, u8 *cfg)
{
	unsigned long rate = clk_get_rate(data->config.ccfg);
	unsigned int hz, i, scale, div, actual;

	if (!rate || rate > U32_MAX)
		return -ERANGE;
	hz = rate;
	/* Try each channel prescaler without changing the shared APB. */
	for (i = 0; i <= 3; i++) {
		scale = BIT(i);
		div = DIV_ROUND_CLOSEST_ULL((u64)hz, LS_ADC_VBE_CLK_HZ * scale);
		if (!div || div > FIELD_MAX(LS_ADC_MISC_CTRL_DIV))
			continue;
		actual = hz / (div * scale);
		if (actual < LS_ADC_VBE_CLK_HZ - LS_ADC_VBE_CLK_TOL_HZ ||
		    actual > LS_ADC_VBE_CLK_HZ + LS_ADC_VBE_CLK_TOL_HZ)
			continue;
		*divider = div;
		*cfg = i;
		return 0;
	}
	dev_err_ratelimited(data->dev, "VBE ADC cannot reach %u Hz with APB %u Hz\n",
			    LS_ADC_VBE_CLK_HZ, hz);
	return -ERANGE;
}

/**
 * ls_adc_read_vbe() - sample ADC2 CH7 with the sensor enabled for both reads
 * @data: ADC instance with the conversion mutex held
 * @value: second conversion result, valid only on success
 *
 * Return: 0 on success or a negative conversion or restore error.
 */
static int ls_adc_read_vbe(struct ls_adc_data *data, u16 *value)
{
	struct ls_adc_config *config = &data->config;
	struct ls_adc_regs __iomem *reg = config->reg;
	u32 divider, control, old_adr, temp, ch_cfg, byp, tsmp, clk, misc;
	u32 temp_readback, clk_shift = 2 * LS_ADC_VBE_CHANNEL;
	u32 clk_mask = 3U << clk_shift;
	u32 old_mask = data->channel_mask;
	u8 old_cfg = config->clk_cfg, cfg;
	int ret, restore;

	if (!data->temp_map)
		return -EIO;
	ret = ls_adc_vbe_clock(data, &divider, &cfg);
	if (ret)
		return ret;
	ret = regmap_read(data->temp_map, data->temp_reg, &temp);
	if (ret)
		return ret;
	ret = regmap_update_bits(data->temp_map, data->temp_reg,
				 LS_ADC_VBE_EN, LS_ADC_VBE_EN);
	if (ret)
		return ret;

	/* Save the voltage path before selecting the ADC2 CH7 reference. */
	control = readl(&reg->MISC_CTRL);
	old_adr = readl(&reg->ADR);
	ch_cfg = readl(&reg->CH_CFG);
	byp = readl(&reg->BYP_CFG);
	tsmp = readl(&reg->TSMP);
	clk = readl(&reg->CLK_CFG);
	misc = readl(&reg->MISC);
	ls_adc_update_bits(&reg->ADR, LS_ADC_ADR_CONFIG, data->adr_saved);
	ls_adc_update_bits(&reg->MISC_CTRL, LS_ADC_MISC_CTRL_DIV,
			   FIELD_PREP(LS_ADC_MISC_CTRL_DIV, divider));
	/* Allow 240 APB cycles between the VBE trigger and sampling. */
	ls_adc_update_bits(&reg->MISC, LS_ADC_MISC_TRIG_DLY,
			   FIELD_PREP(LS_ADC_MISC_TRIG_DLY, 240));
	data->channel_mask |= BIT(LS_ADC_VBE_CHANNEL);
	config->clk_cfg = cfg;
	/* Read back the ADC-local clock settings with the reference path enabled. */
	ls_adc_update_bits(&reg->CLK_CFG, clk_mask, (u32)cfg << clk_shift);
	ret = regmap_read(data->temp_map, data->temp_reg, &temp_readback);
	if (ret)
		goto restore_config;
	if (!(temp_readback & LS_ADC_VBE_EN) ||
	    FIELD_GET(LS_ADC_MISC_CTRL_DIV, readl(&reg->MISC_CTRL)) != divider ||
	    ((readl(&reg->CLK_CFG) & clk_mask) >> clk_shift) != cfg) {
		dev_err_ratelimited(data->dev, "VBE sensor or divider readback mismatch\n");
		ret = -EIO;
		goto restore_config;
	}
	/* Keep the sensor enabled across both conversions. */
	ret = ls_adc_read_pair(data, LS_ADC_VBE_CHANNEL, value);

restore_config:
	/* Restore voltage channel configuration while holding the same IIO lock. */
	data->channel_mask = old_mask;
	config->clk_cfg = old_cfg;
	ls_adc_update_bits(&reg->MISC_CTRL, LS_ADC_MISC_CTRL_DIV, control);
	ls_adc_update_bits(&reg->ADR, LS_ADC_ADR_CONFIG, old_adr);
	ls_adc_update_bits(&reg->MISC, LS_ADC_MISC_TRIG_DLY, misc);
	writel(ch_cfg, &reg->CH_CFG);
	writel(byp, &reg->BYP_CFG);
	writel(tsmp, &reg->TSMP);
	writel(clk, &reg->CLK_CFG);
	data->vbe_saved = temp & LS_ADC_VBE_EN;
	restore = ls_adc_restore_vbe(data);
	return ret ? ret : restore;
}

/**
 * ls_adc_read_raw() - read a raw sample or the voltage scale
 * @indio_dev: IIO device for this ADC
 * @chan: requested channel
 * @val: raw code or scale numerator
 * @val2: scale denominator, unused for raw reads
 * @mask: requested IIO channel information
 *
 * Raw reads serialize recovery, both conversions and sensor route changes.
 *
 * Return: IIO_VAL_INT or IIO_VAL_FRACTIONAL on success, or a negative errno.
 */
static int ls_adc_read_raw(struct iio_dev *indio_dev,
			   const struct iio_chan_spec *chan,
			   int *val, int *val2, long mask)
{
	struct ls_adc_data *data = iio_priv(indio_dev);
	u16 value;
	int ret;

	if (mask == IIO_CHAN_INFO_SCALE) {
		if (!data->vref_uv)
			return -EINVAL;
		/* IIO voltage scale is Vref in mV divided by the number of codes. */
		*val = data->vref_uv;
		*val2 = 1000 * BIT(LS_ADC_RESOLUTION_BITS);
		return IIO_VAL_FRACTIONAL;
	}
	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	ret = mutex_lock_interruptible(&data->lock);
	if (ret)
		return ret;
	/* Keep raw reads off the bus until resume has restored the ADC. */
	if (data->suspended) {
		ret = -EHOSTDOWN;
		goto out_unlock;
	}
	/* Serialize recovery with voltage reads and the entire VBE pair. */
	ret = ls_adc_recover(data);
	if (ret)
		goto out_unlock;
	if (chan->type == IIO_TEMP)
		ret = ls_adc_read_vbe(data, &value);
	else
		ret = ls_adc_read_pair(data, chan->channel, &value);
out_unlock:
	mutex_unlock(&data->lock);
	if (ret)
		return ret;
	*val = value;
	return IIO_VAL_INT;
}

static const struct iio_info ls_adc_info = {
	.read_raw = ls_adc_read_raw,
};

/* Read a required unsigned property with an inclusive upper bound. */
static int ls_adc_property(struct device *dev, const char *name, u32 maximum,
			   u32 *value)
{
	int ret = device_property_read_u32(dev, name, value);

	if (ret)
		return dev_err_probe(dev, ret, "missing or invalid %s\n", name);
	if (*value > maximum)
		return dev_err_probe(dev, -EINVAL, "%s out of range\n", name);
	return 0;
}

/**
 * ls_adc_parse_config() - validate firmware properties for direct reads
 * @data: ADC instance
 *
 * Return: 0 on success or a negative error code.
 */
static int ls_adc_parse_config(struct ls_adc_data *data)
{
	struct ls_adc_config *config = &data->config;
	struct device *dev = data->dev;
	u32 value;
	int ret;

	/* Accept only the internal and external reference selections. */
	ret = ls_adc_property(dev, "linkedsemi,reference", LS_ADC_REF_EXTERNAL,
			      &config->reference);
	if (ret)
		return ret;
	if (config->reference != LS_ADC_REF_EXTERNAL &&
	    config->reference != LS_ADC_REF_INTERNAL)
		return dev_err_probe(dev, -EINVAL, "unsupported ADC reference\n");

	/* An uncharacterized internal reference supports raw samples only. */
	if (config->reference == LS_ADC_REF_EXTERNAL ||
	    device_property_present(dev, "linkedsemi,vref-microvolt")) {
		ret = ls_adc_property(dev, "linkedsemi,vref-microvolt", 5000000,
				      &data->vref_uv);
		if (ret)
			return ret;
		if (!data->vref_uv)
			return -EINVAL;
	}

	/* Apply the board's raw conversion divider and channel prescaler. */
	ret = ls_adc_property(dev, "linkedsemi,adc-clk-div", 511, &config->adc_clk_div);
	if (ret)
		return ret;
	if (!config->adc_clk_div)
		return dev_err_probe(dev, -EINVAL, "invalid ADC divider\n");

	ret = ls_adc_property(dev, "linkedsemi,clk-cfg", 3, &value);
	if (ret)
		return ret;
	config->clk_cfg = value;
	ret = ls_adc_property(dev, "linkedsemi,channel-mask", LS_ADC_CH_CFG_CHANNEL,
			      &data->channel_mask);
	if (ret)
		return ret;
	if (!data->channel_mask)
		return -EINVAL;
	ret = ls_adc_property(dev, "linkedsemi,reference-settle-us", 1000000,
			      &data->reference_settle_us);
	if (ret)
		return ret;
	if (!data->reference_settle_us)
		return -EINVAL;
	return 0;
}

/* Quiesce the ADC before releasing the IRQ and restoring syscon fields. */
static void ls_adc_cleanup(void *arg)
{
	struct ls_adc_data *data = arg;

	ls_adc_stop_sync(data);
	if (data->vbe_restore_pending)
		ls_adc_restore_vbe(data);
	/* Restore only the reference and buffer bits owned by this driver. */
	ls_adc_update_bits(&data->config.reg->ADR, LS_ADC_ADR_CONFIG, data->adr_saved);
	readl(&data->config.reg->ADR);
}

/* Program the common settings shared by probe and resume. */
static void ls_adc_init(struct ls_adc_data *data)
{
	const struct ls_adc_config *config = &data->config;
	struct ls_adc_regs __iomem *reg = config->reg;
	u32 mask, tmp_misc_ctrl, adr;

	writel(0, &reg->INTR_M);
	readl(&reg->INTR_M);
	ls_adc_update_bits(&reg->MISC_CTRL, LS_ADC_MISC_CTRL_EN, 0);
	writel(0, &reg->TRIG);
	readl(&reg->TRIG);
	writel(LS_ADC_INTR_ALL, &reg->INTR_C);
	/* Delay voltage conversion by 64 APB cycles after TRIG[0]. */
	ls_adc_update_bits(&reg->MISC, LS_ADC_MISC_TRIG_DLY,
			   FIELD_PREP(LS_ADC_MISC_TRIG_DLY, 64));
	mask = LS_ADC_MISC_CTRL_DIV | LS_ADC_MISC_CTRL_EN |
	       LS_ADC_MISC_CTRL_DATA_ALIGN |
	       LS_ADC_MISC_CTRL_RES | LS_ADC_MISC_CTRL_DMA_EN |
	       LS_ADC_MISC_CTRL_DMA_INJ_EN | LS_ADC_MISC_CTRL_DMA_RGL_EN |
	       LS_ADC_MISC_CTRL_SCAN | LS_ADC_MISC_CTRL_AUTO_INJ;
	/* Clear alignment for right-aligned output and retain the raw ADC scale. */
	tmp_misc_ctrl = LS_ADC_MISC_CTRL_RES |
			FIELD_PREP(LS_ADC_MISC_CTRL_DIV, config->adc_clk_div);
	ls_adc_update_bits(&reg->MISC_CTRL, mask, tmp_misc_ctrl);
	ls_adc_update_bits(&reg->DISC_CTRL,
			   LS_ADC_DISC_CTRL_NUM | LS_ADC_DISC_CTRL_INJ_EN |
			   LS_ADC_DISC_CTRL_REG_EN, 0);
	ls_adc_update_bits(&reg->AWD, LS_ADC_AWD_REG_EN | LS_ADC_AWD_INJ_EN, 0);
	ls_adc_update_bits(&reg->RSI_CTRL, LS_ADC_RSI_CTRL_EN, 0);
	/* Enable the input buffers without changing the trim fields. */
	adr = LS_ADC_ADR_VCM_EN | LS_ADC_ADR_VREF_EN |
	      LS_ADC_ADR_EN_INBUF_A | LS_ADC_ADR_EN_INBUF_B;
	if (config->reference == LS_ADC_REF_INTERNAL)
		adr |= LS_ADC_ADR_BP | LS_ADC_ADR_VREFBUF_EN |
		       FIELD_PREP(LS_ADC_ADR_VRSEL, 4);
	else
		adr |= FIELD_PREP(LS_ADC_ADR_VRSEL, 2);
	ls_adc_update_bits(&reg->ADR, LS_ADC_ADR_CONFIG, adr);
}

/**
 * ls_adc_suspend() - quiesce conversions and save trim fields
 * @dev: ADC platform device
 *
 * Return: 0 on success or the recovery error before entering suspend.
 */
static int ls_adc_suspend(struct device *dev)
{
	struct ls_adc_data *data = dev_get_drvdata(dev);
	struct ls_adc_regs __iomem *reg = data->config.reg;
	int ret = 0;

	/* Serialize sleep with the complete voltage or temperature transaction. */
	mutex_lock(&data->lock);
	if (data->suspended)
		goto out;
	ret = ls_adc_recover(data);
	if (ret)
		goto out;
	ls_adc_stop_sync(data);
	data->adch_trim = readl(&reg->ADCH) & LS_ADC_ADCH_TRIM;
	data->adr_trim = readl(&reg->ADR) & LS_ADC_ADR_TRIM;
	data->suspended = true;
out:
	mutex_unlock(&data->lock);
	return ret;
}

/* Undo a write using the field value observed at resume entry. */
static void ls_adc_rollback_field(struct ls_adc_syscon *field, u32 before)
{
	int ret;

	/* Restore only this instance's bits, preserving other syscon users. */
	ret = regmap_update_bits(field->map, field->reg, field->mask, before);
	if (ret)
		dev_err(field->dev, "resume rollback failed at %#x mask %#x: %d\n",
			field->reg, field->mask, ret);
}

/**
 * ls_adc_resume() - restore the ADC before allowing raw reads
 * @dev: ADC platform device
 *
 * Undo attempted syscon writes in reverse order on failure. A rollback
 * error is logged separately so the first failure reaches the PM core.
 *
 * Return: 0 on success or the original error if the ADC stays suspended.
 */
static int ls_adc_resume(struct device *dev)
{
	struct ls_adc_data *data = dev_get_drvdata(dev);
	struct ls_adc_regs __iomem *reg = data->config.reg;
	u32 phy_before, trigger_before;
	int ret = 0;

	mutex_lock(&data->lock);
	if (!data->suspended)
		goto out;

	/* Firmware owns the APB source. Reject a stale divider after wake. */
	if (clk_get_rate(data->config.ccfg) != data->config.apb_rate) {
		ret = -ERANGE;
		goto out;
	}
	/* Snapshot both fields before writes; probe saved a different state. */
	ret = regmap_read(data->phy->map, data->phy->reg, &phy_before);
	if (ret)
		goto out;
	ret = regmap_read(data->trigger->map, data->trigger->reg, &trigger_before);
	if (ret)
		goto out;

	ret = ls_adc_apply_field(data->phy);
	if (ret)
		goto rollback_phy;
	ret = ls_adc_apply_field(data->trigger);
	if (ret)
		goto rollback_trigger;

	/* Rebuild static settings; the next conversion sets its own channel. */
	ls_adc_init(data);
	ls_adc_update_bits(&reg->ADCH, LS_ADC_ADCH_TRIM, data->adch_trim);
	ls_adc_update_bits(&reg->ADR, LS_ADC_ADR_TRIM, data->adr_trim);
	data->suspended = false;
	goto out;

rollback_trigger:
	/* A failed write may have reached the device. Keep the original error. */
	ls_adc_rollback_field(data->trigger, trigger_before);
rollback_phy:
	ls_adc_rollback_field(data->phy, phy_before);
out:
	mutex_unlock(&data->lock);
	if (ret)
		dev_err(dev, "failed to resume ADC: %d\n", ret);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ls_adc_pm_ops, ls_adc_suspend, ls_adc_resume);

/**
 * ls_adc_probe() - register one direct-mode IIO device
 * @pdev: platform device for one ADC instance
 *
 * Return: 0 on success or a negative error code.
 */
static int ls_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ls_adc_config *config;
	struct iio_chan_spec *channels;
	struct ls_adc_data *data;
	struct iio_dev *indio_dev;
	struct resource *res;
	unsigned long rate;
	int channel, count = 0, ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;
	data = iio_priv(indio_dev);
	data->dev = dev;
	config = &data->config;
	mutex_init(&data->lock);
	spin_lock_init(&data->irq_lock);
	init_completion(&data->ctx);
	/* Get the APB input before accessing the ADC. Firmware enables its gate. */
	config->ccfg = devm_clk_get_enabled(dev, "apb");
	if (IS_ERR(config->ccfg))
		return dev_err_probe(dev, PTR_ERR(config->ccfg), "failed to enable clock\n");
	rate = clk_get_rate(config->ccfg);
	if (!rate || rate > U32_MAX)
		return dev_err_probe(dev, -EINVAL, "invalid ADC input clock\n");

	config->apb_rate = rate;
	ret = ls_adc_parse_config(data);
	if (ret)
		return ret;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < sizeof(struct ls_adc_regs))
		return dev_err_probe(dev, -EINVAL, "ADC register window is too small\n");
	if (device_property_present(dev, "linkedsemi,temperature-syscon")) {
		/* The VBE sensor is wired to ADC2 local channel 7 on CMU910. */
		if (res->start != LS_ADC_BASE2 ||
		    data->channel_mask & BIT(LS_ADC_VBE_CHANNEL))
			return dev_err_probe(dev, -EINVAL, "invalid VBE channel assignment\n");
		data->temp_map =
			syscon_regmap_lookup_by_phandle_args(dev->of_node,
							     "linkedsemi,temperature-syscon", 1,
							     &data->temp_reg);
		if (IS_ERR(data->temp_map))
			return dev_err_probe(dev, PTR_ERR(data->temp_map), "invalid VBE syscon\n");
	}

	config->reg = devm_ioremap_resource(dev, res);
	if (IS_ERR(config->reg))
		return PTR_ERR(config->reg);
	/* Every ADC has a dedicated PLIC interrupt. */
	config->irq_num = platform_get_irq(pdev, 0);
	if (config->irq_num < 0)
		return config->irq_num;

	ret = ls_adc_prepare(data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to configure ADC syscons\n");

	/* Stop inherited interrupt outputs before registering our handler. */
	writel(0, &config->reg->INTR_M);
	readl(&config->reg->INTR_M);
	ret = devm_request_irq(dev, config->irq_num, ls_adc_isr, 0, dev_name(dev), data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	/* Keep the firmware VBE route across voltage setup and system sleep. */
	data->adr_saved = readl(&config->reg->ADR);
	ls_adc_init(data);
	ret = devm_add_action_or_reset(dev, ls_adc_cleanup, data);
	if (ret)
		return ret;

	channels = devm_kcalloc(dev, hweight32(data->channel_mask) + !!data->temp_map,
				sizeof(*channels), GFP_KERNEL);
	if (!channels)
		return -ENOMEM;
	for (channel = 0; channel < 16; channel++) {
		if (!(data->channel_mask & BIT(channel)))
			continue;
		channels[count].type = IIO_VOLTAGE;
		channels[count].indexed = 1;
		channels[count].channel = channel;
		channels[count].info_mask_separate = BIT(IIO_CHAN_INFO_RAW);
		if (data->vref_uv)
			channels[count].info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE);
		count++;
	}
	if (data->temp_map) {
		channels[count].type = IIO_TEMP;
		/* Temperature conversion is handled by the IIO consumer. */
		channels[count++].info_mask_separate = BIT(IIO_CHAN_INFO_RAW);
	}
	indio_dev->name = "linkedsemi-adc";
	indio_dev->info = &ls_adc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = channels;
	indio_dev->num_channels = count;
	platform_set_drvdata(pdev, data);
	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id ls_adc_of_match[] = {
	{ .compatible = "linkedsemi,ls2010-adc" },
	{ }
};
MODULE_DEVICE_TABLE(of, ls_adc_of_match);

static struct platform_driver ls_adc_driver = {
	.probe = ls_adc_probe,
	.driver = {
		.name = "linkedsemi-adc",
		.pm = pm_sleep_ptr(&ls_adc_pm_ops),
		.of_match_table = ls_adc_of_match,
	},
};
module_platform_driver(ls_adc_driver);

MODULE_DESCRIPTION("Linkedsemi CMU910PIX ADC driver");
MODULE_AUTHOR("Linkedsemi Corporation");
MODULE_LICENSE("GPL");
