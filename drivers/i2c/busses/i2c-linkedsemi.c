// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/spinlock.h>

#define LS_I2C_CR1		0x00
#define LS_I2C_CR2		0x04
#define LS_I2C_TIMINGR		0x10
#define LS_I2C_TIMEOUTR		0x14
#define LS_I2C_SR		0x18
#define LS_I2C_CFR		0x1c
#define LS_I2C_RXDR		0x24
#define LS_I2C_TXDR		0x28
#define LS_I2C_IER		0x2c
#define LS_I2C_IDR		0x30
#define LS_I2C_IFM		0x3c
#define LS_I2C_ICR		0x40

#define LS_CR1_PE		BIT(0)
#define LS_CR1_DNF		GENMASK(11, 8)
#define LS_CR1_SBC		BIT(16)
#define LS_CR1_NOSTRETCH	BIT(17)
#define LS_CR1_SMBHEN		BIT(20)
#define LS_CR1_ALERTEN		BIT(22)

#define LS_CR2_SADD0_POS	0
#define LS_CR2_RD_WRN		BIT(10)
#define LS_CR2_SADD10		BIT(11)
#define LS_CR2_START		BIT(13)
#define LS_CR2_STOP		BIT(14)
#define LS_CR2_3_RELOAD		BIT(0)
#define LS_CR2_3_SLV_NBYTES_UPD	BIT(3)
#define LS_CR2_3_QUICK_CMD_MASK	GENMASK(5, 4)
#define LS_TIMINGR_SCLL		GENMASK(7, 0)
#define LS_TIMINGR_SCLH		GENMASK(15, 8)
#define LS_TIMINGR_SDADEL	GENMASK(19, 16)
#define LS_TIMINGR_SCLDEL	GENMASK(23, 20)
#define LS_TIMINGR_PRESC	GENMASK(31, 28)

#define LS_TIMEOUTR_TIMEOUTA	GENMASK(11, 0)
#define LS_TIMEOUTR_TIMEOUTEN	BIT(15)
#define LS_TIMEOUTR_TIMEOUTB	GENMASK(27, 16)
#define LS_TIMEOUTR_TEXTEN	BIT(31)

#define LS_SR_TXE		BIT(0)
#define LS_SR_RXNE		BIT(2)
#define LS_SR_TXFLV		GENMASK(27, 24)
#define LS_SR_BUSY		BIT(15)

#define LS_INT_TXE		BIT(0)
#define LS_INT_RXNE		BIT(2)
#define LS_INT_NACK		BIT(4)
#define LS_INT_STOP		BIT(5)
#define LS_INT_TC		BIT(6)
#define LS_INT_TCR		BIT(7)
#define LS_INT_BERR		BIT(8)
#define LS_INT_ARLO		BIT(9)
#define LS_INT_OVR		BIT(10)
#define LS_INT_PECE		BIT(11)
#define LS_INT_TOUT		BIT(12)
#define LS_INT_ERR		(LS_INT_BERR | LS_INT_ARLO | LS_INT_OVR | \
				 LS_INT_PECE | LS_INT_TOUT)

#define LS_ERR_NACK		BIT(0)
#define LS_ERR_TIMEOUT		BIT(1)
#define LS_ERR_BERR		BIT(2)
#define LS_ERR_ARLO		BIT(3)
#define LS_ERR_OVR		BIT(4)
#define LS_ERR_PEC		BIT(5)
#define LS_ERR_TOUT		BIT(6)
#define LS_ERR_ADDR_NACK	BIT(7)

#define LS_I2C_MAX_NBYTES	255
#define LS_I2C_FIFO_DEPTH	8
#define LS_I2C_NOISE_FILTER_NS	50
#define LS_I2C_NOISE_FILTER_MIN	1
#define LS_I2C_NOISE_FILTER_MAX	15
#define LS_I2C_NOISE_FILTER_PERIOD_NS	1000000000
#define LS_I2C_SCL_OVERHEAD_NS	200
#define LS_I2C_SCL_TICK_OFFSET	3
#define LS_I2C_TIMEOUT_MS	200
#define LS_I2C_MSG_MAX_NUM	42
#define LS_I2C_MAX_10BIT_ADDR	0x3ff
#define LS_I2C_DEF_FREQ		400000
#define LS_I2C_SCL_LOW_TIMEOUT_US	35000
#define LS_I2C_EXT_TIMEOUT_US	10000
#define LS_I2C_TIMEOUTR_CYCLE_DIV	2048

struct ls_i2c {
	struct device *dev;
	void __iomem *base;
	int irq;

	struct i2c_adapter adapter;
	struct mutex bus_lock;
	spinlock_t lock;
	struct completion complete;

	struct i2c_msg *msg;
	unsigned int msg_num;
	unsigned int msg_idx;
	unsigned int msg_remain;
	unsigned int xfer_len;
	unsigned int xfer_remain;
	u8 *xfer_buf;
	bool xfer_start;
	bool recv_len_pending;
	u8 errs;
	bool addr_acked;
	u16 recv_len_total[LS_I2C_MSG_MAX_NUM];

	u32 clk_freq;
	u32 bus_freq;
	struct clk *clk;
	struct reset_control *rst;
};

static void ls_i2c_msg_select(struct ls_i2c *i2c, unsigned int idx)
{
	struct i2c_msg *msg = &i2c->msg[idx];

	i2c->msg_idx = idx;
	i2c->msg_remain = msg->len;
	i2c->recv_len_pending =
		(msg->flags & (I2C_M_RD | I2C_M_RECV_LEN)) ==
		(I2C_M_RD | I2C_M_RECV_LEN);
}

static void ls_i2c_rx_fifo_drain(struct ls_i2c *i2c)
{
	void __iomem *base = i2c->base;
	int drain;

	for (drain = 0; drain < LS_I2C_FIFO_DEPTH; drain++) {
		if (!(readl(base + LS_I2C_SR) & LS_SR_RXNE)) {
			break;
		}
		readb(base + LS_I2C_RXDR);
	}
}

static void ls_i2c_noise_filter_set(struct ls_i2c *i2c)
{
	u8 factor = DIV_ROUND_UP(LS_I2C_NOISE_FILTER_NS,
				 LS_I2C_NOISE_FILTER_PERIOD_NS / i2c->clk_freq);
	u32 cr1 = readl(i2c->base + LS_I2C_CR1);

	if (factor >= LS_I2C_NOISE_FILTER_MIN && factor <= LS_I2C_NOISE_FILTER_MAX) {
		cr1 &= ~LS_CR1_DNF;
		cr1 |= FIELD_PREP(LS_CR1_DNF, factor);
		writel(cr1, i2c->base + LS_I2C_CR1);
	}
}

static u32 ls_i2c_timingr_make(u32 presc, u32 scldel, u32 sdadel,
			       u32 scll, u32 sclh)
{
	return FIELD_PREP(LS_TIMINGR_PRESC, presc) |
	       FIELD_PREP(LS_TIMINGR_SCLDEL, scldel) |
	       FIELD_PREP(LS_TIMINGR_SDADEL, sdadel) |
	       FIELD_PREP(LS_TIMINGR_SCLL, scll) |
	       FIELD_PREP(LS_TIMINGR_SCLH, sclh);
}

static int ls_i2c_timing_param_set(struct ls_i2c *i2c, u32 bus_freq)
{
	u64 tick_num;
	u64 prescalar_period;
	u64 tick_ps;
	u32 period_ns;
	u32 prescalar = 0;
	u32 total;
	u32 min_low_ps;
	u32 fall_ps;
	s16 scll;
	s16 sclh;
	s16 scldel;
	s16 sdadel;

	if (!bus_freq || !i2c->clk_freq) {
		return -EINVAL;
	}

	period_ns = LS_I2C_NOISE_FILTER_PERIOD_NS / bus_freq;
	if (period_ns <= LS_I2C_SCL_OVERHEAD_NS) {
		return -EINVAL;
	}

	tick_num = (u64)(period_ns - LS_I2C_SCL_OVERHEAD_NS) * i2c->clk_freq;
	do {
		prescalar += 2;
		prescalar_period = (u64)prescalar * LS_I2C_NOISE_FILTER_PERIOD_NS;
		total = tick_num / prescalar_period;
	} while (total > 256 && prescalar <= 16);

	if (total < 16 || prescalar > 16) {
		return -EINVAL;
	}

	prescalar_period = (u64)prescalar * LS_I2C_NOISE_FILTER_PERIOD_NS;
	total = (tick_num + prescalar_period / 2) / prescalar_period;

	scll = total / 2;
	sclh = total - LS_I2C_SCL_TICK_OFFSET - scll;
	if (scll < 1) {
		scll = 1;
	}
	if (sclh < 0) {
		sclh = 0;
	}

	if (bus_freq <= 100000) {
		min_low_ps = 4700000;
	} else if (bus_freq <= 400000) {
		min_low_ps = 1300000;
	} else {
		min_low_ps = 500000;
	}

	tick_ps = (u64)prescalar * 1000000000000ULL / i2c->clk_freq;
	fall_ps = (u32)((u64)LS_I2C_SCL_OVERHEAD_NS * 1000 / 3);
	while (sclh > 0 &&
	       ((u64)scll + 1) * tick_ps + fall_ps < min_low_ps) {
		scll++;
		sclh--;
	}

	scldel = scll / 3;
	if (scldel > 15) {
		scldel = 15;
	} else if (scldel < 5) {
		scldel = 5;
	}
	sdadel = scldel - 4;
	if (sdadel > 10) {
		sdadel = 10;
	} else if (sdadel < 1) {
		sdadel = 1;
	}
	if (scldel <= sdadel + 5) {
		scldel = sdadel + 5;
	}

	writel(ls_i2c_timingr_make(prescalar - 1, scldel, sdadel,
				   scll, sclh),
	       i2c->base + LS_I2C_TIMINGR);
	ls_i2c_noise_filter_set(i2c);
	return 0;
}

static void ls_i2c_timeout_config(struct ls_i2c *i2c)
{
	u32 timeout_us = LS_I2C_SCL_LOW_TIMEOUT_US;
	u64 cycles;
	u32 timeouta;
	u32 timeoutb;
	u32 timeoutr;


	cycles = (u64)timeout_us * i2c->clk_freq / 1000000;
	timeouta = (u32)(cycles / LS_I2C_TIMEOUTR_CYCLE_DIV);
	if (timeouta > 0) {
		timeouta--;
	}
	timeouta = min_t(u32, timeouta, FIELD_MAX(LS_TIMEOUTR_TIMEOUTA));

	cycles = (u64)LS_I2C_EXT_TIMEOUT_US * i2c->clk_freq / 1000000;
	timeoutb = DIV_ROUND_UP(cycles, LS_I2C_TIMEOUTR_CYCLE_DIV);
	if (timeoutb > 0) {
		timeoutb--;
	}
	timeoutb = min_t(u32, timeoutb, FIELD_MAX(LS_TIMEOUTR_TIMEOUTB));

	timeoutr = FIELD_PREP(LS_TIMEOUTR_TIMEOUTA, timeouta) |
		   FIELD_PREP(LS_TIMEOUTR_TIMEOUTB, timeoutb) |
		   LS_TIMEOUTR_TIMEOUTEN | LS_TIMEOUTR_TEXTEN;
	writel(timeoutr, i2c->base + LS_I2C_TIMEOUTR);
}

static int ls_i2c_reenable(struct ls_i2c *i2c)
{
	u32 cr1;
	u8 hi;
	int ret;

	cr1 = readl(i2c->base + LS_I2C_CR1);
	cr1 &= ~LS_CR1_PE;
	writel(cr1, i2c->base + LS_I2C_CR1);

	ret = ls_i2c_timing_param_set(i2c, i2c->bus_freq);
	if (ret) {
		cr1 |= LS_CR1_PE;
		writel(cr1, i2c->base + LS_I2C_CR1);
		return ret;
	}

	hi = readb(i2c->base + LS_I2C_CR2 + 3);
	hi &= ~LS_CR2_3_QUICK_CMD_MASK;
	writeb(hi, i2c->base + LS_I2C_CR2 + 3);

	writel(U32_MAX, i2c->base + LS_I2C_CFR);
	writel(U32_MAX, i2c->base + LS_I2C_ICR);
	writel(LS_SR_TXE, i2c->base + LS_I2C_SR);
	ls_i2c_rx_fifo_drain(i2c);

	cr1 = readl(i2c->base + LS_I2C_CR1);
	cr1 |= LS_CR1_SBC;
	cr1 &= ~LS_CR1_NOSTRETCH;
	cr1 &= ~(LS_CR1_SMBHEN | LS_CR1_ALERTEN);
	cr1 |= LS_CR1_PE;
	writel(cr1, i2c->base + LS_I2C_CR1);
	return 0;
}

static void ls_i2c_write_fifo(struct ls_i2c *i2c, u8 **buf,
			      unsigned int *cnt)
{
	void __iomem *base = i2c->base;
	u32 txflv;

	txflv = FIELD_GET(LS_SR_TXFLV, readl(base + LS_I2C_SR));
	while (*cnt && txflv < LS_I2C_FIFO_DEPTH) {
		writeb(**buf, base + LS_I2C_TXDR);
		(*buf)++;
		(*cnt)--;
		txflv++;
	}
}

static u32 ls_i2c_addr_bits(struct i2c_msg *msg)
{
	if (msg->flags & I2C_M_TEN) {
		return LS_CR2_SADD10 | (msg->addr << LS_CR2_SADD0_POS);
	}
	return msg->addr << 1;
}

static void ls_i2c_cr2_program(struct ls_i2c *i2c)
{
	void __iomem *base = i2c->base;
	struct i2c_msg *msg = &i2c->msg[i2c->msg_idx];
	bool read = (msg->flags & I2C_M_RD) != 0;
	bool start = i2c->xfer_start;
	u32 lo;
	u8 hi;

	hi = readb(base + LS_I2C_CR2 + 3);
	hi &= ~LS_CR2_3_RELOAD;
	if (i2c->msg_remain > LS_I2C_MAX_NBYTES ||
	    (msg->flags & I2C_M_RECV_LEN)) {
		hi |= LS_CR2_3_RELOAD;
	}
	writeb(hi, base + LS_I2C_CR2 + 3);
	writeb(i2c->xfer_len, base + LS_I2C_CR2 + 2);

	if (read && start) {
		ls_i2c_rx_fifo_drain(i2c);
	}

	if (start) {
		lo = ls_i2c_addr_bits(msg);
		if (read) {
			lo |= LS_CR2_RD_WRN;
		}
		lo |= LS_CR2_START;
		writew(lo, base + LS_I2C_CR2);
	}
}

static void ls_i2c_cr2_quick_program(struct ls_i2c *i2c)
{
	void __iomem *base = i2c->base;
	struct i2c_msg *msg = &i2c->msg[i2c->msg_idx];
	bool read = (msg->flags & I2C_M_RD) != 0;
	u32 lo;
	u8 hi;

	hi = readb(base + LS_I2C_CR2 + 3);
	hi &= ~LS_CR2_3_RELOAD;
	if (read) {
		hi |= LS_CR2_3_QUICK_CMD_MASK;
	} else {
		hi &= ~LS_CR2_3_QUICK_CMD_MASK;
	}
	writeb(hi, base + LS_I2C_CR2 + 3);
	writeb(0, base + LS_I2C_CR2 + 2);
	lo = ls_i2c_addr_bits(msg) | LS_CR2_START | LS_CR2_STOP;
	if (read) {
		lo |= LS_CR2_RD_WRN;
	}
	writew(lo, base + LS_I2C_CR2);
}

static void ls_i2c_start_or_reload(struct ls_i2c *i2c)
{
	void __iomem *base = i2c->base;
	struct i2c_msg *msg = &i2c->msg[i2c->msg_idx];
	bool read = (msg->flags & I2C_M_RD) != 0;

	i2c->xfer_start = (i2c->xfer_len == 0);
	if (i2c->xfer_start) {
		i2c->addr_acked = false;
		i2c->xfer_buf = msg->buf;
	}

	if (msg->len == 0) {
		i2c->xfer_len = 0;
		i2c->xfer_remain = 0;
		i2c->msg_remain = 0;
		ls_i2c_cr2_quick_program(i2c);
		writel(LS_INT_STOP | LS_INT_NACK | LS_INT_ERR,
		       base + LS_I2C_IER);
		return;
	}

	i2c->xfer_len = min_t(unsigned int, i2c->msg_remain,
			      LS_I2C_MAX_NBYTES);
	i2c->xfer_remain = i2c->xfer_len;

	ls_i2c_cr2_program(i2c);
	i2c->msg_remain -= i2c->xfer_len;

	if (read) {
		writel(LS_INT_RXNE | LS_INT_STOP | LS_INT_NACK |
		       LS_INT_ERR, base + LS_I2C_IER);
	} else {
		u32 ier = LS_INT_STOP | LS_INT_NACK | LS_INT_ERR;

		ls_i2c_write_fifo(i2c, &i2c->xfer_buf, &i2c->xfer_remain);
		if (i2c->xfer_len) {
			ier |= LS_INT_TXE;
		}
		if (!i2c->xfer_remain) {
			ier |= LS_INT_TCR | LS_INT_TC;
		}
		writel(ier, base + LS_I2C_IER);
	}
}

static void ls_i2c_abort(struct ls_i2c *i2c)
{
	void __iomem *base = i2c->base;
	u16 cr2;
	u32 sr;

	sr = readl(base + LS_I2C_SR);
	writel(LS_SR_TXE, base + LS_I2C_SR);
	writel(U32_MAX, base + LS_I2C_IDR);
	writel(U32_MAX, base + LS_I2C_ICR);
	if (sr & LS_SR_BUSY) {
		cr2 = readw(base + LS_I2C_CR2);
		cr2 |= LS_CR2_STOP;
		writew(cr2, base + LS_I2C_CR2);
	}
	writel(LS_INT_STOP | LS_INT_NACK | LS_INT_ERR, base + LS_I2C_IER);
}

static void ls_i2c_isr_error_handle(struct ls_i2c *i2c, u32 irq_status)
{
	if (irq_status & LS_INT_BERR) {
		i2c->errs |= LS_ERR_BERR;
	}
	if (irq_status & LS_INT_ARLO) {
		i2c->errs |= LS_ERR_ARLO;
	}
	if (irq_status & LS_INT_OVR) {
		i2c->errs |= LS_ERR_OVR;
	}
	if (irq_status & LS_INT_PECE) {
		i2c->errs |= LS_ERR_PEC;
	}
	if (irq_status & LS_INT_TOUT) {
		i2c->errs |= LS_ERR_TOUT;
	}
	if (irq_status & LS_INT_NACK) {
		if (i2c->addr_acked) {
			i2c->errs |= LS_ERR_NACK;
		} else {
			i2c->errs |= LS_ERR_ADDR_NACK;
		}
	}
}

static void ls_i2c_isr_normal_handle(struct ls_i2c *i2c, u32 irq_status)
{
	void __iomem *base = i2c->base;

	if (irq_status & LS_INT_TXE) {
		writel(LS_INT_TXE, base + LS_I2C_ICR);
		i2c->addr_acked = true;
		ls_i2c_write_fifo(i2c, &i2c->xfer_buf,
				  &i2c->xfer_remain);
		if (!i2c->xfer_remain) {
			writel(LS_INT_TXE, base + LS_I2C_IDR);
			writel(LS_INT_TCR | LS_INT_TC | LS_INT_STOP |
			       LS_INT_NACK | LS_INT_ERR,
			       base + LS_I2C_IER);
		}
	} else if (irq_status & LS_INT_RXNE) {
		i2c->addr_acked = true;
		do {
			u8 val = readb(base + LS_I2C_RXDR);

			*i2c->xfer_buf++ = val;
			if (--i2c->xfer_remain == 0) {
				writel(LS_INT_RXNE, base + LS_I2C_IDR);
				writel(LS_INT_TCR | LS_INT_TC |
				       LS_INT_STOP | LS_INT_NACK |
				       LS_INT_ERR, base + LS_I2C_IER);
				break;
			}
		} while (readl(base + LS_I2C_SR) & LS_SR_RXNE);
		writel(LS_INT_RXNE, base + LS_I2C_ICR);
	}

	if (irq_status & LS_INT_STOP) {
		writel(LS_INT_TXE | LS_INT_RXNE | LS_INT_STOP,
		       base + LS_I2C_IDR);
		writel(LS_INT_STOP, base + LS_I2C_ICR);
		complete(&i2c->complete);
	}

	if (irq_status & LS_INT_TC) {
		u16 cr2;

		writel(LS_INT_TCR | LS_INT_TC, base + LS_I2C_IDR);
		writel(LS_INT_TC, base + LS_I2C_ICR);

		if (!i2c->msg) {
			return;
		}
		if ((i2c->msg_idx + 1) == i2c->msg_num) {
			cr2 = readw(base + LS_I2C_CR2);
			cr2 |= LS_CR2_STOP;
			writew(cr2, base + LS_I2C_CR2);
		} else {
			ls_i2c_msg_select(i2c, i2c->msg_idx + 1);
			i2c->xfer_len = 0;
			ls_i2c_start_or_reload(i2c);
		}
	}

	if (irq_status & LS_INT_TCR) {
		writel(LS_INT_TCR | LS_INT_TC, base + LS_I2C_IDR);
		writel(LS_INT_TCR, base + LS_I2C_ICR);

		if (!i2c->msg) {
			return;
		}
		if (i2c->recv_len_pending && i2c->xfer_remain == 0) {
			struct i2c_msg *msg = &i2c->msg[i2c->msg_idx];
			u8 len_val = msg->buf[0];
			unsigned int already_read;

			if (len_val > I2C_SMBUS_BLOCK_MAX) {
				len_val = I2C_SMBUS_BLOCK_MAX;
			}
			already_read = i2c->xfer_buf - msg->buf;
			i2c->recv_len_total[i2c->msg_idx] =
				len_val + already_read;
			i2c->msg_remain = len_val;
			i2c->recv_len_pending = false;
		}

		if (i2c->msg_remain == 0) {
			if ((i2c->msg_idx + 1) < i2c->msg_num) {
				ls_i2c_msg_select(i2c, i2c->msg_idx + 1);
				i2c->xfer_len = 0;
				ls_i2c_start_or_reload(i2c);
			} else {
				u16 cr2 = readw(base + LS_I2C_CR2);

				cr2 |= LS_CR2_STOP;
				writew(cr2, base + LS_I2C_CR2);
				complete(&i2c->complete);
			}
		} else {
			ls_i2c_start_or_reload(i2c);
		}
	}
}

static irqreturn_t ls_i2c_isr(int irq, void *dev_id)
{
	struct ls_i2c *i2c = dev_id;
	void __iomem *base = i2c->base;

	spin_lock(&i2c->lock);
	while (1) {
		u32 irq_status = readl(base + LS_I2C_IFM);

		if (!irq_status) {
			break;
		}

		ls_i2c_isr_error_handle(i2c, irq_status);
		if (irq_status & (LS_INT_ERR | LS_INT_NACK)) {
			if (i2c->msg) {
				ls_i2c_abort(i2c);
				complete(&i2c->complete);
			}
		} else {
			ls_i2c_isr_normal_handle(i2c, irq_status);
		}
	}
	spin_unlock(&i2c->lock);

	return IRQ_HANDLED;
}

static int ls_i2c_xfer_once(struct ls_i2c *i2c, struct i2c_msg *msgs, int num)
{
	void __iomem *base = i2c->base;
	unsigned long flags;
	int restore_ret;
	int ret = 0;
	int i;

	for (i = 0; i < num && i < LS_I2C_MSG_MAX_NUM; i++) {
		i2c->recv_len_total[i] = 0;
	}

	spin_lock_irqsave(&i2c->lock, flags);
	i2c->errs = 0;
	i2c->addr_acked = false;
	i2c->msg = msgs;
	i2c->msg_num = num;
	i2c->xfer_len = 0;
	ls_i2c_msg_select(i2c, 0);
	reinit_completion(&i2c->complete);

	ret = ls_i2c_reenable(i2c);
	if (ret) {
		i2c->msg = NULL;
		i2c->msg_num = 0;
		spin_unlock_irqrestore(&i2c->lock, flags);
		return ret;
	}

	if (readl(base + LS_I2C_SR) & LS_SR_BUSY) {
		i2c->msg = NULL;
		i2c->msg_num = 0;
		spin_unlock_irqrestore(&i2c->lock, flags);
		return -EBUSY;
	}

	writel(LS_SR_TXE, base + LS_I2C_SR);
	writel(U32_MAX, base + LS_I2C_IDR);
	writel(U32_MAX, base + LS_I2C_ICR);
	writel(LS_INT_STOP | LS_INT_NACK | LS_INT_ERR,
	       base + LS_I2C_IER);

	ls_i2c_start_or_reload(i2c);
	spin_unlock_irqrestore(&i2c->lock, flags);

	if (!wait_for_completion_timeout(&i2c->complete,
					 msecs_to_jiffies(LS_I2C_TIMEOUT_MS))) {
		spin_lock_irqsave(&i2c->lock, flags);
		i2c->errs |= LS_ERR_TIMEOUT;
		ls_i2c_abort(i2c);
		spin_unlock_irqrestore(&i2c->lock, flags);
		ret = -ETIMEDOUT;
	}

	spin_lock_irqsave(&i2c->lock, flags);
	if (i2c->errs) {
		if (i2c->errs & LS_ERR_ADDR_NACK) {
			ret = -ENXIO;
		} else if (i2c->errs & LS_ERR_NACK) {
			ret = -EREMOTEIO;
		} else if (i2c->errs & (LS_ERR_TIMEOUT | LS_ERR_TOUT)) {
			ret = -ETIMEDOUT;
		} else if (i2c->errs & LS_ERR_ARLO) {
			ret = -EAGAIN;
		} else if (i2c->errs & LS_ERR_PEC) {
			ret = -EBADMSG;
		} else {
			ret = -EIO;
		}
	}
	writel(U32_MAX, base + LS_I2C_IDR);
	restore_ret = ls_i2c_reenable(i2c);
	if (restore_ret && !ret) {
		ret = restore_ret;
	}
	i2c->msg = NULL;
	i2c->msg_num = 0;
	spin_unlock_irqrestore(&i2c->lock, flags);

	for (i = 0; i < num && i < LS_I2C_MSG_MAX_NUM; i++) {
		if (i2c->recv_len_total[i]) {
			msgs[i].len = i2c->recv_len_total[i];
		}
	}

	return ret;
}

static int ls_i2c_master_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs,
			      int num)
{
	struct ls_i2c *i2c = i2c_get_adapdata(adap);
	int ret;
	int i;

	if (num <= 0) {
		return -EINVAL;
	}
	if (num > LS_I2C_MSG_MAX_NUM) {
		return -EOPNOTSUPP;
	}

	for (i = 0; i < num; i++) {
		if (num > 1 && msgs[i].len == 0) {
			return -EINVAL;
		}
		if ((msgs[i].flags & I2C_M_TEN) &&
		    msgs[i].addr > LS_I2C_MAX_10BIT_ADDR) {
			return -EINVAL;
		}
	}

	mutex_lock(&i2c->bus_lock);
	ret = ls_i2c_xfer_once(i2c, msgs, num);
	mutex_unlock(&i2c->bus_lock);

	return ret < 0 ? ret : num;
}

static u32 ls_i2c_functionality(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL |
	       I2C_FUNC_10BIT_ADDR;
}

static const struct i2c_algorithm ls_i2c_algorithm = {
	.master_xfer = ls_i2c_master_xfer,
	.functionality = ls_i2c_functionality,
};

static int ls_i2c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev_of_node(dev);
	struct ls_i2c *i2c;
	struct i2c_adapter *adap;
	u8 hi;
	int ret;

	i2c = devm_kzalloc(dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c) {
		return -ENOMEM;
	}
	i2c->dev = dev;
	platform_set_drvdata(pdev, i2c);

	i2c->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(i2c->base)) {
		return PTR_ERR(i2c->base);
	}

	i2c->irq = platform_get_irq(pdev, 0);
	if (i2c->irq < 0) {
		return i2c->irq;
	}

	i2c->bus_freq = LS_I2C_DEF_FREQ;
	ret = of_property_read_u32(np, "clock-frequency", &i2c->bus_freq);
	if (ret) {
		if (ret != -EINVAL) {
			return ret;
		}
		i2c->bus_freq = LS_I2C_DEF_FREQ;
	}
	if (!i2c->bus_freq) {
		return -EINVAL;
	}

	i2c->clk = devm_clk_get_enabled(dev, "apb");
	if (IS_ERR(i2c->clk)) {
		return PTR_ERR(i2c->clk);
	}
	i2c->clk_freq = clk_get_rate(i2c->clk);
	if (!i2c->clk_freq) {
		return -EINVAL;
	}

	i2c->rst = devm_reset_control_get_exclusive(dev, "i2c");
	if (IS_ERR(i2c->rst)) {
		return PTR_ERR(i2c->rst);
	}
	ret = reset_control_assert(i2c->rst);
	if (ret) {
		return ret;
	}
	ret = reset_control_deassert(i2c->rst);
	if (ret) {
		return ret;
	}

	mutex_init(&i2c->bus_lock);
	spin_lock_init(&i2c->lock);
	init_completion(&i2c->complete);

	ret = ls_i2c_reenable(i2c);
	if (ret) {
		return ret;
	}
	hi = readb(i2c->base + LS_I2C_CR2 + 3);
	hi |= LS_CR2_3_SLV_NBYTES_UPD;
	writeb(hi, i2c->base + LS_I2C_CR2 + 3);
	writel(U32_MAX, i2c->base + LS_I2C_IDR);
	writel(U32_MAX, i2c->base + LS_I2C_ICR);
	ls_i2c_timeout_config(i2c);

	ret = devm_request_irq(dev, i2c->irq, ls_i2c_isr, 0,
			       dev_name(dev), i2c);
	if (ret) {
		return ret;
	}

	adap = &i2c->adapter;
	i2c_set_adapdata(adap, i2c);
	adap->owner = THIS_MODULE;
	adap->algo = &ls_i2c_algorithm;
	adap->dev.of_node = np;
	adap->dev.parent = &pdev->dev;
	snprintf(adap->name, sizeof(adap->name), "Linkedsemi LS2010 I2C adapter");

	ret = devm_i2c_add_adapter(dev, adap);
	if (ret) {
		return ret;
	}

	return 0;
}

static const struct of_device_id ls_i2c_of_match[] = {
	{ .compatible = "linkedsemi,ls2010-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, ls_i2c_of_match);

static struct platform_driver ls_i2c_driver = {
	.probe = ls_i2c_probe,
	.driver = {
		.name = "i2c-linkedsemi",
		.of_match_table = ls_i2c_of_match,
	},
};
module_platform_driver(ls_i2c_driver);

MODULE_DESCRIPTION("Linkedsemi LS2010 I2C controller driver");
MODULE_LICENSE("GPL");
