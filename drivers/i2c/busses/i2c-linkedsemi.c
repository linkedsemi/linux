// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/linkedsemi/clk.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/spinlock.h>

#define I2C_LS_CR1		0x00
#define I2C_LS_CR2_0_1		0x04
#define I2C_LS_CR2_2		0x06
#define I2C_LS_CR2_3		0x07
#define I2C_LS_OAR1		0x08
#define I2C_LS_OAR2		0x0c
#define I2C_LS_TIMINGR		0x10
#define I2C_LS_SR		0x18
#define I2C_LS_CFR		0x1c
#define I2C_LS_RXDR		0x24
#define I2C_LS_TXDR		0x28
#define I2C_LS_IER		0x2c
#define I2C_LS_IDR		0x30
#define I2C_LS_IFM		0x3c
#define I2C_LS_ICR		0x40

#define I2C_CR1_PE_MASK			BIT(0)
#define I2C_CR1_DNF_MASK		GENMASK(11, 8)
#define I2C_CR1_SBC_MASK		BIT(16)

#define I2C_CR2_SADD0_POS		0
#define I2C_CR2_SADD1_7_POS		1
#define I2C_CR2_RD_WEN_MASK		BIT(10)
#define I2C_CR2_SADD10_MASK		BIT(11)
#define I2C_CR2_START_MASK		BIT(13)
#define I2C_CR2_STOP_MASK		BIT(14)
#define I2C_CR2_NACK_MASK		BIT(15)
#define I2C_CR2_RELOAD_MASK		BIT(0)
#define I2C_CR2_3_SLV_NBYTES_UPD	BIT(3)

#define I2C_OAR1_OA10_POS		0
#define I2C_OAR1_OA11_7_POS		1
#define I2C_OAR1_OA1MODE_MASK		BIT(10)
#define I2C_OAR1_OA1EN_MASK		BIT(15)
#define I2C_OAR2_OA2EN_MASK		BIT(15)

#define I2C_TIMINGR_SCLL_MASK		GENMASK(7, 0)
#define I2C_TIMINGR_SCLL_POS		0
#define I2C_TIMINGR_SCLH_MASK		GENMASK(15, 8)
#define I2C_TIMINGR_SCLH_POS		8
#define I2C_TIMINGR_SDADEL_MASK		GENMASK(19, 16)
#define I2C_TIMINGR_SDADEL_POS		16
#define I2C_TIMINGR_SCLDEL_MASK		GENMASK(23, 20)
#define I2C_TIMINGR_SCLDEL_POS		20
#define I2C_TIMINGR_PRESC_MASK		GENMASK(31, 28)
#define I2C_TIMINGR_PRESC_POS		28

#define I2C_SR_TXE_MASK			BIT(0)
#define I2C_SR_RXNE_MASK		BIT(2)
#define I2C_SR_DIR_MASK			BIT(16)
#define I2C_SR_TXFLV_MASK		GENMASK(27, 24)

#define I2C_INT_TXE_MASK		BIT(0)
#define I2C_INT_RXNE_MASK		BIT(2)
#define I2C_INT_ADDR_MASK		BIT(3)
#define I2C_INT_NACK_MASK		BIT(4)
#define I2C_INT_STOP_MASK		BIT(5)
#define I2C_INT_TC_MASK			BIT(6)
#define I2C_INT_TCR_MASK		BIT(7)
#define I2C_INT_BERR_MASK		BIT(8)
#define I2C_INT_ARLO_MASK		BIT(9)
#define I2C_INT_OVR_MASK		BIT(10)
#define I2C_INT_PECE_MASK		BIT(11)
#define I2C_INT_TOUT_MASK		BIT(12)
#define I2C_INT_ALERT_MASK		BIT(13)
#define I2C_INT_ERR_MASK		(I2C_INT_BERR_MASK | \
					 I2C_INT_ARLO_MASK | \
					 I2C_INT_OVR_MASK | \
					 I2C_INT_PECE_MASK | \
					 I2C_INT_TOUT_MASK)

#define MASTER_NACK_RECEIVED		BIT(0)
#define I2C_BUS_TIMOUT			BIT(1)
#define BUS_ERROR_DETECTED		BIT(2)
#define ARBITRATION_LOSS_DETECTED	BIT(3)
#define OVERRUN_DETECTED		BIT(4)
#define PEC_ERROR_DETECTED		BIT(5)
#define TIMEOUT_DETECTED		BIT(6)

#define I2C_LS_CNT_MAX			255
#define I2C_LS_FIFO_DEEPTH		8
#define I2C_LS_FILTER_NS		50
#define I2C_LS_FILTER_FACTOR_MAX	15
#define I2C_LS_FILTER_FACTOR_MIN	1
#define I2C_LS_SCL_PERIOD_TICK_OFFSET	3
#define I2C_LS_SCL_OVERHEAD_NS		200
#define I2C_LS_BUS_TIMEOUT_MS		200
#define I2C_LS_MSG_MAX_NUM		42
#define I2C_LS_DEF_FREQ			100000

struct i2c_ls_config {
	void __iomem *reg;
	struct clk *clk;
	struct reset_control *rst;
	int irq;
	u32 clock_frequency;
	u32 init_bus_frequency;
	u32 scl_overhead_ns;
};

struct i2c_ls_data {
	struct completion master_complete_sem;
	struct mutex bus_mutex;
	spinlock_t lock;
	u32 config;
	u32 msg_num;
	u32 xfer_remain;
	u32 xfer_len;
	struct i2c_client *slave_cfg;
	struct i2c_msg *msg;
	struct i2c_msg *msg_curr;
	struct i2c_msg msgs[I2C_LS_MSG_MAX_NUM];
	u8 errs;
	u8 slave_addr;
	bool quick_command;
};

struct i2c_ls_dev {
	struct device *dev;
	struct i2c_ls_config config;
	struct i2c_ls_data data;
	struct i2c_adapter adapter;
};

static void i2c_noise_filter_set(struct i2c_ls_dev *i2c)
{
	struct i2c_ls_config *dev_config = &i2c->config;
	u8 factor = DIV_ROUND_UP(I2C_LS_FILTER_NS,
				 1000000000 / dev_config->clock_frequency);
	u32 cr1;

	if ((factor <= I2C_LS_FILTER_FACTOR_MAX) &&
	    (factor >= I2C_LS_FILTER_FACTOR_MIN)) {
		cr1 = readl(dev_config->reg + I2C_LS_CR1);
		cr1 &= ~I2C_CR1_DNF_MASK;
		cr1 |= FIELD_PREP(I2C_CR1_DNF_MASK, factor);
		writel(cr1, dev_config->reg + I2C_LS_CR1);
	} else {
		dev_warn(i2c->dev, "not support noise filter factor: %d\n",
			 factor);
	}
}

static void i2c_timing_param_set(struct i2c_ls_dev *i2c, u32 i2c_clk)
{
	struct i2c_ls_config *dev_config = &i2c->config;
	u64 tick_num;
	u32 period_ns;
	u32 prescalar = 0;
	u32 total;
	u32 timingr;
	s16 scll;
	s16 sclh;
	s16 scldel;
	s16 sdadel;

	if (i2c_clk == 0) {
		dev_err(i2c->dev, "Invalid i2c speed\n");
		return;
	}

	period_ns = 1000000000U / i2c_clk;
	if (period_ns <= dev_config->scl_overhead_ns) {
		dev_err(i2c->dev,
			"i2c speed not reachable: period %u ns <= bus overhead %u ns\n",
			period_ns, dev_config->scl_overhead_ns);
		return;
	}

	tick_num = (u64)(period_ns - dev_config->scl_overhead_ns) *
		   dev_config->clock_frequency;

	do {
		prescalar += 2;
		total = tick_num / ((u64)prescalar * 1000000000U);
	} while (total > 256);

	if (!((total >= 16) && (prescalar <= 16))) {
		dev_err(i2c->dev, "Invalid i2c timing\n");
		return;
	}

	total = (tick_num + (u64)prescalar * 1000000000U / 2) /
		((u64)prescalar * 1000000000U);

	scll = total / 2;
	sclh = total - I2C_LS_SCL_PERIOD_TICK_OFFSET - scll;
	if (scll < 1) {
		scll = 1;
	}
	if (sclh < 0) {
		sclh = 0;
	}

	{
		u64 tick_ps;
		u32 min_low_ps;
		u32 fall_ps;

		if (i2c_clk <= 100000) {
			min_low_ps = 4700000U;
		} else if (i2c_clk <= 400000) {
			min_low_ps = 1300000U;
		} else {
			min_low_ps = 500000U;
		}
		tick_ps = (u64)prescalar * 1000000000000ULL /
			  dev_config->clock_frequency;
		fall_ps = (u32)((u64)dev_config->scl_overhead_ns * 1000 / 3);
		while ((sclh > 0) &&
		       (((u64)scll + 1) * tick_ps + fall_ps < min_low_ps)) {
			scll++;
			sclh--;
		}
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

	timingr = readl(dev_config->reg + I2C_LS_TIMINGR);
	timingr &= ~(I2C_TIMINGR_PRESC_MASK | I2C_TIMINGR_SCLH_MASK |
		     I2C_TIMINGR_SCLL_MASK | I2C_TIMINGR_SDADEL_MASK |
		     I2C_TIMINGR_SCLDEL_MASK);
	timingr |= (u32)(prescalar - 1) << I2C_TIMINGR_PRESC_POS |
		   (u32)sclh << I2C_TIMINGR_SCLH_POS |
		   (u32)scll << I2C_TIMINGR_SCLL_POS |
		   (u32)sdadel << I2C_TIMINGR_SDADEL_POS |
		   (u32)scldel << I2C_TIMINGR_SCLDEL_POS;
	writel(timingr, dev_config->reg + I2C_LS_TIMINGR);
	i2c_noise_filter_set(i2c);
}

static void i2c_slave_timing_param_set(struct i2c_ls_config *dev_config)
{
	u32 timingr = readl(dev_config->reg + I2C_LS_TIMINGR);

	timingr &= ~(I2C_TIMINGR_PRESC_MASK | I2C_TIMINGR_SCLH_MASK |
		     I2C_TIMINGR_SCLL_MASK | I2C_TIMINGR_SDADEL_MASK |
		     I2C_TIMINGR_SCLDEL_MASK);
	timingr |= 0 << I2C_TIMINGR_PRESC_POS |
		   0 << I2C_TIMINGR_SCLH_POS |
		   3 << I2C_TIMINGR_SCLL_POS |
		   0 << I2C_TIMINGR_SDADEL_POS |
		   0 << I2C_TIMINGR_SCLDEL_POS;
	writel(timingr, dev_config->reg + I2C_LS_TIMINGR);
}

static void slv_single_byte(struct i2c_ls_config *dev_config)
{
	u8 cr2_3;

	writeb(1, dev_config->reg + I2C_LS_CR2_2);
	cr2_3 = readb(dev_config->reg + I2C_LS_CR2_3);
	cr2_3 |= I2C_CR2_RELOAD_MASK;
	writeb(cr2_3, dev_config->reg + I2C_LS_CR2_3);
}

static void i2c_reenable(struct i2c_ls_dev *i2c, bool master)
{
	struct i2c_ls_config *dev_config = &i2c->config;
	struct i2c_ls_data *dev_data = &i2c->data;
	u32 cr1;

	cr1 = readl(dev_config->reg + I2C_LS_CR1);
	cr1 &= ~I2C_CR1_PE_MASK;
	writel(cr1, dev_config->reg + I2C_LS_CR1);
	if (master) {
		i2c_timing_param_set(i2c, dev_data->config);
	} else {
		i2c_slave_timing_param_set(dev_config);
	}
	writel(U32_MAX, dev_config->reg + I2C_LS_CFR);
	writel(U32_MAX, dev_config->reg + I2C_LS_ICR);
	writel(I2C_SR_TXE_MASK, dev_config->reg + I2C_LS_SR);
	cr1 = readl(dev_config->reg + I2C_LS_CR1);
	cr1 |= I2C_CR1_SBC_MASK | I2C_CR1_PE_MASK;
	writel(cr1, dev_config->reg + I2C_LS_CR1);
	slv_single_byte(dev_config);
}

#if IS_ENABLED(CONFIG_I2C_SLAVE)
static void i2c_slave_addr_reenable(void __iomem *reg)
{
	u32 oar1 = readl(reg + I2C_LS_OAR1);
	u32 oar2 = readl(reg + I2C_LS_OAR2);

	writel(oar1 & ~I2C_OAR1_OA1EN_MASK, reg + I2C_LS_OAR1);
	writel(oar2 & ~I2C_OAR2_OA2EN_MASK, reg + I2C_LS_OAR2);
	writel(oar1, reg + I2C_LS_OAR1);
	writel(oar2, reg + I2C_LS_OAR2);
}
#endif

static void i2c_ls_write_fifo(struct i2c_ls_dev *i2c, u8 **buf, u32 *cnt)
{
	struct i2c_ls_config *dev_config = &i2c->config;
	struct i2c_ls_data *dev_data = &i2c->data;
	bool master_mode = (dev_data->msg_curr != NULL);
	u8 txflv;

	txflv = FIELD_GET(I2C_SR_TXFLV_MASK, readl(dev_config->reg + I2C_LS_SR));
	while (*cnt && (txflv < I2C_LS_FIFO_DEEPTH)) {
		if (!master_mode && !txflv) {
			udelay(10);
		}
		writeb(**buf, dev_config->reg + I2C_LS_TXDR);
		(*buf)++;
		(*cnt)--;
		txflv++;
	}
}

static int i2c_ls_start_or_reload(struct i2c_ls_dev *i2c, u16 slave_addr)
{
	struct i2c_ls_config *dev_config = &i2c->config;
	struct i2c_ls_data *dev_data = &i2c->data;
	u16 cr2_0_1 = (dev_data->msg_curr->flags & I2C_M_TEN) ?
		      I2C_CR2_SADD10_MASK |
		      (u16)slave_addr << I2C_CR2_SADD0_POS :
		      (u16)slave_addr << I2C_CR2_SADD1_7_POS;
	bool read = (dev_data->msg_curr->flags & I2C_M_RD) != 0;
	bool pre_send_time = (dev_data->xfer_len == 0);
	bool start = pre_send_time;
	u8 cr2_3;

	cr2_3 = readb(dev_config->reg + I2C_LS_CR2_3);
	if (start) {
		cr2_3 &= ~I2C_CR2_RELOAD_MASK;
	} else {
		cr2_3 |= I2C_CR2_RELOAD_MASK;
	}
	writeb(cr2_3, dev_config->reg + I2C_LS_CR2_3);

	dev_data->xfer_len = dev_data->msg_curr->len > I2C_LS_CNT_MAX ?
			     I2C_LS_CNT_MAX : dev_data->msg_curr->len;
	dev_data->xfer_remain = dev_data->xfer_len;
	writeb((u8)dev_data->xfer_len, dev_config->reg + I2C_LS_CR2_2);
	cr2_3 = readb(dev_config->reg + I2C_LS_CR2_3);
	if (dev_data->msg_curr->len <= I2C_LS_CNT_MAX) {
		cr2_3 &= ~I2C_CR2_RELOAD_MASK;
	} else {
		cr2_3 |= I2C_CR2_RELOAD_MASK;
	}
	writeb(cr2_3, dev_config->reg + I2C_LS_CR2_3);

	if (start) {
		if (read) {
			cr2_0_1 |= I2C_CR2_RD_WEN_MASK;
		} else {
			cr2_0_1 &= ~I2C_CR2_RD_WEN_MASK;
		}
		writew(cr2_0_1 | I2C_CR2_START_MASK,
		       dev_config->reg + I2C_LS_CR2_0_1);
	}
	dev_data->msg_curr->len -= dev_data->xfer_len;

	if (read) {
		writel(I2C_INT_RXNE_MASK, dev_config->reg + I2C_LS_IER);
	} else {
		i2c_ls_write_fifo(i2c, &dev_data->msg_curr->buf,
				  &dev_data->xfer_remain);
		if (dev_data->xfer_remain) {
			writel(I2C_INT_TXE_MASK,
			       dev_config->reg + I2C_LS_IER);
		} else {
			writel(I2C_INT_TCR_MASK | I2C_INT_TC_MASK,
			       dev_config->reg + I2C_LS_IER);
		}
	}

	return 0;
}

static void i2c_ls_isr_error_handle(struct i2c_ls_dev *i2c, u32 irq)
{
	struct i2c_ls_config *dev_config = &i2c->config;
	struct i2c_ls_data *dev_data = &i2c->data;

	if (irq & I2C_INT_BERR_MASK) {
		writel(I2C_INT_BERR_MASK, dev_config->reg + I2C_LS_ICR);
		dev_data->errs |= BUS_ERROR_DETECTED;
		dev_err(i2c->dev, "bus err\n");
	}
	if (irq & I2C_INT_ARLO_MASK) {
		writel(I2C_INT_ARLO_MASK, dev_config->reg + I2C_LS_ICR);
		dev_data->errs |= ARBITRATION_LOSS_DETECTED;
		dev_err(i2c->dev, "arb loss\n");
	}
	if (irq & I2C_INT_OVR_MASK) {
		writel(I2C_INT_OVR_MASK, dev_config->reg + I2C_LS_ICR);
		dev_data->errs |= OVERRUN_DETECTED;
		dev_err(i2c->dev, "overrun err\n");
	}
	if (irq & I2C_INT_PECE_MASK) {
		writel(I2C_INT_PECE_MASK, dev_config->reg + I2C_LS_ICR);
		dev_data->errs |= PEC_ERROR_DETECTED;
		dev_err(i2c->dev, "pec err\n");
	}
	if (irq & I2C_INT_TOUT_MASK) {
		writel(I2C_INT_TOUT_MASK, dev_config->reg + I2C_LS_ICR);
		dev_data->errs |= TIMEOUT_DETECTED;
		dev_err(i2c->dev, "timeout err\n");
	}
}

static void i2c_ls_isr_normal_handle(struct i2c_ls_dev *i2c, u32 irq)
{
	struct i2c_ls_config *dev_config = &i2c->config;
	struct i2c_ls_data *dev_data = &i2c->data;
	bool master_mode = (dev_data->msg_curr != NULL);

	if (irq & I2C_INT_TXE_MASK) {
		writel(I2C_INT_TXE_MASK, dev_config->reg + I2C_LS_ICR);
		if (master_mode) {
			i2c_ls_write_fifo(i2c, &dev_data->msg_curr->buf,
					  &dev_data->xfer_remain);
			if (!dev_data->xfer_remain) {
				writel(I2C_INT_TXE_MASK,
				       dev_config->reg + I2C_LS_IDR);
				writel(I2C_INT_TCR_MASK | I2C_INT_TC_MASK,
				       dev_config->reg + I2C_LS_IER);
			}
		} else {
#if IS_ENABLED(CONFIG_I2C_SLAVE)
			if (!(irq & (I2C_INT_NACK_MASK |
				     I2C_INT_STOP_MASK))) {
				u8 val = 0;

				i2c_slave_event(dev_data->slave_cfg,
						I2C_SLAVE_READ_PROCESSED,
						&val);
				udelay(10);
				writeb(val, dev_config->reg + I2C_LS_TXDR);
			}
#endif
		}
	} else if (irq & I2C_INT_RXNE_MASK) {
		if (master_mode) {
			do {
				*dev_data->msg_curr->buf++ =
					readb(dev_config->reg + I2C_LS_RXDR);
				if (--dev_data->xfer_remain == 0) {
					writel(I2C_INT_RXNE_MASK,
					       dev_config->reg + I2C_LS_IDR);
					writel(I2C_INT_TCR_MASK |
					       I2C_INT_TC_MASK,
					       dev_config->reg + I2C_LS_IER);
					break;
				}
			} while (readl(dev_config->reg + I2C_LS_SR) &
				 I2C_SR_RXNE_MASK);
		}
#if IS_ENABLED(CONFIG_I2C_SLAVE)
		else {
			i2c_slave_addr_reenable(dev_config->reg);
			do {
				u8 val = readb(dev_config->reg +
					       I2C_LS_RXDR);
				int ret;

				ret = i2c_slave_event(dev_data->slave_cfg,
						      I2C_SLAVE_WRITE_RECEIVED,
						      &val);
				if (ret) {
					u16 cr2_0_1 = readw(dev_config->reg +
							    I2C_LS_CR2_0_1);

					udelay(10);
					cr2_0_1 |= I2C_CR2_NACK_MASK;
					writew(cr2_0_1,
					       dev_config->reg +
					       I2C_LS_CR2_0_1);
				}
				writeb(1, dev_config->reg + I2C_LS_CR2_2);
			} while (readl(dev_config->reg + I2C_LS_SR) &
				 I2C_SR_RXNE_MASK);
		}
#endif
		writel(I2C_INT_RXNE_MASK, dev_config->reg + I2C_LS_ICR);
	}
	if (irq & I2C_INT_NACK_MASK) {
		writel(I2C_INT_NACK_MASK, dev_config->reg + I2C_LS_ICR);
		if (master_mode) {
			u16 cr2_0_1;

			dev_data->errs |= MASTER_NACK_RECEIVED;
			cr2_0_1 = readw(dev_config->reg + I2C_LS_CR2_0_1);
			cr2_0_1 |= I2C_CR2_STOP_MASK;
			writew(cr2_0_1, dev_config->reg + I2C_LS_CR2_0_1);
		}
	}
	if (irq & I2C_INT_STOP_MASK) {
		writel(I2C_INT_TXE_MASK | I2C_INT_RXNE_MASK | I2C_INT_STOP_MASK,
		       dev_config->reg + I2C_LS_IDR);
		writel(I2C_INT_STOP_MASK, dev_config->reg + I2C_LS_ICR);
		if (master_mode) {
			complete(&dev_data->master_complete_sem);
		}
#if IS_ENABLED(CONFIG_I2C_SLAVE)
		else if (dev_data->slave_cfg) {
			u8 val = 0;

			writel(I2C_SR_TXE_MASK, dev_config->reg + I2C_LS_SR);
			while (readl(dev_config->reg + I2C_LS_SR) &
			       I2C_SR_RXNE_MASK) {
				readb(dev_config->reg + I2C_LS_RXDR);
			}
			i2c_slave_event(dev_data->slave_cfg,
					I2C_SLAVE_STOP, &val);
		}
#endif
	}
	if (irq & I2C_INT_TC_MASK) {
		writel(I2C_INT_TCR_MASK | I2C_INT_TC_MASK,
		       dev_config->reg + I2C_LS_IDR);
		writel(I2C_INT_TC_MASK, dev_config->reg + I2C_LS_ICR);

		if (((dev_data->msg_curr + 1) ==
		     &dev_data->msg[dev_data->msg_num])) {
			u16 cr2_0_1 = readw(dev_config->reg +
					    I2C_LS_CR2_0_1);

			cr2_0_1 |= I2C_CR2_STOP_MASK;
			writew(cr2_0_1, dev_config->reg + I2C_LS_CR2_0_1);
		} else {
			dev_data->msg_curr++;
			dev_data->xfer_len = 0;
			dev_data->slave_addr = dev_data->msg_curr->addr;
			i2c_ls_start_or_reload(i2c, dev_data->slave_addr);
		}
	}
	if (irq & I2C_INT_TCR_MASK) {
		writel(I2C_INT_TCR_MASK | I2C_INT_TC_MASK,
		       dev_config->reg + I2C_LS_IDR);
		writel(I2C_INT_TCR_MASK, dev_config->reg + I2C_LS_ICR);

		if (dev_data->msg_curr->len == 0) {
			dev_data->msg_curr++;
			dev_data->xfer_len = 0;
			dev_data->slave_addr = dev_data->msg_curr->addr;
		}
		i2c_ls_start_or_reload(i2c, dev_data->slave_addr);
	}
	if (irq & I2C_INT_ADDR_MASK) {
		writel(I2C_INT_ADDR_MASK | I2C_INT_STOP_MASK,
		       dev_config->reg + I2C_LS_ICR);
#if IS_ENABLED(CONFIG_I2C_SLAVE)
		if (!master_mode) {
			u32 status = readl(dev_config->reg + I2C_LS_SR);

			if (status & I2C_SR_DIR_MASK) {
				u8 val = 0;
				int ret;

				ret = i2c_slave_event(dev_data->slave_cfg,
						      I2C_SLAVE_READ_REQUESTED,
						      &val);
				if (!ret) {
					writeb(val, dev_config->reg +
					       I2C_LS_TXDR);
					writel(I2C_INT_TXE_MASK |
					       I2C_INT_STOP_MASK |
					       I2C_INT_NACK_MASK |
					       I2C_INT_ERR_MASK,
					       dev_config->reg + I2C_LS_IER);
				}
			} else {
				u8 val = 0;
				int ret;

				ret = i2c_slave_event(dev_data->slave_cfg,
						      I2C_SLAVE_WRITE_REQUESTED,
						      &val);
				if (!ret) {
					writel(I2C_INT_RXNE_MASK |
					       I2C_INT_STOP_MASK |
					       I2C_INT_NACK_MASK |
					       I2C_INT_ERR_MASK,
					       dev_config->reg + I2C_LS_IER);
				} else {
					u16 cr2_0_1 = readw(dev_config->reg +
							    I2C_LS_CR2_0_1);

					cr2_0_1 |= I2C_CR2_NACK_MASK;
					writew(cr2_0_1,
					       dev_config->reg +
					       I2C_LS_CR2_0_1);
				}
			}
		}
#endif
	}
	if (irq & I2C_INT_ALERT_MASK) {
		dev_dbg(i2c->dev, "smbus alert\n");
	}
}

static irqreturn_t i2c_ls_isr(int irq, void *arg)
{
	struct i2c_ls_dev *i2c = arg;
	struct i2c_ls_data *dev_data = &i2c->data;
	struct i2c_ls_config *dev_config = &i2c->config;
	bool master_mode = (dev_data->msg_curr != NULL);
	unsigned long flags;

	spin_lock_irqsave(&dev_data->lock, flags);
	while (1) {
		u32 status = readl(dev_config->reg + I2C_LS_IFM);

		if (status == 0) {
			break;
		}
		i2c_ls_isr_error_handle(i2c, status);
		if (!(status & I2C_INT_ERR_MASK)) {
			i2c_ls_isr_normal_handle(i2c, status);
		} else if (master_mode) {
			complete(&dev_data->master_complete_sem);
		}
	}
	spin_unlock_irqrestore(&dev_data->lock, flags);

	return IRQ_HANDLED;
}

static int i2c_ls_transfer(struct i2c_ls_dev *i2c, struct i2c_msg *msgs,
			   int num_msgs)
{
	struct i2c_ls_config *dev_config = &i2c->config;
	struct i2c_ls_data *dev_data = &i2c->data;
	unsigned long flags;
	u16 slave_addr;
	u16 cr2_0_1;
	bool read;
	int ret = 0;
	int i;

	mutex_lock(&dev_data->bus_mutex);
	spin_lock_irqsave(&dev_data->lock, flags);
	for (i = 0; i < num_msgs; i++) {
		dev_data->msgs[i] = msgs[i];
	}
	slave_addr = dev_data->msgs[0].addr;
	dev_data->errs = 0;
	reinit_completion(&dev_data->master_complete_sem);
	i2c_reenable(i2c, true);
	writel(I2C_SR_TXE_MASK, dev_config->reg + I2C_LS_SR);
	writel(U32_MAX, dev_config->reg + I2C_LS_IDR);
	writel(U32_MAX, dev_config->reg + I2C_LS_ICR);
	writel(I2C_INT_STOP_MASK | I2C_INT_NACK_MASK | I2C_INT_ERR_MASK,
	       dev_config->reg + I2C_LS_IER);
	cr2_0_1 = (dev_data->msgs[0].flags & I2C_M_TEN) ?
		  I2C_CR2_SADD10_MASK |
		  (u16)slave_addr << I2C_CR2_SADD0_POS :
		  (u16)slave_addr << I2C_CR2_SADD1_7_POS;

	dev_data->msg_curr = dev_data->msg = dev_data->msgs;
	dev_data->msg_num = num_msgs;
	dev_data->slave_addr = slave_addr;
	dev_data->xfer_len = 0;
	read = (dev_data->msg_curr->flags & I2C_M_RD) != 0;

	dev_data->quick_command = (dev_data->msg_curr->len == 0);
	if (dev_data->quick_command) {
		u8 cr2_3 = readb(dev_config->reg + I2C_LS_CR2_3);

		if (read) {
			cr2_3 |= 0x30;
		} else {
			cr2_3 &= ~0x30;
		}
		writeb(cr2_3, dev_config->reg + I2C_LS_CR2_3);
		writew(cr2_0_1 | I2C_CR2_START_MASK | I2C_CR2_STOP_MASK,
		       dev_config->reg + I2C_LS_CR2_0_1);
	} else {
		i2c_ls_start_or_reload(i2c, dev_data->slave_addr);
	}
	spin_unlock_irqrestore(&dev_data->lock, flags);

	if (!wait_for_completion_timeout(&dev_data->master_complete_sem,
					 msecs_to_jiffies(I2C_LS_BUS_TIMEOUT_MS))) {
		spin_lock_irqsave(&dev_data->lock, flags);
		dev_data->errs |= I2C_BUS_TIMOUT;
		spin_unlock_irqrestore(&dev_data->lock, flags);
		dev_err(i2c->dev, "i2c bus timeout\n");
	}

	spin_lock_irqsave(&dev_data->lock, flags);
	if (dev_data->errs) {
		ret = -EIO;
		if ((dev_data->errs & MASTER_NACK_RECEIVED) ==
		    MASTER_NACK_RECEIVED) {
			dev_dbg(i2c->dev, "err: %#x\n", dev_data->errs);
		} else {
			dev_err(i2c->dev, "err: %#x\n", dev_data->errs);
		}
	}
	if (dev_data->quick_command) {
		u8 cr2_3 = readb(dev_config->reg + I2C_LS_CR2_3);

		cr2_3 &= ~0x30;
		writeb(cr2_3, dev_config->reg + I2C_LS_CR2_3);
	}
	writel(U32_MAX, dev_config->reg + I2C_LS_IDR);
	i2c_reenable(i2c, false);
#if IS_ENABLED(CONFIG_I2C_SLAVE)
	if (dev_data->slave_cfg) {
		writel(I2C_INT_ADDR_MASK, dev_config->reg + I2C_LS_IER);
	}
#endif
	dev_data->msg_curr = NULL;
	spin_unlock_irqrestore(&dev_data->lock, flags);
	mutex_unlock(&dev_data->bus_mutex);

	return ret;
}

static int i2c_runtime_configure(struct i2c_ls_dev *i2c, u32 config)
{
	struct i2c_ls_data *dev_data = &i2c->data;

	dev_data->config = config;
	return 0;
}

static int i2c_ls_master_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs,
			      int num)
{
	struct i2c_ls_dev *i2c = i2c_get_adapdata(adap);
	int ret;

	if (num <= 0 || num > I2C_LS_MSG_MAX_NUM) {
		return -EOPNOTSUPP;
	}
	ret = i2c_ls_transfer(i2c, msgs, num);
	return ret < 0 ? ret : num;
}

static u32 i2c_ls_functionality(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL | I2C_FUNC_10BIT_ADDR;
}

#if IS_ENABLED(CONFIG_I2C_SLAVE)
static int i2c_ls_target_register(struct i2c_ls_dev *i2c,
				  struct i2c_client *target_cfg)
{
	struct i2c_ls_config *dev_config = &i2c->config;
	struct i2c_ls_data *dev_data = &i2c->data;
	unsigned long flags;

	mutex_lock(&dev_data->bus_mutex);
	spin_lock_irqsave(&dev_data->lock, flags);
	dev_data->slave_cfg = target_cfg;
	if (target_cfg->flags & I2C_CLIENT_TEN) {
		writel(I2C_OAR1_OA1EN_MASK | I2C_OAR1_OA1MODE_MASK |
		       (u32)target_cfg->addr << I2C_OAR1_OA10_POS,
		       dev_config->reg + I2C_LS_OAR1);
	} else {
		writel(I2C_OAR1_OA1EN_MASK |
		       (u32)target_cfg->addr << I2C_OAR1_OA11_7_POS,
		       dev_config->reg + I2C_LS_OAR1);
	}
	writel(I2C_INT_ADDR_MASK, dev_config->reg + I2C_LS_IER);
	spin_unlock_irqrestore(&dev_data->lock, flags);
	mutex_unlock(&dev_data->bus_mutex);

	return 0;
}

static int i2c_ls_target_unregister(struct i2c_ls_dev *i2c,
				    struct i2c_client *target_cfg)
{
	struct i2c_ls_config *dev_config = &i2c->config;
	struct i2c_ls_data *dev_data = &i2c->data;
	unsigned long flags;

	mutex_lock(&dev_data->bus_mutex);
	spin_lock_irqsave(&dev_data->lock, flags);
	writel(U32_MAX, dev_config->reg + I2C_LS_IDR);
	writel(U32_MAX, dev_config->reg + I2C_LS_ICR);
	writel(0, dev_config->reg + I2C_LS_OAR1);
	dev_data->slave_cfg = NULL;
	spin_unlock_irqrestore(&dev_data->lock, flags);
	mutex_unlock(&dev_data->bus_mutex);

	return 0;
}

static int i2c_ls_reg_slave(struct i2c_client *client)
{
	struct i2c_ls_dev *i2c = i2c_get_adapdata(client->adapter);

	return i2c_ls_target_register(i2c, client);
}

static int i2c_ls_unreg_slave(struct i2c_client *client)
{
	struct i2c_ls_dev *i2c = i2c_get_adapdata(client->adapter);

	return i2c_ls_target_unregister(i2c, client);
}
#endif

static const struct i2c_algorithm i2c_ls_algorithm = {
	.master_xfer = i2c_ls_master_xfer,
	.functionality = i2c_ls_functionality,
#if IS_ENABLED(CONFIG_I2C_SLAVE)
	.reg_slave = i2c_ls_reg_slave,
	.unreg_slave = i2c_ls_unreg_slave,
#endif
};

static int i2c_ls_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev_of_node(dev);
	struct i2c_ls_dev *i2c;
	struct i2c_adapter *adap;
	u32 bus_freq = I2C_LS_DEF_FREQ;
	u32 clock_freq;
	u32 clk_rate;
	u32 scl_overhead_ns = I2C_LS_SCL_OVERHEAD_NS;
	u8 cr2_3;
	int ret;

	i2c = devm_kzalloc(dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c) {
		return -ENOMEM;
	}
	i2c->dev = dev;
	platform_set_drvdata(pdev, i2c);

	i2c->config.reg = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(i2c->config.reg)) {
		return PTR_ERR(i2c->config.reg);
	}

	i2c->config.irq = platform_get_irq(pdev, 0);
	if (i2c->config.irq < 0) {
		return i2c->config.irq;
	}

	if (of_property_read_u32(np, "clock-frequency", &clock_freq)) {
		return -EINVAL;
	}
	if (!clock_freq) {
		return -EINVAL;
	}
	of_property_read_u32(np, "bus-frequency", &bus_freq);
	if (!bus_freq) {
		return -EINVAL;
	}
	i2c->config.init_bus_frequency = bus_freq;
	of_property_read_u32(np, "scl-overhead-ns", &scl_overhead_ns);
	i2c->config.scl_overhead_ns = scl_overhead_ns;

	i2c->config.clk = devm_clk_get(dev, "apb");
	if (IS_ERR(i2c->config.clk)) {
		return PTR_ERR(i2c->config.clk);
	}
	clk_rate = clk_get_rate(i2c->config.clk);
	if (!clk_rate) {
		return -EINVAL;
	}
	if (clk_rate != clock_freq) {
		dev_warn(dev, "clock-frequency %u does not match apb clock %u\n",
			 clock_freq, clk_rate);
	}
	i2c->config.clock_frequency = clk_rate;

	i2c->config.rst = devm_reset_control_get_exclusive(dev, "i2c");
	if (IS_ERR(i2c->config.rst)) {
		return PTR_ERR(i2c->config.rst);
	}

	ret = ls2010_clk_gate_force(i2c->config.clk, false);
	if (ret) {
		dev_err(dev, "failed to force off apb clock: %d\n", ret);
		return ret;
	}
	ret = reset_control_assert(i2c->config.rst);
	if (ret) {
		dev_err(dev, "failed to assert i2c reset: %d\n", ret);
		return ret;
	}
	ret = reset_control_deassert(i2c->config.rst);
	if (ret) {
		dev_err(dev, "failed to deassert i2c reset: %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(i2c->config.clk);
	if (ret) {
		dev_err(dev, "failed to enable apb clock: %d\n", ret);
		return ret;
	}

	mutex_init(&i2c->data.bus_mutex);
	spin_lock_init(&i2c->data.lock);
	init_completion(&i2c->data.master_complete_sem);

	i2c_reenable(i2c, false);
	cr2_3 = readb(i2c->config.reg + I2C_LS_CR2_3);
	cr2_3 |= I2C_CR2_3_SLV_NBYTES_UPD;
	writeb(cr2_3, i2c->config.reg + I2C_LS_CR2_3);
	writel(U32_MAX, i2c->config.reg + I2C_LS_IDR);
	writel(U32_MAX, i2c->config.reg + I2C_LS_ICR);
	ret = i2c_runtime_configure(i2c, i2c->config.init_bus_frequency);
	if (ret) {
		return ret;
	}

	ret = devm_request_irq(dev, i2c->config.irq, i2c_ls_isr, 0,
			       dev_name(dev), i2c);
	if (ret) {
		return ret;
	}

	adap = &i2c->adapter;
	i2c_set_adapdata(adap, i2c);
	adap->owner = THIS_MODULE;
	adap->algo = &i2c_ls_algorithm;
	adap->dev.of_node = np;
	adap->dev.parent = dev;
	snprintf(adap->name, sizeof(adap->name), "Linkedsemi LS2010 I2C adapter");

	ret = devm_i2c_add_adapter(dev, adap);
	if (ret) {
		return ret;
	}

	return 0;
}

static const struct of_device_id i2c_ls_of_match[] = {
	{ .compatible = "linkedsemi,ls2010-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, i2c_ls_of_match);

static struct platform_driver i2c_ls_driver = {
	.probe = i2c_ls_probe,
	.driver = {
		.name = "i2c-linkedsemi",
		.of_match_table = i2c_ls_of_match,
	},
};
module_platform_driver(i2c_ls_driver);

MODULE_DESCRIPTION("Linkedsemi LS2010 I2C controller driver");
MODULE_LICENSE("GPL");
