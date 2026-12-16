// SPDX-License-Identifier: GPL-2.0
/*
 * OTBN userspace engine driver.
 *
 * OTBN is a single, exclusive crypto coprocessor: it executes firmware loaded
 * into IMEM over data in DMEM and reports completion through STATUS/INTR.
 * Because the algorithm choice belongs to userspace, firmware and data are
 * supplied through this interface. The driver serializes every command and
 * wipes DMEM on close so key material does not outlive a session.
 */

#include <linux/atomic.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/random.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <uapi/linux/linkedsemi-otbn.h>

#define DRV_NAME		"linkedsemi-otbn"
#define DEV_NAME		"otbn"

/* Register block, offsets relative to the mapped base. */
#define OTBN_REG_INTR_STATE	0x00
#define OTBN_REG_INTR_ENABLE	0x04
#define OTBN_REG_CMD		0x10
#define OTBN_REG_STATUS		0x18
#define OTBN_REG_ERR_BITS	0x1c

/* Instruction and data memory windows within the same mapping. */
#define OTBN_IMEM_OFF		0x4000
#define OTBN_IMEM_SIZE		0x2000
#define OTBN_DMEM_OFF		0x8000
#define OTBN_DMEM_SIZE		0x0c00

#define OTBN_INTR_DONE		BIT(0)
#define OTBN_INTR_EN		BIT(0)

#define OTBN_DEFAULT_TIMEOUT_MS	15000
#define OTBN_MAX_TIMEOUT_MS	600000
#define OTBN_POLL_US		100
#define OTBN_WAIT_SLICE_MS	10

/*
 * cpu0_sys_cfg registers carrying the OTBN entropy/OTP handshake. The
 * engine raises OTBN_CFG_RO_*_REQ while it needs entropy; the driver answers
 * with get_random_u32().
 */
#define CPU0_CFG_SIZE		0x1000
#define CPU0_CFG_REG1		0x178
#define CPU0_CFG_REG2		0x17c
#define CPU0_CFG_OTBN_AHB_CLK	BIT(29)
#define CPU0_CFG_OTBN_EDN_CLK	BIT(27)
#define CPU0_CFG_OTBN_OTP_CLK	BIT(15)

#define OTBN_CFG_RW		0x23c
#define OTBN_CFG_RO		0x240
#define OTBN_INTR_MASK		0x244
#define OTBN_INTR_CLR		0x248
#define EDN_RND_BUS		0x254
#define EDN_URND_BUS		0x258
#define OTBN_OTP_KEY_0		0x264
#define OTBN_OTP_KEY_1		0x268
#define OTBN_OTP_KEY_2		0x26c
#define OTBN_OTP_KEY_3		0x270

#define OTBN_CFG_RO_RND_REQ	BIT(12)
#define OTBN_CFG_RO_URND_REQ	BIT(13)
#define OTBN_CFG_RO_OTP_REQ	BIT(14)

#define OTBN_CFG_RW_RND_ACK	BIT(8)
#define OTBN_CFG_RW_RND_FIPS	BIT(9)
#define OTBN_CFG_RW_URND_ACK	BIT(10)
#define OTBN_CFG_RW_URND_FIPS	BIT(11)
#define OTBN_CFG_RW_OTP_ACK	BIT(12)
#define OTBN_CFG_RW_OTP_SEED_VALID	BIT(13)

/* Per-call word limit so a stuck request line cannot hold the CPU. */
#define OTBN_ENTROPY_BURST	4096

#define OTBN_INTR_RND		BIT(8)
#define OTBN_INTR_URND		BIT(9)
#define OTBN_INTR_OTP		BIT(10)

static unsigned long sysc_base;
module_param(sysc_base, ulong, 0444);
MODULE_PARM_DESC(sysc_base, "cpu0_sys_cfg base; used when the DT property is absent");

struct otbn_dev {
	void __iomem		*base;
	void __iomem		*sysc;
	struct device		*dev;
	struct miscdevice	misc;
	struct mutex		lock;	/* serializes the single engine */
	spinlock_t		sysc_lock;	/* protects cpu0_sys_cfg accesses */
	struct completion	done;
	atomic_t		armed;	/* a command is waiting for DONE */
	atomic_t		opened;	/* one session keeps firmware state coherent */
	int			irq;
	int			irq_sysc;
};

static inline u32 otbn_readl(struct otbn_dev *otbn, u32 off)
{
	return ioread32(otbn->base + off);
}

static inline void otbn_writel(struct otbn_dev *otbn, u32 off, u32 val)
{
	iowrite32(val, otbn->base + off);
}

static irqreturn_t otbn_irq(int irq, void *data)
{
	struct otbn_dev *otbn = data;

	if (otbn_readl(otbn, OTBN_REG_INTR_STATE) & OTBN_INTR_DONE) {
		otbn_writel(otbn, OTBN_REG_INTR_STATE, OTBN_INTR_DONE);
		if (atomic_xchg(&otbn->armed, 0))
			complete(&otbn->done);
	}

	return IRQ_HANDLED;
}

/* Caller holds sysc_lock. ACK bits are write-1-to-clear pulses. */
static void otbn_cfg_rw_set(struct otbn_dev *otbn, u32 bits)
{
	u32 v = ioread32(otbn->sysc + OTBN_CFG_RW);

	iowrite32(v | bits, otbn->sysc + OTBN_CFG_RW);
}

/*
 * Feed one entropy channel until its level-held request deasserts or the
 * per-call burst limit is reached.
 */
static int otbn_feed_channel(struct otbn_dev *otbn, u32 req_bit, u32 bus,
			     u32 ack_bit, u32 fips_bit)
{
	int n;

	for (n = 0; n < OTBN_ENTROPY_BURST; n++) {
		if (!(ioread32(otbn->sysc + OTBN_CFG_RO) & req_bit))
			break;
		iowrite32(get_random_u32(), otbn->sysc + bus);
		/* OTBN_CFG_RW_*_ACK is write-1-to-clear; writing 1 pulses ACK. */
		otbn_cfg_rw_set(otbn, ack_bit | fips_bit);
	}
	return n;
}

/*
 * Answer the OTBN entropy/OTP handshake with words from the kernel RNG,
 * acknowledging each word and marking it FIPS-valid. Serialized against the
 * sysc IRQ and the polling paths.
 */
static int otbn_service_entropy(struct otbn_dev *otbn)
{
	unsigned long flags;
	int fed = 0;
	u32 ro;

	if (!otbn->sysc)
		return 0;

	spin_lock_irqsave(&otbn->sysc_lock, flags);
	ro = ioread32(otbn->sysc + OTBN_CFG_RO);

	if (ro & OTBN_CFG_RO_RND_REQ) {
		fed += otbn_feed_channel(otbn, OTBN_CFG_RO_RND_REQ,
					 EDN_RND_BUS, OTBN_CFG_RW_RND_ACK,
					 OTBN_CFG_RW_RND_FIPS);
		iowrite32(OTBN_INTR_RND, otbn->sysc + OTBN_INTR_CLR);
	}
	if (ro & OTBN_CFG_RO_URND_REQ) {
		fed += otbn_feed_channel(otbn, OTBN_CFG_RO_URND_REQ,
					 EDN_URND_BUS, OTBN_CFG_RW_URND_ACK,
					 OTBN_CFG_RW_URND_FIPS);
		iowrite32(OTBN_INTR_URND, otbn->sysc + OTBN_INTR_CLR);
	}
	if (ro & OTBN_CFG_RO_OTP_REQ) {
		iowrite32(get_random_u32(), otbn->sysc + OTBN_OTP_KEY_0);
		iowrite32(get_random_u32(), otbn->sysc + OTBN_OTP_KEY_1);
		iowrite32(get_random_u32(), otbn->sysc + OTBN_OTP_KEY_2);
		iowrite32(get_random_u32(), otbn->sysc + OTBN_OTP_KEY_3);
		otbn_cfg_rw_set(otbn, OTBN_CFG_RW_OTP_SEED_VALID);
		otbn_cfg_rw_set(otbn, OTBN_CFG_RW_OTP_ACK);
		iowrite32(OTBN_INTR_OTP, otbn->sysc + OTBN_INTR_CLR);
		fed++;
	}
	spin_unlock_irqrestore(&otbn->sysc_lock, flags);
	return fed;
}

/* Entropy/OTP requests are level interrupts; this handler must not sleep. */
static irqreturn_t otbn_sysc_irq(int irq, void *data)
{
	struct otbn_dev *otbn = data;

	otbn_service_entropy(otbn);
	return IRQ_HANDLED;
}

/*
 * Wait for command completion. Without a completion IRQ, DONE or an observed
 * busy-to-idle transition marks completion; STATUS is then polled to idle
 * because DONE may assert before STATUS clears. Entropy is also serviced
 * here so a missing sysc IRQ cannot stall the engine.
 */
static int otbn_wait_idle(struct otbn_dev *otbn, u32 timeout_ms)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);

	if (otbn->irq) {
		while (!wait_for_completion_timeout(&otbn->done,
						    msecs_to_jiffies(OTBN_WAIT_SLICE_MS))) {
			otbn_service_entropy(otbn);
			if (time_after(jiffies, deadline))
				return -ETIMEDOUT;
		}
	} else {
		bool saw_busy = false;

		for (;;) {
			u32 status = otbn_readl(otbn, OTBN_REG_STATUS);
			u32 intr = otbn_readl(otbn, OTBN_REG_INTR_STATE);
			int fed;

			if (status)
				saw_busy = true;
			if ((intr & OTBN_INTR_DONE) || (saw_busy && !status)) {
				otbn_writel(otbn, OTBN_REG_INTR_STATE,
					    OTBN_INTR_DONE);
				break;
			}

			fed = otbn_service_entropy(otbn);
			if (time_after(jiffies, deadline))
				return -ETIMEDOUT;
			if (!fed)
				usleep_range(OTBN_POLL_US, OTBN_POLL_US * 2);
		}
	}

	for (;;) {
		int fed;

		if (otbn_readl(otbn, OTBN_REG_STATUS) == 0)
			return 0;

		fed = otbn_service_entropy(otbn);
		if (time_after(jiffies, deadline))
			return -ETIMEDOUT;
		if (!fed)
			usleep_range(OTBN_POLL_US, OTBN_POLL_US * 2);
	}
}

/*
 * Recover an engine left busy by an earlier command. Polls STATUS because
 * no armed completion exists here.
 */
static int otbn_recover_idle(struct otbn_dev *otbn, u32 timeout_ms)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(timeout_ms);

	for (;;) {
		int fed;

		if (otbn_readl(otbn, OTBN_REG_STATUS) == 0)
			return 0;

		fed = otbn_service_entropy(otbn);

		if (time_after(jiffies, timeout))
			return -ETIMEDOUT;

		if (!fed)
			msleep(20);
	}
}

static int otbn_run_cmd(struct otbn_dev *otbn, u32 cmd, u32 timeout_ms,
			u32 *status_out, u32 *err_out)
{
	u32 err;
	int ret;

	if (otbn_readl(otbn, OTBN_REG_STATUS) != 0) {
		ret = otbn_recover_idle(otbn, 2000);
		if (ret) {
			if (status_out)
				*status_out = otbn_readl(otbn, OTBN_REG_STATUS);
			if (err_out)
				*err_out = otbn_readl(otbn, OTBN_REG_ERR_BITS);
			dev_warn(otbn->dev,
				 "OTBN not idle (STATUS=0x%x): %d\n",
				 otbn_readl(otbn, OTBN_REG_STATUS), ret);
			return ret;
		}
	}

	otbn_writel(otbn, OTBN_REG_INTR_STATE, OTBN_INTR_DONE);
	reinit_completion(&otbn->done);
	/*
	 * ERR_BITS is sticky until written 0.  Clear it so this command's
	 * completion check never reports an earlier job's error.
	 */
	otbn_writel(otbn, OTBN_REG_ERR_BITS, 0);
	if (otbn->irq)
		otbn_writel(otbn, OTBN_REG_INTR_ENABLE, OTBN_INTR_EN);

	atomic_set(&otbn->armed, 1);
	otbn_writel(otbn, OTBN_REG_CMD, cmd);

	ret = otbn_wait_idle(otbn, timeout_ms);
	atomic_set(&otbn->armed, 0);
	if (status_out)
		*status_out = otbn_readl(otbn, OTBN_REG_STATUS);

	err = otbn_readl(otbn, OTBN_REG_ERR_BITS);
	if (err_out)
		*err_out = err;

	if (ret)
		return ret;
	if (err) {
		dev_warn(otbn->dev, "OTBN cmd 0x%x: ERR_BITS=0x%x\n", cmd,
			 err);
		return -EIO;
	}

	return 0;
}

static int otbn_xfer(struct otbn_dev *otbn, const struct otbn_xfer *xfer,
		     u32 mem_off, u32 mem_size, bool to_dev)
{
	u8 *buf;
	u32 i;
	int ret = 0;

	if ((xfer->offset | xfer->len) & 3)
		return -EINVAL;
	if (xfer->offset > mem_size || xfer->len > mem_size - xfer->offset)
		return -EINVAL;
	if (otbn_readl(otbn, OTBN_REG_STATUS) != 0)
		return -EBUSY;
	if (!xfer->len)
		return 0;

	buf = kmalloc(xfer->len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	if (to_dev) {
		if (copy_from_user(buf, u64_to_user_ptr(xfer->buf), xfer->len)) {
			ret = -EFAULT;
			goto out;
		}
		for (i = 0; i < xfer->len; i += 4) {
			u32 val;

			memcpy(&val, buf + i, sizeof(val));
			otbn_writel(otbn, mem_off + xfer->offset + i, val);
		}
	} else {
		for (i = 0; i < xfer->len; i += 4) {
			u32 val = otbn_readl(otbn, mem_off + xfer->offset + i);

			memcpy(buf + i, &val, sizeof(val));
		}
		if (copy_to_user(u64_to_user_ptr(xfer->buf), buf, xfer->len))
			ret = -EFAULT;
	}

out:
	kfree_sensitive(buf);
	return ret;
}

static long otbn_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct otbn_dev *otbn = file->private_data;
	void __user *uarg = (void __user *)arg;
	long ret = 0;

	mutex_lock(&otbn->lock);

	switch (cmd) {
	case OTBN_IOC_LOAD_IMEM:
	case OTBN_IOC_LOAD_DMEM:
	case OTBN_IOC_READ_DMEM: {
		struct otbn_xfer xfer;
		u32 off, size;
		bool to_dev;

		if (copy_from_user(&xfer, uarg, sizeof(xfer))) {
			ret = -EFAULT;
			break;
		}

		if (cmd == OTBN_IOC_LOAD_IMEM) {
			off = OTBN_IMEM_OFF;
			size = OTBN_IMEM_SIZE;
			to_dev = true;
		} else {
			off = OTBN_DMEM_OFF;
			size = OTBN_DMEM_SIZE;
			to_dev = cmd == OTBN_IOC_LOAD_DMEM;
		}

		ret = otbn_xfer(otbn, &xfer, off, size, to_dev);
		break;
	}
	case OTBN_IOC_EXEC: {
		struct otbn_exec exec;
		u32 timeout;

		if (copy_from_user(&exec, uarg, sizeof(exec))) {
			ret = -EFAULT;
			break;
		}

		timeout = exec.timeout_ms ? exec.timeout_ms :
					    OTBN_DEFAULT_TIMEOUT_MS;
		timeout = clamp(timeout, 1U, OTBN_MAX_TIMEOUT_MS);

		ret = otbn_run_cmd(otbn, exec.cmd, timeout, &exec.status,
				   &exec.err_bits);
		if (copy_to_user(uarg, &exec, sizeof(exec))) {
			if (!ret)
				ret = -EFAULT;
		}
		break;
	}
	case OTBN_IOC_WIPE_DMEM:
		ret = otbn_run_cmd(otbn, OTBN_CMD_SEC_WIPE_DMEM,
				   OTBN_DEFAULT_TIMEOUT_MS, NULL, NULL);
		break;
	case OTBN_IOC_WIPE_IMEM:
		ret = otbn_run_cmd(otbn, OTBN_CMD_SEC_WIPE_IMEM,
				   OTBN_DEFAULT_TIMEOUT_MS, NULL, NULL);
		break;
	case OTBN_IOC_GET_STATUS: {
		struct otbn_status_regs st = {
			.status = otbn_readl(otbn, OTBN_REG_STATUS),
			.err_bits = otbn_readl(otbn, OTBN_REG_ERR_BITS),
			.intr_state = otbn_readl(otbn, OTBN_REG_INTR_STATE),
		};

		if (copy_to_user(uarg, &st, sizeof(st)))
			ret = -EFAULT;
		break;
	}
	default:
		ret = -ENOTTY;
		break;
	}

	mutex_unlock(&otbn->lock);
	return ret;
}

static int otbn_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct otbn_dev *otbn = container_of(misc, struct otbn_dev, misc);

	if (atomic_cmpxchg(&otbn->opened, 0, 1))
		return -EBUSY;

	file->private_data = otbn;

	return 0;
}

static int otbn_release(struct inode *inode, struct file *file)
{
	struct otbn_dev *otbn = file->private_data;
	int ret;

	mutex_lock(&otbn->lock);
	ret = otbn_run_cmd(otbn, OTBN_CMD_SEC_WIPE_DMEM,
			   OTBN_DEFAULT_TIMEOUT_MS, NULL, NULL);
	mutex_unlock(&otbn->lock);

	if (ret)
		dev_warn(otbn->dev, "DMEM wipe failed: %d\n", ret);

	atomic_set(&otbn->opened, 0);

	return 0;
}

static const struct file_operations otbn_fops = {
	.owner		= THIS_MODULE,
	.open		= otbn_open,
	.release	= otbn_release,
	.unlocked_ioctl	= otbn_ioctl,
};

static void otbn_quiesce(struct otbn_dev *otbn)
{
	unsigned long flags;
	u32 v;

	otbn_writel(otbn, OTBN_REG_INTR_ENABLE, 0);
	atomic_set(&otbn->armed, 0);
	if (!otbn->sysc)
		return;

	spin_lock_irqsave(&otbn->sysc_lock, flags);
	v = ioread32(otbn->sysc + OTBN_INTR_MASK);
	iowrite32(v & ~(OTBN_INTR_RND | OTBN_INTR_URND | OTBN_INTR_OTP),
		  otbn->sysc + OTBN_INTR_MASK);
	spin_unlock_irqrestore(&otbn->sysc_lock, flags);
}

static int otbn_probe(struct platform_device *pdev)
{
	struct otbn_dev *otbn;
	bool have_sysc = false;
	int ret;

	otbn = devm_kzalloc(&pdev->dev, sizeof(*otbn), GFP_KERNEL);
	if (!otbn)
		return -ENOMEM;

	otbn->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(otbn->base))
		return PTR_ERR(otbn->base);

	otbn->dev = &pdev->dev;
	mutex_init(&otbn->lock);
	spin_lock_init(&otbn->sysc_lock);
	init_completion(&otbn->done);
	atomic_set(&otbn->armed, 0);
	atomic_set(&otbn->opened, 0);

	otbn->irq = platform_get_irq_byname_optional(pdev, "otbn");
	if (otbn->irq == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (otbn->irq < 0) {
		dev_info(&pdev->dev, "no IRQ, polling completion\n");
		otbn->irq = 0;
	}

	otbn->irq_sysc = platform_get_irq_byname_optional(pdev, "otbn-sysc");
	if (otbn->irq_sysc == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (otbn->irq_sysc < 0)
		otbn->irq_sysc = 0;

	{
		u32 base;
		u32 v;

		if (of_property_read_u32(pdev->dev.of_node,
					 "linkedsemi,sysc-base", &base))
			base = (u32)sysc_base;

		if (base) {
			otbn->sysc = devm_ioremap(&pdev->dev, base,
						  CPU0_CFG_SIZE);
			if (!otbn->sysc)
				return -ENOMEM;
			have_sysc = true;

			/* Enable the OTBN AHB and EDN/OTP APB clock gates. */
			spin_lock_irq(&otbn->sysc_lock);
			v = ioread32(otbn->sysc + CPU0_CFG_REG1);
			iowrite32(v | CPU0_CFG_OTBN_AHB_CLK,
				  otbn->sysc + CPU0_CFG_REG1);
			v = ioread32(otbn->sysc + CPU0_CFG_REG2);
			iowrite32(v | CPU0_CFG_OTBN_EDN_CLK |
				  CPU0_CFG_OTBN_OTP_CLK,
				  otbn->sysc + CPU0_CFG_REG2);
			spin_unlock_irq(&otbn->sysc_lock);
		} else {
			otbn->irq_sysc = 0;
			dev_info(&pdev->dev,
				 "no sysc base (DT or module param); OTBN entropy not serviced\n");
		}
	}

	if (otbn->irq_sysc > 0) {
		ret = devm_request_irq(&pdev->dev, otbn->irq_sysc,
				       otbn_sysc_irq, 0, DRV_NAME "-sysc",
				       otbn);
		if (ret)
			return ret;
	}

	if (have_sysc) {
		u32 v;

		/*
		 * OTBN_INTR_MASK is an active-high enable mask (1 = deliver)
		 * with reset value 0.
		 */
		spin_lock_irq(&otbn->sysc_lock);
		v = ioread32(otbn->sysc + OTBN_INTR_MASK);
		if (otbn->irq_sysc > 0)
			v |= OTBN_INTR_RND | OTBN_INTR_URND | OTBN_INTR_OTP;
		else
			v &= ~(OTBN_INTR_RND | OTBN_INTR_URND | OTBN_INTR_OTP);
		iowrite32(v, otbn->sysc + OTBN_INTR_MASK);
		spin_unlock_irq(&otbn->sysc_lock);
	}

	if (otbn->irq > 0) {
		ret = devm_request_irq(&pdev->dev, otbn->irq, otbn_irq, 0,
				       DRV_NAME, otbn);
		if (ret)
			goto err_quiesce;
	}

	if (have_sysc) {
		if (otbn_readl(otbn, OTBN_REG_STATUS) != 0) {
			dev_info(&pdev->dev,
				 "OTBN busy at probe (STATUS=0x%x), servicing entropy\n",
				 otbn_readl(otbn, OTBN_REG_STATUS));
			ret = otbn_recover_idle(otbn, 2000);
			if (ret)
				goto err_quiesce;
		}
		dev_info(&pdev->dev, "OTBN STATUS=0x%x\n",
			 otbn_readl(otbn, OTBN_REG_STATUS));
	}

	otbn->misc.minor = MISC_DYNAMIC_MINOR;
	otbn->misc.name = DEV_NAME;
	otbn->misc.fops = &otbn_fops;
	otbn->misc.parent = &pdev->dev;

	ret = misc_register(&otbn->misc);
	if (ret)
		goto err_quiesce;

	platform_set_drvdata(pdev, otbn);
	dev_info(&pdev->dev, "OTBN ready (irq %d, sysc irq %d)\n",
		 otbn->irq, otbn->irq_sysc);

	return 0;

err_quiesce:
	otbn_quiesce(otbn);
	return ret;
}

static void otbn_remove(struct platform_device *pdev)
{
	struct otbn_dev *otbn = platform_get_drvdata(pdev);

	misc_deregister(&otbn->misc);
	otbn_quiesce(otbn);
	platform_set_drvdata(pdev, NULL);
}

static const struct of_device_id otbn_of_match[] = {
	{ .compatible = "linkedsemi,otbn" },
	{ }
};
MODULE_DEVICE_TABLE(of, otbn_of_match);

static struct platform_driver otbn_driver = {
	.probe	= otbn_probe,
	.remove	= otbn_remove,
	.driver	= {
		.name		= DRV_NAME,
		.of_match_table	= otbn_of_match,
	},
};
module_platform_driver(otbn_driver);

MODULE_DESCRIPTION("LinkedSemi OTBN userspace engine driver");
MODULE_LICENSE("GPL");
