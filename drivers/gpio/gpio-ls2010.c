// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/driver.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/linkedsemi/sysc.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#define LS_GPIO_O		0x0c8
#define LS_GPIO_OE		0x0ec
#define LS_GPIO_I		0x110
#define LS_GPIO_IE		0x134

#define LS_INTR_SEL		0x2d0
#define LS_INTR_SEL_SRC_MASK	(BIT(1) | BIT(0))
#define LS_INTR_SEL_SRC_VALUE	BIT(1)

#define LS_INTR1_MSK_BASE	0x3f4
#define LS_INTR1_CLR_BASE	0x43c
#define LS_INTR1_STT_BASE	0x4cc

#define LS_EDGE_RISING		BIT(0)
#define LS_EDGE_FALLING		BIT(1)
#define LS_EDGE_BIT_SHIFT	8

#define LS_GRP_STRIDE		0x4
#define LS_GPIO_NR_GROUPS	9
#define LS_GPIO_NPINS		254
#define LS_INTR1_NR_REGS	18
#define LS_INTR1_HALF_SHIFT	16
#define LS_INTR1_NR_PORTS	34
#define LS_GPIOAIO4_OFFSET	250
#define LS_GPJTAGMS_ODE		0x19c
#define LS_GPEYZ_AE		0x514
#define LS_GPIOAIO4_BIT		BIT(9)
#define LS_GPIOAIO4_AE		BIT(20)

struct ls_gpio_group {
	u8 base;
	u8 ngpio;
};

/*
 * Linear 254-pin buckets. The nine buckets match the nine GPIO data
 * register banks in LS2010PIX User Manual V0.7 section 3.24, from
 * gpabcd_o (0xc8, 3.24.2.43) through gpyzeeff_o (0xe0, 3.24.2.49),
 * gpaabbccdd_o (0xe4, 3.24.2.50) and gpjtagms_o (0xe8, 3.24.2.51).
 * Bucket bases and sizes follow the vendor 254-pin GPIO pin-mapping
 * table and RTL bank definitions.
 */
static const struct ls_gpio_group ls_groups[LS_GPIO_NR_GROUPS] = {
	{   0, 32 },
	{  32, 28 },
	{  60, 32 },
	{  92, 32 },
	{ 124, 32 },
	{ 156, 32 },
	{ 188, 28 },
	{ 216, 25 },
	{ 241, 13 },
};

struct ls_grp67_remap {
	u8 from_grp;
	u8 from_start;
	u8 from_end;
	u8 to_grp;
	s8 delta;
};

/*
 * Buckets 6 and 7 span hardware register groups 6 and 7: bucket 6 holds
 * Y, Z, EE, FF plus part of AA..DD, while bucket 7 holds the remainder.
 * Each entry maps driver bucket from_grp local offsets from_start..from_end
 * to hardware group to_grp at bit (local + delta), matching the vendor
 * 254-pin mapping table and the gpyzeeff_o (0xe0) and gpaabbccdd_o (0xe4)
 * bit fields in LS2010PIX User Manual V0.7 sections 3.24.2.49 and
 * 3.24.2.50. The manual documents no separate remap erratum or 254-pin
 * table; this table follows the vendor pin-mapping and RTL definition
 * for register groups 6 and 7.
 */
static const struct ls_grp67_remap ls_grp67_remap[] = {
	{ 6, 16, 27, 7, -16 },
	{ 7,  0, 12, 7,  12 },
	{ 7, 13, 20, 6,   3 },
	{ 7, 21, 24, 6,   3 },
};

static void ls_pin_to_group(unsigned int offset, unsigned int *grp,
			    unsigned int *bit)
{
	int i;

	for (i = LS_GPIO_NR_GROUPS - 1; i >= 0; i--) {
		if (offset >= ls_groups[i].base &&
		    offset < ls_groups[i].base + ls_groups[i].ngpio) {
			unsigned int local = offset - ls_groups[i].base;
			unsigned int j;

			for (j = 0; j < ARRAY_SIZE(ls_grp67_remap); j++) {
				if (ls_grp67_remap[j].from_grp == i &&
				    local >= ls_grp67_remap[j].from_start &&
				    local <= ls_grp67_remap[j].from_end) {
					*grp = ls_grp67_remap[j].to_grp;
					*bit = local + ls_grp67_remap[j].delta;
					return;
				}
			}
			*grp = i;
			*bit = local;
			return;
		}
	}
	*grp = 0;
	*bit = offset;
}

struct ls_gpio {
	void __iomem		*base;
	struct gpio_chip	gc;
	spinlock_t		*lock;
	u8			*trigger;
};

static inline u32 ls_read(struct ls_gpio *lg, u32 off)
{
	return readl(lg->base + off);
}

static inline void ls_write(struct ls_gpio *lg, u32 off, u32 val)
{
	writel(val, lg->base + off);
}

static inline void ls2010_ana_update_bits(void __iomem *base, u32 off,
					  u32 mask, u32 val)
{
	u32 reg = readl(base + off);

	reg &= ~mask;
	reg |= val & mask;
	writel(reg, base + off);
}

static u32 ls_grp_reg(u32 base, unsigned int grp)
{
	return base + grp * LS_GRP_STRIDE;
}

static void ls_gpio_aio4_prepare(struct ls_gpio *lg)
{
	ls2010_ana_update_bits(lg->base, LS_GPEYZ_AE, LS_GPIOAIO4_AE, 0);
	ls2010_ana_update_bits(lg->base, LS_GPJTAGMS_ODE, LS_GPIOAIO4_BIT, 0);
}

static int ls_gpio_direction_input(struct gpio_chip *gc, unsigned int offset)
{
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int grp, bit;
	unsigned long flags;

	ls_pin_to_group(offset, &grp, &bit);
	spin_lock_irqsave(lg->lock, flags);
	if (offset == LS_GPIOAIO4_OFFSET) {
		ls_gpio_aio4_prepare(lg);
	}
	ls2010_ana_update_bits(lg->base, ls_grp_reg(LS_GPIO_OE, grp),
			       BIT(bit), 0);
	ls2010_ana_update_bits(lg->base, ls_grp_reg(LS_GPIO_IE, grp),
			       BIT(bit), BIT(bit));
	spin_unlock_irqrestore(lg->lock, flags);

	return 0;
}

static int ls_gpio_direction_output(struct gpio_chip *gc, unsigned int offset,
				    int value)
{
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int grp, bit;
	unsigned long flags;

	ls_pin_to_group(offset, &grp, &bit);
	spin_lock_irqsave(lg->lock, flags);
	if (offset == LS_GPIOAIO4_OFFSET) {
		ls_gpio_aio4_prepare(lg);
	}
	if (value) {
		ls2010_ana_update_bits(lg->base, ls_grp_reg(LS_GPIO_O, grp),
				       BIT(bit), BIT(bit));
	} else {
		ls2010_ana_update_bits(lg->base, ls_grp_reg(LS_GPIO_O, grp),
				       BIT(bit), 0);
	}
	ls2010_ana_update_bits(lg->base, ls_grp_reg(LS_GPIO_OE, grp),
			       BIT(bit), BIT(bit));
	ls2010_ana_update_bits(lg->base, ls_grp_reg(LS_GPIO_IE, grp),
			       BIT(bit), 0);
	spin_unlock_irqrestore(lg->lock, flags);

	return 0;
}

static int ls_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int grp, bit;
	u32 reg, val;

	ls_pin_to_group(offset, &grp, &bit);

	if (ls_read(lg, ls_grp_reg(LS_GPIO_OE, grp)) & BIT(bit)) {
		reg = ls_grp_reg(LS_GPIO_O, grp);
	} else {
		reg = ls_grp_reg(LS_GPIO_I, grp);
	}
	val = ls_read(lg, reg);

	return !!(val & BIT(bit));
}

static int ls_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int grp, bit;
	unsigned long flags;

	ls_pin_to_group(offset, &grp, &bit);
	spin_lock_irqsave(lg->lock, flags);
	if (value) {
		ls2010_ana_update_bits(lg->base, ls_grp_reg(LS_GPIO_O, grp),
				       BIT(bit), BIT(bit));
	} else {
		ls2010_ana_update_bits(lg->base, ls_grp_reg(LS_GPIO_O, grp),
				       BIT(bit), 0);
	}
	spin_unlock_irqrestore(lg->lock, flags);

	return 0;
}

static int ls_gpio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int grp, bit;
	u32 val;

	ls_pin_to_group(offset, &grp, &bit);
	val = ls_read(lg, ls_grp_reg(LS_GPIO_OE, grp));

	if (val & BIT(bit)) {
		return GPIO_LINE_DIRECTION_OUT;
	}
	return GPIO_LINE_DIRECTION_IN;
}

struct ls_intr1_port {
	u8 base;
	u8 nbits;
	u8 reg;
	u8 half;
};

/*
 * Linear GPIO offset to INTR1 register group mapping. Each port covers
 * base..base+nbits-1, reg selects one of the 18 INTR1 groups (4-byte
 * stride) and half selects the lower or upper 16-bit half of the
 * 32-bit register. Within a half bits [7:0] are rising and bits [15:8]
 * are falling edges for up to eight pins. The register groups and
 * offsets are documented in LS2010PIX User Manual V0.7 sections
 * 3.24.2.246 (gpab_intr1_msk 0x3f4), 3.24.2.264 (gpab_intr1_clr
 * 0x43c), 3.24.2.282 (gpab_intr1_raw 0x484) and 3.24.2.300
 * (gpab_intr1_stt 0x4cc). The 34-port table follows the vendor/RTL
 * INTR1 port map, and the 18-group register layout corresponds to the
 * manual register groups above.
 */
static const struct ls_intr1_port ls_intr1_ports[] = {
	{   0, 8,  0, 0 },
	{   8, 8,  0, 1 },
	{  16, 8,  1, 0 },
	{  24, 8,  1, 1 },
	{  32, 8,  2, 0 },
	{  40, 8,  2, 1 },
	{  48, 8,  3, 0 },
	{  56, 4,  3, 1 },
	{  60, 8,  4, 0 },
	{  68, 8,  4, 1 },
	{  76, 8,  5, 0 },
	{  84, 8,  5, 1 },
	{  92, 8,  6, 0 },
	{ 100, 8,  6, 1 },
	{ 108, 8,  7, 0 },
	{ 116, 8,  7, 1 },
	{ 124, 8,  8, 0 },
	{ 132, 8,  8, 1 },
	{ 140, 8,  9, 0 },
	{ 148, 8,  9, 1 },
	{ 156, 8, 10, 0 },
	{ 164, 8, 10, 1 },
	{ 172, 8, 11, 0 },
	{ 180, 8, 11, 1 },
	{ 188, 8, 12, 0 },
	{ 196, 8, 12, 1 },
	{ 204, 8, 14, 0 },
	{ 212, 8, 14, 1 },
	{ 220, 8, 15, 0 },
	{ 228, 1, 15, 1 },
	{ 229, 8, 13, 0 },
	{ 237, 4, 13, 1 },
	{ 241, 5, 16, 0 },
	{ 246, 8, 17, 0 },
};

static const struct ls_intr1_port *ls_gpio_to_intr1(unsigned int offset)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ls_intr1_ports); i++) {
		const struct ls_intr1_port *p = &ls_intr1_ports[i];

		if (offset >= p->base && offset < p->base + p->nbits) {
			return p;
		}
	}

	return NULL;
}

static u32 ls_intr1_bit(const struct ls_intr1_port *p, unsigned int local,
			bool rising)
{
	unsigned int bit = (p->half ? LS_INTR1_HALF_SHIFT : 0) + local;

	return BIT(rising ? bit : bit + LS_EDGE_BIT_SHIFT);
}

static void ls_intr1_set_mask(struct ls_gpio *lg,
			      const struct ls_intr1_port *p,
			      unsigned int local, u8 edges)
{
	u32 reg = LS_INTR1_MSK_BASE + p->reg * LS_GRP_STRIDE;
	u32 rise = ls_intr1_bit(p, local, true);
	u32 fall = ls_intr1_bit(p, local, false);
	u32 set = 0;

	if (edges & LS_EDGE_RISING) {
		set |= rise;
	}
	if (edges & LS_EDGE_FALLING) {
		set |= fall;
	}

	ls2010_ana_update_bits(lg->base, reg, rise | fall, set);
}

static void ls_intr1_clear(struct ls_gpio *lg, unsigned int reg, u32 val)
{
	ls_write(lg, LS_INTR1_CLR_BASE + reg * LS_GRP_STRIDE, val);
}

static void ls_intr1_clear_pin(struct ls_gpio *lg,
			       const struct ls_intr1_port *p,
			       unsigned int local)
{
	ls_intr1_clear(lg, p->reg,
		       ls_intr1_bit(p, local, true) |
		       ls_intr1_bit(p, local, false));
}

static void ls_gpio_irq_mask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int offset = d->hwirq;
	const struct ls_intr1_port *p = ls_gpio_to_intr1(offset);
	unsigned long flags;

	spin_lock_irqsave(lg->lock, flags);
	ls_intr1_set_mask(lg, p, offset - p->base, 0);
	spin_unlock_irqrestore(lg->lock, flags);

	gpiochip_disable_irq(gc, offset);
}

static void ls_gpio_irq_unmask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int offset = d->hwirq;
	const struct ls_intr1_port *p = ls_gpio_to_intr1(offset);
	unsigned long flags;
	u8 edges;

	gpiochip_enable_irq(gc, offset);

	spin_lock_irqsave(lg->lock, flags);
	edges = lg->trigger[offset];
	if (!edges) {
		edges = LS_EDGE_RISING | LS_EDGE_FALLING;
	}
	ls_intr1_set_mask(lg, p, offset - p->base, edges);
	spin_unlock_irqrestore(lg->lock, flags);
}

static int ls_gpio_irq_set_type(struct irq_data *d, unsigned int type)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int offset = d->hwirq;
	const struct ls_intr1_port *p;
	unsigned long flags;
	u8 edges;

	switch (type & IRQ_TYPE_SENSE_MASK) {
	case IRQ_TYPE_EDGE_RISING:
		edges = LS_EDGE_RISING;
		break;
	case IRQ_TYPE_EDGE_FALLING:
		edges = LS_EDGE_FALLING;
		break;
	case IRQ_TYPE_EDGE_BOTH:
		edges = LS_EDGE_RISING | LS_EDGE_FALLING;
		break;
	case IRQ_TYPE_LEVEL_HIGH:
	case IRQ_TYPE_LEVEL_LOW:
		return -EOPNOTSUPP;
	default:
		return -EINVAL;
	}

	if (offset >= gc->ngpio) {
		return -EINVAL;
	}

	p = ls_gpio_to_intr1(offset);

	spin_lock_irqsave(lg->lock, flags);
	lg->trigger[offset] = edges;

	if (!irqd_irq_disabled(d)) {
		ls_intr1_set_mask(lg, p, offset - p->base, edges);
	}

	ls_intr1_clear_pin(lg, p, offset - p->base);
	spin_unlock_irqrestore(lg->lock, flags);

	return 0;
}

static void ls_gpio_irq_handler(struct irq_desc *desc)
{
	struct irq_chip *chip = irq_desc_get_chip(desc);
	struct gpio_chip *gc = irq_desc_get_handler_data(desc);
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned long flags;
	unsigned int i, j;

	chained_irq_enter(chip, desc);

	for (i = 0; i < LS_INTR1_NR_REGS; i++) {
		u32 status;

		spin_lock_irqsave(lg->lock, flags);
		status = ls_read(lg, LS_INTR1_STT_BASE + i * LS_GRP_STRIDE);
		if (status) {
			ls_intr1_clear(lg, i, status);
		}
		spin_unlock_irqrestore(lg->lock, flags);
		if (!status) {
			continue;
		}

		for (j = 0; j < ARRAY_SIZE(ls_intr1_ports); j++) {
			const struct ls_intr1_port *p = &ls_intr1_ports[j];
			unsigned int local;

			if (p->reg != i) {
				continue;
			}

			for (local = 0; local < p->nbits; local++) {
				unsigned int gpio = p->base + local;
				u32 active;

				if (gpio >= gc->ngpio) {
					continue;
				}

				active = status &
					 (ls_intr1_bit(p, local, true) |
					  ls_intr1_bit(p, local, false));
				if (active) {
					generic_handle_domain_irq(gc->irq.domain,
								  gpio);
				}
			}
		}
	}

	chained_irq_exit(chip, desc);
}

static const struct irq_chip ls_gpio_irq_chip = {
	.name			= "ls2010-gpio-irq",
	.irq_mask		= ls_gpio_irq_mask,
	.irq_unmask		= ls_gpio_irq_unmask,
	.irq_set_type		= ls_gpio_irq_set_type,
	.flags			= IRQCHIP_IMMUTABLE,
};

static int ls_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_irq_chip *girq;
	struct ls_gpio *lg;
	struct resource *res;
	unsigned long flags;
	unsigned int i;
	u32 ngpios;
	int irq, ret;

	lg = devm_kzalloc(dev, sizeof(*lg), GFP_KERNEL);
	if (!lg) {
		return -ENOMEM;
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res) {
		return dev_err_probe(dev, -ENXIO, "no memory resource\n");
	}
	lg->base = linkedsemi_sysc_map_resource(dev, res);
	if (IS_ERR(lg->base)) {
		return dev_err_probe(dev, PTR_ERR(lg->base),
				     "failed to map GPIO registers\n");
	}

	lg->lock = linkedsemi_sysc_lock();

	BUILD_BUG_ON(ARRAY_SIZE(ls_intr1_ports) != LS_INTR1_NR_PORTS);

	spin_lock_irqsave(lg->lock, flags);
	ls2010_ana_update_bits(lg->base, LS_INTR_SEL, LS_INTR_SEL_SRC_MASK,
			       LS_INTR_SEL_SRC_VALUE);
	for (i = 0; i < LS_INTR1_NR_REGS; i++) {
		ls_write(lg, LS_INTR1_MSK_BASE + i * LS_GRP_STRIDE, 0);
		ls_write(lg, LS_INTR1_CLR_BASE + i * LS_GRP_STRIDE,
			 GENMASK(31, 0));
	}
	spin_unlock_irqrestore(lg->lock, flags);

	lg->gc.label		= dev_name(dev);
	lg->gc.parent		= dev;
	lg->gc.owner		= THIS_MODULE;
	lg->gc.base		= -1;
	lg->gc.fwnode		= dev->fwnode;
	lg->gc.of_gpio_n_cells	= 2;

	ngpios = LS_GPIO_NPINS;
	if (!device_property_read_u32(dev, "ngpios", &ngpios) &&
	    (!ngpios || ngpios > LS_GPIO_NPINS)) {
		return dev_err_probe(dev, -EINVAL,
				     "ngpios %u out of range 1..%u\n",
				     ngpios, LS_GPIO_NPINS);
	}
	lg->gc.ngpio = ngpios;

	lg->trigger = devm_kcalloc(dev, lg->gc.ngpio, sizeof(*lg->trigger),
				   GFP_KERNEL);
	if (!lg->trigger) {
		return -ENOMEM;
	}

	lg->gc.get_direction	= ls_gpio_get_direction;
	lg->gc.direction_input	= ls_gpio_direction_input;
	lg->gc.direction_output = ls_gpio_direction_output;
	lg->gc.get		= ls_gpio_get;
	lg->gc.set		= ls_gpio_set;

	lg->gc.request		= gpiochip_generic_request;
	lg->gc.free		= gpiochip_generic_free;

	irq = platform_get_irq_byname(pdev, "intr1");
	if (irq < 0) {
		return dev_err_probe(dev, irq, "failed to get intr1 IRQ\n");
	}

	girq = &lg->gc.irq;
	gpio_irq_chip_set_chip(girq, &ls_gpio_irq_chip);
	girq->default_type = IRQ_TYPE_NONE;
	girq->handler = handle_simple_irq;
	girq->parent_handler = ls_gpio_irq_handler;
	girq->num_parents = 1;

	girq->parents = devm_kcalloc(dev, girq->num_parents,
				     sizeof(*girq->parents), GFP_KERNEL);
	if (!girq->parents) {
		return -ENOMEM;
	}
	girq->parents[0] = irq;

	ret = devm_gpiochip_add_data(dev, &lg->gc, lg);
	if (ret) {
		return dev_err_probe(dev, ret,
				     "failed to register GPIO chip\n");
	}

	platform_set_drvdata(pdev, lg);
	dev_dbg(dev, "registered %u GPIOs\n", lg->gc.ngpio);

	return 0;
}

static void ls_gpio_remove(struct platform_device *pdev)
{
	struct ls_gpio *lg = platform_get_drvdata(pdev);
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(lg->lock, flags);
	for (i = 0; i < LS_INTR1_NR_REGS; i++) {
		ls_write(lg, LS_INTR1_MSK_BASE + i * LS_GRP_STRIDE, 0);
		ls_write(lg, LS_INTR1_CLR_BASE + i * LS_GRP_STRIDE,
			 GENMASK(31, 0));
	}
	spin_unlock_irqrestore(lg->lock, flags);
	platform_set_drvdata(pdev, NULL);
}

static const struct of_device_id ls_gpio_of_match[] = {
	{ .compatible = "linkedsemi,ls2010-gpio" },
	{ }
};
MODULE_DEVICE_TABLE(of, ls_gpio_of_match);

static struct platform_driver ls_gpio_driver = {
	.driver = {
		.name		= "ls2010-gpio",
		.of_match_table	= ls_gpio_of_match,
	},
	.probe = ls_gpio_probe,
	.remove = ls_gpio_remove,
};
module_platform_driver(ls_gpio_driver);

MODULE_DESCRIPTION("LinkedSemi LS2010 GPIO controller driver");
MODULE_LICENSE("GPL");
