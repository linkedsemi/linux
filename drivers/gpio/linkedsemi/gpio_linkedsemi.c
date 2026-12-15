// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/driver.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#define LS_GPIO_O		0x0c8
#define LS_GPIO_OE		0x0ec
#define LS_GPIO_I		0x110
#define LS_GPIO_IE		0x134
#define LS_GPIO_ODE		0x17c
#define LS_GPIO_PU_BASE		0x1a0
#define LS_GPIO_PD_BASE		0x1cc

#define LS_INTR_SEL		0x2d0
#define LS_INTR0_MSK_BASE	0x2d4
#define LS_INTR0_CLR_BASE	0x31c
#define LS_INTR0_RAW_BASE	0x364
#define LS_INTR0_STT_BASE	0x3ac

#define LS_INTR1_MSK_BASE	0x3f4
#define LS_INTR1_CLR_BASE	0x43c

#define LS_EXTI_EIER		0x00
#define LS_EXTI_EIDR		0x04
#define LS_EXTI_EIVS		0x08
#define LS_EXTI_ERIF		0x0c
#define LS_EXTI_EIFM		0x10
#define LS_EXTI_EICR		0x14
#define LS_EXTI_ERTS		0x18
#define LS_EXTI_EFTS		0x1c
#define LS_EXTI_ESWI		0x20
#define LS_EXTI_EDTE		0x24
#define LS_EXTI_EDB		0x28
#define LS_EXTI_EDBC		0x2c
#define LS_EXTI_EICFG0		0x30
#define LS_EXTI_EICFG1		0x34

#define LS_EXTI_DBC_CNT_MASK	GENMASK(5, 0)
#define LS_EXTI_DBC_PRE_MASK	GENMASK(23, 8)
#define LS_EXTI_DBC_CNT_MAX	0x3f
#define LS_EXTI_DBC_PRE_MAX	0xffff

#define LS_PINMUX_APB_CFG_OFF	0x20
#define LS_PINMUX_APB_CLK	BIT(14)

#define LS_EXTI_PCLK_HZ		6250000

#define LS_EXTI_NR_LINES	16
#define LS_EXTI_NR_BLOCKS	4

#define LS_EXTI_LINE_MASK	GENMASK(19, 0)

#define LS_EXTI_DRAIN_ROUNDS	16

#define LS_EXTI_LINE_FREE	0xff

#define LS_EDGE_RISING		BIT(0)
#define LS_EDGE_FALLING		BIT(1)

#define LS_GRP_STRIDE		0x4
#define LS_GPIO_NR_GROUPS	9
#define LS_GPIO_NPINS		254

#define LS_GRP2_PU_IL		0x1a8
#define LS_GRP2_PU_J		0x1ac
#define LS_GRP2_PU_K		0x1b0
#define LS_PU_GRP2_EXTRA	2

struct ls_grp2_pu_map {
	u8 bit_start;
	u8 bit_end;
	u32 reg;
	u8 reg_bit_start;
};

static const struct ls_grp2_pu_map ls_grp2_pu_table[] = {
	{  0,  8, LS_GRP2_PU_IL, 0 },
	{  8, 16, LS_GRP2_PU_J,  0 },
	{ 16, 24, LS_GRP2_PU_K,  0 },
	{ 24, 32, LS_GRP2_PU_IL, 8 },
};

struct ls_gpio_group {
	u8 base;
	u8 ngpio;
};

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
		if (offset >= ls_groups[i].base) {
			unsigned int local = offset - ls_groups[i].base;
			unsigned int b = local;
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
			*bit = b;
			return;
		}
	}
	*grp = 0;
	*bit = offset;
}

enum ls_irq_path {
	LS_IRQ_PATH_INTR0,
	LS_IRQ_PATH_EXTI,
};

struct ls_gpio_match_data {
	u32 exti_pclk_hz;
};

static const struct ls_gpio_match_data ls_gpio_data = {
	.exti_pclk_hz = LS_EXTI_PCLK_HZ,
};

struct ls_gpio {
	void __iomem		*base;
	struct gpio_chip	gc;
	raw_spinlock_t		lock;
	enum ls_irq_path	irq_path;
	u8			*trigger;
	int			irq;
	struct regmap		*pinmux;
	u32			exti_pclk_hz;

	int			exti_irq[LS_EXTI_NR_BLOCKS];

	u8			line_irq_owner[LS_EXTI_NR_LINES];
	u8			line_db_owner[LS_EXTI_NR_LINES];

	u32			exti_db;
	u32			exti_line_en;
	u32			exti_line_db_masked;
	bool			exti_settling;
	u32			exti_dbc;
	bool			exti_dbc_valid;

	struct mutex		debounce_lock;
};

static inline u32 ls_read(struct ls_gpio *lg, u32 off)
{
	return readl(lg->base + off);
}

static inline void ls_write(struct ls_gpio *lg, u32 off, u32 val)
{
	writel(val, lg->base + off);
}

static inline u32 ls_rmw(struct ls_gpio *lg, u32 off, u32 clr, u32 set)
{
	u32 val = ls_read(lg, off);

	val &= ~clr;
	val |= set;
	ls_write(lg, off, val);
	return val;
}

static u32 ls_grp_reg(u32 base, unsigned int grp)
{
	return base + grp * LS_GRP_STRIDE;
}

static int ls_gpio_direction_input(struct gpio_chip *gc, unsigned int offset)
{
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int grp, bit;
	unsigned long flags;

	ls_pin_to_group(offset, &grp, &bit);
	raw_spin_lock_irqsave(&lg->lock, flags);
	ls_rmw(lg, ls_grp_reg(LS_GPIO_OE, grp), BIT(bit), 0);
	ls_rmw(lg, ls_grp_reg(LS_GPIO_IE, grp), 0, BIT(bit));
	raw_spin_unlock_irqrestore(&lg->lock, flags);

	return 0;
}

static int ls_gpio_direction_output(struct gpio_chip *gc, unsigned int offset,
				    int value)
{
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int grp, bit;
	unsigned long flags;

	ls_pin_to_group(offset, &grp, &bit);
	raw_spin_lock_irqsave(&lg->lock, flags);
	if (value)
		ls_rmw(lg, ls_grp_reg(LS_GPIO_O, grp), 0, BIT(bit));
	else
		ls_rmw(lg, ls_grp_reg(LS_GPIO_O, grp), BIT(bit), 0);
	ls_rmw(lg, ls_grp_reg(LS_GPIO_OE, grp), 0, BIT(bit));
	ls_rmw(lg, ls_grp_reg(LS_GPIO_IE, grp), BIT(bit), 0);
	raw_spin_unlock_irqrestore(&lg->lock, flags);

	return 0;
}

static int ls_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int grp, bit;
	u32 reg;

	ls_pin_to_group(offset, &grp, &bit);

	if (ls_read(lg, ls_grp_reg(LS_GPIO_OE, grp)) & BIT(bit))
		reg = ls_grp_reg(LS_GPIO_O, grp);
	else
		reg = ls_grp_reg(LS_GPIO_I, grp);

	return !!(ls_read(lg, reg) & BIT(bit));
}

static int ls_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int grp, bit;
	unsigned long flags;

	ls_pin_to_group(offset, &grp, &bit);
	raw_spin_lock_irqsave(&lg->lock, flags);
	if (value)
		ls_rmw(lg, ls_grp_reg(LS_GPIO_O, grp), 0, BIT(bit));
	else
		ls_rmw(lg, ls_grp_reg(LS_GPIO_O, grp), BIT(bit), 0);
	raw_spin_unlock_irqrestore(&lg->lock, flags);

	return 0;
}

static int ls_gpio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int grp, bit;

	ls_pin_to_group(offset, &grp, &bit);
	if (ls_read(lg, ls_grp_reg(LS_GPIO_OE, grp)) & BIT(bit))
		return GPIO_LINE_DIRECTION_OUT;
	return GPIO_LINE_DIRECTION_IN;
}

static u32 ls_pu_reg(unsigned int offset)
{
	unsigned int grp, bit;

	ls_pin_to_group(offset, &grp, &bit);

	if (grp == 2) {
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(ls_grp2_pu_table); i++) {
			if (bit >= ls_grp2_pu_table[i].bit_start &&
			    bit < ls_grp2_pu_table[i].bit_end)
				return ls_grp2_pu_table[i].reg;
		}

		return LS_GRP2_PU_IL;
	}

	if (grp <= 1)
		return LS_GPIO_PU_BASE + grp * LS_GRP_STRIDE;

	return LS_GPIO_PU_BASE + (grp + LS_PU_GRP2_EXTRA) * LS_GRP_STRIDE;
}

static u32 ls_pd_reg(unsigned int offset)
{
	unsigned int grp, bit;

	ls_pin_to_group(offset, &grp, &bit);
	return LS_GPIO_PD_BASE + grp * LS_GRP_STRIDE;
}

static unsigned int ls_pu_bit(unsigned int offset)
{
	unsigned int grp, bit;

	ls_pin_to_group(offset, &grp, &bit);

	if (grp == 2) {
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(ls_grp2_pu_table); i++) {
			if (bit >= ls_grp2_pu_table[i].bit_start &&
			    bit < ls_grp2_pu_table[i].bit_end)
				return (bit - ls_grp2_pu_table[i].bit_start) +
				       ls_grp2_pu_table[i].reg_bit_start;
		}
		return bit;
	}
	return bit;
}

static int ls_exti_set_debounce(struct ls_gpio *lg, unsigned int offset,
				unsigned int usec);

static int ls_gpio_set_config(struct gpio_chip *gc, unsigned int offset,
			      unsigned long config)
{
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	enum pin_config_param param = pinconf_to_config_param(config);
	unsigned int grp, bit, pbit;
	unsigned long flags;
	u32 pu_reg, pd_reg;

	ls_pin_to_group(offset, &grp, &bit);
	pu_reg = ls_pu_reg(offset);
	pd_reg = ls_pd_reg(offset);
	pbit = ls_pu_bit(offset);

	raw_spin_lock_irqsave(&lg->lock, flags);

	switch (param) {
	case PIN_CONFIG_BIAS_PULL_UP:
		ls_rmw(lg, pd_reg, BIT(bit), 0);
		ls_rmw(lg, pu_reg, 0, BIT(pbit));
		break;
	case PIN_CONFIG_BIAS_PULL_DOWN:
		ls_rmw(lg, pu_reg, BIT(pbit), 0);
		ls_rmw(lg, pd_reg, 0, BIT(bit));
		break;
	case PIN_CONFIG_BIAS_DISABLE:
		ls_rmw(lg, pu_reg, BIT(pbit), 0);
		ls_rmw(lg, pd_reg, BIT(bit), 0);
		break;
	case PIN_CONFIG_DRIVE_OPEN_DRAIN:
	case PIN_CONFIG_DRIVE_PUSH_PULL:
		if (param == PIN_CONFIG_DRIVE_OPEN_DRAIN)
			ls_rmw(lg, ls_grp_reg(LS_GPIO_ODE, grp), 0, BIT(bit));
		else
			ls_rmw(lg, ls_grp_reg(LS_GPIO_ODE, grp), BIT(bit), 0);
		break;
	case PIN_CONFIG_DRIVE_STRENGTH:
		raw_spin_unlock_irqrestore(&lg->lock, flags);
		return -ENOTSUPP;
	case PIN_CONFIG_INPUT_DEBOUNCE:

		raw_spin_unlock_irqrestore(&lg->lock, flags);
		return ls_exti_set_debounce(lg, offset,
					    pinconf_to_config_argument(config));
	default:
		raw_spin_unlock_irqrestore(&lg->lock, flags);
		return -ENOTSUPP;
	}

	raw_spin_unlock_irqrestore(&lg->lock, flags);
	return 0;
}

struct ls_exti_block {
	u16		base;
	const char	*name;
};

static const struct ls_exti_block ls_exti_blocks[LS_EXTI_NR_BLOCKS] = {
	{ 0xf00, "exti0" },
	{ 0xe00, "exti1" },
	{ 0xd00, "exti2" },
	{ 0xc00, "exti3" },
};

struct ls_exti_port {
	u8 base;
	u8 nbits;
	u8 block;
	u8 line0;
	u8 code;
};

static const struct ls_exti_port ls_exti_ports[] = {
	{   0, 8, 0,  0, 0 },
	{   8, 8, 0,  8, 0 },
	{  16, 8, 0,  0, 1 },
	{  24, 8, 0,  8, 1 },
	{  32, 8, 0,  0, 2 },
	{  40, 8, 0,  8, 2 },
	{  48, 8, 0,  0, 3 },
	{  56, 4, 0,  8, 3 },
	{  60, 8, 1,  0, 0 },
	{  68, 8, 1,  8, 0 },
	{  76, 8, 1,  0, 1 },
	{  84, 8, 1,  8, 1 },
	{  92, 8, 1,  0, 2 },
	{ 100, 8, 1,  8, 2 },
	{ 108, 8, 1,  0, 3 },
	{ 116, 8, 1,  8, 3 },
	{ 124, 8, 2,  0, 0 },
	{ 132, 8, 2,  8, 0 },
	{ 140, 8, 2,  0, 1 },
	{ 148, 8, 2,  8, 1 },
	{ 156, 8, 2,  0, 2 },
	{ 164, 8, 2,  8, 2 },
	{ 172, 8, 2,  0, 3 },
	{ 180, 8, 2,  8, 3 },
	{ 188, 8, 3,  0, 0 },
	{ 196, 8, 3,  8, 0 },
	{ 204, 8, 3,  0, 2 },
	{ 212, 8, 3,  8, 2 },
	{ 220, 8, 3,  0, 3 },
	{ 228, 1, 3,  8, 3 },
	{ 229, 8, 3,  0, 1 },
	{ 237, 4, 3,  8, 1 },
	{ 241, 5, 3,  9, 3 },
	{ 246, 4, 0, 12, 3 },
	{ 250, 4, 3, 12, 1 },
};

static const struct ls_exti_port *ls_gpio_to_exti(unsigned int offset)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ls_exti_ports); i++) {
		const struct ls_exti_port *p = &ls_exti_ports[i];

		if (offset >= p->base && offset < p->base + p->nbits)
			return p;
	}

	return NULL;
}

static unsigned int ls_exti_line(const struct ls_exti_port *p,
				 unsigned int offset)
{
	return p->line0 + offset - p->base;
}

static u32 ls_exti_reg(unsigned int block, u32 reg)
{
	return ls_exti_blocks[block].base + reg;
}

static void ls_exti_ports_selftest(struct device *dev)
{
	u16 seen[LS_EXTI_NR_BLOCKS][4] = { };
	unsigned int i, npins = 0;

	BUILD_BUG_ON(ARRAY_SIZE(ls_exti_ports) != 35);

	for (i = 0; i < ARRAY_SIZE(ls_exti_ports); i++) {
		const struct ls_exti_port *p = &ls_exti_ports[i];
		unsigned int local;

		npins += p->nbits;

		if (p->block >= LS_EXTI_NR_BLOCKS || p->code > 3) {
			dev_warn(dev, "exti: port %u block %u code %u\n",
				 p->base, p->block, p->code);
			continue;
		}

		for (local = 0; local < p->nbits; local++) {
			unsigned int gpio = p->base + local;
			unsigned int line = ls_exti_line(p, gpio);
			u16 *slot = &seen[p->block][p->code];

			if (gpio >= LS_GPIO_NPINS || line >= LS_EXTI_NR_LINES) {
				dev_warn(dev, "exti: gpio %u out of range\n",
					 gpio);
				continue;
			}
			if (ls_gpio_to_exti(gpio) != p) {
				dev_warn(dev, "exti: gpio %u overlaps\n", gpio);
				continue;
			}
			if (*slot & BIT(line)) {
				dev_warn(dev,
					 "exti: block %u code %u line %u claimed twice\n",
					 p->block, p->code, line);
				continue;
			}
			*slot |= BIT(line);
		}
	}

	if (npins != LS_GPIO_NPINS)
		dev_warn(dev, "exti: port table covers %u of %u pins\n",
			 npins, LS_GPIO_NPINS);
}

static void ls_exti_write_lines(struct ls_gpio *lg, unsigned int block,
				u32 reg, u32 lines)
{
	ls_write(lg, ls_exti_reg(block, reg), lines);
}

static int ls_exti_line_claim(struct ls_gpio *lg, unsigned int offset)
{
	const struct ls_exti_port *p = ls_gpio_to_exti(offset);
	unsigned int line, db_owner;

	if (!p)
		return -EINVAL;

	line = ls_exti_line(p, offset);
	if (line >= LS_EXTI_NR_LINES)
		return -EINVAL;

	if (lg->line_irq_owner[line] == offset)
		return 0;
	if (lg->line_irq_owner[line] != LS_EXTI_LINE_FREE)
		return -EBUSY;

	db_owner = lg->line_db_owner[line];
	if (db_owner != LS_EXTI_LINE_FREE && db_owner != offset)
		return -EBUSY;

	lg->line_irq_owner[line] = offset;
	return 0;
}

static void ls_exti_line_release(struct ls_gpio *lg, unsigned int offset)
{
	const struct ls_exti_port *p = ls_gpio_to_exti(offset);
	unsigned int line;

	if (!p)
		return;

	line = ls_exti_line(p, offset);
	if (line >= LS_EXTI_NR_LINES)
		return;

	if (lg->line_irq_owner[line] == offset)
		lg->line_irq_owner[line] = LS_EXTI_LINE_FREE;

	if (lg->line_db_owner[line] == offset)
		lg->line_db_owner[line] = LS_EXTI_LINE_FREE;

	if (lg->line_irq_owner[line] != LS_EXTI_LINE_FREE ||
	    lg->line_db_owner[line] != LS_EXTI_LINE_FREE)
		return;

	lg->exti_line_db_masked &= ~BIT(line);

	if (lg->exti_db & BIT(line)) {
		lg->exti_db &= ~BIT(line);
		ls_exti_write_lines(lg, 0, LS_EXTI_EDB, lg->exti_db);
	}
}

static bool ls_exti_line_is_ours(struct ls_gpio *lg, unsigned int offset)
{
	const struct ls_exti_port *p = ls_gpio_to_exti(offset);
	unsigned int line;

	if (!p)
		return false;

	line = ls_exti_line(p, offset);
	if (line >= LS_EXTI_NR_LINES)
		return false;

	return lg->line_irq_owner[line] == offset;
}

static void ls_exti_set_port(struct ls_gpio *lg, const struct ls_exti_port *p,
			     unsigned int line)
{
	u32 reg = line < 8 ? LS_EXTI_EICFG0 : LS_EXTI_EICFG1;
	unsigned int shift = (line & 7) * 4;

	ls_rmw(lg, ls_exti_reg(p->block, reg), 0xfU << shift,
	       (u32)p->code << shift);
}

static void ls_exti_set_edges(struct ls_gpio *lg, unsigned int block,
			      unsigned int line, u8 edges)
{
	u32 bit = BIT(line);

	ls_rmw(lg, ls_exti_reg(block, LS_EXTI_ERTS), bit,
	       (edges & LS_EDGE_RISING) ? bit : 0);
	ls_rmw(lg, ls_exti_reg(block, LS_EXTI_EFTS), bit,
	       (edges & LS_EDGE_FALLING) ? bit : 0);
}

static u32 ls_exti_dbc_encode(struct device *dev, u32 pclk_hz,
			      unsigned int usec, u64 *filter_ns)
{
	const u64 max_cycles = (u64)(LS_EXTI_DBC_CNT_MAX + 1) *
			       (LS_EXTI_DBC_PRE_MAX + 1);
	u64 cycles = DIV_ROUND_UP_ULL((u64)usec * pclk_hz, USEC_PER_SEC);
	u64 best = U64_MAX;
	u32 best_cnt = 0, best_pre = 0;
	u32 cnt;

	cycles = max_t(u64, cycles, 1);
	if (cycles > max_cycles) {
		u64 max_us = DIV_ROUND_UP_ULL(max_cycles * USEC_PER_SEC,
					      pclk_hz);

		dev_warn(dev, "debounce %u us clamped to %llu us at %u Hz\n",
			 usec, max_us, pclk_hz);
		cycles = max_cycles;
	}

	for (cnt = 0; cnt <= LS_EXTI_DBC_CNT_MAX; cnt++) {
		u64 pre = DIV_ROUND_UP_ULL(cycles, cnt + 1);
		u64 window;

		if (pre > LS_EXTI_DBC_PRE_MAX + 1)
			continue;

		window = pre * (cnt + 1);
		if (window < best) {
			best = window;
			best_cnt = cnt;
			best_pre = pre - 1;
		}
	}

	*filter_ns = DIV_ROUND_UP_ULL(best * NSEC_PER_SEC, pclk_hz);

	return FIELD_PREP(LS_EXTI_DBC_PRE_MASK, best_pre) |
	       FIELD_PREP(LS_EXTI_DBC_CNT_MASK, best_cnt);
}

static int ls_exti_set_debounce(struct ls_gpio *lg, unsigned int offset,
				unsigned int usec)
{
	struct device *dev = lg->gc.parent;
	const struct ls_exti_port *p = ls_gpio_to_exti(offset);
	unsigned long flags, min_us, max_us;
	unsigned int line, owner;
	u64 filter_ns = 0;
	u32 dbc = 0, db, restart, masked, restore;
	bool enable = usec != 0;
	bool window = false;
	bool filtered;

	might_sleep();

	if (lg->irq_path != LS_IRQ_PATH_EXTI || !p)
		return -ENOTSUPP;

	line = ls_exti_line(p, offset);
	if (line >= LS_EXTI_NR_LINES)
		return -EINVAL;

	if (enable)
		dbc = ls_exti_dbc_encode(dev, lg->exti_pclk_hz, usec,
					 &filter_ns);

	mutex_lock(&lg->debounce_lock);

	raw_spin_lock_irqsave(&lg->lock, flags);

	owner = lg->line_irq_owner[line];
	if (owner != LS_EXTI_LINE_FREE && owner != offset) {
		raw_spin_unlock_irqrestore(&lg->lock, flags);
		mutex_unlock(&lg->debounce_lock);
		dev_dbg(dev, "gpio%u: line %u carries gpio%u's interrupt\n",
			offset, line, owner);
		return -EBUSY;
	}

	owner = lg->line_db_owner[line];
	if (owner != LS_EXTI_LINE_FREE && owner != offset) {
		raw_spin_unlock_irqrestore(&lg->lock, flags);
		mutex_unlock(&lg->debounce_lock);
		dev_dbg(dev, "gpio%u: line %u is filtered for gpio%u\n",
			offset, line, owner);
		return -EBUSY;
	}

	db = lg->exti_db;
	filtered = db & BIT(line);
	window = enable && (!lg->exti_dbc_valid || lg->exti_dbc != dbc);

	if (enable == filtered && !window) {

		if (enable)
			lg->line_db_owner[line] = offset;
		else
			lg->line_db_owner[line] = LS_EXTI_LINE_FREE;
		raw_spin_unlock_irqrestore(&lg->lock, flags);
		mutex_unlock(&lg->debounce_lock);
		return 0;
	}

	restart = BIT(line);
	if (window)
		restart |= db;
	masked = lg->exti_line_en & restart;
	if (masked) {
		ls_exti_write_lines(lg, 0, LS_EXTI_EIDR, masked);
		lg->exti_line_en &= ~masked;
	}

	if (window) {

		ls_exti_write_lines(lg, 0, LS_EXTI_EDB, 0);
		ls_exti_write_lines(lg, 0, LS_EXTI_EDBC, dbc);
		lg->exti_dbc = dbc;
		lg->exti_dbc_valid = true;
	}

	db = enable ? db | BIT(line) : db & ~BIT(line);
	lg->exti_db = db;
	ls_exti_write_lines(lg, 0, LS_EXTI_EDB, db);

	if (enable)
		lg->line_db_owner[line] = offset;
	else
		lg->line_db_owner[line] = LS_EXTI_LINE_FREE;

	if (!enable) {

		ls_exti_write_lines(lg, 0, LS_EXTI_EICR, BIT(line));
		if (masked) {
			ls_exti_write_lines(lg, 0, LS_EXTI_EIER, masked);
			lg->exti_line_en |= masked;
		}
		raw_spin_unlock_irqrestore(&lg->lock, flags);
		mutex_unlock(&lg->debounce_lock);
		return 0;
	}

	lg->exti_line_db_masked |= masked;

	lg->exti_settling = true;

	raw_spin_unlock_irqrestore(&lg->lock, flags);

	if (window && (db & ~BIT(line)))
		dev_warn(dev,
			 "shared debounce window %u us applies to every line\n",
			 usec);

	min_us = (unsigned long)DIV_ROUND_UP_ULL(filter_ns, NSEC_PER_USEC);
	min_us += (unsigned long)DIV_ROUND_UP_ULL(6ULL * USEC_PER_SEC,
						 lg->exti_pclk_hz);
	min_us += 1;
	max_us = min_us + max_t(unsigned long, 1, min_us / 8);
	usleep_range(min_us, max_us);

	raw_spin_lock_irqsave(&lg->lock, flags);

	restore = lg->exti_line_en | lg->exti_line_db_masked;
	ls_exti_write_lines(lg, 0, LS_EXTI_EICR, restart & lg->exti_db);
	if (restore)
		ls_exti_write_lines(lg, 0, LS_EXTI_EIER, restore);
	lg->exti_line_en = restore;
	lg->exti_settling = false;
	lg->exti_line_db_masked = 0;
	raw_spin_unlock_irqrestore(&lg->lock, flags);
	mutex_unlock(&lg->debounce_lock);

	return 0;
}

static void ls_exti_reset(struct ls_gpio *lg)
{
	unsigned int i;

	for (i = 0; i < LS_EXTI_NR_BLOCKS; i++) {
		ls_write(lg, ls_exti_reg(i, LS_EXTI_EIDR), LS_EXTI_LINE_MASK);
		ls_write(lg, ls_exti_reg(i, LS_EXTI_EICR), LS_EXTI_LINE_MASK);
		ls_write(lg, ls_exti_reg(i, LS_EXTI_ERTS), 0);
		ls_write(lg, ls_exti_reg(i, LS_EXTI_EFTS), 0);
		ls_write(lg, ls_exti_reg(i, LS_EXTI_EDB), 0);
		ls_write(lg, ls_exti_reg(i, LS_EXTI_EDBC), 0);
		ls_write(lg, ls_exti_reg(i, LS_EXTI_EICFG0), 0);
		ls_write(lg, ls_exti_reg(i, LS_EXTI_EICFG1), 0);
	}

	lg->exti_db = 0;
	lg->exti_line_en = 0;
	lg->exti_line_db_masked = 0;
	lg->exti_dbc = 0;
	lg->exti_dbc_valid = false;
}

#define LS_INTR0_NR_REGS	18

struct ls_intr0_port {
	u8 base;
	u8 nbits;
	u8 reg;
	u8 half;
};

static const struct ls_intr0_port ls_intr0_ports[] = {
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

static const struct ls_intr0_port *ls_gpio_to_intr0(unsigned int offset)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ls_intr0_ports); i++) {
		const struct ls_intr0_port *p = &ls_intr0_ports[i];

		if (offset >= p->base && offset < p->base + p->nbits)
			return p;
	}

	return NULL;
}

static void ls_intr0_ports_selftest(struct device *dev)
{
	unsigned int i, npins = 0;

	BUILD_BUG_ON(ARRAY_SIZE(ls_intr0_ports) != 34);

	for (i = 0; i < ARRAY_SIZE(ls_intr0_ports); i++) {
		const struct ls_intr0_port *p = &ls_intr0_ports[i];
		unsigned int local;

		npins += p->nbits;

		if (ls_gpio_to_intr0(p->base) != p) {
			dev_warn(dev, "intr0: port %u base %u overlaps\n",
				 i, p->base);
			continue;
		}

		for (local = 0; local < p->nbits; local++) {
			unsigned int grp, bit, reg, half;

			ls_pin_to_group(p->base + local, &grp, &bit);

			if (grp == 8 && bit >= 5) {

				reg = 17;
				half = 0;
			} else {
				reg = grp * 2 + bit / 16;
				half = (bit / 8) & 1;
			}

			if (reg != p->reg || half != p->half) {
				dev_warn(dev,
					 "intr0: gpio %u in reg %u half %u, table says reg %u half %u\n",
					 p->base + local, reg, half,
					 p->reg, p->half);
				break;
			}
		}
	}

	if (npins != LS_GPIO_NPINS)
		dev_warn(dev, "intr0: port table covers %u of %u pins\n",
			 npins, LS_GPIO_NPINS);
}

static u32 ls_intr0_bit(const struct ls_intr0_port *p, unsigned int local,
			bool rising)
{
	unsigned int bit = (p->half ? 16 : 0) + local;

	return BIT(rising ? bit : bit + 8);
}

static void ls_intr0_set_mask(struct ls_gpio *lg,
			      const struct ls_intr0_port *p,
			      unsigned int local, u8 edges)
{
	u32 reg = LS_INTR0_MSK_BASE + p->reg * LS_GRP_STRIDE;
	u32 rise = ls_intr0_bit(p, local, true);
	u32 fall = ls_intr0_bit(p, local, false);
	u32 set = 0;

	if (edges & LS_EDGE_RISING)
		set |= rise;
	if (edges & LS_EDGE_FALLING)
		set |= fall;

	ls_rmw(lg, reg, rise | fall, set);
}

static void ls_intr0_clear(struct ls_gpio *lg, unsigned int reg, u32 val)
{
	ls_write(lg, LS_INTR0_CLR_BASE + reg * LS_GRP_STRIDE, val);
}

static void ls_intr0_clear_pin(struct ls_gpio *lg,
			       const struct ls_intr0_port *p,
			       unsigned int local)
{
	ls_intr0_clear(lg, p->reg,
		       ls_intr0_bit(p, local, true) |
		       ls_intr0_bit(p, local, false));
}

static void ls_exti_mask_line(struct ls_gpio *lg, unsigned int offset)
{
	const struct ls_exti_port *p = ls_gpio_to_exti(offset);
	unsigned int line;

	if (!p || !ls_exti_line_is_ours(lg, offset))
		return;

	line = ls_exti_line(p, offset);

	lg->exti_line_db_masked &= ~BIT(line);
	ls_exti_write_lines(lg, p->block, LS_EXTI_EIDR, BIT(line));
	lg->exti_line_en &= ~BIT(line);
}

static void ls_exti_unmask_line(struct ls_gpio *lg, unsigned int offset)
{
	const struct ls_exti_port *p = ls_gpio_to_exti(offset);
	unsigned int line;
	u8 edges;

	if (!p)
		return;

	line = ls_exti_line(p, offset);
	if (line >= LS_EXTI_NR_LINES)
		return;

	if (ls_exti_line_claim(lg, offset))
		return;

	edges = lg->trigger[offset];
	if (!edges)
		edges = LS_EDGE_RISING | LS_EDGE_FALLING;

	ls_exti_set_port(lg, p, line);
	ls_exti_set_edges(lg, p->block, line, edges);
	ls_exti_write_lines(lg, p->block, LS_EXTI_EICR, BIT(line));

	if (lg->exti_settling && (lg->exti_db & BIT(line))) {
		lg->exti_line_en |= BIT(line);
		return;
	}

	ls_exti_write_lines(lg, p->block, LS_EXTI_EIER, BIT(line));
	lg->exti_line_en |= BIT(line);
}

static void ls_gpio_irq_mask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int offset = d->hwirq;
	const struct ls_intr0_port *p = ls_gpio_to_intr0(offset);
	unsigned long flags;

	raw_spin_lock_irqsave(&lg->lock, flags);
	if (lg->irq_path == LS_IRQ_PATH_INTR0) {
		if (p)
			ls_intr0_set_mask(lg, p, offset - p->base, 0);
	} else {
		ls_exti_mask_line(lg, offset);
	}
	raw_spin_unlock_irqrestore(&lg->lock, flags);

	gpiochip_disable_irq(gc, offset);
}

static void ls_gpio_irq_unmask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int offset = d->hwirq;
	const struct ls_intr0_port *p = ls_gpio_to_intr0(offset);
	unsigned long flags;

	gpiochip_enable_irq(gc, offset);

	raw_spin_lock_irqsave(&lg->lock, flags);
	if (lg->irq_path == LS_IRQ_PATH_INTR0) {
		if (p) {
			u8 edges = lg->trigger[offset];

			if (!edges)
				edges = LS_EDGE_RISING | LS_EDGE_FALLING;
			ls_intr0_set_mask(lg, p, offset - p->base, edges);
		}
	} else {
		ls_exti_unmask_line(lg, offset);
	}
	raw_spin_unlock_irqrestore(&lg->lock, flags);
}

static int ls_gpio_irq_set_type(struct irq_data *d, unsigned int type)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int offset = d->hwirq;
	const struct ls_intr0_port *p;
	const struct ls_exti_port *e;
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
		return -ENOTSUPP;
	default:
		return -EINVAL;
	}

	if (offset >= gc->ngpio)
		return -EINVAL;

	if (lg->irq_path != LS_IRQ_PATH_INTR0) {
		unsigned int line;

		e = ls_gpio_to_exti(offset);
		if (!e)
			return -EINVAL;

		line = ls_exti_line(e, offset);
		if (line >= LS_EXTI_NR_LINES)
			return -EINVAL;

		raw_spin_lock_irqsave(&lg->lock, flags);

		if (!irqd_irq_disabled(d)) {

			if (ls_exti_line_claim(lg, offset)) {
				raw_spin_unlock_irqrestore(&lg->lock, flags);
				return -EBUSY;
			}
			lg->trigger[offset] = edges;
			ls_exti_set_port(lg, e, line);
			ls_exti_set_edges(lg, e->block, line, edges);

			ls_exti_write_lines(lg, e->block, LS_EXTI_EICR,
					    BIT(line));
		} else {
			lg->trigger[offset] = edges;
		}
		raw_spin_unlock_irqrestore(&lg->lock, flags);

		return 0;
	}

	p = ls_gpio_to_intr0(offset);
	if (!p)
		return -EINVAL;

	raw_spin_lock_irqsave(&lg->lock, flags);
	lg->trigger[offset] = edges;

	if (!irqd_irq_disabled(d))
		ls_intr0_set_mask(lg, p, offset - p->base, edges);

	ls_intr0_clear_pin(lg, p, offset - p->base);
	raw_spin_unlock_irqrestore(&lg->lock, flags);

	return 0;
}

static void ls_gpio_irq_handler(struct irq_desc *desc)
{
	struct irq_chip *chip = irq_desc_get_chip(desc);
	struct gpio_chip *gc = irq_desc_get_handler_data(desc);
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int i, j;

	chained_irq_enter(chip, desc);

	for (i = 0; i < LS_INTR0_NR_REGS; i++) {
		u32 status;

		status = ls_read(lg, LS_INTR0_STT_BASE + i * LS_GRP_STRIDE);
		if (!status)
			continue;

		ls_intr0_clear(lg, i, status);

		for (j = 0; j < ARRAY_SIZE(ls_intr0_ports); j++) {
			const struct ls_intr0_port *p = &ls_intr0_ports[j];
			unsigned int local;

			if (p->reg != i)
				continue;

			for (local = 0; local < p->nbits; local++) {
				unsigned int gpio = p->base + local;
				u32 active;

				if (gpio >= gc->ngpio)
					continue;

				active = status &
					 (ls_intr0_bit(p, local, true) |
					  ls_intr0_bit(p, local, false));
				if (active)
					generic_handle_domain_irq(gc->irq.domain,
								  gpio);
			}
		}
	}

	chained_irq_exit(chip, desc);
}

static void ls_exti_irq_handler(struct irq_desc *desc)
{
	struct irq_chip *chip = irq_desc_get_chip(desc);
	struct gpio_chip *gc = irq_desc_get_handler_data(desc);
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned int irq = irq_desc_get_irq(desc);
	unsigned int block, line, round;
	u8 owners[LS_EXTI_NR_LINES];
	unsigned long flags;

	for (block = 0; block < LS_EXTI_NR_BLOCKS; block++)
		if (lg->exti_irq[block] == (int)irq)
			break;

	if (WARN_ON_ONCE(block == LS_EXTI_NR_BLOCKS))
		return;

	chained_irq_enter(chip, desc);

	raw_spin_lock_irqsave(&lg->lock, flags);
	for (line = 0; line < LS_EXTI_NR_LINES; line++) {
		unsigned int owner = lg->line_irq_owner[line];
		const struct ls_exti_port *p;

		owners[line] = owner;
		if (owner >= gc->ngpio) {
			owners[line] = LS_EXTI_LINE_FREE;
			continue;
		}

		p = ls_gpio_to_exti(owner);
		if (!p || p->block != block)
			owners[line] = LS_EXTI_LINE_FREE;
	}
	raw_spin_unlock_irqrestore(&lg->lock, flags);

	for (round = 0; round < LS_EXTI_DRAIN_ROUNDS; round++) {
		u32 pending;

		raw_spin_lock_irqsave(&lg->lock, flags);
		pending = ls_read(lg, ls_exti_reg(block, LS_EXTI_ERIF)) &
			  ls_read(lg, ls_exti_reg(block, LS_EXTI_EIVS)) &
			  LS_EXTI_LINE_MASK;
		if (!pending) {
			raw_spin_unlock_irqrestore(&lg->lock, flags);
			break;
		}

		ls_exti_write_lines(lg, block, LS_EXTI_EICR, pending);
		raw_spin_unlock_irqrestore(&lg->lock, flags);

		for (line = 0; line < LS_EXTI_NR_LINES; line++) {
			if (!(pending & BIT(line)))
				continue;
			if (owners[line] >= gc->ngpio)
				continue;

			generic_handle_domain_irq(gc->irq.domain,
						  owners[line]);
		}
	}

	chained_irq_exit(chip, desc);
}

static int ls_gpio_irq_request_resources(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned long flags;
	int ret;

	ret = gpiochip_irq_reqres(d);
	if (ret)
		return ret;

	if (lg->irq_path != LS_IRQ_PATH_EXTI)
		return 0;

	raw_spin_lock_irqsave(&lg->lock, flags);
	ret = ls_exti_line_claim(lg, d->hwirq);
	raw_spin_unlock_irqrestore(&lg->lock, flags);
	if (ret) {
		gpiochip_irq_relres(d);
		return ret;
	}

	return 0;
}

static void ls_gpio_irq_release_resources(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct ls_gpio *lg = container_of(gc, struct ls_gpio, gc);
	unsigned long flags;

	if (lg->irq_path == LS_IRQ_PATH_EXTI) {
		raw_spin_lock_irqsave(&lg->lock, flags);
		ls_exti_line_release(lg, d->hwirq);
		raw_spin_unlock_irqrestore(&lg->lock, flags);
	}

	gpiochip_irq_relres(d);
}

static const struct irq_chip ls_gpio_irq_chip = {
	.name			= "ls2010-gpio-irq",
	.irq_mask		= ls_gpio_irq_mask,
	.irq_unmask		= ls_gpio_irq_unmask,
	.irq_set_type		= ls_gpio_irq_set_type,
	.irq_request_resources	= ls_gpio_irq_request_resources,
	.irq_release_resources	= ls_gpio_irq_release_resources,
	.flags			= IRQCHIP_IMMUTABLE,
};

static enum ls_irq_path ls_irq_path_from_dt(struct device *dev)
{
	const char *name = NULL;

	if (device_property_read_string(dev, "linkedsemi,irq-path", &name) ||
	    !name)
		return LS_IRQ_PATH_INTR0;

	if (!strcmp(name, "intr0"))
		return LS_IRQ_PATH_INTR0;
	if (!strcmp(name, "exti"))
		return LS_IRQ_PATH_EXTI;

	dev_err(dev, "unknown linkedsemi,irq-path \"%s\", using intr0\n", name);
	return LS_IRQ_PATH_INTR0;
}

static int ls_irq_get_parents(struct platform_device *pdev, struct ls_gpio *lg)
{
	struct device *dev = &pdev->dev;
	unsigned int i;
	int irq;

	if (lg->irq_path == LS_IRQ_PATH_INTR0) {

		irq = platform_get_irq_byname_optional(pdev, "intr0");
		if (irq == -ENXIO)
			irq = platform_get_irq(pdev, 0);
		if (irq < 0)
			return dev_err_probe(dev, irq,
					     "failed to get intr0 IRQ\n");

		lg->irq = irq;
		return 0;
	}

	for (i = 0; i < LS_EXTI_NR_BLOCKS; i++) {
		irq = platform_get_irq_byname_optional(pdev,
						       ls_exti_blocks[i].name);
		if (irq < 0)
			return dev_err_probe(dev, irq, "failed to get %s IRQ\n",
					     ls_exti_blocks[i].name);

		lg->exti_irq[i] = irq;
	}

	return 0;
}

static int ls_exti_pclk_enable(struct device *dev, struct ls_gpio *lg)
{
	int ret;

	if (!lg->pinmux) {

		if (lg->irq_path != LS_IRQ_PATH_EXTI) {
			dev_warn(dev, "no pinmux syscon, gate not managed\n");
			return 0;
		}

		return dev_err_probe(dev, -EINVAL,
				     "EXTI needs linkedsemi,pinmux-syscon\n");
	}

	ret = regmap_update_bits(lg->pinmux, LS_PINMUX_APB_CFG_OFF,
				 LS_PINMUX_APB_CLK, LS_PINMUX_APB_CLK);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to enable pin_mux_apb_clk\n");

	return 0;
}

static int ls_exti_pclk_init(struct device *dev, struct ls_gpio *lg)
{
	const struct ls_gpio_match_data *data;
	u32 hz;
	int ret;

	data = of_device_get_match_data(dev);
	lg->exti_pclk_hz = data ? data->exti_pclk_hz : LS_EXTI_PCLK_HZ;

	ret = device_property_read_u32(dev, "linkedsemi,exti-pclk-hz", &hz);
	if (!ret) {
		if (!hz)
			return dev_err_probe(dev, -EINVAL,
					     "linkedsemi,exti-pclk-hz is 0\n");
		lg->exti_pclk_hz = hz;
	}

	return 0;
}

static int ls_pinmux_clk_init(struct device *dev, struct ls_gpio *lg)
{
	struct regmap *map;
	int ret;

	map = syscon_regmap_lookup_by_phandle(dev->of_node,
					      "linkedsemi,pinmux-syscon");
	if (IS_ERR(map)) {
		ret = PTR_ERR(map);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret,
					     "pinmux syscon lookup failed\n");
		map = NULL;
	}
	lg->pinmux = map;

	ret = ls_exti_pclk_init(dev, lg);
	if (ret)
		return ret;

	return ls_exti_pclk_enable(dev, lg);
}

static int ls_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_irq_chip *girq;
	struct ls_gpio *lg;
	unsigned int i;
	int ret;

	lg = devm_kzalloc(dev, sizeof(*lg), GFP_KERNEL);
	if (!lg)
		return -ENOMEM;

	{
		struct resource *res = platform_get_resource(pdev,
							     IORESOURCE_MEM, 0);

		if (!res)
			return dev_err_probe(dev, -ENXIO,
					     "no memory resource\n");
		lg->base = devm_ioremap(dev, res->start, resource_size(res));
	}
	if (!lg->base)
		return dev_err_probe(dev, -ENOMEM,
				     "failed to ioremap GPIO registers\n");

	raw_spin_lock_init(&lg->lock);
	mutex_init(&lg->debounce_lock);

	lg->irq_path = ls_irq_path_from_dt(dev);

	ret = ls_pinmux_clk_init(dev, lg);
	if (ret)
		return ret;

	memset(lg->line_irq_owner, LS_EXTI_LINE_FREE,
	       sizeof(lg->line_irq_owner));
	memset(lg->line_db_owner, LS_EXTI_LINE_FREE,
	       sizeof(lg->line_db_owner));

	ls_rmw(lg, LS_INTR_SEL, BIT(1) | BIT(0), 0);
	for (i = 0; i < LS_INTR0_NR_REGS; i++) {
		ls_write(lg, LS_INTR1_MSK_BASE + i * LS_GRP_STRIDE, 0);
		ls_write(lg, LS_INTR1_CLR_BASE + i * LS_GRP_STRIDE,
			 0xffffffff);
		ls_write(lg, LS_INTR0_MSK_BASE + i * LS_GRP_STRIDE, 0);
		ls_write(lg, LS_INTR0_CLR_BASE + i * LS_GRP_STRIDE,
			 0xffffffff);
	}

	ls_exti_reset(lg);

	if (lg->irq_path == LS_IRQ_PATH_INTR0) {

		ls_rmw(lg, LS_INTR_SEL, 0, BIT(0));

		ls_intr0_ports_selftest(dev);
	} else {

		ls_exti_ports_selftest(dev);
	}

	lg->gc.label		= dev_name(dev);
	lg->gc.parent		= dev;
	lg->gc.owner		= THIS_MODULE;
	lg->gc.base		= -1;
	lg->gc.fwnode		= dev->fwnode;
	lg->gc.of_gpio_n_cells	= 2;

	{
		u32 ngpios = LS_GPIO_NPINS;

		device_property_read_u32(dev, "ngpios", &ngpios);
		if (!ngpios)
			return dev_err_probe(dev, -EINVAL,
					     "ngpios must be greater than 0\n");
		if (ngpios > LS_GPIO_NPINS) {
			dev_warn(dev, "ngpios %u exceeds %u, clamping\n",
				 ngpios, LS_GPIO_NPINS);
			ngpios = LS_GPIO_NPINS;
		}
		lg->gc.ngpio = ngpios;
	}

	lg->trigger = devm_kcalloc(dev, lg->gc.ngpio, sizeof(*lg->trigger),
				   GFP_KERNEL);
	if (!lg->trigger)
		return -ENOMEM;

	lg->gc.get_direction	= ls_gpio_get_direction;
	lg->gc.direction_input	= ls_gpio_direction_input;
	lg->gc.direction_output = ls_gpio_direction_output;
	lg->gc.get		= ls_gpio_get;
	lg->gc.set		= ls_gpio_set;
	lg->gc.set_config	= ls_gpio_set_config;

	lg->gc.request		= gpiochip_generic_request;
	lg->gc.free		= gpiochip_generic_free;

	ret = ls_irq_get_parents(pdev, lg);
	if (ret)
		return ret;

	girq = &lg->gc.irq;
	gpio_irq_chip_set_chip(girq, &ls_gpio_irq_chip);
	girq->default_type = IRQ_TYPE_NONE;
	girq->handler = handle_simple_irq;

	if (lg->irq_path == LS_IRQ_PATH_INTR0) {
		girq->parent_handler = ls_gpio_irq_handler;
		girq->num_parents = 1;
	} else {
		girq->parent_handler = ls_exti_irq_handler;
		girq->num_parents = LS_EXTI_NR_BLOCKS;
	}

	girq->parents = devm_kcalloc(dev, girq->num_parents,
				     sizeof(*girq->parents), GFP_KERNEL);
	if (!girq->parents)
		return -ENOMEM;

	if (lg->irq_path == LS_IRQ_PATH_INTR0) {
		girq->parents[0] = lg->irq;
	} else {
		for (i = 0; i < LS_EXTI_NR_BLOCKS; i++)
			girq->parents[i] = lg->exti_irq[i];
	}

	ret = devm_gpiochip_add_data(dev, &lg->gc, lg);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register GPIO chip\n");

	platform_set_drvdata(pdev, lg);
	dev_info(dev, "registered %u GPIOs\n", lg->gc.ngpio);

	return 0;
}

static const struct of_device_id ls_gpio_of_match[] = {
	{ .compatible = "linkedsemi,ls2010-gpio", .data = &ls_gpio_data },
	{ }
};
MODULE_DEVICE_TABLE(of, ls_gpio_of_match);

static struct platform_driver ls_gpio_driver = {
	.driver = {
		.name		= "ls2010-gpio",
		.of_match_table	= ls_gpio_of_match,
	},
	.probe = ls_gpio_probe,
};
module_platform_driver(ls_gpio_driver);

MODULE_DESCRIPTION("LinkedSemi LS2010 GPIO controller driver");
MODULE_LICENSE("GPL");
