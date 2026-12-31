// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/linkedsemi/sysc.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/pinctrl/pinconf.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/pinctrl/pinmux.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/types.h>

#include "../pinctrl-utils.h"

#define LS_ANA_PAD_IE_2			0x13C
#define LS_ANA_PAD_IE_5			0x148

#define LS_PAD_IE_ABCD			0x134
#define LS_PAD_PD_REG			0x1cc
#define LS_PAD_OD_REG			0x17c
#define LS_PAD_SCHMITT_REG		0x280
#define LS_PAD_SLEW_REG			0x2a4
#define LS_PU_BASE			0x1a0
#define LS_PU_STRIDE			0x4
#define LS_I2C_MUX_REG			0x2c8
#define LS_I2C_PAD_IE_MASK		0x3u
#define LS_I2C_PAD_IE_BUS_MAX		15
#define LS_I2C_PAD_IE_SPLIT_BUS		11
#define LS_I2C_PAD_IE_SHIFT(bus)	(((bus) <= LS_I2C_PAD_IE_SPLIT_BUS) ? \
					 (2 * (bus) + 8) : \
					 (2 * ((bus) - 12)))
#define LS_GPQRST_OE_REG		0xfc
#define LS_GPEYZ_AE_REG			0x514
#define LS_ADC_EXT_MASK			GENMASK(19, 0)
#define LS_SGPIO_MASTER_MUX_BIT		30
#define LS_GPQRST_OE_MASK		GENMASK(21, 14)
#define LS_RGMII0_DS_PIN_MASK		GENMASK(21, 8)
#define LS_RGMII0_DS_LEVEL_COUNT	4u

#define LS_PINCTRL_NONE		0xff
#define LS_UART_FIELD_NONE	0xff
#define LS_UART_IP_COUNT	16
#define LS_UART_PAD_COUNT	14

enum ls_rgmii0_ds_bank {
	LS_RGMII0_DS_BANK_QRST = 4,
};

#define LS_NUM_PINS		254

#define LS_FUNC1_BASE			0x20
#define LS_FUNC2_BASE			0x44
#define LS_FUNC3_BASE			0x68
#define LS_FUNC4_BASE			0x88
#define LS_FUNC5_BASE			0xa8

static const u32 ls_func_base[5] = {
	LS_FUNC1_BASE, LS_FUNC2_BASE, LS_FUNC3_BASE,
	LS_FUNC4_BASE, LS_FUNC5_BASE,
};

#define LS_FUNC_REG(n, reg_idx)	(ls_func_base[(n) - 1] + (reg_idx) * 0x4)

#define LS_PAD_REG(type_base, reg_group)	((type_base) + (reg_group) * 0x4)

#define LS_DS0_BASE	0x1f0
#define LS_DS_REG(bit, grp)	(LS_DS0_BASE + (bit) * 0x24 + (grp) * 0x4)

#define LS_UART_RX_BASE		0x530
#define LS_UART_TX_BASE		0x540
#define LS_UART_FIELD_WIDTH	8
#define LS_UART_FIELD_REG(base, idx)	((base) + ((idx) / 4) * 0x4)
#define LS_UART_FIELD_SHIFT(idx)	(((idx) % 4) * 8)

enum ls_pad_type {
	LS_PAD_EMMC = 0,
	LS_PAD_IO33_X = 1,
	LS_PAD_IO33_Y = 2,
	LS_PAD_IO10 = 3,
	LS_PAD_IO18_ADC = 4,
	LS_PAD_IO18 = 5,
};

struct ls_pad_desc {
	u8 pad_group;
	u8 bit;
	u8 pad_type;
	u8 pu_idx;
};

struct ls_pin_data {
	u8 func;
	u8 reg_idx;
	u8 bit;
	u8 ie_bit;
	u16 ie_reg;
};

enum ls_uart_dir {
	LS_UART_DIR_NONE = 0,
	LS_UART_DIR_RX,
	LS_UART_DIR_TX,
};

struct ls_pingroup {
	const char *name;
	const unsigned int *pins;
	const struct ls_pin_data *mux;
	unsigned int npins;
	unsigned int nmux;
	u8 dir;
	u8 pad;
	u8 i2c_mux_bit;
	u8 i2c_mux_val;
};

struct ls_pin_function {
	const char *name;
	const char * const *groups;
	unsigned int ngroups;
	s8 ip;
};

struct ls_pinctrl {
	void __iomem *base;
	struct device *dev;
	spinlock_t pin_lock;
	spinlock_t *lock;
	DECLARE_BITMAP(pin_owned, LS_NUM_PINS);
	int console_ip;
	u32 ptx;
	u8 prx;
	bool prx_valid;
};

static const struct ls_pad_desc ls_pad_table[LS_NUM_PINS] = {
	{0, 0, LS_PAD_EMMC, 0}, {0, 1, LS_PAD_EMMC, 0},
	{0, 2, LS_PAD_EMMC, 0}, {0, 3, LS_PAD_EMMC, 0},
	{0, 4, LS_PAD_EMMC, 0}, {0, 5, LS_PAD_EMMC, 0},
	{0, 6, LS_PAD_EMMC, 0}, {0, 7, LS_PAD_EMMC, 0},

	{0, 8, LS_PAD_IO33_X, 0}, {0, 9, LS_PAD_IO33_X, 0},
	{0, 10, LS_PAD_IO33_X, 0}, {0, 11, LS_PAD_IO33_X, 0},
	{0, 12, LS_PAD_IO33_X, 0}, {0, 13, LS_PAD_IO33_X, 0},
	{0, 14, LS_PAD_IO33_X, 0}, {0, 15, LS_PAD_IO33_X, 0},

	{0, 16, LS_PAD_IO33_X, 0}, {0, 17, LS_PAD_IO33_X, 0},
	{0, 18, LS_PAD_IO33_X, 0}, {0, 19, LS_PAD_IO33_X, 0},
	{0, 20, LS_PAD_IO33_X, 0}, {0, 21, LS_PAD_IO33_X, 0},
	{0, 22, LS_PAD_IO33_X, 0}, {0, 23, LS_PAD_IO33_X, 0},

	{0, 24, LS_PAD_IO33_X, 0}, {0, 25, LS_PAD_IO33_X, 0},
	{0, 26, LS_PAD_IO33_X, 0}, {0, 27, LS_PAD_IO33_X, 0},
	{0, 28, LS_PAD_IO33_X, 0}, {0, 29, LS_PAD_IO33_X, 0},
	{0, 30, LS_PAD_IO33_X, 0}, {0, 31, LS_PAD_IO33_X, 0},

	{1, 0, LS_PAD_IO33_X, 1}, {1, 1, LS_PAD_IO33_X, 1},
	{1, 2, LS_PAD_IO33_X, 1}, {1, 3, LS_PAD_IO33_X, 1},
	{1, 4, LS_PAD_IO33_X, 1}, {1, 5, LS_PAD_IO33_X, 1},
	{1, 6, LS_PAD_IO33_X, 1}, {1, 7, LS_PAD_IO33_X, 1},

	{1, 8, LS_PAD_IO33_X, 1}, {1, 9, LS_PAD_IO33_X, 1},
	{1, 10, LS_PAD_IO33_X, 1}, {1, 11, LS_PAD_IO33_X, 1},
	{1, 12, LS_PAD_IO33_X, 1}, {1, 13, LS_PAD_IO33_X, 1},
	{1, 14, LS_PAD_IO33_X, 1}, {1, 15, LS_PAD_IO33_X, 1},

	{1, 16, LS_PAD_IO33_X, 1}, {1, 17, LS_PAD_IO33_X, 1},
	{1, 18, LS_PAD_IO33_X, 1}, {1, 19, LS_PAD_IO33_X, 1},
	{1, 20, LS_PAD_IO33_X, 1}, {1, 21, LS_PAD_IO33_X, 1},
	{1, 22, LS_PAD_IO33_X, 1}, {1, 23, LS_PAD_IO33_X, 1},

	{1, 24, LS_PAD_IO33_X, 1}, {1, 25, LS_PAD_IO33_X, 1},
	{1, 26, LS_PAD_IO33_X, 1}, {1, 27, LS_PAD_IO33_X, 1},

	{2, 0, LS_PAD_IO33_X, 2}, {2, 1, LS_PAD_IO33_X, 2},
	{2, 2, LS_PAD_IO33_X, 2}, {2, 3, LS_PAD_IO33_X, 2},
	{2, 4, LS_PAD_IO33_X, 2}, {2, 5, LS_PAD_IO33_X, 2},
	{2, 6, LS_PAD_IO33_X, 2}, {2, 7, LS_PAD_IO33_X, 2},

	{2, 8, LS_PAD_IO10, 3}, {2, 9, LS_PAD_IO10, 3},
	{2, 10, LS_PAD_IO10, 3}, {2, 11, LS_PAD_IO10, 3},
	{2, 12, LS_PAD_IO10, 3}, {2, 13, LS_PAD_IO10, 3},
	{2, 14, LS_PAD_IO10, 3}, {2, 15, LS_PAD_IO10, 3},

	{2, 16, LS_PAD_IO10, 4}, {2, 17, LS_PAD_IO10, 4},
	{2, 18, LS_PAD_IO10, 4}, {2, 19, LS_PAD_IO10, 4},
	{2, 20, LS_PAD_IO10, 4}, {2, 21, LS_PAD_IO10, 4},
	{2, 22, LS_PAD_IO10, 4}, {2, 23, LS_PAD_IO10, 4},

	{2, 24, LS_PAD_IO33_Y, 2}, {2, 25, LS_PAD_IO33_Y, 2},
	{2, 26, LS_PAD_IO33_Y, 2}, {2, 27, LS_PAD_IO33_Y, 2},
	{2, 28, LS_PAD_IO33_Y, 2}, {2, 29, LS_PAD_IO33_Y, 2},
	{2, 30, LS_PAD_IO33_Y, 2}, {2, 31, LS_PAD_IO33_Y, 2},

	{3, 0, LS_PAD_IO33_Y, 5}, {3, 1, LS_PAD_IO33_Y, 5},
	{3, 2, LS_PAD_IO33_Y, 5}, {3, 3, LS_PAD_IO33_Y, 5},
	{3, 4, LS_PAD_IO33_Y, 5}, {3, 5, LS_PAD_IO33_Y, 5},
	{3, 6, LS_PAD_IO33_Y, 5}, {3, 7, LS_PAD_IO33_Y, 5},

	{3, 8, LS_PAD_IO33_Y, 5}, {3, 9, LS_PAD_IO33_Y, 5},
	{3, 10, LS_PAD_IO33_Y, 5}, {3, 11, LS_PAD_IO33_Y, 5},
	{3, 12, LS_PAD_IO33_Y, 5}, {3, 13, LS_PAD_IO33_Y, 5},
	{3, 14, LS_PAD_IO33_Y, 5}, {3, 15, LS_PAD_IO33_Y, 5},

	{3, 16, LS_PAD_IO33_Y, 5}, {3, 17, LS_PAD_IO33_Y, 5},
	{3, 18, LS_PAD_IO33_Y, 5}, {3, 19, LS_PAD_IO33_Y, 5},
	{3, 20, LS_PAD_IO33_Y, 5}, {3, 21, LS_PAD_IO33_Y, 5},
	{3, 22, LS_PAD_IO33_Y, 5}, {3, 23, LS_PAD_IO33_Y, 5},

	{3, 24, LS_PAD_IO33_Y, 5}, {3, 25, LS_PAD_IO33_Y, 5},
	{3, 26, LS_PAD_IO33_Y, 5}, {3, 27, LS_PAD_IO33_Y, 5},
	{3, 28, LS_PAD_IO33_Y, 5}, {3, 29, LS_PAD_IO33_Y, 5},
	{3, 30, LS_PAD_IO33_Y, 5}, {3, 31, LS_PAD_IO33_Y, 5},

	{4, 0, LS_PAD_IO33_Y, 6}, {4, 1, LS_PAD_IO33_Y, 6},
	{4, 2, LS_PAD_IO33_Y, 6}, {4, 3, LS_PAD_IO33_Y, 6},
	{4, 4, LS_PAD_IO33_Y, 6}, {4, 5, LS_PAD_IO33_Y, 6},
	{4, 6, LS_PAD_IO33_Y, 6}, {4, 7, LS_PAD_IO33_Y, 6},

	{4, 8, LS_PAD_IO33_Y, 6}, {4, 9, LS_PAD_IO33_Y, 6},
	{4, 10, LS_PAD_IO33_Y, 6}, {4, 11, LS_PAD_IO33_Y, 6},
	{4, 12, LS_PAD_IO33_Y, 6}, {4, 13, LS_PAD_IO33_Y, 6},
	{4, 14, LS_PAD_IO33_Y, 6}, {4, 15, LS_PAD_IO33_Y, 6},

	{4, 16, LS_PAD_IO33_Y, 6}, {4, 17, LS_PAD_IO33_Y, 6},
	{4, 18, LS_PAD_IO33_Y, 6}, {4, 19, LS_PAD_IO33_Y, 6},
	{4, 20, LS_PAD_IO33_Y, 6}, {4, 21, LS_PAD_IO33_Y, 6},
	{4, 22, LS_PAD_IO33_Y, 6}, {4, 23, LS_PAD_IO33_Y, 6},

	{4, 24, LS_PAD_IO33_Y, 6}, {4, 25, LS_PAD_IO33_Y, 6},
	{4, 26, LS_PAD_IO33_Y, 6}, {4, 27, LS_PAD_IO33_Y, 6},
	{4, 28, LS_PAD_IO33_Y, 6}, {4, 29, LS_PAD_IO33_Y, 6},
	{4, 30, LS_PAD_IO33_Y, 6}, {4, 31, LS_PAD_IO33_Y, 6},

	{5, 0, LS_PAD_IO33_Y, 7}, {5, 1, LS_PAD_IO33_Y, 7},
	{5, 2, LS_PAD_IO33_Y, 7}, {5, 3, LS_PAD_IO33_Y, 7},
	{5, 4, LS_PAD_IO33_Y, 7}, {5, 5, LS_PAD_IO33_Y, 7},
	{5, 6, LS_PAD_IO33_Y, 7}, {5, 7, LS_PAD_IO33_Y, 7},

	{5, 8, LS_PAD_IO33_Y, 7}, {5, 9, LS_PAD_IO33_Y, 7},
	{5, 10, LS_PAD_IO33_Y, 7}, {5, 11, LS_PAD_IO33_Y, 7},
	{5, 12, LS_PAD_IO33_Y, 7}, {5, 13, LS_PAD_IO33_Y, 7},
	{5, 14, LS_PAD_IO33_Y, 7}, {5, 15, LS_PAD_IO33_Y, 7},

	{5, 16, LS_PAD_IO33_Y, 7}, {5, 17, LS_PAD_IO33_Y, 7},
	{5, 18, LS_PAD_IO33_Y, 7}, {5, 19, LS_PAD_IO33_Y, 7},
	{5, 20, LS_PAD_IO33_Y, 7}, {5, 21, LS_PAD_IO33_Y, 7},
	{5, 22, LS_PAD_IO33_Y, 7}, {5, 23, LS_PAD_IO33_Y, 7},

	{5, 24, LS_PAD_IO33_Y, 7}, {5, 25, LS_PAD_IO33_Y, 7},
	{5, 26, LS_PAD_IO33_Y, 7}, {5, 27, LS_PAD_IO33_Y, 7},
	{5, 28, LS_PAD_IO33_Y, 7}, {5, 29, LS_PAD_IO33_Y, 7},
	{5, 30, LS_PAD_IO33_Y, 7}, {5, 31, LS_PAD_IO33_Y, 7},

	{6, 0, LS_PAD_IO18_ADC, 8}, {6, 1, LS_PAD_IO18_ADC, 8},
	{6, 2, LS_PAD_IO18_ADC, 8}, {6, 3, LS_PAD_IO18_ADC, 8},
	{6, 4, LS_PAD_IO18_ADC, 8}, {6, 5, LS_PAD_IO18_ADC, 8},
	{6, 6, LS_PAD_IO18_ADC, 8}, {6, 7, LS_PAD_IO18_ADC, 8},

	{6, 8, LS_PAD_IO18_ADC, 8}, {6, 9, LS_PAD_IO18_ADC, 8},
	{6, 10, LS_PAD_IO18_ADC, 8}, {6, 11, LS_PAD_IO18_ADC, 8},
	{6, 12, LS_PAD_IO18_ADC, 8}, {6, 13, LS_PAD_IO18_ADC, 8},
	{6, 14, LS_PAD_IO18_ADC, 8}, {6, 15, LS_PAD_IO18_ADC, 8},

	{7, 0, LS_PAD_IO33_Y, 9}, {7, 1, LS_PAD_IO33_Y, 9},
	{7, 2, LS_PAD_IO33_Y, 9}, {7, 3, LS_PAD_IO33_Y, 9},
	{7, 4, LS_PAD_IO33_Y, 9}, {7, 5, LS_PAD_IO33_Y, 9},
	{7, 6, LS_PAD_IO33_Y, 9}, {7, 7, LS_PAD_IO33_Y, 9},

	{7, 8, LS_PAD_IO33_X, 9}, {7, 9, LS_PAD_IO33_X, 9},
	{7, 10, LS_PAD_IO33_X, 9}, {7, 11, LS_PAD_IO33_X, 9},
	{7, 12, LS_PAD_IO33_X, 9}, {7, 13, LS_PAD_IO33_X, 9},
	{7, 14, LS_PAD_IO33_X, 9}, {7, 15, LS_PAD_IO33_X, 9},

	{7, 16, LS_PAD_IO18, 9}, {7, 17, LS_PAD_IO18, 9},
	{7, 18, LS_PAD_IO18, 9}, {7, 19, LS_PAD_IO18, 9},
	{7, 20, LS_PAD_IO18, 9}, {7, 21, LS_PAD_IO18, 9},
	{7, 22, LS_PAD_IO18, 9}, {7, 23, LS_PAD_IO18, 9},

	{7, 24, LS_PAD_IO18, 9},

	{6, 16, LS_PAD_EMMC, 8}, {6, 17, LS_PAD_EMMC, 8},
	{6, 18, LS_PAD_EMMC, 8}, {6, 19, LS_PAD_EMMC, 8},
	{6, 20, LS_PAD_EMMC, 8}, {6, 21, LS_PAD_EMMC, 8},
	{6, 22, LS_PAD_EMMC, 8}, {6, 23, LS_PAD_EMMC, 8},

	{6, 24, LS_PAD_EMMC, 8}, {6, 25, LS_PAD_EMMC, 8},
	{6, 26, LS_PAD_EMMC, 8}, {6, 27, LS_PAD_EMMC, 8},

	{8, 0, LS_PAD_IO18, 10}, {8, 1, LS_PAD_IO18, 10},
	{8, 2, LS_PAD_IO18, 10}, {8, 3, LS_PAD_IO18, 10},
	{8, 4, LS_PAD_IO18, 10},

	{8, 5, LS_PAD_IO18_ADC, 10}, {8, 6, LS_PAD_IO18_ADC, 10},
	{8, 7, LS_PAD_IO18_ADC, 10}, {8, 8, LS_PAD_IO18_ADC, 10},
	{8, 9, LS_PAD_IO18_ADC, 10}, {8, 10, LS_PAD_IO18_ADC, 10},
	{8, 11, LS_PAD_IO18_ADC, 10}, {8, 12, LS_PAD_IO18_ADC, 10},
};

static const struct pinctrl_pin_desc ls_pins[LS_NUM_PINS] = {
	PINCTRL_PIN(0, "gpioa0"),
	PINCTRL_PIN(1, "gpioa1"),
	PINCTRL_PIN(2, "gpioa2"),
	PINCTRL_PIN(3, "gpioa3"),
	PINCTRL_PIN(4, "gpioa4"),
	PINCTRL_PIN(5, "gpioa5"),
	PINCTRL_PIN(6, "gpioa6"),
	PINCTRL_PIN(7, "gpioa7"),

	PINCTRL_PIN(8, "gpiob0"),
	PINCTRL_PIN(9, "gpiob1"),
	PINCTRL_PIN(10, "gpiob2"),
	PINCTRL_PIN(11, "gpiob3"),
	PINCTRL_PIN(12, "gpiob4"),
	PINCTRL_PIN(13, "gpiob5"),
	PINCTRL_PIN(14, "gpiob6"),
	PINCTRL_PIN(15, "gpiob7"),

	PINCTRL_PIN(16, "gpioc0"),
	PINCTRL_PIN(17, "gpioc1"),
	PINCTRL_PIN(18, "gpioc2"),
	PINCTRL_PIN(19, "gpioc3"),
	PINCTRL_PIN(20, "gpioc4"),
	PINCTRL_PIN(21, "gpioc5"),
	PINCTRL_PIN(22, "gpioc6"),
	PINCTRL_PIN(23, "gpioc7"),

	PINCTRL_PIN(24, "gpiod0"),
	PINCTRL_PIN(25, "gpiod1"),
	PINCTRL_PIN(26, "gpiod2"),
	PINCTRL_PIN(27, "gpiod3"),
	PINCTRL_PIN(28, "gpiod4"),
	PINCTRL_PIN(29, "gpiod5"),
	PINCTRL_PIN(30, "gpiod6"),
	PINCTRL_PIN(31, "gpiod7"),

	PINCTRL_PIN(32, "gpioe0"),
	PINCTRL_PIN(33, "gpioe1"),
	PINCTRL_PIN(34, "gpioe2"),
	PINCTRL_PIN(35, "gpioe3"),
	PINCTRL_PIN(36, "gpioe4"),
	PINCTRL_PIN(37, "gpioe5"),
	PINCTRL_PIN(38, "gpioe6"),
	PINCTRL_PIN(39, "gpioe7"),

	PINCTRL_PIN(40, "gpiof0"),
	PINCTRL_PIN(41, "gpiof1"),
	PINCTRL_PIN(42, "gpiof2"),
	PINCTRL_PIN(43, "gpiof3"),
	PINCTRL_PIN(44, "gpiof4"),
	PINCTRL_PIN(45, "gpiof5"),
	PINCTRL_PIN(46, "gpiof6"),
	PINCTRL_PIN(47, "gpiof7"),

	PINCTRL_PIN(48, "gpiog0"),
	PINCTRL_PIN(49, "gpiog1"),
	PINCTRL_PIN(50, "gpiog2"),
	PINCTRL_PIN(51, "gpiog3"),
	PINCTRL_PIN(52, "gpiog4"),
	PINCTRL_PIN(53, "gpiog5"),
	PINCTRL_PIN(54, "gpiog6"),
	PINCTRL_PIN(55, "gpiog7"),

	PINCTRL_PIN(56, "gpioh0"),
	PINCTRL_PIN(57, "gpioh1"),
	PINCTRL_PIN(58, "gpioh2"),
	PINCTRL_PIN(59, "gpioh3"),

	PINCTRL_PIN(60, "gpioi0"),
	PINCTRL_PIN(61, "gpioi1"),
	PINCTRL_PIN(62, "gpioi2"),
	PINCTRL_PIN(63, "gpioi3"),
	PINCTRL_PIN(64, "gpioi4"),
	PINCTRL_PIN(65, "gpioi5"),
	PINCTRL_PIN(66, "gpioi6"),
	PINCTRL_PIN(67, "gpioi7"),

	PINCTRL_PIN(68, "gpioj0"),
	PINCTRL_PIN(69, "gpioj1"),
	PINCTRL_PIN(70, "gpioj2"),
	PINCTRL_PIN(71, "gpioj3"),
	PINCTRL_PIN(72, "gpioj4"),
	PINCTRL_PIN(73, "gpioj5"),
	PINCTRL_PIN(74, "gpioj6"),
	PINCTRL_PIN(75, "gpioj7"),

	PINCTRL_PIN(76, "gpiok0"),
	PINCTRL_PIN(77, "gpiok1"),
	PINCTRL_PIN(78, "gpiok2"),
	PINCTRL_PIN(79, "gpiok3"),
	PINCTRL_PIN(80, "gpiok4"),
	PINCTRL_PIN(81, "gpiok5"),
	PINCTRL_PIN(82, "gpiok6"),
	PINCTRL_PIN(83, "gpiok7"),

	PINCTRL_PIN(84, "gpiol0"),
	PINCTRL_PIN(85, "gpiol1"),
	PINCTRL_PIN(86, "gpiol2"),
	PINCTRL_PIN(87, "gpiol3"),
	PINCTRL_PIN(88, "gpiol4"),
	PINCTRL_PIN(89, "gpiol5"),
	PINCTRL_PIN(90, "gpiol6"),
	PINCTRL_PIN(91, "gpiol7"),

	PINCTRL_PIN(92, "gpiom0"),
	PINCTRL_PIN(93, "gpiom1"),
	PINCTRL_PIN(94, "gpiom2"),
	PINCTRL_PIN(95, "gpiom3"),
	PINCTRL_PIN(96, "gpiom4"),
	PINCTRL_PIN(97, "gpiom5"),
	PINCTRL_PIN(98, "gpiom6"),
	PINCTRL_PIN(99, "gpiom7"),

	PINCTRL_PIN(100, "gpion0"),
	PINCTRL_PIN(101, "gpion1"),
	PINCTRL_PIN(102, "gpion2"),
	PINCTRL_PIN(103, "gpion3"),
	PINCTRL_PIN(104, "gpion4"),
	PINCTRL_PIN(105, "gpion5"),
	PINCTRL_PIN(106, "gpion6"),
	PINCTRL_PIN(107, "gpion7"),

	PINCTRL_PIN(108, "gpioo0"),
	PINCTRL_PIN(109, "gpioo1"),
	PINCTRL_PIN(110, "gpioo2"),
	PINCTRL_PIN(111, "gpioo3"),
	PINCTRL_PIN(112, "gpioo4"),
	PINCTRL_PIN(113, "gpioo5"),
	PINCTRL_PIN(114, "gpioo6"),
	PINCTRL_PIN(115, "gpioo7"),

	PINCTRL_PIN(116, "gpiop0"),
	PINCTRL_PIN(117, "gpiop1"),
	PINCTRL_PIN(118, "gpiop2"),
	PINCTRL_PIN(119, "gpiop3"),
	PINCTRL_PIN(120, "gpiop4"),
	PINCTRL_PIN(121, "gpiop5"),
	PINCTRL_PIN(122, "gpiop6"),
	PINCTRL_PIN(123, "gpiop7"),

	PINCTRL_PIN(124, "gpioq0"),
	PINCTRL_PIN(125, "gpioq1"),
	PINCTRL_PIN(126, "gpioq2"),
	PINCTRL_PIN(127, "gpioq3"),
	PINCTRL_PIN(128, "gpioq4"),
	PINCTRL_PIN(129, "gpioq5"),
	PINCTRL_PIN(130, "gpioq6"),
	PINCTRL_PIN(131, "gpioq7"),

	PINCTRL_PIN(132, "gpior0"),
	PINCTRL_PIN(133, "gpior1"),
	PINCTRL_PIN(134, "gpior2"),
	PINCTRL_PIN(135, "gpior3"),
	PINCTRL_PIN(136, "gpior4"),
	PINCTRL_PIN(137, "gpior5"),
	PINCTRL_PIN(138, "gpior6"),
	PINCTRL_PIN(139, "gpior7"),

	PINCTRL_PIN(140, "gpios0"),
	PINCTRL_PIN(141, "gpios1"),
	PINCTRL_PIN(142, "gpios2"),
	PINCTRL_PIN(143, "gpios3"),
	PINCTRL_PIN(144, "gpios4"),
	PINCTRL_PIN(145, "gpios5"),
	PINCTRL_PIN(146, "gpios6"),
	PINCTRL_PIN(147, "gpios7"),

	PINCTRL_PIN(148, "gpiot0"),
	PINCTRL_PIN(149, "gpiot1"),
	PINCTRL_PIN(150, "gpiot2"),
	PINCTRL_PIN(151, "gpiot3"),
	PINCTRL_PIN(152, "gpiot4"),
	PINCTRL_PIN(153, "gpiot5"),
	PINCTRL_PIN(154, "gpiot6"),
	PINCTRL_PIN(155, "gpiot7"),

	PINCTRL_PIN(156, "gpiou0"),
	PINCTRL_PIN(157, "gpiou1"),
	PINCTRL_PIN(158, "gpiou2"),
	PINCTRL_PIN(159, "gpiou3"),
	PINCTRL_PIN(160, "gpiou4"),
	PINCTRL_PIN(161, "gpiou5"),
	PINCTRL_PIN(162, "gpiou6"),
	PINCTRL_PIN(163, "gpiou7"),

	PINCTRL_PIN(164, "gpiov0"),
	PINCTRL_PIN(165, "gpiov1"),
	PINCTRL_PIN(166, "gpiov2"),
	PINCTRL_PIN(167, "gpiov3"),
	PINCTRL_PIN(168, "gpiov4"),
	PINCTRL_PIN(169, "gpiov5"),
	PINCTRL_PIN(170, "gpiov6"),
	PINCTRL_PIN(171, "gpiov7"),

	PINCTRL_PIN(172, "gpiow0"),
	PINCTRL_PIN(173, "gpiow1"),
	PINCTRL_PIN(174, "gpiow2"),
	PINCTRL_PIN(175, "gpiow3"),
	PINCTRL_PIN(176, "gpiow4"),
	PINCTRL_PIN(177, "gpiow5"),
	PINCTRL_PIN(178, "gpiow6"),
	PINCTRL_PIN(179, "gpiow7"),

	PINCTRL_PIN(180, "gpiox0"),
	PINCTRL_PIN(181, "gpiox1"),
	PINCTRL_PIN(182, "gpiox2"),
	PINCTRL_PIN(183, "gpiox3"),
	PINCTRL_PIN(184, "gpiox4"),
	PINCTRL_PIN(185, "gpiox5"),
	PINCTRL_PIN(186, "gpiox6"),
	PINCTRL_PIN(187, "gpiox7"),

	PINCTRL_PIN(188, "gpioy0"),
	PINCTRL_PIN(189, "gpioy1"),
	PINCTRL_PIN(190, "gpioy2"),
	PINCTRL_PIN(191, "gpioy3"),
	PINCTRL_PIN(192, "gpioy4"),
	PINCTRL_PIN(193, "gpioy5"),
	PINCTRL_PIN(194, "gpioy6"),
	PINCTRL_PIN(195, "gpioy7"),

	PINCTRL_PIN(196, "gpioz0"),
	PINCTRL_PIN(197, "gpioz1"),
	PINCTRL_PIN(198, "gpioz2"),
	PINCTRL_PIN(199, "gpioz3"),
	PINCTRL_PIN(200, "gpioz4"),
	PINCTRL_PIN(201, "gpioz5"),
	PINCTRL_PIN(202, "gpioz6"),
	PINCTRL_PIN(203, "gpioz7"),

	PINCTRL_PIN(204, "gpioaa0"),
	PINCTRL_PIN(205, "gpioaa1"),
	PINCTRL_PIN(206, "gpioaa2"),
	PINCTRL_PIN(207, "gpioaa3"),
	PINCTRL_PIN(208, "gpioaa4"),
	PINCTRL_PIN(209, "gpioaa5"),
	PINCTRL_PIN(210, "gpioaa6"),
	PINCTRL_PIN(211, "gpioaa7"),

	PINCTRL_PIN(212, "gpiobb0"),
	PINCTRL_PIN(213, "gpiobb1"),
	PINCTRL_PIN(214, "gpiobb2"),
	PINCTRL_PIN(215, "gpiobb3"),
	PINCTRL_PIN(216, "gpiobb4"),
	PINCTRL_PIN(217, "gpiobb5"),
	PINCTRL_PIN(218, "gpiobb6"),
	PINCTRL_PIN(219, "gpiobb7"),

	PINCTRL_PIN(220, "gpiocc0"),
	PINCTRL_PIN(221, "gpiocc1"),
	PINCTRL_PIN(222, "gpiocc2"),
	PINCTRL_PIN(223, "gpiocc3"),
	PINCTRL_PIN(224, "gpiocc4"),
	PINCTRL_PIN(225, "gpiocc5"),
	PINCTRL_PIN(226, "gpiocc6"),
	PINCTRL_PIN(227, "gpiocc7"),

	PINCTRL_PIN(228, "gpiodd0"),

	PINCTRL_PIN(229, "gpioee0"),
	PINCTRL_PIN(230, "gpioee1"),
	PINCTRL_PIN(231, "gpioee2"),
	PINCTRL_PIN(232, "gpioee3"),
	PINCTRL_PIN(233, "gpioee4"),
	PINCTRL_PIN(234, "gpioee5"),
	PINCTRL_PIN(235, "gpioee6"),
	PINCTRL_PIN(236, "gpioee7"),

	PINCTRL_PIN(237, "gpioff0"),
	PINCTRL_PIN(238, "gpioff1"),
	PINCTRL_PIN(239, "gpioff2"),
	PINCTRL_PIN(240, "gpioff3"),

	PINCTRL_PIN(241, "jtag0"),
	PINCTRL_PIN(242, "jtag1"),
	PINCTRL_PIN(243, "jtag2"),
	PINCTRL_PIN(244, "jtag3"),
	PINCTRL_PIN(245, "jtag4"),

	PINCTRL_PIN(246, "aio0"),
	PINCTRL_PIN(247, "aio1"),
	PINCTRL_PIN(248, "aio2"),
	PINCTRL_PIN(249, "aio3"),
	PINCTRL_PIN(250, "aio4"),
	PINCTRL_PIN(251, "aio5"),
	PINCTRL_PIN(252, "aio6"),
	PINCTRL_PIN(253, "aio7"),
};

static const struct ls_pad_desc *ls_pad_lookup(unsigned int pin)
{
	if (pin >= LS_NUM_PINS) {
		return NULL;
	}
	return &ls_pad_table[pin];
}

static u32 ls_pu_reg_by_idx(unsigned int pu_idx)
{
	return LS_PU_BASE + pu_idx * LS_PU_STRIDE;
}

static u8 ls_pu_bit(const struct ls_pad_desc *pad)
{
	if (pad->pad_group == 2) {
		if (pad->pu_idx == 2) {
			return pad->bit >= 24 ? pad->bit - 16 : pad->bit;
		}
		if (pad->pu_idx == 3) {
			return pad->bit - 8;
		}
		if (pad->pu_idx == 4) {
			return pad->bit - 16;
		}
	}
	return pad->bit;
}

static const unsigned int ls_i2c0_scl_pins[] = { 164 };
static const unsigned int ls_i2c0_sda_pins[] = { 165 };
static const unsigned int ls_i2c1_scl_pins[] = { 166 };
static const unsigned int ls_i2c1_sda_pins[] = { 167 };

static const unsigned int ls_i2c2_scl_pins[] = { 168 };
static const unsigned int ls_i2c2_sda_pins[] = { 169 };
static const unsigned int ls_i2c3_scl_pins[] = { 170 };
static const unsigned int ls_i2c3_sda_pins[] = { 171 };

static const unsigned int ls_i2c4_scl_pins[] = { 172 };
static const unsigned int ls_i2c4_sda_pins[] = { 173 };
static const unsigned int ls_i2c5_scl_pins[] = { 174 };
static const unsigned int ls_i2c5_sda_pins[] = { 175 };
static const unsigned int ls_i2c6_scl_pins[] = { 176 };
static const unsigned int ls_i2c6_sda_pins[] = { 177 };
static const unsigned int ls_i2c7_scl_pins[] = { 178 };
static const unsigned int ls_i2c7_sda_pins[] = { 179 };

static const unsigned int ls_i2c8_scl_pins[] = { 180 };
static const unsigned int ls_i2c8_sda_pins[] = { 181 };
static const unsigned int ls_i2c9_scl_pins[] = { 182 };
static const unsigned int ls_i2c9_sda_pins[] = { 183 };
static const unsigned int ls_i2c10_scl_pins[] = { 184 };
static const unsigned int ls_i2c10_sda_pins[] = { 185 };
static const unsigned int ls_can0_tx_pins[] = { 184 };
static const unsigned int ls_can0_rx_pins[] = { 185 };
static const unsigned int ls_i2c11_scl_pins[] = { 186 };
static const unsigned int ls_i2c11_sda_pins[] = { 187 };

static const unsigned int ls_i2c12_scl_pins[] = { 60 };
static const unsigned int ls_i2c12_sda_pins[] = { 61 };
static const unsigned int ls_i2c13_scl_pins[] = { 62 };
static const unsigned int ls_i2c13_sda_pins[] = { 63 };
static const unsigned int ls_i2c14_scl_pins[] = { 64 };
static const unsigned int ls_i2c14_sda_pins[] = { 65 };
static const unsigned int ls_i2c15_scl_pins[] = { 66 };
static const unsigned int ls_i2c15_sda_pins[] = { 67 };

static const unsigned int ls_i2c0_scl1_pins[] = { 0 };
static const unsigned int ls_i2c0_sda1_pins[] = { 1 };
static const unsigned int ls_i2c1_scl1_pins[] = { 2 };
static const unsigned int ls_i2c1_sda1_pins[] = { 3 };
static const unsigned int ls_i2c2_scl1_pins[] = { 4 };
static const unsigned int ls_i2c2_sda1_pins[] = { 5 };
static const unsigned int ls_i2c3_scl1_pins[] = { 6 };
static const unsigned int ls_i2c3_sda1_pins[] = { 7 };

static const unsigned int ls_i2c4_scl1_pins[] = { 239 };
static const unsigned int ls_i2c4_sda1_pins[] = { 240 };

static const unsigned int ls_i2c8_scl1_pins[] = { 84 };
static const unsigned int ls_i2c8_sda1_pins[] = { 85 };
static const unsigned int ls_i2c9_scl1_pins[] = { 86 };
static const unsigned int ls_i2c9_sda1_pins[] = { 87 };
static const unsigned int ls_i2c10_scl1_pins[] = { 88 };
static const unsigned int ls_i2c10_sda1_pins[] = { 89 };
static const unsigned int ls_i2c11_scl1_pins[] = { 90 };
static const unsigned int ls_i2c11_sda1_pins[] = { 91 };

static const unsigned int ls_i2c12_scl1_pins[] = { 49 };
static const unsigned int ls_i2c12_sda1_pins[] = { 51 };
static const unsigned int ls_i2c13_scl1_pins[] = { 52 };
static const unsigned int ls_i2c13_sda1_pins[] = { 53 };
static const unsigned int ls_i2c14_scl1_pins[] = { 54 };
static const unsigned int ls_i2c14_sda1_pins[] = { 55 };

static const unsigned int ls_i2c15_scl1_pins[] = { 56 };
static const unsigned int ls_i2c15_sda1_pins[] = { 57 };

static const unsigned int ls_i3c_hv0_scl_pins[] = { 84 };
static const unsigned int ls_i3c_hv0_sda_pins[] = { 85 };
static const unsigned int ls_i3c_hv1_scl_pins[] = { 86 };
static const unsigned int ls_i3c_hv1_sda_pins[] = { 87 };
static const unsigned int ls_i3c_hv2_scl_pins[] = { 88 };
static const unsigned int ls_i3c_hv2_sda_pins[] = { 89 };
static const unsigned int ls_i3c_hv3_scl_pins[] = { 90 };
static const unsigned int ls_i3c_hv3_sda_pins[] = { 91 };

static const unsigned int ls_i3c4_scl_pins[] = { 68 };
static const unsigned int ls_i3c4_sda_pins[] = { 69 };
static const unsigned int ls_i3c5_scl_pins[] = { 70 };
static const unsigned int ls_i3c5_sda_pins[] = { 71 };
static const unsigned int ls_i3c6_scl_pins[] = { 72 };
static const unsigned int ls_i3c6_sda_pins[] = { 73 };
static const unsigned int ls_i3c7_scl_pins[] = { 74 };
static const unsigned int ls_i3c7_sda_pins[] = { 75 };

static const unsigned int ls_i3c8_scl_pins[] = { 76 };
static const unsigned int ls_i3c8_sda_pins[] = { 77 };
static const unsigned int ls_i3c9_scl_pins[] = { 78 };
static const unsigned int ls_i3c9_sda_pins[] = { 79 };
static const unsigned int ls_i3c10_scl_pins[] = { 80 };
static const unsigned int ls_i3c10_sda_pins[] = { 81 };
static const unsigned int ls_i3c11_scl_pins[] = { 82 };
static const unsigned int ls_i3c11_sda_pins[] = { 83 };

static const unsigned int ls_i3c12_scl_pins[] = { 60 };
static const unsigned int ls_i3c12_sda_pins[] = { 61 };
static const unsigned int ls_i3c13_scl_pins[] = { 62 };
static const unsigned int ls_i3c13_sda_pins[] = { 63 };
static const unsigned int ls_i3c14_scl_pins[] = { 64 };
static const unsigned int ls_i3c14_sda_pins[] = { 65 };
static const unsigned int ls_i3c15_scl_pins[] = { 66 };
static const unsigned int ls_i3c15_sda_pins[] = { 67 };

static const unsigned int ls_spi0_sck_pins[] = { 100 };
static const unsigned int ls_spi0_mosi_pins[] = { 101 };
static const unsigned int ls_spi0_miso_pins[] = { 102 };
static const unsigned int ls_spi0_cs0_pins[] = { 218 };

static const unsigned int ls_spi1_sck_pins[] = { 108 };
static const unsigned int ls_spi1_mosi_pins[] = { 109 };
static const unsigned int ls_spi1_miso_pins[] = { 110 };
static const unsigned int ls_spi1_cs0_pins[] = { 219 };

static const unsigned int ls_spi2_cs0_pins[] = { 116 };
static const unsigned int ls_spi2_sck_pins[] = { 117 };
static const unsigned int ls_spi2_mosi_pins[] = { 118 };
static const unsigned int ls_spi2_miso_pins[] = { 119 };

static const struct ls_pin_data ls_i2c0_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 8 },
};

static const struct ls_pin_data ls_i2c0_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 9 },
};

static const struct ls_pin_data ls_i2c1_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 10 },
};

static const struct ls_pin_data ls_i2c1_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 11 },
};

static const struct ls_pin_data ls_i2c2_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 12 },
};

static const struct ls_pin_data ls_i2c2_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 13 },
};

static const struct ls_pin_data ls_i2c3_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 14 },
};

static const struct ls_pin_data ls_i2c3_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 15 },
};

static const struct ls_pin_data ls_i2c4_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 16 },
};

static const struct ls_pin_data ls_i2c4_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 17 },
};

static const struct ls_pin_data ls_i2c5_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 18 },
};

static const struct ls_pin_data ls_i2c5_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 19 },
};

static const struct ls_pin_data ls_i2c6_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 20 },
};

static const struct ls_pin_data ls_i2c6_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 21 },
};

static const struct ls_pin_data ls_i2c7_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 22 },
};

static const struct ls_pin_data ls_i2c7_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 23 },
};

static const struct ls_pin_data ls_i2c8_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 24 },
};

static const struct ls_pin_data ls_i2c8_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 25 },
};

static const struct ls_pin_data ls_i2c9_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 26 },
};

static const struct ls_pin_data ls_i2c9_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 27 },
};

static const struct ls_pin_data ls_i2c10_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 28 },
};

static const struct ls_pin_data ls_i2c10_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 29 },
};

static const struct ls_pin_data ls_can0_tx_mux[] = {
	{ .func = 2, .reg_idx = 5, .bit = 28 },
};

static const struct ls_pin_data ls_can0_rx_mux[] = {
	{ .func = 2, .reg_idx = 5, .bit = 29,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 5), .ie_bit = 29 },
};

static const struct ls_pin_data ls_i2c11_scl_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 30 },
};

static const struct ls_pin_data ls_i2c11_sda_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 31 },
};

static const struct ls_pin_data ls_i2c12_scl_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 0 },
};

static const struct ls_pin_data ls_i2c12_sda_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 1 },
};

static const struct ls_pin_data ls_i2c13_scl_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 2 },
};

static const struct ls_pin_data ls_i2c13_sda_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 3 },
};

static const struct ls_pin_data ls_i2c14_scl_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 4 },
};

static const struct ls_pin_data ls_i2c14_sda_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 5 },
};

static const struct ls_pin_data ls_i2c15_scl_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 6 },
};

static const struct ls_pin_data ls_i2c15_sda_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 7 },
};

static const struct ls_pin_data ls_i2c0_scl1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 0 },
};

static const struct ls_pin_data ls_i2c0_sda1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 1 },
};

static const struct ls_pin_data ls_i2c1_scl1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 2 },
};

static const struct ls_pin_data ls_i2c1_sda1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 3 },
};

static const struct ls_pin_data ls_i2c2_scl1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 4 },
};

static const struct ls_pin_data ls_i2c2_sda1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 5 },
};

static const struct ls_pin_data ls_i2c3_scl1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 6 },
};

static const struct ls_pin_data ls_i2c3_sda1_mux[] = {
	{ .func = 4, .reg_idx = 0, .bit = 7 },
};

static const struct ls_pin_data ls_i2c4_scl1_mux[] = {
	{ .func = 2, .reg_idx = 6, .bit = 26 },
};

static const struct ls_pin_data ls_i2c4_sda1_mux[] = {
	{ .func = 2, .reg_idx = 6, .bit = 27 },
};

static const struct ls_pin_data ls_i2c8_scl1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 24 },
};

static const struct ls_pin_data ls_i2c8_sda1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 25 },
};

static const struct ls_pin_data ls_i2c9_scl1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 26 },
};

static const struct ls_pin_data ls_i2c9_sda1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 27 },
};

static const struct ls_pin_data ls_i2c10_scl1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 28 },
};

static const struct ls_pin_data ls_i2c10_sda1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 29 },
};

static const struct ls_pin_data ls_i2c11_scl1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 30 },
};

static const struct ls_pin_data ls_i2c11_sda1_mux[] = {
	{ .func = 2, .reg_idx = 2, .bit = 31 },
};

static const struct ls_pin_data ls_i2c12_scl1_mux[] = {
	{ .func = 4, .reg_idx = 1, .bit = 17 },
};

static const struct ls_pin_data ls_i2c12_sda1_mux[] = {
	{ .func = 4, .reg_idx = 1, .bit = 19 },
};

static const struct ls_pin_data ls_i2c13_scl1_mux[] = {
	{ .func = 4, .reg_idx = 1, .bit = 20 },
};

static const struct ls_pin_data ls_i2c13_sda1_mux[] = {
	{ .func = 4, .reg_idx = 1, .bit = 21 },
};

static const struct ls_pin_data ls_i2c14_scl1_mux[] = {
	{ .func = 4, .reg_idx = 1, .bit = 22 },
};

static const struct ls_pin_data ls_i2c14_sda1_mux[] = {
	{ .func = 4, .reg_idx = 1, .bit = 23 },
};

static const struct ls_pin_data ls_i2c15_scl1_mux[] = {
	{ .func = 2, .reg_idx = 1, .bit = 24 },
};

static const struct ls_pin_data ls_i2c15_sda1_mux[] = {
	{ .func = 2, .reg_idx = 1, .bit = 25 },
};

static const struct ls_pin_data ls_i3c_hv0_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 24 },
};

static const struct ls_pin_data ls_i3c_hv0_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 25 },
};

static const struct ls_pin_data ls_i3c_hv1_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 26 },
};

static const struct ls_pin_data ls_i3c_hv1_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 27 },
};

static const struct ls_pin_data ls_i3c_hv2_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 28 },
};

static const struct ls_pin_data ls_i3c_hv2_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 29 },
};

static const struct ls_pin_data ls_i3c_hv3_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 30 },
};

static const struct ls_pin_data ls_i3c_hv3_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 31 },
};

static const struct ls_pin_data ls_i3c4_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 8 },
};

static const struct ls_pin_data ls_i3c4_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 9 },
};

static const struct ls_pin_data ls_i3c5_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 10 },
};

static const struct ls_pin_data ls_i3c5_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 11 },
};

static const struct ls_pin_data ls_i3c6_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 12 },
};

static const struct ls_pin_data ls_i3c6_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 13 },
};

static const struct ls_pin_data ls_i3c7_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 14 },
};

static const struct ls_pin_data ls_i3c7_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 15 },
};

static const struct ls_pin_data ls_i3c8_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 16 },
};

static const struct ls_pin_data ls_i3c8_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 17 },
};

static const struct ls_pin_data ls_i3c9_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 18 },
};

static const struct ls_pin_data ls_i3c9_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 19 },
};

static const struct ls_pin_data ls_i3c10_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 20 },
};

static const struct ls_pin_data ls_i3c10_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 21 },
};

static const struct ls_pin_data ls_i3c11_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 22 },
};

static const struct ls_pin_data ls_i3c11_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 23 },
};

static const struct ls_pin_data ls_i3c12_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 0 },
};

static const struct ls_pin_data ls_i3c12_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 1 },
};

static const struct ls_pin_data ls_i3c13_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 2 },
};

static const struct ls_pin_data ls_i3c13_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 3 },
};

static const struct ls_pin_data ls_i3c14_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 4 },
};

static const struct ls_pin_data ls_i3c14_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 5 },
};

static const struct ls_pin_data ls_i3c15_scl_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 6 },
};

static const struct ls_pin_data ls_i3c15_sda_mux[] = {
	{ .func = 1, .reg_idx = 2, .bit = 7 },
};

static const struct ls_pin_data ls_spi0_sck_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 8 },
};

static const struct ls_pin_data ls_spi0_mosi_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 9 },
};

static const struct ls_pin_data ls_spi0_miso_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 10 },
};

static const struct ls_pin_data ls_spi0_cs0_mux[] = {
	{ .func = 1, .reg_idx = 7, .bit = 14 },
};

static const struct ls_pin_data ls_spi1_sck_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 16 },
};

static const struct ls_pin_data ls_spi1_mosi_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 17 },
};

static const struct ls_pin_data ls_spi1_miso_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 18 },
};

static const struct ls_pin_data ls_spi1_cs0_mux[] = {
	{ .func = 1, .reg_idx = 7, .bit = 15 },
};

static const struct ls_pin_data ls_spi2_cs0_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 24 },
};

static const struct ls_pin_data ls_spi2_sck_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 25 },
};

static const struct ls_pin_data ls_spi2_mosi_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 26 },
};

static const struct ls_pin_data ls_spi2_miso_mux[] = {
	{ .func = 1, .reg_idx = 3, .bit = 27 },
};

static const unsigned int ls_peci_pins[] = { 220 };
static const struct ls_pin_data ls_peci_mux[] = {
	{ .func = 1, .reg_idx = 7, .bit = 16,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 16 },
};

static const unsigned int ls_peci1_pins[] = { 221 };
static const struct ls_pin_data ls_peci1_mux[] = {
	{ .func = 1, .reg_idx = 7, .bit = 17 },
};

#define LS_PIN_GROUP(groupname)						\
	{								\
		.name = #groupname,					\
		.pins = ls_##groupname##_pins,				\
		.npins = ARRAY_SIZE(ls_##groupname##_pins),		\
		.mux = ls_##groupname##_mux,				\
		.nmux = ARRAY_SIZE(ls_##groupname##_mux),		\
		.i2c_mux_bit = LS_PINCTRL_NONE,					\
	}

#define LS_PWM_TACH_GROUP(_name, _pin, _func, _reg, _bit)		\
	static const unsigned int ls_##_name##_pins[] = { _pin };		\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = _func, .reg_idx = _reg, .bit = _bit },	\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

#define LS_TACH_GROUP(_name, _pin)					\
	static const unsigned int ls_##_name##_pins[] = { _pin };		\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = 1, .reg_idx = 0, .bit = _pin,			\
		  .ie_reg = LS_PAD_IE_ABCD, .ie_bit = _pin },		\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

LS_PWM_TACH_GROUP(pwm0, 24, 1, 0, 24);
LS_PWM_TACH_GROUP(pwm1, 25, 1, 0, 25);
LS_PWM_TACH_GROUP(pwm2, 26, 1, 0, 26);
LS_PWM_TACH_GROUP(pwm3, 27, 1, 0, 27);
LS_PWM_TACH_GROUP(pwm4, 28, 1, 0, 28);
LS_PWM_TACH_GROUP(pwm5, 29, 1, 0, 29);
LS_PWM_TACH_GROUP(pwm6, 30, 1, 0, 30);
LS_PWM_TACH_GROUP(pwm7, 31, 1, 0, 31);
LS_PWM_TACH_GROUP(pwm8, 50, 3, 1, 18);
LS_PWM_TACH_GROUP(pwm9, 51, 3, 1, 19);
LS_PWM_TACH_GROUP(pwm10, 52, 3, 1, 20);
LS_PWM_TACH_GROUP(pwm11, 53, 3, 1, 21);
LS_PWM_TACH_GROUP(pwm12, 54, 3, 1, 22);
LS_PWM_TACH_GROUP(pwm13, 55, 3, 1, 23);
LS_PWM_TACH_GROUP(pwm14, 56, 3, 1, 24);
LS_PWM_TACH_GROUP(pwm15, 57, 3, 1, 25);
LS_TACH_GROUP(tach0, 8);
LS_TACH_GROUP(tach1, 9);
LS_TACH_GROUP(tach2, 10);
LS_TACH_GROUP(tach3, 11);
LS_TACH_GROUP(tach4, 12);
LS_TACH_GROUP(tach5, 13);
LS_TACH_GROUP(tach6, 14);
LS_TACH_GROUP(tach7, 15);
LS_TACH_GROUP(tach8, 16);
LS_TACH_GROUP(tach9, 17);
LS_TACH_GROUP(tach10, 18);
LS_TACH_GROUP(tach11, 19);
LS_TACH_GROUP(tach12, 20);
LS_TACH_GROUP(tach13, 21);
LS_TACH_GROUP(tach14, 22);
LS_TACH_GROUP(tach15, 23);

#undef LS_PWM_TACH_GROUP
#undef LS_TACH_GROUP

#define LS_I2C_GROUP(groupname, muxbit, muxval)			\
	{								\
		.name = #groupname,					\
		.pins = ls_##groupname##_pins,				\
		.npins = ARRAY_SIZE(ls_##groupname##_pins),		\
		.mux = ls_##groupname##_mux,				\
		.nmux = ARRAY_SIZE(ls_##groupname##_mux),		\
		.i2c_mux_bit = muxbit,					\
		.i2c_mux_val = muxval,					\
	}

static const struct ls_pingroup ls_i2c0_scl_group = LS_I2C_GROUP(i2c0_scl, 0, 1);
static const struct ls_pingroup ls_i2c0_sda_group = LS_I2C_GROUP(i2c0_sda, 0, 1);
static const struct ls_pingroup ls_i2c1_scl_group = LS_I2C_GROUP(i2c1_scl, 1, 1);
static const struct ls_pingroup ls_i2c1_sda_group = LS_I2C_GROUP(i2c1_sda, 1, 1);

static const struct ls_pingroup ls_i2c0_scl1_group = LS_I2C_GROUP(i2c0_scl1, 0, 0);
static const struct ls_pingroup ls_i2c0_sda1_group = LS_I2C_GROUP(i2c0_sda1, 0, 0);
static const struct ls_pingroup ls_i2c1_scl1_group = LS_I2C_GROUP(i2c1_scl1, 1, 0);
static const struct ls_pingroup ls_i2c1_sda1_group = LS_I2C_GROUP(i2c1_sda1, 1, 0);

static const struct ls_pingroup ls_i2c2_scl_group = LS_I2C_GROUP(i2c2_scl, 2, 1);
static const struct ls_pingroup ls_i2c2_sda_group = LS_I2C_GROUP(i2c2_sda, 2, 1);
static const struct ls_pingroup ls_i2c3_scl_group = LS_I2C_GROUP(i2c3_scl, 3, 1);
static const struct ls_pingroup ls_i2c3_sda_group = LS_I2C_GROUP(i2c3_sda, 3, 1);

static const struct ls_pingroup ls_i2c2_scl1_group = LS_I2C_GROUP(i2c2_scl1, 2, 0);
static const struct ls_pingroup ls_i2c2_sda1_group = LS_I2C_GROUP(i2c2_sda1, 2, 0);
static const struct ls_pingroup ls_i2c3_scl1_group = LS_I2C_GROUP(i2c3_scl1, 3, 0);
static const struct ls_pingroup ls_i2c3_sda1_group = LS_I2C_GROUP(i2c3_sda1, 3, 0);

static const struct ls_pingroup ls_i2c4_scl_group = LS_I2C_GROUP(i2c4_scl, 4, 1);
static const struct ls_pingroup ls_i2c4_sda_group = LS_I2C_GROUP(i2c4_sda, 4, 1);

static const struct ls_pingroup ls_i2c4_scl1_group = LS_I2C_GROUP(i2c4_scl1, 4, 0);
static const struct ls_pingroup ls_i2c4_sda1_group = LS_I2C_GROUP(i2c4_sda1, 4, 0);

static const struct ls_pingroup ls_i2c5_scl_group = LS_I2C_GROUP(i2c5_scl, 5, 1);
static const struct ls_pingroup ls_i2c5_sda_group = LS_I2C_GROUP(i2c5_sda, 5, 1);
static const struct ls_pingroup ls_i2c6_scl_group = LS_I2C_GROUP(i2c6_scl, 6, 1);
static const struct ls_pingroup ls_i2c6_sda_group = LS_I2C_GROUP(i2c6_sda, 6, 1);
static const struct ls_pingroup ls_i2c7_scl_group = LS_I2C_GROUP(i2c7_scl, 7, 1);
static const struct ls_pingroup ls_i2c7_sda_group = LS_I2C_GROUP(i2c7_sda, 7, 1);

static const unsigned int ls_i2c5_smba_pins[] = { 189 };
static const struct ls_pin_data ls_i2c5_smba_mux[] = {
	{ .func = 2, .reg_idx = 6, .bit = 1,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 6), .ie_bit = 1 },
};

static const struct ls_pingroup ls_i2c5_smba_group = LS_PIN_GROUP(i2c5_smba);

static const struct ls_pingroup ls_i2c8_scl_group = LS_I2C_GROUP(i2c8_scl, 8, 1);
static const struct ls_pingroup ls_i2c8_sda_group = LS_I2C_GROUP(i2c8_sda, 8, 1);
static const struct ls_pingroup ls_i2c9_scl_group = LS_I2C_GROUP(i2c9_scl, 9, 1);
static const struct ls_pingroup ls_i2c9_sda_group = LS_I2C_GROUP(i2c9_sda, 9, 1);
static const struct ls_pingroup ls_i2c10_scl_group = LS_I2C_GROUP(i2c10_scl, 10, 1);
static const struct ls_pingroup ls_i2c10_sda_group = LS_I2C_GROUP(i2c10_sda, 10, 1);
static const struct ls_pingroup ls_i2c11_scl_group = LS_I2C_GROUP(i2c11_scl, 11, 1);
static const struct ls_pingroup ls_i2c11_sda_group = LS_I2C_GROUP(i2c11_sda, 11, 1);

static const struct ls_pingroup ls_i2c8_scl1_group = LS_I2C_GROUP(i2c8_scl1, 8, 0);
static const struct ls_pingroup ls_i2c8_sda1_group = LS_I2C_GROUP(i2c8_sda1, 8, 0);
static const struct ls_pingroup ls_i2c9_scl1_group = LS_I2C_GROUP(i2c9_scl1, 9, 0);
static const struct ls_pingroup ls_i2c9_sda1_group = LS_I2C_GROUP(i2c9_sda1, 9, 0);
static const struct ls_pingroup ls_i2c10_scl1_group = LS_I2C_GROUP(i2c10_scl1, 10, 0);
static const struct ls_pingroup ls_i2c10_sda1_group = LS_I2C_GROUP(i2c10_sda1, 10, 0);

static const struct ls_pingroup ls_can0_tx_group = LS_PIN_GROUP(can0_tx);
static const struct ls_pingroup ls_can0_rx_group = LS_PIN_GROUP(can0_rx);
static const struct ls_pingroup ls_i2c11_scl1_group = LS_I2C_GROUP(i2c11_scl1, 11, 0);
static const struct ls_pingroup ls_i2c11_sda1_group = LS_I2C_GROUP(i2c11_sda1, 11, 0);

static const struct ls_pingroup ls_i2c12_scl_group = LS_I2C_GROUP(i2c12_scl, 12, 1);
static const struct ls_pingroup ls_i2c12_sda_group = LS_I2C_GROUP(i2c12_sda, 12, 1);
static const struct ls_pingroup ls_i2c13_scl_group = LS_I2C_GROUP(i2c13_scl, 13, 1);
static const struct ls_pingroup ls_i2c13_sda_group = LS_I2C_GROUP(i2c13_sda, 13, 1);
static const struct ls_pingroup ls_i2c14_scl_group = LS_I2C_GROUP(i2c14_scl, 14, 1);
static const struct ls_pingroup ls_i2c14_sda_group = LS_I2C_GROUP(i2c14_sda, 14, 1);
static const struct ls_pingroup ls_i2c15_scl_group = LS_I2C_GROUP(i2c15_scl, 15, 1);
static const struct ls_pingroup ls_i2c15_sda_group = LS_I2C_GROUP(i2c15_sda, 15, 1);

static const struct ls_pingroup ls_i2c12_scl1_group = LS_I2C_GROUP(i2c12_scl1, 12, 0);
static const struct ls_pingroup ls_i2c12_sda1_group = LS_I2C_GROUP(i2c12_sda1, 12, 0);
static const struct ls_pingroup ls_i2c13_scl1_group = LS_I2C_GROUP(i2c13_scl1, 13, 0);
static const struct ls_pingroup ls_i2c13_sda1_group = LS_I2C_GROUP(i2c13_sda1, 13, 0);
static const struct ls_pingroup ls_i2c14_scl1_group = LS_I2C_GROUP(i2c14_scl1, 14, 0);
static const struct ls_pingroup ls_i2c14_sda1_group = LS_I2C_GROUP(i2c14_sda1, 14, 0);
static const struct ls_pingroup ls_i2c15_scl1_group = LS_I2C_GROUP(i2c15_scl1, 15, 0);
static const struct ls_pingroup ls_i2c15_sda1_group = LS_I2C_GROUP(i2c15_sda1, 15, 0);
static const struct ls_pingroup ls_spi0_sck_group = LS_PIN_GROUP(spi0_sck);
static const struct ls_pingroup ls_spi0_mosi_group = LS_PIN_GROUP(spi0_mosi);
static const struct ls_pingroup ls_spi0_miso_group = LS_PIN_GROUP(spi0_miso);
static const struct ls_pingroup ls_spi0_cs0_group = LS_PIN_GROUP(spi0_cs0);
static const struct ls_pingroup ls_peci_group = LS_PIN_GROUP(peci);
static const struct ls_pingroup ls_peci1_group = LS_PIN_GROUP(peci1);

static const struct ls_pingroup ls_spi1_sck_group = LS_PIN_GROUP(spi1_sck);
static const struct ls_pingroup ls_spi1_mosi_group = LS_PIN_GROUP(spi1_mosi);
static const struct ls_pingroup ls_spi1_miso_group = LS_PIN_GROUP(spi1_miso);
static const struct ls_pingroup ls_spi1_cs0_group = LS_PIN_GROUP(spi1_cs0);

static const struct ls_pingroup ls_spi2_cs0_group = LS_PIN_GROUP(spi2_cs0);
static const struct ls_pingroup ls_spi2_sck_group = LS_PIN_GROUP(spi2_sck);
static const struct ls_pingroup ls_spi2_mosi_group = LS_PIN_GROUP(spi2_mosi);
static const struct ls_pingroup ls_spi2_miso_group = LS_PIN_GROUP(spi2_miso);

static const struct ls_pingroup ls_i3c_hv0_scl_group = LS_PIN_GROUP(i3c_hv0_scl);
static const struct ls_pingroup ls_i3c_hv0_sda_group = LS_PIN_GROUP(i3c_hv0_sda);
static const struct ls_pingroup ls_i3c_hv1_scl_group = LS_PIN_GROUP(i3c_hv1_scl);
static const struct ls_pingroup ls_i3c_hv1_sda_group = LS_PIN_GROUP(i3c_hv1_sda);
static const struct ls_pingroup ls_i3c_hv2_scl_group = LS_PIN_GROUP(i3c_hv2_scl);
static const struct ls_pingroup ls_i3c_hv2_sda_group = LS_PIN_GROUP(i3c_hv2_sda);
static const struct ls_pingroup ls_i3c_hv3_scl_group = LS_PIN_GROUP(i3c_hv3_scl);
static const struct ls_pingroup ls_i3c_hv3_sda_group = LS_PIN_GROUP(i3c_hv3_sda);
static const struct ls_pingroup ls_i3c4_scl_group = LS_PIN_GROUP(i3c4_scl);
static const struct ls_pingroup ls_i3c4_sda_group = LS_PIN_GROUP(i3c4_sda);
static const struct ls_pingroup ls_i3c5_scl_group = LS_PIN_GROUP(i3c5_scl);
static const struct ls_pingroup ls_i3c5_sda_group = LS_PIN_GROUP(i3c5_sda);
static const struct ls_pingroup ls_i3c6_scl_group = LS_PIN_GROUP(i3c6_scl);
static const struct ls_pingroup ls_i3c6_sda_group = LS_PIN_GROUP(i3c6_sda);
static const struct ls_pingroup ls_i3c7_scl_group = LS_PIN_GROUP(i3c7_scl);
static const struct ls_pingroup ls_i3c7_sda_group = LS_PIN_GROUP(i3c7_sda);
static const struct ls_pingroup ls_i3c8_scl_group = LS_PIN_GROUP(i3c8_scl);
static const struct ls_pingroup ls_i3c8_sda_group = LS_PIN_GROUP(i3c8_sda);
static const struct ls_pingroup ls_i3c9_scl_group = LS_PIN_GROUP(i3c9_scl);
static const struct ls_pingroup ls_i3c9_sda_group = LS_PIN_GROUP(i3c9_sda);
static const struct ls_pingroup ls_i3c10_scl_group = LS_PIN_GROUP(i3c10_scl);
static const struct ls_pingroup ls_i3c10_sda_group = LS_PIN_GROUP(i3c10_sda);
static const struct ls_pingroup ls_i3c11_scl_group = LS_PIN_GROUP(i3c11_scl);
static const struct ls_pingroup ls_i3c11_sda_group = LS_PIN_GROUP(i3c11_sda);
static const struct ls_pingroup ls_i3c12_scl_group = LS_PIN_GROUP(i3c12_scl);
static const struct ls_pingroup ls_i3c12_sda_group = LS_PIN_GROUP(i3c12_sda);
static const struct ls_pingroup ls_i3c13_scl_group = LS_PIN_GROUP(i3c13_scl);
static const struct ls_pingroup ls_i3c13_sda_group = LS_PIN_GROUP(i3c13_sda);
static const struct ls_pingroup ls_i3c14_scl_group = LS_PIN_GROUP(i3c14_scl);
static const struct ls_pingroup ls_i3c14_sda_group = LS_PIN_GROUP(i3c14_sda);
static const struct ls_pingroup ls_i3c15_scl_group = LS_PIN_GROUP(i3c15_scl);
static const struct ls_pingroup ls_i3c15_sda_group = LS_PIN_GROUP(i3c15_sda);

static const unsigned int ls_vga_hs_pins[] = { 146 };
static const unsigned int ls_vga_vs_pins[] = { 147 };

static const struct ls_pin_data ls_vga_hs_mux[] = {
	{ .func = 1, .reg_idx = 4, .bit = 22 },
};

static const struct ls_pin_data ls_vga_vs_mux[] = {
	{ .func = 1, .reg_idx = 4, .bit = 23 },
};

static const struct ls_pingroup ls_vga_hs_group = LS_PIN_GROUP(vga_hs);
static const struct ls_pingroup ls_vga_vs_group = LS_PIN_GROUP(vga_vs);

static const unsigned int ls_fwspi_pins[] = {
	162, 163, 212, 213, 214, 215, 216, 217,
};

static const struct ls_pin_data ls_fwspi_mux[] = {
	{ .func = 1, .reg_idx = 5, .bit = 6,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 5), .ie_bit = 6 },
	{ .func = 1, .reg_idx = 5, .bit = 7,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 5), .ie_bit = 7 },
	{ .func = 1, .reg_idx = 7, .bit = 8 },
	{ .func = 1, .reg_idx = 7, .bit = 9 },
	{ .func = 1, .reg_idx = 7, .bit = 10 },
	{ .func = 1, .reg_idx = 7, .bit = 11 },
	{ .func = 1, .reg_idx = 7, .bit = 12,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 12 },
	{ .func = 1, .reg_idx = 7, .bit = 13,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 13 },
};

static const struct ls_pingroup ls_fwspi_group = {
	.name = "FWSPI",
	.pins = ls_fwspi_pins,
	.npins = ARRAY_SIZE(ls_fwspi_pins),
	.mux = ls_fwspi_mux,
	.nmux = ARRAY_SIZE(ls_fwspi_mux),
	.i2c_mux_bit = LS_PINCTRL_NONE,
};

static const unsigned int ls_sgpm0_pins[] = { 204, 205, 206, 207, 208 };
static const unsigned int ls_sgpm1_pins[] = { 209, 210, 211, 58, 59 };

static const struct ls_pin_data ls_sgpm0_mux[] = {
	{ .func = 1, .reg_idx = 7, .bit = 0 },
	{ .func = 1, .reg_idx = 7, .bit = 1 },
	{ .func = 1, .reg_idx = 7, .bit = 2 },
	{ .func = 1, .reg_idx = 7, .bit = 3,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 3 },
	{ .func = 1, .reg_idx = 7, .bit = 4,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 4 },
};

static const struct ls_pin_data ls_sgpm1_mux[] = {
	{ .func = 1, .reg_idx = 7, .bit = 5 },
	{ .func = 1, .reg_idx = 7, .bit = 6 },
	{ .func = 1, .reg_idx = 7, .bit = 7 },
	{ .func = 1, .reg_idx = 1, .bit = 26,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 1), .ie_bit = 26 },
	{ .func = 1, .reg_idx = 1, .bit = 27,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 1), .ie_bit = 27 },
};

static const struct ls_pingroup ls_sgpm0_group = LS_PIN_GROUP(sgpm0);
static const struct ls_pingroup ls_sgpm1_group = LS_PIN_GROUP(sgpm1);

static const unsigned int ls_adc_gpy_pins[] = {
	188, 189, 190, 191, 192, 193, 194, 195,
};

static const unsigned int ls_adc_gpz_pins[] = {
	196, 197, 198, 199, 200, 201, 202, 203,
};

static const unsigned int ls_adc_aio_pins[] = { 246, 247, 248, 249 };

static const struct ls_pingroup ls_adc_gpy_group = {
	.name = "adc_gpy",
	.pins = ls_adc_gpy_pins,
	.npins = ARRAY_SIZE(ls_adc_gpy_pins),
	.mux = NULL,
	.nmux = 0,
	.i2c_mux_bit = LS_PINCTRL_NONE,
};

static const struct ls_pingroup ls_adc_gpz_group = {
	.name = "adc_gpz",
	.pins = ls_adc_gpz_pins,
	.npins = ARRAY_SIZE(ls_adc_gpz_pins),
	.mux = NULL,
	.nmux = 0,
	.i2c_mux_bit = LS_PINCTRL_NONE,
};

static const struct ls_pingroup ls_adc_aio_group = {
	.name = "adc_aio",
	.pins = ls_adc_aio_pins,
	.npins = ARRAY_SIZE(ls_adc_aio_pins),
	.mux = NULL,
	.nmux = 0,
	.i2c_mux_bit = LS_PINCTRL_NONE,
};

static const unsigned int ls_sgpio_mon0_pins[] = { 204, 205, 207, 208 };
static const struct ls_pin_data ls_sgpio_mon0_mux[] = {
	{ .func = 2, .reg_idx = 7, .bit = 0,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 0 },
	{ .func = 2, .reg_idx = 7, .bit = 1,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 1 },
	{ .func = 2, .reg_idx = 7, .bit = 3,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 3 },
	{ .func = 2, .reg_idx = 7, .bit = 4,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 4 },
};

static const unsigned int ls_sgpio_mon1_pins[] = { 209, 210, 58, 59 };
static const struct ls_pin_data ls_sgpio_mon1_mux[] = {
	{ .func = 4, .reg_idx = 7, .bit = 5,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 5 },
	{ .func = 4, .reg_idx = 7, .bit = 6,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 7), .ie_bit = 6 },
	{ .func = 4, .reg_idx = 1, .bit = 26,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 1), .ie_bit = 26 },
	{ .func = 4, .reg_idx = 1, .bit = 27,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 1), .ie_bit = 27 },
};

static const struct ls_pingroup ls_sgpio_mon0_group = LS_PIN_GROUP(sgpio_mon0);
static const struct ls_pingroup ls_sgpio_mon1_group = LS_PIN_GROUP(sgpio_mon1);

#define LS_RMII1_GROUP(_name, _pin, _reg, _bit)				\
	static const unsigned int ls_##_name##_pins[] = { _pin };	\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = 1, .reg_idx = _reg, .bit = _bit },		\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

#define LS_RMII1_IE_GROUP(_name, _pin, _reg, _bit)			\
	static const unsigned int ls_##_name##_pins[] = { _pin };	\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = 1, .reg_idx = _reg, .bit = _bit,		\
		  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, _reg),		\
		  .ie_bit = _bit },					\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

LS_RMII1_IE_GROUP(rmii1_ref_clk, 148, 4, 24);
LS_RMII1_IE_GROUP(rmii1_rxd0,    150, 4, 26);
LS_RMII1_IE_GROUP(rmii1_rxd1,    151, 4, 27);
LS_RMII1_IE_GROUP(rmii1_crs_dv,  152, 4, 28);
LS_RMII1_GROUP(rmii1_txen,       155, 4, 31);
LS_RMII1_GROUP(rmii1_txd0,       156, 5,  0);
LS_RMII1_GROUP(rmii1_txd1,       157, 5,  1);

#undef LS_RMII1_IE_GROUP
#undef LS_RMII1_GROUP

#define LS_RGMII0_GROUP(_name, _pin, _bit)				\
	static const unsigned int ls_##_name##_pins[] = { _pin };	\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = 1, .reg_idx = 4, .bit = _bit },		\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

#define LS_RGMII0_IE_GROUP(_name, _pin, _bit)				\
	static const unsigned int ls_##_name##_pins[] = { _pin };	\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = 1, .reg_idx = 4, .bit = _bit,		\
		  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 4),		\
		  .ie_bit = _bit },					\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

LS_RGMII0_IE_GROUP(rgmii0_rxck,  132,  8);
LS_RGMII0_IE_GROUP(rgmii0_rxctl, 133,  9);
LS_RGMII0_IE_GROUP(rgmii0_rxd0,  134, 10);
LS_RGMII0_IE_GROUP(rgmii0_rxd1,  135, 11);
LS_RGMII0_IE_GROUP(rgmii0_rxd2,  136, 12);
LS_RGMII0_IE_GROUP(rgmii0_rxd3,  137, 13);
LS_RGMII0_GROUP(rgmii0_txck,     138, 14);
LS_RGMII0_GROUP(rgmii0_txctl,    139, 15);
LS_RGMII0_GROUP(rgmii0_txd0,     140, 16);
LS_RGMII0_GROUP(rgmii0_txd1,     141, 17);
LS_RGMII0_GROUP(rgmii0_txd2,     142, 18);
LS_RGMII0_GROUP(rgmii0_txd3,     143, 19);
LS_RGMII0_GROUP(mdc0,            144, 20);
LS_RGMII0_IE_GROUP(mdio0,        145, 21);

#undef LS_RGMII0_IE_GROUP
#undef LS_RGMII0_GROUP

static const unsigned int ls_mdio2_pins[] = { 124 };
static const struct ls_pin_data ls_mdio2_mux[] = {
	{ .func = 1, .reg_idx = 4, .bit = 0,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 4), .ie_bit = 0 },
};

static const struct ls_pingroup ls_mdio2_group = LS_PIN_GROUP(mdio2);

static const unsigned int ls_mdc2_pins[] = { 125 };
static const struct ls_pin_data ls_mdc2_mux[] = {
	{ .func = 1, .reg_idx = 4, .bit = 1 },
};

static const struct ls_pingroup ls_mdc2_group = LS_PIN_GROUP(mdc2);

#define LS_GENERIC_GROUP(_name, _pin, _func, _reg, _bit)		\
	static const unsigned int ls_##_name##_pins[] = { _pin };	\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = _func, .reg_idx = _reg, .bit = _bit },	\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

#define LS_GENERIC_IE_GROUP(_name, _pin, _func, _reg, _bit)		\
	static const unsigned int ls_##_name##_pins[] = { _pin };	\
	static const struct ls_pin_data ls_##_name##_mux[] = {		\
		{ .func = _func, .reg_idx = _reg, .bit = _bit,		\
		  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, _reg),		\
		  .ie_bit = _bit },					\
	};								\
	static const struct ls_pingroup ls_##_name##_group =		\
		LS_PIN_GROUP(_name)

LS_GENERIC_GROUP(espi0_ck,  96, 1, 3, 4);
LS_GENERIC_GROUP(espi0_cs,  97, 1, 3, 5);
LS_GENERIC_GROUP(espi0_d0,  92, 1, 3, 0);
LS_GENERIC_GROUP(espi0_d1,  93, 1, 3, 1);
LS_GENERIC_GROUP(espi0_d2,  94, 1, 3, 2);
LS_GENERIC_GROUP(espi0_d3,  95, 1, 3, 3);
LS_GENERIC_GROUP(espi0_rst, 99, 1, 3, 7);
LS_GENERIC_GROUP(espi0_alt, 98, 1, 3, 6);

LS_GENERIC_IE_GROUP(rgmii1_rxck,  148, 1, 4, 24);
LS_GENERIC_IE_GROUP(rgmii1_rxctl, 149, 1, 4, 25);
LS_GENERIC_IE_GROUP(rgmii1_rxd0,  150, 1, 4, 26);
LS_GENERIC_IE_GROUP(rgmii1_rxd1,  151, 1, 4, 27);
LS_GENERIC_IE_GROUP(rgmii1_rxd2,  152, 1, 4, 28);
LS_GENERIC_IE_GROUP(rgmii1_rxd3,  153, 1, 4, 29);
LS_GENERIC_GROUP(rgmii1_txck,     154, 1, 4, 30);
LS_GENERIC_GROUP(rgmii1_txctl,    155, 1, 4, 31);
LS_GENERIC_GROUP(rgmii1_txd0,     156, 1, 5, 0);
LS_GENERIC_GROUP(rgmii1_txd1,     157, 1, 5, 1);
LS_GENERIC_GROUP(rgmii1_txd2,     158, 1, 5, 2);
LS_GENERIC_GROUP(rgmii1_txd3,     159, 1, 5, 3);
LS_GENERIC_GROUP(mdc1,            160, 1, 5, 4);
LS_GENERIC_IE_GROUP(mdio1,        161, 1, 5, 5);

LS_GENERIC_IE_GROUP(sd0_clk,  0, 3, 0, 0);
LS_GENERIC_IE_GROUP(sd0_cdn,  1, 3, 0, 1);
LS_GENERIC_IE_GROUP(sd0_cmd,  2, 3, 0, 2);
LS_GENERIC_IE_GROUP(sd0_dat0, 4, 3, 0, 4);
LS_GENERIC_IE_GROUP(sd0_dat1, 5, 3, 0, 5);
LS_GENERIC_IE_GROUP(sd0_dat2, 6, 3, 0, 6);
LS_GENERIC_IE_GROUP(sd0_dat3, 7, 3, 0, 7);

LS_GENERIC_GROUP(sgpm0_ck,  204, 1, 7, 0);
LS_GENERIC_GROUP(sgpm0_ld,  205, 1, 7, 1);
LS_GENERIC_GROUP(sgpm0_ldr, 206, 1, 7, 2);
LS_GENERIC_IE_GROUP(sgpm0_o,   207, 1, 7, 3);
LS_GENERIC_IE_GROUP(sgpm0_i,   208, 1, 7, 4);

LS_GENERIC_GROUP(sgpm1_ck,  209, 1, 7, 5);
LS_GENERIC_GROUP(sgpm1_ld,  210, 1, 7, 6);
LS_GENERIC_GROUP(sgpm1_ldr, 211, 1, 7, 7);
LS_GENERIC_IE_GROUP(sgpm1_o,   58,  1, 1, 26);
LS_GENERIC_IE_GROUP(sgpm1_i,   59,  1, 1, 27);

LS_GENERIC_GROUP(wdtrst0, 50,  2, 1, 18);
LS_GENERIC_GROUP(wdtrst1, 51,  2, 1, 19);
LS_GENERIC_GROUP(wdtrst2, 52,  2, 1, 20);
LS_GENERIC_GROUP(wdtrst3, 53,  2, 1, 21);
LS_GENERIC_GROUP(wdtrst4, 209, 2, 7, 5);
LS_GENERIC_GROUP(wdtrst5, 210, 2, 7, 6);
LS_GENERIC_GROUP(wdtrst6, 211, 2, 7, 7);
LS_GENERIC_GROUP(wdtrst7, 58,  2, 1, 26);

#undef LS_GENERIC_IE_GROUP
#undef LS_GENERIC_GROUP

#define LS_EMMC_GROUP(_name, _pin, _func, _bit)				\
	static const unsigned int ls_emmc_##_name##_pins[] = { _pin };	\
	static const struct ls_pin_data ls_emmc_##_name##_mux[] = {	\
		{ .func = _func, .reg_idx = 6, .bit = _bit,		\
		  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 6),		\
		  .ie_bit = _bit },					\
	};								\
	static const struct ls_pingroup ls_emmc_##_name##_group =	\
		LS_PIN_GROUP(emmc_##_name)

LS_EMMC_GROUP(clk,  229, 1, 16);
LS_EMMC_GROUP(cmd,  230, 1, 17);
LS_EMMC_GROUP(dat0, 231, 1, 18);
LS_EMMC_GROUP(dat1, 232, 1, 19);
LS_EMMC_GROUP(dat2, 233, 1, 20);
LS_EMMC_GROUP(dat3, 234, 1, 21);
LS_EMMC_GROUP(dat4, 237, 2, 24);
LS_EMMC_GROUP(dat5, 238, 2, 25);
LS_EMMC_GROUP(dat6, 239, 1, 26);
LS_EMMC_GROUP(dat7, 240, 1, 27);

static const unsigned int ls_emmc_cdn_pins[] = { 235, 236 };
static const struct ls_pin_data ls_emmc_cdn_mux[] = {
	{ .func = 1, .reg_idx = 6, .bit = 22,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 6), .ie_bit = 22 },
	{ .func = 1, .reg_idx = 6, .bit = 23,
	  .ie_reg = LS_PAD_REG(LS_PAD_IE_ABCD, 6), .ie_bit = 23 },
};

static const struct ls_pingroup ls_emmc_cdn_group = LS_PIN_GROUP(emmc_cdn);

static const unsigned int ls_emmc_rst_n_pins[] = { 131 };
static const struct ls_pin_data ls_emmc_rst_n_mux[] = {
	{ .func = 2, .reg_idx = 4, .bit = 7 },
};

static const struct ls_pingroup ls_emmc_rst_n_group =
	LS_PIN_GROUP(emmc_rst_n);

#undef LS_EMMC_GROUP

#undef LS_PIN_GROUP

static const unsigned int ls_uart_pad_pins[] = {
	68, 69, 70, 71, 72, 73, 74, 75, 76, 77, 78, 79, 80, 81,
};

#define LS_UART_GROUP(_name, _padi, _dir)				\
	{								\
		.name = _name,						\
		.pins = &ls_uart_pad_pins[_padi],			\
		.npins = 1,						\
		.dir = LS_UART_DIR_##_dir,				\
		.pad = _padi,						\
		.i2c_mux_bit = LS_PINCTRL_NONE,					\
	}

static const struct ls_pingroup ls_pad_uart0_rx_group =
	LS_UART_GROUP("pad_uart0-rx", 0, RX);
static const struct ls_pingroup ls_pad_uart0_tx_group =
	LS_UART_GROUP("pad_uart0-tx", 0, TX);
static const struct ls_pingroup ls_pad_uart1_rx_group =
	LS_UART_GROUP("pad_uart1-rx", 1, RX);
static const struct ls_pingroup ls_pad_uart1_tx_group =
	LS_UART_GROUP("pad_uart1-tx", 1, TX);
static const struct ls_pingroup ls_pad_uart2_rx_group =
	LS_UART_GROUP("pad_uart2-rx", 2, RX);
static const struct ls_pingroup ls_pad_uart2_tx_group =
	LS_UART_GROUP("pad_uart2-tx", 2, TX);
static const struct ls_pingroup ls_pad_uart30_rx_group =
	LS_UART_GROUP("pad_uart30-rx", 3, RX);
static const struct ls_pingroup ls_pad_uart30_tx_group =
	LS_UART_GROUP("pad_uart30-tx", 3, TX);
static const struct ls_pingroup ls_pad_uart4_rx_group =
	LS_UART_GROUP("pad_uart4-rx", 4, RX);
static const struct ls_pingroup ls_pad_uart4_tx_group =
	LS_UART_GROUP("pad_uart4-tx", 4, TX);
static const struct ls_pingroup ls_pad_uart5_rx_group =
	LS_UART_GROUP("pad_uart5-rx", 5, RX);
static const struct ls_pingroup ls_pad_uart5_tx_group =
	LS_UART_GROUP("pad_uart5-tx", 5, TX);
static const struct ls_pingroup ls_pad_uart6_rx_group =
	LS_UART_GROUP("pad_uart6-rx", 6, RX);
static const struct ls_pingroup ls_pad_uart6_tx_group =
	LS_UART_GROUP("pad_uart6-tx", 6, TX);
static const struct ls_pingroup ls_pad_uart7_rx_group =
	LS_UART_GROUP("pad_uart7-rx", 7, RX);
static const struct ls_pingroup ls_pad_uart7_tx_group =
	LS_UART_GROUP("pad_uart7-tx", 7, TX);
static const struct ls_pingroup ls_pad_uart8_rx_group =
	LS_UART_GROUP("pad_uart8-rx", 8, RX);
static const struct ls_pingroup ls_pad_uart8_tx_group =
	LS_UART_GROUP("pad_uart8-tx", 8, TX);
static const struct ls_pingroup ls_pad_uart9_rx_group =
	LS_UART_GROUP("pad_uart9-rx", 9, RX);
static const struct ls_pingroup ls_pad_uart9_tx_group =
	LS_UART_GROUP("pad_uart9-tx", 9, TX);
static const struct ls_pingroup ls_pad_uart10_rx_group =
	LS_UART_GROUP("pad_uart10-rx", 10, RX);
static const struct ls_pingroup ls_pad_uart10_tx_group =
	LS_UART_GROUP("pad_uart10-tx", 10, TX);
static const struct ls_pingroup ls_pad_uart11_rx_group =
	LS_UART_GROUP("pad_uart11-rx", 11, RX);
static const struct ls_pingroup ls_pad_uart11_tx_group =
	LS_UART_GROUP("pad_uart11-tx", 11, TX);
static const struct ls_pingroup ls_pad_uart12_rx_group =
	LS_UART_GROUP("pad_uart12-rx", 12, RX);
static const struct ls_pingroup ls_pad_uart12_tx_group =
	LS_UART_GROUP("pad_uart12-tx", 12, TX);
static const struct ls_pingroup ls_pad_uart31_rx_group =
	LS_UART_GROUP("pad_uart31-rx", 13, RX);
static const struct ls_pingroup ls_pad_uart31_tx_group =
	LS_UART_GROUP("pad_uart31-tx", 13, TX);

#undef LS_UART_GROUP

static const struct ls_pingroup *ls_pingroups[] = {
	&ls_i2c0_scl_group,
	&ls_i2c0_sda_group,
	&ls_i2c0_scl1_group,
	&ls_i2c0_sda1_group,
	&ls_i2c1_scl_group,
	&ls_i2c1_sda_group,
	&ls_i2c1_scl1_group,
	&ls_i2c1_sda1_group,
	&ls_i2c2_scl_group,
	&ls_i2c2_sda_group,
	&ls_i2c2_scl1_group,
	&ls_i2c2_sda1_group,
	&ls_i2c3_scl_group,
	&ls_i2c3_sda_group,
	&ls_i2c3_scl1_group,
	&ls_i2c3_sda1_group,
	&ls_i2c4_scl_group,
	&ls_i2c4_sda_group,
	&ls_i2c4_scl1_group,
	&ls_i2c4_sda1_group,
	&ls_i2c5_scl_group,
	&ls_i2c5_sda_group,
	&ls_i2c5_smba_group,
	&ls_i2c6_scl_group,
	&ls_i2c6_sda_group,
	&ls_i2c7_scl_group,
	&ls_i2c7_sda_group,
	&ls_i2c8_scl_group,
	&ls_i2c8_sda_group,
	&ls_i2c8_scl1_group,
	&ls_i2c8_sda1_group,
	&ls_i2c9_scl_group,
	&ls_i2c9_sda_group,
	&ls_i2c9_scl1_group,
	&ls_i2c9_sda1_group,
	&ls_i2c10_scl_group,
	&ls_i2c10_sda_group,
	&ls_i2c10_scl1_group,
	&ls_i2c10_sda1_group,
	&ls_can0_tx_group,
	&ls_can0_rx_group,
	&ls_i2c11_scl_group,
	&ls_i2c11_sda_group,
	&ls_i2c11_scl1_group,
	&ls_i2c11_sda1_group,
	&ls_i2c12_scl_group,
	&ls_i2c12_sda_group,
	&ls_i2c12_scl1_group,
	&ls_i2c12_sda1_group,
	&ls_i2c13_scl_group,
	&ls_i2c13_sda_group,
	&ls_i2c13_scl1_group,
	&ls_i2c13_sda1_group,
	&ls_i2c14_scl_group,
	&ls_i2c14_sda_group,
	&ls_i2c14_scl1_group,
	&ls_i2c14_sda1_group,
	&ls_i2c15_scl_group,
	&ls_i2c15_sda_group,
	&ls_i2c15_scl1_group,
	&ls_i2c15_sda1_group,
	&ls_spi0_sck_group,
	&ls_spi0_mosi_group,
	&ls_spi0_miso_group,
	&ls_spi0_cs0_group,
	&ls_spi1_sck_group,
	&ls_spi1_mosi_group,
	&ls_spi1_miso_group,
	&ls_spi1_cs0_group,
	&ls_spi2_cs0_group,
	&ls_spi2_sck_group,
	&ls_spi2_mosi_group,
	&ls_spi2_miso_group,
	&ls_vga_hs_group,
	&ls_vga_vs_group,
	&ls_fwspi_group,
	&ls_sgpm0_group,
	&ls_sgpm1_group,
	&ls_sgpio_mon0_group,
	&ls_sgpio_mon1_group,
	&ls_rmii1_ref_clk_group, &ls_rmii1_rxd0_group,
	&ls_rmii1_rxd1_group,	&ls_rmii1_crs_dv_group,
	&ls_rmii1_txen_group,	&ls_rmii1_txd0_group,
	&ls_rmii1_txd1_group,
	&ls_rgmii0_rxck_group,	&ls_rgmii0_rxctl_group,
	&ls_rgmii0_rxd0_group,	&ls_rgmii0_rxd1_group,
	&ls_rgmii0_rxd2_group,	&ls_rgmii0_rxd3_group,
	&ls_rgmii0_txck_group,	&ls_rgmii0_txctl_group,
	&ls_rgmii0_txd0_group,	&ls_rgmii0_txd1_group,
	&ls_rgmii0_txd2_group,	&ls_rgmii0_txd3_group,
	&ls_mdc0_group,		&ls_mdio0_group,
	&ls_mdio2_group,		&ls_mdc2_group,
	&ls_espi0_ck_group,	&ls_espi0_cs_group,
	&ls_espi0_d0_group,	&ls_espi0_d1_group,
	&ls_espi0_d2_group,	&ls_espi0_d3_group,
	&ls_espi0_rst_group,	&ls_espi0_alt_group,
	&ls_rgmii1_rxck_group,	&ls_rgmii1_rxctl_group,
	&ls_rgmii1_rxd0_group,	&ls_rgmii1_rxd1_group,
	&ls_rgmii1_rxd2_group,	&ls_rgmii1_rxd3_group,
	&ls_rgmii1_txck_group,	&ls_rgmii1_txctl_group,
	&ls_rgmii1_txd0_group,	&ls_rgmii1_txd1_group,
	&ls_rgmii1_txd2_group,	&ls_rgmii1_txd3_group,
	&ls_mdc1_group,		&ls_mdio1_group,
	&ls_sd0_clk_group,	&ls_sd0_cdn_group,
	&ls_sd0_cmd_group,	&ls_sd0_dat0_group,
	&ls_sd0_dat1_group,	&ls_sd0_dat2_group,
	&ls_sd0_dat3_group,
	&ls_sgpm0_ck_group,	&ls_sgpm0_ld_group,
	&ls_sgpm0_ldr_group,	&ls_sgpm0_o_group,
	&ls_sgpm0_i_group,
	&ls_sgpm1_ck_group,	&ls_sgpm1_ld_group,
	&ls_sgpm1_ldr_group,	&ls_sgpm1_o_group,
	&ls_sgpm1_i_group,
	&ls_wdtrst0_group,	&ls_wdtrst1_group,
	&ls_wdtrst2_group,	&ls_wdtrst3_group,
	&ls_wdtrst4_group,	&ls_wdtrst5_group,
	&ls_wdtrst6_group,	&ls_wdtrst7_group,
	&ls_emmc_clk_group,	&ls_emmc_cmd_group,
	&ls_emmc_dat0_group,	&ls_emmc_dat1_group,
	&ls_emmc_dat2_group,	&ls_emmc_dat3_group,
	&ls_emmc_dat4_group,	&ls_emmc_dat5_group,
	&ls_emmc_dat6_group,	&ls_emmc_dat7_group,
	&ls_emmc_cdn_group,	&ls_emmc_rst_n_group,

	&ls_pad_uart0_rx_group,	&ls_pad_uart0_tx_group,
	&ls_pad_uart1_rx_group,	&ls_pad_uart1_tx_group,
	&ls_pad_uart2_rx_group,	&ls_pad_uart2_tx_group,
	&ls_pad_uart30_rx_group, &ls_pad_uart30_tx_group,
	&ls_pad_uart4_rx_group,	&ls_pad_uart4_tx_group,
	&ls_pad_uart5_rx_group,	&ls_pad_uart5_tx_group,
	&ls_pad_uart6_rx_group,	&ls_pad_uart6_tx_group,
	&ls_pad_uart7_rx_group,	&ls_pad_uart7_tx_group,
	&ls_pad_uart8_rx_group,	&ls_pad_uart8_tx_group,
	&ls_pad_uart9_rx_group,	&ls_pad_uart9_tx_group,
	&ls_pad_uart10_rx_group, &ls_pad_uart10_tx_group,
	&ls_pad_uart11_rx_group, &ls_pad_uart11_tx_group,
	&ls_pad_uart12_rx_group, &ls_pad_uart12_tx_group,
	&ls_pad_uart31_rx_group, &ls_pad_uart31_tx_group,
	&ls_peci_group,
	&ls_peci1_group,
	&ls_adc_gpy_group,	&ls_adc_gpz_group,	&ls_adc_aio_group,
	&ls_i3c_hv0_scl_group,	&ls_i3c_hv0_sda_group,
	&ls_i3c_hv1_scl_group,	&ls_i3c_hv1_sda_group,
	&ls_i3c_hv2_scl_group,	&ls_i3c_hv2_sda_group,
	&ls_i3c_hv3_scl_group,	&ls_i3c_hv3_sda_group,
	&ls_i3c4_scl_group,	&ls_i3c4_sda_group,
	&ls_i3c5_scl_group,	&ls_i3c5_sda_group,
	&ls_i3c6_scl_group,	&ls_i3c6_sda_group,
	&ls_i3c7_scl_group,	&ls_i3c7_sda_group,
	&ls_i3c8_scl_group,	&ls_i3c8_sda_group,
	&ls_i3c9_scl_group,	&ls_i3c9_sda_group,
	&ls_i3c10_scl_group,	&ls_i3c10_sda_group,
	&ls_i3c11_scl_group,	&ls_i3c11_sda_group,
	&ls_i3c12_scl_group,	&ls_i3c12_sda_group,
	&ls_i3c13_scl_group,	&ls_i3c13_sda_group,
	&ls_i3c14_scl_group,	&ls_i3c14_sda_group,
	&ls_i3c15_scl_group,	&ls_i3c15_sda_group,
	&ls_pwm0_group,		&ls_pwm1_group,		&ls_pwm2_group,
	&ls_pwm3_group,		&ls_pwm4_group,		&ls_pwm5_group,
	&ls_pwm6_group,		&ls_pwm7_group,		&ls_pwm8_group,
	&ls_pwm9_group,		&ls_pwm10_group,	&ls_pwm11_group,
	&ls_pwm12_group,	&ls_pwm13_group,	&ls_pwm14_group,
	&ls_pwm15_group,	&ls_tach0_group,	&ls_tach1_group,
	&ls_tach2_group,	&ls_tach3_group,	&ls_tach4_group,
	&ls_tach5_group,	&ls_tach6_group,	&ls_tach7_group,
	&ls_tach8_group,	&ls_tach9_group,	&ls_tach10_group,
	&ls_tach11_group,	&ls_tach12_group,	&ls_tach13_group,
	&ls_tach14_group,	&ls_tach15_group,
};

static const char * const ls_i2c0_func_groups[] = {
	"i2c0_scl", "i2c0_sda", "i2c0_scl1", "i2c0_sda1",
};

static const char * const ls_i2c1_func_groups[] = {
	"i2c1_scl", "i2c1_sda", "i2c1_scl1", "i2c1_sda1",
};

static const char * const ls_i2c2_func_groups[] = {
	"i2c2_scl", "i2c2_sda", "i2c2_scl1", "i2c2_sda1",
};

static const char * const ls_i2c3_func_groups[] = {
	"i2c3_scl", "i2c3_sda", "i2c3_scl1", "i2c3_sda1",
};

static const char * const ls_i2c4_func_groups[] = {
	"i2c4_scl", "i2c4_sda", "i2c4_scl1", "i2c4_sda1",
};

static const char * const ls_i2c5_func_groups[] = {
	"i2c5_scl", "i2c5_sda", "i2c5_smba",
};

static const char * const ls_i2c6_func_groups[] = {
	"i2c6_scl", "i2c6_sda",
};

static const char * const ls_i2c7_func_groups[] = {
	"i2c7_scl", "i2c7_sda",
};

static const char * const ls_i2c8_func_groups[] = {
	"i2c8_scl", "i2c8_sda", "i2c8_scl1", "i2c8_sda1",
};

static const char * const ls_i2c9_func_groups[] = {
	"i2c9_scl", "i2c9_sda", "i2c9_scl1", "i2c9_sda1",
};

static const char * const ls_i2c10_func_groups[] = {
	"i2c10_scl", "i2c10_sda", "i2c10_scl1", "i2c10_sda1",
};

static const char * const ls_can0_func_groups[] = {
	"can0_tx", "can0_rx",
};

static const char * const ls_i2c11_func_groups[] = {
	"i2c11_scl", "i2c11_sda", "i2c11_scl1", "i2c11_sda1",
};

static const char * const ls_i2c12_func_groups[] = {
	"i2c12_scl", "i2c12_sda", "i2c12_scl1", "i2c12_sda1",
};

static const char * const ls_i2c13_func_groups[] = {
	"i2c13_scl", "i2c13_sda", "i2c13_scl1", "i2c13_sda1",
};

static const char * const ls_i2c14_func_groups[] = {
	"i2c14_scl", "i2c14_sda", "i2c14_scl1", "i2c14_sda1",
};

static const char * const ls_i2c15_func_groups[] = {
	"i2c15_scl", "i2c15_sda", "i2c15_scl1", "i2c15_sda1",
};

static const char * const ls_spi0_func_groups[] = {
	"spi0_sck", "spi0_mosi", "spi0_miso", "spi0_cs0",
};

static const char * const ls_spi1_func_groups[] = {
	"spi1_sck", "spi1_mosi", "spi1_miso", "spi1_cs0",
};

static const char * const ls_spi2_func_groups[] = {
	"spi2_sck", "spi2_mosi", "spi2_miso", "spi2_cs0",
};

static const char * const ls_fwspi_func_groups[] = {
	"FWSPI",
};

static const char * const ls_vga_func_groups[] = {
	"vga_hs", "vga_vs",
};

static const char * const ls_sgpm0_func_groups[] = {
	"sgpm0_ck", "sgpm0_ld", "sgpm0_ldr", "sgpm0_o", "sgpm0_i",
};

static const char * const ls_sgpm1_func_groups[] = {
	"sgpm1_ck", "sgpm1_ld", "sgpm1_ldr", "sgpm1_o", "sgpm1_i",
};

static const char * const ls_espi0_func_groups[] = {
	"espi0_ck", "espi0_cs", "espi0_d0", "espi0_d1",
	"espi0_d2", "espi0_d3", "espi0_rst", "espi0_alt",
};

static const char * const ls_rgmii1_func_groups[] = {
	"rgmii1_rxck", "rgmii1_rxctl",
	"rgmii1_rxd0", "rgmii1_rxd1", "rgmii1_rxd2", "rgmii1_rxd3",
	"rgmii1_txck", "rgmii1_txctl",
	"rgmii1_txd0", "rgmii1_txd1", "rgmii1_txd2", "rgmii1_txd3",
	"mdc1", "mdio1",
};

static const char * const ls_sd0_func_groups[] = {
	"sd0_cmd", "sd0_clk", "sd0_dat0", "sd0_dat1",
	"sd0_dat2", "sd0_dat3", "sd0_cdn",
};

static const char * const ls_wdtrst0_func_groups[] = { "wdtrst0" };
static const char * const ls_wdtrst1_func_groups[] = { "wdtrst1" };
static const char * const ls_wdtrst2_func_groups[] = { "wdtrst2" };
static const char * const ls_wdtrst3_func_groups[] = { "wdtrst3" };
static const char * const ls_wdtrst4_func_groups[] = { "wdtrst4" };
static const char * const ls_wdtrst5_func_groups[] = { "wdtrst5" };
static const char * const ls_wdtrst6_func_groups[] = { "wdtrst6" };
static const char * const ls_wdtrst7_func_groups[] = { "wdtrst7" };
static const char * const ls_sgpio_mon0_func_groups[] = {
	"sgpio_mon0",
};

static const char * const ls_sgpio_mon1_func_groups[] = {
	"sgpio_mon1",
};

static const char * const ls_rmii1_func_groups[] = {
	"rmii1_ref_clk", "rmii1_rxd0", "rmii1_rxd1", "rmii1_crs_dv",
	"rmii1_txen", "rmii1_txd0", "rmii1_txd1",
};

static const char * const ls_rgmii0_func_groups[] = {
	"rgmii0_rxck", "rgmii0_rxctl",
	"rgmii0_rxd0", "rgmii0_rxd1", "rgmii0_rxd2", "rgmii0_rxd3",
	"rgmii0_txck", "rgmii0_txctl",
	"rgmii0_txd0", "rgmii0_txd1", "rgmii0_txd2", "rgmii0_txd3",
	"mdc0", "mdio0",
};

static const char * const ls_mdio2_func_groups[] = {
	"mdc2", "mdio2",
};

static const char * const ls_emmc_func_groups[] = {
	"emmc_clk", "emmc_cmd",
	"emmc_dat0", "emmc_dat1", "emmc_dat2", "emmc_dat3",
	"emmc_dat4", "emmc_dat5", "emmc_dat6", "emmc_dat7",
	"emmc_cdn", "emmc_rst_n",
};

static const char * const ls_uart_func_groups[] = {
	"pad_uart0-rx",		"pad_uart0-tx",
	"pad_uart1-rx",		"pad_uart1-tx",
	"pad_uart2-rx",		"pad_uart2-tx",
	"pad_uart30-rx",	"pad_uart30-tx",
	"pad_uart4-rx",		"pad_uart4-tx",
	"pad_uart5-rx",		"pad_uart5-tx",
	"pad_uart6-rx",		"pad_uart6-tx",
	"pad_uart7-rx",		"pad_uart7-tx",
	"pad_uart8-rx",		"pad_uart8-tx",
	"pad_uart9-rx",		"pad_uart9-tx",
	"pad_uart10-rx",	"pad_uart10-tx",
	"pad_uart11-rx",	"pad_uart11-tx",
	"pad_uart12-rx",	"pad_uart12-tx",
	"pad_uart31-rx",	"pad_uart31-tx",
};

#define LS_UART_FUNC(_ip)						\
	{								\
		.name = "ip_uart" #_ip,					\
		.groups = ls_uart_func_groups,				\
		.ngroups = ARRAY_SIZE(ls_uart_func_groups),		\
		.ip = _ip,						\
	}

#define LS_PWM_TACH_FUNC(_name)						\
	{								\
		.name = #_name,						\
		.groups = ls_##_name##_func_groups,			\
		.ngroups = ARRAY_SIZE(ls_##_name##_func_groups),	\
		.ip = -1,						\
	}

static const char * const ls_peci_func_groups[] = { "peci", "peci1" };

static const char * const ls_adc_func_groups[] = {
	"adc_gpy", "adc_gpz", "adc_aio",
};

static const char * const ls_i3c_hv0_func_groups[] = {
	"i3c_hv0_scl", "i3c_hv0_sda",
};

static const char * const ls_i3c_hv1_func_groups[] = {
	"i3c_hv1_scl", "i3c_hv1_sda",
};

static const char * const ls_i3c_hv2_func_groups[] = {
	"i3c_hv2_scl", "i3c_hv2_sda",
};

static const char * const ls_i3c_hv3_func_groups[] = {
	"i3c_hv3_scl", "i3c_hv3_sda",
};

static const char * const ls_i3c4_func_groups[] = {
	"i3c4_scl", "i3c4_sda",
};

static const char * const ls_i3c5_func_groups[] = {
	"i3c5_scl", "i3c5_sda",
};

static const char * const ls_i3c6_func_groups[] = {
	"i3c6_scl", "i3c6_sda",
};

static const char * const ls_i3c7_func_groups[] = {
	"i3c7_scl", "i3c7_sda",
};

static const char * const ls_i3c8_func_groups[] = {
	"i3c8_scl", "i3c8_sda",
};

static const char * const ls_i3c9_func_groups[] = {
	"i3c9_scl", "i3c9_sda",
};

static const char * const ls_i3c10_func_groups[] = {
	"i3c10_scl", "i3c10_sda",
};

static const char * const ls_i3c11_func_groups[] = {
	"i3c11_scl", "i3c11_sda",
};

static const char * const ls_i3c12_func_groups[] = {
	"i3c12_scl", "i3c12_sda",
};

static const char * const ls_i3c13_func_groups[] = {
	"i3c13_scl", "i3c13_sda",
};

static const char * const ls_i3c14_func_groups[] = {
	"i3c14_scl", "i3c14_sda",
};

static const char * const ls_i3c15_func_groups[] = {
	"i3c15_scl", "i3c15_sda",
};

static const char * const ls_pwm0_func_groups[] = { "pwm0" };
static const char * const ls_pwm1_func_groups[] = { "pwm1" };
static const char * const ls_pwm2_func_groups[] = { "pwm2" };
static const char * const ls_pwm3_func_groups[] = { "pwm3" };
static const char * const ls_pwm4_func_groups[] = { "pwm4" };
static const char * const ls_pwm5_func_groups[] = { "pwm5" };
static const char * const ls_pwm6_func_groups[] = { "pwm6" };
static const char * const ls_pwm7_func_groups[] = { "pwm7" };
static const char * const ls_pwm8_func_groups[] = { "pwm8" };
static const char * const ls_pwm9_func_groups[] = { "pwm9" };
static const char * const ls_pwm10_func_groups[] = { "pwm10" };
static const char * const ls_pwm11_func_groups[] = { "pwm11" };
static const char * const ls_pwm12_func_groups[] = { "pwm12" };
static const char * const ls_pwm13_func_groups[] = { "pwm13" };
static const char * const ls_pwm14_func_groups[] = { "pwm14" };
static const char * const ls_pwm15_func_groups[] = { "pwm15" };
static const char * const ls_tach0_func_groups[] = { "tach0" };
static const char * const ls_tach1_func_groups[] = { "tach1" };
static const char * const ls_tach2_func_groups[] = { "tach2" };
static const char * const ls_tach3_func_groups[] = { "tach3" };
static const char * const ls_tach4_func_groups[] = { "tach4" };
static const char * const ls_tach5_func_groups[] = { "tach5" };
static const char * const ls_tach6_func_groups[] = { "tach6" };
static const char * const ls_tach7_func_groups[] = { "tach7" };
static const char * const ls_tach8_func_groups[] = { "tach8" };
static const char * const ls_tach9_func_groups[] = { "tach9" };
static const char * const ls_tach10_func_groups[] = { "tach10" };
static const char * const ls_tach11_func_groups[] = { "tach11" };
static const char * const ls_tach12_func_groups[] = { "tach12" };
static const char * const ls_tach13_func_groups[] = { "tach13" };
static const char * const ls_tach14_func_groups[] = { "tach14" };
static const char * const ls_tach15_func_groups[] = { "tach15" };

static const struct ls_pin_function ls_functions[] = {
	{
		.name = "i2c0",
		.groups = ls_i2c0_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c0_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c1",
		.groups = ls_i2c1_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c1_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c2",
		.groups = ls_i2c2_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c2_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c3",
		.groups = ls_i2c3_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c3_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c4",
		.groups = ls_i2c4_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c4_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c5",
		.groups = ls_i2c5_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c5_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c6",
		.groups = ls_i2c6_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c6_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c7",
		.groups = ls_i2c7_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c7_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c8",
		.groups = ls_i2c8_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c8_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c9",
		.groups = ls_i2c9_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c9_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c10",
		.groups = ls_i2c10_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c10_func_groups),
		.ip = -1,
	},
	{
		.name = "can0",
		.groups = ls_can0_func_groups,
		.ngroups = ARRAY_SIZE(ls_can0_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c11",
		.groups = ls_i2c11_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c11_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c12",
		.groups = ls_i2c12_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c12_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c13",
		.groups = ls_i2c13_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c13_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c14",
		.groups = ls_i2c14_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c14_func_groups),
		.ip = -1,
	},
	{
		.name = "i2c15",
		.groups = ls_i2c15_func_groups,
		.ngroups = ARRAY_SIZE(ls_i2c15_func_groups),
		.ip = -1,
	},
	{
		.name = "spi0",
		.groups = ls_spi0_func_groups,
		.ngroups = ARRAY_SIZE(ls_spi0_func_groups),
		.ip = -1,
	},
	{
		.name = "spi1",
		.groups = ls_spi1_func_groups,
		.ngroups = ARRAY_SIZE(ls_spi1_func_groups),
		.ip = -1,
	},
	{
		.name = "spi2",
		.groups = ls_spi2_func_groups,
		.ngroups = ARRAY_SIZE(ls_spi2_func_groups),
		.ip = -1,
	},
	{
		.name = "FWSPI",
		.groups = ls_fwspi_func_groups,
		.ngroups = ARRAY_SIZE(ls_fwspi_func_groups),
		.ip = -1,
	},
	{
		.name = "vga",
		.groups = ls_vga_func_groups,
		.ngroups = ARRAY_SIZE(ls_vga_func_groups),
		.ip = -1,
	},
	{
		.name = "sgpm0",
		.groups = ls_sgpm0_func_groups,
		.ngroups = ARRAY_SIZE(ls_sgpm0_func_groups),
		.ip = -1,
	},
	{
		.name = "sgpm1",
		.groups = ls_sgpm1_func_groups,
		.ngroups = ARRAY_SIZE(ls_sgpm1_func_groups),
		.ip = -1,
	},
	{
		.name = "sgpio_mon0",
		.groups = ls_sgpio_mon0_func_groups,
		.ngroups = ARRAY_SIZE(ls_sgpio_mon0_func_groups),
		.ip = -1,
	},
	{
		.name = "sgpio_mon1",
		.groups = ls_sgpio_mon1_func_groups,
		.ngroups = ARRAY_SIZE(ls_sgpio_mon1_func_groups),
		.ip = -1,
	},
	{
		.name = "rmii1",
		.groups = ls_rmii1_func_groups,
		.ngroups = ARRAY_SIZE(ls_rmii1_func_groups),
		.ip = -1,
	},
	{
		.name = "rgmii0",
		.groups = ls_rgmii0_func_groups,
		.ngroups = ARRAY_SIZE(ls_rgmii0_func_groups),
		.ip = -1,
	},
	{
		.name = "mdio2",
		.groups = ls_mdio2_func_groups,
		.ngroups = ARRAY_SIZE(ls_mdio2_func_groups),
		.ip = -1,
	},
	{
		.name = "espi0",
		.groups = ls_espi0_func_groups,
		.ngroups = ARRAY_SIZE(ls_espi0_func_groups),
		.ip = -1,
	},
	{
		.name = "rgmii1",
		.groups = ls_rgmii1_func_groups,
		.ngroups = ARRAY_SIZE(ls_rgmii1_func_groups),
		.ip = -1,
	},
	{
		.name = "sd0",
		.groups = ls_sd0_func_groups,
		.ngroups = ARRAY_SIZE(ls_sd0_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst0",
		.groups = ls_wdtrst0_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst0_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst1",
		.groups = ls_wdtrst1_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst1_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst2",
		.groups = ls_wdtrst2_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst2_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst3",
		.groups = ls_wdtrst3_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst3_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst4",
		.groups = ls_wdtrst4_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst4_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst5",
		.groups = ls_wdtrst5_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst5_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst6",
		.groups = ls_wdtrst6_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst6_func_groups),
		.ip = -1,
	},
	{
		.name = "wdtrst7",
		.groups = ls_wdtrst7_func_groups,
		.ngroups = ARRAY_SIZE(ls_wdtrst7_func_groups),
		.ip = -1,
	},
	{
		.name = "emmc",
		.groups = ls_emmc_func_groups,
		.ngroups = ARRAY_SIZE(ls_emmc_func_groups),
		.ip = -1,
	},

	LS_UART_FUNC(0),
	LS_UART_FUNC(1),
	LS_UART_FUNC(2),
	LS_UART_FUNC(3),
	LS_UART_FUNC(4),
	LS_UART_FUNC(5),
	LS_UART_FUNC(6),
	LS_UART_FUNC(7),
	LS_UART_FUNC(8),
	LS_UART_FUNC(9),
	LS_UART_FUNC(10),
	LS_UART_FUNC(11),
	LS_UART_FUNC(12),
	LS_UART_FUNC(13),
	LS_UART_FUNC(14),
	LS_UART_FUNC(15),
	{
		.name = "peci",
		.groups = ls_peci_func_groups,
		.ngroups = ARRAY_SIZE(ls_peci_func_groups),
		.ip = -1,
	},
	{
		.name = "adc",
		.groups = ls_adc_func_groups,
		.ngroups = ARRAY_SIZE(ls_adc_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c_hv0",
		.groups = ls_i3c_hv0_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c_hv0_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c_hv1",
		.groups = ls_i3c_hv1_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c_hv1_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c_hv2",
		.groups = ls_i3c_hv2_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c_hv2_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c_hv3",
		.groups = ls_i3c_hv3_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c_hv3_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c4",
		.groups = ls_i3c4_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c4_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c5",
		.groups = ls_i3c5_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c5_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c6",
		.groups = ls_i3c6_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c6_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c7",
		.groups = ls_i3c7_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c7_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c8",
		.groups = ls_i3c8_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c8_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c9",
		.groups = ls_i3c9_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c9_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c10",
		.groups = ls_i3c10_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c10_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c11",
		.groups = ls_i3c11_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c11_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c12",
		.groups = ls_i3c12_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c12_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c13",
		.groups = ls_i3c13_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c13_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c14",
		.groups = ls_i3c14_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c14_func_groups),
		.ip = -1,
	},
	{
		.name = "i3c15",
		.groups = ls_i3c15_func_groups,
		.ngroups = ARRAY_SIZE(ls_i3c15_func_groups),
		.ip = -1,
	},
	LS_PWM_TACH_FUNC(pwm0),
	LS_PWM_TACH_FUNC(pwm1),
	LS_PWM_TACH_FUNC(pwm2),
	LS_PWM_TACH_FUNC(pwm3),
	LS_PWM_TACH_FUNC(pwm4),
	LS_PWM_TACH_FUNC(pwm5),
	LS_PWM_TACH_FUNC(pwm6),
	LS_PWM_TACH_FUNC(pwm7),
	LS_PWM_TACH_FUNC(pwm8),
	LS_PWM_TACH_FUNC(pwm9),
	LS_PWM_TACH_FUNC(pwm10),
	LS_PWM_TACH_FUNC(pwm11),
	LS_PWM_TACH_FUNC(pwm12),
	LS_PWM_TACH_FUNC(pwm13),
	LS_PWM_TACH_FUNC(pwm14),
	LS_PWM_TACH_FUNC(pwm15),
	LS_PWM_TACH_FUNC(tach0),
	LS_PWM_TACH_FUNC(tach1),
	LS_PWM_TACH_FUNC(tach2),
	LS_PWM_TACH_FUNC(tach3),
	LS_PWM_TACH_FUNC(tach4),
	LS_PWM_TACH_FUNC(tach5),
	LS_PWM_TACH_FUNC(tach6),
	LS_PWM_TACH_FUNC(tach7),
	LS_PWM_TACH_FUNC(tach8),
	LS_PWM_TACH_FUNC(tach9),
	LS_PWM_TACH_FUNC(tach10),
	LS_PWM_TACH_FUNC(tach11),
	LS_PWM_TACH_FUNC(tach12),
	LS_PWM_TACH_FUNC(tach13),
	LS_PWM_TACH_FUNC(tach14),
	LS_PWM_TACH_FUNC(tach15),
};

#undef LS_UART_FUNC
#undef LS_PWM_TACH_FUNC

static int ls_get_groups_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(ls_pingroups);
}

static const char *ls_get_group_name(struct pinctrl_dev *pctldev,
				     unsigned int selector)
{
	if (selector >= ARRAY_SIZE(ls_pingroups)) {
		return NULL;
	}
	return ls_pingroups[selector]->name;
}

static int ls_get_group_pins(struct pinctrl_dev *pctldev,
			     unsigned int selector,
			     const unsigned int **pins, unsigned int *npins)
{
	if (selector >= ARRAY_SIZE(ls_pingroups)) {
		return -EINVAL;
	}
	*pins = ls_pingroups[selector]->pins;
	*npins = ls_pingroups[selector]->npins;
	return 0;
}

static const struct ls_pingroup *ls_find_uart_group(const char *name)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ls_pingroups); i++) {
		if (ls_pingroups[i]->dir != LS_UART_DIR_NONE &&
		    strcmp(ls_pingroups[i]->name, name) == 0) {
			return ls_pingroups[i];
		}
	}
	return NULL;
}

static int ls_validate_uart_state(struct device *dev,
				  struct device_node *state_np)
{
	const char **groups;
	int ngroups;
	u16 seen_rx = 0;
	u16 seen_tx = 0;
	int i, ret;

	ngroups = of_property_count_strings(state_np, "groups");
	if (ngroups < 0) {
		if (ngroups == -EINVAL || ngroups == -ENODATA) {
			return 0;
		}
		return ngroups;
	}
	if (!ngroups) {
		return 0;
	}

	groups = kcalloc(ngroups, sizeof(*groups), GFP_KERNEL);
	if (!groups) {
		return -ENOMEM;
	}
	ret = of_property_read_string_array(state_np, "groups", groups,
					    ngroups);
	if (ret < 0) {
		goto out;
	}
	ret = 0;

	for (i = 0; i < ngroups; i++) {
		const struct ls_pingroup *grp = ls_find_uart_group(groups[i]);

		if (!grp) {
			continue;
		}

		if (grp->dir == LS_UART_DIR_RX) {
			if (seen_tx & BIT(grp->pad)) {
				dev_err(dev,
					"pinctrl state %pOFn: pad_uart%d has both RX and TX groups; split into separate states\n",
					state_np, grp->pad);
				ret = -EINVAL;
				goto out;
			}
			seen_rx |= BIT(grp->pad);
		} else if (grp->dir == LS_UART_DIR_TX) {
			if (seen_rx & BIT(grp->pad)) {
				dev_err(dev,
					"pinctrl state %pOFn: pad_uart%d has both RX and TX groups; split into separate states\n",
					state_np, grp->pad);
				ret = -EINVAL;
				goto out;
			}
			seen_tx |= BIT(grp->pad);
		}
	}

out:
	kfree(groups);
	return ret;
}

static int ls_pinctrl_dt_node_to_map(struct pinctrl_dev *pctldev,
				     struct device_node *np_config,
				     struct pinctrl_map **map,
				     unsigned int *num_maps)
{
	struct ls_pinctrl *priv = pinctrl_dev_get_drvdata(pctldev);
	int ret;

	ret = ls_validate_uart_state(priv->dev, np_config);
	if (ret) {
		return ret;
	}

	return pinconf_generic_dt_node_to_map_all(pctldev, np_config,
						  map, num_maps);
}

static const struct pinctrl_ops ls_pinctrl_ops = {
	.get_groups_count = ls_get_groups_count,
	.get_group_name = ls_get_group_name,
	.get_group_pins = ls_get_group_pins,
	.dt_node_to_map = ls_pinctrl_dt_node_to_map,
	.dt_free_map = pinctrl_utils_free_map,
};

static int ls_get_functions_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(ls_functions);
}

static const char *ls_get_function_name(struct pinctrl_dev *pctldev,
					unsigned int selector)
{
	if (selector >= ARRAY_SIZE(ls_functions)) {
		return NULL;
	}
	return ls_functions[selector].name;
}

static int ls_get_function_groups(struct pinctrl_dev *pctldev,
				  unsigned int selector,
				  const char * const **groups,
				  unsigned int *num_groups)
{
	if (selector >= ARRAY_SIZE(ls_functions)) {
		return -EINVAL;
	}
	*groups = ls_functions[selector].groups;
	*num_groups = ls_functions[selector].ngroups;
	return 0;
}

static void ls_rmw_locked(struct ls_pinctrl *priv, u32 off, u32 mask,
			  u32 val)
{
	void __iomem *reg = priv->base + off;

	writel((readl(reg) & ~mask) | (val & mask), reg);
}

static void ls_rmw(struct ls_pinctrl *priv, u32 off, u32 mask, u32 val)
{
	unsigned long flags;

	spin_lock_irqsave(priv->lock, flags);
	ls_rmw_locked(priv, off, mask, val);
	spin_unlock_irqrestore(priv->lock, flags);
}

static void ls_uart_field_write(struct ls_pinctrl *priv, u32 reg, u8 shift,
				u8 value)
{
	u32 mask = GENMASK(shift + LS_UART_FIELD_WIDTH - 1, shift);
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(priv->lock, flags);
	val = readl(priv->base + reg);
	if ((val & mask) != ((u32)value << shift)) {
		writel((val & ~mask) | ((u32)value << shift),
		       priv->base + reg);
	}
	spin_unlock_irqrestore(priv->lock, flags);
}

static int ls_apply_pin_mux(struct ls_pinctrl *priv,
			    const struct ls_pin_data *pd)
{
	unsigned long flags;
	int n;

	if (pd->func < 1 || pd->func > 5) {
		return -EINVAL;
	}

	if (pd->reg_idx == 8) {
		return -EINVAL;
	}

	spin_lock_irqsave(priv->lock, flags);
	for (n = 1; n <= 5; n++) {
		ls_rmw_locked(priv, LS_FUNC_REG(n, pd->reg_idx),
			      BIT(pd->bit),
			      n == pd->func ? BIT(pd->bit) : 0);
	}
	spin_unlock_irqrestore(priv->lock, flags);
	return 0;
}

static u8 ls_uart_field_read(struct ls_pinctrl *priv, u32 base, u8 idx)
{
	u32 reg = LS_UART_FIELD_REG(base, idx);
	u8 shift = LS_UART_FIELD_SHIFT(idx);
	u32 mask = GENMASK(shift + LS_UART_FIELD_WIDTH - 1, shift);
	u32 val;

	val = readl(priv->base + reg);
	return (val & mask) >> shift;
}

static void ls_console_probe(struct ls_pinctrl *priv)
{
	struct device_node *np;
	const char *path;
	unsigned int pad;
	u8 console_ip;
	u32 ip;
	int id;

	priv->console_ip = -1;
	priv->prx_valid = false;
	priv->ptx = 0;

	if (!device_property_read_u32(priv->dev, "linkedsemi,console-uart",
				      &ip)) {
		if (ip < LS_UART_IP_COUNT) {
			priv->console_ip = ip;
		}
	} else if (of_chosen) {
		if (!of_property_read_string(of_chosen, "stdout-path", &path) ||
		    !of_property_read_string(of_chosen, "linux,stdout-path",
					     &path)) {
			np = of_find_node_opts_by_path(path, NULL);
			if (np) {
				id = of_alias_get_id(np, "serial");
				if (id >= 0 && id < LS_UART_IP_COUNT) {
					priv->console_ip = id;
				}
				of_node_put(np);
			}
		}
	}
	if (priv->console_ip < 0) {
		return;
	}
	console_ip = priv->console_ip;

	priv->prx = ls_uart_field_read(priv, LS_UART_RX_BASE, console_ip);
	priv->prx_valid = (priv->prx < LS_UART_PAD_COUNT);

	for (pad = 0; pad < ARRAY_SIZE(ls_uart_pad_pins); pad++) {
		if (ls_uart_field_read(priv, LS_UART_TX_BASE, pad) ==
		    console_ip) {
			priv->ptx |= BIT(pad);
		}
	}
}

static int ls_apply_pad_quirk(struct ls_pinctrl *priv,
			      const struct ls_pin_function *fn,
			      const struct ls_pingroup *grp)
{
	unsigned long flags;

	if (grp->i2c_mux_bit != LS_PINCTRL_NONE) {
		u32 bit = BIT(grp->i2c_mux_bit);

		ls_rmw(priv, LS_I2C_MUX_REG, bit,
		       grp->i2c_mux_val ? bit : 0);
	}

	if (!strncmp(fn->name, "i2c", 3)) {
		unsigned int bus = 0;
		const char *p = fn->name + 3;
		u32 shift, mask, reg;

		while (*p >= '0' && *p <= '9') {
			bus = bus * 10 + (*p++ - '0');
		}
		if (bus > LS_I2C_PAD_IE_BUS_MAX) {
			return -EINVAL;
		}
		shift = LS_I2C_PAD_IE_SHIFT(bus);
		mask = LS_I2C_PAD_IE_MASK << shift;
		reg = (bus <= LS_I2C_PAD_IE_SPLIT_BUS) ?
		      LS_ANA_PAD_IE_5 : LS_ANA_PAD_IE_2;
		ls_rmw(priv, reg, mask, mask);
	}

	if (!strcmp(fn->name, "sgpm0") || !strcmp(fn->name, "sgpm1")) {
		ls_rmw(priv, LS_I2C_MUX_REG, BIT(LS_SGPIO_MASTER_MUX_BIT), 0);
	}

	if (!strcmp(fn->name, "adc")) {
		ls_rmw(priv, LS_GPEYZ_AE_REG, LS_ADC_EXT_MASK,
		       LS_ADC_EXT_MASK);
	}

	if (!strcmp(fn->name, "rgmii0")) {
		unsigned int b;

		spin_lock_irqsave(priv->lock, flags);
		ls_rmw_locked(priv, LS_GPQRST_OE_REG, LS_GPQRST_OE_MASK, 0);
		for (b = 0; b < LS_RGMII0_DS_LEVEL_COUNT; b++) {
			ls_rmw_locked(priv,
				      LS_DS_REG(b, LS_RGMII0_DS_BANK_QRST),
				      LS_RGMII0_DS_PIN_MASK,
				      LS_RGMII0_DS_PIN_MASK);
		}
		spin_unlock_irqrestore(priv->lock, flags);
	}

	return 0;
}

static int ls_set_mux(struct pinctrl_dev *pctldev,
		      unsigned int function_selector,
		      unsigned int group_selector)
{
	struct ls_pinctrl *priv = pinctrl_dev_get_drvdata(pctldev);
	const struct ls_pin_function *fn;
	const struct ls_pingroup *grp;
	unsigned int i;
	bool owned;

	if (function_selector >= ARRAY_SIZE(ls_functions)) {
		return -EINVAL;
	}
	if (group_selector >= ARRAY_SIZE(ls_pingroups)) {
		return -EINVAL;
	}
	fn = &ls_functions[function_selector];
	grp = ls_pingroups[group_selector];

	owned = false;
	for (i = 0; i < fn->ngroups; i++) {
		if (!strcmp(fn->groups[i], grp->name)) {
			owned = true;
			break;
		}
	}
	if (!owned) {
		return -EINVAL;
	}

	if (fn->ip >= 0) {
		if (fn->ip == priv->console_ip) {
			return -EPERM;
		}
		if (grp->dir == LS_UART_DIR_RX && priv->prx_valid &&
		    grp->pad == priv->prx) {
			return -EPERM;
		}
		if (grp->dir == LS_UART_DIR_TX && (priv->ptx & BIT(grp->pad))) {
			return -EPERM;
		}

		if (grp->dir == LS_UART_DIR_RX) {
			unsigned int j;

			for (j = 0; j < LS_UART_IP_COUNT; j++) {
				if (j != fn->ip &&
				    j != priv->console_ip &&
				    ls_uart_field_read(priv, LS_UART_RX_BASE,
						       j) == grp->pad) {
					dev_dbg(priv->dev,
						"clear stale RX ip%u -> pad%u\n",
						j, grp->pad);
					ls_uart_field_write(priv,
							    LS_UART_FIELD_REG(LS_UART_RX_BASE, j),
							    LS_UART_FIELD_SHIFT(j),
							    LS_UART_FIELD_NONE);
				}
			}

			ls_uart_field_write(priv,
					    LS_UART_FIELD_REG(LS_UART_RX_BASE, fn->ip),
					    LS_UART_FIELD_SHIFT(fn->ip),
					    grp->pad);
		} else if (grp->dir == LS_UART_DIR_TX) {
			unsigned int j;

			for (j = 0; j < LS_UART_PAD_COUNT; j++) {
				if (j != grp->pad &&
				    ls_uart_field_read(priv, LS_UART_TX_BASE,
						       j) == fn->ip) {
					dev_dbg(priv->dev,
						"clear stale TX pad%u -> ip%u\n",
						j, fn->ip);
					ls_uart_field_write(priv,
							    LS_UART_FIELD_REG(LS_UART_TX_BASE, j),
							    LS_UART_FIELD_SHIFT(j),
							    LS_UART_FIELD_NONE);
				}
			}

			ls_uart_field_write(priv,
					    LS_UART_FIELD_REG(LS_UART_TX_BASE, grp->pad),
					    LS_UART_FIELD_SHIFT(grp->pad),
					    fn->ip);
		} else {
			return -EINVAL;
		}
		return 0;
	}

	for (i = 0; i < grp->nmux; i++) {
		const struct ls_pin_data *pd = &grp->mux[i];
		int rc;

		rc = ls_apply_pin_mux(priv, pd);
		if (rc) {
			return rc;
		}
		if (pd->ie_reg) {
			ls_rmw(priv, pd->ie_reg, BIT(pd->ie_bit),
			       BIT(pd->ie_bit));
		}
	}

	return ls_apply_pad_quirk(priv, fn, grp);
}

static int ls_pin_claim(struct ls_pinctrl *priv, unsigned int pin)
{
	unsigned long flags;
	int ret = 0;

	if (pin >= LS_NUM_PINS) {
		return -EINVAL;
	}

	spin_lock_irqsave(&priv->pin_lock, flags);
	if (test_and_set_bit(pin, priv->pin_owned)) {
		ret = -EBUSY;
	}
	spin_unlock_irqrestore(&priv->pin_lock, flags);

	return ret;
}

static int ls_pin_request(struct pinctrl_dev *pctldev, unsigned int offset)
{
	struct ls_pinctrl *priv = pinctrl_dev_get_drvdata(pctldev);

	return ls_pin_claim(priv, offset);
}

static int ls_pin_free(struct pinctrl_dev *pctldev, unsigned int offset)
{
	struct ls_pinctrl *priv = pinctrl_dev_get_drvdata(pctldev);
	unsigned long flags;

	if (offset >= LS_NUM_PINS) {
		return -EINVAL;
	}

	spin_lock_irqsave(&priv->pin_lock, flags);
	clear_bit(offset, priv->pin_owned);
	spin_unlock_irqrestore(&priv->pin_lock, flags);

	return 0;
}

static int ls_gpio_request_enable(struct pinctrl_dev *pctldev,
				  struct pinctrl_gpio_range *range,
				  unsigned int pin)
{
	struct ls_pinctrl *priv = pinctrl_dev_get_drvdata(pctldev);
	const struct ls_pad_desc *pad;
	unsigned long flags;
	unsigned int uart_pad;
	int n, ret;

	pad = ls_pad_lookup(pin);
	if (!pad) {
		return -EINVAL;
	}

	for (uart_pad = 0; uart_pad < ARRAY_SIZE(ls_uart_pad_pins);
	     uart_pad++) {
		if (ls_uart_pad_pins[uart_pad] != pin) {
			continue;
		}
		if ((priv->prx_valid && uart_pad == priv->prx) ||
		    (priv->ptx & BIT(uart_pad))) {
			return -EPERM;
		}
		break;
	}

	ret = ls_pin_claim(priv, pin);
	if (ret) {
		return ret;
	}

	if (pad->pad_group == 8) {
		return 0;
	}

	spin_lock_irqsave(priv->lock, flags);
	for (n = 1; n <= 5; n++) {
		ls_rmw_locked(priv, LS_FUNC_REG(n, pad->pad_group),
			      BIT(pad->bit), 0);
	}
	spin_unlock_irqrestore(priv->lock, flags);
	return 0;
}

static const struct pinmux_ops ls_pinmux_ops = {
	.request = ls_pin_request,
	.free = ls_pin_free,
	.get_functions_count = ls_get_functions_count,
	.get_function_name = ls_get_function_name,
	.get_function_groups = ls_get_function_groups,
	.set_mux = ls_set_mux,
	.gpio_request_enable = ls_gpio_request_enable,
	.strict = true,
};

static unsigned int ls_ds_width(unsigned int pad_type)
{
	switch (pad_type) {
	case LS_PAD_EMMC:
		return 3;
	case LS_PAD_IO33_X:
	case LS_PAD_IO33_Y:
		return 4;
	default:
		return 2;
	}
}

static int ls_pinconf_validate(struct device *dev, unsigned int pin,
			       unsigned long *configs, unsigned int num_configs)
{
	const struct ls_pad_desc *pad;
	unsigned int i;

	if (!num_configs) {
		return 0;
	}
	pad = ls_pad_lookup(pin);
	if (!pad) {
		return -EOPNOTSUPP;
	}

	for (i = 0; i < num_configs; i++) {
		enum pin_config_param param =
			pinconf_to_config_param(configs[i]);
		u32 arg = pinconf_to_config_argument(configs[i]);

		switch (param) {
		case PIN_CONFIG_BIAS_DISABLE:
		case PIN_CONFIG_BIAS_PULL_UP:
		case PIN_CONFIG_BIAS_PULL_DOWN:
		case PIN_CONFIG_INPUT_ENABLE:
			break;
		case PIN_CONFIG_DRIVE_STRENGTH: {
			unsigned int width = ls_ds_width(pad->pad_type);
			unsigned int max_val = (1u << width) - 1;

			if (arg > max_val) {
				dev_err(dev,
					"pin %u (%s): DS value %u exceeds %u-bit width (max %u)\n",
					pin, ls_pins[pin].name, arg, width,
					max_val);
				return -EINVAL;
			}
			break;
		}
		case PIN_CONFIG_DRIVE_OPEN_DRAIN:
			if (pad->pad_type != LS_PAD_IO10) {
				return -EOPNOTSUPP;
			}
			break;
		case PIN_CONFIG_INPUT_SCHMITT:
		case PIN_CONFIG_INPUT_SCHMITT_ENABLE:
			if (pad->pad_type == LS_PAD_IO10) {
				return -EOPNOTSUPP;
			}
			break;
		case PIN_CONFIG_SLEW_RATE:
			if (pad->pad_type != LS_PAD_EMMC) {
				return -EOPNOTSUPP;
			}
			break;
		default:
			return -EOPNOTSUPP;
		}
	}
	return 0;
}

static void ls_pinconf_set_one(struct ls_pinctrl *priv, unsigned int pin,
			       unsigned long config)
{
	enum pin_config_param param = pinconf_to_config_param(config);
	u32 arg = pinconf_to_config_argument(config);
	const struct ls_pad_desc *pad = ls_pad_lookup(pin);
	u32 bit;
	u32 pu_bit;

	bit = BIT(pad->bit);
	pu_bit = BIT(ls_pu_bit(pad));
	switch (param) {
	case PIN_CONFIG_BIAS_DISABLE:
		ls_rmw_locked(priv, ls_pu_reg_by_idx(pad->pu_idx),
			      pu_bit, 0);
		ls_rmw_locked(priv, LS_PAD_REG(LS_PAD_PD_REG, pad->pad_group),
			      bit, 0);
		break;
	case PIN_CONFIG_BIAS_PULL_UP:
		ls_rmw_locked(priv, LS_PAD_REG(LS_PAD_PD_REG, pad->pad_group),
			      bit, 0);
		ls_rmw_locked(priv, ls_pu_reg_by_idx(pad->pu_idx),
			      pu_bit, pu_bit);
		break;
	case PIN_CONFIG_BIAS_PULL_DOWN:
		ls_rmw_locked(priv, ls_pu_reg_by_idx(pad->pu_idx),
			      pu_bit, 0);
		ls_rmw_locked(priv, LS_PAD_REG(LS_PAD_PD_REG, pad->pad_group),
			      bit, bit);
		break;
	case PIN_CONFIG_DRIVE_STRENGTH: {
		unsigned int width = ls_ds_width(pad->pad_type);
		unsigned int b;

		for (b = 0; b < width; b++) {
			ls_rmw_locked(priv, LS_DS_REG(b, pad->pad_group), bit,
				      (arg & BIT(b)) ? bit : 0);
		}
		break;
	}
	case PIN_CONFIG_INPUT_ENABLE:
		ls_rmw_locked(priv, LS_PAD_REG(LS_PAD_IE_ABCD, pad->pad_group),
			      bit, arg ? bit : 0);
		break;
	case PIN_CONFIG_DRIVE_OPEN_DRAIN:
		ls_rmw_locked(priv, LS_PAD_REG(LS_PAD_OD_REG, pad->pad_group),
			      bit, arg ? bit : 0);
		break;
	case PIN_CONFIG_INPUT_SCHMITT:
	case PIN_CONFIG_INPUT_SCHMITT_ENABLE:
		ls_rmw_locked(priv,
			      LS_PAD_REG(LS_PAD_SCHMITT_REG, pad->pad_group),
			      bit, arg ? bit : 0);
		break;
	case PIN_CONFIG_SLEW_RATE:
		ls_rmw_locked(priv, LS_PAD_REG(LS_PAD_SLEW_REG, pad->pad_group),
			      bit, arg ? bit : 0);
		break;
	default:
		break;
	}
}

static int ls_pinconf_get(struct pinctrl_dev *pctldev, unsigned int pin,
			  unsigned long *config)
{
	enum pin_config_param param = pinconf_to_config_param(*config);
	struct ls_pinctrl *priv = pinctrl_dev_get_drvdata(pctldev);
	const struct ls_pad_desc *pad;
	u32 arg = 0, val;
	int ret = 0;

	pad = ls_pad_lookup(pin);
	if (!pad) {
		return -EOPNOTSUPP;
	}

	switch (param) {
	case PIN_CONFIG_BIAS_DISABLE:
	case PIN_CONFIG_BIAS_PULL_UP:
	case PIN_CONFIG_BIAS_PULL_DOWN: {
		int pu, pd_val;

		pu = !!(readl(priv->base + ls_pu_reg_by_idx(pad->pu_idx))
			& BIT(ls_pu_bit(pad)));
		pd_val = !!(readl(priv->base +
				  LS_PAD_REG(LS_PAD_PD_REG, pad->pad_group))
			    & BIT(pad->bit));

		if (param == PIN_CONFIG_BIAS_DISABLE) {
			arg = (!pu && !pd_val) ? 1 : 0;
		} else if (param == PIN_CONFIG_BIAS_PULL_UP) {
			arg = pu ? 1 : 0;
		} else {
			arg = pd_val ? 1 : 0;
		}
		break;
	}
	case PIN_CONFIG_DRIVE_STRENGTH: {
		unsigned int width = ls_ds_width(pad->pad_type);
		unsigned int b;

		arg = 0;
		for (b = 0; b < width; b++) {
			val = readl(priv->base +
				    LS_DS_REG(b, pad->pad_group));
			if (val & BIT(pad->bit)) {
				arg |= BIT(b);
			}
		}
		break;
	}
	case PIN_CONFIG_INPUT_ENABLE:
		val = readl(priv->base +
			    LS_PAD_REG(LS_PAD_IE_ABCD, pad->pad_group));
		arg = (val & BIT(pad->bit)) ? 1 : 0;
		break;
	case PIN_CONFIG_DRIVE_OPEN_DRAIN:
		if (pad->pad_type != LS_PAD_IO10) {
			ret = -EOPNOTSUPP;
			break;
		}
		val = readl(priv->base +
			    LS_PAD_REG(LS_PAD_OD_REG, pad->pad_group));
		arg = (val & BIT(pad->bit)) ? 1 : 0;
		break;
	case PIN_CONFIG_INPUT_SCHMITT:
	case PIN_CONFIG_INPUT_SCHMITT_ENABLE:
		if (pad->pad_type == LS_PAD_IO10) {
			ret = -EOPNOTSUPP;
			break;
		}
		val = readl(priv->base +
			    LS_PAD_REG(LS_PAD_SCHMITT_REG, pad->pad_group));
		arg = (val & BIT(pad->bit)) ? 1 : 0;
		break;
	case PIN_CONFIG_SLEW_RATE:
		if (pad->pad_type != LS_PAD_EMMC) {
			ret = -EOPNOTSUPP;
			break;
		}
		val = readl(priv->base +
			    LS_PAD_REG(LS_PAD_SLEW_REG, pad->pad_group));
		arg = (val & BIT(pad->bit)) ? 1 : 0;
		break;
	default:
		ret = -EOPNOTSUPP;
		break;
	}
	if (ret) {
		return ret;
	}

	*config = pinconf_to_config_packed(param, arg);
	return 0;
}

static int ls_pinconf_set(struct pinctrl_dev *pctldev, unsigned int pin,
			  unsigned long *configs, unsigned int num_configs)
{
	struct ls_pinctrl *priv = pinctrl_dev_get_drvdata(pctldev);
	struct device *dev = priv->dev;
	unsigned long flags;
	int rc;
	unsigned int i;

	rc = ls_pinconf_validate(dev, pin, configs, num_configs);
	if (rc) {
		return rc;
	}

	spin_lock_irqsave(priv->lock, flags);
	for (i = 0; i < num_configs; i++) {
		ls_pinconf_set_one(priv, pin, configs[i]);
	}
	spin_unlock_irqrestore(priv->lock, flags);
	return 0;
}

static int ls_pinconf_group_set(struct pinctrl_dev *pctldev,
				unsigned int selector,
				unsigned long *configs,
				unsigned int num_configs)
{
	const struct ls_pingroup *grp;
	unsigned int i;
	int rc;

	if (selector >= ARRAY_SIZE(ls_pingroups)) {
		return -EINVAL;
	}
	grp = ls_pingroups[selector];

	for (i = 0; i < grp->npins; i++) {
		rc = ls_pinconf_set(pctldev, grp->pins[i], configs,
				    num_configs);
		if (rc) {
			return rc;
		}
	}
	return 0;
}

static int ls_pinconf_group_get(struct pinctrl_dev *pctldev,
				unsigned int selector,
				unsigned long *config)
{
	if (selector >= ARRAY_SIZE(ls_pingroups)) {
		return -EINVAL;
	}
	if (!ls_pingroups[selector]->npins) {
		return -EOPNOTSUPP;
	}
	return ls_pinconf_get(pctldev, ls_pingroups[selector]->pins[0],
			      config);
}

static void ls_pinconf_dbg_show(struct pinctrl_dev *pctldev,
				struct seq_file *s, unsigned int offset)
{
	struct ls_pinctrl *priv = pinctrl_dev_get_drvdata(pctldev);
	const struct ls_pad_desc *pad;
	u32 func[5], val;
	int i;

	if (offset >= LS_NUM_PINS) {
		seq_printf(s, "pin %u out of range\n", offset);
		return;
	}
	pad = ls_pad_lookup(offset);
	if (!pad) {
		seq_printf(s, "pin %u has no pad\n", offset);
		return;
	}
	seq_printf(s, "pin %u (%s) pad_group %u bit %u funcs", offset,
		   ls_pins[offset].name, pad->pad_group, pad->bit);
	if (pad->pad_group == 8) {
		seq_puts(s, " none\n");
		return;
	}
	for (i = 0; i < 5; i++) {
		val = readl(priv->base + LS_FUNC_REG(i + 1, pad->pad_group));
		func[i] = (val & BIT(pad->bit)) ? i + 1 : 0;
	}
	for (i = 0; i < 5; i++) {
		if (func[i]) {
			seq_printf(s, " %u", func[i]);
		}
	}
	seq_puts(s, "\n");
}

static const struct pinconf_ops ls_pinconf_ops = {
	.is_generic = true,
	.pin_config_get = ls_pinconf_get,
	.pin_config_set = ls_pinconf_set,
	.pin_config_group_get = ls_pinconf_group_get,
	.pin_config_group_set = ls_pinconf_group_set,
	.pin_config_dbg_show = ls_pinconf_dbg_show,
};

static struct pinctrl_desc ls_pinctrl_desc = {
	.pins = ls_pins,
	.npins = ARRAY_SIZE(ls_pins),
	.pctlops = &ls_pinctrl_ops,
	.pmxops = &ls_pinmux_ops,
	.confops = &ls_pinconf_ops,
	.owner = THIS_MODULE,
};

static int ls_pinctrl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ls_pinctrl *priv;
	struct pinctrl_dev *pctl;
	struct resource *res;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv) {
		return -ENOMEM;
	}
	priv->dev = dev;
	spin_lock_init(&priv->pin_lock);
	priv->lock = linkedsemi_sysc_lock();
	ls_pinctrl_desc.name = dev_name(dev);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res) {
		return dev_err_probe(dev, -ENXIO,
				     "no pin_mux memory resource\n");
	}
	priv->base = linkedsemi_sysc_map_resource(dev, res);
	if (IS_ERR(priv->base)) {
		return dev_err_probe(dev, PTR_ERR(priv->base),
				     "failed to map pin_mux registers\n");
	}

	platform_set_drvdata(pdev, priv);

	ret = devm_pinctrl_register_and_init(dev, &ls_pinctrl_desc, priv,
					     &pctl);
	if (ret) {
		return dev_err_probe(dev, ret, "failed to register pinctrl\n");
	}

	ls_console_probe(priv);

	ret = pinctrl_enable(pctl);
	if (ret) {
		return dev_err_probe(dev, ret, "failed to enable pinctrl\n");
	}

	return 0;
}

static const struct of_device_id ls_pinctrl_of_match[] = {
	{ .compatible = "linkedsemi,ls2010-pinctrl", },
	{},
};
MODULE_DEVICE_TABLE(of, ls_pinctrl_of_match);

static struct platform_driver ls_pinctrl_driver = {
	.probe = ls_pinctrl_probe,
	.driver = {
		.name = "linkedsemi-ls2010-pinctrl",
		.of_match_table = ls_pinctrl_of_match,
	},
};
module_platform_driver(ls_pinctrl_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Linkedsemi");
MODULE_DESCRIPTION("LinkedSemi LS2010 pin control driver");
