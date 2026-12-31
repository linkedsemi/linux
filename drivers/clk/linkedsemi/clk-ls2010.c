// SPDX-License-Identifier: GPL-2.0-only

#include <linux/clk-provider.h>
#include <linux/spinlock.h>
#include <linux/list.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/linkedsemi/clk.h>
#include <linux/linkedsemi/sysc.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/units.h>
#include <linux/string.h>

#include <dt-bindings/clock/linkedsemi,ls2010-clk.h>

#define LS2010_CLK_32K			32768UL
#define LS2010_CLK_CPU_MAX		(1000 * HZ_PER_MHZ)
#define LS2010_CLK_DDR_MAX		(1200 * HZ_PER_MHZ)
#define LS2010_CLK_I3C_MAX		(25 * MEGA / 2)
#define LS2010_FPGA_COMPATIBLE		"linkedsemi,ls2010-protium"

#define LS2010_CLK_CPU0_SYS0_APB_RATE	(25 * HZ_PER_MHZ)

#define LS2010_CLK_CPU0_SYS1_APB_RATE	(25 * HZ_PER_MHZ)
#define LS2010_CLK_APB_UART12		(GIGA / 27)
#define LS2010_PERIPH_ETH0_RX_SW	0xbc
#define LS2010_PERIPH_ETH0_RX_DIV	0xc0
#define LS2010_PERIPH_ETH0_RX_FIELD_MASK	GENMASK(6, 0)
#define LS2010_PERIPH_ETH0_RX_SRC_PAD	BIT(2)

#define LS2010_CLK_PERIPH_SYS0_APB_FPGA_RATE	(15 * MEGA / 4)
#define LS2010_CLK_EMMC_CORE		(200 * HZ_PER_MHZ)
#define LS2010_CLK_AHB_CPU1		(250 * HZ_PER_MHZ)
#define LS2010_CLK_CPU1_OWN_REG1_OFF	0x35c
#define LS2010_CLK_DDR_OWN_REG1_OFF	0x80
#define LS2010_CLK_PERIPH_OWN_REG1_OFF	0x90
#define LS2010_CLK_PIPE_OWN_REG1_OFF	0x17c

struct ls2010_clk_info {
	const char *name;
	const char *parent_name;
	unsigned long fixed_rate;
	u32 id;
	u32 flags;
	u32 gate_reg_offset;
	u8 gate_bit_idx;
};

#define LS2010_CLK_SKIP		BIT(0)
#define LS2010_CLK_SUBGATE	BIT(1)
#define LS2010_CLK_CRITICAL	BIT(2)

#define LS2010_FIXED(_id, _name, _rate)	\
	{ .id = (_id), .name = (_name), .fixed_rate = (_rate), }
#define LS2010_SKIP(_id, _name)		\
	{ .id = (_id), .name = (_name), .flags = LS2010_CLK_SKIP, }
#define LS2010_CLK_CPU0_CTEST_SCAN_SKIP_ID	7
#define LS2010_CLK_PERIPH_CTEST_SCAN_SKIP_ID	8
#define LS2010_GATE(_id, _name, _parent, _reg, _bit)	\
	{ .id = (_id), .name = (_name),			\
	  .parent_name = (_parent),			\
	  .gate_reg_offset = (_reg), .gate_bit_idx = (_bit), }
#define LS2010_SUBGATE(_id, _name, _parent, _reg, _bit)	\
	{ .id = (_id), .name = (_name),			\
	  .parent_name = (_parent),			\
	  .gate_reg_offset = (_reg), .gate_bit_idx = (_bit), \
	  .flags = LS2010_CLK_SUBGATE, }
#define LS2010_SUBGATE_CRITICAL(_id, _name, _parent, _reg, _bit)	\
	{ .id = (_id), .name = (_name),			\
	  .parent_name = (_parent),			\
	  .gate_reg_offset = (_reg), .gate_bit_idx = (_bit), \
	  .flags = LS2010_CLK_SUBGATE | LS2010_CLK_CRITICAL, }

struct ls2010_clk_domain_data {
	const struct ls2010_clk_info *clk_info;
	const char *name;
	unsigned int nr_clks;
	u16 own_reg1_off;
};

struct ls2010_common_bus {
	const char *name;
	const char * const *parents;
	u32 id;
	u16 mux_off;
	u16 div_off;
	u16 cg_off;
	u8 mux_width;
	u8 mux_shift;
	u8 div_width;
	u8 div_shift;
	u8 num_parents;
};

struct ls2010_clk_reg_map;

struct ls2010_clk_ctrl {
	const struct ls2010_clk_domain_data *domain;
	const struct ls2010_clk_reg_map *reg_map;
	void __iomem *base;
	void __iomem *top_dig_base;
	void __iomem *subgate_base;
	spinlock_t *lock;
	struct dentry *dbgfs;
	unsigned int reg_map_count;
};

static const struct ls2010_clk_info ls2010_cpu0_clk_info[] = {
	LS2010_FIXED(LS2010_CLK_CPU0_32K_CPU0, "clk_cpll_32k_cpu0", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU0_32K_E906, "clk_cpll_32k_e906", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU0_32K_RTC, "clk_cpll_32k_rtc", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU0_32K_TIM, "clk_cpll_32k_tim", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU0_LVDS0_200M, "clk_ltpi0_lvds_200m", 200 * HZ_PER_MHZ),
	LS2010_FIXED(LS2010_CLK_CPU0_LVDS1_200M, "clk_ltpi1_lvds_200m", 200 * HZ_PER_MHZ),
	LS2010_FIXED(LS2010_CLK_CPU0_AHB, "cpu0_sys_ahb_clk", 0),
	LS2010_SKIP(LS2010_CLK_CPU0_CTEST_SCAN_SKIP_ID, "ctest_scan_clk"),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C0_CORE, "i3c0_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C1_CORE, "i3c1_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C10_CORE, "i3c10_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C11_CORE, "i3c11_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C12_CORE, "i3c12_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C13_CORE, "i3c13_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C14_CORE, "i3c14_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C15_CORE, "i3c15_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C2_CORE, "i3c2_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C3_CORE, "i3c3_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C4_CORE, "i3c4_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C5_CORE, "i3c5_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C6_CORE, "i3c6_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C7_CORE, "i3c7_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C8_CORE, "i3c8_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_I3C9_CORE, "i3c9_core_clk", LS2010_CLK_I3C_MAX),
	LS2010_FIXED(LS2010_CLK_CPU0_LPC0, "lpc0_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_LPC1, "lpc1_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_LTPI0_HPM, "ltpi0_hpm_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_LTPI0_SCM, "ltpi0_scm_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_LTPI1_HPM, "ltpi1_hpm_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_LTPI1_SCM, "ltpi1_scm_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_OTP_XTL, "otp_xtl_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_PAD_SPI, "pad_spi_clk_i", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_SD_CCLK_RX, "sd_cclk_rx_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_SD_CCLK_TX, "sd_cclk_tx_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_SD_CORE, "sd_core_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_SD_TM, "sd_tm_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU0_SYS0_APB, "cpu0_sys0_apb_clk",
		     LS2010_CLK_CPU0_SYS0_APB_RATE),
	LS2010_FIXED(LS2010_CLK_CPU0_SYS1_APB, "cpu0_sys1_apb_clk",
		     LS2010_CLK_CPU0_SYS1_APB_RATE),
	LS2010_FIXED(LS2010_CLK_CPU0_SYS2_APB, "cpu0_sys2_apb_clk", 0),

	LS2010_FIXED(LS2010_CLK_CPU0_SYS3_APB, "cpu0_sys3_apb_clk",
		     (3680 * KILO)),

	LS2010_GATE(LS2010_CLK_CPU0_PECI0_APB, "peci0_apb_clk",
		    "cpu0_sys0_apb_clk", 0x17c, 14),
	LS2010_GATE(LS2010_CLK_CPU0_PECI1_APB, "peci1_apb_clk",
		    "cpu0_sys0_apb_clk", 0x17c, 26),

	LS2010_SUBGATE(LS2010_CLK_CPU0_DMA0_AHB, "cpu0_dma0_ahb_clk",
		       "cpu0_sys_ahb_clk", 0x178, 12),
	LS2010_SUBGATE(LS2010_CLK_CPU0_ROM_AHB, "cpu0_rom_ahb_clk",
		       "cpu0_sys_ahb_clk", 0x178, 13),
	LS2010_SUBGATE(LS2010_CLK_CPU0_SRAM0_AHB, "cpu0_sram0_ahb_clk",
		       "cpu0_sys_ahb_clk", 0x178, 14),
	LS2010_SUBGATE(LS2010_CLK_CPU0_PTEST_AHB, "cpu0_ptest_ahb_clk",
		       "cpu0_sys_ahb_clk", 0x178, 15),
	LS2010_SUBGATE(LS2010_CLK_CPU0_ESPI0_AHB, "cpu0_espi0_ahb_clk",
		       "cpu0_sys_ahb_clk", 0x178, 16),
	LS2010_SUBGATE(LS2010_CLK_CPU0_ESPI1_AHB, "cpu0_espi1_ahb_clk",
		       "cpu0_sys_ahb_clk", 0x178, 17),
	LS2010_SUBGATE(LS2010_CLK_CPU0_CPUE906_AHB, "cpu0_cpue906_ahb_clk",
		       "cpu0_sys_ahb_clk", 0x178, 18),
	LS2010_SUBGATE(LS2010_CLK_CPU0_CPUE906_AHB_DEBUG,
		       "cpu0_cpue906_ahb_debug_clk",
		       "cpu0_sys_ahb_clk", 0x178, 19),
	LS2010_SUBGATE(LS2010_CLK_CPU0_LPC0_AHB, "cpu0_lpc0_ahb_clk",
		       "cpu0_sys_ahb_clk", 0x178, 20),
	LS2010_SUBGATE(LS2010_CLK_CPU0_LPC1_AHB, "cpu0_lpc1_ahb_clk",
		       "cpu0_sys_ahb_clk", 0x178, 21),
	LS2010_SUBGATE(LS2010_CLK_CPU0_LTPI0_HPM_AHB, "cpu0_ltpi0_hpm_ahb_clk",
		       "cpu0_sys_ahb_clk", 0x178, 22),
	LS2010_SUBGATE(LS2010_CLK_CPU0_LTPI1_HPM_AHB, "cpu0_ltpi1_hpm_ahb_clk",
		       "cpu0_sys_ahb_clk", 0x178, 23),
	LS2010_SUBGATE(LS2010_CLK_CPU0_SRAM2_AHB, "cpu0_sram2_ahb_clk",
		       "cpu0_sys_ahb_clk", 0x178, 24),
	LS2010_SUBGATE(LS2010_CLK_CPU0_OTFAD_AES_AHB, "cpu0_otfad_aes_ahb_clk",
		       "cpu0_sys_ahb_clk", 0x178, 27),
	LS2010_SUBGATE(LS2010_CLK_CPU0_OTP_AHB, "cpu0_otp_ahb_clk",
		       "cpu0_sys_ahb_clk", 0x178, 30),

	LS2010_SUBGATE(LS2010_CLK_CPU0_CFG_APB, "cpu0_cfg_apb_clk",
		       "cpu0_sys0_apb_clk", 0x17c, 12),
	LS2010_SUBGATE(LS2010_CLK_CPU0_WDT0_APB, "cpu0_wdt0_apb_clk",
		       "cpu0_sys0_apb_clk", 0x17c, 13),
	LS2010_SUBGATE(LS2010_CLK_CPU0_OTBN_OTP_APB, "cpu0_otbn_otp_apb_clk",
		       "cpu0_sys0_apb_clk", 0x17c, 15),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C0_APB, "cpu0_i3c0_apb_clk",
		       "cpu0_sys0_apb_clk", 0x17c, 16),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C1_APB, "cpu0_i3c1_apb_clk",
		       "cpu0_sys0_apb_clk", 0x17c, 17),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C2_APB, "cpu0_i3c2_apb_clk",
		       "cpu0_sys0_apb_clk", 0x17c, 18),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C3_APB, "cpu0_i3c3_apb_clk",
		       "cpu0_sys0_apb_clk", 0x17c, 19),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C4_APB, "cpu0_i3c4_apb_clk",
		       "cpu0_sys0_apb_clk", 0x17c, 20),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C5_APB, "cpu0_i3c5_apb_clk",
		       "cpu0_sys0_apb_clk", 0x17c, 21),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C6_APB, "cpu0_i3c6_apb_clk",
		       "cpu0_sys0_apb_clk", 0x17c, 22),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C7_APB, "cpu0_i3c7_apb_clk",
		       "cpu0_sys0_apb_clk", 0x17c, 23),
	LS2010_SUBGATE(LS2010_CLK_CPU0_JTAGM0_APB, "cpu0_jtagm0_apb_clk",
		       "cpu0_sys0_apb_clk", 0x17c, 24),
	LS2010_SUBGATE(LS2010_CLK_CPU0_LTPI0_SCM_APB, "cpu0_ltpi0_scm_apb_clk",
		       "cpu0_sys0_apb_clk", 0x17c, 25),

	LS2010_SUBGATE(LS2010_CLK_CPU0_LTPI1_SCM_APB, "cpu0_ltpi1_scm_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 12),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C8_APB, "cpu0_i3c8_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 13),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C9_APB, "cpu0_i3c9_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 14),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C10_APB, "cpu0_i3c10_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 15),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C11_APB, "cpu0_i3c11_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 16),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C12_APB, "cpu0_i3c12_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 17),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C13_APB, "cpu0_i3c13_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 18),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C14_APB, "cpu0_i3c14_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 19),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I3C15_APB, "cpu0_i3c15_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 20),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I2C12_APB, "cpu0_i2c12_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 21),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I2C13_APB, "cpu0_i2c13_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 22),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I2C14_APB, "cpu0_i2c14_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 23),
	LS2010_SUBGATE(LS2010_CLK_CPU0_I2C15_APB, "cpu0_i2c15_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 24),

	LS2010_SUBGATE(LS2010_CLK_CPU0_SGPIO_MST0_APB, "cpu0_sgpio_mst0_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 25),
	LS2010_SUBGATE(LS2010_CLK_CPU0_SGPIO_MST1_APB, "cpu0_sgpio_mst1_apb_clk",
		       "cpu0_sys1_apb_clk", 0x180, 26),

	LS2010_SUBGATE(LS2010_CLK_CPU0_UART8_APB, "cpu0_uart8_apb_clk",
		       "cpu0_sys2_apb_clk", 0x184, 12),
	LS2010_SUBGATE(LS2010_CLK_CPU0_UART9_APB, "cpu0_uart9_apb_clk",
		       "cpu0_sys2_apb_clk", 0x184, 13),
	LS2010_SUBGATE(LS2010_CLK_CPU0_UART10_APB, "cpu0_uart10_apb_clk",
		       "cpu0_sys2_apb_clk", 0x184, 14),
	LS2010_SUBGATE(LS2010_CLK_CPU0_UART11_APB, "cpu0_uart11_apb_clk",
		       "cpu0_sys2_apb_clk", 0x184, 15),
	LS2010_SUBGATE(LS2010_CLK_CPU0_JTAGM1_APB, "cpu0_jtagm1_apb_clk",
		       "cpu0_sys2_apb_clk", 0x184, 16),
	LS2010_SUBGATE(LS2010_CLK_CPU0_SGPIO_SLV_APB, "cpu0_sgpio_slv_apb_clk",
		       "cpu0_sys2_apb_clk", 0x184, 17),
	LS2010_SUBGATE(LS2010_CLK_CPU0_LTPI0_CTRL_APB, "cpu0_ltpi0_ctrl_apb_clk",
		       "cpu0_sys2_apb_clk", 0x184, 18),
	LS2010_SUBGATE(LS2010_CLK_CPU0_LTPI1_CTRL_APB, "cpu0_ltpi1_ctrl_apb_clk",
		       "cpu0_sys2_apb_clk", 0x184, 19),
	LS2010_SUBGATE(LS2010_CLK_CPU0_WDT6_APB, "cpu0_wdt6_apb_clk",
		       "cpu0_sys2_apb_clk", 0x184, 20),

	LS2010_SUBGATE(LS2010_CLK_CPU0_PWM_APB, "cpu0_pwm_apb_clk",
		       "cpu0_sys3_apb_clk", 0x188, 12),
	LS2010_SUBGATE(LS2010_CLK_CPU0_CAP_APB, "cpu0_cap_apb_clk",
		       "cpu0_sys3_apb_clk", 0x188, 13),
	LS2010_SUBGATE(LS2010_CLK_CPU0_ADTIM0_APB, "cpu0_adtim0_apb_clk",
		       "cpu0_sys3_apb_clk", 0x188, 14),
	LS2010_SUBGATE(LS2010_CLK_CPU0_ADTIM1_APB, "cpu0_adtim1_apb_clk",
		       "cpu0_sys3_apb_clk", 0x188, 15),
	LS2010_SUBGATE(LS2010_CLK_CPU0_TIM_APB, "cpu0_tim_apb_clk",
		       "cpu0_sys3_apb_clk", 0x188, 16),
	LS2010_SUBGATE(LS2010_CLK_CPU0_OTP_CYP_APB, "cpu0_otp_cyp_apb_clk",
		       "cpu0_sys3_apb_clk", 0x188, 17),
	LS2010_SUBGATE(LS2010_CLK_CPU0_RTC_APB, "cpu0_rtc_apb_clk",
		       "cpu0_sys3_apb_clk", 0x188, 18),
	LS2010_SUBGATE(LS2010_CLK_CPU0_LTPI0_HPM_APB, "cpu0_ltpi0_hpm_apb_clk",
		       "cpu0_sys3_apb_clk", 0x188, 19),
	LS2010_SUBGATE(LS2010_CLK_CPU0_LTPI1_HPM_APB, "cpu0_ltpi1_hpm_apb_clk",
		       "cpu0_sys3_apb_clk", 0x188, 20),
	LS2010_SUBGATE_CRITICAL(LS2010_CLK_CPU0_CAN_APB, "cpu0_can_apb_clk",
				"cpu0_sys3_apb_clk", 0x188, 21),
	LS2010_SUBGATE(LS2010_CLK_CPU0_CALC_CRC_APB, "cpu0_calc_crc_apb_clk",
		       "cpu0_sys3_apb_clk", 0x188, 22),
	LS2010_SUBGATE(LS2010_CLK_CPU0_CALC_APB, "cpu0_calc_apb_clk",
		       "cpu0_sys3_apb_clk", 0x188, 23),
	LS2010_SUBGATE(LS2010_CLK_CPU0_SGPIO_MONITOR_APB,
		       "cpu0_sgpio_monitor_apb_clk",
		       "cpu0_sys3_apb_clk", 0x188, 26),
	LS2010_SUBGATE(LS2010_CLK_CPU0_SGPIO_MONITOR1_APB,
		       "cpu0_sgpio_monitor1_apb_clk",
		       "cpu0_sys3_apb_clk", 0x188, 27),

	LS2010_GATE(LS2010_CLK_CPU0_TRNG, "nist_trng_ahb_clk",
		    "cpu0_sys_ahb_clk", 0x178, 28),
	LS2010_GATE(LS2010_CLK_CPU0_SHA256, "sha256_ahb_clk",
		    "cpu0_sys_ahb_clk", 0x178, 26),
	LS2010_GATE(LS2010_CLK_CPU0_SHA512, "sha512_ahb_clk",
		    "cpu0_sys_ahb_clk", 0x178, 25),
	LS2010_GATE(LS2010_CLK_CPU0_OTBN, "otbn_ahb_clk",
		    "cpu0_sys_ahb_clk", 0x178, 29),
	LS2010_GATE(LS2010_CLK_CPU0_AES, "crypt_apb_clk",
		    "cpu0_sys3_apb_clk", 0x188, 24),
	LS2010_GATE(LS2010_CLK_CPU0_SM4, "calc_sm4_apb_clk",
		    "cpu0_sys3_apb_clk", 0x188, 25),
	LS2010_GATE(LS2010_CLK_CPU0_EDN_APB, "edn_apb_clk",
		    "cpu0_sys0_apb_clk", 0x17c, 27),
};

static const struct ls2010_clk_info ls2010_cpu1_clk_info[] = {
	LS2010_FIXED(LS2010_CLK_CPU1_32K_C908, "clk_cpll_32k_c908", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU1_32K_CPU1, "clk_cpll_32k_cpu1", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU1_SGETH0_125_RX, "clk_sgeth0_125_rx", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_SGETH0_125_TX, "clk_sgeth0_125_tx", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_SGETH0_RX, "clk_sgeth0_rx", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_SGETH0_TX, "clk_sgeth0_tx", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_AHB, "cpu1_sys_ahb_clk", LS2010_CLK_AHB_CPU1),
	LS2010_FIXED(LS2010_CLK_CPU1_APB, "cpu1_sys_apb_clk",
		     (25 * MEGA)),
	LS2010_FIXED(LS2010_CLK_CPU1_PLL_CPU, "cpu1_sys_pll_cpu_clk", LS2010_CLK_CPU_MAX),
	LS2010_FIXED(LS2010_CLK_CPU1_FWSPI_SSI, "fwspi_ssi_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_PCIE2_AUX, "pcie2_auxclk", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_PCIE2_PCLK, "pcie2_pclk", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_PIC, "pic_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_SPI0_SSI, "spi0_ssi_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_SPI1_SSI, "spi1_ssi_clk", 0),
	LS2010_FIXED(LS2010_CLK_CPU1_SPI2_SSI, "spi2_ssi_clk", 0),

	LS2010_SUBGATE(LS2010_CLK_CPU1_DMA1_AHB, "cpu1_dma1_ahb_clk",
		       "cpu1_sys_ahb_clk", 0x000, 12),
	LS2010_SUBGATE(LS2010_CLK_CPU1_SGETH0_AHB, "cpu1_sgeth0_ahb_clk",
		       "cpu1_sys_ahb_clk", 0x000, 13),
	LS2010_SUBGATE(LS2010_CLK_CPU1_FWSPI_AHB, "cpu1_fwspi_ahb_clk",
		       "cpu1_sys_ahb_clk", 0x000, 14),
	LS2010_SUBGATE(LS2010_CLK_CPU1_SPI0_AHB, "cpu1_spi0_ahb_clk",
		       "cpu1_sys_ahb_clk", 0x000, 15),
	LS2010_SUBGATE(LS2010_CLK_CPU1_SPI1_AHB, "cpu1_spi1_ahb_clk",
		       "cpu1_sys_ahb_clk", 0x000, 16),
	LS2010_SUBGATE(LS2010_CLK_CPU1_SPI2_AHB, "cpu1_spi2_ahb_clk",
		       "cpu1_sys_ahb_clk", 0x000, 17),
	LS2010_SUBGATE(LS2010_CLK_CPU1_DEBUG1_AHB, "cpu1_debug1_ahb_clk",
		       "cpu1_sys_ahb_clk", 0x000, 18),

	LS2010_SUBGATE(LS2010_CLK_CPU1_GDMA0_APB, "cpu1_gdma0_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 12),
	LS2010_SUBGATE(LS2010_CLK_CPU1_CPUC908_APB, "cpu1_cpuc908_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 13),
	LS2010_SUBGATE(LS2010_CLK_CPU1_WDT1_APB, "cpu1_wdt1_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 14),
	LS2010_SUBGATE(LS2010_CLK_CPU1_GDMA1_APB, "cpu1_gdma1_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 15),
	LS2010_SUBGATE(LS2010_CLK_CPU1_WDT7_APB, "cpu1_wdt7_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 16),
	LS2010_SUBGATE(LS2010_CLK_CPU1_UART0_APB, "cpu1_uart0_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 17),
	LS2010_SUBGATE(LS2010_CLK_CPU1_UART1_APB, "cpu1_uart1_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 18),
	LS2010_SUBGATE(LS2010_CLK_CPU1_UART2_APB, "cpu1_uart2_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 19),
	LS2010_SUBGATE(LS2010_CLK_CPU1_UART3_APB, "cpu1_uart3_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 20),
	LS2010_SUBGATE(LS2010_CLK_CPU1_UART4_APB, "cpu1_uart4_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 21),
	LS2010_SUBGATE(LS2010_CLK_CPU1_UART5_APB, "cpu1_uart5_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 22),
	LS2010_SUBGATE(LS2010_CLK_CPU1_UART6_APB, "cpu1_uart6_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 23),
	LS2010_SUBGATE(LS2010_CLK_CPU1_UART7_APB, "cpu1_uart7_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 24),
	LS2010_SUBGATE(LS2010_CLK_CPU1_ADC0_APB, "cpu1_adc0_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 25),
	LS2010_SUBGATE(LS2010_CLK_CPU1_ADC1_APB, "cpu1_adc1_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 26),
	LS2010_SUBGATE(LS2010_CLK_CPU1_ADC2_APB, "cpu1_adc2_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 27),
	LS2010_SUBGATE(LS2010_CLK_CPU1_CPU1_CFG_APB, "cpu1_cpu1_cfg_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 28),
	LS2010_SUBGATE(LS2010_CLK_CPU1_C908_CACHE_APB, "cpu1_c908_cache_apb_clk",
		       "cpu1_sys_apb_clk", 0x008, 29),

	LS2010_SUBGATE(LS2010_CLK_CPU1_AXI, "cpu1_axi_clk",
		       "cpu1_sys_pll_cpu_clk", 0x004, 14),
	LS2010_SUBGATE(LS2010_CLK_CPU1_GDMA0_AXI, "cpu1_gdma0_axi_clk",
		       "cpu1_sys_pll_cpu_clk", 0x004, 19),
	LS2010_SUBGATE(LS2010_CLK_CPU1_DMA1_AXI, "cpu1_dma1_axi_clk",
		       "cpu1_sys_pll_cpu_clk", 0x004, 20),
	LS2010_SUBGATE(LS2010_CLK_CPU1_PCIE2_AXI, "cpu1_pcie2_axi_clk",
		       "cpu1_sys_pll_cpu_clk", 0x004, 21),
	LS2010_SUBGATE(LS2010_CLK_CPU1_FWSPI_AXI, "cpu1_fwspi_axi_clk",
		       "cpu1_sys_pll_cpu_clk", 0x004, 22),
	LS2010_SUBGATE(LS2010_CLK_CPU1_SPI0_AXI, "cpu1_spi0_axi_clk",
		       "cpu1_sys_pll_cpu_clk", 0x004, 23),
	LS2010_SUBGATE(LS2010_CLK_CPU1_SPI1_AXI, "cpu1_spi1_axi_clk",
		       "cpu1_sys_pll_cpu_clk", 0x004, 24),
	LS2010_SUBGATE(LS2010_CLK_CPU1_SGETH0_AXI, "cpu1_sgeth0_axi_clk",
		       "cpu1_sys_pll_cpu_clk", 0x004, 25),
	LS2010_SUBGATE(LS2010_CLK_CPU1_GDMA1_AXI, "cpu1_gdma1_axi_clk",
		       "cpu1_sys_pll_cpu_clk", 0x004, 26),
};

static const struct ls2010_clk_info ls2010_ddr_clk_info[] = {
	LS2010_FIXED(LS2010_CLK_DDR_32K, "clk_cpll_32k_ddr", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_DDR_DDRMC, "clk_ddrmc", 0),
	LS2010_FIXED(LS2010_CLK_DDR_DDRMC_D2, "clk_ddrmc_d2", 0),
	LS2010_FIXED(LS2010_CLK_DDR_DDRMC_REF, "clk_ddrmc_ref", 0),
	LS2010_FIXED(LS2010_CLK_DDR_DDRPHY_1X_IN, "clk_ddrphy_1x_in", 0),
	LS2010_FIXED(LS2010_CLK_DDR_DDRPHY_4X_IN, "clk_ddrphy_4x_in", 0),
	LS2010_FIXED(LS2010_CLK_DDR_APB, "ddr_sys_apb_clk", 0),
	LS2010_FIXED(LS2010_CLK_DDR_PLL, "pll_ddr_clk", LS2010_CLK_DDR_MAX),

	LS2010_SUBGATE(LS2010_CLK_DDR_DDRPHY_PCLK, "ddr_ddrphy_pclk",
		       "ddr_sys_apb_clk", 0x000, 10),
	LS2010_SUBGATE(LS2010_CLK_DDR_CFG_APB, "ddr_cfg_clk",
		       "ddr_sys_apb_clk", 0x000, 11),
	LS2010_SUBGATE(LS2010_CLK_DDR_WDT2_APB, "ddr_wdt2_apb_clk",
		       "ddr_sys_apb_clk", 0x000, 12),

	LS2010_SUBGATE(LS2010_CLK_DDR_AXI_DMC, "ddr_axi_dmc_clk",
		       "pll_ddr_clk", 0x004, 12),
	LS2010_SUBGATE(LS2010_CLK_DDR_AXI_SRAM, "ddr_axi_sram_clk",
		       "pll_ddr_clk", 0x004, 13),
};

static const struct ls2010_clk_info ls2010_periph_clk_info[] = {
	LS2010_FIXED(LS2010_CLK_PERIPH_AHB, "periph_ahb_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_AXI, "periph_axi_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_ETH0_RMII_REF, "clk_eth0_rmii_ref_clki", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_ETH0_RX, "clk_eth0_rx", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_ETH0_TX, "clk_eth0_tx", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_ETH1_RMII_REF, "clk_eth1_rmii_ref_clki", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_ETH1_RX, "clk_eth1_rx", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_ETH1_TX, "clk_eth1_tx", 0),
	LS2010_SKIP(LS2010_CLK_PERIPH_CTEST_SCAN_SKIP_ID, "ctest_scan_clk"),
	LS2010_FIXED(LS2010_CLK_PERIPH_SYS0_APB, "periph_sys0_apb_clk",
		     LS2010_CLK_APB_UART12),
	LS2010_FIXED(LS2010_CLK_PERIPH_SYS1_APB, "periph_sys1_apb_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB200_REF, "usb200_ref_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB200_UTMI, "usb200_utmi_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB201_REF, "usb201_ref_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB201_UTMI, "usb201_utmi_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB300_REF, "usb300_ref_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB300_SSPHY, "usb300_ssphy_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB300_SUSPEND, "usb300_suspend_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB300_UTMI, "usb300_utmi_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB301_REF, "usb301_ref_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB301_SSPHY, "usb301_ssphy_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB301_SUSPEND, "usb301_suspend_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_USB301_UTMI, "usb301_utmi_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_VIRTUAL_USB0, "virtual_usb0_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_VIRTUAL_USB1, "virtual_usb1_clk", 0),
	LS2010_FIXED(LS2010_CLK_PERIPH_WDT4_LRC, "wdt4_lrc_clk", 0),

	LS2010_SUBGATE(LS2010_CLK_PERIPH_WDT4_APB, "wdt4_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 12),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_CFG_APB, "periph_cfg_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 13),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_UART12_APB, "uart12_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 14),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_UART13_APB, "uart13_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 15),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_I2C0_APB, "i2c0_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 16),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_I2C1_APB, "i2c1_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 17),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_I2C2_APB, "i2c2_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 18),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_I2C3_APB, "i2c3_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 19),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_I2C4_APB, "i2c4_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 20),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_I2C5_APB, "i2c5_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 21),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_I2C6_APB, "i2c6_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 22),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_I2C7_APB, "i2c7_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 23),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_I2C8_APB, "i2c8_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 24),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_I2C9_APB, "i2c9_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 25),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_I2C10_APB, "i2c10_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 26),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_I2C11_APB, "i2c11_apb_clk",
		       "periph_sys0_apb_clk", 0x004, 27),

	LS2010_SUBGATE(LS2010_CLK_PERIPH_UART14_APB, "uart14_apb_clk",
		       "periph_sys1_apb_clk", 0x008, 12),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_UART15_APB, "uart15_apb_clk",
		       "periph_sys1_apb_clk", 0x008, 13),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_VUSB0_APB, "vusb0_apb_clk",
		       "periph_sys1_apb_clk", 0x008, 14),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_VUSB1_APB, "vusb1_apb_clk",
		       "periph_sys1_apb_clk", 0x008, 15),

	LS2010_SUBGATE(LS2010_CLK_PERIPH_ETH0_AHB, "eth0_ahb_clk",
		       "periph_ahb_clk", 0x00c, 12),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_ETH1_AHB, "eth1_ahb_clk",
		       "periph_ahb_clk", 0x00c, 13),

	LS2010_SUBGATE(LS2010_CLK_PERIPH_USB200_AXI, "usb200_axi_clk",
		       "periph_axi_clk", 0x000, 12),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_USB201_AXI, "usb201_axi_clk",
		       "periph_axi_clk", 0x000, 13),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_USB300_AXI, "usb300_axi_clk",
		       "periph_axi_clk", 0x000, 14),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_USB301_AXI, "usb301_axi_clk",
		       "periph_axi_clk", 0x000, 15),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_ETH0_AXI, "eth0_axi_clk",
		       "periph_axi_clk", 0x000, 16),
	LS2010_SUBGATE(LS2010_CLK_PERIPH_ETH1_AXI, "eth1_axi_clk",
		       "periph_axi_clk", 0x000, 17),
};

static const struct ls2010_clk_info ls2010_pipe_clk_info[] = {
	LS2010_FIXED(LS2010_CLK_PIPE_AHB, "pipe_ahb_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_APB, "pipe_apb_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_AXI, "pipe_axi_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_32K, "clk_cpll_32k_pipe", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH1_125_RX, "clk_sgeth1_125_rx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH1_125_TX, "clk_sgeth1_125_tx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH1_RX, "clk_sgeth1_rx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH1_TX, "clk_sgeth1_tx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH2_125_RX, "clk_sgeth2_125_rx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH2_125_TX, "clk_sgeth2_125_tx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH2_RX, "clk_sgeth2_rx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_SGETH2_TX, "clk_sgeth2_tx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_EMMC_CCLK_RX, "emmc_cclk_rx_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_EMMC_CCLK_TX, "emmc_cclk_tx_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_EMMC_CORE, "emmc_core_clk", LS2010_CLK_EMMC_CORE),
	LS2010_FIXED(LS2010_CLK_PIPE_EMMC_TM, "emmc_tm_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_PCIE0_AUX, "pcie0_auxclk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_PCIE0_PCLK, "pcie0_pclk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_PCIE1_AUX, "pcie1_auxclk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_PCIE1_PCLK, "pcie1_pclk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_PHY_LNK, "phy_lnk_clk_tx", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_VP0_INT, "vp0_int_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_VP0_OUT, "vp0_out_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_VP0_VDAC, "vp0_vdac_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_VP1_INT, "vp1_int_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_VP1_OUT, "vp1_out_clk", 0),
	LS2010_FIXED(LS2010_CLK_PIPE_VP1_VDAC, "vp1_vdac_clk", 0),

	LS2010_SUBGATE(LS2010_CLK_PIPE_EMMC_AHB, "pipe_emmc_ahb_clk",
		       "pipe_ahb_clk", 0x008, 12),
	LS2010_SUBGATE(LS2010_CLK_PIPE_SGETH1_AHB, "pipe_sgeth1_ahb_clk",
		       "pipe_ahb_clk", 0x008, 13),
	LS2010_SUBGATE(LS2010_CLK_PIPE_SGETH2_AHB, "pipe_sgeth2_ahb_clk",
		       "pipe_ahb_clk", 0x008, 14),

	LS2010_SUBGATE(LS2010_CLK_PIPE_VP0_APB, "pipe_vp0_apb_clk",
		       "pipe_apb_clk", 0x004, 12),
	LS2010_SUBGATE(LS2010_CLK_PIPE_VP1_APB, "pipe_vp1_apb_clk",
		       "pipe_apb_clk", 0x004, 13),
	LS2010_SUBGATE(LS2010_CLK_PIPE_CFG_APB, "pipe_pipe_cfg_apb_clk",
		       "pipe_apb_clk", 0x004, 14),
	LS2010_SUBGATE(LS2010_CLK_PIPE_WDT3_APB, "pipe_wdt3_apb_clk",
		       "pipe_apb_clk", 0x004, 15),
	LS2010_SUBGATE(LS2010_CLK_PIPE_JPEG0_APB, "pipe_jpeg0_apb_clk",
		       "pipe_apb_clk", 0x004, 16),
	LS2010_SUBGATE(LS2010_CLK_PIPE_JPEG1_APB, "pipe_jpeg1_apb_clk",
		       "pipe_apb_clk", 0x004, 17),
	LS2010_SUBGATE(LS2010_CLK_PIPE_GDMA2_APB, "pipe_gdma2_apb_clk",
		       "pipe_apb_clk", 0x004, 18),
	LS2010_SUBGATE(LS2010_CLK_PIPE_GRAPHIC2D_APB, "pipe_graphic2d_apb_clk",
		       "pipe_apb_clk", 0x004, 19),
	LS2010_SUBGATE(LS2010_CLK_PIPE_DPTX_APB, "pipe_dptx_apb_clk",
		       "pipe_apb_clk", 0x004, 20),

	LS2010_SUBGATE(LS2010_CLK_PIPE_PCIE0_AXI, "pipe_pcie0_axi_clk",
		       "pipe_axi_clk", 0x000, 12),
	LS2010_SUBGATE(LS2010_CLK_PIPE_PCIE1_AXI, "pipe_pcie1_axi_clk",
		       "pipe_axi_clk", 0x000, 13),
	LS2010_SUBGATE(LS2010_CLK_PIPE_VP0_AXI, "pipe_vp0_axi_clk",
		       "pipe_axi_clk", 0x000, 14),
	LS2010_SUBGATE(LS2010_CLK_PIPE_VP1_AXI, "pipe_vp1_axi_clk",
		       "pipe_axi_clk", 0x000, 15),
	LS2010_SUBGATE(LS2010_CLK_PIPE_EMMC_AXI, "pipe_emmc_axi_clk",
		       "pipe_axi_clk", 0x000, 16),
	LS2010_SUBGATE(LS2010_CLK_PIPE_JPEG0_AXI, "pipe_jpeg0_axi_clk",
		       "pipe_axi_clk", 0x000, 17),
	LS2010_SUBGATE(LS2010_CLK_PIPE_JPEG1_AXI, "pipe_jpeg1_axi_clk",
		       "pipe_axi_clk", 0x000, 18),
	LS2010_SUBGATE(LS2010_CLK_PIPE_SGETH1_AXI, "pipe_sgeth1_axi_clk",
		       "pipe_axi_clk", 0x000, 19),
	LS2010_SUBGATE(LS2010_CLK_PIPE_SGETH2_AXI, "pipe_sgeth2_axi_clk",
		       "pipe_axi_clk", 0x000, 20),
	LS2010_SUBGATE(LS2010_CLK_PIPE_GDMA2_AXI, "pipe_gdma2_axi_clk",
		       "pipe_axi_clk", 0x000, 21),
	LS2010_SUBGATE(LS2010_CLK_PIPE_GRAPHIC2D_AXI, "pipe_graphic2d_axi_clk",
		       "pipe_axi_clk", 0x000, 22),
};

static const struct ls2010_clk_domain_data ls2010_cpu0_data = {
	.clk_info = ls2010_cpu0_clk_info,
	.nr_clks = ARRAY_SIZE(ls2010_cpu0_clk_info),
	.name = "cpu0",
};

static const struct ls2010_clk_domain_data ls2010_cpu1_data = {
	.clk_info = ls2010_cpu1_clk_info,
	.nr_clks = ARRAY_SIZE(ls2010_cpu1_clk_info),
	.name = "cpu1",
	.own_reg1_off = LS2010_CLK_CPU1_OWN_REG1_OFF,
};

static const struct ls2010_clk_domain_data ls2010_ddr_data = {
	.clk_info = ls2010_ddr_clk_info,
	.nr_clks = ARRAY_SIZE(ls2010_ddr_clk_info),
	.name = "ddr",
	.own_reg1_off = LS2010_CLK_DDR_OWN_REG1_OFF,
};

static const struct ls2010_clk_domain_data ls2010_periph_data = {
	.clk_info = ls2010_periph_clk_info,
	.nr_clks = ARRAY_SIZE(ls2010_periph_clk_info),
	.name = "periph",
	.own_reg1_off = LS2010_CLK_PERIPH_OWN_REG1_OFF,
};

static const struct ls2010_clk_domain_data ls2010_pipe_data = {
	.clk_info = ls2010_pipe_clk_info,
	.nr_clks = ARRAY_SIZE(ls2010_pipe_clk_info),
	.name = "pipe",
	.own_reg1_off = LS2010_CLK_PIPE_OWN_REG1_OFF,
};

struct ls2010_clk_reg_map {
	const char *parent_name;
	void __iomem *base;
	u16 mux_off;
	u8  mux_width;
	u8  mux_shift;
	u16 div_off;
	u8  div_width;
	u8  div_shift;
	u16 cg_off;
	s8  rst_bit;
};

#define _MDGR(_m, _mw, _d, _dw, _g, _r) \
	{ .mux_off = (_m), .mux_width = (_mw), \
	  .div_off = (_d), .div_width = (_dw), \
	  .cg_off = (_g), .rst_bit = (_r) }
#define _MG_P(_g, _r, _p)	{ .cg_off = (_g), .rst_bit = (_r), \
				  .parent_name = (_p) }
#define _MDG_P(_d, _dw, _g, _r, _p)	{ .div_off = (_d), .div_width = (_dw), \
					  .cg_off = (_g), .rst_bit = (_r), \
					  .parent_name = (_p) }
#define _MCG(_m, _mw, _g, _r)	_MDGR((_m), (_mw), 0, 0, (_g), (_r))
#define _NOREG()		_MDGR(0, 0, 0, 0, 0, -1)

static const struct ls2010_clk_reg_map ls2010_cpu0_reg_map[] = {
	[0]  = _NOREG(),
	[1]  = _NOREG(),
	[2]  = _NOREG(),
	[3]  = _NOREG(),
	[4]  = _MG_P(0x0c0, -1, "clk_bpll_200m"),
	[5]  = _MG_P(0x0d4, -1, "clk_bpll_200m"),
	[6]  = _NOREG(),
	[7]  = _NOREG(),
	[8]  = _MDG_P(0x028, 4, 0x02c, 2, "clk_bpll_100m"),
	[9]  = _MDG_P(0x030, 4, 0x034, 3, "clk_bpll_100m"),
	[10] = _MDG_P(0x078, 4, 0x07c, 12, "clk_bpll_100m"),
	[11] = _MDG_P(0x080, 4, 0x084, 13, "clk_bpll_100m"),
	[12] = _MDG_P(0x088, 4, 0x08c, 14, "clk_bpll_100m"),
	[13] = _MDG_P(0x090, 4, 0x094, 15, "clk_bpll_100m"),
	[14] = _MDG_P(0x098, 4, 0x09c, 16, "clk_bpll_100m"),
	[15] = _MDG_P(0x0a0, 4, 0x0a4, 17, "clk_bpll_100m"),
	[16] = _MDG_P(0x038, 4, 0x03c, 4, "clk_bpll_100m"),
	[17] = _MDG_P(0x040, 4, 0x044, 5, "clk_bpll_100m"),
	[18] = _MDG_P(0x048, 4, 0x04c, 6, "clk_bpll_100m"),
	[19] = _MDG_P(0x050, 4, 0x054, 7, "clk_bpll_100m"),
	[20] = _MDG_P(0x058, 4, 0x05c, 8, "clk_bpll_100m"),
	[21] = _MDG_P(0x060, 4, 0x064, 9, "clk_bpll_100m"),
	[22] = _MDG_P(0x068, 4, 0x06c, 10, "clk_bpll_100m"),
	[23] = _MDG_P(0x070, 4, 0x074, 11, "clk_bpll_100m"),
	[24] = _MDGR(0x010, 9, 0x014, 4, 0x018, 0),
	[25] = _MDGR(0x01c, 9, 0x020, 4, 0x024, 1),
	[26] = _MCG(0x0b8, 5, 0x0bc, 19),
	[27] = _MCG(0x0b0, 5, 0x0b4, 18),
	[28] = _MCG(0x0cc, 5, 0x0d0, 21),
	[29] = _MCG(0x0c4, 5, 0x0c8, 20),
	[30] = _MCG(0x0e0, 5, 0x0e4, 22),
	[31] = _NOREG(),
	[32] = _MDGR(0x108, 7, 0x10c, 10, 0x110, 25),
	[33] = _MDGR(0x0fc, 5, 0x100, 10, 0x104, 24),
	[34] = _MDGR(0x0f0, 7, 0x0f4, 2, 0x0f8, 23),
	[35] = _MDGR(0x114, 7, 0x118, 8, 0x11c, 26),
	[36] = _NOREG(),
	[37] = _NOREG(),
	[38] = _NOREG(),
	[39] = _NOREG(),
	[40] = _NOREG(),
	[41] = _NOREG(),
};

static const struct ls2010_clk_reg_map ls2010_cpu1_reg_map[] = {
	[0]  = _NOREG(),
	[1]  = _NOREG(),

	[2]  = _MDGR(0x24, 7, 0x28, 6, 0x2c, 3),
	[3]  = _MDGR(0x18, 7, 0x1c, 6, 0x20, 0),
	[4]  = _MDGR(0x0c, 7, 0x10, 6, 0x14, 1),
	[5]  = _MDGR(0x00, 7, 0x04, 6, 0x08, 2),
	[6]  = _NOREG(),
	[7]  = _NOREG(),
	[8]  = _NOREG(),
	[9]  = _MDG_P(0x4c, 4, 0x54, 6, "clk_xtal_25m"),
	[10] = _MCG(0x38, 9, 0x40, 5),
	[11] = _MG_P(0x34, 4, "clk_bpll_250m"),
	[12] = _NOREG(),
	[13] = _MDG_P(0x58, 4, 0x60, 7, "clk_xtal_25m"),
	[14] = _MDG_P(0x64, 4, 0x6c, 8, "clk_xtal_25m"),
	[15] = _MDG_P(0x70, 4, 0x78, 9, "clk_xtal_25m"),
};

static const struct ls2010_clk_reg_map ls2010_ddr_reg_map[] = {
	[0] = _NOREG(),

	[1] = _MDGR(0x14, 9, 0x18, 4, 0x1c, 2),
	[2] = _MDGR(0x20, 9, 0x24, 4, 0x28, 3),
	[3] = _MCG(0x2c, 5, 0x30, 4),
	[4] = _MDGR(0x08, 9, 0x0c, 4, 0x10, 1),
	[5] = _MCG(0x00, 9, 0x04, 0),
	[6] = _NOREG(),
	[7] = _NOREG(),
};

static const struct ls2010_clk_reg_map ls2010_periph_reg_map[] = {
	[0]  = _NOREG(),
	[1]  = _NOREG(),

	[2]  = _MDGR(0x0d4, 7, 0x0d8, 4, 0x0dc, 4),
	[3]  = _MDGR(LS2010_PERIPH_ETH0_RX_SW, 7,
			     LS2010_PERIPH_ETH0_RX_DIV, 7, 0x0c4, 2),
	[4]  = _MDGR(0x0a4, 9, 0x0a8, 7, 0x0ac, 0),
	[5]  = _MDGR(0x0e0, 7, 0x0e4, 4, 0x0e8, 5),
	[6]  = _MDGR(0x0c8, 7, 0x0cc, 7, 0x0d0, 3),
	[7]  = _MDGR(0x0b0, 9, 0x0b4, 7, 0x0b8, 1),
	[8]  = _NOREG(),
	[9]  = _NOREG(),
	[10] = _NOREG(),

	[11] = _MDGR(0x158, 5, 0x15c, 4, 0x160, -1),
	[12] = _MDGR(0x0ec, 9, 0x000, 0, 0x0f0, -1),
	[13] = _MDGR(0x164, 5, 0x168, 4, 0x16c, -1),
	[14] = _MDGR(0x0f4, 9, 0x000, 0, 0x0f8, -1),
	[15] = _MDGR(0x108, 11, 0x10c, 4, 0x110, -1),
	[16] = _MDGR(0x114, 5, 0x000, 0, 0x118, -1),
	[17] = _MDGR(0x0fc, 5, 0x100, 4, 0x104, -1),
	[18] = _MDGR(0x11c, 9, 0x000, 0, 0x120, -1),
	[19] = _MDGR(0x130, 11, 0x134, 4, 0x138, -1),
	[20] = _MDGR(0x13c, 5, 0x000, 0, 0x140, -1),
	[21] = _MDGR(0x124, 5, 0x128, 4, 0x12c, -1),
	[22] = _MDGR(0x144, 9, 0x000, 0, 0x148, -1),
	[23] = _MDGR(0x170, 5, 0x000, 0, 0x174, -1),
	[24] = _MDGR(0x178, 5, 0x000, 0, 0x17c, -1),
	[25] = _MG_P(0x154, -1, "clk_cpll_32k"),

	[26] = _NOREG(),
	[27] = _NOREG(),
	[28] = _NOREG(),
	[29] = _NOREG(),
	[30] = _NOREG(),
	[31] = _NOREG(),
	[32] = _NOREG(),
	[33] = _NOREG(),
	[34] = _NOREG(),
	[35] = _NOREG(),
	[36] = _NOREG(),
	[37] = _NOREG(),
	[38] = _NOREG(),
	[39] = _NOREG(),
	[40] = _NOREG(),
	[41] = _NOREG(),
	[42] = _NOREG(),
	[43] = _NOREG(),
	[44] = _NOREG(),
	[45] = _NOREG(),
	[46] = _NOREG(),
	[47] = _NOREG(),
	[48] = _NOREG(),
	[49] = _NOREG(),
	[50] = _NOREG(),
	[51] = _NOREG(),
	[52] = _NOREG(),
	[53] = _NOREG(),
};

static const struct ls2010_clk_reg_map ls2010_pipe_reg_map[] = {
	[0]  = _NOREG(),
	[1]  = _NOREG(),
	[2]  = _NOREG(),
	[3]  = _NOREG(),

	[4]  = _MDGR(0xcc, 7, 0xd0, 6, 0xd4, 17),
	[5]  = _MDGR(0xc0, 7, 0xc4, 6, 0xc8, 16),
	[6]  = _MDGR(0xb4, 7, 0xb8, 6, 0xbc, 15),
	[7]  = _MDGR(0xa8, 7, 0xac, 6, 0xb0, 14),
	[8]  = _MDGR(0xfc, 7, 0x100, 6, 0x104, 21),
	[9]  = _MDGR(0xf0, 7, 0xf4, 6, 0xf8, 20),
	[10] = _MDGR(0xe4, 7, 0xe8, 6, 0xec, 19),
	[11] = _MDGR(0xd8, 7, 0xdc, 6, 0xe0, 18),

	[12] = _MDGR(0x94, 7, 0x98, 10, 0x9c, 13),
	[13] = _MDGR(0x7c, 5, 0x80, 10, 0x84, 11),
	[14] = _MDGR(0x70, 7, 0x74, 2, 0x78, 10),
	[15] = _MDGR(0x88, 7, 0x8c, 8, 0x90, 12),
	[16] = _MCG(0x08, 9, 0x10, 1),
	[17] = _MG_P(0x04, 0, "clk_bpll_250m"),
	[18] = _MCG(0x1c, 9, 0x24, 3),
	[19] = _MG_P(0x18, 2, "clk_bpll_250m"),
	[20] = _MCG(0x108, 7, 0x10c, 22),
	[21] = _MCG(0x28, 5, 0x30, 4),
	[22] = _MCG(0x40, 5, 0x48, 6),
	[23] = _MCG(0x34, 5, 0x3c, 5),
	[24] = _MCG(0x4c, 5, 0x54, 7),
	[25] = _MCG(0x64, 5, 0x6c, 9),
	[26] = _MCG(0x58, 5, 0x60, 8),
};

struct ls2010_gate_hw {
	struct clk_hw hw;
	struct list_head node;
	void __iomem *base;
	spinlock_t *lock;
	u16 cg_off;
	u8 bit;
	bool shared;
};

static DEFINE_SPINLOCK(ls2010_gate_lock);
static LIST_HEAD(ls2010_gate_list);

#define LS2010_CLK_COMMON_GATE_BIT	0

#define to_ls2010_gate_hw(_hw) \
	container_of(_hw, struct ls2010_gate_hw, hw)

static bool ls2010_is_fpga_platform(void)
{
	return of_machine_is_compatible(LS2010_FPGA_COMPATIBLE);
}

static int ls2010_gate_enable(struct clk_hw *hw)
{
	struct ls2010_gate_hw *gate = to_ls2010_gate_hw(hw);
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(gate->lock, flags);
	val = readl(gate->base + gate->cg_off);
	val |= BIT(gate->bit);
	writel(val, gate->base + gate->cg_off);
	spin_unlock_irqrestore(gate->lock, flags);
	return 0;
}

static void ls2010_gate_disable(struct clk_hw *hw)
{
	struct ls2010_gate_hw *gate = to_ls2010_gate_hw(hw);
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(gate->lock, flags);
	val = readl(gate->base + gate->cg_off);
	val &= ~BIT(gate->bit);
	writel(val, gate->base + gate->cg_off);
	spin_unlock_irqrestore(gate->lock, flags);
}

static int ls2010_gate_is_enabled(struct clk_hw *hw)
{
	struct ls2010_gate_hw *gate = to_ls2010_gate_hw(hw);
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(gate->lock, flags);
	val = readl(gate->base + gate->cg_off);
	spin_unlock_irqrestore(gate->lock, flags);

	return !!(val & BIT(gate->bit));
}

static const struct clk_ops ls2010_gate_ops = {
	.enable = ls2010_gate_enable,
	.disable = ls2010_gate_disable,
	.is_enabled = ls2010_gate_is_enabled,
};

static const struct clk_ops ls2010_shared_gate_ops = {
	.enable = ls2010_gate_enable,
	.is_enabled = ls2010_gate_is_enabled,
};

static void ls2010_gate_list_remove(void *data)
{
	struct ls2010_gate_hw *gate = data;
	unsigned long flags;

	spin_lock_irqsave(&ls2010_gate_lock, flags);
	list_del_init(&gate->node);
	spin_unlock_irqrestore(&ls2010_gate_lock, flags);
}

int ls2010_clk_gate_force(struct clk *clk, bool enable)
{
	struct ls2010_gate_hw *gate;
	struct clk_hw *hw;
	unsigned long flags;
	int ret = 0;

	if (!clk) {
		return -EINVAL;
	}

	hw = __clk_get_hw(clk);
	if (!hw) {
		return -EINVAL;
	}

	spin_lock_irqsave(&ls2010_gate_lock, flags);
	list_for_each_entry(gate, &ls2010_gate_list, node) {
		if (&gate->hw == hw && !gate->shared) {
			if (enable) {
				ret = ls2010_gate_enable(hw);
			} else {
				ls2010_gate_disable(hw);
			}
			spin_unlock_irqrestore(&ls2010_gate_lock, flags);
			return ret;
		}
	}
	spin_unlock_irqrestore(&ls2010_gate_lock, flags);

	return -EINVAL;
}
EXPORT_SYMBOL_GPL(ls2010_clk_gate_force);

static int ls2010_gate_register_addr(struct device *dev, const char *name,
				     const char *parent_name,
				     void __iomem *base, u16 cg_off, u8 bit,
				     unsigned long flags, bool shared,
				     spinlock_t *lock,
				     struct clk_hw **hw_out)
{
	struct ls2010_gate_hw *gate;
	unsigned long lock_flags;
	int ret;

	if (!name || !parent_name || !parent_name[0] || !base) {
		return -EINVAL;
	}

	gate = devm_kzalloc(dev, sizeof(*gate), GFP_KERNEL);
	if (!gate) {
		return -ENOMEM;
	}

	gate->base = base;
	gate->lock = lock;
	gate->cg_off = cg_off;
	gate->bit = bit;
	gate->shared = shared;
	INIT_LIST_HEAD(&gate->node);
	gate->hw.init = CLK_HW_INIT(name, parent_name,
				    shared ? &ls2010_shared_gate_ops :
					     &ls2010_gate_ops,
				    flags);

	*hw_out = &gate->hw;
	ret = devm_clk_hw_register(dev, *hw_out);
	if (ret) {
		return ret;
	}

	spin_lock_irqsave(&ls2010_gate_lock, lock_flags);
	list_add_tail(&gate->node, &ls2010_gate_list);
	spin_unlock_irqrestore(&ls2010_gate_lock, lock_flags);

	return devm_add_action_or_reset(dev, ls2010_gate_list_remove, gate);
}

static int ls2010_gate_register(struct device *dev, const char *name,
				const char *parent_name,
				const struct ls2010_clk_reg_map *rmap,
				struct ls2010_clk_ctrl *ctrl,
				struct clk_hw **hw_out,
				bool shared)
{
	if (!rmap) {
		return -EINVAL;
	}

	return ls2010_gate_register_addr(dev, name, parent_name,
					 rmap->base ?: ctrl->base,
					 rmap->cg_off,
					 LS2010_CLK_COMMON_GATE_BIT,
					 CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED,
					 shared, ctrl->lock, hw_out);
}

struct ls2010_div_hw {
	struct clk_hw hw;
	void __iomem *base;
	spinlock_t *lock;
	u16 div_off;
	u8 width;
	u8 shift;
};

#define to_ls2010_div_hw(_hw) \
	container_of(_hw, struct ls2010_div_hw, hw)

static unsigned long ls2010_div_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct ls2010_div_hw *div = to_ls2010_div_hw(hw);
	unsigned long flags;
	u32 val, divider;

	spin_lock_irqsave(div->lock, flags);
	val = readl(div->base + div->div_off);
	spin_unlock_irqrestore(div->lock, flags);

	val = (val >> div->shift) & GENMASK(div->width - 1, 0);
	divider = val + 1;

	return parent_rate / divider;
}

static long ls2010_div_round_rate(struct clk_hw *hw, unsigned long rate,
				  unsigned long *parent_rate)
{
	struct ls2010_div_hw *div = to_ls2010_div_hw(hw);
	u32 max_div = BIT(div->width);
	u32 target_div;

	if (!*parent_rate || !rate) {
		return 0;
	}

	target_div = DIV_ROUND_UP(*parent_rate, rate);
	if (target_div > max_div) {
		target_div = max_div;
	}

	return *parent_rate / target_div;
}

static int ls2010_div_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent_rate)
{
	struct ls2010_div_hw *div = to_ls2010_div_hw(hw);
	unsigned long flags;
	u32 max_div = BIT(div->width);
	u32 target_div, val, reg;

	if (!parent_rate || !rate) {
		return -EINVAL;
	}

	target_div = DIV_ROUND_UP(parent_rate, rate);
	if (target_div > max_div) {
		target_div = max_div;
	}

	val = target_div - 1;

	spin_lock_irqsave(div->lock, flags);
	reg = readl(div->base + div->div_off);
	reg &= ~(GENMASK(div->width - 1, 0) << div->shift);
	reg |= (val & GENMASK(div->width - 1, 0)) << div->shift;
	writel(reg, div->base + div->div_off);
	spin_unlock_irqrestore(div->lock, flags);

	return 0;
}

static const struct clk_ops ls2010_div_ops = {
	.recalc_rate = ls2010_div_recalc_rate,
	.round_rate = ls2010_div_round_rate,
	.set_rate = ls2010_div_set_rate,
};

static int ls2010_div_register(struct device *dev, const char *name,
			       const char *parent_name,
			       const struct ls2010_clk_reg_map *rmap,
			       struct ls2010_clk_ctrl *ctrl,
			       struct clk_hw **hw_out)
{
	struct ls2010_div_hw *div;

	if (!name || !parent_name || !parent_name[0] || !rmap) {
		return -EINVAL;
	}

	div = devm_kzalloc(dev, sizeof(*div), GFP_KERNEL);
	if (!div) {
		return -ENOMEM;
	}

	div->base = rmap->base ?: ctrl->base;
	div->lock = ctrl->lock;
	div->div_off = rmap->div_off;
	div->width = rmap->div_width;
	div->shift = rmap->div_shift;
	div->hw.init = CLK_HW_INIT(name, parent_name, &ls2010_div_ops,
				   CLK_SET_RATE_PARENT);

	*hw_out = &div->hw;
	return devm_clk_hw_register(dev, *hw_out);
}

struct ls2010_mux_hw {
	struct clk_hw hw;
	void __iomem *base;
	spinlock_t *lock;
	u16 mux_off;
	u8 shift;
	u8 num_parents;
};

#define to_ls2010_mux_hw(_hw) \
	container_of(_hw, struct ls2010_mux_hw, hw)

static u8 ls2010_mux_get_parent(struct clk_hw *hw)
{
	struct ls2010_mux_hw *mux = to_ls2010_mux_hw(hw);
	unsigned long flags;
	u32 mask = GENMASK(mux->num_parents - 1, 0);
	u32 val;
	u8 i;

	spin_lock_irqsave(mux->lock, flags);
	val = readl(mux->base + mux->mux_off);
	spin_unlock_irqrestore(mux->lock, flags);

	val = (val >> mux->shift) & mask;
	if (!val) {
		return 0;
	}
	if (!(val & (val - 1))) {
		i = __ffs(val);
		if (i < mux->num_parents) {
			return i;
		}
	}

	pr_warn_once("%s: invalid mux reg value 0x%x (expected one-hot), defaulting to parent 0\n",
		     clk_hw_get_name(hw), val);
	return 0;
}

static int ls2010_mux_set_parent(struct clk_hw *hw, u8 index)
{
	struct ls2010_mux_hw *mux = to_ls2010_mux_hw(hw);
	unsigned long flags;
	u32 mask = GENMASK(mux->num_parents - 1, 0);
	u32 reg;

	if (WARN_ON_ONCE(index >= mux->num_parents)) {
		return -EINVAL;
	}

	spin_lock_irqsave(mux->lock, flags);
	reg = readl(mux->base + mux->mux_off);
	reg &= ~(mask << mux->shift);
	reg |= BIT(index) << mux->shift;
	writel(reg, mux->base + mux->mux_off);
	spin_unlock_irqrestore(mux->lock, flags);

	return 0;
}

static const struct clk_ops ls2010_mux_ops = {
	.get_parent = ls2010_mux_get_parent,
	.set_parent = ls2010_mux_set_parent,
	.determine_rate = clk_hw_determine_rate_no_reparent,
};

static const char * const lpc0_parents[] = {
	"clk_bpll_40m", "clk_bpll_50m", "clk_bpll_66m", "pad_lpc0_clk_int_i",
};

static const char * const lpc1_parents[] = {
	"clk_bpll_40m", "clk_bpll_50m", "clk_bpll_66m", "pad_lpc1_clk_int_i",
};

static const char * const ltpi0_scm_parents[] = {
	"clk_cpll_120m", "clk_bpll_200m",
};

static const char * const ltpi0_hpm_parents[] = {
	"clk_cpll_120m", "clk_bpll_200m",
};

static const char * const ltpi1_scm_parents[] = {
	"clk_cpll_120m", "clk_bpll_200m",
};

static const char * const ltpi1_hpm_parents[] = {
	"clk_cpll_120m", "clk_bpll_200m",
};

static const char * const otp_parents[] = {
	"clk_xtal_25m", "clk_bpll_50m",
};

static const char * const ddrmc_ref_parents[] = {
	"clk_xtal_25m", "clk_bpll_50m",
};

static const char * const sd_cclk_tx_parents[] = {
	"clk_xtal_25m", "clk_cpll_200m",
};

static const char * const eth0_rmii_parents[] = {
	"clk_xtal_25m", "clk_bpll_50m", "pad_eth0_rmii_rclki_i",
};

static const char * const eth0_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_125m", "pad_eth0_rmii_rclki_i",
};

static const char * const eth1_rmii_parents[] = {
	"clk_xtal_25m", "clk_bpll_50m", "pad_eth1_rmii_rclki_i",
};

static const char * const vp0_int_parents[] = {
	"clk_bpll_166m", "clk_cpll_200m",
};

static const char * const vp1_int_parents[] = {
	"clk_bpll_166m", "clk_cpll_200m",
};

static const char * const vp0_vdac_parents[] = {
	"clk_xtal_25m", "clk_vpll_div0",
};

static const char * const vp1_vdac_parents[] = {
	"clk_xtal_25m", "clk_vpll_div0",
};

static const char * const vp0_out_parents[] = {
	"clk_xtal_25m", "clk_vpll_div0",
};

static const char * const vp1_out_parents[] = {
	"clk_xtal_25m", "clk_vpll_div0",
};

static const char * const emmc_cclk_tx_parents[] = {
	"clk_xtal_25m", "clk_cpll_200m",
};

static const char * const sgeth0_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth0_pipe_clk",
};

static const char * const sgeth0_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth0_rx_clk",
};

static const char * const sgeth0_125_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth0_pipe_clk",
};

static const char * const sgeth0_125_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth0_rx_clk",
};

static const char * const sgeth1_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth1_pipe_clk",
};

static const char * const sgeth1_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth1_rx_clk",
};

static const char * const sgeth1_125_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth1_pipe_clk",
};

static const char * const sgeth1_125_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth1_rx_clk",
};

static const char * const sgeth2_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth2_pipe_clk",
};

static const char * const sgeth2_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth2_rx_clk",
};

static const char * const sgeth2_125_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth2_pipe_clk",
};

static const char * const sgeth2_125_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "sgeth2_rx_clk",
};

static const char * const sd_core_parents[] = {
	"clk_xtal_25m", "clk_bpll_125m", "clk_cpll_200m",
};

static const char * const sd_cclk_rx_parents[] = {
	"clk_xtal_25m", "clk_cpll_200m", "pad_sd_clk_i",
};

static const char * const sd_tm_parents[] = {
	"clk_bpll_20m", "clk_xtal_25m", "clk_bpll_50m",
};

static const char * const eth1_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_125m", "pad_eth1_rmii_rclki_i",
};

static const char * const emmc_core_parents[] = {
	"clk_xtal_25m", "clk_bpll_125m", "clk_cpll_200m",
};

static const char * const emmc_tm_parents[] = {
	"clk_bpll_20m", "clk_xtal_25m", "clk_bpll_50m",
};

static const char * const emmc_cclk_rx_parents[] = {
	"clk_xtal_25m", "clk_cpll_200m", "pad_emmc_sd_clk_i",
};

static const char * const phy_lnk_parents[] = {
	"clk_xtal_25m", "clk_cpll_300m", "phy_lnk_clk",
};

static const char * const ddrmc_parents[] = {
	"clk_xtal_25m", "clk_cpll_600m", "clk_dpll_666m", "clk_dpll_800m",
};

static const char * const ddrmc_d2_parents[] = {
	"clk_xtal_25m", "clk_cpll_600m", "clk_dpll_666m", "clk_dpll_800m",
};

static const char * const ddrphy_1x_in_parents[] = {
	"clk_xtal_25m", "clk_cpll_600m", "clk_dpll_666m", "clk_dpll_800m",
};

static const char * const ddrphy_4x_in_parents[] = {
	"clk_xtal_25m", "clk_cpll_600m", "clk_dpll_666m", "clk_dpll_800m",
};

static const char * const eth0_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_100m", "clk_bpll_125m", "pad_eth0_rmii_rclki_i",
};

static const char * const eth1_tx_parents[] = {
	"clk_xtal_25m", "clk_bpll_100m", "clk_bpll_125m", "pad_eth1_rmii_rclki_i",
};

static const char * const pcie0_aux_parents[] = {
	"clk_xtal_25m", "clk_bpll_50m", "clk_bpll_250m", "phy_pcie0_pclk",
};

static const char * const pcie1_aux_parents[] = {
	"clk_xtal_25m", "clk_bpll_50m", "clk_bpll_250m", "phy_pcie1_pclk",
};

static const char * const pcie2_aux_parents[] = {
	"clk_xtal_25m", "clk_bpll_50m", "clk_bpll_250m", "phy_pcie2_pclk",
};

static const char * const usb200_ref_parents[] = {
	"clk_cpll_32k", "clk_bpll_50m",
};

static const char * const usb201_ref_parents[] = {
	"clk_cpll_32k", "clk_bpll_50m",
};

static const char * const usb200_utmi_parents[] = {
	"clk_cpll_60m", "usb0_utmi_clk", "usb1_utmi_clk", "usb2_utmi_clk",
};

static const char * const usb201_utmi_parents[] = {
	"clk_cpll_60m", "usb0_utmi_clk", "usb1_utmi_clk", "usb2_utmi_clk",
};

static const char * const usb300_utmi_parents[] = {
	"clk_cpll_60m", "usb0_utmi_clk", "usb1_utmi_clk", "usb2_utmi_clk",
};

static const char * const usb301_utmi_parents[] = {
	"clk_cpll_60m", "usb0_utmi_clk", "usb1_utmi_clk", "usb2_utmi_clk",
};

static const char * const usb300_ssphy_parents[] = {
	"clk_bpll_125m", "usb300_ssphy_pclk",
};

static const char * const usb301_ssphy_parents[] = {
	"clk_bpll_125m", "usb301_ssphy_pclk",
};

static const char * const usb300_ref_parents[] = {
	"clk_cpll_30m", "clk_bpll_40m", "clk_cpll_48m", "clk_bpll_100m",
	"clk_bpll_200m",
};

static const char * const usb301_ref_parents[] = {
	"clk_cpll_30m", "clk_bpll_40m", "clk_cpll_48m", "clk_bpll_100m",
	"clk_bpll_200m",
};

static const char * const usb300_suspend_parents[] = {
	"clk_cpll_32k", "clk_bpll_125m",
};

static const char * const usb301_suspend_parents[] = {
	"clk_cpll_32k", "clk_bpll_125m",
};

static const char * const virtual_usb0_parents[] = {
	"clk_bpll_40m", "clk_cpll_80m",
};

static const char * const virtual_usb1_parents[] = {
	"clk_bpll_40m", "clk_cpll_80m",
};

static int ls2010_mux_register(struct device *dev, const char *name,
			       const struct ls2010_clk_reg_map *rmap,
			       struct ls2010_clk_ctrl *ctrl,
			       const char * const *parents,
			       u8 num_parents,
			       struct clk_hw **hw_out)
{
	struct ls2010_mux_hw *mux;
	struct clk_init_data init;
	int ret, i;

	if (!name || !rmap || !parents || !num_parents ||
	    num_parents > 32 || !rmap->mux_width ||
	    rmap->mux_width > 32 || num_parents > rmap->mux_width) {
		return -EINVAL;
	}
	for (i = 0; i < num_parents; i++) {
		if (!parents[i] || !parents[i][0]) {
			return -EINVAL;
		}
	}

	mux = devm_kzalloc(dev, sizeof(*mux), GFP_KERNEL);
	if (!mux) {
		return -ENOMEM;
	}

	mux->base = rmap->base ?: ctrl->base;
	mux->lock = ctrl->lock;
	mux->mux_off = rmap->mux_off;
	mux->shift = rmap->mux_shift;
	mux->num_parents = num_parents;

	init = (struct clk_init_data){
		.name		= name,
		.ops		= &ls2010_mux_ops,
		.parent_names	= parents,
		.num_parents	= num_parents,
		.flags		= CLK_SET_RATE_PARENT,
	};
	mux->hw.init = &init;

	*hw_out = &mux->hw;
	ret = devm_clk_hw_register(dev, *hw_out);
	if (ret) {
		return ret;
	}

	return 0;
}

static const char * const * const ls2010_cpu0_mux_parents[] = {
	[24] = lpc0_parents,
	[25] = lpc1_parents,
	[26] = ltpi0_hpm_parents,
	[27] = ltpi0_scm_parents,
	[28] = ltpi1_hpm_parents,
	[29] = ltpi1_scm_parents,
	[30] = otp_parents,
	[32] = sd_cclk_rx_parents,
	[33] = sd_cclk_tx_parents,
	[34] = sd_core_parents,
	[35] = sd_tm_parents,
};

static const u8 ls2010_cpu0_mux_num_parents[] = {
	[24] = ARRAY_SIZE(lpc0_parents),
	[25] = ARRAY_SIZE(lpc1_parents),
	[26] = ARRAY_SIZE(ltpi0_hpm_parents),
	[27] = ARRAY_SIZE(ltpi0_scm_parents),
	[28] = ARRAY_SIZE(ltpi1_hpm_parents),
	[29] = ARRAY_SIZE(ltpi1_scm_parents),
	[30] = ARRAY_SIZE(otp_parents),
	[32] = ARRAY_SIZE(sd_cclk_rx_parents),
	[33] = ARRAY_SIZE(sd_cclk_tx_parents),
	[34] = ARRAY_SIZE(sd_core_parents),
	[35] = ARRAY_SIZE(sd_tm_parents),
};

static const char * const * const ls2010_cpu1_mux_parents[] = {
	[2] = sgeth0_125_rx_parents,
	[3] = sgeth0_125_tx_parents,
	[4] = sgeth0_rx_parents,
	[5] = sgeth0_tx_parents,
	[10] = pcie2_aux_parents,
};

static const u8 ls2010_cpu1_mux_num_parents[] = {
	[2] = ARRAY_SIZE(sgeth0_125_rx_parents),
	[3] = ARRAY_SIZE(sgeth0_125_tx_parents),
	[4] = ARRAY_SIZE(sgeth0_rx_parents),
	[5] = ARRAY_SIZE(sgeth0_tx_parents),
	[10] = ARRAY_SIZE(pcie2_aux_parents),
};

static const char * const * const ls2010_ddr_mux_parents[] = {
	[1] = ddrmc_parents,
	[2] = ddrmc_d2_parents,
	[3] = ddrmc_ref_parents,
	[4] = ddrphy_1x_in_parents,
	[5] = ddrphy_4x_in_parents,
};

static const u8 ls2010_ddr_mux_num_parents[] = {
	[1] = ARRAY_SIZE(ddrmc_parents),
	[2] = ARRAY_SIZE(ddrmc_d2_parents),
	[3] = ARRAY_SIZE(ddrmc_ref_parents),
	[4] = ARRAY_SIZE(ddrphy_1x_in_parents),
	[5] = ARRAY_SIZE(ddrphy_4x_in_parents),
};

static const char * const ls2010_periph_common_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "clk_cpll_400m",
};

static const struct ls2010_common_bus ls2010_periph_common[] = {
	{ .name = "periph_axi_clk",      .id = LS2010_CLK_PERIPH_AXI,
	  .mux_off = 0x000, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x000, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x000,
	  .parents = ls2010_periph_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_periph_common_parents), },
	{ .name = "periph_sys0_apb_clk", .id = LS2010_CLK_PERIPH_SYS0_APB,
	  .mux_off = 0x004, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x004, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x004,
	  .parents = ls2010_periph_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_periph_common_parents), },
	{ .name = "periph_sys1_apb_clk", .id = LS2010_CLK_PERIPH_SYS1_APB,
	  .mux_off = 0x008, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x008, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x008,
	  .parents = ls2010_periph_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_periph_common_parents), },
	{ .name = "periph_ahb_clk",      .id = LS2010_CLK_PERIPH_AHB,
	  .mux_off = 0x00c, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x00c, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x00c,
	  .parents = ls2010_periph_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_periph_common_parents), },
};

static const char * const * const ls2010_periph_mux_parents[] = {
	[0]  = ls2010_periph_common_parents,
	[1]  = ls2010_periph_common_parents,
	[2]  = eth0_rmii_parents,
	[3]  = eth0_rx_parents,
	[4]  = eth0_tx_parents,
	[5]  = eth1_rmii_parents,
	[6]  = eth1_rx_parents,
	[7]  = eth1_tx_parents,
	[9]  = ls2010_periph_common_parents,
	[10] = ls2010_periph_common_parents,
	[11] = usb200_ref_parents,
	[12] = usb200_utmi_parents,
	[13] = usb201_ref_parents,
	[14] = usb201_utmi_parents,
	[15] = usb300_ref_parents,
	[16] = usb300_ssphy_parents,
	[17] = usb300_suspend_parents,
	[18] = usb300_utmi_parents,
	[19] = usb301_ref_parents,
	[20] = usb301_ssphy_parents,
	[21] = usb301_suspend_parents,
	[22] = usb301_utmi_parents,
	[23] = virtual_usb0_parents,
	[24] = virtual_usb1_parents,
};

static const u8 ls2010_periph_mux_num_parents[] = {
	[0]  = ARRAY_SIZE(ls2010_periph_common_parents),
	[1]  = ARRAY_SIZE(ls2010_periph_common_parents),
	[2]  = ARRAY_SIZE(eth0_rmii_parents),
	[3]  = ARRAY_SIZE(eth0_rx_parents),
	[4]  = ARRAY_SIZE(eth0_tx_parents),
	[5]  = ARRAY_SIZE(eth1_rmii_parents),
	[6]  = ARRAY_SIZE(eth1_rx_parents),
	[7]  = ARRAY_SIZE(eth1_tx_parents),
	[9]  = ARRAY_SIZE(ls2010_periph_common_parents),
	[10] = ARRAY_SIZE(ls2010_periph_common_parents),
	[11] = ARRAY_SIZE(usb200_ref_parents),
	[12] = ARRAY_SIZE(usb200_utmi_parents),
	[13] = ARRAY_SIZE(usb201_ref_parents),
	[14] = ARRAY_SIZE(usb201_utmi_parents),
	[15] = ARRAY_SIZE(usb300_ref_parents),
	[16] = ARRAY_SIZE(usb300_ssphy_parents),
	[17] = ARRAY_SIZE(usb300_suspend_parents),
	[18] = ARRAY_SIZE(usb300_utmi_parents),
	[19] = ARRAY_SIZE(usb301_ref_parents),
	[20] = ARRAY_SIZE(usb301_ssphy_parents),
	[21] = ARRAY_SIZE(usb301_suspend_parents),
	[22] = ARRAY_SIZE(usb301_utmi_parents),
	[23] = ARRAY_SIZE(virtual_usb0_parents),
	[24] = ARRAY_SIZE(virtual_usb1_parents),
};

static const char * const ls2010_cpu1_common_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "clk_cpll_400m",
};

static const struct ls2010_common_bus ls2010_cpu1_common[] = {
	{ .name = "cpu1_sys_ahb_clk",     .id = LS2010_CLK_CPU1_AHB,
	  .mux_off = 0x000, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x000, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x000,
	  .parents = ls2010_cpu1_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_cpu1_common_parents), },
	{ .name = "cpu1_sys_apb_clk",     .id = LS2010_CLK_CPU1_APB,
	  .mux_off = 0x008, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x008, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x008,
	  .parents = ls2010_cpu1_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_cpu1_common_parents), },
};

static const char * const ls2010_ddr_apb_parents[] = {
	"clk_xtal_25m", "clk_cpll_400m", "clk_dpll_800m",
};

static const char * const ls2010_ddr_axi_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "clk_cpll_400m",
};

static const struct ls2010_common_bus ls2010_ddr_common[] = {
	{ .name = "ddr_sys_apb_clk",      .id = LS2010_CLK_DDR_APB,
	  .mux_off = 0x000, .mux_width = 5, .mux_shift = 1,
	  .div_off = 0x000, .div_width = 4, .div_shift = 6,
	  .cg_off = 0x000,
	  .parents = ls2010_ddr_apb_parents,
	  .num_parents = ARRAY_SIZE(ls2010_ddr_apb_parents), },
	{ .name = "pll_ddr_clk",          .id = LS2010_CLK_DDR_PLL,
	  .mux_off = 0x004, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x004, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x004,
	  .parents = ls2010_ddr_axi_parents,
	  .num_parents = ARRAY_SIZE(ls2010_ddr_axi_parents), },
};

static const char * const ls2010_pipe_common_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "clk_cpll_400m",
};

static const struct ls2010_common_bus ls2010_pipe_common[] = {
	{ .name = "pipe_axi_clk",         .id = LS2010_CLK_PIPE_AXI,
	  .mux_off = 0x000, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x000, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x000,
	  .parents = ls2010_pipe_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_pipe_common_parents), },
	{ .name = "pipe_apb_clk",         .id = LS2010_CLK_PIPE_APB,
	  .mux_off = 0x004, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x004, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x004,
	  .parents = ls2010_pipe_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_pipe_common_parents), },
	{ .name = "pipe_ahb_clk",         .id = LS2010_CLK_PIPE_AHB,
	  .mux_off = 0x008, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x008, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x008,
	  .parents = ls2010_pipe_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_pipe_common_parents), },
};

struct ls2010_domain_common {
	const struct ls2010_clk_domain_data *domain;
	const struct ls2010_common_bus *buses;
	unsigned int nr_buses;
};

static const struct ls2010_domain_common ls2010_all_common[] = {
	{ &ls2010_cpu1_data, ls2010_cpu1_common,
	  ARRAY_SIZE(ls2010_cpu1_common) },
	{ &ls2010_ddr_data,  ls2010_ddr_common,
	  ARRAY_SIZE(ls2010_ddr_common) },
	{ &ls2010_periph_data, ls2010_periph_common,
	  ARRAY_SIZE(ls2010_periph_common) },
	{ &ls2010_pipe_data, ls2010_pipe_common,
	  ARRAY_SIZE(ls2010_pipe_common) },
};

static const char * const * const ls2010_pipe_mux_parents[] = {
	[4]  = sgeth1_125_rx_parents,
	[5]  = sgeth1_125_tx_parents,
	[6]  = sgeth1_rx_parents,
	[7]  = sgeth1_tx_parents,
	[8]  = sgeth2_125_rx_parents,
	[9]  = sgeth2_125_tx_parents,
	[10] = sgeth2_rx_parents,
	[11] = sgeth2_tx_parents,
	[12] = emmc_cclk_rx_parents,
	[13] = emmc_cclk_tx_parents,
	[14] = emmc_core_parents,
	[15] = emmc_tm_parents,
	[16] = pcie0_aux_parents,
	[18] = pcie1_aux_parents,
	[20] = phy_lnk_parents,
	[21] = vp0_int_parents,
	[22] = vp0_out_parents,
	[23] = vp0_vdac_parents,
	[24] = vp1_int_parents,
	[25] = vp1_out_parents,
	[26] = vp1_vdac_parents,
};

static const u8 ls2010_pipe_mux_num_parents[] = {
	[4]  = ARRAY_SIZE(sgeth1_125_rx_parents),
	[5]  = ARRAY_SIZE(sgeth1_125_tx_parents),
	[6]  = ARRAY_SIZE(sgeth1_rx_parents),
	[7]  = ARRAY_SIZE(sgeth1_tx_parents),
	[8]  = ARRAY_SIZE(sgeth2_125_rx_parents),
	[9]  = ARRAY_SIZE(sgeth2_125_tx_parents),
	[10] = ARRAY_SIZE(sgeth2_rx_parents),
	[11] = ARRAY_SIZE(sgeth2_tx_parents),
	[12] = ARRAY_SIZE(emmc_cclk_rx_parents),
	[13] = ARRAY_SIZE(emmc_cclk_tx_parents),
	[14] = ARRAY_SIZE(emmc_core_parents),
	[15] = ARRAY_SIZE(emmc_tm_parents),
	[16] = ARRAY_SIZE(pcie0_aux_parents),
	[18] = ARRAY_SIZE(pcie1_aux_parents),
	[20] = ARRAY_SIZE(phy_lnk_parents),
	[21] = ARRAY_SIZE(vp0_int_parents),
	[22] = ARRAY_SIZE(vp0_out_parents),
	[23] = ARRAY_SIZE(vp0_vdac_parents),
	[24] = ARRAY_SIZE(vp1_int_parents),
	[25] = ARRAY_SIZE(vp1_out_parents),
	[26] = ARRAY_SIZE(vp1_vdac_parents),
};

static void ls2010_readback_show(struct seq_file *s,
				 const struct ls2010_clk_domain_data *domain,
				 const struct ls2010_clk_reg_map *rmap,
				 unsigned int reg_map_count,
				 void __iomem *base,
				 spinlock_t *lock)
{
	unsigned int i;

	seq_printf(s, "  %-24s %3s  %5s %5s %5s %5s\n",
		   "Clock", "ID", "Mux", "Div", "Gate", "Rst");
	for (i = 0; i < domain->nr_clks && i < reg_map_count; i++) {
		const struct ls2010_clk_info *clk = &domain->clk_info[i];
		const struct ls2010_clk_reg_map *r = &rmap[i];
		unsigned long flags;
		u32 mv = 0, dv = 0, cg = 0;

		if (clk->flags & LS2010_CLK_SKIP) {
			continue;
		}

		if (!r->mux_width && !r->div_width && !r->cg_off) {
			seq_printf(s, "  %-24s %3u    -     -     -     -\n",
				   clk->name, clk->id);
			continue;
		}

		spin_lock_irqsave(lock, flags);
		if (r->mux_width) {
			mv = (readl(base + r->mux_off) >> r->mux_shift) &
			     GENMASK(r->mux_width - 1, 0);
		}
		if (r->div_width) {
			dv = (readl(base + r->div_off) >> r->div_shift) &
			     GENMASK(r->div_width - 1, 0);
		}
		if (r->cg_off) {
			cg = readl(base + r->cg_off) & 1u;
		}
		spin_unlock_irqrestore(lock, flags);

		seq_printf(s, "  %-24s %3u  ", clk->name, clk->id);

		if (r->mux_width) {
			seq_printf(s, "0x%02x ", mv);
		} else {
			seq_puts(s, "    - ");
		}

		if (r->div_width) {
			seq_printf(s, "0x%02x ", dv);
		} else {
			seq_puts(s, "    - ");
		}

		if (r->cg_off) {
			seq_printf(s, "0x%02x ", cg);
		} else {
			seq_puts(s, "    - ");
		}

		if (r->rst_bit >= 0) {
			seq_printf(s, "  %d  ", r->rst_bit);
		} else {
			seq_puts(s, "  -  ");
		}

		seq_puts(s, "\n");
	}
}

static struct dentry *ls2010_debugfs_dir;
static struct dentry *ls2010_pll_dbgfs;
static unsigned int ls2010_dbgfs_users;

#define LS2010_PLL_CKREF		(25 * MEGA)

#define LS2010_PLL_APLL_CTL0		0x38
#define LS2010_PLL_APLL_CTL1		0x3C
#define LS2010_PLL_BPLL_CTL0		0x40
#define LS2010_PLL_BPLL_CTL1		0x44
#define LS2010_PLL_CPLL_CTL0		0x48
#define LS2010_PLL_CPLL_CTL1		0x4C
#define LS2010_PLL_DPLL_CTL0		0x50
#define LS2010_PLL_DPLL_CTL1		0x54
#define LS2010_PLL_VPLL_CTL0		0x58
#define LS2010_PLL_VPLL_CTL1		0x5C

#define LS2010_PLL_CTL0_CLKDIV1_MASK	0x7
#define LS2010_PLL_CTL0_CLKDIV1_SHIFT	1
#define LS2010_PLL_CTL0_CLKDIV2_MASK	0x7
#define LS2010_PLL_CTL0_CLKDIV2_SHIFT	4
#define LS2010_PLL_CTL0_REFDIV_MASK	0x3F
#define LS2010_PLL_CTL0_REFDIV_SHIFT	10
#define LS2010_PLL_CTL0_FBDIV_INT_MASK	0xFFF
#define LS2010_PLL_CTL0_FBDIV_INT_SHIFT	19
#define LS2010_PLL_CTL0_PD		BIT(9)
#define LS2010_PLL_CTL0_LOCK		BIT(31)
#define LS2010_PLL_LOCK_POLL_US	100
#define LS2010_PLL_LOCK_TIMEOUT_US	(10 * USEC_PER_MSEC)

#define LS2010_PLL_CTL1_FBDIV_FRA_MASK	0xFFFFFF

#define LS2010_NR_PLLS			5

struct ls2010_pll_state {
	unsigned long vco_hz;
	unsigned long clkdiv_hz;
	u32 ctl0;
	u32 ctl1;
	u32 fbdiv_int;
	u32 fbdiv_fra;
	u32 refdiv;
	u32 clkdiv1;
	u32 clkdiv2;
};

struct ls2010_pll_fields {
	u32 fbdiv_int;
	u32 fbdiv_fra;
	u32 refdiv;
	u32 clkdiv1;
	u32 clkdiv2;
};

static void ls2010_pll_decode(u32 ctl0, u32 ctl1,
			      struct ls2010_pll_fields *f)
{
	f->fbdiv_int = (ctl0 >> LS2010_PLL_CTL0_FBDIV_INT_SHIFT) &
		       LS2010_PLL_CTL0_FBDIV_INT_MASK;
	f->fbdiv_fra = ctl1 & LS2010_PLL_CTL1_FBDIV_FRA_MASK;
	f->refdiv = (ctl0 >> LS2010_PLL_CTL0_REFDIV_SHIFT) &
		    LS2010_PLL_CTL0_REFDIV_MASK;
	f->clkdiv1 = (ctl0 >> LS2010_PLL_CTL0_CLKDIV1_SHIFT) &
		     LS2010_PLL_CTL0_CLKDIV1_MASK;
	f->clkdiv2 = (ctl0 >> LS2010_PLL_CTL0_CLKDIV2_SHIFT) &
		     LS2010_PLL_CTL0_CLKDIV2_MASK;
}

static u64 ls2010_pll_vco_hz(const struct ls2010_pll_fields *f,
			     unsigned long ckref)
{
	u64 vco;

	if (!f->refdiv || !ckref) {
		return 0;
	}
	vco = 2ULL * ((u64)f->fbdiv_int * (1ULL << 24) + f->fbdiv_fra) *
	      ckref;
	return div_u64(vco, (u64)f->refdiv * (1ULL << 24));
}

static u64 ls2010_pll_clkdiv_hz(const struct ls2010_pll_fields *f,
				unsigned long ckref)
{
	u64 vco;

	if (!f->clkdiv1 || !f->clkdiv2) {
		return 0;
	}
	vco = ls2010_pll_vco_hz(f, ckref);
	return div_u64(vco, 2ULL * f->clkdiv1 * f->clkdiv2);
}

static u64 ls2010_pll_fbdiv_from_rate(unsigned long rate, u32 refdiv,
				      unsigned long ckref)
{
	u64 denom;

	if (!refdiv || !ckref) {
		return 0;
	}
	denom = 2ULL * ckref;
	return ((u64)rate * refdiv + denom / 2) / denom;
}

static const struct {
	const char *name;
	u32 ctl0_off;
	u32 ctl1_off;
} ls2010_pll_table[LS2010_NR_PLLS] = {
	{ "APLL", LS2010_PLL_APLL_CTL0, LS2010_PLL_APLL_CTL1 },
	{ "BPLL", LS2010_PLL_BPLL_CTL0, LS2010_PLL_BPLL_CTL1 },
	{ "CPLL", LS2010_PLL_CPLL_CTL0, LS2010_PLL_CPLL_CTL1 },
	{ "DPLL", LS2010_PLL_DPLL_CTL0, LS2010_PLL_DPLL_CTL1 },
	{ "VPLL", LS2010_PLL_VPLL_CTL0, LS2010_PLL_VPLL_CTL1 },
};

static int ls2010_clk_dump_show(struct seq_file *s, void *unused)
{
	struct ls2010_clk_ctrl *ctrl = s->private;
	const struct ls2010_clk_domain_data *domain = ctrl->domain;
	int i;

	seq_printf(s, "LS2010 %s clock domain (%u cells)\n",
		   domain->name, domain->nr_clks);

	seq_puts(s, "\nP1 fixed-rate clocks:\n");
	for (i = 0; i < domain->nr_clks; i++) {
		const struct ls2010_clk_info *clk = &domain->clk_info[i];

		if (clk->flags & LS2010_CLK_SKIP) {
			seq_printf(s, "  %3u  %-32s <not registered>\n",
				   clk->id, clk->name);
			continue;
		}
		if (clk->gate_reg_offset) {
			seq_printf(s, "%3u  %-32s gate @%#x[%u]\n",
				   clk->id, clk->name,
				   clk->gate_reg_offset, clk->gate_bit_idx);
		} else {
			seq_printf(s, "%3u  %-32s %lu\n",
				   clk->id, clk->name, clk->fixed_rate);
		}
	}

	if (ctrl->reg_map && ctrl->base) {
		seq_puts(s, "\nP2 register readback:\n");
		ls2010_readback_show(s, domain, ctrl->reg_map,
				     ctrl->reg_map_count, ctrl->base,
				     ctrl->lock);
	}

	return 0;
}

static int ls2010_clk_dump_open(struct inode *inode, struct file *file)
{
	return single_open(file, ls2010_clk_dump_show, inode->i_private);
}

static const struct file_operations ls2010_clk_dump_fops = {
	.open = ls2010_clk_dump_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static void ls2010_pll_read_one(unsigned int idx,
				struct ls2010_pll_state *st,
				void __iomem *base,
				spinlock_t *lock)
{
	struct ls2010_pll_fields f;
	unsigned long flags;

	spin_lock_irqsave(lock, flags);
	st->ctl0 = readl(base + ls2010_pll_table[idx].ctl0_off);
	st->ctl1 = readl(base + ls2010_pll_table[idx].ctl1_off);
	spin_unlock_irqrestore(lock, flags);

	ls2010_pll_decode(st->ctl0, st->ctl1, &f);
	st->fbdiv_int = f.fbdiv_int;
	st->fbdiv_fra = f.fbdiv_fra;
	st->refdiv = f.refdiv;
	st->clkdiv1 = f.clkdiv1;
	st->clkdiv2 = f.clkdiv2;

	if (!(st->ctl0 & LS2010_PLL_CTL0_LOCK) ||
	    (st->ctl0 & LS2010_PLL_CTL0_PD)) {
		st->fbdiv_int = 0;
		st->fbdiv_fra = 0;
		st->refdiv = 0;
		st->clkdiv1 = 0;
		st->clkdiv2 = 0;
		st->vco_hz = 0;
		st->clkdiv_hz = 0;
		return;
	}

	if (!f.refdiv || !f.clkdiv1 || !f.clkdiv2) {
		st->vco_hz = 0;
		st->clkdiv_hz = 0;
		return;
	}
	st->vco_hz = ls2010_pll_vco_hz(&f, LS2010_PLL_CKREF);
	st->clkdiv_hz = ls2010_pll_clkdiv_hz(&f, LS2010_PLL_CKREF);
}

static int ls2010_pll_debugfs_show(struct seq_file *s, void *unused)
{
	struct ls2010_clk_ctrl *ctrl = s->private;
	struct ls2010_pll_state st;
	unsigned int i;

	if (!ctrl->top_dig_base) {
		seq_puts(s, "PLL registers not mapped\n");
		return 0;
	}

	seq_printf(s, "%-5s %s %10s %10s %7s %8s %8s %12s %12s\n",
		   "PLL", "Lock", "fbdiv_int", "fbdiv_fra", "refdiv",
		   "clkdiv1", "clkdiv2", "VCO(Hz)", "CLKDIV(Hz)");

	for (i = 0; i < LS2010_NR_PLLS; i++) {
		ls2010_pll_read_one(i, &st, ctrl->top_dig_base,
				    ctrl->lock);

		seq_printf(s, "%-5s %u    %10u %10u %7u %8u %8u %12lu %12lu\n",
			   ls2010_pll_table[i].name,
			   !!(st.ctl0 & LS2010_PLL_CTL0_LOCK),
			   st.fbdiv_int, st.fbdiv_fra, st.refdiv,
			   st.clkdiv1, st.clkdiv2,
			   st.vco_hz, st.clkdiv_hz);
	}

	return 0;
}

static int ls2010_pll_debugfs_open(struct inode *inode, struct file *file)
{
	return single_open(file, ls2010_pll_debugfs_show, inode->i_private);
}

static const struct file_operations ls2010_pll_debugfs_fops = {
	.open = ls2010_pll_debugfs_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static const struct ls2010_pll_output {
	const char *name;
	unsigned int div;
} ls2010_bpll_outputs[] = {
	{ "clk_bpll_1000m", 4   },
	{ "clk_bpll_500m",  8   },
	{ "clk_bpll_333m",  12  },
	{ "clk_bpll_250m",  16  },
	{ "clk_bpll_200m",  20  },
	{ "clk_bpll_166m",  24  },
	{ "clk_bpll_125m",  32  },
	{ "clk_bpll_100m",  40  },
	{ "clk_bpll_66m",   60  },
	{ "clk_bpll_50m",   80  },
	{ "clk_bpll_40m",   100 },
	{ "clk_bpll_20m",   200 },
};

static const struct ls2010_pll_rate_output {
	const char *name;
	unsigned long rate;
} ls2010_apll_outputs[] = {
	{ "clk_apll_800m",  800 * HZ_PER_MHZ },
};

static const struct ls2010_pll_rate_output ls2010_cpll_outputs[] = {
	{ "clk_cpll_1200m", 1200 * HZ_PER_MHZ },
	{ "clk_cpll_600m",  600 * HZ_PER_MHZ },
	{ "clk_cpll_500m",  500 * HZ_PER_MHZ },
	{ "clk_cpll_400m",  400 * HZ_PER_MHZ },
	{ "clk_cpll_300m",  300 * HZ_PER_MHZ },
	{ "clk_cpll_250m",  250 * HZ_PER_MHZ },
	{ "clk_cpll_200m",  200 * HZ_PER_MHZ },
	{ "clk_cpll_150m",  150 * HZ_PER_MHZ },
	{ "clk_cpll_120m",  120 * HZ_PER_MHZ },
	{ "clk_cpll_100m",  100 * HZ_PER_MHZ },
	{ "clk_cpll_80m",   80 * HZ_PER_MHZ },
	{ "clk_cpll_60m",   60 * HZ_PER_MHZ },

	{ "clk_cpll_48m",   48 * HZ_PER_MHZ },
	{ "clk_cpll_40m",   40 * HZ_PER_MHZ },
	{ "clk_cpll_30m",   30 * HZ_PER_MHZ },
	{ "clk_cpll_32k",   LS2010_CLK_32K },
	{ "clk_cpll_24m",   24 * HZ_PER_MHZ },
};

static const struct ls2010_pll_rate_output ls2010_dpll_outputs[] = {
	{ "clk_dpll_800m",  800 * HZ_PER_MHZ },
	{ "clk_dpll_666m",  667 * HZ_PER_MHZ },
	{ "clk_dpll_600m",  600 * HZ_PER_MHZ },
	{ "clk_dpll_400m",  400 * HZ_PER_MHZ },
	{ "clk_dpll_300m",  300 * HZ_PER_MHZ },
	{ "clk_dpll_200m",  200 * HZ_PER_MHZ },
	{ "clk_dpll_150m",  150 * HZ_PER_MHZ },
	{ "clk_dpll_120m",  120 * HZ_PER_MHZ },
	{ "clk_dpll_100m",  100 * HZ_PER_MHZ },
	{ "clk_dpll_80m",   80 * HZ_PER_MHZ },
	{ "clk_dpll_60m",   60 * HZ_PER_MHZ },
	{ "clk_dpll_40m",   40 * HZ_PER_MHZ },
	{ "clk_dpll_32k",   LS2010_CLK_32K },
	{ "clk_dpll_24m",   24 * HZ_PER_MHZ },
};

static const struct ls2010_pll_rate_output ls2010_vpll_outputs[] = {
	{ "clk_vpll_div0", 1000 * HZ_PER_MHZ },
};

static const struct {
	const char *vco_name;
	const struct ls2010_pll_rate_output *outputs;
	unsigned int pll_idx;
	unsigned int nr_outputs;
} ls2010_pll_rate_map[] = {
	{ "apll_vco", ls2010_apll_outputs, 0, ARRAY_SIZE(ls2010_apll_outputs) },
	{ "cpll_vco", ls2010_cpll_outputs, 2, ARRAY_SIZE(ls2010_cpll_outputs) },
	{ "dpll_vco", ls2010_dpll_outputs, 3, ARRAY_SIZE(ls2010_dpll_outputs) },
	{ "vpll_vco", ls2010_vpll_outputs, 4, ARRAY_SIZE(ls2010_vpll_outputs) },
};

struct ls2010_pll_hw {
	struct clk_hw hw;
	void __iomem *base;
	unsigned long ckref;
	spinlock_t *lock;
	u16 ctl0_off;
	u16 ctl1_off;
};

#define to_ls2010_pll_hw(_hw) \
	container_of(_hw, struct ls2010_pll_hw, hw)

static unsigned long ls2010_pll_calc_rate(u32 ctl0, u32 ctl1,
					  unsigned long ckref)
{
	struct ls2010_pll_fields f;

	if (ctl0 & LS2010_PLL_CTL0_PD) {
		return 0;
	}
	ls2010_pll_decode(ctl0, ctl1, &f);
	return ls2010_pll_vco_hz(&f, ckref);
}

static unsigned long ls2010_pll_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct ls2010_pll_hw *pll = to_ls2010_pll_hw(hw);
	unsigned long flags;
	u32 ctl0, ctl1;

	spin_lock_irqsave(pll->lock, flags);
	ctl0 = readl(pll->base + pll->ctl0_off);
	ctl1 = readl(pll->base + pll->ctl1_off);
	spin_unlock_irqrestore(pll->lock, flags);

	return ls2010_pll_calc_rate(ctl0, ctl1, pll->ckref);
}

static long ls2010_pll_round_rate(struct clk_hw *hw, unsigned long rate,
				  unsigned long *parent_rate)
{
	struct ls2010_pll_hw *pll = to_ls2010_pll_hw(hw);
	struct ls2010_pll_fields f;
	unsigned long ckref = parent_rate && *parent_rate ?
			      *parent_rate : pll->ckref;
	unsigned long flags;
	u32 ctl0, ctl1;
	u64 fbdiv;

	spin_lock_irqsave(pll->lock, flags);
	ctl0 = readl(pll->base + pll->ctl0_off);
	ctl1 = readl(pll->base + pll->ctl1_off);
	spin_unlock_irqrestore(pll->lock, flags);
	ls2010_pll_decode(ctl0, ctl1, &f);

	if (!f.refdiv || !f.clkdiv1 || !f.clkdiv2) {
		return -EINVAL;
	}
	fbdiv = ls2010_pll_fbdiv_from_rate(rate, f.refdiv, ckref);
	if (!fbdiv) {
		fbdiv = 1;
	}
	if (fbdiv > LS2010_PLL_CTL0_FBDIV_INT_MASK) {
		fbdiv = LS2010_PLL_CTL0_FBDIV_INT_MASK;
	}

	return (long)div_u64(2ULL * fbdiv * ckref, f.refdiv);
}

static int ls2010_pll_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent_rate)
{
	struct ls2010_pll_hw *pll = to_ls2010_pll_hw(hw);
	struct ls2010_pll_fields f;
	unsigned long flags;
	unsigned long ckref = parent_rate ? parent_rate : pll->ckref;
	ktime_t timeout;
	u32 ctl0, ctl1;
	u32 fbdiv_int;
	u64 fbdiv;

	spin_lock_irqsave(pll->lock, flags);
	ctl0 = readl(pll->base + pll->ctl0_off);
	ctl1 = readl(pll->base + pll->ctl1_off);
	ls2010_pll_decode(ctl0, ctl1, &f);

	if (!f.refdiv || !f.clkdiv1 || !f.clkdiv2) {
		spin_unlock_irqrestore(pll->lock, flags);
		return -EINVAL;
	}
	fbdiv = ls2010_pll_fbdiv_from_rate(rate, f.refdiv, ckref);
	if (!fbdiv || fbdiv > LS2010_PLL_CTL0_FBDIV_INT_MASK) {
		spin_unlock_irqrestore(pll->lock, flags);
		return -EINVAL;
	}
	fbdiv_int = (u32)fbdiv;

	ctl0 &= ~(LS2010_PLL_CTL0_FBDIV_INT_MASK <<
		  LS2010_PLL_CTL0_FBDIV_INT_SHIFT);
	ctl0 |= (fbdiv_int & LS2010_PLL_CTL0_FBDIV_INT_MASK) <<
		LS2010_PLL_CTL0_FBDIV_INT_SHIFT;
	ctl1 &= ~LS2010_PLL_CTL1_FBDIV_FRA_MASK;
	writel(ctl0, pll->base + pll->ctl0_off);
	writel(ctl1, pll->base + pll->ctl1_off);
	spin_unlock_irqrestore(pll->lock, flags);

	timeout = ktime_add_us(ktime_get(), LS2010_PLL_LOCK_TIMEOUT_US);
	for (;;) {
		spin_lock_irqsave(pll->lock, flags);
		ctl0 = readl(pll->base + pll->ctl0_off);
		spin_unlock_irqrestore(pll->lock, flags);
		if (ctl0 & LS2010_PLL_CTL0_LOCK) {
			return 0;
		}
		if (ktime_compare(ktime_get(), timeout) > 0) {
			return -ETIMEDOUT;
		}
		usleep_range(LS2010_PLL_LOCK_POLL_US,
			     LS2010_PLL_LOCK_POLL_US * 2);
	}
}

static const struct clk_ops ls2010_pll_ops = {
	.recalc_rate = ls2010_pll_recalc_rate,
	.round_rate = ls2010_pll_round_rate,
	.set_rate = ls2010_pll_set_rate,
};

static struct device *ls2010_cpu0_provider;

static void ls2010_store_aux_hw(struct clk_hw **hws,
				const struct ls2010_clk_domain_data *domain,
				unsigned int id, struct clk_hw *hw)
{
	if (domain == &ls2010_cpu1_data) {
		switch (id) {
		case LS2010_CLK_CPU1_SGETH0_125_RX:
			hws[LS2010_CLK_CPU1_SGETH0_125_RX_MUX] = hw;
			break;
		case LS2010_CLK_CPU1_SGETH0_125_TX:
			hws[LS2010_CLK_CPU1_SGETH0_125_TX_MUX] = hw;
			break;
		case LS2010_CLK_CPU1_SGETH0_RX:
			hws[LS2010_CLK_CPU1_SGETH0_RX_MUX] = hw;
			break;
		case LS2010_CLK_CPU1_SGETH0_TX:
			hws[LS2010_CLK_CPU1_SGETH0_TX_MUX] = hw;
			break;
		}
	} else if (domain == &ls2010_periph_data) {
		if (id == LS2010_CLK_PERIPH_ETH0_TX) {
			hws[LS2010_CLK_PERIPH_ETH0_TX_MUX] = hw;
		}
	} else if (domain == &ls2010_pipe_data) {
		switch (id) {
		case LS2010_CLK_PIPE_EMMC_CCLK_RX:
			hws[LS2010_CLK_PIPE_EMMC_RX_MUX] = hw;
			break;
		case LS2010_CLK_PIPE_EMMC_CCLK_TX:
			hws[LS2010_CLK_PIPE_EMMC_TX_MUX] = hw;
			break;
		case LS2010_CLK_PIPE_EMMC_CORE:
			hws[LS2010_CLK_PIPE_EMMC_CORE_MUX] = hw;
			break;
		case LS2010_CLK_PIPE_EMMC_TM:
			hws[LS2010_CLK_PIPE_EMMC_TM_MUX] = hw;
			break;
		}
	}
}

static int ls2010_register_pll_outputs(struct device *dev,
				       struct clk_hw **hws,
				       void __iomem *top_dig_base,
				       spinlock_t *lock)
{
	static const char * const vco_names[] = {
		"apll_vco", "bpll_vco", "cpll_vco", "dpll_vco", "vpll_vco",
	};
	unsigned int i;
	int ret;

	if (!top_dig_base) {
		return 0;
	}

	for (i = 0; i < LS2010_NR_PLLS; i++) {
		struct ls2010_pll_hw *pll;

		pll = devm_kzalloc(dev, sizeof(*pll), GFP_KERNEL);
		if (!pll) {
			return -ENOMEM;
		}

		pll->base = top_dig_base;
		pll->ctl0_off = ls2010_pll_table[i].ctl0_off;
		pll->ctl1_off = ls2010_pll_table[i].ctl1_off;
		pll->ckref = LS2010_PLL_CKREF;
		pll->lock = lock;
		pll->hw.init = CLK_HW_INIT(vco_names[i], "clk_xtal_25m",
					   &ls2010_pll_ops, 0);

		ret = devm_clk_hw_register(dev, &pll->hw);
		if (ret) {
			dev_err(dev, "failed to register %s: %d\n",
				vco_names[i], ret);
			return ret;
		}
	}

	for (i = 0; i < ARRAY_SIZE(ls2010_bpll_outputs); i++) {
		struct clk_hw *hw;

		hw = devm_clk_hw_register_fixed_factor(dev,
						       ls2010_bpll_outputs[i].name,
						       "bpll_vco", 0, 1,
						       ls2010_bpll_outputs[i].div);
		if (IS_ERR(hw)) {
			dev_err(dev, "failed to register %s: %ld\n",
				ls2010_bpll_outputs[i].name, PTR_ERR(hw));
			return PTR_ERR(hw);
		}
		if (!strcmp(ls2010_bpll_outputs[i].name, "clk_bpll_125m")) {
			hws[LS2010_CLK_CPU0_BPLL_125M] = hw;
		}
	}

	for (i = 0; i < ARRAY_SIZE(ls2010_pll_rate_map); i++) {
		const char *vco_name = ls2010_pll_rate_map[i].vco_name;
		unsigned int j;

		for (j = 0; j < ls2010_pll_rate_map[i].nr_outputs; j++) {
			const struct ls2010_pll_rate_output *output;
			struct clk_hw *hw;

			output = &ls2010_pll_rate_map[i].outputs[j];
			hw = devm_clk_hw_register_fixed_rate(dev,
							     output->name,
							     vco_name, 0,
							     output->rate);
			if (IS_ERR(hw)) {
				dev_err(dev, "failed to register %s: %ld\n",
					output->name, PTR_ERR(hw));
				return PTR_ERR(hw);
			}
			if (!strcmp(output->name, "clk_cpll_200m")) {
				hws[LS2010_CLK_CPU0_CPLL_200M] = hw;
			}
		}
	}
	return 0;
}

static void __iomem *ls2010_map_phandle(struct device *dev, const char *prop)
{
	struct device_node *np;
	struct resource res;
	int ret;

	np = of_parse_phandle(dev->of_node, prop, 0);
	if (!np) {
		return ERR_PTR(-ENODEV);
	}
	ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (ret) {
		return ERR_PTR(ret);
	}

	return linkedsemi_sysc_map_resource(dev, &res);
}

static void ls2010_periph_eth0_rx_clk_init(struct ls2010_clk_ctrl *ctrl)
{
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(ctrl->lock, flags);
	val = readl(ctrl->base + LS2010_PERIPH_ETH0_RX_SW);
	val &= ~LS2010_PERIPH_ETH0_RX_FIELD_MASK;
	val |= LS2010_PERIPH_ETH0_RX_SRC_PAD;
	writel(val, ctrl->base + LS2010_PERIPH_ETH0_RX_SW);
	val = readl(ctrl->base + LS2010_PERIPH_ETH0_RX_DIV);
	val &= ~LS2010_PERIPH_ETH0_RX_FIELD_MASK;
	writel(val, ctrl->base + LS2010_PERIPH_ETH0_RX_DIV);
	spin_unlock_irqrestore(ctrl->lock, flags);
}

static int ls2010_register_fixed_parent(struct device *dev, const char *name,
					unsigned long rate)
{
	struct clk_hw *hw;

	hw = devm_clk_hw_register_fixed_rate(dev, name, NULL, 0, rate);
	if (IS_ERR(hw)) {
		dev_err(dev, "failed to register %s: %ld\n", name, PTR_ERR(hw));
		return PTR_ERR(hw);
	}
	return 0;
}

static int ls2010_domain_probe(struct platform_device *pdev)
{
	const struct ls2010_clk_domain_data *domain;
	const char * const * const *mux_parents = NULL;
	const u8 *mux_num_parents = NULL;
	struct clk_hw_onecell_data *clk_hw_data;
	struct ls2010_clk_ctrl *ctrl;
	struct device *dev = &pdev->dev;
	struct clk_hw *pad_hw, *fixed_hw;
	const char *sys_prop;
	unsigned long rate;
	unsigned int d, b, num_cells = 0;
	struct clk_hw **hws;
	int i, ret, err;

	ctrl = devm_kzalloc(dev, sizeof(*ctrl), GFP_KERNEL);
	if (!ctrl) {
		return -ENOMEM;
	}
	ctrl->lock = linkedsemi_sysc_lock();
	platform_set_drvdata(pdev, ctrl);

	domain = device_get_match_data(dev);
	if (!domain) {
		return -ENODEV;
	}
	ctrl->domain = domain;

	if (domain != &ls2010_cpu0_data &&
	    !ls2010_cpu0_provider) {
		return -EPROBE_DEFER;
	}

	if (domain == &ls2010_cpu0_data) {
		ctrl->reg_map = ls2010_cpu0_reg_map;
		ctrl->reg_map_count = ARRAY_SIZE(ls2010_cpu0_reg_map);
	} else if (domain == &ls2010_cpu1_data) {
		ctrl->reg_map = ls2010_cpu1_reg_map;
		ctrl->reg_map_count = ARRAY_SIZE(ls2010_cpu1_reg_map);
	} else if (domain == &ls2010_ddr_data) {
		ctrl->reg_map = ls2010_ddr_reg_map;
		ctrl->reg_map_count = ARRAY_SIZE(ls2010_ddr_reg_map);
	} else if (domain == &ls2010_periph_data) {
		ctrl->reg_map = ls2010_periph_reg_map;
		ctrl->reg_map_count = ARRAY_SIZE(ls2010_periph_reg_map);
	} else if (domain == &ls2010_pipe_data) {
		ctrl->reg_map = ls2010_pipe_reg_map;
		ctrl->reg_map_count = ARRAY_SIZE(ls2010_pipe_reg_map);
	}

	if (domain == &ls2010_cpu0_data) {
		mux_parents = ls2010_cpu0_mux_parents;
		mux_num_parents = ls2010_cpu0_mux_num_parents;
	} else if (domain == &ls2010_cpu1_data) {
		mux_parents = ls2010_cpu1_mux_parents;
		mux_num_parents = ls2010_cpu1_mux_num_parents;
	} else if (domain == &ls2010_ddr_data) {
		mux_parents = ls2010_ddr_mux_parents;
		mux_num_parents = ls2010_ddr_mux_num_parents;
	} else if (domain == &ls2010_periph_data) {
		mux_parents = ls2010_periph_mux_parents;
		mux_num_parents = ls2010_periph_mux_num_parents;
	} else if (domain == &ls2010_pipe_data) {
		mux_parents = ls2010_pipe_mux_parents;
		mux_num_parents = ls2010_pipe_mux_num_parents;
	}

	if (domain == &ls2010_cpu0_data) {
		sys_prop = "linkedsemi,cpu0-sys";
	} else if (domain == &ls2010_cpu1_data) {
		sys_prop = "linkedsemi,cpu1-sys";
	} else if (domain == &ls2010_ddr_data) {
		sys_prop = "linkedsemi,ddr-sys";
	} else if (domain == &ls2010_periph_data) {
		sys_prop = "linkedsemi,periph-sys";
	} else {
		sys_prop = "linkedsemi,pipe-sys";
	}
	ctrl->base = ls2010_map_phandle(dev, sys_prop);
	if (IS_ERR(ctrl->base)) {
		return PTR_ERR(ctrl->base);
	}

	if (domain->own_reg1_off) {
		ctrl->subgate_base = ctrl->base + domain->own_reg1_off;
	} else {
		ctrl->subgate_base = ctrl->base;
	}

	for (i = 0; i < domain->nr_clks; i++) {
		if (domain->clk_info[i].id + 1 > num_cells) {
			num_cells = domain->clk_info[i].id + 1;
		}
	}

	if (domain == &ls2010_cpu0_data) {
		num_cells = max_t(unsigned int, num_cells, LS2010_CLK_CPU0_BPLL_125M + 1);
	} else if (domain == &ls2010_cpu1_data) {
		num_cells = max_t(unsigned int, num_cells, LS2010_CLK_CPU1_SGETH0_RX_REF + 1);
	} else if (domain == &ls2010_periph_data) {
		num_cells = max_t(unsigned int, num_cells, LS2010_CLK_PERIPH_ETH0_TX_MUX + 1);
	} else if (domain == &ls2010_pipe_data) {
		num_cells = max_t(unsigned int, num_cells, LS2010_CLK_PIPE_EMMC_PAD + 1);
	}

	clk_hw_data = devm_kzalloc(dev,
				   struct_size(clk_hw_data, hws, num_cells),
				   GFP_KERNEL);
	if (!clk_hw_data) {
		return -ENOMEM;
	}
	clk_hw_data->num = num_cells;
	hws = clk_hw_data->hws;

	if (domain == &ls2010_pipe_data) {
		pad_hw = devm_clk_hw_register_fixed_rate(dev,
							 "pad_emmc_sd_clk_i",
							 NULL, 0,
							 25 * HZ_PER_MHZ);
		if (IS_ERR(pad_hw)) {
			return PTR_ERR(pad_hw);
		}
		hws[LS2010_CLK_PIPE_EMMC_PAD] = pad_hw;
	}

	if (domain == &ls2010_cpu0_data) {
		fixed_hw = devm_clk_hw_register_fixed_rate(dev, "clk_ate_50m",
							   NULL, 0,
							   50 * HZ_PER_MHZ);
		if (IS_ERR(fixed_hw)) {
			return PTR_ERR(fixed_hw);
		}
	}
	if (domain == &ls2010_cpu1_data) {
		fixed_hw = devm_clk_hw_register_fixed_rate(dev, "sgeth0_pipe_clk",
							   NULL, 0,
							   125 * HZ_PER_MHZ);
		if (IS_ERR(fixed_hw)) {
			return PTR_ERR(fixed_hw);
		}
		hws[LS2010_CLK_CPU1_SGETH0_PIPE] = fixed_hw;

		fixed_hw = devm_clk_hw_register_fixed_rate(dev, "sgeth0_rx_clk",
							   NULL, 0,
							   125 * HZ_PER_MHZ);
		if (IS_ERR(fixed_hw)) {
			return PTR_ERR(fixed_hw);
		}
		hws[LS2010_CLK_CPU1_SGETH0_RX_REF] = fixed_hw;
	}

	if (domain == &ls2010_cpu0_data) {
		ret = ls2010_register_fixed_parent(dev, "pad_lpc0_clk_int_i", 0);
		if (ret) {
			return ret;
		}
		ret = ls2010_register_fixed_parent(dev, "pad_lpc1_clk_int_i", 0);
		if (ret) {
			return ret;
		}
		ret = ls2010_register_fixed_parent(dev, "pad_sd_clk_i", 0);
		if (ret) {
			return ret;
		}
	}

	if (domain == &ls2010_periph_data) {
		ret = ls2010_register_fixed_parent(dev, "pad_eth0_rmii_rclki_i",
						   125 * HZ_PER_MHZ);
		if (ret) {
			return ret;
		}
		ret = ls2010_register_fixed_parent(dev, "pad_eth1_rmii_rclki_i",
						   125 * HZ_PER_MHZ);
		if (ret) {
			return ret;
		}
		ret = ls2010_register_fixed_parent(dev, "usb0_utmi_clk", 0);
		if (ret) {
			return ret;
		}
		ret = ls2010_register_fixed_parent(dev, "usb1_utmi_clk", 0);
		if (ret) {
			return ret;
		}
		ret = ls2010_register_fixed_parent(dev, "usb2_utmi_clk", 0);
		if (ret) {
			return ret;
		}
		ret = ls2010_register_fixed_parent(dev, "usb300_ssphy_pclk", 0);
		if (ret) {
			return ret;
		}
		ret = ls2010_register_fixed_parent(dev, "usb301_ssphy_pclk", 0);
		if (ret) {
			return ret;
		}
	}

	if (domain == &ls2010_cpu1_data) {
		ret = ls2010_register_fixed_parent(dev, "phy_pcie2_pclk", 0);
		if (ret) {
			return ret;
		}
	}

	if (domain == &ls2010_pipe_data) {
		ret = ls2010_register_fixed_parent(dev, "phy_pcie0_pclk", 0);
		if (ret) {
			return ret;
		}
		ret = ls2010_register_fixed_parent(dev, "phy_pcie1_pclk", 0);
		if (ret) {
			return ret;
		}
		ret = ls2010_register_fixed_parent(dev, "phy_lnk_clk", 0);
		if (ret) {
			return ret;
		}
		ret = ls2010_register_fixed_parent(dev, "sgeth1_pipe_clk",
						   125 * HZ_PER_MHZ);
		if (ret) {
			return ret;
		}
		ret = ls2010_register_fixed_parent(dev, "sgeth1_rx_clk",
						   125 * HZ_PER_MHZ);
		if (ret) {
			return ret;
		}
		ret = ls2010_register_fixed_parent(dev, "sgeth2_pipe_clk",
						   125 * HZ_PER_MHZ);
		if (ret) {
			return ret;
		}
		ret = ls2010_register_fixed_parent(dev, "sgeth2_rx_clk",
						   125 * HZ_PER_MHZ);
		if (ret) {
			return ret;
		}
	}

	if (ls2010_is_fpga_platform()) {
		dev_dbg(dev, "FPGA platform: skipping common-bus mux/div/gate, using fixed rates\n");
		goto skip_common_bus;
	}

	if (domain == &ls2010_cpu0_data) {
		dev_dbg(dev, "cpu0: skipping common-bus mux/div/gate, using fixed rates\n");
		goto skip_common_bus;
	}

	for (d = 0; d < ARRAY_SIZE(ls2010_all_common); d++) {
		const struct ls2010_domain_common *dc =
			&ls2010_all_common[d];

		if (domain != dc->domain) {
			continue;
		}

		for (b = 0; b < dc->nr_buses; b++) {
			const struct ls2010_common_bus *bus = &dc->buses[b];
			struct ls2010_clk_reg_map br;
			struct clk_hw *cur_hw = NULL;
			char mux_name[64], div_name[64];

			br = (struct ls2010_clk_reg_map){
				.mux_off   = bus->mux_off,
				.mux_width = bus->mux_width,
				.mux_shift = bus->mux_shift,
				.div_off   = bus->div_off,
				.div_width = bus->div_width,
				.div_shift = bus->div_shift,
				.cg_off    = bus->cg_off,
				.base      = ctrl->subgate_base,
			};

			snprintf(mux_name, sizeof(mux_name),
				 "%s_mux", bus->name);
			ret = ls2010_mux_register(dev, mux_name, &br, ctrl,
						  bus->parents,
						  bus->num_parents,
						  &cur_hw);
			if (ret) {
				return ret;
			}

			snprintf(div_name, sizeof(div_name),
				 "%s_div", bus->name);
			ret = ls2010_div_register(dev, div_name, mux_name,
						  &br, ctrl, &cur_hw);
			if (ret) {
				return ret;
			}

			ret = ls2010_gate_register(dev, bus->name, div_name,
						   &br, ctrl, &cur_hw, true);
			if (ret) {
				return ret;
			}

			hws[bus->id] = cur_hw;
		}
		break;
	}

	if (domain == &ls2010_periph_data) {
		ls2010_periph_eth0_rx_clk_init(ctrl);
	}

skip_common_bus:
	for (i = 0; i < domain->nr_clks; i++) {
		const struct ls2010_clk_info *clk = &domain->clk_info[i];

		if (clk->id >= clk_hw_data->num) {
			dev_err(dev, "clk id %u invalid for %s\n",
				clk->id, clk->name);
			return -EINVAL;
		}
		if (hws[clk->id]) {
			continue;
		}
		if (clk->flags & LS2010_CLK_SKIP) {
			continue;
		}

		if (ctrl->reg_map && i >= ctrl->reg_map_count &&
		    !(clk->flags & LS2010_CLK_SUBGATE) &&
		    !clk->gate_reg_offset) {
			dev_err(dev, "clk %u (%s) exceeds reg map count\n",
				clk->id, clk->name);
			return -EINVAL;
		}

		if (clk->flags & LS2010_CLK_SUBGATE) {
			unsigned long subgate_flags = CLK_IGNORE_UNUSED;

			if (clk->flags & LS2010_CLK_CRITICAL) {
				subgate_flags |= CLK_IS_CRITICAL;
			}

			ret = ls2010_gate_register_addr(dev, clk->name,
							clk->parent_name,
							ctrl->subgate_base,
							clk->gate_reg_offset,
							clk->gate_bit_idx,
							subgate_flags, false,
							ctrl->lock,
							&hws[clk->id]);
			if (ret) {
				return ret;
			}
			continue;
		}

		if (clk->gate_reg_offset) {
			hws[clk->id] =
				devm_clk_hw_register_gate(dev, clk->name,
							  clk->parent_name, 0,
							  ctrl->base +
							  clk->gate_reg_offset,
							  clk->gate_bit_idx, 0,
							  ctrl->lock);
			if (IS_ERR(hws[clk->id])) {
				return PTR_ERR(hws[clk->id]);
			}
			continue;
		}

		if (ctrl->reg_map && i < ctrl->reg_map_count &&
		    ctrl->reg_map[i].mux_width) {
			bool has_div = ctrl->reg_map[i].div_width;
			bool has_gate = ctrl->reg_map[i].cg_off;
			bool need_suffix = has_div || has_gate;
			char mux_name[64];
			const char *mname;
			const char *mux_parent = NULL;
			struct clk_hw *cur_hw;

			if (need_suffix) {
				snprintf(mux_name, sizeof(mux_name), "%s_mux",
					 clk->name);
				mname = mux_name;
			} else {
				mname = clk->name;
			}

			ret = ls2010_mux_register(dev, mname,
						  &ctrl->reg_map[i], ctrl,
						  mux_parents[i],
						  mux_num_parents[i],
						  &cur_hw);
			if (ret) {
				return ret;
			}
			ls2010_store_aux_hw(hws, domain, clk->id, cur_hw);
			mux_parent = mname;

			if (has_div) {
				char div_name[64];

				snprintf(div_name, sizeof(div_name), "%s_div",
					 clk->name);
				ret = ls2010_div_register(dev, div_name,
							  mux_parent,
							  &ctrl->reg_map[i],
							  ctrl, &cur_hw);
				if (ret) {
					return ret;
				}
				mux_parent = div_name;
			}

			if (has_gate) {
				struct clk_hw *gate_hw;

				ret = ls2010_gate_register(dev, clk->name,
							   mux_parent,
							   &ctrl->reg_map[i],
							   ctrl, &gate_hw,
							   false);
				if (ret) {
					return ret;
				}
				hws[clk->id] = gate_hw;
			} else {
				hws[clk->id] = cur_hw;
			}
		} else if (ctrl->reg_map && i < ctrl->reg_map_count &&
			   ctrl->reg_map[i].div_width) {
			char div_name[64];
			const char *dname;
			const char *div_parent = ctrl->reg_map[i].parent_name;

			if (ctrl->reg_map[i].cg_off) {
				snprintf(div_name, sizeof(div_name), "%s_div",
					 clk->name);
				dname = div_name;
			} else {
				dname = clk->name;
			}
			ret = ls2010_div_register(dev, dname, div_parent,
						  &ctrl->reg_map[i],
						  ctrl, &hws[clk->id]);
			if (ret) {
				return ret;
			}

			if (ctrl->reg_map[i].cg_off) {
				struct clk_hw *gate_hw;

				ret = ls2010_gate_register(dev, clk->name,
							   div_name,
							   &ctrl->reg_map[i],
							   ctrl, &gate_hw,
							   false);
				if (ret) {
					return ret;
				}
				hws[clk->id] = gate_hw;
			}
		} else if (ctrl->reg_map && i < ctrl->reg_map_count &&
			   ctrl->reg_map[i].cg_off) {
			ret = ls2010_gate_register(dev, clk->name,
						   ctrl->reg_map[i].parent_name,
						   &ctrl->reg_map[i],
						   ctrl, &hws[clk->id],
						   false);
			if (ret) {
				return ret;
			}
		} else {
			rate = clk->fixed_rate;

			if (domain == &ls2010_periph_data &&
			    clk->id == LS2010_CLK_PERIPH_SYS0_APB &&
			    ls2010_is_fpga_platform()) {
				rate = LS2010_CLK_PERIPH_SYS0_APB_FPGA_RATE;
			}

			hws[clk->id] =
				devm_clk_hw_register_fixed_rate(dev, clk->name,
								NULL, 0, rate);
			if (IS_ERR(hws[clk->id])) {
				return PTR_ERR(hws[clk->id]);
			}
		}
	}

	if (domain == &ls2010_cpu0_data) {
		ctrl->top_dig_base = ls2010_map_phandle(dev, "linkedsemi,top-dig-sys");
		if (IS_ERR(ctrl->top_dig_base)) {
			err = PTR_ERR(ctrl->top_dig_base);
			return dev_err_probe(dev, err,
					     "missing linkedsemi,top-dig-sys\n");
		}
		ret = ls2010_register_pll_outputs(dev, hws,
						  ctrl->top_dig_base,
						  ctrl->lock);
		if (ret) {
			return ret;
		}
	}

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, clk_hw_data);
	if (ret) {
		return ret;
	}

	if (domain == &ls2010_cpu0_data) {
		if (IS_ERR_OR_NULL(ls2010_debugfs_dir)) {
			ls2010_debugfs_dir = debugfs_create_dir("ls2010-clk", NULL);
		}
		ls2010_cpu0_provider = dev;
	}

	if (!IS_ERR_OR_NULL(ls2010_debugfs_dir)) {
		ctrl->dbgfs = debugfs_create_file(domain->name, 0444,
						  ls2010_debugfs_dir, ctrl,
						  &ls2010_clk_dump_fops);
		if (!IS_ERR_OR_NULL(ctrl->dbgfs)) {
			ls2010_dbgfs_users++;
		}
	}

	if (domain == &ls2010_cpu0_data && ctrl->top_dig_base &&
	    !IS_ERR_OR_NULL(ls2010_debugfs_dir)) {
		ls2010_pll_dbgfs = debugfs_create_file("pll", 0444,
						       ls2010_debugfs_dir, ctrl,
						       &ls2010_pll_debugfs_fops);
	}

	return 0;
}

static const struct of_device_id ls2010_clk_match[] = {
	{ .compatible = "linkedsemi,ls2010-cpu0-clk", .data = &ls2010_cpu0_data },
	{ .compatible = "linkedsemi,ls2010-cpu1-clk", .data = &ls2010_cpu1_data },
	{ .compatible = "linkedsemi,ls2010-ddr-clk", .data = &ls2010_ddr_data },
	{ .compatible = "linkedsemi,ls2010-periph-clk", .data = &ls2010_periph_data },
	{ .compatible = "linkedsemi,ls2010-pipe-clk", .data = &ls2010_pipe_data },
	{   }
};
MODULE_DEVICE_TABLE(of, ls2010_clk_match);

static void ls2010_domain_remove(struct platform_device *pdev)
{
	const struct ls2010_clk_domain_data *domain = device_get_match_data(&pdev->dev);
	struct ls2010_clk_ctrl *ctrl = platform_get_drvdata(pdev);

	if (ctrl && !IS_ERR_OR_NULL(ctrl->dbgfs)) {
		debugfs_remove(ctrl->dbgfs);
		if (ls2010_dbgfs_users) {
			ls2010_dbgfs_users--;
		}
	}
	if (ctrl) {
		ctrl->dbgfs = NULL;
	}
	if (domain == &ls2010_cpu0_data) {
		if (!IS_ERR_OR_NULL(ls2010_pll_dbgfs)) {
			debugfs_remove(ls2010_pll_dbgfs);
		}
		ls2010_pll_dbgfs = NULL;
		if (ls2010_cpu0_provider == &pdev->dev) {
			ls2010_cpu0_provider = NULL;
		}
	}
	if (!ls2010_dbgfs_users) {
		if (!IS_ERR_OR_NULL(ls2010_debugfs_dir)) {
			debugfs_remove_recursive(ls2010_debugfs_dir);
		}
		ls2010_debugfs_dir = NULL;
	}
}

static struct platform_driver ls2010_clk_driver = {
	.probe = ls2010_domain_probe,
	.remove = ls2010_domain_remove,
	.driver = {
		.name = "clk-ls2010",
		.of_match_table = ls2010_clk_match,
	},
};
module_platform_driver(ls2010_clk_driver);

MODULE_AUTHOR("Linkedsemi");
MODULE_DESCRIPTION("Linkedsemi LS2010 clock controller driver");
MODULE_LICENSE("GPL");
