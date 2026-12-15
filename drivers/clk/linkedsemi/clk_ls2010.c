// SPDX-License-Identifier: GPL-2.0

#include <linux/clk-provider.h>
#include <linux/spinlock.h>
#include <linux/clk.h>
#include <linux/clkdev.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/units.h>
#include <linux/string.h>

#include <dt-bindings/clock/linkedsemi,ls2010.h>

static int ls2010_register_clkdev(struct device *dev, struct clk_hw *hw,
				  const char *name)
{
	int ret;

	if (strlen(name) >= 16)
		return 0;

	ret = clk_hw_register_clkdev(hw, name, NULL);
	if (ret)
		dev_warn(dev, "failed to add clkdev for %s\n", name);

	return ret;
}

#define LS2010_CLK_32K			32768UL
#define LS2010_CLK_CPU_MAX		(1000 * HZ_PER_MHZ)
#define LS2010_CLK_DDR_MAX		(1200 * HZ_PER_MHZ)
#define LS2010_CLK_I3C_MAX		12500000UL

#define LS2010_CLK_CPU0_SYS0_APB_RATE	(25 * HZ_PER_MHZ)

#define LS2010_CLK_CPU0_SYS1_APB_RATE	(25 * HZ_PER_MHZ)
#define LS2010_CLK_APB_UART12		37037000UL

#define LS2010_CLK_PERIPH_SYS0_APB_FPGA_RATE	3750000UL
#define LS2010_CLK_EMMC_CORE		(200 * HZ_PER_MHZ)
#define LS2010_CLK_AHB_CPU1		(250 * HZ_PER_MHZ)

struct ls2010_clk_info {
	u32 id;
	const char *name;
	const char *parent_name;
	unsigned long fixed_rate;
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
	unsigned int nr_clks;
	const char *name;
	u16 rst_off;
	u32 rst_mask;
	u16 lock_off;
	u16 own_reg1_off;
	u16 aggr_reg1_off;
};

struct ls2010_common_bus {
	const char *name;
	u32 id;
	u16 mux_off;
	u8  mux_width;
	u8  mux_shift;
	u16 div_off;
	u8  div_width;
	u8  div_shift;
	u16 cg_off;
	u8  cg_bit;
	const char * const *parents;
	u8 num_parents;
};

struct ls2010_clk_reg_map;

struct ls2010_clk_ctrl {
	const struct ls2010_clk_domain_data *domain;
	const struct ls2010_clk_reg_map *reg_map;
	unsigned int reg_map_count;
	struct device *dev;
	void __iomem *base;
	void __iomem *subgate_base;
	bool emmc_init_done;
	spinlock_t lock;
};

static const struct ls2010_clk_info ls2010_cpu0_clk_info[] = {
	LS2010_FIXED(LS2010_CLK_CPU0_32K_CPU0, "clk_cpll_32k_cpu0", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU0_32K_E906, "clk_cpll_32k_e906", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU0_32K_RTC, "clk_cpll_32k_rtc", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU0_32K_TIM, "clk_cpll_32k_tim", LS2010_CLK_32K),
	LS2010_FIXED(LS2010_CLK_CPU0_LVDS0_200M, "clk_ltpi0_lvds_200m", 200 * HZ_PER_MHZ),
	LS2010_FIXED(LS2010_CLK_CPU0_LVDS1_200M, "clk_ltpi1_lvds_200m", 200 * HZ_PER_MHZ),
	LS2010_FIXED(LS2010_CLK_CPU0_AHB, "cpu0_sys_ahb_clk", 0),
	LS2010_SKIP(LS2010_CLK_CPU0_CTEST_SCAN, "ctest_scan_clk"),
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
		     3680000),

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
		     25000000),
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
	LS2010_SKIP(LS2010_CLK_PERIPH_CTEST_SCAN, "ctest_scan_clk"),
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

	LS2010_SUBGATE(LS2010_CLK_PCIE0_AXI, "pipe_pcie0_axi_clk",
		       "pipe_axi_clk", 0x000, 12),
	LS2010_SUBGATE(LS2010_CLK_PCIE1_AXI, "pipe_pcie1_axi_clk",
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
	.rst_off = 0x120,
	.rst_mask = GENMASK(26, 0),
};

static const struct ls2010_clk_domain_data ls2010_cpu1_data = {
	.clk_info = ls2010_cpu1_clk_info,
	.nr_clks = ARRAY_SIZE(ls2010_cpu1_clk_info),
	.name = "cpu1",
	.rst_off = 0x84,
	.rst_mask = GENMASK(9, 0),
	.lock_off = 0x384,
	.own_reg1_off = 0x35c,
	.aggr_reg1_off = 0x190,
};

static const struct ls2010_clk_domain_data ls2010_ddr_data = {
	.clk_info = ls2010_ddr_clk_info,
	.nr_clks = ARRAY_SIZE(ls2010_ddr_clk_info),
	.name = "ddr",
	.rst_off = 0x3c,
	.rst_mask = GENMASK(4, 0),
	.lock_off = 0x88,
	.own_reg1_off = 0x80,
	.aggr_reg1_off = 0x278,
};

static const struct ls2010_clk_domain_data ls2010_periph_data = {
	.clk_info = ls2010_periph_clk_info,
	.nr_clks = ARRAY_SIZE(ls2010_periph_clk_info),
	.name = "periph",
	.rst_off = 0x180,
	.rst_mask = GENMASK(5, 0),
	.lock_off = 0xa0,
	.own_reg1_off = 0x90,
	.aggr_reg1_off = 0x28c,
};

static const struct ls2010_clk_domain_data ls2010_pipe_data = {
	.clk_info = ls2010_pipe_clk_info,
	.nr_clks = ARRAY_SIZE(ls2010_pipe_clk_info),
	.name = "pipe",
	.rst_off = 0x110,
	.rst_mask = GENMASK(22, 0),
	.lock_off = 0x188,
	.own_reg1_off = 0x17c,
	.aggr_reg1_off = 0x280,
};

struct ls2010_clk_reg_map {
	u16 mux_off;
	u8  mux_width;
	u8  mux_shift;
	u16 div_off;
	u8  div_width;
	u8  div_shift;
	u16 cg_off;
	s8  rst_bit;
	u8  flags;
	const char *parent_name;
	void __iomem *base;
};

#define LS2010_REGMAP_EMMC_TX	BIT(0)

#define _MDGR(_m, _mw, _d, _dw, _g, _r) \
	{ .mux_off = (_m), .mux_width = (_mw), \
	  .div_off = (_d), .div_width = (_dw), \
	  .cg_off = (_g), .rst_bit = (_r) }
#define _MDGR_F(_m, _mw, _d, _dw, _g, _r, _f) \
	{ .mux_off = (_m), .mux_width = (_mw), \
	  .div_off = (_d), .div_width = (_dw), \
	  .cg_off = (_g), .rst_bit = (_r), .flags = (_f) }
#define _MG_P(_g, _r, _p)	{ .cg_off = (_g), .rst_bit = (_r), \
				  .parent_name = (_p) }
#define _MDG_P(_d, _dw, _g, _r, _p)	{ .div_off = (_d), .div_width = (_dw), \
					  .cg_off = (_g), .rst_bit = (_r), \
					  .parent_name = (_p) }
#define _MG(_g, _r)		_MG_P(_g, _r, NULL)
#define _MDG(_d, _dw, _g, _r)	_MDG_P(_d, _dw, _g, _r, NULL)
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
	[24] = _MCG(0x010, 9, 0x018, 0),
	[25] = _MCG(0x01c, 9, 0x024, 1),
	[26] = _MCG(0x0b8, 5, 0x0bc, 19),
	[27] = _MCG(0x0b0, 5, 0x0b4, 18),
	[28] = _MCG(0x0cc, 5, 0x0d0, 21),
	[29] = _MCG(0x0c4, 5, 0x0c8, 20),
	[30] = _MCG(0x0e0, 5, 0x0e4, 22),
	[31] = _NOREG(),
	[32] = _MCG(0x108, 7, 0x110, 25),
	[33] = _MCG(0x0fc, 5, 0x104, 24),
	[34] = _MCG(0x0f0, 7, 0x0f8, 23),
	[35] = _MCG(0x114, 7, 0x11c, 26),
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
	[3]  = _MDGR(0x0bc, 7, 0x0c0, 7, 0x0c4, 2),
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
	[13] = _MDGR_F(0x7c, 5, 0x80, 10, 0x84, 11,
		       LS2010_REGMAP_EMMC_TX),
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
	void __iomem *base;
	spinlock_t *lock;
	u16 cg_off;
	u8 bit;
};

#define to_ls2010_gate_hw(_hw) \
	container_of(_hw, struct ls2010_gate_hw, hw)

static bool ls2010_is_fpga_platform(void)
{
	return of_machine_is_compatible("linkedsemi,ls2010-protium");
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
	u32 val = readl(gate->base + gate->cg_off);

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

static int ls2010_gate_register(struct device *dev, const char *name,
				const char *parent_name,
				const struct ls2010_clk_reg_map *rmap,
				struct ls2010_clk_ctrl *ctrl,
				struct clk_hw **hw_out,
				bool shared)
{
	struct ls2010_gate_hw *gate;

	gate = devm_kzalloc(dev, sizeof(*gate), GFP_KERNEL);
	if (!gate)
		return -ENOMEM;

	gate->base = rmap->base ?: ctrl->base;
	gate->lock = &ctrl->lock;
	gate->cg_off = rmap->cg_off;
	gate->bit = 0;
	gate->hw.init = CLK_HW_INIT(name, parent_name,
				    shared ? &ls2010_shared_gate_ops :
					     &ls2010_gate_ops,
				    CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED);

	*hw_out = &gate->hw;
	return devm_clk_hw_register(dev, *hw_out);
}


struct ls2010_div_hw {
	struct clk_hw hw;
	void __iomem *base;
	spinlock_t *lock;
	u16 div_off;
	u8 width;
	u8 shift;
	u16 mux_off;
	u8 mux_width;
};

#define to_ls2010_div_hw(_hw) \
	container_of(_hw, struct ls2010_div_hw, hw)

static unsigned long ls2010_div_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct ls2010_div_hw *div = to_ls2010_div_hw(hw);
	u32 val = readl(div->base + div->div_off);
	u32 divider;

	val = (val >> div->shift) & GENMASK(div->width - 1, 0);
	divider = val + 1;

	if (WARN_ON(!divider))
		return 0;

	return parent_rate / divider;
}

static long ls2010_div_round_rate(struct clk_hw *hw, unsigned long rate,
				  unsigned long *parent_rate)
{
	struct ls2010_div_hw *div = to_ls2010_div_hw(hw);
	u32 max_div = BIT(div->width);
	u32 target_div;

	if (!*parent_rate)
		return 0;

	target_div = DIV_ROUND_UP(*parent_rate, rate);
	if (target_div > max_div)
		target_div = max_div;
	if (target_div < 1)
		target_div = 1;

	return *parent_rate / target_div;
}

static int ls2010_div_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent_rate)
{
	struct ls2010_div_hw *div = to_ls2010_div_hw(hw);
	u32 max_div = BIT(div->width);
	u32 target_div, val, reg;

	if (!parent_rate)
		return -EINVAL;

	target_div = DIV_ROUND_UP(parent_rate, rate);
	if (target_div > max_div)
		target_div = max_div;
	if (target_div < 1)
		target_div = 1;

	val = target_div - 1;

	reg = readl(div->base + div->div_off);
	reg &= ~(GENMASK(div->width - 1, 0) << div->shift);
	reg |= (val & GENMASK(div->width - 1, 0)) << div->shift;
	writel(reg, div->base + div->div_off);

	return 0;
}

static const struct clk_ops ls2010_div_ops = {
	.recalc_rate = ls2010_div_recalc_rate,
	.round_rate = ls2010_div_round_rate,
	.set_rate = ls2010_div_set_rate,
};

#define LS2010_EMMC_TX_SW2_BOOT		BIT(0)
#define LS2010_EMMC_TX_SW2_HS200	BIT(1)
#define LS2010_EMMC_TX_DIV_BOOT		0x40
#define LS2010_EMMC_TX_DIV_HS200	0x0
#define LS2010_EMMC_TX_375K		375000UL
#define LS2010_EMMC_TX_HS200_THRESH	25000000UL
#define LS2010_EMMC_MAX_CLOCK		200000000UL
#define LS2010_EMMC_TX_XTAL_HZ		25000000UL
#define LS2010_EMMC_TX_CG0_OFF		0x84
#define LS2010_EMMC_RX_CG0_OFF		0x9c
#define LS2010_EMMC_CG_EN		BIT(0)
#define LS2010_EMMC_TX_REG0		0x144
#define LS2010_EMMC_TX_CLK_INV_SEL	BIT(25)

static unsigned long ls2010_emmc_cclk_tx_recalc_rate(struct clk_hw *hw,
						     unsigned long parent_rate)
{
	struct ls2010_div_hw *div = to_ls2010_div_hw(hw);
	u32 sw2 = readl(div->base + div->mux_off) &
		  GENMASK(div->mux_width - 1, 0);
	u32 val = readl(div->base + div->div_off);
	u32 divider = (val & GENMASK(div->width - 1, 0)) + 1;

	switch (sw2) {
	case LS2010_EMMC_TX_SW2_BOOT:

		if (divider == 65)
			return LS2010_EMMC_TX_375K;
		return LS2010_EMMC_TX_XTAL_HZ / divider;
	case LS2010_EMMC_TX_SW2_HS200:
		return LS2010_EMMC_MAX_CLOCK / divider;
	default:

		return parent_rate / divider;
	}
}

static long ls2010_emmc_cclk_tx_round_rate(struct clk_hw *hw,
					   unsigned long rate,
					   unsigned long *parent_rate)
{

	if (rate < LS2010_EMMC_TX_HS200_THRESH)
		return LS2010_EMMC_TX_375K;
	return LS2010_EMMC_MAX_CLOCK;
}

static int ls2010_emmc_cclk_tx_set_rate(struct clk_hw *hw, unsigned long rate,
					unsigned long parent_rate)
{
	struct ls2010_div_hw *div = to_ls2010_div_hw(hw);
	unsigned long flags;
	bool hs200 = rate >= LS2010_EMMC_TX_HS200_THRESH;
	u32 reg;

	spin_lock_irqsave(div->lock, flags);

	reg = readl(div->base + LS2010_EMMC_TX_CG0_OFF);
	reg &= ~LS2010_EMMC_CG_EN;
	writel(reg, div->base + LS2010_EMMC_TX_CG0_OFF);

	reg = readl(div->base + LS2010_EMMC_RX_CG0_OFF);
	reg &= ~LS2010_EMMC_CG_EN;
	writel(reg, div->base + LS2010_EMMC_RX_CG0_OFF);

	reg = readl(div->base + div->mux_off);
	reg &= ~GENMASK(div->mux_width - 1, 0);
	reg |= hs200 ? LS2010_EMMC_TX_SW2_HS200 : LS2010_EMMC_TX_SW2_BOOT;
	writel(reg, div->base + div->mux_off);

	reg = readl(div->base + div->div_off);
	reg &= ~GENMASK(div->width - 1, 0);
	reg |= hs200 ? LS2010_EMMC_TX_DIV_HS200 : LS2010_EMMC_TX_DIV_BOOT;
	writel(reg, div->base + div->div_off);

	reg = readl(div->base + LS2010_EMMC_TX_REG0);
	if (hs200)
		reg &= ~LS2010_EMMC_TX_CLK_INV_SEL;
	else
		reg |= LS2010_EMMC_TX_CLK_INV_SEL;
	writel(reg, div->base + LS2010_EMMC_TX_REG0);

	reg = readl(div->base + LS2010_EMMC_TX_CG0_OFF);
	reg |= LS2010_EMMC_CG_EN;
	writel(reg, div->base + LS2010_EMMC_TX_CG0_OFF);

	reg = readl(div->base + LS2010_EMMC_RX_CG0_OFF);
	reg |= LS2010_EMMC_CG_EN;
	writel(reg, div->base + LS2010_EMMC_RX_CG0_OFF);

	spin_unlock_irqrestore(div->lock, flags);

	return 0;
}

static const struct clk_ops ls2010_emmc_cclk_tx_ops = {
	.recalc_rate = ls2010_emmc_cclk_tx_recalc_rate,
	.round_rate = ls2010_emmc_cclk_tx_round_rate,
	.set_rate = ls2010_emmc_cclk_tx_set_rate,
};

static int ls2010_div_register(struct device *dev, const char *name,
			       const char *parent_name,
			       const struct ls2010_clk_reg_map *rmap,
			       struct ls2010_clk_ctrl *ctrl,
			       struct clk_hw **hw_out)
{
	const struct clk_ops *ops = &ls2010_div_ops;
	struct ls2010_div_hw *div;

	div = devm_kzalloc(dev, sizeof(*div), GFP_KERNEL);
	if (!div)
		return -ENOMEM;

	div->base = rmap->base ?: ctrl->base;
	div->lock = &ctrl->lock;
	div->div_off = rmap->div_off;
	div->width = rmap->div_width;
	div->shift = rmap->div_shift;
	div->mux_off = rmap->mux_off;
	div->mux_width = rmap->mux_width;
	if (rmap->flags & LS2010_REGMAP_EMMC_TX)
		ops = &ls2010_emmc_cclk_tx_ops;
	div->hw.init = CLK_HW_INIT(name, parent_name, ops,
				   CLK_SET_RATE_PARENT);

	*hw_out = &div->hw;
	return devm_clk_hw_register(dev, *hw_out);
}

struct ls2010_mux_hw {
	struct clk_hw hw;
	void __iomem *base;
	u16 mux_off;
	u8 width;
	u8 shift;
	const char * const *parents;
	u8 num_parents;
};

#define to_ls2010_mux_hw(_hw) \
	container_of(_hw, struct ls2010_mux_hw, hw)

static u8 ls2010_mux_get_parent(struct clk_hw *hw)
{
	struct ls2010_mux_hw *mux = to_ls2010_mux_hw(hw);
	u32 val = readl(mux->base + mux->mux_off);
	u8 i;

	val = (val >> mux->shift) & GENMASK(mux->width - 1, 0);

	for (i = 0; i < mux->num_parents; i++) {
		if (val == BIT(i))
			return i;
	}

	pr_warn_once("%s: invalid mux reg value 0x%x (expected one-hot), defaulting to parent 0\n",
		     clk_hw_get_name(hw), val);
	return 0;
}

static int ls2010_mux_set_parent(struct clk_hw *hw, u8 index)
{
	struct ls2010_mux_hw *mux = to_ls2010_mux_hw(hw);
	u32 reg;

	if (WARN_ON_ONCE(index >= mux->num_parents))
		return -EINVAL;

	reg = readl(mux->base + mux->mux_off);
	reg &= ~(GENMASK(mux->width - 1, 0) << mux->shift);
	reg |= (BIT(index) & GENMASK(mux->width - 1, 0)) << mux->shift;
	writel(reg, mux->base + mux->mux_off);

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

static const char * const eth0_rx_parents[] = {
	"clk_xtal_25m", "clk_bpll_125m", "pad_eth0_rmii_rclki_i",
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

static const char * const cpu1_pll_parents[] = {
	"clk_xtal_25m", "clk_apll_800m", "clk_bpll_1000m", "clk_cpll_1200m",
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
	int ret;

	mux = devm_kzalloc(dev, sizeof(*mux), GFP_KERNEL);
	if (!mux)
		return -ENOMEM;

	mux->base = rmap->base ?: ctrl->base;
	mux->mux_off = rmap->mux_off;
	mux->width = rmap->mux_width;
	mux->shift = rmap->mux_shift;
	mux->parents = parents;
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
	if (ret)
		return ret;

	ls2010_register_clkdev(dev, *hw_out, name);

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
	  .cg_off = 0x000, .cg_bit = 0,
	  .parents = ls2010_periph_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_periph_common_parents), },
	{ .name = "periph_sys0_apb_clk", .id = LS2010_CLK_PERIPH_SYS0_APB,
	  .mux_off = 0x004, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x004, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x004, .cg_bit = 0,
	  .parents = ls2010_periph_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_periph_common_parents), },
	{ .name = "periph_sys1_apb_clk", .id = LS2010_CLK_PERIPH_SYS1_APB,
	  .mux_off = 0x008, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x008, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x008, .cg_bit = 0,
	  .parents = ls2010_periph_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_periph_common_parents), },
	{ .name = "periph_ahb_clk",      .id = LS2010_CLK_PERIPH_AHB,
	  .mux_off = 0x00c, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x00c, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x00c, .cg_bit = 0,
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

static const char * const ls2010_cpu0_common_parents[] = {
	"clk_ate_50m", "clk_xtal_25m", "clk_bpll_333m", "clk_cpll_400m",
};

static const struct ls2010_common_bus ls2010_cpu0_common[] = {
	{ .name = "cpu0_sys_ahb_clk",     .id = LS2010_CLK_CPU0_AHB,
	  .mux_off = 0x000, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x000, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x000, .cg_bit = 0,
	  .parents = ls2010_cpu0_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_cpu0_common_parents), },
	{ .name = "cpu0_sys0_apb_clk",    .id = LS2010_CLK_CPU0_SYS0_APB,
	  .mux_off = 0x004, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x004, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x004, .cg_bit = 0,
	  .parents = ls2010_cpu0_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_cpu0_common_parents), },
	{ .name = "cpu0_sys1_apb_clk",    .id = LS2010_CLK_CPU0_SYS1_APB,
	  .mux_off = 0x008, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x008, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x008, .cg_bit = 0,
	  .parents = ls2010_cpu0_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_cpu0_common_parents), },
	{ .name = "cpu0_sys2_apb_clk",    .id = LS2010_CLK_CPU0_SYS2_APB,
	  .mux_off = 0x00c, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x00c, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x00c, .cg_bit = 0,
	  .parents = ls2010_cpu0_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_cpu0_common_parents), },
	{ .name = "cpu0_sys3_apb_clk",    .id = LS2010_CLK_CPU0_SYS3_APB,
	  .mux_off = 0x010, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x010, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x010, .cg_bit = 0,
	  .parents = ls2010_cpu0_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_cpu0_common_parents), },
};

static const char * const ls2010_cpu1_common_parents[] = {
	"clk_xtal_25m", "clk_bpll_333m", "clk_cpll_400m",
};

static const struct ls2010_common_bus ls2010_cpu1_common[] = {
	{ .name = "cpu1_sys_ahb_clk",     .id = LS2010_CLK_CPU1_AHB,
	  .mux_off = 0x000, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x000, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x000, .cg_bit = 0,
	  .parents = ls2010_cpu1_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_cpu1_common_parents), },
	{ .name = "cpu1_sys_apb_clk",     .id = LS2010_CLK_CPU1_APB,
	  .mux_off = 0x008, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x008, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x008, .cg_bit = 0,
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
	  .cg_off = 0x000, .cg_bit = 0,
	  .parents = ls2010_ddr_apb_parents,
	  .num_parents = ARRAY_SIZE(ls2010_ddr_apb_parents), },
	{ .name = "pll_ddr_clk",          .id = LS2010_CLK_DDR_PLL,
	  .mux_off = 0x004, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x004, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x004, .cg_bit = 0,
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
	  .cg_off = 0x000, .cg_bit = 0,
	  .parents = ls2010_pipe_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_pipe_common_parents), },
	{ .name = "pipe_apb_clk",         .id = LS2010_CLK_PIPE_APB,
	  .mux_off = 0x004, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x004, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x004, .cg_bit = 0,
	  .parents = ls2010_pipe_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_pipe_common_parents), },
	{ .name = "pipe_ahb_clk",         .id = LS2010_CLK_PIPE_AHB,
	  .mux_off = 0x008, .mux_width = 7, .mux_shift = 1,
	  .div_off = 0x008, .div_width = 4, .div_shift = 8,
	  .cg_off = 0x008, .cg_bit = 0,
	  .parents = ls2010_pipe_common_parents,
	  .num_parents = ARRAY_SIZE(ls2010_pipe_common_parents), },
};

struct ls2010_domain_common {
	const struct ls2010_clk_domain_data *domain;
	const struct ls2010_common_bus *buses;
	unsigned int nr_buses;
};

static const struct ls2010_domain_common ls2010_all_common[] = {
	{ &ls2010_cpu0_data, ls2010_cpu0_common,
	  ARRAY_SIZE(ls2010_cpu0_common) },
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
				 void __iomem *base)
{
	unsigned int i;

	seq_printf(s, "  %-24s %3s  %5s %5s %5s %5s\n",
		   "Clock", "ID", "Mux", "Div", "Gate", "Rst");
	for (i = 0; i < domain->nr_clks && i < reg_map_count; i++) {
		const struct ls2010_clk_info *clk = &domain->clk_info[i];
		const struct ls2010_clk_reg_map *r = &rmap[i];

		if (clk->flags & LS2010_CLK_SKIP)
			continue;

		if (!r->mux_width && !r->div_width && !r->cg_off) {
			seq_printf(s, "  %-24s %3u    -     -     -     -\n",
				   clk->name, clk->id);
			continue;
		}

		seq_printf(s, "  %-24s %3u  ", clk->name, clk->id);

		if (r->mux_width)
			seq_printf(s, "0x%02x ",
				   readl(base + r->mux_off) &
				   ((1u << r->mux_width) - 1));
		else
			seq_puts(s, "    - ");

		if (r->div_width) {
			u32 dv = readl(base + r->div_off) &
				 ((1u << r->div_width) - 1);

			seq_printf(s, "0x%02x ", dv);
		} else {
			seq_puts(s, "    - ");
		}

		if (r->cg_off)
			seq_printf(s, "0x%02x ",
				   readl(base + r->cg_off) & 1u);
		else
			seq_puts(s, "    - ");

		if (r->rst_bit >= 0)
			seq_printf(s, "  %d  ", r->rst_bit);
		else
			seq_puts(s, "  -  ");

		seq_puts(s, "\n");
	}
}

static struct dentry *ls2010_debugfs_dir;

#define LS2010_PLL_CKREF		25000000UL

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
#define LS2010_PLL_CTL0_LOCK		BIT(31)

#define LS2010_PLL_CTL1_FBDIV_FRA_MASK	0xFFFFFF

#define LS2010_NR_PLLS			5

struct ls2010_pll_state {
	u32 ctl0;
	u32 ctl1;
	unsigned long vco_hz;
	unsigned long clkdiv_hz;
};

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

static void __iomem *ls2010_pll_base;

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
				     ctrl->reg_map_count, ctrl->base);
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

static void ls2010_pll_read_one(unsigned int idx, struct ls2010_pll_state *st)
{
	st->ctl0 = readl(ls2010_pll_base + ls2010_pll_table[idx].ctl0_off);
	st->ctl1 = readl(ls2010_pll_base + ls2010_pll_table[idx].ctl1_off);

	if (!(st->ctl0 & LS2010_PLL_CTL0_LOCK)) {
		st->vco_hz = 0;
		st->clkdiv_hz = 0;
		return;
	}

	u32 fbdiv_int = (st->ctl0 >> LS2010_PLL_CTL0_FBDIV_INT_SHIFT) &
			LS2010_PLL_CTL0_FBDIV_INT_MASK;
	u32 fbdiv_fra = st->ctl1 & LS2010_PLL_CTL1_FBDIV_FRA_MASK;
	u32 refdiv  = (st->ctl0 >> LS2010_PLL_CTL0_REFDIV_SHIFT) &
		      LS2010_PLL_CTL0_REFDIV_MASK;
	u32 clkdiv1 = (st->ctl0 >> LS2010_PLL_CTL0_CLKDIV1_SHIFT) &
		      LS2010_PLL_CTL0_CLKDIV1_MASK;
	u32 clkdiv2 = (st->ctl0 >> LS2010_PLL_CTL0_CLKDIV2_SHIFT) &
		      LS2010_PLL_CTL0_CLKDIV2_MASK;

	if (refdiv && clkdiv1 && clkdiv2) {

		u64 vco = 2ULL * ((u64)fbdiv_int * (1ULL << 24) + fbdiv_fra) *
			  LS2010_PLL_CKREF;

		do_div(vco, (u64)refdiv * (1ULL << 24));
		st->vco_hz = vco;
		st->clkdiv_hz = vco / (2UL * clkdiv1 * clkdiv2);
	} else {
		st->vco_hz = 0;
		st->clkdiv_hz = 0;
	}
}

static int ls2010_pll_debugfs_show(struct seq_file *s, void *unused)
{
	struct ls2010_pll_state st;
	unsigned int i;

	if (!ls2010_pll_base) {
		seq_puts(s, "PLL registers not mapped\n");
		return 0;
	}

	seq_printf(s, "%-5s %s %10s %10s %7s %8s %8s %12s %12s\n",
		   "PLL", "Lock", "fbdiv_int", "fbdiv_fra", "refdiv",
		   "clkdiv1", "clkdiv2", "VCO(Hz)", "CLKDIV(Hz)");

	for (i = 0; i < LS2010_NR_PLLS; i++) {
		u32 fbdiv_int, fbdiv_fra, refdiv, clkdiv1, clkdiv2;

		ls2010_pll_read_one(i, &st);

		fbdiv_int = (st.ctl0 >> LS2010_PLL_CTL0_FBDIV_INT_SHIFT) &
			    LS2010_PLL_CTL0_FBDIV_INT_MASK;
		fbdiv_fra = st.ctl1 & LS2010_PLL_CTL1_FBDIV_FRA_MASK;
		refdiv  = (st.ctl0 >> LS2010_PLL_CTL0_REFDIV_SHIFT) &
			  LS2010_PLL_CTL0_REFDIV_MASK;
		clkdiv1 = (st.ctl0 >> LS2010_PLL_CTL0_CLKDIV1_SHIFT) &
			  LS2010_PLL_CTL0_CLKDIV1_MASK;
		clkdiv2 = (st.ctl0 >> LS2010_PLL_CTL0_CLKDIV2_SHIFT) &
			  LS2010_PLL_CTL0_CLKDIV2_MASK;

		seq_printf(s, "%-5s %u    %10u %10u %7u %8u %8u %12lu %12lu\n",
			   ls2010_pll_table[i].name,
			   !!(st.ctl0 & LS2010_PLL_CTL0_LOCK),
			   fbdiv_int, fbdiv_fra, refdiv,
			   clkdiv1, clkdiv2,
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
	unsigned int pll_idx;
	const char *vco_name;
	const struct ls2010_pll_rate_output *outputs;
	unsigned int nr_outputs;
} ls2010_pll_rate_map[] = {
	{ 0, "apll_vco", ls2010_apll_outputs, ARRAY_SIZE(ls2010_apll_outputs) },
	{ 2, "cpll_vco", ls2010_cpll_outputs, ARRAY_SIZE(ls2010_cpll_outputs) },
	{ 3, "dpll_vco", ls2010_dpll_outputs, ARRAY_SIZE(ls2010_dpll_outputs) },
	{ 4, "vpll_vco", ls2010_vpll_outputs, ARRAY_SIZE(ls2010_vpll_outputs) },
};

struct ls2010_pll_hw {
	struct clk_hw hw;
	void __iomem *base;
	u16 ctl0_off;
	u16 ctl1_off;
	unsigned long ckref;
};

#define to_ls2010_pll_hw(_hw) \
	container_of(_hw, struct ls2010_pll_hw, hw)

static unsigned long ls2010_pll_calc_rate(u32 ctl0, u32 ctl1,
					   unsigned long ckref)
{
	u32 fbdiv_int, fbdiv_fra, refdiv;
	u64 vco;

	if (ctl0 & BIT(0))
		return 0;

	fbdiv_int = (ctl0 >> LS2010_PLL_CTL0_FBDIV_INT_SHIFT) &
		    LS2010_PLL_CTL0_FBDIV_INT_MASK;
	fbdiv_fra = ctl1 & LS2010_PLL_CTL1_FBDIV_FRA_MASK;
	refdiv = (ctl0 >> LS2010_PLL_CTL0_REFDIV_SHIFT) &
		 LS2010_PLL_CTL0_REFDIV_MASK;

	if (!refdiv)
		return 0;

	vco = 2ULL * fbdiv_int * ckref / refdiv;
	vco += (2ULL * fbdiv_fra * ckref / refdiv) >> 24;

	return vco;
}

static unsigned long ls2010_pll_recalc_rate(struct clk_hw *hw,
					     unsigned long parent_rate)
{
	struct ls2010_pll_hw *pll = to_ls2010_pll_hw(hw);
	u32 ctl0 = readl(pll->base + pll->ctl0_off);
	u32 ctl1 = readl(pll->base + pll->ctl1_off);

	return ls2010_pll_calc_rate(ctl0, ctl1, pll->ckref);
}

static long ls2010_pll_round_rate(struct clk_hw *hw, unsigned long rate,
				   unsigned long *parent_rate)
{

	return rate;
}

static int ls2010_pll_set_rate(struct clk_hw *hw, unsigned long rate,
				unsigned long parent_rate)
{
	struct ls2010_pll_hw *pll = to_ls2010_pll_hw(hw);
	u32 ctl0, refdiv, fbdiv_int;
	int ret;

	ctl0 = readl(pll->base + pll->ctl0_off);
	refdiv = (ctl0 >> LS2010_PLL_CTL0_REFDIV_SHIFT) &
		 LS2010_PLL_CTL0_REFDIV_MASK;

	if (!refdiv)
		return -EINVAL;

	fbdiv_int = (u32)((rate * refdiv) / (2UL * pll->ckref));

	ctl0 &= ~(LS2010_PLL_CTL0_FBDIV_INT_MASK <<
		  LS2010_PLL_CTL0_FBDIV_INT_SHIFT);
	ctl0 |= (fbdiv_int & LS2010_PLL_CTL0_FBDIV_INT_MASK) <<
		LS2010_PLL_CTL0_FBDIV_INT_SHIFT;
	writel(ctl0, pll->base + pll->ctl0_off);

	ret = readl_poll_timeout(pll->base + pll->ctl0_off, ctl0,
				 ctl0 & LS2010_PLL_CTL0_LOCK, 100, 10000);
	if (ret)
		return -ETIMEDOUT;

	return 0;
}

static const struct clk_ops ls2010_pll_ops = {
	.recalc_rate = ls2010_pll_recalc_rate,
	.round_rate = ls2010_pll_round_rate,
	.set_rate = ls2010_pll_set_rate,
};

static void ls2010_register_pll_outputs(struct device *dev)
{
	static const char * const vco_names[] = {
		"apll_vco", "bpll_vco", "cpll_vco", "dpll_vco", "vpll_vco",
	};
	unsigned int i;

	if (!ls2010_pll_base)
		return;

	for (i = 0; i < LS2010_NR_PLLS; i++) {
		struct ls2010_pll_hw *pll;

		pll = devm_kzalloc(dev, sizeof(*pll), GFP_KERNEL);
		if (!pll)
			continue;

		pll->base = ls2010_pll_base;
		pll->ctl0_off = ls2010_pll_table[i].ctl0_off;
		pll->ctl1_off = ls2010_pll_table[i].ctl1_off;
		pll->ckref = LS2010_PLL_CKREF;
		pll->hw.init = CLK_HW_INIT(vco_names[i], "clk_xtal_25m",
					    &ls2010_pll_ops, 0);

		if (devm_clk_hw_register(dev, &pll->hw))
			dev_warn(dev, "failed to register %s\n", vco_names[i]);
	}

	for (i = 0; i < ARRAY_SIZE(ls2010_bpll_outputs); i++) {
		struct clk_hw *hw;

		hw = devm_clk_hw_register_fixed_factor(dev,
				ls2010_bpll_outputs[i].name,
				"bpll_vco", 0, 1,
				ls2010_bpll_outputs[i].div);
		if (IS_ERR(hw)) {
			dev_warn(dev, "failed to register %s: %ld\n",
				 ls2010_bpll_outputs[i].name, PTR_ERR(hw));
		} else {
			ls2010_register_clkdev(dev, hw,
					       ls2010_bpll_outputs[i].name);
		}
	}

	for (i = 0; i < ARRAY_SIZE(ls2010_pll_rate_map); i++) {
		const char *vco_name = ls2010_pll_rate_map[i].vco_name;
		unsigned int j;

		for (j = 0; j < ls2010_pll_rate_map[i].nr_outputs; j++) {
			struct clk_hw *hw;

			hw = devm_clk_hw_register_fixed_rate(dev,
					ls2010_pll_rate_map[i].outputs[j].name,
					vco_name, 0,
					ls2010_pll_rate_map[i].outputs[j].rate);
			if (IS_ERR(hw)) {
				dev_warn(dev, "failed to register %s: %ld\n",
					 ls2010_pll_rate_map[i].outputs[j].name,
					 PTR_ERR(hw));
			} else {
				ls2010_register_clkdev(dev, hw,
						       ls2010_pll_rate_map[i].outputs[j].name);
			}
		}
	}
}

#define LS2010_EMMC_CORE_MUX_OFF	0x70
#define LS2010_EMMC_CORE_MUX_MASK	GENMASK(6, 0)
#define LS2010_EMMC_CORE_MUX_IDX	2
#define LS2010_EMMC_CORE_DIV_OFF	0x74
#define LS2010_EMMC_CORE_DIV_MASK	GENMASK(1, 0)
#define LS2010_EMMC_CORE_DIV_VAL	0
#define LS2010_EMMC_TM_MUX_OFF		0x88
#define LS2010_EMMC_TM_MUX_MASK		GENMASK(6, 0)
#define LS2010_EMMC_TM_MUX_IDX		2
#define LS2010_EMMC_TM_DIV_OFF		0x8c
#define LS2010_EMMC_TM_DIV_MASK		GENMASK(7, 0)
#define LS2010_EMMC_TM_DIV_VAL		0
#define LS2010_EMMC_CCLK_TX_MUX_OFF	0x7c
#define LS2010_EMMC_CCLK_TX_MUX_MASK	GENMASK(4, 0)
#define LS2010_EMMC_CCLK_TX_MUX_IDX	0
#define LS2010_EMMC_CCLK_TX_DIV_OFF	0x80
#define LS2010_EMMC_CCLK_TX_DIV_MASK	GENMASK(9, 0)
#define LS2010_EMMC_CCLK_TX_DIV_VAL	0x10
#define LS2010_EMMC_CCLK_RX_MUX_OFF	0x94
#define LS2010_EMMC_CCLK_RX_MUX_MASK	GENMASK(6, 0)
#define LS2010_EMMC_CCLK_RX_MUX_IDX	2
#define LS2010_EMMC_REG0			0x144
#define LS2010_EMMC_REG0_TX_CLK_INV_SEL		BIT(25)
#define LS2010_EMMC_SOFT_RST_N_REG0		0x110
#define LS2010_EMMC_SOFT_RST_N_CLK_MASK		GENMASK(13, 10)

#define LS2010_EMMC_CORE_CG_OFF			0x78
#define LS2010_EMMC_CCLK_TX_CG_OFF		0x84
#define LS2010_EMMC_TM_CG_OFF			0x90
#define LS2010_EMMC_CCLK_RX_CG_OFF		0x9c
#define LS2010_EMMC_CTL0			0x138
#define LS2010_EMMC_CTL0_CLK_STABLE_MASK	\
	(BIT(22) | BIT(23) | BIT(24))
#define LS2010_EMMC_CTL0_CARD_OVERRIDE_MASK	\
	(BIT(25) | BIT(26) | BIT(28))

#define LS2010_EMMC_AXI_SUBGATE_OFF		0x000
#define LS2010_EMMC_AXI_SUBGATE_BIT		BIT(16)
#define LS2010_EMMC_AHB_SUBGATE_OFF		0x008
#define LS2010_EMMC_AHB_SUBGATE_BIT		BIT(12)

static void ls2010_emmc_update_field(struct device *dev, void __iomem *base,
				     u32 off, u32 mask, u32 val,
				     const char *what)
{
	u32 old = readl(base + off);
	u32 new = (old & ~mask) | (val & mask);

	writel(new, base + off);
	dev_dbg(dev, "eMMC self-init: %s 0x%03x 0x%08x -> 0x%08x\n",
		what, off, old, new);
}

static void ls2010_emmc_warn_unset(struct device *dev, void __iomem *base,
				   u32 off, u32 bits, const char *what)
{
	u32 val = readl(base + off);

	if ((val & bits) != bits)
		dev_warn(dev, "eMMC self-init: %s not set (0x%03x = 0x%08x)\n",
			 what, off, val);
}

static void ls2010_emmc_boot_init(struct device *dev,
				  struct ls2010_clk_ctrl *ctrl)
{

	if (device_get_match_data(dev) != &ls2010_pipe_data)
		return;

	if (ctrl->emmc_init_done)
		return;

	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_CORE_MUX_OFF,
				 LS2010_EMMC_CORE_MUX_MASK,
				 BIT(LS2010_EMMC_CORE_MUX_IDX), "core mux");
	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_CORE_DIV_OFF,
				 LS2010_EMMC_CORE_DIV_MASK,
				 LS2010_EMMC_CORE_DIV_VAL, "core div");
	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_TM_MUX_OFF,
				 LS2010_EMMC_TM_MUX_MASK,
				 BIT(LS2010_EMMC_TM_MUX_IDX), "tm mux");
	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_TM_DIV_OFF,
				 LS2010_EMMC_TM_DIV_MASK,
				 LS2010_EMMC_TM_DIV_VAL, "tm div");
	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_CCLK_TX_MUX_OFF,
				 LS2010_EMMC_CCLK_TX_MUX_MASK,
				 BIT(LS2010_EMMC_CCLK_TX_MUX_IDX),
				 "cclk_tx mux");
	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_CCLK_TX_DIV_OFF,
				 LS2010_EMMC_CCLK_TX_DIV_MASK,
				 LS2010_EMMC_CCLK_TX_DIV_VAL,
				 "cclk_tx div");
	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_CCLK_RX_MUX_OFF,
				 LS2010_EMMC_CCLK_RX_MUX_MASK,
				 BIT(LS2010_EMMC_CCLK_RX_MUX_IDX),
				 "cclk_rx mux");

	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_REG0,
				 LS2010_EMMC_REG0_TX_CLK_INV_SEL,
				 LS2010_EMMC_REG0_TX_CLK_INV_SEL,
				 "TX_CLK_INV_SEL");
	ls2010_emmc_warn_unset(dev, ctrl->base, LS2010_EMMC_REG0,
			       LS2010_EMMC_REG0_TX_CLK_INV_SEL,
			       "TX_CLK_INV_SEL");

	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_SOFT_RST_N_REG0,
				 LS2010_EMMC_SOFT_RST_N_CLK_MASK,
				 LS2010_EMMC_SOFT_RST_N_CLK_MASK,
				 "clock reset release");
	ls2010_emmc_warn_unset(dev, ctrl->base, LS2010_EMMC_SOFT_RST_N_REG0,
			       LS2010_EMMC_SOFT_RST_N_CLK_MASK,
			       "clock reset release");

	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_CORE_CG_OFF,
				 LS2010_EMMC_CG_EN, LS2010_EMMC_CG_EN,
				 "core clock gate");
	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_CCLK_TX_CG_OFF,
				 LS2010_EMMC_CG_EN, LS2010_EMMC_CG_EN,
				 "cclk_tx clock gate");
	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_TM_CG_OFF,
				 LS2010_EMMC_CG_EN, LS2010_EMMC_CG_EN,
				 "tm clock gate");
	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_CCLK_RX_CG_OFF,
				 LS2010_EMMC_CG_EN, LS2010_EMMC_CG_EN,
				 "cclk_rx clock gate");

	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_CTL0,
				 LS2010_EMMC_CTL0_CLK_STABLE_MASK,
				 LS2010_EMMC_CTL0_CLK_STABLE_MASK,
				 "INT_BCLK/ACLK/TMCLK_STABLE");
	ls2010_emmc_warn_unset(dev, ctrl->base, LS2010_EMMC_CTL0,
			       LS2010_EMMC_CTL0_CLK_STABLE_MASK,
			       "INT_BCLK/ACLK/TMCLK_STABLE");

	if (ctrl->subgate_base) {
		ls2010_emmc_update_field(dev, ctrl->subgate_base,
					 LS2010_EMMC_AXI_SUBGATE_OFF,
					 LS2010_EMMC_AXI_SUBGATE_BIT,
					 LS2010_EMMC_AXI_SUBGATE_BIT,
					 "EMMC AXI sub-gate");
		ls2010_emmc_warn_unset(dev, ctrl->subgate_base,
				       LS2010_EMMC_AXI_SUBGATE_OFF,
				       LS2010_EMMC_AXI_SUBGATE_BIT,
				       "EMMC AXI sub-gate");
		ls2010_emmc_update_field(dev, ctrl->subgate_base,
					 LS2010_EMMC_AHB_SUBGATE_OFF,
					 LS2010_EMMC_AHB_SUBGATE_BIT,
					 LS2010_EMMC_AHB_SUBGATE_BIT,
					 "EMMC AHB sub-gate");
		ls2010_emmc_warn_unset(dev, ctrl->subgate_base,
				       LS2010_EMMC_AHB_SUBGATE_OFF,
				       LS2010_EMMC_AHB_SUBGATE_BIT,
				       "EMMC AHB sub-gate");
	} else {

		dev_warn(dev, "eMMC self-init: no sub-gate window\n");
	}

	ls2010_emmc_update_field(dev, ctrl->base, LS2010_EMMC_CTL0,
				 LS2010_EMMC_CTL0_CARD_OVERRIDE_MASK,
				 LS2010_EMMC_CTL0_CARD_OVERRIDE_MASK,
				 "card interface overrides");
	ls2010_emmc_warn_unset(dev, ctrl->base, LS2010_EMMC_CTL0,
			       LS2010_EMMC_CTL0_CARD_OVERRIDE_MASK,
			       "card interface overrides");

	udelay(10);

	ctrl->emmc_init_done = true;
	dev_info(dev, "eMMC clock self-init done\n");
}

static void ls2010_select_subgate_base(struct ls2010_clk_ctrl *ctrl,
				       struct platform_device *pdev)
{
	const struct ls2010_clk_domain_data *domain = ctrl->domain;
	struct device *dev = &pdev->dev;
	struct resource *win1;
	void __iomem *aggr;
	u32 lock;

	if (!domain->lock_off) {
		ctrl->subgate_base = ctrl->base;
		return;
	}

	lock = readl(ctrl->base + domain->lock_off) & BIT(0);

	if (lock) {
		ctrl->subgate_base = ctrl->base + domain->own_reg1_off;
		return;
	}

	win1 = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (!win1) {
		dev_warn(dev, "sub-gate window absent, sub-gates off\n");
		ctrl->subgate_base = NULL;
		return;
	}

	aggr = devm_ioremap(dev, win1->start, resource_size(win1));
	if (!aggr) {
		dev_warn(dev, "cannot map sub-gate window, sub-gates off\n");
		ctrl->subgate_base = NULL;
		return;
	}

	ctrl->subgate_base = aggr + domain->aggr_reg1_off;
}

static int ls2010_domain_probe(struct platform_device *pdev)
{
	const struct ls2010_clk_domain_data *domain;
	struct clk_hw_onecell_data *clk_hw_data;
	struct ls2010_clk_ctrl *ctrl;
	struct device *dev = &pdev->dev;
	struct clk_hw **hws;
	int i, ret;

	ctrl = devm_kzalloc(dev, sizeof(*ctrl), GFP_KERNEL);
	if (!ctrl)
		return -ENOMEM;
	ctrl->dev = dev;
	spin_lock_init(&ctrl->lock);

	domain = device_get_match_data(dev);
	if (!domain)
		return -ENODEV;
	ctrl->domain = domain;

	if (domain != &ls2010_cpu0_data &&
	    (!__clk_lookup("clk_xtal_25m") ||
	     !__clk_lookup("clk_cpll_200m") ||
	     !__clk_lookup("clk_bpll_50m") ||
	     !__clk_lookup("clk_bpll_125m")))
		return -EPROBE_DEFER;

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

	const char * const * const *mux_parents = NULL;
	const u8 *mux_num_parents = NULL;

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

	ctrl->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ctrl->base))
		return PTR_ERR(ctrl->base);

	ls2010_select_subgate_base(ctrl, pdev);

	unsigned int num_cells = 0;

	for (i = 0; i < domain->nr_clks; i++)
		if (domain->clk_info[i].id + 1 > num_cells)
			num_cells = domain->clk_info[i].id + 1;

	clk_hw_data = devm_kzalloc(dev,
				   struct_size(clk_hw_data, hws, num_cells),
				   GFP_KERNEL);
	if (!clk_hw_data)
		return -ENOMEM;
	clk_hw_data->num = num_cells;
	hws = clk_hw_data->hws;

	if (domain == &ls2010_pipe_data &&
	    device_property_read_bool(dev, "linkedsemi,emmc-boot-init"))
		ls2010_emmc_boot_init(dev, ctrl);

	struct clk *c;

	c = __clk_lookup("clk_ate_50m");
	if (!c)
		devm_clk_hw_register_fixed_rate(dev, "clk_ate_50m",
					       NULL, 0,
					       50 * HZ_PER_MHZ);

	if (domain == &ls2010_cpu1_data) {
		struct clk_hw *hw;

		c = __clk_lookup("sgeth0_pipe_clk");
		if (!c) {
			hw = devm_clk_hw_register_fixed_rate(dev,
							      "sgeth0_pipe_clk",
							      NULL, 0,
							      125 * HZ_PER_MHZ);
			if (IS_ERR(hw))
				dev_warn(dev, "failed to register %s: %ld\n",
					 "sgeth0_pipe_clk", PTR_ERR(hw));
			else
				ls2010_register_clkdev(dev, hw, "sgeth0_pipe_clk");
		}

		c = __clk_lookup("sgeth0_rx_clk");
		if (!c) {
			hw = devm_clk_hw_register_fixed_rate(dev,
							      "sgeth0_rx_clk",
							      NULL, 0,
							      125 * HZ_PER_MHZ);
			if (IS_ERR(hw))
				dev_warn(dev, "failed to register %s: %ld\n",
					 "sgeth0_rx_clk", PTR_ERR(hw));
			else
				ls2010_register_clkdev(dev, hw, "sgeth0_rx_clk");
		}
	}

	{
		unsigned int d, b;

		if (ls2010_is_fpga_platform()) {
			dev_info(dev, "FPGA platform: skipping common-bus mux/div/gate, using fixed rates\n");
			goto skip_common_bus;
		}

		if (domain == &ls2010_cpu0_data) {
			dev_info(dev, "cpu0: skipping common-bus mux/div/gate, using fixed rates\n");
			goto skip_common_bus;
		}

		if (domain->lock_off && !ctrl->subgate_base) {
			dev_warn(dev, "%s: sub-gate window unavailable, skipping common-bus mux/div/gate\n",
				 domain->name);
			goto skip_common_bus;
		}

		for (d = 0; d < ARRAY_SIZE(ls2010_all_common); d++) {
			const struct ls2010_domain_common *dc =
				&ls2010_all_common[d];

			if (domain != dc->domain)
				continue;

			for (b = 0; b < dc->nr_buses; b++) {
				const struct ls2010_common_bus *bus =
					&dc->buses[b];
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
				ret = ls2010_mux_register(dev, mux_name, &br,
							  ctrl,
							  bus->parents,
							  bus->num_parents,
							  &cur_hw);
				if (ret)
					return ret;

				snprintf(div_name, sizeof(div_name),
					 "%s_div", bus->name);
				ret = ls2010_div_register(dev, div_name,
							  mux_name,
							  &br, ctrl, &cur_hw);
				if (ret)
					return ret;

				ret = ls2010_gate_register(dev, bus->name,
							   div_name,
							   &br, ctrl, &cur_hw,
							   true);
				if (ret)
					return ret;

				hws[bus->id] = cur_hw;
			}
			break;
		}
	}

skip_common_bus:
	for (i = 0; i < domain->nr_clks; i++) {
		const struct ls2010_clk_info *clk = &domain->clk_info[i];

		if (clk->id >= clk_hw_data->num) {
			dev_err(dev, "clk id %u invalid for %s\n",
				clk->id, clk->name);
			return -EINVAL;
		}
		if (hws[clk->id])
			continue;
		if (clk->flags & LS2010_CLK_SKIP)
			continue;

		if (clk->flags & LS2010_CLK_SUBGATE) {
			unsigned long subgate_flags = CLK_IGNORE_UNUSED;

			if (clk->flags & LS2010_CLK_CRITICAL)
				subgate_flags |= CLK_IS_CRITICAL;

			if (!ctrl->subgate_base)
				continue;
			hws[clk->id] = devm_clk_hw_register_gate(
				dev, clk->name, clk->parent_name,
				subgate_flags,
				ctrl->subgate_base + clk->gate_reg_offset,
				clk->gate_bit_idx, 0, &ctrl->lock);
			if (IS_ERR(hws[clk->id]))
				return PTR_ERR(hws[clk->id]);
			continue;
		}

		if (clk->gate_reg_offset) {
			hws[clk->id] = devm_clk_hw_register_gate(
				dev, clk->name, clk->parent_name, 0,
				ctrl->base + clk->gate_reg_offset,
				clk->gate_bit_idx, 0, &ctrl->lock);
			if (IS_ERR(hws[clk->id]))
				return PTR_ERR(hws[clk->id]);
			continue;
		}

		if (ctrl->reg_map && ctrl->reg_map[i].mux_width) {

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
			if (ret)
				return ret;
			mux_parent = mname;

			if (has_div) {

				char div_name[64];

				snprintf(div_name, sizeof(div_name), "%s_div",
					 clk->name);
				ret = ls2010_div_register(dev, div_name,
							  mux_parent,
							  &ctrl->reg_map[i],
							  ctrl, &cur_hw);
				if (ret)
					return ret;
				mux_parent = div_name;
			}

			if (has_gate) {

				struct clk_hw *gate_hw;

				ret = ls2010_gate_register(dev, clk->name,
							   mux_parent,
							   &ctrl->reg_map[i],
							   ctrl, &gate_hw,
							   false);
				if (ret)
					return ret;
				hws[clk->id] = gate_hw;
			} else if (!has_div) {

				hws[clk->id] = cur_hw;
			} else {

				hws[clk->id] = cur_hw;
			}
		} else if (ctrl->reg_map && ctrl->reg_map[i].div_width) {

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
			if (ret)
				return ret;

			if (ctrl->reg_map[i].cg_off) {
				struct clk_hw *gate_hw;

				ret = ls2010_gate_register(dev, clk->name,
							   div_name,
							   &ctrl->reg_map[i],
							   ctrl, &gate_hw,
							   false);
				if (ret)
					return ret;
				hws[clk->id] = gate_hw;
			}
		} else if (ctrl->reg_map && ctrl->reg_map[i].cg_off) {

			ret = ls2010_gate_register(dev, clk->name,
						   ctrl->reg_map[i].parent_name,
						   &ctrl->reg_map[i],
						   ctrl, &hws[clk->id],
						   false);
			if (ret)
				return ret;
		} else {
			unsigned long rate = clk->fixed_rate;

			if (domain == &ls2010_periph_data &&
			    clk->id == LS2010_CLK_PERIPH_SYS0_APB &&
			    ls2010_is_fpga_platform())
				rate = LS2010_CLK_PERIPH_SYS0_APB_FPGA_RATE;

			hws[clk->id] = devm_clk_hw_register_fixed_rate(
				dev, clk->name, NULL, 0, rate);
			if (IS_ERR(hws[clk->id]))
				return PTR_ERR(hws[clk->id]);
		}
	}

	if (!ls2010_pll_base) {
		struct device_node *pll_np;

		pll_np = of_find_compatible_node(NULL, NULL,
						 "linkedsemi,ls2010-ana-top-crg");
		if (pll_np) {
			ls2010_pll_base = of_iomap(pll_np, 0);
			of_node_put(pll_np);
		}
		if (!ls2010_pll_base)
			dev_warn(dev, "failed to map PLL block from DT\n");
	}

	if (ls2010_pll_base && domain == &ls2010_cpu0_data)
		ls2010_register_pll_outputs(dev);

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, clk_hw_data);
	if (ret)
		return ret;

	debugfs_create_file(domain->name, 0444, ls2010_debugfs_dir, ctrl,
			    &ls2010_clk_dump_fops);

	if (domain == &ls2010_cpu0_data && ls2010_pll_base)
		debugfs_create_file("pll", 0444, ls2010_debugfs_dir, NULL,
				    &ls2010_pll_debugfs_fops);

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

static struct platform_driver ls2010_clk_driver = {
	.probe = ls2010_domain_probe,
	.driver = {
		.name = "clk-ls2010",
		.of_match_table = ls2010_clk_match,
	},
};

static int __init ls2010_clk_init(void)
{
	ls2010_debugfs_dir = debugfs_create_dir("ls2010-clk", NULL);

	return platform_driver_register(&ls2010_clk_driver);
}
arch_initcall(ls2010_clk_init);

MODULE_LICENSE("GPL");
