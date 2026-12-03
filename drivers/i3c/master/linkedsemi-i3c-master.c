// SPDX-License-Identifier: GPL-2.0
/*
 * apb_i3c — Linux I3C master driver for the AC7Z100B PL core `apb_i3c`.
 *
 * 硬件：base 0x42000000（4KB，APB3，经 axi_apb_bridge 挂 PS M_AXI_GP0）
 * 寄存器映射与操作序列来自 Zephyr 侧 i3c_linkedsemi.c（drivers/i3c/ls_i3c/）
 *
 * 已实现：bus_init/cleanup、do_daa、send_ccc_cmd（广播 + 直连）、
 * priv_xfers、i2c_xfers、IBI 五个回调、set_speed、supports_ccc_cmd。
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/i3c/master.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/sprintf.h>
#include <linux/string.h>

#define DRV_NAME	"linkedsemi-i3c-master"
#define APB_I3C_SIZE	0x1000

/* ------------------------------------------------------------------ */
/* 寄存器偏移（来源：Zephyr drivers/i3c/ls_i3c/reg_i3c.h）              */
/* ------------------------------------------------------------------ */
#define I3C_CFGR		0x00
#define I3C_SCONFIG		0x04
#define I3C_SCAPABILITIES	0x60
#define I3C_TIMINGR0		0x80
#define I3C_TIMINGR1		0x84
#define I3C_TIMINGR2		0x88
#define I3C_CR			0x8c
#define I3C_SR			0x90
#define I3C_TDR			0x94
#define I3C_RDR			0x98
#define I3C_DEVRX(n)		(0x140 + 4 * (n))
#define I3C_IER			0x150
#define I3C_CEVR		0x154
#define I3C_EVR			0x158
#define I3C_IBIDR		0x15c
#define I3C_SER			0x160
#define I3C_RMR			0x164
#define I3C_SCONFIG2		0x16c

/* CFGR
 * 注意：位名以厂商手册 M_CFG 为准。bit1 不是 CE3_ENABLE（那是从 Zephyr 头文件
 * 沿用的误名），而是 crr_10_11 —— Control Role Request 版本选择。
 */
#define CFGR_MASTER_EN		BIT(0)
#define CFGR_CRR_10_11		BIT(1)
#define CFGR_NOARBH		BIT(2)
#define CFGR_RSTPTRN		BIT(3)
#define CFGR_EXITPTRN		BIT(4)
#define CFGR_HKSDAEN		BIT(5)
#define CFGR_HJACK		BIT(7)
#define CFGR_RXFLUSH		BIT(9)
#define CFGR_TXFLUSH		BIT(13)
#define CFGR_TXTHRES		BIT(14)
#define CFGR_SFLUSH		BIT(17)
#define CFGR_SMODE		BIT(18)
#define CFGR_CFLUSH		BIT(21)
#define CFGR_STOP_MODE		BIT(22)

/* SCONFIG */
#define SCONFIG_SLVENA		BIT(0)

/*
 * M_SLAVE_EN (0x16C) —— 驱动里沿用 SCONFIG2 这个旧名，位语义以手册为准：
 *   [4]   s_pattern_delay = "reserved, tie 0"  ← 必须保持 0
 *   [3:2] sda_scl_async   = "reserved, tie 0"
 *   [1]   cf_master_accr    acccr cmd enable
 *   [0]   slave_en          slave clock enable（主控模式下不需要）
 */
#define SCONFIG2_SLAVE_EN		BIT(0)
#define SCONFIG2_CF_MASTER_ACCR		BIT(1)
#define SCONFIG2_S_PATTERN_DELAY	BIT(4)

/* TIMINGR0 */
#define TIMINGR0_SCLH_I2C(x)	(FIELD_PREP(GENMASK(31, 24), (x)))
#define TIMINGR0_SCLL_OD(x)	(FIELD_PREP(GENMASK(23, 16), (x)))
#define TIMINGR0_SCLH_I3C(x)	(FIELD_PREP(GENMASK(15, 8), (x)))
#define TIMINGR0_SCLL_PP(x)	(FIELD_PREP(GENMASK(7, 0), (x)))

/* TIMINGR1 */
#define TIMINGR1_SDA_HD		BIT(28)
#define TIMINGR1_FREE(x)	(FIELD_PREP(GENMASK(22, 16), (x)))
#define TIMINGR1_ASNCR(x)	(FIELD_PREP(GENMASK(9, 8), (x)))
#define TIMINGR1_AVAL(x)	(FIELD_PREP(GENMASK(7, 0), (x)))

/* TIMINGR2 */
#define TIMINGR2_STALL(x)	(FIELD_PREP(GENMASK(15, 8), (x)))
#define TIMINGR2_STALLA		BIT(3)

/* SCAPABILITIES（注意：这是「从机」能力寄存器，MASTER 位指从机兼做主控的能力） */
#define SCAP_DMA		BIT(31)
#define SCAP_INT		BIT(30)
#define SCAP_FIFORX(x)		FIELD_GET(GENMASK(29, 28), (x))
#define SCAP_FIFOTX(x)		FIELD_GET(GENMASK(27, 26), (x))
#define SCAP_MASTER		BIT(9)

/* CFGR 补充位 */
#define CFGR_TSFSET		BIT(30)

/* CR：命令寄存器 */
#define CR_DCNT(x)		FIELD_PREP(GENMASK(15, 0), (x))
#define CR_RNW			BIT(16)
#define CR_ADD(x)		FIELD_PREP(GENMASK(23, 17), (x))
#define CR_CCC(x)		FIELD_PREP(GENMASK(23, 16), (x))
#define CR_MTYPE(x)		FIELD_PREP(GENMASK(30, 27), (x))
#define CR_MEND			BIT(31)

#define MTYPE_PRIVATE		0x2
#define MTYPE_DIRECT		0x3
#define MTYPE_LEGACY_I2C	0x4
#define MTYPE_CCC		0x6

/* SR */
#define SR_XDCNT(x)		FIELD_GET(GENMASK(15, 0), (x))
#define SR_ABT			BIT(17)
#define SR_DIR			BIT(18)

/* EVR：事件寄存器 */
#define EVR_CFEF		BIT(0)
#define EVR_TXFEF		BIT(1)
#define EVR_CFNFF		BIT(2)
#define EVR_CFFF		BIT(6)
#define EVR_TXFF		BIT(7)
#define EVR_SFNEF		BIT(3)
#define EVR_TXFNFF		BIT(4)
#define EVR_RXFNEF		BIT(5)
#define EVR_FCF			BIT(9)
#define EVR_RXTGTENDF		BIT(10)
#define EVR_ERRF		BIT(11)
#define EVR_BUSY		BIT(12)
#define EVR_IBIF		BIT(15)
#define EVR_CRF			BIT(17)
#define EVR_HJF			BIT(19)

/* CEVR：写 1 清对应事件位 */
#define CEVR_CFCF		BIT(9)
#define CEVR_RXTGTEND		BIT(10)
#define CEVR_CERRF		BIT(11)

/* SER：控制器错误详情（位定义来自 261110 寄存器手册） */
#define SER_CODERR		GENMASK(3, 0)
#define SER_PERR		BIT(4)
#define SER_DOVR		BIT(6)
#define SER_COVR		BIT(7)
#define SER_ANACK		BIT(8)
#define SER_DNACK		BIT(9)

/* CODERR 取值 */
#define CODERR_CE1		0x1	/* 总线上数据与预期不符 */
#define CODERR_CE2		0x2	/* 广播地址 0x7E 未被应答（空总线必然如此） */

/* M_RMR（0x164）：IBI 接收信息 */
#define RMR_RADD(x)		FIELD_GET(GENMASK(23, 17), (x))
#define RMR_IBIRDCNT(x)		FIELD_GET(GENMASK(2, 0), (x))

/* M_RIBIDATA（0x15c）：IBI 载荷，最多 4 字节，byte0 为 MDB */
#define APB_I3C_IBI_MAX_PAYLOAD	4

/* M_DEVR1..4：设备地址表（主控模式） */
#define DEVRX_DADDR(x)		FIELD_PREP(GENMASK(7, 1), (x))
#define DEVRX_IBIACK		BIT(16)
#define DEVRX_CRACK		BIT(17)
#define DEVRX_IBI_EN		BIT(18)
#define DEVRX_DIS		BIT(31)
#define APB_I3C_MAX_DEVS	4

/* M_INTR_CLR / M_INTR_RAW 的 IBI 位（与 CEVR 同一寄存器） */
#define INTR_IBI		BIT(15)

/* M_IER：中断使能，位定义与 M_EVR 一一对应 */
#define IER_IBIF		BIT(15)

/* M_DEBUG_REG（0x170）：状态机观察窗口 */
#define M_DEBUG_REG		0x170
#define DBG_FSM(x)		FIELD_GET(GENMASK(4, 0), (x))
#define DBG_SCL_OE		BIT(5)
#define DBG_SDA_OE		BIT(6)
#define DBG_TXNUM_NEED(x)	FIELD_GET(GENMASK(31, 16), (x))

/* 轮询超时上限（微秒）。CCC 走总线，正常应在几十微秒内完成 */
#define APB_I3C_POLL_US		2000

/* 各阶段轮询预算：寄存器就绪类短，整帧类长 */
#define APB_I3C_CF_WAIT_US	(APB_I3C_POLL_US / 5)
#define APB_I3C_CCC_BUDGET_US	(APB_I3C_POLL_US * 20)
#define APB_I3C_DAA_BUDGET_US	(APB_I3C_POLL_US * 50)
#define APB_I3C_MSG_BUDGET_US	(APB_I3C_POLL_US * 50)

/* I3C 时序下限（ns），来源 Zephyr i3c_linkedsemi.c */
#define SCLL_OD_MIN_I3C_NS	200ull
#define SCLH_I3C_MIN_NS		32ull
#define SCLL_PP_MIN_NS		32ull

/* 控制器 FIFO 深度（字节），来源 Zephyr：ControllerTx/RxFifoSize = 16 */
#define APB_I3C_TX_FIFO		16
#define APB_I3C_RX_FIFO		16

/*
 * 内部计数时钟 = FCLK × 2（上下边沿采样）。
 * FCLK 频率拿不到时用下面的模块参数兜底，便于不重建 DT 也能先跑起来。
 */
static unsigned int clock_rate_mhz;
module_param(clock_rate_mhz, uint, 0444);
MODULE_PARM_DESC(clock_rate_mhz,
		 "FCLK rate in MHz if the DT clock is unavailable (0 = use clk framework)");

/*
 * 时序参数：正常由 DT 提供（见 probe 里的 linkedsemi,* 属性），
 * 模块参数只作为缺省/调试兜底，0 表示"未指定"。
 * DT 里 scl-od-hz 给 0 才是"不额外限制"（直接用 I3C 最小低电平）。
 */
static unsigned int scl_i3c_hz;
module_param(scl_i3c_hz, uint, 0444);
MODULE_PARM_DESC(scl_i3c_hz, "override: I3C SDR SCL rate in Hz (0 = DT/default)");

/*
 * 开漏阶段（地址相位）的目标 SCL 速率。
 *
 * TIMINGR0 里 sclh_i3c 由开漏和推挽共用，不能单独只改开漏；降低开漏
 * 频率的做法是保持 sclh_i3c，拉长 scll_od。代价是开漏相位呈"短高长低"
 * 的不对称波形。
 */
static unsigned int scl_od_hz;
module_param(scl_od_hz, uint, 0444);
MODULE_PARM_DESC(scl_od_hz, "override: open-drain phase SCL rate in Hz (0 = DT/default)");

/*
 * I3C 消息的高电平时长（ns）。开漏和推挽共用 sclh_i3c，所以这一个值
 * 同时决定两个阶段的高电平。实现上还会保证占空比不超过 50%（高 ≤ 低）。
 */
static unsigned int sclh_ns;
module_param(sclh_ns, uint, 0444);
MODULE_PARM_DESC(sclh_ns, "override: I3C SCL high time in ns (0 = DT/default)");

/*
 * M_CFG.noarb：置 1 时不在消息前发 0x7E 仲裁头。手册限定"仅在确定
 * 总线上不会有 IBI / 控制器角色请求时使用"。
 */
static bool noarb;
module_param(noarb, bool, 0444);
MODULE_PARM_DESC(noarb, "override: skip the 0x7E arbitrable header (M_CFG.noarb)");

/*
 * 调试逃生口：置 1 时 send_ccc_cmd 直接返回成功，不碰总线。
 * 仅用于 CCC 通路未打通时让 i3c_master_register() 能完成。不可用于真实传输。
 */
static bool skip_ccc;
module_param(skip_ccc, bool, 0444);	/* 只允许 insmod 时指定，防运行时误开 */
MODULE_PARM_DESC(skip_ccc, "debug: pretend CCCs succeed without touching the bus");

struct apb_i3c_master {
	/* 必须内嵌：i3c 核心只认这个子对象，用 container_of 换回外层 */
	struct i3c_master_controller base;

	void __iomem	*regs;
	struct clk	*clk;
	u32		clk_hz;		/* 核心时钟频率，probe 阶段解析一次 */
	int		irq;

	/* 时序策略（DT 优先，模块参数兜底），见 apb_i3c_parse_timing() */
	u32		scl_i3c_hz;
	u32		scl_od_hz;
	u32		sclh_ns;
	bool		noarb;

	/*
	 * 传输串行化锁。
	 * i3c_bus_normaluse_lock() 只保护总线状态，**不保证普通传输串行**
	 * （见 drivers/i3c/master.c 中该函数的文档），内核明确要求 master
	 * 驱动自己加锁。没有这把锁时，两路并发传输会互相 flush FIFO、
	 * 交错写 CR/TDR，产生不可预测的时序。
	 */
	struct mutex	xfer_lock;

	/* IBI：硬件只有 M_DEVR1..4 四个槽位 */
	spinlock_t		ibi_lock;
	struct i3c_dev_desc	*ibi_devs[APB_I3C_MAX_DEVS];
};

static inline struct apb_i3c_master *
to_apb_i3c(struct i3c_master_controller *master)
{
	return container_of(master, struct apb_i3c_master, base);
}

/* ------------------------------------------------------------------ */
/* 时序计算：照搬 Zephyr ls_i3c_cntlr_wave_init()（纯 I3C 总线分支）     */
/* ------------------------------------------------------------------ */

/**
 * apb_i3c_set_timing - 按计数时钟频率算 TIMINGR0/1/2
 * @priv: 控制器
 * @cnt_clk: 内部计数时钟频率（Hz）= FCLK × 2
 *
 * 纯 I3C 总线（无 I2C 兼容设备）分支。I2C 混合场景的 SCLL_OD/SCLH_I2C
 * 计算尚未移植。
 */
static int apb_i3c_set_timing(struct apb_i3c_master *priv, u64 cnt_clk,
			      u32 od_hz, bool quiet)
{
	struct device *dev = priv->base.dev.parent;
	u64 scll_od, sclh_i2c, sclh_i3c, scll_pp;
	u64 min_h, min_od, min_pp;
	u32 tim0, tim1, tim2;

	/* I3C 规定的最小值，换算成"时钟数 - 1" */
	min_h  = DIV_ROUND_UP_ULL(SCLH_I3C_MIN_NS * cnt_clk, 1000000000ull) - 1;
	min_od = DIV_ROUND_UP_ULL(SCLL_OD_MIN_I3C_NS * cnt_clk, 1000000000ull) - 1;
	min_pp = DIV_ROUND_UP_ULL(SCLL_PP_MIN_NS * cnt_clk, 1000000000ull) - 1;

	/*
	 * 高电平：开漏和推挽共用 sclh_i3c，按 sclh_ns 配置（默认 200ns），
	 * 不低于 I3C 最小值。legacy I2C 沿用同一时长。
	 */
	if (priv->sclh_ns)
		sclh_i3c = DIV_ROUND_UP_ULL((u64)priv->sclh_ns * cnt_clk, 1000000000ull) - 1;
	else
		sclh_i3c = min_h;
	if (sclh_i3c < min_h)
		sclh_i3c = min_h;
	sclh_i2c = sclh_i3c;

	/* ---- 开漏阶段低电平 ---- */
	scll_od = 0;
	if (od_hz) {
		u64 period = DIV_ROUND_UP_ULL(cnt_clk, od_hz);

		/*
		 * 占空比 ≤ 50%：高 ≤ 低。高电平占 (sclh_i3c+1) 拍，
		 * 所以周期至少要 2×(sclh_i3c+1) 拍，否则把周期撑大。
		 */
		if (period < 2 * (sclh_i3c + 1))
			period = 2 * (sclh_i3c + 1);
		scll_od = period - sclh_i3c - 2;
	}
	if (scll_od < min_od)
		scll_od = min_od;
	if (scll_od < sclh_i3c)
		scll_od = sclh_i3c;

	/* ---- 推挽阶段低电平 ---- */
	if (!priv->scl_i3c_hz || (u64)priv->scl_i3c_hz > cnt_clk)
		return -EINVAL;
	{
		u64 period = DIV_ROUND_UP_ULL(cnt_clk, priv->scl_i3c_hz);

		if (period < 2 * (sclh_i3c + 1))
			period = 2 * (sclh_i3c + 1);
		scll_pp = period - sclh_i3c - 2;
	}
	if (scll_pp < min_pp)
		scll_pp = min_pp;
	if (scll_pp < sclh_i3c)
		scll_pp = sclh_i3c;

	/*
	 * 四个时段字段都是 8 位，超限会被 FIELD_PREP 静默截断。
	 * 高电平超限属配置错误；低电平超限说明请求的速率超出可编码范围，
	 * 取最大值（最慢可表示速率）并告警——set_speed(SLOW) 就会走到这里。
	 */
	if (sclh_i2c > 0xff || sclh_i3c > 0xff) {
		dev_err(dev,
			"SCL high time overflow (max 255): sclh_i2c=%llu sclh_i3c=%llu\n",
			sclh_i2c, sclh_i3c);
		return -EINVAL;
	}
	if (scll_od > 0xff) {
		if (!quiet)
			dev_warn(dev, "OD low time %llu > 255, clamped\n", scll_od);
		else
			dev_dbg(dev, "OD low time %llu > 255, clamped\n", scll_od);
		scll_od = 0xff;
	}
	if (scll_pp > 0xff) {
		if (!quiet)
			dev_warn(dev, "PP low time %llu > 255, clamped\n", scll_pp);
		else
			dev_dbg(dev, "PP low time %llu > 255, clamped\n", scll_pp);
		scll_pp = 0xff;
	}

	tim0 = TIMINGR0_SCLH_I2C(sclh_i2c) | TIMINGR0_SCLL_OD(scll_od) |
	       TIMINGR0_SCLH_I3C(sclh_i3c) | TIMINGR0_SCLL_PP(scll_pp);

	/*
	 * FREE 在 Zephyr 侧直接写 0x7f（而不是按公式算），保持一致。
	 * SDA_HD 以 100MHz 计数时钟为界：>=100MHz 取 1，否则 0。
	 * AVAL = ceil(1us 内的计数时钟数) - 1。
	 */
	{
		/* AVAL 也是 8 位：1us 对应的计数时钟数，超 256 就没法编码 */
		u64 aval = DIV_ROUND_UP_ULL(1000ull * cnt_clk, 1000000000ull) - 1;

		if (aval > 0xff) {
			dev_err(dev, "AVAL overflow: %llu (max 255) at %lluHz\n",
				aval, cnt_clk);
			return -EINVAL;
		}
		tim1 = TIMINGR1_FREE(0x7f) | TIMINGR1_ASNCR(0) | TIMINGR1_AVAL(aval);
	}
	if (cnt_clk >= 100000000ull)
		tim1 |= TIMINGR1_SDA_HD;

	tim2 = TIMINGR2_STALL(2) | TIMINGR2_STALLA;

	writel(tim0, priv->regs + I3C_TIMINGR0);
	writel(tim1, priv->regs + I3C_TIMINGR1);
	writel(tim2, priv->regs + I3C_TIMINGR2);

	dev_dbg(dev,
		"timing: cnt_clk=%llu TIMINGR0=0x%08x TIMINGR1=0x%08x TIMINGR2=0x%08x\n",
		cnt_clk, tim0, tim1, tim2);

	if (!quiet)
		dev_info(dev, "timing: OD=%lluHz PP=%lluHz TIMINGR0=0x%08x\n",
			 div_u64(cnt_clk, (u32)(scll_od + sclh_i3c + 2)),
			 div_u64(cnt_clk, (u32)(scll_pp + sclh_i3c + 2)),
			 tim0);

	return 0;
}

/* ------------------------------------------------------------------ */
/* i3c_master_controller_ops                                          */
/* ------------------------------------------------------------------ */

#define APB_I3C_DEFAULT_SCL_I3C_HZ	12500000u
#define APB_I3C_DEFAULT_SCL_OD_HZ	400000u
#define APB_I3C_DEFAULT_SCLH_NS		200u
#define APB_I3C_SLOW_OD_HZ		100000u

/**
 * apb_i3c_parse_timing - 解析时序参数：DT 优先，模块参数非 0 时覆盖
 *
 * DT 属性：linkedsemi,scl-i3c-hz / scl-od-hz / sclh-ns / noarb。
 * scl-od-hz 在 DT 里给 0 表示"不额外限制开漏低电平"。
 */
static void apb_i3c_parse_timing(struct apb_i3c_master *priv, struct device *dev)
{
	u32 v;

	priv->scl_i3c_hz = APB_I3C_DEFAULT_SCL_I3C_HZ;
	if (!device_property_read_u32(dev, "i3c-scl-hz", &v) && v)
		priv->scl_i3c_hz = v;
	else if (!device_property_read_u32(dev, "linkedsemi,scl-i3c-hz", &v) && v)
		priv->scl_i3c_hz = v;
	if (scl_i3c_hz)
		priv->scl_i3c_hz = scl_i3c_hz;

	priv->scl_od_hz = APB_I3C_DEFAULT_SCL_OD_HZ;
	if (!device_property_read_u32(dev, "linkedsemi,scl-od-hz", &v))
		priv->scl_od_hz = v;
	if (scl_od_hz)
		priv->scl_od_hz = scl_od_hz;

	priv->sclh_ns = APB_I3C_DEFAULT_SCLH_NS;
	if (!device_property_read_u32(dev, "linkedsemi,sclh-ns", &v) && v)
		priv->sclh_ns = v;
	if (sclh_ns)
		priv->sclh_ns = sclh_ns;

	priv->noarb = device_property_read_bool(dev, "linkedsemi,noarb") || noarb;

	dev_dbg(dev, "timing cfg: scl_i3c=%uHz scl_od=%uHz sclh=%uns noarb=%d\n",
		priv->scl_i3c_hz, priv->scl_od_hz, priv->sclh_ns, priv->noarb);
}

/*
 * 控制器基础配置：CFGR 的 FIFO/模式位 + 关闭从机功能。
 * 不含 MASTER_EN，调用方决定何时使能主控。
 * 软复位（翻转 MASTER_EN）后也用它恢复配置。
 */
static void apb_i3c_hw_config(struct apb_i3c_master *priv)
{
	u32 val;

	val = readl(priv->regs + I3C_CFGR);
	val |= CFGR_TXTHRES | CFGR_EXITPTRN | CFGR_RSTPTRN;
	val &= ~(CFGR_SMODE | CFGR_CRR_10_11);	/* 普通模式 + CRR 1.0 */
	if (priv->noarb)
		val |= CFGR_NOARBH;
	else
		val &= ~CFGR_NOARBH;
	writel(val, priv->regs + I3C_CFGR);

	/*
	 * M_SLAVE_EN(0x16C)：主控模式下不启用从机功能。
	 * 手册明确 s_pattern_delay(bit4) 为 "reserved, tie 0"，绝不能置 1。
	 */
	val = readl(priv->regs + I3C_SCONFIG2);
	val &= ~(SCONFIG2_SLAVE_EN | SCONFIG2_S_PATTERN_DELAY);
	writel(val, priv->regs + I3C_SCONFIG2);

	val = readl(priv->regs + I3C_SCONFIG);
	val &= ~SCONFIG_SLVENA;
	writel(val, priv->regs + I3C_SCONFIG);
}

static int apb_i3c_bus_init(struct i3c_master_controller *master)
{
	struct apb_i3c_master *priv = to_apb_i3c(master);
	struct device *dev = master->dev.parent;
	struct i3c_device_info info = { };
	u64 cnt_clk;
	u32 val;
	int ret;

	/* 内部计数时钟 = 核心时钟 × 2（上下边沿采样）；频率已在 probe 解析 */
	cnt_clk = (u64)priv->clk_hz * 2;

	apb_i3c_parse_timing(priv, dev);

	/* 先读能力寄存器，确认 0x42000000 真的有 IP 应答 */
	val = readl(priv->regs + I3C_SCAPABILITIES);
	if (val == 0 || val == 0xffffffff) {
		dev_err(dev, "invalid SCAPABILITIES=0x%08x, no IP at this address\n",
			val);
		return -ENODEV;
	}
	dev_info(dev, "SCAPABILITIES=0x%08x master_cap=%u int_cap=%u fifo_tx=%u fifo_rx=%u\n",
		 val, !!(val & SCAP_MASTER), !!(val & SCAP_INT),
		 (u32)SCAP_FIFOTX(val), (u32)SCAP_FIFORX(val));

	apb_i3c_hw_config(priv);

	ret = apb_i3c_set_timing(priv, cnt_clk, priv->scl_od_hz, false);
	if (ret)
		return ret;

	/*
	 * 给 master 自己取一个动态地址。
	 * 不能直接填 0：i3c_master_set_info() 会先用 i3c_bus_dev_addr_is_avail()
	 * 校验 dyn_addr，非法地址直接返回 -EINVAL。
	 */
	ret = i3c_master_get_free_addr(master, 0);
	if (ret < 0)
		return ret;

	info.dyn_addr = ret;

	/*
	 * 本控制器不提供设备角色寄存器：master 既无 HDR、也不参与 IBI/热加入，
	 * 故 bcr/dcr/pid 填 0（bcr 若置 I3C_BCR_HDR_CAP 必须同时填 hdr_cap）。
	 */
	info.bcr = 0;
	info.dcr = 0;
	info.pid = 0;

	/*
	 * 关键一步：不调它，核心在 bus_init 返回后会检查 master->this，
	 * 为空就直接报 "master_set_info() was not called in ->bus_init()"
	 * 并返回 -EINVAL。
	 */
	ret = i3c_master_set_info(master, &info);
	if (ret)
		return ret;

	/*
	 * 最后才使能主控：bus_init 失败时核心不会调用 bus_cleanup，
	 * 提前使能会把 MASTER_EN=1 的控制器留在总线上。
	 */
	val = readl(priv->regs + I3C_CFGR);
	writel(val | CFGR_MASTER_EN, priv->regs + I3C_CFGR);

	dev_info(dev, "bus_init done, master addr=0x%02x, master_en=1\n",
		 info.dyn_addr);

	return 0;
}

static void apb_i3c_bus_cleanup(struct i3c_master_controller *master)
{
	struct apb_i3c_master *priv = to_apb_i3c(master);

	/* 关主控，避免卸模块后总线仍被本控制器驱动 */
	writel(readl(priv->regs + I3C_CFGR) & ~CFGR_MASTER_EN,
	       priv->regs + I3C_CFGR);

	dev_info(master->dev.parent, "bus_cleanup, master_en=0\n");
}

/**
 * apb_i3c_set_speed - 核心在广播首个地址前把总线切到慢速开漏
 *
 * 只影响开漏阶段（scll_od），推挽参数不变。慢速用于让 I2C 模式设备
 * 关掉尖峰滤波器，是 RSTDAA/ENTDAA 之前的规范动作。
 */
static int apb_i3c_set_speed(struct i3c_master_controller *master,
			     enum i3c_open_drain_speed speed)
{
	struct apb_i3c_master *priv = to_apb_i3c(master);
	bool slow = (speed == I3C_OPEN_DRAIN_SLOW_SPEED);
	u32 od_hz = slow ? APB_I3C_SLOW_OD_HZ : priv->scl_od_hz;
	int ret;

	ret = apb_i3c_set_timing(priv, (u64)priv->clk_hz * 2, od_hz, true);
	if (ret)
		return ret;

	/*
	 * 只在总线初始化阶段调用，打印不影响任何帧的时序。
	 * 现场无示波器时，用这行 + TIMINGR0 反算确认慢速开漏已生效
	 * （请求速率超出 8 位字段时会被钳到可表示的最慢值）。
	 */
	dev_info(master->dev.parent,
		 "set_speed %s: OD target %uHz TIMINGR0=0x%08x\n",
		 slow ? "slow" : "normal", od_hz,
		 readl(priv->regs + I3C_TIMINGR0));

	return 0;
}

/* 定义在传输原语之后（需要用到 wait/read 辅助函数） */
static int apb_i3c_do_daa(struct i3c_master_controller *master);

/* ------------------------------------------------------------------ */
/* 传输原语（轮询实现）                                                */
/* ops 回调在 I3C 总线维护锁下调用 → 不能睡眠，只能用 udelay 轮询       */
/* ------------------------------------------------------------------ */

static int apb_i3c_wait_evr(struct apb_i3c_master *priv, u32 mask, u32 want,
			    unsigned int timeout_us)
{
	unsigned int i;

	for (i = 0; i < timeout_us; i++) {
		if ((readl(priv->regs + I3C_EVR) & mask) == want)
			return 0;
		udelay(1);
	}
	return -ETIMEDOUT;
}

/**
 * apb_i3c_wait_cf_empty - 等控制字 FIFO 可写
 *
 * 用 CFEF（空）而不是 CFNFF（未满）作判据：本 IP 上标称 "Not Full" 的位
 * 与命名不符，CFEF 才是可靠信号。需要写 CR 的时点 FIFO 必定为空，
 * 因此这个更强的条件总是成立。
 */
static int apb_i3c_wait_cf_empty(struct apb_i3c_master *priv,
				 unsigned int timeout_us)
{
	return apb_i3c_wait_evr(priv, EVR_CFEF, EVR_CFEF, timeout_us);
}

/**
 * apb_i3c_prefill_tx - 预填 TX-FIFO，最多到 FIFO 满
 * @priv: 控制器
 * @data: 数据
 * @len:  数据长度
 * @max:  本次最多预填多少字节（通常为 FIFO 深度）
 *
 * 用 TXFF（FIFO 满）判空余，**不能**用 TXFNFF：手册里 TXFNFF 是
 * "现在该写一个数据了"的握手位，空闲/帧未开始时为 0，不代表有空间。
 * 链式传输时上一消息的数据可能还在 FIFO 里，无脑按深度写会溢出
 * （SER.DOVR）。
 *
 * 返回实际写入的字节数。
 */
static unsigned int apb_i3c_prefill_tx(struct apb_i3c_master *priv,
				       const u8 *data, unsigned int len,
				       unsigned int max)
{
	unsigned int n = 0;

	while (data && n < len && n < max) {
		if (readl(priv->regs + I3C_EVR) & EVR_TXFF)
			break;
		writel(data[n++], priv->regs + I3C_TDR);
	}
	return n;
}

/**
 * apb_i3c_xfer_reset - 清残留标志并冲空各 FIFO
 * @priv: 控制器
 *
 * 上一帧的 FCF/ERRF 可能因跨时钟域同步滞后残留到下一帧，被轮询误判成
 * "本帧已完成"。所以每次传输前必须清干净，否则会把 FIFO 在活动帧期间
 * 冲掉。
 */
static void apb_i3c_xfer_reset(struct apb_i3c_master *priv)
{
	unsigned int i;
	u32 evr, cfgr;

	/* 等总线空闲；超时则软复位主控（关再开 MASTER_EN） */
	for (i = 0; i < APB_I3C_POLL_US; i++) {
		if (!(readl(priv->regs + I3C_EVR) & EVR_BUSY))
			break;
		udelay(1);
	}
	if (i == APB_I3C_POLL_US) {
		cfgr = readl(priv->regs + I3C_CFGR);
		writel(cfgr & ~CFGR_MASTER_EN, priv->regs + I3C_CFGR);

		/*
		 * 手册未说明 MASTER_EN 的关/开是否会连带复位 CFGR/时序。
		 * 重编程一遍是幂等的；若硬件确实不复位，也不会有副作用。
		 */
		apb_i3c_hw_config(priv);
		apb_i3c_set_timing(priv, (u64)priv->clk_hz * 2,
				   priv->scl_od_hz, true);
		writel(readl(priv->regs + I3C_CFGR) | CFGR_MASTER_EN,
		       priv->regs + I3C_CFGR);
	}

	for (i = 0; i < APB_I3C_POLL_US; i++) {
		evr = readl(priv->regs + I3C_EVR);
		if (!(evr & (EVR_FCF | EVR_RXTGTENDF | EVR_ERRF)))
			break;
		if (evr & EVR_FCF)
			writel(CEVR_CFCF, priv->regs + I3C_CEVR);
		if (evr & EVR_RXTGTENDF)
			writel(CEVR_RXTGTEND, priv->regs + I3C_CEVR);
		if (evr & EVR_ERRF)
			writel(CEVR_CERRF, priv->regs + I3C_CEVR);
		udelay(1);
	}

	writel(readl(priv->regs + I3C_CFGR) | CFGR_SFLUSH, priv->regs + I3C_CFGR);

	for (i = 0; i < APB_I3C_POLL_US; i++) {
		if (!(readl(priv->regs + I3C_EVR) & EVR_RXFNEF))
			break;
		writel(readl(priv->regs + I3C_CFGR) | CFGR_RXFLUSH,
		       priv->regs + I3C_CFGR);
		udelay(1);
	}
	for (i = 0; i < APB_I3C_POLL_US &&
	     (readl(priv->regs + I3C_EVR) & EVR_RXFNEF); i++)
		(void)readl(priv->regs + I3C_RDR);

	for (i = 0; i < APB_I3C_POLL_US; i++) {
		if (readl(priv->regs + I3C_EVR) & EVR_TXFEF)
			break;
		writel(readl(priv->regs + I3C_CFGR) | CFGR_TXFLUSH,
		       priv->regs + I3C_CFGR);
		udelay(1);
	}

	for (i = 0; i < APB_I3C_POLL_US; i++) {
		if (readl(priv->regs + I3C_EVR) & EVR_CFEF)
			break;
		writel(readl(priv->regs + I3C_CFGR) | CFGR_CFLUSH,
		       priv->regs + I3C_CFGR);
		udelay(1);
	}
}

/* PERR 的协议错误码，见手册 M_SER.coderr */
static const char *apb_i3c_ce_str(u32 coderr)
{
	switch (coderr) {
	case 0:
		return "CE0(illegally formatted CCC)";
	case 1:
		return "CE1(bus data differs from expected)";
	case 2:
		return "CE2(broadcast address NACK, likely empty bus)";
	case 3:
		return "CE3(controller-role handoff failed)";
	case 8:
		return "CE4(no STOP detected)";
	default:
		return "CE?(reserved)";
	}
}

/**
 * apb_i3c_report_error - 把 M_SER/M_SR 翻译成可读的错误描述
 * @priv: 控制器
 * @id:   出错消息里 I3C_CR[23:16] 的地址/CCC 字节
 *
 * 只在帧已失败后调用。SER 的 COVR/DOVR 一个位同时表示发送侧和接收侧
 * 两种错误，方向按 M_SR.dir 判定：
 *   COVR = C-FIFO underrun（写侧）或 S-FIFO overrun（读侧）
 *   DOVR = TX-FIFO underrun（写侧）或 RX-FIFO overrun（读侧）
 */
static void apb_i3c_report_error(struct apb_i3c_master *priv, u8 id)
{
	struct device *dev = priv->base.dev.parent;
	u32 ser = readl(priv->regs + I3C_SER);
	u32 sr = readl(priv->regs + I3C_SR);
	bool rd = sr & SR_DIR;
	char desc[192];
	int n = 0;

	if (ser & SER_ANACK)
		n += scnprintf(desc + n, sizeof(desc) - n,
			       "ANACK(address 0x%02x not acknowledged) ", id & 0x7f);
	if (ser & SER_DNACK)
		n += scnprintf(desc + n, sizeof(desc) - n,
			       "DNACK(data byte not acknowledged) ");
	if (ser & SER_COVR)
		n += scnprintf(desc + n, sizeof(desc) - n, "COVR(%s) ",
			       rd ? "S-FIFO overrun"
				  : "C-FIFO underrun: no control word when a restart was due");
	if (ser & SER_DOVR)
		n += scnprintf(desc + n, sizeof(desc) - n, "DOVR(%s) ",
			       rd ? "RX-FIFO overrun"
				  : "TX-FIFO underrun: no data byte when one was due");
	if (ser & SER_PERR)
		n += scnprintf(desc + n, sizeof(desc) - n, "PERR:%s ",
			       apb_i3c_ce_str(FIELD_GET(SER_CODERR, ser)));
	if (!n)
		scnprintf(desc, sizeof(desc), "unknown");

	dev_err(dev,
		"id=0x%02x bus error SER=0x%08x: %s(SR: mid=%u dir=%s%s xdcnt=%u)\n",
		id, ser, desc,
		(u32)FIELD_GET(GENMASK(31, 24), sr), rd ? "read" : "write",
		(sr & SR_ABT) ? " abt=target-ended-read" : "",
		(u32)FIELD_GET(GENMASK(15, 0), sr));
}

/**
 * apb_i3c_broadcast_ccc - 发一条广播 CCC
 * @priv: 控制器
 * @id: CCC 命令码
 * @data: 附加数据（可为 NULL）
 * @len: 附加数据长度
 *
 * 时序来自 Zephyr ls_i3c_do_ccc() 的广播分支：
 *   1. 冲 FIFO + 清标志
 *   2. CFGR.TSFSET 触发硬件进入可收控制字状态
 *   3. 等 EVR.CFNFF（控制 FIFO 非满）再写 CR
 *   4. 边喂数据（等 TXFNFF）边等 FCF/ERRF
 */
static int apb_i3c_broadcast_ccc(struct apb_i3c_master *priv, u8 id,
				 const u8 *data, u16 len)
{
	struct device *dev = priv->base.dev.parent;
	unsigned int i = 0, us;
	u32 evr;
	int ret;

	apb_i3c_xfer_reset(priv);

	/*
	 * 注意：从写 CR 到喂数据之间**不能有任何慢操作**（尤其 dev_info）。
	 * 串口打一行约 1ms，而硬件约 100us 就判 TX underrun。
	 * 因此数据一律预填，且本条路径上的诊断日志全部用 dev_dbg。
	 */
	dev_dbg(dev, "CCC[0x%02x]: after reset EVR=0x%08x CFGR=0x%08x\n",
		id, readl(priv->regs + I3C_EVR), readl(priv->regs + I3C_CFGR));

	writel(readl(priv->regs + I3C_CFGR) | CFGR_TSFSET, priv->regs + I3C_CFGR);

	/* 等控制字 FIFO 可写（判据见 apb_i3c_wait_cf_empty） */
	ret = apb_i3c_wait_cf_empty(priv, APB_I3C_CF_WAIT_US);
	dev_dbg(dev, "CCC[0x%02x]: after TSFSET EVR=0x%08x (wait_cfef=%d)\n",
		id, readl(priv->regs + I3C_EVR), ret);

	/*
	 * 先把数据推进 TX-FIFO，再写 CR。
	 * 写 CR 的瞬间帧就开始；那一刻 FIFO 若为空，硬件立即报
	 * TX-FIFO underrun（SER.dovr）。"先写 CR 再喂数据"的写法即使在
	 * 400~500 kHz 也来不及，必须预填。
	 */
	/* 先填到 FIFO 满，超出的部分由后面的续喂循环补 */
	i = apb_i3c_prefill_tx(priv, data, len, APB_I3C_TX_FIFO);

	writel(CR_CCC(id) | CR_DCNT(len) | CR_MTYPE(MTYPE_CCC) | CR_MEND,
	       priv->regs + I3C_CR);

	dev_dbg(dev, "CCC[0x%02x]: after CR write EVR=0x%08x (prefilled=%u)\n",
		id, readl(priv->regs + I3C_EVR), i);

	for (us = 0; us < APB_I3C_POLL_US; us++) {
		evr = readl(priv->regs + I3C_EVR);

		if ((evr & EVR_TXFEF) && i < len) {
			/*
			 * 必须用 32 位写：M_WDATA(0x94) 是 32 位寄存器，APB 桥只支持
			 * 32 位访问。用 writeb 写入会被丢弃，硬件发数据时 TX-FIFO 仍是
			 * 空的，触发 SER.dovr（TX underrun）。
			 */
			writel(data[i++], priv->regs + I3C_TDR);
			continue;
		}

		if (evr & (EVR_FCF | EVR_ERRF))
			break;

		udelay(1);
	}

	if (i < len)
		dev_dbg(dev, "CCC[0x%02x]: only %u/%u bytes fed\n", id, i, len);

	evr = readl(priv->regs + I3C_EVR);

	if (evr & EVR_ERRF) {
		apb_i3c_report_error(priv, id);
		return -EIO;
	}
	if (!(evr & EVR_FCF)) {
		dev_err(dev, "CCC[0x%02x]: frame-complete timeout (EVR=0x%08x CFGR=0x%08x SR=0x%08x)\n",
			id, evr, readl(priv->regs + I3C_CFGR),
			readl(priv->regs + I3C_SR));
		return -ETIMEDOUT;
	}

	return 0;
}

/**
 * apb_i3c_read_bytes - 从 RX-FIFO 读 n 个字节（轮询，有界）
 */
static int apb_i3c_read_bytes(struct apb_i3c_master *priv, u8 *buf, int n)
{
	unsigned int i, us;

	for (i = 0; i < n; i++) {
		for (us = 0; us < APB_I3C_POLL_US; us++) {
			if (readl(priv->regs + I3C_EVR) & EVR_RXFNEF)
				break;
			udelay(1);
		}
		if (us >= APB_I3C_POLL_US)
			return -ETIMEDOUT;
		buf[i] = readl(priv->regs + I3C_RDR);
	}
	return 0;
}

/**
 * apb_i3c_do_daa - ENTDAA 动态地址分配
 *
 * 顺序照上游（cdns）的做法：
 *   1. 只发 ENTDAA 一条广播 CCC(0x07)，期间收集每个设备的 PID/BCR/DCR
 *      并回写分配的动态地址（I3C 规范要求地址左移一位）
 *   2. **帧结束之后**再逐个 i3c_master_add_i3c_dev_locked() —— 那个函数会
 *      发 GETPID/GETBCR/GETDCR，插在 DAA 帧里会破坏协议
 *
 * 空总线（没有设备应答）视为成功、枚举 0 个，不能返回错误，否则
 * i3c_master_register() 会被判失败。
 */
static int apb_i3c_do_daa(struct i3c_master_controller *master)
{
	struct apb_i3c_master *priv = to_apb_i3c(master);
	struct device *dev = master->dev.parent;
	u8 addrs[16];			/* DAA 发现的目标（与 DEVR 槽位无关） */
	u8 info[16][8];			/* 每个设备的 PID+BCR+DCR，帧结束后再打印 */
	u8 buf[8];
	int naddr = 0;
	unsigned int us, i;
	unsigned int budget = APB_I3C_DAA_BUDGET_US;
	u8 last_addr = 0;
	u32 evr;
	int ret = 0, err = 0, addr;
	bool bus_err = false, timed_out = false;

	mutex_lock(&priv->xfer_lock);

	apb_i3c_xfer_reset(priv);
	writel(readl(priv->regs + I3C_CFGR) | CFGR_TSFSET, priv->regs + I3C_CFGR);

	ret = apb_i3c_wait_cf_empty(priv, APB_I3C_CF_WAIT_US);
	if (ret) {
		mutex_unlock(&priv->xfer_lock);
		dev_err(dev, "DAA: control FIFO not ready after TSFSET\n");
		return ret;
	}

	/* ENTDAA = 广播 CCC 0x07，无附加数据 */
	writel(CR_CCC(0x07) | CR_MTYPE(MTYPE_CCC) | CR_MEND,
	       priv->regs + I3C_CR);

	for (us = 0; us < budget; us++) {
		evr = readl(priv->regs + I3C_EVR);

		if (evr & EVR_ERRF) {
			bus_err = true;
			break;
		}
		if (evr & EVR_FCF)
			break;

		if (!(evr & EVR_RXFNEF) || naddr >= (int)ARRAY_SIZE(addrs)) {
			udelay(1);
			continue;
		}

		/* 每个设备返回 8 字节：PID[5:0] + BCR + DCR */
		if (apb_i3c_read_bytes(priv, buf, 8)) {
			dev_err(dev, "DAA: RX timeout while reading PID\n");
			err = -ETIMEDOUT;
			break;
		}

		/*
		 * 从上一个地址之后继续找。DAA 帧期间核心还没把地址槽位标记
		 * 为占用（那发生在帧结束后的 add_i3c_dev_locked() 里），
		 * 若每次都从 0 开始，多个从机会拿到同一个动态地址。
		 */
		addr = i3c_master_get_free_addr(master, last_addr + 1);
		if (addr < 0) {
			dev_err(dev, "DAA: no free dynamic address\n");
			err = addr;
			break;
		}
		last_addr = addr;

		/*
		 * 回写分配的动态地址，7 位地址放在 bit7:1。
		 * bit0 是地址奇偶位；本控制器在 DAA 期间自行生成/忽略该位，
		 * 写 0 即可。若换成要求软件给奇校验位的 RTL，在此补上。
		 */
		if (apb_i3c_wait_evr(priv, EVR_TXFEF, EVR_TXFEF,
				     APB_I3C_POLL_US)) {
			dev_err(dev, "DAA: TX not ready to send address\n");
			err = -ETIMEDOUT;
			break;
		}
		writel((u32)addr << 1, priv->regs + I3C_TDR);

		/*
		 * 帧内绝不能打印：串口一行约 1ms，而 I3C 的超时是 100us 级。
		 * 先把结果存下来，帧结束再统一输出。
		 */
		memcpy(info[naddr], buf, sizeof(info[naddr]));
		addrs[naddr++] = addr;
	}

	if (us >= budget && !(readl(priv->regs + I3C_EVR) & (EVR_FCF | EVR_ERRF)))
		timed_out = true;

	mutex_unlock(&priv->xfer_lock);

	/* 帧已结束，错误现象此时才可安全打印 */
	if (bus_err)
		apb_i3c_report_error(priv, 0x07);

	/* 帧中途的致命错误优先返回，不要被后续 add 的返回值覆盖 */
	if (err)
		return err;

	/* 帧已结束，此时才允许打印 */
	for (i = 0; i < (unsigned int)naddr; i++)
		dev_info(dev,
			 "DAA: pid=0x%02x%02x%02x%02x%02x%02x bcr=0x%02x dcr=0x%02x -> addr=0x%02x\n",
			 info[i][0], info[i][1], info[i][2], info[i][3],
			 info[i][4], info[i][5], info[i][6], info[i][7],
			 addrs[i]);

	if (!naddr) {
		u32 ser = readl(priv->regs + I3C_SER);

		/*
		 * 只有 CE2（广播地址 0x7E 仲裁头无应答）才是"总线上没有设备"
		 * 的正常表现。CE1（数据校验错）、CE4（等不到 STOP）等都是
		 * 真实故障，不能当成空总线吞掉。
		 */
		if ((ser & SER_PERR) && FIELD_GET(SER_CODERR, ser) == CODERR_CE2) {
			dev_info(dev, "DAA: no device on bus (CE2)\n");
			return 0;
		}
		if (timed_out) {
			dev_err(dev, "DAA: no response within %uus (EVR=0x%08x)\n",
				budget, readl(priv->regs + I3C_EVR));
			return -ETIMEDOUT;
		}
		if (bus_err)		/* 上面已打印过 */
			return -EIO;
		if (ser) {
			apb_i3c_report_error(priv, 0x07);
			return -EIO;
		}
	}

	/*
	 * 帧已结束，此时才能安全地发 GETPID/GETBCR/GETDCR 建链。
	 */
	for (i = 0; i < (unsigned int)naddr; i++) {
		ret = i3c_master_add_i3c_dev_locked(master, addrs[i]);
		if (ret) {
			/*
			 * 不中断：该设备可能已被 DT 节点通过 SETDASA
			 * 提前建链，重复添加会失败，其余设备仍要继续。
			 */
			dev_warn(dev, "DAA: add dev 0x%02x failed: %d (忽略，继续)\n",
				 addrs[i], ret);
		}
	}

	return 0;
}

/**
 * apb_i3c_direct_ccc - 发一条直连 CCC（两条消息）
 * @priv: 控制器
 * @id:   CCC 码（含 bit7=1，表示直连）
 * @addr: 目标动态地址
 * @rnw:  true=读
 * @data: 写时为源数据；读时为接收缓冲
 * @len:  数据长度
 *
 * 硬件要求拆成两条消息，靠 repeated START 串起来：
 *   ① MTYPE=0110(CCC)，CCC[7]=1，DCNT=0，MEND=0 → 以 Sr 结束
 *   ② MTYPE=0011(direct)，ADD/RNW/DCNT，MEND=1 → 以 P 结束
 * 直连 CCC 的 payload（SETDASA 的新地址、ENEC 的事件位、GETPID 的返回值）
 * 全部属于第二段，在目标地址之后收发；第一段只有 CCC 码本身。
 */
static int apb_i3c_direct_ccc(struct apb_i3c_master *priv, u8 id, u8 addr,
			      bool rnw, u8 *data, u16 len)
{
	struct device *dev = priv->base.dev.parent;
	unsigned int tx, rx, us;
	unsigned int budget = APB_I3C_CCC_BUDGET_US;
	u32 evr;
	int ret;

	apb_i3c_xfer_reset(priv);
	writel(readl(priv->regs + I3C_CFGR) | CFGR_TSFSET, priv->regs + I3C_CFGR);

	/* ---- 第一段：CCC 码（直连 CCC 的 payload 不在这一段） ---- */
	ret = apb_i3c_wait_cf_empty(priv, APB_I3C_CF_WAIT_US);
	if (ret) {
		dev_err(dev, "CCC[0x%02x]: seg1 control FIFO timeout (EVR=0x%08x)\n",
			id, readl(priv->regs + I3C_EVR));
		return ret;
	}

	/* MEND=0 → 这一条以 repeated START 结束 */
	writel(CR_CCC(id | 0x80) | CR_DCNT(0) | CR_MTYPE(MTYPE_CCC),
	       priv->regs + I3C_CR);

	/* ---- 第二段：目标地址 + 数据 ---- */
	ret = apb_i3c_wait_cf_empty(priv, APB_I3C_CF_WAIT_US);
	if (ret) {
		dev_err(dev, "CCC[0x%02x]: seg2 control FIFO timeout (EVR=0x%08x)\n",
			id, readl(priv->regs + I3C_EVR));
		return ret;
	}

	/*
	 * 写类直连 CCC 的 payload 在目标地址之后发送。放进第一段会让目标
	 * 提前按 CCC 数据行动（SETDASA 会在寻址到它之前就切换地址），
	 * 第二段再寻址旧地址必然 NACK。
	 *
	 * 写 CR 的瞬间帧就启动，所以先把数据填进 TX-FIFO，超过深度的部分
	 * 在帧内续喂。
	 */
	tx = rnw ? 0 : apb_i3c_prefill_tx(priv, data, len, APB_I3C_TX_FIFO);

	writel(CR_ADD(addr) | (rnw ? CR_RNW : 0) | CR_DCNT(len) |
	       CR_MTYPE(MTYPE_DIRECT) | CR_MEND, priv->regs + I3C_CR);

	for (rx = 0, us = 0; us < budget; us++) {
		evr = readl(priv->regs + I3C_EVR);

		if (rnw) {
			if (rx < len && (evr & EVR_RXFNEF)) {
				data[rx++] = readl(priv->regs + I3C_RDR);
				continue;
			}
		} else if (tx < len && (evr & EVR_TXFEF)) {
			writel(data[tx++], priv->regs + I3C_TDR);
			continue;
		}

		if (evr & EVR_ERRF) {
			apb_i3c_report_error(priv, id);
			return -EIO;
		}
		if (evr & EVR_FCF)
			break;
		udelay(1);
	}
	if (us >= budget) {
		dev_err(dev, "CCC[0x%02x]: seg2 timeout (tx=%u rx=%u/%u EVR=0x%08x)\n",
			id, tx, rx, len, evr);
		return -ETIMEDOUT;
	}

	/* 帧末最后几个字节可能晚于 FCF 落地，补收 */
	for (us = 0; rnw && rx < len && us < 64; us++) {
		if (!(readl(priv->regs + I3C_EVR) & EVR_RXFNEF))
			break;
		data[rx++] = readl(priv->regs + I3C_RDR);
	}

	if (rnw && rx < len) {
		dev_warn(dev, "CCC[0x%02x]: short read %u/%u\n", id, rx, len);
		return -EIO;
	}

	return 0;
}

static int apb_i3c_send_ccc_cmd(struct i3c_master_controller *master,
				struct i3c_ccc_cmd *cmd)
{
	struct apb_i3c_master *priv = to_apb_i3c(master);
	struct i3c_ccc_cmd_dest *dest;
	u32 ser;
	int ret;

	if (cmd->ndests != 1)
		return -EOPNOTSUPP;

	dest = &cmd->dests[0];

	if (skip_ccc) {
		dev_info(master->dev.parent, "CCC[0x%02x] skipped (skip_ccc=1)\n",
			 cmd->id);
		return 0;
	}

	/*
	 * 传输串行化：普通传输不保证串行（见结构体注释）。
	 * SER 必须在锁内读：并发传输会改写它。
	 */
	if (dest->addr != I3C_BROADCAST_ADDR) {
		mutex_lock(&priv->xfer_lock);
		ret = apb_i3c_direct_ccc(priv, cmd->id, dest->addr, cmd->rnw,
					 dest->payload.data, dest->payload.len);
		ser = readl(priv->regs + I3C_SER);
		mutex_unlock(&priv->xfer_lock);
	} else {
		mutex_lock(&priv->xfer_lock);
		ret = apb_i3c_broadcast_ccc(priv, cmd->id, dest->payload.data,
					    dest->payload.len);
		ser = readl(priv->regs + I3C_SER);
		mutex_unlock(&priv->xfer_lock);
	}

	if (ret) {
		/*
		 * 把硬件错误翻译成 I3C 协议错误码：
		 *   CE2 = 广播地址(0x7E 仲裁头)未被应答 —— 总线上没有从机时必然发生。
		 *         I3C 核心在 RSTDAA/DISEC 路径上明确容忍 I3C_ERROR_M2，
		 *         所以必须翻译，否则空总线会被当成注册失败。
		 *   ANACK = 目标地址未被应答 → M1。
		 */
		if ((ser & SER_PERR) &&
		    FIELD_GET(SER_CODERR, ser) == CODERR_CE2)
			cmd->err = I3C_ERROR_M2;
		else if (ser & SER_ANACK)
			cmd->err = I3C_ERROR_M1;
		else
			cmd->err = I3C_ERROR_UNKNOWN;
	}

	if (ret)
		dev_err(master->dev.parent,
			"CCC[0x%02x] %s addr=0x%02x rnw=%u len=%u FAILED (err=%d SER=0x%08x)\n",
			cmd->id, dest->addr == I3C_BROADCAST_ADDR ? "bcast" : "direct",
			dest->addr, cmd->rnw, dest->payload.len,
			cmd->err, ser);
	else
		dev_dbg(master->dev.parent,
			"CCC[0x%02x] %s addr=0x%02x rnw=%u len=%u ok\n",
			cmd->id, dest->addr == I3C_BROADCAST_ADDR ? "bcast" : "direct",
			dest->addr, cmd->rnw, dest->payload.len);

	return ret;
}

/*
 * HDR 模式（ENTHDR 0x20-0x2F 及其后的 HDR 退出序列）本控制器未实现；
 * 其它 CCC 都交给 send_ccc_cmd 按广播/直连执行。
 */
static bool apb_i3c_supports_ccc_cmd(struct i3c_master_controller *master,
				     const struct i3c_ccc_cmd *cmd)
{
	u8 id = cmd->id & ~I3C_CCC_DIRECT;

	return !(id >= 0x20 && id <= 0x2f);
}

/* ------------------------------------------------------------------ */
/* 多消息传输（priv_xfers / i2c_xfers 共用）                          */
/* ------------------------------------------------------------------ */

struct apb_i3c_msg {
	u32		cr;
	const u8	*tx;
	u16		txlen;
	u8		*rx;
	u16		rxlen;
	bool		final;		/* 最后一条：MEND=1，以 STOP 结束 */
};

/**
 * apb_i3c_stream_tx - 按消息顺序把写数据连续推进 TX-FIFO
 * @priv: 控制器
 * @msg:  消息数组
 * @n:    消息数
 * @idx:  写数据流光标（消息下标，跨调用保持）
 * @off:  写数据流光标（消息内偏移）
 *
 * TX-FIFO 是连续字节流：每条消息的 DCNT 决定硬件消费多少字节，所以可以
 * 跨消息提前填。用 TXFF（FIFO 满）判空余；TXFNFF 是"该写数据了"的握手位，
 * 空闲或帧未开始时为 0，不能当电平判据。
 *
 * 返回本次写入的字节数。
 */
static unsigned int apb_i3c_stream_tx(struct apb_i3c_master *priv,
				      struct apb_i3c_msg *msg, int n,
				      int *idx, unsigned int *off)
{
	unsigned int written = 0;

	while (!(readl(priv->regs + I3C_EVR) & EVR_TXFF)) {
		while (*idx < n &&
		       (!msg[*idx].tx || *off >= msg[*idx].txlen)) {
			(*idx)++;
			*off = 0;
		}
		if (*idx >= n)
			break;
		writel(msg[*idx].tx[(*off)++], priv->regs + I3C_TDR);
		written++;
	}

	return written;
}

/**
 * apb_i3c_run_msgs - 依次下发 N 条消息，消息间用 repeated START 串接
 *
 * 时序要点：
 *   - 第一条控制字在数据预填后下发；
 *   - 后续控制字必须在**当前消息仍在传输时**就挂进 C-FIFO。等当前消息
 *     数据收完再写，硬件在 Sr 处会报 C-FIFO underrun（SER.covr）；
 *   - 写数据按消息顺序连续填 TX-FIFO，最多到 TXFF（满）。
 *
 * 最后一条消息 MEND=1，以 STOP 结束，等 FCF 收尾。
 */
static int apb_i3c_run_msgs(struct apb_i3c_master *priv,
			    struct apb_i3c_msg *msg, int n)
{
	struct device *dev = priv->base.dev.parent;
	unsigned int rx, us;
	unsigned int budget = APB_I3C_MSG_BUDGET_US;
	int ti = 0;			/* 写数据流：当前消息下标 */
	unsigned int toff = 0;		/* 写数据流：消息内偏移 */
	int next = 1;			/* 下一个待下发的控制字 */
	u32 evr = 0;
	int i;

	apb_i3c_xfer_reset(priv);
	writel(readl(priv->regs + I3C_CFGR) | CFGR_TSFSET, priv->regs + I3C_CFGR);

	if (apb_i3c_wait_cf_empty(priv, APB_I3C_CF_WAIT_US)) {
		dev_err(dev, "msg 0: control FIFO not ready (EVR=0x%08x)\n",
			readl(priv->regs + I3C_EVR));
		return -ETIMEDOUT;
	}

	/* 写 CR 的瞬间帧就启动，所以先预填 */
	apb_i3c_stream_tx(priv, msg, n, &ti, &toff);
	writel(msg[0].cr, priv->regs + I3C_CR);

	for (i = 0; i < n; i++) {
		rx = 0;
		for (us = 0; us < budget; us++) {
			bool did = false, data_done;

			evr = readl(priv->regs + I3C_EVR);

			if (evr & EVR_ERRF) {
				unsigned int txd = (ti > i) ? msg[i].txlen :
						   (ti == i) ? toff : 0;

				dev_err(dev,
					"msg %d: ERRF (tx=%u/%u rx=%u/%u EVR=0x%08x CR=0x%08x)\n",
					i, txd, msg[i].txlen, rx, msg[i].rxlen,
					evr, msg[i].cr);
				apb_i3c_report_error(priv,
						     (u8)(msg[i].cr >> 16));
				return -EIO;
			}

			/* 下一条控制字：C-FIFO 一空就挂，避免 Sr 处 underrun */
			if (next < n && (evr & EVR_CFEF)) {
				apb_i3c_stream_tx(priv, msg, n, &ti, &toff);
				writel(msg[next].cr, priv->regs + I3C_CR);
				next++;
				did = true;
			}

			/*
			 * 持续补写数据（跨消息连续）。stream_tx 内部以 TXFF
			 * 限流，不必等 FIFO 完全空才补，避免高主频/高 SCL 下
			 * 的 TX underrun。
			 */
			did |= apb_i3c_stream_tx(priv, msg, n,
						 &ti, &toff) > 0;

			/* 收当前消息 */
			if (msg[i].rx && rx < msg[i].rxlen &&
			    (evr & EVR_RXFNEF)) {
				msg[i].rx[rx++] = readl(priv->regs + I3C_RDR);
				did = true;
			}

			if (msg[i].rx)
				data_done = rx >= msg[i].rxlen;
			else
				data_done = ti > i ||
					    (ti == i && toff >= msg[i].txlen);

			if (data_done) {
				if (msg[i].final) {
					if (evr & EVR_FCF)
						break;
				} else if (next > i) {
					/* 下一条已挂好，本消息在 Sr 处结束 */
					break;
				}
			}

			/* 目标提前结束读：FCF 到了但没收满 */
			if ((evr & EVR_FCF) && msg[i].final && msg[i].rx &&
			    rx < msg[i].rxlen) {
				dev_err(dev, "msg %d: short read %u/%u\n",
					i, rx, msg[i].rxlen);
				return -EIO;
			}

			if (!did)
				udelay(1);
		}

		if (us >= budget) {
			unsigned int txd = (ti > i) ? msg[i].txlen :
					   (ti == i) ? toff : 0;

			dev_err(dev,
				"msg %d: timeout (tx=%u/%u rx=%u/%u EVR=0x%08x SR=0x%08x)\n",
				i, txd, msg[i].txlen, rx, msg[i].rxlen, evr,
				readl(priv->regs + I3C_SR));
			return -ETIMEDOUT;
		}
	}

	if (apb_i3c_wait_evr(priv, EVR_FCF, EVR_FCF, APB_I3C_POLL_US * 5)) {
		evr = readl(priv->regs + I3C_EVR);
		if (evr & EVR_ERRF) {
			apb_i3c_report_error(priv, (u8)(msg[n - 1].cr >> 16));
			return -EIO;
		}
		dev_err(dev, "frame-complete timeout (EVR=0x%08x SR=0x%08x)\n",
			evr, readl(priv->regs + I3C_SR));
		return -ETIMEDOUT;
	}

	return 0;
}

static int apb_i3c_priv_xfers(struct i3c_dev_desc *dev,
			      struct i3c_priv_xfer *xfers, int nxfers)
{
	struct apb_i3c_master *priv = to_apb_i3c(i3c_dev_get_master(dev));
	struct apb_i3c_msg *msg;
	u32 ser;
	int i, ret;

	if (!nxfers)
		return 0;

	msg = kcalloc(nxfers, sizeof(*msg), GFP_KERNEL);
	if (!msg)
		return -ENOMEM;

	for (i = 0; i < nxfers; i++) {
		bool last = (i == nxfers - 1);

		msg[i].cr = CR_ADD(dev->info.dyn_addr) |
			    (xfers[i].rnw ? CR_RNW : 0) |
			    CR_DCNT(xfers[i].len) |
			    CR_MTYPE(MTYPE_PRIVATE) |
			    (last ? CR_MEND : 0);
		if (xfers[i].rnw) {
			msg[i].rx = xfers[i].data.in;
			msg[i].rxlen = xfers[i].len;
		} else {
			msg[i].tx = xfers[i].data.out;
			msg[i].txlen = xfers[i].len;
		}
		msg[i].final = last;
	}

	mutex_lock(&priv->xfer_lock);
	ret = apb_i3c_run_msgs(priv, msg, nxfers);
	ser = readl(priv->regs + I3C_SER);	/* 锁内取值，防并发改写 */
	mutex_unlock(&priv->xfer_lock);
	/* 成功不打（每传输一行会拖慢串口）；失败带上 CR 便于核对字段 */
	if (ret)
		dev_err(priv->base.dev.parent,
			"priv_xfers addr=0x%02x n=%d ret=%d SER=0x%08x cr0=0x%08x\n",
			dev->info.dyn_addr, nxfers, ret, ser, msg[0].cr);
	else
		dev_dbg(priv->base.dev.parent, "priv_xfers addr=0x%02x n=%d ok\n",
			dev->info.dyn_addr, nxfers);
	kfree(msg);

	return ret;
}

static int apb_i3c_i2c_xfers(struct i2c_dev_desc *dev,
			     struct i2c_msg *msgs, int nmsgs)
{
	struct apb_i3c_master *priv = to_apb_i3c(i2c_dev_get_master(dev));
	struct apb_i3c_msg *msg;
	u32 ser;
	int i, ret;

	if (!nmsgs)
		return 0;

	/* 本控制器只支持 7 位地址与普通 START 语义 */
	if (dev->addr > 0x7f)
		return -EOPNOTSUPP;
	for (i = 0; i < nmsgs; i++) {
		if (msgs[i].flags & (I2C_M_TEN | I2C_M_NOSTART |
				     I2C_M_RECV_LEN))
			return -EOPNOTSUPP;
	}

	msg = kcalloc(nmsgs, sizeof(*msg), GFP_KERNEL);
	if (!msg)
		return -ENOMEM;

	for (i = 0; i < nmsgs; i++) {
		bool rd = !!(msgs[i].flags & I2C_M_RD);
		bool last = (i == nmsgs - 1);

		msg[i].cr = CR_ADD(dev->addr) |
			    (rd ? CR_RNW : 0) |
			    CR_DCNT(msgs[i].len) |
			    CR_MTYPE(MTYPE_LEGACY_I2C) |
			    (last ? CR_MEND : 0);
		if (rd) {
			msg[i].rx = msgs[i].buf;
			msg[i].rxlen = msgs[i].len;
		} else {
			msg[i].tx = msgs[i].buf;
			msg[i].txlen = msgs[i].len;
		}
		msg[i].final = last;
	}

	mutex_lock(&priv->xfer_lock);
	ret = apb_i3c_run_msgs(priv, msg, nmsgs);
	ser = readl(priv->regs + I3C_SER);
	mutex_unlock(&priv->xfer_lock);
	if (ret)
		dev_err(priv->base.dev.parent,
			"i2c_xfers addr=0x%02x n=%d ret=%d SER=0x%08x\n",
			dev->addr, nmsgs, ret, ser);
	else
		dev_dbg(priv->base.dev.parent, "i2c_xfers addr=0x%02x n=%d ok\n",
			dev->addr, nmsgs);
	kfree(msg);

	return ret;
}

/* ------------------------------------------------------------------ */
/* IBI（从机主动中断）                                                 */
/* ------------------------------------------------------------------ */

struct apb_i3c_devdata {
	struct i3c_generic_ibi_pool	*ibi_pool;
	int				ibi_slot;	/* M_DEVR 下标 */
	u32				max_payload_len;/* 客户端申请的载荷上限 */
	bool				enabled;
};

/* 调用方须持有 priv->ibi_lock */
static bool apb_i3c_any_ibi_enabled(struct apb_i3c_master *priv)
{
	int i;

	for (i = 0; i < APB_I3C_MAX_DEVS; i++) {
		struct apb_i3c_devdata *dd;

		if (!priv->ibi_devs[i])
			continue;
		dd = i3c_dev_get_master_data(priv->ibi_devs[i]);
		if (dd && dd->enabled)
			return true;
	}
	return false;
}

static int apb_i3c_request_ibi(struct i3c_dev_desc *dev,
			       const struct i3c_ibi_setup *req)
{
	struct apb_i3c_master *priv = to_apb_i3c(i3c_dev_get_master(dev));
	struct apb_i3c_devdata *dd;
	unsigned long flags;
	int i;

	/*
	 * 没有中断线时 IBI 无法被投递：硬件断言 IBIF 后没人清，会一直挂着。
	 * 明确拒绝，避免设备驱动以为 IBI 可用。
	 */
	if (!priv->irq)
		return -ENOTSUPP;

	dd = kzalloc(sizeof(*dd), GFP_KERNEL);
	if (!dd)
		return -ENOMEM;

	dd->ibi_pool = i3c_generic_ibi_alloc_pool(dev, req);
	if (IS_ERR(dd->ibi_pool)) {
		kfree(dd);
		return PTR_ERR(dd->ibi_pool);
	}
	dd->max_payload_len = req->max_payload_len;

	/*
	 * 先挂 master_data 再发布到全局表：IRQ handler 只要从表里找到
	 * dev，就一定拿得到合法的 dd。
	 */
	i3c_dev_set_master_data(dev, dd);

	spin_lock_irqsave(&priv->ibi_lock, flags);
	for (i = 0; i < APB_I3C_MAX_DEVS; i++) {
		if (!priv->ibi_devs[i]) {
			priv->ibi_devs[i] = dev;
			dd->ibi_slot = i;
			break;
		}
	}
	spin_unlock_irqrestore(&priv->ibi_lock, flags);

	if (i == APB_I3C_MAX_DEVS) {
		i3c_dev_set_master_data(dev, NULL);
		i3c_generic_ibi_free_pool(dd->ibi_pool);
		kfree(dd);
		return -ENOSPC;
	}

	return 0;
}

static void apb_i3c_free_ibi(struct i3c_dev_desc *dev)
{
	struct apb_i3c_master *priv = to_apb_i3c(i3c_dev_get_master(dev));
	struct apb_i3c_devdata *dd = i3c_dev_get_master_data(dev);
	unsigned long flags;

	if (!dd)
		return;

	spin_lock_irqsave(&priv->ibi_lock, flags);
	dd->enabled = false;
	if (dd->ibi_slot >= 0 && dd->ibi_slot < APB_I3C_MAX_DEVS)
		priv->ibi_devs[dd->ibi_slot] = NULL;
	spin_unlock_irqrestore(&priv->ibi_lock, flags);

	i3c_generic_ibi_free_pool(dd->ibi_pool);
	i3c_dev_set_master_data(dev, NULL);
	kfree(dd);
}

static int apb_i3c_enable_ibi(struct i3c_dev_desc *dev)
{
	struct i3c_master_controller *master = i3c_dev_get_master(dev);
	struct apb_i3c_master *priv = to_apb_i3c(master);
	struct apb_i3c_devdata *dd = i3c_dev_get_master_data(dev);
	unsigned long flags;
	u32 ier;
	int ret;

	if (!dd)
		return -EINVAL;

	/* 在设备表里登记：地址 + ACK IBI，然后让从机开始发 SIR 事件 */
	writel(DEVRX_DADDR(dev->info.dyn_addr) | DEVRX_IBIACK | DEVRX_IBI_EN,
	       priv->regs + I3C_DEVRX(dd->ibi_slot));

	/* 打开控制器 IBI 中断（M_IER 与 M_EVR 位定义一致） */
	spin_lock_irqsave(&priv->ibi_lock, flags);
	ier = readl(priv->regs + I3C_IER);
	writel(ier | IER_IBIF, priv->regs + I3C_IER);
	dd->enabled = true;
	spin_unlock_irqrestore(&priv->ibi_lock, flags);

	ret = i3c_master_enec_locked(master, dev->info.dyn_addr,
				     I3C_CCC_EVENT_SIR);
	if (ret) {
		spin_lock_irqsave(&priv->ibi_lock, flags);
		dd->enabled = false;
		if (!apb_i3c_any_ibi_enabled(priv)) {
			ier = readl(priv->regs + I3C_IER);
			writel(ier & ~IER_IBIF, priv->regs + I3C_IER);
		}
		spin_unlock_irqrestore(&priv->ibi_lock, flags);
		writel(0, priv->regs + I3C_DEVRX(dd->ibi_slot));
	}

	return ret;
}

static int apb_i3c_disable_ibi(struct i3c_dev_desc *dev)
{
	struct i3c_master_controller *master = i3c_dev_get_master(dev);
	struct apb_i3c_master *priv = to_apb_i3c(master);
	struct apb_i3c_devdata *dd = i3c_dev_get_master_data(dev);
	unsigned long flags;
	u32 ier;
	int ret;

	if (!dd)
		return -EINVAL;

	/* 契约：先让从机停发 SIR（DISEC），再关本地硬件 */
	ret = i3c_master_disec_locked(master, dev->info.dyn_addr,
				      I3C_CCC_EVENT_SIR);
	if (ret)
		dev_warn(master->dev.parent,
			 "DISEC(SIR) failed: %d, local IBI still disabled\n",
			 ret);

	/*
	 * 注意：手册说一旦使能过 ibiack，硬件会把 DEVRx.dis(bit31) 置位
	 * 锁住表项 —— 这一项在本控制器复位前可能改不回来。这里仍清零。
	 *
	 * 本地无论如何都要关掉，且本回调必须返回 0：核心在它返回非 0 时
	 * 不会把 ibi->enabled 置 false，随后 free_ibi 路径会 WARN。
	 */
	writel(0, priv->regs + I3C_DEVRX(dd->ibi_slot));

	/* 只有本设备是最后一个使能者时才关全局 IBIF */
	spin_lock_irqsave(&priv->ibi_lock, flags);
	dd->enabled = false;
	if (!apb_i3c_any_ibi_enabled(priv)) {
		ier = readl(priv->regs + I3C_IER);
		writel(ier & ~IER_IBIF, priv->regs + I3C_IER);
	}
	spin_unlock_irqrestore(&priv->ibi_lock, flags);

	return 0;
}

static void apb_i3c_recycle_ibi_slot(struct i3c_dev_desc *dev,
				     struct i3c_ibi_slot *slot)
{
	struct apb_i3c_devdata *dd = i3c_dev_get_master_data(dev);

	if (dd)
		i3c_generic_ibi_recycle_slot(dd->ibi_pool, slot);
}

static irqreturn_t apb_i3c_irq(int irq, void *data)
{
	struct apb_i3c_master *priv = data;
	struct i3c_ibi_slot *slot;
	struct apb_i3c_devdata *dd;
	struct i3c_dev_desc *dev = NULL;
	unsigned long flags;
	u32 evr, rmr, ibi;
	unsigned int cnt;
	u8 addr;
	int i;

	evr = readl(priv->regs + I3C_EVR);
	if (!(evr & INTR_IBI))
		return IRQ_NONE;

	/* 先清标志，避免同一次 IBI 反复进入 */
	writel(INTR_IBI, priv->regs + I3C_CEVR);

	rmr = readl(priv->regs + I3C_RMR);
	addr = RMR_RADD(rmr);
	cnt = RMR_IBIRDCNT(rmr);
	ibi = readl(priv->regs + I3C_IBIDR);

	/*
	 * 查表、取 dd、取槽、投递必须在同一临界区内完成：free_ibi() 是在
	 * 同一把锁下摘表之后才释放 dd/池的，锁外没有任何路径能让这里看到
	 * 的 dev/dd 失效。
	 */
	spin_lock_irqsave(&priv->ibi_lock, flags);

	for (i = 0; i < APB_I3C_MAX_DEVS; i++) {
		if (priv->ibi_devs[i] &&
		    priv->ibi_devs[i]->info.dyn_addr == addr) {
			dev = priv->ibi_devs[i];
			break;
		}
	}
	if (!dev)
		goto out_unlock;

	dd = i3c_dev_get_master_data(dev);
	if (!dd)
		goto out_unlock;

	slot = i3c_generic_ibi_get_free_slot(dd->ibi_pool);
	if (!slot)
		goto out_unlock;

	/*
	 * 客户端申请的载荷长度可能小于硬件上限；max_payload_len=0 时
	 * core 不分配 payload 缓冲（slot->data == NULL）。
	 */
	if (cnt > APB_I3C_IBI_MAX_PAYLOAD)
		cnt = APB_I3C_IBI_MAX_PAYLOAD;
	if (cnt > dd->max_payload_len)
		cnt = dd->max_payload_len;
	if (cnt && slot->data) {
		/* 小端：RIBIDATA[7:0] 是最早的字节（MDB） */
		memcpy(slot->data, &ibi, cnt);
		slot->len = cnt;
	} else {
		slot->len = 0;
	}
	i3c_master_queue_ibi(dev, slot);

out_unlock:
	spin_unlock_irqrestore(&priv->ibi_lock, flags);
	return IRQ_HANDLED;
}

static const struct i3c_master_controller_ops apb_i3c_master_ops = {
	.bus_init	= apb_i3c_bus_init,
	.bus_cleanup	= apb_i3c_bus_cleanup,
	.do_daa		= apb_i3c_do_daa,
	.supports_ccc_cmd = apb_i3c_supports_ccc_cmd,
	.send_ccc_cmd	= apb_i3c_send_ccc_cmd,
	.set_speed	= apb_i3c_set_speed,
	.priv_xfers	= apb_i3c_priv_xfers,
	.i2c_xfers	= apb_i3c_i2c_xfers,
	.request_ibi	= apb_i3c_request_ibi,
	.free_ibi	= apb_i3c_free_ibi,
	.enable_ibi	= apb_i3c_enable_ibi,
	.disable_ibi	= apb_i3c_disable_ibi,
	.recycle_ibi_slot = apb_i3c_recycle_ibi_slot,
};

/* ------------------------------------------------------------------ */
/* platform driver                                                    */
/* ------------------------------------------------------------------ */

static int apb_i3c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apb_i3c_master *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	mutex_init(&priv->xfer_lock);
	spin_lock_init(&priv->ibi_lock);

	priv->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->regs))
		return dev_err_probe(dev, PTR_ERR(priv->regs),
				     "failed to map registers\n");

	/* Zynq PL 侧时钟是 FCLK0；拿不到也不阻塞，下面有降级路径 */
	priv->clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to get/enable clock\n");

	/*
	 * 时钟频率解析优先级：
	 *   1. DT "clock-frequency"（显式覆盖，便于在硬件未定稿时先跑）
	 *   2. clk 框架 clk_get_rate()（常规路径）
	 *   3. 模块参数 clock_rate_mhz（最后兜底，正常不该用到）
	 */
	if (!device_property_read_u32(dev, "clock-frequency", &priv->clk_hz)) {
		if (!priv->clk_hz)
			return dev_err_probe(dev, -EINVAL,
					     "invalid clock-frequency\n");
		dev_info(dev, "clock from DT clock-frequency = %u Hz\n",
			 priv->clk_hz);
	} else if (priv->clk && clk_get_rate(priv->clk)) {
		priv->clk_hz = (u32)clk_get_rate(priv->clk);
		dev_info(dev, "clock from clk framework = %u Hz\n", priv->clk_hz);
	} else if (clock_rate_mhz) {
		priv->clk_hz = clock_rate_mhz * 1000000;
		dev_info(dev, "clock from module param = %u Hz\n", priv->clk_hz);
	} else {
		return dev_err_probe(dev, -EINVAL,
				     "no clock: add 'clocks' or 'clock-frequency' to DT\n");
	}

	/* IBI 走可选中断：DT 无 interrupts 时降级为无中断，其余功能不受影响 */
	priv->irq = platform_get_irq_optional(pdev, 0);
	if (priv->irq == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (priv->irq < 0) {
		dev_info(dev, "no IRQ described, continuing without one\n");
		priv->irq = 0;
	} else {
		ret = devm_request_irq(dev, priv->irq, apb_i3c_irq, 0,
				       dev_name(dev), priv);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request IRQ %d\n", priv->irq);
	}

	platform_set_drvdata(pdev, priv);

	ret = i3c_master_register(&priv->base, dev, &apb_i3c_master_ops, false);
	if (ret)
		return dev_err_probe(dev, ret, "i3c_master_register failed\n");

	dev_info(dev, "registered as i3c master (irq=%d)\n", priv->irq);

	return 0;
}

static void apb_i3c_remove(struct platform_device *pdev)
{
	struct apb_i3c_master *priv = platform_get_drvdata(pdev);

	i3c_master_unregister(&priv->base);

	/*
	 * 其余资源（regs / clk / 内存）都是 devm_ 管理的，无需手工释放。
	 */
}

static const struct of_device_id apb_i3c_of_match[] = {
	/* LS2010 SoC nodes; declared in ls2010-common.dtsi. */
	{ .compatible = "linkedsemi,i3c" },
	/* AC7Z100B prototype node. */
	{ .compatible = "linkedsemi,apb-i3c" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, apb_i3c_of_match);

static struct platform_driver apb_i3c_driver = {
	.probe		= apb_i3c_probe,
	.remove		= apb_i3c_remove,
	.driver		= {
		.name		= DRV_NAME,
		.of_match_table	= apb_i3c_of_match,
	},
};
module_platform_driver(apb_i3c_driver);

MODULE_AUTHOR("sdarling");
MODULE_DESCRIPTION("Linkedsemi I3C master driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:" DRV_NAME);

/*
 * ===== 设备树节点示例 =====
 *
 * &amba {
 *     apb_i3c: i3c@42000000 {
 *         compatible = "linkedsemi,apb-i3c";
 *         reg = <0x42000000 0x1000>;
 *         clocks = <&clkc 15>;        // FCLK0
 *         interrupts = <0 31 4>;      // SoC i3c_8 = GIC SPI 31 → IRQ 63 → F2P[2]
 *         #address-cells = <3>;
 *         #size-cells = <0>;
 *         status = "okay";
 *     };
 * };
 */
