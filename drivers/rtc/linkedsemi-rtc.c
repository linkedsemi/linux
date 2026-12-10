// SPDX-License-Identifier: GPL-2.0-only
/*
 * Linkedsemi LS2010 Real Time Clock driver
 *
 * The LS2010 integrates the RTCV2 block.  The same register interface is
 * used on other Linkedsemi SoCs (LS101x, LSQSH/CMU610, ...), but the
 * LS2010 gates the RTC reference clock through CPU0_SYS_CFG.
 *
 * The hardware stores seconds, minutes, hours, months and week days as
 * 1-based counters; zero means "not set".  The day counter is stored
 * directly and must never be zero: the IC confirms that a zero day is
 * encodable but makes the calendar arithmetic wrong.  The year counter is
 * 8 bits and holds (year - 2000).  The
 * TIME/CAL registers are shared: writing them while the RTC is running
 * programs the one-shot alarm target, while writing them with rtc_en=0
 * and toggling rtc_set_tggl loads the calendar.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/rtc.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/time64.h>

#define LS_RTC_CTRL			0x000
#define LS_RTC_CALIB			0x004
#define LS_RTC_TIME			0x008
#define LS_RTC_CAL			0x00c
#define LS_RTC_CURTIME			0x010
#define LS_RTC_CURCAL			0x014
#define LS_RTC_INTR			0x018

#define LS_RTC_CTRL_EN			BIT(0)
#define LS_RTC_CTRL_CALIB_EN		BIT(1)
#define LS_RTC_CTRL_ALARM_EN		BIT(2)
#define LS_RTC_CTRL_SET_TGGL		BIT(3)
#define LS_RTC_CTRL_INTR_CLR		BIT(4)

#define LS_RTC_INTR_ALARM		BIT(0)

#define LS_RTC_CALIB_CYC_1HZ_M1		GENMASK(19, 0)
#define LS_RTC_CALIB_CYC		GENMASK(31, 24)

#define LS_RTC_TIME_SEC			GENMASK(5, 0)
#define LS_RTC_TIME_MIN			GENMASK(13, 8)
#define LS_RTC_TIME_HOUR		GENMASK(20, 16)
#define LS_RTC_TIME_DAY			GENMASK(28, 24)

#define LS_RTC_CAL_WEEK			GENMASK(2, 0)
#define LS_RTC_CAL_MON			GENMASK(7, 4)
#define LS_RTC_CAL_YEAR			GENMASK(15, 8)

#define LS_RTC_DEFAULT_CYC_1HZ		32000
#define LS_RTC_MAX_CYC_1HZ		0x100000
/*
 * The year field is only 8 bits and holds the year minus 2000, so the
 * representable range is 2000..2255 and tm_year runs 100..355.  Writing
 * the 1900-based tm_year directly would land 100 years in the future (or
 * be rejected as "1926" when read back).
 */
#define LS_RTC_YEAR_BASE		2000
#define LS_RTC_MAX_YEAR			(2255 - 1900)
#define LS_RTC_CALIB_CYC_MAX		0xff

/* LS2010 CPU0_SYS_CFG RTC clock controls */
#define LS2010_SYS_RTC_CLK_SRC		0x0d8
#define LS2010_SYS_RTC_CLK_GATE		0x0dc
#define LS2010_SYS_RTC_CLK_SRC_MASK	0x1f
#define LS2010_SYS_RTC_CLK_SRC_MAX	2
#define LS2010_SYS_RTC_APB_CLK		0x188
#define LS2010_SYS_RTC_APB_CLK_EN	BIT(18)

struct ls_rtc_soc_data {
	bool has_syscfg_clk;
};

struct ls_rtc {
	struct device *dev;
	void __iomem *base;
	struct rtc_device *rtc;
	/*
	 * Reference cycles per second, as provided by the board.  One unit
	 * of calib_cyc is worth NSEC_PER_SEC / (60 * cyc_1hz) ppb, so this
	 * value is the basis of every offset conversion.
	 */
	u32 cyc_1hz;
	/* Protects CTRL and the shared TIME/CAL target against the IRQ. */
	spinlock_t lock;
};

static const struct ls_rtc_soc_data ls2010_rtc_data = {
	.has_syscfg_clk = true,
};

static const struct ls_rtc_soc_data ls_rtc_data = {
	.has_syscfg_clk = false,
};

static u32 ls_rtc_encode_time(const struct rtc_time *tm)
{
	return FIELD_PREP(LS_RTC_TIME_SEC, tm->tm_sec + 1) |
	       FIELD_PREP(LS_RTC_TIME_MIN, tm->tm_min + 1) |
	       FIELD_PREP(LS_RTC_TIME_HOUR, tm->tm_hour + 1) |
	       FIELD_PREP(LS_RTC_TIME_DAY, tm->tm_mday);
}

static u32 ls_rtc_encode_cal(const struct rtc_time *tm, int wday)
{
	return FIELD_PREP(LS_RTC_CAL_WEEK, wday + 1) |
	       FIELD_PREP(LS_RTC_CAL_MON, tm->tm_mon + 1) |
	       FIELD_PREP(LS_RTC_CAL_YEAR,
			  tm->tm_year + 1900 - LS_RTC_YEAR_BASE);
}

/*
 * Reject anything that would be silently mangled on the way into the
 * registers.  The RTC core already runs rtc_valid_tm() before calling
 * set_time/set_alarm, but the day field is the one value the hardware
 * accepts yet computes with incorrectly when it is zero, so it is checked
 * again here instead of relying on that implicit contract.
 */
static int ls_rtc_check_tm(const struct rtc_time *tm)
{
	if (tm->tm_year < LS_RTC_YEAR_BASE - 1900 ||
	    tm->tm_year > LS_RTC_MAX_YEAR)
		return -EINVAL;

	if (tm->tm_mday < 1 || tm->tm_mday > 31)
		return -EINVAL;

	if (tm->tm_mon < 0 || tm->tm_mon > 11 ||
	    tm->tm_hour < 0 || tm->tm_hour > 23 ||
	    tm->tm_min < 0 || tm->tm_min > 59 ||
	    tm->tm_sec < 0 || tm->tm_sec > 59)
		return -EINVAL;

	return 0;
}

static void ls_rtc_decode(u32 time, u32 cal, struct rtc_time *tm)
{
	u32 sec = FIELD_GET(LS_RTC_TIME_SEC, time);
	u32 min = FIELD_GET(LS_RTC_TIME_MIN, time);
	u32 hour = FIELD_GET(LS_RTC_TIME_HOUR, time);
	u32 mday = FIELD_GET(LS_RTC_TIME_DAY, time);
	u32 wday = FIELD_GET(LS_RTC_CAL_WEEK, cal);
	u32 mon = FIELD_GET(LS_RTC_CAL_MON, cal);
	u32 year = FIELD_GET(LS_RTC_CAL_YEAR, cal);

	if (sec)
		sec--;
	if (min)
		min--;
	if (hour)
		hour--;
	if (wday)
		wday--;
	if (mon)
		mon--;

	memset(tm, 0, sizeof(*tm));
	tm->tm_sec = sec;
	tm->tm_min = min;
	tm->tm_hour = hour;
	tm->tm_mday = mday;
	tm->tm_mon = mon;
	tm->tm_year = year + LS_RTC_YEAR_BASE - 1900;
	tm->tm_wday = wday;
}

/*
 * The hardware week day is 1-based and the alarm target is compared
 * against it.  Derive it from the date instead of trusting the caller's
 * tm_wday, which the RTC core does not validate.
 */
static int ls_rtc_calc_wday(const struct rtc_time *tm)
{
	struct rtc_time tmp = *tm;
	time64_t secs;

	secs = rtc_tm_to_time64(&tmp);
	rtc_time64_to_tm(secs, &tmp);
	return tmp.tm_wday;
}

static int ls_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct ls_rtc *rtc = dev_get_drvdata(dev);
	u32 curcal, curtime, curcal2;
	int retries = 10;
	int ret;

	/*
	 * CURCAL holds year/month/week and only changes at a month or year
	 * boundary.  Read it before and after CURTIME so both halves come
	 * from the same day.
	 */
	do {
		curcal = readl(rtc->base + LS_RTC_CURCAL);
		curtime = readl(rtc->base + LS_RTC_CURTIME);
		curcal2 = readl(rtc->base + LS_RTC_CURCAL);
	} while (curcal != curcal2 && --retries);

	if (curcal != curcal2) {
		dev_dbg(dev, "unstable RTC counter read\n");
		return -EIO;
	}

	ls_rtc_decode(curtime, curcal2, tm);

	ret = rtc_valid_tm(tm);
	if (ret)
		dev_dbg(dev, "invalid RTC time %04d-%02d-%02d %02d:%02d:%02d\n",
			tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday,
			tm->tm_hour, tm->tm_min, tm->tm_sec);

	return ret;
}

static int ls_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct ls_rtc *rtc = dev_get_drvdata(dev);
	unsigned long flags;
	u32 ctrl, time, cal;
	int wday;

	if (ls_rtc_check_tm(tm))
		return -EINVAL;

	wday = ls_rtc_calc_wday(tm);
	if (wday < 0)
		return wday;

	time = ls_rtc_encode_time(tm);
	cal = ls_rtc_encode_cal(tm, wday);

	spin_lock_irqsave(&rtc->lock, flags);

	/*
	 * The alarm target and the calendar load value share TIME/CAL, so
	 * reloading the calendar would clobber an armed target.  Disable the
	 * alarm and keep the level-active interrupt clear asserted for the
	 * whole update; userspace has to re-arm the alarm afterwards.
	 */
	ctrl = readl(rtc->base + LS_RTC_CTRL);
	ctrl &= ~(LS_RTC_CTRL_EN | LS_RTC_CTRL_ALARM_EN);
	ctrl |= LS_RTC_CTRL_INTR_CLR;
	writel(ctrl, rtc->base + LS_RTC_CTRL);

	writel(time, rtc->base + LS_RTC_TIME);
	writel(cal, rtc->base + LS_RTC_CAL);
	/* Flush the shared TIME/CAL writes before toggling the load edge. */
	(void)readl(rtc->base + LS_RTC_CAL);

	ctrl ^= LS_RTC_CTRL_SET_TGGL;
	writel(ctrl, rtc->base + LS_RTC_CTRL);
	writel(ctrl | LS_RTC_CTRL_EN, rtc->base + LS_RTC_CTRL);

	spin_unlock_irqrestore(&rtc->lock, flags);

	/* The new value is loaded into CURTIME/CURCAL on the TGGL edge. */
	usleep_range(1000, 2000);
	return 0;
}

static int ls_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct ls_rtc *rtc = dev_get_drvdata(dev);
	unsigned long flags;
	u32 ctrl;

	spin_lock_irqsave(&rtc->lock, flags);
	ctrl = readl(rtc->base + LS_RTC_CTRL);
	ctrl &= ~LS_RTC_CTRL_ALARM_EN;

	if (enabled) {
		/*
		 * Arm while INTR_CLR still holds the level-active interrupt
		 * low, then release it.  INTR_CLR is not self-clearing.
		 */
		ctrl |= LS_RTC_CTRL_ALARM_EN | LS_RTC_CTRL_INTR_CLR;
		writel(ctrl, rtc->base + LS_RTC_CTRL);
		ctrl &= ~LS_RTC_CTRL_INTR_CLR;
	} else {
		/* Keep the interrupt masked while the alarm is off. */
		ctrl |= LS_RTC_CTRL_INTR_CLR;
	}

	writel(ctrl, rtc->base + LS_RTC_CTRL);
	spin_unlock_irqrestore(&rtc->lock, flags);

	return 0;
}

static int ls_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct ls_rtc *rtc = dev_get_drvdata(dev);
	struct rtc_time *tm = &alarm->time;
	unsigned long flags;
	u32 ctrl, time, cal;
	int wday;

	if (!alarm->enabled)
		return ls_rtc_alarm_irq_enable(dev, 0);

	if (ls_rtc_check_tm(tm))
		return -EINVAL;

	wday = ls_rtc_calc_wday(tm);
	if (wday < 0)
		return wday;

	time = ls_rtc_encode_time(tm);
	cal = ls_rtc_encode_cal(tm, wday);

	spin_lock_irqsave(&rtc->lock, flags);

	/*
	 * Rewrite the shared TIME/CAL target with the interrupt masked, then
	 * arm and release the level-active clear.  The vendor sequence writes
	 * CAL/TGT1 first and TIME/TGT0 last.
	 */
	ctrl = readl(rtc->base + LS_RTC_CTRL);
	ctrl &= ~LS_RTC_CTRL_ALARM_EN;
	ctrl |= LS_RTC_CTRL_INTR_CLR;
	writel(ctrl, rtc->base + LS_RTC_CTRL);

	writel(cal, rtc->base + LS_RTC_CAL);
	writel(time, rtc->base + LS_RTC_TIME);
	(void)readl(rtc->base + LS_RTC_TIME);

	ctrl |= LS_RTC_CTRL_ALARM_EN;
	writel(ctrl, rtc->base + LS_RTC_CTRL);
	ctrl &= ~LS_RTC_CTRL_INTR_CLR;
	writel(ctrl, rtc->base + LS_RTC_CTRL);

	spin_unlock_irqrestore(&rtc->lock, flags);
	return 0;
}

static int ls_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct ls_rtc *rtc = dev_get_drvdata(dev);
	struct rtc_time tm;
	unsigned long flags;
	u32 ctrl, intr, time, cal;

	spin_lock_irqsave(&rtc->lock, flags);
	ctrl = readl(rtc->base + LS_RTC_CTRL);
	intr = readl(rtc->base + LS_RTC_INTR);
	time = readl(rtc->base + LS_RTC_TIME);
	cal = readl(rtc->base + LS_RTC_CAL);
	spin_unlock_irqrestore(&rtc->lock, flags);

	alarm->enabled = !!(ctrl & LS_RTC_CTRL_ALARM_EN);
	alarm->pending = !!(intr & LS_RTC_INTR_ALARM);

	/*
	 * If no valid target has ever been programmed, leave the -1
	 * placeholders set by the RTC core; it will fill them from the
	 * current time.
	 */
	ls_rtc_decode(time, cal, &tm);
	if (!rtc_valid_tm(&tm))
		alarm->time = tm;

	return 0;
}

static irqreturn_t ls_rtc_irq(int irq, void *data)
{
	struct ls_rtc *rtc = data;
	unsigned long flags;
	u32 ctrl, intr;

	spin_lock_irqsave(&rtc->lock, flags);

	intr = readl(rtc->base + LS_RTC_INTR);
	if (!(intr & LS_RTC_INTR_ALARM)) {
		spin_unlock_irqrestore(&rtc->lock, flags);
		return IRQ_NONE;
	}

	/*
	 * Disable the alarm and keep the level-active clear asserted until
	 * userspace arms the next alarm.  Releasing INTR_CLR here would let
	 * a still-asserted status (as seen on the FPGA mimic) retrigger the
	 * shared IRQ line immediately.
	 */
	ctrl = readl(rtc->base + LS_RTC_CTRL);
	ctrl &= ~LS_RTC_CTRL_ALARM_EN;
	ctrl |= LS_RTC_CTRL_INTR_CLR;
	writel(ctrl, rtc->base + LS_RTC_CTRL);

	spin_unlock_irqrestore(&rtc->lock, flags);

	rtc_update_irq(rtc->rtc, 1, RTC_AF | RTC_IRQF);
	return IRQ_HANDLED;
}

/*
 * CALIB is rewritten while the counter keeps running, matching the
 * vendor driver: the manual only requires rtc_en=0 for loading TIME/CAL
 * through the set_tggl edge, and there it is the calendar load, not the
 * divider, that is protected.  Stopping the counter here would risk
 * disturbing the calendar for no benefit; the worst case of a live
 * CALIB write is that the second in progress is stretched or shortened
 * by a fraction of a reference cycle.
 *
 * CALIB_EN is cleared first so the divider never runs with the new
 * cyc_1hz and a stale calib_cyc.
 */
static void ls_rtc_write_calib(struct ls_rtc *rtc, u32 cyc_1hz, u32 calib_cyc)
{
	unsigned long flags;
	u32 ctrl;

	spin_lock_irqsave(&rtc->lock, flags);

	ctrl = readl(rtc->base + LS_RTC_CTRL);
	ctrl &= ~LS_RTC_CTRL_CALIB_EN;
	writel(ctrl, rtc->base + LS_RTC_CTRL);

	/* cyc_1hz_m1 holds the cycle count minus one. */
	writel(FIELD_PREP(LS_RTC_CALIB_CYC_1HZ_M1, cyc_1hz - 1) |
	       FIELD_PREP(LS_RTC_CALIB_CYC, calib_cyc),
	       rtc->base + LS_RTC_CALIB);

	if (calib_cyc)
		ctrl |= LS_RTC_CTRL_CALIB_EN;

	writel(ctrl, rtc->base + LS_RTC_CTRL);

	spin_unlock_irqrestore(&rtc->lock, flags);
}

/*
 * calib_cyc stretches one second of every minute by that many reference
 * cycles, so a single unit changes the average second length by
 * 1 / (60 * cyc_1hz), i.e. NSEC_PER_SEC / (60 * cyc_1hz) ppb.  For a
 * 32000 Hz reference that is roughly 521 ppb, so the 8 bit field covers
 * up to about +133 ppm on its own.
 *
 * calib_cyc can only lengthen a second, so a negative offset (the RTC
 * runs slow and its seconds must get shorter) is expressed by dropping
 * whole reference cycles from cyc_1hz and using calib_cyc to give the
 * remainder back.  That makes the reachable range very asymmetric.
 */
static int ls_rtc_set_offset(struct device *dev, long offset)
{
	struct ls_rtc *rtc = dev_get_drvdata(dev);
	u64 minute = 60ULL * rtc->cyc_1hz;
	u32 cyc_1hz = rtc->cyc_1hz;
	u32 calib_cyc, drop;
	u64 stretch, cycles;

	/*
	 * Reject anything at or beyond one second per second: it cannot be
	 * corrected, and it would also overflow the scaling below.
	 */
	if (offset >= NSEC_PER_SEC || offset <= -NSEC_PER_SEC)
		return -ERANGE;

	if (offset >= 0) {
		stretch = DIV_ROUND_CLOSEST_ULL(minute * (u64)offset,
						NSEC_PER_SEC);
		if (stretch > LS_RTC_CALIB_CYC_MAX)
			return -ERANGE;
		calib_cyc = stretch;
	} else {
		cycles = DIV_ROUND_CLOSEST_ULL(minute * (u64)(-(s64)offset),
					       NSEC_PER_SEC);
		drop = DIV_ROUND_UP_ULL(cycles, 60);
		if (drop >= rtc->cyc_1hz)
			return -ERANGE;

		cyc_1hz = rtc->cyc_1hz - drop;
		calib_cyc = 60 * drop - cycles;
	}

	ls_rtc_write_calib(rtc, cyc_1hz, calib_cyc);
	return 0;
}

static int ls_rtc_read_offset(struct device *dev, long *offset)
{
	struct ls_rtc *rtc = dev_get_drvdata(dev);
	u64 minute = 60ULL * rtc->cyc_1hz;
	unsigned long flags;
	u32 ctrl, calib;
	u64 now;

	spin_lock_irqsave(&rtc->lock, flags);
	ctrl = readl(rtc->base + LS_RTC_CTRL);
	calib = readl(rtc->base + LS_RTC_CALIB);
	spin_unlock_irqrestore(&rtc->lock, flags);

	now = 60ULL * (FIELD_GET(LS_RTC_CALIB_CYC_1HZ_M1, calib) + 1);
	if (ctrl & LS_RTC_CTRL_CALIB_EN)
		now += FIELD_GET(LS_RTC_CALIB_CYC, calib);

	/*
	 * offset = (now / minute - 1) * 1e9, i.e. how much longer the
	 * average second is made compared to offset 0.
	 */
	*offset = div_s64(((s64)now - (s64)minute) * NSEC_PER_SEC, (s32)minute);
	return 0;
}

static const struct rtc_class_ops ls_rtc_ops = {
	.read_time = ls_rtc_read_time,
	.set_time = ls_rtc_set_time,
	.read_alarm = ls_rtc_read_alarm,
	.set_alarm = ls_rtc_set_alarm,
	.alarm_irq_enable = ls_rtc_alarm_irq_enable,
	.read_offset = ls_rtc_read_offset,
	.set_offset = ls_rtc_set_offset,
};

/*
 * The RTC APB clock gate lives in CPU0_SYS_CFG, outside the RTC register
 * block.  It is the only clock bit this driver still writes: without it
 * every access to the RTC registers returns garbage, and nothing else in
 * the boot chain is guaranteed to have left it open (kexec straight into
 * the kernel, an older bootloader, a board that skips the EVB init).
 * Writing it is idempotent, so doing it here costs nothing.
 *
 * P2 note: once clk-ls2010.c (clk_cpu0) supports gate control this should
 * become devm_clk_get_enabled(dev, "apb") and the regmap poke disappears.
 */
static int ls2010_rtc_apb_clk_enable(struct ls_rtc *rtc,
				     struct regmap *syscfg)
{
	int ret;

	ret = regmap_update_bits(syscfg, LS2010_SYS_RTC_APB_CLK,
				 LS2010_SYS_RTC_APB_CLK_EN,
				 LS2010_SYS_RTC_APB_CLK_EN);
	if (ret)
		dev_err(rtc->dev, "failed to enable the RTC APB clock: %d\n",
			ret);

	return ret;
}

/*
 * The 32 kHz source select (0x0d8) and its gate (0x0dc) belong to the SoC
 * clock tree, not to the RTC.  They are programmed once by the bootloader
 * and are read-only from here on purpose: re-selecting the source gates the
 * clock while the mux settles, which stops the counter under a running RTC.
 *
 * linkedsemi,rtc-clk-src is therefore an *expected* value, only used to
 * cross-check what the bootloader programmed.  It is never written by this
 * driver; a mismatch is reported and the hardware value is kept.
 */
static int ls2010_rtc_clk_verify(struct ls_rtc *rtc, struct regmap *syscfg)
{
	struct device *dev = rtc->dev;
	u32 src, gate, expect;
	int ret;

	ret = regmap_read(syscfg, LS2010_SYS_RTC_CLK_SRC, &src);
	if (ret)
		return ret;
	ret = regmap_read(syscfg, LS2010_SYS_RTC_CLK_GATE, &gate);
	if (ret)
		return ret;

	src &= LS2010_SYS_RTC_CLK_SRC_MASK;

	if (!src) {
		dev_err(dev, "RTC clock source is 0 (no clock), the bootloader must select one\n");
		return -EIO;
	}

	if (!(gate & BIT(0))) {
		dev_err(dev, "RTC clock gate is closed, the bootloader must open it\n");
		return -EIO;
	}

	if (!device_property_read_u32(dev, "linkedsemi,rtc-clk-src", &expect)) {
		if (!expect || expect > LS2010_SYS_RTC_CLK_SRC_MAX) {
			dev_err(dev, "invalid linkedsemi,rtc-clk-src %u\n",
				expect);
			return -EINVAL;
		}
		if (expect != src)
			dev_warn(dev, "RTC clock source is %u but DT expects %u, keeping the hardware value\n",
				 src, expect);
	}

	dev_info(dev, "RTC clock source %u, gate enabled\n", src);
	return 0;
}

static int ls2010_rtc_clk_init(struct ls_rtc *rtc)
{
	struct device *dev = rtc->dev;
	struct regmap *syscfg;
	int ret;

	if (!of_property_read_bool(dev->of_node, "linkedsemi,syscfg")) {
		dev_warn(dev, "no linkedsemi,syscfg, assuming the RTC clock is already enabled\n");
		return 0;
	}

	syscfg = syscon_regmap_lookup_by_phandle(dev->of_node,
						 "linkedsemi,syscfg");
	if (IS_ERR(syscfg))
		return dev_err_probe(dev, PTR_ERR(syscfg),
				     "failed to get syscfg\n");

	/* No APB clock, no register access: this has to come first. */
	ret = ls2010_rtc_apb_clk_enable(rtc, syscfg);
	if (ret)
		return ret;

	usleep_range(1000, 2000);

	return ls2010_rtc_clk_verify(rtc, syscfg);
}

static int ls_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct ls_rtc_soc_data *data;
	struct rtc_device *rtc_dev;
	/*
	 * The 8 bit year field is 2000-based, so 1970..1999 are simply not
	 * representable.  Declaring the range here makes the RTC core reject
	 * such a request up front instead of only failing in set_time().
	 */
	struct rtc_time min_tm = {
		.tm_year = LS_RTC_YEAR_BASE - 1900,
		.tm_mon = 0,
		.tm_mday = 1,
	};
	struct rtc_time max_tm = {
		.tm_year = LS_RTC_MAX_YEAR,
		.tm_mon = 11,
		.tm_mday = 31,
		.tm_hour = 23,
		.tm_min = 59,
		.tm_sec = 59,
	};
	struct ls_rtc *rtc;
	u32 cyc_1hz, calib_cyc, ctrl;
	int irq, ret;

	data = of_device_get_match_data(dev);
	if (!data)
		return -ENODEV;

	rtc = devm_kzalloc(dev, sizeof(*rtc), GFP_KERNEL);
	if (!rtc)
		return -ENOMEM;

	rtc->dev = dev;
	spin_lock_init(&rtc->lock);
	platform_set_drvdata(pdev, rtc);

	rtc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(rtc->base))
		return PTR_ERR(rtc->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	if (data->has_syscfg_clk) {
		ret = ls2010_rtc_clk_init(rtc);
		if (ret)
			return ret;
	}

	if (device_property_present(dev, "linkedsemi,cyc-1hz")) {
		ret = device_property_read_u32(dev, "linkedsemi,cyc-1hz",
					       &cyc_1hz);
		if (ret)
			return ret;
	} else {
		cyc_1hz = LS_RTC_DEFAULT_CYC_1HZ;
	}

	if (cyc_1hz < 1 || cyc_1hz > LS_RTC_MAX_CYC_1HZ) {
		dev_err(dev, "invalid linkedsemi,cyc-1hz %u\n", cyc_1hz);
		return -EINVAL;
	}

	if (device_property_present(dev, "linkedsemi,calib-cyc")) {
		ret = device_property_read_u32(dev, "linkedsemi,calib-cyc",
					       &calib_cyc);
		if (ret)
			return ret;
	} else {
		calib_cyc = 0;
	}

	if (calib_cyc > 0xff) {
		dev_err(dev, "invalid linkedsemi,calib-cyc %u\n", calib_cyc);
		return -EINVAL;
	}

	rtc->cyc_1hz = cyc_1hz;
	ls_rtc_write_calib(rtc, cyc_1hz, calib_cyc);

	/*
	 * Start with the alarm off and the level-active interrupt clear
	 * asserted.  INTR_CLR is not self-clearing, and the FPGA mimic
	 * reports the alarm status asserted even with ALARM_EN=0; leaving
	 * the line unmasked here turns the shared IRQ into a storm before
	 * userspace ever asks for an alarm.  This also discards any stale
	 * target left by the bootloader: TIME/CAL is shared between the
	 * calendar load value and the alarm target, and the RTC core would
	 * otherwise adopt a pre-boot alarm whose target cannot be trusted.
	 * ls_rtc_set_alarm() releases INTR_CLR when userspace arms one.
	 */
	ctrl = readl(rtc->base + LS_RTC_CTRL);
	ctrl &= ~LS_RTC_CTRL_ALARM_EN;
	ctrl |= LS_RTC_CTRL_INTR_CLR;
	writel(ctrl | LS_RTC_CTRL_EN, rtc->base + LS_RTC_CTRL);

	dev_info(dev, "using %u cycles/s, calibration %u cycles%s\n",
		 cyc_1hz, calib_cyc,
		 calib_cyc ? " enabled" : " disabled");

	rtc_dev = devm_rtc_allocate_device(dev);
	if (IS_ERR(rtc_dev))
		return PTR_ERR(rtc_dev);

	rtc->rtc = rtc_dev;
	rtc_dev->ops = &ls_rtc_ops;
	rtc_dev->range_min = rtc_tm_to_time64(&min_tm);
	rtc_dev->range_max = rtc_tm_to_time64(&max_tm);

	/*
	 * INTR was cleared and ALARM_EN is off, so no interrupt is
	 * expected until userspace arms an alarm.
	 */
	ret = devm_request_irq(dev, irq, ls_rtc_irq, 0, dev_name(dev), rtc);
	if (ret)
		return ret;

	/*
	 * The RTC core hides /sys/class/rtc/rtcN/wakealarm unless the
	 * parent device claims wakeup capability, so without this the alarm
	 * would only be reachable through the /dev/rtcN ioctls.
	 */
	device_init_wakeup(dev, true);

	return devm_rtc_register_device(rtc_dev);
}

static void ls_rtc_remove(struct platform_device *pdev)
{
	struct ls_rtc *rtc = platform_get_drvdata(pdev);
	unsigned long flags;
	u32 ctrl;

	spin_lock_irqsave(&rtc->lock, flags);
	ctrl = readl(rtc->base + LS_RTC_CTRL);
	ctrl &= ~LS_RTC_CTRL_ALARM_EN;
	ctrl |= LS_RTC_CTRL_INTR_CLR;
	writel(ctrl, rtc->base + LS_RTC_CTRL);
	spin_unlock_irqrestore(&rtc->lock, flags);
}

static const struct of_device_id ls_rtc_of_match[] = {
	{ .compatible = "linkedsemi,ls2010-rtc", .data = &ls2010_rtc_data },
	{ .compatible = "linkedsemi,ls-rtc", .data = &ls_rtc_data },
	{ }
};
MODULE_DEVICE_TABLE(of, ls_rtc_of_match);

static struct platform_driver ls_rtc_driver = {
	.probe = ls_rtc_probe,
	.remove = ls_rtc_remove,
	.driver = {
		.name = "ls2010-rtc",
		.of_match_table = ls_rtc_of_match,
	},
};
module_platform_driver(ls_rtc_driver);

MODULE_DESCRIPTION("Linkedsemi LS2010 RTC driver");
MODULE_LICENSE("GPL");
