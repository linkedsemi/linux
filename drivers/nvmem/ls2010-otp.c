// SPDX-License-Identifier: GPL-2.0-only
/*
 * Linkedsemi LS2010 Secure OTP NVMEM provider
 *
 * The LS2010 integrates a PUFsecurity PSRT_028CW03D_B53B Secure OTP.
 * The system side exposes an AHB aperture:
 *
 *   0x0000 - 0x07ff   OTP2 data (SYS_OTP_SIZE = 16 Kbit = 2 KiB)
 *   0x1100 - 0x113f   PIF
 *   0x1280 - 0x12ff   CFG
 *   0x1380 - ...      PTM (factory test)
 *
 * Only the OTP2 data window is exposed through NVMEM.  PIF/CFG are used
 * internally for init polling, version checking and write-permission
 * checks.
 *
 * The hardware only accepts 32-bit aligned accesses.  A misaligned
 * access returns 0xdead0010 and may raise a bus error, which Linux can
 * turn into an SError.  NVMEM users (dd, hexdump) naturally issue byte
 * accesses, so the NVMEM word size is advertised as 1 and this driver
 * converts every access to aligned 32-bit reads/writes internally.
 *
 * Programming model: a cell can only go 0 -> 1, and the operation is
 * irreversible.  A write is therefore "value" semantics: the driver
 * reads back the word first and rejects the request with -EIO if it
 * would need to clear an already programmed bit.  The DT property
 * "linkedsemi,relaxed-write" switches to "mask" semantics for
 * provisioning flows that only want to set bits.
 *
 * The driver is read-only unless the DT node provides a
 * "linkedsemi,writable-range".  On a production chip the writable range
 * must be chosen after the key payload layout and the segment lock
 * state have been confirmed.
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/mfd/syscon.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/string.h>

#define LS2010_OTP2_OFFSET		0x0000
#define LS2010_OTP2_SIZE		(16 * 128)	/* 16 Kbit = 2048 bytes */
#define LS2010_PIF_OFFSET		0x1100
#define LS2010_CFG_OFFSET		0x1280
#define LS2010_PTM_OFFSET		0x1380

/*
 * The PIF/CFG/PTM blocks live in the second 4 KiB page.  The vendor AN
 * defines PIF at +0x1100, CFG at +0x1280 and PTM at +0x1380; its last
 * register is PTM+0x34, so the complete block ends at 0x13b8.  This
 * driver itself only accesses up to CFG+0x20 (0x12a4) and PIF+0x5c
 * (0x1160), but checking the full block catches a DT "reg" of 0x1000,
 * which would fault on the first PIF/CFG access.
 */
#define LS2010_OTP_MAX_ACCESS_OFFSET	(LS2010_PTM_OFFSET + 0x34 + 4)

#define LS2010_CFG_VERSION		0x00
#define LS2010_CFG_INTRPT_ST		0x10
#define LS2010_CFG_STATUS		0x20
#define LS2010_CFG_INTRPT_PERM		BIT(4)
#define LS2010_CFG_INTRPT_EN_MASK	GENMASK(23, 16)

#define LS2010_PIF_TEST_FLAGS		0x00
#define LS2010_PIF_LCKWD		0x10
#define LS2010_PIF_SECRP_EN		0x20
#define LS2010_PIF_SECRP		0x24
#define LS2010_PIF_LV2LCK		0x5c

#define LS2010_SEG_SHIFT		7	/* 128 bytes per segment */
#define LS2010_SEG_BYTES		128U
#define LS2010_SEG_COUNT		16

/* SoC soft registers, outside the OTP aperture */
#define LS2010_SYS_OTP_HNONSEC		0x2f0
#define LS2010_SYS_OTP_INIT		0x2f4

#define LS2010_OTP_VERSION_EXPECT	0x30d80002

#define LS2010_OTP_POLL_US		10
#define LS2010_OTP_TIMEOUT_US		200000

struct ls2010_otp {
	struct device *dev;
	void __iomem *base;		/* OTP AHB aperture */
	struct regmap *syscfg;		/* optional SoC syscon */
	struct reset_control *rst;	/* optional OTP reset */
	struct mutex lock;		/* serializes read/write */
	u32 size;
	u32 write_start;
	u32 write_end;
	bool nonsecure;
	bool read_only;
	bool strict_write;
};

/*
 * Wait for the IP to finish power-on initialization and for any
 * programming pulse to complete.
 *
 * CFG+0x20: bit0 = busy, bit1 = init (1 while initializing).  Both
 * bits read 0 when the IP is ready.
 */
static int ls2010_otp_wait_ready(struct ls2010_otp *otp)
{
	u32 v;

	return readl_poll_timeout(otp->base + LS2010_CFG_OFFSET +
				  LS2010_CFG_STATUS, v,
				  (v & (BIT(0) | BIT(1))) == 0,
				  LS2010_OTP_POLL_US,
				  LS2010_OTP_TIMEOUT_US);
}

static void ls2010_otp_clear_perm_irq(struct ls2010_otp *otp)
{
	void __iomem *reg = otp->base + LS2010_CFG_OFFSET +
			    LS2010_CFG_INTRPT_ST;
	u32 v;

	/*
	 * CFG+0x10 packs intrpt_st[7:0] (RW1C) and intrpt_en[23:16] (RW)
	 * in one register.  Writing BIT(4) alone would also write 0 to the
	 * enable bits and disable every interrupt source, so preserve the
	 * enables and write 0 to the other status bits (0 has no effect on
	 * a RW1C bit).
	 */
	v = readl(reg);
	v &= LS2010_CFG_INTRPT_EN_MASK;
	v |= LS2010_CFG_INTRPT_PERM;
	writel(v, reg);
}

static int ls2010_otp_read(void *priv, unsigned int off, void *val, size_t len)
{
	struct ls2010_otp *otp = priv;
	u8 *buf = val;
	unsigned int pos, end;
	int ret = 0;

	if (off > otp->size || len > otp->size - off)
		return -EINVAL;
	if (!len)
		return 0;

	end = off + len;

	mutex_lock(&otp->lock);
	for (pos = off; pos < end;) {
		unsigned int wa = pos & ~3U;
		unsigned int hi = min_t(unsigned int, end, wa + 4);
		u8 tmp[4];
		u32 v;

		ret = ls2010_otp_wait_ready(otp);
		if (ret)
			break;

		v = readl(otp->base + LS2010_OTP2_OFFSET + wa);
		memcpy(tmp, &v, sizeof(v));
		memcpy(buf + (pos - off), tmp + (pos - wa), hi - pos);
		pos = hi;
	}
	mutex_unlock(&otp->lock);

	return ret;
}

static bool ls2010_lckwd_is_rw(u32 val)
{
	return val == 0 || val == 1 || val == 2 || val == 4 || val == 8;
}

/*
 * cde_lv2lck (PIF+0x5c) freezes the cde_lckwd register itself.  AN p37
 * table 2: 0000/0001/0010/0100/1000 = RW, every other value = RO.
 * Unlike cde_lckwd there is no NA state.
 *
 * This is deliberately not consulted by ls2010_otp_check_write(): per
 * AN p38, freezing an RW cde_lckwd leaves the OTP2 cells RW; it only
 * prevents the access policy from being changed later.  It matters only
 * to code that programs cde_lckwd, which this driver does not do.
 */
static bool ls2010_lv2lck_is_rw(u32 val)
{
	return val == 0 || val == 1 || val == 2 || val == 4 || val == 8;
}

static const char *ls2010_lv2lck_name(u32 val)
{
	return ls2010_lv2lck_is_rw(val) ? "RW" : "RO";
}

/*
 * Permission check before a write.  Segment size is 128 bytes and there
 * are 16 segments for the 2 KiB OTP2 window.
 *
 * cde_lckwd at PIF+0x10 (seg 0..7) / PIF+0x14 (seg 8..15), 4 bits per
 * segment.  0000/0001/0010/0100/1000 mean RW; all other values mean
 * RO or NA.  This is the only register that determines whether the
 * OTP2 cells can be written.
 *
 * When the AHB access is non-secure, a segment covered by the secure
 * range is not writable.  secrp_prot_en[31:28] enables the range and
 * cde_secrp at PIF+0x24 selects the segments.
 */
static int ls2010_otp_check_write(struct ls2010_otp *otp, unsigned int off)
{
	unsigned int seg = off >> LS2010_SEG_SHIFT;
	u32 lck, val, secen, secrp;

	if (seg >= LS2010_SEG_COUNT)
		return -EINVAL;

	lck = readl(otp->base + LS2010_PIF_OFFSET + LS2010_PIF_LCKWD +
		    (seg / 8) * 4);
	val = (lck >> ((seg % 8) * 4)) & 0xf;

	if (!ls2010_lckwd_is_rw(val))
		return -EACCES;

	if (otp->nonsecure) {
		u32 nib;

		secen = readl(otp->base + LS2010_PIF_OFFSET +
			      LS2010_PIF_SECRP_EN);
		secrp = readl(otp->base + LS2010_PIF_OFFSET +
			      LS2010_PIF_SECRP);

		/*
		 * secrp_prot_en[31:28]: the secure range is active when at
		 * least two of the four bits are set.
		 *
		 * cde_secrp has one 4-bit field per group of four segments.
		 * Values 0000/0001/0010/0100/1000 mark the group as
		 * non-secure; any other value marks it secure, so a
		 * non-secure access gets NA.
		 */
		nib = (secrp >> ((seg / 4) * 4)) & 0xf;
		if (hweight32(secen >> 28) >= 2 &&
		    !(nib == 0 || nib == 1 || nib == 2 || nib == 4 ||
		      nib == 8))
			return -EACCES;
	}

	return 0;
}

/*
 * Program one 32-bit word.  Only the bytes covered by [pos, hi) are
 * touched; bytes outside the requested range keep their current value.
 */
static int ls2010_otp_write_word(struct ls2010_otp *otp, unsigned int off,
				 const u8 *buf, unsigned int pos,
				 unsigned int hi)
{
	unsigned int wa = pos & ~3U;
	unsigned int i;
	u32 want = 0;
	u32 old, prog, rb;
	bool programmed;
	int ret;

	ret = ls2010_otp_wait_ready(otp);
	if (ret)
		return ret;

	ret = ls2010_otp_check_write(otp, wa);
	if (ret)
		return ret;

	old = readl(otp->base + LS2010_OTP2_OFFSET + wa);

	for (i = pos; i < hi; i++)
		want |= (u32)buf[i - off] << ((i - wa) * 8);

	if (otp->strict_write) {
		for (i = pos; i < hi; i++) {
			u8 have = (old >> ((i - wa) * 8)) & 0xff;
			u8 want_byte = buf[i - off];

			/*
			 * A 1 that the caller wants to become 0 would need
			 * an erase; OTP cannot do that.
			 */
			if (have & (u8)~want_byte) {
				dev_err_ratelimited(otp->dev,
						    "cannot clear bits at 0x%x: have %02x want %02x\n",
						    i, have, want_byte);
				return -EIO;
			}
		}
	}

	prog = want & ~old;
	programmed = prog != 0;
	if (programmed) {
		ls2010_otp_clear_perm_irq(otp);
		writel(prog, otp->base + LS2010_OTP2_OFFSET + wa);
	}

	ret = ls2010_otp_wait_ready(otp);
	if (ret)
		return ret;

	rb = readl(otp->base + LS2010_OTP2_OFFSET + wa);
	if (otp->strict_write) {
		for (i = pos; i < hi; i++) {
			u8 have = (rb >> ((i - wa) * 8)) & 0xff;

			if (have != buf[i - off])
				return -EIO;
		}
	} else if ((rb & want) != want) {
		return -EIO;
	}

	if (programmed &&
	    readl(otp->base + LS2010_CFG_OFFSET + LS2010_CFG_INTRPT_ST) &
	    LS2010_CFG_INTRPT_PERM) {
		ls2010_otp_clear_perm_irq(otp);
		return -EACCES;
	}

	return 0;
}

static int ls2010_otp_write(void *priv, unsigned int off, void *val,
			    size_t len)
{
	struct ls2010_otp *otp = priv;
	const u8 *buf = val;
	unsigned int pos, end;
	int ret = 0;

	if (otp->read_only)
		return -EROFS;
	if (off < otp->write_start || off > otp->size ||
	    len > otp->size - off || (size_t)off + len > otp->write_end)
		return -EACCES;
	if (!len)
		return 0;

	end = off + len;

	mutex_lock(&otp->lock);
	for (pos = off; pos < end;) {
		unsigned int wa = pos & ~3U;
		unsigned int hi = min_t(unsigned int, end, wa + 4);

		ret = ls2010_otp_write_word(otp, off, buf, pos, hi);
		if (ret)
			break;
		pos = hi;
	}
	mutex_unlock(&otp->lock);

	return ret;
}

static const char *ls2010_lckwd_name(u32 val)
{
	if (ls2010_lckwd_is_rw(val))
		return "RW";
	if (val == 3 || val == 7 || val == 11)
		return "RO";
	return "NA";
}

static void ls2010_otp_dump_state(struct ls2010_otp *otp)
{
	u32 ver, pif0, lck0, lck1, lv2, secen, secrp, intr, status;
	unsigned int frozen_rw = 0;
	int i;

	ver = readl(otp->base + LS2010_CFG_OFFSET + LS2010_CFG_VERSION);
	pif0 = readl(otp->base + LS2010_PIF_OFFSET + LS2010_PIF_TEST_FLAGS);
	lck0 = readl(otp->base + LS2010_PIF_OFFSET + LS2010_PIF_LCKWD);
	lck1 = readl(otp->base + LS2010_PIF_OFFSET + LS2010_PIF_LCKWD + 4);
	lv2 = readl(otp->base + LS2010_PIF_OFFSET + LS2010_PIF_LV2LCK);
	secen = readl(otp->base + LS2010_PIF_OFFSET + LS2010_PIF_SECRP_EN);
	secrp = readl(otp->base + LS2010_PIF_OFFSET + LS2010_PIF_SECRP);
	intr = readl(otp->base + LS2010_CFG_OFFSET + LS2010_CFG_INTRPT_ST);
	status = readl(otp->base + LS2010_CFG_OFFSET + LS2010_CFG_STATUS);

	dev_info(otp->dev,
		 "version=%08x hnonsec=%u PIF+0x00=%08x lv2lck=%08x\n",
		 ver, otp->nonsecure, pif0, lv2);
	dev_info(otp->dev,
		 "lckwd=%08x %08x secrp_en=%x secrp=%08x intrpt=%08x status=%08x\n",
		 lck0, lck1, secen >> 28, secrp, intr, status);

	for (i = 0; i < LS2010_SEG_COUNT; i++) {
		u32 val = (lck0 >> ((i % 8) * 4)) & 0xf;
		u32 lv2val;
		bool frozen;

		if (i >= 8)
			val = (lck1 >> ((i % 8) * 4)) & 0xf;

		lv2val = (lv2 >> ((i / 8) * 4)) & 0xf;
		frozen = !ls2010_lv2lck_is_rw(lv2val);

		if (frozen && ls2010_lckwd_is_rw(val))
			frozen_rw++;

		dev_info(otp->dev,
			 "seg%02d [0x%03x-0x%03x] lckwd=%u %s lv2=%u %s%s\n",
			 i, i * LS2010_SEG_BYTES,
			 i * LS2010_SEG_BYTES + LS2010_SEG_BYTES - 1,
			 val, ls2010_lckwd_name(val),
			 lv2val, ls2010_lv2lck_name(lv2val),
			 frozen && ls2010_lckwd_is_rw(val) ?
			 " (RW policy frozen)" : "");
	}

	if (frozen_rw)
		dev_warn(otp->dev,
			 "%u segment(s) have cde_lckwd=RW frozen by cde_lv2lck; data stays writable but the policy can no longer be changed\n",
			 frozen_rw);

	/*
	 * key_header[0..15] live at OTP2 0xc8..0xe7.  Each entry is
	 * 16-bit: offset[15:8], length[7:4], type[3:0].  This is only a
	 * diagnostic dump; key material itself is never printed.
	 *
	 * The key area may be inside a secure range, so only touch it when
	 * the board explicitly asks for the dump.
	 */
	if (!of_property_read_bool(otp->dev->of_node,
				   "linkedsemi,dump-key-headers"))
		return;

	for (i = 0; i < 16; i++) {
		u32 v = readl(otp->base + LS2010_OTP2_OFFSET + 0xc8 +
			      (i / 2) * 4);
		u16 h = (i % 2) ? (v >> 16) : (v & 0xffff);

		dev_dbg(otp->dev, "key_header[%d]: off=%u len=%u type=%u\n",
			i, (h >> 8) & 0xff, (h >> 4) & 0xf, h & 0xf);
	}
}

static int ls2010_otp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct nvmem_device *nvmem;
	struct nvmem_config config = {};
	struct ls2010_otp *otp;
	struct resource *res;
	struct clk *clk;
	u32 range[2], period_ns, ver;
	int ret;

	otp = devm_kzalloc(dev, sizeof(*otp), GFP_KERNEL);
	if (!otp)
		return -ENOMEM;

	otp->dev = dev;
	otp->size = LS2010_OTP2_SIZE;
	otp->read_only = true;
	otp->strict_write = !of_property_read_bool(dev->of_node,
						   "linkedsemi,relaxed-write");
	mutex_init(&otp->lock);

	/*
	 * PIF/CFG/PTM live in the second page (+0x1100 and above).  A DT
	 * "reg" of only 0x1000 maps the data window, but the first CFG
	 * read faults outside the mapping.  Catch that before ioremap.
	 */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (res && resource_size(res) < LS2010_OTP_MAX_ACCESS_OFFSET)
		return dev_err_probe(dev, -EINVAL,
				     "reg window %#llx too small, need at least %#x\n",
				     (unsigned long long)resource_size(res),
				     LS2010_OTP_MAX_ACCESS_OFFSET);

	otp->base = devm_platform_ioremap_resource_byname(pdev, "otp");
	if (IS_ERR(otp->base))
		return dev_err_probe(dev, PTR_ERR(otp->base),
				     "failed to map OTP aperture\n");

	/*
	 * The SoC soft registers live in the cpu0_sys syscon on LS2010.
	 * The phandle is optional.  otp_hnonsec decides whether the
	 * secure-range check applies; otp_init is only logged because
	 * the IP's own CFG+0x20 is the authoritative init status.
	 */
	if (of_find_property(dev->of_node, "linkedsemi,syscfg", NULL)) {
		u32 v;

		otp->syscfg = syscon_regmap_lookup_by_phandle(dev->of_node,
							      "linkedsemi,syscfg");
		if (IS_ERR(otp->syscfg))
			return dev_err_probe(dev, PTR_ERR(otp->syscfg),
					     "failed to get syscfg regmap\n");

		ret = regmap_read(otp->syscfg, LS2010_SYS_OTP_HNONSEC, &v);
		if (ret) {
			dev_warn(dev,
				 "failed to read otp_hnonsec (%d), assuming non-secure\n",
				 ret);
			otp->nonsecure = true;
		} else {
			/* otp_hnonsec is 1-bit: 1 = non-secure, 0 = secure */
			otp->nonsecure = v & BIT(0);
		}

		if (!regmap_read(otp->syscfg, LS2010_SYS_OTP_INIT, &v))
			dev_dbg(dev, "SoC otp_init=%u\n", v & 1U);
	} else {
		otp->nonsecure = true;
	}

	/*
	 * Both clocks are optional: a board that wires them always-on can
	 * omit the properties.  clk_xtl drives the controller state
	 * machine; clk_ahb is required for any register access.
	 */
	clk = devm_clk_get_optional_enabled(dev, "xtl");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to enable clk_xtl\n");

	/*
	 * The 20..100 ns period is a hard-macro/RTL sign-off value, not a
	 * runtime configuration knob.  Warn if the DT's expected period
	 * does not match the actual clock, so a wrong clock tree is
	 * caught early.
	 */
	if (clk && !of_property_read_u32(dev->of_node,
					 "linkedsemi,xtl-period-ns",
					 &period_ns)) {
		unsigned long rate = clk_get_rate(clk);

		if (rate) {
			unsigned long actual_ns =
				DIV_ROUND_CLOSEST(1000000000UL, rate);

			if (actual_ns != period_ns)
				dev_warn(dev,
					 "clk_xtl period %lu ns, DT says %u ns\n",
					 actual_ns, period_ns);
		}
	}

	clk = devm_clk_get_optional_enabled(dev, "ahb");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to enable clk_ahb\n");

	otp->rst = devm_reset_control_get_optional_exclusive(dev, "otp");
	if (IS_ERR(otp->rst))
		return dev_err_probe(dev, PTR_ERR(otp->rst),
				     "failed to get OTP reset\n");
	if (otp->rst) {
		ret = reset_control_deassert(otp->rst);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to deassert OTP reset\n");
	}

	ret = ls2010_otp_wait_ready(otp);
	if (ret)
		return dev_err_probe(dev, ret, "OTP initialization timeout\n");

	ver = readl(otp->base + LS2010_CFG_OFFSET + LS2010_CFG_VERSION);
	if (ver != LS2010_OTP_VERSION_EXPECT)
		dev_warn(dev, "OTP version %#010x, expected %#010x\n",
			 ver, LS2010_OTP_VERSION_EXPECT);

	/*
	 * Opt-in write support.  The range is expressed in whole 128-byte
	 * segments because cde_lckwd locks at that granularity.  Without
	 * this property the NVMEM device is read-only, which is the safe
	 * default on a production chip.
	 */
	if (!of_property_read_u32_array(dev->of_node,
					"linkedsemi,writable-range",
					range, 2)) {
		if (range[1] && !(range[0] % LS2010_SEG_BYTES) &&
		    !(range[1] % LS2010_SEG_BYTES) &&
		    range[0] <= otp->size &&
		    range[1] <= otp->size - range[0]) {
			otp->write_start = range[0];
			otp->write_end = range[0] + range[1];
			otp->read_only = false;
		} else {
			dev_warn(dev,
				 "invalid writable-range <%#x %#x>, must be 128-byte aligned and inside OTP2; forcing read-only\n",
				 range[0], range[1]);
		}
	}

	/*
	 * cde_lv2lck is not part of this precheck.  It freezes the
	 * cde_lckwd register, not the OTP2 cells: a segment with
	 * cde_lckwd=RW stays writable even when cde_lv2lck is RO
	 * (AN p38).  Only cde_lckwd and the secure range can make this
	 * check fail.  ls2010_otp_dump_state() reports the frozen-RW
	 * case separately.
	 */
	if (!otp->read_only) {
		unsigned int seg;

		for (seg = otp->write_start >> LS2010_SEG_SHIFT;
		     seg <= (otp->write_end - 1) >> LS2010_SEG_SHIFT; seg++) {
			if (ls2010_otp_check_write(otp,
						   seg << LS2010_SEG_SHIFT))
				dev_warn(dev,
					 "writable-range covers locked/secure seg%02u\n",
					 seg);
		}
	}

	ls2010_otp_dump_state(otp);

	config.dev = dev;
	config.name = "linkedsemi-otp";
	config.owner = THIS_MODULE;
	config.priv = otp;
	config.size = otp->size;
	config.word_size = 1;
	config.stride = 1;
	config.type = NVMEM_TYPE_OTP;
	config.read_only = otp->read_only;
	config.reg_read = ls2010_otp_read;
	config.reg_write = otp->read_only ? NULL : ls2010_otp_write;

	nvmem = devm_nvmem_register(dev, &config);
	if (IS_ERR(nvmem))
		return dev_err_probe(dev, PTR_ERR(nvmem),
				     "failed to register nvmem\n");

	platform_set_drvdata(pdev, otp);

	dev_info(dev, "OTP2: %u bytes, %s%s\n", otp->size,
		 otp->read_only ? "read-only" : "writable range enabled",
		 otp->strict_write ? "" : " (relaxed write)");

	return 0;
}

static int ls2010_otp_suspend(struct device *dev)
{
	return 0;
}

static int ls2010_otp_resume(struct device *dev)
{
	struct ls2010_otp *otp = dev_get_drvdata(dev);
	int ret;

	if (!otp)
		return 0;

	ret = ls2010_otp_wait_ready(otp);
	if (ret)
		dev_err(dev, "OTP re-initialization failed: %d\n", ret);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ls2010_otp_pm_ops, ls2010_otp_suspend,
				ls2010_otp_resume);

static const struct of_device_id ls2010_otp_of_match[] = {
	{ .compatible = "linkedsemi,ls2010-otp" },
	{ }
};
MODULE_DEVICE_TABLE(of, ls2010_otp_of_match);

static struct platform_driver ls2010_otp_driver = {
	.probe = ls2010_otp_probe,
	.driver = {
		.name = "linkedsemi-otp",
		.of_match_table = ls2010_otp_of_match,
		.pm = &ls2010_otp_pm_ops,
	},
};
module_platform_driver(ls2010_otp_driver);

MODULE_DESCRIPTION("Linkedsemi LS2010 Secure OTP NVMEM provider");
MODULE_LICENSE("GPL");
