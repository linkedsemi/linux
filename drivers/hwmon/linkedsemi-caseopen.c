// SPDX-License-Identifier: GPL-2.0
/*
 * Linkedsemi LS2010 case-open (chassis intrusion) driver.
 *
 * The LS2010 does not have the QSH APP_PMU CASEOPEN_CTRL block.  Its manual
 * (CMU910PIX User Manual, 3.1.12 CPU1_SYS_CFG) documents the always-on
 * case-open state in two "dummy" registers at base 0x60500000:
 *
 *   cpu1_dummy0     (0x17c)  bit1 s_vbat_ie   input enable (1 = function mode)
 *                            bit0 s_vbat_clr  reset of case-open state, active high
 *   cpu1_rd_dummy0  (0x18c)  bit0 s_vbat_state 0 = case-open detected (triggered)
 *                                              1 = cleared (reset)
 *
 * The state lives in the VBAT domain, so it is retained across a main-power
 * loss; the only documented way to clear it is s_vbat_clr.  There is no C908
 * interrupt for it (the interrupt table has no such source; the QSH IRQ 21 is
 * LPC0 on this SoC), so the state is polled.  OpenBMC's ChassisIntrusionSensor
 * already polls its hwmon input once per second.
 *
 * hwmon files, matching the ABI the OpenBMC dbus-sensors stack expects from
 * the Zephyr hwmon layer:
 *
 *   label             "hwmon_caseopen" (from the DT label property)
 *   intrusion1_input  0 = normal, 1 = intrusion latched since boot or the
 *                     last clear
 *   rearm             write anything to clear s_vbat_clr and re-arm; this is
 *                     the only way userspace clears the latch
 *
 * The standard Linux hwmon attribute intrusion0_alarm is also provided; it
 * has the same value and writing 0 to it re-arms as well.
 *
 * A software latch mirrors the hardware state so that once an intrusion has
 * been observed it is reported until rearm, even if the hardware state were
 * to return to "cleared" before the next poll.  A latched state found at
 * probe time is a genuine pre-boot intrusion record (the state is VBAT
 * retained), so it is kept and reported, not cleared.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/hwmon.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/sysfs.h>

#define DRV_NAME			"linkedsemi-caseopen"

/* CPU1_SYS_CFG register offsets and fields, per CMU910PIX UM 3.1.12.96/100. */
#define LS2010_CASEOPEN_CTRL		0x17c
#define LS2010_CASEOPEN_STATE		0x18c

#define LS2010_CASEOPEN_INPUT_EN	BIT(1)	/* s_vbat_ie */
#define LS2010_CASEOPEN_CLR		BIT(0)	/* s_vbat_clr, active high */
#define LS2010_CASEOPEN_STATE_BIT	BIT(0)	/* s_vbat_state, 0 = triggered */

struct ls_caseopen_soc_data {
	u32 ctrl_off;
	u32 state_off;
};

struct ls_caseopen {
	struct device *dev;
	struct regmap *syscfg;
	const struct ls_caseopen_soc_data *soc;
	struct mutex lock;	/* protects latched and serializes rearm */
	bool latched;
	u32 last_state;
};

/* Caller must hold cp->lock. */
static int ls_caseopen_refresh(struct ls_caseopen *cp)
{
	u32 state;
	int ret;

	ret = regmap_read(cp->syscfg, cp->soc->state_off, &state);
	if (ret)
		return ret;

	cp->last_state = state;
	if (!(state & LS2010_CASEOPEN_STATE_BIT))
		cp->latched = true;

	return 0;
}

static int ls_caseopen_rearm(struct ls_caseopen *cp)
{
	int ret;

	mutex_lock(&cp->lock);

	/*
	 * Assert s_vbat_clr (and make sure the input stays enabled), give the
	 * VBAT-domain state machine a moment, then release the clear so
	 * detection is armed again.  regmap_update_bits() keeps the reserved
	 * and undocumented bits untouched.
	 */
	ret = regmap_update_bits(cp->syscfg, cp->soc->ctrl_off,
				 LS2010_CASEOPEN_INPUT_EN | LS2010_CASEOPEN_CLR,
				 LS2010_CASEOPEN_INPUT_EN | LS2010_CASEOPEN_CLR);
	if (ret)
		goto out;

	/* The VBAT domain may run on a slow always-on clock; hold the clear. */
	usleep_range(1000, 2000);

	ret = regmap_update_bits(cp->syscfg, cp->soc->ctrl_off,
				 LS2010_CASEOPEN_CLR, 0);
	if (ret)
		goto out;

	/* Let the state settle (and re-assert if the chassis is still open). */
	usleep_range(1000, 2000);

	cp->latched = false;
	ret = ls_caseopen_refresh(cp);
	if (!ret && cp->latched)
		dev_warn(cp->dev, "case-open still asserted after rearm (chassis open?)\n");

out:
	mutex_unlock(&cp->lock);
	return ret;
}

static ssize_t intrusion1_input_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct ls_caseopen *cp = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&cp->lock);
	ret = ls_caseopen_refresh(cp);
	if (ret) {
		mutex_unlock(&cp->lock);
		return ret;
	}
	ret = sysfs_emit(buf, "%d\n", cp->latched ? 1 : 0);
	mutex_unlock(&cp->lock);

	return ret;
}

static ssize_t rearm_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct ls_caseopen *cp = dev_get_drvdata(dev);
	int ret;

	ret = ls_caseopen_rearm(cp);
	if (ret)
		return ret;

	return count;
}

static DEVICE_ATTR_RO(intrusion1_input);
static DEVICE_ATTR_WO(rearm);

static struct attribute *ls_caseopen_attrs[] = {
	&dev_attr_intrusion1_input.attr,
	&dev_attr_rearm.attr,
	NULL,
};
ATTRIBUTE_GROUPS(ls_caseopen);

static umode_t ls_caseopen_is_visible(const void *drvdata,
				      enum hwmon_sensor_types type,
				      u32 attr, int channel)
{
	if (type != hwmon_intrusion || attr != hwmon_intrusion_alarm ||
	    channel != 0)
		return 0;

	return 0644;
}

static int ls_caseopen_hwmon_read(struct device *dev,
				  enum hwmon_sensor_types type, u32 attr,
				  int channel, long *val)
{
	struct ls_caseopen *cp = dev_get_drvdata(dev);
	int ret;

	if (type != hwmon_intrusion || attr != hwmon_intrusion_alarm)
		return -EOPNOTSUPP;

	mutex_lock(&cp->lock);
	ret = ls_caseopen_refresh(cp);
	if (!ret)
		*val = cp->latched ? 1 : 0;
	mutex_unlock(&cp->lock);

	return ret;
}

static int ls_caseopen_hwmon_write(struct device *dev,
				   enum hwmon_sensor_types type, u32 attr,
				   int channel, long val)
{
	struct ls_caseopen *cp = dev_get_drvdata(dev);

	if (type != hwmon_intrusion || attr != hwmon_intrusion_alarm)
		return -EOPNOTSUPP;
	if (val != 0)
		return -EINVAL;

	return ls_caseopen_rearm(cp);
}

static const struct hwmon_ops ls_caseopen_hwmon_ops = {
	.is_visible = ls_caseopen_is_visible,
	.read = ls_caseopen_hwmon_read,
	.write = ls_caseopen_hwmon_write,
};

static const struct hwmon_channel_info *ls_caseopen_hwmon_info[] = {
	HWMON_CHANNEL_INFO(intrusion, HWMON_INTRUSION_ALARM),
	NULL
};

static const struct hwmon_chip_info ls_caseopen_chip_info = {
	.ops = &ls_caseopen_hwmon_ops,
	.info = ls_caseopen_hwmon_info,
};

static int ls_caseopen_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ls_caseopen *cp;
	struct device *hwmon;
	u32 ctrl;
	int ret;

	cp = devm_kzalloc(dev, sizeof(*cp), GFP_KERNEL);
	if (!cp)
		return -ENOMEM;

	cp->dev = dev;
	cp->soc = of_device_get_match_data(dev);
	if (!cp->soc)
		return dev_err_probe(dev, -ENODEV, "missing SoC data\n");

	cp->syscfg = syscon_regmap_lookup_by_phandle(dev->of_node,
						     "linkedsemi,syscfg");
	if (IS_ERR(cp->syscfg))
		return dev_err_probe(dev, PTR_ERR(cp->syscfg),
				     "failed to get CPU1_SYS_CFG syscon\n");

	mutex_init(&cp->lock);

	/*
	 * Enable the VBAT-domain input before reading the state.  Do not clear
	 * it here: a triggered state at boot is a retained record of an
	 * intrusion that happened while the BMC was off.
	 */
	ret = regmap_update_bits(cp->syscfg, cp->soc->ctrl_off,
				 LS2010_CASEOPEN_INPUT_EN | LS2010_CASEOPEN_CLR,
				 LS2010_CASEOPEN_INPUT_EN);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable case-open input\n");

	usleep_range(1000, 2000);

	ret = regmap_read(cp->syscfg, cp->soc->ctrl_off, &ctrl);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read case-open control\n");
	if (!(ctrl & LS2010_CASEOPEN_INPUT_EN))
		dev_warn(dev, "s_vbat_ie did not stick (ctrl 0x%08x)\n", ctrl);

	mutex_lock(&cp->lock);
	ret = ls_caseopen_refresh(cp);
	mutex_unlock(&cp->lock);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read case-open state\n");

	hwmon = devm_hwmon_device_register_with_info(dev, "caseopen", cp,
						     &ls_caseopen_chip_info,
						     ls_caseopen_groups);
	if (IS_ERR(hwmon))
		return dev_err_probe(dev, PTR_ERR(hwmon),
				     "failed to register hwmon device\n");

	dev_info(dev, "case-open ctrl 0x%08x state 0x%08x: %s%s\n",
		 ctrl, cp->last_state,
		 cp->latched ? "TRIGGERED" : "clear",
		 cp->latched ? " (retained until rearm)" : "");

	return 0;
}

static const struct ls_caseopen_soc_data ls2010_caseopen_data = {
	.ctrl_off = LS2010_CASEOPEN_CTRL,
	.state_off = LS2010_CASEOPEN_STATE,
};

static const struct of_device_id ls_caseopen_of_match[] = {
	{ .compatible = "linkedsemi,ls2010-caseopen",
	  .data = &ls2010_caseopen_data },
	{ }
};
MODULE_DEVICE_TABLE(of, ls_caseopen_of_match);

static struct platform_driver ls_caseopen_driver = {
	.probe = ls_caseopen_probe,
	.driver = {
		.name = DRV_NAME,
		.of_match_table = ls_caseopen_of_match,
	},
};
module_platform_driver(ls_caseopen_driver);

MODULE_DESCRIPTION("Linkedsemi LS2010 case-open (chassis intrusion) driver");
MODULE_LICENSE("GPL");
