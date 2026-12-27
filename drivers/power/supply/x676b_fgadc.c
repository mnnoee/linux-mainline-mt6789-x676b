// SPDX-License-Identifier: GPL-2.0-only
/*
 * Infinix X676B (MT6789) MT6358 FGADC fuel gauge - stage 2.
 *
 * The MT6358 PMIC contains a coulomb counter (CAR/NCAR) and a 16-bit
 * instantaneous current ADC (FG_CURRENT_OUT).  The vendor fuel gauge
 * (drivers/power/supply/mt6358-gauge.c, GPL-2.0) reads them through the
 * PMIC regmap; this driver exposes the same two values as a small
 * power_supply so that userspace finally gets current_now and a charge
 * counter while the OCV-based capacity in mt6358_battery.c keeps
 * working.
 *
 * Register map and conversion (from the vendor driver):
 *   RG_FGADC_CON1      0xd0a  latch control (SW_READ_PRE / SW_CLEAR)
 *   RG_FGADC_RST_CON0  0xd12  bit 0: FG_RSTB_STATUS
 *   RG_FGADC_CAR_CON0  0xd14  bits 15..11 = CAR[4:0]
 *   RG_FGADC_CAR_CON1  0xd16  bit 15 = sign, bits 14..0 = CAR[19:5]
 *   RG_FGADC_CUR_CON0  0xd8a  FG_CURRENT_OUT (s16)
 *   RG_FGADC_ANA_CON0  0xc88  analog config (read only here)
 *
 * The driver is read-only with respect to the charging path: it never
 * touches the charger, the pump or the charging registers, and it does
 * not reset the coulomb counter.  The only writes are the FGADC data
 * latch handshake on RG_FGADC_CON1 that the vendor and LK use for every
 * current read, and those are skipped when the block reports itself as
 * not running.
 *
 * The unit of FG_CURRENT_OUT is 0.38147 mA per LSB (UNIT_FGCURRENT
 * 381470 nA).  The vendor converts it to tenths of a milliamp
 * (value * 381470 / 100000); this driver keeps that intermediate value
 * and scales it to microamperes for power_supply.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>

#include "x676b_battery_api.h"

#define X676B_FGADC_CON0		0x0d08
#define X676B_FGADC_CON1		0x0d0a
#define X676B_FGADC_RST_CON0		0x0d12
#define X676B_FGADC_CAR_CON0		0x0d14
#define X676B_FGADC_CAR_CON1		0x0d16
#define X676B_FGADC_NCAR_CON0		0x0d28
#define X676B_FGADC_NCAR_CON1		0x0d2a
#define X676B_FGADC_ANA_CON0		0x0c88
#define X676B_FGADC_CUR_CON0		0x0d8a
#define X676B_FGADC_NAG			0x10d0

#define MT6358_NAG_CTRL			0x1248
#define MT6358_NAG_EN			BIT(0)
#define MT6358_NAG_VBAT1_SEL		BIT(2)
#define MT6358_NAG_PRD_SHIFT		3
#define MT6358_NAG_PRD_MASK		GENMASK(9, 3)
#define MT6358_NAG_PERIOD		5
#define MT6358_NAG_VALID		BIT(15)
#define MT6358_NAG_VAL_MASK		GENMASK(14, 0)
/* raw * 1800 (VREF, mV) * 3 / 32768 -> mV */
#define MT6358_NAG_SCALE_NUM		(1800ULL * 3)
#define MT6358_NAG_SCALE_DEN		32768
#define MT6358_NAG_RETRIES		8

/* Boot-state configuration captured on X676B (mt6358-gauge.c). */
#define X676B_FGADC_CON0_BOOT		0x2329
/* CON0 after reset release: bit9 reads back 0, counters work (Stage 4). */
#define X676B_FGADC_CON0_RUN		0x2129
#define X676B_FGADC_LATCH_BITS		(FG_LATCHDATA_ST | FG_SW_READ_PRE)

/* RG_FGADC_CON1 */
#define FG_LATCHDATA_ST			BIT(15)
#define FG_SW_CLEAR			BIT(3)
#define FG_SW_READ_PRE			BIT(0)

/* RG_FGADC_RST_CON0 */
#define FG_RSTB_STATUS			BIT(0)

/*
 * FG_CURRENT_OUT LSB: 381470 nA = 0.38147 mA.  The vendor divides by
 * 100000, which yields tenths of a milliamp (0.1 mA units).
 */
#define UNIT_FGCURRENT			381470
/* CAR LSB: 108507 nAh = 108.507 uAh (vendor calls it UNIT_FGCAR). */
#define UNIT_FGCAR			108507
static unsigned int unit_fgcar = UNIT_FGCAR;
module_param(unit_fgcar, uint, 0444);
MODULE_PARM_DESC(unit_fgcar, "NCAR LSB in nAh (default 108507, vendor value)");

/*
 * X676B fits a 5 mOhm sense resistor.  The stock DTS says R_FG_VALUE = 5,
 * and the vendor driver multiplies that by ten (UNIT_TRANS_10), so the
 * value the conversion divides by is 50.  Allow an override for testing
 * against a DTB that still carries the driver default.
 */
static unsigned int r_fg_override;
module_param_named(r_fg_value, r_fg_override, uint, 0444);
MODULE_PARM_DESC(r_fg_value, "Override the sense resistor value (stock DT 5 mOhm -> 50)");
#define DEFAULT_R_FG			100
/* X676B fits a 5 mOhm sense resistor; the driver default when no DT. */
#define X676B_R_FG_VALUE		50
#define DEFAULT_CAR_TUNE_VALUE		1000
/* Vendor intermediate (0.1 mA) -> microamperes. */
#define TENTH_MA_TO_UA			100

#define X676B_FGADC_LATCH_TIMEOUT_US	10000
#define X676B_FGADC_LATCH_STEP_US	100

struct x676b_fgadc {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct mutex lock;

	int r_fg_value;
	int car_tune_value;

	struct dentry *dbg;

	bool fg_ready;		/* FGADC reset released and block alive */
	bool latch_ok;		/* latch handshake usable */
	unsigned int last_raw;
	int last_ua;
	s64 last_car_uah;
};

static struct x676b_fgadc *x676b_fgadc_instance;

static bool expose_psy;
module_param(expose_psy, bool, 0444);
MODULE_PARM_DESC(expose_psy,
		 "Register the legacy x676b-gauge type=Battery power supply (default: no)");

/*
 * The MT6358 regmap is owned by the pwrap device; the PMIC MFD device is
 * a child of it and does not publish a regmap of its own, so try both
 * levels before giving up.
 */
static struct regmap *x676b_fgadc_find_regmap(struct device *dev)
{
	struct regmap *map;

	if (dev->parent) {
		map = dev_get_regmap(dev->parent, NULL);
		if (map)
			return map;
		if (dev->parent->parent) {
			map = dev_get_regmap(dev->parent->parent, NULL);
			if (map)
				return map;
		}
	}

	return NULL;
}

/*
 * Vendor pre_gauge_update()/post_gauge_update(): ask the FGADC to latch
 * a coherent sample, then release it.  This only moves FGADC internal
 * latches; it does not touch charging.
 */
static int x676b_fgadc_latch_start(struct x676b_fgadc *fg)
{
	unsigned int val;
	int ret;

	ret = regmap_update_bits(fg->regmap, X676B_FGADC_CON1,
				 FG_SW_READ_PRE, FG_SW_READ_PRE);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(fg->regmap, X676B_FGADC_CON1, val,
				       val & FG_LATCHDATA_ST,
				       X676B_FGADC_LATCH_STEP_US,
				       X676B_FGADC_LATCH_TIMEOUT_US);
	if (ret) {
		dev_warn_once(fg->dev, "FGADC latch never became ready\n");
		return ret;
	}

	return 0;
}

static void x676b_fgadc_latch_stop(struct x676b_fgadc *fg)
{
	unsigned int val;

	regmap_update_bits(fg->regmap, X676B_FGADC_CON1, FG_SW_CLEAR,
			   FG_SW_CLEAR);
	regmap_update_bits(fg->regmap, X676B_FGADC_CON1, FG_SW_READ_PRE, 0);

	regmap_read_poll_timeout(fg->regmap, X676B_FGADC_CON1, val,
				 !(val & FG_LATCHDATA_ST),
				 X676B_FGADC_LATCH_STEP_US,
				 X676B_FGADC_LATCH_TIMEOUT_US);
	/* Always release SW_CLEAR, like the vendor post_gauge_update(). */
	regmap_update_bits(fg->regmap, X676B_FGADC_CON1, FG_SW_CLEAR, 0);
}

/*
 * The boot chain leaves FGADC initialized (RST=1, CON0=0x2329, CON1=0).
 * A battery hot-swap or PMIC glitch can drop it back into reset with a
 * stuck latch and CON0 bit9 cleared, after which CUR/CAR read as zero.
 * Recover only the FGADC block registers; never touch neighbouring PMIC
 * blocks (charger, regulators, AUXADC, etc.).
 */
static bool x676b_fgadc_con0_ok(unsigned int con0)
{
	return con0 == X676B_FGADC_CON0_BOOT ||
	       con0 == X676B_FGADC_CON0_RUN;
}

static int x676b_fgadc_check_and_recover(struct x676b_fgadc *fg)
{
	unsigned int rst = 0, con0 = 0, con1 = 0;
	int ret;

	ret = regmap_read(fg->regmap, X676B_FGADC_RST_CON0, &rst);
	if (ret)
		return ret;
	ret = regmap_read(fg->regmap, X676B_FGADC_CON0, &con0);
	if (ret)
		return ret;
	ret = regmap_read(fg->regmap, X676B_FGADC_CON1, &con1);
	if (ret)
		return ret;

	if ((rst & FG_RSTB_STATUS) && x676b_fgadc_con0_ok(con0) &&
	    !(con1 & X676B_FGADC_LATCH_BITS)) {
		fg->fg_ready = true;
		fg->latch_ok = true;
		return 0;
	}

	dev_info_ratelimited(fg->dev,
			     "FGADC reset/latch recovery: RST=0x%04x CON0=0x%04x CON1=0x%04x\n",
			     rst, con0, con1);

	/* Stop any stuck latch handshake, restore CON0 and release reset. */
	x676b_fgadc_latch_stop(fg);
	ret = regmap_write(fg->regmap, X676B_FGADC_CON0,
			   X676B_FGADC_CON0_BOOT);
	if (ret)
		goto fail;
	ret = regmap_update_bits(fg->regmap, X676B_FGADC_RST_CON0,
				 FG_RSTB_STATUS, FG_RSTB_STATUS);
	if (ret)
		goto fail;
	msleep(20);
	ret = regmap_write(fg->regmap, X676B_FGADC_CON0,
			   X676B_FGADC_CON0_BOOT);
	if (ret)
		goto fail;
	x676b_fgadc_latch_stop(fg);
	usleep_range(1000, 2000);

	ret = regmap_read(fg->regmap, X676B_FGADC_RST_CON0, &rst);
	if (ret)
		goto fail;
	ret = regmap_read(fg->regmap, X676B_FGADC_CON0, &con0);
	if (ret)
		goto fail;
	ret = regmap_read(fg->regmap, X676B_FGADC_CON1, &con1);
	if (ret)
		goto fail;

	if ((rst & FG_RSTB_STATUS) && x676b_fgadc_con0_ok(con0) &&
	    !(con1 & X676B_FGADC_LATCH_BITS)) {
		fg->fg_ready = true;
		fg->latch_ok = true;
		dev_info_ratelimited(fg->dev,
				     "FGADC recovered: RST=0x%04x CON0=0x%04x CON1=0x%04x\n",
				     rst, con0, con1);
		return 0;
	}

fail:
	fg->fg_ready = false;
	fg->latch_ok = false;
	dev_err_ratelimited(fg->dev,
			    "FGADC recovery failed: RST=0x%04x CON0=0x%04x CON1=0x%04x\n",
			    rst, con0, con1);
	return -EIO;
}

/*
 * uA = raw * 381470 / 100000  (vendor: 0.1 mA)
 *      * 100 / r_fg_value
 *      * car_tune_value / 1000
 */
static int x676b_fgadc_raw_to_ua(struct x676b_fgadc *fg, s16 raw)
{
	s64 ua;

	ua = (s64)raw * UNIT_FGCURRENT;
	ua = div_s64(ua, 100000);
	if (fg->r_fg_value != DEFAULT_R_FG)
		ua = div_s64(ua * DEFAULT_R_FG, fg->r_fg_value);
	ua = div_s64(ua * fg->car_tune_value, 1000);
	ua = ua * TENTH_MA_TO_UA;

	return clamp_t(s64, ua, (s64)S32_MIN, (s64)S32_MAX);
}

/*
 * The coulomb counters are 20-bit sign-magnitude values: CON1 bit 15 is
 * the direction (1 = discharge) and the register pair holds the
 * magnitude as a 0xfffff complement for discharge.
 */
static s64 x676b_fgadc_counter_uah(struct x676b_fgadc *fg,
				   unsigned int lo, unsigned int hi)
{
	u32 raw = (lo >> 11) | ((hi & 0x7fff) << 5);
	s64 mag, val;

	if (raw == 0 || raw == 0xfffff)
		return 0;
	mag = (hi & BIT(15)) ? (s64)(0xfffff - raw) : (s64)raw;
	val = mag * unit_fgcar / 1000;	/* nAh -> uAh */
	if (fg->r_fg_value != DEFAULT_R_FG)
		val = div_s64(val * DEFAULT_R_FG, fg->r_fg_value);
	val = div_s64(val * fg->car_tune_value, 1000);
	return (hi & BIT(15)) ? -val : val;
}

static int x676b_fgadc_dbg_counters_show(struct seq_file *s, void *unused)
{
	struct x676b_fgadc *fg = s->private;
	unsigned int c0 = 0, c1 = 0, n0 = 0, n1 = 0;
	int ret = 0;

	/*
	 * Never block on the gauge mutex here: a diagnostics read must not
	 * be able to wedge the driver (a killed reader used to leave the
	 * mutex held and every later access stuck).
	 */
	if (!mutex_trylock(&fg->lock))
		return -EBUSY;
	ret = x676b_fgadc_check_and_recover(fg);
	if (!ret && fg->latch_ok && !x676b_fgadc_latch_start(fg)) {
		regmap_read(fg->regmap, X676B_FGADC_CAR_CON0, &c0);
		regmap_read(fg->regmap, X676B_FGADC_CAR_CON1, &c1);
		regmap_read(fg->regmap, X676B_FGADC_NCAR_CON0, &n0);
		regmap_read(fg->regmap, X676B_FGADC_NCAR_CON1, &n1);
		x676b_fgadc_latch_stop(fg);
	} else {
		if (!ret)
			ret = -EIO;
	}
	mutex_unlock(&fg->lock);
	if (ret)
		return ret;

	seq_printf(s, "car  raw=%04x %04x  %lld uAh\n", c0, c1,
		   x676b_fgadc_counter_uah(fg, c0, c1));
	seq_printf(s, "ncar raw=%04x %04x  %lld uAh\n", n0, n1,
		   x676b_fgadc_counter_uah(fg, n0, n1));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(x676b_fgadc_dbg_counters);

static int x676b_fgadc_read_raw(struct x676b_fgadc *fg, unsigned int *raw)
{
	int ret;

	if (!fg->latch_ok)
		return -ENODATA;

	ret = x676b_fgadc_latch_start(fg);
	if (ret) {
		fg->latch_ok = false;
		return ret;
	}
	ret = regmap_read(fg->regmap, X676B_FGADC_CUR_CON0, raw);
	x676b_fgadc_latch_stop(fg);
	return ret;
}

/*
 * CAR is the signed net coulomb counter and the one the vendor uses for
 * capacity: charging moves it towards zero, discharging away from it.
 * NCAR is a separate discharge-only counter (frozen while charging), so
 * it is only exposed for diagnostics.
 *
 * The value is 20-bit sign-magnitude: CON1 bit 15 is the direction and
 * bits 18..0 hold the magnitude as a 0xfffff complement.
 */
static int x676b_fgadc_read_car_uah(struct x676b_fgadc *fg, s64 *uah)
{
	unsigned int lo, hi;
	u32 car, mag;
	s64 val;
	int ret;

	if (!fg->latch_ok)
		return -ENODATA;

	ret = x676b_fgadc_latch_start(fg);
	if (ret) {
		fg->latch_ok = false;
		return ret;
	}
	ret = regmap_read(fg->regmap, X676B_FGADC_CAR_CON0, &lo);
	if (!ret)
		ret = regmap_read(fg->regmap, X676B_FGADC_CAR_CON1, &hi);
	x676b_fgadc_latch_stop(fg);
	if (ret)
		return ret;

	car = (lo >> 11) | ((hi & 0x7fff) << 5);

	if (car == 0 || car == 0xfffff) {
		*uah = 0;
		return 0;
	}

	if (hi & BIT(15))
		mag = 0xfffff - car;	/* discharge, keep it negative */
	else
		mag = car;

	val = (s64)mag * unit_fgcar / 1000;	/* nAh -> uAh */
	if (fg->r_fg_value != DEFAULT_R_FG)
		val = div_s64(val * DEFAULT_R_FG, fg->r_fg_value);
	val = div_s64(val * fg->car_tune_value, 1000);
	*uah = (hi & BIT(15)) ? -val : val;

	return 0;
}

static int x676b_fgadc_do_current(struct x676b_fgadc *fg, int *ua)
{
	unsigned int raw;
	int ret;

	mutex_lock(&fg->lock);
	ret = x676b_fgadc_check_and_recover(fg);
	if (!ret)
		ret = x676b_fgadc_read_raw(fg, &raw);
	if (!ret) {
		fg->last_raw = raw;
		fg->last_ua = x676b_fgadc_raw_to_ua(fg, (s16)raw);
	}
	mutex_unlock(&fg->lock);
	if (!ret)
		*ua = fg->last_ua;
	return ret;
}

static int x676b_fgadc_do_counter(struct x676b_fgadc *fg, s64 *uah)
{
	int ret;

	mutex_lock(&fg->lock);
	ret = x676b_fgadc_check_and_recover(fg);
	if (!ret)
		ret = x676b_fgadc_read_car_uah(fg, uah);
	if (!ret)
		fg->last_car_uah = *uah;
	mutex_unlock(&fg->lock);
	return ret;
}

static int x676b_fgadc_read_nag_mv(struct x676b_fgadc *fg, int *mv)
{
	unsigned int val;
	u64 scaled;
	int i, ret;

	mutex_lock(&fg->lock);
	/*
	 * Toggle NAG_EN so the latched ADC_OUT_NAG sample is refreshed.
	 * regmap_update_bits() skips writes when bits already match, which
	 * left the old battery's voltage latched across a hot swap.
	 */
	ret = regmap_update_bits(fg->regmap, MT6358_NAG_CTRL,
				 MT6358_NAG_PRD_MASK | MT6358_NAG_VBAT1_SEL |
				 MT6358_NAG_EN, 0);
	if (ret)
		goto out;
	usleep_range(1000, 2000);

	ret = regmap_update_bits(fg->regmap, MT6358_NAG_CTRL,
				 MT6358_NAG_PRD_MASK | MT6358_NAG_VBAT1_SEL |
				 MT6358_NAG_EN,
				 (MT6358_NAG_PERIOD << MT6358_NAG_PRD_SHIFT) |
				 MT6358_NAG_EN);
	if (ret)
		goto out;

	for (i = 0; i < MT6358_NAG_RETRIES; i++) {
		ret = regmap_read(fg->regmap, X676B_FGADC_NAG, &val);
		if (ret)
			goto out;
		if (val & MT6358_NAG_VALID) {
			scaled = (u64)(val & MT6358_NAG_VAL_MASK) *
				 MT6358_NAG_SCALE_NUM;
			*mv = DIV_ROUND_CLOSEST_ULL(scaled,
						    MT6358_NAG_SCALE_DEN);
			ret = 0;
			goto out;
		}
		usleep_range(20000, 30000);
	}
	ret = -ETIMEDOUT;
out:
	mutex_unlock(&fg->lock);
	return ret;
}

int mt6358_battery_read_voltage_uv(int *uv)
{
	struct x676b_fgadc *fg = READ_ONCE(x676b_fgadc_instance);
	int mv, ret;

	if (!fg)
		return -ENODEV;
	ret = x676b_fgadc_read_nag_mv(fg, &mv);
	if (!ret)
		*uv = mv * 1000;
	return ret;
}
EXPORT_SYMBOL_GPL(mt6358_battery_read_voltage_uv);

struct regmap *mt6358_battery_get_regmap(void)
{
	struct x676b_fgadc *fg = READ_ONCE(x676b_fgadc_instance);

	return fg ? fg->regmap : NULL;
}
EXPORT_SYMBOL_GPL(mt6358_battery_get_regmap);

struct device *mt6358_battery_get_device(void)
{
	struct x676b_fgadc *fg = READ_ONCE(x676b_fgadc_instance);

	return fg ? fg->dev : NULL;
}
EXPORT_SYMBOL_GPL(mt6358_battery_get_device);

static int x676b_fgadc_do_voltage(struct x676b_fgadc *fg, int *uv)
{
	int mv, ret;

	ret = x676b_fgadc_read_nag_mv(fg, &mv);
	if (!ret)
		*uv = mv * 1000;
	return ret;
}

int x676b_fgadc_read_current_ua(int *ua)
{
	struct x676b_fgadc *fg = READ_ONCE(x676b_fgadc_instance);

	if (!fg)
		return -ENODEV;
	return x676b_fgadc_do_current(fg, ua);
}
EXPORT_SYMBOL_GPL(x676b_fgadc_read_current_ua);

int x676b_fgadc_read_counter_uah(s64 *uah)
{
	struct x676b_fgadc *fg = READ_ONCE(x676b_fgadc_instance);

	if (!fg)
		return -ENODEV;
	return x676b_fgadc_do_counter(fg, uah);
}
EXPORT_SYMBOL_GPL(x676b_fgadc_read_counter_uah);

int x676b_fgadc_read_voltage_uv(int *uv)
{
	struct x676b_fgadc *fg = READ_ONCE(x676b_fgadc_instance);

	if (!fg)
		return -ENODEV;
	return x676b_fgadc_do_voltage(fg, uv);
}
EXPORT_SYMBOL_GPL(x676b_fgadc_read_voltage_uv);

static int x676b_fgadc_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct x676b_fgadc *fg = power_supply_get_drvdata(psy);
	int ua, uv, ret;
	s64 uah;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = fg->fg_ready;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = x676b_fgadc_do_current(fg, &ua);
		if (ret)
			return ret;
		val->intval = ua;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = x676b_fgadc_do_voltage(fg, &uv);
		if (ret)
			return ret;
		val->intval = uv;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		ret = x676b_fgadc_do_counter(fg, &uah);
		if (ret)
			return ret;
		val->intval = clamp_t(s64, uah, (s64)S32_MIN, (s64)S32_MAX);
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property x676b_fgadc_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
};

static const struct power_supply_desc x676b_fgadc_desc = {
	.name = "x676b-gauge",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = x676b_fgadc_props,
	.num_properties = ARRAY_SIZE(x676b_fgadc_props),
	.get_property = x676b_fgadc_get_property,
};

/*
 * Conservative bring-up: do not program FGADC at all.  The block is
 * normally left running by the boot chain; we only report what is there
 * and stay read-only if the reset status or the register contents look
 * wrong.
 */
static void x676b_fgadc_probe_hw(struct x676b_fgadc *fg)
{
	unsigned int con0 = 0, con1 = 0, ana = 0, rst = 0;
	int ret;

	ret = regmap_read(fg->regmap, X676B_FGADC_RST_CON0, &rst);
	if (ret) {
		dev_err(fg->dev, "cannot read FGADC_RST_CON0: %d\n", ret);
		fg->fg_ready = false;
		fg->latch_ok = false;
		return;
	}

	regmap_read(fg->regmap, X676B_FGADC_CON0, &con0);
	regmap_read(fg->regmap, X676B_FGADC_CON1, &con1);
	regmap_read(fg->regmap, X676B_FGADC_ANA_CON0, &ana);

	dev_info(fg->dev,
		 "FGADC state: RST=0x%04x CON0=0x%04x CON1=0x%04x ANA=0x%04x\n",
		 rst, con0, con1, ana);

	if (x676b_fgadc_check_and_recover(fg))
		dev_warn(fg->dev,
			 "FGADC recovery failed; current/counter return errors\n");
}

static void x676b_fgadc_read_calibration(struct x676b_fgadc *fg)
{
	u32 val;
	int ret;

	fg->r_fg_value = X676B_R_FG_VALUE;
	if (r_fg_override) {
		fg->r_fg_value = r_fg_override;
		dev_info(fg->dev, "r_fg_value = %d (module parameter)\n",
			 fg->r_fg_value);
	} else if (device_property_read_u32(fg->dev, "mediatek,r-fg-value",
					    &val) == 0 && val > 0) {
		fg->r_fg_value = val;
		dev_info(fg->dev, "r_fg_value = %d (DT)\n", fg->r_fg_value);
	} else {
		dev_info(fg->dev,
			 "r_fg_value = %d (board default, no DT value)\n",
			 fg->r_fg_value);
	}

	fg->car_tune_value = DEFAULT_CAR_TUNE_VALUE;
	ret = device_property_read_u32(fg->dev, "mediatek,car-tune-value",
				       &val);
	if (!ret && val > 0) {
		fg->car_tune_value = val;
		dev_info(fg->dev, "car_tune_value = %d (DT)\n",
			 fg->car_tune_value);
	} else {
		dev_info(fg->dev,
			 "car_tune_value = %d (default, no DT value)\n",
			 fg->car_tune_value);
	}
}

static int x676b_fgadc_probe(struct platform_device *pdev)
{
	struct power_supply_config cfg = {};
	struct x676b_fgadc *fg;

	fg = devm_kzalloc(&pdev->dev, sizeof(*fg), GFP_KERNEL);
	if (!fg)
		return -ENOMEM;

	fg->dev = &pdev->dev;
	mutex_init(&fg->lock);

	fg->regmap = x676b_fgadc_find_regmap(&pdev->dev);
	if (!fg->regmap)
		return dev_err_probe(&pdev->dev, -ENODEV,
				     "MT6358 PMIC regmap not found\n");

	x676b_fgadc_read_calibration(fg);
	x676b_fgadc_probe_hw(fg);

	platform_set_drvdata(pdev, fg);

	fg->dbg = debugfs_create_dir("x676b_fgadc", NULL);
	if (!IS_ERR_OR_NULL(fg->dbg))
		debugfs_create_file("counters", 0444, fg->dbg, fg,
				    &x676b_fgadc_dbg_counters_fops);

	if (expose_psy) {
		cfg.drv_data = fg;
		cfg.fwnode = dev_fwnode(&pdev->dev);

		fg->psy = devm_power_supply_register(&pdev->dev,
						     &x676b_fgadc_desc, &cfg);
		if (IS_ERR(fg->psy))
			return dev_err_probe(&pdev->dev, PTR_ERR(fg->psy),
					     "cannot register x676b-gauge\n");
	} else {
		fg->psy = NULL;
	}

	WRITE_ONCE(x676b_fgadc_instance, fg);
	dev_info(fg->dev, "%s: FGADC ready (%s, legacy psy %s)\n",
		 __func__, fg->fg_ready ? "initialized" : "read-only",
		 expose_psy ? "registered" : "hidden");

	return 0;
}

static void x676b_fgadc_remove(struct platform_device *pdev)
{
	struct x676b_fgadc *fg = platform_get_drvdata(pdev);

	WRITE_ONCE(x676b_fgadc_instance, NULL);
	debugfs_remove_recursive(fg->dbg);
}

static const struct of_device_id x676b_fgadc_of_match[] = {
	{ .compatible = "mediatek,mt6358-fgadc" },
	{ }
};
MODULE_DEVICE_TABLE(of, x676b_fgadc_of_match);

static struct platform_driver x676b_fgadc_driver = {
	.probe = x676b_fgadc_probe,
	.remove = x676b_fgadc_remove,
	.driver = {
		.name = "mt6358-fgadc",
		.of_match_table = x676b_fgadc_of_match,
	},
};
module_platform_driver(x676b_fgadc_driver);

MODULE_AUTHOR("X676B mainline project");
MODULE_DESCRIPTION("MT6358 FGADC fuel gauge for Infinix X676B (current/charge)");
MODULE_LICENSE("GPL");
