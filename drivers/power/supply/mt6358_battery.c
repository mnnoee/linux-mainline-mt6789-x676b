// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6358/MT6366 PMIC battery monitor.
 *
 * Reads the battery voltage from the PMIC NAG ADC (continuous battery
 * voltage monitor) and estimates the state of charge from the open
 * circuit voltage. Charging status is taken from the charger power
 * supply referenced by the "power-supplies" device tree property.
 *
 * The NAG ADC register layout and the conversion formula are taken from
 * the vendor MT6358 fuel gauge driver (drivers/power/supply/mt6358-gauge.c).
 */

#include <linux/devm-helpers.h>
#include <linux/delay.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>

#include "x676b_battery_profile.h"
#include "x676b_battery_api.h"

#define MT6358_NAG_CTRL			0x1248
#define MT6358_NAG_EN			BIT(0)
#define MT6358_NAG_VBAT1_SEL		BIT(2)
#define MT6358_NAG_PRD_SHIFT		3
#define MT6358_NAG_PRD_MASK		GENMASK(9, 3)
#define MT6358_NAG_PERIOD		5

#define MT6358_ADC_OUT_NAG		0x10d0
#define MT6358_NAG_VALID		BIT(15)
#define MT6358_NAG_VAL_MASK		GENMASK(14, 0)

/*
 * The vendor formula returns tenths of a millivolt:
 *   raw * 1800 (VREF, mV) * 10 * 3 / 32768
 * Drop the *10 to get real millivolts.
 */
#define MT6358_NAG_SCALE_NUM		(1800ULL * 3)
#define MT6358_NAG_SCALE_DEN		32768

#define MT6358_BAT_RETRIES		8

struct mt6358_bat {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock;
	struct power_supply *psy;
};

static struct mt6358_bat *mt6358_bat_instance;

static bool expose_psy;
module_param(expose_psy, bool, 0444);
MODULE_PARM_DESC(expose_psy,
		 "Register the legacy mt6358_battery type=Battery power supply (default: no)");

/*
 * Stock X676B OCV profiles (battery0/battery2, 5 temperature tables each)
 * come from the vendor live.dts; see x676b_battery_profile.h.  The vendor
 * fuel-gauge algorithm itself is not ported: capacity is derived from the
 * open-circuit voltage and the battery temperature only.
 */
static int profile_select;
module_param(profile_select, int, 0444);
MODULE_PARM_DESC(profile_select, "Stock battery profile to use: 0 or 2 (default 0)");

static int mt6358_bat_raw_to_mv(unsigned int raw)
{
	u64 val = (u64)(raw & MT6358_NAG_VAL_MASK) * MT6358_NAG_SCALE_NUM;

	return DIV_ROUND_CLOSEST_ULL(val, MT6358_NAG_SCALE_DEN);
}

static int mt6358_bat_read_mv(struct mt6358_bat *bat, int *mv)
{
	unsigned int val;
	int i, ret;

	mutex_lock(&bat->lock);
	/*
	 * Toggle NAG_EN so the latched ADC_OUT_NAG sample is refreshed.
	 * regmap_update_bits() does not write when the bits already match,
	 * which left the old battery's voltage latched across a hot swap.
	 */
	ret = regmap_update_bits(bat->regmap, MT6358_NAG_CTRL,
				 MT6358_NAG_PRD_MASK | MT6358_NAG_VBAT1_SEL |
				 MT6358_NAG_EN, 0);
	if (ret)
		goto out;
	usleep_range(1000, 2000);

	ret = regmap_update_bits(bat->regmap, MT6358_NAG_CTRL,
				 MT6358_NAG_PRD_MASK | MT6358_NAG_VBAT1_SEL |
				 MT6358_NAG_EN,
				 (MT6358_NAG_PERIOD << MT6358_NAG_PRD_SHIFT) |
				 MT6358_NAG_EN);
	if (ret)
		goto out;

	for (i = 0; i < MT6358_BAT_RETRIES; i++) {
		ret = regmap_read(bat->regmap, MT6358_ADC_OUT_NAG, &val);
		if (ret)
			goto out;

		if (val & MT6358_NAG_VALID) {
			*mv = mt6358_bat_raw_to_mv(val);
			ret = 0;
			goto out;
		}

		usleep_range(20000, 30000);
	}
	ret = -ETIMEDOUT;
out:
	mutex_unlock(&bat->lock);
	return ret;
}

int mt6358_battery_read_voltage_uv(int *uv)
{
	struct mt6358_bat *bat = READ_ONCE(mt6358_bat_instance);
	int mv, ret;

	if (!bat)
		return -ENODEV;
	ret = mt6358_bat_read_mv(bat, &mv);
	if (!ret)
		*uv = mv * 1000;
	return ret;
}
EXPORT_SYMBOL_GPL(mt6358_battery_read_voltage_uv);

struct regmap *mt6358_battery_get_regmap(void)
{
	struct mt6358_bat *bat = READ_ONCE(mt6358_bat_instance);

	return bat ? bat->regmap : NULL;
}
EXPORT_SYMBOL_GPL(mt6358_battery_get_regmap);

struct device *mt6358_battery_get_device(void)
{
	struct mt6358_bat *bat = READ_ONCE(mt6358_bat_instance);

	return bat ? bat->dev : NULL;
}
EXPORT_SYMBOL_GPL(mt6358_battery_get_device);

static u32 x676b_profile_q(const struct x676b_profile_point *tbl, int mv)
{
	int i;

	if (mv >= tbl[0].v)
		return 0;

	for (i = 1; i < X676B_PROFILE_POINTS; i++) {
		if (mv >= tbl[i].v) {
			int v_hi = tbl[i - 1].v;
			int v_lo = tbl[i].v;
			u32 q_hi = tbl[i - 1].q;
			u32 q_lo = tbl[i].q;

			if (v_hi == v_lo)
				return q_lo;
			return q_hi + DIV_ROUND_CLOSEST((u32)(v_hi - mv) *
						       (q_lo - q_hi),
						       v_hi - v_lo);
		}
	}

	return tbl[X676B_PROFILE_POINTS - 1].q;
}

static u32 x676b_profile_q_temp(
	const struct x676b_profile_point (*prof)[X676B_PROFILE_POINTS],
	int mv, int temp)
{
	int i;

	if (temp >= x676b_profile_temp[0])
		return x676b_profile_q(prof[0], mv);

	for (i = 1; i < X676B_PROFILE_TEMPS; i++) {
		if (temp >= x676b_profile_temp[i]) {
			int t_hi = x676b_profile_temp[i - 1];
			int t_lo = x676b_profile_temp[i];
			u32 q_hi = x676b_profile_q(prof[i - 1], mv);
			u32 q_lo = x676b_profile_q(prof[i], mv);

			return q_lo + DIV_ROUND_CLOSEST((u32)(temp - t_lo) *
						       (q_hi - q_lo),
						       t_hi - t_lo);
		}
	}

	return x676b_profile_q(prof[X676B_PROFILE_TEMPS - 1], mv);
}

static int mt6358_bat_get_temp(struct mt6358_bat *bat)
{
	struct power_supply *psy;
	union power_supply_propval val;
	int temp = 25;

	psy = power_supply_get_by_name("x676b-battery");
	if (!psy)
		return temp;
	if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val))
		temp = val.intval / 10;
	power_supply_put(psy);

	return temp;
}

static int mt6358_bat_capacity(struct mt6358_bat *bat, int mv)
{
	const struct x676b_profile_point (*prof)[X676B_PROFILE_POINTS];
	int temp = mt6358_bat_get_temp(bat);
	u32 q, full;

	prof = profile_select == 2 ? battery2_profile : battery0_profile;
	q = x676b_profile_q_temp(prof, mv, temp);
	full = x676b_profile_q_temp(prof, 0, temp);
	if (!full)
		return 0;

	return clamp_t(int, 100 - DIV_ROUND_CLOSEST(q * 100, full), 0, 100);
}

static struct power_supply *mt6358_bat_get_charger(struct mt6358_bat *bat)
{
	struct power_supply *psy;
	struct fwnode_handle *fwnode;

	fwnode = dev_fwnode(bat->dev);
	if (fwnode) {
		psy = power_supply_get_by_reference(fwnode, "mediatek,charger");
		if (!IS_ERR_OR_NULL(psy))
			return psy;
	}

	/* Fallback: the RT9470D/RT9471 lives on i2c-5 at address 0x53 */
	return power_supply_get_by_name("rt9471-5-0053");
}

static int mt6358_bat_get_charger_status(struct mt6358_bat *bat)
{
	struct power_supply *psy;
	union power_supply_propval val;
	int ret;

	psy = mt6358_bat_get_charger(bat);
	if (IS_ERR_OR_NULL(psy))
		return POWER_SUPPLY_STATUS_UNKNOWN;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_STATUS, &val);
	power_supply_put(psy);

	return ret ? POWER_SUPPLY_STATUS_UNKNOWN : val.intval;
}

static int mt6358_bat_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct mt6358_bat *bat = power_supply_get_drvdata(psy);
	int mv, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = mt6358_bat_get_charger_status(bat);
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "MT6358 PMIC";
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = mt6358_bat_read_mv(bat, &mv);
		if (ret)
			return ret;
		val->intval = mv * 1000;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = mt6358_bat_read_mv(bat, &mv);
		if (ret)
			return ret;
		val->intval = mt6358_bat_capacity(bat, mv);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property mt6358_bat_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_MODEL_NAME,
};

static const struct power_supply_desc mt6358_bat_desc = {
	.name = "mt6358_battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = mt6358_bat_props,
	.num_properties = ARRAY_SIZE(mt6358_bat_props),
	.get_property = mt6358_bat_get_property,
};

static int mt6358_bat_probe(struct platform_device *pdev)
{
	struct mt6397_chip *mt6397 = dev_get_drvdata(pdev->dev.parent);
	struct power_supply_config cfg = {};
	struct mt6358_bat *bat;

	bat = devm_kzalloc(&pdev->dev, sizeof(*bat), GFP_KERNEL);
	if (!bat)
		return -ENOMEM;

	bat->dev = &pdev->dev;
	bat->regmap = mt6397->regmap;
	mutex_init(&bat->lock);

	platform_set_drvdata(pdev, bat);

	if (!expose_psy) {
		WRITE_ONCE(mt6358_bat_instance, bat);
		dev_info(&pdev->dev,
			 "NAG voltage provider ready (legacy psy hidden; expose_psy=1 to register)\n");
		return 0;
	}

	cfg.drv_data = bat;
	cfg.fwnode = dev_fwnode(&pdev->dev);

	bat->psy = devm_power_supply_register(&pdev->dev, &mt6358_bat_desc,
					      &cfg);
	if (IS_ERR(bat->psy))
		return dev_err_probe(&pdev->dev, PTR_ERR(bat->psy),
				     "Failed to register battery\n");

	WRITE_ONCE(mt6358_bat_instance, bat);
	return 0;
}

static const struct of_device_id mt6358_bat_of_match[] = {
	{ .compatible = "mediatek,mt6358-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6358_bat_of_match);

static struct platform_driver mt6358_bat_driver = {
	.probe = mt6358_bat_probe,
	.driver = {
		.name = "mt6358-battery",
		.of_match_table = mt6358_bat_of_match,
	},
};
module_platform_driver(mt6358_bat_driver);

MODULE_AUTHOR("X676B mainline port");
MODULE_DESCRIPTION("MT6358 PMIC battery monitor");
MODULE_LICENSE("GPL");
