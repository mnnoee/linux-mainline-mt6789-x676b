// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6366/MT6358 PMIC thermal sensors (PMIC die and buck rails).
 *
 * The PMIC exposes four temperature sensors through AUXADC channels
 * (chip_temp, vcore_temp, vproc_temp, vgpu_temp) with trim data in the
 * MT6366 eFuse cell.  This driver only reads AUXADC channels and eFuse
 * data through the standard IIO/nvmem APIs; it never writes to the PMIC.
 *
 * Conversion follows the vendor pmic_temp.c:
 *   raw -> mV : (raw * 1800) >> 12
 *   mV  -> mC : intercept + slope1 * mV / slope2
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/iio/consumer.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/thermal.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#define MT6366_NUM_SENSORS		4
#define MT6366_VREF_MV			1800
#define MT6366_ADC_BITS			12
#define MT6366_PULLUP_MV		1800
#define MT6366_DEFAULT_O_VTS		1600
#define MT6366_DEFAULT_DEGC_CALI	50

#define MT6366_TEMP_MIN_MC		(-40000)
#define MT6366_TEMP_MAX_MC		150000

struct mt6366_sensor_cal {
	s64 slope1;
	s64 slope2;
	s64 intercept;
};

struct mt6366_thermal;

struct mt6366_sensor {
	struct mt6366_thermal *priv;
	int id;
};

struct mt6366_thermal {
	struct device *dev;
	struct iio_channel *chan[MT6366_NUM_SENSORS];
	struct mt6366_sensor sensors[MT6366_NUM_SENSORS];
	struct mt6366_sensor_cal cal[MT6366_NUM_SENSORS];
	struct thermal_zone_device *tz[MT6366_NUM_SENSORS];
	int degc_cali;
	int o_slope;
	int o_slope_sign;
	int id;
	int pullup_volt;
	int adc_cali_en;
	int o_vts[MT6366_NUM_SENSORS];
};

static const char * const mt6366_chan_names[MT6366_NUM_SENSORS] = {
	"pmic6366_ts1",
	"pmic6366_ts2",
	"pmic6366_ts3",
	"pmic6366_ts4",
};

static const int mt6366_cali_factor[MT6366_NUM_SENSORS] = {
	1681, 1863, 1863, 1863,
};

static void mt6366_calc_params(struct mt6366_thermal *priv)
{
	int i;

	for (i = 0; i < MT6366_NUM_SENSORS; i++) {
		s64 factor = mt6366_cali_factor[i];
		s64 vbe_t;
		s64 denom;

		priv->cal[i].slope1 = 100LL * 1000 * 10;

		if (priv->o_slope_sign == 0)
			priv->cal[i].slope2 = -(factor + priv->o_slope);
		else
			priv->cal[i].slope2 = -(factor - priv->o_slope);

		vbe_t = -(s64)(((s64)priv->o_vts[i] *
				priv->pullup_volt) / 4096) * 1000;

		if (priv->o_slope_sign == 0)
			denom = -(factor + priv->o_slope * 10);
		else
			denom = -(factor - priv->o_slope * 10);
		if (!denom)
			denom = -factor;

		priv->cal[i].intercept = (vbe_t * 1000) / denom;
		priv->cal[i].intercept +=
			(s64)priv->degc_cali * (1000 / 2);
	}
}

static int mt6366_load_calibration(struct mt6366_thermal *priv)
{
	struct device *dev = priv->dev;
	struct nvmem_cell *cell;
	size_t len = 0;
	u8 *buf;
	u16 w[6];
	int i;

	priv->degc_cali = MT6366_DEFAULT_DEGC_CALI;
	priv->o_slope = 0;
	priv->o_slope_sign = 0;
	priv->id = 1;
	priv->pullup_volt = MT6366_PULLUP_MV;
	priv->adc_cali_en = 0;
	for (i = 0; i < MT6366_NUM_SENSORS; i++)
		priv->o_vts[i] = MT6366_DEFAULT_O_VTS;

	cell = devm_nvmem_cell_get(dev, "mt6366_e_data");
	if (IS_ERR(cell))
		return dev_err_probe(dev, PTR_ERR(cell),
				     "failed to get mt6366_e_data nvmem cell\n");

	buf = nvmem_cell_read(cell, &len);
	if (IS_ERR(buf))
		return dev_err_probe(dev, PTR_ERR(buf),
				     "failed to read mt6366_e_data\n");
	if (len != 12) {
		kfree(buf);
		return dev_err_probe(dev, -EINVAL,
				     "unexpected mt6366_e_data length %zu\n",
				     len);
	}
	for (i = 0; i < 6; i++)
		w[i] = get_unaligned_le16(buf + i * 2);
	kfree(buf);

	priv->adc_cali_en = (w[0] & BIT(8)) >> 8;
	if (!priv->adc_cali_en) {
		dev_info(dev,
			 "MT6366 ADC calibration disabled in eFuse; using defaults\n");
		goto out;
	}

	priv->o_vts[0] = w[1] & GENMASK(12, 0);
	priv->o_vts[1] = w[4] & GENMASK(12, 0);
	priv->o_vts[2] = w[5] & GENMASK(12, 0);
	priv->o_vts[3] = (w[3] & GENMASK(15, 5)) >> 5;

	priv->degc_cali = w[0] & GENMASK(5, 0);
	priv->o_slope_sign = (w[2] & BIT(8)) >> 8;
	priv->o_slope = w[2] & GENMASK(5, 0);
	priv->id = (w[3] & BIT(4)) >> 4;

	if (priv->id == 0)
		priv->o_slope = 0;
	if (priv->degc_cali < 38 || priv->degc_cali > 60)
		priv->degc_cali = 53;

out:
	mt6366_calc_params(priv);
	dev_info(dev,
		 "MT6366 cali=%d degc=%d slope=%d sign=%d id=%d o_vts=%d/%d/%d/%d\n",
		 priv->adc_cali_en, priv->degc_cali, priv->o_slope,
		 priv->o_slope_sign, priv->id,
		 priv->o_vts[0], priv->o_vts[1],
		 priv->o_vts[2], priv->o_vts[3]);
	return 0;
}

static int mt6366_read_temp_mc(struct mt6366_thermal *priv, int id,
			       int *temp_mc)
{
	int raw, ret, mv;
	s64 t;

	if (id < 0 || id >= MT6366_NUM_SENSORS)
		return -EINVAL;

	ret = iio_read_channel_raw(priv->chan[id], &raw);
	if (ret < 0)
		return ret;
	if (raw < 0 || raw > GENMASK(MT6366_ADC_BITS - 1, 0))
		return -ERANGE;

	mv = (int)(((s64)raw * MT6366_VREF_MV) >> MT6366_ADC_BITS);
	t = priv->cal[id].intercept +
	    (priv->cal[id].slope1 * mv) / priv->cal[id].slope2;

	if (t < MT6366_TEMP_MIN_MC || t > MT6366_TEMP_MAX_MC)
		return -ERANGE;

	*temp_mc = (int)t;
	return 0;
}

static int mt6366_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct mt6366_sensor *sensor = thermal_zone_device_priv(tz);

	if (!sensor || !sensor->priv)
		return -ENODEV;
	return mt6366_read_temp_mc(sensor->priv, sensor->id, temp);
}

static const struct thermal_zone_device_ops mt6366_tz_ops = {
	.get_temp = mt6366_get_temp,
};

static int mt6366_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6366_thermal *priv;
	int i, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->dev = dev;

	for (i = 0; i < MT6366_NUM_SENSORS; i++) {
		priv->chan[i] = devm_iio_channel_get(dev,
						     mt6366_chan_names[i]);
		if (IS_ERR(priv->chan[i]))
			return dev_err_probe(dev, PTR_ERR(priv->chan[i]),
					     "failed to get %s\n",
					     mt6366_chan_names[i]);
		priv->sensors[i].priv = priv;
		priv->sensors[i].id = i;
	}

	ret = mt6366_load_calibration(priv);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, priv);

	for (i = 0; i < MT6366_NUM_SENSORS; i++) {
		priv->tz[i] = devm_thermal_of_zone_register(dev, i,
							    &priv->sensors[i],
							    &mt6366_tz_ops);
		if (IS_ERR(priv->tz[i])) {
			ret = PTR_ERR(priv->tz[i]);
			if (ret == -ENODEV) {
				dev_info(dev,
					 "thermal zone for sensor %d not described\n",
					 i);
				priv->tz[i] = NULL;
				continue;
			}
			return dev_err_probe(dev, ret,
					     "failed to register sensor %d\n", i);
		}
	}

	dev_info(dev, "MT6366 PMIC thermal sensors registered\n");
	return 0;
}

static const struct of_device_id mt6366_thermal_of_match[] = {
	{ .compatible = "mediatek,mt6366-pmic-temp" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6366_thermal_of_match);

static struct platform_driver mt6366_thermal_driver = {
	.probe = mt6366_thermal_probe,
	.driver = {
		.name = "mt6366-pmic-temp",
		.of_match_table = mt6366_thermal_of_match,
	},
};
module_platform_driver(mt6366_thermal_driver);

MODULE_DESCRIPTION("MediaTek MT6366 PMIC thermal sensor driver");
MODULE_IMPORT_NS("IIO_CONSUMER");
MODULE_LICENSE("GPL");
