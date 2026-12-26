// SPDX-License-Identifier: GPL-2.0-only
/*
 * Richtek HL7138 2:1 charge pump driver (X676B, stage 1).
 *
 * Scope of this stage:
 *   - regmap access, device identification;
 *   - ADC (VBUS/IBUS/VBAT/IBAT/VOUT/TDIE) via a debugfs file and a
 *     read-only power_supply;
 *   - hardware protection programming, opt-in via DT;
 *   - optional IRQ that only logs status (clear semantics unverified).
 *
 * This driver deliberately does NOT enable the pump (register 0x02 is
 * never written) and does not raise VBUS. Fast charging is owned by
 * the future x676b_fc/PE5 layer and is gated by docs/fastcharge/PE5_SAFETY.md.
 *
 * Sources:
 *   drivers/power/supply (this tree) for API style;
 *   public GPL-2.0-only analog: temp/power/source/transsion/tc_hl7138.c
 *   (Transsion, commit 4ddc286c), used for register/ADC encodings;
 *   exact X676B binary hl7138.ko 1.0.7_MTK for cross-checking names and
 *   register addresses (see docs/fastcharge/HL7138.md).
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>

#define HL7138_REG_DEVINFO	0x00
#define HL7138_REG_INT		0x01
#define HL7138_REG_STATUS_A	0x05
#define HL7138_REG_STATUS_B	0x06
#define HL7138_REG_VBAT_OVP	0x08
#define HL7138_REG_IBAT_OCP	0x0a
#define HL7138_REG_VBUS_OVP	0x0b
#define HL7138_REG_VIN_OVP	0x0c
#define HL7138_REG_IBUS_OCP	0x0e
#define HL7138_REG_DPDM_CTRL	0x19
#define HL7138_REG_DPDM_STAT	0x1a
#define HL7138_REG_ADC_CTRL0	0x40
#define HL7138_REG_ADC_CTRL1	0x41
#define HL7138_REG_ADC_VBUS	0x42
#define HL7138_REG_ADC_IBUS	0x44
#define HL7138_REG_ADC_VBAT	0x46
#define HL7138_REG_ADC_IBAT	0x48
#define HL7138_REG_ADC_VTS	0x4a
#define HL7138_REG_ADC_VOUT	0x4c
#define HL7138_REG_ADC_TDIE	0x4e
#define HL7138_MAX_REG		0x4f

#define HL7138_DEV_ID_MASK	GENMASK(3, 0)
#define HL7138_DEV_ID		0x0a
#define HL7138_ADC_EN		BIT(0)

/* DPDM control (0x19): force DP/DM levels, RFC/QC detect. */
#define HL7138_DPDM_FORCE_DP_MASK	GENMASK(6, 5)
#define HL7138_DPDM_FORCE_DP_SHIFT	5
#define HL7138_DPDM_FORCE_DM_MASK	GENMASK(4, 3)
#define HL7138_DPDM_FORCE_DM_SHIFT	3
#define HL7138_DPDM_TECN_EN		BIT(7)
#define HL7138_DPDM_QC20_DET_DIS	0
#define HL7138_DPDM_QC20_DET		BIT(0)

/* Protection field masks (see tc_hl7138.h). */
#define HL7138_VBAT_OVP_MASK	GENMASK(5, 0)
#define HL7138_IBAT_OCP_MASK	GENMASK(5, 0)
#define HL7138_VBUS_OVP_MASK	GENMASK(3, 0)
#define HL7138_VIN_OVP_MASK	GENMASK(3, 0)
#define HL7138_IBUS_OCP_MASK	GENMASK(5, 0)

enum hl7138_adc_chan {
	HL7138_ADC_CH_VBUS = 0,
	HL7138_ADC_CH_IBUS,
	HL7138_ADC_CH_VBAT,
	HL7138_ADC_CH_IBAT,
	HL7138_ADC_CH_VOUT,
	HL7138_ADC_CH_TDIE,
	HL7138_ADC_CH_MAX,
};

static const u8 hl7138_adc_regs[HL7138_ADC_CH_MAX] = {
	[HL7138_ADC_CH_VBUS] = HL7138_REG_ADC_VBUS,
	[HL7138_ADC_CH_IBUS] = HL7138_REG_ADC_IBUS,
	[HL7138_ADC_CH_VBAT] = HL7138_REG_ADC_VBAT,
	[HL7138_ADC_CH_IBAT] = HL7138_REG_ADC_IBAT,
	[HL7138_ADC_CH_VOUT] = HL7138_REG_ADC_VOUT,
	[HL7138_ADC_CH_TDIE] = HL7138_REG_ADC_TDIE,
};

static const char *const hl7138_adc_names[HL7138_ADC_CH_MAX] = {
	[HL7138_ADC_CH_VBUS] = "vbus",
	[HL7138_ADC_CH_IBUS] = "ibus",
	[HL7138_ADC_CH_VBAT] = "vbat",
	[HL7138_ADC_CH_IBAT] = "ibat",
	[HL7138_ADC_CH_VOUT] = "vout",
	[HL7138_ADC_CH_TDIE] = "tdie",
};

struct hl7138_chip {
	struct device *dev;
	struct regmap *regmap;
	struct mutex adc_lock;
	struct power_supply *psy;
	struct dentry *debugfs;
	int irq;
	bool protections_applied;
	bool allow_dpdm;
	u32 vbat_ovp_uv;
	u32 ibat_ocp_ua;
	u32 vbus_ovp_uv;
	u32 vin_ovp_uv;
	u32 ibus_ocp_ua;
};

static int hl7138_read_adc_raw(struct hl7138_chip *chip, u8 reg, int *raw)
{
	u8 data[2];
	int ret;

	/* The RFC TA may have changed ADC registers; reset them each time. */
	ret = regmap_write(chip->regmap, HL7138_REG_ADC_CTRL1, 0x00);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->regmap, HL7138_REG_ADC_CTRL0,
				 HL7138_ADC_EN, HL7138_ADC_EN);
	if (ret)
		return ret;
	usleep_range(40000, 42000);

	ret = regmap_bulk_read(chip->regmap, reg, data, sizeof(data));
	if (ret)
		return ret;

	*raw = (data[0] << 4) | (data[1] & 0x0f);
	return 0;
}

/*
 * Returns: uV for voltage channels, uA for current channels, tenths of
 * degree Celsius for TDIE (power_supply convention).
 */
static int hl7138_get_adc(struct hl7138_chip *chip, enum hl7138_adc_chan ch,
			  int *val)
{
	int raw;
	int ret;

	mutex_lock(&chip->adc_lock);
	ret = hl7138_read_adc_raw(chip, hl7138_adc_regs[ch], &raw);
	mutex_unlock(&chip->adc_lock);
	if (ret)
		return ret;

	switch (ch) {
	case HL7138_ADC_CH_VBUS:
		*val = raw * 4000;
		break;
	case HL7138_ADC_CH_IBUS:
		*val = raw * 1100;
		break;
	case HL7138_ADC_CH_VBAT:
	case HL7138_ADC_CH_VOUT:
		*val = raw * 1250;
		break;
	case HL7138_ADC_CH_IBAT:
		*val = raw * 2200;
		break;
	case HL7138_ADC_CH_TDIE:
		*val = raw * 625 / 10000 * 10; /* °C -> tenths */
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static bool allow_dpdm_writes;
module_param(allow_dpdm_writes, bool, 0444);
MODULE_PARM_DESC(allow_dpdm_writes,
		 "Allow forcing D+/D- levels (can disrupt the USB link)");

/* dp/dm: 0=HIZ, 1=0V, 2=0.6V, 3=3.3V */
static int hl7138_set_dp_dm(struct hl7138_chip *chip, u8 dp, u8 dm,
			    bool rfc_detect)
{
	u8 val;

	if (dp > 3 || dm > 3)
		return -EINVAL;

	val = (dp << HL7138_DPDM_FORCE_DP_SHIFT) |
	      (dm << HL7138_DPDM_FORCE_DM_SHIFT);
	if (rfc_detect)
		val |= HL7138_DPDM_TECN_EN;

	return regmap_update_bits(chip->regmap, HL7138_REG_DPDM_CTRL,
				  HL7138_DPDM_FORCE_DP_MASK |
				  HL7138_DPDM_FORCE_DM_MASK |
				  HL7138_DPDM_TECN_EN, val);
}

static int hl7138_get_dp_dm(struct hl7138_chip *chip, bool *dp, bool *dm)
{
	int val, ret;

	ret = regmap_read(chip->regmap, HL7138_REG_DPDM_STAT, &val);
	if (ret)
		return ret;
	*dp = !!(val & BIT(1));
	*dm = !!(val & BIT(0));
	return 0;
}

static int hl7138_dpdm_show(struct seq_file *s, void *unused)
{
	struct hl7138_chip *chip = s->private;
	bool dp = false, dm = false;
	int ctrl = 0;

	if (hl7138_get_dp_dm(chip, &dp, &dm))
		seq_puts(s, "dp/dm read error\n");
	else
		seq_printf(s, "dp=%d dm=%d\n", dp, dm);
	if (!regmap_read(chip->regmap, HL7138_REG_DPDM_CTRL, &ctrl))
		seq_printf(s, "ctrl=0x%02x\n", ctrl);
	return 0;
}

static ssize_t hl7138_dpdm_write(struct file *file, const char __user *buf,
				 size_t len, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct hl7138_chip *chip = s->private;
	char kbuf[16];
	unsigned int dp, dm;

	if (!allow_dpdm_writes)
		return -EPERM;
	if (len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	if (sscanf(kbuf, "%u %u", &dp, &dm) != 2)
		return -EINVAL;
	if (hl7138_set_dp_dm(chip, dp, dm, false))
		return -EIO;
	return len;
}

/*
 * QC2.0 (HVDCP20) request. Levels per QC2.0 spec:
 *   5 V: DP=0.6V, DM=0V   9 V: DP=3.3V, DM=0.6V
 *  12 V: DP=0.6V, DM=0.6V
 * Disabled unless allow_qc=1 and the HL7138 die is below 60 C. It is a
 * bring-up primitive only: battery/PCB temperature gates live in
 * x676b_fc and are NOT checked here, so this must not be used in
 * production until that integration exists.
 */
static bool allow_qc;
module_param(allow_qc, bool, 0444);
MODULE_PARM_DESC(allow_qc, "Allow QC2.0 DPDM requests (bring-up only)");

static int hl7138_qc_set(struct hl7138_chip *chip, unsigned int mv)
{
	u8 dp, dm;
	int tdie, vbus, ret, i;

	if (!allow_qc)
		return -EPERM;

	ret = hl7138_get_adc(chip, HL7138_ADC_CH_TDIE, &tdie);
	tdie /= 10;
	if (ret || tdie > 60)
		return -EPERM;

	switch (mv) {
	case 5000: dp = 2; dm = 1; break;
	case 9000: dp = 3; dm = 2; break;
	case 12000: dp = 2; dm = 2; break;
	default: return -EINVAL;
	}

	ret = hl7138_set_dp_dm(chip, dp, dm, false);
	if (ret)
		return ret;

	/* QC2.0 requires ~1.25 s before the adapter moves. */
	msleep(1300);

	for (i = 0; i < 5; i++) {
		ret = hl7138_get_adc(chip, HL7138_ADC_CH_VBUS, &vbus);
		if (ret)
			break;
		if (vbus > mv - 1000000 && vbus < mv + 1000000)
			return 0;
		msleep(100);
	}
	hl7138_set_dp_dm(chip, 0, 0, false);
	return -EIO;
}

static int hl7138_qc_show(struct seq_file *s, void *unused)
{
	struct hl7138_chip *chip = s->private;
	int vbus = -1, tdie = -1;

	hl7138_get_adc(chip, HL7138_ADC_CH_VBUS, &vbus);
	hl7138_get_adc(chip, HL7138_ADC_CH_TDIE, &tdie);
	seq_printf(s, "allow_qc=%d vbus=%d tdie=%d\n",
		   allow_qc, vbus, tdie);
	return 0;
}

static ssize_t hl7138_qc_write(struct file *file, const char __user *buf,
			       size_t len, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct hl7138_chip *chip = s->private;
	char kbuf[8];
	unsigned int mv;

	if (len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	if (sscanf(kbuf, "%u", &mv) != 1)
		return -EINVAL;

	if (mv == 0) {
		if (!allow_qc)
			return -EPERM;
		return hl7138_set_dp_dm(chip, 0, 0, false) ? -EIO : len;
	}
	return hl7138_qc_set(chip, mv) ? -EIO : len;
}

static int hl7138_qc_open(struct inode *inode, struct file *file)
{
	return single_open(file, hl7138_qc_show, inode->i_private);
}

static const struct file_operations hl7138_qc_fops = {
	.owner = THIS_MODULE,
	.open = hl7138_qc_open,
	.read = seq_read,
	.write = hl7138_qc_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int hl7138_dpdm_open(struct inode *inode, struct file *file)
{
	return single_open(file, hl7138_dpdm_show, inode->i_private);
}

static const struct file_operations hl7138_dpdm_fops = {
	.owner = THIS_MODULE,
	.open = hl7138_dpdm_open,
	.read = seq_read,
	.write = hl7138_dpdm_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static enum power_supply_property hl7138_psy_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
};

static int hl7138_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct hl7138_chip *chip = power_supply_get_drvdata(psy);
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = hl7138_get_adc(chip, HL7138_ADC_CH_VBUS, &val->intval);
		if (ret)
			return ret;
		val->intval = val->intval > 3500000;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return hl7138_get_adc(chip, HL7138_ADC_CH_VBUS,
				      &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return hl7138_get_adc(chip, HL7138_ADC_CH_IBUS,
				      &val->intval);
	case POWER_SUPPLY_PROP_TEMP:
		return hl7138_get_adc(chip, HL7138_ADC_CH_TDIE,
				      &val->intval);
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Richtek";
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "HL7138";
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc hl7138_psy_desc = {
	.name = "hl7138",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = hl7138_psy_props,
	.num_properties = ARRAY_SIZE(hl7138_psy_props),
	.get_property = hl7138_get_property,
};

/* VBAT_OVP: 4.0..4.6 V, 10 mV step. */
static u8 hl7138_encode_vbat_ovp(u32 uv)
{
	uv = clamp(uv, 4000000U, 4600000U);
	return (uv - 4000000) / 10000;
}

/* IBAT_OCP: 2.0..6.6 A, 100 mA step. */
static u8 hl7138_encode_ibat_ocp(u32 ua)
{
	ua = clamp(ua, 2000000U, 6600000U);
	return (ua - 2000000) / 100000;
}

/* VBUS_OVP: 4..19 V, 1 V step. */
static u8 hl7138_encode_vbus_ovp(u32 uv)
{
	uv = clamp(uv, 4000000U, 19000000U);
	return (uv - 4000000) / 1000000;
}

/* VIN_OVP: 10.2..11.7 V, 100 mV step. */
static u8 hl7138_encode_vin_ovp(u32 uv)
{
	uv = clamp(uv, 10200000U, 11700000U);
	return (uv - 10200000) / 100000;
}

/* IBUS_OCP: 1.1 A + N * 50 mA. */
static u8 hl7138_encode_ibus_ocp(u32 ua)
{
	ua = clamp(ua, 1100000U, 4250000U);
	return (ua - 1100000) / 50000;
}

static int hl7138_apply_protection(struct hl7138_chip *chip, u8 reg, u8 mask,
				   u8 value)
{
	int ret, readback;

	ret = regmap_update_bits(chip->regmap, reg, mask, value);
	if (ret)
		return ret;
	ret = regmap_read(chip->regmap, reg, &readback);
	if (ret)
		return ret;
	if ((readback & mask) != value) {
		dev_err(chip->dev,
			"reg 0x%02x readback 0x%02x, expected 0x%02x\n",
			reg, readback & mask, value);
		return -EIO;
	}
	return 0;
}

static int hl7138_apply_protections(struct hl7138_chip *chip)
{
	int ret;

	ret = hl7138_apply_protection(chip, HL7138_REG_VBAT_OVP,
				      HL7138_VBAT_OVP_MASK,
				      hl7138_encode_vbat_ovp(chip->vbat_ovp_uv));
	if (ret)
		return ret;
	ret = hl7138_apply_protection(chip, HL7138_REG_IBAT_OCP,
				      HL7138_IBAT_OCP_MASK,
				      hl7138_encode_ibat_ocp(chip->ibat_ocp_ua));
	if (ret)
		return ret;
	ret = hl7138_apply_protection(chip, HL7138_REG_VBUS_OVP,
				      HL7138_VBUS_OVP_MASK,
				      hl7138_encode_vbus_ovp(chip->vbus_ovp_uv));
	if (ret)
		return ret;
	ret = hl7138_apply_protection(chip, HL7138_REG_VIN_OVP,
				      HL7138_VIN_OVP_MASK,
				      hl7138_encode_vin_ovp(chip->vin_ovp_uv));
	if (ret)
		return ret;
	ret = hl7138_apply_protection(chip, HL7138_REG_IBUS_OCP,
				      HL7138_IBUS_OCP_MASK,
				      hl7138_encode_ibus_ocp(chip->ibus_ocp_ua));
	if (ret)
		return ret;

	return 0;
}

static irqreturn_t hl7138_irq_thread(int irq, void *data)
{
	struct hl7138_chip *chip = data;
	int status_a = 0, status_b = 0;

	/* Read-only: clearing semantics of the INT registers are unverified. */
	regmap_read(chip->regmap, HL7138_REG_STATUS_A, &status_a);
	regmap_read(chip->regmap, HL7138_REG_STATUS_B, &status_b);
	dev_warn_ratelimited(chip->dev, "irq: STATUS_A=0x%02x STATUS_B=0x%02x\n",
			     status_a, status_b);
	return IRQ_HANDLED;
}

static int hl7138_adc_show(struct seq_file *s, void *unused)
{
	struct hl7138_chip *chip = s->private;
	int i;

	for (i = 0; i < HL7138_ADC_CH_MAX; i++) {
		int val;
		int ret = hl7138_get_adc(chip, i, &val);

		if (ret)
			seq_printf(s, "%-4s error %d\n", hl7138_adc_names[i],
				   ret);
		else
			seq_printf(s, "%-4s %d\n", hl7138_adc_names[i], val);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(hl7138_adc);

static int hl7138_parse_dt(struct hl7138_chip *chip)
{
	struct device_node *np = chip->dev->of_node;
	u32 val;

	/* Defaults are the X676B live-DT master values. */
	chip->vbat_ovp_uv = 4500000;
	chip->ibat_ocp_ua = 6100000;
	chip->vbus_ovp_uv = 10000000;
	chip->vin_ovp_uv = 11000000;
	chip->ibus_ocp_ua = 4250000;

	if (!np)
		return 0;

	of_property_read_u32(np, "richtek,vbat-ovp-microvolt",
			     &chip->vbat_ovp_uv);
	of_property_read_u32(np, "richtek,ibat-ocp-microamp",
			     &chip->ibat_ocp_ua);
	of_property_read_u32(np, "richtek,vbus-ovp-microvolt",
			     &chip->vbus_ovp_uv);
	of_property_read_u32(np, "richtek,vin-ovp-microvolt",
			     &chip->vin_ovp_uv);
	of_property_read_u32(np, "richtek,ibus-ocp-microamp",
			     &chip->ibus_ocp_ua);

	if (!of_property_read_u32(np, "richtek,apply-protections", &val))
		chip->protections_applied = val != 0;
	else
		chip->protections_applied =
			of_property_read_bool(np, "richtek,apply-protections");

	return 0;
}

static int hl7138_probe(struct i2c_client *client)
{
	struct hl7138_chip *chip;
	struct power_supply_config psy_cfg = {};
	static const struct regmap_config regmap_config = {
		.reg_bits = 8,
		.val_bits = 8,
		.max_register = HL7138_MAX_REG,
	};
	int devinfo, ret;

	chip = devm_kzalloc(&client->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &client->dev;
	mutex_init(&chip->adc_lock);
	i2c_set_clientdata(client, chip);

	chip->regmap = devm_regmap_init_i2c(client, &regmap_config);
	if (IS_ERR(chip->regmap))
		return dev_err_probe(&client->dev, PTR_ERR(chip->regmap),
				     "regmap init failed\n");

	ret = regmap_read(chip->regmap, HL7138_REG_DEVINFO, &devinfo);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "cannot read DEVINFO\n");

	if ((devinfo & HL7138_DEV_ID_MASK) != HL7138_DEV_ID)
		return dev_err_probe(&client->dev, -ENODEV,
				     "unexpected DEVINFO 0x%02x\n", devinfo);

	dev_info(&client->dev, "HL7138 id 0x%x rev 0x%x\n",
		 (unsigned int)(devinfo & HL7138_DEV_ID_MASK),
		 (unsigned int)(devinfo >> 4));

	hl7138_parse_dt(chip);

	psy_cfg.drv_data = chip;
	psy_cfg.fwnode = dev_fwnode(&client->dev);
	chip->psy = devm_power_supply_register(&client->dev, &hl7138_psy_desc,
					       &psy_cfg);
	if (IS_ERR(chip->psy))
		return dev_err_probe(&client->dev, PTR_ERR(chip->psy),
				     "power_supply register failed\n");

	chip->debugfs = debugfs_create_dir("hl7138", NULL);
	if (!IS_ERR_OR_NULL(chip->debugfs))
		debugfs_create_file("adc", 0444, chip->debugfs, chip,
				    &hl7138_adc_fops);
	if (!IS_ERR_OR_NULL(chip->debugfs))
		debugfs_create_file("dpdm", 0444, chip->debugfs, chip,
				    &hl7138_dpdm_fops);
	if (!IS_ERR_OR_NULL(chip->debugfs))
		debugfs_create_file("qc", 0644, chip->debugfs, chip,
				    &hl7138_qc_fops);

	if (chip->protections_applied) {
		ret = hl7138_apply_protections(chip);
		if (ret)
			return dev_err_probe(&client->dev, ret,
					     "protection setup failed\n");
		dev_info(&client->dev,
			 "protections applied: vbat %u uV, ibat %u uA, vbus %u uV, vin %u uV, ibus %u uA\n",
			 chip->vbat_ovp_uv, chip->ibat_ocp_ua,
			 chip->vbus_ovp_uv, chip->vin_ovp_uv,
			 chip->ibus_ocp_ua);
	} else {
		dev_info(&client->dev,
			 "protections not applied (opt-in via DT), pump stays off\n");
	}

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(&client->dev, client->irq,
						NULL, hl7138_irq_thread,
						IRQF_ONESHOT,
						"hl7138", chip);
		if (ret)
			return dev_err_probe(&client->dev, ret,
					     "cannot request irq\n");
		chip->irq = client->irq;
	}

	return 0;
}

static void hl7138_remove(struct i2c_client *client)
{
	struct hl7138_chip *chip = i2c_get_clientdata(client);

	debugfs_remove_recursive(chip->debugfs);
}

static const struct of_device_id hl7138_of_match[] = {
	{ .compatible = "richtek,hl7138" },
	{ .compatible = "richtek,hl7139" },
	{ }
};
MODULE_DEVICE_TABLE(of, hl7138_of_match);

static const struct i2c_device_id hl7138_i2c_id[] = {
	{ "hl7138", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, hl7138_i2c_id);

static struct i2c_driver hl7138_driver = {
	.driver = {
		.name = "hl7138",
		.of_match_table = hl7138_of_match,
	},
	.probe = hl7138_probe,
	.remove = hl7138_remove,
	.id_table = hl7138_i2c_id,
};
module_i2c_driver(hl7138_driver);

MODULE_AUTHOR("X676B mainline project");
MODULE_DESCRIPTION("Richtek HL7138 charge pump (stage 1: ADC/protections only)");
MODULE_LICENSE("GPL");
