// SPDX-License-Identifier: GPL-2.0-only
/*
 * X676B fast-charge safety supervisor (stage 2).
 *
 * Reads the sensors that the future PE5 layer must have before it is
 * allowed to raise VBUS above 5 V:
 *   - battery temperature: MT6358 AUXADC BAT_TEMP + NTC table;
 *   - PCB temperature: an optional thermal zone (DT "thermal-zone");
 *   - HL7138 die temperature: power_supply "hl7138" TEMP.
 *
 * It never writes to the charger/pump and never enables high power.
 * "allow_high_power" is a read-only module parameter and is forced to
 * false unless every gate is valid; gates that have no implementation
 * yet (TA temperature, cable resistance, authentication) are hard-wired
 * to false, so high power stays off by design.
 *
 * Conversion sources:
 *   mtk_battery.c volttotemp()/adc_battemp(): R = Rpu*V/(Vbif-V),
 *   Rpu = 24000, Vbif = 2800 mV (live DT RBAT_PULL_UP_VOLT=0xaf0);
 *   mtk_battery_table.h BAT_NTC_10 fg_temp_table[21].
 *   V_mV = raw * iio_scale / 4096 (validated on device: 31.8 C vs
 *   HL7138 TDIE 35.0 C, 2026-12-10).
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/uaccess.h>
#include <linux/iio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/seq_file.h>
#include <linux/thermal.h>

#include "x676b_battery_api.h"

#define X676B_NTC_PULLUP_UV	2800000
#define X676B_NTC_PULLUP_OHM	24000
#define X676B_ADC_FULLSCALE	4096
/* NAG vs HL7138 VBAT disagreement that marks the NAG latch stale. */
#define X676B_VBAT_MISMATCH_UV	150000

/* NTC test hook (debugfs batt_temp_sim, root-only). */
#define X676B_NTC_SIM_OFF		(-1)
#define X676B_NTC_SIM_ERR		(-2)
#define X676B_NTC_SIM_SCALE_ERR		(-3)

struct x676b_ntc_point {
	int temp_c;
	int r_ohm;
};

static const struct x676b_ntc_point x676b_ntc_tbl[] = {
	{ -40, 195652 }, { -35, 148171 }, { -30, 113347 }, { -25, 87559 },
	{ -20, 68237 }, { -15, 53650 }, { -10, 42506 }, { -5, 33892 },
	{ 0, 27219 }, { 5, 22021 }, { 10, 17926 }, { 15, 14674 },
	{ 20, 12081 }, { 25, 10000 }, { 30, 8315 }, { 35, 6948 },
	{ 40, 5834 }, { 45, 4917 }, { 50, 4161 }, { 55, 3535 },
	{ 60, 3014 },
};

/*
 * SoC based charging zones.  Hysteresis keeps the policy from toggling at
 * the 20 % / 80 % borders: FAST is entered at >=22 %, left downwards at
 * <=18 %, TOPOFF is entered at >=80 % and left at <=75 %.
 */
enum x676b_zone {
	X676B_ZONE_NONE = 0,
	X676B_ZONE_LOW,
	X676B_ZONE_FAST,
	X676B_ZONE_TOPOFF,
};

static const char *x676b_zone_name(enum x676b_zone zone);

enum x676b_io_proto {
	X676B_IO_NONE = 0,
	X676B_IO_QC,
	X676B_IO_PE,
};

struct x676b_fc {
	struct device *dev;
	struct iio_channel *batt_temp_chan;
	struct thermal_zone_device *pcb_tz;
	const char *pcb_tz_name;
	struct mutex lock;
	struct mutex proto_lock;
	struct mutex cc_lock;
	enum x676b_io_proto proto;
	int pe_target_mv;
	int pe_vbus_uv;
	int pe_last_error;
	struct dentry *debugfs;
	struct i2c_adapter *adap;
	struct gpio_desc *qc_dp;
	struct power_supply *batt_psy;
	struct power_supply_battery_info *batt_info;
	s64 cc_base, cc_ref, last_cc;
	int cc_same_cnt;
	bool cc_init, cc_stale;
	struct delayed_work cc_work;
	struct delayed_work policy_work;
	enum x676b_zone zone;
	int policy_cap;
	unsigned int policy_limit_ua;
	unsigned int policy_aicr_ua;
	unsigned int policy_mivr_uv;
	bool policy_hv_done;
	enum x676b_io_proto policy_hv_proto;
	bool policy_hv_fallback;
	bool policy_gate;
	bool policy_done;
	bool policy_dcp;
	bool manual_override;
	int policy_vbus_uv;
	const char *policy_hv_reason;
	struct dentry *qc_dbg;

	/* Cached last measurement. */
	unsigned long last_update_jiffies;
	unsigned long last_vbat_jiffies;
	bool chg_disabled_by_ntc;
	int ntc_sim_raw;
	int batt_temp_c;
	int dbg_raw, dbg_scale, dbg_scale2, dbg_v_mv, dbg_r_ohm;
	int dbg_err_raw, dbg_err_scale;
	int pcb_temp_c;
	int tdie_temp_c;
	int last_vbat_uv;
	bool batt_valid;
	bool batt_present;
	bool batt_state_init;
	bool force_hl_vbat;
	bool pcb_valid;
	bool tdie_valid;
	bool allow;
	bool fault;
};

static struct x676b_fc *x676b_fc_instance;

/*
 * Optional x676b_battery_algo provider.  The mutex covers both the ops
 * pointer and the callback so x676b_battery_algo can unregister in its
 * module exit without racing an in-flight x676b-battery property read.
 */
static DEFINE_MUTEX(x676b_algo_mutex);
static const struct x676b_battery_algo_ops *x676b_algo_ops;
static void *x676b_algo_priv;

static bool allow_high_power;
static int design_uah;
module_param(design_uah, int, 0444);
static char *pcb_zone;
module_param(pcb_zone, charp, 0444);
MODULE_PARM_DESC(pcb_zone, "Thermal zone name to use as PCB temperature");
module_param(allow_high_power, bool, 0444);
MODULE_PARM_DESC(allow_high_power,
		 "Enable >5V charging only if every safety gate is valid");

static bool auto_charge_policy = true;
module_param(auto_charge_policy, bool, 0644);
MODULE_PARM_DESC(auto_charge_policy,
		 "Automatic SoC based charging policy (default on)");

static unsigned int fast_ichg_ua = 2200000;
module_param(fast_ichg_ua, uint, 0644);
MODULE_PARM_DESC(fast_ichg_ua,
		 "Charge current in the FAST zone, uA (default 2200000)");

#define X676B_LOW_ICHG_UA		1500000
#define X676B_SAFE_ICHG_UA		1000000
#define X676B_TOPOFF_ICHG_UA		1000000
#define X676B_FAST_ENTER_PCT		22
#define X676B_FAST_EXIT_LOW_PCT		18
#define X676B_TOPOFF_ENTER_PCT		80
#define X676B_TOPOFF_EXIT_PCT		75
#define X676B_POLICY_PERIOD_MS		12000

/* Auto HV policy (QC2.0 9 V / PE2.0 8.5-9 V) limits. */
#define X676B_5V_MIVR_UV		4500000
#define X676B_5V_AICR_UA		1500000
#define X676B_5V_DCP_ICHG_UA		1500000
#define X676B_HV_MIVR_QC_UV		4600000
#define X676B_HV_MIVR_PE_UV		5400000
#define X676B_HV_AICR_UA		2000000
#define X676B_HV_VBUS_OK_UV		8200000
#define X676B_PE_TARGET_HIGH_MV		9000
#define X676B_PE_TARGET_SAFE_MV		8500

static const char *x676b_proto_name(enum x676b_io_proto p);
static int x676b_read_vbus_uv(struct x676b_fc *fc, int *uv);
static int x676b_pe_request_voltage_locked(struct x676b_fc *fc,
					   unsigned int target_mv);
static enum x676b_io_proto
x676b_auto_negotiate_locked(struct x676b_fc *fc, int *vbus_uv,
			    const char **reason);

static int x676b_read_batt_temp(struct x676b_fc *fc, int *temp_c)
{
	int raw, scale, scale2, ret, sim;
	int v_mv, r_ohm;
	int i;

	fc->dbg_raw = fc->dbg_scale = fc->dbg_scale2 = -1;
	fc->dbg_v_mv = fc->dbg_r_ohm = -1;
	fc->dbg_err_raw = 0;
	fc->dbg_err_scale = 0;

	sim = READ_ONCE(fc->ntc_sim_raw);
	if (sim == X676B_NTC_SIM_ERR) {
		fc->dbg_err_raw = -EIO;
		return -EIO;
	}
	if (sim >= 0) {
		raw = sim;
	} else {
		ret = iio_read_channel_raw(fc->batt_temp_chan, &raw);
		fc->dbg_err_raw = ret;
		if (ret < 0)
			return ret;
	}
	fc->dbg_raw = raw;

	if (sim == X676B_NTC_SIM_SCALE_ERR) {
		fc->dbg_err_scale = -EIO;
		return -EIO;
	}
	ret = iio_read_channel_scale(fc->batt_temp_chan, &scale, &scale2);
	fc->dbg_err_scale = ret;
	if (ret < 0)
		return ret;
	fc->dbg_scale = scale;
	fc->dbg_scale2 = scale2;

	switch (ret) {
	case IIO_VAL_INT:
		v_mv = raw * scale / X676B_ADC_FULLSCALE;
		break;
	case IIO_VAL_FRACTIONAL:
		if (!scale2)
			return -EINVAL;
		v_mv = raw * scale / scale2 / X676B_ADC_FULLSCALE;
		break;
	default:
		return -EINVAL;
	}

	fc->dbg_v_mv = v_mv;
	if (v_mv <= 0 || v_mv >= X676B_NTC_PULLUP_UV / 1000)
		return -ERANGE;

	r_ohm = (int)((long long)X676B_NTC_PULLUP_OHM * v_mv /
		      (X676B_NTC_PULLUP_UV / 1000 - v_mv));

	fc->dbg_r_ohm = r_ohm;
	if (r_ohm > x676b_ntc_tbl[0].r_ohm ||
	    r_ohm < x676b_ntc_tbl[ARRAY_SIZE(x676b_ntc_tbl) - 1].r_ohm)
		return -ERANGE;

	for (i = 0; i < ARRAY_SIZE(x676b_ntc_tbl) - 1; i++) {
		int t1 = x676b_ntc_tbl[i].temp_c;
		int r1 = x676b_ntc_tbl[i].r_ohm;
		int t2 = x676b_ntc_tbl[i + 1].temp_c;
		int r2 = x676b_ntc_tbl[i + 1].r_ohm;

		if (r_ohm <= r1 && r_ohm >= r2) {
			*temp_c = t1 + (r1 - r_ohm) * (t2 - t1) / (r1 - r2);
			return 0;
		}
	}

	return -ERANGE;
}

static int x676b_read_pcb_temp(struct x676b_fc *fc, int *temp_c)
{
	int milli_c;
	int ret;

	if (!fc->pcb_tz && fc->pcb_tz_name) {
		fc->pcb_tz = thermal_zone_get_zone_by_name(fc->pcb_tz_name);
		if (IS_ERR(fc->pcb_tz))
			fc->pcb_tz = NULL;
	}
	if (!fc->pcb_tz)
		return -ENODEV;

	ret = thermal_zone_get_temp(fc->pcb_tz, &milli_c);
	if (ret)
		return ret;

	*temp_c = milli_c / 1000;
	return 0;
}

static int x676b_read_tdie(struct x676b_fc *fc, int *temp_c)
{
	struct power_supply *psy;
	union power_supply_propval val;
	int ret;

	psy = power_supply_get_by_name("hl7138");
	if (!psy)
		return -ENODEV;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val);
	power_supply_put(psy);
	if (ret)
		return ret;

	/*
	 * The HL7138 is VBUS-powered: without VBUS its die temperature reads
	 * back as zero, which must not be mistaken for a valid 0 C sample.
	 */
	if (val.intval == 0)
		return -ENODATA;

	*temp_c = val.intval / 10; /* tenths -> C */
	return 0;
}


static int x676b_rd55(struct x676b_fc *fc, u8 reg, u8 *val)
{
	struct i2c_msg m[2] = {
		{ .addr = 0x55, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = 0x55, .flags = I2C_M_RD, .len = 1, .buf = val },
	};

	if (!fc->adap)
		return -ENODEV;
	return i2c_transfer(fc->adap, m, 2) == 2 ? 0 : -EIO;
}

/* STATUS_A (0x05) and STATUS_B (0x06): any non-zero bit is a fault. */
static bool x676b_fc_fault(struct x676b_fc *fc)
{
	u8 a = 0, b = 0;
	int ra, rb;

	ra = x676b_rd55(fc, 0x05, &a);
	rb = x676b_rd55(fc, 0x06, &b);
	if (ra || rb) {
		dev_warn_ratelimited(fc->dev, "fault read %d/%d (a=%02x b=%02x)\n",
				     ra, rb, a, b);
		return true;
	}
	return a || b;
}

static void x676b_cc_hot_swap_reanchor(struct x676b_fc *fc);
static void x676b_charge_policy_reset(struct x676b_fc *fc, const char *why);
static int x676b_set_charger_prop(struct x676b_fc *fc,
				  enum power_supply_property psp, int val);

static void x676b_update(struct x676b_fc *fc)
{
	bool in_range, hot_swap, hot_remove, was_valid, need_enable = false;
	int ret;

	mutex_lock(&fc->lock);

	if (fc->batt_state_init && READ_ONCE(fc->last_update_jiffies) &&
	    time_before(jiffies, READ_ONCE(fc->last_update_jiffies) +
				 msecs_to_jiffies(1500))) {
		mutex_unlock(&fc->lock);
		return;
	}

	was_valid = fc->batt_valid;
	fc->batt_temp_c = 0;
	ret = x676b_read_batt_temp(fc, &fc->batt_temp_c);
	fc->batt_valid = ret == 0;
	/*
	 * An open NTC sits near Vbif (raw ~3186, V >= ~2.6 V): missing pack.
	 * A short near ground is also not a live pack.  Out-of-table NTC
	 * resistance at a sane divider voltage is a present pack with an
	 * invalid temperature.
	 */
	fc->batt_present = fc->batt_valid ||
		(ret == -ERANGE && fc->dbg_v_mv > 300 &&
		 fc->dbg_v_mv < X676B_NTC_PULLUP_UV / 1000 - 200);
	hot_swap = fc->batt_state_init && !was_valid && fc->batt_valid;
	hot_remove = fc->batt_state_init && was_valid && !fc->batt_valid;
	fc->batt_state_init = true;
	if (hot_swap)
		WRITE_ONCE(fc->force_hl_vbat, true);

	ret = x676b_read_pcb_temp(fc, &fc->pcb_temp_c);
	fc->pcb_valid = ret == 0;

	ret = x676b_read_tdie(fc, &fc->tdie_temp_c);
	fc->tdie_valid = ret == 0;

	fc->fault = x676b_fc_fault(fc);

	in_range = fc->batt_valid && fc->batt_temp_c >= 0 &&
		   fc->batt_temp_c <= 45 &&
		   fc->pcb_valid && fc->pcb_temp_c < 43 &&
		   fc->tdie_valid && fc->tdie_temp_c < 85 &&
		   !fc->fault;

	/*
	 * TA temperature, cable resistance and authentication are not
	 * implemented yet. Unknown means "not allowed".
	 */
	fc->allow = allow_high_power && in_range;
	WRITE_ONCE(fc->last_update_jiffies, jiffies ?: 1);
	if (fc->batt_present && fc->batt_valid && fc->chg_disabled_by_ntc) {
		fc->chg_disabled_by_ntc = false;
		need_enable = true;
	}

	mutex_unlock(&fc->lock);

	/*
	 * A hot-swapped pack invalidates the old baseline; drop the policy
	 * immediately when it disappears and re-anchor from fresh OCV when
	 * it comes back.
	 */
	if (hot_remove)
		x676b_charge_policy_reset(fc, "battery missing");
	if (need_enable)
		x676b_set_charger_prop(fc, POWER_SUPPLY_PROP_STATUS, 1);
	if (hot_swap)
		x676b_cc_hot_swap_reanchor(fc);
}

static int x676b_batt_temp_sim_show(struct seq_file *s, void *unused)
{
	struct x676b_fc *fc = s->private;
	int sim = READ_ONCE(fc->ntc_sim_raw);

	if (sim == X676B_NTC_SIM_OFF)
		seq_puts(s, "ntc_raw_sim=hardware (-1)\n");
	else if (sim == X676B_NTC_SIM_ERR)
		seq_puts(s, "ntc_raw_sim=inject raw -EIO (-2)\n");
	else if (sim == X676B_NTC_SIM_SCALE_ERR)
		seq_puts(s, "ntc_raw_sim=inject scale -EIO (-3)\n");
	else
		seq_printf(s, "ntc_raw_sim=%d (raw)\n", sim);
	return 0;
}

static ssize_t x676b_batt_temp_sim_write(struct file *file,
					 const char __user *buf, size_t len,
					 loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct x676b_fc *fc = s->private;
	char kbuf[16];
	int val;

	if (len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	if (sscanf(kbuf, "%d", &val) != 1)
		return -EINVAL;
	/* -1 = hardware, 0..4095 = simulated raw, -2/-3 = inject IIO errors. */
	if ((val < 0 && val != X676B_NTC_SIM_OFF &&
	     val != X676B_NTC_SIM_ERR && val != X676B_NTC_SIM_SCALE_ERR) ||
	    val > X676B_ADC_FULLSCALE - 1)
		return -EINVAL;
	WRITE_ONCE(fc->ntc_sim_raw, val);
	WRITE_ONCE(fc->last_update_jiffies, 0);
	return len;
}

static int x676b_batt_temp_sim_open(struct inode *inode, struct file *file)
{
	return single_open(file, x676b_batt_temp_sim_show, inode->i_private);
}

static const struct file_operations x676b_batt_temp_sim_fops = {
	.owner = THIS_MODULE,
	.open = x676b_batt_temp_sim_open,
	.read = seq_read,
	.write = x676b_batt_temp_sim_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int x676b_safety_show(struct seq_file *s, void *unused)
{
	struct x676b_fc *fc = s->private;

	x676b_update(fc);

	if (fc->batt_valid)
		seq_printf(s, "batt_temp: %d C (valid) raw=%d scale=%d/%d v=%dmV r=%dohm err=%d/%d\n",
			   fc->batt_temp_c, fc->dbg_raw, fc->dbg_scale,
			   fc->dbg_scale2, fc->dbg_v_mv, fc->dbg_r_ohm,
			   fc->dbg_err_raw, fc->dbg_err_scale);
	else
		seq_printf(s, "batt_temp: invalid raw=%d scale=%d/%d v=%dmV r=%dohm err=%d/%d\n",
			   fc->dbg_raw, fc->dbg_scale, fc->dbg_scale2,
			   fc->dbg_v_mv, fc->dbg_r_ohm,
			   fc->dbg_err_raw, fc->dbg_err_scale);
	seq_printf(s, "pcb_temp:  %d C (%s)\n", fc->pcb_temp_c,
		   fc->pcb_valid ? "valid" : "invalid");
	seq_printf(s, "tdie_temp: %d C (%s)\n", fc->tdie_temp_c,
		   fc->tdie_valid ? "valid" : "invalid");
	seq_printf(s, "hl7138_fault: %d\n", fc->fault);
	seq_puts(s, "ta_temp:   invalid (not implemented)\n");
	seq_puts(s, "cable_r:   invalid (not implemented)\n");
	seq_puts(s, "auth:      invalid (not implemented)\n");
	seq_printf(s, "allow_high_power(param): %d\n", allow_high_power);
	seq_printf(s, "allow_high_power(now):   %d\n", fc->allow);
	{
		int vbus = -1;
		enum x676b_io_proto proto;

		if (!x676b_read_vbus_uv(fc, &vbus))
			fc->policy_vbus_uv = vbus;
		else
			vbus = fc->policy_vbus_uv;
		mutex_lock(&fc->proto_lock);
		proto = fc->proto;
		mutex_unlock(&fc->proto_lock);
		seq_printf(s, "policy: zone=%s soc=%d%% ichg=%u aicr=%u mivr=%u proto=%s hv_done=%d hv_proto=%s vbus=%d mV fallback=%s manual=%d auto=%d\n",
			   x676b_zone_name(fc->zone), fc->policy_cap,
			   fc->policy_limit_ua, fc->policy_aicr_ua,
			   fc->policy_mivr_uv, x676b_proto_name(proto),
			   fc->policy_hv_done,
			   x676b_proto_name(fc->policy_hv_proto), vbus / 1000,
			   fc->policy_hv_reason ?: "none",
			   fc->manual_override, auto_charge_policy);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(x676b_safety);


#define X676B_QC_DP_GPIO 49
#define X676B_QC_RT9471_ADDR 0x53

/* RT9471 MTK Pump Express 2.0 (datasheet DS9471D-04, 0x0D/0x22). */
#define X676B_PE_RT9471_REG_PUMP_EXP	0x0d
#define X676B_PE_RT9471_REG_IRQ2	0x22
#define X676B_PE_EN			BIT(7)
#define X676B_PE_SEL			BIT(6)
#define X676B_PE20_CODE_MASK		0x1f
#define X676B_PE_FL_PE_DONE		BIT(3)
#define X676B_PE_DONE_TIMEOUT_MS	3000
#define X676B_PE_POLL_MS		20
/* Allow cable/load IR drop seen at 1-2 A: 5.5V->~5.3V, 9V->~8.95V. */
#define X676B_PE_TOLERANCE_UV		300000

static int x676b_qc_wr(struct x676b_fc *fc, u8 reg, u8 val)
{
	u8 b[2] = { reg, val };
	struct i2c_msg m = { .addr = X676B_QC_RT9471_ADDR, .flags = 0,
			     .len = 2, .buf = b };

	return i2c_transfer(fc->adap, &m, 1) == 1 ? 0 : -EIO;
}

static int x676b_qc_rd(struct x676b_fc *fc, u8 reg, u8 *val)
{
	struct i2c_msg m[2] = {
		{ .addr = X676B_QC_RT9471_ADDR, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = X676B_QC_RT9471_ADDR, .flags = I2C_M_RD, .len = 1, .buf = val },
	};

	return i2c_transfer(fc->adap, m, 2) == 2 ? 0 : -EIO;
}

static int x676b_qc_dp30(struct x676b_fc *fc, bool en)
{
	if (!fc->qc_dp)
		return -ENODEV;
	gpiod_set_value_cansleep(fc->qc_dp, en ? 1 : 0);
	return 0;
}

static void x676b_qc_park_locked(struct x676b_fc *fc)
{
	if (fc->qc_dp)
		gpiod_set_value_cansleep(fc->qc_dp, 0);
	x676b_qc_wr(fc, 0x4e, 0x00);
	x676b_qc_wr(fc, 0x4f, 0x00);
}

/* Sequences per tc_rt9471.c (Transsion, GPL-2.0-only). */
static int __x676b_qc_set_locked(struct x676b_fc *fc, int mv)
{
	u8 dpdm;
	int ret = 0;

	if (fc->proto == X676B_IO_PE)
		return -EBUSY;
	if (!allow_high_power)
		return -EPERM;
	if (!fc->allow)
		return -EPERM;
	if (!fc->batt_valid || fc->tdie_temp_c >= 60 || fc->fault)
		return -EPERM;
	if (!fc->qc_dp)
		return -ENODEV;

	gpiod_set_value_cansleep(fc->qc_dp, 0);

	/* hidden mode unlock */
	x676b_qc_wr(fc, 0xa0, 0x69);
	x676b_qc_wr(fc, 0xa1, 0x96);
	x676b_qc_wr(fc, 0x4f, 0x01);
	x676b_qc_wr(fc, 0x4e, 0x00);
	if (x676b_qc_rd(fc, 0x0e, &dpdm) == 0)
		x676b_qc_wr(fc, 0x0e, dpdm & ~0x01);

	switch (mv) {
	case 5000:
		if (x676b_qc_rd(fc, 0x0e, &dpdm) == 0)
			x676b_qc_wr(fc, 0x0e, dpdm | 0x01);
		break;
	case 9000:
		x676b_qc_wr(fc, 0x4e, 0x60);
		gpiod_set_value_cansleep(fc->qc_dp, 1);
		break;
	case 12000:
		if (x676b_qc_rd(fc, 0x0e, &dpdm) == 0)
			x676b_qc_wr(fc, 0x0e, dpdm | 0x01);
		x676b_qc_wr(fc, 0x4e, 0x60);
		break;
	default:
		gpiod_set_value_cansleep(fc->qc_dp, 0);
		ret = -EINVAL;
		break;
	}
	if (ret)
		return ret;
	msleep(1300);
	/* A 5 V request is the neutral state, not HV ownership. */
	fc->proto = (mv == 5000) ? X676B_IO_NONE : X676B_IO_QC;
	return 0;
}

static int x676b_qc_set(struct x676b_fc *fc, int mv)
{
	int ret;

	x676b_update(fc);
	mutex_lock(&fc->proto_lock);
	ret = __x676b_qc_set_locked(fc, mv);
	mutex_unlock(&fc->proto_lock);
	return ret;
}



static const int ocv_t[5] = { 50, 25, 10, 0, -10 };
static const int ocv_v[5][11] = {
	{ 2815, 3681, 3727, 3778, 3819, 3869, 3966, 4061, 4175, 4299, 4420 },
	{ 2815, 3697, 3749, 3790, 3824, 3875, 3976, 4074, 4189, 4314, 4433 },
	{ 2931, 3693, 3747, 3784, 3817, 3866, 3960, 4064, 4179, 4303, 4419 },
	{ 3388, 3684, 3749, 3781, 3813, 3866, 3960, 4070, 4186, 4309, 4431 },
	{ 3487, 3674, 3736, 3776, 3800, 3850, 3932, 4045, 4162, 4284, 4423 },
};

static int x676b_wr55(struct x676b_fc *fc, u8 reg, u8 val)
{
	u8 b[2] = { reg, val };
	struct i2c_msg m = { .addr = 0x55, .flags = 0, .len = 2, .buf = b };

	if (!fc->adap)
		return -ENODEV;
	return i2c_transfer(fc->adap, &m, 1) == 1 ? 0 : -EIO;
}

/* HL7138 ADC VBAT: 0x46, raw * 1250 uV. */
static int x676b_read_vbat_uv(struct x676b_fc *fc, int *uv)
{
	u8 d[2];
	struct i2c_msg m2[2] = {
		{ .addr = 0x55, .flags = 0, .len = 1, .buf = &(u8){0x46} },
		{ .addr = 0x55, .flags = I2C_M_RD, .len = 2, .buf = d },
	};

	if (!fc->adap)
		return -ENODEV;
	x676b_wr55(fc, 0x41, 0x00);
	x676b_wr55(fc, 0x40, 0x01);
	msleep(42);
	if (i2c_transfer(fc->adap, m2, 2) != 2)
		return -EIO;
	*uv = (((d[0] << 4) | (d[1] & 0x0f)) * 1250);
	return 0;
}

static int x676b_read_vbus_uv(struct x676b_fc *fc, int *uv)
{
	u8 d[2];
	struct i2c_msg m2[2] = {
		{ .addr = 0x55, .flags = 0, .len = 1, .buf = &(u8){0x42} },
		{ .addr = 0x55, .flags = I2C_M_RD, .len = 2, .buf = d },
	};

	if (!fc->adap)
		return -ENODEV;
	x676b_wr55(fc, 0x41, 0x00);
	x676b_wr55(fc, 0x40, 0x01);
	msleep(42);
	if (i2c_transfer(fc->adap, m2, 2) != 2)
		return -EIO;
	*uv = (((d[0] << 4) | (d[1] & 0x0f)) * 4000);
	return *uv > 0 ? 0 : -EIO;
}

static int x676b_read_nag_uv(int *uv)
{
	int ret = mt6358_battery_read_voltage_uv(uv);

	if (ret)
		return ret;
	if (*uv <= 2500000 || *uv >= 5000000)
		return -ERANGE;
	return 0;
}

static int x676b_read_hl_vbat_uv(struct x676b_fc *fc, int *uv)
{
	int ret = x676b_read_vbat_uv(fc, uv);

	if (ret)
		return ret;
	if (*uv <= 2500000 || *uv >= 5000000)
		return -ERANGE;
	return 0;
}

static int x676b_vbat_uv(struct x676b_fc *fc, int *uv)
{
	int nag = 0, hl = 0;
	bool nag_ok, hl_ok, force_hl;
	int diff;

	force_hl = READ_ONCE(fc->force_hl_vbat);
	if (!force_hl && READ_ONCE(fc->last_vbat_jiffies) &&
	    time_before(jiffies, READ_ONCE(fc->last_vbat_jiffies) +
				 msecs_to_jiffies(1500))) {
		*uv = READ_ONCE(fc->last_vbat_uv);
		return 0;
	}

	/*
	 * Primary source is the MT6358 PMIC NAG ADC.  Its latched sample can
	 * stay frozen across a battery swap, so cross-check it with the
	 * HL7138 VBAT ADC whenever the charger is readable and prefer the
	 * fresh HL7138 value on a large disagreement or right after a hot
	 * insertion.
	 */
	nag_ok = !x676b_read_nag_uv(&nag);
	hl_ok = !x676b_read_hl_vbat_uv(fc, &hl);

	if (nag_ok && hl_ok) {
		diff = abs(nag - hl);
		if (force_hl || diff > X676B_VBAT_MISMATCH_UV) {
			if (diff > X676B_VBAT_MISMATCH_UV)
				dev_info_ratelimited(fc->dev,
						     "vbat: NAG %d mV differs from HL7138 %d mV, using HL7138\n",
						     nag / 1000, hl / 1000);
			if (force_hl)
				WRITE_ONCE(fc->force_hl_vbat, false);
			*uv = hl;
		} else {
			*uv = nag;
		}
	} else if (nag_ok) {
		*uv = nag;
	} else if (hl_ok) {
		if (force_hl)
			WRITE_ONCE(fc->force_hl_vbat, false);
		*uv = hl;
	} else {
		return -ENODEV;
	}

	WRITE_ONCE(fc->last_vbat_uv, *uv);
	WRITE_ONCE(fc->last_vbat_jiffies, jiffies ?: 1);
	return 0;
}

int x676b_fc_get_voltage_uv(int *uv)
{
	struct x676b_fc *fc = READ_ONCE(x676b_fc_instance);

	if (!fc)
		return -ENODEV;
	return x676b_vbat_uv(fc, uv);
}
EXPORT_SYMBOL_GPL(x676b_fc_get_voltage_uv);

int x676b_fc_get_temp_c(int *temp_c)
{
	struct x676b_fc *fc = READ_ONCE(x676b_fc_instance);

	if (!fc)
		return -ENODEV;
	x676b_update(fc);
	if (!fc->batt_valid)
		return -ENODATA;
	*temp_c = fc->batt_temp_c;
	return 0;
}
EXPORT_SYMBOL_GPL(x676b_fc_get_temp_c);

int x676b_fc_register_algo_ops(const struct x676b_battery_algo_ops *ops,
			       void *priv)
{
	int ret = 0;

	if (!ops || !ops->get_info || !priv)
		return -EINVAL;

	mutex_lock(&x676b_algo_mutex);
	if (x676b_algo_ops) {
		ret = -EBUSY;
	} else {
		x676b_algo_ops = ops;
		x676b_algo_priv = priv;
	}
	mutex_unlock(&x676b_algo_mutex);
	return ret;
}
EXPORT_SYMBOL_GPL(x676b_fc_register_algo_ops);

void x676b_fc_unregister_algo_ops(const struct x676b_battery_algo_ops *ops,
				  void *priv)
{
	mutex_lock(&x676b_algo_mutex);
	if (x676b_algo_ops == ops && x676b_algo_priv == priv) {
		x676b_algo_ops = NULL;
		x676b_algo_priv = NULL;
	}
	mutex_unlock(&x676b_algo_mutex);
}
EXPORT_SYMBOL_GPL(x676b_fc_unregister_algo_ops);

static void x676b_algo_read_info(u32 design_uah,
				 struct x676b_battery_algo_info *info)
{
	info->cycle_count = 0;
	info->charge_full_uah = design_uah;
	if (!design_uah)
		return;

	mutex_lock(&x676b_algo_mutex);
	if (x676b_algo_ops && x676b_algo_ops->get_info && x676b_algo_priv) {
		struct x676b_battery_algo_info tmp = {
			.cycle_count = 0,
			.charge_full_uah = design_uah,
		};

		if (!x676b_algo_ops->get_info(x676b_algo_priv,
					      design_uah, &tmp) &&
		    tmp.charge_full_uah) {
			info->cycle_count = tmp.cycle_count;
			info->charge_full_uah =
				clamp_t(u32, tmp.charge_full_uah,
					design_uah / 2, design_uah);
		}
	}
	mutex_unlock(&x676b_algo_mutex);
}

static int x676b_capacity_now(struct x676b_fc *fc)
{
	const struct power_supply_battery_ocv_table *t;
	int len, i, uv, mv, tc;

	if (!fc->batt_info)
		return -ENODEV;
	if (x676b_vbat_uv(fc, &uv))
		return -EIO;
	mv = uv / 1000;
	x676b_update(fc);
	tc = fc->batt_valid ? fc->batt_temp_c : 25;

	t = power_supply_find_ocv2cap_table(fc->batt_info, tc, &len);
	if (!t || len < 2)
		return -ENODEV;

	if (mv * 1000 >= t[len - 1].ocv)
		return 100;
	if (mv * 1000 <= t[0].ocv)
		return 0;
	for (i = 0; i < len - 1; i++) {
		if (t[i].ocv <= mv * 1000 && mv * 1000 <= t[i + 1].ocv)
			return t[i].capacity +
			       (t[i + 1].capacity - t[i].capacity) *
			       (mv * 1000 - t[i].ocv) /
			       (t[i + 1].ocv - t[i].ocv);
	}
	return 0;
}

/*
 * Design capacity: the simple-battery node wins when it parsed, then the
 * design_uah module parameter, then the BL-40KX pack fitted to this board
 * (5000 mAh typical).
 */
#define X676B_DESIGN_UAH_DEFAULT	5000000

static u32 x676b_design_uah(struct x676b_fc *fc)
{
	if (fc->batt_info && (s32)fc->batt_info->charge_full_design_uah > 0)
		return fc->batt_info->charge_full_design_uah;
	if (design_uah > 0)
		return (u32)design_uah;
	return X676B_DESIGN_UAH_DEFAULT;
}

static int x676b_gauge_current(struct x676b_fc *fc, int *ua)
{
	(void)fc;
	return x676b_fgadc_read_current_ua(ua);
}

static int x676b_gauge_cc(struct x676b_fc *fc, s64 *cc)
{
	(void)fc;
	return x676b_fgadc_read_counter_uah(cc);
}

static int x676b_batt_status(struct x676b_fc *fc, int *st);

/* An idle X676B draws a couple of hundred mA, so "at rest" is loose. */
#define X676B_CC_REST_UA	300000
/* Large OCV mismatch re-anchor is allowed while current is stable/bounded. */
#define X676B_CC_REANCHOR_UA	1200000
#define X676B_CC_REANCHOR_PCT	20

static int x676b_cc_value(struct x676b_fc *fc, s64 *out)
{
	u32 design;
	s64 now, v;
	int cap = -EAGAIN, st, cur, ret;
	bool need_init;

	if (!fc->batt_info)
		return -ENODEV;
	design = x676b_design_uah(fc);
	if (!design)
		return -ENODEV;
	ret = x676b_gauge_cc(fc, &now);
	if (ret)
		return ret;

	/*
	 * Sample OCV capacity before taking cc_lock: x676b_capacity_now()
	 * calls x676b_update(), which may call x676b_cc_hot_swap_reanchor()
	 * and take cc_lock on hot insertion.
	 */
	need_init = !READ_ONCE(fc->cc_init);
	if (need_init) {
		if (x676b_batt_status(fc, &st) ||
		    x676b_gauge_current(fc, &cur))
			return -EAGAIN;
		if (abs(cur) > X676B_CC_REST_UA)
			return -EAGAIN;
		cap = x676b_capacity_now(fc);
		if (cap < 0)
			return cap;
	}

	mutex_lock(&fc->cc_lock);
	if (!fc->cc_init) {
		if (cap < 0) {
			mutex_unlock(&fc->cc_lock);
			return -EAGAIN;
		}
		fc->cc_base = (s64)cap * design / 100;
		fc->cc_ref = now;
		fc->cc_init = true;
	}
	v = fc->cc_base + (now - fc->cc_ref);
	mutex_unlock(&fc->cc_lock);
	if (v < 0)
		v = 0;
	if (v > design)
		v = design;
	*out = v;
	return 0;
}

static int x676b_capacity_cc(struct x676b_fc *fc)
{
	struct x676b_battery_algo_info info;
	u32 full_uah;
	s64 cc;

	if (fc->cc_stale)
		return -EAGAIN;
	if (x676b_cc_value(fc, &cc))
		return -ENODEV;
	x676b_algo_read_info(x676b_design_uah(fc), &info);
	full_uah = info.charge_full_uah ? info.charge_full_uah :
					  x676b_design_uah(fc);
	if (!full_uah)
		return -ENODEV;
	return clamp_t(int, (int)(cc * 100 / full_uah), 0, 100);
}

/*
 * Coulomb counting drifts (temperature, current offset).  Re-anchor the
 * counter to the OCV table when:
 *   - the pack is at rest and the delta is more than a few percent, or
 *   - the delta is >20% with a bounded current (hot battery swap / stale
 *     baseline) and the pack is not charging hard.  This is logged.
 */
#define X676B_CC_RESYNC_PCT	3

static void x676b_cc_resync(struct x676b_fc *fc)
{
	u32 design;
	s64 now, cc;
	int cap, cur, pct, st, diff;
	bool rest, quiet;

	if (!fc->batt_info)
		return;
	design = x676b_design_uah(fc);
	if (!design)
		return;
	if (x676b_gauge_current(fc, &cur) || x676b_gauge_cc(fc, &now))
		return;
	cap = x676b_capacity_now(fc);
	if (cap < 0)
		return;
	if (x676b_batt_status(fc, &st))
		st = POWER_SUPPLY_STATUS_UNKNOWN;

	mutex_lock(&fc->cc_lock);
	rest = abs(cur) <= X676B_CC_REST_UA ||
	       st == POWER_SUPPLY_STATUS_FULL;
	quiet = abs(cur) <= X676B_CC_REANCHOR_UA;

	if (!fc->cc_init) {
		if (rest) {
			fc->cc_base = (s64)cap * design / 100;
			fc->cc_ref = now;
			fc->cc_init = true;
		}
	} else {
		cc = fc->cc_base + (now - fc->cc_ref);
		cc = clamp_t(s64, cc, 0, design);
		pct = (int)(cc * 100 / design);
		diff = abs(pct - cap);

		if (diff >= X676B_CC_REANCHOR_PCT && quiet) {
			dev_info(fc->dev,
				 "cc re-anchor: cc=%d%% -> ocv=%d%% cur=%d uA status=%d\n",
				 pct, cap, cur, st);
			fc->cc_base = (s64)cap * design / 100;
			fc->cc_ref = now;
			fc->cc_stale = false;
			fc->cc_same_cnt = 0;
		} else if (diff >= X676B_CC_RESYNC_PCT && rest) {
			dev_dbg(fc->dev,
				"cc resync: cc=%d%% -> ocv=%d%% cur=%d uA\n",
				pct, cap, cur);
			fc->cc_base = (s64)cap * design / 100;
			fc->cc_ref = now;
		}
	}

	/*
	 * A dead FGADC keeps returning the same CAR while real current
	 * flows; fall back to OCV after five minutes of that instead of
	 * freezing the reported level.
	 */
	if (abs(cur) > X676B_CC_REST_UA && now == fc->last_cc) {
		if (++fc->cc_same_cnt >= 5)
			fc->cc_stale = true;
	} else {
		fc->cc_same_cnt = 0;
		if (fc->cc_stale) {
			fc->cc_stale = false;
			fc->cc_init = false;
		}
	}
	fc->last_cc = now;
	mutex_unlock(&fc->cc_lock);
}

static int x676b_cc_base_show(struct seq_file *s, void *unused)
{
	struct x676b_fc *fc = s->private;

	mutex_lock(&fc->cc_lock);
	seq_printf(s,
		   "base_uah=%lld ref_uah=%lld init=%d stale=%d same=%d last_uah=%lld\n",
		   fc->cc_base, fc->cc_ref, fc->cc_init, fc->cc_stale,
		   fc->cc_same_cnt, fc->last_cc);
	mutex_unlock(&fc->cc_lock);
	return 0;
}

static ssize_t x676b_cc_base_write(struct file *file, const char __user *buf,
				   size_t len, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct x676b_fc *fc = s->private;
	char kbuf[32];
	s64 val, now;
	int ret;

	if (len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	if (kstrtoll(kbuf, 10, &val))
		return -EINVAL;

	mutex_lock(&fc->cc_lock);
	if (val < 0) {
		fc->cc_init = false;
		fc->cc_stale = false;
		fc->cc_same_cnt = 0;
		dev_info(fc->dev, "cc base reset (manual)\n");
		mutex_unlock(&fc->cc_lock);
		return len;
	}
	ret = x676b_gauge_cc(fc, &now);
	if (ret) {
		mutex_unlock(&fc->cc_lock);
		return ret;
	}
	fc->cc_base = val;
	fc->cc_ref = now;
	fc->cc_init = true;
	fc->cc_stale = false;
	fc->cc_same_cnt = 0;
	dev_info(fc->dev, "cc base override: %lld uAh\n", fc->cc_base);
	mutex_unlock(&fc->cc_lock);
	return len;
}

static int x676b_cc_base_open(struct inode *inode, struct file *file)
{
	return single_open(file, x676b_cc_base_show, inode->i_private);
}

static const struct file_operations x676b_cc_base_fops = {
	.owner = THIS_MODULE,
	.open = x676b_cc_base_open,
	.read = seq_read,
	.write = x676b_cc_base_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static void x676b_cc_work(struct work_struct *work)
{
	struct x676b_fc *fc = container_of(to_delayed_work(work),
					   struct x676b_fc, cc_work);

	x676b_cc_resync(fc);
	schedule_delayed_work(&fc->cc_work, msecs_to_jiffies(60000));
}

/*
 * The charger power supply is named "rt9471-<bus>-<addr>" by the RT9471
 * driver.  The charger sits on i2c5 at 0x53 on this board; keep a plain
 * "rt9471" fallback in case the naming changes.
 */
static struct power_supply *x676b_charger_psy(struct x676b_fc *fc)
{
	struct power_supply *psy;

	if (fc && fc->dev && dev_fwnode(fc->dev)) {
		psy = power_supply_get_by_reference(dev_fwnode(fc->dev),
						    "power-supplies");
		if (!IS_ERR_OR_NULL(psy))
			return psy;
	}
	psy = power_supply_get_by_name("rt9471-5-0053");
	if (!psy)
		psy = power_supply_get_by_name("rt9471");
	return psy;
}

static int x676b_batt_status(struct x676b_fc *fc, int *st)
{
	struct power_supply *psy;
	union power_supply_propval val;
	int ret;

	psy = x676b_charger_psy(fc);
	if (!psy)
		return -ENODEV;
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_STATUS, &val);
	power_supply_put(psy);
	if (ret)
		return ret;
	*st = val.intval;
	return 0;
}

static int x676b_charger_online(struct x676b_fc *fc, bool *online)
{
	struct power_supply *psy;
	union power_supply_propval val;
	int ret;

	psy = x676b_charger_psy(fc);
	if (!psy)
		return -ENODEV;
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE, &val);
	power_supply_put(psy);
	if (ret)
		return ret;
	*online = val.intval != 0;
	return 0;
}

static void x676b_cc_hot_swap_reanchor(struct x676b_fc *fc)
{
	u32 design = x676b_design_uah(fc);
	int cap, cur = 0, st = POWER_SUPPLY_STATUS_UNKNOWN;
	s64 now;

	if (!design)
		return;
	cap = x676b_capacity_now(fc);
	if (cap < 0) {
		dev_warn(fc->dev,
			 "battery re-inserted, OCV read failed (%d)\n", cap);
		return;
	}
	if (x676b_gauge_cc(fc, &now)) {
		dev_warn(fc->dev,
			 "battery re-inserted, gauge CC read failed\n");
		return;
	}
	x676b_gauge_current(fc, &cur);
	x676b_batt_status(fc, &st);

	mutex_lock(&fc->cc_lock);
	fc->cc_base = (s64)cap * design / 100;
	fc->cc_ref = now;
	fc->cc_init = true;
	fc->cc_stale = false;
	fc->cc_same_cnt = 0;
	fc->last_cc = now;
	mutex_unlock(&fc->cc_lock);

	dev_info(fc->dev,
		 "battery re-inserted, re-anchor cc_base=%lld uAh (ocv=%d%% vbat=%d mV temp=%d C cur=%d uA status=%d)\n",
		 fc->cc_base, cap, READ_ONCE(fc->last_vbat_uv) / 1000,
		 fc->batt_temp_c, cur, st);
}

static const char *x676b_zone_name(enum x676b_zone zone)
{
	switch (zone) {
	case X676B_ZONE_LOW:
		return "LOW";
	case X676B_ZONE_FAST:
		return "FAST";
	case X676B_ZONE_TOPOFF:
		return "TOPOFF";
	default:
		return "NONE";
	}
}

/* Report the same SoC userspace sees: coulomb counter, then OCV. */
static int x676b_soc(struct x676b_fc *fc)
{
	int cap = x676b_capacity_cc(fc);

	if (cap < 0)
		cap = x676b_capacity_now(fc);
	return cap;
}

static int x676b_set_charger_prop(struct x676b_fc *fc,
				  enum power_supply_property psp, int val)
{
	struct power_supply *psy = x676b_charger_psy(fc);
	union power_supply_propval v = { .intval = val };
	int ret;

	if (!psy)
		return -ENODEV;
	ret = power_supply_set_property(psy, psp, &v);
	power_supply_put(psy);
	return ret;
}

static int x676b_set_ichg(struct x676b_fc *fc, unsigned int ua)
{
	return x676b_set_charger_prop(fc, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
				      (int)ua);
}

static int x676b_set_aicr(struct x676b_fc *fc, unsigned int ua)
{
	return x676b_set_charger_prop(fc, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
				      (int)ua);
}

static int x676b_set_mivr(struct x676b_fc *fc, unsigned int uv)
{
	return x676b_set_charger_prop(fc, POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
				      (int)uv);
}

static int x676b_charger_current_max(struct x676b_fc *fc, int *ua)
{
	struct power_supply *psy = x676b_charger_psy(fc);
	union power_supply_propval val;
	int ret;

	if (!psy)
		return -ENODEV;
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CURRENT_MAX, &val);
	power_supply_put(psy);
	if (ret)
		return ret;
	*ua = val.intval;
	return 0;
}

/*
 * Only dedicated chargers (DCP / Apple Brick ID) understand the QC2.0
 * D+/D- sequence.  Forcing it on an SDP/CDP data port would break the USB
 * link, so such ports stay at 5 V.
 */
static bool x676b_qc_available(struct x676b_fc *fc)
{
	struct power_supply *psy = x676b_charger_psy(fc);
	union power_supply_propval val;
	bool ok = false;
	int ret;

	if (!psy)
		return false;
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_USB_TYPE, &val);
	power_supply_put(psy);
	if (ret)
		return false;
	if (val.intval == POWER_SUPPLY_USB_TYPE_DCP ||
	    val.intval == POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID)
		ok = true;
	return ok;
}

/*
 * Dropping the QC request is always safe, so it must not depend on the
 * high-power gates; x676b_qc_set() refuses every request when they fail.
 */
static void __x676b_qc_force_5v_locked(struct x676b_fc *fc)
{
	u8 dpdm;

	if (!fc->adap || !fc->qc_dp)
		return;
	x676b_qc_park_locked(fc);
	if (x676b_qc_rd(fc, 0x0e, &dpdm) == 0)
		x676b_qc_wr(fc, 0x0e, dpdm | 0x01);
	fc->proto = X676B_IO_NONE;
}

static void x676b_qc_force_5v(struct x676b_fc *fc)
{
	if (!fc->adap || !fc->qc_dp)
		return;
	mutex_lock(&fc->proto_lock);
	if (fc->proto != X676B_IO_PE)
		__x676b_qc_force_5v_locked(fc);
	mutex_unlock(&fc->proto_lock);
}

static void x676b_qc_off(struct x676b_fc *fc)
{
	int ret = x676b_qc_set(fc, 5000);

	if (ret == -EPERM || ret == -ENODEV)
		x676b_qc_force_5v(fc);
}

/* Drop protocol ownership without rising VBUS (cable removed / policy reset). */
static void x676b_proto_release(struct x676b_fc *fc)
{
	mutex_lock(&fc->proto_lock);
	if (fc->proto == X676B_IO_PE) {
		if (fc->adap)
			x676b_qc_wr(fc, X676B_PE_RT9471_REG_PUMP_EXP, 0x00);
		fc->pe_target_mv = 0;
		fc->pe_vbus_uv = -1;
	} else if (fc->proto == X676B_IO_QC && fc->adap) {
		x676b_qc_park_locked(fc);
	}
	fc->proto = X676B_IO_NONE;
	mutex_unlock(&fc->proto_lock);
}
static void x676b_mark_manual(struct x676b_fc *fc)
{
	if (!fc->manual_override) {
		fc->manual_override = true;
		dev_info(fc->dev,
			 "charge policy: manual debugfs override, auto HV held until cable reset\n");
	}
}

static bool x676b_hv_ready(struct x676b_fc *fc)
{
	return allow_high_power && fc->allow && fc->batt_valid &&
	       fc->batt_temp_c >= 0 && fc->batt_temp_c <= 45 &&
	       fc->tdie_temp_c < 60 && !fc->fault;
}

static enum x676b_io_proto x676b_get_proto(struct x676b_fc *fc)
{
	enum x676b_io_proto proto;

	mutex_lock(&fc->proto_lock);
	proto = fc->proto;
	mutex_unlock(&fc->proto_lock);
	return proto;
}

static void x676b_hv_drop(struct x676b_fc *fc, const char *why)
{
	enum x676b_io_proto proto = x676b_get_proto(fc);

	if (proto == X676B_IO_QC) {
		x676b_qc_off(fc);
		dev_info(fc->dev,
			 "charge policy: HV drop (%s): qc2 -> 5V\n", why);
	} else if (proto == X676B_IO_PE) {
		x676b_proto_release(fc);
		dev_info(fc->dev,
			 "charge policy: HV drop (%s): pe2 -> 5V (PUMP_EXP=0)\n",
			 why);
	}
}

static void x676b_policy_apply_limits(struct x676b_fc *fc,
				      unsigned int ichg, unsigned int aicr,
				      unsigned int mivr)
{
	int ret;

	if (mivr != fc->policy_mivr_uv) {
		ret = x676b_set_mivr(fc, mivr);
		if (!ret)
			fc->policy_mivr_uv = mivr;
		else
			dev_warn_ratelimited(fc->dev,
					     "charge policy: MIVR %u uV set failed: %d\n",
					     mivr, ret);
	}
	if (aicr != fc->policy_aicr_ua) {
		ret = x676b_set_aicr(fc, aicr);
		if (!ret)
			fc->policy_aicr_ua = aicr;
		else
			dev_warn_ratelimited(fc->dev,
					     "charge policy: AICR %u uA set failed: %d\n",
					     aicr, ret);
	}
	if (ichg != fc->policy_limit_ua) {
		ret = x676b_set_ichg(fc, ichg);
		if (!ret)
			fc->policy_limit_ua = ichg;
		else
			dev_warn_ratelimited(fc->dev,
					     "charge policy: ICHG %u uA set failed: %d\n",
					     ichg, ret);
	}
}

static void x676b_policy_apply(struct x676b_fc *fc, enum x676b_zone zone,
			       bool gate, bool dcp, bool first)
{
	unsigned int ichg, aicr = X676B_5V_AICR_UA,
		     mivr = X676B_5V_MIVR_UV;
	bool want_hv = false;
	int vbus = -1;

	(void)first;
	switch (zone) {
	case X676B_ZONE_LOW:
		ichg = X676B_LOW_ICHG_UA;
		break;
	case X676B_ZONE_FAST:
		if (gate) {
			ichg = fast_ichg_ua;
			want_hv = true;
		} else {
			ichg = X676B_SAFE_ICHG_UA;
		}
		break;
	case X676B_ZONE_TOPOFF:
		ichg = X676B_TOPOFF_ICHG_UA;
		break;
	default:
		return;
	}

	if (fc->manual_override) {
		if (!gate) {
			x676b_hv_drop(fc, "manual/gate off");
			x676b_policy_apply_limits(fc, ichg, aicr, mivr);
		}
		dev_info(fc->dev,
			 "charge policy: zone=%s soc=%d%% gate=%d dcp=%d manual=1 ichg=%u proto=%s hv_done=%d hv_proto=%s vbus=%d mV fallback=%s\n",
			 x676b_zone_name(zone), fc->policy_cap, gate, dcp,
			 fc->policy_limit_ua, x676b_proto_name(x676b_get_proto(fc)),
			 fc->policy_hv_done,
			 x676b_proto_name(fc->policy_hv_proto),
			 fc->policy_vbus_uv / 1000,
			 fc->policy_hv_reason ?: "none");
		return;
	}

	if (want_hv && dcp) {
		if (!fc->policy_hv_done && x676b_hv_ready(fc)) {
			enum x676b_io_proto res = X676B_IO_NONE;
			const char *reason = "not attempted";
			int neg_vbus = -1;

			mutex_lock(&fc->proto_lock);
			if (fc->proto == X676B_IO_NONE &&
			    !fc->manual_override) {
				res = x676b_auto_negotiate_locked(fc, &neg_vbus,
								  &reason);
				fc->policy_hv_done = true;
				fc->policy_hv_proto = res;
				fc->policy_hv_fallback =
					(res == X676B_IO_NONE);
				fc->policy_vbus_uv = neg_vbus;
				fc->policy_hv_reason = reason;
			} else if (fc->proto != X676B_IO_NONE) {
				fc->policy_hv_done = true;
				fc->policy_hv_proto = fc->proto;
				fc->policy_hv_fallback = false;
				fc->policy_hv_reason = "proto already active";
			}
			mutex_unlock(&fc->proto_lock);
		} else if (!fc->policy_hv_done && !x676b_hv_ready(fc)) {
			fc->policy_hv_reason = "gate invalid";
		}

		if (fc->policy_hv_proto == X676B_IO_QC) {
			ichg = fast_ichg_ua;
			aicr = X676B_HV_AICR_UA;
			mivr = X676B_HV_MIVR_QC_UV;
		} else if (fc->policy_hv_proto == X676B_IO_PE) {
			ichg = fast_ichg_ua;
			aicr = X676B_HV_AICR_UA;
			mivr = X676B_HV_MIVR_PE_UV;
		} else {
			/* 5 V DCP fallback: safe/standard 5 V limits. */
			ichg = min_t(unsigned int, fast_ichg_ua,
				     X676B_5V_DCP_ICHG_UA);
			aicr = X676B_5V_AICR_UA;
			mivr = X676B_5V_MIVR_UV;
		}
	} else if (want_hv && !dcp) {
		int curmax = 500000;

		x676b_hv_drop(fc, "non-DCP source");
		if (fc->policy_hv_proto != X676B_IO_NONE)
			dev_info(fc->dev,
				 "charge policy: non-DCP source, HV released\n");
		fc->policy_hv_done = false;
		fc->policy_hv_proto = X676B_IO_NONE;
		fc->policy_hv_fallback = false;
		fc->policy_hv_reason = "non-DCP source (SDP/CDP)";
		if (x676b_charger_current_max(fc, &curmax) || curmax < 500000)
			curmax = 500000;
		if (curmax > 1500000)
			curmax = 1500000;
		aicr = curmax;
		mivr = X676B_5V_MIVR_UV;
		ichg = min_t(unsigned int, fast_ichg_ua,
			     X676B_5V_DCP_ICHG_UA);
	} else {
		x676b_hv_drop(fc, gate ? "left FAST" : "gate lost");
		if (fc->policy_hv_proto != X676B_IO_NONE) {
			fc->policy_hv_proto = X676B_IO_NONE;
			fc->policy_hv_reason = gate ? "left FAST" : "gate lost";
			if (fc->policy_hv_done)
				fc->policy_hv_fallback = true;
		}
	}

	x676b_policy_apply_limits(fc, ichg, aicr, mivr);
	if (!x676b_read_vbus_uv(fc, &vbus))
		fc->policy_vbus_uv = vbus;
	dev_info(fc->dev,
		 "charge policy: zone=%s soc=%d%% gate=%d dcp=%d ichg=%u aicr=%u mivr=%u proto=%s hv_done=%d hv_proto=%s vbus=%d mV fallback=%s manual=%d\n",
		 x676b_zone_name(zone), fc->policy_cap, gate, dcp,
		 fc->policy_limit_ua, fc->policy_aicr_ua, fc->policy_mivr_uv,
		 x676b_proto_name(x676b_get_proto(fc)), fc->policy_hv_done,
		 x676b_proto_name(fc->policy_hv_proto),
		 fc->policy_vbus_uv / 1000,
		 fc->policy_hv_reason ?: "none", fc->manual_override);
}

static void x676b_charge_policy_reset(struct x676b_fc *fc, const char *why)
{
	bool was_active = fc->zone != X676B_ZONE_NONE || fc->manual_override;

	if (was_active)
		dev_info(fc->dev, "charge policy: %s, reset\n", why);
	x676b_hv_drop(fc, why);
	fc->zone = X676B_ZONE_NONE;
	fc->policy_done = false;
	fc->policy_gate = false;
	fc->policy_dcp = false;
	fc->policy_hv_done = false;
	fc->policy_hv_proto = X676B_IO_NONE;
	fc->policy_hv_fallback = false;
	fc->manual_override = false;
	fc->policy_cap = -1;
	fc->policy_vbus_uv = -1;
	fc->policy_hv_reason = why;
	x676b_policy_apply_limits(fc, X676B_SAFE_ICHG_UA,
				  X676B_5V_AICR_UA, X676B_5V_MIVR_UV);
	if (!fc->batt_present || !fc->batt_valid) {
		x676b_set_charger_prop(fc, POWER_SUPPLY_PROP_STATUS, 0);
		fc->chg_disabled_by_ntc = true;
	}
}

static void x676b_charge_policy(struct x676b_fc *fc)
{
	enum x676b_zone zone = fc->zone;
	bool gate, dcp, need, first, online = false;
	int st, cap;

	x676b_update(fc);
	if (!fc->batt_present || !fc->batt_valid) {
		x676b_charge_policy_reset(fc, "battery missing");
		return;
	}
	if (fc->chg_disabled_by_ntc) {
		x676b_set_charger_prop(fc, POWER_SUPPLY_PROP_STATUS, 1);
		fc->chg_disabled_by_ntc = false;
	}
	x676b_cc_resync(fc);

	if (x676b_batt_status(fc, &st) ||
	    st != POWER_SUPPLY_STATUS_CHARGING) {
		if (x676b_charger_online(fc, &online) || !online) {
			x676b_charge_policy_reset(fc, "cable removed");
		} else if (fc->manual_override) {
			if (!fc->allow)
				x676b_hv_drop(fc, "gate off while not charging");
		} else {
			x676b_charge_policy_reset(fc, "not charging (Full/Idle)");
		}
		return;
	}

	cap = x676b_soc(fc);
	if (cap < 0)
		return;
	fc->policy_cap = cap;

	switch (zone) {
	case X676B_ZONE_LOW:
		if (cap >= X676B_TOPOFF_ENTER_PCT)
			zone = X676B_ZONE_TOPOFF;
		else if (cap >= X676B_FAST_ENTER_PCT)
			zone = X676B_ZONE_FAST;
		break;
	case X676B_ZONE_FAST:
		if (cap >= X676B_TOPOFF_ENTER_PCT)
			zone = X676B_ZONE_TOPOFF;
		else if (cap <= X676B_FAST_EXIT_LOW_PCT)
			zone = X676B_ZONE_LOW;
		break;
	case X676B_ZONE_TOPOFF:
		if (cap <= X676B_TOPOFF_EXIT_PCT)
			zone = X676B_ZONE_FAST;
		break;
	default:
		if (cap >= X676B_TOPOFF_ENTER_PCT)
			zone = X676B_ZONE_TOPOFF;
		else if (cap >= X676B_FAST_ENTER_PCT)
			zone = X676B_ZONE_FAST;
		else
			zone = X676B_ZONE_LOW;
		break;
	}

	gate = fc->allow;
	dcp = x676b_qc_available(fc);

	/*
	 * Negotiate once per cable session (policy_hv_done) and only in
	 * FAST with a valid gate and a DCP/Apple-Brick-ID source.  Retry
	 * only when the source type or gate changes; never poll DPDM.
	 */
	need = !fc->policy_done || zone != fc->zone ||
	       gate != fc->policy_gate || dcp != fc->policy_dcp;
	if (!need && zone == X676B_ZONE_FAST && gate && dcp &&
	    !fc->policy_hv_done && x676b_hv_ready(fc))
		need = true;
	if (!need)
		return;

	first = !fc->policy_done;
	fc->zone = zone;
	fc->policy_gate = gate;
	fc->policy_dcp = dcp;
	fc->policy_done = true;
	x676b_policy_apply(fc, zone, gate, dcp, first);
}

static void x676b_policy_work(struct work_struct *work)
{
	struct x676b_fc *fc = container_of(to_delayed_work(work),
					   struct x676b_fc, policy_work);

	if (auto_charge_policy)
		x676b_charge_policy(fc);
	schedule_delayed_work(&fc->policy_work,
			      msecs_to_jiffies(X676B_POLICY_PERIOD_MS));
}

static int x676b_policy_show(struct seq_file *s, void *unused)
{
	struct x676b_fc *fc = s->private;
	int vbus = -1;
	enum x676b_io_proto proto;

	if (!x676b_read_vbus_uv(fc, &vbus))
		fc->policy_vbus_uv = vbus;
	else
		vbus = fc->policy_vbus_uv;
	proto = x676b_get_proto(fc);
	seq_printf(s, "auto_charge_policy: %d\n", auto_charge_policy);
	seq_printf(s, "zone: %s\n", x676b_zone_name(fc->zone));
	seq_printf(s, "soc: %d %%\n", fc->policy_cap);
	seq_printf(s, "ichg_limit: %u uA\n", fc->policy_limit_ua);
	seq_printf(s, "aicr_limit: %u uA\n", fc->policy_aicr_ua);
	seq_printf(s, "mivr_limit: %u uV\n", fc->policy_mivr_uv);
	seq_printf(s, "proto: %s\n", x676b_proto_name(proto));
	seq_printf(s, "hv_done: %d\n", fc->policy_hv_done);
	seq_printf(s, "hv_proto: %s\n", x676b_proto_name(fc->policy_hv_proto));
	seq_printf(s, "vbus_uv: %d\n", vbus);
	seq_printf(s, "fallback_reason: %s\n", fc->policy_hv_reason ?: "none");
	seq_printf(s, "manual_override: %d\n", fc->manual_override);
	seq_printf(s, "gate: %d\n", fc->policy_gate);
	seq_printf(s, "fast_ichg_ua: %u\n", fast_ichg_ua);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(x676b_policy);

static enum power_supply_property x676b_batt_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
};

static int x676b_batt_get(struct power_supply *psy,
			  enum power_supply_property psp,
			  union power_supply_propval *val)
{
	struct x676b_fc *fc = power_supply_get_drvdata(psy);
	int uv, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		x676b_update(fc);
		val->intval = fc->batt_present ? 1 : 0;
		return 0;
	case POWER_SUPPLY_PROP_STATUS: {
		int st;

		x676b_update(fc);
		if (!fc->batt_present) {
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
			return 0;
		}
		ret = x676b_batt_status(fc, &st);
		if (ret)
			return ret;
		val->intval = st;
		return 0;
	}
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = x676b_vbat_uv(fc, &uv);
		if (ret)
			return ret;
		val->intval = uv;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		x676b_update(fc);
		if (!fc->batt_valid)
			return -ENODATA;
		val->intval = fc->batt_temp_c * 10;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = x676b_capacity_cc(fc);
		if (ret < 0)
			ret = x676b_capacity_now(fc);
		if (ret < 0)
			return ret;
		val->intval = ret;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER: {
		struct x676b_battery_algo_info info;
		u32 design = x676b_design_uah(fc);
		s64 cc;

		ret = x676b_cc_value(fc, &cc);
		if (ret) {
			/* Not anchored yet: report the OCV-implied charge. */
			int cap = x676b_capacity_now(fc);

			if (cap < 0)
				return ret;
			cc = (s64)cap * design / 100;
		}
		/* Keep the counter consistent with the aged charge_full. */
		x676b_algo_read_info(design, &info);
		if (cc > (s64)info.charge_full_uah)
			cc = info.charge_full_uah;
		val->intval = (int)cc;
		return 0;
	}
	case POWER_SUPPLY_PROP_CHARGE_FULL: {
		struct x676b_battery_algo_info info;

		x676b_algo_read_info(x676b_design_uah(fc), &info);
		val->intval = (int)info.charge_full_uah;
		return 0;
	}
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = (int)x676b_design_uah(fc);
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = (fc->batt_info &&
			       fc->batt_info->voltage_max_design_uv > 0) ?
			      fc->batt_info->voltage_max_design_uv : 4200000;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		val->intval = (fc->batt_info &&
			       fc->batt_info->voltage_min_design_uv > 0) ?
			      fc->batt_info->voltage_min_design_uv : 3400000;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW: {
		int ua;

		ret = x676b_gauge_current(fc, &ua);
		if (ret)
			return ret;
		val->intval = ua;
		return 0;
	}
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = POWER_SUPPLY_HEALTH_GOOD;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LIPO;
		return 0;
	case POWER_SUPPLY_PROP_CYCLE_COUNT: {
		struct x676b_battery_algo_info info;

		x676b_algo_read_info(x676b_design_uah(fc), &info);
		val->intval = (int)info.cycle_count;
		return 0;
	}
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc x676b_batt_desc = {
	.name = "x676b-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = x676b_batt_props,
	.num_properties = ARRAY_SIZE(x676b_batt_props),
	.get_property = x676b_batt_get,
};

static int x676b_capacity_from_vbat(int mv, int tc)
{
	int k = 0, i;

	for (i = 1; i < 5; i++)
		if (abs(ocv_t[i] - tc) < abs(ocv_t[k] - tc))
			k = i;

	if (mv >= ocv_v[k][10])
		return 100;
	if (mv <= ocv_v[k][0])
		return 0;
	for (i = 0; i < 10; i++) {
		if (ocv_v[k][i] <= mv && mv <= ocv_v[k][i+1])
			return i * 10 + (mv - ocv_v[k][i]) * 10 /
				(ocv_v[k][i+1] - ocv_v[k][i]);
	}
	return 0;
}

static int x676b_qc_regs(struct x676b_fc *fc, unsigned int mv)
{
	u8 dpdm;
	int ret = 0;

	x676b_update(fc);
	mutex_lock(&fc->proto_lock);
	if (fc->proto == X676B_IO_PE) {
		ret = -EBUSY;
		goto out;
	}
	if (mv == 0) {
		x676b_qc_park_locked(fc);
		if (x676b_qc_rd(fc, 0x0e, &dpdm) == 0)
			x676b_qc_wr(fc, 0x0e, dpdm & ~0x01);
		fc->proto = X676B_IO_NONE;
		goto out;
	}

	if (!allow_high_power) {
		ret = -EPERM;
		goto out;
	}
	if (!fc->allow) {
		ret = -EPERM;
		goto out;
	}
	if (!fc->batt_valid || fc->tdie_temp_c >= 60 || fc->fault) {
		ret = -EPERM;
		goto out;
	}

	x676b_qc_wr(fc, 0xa0, 0x69);
	x676b_qc_wr(fc, 0xa1, 0x96);
	x676b_qc_wr(fc, 0x4f, 0x01);
	x676b_qc_wr(fc, 0x4e, 0x00);
	if (x676b_qc_rd(fc, 0x0e, &dpdm) == 0)
		x676b_qc_wr(fc, 0x0e, dpdm & ~0x01);

	switch (mv) {
	case 5000:
		if (x676b_qc_rd(fc, 0x0e, &dpdm) == 0)
			x676b_qc_wr(fc, 0x0e, dpdm | 0x01);
		break;
	case 9000:
		x676b_qc_wr(fc, 0x4e, 0x60);
		break;
	case 12000:
		if (x676b_qc_rd(fc, 0x0e, &dpdm) == 0)
			x676b_qc_wr(fc, 0x0e, dpdm | 0x01);
		x676b_qc_wr(fc, 0x4e, 0x60);
		break;
	default:
		x676b_qc_dp30(fc, false);
		ret = -EINVAL;
		goto out;
	}
	msleep(1300);
	fc->proto = X676B_IO_QC;
out:
	mutex_unlock(&fc->proto_lock);
	return ret;
}

static int x676b_capacity_show(struct seq_file *s, void *unused)
{
	struct x676b_fc *fc = s->private;
	int vbat = 0, uv, pct;

	if (!x676b_vbat_uv(fc, &uv))
		vbat = uv / 1000;
	x676b_update(fc);
	pct = x676b_capacity_now(fc);
	if (pct < 0)
		pct = x676b_capacity_from_vbat(vbat,
					       fc->batt_valid ? fc->batt_temp_c : 25);
	seq_printf(s, "capacity=%d%% vbat=%dmV batt=%dC\n",
		   pct, vbat, fc->batt_temp_c);
	return 0;
}

static int x676b_capacity_open(struct inode *inode, struct file *file)
{
	return single_open(file, x676b_capacity_show, inode->i_private);
}

static const struct file_operations x676b_capacity_fops = {
	.owner = THIS_MODULE,
	.open = x676b_capacity_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int x676b_qc_regs_show(struct seq_file *s, void *unused)
{
	struct x676b_fc *fc = s->private;

	x676b_update(fc);
	seq_printf(s, "allow_high_power=%d gate=%d batt=%d pcb=%d tdie=%d fault=%d\n",
		   allow_high_power, fc->allow, fc->batt_temp_c,
		   fc->pcb_temp_c, fc->tdie_temp_c, fc->fault);
	return 0;
}

static ssize_t x676b_qc_regs_write(struct file *file, const char __user *buf,
				   size_t len, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct x676b_fc *fc = s->private;
	char kbuf[8];
	unsigned int mv;
	int ret;

	if (len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	if (sscanf(kbuf, "%u", &mv) != 1)
		return -EINVAL;
	ret = x676b_qc_regs(fc, mv);
	if (ret >= 0)
		x676b_mark_manual(fc);
	return ret < 0 ? ret : len;
}

static int x676b_qc_regs_open(struct inode *inode, struct file *file)
{
	return single_open(file, x676b_qc_regs_show, inode->i_private);
}

static const struct file_operations x676b_qc_regs_fops = {
	.owner = THIS_MODULE,
	.open = x676b_qc_regs_open,
	.read = seq_read,
	.write = x676b_qc_regs_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/*
 * Raw RT9471 register poke for bring-up (hex "reg value").  Debugfs only,
 * 0600: it bypasses every protection and must not be used by userspace
 * charging logic.
 */
static int x676b_qc_raw_show(struct seq_file *s, void *unused)
{
	seq_puts(s, "write \"reg value\" in hex, e.g. \"4e 60\"\n");
	return 0;
}

static ssize_t x676b_qc_raw_write(struct file *file, const char __user *buf,
				  size_t len, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct x676b_fc *fc = s->private;
	char kbuf[24];
	unsigned int v[5];
	u8 msg[5];
	struct i2c_msg m;
	int n, i, ret;

	if (len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	n = sscanf(kbuf, "%x %x %x %x %x", &v[0], &v[1], &v[2], &v[3], &v[4]);
	if (n < 2)
		return -EINVAL;
	for (i = 0; i < n; i++) {
		if (v[i] > 0xff)
			return -EINVAL;
		msg[i] = v[i];
	}
	if (!fc->adap)
		return -ENODEV;

	mutex_lock(&fc->proto_lock);
	if (fc->proto == X676B_IO_PE) {
		ret = -EBUSY;
		goto out;
	}
	if (v[0] == X676B_PE_RT9471_REG_PUMP_EXP) {
		/* PE2.0 control is owned by the PE backend. */
		ret = -EPERM;
		goto out;
	}
	m.addr = 0x53;
	m.flags = 0;
	m.len = n;
	m.buf = msg;
	ret = i2c_transfer(fc->adap, &m, 1) == 1 ? 0 : -EIO;
	if (!ret && (v[0] == 0x0e || v[0] == 0x4e || v[0] == 0x4f))
		fc->proto = X676B_IO_QC;
out:
	mutex_unlock(&fc->proto_lock);
	if (ret >= 0)
		x676b_mark_manual(fc);
	return ret < 0 ? ret : len;
}

static int x676b_qc_raw_open(struct inode *inode, struct file *file)
{
	return single_open(file, x676b_qc_raw_show, inode->i_private);
}

static const struct file_operations x676b_qc_raw_fops = {
	.owner = THIS_MODULE,
	.open = x676b_qc_raw_open,
	.read = seq_read,
	.write = x676b_qc_raw_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* qc_dp: 0 = drive low, 1 = drive high, 2 = high impedance. */
static int x676b_qc_dp_show(struct seq_file *s, void *unused)
{
	struct x676b_fc *fc = s->private;
	int dir = -1;

	if (fc->qc_dp)
		dir = gpiod_get_direction(fc->qc_dp);
	seq_printf(s, "direction=%d value=%d\n", dir,
		   fc->qc_dp ? gpiod_get_value_cansleep(fc->qc_dp) : -1);
	return 0;
}

static ssize_t x676b_qc_dp_write(struct file *file, const char __user *buf,
				 size_t len, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct x676b_fc *fc = s->private;
	char kbuf[8];
	int val, ret = 0;

	if (!fc->qc_dp)
		return -ENODEV;
	if (len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	if (kstrtoint(kbuf, 10, &val))
		return -EINVAL;
	mutex_lock(&fc->proto_lock);
	if (fc->proto == X676B_IO_PE) {
		mutex_unlock(&fc->proto_lock);
		return -EBUSY;
	}
	switch (val) {
	case 0:
		ret = gpiod_direction_output(fc->qc_dp, 0);
		break;
	case 1:
		ret = gpiod_direction_output(fc->qc_dp, 1);
		break;
	case 2:
		ret = gpiod_direction_input(fc->qc_dp);
		break;
	default:
		ret = -EINVAL;
		break;
	}
	if (!ret)
		fc->proto = X676B_IO_QC;
	mutex_unlock(&fc->proto_lock);
	if (!ret)
		x676b_mark_manual(fc);
	return ret ? ret : len;
}

static int x676b_qc_dp_open(struct inode *inode, struct file *file)
{
	return single_open(file, x676b_qc_dp_show, inode->i_private);
}

static const struct file_operations x676b_qc_dp_fops = {
	.owner = THIS_MODULE,
	.open = x676b_qc_dp_open,
	.read = seq_read,
	.write = x676b_qc_dp_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/*
 * MTK PE2.0 voltage backend.
 *
 * PE2.0 uses RT9471 register 0x0D (PE_SEL=1, PE20_CODE, PE_EN) and the
 * chip's own VBUS current-pattern handshake.  It is mutually exclusive
 * with the QC2.0 DPDM path: PE parks DPDM before starting, and QC paths
 * refuse to run while proto == PE.  The target voltage is only reported
 * successful after FL_PE_DONE (IRQ2 bit3) and a real HL7138 VBUS ADC
 * check within tolerance.
 */
static const char *x676b_proto_name(enum x676b_io_proto p)
{
	switch (p) {
	case X676B_IO_QC: return "qc2";
	case X676B_IO_PE: return "pe2";
	default: return "none";
	}
}

static int x676b_pe_code_for_mv(unsigned int mv)
{
	switch (mv) {
	case 5500: return 0;	/* PE20_CODE 0: 5.5 V */
	case 8500: return 6;	/* PE20_CODE 6: 8.5 V */
	case 9000: return 7;	/* PE20_CODE 7: 9.0 V */
	default: return -EINVAL;
	}
}

static int x676b_pe_release(struct x676b_fc *fc)
{
	int ret = 0;

	mutex_lock(&fc->proto_lock);
	if (fc->proto == X676B_IO_PE) {
		ret = x676b_qc_wr(fc, X676B_PE_RT9471_REG_PUMP_EXP, 0x00);
		if (!ret) {
			fc->proto = X676B_IO_NONE;
			fc->pe_target_mv = 0;
		}
	}
	mutex_unlock(&fc->proto_lock);
	return ret;
}

static int x676b_pe_request_voltage_locked(struct x676b_fc *fc,
					   unsigned int target_mv)
{
	u8 irq2 = 0;
	int code, ret, vbus;
	unsigned long timeout;
	bool done = false;

	code = x676b_pe_code_for_mv(target_mv);
	if (code < 0)
		return -EINVAL;
	if (!fc->adap)
		return -ENODEV;

	fc->pe_target_mv = target_mv;
	fc->pe_vbus_uv = -1;
	fc->pe_last_error = 0;

	if (!allow_high_power || !fc->allow || !fc->batt_valid ||
	    fc->tdie_temp_c >= 60 || fc->fault) {
		ret = -EPERM;
		goto fail;
	}

	/* Never leave any QC DPDM state active while PE2.0 runs. */
	x676b_qc_park_locked(fc);
	fc->proto = X676B_IO_NONE;

	/* Read-clear any stale FL_PE_DONE; keep PE_SEL/code for retargeting. */
	if (x676b_qc_rd(fc, X676B_PE_RT9471_REG_IRQ2, &irq2)) {
		ret = -EIO;
		goto fail;
	}

	fc->proto = X676B_IO_PE;

	/* PE_SEL=1 (PE2.0), code, then PE_EN=1 starts the pattern. */
	ret = x676b_qc_wr(fc, X676B_PE_RT9471_REG_PUMP_EXP,
			  X676B_PE_EN | X676B_PE_SEL | (u8)code);
	if (ret)
		goto fail;

	timeout = jiffies + msecs_to_jiffies(X676B_PE_DONE_TIMEOUT_MS);
	while (time_before(jiffies, timeout)) {
		msleep(X676B_PE_POLL_MS);
		ret = x676b_qc_rd(fc, X676B_PE_RT9471_REG_IRQ2, &irq2);
		if (ret)
			continue;
		if (irq2 & X676B_PE_FL_PE_DONE) {
			done = true;
			break;
		}
	}
	if (!done) {
		ret = -ETIMEDOUT;
		dev_warn(fc->dev,
			 "PE2.0 %u mV: FL_PE_DONE timeout (%u ms)\n",
			 target_mv, X676B_PE_DONE_TIMEOUT_MS);
		goto fail;
	}

	/* Let VBUS settle, then verify the real voltage via HL7138 ADC. */
	msleep(30);
	ret = x676b_read_vbus_uv(fc, &vbus);
	if (ret) {
		dev_warn(fc->dev, "PE2.0 %u mV: HL7138 VBUS read failed %d\n",
			 target_mv, ret);
		goto fail;
	}
	fc->pe_vbus_uv = vbus;
	if (abs(vbus - (int)target_mv * 1000) > X676B_PE_TOLERANCE_UV) {
		ret = -EREMOTEIO;
		dev_warn(fc->dev,
			 "PE2.0 target %u mV but HL7138 VBUS=%d uV (tol %d uV)\n",
			 target_mv, vbus, X676B_PE_TOLERANCE_UV);
		goto fail;
	}

	fc->pe_last_error = 0;
	dev_info(fc->dev, "PE2.0 target %u mV OK, HL7138 VBUS=%d uV\n",
		 target_mv, vbus);
	return 0;

fail:
	if (fc->proto == X676B_IO_PE) {
		x676b_qc_wr(fc, X676B_PE_RT9471_REG_PUMP_EXP, 0x00);
		fc->proto = X676B_IO_NONE;
		fc->pe_target_mv = 0;
	}
	fc->pe_last_error = ret;
	return ret;
}

static int x676b_pe_request_voltage(struct x676b_fc *fc,
				    unsigned int target_mv)
{
	int ret;

	x676b_update(fc);
	mutex_lock(&fc->proto_lock);
	ret = x676b_pe_request_voltage_locked(fc, target_mv);
	mutex_unlock(&fc->proto_lock);
	return ret;
}

static enum x676b_io_proto
x676b_auto_negotiate_locked(struct x676b_fc *fc, int *vbus_uv,
			    const char **reason)
{
	int ret, vbus = -1;

	*vbus_uv = -1;
	*reason = "not started";
	if (!x676b_hv_ready(fc)) {
		*reason = "gate invalid";
		return X676B_IO_NONE;
	}
	if (fc->proto != X676B_IO_NONE) {
		*reason = "proto busy";
		return X676B_IO_NONE;
	}

	/* Step 1: QC2.0 9 V via RT9471 DPDM. */
	ret = __x676b_qc_set_locked(fc, 9000);
	if (ret == 0) {
		ret = x676b_read_vbus_uv(fc, &vbus);
		if (ret == 0 && vbus >= X676B_HV_VBUS_OK_UV) {
			fc->pe_target_mv = 0;
			fc->pe_vbus_uv = -1;
			*vbus_uv = vbus;
			*reason = "qc2 9V ok";
			dev_info(fc->dev,
				 "charge policy: auto HV qc2 ok, vbus=%d mV\n",
				 vbus / 1000);
			return X676B_IO_QC;
		}
		dev_info(fc->dev,
			 "charge policy: auto HV qc2 no VBUS rise (vbus=%d mV err=%d), trying pe2\n",
			 vbus / 1000, ret);
	} else {
		dev_info(fc->dev,
			 "charge policy: auto HV qc2 failed (%d), trying pe2\n",
			 ret);
	}

	/* Park DPDM / request 5 V before the PE2.0 handshake. */
	__x676b_qc_force_5v_locked(fc);
	fc->proto = X676B_IO_NONE;
	msleep(50);

	/* Step 2: PE2.0 9 V, then the 8.5 V profile accepted by the stock TA. */
	ret = x676b_pe_request_voltage_locked(fc, X676B_PE_TARGET_HIGH_MV);
	if (ret) {
		dev_info(fc->dev,
			 "charge policy: auto HV pe2 %d mV failed (%d), trying %d mV\n",
			 X676B_PE_TARGET_HIGH_MV, ret,
			 X676B_PE_TARGET_SAFE_MV);
		if (x676b_hv_ready(fc))
			ret = x676b_pe_request_voltage_locked(
				fc, X676B_PE_TARGET_SAFE_MV);
	}
	if (ret == 0 && fc->pe_target_mv == X676B_PE_TARGET_HIGH_MV) {
		/* PE backend already checked 9 V +/- 300 mV; require >= 8.2 V. */
		if (fc->pe_vbus_uv >= X676B_HV_VBUS_OK_UV) {
			*vbus_uv = fc->pe_vbus_uv;
			*reason = "pe2 9V ok";
			dev_info(fc->dev,
				 "charge policy: auto HV pe2 ok target=%d mV vbus=%d mV\n",
				 fc->pe_target_mv, fc->pe_vbus_uv / 1000);
			return X676B_IO_PE;
		}
		ret = -EREMOTEIO;
	}
	if (ret == 0 && fc->pe_target_mv == X676B_PE_TARGET_SAFE_MV &&
	    fc->pe_vbus_uv >= X676B_HV_VBUS_OK_UV) {
		*vbus_uv = fc->pe_vbus_uv;
		*reason = "pe2 8.5V ok";
		dev_info(fc->dev,
			 "charge policy: auto HV pe2 ok target=%d mV vbus=%d mV\n",
			 fc->pe_target_mv, fc->pe_vbus_uv / 1000);
		return X676B_IO_PE;
	}

	/* Step 3: clean fallback to 5 V DCP. */
	if (fc->proto == X676B_IO_PE) {
		if (fc->adap)
			x676b_qc_wr(fc, X676B_PE_RT9471_REG_PUMP_EXP, 0x00);
		fc->proto = X676B_IO_NONE;
		fc->pe_target_mv = 0;
		fc->pe_vbus_uv = -1;
	}
	__x676b_qc_force_5v_locked(fc);
	fc->proto = X676B_IO_NONE;
	vbus = -1;
	if (x676b_read_vbus_uv(fc, &vbus))
		vbus = -1;
	*vbus_uv = vbus;
	*reason = "qc2/pe2 failed, 5V DCP fallback";
	dev_info(fc->dev,
		 "charge policy: auto HV fallback 5V DCP (vbus=%d mV)\n",
		 vbus / 1000);
	return X676B_IO_NONE;
}

static int x676b_pe_show(struct seq_file *s, void *unused)
{
	struct x676b_fc *fc = s->private;
	int target, vbus, err;
	enum x676b_io_proto proto;

	mutex_lock(&fc->proto_lock);
	proto = fc->proto;
	target = fc->pe_target_mv;
	vbus = fc->pe_vbus_uv;
	err = fc->pe_last_error;
	mutex_unlock(&fc->proto_lock);
	x676b_update(fc);
	seq_printf(s,
		   "proto=%s target_mv=%d vbus_uv=%d last_error=%d gate=%d allow_high_power=%d\n",
		   x676b_proto_name(proto), target, vbus, err, fc->allow,
		   allow_high_power);
	return 0;
}

static ssize_t x676b_pe_write(struct file *file, const char __user *buf,
			      size_t len, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct x676b_fc *fc = s->private;
	char kbuf[16];
	unsigned int mv;
	int ret;

	if (len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	if (sscanf(kbuf, "%u", &mv) != 1)
		return -EINVAL;
	if (mv == 0)
		ret = x676b_pe_release(fc);
	else
		ret = x676b_pe_request_voltage(fc, mv);
	if (ret >= 0)
		x676b_mark_manual(fc);
	return ret < 0 ? ret : len;
}

static int x676b_pe_open(struct inode *inode, struct file *file)
{
	return single_open(file, x676b_pe_show, inode->i_private);
}

static const struct file_operations x676b_pe_fops = {
	.owner = THIS_MODULE,
	.open = x676b_pe_open,
	.read = seq_read,
	.write = x676b_pe_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/*
 * power_cut: force the RT9471 HZ (high impedance) mode.  The charger input
 * is disconnected, so the phone runs from the battery and the adapter is
 * unloaded (verified: status Discharging while VBUS stays at its last
 * voltage).  HZ is cleared by a VBUS plug-in.
 */
static int x676b_power_cut_show(struct seq_file *s, void *unused)
{
	struct x676b_fc *fc = s->private;
	u8 val = 0;
	int ret = x676b_qc_rd(fc, 0x02, &val);

	if (ret)
		return ret;
	seq_printf(s, "hz=%d\n", !!(val & BIT(5)));
	return 0;
}

static ssize_t x676b_power_cut_write(struct file *file,
				     const char __user *buf, size_t len,
				     loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct x676b_fc *fc = s->private;
	char kbuf[8];
	u8 val;
	int on, ret;

	if (!fc->adap)
		return -ENODEV;
	if (len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	if (kstrtoint(kbuf, 10, &on) || (on != 0 && on != 1))
		return -EINVAL;
	ret = x676b_qc_rd(fc, 0x02, &val);
	if (ret)
		return ret;
	val = on ? (val | BIT(5)) : (val & ~BIT(5));
	ret = x676b_qc_wr(fc, 0x02, val);
	return ret < 0 ? ret : len;
}

static int x676b_power_cut_open(struct inode *inode, struct file *file)
{
	return single_open(file, x676b_power_cut_show, inode->i_private);
}

static const struct file_operations x676b_power_cut_fops = {
	.owner = THIS_MODULE,
	.open = x676b_power_cut_open,
	.read = seq_read,
	.write = x676b_power_cut_write,
	.llseek = seq_lseek,
	.release = single_release,
};




static int x676b_dv2_set(int gpio, int val)
{
	char name[24];
	int ret;

	if (gpio != 155 && gpio != 156)
		return -EINVAL;
	snprintf(name, sizeof(name), "x676b-dv2-%d", gpio);
	ret = gpio_request(gpio, name);
	if (ret == -EPROBE_DEFER)
		ret = gpio_request(512 + gpio, name);
	if (ret)
		return ret;
	ret = gpio_direction_output(gpio_is_valid(512 + gpio) ? 512 + gpio : gpio,
				    val ? 1 : 0);
	gpio_free(gpio_is_valid(512 + gpio) ? 512 + gpio : gpio);
	return ret;
}

static int x676b_dv2_show(struct seq_file *s, void *unused)
{
	struct x676b_fc *fc = s->private;

	x676b_update(fc);
	seq_printf(s, "usage: echo \"155 1\" > dv2 (gpio 155/156, value 0/1)\n");
	seq_printf(s, "batt=%d pcb=%d tdie=%d fault=%d gate=%d\n",
		   fc->batt_temp_c, fc->pcb_temp_c, fc->tdie_temp_c,
		   fc->fault, fc->allow);
	return 0;
}

static ssize_t x676b_dv2_write(struct file *file, const char __user *buf,
			       size_t len, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct x676b_fc *fc = s->private;
	char kbuf[16];
	int gpio, val, ret;

	if (len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	if (sscanf(kbuf, "%d %d", &gpio, &val) != 2)
		return -EINVAL;
	ret = x676b_dv2_set(gpio, val);
	if (ret) {
		pr_err("x676b_fc: dv2 gpio %d val %d failed: %d\n", gpio, val, ret);
		return ret;
	}
	x676b_mark_manual(fc);
	return len;
}

static int x676b_dv2_open(struct inode *inode, struct file *file)
{
	return single_open(file, x676b_dv2_show, inode->i_private);
}

static const struct file_operations x676b_dv2_fops = {
	.owner = THIS_MODULE,
	.open = x676b_dv2_open,
	.read = seq_read,
	.write = x676b_dv2_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int x676b_qc_show(struct seq_file *s, void *unused)
{
	struct x676b_fc *fc = s->private;

	x676b_update(fc);
	seq_printf(s, "allow_high_power=%d gate=%d batt=%d pcb=%d tdie=%d\n",
		   allow_high_power, fc->allow, fc->batt_temp_c, fc->pcb_temp_c,
		   fc->tdie_temp_c);
	return 0;
}

static ssize_t x676b_qc_write(struct file *file, const char __user *buf,
			      size_t len, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct x676b_fc *fc = s->private;
	char kbuf[8];
	unsigned int mv;
	int ret;

	if (len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	if (sscanf(kbuf, "%u", &mv) != 1)
		return -EINVAL;

	if (mv == 0) {
		int ret = 0;

		if (!allow_high_power)
			return -EPERM;
		mutex_lock(&fc->proto_lock);
		if (fc->proto == X676B_IO_PE) {
			ret = -EBUSY;
		} else {
			x676b_qc_wr(fc, 0x4e, 0x00);
			x676b_qc_wr(fc, 0x4f, 0x00);
			x676b_qc_dp30(fc, false);
			fc->proto = X676B_IO_NONE;
		}
		mutex_unlock(&fc->proto_lock);
		if (ret >= 0)
			x676b_mark_manual(fc);
		return ret < 0 ? ret : len;
	}
	ret = x676b_qc_set(fc, mv);
	if (ret >= 0)
		x676b_mark_manual(fc);
	return ret < 0 ? ret : len;
}

static int x676b_qc_open(struct inode *inode, struct file *file)
{
	return single_open(file, x676b_qc_show, inode->i_private);
}

static const struct file_operations x676b_qc_fops = {
	.owner = THIS_MODULE,
	.open = x676b_qc_open,
	.read = seq_read,
	.write = x676b_qc_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int x676b_fc_probe(struct platform_device *pdev)
{
	struct x676b_fc *fc;
	const char *tz_name = NULL;
	int ret;

	fc = devm_kzalloc(&pdev->dev, sizeof(*fc), GFP_KERNEL);
	if (!fc)
		return -ENOMEM;

	fc->dev = &pdev->dev;
	mutex_init(&fc->lock);
	mutex_init(&fc->proto_lock);
	mutex_init(&fc->cc_lock);
	fc->pe_vbus_uv = -1;
	fc->ntc_sim_raw = X676B_NTC_SIM_OFF;
	platform_set_drvdata(pdev, fc);

	fc->batt_temp_chan = devm_iio_channel_get(&pdev->dev, "batt_temp");
	if (IS_ERR(fc->batt_temp_chan))
		return dev_err_probe(&pdev->dev, PTR_ERR(fc->batt_temp_chan),
				     "batt_temp IIO channel missing\n");

	if (of_property_read_string(pdev->dev.of_node, "thermal-zone",
				    &tz_name))
		tz_name = pcb_zone ? pcb_zone : "ap_ntc";
	if (tz_name) {
		fc->pcb_tz_name = devm_kstrdup(&pdev->dev, tz_name, GFP_KERNEL);
		if (!fc->pcb_tz_name)
			return -ENOMEM;
		fc->pcb_tz = thermal_zone_get_zone_by_name(fc->pcb_tz_name);
		if (IS_ERR(fc->pcb_tz)) {
			ret = PTR_ERR(fc->pcb_tz);
			fc->pcb_tz = NULL;
			dev_warn(&pdev->dev, "thermal zone '%s': %d\n",
				 fc->pcb_tz_name, ret);
		}
	}

	fc->qc_dp = devm_gpiod_get_optional(&pdev->dev, "qc-dp",
					    GPIOD_OUT_LOW);
	if (IS_ERR(fc->qc_dp)) {
		dev_warn(&pdev->dev, "qc-dp gpio: %ld\n",
			 PTR_ERR(fc->qc_dp));
		fc->qc_dp = NULL;
	}

	fc->adap = i2c_get_adapter(5);
	if (!fc->adap)
		dev_warn(&pdev->dev, "i2c-5 not found, QC disabled\n");

	fc->debugfs = debugfs_create_dir("x676b_fc", NULL);
	if (!IS_ERR_OR_NULL(fc->debugfs)) {
		debugfs_create_file("safety", 0444, fc->debugfs, fc,
				    &x676b_safety_fops);
		debugfs_create_file("batt_temp_sim", 0600, fc->debugfs, fc,
				    &x676b_batt_temp_sim_fops);
		fc->qc_dbg = debugfs_create_file("qc", 0644, fc->debugfs, fc,
						 &x676b_qc_fops);
		debugfs_create_file("qc_raw", 0600, fc->debugfs, fc,
				    &x676b_qc_raw_fops);
		debugfs_create_file("pe_voltage", 0644, fc->debugfs, fc,
				    &x676b_pe_fops);
		debugfs_create_file("qc_dp", 0600, fc->debugfs, fc,
				    &x676b_qc_dp_fops);
		debugfs_create_file("power_cut", 0600, fc->debugfs, fc,
				    &x676b_power_cut_fops);
		debugfs_create_file("dv2", 0644, fc->debugfs, fc,
				    &x676b_dv2_fops);
		debugfs_create_file("qc_regs", 0644, fc->debugfs, fc,
				    &x676b_qc_regs_fops);
		debugfs_create_file("capacity", 0444, fc->debugfs, fc,
				    &x676b_capacity_fops);
		debugfs_create_file("cc_base", 0600, fc->debugfs, fc,
				    &x676b_cc_base_fops);
		debugfs_create_file("policy", 0444, fc->debugfs, fc,
				    &x676b_policy_fops);
	}

	{
		struct power_supply_config cfg = {
			.drv_data = fc,
			.fwnode = dev_fwnode(&pdev->dev),
		};

		fc->batt_psy = devm_power_supply_register(&pdev->dev,
							  &x676b_batt_desc, &cfg);
		if (!IS_ERR(fc->batt_psy)) {
			power_supply_get_battery_info(fc->batt_psy,
						      &fc->batt_info);
			if (fc->batt_info &&
			    (s32)fc->batt_info->charge_full_design_uah > 0)
				dev_info(&pdev->dev,
					 "battery design %d uAh\n",
					 fc->batt_info->charge_full_design_uah);
			INIT_DELAYED_WORK(&fc->cc_work, x676b_cc_work);
			schedule_delayed_work(&fc->cc_work,
					      msecs_to_jiffies(5000));
			INIT_DELAYED_WORK(&fc->policy_work,
					  x676b_policy_work);
			schedule_delayed_work(&fc->policy_work,
					      msecs_to_jiffies(5000));
			WRITE_ONCE(x676b_fc_instance, fc);
		}
	}

	dev_info(&pdev->dev,
		 "safety gates ready (high power disabled by default)\n");
	return 0;
}

static void x676b_fc_remove(struct platform_device *pdev)
{
	struct x676b_fc *fc = platform_get_drvdata(pdev);

	WRITE_ONCE(x676b_fc_instance, NULL);
	cancel_delayed_work_sync(&fc->policy_work);
	cancel_delayed_work_sync(&fc->cc_work);
	/* Module unload must leave the charger at 5 V / safe current. */
	x676b_hv_drop(fc, "module unload");
	fc->manual_override = false;
	fc->policy_hv_done = false;
	fc->policy_hv_proto = X676B_IO_NONE;
	x676b_policy_apply_limits(fc, X676B_SAFE_ICHG_UA,
				  X676B_5V_AICR_UA, X676B_5V_MIVR_UV);
	debugfs_remove_recursive(fc->debugfs);
	if (fc->adap)
		i2c_put_adapter(fc->adap);
}

static const struct of_device_id x676b_fc_of_match[] = {
	{ .compatible = "x676b,fastcharge-safety" },
	{ }
};
MODULE_DEVICE_TABLE(of, x676b_fc_of_match);

static struct platform_driver x676b_fc_driver = {
	.driver = {
		.name = "x676b-fc-safety",
		.of_match_table = x676b_fc_of_match,
	},
	.probe = x676b_fc_probe,
	.remove = x676b_fc_remove,
};
module_platform_driver(x676b_fc_driver);

MODULE_AUTHOR("X676B mainline project");
MODULE_DESCRIPTION("X676B fast-charge safety supervisor (gates only)");
MODULE_IMPORT_NS("IIO_CONSUMER");
MODULE_LICENSE("GPL");
