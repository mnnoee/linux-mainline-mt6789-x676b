// SPDX-License-Identifier: GPL-2.0-only
/*
 * Standalone wrapper module for the ported MediaTek mtk_battery_algo.c
 * on Infinix X676B (MT6789).
 *
 * Bridges the 13 GAUGE_PROP_* callbacks onto existing mainline power
 * supplies (mt6358_battery, x676b_fgadc, x676b-battery, rt9471-5-0053)
 * and loads the stock OCV profiles from x676b_battery_profile.h.
 *
 * Never writes to charger registers; safe to load alongside the existing
 * mt6358_battery driver for side-by-side comparison.
 */

#include <linux/alarmtimer.h>
#include <linux/debugfs.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include "x676b_battery_algo.h"
#include "x676b_battery_profile.h"
#include "x676b_battery_api.h"

static int profile_select;
module_param(profile_select, int, 0444);
MODULE_PARM_DESC(profile_select, "Stock battery profile: 0 or 2 (default 0)");

static unsigned int poll_interval_sec = 10;
module_param(poll_interval_sec, uint, 0644);
MODULE_PARM_DESC(poll_interval_sec, "Algorithm update interval in seconds (default 10)");

static bool persist_con0 = true;
module_param(persist_con0, bool, 0644);
MODULE_PARM_DESC(persist_con0, "Persist CON0_SOC in MT6358 RG_SYSTEM_INFO_CON0 (0x0d9a)");

static bool expose_psy;
module_param(expose_psy, bool, 0444);
MODULE_PARM_DESC(expose_psy,
		 "Register the legacy x676b_battery_algo type=Battery power supply (default: no)");

/* From vendor mt6358-gauge.c */
#define MT6358_RG_SYSTEM_INFO_CON0	0x0d9a
#define MT6358_CON0_SOC_SHIFT		9
#define MT6358_CON0_SOC_MASK		(0x007f << MT6358_CON0_SOC_SHIFT)

enum x676b_param_id {
	X676B_PARAM_AGING,
	X676B_PARAM_QMAX,
	X676B_PARAM_CYCLES,
	X676B_PARAM_PSEUDO100,
	X676B_PARAM_MAX,
};

struct x676b_algo_ctx;

struct x676b_param {
	struct x676b_algo_ctx *ctx;
	enum x676b_param_id id;
};

struct x676b_algo_ctx {
	struct mtk_battery gm;
	struct mtk_gauge gauge;
	struct power_supply *psy;
	struct delayed_work work;
	struct dentry *dbg;
	struct mutex lock;
	struct regmap *pmic_regmap;
	struct nvmem_cell *soc_cell;
	struct x676b_param params[X676B_PARAM_MAX];

	int con0_soc;
	int rtc_ui_soc;
	unsigned int algo_runs;
	int shutdown_cond;
	int vbat_ht_thr;
	int vbat_lt_thr;
	int vbat_ht_en;
	int vbat_lt_en;

	/* Aging / calibration state (persisted by userspace). */
	int aging_factor;
	int qmax_t_aging;
	int pseudo100;
	u32 cycle_count;
	int accum_discharge_01mah;
	int prev_car;
	bool car_valid;
	int min_ui_soc;
	int max_ui_soc;
	int car_at_min;
};

static struct x676b_algo_ctx *g_ctx;

#define X676B_AGING_MIN	5000
#define X676B_AGING_MAX	10000
#define X676B_QMAX_MIN	25000
#define X676B_QMAX_MAX	60000
#define X676B_PSEUDO100_MIN	5000
#define X676B_PSEUDO100_MAX	10000

static void x676b_apply_pseudo100(struct x676b_algo_ctx *ctx, int val)
{
	int t;

	ctx->pseudo100 = val;
	for (t = 0; t < X676B_PROFILE_TEMPS; t++)
		ctx->gm.fg_table_cust_data.fg_profile[t].pseudo100 = val;
}

static int x676b_param_show(struct seq_file *s, void *unused)
{
	struct x676b_param *p = s->private;
	struct x676b_algo_ctx *ctx = p->ctx;

	mutex_lock(&ctx->lock);
	switch (p->id) {
	case X676B_PARAM_AGING:
		seq_printf(s, "%d\n", ctx->aging_factor);
		break;
	case X676B_PARAM_QMAX:
		seq_printf(s, "%d\n", ctx->qmax_t_aging);
		break;
	case X676B_PARAM_CYCLES:
		seq_printf(s, "%u\n", ctx->cycle_count);
		break;
	case X676B_PARAM_PSEUDO100:
		seq_printf(s, "%d\n", ctx->pseudo100);
		break;
	default:
		break;
	}
	mutex_unlock(&ctx->lock);
	return 0;
}

static ssize_t x676b_param_write(struct file *file, const char __user *ubuf,
				 size_t len, loff_t *ppos)
{
	struct seq_file *sf = file->private_data;
	struct x676b_param *p = sf->private;
	struct x676b_algo_ctx *ctx = p->ctx;
	char buf[32];
	int val, ret = 0;

	if (len == 0 || len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	ret = kstrtoint(strim(buf), 0, &val);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	switch (p->id) {
	case X676B_PARAM_AGING:
		if (val < X676B_AGING_MIN || val > X676B_AGING_MAX)
			ret = -EINVAL;
		else {
			ctx->aging_factor = val;
			ctx->gm.algo.aging_factor = val;
		}
		break;
	case X676B_PARAM_QMAX:
		if (val < X676B_QMAX_MIN || val > X676B_QMAX_MAX)
			ret = -EINVAL;
		else
			ctx->qmax_t_aging = val;
		break;
	case X676B_PARAM_CYCLES:
		if (val < 0)
			ret = -EINVAL;
		else
			ctx->cycle_count = val;
		break;
	case X676B_PARAM_PSEUDO100:
		if (val < X676B_PSEUDO100_MIN || val > X676B_PSEUDO100_MAX)
			ret = -EINVAL;
		else
			x676b_apply_pseudo100(ctx, val);
		break;
	default:
		ret = -EINVAL;
		break;
	}
	mutex_unlock(&ctx->lock);

	return ret ? ret : len;
}

static int x676b_param_open(struct inode *inode, struct file *file)
{
	return single_open(file, x676b_param_show, inode->i_private);
}

static const struct file_operations x676b_param_fops = {
	.owner		= THIS_MODULE,
	.open		= x676b_param_open,
	.read		= seq_read,
	.write		= x676b_param_write,
	.llseek		= seq_lseek,
	.release	= single_release,
};

static int read_psy_prop(const char *name, enum power_supply_property psp, int *out)
{
	struct power_supply *psy;
	union power_supply_propval val = {};
	int ret;

	psy = power_supply_get_by_name(name);
	if (!psy)
		return -ENODEV;
	ret = power_supply_get_property(psy, psp, &val);
	power_supply_put(psy);
	if (!ret)
		*out = val.intval;
	return ret;
}

static int x676b_last_vbat_mv;

static int read_vbat_mv_once(void)
{
	int uv;

	if (!mt6358_battery_read_voltage_uv(&uv) &&
	    uv > 2500000 && uv < 5000000)
		return uv / 1000;
	if (!x676b_fc_get_voltage_uv(&uv) &&
	    uv > 2500000 && uv < 5000000)
		return uv / 1000;
	return 0;
}

static int read_vbat_mv(void)
{
	int mv = read_vbat_mv_once();

	if (mv)
		x676b_last_vbat_mv = mv;
	return x676b_last_vbat_mv;
}

static int read_temp_c(void)
{
	int temp;

	if (!x676b_fc_get_temp_c(&temp))
		return temp;
	return 25;
}

static int read_car_01mah(void)
{
	s64 uah;

	if (!x676b_fgadc_read_counter_uah(&uah))
		return (int)div_s64(uah, 100); /* uAh -> 0.1 mAh */
	return 0;
}

static int read_current_ua(void)
{
	int ua;

	if (!x676b_fgadc_read_current_ua(&ua))
		return ua;
	return 0;
}

static u32 x676b_ocv_q(const struct x676b_profile_point *tbl, int mv)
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

static int x676b_ocv_capacity(int mv, int temp)
{
	const struct x676b_profile_point (*prof)[X676B_PROFILE_POINTS];
	u32 q, full;
	int i;

	prof = (profile_select == 2) ? battery2_profile : battery0_profile;
	if (temp >= x676b_profile_temp[0]) {
		q = x676b_ocv_q(prof[0], mv);
		full = x676b_ocv_q(prof[0], 0);
	} else if (temp <= x676b_profile_temp[X676B_PROFILE_TEMPS - 1]) {
		q = x676b_ocv_q(prof[X676B_PROFILE_TEMPS - 1], mv);
		full = x676b_ocv_q(prof[X676B_PROFILE_TEMPS - 1], 0);
	} else {
		q = 0;
		full = 0;
		for (i = 1; i < X676B_PROFILE_TEMPS; i++) {
			if (temp >= x676b_profile_temp[i]) {
				int t_hi = x676b_profile_temp[i - 1];
				int t_lo = x676b_profile_temp[i];
				u32 q_hi = x676b_ocv_q(prof[i - 1], mv);
				u32 q_lo = x676b_ocv_q(prof[i], mv);
				u32 f_hi = x676b_ocv_q(prof[i - 1], 0);
				u32 f_lo = x676b_ocv_q(prof[i], 0);

				q = q_lo + DIV_ROUND_CLOSEST(
					(u32)(temp - t_lo) * (q_hi - q_lo),
					t_hi - t_lo);
				full = f_lo + DIV_ROUND_CLOSEST(
					(u32)(temp - t_lo) * (f_hi - f_lo),
					t_hi - t_lo);
				break;
			}
		}
	}
	if (!full)
		return 0;
	return clamp_t(int, 100 - DIV_ROUND_CLOSEST(q * 100, full), 0, 100);
}

static int read_charger_status(void)
{
	int st = POWER_SUPPLY_STATUS_UNKNOWN;

	if (!read_psy_prop("rt9471-5-0053", POWER_SUPPLY_PROP_STATUS, &st))
		return st;
	return POWER_SUPPLY_STATUS_UNKNOWN;
}

/* --- Adapter callbacks required by x676b_battery_algo_core.c --- */

int gauge_get_property(enum gauge_property gp, int *val)
{
	if (!val)
		return -EINVAL;

	switch (gp) {
	case GAUGE_PROP_BATTERY_EXIST:
		*val = 1;
		return 0;
	case GAUGE_PROP_BATTERY_VOLTAGE:
	case GAUGE_PROP_PTIM_BATTERY_VOLTAGE:
		*val = read_vbat_mv();
		return 0;
	case GAUGE_PROP_COULOMB:
		*val = read_car_01mah();
		return 0;
	case GAUGE_PROP_PTIM_RESIST:
		*val = 800; /* 80 mOhm default (0.1 mOhm units) */
		return 0;
	case GAUGE_PROP_CON0_SOC: {
		int reg_soc = -1;
		int bat_cap = 0;

		if (g_ctx && persist_con0 && g_ctx->pmic_regmap) {
			unsigned int reg = 0;

			if (!regmap_read(g_ctx->pmic_regmap,
					 MT6358_RG_SYSTEM_INFO_CON0, &reg))
				reg_soc = (reg & MT6358_CON0_SOC_MASK) >>
					  MT6358_CON0_SOC_SHIFT;
		}

		/*
		 * The register survives reboots and may hold a stale value
		 * (e.g. from an earlier session or from the stock OS).  Trust
		 * it only when it agrees with the OCV-based battery capacity;
		 * otherwise return 0 so fgr_dod_init() initialises from OCV.
		 */
		if (reg_soc >= 0) {
			int diff;

			bat_cap = x676b_ocv_capacity(read_vbat_mv(),
						    read_temp_c());
			diff = reg_soc - bat_cap;
			if (diff < 0)
				diff = -diff;
			if (diff <= 12) {
				*val = reg_soc;
				g_ctx->con0_soc = reg_soc;
				return 0;
			}
			pr_info("x676b_battery_algo: ignoring stale CON0_SOC %d (OCV %d%%)\n",
				reg_soc, bat_cap);
		}

		*val = 0;
		return 0;
	}
	case GAUGE_PROP_RTC_UI_SOC:
		if (g_ctx && g_ctx->soc_cell) {
			size_t len = 0;
			u8 *buf = nvmem_cell_read(g_ctx->soc_cell, &len);

			if (!IS_ERR(buf) && len >= 1) {
				*val = buf[0] & 0x7f;
				g_ctx->rtc_ui_soc = *val;
				kfree(buf);
				return 0;
			}
			if (!IS_ERR(buf))
				kfree(buf);
		}
		*val = g_ctx ? g_ctx->rtc_ui_soc : 50;
		return 0;
	case GAUGE_PROP_IS_NVRAM_FAIL_MODE:
		*val = 1; /* No NVRAM daemon in mainline */
		return 0;
	case GAUGE_PROP_VBAT_HT_INTR_THRESHOLD:
		*val = g_ctx ? g_ctx->vbat_ht_thr : 4400;
		return 0;
	case GAUGE_PROP_VBAT_LT_INTR_THRESHOLD:
		*val = g_ctx ? g_ctx->vbat_lt_thr : 3400;
		return 0;
	case GAUGE_PROP_EN_HIGH_VBAT_INTERRUPT:
		*val = g_ctx ? g_ctx->vbat_ht_en : 0;
		return 0;
	case GAUGE_PROP_EN_LOW_VBAT_INTERRUPT:
		*val = g_ctx ? g_ctx->vbat_lt_en : 0;
		return 0;
	case GAUGE_PROP_CURRENT:
		*val = read_current_ua();
		return 0;
	case GAUGE_PROP_HW_INFO:
	default:
		*val = 0;
		return 0;
	}
}

int gauge_get_int_property(enum gauge_property gp)
{
	int val = 0;

	gauge_get_property(gp, &val);
	return val;
}

int gauge_set_property(enum gauge_property gp, int val)
{
	if (!g_ctx)
		return 0;

	switch (gp) {
	case GAUGE_PROP_CON0_SOC:
		g_ctx->con0_soc = val;
		if (persist_con0 && g_ctx->pmic_regmap) {
			unsigned int pct = clamp_t(int, val / 100, 0, 100);

			regmap_update_bits(g_ctx->pmic_regmap,
					   MT6358_RG_SYSTEM_INFO_CON0,
					   MT6358_CON0_SOC_MASK,
					   pct << MT6358_CON0_SOC_SHIFT);
		}
		break;
	case GAUGE_PROP_RTC_UI_SOC:
		g_ctx->rtc_ui_soc = val;
		if (g_ctx->soc_cell) {
			u8 raw = clamp_t(int, val, 0, 100) & 0x7f;

			nvmem_cell_write(g_ctx->soc_cell, &raw, 1);
		}
		break;
	case GAUGE_PROP_VBAT_HT_INTR_THRESHOLD:
		g_ctx->vbat_ht_thr = val;
		break;
	case GAUGE_PROP_VBAT_LT_INTR_THRESHOLD:
		g_ctx->vbat_lt_thr = val;
		break;
	case GAUGE_PROP_EN_HIGH_VBAT_INTERRUPT:
		g_ctx->vbat_ht_en = val;
		break;
	case GAUGE_PROP_EN_LOW_VBAT_INTERRUPT:
		g_ctx->vbat_lt_en = val;
		break;
	default:
		break;
	}
	return 0;
}

int battery_set_property(enum battery_property bp, int val)
{
	if (!g_ctx)
		return 0;

	if (bp == BAT_PROP_UISOC)
		g_ctx->gm.ui_soc = val;
	return 0;
}

int force_get_tbat(struct mtk_battery *gm, bool update)
{
	return read_temp_c();
}

int get_shutdown_cond(struct mtk_battery *gm)
{
	return g_ctx ? g_ctx->shutdown_cond : 0;
}

int set_shutdown_cond(struct mtk_battery *gm, int val)
{
	if (g_ctx)
		g_ctx->shutdown_cond = val;
	return 0;
}

/* --- Profile & custom data initialization --- */

static void x676b_algo_load_profiles(struct mtk_battery *gm)
{
	const struct x676b_profile_point (*prof)[X676B_PROFILE_POINTS];
	int t, i;

	prof = (profile_select == 2) ? battery2_profile : battery0_profile;
	gm->fg_table_cust_data.active_table_number = X676B_PROFILE_TEMPS;
	/* stock mtk_battery_table.h: TEMPERATURE_TB0=255, TB1=254 */
	gm->fg_table_cust_data.temperature_tb0 = 255;
	gm->fg_table_cust_data.temperature_tb1 = 254;
	gm->fg_table_cust_data.fg_profile_temperature_0_size = X676B_PROFILE_POINTS;
	gm->fg_table_cust_data.fg_profile_temperature_1_size = X676B_PROFILE_POINTS;

	for (t = 0; t < X676B_PROFILE_TEMPS; t++) {
		static const int stock_pseudo1[X676B_PROFILE_TEMPS] = {
			5, 9, 13, 17, 21,
		};
		struct fuel_gauge_table *tbl = &gm->fg_table_cust_data.fg_profile[t];
		int max_q = prof[t][X676B_PROFILE_POINTS - 1].q;

		tbl->temperature = x676b_profile_temp[t];
		/* q_max is in 1 mAh in the vendor tables; profile mah is 0.1 mAh */
		tbl->q_max = max_q ? max_q / 10 : 5000;
		tbl->q_max_h_current = tbl->q_max;
		tbl->pseudo1 = stock_pseudo1[t] * 100;
		tbl->pseudo100 = 10000;
		tbl->pmic_min_vol = 33500;
		tbl->pon_iboot = 2000;
		tbl->qmax_sys_vol = 33500;
		tbl->shutdown_hl_zcv = 34000;
		tbl->size = X676B_PROFILE_POINTS;

		for (i = 0; i < X676B_PROFILE_POINTS; i++) {
			tbl->fg_profile[i].mah = prof[t][i].q;
			tbl->fg_profile[i].voltage = prof[t][i].v * 10;
			tbl->fg_profile[i].resistance = prof[t][i].r;
			tbl->fg_profile[i].percentage = max_q ?
				(prof[t][i].q * 10000 / max_q) : 0;
		}
	}

	/* stock mtk_battery_table.h: Q_MAX_L_CURRENT=0, Q_MAX_H_CURRENT=10000 */
	gm->fg_cust_data.q_max_L_current = 0;
	gm->fg_cust_data.q_max_H_current = 10000;
	gm->fg_cust_data.q_max_sys_voltage = 33500;
	gm->fg_cust_data.q_max_sys_vol = 33500;
	gm->fg_cust_data.pmic_min_vol = 33500;
	gm->fg_cust_data.poweron_system_iboot = 2000;
	gm->fg_cust_data.car_tune_value = 1000;
	gm->fg_cust_data.r_fg_value = 50;
	gm->fg_cust_data.pseudo1_en = 1;
	gm->fg_cust_data.pseudo100_en = 1;
	gm->fg_cust_data.d0_sel = 0;
	gm->fg_cust_data.qmax_sel = 1;	/* stock QMAX_SEL */
	gm->fg_cust_data.aging_sel = 0;
	gm->fg_cust_data.discharge_tracking_time = 60;
	gm->fg_cust_data.uisoc_update_type = 0;
	gm->fg_cust_data.keep_100_percent = 1;
	gm->fg_cust_data.embedded_sel = 1;
	gm->fg_cust_data.nvram_fail_mode = 1;
	gm->fg_cust_data.r_bat_table_temp = 25;
}

static void x676b_algo_alarm_cb(struct alarm *alarm, ktime_t now)
{
}

static void x676b_algo_update_aging(struct x676b_algo_ctx *ctx, int car)
{
	int ui = ctx->gm.algo.ui_soc;
	int linear;
	int temp = ctx->gm.bs_data.bat_batt_temp;

	if (ctx->car_valid) {
		int delta = ctx->prev_car - car;

		/*
		 * Positive delta means the battery discharged (CAR counts
		 * down).  Ignore implausibly large steps (counter reset,
		 * charger plug event, driver reload).
		 */
		if (delta > 0 && delta < 5000 && ctx->qmax_t_aging > 0) {
			ctx->accum_discharge_01mah += delta;
			while (ctx->accum_discharge_01mah >= ctx->qmax_t_aging) {
				ctx->accum_discharge_01mah -= ctx->qmax_t_aging;
				ctx->cycle_count++;
			}
		}
	}
	ctx->prev_car = car;
	ctx->car_valid = true;

	/* Conservative linear degradation until a full cycle is measured. */
	linear = 10000 - (int)(ctx->cycle_count * 2);
	if (linear < 8000)
		linear = 8000;
	if (linear < ctx->aging_factor)
		ctx->aging_factor = linear;

	if (ui < ctx->min_ui_soc) {
		ctx->min_ui_soc = ui;
		ctx->car_at_min = car;
	}
	if (ui > ctx->max_ui_soc)
		ctx->max_ui_soc = ui;

	/* A deep discharge followed by a full charge gives a Qmax sample. */
	if (ctx->min_ui_soc <= 1500 && ui >= 9900) {
		int dsoc = ui - ctx->min_ui_soc;
		int dcar = car - ctx->car_at_min;

		if (dcar < 0)
			dcar = -dcar;
		if (dsoc >= 5000 && dcar > 0 && temp >= 15 && temp <= 35) {
			int measured_qmax = (int)div_s64((s64)dcar * 10000, dsoc);

			if (measured_qmax >= X676B_QMAX_MIN &&
			    measured_qmax <= X676B_QMAX_MAX &&
			    ctx->qmax_t_aging > 0) {
				int measured_aging = (int)div_s64(
					(s64)measured_qmax * 10000,
					ctx->qmax_t_aging);
				int ema;

				measured_aging = clamp_t(int, measured_aging,
							 X676B_AGING_MIN,
							 X676B_AGING_MAX);
				ema = (ctx->aging_factor * 3 + measured_aging) / 4;
				if (ema < ctx->aging_factor)
					ctx->aging_factor = ema;
			}
		}
		ctx->min_ui_soc = ui;
		ctx->max_ui_soc = ui;
		ctx->car_at_min = car;
	}

	ctx->gm.algo.aging_factor = ctx->aging_factor;
}

/* Provider callback consumed by x676b_fc (single x676b-battery ABI). */
static int x676b_algo_battery_info(void *priv, u32 design_uah,
				   struct x676b_battery_algo_info *info)
{
	struct x676b_algo_ctx *ctx = priv;
	int aging;

	if (!ctx || !info || !design_uah)
		return -EINVAL;

	mutex_lock(&ctx->lock);
	aging = clamp_t(int, ctx->aging_factor,
			X676B_AGING_MIN, X676B_AGING_MAX);
	info->cycle_count = ctx->cycle_count;
	mutex_unlock(&ctx->lock);

	info->charge_full_uah =
		(u32)div_u64((u64)design_uah * aging, 10000);
	if (info->charge_full_uah < design_uah / 2)
		info->charge_full_uah = design_uah / 2;
	else if (info->charge_full_uah > design_uah)
		info->charge_full_uah = design_uah;
	return 0;
}

static const struct x676b_battery_algo_ops x676b_algo_provider_ops = {
	.get_info = x676b_algo_battery_info,
};

static void x676b_algo_work_fn(struct work_struct *work)
{
	struct x676b_algo_ctx *ctx = container_of(work, struct x676b_algo_ctx, work.work);

	mutex_lock(&ctx->lock);
	ctx->gm.bs_data.bat_status = read_charger_status();
	ctx->gm.bs_data.bat_batt_vol = read_vbat_mv();
	ctx->gm.bs_data.bat_batt_temp = read_temp_c();
	do_fg_algo(&ctx->gm, FG_INTR_FG_TIME);
	x676b_algo_update_aging(ctx, read_car_01mah());
	ctx->algo_runs++;
	mutex_unlock(&ctx->lock);

	schedule_delayed_work(&ctx->work,
			      msecs_to_jiffies(max(poll_interval_sec, 1U) * 1000));
}

/* --- power_supply interface --- */

static int x676b_algo_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct x676b_algo_ctx *ctx = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = read_charger_status();
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = read_vbat_mv() * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = read_current_ua();
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = read_car_01mah() * 100;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = read_temp_c() * 10;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		mutex_lock(&ctx->lock);
		val->intval = clamp_t(int, (ctx->gm.algo.ui_soc + 50) / 100, 0, 100);
		mutex_unlock(&ctx->lock);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const enum power_supply_property x676b_algo_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CAPACITY,
};

static const struct power_supply_desc x676b_algo_desc = {
	.name		= "x676b_battery_algo",
	.type		= POWER_SUPPLY_TYPE_BATTERY,
	.properties	= x676b_algo_props,
	.num_properties	= ARRAY_SIZE(x676b_algo_props),
	.get_property	= x676b_algo_get_property,
};

static int x676b_algo_dbg_show(struct seq_file *s, void *unused)
{
	struct x676b_algo_ctx *ctx = s->private;
	struct mtk_battery_algo *a = &ctx->gm.algo;

	mutex_lock(&ctx->lock);
	seq_printf(s, "profile:       %d\n", profile_select);
	seq_printf(s, "vbat_mv:       %d\n", read_vbat_mv());
	seq_printf(s, "temp_c:        %d\n", read_temp_c());
	seq_printf(s, "car_01mah:     %d\n", a->car);
	seq_printf(s, "soc:           %d\n", a->soc);
	seq_printf(s, "ui_soc:        %d\n", a->ui_soc);
	seq_printf(s, "fg_c_soc:      %d\n", a->fg_c_soc);
	seq_printf(s, "fg_c_d0_soc:   %d\n", a->fg_c_d0_soc);
	seq_printf(s, "fg_c_d0_ocv:   %d\n", a->fg_c_d0_ocv);
	seq_printf(s, "vboot:         %d\n", a->vboot);
	seq_printf(s, "qmax_t_0ma:    %d\n", a->qmax_t_0ma);
	seq_printf(s, "rbat:          %d\n", a->fg_resistance_bat);
	seq_printf(s, "con0_soc:      %d\n", ctx->con0_soc);
	seq_printf(s, "rtc_ui_soc:    %d\n", ctx->rtc_ui_soc);
	seq_printf(s, "con0_hw:       %d\n", (persist_con0 && ctx->pmic_regmap) ? 1 : 0);
	seq_printf(s, "rtc_nvmem:     %d\n", ctx->soc_cell ? 1 : 0);
	seq_printf(s, "algo_runs:     %u\n", ctx->algo_runs);
	seq_printf(s, "aging_factor:  %d\n", ctx->aging_factor);
	seq_printf(s, "qmax_aging:    %d\n", ctx->qmax_t_aging);
	seq_printf(s, "cycle_count:   %u\n", ctx->cycle_count);
	seq_printf(s, "accum_dischg:  %d\n", ctx->accum_discharge_01mah);
	seq_printf(s, "pseudo100:     %d\n", ctx->pseudo100);
	mutex_unlock(&ctx->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(x676b_algo_dbg);

static struct regmap *x676b_algo_find_pmic_regmap(void)
{
	return mt6358_battery_get_regmap();
}

static struct nvmem_cell *x676b_algo_find_soc_cell(void)
{
	struct device *dev = mt6358_battery_get_device();
	struct device *d;
	struct nvmem_cell *cell = NULL;

	for (d = dev; d; d = d->parent) {
		cell = nvmem_cell_get(d, "state-of-charge");
		if (!IS_ERR(cell))
			break;
		cell = NULL;
	}
	return cell;
}

static int __init x676b_battery_algo_init(void)
{
	struct power_supply_config cfg = {};
	struct x676b_algo_ctx *ctx;
	int i, ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	mutex_init(&ctx->lock);
	ctx->gm.gauge = &ctx->gauge;
	ctx->gauge.psy = NULL;
	ctx->pmic_regmap = x676b_algo_find_pmic_regmap();
	ctx->soc_cell = x676b_algo_find_soc_cell();
	ctx->vbat_ht_thr = 4400;
	ctx->vbat_lt_thr = 3400;
	ctx->rtc_ui_soc = ctx->soc_cell ? 50 : 0;
	ctx->aging_factor = 10000;
	ctx->pseudo100 = 10000;
	ctx->min_ui_soc = 10000;
	ctx->max_ui_soc = 0;

	/*
	 * The OCV anchor must not be initialised from a synthetic fallback
	 * voltage: if NAG/HL7138 is not ready yet at early boot, a bogus
	 * value gets persisted into CON0_SOC/RTC_UI_SOC and locks the
	 * reported capacity for the whole session.  Wait for real VBAT.
	 */
	for (i = 0; i < 40 && !read_vbat_mv(); i++)
		msleep(50);
	if (!read_vbat_mv()) {
		pr_err("x676b_battery_algo: no valid VBAT reading, refusing to initialise\n");
		if (ctx->soc_cell)
			nvmem_cell_put(ctx->soc_cell);
		kfree(ctx);
		return -EAGAIN;
	}
	if (!ctx->pmic_regmap)
		ctx->pmic_regmap = x676b_algo_find_pmic_regmap();
	if (!ctx->soc_cell) {
		ctx->soc_cell = x676b_algo_find_soc_cell();
		if (ctx->soc_cell)
			ctx->rtc_ui_soc = 50;
	}

	alarm_init(&ctx->gm.tracking_timer, ALARM_BOOTTIME, x676b_algo_alarm_cb);
	x676b_algo_load_profiles(&ctx->gm);

	g_ctx = ctx;

	ctx->gm.bs_data.bat_status = read_charger_status();
	ctx->gm.bs_data.bat_batt_vol = read_vbat_mv();
	ctx->gm.bs_data.bat_batt_temp = read_temp_c();

	battery_algo_init(&ctx->gm);

	/*
	 * battery_algo_init() only builds the TB1 table.  The vendor stack
	 * also builds TB0, which is where qmax_t_0ma is populated; do it
	 * here so the debugfs view and the Qmax-based paths are complete.
	 */
	fgr_construct_table_by_temp(&ctx->gm, true,
				    ctx->gm.fg_table_cust_data.temperature_tb0);
	fgr_construct_vboot(&ctx->gm,
			    ctx->gm.fg_table_cust_data.temperature_tb0);

	ctx->qmax_t_aging = ctx->gm.algo.qmax_t_0ma > 0 ?
			    ctx->gm.algo.qmax_t_0ma : 50000;
	ctx->gm.algo.aging_factor = ctx->aging_factor;

	if (expose_psy) {
		cfg.drv_data = ctx;
		ctx->psy = power_supply_register(NULL, &x676b_algo_desc, &cfg);
		if (IS_ERR(ctx->psy)) {
			int err = PTR_ERR(ctx->psy);

			if (ctx->soc_cell)
				nvmem_cell_put(ctx->soc_cell);
			g_ctx = NULL;
			kfree(ctx);
			return err;
		}
	} else {
		ctx->psy = NULL;
	}

	ctx->dbg = debugfs_create_dir("x676b_battery_algo", NULL);
	if (ctx->dbg) {
		static const char * const names[X676B_PARAM_MAX] = {
			"aging_factor", "qmax_aging", "cycle_count", "pseudo100",
		};
		int i;

		debugfs_create_file("status", 0444, ctx->dbg, ctx,
				    &x676b_algo_dbg_fops);
		for (i = 0; i < X676B_PARAM_MAX; i++) {
			ctx->params[i].ctx = ctx;
			ctx->params[i].id = i;
			debugfs_create_file(names[i], 0644, ctx->dbg,
					    &ctx->params[i], &x676b_param_fops);
		}
	}

	ret = x676b_fc_register_algo_ops(&x676b_algo_provider_ops, ctx);
	if (ret)
		pr_warn("x676b_battery_algo: provider registration failed: %d (using fallback)\n",
			ret);

	INIT_DELAYED_WORK(&ctx->work, x676b_algo_work_fn);
	schedule_delayed_work(&ctx->work,
			      msecs_to_jiffies(max(poll_interval_sec, 1U) * 1000));

	pr_info("x676b_battery_algo: loaded (profile=%d, poll=%us, legacy psy %s)\n",
		profile_select, poll_interval_sec,
		expose_psy ? "registered" : "hidden");
	return 0;
}

static void __exit x676b_battery_algo_exit(void)
{
	struct x676b_algo_ctx *ctx = g_ctx;

	if (!ctx)
		return;

	cancel_delayed_work_sync(&ctx->work);
	x676b_fc_unregister_algo_ops(&x676b_algo_provider_ops, ctx);
	alarm_cancel(&ctx->gm.tracking_timer);
	debugfs_remove_recursive(ctx->dbg);
	if (ctx->psy)
		power_supply_unregister(ctx->psy);
	if (ctx->soc_cell)
		nvmem_cell_put(ctx->soc_cell);
	g_ctx = NULL;
	kfree(ctx);
}

module_init(x676b_battery_algo_init);
module_exit(x676b_battery_algo_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Infinix X676B wrapper for MediaTek mtk_battery_algo");
