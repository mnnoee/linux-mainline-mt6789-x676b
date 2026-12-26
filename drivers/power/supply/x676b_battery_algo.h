/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Minimal shim header for porting MediaTek mtk_battery_algo.c onto
 * mainline X676B (MT6789) using existing x676b_fgadc / mt6358_battery
 * power supplies.
 */
#ifndef _X676B_BATTERY_ALGO_H
#define _X676B_BATTERY_ALGO_H

#include <linux/alarmtimer.h>
#include <linux/ktime.h>
#include <linux/power_supply.h>
#include <linux/types.h>
#include <linux/time64.h>

#define MAX_TABLE		5
#define UNIT_TRANS_10		10
#define UNIT_TRANS_100		100
#define UNIT_TRANS_1000		1000
#define UNIT_TRANS_60		60

#define bm_err(fmt, args...)	pr_err("[x676b_fg_algo] " fmt, ##args)
#define bm_debug(fmt, args...)	pr_debug("[x676b_fg_algo] " fmt, ##args)

enum gauge_property {
	GAUGE_PROP_BATTERY_EXIST,
	GAUGE_PROP_BATTERY_VOLTAGE,
	GAUGE_PROP_COULOMB,
	GAUGE_PROP_PTIM_BATTERY_VOLTAGE,
	GAUGE_PROP_PTIM_RESIST,
	GAUGE_PROP_CON0_SOC,
	GAUGE_PROP_RTC_UI_SOC,
	GAUGE_PROP_HW_INFO,
	GAUGE_PROP_IS_NVRAM_FAIL_MODE,
	GAUGE_PROP_EN_HIGH_VBAT_INTERRUPT,
	GAUGE_PROP_EN_LOW_VBAT_INTERRUPT,
	GAUGE_PROP_VBAT_HT_INTR_THRESHOLD,
	GAUGE_PROP_VBAT_LT_INTR_THRESHOLD,
	GAUGE_PROP_CURRENT,
};

enum battery_property {
	BAT_PROP_TEMPERATURE,
	BAT_PROP_COULOMB_INT_GAP,
	BAT_PROP_UISOC_HT_INT_GAP,
	BAT_PROP_UISOC_LT_INT_GAP,
	BAT_PROP_ENABLE_UISOC_HT_INT,
	BAT_PROP_ENABLE_UISOC_LT_INT,
	BAT_PROP_UISOC,
	BAT_PROP_DISABLE,
	BAT_PROP_INIT_DONE,
	BAT_PROP_FG_RESET,
	BAT_PROP_LOG_LEVEL,
};

enum Fg_interrupt_flags {
	FG_INTR_0		= 0,
	FG_INTR_TIMER_UPDATE	= 1,
	FG_INTR_BAT_CYCLE	= 2,
	FG_INTR_CHARGER_OUT	= 4,
	FG_INTR_CHARGER_IN	= 8,
	FG_INTR_FG_TIME		= 16,
	FG_INTR_BAT_INT1_HT	= 32,
	FG_INTR_BAT_INT1_LT	= 64,
	FG_INTR_BAT_INT2_HT	= 128,
	FG_INTR_BAT_INT2_LT	= 256,
	FG_INTR_BAT_TMP_HT	= 512,
	FG_INTR_BAT_TMP_LT	= 1024,
	FG_INTR_BAT_TIME_INT	= 2048,
	FG_INTR_NAG_C_DLTV	= 4096,
	FG_INTR_FG_ZCV		= 8192,
	FG_INTR_SHUTDOWN	= 16384,
	FG_INTR_RESET_NVRAM	= 32768,
	FG_INTR_BAT_PLUGOUT	= 65536,
	FG_INTR_IAVG		= 0x20000,
	FG_INTR_VBAT2_L		= 0x40000,
	FG_INTR_VBAT2_H		= 0x80000,
	FG_INTR_CHR_FULL	= 0x100000,
	FG_INTR_DLPT_SD		= 0x200000,
	FG_INTR_BAT_TMP_C_HT	= 0x400000,
	FG_INTR_BAT_TMP_C_LT	= 0x800000,
	FG_INTR_BAT_INT1_CHECK	= 0x1000000,
	FG_INTR_KERNEL_CMD	= 0x2000000,
	FG_INTR_BAT_INT2_CHECK	= 0x4000000,
};

enum shutdown_cond {
	LOW_BAT_VOLT		= 0,
	DLPT_SHUTDOWN		= 1,
	OVERHEAT		= 2,
	SHUTDOWN_FACTOR_MAX	= 3,
};

struct fuelgauge_charger_struct {
	int rdc[5];
};

struct fuelgauge_profile_struct {
	int mah;
	unsigned short voltage;
	unsigned short resistance;
	int percentage;
	struct fuelgauge_charger_struct charge_r;
};

struct fuel_gauge_table {
	int temperature;
	int q_max;
	int q_max_h_current;
	int pseudo1;
	int pseudo100;
	int pmic_min_vol;
	int pon_iboot;
	int qmax_sys_vol;
	int shutdown_hl_zcv;
	int size;
	struct fuelgauge_profile_struct fg_profile[100];
};

struct fuel_gauge_table_custom_data {
	int active_table_number;
	struct fuel_gauge_table fg_profile[MAX_TABLE];

	int temperature_tb0;
	int fg_profile_temperature_0_size;
	struct fuelgauge_profile_struct fg_profile_temperature_0[100];

	int temperature_tb1;
	int fg_profile_temperature_1_size;
	struct fuelgauge_profile_struct fg_profile_temperature_1[100];
};

struct fuel_gauge_custom_data {
	int q_max_L_current;
	int q_max_H_current;
	int q_max_sys_voltage;

	int pseudo1_en;
	int pseudo100_en;
	int pseudo100_en_dis;
	int pseudo1_iq_offset;

	int qmax_sel;
	int iboot_sel;
	int shutdown_system_iboot;

	int multi_temp_gauge0;
	int car_tune_value;
	int fg_meter_resistance;
	int r_fg_value;

	int pmic_shutdown_current;
	int pmic_shutdown_sw_en;
	int fg_update_difference_full;
	int fg_update_difference_charging;
	int fg_update_difference_discharging;
	int aging_one_en;
	int aging_factor_min;
	int aging_factor_diff;
	int difference_full_cv;
	int difference_fgc_uisoc_th;
	int keep_100_percent;
	int difference_voltage_update;
	int aging1_load_soc;
	int aging1_update_soc;
	int aging_100_en;
	int aging_temp_diff;
	int aging_temp_low_limit;
	int aging_temp_high_limit;
	int aging_100_min_soc;
	int aging_100_max_soc;
	int diff_soc_setting;
	int keep_100_percent_minsoc;
	int battery_tmp_to_disable_gm30;
	int battery_tmp_to_disable_nafg;
	int battery_tmp_to_enable_nafg;
	int disable_nafg;

	int shutdown_gauge0;
	int shutdown_gauge1_xmins;
	int shutdown_gauge1_mins;
	int shutdown_gauge0_voltage;
	int shutdown_gauge1_vbat_en;
	int shutdown_gauge1_vbat;

	int shutdown_1_time;
	int shutdown_1_time_min;
	int fg_pre_tracking_en;
	int vbat2_det_time;
	int vbat2_det_counter;
	int vbat2_det_voltage1;
	int vbat2_det_voltage2;
	int vbat2_det_voltage3;

	int dc_r_cnt;
	int pseudo1_sel;
	int ui_full_limit_en;
	int ui_full_limit_soc0;
	int ui_full_limit_ith0;
	int ui_full_limit_soc1;
	int ui_full_limit_ith1;
	int ui_full_limit_soc2;
	int ui_full_limit_ith2;
	int ui_full_limit_soc3;
	int ui_full_limit_ith3;
	int ui_full_limit_soc4;
	int ui_full_limit_ith4;
	int ui_full_limit_time;

	int imix_r;
	int r_bat_ldo;
	int fg_max_ratio;
	int fg_min_ratio;
	int embedded_sel;
	int nvram_fail_mode;
	int low_temp_mode;
	int low_temp_mode_temp;
	int g_zcv_data;
	int fg_sw_ocv;
	int enable_tmp_intr_suspend;
	int fg_tracking_current;
	int fg_tracking_current_iboot_en;
	int ui_fast_tracking_en;
	int ui_fast_tracking_gap;
	int record_log;
	int bat_par_i;
	int fg_comp_r_en;
	int fg_comp_r_max;
	int fg_comp_r_min;
	int r_bat_table_temp;
	int fg_meter_r_temp;
	int pmic_min_vol;
	int poweron_system_iboot;
	int q_max_sys_vol;
	int aging_sel;
	int d0_sel;
	int discharge_tracking_time;
	int uisoc_update_type;
};

struct battery_data {
	struct power_supply *psy;
	int bat_status;
	int bat_health;
	int bat_present;
	int bat_technology;
	int bat_capacity;
	int bat_batt_vol;
	int bat_batt_temp;
};

struct mtk_gauge {
	struct power_supply *psy;
};

struct mtk_battery_algo {
	bool active;
	int last_temp;
	int T_table;
	int T_table_c;
	int soc;
	int fg_bat_tmp_c_gap;
	int fg_c_d0_ocv;
	int fg_c_d0_dod;
	int fg_c_d0_soc;
	int fg_c_dod;
	int fg_c_soc;
	int fg_bat_int1_gap;
	int prev_car_bat0;
	int rtc_ui_soc;
	int ui_soc;
	int ui_d0_soc;
	int vboot;
	int vboot_c;
	int qmax_t_0ma;
	int qmax_t_0ma_tb1;
	int qmax_t_0ma_h;
	int qmax_t_Nma_h;
	int quse_tb0;
	int quse_tb1;
	int car;
	int batterypseudo1_h;
	int batterypseudo100;
	int shutdown_hl_zcv;
	int qmax_t_0ma_h_tb1;
	int qmax_t_Nma_h_tb1;
	int qmax_t_aging;
	int aging_factor;
	int fg_resistance_bat;
	int DC_ratio;
	int ht_gap;
	int lt_gap;
	int low_tracking_enable;
	int fg_vbat2_lt;
	int fg_vbat2_ht;
	int uisoc_ht_en;
	int uisoc_lt_en;
};

struct mtk_battery {
	struct device *dev;
	struct mtk_gauge *gauge;
	struct battery_data bs_data;
	struct mtk_battery_algo algo;
	struct fuel_gauge_custom_data fg_cust_data;
	struct fuel_gauge_table_custom_data fg_table_cust_data;
	struct alarm tracking_timer;
	int soc;
	int ui_soc;
	int disableGM30;
};

/* Core entry points from x676b_battery_algo_core.c */
void battery_algo_init(struct mtk_battery *gm);
void do_fg_algo(struct mtk_battery *gm, unsigned int intr_num);
void fgr_construct_table_by_temp(struct mtk_battery *gm, bool update,
				 int table_idx);
void fgr_construct_vboot(struct mtk_battery *gm, int table_idx);

/* Platform adapter callbacks implemented in x676b_battery_algo_drv.c */
int gauge_get_int_property(enum gauge_property gp);
int gauge_get_property(enum gauge_property gp, int *val);
int gauge_set_property(enum gauge_property gp, int val);
int battery_set_property(enum battery_property bp, int val);
int force_get_tbat(struct mtk_battery *gm, bool update);
int get_shutdown_cond(struct mtk_battery *gm);
int set_shutdown_cond(struct mtk_battery *gm, int val);

#endif /* _X676B_BATTERY_ALGO_H */
