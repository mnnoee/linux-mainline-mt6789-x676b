/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Internal kernel API between the X676B battery sensor providers and the
 * single user-visible battery power supply.
 *
 * The auxiliary MT6358/FGADC drivers stay loaded (and keep their debugfs
 * interfaces) but do not register separate type=Battery power supplies by
 * default.  Their data is consumed through these helpers instead.
 */
#ifndef _X676B_BATTERY_API_H
#define _X676B_BATTERY_API_H

#include <linux/types.h>

struct device;
struct regmap;

/* MT6358 PMIC NAG ADC battery voltage (microvolts). */
int mt6358_battery_read_voltage_uv(int *uv);
struct regmap *mt6358_battery_get_regmap(void);
struct device *mt6358_battery_get_device(void);

/* MT6358 FGADC coulomb counter and instantaneous current. */
int x676b_fgadc_read_current_ua(int *ua);
int x676b_fgadc_read_counter_uah(s64 *uah);
int x676b_fgadc_read_voltage_uv(int *uv);

/* Helpers exported by the unified x676b-fc battery driver. */
int x676b_fc_get_voltage_uv(int *uv);
int x676b_fc_get_temp_c(int *temp_c);

/* HL7138 charge-pump ADC and fault status API. */
int hl7138_read_vbus_uv(int *uv);
int hl7138_read_vbat_uv(int *uv);
int hl7138_read_tdie_c(int *temp_c);
int hl7138_read_fault(bool *fault);

/* RT9471 PE2.0 / QC2.0 control API (regmap + IRQ completion). */
int rt9471_pe20_set_voltage(struct device *dev, unsigned int target_mv);
int rt9471_pe20_release(struct device *dev);
int rt9471_qc20_set_voltage(struct device *dev, unsigned int mv);
int rt9471_qc20_park(struct device *dev);
int rt9471_qc20_dp0p6(struct device *dev, bool enable);

/*
 * Optional provider registered by x676b_battery_algo.  The registration
 * point lives in x676b_fc and uses a callback instead of exported algo
 * symbols so x676b_battery_algo keeps its one-way module dependency on
 * x676b_fc and either module can be unloaded safely.
 */
struct x676b_battery_algo_info {
	u32 cycle_count;
	u32 charge_full_uah;
};

struct x676b_battery_algo_ops {
	int (*get_info)(void *priv, u32 design_uah,
			struct x676b_battery_algo_info *info);
};

int x676b_fc_register_algo_ops(const struct x676b_battery_algo_ops *ops,
			       void *priv);
void x676b_fc_unregister_algo_ops(const struct x676b_battery_algo_ops *ops,
				  void *priv);

#endif /* _X676B_BATTERY_API_H */
