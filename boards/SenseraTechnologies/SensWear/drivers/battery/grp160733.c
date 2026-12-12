/* SPDX-License-Identifier: Apache-2.0 */

#include "battery_profile.h"

/* Grepow GRP160733 Rev B, single-cell LiPo. */
enum {
	GRP160733_CAPACITY_MAH = 23,
	GRP160733_NOMINAL_VOLTAGE_MV = 3700,
	GRP160733_CHARGE_CUTOFF_UA = GRP160733_CAPACITY_MAH * 50, /* 0.05 C. */
};

const struct senswear_battery_profile senswear_battery = {
	.charge_voltage_mv = 4200U,
#if defined(CONFIG_SENSWEAR_BQ25180_DRIVER)
	.charger = {
		/* Standard charge is 0.5 C. Allow margin below 11 mA at 22 mAh. */
		.charge_current_ma = 10U,
		.termination_current = bq25180_termination_current_10Percent,
		.precharge_current = bq25180_precharge_current_Termination,
		/* The driver's VLOWV_SEL enum labels are reversed. TI encodes 3.0 V as 0. */
		.precharge_threshold = (enum bq25180_precharge_voltage_threshold_type) 0U,
		.battery_uvlo = bq25180_battery_UVLO_threshold_3V0_2,
		/* Lowest hardware fault threshold available on the BQ25180. */
		.battery_ocp_limit = bq25180_battery_discharge_current_limit_500mA,
	},
#endif
#if defined(CONFIG_SENSWEAR_BQ27427_DRIVER)
	.gauge = {
		.chemistry = bq27427_chemistry_LiPo4V20,
		.capacity_mah = GRP160733_CAPACITY_MAH,
		.design_energy_mwh = (GRP160733_CAPACITY_MAH * GRP160733_NOMINAL_VOLTAGE_MV + 500U) / 1000U,
		.empty_voltage_mv = 3000U,
		.taper_rate = (GRP160733_CAPACITY_MAH * 10000U) / GRP160733_CHARGE_CUTOFF_UA,
		.taper_voltage_mv = 4170U,
	},
#endif
};
