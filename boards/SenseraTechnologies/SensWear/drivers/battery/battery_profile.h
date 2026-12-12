/* SPDX-License-Identifier: Apache-2.0 */

#ifndef SENSWEAR_BATTERY_PROFILE_H
#define SENSWEAR_BATTERY_PROFILE_H

#include <stdint.h>

#if defined(CONFIG_SENSWEAR_BQ25180_DRIVER)
#include "bq25180_registers.h"
#endif
#if defined(CONFIG_SENSWEAR_BQ27427_DRIVER)
#include "bq27427_registers.h"
#endif

/* Model-specific settings applied on top of the drivers' defaults. */
struct senswear_battery_profile {
	uint16_t charge_voltage_mv;
#if defined(CONFIG_SENSWEAR_BQ25180_DRIVER)
	struct {
		uint16_t charge_current_ma;
		enum bq25180_termination_current_type termination_current;
		enum bq25180_precharge_current_type precharge_current;
		enum bq25180_precharge_voltage_threshold_type precharge_threshold;
		enum bq25180_battery_UVLO_threshold_type battery_uvlo;
		enum bq25180_battery_discharge_current_limit_type battery_ocp_limit;
	} charger;
#endif
#if defined(CONFIG_SENSWEAR_BQ27427_DRIVER)
	struct {
		enum bq27427_chemistry_type chemistry;
		uint16_t capacity_mah;
		uint16_t design_energy_mwh;
		uint16_t empty_voltage_mv;
		uint16_t taper_rate; /* Tenths of an hour. */
		uint16_t taper_voltage_mv;
	} gauge;
#endif
};

/* Defined in the source file for the Kconfig-selected battery. */
extern const struct senswear_battery_profile senswear_battery;

#endif /* SENSWEAR_BATTERY_PROFILE_H */
