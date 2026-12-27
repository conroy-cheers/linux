/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _LINUX_SOC_APPLE_MACSMC_BATTERY_H_
#define _LINUX_SOC_APPLE_MACSMC_BATTERY_H_

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

#define MACSMC_BATT_MAX_CELLS	6
#define MACSMC_BATT_RA_POINTS	15

struct macsmc_battery_telemetry {
	bool on_ac;
	u8 num_cells;
	int soc_pct;			/* 0..100, -1 if unavailable */
	int temp_dc;			/* deci-Celsius (e.g. 267 = 26.7 C) */
	unsigned int pack_mv;		/* B0AV pack sum voltage (mV) */
	int pack_ma;			/* B0AC signed current (mA, <0 discharging) */
	int pack_mw;			/* B0AP signed power (mW) */
	unsigned int vcut_mv;		/* BITV design cutoff voltage (mV) */
	unsigned int cell_mv[MACSMC_BATT_MAX_CELLS];	/* BC1V..BCnV (mV) */
	unsigned int cell_min_mv;	/* BCMW weakest cell voltage (mV) */
	unsigned int cell_max_mv;	/* BCMV strongest cell voltage (mV) */
	unsigned int cell_r_mohm[MACSMC_BATT_MAX_CELLS]; /* BR1W..BRnW (mOhm) */
	unsigned int pack_r_mohm;	/* sum(BR1W..BRnW) or num_cells * BR0W (mOhm) */
	bool ra_table_valid;
	unsigned int ra_table_mohm[MACSMC_BATT_RA_POINTS]; /* BR00..BR14 (mOhm/cell) */
	u32 chem_id;			/* B0CI battery chemistry ID */
	u16 upo_count;			/* UPOC lifetime brownout / UPO count */
	u8 upo_flags;			/* UPOF latched UPO fault flags */
	u8 upo_recovery;		/* UPOR UPO recovery flag */
	u8 upo_status;			/* UPOS UPO status bitmask */
	u8 upo_thresh;			/* UPOT UPO threshold */
	u8 btrs_pct;			/* BTRS battery thermal runtime scale (0..100) */
	int btrt_mc;			/* BTRT battery thermal runtime temp/res (milli) */
	u16 pack_status;		/* B0PS battery pack status bitmask */
	u16 safety_status;		/* B0SS battery safety status bitmask */
	u32 charger_power_state;	/* CHPS charger power state */
};

struct device_node;

/* @smc is the SMC's node. May sleep; -ENODEV while it has no bound battery. */
#if IS_REACHABLE(CONFIG_MACSMC_POWER)
int macsmc_battery_get_telemetry(const struct device_node *smc,
				 struct macsmc_battery_telemetry *out);
int macsmc_power_set_thermal_charge_limit(const struct device_node *smc, bool throttle);
#else
static inline int macsmc_battery_get_telemetry(const struct device_node *smc,
					       struct macsmc_battery_telemetry *out)
{
	return -ENODEV;
}

static inline int macsmc_power_set_thermal_charge_limit(const struct device_node *smc,
							bool throttle)
{
	return -ENODEV;
}
#endif

#endif /* _LINUX_SOC_APPLE_MACSMC_BATTERY_H_ */
