/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _LINUX_SOC_APPLE_AON_PTD_H_
#define _LINUX_SOC_APPLE_AON_PTD_H_

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct apple_aon_ptd_battery {
	unsigned int voltage_mv;
	unsigned int power_mw;
	unsigned int current_ma;
	u64 irq_count;
};

/*
 * Abbey BTM hardware telemetry decoded from AON-PTD read-only peek records
 * (AppleBTMAONPMUAgent::readFilterData / readPICtrl / readWorstCaseData /
 * readVddMainData):
 * - IFtb (4 slots): filtered battery voltage (mV), current (mA), power (mW)
 * - 0mtb/1mtb (1 slot each): hardware battery-droop PI controller effort &
 *   integrator state (PPM, 0..1_000_000 / -1_000_000..1_000_000)
 * - CWtb (3 slots): sub-ms worst-case peak current & min voltage droop
 * - 0vtb (1 slot):  VddMain rails (mV)
 */
struct apple_aon_ptd_btm {
	unsigned int filt_mv;
	int filt_ma;
	unsigned int batt_mv;
	unsigned int batt_mw;
	bool pi_valid;
	unsigned int pi_eff_ppm;
	int pi_int_ppm;
	bool wc_valid;
	int wc_peak_ma;
	unsigned int wc_v_at_peak_mv;
	unsigned int wc_min_mv;
	int wc_i_at_min_ma;
	bool vdd_valid;
	int vdd_main_1_mv;
	int vdd_main_2_mv;
};

#if IS_REACHABLE(CONFIG_SENSORS_APPLE_AON_PTD)
int apple_aon_ptd_read_power_budget_mw(unsigned int *mw);
int apple_aon_ptd_read_battery(unsigned int *voltage_mv, unsigned int *power_mw);
int apple_aon_ptd_read_battery_full(struct apple_aon_ptd_battery *out);
int apple_aon_ptd_read_btm(struct apple_aon_ptd_btm *out);
#else
static inline int apple_aon_ptd_read_power_budget_mw(unsigned int *mw)
{
	return -ENODEV;
}
static inline int apple_aon_ptd_read_battery(unsigned int *voltage_mv,
					     unsigned int *power_mw)
{
	return -ENODEV;
}
static inline int apple_aon_ptd_read_battery_full(struct apple_aon_ptd_battery *out)
{
	return -ENODEV;
}
static inline int apple_aon_ptd_read_btm(struct apple_aon_ptd_btm *out)
{
	return -ENODEV;
}
#endif

#endif /* _LINUX_SOC_APPLE_AON_PTD_H_ */
