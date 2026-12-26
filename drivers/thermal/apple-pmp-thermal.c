// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * T8132 CPU/GPU thermal policy using read-only samples from the PMP owner.
 * The policy and thresholds are carried from the existing M4 implementation;
 * these are Linux operating limits, not inferred Apple hardware safety limits.
 * Guards are installed before cpufreq relinquishes its unmanaged ceiling.
 */

#include <linux/arch_topology.h>
#include <linux/backlight.h>
#include <linux/cpu.h>
#include <linux/cpu_cooling.h>
#include <linux/cpufreq.h>
#include <linux/cpuhotplug.h>
#include <linux/cpumask.h>
#include <linux/hwmon.h>
#include <linux/hrtimer.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/mfd/macsmc.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/percpu.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/soc/apple/aon-ptd.h>
#include <linux/soc/apple/clpc.h>
#include <linux/soc/apple/cpufreq-thermal.h>
#include <linux/soc/apple/macsmc-battery.h>
#include <linux/soc/apple/pmp-report.h>
#include <linux/soc/apple/pmu-fw.h>
#include <linux/soc/apple/pmp-temps.h>
#include <linux/soc/apple/pmp-telemetry.h>
#include <linux/soc/apple/pmp-cooling.h>
#include <linux/soc/apple/pmp-power-policy.h>
#include <linux/soc/apple/t8132.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#include "apple-pmp-confirm.h"
#include "apple-pmp-hold.h"

/* Fast raw protection and ordinary governor regulation have separate clocks.
 * No sysfs read advances either controller. Thresholds remain a development
 * policy, not an inference of Apple's limits from macOS temperature peaks.
 */
#define APPLE_PMP_HYST_MC		2000
#define APPLE_PMP_POLL_MS		5
/* Inside the cooling slope window (50-250 ms); used while cool and idle. */
#define APPLE_PMP_SLOW_POLL_MS		100
#define APPLE_PMP_GOVERNOR_NS	100000000ULL
#define APPLE_PMP_POWER_POLL_MS		500
#define APPLE_PMP_POWER_ACTIVE_POLL_MS	100
/*
 * J713 ADT /arm-io/pmgr/clpc dual hardware-energy control cadences:
 * - sampling-interval-ms = 4 ms  (16 ms cpu-lowpeak-limiter + per-P-core energy)
 * - thermal-interval-ms  = 12 ms (PackageLimiter + DynamicSplit + cpu-avg + GPU)
 */
#define APPLE_PMP_FAST_SAMPLE_MS	4
#define APPLE_PMP_FAST_PKG_NS		11000000ULL
#define APPLE_PMP_FAST_POWER_IDLE_MS	100

static bool enable_hw_energy = true;
module_param(enable_hw_energy, bool, 0644);
MODULE_PARM_DESC(enable_hw_energy,
		 "Enable 4/12 ms ACC CPU hardware energy loop (default: true)");

static bool enable_soc_dpe = true;
module_param(enable_soc_dpe, bool, 0644);
MODULE_PARM_DESC(enable_soc_dpe,
		 "Enable PMGR SOC_DPE MMIO sampling in fast loop (default: true)");

static bool enable_ane_dpe = true;
module_param(enable_ane_dpe, bool, 0644);
MODULE_PARM_DESC(enable_ane_dpe,
		 "Enable ANE_DPE MMIO sampling in fast loop (default: true)");

static bool enable_btm_pmu;
module_param(enable_btm_pmu, bool, 0644);
MODULE_PARM_DESC(enable_btm_pmu,
		 "Enable Abbey PMU mailbox CPMS rate/droop control (default: false; unused on J713 macOS)");

static bool enable_thermal_charger_limit = true;
module_param(enable_thermal_charger_limit, bool, 0644);
MODULE_PARM_DESC(enable_thermal_charger_limit,
		 "Pause battery charging under severe skin heat (>=42 C, SoC >=20%)");

static bool enable_thermal_backlight_cap = true;
module_param(enable_thermal_backlight_cap, bool, 0644);
MODULE_PARM_DESC(enable_thermal_backlight_cap,
		 "Apply soft display backlight ceiling under severe skin heat (>=44 C)");

struct apple_pmp_cluster {
	struct cpufreq_policy *policy; /* NULL once cpufreq gave the cluster up */
	struct thermal_cooling_device *cdev;
	struct freq_qos_request guard;
	bool is_p_cluster;
};

static struct {
	const struct apple_pmp_sensor_data *sensors;
	struct thermal_zone_device *zone;
	struct apple_pmp_cluster clusters[APPLE_PMP_MAX_CLUSTERS];
	unsigned int nr_clusters;
	unsigned int nr_pcores;
	struct mutex lock; /* Serializes sensor reads, mode changes and guard updates. */
	struct mutex lifecycle_lock; /* Serializes setup, cleanup, prepare and complete. */
	spinlock_t poll_lock; /* Serializes poll_armed, fast_timer_armed and scheduling. */
	struct workqueue_struct *poll_wq;
	struct apple_pmp_cooling cooling;
	struct apple_pmp_power_policy power;
	struct delayed_work setup_work;
	struct delayed_work power_work;
	struct hrtimer fast_power_timer;
	struct work_struct fast_power_work;
	bool fast_power_armed;
	bool hw_energy_active;
	bool hw_snap_valid;
	bool hw_pkg_snap_valid;
	bool gpu_fast_seen;
	struct apple_clpc_cpu_energy_snap hw_snap;
	struct apple_clpc_cpu_energy_snap hw_pkg_snap;
	unsigned int hw_mw[3];
	unsigned int hw_pcore_mw[APPLE_PMP_MAX_PCORES];
	unsigned int gpu_cal_q10;
	unsigned int fast_interval_ms;
	unsigned long long fast_power_count;
	bool ane_active;
	unsigned int ane_util_permille;
	bool smc_has_chis, smc_has_buic, smc_has_tb0t, smc_has_b0at, smc_has_b0av;
	bool smc_has_br1w, smc_has_br2w, smc_has_br3w, smc_has_br0w, smc_has_bcmw;
	bool smc_has_upoc, smc_has_upof;
	bool batt_on_ac;
	int batt_soc_pct, batt_temp_dc;
	unsigned int batt_smc_mv, batt_smc_r_mohm, batt_cell_min_mv, batt_vcut_mv;
	unsigned int batt_upo_count, batt_upo_flags;
	unsigned int batt_upo_status, batt_upo_thresh, batt_btrs_pct;
	bool smc_has_pbat, smc_has_phpb, smc_has_phpm, smc_has_phps;
	unsigned int smc_pbat_mw, smc_phpb_mw, smc_phpm_mw, smc_phps_mw;
	bool applied_chg_throttle;
	unsigned int applied_bl_cap_pct;
	int bl_saved_brightness;
	int bl_applied_brightness;
	bool bl_cap_active;
	bool batt_ra_valid;
	unsigned int batt_ra_table[MACSMC_BATT_RA_POINTS];
	struct device *power_hwmon;
	unsigned int rail_mw[3];
	u64 validated_smc_gen;
	bool smc_has_tvs0, smc_has_tvs1, smc_has_mspm, smc_has_mtpl, smc_has_pmvc;
	bool smc_has_msp0, smc_has_msp1, smc_has_msp2, smc_has_mlmx;
	unsigned int smc_msp_mw[3], smc_mlmx_mw;
	int smc_skin_low_mc, smc_skin_high_mc;
	int smc_hot_low_mc, smc_hot_high_mc;
	int smc_vent_low_mc, smc_vent_high_mc;
	int smc_max_low_mc, smc_max_high_mc;
	u64 clpc_last_ns;
	u32 clpc_pkg_1s_mw, clpc_pkg_100ms_mw;
	u32 clpc_cpu_1s_mw, clpc_cpu_100ms_mw;
	u32 smc_util_mw, smc_bg_mw;
	unsigned int dram_budget_mw;
	bool dram_throttled;
	bool soc_nrg_valid;
	struct apple_pmp_soc_energy soc_nrg_prev;
	unsigned int soc_nrg_raw_mw;
	unsigned int soc_nrg_cal_q10;
	bool dpe_valid;
	struct apple_clpc_soc_dpe_snap dpe_prev;
	unsigned int dpe_dram_mw, dpe_fabric_mw, dpe_disp_mw, dpe_media_mw;
	bool ane_dpe_valid;
	u64 ane_dpe_prev_ticks, ane_dpe_prev_ns;
	unsigned int dpe_ane_mw;
	u16 btm_rate_ms;
	u32 btm_droop_mv;
	u32 btm_pi_eff_ppm;
	int btm_pi_int_ppm;
	u32 pmu_effort_ppm;
	int power_error;
	u64 gpu_epoch;
	bool gpu_published;
	bool power_polling;
	unsigned int guard_level;
	bool enabled;
	long cached_mc;
	int cached_error;
	/* Gated-sensor hold state, CPU idle tracker, and zone-notify state. */
	struct apple_pmp_gated_hold hold;
	u64 first_by_ns; /* see apple_pmp_first_pending() */
	struct apple_pmp_idle_tracker idle;
	struct apple_pmp_zone_notify zone_notify;
	bool fault_disabled;
	/* The task whose zone temperature read last failed, see apple_pmp_fault_disable(). */
	const void *failed_reader;
	unsigned long long sample_count, governor_count;
	struct apple_pmp_confirmation critical;
	bool shutdown_requested;
	struct hrtimer poll_timer;
	struct delayed_work poll_work;
	bool polling;
	bool poll_armed;
	bool fast_timer_armed;
	bool fast_poll;
	bool owner; /* apple-soc-cpufreq's unmanaged cap is released */
	bool cpuhp; /* apple_pmp_cpu_online() is installed */
	bool smc_nb_registered;
	bool critical_dumped;
	bool ready;
	bool setup_paused;
	bool sleep_paused;
	u64 sleep_paused_ns;
} pmp_thermal = {
	.lock = __MUTEX_INITIALIZER(pmp_thermal.lock),
	.lifecycle_lock = __MUTEX_INITIALIZER(pmp_thermal.lifecycle_lock),
	.poll_lock = __SPIN_LOCK_UNLOCKED(pmp_thermal.poll_lock),
	.pmu_effort_ppm = APPLE_PMP_EFFORT_ONE,
	.batt_btrs_pct = 100,
	.applied_bl_cap_pct = 100,
};

/* Read-only cadence diagnostics: reading temperatures must not advance these. */
module_param_named(sample_count, pmp_thermal.sample_count, ullong, 0444);
module_param_named(governor_count, pmp_thermal.governor_count, ullong, 0444);
module_param_named(ready, pmp_thermal.ready, bool, 0444);

static int apple_pmp_power_status(char *buffer, const struct kernel_param *kp)
{
	struct apple_pmp_power_policy *p = &pmp_thermal.power;
	unsigned int p_mw, e_mw, g_mw;

	guard(mutex)(&pmp_thermal.lock);
	p_mw = pmp_thermal.hw_energy_active ? pmp_thermal.hw_mw[0] : pmp_thermal.rail_mw[0];
	e_mw = pmp_thermal.hw_energy_active ? pmp_thermal.hw_mw[1] : pmp_thermal.rail_mw[1];
	g_mw = pmp_thermal.hw_energy_active ? pmp_thermal.hw_mw[2] : pmp_thermal.rail_mw[2];
	return scnprintf(buffer, PAGE_SIZE,
		"ns=%llu p_mw=%u e_mw=%u gpu_mw=%u total_mw=%d pkg_rail_mw=%d soc_mw=%d sustainable_mw=%d allowed_mw=%d credit_mj=%lld filtered_mc=%d p_level=%u e_level=%u gpu_level=%u fault=%d error=%d budget=%d smc_l3=%d skin_mc=%d skin_low_mc=%d skin_high_mc=%d smc_budget_mw=%u smc_p012=%u,%u,%u ptd_budget_mw=%u util_mw=%u bg_mw=%u tpl=%d clpc_pi=%d pkg_eff=%d cpu_eff=%d gpu_eff=%d cpu_lim_mw=%d gpu_lim_mw=%d cpu_frac=%d rec_p=%u dram_th=%d hw_energy=%d fast_ms=%u smc_p_mw=%u smc_e_mw=%u smc_g_mw=%u gpu_cal=%u fast_n=%llu pcore_mw=%u,%u,%u,%u high_e=%d on_ac=%d batt_mv=%u cell_min_mv=%u batt_voc=%u batt_mw=%u batt_r=%u batt_r0=%u batt_lim_mw=%u batt_droop_mw=%u upo=%u/%#x btm_wc_v=%u btm_wc_i=%d btm_vdd=%u btm_rate=%u btm_pi_eff=%u btm_pi_int=%d ane_act=%d ane_util=%u dpe_ane_mw=%u ane_duty=%u pmu_eff=%u dpe_dram_mw=%u dpe_fab_mw=%u dpe_disp_mw=%u dpe_media_mw=%u mem_spl=%d mem_lim=%d fab_lim=%d dcs_cap=%u soc_cap=%u lpm=%d chg_th=%d bl_cap=%u btrs=%u pbat_mw=%u phpb_mw=%u phpm_mw=%u phps_mw=%u\n",
		p->last_ns, p_mw, e_mw, g_mw, p->total_mw, p->pkg_rail_mw, p->soc_other_mw,
		p->sustainable_mw,
		p->allowed_mw, p->credit_mj, p->filtered_mc,
		p->level[0], p->level[1], p->level[2], p->fault, pmp_thermal.power_error,
		!p->unbudgeted, p->smc_active, p->skin_mc,
		p->skin_low_mc, p->skin_high_mc,
		p->smc_budget_mw, pmp_thermal.smc_msp_mw[0],
		pmp_thermal.smc_msp_mw[1], pmp_thermal.smc_msp_mw[2],
		p->ptd_budget_mw,
		pmp_thermal.smc_util_mw, pmp_thermal.smc_bg_mw, p->tpl,
		p->clpc_pi_active, p->pkg_effort, p->cpu_effort, p->gpu_effort,
		p->cpu_limit_mw, p->gpu_limit_mw, p->cpu_frac_ppm,
		p->rec_p_cores, pmp_thermal.dram_throttled,
		pmp_thermal.hw_energy_active, pmp_thermal.fast_interval_ms,
		pmp_thermal.rail_mw[0], pmp_thermal.rail_mw[1], pmp_thermal.rail_mw[2],
		pmp_thermal.gpu_cal_q10, pmp_thermal.fast_power_count,
		pmp_thermal.hw_pcore_mw[0], pmp_thermal.hw_pcore_mw[1],
		pmp_thermal.hw_pcore_mw[2], pmp_thermal.hw_pcore_mw[3],
		p->high_e, p->on_ac, p->batt_mv, p->batt_cell_min_mv, p->batt_v_oc_mv,
		p->batt_mw, p->batt_r_mohm, p->batt_r0_mohm, p->batt_limit_mw,
		p->batt_droop_mw, p->batt_upo_count, p->batt_upo_flags,
		p->batt_wc_min_mv, p->batt_wc_peak_ma,
		p->batt_vdd_mv, pmp_thermal.btm_rate_ms,
		pmp_thermal.btm_pi_eff_ppm, pmp_thermal.btm_pi_int_ppm,
		pmp_thermal.ane_active,
		pmp_thermal.ane_util_permille, pmp_thermal.dpe_ane_mw,
		p->ane_duty_permille,
		pmp_thermal.pmu_effort_ppm, pmp_thermal.dpe_dram_mw,
		pmp_thermal.dpe_fabric_mw,
		pmp_thermal.dpe_disp_mw, pmp_thermal.dpe_media_mw,
		p->mem_spl_effort, p->mem_lim_effort, p->fab_lim_effort,
		p->dcs_cap_state, p->soc_cap_state, p->low_power_mode,
		pmp_thermal.applied_chg_throttle, pmp_thermal.applied_bl_cap_pct,
		pmp_thermal.batt_btrs_pct,
		pmp_thermal.smc_pbat_mw, pmp_thermal.smc_phpb_mw,
		pmp_thermal.smc_phpm_mw, pmp_thermal.smc_phps_mw);
}
static const struct kernel_param_ops apple_pmp_power_status_ops = {
	.get = apple_pmp_power_status,
};
module_param_cb(power_status, &apple_pmp_power_status_ops, NULL, 0400);

static int apple_pmp_policy_cfg_show(char *buffer, const struct kernel_param *kp)
{
	struct apple_pmp_policy_cfg c;
	unsigned int nr_cl;

	guard(mutex)(&pmp_thermal.lock);
	c = pmp_thermal.power.cfg;
	nr_cl = pmp_thermal.nr_clusters;
	return scnprintf(buffer, PAGE_SIZE,
		"nr_clusters=%u nr_pcores=%u sustainable_mw=%d peak_mw=%d max_pkg_mw=%d max_allowed_mw=%d lpm_mw=%d pkg_avg_tc_ms=%u pkg_lp_tc_ms=%u cpu_avg_tc_ms=%u cpu_lp_tc_ms=%u high_e_low_mw=%d high_e_high_mw=%d rot_engage_mw=%u rot_disengage_mw=%u rot_min_cores=%u util_target_mw=%u perf_down_tc_ms=%u pcore_consol_mw=%u dcs_max=%u soc_max=%u fab_sep_max=%u battery_cells=%u has_fan=%u\n",
		nr_cl, c.nr_pcores, c.sustainable_mw, c.peak_mw, c.max_pkg_mw,
		c.max_allowed_mw, c.lpm_mw, c.pkg_avg_tc_ms, c.pkg_lp_tc_ms,
		c.cpu_avg_tc_ms, c.cpu_lp_tc_ms, c.high_e_low_mw, c.high_e_high_mw,
		c.rot_engage_mw, c.rot_disengage_mw, c.rot_min_cores,
		c.util_target_mw, c.perf_down_tc_ms, c.pcore_consol_mw,
		c.dcs_max_state, c.soc_max_state, c.fab_mem_sep_max,
		c.battery_cells, c.has_fan);
}
static const struct kernel_param_ops apple_pmp_policy_cfg_ops = {
	.get = apple_pmp_policy_cfg_show,
};
module_param_cb(policy_cfg, &apple_pmp_policy_cfg_ops, NULL, 0444);

static bool apple_pmp_compat_suffix(const struct device_node *np,
				    const char *prefix, const char *suffix)
{
	struct property *prop;
	const char *compat;
	size_t plen = strlen(prefix);
	size_t slen = strlen(suffix);

	if (!np)
		return false;
	of_property_for_each_string(np, "compatible", prop, compat) {
		size_t len = strlen(compat);

		if (len < plen + slen)
			continue;
		if (strncmp(compat, prefix, plen))
			continue;
		if (!strcmp(compat + len - slen, suffix))
			return true;
	}
	return false;
}

static struct device_node *apple_pmp_find_smc_node(void)
{
	struct device_node *np;

	if (pmp_thermal.sensors && pmp_thermal.sensors->dev &&
	    pmp_thermal.sensors->dev->of_node) {
		np = of_parse_phandle(pmp_thermal.sensors->dev->of_node,
				      "apple,smc", 0);
		if (np) {
			if (of_device_is_available(np))
				return np;
			of_node_put(np);
		}
	}
	np = of_find_compatible_node(NULL, NULL, "apple,smc");
	if (np && of_device_is_available(np))
		return np;
	of_node_put(np);
	for_each_node_with_property(np, "compatible") {
		if (!of_device_is_available(np))
			continue;
		if (apple_pmp_compat_suffix(np, "apple,", "-smc"))
			return np;
	}
	return NULL;
}

static struct device_node *apple_pmp_find_clpc_node(void)
{
	struct device_node *np;

	for_each_node_with_property(np, "compatible") {
		if (!of_device_is_available(np))
			continue;
		if (of_device_is_compatible(np, "apple,clpc") ||
		    apple_pmp_compat_suffix(np, "apple,", "-clpc"))
			return np;
	}
	return NULL;
}

static const smc_key apple_pmp_power_keys[] = {
	SMC_KEY(PP0b), SMC_KEY(PPbb), SMC_KEY(PP1b),
};

static bool apple_pmp_smc_key_is(struct apple_smc *smc, smc_key key,
				 u32 type_code, u8 size)
{
	struct apple_smc_key_info info;

	if (apple_smc_get_key_info(smc, key, &info))
		return false;
	return info.size == size && info.type_code == type_code &&
	       (info.flags & APPLE_SMC_READABLE);
}

static bool apple_pmp_smc_read_flt_milli(struct apple_smc *smc, smc_key key,
					 unsigned int max_milli,
					 unsigned int *out)
{
	__le32 bits;

	if (apple_smc_read(smc, key, &bits, sizeof(bits)) != sizeof(bits))
		return false;
	return apple_pmp_float_milli_decode(le32_to_cpu(bits), max_milli, out);
}

static int apple_pmp_power_read_rails(unsigned int mw[3],
				      struct apple_pmp_smc_thermal *th)
{
	struct device_node *np;
	struct platform_device *pdev;
	struct device *dev;
	struct apple_smc *smc;
	unsigned int i;
	int ret = -EPROBE_DEFER;

	memset(th, 0, sizeof(*th));
	np = apple_pmp_find_smc_node();
	if (!np)
		return -ENODEV;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;
	dev = &pdev->dev;
	/* A device reference alone does not pin its driver's private data.
	 * Serialize every transaction with supplier unbind and fetch drvdata
	 * only while the bound supplier is locked. Do not cache the SMC pointer;
	 * validated_smc_gen records only the monotonic bind_gen whose key
	 * metadata has been verified.
	 */
	device_lock(dev);
	smc = dev_get_drvdata(dev);
	if (!dev->driver || !smc) {
		pmp_thermal.validated_smc_gen = 0;
		goto out;
	}
	if (!smc->bind_gen || smc->bind_gen != pmp_thermal.validated_smc_gen) {
		unsigned int val;

		pmp_thermal.validated_smc_gen = 0;
		for (i = 0; i < ARRAY_SIZE(apple_pmp_power_keys); i++) {
			struct apple_smc_key_info info;

			ret = apple_smc_get_key_info(smc,
						     apple_pmp_power_keys[i],
						     &info);
			if (ret)
				goto out;
			if (info.size != 4 ||
			    info.type_code != _SMC_KEY("flt ") ||
			    !(info.flags & APPLE_SMC_READABLE)) {
				ret = -EINVAL;
				goto out;
			}
		}
		/* Optional J713 SMC Layer 3 thermal telemetry & targets. */
		pmp_thermal.smc_has_tvs0 =
			apple_pmp_smc_key_is(smc, SMC_KEY(TVS0), _SMC_KEY("flt "), 4);
		pmp_thermal.smc_has_tvs1 =
			apple_pmp_smc_key_is(smc, SMC_KEY(TVS1), _SMC_KEY("flt "), 4);
		pmp_thermal.smc_has_mspm =
			apple_pmp_smc_key_is(smc, SMC_KEY(msPm), _SMC_KEY("flt "), 4);
		pmp_thermal.smc_has_msp0 =
			apple_pmp_smc_key_is(smc, SMC_KEY(msP0), _SMC_KEY("flt "), 4);
		pmp_thermal.smc_has_msp1 =
			apple_pmp_smc_key_is(smc, SMC_KEY(msP1), _SMC_KEY("flt "), 4);
		pmp_thermal.smc_has_msp2 =
			apple_pmp_smc_key_is(smc, SMC_KEY(msP2), _SMC_KEY("flt "), 4);
		pmp_thermal.smc_has_mlmx =
			apple_pmp_smc_key_is(smc, SMC_KEY(mlmx), _SMC_KEY("flt "), 4);
		pmp_thermal.smc_has_mtpl =
			apple_pmp_smc_key_is(smc, SMC_KEY(mTPL), _SMC_KEY("si32"), 4);
		pmp_thermal.smc_has_pmvc =
			apple_pmp_smc_key_is(smc, SMC_KEY(PMVC), _SMC_KEY("flt "), 4);
		pmp_thermal.smc_has_pbat =
			apple_pmp_smc_key_is(smc, SMC_KEY(PBAT), _SMC_KEY("flt "), 4);
		pmp_thermal.smc_has_phpb =
			apple_pmp_smc_key_is(smc, SMC_KEY(PHPB), _SMC_KEY("flt "), 4);
		pmp_thermal.smc_has_phpm =
			apple_pmp_smc_key_is(smc, SMC_KEY(PHPM), _SMC_KEY("flt "), 4);
		pmp_thermal.smc_has_phps =
			apple_pmp_smc_key_is(smc, SMC_KEY(PHPS), _SMC_KEY("flt "), 4);
		pmp_thermal.smc_has_chis =
			apple_pmp_smc_key_is(smc, SMC_KEY(CHIS), _SMC_KEY("ui32"), 4);
		pmp_thermal.smc_has_buic =
			apple_pmp_smc_key_is(smc, SMC_KEY(BUIC), _SMC_KEY("ui8 "), 1);
		pmp_thermal.smc_has_tb0t =
			apple_pmp_smc_key_is(smc, SMC_KEY(TB0T), _SMC_KEY("flt "), 4);
		pmp_thermal.smc_has_b0at =
			apple_pmp_smc_key_is(smc, SMC_KEY(B0AT), _SMC_KEY("ui16"), 2);
		pmp_thermal.smc_has_b0av =
			apple_pmp_smc_key_is(smc, SMC_KEY(B0AV), _SMC_KEY("ui16"), 2);
		pmp_thermal.smc_has_br1w =
			apple_pmp_smc_key_is(smc, SMC_KEY(BR1W), _SMC_KEY("ui16"), 2);
		pmp_thermal.smc_has_br2w =
			apple_pmp_smc_key_is(smc, SMC_KEY(BR2W), _SMC_KEY("ui16"), 2);
		pmp_thermal.smc_has_br3w =
			apple_pmp_smc_key_is(smc, SMC_KEY(BR3W), _SMC_KEY("ui16"), 2);
		pmp_thermal.smc_has_br0w =
			apple_pmp_smc_key_is(smc, SMC_KEY(BR0W), _SMC_KEY("ui16"), 2);
		pmp_thermal.smc_has_bcmw =
			apple_pmp_smc_key_is(smc, SMC_KEY(BCMW), _SMC_KEY("ui16"), 2);
		pmp_thermal.smc_has_upoc =
			apple_pmp_smc_key_is(smc, SMC_KEY(UPOC), _SMC_KEY("ui16"), 2);
		pmp_thermal.smc_has_upof =
			apple_pmp_smc_key_is(smc, SMC_KEY(UPOF), _SMC_KEY("hex_"), 1);
		pmp_thermal.smc_skin_low_mc = APPLE_PMP_J713_SKIN_LOW_MC;
		pmp_thermal.smc_skin_high_mc = APPLE_PMP_J713_SKIN_HIGH_MC;
		if (apple_pmp_smc_key_is(smc, SMC_KEY(mlmS), _SMC_KEY("flt "), 4) &&
		    apple_pmp_smc_read_flt_milli(smc, SMC_KEY(mlmS), 100000, &val) &&
		    val >= 35000 && val <= 44000)
			pmp_thermal.smc_skin_low_mc = val;
		if (apple_pmp_smc_key_is(smc, SMC_KEY(mlMS), _SMC_KEY("flt "), 4) &&
		    apple_pmp_smc_read_flt_milli(smc, SMC_KEY(mlMS), 100000, &val) &&
		    val >= pmp_thermal.smc_skin_low_mc + 500 && val <= 45000)
			pmp_thermal.smc_skin_high_mc = val;
		/* Secondary SMC hotspot/vent/chassis thermal ramp thresholds */
		if (apple_pmp_smc_key_is(smc, SMC_KEY(mlmH), _SMC_KEY("flt "), 4) &&
		    apple_pmp_smc_read_flt_milli(smc, SMC_KEY(mlmH), 100000, &val))
			pmp_thermal.smc_hot_low_mc = val;
		if (apple_pmp_smc_key_is(smc, SMC_KEY(mlMH), _SMC_KEY("flt "), 4) &&
		    apple_pmp_smc_read_flt_milli(smc, SMC_KEY(mlMH), 100000, &val))
			pmp_thermal.smc_hot_high_mc = val;
		if (apple_pmp_smc_key_is(smc, SMC_KEY(mlmV), _SMC_KEY("flt "), 4) &&
		    apple_pmp_smc_read_flt_milli(smc, SMC_KEY(mlmV), 100000, &val))
			pmp_thermal.smc_vent_low_mc = val;
		if (apple_pmp_smc_key_is(smc, SMC_KEY(mlMV), _SMC_KEY("flt "), 4) &&
		    apple_pmp_smc_read_flt_milli(smc, SMC_KEY(mlMV), 100000, &val))
			pmp_thermal.smc_vent_high_mc = val;
		if (apple_pmp_smc_key_is(smc, SMC_KEY(mlmM), _SMC_KEY("flt "), 4) &&
		    apple_pmp_smc_read_flt_milli(smc, SMC_KEY(mlmM), 100000, &val))
			pmp_thermal.smc_max_low_mc = val;
		if (apple_pmp_smc_key_is(smc, SMC_KEY(mlMM), _SMC_KEY("flt "), 4) &&
		    apple_pmp_smc_read_flt_milli(smc, SMC_KEY(mlMM), 100000, &val))
			pmp_thermal.smc_max_high_mc = val;
		pmp_thermal.validated_smc_gen = smc->bind_gen;
	}
	for (i = 0; i < ARRAY_SIZE(apple_pmp_power_keys); i++) {
		__le32 bits;
		int bytes;

		bytes = apple_smc_read(smc, apple_pmp_power_keys[i], &bits,
				       sizeof(bits));
		if (bytes != sizeof(bits)) {
			pmp_thermal.validated_smc_gen = 0;
			ret = bytes < 0 ? bytes : -EIO;
			goto out;
		}
		if (!apple_pmp_power_decode(le32_to_cpu(bits), &mw[i])) {
			pmp_thermal.validated_smc_gen = 0;
			ret = -ERANGE;
			goto out;
		}
	}

	th->skin_low_mc = pmp_thermal.smc_skin_low_mc;
	th->skin_high_mc = pmp_thermal.smc_skin_high_mc;
	if (pmp_thermal.smc_has_tvs0 || pmp_thermal.smc_has_tvs1) {
		unsigned int s0 = 0, s1 = 0;
		bool v0 = pmp_thermal.smc_has_tvs0 &&
			  apple_pmp_smc_read_flt_milli(smc, SMC_KEY(TVS0), 120000, &s0) &&
			  s0 >= 1000;
		bool v1 = pmp_thermal.smc_has_tvs1 &&
			  apple_pmp_smc_read_flt_milli(smc, SMC_KEY(TVS1), 120000, &s1) &&
			  s1 >= 1000;

		if (v0 || v1) {
			th->skin_valid = true;
			th->skin_mc = max(v0 ? s0 : 0U, v1 ? s1 : 0U);
		}
	}
	if (pmp_thermal.smc_has_mspm || pmp_thermal.smc_has_msp0 ||
	    pmp_thermal.smc_has_msp1 || pmp_thermal.smc_has_msp2 ||
	    pmp_thermal.smc_has_mlmx) {
		unsigned int budget = 0, b_min = 0;

		if (pmp_thermal.smc_has_mspm &&
		    apple_pmp_smc_read_flt_milli(smc, SMC_KEY(msPm), 200000, &budget))
			b_min = budget;
		if (pmp_thermal.smc_has_msp0 &&
		    apple_pmp_smc_read_flt_milli(smc, SMC_KEY(msP0), 200000, &budget)) {
			WRITE_ONCE(pmp_thermal.smc_msp_mw[0], budget);
			if (budget >= 3000 && (!b_min || budget < b_min))
				b_min = budget;
		}
		if (pmp_thermal.smc_has_msp1 &&
		    apple_pmp_smc_read_flt_milli(smc, SMC_KEY(msP1), 200000, &budget)) {
			WRITE_ONCE(pmp_thermal.smc_msp_mw[1], budget);
			if (budget >= 3000 && (!b_min || budget < b_min))
				b_min = budget;
		}
		if (pmp_thermal.smc_has_msp2 &&
		    apple_pmp_smc_read_flt_milli(smc, SMC_KEY(msP2), 200000, &budget)) {
			WRITE_ONCE(pmp_thermal.smc_msp_mw[2], budget);
			if (budget >= 3000 && (!b_min || budget < b_min))
				b_min = budget;
		}
		if (pmp_thermal.smc_has_mlmx &&
		    apple_pmp_smc_read_flt_milli(smc, SMC_KEY(mlmx), 200000, &budget)) {
			WRITE_ONCE(pmp_thermal.smc_mlmx_mw, budget);
			if (budget >= 3000 && (!b_min || budget < b_min))
				b_min = budget;
		}
		if (b_min) {
			th->smc_budget_valid = true;
			th->smc_budget_mw = b_min;
		}
	}
	if (pmp_thermal.smc_has_mtpl) {
		s32 tpl = 0;

		if (!apple_smc_read_s32(smc, SMC_KEY(mTPL), &tpl) && tpl >= 0 && tpl <= 4)
			th->tpl = tpl;
	}
	if (pmp_thermal.smc_has_pmvc) {
		unsigned int pmvc_mw = 0;

		if (apple_pmp_smc_read_flt_milli(smc, SMC_KEY(PMVC), 75000, &pmvc_mw)) {
			th->pkg_valid = true;
			th->pkg_mw = pmvc_mw;
		}
	}
	if (pmp_thermal.smc_has_pbat) {
		unsigned int v = 0;

		if (apple_pmp_smc_read_flt_milli(smc, SMC_KEY(PBAT), 200000, &v))
			WRITE_ONCE(pmp_thermal.smc_pbat_mw, v);
	}
	if (pmp_thermal.smc_has_phpb) {
		unsigned int v = 0;

		if (apple_pmp_smc_read_flt_milli(smc, SMC_KEY(PHPB), 500000, &v))
			WRITE_ONCE(pmp_thermal.smc_phpb_mw, v);
	}
	if (pmp_thermal.smc_has_phpm) {
		unsigned int v = 0;

		if (apple_pmp_smc_read_flt_milli(smc, SMC_KEY(PHPM), 500000, &v))
			WRITE_ONCE(pmp_thermal.smc_phpm_mw, v);
	}
	if (pmp_thermal.smc_has_phps) {
		unsigned int v = 0;

		if (apple_pmp_smc_read_flt_milli(smc, SMC_KEY(PHPS), 500000, &v))
			WRITE_ONCE(pmp_thermal.smc_phps_mw, v);
	}
	/*
	 * Prefer unified macsmc-power battery telemetry (includes cached
	 * 15-point BR00..BR14 RaTable, BITV cutoff, BR1W..BR3W, and BCMW);
	 * fall back to direct SMC reads if macsmc-power is not bound yet.
	 */
	{
		struct macsmc_battery_telemetry bt;

		if (!macsmc_battery_get_telemetry(&bt)) {
			WRITE_ONCE(pmp_thermal.batt_on_ac, bt.on_ac);
			if (bt.num_cells >= 1 && bt.num_cells <= MACSMC_BATT_MAX_CELLS)
				WRITE_ONCE(pmp_thermal.power.cfg.battery_cells, bt.num_cells);
			if (bt.soc_pct >= 0 && bt.soc_pct <= 100)
				WRITE_ONCE(pmp_thermal.batt_soc_pct, bt.soc_pct);
			WRITE_ONCE(pmp_thermal.batt_temp_dc, bt.temp_dc);
			if (bt.pack_mv)
				WRITE_ONCE(pmp_thermal.batt_smc_mv, bt.pack_mv);
			if (bt.pack_r_mohm >= 30 && bt.pack_r_mohm <= 3600) {
				unsigned int r_pack = bt.pack_r_mohm +
						      APPLE_PMP_BATT_TRACE_R_MOHM;

				WRITE_ONCE(pmp_thermal.batt_smc_r_mohm,
					   clamp(r_pack, (unsigned int)APPLE_PMP_BATT_MIN_R_MOHM,
						 (unsigned int)(APPLE_PMP_BATT_MAX_R_MOHM * 2U)));
			}
			if (bt.cell_min_mv >= 2500 && bt.cell_min_mv <= 4600)
				WRITE_ONCE(pmp_thermal.batt_cell_min_mv, bt.cell_min_mv);
			if (bt.vcut_mv >= 7500 && bt.vcut_mv <= 25000)
				WRITE_ONCE(pmp_thermal.batt_vcut_mv, bt.vcut_mv);
			WRITE_ONCE(pmp_thermal.batt_upo_count, bt.upo_count);
			WRITE_ONCE(pmp_thermal.batt_upo_flags, bt.upo_flags);
			WRITE_ONCE(pmp_thermal.batt_upo_status, bt.upo_status);
			WRITE_ONCE(pmp_thermal.batt_upo_thresh, bt.upo_thresh);
			WRITE_ONCE(pmp_thermal.batt_btrs_pct,
				   (bt.btrs_pct > 0 && bt.btrs_pct <= 100) ? bt.btrs_pct : 100U);
			if (bt.ra_table_valid) {
				memcpy(pmp_thermal.batt_ra_table, bt.ra_table_mohm,
				       sizeof(pmp_thermal.batt_ra_table));
				WRITE_ONCE(pmp_thermal.batt_ra_valid, true);
			}
			ret = 0;
			goto out;
		}
	}
	if (pmp_thermal.smc_has_chis) {
		u32 chis = 1;

		if (!apple_smc_read_u32(smc, SMC_KEY(CHIS), &chis))
			WRITE_ONCE(pmp_thermal.batt_on_ac, chis != 0);
	}
	if (pmp_thermal.smc_has_buic) {
		u8 buic = 100;

		if (!apple_smc_read_u8(smc, SMC_KEY(BUIC), &buic) && buic <= 100)
			WRITE_ONCE(pmp_thermal.batt_soc_pct, (int)buic);
	}
	if (pmp_thermal.smc_has_tb0t) {
		unsigned int tb0t_mc = 0;

		if (apple_pmp_smc_read_flt_milli(smc, SMC_KEY(TB0T), 90000, &tb0t_mc))
			WRITE_ONCE(pmp_thermal.batt_temp_dc, (int)(tb0t_mc / 100U));
	} else if (pmp_thermal.smc_has_b0at) {
		u16 b0at = 2981;

		/* B0AT is 0.1 Kelvin (2999 = 299.9 K = 26.8 C) */
		if (!apple_smc_read_u16(smc, SMC_KEY(B0AT), &b0at) &&
		    b0at >= 2431 && b0at <= 3631)
			WRITE_ONCE(pmp_thermal.batt_temp_dc, (int)b0at - 2731);
	}
	if (pmp_thermal.smc_has_b0av) {
		u16 b0av = 0;

		if (!apple_smc_read_u16(smc, SMC_KEY(B0AV), &b0av))
			WRITE_ONCE(pmp_thermal.batt_smc_mv, (unsigned int)b0av);
	}
	/*
	 * 3S pack cell WeightedRa resistance: sum BR1W + BR2W + BR3W (mOhm)
	 * plus ~60 mOhm MOSFET/PCB/connector trace (fallback 3 * BR0W + 60).
	 */
	if (pmp_thermal.smc_has_br1w && pmp_thermal.smc_has_br2w &&
	    pmp_thermal.smc_has_br3w) {
		u16 r1 = 0, r2 = 0, r3 = 0;

		if (!apple_smc_read_u16(smc, SMC_KEY(BR1W), &r1) &&
		    !apple_smc_read_u16(smc, SMC_KEY(BR2W), &r2) &&
		    !apple_smc_read_u16(smc, SMC_KEY(BR3W), &r3) &&
		    r1 >= 10 && r1 <= 800 && r2 >= 10 && r2 <= 800 &&
		    r3 >= 10 && r3 <= 800) {
			unsigned int r_pack = (unsigned int)r1 + r2 + r3 +
					      APPLE_PMP_BATT_TRACE_R_MOHM;

			WRITE_ONCE(pmp_thermal.batt_smc_r_mohm,
				   clamp(r_pack, (unsigned int)APPLE_PMP_BATT_MIN_R_MOHM,
					 (unsigned int)APPLE_PMP_BATT_MAX_R_MOHM));
		}
	} else if (pmp_thermal.smc_has_br0w) {
		u16 r0 = 0;

		if (!apple_smc_read_u16(smc, SMC_KEY(BR0W), &r0) &&
		    r0 >= 10 && r0 <= 800) {
			unsigned int r_pack = (unsigned int)r0 * 3U +
					      APPLE_PMP_BATT_TRACE_R_MOHM;

			WRITE_ONCE(pmp_thermal.batt_smc_r_mohm,
				   clamp(r_pack, (unsigned int)APPLE_PMP_BATT_MIN_R_MOHM,
					 (unsigned int)APPLE_PMP_BATT_MAX_R_MOHM));
		}
	}
	if (pmp_thermal.smc_has_bcmw) {
		u16 bcmw = 0;

		if (!apple_smc_read_u16(smc, SMC_KEY(BCMW), &bcmw) &&
		    bcmw >= 2500 && bcmw <= 4600)
			WRITE_ONCE(pmp_thermal.batt_cell_min_mv, (unsigned int)bcmw);
	}
	if (pmp_thermal.smc_has_upoc) {
		u16 upoc = 0;

		if (!apple_smc_read_u16(smc, SMC_KEY(UPOC), &upoc))
			WRITE_ONCE(pmp_thermal.batt_upo_count, (unsigned int)upoc);
	}
	if (pmp_thermal.smc_has_upof) {
		u8 upof = 0;

		if (!apple_smc_read_u8(smc, SMC_KEY(UPOF), &upof))
			WRITE_ONCE(pmp_thermal.batt_upo_flags, (unsigned int)upof);
	}
	ret = 0;
out:
	device_unlock(dev);
	put_device(dev);
	return ret;
}

#define APPLE_PMP_SCHED_TELEM_VERSION	2U

struct apple_pmp_sched_telem {
	u32 version;
	u32 nr_pcores;
	u32 nr_clusters;
	u32 p_mw;
	u32 e_mw;
	u32 gpu_mw;
	u32 pkg_mw;
	u32 util_mw;
	u32 bg_mw;
	u32 skin_mc;
	u32 rec_p_cores;
	u32 low_power;
	u32 high_e;
	u32 pcore_mw[APPLE_PMP_MAX_PCORES];
};

/*
 * Kernel-direct 4 ms telemetry push hook for sched_ext (scx_apple_clpc BPF fentry).
 * Kept global, noinline, and barrier-guarded so BTF + ftrace always expose it
 * while costing a single nop+ret when no BPF trampoline is attached.
 */
noinline void apple_pmp_sched_telem_push(const void *data, u32 size);
noinline void apple_pmp_sched_telem_push(const void *data, u32 size)
{
	/*
	 * Pin both arguments in registers and keep the caller's stack payload
	 * live in memory so Clang/GCC interprocedural dead-arg / dead-store
	 * elimination never drops x0/w1 or struct initialization at call sites.
	 */
	asm volatile("" : : "r"(data), "r"(size) : "memory");
}
EXPORT_SYMBOL_GPL(apple_pmp_sched_telem_push);

static void apple_pmp_fill_sched_telem_locked(struct apple_pmp_sched_telem *out,
					      bool low_power)
{
	struct apple_pmp_power_policy *p = &pmp_thermal.power;
	unsigned int i, n = min_t(unsigned int, pmp_thermal.nr_pcores ?: 4U,
				  APPLE_PMP_MAX_PCORES);

	memset(out, 0, sizeof(*out));
	out->version = APPLE_PMP_SCHED_TELEM_VERSION;
	out->nr_pcores = n;
	out->nr_clusters = pmp_thermal.nr_clusters;
	out->p_mw = pmp_thermal.hw_energy_active ?
		    pmp_thermal.hw_mw[0] : pmp_thermal.rail_mw[0];
	out->e_mw = pmp_thermal.hw_energy_active ?
		    pmp_thermal.hw_mw[1] : pmp_thermal.rail_mw[1];
	out->gpu_mw = pmp_thermal.hw_energy_active ?
		      pmp_thermal.hw_mw[2] : pmp_thermal.rail_mw[2];
	out->pkg_mw = p->ptd_budget_mw ?: (u32)max(p->allowed_mw, 0);
	out->util_mw = READ_ONCE(pmp_thermal.smc_util_mw);
	out->bg_mw = READ_ONCE(pmp_thermal.smc_bg_mw);
	out->skin_mc = (u32)max(p->skin_mc, 0);
	out->rec_p_cores = p->rec_p_cores ?: n;
	out->low_power = low_power ? 1U : 0U;
	out->high_e = p->high_e ? 1U : 0U;
	for (i = 0; i < n; i++)
		out->pcore_mw[i] = pmp_thermal.hw_pcore_mw[i];
}

static int apple_pmp_guard(unsigned int level);

/*
 * Soft thermal display backlight ceiling on apple-panel-bl. Never fights user
 * dimming; saves user brightness on entry and restores on cooldown only if the
 * user did not manually move brightness away from our applied cap.
 */
static void apple_pmp_apply_backlight_cap(unsigned int cap_pct)
{
#if IS_REACHABLE(CONFIG_BACKLIGHT_CLASS_DEVICE)
	struct backlight_device *bd;
	int cur, max_bl, cap_val;

	cap_pct = clamp_t(unsigned int, cap_pct, 50U, 100U);
	if (cap_pct == 100U && !pmp_thermal.bl_cap_active) {
		pmp_thermal.applied_bl_cap_pct = 100U;
		return;
	}

	bd = backlight_device_get_by_name("apple-panel-bl");
	if (!bd) {
		pmp_thermal.applied_bl_cap_pct = 100U;
		pmp_thermal.bl_cap_active = false;
		return;
	}

	max_bl = bd->props.max_brightness;
	cur = bd->props.brightness;
	if (max_bl <= 0) {
		put_device(&bd->dev);
		return;
	}

	if (cap_pct >= 100U) {
		if (pmp_thermal.bl_cap_active &&
		    cur == pmp_thermal.bl_applied_brightness &&
		    pmp_thermal.bl_saved_brightness > cur) {
			backlight_device_set_brightness(bd,
				min(pmp_thermal.bl_saved_brightness, max_bl));
		}
		pmp_thermal.bl_cap_active = false;
		pmp_thermal.applied_bl_cap_pct = 100U;
		put_device(&bd->dev);
		return;
	}

	cap_val = max(1, (max_bl * (int)cap_pct) / 100);
	if (!pmp_thermal.bl_cap_active) {
		pmp_thermal.bl_saved_brightness = cur;
		pmp_thermal.bl_cap_active = true;
	} else if (cur < pmp_thermal.bl_applied_brightness) {
		/* User dimmed below our cap: remember their new lower level */
		pmp_thermal.bl_saved_brightness = cur;
	}

	if (cur > cap_val) {
		backlight_device_set_brightness(bd, cap_val);
		pmp_thermal.bl_applied_brightness = cap_val;
	} else {
		pmp_thermal.bl_applied_brightness = cur;
	}
	pmp_thermal.applied_bl_cap_pct = cap_pct;
	put_device(&bd->dev);
#else
	pmp_thermal.applied_bl_cap_pct = 100U;
	pmp_thermal.bl_cap_active = false;
#endif
}

static void apple_pmp_parse_ppm_budgets(const struct apple_pmp_smc_budget *ppm_b,
					struct apple_pmp_smc_thermal *smc_th,
					unsigned int *dram_mw_out,
					bool *dram_th_out)
{
	/* 1s slow thermal budgets (PackageLimiter::update1s) */
	unsigned int slow_cands[] = {
		ppm_b->pkg_mw, ppm_b->smc_power_mw,
		ppm_b->dram_th1_mw, ppm_b->hipmode_mw,
	};
	/* 100ms fast budgets (PackageLimiter::update100ms) */
	unsigned int fast_cands[] = {
		ppm_b->voltreg_mw, ppm_b->dram_th2_mw,
		ppm_b->dram_ce_mw, ppm_b->pwrmode_mw,
	};
	unsigned int dram_cands[] = {
		ppm_b->dram_th1_mw, ppm_b->dram_th2_mw,
		ppm_b->dram_ce_mw,
	};
	unsigned int i, best_slow = 0, best_fast = 0, dram_mw = 0;

	for (i = 0; i < ARRAY_SIZE(slow_cands); i++) {
		if (slow_cands[i] >= 3000 &&
		    slow_cands[i] < APPLE_PMP_SMC_UNCAPPED_MW &&
		    (!best_slow || slow_cands[i] < best_slow))
			best_slow = slow_cands[i];
	}
	for (i = 0; i < ARRAY_SIZE(fast_cands); i++) {
		if (fast_cands[i] >= 3000 &&
		    fast_cands[i] < APPLE_PMP_SMC_UNCAPPED_MW &&
		    (!best_fast || fast_cands[i] < best_fast))
			best_fast = fast_cands[i];
	}
	for (i = 0; i < ARRAY_SIZE(dram_cands); i++) {
		if (dram_cands[i] >= 3000 &&
		    dram_cands[i] < APPLE_PMP_SMC_UNCAPPED_MW &&
		    (!dram_mw || dram_cands[i] < dram_mw))
			dram_mw = dram_cands[i];
	}
	if (best_slow) {
		smc_th->ptd_budget_valid = true;
		smc_th->ptd_budget_mw = best_slow;
	}
	if (best_fast) {
		smc_th->ptd_fast_budget_valid = true;
		smc_th->ptd_fast_budget_mw = best_fast;
		if (!smc_th->ptd_budget_valid) {
			smc_th->ptd_budget_valid = true;
			smc_th->ptd_budget_mw = best_fast;
		}
	}
	WRITE_ONCE(pmp_thermal.smc_util_mw, ppm_b->util_mw);
	WRITE_ONCE(pmp_thermal.smc_bg_mw, ppm_b->bg_mw);
	smc_th->ptd_camfloor_mw = ppm_b->camfloor_mw;
	if (dram_mw_out)
		*dram_mw_out = dram_mw;
	if (dram_th_out)
		*dram_th_out = dram_mw >= 3000 && dram_mw < 60000;
}

/* SMC transactions never run in the 5 ms raw-protection worker or while its
 * mutex is held. A stalled SMC read expires both CPU/GPU budgets independently.
 */
static void apple_pmp_power_work(struct work_struct *work)
{
	struct apple_pmp_power_policy *p = &pmp_thermal.power;
	struct apple_pmp_smc_thermal smc_th;
	unsigned int mw[3] = {}, active = BIT(0) | BIT(1), ptd_mw = 0;
	unsigned int next_poll_ms = APPLE_PMP_POWER_POLL_MS;
	unsigned int clpc_gpu_cap_mw = 0, clpc_gpu_cap_lvl = 0;
	unsigned int raw_gpu_mw = apple_clpc_get_gpu_power_mw();
	bool low_power = apple_clpc_is_low_power();
	unsigned int dram_mw = 0;
	unsigned int dcs_cap = APPLE_PMP_T8132_DCS_MAX_STATE;
	unsigned int soc_cap = APPLE_PMP_T8132_SOC_MAX_STATE;
	bool hard_dcs_cap = false;
	bool dram_th = false;
	unsigned int ane_duty = 1000U;
	bool want_chg_th = false;
	unsigned int want_bl_cap = 100U;
	struct apple_pmp_sched_telem sched_telem;
	/* Tag the read before sleeping in SMC. A replacement consumer must wait
	 * for a read started in its own epoch, even if detach/attach was brief.
	 */
	u64 epoch = apple_pmp_gpu_epoch(pmp_thermal.sensors);
	bool dark = false, zero = false, held = false, start = false;
	u64 now;
	int ret;

	ret = apple_pmp_power_read_rails(mw, &smc_th);
	if (!ret) {
		struct apple_pmp_smc_budget ppm_b;

		if (!apple_pmp_report_read_smc_budget(&ppm_b) && ppm_b.valid)
			apple_pmp_parse_ppm_budgets(&ppm_b, &smc_th, &dram_mw, &dram_th);
		if (!smc_th.ptd_budget_valid &&
		    !apple_aon_ptd_read_power_budget_mw(&ptd_mw) && ptd_mw >= 3000) {
			smc_th.ptd_budget_valid = true;
			smc_th.ptd_budget_mw = ptd_mw;
		}
	}
	/* The running reader cannot read zero on both CPU rails. A firmware
	 * reset/all-zero image must not refill the energy bucket; an idle
	 * system may still draw well under 0.1 W on all three rails.
	 */
	if (!ret && !mw[0] && !mw[1]) {
		pmp_thermal.validated_smc_gen = 0;
		zero = true;
		ret = -ENODATA;
	}
	/* Clock under the lock: a raw sample published while the SMC reads ran
	 * must not make the unsigned age below wrap into a false -EAGAIN.
	 */
	mutex_lock(&pmp_thermal.lock);
	now = ktime_get_ns();
	/*
	 * Every sensor dark (-ENODATA) is not a telemetry fault: the clusters are
	 * powered down, the rails were read, and the thermal guard already holds
	 * the floor for that sample. Skip this budget sample instead of resetting
	 * every budget to full restriction, which then releases one step per
	 * second and keeps a CPU that just woke up near its minimum for tens of
	 * seconds. The GPU gets full protection for the dark sample instead.
	 * A dark span longer than APPLE_PMP_POWER_STALE_NS still fails closed:
	 * the guard and the GPU treat the budget as stale, and the first
	 * sample after the span takes the policy's gap path.
	 */
	if (!ret && pmp_thermal.enabled && pmp_thermal.cached_error == -ENODATA &&
	    now - pmp_thermal.cooling.last_ns <= 500000000ULL)
		dark = true;
	else if (!ret && (!pmp_thermal.enabled || pmp_thermal.cached_error ||
			  now - pmp_thermal.cooling.last_ns > 500000000ULL))
		ret = -EAGAIN;
	pmp_thermal.power_error = ret;
	if (!ret)
		memcpy(pmp_thermal.rail_mw, mw, sizeof(mw));
	if (pmp_thermal.gpu_epoch != epoch) {
		pmp_thermal.gpu_epoch = epoch;
		pmp_thermal.gpu_published = false;
		p->level[2] = 8;
	}
	if (epoch)
		active |= BIT(2);
	apple_pmp_power_set_active(p, active);
	if (dark) {
		/*
		 * Nothing else restricts the GPU's budget while the sensors are
		 * dark: a zero publication selects full protection, and the next
		 * real budget sample republishes its level at once. On fan-cooled
		 * boards there is no temperature-driven energy budget, so keep
		 * rail freshness and hwmon totals current while dark instead of
		 * turning a >2 s dark span into a fault clamp on wake.
		 */
		if (p->unbudgeted)
			apple_pmp_power_dark(p, now, mw);
		pmp_thermal.gpu_published = false;
		apple_pmp_gpu_publish(pmp_thermal.sensors, epoch, 8, 0);
	} else {
		bool pub;

		/*
		 * With a fresh valid die sample the guard is live, so a zero CPU
		 * rail image is a missing rail sample: apple_pmp_power_missing()
		 * holds it on unbudgeted boards for at most the gap window.
		 */
		if (zero && pmp_thermal.enabled && !pmp_thermal.cached_error &&
		    now - pmp_thermal.cooling.last_ns <= 500000000ULL) {
			start = !p->zero_ns;
			held = apple_pmp_power_missing(p, now);
		} else {
			p->low_power_mode = low_power;
			apple_pmp_power_sample_smc(p, now, mw,
						   pmp_thermal.cached_mc,
						   ret, &smc_th);
		}
		pub = (active & BIT(2)) && p->last_ns &&
		      (!held || pmp_thermal.gpu_published);
		pmp_thermal.gpu_published = pub;
		apple_pmp_gpu_publish(pmp_thermal.sensors, epoch,
				      pub ? max(p->level[2], pmp_thermal.guard_level) : 8,
				      pub ? p->last_ns : 0);
			if (!ret && !held && !p->fault) {
			u64 dt_ms = pmp_thermal.clpc_last_ns ?
				    min_t(u64, div_u64(now - pmp_thermal.clpc_last_ns, 1000000ULL),
					  5000ULL) : 500ULL;
			u32 pkg_mw = max(p->pkg_rail_mw > 0 ? p->pkg_rail_mw : p->total_mw, 0);
			u32 cpu_mw = pmp_thermal.hw_energy_active ?
				     (pmp_thermal.hw_mw[0] + pmp_thermal.hw_mw[1]) :
				     (mw[0] + mw[1]);
			struct apple_pmp_clpc_telemetry clpc_tel;

			/* Smoothly calibrate fast GPU power against SMC PP1b */
			if (raw_gpu_mw >= 500 && mw[2] >= 500) {
				unsigned int ratio = clamp_t(unsigned int,
							     (mw[2] << 10) / raw_gpu_mw,
							     512U, 2048U);
				unsigned int cal = pmp_thermal.gpu_cal_q10 ?: 1024U;

				pmp_thermal.gpu_cal_q10 =
					(unsigned int)((int)cal + ((int)ratio - (int)cal) / 4);
				pmp_thermal.gpu_fast_seen = true;
			}
			/* Smoothly calibrate 12 ms PTD SoC energy against SMC PMVC - compute */
			if (pmp_thermal.soc_nrg_raw_mw >= 200 && p->soc_other_mw >= 200) {
				unsigned int ratio = clamp_t(unsigned int,
							     ((unsigned int)p->soc_other_mw << 10) /
							     pmp_thermal.soc_nrg_raw_mw,
							     256U, 4096U);
				unsigned int cal = pmp_thermal.soc_nrg_cal_q10 ?: 1024U;

				pmp_thermal.soc_nrg_cal_q10 =
					(unsigned int)((int)cal + ((int)ratio - (int)cal) / 4);
			}

			if (!pmp_thermal.clpc_last_ns) {
				pmp_thermal.clpc_pkg_1s_mw = pkg_mw;
				pmp_thermal.clpc_pkg_100ms_mw = pkg_mw;
				pmp_thermal.clpc_cpu_1s_mw = cpu_mw;
				pmp_thermal.clpc_cpu_100ms_mw = cpu_mw;
			} else if (p->clpc_pi_active && pmp_thermal.hw_energy_active) {
				/* Use the 12 ms hardware-filtered PackageLimiter averages directly */
				pmp_thermal.clpc_pkg_1s_mw = max(p->pkg_avg_mw, 0);
				pmp_thermal.clpc_pkg_100ms_mw = max(p->pkg_lp_mw, 0);
				pmp_thermal.clpc_cpu_1s_mw = max(p->cpu_avg_mw, 0);
				pmp_thermal.clpc_cpu_100ms_mw = cpu_mw;
			} else {
				/* J713 ADT: pkg-avg-limiter-input-tc=900 ms, lowpeak=60 ms */
				pmp_thermal.clpc_pkg_1s_mw =
					(u32)((s64)pmp_thermal.clpc_pkg_1s_mw +
					      div64_s64(((s64)pkg_mw - pmp_thermal.clpc_pkg_1s_mw) *
							(s64)dt_ms, (s64)(900ULL + dt_ms)));
				pmp_thermal.clpc_pkg_100ms_mw =
					(u32)((s64)pmp_thermal.clpc_pkg_100ms_mw +
					      div64_s64(((s64)pkg_mw - pmp_thermal.clpc_pkg_100ms_mw) *
							(s64)dt_ms, (s64)(60ULL + dt_ms)));
				pmp_thermal.clpc_cpu_1s_mw =
					(u32)((s64)pmp_thermal.clpc_cpu_1s_mw +
					      div64_s64(((s64)cpu_mw - pmp_thermal.clpc_cpu_1s_mw) *
							(s64)dt_ms, (s64)(900ULL + dt_ms)));
				pmp_thermal.clpc_cpu_100ms_mw =
					(u32)((s64)pmp_thermal.clpc_cpu_100ms_mw +
					      div64_s64(((s64)cpu_mw - pmp_thermal.clpc_cpu_100ms_mw) *
							(s64)dt_ms, (s64)(60ULL + dt_ms)));
			}
			pmp_thermal.clpc_last_ns = now;
			clpc_tel.pkg_1s_mw = pmp_thermal.clpc_pkg_1s_mw;
			clpc_tel.pkg_100ms_mw = pmp_thermal.clpc_pkg_100ms_mw;
			clpc_tel.cpu_1s_mw = pmp_thermal.clpc_cpu_1s_mw;
			clpc_tel.cpu_100ms_mw = pmp_thermal.clpc_cpu_100ms_mw;
			clpc_tel.pkg_limit_mw = max(p->allowed_mw, 0);
			apple_pmp_report_write_clpc_telemetry(&clpc_tel);
		}
		if (p->clpc_pi_active && pmp_thermal.ready && pmp_thermal.enabled)
			apple_pmp_guard(pmp_thermal.guard_level);
		pmp_thermal.dram_budget_mw = dram_mw;
		pmp_thermal.dram_throttled = dram_th;
		apple_pmp_mem_fabric_step(p, APPLE_PMP_POWER_POLL_MS,
					  mw[0] + mw[1] + mw[2],
					  pmp_thermal.dpe_dram_mw,
					  pmp_thermal.dpe_fabric_mw,
					  dram_mw);
		apple_pmp_ane_limiter_step(p, APPLE_PMP_POWER_POLL_MS,
					   pmp_thermal.dpe_ane_mw ?:
					   (pmp_thermal.ane_util_permille * 3U),
					   dram_th);
		apple_pmp_thermal_mitigator_step(p,
						 READ_ONCE(pmp_thermal.batt_on_ac),
						 p->skin_mc, p->tpl,
						 READ_ONCE(pmp_thermal.batt_soc_pct));
		dcs_cap = p->dcs_cap_state;
		soc_cap = p->soc_cap_state;
		hard_dcs_cap = dram_th ||
			       (p->clpc_pi_active && p->mem_spl_effort < 500000);
		ane_duty = p->ane_duty_permille;
		want_chg_th = READ_ONCE(enable_thermal_charger_limit) &&
			      !p->unbudgeted && p->thermal_chg_throttled;
		want_bl_cap = (READ_ONCE(enable_thermal_backlight_cap) && !p->unbudgeted) ?
			      p->thermal_bl_cap_pct : 100U;
		if (p->clpc_pi_active) {
			if (p->fault) {
				clpc_gpu_cap_mw = 1500;
				clpc_gpu_cap_lvl = 8;
			} else if (p->gpu_limit_mw > 0 &&
				   p->gpu_limit_mw < APPLE_PMP_CLPC_GPU_MAX_MW) {
				clpc_gpu_cap_mw = (unsigned int)p->gpu_limit_mw;
				clpc_gpu_cap_lvl = p->level[2];
			}
		}
		/* Keep SMC anchor at 500 ms when 12 ms hardware energy loop is running */
		if (!pmp_thermal.hw_energy_active && p->clpc_pi_active && !p->fault &&
		    (p->pkg_rail_mw >= 1500 || p->total_mw >= 1500 ||
		     p->allowed_mw < 60000 || p->pkg_effort < APPLE_PMP_EFFORT_ONE))
			next_poll_ms = APPLE_PMP_POWER_ACTIVE_POLL_MS;
	}
	pr_debug("apple-pmp-thermal: power ns=%llu mc=%ld p_mw=%u e_mw=%u gpu_mw=%u total_mw=%d sustainable_mw=%d allowed_mw=%d credit_mj=%lld p_level=%u e_level=%u gpu_level=%u error=%d\n",
		now, pmp_thermal.cached_mc, mw[0], mw[1], mw[2], p->total_mw,
		p->sustainable_mw, p->allowed_mw, p->credit_mj,
		p->level[0], p->level[1], p->level[2], ret);
	apple_pmp_fill_sched_telem_locked(&sched_telem, low_power);
	mutex_unlock(&pmp_thermal.lock);
	apple_pmp_sched_telem_push(&sched_telem, sizeof(sched_telem));
	apple_clpc_set_thermal_gpu_cap(clpc_gpu_cap_mw, clpc_gpu_cap_lvl);
	apple_clpc_set_mem_fabric_limits(dcs_cap, soc_cap, hard_dcs_cap);
	apple_clpc_set_ane_duty_permille(ane_duty);
	if (want_chg_th != pmp_thermal.applied_chg_throttle) {
		if (!macsmc_power_set_thermal_charge_limit(want_chg_th))
			pmp_thermal.applied_chg_throttle = want_chg_th;
	}
	if (want_bl_cap != pmp_thermal.applied_bl_cap_pct ||
	    (want_bl_cap < 100U && pmp_thermal.bl_cap_active))
		apple_pmp_apply_backlight_cap(want_bl_cap);
	/*
	 * Abbey PMU firmware mailbox control (AppleBTMAONPMUAgent::configSampling
	 * / updateVthresold): runs in sleepable workqueue outside pmp_thermal.lock.
	 * On J713, EDT /btm omits config-auto-rate-change-flag and /ppm omits
	 * function-btm-vthr, so macOS never sends opcodes 0x04/0x05 (Abbey J713
	 * firmware replies 0x03) and Abbey streams IFtb + 0mtb/1mtb autonomously.
	 */
	if (apple_pmu_fw_available()) {
		bool do_rate = READ_ONCE(enable_btm_pmu) || apple_pmu_fw_supports_auto_rate();
		bool do_vthr = READ_ONCE(enable_btm_pmu) || apple_pmu_fw_supports_vdd_droop();

		if (do_rate) {
			bool on_ac = READ_ONCE(pmp_thermal.batt_on_ac);
			u16 want_rate = (!on_ac || (mw[0] + mw[1] + mw[2] >= 3000)) ? 1 : 10;

			if (want_rate != pmp_thermal.btm_rate_ms &&
			    !apple_pmu_fw_set_cpms_rate(want_rate))
				pmp_thermal.btm_rate_ms = want_rate;
		}
		if (do_vthr) {
			unsigned int cells = READ_ONCE(pmp_thermal.power.cfg.battery_cells) ?: 3U;
			u32 vcut = READ_ONCE(pmp_thermal.batt_vcut_mv);
			u32 floor_mv = cells * 3100U;
			u32 want_droop = clamp_t(u32, vcut ? (vcut + cells * 100U) : floor_mv,
						 cells * 2700U, cells * 4000U);

			if (want_droop != pmp_thermal.btm_droop_mv &&
			    !apple_pmu_fw_set_vdd_droop_mv(want_droop))
				pmp_thermal.btm_droop_mv = want_droop;
		}
	}
	if (held && start)
		pr_info_ratelimited("apple-pmp-thermal: CPU rails read zero; holding the last power sample\n");
	else if (ret && !held)
		pr_warn_ratelimited("apple-pmp-thermal: power telemetry error %d, retaining minimum CPU/GPU ceilings\n",
				    ret);
	queue_delayed_work(system_dfl_wq, &pmp_thermal.power_work,
			   msecs_to_jiffies(next_poll_ms));
}

static unsigned int apple_pmp_acc_delta_mw(u64 prev, u64 cur, u64 dt_ns, u32 pj)
{
	u64 delta, mw;

	if (!dt_ns || !pj || cur < prev)
		return 0;
	delta = cur - prev;
	if (delta > div64_u64(U64_MAX, pj))
		return 50000;
	mw = div64_u64(delta * pj, dt_ns);
	return mw > 50000 ? 50000 : (unsigned int)mw;
}

static unsigned int apple_pmp_acc_delta_fj_mw(u64 prev, u64 cur, u64 dt_ns, u32 fj)
{
	u64 delta, num, mw;

	if (!dt_ns || !fj || cur <= prev)
		return 0;
	delta = cur - prev;
	/*
	 * mW = (delta * fj) / (dt_ns * 1000).
	 * For T8132 ANE_DPE (64 fJ/tick = 8/125 pJ/tick), divide by 125 first
	 * to avoid 64-bit overflow while retaining exact 1 mW resolution.
	 */
	if (fj == 64) {
		num = div64_u64(delta, 125ULL);
		if (num > U64_MAX / 8ULL)
			return 20000;
		mw = div64_u64(num * 8ULL, dt_ns);
	} else {
		num = div64_u64(delta, 1000ULL);
		if (num > div64_u64(U64_MAX, fj))
			return 20000;
		mw = div64_u64(num * fj, dt_ns);
	}
	return mw > 20000 ? 20000 : (unsigned int)mw;
}

static enum hrtimer_restart apple_pmp_fast_power_timer(struct hrtimer *timer)
{
	guard(spinlock_irqsave)(&pmp_thermal.poll_lock);
	if (!pmp_thermal.fast_power_armed || !pmp_thermal.poll_wq)
		return HRTIMER_NORESTART;
	queue_work(pmp_thermal.poll_wq, &pmp_thermal.fast_power_work);
	return HRTIMER_NORESTART;
}

static void apple_pmp_fast_power_rearm(unsigned int delay_ms)
{
	guard(spinlock_irqsave)(&pmp_thermal.poll_lock);
	if (!pmp_thermal.fast_power_armed)
		return;
	hrtimer_start(&pmp_thermal.fast_power_timer, ms_to_ktime(delay_ms),
		      HRTIMER_MODE_REL);
}

static void apple_pmp_fast_power_start(void)
{
	guard(spinlock_irqsave)(&pmp_thermal.poll_lock);
	pmp_thermal.fast_power_armed = true;
	hrtimer_start(&pmp_thermal.fast_power_timer,
		      ms_to_ktime(APPLE_PMP_FAST_POWER_IDLE_MS),
		      HRTIMER_MODE_REL);
}

static void apple_pmp_fast_power_stop(void)
{
	scoped_guard(spinlock_irqsave, &pmp_thermal.poll_lock)
		pmp_thermal.fast_power_armed = false;
	hrtimer_cancel(&pmp_thermal.fast_power_timer);
	cancel_work_sync(&pmp_thermal.fast_power_work);
}

/*
 * 4 ms / 12 ms dual-cadence hardware-energy fast loop (J713 ADT
 * sampling-interval-ms = 4, thermal-interval-ms = 12):
 * - Every 4 ms: reads the 12 MMIO 64-bit ACC CPU energy accumulators (< 2 us,
 *   zero SMC IPC), steps cpu-lowpeak-limiter (16 ms LPF) + per-P-core mW + high_e,
 *   and updates CPU kHz QoS immediately if effort changed.
 * - Every 12 ms (3rd tick): integrates exact 12 ms CPU energy + live 5 ms G16 GPU
 *   power + ANE status + live AON-PTD battery voltage/power (zero SMC IPC),
 *   steps battery droop + PackageLimiter + DynamicSplit, and updates CPU QoS,
 *   GPU caps, and ANE thermal backoff immediately.
 */
static void apple_pmp_fast_power_work(struct work_struct *work)
{
	struct apple_clpc_cpu_energy_snap snap;
	struct apple_clpc_soc_dpe_snap dpe_snap;
	struct apple_pmp_soc_energy soc_nrg;
	struct apple_pmp_smc_budget ppm_b = {};
	struct apple_aon_ptd_btm btm = {};
	struct apple_pmp_power_policy *p = &pmp_thermal.power;
	unsigned int raw_gpu_mw, next_ms = APPLE_PMP_FAST_POWER_IDLE_MS;
	unsigned int clpc_gpu_cap_mw = 0, clpc_gpu_cap_lvl = 0;
	unsigned int dcs_cap = APPLE_PMP_T8132_DCS_MAX_STATE;
	unsigned int soc_cap = APPLE_PMP_T8132_SOC_MAX_STATE;
	bool hard_dcs_cap = false;
	unsigned int ane_duty = 1000U;
	unsigned int batt_mv = 0, batt_mw = 0, ane_util = 0;
	struct apple_pmp_sched_telem sched_telem;
	u64 ane_ticks = 0, ane_ts = 0;
	u32 ane_fj = 0;
	u32 pmu_eff = APPLE_PMP_EFFORT_ONE;
	bool stepped_pkg = false, ane_act = false, ane_th = false;
	bool batt_ptd_ok = false, soc_nrg_ok = false, dpe_ok = false, ane_dpe_ok = false;
	bool low_power = false, ppm_b_ok = false, pmu_changed = false;
	int ret;

	ret = READ_ONCE(enable_hw_energy) ?
	      apple_clpc_sample_cpu_energy(&snap) : -ENODEV;
	if (ret) {
		scoped_guard(mutex, &pmp_thermal.lock) {
			pmp_thermal.hw_energy_active = false;
			pmp_thermal.hw_snap_valid = false;
			pmp_thermal.hw_pkg_snap_valid = false;
			pmp_thermal.fast_interval_ms = 0;
		}
		apple_pmp_fast_power_rearm(1000);
		return;
	}
	raw_gpu_mw = apple_clpc_get_gpu_power_mw();
	low_power = apple_clpc_is_low_power();
	apple_clpc_ane_get_status(&ane_act, &ane_util);
	batt_ptd_ok = !apple_aon_ptd_read_btm(&btm);
	if (batt_ptd_ok) {
		batt_mv = btm.batt_mv;
		batt_mw = btm.batt_mw;
	}
	soc_nrg_ok = !apple_pmp_report_read_soc_energy(&soc_nrg);
	dpe_ok = READ_ONCE(enable_soc_dpe) && !apple_clpc_sample_soc_dpe(&dpe_snap);
	ane_dpe_ok = READ_ONCE(enable_ane_dpe) &&
		     !apple_clpc_sample_ane_energy(&ane_ticks, &ane_ts, &ane_fj);
	ppm_b_ok = !apple_pmp_report_read_smc_budget(&ppm_b) && ppm_b.valid;
	if (apple_pmp_report_read_pmu_effort(&pmu_eff, NULL))
		pmu_eff = APPLE_PMP_EFFORT_ONE;
	/*
	 * Fold Abbey hardware battery-droop PI controller effort ("0mtb"/"1mtb",
	 * AppleBTMAONPMUAgent::readPICtrl -> ApplePPMCPMSPowerInputHelper):
	 * pi_eff_ppm = 0 (no droop throttle) .. 1_000_000 (full droop throttle).
	 */
	if (batt_ptd_ok && btm.pi_valid) {
		u32 btm_cap = btm.pi_eff_ppm >= APPLE_PMP_EFFORT_ONE ?
			      0U : (APPLE_PMP_EFFORT_ONE - btm.pi_eff_ppm);

		if (btm_cap < pmu_eff)
			pmu_eff = btm_cap;
	}

	mutex_lock(&pmp_thermal.lock);
	if (!pmp_thermal.hw_snap_valid ||
	    snap.timestamp_ns <= pmp_thermal.hw_snap.timestamp_ns ||
	    snap.p_ticks < pmp_thermal.hw_snap.p_ticks ||
	    snap.e_ticks < pmp_thermal.hw_snap.e_ticks) {
		pmp_thermal.hw_snap = snap;
		pmp_thermal.hw_pkg_snap = snap;
		pmp_thermal.hw_snap_valid = true;
		pmp_thermal.hw_pkg_snap_valid = true;
		pmp_thermal.fast_interval_ms = APPLE_PMP_FAST_POWER_IDLE_MS;
		mutex_unlock(&pmp_thermal.lock);
		apple_pmp_fast_power_rearm(APPLE_PMP_FAST_POWER_IDLE_MS);
		return;
	}

	{
		u64 dt_ns = snap.timestamp_ns - pmp_thermal.hw_snap.timestamp_ns;
		u64 now = ktime_get_ns();
		unsigned int p_mw, e_mw, g_mw, i;
		unsigned int cal = pmp_thermal.gpu_cal_q10 ?: 1024U;
		bool lp_changed;

		p_mw = apple_pmp_acc_delta_mw(pmp_thermal.hw_snap.p_ticks,
					      snap.p_ticks, dt_ns, snap.pj_per_tick);
		e_mw = apple_pmp_acc_delta_mw(pmp_thermal.hw_snap.e_ticks,
					      snap.e_ticks, dt_ns, snap.pj_per_tick);
		{
			unsigned int np = min_t(unsigned int, snap.nr_pcores,
						APPLE_PMP_MAX_PCORES);

			for (i = 0; i < np; i++)
				pmp_thermal.hw_pcore_mw[i] =
					apple_pmp_acc_delta_mw(pmp_thermal.hw_snap.pcore_ticks[i],
							       snap.pcore_ticks[i], dt_ns,
							       snap.pj_per_tick);
		}
		pmp_thermal.hw_snap = snap;

		if (raw_gpu_mw > 0) {
			pmp_thermal.gpu_fast_seen = true;
			g_mw = min_t(unsigned int, (raw_gpu_mw * cal) >> 10, 35000U);
		} else if (pmp_thermal.gpu_fast_seen) {
			g_mw = 0;
		} else {
			g_mw = pmp_thermal.rail_mw[2];
		}

		pmp_thermal.hw_mw[0] = p_mw;
		pmp_thermal.hw_mw[1] = e_mw;
		pmp_thermal.hw_mw[2] = g_mw;
		pmp_thermal.ane_active = ane_act;
		pmp_thermal.ane_util_permille = ane_util;
		pmp_thermal.hw_energy_active = true;
		pmp_thermal.fast_power_count++;

		/* 4 ms tick: cpu-lowpeak-limiter (16 ms LPF) + high_e + PMU-TO-CLPC OCP + Abbey PI droop */
		{
			u32 new_pi_eff = (batt_ptd_ok && btm.pi_valid) ? btm.pi_eff_ppm : 0U;
			int new_pi_int = (batt_ptd_ok && btm.pi_valid) ? btm.pi_int_ppm : 0;

			pmu_changed = (pmu_eff != pmp_thermal.pmu_effort_ppm) ||
				      (new_pi_eff != pmp_thermal.btm_pi_eff_ppm);
			pmp_thermal.btm_pi_eff_ppm = new_pi_eff;
			pmp_thermal.btm_pi_int_ppm = new_pi_int;
			pmp_thermal.pmu_effort_ppm = pmu_eff;
		}
		lp_changed = apple_pmp_power_cpu_lp_step(p, now, p_mw, e_mw);

		/* 12 ms tick: PackageLimiter + DynamicSplit + battery droop + ANE */
		if (!pmp_thermal.hw_pkg_snap_valid ||
		    snap.timestamp_ns < pmp_thermal.hw_pkg_snap.timestamp_ns ||
		    snap.p_ticks < pmp_thermal.hw_pkg_snap.p_ticks ||
		    snap.e_ticks < pmp_thermal.hw_pkg_snap.e_ticks) {
			pmp_thermal.hw_pkg_snap = snap;
			pmp_thermal.hw_pkg_snap_valid = true;
		} else if (snap.timestamp_ns - pmp_thermal.hw_pkg_snap.timestamp_ns >=
			   APPLE_PMP_FAST_PKG_NS) {
			u64 pkg_dt = snap.timestamp_ns - pmp_thermal.hw_pkg_snap.timestamp_ns;
			unsigned int pkg_hw[3];
			unsigned int ane_est_mw = ane_util * 3U;
			int saved_soc = p->soc_other_mw;

			pkg_hw[0] = apple_pmp_acc_delta_mw(pmp_thermal.hw_pkg_snap.p_ticks,
							   snap.p_ticks, pkg_dt,
							   snap.pj_per_tick);
			pkg_hw[1] = apple_pmp_acc_delta_mw(pmp_thermal.hw_pkg_snap.e_ticks,
							   snap.e_ticks, pkg_dt,
							   snap.pj_per_tick);
			pkg_hw[2] = g_mw;
			pmp_thermal.hw_pkg_snap = snap;

			/*
			 * Consume latest IRQ-delivered SMC-TO-PPM budgets at 12 ms
			 * (0.1 us RAM read, zero SMC IPC) so urgent 100 ms voltreg_,
			 * DRAMce-0, DRAMth-2, lpwrmode, camfloor, and pkg updates do
			 * not wait for the 500 ms SMC anchor tick.
			 */
			if (ppm_b_ok && p->clpc_pi_active && !p->fault && !p->unbudgeted) {
				struct apple_pmp_smc_thermal fast_th = {};
				unsigned int fast_dram_mw = 0;
				bool fast_dram_th = false;

				apple_pmp_parse_ppm_budgets(&ppm_b, &fast_th,
							    &fast_dram_mw, &fast_dram_th);
				if (fast_th.ptd_budget_valid) {
					int a_mw = (int)fast_th.ptd_budget_mw;
					int sust = p->cfg.sustainable_mw ?: APPLE_PMP_J713_SUSTAINABLE_MW;
					int max_a = p->cfg.max_allowed_mw ?: APPLE_PMP_J713_MAX_MW;
					int safe_mc = p->cfg.skin_safety_mc ?: APPLE_PMP_J713_SKIN_SAFETY_MC;

					if (p->skin_mc >= safe_mc && a_mw > sust)
						a_mw = sust;
					p->ptd_budget_mw = fast_th.ptd_budget_mw;
					p->allowed_mw = clamp(a_mw, 4000, max_a);
				}
				if (fast_th.ptd_fast_budget_valid) {
					int max_a = p->cfg.max_allowed_mw ?: APPLE_PMP_J713_MAX_MW;

					p->ptd_fast_budget_mw = fast_th.ptd_fast_budget_mw;
					p->allowed_100ms_mw = clamp((int)fast_th.ptd_fast_budget_mw,
								    4000, max_a);
				} else {
					p->ptd_fast_budget_mw = 0;
					p->allowed_100ms_mw = p->cfg.max_allowed_mw ?:
							      APPLE_PMP_J713_MAX_MW;
				}
				p->camfloor_mw = (fast_th.ptd_camfloor_mw >= 3000 &&
						  fast_th.ptd_camfloor_mw < APPLE_PMP_SMC_UNCAPPED_MW) ?
						 (int)fast_th.ptd_camfloor_mw : 0;
				pmp_thermal.dram_budget_mw = fast_dram_mw;
				pmp_thermal.dram_throttled = fast_dram_th;
			}

			/* Battery impedance & droop budget (live AON-PTD + SMC anchor) */
			{
				bool on_ac = READ_ONCE(pmp_thermal.batt_on_ac);
				unsigned int v_mv = batt_ptd_ok ? batt_mv :
						    READ_ONCE(pmp_thermal.batt_smc_mv);
				unsigned int b_mw = batt_ptd_ok ? batt_mw :
						    (pkg_hw[0] + pkg_hw[1] + pkg_hw[2] +
						     (unsigned int)max(saved_soc, 0));

				p->low_power_mode = low_power;
				apple_pmp_battery_set_upo(p,
							  READ_ONCE(pmp_thermal.batt_upo_count),
							  READ_ONCE(pmp_thermal.batt_upo_flags));
				apple_pmp_battery_set_runtime(p,
							      READ_ONCE(pmp_thermal.batt_btrs_pct),
							      READ_ONCE(pmp_thermal.batt_upo_status),
							      READ_ONCE(pmp_thermal.batt_upo_thresh));
				apple_pmp_battery_update(p, now, on_ac, v_mv, b_mw,
							 READ_ONCE(pmp_thermal.batt_soc_pct),
							 READ_ONCE(pmp_thermal.batt_temp_dc),
							 READ_ONCE(pmp_thermal.batt_smc_r_mohm),
							 READ_ONCE(pmp_thermal.batt_cell_min_mv),
							 READ_ONCE(pmp_thermal.batt_vcut_mv),
							 READ_ONCE(pmp_thermal.batt_ra_valid) ?
								pmp_thermal.batt_ra_table : NULL);
				if (batt_ptd_ok && btm.wc_valid)
					apple_pmp_battery_apply_wc(p, btm.wc_min_mv,
								   btm.wc_i_at_min_ma,
								   btm.wc_peak_ma);
				if (batt_ptd_ok && btm.vdd_valid)
					p->batt_vdd_mv = (unsigned int)btm.vdd_main_1_mv;
			}

			/*
			 * 12 ms hardware SoC energy: prefer always-on PMGR SOC_DPE
			 * (DRAM/DCS/AMCC + DISP/DISPEXT + ISP/AVE/MSR @ 4 pJ/tick)
			 * plus power-gated ANE_DPE (@ 64 fJ/tick when ANE_SYS is on),
			 * falling back to PMP PTD AVD/AON/REST-NRG + ANE util proxy.
			 */
			{
				unsigned int fast_soc_mw = (unsigned int)max(saved_soc, 0);
				unsigned int ane_hw_mw = 0;
				bool have_dpe = false, have_ane_dpe = false;

				if (ane_dpe_ok && pmp_thermal.ane_dpe_valid &&
				    ane_ts > pmp_thermal.ane_dpe_prev_ns &&
				    ane_ticks >= pmp_thermal.ane_dpe_prev_ticks) {
					ane_hw_mw = apple_pmp_acc_delta_fj_mw(
						pmp_thermal.ane_dpe_prev_ticks, ane_ticks,
						ane_ts - pmp_thermal.ane_dpe_prev_ns, ane_fj);
					pmp_thermal.dpe_ane_mw = ane_hw_mw;
					have_ane_dpe = true;
				} else if (!ane_dpe_ok) {
					pmp_thermal.dpe_ane_mw = 0;
				}
				if (ane_dpe_ok) {
					pmp_thermal.ane_dpe_prev_ticks = ane_ticks;
					pmp_thermal.ane_dpe_prev_ns = ane_ts;
					pmp_thermal.ane_dpe_valid = true;
				}

				if (dpe_ok && pmp_thermal.dpe_valid &&
				    dpe_snap.timestamp_ns > pmp_thermal.dpe_prev.timestamp_ns &&
				    dpe_snap.dram_ticks >= pmp_thermal.dpe_prev.dram_ticks &&
				    dpe_snap.fabric_ticks >= pmp_thermal.dpe_prev.fabric_ticks &&
				    dpe_snap.disp_ticks >= pmp_thermal.dpe_prev.disp_ticks &&
				    dpe_snap.media_ticks >= pmp_thermal.dpe_prev.media_ticks) {
					u64 d_dt = dpe_snap.timestamp_ns -
						   pmp_thermal.dpe_prev.timestamp_ns;
					unsigned int dm = apple_pmp_acc_delta_mw(
						pmp_thermal.dpe_prev.dram_ticks,
						dpe_snap.dram_ticks, d_dt,
						dpe_snap.pj_per_tick);
					unsigned int fb = apple_pmp_acc_delta_mw(
						pmp_thermal.dpe_prev.fabric_ticks,
						dpe_snap.fabric_ticks, d_dt,
						dpe_snap.pj_per_tick);
					unsigned int dp = apple_pmp_acc_delta_mw(
						pmp_thermal.dpe_prev.disp_ticks,
						dpe_snap.disp_ticks, d_dt,
						dpe_snap.pj_per_tick);
					unsigned int md = apple_pmp_acc_delta_mw(
						pmp_thermal.dpe_prev.media_ticks,
						dpe_snap.media_ticks, d_dt,
						dpe_snap.pj_per_tick);
					unsigned int tot = dm + fb + dp + md;

					pmp_thermal.dpe_dram_mw = dm;
					pmp_thermal.dpe_fabric_mw = fb;
					pmp_thermal.dpe_disp_mw = dp;
					pmp_thermal.dpe_media_mw = md;
					if (tot > 0 && tot < 15000) {
						fast_soc_mw = min_t(unsigned int, tot, 6000U);
						have_dpe = true;
					}
				} else if (!dpe_ok) {
					pmp_thermal.dpe_valid = false;
					pmp_thermal.dpe_dram_mw = 0;
					pmp_thermal.dpe_fabric_mw = 0;
					pmp_thermal.dpe_disp_mw = 0;
					pmp_thermal.dpe_media_mw = 0;
				}
				if (dpe_ok) {
					pmp_thermal.dpe_prev = dpe_snap;
					pmp_thermal.dpe_valid = true;
				}

				if (!have_dpe && soc_nrg_ok && pmp_thermal.soc_nrg_valid &&
				    soc_nrg.timestamp_ns > pmp_thermal.soc_nrg_prev.timestamp_ns &&
				    soc_nrg.avd_ticks >= pmp_thermal.soc_nrg_prev.avd_ticks &&
				    soc_nrg.aon_ticks >= pmp_thermal.soc_nrg_prev.aon_ticks &&
				    soc_nrg.rest_ticks >= pmp_thermal.soc_nrg_prev.rest_ticks) {
					u64 s_dt = soc_nrg.timestamp_ns -
						   pmp_thermal.soc_nrg_prev.timestamp_ns;
					u64 s_tot = (soc_nrg.avd_ticks - pmp_thermal.soc_nrg_prev.avd_ticks) +
						    (soc_nrg.aon_ticks - pmp_thermal.soc_nrg_prev.aon_ticks) +
						    (soc_nrg.rest_ticks - pmp_thermal.soc_nrg_prev.rest_ticks);
					unsigned int raw_soc = apple_pmp_acc_delta_mw(0, s_tot, s_dt, 25);

					if (raw_soc > 0 && raw_soc < 20000) {
						unsigned int scal = pmp_thermal.soc_nrg_cal_q10 ?: 1024U;

						pmp_thermal.soc_nrg_raw_mw = raw_soc;
						fast_soc_mw = min_t(unsigned int,
								    (raw_soc * scal) >> 10, 6000U);
					}
				}
				if (soc_nrg_ok) {
					pmp_thermal.soc_nrg_prev = soc_nrg;
					pmp_thermal.soc_nrg_valid = true;
				}
				if (have_ane_dpe) {
					if (ane_hw_mw > 0)
						fast_soc_mw = min_t(unsigned int,
								    have_dpe ? (fast_soc_mw + ane_hw_mw) :
								    max(fast_soc_mw, ane_hw_mw), 12000U);
				} else if (ane_est_mw > 0) {
					fast_soc_mw = min_t(unsigned int,
							    have_dpe ? (fast_soc_mw + ane_est_mw) :
							    max(fast_soc_mw, ane_est_mw), 6000U);
				}
				p->soc_other_mw = (int)fast_soc_mw;
			}

			if (apple_pmp_power_fast_step(p, now, pkg_hw)) {
				struct apple_pmp_clpc_telemetry clpc_tel;

				stepped_pkg = true;
				if ((p->active & BIT(2)) && pmp_thermal.gpu_published)
					apple_pmp_gpu_publish(pmp_thermal.sensors,
							      pmp_thermal.gpu_epoch,
							      p->level[2], p->last_ns);
				if (p->gpu_limit_mw > 0 &&
				    p->gpu_limit_mw < APPLE_PMP_CLPC_GPU_MAX_MW) {
					clpc_gpu_cap_mw = (unsigned int)p->gpu_limit_mw;
					clpc_gpu_cap_lvl = p->level[2];
				}
				apple_pmp_mem_fabric_step(p, pkg_dt / 1000000ULL,
							  pkg_hw[0] + pkg_hw[1] + pkg_hw[2],
							  pmp_thermal.dpe_dram_mw,
							  pmp_thermal.dpe_fabric_mw,
							  pmp_thermal.dram_budget_mw);
				apple_pmp_ane_limiter_step(p, pkg_dt / 1000000ULL,
							   pmp_thermal.dpe_ane_mw ?: ane_est_mw,
							   pmp_thermal.dram_throttled);
				dcs_cap = p->dcs_cap_state;
				soc_cap = p->soc_cap_state;
				hard_dcs_cap = pmp_thermal.dram_throttled ||
					       (p->clpc_pi_active && p->mem_spl_effort < 500000);
				ane_duty = p->ane_duty_permille;
				ane_th = p->pkg_effort < 500000 || pmp_thermal.dram_throttled ||
					 ane_duty < 750U;

				/* Stream 12 ms CLPC-TO-SMC 5-float telemetry to PMP SRAM (< 1 us) */
				pmp_thermal.clpc_pkg_1s_mw = max(p->pkg_avg_mw, 0);
				pmp_thermal.clpc_pkg_100ms_mw = max(p->pkg_lp_mw, 0);
				pmp_thermal.clpc_cpu_1s_mw = max(p->cpu_avg_mw, 0);
				pmp_thermal.clpc_cpu_100ms_mw = max(p->cpu_lp_mw, 0);
				pmp_thermal.clpc_last_ns = now;
				clpc_tel.pkg_1s_mw = pmp_thermal.clpc_pkg_1s_mw;
				clpc_tel.pkg_100ms_mw = pmp_thermal.clpc_pkg_100ms_mw;
				clpc_tel.cpu_1s_mw = pmp_thermal.clpc_cpu_1s_mw;
				clpc_tel.cpu_100ms_mw = pmp_thermal.clpc_cpu_100ms_mw;
				clpc_tel.pkg_limit_mw = max(p->allowed_mw, 0);
				apple_pmp_report_write_clpc_telemetry(&clpc_tel);
			}
			p->soc_other_mw = saved_soc;
		}

		if ((lp_changed || pmu_changed || stepped_pkg) &&
		    pmp_thermal.ready && pmp_thermal.enabled)
			apple_pmp_guard(pmp_thermal.guard_level);

		if (p->clpc_pi_active && !p->fault &&
		    (p_mw + e_mw + g_mw >= 1500 || p->pkg_rail_mw >= 1500 ||
		     ane_act || low_power || pmu_eff < APPLE_PMP_EFFORT_ONE ||
		     pmp_thermal.btm_pi_eff_ppm > 0 ||
		     (!p->on_ac && p->batt_limit_mw < 30000) ||
		     p->allowed_mw < 60000 || p->allowed_100ms_mw < 60000 ||
		     p->pkg_effort < APPLE_PMP_EFFORT_ONE))
			next_ms = APPLE_PMP_FAST_SAMPLE_MS;
		pmp_thermal.fast_interval_ms = next_ms;
		apple_pmp_fill_sched_telem_locked(&sched_telem, low_power);
	}
	mutex_unlock(&pmp_thermal.lock);

	apple_pmp_sched_telem_push(&sched_telem, sizeof(sched_telem));
	if (stepped_pkg) {
		apple_clpc_set_thermal_gpu_cap(clpc_gpu_cap_mw, clpc_gpu_cap_lvl);
		apple_clpc_set_mem_fabric_limits(dcs_cap, soc_cap, hard_dcs_cap);
		apple_clpc_set_ane_thermal_limit(ane_th);
		apple_clpc_set_ane_duty_permille(ane_duty);
	}
	apple_pmp_fast_power_rearm(next_ms);
}

static umode_t apple_pmp_power_visible(const void *data,
		enum hwmon_sensor_types type, u32 attr, int channel)
{
	return type == hwmon_power && channel >= 0 && channel < 4 ? 0444 : 0;
}

static int apple_pmp_power_read(struct device *dev, enum hwmon_sensor_types type,
			       u32 attr, int channel, long *value)
{
	guard(mutex)(&pmp_thermal.lock);
	if (type != hwmon_power || attr != hwmon_power_input || channel < 0 || channel > 3)
		return -EINVAL;
	if (pmp_thermal.power.fault || pmp_thermal.power_error ||
	    ktime_get_ns() - pmp_thermal.power.last_ns > APPLE_PMP_POWER_STALE_NS)
		return -EAGAIN;
	*value = 1000L * (channel == 3 ? pmp_thermal.power.total_mw :
			  pmp_thermal.rail_mw[channel]);
	return 0;
}

static int apple_pmp_power_label(struct device *dev, enum hwmon_sensor_types type,
				u32 attr, int channel, const char **label)
{
	static const char * const labels[] = {
		"P CPU rail (PP0b)", "E CPU rail (PPbb)", "GPU rail (PP1b)",
		"CPU/GPU rail sum (budgeted)",
	};
	if (type != hwmon_power || channel < 0 || channel > 3)
		return -EINVAL;
	*label = channel == 3 && pmp_thermal.power.unbudgeted ?
		 "CPU/GPU rail sum" : labels[channel];
	return 0;
}
static const struct hwmon_ops apple_pmp_power_ops = {
	.is_visible = apple_pmp_power_visible, .read = apple_pmp_power_read,
	.read_string = apple_pmp_power_label,
};
static const struct hwmon_channel_info * const apple_pmp_power_info[] = {
	HWMON_CHANNEL_INFO(power, HWMON_P_INPUT | HWMON_P_LABEL,
		HWMON_P_INPUT | HWMON_P_LABEL, HWMON_P_INPUT | HWMON_P_LABEL,
		HWMON_P_INPUT | HWMON_P_LABEL), NULL,
};
static const struct hwmon_chip_info apple_pmp_power_chip = {
	.ops = &apple_pmp_power_ops, .info = apple_pmp_power_info,
};


/* Retain the actual samples used for the decision, including invalid or
 * unavailable channels, for the critical log. A later read could miss the spike.
 */
struct apple_pmp_snapshot {
	u64 started_ns;
	u64 finished_ns;
	long values[PMP_TEMP_CHANNELS];
	int errors[PMP_TEMP_CHANNELS];
};

/*
 * A successful zero hotspot can be read directly or retained across
 * -ENODATA. Keep the direct scan behind the last such result, including
 * its channel masks. A direct read does not establish firmware progress.
 * Counts cover sensor decisions, even if a later QoS error prevents use.
 */
static struct apple_pmp_zero_report {
	u64 direct, held;
	u64 source_ns, last_ns;
	unsigned int valid_mask, zero_mask;
	int last_qos_error;
	bool last_held, source_cpus_idle, source_die_idle;
} pmp_zero;

static void apple_pmp_note_zero(const struct apple_pmp_snapshot *s, bool held,
				bool cpus_idle, bool die_idle)
{
	unsigned int i;

	lockdep_assert_held(&pmp_thermal.lock);
	pmp_zero.last_ns = s->finished_ns;
	pmp_zero.last_qos_error = pmp_thermal.cached_error;
	pmp_zero.last_held = held;
	if (held) {
		pmp_zero.held++;
		return;
	}

	pmp_zero.direct++;
	pmp_zero.source_ns = s->finished_ns;
	pmp_zero.source_cpus_idle = cpus_idle;
	pmp_zero.source_die_idle = die_idle;
	pmp_zero.valid_mask = 0;
	pmp_zero.zero_mask = 0;
	for (i = 0; i < PMP_TEMP_CHANNELS; i++) {
		if (s->errors[i])
			continue;
		pmp_zero.valid_mask |= BIT(i);
		if (!s->values[i])
			pmp_zero.zero_mask |= BIT(i);
	}
}

static int apple_pmp_zero_status(char *buffer, const struct kernel_param *kp)
{
	struct apple_pmp_zero_report z;

	scoped_guard(mutex, &pmp_thermal.lock)
		z = pmp_zero;
	return scnprintf(buffer, PAGE_SIZE,
		"direct=%llu held=%llu source_ns=%llu last_ns=%llu "
		"valid_mask=%#x zero_mask=%#x source_cpus_idle=%u source_die_idle=%u "
		"last_held=%u last_qos_error=%d\n",
		z.direct, z.held, z.source_ns, z.last_ns,
		z.valid_mask, z.zero_mask, z.source_cpus_idle, z.source_die_idle,
		z.last_held, z.last_qos_error);
}
static const struct kernel_param_ops apple_pmp_zero_status_ops = {
	.get = apple_pmp_zero_status,
};
module_param_cb(zero_status, &apple_pmp_zero_status_ops, NULL, 0400);

static int apple_pmp_sample_all(struct apple_pmp_snapshot *snapshot,
				  long *value)
{
	bool found = false;
	int first_error = 0;
	unsigned int i;

	memset(snapshot, 0, sizeof(*snapshot));
	snapshot->started_ns = ktime_get_ns();
	for (i = 0; i < PMP_TEMP_CHANNELS; i++) {
		int ret = pmp_thermal.sensors->read(pmp_thermal.sensors->cookie, i,
						&snapshot->values[i]);

		snapshot->errors[i] = ret;
		if (ret) {
			if (ret != -ENODATA && !first_error)
				first_error = ret;
			continue;
		}
		if (!found || snapshot->values[i] > *value)
			*value = snapshot->values[i];
		found = true;
	}
	snapshot->finished_ns = ktime_get_ns();
	return first_error ?: (found ? 0 : -ENODATA);
}

/* Logged at most twice, from the poll worker, before the shutdown request. */
static void apple_pmp_critical_dump(const struct apple_pmp_snapshot *snapshot,
				    const char *reason, long value, int error)
{
	unsigned int i;

	pr_emerg("apple-pmp-thermal: %s hotspot_mc=%ld error=%d sample_start_ns=%llu sample_end_ns=%llu\n",
		 reason, value, error, snapshot->started_ns, snapshot->finished_ns);
	for (i = 0; i < PMP_TEMP_CHANNELS; i++)
		pr_emerg("apple-pmp-thermal: %s mc=%ld error=%d\n",
			 apple_pmp_temp_records[i].name, snapshot->values[i],
			 snapshot->errors[i]);
	for (i = 0; i < pmp_thermal.nr_clusters; i++) {
		struct cpufreq_policy *policy = pmp_thermal.clusters[i].policy;

		if (policy)
			pr_emerg("apple-pmp-thermal: cpu%u min_khz=%u max_khz=%u\n",
				 policy->cpu, policy->min, policy->max);
	}
}

/* Fail closed independently of the governor, including while the zone is off. */
static int apple_pmp_guard(unsigned int level)
{
	unsigned int i;
	int ret, err = 0;
	bool power_stale = !pmp_thermal.power.last_ns ||
			   ktime_get_ns() - pmp_thermal.power.last_ns >
			   APPLE_PMP_POWER_STALE_NS;

	for (i = 0; i < pmp_thermal.nr_clusters; i++) {
		struct apple_pmp_cluster *c = &pmp_thermal.clusters[i];
		unsigned int dom = c->is_p_cluster ? 0U : 1U;
		unsigned int low, high, die_khz, pwr_khz;

		if (!c->policy)
			continue;
		low = c->policy->cpuinfo.min_freq;
		high = c->policy->cpuinfo.max_freq;
		die_khz = level ?
			low + (high - low) * (8 - level) / 8 :
			FREQ_QOS_MAX_DEFAULT_VALUE;

		if (power_stale || pmp_thermal.power.fault) {
			pwr_khz = low;
		} else if (pmp_thermal.power.clpc_pi_active) {
			int eff = pmp_thermal.power.cluster_effort[dom];
			int pmu_cap = apple_pmp_effective_pmu_effort(
				pmp_thermal.pmu_effort_ppm,
				pmp_thermal.btm_pi_eff_ppm);

			if (pmu_cap < eff)
				eff = pmu_cap;
			if (eff >= APPLE_PMP_EFFORT_ONE)
				pwr_khz = FREQ_QOS_MAX_DEFAULT_VALUE;
			else if (eff <= 0)
				pwr_khz = low;
			else
				pwr_khz = low + (unsigned int)div_u64(
					(u64)(high - low) * (u64)eff,
					APPLE_PMP_EFFORT_ONE);
		} else {
			unsigned int power_level = pmp_thermal.power.level[dom];
			int pmu_cap = apple_pmp_effective_pmu_effort(
				pmp_thermal.pmu_effort_ppm,
				pmp_thermal.btm_pi_eff_ppm);
			unsigned int pmu_khz = pmu_cap < APPLE_PMP_EFFORT_ONE ?
				low + (unsigned int)div_u64(
					(u64)(high - low) * (u64)pmu_cap,
					APPLE_PMP_EFFORT_ONE) :
				FREQ_QOS_MAX_DEFAULT_VALUE;

			pwr_khz = power_level ?
				low + (high - low) * (8 - power_level) / 8 :
				FREQ_QOS_MAX_DEFAULT_VALUE;
			pwr_khz = min(pwr_khz, pmu_khz);
		}

		/* QoS composes with user caps and governor cooling. Intermediate
		 * requests are rounded down to supported OPPs by cpufreq. Also
		 * report live thermal+power capacity pressure to EAS/sched_ext.
		 */
		{
			unsigned int req_khz = min(die_khz, pwr_khz);

			ret = freq_qos_update_request(&c->guard, req_khz);
			if (ret >= 0 && cpumask_available(c->policy->related_cpus) &&
			    !cpumask_empty(c->policy->related_cpus))
				topology_update_hw_pressure(c->policy->related_cpus,
							    min(req_khz, high));
		}
		if (ret < 0)
			err = ret;
	}
	if (!err)
		pmp_thermal.guard_level = level;
	return err;
}

static DEFINE_PER_CPU(struct apple_pmp_cpu_sample, apple_pmp_cpu_samples);

/*
 * Integrate per-CPU idle accounting over at least APPLE_PMP_IDLE_WINDOW_NS so
 * brief wakeups do not look like sustained load. Runs outside pmp_thermal.lock
 * on the serialized poll_work thread so the CPU hotplug lock never nests in it.
 */
static bool apple_pmp_cpus_idle(u64 now)
{
	struct apple_pmp_idle_acc acc;
	unsigned int cpu;

	if (!apple_pmp_idle_window_due(&pmp_thermal.idle, now))
		return pmp_thermal.idle.cpus_idle;

	/*
	 * Never wait for CPU hotplug: the sample and the critical check come
	 * after this. Count the CPUs as busy meanwhile, and look again at the
	 * next poll.
	 */
	if (!cpus_read_trylock())
		return false;

	apple_pmp_idle_begin(&acc, pmp_thermal.idle.window_ns != 0);
	for_each_possible_cpu(cpu) {
		u64 wall = 0, idle = 0;
		bool online = cpu_online(cpu);

		if (online)
			idle = get_cpu_idle_time(cpu, &wall, 0);
		apple_pmp_idle_add_cpu(&acc,
				       per_cpu_ptr(&apple_pmp_cpu_samples, cpu),
				       online, idle, wall);
	}
	cpus_read_unlock();

	return apple_pmp_idle_finish(&pmp_thermal.idle, &acc, now);
}

static int apple_pmp_sample(bool cpus_idle)
{
	struct apple_pmp_snapshot snapshot;
	struct apple_pmp_cooling *cooling = &pmp_thermal.cooling;
	long value = 0;
	bool was_confirmed, die_idle, first_pending;
	unsigned int old_level, level, i;
	int old_reason, channel = -1, raw_ret, ret, guard_ret;
	u64 dark_ns;
	const char *reason;

	guard(mutex)(&pmp_thermal.lock);
	old_level = pmp_thermal.guard_level;
	old_reason = cooling->reason;
	raw_ret = apple_pmp_sample_all(&snapshot, &value);
	first_pending = apple_pmp_first_pending(&pmp_thermal.first_by_ns, raw_ret,
						snapshot.finished_ns);
	die_idle = apple_pmp_die_idle(cpus_idle, pmp_thermal.power_error,
				      pmp_thermal.rail_mw[2]);
	dark_ns = pmp_thermal.hold.dark_ns;
	ret = apple_pmp_gated_hold_sample(&pmp_thermal.hold,
					  snapshot.finished_ns, &value, raw_ret,
					  die_idle);
	was_confirmed = pmp_thermal.critical.confirmed;
	apple_pmp_confirmation_sample(&pmp_thermal.critical, value, ret,
				      snapshot.finished_ns);
	apple_pmp_cooling_sample(cooling, snapshot.finished_ns, value, ret);
	/* Capture governor demand before it releases a trip; the independent
	 * QoS envelope then restores CPU capacity gradually. Convert the cooling
	 * device's own state, not policy->max (which includes this guard).
	 */
	for (i = 0; i < pmp_thermal.nr_clusters; i++) {
		struct thermal_cooling_device *cdev = pmp_thermal.clusters[i].cdev;
		unsigned long state;
		int cdev_ret;

		if (!cdev || !cdev->max_state)
			continue;
		scoped_guard(cooling_dev, cdev)
			cdev_ret = cdev->ops->get_cur_state(cdev, &state);
		if (!cdev_ret)
			apple_pmp_cooling_observe(cooling, snapshot.finished_ns,
						  DIV_ROUND_UP(state * 8, cdev->max_state));
	}
	level = apple_pmp_cooling_level(cooling);
	WRITE_ONCE(pmp_thermal.fast_poll,
		   apple_pmp_poll_fast(cooling, value, ret, raw_ret, die_idle,
				       dark_ns, snapshot.finished_ns));
	/* Never release startup/fault protection with disabled or unbound cooling. */
	if (!pmp_thermal.enabled)
		level = 8;
	guard_ret = apple_pmp_guard(level);
	if (guard_ret)
		apple_pmp_guard(8);
	if (pmp_thermal.gpu_published && pmp_thermal.gpu_epoch && pmp_thermal.power.last_ns &&
	    pmp_thermal.guard_level > pmp_thermal.power.level[2])
		apple_pmp_gpu_publish(pmp_thermal.sensors, pmp_thermal.gpu_epoch,
				      pmp_thermal.guard_level, pmp_thermal.power.last_ns);
	for (i = 0; i < PMP_TEMP_CHANNELS; i++)
		if (!snapshot.errors[i] && snapshot.values[i] == value) {
			channel = i;
			break;
		}
	switch (cooling->reason) {
	case 0:
		reason = "startup";
		break;
	case 1:
		reason = "sensor";
		break;
	case 2:
		reason = "measured-heat";
		break;
	case 3:
		reason = "prediction";
		break;
	case 5:
		reason = "recovery";
		break;
	default:
		reason = "governor";
		break;
	}
	if (old_level != pmp_thermal.guard_level || old_reason != cooling->reason)
		pr_debug_ratelimited("apple-pmp-thermal: decision ns=%llu mc=%ld channel=%d error=%d previous_mc=%ld dt_ns=%llu projected_mc=%ld reason=%s hard=%d prediction=%u level=%u qos_error=%d\n",
			snapshot.finished_ns, value, channel, ret, cooling->previous_mc,
			cooling->dt_ns, cooling->projected_mc, reason, cooling->hard,
			cooling->prediction, pmp_thermal.guard_level, guard_ret);
	pmp_thermal.cached_mc = value;
	pmp_thermal.cached_error = ret ?: guard_ret;
	if (!ret && !value)
		apple_pmp_note_zero(&snapshot, raw_ret == -ENODATA, cpus_idle, die_idle);
	if (ret) {
		if (!first_pending)
			pr_warn_ratelimited("apple-pmp-thermal: sensor error %d; CPU minimum caps retained\n",
					    ret);
		return ret;
	}
	ret = guard_ret;
	/* First real critical sample, before core poweroff. */
	if (value >= APPLE_PMP_CRITICAL_MC && !pmp_thermal.critical_dumped) {
		pmp_thermal.critical_dumped = true;
		apple_pmp_critical_dump(&snapshot, "critical-sample", value, 0);
	}
	if (!was_confirmed && pmp_thermal.critical.confirmed)
		apple_pmp_critical_dump(&snapshot, "critical-confirmed-third-sample", value, 0);
	return ret;
}

/* Thermal-core/sysfs reads observe the last raw sample without changing the
 * sample count, QoS guard, or governor cadence. The fast worker owns sampling.
 */
static int apple_pmp_get_temp(struct thermal_zone_device *zone, int *temp)
{
	guard(mutex)(&pmp_thermal.lock);
	/* No sample or no reading yet, or a stale one: the core asks again in 250 ms. */
	if (!pmp_thermal.cooling.last_ns ||
	    pmp_thermal.cooling.last_ns < pmp_thermal.first_by_ns ||
	    ktime_get_ns() - pmp_thermal.cooling.last_ns > 500000000ULL)
		return -EAGAIN;
	if (pmp_thermal.cached_error) {
		pmp_thermal.failed_reader =
			apple_pmp_fault_reader(current, current->flags & PF_KTHREAD);
		return pmp_thermal.cached_error;
	}
	pmp_thermal.failed_reader = NULL;
	*temp = pmp_thermal.cached_mc;
	return 0;
}

/* The thermal core calls .critical only on upward crossings. The poll
 * worker also checks after every raw sample so sustained heat reaches sample 3.
 * Preserve the raw temperature and the normal thermal-core poweroff path.
 */
static void apple_pmp_critical(struct thermal_zone_device *zone)
{
	bool shutdown = false;

	mutex_lock(&pmp_thermal.lock);
	if (pmp_thermal.critical.confirmed && !pmp_thermal.shutdown_requested) {
		pmp_thermal.shutdown_requested = true;
		shutdown = true;
	}
	mutex_unlock(&pmp_thermal.lock);
	if (shutdown) {
		pr_emerg("apple-pmp-thermal: three >=120 C samples at least 5 ms apart; requesting shutdown\n");
		thermal_zone_device_critical(zone);
	}
}

static void apple_pmp_poll_ensure_fast(void)
{
	guard(spinlock_irqsave)(&pmp_thermal.poll_lock);
	if (!pmp_thermal.poll_armed || !READ_ONCE(pmp_thermal.fast_poll) ||
	    pmp_thermal.fast_timer_armed)
		return;
	cancel_delayed_work(&pmp_thermal.poll_work);
	pmp_thermal.fast_timer_armed = true;
	hrtimer_start(&pmp_thermal.poll_timer,
		      ms_to_ktime(APPLE_PMP_POLL_MS),
		      HRTIMER_MODE_REL);
}

static void apple_pmp_poll_reschedule(void)
{
	guard(spinlock_irqsave)(&pmp_thermal.poll_lock);
	if (!pmp_thermal.poll_armed || pmp_thermal.fast_timer_armed)
		return;
	if (READ_ONCE(pmp_thermal.fast_poll)) {
		pmp_thermal.fast_timer_armed = true;
		hrtimer_start(&pmp_thermal.poll_timer,
			      ms_to_ktime(APPLE_PMP_POLL_MS),
			      HRTIMER_MODE_REL);
		return;
	}
	queue_delayed_work(pmp_thermal.poll_wq, &pmp_thermal.poll_work,
			   msecs_to_jiffies(APPLE_PMP_SLOW_POLL_MS));
}

static void apple_pmp_poll_start(void)
{
	guard(spinlock_irqsave)(&pmp_thermal.poll_lock);
	pmp_thermal.poll_armed = true;
	pmp_thermal.fast_timer_armed = true;
	hrtimer_start(&pmp_thermal.poll_timer,
		      ms_to_ktime(APPLE_PMP_POLL_MS),
		      HRTIMER_MODE_REL);
}

static void apple_pmp_poll_stop(void)
{
	scoped_guard(spinlock_irqsave, &pmp_thermal.poll_lock)
		pmp_thermal.poll_armed = false;
	hrtimer_cancel(&pmp_thermal.poll_timer);
	scoped_guard(spinlock_irqsave, &pmp_thermal.poll_lock)
		pmp_thermal.fast_timer_armed = false;
	cancel_delayed_work_sync(&pmp_thermal.poll_work);
}

static void apple_pmp_poll_work(struct work_struct *work)
{
	bool cpus_idle = apple_pmp_cpus_idle(ktime_get_ns());
	enum apple_pmp_zone_action action;
	bool fault_disabled;
	int ret;

	ret = apple_pmp_sample(cpus_idle);
	pmp_thermal.sample_count++;
	apple_pmp_critical(pmp_thermal.zone);
	fault_disabled = READ_ONCE(pmp_thermal.fault_disabled);
	action = apple_pmp_zone_notify_step(&pmp_thermal.zone_notify,
					    ktime_get_ns(), ret,
					    fault_disabled,
					    APPLE_PMP_GOVERNOR_NS);
	if (action == APPLE_PMP_ZONE_REENABLE) {
		ret = thermal_zone_device_enable(pmp_thermal.zone);
		if (!ret)
			pr_info_ratelimited("apple-pmp-thermal: sensor sampling recovered; thermal zone re-enabled\n");
	} else if (action == APPLE_PMP_ZONE_UPDATE) {
		pmp_thermal.governor_count++;
		thermal_zone_device_update(pmp_thermal.zone,
					   THERMAL_EVENT_UNSPECIFIED);
	}
	apple_pmp_poll_reschedule();
}

static enum hrtimer_restart apple_pmp_poll_timer(struct hrtimer *timer)
{
	/* Sampling/QoS may sleep, so never perform either in timer context.
	 * One work item coalesces missed ticks; no burst of stale confirmations.
	 */
	guard(spinlock_irqsave)(&pmp_thermal.poll_lock);
	if (!pmp_thermal.poll_armed) {
		pmp_thermal.fast_timer_armed = false;
		return HRTIMER_NORESTART;
	}
	queue_delayed_work(pmp_thermal.poll_wq, &pmp_thermal.poll_work, 0);
	if (READ_ONCE(pmp_thermal.fast_poll)) {
		hrtimer_forward_now(timer, ms_to_ktime(APPLE_PMP_POLL_MS));
		pmp_thermal.fast_timer_armed = true;
		return HRTIMER_RESTART;
	}
	pmp_thermal.fast_timer_armed = false;
	return HRTIMER_NORESTART;
}

static const struct apple_pmp_cooling_limits *apple_pmp_board_limits(void)
{
	return apple_pmp_cooling_limits_for(!pmp_thermal.power.unbudgeted);
}

static int apple_pmp_smc_thermal_notify(struct notifier_block *nb,
					unsigned long event, void *data)
{
	u64 now, epoch;
	unsigned int events;

	if (event != APPLE_SMC_THERMAL_SLEEP_DEMAND)
		return NOTIFY_DONE;

	guard(mutex)(&pmp_thermal.lock);
	now = ktime_get_ns();
	apple_pmp_power_smc_pressure(&pmp_thermal.power, now);
	events = pmp_thermal.power.smc_pressure_events;
	apple_pmp_guard(8);
	if (pmp_thermal.sensors) {
		epoch = pmp_thermal.gpu_epoch ?: apple_pmp_gpu_epoch(pmp_thermal.sensors);
		if (epoch) {
			pmp_thermal.gpu_epoch = epoch;
			pmp_thermal.gpu_published = true;
			apple_pmp_gpu_publish(pmp_thermal.sensors, epoch, 8, now);
		}
	}
	WRITE_ONCE(pmp_thermal.fast_poll, true);
	apple_pmp_poll_ensure_fast();
	pr_warn_ratelimited("apple-pmp-thermal: SMC thermal pressure sleep demand (#%u), holding CPU/GPU at minimum for at least %llu s after the last demand. Power budget recovery can take minutes\n",
			    events, APPLE_PMP_SMC_PRESSURE_HOLD_NS / NSEC_PER_SEC);
	return NOTIFY_OK;
}

static struct notifier_block apple_pmp_smc_thermal_nb = {
	.notifier_call = apple_pmp_smc_thermal_notify,
};

static int apple_pmp_change_mode(struct thermal_zone_device *zone,
				 enum thermal_device_mode mode)
{
	int ret;

	guard(mutex)(&pmp_thermal.lock);
	pmp_thermal.enabled = mode == THERMAL_DEVICE_ENABLED;
	if (mode == THERMAL_DEVICE_DISABLED)
		WRITE_ONCE(pmp_thermal.fault_disabled,
			   apple_pmp_fault_disable(pmp_thermal.failed_reader,
						   current,
						   pmp_thermal.cached_error));
	else
		WRITE_ONCE(pmp_thermal.fault_disabled, false);
	pmp_thermal.failed_reader = NULL;
	pmp_thermal.gpu_published = false;
	apple_pmp_gpu_publish(pmp_thermal.sensors, 0, 8, 0);
	apple_pmp_gated_hold_reset(&pmp_thermal.hold);
	apple_pmp_cooling_init_limits(&pmp_thermal.cooling, apple_pmp_board_limits());
	WRITE_ONCE(pmp_thermal.fast_poll, true);
	ret = apple_pmp_guard(8);
	apple_pmp_poll_ensure_fast();
	return ret;
}

static bool apple_pmp_should_bind(struct thermal_zone_device *zone,
				  const struct thermal_trip *trip,
				  struct thermal_cooling_device *cdev,
				  struct cooling_spec *spec)
{
	unsigned int i;

	if (trip->type != THERMAL_TRIP_PASSIVE)
		return false;
	/* Match the actual PMP supplier, never an unrelated cooling-device name. */
	if (apple_pmp_compat_suffix(cdev->np, "apple,agx-", "")) {
		struct device_node *np = of_parse_phandle(cdev->np, "apple,pmp", 0);
		bool match = np && np == pmp_thermal.sensors->dev->of_node;

		of_node_put(np);
		if (match) {
			spec->lower = 0;
			spec->upper = cdev->max_state;
			return true;
		}
	}

	for (i = 0; i < pmp_thermal.nr_clusters; i++) {
		struct apple_pmp_cluster *c = &pmp_thermal.clusters[i];

		if (cdev != c->cdev)
			continue;
		spec->lower = 0;
		spec->upper = cdev->max_state;
		return true;
	}
	return false;
}

static const struct thermal_zone_device_ops apple_pmp_thermal_ops = {
	.get_temp = apple_pmp_get_temp,
	.critical = apple_pmp_critical,
	.change_mode = apple_pmp_change_mode,
	.should_bind = apple_pmp_should_bind,
};

static const struct thermal_trip apple_pmp_trips[] = {
	{
		.temperature = APPLE_PMP_PASSIVE_MC,
		.hysteresis = APPLE_PMP_HYST_MC,
		.type = THERMAL_TRIP_PASSIVE,
	},
	{
		.temperature = APPLE_PMP_TARGET_MC,
		.hysteresis = 4000,
		.type = THERMAL_TRIP_PASSIVE,
	},
	{
		.temperature = APPLE_PMP_CRITICAL_MC,
		.type = THERMAL_TRIP_CRITICAL,
	},
};

static const struct thermal_trip apple_pmp_trips_fanless[] = {
	{
		.temperature = APPLE_PMP_FANLESS_PASSIVE_MC,
		.hysteresis = APPLE_PMP_HYST_MC,
		.type = THERMAL_TRIP_PASSIVE,
	},
	{
		.temperature = APPLE_PMP_FANLESS_TARGET_MC,
		.hysteresis = 4000,
		.type = THERMAL_TRIP_PASSIVE,
	},
	{
		.temperature = APPLE_PMP_CRITICAL_MC,
		.type = THERMAL_TRIP_CRITICAL,
	},
};

static const struct thermal_zone_params apple_pmp_params = {
	.governor_name = "step_wise",
	.no_hwmon = true, /* Keep the existing six-channel hwmon ABI. */
};

static int apple_pmp_check_bindings(struct thermal_trip *trip, void *data)
{
	struct thermal_zone_device *zone = data;
	unsigned int i;

	if (trip->type != THERMAL_TRIP_PASSIVE)
		return 0;

	for (i = 0; i < pmp_thermal.nr_clusters; i++)
		if (!thermal_trip_is_bound_to_cdev(zone, trip, pmp_thermal.clusters[i].cdev))
			return -ENODEV;
	return 0;
}

/*
 * cpufreq waits for the last reference to a policy before it frees it, so leave
 * nothing on the policy. The CPU hotplug lock, which hotplug itself holds when
 * cpufreq calls, keeps this apart from setup and cleanup.
 */
static void apple_pmp_drop_cluster(struct apple_pmp_cluster *c)
{
	struct thermal_cooling_device *cdev;
	struct cpufreq_policy *policy;

	lockdep_assert_cpus_held();
	scoped_guard(mutex, &pmp_thermal.lock) {
		cdev = c->cdev;
		policy = c->policy;
		c->cdev = NULL;
		c->policy = NULL;
		if (freq_qos_request_active(&c->guard))
			freq_qos_remove_request(&c->guard);
	}
	/* The thermal core takes pmp_thermal.lock inside its own locks. */
	cpufreq_cooling_unregister(cdev);
	if (policy)
		cpufreq_cpu_put(policy);
}

/*
 * cpufreq gives a cluster up when it fails to come online. Let go of it, and go
 * on sampling and protecting the other one.
 */
static int apple_pmp_policy_notify(struct notifier_block *nb, unsigned long event,
				   void *data)
{
	struct cpufreq_policy *policy = data;
	unsigned int i;

	if (event != CPUFREQ_REMOVE_POLICY)
		return NOTIFY_DONE;

	for (i = 0; i < pmp_thermal.nr_clusters; i++) {
		if (pmp_thermal.clusters[i].policy != policy)
			continue;
		apple_pmp_drop_cluster(&pmp_thermal.clusters[i]);
		pr_err("apple-pmp-thermal: cpufreq gave up the cluster of CPU%u; its CPUs stay offline until cpufreq takes them, and then slow until this driver is bound again\n",
		       policy->cpu);
		return NOTIFY_OK;
	}
	return NOTIFY_DONE;
}

static struct notifier_block apple_pmp_policy_nb = {
	.notifier_call = apple_pmp_policy_notify,
};

/*
 * Without a policy nothing limits the speed of a cluster, so its CPUs must not
 * run. cpufreq tries again whenever one of them is switched on, and holds a new
 * policy at its unmanaged cap.
 */
static int apple_pmp_cpu_online(unsigned int cpu)
{
	return cpufreq_cpu_policy(cpu) ? 0 : -ENODEV;
}

/* Leaves every field reset, so a deferred setup can be attempted again. */
static void apple_pmp_thermal_cleanup(void)
{
	unsigned int i;

	apple_pmp_gpu_publish(pmp_thermal.sensors, 0, 8, 0);
	/* Restore the cpufreq cap before this policy's own guard goes away. */
	if (pmp_thermal.owner) {
		cpus_read_lock();
		for (i = 0; i < pmp_thermal.nr_clusters; i++)
			if (pmp_thermal.clusters[i].policy)
				apple_soc_cpufreq_set_thermal_owner(pmp_thermal.clusters[i].policy,
								    false);
		cpus_read_unlock();
		pmp_thermal.owner = false;
	}
	if (pmp_thermal.smc_nb_registered) {
		apple_smc_unregister_thermal_notifier(&apple_pmp_smc_thermal_nb);
		pmp_thermal.smc_nb_registered = false;
	}
	if (pmp_thermal.power_polling) {
		apple_pmp_fast_power_stop();
		cancel_delayed_work_sync(&pmp_thermal.power_work);
		pmp_thermal.power_polling = false;
	}
	pmp_thermal.hw_energy_active = false;
	pmp_thermal.hw_snap_valid = false;
	pmp_thermal.hw_pkg_snap_valid = false;
	pmp_thermal.gpu_fast_seen = false;
	apple_clpc_set_thermal_gpu_cap(0, 0);
	apple_clpc_set_mem_fabric_limits(pmp_thermal.power.cfg.dcs_max_state ?: 5U,
					 pmp_thermal.power.cfg.soc_max_state ?: 3U, false);
	apple_clpc_set_ane_thermal_limit(false);
	apple_clpc_set_ane_duty_permille(1000U);
	if (pmp_thermal.applied_chg_throttle) {
		macsmc_power_set_thermal_charge_limit(false);
		pmp_thermal.applied_chg_throttle = false;
	}
	apple_pmp_apply_backlight_cap(100U);
	if (pmp_thermal.power_hwmon) {
		hwmon_device_unregister(pmp_thermal.power_hwmon);
		pmp_thermal.power_hwmon = NULL;
	}
	if (pmp_thermal.polling) {
		apple_pmp_poll_stop();
		pmp_thermal.polling = false;
	}
	if (pmp_thermal.poll_wq) {
		destroy_workqueue(pmp_thermal.poll_wq);
		pmp_thermal.poll_wq = NULL;
	}
	/* Drain the publisher before the final invalidation. */
	apple_pmp_gpu_publish(pmp_thermal.sensors, 0, 8, 0);
	if (pmp_thermal.zone) {
		thermal_zone_device_unregister(pmp_thermal.zone);
		pmp_thermal.zone = NULL;
	}
	cpus_read_lock();
	if (pmp_thermal.cpuhp)
		cpuhp_remove_state_nocalls_cpuslocked(CPUHP_AP_ONLINE_DYN_END);
	pmp_thermal.cpuhp = false;
	for (i = 0; i < pmp_thermal.nr_clusters; i++)
		apple_pmp_drop_cluster(&pmp_thermal.clusters[i]);
	pmp_thermal.nr_clusters = 0;
	pmp_thermal.nr_pcores = 0;
	cpus_read_unlock();

	apple_pmp_gated_hold_reset(&pmp_thermal.hold);
	apple_pmp_idle_tracker_reset(&pmp_thermal.idle);
	apple_pmp_zone_notify_reset(&pmp_thermal.zone_notify);
	WRITE_ONCE(pmp_thermal.fault_disabled, false);
	pmp_thermal.failed_reader = NULL;
	pmp_thermal.gpu_published = false;
	pmp_thermal.sleep_paused_ns = 0;
	pmp_thermal.setup_paused = false;
	pmp_thermal.enabled = false;
	pmp_thermal.ready = false;
}

static int apple_pmp_policy_info(struct cpufreq_policy *policy,
				 u32 *capacity, unsigned int *max_freq)
{
	unsigned int n;
	bool have_cap = false;
	u32 cap = 0;

	guard(cpufreq_policy_read)(policy);
	if (!policy->freq_table)
		return -EPROBE_DEFER;
	if (cpumask_empty(policy->related_cpus))
		return -EINVAL;
	for_each_cpu(n, policy->related_cpus) {
		struct device_node *np = of_cpu_device_node_get(n);
		u32 cpu_cap;
		int ret;

		if (!np)
			return -ENODEV;
		ret = of_property_read_u32(np, "capacity-dmips-mhz", &cpu_cap);
		of_node_put(np);
		if (ret || !cpu_cap)
			return -EINVAL;
		if (!have_cap) {
			cap = cpu_cap;
			have_cap = true;
		} else if (cpu_cap != cap) {
			return -EINVAL;
		}
	}
	*capacity = cap;
	*max_freq = policy->cpuinfo.max_freq;
	return 0;
}

/*
 * Logical CPU numbering follows the boot CPU and device-tree order, so
 * cluster masks vary across boards and SoCs (2 clusters on base chips,
 * 3 on Pro/Max, up to 6 on Ultra). Discover all cpufreq policies from the
 * live topology, verify they partition every possible CPU with uniform DT
 * capacity per cluster, classify P vs E clusters by DT capacity, and order
 * P-clusters before E-clusters.
 */
static int apple_pmp_discover_clusters(struct cpufreq_policy *ordered[APPLE_PMP_MAX_CLUSTERS],
				       bool is_p[APPLE_PMP_MAX_CLUSTERS],
				       unsigned int *nr_clusters_out,
				       unsigned int *nr_pcores_out)
{
	struct cpufreq_policy *found[APPLE_PMP_MAX_CLUSTERS] = {};
	unsigned int max_freq[APPLE_PMP_MAX_CLUSTERS] = {};
	u32 cap[APPLE_PMP_MAX_CLUSTERS] = {};
	unsigned int cpu, count = 0, i, out = 0, pcores = 0;
	u32 max_cap = 0;
	int ret;

	for_each_online_cpu(cpu) {
		struct cpufreq_policy *policy;
		bool seen = false;

		for (i = 0; i < count; i++) {
			guard(cpufreq_policy_read)(found[i]);
			if (cpumask_test_cpu(cpu, found[i]->related_cpus)) {
				seen = true;
				break;
			}
		}
		if (seen)
			continue;

		policy = cpufreq_cpu_get(cpu);
		if (!policy) {
			ret = -EPROBE_DEFER;
			goto err;
		}
		for (i = 0; i < count; i++) {
			if (found[i] == policy) {
				cpufreq_cpu_put(policy);
				seen = true;
				break;
			}
		}
		if (seen)
			continue;
		if (count >= ARRAY_SIZE(found)) {
			cpufreq_cpu_put(policy);
			ret = -EINVAL;
			goto err;
		}
		ret = apple_pmp_policy_info(policy, &cap[count], &max_freq[count]);
		if (ret) {
			cpufreq_cpu_put(policy);
			goto err;
		}
		max_cap = max(max_cap, cap[count]);
		found[count++] = policy;
	}

	if (!count)
		return -EPROBE_DEFER;

	for_each_possible_cpu(cpu) {
		unsigned int matches = 0;

		for (i = 0; i < count; i++) {
			guard(cpufreq_policy_read)(found[i]);
			if (cpumask_test_cpu(cpu, found[i]->related_cpus))
				matches++;
		}
		if (matches == 0) {
			ret = -EPROBE_DEFER;
			goto err;
		}
		if (matches != 1) {
			ret = -EINVAL;
			goto err;
		}
	}

	/* Emit P-clusters first (cap == max_cap), then E-clusters (cap < max_cap) */
	for (i = 0; i < count; i++) {
		if (cap[i] == max_cap) {
			ordered[out] = found[i];
			is_p[out] = true;
			guard(cpufreq_policy_read)(found[i]);
			pcores += cpumask_weight(found[i]->related_cpus);
			out++;
		}
	}
	for (i = 0; i < count; i++) {
		if (cap[i] < max_cap) {
			ordered[out] = found[i];
			is_p[out] = false;
			out++;
		}
	}
	*nr_clusters_out = out;
	*nr_pcores_out = pcores ?: 1U;
	return 0;

err:
	for (i = 0; i < count; i++)
		cpufreq_cpu_put(found[i]);
	return ret;
}

static unsigned int apple_pmp_q24_to_ppm(u32 q24, u64 scale)
{
	u64 v = ((u64)q24 * scale + (1ULL << 23)) >> 24;

	return v > UINT_MAX ? UINT_MAX : (unsigned int)v;
}

static void apple_pmp_load_dt_cfg(struct apple_pmp_policy_cfg *cfg,
				  unsigned int nr_pcores, bool has_fan)
{
	struct device_node *clpc_np;
	unsigned int dcs_max = 0, soc_max = 0;
	u32 val, pair[2], quad[4];

	*cfg = apple_pmp_policy_cfg_default();
	cfg->nr_pcores = min_t(unsigned int, nr_pcores ?: 4U, APPLE_PMP_MAX_PCORES);
	cfg->has_fan = has_fan;

	if (!apple_clpc_get_max_states(&dcs_max, &soc_max)) {
		if (dcs_max)
			cfg->dcs_max_state = dcs_max;
		if (soc_max)
			cfg->soc_max_state = soc_max;
	}

	if (!macsmc_battery_is_present()) {
		/* May still bind later; if SMC has no battery keys, battery_cells stays 0 */
		struct device_node *smc_np = apple_pmp_find_smc_node();

		if (smc_np) {
			bool has_batt_prop = of_property_present(smc_np, "apple,battery-cells");

			if (has_batt_prop &&
			    !of_property_read_u32(smc_np, "apple,battery-cells", &val))
				cfg->battery_cells = val;
			of_node_put(smc_np);
		}
	} else {
		struct macsmc_battery_telemetry bt;

		if (!macsmc_battery_get_telemetry(&bt) &&
		    bt.num_cells >= 1 && bt.num_cells <= MACSMC_BATT_MAX_CELLS)
			cfg->battery_cells = bt.num_cells;
	}

	clpc_np = apple_pmp_find_clpc_node();
	if (!clpc_np)
		return;

	if (!of_property_read_u32(clpc_np, "apple,pkg-sustainable-mw", &val) && val >= 3000)
		cfg->sustainable_mw = (int)val;
	if (!of_property_read_u32(clpc_np, "apple,pkg-max-mw", &val) && val >= 10000) {
		cfg->max_pkg_mw = (int)val;
		if ((int)val > cfg->max_allowed_mw)
			cfg->max_allowed_mw = (int)val;
	}
	if (!of_property_read_u32(clpc_np, "apple,pkg-avg-input-tc-ms", &val) && val >= 50)
		cfg->pkg_avg_tc_ms = val;
	if (!of_property_read_u32(clpc_np, "apple,pkg-lowpeak-input-tc-ms", &val) && val >= 10)
		cfg->pkg_lp_tc_ms = val;
	if (!of_property_read_u32(clpc_np, "apple,cpu-avg-input-tc-ms", &val) && val >= 10)
		cfg->cpu_avg_tc_ms = val;
	if (!of_property_read_u32(clpc_np, "apple,cpu-lowpeak-input-tc-ms", &val) && val >= 4)
		cfg->cpu_lp_tc_ms = val;
	if (!of_property_read_u32_array(clpc_np, "apple,pkg-avg-pi-q24", pair, 2)) {
		if (pair[0])
			cfg->pkg_avg_kp_ppm = apple_pmp_q24_to_ppm(pair[0], 1000000ULL);
		if (pair[1])
			cfg->pkg_avg_ki_ppm = apple_pmp_q24_to_ppm(pair[1], 100000000ULL);
	}
	if (!of_property_read_u32_array(clpc_np, "apple,pkg-lowpeak-pi-q24", pair, 2)) {
		if (pair[0])
			cfg->pkg_lp_kp_ppm = apple_pmp_q24_to_ppm(pair[0], 1000000ULL);
		if (pair[1])
			cfg->pkg_lp_ki_ppm = apple_pmp_q24_to_ppm(pair[1], 100000000ULL);
	}
	if (!of_property_read_u32_array(clpc_np, "apple,cpu-avg-pi-q24", pair, 2)) {
		if (pair[0])
			cfg->cpu_avg_kp_ppm = apple_pmp_q24_to_ppm(pair[0], 1000000ULL);
		if (pair[1])
			cfg->cpu_avg_ki_ppm = apple_pmp_q24_to_ppm(pair[1], 100000000ULL);
	}
	if (!of_property_read_u32_array(clpc_np, "apple,cpu-lowpeak-pi-q24", pair, 2)) {
		if (pair[0])
			cfg->cpu_lp_kp_ppm = apple_pmp_q24_to_ppm(pair[0], 1000000ULL);
		if (pair[1])
			cfg->cpu_lp_ki_ppm = apple_pmp_q24_to_ppm(pair[1], 100000000ULL);
	}
	if (!of_property_read_u32_array(clpc_np, "apple,pkg-power-spl", quad, 4) &&
	    quad[1] > quad[0]) {
		cfg->spl_t0_mw = (int)quad[0];
		cfg->spl_t3_mw = (int)quad[1];
		cfg->spl_cpu_c0_ppm = (int)quad[2];
		cfg->spl_gpu_c0_ppm = (int)quad[3];
	}
	if (!of_property_read_u32_array(clpc_np, "apple,cpu-high-e-mw", pair, 2) &&
	    pair[1] > pair[0]) {
		cfg->high_e_low_mw = (int)pair[0];
		cfg->high_e_high_mw = (int)pair[1];
	}
	if (!of_property_read_u32_array(clpc_np, "apple,cpu-rot-mw", quad, 3)) {
		if (quad[0] >= 500)
			cfg->rot_engage_mw = quad[0];
		if (quad[1] >= 500)
			cfg->rot_disengage_mw = quad[1];
		if (quad[2] >= 1)
			cfg->rot_min_cores = quad[2];
	}
	if (!of_property_read_u32(clpc_np, "apple,cpu-util-target-mw", &val) && val >= 2000)
		cfg->util_target_mw = val;
	if (!of_property_read_u32(clpc_np, "apple,cpu-perf-down-tc-ms", &val) && val >= 1)
		cfg->perf_down_tc_ms = val;
	if (!of_property_read_u32_array(clpc_np, "apple,mem-compute-ratio-q16", pair, 2) &&
	    pair[1] > pair[0]) {
		cfg->mem_ratio_low_ppm = (int)((((u64)pair[0] * 1000000ULL) + 32768ULL) >> 16);
		cfg->mem_ratio_high_ppm = (int)((((u64)pair[1] * 1000000ULL) + 32768ULL) >> 16);
	}
	if (!of_property_read_u32(clpc_np, "apple,fabric-mem-separation-max", &val))
		cfg->fab_mem_sep_max = val;
	of_node_put(clpc_np);
}

static int apple_pmp_add_cluster(unsigned int index)
{
	struct apple_pmp_cluster *c = &pmp_thermal.clusters[index];
	int ret;

	guard(cpufreq_policy_read)(c->policy);
	if (!c->policy->freq_table)
		return -EPROBE_DEFER;

	ret = freq_qos_add_request(&c->policy->constraints, &c->guard,
				   FREQ_QOS_MAX, c->policy->cpuinfo.min_freq);
	if (ret < 0)
		return ret;
	c->cdev = cpufreq_cooling_register(c->policy);
	if (IS_ERR(c->cdev)) {
		ret = PTR_ERR(c->cdev);
		c->cdev = NULL;
		return ret;
	}
	return 0;
}

/*
 * A board whose available SMC hwmon node describes an available fan (a child
 * with apple,fan-maximum) is fan cooled: the SMC appears to set the fan speed
 * from the heat the SoC makes, so the fanless Airs' energy budget would
 * starve the fan. The die guard below applies unchanged.
 */
static bool apple_pmp_unbudgeted(void)
{
	for_each_compatible_node_scoped(hwmon, NULL, "apple,smc-hwmon") {
		if (!of_device_is_available(hwmon))
			continue;
		for_each_available_child_of_node_scoped(hwmon, child)
			if (of_property_present(child, "apple,fan-maximum"))
				return true;
	}
	return false;
}

static int apple_pmp_thermal_setup(void)
{
	struct cpufreq_policy *policies[APPLE_PMP_MAX_CLUSTERS] = {};
	bool is_p[APPLE_PMP_MAX_CLUSTERS] = {};
	struct apple_pmp_policy_cfg cfg;
	struct thermal_zone_device *zone;
	const struct thermal_trip *trips;
	size_t n_trips;
	unsigned int nr_clusters = 0, nr_pcores = 0, i;
	bool unbudgeted;
	int ret;

	/* cpufreq cannot give a cluster up while this takes it over. */
	cpus_read_lock();
	ret = apple_pmp_discover_clusters(policies, is_p, &nr_clusters, &nr_pcores);
	if (ret) {
		cpus_read_unlock();
		return ret;
	}
	pmp_thermal.nr_clusters = nr_clusters;
	pmp_thermal.nr_pcores = nr_pcores;
	for (i = 0; i < nr_clusters; i++) {
		pmp_thermal.clusters[i].policy = policies[i];
		pmp_thermal.clusters[i].is_p_cluster = is_p[i];
	}
	unbudgeted = apple_pmp_unbudgeted();
	trips = unbudgeted ? apple_pmp_trips : apple_pmp_trips_fanless;
	n_trips = unbudgeted ? ARRAY_SIZE(apple_pmp_trips) : ARRAY_SIZE(apple_pmp_trips_fanless);
	apple_pmp_load_dt_cfg(&cfg, nr_pcores, unbudgeted);
	apple_pmp_power_init_cfg(&pmp_thermal.power, &cfg);
	if (unbudgeted) {
		pmp_thermal.power.sustainable_mw = 0;
		pmp_thermal.power.allowed_mw = 0;
		pmp_thermal.power.unbudgeted = true;
	}
	apple_pmp_cooling_init_limits(&pmp_thermal.cooling, apple_pmp_board_limits());
	pmp_thermal.guard_level = 8;
	for (i = 0; i < pmp_thermal.nr_clusters; i++) {
		ret = apple_pmp_add_cluster(i);
		if (ret)
			goto fail;
	}
	zone = thermal_zone_device_register_with_trips("apple-pmp-die", trips,
						       n_trips, NULL,
						       &apple_pmp_thermal_ops, &apple_pmp_params,
						       0, 0);
	pmp_thermal.zone = zone;
	if (IS_ERR(pmp_thermal.zone)) {
		ret = PTR_ERR(pmp_thermal.zone);
		pmp_thermal.zone = NULL;
		goto fail;
	}
	/* Trip array is immutable; the binding query takes the zone lock itself. */
	ret = for_each_thermal_trip(pmp_thermal.zone, apple_pmp_check_bindings,
				    pmp_thermal.zone);
	if (ret)
		goto fail;
	ret = thermal_zone_device_enable(pmp_thermal.zone);
	if (ret)
		goto fail;
	pmp_thermal.power_hwmon = hwmon_device_register_with_info(
		thermal_zone_device(pmp_thermal.zone),
			"apple_pmp_power", NULL, &apple_pmp_power_chip, NULL);
	if (IS_ERR(pmp_thermal.power_hwmon)) {
		ret = PTR_ERR(pmp_thermal.power_hwmon);
		pmp_thermal.power_hwmon = NULL;
		goto fail;
	}
	pmp_thermal.poll_wq = alloc_workqueue("apple-pmp-thermal",
					      WQ_UNBOUND | WQ_HIGHPRI | WQ_MEM_RECLAIM,
					      1);
	if (!pmp_thermal.poll_wq) {
		ret = -ENOMEM;
		goto fail;
	}
	/*
	 * The last dynamic state always comes after the one cpufreq got, so its
	 * callback sees whether cpufreq took the CPU.
	 */
	ret = cpuhp_setup_state_nocalls_cpuslocked(CPUHP_AP_ONLINE_DYN_END,
						   "thermal/apple-pmp:online",
						   apple_pmp_cpu_online, NULL);
	if (ret)
		goto fail;
	pmp_thermal.cpuhp = true;
	/* Both guards start at the minimum frequency: hand over the cpufreq cap
	 * before publishing live polling so a handoff failure never races with
	 * PM suspend/resume.
	 */
	pmp_thermal.owner = true;
	for (i = 0; i < pmp_thermal.nr_clusters; i++) {
		ret = apple_soc_cpufreq_set_thermal_owner(pmp_thermal.clusters[i].policy,
							  true);
		if (ret)
			goto fail;
	}
	ret = apple_smc_register_thermal_notifier(&apple_pmp_smc_thermal_nb);
	if (!ret)
		pmp_thermal.smc_nb_registered = true;
	else if (ret != -ENODEV)
		goto fail;
	pmp_thermal.power_polling = true;
	pmp_thermal.polling = true;
	WRITE_ONCE(pmp_thermal.fast_poll, true);
	if (!pmp_thermal.sleep_paused) {
		queue_delayed_work(system_dfl_wq, &pmp_thermal.power_work,
				   msecs_to_jiffies(APPLE_PMP_POWER_POLL_MS));
		apple_pmp_fast_power_start();
		apple_pmp_poll_start();
	}
	pr_info("apple-pmp-thermal: T8132 provisional policy: CPU/GPU cooling from %d C, target %d C, full protection %ld C, three >=120 C samples for shutdown, 5 ms sampling from %ld C or while cooling (100 ms below), 100 ms governor, %s\n",
		trips[0].temperature / 1000, trips[1].temperature / 1000,
		pmp_thermal.cooling.limits.full_cooling_mc / 1000,
		pmp_thermal.cooling.limits.fast_poll_mc / 1000,
		pmp_thermal.power.unbudgeted ?
		"no power budget (fan cooled; rail faults still restrict)" :
		"shared measured-rail power budget");
	pmp_thermal.ready = true;
	cpus_read_unlock();
	return 0;
fail:
	cpus_read_unlock();
	apple_pmp_thermal_cleanup();
	return ret;
}

static void apple_pmp_thermal_setup_work(struct work_struct *work)
{
	int ret;

	scoped_guard(mutex, &pmp_thermal.lifecycle_lock)
		ret = apple_pmp_thermal_setup();

	/* cpufreq policy creation is not a driver bind, so it need not retrigger
	 * deferred platform probes. Retry only this startup dependency while
	 * cpufreq keeps its unmanaged QoS ceiling and no ownership is claimed.
	 */
	if (ret == -EPROBE_DEFER) {
		if (!schedule_delayed_work(&pmp_thermal.setup_work, HZ)) {
			guard(mutex)(&pmp_thermal.lifecycle_lock);
			if (!pmp_thermal.ready)
				pmp_thermal.setup_paused = true;
		}
	} else if (ret) {
		pr_err("apple-pmp-thermal: setup failed: %d; cpufreq ownership retained\n", ret);
	}
}

static int apple_pmp_thermal_probe(struct platform_device *pdev)
{
	const struct apple_pmp_sensor_data *sensors = dev_get_platdata(&pdev->dev);
	int ret;

	if (!sensors || !sensors->read || !sensors->dev)
		return -EINVAL;
	/* Accept any Apple PMP v2 sensor provider (M1-M5). */
	if (!apple_pmp_compat_suffix(sensors->dev->of_node, "apple,", "-pmp-v2"))
		return -ENODEV;
	pmp_thermal.sensors = sensors;
	pmp_thermal.gpu_published = false;
	pmp_thermal.setup_paused = false;
	pmp_thermal.sleep_paused_ns = 0;
	pmp_thermal.cached_error = -EAGAIN;
	pmp_thermal.power_error = -EAGAIN;
	apple_pmp_gated_hold_reset(&pmp_thermal.hold);
	pmp_thermal.first_by_ns = 0;
	apple_pmp_idle_tracker_reset(&pmp_thermal.idle);
	apple_pmp_zone_notify_reset(&pmp_thermal.zone_notify);
	WRITE_ONCE(pmp_thermal.fault_disabled, false);
	pmp_thermal.failed_reader = NULL;
	pmp_thermal.critical = (struct apple_pmp_confirmation) {};
	pmp_thermal.shutdown_requested = false;
	pmp_thermal.critical_dumped = false;
	INIT_DELAYED_WORK(&pmp_thermal.setup_work, apple_pmp_thermal_setup_work);
	INIT_DELAYED_WORK(&pmp_thermal.power_work, apple_pmp_power_work);
	INIT_WORK(&pmp_thermal.fast_power_work, apple_pmp_fast_power_work);
	hrtimer_setup(&pmp_thermal.fast_power_timer, apple_pmp_fast_power_timer,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	pmp_thermal.gpu_cal_q10 = 1024;
	pmp_thermal.soc_nrg_cal_q10 = 1024;
	pmp_thermal.batt_on_ac = true;
	pmp_thermal.batt_soc_pct = 100;
	pmp_thermal.batt_temp_dc = 250;
	INIT_DELAYED_WORK(&pmp_thermal.poll_work, apple_pmp_poll_work);
	hrtimer_setup(&pmp_thermal.poll_timer, apple_pmp_poll_timer,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	ret = cpufreq_register_notifier(&apple_pmp_policy_nb, CPUFREQ_POLICY_NOTIFIER);
	if (ret)
		return ret;
	device_enable_async_suspend(&pdev->dev);
	schedule_delayed_work(&pmp_thermal.setup_work, 0);
	return 0;
}

/*
 * Deep sleep stops the PMP and s2idle parks all clusters in WFI: sampling on
 * through either sleep would read stopped/dark sensors and restrict the CPUs
 * and the GPU after wake. Nothing runs to heat the die from the first device
 * callback to the last, so pause both samplers across every system sleep.
 */
static int apple_pmp_thermal_prepare(struct device *dev)
{
	bool setup_pending;

	/*
	 * Stop and disable deferred setup retries before taking lifecycle_lock
	 * so a running setup_work cannot deadlock on the same lock and a late
	 * -EPROBE_DEFER retry cannot re-arm setup_work across sleep.
	 */
	setup_pending = disable_delayed_work_sync(&pmp_thermal.setup_work);

	guard(mutex)(&pmp_thermal.lifecycle_lock);
	if (setup_pending && !pmp_thermal.ready)
		pmp_thermal.setup_paused = true;
	if (pmp_thermal.polling)
		apple_pmp_poll_stop();
	if (pmp_thermal.power_polling) {
		apple_pmp_fast_power_stop();
		cancel_delayed_work_sync(&pmp_thermal.power_work);
	}
	scoped_guard(mutex, &pmp_thermal.lock)
		pmp_thermal.sleep_paused_ns = ktime_get_ns();
	pmp_thermal.sleep_paused = true;
	return 0;
}

static void apple_pmp_thermal_complete(struct device *dev)
{
	struct apple_pmp_power_policy *p = &pmp_thermal.power;
	bool resume_setup = false;

	guard(mutex)(&pmp_thermal.lifecycle_lock);
	if (!pmp_thermal.sleep_paused)
		return;
	pmp_thermal.sleep_paused = false;
	resume_setup = pmp_thermal.setup_paused && !pmp_thermal.ready;
	pmp_thermal.setup_paused = false;
	scoped_guard(mutex, &pmp_thermal.lock) {
		u64 now = ktime_get_ns();

		/*
		 * Paused time is neither a telemetry gap nor cool time to
		 * refill the bucket, while pre-suspend sample age and
		 * invalidated GPU publications are preserved across sleep
		 * and aborted suspends.
		 */
		apple_pmp_power_resume(p, pmp_thermal.sleep_paused_ns, now);
		pmp_thermal.hw_snap_valid = false;
		pmp_thermal.hw_pkg_snap_valid = false;
		pmp_thermal.soc_nrg_valid = false;
		p->fast_ns = 0;
		p->lp_ns = 0;
		pmp_thermal.sleep_paused_ns = 0;
		apple_pmp_gated_hold_resume(&pmp_thermal.hold, now);
		apple_pmp_idle_tracker_reset(&pmp_thermal.idle);
		if ((p->active & BIT(2)) && pmp_thermal.gpu_published) {
			if (p->last_ns && now >= p->last_ns &&
			    now - p->last_ns <= APPLE_PMP_POWER_STALE_NS) {
				apple_pmp_gpu_publish(pmp_thermal.sensors,
						      pmp_thermal.gpu_epoch,
						      max(p->level[2], pmp_thermal.guard_level),
						      p->last_ns);
			} else {
				pmp_thermal.gpu_published = false;
				apple_pmp_gpu_publish(pmp_thermal.sensors,
						      pmp_thermal.gpu_epoch,
						      8, 0);
			}
		}
	}
	enable_delayed_work(&pmp_thermal.setup_work);
	if (resume_setup)
		schedule_delayed_work(&pmp_thermal.setup_work, 0);
	if (pmp_thermal.power_polling) {
		queue_delayed_work(system_dfl_wq, &pmp_thermal.power_work,
				   msecs_to_jiffies(APPLE_PMP_POWER_POLL_MS));
		apple_pmp_fast_power_start();
	}
	if (pmp_thermal.polling)
		apple_pmp_poll_start();
}

static const struct dev_pm_ops apple_pmp_thermal_pm_ops = {
	.prepare = apple_pmp_thermal_prepare,
	.complete = apple_pmp_thermal_complete,
};

static void apple_pmp_thermal_remove(struct platform_device *pdev)
{
	cancel_delayed_work_sync(&pmp_thermal.setup_work);
	guard(mutex)(&pmp_thermal.lifecycle_lock);
	apple_pmp_thermal_cleanup();
	/* Only now: cpufreq waits for the references that the cleanup drops. */
	cpufreq_unregister_notifier(&apple_pmp_policy_nb, CPUFREQ_POLICY_NOTIFIER);
}

/*
 * A reboot or power-off tells the SMC the system is going down and then puts it
 * in atomic mode, which fails every ordinary read with -EIO. Left running, the
 * power reader logs an error every 500 ms until the machine resets, burying
 * whatever a stalled shutdown printed. Stop the reader. Its budgets go stale as
 * they would after failed reads, so the CPU/GPU fall back to their minimum
 * ceilings; the die sampler keeps running.
 */
static void apple_pmp_thermal_shutdown(struct platform_device *pdev)
{
	cancel_delayed_work_sync(&pmp_thermal.setup_work);
	apple_pmp_fast_power_stop();
	cancel_delayed_work_sync(&pmp_thermal.power_work);
}

static struct platform_driver apple_pmp_thermal_driver = {
	.probe = apple_pmp_thermal_probe,
	.remove = apple_pmp_thermal_remove,
	.shutdown = apple_pmp_thermal_shutdown,
	.driver = {
		.name = "apple-pmp-thermal",
		.pm = pm_sleep_ptr(&apple_pmp_thermal_pm_ops),
	},
};
module_platform_driver(apple_pmp_thermal_driver);
MODULE_ALIAS("platform:apple-pmp-thermal");

MODULE_DESCRIPTION("Apple Silicon PMP/CLPC package CPU/GPU thermal and power policy");
MODULE_LICENSE("Dual MIT/GPL");
