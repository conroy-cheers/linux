/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _LINUX_SOC_APPLE_PMP_POWER_POLICY_H
#define _LINUX_SOC_APPLE_PMP_POWER_POLICY_H

/* Provisional J713 measured-rail feedback, not Apple's power model/TDP.
 * Domains are PP0b (P CPU), PPbb (E CPU), PP1b (GPU). Their sum excludes
 * other SoC/system rails; independent die protection remains mandatory.
 * Slow temperature feedback adapts sustainable watts. A bounded energy bucket
 * permits bursts; neither a cool die spike nor missing telemetry refills it.
 * Units: mW, mJ, mC, monotonic ns. No floating point or per-OPP watt guesses.
 */
#define APPLE_PMP_BURST_MJ 600000LL
#define APPLE_PMP_BURST_MW 20000
#define APPLE_PMP_POWER_STALE_NS 3000000000ULL
#define APPLE_PMP_SUSTAINABLE_MIN_MW 4000
/*
 * Hold all active CPU/GPU domains at full power cut for 30 s after the last
 * SMC thermal-pressure sleep demand so chassis/skin heat can fall before
 * gradual release resumes.
 */
#define APPLE_PMP_SMC_PRESSURE_HOLD_NS 30000000000ULL

/*
 * J713 SMC/CLPC grounded Layer 3 parameters:
 * - Sustainable baseline: 10 W (ADT /arm-io/pmgr/clpc pkg-sustainable-power-target)
 * - Skin limits: 41.0 C lower / 42.0 C upper (SMC mlmS / mlMS), with a 3 C
 *   approach ramp starting at 38.0 C (matching SMC meU0/meU1 knee).
 * - Peak envelope while chassis skin is cool: 28 W on CPU+GPU rails
 *   (Layer 1 FAST-DIE-CE 110 C + LTS-VOLT-CAP 105 C/986 mV + 106-115 C die
 *   guard remain active independently).
 */
#define APPLE_PMP_J713_SUSTAINABLE_MW		10000
#define APPLE_PMP_J713_MIN_SUSTAINABLE_MW	5000
#define APPLE_PMP_J713_PEAK_MW			28000
#define APPLE_PMP_J713_MAX_MW			65000
#define APPLE_PMP_J713_SKIN_LOW_MC		41000
#define APPLE_PMP_J713_SKIN_HIGH_MC		42000
#define APPLE_PMP_J713_SKIN_RAMP_MC		3000
#define APPLE_PMP_J713_SKIN_SAFETY_MC		48000
#define APPLE_PMP_SMC_UNCAPPED_MW		99500U

/*
 * AppleT8132CLPC Layer 2 continuous PI PackageLimiter & DynamicSplit constants
 * (binary-verified from J713 DeviceTree.j713ap.adt + kernelcache.mac16g.macho):
 * - Effort scale: 0 .. APPLE_PMP_EFFORT_ONE (1,000,000 = uncapped, 0 = min OPP)
 * - pkg-avg-max-power            = 75.0 W (0x4b0000)
 * - pkg-avg-limiter-input-tc     = 900 ms, kp = 0.004330/W, ki = 0.01470/(W*s)
 * - pkg-lowpeak-limiter-input-tc = 60 ms,  kp = 0.015600/W, ki = 0.17300/(W*s)
 * - cpu-avg-limiter-input-tc     = 248 ms, kp = 0.040000/W, ki = 0.12000/(W*s)
 * - gpu-power-filter-tc          = 1000 ms
 * - pkg-dynamic-split-mode       = 1, cpu_frac in [0.22, 0.65], ki = 0.25/s
 */
#define APPLE_PMP_EFFORT_ONE			1000000
#define APPLE_PMP_CLPC_MAX_PKG_MW		75000
#define APPLE_PMP_CLPC_CPU_MAX_MW		28000
#define APPLE_PMP_CLPC_GPU_MAX_MW		20000
#define APPLE_PMP_CLPC_SPLIT_MIN_PPM		220000
#define APPLE_PMP_CLPC_SPLIT_MAX_PPM		650000
#define APPLE_PMP_CLPC_SPLIT_INIT_PPM		500000
/* J713 ADT cpu-high-e-threshold-{low,high}-p (Q16.16 W -> mW) */
#define APPLE_PMP_CLPC_HIGH_E_LOW_MW		6500
#define APPLE_PMP_CLPC_HIGH_E_HIGH_MW		11000
/* J713 ADT /arm-io/pmgr/clpc pkg-power-limit-spl-* piecewise-linear spline
 * (Q16.16 Watts/effort -> mW/ppm: t0=9.913 W, t1=t2=t3=49.969 W,
 * cpu_c0=0.069107, gpu_c0=0.241504).
 */
#define APPLE_PMP_SPL_T0_MW			9913
#define APPLE_PMP_SPL_T3_MW			49969
#define APPLE_PMP_SPL_CPU_C0_PPM		69107
#define APPLE_PMP_SPL_GPU_C0_PPM		241504
/*
 * J713 3-series (3S) bq40z651 pack & ApplePassthroughPPM battery droop model:
 * - Pack cell WeightedRa sum: BR1W + BR2W + BR3W (~287 mOhm warm full)
 *   + ~60 mOhm MOSFET/PCB/connector trace -> ~350 mOhm nominal 3S pack R_int.
 * - Weakest-cell UVLO floor: 3.10 V/cell (9300 mV 3S pack; 300 mV margin
 *   above POWER_SUPPLY_VOLTAGE_MIN_DESIGN = 9000 mV).
 * - cpms-batt2client = 0.80.
 */
#define APPLE_PMP_BATT_FLOOR_MV			9300
#define APPLE_PMP_BATT_NOMINAL_R_MOHM		350
#define APPLE_PMP_BATT_TRACE_R_MOHM		60
#define APPLE_PMP_BATT_MIN_R_MOHM		120
#define APPLE_PMP_BATT_MAX_R_MOHM		1800
#define APPLE_PMP_BATT_TO_PKG_PCT		80

#define APPLE_PMP_MAX_CLUSTERS			8
#define APPLE_PMP_MAX_PCORES			32

/*
 * Board- and SoC-independent CLPC / PPM policy calibration.
 * Defaults match J713 (M4 MacBook Air, 6E+4P, 3S fanless); on boot,
 * apple-pmp-thermal overrides these from Stage-2 DT properties projected
 * from iBoot's live ADT (/arm-io/pmgr/clpc, /ppm, /btm) and live CPU/battery
 * discovery, so every M1-M5 Air, Pro, Max, Mini, and Studio gets its exact
 * Apple factory calibration without per-board tables.
 */
struct apple_pmp_policy_cfg {
	/* Chassis & power envelope */
	int sustainable_mw;
	int min_sustainable_mw;
	int peak_mw;
	int max_pkg_mw;
	int max_allowed_mw;
	int cpu_max_mw;
	int gpu_max_mw;
	int lpm_mw;
	int skin_low_mc;
	int skin_high_mc;
	int skin_ramp_mc;
	int skin_safety_mc;
	/* CLPC input filter time constants (ms) */
	unsigned int pkg_avg_tc_ms;
	unsigned int pkg_lp_tc_ms;
	unsigned int cpu_avg_tc_ms;
	unsigned int cpu_lp_tc_ms;
	unsigned int gpu_avg_tc_ms;
	/* CLPC PackageLimiter PI gains (ppm/W and ppm/(W*s)) */
	unsigned int pkg_avg_kp_ppm;
	unsigned int pkg_avg_ki_ppm;
	unsigned int pkg_lp_kp_ppm;
	unsigned int pkg_lp_ki_ppm;
	unsigned int cpu_avg_kp_ppm;
	unsigned int cpu_avg_ki_ppm;
	unsigned int cpu_lp_kp_ppm;
	unsigned int cpu_lp_ki_ppm;
	/* PackageLimiter SPL spline knots & floors */
	int spl_t0_mw;
	int spl_t3_mw;
	int spl_cpu_c0_ppm;
	int spl_gpu_c0_ppm;
	/* DynamicSplit & scheduler hints */
	int split_min_ppm;
	int split_max_ppm;
	int high_e_low_mw;
	int high_e_high_mw;
	unsigned int rot_engage_mw;
	unsigned int rot_disengage_mw;
	unsigned int rot_min_cores;
	unsigned int util_target_mw;
	unsigned int perf_down_tc_ms;
	/* Topology & DRAM/Fabric rails */
	unsigned int nr_pcores;
	unsigned int pcore_consol_mw;
	unsigned int dcs_max_state;
	unsigned int soc_max_state;
	unsigned int fab_mem_sep_max;
	int mem_ratio_low_ppm;
	int mem_ratio_high_ppm;
	int fab_ratio_low_ppm;
	int fab_ratio_high_ppm;
	/* Battery / chassis capabilities */
	unsigned int battery_cells;	/* 0 = desktop, 3/4/6 = laptop */
	unsigned int batt_cell_floor_mv;
	unsigned int batt_to_pkg_pct;
	bool has_fan;
};

static inline struct apple_pmp_policy_cfg apple_pmp_policy_cfg_default(void)
{
	return (struct apple_pmp_policy_cfg) {
		.sustainable_mw = APPLE_PMP_J713_SUSTAINABLE_MW,
		.min_sustainable_mw = APPLE_PMP_J713_MIN_SUSTAINABLE_MW,
		.peak_mw = APPLE_PMP_J713_PEAK_MW,
		.max_pkg_mw = APPLE_PMP_CLPC_MAX_PKG_MW,
		.max_allowed_mw = APPLE_PMP_J713_MAX_MW,
		.cpu_max_mw = APPLE_PMP_CLPC_CPU_MAX_MW,
		.gpu_max_mw = APPLE_PMP_CLPC_GPU_MAX_MW,
		.lpm_mw = 5000,
		.skin_low_mc = APPLE_PMP_J713_SKIN_LOW_MC,
		.skin_high_mc = APPLE_PMP_J713_SKIN_HIGH_MC,
		.skin_ramp_mc = APPLE_PMP_J713_SKIN_RAMP_MC,
		.skin_safety_mc = APPLE_PMP_J713_SKIN_SAFETY_MC,
		.pkg_avg_tc_ms = 900,
		.pkg_lp_tc_ms = 60,
		.cpu_avg_tc_ms = 248,
		.cpu_lp_tc_ms = 16,
		.gpu_avg_tc_ms = 1000,
		.pkg_avg_kp_ppm = 4330,
		.pkg_avg_ki_ppm = 14700,
		.pkg_lp_kp_ppm = 15600,
		.pkg_lp_ki_ppm = 173000,
		.cpu_avg_kp_ppm = 40000,
		.cpu_avg_ki_ppm = 120000,
		.cpu_lp_kp_ppm = 2000,
		.cpu_lp_ki_ppm = 800000,
		.spl_t0_mw = APPLE_PMP_SPL_T0_MW,
		.spl_t3_mw = APPLE_PMP_SPL_T3_MW,
		.spl_cpu_c0_ppm = APPLE_PMP_SPL_CPU_C0_PPM,
		.spl_gpu_c0_ppm = APPLE_PMP_SPL_GPU_C0_PPM,
		.split_min_ppm = APPLE_PMP_CLPC_SPLIT_MIN_PPM,
		.split_max_ppm = APPLE_PMP_CLPC_SPLIT_MAX_PPM,
		.high_e_low_mw = APPLE_PMP_CLPC_HIGH_E_LOW_MW,
		.high_e_high_mw = APPLE_PMP_CLPC_HIGH_E_HIGH_MW,
		.rot_engage_mw = 3500,
		.rot_disengage_mw = 2500,
		.rot_min_cores = 2,
		.util_target_mw = 16000,
		.perf_down_tc_ms = 10,
		.nr_pcores = 4,
		.pcore_consol_mw = 2000,
		.dcs_max_state = 5,
		.soc_max_state = 3,
		.fab_mem_sep_max = 3,
		.mem_ratio_low_ppm = 150000,
		.mem_ratio_high_ppm = 300000,
		.fab_ratio_low_ppm = 80000,
		.fab_ratio_high_ppm = 200000,
		.battery_cells = 3,
		.batt_cell_floor_mv = 3100,
		.batt_to_pkg_pct = APPLE_PMP_BATT_TO_PKG_PCT,
		.has_fan = false,
	};
}

struct apple_pmp_smc_thermal {
	bool skin_valid;
	int skin_mc;
	int skin_low_mc;
	int skin_high_mc;
	bool smc_budget_valid;
	unsigned int smc_budget_mw;
	bool ptd_budget_valid;
	unsigned int ptd_budget_mw;
	bool ptd_fast_budget_valid;
	unsigned int ptd_fast_budget_mw;
	unsigned int ptd_camfloor_mw;
	bool pkg_valid;
	unsigned int pkg_mw;
	int tpl;
};

struct apple_pmp_power_policy {
	struct apple_pmp_policy_cfg cfg;
	/* zero_ns: the last zero CPU rail read since the last real sample, or 0. */
	unsigned long long last_ns, fast_ns, lp_ns, change_ns, tune_ns, zero_ns;
	unsigned long long smc_pressure_until_ns;
	long long credit_mj;
	int sustainable_mw, allowed_mw, allowed_100ms_mw, total_mw, filtered_mc;
	int pkg_rail_mw, soc_other_mw;
	int skin_mc, skin_low_mc, skin_high_mc;
	unsigned int smc_budget_mw, ptd_budget_mw, ptd_fast_budget_mw;
	int tpl;
	/* AppleT8132CLPC continuous PI PackageLimiter + DynamicSplit + 4 ms CPU lowpeak */
	int pkg_avg_mw, pkg_lp_mw, cpu_avg_mw, cpu_lp_mw, gpu_avg_mw;
	long long pkg_avg_q8, pkg_lp_q8, cpu_avg_q8, cpu_lp_q8, gpu_avg_q8;
	int pkg_avg_i, pkg_lp_i, cpu_i, cpu_lp_i, gpu_i;
	int pkg_effort, cpu_avg_effort, cpu_lp_effort, cpu_effort, gpu_effort;
	int mem_spl_effort, cpu_spl_effort, gpu_spl_effort;
	/* AppleT8132CLPC MemoryLimiter & FabricLimiter (DRAM/Fabric P-state governor) */
	int mem_ratio_ppm, fab_ratio_ppm;
	int mem_lim_i, fab_lim_i;
	int mem_lim_effort, fab_lim_effort;
	unsigned int dcs_cap_state; /* 0..5 (5 = uncapped) */
	unsigned int soc_cap_state; /* 0..3 (3 = uncapped) */
	int camfloor_mw;
	int cluster_effort[2]; /* 0 = P-cluster, 1 = E-cluster (0..1,000,000) */
	int pkg_limit_mw, cpu_limit_mw, gpu_limit_mw;
	int cpu_frac_ppm;
	unsigned int rec_p_cores;
	bool clpc_pi_active;
	bool high_e;
	bool low_power_mode;
	/* J713 ApplePassthroughPPM 4-RC battery impedance & voltage-droop model */
	bool on_ac;
	unsigned long long batt_last_ns;
	unsigned int batt_mv, batt_cell_min_mv, batt_mw, batt_r_mohm, batt_r0_mohm;
	unsigned int batt_v_oc_mv, batt_vcut_mv, batt_limit_mw, batt_droop_mw;
	unsigned int batt_wc_min_mv, batt_vdd_mv;
	int batt_wc_peak_ma;
	unsigned int batt_prev_mv, batt_prev_ma;
	unsigned int batt_upo_count;
	unsigned int batt_upo_flags;
	unsigned int batt_upo_status;
	unsigned int batt_upo_thresh;
	unsigned int batt_btrs_pct;
	long long batt_rc_i_q8[4]; /* Q8 mA currents for tau = 1s, 3.33s, 33.3s, 50s */
	int batt_soc_pct, batt_temp_dc;
	/* AppleT8132CLPC ANEForcedIdleLimiter PI (0xfffffe0009fb2da8) */
	int ane_avg_q8, ane_avg_mw, ane_pi_i, ane_effort;
	unsigned int ane_duty_permille;
	/* Skin-driven thermal mitigators (charger + display backlight) */
	bool thermal_chg_throttled;
	unsigned int thermal_bl_cap_pct;
	unsigned int level[3], next_release, good;
	unsigned int active, smc_pressure_events;
	bool initialized, fault, unbudgeted, smc_active;
};

/* SMC little-endian IEEE binary32 positive scalar -> milli-units (mW or mC). */
static inline bool apple_pmp_float_milli_decode(unsigned int bits,
						unsigned int max_milli,
						unsigned int *out)
{
	unsigned int exponent = (bits >> 23) & 255;
	unsigned long long value;

	if ((bits >> 31) || exponent > 135)
		return false;
	if (exponent < 100) {
		*out = 0;
		return true;
	}
	value = ((bits & 0x7fffff) | 0x800000ULL) * 1000ULL;
	value >>= 150 - exponent;
	if (value > max_milli)
		return false;
	*out = value;
	return true;
}

/* SMC little-endian IEEE binary32 Watts -> mW. Reject NaN/Inf, negative,
 * or >50 W per rail rather than overflowing or interpreting errors as idle.
 */
static inline bool apple_pmp_power_decode(unsigned int bits, unsigned int *mw)
{
	unsigned int exponent = (bits >> 23) & 255;
	unsigned long long value;

	if ((bits >> 31) || exponent > 132)
		return false;
	if (exponent < 100) {
		*mw = 0;
		return true;
	}
	value = ((bits & 0x7fffff) | 0x800000ULL) * 1000;
	value >>= 150 - exponent;
	if (value > 50000)
		return false;
	*mw = value;
	return true;
}

static inline void apple_pmp_power_init_cfg(struct apple_pmp_power_policy *s,
					    const struct apple_pmp_policy_cfg *cfg)
{
	struct apple_pmp_policy_cfg c = cfg ? *cfg : apple_pmp_policy_cfg_default();
	unsigned int cells = c.battery_cells;
	unsigned int floor_mv = cells ? (cells * (c.batt_cell_floor_mv ?: 3100U)) : 0U;
	unsigned int dcs_max = c.dcs_max_state ?: 5U;
	unsigned int soc_max = c.soc_max_state ?: 3U;
	unsigned int max_p = c.nr_pcores ?: 4U;

	if (!c.max_pkg_mw)
		c.max_pkg_mw = APPLE_PMP_CLPC_MAX_PKG_MW;
	if (!c.max_allowed_mw)
		c.max_allowed_mw = APPLE_PMP_J713_MAX_MW;

	*s = (struct apple_pmp_power_policy) {
		.cfg = c,
		.sustainable_mw = 8000, .allowed_mw = 8000,
		.allowed_100ms_mw = c.max_allowed_mw,
		.mem_spl_effort = APPLE_PMP_EFFORT_ONE,
		.cpu_spl_effort = APPLE_PMP_EFFORT_ONE,
		.gpu_spl_effort = APPLE_PMP_EFFORT_ONE,
		.mem_lim_i = APPLE_PMP_EFFORT_ONE,
		.fab_lim_i = APPLE_PMP_EFFORT_ONE,
		.mem_lim_effort = APPLE_PMP_EFFORT_ONE,
		.fab_lim_effort = APPLE_PMP_EFFORT_ONE,
		.dcs_cap_state = dcs_max,
		.soc_cap_state = soc_max,
		.cpu_frac_ppm = APPLE_PMP_CLPC_SPLIT_INIT_PPM,
		.rec_p_cores = max_p,
		.on_ac = true,
		.batt_r_mohm = cells ? (cells * 100U + APPLE_PMP_BATT_TRACE_R_MOHM) : 0U,
		.batt_r0_mohm = cells ? (cells * 50U + 40U) : 0U,
		.batt_vcut_mv = floor_mv,
		.batt_limit_mw = c.max_allowed_mw,
		.batt_droop_mw = c.max_allowed_mw,
		.batt_soc_pct = 100,
		.batt_temp_dc = 250,
		.batt_btrs_pct = 100,
		.ane_pi_i = APPLE_PMP_EFFORT_ONE,
		.ane_effort = APPLE_PMP_EFFORT_ONE,
		.ane_duty_permille = 1000,
		.thermal_bl_cap_pct = 100,
		.level = {8, 8, 8}, .fault = true,
		.active = 7,
	};
}

static inline void apple_pmp_power_init(struct apple_pmp_power_policy *s)
{
	apple_pmp_power_init_cfg(s, NULL);
}

/* A Mac whose fan the SMC appears to run on the heat the SoC makes: the
 * energy budget above is the fanless Airs' and takes that heat away, so the
 * fan stops and power stays near the floor. Such a board keeps the die guard as its
 * limit; the rails are still read, and a fault or a gap in them still selects
 * full protection and recovers one step per second, as on the Airs.
 */
static inline void apple_pmp_power_init_unbudgeted(struct apple_pmp_power_policy *s)
{
	apple_pmp_power_init(s);
	s->sustainable_mw = 0;
	s->allowed_mw = 0;
	s->unbudgeted = true;
}

/* A newly attached consumer starts restricted. An absent consumer cannot
 * absorb releases or be selected as a way to reduce measured consumption.
 */
static inline void apple_pmp_power_set_active(struct apple_pmp_power_policy *s,
					    unsigned int active)
{
	for (unsigned int i = 0; i < 3; i++) {
		if (!(active & (1U << i)))
			s->level[i] = 0;
		else if (!(s->active & (1U << i)))
			s->level[i] = 8;
	}
	s->active = active & 7;
}

static inline void apple_pmp_power_fail(struct apple_pmp_power_policy *s)
{
	for (unsigned int i = 0; i < 3; i++)
		s->level[i] = s->active & (1U << i) ? 8 : 0;
	s->pkg_effort = 0;
	s->cpu_avg_effort = 0;
	s->cpu_lp_effort = 0;
	s->cpu_effort = 0;
	s->gpu_effort = 0;
	s->cluster_effort[0] = 0;
	s->cluster_effort[1] = 0;
	s->rec_p_cores = 1;
	s->clpc_pi_active = false;
	s->high_e = false;
	s->mem_lim_effort = 0;
	s->fab_lim_effort = 0;
	s->dcs_cap_state = 1;
	s->soc_cap_state = 1;
	s->ane_effort = 250000;
	s->ane_duty_permille = 250;
	s->fault = true;
	s->good = 0;
}

/*
 * SMC firmware signalled thermal-pressure sleep: slash every active CPU/GPU
 * domain to minimum power immediately, drain burst credit, drop the sustained
 * budget to its floor, and hold until APPLE_PMP_SMC_PRESSURE_HOLD_NS elapses
 * after the latest SMC demand.
 */
static inline void apple_pmp_power_smc_pressure(struct apple_pmp_power_policy *s,
						unsigned long long now)
{
	for (unsigned int i = 0; i < 3; i++)
		s->level[i] = s->active & (1U << i) ? 8 : 0;
	s->credit_mj = 0;
	if (!s->unbudgeted) {
		s->sustainable_mw = APPLE_PMP_SUSTAINABLE_MIN_MW;
		s->allowed_mw = APPLE_PMP_SUSTAINABLE_MIN_MW;
	}
	s->smc_pressure_until_ns = now + APPLE_PMP_SMC_PRESSURE_HOLD_NS;
	s->smc_pressure_events++;
	s->change_ns = now;
}

static inline bool apple_pmp_power_smc_pressure_active(const struct apple_pmp_power_policy *s,
						       unsigned long long now)
{
	return s->smc_pressure_until_ns && now < s->smc_pressure_until_ns;
}

/* Shift policy timestamps forward by the paused span across system sleep or an
 * aborted suspend so paused time neither counts as a telemetry gap nor refills
 * the energy bucket, while preserving the pre-suspend sample age and any
 * already-expired budget.
 */
static inline void apple_pmp_power_resume(struct apple_pmp_power_policy *s,
					  unsigned long long pause_ns,
					  unsigned long long now)
{
	unsigned long long paused;

	if (!pause_ns || now <= pause_ns)
		return;
	paused = now - pause_ns;
	if (s->last_ns && s->last_ns <= pause_ns)
		s->last_ns += paused;
	if (s->fast_ns && s->fast_ns <= pause_ns)
		s->fast_ns += paused;
	if (s->lp_ns && s->lp_ns <= pause_ns)
		s->lp_ns += paused;
	if (s->batt_last_ns && s->batt_last_ns <= pause_ns)
		s->batt_last_ns += paused;
	if (s->zero_ns && s->zero_ns <= pause_ns)
		s->zero_ns += paused;
	if (s->change_ns && s->change_ns <= pause_ns)
		s->change_ns += paused;
	if (s->tune_ns && s->tune_ns <= pause_ns)
		s->tune_ns += paused;
	if (s->smc_pressure_until_ns && s->smc_pressure_until_ns > pause_ns)
		s->smc_pressure_until_ns += paused;
}

/* Release the largest weighted restriction, round-robin on ties. */
static inline void apple_pmp_power_release(struct apple_pmp_power_policy *s,
					   unsigned long long now,
					   const unsigned int weight[3])
{
	unsigned int i, chosen = 3;

	for (i = 0; i < 3; i++) {
		unsigned int candidate = (s->next_release + i) % 3;

		if ((s->active & (1U << candidate)) && s->level[candidate] &&
		    (chosen == 3 ||
		    s->level[candidate] * weight[candidate] >
		    s->level[chosen] * weight[chosen]))
			chosen = candidate;
	}
	if (chosen < 3) {
		s->level[chosen]--;
		s->next_release = (chosen + 1) % 3;
	}
	s->change_ns = now;
}

/* Time since the SMC last answered a rail read. A zero CPU rail read is an
 * answer: apple_pmp_power_missing() bounds a run of them itself, so a real
 * sample after a held run is no telemetry gap.
 */
static inline unsigned long long apple_pmp_power_since(const struct apple_pmp_power_policy *s,
						       unsigned long long now)
{
	unsigned long long seen = s->zero_ns > s->last_ns ? s->zero_ns : s->last_ns;

	return seen ? now - seen : 0;
}

/* On an unbudgeted board die temperature does not drive an energy bucket.
 * While every die sensor is dark (-ENODATA) and the SMC rails were read, keep
 * the rail sum and sample timestamp current so a >2 s idle dark span does not
 * trip the gap fault on the next valid die reading. A genuine >2 s telemetry
 * gap still fails closed, and any prior fault stays latched until valid die
 * samples confirm recovery.
 */
static inline void apple_pmp_power_dark(struct apple_pmp_power_policy *s,
					unsigned long long now,
					const unsigned int mw[3])
{
	unsigned long long dt = s->last_ns ? now - s->last_ns : 0;
	unsigned int i;

	if (!s->unbudgeted)
		return;
	if (apple_pmp_power_since(s, now) > 2000000000ULL) {
		apple_pmp_power_fail(s);
		s->last_ns = now;
		s->zero_ns = 0;
		return;
	}
	s->zero_ns = 0;
	if (s->last_ns && dt < 400000000ULL)
		return;
	s->last_ns = now;
	s->total_mw = 0;
	for (i = 0; i < 3; i++)
		if (s->active & (1U << i))
			s->total_mw += mw[i];
}

/* A rail read that the SMC answered with zero on both CPU rails carries no
 * sample. An unbudgeted board takes no limit from the rails, so it holds the
 * levels while the zero read comes at most 2 s after the last real sample, and
 * fails closed on every zero read after that. The time of the last real sample
 * never moves: the CPU guard and the GPU still expire the levels
 * APPLE_PMP_POWER_STALE_NS after it, and only a real sample starts recovery.
 * A budgeted board fails closed at once, as before, so missing telemetry never
 * refills its energy bucket. Returns true if held.
 */
static inline bool apple_pmp_power_missing(struct apple_pmp_power_policy *s,
					   unsigned long long now)
{
	if (!s->unbudgeted) {
		apple_pmp_power_fail(s);
		s->last_ns = now;
		return false;
	}
	s->zero_ns = now;
	if (s->last_ns && now - s->last_ns <= 2000000000ULL)
		return true;
	apple_pmp_power_fail(s);
	return false;
}

static inline void apple_pmp_power_sample(struct apple_pmp_power_policy *s,
		unsigned long long now, const unsigned int mw[3], int mc, int error)
{
	unsigned long long dt = s->last_ns ? now - s->last_ns : 0;
	unsigned long long ms = dt / 1000000ULL;
	/* Prefer graphics throughput when all domains contend. These are policy
	 * weights, not watt estimates/reservations: idle GPU capacity remains
	 * available to CPUs. Equal P/E weights, 4x GPU weight, round-robin ties.
	 */
	static const unsigned int weight[3] = {1, 1, 4};
	unsigned int i, chosen = 3;
	bool gap = apple_pmp_power_since(s, now) > 2000000000ULL;

	if (error || gap) {
		apple_pmp_power_fail(s);
		s->last_ns = now;
		s->zero_ns = 0;
		return;
	}
	s->zero_ns = 0;
	/* Repeated reads do not advance the control clock or confirmation. */
	if (s->last_ns && dt < 400000000ULL)
		return;
	s->last_ns = now;
	s->total_mw = 0;
	for (i = 0; i < 3; i++)
		if (s->active & (1U << i))
			s->total_mw += mw[i];
	if (!s->initialized) {
		s->initialized = true;
		s->credit_mj = mc < 75000 && !s->unbudgeted ? APPLE_PMP_BURST_MJ : 0;
		s->filtered_mc = mc;
		s->tune_ns = now;
	}
	if (++s->good > 3)
		s->good = 3;
	if (s->good < 3)
		return;
	s->fault = false;
	s->filtered_mc += (mc - s->filtered_mc) * (long long)ms / (long long)(5000 + ms);
	if (apple_pmp_power_smc_pressure_active(s, now)) {
		for (i = 0; i < 3; i++)
			s->level[i] = s->active & (1U << i) ? 8 : 0;
		s->credit_mj = 0;
		if (!s->unbudgeted) {
			s->sustainable_mw = APPLE_PMP_SUSTAINABLE_MIN_MW;
			s->allowed_mw = APPLE_PMP_SUSTAINABLE_MIN_MW;
		}
		s->change_ns = now;
		return;
	}
	s->smc_pressure_until_ns = 0;
	if (s->unbudgeted) {
		/* Release one step per second; nothing restricts again. */
		if (now - s->change_ns >= 1000000000ULL)
			apple_pmp_power_release(s, now, weight);
		return;
	}
	if (s->total_mw > s->sustainable_mw)
		s->credit_mj -= (s->total_mw - s->sustainable_mw) * (long long)ms / 1000;
	else if (mc < 75000)
		s->credit_mj += (s->sustainable_mw - s->total_mw) * (long long)ms / 1000;
	if (s->credit_mj < 0)
		s->credit_mj = 0;
	if (s->credit_mj > APPLE_PMP_BURST_MJ)
		s->credit_mj = APPLE_PMP_BURST_MJ;
	/* Do not infer sustainable watts from a permitted short hot burst.
	 * Once its energy is spent, regulate toward 85 C with a 3 C deadband.
	 */
	if (now - s->tune_ns >= 2000000000ULL) {
		s->tune_ns = now;
		if (!s->credit_mj) {
			if (s->filtered_mc > 88000)
				s->sustainable_mw -= (s->filtered_mc - 85000) / 20;
			else if (s->filtered_mc < 82000 &&
				 (s->level[0] || s->level[1] || s->level[2]))
				s->sustainable_mw += 125;
			if (s->sustainable_mw < 4000)
				s->sustainable_mw = 4000;
			if (s->sustainable_mw > 16000)
				s->sustainable_mw = 16000;
		}
	}
	/* Spend at most the remaining energy in the next one-second window.
	 * This tapers the final burst instead of overspending a tiny last credit.
	 */
	s->allowed_mw = s->sustainable_mw +
		(s->credit_mj < APPLE_PMP_BURST_MW - s->sustainable_mw ?
		 s->credit_mj : APPLE_PMP_BURST_MW - s->sustainable_mw);
	if (now - s->change_ns < 1000000000ULL)
		return;
	if (s->total_mw > s->allowed_mw + 500) {
		/* Restrict the largest weight-normalized measured consumer that can yield.
		 * An idle CPU does not reserve watts that the GPU could use (or vice versa).
		 */
		for (i = 0; i < 3; i++)
			if ((s->active & (1U << i)) && s->level[i] < 8 && (chosen == 3 ||
			    mw[i] * weight[chosen] > mw[chosen] * weight[i]))
				chosen = i;
		if (chosen < 3)
			s->level[chosen]++;
		s->change_ns = now;
	} else if (s->total_mw < s->allowed_mw - 1000) {
		/* Release the largest weighted restriction, round-robin on ties.
		 * This restores graphics headroom before spending it on CPU stress.
		 * Fault recovery still restores only one step per elapsed interval.
		 */
		apple_pmp_power_release(s, now, weight);
	}
}

static inline int apple_pmp_clamp_i(long long v, int lo, int hi)
{
	if (v < lo)
		return lo;
	if (v > hi)
		return hi;
	return (int)v;
}

/*
 * Exact J713 AppleT8132CLPC piecewise-linear SPL mapping (PackageLimiter::update1s
 * -> clpc::memory::DVFManager::set1sLimit): maps pkg_lim_mw across [t0..t3]
 * = [9913..49969] mW to effort in [c0_ppm..1,000,000].
 */
static inline int apple_pmp_spl_effort_cfg(int pkg_lim_mw, int t0_mw,
					   int t3_mw, int c0_ppm)
{
	long long span;

	if (t3_mw <= t0_mw) {
		t0_mw = APPLE_PMP_SPL_T0_MW;
		t3_mw = APPLE_PMP_SPL_T3_MW;
	}
	span = (long long)t3_mw - (long long)t0_mw;
	if (pkg_lim_mw <= t0_mw)
		return c0_ppm;
	if (pkg_lim_mw >= t3_mw)
		return APPLE_PMP_EFFORT_ONE;
	return apple_pmp_clamp_i(c0_ppm +
				 ((long long)(APPLE_PMP_EFFORT_ONE - c0_ppm) *
				  (long long)(pkg_lim_mw - t0_mw)) / span,
				 c0_ppm, APPLE_PMP_EFFORT_ONE);
}

static inline int apple_pmp_spl_effort(int pkg_lim_mw, int c0_ppm)
{
	return apple_pmp_spl_effort_cfg(pkg_lim_mw, APPLE_PMP_SPL_T0_MW,
					APPLE_PMP_SPL_T3_MW, c0_ppm);
}

static inline void apple_pmp_apply_cpu_effort(struct apple_pmp_power_policy *s)
{
	int p_eff, e_eff;

	s->cpu_effort = s->cpu_avg_effort < s->cpu_lp_effort ?
			s->cpu_avg_effort : s->cpu_lp_effort;
	/* P-cluster takes full CPU effort; keep E-cluster high until cpu_effort < 35% */
	p_eff = s->cpu_effort;
	if (s->cpu_effort >= 350000)
		e_eff = APPLE_PMP_EFFORT_ONE;
	else
		e_eff = apple_pmp_clamp_i(((long long)s->cpu_effort * APPLE_PMP_EFFORT_ONE) /
					  350000LL, 0, APPLE_PMP_EFFORT_ONE);
	s->cluster_effort[0] = p_eff;
	s->cluster_effort[1] = e_eff;
	s->level[0] = (unsigned int)((8LL * (APPLE_PMP_EFFORT_ONE - p_eff) +
				      APPLE_PMP_EFFORT_ONE / 2) / APPLE_PMP_EFFORT_ONE);
	s->level[1] = (unsigned int)((8LL * (APPLE_PMP_EFFORT_ONE - e_eff) +
				      APPLE_PMP_EFFORT_ONE / 2) / APPLE_PMP_EFFORT_ONE);
}

/* J713 ADT /arm-io/pmgr/clpc: pkg-lpm-power-target = 5.0 W */
#define APPLE_PMP_J713_LPM_MW		5000

/*
 * J713 ApplePassthroughPPM 4-RC 3-series battery impedance & voltage-droop model
 * (grounded in kernelcache ApplePPMBatteryModel4RC + J713 /arm-io/pmgr/ppm
 * cpms-dt-curve[0..1] + cpms-batt2client = 0.80):
 * - Exact 4-RC pole frequencies from ApplePPMBatteryModel4RC rodata:
 *     f = [1.00, 0.30, 0.03, 0.02] Hz  (tau = [1.0, 3.33, 33.3, 50.0] s)
 *     1 - exp(-1.0 * f) = [0.632121, 0.259182, 0.029554, 0.019801]
 * - Anchors 3S DC impedance from SMC BR1W+BR2W+BR3W (+ 60 mOhm trace) and
 *   optional 15-point BR00..BR14 TI Impedance Track RaTable, refines ohmic R0
 *   online via 12 ms dV/dI (runHFE), tracks weakest cell voltage (BCMW), and
 *   computes exact 10 ms (Pu droop) & 1000 ms (Ps pulse) power ceilings.
 * - Never restricts while on AC power.
 */
static inline void apple_pmp_battery_set_upo(struct apple_pmp_power_policy *s,
					     unsigned int upo_count,
					     unsigned int upo_flags)
{
	s->batt_upo_count = upo_count;
	s->batt_upo_flags = upo_flags;
}

static inline void apple_pmp_battery_set_runtime(struct apple_pmp_power_policy *s,
						 unsigned int btrs_pct,
						 unsigned int upo_status,
						 unsigned int upo_thresh)
{
	s->batt_btrs_pct = (btrs_pct > 0 && btrs_pct <= 100U) ? btrs_pct : 100U;
	s->batt_upo_status = upo_status;
	s->batt_upo_thresh = upo_thresh;
}

static inline void apple_pmp_battery_update(struct apple_pmp_power_policy *s,
					    unsigned long long now_ns,
					    bool on_ac, unsigned int volt_mv,
					    unsigned int batt_mw,
					    int soc_pct, int temp_dc,
					    unsigned int smc_r_mohm,
					    unsigned int cell_min_mv,
					    unsigned int vcut_mv,
					    const unsigned int *ra_table)
{
	/* J713 ADT /arm-io/pmgr/ppm cpms-dt-curve[0] (droop) & [1] (pulse_power.s) */
	static const unsigned int dt_x[7] = { 1, 43, 85, 127, 170, 213, 255 };
	static const unsigned int dt_y0[7] = {
		49969, 43289, 36623, 29950, 23270, 16585, 9913
	};
	static const unsigned int dt_y1[7] = {
		42437, 36499, 30574, 24642, 18704, 12761, 6830
	};
	/* Exact ApplePPMBatteryModel4RC time constants (ms) & horizon step factors (Q16) */
	static const unsigned int rc_tau_ms[4] = { 1000, 3333, 33333, 50000 };
	static const unsigned int rc_w_pct[4] = { 15, 15, 15, 10 }; /* 55% polar + 45% R0 */
	static const unsigned int rc_k10_q16[4] = { 652, 196, 20, 13 };       /* 1-e^(-0.01*f) */
	static const unsigned int rc_k1s_q16[4] = { 41427, 16986, 1937, 1298 }; /* 1-e^(-1.0*f) */

	unsigned int cells = s->cfg.battery_cells;
	unsigned int cell_floor_mv = s->cfg.batt_cell_floor_mv ?: 3100U;
	unsigned int pack_floor_mv = cells * cell_floor_mv;
	unsigned int pack_min_v = cells * 2700U;
	unsigned int pack_max_v = cells * 5000U;
	unsigned int pack_knee_v = cells * 3600U;
	unsigned int pack_upo_cap_v = cells * 3500U;
	unsigned int batt_to_pkg = s->cfg.batt_to_pkg_pct ?: APPLE_PMP_BATT_TO_PKG_PCT;
	unsigned int max_allow = s->cfg.max_allowed_mw > 0 ?
				 (unsigned int)s->cfg.max_allowed_mw :
				 APPLE_PMP_J713_MAX_MW;
	unsigned int i_ma, r_dc_cell, r_dc_scaled, r0_model, r0, r_rc[4];
	unsigned int r_eff_10ms, r_eff_1s, v_eff_mv, v_cut, v_oc_10ms, v_oc_1s;
	unsigned int p_droop_10ms, p_droop_1s, p_curve0_mw, p_curve1_mw;
	unsigned int target_1s_mw, target_droop_mw;
	unsigned int v_stress = 0, soc_stress = 0, cold_stress = 0, idx;
	unsigned long long dt_ms = 12;
	long long v_pol_tot_uv = 0, v_pol_10_uv = 0, v_pol_1s_uv = 0;
	unsigned int j, k;

	/* Desktops (0S / no battery): stay uncapped and on AC */
	if (!cells) {
		s->on_ac = true;
		s->batt_limit_mw = max_allow;
		s->batt_droop_mw = max_allow;
		s->batt_last_ns = now_ns;
		return;
	}

	s->on_ac = on_ac;
	if (volt_mv)
		s->batt_mv = volt_mv;
	if (cell_min_mv >= 2500 && cell_min_mv <= 4600)
		s->batt_cell_min_mv = cell_min_mv;
	s->batt_mw = batt_mw;
	if (soc_pct >= 0 && soc_pct <= 100)
		s->batt_soc_pct = soc_pct;
	if (temp_dc >= -300 && temp_dc <= 900)
		s->batt_temp_dc = temp_dc;
	if (vcut_mv >= cells * 2500U && vcut_mv <= cells * 3700U)
		s->batt_vcut_mv = vcut_mv + cells * 100U;
	else if (!s->batt_vcut_mv)
		s->batt_vcut_mv = pack_floor_mv;
	v_cut = s->batt_vcut_mv > pack_floor_mv ? s->batt_vcut_mv : pack_floor_mv;
	/*
	 * ApplePassthroughPPM::setExternal1sUPOAvoidanceBudget (UPOC/UPOF):
	 * after a brownout event, raise the pack voltage cutoff by +150 mV/cell
	 * (capped at 3.5 V/cell) to prevent repeat UPOs.
	 */
	if (s->batt_upo_count > 0 || s->batt_upo_flags != 0 ||
	    s->batt_upo_status != 0 || s->batt_upo_thresh > 0) {
		v_cut += cells * 150U;
		if (v_cut > pack_upo_cap_v)
			v_cut = pack_upo_cap_v;
	}

	if (smc_r_mohm >= APPLE_PMP_BATT_MIN_R_MOHM &&
	    smc_r_mohm <= APPLE_PMP_BATT_MAX_R_MOHM * (cells >= 6 ? 2U : 1U)) {
		if (!s->batt_r_mohm)
			s->batt_r_mohm = smc_r_mohm;
		else
			s->batt_r_mohm = (unsigned int)((int)s->batt_r_mohm +
							((int)smc_r_mohm - (int)s->batt_r_mohm) / 4);
	} else if (!s->batt_r_mohm) {
		s->batt_r_mohm = cells * 100U + APPLE_PMP_BATT_TRACE_R_MOHM;
	}

	if (on_ac || volt_mv < pack_min_v || volt_mv > pack_max_v) {
		s->batt_limit_mw = max_allow;
		s->batt_droop_mw = max_allow;
		s->batt_prev_mv = 0;
		s->batt_prev_ma = 0;
		s->batt_last_ns = now_ns;
		s->batt_v_oc_mv = volt_mv;
		for (k = 0; k < 4; k++)
			s->batt_rc_i_q8[k] = 0;
		return;
	}

	if (s->batt_last_ns && now_ns > s->batt_last_ns) {
		dt_ms = (now_ns - s->batt_last_ns) / 1000000ULL;
		if (dt_ms < 1)
			dt_ms = 1;
		else if (dt_ms > 5000)
			dt_ms = 5000;
	}
	s->batt_last_ns = now_ns;

	i_ma = (unsigned int)(((unsigned long long)batt_mw * 1000ULL) / volt_mv);

	/*
	 * 3S pack cell DC impedance (excluding fixed PCB/FET trace) with
	 * Arrhenius temperature scaling + optional real 15-point BR00..BR14 RaTable
	 * low-SoC rise factor.
	 */
	r_dc_cell = s->batt_r_mohm > APPLE_PMP_BATT_TRACE_R_MOHM ?
		    s->batt_r_mohm - APPLE_PMP_BATT_TRACE_R_MOHM : 60U;
	{
		unsigned int t_mult_q8 = 256U; /* 1.00x at >= 20 C */

		if (s->batt_temp_dc < 200) {
			if (s->batt_temp_dc >= 100) {
				/* +3% per C between 10 C and 20 C */
				t_mult_q8 += (unsigned int)((200 - s->batt_temp_dc) * 77) / 100U;
			} else {
				/* +30% at 10 C, +6% per C below 10 C, cap 2.5x */
				unsigned int cold_dc = (unsigned int)(100 - s->batt_temp_dc);
				unsigned int extra = (cold_dc * 154U) / 100U;

				t_mult_q8 = 333U + (extra > 307U ? 307U : extra);
			}
		}
		r_dc_scaled = (r_dc_cell * t_mult_q8) >> 8;
	}

	if (ra_table && s->batt_soc_pct < 25) {
		/* Map SoC (100% -> grid 0, 0% -> grid 14) onto real BR00..BR14 table */
		unsigned int g = (unsigned int)((100 - s->batt_soc_pct) * 14) / 100U;
		unsigned int ra_ref = ra_table[7] >= 20 ? ra_table[7] : 100U;
		unsigned int ra_cur = ra_table[g > 14 ? 14 : g];

		if (ra_cur > ra_ref) {
			unsigned int mult_q8 = (ra_cur * 256U) / ra_ref;

			if (mult_q8 > 768U) /* cap 3.0x */
				mult_q8 = 768U;
			r_dc_scaled = (r_dc_scaled * mult_q8) >> 8;
		}
	} else if (s->batt_soc_pct < 20) {
		r_dc_scaled += (unsigned int)(20 - s->batt_soc_pct) * 20U;
	}
	if (r_dc_scaled < 60U)
		r_dc_scaled = 60U;
	if (r_dc_scaled > 2100U)
		r_dc_scaled = 2100U;

	/* Split into ohmic R0 (45% cell + trace) + 4 RC polarization branches (55%) */
	r0_model = (r_dc_scaled * 45U) / 100U + APPLE_PMP_BATT_TRACE_R_MOHM;
	for (k = 0; k < 4; k++)
		r_rc[k] = (r_dc_scaled * rc_w_pct[k]) / 100U;

	if (!s->batt_r0_mohm)
		s->batt_r0_mohm = r0_model;

	/* Online HFE (runHFE): 12 ms sharp dV/dI directly observes ohmic R0 */
	if (s->batt_prev_mv >= pack_min_v) {
		int dv = (int)s->batt_prev_mv - (int)volt_mv;
		int di = (int)i_ma - (int)s->batt_prev_ma;

		if ((dv > 0 && di >= 500) || (dv < 0 && di <= -500)) {
			int r0_obs = apple_pmp_clamp_i((dv * 1000) / di, 80, 1200);

			s->batt_r0_mohm = (unsigned int)((int)s->batt_r0_mohm +
							 (r0_obs - (int)s->batt_r0_mohm) / 4);
		} else {
			/* Gently track model R0 across temperature/SoC drift */
			s->batt_r0_mohm = (unsigned int)((int)s->batt_r0_mohm +
							 ((int)r0_model - (int)s->batt_r0_mohm) / 32);
		}
	}
	s->batt_prev_mv = volt_mv;
	s->batt_prev_ma = i_ma;
	r0 = s->batt_r0_mohm;

	/*
	 * Exact ApplePPMBatteryModel4RC::updateBranchCurrents:
	 *   i_branch[k] += (1 - exp(-dt / tau[k])) * (i_batt - i_branch[k])
	 */
	for (k = 0; k < 4; k++) {
		unsigned long long alpha_q20 =
			(dt_ms * 1048576ULL) / ((unsigned long long)rc_tau_ms[k] + (dt_ms >> 1));
		long long err_q8;

		if (alpha_q20 > 1048576ULL)
			alpha_q20 = 1048576ULL;
		err_q8 = ((long long)i_ma << 8) - s->batt_rc_i_q8[k];
		s->batt_rc_i_q8[k] += (err_q8 * (long long)alpha_q20) >> 20;
	}

	/*
	 * Protect the weakest cell in the N-series pack: use
	 * min(pack_mv, BCMW * cells) so fast 12 ms AON-PTD transients AND
	 * per-cell imbalance both trigger droop protection before UVLO.
	 */
	v_eff_mv = volt_mv;
	if (s->batt_cell_min_mv >= 2500 && s->batt_cell_min_mv <= 4600 &&
	    s->batt_cell_min_mv * cells < v_eff_mv)
		v_eff_mv = s->batt_cell_min_mv * cells;

	/*
	 * Multi-horizon effective impedance & effective OCV (computeEffectiveModelParameters):
	 *   R_eff(T)    = R0 + sum R_rc[k] * (1 - e^(-T/tau_k))
	 *   V_oc_eff(T) = V_eff + R0*I_now + sum R_rc[k] * (1 - e^(-T/tau_k)) * I_branch[k]
	 */
	r_eff_10ms = r0;
	r_eff_1s = r0;
	for (k = 0; k < 4; k++) {
		long long ib_ma = s->batt_rc_i_q8[k] >> 8;

		r_eff_10ms += (unsigned int)(((unsigned long long)r_rc[k] * rc_k10_q16[k]) >> 16);
		r_eff_1s += (unsigned int)(((unsigned long long)r_rc[k] * rc_k1s_q16[k]) >> 16);
		v_pol_tot_uv += (long long)r_rc[k] * ib_ma;
		v_pol_10_uv += (((long long)r_rc[k] * (long long)rc_k10_q16[k]) >> 16) * ib_ma;
		v_pol_1s_uv += (((long long)r_rc[k] * (long long)rc_k1s_q16[k]) >> 16) * ib_ma;
	}
	if (r_eff_10ms < 80U)
		r_eff_10ms = 80U;
	if (r_eff_1s < 80U)
		r_eff_1s = 80U;

	s->batt_v_oc_mv = v_eff_mv +
			  (unsigned int)(((unsigned long long)i_ma * r0) / 1000ULL) +
			  (v_pol_tot_uv > 0 ? (unsigned int)(v_pol_tot_uv / 1000LL) : 0U);
	v_oc_10ms = v_eff_mv +
		    (unsigned int)(((unsigned long long)i_ma * r0) / 1000ULL) +
		    (v_pol_10_uv > 0 ? (unsigned int)(v_pol_10_uv / 1000LL) : 0U);
	v_oc_1s = v_eff_mv +
		  (unsigned int)(((unsigned long long)i_ma * r0) / 1000ULL) +
		  (v_pol_1s_uv > 0 ? (unsigned int)(v_pol_1s_uv / 1000LL) : 0U);

	if (v_oc_10ms <= v_cut + 50U)
		p_droop_10ms = 6000;
	else
		p_droop_10ms = (unsigned int)(((unsigned long long)(v_oc_10ms - v_cut) *
					       v_cut) / r_eff_10ms);

	if (v_oc_1s <= v_cut + 50U)
		p_droop_1s = 6000;
	else
		p_droop_1s = (unsigned int)(((unsigned long long)(v_oc_1s - v_cut) *
					     v_cut) / r_eff_1s);

	/* Stress index (1..255) into cpms-dt-curve[0] & [1], scaled by pack series count */
	if (v_eff_mv < pack_knee_v)
		v_stress = v_eff_mv <= v_cut ? 255U :
			   (pack_knee_v - v_eff_mv) * 255U / (pack_knee_v - v_cut);
	if (s->batt_soc_pct < 20)
		soc_stress = s->batt_soc_pct <= 3 ? 220U :
			     (unsigned int)(20 - s->batt_soc_pct) * 220U / 17U;
	if (s->batt_temp_dc < 100)
		cold_stress = s->batt_temp_dc <= -50 ? 180U :
			      (unsigned int)(100 - s->batt_temp_dc) * 180U / 150U;
	idx = v_stress > soc_stress ? v_stress : soc_stress;
	if (cold_stress > idx)
		idx = cold_stress;
	if (idx < 1)
		idx = 1;
	if (idx > 255)
		idx = 255;

	p_curve0_mw = dt_y0[6];
	p_curve1_mw = dt_y1[6];
	for (j = 0; j < 6; j++) {
		if (idx <= dt_x[j + 1]) {
			unsigned int span = dt_x[j + 1] - dt_x[j];
			unsigned int pos = idx - dt_x[j];

			p_curve0_mw = dt_y0[j] - ((dt_y0[j] - dt_y0[j + 1]) * pos) / span;
			p_curve1_mw = dt_y1[j] - ((dt_y1[j] - dt_y1[j + 1]) * pos) / span;
			break;
		}
	}

	/* Scale 3S reference DT curve proportionally for larger (4S/6S) packs */
	if (cells > 3U) {
		p_curve0_mw = (p_curve0_mw * cells) / 3U;
		p_curve1_mw = (p_curve1_mw * cells) / 3U;
	}

	target_1s_mw = p_droop_1s < p_curve1_mw ? p_droop_1s : p_curve1_mw;
	target_1s_mw = (target_1s_mw * batt_to_pkg) / 100U;
	if (s->batt_upo_count > 0 || s->batt_upo_flags != 0 ||
	    s->batt_upo_status != 0 || s->batt_upo_thresh > 0)
		target_1s_mw = (target_1s_mw * 90U) / 100U;
	if (s->batt_btrs_pct > 0 && s->batt_btrs_pct < 100U) {
		unsigned int scale = s->batt_btrs_pct < 50U ? 50U : s->batt_btrs_pct;

		target_1s_mw = (target_1s_mw * scale) / 100U;
	}
	if (target_1s_mw < 4000)
		target_1s_mw = 4000;
	if (target_1s_mw > max_allow)
		target_1s_mw = max_allow;

	target_droop_mw = p_droop_10ms < p_curve0_mw ? p_droop_10ms : p_curve0_mw;
	target_droop_mw = (target_droop_mw * batt_to_pkg) / 100U;
	if (s->batt_upo_count > 0 || s->batt_upo_flags != 0 ||
	    s->batt_upo_status != 0 || s->batt_upo_thresh > 0)
		target_droop_mw = (target_droop_mw * 85U) / 100U;
	if (s->batt_btrs_pct > 0 && s->batt_btrs_pct < 100U) {
		unsigned int scale = s->batt_btrs_pct < 50U ? 50U : s->batt_btrs_pct;

		target_droop_mw = (target_droop_mw * scale) / 100U;
	}
	if (target_droop_mw < 4000)
		target_droop_mw = 4000;
	if (target_droop_mw > max_allow)
		target_droop_mw = max_allow;

	/* Fast clamp on droop, smooth recovery up */
	if (!s->batt_limit_mw || target_1s_mw <= s->batt_limit_mw)
		s->batt_limit_mw = target_1s_mw;
	else if (s->batt_limit_mw + 500U < target_1s_mw)
		s->batt_limit_mw += 500U;
	else
		s->batt_limit_mw = target_1s_mw;

	if (!s->batt_droop_mw || target_droop_mw <= s->batt_droop_mw)
		s->batt_droop_mw = target_droop_mw;
	else if (s->batt_droop_mw + 500U < target_droop_mw)
		s->batt_droop_mw += 500U;
	else
		s->batt_droop_mw = target_droop_mw;
}

/*
 * Apply Abbey PMU sub-millisecond hardware worst-case I/V peak capture
 * (AON-PTD "CWtb" record, AppleBTMAONPMUAgent::readWorstCaseData) to refine
 * ohmic R0 (runHFE) and tighten the 10 ms droop ceiling when brief spikes
 * dip below the 12 ms filtered sample.
 */
static inline void apple_pmp_battery_apply_wc(struct apple_pmp_power_policy *s,
					      unsigned int min_mv,
					      int curr_at_min_ma,
					      int peak_ma)
{
	unsigned int cells = s->cfg.battery_cells;
	unsigned int pack_floor_mv = cells * (s->cfg.batt_cell_floor_mv ?: 3100U);
	unsigned int v_cut = s->batt_vcut_mv > pack_floor_mv ?
			     s->batt_vcut_mv : pack_floor_mv;
	unsigned int batt_to_pkg = s->cfg.batt_to_pkg_pct ?: APPLE_PMP_BATT_TO_PKG_PCT;
	unsigned int i_abs = curr_at_min_ma < 0 ? (unsigned int)(-curr_at_min_ma) :
						  (unsigned int)curr_at_min_ma;

	s->batt_wc_min_mv = min_mv;
	s->batt_wc_peak_ma = peak_ma;

	if (!cells || s->on_ac || min_mv < 6000 || min_mv > cells * 5000U)
		return;

	/* Online R0 refinement from hardware peak-capture (V_oc - V_min) / I_peak */
	if (i_abs >= 800 && s->batt_v_oc_mv > min_mv + 40U) {
		unsigned int dv = s->batt_v_oc_mv - min_mv;
		unsigned int r_obs = (dv * 1000U) / i_abs;

		if (r_obs >= 80U && r_obs <= 1200U) {
			if (!s->batt_r0_mohm)
				s->batt_r0_mohm = r_obs;
			else
				s->batt_r0_mohm = (unsigned int)((int)s->batt_r0_mohm +
								 ((int)r_obs - (int)s->batt_r0_mohm) / 4);
		}
	}

	/* If sub-12 ms hardware droop dips near v_cut, tighten 10 ms droop budget immediately */
	if (min_mv < v_cut + 400U) {
		unsigned int r0 = s->batt_r0_mohm >= 80U ? s->batt_r0_mohm : 190U;
		unsigned int headroom = min_mv > v_cut + 50U ? (min_mv - v_cut) : 50U;
		unsigned int p_wc = (unsigned int)(((unsigned long long)headroom * v_cut) / r0);

		p_wc = (p_wc * batt_to_pkg) / 100U;
		if (p_wc < 4000U)
			p_wc = 4000U;
		if (p_wc < s->batt_droop_mw)
			s->batt_droop_mw = p_wc;
	}
}

/*
 * AppleT8132CLPC Layer 2 continuous PI PackageLimiter + DynamicSplit step.
 * Runs at 12 ms (thermal-interval-ms = 12) when hardware energy counters are
 * active (falling back to 100-500 ms SMC polling otherwise).
 */
static inline void apple_pmp_clpc_pi_step(struct apple_pmp_power_policy *s,
					  unsigned long long ms,
					  const unsigned int mw[3])
{
	const struct apple_pmp_policy_cfg *cfg = &s->cfg;
	int max_pkg_mw = cfg->max_pkg_mw > 0 ? cfg->max_pkg_mw : APPLE_PMP_CLPC_MAX_PKG_MW;
	int max_allow_mw = cfg->max_allowed_mw > 0 ? cfg->max_allowed_mw : APPLE_PMP_J713_MAX_MW;
	int cfg_cpu_max = cfg->cpu_max_mw > 0 ? cfg->cpu_max_mw : APPLE_PMP_CLPC_CPU_MAX_MW;
	int cfg_gpu_max = cfg->gpu_max_mw > 0 ? cfg->gpu_max_mw : APPLE_PMP_CLPC_GPU_MAX_MW;
	int lpm_mw = cfg->lpm_mw > 0 ? cfg->lpm_mw : APPLE_PMP_J713_LPM_MW;
	int split_min = cfg->split_min_ppm > 0 ? cfg->split_min_ppm : APPLE_PMP_CLPC_SPLIT_MIN_PPM;
	int split_max = cfg->split_max_ppm > split_min ? cfg->split_max_ppm :
							 APPLE_PMP_CLPC_SPLIT_MAX_PPM;
	unsigned int tc_pkg_avg = cfg->pkg_avg_tc_ms ?: 900U;
	unsigned int tc_pkg_lp = cfg->pkg_lp_tc_ms ?: 60U;
	unsigned int tc_cpu_avg = cfg->cpu_avg_tc_ms ?: 248U;
	unsigned int tc_gpu_avg = cfg->gpu_avg_tc_ms ?: 1000U;
	long long kp_avg = cfg->pkg_avg_kp_ppm ?: 4330U;
	long long ki_avg = cfg->pkg_avg_ki_ppm ?: 14700U;
	long long kp_lp = cfg->pkg_lp_kp_ppm ?: 15600U;
	long long ki_lp = cfg->pkg_lp_ki_ppm ?: 173000U;
	long long kp_cpu = cfg->cpu_avg_kp_ppm ?: 40000U;
	long long ki_cpu = cfg->cpu_avg_ki_ppm ?: 120000U;
	unsigned int max_p = cfg->nr_pcores ?: 4U;
	int pcore_mw = (int)(cfg->pcore_consol_mw ?: 2000U);
	int cpu_mw = (int)(mw[0] + mw[1]);
	int gpu_mw = (s->active & (1U << 2)) ? (int)mw[2] : 0;
	int pkg_mw = s->pkg_rail_mw > s->total_mw ? s->pkg_rail_mw : s->total_mw;
	int soc_other_mw = s->soc_other_mw;
	int target_1s_mw = s->allowed_mw;
	int target_100ms_mw = s->allowed_100ms_mw >= 4000 ? s->allowed_100ms_mw :
							    max_allow_mw;
	long long err_avg, err_lp, p_term, di;
	int u_avg, u_lp, cur_seed_1s, cur_seed_lp, pkg_lim_mw, compute_lim_mw;
	int cpu_max_mw, gpu_max_mw, cpu_lim_mw, gpu_lim_mw, leftover;
	long long err_cpu, err_gpu;
	int g_eff;
	unsigned int new_gpu_lvl, rec_p, n_down, n_up;

	/*
	 * Compose independent 1s (PackageLimiter::update1s) and 100ms
	 * (PackageLimiter::update100ms) external budgets: do NOT crush
	 * target_100ms_mw down to target_1s_mw so short bursts (< 500 ms) keep
	 * headroom while the 900 ms Avg PI holds the true 1 s sustained target.
	 */
	if (s->low_power_mode && target_100ms_mw > lpm_mw)
		target_100ms_mw = lpm_mw;
	if (!s->on_ac && s->batt_limit_mw >= 4000 && (int)s->batt_limit_mw < target_1s_mw)
		target_1s_mw = (int)s->batt_limit_mw;
	if (!s->on_ac && s->batt_droop_mw >= 4000 && (int)s->batt_droop_mw < target_100ms_mw)
		target_100ms_mw = (int)s->batt_droop_mw;

	if (!s->clpc_pi_active) {
		s->clpc_pi_active = true;
		s->pkg_avg_q8 = (long long)pkg_mw << 8;
		s->pkg_lp_q8 = (long long)pkg_mw << 8;
		s->cpu_avg_q8 = (long long)cpu_mw << 8;
		s->cpu_lp_q8 = (long long)cpu_mw << 8;
		s->gpu_avg_q8 = (long long)gpu_mw << 8;
		s->pkg_avg_mw = pkg_mw;
		s->pkg_lp_mw = pkg_mw;
		s->cpu_avg_mw = cpu_mw;
		s->cpu_lp_mw = cpu_mw;
		s->gpu_avg_mw = gpu_mw;
		s->pkg_avg_i = APPLE_PMP_EFFORT_ONE;
		s->pkg_lp_i = APPLE_PMP_EFFORT_ONE;
		s->cpu_i = APPLE_PMP_EFFORT_ONE;
		s->cpu_lp_i = APPLE_PMP_EFFORT_ONE;
		s->gpu_i = APPLE_PMP_EFFORT_ONE;
		s->pkg_effort = APPLE_PMP_EFFORT_ONE;
		s->cpu_avg_effort = APPLE_PMP_EFFORT_ONE;
		s->cpu_lp_effort = APPLE_PMP_EFFORT_ONE;
		s->cpu_effort = APPLE_PMP_EFFORT_ONE;
		s->gpu_effort = APPLE_PMP_EFFORT_ONE;
		s->cluster_effort[0] = APPLE_PMP_EFFORT_ONE;
		s->cluster_effort[1] = APPLE_PMP_EFFORT_ONE;
		s->cpu_frac_ppm = APPLE_PMP_CLPC_SPLIT_INIT_PPM;
		s->rec_p_cores = max_p;
	} else {
		if (ms > 2000)
			ms = 2000;
		/*
		 * ADT input filter time constants tracked in Q24.8 mW so
		 * 12 ms hardware sampling has zero truncation.
		 */
		s->pkg_avg_q8 += (((long long)pkg_mw << 8) - s->pkg_avg_q8) *
				 (long long)ms / (long long)((unsigned long long)tc_pkg_avg + ms);
		s->pkg_lp_q8 += (((long long)pkg_mw << 8) - s->pkg_lp_q8) *
				(long long)ms / (long long)((unsigned long long)tc_pkg_lp + ms);
		s->cpu_avg_q8 += (((long long)cpu_mw << 8) - s->cpu_avg_q8) *
				 (long long)ms / (long long)((unsigned long long)tc_cpu_avg + ms);
		s->gpu_avg_q8 += (((long long)gpu_mw << 8) - s->gpu_avg_q8) *
				 (long long)ms / (long long)((unsigned long long)tc_gpu_avg + ms);
		s->pkg_avg_mw = (int)((s->pkg_avg_q8 + 128LL) >> 8);
		s->pkg_lp_mw = (int)((s->pkg_lp_q8 + 128LL) >> 8);
		s->cpu_avg_mw = (int)((s->cpu_avg_q8 + 128LL) >> 8);
		s->gpu_avg_mw = (int)((s->gpu_avg_q8 + 128LL) >> 8);
	}

	/* 1. Dual PI PackageLimiter (update1s avg + update100ms lowpeak) */
	err_avg = (long long)target_1s_mw - s->pkg_avg_mw;
	err_lp = (long long)target_100ms_mw - s->pkg_lp_mw;
	cur_seed_1s = apple_pmp_clamp_i(((long long)target_1s_mw * APPLE_PMP_EFFORT_ONE) /
					max_pkg_mw, 40000, APPLE_PMP_EFFORT_ONE);
	cur_seed_lp = apple_pmp_clamp_i(((long long)target_100ms_mw * APPLE_PMP_EFFORT_ONE) /
					max_pkg_mw, 40000, APPLE_PMP_EFFORT_ONE);

	/* Avg PI (update1s) */
	p_term = (err_avg * kp_avg) / 1000LL;
	di = (err_avg * ki_avg * (long long)ms) / 1000000LL;
	if (s->pkg_avg_i >= APPLE_PMP_EFFORT_ONE && err_avg < 0)
		s->pkg_avg_i = apple_pmp_clamp_i((long long)cur_seed_1s - p_term,
						 0, APPLE_PMP_EFFORT_ONE);
	s->pkg_avg_i = apple_pmp_clamp_i((long long)s->pkg_avg_i + di,
					 0, APPLE_PMP_EFFORT_ONE);
	u_avg = apple_pmp_clamp_i((long long)s->pkg_avg_i + p_term,
				  0, APPLE_PMP_EFFORT_ONE);

	/* Lowpeak PI (update100ms) */
	p_term = (err_lp * kp_lp) / 1000LL;
	di = (err_lp * ki_lp * (long long)ms) / 1000000LL;
	if (s->pkg_lp_i >= APPLE_PMP_EFFORT_ONE && err_lp < 0)
		s->pkg_lp_i = apple_pmp_clamp_i((long long)cur_seed_lp - p_term,
						0, APPLE_PMP_EFFORT_ONE);
	s->pkg_lp_i = apple_pmp_clamp_i((long long)s->pkg_lp_i + di,
					0, APPLE_PMP_EFFORT_ONE);
	u_lp = apple_pmp_clamp_i((long long)s->pkg_lp_i + p_term,
				 0, APPLE_PMP_EFFORT_ONE);

	s->pkg_effort = u_avg < u_lp ? u_avg : u_lp;
	pkg_lim_mw = (int)(((long long)s->pkg_effort * max_pkg_mw) /
			   APPLE_PMP_EFFORT_ONE);
	if (pkg_lim_mw < 3000)
		pkg_lim_mw = 3000;
	if (u_lp <= u_avg) {
		if (pkg_lim_mw > target_100ms_mw + 4000 && err_lp < 0)
			pkg_lim_mw = target_100ms_mw;
	} else {
		if (pkg_lim_mw > target_1s_mw + 4000 && err_avg < 0)
			pkg_lim_mw = target_1s_mw;
	}
	/* Apply SMC-TO-PPM 0x0c0f camfloor (setExternal1sCameraFloor) minimum */
	if (s->camfloor_mw > pkg_lim_mw)
		pkg_lim_mw = s->camfloor_mw;
	s->pkg_limit_mw = pkg_lim_mw;
	s->cpu_spl_effort = apple_pmp_spl_effort_cfg(pkg_lim_mw,
						     cfg->spl_t0_mw ?: APPLE_PMP_SPL_T0_MW,
						     cfg->spl_t3_mw ?: APPLE_PMP_SPL_T3_MW,
						     cfg->spl_cpu_c0_ppm ?: APPLE_PMP_SPL_CPU_C0_PPM);
	s->gpu_spl_effort = apple_pmp_spl_effort_cfg(pkg_lim_mw,
						     cfg->spl_t0_mw ?: APPLE_PMP_SPL_T0_MW,
						     cfg->spl_t3_mw ?: APPLE_PMP_SPL_T3_MW,
						     cfg->spl_gpu_c0_ppm ?: APPLE_PMP_SPL_GPU_C0_PPM);
	s->mem_spl_effort = s->cpu_spl_effort;

	/* Subtract non-CPU/GPU SoC overhead (DRAM, fabric, display) before compute split */
	compute_lim_mw = pkg_lim_mw - soc_other_mw;
	if (compute_lim_mw < 3000)
		compute_lim_mw = 3000;

	/* 2. Dynamic Split PI (pkg-dynamic-split-mode = 1) */
	if ((s->active & (1U << 2)) && gpu_mw >= 300 && cpu_mw >= 300 &&
	    compute_lim_mw < (cpu_mw + gpu_mw) + 1500) {
		/* Shift share toward whichever processor is throttling harder (ki = 0.25/s) */
		long long diff_eff = (long long)s->gpu_effort - (long long)s->cpu_effort;
		long long dfrac = (diff_eff * 250LL * (long long)ms) / 1000000LL;

		s->cpu_frac_ppm = apple_pmp_clamp_i((long long)s->cpu_frac_ppm + dfrac,
						    split_min, split_max);
	} else {
		/* Gently relax toward 50/50 outside contention */
		long long dfrac = ((long long)(APPLE_PMP_CLPC_SPLIT_INIT_PPM - s->cpu_frac_ppm) *
				   (long long)ms) / 4000LL;

		s->cpu_frac_ppm = apple_pmp_clamp_i((long long)s->cpu_frac_ppm + dfrac,
						    split_min, split_max);
	}

	/* 3. Allocation + surplus redistribution (zero wasted Watts) */
	if (!(s->active & (1U << 2))) {
		gpu_max_mw = 0;
	} else if (gpu_mw < 500 && s->gpu_effort >= 950000) {
		gpu_max_mw = gpu_mw + 500;
	} else {
		gpu_max_mw = cfg_gpu_max;
	}

	if (cpu_mw < 500 && s->cpu_effort >= 950000)
		cpu_max_mw = cpu_mw + 500;
	else
		cpu_max_mw = cfg_cpu_max;

	cpu_lim_mw = (int)(((long long)compute_lim_mw * s->cpu_frac_ppm) / 1000000LL);
	if (cpu_lim_mw > cpu_max_mw)
		cpu_lim_mw = cpu_max_mw;
	gpu_lim_mw = (int)(((long long)compute_lim_mw * (1000000 - s->cpu_frac_ppm)) / 1000000LL);
	if (gpu_lim_mw > gpu_max_mw)
		gpu_lim_mw = gpu_max_mw;

	leftover = compute_lim_mw - cpu_lim_mw - gpu_lim_mw;
	if (leftover > 0) {
		int new_gpu = gpu_lim_mw + leftover;

		if (new_gpu > gpu_max_mw)
			new_gpu = gpu_max_mw;
		leftover -= (new_gpu - gpu_lim_mw);
		gpu_lim_mw = new_gpu;
		if (leftover > 0) {
			cpu_lim_mw += leftover;
			if (cpu_lim_mw > cpu_max_mw)
				cpu_lim_mw = cpu_max_mw;
		}
	}
	if (cpu_lim_mw < 1500)
		cpu_lim_mw = 1500;
	s->cpu_limit_mw = cpu_lim_mw;
	s->gpu_limit_mw = gpu_lim_mw;

	/* 4. Per-CPU Avg PI */
	err_cpu = (long long)cpu_lim_mw - s->cpu_avg_mw;
	p_term = (err_cpu * kp_cpu) / 1000LL;
	di = (err_cpu * ki_cpu * (long long)ms) / 1000000LL;
	s->cpu_i = apple_pmp_clamp_i((long long)s->cpu_i + di,
				     0, APPLE_PMP_EFFORT_ONE);
	s->cpu_avg_effort = apple_pmp_clamp_i((long long)s->cpu_i + p_term,
					      0, APPLE_PMP_EFFORT_ONE);
	apple_pmp_apply_cpu_effort(s);

	/* 5. Per-GPU PI -> smooth GPU level[2] (0..8 with 4% hysteresis) */
	if (s->active & (1U << 2)) {
		err_gpu = (long long)gpu_lim_mw - s->gpu_avg_mw;
		/* Fast catch if instantaneous GPU spikes > 1.5 W over gpu_lim */
		if (gpu_mw > gpu_lim_mw + 1500) {
			long long err_inst = (long long)gpu_lim_mw - gpu_mw;

			if (err_inst < err_gpu)
				err_gpu = err_inst;
		}
		p_term = (err_gpu * kp_cpu) / 1000LL;
		di = (err_gpu * ki_cpu * (long long)ms) / 1000000LL;
		s->gpu_i = apple_pmp_clamp_i((long long)s->gpu_i + di,
					     0, APPLE_PMP_EFFORT_ONE);
		g_eff = apple_pmp_clamp_i((long long)s->gpu_i + p_term,
					  0, APPLE_PMP_EFFORT_ONE);
		s->gpu_effort = g_eff;
		new_gpu_lvl = (unsigned int)((8LL * (APPLE_PMP_EFFORT_ONE - g_eff) +
					      APPLE_PMP_EFFORT_ONE / 2) / APPLE_PMP_EFFORT_ONE);
		if (new_gpu_lvl != s->level[2]) {
			/* 4% (40,000 ppm) hysteresis band prevents pstate chatter */
			int cur_center = APPLE_PMP_EFFORT_ONE -
					 (int)(((long long)s->level[2] * APPLE_PMP_EFFORT_ONE) / 8LL);
			int delta_eff = g_eff - cur_center;

			if (delta_eff < 0)
				delta_eff = -delta_eff;
			if (delta_eff >= 102500)
				s->level[2] = new_gpu_lvl;
		}
	} else {
		s->gpu_effort = APPLE_PMP_EFFORT_ONE;
		s->level[2] = 0;
	}

	/* 6. Dynamic N-P-core consolidation (pcore_consol_mw/core floor, 500 mW hyst) */
	rec_p = s->rec_p_cores ? s->rec_p_cores : max_p;
	if (rec_p > max_p)
		rec_p = max_p;
	if (s->pkg_effort >= 950000 && s->cpu_effort >= 950000) {
		rec_p = max_p;
	} else {
		n_down = cpu_lim_mw < pcore_mw + 500 ? 1U :
			 (unsigned int)apple_pmp_clamp_i((cpu_lim_mw - 500) / pcore_mw + 1,
							 1, (int)max_p);
		n_up = cpu_lim_mw < pcore_mw + 1000 ? 1U :
		       (unsigned int)apple_pmp_clamp_i((cpu_lim_mw - 1000) / pcore_mw + 1,
						       1, (int)max_p);
		if (n_down < rec_p)
			rec_p = n_down;
		else if (n_up > rec_p)
			rec_p = n_up;
	}
	s->rec_p_cores = rec_p;
}

/*
 * AppleT8132CLPC DRAM/Fabric P-state tables & closed-loop limiters
 * (kernelcache.mac16g.macho + DeviceTree.j713ap.adt):
 * - DCS data rates @ 0xfffffe000779f000: 1464, 3072, 4266, 5466, 6400, 7466 MT/s
 * - MemoryPowerMap @ 0xfffffe000779ed20: 1.504, 3.712, 5.504, 7.160, 8.488, 10.048 W
 * - FabricPowerMap @ 0xfffffe000779ed50: 1.087, 1.847, 4.161, 4.974 W
 * - J713 ADT: mem-compute-power-target-low = 0.15, high = 0.30,
 *             fabric-mem-separation-max = 3.
 */
#define APPLE_PMP_T8132_DCS_MAX_STATE		5U
#define APPLE_PMP_T8132_SOC_MAX_STATE		3U
#define APPLE_PMP_J713_MEM_RATIO_LOW_PPM	150000
#define APPLE_PMP_J713_MEM_RATIO_HIGH_PPM	300000
#define APPLE_PMP_J713_FAB_RATIO_LOW_PPM	80000
#define APPLE_PMP_J713_FAB_RATIO_HIGH_PPM	200000
#define APPLE_PMP_J713_FAB_MEM_SEP_MAX		3U

/* clpc::memory::DVFManager::updateInternalLimit (0xfffffe0009fd6e90) */
static inline unsigned int apple_pmp_dcs_state_for_rate_effort(int effort_ppm)
{
	static const unsigned int rates[6] = { 1464, 3072, 4266, 5466, 6400, 7466 };
	unsigned int target, s, best = 0;

	if (effort_ppm <= 0)
		return 0;
	if (effort_ppm >= APPLE_PMP_EFFORT_ONE)
		return APPLE_PMP_T8132_DCS_MAX_STATE;
	target = 1464U + (unsigned int)(((long long)effort_ppm * (7466LL - 1464LL)) /
					APPLE_PMP_EFFORT_ONE);
	for (s = 1; s <= APPLE_PMP_T8132_DCS_MAX_STATE; s++)
		if (rates[s] <= target)
			best = s;
	return best;
}

/* clpc::memory::DVFManager::setInternalPowerLimit (0xfffffe0009fd6d84) */
static inline unsigned int apple_pmp_dcs_state_for_power_effort(int effort_ppm)
{
	/* Normalized (P[i] - 1.504) / (10.048 - 1.504) in ppm */
	static const int eff_tbl[6] = { 0, 258427, 468165, 661985, 817416, 1000000 };
	unsigned int s, best = 0;

	if (effort_ppm <= 0)
		return 0;
	if (effort_ppm >= APPLE_PMP_EFFORT_ONE)
		return APPLE_PMP_T8132_DCS_MAX_STATE;
	for (s = 1; s <= APPLE_PMP_T8132_DCS_MAX_STATE; s++)
		if (eff_tbl[s] <= effort_ppm)
			best = s;
	return best;
}

/* clpc::soc::DVFManager::setInternalPowerLimit (0xfffffe0009fd84ac) */
static inline unsigned int apple_pmp_soc_state_for_power_effort(int effort_ppm)
{
	/* Normalized (P[i] - 1.087) / (4.974 - 1.087) in ppm */
	static const int eff_tbl[4] = { 0, 195524, 790841, 1000000 };
	unsigned int s, best = 0;

	if (effort_ppm <= 0)
		return 0;
	if (effort_ppm >= APPLE_PMP_EFFORT_ONE)
		return APPLE_PMP_T8132_SOC_MAX_STATE;
	for (s = 1; s <= APPLE_PMP_T8132_SOC_MAX_STATE; s++)
		if (eff_tbl[s] <= effort_ppm)
			best = s;
	return best;
}

static inline unsigned int apple_pmp_dcs_state_for_rate_effort_max(int effort_ppm,
								     unsigned int dcs_max)
{
	if (!dcs_max)
		dcs_max = APPLE_PMP_T8132_DCS_MAX_STATE;
	if (dcs_max == APPLE_PMP_T8132_DCS_MAX_STATE)
		return apple_pmp_dcs_state_for_rate_effort(effort_ppm);
	if (effort_ppm <= 0)
		return 0;
	if (effort_ppm >= APPLE_PMP_EFFORT_ONE)
		return dcs_max;
	return (unsigned int)(((long long)effort_ppm * dcs_max) / APPLE_PMP_EFFORT_ONE);
}

static inline unsigned int apple_pmp_dcs_state_for_power_effort_max(int effort_ppm,
								      unsigned int dcs_max)
{
	if (!dcs_max)
		dcs_max = APPLE_PMP_T8132_DCS_MAX_STATE;
	if (dcs_max == APPLE_PMP_T8132_DCS_MAX_STATE)
		return apple_pmp_dcs_state_for_power_effort(effort_ppm);
	if (effort_ppm <= 0)
		return 0;
	if (effort_ppm >= APPLE_PMP_EFFORT_ONE)
		return dcs_max;
	return (unsigned int)(((long long)effort_ppm * dcs_max) / APPLE_PMP_EFFORT_ONE);
}

static inline unsigned int apple_pmp_soc_state_for_power_effort_max(int effort_ppm,
								      unsigned int soc_max)
{
	if (!soc_max)
		soc_max = APPLE_PMP_T8132_SOC_MAX_STATE;
	if (soc_max == APPLE_PMP_T8132_SOC_MAX_STATE)
		return apple_pmp_soc_state_for_power_effort(effort_ppm);
	if (effort_ppm <= 0)
		return 0;
	if (effort_ppm >= APPLE_PMP_EFFORT_ONE)
		return soc_max;
	return (unsigned int)(((long long)effort_ppm * soc_max) / APPLE_PMP_EFFORT_ONE);
}

/*
 * Closed-loop MemoryLimiter (0xfffffe0009fb4de4) + FabricLimiter (0xfffffe0009fb4720)
 * + updateInternalLimit (0xfffffe0009fd6e90) + fabric-mem-separation-max.
 */
static inline void apple_pmp_mem_fabric_step(struct apple_pmp_power_policy *s,
					     unsigned long long ms,
					     unsigned int compute_mw,
					     unsigned int dpe_dram_mw,
					     unsigned int dpe_fab_mw,
					     unsigned int dram_budget_mw)
{
	const struct apple_pmp_policy_cfg *cfg = &s->cfg;
	unsigned int dcs_max = cfg->dcs_max_state ?: APPLE_PMP_T8132_DCS_MAX_STATE;
	unsigned int soc_max = cfg->soc_max_state ?: APPLE_PMP_T8132_SOC_MAX_STATE;
	unsigned int sep_max = cfg->fab_mem_sep_max ?: APPLE_PMP_J713_FAB_MEM_SEP_MAX;
	int mem_lo = cfg->mem_ratio_low_ppm ?: APPLE_PMP_J713_MEM_RATIO_LOW_PPM;
	int mem_hi = cfg->mem_ratio_high_ppm > mem_lo ? cfg->mem_ratio_high_ppm :
							APPLE_PMP_J713_MEM_RATIO_HIGH_PPM;
	int fab_lo = cfg->fab_ratio_low_ppm ?: APPLE_PMP_J713_FAB_RATIO_LOW_PPM;
	int fab_hi = cfg->fab_ratio_high_ppm > fab_lo ? cfg->fab_ratio_high_ppm :
							APPLE_PMP_J713_FAB_RATIO_HIGH_PPM;
	int frac_ppm, mem_tgt, fab_tgt, raw_mem_r, raw_fab_r;
	long long err, p_term, di;
	int inst_eff, lim_1s_eff, comb_eff, fab_eff;
	unsigned int dcs_int_cap, dcs_pwr_cap, dcs_cap, soc_cap;

	if (ms < 1ULL)
		ms = 1ULL;
	if (ms > 500ULL)
		ms = 500ULL;

	if (s->fault) {
		s->dcs_cap_state = 1;
		s->soc_cap_state = 1;
		return;
	}

	/* Compute-power interpolation across [3 W, 15 W] -> [target_low, target_high] */
	if (compute_mw <= 3000U)
		frac_ppm = 0;
	else if (compute_mw >= 15000U)
		frac_ppm = APPLE_PMP_EFFORT_ONE;
	else
		frac_ppm = (int)(((long long)(compute_mw - 3000U) * APPLE_PMP_EFFORT_ONE) /
				 12000LL);

	mem_tgt = mem_lo + (int)(((long long)(mem_hi - mem_lo) * frac_ppm) /
				 APPLE_PMP_EFFORT_ONE);
	fab_tgt = fab_lo + (int)(((long long)(fab_hi - fab_lo) * frac_ppm) /
				 APPLE_PMP_EFFORT_ONE);

	/*
	 * Match macOS MemoryLimiter::run (0xfffffe0009fb4e6c) / FabricLimiter::run
	 * (0xfffffe0009fb47a8): mem-limiter-high-cpu-states-en = 0 disables ratio
	 * throttling while the package is unconstrained (cool, AC, pkg_eff == 100%).
	 */
	bool ratio_active = compute_mw >= 3000U &&
			    (s->pkg_effort < APPLE_PMP_EFFORT_ONE ||
			     s->mem_spl_effort < APPLE_PMP_EFFORT_ONE ||
			     s->low_power_mode || !s->on_ac);

	/* Only ratio-limit when constrained above min_compute_power (3 W); relax cleanly otherwise */
	if (ratio_active && dpe_dram_mw > 0U) {
		long long r = ((long long)dpe_dram_mw * APPLE_PMP_EFFORT_ONE) /
			      (long long)compute_mw;
		raw_mem_r = r > 2000000LL ? 2000000 : (int)r;
	} else {
		raw_mem_r = 0;
	}
	if (ratio_active && dpe_fab_mw > 0U) {
		long long r = ((long long)dpe_fab_mw * APPLE_PMP_EFFORT_ONE) /
			      (long long)compute_mw;
		raw_fab_r = r > 2000000LL ? 2000000 : (int)r;
	} else {
		raw_fab_r = 0;
	}

	/* 100 ms LPF on measured power ratios */
	s->mem_ratio_ppm += (int)(((long long)(raw_mem_r - s->mem_ratio_ppm) *
				   (long long)ms) / (long long)(100ULL + ms));
	s->fab_ratio_ppm += (int)(((long long)(raw_fab_r - s->fab_ratio_ppm) *
				   (long long)ms) / (long long)(100ULL + ms));

	/* MemoryLimiter PI (Kp = 1.5, Ki = 2.0 / s) */
	err = (long long)mem_tgt - (long long)s->mem_ratio_ppm;
	p_term = (err * 3LL) / 2LL;
	di = (err * 2LL * (long long)ms) / 1000LL;
	s->mem_lim_i = apple_pmp_clamp_i((long long)s->mem_lim_i + di,
					 0, APPLE_PMP_EFFORT_ONE);
	s->mem_lim_effort = apple_pmp_clamp_i((long long)s->mem_lim_i + p_term,
					      0, APPLE_PMP_EFFORT_ONE);

	/* FabricLimiter PI (Kp = 1.5, Ki = 2.0 / s) */
	err = (long long)fab_tgt - (long long)s->fab_ratio_ppm;
	p_term = (err * 3LL) / 2LL;
	di = (err * 2LL * (long long)ms) / 1000LL;
	s->fab_lim_i = apple_pmp_clamp_i((long long)s->fab_lim_i + di,
					 0, APPLE_PMP_EFFORT_ONE);
	s->fab_lim_effort = apple_pmp_clamp_i((long long)s->fab_lim_i + p_term,
					      0, APPLE_PMP_EFFORT_ONE);

	/* updateInternalLimit: min(dram_th instantaneous limit, mem_spl 1s limit) */
	if (dram_budget_mw > 0U && dram_budget_mw < 60000U) {
		inst_eff = dram_budget_mw <= 6000U ? 0 :
			   (int)(((long long)(dram_budget_mw - 6000U) *
				  APPLE_PMP_EFFORT_ONE) / 54000LL);
	} else {
		inst_eff = APPLE_PMP_EFFORT_ONE;
	}
	lim_1s_eff = s->clpc_pi_active ? s->mem_spl_effort : APPLE_PMP_EFFORT_ONE;
	comb_eff = inst_eff < lim_1s_eff ? inst_eff : lim_1s_eff;

	dcs_int_cap = apple_pmp_dcs_state_for_rate_effort_max(comb_eff, dcs_max);
	dcs_pwr_cap = apple_pmp_dcs_state_for_power_effort_max(s->mem_lim_effort, dcs_max);
	dcs_cap = dcs_int_cap < dcs_pwr_cap ? dcs_int_cap : dcs_pwr_cap;
	/* Keep DCS >= state 1 unless DRAM budget is critically low */
	if (dcs_cap == 0U && !(dram_budget_mw > 0U && dram_budget_mw <= 6000U))
		dcs_cap = 1U;

	/* Fabric cap combines FabricLimiter PI + PackageLimiter SPL via FabricPowerMap */
	fab_eff = s->fab_lim_effort;
	if (lim_1s_eff < fab_eff)
		fab_eff = lim_1s_eff;
	soc_cap = apple_pmp_soc_state_for_power_effort_max(fab_eff, soc_max);
	if (soc_cap == 0U && !(dram_budget_mw > 0U && dram_budget_mw <= 6000U) &&
	    compute_mw >= 3000U)
		soc_cap = 1U;
	/* ADT fabric-mem-separation-max */
	if (soc_cap > dcs_cap + sep_max)
		soc_cap = dcs_cap + sep_max;
	if (soc_cap > soc_max)
		soc_cap = soc_max;

	s->dcs_cap_state = dcs_cap;
	s->soc_cap_state = soc_cap;
}

/*
 * AppleT8132CLPC clpc::power::ANEForcedIdleLimiter::run (0xfffffe0009fb2da8):
 * closed-loop PI controller comparing filtered ANE power (ANE_DPE / util proxy)
 * against the thermal/DRAM/LPM target budget and outputting duty cycle in
 * [250, 1000] permille for forced-idle pacing in drivers/accel/ane/.
 */
static inline void apple_pmp_ane_limiter_step(struct apple_pmp_power_policy *s,
					      unsigned long long ms,
					      unsigned int ane_mw,
					      bool dram_throttled)
{
	int target_mw;
	long long err, p_term, di;

	if (ms < 1ULL)
		ms = 1ULL;
	if (ms > 500ULL)
		ms = 500ULL;

	if (s->fault) {
		s->ane_effort = 250000;
		s->ane_duty_permille = 250;
		return;
	}

	/* 100 ms LPF on ANE power */
	s->ane_avg_q8 += (((long long)ane_mw << 8) - s->ane_avg_q8) *
			 (long long)ms / (long long)(100ULL + ms);
	s->ane_avg_mw = (int)((s->ane_avg_q8 + 128LL) >> 8);

	if (!s->clpc_pi_active ||
	    (s->pkg_effort >= 900000 && !dram_throttled && !s->low_power_mode)) {
		s->ane_pi_i = APPLE_PMP_EFFORT_ONE;
		s->ane_effort = APPLE_PMP_EFFORT_ONE;
		s->ane_duty_permille = 1000U;
		return;
	}

	/* Scale ANE power target smoothly with PackageLimiter effort */
	target_mw = 1000 + (int)(((long long)s->pkg_effort * 5000LL) / APPLE_PMP_EFFORT_ONE);
	if (s->low_power_mode && target_mw > 2500)
		target_mw = 2500;
	if (dram_throttled && target_mw > 1500)
		target_mw = 1500;

	err = (long long)target_mw - (long long)s->ane_avg_mw;
	p_term = (err * 100000LL) / 1000LL;
	di = (err * 80000LL * (long long)ms) / 1000000LL;
	s->ane_pi_i = apple_pmp_clamp_i((long long)s->ane_pi_i + di,
					250000, APPLE_PMP_EFFORT_ONE);
	s->ane_effort = apple_pmp_clamp_i((long long)s->ane_pi_i + p_term,
					  250000, APPLE_PMP_EFFORT_ONE);
	s->ane_duty_permille = (unsigned int)apple_pmp_clamp_i(s->ane_effort / 1000,
							       250, 1000);
}

/*
 * Skin-temperature thermal mitigators (macOS thermalmonitord parity):
 * 1. Charger current thermal inhibit: pauses battery charging while staying on
 *    AC (zero battery drain) above 42 C skin (or TPL >= 2) if SoC >= 20%,
 *    releasing cleanly below 40 C skin (or SoC < 15%).
 * 2. Display backlight soft cap: 75% at >= 44 C skin (or TPL >= 2), 50% at
 *    >= 46 C skin (or TPL >= 3), with 1.5 C hysteresis on release.
 */
static inline void apple_pmp_thermal_mitigator_step(struct apple_pmp_power_policy *s,
						    bool on_ac, int skin_mc,
						    int tpl, int soc_pct)
{
	/* 1. Charger thermal throttle (laptops with battery only) */
	if (!s->cfg.battery_cells || !on_ac || (soc_pct >= 0 && soc_pct < 15)) {
		s->thermal_chg_throttled = false;
	} else if (!s->thermal_chg_throttled) {
		if ((skin_mc >= 42000 || tpl >= 2) && (soc_pct < 0 || soc_pct >= 20))
			s->thermal_chg_throttled = true;
	} else {
		if (skin_mc <= 40000 && tpl < 2)
			s->thermal_chg_throttled = false;
	}

	/* 2. Display backlight soft cap (100 / 75 / 50 %) */
	if (!s->thermal_bl_cap_pct)
		s->thermal_bl_cap_pct = 100U;
	if (skin_mc >= 46000 || tpl >= 3) {
		s->thermal_bl_cap_pct = 50U;
	} else if (s->thermal_bl_cap_pct <= 50U) {
		if (skin_mc <= 44500 && tpl < 3)
			s->thermal_bl_cap_pct = (skin_mc >= 44000 || tpl >= 2) ? 75U : 100U;
	} else if (skin_mc >= 44000 || tpl >= 2) {
		s->thermal_bl_cap_pct = 75U;
	} else if (s->thermal_bl_cap_pct < 100U) {
		if (skin_mc <= 42500 && tpl < 2)
			s->thermal_bl_cap_pct = 100U;
	}
}

/*
 * 4 ms hardware-energy CPU lowpeak limiter (J713 ADT sampling-interval-ms = 4):
 * - cpu-lowpeak-limiter-input-tc = 16 ms (Q24.8 mW LPF)
 * - cpu-lowpeak-limiter-kp       = 0.002000 / W (0x8312 Q8.24)
 * - cpu-lowpeak-limiter-ki       = 0.800000 / (W*s) (0x20c49 Q8.24 / 10 ms)
 * - cpu-high-e-threshold-{low,high}-p = 6.5 W / 11.0 W hysteresis
 */
static inline bool apple_pmp_power_cpu_lp_step(struct apple_pmp_power_policy *s,
					       unsigned long long now,
					       unsigned int p_mw,
					       unsigned int e_mw)
{
	const struct apple_pmp_policy_cfg *cfg = &s->cfg;
	unsigned int high_e_lo = cfg->high_e_low_mw > 0 ? (unsigned int)cfg->high_e_low_mw :
							  APPLE_PMP_CLPC_HIGH_E_LOW_MW;
	unsigned int high_e_hi = cfg->high_e_high_mw > (int)high_e_lo ?
				 (unsigned int)cfg->high_e_high_mw :
				 APPLE_PMP_CLPC_HIGH_E_HIGH_MW;
	unsigned int tc_lp = cfg->cpu_lp_tc_ms ?: 16U;
	long long kp_lp = cfg->cpu_lp_kp_ppm ?: 2000U;
	long long ki_lp = cfg->cpu_lp_ki_ppm ?: 800000U;
	unsigned long long dt_ns, ms;
	int cpu_mw = (int)(p_mw + e_mw);
	int target_mw;
	long long err_lp, p_term, di;
	int old_p, old_e;

	if (p_mw >= high_e_hi)
		s->high_e = true;
	else if (p_mw <= high_e_lo)
		s->high_e = false;

	if (s->fault || s->unbudgeted || !s->clpc_pi_active || !s->last_ns ||
	    now < s->last_ns || now - s->last_ns > APPLE_PMP_POWER_STALE_NS)
		return false;
	if (!s->lp_ns || now <= s->lp_ns) {
		s->lp_ns = now;
		s->cpu_lp_q8 = (long long)cpu_mw << 8;
		s->cpu_lp_mw = cpu_mw;
		return false;
	}
	dt_ns = now - s->lp_ns;
	if (dt_ns < 2000000ULL)
		return false;
	s->lp_ns = now;
	ms = dt_ns / 1000000ULL;
	if (ms > 200ULL)
		ms = 200ULL;

	s->cpu_lp_q8 += (((long long)cpu_mw << 8) - s->cpu_lp_q8) *
			(long long)ms / (long long)((unsigned long long)tc_lp + ms);
	s->cpu_lp_mw = (int)((s->cpu_lp_q8 + 128LL) >> 8);

	target_mw = s->cpu_limit_mw >= 1500 ? s->cpu_limit_mw : s->allowed_mw;
	err_lp = (long long)target_mw - s->cpu_lp_mw;
	p_term = (err_lp * kp_lp) / 1000LL;
	di = (err_lp * ki_lp * (long long)ms) / 1000000LL;
	if (s->cpu_lp_i >= APPLE_PMP_EFFORT_ONE && err_lp < 0)
		s->cpu_lp_i = apple_pmp_clamp_i((long long)s->cpu_avg_effort - p_term,
						0, APPLE_PMP_EFFORT_ONE);
	s->cpu_lp_i = apple_pmp_clamp_i((long long)s->cpu_lp_i + di,
					0, APPLE_PMP_EFFORT_ONE);
	s->cpu_lp_effort = apple_pmp_clamp_i((long long)s->cpu_lp_i + p_term,
					     0, APPLE_PMP_EFFORT_ONE);

	old_p = s->cluster_effort[0];
	old_e = s->cluster_effort[1];
	apple_pmp_apply_cpu_effort(s);
	return s->cluster_effort[0] != old_p || s->cluster_effort[1] != old_e;
}

/*
 * 12 ms hardware-energy fast step for AppleT8132CLPC PackageLimiter + DynamicSplit.
 *
 * Uses direct MMIO ACC CPU energy accumulators + live 5 ms GPU power between
 * 500 ms SMC anchor ticks without advancing s->last_ns, preserving SMC rail
 * staleness and fail-closed safety invariants verbatim.
 */
static inline bool apple_pmp_power_fast_step(struct apple_pmp_power_policy *s,
					     unsigned long long now,
					     const unsigned int hw_mw[3])
{
	unsigned long long dt_ns, ms;
	unsigned int i;

	if (s->fault || s->unbudgeted || !s->clpc_pi_active || !s->last_ns ||
	    now < s->last_ns || now - s->last_ns > APPLE_PMP_POWER_STALE_NS)
		return false;
	if (!s->fast_ns || now <= s->fast_ns) {
		s->fast_ns = now;
		return false;
	}
	dt_ns = now - s->fast_ns;
	if (dt_ns < 4000000ULL)
		return false;
	s->fast_ns = now;
	ms = dt_ns / 1000000ULL;
	if (ms > 500ULL)
		ms = 500ULL;

	s->total_mw = 0;
	for (i = 0; i < 3; i++)
		if (s->active & (1U << i))
			s->total_mw += hw_mw[i];
	s->pkg_rail_mw = s->total_mw + s->soc_other_mw;
	apple_pmp_clpc_pi_step(s, ms, hw_mw);
	return true;
}

/*
 * SMC-grounded Layer 3 + AppleT8132CLPC Layer 2 power policy for J713 (M4 Air).
 *
 * Driven by t8132smc's live skin/thermal telemetry (TVS0/TVS1 against mlmS/mlMS,
 * msPm, mTPL) and native SMC-TO-PPM 0x0c01 Package Thermal Budget, regulated by
 * AppleT8132CLPC's dual PI PackageLimiter + DynamicSplit. Falls back verbatim to
 * apple_pmp_power_sample() when no SMC Layer 3 telemetry is available.
 * All fail-closed rail fault, gap, and startup invariants are preserved.
 */
static inline void apple_pmp_power_sample_smc(struct apple_pmp_power_policy *s,
		unsigned long long now, const unsigned int mw[3], int mc,
		int error, const struct apple_pmp_smc_thermal *t)
{
	const struct apple_pmp_policy_cfg *cfg = &s->cfg;
	int cfg_sust_mw = cfg->sustainable_mw > 0 ? cfg->sustainable_mw :
						    APPLE_PMP_J713_SUSTAINABLE_MW;
	int cfg_min_sust = cfg->min_sustainable_mw > 0 ? cfg->min_sustainable_mw :
							 APPLE_PMP_J713_MIN_SUSTAINABLE_MW;
	int cfg_peak_mw = cfg->peak_mw > 0 ? cfg->peak_mw : APPLE_PMP_J713_PEAK_MW;
	int cfg_max_mw = cfg->max_allowed_mw > 0 ? cfg->max_allowed_mw :
						   APPLE_PMP_J713_MAX_MW;
	int cfg_skin_lo = cfg->skin_low_mc > 0 ? cfg->skin_low_mc : APPLE_PMP_J713_SKIN_LOW_MC;
	int cfg_skin_ramp = cfg->skin_ramp_mc > 0 ? cfg->skin_ramp_mc :
						    APPLE_PMP_J713_SKIN_RAMP_MC;
	int cfg_skin_safe = cfg->skin_safety_mc > 0 ? cfg->skin_safety_mc :
						      APPLE_PMP_J713_SKIN_SAFETY_MC;
	unsigned long long dt = s->last_ns ? now - s->last_ns : 0;
	unsigned long long ms = dt / 1000000ULL;
	static const unsigned int weight[3] = {1, 1, 4};
	unsigned int i, chosen = 3;
	bool gap = apple_pmp_power_since(s, now) > 2000000000ULL;
	bool native_ptd = t && t->ptd_budget_valid && t->ptd_budget_mw >= 3000;
	int low_mc, high_mc, skin_budget_mw, allowed_mw;

	if (!t || (!t->skin_valid && !t->smc_budget_valid && !t->ptd_budget_valid)) {
		apple_pmp_power_sample(s, now, mw, mc, error);
		return;
	}

	if (error || gap) {
		apple_pmp_power_fail(s);
		s->last_ns = now;
		s->zero_ns = 0;
		return;
	}
	s->zero_ns = 0;
	/* Native CLPC PI accepts 100 ms cadence (>= 80 ms); fallback keeps 400 ms */
	if (s->last_ns && dt < (native_ptd ? 80000000ULL : 400000000ULL))
		return;
	s->last_ns = now;
	s->total_mw = 0;
	for (i = 0; i < 3; i++)
		if (s->active & (1U << i))
			s->total_mw += mw[i];
	if (t->pkg_valid && (int)t->pkg_mw > s->total_mw) {
		int other = (int)t->pkg_mw - s->total_mw;

		if (other > 6000)
			other = 6000;
		s->soc_other_mw = other;
		s->pkg_rail_mw = s->total_mw + other;
	} else {
		s->soc_other_mw = 0;
		s->pkg_rail_mw = s->total_mw;
	}

	low_mc = t->skin_low_mc;
	if (low_mc < 35000 || low_mc > 44000)
		low_mc = cfg_skin_lo;
	high_mc = t->skin_high_mc;
	if (high_mc < low_mc + 500 || high_mc > 45000)
		high_mc = low_mc + 1000;
	s->skin_low_mc = low_mc;
	s->skin_high_mc = high_mc;

	if (!s->initialized) {
		s->initialized = true;
		s->filtered_mc = mc;
		s->tune_ns = now;
	}
	if (!s->smc_active && !s->unbudgeted) {
		s->smc_active = true;
		s->sustainable_mw = cfg_sust_mw;
		s->credit_mj = 0;
		if (t->skin_valid)
			s->skin_mc = t->skin_mc;
	}
	if (++s->good > 3)
		s->good = 3;
	if (s->good < 3)
		return;
	s->fault = false;
	s->filtered_mc += (mc - s->filtered_mc) * (long long)ms / (long long)(5000 + ms);
	if (t->skin_valid) {
		if (!s->skin_mc)
			s->skin_mc = t->skin_mc;
		else
			s->skin_mc += (t->skin_mc - s->skin_mc) * (long long)ms /
				      (long long)(5000 + ms);
	}
	s->smc_budget_mw = t->smc_budget_valid ? t->smc_budget_mw : 0;
	s->ptd_budget_mw = t->ptd_budget_valid ? t->ptd_budget_mw : 0;
	s->ptd_fast_budget_mw = t->ptd_fast_budget_valid ? t->ptd_fast_budget_mw : 0;
	s->camfloor_mw = (t->ptd_camfloor_mw >= 3000 &&
			  t->ptd_camfloor_mw < APPLE_PMP_SMC_UNCAPPED_MW) ?
			 (int)t->ptd_camfloor_mw : 0;
	s->tpl = t->tpl;

	if (s->unbudgeted) {
		s->clpc_pi_active = false;
		if (now - s->change_ns >= 1000000000ULL)
			apple_pmp_power_release(s, now, weight);
		return;
	}

	if (native_ptd) {
		/*
		 * Native firmware Layer 3 (SMC-TO-PPM / AON-PTD): follow the
		 * SMC package thermal budget directly via CLPC's continuous
		 * dual-PI PackageLimiter + DynamicSplit. Keep a fail-closed
		 * emergency skin seatbelt at cfg_skin_safe.
		 */
		allowed_mw = (int)t->ptd_budget_mw;
		if (t->skin_valid && s->skin_mc >= cfg_skin_safe &&
		    allowed_mw > cfg_sust_mw)
			allowed_mw = cfg_sust_mw;
		if (allowed_mw < 4000)
			allowed_mw = 4000;
		if (allowed_mw > cfg_max_mw)
			allowed_mw = cfg_max_mw;
		s->allowed_mw = allowed_mw;
		{
			int fast_mw = cfg_max_mw;

			if (t->ptd_fast_budget_valid &&
			    (int)t->ptd_fast_budget_mw >= 4000 &&
			    (int)t->ptd_fast_budget_mw < fast_mw)
				fast_mw = (int)t->ptd_fast_budget_mw;
			s->allowed_100ms_mw = fast_mw;
		}
		/*
		 * If the 12 ms hardware-energy fast loop stepped within the last
		 * 100 ms, let it own the PI cadence instead of double-stepping on
		 * the slower SMC anchor reading.
		 */
		if (!s->clpc_pi_active || !s->fast_ns || now < s->fast_ns ||
		    now - s->fast_ns > 100000000ULL) {
			apple_pmp_clpc_pi_step(s, ms ? ms : 100ULL, mw);
			s->fast_ns = now;
		}
		return;
	}

	s->clpc_pi_active = false;
	if (now - s->tune_ns >= 2000000000ULL) {
		s->tune_ns = now;
		if (t->skin_valid) {
			if (s->skin_mc > high_mc) {
				int step = (s->skin_mc - high_mc) / 4;

				if (step < 125)
					step = 125;
				if (step > 1000)
					step = 1000;
				s->sustainable_mw -= step;
			} else if (s->skin_mc < low_mc &&
				   s->sustainable_mw < cfg_sust_mw) {
				s->sustainable_mw += 250;
				if (s->sustainable_mw > cfg_sust_mw)
					s->sustainable_mw = cfg_sust_mw;
			}
			if (s->sustainable_mw < cfg_min_sust)
				s->sustainable_mw = cfg_min_sust;
		}
	}

	if (!t->skin_valid) {
		skin_budget_mw = s->sustainable_mw;
	} else if (s->skin_mc <= low_mc - cfg_skin_ramp) {
		skin_budget_mw = cfg_peak_mw;
	} else if (s->skin_mc >= low_mc) {
		skin_budget_mw = s->sustainable_mw;
	} else {
		int headroom = cfg_peak_mw - s->sustainable_mw;

		skin_budget_mw = s->sustainable_mw +
			(int)((long long)headroom * (low_mc - s->skin_mc) /
			      cfg_skin_ramp);
	}

	allowed_mw = skin_budget_mw;
	if (t->tpl >= 3 && allowed_mw > 6000)
		allowed_mw = 6000;
	else if (t->tpl == 2 && allowed_mw > cfg_sust_mw)
		allowed_mw = cfg_sust_mw;
	if (allowed_mw < 4000)
		allowed_mw = 4000;
	if (allowed_mw > cfg_peak_mw)
		allowed_mw = cfg_peak_mw;
	s->allowed_mw = allowed_mw;

	if (now - s->change_ns < 1000000000ULL)
		return;
	if (s->total_mw > s->allowed_mw + 500) {
		for (i = 0; i < 3; i++)
			if ((s->active & (1U << i)) && s->level[i] < 8 && (chosen == 3 ||
			    mw[i] * weight[chosen] > mw[chosen] * weight[i]))
				chosen = i;
		if (chosen < 3)
			s->level[chosen]++;
		s->change_ns = now;
	} else if (s->total_mw < s->allowed_mw - 1000) {
		apple_pmp_power_release(s, now, weight);
	}
}

/* Atomic publication contains the sample time and restriction together.
 * Zero, stale, future or malformed publications all select full protection.
 */
static inline unsigned long long apple_pmp_gpu_budget_pack(unsigned int level,
							 unsigned long long ns)
{
	return ((ns / 1000000ULL) << 4) | (level < 8 ? level : 8);
}

static inline unsigned int apple_pmp_gpu_budget_level(unsigned long long value,
						      unsigned long long now)
{
	if (!value || now / 1000000ULL - (value >> 4) >
	    APPLE_PMP_POWER_STALE_NS / 1000000ULL || (value & 15) > 8)
		return 8;
	return value & 15;
}
/* Provider-serialized consumer epochs. A rail read started for one consumer
 * must never relax the budget of a replacement that attached while it slept.
 */
struct apple_pmp_gpu_lease {
	unsigned long long epoch, publication;
	bool attached;
};

static inline unsigned long long apple_pmp_gpu_lease_attach(struct apple_pmp_gpu_lease *s)
{
	if (s->attached || s->epoch == ~0ULL)
		return 0;
	s->attached = true;
	s->publication = 0;
	return ++s->epoch;
}

static inline void apple_pmp_gpu_lease_detach(struct apple_pmp_gpu_lease *s,
					     unsigned long long epoch)
{
	if (s->epoch == epoch) {
		s->attached = false;
		s->publication = 0;
	}
}

static inline void apple_pmp_gpu_lease_publish(struct apple_pmp_gpu_lease *s,
	unsigned long long epoch, unsigned int level, unsigned long long sample_ns)
{
	/* Invalidation is always safe, including removal/mode changes. */
	if (!sample_ns)
		s->publication = 0;
	else if (s->attached && epoch == s->epoch)
		s->publication = apple_pmp_gpu_budget_pack(level, sample_ns);
}

static inline unsigned int apple_pmp_gpu_lease_level(const struct apple_pmp_gpu_lease *s,
	unsigned long long epoch, unsigned long long now)
{
	return s->attached && s->epoch == epoch ?
		apple_pmp_gpu_budget_level(s->publication, now) : 8;
}
/*
 * Compose PMP PMU-TO-CLPC effort ceiling (1e6 = uncapped, 0 = min OPP) with
 * Abbey AON-PTD 0mtb/1mtb hardware PI droop control effort (0 = no droop,
 * 1e6 = max mitigation). Returns the strictest allowed effort in [0, 1e6].
 */
static inline int apple_pmp_effective_pmu_effort(unsigned int pmu_effort_ppm,
						 unsigned int btm_pi_eff_ppm)
{
	unsigned int pmu_cap = pmu_effort_ppm < (unsigned int)APPLE_PMP_EFFORT_ONE ?
			       pmu_effort_ppm : (unsigned int)APPLE_PMP_EFFORT_ONE;
	unsigned int pi_eff = btm_pi_eff_ppm < (unsigned int)APPLE_PMP_EFFORT_ONE ?
			      btm_pi_eff_ppm : (unsigned int)APPLE_PMP_EFFORT_ONE;
	unsigned int pi_cap = (unsigned int)APPLE_PMP_EFFORT_ONE - pi_eff;

	return (int)(pmu_cap < pi_cap ? pmu_cap : pi_cap);
}
#endif
