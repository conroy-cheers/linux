/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _LINUX_SOC_APPLE_CLPC_H
#define _LINUX_SOC_APPLE_CLPC_H

#include <linux/device.h>
#include <linux/errno.h>
#include <linux/platform_profile.h>
#include <linux/property.h>

struct apple_clpc_gpu;
struct apple_clpc_ane;

#define APPLE_CLPC_SNAP_MAX_CLUSTERS	8
#define APPLE_CLPC_SNAP_MAX_PCORES	32

struct apple_clpc_cpu_energy_snap {
	u64 e_ticks;
	u64 p_ticks;
	u64 cluster_ticks[APPLE_CLPC_SNAP_MAX_CLUSTERS];
	u64 pcore_ticks[APPLE_CLPC_SNAP_MAX_PCORES];
	u64 timestamp_ns;
	u32 pj_per_tick;
	u8 nr_clusters;
	u8 nr_pcores;
};

struct apple_clpc_soc_dpe_snap {
	u64 dram_ticks;   /* DRAM + DCS */
	u64 fabric_ticks; /* AMCC */
	u64 disp_ticks;   /* DISP + DISPEXT */
	u64 media_ticks;  /* ISP + AVE + MSR */
	u64 timestamp_ns;
	u32 pj_per_tick;
};

#if IS_REACHABLE(CONFIG_APPLE_CLPC)
int apple_clpc_smc_profile(const struct device_node *smc);
int apple_clpc_gpu_get(struct device *dev, struct apple_clpc_gpu **out);
bool apple_clpc_gpu_has_demand(const struct apple_clpc_gpu *gpu);
void apple_clpc_gpu_set_active(struct apple_clpc_gpu *gpu, bool active);
void apple_clpc_gpu_poke(struct apple_clpc_gpu *gpu, u64 count);
void apple_clpc_gpu_note_submissions(struct apple_clpc_gpu *gpu, u64 count);
void apple_clpc_gpu_set_busy(struct apple_clpc_gpu *gpu, unsigned int permille);
void apple_clpc_gpu_clear_busy(struct apple_clpc_gpu *gpu);
void apple_clpc_gpu_set_power_mw(struct apple_clpc_gpu *gpu, unsigned int power_mw);
unsigned int apple_clpc_get_gpu_power_mw(void);
int apple_clpc_sample_cpu_energy(struct apple_clpc_cpu_energy_snap *snap);
int apple_clpc_sample_soc_dpe(struct apple_clpc_soc_dpe_snap *snap);
int apple_clpc_sample_ane_energy(u64 *ticks, u64 *timestamp_ns, u32 *fj_per_tick);
unsigned int apple_clpc_gpu_power_cap(struct apple_clpc_gpu *gpu);
unsigned int apple_clpc_gpu_power_cap_level(struct apple_clpc_gpu *gpu,
					    unsigned int *max_level);
void apple_clpc_set_thermal_gpu_cap(unsigned int cap_mw, unsigned int level);
void apple_clpc_set_dram_thermal_limit(unsigned int dram_budget_mw, int pkg_effort);
void apple_clpc_set_mem_fabric_limits(unsigned int dcs_cap, unsigned int soc_cap,
				      bool hard_dcs_ceiling);
int apple_clpc_get_max_states(unsigned int *dcs_max, unsigned int *soc_max);
void apple_clpc_set_ane_thermal_limit(bool throttled);
void apple_clpc_set_ane_duty_permille(unsigned int permille);
unsigned int apple_clpc_get_ane_duty_permille(void);
void apple_clpc_ane_get_status(bool *active, unsigned int *util_permille);
bool apple_clpc_is_low_power(void);
enum platform_profile_option apple_clpc_gpu_profile(const struct apple_clpc_gpu *gpu);
enum platform_profile_option apple_clpc_active_profile(void);
void apple_clpc_gpu_put(struct apple_clpc_gpu *gpu);
/* Optional, single-publisher input: success with NULL means no provider. */
int apple_clpc_ane_get(struct device *dev, struct apple_clpc_ane **out);
void apple_clpc_ane_set_active(struct apple_clpc_ane *ane, bool active);
void apple_clpc_ane_put(struct apple_clpc_ane *ane);
#else
static inline int apple_clpc_smc_profile(const struct device_node *smc)
{
	return -ENODEV;
}

static inline int apple_clpc_gpu_get(struct device *dev, struct apple_clpc_gpu **out)
{
	*out = NULL;
	return device_property_present(dev, "apple,clpc") ? -ENODEV : 0;
}

static inline bool apple_clpc_gpu_has_demand(const struct apple_clpc_gpu *gpu)
{
	return false;
}

static inline void apple_clpc_gpu_set_active(struct apple_clpc_gpu *gpu, bool active) {}
static inline void apple_clpc_gpu_poke(struct apple_clpc_gpu *gpu, u64 count) {}
static inline void apple_clpc_gpu_note_submissions(struct apple_clpc_gpu *gpu, u64 count) {}
static inline void apple_clpc_gpu_set_busy(struct apple_clpc_gpu *gpu, unsigned int permille) {}
static inline void apple_clpc_gpu_clear_busy(struct apple_clpc_gpu *gpu) {}
static inline void apple_clpc_gpu_set_power_mw(struct apple_clpc_gpu *gpu,
					       unsigned int power_mw) {}

static inline unsigned int apple_clpc_get_gpu_power_mw(void)
{
	return 0;
}

static inline int apple_clpc_sample_cpu_energy(struct apple_clpc_cpu_energy_snap *snap)
{
	return -ENODEV;
}

static inline int apple_clpc_sample_soc_dpe(struct apple_clpc_soc_dpe_snap *snap)
{
	return -ENODEV;
}

static inline int apple_clpc_sample_ane_energy(u64 *ticks, u64 *timestamp_ns,
					       u32 *fj_per_tick)
{
	return -ENODEV;
}

static inline unsigned int apple_clpc_gpu_power_cap(struct apple_clpc_gpu *gpu)
{
	return 0;
}

static inline unsigned int apple_clpc_gpu_power_cap_level(struct apple_clpc_gpu *gpu,
							  unsigned int *max_level)
{
	if (max_level)
		*max_level = 0;
	return 0;
}

static inline void apple_clpc_set_thermal_gpu_cap(unsigned int cap_mw,
						  unsigned int level) {}
static inline void apple_clpc_set_dram_thermal_limit(unsigned int dram_budget_mw,
						     int pkg_effort) {}
static inline void apple_clpc_set_mem_fabric_limits(unsigned int dcs_cap,
						    unsigned int soc_cap,
						    bool hard_dcs_ceiling) {}
static inline int apple_clpc_get_max_states(unsigned int *dcs_max,
					    unsigned int *soc_max)
{
	return -ENODEV;
}
static inline void apple_clpc_set_ane_thermal_limit(bool throttled) {}
static inline void apple_clpc_set_ane_duty_permille(unsigned int permille) {}
static inline unsigned int apple_clpc_get_ane_duty_permille(void)
{
	return 1000;
}
static inline void apple_clpc_ane_get_status(bool *active,
					     unsigned int *util_permille)
{
	if (active)
		*active = false;
	if (util_permille)
		*util_permille = 0;
}

static inline bool apple_clpc_is_low_power(void)
{
	return false;
}

static inline enum platform_profile_option
apple_clpc_gpu_profile(const struct apple_clpc_gpu *gpu)
{
	return PLATFORM_PROFILE_BALANCED;
}

static inline enum platform_profile_option apple_clpc_active_profile(void)
{
	return PLATFORM_PROFILE_BALANCED;
}

static inline void apple_clpc_gpu_put(struct apple_clpc_gpu *gpu) {}

/* ANE remains usable when the optional floor provider is not reachable. */
static inline int apple_clpc_ane_get(struct device *dev, struct apple_clpc_ane **out)
{
	*out = NULL;
	return 0;
}

static inline void apple_clpc_ane_set_active(struct apple_clpc_ane *ane, bool active) {}

static inline void apple_clpc_ane_put(struct apple_clpc_ane *ane) {}
#endif
#endif
