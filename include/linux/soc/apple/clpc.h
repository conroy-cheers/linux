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

#define APPLE_CLPC_ANE_DUTY_MIN		250U
#define APPLE_CLPC_ANE_DUTY_FULL	1000U

/* What the thermal governor holds the CLPC's rails and clients to. */
struct apple_clpc_thermal_limits {
	unsigned int gpu_cap_mw;	/* 0 for no cap */
	unsigned int gpu_cap_level;
	unsigned int dcs_cap_state;
	unsigned int soc_cap_state;
	bool hard_dcs_ceiling;		/* hold other PMC agents to it too */
	bool ane_throttled;
	unsigned int ane_duty_permille;
};

/* The PMC packs a rail's state in four bits. */
#define APPLE_CLPC_MAX_RAIL_STATES	16

/*
 * The states a SoC's DCS and fabric rails have. A table is all zeroes where the
 * SoC's figures are not known; otherwise it rises over states 0..max_state.
 */
struct apple_clpc_rail_info {
	unsigned int dcs_max_state;
	unsigned int soc_max_state;
	u32 dcs_rate_mtps[APPLE_CLPC_MAX_RAIL_STATES];
	u32 dcs_power_mw[APPLE_CLPC_MAX_RAIL_STATES];
	u32 soc_power_mw[APPLE_CLPC_MAX_RAIL_STATES];
};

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
unsigned int apple_clpc_gpu_power_cap(struct apple_clpc_gpu *gpu);
unsigned int apple_clpc_gpu_power_cap_level(struct apple_clpc_gpu *gpu,
					    unsigned int *max_level);
/* Thermal governor interface; @np is the CLPC's node. May sleep. */
int apple_clpc_set_thermal_limits(const struct device_node *np,
				  const struct apple_clpc_thermal_limits *limits);
void apple_clpc_set_power_sampler(const struct device_node *np, void (*sample)(void));
int apple_clpc_get_rail_info(const struct device_node *np,
			     struct apple_clpc_rail_info *info);
bool apple_clpc_is_low_power(const struct device_node *np);
unsigned int apple_clpc_get_gpu_power_mw(const struct device_node *np);
void apple_clpc_ane_get_status(const struct device_node *np, bool *active,
			       unsigned int *util_permille);
int apple_clpc_sample_cpu_energy(const struct device_node *np,
				 struct apple_clpc_cpu_energy_snap *snap);
int apple_clpc_sample_soc_dpe(const struct device_node *np,
			      struct apple_clpc_soc_dpe_snap *snap);
int apple_clpc_sample_ane_energy(const struct device_node *np, u64 *ticks,
				 u64 *timestamp_ns, u32 *fj_per_tick);
enum platform_profile_option apple_clpc_gpu_profile(const struct apple_clpc_gpu *gpu);
enum platform_profile_option apple_clpc_active_profile(void);
void apple_clpc_gpu_put(struct apple_clpc_gpu *gpu);
/* Optional, single-publisher input: success with NULL means no provider. */
int apple_clpc_ane_get(struct device *dev, struct apple_clpc_ane **out);
void apple_clpc_ane_set_active(struct apple_clpc_ane *ane, bool active);
unsigned int apple_clpc_ane_duty_permille(const struct apple_clpc_ane *ane);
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

static inline int
apple_clpc_set_thermal_limits(const struct device_node *np,
			      const struct apple_clpc_thermal_limits *limits)
{
	return -ENODEV;
}

static inline void apple_clpc_set_power_sampler(const struct device_node *np,
						void (*sample)(void))
{
}

static inline int apple_clpc_get_rail_info(const struct device_node *np,
					   struct apple_clpc_rail_info *info)
{
	return -ENODEV;
}

static inline bool apple_clpc_is_low_power(const struct device_node *np)
{
	return false;
}

static inline unsigned int apple_clpc_get_gpu_power_mw(const struct device_node *np)
{
	return 0;
}

static inline void apple_clpc_ane_get_status(const struct device_node *np,
					     bool *active,
					     unsigned int *util_permille)
{
	*active = false;
	*util_permille = 0;
}

static inline int
apple_clpc_sample_cpu_energy(const struct device_node *np,
			     struct apple_clpc_cpu_energy_snap *snap)
{
	return -ENODEV;
}

static inline int apple_clpc_sample_soc_dpe(const struct device_node *np,
					    struct apple_clpc_soc_dpe_snap *snap)
{
	return -ENODEV;
}

static inline int apple_clpc_sample_ane_energy(const struct device_node *np,
					       u64 *ticks, u64 *timestamp_ns,
					       u32 *fj_per_tick)
{
	return -ENODEV;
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

static inline unsigned int
apple_clpc_ane_duty_permille(const struct apple_clpc_ane *ane)
{
	return APPLE_CLPC_ANE_DUTY_FULL;
}

static inline void apple_clpc_ane_put(struct apple_clpc_ane *ane) {}
#endif
#endif
