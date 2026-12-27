/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _LINUX_SOC_APPLE_PMU_FW_H_
#define _LINUX_SOC_APPLE_PMU_FW_H_

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct device_node;

/* @np is the mailbox's node. May sleep; -ENODEV while no driver is bound. */
#if IS_REACHABLE(CONFIG_APPLE_CLPC)
bool apple_pmu_fw_supports_auto_rate(const struct device_node *np);
bool apple_pmu_fw_supports_vdd_droop(const struct device_node *np);
int apple_pmu_fw_set_cpms_rate(const struct device_node *np, u16 rate_ms);
int apple_pmu_fw_set_vdd_droop_mv(const struct device_node *np, u32 mv);
#else
static inline bool apple_pmu_fw_supports_auto_rate(const struct device_node *np)
{
	return false;
}

static inline bool apple_pmu_fw_supports_vdd_droop(const struct device_node *np)
{
	return false;
}

static inline int apple_pmu_fw_set_cpms_rate(const struct device_node *np, u16 rate_ms)
{
	return -ENODEV;
}

static inline int apple_pmu_fw_set_vdd_droop_mv(const struct device_node *np, u32 mv)
{
	return -ENODEV;
}
#endif

#endif /* _LINUX_SOC_APPLE_PMU_FW_H_ */
