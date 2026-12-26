/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _LINUX_SOC_APPLE_PMU_FW_H_
#define _LINUX_SOC_APPLE_PMU_FW_H_

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

#if IS_REACHABLE(CONFIG_APPLE_CLPC)
bool apple_pmu_fw_available(void);
bool apple_pmu_fw_supports_auto_rate(void);
bool apple_pmu_fw_supports_vdd_droop(void);
int apple_pmu_fw_set_cpms_rate(u16 rate_ms);
int apple_pmu_fw_set_vdd_droop_mv(u32 mv);
int apple_pmu_fw_write_host_irq(u8 trigger_id);
#else
static inline bool apple_pmu_fw_available(void)
{
	return false;
}
static inline bool apple_pmu_fw_supports_auto_rate(void)
{
	return false;
}
static inline bool apple_pmu_fw_supports_vdd_droop(void)
{
	return false;
}
static inline int apple_pmu_fw_set_cpms_rate(u16 rate_ms)
{
	return -ENODEV;
}
static inline int apple_pmu_fw_set_vdd_droop_mv(u32 mv)
{
	return -ENODEV;
}
static inline int apple_pmu_fw_write_host_irq(u8 trigger_id)
{
	return -ENODEV;
}
#endif

#endif /* _LINUX_SOC_APPLE_PMU_FW_H_ */
