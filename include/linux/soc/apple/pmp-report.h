/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple SoC PMP report region
 * Copyright (C) The Asahi Linux Contributors
 */

#ifndef _LINUX_SOC_APPLE_PMP_REPORT_H_
#define _LINUX_SOC_APPLE_PMP_REPORT_H_

#include <linux/errno.h>
#include <linux/types.h>

struct device_node;
struct device;

struct apple_pmp_smc_budget {
	u64 last_rx_ns;
	u32 pkg_mw;
	u32 smc_power_mw;
	u32 voltreg_mw;
	u32 dram_th1_mw;
	u32 dram_th2_mw;
	u32 dram_ce_mw;
	u32 pwrmode_mw;
	u32 hipmode_mw;
	u32 camfloor_mw;
	u32 util_mw;
	u32 bg_mw;
	bool valid;
};

struct apple_pmp_soc_energy {
	u64 avd_ticks;
	u64 aon_ticks;
	u64 rest_ticks;
	u64 timestamp_ns;
};

struct apple_pmp_clpc_telemetry {
	u32 pkg_1s_mw;
	u32 pkg_100ms_mw;
	u32 cpu_1s_mw;
	u32 cpu_100ms_mw;
	u32 pkg_limit_mw;
};

#if IS_ENABLED(CONFIG_APPLE_PMP_REPORT)
/* CPU memory-floor GPU demand input; no-op without an admitted owner. */
void apple_pmp_floor_gpu_activity(bool busy);
void apple_pmp_floor_gpu_account(u64 start, u64 end, u64 hz, u64 busy_ns,
				unsigned int pct);
int apple_pmp_report_ane_available(const struct device_node *np);
int apple_pmp_report_ane_perf(const struct device_node *np,
			      struct device *owner, unsigned int level, bool *held);
int apple_pmp_report_wait_supplier_ready(struct device *supplier, unsigned int timeout_ms);
int apple_pmp_report_wait_running(struct device_node *report_np, unsigned int timeout_ms);
/* Caller holds the PMP owner's vote lock and keeps the supplier bound. */
int apple_pmp_report_check_t6030_gfx(struct device *supplier);
int apple_pmp_report_set_t6030_gfx(struct device *supplier, bool enable);
/* After the G15 firmware is running; not reentrant; the request stays until reboot. */
int apple_pmp_report_t6031_gfx(bool enable);
int apple_pmp_report_wait_ready(struct device_node *entry, unsigned long timeout);
int apple_pmp_report_check_t6030_ack(const struct device_node *entry);
int apple_pmp_report_fast_die_effort(const struct device_node *np,
				     unsigned int lane, u8 *effort);
/*
 * Callback invoked in hard-IRQ context when the PMP updates the fast
 * die-temperature effort (err == 0) or reports a firmware fault (err < 0).
 */
typedef void (*apple_pmp_fast_die_cb_t)(void *data, u8 effort, int err);
int apple_pmp_report_fast_die_subscribe(const struct device_node *np,
					unsigned int lane,
					apple_pmp_fast_die_cb_t cb, void *data);
void apple_pmp_report_fast_die_unsubscribe(const struct device_node *np,
					   unsigned int lane,
					   apple_pmp_fast_die_cb_t cb, void *data);
int apple_pmp_report_lts_volt_cap(const struct device_node *np,
				  unsigned int lane, u16 *cap_mv, bool *urgent);
/*
 * Callback invoked in hard-IRQ context when the PMP updates the LTS voltage
 * cap (err == 0, cap_mv in mV) or reports a firmware fault (err < 0).
 */
typedef void (*apple_pmp_lts_vcap_cb_t)(void *data, u16 cap_mv, bool urgent, int err);
int apple_pmp_report_lts_vcap_subscribe(const struct device_node *np,
					unsigned int lane,
					apple_pmp_lts_vcap_cb_t cb, void *data);
void apple_pmp_report_lts_vcap_unsubscribe(const struct device_node *np,
					   unsigned int lane,
					   apple_pmp_lts_vcap_cb_t cb, void *data);
/* The thermal governor's records; @np is the report's node. */
int apple_pmp_report_read_smc_budget(const struct device_node *np,
				     struct apple_pmp_smc_budget *out);
int apple_pmp_report_write_clpc_telemetry(const struct device_node *np,
					  const struct apple_pmp_clpc_telemetry *in);
int apple_pmp_report_read_soc_energy(const struct device_node *np,
				     struct apple_pmp_soc_energy *out);
int apple_pmp_report_read_pmu_effort(const struct device_node *np, u32 *effort_ppm);
void apple_pmp_report_sleep(struct device *pmp, bool at_commit);
void apple_pmp_report_wake(struct device *pmp, bool lost_power);
void apple_pmp_report_mark_crashed(struct device *pmp);
void apple_pmp_report_mark_retired(struct device *pmp);
bool apple_pmp_report_is_retired(struct device *pmp);
int apple_pmp_report_entry_request(const struct device_node *entry, bool enable);
int apple_pmp_report_entry_commit_owned(const struct device_node *entry, bool owned);
int apple_pmp_report_entry_withdraw_polled(const struct device_node *entry);
/*
 * Set or clear one bit of the PMP power request word of the report bound to @report_np, under the
 * report's lock, with the acknowledge wait (see pmp-report.c).
 */
int apple_pmp_report_set_request(const struct device_node *report_np, unsigned int id,
				 bool enable, bool no_ack);
bool apple_pmp_report_is_ready(const struct device_node *report_np);
/*
 * T6001: the GPU driver reports each operation in flight. With the pmp_report.agx_vote parameter set, the AGX request (PS-REQ bit 9) is
 * set while any operation runs and cleared agx_vote_idle_ms after the last one ends. Parameter off: no effect. Both may be called from
 * any context. release() clears the request at once (GPU driver unbind), process context.
 */
void apple_pmp_agx_activity_begin(void);
void apple_pmp_agx_activity_end(void);
void apple_pmp_agx_activity_release(void);
void apple_pmp_agx_activity_resume(void);
#else
static inline int apple_pmp_report_entry_request(const struct device_node *entry,
						 bool enable)
{
	return 0;
}

static inline int apple_pmp_report_entry_commit_owned(const struct device_node *entry,
						      bool owned)
{
	return -ENODEV;
}

static inline int apple_pmp_report_entry_withdraw_polled(const struct device_node *entry)
{
	return 0;
}

static inline void apple_pmp_report_sleep(struct device *pmp, bool at_commit)
{
}

static inline void apple_pmp_report_wake(struct device *pmp, bool lost_power)
{
}

static inline void apple_pmp_report_mark_crashed(struct device *pmp)
{
}

static inline void apple_pmp_report_mark_retired(struct device *pmp)
{
}

static inline bool apple_pmp_report_is_retired(struct device *pmp)
{
	return false;
}

static inline int apple_pmp_report_ane_available(const struct device_node *np)
{
	return -EOPNOTSUPP;
}

static inline int apple_pmp_report_ane_perf(const struct device_node *np,
					    struct device *owner, unsigned int level, bool *held)
{
	*held = false;
	return -EOPNOTSUPP;
}

static inline void apple_pmp_agx_activity_begin(void)
{
}

static inline void apple_pmp_agx_activity_end(void)
{
}

static inline void apple_pmp_agx_activity_resume(void)
{
}

static inline void apple_pmp_agx_activity_release(void)
{
}

static inline int apple_pmp_report_wait_supplier_ready(struct device *supplier,
						unsigned int timeout_ms)
{
	return -ENODEV;
}

static inline int apple_pmp_report_wait_running(struct device_node *report_np,
						unsigned int timeout_ms)
{
	return -ENODEV;
}

static inline int apple_pmp_report_check_t6030_gfx(struct device *supplier)
{
	return -ENODEV;
}

static inline int apple_pmp_report_set_t6030_gfx(struct device *supplier, bool enable)
{
	return -ENODEV;
}

static inline int apple_pmp_report_check_t6030_ack(const struct device_node *entry)
{
	return -ENODEV;
}

static inline int apple_pmp_report_t6031_gfx(bool enable)
{
	return -ENODEV;
}

static inline int apple_pmp_report_wait_ready(struct device_node *entry,
					      unsigned long timeout)
{
	return -ENODEV;
}

static inline int apple_pmp_report_fast_die_effort(const struct device_node *np,
						   unsigned int lane, u8 *effort)
{
	return -ENODEV;
}

typedef void (*apple_pmp_fast_die_cb_t)(void *data, u8 effort, int err);

static inline int apple_pmp_report_fast_die_subscribe(const struct device_node *np,
						      unsigned int lane,
						      apple_pmp_fast_die_cb_t cb,
						      void *data)
{
	return -EOPNOTSUPP;
}

static inline void apple_pmp_report_fast_die_unsubscribe(const struct device_node *np,
							 unsigned int lane,
							 apple_pmp_fast_die_cb_t cb,
							 void *data)
{
}

static inline int apple_pmp_report_lts_volt_cap(const struct device_node *np,
						unsigned int lane, u16 *cap_mv,
						bool *urgent)
{
	return -ENODEV;
}

typedef void (*apple_pmp_lts_vcap_cb_t)(void *data, u16 cap_mv, bool urgent, int err);

static inline int apple_pmp_report_lts_vcap_subscribe(const struct device_node *np,
						      unsigned int lane,
						      apple_pmp_lts_vcap_cb_t cb,
						      void *data)
{
	return -EOPNOTSUPP;
}

static inline void apple_pmp_report_lts_vcap_unsubscribe(const struct device_node *np,
							 unsigned int lane,
							 apple_pmp_lts_vcap_cb_t cb,
							 void *data)
{
}

static inline int apple_pmp_report_read_smc_budget(const struct device_node *np,
						   struct apple_pmp_smc_budget *out)
{
	return -ENODEV;
}

static inline int
apple_pmp_report_write_clpc_telemetry(const struct device_node *np,
				      const struct apple_pmp_clpc_telemetry *in)
{
	return -ENODEV;
}
static inline int
apple_pmp_report_read_soc_energy(const struct device_node *np,
				 struct apple_pmp_soc_energy *out)
{
	return -ENODEV;
}

static inline int
apple_pmp_report_read_pmu_effort(const struct device_node *np, u32 *effort_ppm)
{
	return -ENODEV;
}

static inline int apple_pmp_report_set_request(const struct device_node *report_np,
					       unsigned int id, bool enable, bool no_ack)
{
	return -ENODEV;
}

static inline bool apple_pmp_report_is_ready(const struct device_node *report_np)
{
	return false;
}

static inline void apple_pmp_floor_gpu_activity(bool busy)
{
}

static inline void apple_pmp_floor_gpu_account(u64 start, u64 end, u64 hz, u64 busy_ns,
				unsigned int pct)
{
}
#endif

#endif /* _LINUX_SOC_APPLE_PMP_REPORT_H_ */
