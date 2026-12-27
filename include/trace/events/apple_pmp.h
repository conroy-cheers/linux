/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#undef TRACE_SYSTEM
#define TRACE_SYSTEM apple_pmp

#if !defined(_TRACE_APPLE_PMP_H) || defined(TRACE_HEADER_MULTI_READ)
#define _TRACE_APPLE_PMP_H

#include <linux/tracepoint.h>
#include <linux/types.h>

#ifndef _TRACE_APPLE_PMP_STRUCTS
#define _TRACE_APPLE_PMP_STRUCTS
#define APPLE_PMP_SCHED_TELEM_PCORES	32

/*
 * What the thermal governor tells a scheduler, in milliwatts and
 * millidegrees. BPF consumers attach to the typed tracepoint below and read
 * this through its BTF (CO-RE), so fields may be added, moved or dropped
 * without a copy of the layout, or a version number, on their side.
 */
struct apple_pmp_sched_telem {
	u32 nr_pcores;
	u32 nr_clusters;
	u32 p_mw;
	u32 e_mw;
	u32 gpu_mw;
	u32 pkg_mw;		/* package budget */
	u32 util_mw;		/* utility budget, 0 for none */
	u32 bg_mw;		/* background budget, 0 for none */
	u32 skin_mc;
	u32 rec_p_cores;
	u32 low_power;
	u32 high_e;
	u32 pcore_mw[APPLE_PMP_SCHED_TELEM_PCORES];
};
#endif

/*
 * Bare tracepoint: no tracefs event, only a typed attachment point. Called
 * after every power sample, from process context, with no lock held.
 */
DECLARE_TRACE(apple_pmp_sched_telem,
	TP_PROTO(const struct apple_pmp_sched_telem *telem),
	TP_ARGS(telem));

#endif /* _TRACE_APPLE_PMP_H */

#include <trace/define_trace.h>
