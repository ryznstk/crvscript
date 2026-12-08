// SPDX-License-Identifier: GPL-2.0-only
/*
 * Helix WALT CPUFreq Governor for Qualcomm SM8635 (peridot)
 *
 * Based on Qualcomm WALT cpufreq governor:
 * Copyright (C) 2016, Intel Corporation
 * Copyright (c) 2020-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022-2024, Qualcomm Innovation Center, Inc. All rights reserved.
 * Copyright (C) 2026 BLU
 */

#define pr_fmt(fmt) "helix: " fmt

#include <linux/energy_model.h>
#include <linux/kthread.h>
#include <linux/sched/topology.h>
#include <trace/events/power.h>

#include "walt.h"
#include "trace.h"

#define KHZ				1000
#define TARGET_LOAD			80
#define NL_RATIO			75
#define DEFAULT_HISPEED_LOAD		90
#define DEFAULT_SILVER_RTG_BOOST_FREQ	1000000
#define DEFAULT_GOLD_RTG_BOOST_FREQ	768000
#define DEFAULT_PRIME_RTG_BOOST_FREQ	0
#define HX_IDLE_EXIT_NS			((s64)(30LL * NSEC_PER_MSEC))

enum hx_profile {
	HX_PROFILE_BALANCED = 0,
	HX_PROFILE_PERFORMANCE,
	HX_PROFILE_BATTERY,
	HX_PROFILE_GAMING,
	HX_PROFILE_MAX,
};

enum hx_cluster {
	HX_CLUSTER_LITTLE = 0,
	HX_CLUSTER_BIG,
	HX_CLUSTER_PRIME,
	HX_CLUSTER_MAX,
};

struct hxgov_profile_data {
	unsigned int up_rate_limit_us;
	unsigned int down_rate_limit_us;
	unsigned int bit_shift1;
	unsigned int bit_shift1_2;
	unsigned int bit_shift2;
	unsigned int target_load1;
	unsigned int target_load2;
	unsigned int freq_step_hysteresis;
	unsigned int pump_down_step;
	unsigned int hispeed_load;
	unsigned int hispeed_freq;
	bool pl;
};

/*
 * Per-profile, per-cluster defaults for SM8635 (3+4+1).
 * Default hispeed_freq values avoid the inefficient Gold/Prime OPPs skipped
 * in hxgov_skip_bad_freqs().
 */
static const struct hxgov_profile_data hx_profiles[HX_PROFILE_MAX][HX_CLUSTER_MAX] = {
	[HX_PROFILE_BALANCED] = {
		[HX_CLUSTER_LITTLE] = { 1000,  5000,  9, 2,  8, 35, 75, 15, 35, 90, 1305600, true  },
		[HX_CLUSTER_BIG]    = {  800,  5000, 10, 2,  6, 26, 72, 15, 30, 90, 1555200, true  },
		[HX_CLUSTER_PRIME]  = {  800,  4000, 10, 2,  5, 22, 70, 18, 25, 90, 1497600, true  },
	},
	[HX_PROFILE_PERFORMANCE] = {
		[HX_CLUSTER_LITTLE] = {  500,  8000,  8, 2, 10, 28, 80,  5, 25, 80, 1651200, true  },
		[HX_CLUSTER_BIG]    = {  250,  8000,  9, 2,  8, 20, 78,  5, 20, 80, 2188800, true  },
		[HX_CLUSTER_PRIME]  = {  250,  8000,  9, 2,  7, 18, 75,  5, 20, 80, 2112000, true  },
	},
	[HX_PROFILE_BATTERY] = {
		[HX_CLUSTER_LITTLE] = { 2000,  2500, 10, 3,  7, 45, 65, 20,  0, 95, 1017600, false },
		[HX_CLUSTER_BIG]    = { 2000,  2500, 10, 3,  5, 38, 62, 25,  0, 95, 1267200, false },
		[HX_CLUSTER_PRIME]  = { 2500,  2000, 10, 4,  4, 35, 60, 25,  0, 95, 1248000, false },
	},
	[HX_PROFILE_GAMING] = {
		[HX_CLUSTER_LITTLE] = {  250,  8000,  8, 2,  9, 25, 85,  5, 20, 78, 1804800, true  },
		[HX_CLUSTER_BIG]    = {  100, 10000,  8, 2,  8, 18, 82,  5, 15, 75, 2400000, true  },
		[HX_CLUSTER_PRIME]  = {  100, 10000,  8, 2,  7, 15, 80,  5, 15, 75, 2457600, true  },
	},
};

struct hxgov_stats {
	u64 zone1;
	u64 zone2;
	u64 zone3;
	u64 em_knee;
	u64 hyst_snap;
	u64 pump_down;
	u64 fast_ramp;
	u64 thermal_relax;
	u64 osc_damp;
	u64 idle_exit;
};

struct hxgov_tunables {
	struct gov_attr_set	attr_set;
	unsigned int		up_rate_limit_us;
	unsigned int		down_rate_limit_us;
	unsigned int		hispeed_load;
	unsigned int		hispeed_freq;
	unsigned int		rtg_boost_freq;
	unsigned int		adaptive_low_freq;
	unsigned int		adaptive_high_freq;
	unsigned int		target_load1;
	unsigned int		target_load2;
	unsigned int		bit_shift1;
	unsigned int		bit_shift1_2;
	unsigned int		bit_shift2;
	unsigned int		freq_step_hysteresis;
	unsigned int		pump_down_step;
	unsigned int		profile;
	bool			pl;
	int			boost;
};

struct hxgov_policy {
	struct cpufreq_policy	*policy;
	u64			last_ws;
	u64			curr_cycles;
	u64			last_cyc_update_time;
	unsigned long		avg_cap;
	struct hxgov_tunables	*tunables;
	struct list_head	tunables_hook;
	unsigned long		hispeed_util;
	unsigned long		rtg_boost_util;
	unsigned long		max;

	raw_spinlock_t		update_lock;
	u64			last_freq_update_time;
	s64			min_rate_limit_ns;
	s64			up_rate_delay_ns;
	s64			down_rate_delay_ns;
	unsigned int		next_freq;
	unsigned int		cached_raw_freq;
	unsigned int		last_freq2;
	unsigned int		oscillation_score;
	unsigned int		em_knee_freq;
	unsigned int		driving_cpu;
	enum hx_cluster		cluster;
	struct hxgov_stats	stats;

	/* Slow-switch path only: */
	struct irq_work		irq_work;
	struct kthread_work	work;
	struct mutex		work_lock;
	struct kthread_worker	worker;
	struct task_struct	*thread;

	bool			limits_changed;
	bool			need_freq_update;
	bool			thermal_isolated;
};

struct hxgov_cpu {
	struct waltgov_callback	cb;
	struct hxgov_policy	*hx_policy;
	unsigned int		cpu;
	struct walt_cpu_load	walt_load;
	unsigned long		util;
	unsigned long		max;
	unsigned int		flags;
	unsigned int		reasons;
	bool			uclamp_boosted;
};

static DEFINE_PER_CPU(struct hxgov_cpu, hxgov_cpu);
static DEFINE_PER_CPU(struct hxgov_tunables *, hx_cached_tunables);

/************************ Governor internals ***********************/

static inline enum hx_cluster hx_get_cluster(unsigned int cpu)
{
	if (is_min_possible_cluster_cpu(cpu))
		return HX_CLUSTER_LITTLE;
	if (is_max_possible_cluster_cpu(cpu))
		return HX_CLUSTER_PRIME;
	return HX_CLUSTER_BIG;
}

static unsigned int hxgov_em_knee_freq(struct cpufreq_policy *policy)
{
#ifdef CONFIG_ENERGY_MODEL
	struct em_perf_domain *em = em_cpu_get(policy->cpu);
	unsigned long best_cost = ULONG_MAX;
	unsigned int knee_freq = 0;
	int i;

	if (!em)
		return 0;

	for (i = 0; i < em->nr_perf_states; i++) {
		if (em->table[i].cost && em->table[i].cost < best_cost) {
			best_cost = em->table[i].cost;
			knee_freq = em->table[i].frequency;
		}
	}

	return knee_freq;
#else
	return 0;
#endif
}

static void hx_apply_profile_tunables(struct hxgov_tunables *t,
				      unsigned int profile,
				      enum hx_cluster cl)
{
	const struct hxgov_profile_data *p;

	if (profile >= HX_PROFILE_MAX)
		profile = HX_PROFILE_BALANCED;
	if (cl >= HX_CLUSTER_MAX)
		cl = HX_CLUSTER_BIG;

	p = &hx_profiles[profile][cl];

	t->profile		= profile;
	t->up_rate_limit_us	= p->up_rate_limit_us;
	t->down_rate_limit_us	= p->down_rate_limit_us;
	t->bit_shift1		= p->bit_shift1;
	t->bit_shift1_2		= p->bit_shift1_2;
	t->bit_shift2		= p->bit_shift2;
	t->target_load1		= p->target_load1;
	t->target_load2		= p->target_load2;
	t->freq_step_hysteresis	= p->freq_step_hysteresis;
	t->pump_down_step	= p->pump_down_step;
	t->hispeed_load		= p->hispeed_load;
	t->hispeed_freq		= p->hispeed_freq;
	t->pl			= p->pl;
}

static inline void hxgov_update_min_rate_locked(struct hxgov_policy *hx_policy)
{
	hx_policy->min_rate_limit_ns = min(hx_policy->up_rate_delay_ns,
					   hx_policy->down_rate_delay_ns);
}

static unsigned long hx_freq_to_util(struct hxgov_policy *hx_policy,
				     unsigned int freq)
{
	return mult_frac(hx_policy->max, freq,
			 hx_policy->policy->cpuinfo.max_freq);
}

static bool hxgov_should_update_freq(struct hxgov_policy *hx_policy, u64 time)
{
	s64 delta_ns;

	if (unlikely(hx_policy->limits_changed)) {
		hx_policy->limits_changed = false;
		hx_policy->need_freq_update = true;
		return true;
	}

	delta_ns = (s64)(time - hx_policy->last_freq_update_time);
	return delta_ns >= hx_policy->min_rate_limit_ns;
}

static bool hxgov_up_down_rate_limit(struct hxgov_policy *hx_policy, u64 time,
				     unsigned int next_freq, bool fast_ramp,
				     bool thermal_relaxed)
{
	s64 delta_ns = (s64)(time - hx_policy->last_freq_update_time);
	s64 down_delay = hx_policy->down_rate_delay_ns;

	/* Another CPU on this policy already recorded a newer update */
	if (unlikely(delta_ns < 0))
		return true;

	/* Idle-exit fast wakeup: clear stale oscillation score after >= 30 ms */
	if (hx_policy->last_freq_update_time && delta_ns >= HX_IDLE_EXIT_NS) {
		hx_policy->oscillation_score = 0;
		hx_policy->stats.idle_exit++;
		if (next_freq > hx_policy->next_freq)
			return false;
	}

	if (next_freq > hx_policy->next_freq) {
		if (fast_ramp) {
			if (delta_ns < hx_policy->up_rate_delay_ns)
				hx_policy->stats.fast_ramp++;
			return false;
		}
		if (delta_ns < hx_policy->up_rate_delay_ns)
			return true;
		return false;
	}

	if (next_freq < hx_policy->next_freq) {
		if (!thermal_relaxed && hx_policy->oscillation_score >= 4) {
			down_delay += down_delay >> 1;
			if (delta_ns >= hx_policy->down_rate_delay_ns &&
			    delta_ns < down_delay)
				hx_policy->stats.osc_damp++;
		}
		if (delta_ns < down_delay)
			return true;
	}

	return false;
}

static void __hxgov_update_next_freq(struct hxgov_policy *hx_policy,
				     u64 time, unsigned int next_freq,
				     unsigned int raw_freq)
{
	if (next_freq == hx_policy->last_freq2 && hx_policy->oscillation_score < 10)
		hx_policy->oscillation_score++;
	else if (hx_policy->oscillation_score)
		hx_policy->oscillation_score--;

	hx_policy->last_freq2 = hx_policy->next_freq;
	hx_policy->cached_raw_freq = raw_freq;
	hx_policy->next_freq = next_freq;
	hx_policy->last_freq_update_time = time;
}

static bool hxgov_update_next_freq(struct hxgov_policy *hx_policy, u64 time,
				   unsigned int next_freq,
				   unsigned int raw_freq, bool fast_ramp,
				   bool thermal_relaxed)
{
	if (hx_policy->next_freq == next_freq) {
		if (hx_policy->oscillation_score)
			hx_policy->oscillation_score--;
		return false;
	}

	if (hxgov_up_down_rate_limit(hx_policy, time, next_freq, fast_ramp,
				     thermal_relaxed)) {
		hx_policy->cached_raw_freq = 0;
		return false;
	}

	__hxgov_update_next_freq(hx_policy, time, next_freq, raw_freq);
	return true;
}

static void hxgov_track_cycles(struct hxgov_policy *hx_policy,
			       unsigned int prev_freq, u64 upto)
{
	u64 delta_ns, cycles;
	u64 next_ws = hx_policy->last_ws + sched_ravg_window;

	upto = min(upto, next_ws);
	delta_ns = upto - hx_policy->last_cyc_update_time;
	delta_ns *= prev_freq;
	do_div(delta_ns, (NSEC_PER_SEC / KHZ));
	cycles = delta_ns;
	hx_policy->curr_cycles += cycles;
	hx_policy->last_cyc_update_time = upto;
}

static void hxgov_calc_avg_cap(struct hxgov_policy *hx_policy, u64 curr_ws,
			       unsigned int prev_freq)
{
	u64 last_ws = hx_policy->last_ws;
	unsigned int avg_freq;
	int cpu;

	if (curr_ws < last_ws) {
		printk_deferred("============ HELIX WALT CPUFREQ DUMP START ==============\n");
		for_each_online_cpu(cpu) {
			struct hxgov_cpu *hx_cpu = &per_cpu(hxgov_cpu, cpu);
			struct hxgov_policy *hx_pol_int = hx_cpu->hx_policy;

			if (!hx_pol_int)
				continue;

			printk_deferred("cpu=%d walt_load->ws=%llu and policy->last_ws=%llu\n",
					hx_cpu->cpu, hx_cpu->walt_load.ws,
					hx_pol_int->last_ws);
		}
		printk_deferred("============ HELIX WALT CPUFREQ DUMP END  ==============\n");
		WALT_BUG(WALT_BUG_WALT, NULL,
			 "policy->related_cpus=0x%x curr_ws=%llu < last_ws=%llu",
			 cpumask_bits(hx_policy->policy->related_cpus)[0], curr_ws,
			 last_ws);
	}

	if (curr_ws <= last_ws)
		return;

	if (curr_ws > (last_ws + sched_ravg_window)) {
		avg_freq = prev_freq;
		hx_policy->last_cyc_update_time = curr_ws;
	} else {
		hxgov_track_cycles(hx_policy, prev_freq, curr_ws);
		avg_freq = hx_policy->curr_cycles;
		avg_freq /= sched_ravg_window / (NSEC_PER_SEC / KHZ);
	}
	hx_policy->avg_cap = hx_freq_to_util(hx_policy, avg_freq);
	hx_policy->curr_cycles = 0;
	hx_policy->last_ws = curr_ws;
}

static void hxgov_fast_switch(struct hxgov_policy *hx_policy, u64 time,
			      unsigned int next_freq)
{
	struct cpufreq_policy *policy = hx_policy->policy;

	hxgov_track_cycles(hx_policy, hx_policy->policy->cur, time);
	cpufreq_driver_fast_switch(policy, next_freq);
}

static void hxgov_deferred_update(struct hxgov_policy *hx_policy)
{
	walt_irq_work_queue(&hx_policy->irq_work);
}

/*
 * 3-zone Helix frequency mapping:
 *  - Zone 1 (util < target_load1): gentle headroom via bit_shift1 (clamped >=
 *    bit_shift1_2 so crossing target_load1 is strictly monotonic).
 *  - Zone 2 (target_load1 <= util < target_load2): tunable headroom via
 *    bit_shift1_2 (2 = 1.25x WALT default, 3 = 1.125x, 4 = 1.0625x).
 *  - Zone 3 (util >= target_load2): trims top-end overshoot via bit_shift2
 *    while preserving monotonicity and bypassing trim when RT util >= 25%.
 */
static inline unsigned long hx_map_util_freq(unsigned long util,
					     struct hxgov_policy *hx_policy,
					     unsigned long cap, int cpu)
{
	struct hxgov_tunables *t = hx_policy->tunables;
	unsigned long fmax = hx_policy->policy->cpuinfo.max_freq;
	unsigned int shift1_2 = clamp(t->bit_shift1_2, 2U, 10U);
	unsigned int shift1 = max(clamp(t->bit_shift1, 2U, 10U), shift1_2);
	unsigned int shift2 = clamp(t->bit_shift2, 3U, 10U);
	unsigned long base = fmax + (fmax >> shift1_2);
	unsigned long thresh1, thresh2;

	if (unlikely(!cap))
		return fmax;

	thresh1 = mult_frac(cap, t->target_load1, 100);
	thresh2 = mult_frac(cap, t->target_load2, 100);

	if (util < thresh1) {
		hx_policy->stats.zone1++;
		return (fmax + (fmax >> shift1)) * util / cap;
	}

	if (util >= thresh2 && cpu_util_rt(cpu_rq(cpu)) < (cap >> 2)) {
		unsigned long trimmed = (base > (fmax >> shift2)) ?
					(base - (fmax >> shift2)) : fmax;

		hx_policy->stats.zone3++;
		return max(trimmed * util, base * thresh2) / cap;
	}

	hx_policy->stats.zone2++;
	return base * util / cap;
}

static unsigned int hx_get_next_freq(struct hxgov_policy *hx_policy,
				     unsigned long util, unsigned long max,
				     u64 time, bool fast_ramp,
				     bool thermal_relaxed)
{
	struct cpufreq_policy *policy = hx_policy->policy;
	struct hxgov_tunables *t = hx_policy->tunables;
	struct hxgov_cpu *hx_driv_cpu = &per_cpu(hxgov_cpu, hx_policy->driving_cpu);
	struct walt_sched_cluster *cluster;
	unsigned int freq, raw_freq, final_freq;
	bool skip = false;
	bool pumped_down = false;
	bool need_resolve = false;
	bool thermal_isolated_now = cpus_halted_by_client(
			policy->related_cpus, PAUSE_THERMAL);

	if (thermal_isolated_now) {
		if (!hx_policy->thermal_isolated) {
			hx_policy->thermal_isolated = true;
			policy->cached_resolved_idx = 0;
			final_freq = policy->freq_table[0].frequency;
			__hxgov_update_next_freq(hx_policy, time,
						 final_freq, final_freq);
		} else {
			final_freq = 0;
		}
		raw_freq = final_freq;
		freq = raw_freq;
		goto out;
	} else if (hx_policy->thermal_isolated) {
		hx_policy->thermal_isolated = false;
		hx_policy->need_freq_update = true;
	}

	raw_freq = hx_map_util_freq(util, hx_policy, max, hx_driv_cpu->cpu);
	freq = raw_freq;

	cluster = cpu_cluster(policy->cpu);
	if (cpumask_intersects(&cluster->cpus, cpu_partial_halt_mask) &&
	    is_state1())
		skip = true;

	/* Adaptive low/high frequency clamps */
	if (t->adaptive_high_freq && !skip) {
		if (raw_freq < t->adaptive_low_freq) {
			freq = t->adaptive_low_freq;
			hx_driv_cpu->reasons = CPUFREQ_REASON_ADAPTIVE_LOW;
		} else if (raw_freq <= t->adaptive_high_freq) {
			freq = t->adaptive_high_freq;
			hx_driv_cpu->reasons = CPUFREQ_REASON_ADAPTIVE_HIGH;
		}
	}

	/*
	 * Energy Model knee floor for sustained medium+ load.
	 * Skipped in Battery mode or when hardware thermal pressure is active.
	 */
	if (hx_policy->em_knee_freq &&
	    t->profile != HX_PROFILE_BATTERY &&
	    !thermal_relaxed &&
	    freq < hx_policy->em_knee_freq &&
	    util >= (max >> 1)) {
		freq = hx_policy->em_knee_freq;
		hx_policy->stats.em_knee++;
	}

	/* WALT thermal / performance fmax caps */
	if (freq > fmax_cap[SMART_FMAX_CAP][cluster->id]) {
		freq = fmax_cap[SMART_FMAX_CAP][cluster->id];
		hx_driv_cpu->reasons |= CPUFREQ_REASON_SMART_FMAX_CAP;
	}
	if (freq > fmax_cap[HIGH_PERF_CAP][cluster->id]) {
		freq = fmax_cap[HIGH_PERF_CAP][cluster->id];
		hx_driv_cpu->reasons |= CPUFREQ_REASON_HIGH_PERF_CAP;
	}
	if (freq > fmax_cap[PARTIAL_HALT_CAP][cluster->id]) {
		freq = fmax_cap[PARTIAL_HALT_CAP][cluster->id];
		hx_driv_cpu->reasons |= CPUFREQ_REASON_PARTIAL_HALT_CAP;
	}
	if (freq > fmax_cap[FREQ_REL_CAP][cluster->id]) {
		freq = fmax_cap[FREQ_REL_CAP][cluster->id];
		hx_driv_cpu->reasons |= CPUFREQ_REASON_FREQ_REL_CAP;
	}

	if (hx_policy->cached_raw_freq && freq == hx_policy->cached_raw_freq &&
	    !hx_policy->need_freq_update) {
		final_freq = 0;
		goto out;
	}

	hx_policy->need_freq_update = false;

	/* Resolves using CPUFREQ_RELATION_LE (skips CPUFREQ_INEFFICIENT_FREQ) */
	final_freq = cpufreq_driver_resolve_freq(policy, freq);

	/*
	 * Frequency step hysteresis: snap down to the lower OPP if raw freq
	 * barely crossed above it, but never snap onto an inefficient OPP.
	 */
	if (t->freq_step_hysteresis && policy->freq_table) {
		int idx = cpufreq_frequency_table_target(policy, freq,
							 CPUFREQ_RELATION_H);

		if (idx >= 0 &&
		    !(policy->freq_table[idx].flags & CPUFREQ_INEFFICIENT_FREQ)) {
			unsigned int h_freq = clamp(policy->freq_table[idx].frequency,
						    policy->min, policy->max);

			if (final_freq > h_freq && freq >= h_freq &&
			    mult_frac(100, freq - h_freq, final_freq - h_freq) <
			    t->freq_step_hysteresis) {
				final_freq = h_freq;
				need_resolve = true;
				hx_policy->stats.hyst_snap++;
			}
		}
	}

	/*
	 * Controlled pump-down above em_knee_freq: smooths brief frame valleys
	 * while letting light/idle loads drop directly to policy->min below the
	 * knee and disabling damping under thermal pressure.
	 */
	if (t->pump_down_step && t->pump_down_step < 100 && !thermal_relaxed &&
	    hx_policy->next_freq && final_freq < hx_policy->next_freq) {
		unsigned int knee = hx_policy->em_knee_freq ?
				    hx_policy->em_knee_freq : policy->min;

		if (hx_policy->next_freq > knee) {
			unsigned int min_allowed = hx_policy->next_freq -
				mult_frac(hx_policy->next_freq,
					  t->pump_down_step, 100);
			unsigned int target = clamp(max(final_freq, min_allowed),
						    policy->min, policy->max);

			if (target > final_freq && target < hx_policy->next_freq) {
				unsigned int pumped_freq =
					cpufreq_driver_resolve_freq(policy, target);

				if (pumped_freq < hx_policy->next_freq &&
				    pumped_freq > final_freq) {
					final_freq = pumped_freq;
					pumped_down = true;
					need_resolve = false;
					hx_policy->stats.pump_down++;
				} else {
					need_resolve = true;
				}
			}
		}
	}

	/*
	 * Keep policy->cached_resolved_idx strictly synchronized with
	 * final_freq before qcom_cpufreq_hw_fast_switch() consumes it.
	 */
	if (need_resolve)
		final_freq = cpufreq_driver_resolve_freq(policy, final_freq);

	if (!hxgov_update_next_freq(hx_policy, time, final_freq,
				    pumped_down ? 0 : freq,
				    fast_ramp, thermal_relaxed)) {
		final_freq = 0;
		goto out;
	}

out:
	trace_waltgov_next_freq(policy->cpu, util, max, raw_freq, freq,
				policy->min, policy->max,
				hx_policy->cached_raw_freq,
				hx_policy->need_freq_update,
				hx_policy->thermal_isolated,
				hx_driv_cpu->cpu, hx_driv_cpu->reasons);

	return final_freq;
}

static unsigned long hxgov_get_util(struct hxgov_cpu *hx_cpu)
{
	struct rq *rq = cpu_rq(hx_cpu->cpu);
	unsigned long max = arch_scale_cpu_capacity(hx_cpu->cpu);
	unsigned long util, clamped;

	hx_cpu->max = max;
	hx_cpu->reasons = 0;
	util = cpu_util_freq_walt(hx_cpu->cpu, &hx_cpu->walt_load, &hx_cpu->reasons);
	clamped = uclamp_rq_util_with(rq, util, NULL);
	WRITE_ONCE(hx_cpu->uclamp_boosted, clamped > util);
	return clamped;
}

static inline void hx_max_and_reason(unsigned long *cur_util,
				     unsigned long boost_util,
				     struct hxgov_cpu *hx_cpu,
				     unsigned int reason)
{
	if (boost_util && boost_util >= *cur_util) {
		*cur_util = boost_util;
		hx_cpu->reasons = reason;
		hx_cpu->hx_policy->driving_cpu = hx_cpu->cpu;
	}
}

static void hxgov_walt_adjust(struct hxgov_cpu *hx_cpu, unsigned long cpu_util,
			      unsigned long nl, unsigned long *util,
			      unsigned long *max, bool *fast_ramp,
			      bool thermal_relaxed)
{
	struct hxgov_policy *hx_policy = hx_cpu->hx_policy;
	bool is_migration = hx_cpu->flags & WALT_CPUFREQ_IC_MIGRATION;
	bool is_rtg_boost = hx_cpu->walt_load.rtgb_active;
	bool is_hiload;
	bool employ_ed_boost = hx_cpu->walt_load.ed_active && sysctl_ed_boost_pct;
	unsigned long pl = hx_cpu->walt_load.pl;

	if (is_rtg_boost && (!cpumask_test_cpu(hx_cpu->cpu, cpu_partial_halt_mask) ||
			     !is_state1())) {
		hx_max_and_reason(util, hx_policy->rtg_boost_util, hx_cpu,
				  CPUFREQ_REASON_RTG_BOOST);
		*fast_ramp = true;
	}

	is_hiload = (cpu_util >= mult_frac(hx_policy->avg_cap,
					   hx_policy->tunables->hispeed_load,
					   100));

	if (cpumask_test_cpu(hx_cpu->cpu, cpu_partial_halt_mask) &&
	    is_state1())
		is_hiload = false;

	if (is_hiload && !is_migration)
		hx_max_and_reason(util, hx_policy->hispeed_util, hx_cpu,
				  CPUFREQ_REASON_HISPEED);

	if (is_hiload && nl >= mult_frac(cpu_util, NL_RATIO, 100))
		hx_max_and_reason(util, *max, hx_cpu, CPUFREQ_REASON_NWD);

	if (hx_policy->tunables->pl) {
		if (sysctl_sched_conservative_pl)
			pl = mult_frac(pl, TARGET_LOAD, 100);
		if (pl > *util) {
			if (hx_policy->tunables->profile == HX_PROFILE_BALANCED ||
			    thermal_relaxed)
				pl = (*util + pl) >> 1;
			hx_max_and_reason(util, pl, hx_cpu, CPUFREQ_REASON_PL);
		}
	}

	if (employ_ed_boost) {
		hx_cpu->reasons |= CPUFREQ_REASON_EARLY_DET;
		*fast_ramp = true;
	}
}

static inline unsigned long hx_target_util(struct hxgov_policy *hx_policy,
					   unsigned int freq)
{
	unsigned long util = hx_freq_to_util(hx_policy, freq);

	return mult_frac(util, TARGET_LOAD, 100);
}

static unsigned int hxgov_next_freq_shared(struct hxgov_cpu *hx_cpu, u64 time)
{
	struct hxgov_policy *hx_policy = hx_cpu->hx_policy;
	struct cpufreq_policy *policy = hx_policy->policy;
	unsigned long util = 0, max = 1;
	unsigned long thermal_pressure = arch_scale_thermal_pressure(policy->cpu);
	bool thermal_relaxed = hx_policy->max &&
			       thermal_pressure >= (hx_policy->max >> 3);
	bool fast_ramp = false;
	unsigned int j;
	int boost = hx_policy->tunables->boost;

	if (thermal_relaxed)
		hx_policy->stats.thermal_relax++;

	for_each_cpu(j, policy->cpus) {
		struct hxgov_cpu *j_hx_cpu = &per_cpu(hxgov_cpu, j);
		unsigned long j_util = j_hx_cpu->util;
		unsigned long j_nl = j_hx_cpu->walt_load.nl;
		unsigned long j_max = j_hx_cpu->max;

		if (READ_ONCE(j_hx_cpu->uclamp_boosted))
			fast_ramp = true;

		if (boost) {
			j_util = mult_frac(j_util, boost + 100, 100);
			j_nl = mult_frac(j_nl, boost + 100, 100);
		}

		if (j_util * max >= j_max * util) {
			util = j_util;
			max = j_max;
			hx_policy->driving_cpu = j;
		}

		hxgov_walt_adjust(j_hx_cpu, j_util, j_nl, &util, &max,
				  &fast_ramp, thermal_relaxed);
	}

	return hx_get_next_freq(hx_policy, util, max, time, fast_ramp,
				thermal_relaxed);
}

static void hxgov_update_freq(struct waltgov_callback *cb, u64 time,
			      unsigned int flags)
{
	struct hxgov_cpu *hx_cpu = container_of(cb, struct hxgov_cpu, cb);
	struct hxgov_policy *hx_policy = hx_cpu->hx_policy;
	unsigned int next_f;

	if (!hx_policy->tunables->pl && (flags & WALT_CPUFREQ_PL))
		return;

	hx_cpu->util = hxgov_get_util(hx_cpu);
	hx_cpu->flags = flags;
	raw_spin_lock(&hx_policy->update_lock);

	if (hx_policy->max != hx_cpu->max) {
		hx_policy->max = hx_cpu->max;
		hx_policy->hispeed_util =
			hx_target_util(hx_policy, hx_policy->tunables->hispeed_freq);
		hx_policy->rtg_boost_util =
			hx_target_util(hx_policy, hx_policy->tunables->rtg_boost_freq);
	}

	hxgov_calc_avg_cap(hx_policy, hx_cpu->walt_load.ws,
			   hx_policy->policy->cur);

	trace_waltgov_util_update(hx_cpu->cpu, hx_cpu->util, hx_policy->avg_cap,
				  hx_cpu->max, hx_cpu->walt_load.nl,
				  hx_cpu->walt_load.pl,
				  hx_cpu->walt_load.rtgb_active, flags);

	if (hxgov_should_update_freq(hx_policy, time) &&
	    !(flags & WALT_CPUFREQ_CONTINUE)) {
		next_f = hxgov_next_freq_shared(hx_cpu, time);

		if (!next_f)
			goto out;

		if (hx_policy->policy->fast_switch_enabled)
			hxgov_fast_switch(hx_policy, time, next_f);
		else
			hxgov_deferred_update(hx_policy);
	}

out:
	raw_spin_unlock(&hx_policy->update_lock);
}

static void hxgov_work(struct kthread_work *work)
{
	struct hxgov_policy *hx_policy = container_of(work, struct hxgov_policy, work);
	unsigned int freq;
	unsigned long flags;

	raw_spin_lock_irqsave(&hx_policy->update_lock, flags);
	freq = hx_policy->next_freq;
	hxgov_track_cycles(hx_policy, hx_policy->policy->cur,
			   walt_sched_clock());
	raw_spin_unlock_irqrestore(&hx_policy->update_lock, flags);

	mutex_lock(&hx_policy->work_lock);
	__cpufreq_driver_target(hx_policy->policy, freq, CPUFREQ_RELATION_L);
	mutex_unlock(&hx_policy->work_lock);
}

static void hxgov_irq_work(struct irq_work *irq_work)
{
	struct hxgov_policy *hx_policy = container_of(irq_work, struct hxgov_policy, irq_work);

	kthread_queue_work(&hx_policy->worker, &hx_policy->work);
}

/************************** sysfs interface ************************/

static inline struct hxgov_tunables *to_hxgov_tunables(struct gov_attr_set *attr_set)
{
	return container_of(attr_set, struct hxgov_tunables, attr_set);
}

static void hxgov_invalidate_policies(struct gov_attr_set *attr_set)
{
	struct hxgov_policy *hx_policy;
	unsigned long flags;

	list_for_each_entry(hx_policy, &attr_set->policy_list, tunables_hook) {
		raw_spin_lock_irqsave(&hx_policy->update_lock, flags);
		hx_policy->cached_raw_freq = 0;
		hx_policy->need_freq_update = true;
		raw_spin_unlock_irqrestore(&hx_policy->update_lock, flags);
	}
}

#define HXGOV_ATTR_UINT_RANGE(_name, _min, _max) \
static ssize_t _name##_show(struct gov_attr_set *attr_set, char *buf) \
{ \
	return scnprintf(buf, PAGE_SIZE, "%u\n", \
			 to_hxgov_tunables(attr_set)->_name); \
} \
static ssize_t _name##_store(struct gov_attr_set *attr_set, \
			     const char *buf, size_t count) \
{ \
	unsigned int val; \
	if (kstrtouint(buf, 10, &val) || val < (_min) || val > (_max)) \
		return -EINVAL; \
	to_hxgov_tunables(attr_set)->_name = val; \
	hxgov_invalidate_policies(attr_set); \
	return count; \
} \
static struct governor_attr _name = __ATTR_RW(_name)

HXGOV_ATTR_UINT_RANGE(hispeed_load, 1, 100);
HXGOV_ATTR_UINT_RANGE(target_load1, 1, 100);
HXGOV_ATTR_UINT_RANGE(target_load2, 1, 100);
HXGOV_ATTR_UINT_RANGE(bit_shift1, 2, 10);
HXGOV_ATTR_UINT_RANGE(bit_shift1_2, 2, 10);
HXGOV_ATTR_UINT_RANGE(bit_shift2, 3, 10);
HXGOV_ATTR_UINT_RANGE(freq_step_hysteresis, 0, 50);
HXGOV_ATTR_UINT_RANGE(pump_down_step, 0, 100);
HXGOV_ATTR_UINT_RANGE(adaptive_low_freq, 0, UINT_MAX);
HXGOV_ATTR_UINT_RANGE(adaptive_high_freq, 0, UINT_MAX);

static ssize_t up_rate_limit_us_show(struct gov_attr_set *attr_set, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 to_hxgov_tunables(attr_set)->up_rate_limit_us);
}

static ssize_t up_rate_limit_us_store(struct gov_attr_set *attr_set,
				      const char *buf, size_t count)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);
	struct hxgov_policy *hx_policy;
	unsigned int rate_limit_us;
	unsigned long flags;

	if (kstrtouint(buf, 10, &rate_limit_us))
		return -EINVAL;

	tunables->up_rate_limit_us = rate_limit_us;

	list_for_each_entry(hx_policy, &attr_set->policy_list, tunables_hook) {
		raw_spin_lock_irqsave(&hx_policy->update_lock, flags);
		hx_policy->up_rate_delay_ns = (s64)rate_limit_us * NSEC_PER_USEC;
		hxgov_update_min_rate_locked(hx_policy);
		raw_spin_unlock_irqrestore(&hx_policy->update_lock, flags);
	}

	return count;
}

static ssize_t down_rate_limit_us_show(struct gov_attr_set *attr_set, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 to_hxgov_tunables(attr_set)->down_rate_limit_us);
}

static ssize_t down_rate_limit_us_store(struct gov_attr_set *attr_set,
					const char *buf, size_t count)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);
	struct hxgov_policy *hx_policy;
	unsigned int rate_limit_us;
	unsigned long flags;

	if (kstrtouint(buf, 10, &rate_limit_us))
		return -EINVAL;

	tunables->down_rate_limit_us = rate_limit_us;

	list_for_each_entry(hx_policy, &attr_set->policy_list, tunables_hook) {
		raw_spin_lock_irqsave(&hx_policy->update_lock, flags);
		hx_policy->down_rate_delay_ns = (s64)rate_limit_us * NSEC_PER_USEC;
		hxgov_update_min_rate_locked(hx_policy);
		raw_spin_unlock_irqrestore(&hx_policy->update_lock, flags);
	}

	return count;
}

static ssize_t hispeed_freq_show(struct gov_attr_set *attr_set, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 to_hxgov_tunables(attr_set)->hispeed_freq);
}

static ssize_t hispeed_freq_store(struct gov_attr_set *attr_set,
				  const char *buf, size_t count)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);
	struct hxgov_policy *hx_policy;
	unsigned int val;
	unsigned long flags;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	tunables->hispeed_freq = val;
	list_for_each_entry(hx_policy, &attr_set->policy_list, tunables_hook) {
		raw_spin_lock_irqsave(&hx_policy->update_lock, flags);
		if (hx_policy->max)
			hx_policy->hispeed_util = hx_target_util(hx_policy, val);
		raw_spin_unlock_irqrestore(&hx_policy->update_lock, flags);
	}

	return count;
}

static ssize_t rtg_boost_freq_show(struct gov_attr_set *attr_set, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 to_hxgov_tunables(attr_set)->rtg_boost_freq);
}

static ssize_t rtg_boost_freq_store(struct gov_attr_set *attr_set,
				    const char *buf, size_t count)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);
	struct hxgov_policy *hx_policy;
	unsigned int val;
	unsigned long flags;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	tunables->rtg_boost_freq = val;
	list_for_each_entry(hx_policy, &attr_set->policy_list, tunables_hook) {
		raw_spin_lock_irqsave(&hx_policy->update_lock, flags);
		if (hx_policy->max)
			hx_policy->rtg_boost_util = hx_target_util(hx_policy, val);
		raw_spin_unlock_irqrestore(&hx_policy->update_lock, flags);
	}

	return count;
}

static ssize_t pl_show(struct gov_attr_set *attr_set, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 to_hxgov_tunables(attr_set)->pl);
}

static ssize_t pl_store(struct gov_attr_set *attr_set, const char *buf,
			size_t count)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);

	if (kstrtobool(buf, &tunables->pl))
		return -EINVAL;

	return count;
}

static ssize_t boost_show(struct gov_attr_set *attr_set, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 to_hxgov_tunables(attr_set)->boost);
}

static ssize_t boost_store(struct gov_attr_set *attr_set, const char *buf,
			   size_t count)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);
	struct hxgov_policy *hx_policy;
	int val;

	if (kstrtoint(buf, 10, &val) || val < -100 || val > 1000)
		return -EINVAL;

	tunables->boost = val;
	list_for_each_entry(hx_policy, &attr_set->policy_list, tunables_hook) {
		struct rq *rq = cpu_rq(hx_policy->policy->cpu);
		unsigned long flags;

		raw_spin_lock_irqsave(&rq->__lock, flags);
		waltgov_run_callback(rq, WALT_CPUFREQ_BOOST_UPDATE);
		raw_spin_unlock_irqrestore(&rq->__lock, flags);
	}

	return count;
}

static ssize_t profile_show(struct gov_attr_set *attr_set, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 to_hxgov_tunables(attr_set)->profile);
}

static ssize_t profile_store(struct gov_attr_set *attr_set,
			     const char *buf, size_t count)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);
	struct hxgov_policy *hx_policy;
	unsigned int val;
	unsigned long flags;

	if (kstrtouint(buf, 10, &val) || val >= HX_PROFILE_MAX)
		return -EINVAL;

	list_for_each_entry(hx_policy, &attr_set->policy_list, tunables_hook) {
		raw_spin_lock_irqsave(&hx_policy->update_lock, flags);
		hx_apply_profile_tunables(tunables, val, hx_policy->cluster);
		hx_policy->up_rate_delay_ns =
			(s64)tunables->up_rate_limit_us * NSEC_PER_USEC;
		hx_policy->down_rate_delay_ns =
			(s64)tunables->down_rate_limit_us * NSEC_PER_USEC;
		hxgov_update_min_rate_locked(hx_policy);
		if (hx_policy->max)
			hx_policy->hispeed_util =
				hx_target_util(hx_policy, tunables->hispeed_freq);
		hx_policy->cached_raw_freq = 0;
		hx_policy->need_freq_update = true;
		raw_spin_unlock_irqrestore(&hx_policy->update_lock, flags);
	}

	return count;
}

static ssize_t stats_show(struct gov_attr_set *attr_set, char *buf)
{
	struct hxgov_policy *hx_policy;
	struct hxgov_stats s = { 0 };
	unsigned int knee_freq = 0;
	unsigned long flags;

	list_for_each_entry(hx_policy, &attr_set->policy_list, tunables_hook) {
		raw_spin_lock_irqsave(&hx_policy->update_lock, flags);
		s.zone1		+= hx_policy->stats.zone1;
		s.zone2		+= hx_policy->stats.zone2;
		s.zone3		+= hx_policy->stats.zone3;
		s.em_knee	+= hx_policy->stats.em_knee;
		s.hyst_snap	+= hx_policy->stats.hyst_snap;
		s.pump_down	+= hx_policy->stats.pump_down;
		s.fast_ramp	+= hx_policy->stats.fast_ramp;
		s.thermal_relax	+= hx_policy->stats.thermal_relax;
		s.osc_damp	+= hx_policy->stats.osc_damp;
		s.idle_exit	+= hx_policy->stats.idle_exit;
		knee_freq	 = hx_policy->em_knee_freq;
		raw_spin_unlock_irqrestore(&hx_policy->update_lock, flags);
	}

	return scnprintf(buf, PAGE_SIZE,
			 "zone1: %llu\nzone2: %llu\nzone3: %llu\n"
			 "em_knee: %llu (%u kHz)\nhyst_snap: %llu\n"
			 "pump_down: %llu\nfast_ramp: %llu\n"
			 "thermal_relax: %llu\nosc_damp: %llu\n"
			 "idle_exit: %llu\n",
			 s.zone1, s.zone2, s.zone3,
			 s.em_knee, knee_freq, s.hyst_snap,
			 s.pump_down, s.fast_ramp,
			 s.thermal_relax, s.osc_damp,
			 s.idle_exit);
}

static struct governor_attr up_rate_limit_us = __ATTR_RW(up_rate_limit_us);
static struct governor_attr down_rate_limit_us = __ATTR_RW(down_rate_limit_us);
static struct governor_attr hispeed_freq = __ATTR_RW(hispeed_freq);
static struct governor_attr rtg_boost_freq = __ATTR_RW(rtg_boost_freq);
static struct governor_attr pl = __ATTR_RW(pl);
static struct governor_attr boost = __ATTR_RW(boost);
static struct governor_attr profile = __ATTR_RW(profile);
static struct governor_attr stats = __ATTR_RO(stats);

static struct attribute *hxgov_attrs[] = {
	&profile.attr,
	&up_rate_limit_us.attr,
	&down_rate_limit_us.attr,
	&hispeed_load.attr,
	&hispeed_freq.attr,
	&rtg_boost_freq.attr,
	&pl.attr,
	&boost.attr,
	&adaptive_low_freq.attr,
	&adaptive_high_freq.attr,
	&target_load1.attr,
	&target_load2.attr,
	&bit_shift1.attr,
	&bit_shift1_2.attr,
	&bit_shift2.attr,
	&freq_step_hysteresis.attr,
	&pump_down_step.attr,
	&stats.attr,
	NULL
};
ATTRIBUTE_GROUPS(hxgov);

static struct kobj_type hxgov_tunables_ktype = {
	.default_groups = hxgov_groups,
	.sysfs_ops	= &governor_sysfs_ops,
};

/********************** cpufreq governor interface *********************/

static struct cpufreq_governor helix_gov;

static struct hxgov_policy *hxgov_policy_alloc(struct cpufreq_policy *policy)
{
	struct hxgov_policy *hx_policy;

	hx_policy = kzalloc(sizeof(*hx_policy), GFP_KERNEL);
	if (!hx_policy)
		return NULL;

	hx_policy->policy = policy;
	hx_policy->cluster = hx_get_cluster(policy->cpu);
	raw_spin_lock_init(&hx_policy->update_lock);
	return hx_policy;
}

static void hxgov_policy_free(struct hxgov_policy *hx_policy)
{
	kfree(hx_policy);
}

static int hxgov_kthread_create(struct hxgov_policy *hx_policy)
{
	struct task_struct *thread;
	struct sched_param param = { .sched_priority = MAX_RT_PRIO / 2 };
	struct cpufreq_policy *policy = hx_policy->policy;
	int ret;

	if (policy->fast_switch_enabled)
		return 0;

	kthread_init_work(&hx_policy->work, hxgov_work);
	kthread_init_worker(&hx_policy->worker);
	thread = kthread_create(kthread_worker_fn, &hx_policy->worker,
				"hxgov:%d",
				cpumask_first(policy->related_cpus));
	if (IS_ERR(thread)) {
		pr_err("failed to create hxgov thread: %ld\n", PTR_ERR(thread));
		return PTR_ERR(thread);
	}

	ret = sched_setscheduler_nocheck(thread, SCHED_FIFO, &param);
	if (ret) {
		kthread_stop(thread);
		pr_warn("%s: failed to set SCHED_FIFO\n", __func__);
		return ret;
	}

	hx_policy->thread = thread;
	kthread_bind_mask(thread, policy->related_cpus);
	init_irq_work(&hx_policy->irq_work, hxgov_irq_work);
	mutex_init(&hx_policy->work_lock);

	wake_up_process(thread);
	return 0;
}

static void hxgov_kthread_stop(struct hxgov_policy *hx_policy)
{
	if (hx_policy->policy->fast_switch_enabled)
		return;

	kthread_flush_worker(&hx_policy->worker);
	kthread_stop(hx_policy->thread);
	mutex_destroy(&hx_policy->work_lock);
}

static void hxgov_tunables_save(struct cpufreq_policy *policy,
				struct hxgov_tunables *tunables)
{
	int cpu;
	struct hxgov_tunables *cached = per_cpu(hx_cached_tunables, policy->cpu);

	if (!cached) {
		cached = kzalloc(sizeof(*tunables), GFP_KERNEL);
		if (!cached)
			return;

		for_each_cpu(cpu, policy->related_cpus)
			per_cpu(hx_cached_tunables, cpu) = cached;
	}

	cached->profile			= tunables->profile;
	cached->pl			= tunables->pl;
	cached->hispeed_load		= tunables->hispeed_load;
	cached->rtg_boost_freq		= tunables->rtg_boost_freq;
	cached->hispeed_freq		= tunables->hispeed_freq;
	cached->up_rate_limit_us	= tunables->up_rate_limit_us;
	cached->down_rate_limit_us	= tunables->down_rate_limit_us;
	cached->boost			= tunables->boost;
	cached->adaptive_low_freq	= tunables->adaptive_low_freq;
	cached->adaptive_high_freq	= tunables->adaptive_high_freq;
	cached->target_load1		= tunables->target_load1;
	cached->target_load2		= tunables->target_load2;
	cached->bit_shift1		= tunables->bit_shift1;
	cached->bit_shift1_2		= tunables->bit_shift1_2;
	cached->bit_shift2		= tunables->bit_shift2;
	cached->freq_step_hysteresis	= tunables->freq_step_hysteresis;
	cached->pump_down_step		= tunables->pump_down_step;
}

static void hxgov_tunables_restore(struct cpufreq_policy *policy)
{
	struct hxgov_policy *hx_policy = policy->governor_data;
	struct hxgov_tunables *tunables = hx_policy->tunables;
	struct hxgov_tunables *cached = per_cpu(hx_cached_tunables, policy->cpu);

	if (!cached)
		return;

	tunables->profile		= cached->profile;
	tunables->pl			= cached->pl;
	tunables->hispeed_load		= cached->hispeed_load;
	tunables->rtg_boost_freq	= cached->rtg_boost_freq;
	tunables->hispeed_freq		= cached->hispeed_freq;
	tunables->up_rate_limit_us	= cached->up_rate_limit_us;
	tunables->down_rate_limit_us	= cached->down_rate_limit_us;
	tunables->boost			= cached->boost;
	tunables->adaptive_low_freq	= cached->adaptive_low_freq;
	tunables->adaptive_high_freq	= cached->adaptive_high_freq;
	tunables->target_load1		= cached->target_load1;
	tunables->target_load2		= cached->target_load2;
	tunables->bit_shift1		= cached->bit_shift1;
	tunables->bit_shift1_2		= cached->bit_shift1_2;
	tunables->bit_shift2		= cached->bit_shift2;
	tunables->freq_step_hysteresis	= cached->freq_step_hysteresis;
	tunables->pump_down_step	= cached->pump_down_step;
}

/*
 * SM8635 frequency steps with poor IPC-per-volt efficiency.
 * Matched on cpuinfo.max_freq so they only apply to the intended clusters.
 */
static const unsigned int hxgov_bad_freqs_gold[] = {
	940800, 1056000, 1190400, 1824000, 1920000, 2073600,
};

static const unsigned int hxgov_bad_freqs_prime[] = {
	960000, 1094400,
};

struct hxgov_bad_freq_list {
	unsigned int cpuinfo_max_freq;
	const unsigned int *freqs;
	unsigned int nr_freqs;
	bool announced;
};

static struct hxgov_bad_freq_list hxgov_bad_freq_lists[] = {
	{
		.cpuinfo_max_freq = 2803200,
		.freqs = hxgov_bad_freqs_gold,
		.nr_freqs = ARRAY_SIZE(hxgov_bad_freqs_gold),
	},
	{
		.cpuinfo_max_freq = 3014400,
		.freqs = hxgov_bad_freqs_prime,
		.nr_freqs = ARRAY_SIZE(hxgov_bad_freqs_prime),
	},
};

static void hxgov_skip_bad_freqs(struct cpufreq_policy *policy)
{
	struct hxgov_bad_freq_list *bl = NULL;
	struct cpufreq_frequency_table *pos;
	unsigned int i, nr_marked = 0;

	if (!policy->freq_table)
		return;

	for (i = 0; i < ARRAY_SIZE(hxgov_bad_freq_lists); i++) {
		if (hxgov_bad_freq_lists[i].cpuinfo_max_freq ==
		    policy->cpuinfo.max_freq) {
			bl = &hxgov_bad_freq_lists[i];
			break;
		}
	}
	if (!bl)
		return;

	cpufreq_for_each_entry(pos, policy->freq_table)
		pos->flags &= ~CPUFREQ_INEFFICIENT_FREQ;
	policy->efficiencies_available = false;

	for (i = 0; i < bl->nr_freqs; i++) {
		unsigned int freq = bl->freqs[i];

		if (freq <= policy->cpuinfo.min_freq ||
		    freq >= policy->cpuinfo.max_freq)
			continue;

		if (cpufreq_table_set_inefficient(policy, freq))
			continue;

		nr_marked++;
		pr_debug("cpu%u: %u kHz marked inefficient\n",
			 policy->cpu, freq);
	}

	if (nr_marked && !bl->announced) {
		bl->announced = true;
		pr_info("policy%u: skipping %u low-IPC frequency step(s)\n",
			policy->cpu, nr_marked);
	}
}

static int hxgov_init(struct cpufreq_policy *policy)
{
	struct hxgov_policy *hx_policy;
	struct hxgov_tunables *tunables;
	int ret = 0;

	if (policy->governor_data)
		return -EBUSY;

	cpufreq_enable_fast_switch(policy);

	if (policy->fast_switch_possible && !policy->fast_switch_enabled)
		BUG_ON(1);

	hx_policy = hxgov_policy_alloc(policy);
	if (!hx_policy) {
		ret = -ENOMEM;
		goto disable_fast_switch;
	}

	ret = hxgov_kthread_create(hx_policy);
	if (ret)
		goto free_hx_policy;

	tunables = kzalloc(sizeof(*tunables), GFP_KERNEL);
	if (!tunables) {
		ret = -ENOMEM;
		goto stop_kthread;
	}

	gov_attr_set_init(&tunables->attr_set, &hx_policy->tunables_hook);
	hx_apply_profile_tunables(tunables, HX_PROFILE_BALANCED,
				  hx_policy->cluster);

	if (hx_policy->cluster == HX_CLUSTER_LITTLE)
		tunables->rtg_boost_freq = DEFAULT_SILVER_RTG_BOOST_FREQ;
	else if (hx_policy->cluster == HX_CLUSTER_PRIME)
		tunables->rtg_boost_freq = DEFAULT_PRIME_RTG_BOOST_FREQ;
	else
		tunables->rtg_boost_freq = DEFAULT_GOLD_RTG_BOOST_FREQ;

	policy->governor_data = hx_policy;
	hx_policy->tunables = tunables;
	hxgov_tunables_restore(policy);

	ret = kobject_init_and_add(&tunables->attr_set.kobj,
				   &hxgov_tunables_ktype,
				   get_governor_parent_kobj(policy), "%s",
				   helix_gov.name);
	if (ret)
		goto fail;

	return 0;

fail:
	kobject_put(&tunables->attr_set.kobj);
	policy->governor_data = NULL;
	kfree(tunables);
stop_kthread:
	hxgov_kthread_stop(hx_policy);
free_hx_policy:
	hxgov_policy_free(hx_policy);
disable_fast_switch:
	cpufreq_disable_fast_switch(policy);

	pr_err("initialization failed (error %d)\n", ret);
	return ret;
}

static void hxgov_exit(struct cpufreq_policy *policy)
{
	struct hxgov_policy *hx_policy = policy->governor_data;
	struct hxgov_tunables *tunables = hx_policy->tunables;
	unsigned int count;

	count = gov_attr_set_put(&tunables->attr_set, &hx_policy->tunables_hook);
	policy->governor_data = NULL;
	if (!count) {
		hxgov_tunables_save(policy, tunables);
		kfree(tunables);
	}

	hxgov_kthread_stop(hx_policy);
	hxgov_policy_free(hx_policy);
	cpufreq_disable_fast_switch(policy);
}

static int hxgov_start(struct cpufreq_policy *policy)
{
	struct hxgov_policy *hx_policy = policy->governor_data;
	unsigned int cpu;

	hxgov_skip_bad_freqs(policy);
	hx_policy->em_knee_freq = hxgov_em_knee_freq(policy);

	hx_policy->up_rate_delay_ns =
		(s64)hx_policy->tunables->up_rate_limit_us * NSEC_PER_USEC;
	hx_policy->down_rate_delay_ns =
		(s64)hx_policy->tunables->down_rate_limit_us * NSEC_PER_USEC;
	hxgov_update_min_rate_locked(hx_policy);

	hx_policy->last_freq_update_time = 0;
	hx_policy->next_freq		 = 0;
	hx_policy->last_freq2		 = 0;
	hx_policy->oscillation_score	 = 0;
	hx_policy->driving_cpu		 = policy->cpu;
	hx_policy->limits_changed	 = false;
	hx_policy->need_freq_update	 = false;
	hx_policy->cached_raw_freq	 = 0;
	memset(&hx_policy->stats, 0, sizeof(hx_policy->stats));

	for_each_cpu(cpu, policy->cpus) {
		struct hxgov_cpu *hx_cpu = &per_cpu(hxgov_cpu, cpu);

		memset(hx_cpu, 0, sizeof(*hx_cpu));
		hx_cpu->cpu	  = cpu;
		hx_cpu->hx_policy = hx_policy;
	}

	for_each_cpu(cpu, policy->cpus) {
		struct hxgov_cpu *hx_cpu = &per_cpu(hxgov_cpu, cpu);

		waltgov_add_callback(cpu, &hx_cpu->cb, hxgov_update_freq);
	}

	return 0;
}

static void hxgov_stop(struct cpufreq_policy *policy)
{
	struct hxgov_policy *hx_policy = policy->governor_data;
	unsigned int cpu;

	for_each_cpu(cpu, policy->cpus)
		waltgov_remove_callback(cpu);

	synchronize_rcu();

	if (!policy->fast_switch_enabled) {
		irq_work_sync(&hx_policy->irq_work);
		kthread_cancel_work_sync(&hx_policy->work);
	}
}

static void hxgov_limits(struct cpufreq_policy *policy)
{
	struct hxgov_policy *hx_policy = policy->governor_data;
	unsigned long flags;
	u64 now;
	unsigned int freq, final_freq;

	if (!policy->fast_switch_enabled) {
		mutex_lock(&hx_policy->work_lock);
		raw_spin_lock_irqsave(&hx_policy->update_lock, flags);
		hxgov_track_cycles(hx_policy, hx_policy->policy->cur,
				   walt_sched_clock());
		raw_spin_unlock_irqrestore(&hx_policy->update_lock, flags);
		cpufreq_policy_apply_limits(policy);
		mutex_unlock(&hx_policy->work_lock);
	} else {
		raw_spin_lock_irqsave(&hx_policy->update_lock, flags);
		if (!hx_policy->thermal_isolated) {
			freq = policy->cur;
			now = walt_sched_clock();
			final_freq = cpufreq_driver_resolve_freq(policy, freq);
			if (hx_policy->next_freq != final_freq) {
				__hxgov_update_next_freq(hx_policy, now,
							 final_freq, final_freq);
				hxgov_fast_switch(hx_policy, now, final_freq);
			}
		}
		raw_spin_unlock_irqrestore(&hx_policy->update_lock, flags);
	}

	hx_policy->limits_changed = true;
}

static struct cpufreq_governor helix_gov = {
	.name		= "helix",
	.init		= hxgov_init,
	.exit		= hxgov_exit,
	.start		= hxgov_start,
	.stop		= hxgov_stop,
	.limits		= hxgov_limits,
	.owner		= THIS_MODULE,
};

int helixgov_register(void)
{
	return cpufreq_register_governor(&helix_gov);
}
