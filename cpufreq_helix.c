// SPDX-License-Identifier: GPL-2.0-only
/*
 * Helix CPUFreq Governor (WALT-based, Linux 6.1)
 *
 * Built on Qualcomm's cpufreq_walt governor with Helix extensions:
 * - 3-zone load scaling (target_load1/2, bit_shift1/2) with RT-util guard
 * - 3-cluster runtime profiles (Balanced, Performance, Battery, Gaming)
 * - Oscillation damping on rapid frequency bounce
 * - Energy Model (EM) knee floor and freq_step_hysteresis
 * - Full WALT RTG boost, hispeed, PL, adaptive_low/high_freq, fmax_cap,
 *   thermal isolation, and WALT tracepoints
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/energy_model.h>
#include <linux/kthread.h>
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
#define HX_OSC_THRESHOLD		4
#define HX_OSC_MAX_SCORE		10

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
	unsigned int bit_shift2;
	unsigned int target_load1;
	unsigned int target_load2;
	unsigned int freq_step_hysteresis;
	unsigned int hispeed_load;
	bool pl;
};

static const struct hxgov_profile_data hx_profiles[HX_PROFILE_MAX][HX_CLUSTER_MAX] = {
	[HX_PROFILE_BALANCED] = {
		[HX_CLUSTER_LITTLE] = { 1000,  5000,  9,  9, 32, 73, 15, 90, true },
		[HX_CLUSTER_BIG]    = { 1000,  5000, 10,  6, 24, 71, 15, 90, true },
		[HX_CLUSTER_PRIME]  = { 1000,  4000, 10,  5, 20, 68, 20, 90, true },
	},
	[HX_PROFILE_PERFORMANCE] = {
		[HX_CLUSTER_LITTLE] = {  500,  8000,  8, 10, 28, 80,  5, 80, true },
		[HX_CLUSTER_BIG]    = {  250,  8000,  9,  8, 20, 78,  5, 80, true },
		[HX_CLUSTER_PRIME]  = {  250,  8000,  9,  7, 18, 75,  5, 80, true },
	},
	[HX_PROFILE_BATTERY] = {
		[HX_CLUSTER_LITTLE] = { 1500,  3000, 10,  7, 40, 65, 20, 95, false },
		[HX_CLUSTER_BIG]    = { 1500,  3000, 10,  5, 35, 62, 25, 95, false },
		[HX_CLUSTER_PRIME]  = { 2000,  2500, 10,  4, 32, 60, 25, 95, false },
	},
	[HX_PROFILE_GAMING] = {
		[HX_CLUSTER_LITTLE] = {  250, 10000,  7, 10, 25, 85,  5, 75, true },
		[HX_CLUSTER_BIG]    = {  100, 12000,  8,  9, 18, 82,  5, 75, true },
		[HX_CLUSTER_PRIME]  = {  100, 12000,  8,  8, 15, 80,  5, 75, true },
	},
};

struct hxgov_tunables {
	struct gov_attr_set	attr_set;
	unsigned int		profile;
	unsigned int		up_rate_limit_us;
	unsigned int		down_rate_limit_us;
	unsigned int		bit_shift1;
	unsigned int		bit_shift2;
	unsigned int		target_load1;
	unsigned int		target_load2;
	unsigned int		freq_step_hysteresis;
	unsigned int		hispeed_load;
	unsigned int		hispeed_freq;
	unsigned int		rtg_boost_freq;
	unsigned int		adaptive_low_freq;
	unsigned int		adaptive_high_freq;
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
	unsigned int		em_knee_freq;
	unsigned int		driving_cpu;
	u8			oscillation_score;

	/* Slow-path kthread fields */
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
};

extern bool waltgov_disabled;

static DEFINE_PER_CPU(struct hxgov_cpu, hxgov_cpu);
static DEFINE_PER_CPU(struct hxgov_tunables *, hxgov_cached_tunables);
static DEFINE_MUTEX(hxgov_min_rate_lock);

static inline enum hx_cluster hx_get_cluster(struct cpufreq_policy *policy)
{
	if (is_min_possible_cluster_cpu(policy->cpu))
		return HX_CLUSTER_LITTLE;
	if (is_max_possible_cluster_cpu(policy->cpu))
		return HX_CLUSTER_PRIME;
	return HX_CLUSTER_BIG;
}

static unsigned int hxgov_em_knee_freq(struct hxgov_policy *hx_policy)
{
	struct em_perf_domain *em;
	unsigned long best_cost = ULONG_MAX;
	unsigned int knee_freq = 0;
	int cpu, i;

	cpu = cpumask_first(hx_policy->policy->cpus);
	em = em_cpu_get(cpu);
	if (!em)
		return 0;

	for (i = 0; i < em->nr_perf_states; i++) {
		if (em->table[i].cost && em->table[i].cost < best_cost) {
			best_cost = em->table[i].cost;
			knee_freq = em->table[i].frequency;
		}
	}

	return knee_freq;
}

static void hxgov_update_min_rate_limit_ns(struct hxgov_policy *hx_policy)
{
	mutex_lock(&hxgov_min_rate_lock);
	hx_policy->min_rate_limit_ns = min(hx_policy->up_rate_delay_ns,
					   hx_policy->down_rate_delay_ns);
	mutex_unlock(&hxgov_min_rate_lock);
}

static void hxgov_apply_profile(struct hxgov_tunables *tunables,
				struct cpufreq_policy *policy,
				unsigned int profile)
{
	enum hx_cluster cluster = hx_get_cluster(policy);
	const struct hxgov_profile_data *pd = &hx_profiles[profile][cluster];

	tunables->profile = profile;
	tunables->up_rate_limit_us = pd->up_rate_limit_us;
	tunables->down_rate_limit_us = pd->down_rate_limit_us;
	tunables->bit_shift1 = pd->bit_shift1;
	tunables->bit_shift2 = pd->bit_shift2;
	tunables->target_load1 = pd->target_load1;
	tunables->target_load2 = pd->target_load2;
	tunables->freq_step_hysteresis = pd->freq_step_hysteresis;
	tunables->hispeed_load = pd->hispeed_load;
	tunables->pl = pd->pl;
}

/************************ Governor internals ***********************/

static bool hxgov_should_update_freq(struct hxgov_policy *hx_policy, u64 time)
{
	s64 delta_ns;

	if (unlikely(hx_policy->limits_changed)) {
		hx_policy->limits_changed = false;
		hx_policy->need_freq_update = true;
		return true;
	}

	delta_ns = time - hx_policy->last_freq_update_time;
	return delta_ns >= hx_policy->min_rate_limit_ns;
}

static void hxgov_update_freq_history(struct hxgov_policy *hx_policy,
				      unsigned int old_freq,
				      unsigned int new_freq)
{
	if (new_freq == old_freq) {
		if (hx_policy->oscillation_score)
			hx_policy->oscillation_score--;
	} else {
		if (new_freq == hx_policy->last_freq2 &&
		    hx_policy->oscillation_score < HX_OSC_MAX_SCORE)
			hx_policy->oscillation_score++;
		else if (hx_policy->oscillation_score)
			hx_policy->oscillation_score--;

		hx_policy->last_freq2 = old_freq;
	}
}

static bool hxgov_up_down_rate_limit(struct hxgov_policy *hx_policy, u64 time,
				     unsigned int next_freq)
{
	s64 delta_ns = time - hx_policy->last_freq_update_time;
	s64 down_delay = hx_policy->down_rate_delay_ns;

	if (next_freq > hx_policy->next_freq &&
	    delta_ns < hx_policy->up_rate_delay_ns)
		return true;

	if (next_freq < hx_policy->next_freq) {
		if (hx_policy->oscillation_score >= HX_OSC_THRESHOLD)
			down_delay <<= 1;

		if (delta_ns < down_delay)
			return true;
	}

	return false;
}

static void __hxgov_update_next_freq(struct hxgov_policy *hx_policy,
				     u64 time, unsigned int next_freq,
				     unsigned int raw_freq)
{
	hxgov_update_freq_history(hx_policy, hx_policy->next_freq, next_freq);
	hx_policy->cached_raw_freq = raw_freq;
	hx_policy->next_freq = next_freq;
	hx_policy->last_freq_update_time = time;
}

static bool hxgov_update_next_freq(struct hxgov_policy *hx_policy, u64 time,
				   unsigned int next_freq,
				   unsigned int raw_freq)
{
	if (hx_policy->next_freq == next_freq)
		return false;

	if (hxgov_up_down_rate_limit(hx_policy, time, next_freq)) {
		hx_policy->cached_raw_freq = 0;
		return false;
	}

	__hxgov_update_next_freq(hx_policy, time, next_freq, raw_freq);
	return true;
}

static unsigned long hx_freq_to_util(struct hxgov_policy *hx_policy,
				     unsigned int freq)
{
	return mult_frac(hx_policy->max, freq,
			 hx_policy->policy->cpuinfo.max_freq);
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
	hxgov_track_cycles(hx_policy, hx_policy->policy->cur, time);
	cpufreq_driver_fast_switch(hx_policy->policy, next_freq);
}

static void hxgov_deferred_update(struct hxgov_policy *hx_policy)
{
	walt_irq_work_queue(&hx_policy->irq_work);
}

static inline unsigned long hx_map_util_freq(unsigned long util,
					     struct hxgov_policy *hx_policy,
					     unsigned long cap, int cpu)
{
	struct hxgov_tunables *tunables = hx_policy->tunables;
	unsigned long fmax = hx_policy->policy->cpuinfo.max_freq;
	unsigned long load = cap ? (100 * util) / cap : 0;

	if (load < tunables->target_load1)
		return (fmax + (fmax >> tunables->bit_shift1)) * util / cap;
	else if (load < tunables->target_load2 ||
		 cpu_util_rt(cpu_rq(cpu)) >= (cap >> 2))
		return fmax * util / cap;
	else
		return (fmax - (fmax >> tunables->bit_shift2)) * util / cap;
}

static unsigned int hx_resolve_with_hysteresis(struct hxgov_policy *hx_policy,
					       unsigned int freq)
{
	struct cpufreq_policy *policy = hx_policy->policy;
	struct hxgov_tunables *tunables = hx_policy->tunables;
	unsigned int l_freq, h_freq;
	int idx;

	l_freq = cpufreq_driver_resolve_freq(policy, freq);
	if (!tunables->freq_step_hysteresis || l_freq == policy->min)
		return l_freq;

	idx = cpufreq_frequency_table_target(policy, freq, CPUFREQ_RELATION_H);
	if (idx < 0)
		return l_freq;

	h_freq = clamp(policy->freq_table[idx].frequency, policy->min, policy->max);
	if (l_freq <= h_freq)
		return l_freq;

	if (mult_frac(100, freq - h_freq, l_freq - h_freq) <
	    tunables->freq_step_hysteresis)
		return h_freq;

	return l_freq;
}

static unsigned int hx_get_next_freq(struct hxgov_policy *hx_policy,
				     unsigned long util, unsigned long max,
				     u64 time)
{
	struct cpufreq_policy *policy = hx_policy->policy;
	struct hxgov_cpu *hx_driv_cpu = &per_cpu(hxgov_cpu, hx_policy->driving_cpu);
	struct walt_sched_cluster *cluster;
	unsigned int freq, raw_freq, final_freq;
	bool skip = false;
	bool thermal_isolated_now = cpus_halted_by_client(
			policy->related_cpus, PAUSE_THERMAL);

	if (thermal_isolated_now) {
		if (!hx_policy->thermal_isolated) {
			hx_policy->thermal_isolated = true;
			policy->cached_resolved_idx = 0;
			final_freq = policy->freq_table[0].frequency;
			__hxgov_update_next_freq(hx_policy, time, final_freq, final_freq);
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

	if (hx_policy->tunables->adaptive_high_freq && !skip) {
		if (raw_freq < hx_policy->tunables->adaptive_low_freq) {
			freq = hx_policy->tunables->adaptive_low_freq;
			hx_driv_cpu->reasons = CPUFREQ_REASON_ADAPTIVE_LOW;
		} else if (raw_freq <= hx_policy->tunables->adaptive_high_freq) {
			freq = hx_policy->tunables->adaptive_high_freq;
			hx_driv_cpu->reasons = CPUFREQ_REASON_ADAPTIVE_HIGH;
		}
	}

	/* EM knee floor for moderate-to-high loads */
	if (hx_policy->em_knee_freq &&
	    freq < hx_policy->em_knee_freq &&
	    util >= mult_frac(max, 50, 100))
		freq = hx_policy->em_knee_freq;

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

	final_freq = hx_resolve_with_hysteresis(hx_policy, freq);

	if (!hxgov_update_next_freq(hx_policy, time, final_freq, freq)) {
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
	unsigned long util;

	hx_cpu->max = max;
	hx_cpu->reasons = 0;
	util = cpu_util_freq_walt(hx_cpu->cpu, &hx_cpu->walt_load, &hx_cpu->reasons);
	return uclamp_rq_util_with(rq, util, NULL);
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
			      unsigned long *max)
{
	struct hxgov_policy *hx_policy = hx_cpu->hx_policy;
	bool is_migration = hx_cpu->flags & WALT_CPUFREQ_IC_MIGRATION;
	bool is_rtg_boost = hx_cpu->walt_load.rtgb_active;
	bool is_hiload;
	bool employ_ed_boost = hx_cpu->walt_load.ed_active && sysctl_ed_boost_pct;
	unsigned long pl = hx_cpu->walt_load.pl;

	if (is_rtg_boost && (!cpumask_test_cpu(hx_cpu->cpu, cpu_partial_halt_mask) ||
			     !is_state1()))
		hx_max_and_reason(util, hx_policy->rtg_boost_util, hx_cpu,
				  CPUFREQ_REASON_RTG_BOOST);

	is_hiload = (cpu_util >= mult_frac(hx_policy->avg_cap,
					   hx_policy->tunables->hispeed_load,
					   100));

	if (cpumask_test_cpu(hx_cpu->cpu, cpu_partial_halt_mask) && is_state1())
		is_hiload = false;

	if (is_hiload && !is_migration)
		hx_max_and_reason(util, hx_policy->hispeed_util, hx_cpu,
				  CPUFREQ_REASON_HISPEED);

	if (is_hiload && nl >= mult_frac(cpu_util, NL_RATIO, 100))
		hx_max_and_reason(util, *max, hx_cpu, CPUFREQ_REASON_NWD);

	if (hx_policy->tunables->pl) {
		if (sysctl_sched_conservative_pl)
			pl = mult_frac(pl, TARGET_LOAD, 100);
		hx_max_and_reason(util, pl, hx_cpu, CPUFREQ_REASON_PL);
	}

	if (employ_ed_boost)
		hx_cpu->reasons |= CPUFREQ_REASON_EARLY_DET;
}

static inline unsigned long hx_target_util(struct hxgov_policy *hx_policy,
					   unsigned int freq)
{
	return mult_frac(hx_freq_to_util(hx_policy, freq), TARGET_LOAD, 100);
}

static unsigned int hxgov_next_freq_shared(struct hxgov_cpu *hx_cpu, u64 time)
{
	struct hxgov_policy *hx_policy = hx_cpu->hx_policy;
	struct cpufreq_policy *policy = hx_policy->policy;
	unsigned long util = 0, max = 1;
	unsigned int j;
	int boost = hx_policy->tunables->boost;

	for_each_cpu(j, policy->cpus) {
		struct hxgov_cpu *j_hx_cpu = &per_cpu(hxgov_cpu, j);
		unsigned long j_util = j_hx_cpu->util;
		unsigned long j_nl = j_hx_cpu->walt_load.nl;
		unsigned long j_max = j_hx_cpu->max;

		if (boost) {
			j_util = mult_frac(j_util, boost + 100, 100);
			j_nl = mult_frac(j_nl, boost + 100, 100);
		}

		if (j_util * max >= j_max * util) {
			util = j_util;
			max = j_max;
			hx_policy->driving_cpu = j;
		}

		hxgov_walt_adjust(j_hx_cpu, j_util, j_nl, &util, &max);
	}

	return hx_get_next_freq(hx_policy, util, max, time);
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
		hx_policy->hispeed_util = hx_target_util(hx_policy,
					hx_policy->tunables->hispeed_freq);
		hx_policy->rtg_boost_util = hx_target_util(hx_policy,
					hx_policy->tunables->rtg_boost_freq);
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
	hxgov_track_cycles(hx_policy, hx_policy->policy->cur, walt_sched_clock());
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

static void hxgov_invalidate_cache(struct gov_attr_set *attr_set)
{
	struct hxgov_policy *hx_policy;

	list_for_each_entry(hx_policy, &attr_set->policy_list, tunables_hook) {
		hx_policy->cached_raw_freq = 0;
		hx_policy->need_freq_update = true;
	}
}

static ssize_t profile_show(struct gov_attr_set *attr_set, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", to_hxgov_tunables(attr_set)->profile);
}

static ssize_t profile_store(struct gov_attr_set *attr_set,
			     const char *buf, size_t count)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);
	struct hxgov_policy *hx_policy;
	unsigned int profile;

	if (kstrtouint(buf, 10, &profile) || profile >= HX_PROFILE_MAX)
		return -EINVAL;

	list_for_each_entry(hx_policy, &attr_set->policy_list, tunables_hook) {
		hxgov_apply_profile(tunables, hx_policy->policy, profile);
		hx_policy->up_rate_delay_ns = tunables->up_rate_limit_us * NSEC_PER_USEC;
		hx_policy->down_rate_delay_ns = tunables->down_rate_limit_us * NSEC_PER_USEC;
		hxgov_update_min_rate_limit_ns(hx_policy);
		hx_policy->cached_raw_freq = 0;
		hx_policy->need_freq_update = true;
	}

	return count;
}

#define HX_SHOW_UINT(name)						\
static ssize_t name##_show(struct gov_attr_set *attr_set, char *buf)	\
{									\
	return scnprintf(buf, PAGE_SIZE, "%u\n",			\
			 to_hxgov_tunables(attr_set)->name);		\
}

HX_SHOW_UINT(up_rate_limit_us)
HX_SHOW_UINT(down_rate_limit_us)
HX_SHOW_UINT(bit_shift1)
HX_SHOW_UINT(bit_shift2)
HX_SHOW_UINT(target_load1)
HX_SHOW_UINT(target_load2)
HX_SHOW_UINT(freq_step_hysteresis)
HX_SHOW_UINT(hispeed_load)
HX_SHOW_UINT(hispeed_freq)
HX_SHOW_UINT(rtg_boost_freq)
HX_SHOW_UINT(adaptive_low_freq)
HX_SHOW_UINT(adaptive_high_freq)

static ssize_t up_rate_limit_us_store(struct gov_attr_set *attr_set,
				      const char *buf, size_t count)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);
	struct hxgov_policy *hx_policy;
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	tunables->up_rate_limit_us = val;
	list_for_each_entry(hx_policy, &attr_set->policy_list, tunables_hook) {
		hx_policy->up_rate_delay_ns = val * NSEC_PER_USEC;
		hxgov_update_min_rate_limit_ns(hx_policy);
	}
	return count;
}

static ssize_t down_rate_limit_us_store(struct gov_attr_set *attr_set,
					const char *buf, size_t count)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);
	struct hxgov_policy *hx_policy;
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	tunables->down_rate_limit_us = val;
	list_for_each_entry(hx_policy, &attr_set->policy_list, tunables_hook) {
		hx_policy->down_rate_delay_ns = val * NSEC_PER_USEC;
		hxgov_update_min_rate_limit_ns(hx_policy);
	}
	return count;
}

static ssize_t bit_shift1_store(struct gov_attr_set *attr_set,
				const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	to_hxgov_tunables(attr_set)->bit_shift1 = min_t(unsigned int, val, 10);
	hxgov_invalidate_cache(attr_set);
	return count;
}

static ssize_t bit_shift2_store(struct gov_attr_set *attr_set,
				const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	to_hxgov_tunables(attr_set)->bit_shift2 = min_t(unsigned int, val, 10);
	hxgov_invalidate_cache(attr_set);
	return count;
}

static ssize_t target_load1_store(struct gov_attr_set *attr_set,
				  const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	to_hxgov_tunables(attr_set)->target_load1 = min_t(unsigned int, val, 100);
	hxgov_invalidate_cache(attr_set);
	return count;
}

static ssize_t target_load2_store(struct gov_attr_set *attr_set,
				  const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	to_hxgov_tunables(attr_set)->target_load2 = min_t(unsigned int, val, 100);
	hxgov_invalidate_cache(attr_set);
	return count;
}

static ssize_t freq_step_hysteresis_store(struct gov_attr_set *attr_set,
					  const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val) || val > 50)
		return -EINVAL;

	to_hxgov_tunables(attr_set)->freq_step_hysteresis = val;
	hxgov_invalidate_cache(attr_set);
	return count;
}

static ssize_t hispeed_load_store(struct gov_attr_set *attr_set,
				  const char *buf, size_t count)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);

	if (kstrtouint(buf, 10, &tunables->hispeed_load))
		return -EINVAL;

	tunables->hispeed_load = min(100U, tunables->hispeed_load);
	return count;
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
		hx_policy->hispeed_util = hx_target_util(hx_policy, val);
		raw_spin_unlock_irqrestore(&hx_policy->update_lock, flags);
	}
	return count;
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
		hx_policy->rtg_boost_util = hx_target_util(hx_policy, val);
		raw_spin_unlock_irqrestore(&hx_policy->update_lock, flags);
	}
	return count;
}

static ssize_t adaptive_low_freq_store(struct gov_attr_set *attr_set,
				       const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	to_hxgov_tunables(attr_set)->adaptive_low_freq = val;
	hxgov_invalidate_cache(attr_set);
	return count;
}

static ssize_t adaptive_high_freq_store(struct gov_attr_set *attr_set,
					const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	to_hxgov_tunables(attr_set)->adaptive_high_freq = val;
	hxgov_invalidate_cache(attr_set);
	return count;
}

static ssize_t pl_show(struct gov_attr_set *attr_set, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", to_hxgov_tunables(attr_set)->pl);
}

static ssize_t pl_store(struct gov_attr_set *attr_set,
			const char *buf, size_t count)
{
	if (kstrtobool(buf, &to_hxgov_tunables(attr_set)->pl))
		return -EINVAL;
	return count;
}

static ssize_t boost_show(struct gov_attr_set *attr_set, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", to_hxgov_tunables(attr_set)->boost);
}

static ssize_t boost_store(struct gov_attr_set *attr_set,
			   const char *buf, size_t count)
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

static struct governor_attr profile = __ATTR_RW(profile);
static struct governor_attr up_rate_limit_us = __ATTR_RW(up_rate_limit_us);
static struct governor_attr down_rate_limit_us = __ATTR_RW(down_rate_limit_us);
static struct governor_attr bit_shift1 = __ATTR_RW(bit_shift1);
static struct governor_attr bit_shift2 = __ATTR_RW(bit_shift2);
static struct governor_attr target_load1 = __ATTR_RW(target_load1);
static struct governor_attr target_load2 = __ATTR_RW(target_load2);
static struct governor_attr freq_step_hysteresis = __ATTR_RW(freq_step_hysteresis);
static struct governor_attr hispeed_load = __ATTR_RW(hispeed_load);
static struct governor_attr hispeed_freq = __ATTR_RW(hispeed_freq);
static struct governor_attr rtg_boost_freq = __ATTR_RW(rtg_boost_freq);
static struct governor_attr adaptive_low_freq = __ATTR_RW(adaptive_low_freq);
static struct governor_attr adaptive_high_freq = __ATTR_RW(adaptive_high_freq);
static struct governor_attr pl = __ATTR_RW(pl);
static struct governor_attr boost = __ATTR_RW(boost);

static struct attribute *hxgov_attrs[] = {
	&profile.attr,
	&up_rate_limit_us.attr,
	&down_rate_limit_us.attr,
	&bit_shift1.attr,
	&bit_shift2.attr,
	&target_load1.attr,
	&target_load2.attr,
	&freq_step_hysteresis.attr,
	&hispeed_load.attr,
	&hispeed_freq.attr,
	&rtg_boost_freq.attr,
	&adaptive_low_freq.attr,
	&adaptive_high_freq.attr,
	&pl.attr,
	&boost.attr,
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
	struct hxgov_tunables *cached = per_cpu(hxgov_cached_tunables, policy->cpu);

	if (!cached) {
		cached = kzalloc(sizeof(*tunables), GFP_KERNEL);
		if (!cached)
			return;

		for_each_cpu(cpu, policy->related_cpus)
			per_cpu(hxgov_cached_tunables, cpu) = cached;
	}

	cached->profile = tunables->profile;
	cached->up_rate_limit_us = tunables->up_rate_limit_us;
	cached->down_rate_limit_us = tunables->down_rate_limit_us;
	cached->bit_shift1 = tunables->bit_shift1;
	cached->bit_shift2 = tunables->bit_shift2;
	cached->target_load1 = tunables->target_load1;
	cached->target_load2 = tunables->target_load2;
	cached->freq_step_hysteresis = tunables->freq_step_hysteresis;
	cached->hispeed_load = tunables->hispeed_load;
	cached->hispeed_freq = tunables->hispeed_freq;
	cached->rtg_boost_freq = tunables->rtg_boost_freq;
	cached->adaptive_low_freq = tunables->adaptive_low_freq;
	cached->adaptive_high_freq = tunables->adaptive_high_freq;
	cached->pl = tunables->pl;
	cached->boost = tunables->boost;
}

static void hxgov_tunables_restore(struct cpufreq_policy *policy)
{
	struct hxgov_policy *hx_policy = policy->governor_data;
	struct hxgov_tunables *tunables = hx_policy->tunables;
	struct hxgov_tunables *cached = per_cpu(hxgov_cached_tunables, policy->cpu);

	if (!cached)
		return;

	tunables->profile = cached->profile;
	tunables->up_rate_limit_us = cached->up_rate_limit_us;
	tunables->down_rate_limit_us = cached->down_rate_limit_us;
	tunables->bit_shift1 = cached->bit_shift1;
	tunables->bit_shift2 = cached->bit_shift2;
	tunables->target_load1 = cached->target_load1;
	tunables->target_load2 = cached->target_load2;
	tunables->freq_step_hysteresis = cached->freq_step_hysteresis;
	tunables->hispeed_load = cached->hispeed_load;
	tunables->hispeed_freq = cached->hispeed_freq;
	tunables->rtg_boost_freq = cached->rtg_boost_freq;
	tunables->adaptive_low_freq = cached->adaptive_low_freq;
	tunables->adaptive_high_freq = cached->adaptive_high_freq;
	tunables->pl = cached->pl;
	tunables->boost = cached->boost;
}

static int hxgov_init(struct cpufreq_policy *policy)
{
	struct hxgov_policy *hx_policy;
	struct hxgov_tunables *tunables;
	int ret = 0;

	if (policy->governor_data)
		return -EBUSY;

	cpufreq_enable_fast_switch(policy);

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
	hxgov_apply_profile(tunables, policy, HX_PROFILE_BALANCED);

	if (is_min_possible_cluster_cpu(policy->cpu))
		tunables->rtg_boost_freq = DEFAULT_SILVER_RTG_BOOST_FREQ;
	else if (is_max_possible_cluster_cpu(policy->cpu))
		tunables->rtg_boost_freq = DEFAULT_PRIME_RTG_BOOST_FREQ;
	else
		tunables->rtg_boost_freq = DEFAULT_GOLD_RTG_BOOST_FREQ;

	policy->governor_data = hx_policy;
	hx_policy->tunables = tunables;
	hxgov_tunables_restore(policy);

	ret = kobject_init_and_add(&tunables->attr_set.kobj, &hxgov_tunables_ktype,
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

	pr_err("hxgov initialization failed (error %d)\n", ret);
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

	hx_policy->em_knee_freq = hxgov_em_knee_freq(hx_policy);
	hx_policy->up_rate_delay_ns =
		hx_policy->tunables->up_rate_limit_us * NSEC_PER_USEC;
	hx_policy->down_rate_delay_ns =
		hx_policy->tunables->down_rate_limit_us * NSEC_PER_USEC;
	hxgov_update_min_rate_limit_ns(hx_policy);
	hx_policy->last_freq_update_time = 0;
	hx_policy->next_freq = 0;
	hx_policy->last_freq2 = 0;
	hx_policy->oscillation_score = 0;
	hx_policy->limits_changed = false;
	hx_policy->need_freq_update = false;
	hx_policy->cached_raw_freq = 0;

	for_each_cpu(cpu, policy->cpus) {
		struct hxgov_cpu *hx_cpu = &per_cpu(hxgov_cpu, cpu);

		memset(hx_cpu, 0, sizeof(*hx_cpu));
		hx_cpu->cpu = cpu;
		hx_cpu->hx_policy = hx_policy;
	}

	for_each_cpu(cpu, policy->cpus) {
		struct hxgov_cpu *hx_cpu = &per_cpu(hxgov_cpu, cpu);

		waltgov_add_callback(cpu, &hx_cpu->cb, hxgov_update_freq);
	}

	waltgov_disabled = false;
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

	waltgov_disabled = true;
}

static void hxgov_limits(struct cpufreq_policy *policy)
{
	struct hxgov_policy *hx_policy = policy->governor_data;
	unsigned long flags, now;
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
				__hxgov_update_next_freq(hx_policy, now, final_freq, final_freq);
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
