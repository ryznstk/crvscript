// SPDX-License-Identifier: GPL-2.0
/*
 * Helix CPUFreq Governor (Linux 6.1)
 *
 * Based on schedutil with 3-zone load scaling, split rate limits,
 * dynamic 3-cluster profiles, UCLAMP awareness, idle-exit boost,
 * oscillation damping, EM knee floor, frequency step hysteresis,
 * capped LITTLE-only I/O wait boost, thermal pressure awareness,
 * and lockless fast-path gating.
 */

#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/energy_model.h>
#include <linux/irq_work.h>
#include <linux/kthread.h>
#include <linux/sched/cpufreq.h>
#include <linux/sched/cputime.h>
#include <linux/sched/topology.h>
#include <uapi/linux/sched/types.h>
#include <trace/hooks/sched.h>

#include "sched.h"

#define IOWAIT_BOOST_MIN		(SCHED_CAPACITY_SCALE / 8)
#define HX_UCLAMP_BOOST_THRESH		768
#define HX_UCLAMP_BG_CAP_PCT		40
#define HX_THERM_THROTTLE_PCT		20
#define HX_IDLE_EXIT_MIN_NS		(10 * NSEC_PER_MSEC)
#define HX_IDLE_EXIT_UTIL_PCT		15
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
	unsigned int iowait_max_pct;
	unsigned int iowait_decay_shift;
};

static const struct hxgov_profile_data hx_profiles[HX_PROFILE_MAX][HX_CLUSTER_MAX] = {
	[HX_PROFILE_BALANCED] = {
		[HX_CLUSTER_LITTLE] = { 1000,  5000,  9,  9, 32, 73, 15,  75, 2 },
		[HX_CLUSTER_BIG]    = { 1000,  5000, 10,  6, 24, 71, 15,  75, 2 },
		[HX_CLUSTER_PRIME]  = { 1000,  4000, 10,  5, 20, 68, 20,  65, 2 },
	},
	[HX_PROFILE_PERFORMANCE] = {
		[HX_CLUSTER_LITTLE] = {  500,  8000,  8, 10, 28, 80,  5, 100, 1 },
		[HX_CLUSTER_BIG]    = {  250,  8000,  9,  8, 20, 78,  5, 100, 1 },
		[HX_CLUSTER_PRIME]  = {  250,  8000,  9,  7, 18, 75,  5, 100, 1 },
	},
	[HX_PROFILE_BATTERY] = {
		[HX_CLUSTER_LITTLE] = { 1500,  3000, 10,  7, 40, 65, 20,  50, 3 },
		[HX_CLUSTER_BIG]    = { 1500,  3000, 10,  5, 35, 62, 25,  50, 3 },
		[HX_CLUSTER_PRIME]  = { 2000,  2500, 10,  4, 32, 60, 25,  40, 3 },
	},
	[HX_PROFILE_GAMING] = {
		[HX_CLUSTER_LITTLE] = {  250, 10000,  7, 10, 25, 85,  5, 100, 1 },
		[HX_CLUSTER_BIG]    = {  100, 12000,  8,  9, 18, 82,  5, 100, 1 },
		[HX_CLUSTER_PRIME]  = {  100, 12000,  8,  8, 15, 80,  5, 100, 1 },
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
	unsigned int		iowait_max_pct;
	unsigned int		iowait_decay_shift;
};

struct hxgov_policy {
	struct cpufreq_policy	*policy;

	struct hxgov_tunables	*tunables;
	struct list_head	tunables_hook;

	raw_spinlock_t		update_lock;
	u64			last_freq_update_time;
	u64			last_busy_time;
	s64			min_rate_limit_ns;
	s64			up_rate_delay_ns;
	s64			down_rate_delay_ns;
	unsigned int		next_freq;
	unsigned int		cached_raw_freq;
	unsigned int		last_freq;
	unsigned int		last_freq2;
	unsigned int		em_knee_freq;
	u8			oscillation_score;
	bool			idle_exit_boost;
	bool			uclamp_boosted;
	bool			bg_capped;
	bool			thermal_throttled;

	/* The next fields are only needed if fast switch cannot be used: */
	struct irq_work		irq_work;
	struct kthread_work	work;
	struct mutex		work_lock;
	struct kthread_worker	worker;
	struct task_struct	*thread;
	bool			work_in_progress;

	bool			limits_changed;
	bool			need_freq_update;
};

struct hxgov_cpu {
	struct update_util_data	update_util;
	struct hxgov_policy	*sg_policy;
	unsigned int		cpu;

	bool			iowait_boost_pending;
	unsigned int		iowait_boost;
	u64			last_update;

	unsigned long		util;
	unsigned long		bw_dl;
	unsigned long		max;
	unsigned long		uclamp_min;
	unsigned long		uclamp_max;

#ifdef CONFIG_NO_HZ_COMMON
	unsigned long		saved_idle_calls;
#endif
};

static DEFINE_PER_CPU(struct hxgov_cpu, hxgov_cpu);
static DEFINE_PER_CPU(struct hxgov_tunables, hxgov_cached_tunables);

static unsigned long hx_min_cap __read_mostly;
static unsigned long hx_max_cap __read_mostly;
static int hx_ntiers __read_mostly;

static void hx_detect_topology(void)
{
	unsigned long caps[4];
	unsigned long min_c = ULONG_MAX, max_c = 0;
	int n = 0, cpu, i;

	if (hx_ntiers)
		return;

	for_each_possible_cpu(cpu) {
		unsigned long c = arch_scale_cpu_capacity(cpu);

		if (c < min_c)
			min_c = c;
		if (c > max_c)
			max_c = c;
		for (i = 0; i < n; i++)
			if (caps[i] == c)
				break;
		if (i == n && n < (int)ARRAY_SIZE(caps))
			caps[n++] = c;
	}

	hx_min_cap = min_c;
	hx_max_cap = max_c;
	hx_ntiers = n;
}

static inline enum hx_cluster hx_get_cluster(struct cpufreq_policy *policy)
{
	unsigned long cap = arch_scale_cpu_capacity(cpumask_first(policy->related_cpus));

	hx_detect_topology();
	if (hx_ntiers >= 2 && cap == hx_min_cap)
		return HX_CLUSTER_LITTLE;
	if (hx_ntiers >= 3 && cap == hx_max_cap)
		return HX_CLUSTER_PRIME;
	return HX_CLUSTER_BIG;
}

static unsigned int hxgov_em_knee_freq(struct hxgov_policy *sg_policy)
{
	struct em_perf_domain *em;
	unsigned long best_cost = ULONG_MAX;
	unsigned int knee_freq = 0;
	int cpu, i;

	cpu = cpumask_first(sg_policy->policy->cpus);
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

static void hxgov_update_min_rate_limit_ns(struct hxgov_policy *sg_policy)
{
	sg_policy->min_rate_limit_ns = min(sg_policy->up_rate_delay_ns,
					   sg_policy->down_rate_delay_ns);
}

static void hxgov_invalidate_cache(struct gov_attr_set *attr_set)
{
	struct hxgov_policy *sg_policy;

	list_for_each_entry(sg_policy, &attr_set->policy_list, tunables_hook) {
		sg_policy->cached_raw_freq = 0;
		sg_policy->need_freq_update = true;
	}
}

static void hxgov_apply_profile_to_tunables(struct hxgov_tunables *tunables,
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
	tunables->iowait_max_pct = pd->iowait_max_pct;
	tunables->iowait_decay_shift = pd->iowait_decay_shift;
}

/************************ Governor internals ***********************/

static bool hxgov_should_update_freq(struct hxgov_policy *sg_policy, u64 time)
{
	s64 delta_ns;

	if (!cpufreq_this_cpu_can_update(sg_policy->policy))
		return false;

	if (unlikely(READ_ONCE(sg_policy->limits_changed))) {
		WRITE_ONCE(sg_policy->limits_changed, false);
		sg_policy->need_freq_update = true;
		smp_mb();
		return true;
	}

	if (sg_policy->idle_exit_boost || sg_policy->uclamp_boosted)
		return true;

	delta_ns = time - sg_policy->last_freq_update_time;

	return delta_ns >= sg_policy->min_rate_limit_ns;
}

static void hxgov_update_freq_history(struct hxgov_policy *sg_policy,
				      unsigned int old_freq,
				      unsigned int new_freq)
{
	if (new_freq == old_freq) {
		if (sg_policy->oscillation_score)
			sg_policy->oscillation_score--;
	} else {
		if (new_freq == sg_policy->last_freq2 &&
		    sg_policy->oscillation_score < HX_OSC_MAX_SCORE)
			sg_policy->oscillation_score++;
		else if (sg_policy->oscillation_score)
			sg_policy->oscillation_score--;

		sg_policy->last_freq2 = old_freq;
	}

	sg_policy->last_freq = new_freq;
}

static bool hxgov_up_down_rate_limit(struct hxgov_policy *sg_policy, u64 time,
				     unsigned int next_freq)
{
	s64 delta_ns = time - sg_policy->last_freq_update_time;
	s64 down_delay = sg_policy->down_rate_delay_ns;

	if (next_freq > sg_policy->next_freq) {
		if (sg_policy->idle_exit_boost || sg_policy->uclamp_boosted) {
			sg_policy->idle_exit_boost = false;
			return false;
		}
		if (delta_ns < sg_policy->up_rate_delay_ns)
			return true;
	} else if (next_freq < sg_policy->next_freq) {
		if (sg_policy->oscillation_score >= HX_OSC_THRESHOLD &&
		    !sg_policy->uclamp_boosted)
			down_delay <<= 1;

		if (delta_ns < down_delay)
			return true;
	}

	return false;
}

static bool hxgov_update_next_freq(struct hxgov_policy *sg_policy, u64 time,
				   unsigned int next_freq)
{
	if (sg_policy->need_freq_update) {
		sg_policy->need_freq_update = false;
		if (sg_policy->next_freq == next_freq &&
		    !cpufreq_driver_test_flags(CPUFREQ_NEED_UPDATE_LIMITS))
			return false;
	} else {
		if (sg_policy->next_freq == next_freq)
			return false;
		if (hxgov_up_down_rate_limit(sg_policy, time, next_freq))
			return false;
	}

	hxgov_update_freq_history(sg_policy, sg_policy->next_freq, next_freq);
	sg_policy->next_freq = next_freq;
	sg_policy->last_freq_update_time = time;

	return true;
}

static void hxgov_deferred_update(struct hxgov_policy *sg_policy)
{
	if (!sg_policy->work_in_progress) {
		sg_policy->work_in_progress = true;
		irq_work_queue(&sg_policy->irq_work);
	}
}

static void hxgov_check_idle_exit(struct hxgov_policy *sg_policy,
				  unsigned long util, unsigned long max,
				  u64 time)
{
	if (!max)
		return;

	if (!sg_policy->bg_capped && !sg_policy->thermal_throttled &&
	    sg_policy->last_busy_time &&
	    time - sg_policy->last_busy_time >= HX_IDLE_EXIT_MIN_NS &&
	    util * 100 >= max * HX_IDLE_EXIT_UTIL_PCT)
		sg_policy->idle_exit_boost = true;

	if (util > max / 20)
		sg_policy->last_busy_time = time;
}

static unsigned int get_next_freq(struct hxgov_policy *sg_policy,
				  unsigned long util, unsigned long max)
{
	struct cpufreq_policy *policy = sg_policy->policy;
	struct hxgov_tunables *tunables = sg_policy->tunables;
	unsigned int freq = arch_scale_freq_invariant() ?
				policy->cpuinfo.max_freq : policy->cur;
	unsigned int l_freq, h_freq;
	unsigned long next_freq = 0;
	unsigned long load;
	int idx;

	trace_android_vh_map_util_freq(util, freq, max, &next_freq, policy,
			&sg_policy->need_freq_update);
	if (next_freq) {
		freq = next_freq;
	} else {
		load = max ? (100 * util) / max : 0;

		if (load < tunables->target_load1 &&
		    !sg_policy->bg_capped && !sg_policy->thermal_throttled) {
			freq = (freq + (freq >> tunables->bit_shift1)) * util / max;
		} else if (load < tunables->target_load2 || sg_policy->uclamp_boosted) {
			freq = freq * util / max;
		} else {
			freq = (freq - (freq >> tunables->bit_shift2)) * util / max;
		}
	}

	/* EM knee floor for moderate-to-high non-throttled loads */
	if (sg_policy->em_knee_freq &&
	    !sg_policy->bg_capped && !sg_policy->thermal_throttled &&
	    freq < sg_policy->em_knee_freq &&
	    util >= mult_frac(max, 50, 100))
		freq = sg_policy->em_knee_freq;

	if (freq == sg_policy->cached_raw_freq && !sg_policy->need_freq_update)
		return sg_policy->next_freq;

	sg_policy->cached_raw_freq = freq;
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

static void hxgov_get_util(struct hxgov_cpu *sg_cpu)
{
	struct rq *rq = cpu_rq(sg_cpu->cpu);

	sg_cpu->max = arch_scale_cpu_capacity(sg_cpu->cpu);
	sg_cpu->bw_dl = cpu_bw_dl(rq);
	sg_cpu->util = effective_cpu_util(sg_cpu->cpu, cpu_util_cfs(sg_cpu->cpu),
					  FREQUENCY_UTIL, NULL);
	sg_cpu->uclamp_min = uclamp_rq_get(rq, UCLAMP_MIN);
	sg_cpu->uclamp_max = uclamp_rq_get(rq, UCLAMP_MAX);
}

static bool hxgov_iowait_reset(struct hxgov_cpu *sg_cpu, u64 time,
			       bool set_iowait_boost)
{
	s64 delta_ns = time - sg_cpu->last_update;

	if (delta_ns <= TICK_NSEC)
		return false;

	sg_cpu->iowait_boost = set_iowait_boost ? IOWAIT_BOOST_MIN : 0;
	sg_cpu->iowait_boost_pending = set_iowait_boost;

	return true;
}

static void hxgov_iowait_boost(struct hxgov_cpu *sg_cpu, u64 time,
			       unsigned int flags)
{
	bool set_iowait_boost = flags & SCHED_CPUFREQ_IOWAIT;
	unsigned int max_boost;

	if (sg_cpu->iowait_boost &&
	    hxgov_iowait_reset(sg_cpu, time, set_iowait_boost))
		return;

	if (!set_iowait_boost)
		return;

	if (sg_cpu->iowait_boost_pending)
		return;
	sg_cpu->iowait_boost_pending = true;

	if (sg_cpu->iowait_boost) {
		max_boost = mult_frac(SCHED_CAPACITY_SCALE,
				      sg_cpu->sg_policy->tunables->iowait_max_pct,
				      100);
		sg_cpu->iowait_boost =
			min_t(unsigned int, sg_cpu->iowait_boost << 1, max_boost);
		return;
	}

	sg_cpu->iowait_boost = IOWAIT_BOOST_MIN;
}

static void hxgov_iowait_apply(struct hxgov_cpu *sg_cpu, u64 time)
{
	unsigned long boost;

	if (!sg_cpu->iowait_boost)
		return;

	if (hxgov_iowait_reset(sg_cpu, time, false))
		return;

	if (!sg_cpu->iowait_boost_pending) {
		sg_cpu->iowait_boost >>=
			sg_cpu->sg_policy->tunables->iowait_decay_shift;
		if (sg_cpu->iowait_boost < IOWAIT_BOOST_MIN) {
			sg_cpu->iowait_boost = 0;
			return;
		}
	}

	sg_cpu->iowait_boost_pending = false;

	/* Restrict I/O wait boost to LITTLE cluster in Balanced/Battery profiles */
	if ((sg_cpu->sg_policy->tunables->profile == HX_PROFILE_BALANCED ||
	     sg_cpu->sg_policy->tunables->profile == HX_PROFILE_BATTERY) &&
	    hx_get_cluster(sg_cpu->sg_policy->policy) != HX_CLUSTER_LITTLE)
		return;

	boost = (sg_cpu->iowait_boost * sg_cpu->max) >> SCHED_CAPACITY_SHIFT;
	boost = uclamp_rq_util_with(cpu_rq(sg_cpu->cpu), boost, NULL);
	if (sg_cpu->util < boost)
		sg_cpu->util = boost;
}

#ifdef CONFIG_NO_HZ_COMMON
static bool hxgov_cpu_is_busy(struct hxgov_cpu *sg_cpu)
{
	unsigned long idle_calls = tick_nohz_get_idle_calls_cpu(sg_cpu->cpu);
	bool ret = idle_calls == sg_cpu->saved_idle_calls;

	sg_cpu->saved_idle_calls = idle_calls;
	return ret;
}
#else
static inline bool hxgov_cpu_is_busy(struct hxgov_cpu *sg_cpu) { return false; }
#endif

static inline void ignore_dl_rate_limit(struct hxgov_cpu *sg_cpu)
{
	if (cpu_bw_dl(cpu_rq(sg_cpu->cpu)) > sg_cpu->bw_dl)
		WRITE_ONCE(sg_cpu->sg_policy->limits_changed, true);
}

static inline bool hxgov_is_thermal_throttled(unsigned int cpu, unsigned long max)
{
	unsigned long tp = arch_scale_thermal_pressure(cpu);

	return tp >= mult_frac(max, HX_THERM_THROTTLE_PCT, 100);
}

static inline bool hxgov_update_single_common(struct hxgov_cpu *sg_cpu,
					      u64 time, unsigned int flags)
{
	struct hxgov_policy *sg_policy = sg_cpu->sg_policy;

	hxgov_iowait_boost(sg_cpu, time, flags);
	sg_cpu->last_update = time;

	ignore_dl_rate_limit(sg_cpu);

	if (!hxgov_should_update_freq(sg_policy, time))
		return false;

	hxgov_get_util(sg_cpu);
	hxgov_iowait_apply(sg_cpu, time);

	sg_policy->uclamp_boosted = (sg_cpu->uclamp_min >= HX_UCLAMP_BOOST_THRESH);
	sg_policy->bg_capped =
		(sg_cpu->uclamp_max <= mult_frac(sg_cpu->max, HX_UCLAMP_BG_CAP_PCT, 100));
	sg_policy->thermal_throttled =
		hxgov_is_thermal_throttled(sg_cpu->cpu, sg_cpu->max);

	hxgov_check_idle_exit(sg_policy, sg_cpu->util, sg_cpu->max, time);

	return true;
}

static void hxgov_update_single_freq(struct update_util_data *hook, u64 time,
				     unsigned int flags)
{
	struct hxgov_cpu *sg_cpu = container_of(hook, struct hxgov_cpu, update_util);
	struct hxgov_policy *sg_policy = sg_cpu->sg_policy;
	unsigned int cached_freq = sg_policy->cached_raw_freq;
	unsigned int next_f;

	if (!hxgov_update_single_common(sg_cpu, time, flags))
		return;

	next_f = get_next_freq(sg_policy, sg_cpu->util, sg_cpu->max);

	if (!uclamp_rq_is_capped(cpu_rq(sg_cpu->cpu)) &&
	    hxgov_cpu_is_busy(sg_cpu) && next_f < sg_policy->next_freq &&
	    !sg_policy->need_freq_update) {
		next_f = sg_policy->next_freq;
		sg_policy->cached_raw_freq = cached_freq;
	}

	if (!hxgov_update_next_freq(sg_policy, time, next_f))
		return;

	if (sg_policy->policy->fast_switch_enabled) {
		cpufreq_driver_fast_switch(sg_policy->policy, next_f);
	} else {
		raw_spin_lock(&sg_policy->update_lock);
		hxgov_deferred_update(sg_policy);
		raw_spin_unlock(&sg_policy->update_lock);
	}
}

static unsigned int hxgov_next_freq_shared(struct hxgov_cpu *sg_cpu, u64 time)
{
	struct hxgov_policy *sg_policy = sg_cpu->sg_policy;
	struct cpufreq_policy *policy = sg_policy->policy;
	unsigned long util = 0, max = 1, win_uclamp_max = SCHED_CAPACITY_SCALE;
	unsigned int j;

	sg_policy->uclamp_boosted = false;
	sg_policy->thermal_throttled = false;

	for_each_cpu(j, policy->cpus) {
		struct hxgov_cpu *j_sg_cpu = &per_cpu(hxgov_cpu, j);
		unsigned long j_util, j_max;

		hxgov_get_util(j_sg_cpu);
		hxgov_iowait_apply(j_sg_cpu, time);

		if (j_sg_cpu->uclamp_min >= HX_UCLAMP_BOOST_THRESH)
			sg_policy->uclamp_boosted = true;

		if (hxgov_is_thermal_throttled(j, j_sg_cpu->max))
			sg_policy->thermal_throttled = true;

		j_util = j_sg_cpu->util;
		j_max = j_sg_cpu->max;

		if (j_util * max > j_max * util) {
			util = j_util;
			max = j_max;
			win_uclamp_max = j_sg_cpu->uclamp_max;
		}
	}

	sg_policy->bg_capped =
		(win_uclamp_max <= mult_frac(max, HX_UCLAMP_BG_CAP_PCT, 100));

	hxgov_check_idle_exit(sg_policy, util, max, time);

	return get_next_freq(sg_policy, util, max);
}

static void hxgov_update_shared(struct update_util_data *hook, u64 time,
				unsigned int flags)
{
	struct hxgov_cpu *sg_cpu = container_of(hook, struct hxgov_cpu, update_util);
	struct hxgov_policy *sg_policy = sg_cpu->sg_policy;
	unsigned int next_f;

	/* Lockless fast-path gate: skip spinlock when rate-limited */
	if (!(flags & SCHED_CPUFREQ_IOWAIT) &&
	    !READ_ONCE(sg_policy->limits_changed) &&
	    !READ_ONCE(sg_policy->need_freq_update) &&
	    !READ_ONCE(sg_policy->idle_exit_boost) &&
	    !READ_ONCE(sg_policy->uclamp_boosted) &&
	    (s64)(time - READ_ONCE(sg_policy->last_freq_update_time)) <
	    READ_ONCE(sg_policy->min_rate_limit_ns))
		return;

	raw_spin_lock(&sg_policy->update_lock);

	hxgov_iowait_boost(sg_cpu, time, flags);
	sg_cpu->last_update = time;

	ignore_dl_rate_limit(sg_cpu);

	if (hxgov_should_update_freq(sg_policy, time)) {
		next_f = hxgov_next_freq_shared(sg_cpu, time);

		if (!hxgov_update_next_freq(sg_policy, time, next_f))
			goto unlock;

		if (sg_policy->policy->fast_switch_enabled)
			cpufreq_driver_fast_switch(sg_policy->policy, next_f);
		else
			hxgov_deferred_update(sg_policy);
	}
unlock:
	raw_spin_unlock(&sg_policy->update_lock);
}

static void hxgov_work(struct kthread_work *work)
{
	struct hxgov_policy *sg_policy = container_of(work, struct hxgov_policy, work);
	unsigned int freq;
	unsigned long flags;

	raw_spin_lock_irqsave(&sg_policy->update_lock, flags);
	freq = sg_policy->next_freq;
	sg_policy->work_in_progress = false;
	raw_spin_unlock_irqrestore(&sg_policy->update_lock, flags);

	mutex_lock(&sg_policy->work_lock);
	__cpufreq_driver_target(sg_policy->policy, freq, CPUFREQ_RELATION_L);
	mutex_unlock(&sg_policy->work_lock);
}

static void hxgov_irq_work(struct irq_work *irq_work)
{
	struct hxgov_policy *sg_policy =
		container_of(irq_work, struct hxgov_policy, irq_work);

	kthread_queue_work(&sg_policy->worker, &sg_policy->work);
}

/************************** sysfs interface ************************/

static struct hxgov_tunables *hxgov_global_tunables;
static DEFINE_MUTEX(hxgov_global_tunables_lock);

static inline struct hxgov_tunables *to_hxgov_tunables(struct gov_attr_set *attr_set)
{
	return container_of(attr_set, struct hxgov_tunables, attr_set);
}

static ssize_t profile_show(struct gov_attr_set *attr_set, char *buf)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);
	return sprintf(buf, "%u\n", tunables->profile);
}

static ssize_t profile_store(struct gov_attr_set *attr_set,
			     const char *buf, size_t count)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);
	struct hxgov_policy *sg_policy;
	unsigned int profile;

	if (kstrtouint(buf, 10, &profile) || profile >= HX_PROFILE_MAX)
		return -EINVAL;

	list_for_each_entry(sg_policy, &attr_set->policy_list, tunables_hook) {
		hxgov_apply_profile_to_tunables(tunables, sg_policy->policy, profile);
		sg_policy->up_rate_delay_ns = tunables->up_rate_limit_us * NSEC_PER_USEC;
		sg_policy->down_rate_delay_ns = tunables->down_rate_limit_us * NSEC_PER_USEC;
		hxgov_update_min_rate_limit_ns(sg_policy);
		sg_policy->cached_raw_freq = 0;
		sg_policy->need_freq_update = true;
	}

	return count;
}

static ssize_t up_rate_limit_us_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_hxgov_tunables(attr_set)->up_rate_limit_us);
}

static ssize_t down_rate_limit_us_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_hxgov_tunables(attr_set)->down_rate_limit_us);
}

static ssize_t bit_shift1_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_hxgov_tunables(attr_set)->bit_shift1);
}

static ssize_t bit_shift2_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_hxgov_tunables(attr_set)->bit_shift2);
}

static ssize_t target_load1_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_hxgov_tunables(attr_set)->target_load1);
}

static ssize_t target_load2_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_hxgov_tunables(attr_set)->target_load2);
}

static ssize_t freq_step_hysteresis_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_hxgov_tunables(attr_set)->freq_step_hysteresis);
}

static ssize_t iowait_max_pct_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_hxgov_tunables(attr_set)->iowait_max_pct);
}

static ssize_t iowait_decay_shift_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_hxgov_tunables(attr_set)->iowait_decay_shift);
}

static ssize_t up_rate_limit_us_store(struct gov_attr_set *attr_set,
				      const char *buf, size_t count)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);
	struct hxgov_policy *sg_policy;
	unsigned int rate_limit_us;

	if (kstrtouint(buf, 10, &rate_limit_us))
		return -EINVAL;

	tunables->up_rate_limit_us = rate_limit_us;

	list_for_each_entry(sg_policy, &attr_set->policy_list, tunables_hook) {
		sg_policy->up_rate_delay_ns = rate_limit_us * NSEC_PER_USEC;
		hxgov_update_min_rate_limit_ns(sg_policy);
		sg_policy->cached_raw_freq = 0;
		sg_policy->need_freq_update = true;
	}

	return count;
}

static ssize_t down_rate_limit_us_store(struct gov_attr_set *attr_set,
					const char *buf, size_t count)
{
	struct hxgov_tunables *tunables = to_hxgov_tunables(attr_set);
	struct hxgov_policy *sg_policy;
	unsigned int rate_limit_us;

	if (kstrtouint(buf, 10, &rate_limit_us))
		return -EINVAL;

	tunables->down_rate_limit_us = rate_limit_us;

	list_for_each_entry(sg_policy, &attr_set->policy_list, tunables_hook) {
		sg_policy->down_rate_delay_ns = rate_limit_us * NSEC_PER_USEC;
		hxgov_update_min_rate_limit_ns(sg_policy);
		sg_policy->cached_raw_freq = 0;
		sg_policy->need_freq_update = true;
	}

	return count;
}

static ssize_t bit_shift1_store(struct gov_attr_set *attr_set,
				const char *buf, size_t count)
{
	unsigned int value;

	if (kstrtouint(buf, 10, &value))
		return -EINVAL;

	to_hxgov_tunables(attr_set)->bit_shift1 = min_t(unsigned int, value, 10);
	hxgov_invalidate_cache(attr_set);
	return count;
}

static ssize_t bit_shift2_store(struct gov_attr_set *attr_set,
				const char *buf, size_t count)
{
	unsigned int value;

	if (kstrtouint(buf, 10, &value))
		return -EINVAL;

	to_hxgov_tunables(attr_set)->bit_shift2 = min_t(unsigned int, value, 10);
	hxgov_invalidate_cache(attr_set);
	return count;
}

static ssize_t target_load1_store(struct gov_attr_set *attr_set,
				  const char *buf, size_t count)
{
	unsigned int value;

	if (kstrtouint(buf, 10, &value))
		return -EINVAL;

	to_hxgov_tunables(attr_set)->target_load1 = min_t(unsigned int, value, 100);
	hxgov_invalidate_cache(attr_set);
	return count;
}

static ssize_t target_load2_store(struct gov_attr_set *attr_set,
				  const char *buf, size_t count)
{
	unsigned int value;

	if (kstrtouint(buf, 10, &value))
		return -EINVAL;

	to_hxgov_tunables(attr_set)->target_load2 = min_t(unsigned int, value, 100);
	hxgov_invalidate_cache(attr_set);
	return count;
}

static ssize_t freq_step_hysteresis_store(struct gov_attr_set *attr_set,
					  const char *buf, size_t count)
{
	unsigned int value;

	if (kstrtouint(buf, 10, &value) || value > 50)
		return -EINVAL;

	to_hxgov_tunables(attr_set)->freq_step_hysteresis = value;
	hxgov_invalidate_cache(attr_set);
	return count;
}

static ssize_t iowait_max_pct_store(struct gov_attr_set *attr_set,
				    const char *buf, size_t count)
{
	unsigned int value;

	if (kstrtouint(buf, 10, &value) || !value || value > 100)
		return -EINVAL;

	to_hxgov_tunables(attr_set)->iowait_max_pct = value;
	hxgov_invalidate_cache(attr_set);
	return count;
}

static ssize_t iowait_decay_shift_store(struct gov_attr_set *attr_set,
					const char *buf, size_t count)
{
	unsigned int value;

	if (kstrtouint(buf, 10, &value) || !value || value > 4)
		return -EINVAL;

	to_hxgov_tunables(attr_set)->iowait_decay_shift = value;
	hxgov_invalidate_cache(attr_set);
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
static struct governor_attr iowait_max_pct = __ATTR_RW(iowait_max_pct);
static struct governor_attr iowait_decay_shift = __ATTR_RW(iowait_decay_shift);

static struct attribute *hxgov_attrs[] = {
	&profile.attr,
	&up_rate_limit_us.attr,
	&down_rate_limit_us.attr,
	&bit_shift1.attr,
	&bit_shift2.attr,
	&target_load1.attr,
	&target_load2.attr,
	&freq_step_hysteresis.attr,
	&iowait_max_pct.attr,
	&iowait_decay_shift.attr,
	NULL
};
ATTRIBUTE_GROUPS(hxgov);

static void hxgov_tunables_free(struct kobject *kobj)
{
	struct gov_attr_set *attr_set = to_gov_attr_set(kobj);

	kfree(to_hxgov_tunables(attr_set));
}

static struct kobj_type hxgov_tunables_ktype = {
	.default_groups = hxgov_groups,
	.sysfs_ops = &governor_sysfs_ops,
	.release = &hxgov_tunables_free,
};

/********************** cpufreq governor interface *********************/

static struct cpufreq_governor helix_gov;

static void hxgov_store_tunables(struct hxgov_tunables *tunables,
				 struct cpufreq_policy *policy)
{
	unsigned int cpu = cpumask_first(policy->related_cpus);
	struct hxgov_tunables *cached = &per_cpu(hxgov_cached_tunables, cpu);

	cached->profile = tunables->profile;
	cached->up_rate_limit_us = tunables->up_rate_limit_us;
	cached->down_rate_limit_us = tunables->down_rate_limit_us;
	cached->bit_shift1 = tunables->bit_shift1;
	cached->bit_shift2 = tunables->bit_shift2;
	cached->target_load1 = tunables->target_load1;
	cached->target_load2 = tunables->target_load2;
	cached->freq_step_hysteresis = tunables->freq_step_hysteresis;
	cached->iowait_max_pct = tunables->iowait_max_pct;
	cached->iowait_decay_shift = tunables->iowait_decay_shift;
}

static void hxgov_restore_tunables(struct hxgov_tunables *tunables,
				   struct cpufreq_policy *policy)
{
	unsigned int cpu = cpumask_first(policy->related_cpus);
	struct hxgov_tunables *cached = &per_cpu(hxgov_cached_tunables, cpu);

	if (cached->up_rate_limit_us > 0) {
		tunables->profile = cached->profile;
		tunables->up_rate_limit_us = cached->up_rate_limit_us;
		tunables->down_rate_limit_us = cached->down_rate_limit_us;
		tunables->bit_shift1 = cached->bit_shift1;
		tunables->bit_shift2 = cached->bit_shift2;
		tunables->target_load1 = cached->target_load1;
		tunables->target_load2 = cached->target_load2;
		tunables->freq_step_hysteresis = cached->freq_step_hysteresis;
		tunables->iowait_max_pct = cached->iowait_max_pct;
		tunables->iowait_decay_shift = cached->iowait_decay_shift;
		return;
	}

	hxgov_apply_profile_to_tunables(tunables, policy, HX_PROFILE_BALANCED);
}

static struct hxgov_policy *hxgov_policy_alloc(struct cpufreq_policy *policy)
{
	struct hxgov_policy *sg_policy;

	sg_policy = kzalloc(sizeof(*sg_policy), GFP_KERNEL);
	if (!sg_policy)
		return NULL;

	sg_policy->policy = policy;
	raw_spin_lock_init(&sg_policy->update_lock);
	return sg_policy;
}

static void hxgov_policy_free(struct hxgov_policy *sg_policy)
{
	kfree(sg_policy);
}

static int hxgov_kthread_create(struct hxgov_policy *sg_policy)
{
	struct task_struct *thread;
	struct sched_attr attr = {
		.size		= sizeof(struct sched_attr),
		.sched_policy	= SCHED_DEADLINE,
		.sched_flags	= SCHED_FLAG_SUGOV,
		.sched_nice	= 0,
		.sched_priority	= 0,
		.sched_runtime	= 1000000,
		.sched_deadline = 10000000,
		.sched_period	= 10000000,
	};
	struct cpufreq_policy *policy = sg_policy->policy;
	int ret;

	if (policy->fast_switch_enabled)
		return 0;

	trace_android_vh_set_sugov_sched_attr(&attr);
	kthread_init_work(&sg_policy->work, hxgov_work);
	kthread_init_worker(&sg_policy->worker);
	thread = kthread_create(kthread_worker_fn, &sg_policy->worker,
				"hxgov:%d",
				cpumask_first(policy->related_cpus));
	if (IS_ERR(thread)) {
		pr_err("failed to create hxgov thread: %ld\n", PTR_ERR(thread));
		return PTR_ERR(thread);
	}

	ret = sched_setattr_nocheck(thread, &attr);
	if (ret) {
		kthread_stop(thread);
		pr_warn("%s: failed to set SCHED_DEADLINE\n", __func__);
		return ret;
	}

	sg_policy->thread = thread;
	kthread_bind_mask(thread, policy->related_cpus);
	init_irq_work(&sg_policy->irq_work, hxgov_irq_work);
	mutex_init(&sg_policy->work_lock);

	wake_up_process(thread);

	return 0;
}

static void hxgov_kthread_stop(struct hxgov_policy *sg_policy)
{
	if (sg_policy->policy->fast_switch_enabled)
		return;

	kthread_flush_worker(&sg_policy->worker);
	kthread_stop(sg_policy->thread);
	mutex_destroy(&sg_policy->work_lock);
}

static struct hxgov_tunables *hxgov_tunables_alloc(struct hxgov_policy *sg_policy)
{
	struct hxgov_tunables *tunables;

	tunables = kzalloc(sizeof(*tunables), GFP_KERNEL);
	if (tunables) {
		gov_attr_set_init(&tunables->attr_set, &sg_policy->tunables_hook);
		if (!have_governor_per_policy())
			hxgov_global_tunables = tunables;
	}
	return tunables;
}

static void hxgov_clear_global_tunables(void)
{
	if (!have_governor_per_policy())
		hxgov_global_tunables = NULL;
}

static int hxgov_init(struct cpufreq_policy *policy)
{
	struct hxgov_policy *sg_policy;
	struct hxgov_tunables *tunables;
	int ret = 0;

	if (policy->governor_data)
		return -EBUSY;

	cpufreq_enable_fast_switch(policy);

	sg_policy = hxgov_policy_alloc(policy);
	if (!sg_policy) {
		ret = -ENOMEM;
		goto disable_fast_switch;
	}

	ret = hxgov_kthread_create(sg_policy);
	if (ret)
		goto free_sg_policy;

	mutex_lock(&hxgov_global_tunables_lock);

	if (hxgov_global_tunables) {
		if (WARN_ON(have_governor_per_policy())) {
			ret = -EINVAL;
			goto stop_kthread;
		}
		policy->governor_data = sg_policy;
		sg_policy->tunables = hxgov_global_tunables;

		gov_attr_set_get(&hxgov_global_tunables->attr_set, &sg_policy->tunables_hook);
		goto out;
	}

	tunables = hxgov_tunables_alloc(sg_policy);
	if (!tunables) {
		ret = -ENOMEM;
		goto stop_kthread;
	}

	hxgov_restore_tunables(tunables, policy);

	policy->governor_data = sg_policy;
	sg_policy->tunables = tunables;

	ret = kobject_init_and_add(&tunables->attr_set.kobj, &hxgov_tunables_ktype,
				   get_governor_parent_kobj(policy), "%s",
				   helix_gov.name);
	if (ret)
		goto fail;

out:
	mutex_unlock(&hxgov_global_tunables_lock);
	return 0;

fail:
	kobject_put(&tunables->attr_set.kobj);
	policy->governor_data = NULL;
	hxgov_clear_global_tunables();

stop_kthread:
	hxgov_kthread_stop(sg_policy);
	mutex_unlock(&hxgov_global_tunables_lock);

free_sg_policy:
	hxgov_policy_free(sg_policy);

disable_fast_switch:
	cpufreq_disable_fast_switch(policy);

	pr_err("hxgov initialization failed (error %d)\n", ret);
	return ret;
}

static void hxgov_exit(struct cpufreq_policy *policy)
{
	struct hxgov_policy *sg_policy = policy->governor_data;
	struct hxgov_tunables *tunables = sg_policy->tunables;
	unsigned int count;

	mutex_lock(&hxgov_global_tunables_lock);

	hxgov_store_tunables(tunables, policy);
	count = gov_attr_set_put(&tunables->attr_set, &sg_policy->tunables_hook);
	policy->governor_data = NULL;
	if (!count)
		hxgov_clear_global_tunables();

	mutex_unlock(&hxgov_global_tunables_lock);

	hxgov_kthread_stop(sg_policy);
	hxgov_policy_free(sg_policy);
	cpufreq_disable_fast_switch(policy);
}

static int hxgov_start(struct cpufreq_policy *policy)
{
	struct hxgov_policy *sg_policy = policy->governor_data;
	void (*uu)(struct update_util_data *data, u64 time, unsigned int flags);
	unsigned int cpu;

	sg_policy->em_knee_freq		= hxgov_em_knee_freq(sg_policy);
	sg_policy->up_rate_delay_ns	= sg_policy->tunables->up_rate_limit_us * NSEC_PER_USEC;
	sg_policy->down_rate_delay_ns	= sg_policy->tunables->down_rate_limit_us * NSEC_PER_USEC;
	hxgov_update_min_rate_limit_ns(sg_policy);
	sg_policy->last_freq_update_time = 0;
	sg_policy->last_busy_time	= 0;
	sg_policy->next_freq		= 0;
	sg_policy->last_freq		= policy->cur;
	sg_policy->last_freq2		= 0;
	sg_policy->oscillation_score	= 0;
	sg_policy->idle_exit_boost	= false;
	sg_policy->uclamp_boosted	= false;
	sg_policy->bg_capped		= false;
	sg_policy->thermal_throttled	= false;
	sg_policy->work_in_progress	= false;
	sg_policy->limits_changed	= false;
	sg_policy->cached_raw_freq	= 0;

	sg_policy->need_freq_update = cpufreq_driver_test_flags(CPUFREQ_NEED_UPDATE_LIMITS);

	for_each_cpu(cpu, policy->cpus) {
		struct hxgov_cpu *sg_cpu = &per_cpu(hxgov_cpu, cpu);

		memset(sg_cpu, 0, sizeof(*sg_cpu));
		sg_cpu->cpu		= cpu;
		sg_cpu->sg_policy	= sg_policy;
	}

	if (policy_is_shared(policy))
		uu = hxgov_update_shared;
	else
		uu = hxgov_update_single_freq;

	for_each_cpu(cpu, policy->cpus) {
		struct hxgov_cpu *sg_cpu = &per_cpu(hxgov_cpu, cpu);

		cpufreq_add_update_util_hook(cpu, &sg_cpu->update_util, uu);
	}
	return 0;
}

static void hxgov_stop(struct cpufreq_policy *policy)
{
	struct hxgov_policy *sg_policy = policy->governor_data;
	unsigned int cpu;

	for_each_cpu(cpu, policy->cpus)
		cpufreq_remove_update_util_hook(cpu);

	synchronize_rcu();

	if (!policy->fast_switch_enabled) {
		irq_work_sync(&sg_policy->irq_work);
		kthread_cancel_work_sync(&sg_policy->work);
	}
}

static void hxgov_limits(struct cpufreq_policy *policy)
{
	struct hxgov_policy *sg_policy = policy->governor_data;

	if (!policy->fast_switch_enabled) {
		mutex_lock(&sg_policy->work_lock);
		cpufreq_policy_apply_limits(policy);
		mutex_unlock(&sg_policy->work_lock);
	}

	smp_wmb();
	WRITE_ONCE(sg_policy->limits_changed, true);
}

static struct cpufreq_governor helix_gov = {
	.name		= "helix",
	.owner		= THIS_MODULE,
	.flags		= CPUFREQ_GOV_DYNAMIC_SWITCHING,
	.init		= hxgov_init,
	.exit		= hxgov_exit,
	.start		= hxgov_start,
	.stop		= hxgov_stop,
	.limits		= hxgov_limits,
};

#ifdef CONFIG_CPU_FREQ_DEFAULT_GOV_HELIX
struct cpufreq_governor *cpufreq_default_governor(void)
{
	return &helix_gov;
}
#endif

cpufreq_governor_init(helix_gov);
