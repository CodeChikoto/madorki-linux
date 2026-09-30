// SPDX-License-Identifier: GPL-2.0-only
/*
 *  linux/mm/vmstat.c
 *
 *  Manages VM statistics
 *  Copyright (C) 1991, 1992, 1993, 1994  Linus Torvalds
 *
 *  zoned VM statistics
 *  Copyright (C) 2006 Silicon Graphics, Inc.,
 *		Christoph Lameter <christoph@lameter.com>
 *  Copyright (C) 2008-2014 Christoph Lameter
 */
#include <linux/fs.h>
#include <linux/mm.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/cpu.h>
#include <linux/cpumask.h>
#include <linux/vmstat.h>
#include <linux/proc_fs.h>
#include <linux/rbtree.h>
#include <linux/seq_file.h>
#include <linux/debugfs.h>
#include <linux/sched.h>
#include <linux/math64.h>
#include <linux/writeback.h>
#include <linux/compaction.h>
#include <linux/mm_inline.h>
#include <linux/sched/isolation.h>
#include <linux/uaccess.h>

#include "internal.h"

#ifdef CONFIG_NUMA
int sysctl_vm_numa_stat = ENABLE_NUMA_STAT;

/* zero numa counters within a zone */
static void zero_zone_numa_counters(struct zone *zone)
{
	int item, cpu;

	for (item = 0; item < NR_VM_NUMA_EVENT_ITEMS; item++) {
		atomic_long_set(&zone->vm_numa_event[item], 0);
		for_each_online_cpu(cpu) {
			per_cpu_ptr(zone->per_cpu_zonestats, cpu)->vm_numa_event[item]
						= 0;
		}
	}
}

/* zero numa counters of all the populated zones */
static void zero_zones_numa_counters(void)
{
	struct zone *zone;

	for_each_populated_zone(zone)
		zero_zone_numa_counters(zone);
}

/* zero global numa counters */
static void zero_global_numa_counters(void)
{
	int item;

	for (item = 0; item < NR_VM_NUMA_EVENT_ITEMS; item++)
		atomic_long_set(&vm_numa_event[item], 0);
}

static void invalid_numa_statistics(void)
{
	zero_zones_numa_counters();
	zero_global_numa_counters();
}

static DEFINE_MUTEX(vm_numa_stat_lock);

int sysctl_vm_numa_stat_handler(const struct ctl_table *table, int write,
		void *buffer, size_t *length, loff_t *ppos)
{
	int ret, oldval;

	mutex_lock(&vm_numa_stat_lock);
	if (write)
		oldval = sysctl_vm_numa_stat;
	ret = proc_dointvec_minmax(table, write, buffer, length, ppos);
	if (ret || !write)
		goto out;

	if (oldval == sysctl_vm_numa_stat)
		goto out;
	else if (sysctl_vm_numa_stat == ENABLE_NUMA_STAT) {
		static_branch_enable(&vm_numa_stat_key);
		pr_info("enable numa statistics\n");
	} else {
		static_branch_disable(&vm_numa_stat_key);
		invalid_numa_statistics();
		pr_info("disable numa statistics, and clear numa counters\n");
	}

out:
	mutex_unlock(&vm_numa_stat_lock);
	return ret;
}
#endif

#ifdef CONFIG_VM_EVENT_COUNTERS
DEFINE_PER_CPU(struct vm_event_state, vm_event_states) = {{0}};
EXPORT_PER_CPU_SYMBOL(vm_event_states);

static void sum_vm_events(unsigned long *ret)
{
	int cpu;
	int i;

	memset(ret, 0, NR_VM_EVENT_ITEMS * sizeof(unsigned long));

	for_each_online_cpu(cpu) {
		struct vm_event_state *this = &per_cpu(vm_event_states, cpu);

		for (i = 0; i < NR_VM_EVENT_ITEMS; i++)
			ret[i] += this->event[i];
	}
}

/*
 * Accumulate the vm event counters across all CPUs.
 * The result is unavoidably approximate - it can change
 * during and after execution of this function.
*/
void all_vm_events(unsigned long *ret)
{
	cpus_read_lock();
	sum_vm_events(ret);
	cpus_read_unlock();
}
EXPORT_SYMBOL_GPL(all_vm_events);

/*
 * Fold the foreign cpu events into our own.
 *
 * This is adding to the events on one processor
 * but keeps the global counts constant.
 */
void vm_events_fold_cpu(int cpu)
{
	struct vm_event_state *fold_state = &per_cpu(vm_event_states, cpu);
	int i;

	for (i = 0; i < NR_VM_EVENT_ITEMS; i++) {
		count_vm_events(i, fold_state->event[i]);
		fold_state->event[i] = 0;
	}
}

#endif /* CONFIG_VM_EVENT_COUNTERS */

/*
 * Manage combined zone based / global counters
 *
 * vm_stat contains the global counters
 */
atomic_long_t vm_zone_stat[NR_VM_ZONE_STAT_ITEMS] __cacheline_aligned_in_smp;
atomic_long_t vm_node_stat[NR_VM_NODE_STAT_ITEMS] __cacheline_aligned_in_smp;
atomic_long_t vm_numa_event[NR_VM_NUMA_EVENT_ITEMS] __cacheline_aligned_in_smp;
EXPORT_SYMBOL(vm_zone_stat);
EXPORT_SYMBOL(vm_node_stat);

#ifdef CONFIG_NUMA
static void fold_vm_zone_numa_events(struct zone *zone)
{
	unsigned long zone_numa_events[NR_VM_NUMA_EVENT_ITEMS] = { 0, };
	int cpu;
	enum numa_stat_item item;

	for_each_online_cpu(cpu) {
		struct per_cpu_zonestat *pzstats;

		pzstats = per_cpu_ptr(zone->per_cpu_zonestats, cpu);
		for (item = 0; item < NR_VM_NUMA_EVENT_ITEMS; item++)
			zone_numa_events[item] += xchg(&pzstats->vm_numa_event[item], 0);
	}

	for (item = 0; item < NR_VM_NUMA_EVENT_ITEMS; item++)
		zone_numa_event_add(zone_numa_events[item], zone, item);
}

void fold_vm_numa_events(void)
{
	struct zone *zone;

	for_each_populated_zone(zone)
		fold_vm_zone_numa_events(zone);
}
#endif

#ifdef CONFIG_SMP

int calculate_pressure_threshold(struct zone *zone)
{
	int threshold;
	int watermark_distance;

	/*
	 * As vmstats are not up to date, there is drift between the estimated
	 * and real values. For high thresholds and a high number of CPUs, it
	 * is possible for the min watermark to be breached while the estimated
	 * value looks fine. The pressure threshold is a reduced value such
	 * that even the maximum amount of drift will not accidentally breach
	 * the min watermark
	 */
	watermark_distance = low_wmark_pages(zone) - min_wmark_pages(zone);
	threshold = max(1, (int)(watermark_distance / num_online_cpus()));

	/*
	 * Maximum threshold is 125
	 */
	threshold = min(125, threshold);

	return threshold;
}

int calculate_normal_threshold(struct zone *zone)
{
	int threshold;
	int mem;	/* memory in 128 MB units */

	/*
	 * The threshold scales with the number of processors and the amount
	 * of memory per zone. More memory means that we can defer updates for
	 * longer, more processors could lead to more contention.
 	 * fls() is used to have a cheap way of logarithmic scaling.
	 *
	 * Some sample thresholds:
	 *
	 * Threshold	Processors	(fls)	Zonesize	fls(mem)+1
	 * ------------------------------------------------------------------
	 * 8		1		1	0.9-1 GB	4
	 * 16		2		2	0.9-1 GB	4
	 * 20 		2		2	1-2 GB		5
	 * 24		2		2	2-4 GB		6
	 * 28		2		2	4-8 GB		7
	 * 32		2		2	8-16 GB		8
	 * 4		2		2	<128M		1
	 * 30		4		3	2-4 GB		5
	 * 48		4		3	8-16 GB		8
	 * 32		8		4	1-2 GB		4
	 * 32		8		4	0.9-1GB		4
	 * 10		16		5	<128M		1
	 * 40		16		5	900M		4
	 * 70		64		7	2-4 GB		5
	 * 84		64		7	4-8 GB		6
	 * 108		512		9	4-8 GB		6
	 * 125		1024		10	8-16 GB		8
	 * 125		1024		10	16-32 GB	9
	 */

	mem = zone_managed_pages(zone) >> (27 - PAGE_SHIFT);

	threshold = 2 * fls(num_online_cpus()) * (1 + fls(mem));

	/*
	 * Maximum threshold is 125
	 */
	threshold = min(125, threshold);

	return threshold;
}

/*
 * Refresh the thresholds for each zone.
 */
void refresh_zone_stat_thresholds(void)
{
	struct pglist_data *pgdat;
	struct zone *zone;
	int cpu;
	int threshold;

	/* Zero current pgdat thresholds */
	for_each_online_pgdat(pgdat) {
		for_each_online_cpu(cpu) {
			per_cpu_ptr(pgdat->per_cpu_nodestats, cpu)->stat_threshold = 0;
		}
	}

	for_each_populated_zone(zone) {
		struct pglist_data *pgdat = zone->zone_pgdat;
		unsigned long max_drift, tolerate_drift;

		threshold = calculate_normal_threshold(zone);

		for_each_online_cpu(cpu) {
			int pgdat_threshold;

			per_cpu_ptr(zone->per_cpu_zonestats, cpu)->stat_threshold
							= threshold;

			/* Base nodestat threshold on the largest populated zone. */
			pgdat_threshold = per_cpu_ptr(pgdat->per_cpu_nodestats, cpu)->stat_threshold;
			per_cpu_ptr(pgdat->per_cpu_nodestats, cpu)->stat_threshold
				= max(threshold, pgdat_threshold);
		}

		/*
		 * Only set percpu_drift_mark if there is a danger that
		 * NR_FREE_PAGES reports the low watermark is ok when in fact
		 * the min watermark could be breached by an allocation
		 */
		tolerate_drift = low_wmark_pages(zone) - min_wmark_pages(zone);
		max_drift = num_online_cpus() * threshold;
		if (max_drift > tolerate_drift)
			zone->percpu_drift_mark = high_wmark_pages(zone) +
					max_drift;
	}
}

void set_pgdat_percpu_threshold(pg_data_t *pgdat,
				int (*calculate_pressure)(struct zone *))
{
	struct zone *zone;
	int cpu;
	int threshold;
	int i;

	for (i = 0; i < pgdat->nr_zones; i++) {
		zone = &pgdat->node_zones[i];
		if (!zone->percpu_drift_mark)
			continue;

		threshold = (*calculate_pressure)(zone);
		for_each_online_cpu(cpu)
			per_cpu_ptr(zone->per_cpu_zonestats, cpu)->stat_threshold
							= threshold;
	}
}

/*
 * For use when we know that interrupts are disabled,
 * or when we know that preemption is disabled and that
 * particular counter cannot be updated from interrupt context.
 */
void __mod_zone_page_state(struct zone *zone, enum zone_stat_item item,
			   long delta)
{
	struct per_cpu_zonestat __percpu *pcp = zone->per_cpu_zonestats;
	s8 __percpu *p = pcp->vm_stat_diff + item;
	long x;
	long t;

	/*
	 * Accurate vmstat updates require a RMW. On !PREEMPT_RT kernels,
	 * atomicity is provided by IRQs being disabled -- either explicitly
	 * or via local_lock_irq. On PREEMPT_RT, local_lock_irq only disables
	 * CPU migrations and preemption potentially corrupts a counter so
	 * disable preemption.
	 */
	preempt_disable_nested();

	x = delta + __this_cpu_read(*p);

	t = __this_cpu_read(pcp->stat_threshold);

	if (unlikely(abs(x) > t)) {
		zone_page_state_add(x, zone, item);
		x = 0;
	}
	__this_cpu_write(*p, x);

	preempt_enable_nested();
}
EXPORT_SYMBOL(__mod_zone_page_state);

void __mod_node_page_state(struct pglist_data *pgdat, enum node_stat_item item,
				long delta)
{
	struct per_cpu_nodestat __percpu *pcp = pgdat->per_cpu_nodestats;
	s8 __percpu *p = pcp->vm_node_stat_diff + item;
	long x;
	long t;

	if (vmstat_item_in_bytes(item)) {
		/*
		 * Only cgroups use subpage accounting right now; at
		 * the global level, these items still change in
		 * multiples of whole pages. Store them as pages
		 * internally to keep the per-cpu counters compact.
		 */
		VM_WARN_ON_ONCE(delta & (PAGE_SIZE - 1));
		delta >>= PAGE_SHIFT;
	}

	/* See __mod_node_page_state */
	preempt_disable_nested();

	x = delta + __this_cpu_read(*p);

	t = __this_cpu_read(pcp->stat_threshold);

	if (unlikely(abs(x) > t)) {
		node_page_state_add(x, pgdat, item);
		x = 0;
	}
	__this_cpu_write(*p, x);

	preempt_enable_nested();
}
EXPORT_SYMBOL(__mod_node_page_state);

/*
 * Optimized increment and decrement functions.
 *
 * These are only for a single page and therefore can take a struct page *
 * argument instead of struct zone *. This allows the inclusion of the code
 * generated for page_zone(page) into the optimized functions.
 *
 * No overflow check is necessary and therefore the differential can be
 * incremented or decremented in place which may allow the compilers to
 * generate better code.
 * The increment or decrement is known and therefore one boundary check can
 * be omitted.
 *
 * NOTE: These functions are very performance sensitive. Change only
 * with care.
 *
 * Some processors have inc/dec instructions that are atomic vs an interrupt.
 * However, the code must first determine the differential location in a zone
 * based on the processor number and then inc/dec the counter. There is no
 * guarantee without disabling preemption that the processor will not change
 * in between and therefore the atomicity vs. interrupt cannot be exploited
 * in a useful way here.
 */
void __inc_zone_state(struct zone *zone, enum zone_stat_item item)
{
	struct per_cpu_zonestat __percpu *pcp = zone->per_cpu_zonestats;
	s8 __percpu *p = pcp->vm_stat_diff + item;
	s8 v, t;

	/* See __mod_node_page_state */
	preempt_disable_nested();

	v = __this_cpu_inc_return(*p);
	t = __this_cpu_read(pcp->stat_threshold);
	if (unlikely(v > t)) {
		s8 overstep = t >> 1;

		zone_page_state_add(v + overstep, zone, item);
		__this_cpu_write(*p, -overstep);
	}

	preempt_enable_nested();
}

void __inc_node_state(struct pglist_data *pgdat, enum node_stat_item item)
{
	struct per_cpu_nodestat __percpu *pcp = pgdat->per_cpu_nodestats;
	s8 __percpu *p = pcp->vm_node_stat_diff + item;
	s8 v, t;

	VM_WARN_ON_ONCE(vmstat_item_in_bytes(item));

	/* See __mod_node_page_state */
	preempt_disable_nested();

	v = __this_cpu_inc_return(*p);
	t = __this_cpu_read(pcp->stat_threshold);
	if (unlikely(v > t)) {
		s8 overstep = t >> 1;

		node_page_state_add(v + overstep, pgdat, item);
		__this_cpu_write(*p, -overstep);
	}

	preempt_enable_nested();
}

void __inc_zone_page_state(struct page *page, enum zone_stat_item item)
{
	__inc_zone_state(page_zone(page), item);
}
EXPORT_SYMBOL(__inc_zone_page_state);

void __inc_node_page_state(struct page *page, enum node_stat_item item)
{
	__inc_node_state(page_pgdat(page), item);
}
EXPORT_SYMBOL(__inc_node_page_state);

void __dec_zone_state(struct zone *zone, enum zone_stat_item item)
{
	struct per_cpu_zonestat __percpu *pcp = zone->per_cpu_zonestats;
	s8 __percpu *p = pcp->vm_stat_diff + item;
	s8 v, t;

	/* See __mod_node_page_state */
	preempt_disable_nested();

	v = __this_cpu_dec_return(*p);
	t = __this_cpu_read(pcp->stat_threshold);
	if (unlikely(v < - t)) {
		s8 overstep = t >> 1;

		zone_page_state_add(v - overstep, zone, item);
		__this_cpu_write(*p, overstep);
	}

	preempt_enable_nested();
}

void __dec_node_state(struct pglist_data *pgdat, enum node_stat_item item)
{
	struct per_cpu_nodestat __percpu *pcp = pgdat->per_cpu_nodestats;
	s8 __percpu *p = pcp->vm_node_stat_diff + item;
	s8 v, t;

	VM_WARN_ON_ONCE(vmstat_item_in_bytes(item));

	/* See __mod_node_page_state */
	preempt_disable_nested();

	v = __this_cpu_dec_return(*p);
	t = __this_cpu_read(pcp->stat_threshold);
	if (unlikely(v < - t)) {
		s8 overstep = t >> 1;

		node_page_state_add(v - overstep, pgdat, item);
		__this_cpu_write(*p, overstep);
	}

	preempt_enable_nested();
}

void __dec_zone_page_state(struct page *page, enum zone_stat_item item)
{
	__dec_zone_state(page_zone(page), item);
}
EXPORT_SYMBOL(__dec_zone_page_state);

void __dec_node_page_state(struct page *page, enum node_stat_item item)
{
	__dec_node_state(page_pgdat(page), item);
}
EXPORT_SYMBOL(__dec_node_page_state);

#ifdef CONFIG_HAVE_CMPXCHG_LOCAL
/*
 * If we have cmpxchg_local support then we do not need to incur the overhead
 * that comes with local_irq_save/restore if we use this_cpu_cmpxchg.
 *
 * mod_state() modifies the zone counter state through atomic per cpu
 * operations.
 *
 * Overstep mode specifies how overstep should handled:
 *     0       No overstepping
 *     1       Overstepping half of threshold
 *     -1      Overstepping minus half of threshold
*/
static inline void mod_zone_state(struct zone *zone,
       enum zone_stat_item item, long delta, int overstep_mode)
{
	struct per_cpu_zonestat __percpu *pcp = zone->per_cpu_zonestats;
	s8 __percpu *p = pcp->vm_stat_diff + item;
	long n, t, z;
	s8 o;

	o = this_cpu_read(*p);
	do {
		z = 0;  /* overflow to zone counters */

		/*
		 * The fetching of the stat_threshold is racy. We may apply
		 * a counter threshold to the wrong the cpu if we get
		 * rescheduled while executing here. However, the next
		 * counter update will apply the threshold again and
		 * therefore bring the counter under the threshold again.
		 *
		 * Most of the time the thresholds are the same anyways
		 * for all cpus in a zone.
		 */
		t = this_cpu_read(pcp->stat_threshold);

		n = delta + (long)o;

		if (abs(n) > t) {
			int os = overstep_mode * (t >> 1) ;

			/* Overflow must be added to zone counters */
			z = n + os;
			n = -os;
		}
	} while (!this_cpu_try_cmpxchg(*p, &o, n));

	if (z)
		zone_page_state_add(z, zone, item);
}

void mod_zone_page_state(struct zone *zone, enum zone_stat_item item,
			 long delta)
{
	mod_zone_state(zone, item, delta, 0);
}
EXPORT_SYMBOL(mod_zone_page_state);

void inc_zone_page_state(struct page *page, enum zone_stat_item item)
{
	mod_zone_state(page_zone(page), item, 1, 1);
}
EXPORT_SYMBOL(inc_zone_page_state);

void dec_zone_page_state(struct page *page, enum zone_stat_item item)
{
	mod_zone_state(page_zone(page), item, -1, -1);
}
EXPORT_SYMBOL(dec_zone_page_state);

static inline void mod_node_state(struct pglist_data *pgdat,
       enum node_stat_item item, int delta, int overstep_mode)
{
	struct per_cpu_nodestat __percpu *pcp = pgdat->per_cpu_nodestats;
	s8 __percpu *p = pcp->vm_node_stat_diff + item;
	long n, t, z;
	s8 o;

	if (vmstat_item_in_bytes(item)) {
		/*
		 * Only cgroups use subpage accounting right now; at
		 * the global level, these items still change in
		 * multiples of whole pages. Store them as pages
		 * internally to keep the per-cpu counters compact.
		 */
		VM_WARN_ON_ONCE(delta & (PAGE_SIZE - 1));
		delta >>= PAGE_SHIFT;
	}

	o = this_cpu_read(*p);
	do {
		z = 0;  /* overflow to node counters */

		/*
		 * The fetching of the stat_threshold is racy. We may apply
		 * a counter threshold to the wrong the cpu if we get
		 * rescheduled while executing here. However, the next
		 * counter update will apply the threshold again and
		 * therefore bring the counter under the threshold again.
		 *
		 * Most of the time the thresholds are the same anyways
		 * for all cpus in a node.
		 */
		t = this_cpu_read(pcp->stat_threshold);

		n = delta + (long)o;

		if (abs(n) > t) {
			int os = overstep_mode * (t >> 1) ;

			/* Overflow must be added to node counters */
			z = n + os;
			n = -os;
		}
	} while (!this_cpu_try_cmpxchg(*p, &o, n));

	if (z)
		node_page_state_add(z, pgdat, item);
}

void mod_node_page_state(struct pglist_data *pgdat, enum node_stat_item item,
					long delta)
{
	mod_node_state(pgdat, item, delta, 0);
}
EXPORT_SYMBOL(mod_node_page_state);

void inc_node_state(struct pglist_data *pgdat, enum node_stat_item item)
{
	mod_node_state(pgdat, item, 1, 1);
}

void inc_node_page_state(struct page *page, enum node_stat_item item)
{
	mod_node_state(page_pgdat(page), item, 1, 1);
}
EXPORT_SYMBOL(inc_node_page_state);

void dec_node_page_state(struct page *page, enum node_stat_item item)
{
	mod_node_state(page_pgdat(page), item, -1, -1);
}
EXPORT_SYMBOL(dec_node_page_state);
#else
/*
 * Use interrupt disable to serialize counter updates
 */
void mod_zone_page_state(struct zone *zone, enum zone_stat_item item,
			 long delta)
{
	unsigned long flags;

	local_irq_save(flags);
	__mod_zone_page_state(zone, item, delta);
	local_irq_restore(flags);
}
EXPORT_SYMBOL(mod_zone_page_state);

void inc_zone_page_state(struct page *page, enum zone_stat_item item)
{
	unsigned long flags;
	struct zone *zone;

	zone = page_zone(page);
	local_irq_save(flags);
	__inc_zone_state(zone, item);
	local_irq_restore(flags);
}
EXPORT_SYMBOL(inc_zone_page_state);

void dec_zone_page_state(struct page *page, enum zone_stat_item item)
{
	unsigned long flags;

	local_irq_save(flags);
	__dec_zone_page_state(page, item);
	local_irq_restore(flags);
}
EXPORT_SYMBOL(dec_zone_page_state);

void inc_node_state(struct pglist_data *pgdat, enum node_stat_item item)
{
	unsigned long flags;

	local_irq_save(flags);
	__inc_node_state(pgdat, item);
	local_irq_restore(flags);
}
EXPORT_SYMBOL(inc_node_state);

void mod_node_page_state(struct pglist_data *pgdat, enum node_stat_item item,
					long delta)
{
	unsigned long flags;

	local_irq_save(flags);
	__mod_node_page_state(pgdat, item, delta);
	local_irq_restore(flags);
}
EXPORT_SYMBOL(mod_node_page_state);

void inc_node_page_state(struct page *page, enum node_stat_item item)
{
	unsigned long flags;
	struct pglist_data *pgdat;

	pgdat = page_pgdat(page);
	local_irq_save(flags);
	__inc_node_state(pgdat, item);
	local_irq_restore(flags);
}
EXPORT_SYMBOL(inc_node_page_state);

void dec_node_page_state(struct page *page, enum node_stat_item item)
{
	unsigned long flags;

	local_irq_save(flags);
	__dec_node_page_state(page, item);
	local_irq_restore(flags);
}
EXPORT_SYMBOL(dec_node_page_state);
#endif

/*
 * Fold a differential into the global counters.
 * Returns the number of counters updated.
 */
static int fold_diff(int *zone_diff, int *node_diff)
{
	int i;
	int changes = 0;

	for (i = 0; i < NR_VM_ZONE_STAT_ITEMS; i++)
		if (zone_diff[i]) {
			atomic_long_add(zone_diff[i], &vm_zone_stat[i]);
			changes++;
	}

	for (i = 0; i < NR_VM_NODE_STAT_ITEMS; i++)
		if (node_diff[i]) {
			atomic_long_add(node_diff[i], &vm_node_stat[i]);
			changes++;
	}
	return changes;
}

/*
 * Update the zone counters for the current cpu.
 *
 * Note that refresh_cpu_vm_stats strives to only access
 * node local memory. The per cpu pagesets on remote zones are placed
 * in the memory local to the processor using that pageset. So the
 * loop over all zones will access a series of cachelines local to
 * the processor.
 *
 * The call to zone_page_state_add updates the cachelines with the
 * statistics in the remote zone struct as well as the global cachelines
 * with the global counters. These could cause remote node cache line
 * bouncing and will have to be only done when necessary.
 *
 * The function returns the number of global counters updated.
 */
static int refresh_cpu_vm_stats(bool do_pagesets)
{
	struct pglist_data *pgdat;
	struct zone *zone;
	int i;
	int global_zone_diff[NR_VM_ZONE_STAT_ITEMS] = { 0, };
	int global_node_diff[NR_VM_NODE_STAT_ITEMS] = { 0, };
	int changes = 0;

	for_each_populated_zone(zone) {
		struct per_cpu_zonestat __percpu *pzstats = zone->per_cpu_zonestats;
		struct per_cpu_pages __percpu *pcp = zone->per_cpu_pageset;

		for (i = 0; i < NR_VM_ZONE_STAT_ITEMS; i++) {
			int v;

			v = this_cpu_xchg(pzstats->vm_stat_diff[i], 0);
			if (v) {

				atomic_long_add(v, &zone->vm_stat[i]);
				global_zone_diff[i] += v;
#ifdef CONFIG_NUMA
				/* 3 seconds idle till flush */
				__this_cpu_write(pcp->expire, 3);
#endif
			}
		}

		if (do_pagesets) {
			cond_resched();

			changes += decay_pcp_high(zone, this_cpu_ptr(pcp));
#ifdef CONFIG_NUMA
			/*
			 * Deal with draining the remote pageset of this
			 * processor
			 *
			 * Check if there are pages remaining in this pageset
			 * if not then there is nothing to expire.
			 */
			if (!__this_cpu_read(pcp->expire) ||
			       !__this_cpu_read(pcp->count))
				continue;

			/*
			 * We never drain zones local to this processor.
			 */
			if (zone_to_nid(zone) == numa_node_id()) {
				__this_cpu_write(pcp->expire, 0);
				continue;
			}

			if (__this_cpu_dec_return(pcp->expire)) {
				changes++;
				continue;
			}

			if (__this_cpu_read(pcp->count)) {
				drain_zone_pages(zone, this_cpu_ptr(pcp));
				changes++;
			}
#endif
		}
	}

	for_each_online_pgdat(pgdat) {
		struct per_cpu_nodestat __percpu *p = pgdat->per_cpu_nodestats;

		for (i = 0; i < NR_VM_NODE_STAT_ITEMS; i++) {
			int v;

			v = this_cpu_xchg(p->vm_node_stat_diff[i], 0);
			if (v) {
				atomic_long_add(v, &pgdat->vm_stat[i]);
				global_node_diff[i] += v;
			}
		}
	}

	changes += fold_diff(global_zone_diff, global_node_diff);
	return changes;
}

/*
 * Fold the data for an offline cpu into the global array.
 * There cannot be any access by the offline cpu and therefore
 * synchronization is simplified.
 */
void cpu_vm_stats_fold(int cpu)
{
	struct pglist_data *pgdat;
	struct zone *zone;
	int i;
	int global_zone_diff[NR_VM_ZONE_STAT_ITEMS] = { 0, };
	int global_node_diff[NR_VM_NODE_STAT_ITEMS] = { 0, };

	for_each_populated_zone(zone) {
		struct per_cpu_zonestat *pzstats;

		pzstats = per_cpu_ptr(zone->per_cpu_zonestats, cpu);

		for (i = 0; i < NR_VM_ZONE_STAT_ITEMS; i++) {
			if (pzstats->vm_stat_diff[i]) {
				int v;

				v = pzstats->vm_stat_diff[i];
				pzstats->vm_stat_diff[i] = 0;
				atomic_long_add(v, &zone->vm_stat[i]);
				global_zone_diff[i] += v;
			}
		}
#ifdef CONFIG_NUMA
		for (i = 0; i < NR_VM_NUMA_EVENT_ITEMS; i++) {
			if (pzstats->vm_numa_event[i]) {
				unsigned long v;

				v = pzstats->vm_numa_event[i];
				pzstats->vm_numa_event[i] = 0;
				zone_numa_event_add(v, zone, i);
			}
		}
#endif
	}

	for_each_online_pgdat(pgdat) {
		struct per_cpu_nodestat *p;

		p = per_cpu_ptr(pgdat->per_cpu_nodestats, cpu);

		for (i = 0; i < NR_VM_NODE_STAT_ITEMS; i++)
			if (p->vm_node_stat_diff[i]) {
				int v;

				v = p->vm_node_stat_diff[i];
				p->vm_node_stat_diff[i] = 0;
				atomic_long_add(v, &pgdat->vm_stat[i]);
				global_node_diff[i] += v;
			}
	}

	fold_diff(global_zone_diff, global_node_diff);
}

/*
 * this is only called if !populated_zone(zone), which implies no other users of
 * pset->vm_stat_diff[] exist.
 */
void drain_zonestat(struct zone *zone, struct per_cpu_zonestat *pzstats)
{
	unsigned long v;
	int i;

	for (i = 0; i < NR_VM_ZONE_STAT_ITEMS; i++) {
		if (pzstats->vm_stat_diff[i]) {
			v = pzstats->vm_stat_diff[i];
			pzstats->vm_stat_diff[i] = 0;
			zone_page_state_add(v, zone, i);
		}
	}

#ifdef CONFIG_NUMA
	for (i = 0; i < NR_VM_NUMA_EVENT_ITEMS; i++) {
		if (pzstats->vm_numa_event[i]) {
			v = pzstats->vm_numa_event[i];
			pzstats->vm_numa_event[i] = 0;
			zone_numa_event_add(v, zone, i);
		}
	}
#endif
}
#endif

#ifdef CONFIG_NUMA
/*
 * Determine the per node value of a stat item. This function
 * is called frequently in a NUMA machine, so try to be as
 * frugal as possible.
 */
unsigned long sum_zone_node_page_state(int node,
				 enum zone_stat_item item)
{
	struct zone *zones = NODE_DATA(node)->node_zones;
	int i;
	unsigned long count = 0;

	for (i = 0; i < MAX_NR_ZONES; i++)
		count += zone_page_state(zones + i, item);

	return count;
}

/* Determine the per node value of a numa stat item. */
unsigned long sum_zone_numa_event_state(int node,
				 enum numa_stat_item item)
{
	struct zone *zones = NODE_DATA(node)->node_zones;
	unsigned long count = 0;
	int i;

	for (i = 0; i < MAX_NR_ZONES; i++)
		count += zone_numa_event_state(zones + i, item);

	return count;
}

/*
 * Determine the per node value of a stat item.
 */
unsigned long node_page_state_pages(struct pglist_data *pgdat,
				    enum node_stat_item item)
{
	long x = atomic_long_read(&pgdat->vm_stat[item]);
#ifdef CONFIG_SMP
	if (x < 0)
		x = 0;
#endif
	return x;
}

unsigned long node_page_state(struct pglist_data *pgdat,
			      enum node_stat_item item)
{
	VM_WARN_ON_ONCE(vmstat_item_in_bytes(item));

	return node_page_state_pages(pgdat, item);
}
#endif

/*
 * Count number of pages "struct page" and "struct page_ext" consume.
 * nr_memmap_boot_pages: # of pages allocated by boot allocator
 * nr_memmap_pages: # of pages that were allocated by buddy allocator
 */
static atomic_long_t nr_memmap_boot_pages = ATOMIC_LONG_INIT(0);
static atomic_long_t nr_memmap_pages = ATOMIC_LONG_INIT(0);

void memmap_boot_pages_add(long delta)
{
	atomic_long_add(delta, &nr_memmap_boot_pages);
}

void memmap_pages_add(long delta)
{
	atomic_long_add(delta, &nr_memmap_pages);
}

#ifdef CONFIG_COMPACTION

struct contig_page_info {
	unsigned long free_pages;
	unsigned long free_blocks_total;
	unsigned long free_blocks_suitable;
};

/*
 * Calculate the number of free pages in a zone, how many contiguous
 * pages are free and how many are large enough to satisfy an allocation of
 * the target size. Note that this function makes no attempt to estimate
 * how many suitable free blocks there *might* be if MOVABLE pages were
 * migrated. Calculating that is possible, but expensive and can be
 * figured out from userspace
 */
static void fill_contig_page_info(struct zone *zone,
				unsigned int suitable_order,
				struct contig_page_info *info)
{
	unsigned int order;

	info->free_pages = 0;
	info->free_blocks_total = 0;
	info->free_blocks_suitable = 0;

	for (order = 0; order < NR_PAGE_ORDERS; order++) {
		unsigned long blocks;

		/*
		 * Count number of free blocks.
		 *
		 * Access to nr_free is lockless as nr_free is used only for
		 * diagnostic purposes. Use data_race to avoid KCSAN warning.
		 */
		blocks = data_race(zone->free_area[order].nr_free);
		info->free_blocks_total += blocks;

		/* Count free base pages */
		info->free_pages += blocks << order;

		/* Count the suitable free blocks */
		if (order >= suitable_order)
			info->free_blocks_suitable += blocks <<
						(order - suitable_order);
	}
}

/*
 * A fragmentation index only makes sense if an allocation of a requested
 * size would fail. If that is true, the fragmentation index indicates
 * whether external fragmentation or a lack of memory was the problem.
 * The value can be used to determine if page reclaim or compaction
 * should be used
 */
static int __fragmentation_index(unsigned int order, struct contig_page_info *info)
{
	unsigned long requested = 1UL << order;

	if (WARN_ON_ONCE(order > MAX_PAGE_ORDER))
		return 0;

	if (!info->free_blocks_total)
		return 0;

	/* Fragmentation index only makes sense when a request would fail */
	if (info->free_blocks_suitable)
		return -1000;

	/*
	 * Index is between 0 and 1 so return within 3 decimal places
	 *
	 * 0 => allocation would fail due to lack of memory
	 * 1 => allocation would fail due to fragmentation
	 */
	return 1000 - div_u64( (1000+(div_u64(info->free_pages * 1000ULL, requested))), info->free_blocks_total);
}

/*
 * Calculates external fragmentation within a zone wrt the given order.
 * It is defined as the percentage of pages found in blocks of size
 * less than 1 << order. It returns values in range [0, 100].
 */
unsigned int extfrag_for_order(struct zone *zone, unsigned int order)
{
	struct contig_page_info info;

	fill_contig_page_info(zone, order, &info);
	if (info.free_pages == 0)
		return 0;

	return div_u64((info.free_pages -
			(info.free_blocks_suitable << order)) * 100,
			info.free_pages);
}

/* Same as __fragmentation index but allocs contig_page_info on stack */
int fragmentation_index(struct zone *zone, unsigned int order)
{
	struct contig_page_info info;

	fill_contig_page_info(zone, order, &info);
	return __fragmentation_index(order, &info);
}
#endif

#if defined(CONFIG_PROC_FS) || defined(CONFIG_SYSFS) || \
    defined(CONFIG_NUMA) || defined(CONFIG_MEMCG)
#ifdef CONFIG_ZONE_DMA
#define TEXT_FOR_DMA(xx) xx "_dma",
#else
#define TEXT_FOR_DMA(xx)
#endif

#ifdef CONFIG_ZONE_DMA32
#define TEXT_FOR_DMA32(xx) xx "_dma32",
#else
#define TEXT_FOR_DMA32(xx)
#endif

#ifdef CONFIG_HIGHMEM
#define TEXT_FOR_HIGHMEM(xx) xx "_high",
#else
#define TEXT_FOR_HIGHMEM(xx)
#endif

#ifdef CONFIG_ZONE_DEVICE
#define TEXT_FOR_DEVICE(xx) xx "_device",
#else
#define TEXT_FOR_DEVICE(xx)
#endif

#define TEXTS_FOR_ZONES(xx) TEXT_FOR_DMA(xx) TEXT_FOR_DMA32(xx) xx "_normal", \
					TEXT_FOR_HIGHMEM(xx) xx "_movable", \
					TEXT_FOR_DEVICE(xx)

const char * const vmstat_text[] = {
	/* enum zone_stat_item counters */
	"nr_free_pages",
	"nr_zone_inactive_anon",
	"nr_zone_active_anon",
	"nr_zone_inactive_file",
	"nr_zone_active_file",
	"nr_zone_unevictable",
	"nr_zone_write_pending",
	"nr_mlock",
	"nr_bounce",
#if IS_ENABLED(CONFIG_ZSMALLOC)
	"nr_zspages",
#endif
	"nr_free_cma",
#ifdef CONFIG_UNACCEPTED_MEMORY
	"nr_unaccepted",
#endif

	/* enum numa_stat_item counters */
#ifdef CONFIG_NUMA
	"numa_hit",
	"numa_miss",
	"numa_foreign",
	"numa_interleave",
	"numa_local",
	"numa_other",
#endif

	/* enum node_stat_item counters */
	"nr_inactive_anon",
	"nr_active_anon",
	"nr_inactive_file",
	"nr_active_file",
	"nr_unevictable",
	"nr_slab_reclaimable",
	"nr_slab_unreclaimable",
	"nr_isolated_anon",
	"nr_isolated_file",
	"workingset_nodes",
	"workingset_refault_anon",
	"workingset_refault_file",
	"workingset_activate_anon",
	"workingset_activate_file",
	"workingset_restore_anon",
	"workingset_restore_file",
	"workingset_nodereclaim",
	"nr_anon_pages",
	"nr_mapped",
	"nr_file_pages",
	"nr_dirty",
	"nr_writeback",
	"nr_writeback_temp",
	"nr_shmem",
	"nr_shmem_hugepages",
	"nr_shmem_pmdmapped",
	"nr_file_hugepages",
	"nr_file_pmdmapped",
	"nr_anon_transparent_hugepages",
	"nr_vmscan_write",
	"nr_vmscan_immediate_reclaim",
	"nr_dirtied",
	"nr_written",
	"nr_throttled_written",
	"nr_kernel_misc_reclaimable",
	"nr_foll_pin_acquired",
	"nr_foll_pin_released",
	"nr_kernel_stack",
#if IS_ENABLED(CONFIG_SHADOW_CALL_STACK)
	"nr_shadow_call_stack",
#endif
	"nr_page_table_pages",
	"nr_sec_page_table_pages",
#ifdef CONFIG_IOMMU_SUPPORT
	"nr_iommu_pages",
#endif
#ifdef CONFIG_SWAP
	"nr_swapcached",
#endif
#ifdef CONFIG_NUMA_BALANCING
	"pgpromote_success",
	"pgpromote_candidate",
#endif
	"pgdemote_kswapd",
	"pgdemote_direct",
	"pgdemote_khugepaged",
	/* system-wide enum vm_stat_item counters */
	"nr_dirty_threshold",
	"nr_dirty_background_threshold",
	"nr_memmap_pages",
	"nr_memmap_boot_pages",

#if defined(CONFIG_VM_EVENT_COUNTERS) || defined(CONFIG_MEMCG)
	/* enum vm_event_item counters */
	"pgpgin",
	"pgpgout",
	"pswpin",
	"pswpout",

	TEXTS_FOR_ZONES("pgalloc")
	TEXTS_FOR_ZONES("allocstall")
	TEXTS_FOR_ZONES("pgskip")

	"pgfree",
	"pgactivate",
	"pgdeactivate",
	"pglazyfree",

	"pgfault",
	"pgmajfault",
	"pglazyfreed",

	"pgrefill",
	"pgreuse",
	"pgsteal_kswapd",
	"pgsteal_direct",
	"pgsteal_khugepaged",
	"pgscan_kswapd",
	"pgscan_direct",
	"pgscan_khugepaged",
	"pgscan_direct_throttle",
	"pgscan_anon",
	"pgscan_file",
	"pgsteal_anon",
	"pgsteal_file",

#ifdef CONFIG_NUMA
	"zone_reclaim_success",
	"zone_reclaim_failed",
#endif
	"pginodesteal",
	"slabs_scanned",
	"kswapd_inodesteal",
	"kswapd_low_wmark_hit_quickly",
	"kswapd_high_wmark_hit_quickly",
	"pageoutrun",

	"pgrotated",

	"drop_pagecache",
	"drop_slab",
	"oom_kill",

#ifdef CONFIG_NUMA_BALANCING
	"numa_pte_updates",
	"numa_huge_pte_updates",
	"numa_hint_faults",
	"numa_hint_faults_local",
	"numa_pages_migrated",
#endif
#ifdef CONFIG_MIGRATION
	"pgmigrate_success",
	"pgmigrate_fail",
	"thp_migration_success",
	"thp_migration_fail",
	"thp_migration_split",
#endif
#ifdef CONFIG_COMPACTION
	"compact_migrate_scanned",
	"compact_free_scanned",
	"compact_isolated",
	"compact_stall",
	"compact_fail",
	"compact_success",
	"compact_daemon_wake",
	"compact_daemon_migrate_scanned",
	"compact_daemon_free_scanned",
#endif

#ifdef CONFIG_HUGETLB_PAGE
	"htlb_buddy_alloc_success",
	"htlb_buddy_alloc_fail",
#endif
#ifdef CONFIG_CMA
	"cma_alloc_success",
	"cma_alloc_fail",
#endif
	"unevictable_pgs_culled",
	"unevictable_pgs_scanned",
	"unevictable_pgs_rescued",
	"unevictable_pgs_mlocked",
	"unevictable_pgs_munlocked",
	"unevictable_pgs_cleared",
	"unevictable_pgs_stranded",

#ifdef CONFIG_TRANSPARENT_HUGEPAGE
	"thp_fault_alloc",
	"thp_fault_fallback",
	"thp_fault_fallback_charge",
	"thp_collapse_alloc",
	"thp_collapse_alloc_failed",
	"thp_file_alloc",
	"thp_file_fallback",
	"thp_file_fallback_charge",
	"thp_file_mapped",
	"thp_split_page",
	"thp_split_page_failed",
	"thp_deferred_split_page",
	"thp_underused_split_page",
	"thp_split_pmd",
	"thp_scan_exceed_none_pte",
	"thp_scan_exceed_swap_pte",
	"thp_scan_exceed_share_pte",
#ifdef CONFIG_HAVE_ARCH_TRANSPARENT_HUGEPAGE_PUD
	"thp_split_pud",
#endif
	"thp_zero_page_alloc",
	"thp_zero_page_alloc_failed",
	"thp_swpout",
	"thp_swpout_fallback",
#endif
#ifdef CONFIG_MEMORY_BALLOON
	"balloon_inflate",
	"balloon_deflate",
#ifdef CONFIG_BALLOON_COMPACTION
	"balloon_migrate",
#endif
#endif /* CONFIG_MEMORY_BALLOON */
#ifdef CONFIG_DEBUG_TLBFLUSH
	"nr_tlb_remote_flush",
	"nr_tlb_remote_flush_received",
	"nr_tlb_local_flush_all",
	"nr_tlb_local_flush_one",
#endif /* CONFIG_DEBUG_TLBFLUSH */

#ifdef CONFIG_SWAP
	"swap_ra",
	"swap_ra_hit",
	"swpin_zero",
	"swpout_zero",
#ifdef CONFIG_KSM
	"ksm_swpin_copy",
#endif
#endif
#ifdef CONFIG_KSM
	"cow_ksm",
#endif
#ifdef CONFIG_ZSWAP
	"zswpin",
	"zswpout",
	"zswpwb",
#endif
#ifdef CONFIG_X86
	"direct_map_level2_splits",
	"direct_map_level3_splits",
#endif
#ifdef CONFIG_PER_VMA_LOCK_STATS
	"vma_lock_success",
	"vma_lock_abort",
	"vma_lock_retry",
	"vma_lock_miss",
#endif
#ifdef CONFIG_DEBUG_STACK_USAGE
	"kstack_1k",
#if THREAD_SIZE > 1024
	"kstack_2k",
#endif
#if THREAD_SIZE > 2048
	"kstack_4k",
#endif
#if THREAD_SIZE > 4096
	"kstack_8k",
#endif
#if THREAD_SIZE > 8192
	"kstack_16k",
#endif
#if THREAD_SIZE > 16384
	"kstack_32k",
#endif
#if THREAD_SIZE > 32768
	"kstack_64k",
#endif
#if THREAD_SIZE > 65536
	"kstack_rest",
#endif
#endif
#endif /* CONFIG_VM_EVENT_COUNTERS || CONFIG_MEMCG */
};
#endif /* CONFIG_PROC_FS || CONFIG_SYSFS || CONFIG_NUMA || CONFIG_MEMCG */

#if (defined(CONFIG_DEBUG_FS) && defined(CONFIG_COMPACTION)) || \
     defined(CONFIG_PROC_FS)
static void *frag_start(struct seq_file *m, loff_t *pos)
{
	pg_data_t *pgdat;
	loff_t node = *pos;

	for (pgdat = first_online_pgdat();
	     pgdat && node;
	     pgdat = next_online_pgdat(pgdat))
		--node;

	return pgdat;
}

static void *frag_next(struct seq_file *m, void *arg, loff_t *pos)
{
	pg_data_t *pgdat = (pg_data_t *)arg;

	(*pos)++;
	return next_online_pgdat(pgdat);
}

static void frag_stop(struct seq_file *m, void *arg)
{
}

/*
 * Walk zones in a node and print using a callback.
 * If @assert_populated is true, only use callback for zones that are populated.
 */
static void walk_zones_in_node(struct seq_file *m, pg_data_t *pgdat,
		bool assert_populated, bool nolock,
		void (*print)(struct seq_file *m, pg_data_t *, struct zone *))
{
	struct zone *zone;
	struct zone *node_zones = pgdat->node_zones;
	unsigned long flags;

	for (zone = node_zones; zone - node_zones < MAX_NR_ZONES; ++zone) {
		if (assert_populated && !populated_zone(zone))
			continue;

		if (!nolock)
			spin_lock_irqsave(&zone->lock, flags);
		print(m, pgdat, zone);
		if (!nolock)
			spin_unlock_irqrestore(&zone->lock, flags);
	}
}
#endif

#ifdef CONFIG_PROC_FS
static void frag_show_print(struct seq_file *m, pg_data_t *pgdat,
						struct zone *zone)
{
	int order;

	seq_printf(m, "Node %d, zone %8s ", pgdat->node_id, zone->name);
	for (order = 0; order < NR_PAGE_ORDERS; ++order)
		/*
		 * Access to nr_free is lockless as nr_free is used only for
		 * printing purposes. Use data_race to avoid KCSAN warning.
		 */
		seq_printf(m, "%6lu ", data_race(zone->free_area[order].nr_free));
	seq_putc(m, '\n');
}

/*
 * This walks the free areas for each zone.
 */
static int frag_show(struct seq_file *m, void *arg)
{
	pg_data_t *pgdat = (pg_data_t *)arg;
	walk_zones_in_node(m, pgdat, true, false, frag_show_print);
	return 0;
}

static void pagetypeinfo_showfree_print(struct seq_file *m,
					pg_data_t *pgdat, struct zone *zone)
{
	int order, mtype;

	for (mtype = 0; mtype < MIGRATE_TYPES; mtype++) {
		seq_printf(m, "Node %4d, zone %8s, type %12s ",
					pgdat->node_id,
					zone->name,
					migratetype_names[mtype]);
		for (order = 0; order < NR_PAGE_ORDERS; ++order) {
			unsigned long freecount = 0;
			struct free_area *area;
			struct list_head *curr;
			bool overflow = false;

			area = &(zone->free_area[order]);

			list_for_each(curr, &area->free_list[mtype]) {
				/*
				 * Cap the free_list iteration because it might
				 * be really large and we are under a spinlock
				 * so a long time spent here could trigger a
				 * hard lockup detector. Anyway this is a
				 * debugging tool so knowing there is a handful
				 * of pages of this order should be more than
				 * sufficient.
				 */
				if (++freecount >= 100000) {
					overflow = true;
					break;
				}
			}
			seq_printf(m, "%s%6lu ", overflow ? ">" : "", freecount);
			spin_unlock_irq(&zone->lock);
			cond_resched();
			spin_lock_irq(&zone->lock);
		}
		seq_putc(m, '\n');
	}
}

/* Print out the free pages at each order for each migatetype */
static void pagetypeinfo_showfree(struct seq_file *m, void *arg)
{
	int order;
	pg_data_t *pgdat = (pg_data_t *)arg;

	/* Print header */
	seq_printf(m, "%-43s ", "Free pages count per migrate type at order");
	for (order = 0; order < NR_PAGE_ORDERS; ++order)
		seq_printf(m, "%6d ", order);
	seq_putc(m, '\n');

	walk_zones_in_node(m, pgdat, true, false, pagetypeinfo_showfree_print);
}

static void pagetypeinfo_showblockcount_print(struct seq_file *m,
					pg_data_t *pgdat, struct zone *zone)
{
	int mtype;
	unsigned long pfn;
	unsigned long start_pfn = zone->zone_start_pfn;
	unsigned long end_pfn = zone_end_pfn(zone);
	unsigned long count[MIGRATE_TYPES] = { 0, };

	for (pfn = start_pfn; pfn < end_pfn; pfn += pageblock_nr_pages) {
		struct page *page;

		page = pfn_to_online_page(pfn);
		if (!page)
			continue;

		if (page_zone(page) != zone)
			continue;

		mtype = get_pageblock_migratetype(page);

		if (mtype < MIGRATE_TYPES)
			count[mtype]++;
	}

	/* Print counts */
	seq_printf(m, "Node %d, zone %8s ", pgdat->node_id, zone->name);
	for (mtype = 0; mtype < MIGRATE_TYPES; mtype++)
		seq_printf(m, "%12lu ", count[mtype]);
	seq_putc(m, '\n');
}

/* Print out the number of pageblocks for each migratetype */
static void pagetypeinfo_showblockcount(struct seq_file *m, void *arg)
{
	int mtype;
	pg_data_t *pgdat = (pg_data_t *)arg;

	seq_printf(m, "\n%-23s", "Number of blocks type ");
	for (mtype = 0; mtype < MIGRATE_TYPES; mtype++)
		seq_printf(m, "%12s ", migratetype_names[mtype]);
	seq_putc(m, '\n');
	walk_zones_in_node(m, pgdat, true, false,
		pagetypeinfo_showblockcount_print);
}

/*
 * This prints out statistics in relation to grouping pages by mobility.
 * It is expensive to collect so do not constantly read the file.
 */
static int pagetypeinfo_show(struct seq_file *m, void *arg)
{
	pg_data_t *pgdat = (pg_data_t *)arg;

	/* check memoryless node */
	if (!node_state(pgdat->node_id, N_MEMORY))
		return 0;

	seq_printf(m, "Page block order: %d\n", pageblock_order);
	seq_printf(m, "Pages per block:  %lu\n", pageblock_nr_pages);
	seq_putc(m, '\n');
	pagetypeinfo_showfree(m, pgdat);
	pagetypeinfo_showblockcount(m, pgdat);
	return 0;
}

#if defined(CONFIG_MADOKI) && defined(CONFIG_DEBUG_FS)
struct madoki_debug_block_counts {
	unsigned long movable_clean;
	unsigned long hybrid;
	unsigned long unmovable;
	unsigned long other;
};

struct madoki_debug_state_counts {
	struct madoki_debug_block_counts all;
	struct madoki_debug_block_counts in_window;
	struct madoki_debug_block_counts off_window;
};

struct madoki_debug_mt_counts {
	unsigned long movable;
	unsigned long unmovable;
	unsigned long reclaimable;
	unsigned long cma;
	unsigned long highatomic;
	unsigned long isolate;
	unsigned long other;
	unsigned long invalid;
};

static const char * const madoki_boundary_residual_names[] = {
	[MADOKI_BOUNDARY_RES_FREE] = "free",
	[MADOKI_BOUNDARY_RES_MOVABLE_LRU_BASE] = "movable_lru_base",
	[MADOKI_BOUNDARY_RES_LRU_DIRTY_WRITEBACK] = "lru_dirty_writeback",
	[MADOKI_BOUNDARY_RES_NON_LRU] = "non_lru",
	[MADOKI_BOUNDARY_RES_COMPOUND] = "compound",
	[MADOKI_BOUNDARY_RES_THP] = "thp",
	[MADOKI_BOUNDARY_RES_HUGETLB] = "hugetlb",
	[MADOKI_BOUNDARY_RES_UNEVICTABLE] = "unevictable",
	[MADOKI_BOUNDARY_RES_PINNED] = "pinned",
	[MADOKI_BOUNDARY_RES_SLAB] = "slab",
	[MADOKI_BOUNDARY_RES_RESERVED] = "reserved",
	[MADOKI_BOUNDARY_RES_OFFLINE] = "offline",
	[MADOKI_BOUNDARY_RES_HWPOISON] = "hwpoison",
	[MADOKI_BOUNDARY_RES_ZONE_DEVICE] = "zone_device",
	[MADOKI_BOUNDARY_RES_ISOLATED] = "isolated",
	[MADOKI_BOUNDARY_RES_UNKNOWN] = "unknown",
};

static const char * const madoki_boundary_side_names[] = {
	[MADOKI_BOUNDARY_SIDE_NONE] = "none",
	[MADOKI_BOUNDARY_SIDE_LEFT] = "left",
	[MADOKI_BOUNDARY_SIDE_RIGHT] = "right",
};

static const char * const madoki_boundary_drain_reason_names[] = {
	[MADOKI_BOUNDARY_DRAIN_REASON_NONE] = "none",
	[MADOKI_BOUNDARY_DRAIN_REASON_EXACT_BUDDY] = "exact_buddy",
	[MADOKI_BOUNDARY_DRAIN_REASON_ORDER_MISMATCH] = "order_mismatch",
	[MADOKI_BOUNDARY_DRAIN_REASON_WRONG_MIGRATETYPE] = "wrong_migratetype",
	[MADOKI_BOUNDARY_DRAIN_REASON_RESIDUAL_UNSAFE] = "residual_unsafe",
	[MADOKI_BOUNDARY_DRAIN_REASON_MIGRATION_FAILED] = "migration_failed",
	[MADOKI_BOUNDARY_DRAIN_REASON_NO_TARGET] = "no_target",
	[MADOKI_BOUNDARY_DRAIN_REASON_NOT_ELIGIBLE] = "not_eligible",
	[MADOKI_BOUNDARY_DRAIN_REASON_NO_BOUNDARY] = "no_boundary",
	[MADOKI_BOUNDARY_DRAIN_REASON_BUDGET_EXHAUSTED] = "budget_exhausted",
	[MADOKI_BOUNDARY_DRAIN_REASON_NO_SOURCE] = "no_source",
};

static const char * const madoki_expand_reject_names[] = {
	[MADOKI_EXPAND_REJECT_NONE] = "none",
	[MADOKI_EXPAND_REJECT_NOT_BOUNDARY] = "not_boundary",
	[MADOKI_EXPAND_REJECT_NOT_CLEAN] = "not_clean",
	[MADOKI_EXPAND_REJECT_SPECIAL_BLOCK] = "special_block",
	[MADOKI_EXPAND_REJECT_ZONE_BOUNDARY] = "zone_boundary",
};

static const char * const madoki_boundary_thp_action_names[] = {
	[MADOKI_BOUNDARY_THP_ACTION_NONE] = "none",
	[MADOKI_BOUNDARY_THP_ACTION_MIGRATE] = "migrate",
	[MADOKI_BOUNDARY_THP_ACTION_SPLIT] = "split",
	[MADOKI_BOUNDARY_THP_ACTION_REJECT] = "reject",
};

static const char * const madoki_boundary_thp_reject_names[] = {
	[MADOKI_BOUNDARY_THP_REJECT_NONE] = "none",
	[MADOKI_BOUNDARY_THP_REJECT_NOT_FULL] = "not_full",
	[MADOKI_BOUNDARY_THP_REJECT_PARTIAL] = "partial",
	[MADOKI_BOUNDARY_THP_REJECT_CROSS_BOUNDARY] = "cross_boundary",
	[MADOKI_BOUNDARY_THP_REJECT_DIRTY_WRITEBACK] = "dirty_writeback",
	[MADOKI_BOUNDARY_THP_REJECT_PINNED] = "pinned",
	[MADOKI_BOUNDARY_THP_REJECT_UNEVICTABLE] = "unevictable",
	[MADOKI_BOUNDARY_THP_REJECT_ISOLATED] = "isolated",
	[MADOKI_BOUNDARY_THP_REJECT_UNSAFE] = "unsafe",
	[MADOKI_BOUNDARY_THP_REJECT_NO_TARGET] = "no_target",
	[MADOKI_BOUNDARY_THP_REJECT_MIGRATION_FAILED] = "migration_failed",
	[MADOKI_BOUNDARY_THP_REJECT_SPLIT_UNSUPPORTED] = "split_unsupported",
};

static const char * const madoki_boundary_state_machine_names[] = {
	[MADOKI_BOUNDARY_STATE_IDLE] = "IDLE",
	[MADOKI_BOUNDARY_STATE_QUEUED] = "QUEUED",
	[MADOKI_BOUNDARY_STATE_WORKER_ACTIVE] = "WORKER_ACTIVE",
	[MADOKI_BOUNDARY_STATE_BOUNDARY_CLASSIFIED] = "BOUNDARY_CLASSIFIED",
	[MADOKI_BOUNDARY_STATE_SHRINK_REFUSED_PENDING_MIGRATION] =
		"SHRINK_REFUSED_PENDING_MIGRATION",
	[MADOKI_BOUNDARY_STATE_MIGRATION_PLANNED] = "MIGRATION_PLANNED",
	[MADOKI_BOUNDARY_STATE_MIGRATION_ACTIVE] = "MIGRATION_ACTIVE",
	[MADOKI_BOUNDARY_STATE_MIGRATION_DONE] = "MIGRATION_DONE",
	[MADOKI_BOUNDARY_STATE_BOUNDARY_RECLASSIFIED] =
		"BOUNDARY_RECLASSIFIED",
	[MADOKI_BOUNDARY_STATE_SHRINK_ACTIVE] = "SHRINK_ACTIVE",
	[MADOKI_BOUNDARY_STATE_SHRINK_DONE] = "SHRINK_DONE",
	[MADOKI_BOUNDARY_STATE_COMPLETED] = "COMPLETED",
	[MADOKI_BOUNDARY_STATE_ABORTED_EXPECTED_REFUSAL] =
		"ABORTED_EXPECTED_REFUSAL",
	[MADOKI_BOUNDARY_STATE_FAILED_INTERNAL] = "FAILED_INTERNAL",
};

static const char * const madoki_bounds_reason_names[] = {
	[MADOKI_BOUNDS_REASON_NONE] = "none",
	[MADOKI_BOUNDS_REASON_INIT_ADOPTION] = "initialization_adoption",
	[MADOKI_BOUNDS_REASON_ANCHOR_REBASE] = "anchor_refresh_rebase",
	[MADOKI_BOUNDS_REASON_EXACT_EXPAND] = "exact_expansion",
	[MADOKI_BOUNDS_REASON_NORMAL_SHRINK] = "normal_shrink",
	[MADOKI_BOUNDS_REASON_RESET_DISABLE] = "reset_disable",
	[MADOKI_BOUNDS_REASON_MANUAL_DEBUG] = "manual_debug",
	[MADOKI_BOUNDS_REASON_ROLLBACK] = "rollback",
};

static const char * const madoki_bounds_outcome_names[] = {
	[MADOKI_BOUNDS_OUTCOME_COMMITTED] = "committed",
	[MADOKI_BOUNDS_OUTCOME_REFUSED] = "refused",
	[MADOKI_BOUNDS_OUTCOME_ROLLED_BACK] = "rolled_back",
	[MADOKI_BOUNDS_OUTCOME_NO_CHANGE] = "no_change",
};

static const char * const madoki_bounds_direction_names[] = {
	[MADOKI_BOUNDS_DIR_NONE] = "none",
	[MADOKI_BOUNDS_DIR_ENLARGE] = "enlarge",
	[MADOKI_BOUNDS_DIR_SHRINK] = "shrink",
	[MADOKI_BOUNDS_DIR_RELOCATE] = "relocate",
	[MADOKI_BOUNDS_DIR_RESET] = "reset",
	[MADOKI_BOUNDS_DIR_MIXED] = "mixed",
};

static const char * const madoki_boundary_worker_event_names[] = {
	[MADOKI_BOUNDARY_WORKER_EVENT_NONE] = "NONE",
	[MADOKI_BOUNDARY_WORKER_EVENT_WORK_QUEUED] = "WORK_QUEUED",
	[MADOKI_BOUNDARY_WORKER_EVENT_WORK_STARTED] = "WORK_STARTED",
	[MADOKI_BOUNDARY_WORKER_EVENT_CLASSIFY_BEGIN] = "CLASSIFY_BEGIN",
	[MADOKI_BOUNDARY_WORKER_EVENT_CLASSIFY_DONE] = "CLASSIFY_DONE",
	[MADOKI_BOUNDARY_WORKER_EVENT_DIRECT_SHRINK_REFUSED_PENDING_MIGRATION] =
		"DIRECT_SHRINK_REFUSED_PENDING_MIGRATION",
	[MADOKI_BOUNDARY_WORKER_EVENT_GUARD_ACQUIRED] = "GUARD_ACQUIRED",
	[MADOKI_BOUNDARY_WORKER_EVENT_GUARD_RELEASED] = "GUARD_RELEASED",
	[MADOKI_BOUNDARY_WORKER_EVENT_MIGRATION_BEGIN] = "MIGRATION_BEGIN",
	[MADOKI_BOUNDARY_WORKER_EVENT_MIGRATION_DONE] = "MIGRATION_DONE",
	[MADOKI_BOUNDARY_WORKER_EVENT_RECLASSIFY_BEGIN] = "RECLASSIFY_BEGIN",
	[MADOKI_BOUNDARY_WORKER_EVENT_RECLASSIFY_DONE] = "RECLASSIFY_DONE",
	[MADOKI_BOUNDARY_WORKER_EVENT_REPOLLUTION_SEEN] = "REPOLLUTION_SEEN",
	[MADOKI_BOUNDARY_WORKER_EVENT_RETRY_BACKOFF] = "RETRY_BACKOFF",
	[MADOKI_BOUNDARY_WORKER_EVENT_SHRINK_BEGIN] = "SHRINK_BEGIN",
	[MADOKI_BOUNDARY_WORKER_EVENT_SHRINK_DONE] = "SHRINK_DONE",
	[MADOKI_BOUNDARY_WORKER_EVENT_EXPECTED_ABORT] = "EXPECTED_ABORT",
	[MADOKI_BOUNDARY_WORKER_EVENT_INTERNAL_FAILURE] = "INTERNAL_FAILURE",
	[MADOKI_BOUNDARY_WORKER_EVENT_WORK_COMPLETED] = "WORK_COMPLETED",
	[MADOKI_BOUNDARY_WORKER_EVENT_CANDIDATE_DISCOVERY_BEGIN] =
		"CANDIDATE_DISCOVERY_BEGIN",
	[MADOKI_BOUNDARY_WORKER_EVENT_CANDIDATE_DISCOVERY_DONE] =
		"CANDIDATE_DISCOVERY_DONE",
	[MADOKI_BOUNDARY_WORKER_EVENT_CANDIDATE_RECORD_EMITTED] =
		"CANDIDATE_RECORD_EMITTED",
	[MADOKI_BOUNDARY_WORKER_EVENT_POLICY_SCORE_BEGIN] =
		"POLICY_SCORE_BEGIN",
	[MADOKI_BOUNDARY_WORKER_EVENT_POLICY_SCORE_DONE] =
		"POLICY_SCORE_DONE",
	[MADOKI_BOUNDARY_WORKER_EVENT_POLICY_SELECTED_CANDIDATE] =
		"POLICY_SELECTED_CANDIDATE",
	[MADOKI_BOUNDARY_WORKER_EVENT_POLICY_REFUSED_CANDIDATE] =
		"POLICY_REFUSED_CANDIDATE",
	[MADOKI_BOUNDARY_WORKER_EVENT_POLICY_STALE_CANDIDATE_REFUSED] =
		"POLICY_STALE_CANDIDATE_REFUSED",
	[MADOKI_BOUNDARY_WORKER_EVENT_POLICY_REDISCOVERY_BEGIN] =
		"POLICY_REDISCOVERY_BEGIN",
	[MADOKI_BOUNDARY_WORKER_EVENT_POLICY_REDISCOVERY_DONE] =
		"POLICY_REDISCOVERY_DONE",
	[MADOKI_BOUNDARY_WORKER_EVENT_RETRY_RECOVERY_BEGIN] =
		"RETRY_RECOVERY_BEGIN",
	[MADOKI_BOUNDARY_WORKER_EVENT_RETRY_RECOVERY_SUCCESS] =
		"RETRY_RECOVERY_SUCCESS",
	[MADOKI_BOUNDARY_WORKER_EVENT_RETRY_RECOVERY_EXPECTED_REFUSAL] =
		"RETRY_RECOVERY_EXPECTED_REFUSAL",
	[MADOKI_BOUNDARY_WORKER_EVENT_DESTLOG_ACCEPTED_PAGES] =
		"DESTLOG_ACCEPTED_PAGES",
	[MADOKI_BOUNDARY_WORKER_EVENT_DESTLOG_ACCEPTED_PAGEBLOCKS] =
		"DESTLOG_ACCEPTED_PAGEBLOCKS",
};

static const char * const madoki_policy_candidate_action_names[] = {
	[MADOKI_POLICY_CANDIDATE_NO_CANDIDATE] = "NO_CANDIDATE",
	[MADOKI_POLICY_CANDIDATE_SHRINK_NOW] = "SHRINK_NOW",
	[MADOKI_POLICY_CANDIDATE_MIGRATE_THEN_SHRINK] =
		"MIGRATE_THEN_SHRINK",
	[MADOKI_POLICY_CANDIDATE_REFUSE_METADATA] = "REFUSE_METADATA",
	[MADOKI_POLICY_CANDIDATE_REFUSE_CONSUMED_SUPPLY] =
		"REFUSE_CONSUMED_SUPPLY",
	[MADOKI_POLICY_CANDIDATE_REFUSE_UNKNOWN] = "REFUSE_UNKNOWN",
	[MADOKI_POLICY_CANDIDATE_REFUSE_IMMOVABLE] = "REFUSE_IMMOVABLE",
	[MADOKI_POLICY_CANDIDATE_REFUSE_LIVE_MOVABLE_PENDING_MIGRATION] =
		"REFUSE_LIVE_MOVABLE_PENDING_MIGRATION",
	[MADOKI_POLICY_CANDIDATE_REFUSE_STALE_GENERATION] =
		"REFUSE_STALE_GENERATION",
	[MADOKI_POLICY_CANDIDATE_REFUSE_UNCERTAIN] = "REFUSE_UNCERTAIN",
};

static const char * const madoki_policy_candidate_reason_names[] = {
	[MADOKI_POLICY_REASON_NONE] = "none",
	[MADOKI_POLICY_REASON_CURRENT_RIGHT] = "current_right",
	[MADOKI_POLICY_REASON_PLANNING_BOUNDARY] = "planning_boundary",
	[MADOKI_POLICY_REASON_FREE_BOUNDARY] = "free_boundary",
	[MADOKI_POLICY_REASON_MOVABLE_BOUNDARY] = "movable_boundary",
	[MADOKI_POLICY_REASON_METADATA] = "metadata",
	[MADOKI_POLICY_REASON_CONSUMED_SUPPLY] = "consumed_supply",
	[MADOKI_POLICY_REASON_UNKNOWN] = "unknown",
	[MADOKI_POLICY_REASON_IMMOVABLE] = "immovable",
	[MADOKI_POLICY_REASON_UNCERTAIN] = "uncertain",
	[MADOKI_POLICY_REASON_STALE_GENERATION] = "stale_generation",
};

static const char *madoki_boundary_residual_name(unsigned int idx)
{
	if (idx < ARRAY_SIZE(madoki_boundary_residual_names) &&
	    madoki_boundary_residual_names[idx])
		return madoki_boundary_residual_names[idx];

	return "invalid";
}

static const char *madoki_boundary_side_name(unsigned int side)
{
	if (side < ARRAY_SIZE(madoki_boundary_side_names) &&
	    madoki_boundary_side_names[side])
		return madoki_boundary_side_names[side];

	return "invalid";
}

static const char *madoki_boundary_drain_reason_name(unsigned int reason)
{
	if (reason < ARRAY_SIZE(madoki_boundary_drain_reason_names) &&
	    madoki_boundary_drain_reason_names[reason])
		return madoki_boundary_drain_reason_names[reason];

	return "invalid";
}

static const char *madoki_expand_reject_name(unsigned int reason)
{
	if (reason < ARRAY_SIZE(madoki_expand_reject_names) &&
	    madoki_expand_reject_names[reason])
		return madoki_expand_reject_names[reason];

	return "invalid";
}

static const char *madoki_boundary_thp_action_name(unsigned int action)
{
	if (action < ARRAY_SIZE(madoki_boundary_thp_action_names) &&
	    madoki_boundary_thp_action_names[action])
		return madoki_boundary_thp_action_names[action];

	return "invalid";
}

static const char *madoki_boundary_thp_reject_name(unsigned int reason)
{
	if (reason < ARRAY_SIZE(madoki_boundary_thp_reject_names) &&
	    madoki_boundary_thp_reject_names[reason])
		return madoki_boundary_thp_reject_names[reason];

	return "invalid";
}

static const char *madoki_boundary_state_machine_name(unsigned int state)
{
	if (state < ARRAY_SIZE(madoki_boundary_state_machine_names) &&
	    madoki_boundary_state_machine_names[state])
		return madoki_boundary_state_machine_names[state];

	return "UNKNOWN";
}

static const char *madoki_bounds_reason_name(unsigned int reason)
{
	if (reason < ARRAY_SIZE(madoki_bounds_reason_names) &&
	    madoki_bounds_reason_names[reason])
		return madoki_bounds_reason_names[reason];

	return "UNKNOWN";
}

static const char *madoki_bounds_outcome_name(unsigned int outcome)
{
	if (outcome < ARRAY_SIZE(madoki_bounds_outcome_names) &&
	    madoki_bounds_outcome_names[outcome])
		return madoki_bounds_outcome_names[outcome];

	return "UNKNOWN";
}

static const char *madoki_bounds_direction_name(unsigned int direction)
{
	if (direction < ARRAY_SIZE(madoki_bounds_direction_names) &&
	    madoki_bounds_direction_names[direction])
		return madoki_bounds_direction_names[direction];

	return "UNKNOWN";
}

static const char *madoki_boundary_worker_event_name(unsigned int event)
{
	if (event < ARRAY_SIZE(madoki_boundary_worker_event_names) &&
	    madoki_boundary_worker_event_names[event])
		return madoki_boundary_worker_event_names[event];

	return "UNKNOWN";
}

static const char *madoki_policy_candidate_action_name(unsigned int action)
{
	if (action < ARRAY_SIZE(madoki_policy_candidate_action_names) &&
	    madoki_policy_candidate_action_names[action])
		return madoki_policy_candidate_action_names[action];

	return "UNKNOWN";
}

static const char *madoki_policy_candidate_reason_name(unsigned int reason)
{
	if (reason < ARRAY_SIZE(madoki_policy_candidate_reason_names) &&
	    madoki_policy_candidate_reason_names[reason])
		return madoki_policy_candidate_reason_names[reason];

	return "unknown";
}

#define MADOKI_DEBUG_DENSITY_BUCKETS	6

struct madoki_debug_density_counts {
	unsigned long uh_pageblocks;
	unsigned long unmovable_pages;
	unsigned long zero;
	unsigned long blocked_exactly_1;
	unsigned long blocked_2_8;
	unsigned long dense_unmovable;
	unsigned long buckets[MADOKI_DEBUG_DENSITY_BUCKETS];
};

struct madoki_debug_density {
	struct madoki_debug_density_counts in_window;
	struct madoki_debug_density_counts off_window;
};

struct madoki_debug_tree_check {
	u32 nodes;
	u32 selectable_nodes;
	u32 bulk_unusable_nodes;
	u32 blocks_covered;
	u32 largest_extent;
	u32 overlap_errors;
	u32 out_of_window_errors;
	u32 stale_state_errors;
	u32 order_errors;
	u32 length_errors;
	u32 zone_boundary_errors;
	u32 counter_errors;
	u32 bulk_unusable_selectable_errors;
	bool rb_ok;
	bool stale_state_available;
	bool window_bounds_ok;
	bool window_alignment_ok;
};

struct madoki_debug_counter_totals {
	unsigned long dma_zone_skips;
	unsigned long dma32_zone_skips;
	unsigned long fallback_filter_bypassed_unmanaged_zone;
	unsigned long rmqueue_fallback_unmanaged_zone;
	unsigned long rmqueue_fallback_dma_skipped;
	unsigned long rmqueue_fallback_dma32_skipped;
	unsigned long fallback_candidate_unmanaged_zone_seen;
	unsigned long window_bestfit_skipped_unmanaged_zone;
	unsigned long window_bestfit_pre_reject_invalid_zone;
	unsigned long window_pageblock_guard_would_skip_unmanaged_zone;
	unsigned long window_pageblock_guard_reprotect_skipped_unmanaged_zone;
	unsigned long window_movable_alloc_zone_unmanaged_ignored;
};

static bool madoki_debug_dma_zone(struct zone *zone)
{
#ifdef CONFIG_ZONE_DMA
	if (zone_idx(zone) == ZONE_DMA)
		return true;
#endif
#ifdef CONFIG_ZONE_DMA32
	if (zone_idx(zone) == ZONE_DMA32)
		return true;
#endif
	return false;
}

static void madoki_debug_pageblock_pfn_range(struct madoki_zone *mz, u32 pb,
					     unsigned long *start_pfn,
					     unsigned long *end_pfn)
{
	unsigned long start = mz->base_pfn + ((unsigned long)pb <<
					      pageblock_order);
	unsigned long end = mz->base_pfn + (((unsigned long)pb + 1) <<
					    pageblock_order);

	*start_pfn = max(start, mz->zone_start_pfn);
	*end_pfn = min(end, mz->zone_end_pfn);
}

static void madoki_debug_count_one(struct madoki_debug_block_counts *counts,
				   enum madoki_pageblock_state state)
{
	switch (state) {
	case MADOKI_PAGEBLOCK_MOVABLE_CLEAN:
		counts->movable_clean++;
		break;
	case MADOKI_PAGEBLOCK_HYBRID:
		counts->hybrid++;
		break;
	case MADOKI_PAGEBLOCK_IMMOVABLE_TARGET:
		counts->unmovable++;
		break;
	default:
		counts->other++;
		break;
	}
}

static void
madoki_debug_count_migratetype(struct madoki_debug_mt_counts *counts,
			       int mt)
{
	if (mt == MIGRATE_MOVABLE)
		counts->movable++;
	else if (mt == MIGRATE_UNMOVABLE)
		counts->unmovable++;
	else if (mt == MIGRATE_RECLAIMABLE)
		counts->reclaimable++;
	else if (is_migrate_cma(mt))
		counts->cma++;
	else if (mt == MIGRATE_HIGHATOMIC)
		counts->highatomic++;
#ifdef CONFIG_MEMORY_ISOLATION
	else if (mt == MIGRATE_ISOLATE)
		counts->isolate++;
#endif
	else
		counts->other++;
}

static const char *madoki_debug_migratetype_name(int mt)
{
	if (mt >= 0 && mt < MIGRATE_TYPES)
		return migratetype_names[mt];

	return "invalid";
}

static const char *
madoki_debug_pageblock_state_name(enum madoki_pageblock_state state)
{
	switch (state) {
	case MADOKI_PAGEBLOCK_MOVABLE_CLEAN:
		return "movable_clean";
	case MADOKI_PAGEBLOCK_HYBRID:
		return "hybrid";
	case MADOKI_PAGEBLOCK_IMMOVABLE_TARGET:
		return "immovable_target";
	case MADOKI_PAGEBLOCK_UNCLASSIFIED:
	default:
		return "unclassified";
	}
}

struct madoki_debug_boundary_detail {
	bool valid;
	u32 pb;
	unsigned long start_pfn;
	unsigned long end_pfn;
	unsigned long free_pages;
	unsigned long movable_pages;
	unsigned long unmovable_pages;
	unsigned int largest_order;
	int migratetype;
	enum madoki_pageblock_state state;
};

struct madoki_debug_expand_boundary_detail {
	bool valid;
	u32 pb;
	unsigned long start_pfn;
	unsigned long end_pfn;
	int migratetype;
};

struct madoki_debug_boundaries_snapshot {
	bool window_valid;
	struct madoki_debug_boundary_detail shrink_left;
	struct madoki_debug_boundary_detail shrink_right;
	struct madoki_debug_expand_boundary_detail expand_left;
	struct madoki_debug_expand_boundary_detail expand_right;
};

static void madoki_debug_collect_boundary_detail(struct zone *zone,
						 struct madoki_zone *mz,
						 u32 pb,
						 struct madoki_debug_boundary_detail *d)
{
	unsigned long pfn;
	unsigned long flags;
	struct page *page;

	memset(d, 0, sizeof(*d));
	d->pb = pb;
	d->migratetype = -1;
	d->state = MADOKI_PAGEBLOCK_UNCLASSIFIED;
	spin_lock_irqsave(mz->lock, flags);
	if (!mz->initialized || pb >= mz->nr_pageblocks)
		goto unlock;

	madoki_debug_pageblock_pfn_range(mz, pb, &d->start_pfn, &d->end_pfn);
	if (d->start_pfn >= d->end_pfn)
		goto unlock;

	if (madoki_pageblock_state_locked(zone, pb, &d->state))
		d->state = MADOKI_PAGEBLOCK_UNCLASSIFIED;

	page = pfn_to_online_page(d->start_pfn);
	if (page && page_zone(page) == zone)
		d->migratetype = get_pageblock_migratetype(page);
	spin_unlock_irqrestore(mz->lock, flags);

	for (pfn = d->start_pfn; pfn < d->end_pfn;) {
		struct folio *folio;
		unsigned long next_pfn;
		unsigned long nr_pages;

		page = pfn_to_online_page(pfn);
		if (!page || page_zone(page) != zone) {
			d->unmovable_pages++;
			pfn++;
			continue;
		}

		if (PageBuddy(page)) {
			unsigned int order = buddy_order_unsafe(page);

			if (order <= MAX_PAGE_ORDER)
				nr_pages = min(1UL << order, d->end_pfn - pfn);
			else
				nr_pages = 1;
			d->free_pages += nr_pages;
			d->largest_order = max(d->largest_order, order);
			pfn += nr_pages;
			continue;
		}

		folio = page_folio(page);
		next_pfn = folio_pfn(folio) + folio_nr_pages(folio);
		if (next_pfn <= pfn)
			next_pfn = pfn + 1;
		nr_pages = min(next_pfn - pfn, d->end_pfn - pfn);
		if (folio_test_lru(folio) || __PageMovable(&folio->page))
			d->movable_pages += nr_pages;
		else
			d->unmovable_pages += nr_pages;
		pfn += nr_pages;
	}

	d->valid = true;
	return;

unlock:
	spin_unlock_irqrestore(mz->lock, flags);
}

static void
madoki_debug_print_boundary_detail(struct seq_file *m, const char *label,
				   const struct madoki_debug_boundary_detail *d)
{
	if (!d->valid) {
		seq_printf(m, " %s=none", label);
		return;
	}

	seq_printf(m,
		   " %s_pb=%u %s_pfn=[%lu,%lu) %s_mt=%s %s_state=%s %s_free_pages=%lu %s_movable_pages=%lu %s_unmovable_pages=%lu %s_largest_order=%u",
		   label, d->pb, label, d->start_pfn, d->end_pfn,
		   label, madoki_debug_migratetype_name(d->migratetype),
		   label, madoki_debug_pageblock_state_name(d->state),
		   label, d->free_pages, label, d->movable_pages,
		   label, d->unmovable_pages, label, d->largest_order);
}

static void madoki_debug_collect_boundaries(
					struct zone *zone,
					struct madoki_zone *mz,
					struct madoki_debug_boundaries_snapshot *s)
{
	struct page *page;
	unsigned long flags;
	u32 left_pb, right_pb;

	memset(s, 0, sizeof(*s));
	spin_lock_irqsave(mz->lock, flags);
	if (!mz->initialized || mz->window_empty)
		goto unlock;

	s->window_valid = true;
	left_pb = mz->window_left_pb;
	right_pb = mz->window_right_pb;
	if (mz->window_left_pb > 0) {
		s->expand_left.valid = true;
		s->expand_left.pb = mz->window_left_pb - 1;
		madoki_debug_pageblock_pfn_range(mz, s->expand_left.pb,
						 &s->expand_left.start_pfn,
						 &s->expand_left.end_pfn);
		page = pfn_to_online_page(s->expand_left.start_pfn);
		s->expand_left.migratetype = page && page_zone(page) == zone ?
			get_pageblock_migratetype(page) : -1;
	}
	if (mz->window_right_pb + 1 < mz->nr_pageblocks) {
		s->expand_right.valid = true;
		s->expand_right.pb = mz->window_right_pb + 1;
		madoki_debug_pageblock_pfn_range(mz, s->expand_right.pb,
						 &s->expand_right.start_pfn,
						 &s->expand_right.end_pfn);
		page = pfn_to_online_page(s->expand_right.start_pfn);
		s->expand_right.migratetype = page && page_zone(page) == zone ?
			get_pageblock_migratetype(page) : -1;
	}
	spin_unlock_irqrestore(mz->lock, flags);
	madoki_debug_collect_boundary_detail(zone, mz, left_pb,
					     &s->shrink_left);
	madoki_debug_collect_boundary_detail(zone, mz, right_pb,
					     &s->shrink_right);
	return;

unlock:
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_debug_print_shrink_boundary(
				struct seq_file *m,
				const struct madoki_debug_boundaries_snapshot *s)
{

	seq_puts(m, "  shrink_boundary:");
	if (!s->window_valid) {
		seq_puts(m, " none\n");
		return;
	}

	madoki_debug_print_boundary_detail(m, "left", &s->shrink_left);
	madoki_debug_print_boundary_detail(m, "right", &s->shrink_right);
	seq_putc(m, '\n');
}

static void madoki_debug_print_next_expand_boundary(
				struct seq_file *m,
				const struct madoki_debug_boundaries_snapshot *s)
{
	seq_puts(m, "  next_expand_boundary:");
	if (!s->window_valid) {
		seq_puts(m, " none\n");
		return;
	}

	if (s->expand_left.valid) {
		seq_printf(m, " left_pb=%u left_pfn=[%lu,%lu) left_mt=%s",
			   s->expand_left.pb, s->expand_left.start_pfn,
			   s->expand_left.end_pfn,
			   madoki_debug_migratetype_name(
				   s->expand_left.migratetype));
	} else {
		seq_puts(m, " left=none");
	}

	if (s->expand_right.valid) {
		seq_printf(m, " right_pb=%u right_pfn=[%lu,%lu) right_mt=%s",
			   s->expand_right.pb, s->expand_right.start_pfn,
			   s->expand_right.end_pfn,
			   madoki_debug_migratetype_name(
				   s->expand_right.migratetype));
	} else {
		seq_puts(m, " right=none");
	}
	seq_putc(m, '\n');
}

static bool madoki_debug_pageblock_snapshot(struct zone *zone,
					    struct madoki_zone *mz, u32 pb,
					    enum madoki_pageblock_state *state,
					    bool *in_window,
					    unsigned long *start_pfn,
					    unsigned long *end_pfn);

static void madoki_debug_collect_window_mts(struct zone *zone,
					     struct madoki_zone *mz,
					     struct madoki_debug_mt_counts *counts)
{
	u32 nr_pageblocks = READ_ONCE(mz->nr_pageblocks);
	u32 pb;

	memset(counts, 0, sizeof(*counts));
	for (pb = 0; pb < nr_pageblocks; pb++) {
		enum madoki_pageblock_state state;
		unsigned long start_pfn, end_pfn;
		struct page *page;
		bool in_window;

		if (!madoki_debug_pageblock_snapshot(zone, mz, pb, &state,
						     &in_window, &start_pfn,
						     &end_pfn))
			continue;
		if (!in_window)
			goto next;
		if (start_pfn >= end_pfn)
			goto invalid;

		page = pfn_to_online_page(start_pfn);
		if (!page || page_zone(page) != zone)
			goto invalid;

		madoki_debug_count_migratetype(counts,
					       get_pageblock_migratetype(page));
		goto next;

invalid:
		counts->invalid++;
next:
		cond_resched();
	}
}

static bool madoki_debug_pb_in_window(struct madoki_zone *mz, u32 pb)
{
	return !mz->window_empty &&
	       pb >= mz->window_left_pb && pb <= mz->window_right_pb;
}

static int madoki_debug_density_bucket(unsigned long pages)
{
	if (pages <= 1)
		return 0;
	if (pages <= 15)
		return 1;
	if (pages <= 63)
		return 2;
	if (pages <= 255)
		return 3;
	if (pages <= 511)
		return 4;
	return 5;
}

static const char *madoki_debug_density_bucket_name(int bucket)
{
	static const char * const names[MADOKI_DEBUG_DENSITY_BUCKETS] = {
		"1", "2-15", "16-63", "64-255", "256-511", "512",
	};

	return names[bucket];
}

static void
madoki_debug_density_count_one(struct madoki_debug_density_counts *counts,
			       unsigned long pages)
{
	counts->uh_pageblocks++;
	counts->unmovable_pages += pages;
	if (!pages) {
		counts->zero++;
	} else {
		if (pages == 1)
			counts->blocked_exactly_1++;
		else if (pages <= 8)
			counts->blocked_2_8++;
		if (pages >= (pageblock_nr_pages >> 1))
			counts->dense_unmovable++;
		counts->buckets[madoki_debug_density_bucket(pages)]++;
	}
}

static bool madoki_debug_pageblock_snapshot(struct zone *zone,
					    struct madoki_zone *mz, u32 pb,
					    enum madoki_pageblock_state *state,
					    bool *in_window,
					    unsigned long *start_pfn,
					    unsigned long *end_pfn)
{
	unsigned long flags;
	bool ok = false;

	spin_lock_irqsave(mz->lock, flags);
	if (!mz->initialized || pb >= mz->nr_pageblocks)
		goto out;

	madoki_debug_pageblock_pfn_range(mz, pb, start_pfn, end_pfn);
	*in_window = madoki_debug_pb_in_window(mz, pb);
	if (madoki_pageblock_state_locked(zone, pb, state))
		goto out;

	ok = true;
out:
	spin_unlock_irqrestore(mz->lock, flags);
	return ok;
}

static unsigned long
madoki_debug_count_unmovable_pages(struct zone *zone,
				   unsigned long start_pfn,
				   unsigned long end_pfn)
{
	unsigned long pfn;
	unsigned long count = 0;

	for (pfn = start_pfn; pfn < end_pfn; ) {
		struct page *page;
		struct page *head;
		unsigned long nr = 1;

		page = pfn_to_online_page(pfn);
		if (!page || page_zone(page) != zone)
			goto next;

		if (PageTail(page)) {
			head = compound_head(page);
			if (page_ref_count(head) &&
			    !PageLRU(head) && !__PageMovable(head))
				count++;
			goto next;
		}

		if (!page_ref_count(page))
			goto next;

		if (PageHead(page))
			nr = min_t(unsigned long, compound_nr(page),
				   end_pfn - pfn);

		if (!PageLRU(page) && !__PageMovable(page))
			count += nr;
		pfn += nr;
		continue;
next:
		pfn++;
	}

	return count;
}

static void madoki_debug_collect_density(struct zone *zone,
					 struct madoki_zone *mz,
					 struct madoki_debug_density *density)
{
	u32 pb;

	memset(density, 0, sizeof(*density));

	for (pb = 0; pb < READ_ONCE(mz->nr_pageblocks); pb++) {
		enum madoki_pageblock_state state;
		struct madoki_debug_density_counts *counts;
		unsigned long start_pfn, end_pfn;
		unsigned long pages;
		bool in_window;

		if (!madoki_debug_pageblock_snapshot(zone, mz, pb, &state,
						     &in_window, &start_pfn,
						     &end_pfn))
			continue;

		if (state != MADOKI_PAGEBLOCK_HYBRID &&
		    state != MADOKI_PAGEBLOCK_IMMOVABLE_TARGET)
			goto resched;

		pages = madoki_debug_count_unmovable_pages(zone, start_pfn,
							   end_pfn);
		counts = in_window ? &density->in_window : &density->off_window;
		madoki_debug_density_count_one(counts, pages);
resched:
		cond_resched();
	}
}

static void madoki_debug_collect_block_counts(
					struct zone *zone,
					struct madoki_zone *mz,
					struct madoki_debug_state_counts *counts)
{
	u32 nr_pageblocks = READ_ONCE(mz->nr_pageblocks);
	u32 pb;

	memset(counts, 0, sizeof(*counts));
	for (pb = 0; pb < nr_pageblocks; pb++) {
		enum madoki_pageblock_state state;
		unsigned long start_pfn, end_pfn;
		bool in_window;

		if (!madoki_debug_pageblock_snapshot(zone, mz, pb, &state,
						     &in_window, &start_pfn,
						     &end_pfn))
			continue;

		madoki_debug_count_one(&counts->all, state);
		if (in_window)
			madoki_debug_count_one(&counts->in_window, state);
		else
			madoki_debug_count_one(&counts->off_window, state);
		cond_resched();
	}
}

struct madoki_debug_tree_header {
	unsigned long generation;
	unsigned long base_pfn;
	unsigned long zone_start_pfn;
	unsigned long zone_end_pfn;
	u32 nr_pageblocks;
	u32 window_left_pb;
	u32 window_right_pb;
	u32 nr_intervals;
	u32 total_interval_pageblocks;
	u32 max_interval_len;
	bool initialized;
	bool window_empty;
	bool intervals_dirty;
};

struct madoki_debug_interval_snapshot {
	unsigned long start_pfn;
	unsigned long end_pfn;
	unsigned long flags;
	u32 start_pb;
	u32 end_pb;
	u32 nr_pageblocks;
};

static bool madoki_debug_tree_next_snapshot(
				struct madoki_zone *mz,
				const struct madoki_debug_tree_header *header,
				bool have_after, u32 after,
				struct madoki_debug_interval_snapshot *snapshot)
{
	struct madoki_interval *best = NULL;
	struct rb_node *node;
	unsigned long flags;
	bool valid = false;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->rebuild_seq != header->generation)
		goto out;
	node = mz->interval_root.rb_node;
	while (node) {
		struct madoki_interval *mi;

		mi = rb_entry(node, struct madoki_interval, rb);
		if (!have_after || mi->start_pb > after) {
			best = mi;
			node = node->rb_left;
		} else {
			node = node->rb_right;
		}
	}
	if (!best)
		goto out;

	snapshot->start_pfn = best->start_pfn;
	snapshot->end_pfn = best->end_pfn;
	snapshot->flags = best->flags;
	snapshot->start_pb = best->start_pb;
	snapshot->end_pb = best->end_pb;
	snapshot->nr_pageblocks = best->nr_pageblocks;
	valid = true;
out:
	spin_unlock_irqrestore(mz->lock, flags);
	return valid;
}

static bool madoki_debug_tree_pageblock_snapshot(
				struct zone *zone, struct madoki_zone *mz,
				const struct madoki_debug_tree_header *header,
				u32 pb, bool *suitable, bool *in_tree)
{
	struct rb_node *node;
	enum madoki_pageblock_state state;
	unsigned long flags;
	bool valid = false;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->rebuild_seq != header->generation || !mz->initialized ||
	    pb >= mz->nr_pageblocks ||
	    madoki_pageblock_state_locked(zone, pb, &state))
		goto out;

	*in_tree = false;
	node = mz->interval_root.rb_node;
	while (node) {
		struct madoki_interval *mi;

		mi = rb_entry(node, struct madoki_interval, rb);
		if (pb < mi->start_pb) {
			node = node->rb_left;
		} else if (pb > mi->end_pb) {
			node = node->rb_right;
		} else {
			*in_tree = true;
			break;
		}
	}
	*suitable = state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET;
	valid = true;
out:
	spin_unlock_irqrestore(mz->lock, flags);
	return valid;
}

static void madoki_debug_check_tree(struct zone *zone,
				    struct madoki_zone *mz,
				    struct madoki_debug_tree_check *check)
{
	struct madoki_debug_tree_header header;
	struct madoki_debug_interval_snapshot previous = {};
	unsigned long flags;
	u32 i;
	bool have_previous = false;

	memset(check, 0, sizeof(*check));
	check->rb_ok = true;
	check->window_bounds_ok = true;
	check->window_alignment_ok = true;

	spin_lock_irqsave(mz->lock, flags);
	header.generation = mz->rebuild_seq;
	header.base_pfn = mz->base_pfn;
	header.zone_start_pfn = mz->zone_start_pfn;
	header.zone_end_pfn = mz->zone_end_pfn;
	header.nr_pageblocks = mz->nr_pageblocks;
	header.window_left_pb = mz->window_left_pb;
	header.window_right_pb = mz->window_right_pb;
	header.nr_intervals = mz->nr_intervals;
	header.total_interval_pageblocks = mz->total_interval_pageblocks;
	header.max_interval_len = mz->max_interval_len;
	header.initialized = mz->initialized;
	header.window_empty = mz->window_empty;
	header.intervals_dirty = mz->intervals_dirty;
	spin_unlock_irqrestore(mz->lock, flags);

	if (!header.initialized)
		return;

	if (!header.window_empty) {
		unsigned long left_raw, right_raw;

		if (header.window_left_pb >= header.nr_pageblocks ||
		    header.window_right_pb >= header.nr_pageblocks ||
		    header.window_left_pb > header.window_right_pb)
			check->window_bounds_ok = false;

		left_raw = header.base_pfn +
			((unsigned long)header.window_left_pb << pageblock_order);
		right_raw = header.base_pfn +
			(((unsigned long)header.window_right_pb + 1) <<
			 pageblock_order);
		if (!IS_ALIGNED(left_raw, pageblock_nr_pages) ||
		    !IS_ALIGNED(right_raw, pageblock_nr_pages))
			check->window_alignment_ok = false;
	}

	for (i = 0; i < header.nr_intervals; i++) {
		struct madoki_debug_interval_snapshot interval;
		u32 len;

		if (!madoki_debug_tree_next_snapshot(mz, &header, have_previous,
						     previous.start_pb,
						     &interval)) {
			check->counter_errors++;
			check->rb_ok = false;
			break;
		}
		check->nodes++;
		if (interval.flags & MADOKI_INTERVAL_F_BULK_SKIP_MASK)
			check->bulk_unusable_nodes++;
		else
			check->selectable_nodes++;
		if ((interval.flags & MADOKI_INTERVAL_F_BULK_SKIP_MASK) &&
		    !(interval.flags & MADOKI_INTERVAL_F_BULK_UNUSABLE))
			check->bulk_unusable_selectable_errors++;
		if (interval.start_pb > interval.end_pb) {
			check->order_errors++;
			check->rb_ok = false;
			previous = interval;
			have_previous = true;
			continue;
		}

		len = interval.end_pb - interval.start_pb + 1;
		if (interval.nr_pageblocks != len) {
			check->length_errors++;
			check->rb_ok = false;
		}
		if (have_previous && interval.start_pb <= previous.end_pb) {
			check->overlap_errors++;
			check->rb_ok = false;
		}
		if (header.window_empty ||
		    interval.start_pb < header.window_left_pb ||
		    interval.end_pb > header.window_right_pb)
			check->out_of_window_errors++;
		if (interval.start_pfn < header.zone_start_pfn ||
		    interval.start_pfn >= header.zone_end_pfn ||
		    interval.end_pfn <= interval.start_pfn ||
		    interval.end_pfn > header.zone_end_pfn)
			check->zone_boundary_errors++;
		check->blocks_covered += len;
		check->largest_extent = max(check->largest_extent, len);
		previous = interval;
		have_previous = true;
		cond_resched();
	}

	if (check->nodes != header.nr_intervals ||
	    check->blocks_covered != header.total_interval_pageblocks ||
	    check->largest_extent != header.max_interval_len) {
		check->counter_errors++;
		check->rb_ok = false;
	}

	if (!header.window_empty && !header.intervals_dirty &&
	    check->window_bounds_ok) {
		u32 pb;

		check->stale_state_available = true;
		for (pb = header.window_left_pb; pb <= header.window_right_pb;
		     pb++) {
			bool suitable, in_tree;

			if (!madoki_debug_tree_pageblock_snapshot(zone, mz, &header,
							  pb, &suitable,
							  &in_tree)) {
				check->counter_errors++;
				check->rb_ok = false;
				break;
			}
			if (suitable != in_tree)
				check->stale_state_errors++;
			if (pb == header.window_right_pb)
				break;
			cond_resched();
		}
	}
}

static bool madoki_debug_check_passed(struct madoki_debug_tree_check *check)
{
	return check->rb_ok &&
	       check->window_bounds_ok &&
	       check->window_alignment_ok &&
	       !check->overlap_errors &&
	       !check->out_of_window_errors &&
	       !check->order_errors &&
	       !check->length_errors &&
	       !check->zone_boundary_errors &&
	       !check->bulk_unusable_selectable_errors &&
	       !check->counter_errors &&
	       (!check->stale_state_available || !check->stale_state_errors);
}

static const char *madoki_debug_boundary_evac_direction(
	enum madoki_boundary_evac_direction dir)
{
	switch (dir) {
	case MADOKI_BOUNDARY_EVAC_DIR_LEFT:
		return "left";
	case MADOKI_BOUNDARY_EVAC_DIR_RIGHT:
		return "right";
	default:
		return "none";
	}
}

static const char *madoki_debug_boundary_evac_result(
	enum madoki_boundary_evac_result result)
{
	switch (result) {
	case MADOKI_BOUNDARY_EVAC_RES_SKIP_CONTEXT:
		return "skip_context";
	case MADOKI_BOUNDARY_EVAC_RES_NO_CANDIDATE:
		return "no_candidate";
	case MADOKI_BOUNDARY_EVAC_RES_REJECT_UNSAFE:
		return "reject_unsafe";
	case MADOKI_BOUNDARY_EVAC_RES_REJECT_UNMOVABLE:
		return "reject_unmovable";
	case MADOKI_BOUNDARY_EVAC_RES_REJECT_HYBRID:
		return "reject_hybrid";
	case MADOKI_BOUNDARY_EVAC_RES_REJECT_SPECIAL:
		return "reject_special";
	case MADOKI_BOUNDARY_EVAC_RES_FAIL_NO_DESTINATION:
		return "fail_no_destination";
	case MADOKI_BOUNDARY_EVAC_RES_FAIL_ISOLATE:
		return "fail_isolate";
	case MADOKI_BOUNDARY_EVAC_RES_FAIL_MIGRATE:
		return "fail_migrate";
	case MADOKI_BOUNDARY_EVAC_RES_SUCCESS_PARTIAL:
		return "success_partial";
	case MADOKI_BOUNDARY_EVAC_RES_SUCCESS_FULL:
		return "success_full";
	default:
		return "none";
	}
}

static void madoki_debug_print_block_counts(struct seq_file *m,
					    const char *name,
					    struct madoki_debug_block_counts *counts,
					    bool include_other)
{
	seq_printf(m, "      %s:\n", name);
	seq_printf(m, "        movable_clean: %lu\n", counts->movable_clean);
	seq_printf(m, "        hybrid: %lu\n", counts->hybrid);
	seq_printf(m, "        unmovable: %lu\n", counts->unmovable);
	if (include_other)
		seq_printf(m, "        other_or_untracked: %lu\n", counts->other);
}

static void madoki_debug_print_mt_counts(struct seq_file *m,
					 const char *prefix,
					 struct madoki_debug_mt_counts *counts)
{
	seq_printf(m, "%smovable: %lu\n", prefix, counts->movable);
	seq_printf(m, "%sunmovable: %lu\n", prefix, counts->unmovable);
	seq_printf(m, "%sreclaimable: %lu\n", prefix, counts->reclaimable);
	seq_printf(m, "%scma: %lu\n", prefix, counts->cma);
	seq_printf(m, "%shighatomic: %lu\n", prefix, counts->highatomic);
	seq_printf(m, "%sisolate: %lu\n", prefix, counts->isolate);
	seq_printf(m, "%sother: %lu\n", prefix, counts->other);
	seq_printf(m, "%sinvalid: %lu\n", prefix, counts->invalid);
}

typedef void (*madoki_debug_zone_show_fn)(struct seq_file *m, pg_data_t *pgdat,
					  struct zone *zone);

static void madoki_debug_walk_zones(struct seq_file *m,
				    madoki_debug_zone_show_fn show)
{
	pg_data_t *pgdat;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++)
			show(m, pgdat, zone);
	}
}

static void madoki_state_show_zone(struct seq_file *m, pg_data_t *pgdat,
				   struct zone *zone)
{
	struct madoki_debug_state_counts counts;
	struct madoki_debug_mt_counts mt_counts;
	struct madoki_debug_tree_check check;
	struct madoki_debug_boundaries_snapshot boundaries;
	struct madoki_zone *mz = &zone->immobile.madoki;
	const struct madoki_boundary_selector_trace *selector_trace =
		&mz->window_expand_boundary_selector_trace;
	unsigned long flags;
	int ret;

	if (!madoki_managed_zone(zone))
		return;

	ret = madoki_rebuild_intervals_if_dirty(mz);
	madoki_debug_collect_block_counts(zone, mz, &counts);
	madoki_debug_collect_window_mts(zone, mz, &mt_counts);
	madoki_debug_check_tree(zone, mz, &check);
	madoki_debug_collect_boundaries(zone, mz, &boundaries);

	spin_lock_irqsave(mz->lock, flags);
	madoki_record_offwindow_current(mz, counts.off_window.unmovable,
					counts.off_window.hybrid);
	spin_unlock_irqrestore(mz->lock, flags);

	seq_printf(m, "Node %d, zone %s:\n", pgdat->node_id, zone->name);
	seq_puts(m, "  managed: yes\n");
	seq_printf(m, "  zone_pfn: [%lu, %lu)\n",
		   mz->zone_start_pfn, mz->zone_end_pfn);
	if (mz->nr_pageblocks)
		seq_printf(m, "  pageblock_index: [0, %u]\n",
			   mz->nr_pageblocks - 1);
	else
		seq_puts(m, "  pageblock_index: empty\n");
	seq_printf(m, "  pageblocks_total: %u\n", mz->nr_pageblocks);
	seq_puts(m, "  window:\n");
	if (mz->initialized && !mz->window_empty) {
		unsigned long left_pfn, right_pfn, ignored_pfn;

		madoki_debug_pageblock_pfn_range(mz, mz->window_left_pb,
						 &left_pfn, &ignored_pfn);
		madoki_debug_pageblock_pfn_range(mz, mz->window_right_pb,
						 &ignored_pfn, &right_pfn);
		seq_puts(m, "    valid: yes\n");
		seq_printf(m, "    pb: [%u, %u]\n",
			   mz->window_left_pb, mz->window_right_pb);
		seq_printf(m, "    pfn: [%lu, %lu)\n", left_pfn, right_pfn);
		seq_printf(m, "    blocks: %u\n",
			   mz->window_right_pb - mz->window_left_pb + 1);
		seq_printf(m, "    last_expand_pageblocks: %u\n",
			   mz->last_expand_pageblocks);
		seq_printf(m, "    last_shrink_pageblocks: %u\n",
			   mz->last_shrink_pageblocks);
	} else {
		seq_puts(m, "    valid: no\n");
	}
	madoki_debug_print_shrink_boundary(m, &boundaries);
	madoki_debug_print_next_expand_boundary(m, &boundaries);
		if (mz->window_expand_boundary_pending_exact.valid) {
			const struct madoki_boundary_pending_exact *pending =
				&mz->window_expand_boundary_pending_exact;

			seq_printf(m,
				   "  pending_exact: valid=1 attempt=%llu signal_id=%llu source=%u unmovable_pressure=%u pb=%u side=%s pfn=[%lu,%lu) mt=%d requested_order=%u buddy_order=%u recorded_window=[%u,%u] generation=%lu age_jiffies=%lu expires_in_jiffies=%ld\n",
				   (unsigned long long)pending->attempt,
				   (unsigned long long)pending->signal_id,
				   pending->source_class,
				   pending->unmovable_pressure ? 1 : 0,
				   pending->pb,
				   madoki_boundary_side_name(pending->side),
				   pending->start_pfn, pending->end_pfn,
				   pending->migratetype, pending->requested_order,
				   pending->buddy_order,
				   pending->window_left_pb, pending->window_right_pb,
				   pending->window_generation,
				   jiffies - pending->recorded_jiffies,
				   pending->expires_jiffies ?
				   (long)(pending->expires_jiffies - jiffies) : -1L);
		} else {
			seq_puts(m, "  pending_exact: valid=0\n");
		}
	seq_printf(m,
		   "  selector_trace: pending_exists=%u pending_valid=%u pending_matched=%u pending_selected=%u order_mismatch=%u mt_mismatch=%u not_immediate=%u lost_before_select=%u request_order=%u current_order=%u request_mt=%d immediate_left=%u immediate_right=%u pending_pb=%u pending_side=%s pending_order=%u pending_mt=%d\n",
		   selector_trace->pending_exists,
		   selector_trace->pending_valid,
		   selector_trace->pending_matched,
		   selector_trace->pending_selected,
		   selector_trace->pending_order_mismatch,
		   selector_trace->pending_mt_mismatch,
		   selector_trace->pending_not_immediate,
		   selector_trace->pending_lost_before_select,
		   selector_trace->request_order,
		   selector_trace->current_order,
		   selector_trace->request_migratetype,
		   selector_trace->immediate_left_pb,
		   selector_trace->immediate_right_pb,
		   selector_trace->pending_pb,
		   madoki_boundary_side_name(selector_trace->pending_side),
		   selector_trace->pending_order,
		   selector_trace->pending_migratetype);
	seq_printf(m,
		   "  bounds_73ab: transactions=%lu committed=%lu refused=%lu rolled_back=%lu no_change=%lu commits=%lu event_dropped=%lu unattributed=%lu invalid_generation=%lu invalid_zone=%lu invalid_interval=%lu summary_mismatch=%lu provisional_before_commit=%lu next_transaction=%llu event_count=%u event_next_seq=%llu\n",
		   mz->bounds_transaction_total,
		   mz->bounds_outcome_committed,
		   mz->bounds_outcome_refused,
		   mz->bounds_outcome_rolled_back,
		   mz->bounds_outcome_no_change,
		   mz->bounds_commit_total,
		   mz->bounds_change_event_dropped,
		   mz->bounds_change_unattributed,
		   mz->bounds_change_invalid_generation,
		   mz->bounds_change_invalid_zone,
		   mz->bounds_change_invalid_interval,
		   mz->bounds_change_summary_mismatch,
		   mz->provisional_bounds_published_before_transaction_commit,
		   (unsigned long long)mz->bounds_transaction_next_id,
		   mz->bounds_eventlog_count,
		   (unsigned long long)mz->bounds_eventlog_next_seq);
	seq_printf(m,
		   "  purity_audit_73ab: enabled=%d attempted=%lu success=%lu skipped_disabled=%lu no_window=%lu invalid_interval=%lu budget_exhausted=%lu epoch=%lu interval=[%u,%u] window=[%u,%u] scanned_pageblocks=%u free_pages=%lu eligible_migratable_pages=%lu migrated_pages=%lu isolated_pages=%lu unevictable_pages=%lu busy_or_refused_pages=%lu other_non_migratable_pages=%lu unknown_pages=%lu pinned_confirmed_pages=%lu possibly_pinned_pages=%lu thp_pages=%lu compound_pages=%lu unsafe_pageblocks=%lu movable_clean_pageblocks=%lu hybrid_pageblocks=%lu unmovable_pageblocks=%lu other_pageblocks=%lu\n",
		   READ_ONCE(madoki_window_purity_audit_enabled),
		   mz->window_purity_audit_attempted,
		   mz->window_purity_audit_success,
		   mz->window_purity_audit_skipped_disabled,
		   mz->window_purity_audit_no_window,
		   mz->window_purity_audit_invalid_interval,
		   mz->window_purity_audit_budget_exhausted,
		   mz->window_purity_audit_epoch,
		   mz->window_purity_audit_last_start_pb,
		   mz->window_purity_audit_last_end_pb,
		   mz->window_purity_audit_last_window_left_pb,
		   mz->window_purity_audit_last_window_right_pb,
		   mz->window_purity_audit_last_scanned_pageblocks,
		   mz->window_purity_audit_last_free_pages,
		   mz->window_purity_audit_last_eligible_migratable_pages,
		   mz->window_purity_audit_last_migrated_pages,
		   mz->window_purity_audit_last_isolated_pages,
		   mz->window_purity_audit_last_unevictable_pages,
		   mz->window_purity_audit_last_busy_or_refused_pages,
		   mz->window_purity_audit_last_other_non_migratable_pages,
		   mz->window_purity_audit_last_unknown_pages,
		   mz->window_purity_audit_last_pinned_confirmed_pages,
		   mz->window_purity_audit_last_possibly_pinned_pages,
		   mz->window_purity_audit_last_thp_pages,
		   mz->window_purity_audit_last_compound_pages,
		   mz->window_purity_audit_last_unsafe_pageblocks,
		   mz->window_purity_audit_last_movable_clean_pageblocks,
		   mz->window_purity_audit_last_hybrid_pageblocks,
		   mz->window_purity_audit_last_unmovable_pageblocks,
		   mz->window_purity_audit_last_other_pageblocks);
	seq_printf(m,
		   "  test_seed_expand_right: attempted=%lu success=%lu failed=%lu target_pb=%u target_pfn=[%lu,%lu) buddy_order=%u buddy_pb=[%u,%u] right_before=%u\n",
		   mz->test_seed_expand_right_attempted,
		   mz->test_seed_expand_right_success,
		   mz->test_seed_expand_right_failed,
		   mz->test_seed_expand_right_target_pb,
		   mz->test_seed_expand_right_target_start_pfn,
		   mz->test_seed_expand_right_target_end_pfn,
		   mz->test_seed_expand_right_buddy_order,
		   mz->test_seed_expand_right_buddy_start_pb,
		   mz->test_seed_expand_right_buddy_end_pb,
		   mz->test_seed_expand_right_right_before);
	seq_printf(m,
		   "  73ac_direct_seed: attempted=%lu success=%lu failed=%lu order=%u candidate_pfn=%lu candidate_pb=[%u,%u] replacement_pfn=%lu replacement_pb=[%u,%u] window=[%u,%u]\n",
		   mz->madoki_73ac_direct_seed_attempted,
		   mz->madoki_73ac_direct_seed_success,
		   mz->madoki_73ac_direct_seed_failed,
		   mz->madoki_73ac_direct_seed_order,
		   mz->madoki_73ac_direct_seed_candidate_pfn,
		   mz->madoki_73ac_direct_seed_candidate_start_pb,
		   mz->madoki_73ac_direct_seed_candidate_end_pb,
		   mz->madoki_73ac_direct_seed_replacement_pfn,
		   mz->madoki_73ac_direct_seed_replacement_start_pb,
		   mz->madoki_73ac_direct_seed_replacement_end_pb,
		   mz->madoki_73ac_direct_seed_window_left_pb,
		   mz->madoki_73ac_direct_seed_window_right_pb);
	seq_printf(m,
		   "  73ac_bestfit_seed: attempted=%lu success=%lu failed=%lu order=%u mt=%u class=%u risk=%lu candidate_pfn=%lu candidate_pb=[%u,%u] window=[%u,%u]\n",
		   mz->madoki_73ac_bestfit_seed_attempted,
		   mz->madoki_73ac_bestfit_seed_success,
		   mz->madoki_73ac_bestfit_seed_failed,
		   mz->madoki_73ac_bestfit_seed_order,
		   mz->madoki_73ac_bestfit_seed_migratetype,
		   mz->madoki_73ac_bestfit_seed_class,
		   mz->madoki_73ac_bestfit_seed_risk,
		   mz->madoki_73ac_bestfit_seed_candidate_pfn,
		   mz->madoki_73ac_bestfit_seed_candidate_start_pb,
		   mz->madoki_73ac_bestfit_seed_candidate_end_pb,
		   mz->madoki_73ac_bestfit_seed_window_left_pb,
		   mz->madoki_73ac_bestfit_seed_window_right_pb);
	seq_printf(m,
		   "  73ac_fallback_seed: attempted=%lu success=%lu failed=%lu prepare_attempted=%lu prepare_converted=%lu prepare_limit_hit=%lu prepare_no_pair=%lu prepare_existing_fallback=%lu prepare_target_order=%u prepare_from_mt=%u prepare_to_mt=%u order=%u current_order=%u fallback_mt=%u candidate_pfn=%lu candidate_pb=[%u,%u] replacement_pfn=%lu replacement_pb=[%u,%u] window=[%u,%u]\n",
		   mz->madoki_73ac_fallback_seed_attempted,
		   mz->madoki_73ac_fallback_seed_success,
		   mz->madoki_73ac_fallback_seed_failed,
		   mz->madoki_73ac_fallback_seed_prepare_attempted,
		   mz->madoki_73ac_fallback_seed_prepare_converted,
		   mz->madoki_73ac_fallback_seed_prepare_limit_hit,
		   mz->madoki_73ac_fallback_seed_prepare_no_pair,
		   mz->madoki_73ac_fallback_seed_prepare_existing_fallback,
		   mz->madoki_73ac_fallback_seed_prepare_target_order,
		   mz->madoki_73ac_fallback_seed_prepare_from_mt,
		   mz->madoki_73ac_fallback_seed_prepare_to_mt,
		   mz->madoki_73ac_fallback_seed_order,
		   mz->madoki_73ac_fallback_seed_current_order,
		   mz->madoki_73ac_fallback_seed_fallback_mt,
		   mz->madoki_73ac_fallback_seed_candidate_pfn,
		   mz->madoki_73ac_fallback_seed_candidate_start_pb,
		   mz->madoki_73ac_fallback_seed_candidate_end_pb,
		   mz->madoki_73ac_fallback_seed_replacement_pfn,
		   mz->madoki_73ac_fallback_seed_replacement_start_pb,
		   mz->madoki_73ac_fallback_seed_replacement_end_pb,
		   mz->madoki_73ac_fallback_seed_window_left_pb,
		   mz->madoki_73ac_fallback_seed_window_right_pb);
	seq_printf(m,
		   "  73ac_fallback_seed_diag: reason=%u order=%u mt=%u candidate_pfn=%lu candidate_pb=[%u,%u] replacement_pfn=%lu replacement_pb=[%u,%u] skip_pcp=%lu movable_available=%lu cannot_steal=%lu no_fallback_list=%lu invalid_candidate=%lu no_replacement=%lu setup_failed=%lu range_failed=%lu\n",
		   mz->madoki_73ac_fallback_seed_diag_reason,
		   mz->madoki_73ac_fallback_seed_diag_order,
		   mz->madoki_73ac_fallback_seed_diag_mt,
		   mz->madoki_73ac_fallback_seed_diag_candidate_pfn,
		   mz->madoki_73ac_fallback_seed_diag_candidate_start_pb,
		   mz->madoki_73ac_fallback_seed_diag_candidate_end_pb,
		   mz->madoki_73ac_fallback_seed_diag_replacement_pfn,
		   mz->madoki_73ac_fallback_seed_diag_replacement_start_pb,
		   mz->madoki_73ac_fallback_seed_diag_replacement_end_pb,
		   mz->madoki_73ac_fallback_seed_diag_skip_pcp,
		   mz->madoki_73ac_fallback_seed_diag_movable_available,
		   mz->madoki_73ac_fallback_seed_diag_cannot_steal,
		   mz->madoki_73ac_fallback_seed_diag_no_fallback_list,
		   mz->madoki_73ac_fallback_seed_diag_invalid_candidate,
		   mz->madoki_73ac_fallback_seed_diag_no_replacement,
		   mz->madoki_73ac_fallback_seed_diag_setup_failed,
		   mz->madoki_73ac_fallback_seed_diag_range_failed);
	seq_printf(m,
		   "  test_seed_append_right: attempted=%lu success=%lu failed=%lu existing_window=[%u,%u] target_pb=%u target_pfn=[%lu,%lu) buddy_order=%u buddy_pb=[%u,%u] second_target_pb=%u second_target_pfn=[%lu,%lu) second_buddy_order=%u second_buddy_pb=[%u,%u] blocks_before=%lu extents_before=%lu target_clean_movable=%lu has_contained_buddy=%lu second_target_clean_movable=%lu second_has_contained_buddy=%lu two_targets=%lu\n",
		   mz->test_seed_append_right_attempted,
		   mz->test_seed_append_right_success,
		   mz->test_seed_append_right_failed,
		   mz->test_seed_append_right_existing_left_pb,
		   mz->test_seed_append_right_existing_right_pb,
		   mz->test_seed_append_right_target_pb,
		   mz->test_seed_append_right_target_start_pfn,
		   mz->test_seed_append_right_target_end_pfn,
		   mz->test_seed_append_right_buddy_order,
		   mz->test_seed_append_right_buddy_start_pb,
		   mz->test_seed_append_right_buddy_end_pb,
		   mz->test_seed_append_right_second_target_pb,
		   mz->test_seed_append_right_second_target_start_pfn,
		   mz->test_seed_append_right_second_target_end_pfn,
		   mz->test_seed_append_right_second_buddy_order,
		   mz->test_seed_append_right_second_buddy_start_pb,
		   mz->test_seed_append_right_second_buddy_end_pb,
		   mz->test_seed_append_right_blocks_before,
		   mz->test_seed_append_right_extents_before,
		   mz->test_seed_append_right_target_clean_movable,
		   mz->test_seed_append_right_has_contained_buddy,
		   mz->test_seed_append_right_second_target_clean_movable,
		   mz->test_seed_append_right_second_has_contained_buddy,
		   mz->test_seed_append_right_two_targets);
	seq_printf(m,
		   "  freshstate_setup: attempted=%lu success=%lu expected_no_candidate=%lu internal_failure=%lu epoch=%lu window=[%u,%u] anchor_pb=%u target_pb=%u target_pfn=[%lu,%lu) movable_pages=%lu free_pages=%lu blocks_before=%lu extents_before=%lu anchor_overlap=%lu anchor_contained=%lu\n",
		   mz->freshstate_setup_attempted,
		   mz->freshstate_setup_success,
		   mz->freshstate_setup_expected_no_candidate,
		   mz->freshstate_setup_internal_failure,
		   mz->freshstate_setup_epoch,
		   mz->freshstate_setup_window_left_pb,
		   mz->freshstate_setup_window_right_pb,
		   mz->freshstate_setup_anchor_pb,
		   mz->freshstate_setup_target_pb,
		   mz->freshstate_setup_target_start_pfn,
		   mz->freshstate_setup_target_end_pfn,
		   mz->freshstate_setup_target_movable_pages,
		   mz->freshstate_setup_target_free_pages,
		   mz->freshstate_setup_blocks_before,
		   mz->freshstate_setup_extents_before,
		   mz->freshstate_setup_anchor_overlap,
		   mz->freshstate_setup_anchor_contained);
	seq_printf(m,
		   "  freshstate_expand_chain: attempted=%lu setup_calls=%lu success=%lu prepare_calls=%lu drain_calls=%lu consume_calls=%lu no_pending=%lu lost_pending=%lu success_before=%lu success_after=%lu window_right_before=%u window_right_after=%u\n",
		   mz->freshstate_expand_chain_attempted,
		   mz->freshstate_expand_chain_setup_calls,
		   mz->freshstate_expand_chain_success,
		   mz->freshstate_expand_chain_prepare_calls,
		   mz->freshstate_expand_chain_drain_calls,
		   mz->freshstate_expand_chain_consume_calls,
		   mz->freshstate_expand_chain_no_pending,
		   mz->freshstate_expand_chain_lost_pending,
		   mz->freshstate_expand_chain_success_before,
		   mz->freshstate_expand_chain_success_after,
		   mz->freshstate_expand_chain_window_right_before,
		   mz->freshstate_expand_chain_window_right_after);
	seq_printf(m,
		   "  last_expand_selected: target_pb=%u target_pfn=[%lu,%lu) requested_order=%u selected_order=%u buddy_order=%u buddy_pb=[%u,%u] selected_pb=[%u,%u] selected_pfn=[%lu,%lu) right_before=%u right_after=%u alloc_pfn=%lu alloc_in_target=%u event_seq=%lu trigger_phase=%u workload_success=%lu debug_success=%lu\n",
		   mz->window_expand_last_target_pb,
		   mz->window_expand_last_target_start_pfn,
		   mz->window_expand_last_target_end_pfn,
		   mz->window_expand_last_requested_order,
		   mz->window_expand_last_selected_order,
		   mz->window_expand_last_buddy_order,
		   mz->window_expand_last_buddy_start_pb,
		   mz->window_expand_last_buddy_end_pb,
		   mz->window_expand_last_selected_start_pb,
		   mz->window_expand_last_selected_end_pb,
		   mz->window_expand_last_selected_start_pfn,
		   mz->window_expand_last_selected_end_pfn,
		   mz->window_expand_last_right_pb_before,
		   mz->window_expand_last_right_pb_after,
		   mz->window_expand_last_alloc_pfn,
		   mz->window_expand_last_alloc_in_selected_pageblock ? 1 : 0,
		   mz->window_expand_event_seq,
		   mz->window_expand_last_trigger_phase,
		   mz->window_expand_success_workload_phase,
		   mz->window_expand_success_debug_trigger_phase);
	seq_printf(m,
		   "  expanded_supply: seen=%lu remaining_pages_attached=%lu consumed=%lu allocated_from_metadata=%lu allocated_from_previous=%lu previous_pb=[%u,%u] last_consumed_pb=[%u,%u] bulk_attempted=%lu bulk_success=%lu bulk_pages=%lu\n",
		   mz->expanded_block_supply_seen,
		   mz->window_expand_remaining_pages_attached,
		   mz->expanded_block_supply_consumed,
		   mz->allocated_from_expanded_metadata,
		   mz->allocated_from_previous_expand_supply,
		   mz->window_expand_previous_supply_start_pb,
		   mz->window_expand_previous_supply_end_pb,
		   mz->window_expand_last_consumed_supply_start_pb,
		   mz->window_expand_last_consumed_supply_end_pb,
		   mz->bulk_refill_from_expanded_block_attempted,
		   mz->bulk_refill_from_expanded_block_success,
		   mz->bulk_refill_from_expanded_block_pages);
	seq_printf(m,
		   "  shrink_73j: attempted=%lu right_attempted=%lu success=%lu right_success=%lu release_attempted=%lu release_success=%lu release_failed=%lu last_right=%u->%u removed_pb=%u released_pb=%u blocks_after=%lu stale_after=%lu removed_reused_metadata=%lu\n",
		   mz->window_shrink_attempted,
		   mz->window_shrink_right_attempted,
		   mz->window_shrink_success,
		   mz->window_shrink_right_success,
		   mz->window_shrink_release_right_attempted,
		   mz->window_shrink_release_right_success,
		   mz->window_shrink_release_right_failed,
		   mz->window_shrink_last_right_before,
		   mz->window_shrink_last_right_after,
		   mz->window_shrink_last_removed_pb,
		   mz->window_shrink_last_released_pb,
		   mz->window_shrink_blocks_covered_after_shrink,
		   mz->window_shrink_stale_after_shrink,
		   mz->window_shrink_removed_block_reused_as_metadata);
	seq_printf(m,
		   "  movable_exclusion_73j: movable_pages=%lu excluded_pages=%lu movable_only_seen=%lu movable_only_excluded=%lu unknown_pages=%lu immovable_pages=%lu free_pages=%lu last_pb=%u last_counts free=%lu movable=%lu immovable=%lu unknown=%lu\n",
		   mz->movable_page_seen,
		   mz->movable_page_excluded_from_immovable_window,
		   mz->movable_only_pageblock_seen,
		   mz->movable_only_pageblock_excluded,
		   mz->unknown_page_seen,
		   mz->immovable_page_seen,
		   mz->free_page_seen,
		   mz->movable_exclusion_last_pb,
		   mz->movable_exclusion_last_free_pages,
		   mz->movable_exclusion_last_movable_pages,
		   mz->movable_exclusion_last_immovable_pages,
		   mz->movable_exclusion_last_unknown_pages);
	seq_printf(m,
		   "  anchor_73v: generation=%lu anchors=%lu anchor_pb=[%u,%u] window_pb=[%u,%u] movable_excluded=%lu empty_reason=%u scans=%lu empty=%lu overlap_ok=%lu overlap_fail=%lu drift_refused=%lu repair_ok=%lu repair_fail=%lu movable_only_refused=%lu\n",
		   mz->window_anchor_generation,
		   mz->window_anchor_last_count,
		   mz->window_anchor_last_min_pb,
		   mz->window_anchor_last_max_pb,
		   mz->window_anchor_last_window_left_pb,
		   mz->window_anchor_last_window_right_pb,
		   mz->window_anchor_last_movable_excluded,
		   mz->window_anchor_last_empty_reason,
		   mz->window_anchor_scan_success,
		   mz->window_anchor_scan_empty_expected,
		   mz->window_anchor_overlap_success,
		   mz->window_anchor_overlap_failure,
		   mz->window_anchor_drift_refused,
		   mz->window_anchor_repair_success,
		   mz->window_anchor_repair_failed_internal,
		   mz->window_anchor_movable_only_refused);
	seq_printf(m,
		   "  migration_dryrun_73j: attempted=%lu success=%lu no_destination=%lu source_movable_pages=%lu dest_outside_window=%lu dest_inside_window_rejected=%lu migration_required_for_shrink=%lu real_migration_not_attempted=%lu source_pb=%u dest_pb=%u\n",
		   mz->migration_dryrun_attempted,
		   mz->migration_dryrun_success,
		   mz->migration_dryrun_no_destination,
		   mz->migration_dryrun_source_movable_pages,
		   mz->migration_dryrun_dest_outside_window,
		   mz->migration_dryrun_dest_inside_window_rejected,
		   mz->migration_required_for_shrink,
		   mz->migration_not_attempted_in_73J,
		   mz->migration_dryrun_last_source_pb,
		   mz->migration_dryrun_last_dest_pb);
	seq_printf(m,
		   "  shrink_73k: candidate_scanned=%lu empty_success=%lu free_success=%lu seen_movable_nonblocking=%lu pending_migration_movable=%lu refused_live_movable=%lu refused_consumed_supply=%lu removed_no_coverage=%lu live_movable_not_removed=%lu\n",
		   mz->shrink_candidate_scanned,
		   mz->shrink_empty_boundary_success,
		   mz->shrink_free_boundary_success,
		   mz->shrink_seen_movable_nonblocking,
		   mz->shrink_pending_migration_movable,
		   mz->shrink_refused_live_movable_without_migration,
		   mz->shrink_refused_consumed_supply,
		   mz->shrink_removed_block_has_no_coverage,
		   mz->shrink_live_movable_not_removed);
	seq_printf(m,
		   "  boundary_movable_73k: seed_attempted=%lu seed_success=%lu seed_failed=%lu left_pb=%u right_pb=%u source_movable_pages=%lu\n",
		   mz->boundary_movable_seed_attempted,
		   mz->boundary_movable_seed_success,
		   mz->boundary_movable_seed_failed,
		   mz->boundary_movable_seed_left_pb,
		   mz->boundary_movable_seed_right_pb,
		   mz->boundary_movable_seed_source_movable_pages);
	seq_printf(m,
		   "  boundary_migration_dryrun_73k: attempted=%lu success=%lu source_is_current=%lu source_not_current_rejected=%lu dest_is_source_rejected=%lu dest_metadata_rejected=%lu real_migration_not_attempted=%lu source_pb=%u dest_pb=%u\n",
		   mz->migration_dryrun_boundary_attempted,
		   mz->migration_dryrun_boundary_success,
		   mz->migration_dryrun_source_is_current_boundary,
		   mz->migration_dryrun_source_not_current_boundary_rejected,
		   mz->migration_dryrun_dest_is_source_rejected,
		   mz->migration_dryrun_dest_uses_madoki_metadata_rejected,
		   mz->migration_not_attempted_real,
		   mz->migration_dryrun_last_source_pb,
		   mz->migration_dryrun_last_dest_pb);
	seq_printf(m,
		   "  boundary_state_73m: run_id=%llu state=%s active=%u guard_active=%u started=%lu completed=%lu aborted_expected=%lu failed_internal=%lu invalid_transition=%lu source_pb=%u old=[%u,%u] new=[%u,%u] source_is_current_right=%lu shrink_source_matches_migration_source=%lu stale_active_after_return=%lu left_isolated_after_return=%lu\n",
		   (unsigned long long)mz->boundary_state_run_id,
		   madoki_boundary_state_machine_name(mz->boundary_state_current),
		   mz->boundary_state_run_active ? 1 : 0,
		   mz->boundary_guard_in_progress ? 1 : 0,
		   mz->boundary_state_run_started,
		   mz->boundary_state_run_completed,
		   mz->boundary_state_run_aborted_expected,
		   mz->boundary_state_run_failed_internal,
		   mz->boundary_state_invalid_transition,
		   mz->boundary_state_source_pb,
		   mz->boundary_state_old_left,
		   mz->boundary_state_old_right,
		   mz->boundary_state_new_left,
		   mz->boundary_state_new_right,
		   mz->boundary_state_source_is_current_right,
		   mz->boundary_state_shrink_source_matches_migration_source,
		   mz->boundary_state_stale_active_after_return,
		   mz->boundary_state_left_isolated_after_return);
	seq_printf(m,
		   "  guarded_migrate_shrink_73m: sequence_attempted=%lu sequence_success=%lu cycle_attempted=%lu cycle_success=%lu cycle_failed=%lu distinct_source_pbs=%lu source_pb_last=%u right=%u->%u pages_attempted=%lu pages_succeeded=%lu pages_failed=%lu left_isolated=%lu removed_no_coverage=%lu removed_no_metadata=%lu removed_no_live_movable=%lu check_passed=%lu stale_after=%lu no_repollution=%lu repollution_seen=%lu reclassify_safe=%lu reclassify_not_safe=%lu\n",
		   mz->boundary_guarded_sequence_attempted,
		   mz->boundary_guarded_sequence_success,
		   mz->guarded_migrate_shrink_cycle_attempted,
		   mz->guarded_migrate_shrink_cycle_success,
		   mz->guarded_migrate_shrink_cycle_failed,
		   mz->guarded_migrate_shrink_distinct_source_pbs,
		   mz->guarded_migrate_shrink_source_pb_last,
		   mz->guarded_migrate_shrink_old_right_last,
		   mz->guarded_migrate_shrink_new_right_last,
		   mz->guarded_migrate_shrink_pages_attempted_total,
		   mz->guarded_migrate_shrink_pages_succeeded_total,
		   mz->guarded_migrate_shrink_pages_failed_total,
		   mz->guarded_migrate_shrink_left_isolated_pages,
		   mz->guarded_migrate_shrink_removed_block_no_coverage,
		   mz->guarded_migrate_shrink_removed_block_no_metadata,
		   mz->guarded_migrate_shrink_removed_block_no_live_movable,
		   mz->guarded_migrate_shrink_check_passed,
		   mz->guarded_migrate_shrink_stale_after,
		   mz->boundary_no_repollution_before_shrink,
		   mz->boundary_repollution_seen_before_shrink,
		   mz->boundary_reclassify_safe_for_shrink,
		   mz->boundary_reclassify_not_safe_for_shrink);
	seq_printf(m,
		   "  boundary_worker_73n: run_id=%llu active=%u queue_success=%lu completed=%lu expected_aborted=%lu failed_internal=%lu source_pb=%u expected_source_pb=%u old=[%u,%u] new=[%u,%u] generation=%lu source_is_current_right=%lu wrong_boundary_rejected=%lu left_isolated_after=%lu stale_after=%lu eventlog_written=%lu eventlog_dropped=%lu cycle_success=%lu distinct_source_pbs=%lu stress_active=%u stress_rc=%ld\n",
		   (unsigned long long)mz->boundary_worker_run_id,
		   mz->boundary_worker_active_state ? 1 : 0,
		   mz->boundary_worker_queue_success,
		   mz->boundary_worker_completed,
		   mz->boundary_worker_expected_aborted,
		   mz->boundary_worker_failed_internal,
		   mz->boundary_worker_source_pb,
		   mz->boundary_worker_expected_source_pb,
		   mz->boundary_worker_old_left,
		   mz->boundary_worker_old_right,
		   mz->boundary_worker_new_left,
		   mz->boundary_worker_new_right,
		   mz->boundary_worker_window_generation_seen,
		   mz->boundary_worker_source_is_current_right,
		   mz->boundary_worker_wrong_boundary_shrink_rejected,
		   mz->boundary_worker_left_isolated_after_return,
		   mz->boundary_worker_stale_state_after_return,
		   mz->boundary_eventlog_events_written,
		   mz->boundary_eventlog_events_dropped,
		   mz->worker_migrate_shrink_cycle_success,
		   mz->worker_migrate_shrink_distinct_source_pbs,
		   mz->worker_concurrent_stress_active ? 1 : 0,
		   mz->worker_concurrent_stress_rc);
	seq_printf(m,
		   "  movable_scheduler_73T: enabled=%d pending=%lu inflight=%lu epoch=%lu attempted=%lu success=%lu expected=%lu no_candidate=%lu internal=%lu max_cycles_hit=%lu busy_loop_guard=%lu final_disabled=%lu final_no_pending=%lu stress_active=%d stress_rc=%ld\n",
		   READ_ONCE(madoki_movable_scheduler_enabled),
		   mz->movable_scheduler_pending_work,
		   mz->movable_scheduler_inflight,
		   mz->movable_scheduler_epoch,
		   mz->movable_scheduler_cycle_attempted,
		   mz->movable_scheduler_cycle_success,
		   mz->movable_scheduler_cycle_expected_refusal,
		   mz->movable_scheduler_cycle_no_candidate_expected,
		   mz->movable_scheduler_cycle_failed_internal,
		   mz->movable_scheduler_cycle_max_cycles_hit,
		   mz->movable_scheduler_cycle_busy_loop_guard_hit,
		   mz->movable_scheduler_final_disabled_confirmed,
		   mz->movable_scheduler_final_no_pending_work,
		   mz->scheduler_concurrent_stress_active ? 1 : 0,
		   mz->scheduler_concurrent_stress_rc);
	if (mz->window_bestfit_pre_last_success_valid)
		seq_printf(m,
			   "  last_bestfit_success: nid=%d zone=%s pfn=%lu pb=[%u,%u] order=%u in_window=%d\n",
			   pgdat->node_id, zone->name,
			   mz->window_bestfit_pre_last_success_pfn,
			   mz->window_bestfit_pre_last_success_start_pb,
			   mz->window_bestfit_pre_last_success_end_pb,
			   mz->window_bestfit_pre_last_success_order,
			   mz->window_bestfit_pre_last_success_in_window ? 1 : 0);
	else
		seq_puts(m, "  last_bestfit_success: none\n");
	seq_puts(m, "  block_state:\n");
	madoki_debug_print_block_counts(m, "all", &counts.all, true);
	madoki_debug_print_block_counts(m, "in_window", &counts.in_window, false);
	madoki_debug_print_block_counts(m, "off_window", &counts.off_window, false);
	seq_puts(m, "  window_pageblock_migratetype:\n");
	madoki_debug_print_mt_counts(m, "    ", &mt_counts);
	seq_printf(m, "  window_pageblock_guard_would_reprotect_current: %lu\n",
		   mt_counts.movable);
	seq_puts(m, "  violations:\n");
	seq_printf(m, "    off_window_unmovable: %lu\n",
		   mz->off_window_unmovable_current);
	seq_printf(m, "    off_window_hybrid: %lu\n",
		   mz->off_window_hybrid_current);
	seq_printf(m, "    off_window_unmovable_events_total: %lu\n",
		   mz->off_window_unmovable_events_total);
	seq_printf(m, "    off_window_hybrid_events_total: %lu\n",
		   mz->off_window_hybrid_events_total);
	seq_puts(m, "  addr_tree:\n");
	seq_printf(m, "    nodes: %u\n", check.nodes);
	seq_printf(m, "    selectable_nodes: %u\n", check.selectable_nodes);
	seq_printf(m, "    bulk_unusable_nodes: %u\n",
		   check.bulk_unusable_nodes);
	seq_printf(m, "    blocks_covered: %u\n", check.blocks_covered);
	seq_printf(m, "    largest_extent: %u\n", check.largest_extent);
	seq_printf(m, "    rb_ok: %d\n", check.rb_ok ? 1 : 0);
	seq_printf(m, "    overlap_errors: %u\n", check.overlap_errors);
	seq_printf(m, "    out_of_window_errors: %u\n",
		   check.out_of_window_errors);
	if (check.stale_state_available)
		seq_printf(m, "    stale_state_errors: %u\n",
			   check.stale_state_errors);
	else
		seq_puts(m, "    stale_state_errors: unavailable\n");
	if (ret)
		seq_printf(m, "    rebuild_error: %d\n", ret);
	seq_puts(m, "  evac:\n");
	seq_printf(m, "    attempts: %lu\n", mz->boundary_evac_attempt);
	seq_printf(m, "    success: %lu\n", mz->boundary_evac_success);
	seq_printf(m, "    fallback: %lu\n", mz->boundary_evac_fallback);
	if (mz->last_boundary_evac_candidate_pb == U32_MAX)
		seq_puts(m, "    last_candidate_pb: none\n");
	else
		seq_printf(m, "    last_candidate_pb: %u\n",
			   mz->last_boundary_evac_candidate_pb);
	seq_printf(m, "    last_direction: %s\n",
		   madoki_debug_boundary_evac_direction(
			   mz->last_boundary_evac_direction));
	seq_printf(m, "    last_scanned_pageblocks: %u\n",
		   mz->last_boundary_evac_scanned_pageblocks);
	seq_printf(m, "    last_added_pageblocks: %u\n",
		   mz->last_boundary_evac_added_pageblocks);
	seq_printf(m, "    last_pages_isolated: %u\n",
		   mz->last_boundary_evac_pages_isolated);
	seq_printf(m, "    last_pages_migrated: %u\n",
		   mz->last_boundary_evac_pages_migrated);
	seq_printf(m, "    last_pages_failed: %u\n",
		   mz->last_boundary_evac_pages_failed);
	seq_printf(m, "    last_result: %s\n",
		   madoki_debug_boundary_evac_result(
			   mz->last_boundary_evac_result));
	seq_printf(m, "    window_movable_scan_cursor_pfn: %lu\n",
		   mz->window_movable_scan_cursor_pfn);
	seq_putc(m, '\n');
}

static int madoki_state_show(struct seq_file *m, void *unused)
{
	seq_printf(m, "Madoki: enabled=1 dryrun=%d",
		   READ_ONCE(madoki_dryrun_enabled));
	seq_printf(m, " pre_fallback_evac=%d",
		   READ_ONCE(madoki_pre_fallback_evac_enabled));
	seq_printf(m, " bulk_refill=%d", READ_ONCE(madoki_bulk_refill_enabled));
	seq_printf(m, " window_expand=%d",
		   READ_ONCE(madoki_window_expand_enabled));
	seq_printf(m, " window_expand_direct_boundary=%d",
		   READ_ONCE(madoki_window_expand_direct_boundary_enabled));
	seq_printf(m, " window_expand_trigger_phase=%u",
		   READ_ONCE(madoki_window_expand_trigger_phase));
	seq_printf(m, " fallback_filter=%d",
		   READ_ONCE(madoki_fallback_filter_enabled));
	seq_printf(m, " fallback_filter_validate_first=%d",
		   READ_ONCE(madoki_fallback_filter_validate_first_enabled));
	seq_printf(m, " window_bestfit=%d",
		   READ_ONCE(madoki_window_bestfit_enabled));
	seq_printf(m, " window_bestfit_pcp_refill=%d",
		   READ_ONCE(madoki_window_bestfit_pcp_refill_enabled));
	seq_printf(m, " window_unmovable_prefer=%d",
		   READ_ONCE(madoki_window_unmovable_prefer_enabled));
	seq_printf(m, " source_attribution=%d",
		   READ_ONCE(madoki_source_attribution_enabled));
	seq_printf(m, " window_movable_exclude=%d",
		   READ_ONCE(madoki_window_movable_exclude_enabled));
	seq_printf(m, " window_pageblock_guard=%d",
		   READ_ONCE(madoki_window_pageblock_guard_enabled));
	seq_printf(m, " window_movable_evict=%d",
		   READ_ONCE(madoki_window_movable_evict_enabled));
	seq_printf(m, " window_movable_evict_dryrun=%d",
		   READ_ONCE(madoki_window_movable_evict_dryrun));
	seq_printf(m, " window_expand_boundary_prepare=%d",
		   READ_ONCE(madoki_window_expand_boundary_prepare_enabled));
	seq_printf(m, " window_expand_boundary_drain=%d",
		   READ_ONCE(madoki_window_expand_boundary_drain_enabled));
	seq_printf(m, " window_expand_boundary_thp_drain=%d",
		   READ_ONCE(madoki_window_expand_boundary_thp_drain_enabled));
	seq_printf(m, " window_movable_evict_budget_pages=%u",
		   READ_ONCE(madoki_window_movable_evict_budget_pages));
	seq_printf(m, " window_activation_max_pageblocks=%u",
		   READ_ONCE(madoki_window_activation_max_pageblocks));
	seq_printf(m, " window_internal_refresh_scan_budget_pageblocks=%u",
		   READ_ONCE(madoki_window_internal_refresh_scan_budget_pageblocks));
	seq_printf(m, " window_internal_refresh_adopt_budget_pageblocks=%u",
		   READ_ONCE(madoki_window_internal_refresh_adopt_budget_pageblocks));
	seq_printf(m, " window_purity_audit_enabled=%d",
		   READ_ONCE(madoki_window_purity_audit_enabled));
	seq_printf(m, " window_purity_audit_start_pb=%u",
		   READ_ONCE(madoki_window_purity_audit_start_pb));
	seq_printf(m, " window_purity_audit_pageblocks=%u",
		   READ_ONCE(madoki_window_purity_audit_pageblocks));
	seq_printf(m, " movable_scheduler_enabled=%d",
		   READ_ONCE(madoki_movable_scheduler_enabled));
	seq_printf(m, " movable_scheduler_max_cycles=%u",
		   READ_ONCE(madoki_movable_scheduler_max_cycles));
	seq_printf(m, " movable_scheduler_max_pages_per_cycle=%u",
		   READ_ONCE(madoki_movable_scheduler_max_pages_per_cycle));
	seq_printf(m, " movable_scheduler_max_runtime_ms=%u",
		   READ_ONCE(madoki_movable_scheduler_max_runtime_ms));
	seq_printf(m, " movable_scheduler_interval_ms=%u",
		   READ_ONCE(madoki_movable_scheduler_interval_ms));
	seq_printf(m, " movable_scheduler_retry_budget=%u",
		   READ_ONCE(madoki_movable_scheduler_retry_budget));
	seq_printf(m,
		   " window_movable_evict_batch_pages=%u phase=4B+72B1+71C10\n",
		   READ_ONCE(madoki_window_movable_evict_batch_pages));
	madoki_debug_walk_zones(m, madoki_state_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_state);

static void madoki_debug_print_density_counts(struct seq_file *m,
					      const char *name,
					      struct madoki_debug_density_counts *counts)
{
	int bucket;

	seq_printf(m, "    %s:\n", name);
	seq_printf(m, "      uh_pageblocks: %lu\n", counts->uh_pageblocks);
	seq_printf(m, "      unmovable_pages: %lu\n", counts->unmovable_pages);
	seq_printf(m, "      zero: %lu\n", counts->zero);
	seq_printf(m, "      blocked_exactly_1: %lu\n",
		   counts->blocked_exactly_1);
	seq_printf(m, "      blocked_2_8: %lu\n", counts->blocked_2_8);
	seq_printf(m, "      dense_unmovable: %lu\n",
		   counts->dense_unmovable);
	seq_puts(m, "      buckets:\n");
	for (bucket = 0; bucket < MADOKI_DEBUG_DENSITY_BUCKETS; bucket++)
		seq_printf(m, "        %s: %lu\n",
			   madoki_debug_density_bucket_name(bucket),
			   counts->buckets[bucket]);
}

static void madoki_density_show_zone(struct seq_file *m, pg_data_t *pgdat,
				     struct zone *zone)
{
	struct madoki_debug_density density;
	struct madoki_zone *mz = &zone->immobile.madoki;

	if (!madoki_managed_zone(zone))
		return;

	madoki_debug_collect_density(zone, mz, &density);

	seq_printf(m, "Node %d, zone %s:\n", pgdat->node_id, zone->name);
	seq_printf(m, "  pages_per_pageblock: %lu\n", pageblock_nr_pages);
	seq_puts(m, "  unmovable_page_density:\n");
	madoki_debug_print_density_counts(m, "in_window", &density.in_window);
	madoki_debug_print_density_counts(m, "off_window", &density.off_window);
}

static int madoki_density_show(struct seq_file *m, void *unused)
{
	seq_puts(m, "Madoki U/H pageblock unmovable-page density\n");
	madoki_debug_walk_zones(m, madoki_density_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_density);

static void madoki_quality_show_zone(struct seq_file *m, pg_data_t *pgdat,
				     struct zone *zone)
{
	struct madoki_debug_state_counts counts;
	struct madoki_debug_density density;
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long largest_in_clean_run = 0;
	unsigned long largest_off_clean_run = 0;
	unsigned long current_in_clean_run = 0;
	unsigned long current_off_clean_run = 0;
	unsigned long pcp_success;
	unsigned long new_polluted;
	unsigned long dense_sources;
	unsigned long active_samples;
	unsigned long pending_samples;
	unsigned long flags;
	bool initialized;
	bool window_empty;
	u32 window_blocks;
	u32 pb;

	if (!madoki_managed_zone(zone))
		return;

	madoki_debug_collect_density(zone, mz, &density);
	madoki_debug_collect_block_counts(zone, mz, &counts);

	initialized = READ_ONCE(mz->initialized);
	window_empty = READ_ONCE(mz->window_empty);
	window_blocks = initialized && !window_empty ?
		READ_ONCE(mz->window_right_pb) -
		READ_ONCE(mz->window_left_pb) + 1 : 0;

	if (initialized) {
		u32 nr_pageblocks = READ_ONCE(mz->nr_pageblocks);

		for (pb = 0; pb < nr_pageblocks; pb++) {
			enum madoki_pageblock_state state;
			unsigned long start_pfn, end_pfn;
			bool in_window;

			if (!madoki_debug_pageblock_snapshot(zone, mz, pb, &state,
							     &in_window,
							     &start_pfn,
							     &end_pfn)) {
				current_in_clean_run = 0;
				current_off_clean_run = 0;
				continue;
			}

			if (state != MADOKI_PAGEBLOCK_MOVABLE_CLEAN) {
				if (in_window)
					current_in_clean_run = 0;
				else
					current_off_clean_run = 0;
				continue;
			}

			if (in_window) {
				current_off_clean_run = 0;
				current_in_clean_run++;
				largest_in_clean_run = max(largest_in_clean_run,
							   current_in_clean_run);
			} else {
				current_in_clean_run = 0;
				current_off_clean_run++;
				largest_off_clean_run = max(largest_off_clean_run,
							    current_off_clean_run);
			}
			cond_resched();
		}
	}

	spin_lock_irqsave(mz->lock, flags);
	pcp_success = mz->window_bestfit_pcp_refill_alloc_success;
	new_polluted = mz->window_pb_movable_clean_to_hybrid +
		       mz->offwindow_pb_movable_clean_to_hybrid;
	dense_sources = mz->pcp_attr_source_window_dense_unmovable_pb;
	active_samples = mz->pcp_attr_lifetime_sample_active;
	pending_samples = mz->pcp_attr_lifetime_pending_alloc;
	spin_unlock_irqrestore(mz->lock, flags);

	seq_printf(m, "Node %d, zone %s:\n", pgdat->node_id, zone->name);
	seq_printf(m, "  window_pageblocks: %u\n", window_blocks);
	seq_printf(m, "  largest_movable_clean_run_in_window: %lu\n",
		   largest_in_clean_run);
	seq_printf(m, "  largest_movable_clean_run_off_window: %lu\n",
		   largest_off_clean_run);
	seq_puts(m, "  block_state:\n");
	madoki_debug_print_block_counts(m, "in_window", &counts.in_window, false);
	madoki_debug_print_block_counts(m, "off_window", &counts.off_window, false);
	seq_puts(m, "  density:\n");
	madoki_debug_print_density_counts(m, "in_window", &density.in_window);
	madoki_debug_print_density_counts(m, "off_window", &density.off_window);
	seq_puts(m, "  ratios:\n");
	seq_printf(m, "    pcp_successes: %lu\n", pcp_success);
	seq_printf(m, "    newly_polluted_pageblocks: %lu\n", new_polluted);
	seq_printf(m, "    pcp_success_per_new_polluted_pb_x1000: %llu\n",
		   new_polluted ? div64_ul((u64)pcp_success * 1000,
					   new_polluted) : 0);
	seq_printf(m, "    dense_unmovable_source_successes: %lu\n",
		   dense_sources);
	seq_printf(m, "    pcp_success_per_dense_source_x1000: %llu\n",
		   dense_sources ? div64_ul((u64)pcp_success * 1000,
					    dense_sources) : 0);
	seq_puts(m, "  cleanup_attribution:\n");
	seq_printf(m, "    free_attr_observed: %lu\n",
		   mz->free_attr_observed);
	seq_printf(m, "    free_attr_in_window: %lu\n",
		   mz->free_attr_in_window);
	seq_printf(m, "    free_attr_off_window: %lu\n",
		   mz->free_attr_off_window);
	seq_printf(m, "    offwindow_hybrid_to_lighter: %lu\n",
		   mz->offwindow_free_attr_transition_hybrid_to_lighter);
	seq_printf(m, "    offwindow_hybrid_to_clean: %lu\n",
		   mz->offwindow_free_attr_transition_hybrid_to_clean);
	seq_printf(m, "    offwindow_unmovable_to_hybrid: %lu\n",
		   mz->offwindow_free_attr_transition_unmovable_to_hybrid);
	seq_printf(m, "    offwindow_cleaned_all_blockers: %lu\n",
		   mz->offwindow_free_attr_transition_unmovable_or_hybrid_to_clean);
	seq_printf(m, "    offwindow_blocked_remaining: %lu\n",
		   mz->offwindow_free_attr_blocked_by_remaining_unmovable);
	seq_puts(m, "  lifetime_samples:\n");
	seq_printf(m, "    active_or_still_alive: %lu\n", active_samples);
	seq_printf(m, "    pending_allocation: %lu\n", pending_samples);
}

static int madoki_quality_show(struct seq_file *m, void *unused)
{
	seq_puts(m, "Madoki window quality and #69A attribution summary\n");
	madoki_debug_walk_zones(m, madoki_quality_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_quality);

static void madoki_counters_show_zone(struct seq_file *m, pg_data_t *pgdat,
				      struct zone *zone)
{
	struct madoki_debug_state_counts counts;
	struct madoki_debug_mt_counts mt_counts;
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	unsigned int i;

	if (!madoki_managed_zone(zone))
		return;

	madoki_debug_collect_block_counts(zone, mz, &counts);
	madoki_debug_collect_window_mts(zone, mz, &mt_counts);
	spin_lock_irqsave(mz->lock, flags);
	madoki_record_offwindow_current(mz, counts.off_window.unmovable,
					counts.off_window.hybrid);
	spin_unlock_irqrestore(mz->lock, flags);
	seq_printf(m, "Node %d, zone %s:\n", pgdat->node_id, zone->name);
	seq_puts(m, "  alloc:\n");
	seq_printf(m, "    unmovable_attempts: %lu\n",
		   mz->alloc_unmovable_attempts);
	seq_printf(m, "    pre_fallback_signal_set: %lu\n",
		   mz->pre_fallback_signal_set);
	seq_printf(m, "    pre_fallback_signal_seen_in_rmqueue_buddy: %lu\n",
		   mz->pre_fallback_signal_seen_in_rmqueue_buddy);
	seq_printf(m, "    pre_fallback_gate_disabled: %lu\n",
		   mz->pre_fallback_gate_disabled);
	seq_printf(m, "    rmqueue_bulk_unmovable: %lu\n",
		   mz->rmqueue_bulk_unmovable);
	seq_printf(m, "    rmqueue_bulk_unmovable_pages: %lu\n",
		   mz->rmqueue_bulk_unmovable_pages);
	seq_printf(m, "    rmqueue_bulk_unmovable_success: %lu\n",
		   mz->rmqueue_bulk_unmovable_success);
	seq_printf(m, "    bulk_unmovable_enter: %lu\n",
		   mz->bulk_unmovable_enter);
	seq_printf(m, "    bulk_unmovable_calls___rmqueue: %lu\n",
		   mz->bulk_unmovable_calls___rmqueue);
	seq_printf(m, "    bulk_unmovable___rmqueue_success: %lu\n",
		   mz->bulk_unmovable___rmqueue_success);
	seq_printf(m, "    bulk_unmovable___rmqueue_fail: %lu\n",
		   mz->bulk_unmovable___rmqueue_fail);
	seq_printf(m, "    bulk_unmovable_madoki_zone_eligible: %lu\n",
		   mz->bulk_unmovable_madoki_zone_eligible);
	seq_printf(m, "    bulk_unmovable_madoki_zone_ineligible: %lu\n",
		   mz->bulk_unmovable_madoki_zone_ineligible);
	seq_printf(m, "    bulk_unmovable_safe_fallback: %lu\n",
		   mz->bulk_unmovable_safe_fallback);
	seq_printf(m, "    bulk_unmovable_offwindow_allowed: %lu\n",
		   mz->bulk_unmovable_offwindow_allowed);
	seq_printf(m, "    direct_unmovable_safe_fallback: %lu\n",
		   mz->direct_unmovable_safe_fallback);
	seq_printf(m, "    direct_unmovable_offwindow_allowed: %lu\n",
		   mz->direct_unmovable_offwindow_allowed);
	seq_printf(m, "    window_unmovable_prefer_attempted: %lu\n",
		   mz->window_unmovable_prefer_attempted);
	seq_printf(m, "    window_unmovable_prefer_applied: %lu\n",
		   mz->window_unmovable_prefer_applied);
	seq_printf(m, "    window_unmovable_prefer_fallback: %lu\n",
		   mz->window_unmovable_prefer_fallback);
	seq_printf(m, "    window_unmovable_prefer_skipped_gate_off: %lu\n",
		   mz->window_unmovable_prefer_skipped_gate_off);
	seq_printf(m, "    window_unmovable_prefer_success_in_window: %lu\n",
		   mz->window_unmovable_prefer_success_in_window);
	seq_printf(m, "    window_unmovable_prefer_success_outside_window: %lu\n",
		   mz->window_unmovable_prefer_success_outside_window);
	seq_printf(m, "    window_bestfit_reach_unmovable_before_pcp: %lu\n",
		   mz->window_bestfit_reach_unmovable_before_pcp);
	seq_printf(m, "    window_bestfit_reach_pcp_allowed: %lu\n",
		   mz->window_bestfit_reach_pcp_allowed);
	seq_printf(m, "    window_bestfit_reach_pcp_existing_hit: %lu\n",
		   mz->window_bestfit_reach_pcp_existing_hit);
	seq_printf(m, "    window_bestfit_reach_pcp_refill_hit: %lu\n",
		   mz->window_bestfit_reach_pcp_refill_hit);
	seq_printf(m, "    window_bestfit_reach_pcp_miss: %lu\n",
		   mz->window_bestfit_reach_pcp_miss);
	seq_printf(m, "    window_bestfit_reach_direct_buddy: %lu\n",
		   mz->window_bestfit_reach_direct_buddy);
	seq_printf(m, "    window_bestfit_reach_bulk_refill: %lu\n",
		   mz->window_bestfit_reach_bulk_refill);
	seq_printf(m, "    window_bestfit_reach_bulk_refill_pages: %lu\n",
		   mz->window_bestfit_reach_bulk_refill_pages);
	seq_printf(m, "    window_bestfit_reach_skip_gate_off: %lu\n",
		   mz->window_bestfit_reach_skip_gate_off);
	seq_printf(m, "    window_bestfit_reach_skip_not_unmovable: %lu\n",
		   mz->window_bestfit_reach_skip_not_unmovable);
	seq_printf(m, "    window_bestfit_reach_skip_unmanaged_zone: %lu\n",
		   mz->window_bestfit_reach_skip_unmanaged_zone);
	seq_printf(m, "    window_bestfit_reach_skip_order: %lu\n",
		   mz->window_bestfit_reach_skip_order);
	seq_printf(m, "    window_bestfit_reach_skip_gfp_constraints: %lu\n",
		   mz->window_bestfit_reach_skip_gfp_constraints);
	seq_printf(m, "    window_bestfit_reach_skip_cma_or_isolate: %lu\n",
		   mz->window_bestfit_reach_skip_cma_or_isolate);
	seq_printf(m, "    window_bestfit_reach_skip_highatomic: %lu\n",
		   mz->window_bestfit_reach_skip_highatomic);
	seq_printf(m, "    window_bestfit_reach_skip_no_window: %lu\n",
		   mz->window_bestfit_reach_skip_no_window);
	seq_printf(m, "    window_bestfit_reach_candidate_lookup_empty: %lu\n",
		   mz->window_bestfit_reach_candidate_lookup_empty);
	seq_printf(m, "    window_bestfit_reach_candidate_rejected_outside_window: %lu\n",
		   mz->window_bestfit_reach_candidate_rejected_outside_window);
	seq_printf(m, "    window_bestfit_reach_interval_dirty_seen: %lu\n",
		   mz->window_bestfit_reach_interval_dirty_seen);
	seq_printf(m, "    window_bestfit_reach_interval_reuse_seen: %lu\n",
		   mz->window_bestfit_reach_interval_reuse_seen);
	seq_printf(m, "    window_bestfit_pcp_refill_attempted: %lu\n",
		   mz->window_bestfit_pcp_refill_attempted);
	seq_printf(m, "    window_bestfit_pcp_refill_eligible: %lu\n",
		   mz->window_bestfit_pcp_refill_eligible);
	seq_printf(m, "    window_bestfit_pcp_refill_candidate_seen: %lu\n",
		   mz->window_bestfit_pcp_refill_candidate_seen);
	seq_printf(m, "    window_bestfit_pcp_refill_candidate_selected: %lu\n",
		   mz->window_bestfit_pcp_refill_candidate_selected);
	seq_printf(m, "    window_bestfit_pcp_refill_alloc_success: %lu\n",
		   mz->window_bestfit_pcp_refill_alloc_success);
	seq_printf(m, "    window_bestfit_pcp_refill_success_in_window: %lu\n",
		   mz->window_bestfit_pcp_refill_success_in_window);
	seq_printf(m, "    window_bestfit_pcp_refill_success_outside_window: %lu\n",
		   mz->window_bestfit_pcp_refill_success_outside_window);
	seq_printf(m, "    window_bestfit_pcp_refill_fallback_to_linux: %lu\n",
		   mz->window_bestfit_pcp_refill_fallback_to_linux);
	seq_printf(m, "    window_bestfit_pcp_refill_partial: %lu\n",
		   mz->window_bestfit_pcp_refill_partial);
	seq_printf(m, "    window_bestfit_pcp_refill_reject_zone: %lu\n",
		   mz->window_bestfit_pcp_refill_reject_zone);
	seq_printf(m, "    window_bestfit_pcp_refill_reject_order: %lu\n",
		   mz->window_bestfit_pcp_refill_reject_order);
	seq_printf(m, "    window_bestfit_pcp_refill_reject_migratetype: %lu\n",
		   mz->window_bestfit_pcp_refill_reject_migratetype);
	seq_printf(m, "    window_bestfit_pcp_refill_reject_candidate_invalid: %lu\n",
		   mz->window_bestfit_pcp_refill_reject_candidate_invalid);
	seq_printf(m, "    pcp_refill_selected_from_window_movable_clean_pb: %lu\n",
		   mz->pcp_refill_selected_from_window_movable_clean_pb);
	seq_printf(m, "    pcp_refill_selected_from_window_hybrid_pb: %lu\n",
		   mz->pcp_refill_selected_from_window_hybrid_pb);
	seq_printf(m, "    pcp_refill_selected_from_window_unmovable_pb: %lu\n",
		   mz->pcp_refill_selected_from_window_unmovable_pb);
	seq_printf(m, "    pcp_refill_selected_from_window_other_pb: %lu\n",
		   mz->pcp_refill_selected_from_window_other_pb);
	seq_printf(m, "    pcp_refill_selected_from_offwindow_pb: %lu\n",
		   mz->pcp_refill_selected_from_offwindow_pb);
	seq_printf(m, "    pcp_refill_selected_from_invalid_pb: %lu\n",
		   mz->pcp_refill_selected_from_invalid_pb);
	seq_printf(m, "    pcp_attr_source_window_movable_clean_pb: %lu\n",
		   mz->pcp_attr_source_window_movable_clean_pb);
	seq_printf(m, "    pcp_attr_source_window_hybrid_pb: %lu\n",
		   mz->pcp_attr_source_window_hybrid_pb);
	seq_printf(m, "    pcp_attr_source_window_unmovable_pb: %lu\n",
		   mz->pcp_attr_source_window_unmovable_pb);
	seq_printf(m, "    pcp_attr_source_window_free_dominant_pb: %lu\n",
		   mz->pcp_attr_source_window_free_dominant_pb);
	seq_printf(m, "    pcp_attr_source_window_dense_unmovable_pb: %lu\n",
		   mz->pcp_attr_source_window_dense_unmovable_pb);
	seq_printf(m, "    pcp_attr_source_window_sparse_unmovable_pb: %lu\n",
		   mz->pcp_attr_source_window_sparse_unmovable_pb);
	seq_printf(m, "    pcp_attr_source_offwindow_pb: %lu\n",
		   mz->pcp_attr_source_offwindow_pb);
	seq_printf(m, "    pcp_attr_source_invalid_or_unmanaged_pb: %lu\n",
		   mz->pcp_attr_source_invalid_or_unmanaged_pb);
	seq_printf(m, "    pcp_attr_result_clean_to_hybrid: %lu\n",
		   mz->pcp_attr_result_clean_to_hybrid);
	seq_printf(m, "    pcp_attr_result_hybrid_to_heavier: %lu\n",
		   mz->pcp_attr_result_hybrid_to_heavier);
	seq_printf(m, "    pcp_attr_result_unmovable_stable: %lu\n",
		   mz->pcp_attr_result_unmovable_stable);
	seq_printf(m, "    pcp_attr_result_new_unmovable_pb: %lu\n",
		   mz->pcp_attr_result_new_unmovable_pb);
	seq_printf(m, "    pcp_attr_result_no_pageblock_class_change: %lu\n",
		   mz->pcp_attr_result_no_pageblock_class_change);
	seq_printf(m, "    pcp_attr_lifetime_sampled: %lu\n",
		   mz->pcp_attr_lifetime_sampled);
	seq_printf(m, "    pcp_attr_lifetime_sample_active: %lu\n",
		   mz->pcp_attr_lifetime_sample_active);
	seq_printf(m, "    pcp_attr_lifetime_pending_alloc: %lu\n",
		   mz->pcp_attr_lifetime_pending_alloc);
	seq_printf(m, "    pcp_attr_lifetime_alloc_seen: %lu\n",
		   mz->pcp_attr_lifetime_alloc_seen);
	seq_printf(m, "    pcp_attr_lifetime_free_seen: %lu\n",
		   mz->pcp_attr_lifetime_free_seen);
	seq_printf(m, "    pcp_attr_lifetime_slot_overwrite: %lu\n",
		   mz->pcp_attr_lifetime_slot_overwrite);
	seq_printf(m, "    pcp_attr_lifetime_lt_100ms: %lu\n",
		   mz->pcp_attr_lifetime_lt_100ms);
	seq_printf(m, "    pcp_attr_lifetime_100ms_1s: %lu\n",
		   mz->pcp_attr_lifetime_100ms_1s);
	seq_printf(m, "    pcp_attr_lifetime_1s_10s: %lu\n",
		   mz->pcp_attr_lifetime_1s_10s);
	seq_printf(m, "    pcp_attr_lifetime_10s_60s: %lu\n",
		   mz->pcp_attr_lifetime_10s_60s);
	seq_printf(m, "    pcp_attr_lifetime_gt_60s: %lu\n",
		   mz->pcp_attr_lifetime_gt_60s);
	seq_printf(m, "    window_pb_movable_clean_to_hybrid: %lu\n",
		   mz->window_pb_movable_clean_to_hybrid);
	seq_printf(m, "    window_pb_hybrid_to_heavier: %lu\n",
		   mz->window_pb_hybrid_to_heavier);
	seq_printf(m, "    window_pb_unmovable_stable: %lu\n",
		   mz->window_pb_unmovable_stable);
	seq_printf(m, "    offwindow_pb_movable_clean_to_hybrid: %lu\n",
		   mz->offwindow_pb_movable_clean_to_hybrid);
	seq_printf(m, "    offwindow_pb_hybrid_to_heavier: %lu\n",
		   mz->offwindow_pb_hybrid_to_heavier);
	seq_printf(m, "    window_pb_hybrid_to_unmovable: %lu\n",
		   mz->window_pb_hybrid_to_unmovable);
	seq_printf(m, "    offwindow_pb_hybrid_to_unmovable: %lu\n",
		   mz->offwindow_pb_hybrid_to_unmovable);
	seq_printf(m, "    source_attr_transition_clean_to_hybrid: %lu\n",
		   mz->source_attr_transition_clean_to_hybrid);
	seq_printf(m, "    source_attr_transition_hybrid_to_heavier: %lu\n",
		   mz->source_attr_transition_hybrid_to_heavier);
	seq_printf(m, "    source_attr_transition_hybrid_to_unmovable: %lu\n",
		   mz->source_attr_transition_hybrid_to_unmovable);
	seq_printf(m, "    source_attr_transition_in_window: %lu\n",
		   mz->source_attr_transition_in_window);
	seq_printf(m, "    source_attr_transition_off_window: %lu\n",
		   mz->source_attr_transition_off_window);
	seq_printf(m, "    source_attr_path_pcp: %lu\n",
		   mz->source_attr_path_pcp);
	seq_printf(m, "    source_attr_path_direct_buddy: %lu\n",
		   mz->source_attr_path_direct_buddy);
	seq_printf(m, "    source_attr_path_unknown: %lu\n",
		   mz->source_attr_path_unknown);
	seq_printf(m, "    source_attr_comm_page_table: %lu\n",
		   mz->source_attr_comm_page_table);
	seq_printf(m, "    source_attr_comm_socket_network: %lu\n",
		   mz->source_attr_comm_socket_network);
	seq_printf(m, "    source_attr_comm_stress_ng: %lu\n",
		   mz->source_attr_comm_stress_ng);
	seq_printf(m, "    source_attr_comm_worker_reclaim: %lu\n",
		   mz->source_attr_comm_worker_reclaim);
	seq_printf(m, "    source_attr_comm_unknown: %lu\n",
		   mz->source_attr_comm_unknown);
	seq_printf(m, "    source_attr_order0: %lu\n",
		   mz->source_attr_order0);
	seq_printf(m, "    source_attr_order_gt0: %lu\n",
		   mz->source_attr_order_gt0);
	seq_printf(m, "    source_attr_migratetype_unmovable: %lu\n",
		   mz->source_attr_migratetype_unmovable);
	seq_printf(m, "    source_attr_migratetype_reclaimable: %lu\n",
		   mz->source_attr_migratetype_reclaimable);
	seq_printf(m, "    source_attr_migratetype_other: %lu\n",
		   mz->source_attr_migratetype_other);
	seq_printf(m, "    offwindow_attr_gate_all_off: %lu\n",
		   mz->offwindow_attr_gate_all_off);
	seq_printf(m, "    offwindow_attr_gate_pcp_only: %lu\n",
		   mz->offwindow_attr_gate_pcp_only);
	seq_printf(m, "    offwindow_attr_gate_other_policy: %lu\n",
		   mz->offwindow_attr_gate_other_policy);
	seq_printf(m, "    offwindow_attr_path_pcp: %lu\n",
		   mz->offwindow_attr_path_pcp);
	seq_printf(m, "    offwindow_attr_path_direct_buddy: %lu\n",
		   mz->offwindow_attr_path_direct_buddy);
	seq_printf(m, "    offwindow_attr_path_unknown: %lu\n",
		   mz->offwindow_attr_path_unknown);
	seq_printf(m, "    offwindow_attr_comm_page_table: %lu\n",
		   mz->offwindow_attr_comm_page_table);
	seq_printf(m, "    offwindow_attr_comm_socket_network: %lu\n",
		   mz->offwindow_attr_comm_socket_network);
	seq_printf(m, "    offwindow_attr_comm_stress_ng: %lu\n",
		   mz->offwindow_attr_comm_stress_ng);
	seq_printf(m, "    offwindow_attr_comm_worker_reclaim: %lu\n",
		   mz->offwindow_attr_comm_worker_reclaim);
	seq_printf(m, "    offwindow_attr_comm_unknown: %lu\n",
		   mz->offwindow_attr_comm_unknown);
	seq_printf(m, "    offwindow_attr_order0: %lu\n",
		   mz->offwindow_attr_order0);
	seq_printf(m, "    offwindow_attr_order_gt0: %lu\n",
		   mz->offwindow_attr_order_gt0);
	seq_printf(m, "    offwindow_attr_migratetype_unmovable: %lu\n",
		   mz->offwindow_attr_migratetype_unmovable);
	seq_printf(m, "    offwindow_attr_migratetype_reclaimable: %lu\n",
		   mz->offwindow_attr_migratetype_reclaimable);
	seq_printf(m, "    offwindow_attr_migratetype_other: %lu\n",
		   mz->offwindow_attr_migratetype_other);
	seq_printf(m, "    free_attr_observed: %lu\n",
		   mz->free_attr_observed);
	seq_printf(m, "    free_attr_in_window: %lu\n",
		   mz->free_attr_in_window);
	seq_printf(m, "    free_attr_off_window: %lu\n",
		   mz->free_attr_off_window);
	seq_printf(m, "    free_attr_pcp_sampled: %lu\n",
		   mz->free_attr_pcp_sampled);
	seq_printf(m, "    free_attr_non_pcp_or_unsampled: %lu\n",
		   mz->free_attr_non_pcp_or_unsampled);
	seq_printf(m, "    free_attr_pcp_source_window_movable_clean_pb: %lu\n",
		   mz->free_attr_pcp_source_window_movable_clean_pb);
	seq_printf(m, "    free_attr_pcp_source_window_hybrid_pb: %lu\n",
		   mz->free_attr_pcp_source_window_hybrid_pb);
	seq_printf(m, "    free_attr_pcp_source_window_unmovable_pb: %lu\n",
		   mz->free_attr_pcp_source_window_unmovable_pb);
	seq_printf(m, "    free_attr_pcp_source_offwindow_pb: %lu\n",
		   mz->free_attr_pcp_source_offwindow_pb);
	seq_printf(m, "    free_attr_pcp_source_invalid_or_unmanaged_pb: %lu\n",
		   mz->free_attr_pcp_source_invalid_or_unmanaged_pb);
	seq_printf(m, "    free_attr_transition_hybrid_to_lighter: %lu\n",
		   mz->free_attr_transition_hybrid_to_lighter);
	seq_printf(m, "    free_attr_transition_hybrid_to_clean: %lu\n",
		   mz->free_attr_transition_hybrid_to_clean);
	seq_printf(m, "    free_attr_transition_unmovable_to_hybrid: %lu\n",
		   mz->free_attr_transition_unmovable_to_hybrid);
	seq_printf(m, "    free_attr_transition_unmovable_or_hybrid_to_clean: %lu\n",
		   mz->free_attr_transition_unmovable_or_hybrid_to_clean);
	seq_printf(m, "    free_attr_blocked_by_remaining_unmovable: %lu\n",
		   mz->free_attr_blocked_by_remaining_unmovable);
	seq_printf(m, "    free_attr_no_pageblock_class_change: %lu\n",
		   mz->free_attr_no_pageblock_class_change);
	seq_printf(m, "    offwindow_free_attr_observed: %lu\n",
		   mz->offwindow_free_attr_observed);
	seq_printf(m, "    offwindow_free_attr_pcp_sampled: %lu\n",
		   mz->offwindow_free_attr_pcp_sampled);
	seq_printf(m, "    offwindow_free_attr_non_pcp_or_unsampled: %lu\n",
		   mz->offwindow_free_attr_non_pcp_or_unsampled);
	seq_printf(m, "    offwindow_free_attr_transition_hybrid_to_lighter: %lu\n",
		   mz->offwindow_free_attr_transition_hybrid_to_lighter);
	seq_printf(m, "    offwindow_free_attr_transition_hybrid_to_clean: %lu\n",
		   mz->offwindow_free_attr_transition_hybrid_to_clean);
	seq_printf(m, "    offwindow_free_attr_transition_unmovable_to_hybrid: %lu\n",
		   mz->offwindow_free_attr_transition_unmovable_to_hybrid);
	seq_printf(m, "    offwindow_free_attr_transition_unmovable_or_hybrid_to_clean: %lu\n",
		   mz->offwindow_free_attr_transition_unmovable_or_hybrid_to_clean);
	seq_printf(m, "    offwindow_free_attr_blocked_by_remaining_unmovable: %lu\n",
		   mz->offwindow_free_attr_blocked_by_remaining_unmovable);
	seq_printf(m, "    offwindow_free_attr_no_pageblock_class_change: %lu\n",
		   mz->offwindow_free_attr_no_pageblock_class_change);
	seq_printf(m, "    offwindow_free_attr_gate_all_off: %lu\n",
		   mz->offwindow_free_attr_gate_all_off);
	seq_printf(m, "    offwindow_free_attr_gate_pcp_only: %lu\n",
		   mz->offwindow_free_attr_gate_pcp_only);
	seq_printf(m, "    offwindow_free_attr_gate_other_policy: %lu\n",
		   mz->offwindow_free_attr_gate_other_policy);
	seq_printf(m, "    bulk_unmovable_order0: %lu\n",
		   mz->bulk_unmovable_order0);
	seq_printf(m, "    bulk_unmovable_order_gt0: %lu\n",
		   mz->bulk_unmovable_order_gt0);
	seq_printf(m, "    bulk_unmovable_batch_pages: %lu\n",
		   mz->bulk_unmovable_batch_pages);
	seq_printf(m, "    bulk_unmovable_from_normal: %lu\n",
		   mz->bulk_unmovable_from_normal);
	seq_printf(m, "    bulk_unmovable_from_dma_or_dma32: %lu\n",
		   mz->bulk_unmovable_from_dma_or_dma32);
	seq_printf(m, "    bulk_madoki_refill_attempt: %lu\n",
		   mz->bulk_madoki_refill_attempt);
	seq_printf(m, "    bulk_madoki_refill_success: %lu\n",
		   mz->bulk_madoki_refill_success);
	seq_printf(m, "    bulk_madoki_refill_pages: %lu\n",
		   mz->bulk_madoki_refill_pages);
	seq_printf(m, "    bulk_madoki_refill_fail_no_candidate: %lu\n",
		   mz->bulk_madoki_refill_fail_no_candidate);
	seq_printf(m, "    bulk_madoki_refill_fallback_to_linux: %lu\n",
		   mz->bulk_madoki_refill_fallback_to_linux);
	seq_printf(m, "    bulk_madoki_refill_skipped_disabled: %lu\n",
		   mz->bulk_madoki_refill_skipped_disabled);
	seq_printf(m, "    bulk_madoki_refill_skipped_ineligible_zone: %lu\n",
		   mz->bulk_madoki_refill_skipped_ineligible_zone);
	seq_printf(m, "    bulk_madoki_refill_skipped_non_unmovable: %lu\n",
		   mz->bulk_madoki_refill_skipped_non_unmovable);
	seq_printf(m, "    bulk_madoki_refill_skipped_order: %lu\n",
		   mz->bulk_madoki_refill_skipped_order);
	seq_printf(m, "    bulk_madoki_refill_offwindow_prevented: %lu\n",
		   mz->bulk_madoki_refill_offwindow_prevented);
	seq_printf(m, "    bulk_madoki_refill_gate_disabled: %lu\n",
		   mz->bulk_madoki_refill_gate_disabled);
	seq_printf(m, "    bulk_madoki_refill_gate_enabled: %lu\n",
		   mz->bulk_madoki_refill_gate_enabled);
	seq_printf(m, "    bulk_refill_attempted: %lu\n",
		   mz->bulk_refill_attempted);
	seq_printf(m, "    bulk_refill_success: %lu\n",
		   mz->bulk_refill_success);
	seq_printf(m, "    bulk_refill_failed: %lu\n",
		   mz->bulk_refill_failed);
	seq_printf(m, "    bulk_refill_pages_added: %lu\n",
		   mz->bulk_refill_pages_added);
	seq_printf(m, "    bulk_refill_extents_selected: %lu\n",
		   mz->bulk_refill_extents_selected);
	seq_printf(m, "    bulk_refill_alloc_satisfied_after_refill: %lu\n",
		   mz->bulk_refill_alloc_satisfied_after_refill);
	seq_printf(m, "    bulk_refill_alloc_still_fallback_after_refill: %lu\n",
		   mz->bulk_refill_alloc_still_fallback_after_refill);
	seq_printf(m, "    bulk_refill_empty_after_refill: %lu\n",
		   mz->bulk_refill_empty_after_refill);
	seq_printf(m, "    bulk_refill_selected_extent_largest_run_sum: %lu\n",
		   mz->bulk_refill_selected_extent_largest_run_sum);
	seq_printf(m, "    bulk_refill_selected_extent_free_pages_sum: %lu\n",
		   mz->bulk_refill_selected_extent_free_pages_sum);
	seq_printf(m, "    allocated_from_existing_madoki_supply: %lu\n",
		   mz->allocated_from_existing_madoki_supply);
	seq_printf(m, "    allocated_after_bulk_refill: %lu\n",
		   mz->allocated_after_bulk_refill);
	seq_printf(m, "    bulk_refill_attempted_but_no_candidate: %lu\n",
		   mz->bulk_refill_attempted_but_no_candidate);
	seq_printf(m, "    bulk_refill_attempted_but_alloc_failed: %lu\n",
		   mz->bulk_refill_attempted_but_alloc_failed);
	seq_printf(m, "    final_safe_fallback_after_madoki: %lu\n",
		   mz->final_safe_fallback_after_madoki);
	seq_printf(m, "    final_safe_fallback_without_madoki_attempt: %lu\n",
		   mz->final_safe_fallback_without_madoki_attempt);
	seq_printf(m, "    fallback_filter_checked: %lu\n",
		   mz->fallback_filter_checked);
	seq_printf(m, "    fallback_filter_applied: %lu\n",
		   mz->fallback_filter_applied);
	seq_printf(m, "    fallback_filter_bypassed_not_unmovable: %lu\n",
		   mz->fallback_filter_bypassed_not_unmovable);
	seq_printf(m, "    fallback_filter_bypassed_unmanaged_zone: %lu\n",
		   mz->fallback_filter_bypassed_unmanaged_zone);
	seq_printf(m, "    fallback_filter_bypassed_special_path: %lu\n",
		   mz->fallback_filter_bypassed_special_path);
	seq_printf(m, "    fallback_candidate_in_window_accepted: %lu\n",
		   mz->fallback_candidate_in_window_accepted);
	seq_printf(m, "    fallback_candidate_existing_hybrid_accepted: %lu\n",
		   mz->fallback_candidate_existing_hybrid_accepted);
	seq_printf(m, "    fallback_candidate_offwindow_clean_rejected: %lu\n",
		   mz->fallback_candidate_offwindow_clean_rejected);
	seq_printf(m, "    fallback_candidate_special_rejected: %lu\n",
		   mz->fallback_candidate_special_rejected);
	seq_printf(m, "    fallback_candidate_unknown_allowed: %lu\n",
		   mz->fallback_candidate_unknown_allowed);
	seq_printf(m, "    fallback_filter_no_alternative: %lu\n",
		   mz->fallback_filter_no_alternative);
	seq_printf(m, "    fallback_filter_safe_fallback_allowed: %lu\n",
		   mz->fallback_filter_safe_fallback_allowed);
	seq_printf(m, "    fallback_filter_allocation_success_after_filter: %lu\n",
		   mz->fallback_filter_allocation_success_after_filter);
	seq_printf(m, "    fallback_filter_allocation_still_fallback: %lu\n",
		   mz->fallback_filter_allocation_still_fallback);
	seq_printf(m, "    fallback_filter_offwindow_pollution_allowed: %lu\n",
		   mz->fallback_filter_offwindow_pollution_allowed);
	seq_printf(m, "    fallback_filter_offwindow_pollution_prevented: %lu\n",
		   mz->fallback_filter_offwindow_pollution_prevented);
	seq_printf(m, "    rmqueue_fallback_entered: %lu\n",
		   mz->rmqueue_fallback_entered);
	seq_printf(m, "    rmqueue_fallback_unmovable_entered: %lu\n",
		   mz->rmqueue_fallback_unmovable_entered);
	seq_printf(m, "    rmqueue_fallback_movable_entered: %lu\n",
		   mz->rmqueue_fallback_movable_entered);
	seq_printf(m, "    rmqueue_fallback_reclaimable_entered: %lu\n",
		   mz->rmqueue_fallback_reclaimable_entered);
	seq_printf(m, "    rmqueue_fallback_other_migratetype_entered: %lu\n",
		   mz->rmqueue_fallback_other_migratetype_entered);
	seq_printf(m, "    rmqueue_fallback_managed_zone: %lu\n",
		   mz->rmqueue_fallback_managed_zone);
	seq_printf(m, "    rmqueue_fallback_unmanaged_zone: %lu\n",
		   mz->rmqueue_fallback_unmanaged_zone);
	seq_printf(m, "    rmqueue_fallback_dma_skipped: %lu\n",
		   mz->rmqueue_fallback_dma_skipped);
	seq_printf(m, "    rmqueue_fallback_dma32_skipped: %lu\n",
		   mz->rmqueue_fallback_dma32_skipped);
	seq_printf(m, "    fallback_filter_gate_enabled_at_fallback: %lu\n",
		   mz->fallback_filter_gate_enabled_at_fallback);
	seq_printf(m, "    fallback_filter_gate_disabled_at_fallback: %lu\n",
		   mz->fallback_filter_gate_disabled_at_fallback);
	seq_printf(m, "    fallback_candidate_seen_before_policy: %lu\n",
		   mz->fallback_candidate_seen_before_policy);
	seq_printf(m, "    fallback_candidate_unmovable_seen_before_policy: %lu\n",
		   mz->fallback_candidate_unmovable_seen_before_policy);
	seq_printf(m, "    fallback_candidate_managed_zone_seen: %lu\n",
		   mz->fallback_candidate_managed_zone_seen);
	seq_printf(m, "    fallback_candidate_unmanaged_zone_seen: %lu\n",
		   mz->fallback_candidate_unmanaged_zone_seen);
	seq_printf(m, "    fallback_candidate_special_seen: %lu\n",
		   mz->fallback_candidate_special_seen);
	seq_printf(m, "    fallback_candidate_cma_seen: %lu\n",
		   mz->fallback_candidate_cma_seen);
	seq_printf(m, "    fallback_candidate_isolate_seen: %lu\n",
		   mz->fallback_candidate_isolate_seen);
	seq_printf(m, "    fallback_candidate_highatomic_seen: %lu\n",
		   mz->fallback_candidate_highatomic_seen);
	seq_printf(m, "    fallback_filter_eligibility_passed: %lu\n",
		   mz->fallback_filter_eligibility_passed);
	seq_printf(m, "    fallback_filter_eligibility_failed_not_unmovable: %lu\n",
		   mz->fallback_filter_eligibility_failed_not_unmovable);
	seq_printf(m, "    fallback_filter_eligibility_failed_unmanaged_zone: %lu\n",
		   mz->fallback_filter_eligibility_failed_unmanaged_zone);
	seq_printf(m, "    fallback_filter_eligibility_failed_special_candidate: %lu\n",
		   mz->fallback_filter_eligibility_failed_special_candidate);
	seq_printf(m, "    fallback_filter_eligibility_failed_gate_disabled: %lu\n",
		   mz->fallback_filter_eligibility_failed_gate_disabled);
	seq_printf(m, "    fallback_filter_hook_called: %lu\n",
		   mz->fallback_filter_hook_called);
	seq_printf(m, "    fallback_filter_no_candidate: %lu\n",
		   mz->fallback_filter_no_candidate);
	seq_printf(m, "    fallback_filter_candidate_seen: %lu\n",
		   mz->fallback_filter_candidate_seen);
	seq_printf(m, "    fallback_filter_candidate_rejected_outside_window: %lu\n",
		   mz->fallback_filter_candidate_rejected_outside_window);
	seq_printf(m, "    fallback_filter_candidate_rejected_cma_or_isolate: %lu\n",
		   mz->fallback_filter_candidate_rejected_cma_or_isolate);
	seq_printf(m, "    fallback_filter_candidate_rejected_highatomic: %lu\n",
		   mz->fallback_filter_candidate_rejected_highatomic);
	seq_printf(m, "    fallback_filter_candidate_rejected_zone: %lu\n",
		   mz->fallback_filter_candidate_rejected_zone);
	seq_printf(m, "    fallback_filter_candidate_rejected_watermark_or_order: %lu\n",
		   mz->fallback_filter_candidate_rejected_watermark_or_order);
	seq_printf(m, "    fallback_filter_candidate_inside_window: %lu\n",
		   mz->fallback_filter_candidate_inside_window);
	seq_printf(m, "    fallback_filter_would_apply: %lu\n",
		   mz->fallback_filter_would_apply);
	seq_printf(m, "    fallback_filter_apply_success: %lu\n",
		   mz->fallback_filter_apply_success);
	seq_printf(m, "    fallback_filter_apply_fallback_original: %lu\n",
		   mz->fallback_filter_apply_fallback_original);
	seq_printf(m, "    window_bestfit_gate_enabled: %lu\n",
		   mz->window_bestfit_gate_enabled);
	seq_printf(m, "    window_bestfit_attempted: %lu\n",
		   mz->window_bestfit_attempted);
	seq_printf(m, "    window_bestfit_skipped_gate_off: %lu\n",
		   mz->window_bestfit_skipped_gate_off);
	seq_printf(m, "    window_bestfit_skipped_not_unmovable: %lu\n",
		   mz->window_bestfit_skipped_not_unmovable);
	seq_printf(m, "    window_bestfit_skipped_unmanaged_zone: %lu\n",
		   mz->window_bestfit_skipped_unmanaged_zone);
	seq_printf(m, "    window_bestfit_skipped_no_window: %lu\n",
		   mz->window_bestfit_skipped_no_window);
	seq_printf(m, "    window_bestfit_candidate_seen: %lu\n",
		   mz->window_bestfit_candidate_seen);
	seq_printf(m, "    window_bestfit_candidate_rejected_outside_window: %lu\n",
		   mz->window_bestfit_candidate_rejected_outside_window);
	seq_printf(m, "    window_bestfit_candidate_rejected_cma_or_isolate: %lu\n",
		   mz->window_bestfit_candidate_rejected_cma_or_isolate);
	seq_printf(m, "    window_bestfit_candidate_rejected_highatomic: %lu\n",
		   mz->window_bestfit_candidate_rejected_highatomic);
	seq_printf(m, "    window_bestfit_candidate_rejected_order: %lu\n",
		   mz->window_bestfit_candidate_rejected_order);
	seq_printf(m, "    window_bestfit_candidate_rejected_no_free_run: %lu\n",
		   mz->window_bestfit_candidate_rejected_no_free_run);
	seq_printf(m, "    window_bestfit_candidate_selected: %lu\n",
		   mz->window_bestfit_candidate_selected);
	seq_printf(m, "    window_bestfit_alloc_success: %lu\n",
		   mz->window_bestfit_alloc_success);
	seq_printf(m, "    window_bestfit_alloc_failed: %lu\n",
		   mz->window_bestfit_alloc_failed);
	seq_printf(m, "    window_bestfit_fallback_original: %lu\n",
		   mz->window_bestfit_fallback_original);
	seq_printf(m, "    window_bestfit_pre_attempted: %lu\n",
		   mz->window_bestfit_pre_attempted);
	seq_printf(m, "    window_bestfit_pre_candidate_seen: %lu\n",
		   mz->window_bestfit_pre_candidate_seen);
	seq_printf(m, "    window_bestfit_pre_candidate_selected: %lu\n",
		   mz->window_bestfit_pre_candidate_selected);
	seq_printf(m, "    window_bestfit_pre_alloc_success: %lu\n",
		   mz->window_bestfit_pre_alloc_success);
	seq_printf(m, "    window_bestfit_pre_alloc_failed: %lu\n",
		   mz->window_bestfit_pre_alloc_failed);
	seq_printf(m, "    window_bestfit_pre_fallback_original: %lu\n",
		   mz->window_bestfit_pre_fallback_original);
	seq_printf(m, "    window_bestfit_pre_reject_no_window: %lu\n",
		   mz->window_bestfit_pre_reject_no_window);
	seq_printf(m, "    window_bestfit_pre_reject_no_candidate: %lu\n",
		   mz->window_bestfit_pre_reject_no_candidate);
	seq_printf(m, "    window_bestfit_pre_reject_invalid_zone: %lu\n",
		   mz->window_bestfit_pre_reject_invalid_zone);
	seq_printf(m, "    window_bestfit_pre_reject_cma_or_isolate: %lu\n",
		   mz->window_bestfit_pre_reject_cma_or_isolate);
	seq_printf(m, "    window_bestfit_pre_reject_highatomic: %lu\n",
		   mz->window_bestfit_pre_reject_highatomic);
	seq_printf(m, "    window_bestfit_pre_reject_order: %lu\n",
		   mz->window_bestfit_pre_reject_order);
	seq_printf(m, "    window_bestfit_pre_reject_no_free_run: %lu\n",
		   mz->window_bestfit_pre_reject_no_free_run);
	seq_printf(m, "    window_bestfit_pre_success_in_window: %lu\n",
		   mz->window_bestfit_pre_success_in_window);
	seq_printf(m, "    window_bestfit_pre_success_outside_window: %lu\n",
		   mz->window_bestfit_pre_success_outside_window);
	seq_printf(m, "    window_bestfit_pre_success_managed_zone: %lu\n",
		   mz->window_bestfit_pre_success_managed_zone);
	seq_printf(m, "    window_bestfit_pre_success_unmanaged_zone: %lu\n",
		   mz->window_bestfit_pre_success_unmanaged_zone);
	seq_printf(m, "    window_bestfit_pre_success_dma_zone: %lu\n",
		   mz->window_bestfit_pre_success_dma_zone);
	seq_printf(m, "    window_bestfit_pre_success_cma_or_isolate: %lu\n",
		   mz->window_bestfit_pre_success_cma_or_isolate);
	seq_printf(m, "    window_bestfit_pre_success_highatomic: %lu\n",
		   mz->window_bestfit_pre_success_highatomic);
	seq_printf(m, "    window_bestfit_pre_success_bad_pageblock: %lu\n",
		   mz->window_bestfit_pre_success_bad_pageblock);
	seq_printf(m, "    window_bestfit_pre_success_pfn_invalid: %lu\n",
		   mz->window_bestfit_pre_success_pfn_invalid);
	seq_printf(m, "    window_bestfit_pre_success_check_failed: %lu\n",
		   mz->window_bestfit_pre_success_check_failed);
	seq_printf(m, "    bulk_madoki_fail_window_empty: %lu\n",
		   mz->bulk_madoki_fail_window_empty);
	seq_printf(m, "    bulk_madoki_fail_no_extent: %lu\n",
		   mz->bulk_madoki_fail_no_extent);
	seq_printf(m, "    bulk_madoki_fail_extent_empty: %lu\n",
		   mz->bulk_madoki_fail_extent_empty);
	seq_printf(m, "    bulk_madoki_fail_order_unsupported: %lu\n",
		   mz->bulk_madoki_fail_order_unsupported);
	seq_printf(m, "    bulk_madoki_fail_order_too_high: %lu\n",
		   mz->bulk_madoki_fail_order_too_high);
	seq_printf(m, "    bulk_madoki_fail_zone_or_context_ineligible: %lu\n",
		   mz->bulk_madoki_fail_zone_or_context_ineligible);
	seq_printf(m, "    bulk_madoki_fail_cma_or_isolate: %lu\n",
		   mz->bulk_madoki_fail_cma_or_isolate);
	seq_printf(m, "    bulk_madoki_fail_highatomic: %lu\n",
		   mz->bulk_madoki_fail_highatomic);
	seq_printf(m, "    bulk_madoki_fail_watermark_or_rmqueue: %lu\n",
		   mz->bulk_madoki_fail_watermark_or_rmqueue);
	seq_printf(m, "    bulk_madoki_fail_stale_extent: %lu\n",
		   mz->bulk_madoki_fail_stale_extent);
	seq_printf(m, "    bulk_madoki_fail_lock_or_race: %lu\n",
		   mz->bulk_madoki_fail_lock_or_race);
	seq_printf(m, "    bulk_madoki_fail_unknown: %lu\n",
		   mz->bulk_madoki_fail_unknown);
	seq_printf(m, "    bulk_madoki_fail_extent_unsuitable: %lu\n",
		   mz->bulk_madoki_fail_extent_unsuitable);
	seq_printf(m, "    bulk_madoki_success_from_existing_extent: %lu\n",
		   mz->bulk_madoki_success_from_existing_extent);
	seq_printf(m, "    bulk_madoki_success_from_hybrid: %lu\n",
		   mz->bulk_madoki_success_from_hybrid);
	seq_printf(m, "    bulk_madoki_success_from_unmovable: %lu\n",
		   mz->bulk_madoki_success_from_unmovable);
	seq_printf(m, "    bulk_madoki_success_from_window_free: %lu\n",
		   mz->bulk_madoki_success_from_window_free);
	seq_printf(m, "    bulk_madoki_extent_depleted: %lu\n",
		   mz->bulk_madoki_extent_depleted);
	seq_printf(m, "    bulk_madoki_candidate_reuse: %lu\n",
		   mz->bulk_madoki_candidate_reuse);
	seq_printf(m, "    bulk_madoki_refill_batch_partial: %lu\n",
		   mz->bulk_madoki_refill_batch_partial);
	seq_printf(m, "    bulk_madoki_refill_batch_full: %lu\n",
		   mz->bulk_madoki_refill_batch_full);
	seq_printf(m, "    bulk_extent_select_attempt: %lu\n",
		   mz->bulk_extent_select_attempt);
	seq_printf(m, "    bulk_extent_select_success: %lu\n",
		   mz->bulk_extent_select_success);
	seq_printf(m, "    bulk_extent_select_none: %lu\n",
		   mz->bulk_extent_select_none);
	seq_printf(m, "    bulk_extent_select_same_as_last: %lu\n",
		   mz->bulk_extent_select_same_as_last);
	seq_printf(m, "    bulk_extent_select_after_empty: %lu\n",
		   mz->bulk_extent_select_after_empty);
	seq_printf(m, "    bulk_extent_reused_after_depleted: %lu\n",
		   mz->bulk_extent_reused_after_depleted);
	seq_printf(m, "    bulk_extent_selected_has_free_hint: %lu\n",
		   mz->bulk_extent_selected_has_free_hint);
	seq_printf(m, "    bulk_extent_selected_no_free_hint: %lu\n",
		   mz->bulk_extent_selected_no_free_hint);
	seq_printf(m, "    bulk_extent_selected_largest_run_zero: %lu\n",
		   mz->bulk_extent_selected_largest_run_zero);
	seq_printf(m, "    bulk_extent_selected_largest_run_lt_order: %lu\n",
		   mz->bulk_extent_selected_largest_run_lt_order);
	seq_printf(m, "    bulk_extent_selected_largest_run_ge_order: %lu\n",
		   mz->bulk_extent_selected_largest_run_ge_order);
	seq_printf(m, "    bulk_extent_selected_order0_only: %lu\n",
		   mz->bulk_extent_selected_order0_only);
	seq_printf(m, "    bulk_extent_selected_order_gt0_available: %lu\n",
		   mz->bulk_extent_selected_order_gt0_available);
	seq_printf(m, "    bulk_extent_depleted_during_batch: %lu\n",
		   mz->bulk_extent_depleted_during_batch);
	seq_printf(m, "    bulk_extent_depleted_before_batch: %lu\n",
		   mz->bulk_extent_depleted_before_batch);
	seq_printf(m, "    bulk_extent_partial_batch_then_empty: %lu\n",
		   mz->bulk_extent_partial_batch_then_empty);
	seq_printf(m, "    bulk_extent_full_batch_success: %lu\n",
		   mz->bulk_extent_full_batch_success);
	seq_printf(m, "    bulk_extent_partial_batch_fallback: %lu\n",
		   mz->bulk_extent_partial_batch_fallback);
	seq_printf(m, "    bulk_extent_stale_detected: %lu\n",
		   mz->bulk_extent_stale_detected);
	seq_printf(m, "    bulk_extent_stale_after_success: %lu\n",
		   mz->bulk_extent_stale_after_success);
	seq_printf(m, "    bulk_extent_stale_after_free_hint: %lu\n",
		   mz->bulk_extent_stale_after_free_hint);
	seq_printf(m, "    bulk_extent_stale_removed: %lu\n",
		   mz->bulk_extent_stale_removed);
	seq_printf(m, "    bulk_extent_stale_left_in_tree: %lu\n",
		   mz->bulk_extent_stale_left_in_tree);
	seq_printf(m, "    bulk_extent_empty_left_in_tree: %lu\n",
		   mz->bulk_extent_empty_left_in_tree);
	seq_printf(m, "    bulk_extent_empty_removed: %lu\n",
		   mz->bulk_extent_empty_removed);
	seq_printf(m, "    bulk_extent_refresh_needed: %lu\n",
		   mz->bulk_extent_refresh_needed);
	seq_printf(m, "    bulk_fail_empty_true_no_free: %lu\n",
		   mz->bulk_fail_empty_true_no_free);
	seq_printf(m, "    bulk_fail_empty_largest_run_zero: %lu\n",
		   mz->bulk_fail_empty_largest_run_zero);
	seq_printf(m, "    bulk_fail_empty_order_mismatch: %lu\n",
		   mz->bulk_fail_empty_order_mismatch);
	seq_printf(m, "    bulk_fail_empty_wrong_migratetype: %lu\n",
		   mz->bulk_fail_empty_wrong_migratetype);
	seq_printf(m, "    bulk_fail_empty_batch_depleted: %lu\n",
		   mz->bulk_fail_empty_batch_depleted);
	seq_printf(m, "    bulk_fail_empty_reused_depleted_extent: %lu\n",
		   mz->bulk_fail_empty_reused_depleted_extent);
	seq_printf(m, "    bulk_fail_stale_metadata: %lu\n",
		   mz->bulk_fail_stale_metadata);
	seq_printf(m, "    bulk_fail_stale_race: %lu\n",
		   mz->bulk_fail_stale_race);
	seq_printf(m, "    bulk_fail_stale_wrong_migratetype: %lu\n",
		   mz->bulk_fail_stale_wrong_migratetype);
	seq_printf(m, "    bulk_fail_stale_rmqueue_failed: %lu\n",
		   mz->bulk_fail_stale_rmqueue_failed);
	seq_printf(m, "    bulk_fail_unknown: %lu\n",
		   mz->bulk_fail_unknown);
	seq_printf(m, "    bulk_batch_requested_pages: %lu\n",
		   mz->bulk_batch_requested_pages);
	seq_printf(m, "    bulk_batch_served_pages: %lu\n",
		   mz->bulk_batch_served_pages);
	seq_printf(m, "    bulk_batch_unserved_pages: %lu\n",
		   mz->bulk_batch_unserved_pages);
	seq_printf(m, "    bulk_batch_full_success: %lu\n",
		   mz->bulk_batch_full_success);
	seq_printf(m, "    bulk_batch_partial_success: %lu\n",
		   mz->bulk_batch_partial_success);
	seq_printf(m, "    bulk_batch_zero_success: %lu\n",
		   mz->bulk_batch_zero_success);
	seq_printf(m, "    bulk_extent_empty_invalidated: %lu\n",
		   mz->bulk_extent_empty_invalidated);
	seq_printf(m, "    bulk_extent_stale_invalidated: %lu\n",
		   mz->bulk_extent_stale_invalidated);
	seq_printf(m, "    bulk_extent_invalidate_failed: %lu\n",
		   mz->bulk_extent_invalidate_failed);
	seq_printf(m, "    bulk_extent_invalidate_skipped_no_lock: %lu\n",
		   mz->bulk_extent_invalidate_skipped_no_lock);
	seq_printf(m, "    bulk_extent_invalidate_skipped_not_tracked: %lu\n",
		   mz->bulk_extent_invalidate_skipped_not_tracked);
	seq_printf(m, "    bulk_extent_invalidate_skipped_race: %lu\n",
		   mz->bulk_extent_invalidate_skipped_race);
	seq_printf(m, "    bulk_extent_invalidate_removed: %lu\n",
		   mz->bulk_extent_invalidate_removed);
	seq_printf(m, "    bulk_extent_invalidate_marked_unusable: %lu\n",
		   mz->bulk_extent_invalidate_marked_unusable);
	seq_printf(m, "    bulk_extent_invalidate_shrunk: %lu\n",
		   mz->bulk_extent_invalidate_shrunk);
	seq_printf(m, "    bulk_extent_invalidate_split: %lu\n",
		   mz->bulk_extent_invalidate_split);
	seq_printf(m, "    bulk_extent_reselect_after_invalidate: %lu\n",
		   mz->bulk_extent_reselect_after_invalidate);
	seq_printf(m, "    bulk_extent_selected_invalidated: %lu\n",
		   mz->bulk_extent_selected_invalidated);
	seq_printf(m, "    bulk_extent_selected_unusable: %lu\n",
		   mz->bulk_extent_selected_unusable);
	seq_printf(m, "    bulk_extent_selected_stale: %lu\n",
		   mz->bulk_extent_selected_stale);
	seq_printf(m, "    bulk_extent_selected_empty: %lu\n",
		   mz->bulk_extent_selected_empty);
	seq_printf(m, "    bulk_extent_candidate_skipped_invalidated: %lu\n",
		   mz->bulk_extent_candidate_skipped_invalidated);
	seq_printf(m, "    bulk_extent_candidate_skipped_unusable: %lu\n",
		   mz->bulk_extent_candidate_skipped_unusable);
	seq_printf(m, "    bulk_extent_candidate_skipped_stale: %lu\n",
		   mz->bulk_extent_candidate_skipped_stale);
	seq_printf(m, "    bulk_extent_candidate_skipped_empty: %lu\n",
		   mz->bulk_extent_candidate_skipped_empty);
	seq_printf(m, "    bulk_extent_stale_invalidate_attempt: %lu\n",
		   mz->bulk_extent_stale_invalidate_attempt);
	seq_printf(m, "    bulk_extent_stale_invalidate_success: %lu\n",
		   mz->bulk_extent_stale_invalidate_success);
	seq_printf(m, "    bulk_extent_stale_invalidate_failed_lock: %lu\n",
		   mz->bulk_extent_stale_invalidate_failed_lock);
	seq_printf(m, "    bulk_extent_stale_invalidate_failed_not_found: %lu\n",
		   mz->bulk_extent_stale_invalidate_failed_not_found);
	seq_printf(m, "    bulk_extent_stale_mark_unusable: %lu\n",
		   mz->bulk_extent_stale_mark_unusable);
	seq_printf(m, "    bulk_extent_stale_invalidate_skipped: %lu\n",
		   mz->bulk_extent_stale_invalidate_skipped);
	seq_printf(m, "    bulk_extent_empty_invalidate_attempt: %lu\n",
		   mz->bulk_extent_empty_invalidate_attempt);
	seq_printf(m, "    bulk_extent_empty_invalidate_success: %lu\n",
		   mz->bulk_extent_empty_invalidate_success);
	seq_printf(m, "    bulk_extent_tree_remove_success: %lu\n",
		   mz->bulk_extent_tree_remove_success);
	seq_printf(m, "    bulk_extent_tree_remove_failed: %lu\n",
		   mz->bulk_extent_tree_remove_failed);
	seq_printf(m, "    bulk_extent_unusable_still_linked: %lu\n",
		   mz->bulk_extent_unusable_still_linked);
	seq_printf(m, "    bulk_extent_invalidated_still_selectable: %lu\n",
		   mz->bulk_extent_invalidated_still_selectable);
	seq_printf(m, "    bulk_extent_reselect_success: %lu\n",
		   mz->bulk_extent_reselect_success);
	seq_printf(m, "    bulk_extent_reselect_failed: %lu\n",
		   mz->bulk_extent_reselect_failed);
	seq_printf(m, "    unmovable_window_hits: %lu\n",
		   mz->alloc_unmovable_window_hits);
	seq_printf(m, "    unmovable_extent_hits: %lu\n",
		   mz->alloc_unmovable_extent_hits);
	seq_printf(m, "    unmovable_existing_hybrid_hits: %lu\n",
		   mz->alloc_unmovable_existing_hybrid_hits);
	seq_printf(m, "    unmovable_safe_fallbacks: %lu\n",
		   mz->alloc_unmovable_safe_fallbacks);
	seq_printf(m, "    allocations_served_after_expand: %lu\n",
		   mz->allocations_served_after_expand);
	seq_printf(m, "    allocated_after_window_expand: %lu\n",
		   mz->allocated_after_window_expand);
	seq_printf(m, "    allocations_served_after_evac: %lu\n",
		   mz->allocations_served_after_evac);
	seq_printf(m, "    safe_fallback_after_expand_fail: %lu\n",
		   mz->safe_fallback_after_expand_fail);
	seq_printf(m, "    final_safe_fallback_after_expand_attempt: %lu\n",
		   mz->final_safe_fallback_after_expand_attempt);
	seq_printf(m, "    unmovable_offwindow_allowed: %lu\n",
		   mz->alloc_unmovable_offwindow_allowed);
	seq_printf(m, "    unmovable_offwindow_unexpected: %lu\n",
		   mz->alloc_unmovable_offwindow_unexpected);
	seq_printf(m, "    off_window_unmovable_violations: %lu\n",
		   mz->off_window_unmovable_violations);
	seq_printf(m, "    off_window_hybrid_violations: %lu\n",
		   mz->off_window_hybrid_violations);
	seq_printf(m, "    off_window_unmovable_current: %lu\n",
		   mz->off_window_unmovable_current);
	seq_printf(m, "    off_window_hybrid_current: %lu\n",
		   mz->off_window_hybrid_current);
	seq_printf(m, "    off_window_unmovable_events_total: %lu\n",
		   mz->off_window_unmovable_events_total);
	seq_printf(m, "    off_window_hybrid_events_total: %lu\n",
		   mz->off_window_hybrid_events_total);
	seq_puts(m, "  bypass:\n");
	seq_printf(m, "    movable_bypass: %lu\n", mz->bypass_movable);
	seq_printf(m, "    reclaimable_bypass: %lu\n", mz->bypass_reclaimable);
	seq_printf(m, "    dma_zone_skips: %lu\n", mz->bypass_dma_zone_skips);
	seq_printf(m, "    dma32_zone_skips: %lu\n",
		   mz->bypass_dma32_zone_skips);
	seq_printf(m, "    cma_skips: %lu\n", mz->bypass_cma_skips);
	seq_printf(m, "    isolate_skips: %lu\n", mz->bypass_isolate_skips);
	seq_printf(m, "    highatomic_skips: %lu\n",
		   mz->bypass_highatomic_skips);
	seq_puts(m, "  tree:\n");
	seq_printf(m, "    extent_insert: %lu\n", mz->tree_extent_insert);
	seq_printf(m, "    extent_remove: %lu\n", mz->tree_extent_remove);
	seq_printf(m, "    extent_split: %lu\n", mz->tree_extent_split);
	seq_printf(m, "    extent_merge: %lu\n", mz->tree_extent_merge);
	seq_printf(m, "    key_change_reinsert: %lu\n",
		   mz->tree_key_change_reinsert);
	seq_printf(m, "    rb_check_failed: %lu\n", mz->tree_rb_check_failed);
	seq_puts(m, "  window:\n");
	seq_printf(m, "    current_left: %u\n", mz->window_left_pb);
	seq_printf(m, "    current_right: %u\n", mz->window_right_pb);
	seq_puts(m, "    pageblock_migratetype:\n");
	madoki_debug_print_mt_counts(m, "      ", &mt_counts);
	seq_printf(m, "    pageblock_guard_would_reprotect_current: %lu\n",
		   mt_counts.movable);
	seq_printf(m, "    resize_events: %lu\n", mz->window_resize_events);
	seq_printf(m, "    last_expand_pageblocks: %u\n",
		   mz->last_expand_pageblocks);
	seq_printf(m, "    last_shrink_pageblocks: %u\n",
		   mz->last_shrink_pageblocks);
	seq_printf(m, "    window_expand_attempted: %lu\n",
		   mz->window_expand_attempted);
	seq_printf(m, "    window_expand_attempts: %lu\n",
		   mz->window_expand_attempts);
	seq_printf(m, "    window_expand_success: %lu\n",
		   mz->window_expand_success);
	seq_printf(m, "    window_expand_failed: %lu\n",
		   mz->window_expand_failed);
	seq_printf(m, "    window_expand_fail_no_candidate: %lu\n",
		   mz->window_expand_fail_no_candidate);
	seq_printf(m, "    window_expand_fail_unsafe: %lu\n",
		   mz->window_expand_fail_unsafe);
	seq_printf(m, "    window_expand_left_success: %lu\n",
		   mz->window_expand_left_success);
	seq_printf(m, "    window_expand_right_success: %lu\n",
		   mz->window_expand_right_success);
	seq_printf(m, "    window_expand_no_left_candidate: %lu\n",
		   mz->window_expand_no_left_candidate);
	seq_printf(m, "    window_expand_no_right_candidate: %lu\n",
		   mz->window_expand_no_right_candidate);
	seq_printf(m, "    window_expand_left_boundary_eligible: %lu\n",
		   mz->window_expand_left_boundary_eligible);
	seq_printf(m, "    window_expand_right_boundary_eligible: %lu\n",
		   mz->window_expand_right_boundary_eligible);
	seq_printf(m, "    window_expand_left_boundary_not_eligible: %lu\n",
		   mz->window_expand_left_boundary_not_eligible);
	seq_printf(m, "    window_expand_right_boundary_not_eligible: %lu\n",
		   mz->window_expand_right_boundary_not_eligible);
	seq_printf(m, "    window_expand_left_boundary_free: %lu\n",
		   mz->window_expand_left_boundary_free);
	seq_printf(m, "    window_expand_right_boundary_free: %lu\n",
		   mz->window_expand_right_boundary_free);
	seq_printf(m, "    window_expand_left_boundary_not_free: %lu\n",
		   mz->window_expand_left_boundary_not_free);
	seq_printf(m, "    window_expand_right_boundary_not_free: %lu\n",
		   mz->window_expand_right_boundary_not_free);
	seq_printf(m, "    window_expand_left_eligible_free: %lu\n",
		   mz->window_expand_left_eligible_free);
	seq_printf(m, "    window_expand_right_eligible_free: %lu\n",
		   mz->window_expand_right_eligible_free);
	seq_printf(m, "    window_expand_left_eligible_not_free: %lu\n",
		   mz->window_expand_left_eligible_not_free);
	seq_printf(m, "    window_expand_right_eligible_not_free: %lu\n",
		   mz->window_expand_right_eligible_not_free);
	seq_printf(m, "    window_expand_scan_seen_left: %lu\n",
		   mz->window_expand_scan_seen_left);
	seq_printf(m, "    window_expand_scan_seen_right: %lu\n",
		   mz->window_expand_scan_seen_right);
	seq_printf(m, "    window_expand_scan_seen_nonboundary: %lu\n",
		   mz->window_expand_scan_seen_nonboundary);
	seq_printf(m, "    window_expand_scan_reject_not_boundary: %lu\n",
		   mz->window_expand_scan_reject_not_boundary);
	seq_printf(m, "    window_expand_scan_reject_not_clean: %lu\n",
		   mz->window_expand_scan_reject_not_clean);
	seq_printf(m, "    window_expand_scan_reject_special: %lu\n",
		   mz->window_expand_scan_reject_special);
	seq_printf(m, "    window_expand_scan_reject_zone_boundary: %lu\n",
		   mz->window_expand_scan_reject_zone_boundary);
	seq_printf(m, "    window_expand_scan_checked: %lu\n",
		   mz->window_expand_scan_checked);
	seq_printf(m, "    window_expand_skip_not_free: %lu\n",
		   mz->window_expand_skip_not_free);
	seq_printf(m, "    window_expand_skip_not_eligible: %lu\n",
		   mz->window_expand_skip_not_eligible);
	seq_printf(m, "    window_expand_skip_zone_or_range: %lu\n",
		   mz->window_expand_skip_zone_or_range);
	seq_printf(m, "    window_expand_skip_contains_movable: %lu\n",
		   mz->window_expand_skip_contains_movable);
	seq_printf(m, "    window_expand_skip_contains_unmovable: %lu\n",
		   mz->window_expand_skip_contains_unmovable);
	seq_printf(m, "    window_expand_skip_guard_conflict: %lu\n",
		   mz->window_expand_skip_guard_conflict);
	seq_printf(m, "    window_expand_scan_depth_total: %lu\n",
		   mz->window_expand_scan_depth_total);
	seq_printf(m, "    window_expand_boundary_candidate_checked: %lu\n",
		   mz->window_expand_boundary_candidate_checked);
	seq_printf(m, "    window_expand_boundary_candidate_eligible: %lu\n",
		   mz->window_expand_boundary_candidate_eligible);
	seq_printf(m, "    window_expand_boundary_candidate_free_suitable: %lu\n",
		   mz->window_expand_boundary_candidate_free_suitable);
	seq_printf(m, "    window_expand_boundary_candidate_selected: %lu\n",
		   mz->window_expand_boundary_candidate_selected);
	seq_printf(m, "    window_expand_boundary_candidate_reject_no_boundary: %lu\n",
		   mz->window_expand_boundary_candidate_reject_no_boundary);
	seq_printf(m, "    window_expand_boundary_candidate_reject_not_eligible: %lu\n",
		   mz->window_expand_boundary_candidate_reject_not_eligible);
	seq_printf(m, "    window_expand_boundary_candidate_reject_wrong_migratetype: %lu\n",
		   mz->window_expand_boundary_candidate_reject_wrong_migratetype);
	seq_printf(m, "    window_expand_boundary_candidate_reject_no_suitable_buddy: %lu\n",
		   mz->window_expand_boundary_candidate_reject_no_suitable_buddy);
	seq_printf(m, "    window_expand_boundary_candidate_reject_cross_pageblock_buddy: %lu\n",
		   mz->window_expand_boundary_candidate_reject_cross_pageblock_buddy);
	seq_printf(m, "    window_expand_boundary_candidate_reject_order_gt_pageblock: %lu\n",
		   mz->window_expand_boundary_candidate_reject_order_gt_pageblock);
	seq_printf(m, "    window_expand_boundary_candidate_reject_wrong_mt: %lu\n",
		   mz->window_expand_boundary_candidate_reject_wrong_mt);
	seq_printf(m, "    window_expand_boundary_candidate_reject_not_clean_movable: %lu\n",
		   mz->window_expand_boundary_candidate_reject_not_clean_movable);
	seq_printf(m, "    window_expand_boundary_candidate_reject_no_contained_buddy: %lu\n",
		   mz->window_expand_boundary_candidate_reject_no_contained_buddy);
	seq_printf(m, "    window_expand_boundary_candidate_contained_buddy_suitable: %lu\n",
		   mz->window_expand_boundary_candidate_contained_buddy_suitable);
	seq_printf(m, "    window_expand_boundary_success: %lu\n",
		   mz->window_expand_boundary_success);
	seq_printf(m, "    window_expand_boundary_reprotect_reached: %lu\n",
		   mz->window_expand_boundary_reprotect_reached);
	seq_printf(m, "    window_expand_boundary_prepare_attempted: %lu\n",
		   mz->window_expand_boundary_prepare_attempted);
	seq_printf(m, "    window_expand_boundary_prepare_selected: %lu\n",
		   mz->window_expand_boundary_prepare_selected);
	seq_printf(m, "    window_expand_boundary_prepare_no_candidate: %lu\n",
		   mz->window_expand_boundary_prepare_no_candidate);
	seq_printf(m, "    window_expand_boundary_prepare_success: %lu\n",
		   mz->window_expand_boundary_prepare_success);
	seq_printf(m, "    window_expand_boundary_prepare_no_boundary: %lu\n",
		   mz->window_expand_boundary_prepare_no_boundary);
	seq_printf(m, "    window_expand_boundary_prepare_not_eligible: %lu\n",
		   mz->window_expand_boundary_prepare_not_eligible);
	seq_printf(m, "    window_expand_boundary_prepare_has_unmovable: %lu\n",
		   mz->window_expand_boundary_prepare_has_unmovable);
	seq_printf(m, "    window_expand_boundary_prepare_skip_contains_unmovable: %lu\n",
		   mz->window_expand_boundary_prepare_skip_contains_unmovable);
	seq_printf(m, "    window_expand_boundary_prepare_skip_special: %lu\n",
		   mz->window_expand_boundary_prepare_skip_special);
	seq_printf(m, "    window_expand_boundary_prepare_no_movable_source: %lu\n",
		   mz->window_expand_boundary_prepare_no_movable_source);
	seq_printf(m, "    window_expand_boundary_prepare_movable_pages_seen: %lu\n",
		   mz->window_expand_boundary_prepare_movable_pages_seen);
	seq_printf(m, "    window_expand_boundary_prepare_migrate_attempted: %lu\n",
		   mz->window_expand_boundary_prepare_migrate_attempted);
	seq_printf(m, "    window_expand_boundary_prepare_migrate_success: %lu\n",
		   mz->window_expand_boundary_prepare_migrate_success);
	seq_printf(m, "    window_expand_boundary_prepare_migrate_failed: %lu\n",
		   mz->window_expand_boundary_prepare_migrate_failed);
	seq_printf(m, "    window_expand_boundary_prepare_no_target: %lu\n",
		   mz->window_expand_boundary_prepare_no_target);
	seq_printf(m, "    window_expand_boundary_prepare_budget_exhausted: %lu\n",
		   mz->window_expand_boundary_prepare_budget_exhausted);
	seq_printf(m, "    window_expand_boundary_prepare_exact_buddy_before: %lu\n",
		   mz->window_expand_boundary_prepare_exact_buddy_before);
	seq_printf(m, "    window_expand_boundary_prepare_exact_buddy_after: %lu\n",
		   mz->window_expand_boundary_prepare_exact_buddy_after);
	seq_printf(m, "    window_expand_boundary_prepare_largest_order_before: %lu\n",
		   mz->window_expand_boundary_prepare_largest_order_before);
	seq_printf(m, "    window_expand_boundary_prepare_largest_order_after: %lu\n",
		   mz->window_expand_boundary_prepare_largest_order_after);
	seq_printf(m, "    window_expand_boundary_prepare_wrong_migratetype_after: %lu\n",
		   mz->window_expand_boundary_prepare_wrong_migratetype_after);
	seq_printf(m, "    window_expand_boundary_prepare_order_mismatch_after: %lu\n",
		   mz->window_expand_boundary_prepare_order_mismatch_after);
	seq_printf(m, "    window_expand_boundary_prepare_last_pb: %u\n",
		   mz->window_expand_boundary_prepare_last_pb);
	seq_printf(m, "    window_expand_boundary_prepare_free_before: %u\n",
		   mz->window_expand_boundary_prepare_free_before);
	seq_printf(m, "    window_expand_boundary_prepare_free_after: %u\n",
		   mz->window_expand_boundary_prepare_free_after);
	seq_printf(m, "    window_expand_boundary_prepare_movable_before: %u\n",
		   mz->window_expand_boundary_prepare_movable_before);
	seq_printf(m, "    window_expand_boundary_prepare_movable_after: %u\n",
		   mz->window_expand_boundary_prepare_movable_after);
	seq_printf(m, "    window_expand_boundary_prepare_unmovable_before: %u\n",
		   mz->window_expand_boundary_prepare_unmovable_before);
	seq_printf(m, "    window_expand_boundary_prepare_unmovable_after: %u\n",
		   mz->window_expand_boundary_prepare_unmovable_after);
	seq_printf(m, "    window_expand_boundary_prepare_mt_before: %d\n",
		   mz->window_expand_boundary_prepare_mt_before);
	seq_printf(m, "    window_expand_boundary_prepare_mt_after: %d\n",
		   mz->window_expand_boundary_prepare_mt_after);
	for (i = 0; i < MADOKI_BOUNDARY_PREPARE_ORDER_SLOTS; i++)
		seq_printf(m, "    window_expand_boundary_prepare_order_before_%u: %lu\n",
			   i,
			   mz->window_expand_boundary_prepare_order_before[i]);
	for (i = 0; i < MADOKI_BOUNDARY_PREPARE_ORDER_SLOTS; i++)
		seq_printf(m, "    window_expand_boundary_prepare_order_after_%u: %lu\n",
			   i,
			   mz->window_expand_boundary_prepare_order_after[i]);
	seq_printf(m, "    window_expand_boundary_drain_attempted: %lu\n",
		   mz->window_expand_boundary_drain_attempted);
	seq_printf(m, "    window_expand_boundary_drain_success: %lu\n",
		   mz->window_expand_boundary_drain_success);
	seq_printf(m, "    window_expand_boundary_drain_failed: %lu\n",
		   mz->window_expand_boundary_drain_failed);
	seq_printf(m, "    window_expand_boundary_drain_budget_exhausted: %lu\n",
		   mz->window_expand_boundary_drain_budget_exhausted);
	seq_printf(m, "    window_expand_boundary_drain_no_boundary: %lu\n",
		   mz->window_expand_boundary_drain_no_boundary);
	seq_printf(m, "    window_expand_boundary_drain_not_eligible: %lu\n",
		   mz->window_expand_boundary_drain_not_eligible);
	seq_printf(m, "    window_expand_boundary_drain_exact_buddy_before: %lu\n",
		   mz->window_expand_boundary_drain_exact_buddy_before);
	seq_printf(m, "    window_expand_boundary_drain_exact_buddy_after: %lu\n",
		   mz->window_expand_boundary_drain_exact_buddy_after);
	seq_printf(m, "    window_expand_boundary_drain_largest_order_before: %lu\n",
		   mz->window_expand_boundary_drain_largest_order_before);
	seq_printf(m, "    window_expand_boundary_drain_largest_order_after: %lu\n",
		   mz->window_expand_boundary_drain_largest_order_after);
	seq_printf(m, "    window_expand_boundary_drain_batches: %lu\n",
		   mz->window_expand_boundary_drain_batches);
	seq_printf(m, "    window_expand_boundary_drain_migrate_attempted: %lu\n",
		   mz->window_expand_boundary_drain_migrate_attempted);
	seq_printf(m, "    window_expand_boundary_drain_migrate_success: %lu\n",
		   mz->window_expand_boundary_drain_migrate_success);
	seq_printf(m, "    window_expand_boundary_drain_migrate_failed: %lu\n",
		   mz->window_expand_boundary_drain_migrate_failed);
	seq_printf(m, "    window_expand_boundary_drain_putback: %lu\n",
		   mz->window_expand_boundary_drain_putback);
	seq_printf(m, "    window_expand_boundary_drain_no_target: %lu\n",
		   mz->window_expand_boundary_drain_no_target);
	seq_printf(m, "    window_expand_boundary_drain_target_excluded: %lu\n",
		   mz->window_expand_boundary_drain_target_excluded);
	seq_printf(m, "    window_expand_boundary_drain_order_mismatch_after: %lu\n",
		   mz->window_expand_boundary_drain_order_mismatch_after);
	seq_printf(m, "    window_expand_boundary_drain_wrong_migratetype_after: %lu\n",
		   mz->window_expand_boundary_drain_wrong_migratetype_after);
	seq_printf(m, "    window_expand_boundary_drain_residual_unsafe_after: %lu\n",
		   mz->window_expand_boundary_drain_residual_unsafe_after);
	seq_printf(m, "    window_expand_boundary_thp_seen: %lu\n",
		   mz->window_expand_boundary_thp_seen);
	seq_printf(m, "    window_expand_boundary_thp_full_pageblock: %lu\n",
		   mz->window_expand_boundary_thp_full_pageblock);
	seq_printf(m, "    window_expand_boundary_thp_partial: %lu\n",
		   mz->window_expand_boundary_thp_partial);
	seq_printf(m, "    window_expand_boundary_thp_cross_boundary: %lu\n",
		   mz->window_expand_boundary_thp_cross_boundary);
	seq_printf(m, "    window_expand_boundary_thp_dirty_writeback: %lu\n",
		   mz->window_expand_boundary_thp_dirty_writeback);
	seq_printf(m, "    window_expand_boundary_thp_pinned: %lu\n",
		   mz->window_expand_boundary_thp_pinned);
	seq_printf(m, "    window_expand_boundary_thp_unevictable: %lu\n",
		   mz->window_expand_boundary_thp_unevictable);
	seq_printf(m, "    window_expand_boundary_thp_isolated: %lu\n",
		   mz->window_expand_boundary_thp_isolated);
	seq_printf(m, "    window_expand_boundary_thp_unsafe: %lu\n",
		   mz->window_expand_boundary_thp_unsafe);
	seq_printf(m, "    window_expand_boundary_thp_migrate_attempted: %lu\n",
		   mz->window_expand_boundary_thp_migrate_attempted);
	seq_printf(m, "    window_expand_boundary_thp_migrate_success: %lu\n",
		   mz->window_expand_boundary_thp_migrate_success);
	seq_printf(m, "    window_expand_boundary_thp_migrate_failed: %lu\n",
		   mz->window_expand_boundary_thp_migrate_failed);
	seq_printf(m, "    window_expand_boundary_thp_migrate_no_target: %lu\n",
		   mz->window_expand_boundary_thp_migrate_no_target);
	seq_printf(m, "    window_expand_boundary_thp_migrate_putback: %lu\n",
		   mz->window_expand_boundary_thp_migrate_putback);
	seq_printf(m, "    window_expand_boundary_thp_split_attempted: %lu\n",
		   mz->window_expand_boundary_thp_split_attempted);
	seq_printf(m, "    window_expand_boundary_thp_split_success: %lu\n",
		   mz->window_expand_boundary_thp_split_success);
	seq_printf(m, "    window_expand_boundary_thp_split_failed: %lu\n",
		   mz->window_expand_boundary_thp_split_failed);
	seq_printf(m, "    window_expand_boundary_thp_split_rejected: %lu\n",
		   mz->window_expand_boundary_thp_split_rejected);
	seq_printf(m, "    window_expand_boundary_thp_exact_buddy_after: %lu\n",
		   mz->window_expand_boundary_thp_exact_buddy_after);
	seq_printf(m, "    window_expand_boundary_thp_order_mismatch_after: %lu\n",
		   mz->window_expand_boundary_thp_order_mismatch_after);
	seq_printf(m, "    window_expand_boundary_thp_residual_after: %lu\n",
		   mz->window_expand_boundary_thp_residual_after);
	seq_printf(m, "    window_expand_boundary_pending_exact_recorded: %lu\n",
		   mz->window_expand_boundary_pending_exact_recorded);
	seq_printf(m, "    window_expand_boundary_pending_exact_left: %lu\n",
		   mz->window_expand_boundary_pending_exact_left);
	seq_printf(m, "    window_expand_boundary_pending_exact_right: %lu\n",
		   mz->window_expand_boundary_pending_exact_right);
	seq_printf(m, "    window_expand_boundary_pending_exact_overwritten: %lu\n",
		   mz->window_expand_boundary_pending_exact_overwritten);
		seq_printf(m, "    window_expand_boundary_pending_exact_cleared: %lu\n",
			   mz->window_expand_boundary_pending_exact_cleared);
		seq_printf(m, "    window_expand_boundary_pending_exact_refused_live: %lu\n",
			   mz->window_expand_boundary_pending_exact_refused_live);
		seq_printf(m, "    window_expand_boundary_handoff_checked: %lu\n",
			   mz->window_expand_boundary_handoff_checked);
	seq_printf(m, "    window_expand_boundary_handoff_still_adjacent: %lu\n",
		   mz->window_expand_boundary_handoff_still_adjacent);
		seq_printf(m, "    window_expand_boundary_handoff_lost_not_adjacent: %lu\n",
			   mz->window_expand_boundary_handoff_lost_not_adjacent);
		seq_printf(m, "    window_expand_boundary_handoff_lost_expired: %lu\n",
			   mz->window_expand_boundary_handoff_lost_expired);
		seq_printf(m, "    window_expand_boundary_handoff_lost_generation: %lu\n",
			   mz->window_expand_boundary_handoff_lost_generation);
		seq_printf(m, "    window_expand_boundary_handoff_lost_not_buddy: %lu\n",
			   mz->window_expand_boundary_handoff_lost_not_buddy);
	seq_printf(m, "    window_expand_boundary_handoff_lost_wrong_order: %lu\n",
		   mz->window_expand_boundary_handoff_lost_wrong_order);
	seq_printf(m, "    window_expand_boundary_handoff_lost_wrong_migratetype: %lu\n",
		   mz->window_expand_boundary_handoff_lost_wrong_migratetype);
	seq_printf(m, "    window_expand_boundary_handoff_lost_not_on_freelist: %lu\n",
		   mz->window_expand_boundary_handoff_lost_not_on_freelist);
	seq_printf(m, "    window_expand_boundary_handoff_reject_policy: %lu\n",
		   mz->window_expand_boundary_handoff_reject_policy);
	seq_printf(m, "    window_expand_boundary_handoff_reject_special_mt: %lu\n",
		   mz->window_expand_boundary_handoff_reject_special_mt);
	seq_printf(m, "    window_expand_boundary_selector_pending_seen: %lu\n",
		   mz->window_expand_boundary_selector_pending_seen);
	seq_printf(m, "    window_expand_boundary_selector_pending_matched: %lu\n",
		   mz->window_expand_boundary_selector_pending_matched);
	seq_printf(m, "    window_expand_boundary_selector_pending_order_mismatch: %lu\n",
		   mz->window_expand_boundary_selector_pending_order_mismatch);
	seq_printf(m, "    window_expand_boundary_selector_pending_mt_mismatch: %lu\n",
		   mz->window_expand_boundary_selector_pending_mt_mismatch);
	seq_printf(m, "    window_expand_boundary_selector_pending_not_immediate: %lu\n",
		   mz->window_expand_boundary_selector_pending_not_immediate);
	seq_printf(m, "    window_expand_boundary_selector_pending_lost_before_select: %lu\n",
		   mz->window_expand_boundary_selector_pending_lost_before_select);
	seq_printf(m, "    window_expand_boundary_selector_pending_selected: %lu\n",
		   mz->window_expand_boundary_selector_pending_selected);
	seq_printf(m, "    window_expand_boundary_consume_attempted: %lu\n",
		   mz->window_expand_boundary_consume_attempted);
	seq_printf(m, "    window_expand_boundary_consume_alloc_success: %lu\n",
		   mz->window_expand_boundary_consume_alloc_success);
	seq_printf(m, "    window_expand_boundary_consume_alloc_failed: %lu\n",
		   mz->window_expand_boundary_consume_alloc_failed);
	seq_printf(m, "    window_expand_retry_after_prepare: %lu\n",
		   mz->window_expand_retry_after_prepare);
	seq_printf(m, "    window_expand_success_after_prepare: %lu\n",
		   mz->window_expand_success_after_prepare);
	seq_printf(m, "    window_expand_prepare_success_but_retry_failed: %lu\n",
		   mz->window_expand_prepare_success_but_retry_failed);
	seq_printf(m, "    window_expand_retry_failed_no_buddy: %lu\n",
		   mz->window_expand_retry_failed_no_buddy);
	seq_printf(m, "    window_expand_retry_failed_not_eligible: %lu\n",
		   mz->window_expand_retry_failed_not_eligible);
	seq_printf(m, "    window_expand_target_selected: %lu\n",
		   mz->window_expand_target_selected);
	seq_printf(m, "    window_expand_bounds_updated_before_alloc: %lu\n",
		   mz->window_expand_bounds_updated_before_alloc);
	seq_printf(m, "    window_expand_alloc_after_bounds_success: %lu\n",
		   mz->window_expand_alloc_after_bounds_success);
	seq_printf(m, "    window_expand_alloc_after_bounds_failed: %lu\n",
		   mz->window_expand_alloc_after_bounds_failed);
	seq_printf(m, "    window_expand_bounds_rollback: %lu\n",
		   mz->window_expand_bounds_rollback);
	seq_printf(m, "    window_expand_bounds_rollback_success: %lu\n",
		   mz->window_expand_bounds_rollback_success);
	seq_printf(m, "    window_expand_bounds_rollback_failed: %lu\n",
		   mz->window_expand_bounds_rollback_failed);
	seq_printf(m, "    window_expand_metadata_attach_success: %lu\n",
		   mz->window_expand_metadata_attach_success);
	seq_printf(m, "    window_expand_metadata_attach_failed: %lu\n",
		   mz->window_expand_metadata_attach_failed);
	seq_printf(m, "    window_expand_selected_alloc_wrong_pageblock: %lu\n",
		   mz->window_expand_selected_alloc_wrong_pageblock);
	seq_printf(m, "    window_expand_selected_alloc_failed_after_bounds: %lu\n",
		   mz->window_expand_selected_alloc_failed_after_bounds);
	seq_printf(m, "    window_expand_selected_order_gt_request: %lu\n",
		   mz->window_expand_selected_order_gt_request);
	seq_printf(m, "    window_expand_selected_order_eq_request: %lu\n",
		   mz->window_expand_selected_order_eq_request);
	seq_printf(m, "    window_expand_selected_order_lt_request: %lu\n",
		   mz->window_expand_selected_order_lt_request);
	seq_printf(m, "    window_expand_event_seq: %lu\n",
		   mz->window_expand_event_seq);
	seq_printf(m, "    window_expand_last_trigger_phase: %u\n",
		   mz->window_expand_last_trigger_phase);
	seq_printf(m, "    window_expand_success_seed_phase: %lu\n",
		   mz->window_expand_success_seed_phase);
	seq_printf(m, "    window_expand_success_workload_phase: %lu\n",
		   mz->window_expand_success_workload_phase);
	seq_printf(m, "    window_expand_success_debug_trigger_phase: %lu\n",
		   mz->window_expand_success_debug_trigger_phase);
	seq_printf(m, "    window_expand_counters_reset_after_seed: %lu\n",
		   mz->window_expand_counters_reset_after_seed);
	seq_printf(m, "    window_expand_blocks_before: %lu\n",
		   mz->window_expand_blocks_before);
	seq_printf(m, "    window_expand_blocks_after: %lu\n",
		   mz->window_expand_blocks_after);
	seq_printf(m, "    window_expand_extents_before: %lu\n",
		   mz->window_expand_extents_before);
	seq_printf(m, "    window_expand_extents_after: %lu\n",
		   mz->window_expand_extents_after);
	seq_printf(m, "    window_expand_old_left_pb_before: %u\n",
		   mz->window_expand_old_left_pb_before);
	seq_printf(m, "    window_expand_old_right_pb_before: %u\n",
		   mz->window_expand_old_right_pb_before);
	seq_printf(m, "    window_expand_new_left_pb_after: %u\n",
		   mz->window_expand_new_left_pb_after);
	seq_printf(m, "    window_expand_new_right_pb_after: %u\n",
		   mz->window_expand_new_right_pb_after);
	seq_printf(m, "    window_expand_old_metadata_preserved: %lu\n",
		   mz->window_expand_old_metadata_preserved);
	seq_printf(m, "    window_expand_new_target_metadata_attached: %lu\n",
		   mz->window_expand_new_target_metadata_attached);
	seq_printf(m, "    window_expand_remaining_pages_attached: %lu\n",
		   mz->window_expand_remaining_pages_attached);
	seq_printf(m, "    expanded_block_supply_seen: %lu\n",
		   mz->expanded_block_supply_seen);
	seq_printf(m, "    expanded_block_supply_consumed: %lu\n",
		   mz->expanded_block_supply_consumed);
	seq_printf(m, "    allocated_from_expanded_metadata: %lu\n",
		   mz->allocated_from_expanded_metadata);
	seq_printf(m, "    allocated_from_previous_expand_supply: %lu\n",
		   mz->allocated_from_previous_expand_supply);
	seq_printf(m, "    bulk_refill_from_expanded_block_attempted: %lu\n",
		   mz->bulk_refill_from_expanded_block_attempted);
	seq_printf(m, "    bulk_refill_from_expanded_block_success: %lu\n",
		   mz->bulk_refill_from_expanded_block_success);
	seq_printf(m, "    bulk_refill_from_expanded_block_pages: %lu\n",
		   mz->bulk_refill_from_expanded_block_pages);
	seq_printf(m, "    window_expand_previous_supply_start_pb: %u\n",
		   mz->window_expand_previous_supply_start_pb);
	seq_printf(m, "    window_expand_previous_supply_end_pb: %u\n",
		   mz->window_expand_previous_supply_end_pb);
	seq_printf(m, "    window_expand_last_consumed_supply_start_pb: %u\n",
		   mz->window_expand_last_consumed_supply_start_pb);
	seq_printf(m, "    window_expand_last_consumed_supply_end_pb: %u\n",
		   mz->window_expand_last_consumed_supply_end_pb);
	seq_printf(m, "    window_expand_last_target_pb: %u\n",
		   mz->window_expand_last_target_pb);
	seq_printf(m, "    window_expand_last_buddy_order: %u\n",
		   mz->window_expand_last_buddy_order);
	seq_printf(m, "    window_expand_last_requested_order: %u\n",
		   mz->window_expand_last_requested_order);
	seq_printf(m, "    window_expand_last_selected_order: %u\n",
		   mz->window_expand_last_selected_order);
	seq_printf(m, "    window_expand_last_buddy_start_pb: %u\n",
		   mz->window_expand_last_buddy_start_pb);
	seq_printf(m, "    window_expand_last_buddy_end_pb: %u\n",
		   mz->window_expand_last_buddy_end_pb);
	seq_printf(m, "    window_expand_last_selected_start_pb: %u\n",
		   mz->window_expand_last_selected_start_pb);
	seq_printf(m, "    window_expand_last_selected_end_pb: %u\n",
		   mz->window_expand_last_selected_end_pb);
	seq_printf(m, "    window_expand_last_right_pb_before: %u\n",
		   mz->window_expand_last_right_pb_before);
	seq_printf(m, "    window_expand_last_right_pb_after: %u\n",
		   mz->window_expand_last_right_pb_after);
	seq_printf(m, "    window_expand_last_target_start_pfn: %lu\n",
		   mz->window_expand_last_target_start_pfn);
	seq_printf(m, "    window_expand_last_target_end_pfn: %lu\n",
		   mz->window_expand_last_target_end_pfn);
	seq_printf(m, "    window_expand_last_selected_start_pfn: %lu\n",
		   mz->window_expand_last_selected_start_pfn);
	seq_printf(m, "    window_expand_last_selected_end_pfn: %lu\n",
		   mz->window_expand_last_selected_end_pfn);
	seq_printf(m, "    window_expand_last_alloc_pfn: %lu\n",
		   mz->window_expand_last_alloc_pfn);
	seq_printf(m, "    window_expand_last_alloc_in_selected_pageblock: %u\n",
		   mz->window_expand_last_alloc_in_selected_pageblock ? 1 : 0);
	seq_printf(m, "    window_expand_crossed_movable_pageblocks: %lu\n",
		   mz->window_expand_crossed_movable_pageblocks);
	seq_printf(m, "    window_expand_reject_intermediate_unmovable: %lu\n",
		   mz->window_expand_reject_intermediate_unmovable);
	seq_printf(m, "    window_expand_reject_intermediate_special: %lu\n",
		   mz->window_expand_reject_intermediate_special);
	seq_printf(m, "    window_unmovable_alloc_outside_before_expand_violation: %lu\n",
		   mz->window_unmovable_alloc_outside_before_expand_violation);
	seq_printf(m, "    window_unmovable_alloc_outside_after_expand_success: %lu\n",
		   mz->window_unmovable_alloc_outside_after_expand_success);
	seq_printf(m, "    window_expand_intermediate_checked: %lu\n",
		   mz->window_expand_intermediate_checked);
	seq_printf(m, "    window_expand_intermediate_crossed_movable_clean: %lu\n",
		   mz->window_expand_intermediate_crossed_movable_clean);
	seq_printf(m, "    window_expand_intermediate_crossed_hybrid: %lu\n",
		   mz->window_expand_intermediate_crossed_hybrid);
	seq_printf(m, "    window_expand_intermediate_crossed_unmovable: %lu\n",
		   mz->window_expand_intermediate_crossed_unmovable);
	seq_printf(m, "    window_expand_intermediate_crossed_reclaimable: %lu\n",
		   mz->window_expand_intermediate_crossed_reclaimable);
	seq_printf(m, "    window_expand_intermediate_reject_special: %lu\n",
		   mz->window_expand_intermediate_reject_special);
	seq_printf(m, "    window_expand_intermediate_reject_zone: %lu\n",
		   mz->window_expand_intermediate_reject_zone);
	seq_printf(m, "    window_expand_intermediate_reject_unmanaged: %lu\n",
		   mz->window_expand_intermediate_reject_unmanaged);
	seq_printf(m, "    window_expand_inventory_runs: %lu\n",
		   mz->window_expand_inventory_runs);
	seq_printf(m, "    window_expand_inventory_left_checked: %lu\n",
		   mz->window_expand_inventory_left_checked);
	seq_printf(m, "    window_expand_inventory_right_checked: %lu\n",
		   mz->window_expand_inventory_right_checked);
	seq_printf(m, "    window_expand_inventory_nearest_distance: %lu\n",
		   mz->window_expand_inventory_nearest_distance);
	seq_printf(m, "    window_expand_inventory_no_buddy: %lu\n",
		   mz->window_expand_inventory_no_buddy);
	seq_printf(m, "    window_expand_inventory_order_too_small: %lu\n",
		   mz->window_expand_inventory_order_too_small);
	seq_printf(m, "    window_expand_inventory_wrong_migratetype: %lu\n",
		   mz->window_expand_inventory_wrong_migratetype);
	seq_printf(m, "    window_expand_inventory_not_clean: %lu\n",
		   mz->window_expand_inventory_not_clean);
	seq_printf(m, "    window_expand_inventory_special: %lu\n",
		   mz->window_expand_inventory_special);
	seq_printf(m, "    window_expand_inventory_zone_or_unmanaged: %lu\n",
		   mz->window_expand_inventory_zone_or_unmanaged);
	seq_printf(m, "    window_expand_inventory_crossing_ok: %lu\n",
		   mz->window_expand_inventory_crossing_ok);
	seq_printf(m, "    window_expand_inventory_found_target: %lu\n",
		   mz->window_expand_inventory_found_target);
	seq_printf(m, "    window_expand_inventory_cross_pageblock_buddy: %lu\n",
		   mz->window_expand_inventory_cross_pageblock_buddy);
	seq_printf(m, "    test_seed_expand_right_attempted: %lu\n",
		   mz->test_seed_expand_right_attempted);
	seq_printf(m, "    test_seed_expand_right_success: %lu\n",
		   mz->test_seed_expand_right_success);
	seq_printf(m, "    test_seed_expand_right_failed: %lu\n",
		   mz->test_seed_expand_right_failed);
	seq_printf(m, "    test_seed_expand_right_target_pb: %u\n",
		   mz->test_seed_expand_right_target_pb);
	seq_printf(m, "    test_seed_expand_right_buddy_order: %u\n",
		   mz->test_seed_expand_right_buddy_order);
	seq_printf(m, "    test_seed_expand_right_buddy_start_pb: %u\n",
		   mz->test_seed_expand_right_buddy_start_pb);
	seq_printf(m, "    test_seed_expand_right_buddy_end_pb: %u\n",
		   mz->test_seed_expand_right_buddy_end_pb);
	seq_printf(m, "    test_seed_expand_right_right_before: %u\n",
		   mz->test_seed_expand_right_right_before);
	seq_printf(m, "    test_seed_expand_right_target_start_pfn: %lu\n",
		   mz->test_seed_expand_right_target_start_pfn);
	seq_printf(m, "    test_seed_expand_right_target_end_pfn: %lu\n",
		   mz->test_seed_expand_right_target_end_pfn);
	seq_printf(m, "    test_seed_append_right_attempted: %lu\n",
		   mz->test_seed_append_right_attempted);
	seq_printf(m, "    test_seed_append_right_success: %lu\n",
		   mz->test_seed_append_right_success);
	seq_printf(m, "    test_seed_append_right_failed: %lu\n",
		   mz->test_seed_append_right_failed);
	seq_printf(m, "    test_seed_append_right_existing_left_pb: %u\n",
		   mz->test_seed_append_right_existing_left_pb);
	seq_printf(m, "    test_seed_append_right_existing_right_pb: %u\n",
		   mz->test_seed_append_right_existing_right_pb);
	seq_printf(m, "    test_seed_append_right_target_pb: %u\n",
		   mz->test_seed_append_right_target_pb);
	seq_printf(m, "    test_seed_append_right_buddy_order: %u\n",
		   mz->test_seed_append_right_buddy_order);
	seq_printf(m, "    test_seed_append_right_buddy_start_pb: %u\n",
		   mz->test_seed_append_right_buddy_start_pb);
	seq_printf(m, "    test_seed_append_right_buddy_end_pb: %u\n",
		   mz->test_seed_append_right_buddy_end_pb);
	seq_printf(m, "    test_seed_append_right_blocks_before: %lu\n",
		   mz->test_seed_append_right_blocks_before);
	seq_printf(m, "    test_seed_append_right_extents_before: %lu\n",
		   mz->test_seed_append_right_extents_before);
	seq_printf(m, "    test_seed_append_right_target_start_pfn: %lu\n",
		   mz->test_seed_append_right_target_start_pfn);
	seq_printf(m, "    test_seed_append_right_target_end_pfn: %lu\n",
		   mz->test_seed_append_right_target_end_pfn);
	seq_printf(m, "    test_seed_append_right_target_clean_movable: %lu\n",
		   mz->test_seed_append_right_target_clean_movable);
	seq_printf(m, "    test_seed_append_right_has_contained_buddy: %lu\n",
		   mz->test_seed_append_right_has_contained_buddy);
	seq_printf(m, "    test_seed_append_right_second_target_pb: %u\n",
		   mz->test_seed_append_right_second_target_pb);
	seq_printf(m, "    test_seed_append_right_second_buddy_order: %u\n",
		   mz->test_seed_append_right_second_buddy_order);
	seq_printf(m, "    test_seed_append_right_second_buddy_start_pb: %u\n",
		   mz->test_seed_append_right_second_buddy_start_pb);
	seq_printf(m, "    test_seed_append_right_second_buddy_end_pb: %u\n",
		   mz->test_seed_append_right_second_buddy_end_pb);
	seq_printf(m, "    test_seed_append_right_second_target_start_pfn: %lu\n",
		   mz->test_seed_append_right_second_target_start_pfn);
	seq_printf(m, "    test_seed_append_right_second_target_end_pfn: %lu\n",
		   mz->test_seed_append_right_second_target_end_pfn);
	seq_printf(m, "    test_seed_append_right_second_target_clean_movable: %lu\n",
		   mz->test_seed_append_right_second_target_clean_movable);
	seq_printf(m, "    test_seed_append_right_second_has_contained_buddy: %lu\n",
		   mz->test_seed_append_right_second_has_contained_buddy);
	seq_printf(m, "    test_seed_append_right_two_targets: %lu\n",
		   mz->test_seed_append_right_two_targets);
	seq_printf(m, "    freshstate_setup_attempted: %lu\n",
		   mz->freshstate_setup_attempted);
	seq_printf(m, "    freshstate_setup_success: %lu\n",
		   mz->freshstate_setup_success);
	seq_printf(m, "    freshstate_setup_expected_no_candidate: %lu\n",
		   mz->freshstate_setup_expected_no_candidate);
	seq_printf(m, "    freshstate_setup_internal_failure: %lu\n",
		   mz->freshstate_setup_internal_failure);
	seq_printf(m, "    freshstate_setup_epoch: %lu\n",
		   mz->freshstate_setup_epoch);
	seq_printf(m, "    freshstate_setup_anchor_pb: %u\n",
		   mz->freshstate_setup_anchor_pb);
	seq_printf(m, "    freshstate_setup_target_pb: %u\n",
		   mz->freshstate_setup_target_pb);
	seq_printf(m, "    freshstate_setup_window_left_pb: %u\n",
		   mz->freshstate_setup_window_left_pb);
	seq_printf(m, "    freshstate_setup_window_right_pb: %u\n",
		   mz->freshstate_setup_window_right_pb);
	seq_printf(m, "    freshstate_setup_target_start_pfn: %lu\n",
		   mz->freshstate_setup_target_start_pfn);
	seq_printf(m, "    freshstate_setup_target_end_pfn: %lu\n",
		   mz->freshstate_setup_target_end_pfn);
	seq_printf(m, "    freshstate_setup_target_movable_pages: %lu\n",
		   mz->freshstate_setup_target_movable_pages);
	seq_printf(m, "    freshstate_setup_target_free_pages: %lu\n",
		   mz->freshstate_setup_target_free_pages);
	seq_printf(m, "    freshstate_setup_blocks_before: %lu\n",
		   mz->freshstate_setup_blocks_before);
	seq_printf(m, "    freshstate_setup_extents_before: %lu\n",
		   mz->freshstate_setup_extents_before);
	seq_printf(m, "    freshstate_setup_anchor_overlap: %lu\n",
		   mz->freshstate_setup_anchor_overlap);
	seq_printf(m, "    freshstate_setup_anchor_contained: %lu\n",
		   mz->freshstate_setup_anchor_contained);
	seq_printf(m, "    freshstate_expand_chain_attempted: %lu\n",
		   mz->freshstate_expand_chain_attempted);
	seq_printf(m, "    freshstate_expand_chain_setup_calls: %lu\n",
		   mz->freshstate_expand_chain_setup_calls);
	seq_printf(m, "    freshstate_expand_chain_success: %lu\n",
		   mz->freshstate_expand_chain_success);
	seq_printf(m, "    freshstate_expand_chain_prepare_calls: %lu\n",
		   mz->freshstate_expand_chain_prepare_calls);
	seq_printf(m, "    freshstate_expand_chain_drain_calls: %lu\n",
		   mz->freshstate_expand_chain_drain_calls);
	seq_printf(m, "    freshstate_expand_chain_consume_calls: %lu\n",
		   mz->freshstate_expand_chain_consume_calls);
	seq_printf(m, "    freshstate_expand_chain_no_pending: %lu\n",
		   mz->freshstate_expand_chain_no_pending);
	seq_printf(m, "    freshstate_expand_chain_lost_pending: %lu\n",
		   mz->freshstate_expand_chain_lost_pending);
	seq_printf(m, "    freshstate_expand_chain_success_before: %lu\n",
		   mz->freshstate_expand_chain_success_before);
	seq_printf(m, "    freshstate_expand_chain_success_after: %lu\n",
		   mz->freshstate_expand_chain_success_after);
	seq_printf(m, "    freshstate_expand_chain_window_right_before: %u\n",
		   mz->freshstate_expand_chain_window_right_before);
	seq_printf(m, "    freshstate_expand_chain_window_right_after: %u\n",
		   mz->freshstate_expand_chain_window_right_after);
	seq_printf(m, "    window_expand_boundary_residual_free: %lu\n",
		   mz->window_expand_boundary_residual_free);
	seq_printf(m, "    window_expand_boundary_residual_movable_lru_base: %lu\n",
		   mz->window_expand_boundary_residual_movable_lru_base);
	seq_printf(m, "    window_expand_boundary_residual_lru_dirty_writeback: %lu\n",
		   mz->window_expand_boundary_residual_lru_dirty_writeback);
	seq_printf(m, "    window_expand_boundary_residual_non_lru: %lu\n",
		   mz->window_expand_boundary_residual_non_lru);
	seq_printf(m, "    window_expand_boundary_residual_compound: %lu\n",
		   mz->window_expand_boundary_residual_compound);
	seq_printf(m, "    window_expand_boundary_residual_thp: %lu\n",
		   mz->window_expand_boundary_residual_thp);
	seq_printf(m, "    window_expand_boundary_residual_hugetlb: %lu\n",
		   mz->window_expand_boundary_residual_hugetlb);
	seq_printf(m, "    window_expand_boundary_residual_unevictable: %lu\n",
		   mz->window_expand_boundary_residual_unevictable);
	seq_printf(m, "    window_expand_boundary_residual_pinned: %lu\n",
		   mz->window_expand_boundary_residual_pinned);
	seq_printf(m, "    window_expand_boundary_residual_slab: %lu\n",
		   mz->window_expand_boundary_residual_slab);
	seq_printf(m, "    window_expand_boundary_residual_reserved: %lu\n",
		   mz->window_expand_boundary_residual_reserved);
	seq_printf(m, "    window_expand_boundary_residual_offline: %lu\n",
		   mz->window_expand_boundary_residual_offline);
	seq_printf(m, "    window_expand_boundary_residual_hwpoison: %lu\n",
		   mz->window_expand_boundary_residual_hwpoison);
	seq_printf(m, "    window_expand_boundary_residual_zone_device: %lu\n",
		   mz->window_expand_boundary_residual_zone_device);
	seq_printf(m, "    window_expand_boundary_residual_isolated: %lu\n",
		   mz->window_expand_boundary_residual_isolated);
	seq_printf(m, "    window_expand_boundary_residual_unknown: %lu\n",
		   mz->window_expand_boundary_residual_unknown);
	seq_printf(m, "    window_expand_candidate_not_clean: %lu\n",
		   mz->window_expand_candidate_not_clean);
	seq_printf(m, "    window_expand_candidate_special_block: %lu\n",
		   mz->window_expand_candidate_special_block);
	seq_printf(m, "    window_expand_candidate_zone_boundary: %lu\n",
		   mz->window_expand_candidate_zone_boundary);
	seq_printf(m, "    window_expand_failed_at_zone_boundary: %lu\n",
		   mz->window_expand_failed_at_zone_boundary);
	seq_printf(m, "    window_expand_failed_unmanaged_zone: %lu\n",
		   mz->window_expand_failed_unmanaged_zone);
	seq_printf(m, "    window_expand_failed_dma_dma32: %lu\n",
		   mz->window_expand_failed_dma_dma32);
	seq_printf(m, "    window_expand_failed_no_next_pageblock: %lu\n",
		   mz->window_expand_failed_no_next_pageblock);
	seq_printf(m, "    window_expand_failed_window_limit: %lu\n",
		   mz->window_expand_failed_window_limit);
	seq_printf(m, "    window_expand_failed_special_migratetype: %lu\n",
		   mz->window_expand_failed_special_migratetype);
	seq_printf(m, "    window_expand_failed_not_free_or_not_eligible: %lu\n",
		   mz->window_expand_failed_not_free_or_not_eligible);
	seq_printf(m, "    window_expand_failed_lock_contended: %lu\n",
		   mz->window_expand_failed_lock_contended);
	seq_printf(m, "    window_expand_failed_unknown: %lu\n",
		   mz->window_expand_failed_unknown);
	seq_printf(m, "    window_shrink_attempts: %lu\n",
		   mz->window_shrink_attempts);
	seq_printf(m, "    window_shrink_success: %lu\n",
		   mz->window_shrink_success);
	seq_printf(m, "    window_shrink_failed: %lu\n",
		   mz->window_shrink_failed);
	seq_printf(m, "    window_shrink_fail_busy: %lu\n",
		   mz->window_shrink_fail_busy);
	seq_printf(m, "    window_shrink_skip_contains_unmovable: %lu\n",
		   mz->window_shrink_skip_contains_unmovable);
	seq_printf(m, "    window_shrink_skip_not_boundary: %lu\n",
		   mz->window_shrink_skip_not_boundary);
	seq_printf(m, "    window_shrink_skip_not_eligible: %lu\n",
		   mz->window_shrink_skip_not_eligible);
	seq_printf(m, "    window_shrink_fail_empty_or_min_window: %lu\n",
		   mz->window_shrink_fail_empty_or_min_window);
	seq_printf(m, "    window_shrink_left_success: %lu\n",
		   mz->window_shrink_left_success);
	seq_printf(m, "    window_shrink_right_success: %lu\n",
		   mz->window_shrink_right_success);
	seq_printf(m, "    window_shrink_attempted: %lu\n",
		   mz->window_shrink_attempted);
	seq_printf(m, "    window_shrink_right_attempted: %lu\n",
		   mz->window_shrink_right_attempted);
	seq_printf(m, "    window_shrink_refused_uncertain: %lu\n",
		   mz->window_shrink_refused_uncertain);
	seq_printf(m, "    window_shrink_refused_live_metadata: %lu\n",
		   mz->window_shrink_refused_live_metadata);
	seq_printf(m, "    window_shrink_refused_live_immovable: %lu\n",
		   mz->window_shrink_refused_live_immovable);
	seq_printf(m, "    window_shrink_refused_unknown_page: %lu\n",
		   mz->window_shrink_refused_unknown_page);
	seq_printf(m, "    window_shrink_extent_update_success: %lu\n",
		   mz->window_shrink_extent_update_success);
	seq_printf(m, "    window_shrink_extent_update_failed: %lu\n",
		   mz->window_shrink_extent_update_failed);
	seq_printf(m, "    window_shrink_removed_block_seen: %lu\n",
		   mz->window_shrink_removed_block_seen);
	seq_printf(m, "    window_shrink_removed_block_reused_as_metadata: %lu\n",
		   mz->window_shrink_removed_block_reused_as_metadata);
	seq_printf(m, "    window_shrink_stale_after_shrink: %lu\n",
		   mz->window_shrink_stale_after_shrink);
	seq_printf(m, "    window_shrink_blocks_covered_after_shrink: %lu\n",
		   mz->window_shrink_blocks_covered_after_shrink);
	seq_printf(m, "    window_shrink_release_right_attempted: %lu\n",
		   mz->window_shrink_release_right_attempted);
	seq_printf(m, "    window_shrink_release_right_success: %lu\n",
		   mz->window_shrink_release_right_success);
	seq_printf(m, "    window_shrink_release_right_failed: %lu\n",
		   mz->window_shrink_release_right_failed);
	seq_printf(m, "    window_shrink_last_right_before: %u\n",
		   mz->window_shrink_last_right_before);
	seq_printf(m, "    window_shrink_last_right_after: %u\n",
		   mz->window_shrink_last_right_after);
	seq_printf(m, "    window_shrink_last_removed_pb: %u\n",
		   mz->window_shrink_last_removed_pb);
	seq_printf(m, "    window_shrink_last_released_pb: %u\n",
		   mz->window_shrink_last_released_pb);
	seq_printf(m, "    movable_page_seen: %lu\n",
		   mz->movable_page_seen);
	seq_printf(m, "    movable_page_excluded_from_immovable_window: %lu\n",
		   mz->movable_page_excluded_from_immovable_window);
	seq_printf(m, "    movable_only_pageblock_seen: %lu\n",
		   mz->movable_only_pageblock_seen);
	seq_printf(m, "    movable_only_pageblock_excluded: %lu\n",
		   mz->movable_only_pageblock_excluded);
	seq_printf(m, "    unknown_page_seen: %lu\n",
		   mz->unknown_page_seen);
	seq_printf(m, "    unknown_page_blocks_shrink: %lu\n",
		   mz->unknown_page_blocks_shrink);
	seq_printf(m, "    immovable_page_seen: %lu\n",
		   mz->immovable_page_seen);
	seq_printf(m, "    immovable_page_blocks_shrink: %lu\n",
		   mz->immovable_page_blocks_shrink);
	seq_printf(m, "    free_page_seen: %lu\n",
		   mz->free_page_seen);
	seq_printf(m, "    free_page_nonblocking_seen: %lu\n",
		   mz->free_page_nonblocking_seen);
	seq_printf(m, "    movable_exclusion_last_pb: %u\n",
		   mz->movable_exclusion_last_pb);
	seq_printf(m, "    movable_exclusion_last_free_pages: %lu\n",
		   mz->movable_exclusion_last_free_pages);
	seq_printf(m, "    movable_exclusion_last_movable_pages: %lu\n",
		   mz->movable_exclusion_last_movable_pages);
	seq_printf(m, "    movable_exclusion_last_immovable_pages: %lu\n",
		   mz->movable_exclusion_last_immovable_pages);
	seq_printf(m, "    movable_exclusion_last_unknown_pages: %lu\n",
		   mz->movable_exclusion_last_unknown_pages);
	seq_printf(m, "    window_anchor_scan_success: %lu\n",
		   mz->window_anchor_scan_success);
	seq_printf(m, "    window_anchor_scan_empty_expected: %lu\n",
		   mz->window_anchor_scan_empty_expected);
	seq_printf(m, "    window_anchor_overlap_success: %lu\n",
		   mz->window_anchor_overlap_success);
	seq_printf(m, "    window_anchor_overlap_failure: %lu\n",
		   mz->window_anchor_overlap_failure);
	seq_printf(m, "    window_anchor_drift_refused: %lu\n",
		   mz->window_anchor_drift_refused);
	seq_printf(m, "    window_anchor_repair_success: %lu\n",
		   mz->window_anchor_repair_success);
	seq_printf(m, "    window_anchor_repair_failed_internal: %lu\n",
		   mz->window_anchor_repair_failed_internal);
	seq_printf(m, "    window_anchor_movable_excluded: %lu\n",
		   mz->window_anchor_movable_excluded);
	seq_printf(m, "    window_anchor_movable_only_refused: %lu\n",
		   mz->window_anchor_movable_only_refused);
	seq_printf(m, "    window_refresh_anchor_checked: %lu\n",
		   mz->window_refresh_anchor_checked);
	seq_printf(m, "    window_refresh_anchor_ok: %lu\n",
		   mz->window_refresh_anchor_ok);
	seq_printf(m, "    window_refresh_anchor_refused: %lu\n",
		   mz->window_refresh_anchor_refused);
	seq_printf(m, "    window_adopt_anchor_checked: %lu\n",
		   mz->window_adopt_anchor_checked);
	seq_printf(m, "    window_adopt_anchor_ok: %lu\n",
		   mz->window_adopt_anchor_ok);
	seq_printf(m, "    window_adopt_anchor_refused: %lu\n",
		   mz->window_adopt_anchor_refused);
	seq_printf(m, "    window_adopt_movable_only_refused: %lu\n",
		   mz->window_adopt_movable_only_refused);
	seq_printf(m, "    window_expand_anchor_checked: %lu\n",
		   mz->window_expand_anchor_checked);
	seq_printf(m, "    window_expand_anchor_ok: %lu\n",
		   mz->window_expand_anchor_ok);
	seq_printf(m, "    window_expand_anchor_refused: %lu\n",
		   mz->window_expand_anchor_refused);
	seq_printf(m, "    window_expand_movable_only_refused: %lu\n",
		   mz->window_expand_movable_only_refused);
	seq_printf(m, "    window_shrink_anchor_checked: %lu\n",
		   mz->window_shrink_anchor_checked);
	seq_printf(m, "    window_shrink_anchor_ok: %lu\n",
		   mz->window_shrink_anchor_ok);
	seq_printf(m, "    window_shrink_anchor_refused: %lu\n",
		   mz->window_shrink_anchor_refused);
	seq_printf(m, "    window_normal_shrink_success: %lu\n",
		   mz->window_normal_shrink_success);
	seq_printf(m, "    window_normal_shrink_wrong_boundary: %lu\n",
		   mz->window_normal_shrink_wrong_boundary);
	seq_printf(m, "    window_normal_shrink_drift_after_shrink: %lu\n",
		   mz->window_normal_shrink_drift_after_shrink);
	seq_printf(m, "    window_anchor_generation: %lu\n",
		   mz->window_anchor_generation);
	seq_printf(m, "    window_anchor_last_min_pb: %u\n",
		   mz->window_anchor_last_min_pb);
	seq_printf(m, "    window_anchor_last_max_pb: %u\n",
		   mz->window_anchor_last_max_pb);
	seq_printf(m, "    window_anchor_last_window_left_pb: %u\n",
		   mz->window_anchor_last_window_left_pb);
	seq_printf(m, "    window_anchor_last_window_right_pb: %u\n",
		   mz->window_anchor_last_window_right_pb);
	seq_printf(m, "    window_anchor_last_count: %lu\n",
		   mz->window_anchor_last_count);
	seq_printf(m, "    window_anchor_last_movable_excluded: %lu\n",
		   mz->window_anchor_last_movable_excluded);
	seq_printf(m, "    window_anchor_last_empty_reason: %u\n",
		   mz->window_anchor_last_empty_reason);
	seq_printf(m, "    migration_dryrun_attempted: %lu\n",
		   mz->migration_dryrun_attempted);
	seq_printf(m, "    migration_dryrun_success: %lu\n",
		   mz->migration_dryrun_success);
	seq_printf(m, "    migration_dryrun_no_destination: %lu\n",
		   mz->migration_dryrun_no_destination);
	seq_printf(m, "    migration_dryrun_source_movable_pages: %lu\n",
		   mz->migration_dryrun_source_movable_pages);
	seq_printf(m, "    migration_dryrun_dest_outside_window: %lu\n",
		   mz->migration_dryrun_dest_outside_window);
	seq_printf(m, "    migration_dryrun_dest_inside_window_rejected: %lu\n",
		   mz->migration_dryrun_dest_inside_window_rejected);
	seq_printf(m, "    migration_required_for_shrink: %lu\n",
		   mz->migration_required_for_shrink);
	seq_printf(m, "    migration_not_attempted_in_73J: %lu\n",
		   mz->migration_not_attempted_in_73J);
	seq_printf(m, "    migration_dryrun_last_source_pb: %u\n",
		   mz->migration_dryrun_last_source_pb);
	seq_printf(m, "    migration_dryrun_last_dest_pb: %u\n",
		   mz->migration_dryrun_last_dest_pb);
	seq_printf(m, "    shrink_candidate_scanned: %lu\n",
		   mz->shrink_candidate_scanned);
	seq_printf(m, "    shrink_empty_boundary_success: %lu\n",
		   mz->shrink_empty_boundary_success);
	seq_printf(m, "    shrink_free_boundary_success: %lu\n",
		   mz->shrink_free_boundary_success);
	seq_printf(m, "    shrink_seen_movable_nonblocking: %lu\n",
		   mz->shrink_seen_movable_nonblocking);
	seq_printf(m, "    shrink_pending_migration_movable: %lu\n",
		   mz->shrink_pending_migration_movable);
	seq_printf(m, "    shrink_refused_live_movable_without_migration: %lu\n",
		   mz->shrink_refused_live_movable_without_migration);
	seq_printf(m, "    shrink_refused_consumed_supply: %lu\n",
		   mz->shrink_refused_consumed_supply);
	seq_printf(m, "    shrink_removed_block_has_no_coverage: %lu\n",
		   mz->shrink_removed_block_has_no_coverage);
	seq_printf(m, "    shrink_live_movable_not_removed: %lu\n",
		   mz->shrink_live_movable_not_removed);
	seq_printf(m, "    boundary_movable_seed_attempted: %lu\n",
		   mz->boundary_movable_seed_attempted);
	seq_printf(m, "    boundary_movable_seed_success: %lu\n",
		   mz->boundary_movable_seed_success);
	seq_printf(m, "    boundary_movable_seed_failed: %lu\n",
		   mz->boundary_movable_seed_failed);
	seq_printf(m, "    boundary_movable_seed_left_pb: %u\n",
		   mz->boundary_movable_seed_left_pb);
	seq_printf(m, "    boundary_movable_seed_right_pb: %u\n",
		   mz->boundary_movable_seed_right_pb);
	seq_printf(m, "    boundary_movable_seed_source_movable_pages: %lu\n",
		   mz->boundary_movable_seed_source_movable_pages);
	seq_printf(m, "    migration_dryrun_boundary_attempted: %lu\n",
		   mz->migration_dryrun_boundary_attempted);
	seq_printf(m, "    migration_dryrun_boundary_success: %lu\n",
		   mz->migration_dryrun_boundary_success);
	seq_printf(m, "    migration_dryrun_source_is_current_boundary: %lu\n",
		   mz->migration_dryrun_source_is_current_boundary);
	seq_printf(m, "    migration_dryrun_source_not_current_boundary_rejected: %lu\n",
		   mz->migration_dryrun_source_not_current_boundary_rejected);
	seq_printf(m, "    migration_dryrun_dest_is_source_rejected: %lu\n",
		   mz->migration_dryrun_dest_is_source_rejected);
	seq_printf(m, "    migration_dryrun_dest_uses_madoki_metadata_rejected: %lu\n",
		   mz->migration_dryrun_dest_uses_madoki_metadata_rejected);
	seq_printf(m, "    migration_not_attempted_real: %lu\n",
		   mz->migration_not_attempted_real);
	seq_printf(m, "    boundary_migration_attempted: %lu\n",
		   mz->boundary_migration_attempted);
	seq_printf(m, "    boundary_migration_success: %lu\n",
		   mz->boundary_migration_success);
	seq_printf(m, "    boundary_migration_source_is_current_right: %lu\n",
		   mz->boundary_migration_source_is_current_right);
	seq_printf(m, "    boundary_migration_source_not_current_right_rejected: %lu\n",
		   mz->boundary_migration_source_not_current_right_rejected);
	seq_printf(m, "    boundary_migration_source_pages_scanned: %lu\n",
		   mz->boundary_migration_source_pages_scanned);
	seq_printf(m, "    boundary_migration_source_movable_pages: %lu\n",
		   mz->boundary_migration_source_movable_pages);
	seq_printf(m, "    boundary_migration_source_free_pages: %lu\n",
		   mz->boundary_migration_source_free_pages);
	seq_printf(m, "    boundary_migration_source_unsafe_pages: %lu\n",
		   mz->boundary_migration_source_unsafe_pages);
	seq_printf(m, "    boundary_migration_isolated_pages: %lu\n",
		   mz->boundary_migration_isolated_pages);
	seq_printf(m, "    boundary_migration_isolate_failed: %lu\n",
		   mz->boundary_migration_isolate_failed);
	seq_printf(m, "    boundary_migration_pages_attempted: %lu\n",
		   mz->boundary_migration_pages_attempted);
	seq_printf(m, "    boundary_migration_pages_succeeded: %lu\n",
		   mz->boundary_migration_pages_succeeded);
	seq_printf(m, "    boundary_migration_pages_failed: %lu\n",
		   mz->boundary_migration_pages_failed);
	seq_printf(m, "    boundary_migration_putback_pages: %lu\n",
		   mz->boundary_migration_putback_pages);
	seq_printf(m, "    boundary_migration_left_isolated_pages: %lu\n",
		   mz->boundary_migration_left_isolated_pages);
	seq_printf(m, "    boundary_migration_dest_outside_window: %lu\n",
		   mz->boundary_migration_dest_outside_window);
	seq_printf(m, "    boundary_migration_dest_inside_window_rejected: %lu\n",
		   mz->boundary_migration_dest_inside_window_rejected);
	seq_printf(m, "    boundary_migration_dest_is_source_rejected: %lu\n",
		   mz->boundary_migration_dest_is_source_rejected);
	seq_printf(m, "    boundary_migration_dest_madoki_metadata_rejected: %lu\n",
		   mz->boundary_migration_dest_madoki_metadata_rejected);
	seq_printf(m, "    boundary_migration_dest_selected_metadata_rejected: %lu\n",
		   mz->boundary_migration_dest_selected_metadata_rejected);
	seq_printf(m, "    boundary_migration_dest_no_safe_page: %lu\n",
		   mz->boundary_migration_dest_no_safe_page);
	seq_printf(m, "    boundary_migration_source_empty_after: %lu\n",
		   mz->boundary_migration_source_empty_after);
	seq_printf(m, "    boundary_migration_source_free_after: %lu\n",
		   mz->boundary_migration_source_free_after);
	seq_printf(m, "    boundary_migration_source_still_live_movable_after: %lu\n",
		   mz->boundary_migration_source_still_live_movable_after);
	seq_printf(m, "    boundary_migration_no_unknown_after: %lu\n",
		   mz->boundary_migration_no_unknown_after);
	seq_printf(m, "    boundary_migration_no_immovable_after: %lu\n",
		   mz->boundary_migration_no_immovable_after);
	seq_printf(m, "    boundary_migration_no_metadata_after: %lu\n",
		   mz->boundary_migration_no_metadata_after);
	seq_printf(m, "    boundary_migration_last_source_pb: %u\n",
		   mz->boundary_migration_last_source_pb);
	seq_printf(m, "    boundary_migration_dest_pb_last: %u\n",
		   mz->boundary_migration_dest_pb_last);
	seq_printf(m, "    boundary_migration_dest_pb_min: %u\n",
		   mz->boundary_migration_dest_pb_min);
	seq_printf(m, "    boundary_migration_dest_pb_max: %u\n",
		   mz->boundary_migration_dest_pb_max);
	seq_printf(m, "    boundary_migration_dest_pbs_seen: %lu\n",
		   mz->boundary_migration_dest_pbs_seen);
	seq_printf(m, "    boundary_migration_dest_all_outside_window: %lu\n",
		   mz->boundary_migration_dest_all_outside_window);
	seq_printf(m, "    boundary_migration_dest_any_inside_window: %lu\n",
		   mz->boundary_migration_dest_any_inside_window);
	seq_printf(m, "    boundary_migration_dest_any_source_pb: %lu\n",
		   mz->boundary_migration_dest_any_source_pb);
	seq_printf(m, "    boundary_migration_dest_any_madoki_metadata: %lu\n",
		   mz->boundary_migration_dest_any_madoki_metadata);
	seq_printf(m, "    boundary_migration_accepted_dest_count_last: %lu\n",
		   mz->boundary_migration_accepted_dest_count_last);
	seq_printf(m, "    boundary_migration_accepted_dest_pb_last: %u\n",
		   mz->boundary_migration_accepted_dest_pb_last);
	seq_printf(m, "    boundary_migration_accepted_dest_pb_min: %u\n",
		   mz->boundary_migration_accepted_dest_pb_min);
	seq_printf(m, "    boundary_migration_accepted_dest_pb_max: %u\n",
		   mz->boundary_migration_accepted_dest_pb_max);
	seq_printf(m, "    boundary_migration_accepted_all_outside_last: %lu\n",
		   mz->boundary_migration_accepted_all_outside_last);
	seq_printf(m, "    boundary_migration_accepted_any_inside_last: %lu\n",
		   mz->boundary_migration_accepted_any_inside_last);
	seq_printf(m, "    boundary_migration_accepted_any_source_last: %lu\n",
		   mz->boundary_migration_accepted_any_source_last);
	seq_printf(m, "    boundary_migration_accepted_any_metadata_last: %lu\n",
		   mz->boundary_migration_accepted_any_metadata_last);
	seq_printf(m, "    boundary_migration_accepted_any_selected_last: %lu\n",
		   mz->boundary_migration_accepted_any_selected_last);
	seq_printf(m, "    boundary_migration_accepted_any_consumed_last: %lu\n",
		   mz->boundary_migration_accepted_any_consumed_last);
	seq_printf(m, "    boundary_migration_accepted_window_left_last: %u\n",
		   mz->boundary_migration_accepted_window_left_last);
	seq_printf(m, "    boundary_migration_accepted_window_right_last: %u\n",
		   mz->boundary_migration_accepted_window_right_last);
	seq_printf(m, "    boundary_migration_accepted_direction_left_last: %lu\n",
		   mz->boundary_migration_accepted_direction_left_last);
	seq_printf(m, "    boundary_migration_accepted_direction_right_last: %lu\n",
		   mz->boundary_migration_accepted_direction_right_last);
	seq_printf(m, "    boundary_migration_accepted_direction_mixed_last: %lu\n",
		   mz->boundary_migration_accepted_direction_mixed_last);
	seq_printf(m, "    boundary_migration_accepted_direction_unknown_last: %lu\n",
		   mz->boundary_migration_accepted_direction_unknown_last);
	seq_printf(m, "    shrink_after_migration_attempted: %lu\n",
		   mz->shrink_after_migration_attempted);
	seq_printf(m, "    shrink_after_migration_success: %lu\n",
		   mz->shrink_after_migration_success);
	seq_printf(m, "    shrink_after_migration_source_pb: %u\n",
		   mz->shrink_after_migration_source_pb);
	seq_printf(m, "    shrink_after_migration_old_right: %u\n",
		   mz->shrink_after_migration_old_right);
	seq_printf(m, "    shrink_after_migration_new_right: %u\n",
		   mz->shrink_after_migration_new_right);
	seq_printf(m, "    shrink_after_migration_removed_block_no_coverage: %lu\n",
		   mz->shrink_after_migration_removed_block_no_coverage);
	seq_printf(m, "    shrink_after_migration_removed_block_no_live_movable: %lu\n",
		   mz->shrink_after_migration_removed_block_no_live_movable);
	seq_printf(m, "    shrink_after_migration_removed_block_no_metadata: %lu\n",
		   mz->shrink_after_migration_removed_block_no_metadata);
	seq_printf(m, "    shrink_after_migration_stale: %lu\n",
		   mz->shrink_after_migration_stale);
	seq_printf(m, "    shrink_after_migration_check_passed: %lu\n",
		   mz->shrink_after_migration_check_passed);
	seq_puts(m, "  boundary_state_73m:\n");
	seq_printf(m, "    boundary_state_run_id: %llu\n",
		   (unsigned long long)mz->boundary_state_run_id);
	seq_printf(m, "    boundary_state_current: %s\n",
		   madoki_boundary_state_machine_name(mz->boundary_state_current));
	seq_printf(m, "    boundary_state_run_active: %u\n",
		   mz->boundary_state_run_active ? 1 : 0);
	seq_printf(m, "    boundary_guard_in_progress: %u\n",
		   mz->boundary_guard_in_progress ? 1 : 0);
	seq_printf(m, "    boundary_state_run_started: %lu\n",
		   mz->boundary_state_run_started);
	seq_printf(m, "    boundary_state_run_completed: %lu\n",
		   mz->boundary_state_run_completed);
	seq_printf(m, "    boundary_state_run_aborted_expected: %lu\n",
		   mz->boundary_state_run_aborted_expected);
	seq_printf(m, "    boundary_state_run_failed_internal: %lu\n",
		   mz->boundary_state_run_failed_internal);
	seq_printf(m, "    boundary_state_invalid_transition: %lu\n",
		   mz->boundary_state_invalid_transition);
	seq_printf(m, "    boundary_state_source_pb: %u\n",
		   mz->boundary_state_source_pb);
	seq_printf(m, "    boundary_state_old_left: %u\n",
		   mz->boundary_state_old_left);
	seq_printf(m, "    boundary_state_old_right: %u\n",
		   mz->boundary_state_old_right);
	seq_printf(m, "    boundary_state_new_left: %u\n",
		   mz->boundary_state_new_left);
	seq_printf(m, "    boundary_state_new_right: %u\n",
		   mz->boundary_state_new_right);
	seq_printf(m, "    boundary_state_source_is_current_right: %lu\n",
		   mz->boundary_state_source_is_current_right);
	seq_printf(m, "    boundary_state_shrink_source_matches_migration_source: %lu\n",
		   mz->boundary_state_shrink_source_matches_migration_source);
	seq_printf(m, "    boundary_state_stale_active_after_return: %lu\n",
		   mz->boundary_state_stale_active_after_return);
	seq_printf(m, "    boundary_state_left_isolated_after_return: %lu\n",
		   mz->boundary_state_left_isolated_after_return);
	seq_printf(m, "    boundary_guarded_sequence_attempted: %lu\n",
		   mz->boundary_guarded_sequence_attempted);
	seq_printf(m, "    boundary_guarded_sequence_success: %lu\n",
		   mz->boundary_guarded_sequence_success);
	seq_printf(m, "    boundary_guard_active: %lu\n",
		   mz->boundary_guard_active);
	seq_printf(m, "    boundary_guard_released: %lu\n",
		   mz->boundary_guard_released);
	seq_printf(m, "    boundary_repollution_checked: %lu\n",
		   mz->boundary_repollution_checked);
	seq_printf(m, "    boundary_repollution_seen_before_shrink: %lu\n",
		   mz->boundary_repollution_seen_before_shrink);
	seq_printf(m, "    boundary_repollution_caused_shrink_refusal: %lu\n",
		   mz->boundary_repollution_caused_shrink_refusal);
	seq_printf(m, "    boundary_no_repollution_before_shrink: %lu\n",
		   mz->boundary_no_repollution_before_shrink);
	seq_printf(m, "    boundary_reclassify_immediate_after_migration: %lu\n",
		   mz->boundary_reclassify_immediate_after_migration);
	seq_printf(m, "    boundary_reclassify_safe_for_shrink: %lu\n",
		   mz->boundary_reclassify_safe_for_shrink);
	seq_printf(m, "    boundary_reclassify_not_safe_for_shrink: %lu\n",
		   mz->boundary_reclassify_not_safe_for_shrink);
	seq_printf(m, "    shrink_refused_expected_total: %lu\n",
		   mz->shrink_refused_expected_total);
	seq_printf(m, "    shrink_refused_policy_total: %lu\n",
		   mz->shrink_refused_policy_total);
	seq_printf(m, "    shrink_failed_internal_total: %lu\n",
		   mz->shrink_failed_internal_total);
	seq_printf(m, "    migration_refused_expected_total: %lu\n",
		   mz->migration_refused_expected_total);
	seq_printf(m, "    migration_failed_internal_total: %lu\n",
		   mz->migration_failed_internal_total);
	seq_printf(m, "    migrate_shrink_expected_refusal_before_migration: %lu\n",
		   mz->migrate_shrink_expected_refusal_before_migration);
	seq_printf(m, "    migrate_shrink_internal_failure: %lu\n",
		   mz->migrate_shrink_internal_failure);
	seq_printf(m, "    legacy_window_shrink_failed_ignored_for_pass: %lu\n",
		   mz->legacy_window_shrink_failed_ignored_for_pass);
	seq_printf(m, "    legacy_counter_semantics_documented: %lu\n",
		   mz->legacy_counter_semantics_documented);
	seq_printf(m, "    guarded_migrate_shrink_cycle_attempted: %lu\n",
		   mz->guarded_migrate_shrink_cycle_attempted);
	seq_printf(m, "    guarded_migrate_shrink_cycle_success: %lu\n",
		   mz->guarded_migrate_shrink_cycle_success);
	seq_printf(m, "    guarded_migrate_shrink_cycle_failed: %lu\n",
		   mz->guarded_migrate_shrink_cycle_failed);
	seq_printf(m, "    guarded_migrate_shrink_distinct_source_pbs: %lu\n",
		   mz->guarded_migrate_shrink_distinct_source_pbs);
	seq_printf(m, "    guarded_migrate_shrink_source_pb_last: %u\n",
		   mz->guarded_migrate_shrink_source_pb_last);
	seq_printf(m, "    guarded_migrate_shrink_old_right_last: %u\n",
		   mz->guarded_migrate_shrink_old_right_last);
	seq_printf(m, "    guarded_migrate_shrink_new_right_last: %u\n",
		   mz->guarded_migrate_shrink_new_right_last);
	seq_printf(m, "    guarded_migrate_shrink_pages_attempted_total: %lu\n",
		   mz->guarded_migrate_shrink_pages_attempted_total);
	seq_printf(m, "    guarded_migrate_shrink_pages_succeeded_total: %lu\n",
		   mz->guarded_migrate_shrink_pages_succeeded_total);
	seq_printf(m, "    guarded_migrate_shrink_pages_failed_total: %lu\n",
		   mz->guarded_migrate_shrink_pages_failed_total);
	seq_printf(m, "    guarded_migrate_shrink_left_isolated_pages: %lu\n",
		   mz->guarded_migrate_shrink_left_isolated_pages);
	seq_printf(m, "    guarded_migrate_shrink_removed_block_no_coverage: %lu\n",
		   mz->guarded_migrate_shrink_removed_block_no_coverage);
	seq_printf(m, "    guarded_migrate_shrink_removed_block_no_metadata: %lu\n",
		   mz->guarded_migrate_shrink_removed_block_no_metadata);
	seq_printf(m, "    guarded_migrate_shrink_removed_block_no_live_movable: %lu\n",
		   mz->guarded_migrate_shrink_removed_block_no_live_movable);
	seq_printf(m, "    guarded_migrate_shrink_check_passed: %lu\n",
		   mz->guarded_migrate_shrink_check_passed);
	seq_printf(m, "    guarded_migrate_shrink_stale_after: %lu\n",
		   mz->guarded_migrate_shrink_stale_after);
	seq_printf(m, "    refusal_branch_live_movable_shrink_tested: %lu\n",
		   mz->refusal_branch_live_movable_shrink_tested);
	seq_printf(m, "    refusal_branch_metadata_shrink_tested: %lu\n",
		   mz->refusal_branch_metadata_shrink_tested);
	seq_printf(m, "    refusal_branch_consumed_supply_shrink_tested: %lu\n",
		   mz->refusal_branch_consumed_supply_shrink_tested);
	seq_printf(m, "    refusal_branch_unknown_tested: %lu\n",
		   mz->refusal_branch_unknown_tested);
	seq_printf(m, "    refusal_branch_immovable_tested: %lu\n",
		   mz->refusal_branch_immovable_tested);
	seq_printf(m, "    refusal_branch_unsupported_migration_tested: %lu\n",
		   mz->refusal_branch_unsupported_migration_tested);
	seq_printf(m, "    migration_refused_unknown: %lu\n",
		   mz->migration_refused_unknown);
	seq_printf(m, "    migration_refused_immovable: %lu\n",
		   mz->migration_refused_immovable);
	seq_printf(m, "    migration_refused_metadata: %lu\n",
		   mz->migration_refused_metadata);
	seq_printf(m, "    migration_refused_consumed_supply: %lu\n",
		   mz->migration_refused_consumed_supply);
	seq_printf(m, "    migration_refused_pinned: %lu\n",
		   mz->migration_refused_pinned);
	seq_printf(m, "    migration_refused_non_lru: %lu\n",
		   mz->migration_refused_non_lru);
	seq_printf(m, "    migration_refused_large_folio: %lu\n",
		   mz->migration_refused_large_folio);
	seq_printf(m, "    migration_refused_dirty_writeback: %lu\n",
		   mz->migration_refused_dirty_writeback);
	seq_printf(m, "    migration_refused_unsupported_folio: %lu\n",
		   mz->migration_refused_unsupported_folio);
	seq_printf(m, "    migration_unsupported_left_isolated_pages: %lu\n",
		   mz->migration_unsupported_left_isolated_pages);
	seq_puts(m, "  boundary_worker_73n:\n");
	seq_printf(m, "    boundary_state_reset_after_success: %lu\n",
		   mz->boundary_state_reset_after_success);
	seq_printf(m, "    boundary_state_reset_after_abort: %lu\n",
		   mz->boundary_state_reset_after_abort);
	seq_printf(m, "    boundary_state_reset_failed: %lu\n",
		   mz->boundary_state_reset_failed);
	seq_printf(m, "    boundary_worker_queue_attempted: %lu\n",
		   mz->boundary_worker_queue_attempted);
	seq_printf(m, "    boundary_worker_queue_success: %lu\n",
		   mz->boundary_worker_queue_success);
	seq_printf(m, "    boundary_worker_queue_rejected_busy: %lu\n",
		   mz->boundary_worker_queue_rejected_busy);
	seq_printf(m, "    boundary_worker_queue_rejected_invalid_window: %lu\n",
		   mz->boundary_worker_queue_rejected_invalid_window);
	seq_printf(m, "    boundary_worker_started: %lu\n",
		   mz->boundary_worker_started);
	seq_printf(m, "    boundary_worker_completed: %lu\n",
		   mz->boundary_worker_completed);
	seq_printf(m, "    boundary_worker_expected_aborted: %lu\n",
		   mz->boundary_worker_expected_aborted);
	seq_printf(m, "    boundary_worker_failed_internal: %lu\n",
		   mz->boundary_worker_failed_internal);
	seq_printf(m, "    boundary_worker_active: %lu\n",
		   mz->boundary_worker_active);
	seq_printf(m, "    boundary_worker_active_after_return: %lu\n",
		   mz->boundary_worker_active_after_return);
	seq_printf(m, "    boundary_worker_run_id: %llu\n",
		   (unsigned long long)mz->boundary_worker_run_id);
	seq_printf(m, "    boundary_worker_window_generation_seen: %lu\n",
		   mz->boundary_worker_window_generation_seen);
	seq_printf(m, "    boundary_worker_window_generation_changed_aborted: %lu\n",
		   mz->boundary_worker_window_generation_changed_aborted);
	seq_printf(m, "    boundary_worker_source_pb: %u\n",
		   mz->boundary_worker_source_pb);
	seq_printf(m, "    boundary_worker_expected_source_pb: %u\n",
		   mz->boundary_worker_expected_source_pb);
	seq_printf(m, "    boundary_worker_old_left: %u\n",
		   mz->boundary_worker_old_left);
	seq_printf(m, "    boundary_worker_old_right: %u\n",
		   mz->boundary_worker_old_right);
	seq_printf(m, "    boundary_worker_new_left: %u\n",
		   mz->boundary_worker_new_left);
	seq_printf(m, "    boundary_worker_new_right: %u\n",
		   mz->boundary_worker_new_right);
	seq_printf(m, "    boundary_worker_source_is_current_right: %lu\n",
		   mz->boundary_worker_source_is_current_right);
	seq_printf(m, "    boundary_worker_source_not_current_right_rejected: %lu\n",
		   mz->boundary_worker_source_not_current_right_rejected);
	seq_printf(m, "    boundary_worker_wrong_boundary_shrink_rejected: %lu\n",
		   mz->boundary_worker_wrong_boundary_shrink_rejected);
	seq_printf(m, "    boundary_worker_left_isolated_after_return: %lu\n",
		   mz->boundary_worker_left_isolated_after_return);
	seq_printf(m, "    boundary_worker_stale_state_after_return: %lu\n",
		   mz->boundary_worker_stale_state_after_return);
	seq_printf(m, "    boundary_eventlog_enabled: %u\n",
		   mz->boundary_eventlog_enabled ? 1 : 0);
	seq_printf(m, "    boundary_eventlog_capacity: %lu\n",
		   mz->boundary_eventlog_capacity);
	seq_printf(m, "    boundary_eventlog_high_watermark: %lu\n",
		   mz->boundary_eventlog_high_watermark);
	seq_printf(m, "    boundary_eventlog_events_written: %lu\n",
		   mz->boundary_eventlog_events_written);
	seq_printf(m, "    boundary_eventlog_events_dropped: %lu\n",
		   mz->boundary_eventlog_events_dropped);
	seq_printf(m, "    boundary_eventlog_overflow_seen: %lu\n",
		   mz->boundary_eventlog_overflow_seen);
	seq_printf(m, "    boundary_eventlog_drain_attempted: %lu\n",
		   mz->boundary_eventlog_drain_attempted);
	seq_printf(m, "    boundary_eventlog_drain_success: %lu\n",
		   mz->boundary_eventlog_drain_success);
	seq_printf(m, "    boundary_eventlog_snapshot_attempted: %lu\n",
		   mz->boundary_eventlog_snapshot_attempted);
	seq_printf(m, "    boundary_eventlog_snapshot_success: %lu\n",
		   mz->boundary_eventlog_snapshot_success);
	seq_printf(m, "    boundary_eventlog_epoch: %llu\n",
		   mz->boundary_eventlog_epoch);
	seq_printf(m, "    boundary_eventlog_epoch_reset_attempted: %lu\n",
		   mz->boundary_eventlog_epoch_reset_attempted);
	seq_printf(m, "    boundary_eventlog_epoch_reset_success: %lu\n",
		   mz->boundary_eventlog_epoch_reset_success);
	seq_printf(m, "    boundary_eventlog_epoch_reset_preserved_failures: %lu\n",
		   mz->boundary_eventlog_epoch_reset_preserved_failures);
	seq_printf(m, "    boundary_eventlog_bad_run_id: %lu\n",
		   mz->boundary_eventlog_bad_run_id);
	seq_printf(m, "    boundary_eventlog_bad_sequence: %lu\n",
		   mz->boundary_eventlog_bad_sequence);
	seq_printf(m, "    boundary_eventlog_schema_version: %lu\n",
		   mz->boundary_eventlog_schema_version);
	seq_printf(m, "    boundary_eventlog_missing_required_event: %lu\n",
		   mz->boundary_eventlog_missing_required_event);
	seq_printf(m, "    boundary_eventlog_summary_mismatch: %lu\n",
		   mz->boundary_eventlog_summary_mismatch);
	seq_printf(m, "    boundary_eventlog_per_cycle_complete: %lu\n",
		   mz->boundary_eventlog_per_cycle_complete);
	seq_printf(m, "    boundary_eventlog_stress_gate_no_drops: %lu\n",
		   mz->boundary_eventlog_stress_gate_no_drops);
	seq_printf(m, "    boundary_eventlog_drops_under_stress: %lu\n",
		   mz->boundary_eventlog_drops_under_stress);
	seq_printf(m, "    boundary_eventlog_drains_under_stress: %lu\n",
		   mz->boundary_eventlog_drains_under_stress);
	seq_printf(m, "    boundary_eventlog_retry_events_seen: %lu\n",
		   mz->boundary_eventlog_retry_events_seen);
	seq_printf(m, "    boundary_eventlog_guard_events_seen: %lu\n",
		   mz->boundary_eventlog_guard_events_seen);
	seq_printf(m, "    boundary_eventlog_accepted_dest_events_seen: %lu\n",
		   mz->boundary_eventlog_accepted_dest_events_seen);
	seq_printf(m, "    boundary_eventlog_last_run_complete_seen: %lu\n",
		   mz->boundary_eventlog_last_run_complete_seen);
	seq_printf(m, "    boundary_eventlog_per_cycle_summary_available: %lu\n",
		   mz->boundary_eventlog_per_cycle_summary_available);
	seq_printf(m, "    worker_abort_inject_after_classify: %lu\n",
		   mz->worker_abort_inject_after_classify);
	seq_printf(m, "    worker_abort_inject_after_isolate: %lu\n",
		   mz->worker_abort_inject_after_isolate);
	seq_printf(m, "    worker_abort_inject_after_migration: %lu\n",
		   mz->worker_abort_inject_after_migration);
	seq_printf(m, "    worker_abort_inject_after_reclassify: %lu\n",
		   mz->worker_abort_inject_after_reclassify);
	seq_printf(m, "    worker_abort_expected_total: %lu\n",
		   mz->worker_abort_expected_total);
	seq_printf(m, "    worker_abort_internal_failure_total: %lu\n",
		   mz->worker_abort_internal_failure_total);
	seq_printf(m, "    worker_retry_attempted: %lu\n",
		   mz->worker_retry_attempted);
	seq_printf(m, "    worker_retry_success: %lu\n",
		   mz->worker_retry_success);
	seq_printf(m, "    worker_retry_expected_refusal: %lu\n",
		   mz->worker_retry_expected_refusal);
	seq_printf(m, "    worker_retry_failed_internal: %lu\n",
		   mz->worker_retry_failed_internal);
	seq_printf(m, "    worker_duplicate_queue_attempted: %lu\n",
		   mz->worker_duplicate_queue_attempted);
	seq_printf(m, "    worker_duplicate_queue_rejected: %lu\n",
		   mz->worker_duplicate_queue_rejected);
	seq_printf(m, "    worker_replay_completed_run_attempted: %lu\n",
		   mz->worker_replay_completed_run_attempted);
	seq_printf(m, "    worker_replay_completed_run_rejected: %lu\n",
		   mz->worker_replay_completed_run_rejected);
	seq_printf(m, "    worker_idempotence_check_passed: %lu\n",
		   mz->worker_idempotence_check_passed);
	seq_printf(m, "    worker_double_migration_prevented: %lu\n",
		   mz->worker_double_migration_prevented);
	seq_printf(m, "    worker_double_shrink_prevented: %lu\n",
		   mz->worker_double_shrink_prevented);
	seq_printf(m, "    worker_wrong_boundary_retry_rejected: %lu\n",
		   mz->worker_wrong_boundary_retry_rejected);
	seq_printf(m, "    worker_abort_left_isolated_pages: %lu\n",
		   mz->worker_abort_left_isolated_pages);
	seq_printf(m, "    worker_abort_stale_active_after_return: %lu\n",
		   mz->worker_abort_stale_active_after_return);
	seq_printf(m, "    worker_concurrent_stress_started: %lu\n",
		   mz->worker_concurrent_stress_started);
	seq_printf(m, "    worker_concurrent_stress_rc: %ld\n",
		   mz->worker_concurrent_stress_rc);
	seq_printf(m, "    worker_cycles_attempted_under_stress: %lu\n",
		   mz->worker_cycles_attempted_under_stress);
	seq_printf(m, "    worker_cycles_success_under_stress: %lu\n",
		   mz->worker_cycles_success_under_stress);
	seq_printf(m, "    worker_cycles_expected_refusal_under_stress: %lu\n",
		   mz->worker_cycles_expected_refusal_under_stress);
	seq_printf(m, "    worker_cycles_internal_failure_under_stress: %lu\n",
		   mz->worker_cycles_internal_failure_under_stress);
	seq_printf(m, "    worker_generation_changed_under_stress: %lu\n",
		   mz->worker_generation_changed_under_stress);
	seq_printf(m, "    worker_repollution_seen_under_stress: %lu\n",
		   mz->worker_repollution_seen_under_stress);
	seq_printf(m, "    worker_repollution_refused_under_stress: %lu\n",
		   mz->worker_repollution_refused_under_stress);
	seq_printf(m, "    worker_repollution_retried_under_stress: %lu\n",
		   mz->worker_repollution_retried_under_stress);
	seq_printf(m, "    worker_repollution_retry_success_under_stress: %lu\n",
		   mz->worker_repollution_retry_success_under_stress);
	seq_printf(m, "    worker_wrong_boundary_shrink_under_stress: %lu\n",
		   mz->worker_wrong_boundary_shrink_under_stress);
	seq_printf(m, "    worker_left_isolated_under_stress: %lu\n",
		   mz->worker_left_isolated_under_stress);
	seq_printf(m, "    worker_guard_acquired_under_stress: %lu\n",
		   mz->worker_guard_acquired_under_stress);
	seq_printf(m, "    worker_guard_released_under_stress: %lu\n",
		   mz->worker_guard_released_under_stress);
	seq_printf(m, "    worker_check_passed_under_stress: %lu\n",
		   mz->worker_check_passed_under_stress);
	seq_printf(m, "    worker_stale_check_passed_under_stress: %lu\n",
		   mz->worker_stale_check_passed_under_stress);
	seq_printf(m, "    worker_migrate_shrink_cycle_attempted: %lu\n",
		   mz->worker_migrate_shrink_cycle_attempted);
	seq_printf(m, "    worker_migrate_shrink_cycle_success: %lu\n",
		   mz->worker_migrate_shrink_cycle_success);
	seq_printf(m, "    worker_migrate_shrink_cycle_expected_refusal: %lu\n",
		   mz->worker_migrate_shrink_cycle_expected_refusal);
	seq_printf(m, "    worker_migrate_shrink_cycle_failed_internal: %lu\n",
		   mz->worker_migrate_shrink_cycle_failed_internal);
	seq_printf(m, "    worker_migrate_shrink_distinct_source_pbs: %lu\n",
		   mz->worker_migrate_shrink_distinct_source_pbs);
	seq_printf(m, "    worker_migrate_shrink_pages_attempted_total: %lu\n",
		   mz->worker_migrate_shrink_pages_attempted_total);
	seq_printf(m, "    worker_migrate_shrink_pages_succeeded_total: %lu\n",
		   mz->worker_migrate_shrink_pages_succeeded_total);
	seq_printf(m, "    worker_migrate_shrink_pages_failed_total: %lu\n",
		   mz->worker_migrate_shrink_pages_failed_total);
	seq_printf(m, "    worker_migrate_shrink_left_isolated_pages: %lu\n",
		   mz->worker_migrate_shrink_left_isolated_pages);
	seq_printf(m, "    worker_migrate_shrink_removed_block_no_coverage: %lu\n",
		   mz->worker_migrate_shrink_removed_block_no_coverage);
	seq_printf(m, "    worker_migrate_shrink_removed_block_no_metadata: %lu\n",
		   mz->worker_migrate_shrink_removed_block_no_metadata);
	seq_printf(m, "    worker_migrate_shrink_removed_block_no_live_movable: %lu\n",
		   mz->worker_migrate_shrink_removed_block_no_live_movable);
	seq_printf(m, "    worker_migrate_shrink_dest_all_outside_window: %lu\n",
		   mz->worker_migrate_shrink_dest_all_outside_window);
	seq_printf(m, "    worker_migrate_shrink_dest_any_inside_window: %lu\n",
		   mz->worker_migrate_shrink_dest_any_inside_window);
	seq_printf(m, "    worker_migrate_shrink_dest_any_source_pb: %lu\n",
		   mz->worker_migrate_shrink_dest_any_source_pb);
	seq_printf(m, "    worker_migrate_shrink_dest_any_madoki_metadata: %lu\n",
		   mz->worker_migrate_shrink_dest_any_madoki_metadata);
	seq_printf(m, "    worker_migrate_shrink_dest_any_selected_metadata: %lu\n",
		   mz->worker_migrate_shrink_dest_any_selected_metadata);
	seq_printf(m, "    worker_migrate_shrink_dest_any_consumed_supply: %lu\n",
		   mz->worker_migrate_shrink_dest_any_consumed_supply);
	seq_printf(m, "    worker_migrate_shrink_stale_after: %lu\n",
		   mz->worker_migrate_shrink_stale_after);
	seq_printf(m, "    worker_migrate_shrink_eventlog_complete: %lu\n",
		   mz->worker_migrate_shrink_eventlog_complete);
	seq_printf(m, "    worker_migrate_shrink_destlog_complete: %lu\n",
		   mz->worker_migrate_shrink_destlog_complete);
	seq_printf(m, "    worker_destlog_accepted_only_enabled: %lu\n",
		   mz->worker_destlog_accepted_only_enabled);
	seq_printf(m, "    worker_destlog_cycles_recorded: %lu\n",
		   mz->worker_destlog_cycles_recorded);
	seq_printf(m, "    worker_destlog_accepted_fields_valid: %lu\n",
		   mz->worker_destlog_accepted_fields_valid);
	seq_printf(m, "    worker_destlog_candidate_fields_separate: %lu\n",
		   mz->worker_destlog_candidate_fields_separate);
	seq_printf(m, "    worker_destlog_eventlog_matches_summary: %lu\n",
		   mz->worker_destlog_eventlog_matches_summary);
	seq_printf(m, "    worker_destlog_ambiguous_range_seen: %lu\n",
		   mz->worker_destlog_ambiguous_range_seen);
	seq_printf(m, "    worker_destlog_bad_accepted_inside_window: %lu\n",
		   mz->worker_destlog_bad_accepted_inside_window);
	seq_printf(m, "    worker_destlog_bad_accepted_source_pb: %lu\n",
		   mz->worker_destlog_bad_accepted_source_pb);
	seq_printf(m, "    worker_destlog_bad_accepted_metadata: %lu\n",
		   mz->worker_destlog_bad_accepted_metadata);
	seq_printf(m, "    worker_destlog_bad_accepted_selected_metadata: %lu\n",
		   mz->worker_destlog_bad_accepted_selected_metadata);
	seq_printf(m, "    worker_destlog_bad_accepted_consumed_supply: %lu\n",
		   mz->worker_destlog_bad_accepted_consumed_supply);
	seq_printf(m, "    migration_direction_recorded: %lu\n",
		   mz->migration_direction_recorded);
	seq_printf(m, "    migration_direction_source_is_current_right: %lu\n",
		   mz->migration_direction_source_is_current_right);
	seq_printf(m, "    migration_direction_dest_outside_old_window: %lu\n",
		   mz->migration_direction_dest_outside_old_window);
	seq_printf(m, "    migration_direction_dest_left_of_window: %lu\n",
		   mz->migration_direction_dest_left_of_window);
	seq_printf(m, "    migration_direction_dest_right_of_window: %lu\n",
		   mz->migration_direction_dest_right_of_window);
	seq_printf(m, "    migration_direction_dest_mixed: %lu\n",
		   mz->migration_direction_dest_mixed);
	seq_printf(m, "    migration_direction_dest_unknown: %lu\n",
		   mz->migration_direction_dest_unknown);
	seq_printf(m, "    migration_direction_bad_source: %lu\n",
		   mz->migration_direction_bad_source);
	seq_printf(m, "    migration_direction_bad_dest_inside_window: %lu\n",
		   mz->migration_direction_bad_dest_inside_window);
	seq_printf(m, "    migration_direction_bad_dest_source: %lu\n",
		   mz->migration_direction_bad_dest_source);
	seq_printf(m, "    migration_direction_bad_dest_metadata: %lu\n",
		   mz->migration_direction_bad_dest_metadata);
	seq_printf(m, "    shrink_matrix_tested_total: %lu\n",
		   mz->shrink_matrix_tested_total);
	seq_printf(m, "    shrink_matrix_empty_success: %lu\n",
		   mz->shrink_matrix_empty_success);
	seq_printf(m, "    shrink_matrix_released_success: %lu\n",
		   mz->shrink_matrix_released_success);
	seq_printf(m, "    shrink_matrix_live_movable_refused: %lu\n",
		   mz->shrink_matrix_live_movable_refused);
	seq_printf(m, "    shrink_matrix_migrated_success: %lu\n",
		   mz->shrink_matrix_migrated_success);
	seq_printf(m, "    shrink_matrix_metadata_refused: %lu\n",
		   mz->shrink_matrix_metadata_refused);
	seq_printf(m, "    shrink_matrix_consumed_supply_refused: %lu\n",
		   mz->shrink_matrix_consumed_supply_refused);
	seq_printf(m, "    shrink_matrix_unknown_refused: %lu\n",
		   mz->shrink_matrix_unknown_refused);
	seq_printf(m, "    shrink_matrix_immovable_refused: %lu\n",
		   mz->shrink_matrix_immovable_refused);
	seq_printf(m, "    shrink_matrix_stale_generation_refused: %lu\n",
		   mz->shrink_matrix_stale_generation_refused);
	seq_printf(m, "    shrink_matrix_repolluted_refused_or_retried: %lu\n",
		   mz->shrink_matrix_repolluted_refused_or_retried);
	seq_printf(m, "    shrink_matrix_wrong_success: %lu\n",
		   mz->shrink_matrix_wrong_success);
	seq_printf(m, "    shrink_matrix_wrong_refusal_missing: %lu\n",
		   mz->shrink_matrix_wrong_refusal_missing);
	seq_printf(m, "    shrink_matrix_removed_no_coverage: %lu\n",
		   mz->shrink_matrix_removed_no_coverage);
	seq_printf(m, "    shrink_matrix_removed_no_metadata: %lu\n",
		   mz->shrink_matrix_removed_no_metadata);
	seq_printf(m, "    shrink_matrix_removed_no_live_movable: %lu\n",
		   mz->shrink_matrix_removed_no_live_movable);
	seq_printf(m, "    shrink_matrix_stale_after: %lu\n",
		   mz->shrink_matrix_stale_after);
	seq_printf(m, "    shrink_matrix_check_passed: %lu\n",
		   mz->shrink_matrix_check_passed);
	seq_printf(m, "    worker_boundary_guard_attempted: %lu\n",
		   mz->worker_boundary_guard_attempted);
	seq_printf(m, "    worker_boundary_guard_acquired: %lu\n",
		   mz->worker_boundary_guard_acquired);
	seq_printf(m, "    worker_boundary_guard_released: %lu\n",
		   mz->worker_boundary_guard_released);
	seq_printf(m, "    worker_boundary_guard_release_failed: %lu\n",
		   mz->worker_boundary_guard_release_failed);
	seq_printf(m, "    worker_boundary_guard_blocked_helper_reuse: %lu\n",
		   mz->worker_boundary_guard_blocked_helper_reuse);
	seq_printf(m, "    worker_boundary_guard_repollution_seen: %lu\n",
		   mz->worker_boundary_guard_repollution_seen);
	seq_printf(m, "    worker_boundary_guard_repollution_refused: %lu\n",
		   mz->worker_boundary_guard_repollution_refused);
	seq_printf(m, "    worker_retry_backoff_enabled: %lu\n",
		   mz->worker_retry_backoff_enabled);
	seq_printf(m, "    worker_retry_backoff_attempted: %lu\n",
		   mz->worker_retry_backoff_attempted);
	seq_printf(m, "    worker_retry_backoff_success: %lu\n",
		   mz->worker_retry_backoff_success);
	seq_printf(m, "    worker_retry_backoff_budget_exhausted: %lu\n",
		   mz->worker_retry_backoff_budget_exhausted);
	seq_printf(m, "    worker_retry_backoff_wrong_boundary_refused: %lu\n",
		   mz->worker_retry_backoff_wrong_boundary_refused);
	seq_printf(m, "    worker_retry_backoff_double_migrate_prevented: %lu\n",
		   mz->worker_retry_backoff_double_migrate_prevented);
	seq_printf(m, "    worker_retry_backoff_double_shrink_prevented: %lu\n",
		   mz->worker_retry_backoff_double_shrink_prevented);
	seq_printf(m, "    worker_repollution_retry_attempted: %lu\n",
		   mz->worker_repollution_retry_attempted);
	seq_printf(m, "    worker_repollution_retry_success: %lu\n",
		   mz->worker_repollution_retry_success);
	seq_printf(m, "    worker_repollution_expected_refusal: %lu\n",
		   mz->worker_repollution_expected_refusal);
	seq_printf(m, "    worker_repollution_internal_failure: %lu\n",
		   mz->worker_repollution_internal_failure);
	seq_printf(m, "    worker_repollution_expected_refusal_total: %lu\n",
		   mz->worker_repollution_expected_refusal_total);
	seq_printf(m, "    worker_retry_budget_expected_refusal_total: %lu\n",
		   mz->worker_retry_budget_expected_refusal_total);
	seq_printf(m, "    worker_refused_expected_total: %lu\n",
		   mz->worker_refused_expected_total);
	seq_printf(m, "    worker_failed_internal_total: %lu\n",
		   mz->worker_failed_internal_total);
	seq_printf(m, "    worker_expected_refusal_before_migration: %lu\n",
		   mz->worker_expected_refusal_before_migration);
	seq_printf(m, "    worker_internal_failure_total: %lu\n",
		   mz->worker_internal_failure_total);
	seq_printf(m, "    refusal_branch_duplicate_worker_queue_tested: %lu\n",
		   mz->refusal_branch_duplicate_worker_queue_tested);
	seq_printf(m, "    refusal_branch_replay_completed_run_tested: %lu\n",
		   mz->refusal_branch_replay_completed_run_tested);
	seq_printf(m, "    refusal_branch_wrong_boundary_tested: %lu\n",
		   mz->refusal_branch_wrong_boundary_tested);
	seq_printf(m, "    refusal_branch_abort_injection_tested: %lu\n",
		   mz->refusal_branch_abort_injection_tested);
	seq_printf(m, "    refusal_branch_stale_generation_tested: %lu\n",
		   mz->refusal_branch_stale_generation_tested);
	seq_printf(m, "    refusal_branch_repollution_tested: %lu\n",
		   mz->refusal_branch_repollution_tested);
	seq_puts(m, "  policy_candidate_bridge:\n");
	seq_printf(m, "    policy_candidate_discovery_attempted: %lu\n",
		   mz->policy_candidate_discovery_attempted);
	seq_printf(m, "    policy_candidate_discovery_success: %lu\n",
		   mz->policy_candidate_discovery_success);
	seq_printf(m, "    policy_candidate_records_emitted: %lu\n",
		   mz->policy_candidate_records_emitted);
	seq_printf(m, "    policy_candidate_from_current_window: %lu\n",
		   mz->policy_candidate_from_current_window);
	seq_printf(m, "    policy_candidate_from_planning_boundary: %lu\n",
		   mz->policy_candidate_from_planning_boundary);
	seq_printf(m, "    policy_candidate_source_is_current_right: %lu\n",
		   mz->policy_candidate_source_is_current_right);
	seq_printf(m, "    policy_candidate_stale_before_execution: %lu\n",
		   mz->policy_candidate_stale_before_execution);
	seq_printf(m, "    policy_candidate_stale_refused_expected: %lu\n",
		   mz->policy_candidate_stale_refused_expected);
	seq_printf(m, "    policy_candidate_wrong_boundary_rejected: %lu\n",
		   mz->policy_candidate_wrong_boundary_rejected);
	seq_printf(m, "    policy_candidate_queue_success: %lu\n",
		   mz->policy_candidate_queue_success);
	seq_printf(m, "    policy_candidate_queue_rejected: %lu\n",
		   mz->policy_candidate_queue_rejected);
	seq_printf(m, "    policy_candidate_action_shrink_now: %lu\n",
		   mz->policy_candidate_action_shrink_now);
	seq_printf(m, "    policy_candidate_action_migrate_then_shrink: %lu\n",
		   mz->policy_candidate_action_migrate_then_shrink);
	seq_printf(m, "    policy_candidate_action_refuse_metadata: %lu\n",
		   mz->policy_candidate_action_refuse_metadata);
	seq_printf(m, "    policy_candidate_action_refuse_consumed_supply: %lu\n",
		   mz->policy_candidate_action_refuse_consumed_supply);
	seq_printf(m, "    policy_candidate_action_refuse_unknown: %lu\n",
		   mz->policy_candidate_action_refuse_unknown);
	seq_printf(m, "    policy_candidate_action_refuse_immovable: %lu\n",
		   mz->policy_candidate_action_refuse_immovable);
	seq_printf(m, "    policy_candidate_action_refuse_live_movable: %lu\n",
		   mz->policy_candidate_action_refuse_live_movable);
	seq_printf(m, "    policy_candidate_action_refuse_uncertain: %lu\n",
		   mz->policy_candidate_action_refuse_uncertain);
	seq_printf(m, "    policy_candidate_no_candidate: %lu\n",
		   mz->policy_candidate_no_candidate);
	seq_printf(m, "    policy_score_computed: %lu\n",
		   mz->policy_score_computed);
	seq_printf(m, "    policy_score_safety_override_rejected: %lu\n",
		   mz->policy_score_safety_override_rejected);
	seq_printf(m, "    policy_score_prefers_current_right: %lu\n",
		   mz->policy_score_prefers_current_right);
	seq_printf(m, "    policy_score_prefers_movable_only: %lu\n",
		   mz->policy_score_prefers_movable_only);
	seq_printf(m, "    policy_score_prefers_free_boundary: %lu\n",
		   mz->policy_score_prefers_free_boundary);
	seq_printf(m, "    policy_score_rejects_metadata: %lu\n",
		   mz->policy_score_rejects_metadata);
	seq_printf(m, "    policy_score_rejects_consumed_supply: %lu\n",
		   mz->policy_score_rejects_consumed_supply);
	seq_printf(m, "    policy_score_rejects_unknown: %lu\n",
		   mz->policy_score_rejects_unknown);
	seq_printf(m, "    policy_score_rejects_immovable: %lu\n",
		   mz->policy_score_rejects_immovable);
	seq_printf(m, "    policy_score_rejects_wrong_boundary: %lu\n",
		   mz->policy_score_rejects_wrong_boundary);
	seq_printf(m, "    policy_score_no_safe_destination: %lu\n",
		   mz->policy_score_no_safe_destination);
	seq_printf(m, "    policy_score_selected_candidate: %lu\n",
		   mz->policy_score_selected_candidate);
	seq_printf(m, "    policy_movable_page_seen: %lu\n",
		   mz->policy_movable_page_seen);
	seq_printf(m, "    policy_movable_page_excluded_from_immovable_window: %lu\n",
		   mz->policy_movable_page_excluded_from_immovable_window);
	seq_printf(m, "    policy_movable_only_boundary_seen: %lu\n",
		   mz->policy_movable_only_boundary_seen);
	seq_printf(m, "    policy_movable_only_boundary_excluded: %lu\n",
		   mz->policy_movable_only_boundary_excluded);
	seq_printf(m, "    policy_live_movable_direct_shrink_refused: %lu\n",
		   mz->policy_live_movable_direct_shrink_refused);
	seq_printf(m, "    policy_live_movable_pending_migration: %lu\n",
		   mz->policy_live_movable_pending_migration);
	seq_printf(m, "    policy_live_movable_migrate_then_shrink_candidate: %lu\n",
		   mz->policy_live_movable_migrate_then_shrink_candidate);
	seq_printf(m, "    policy_migrated_boundary_reclassified_safe: %lu\n",
		   mz->policy_migrated_boundary_reclassified_safe);
	seq_printf(m, "    policy_migrated_boundary_shrink_success: %lu\n",
		   mz->policy_migrated_boundary_shrink_success);
	seq_printf(m, "    policy_live_movable_wrongly_shrunk: %lu\n",
		   mz->policy_live_movable_wrongly_shrunk);
	seq_printf(m, "    boundary_migration_pages_failed_legacy: %lu\n",
		   mz->boundary_migration_pages_failed_legacy);
	seq_printf(m, "    boundary_migration_pages_failed_expected: %lu\n",
		   mz->boundary_migration_pages_failed_expected);
	seq_printf(m, "    boundary_migration_pages_failed_internal: %lu\n",
		   mz->boundary_migration_pages_failed_internal);
	seq_printf(m, "    boundary_migration_pages_failed_retryable: %lu\n",
		   mz->boundary_migration_pages_failed_retryable);
	seq_printf(m, "    boundary_migration_pages_failed_unsupported_source: %lu\n",
		   mz->boundary_migration_pages_failed_unsupported_source);
	seq_printf(m, "    boundary_migration_pages_failed_stale_generation: %lu\n",
		   mz->boundary_migration_pages_failed_stale_generation);
	seq_printf(m, "    boundary_migration_pages_failed_repollution: %lu\n",
		   mz->boundary_migration_pages_failed_repollution);
	seq_printf(m, "    boundary_migration_pages_failed_no_destination: %lu\n",
		   mz->boundary_migration_pages_failed_no_destination);
	seq_printf(m, "    boundary_migration_legacy_failed_counter_documented: %lu\n",
		   mz->boundary_migration_legacy_failed_counter_documented);
	seq_printf(m, "    worker_migration_pages_failed_internal: %lu\n",
		   mz->worker_migration_pages_failed_internal);
	seq_printf(m, "    worker_migration_pages_failed_expected: %lu\n",
		   mz->worker_migration_pages_failed_expected);
	seq_printf(m, "    worker_migration_pages_failed_retryable: %lu\n",
		   mz->worker_migration_pages_failed_retryable);
	seq_printf(m, "    policy_migration_pages_failed_internal: %lu\n",
		   mz->policy_migration_pages_failed_internal);
	seq_printf(m, "    policy_migration_pages_failed_expected: %lu\n",
		   mz->policy_migration_pages_failed_expected);
	seq_printf(m, "    worker_destlog_pages_vs_pbs_split: %lu\n",
		   mz->worker_destlog_pages_vs_pbs_split);
	seq_printf(m, "    worker_destlog_accepted_pages_recorded: %lu\n",
		   mz->worker_destlog_accepted_pages_recorded);
	seq_printf(m, "    worker_destlog_accepted_pbs_recorded: %lu\n",
		   mz->worker_destlog_accepted_pbs_recorded);
	seq_printf(m, "    worker_destlog_accepted_pages_eq_migrated_pages: %lu\n",
		   mz->worker_destlog_accepted_pages_eq_migrated_pages);
	seq_printf(m, "    worker_destlog_accepted_pbs_le_pages: %lu\n",
		   mz->worker_destlog_accepted_pbs_le_pages);
	seq_printf(m, "    worker_destlog_candidate_rejected_separate: %lu\n",
		   mz->worker_destlog_candidate_rejected_separate);
	seq_printf(m, "    worker_destlog_bad_page_pb_semantics: %lu\n",
		   mz->worker_destlog_bad_page_pb_semantics);
	seq_printf(m, "    policy_retry_recovery_attempted: %lu\n",
		   mz->policy_retry_recovery_attempted);
	seq_printf(m, "    policy_retry_recovery_success: %lu\n",
		   mz->policy_retry_recovery_success);
	seq_printf(m, "    policy_retry_recovery_from_repollution: %lu\n",
		   mz->policy_retry_recovery_from_repollution);
	seq_printf(m, "    policy_retry_recovery_from_stale_generation: %lu\n",
		   mz->policy_retry_recovery_from_stale_generation);
	seq_printf(m, "    policy_retry_recovery_rediscovery_attempted: %lu\n",
		   mz->policy_retry_recovery_rediscovery_attempted);
	seq_printf(m, "    policy_retry_recovery_rediscovery_success: %lu\n",
		   mz->policy_retry_recovery_rediscovery_success);
	seq_printf(m, "    policy_retry_recovery_fresh_candidate_seen: %lu\n",
		   mz->policy_retry_recovery_fresh_candidate_seen);
	seq_printf(m, "    policy_retry_recovery_same_boundary_success: %lu\n",
		   mz->policy_retry_recovery_same_boundary_success);
	seq_printf(m, "    policy_retry_recovery_new_boundary_success: %lu\n",
		   mz->policy_retry_recovery_new_boundary_success);
	seq_printf(m, "    policy_retry_recovery_budget_exhausted_expected: %lu\n",
		   mz->policy_retry_recovery_budget_exhausted_expected);
	seq_printf(m, "    policy_retry_recovery_wrong_boundary_rejected: %lu\n",
		   mz->policy_retry_recovery_wrong_boundary_rejected);
	seq_printf(m, "    policy_retry_recovery_internal_failure: %lu\n",
		   mz->policy_retry_recovery_internal_failure);
	seq_printf(m, "    policy_retry_recovery_shrink_success_after_retry: %lu\n",
		   mz->policy_retry_recovery_shrink_success_after_retry);
	seq_printf(m, "    policy_retry_recovery_left_isolated_pages: %lu\n",
		   mz->policy_retry_recovery_left_isolated_pages);
	seq_printf(m, "    refusal_matrix_tested_total: %lu\n",
		   mz->refusal_matrix_tested_total);
	seq_printf(m, "    refusal_matrix_live_movable_shrink_tested: %lu\n",
		   mz->refusal_matrix_live_movable_shrink_tested);
	seq_printf(m, "    refusal_matrix_metadata_shrink_tested: %lu\n",
		   mz->refusal_matrix_metadata_shrink_tested);
	seq_printf(m, "    refusal_matrix_metadata_migration_tested: %lu\n",
		   mz->refusal_matrix_metadata_migration_tested);
	seq_printf(m, "    refusal_matrix_consumed_supply_shrink_tested: %lu\n",
		   mz->refusal_matrix_consumed_supply_shrink_tested);
	seq_printf(m, "    refusal_matrix_unknown_tested: %lu\n",
		   mz->refusal_matrix_unknown_tested);
	seq_printf(m, "    refusal_matrix_immovable_tested: %lu\n",
		   mz->refusal_matrix_immovable_tested);
	seq_printf(m, "    refusal_matrix_duplicate_worker_queue_tested: %lu\n",
		   mz->refusal_matrix_duplicate_worker_queue_tested);
	seq_printf(m, "    refusal_matrix_replay_completed_run_tested: %lu\n",
		   mz->refusal_matrix_replay_completed_run_tested);
	seq_printf(m, "    refusal_matrix_wrong_boundary_tested: %lu\n",
		   mz->refusal_matrix_wrong_boundary_tested);
	seq_printf(m, "    refusal_matrix_stale_generation_tested: %lu\n",
		   mz->refusal_matrix_stale_generation_tested);
	seq_printf(m, "    refusal_matrix_abort_injection_tested: %lu\n",
		   mz->refusal_matrix_abort_injection_tested);
	seq_printf(m, "    refusal_matrix_repollution_tested: %lu\n",
		   mz->refusal_matrix_repollution_tested);
	seq_printf(m, "    refusal_matrix_all_tested_left_isolated_zero: %lu\n",
		   mz->refusal_matrix_all_tested_left_isolated_zero);
	seq_printf(m, "    refusal_matrix_all_tested_check_pass: %lu\n",
		   mz->refusal_matrix_all_tested_check_pass);
	seq_printf(m, "    refusal_matrix_all_tested_stale_pass: %lu\n",
		   mz->refusal_matrix_all_tested_stale_pass);
	seq_printf(m, "    refusal_matrix_all_tested_dmesg_zero: %lu\n",
		   mz->refusal_matrix_all_tested_dmesg_zero);
	seq_printf(m, "    refusal_matrix_internal_failure: %lu\n",
		   mz->refusal_matrix_internal_failure);
	seq_printf(m, "    policy_worker_cycle_attempted: %lu\n",
		   mz->policy_worker_cycle_attempted);
	seq_printf(m, "    policy_worker_cycle_success: %lu\n",
		   mz->policy_worker_cycle_success);
	seq_printf(m, "    policy_worker_cycle_success_from_current_window: %lu\n",
		   mz->policy_worker_cycle_success_from_current_window);
	seq_printf(m, "    policy_worker_cycle_success_from_planning_boundary: %lu\n",
		   mz->policy_worker_cycle_success_from_planning_boundary);
	seq_printf(m, "    policy_worker_cycle_expected_refusal: %lu\n",
		   mz->policy_worker_cycle_expected_refusal);
	seq_printf(m, "    policy_worker_cycle_failed_internal: %lu\n",
		   mz->policy_worker_cycle_failed_internal);
	seq_printf(m, "    policy_worker_distinct_source_pbs: %lu\n",
		   mz->policy_worker_distinct_source_pbs);
	seq_printf(m, "    policy_worker_pages_attempted_total: %lu\n",
		   mz->policy_worker_pages_attempted_total);
	seq_printf(m, "    policy_worker_pages_succeeded_total: %lu\n",
		   mz->policy_worker_pages_succeeded_total);
	seq_printf(m, "    policy_worker_pages_failed_internal_total: %lu\n",
		   mz->policy_worker_pages_failed_internal_total);
	seq_printf(m, "    policy_worker_left_isolated_pages: %lu\n",
		   mz->policy_worker_left_isolated_pages);
	seq_printf(m, "    policy_worker_removed_block_no_coverage: %lu\n",
		   mz->policy_worker_removed_block_no_coverage);
	seq_printf(m, "    policy_worker_removed_block_no_metadata: %lu\n",
		   mz->policy_worker_removed_block_no_metadata);
	seq_printf(m, "    policy_worker_removed_block_no_live_movable: %lu\n",
		   mz->policy_worker_removed_block_no_live_movable);
	seq_printf(m, "    policy_worker_destlog_complete: %lu\n",
		   mz->policy_worker_destlog_complete);
	seq_printf(m, "    policy_worker_eventlog_complete: %lu\n",
		   mz->policy_worker_eventlog_complete);
	seq_printf(m, "    policy_worker_eventlog_incomplete: %lu\n",
		   mz->policy_worker_eventlog_incomplete);
	seq_printf(m, "    policy_worker_eventlog_complete_for_success: %lu\n",
		   mz->policy_worker_eventlog_complete_for_success);
	seq_printf(m, "    policy_worker_eventlog_complete_for_refusal: %lu\n",
		   mz->policy_worker_eventlog_complete_for_refusal);
	seq_printf(m, "    policy_worker_eventlog_missing_cycle_summary: %lu\n",
		   mz->policy_worker_eventlog_missing_cycle_summary);
	seq_printf(m, "    policy_worker_eventlog_missing_candidate_event: %lu\n",
		   mz->policy_worker_eventlog_missing_candidate_event);
	seq_printf(m, "    policy_worker_eventlog_missing_score_event: %lu\n",
		   mz->policy_worker_eventlog_missing_score_event);
	seq_printf(m, "    policy_worker_eventlog_missing_worker_event: %lu\n",
		   mz->policy_worker_eventlog_missing_worker_event);
	seq_printf(m, "    policy_worker_eventlog_missing_shrink_event: %lu\n",
		   mz->policy_worker_eventlog_missing_shrink_event);
	seq_printf(m, "    policy_worker_eventlog_missing_destlog_event: %lu\n",
		   mz->policy_worker_eventlog_missing_destlog_event);
	seq_printf(m, "    policy_worker_eventlog_summary_matches_counters: %lu\n",
		   mz->policy_worker_eventlog_summary_matches_counters);
	seq_printf(m, "    policy_worker_eventlog_summary_mismatch: %lu\n",
		   mz->policy_worker_eventlog_summary_mismatch);
	seq_printf(m, "    policy_worker_wrong_boundary_shrink: %lu\n",
		   mz->policy_worker_wrong_boundary_shrink);
	seq_printf(m, "    policy_worker_repolluted_boundary_shrunk: %lu\n",
		   mz->policy_worker_repolluted_boundary_shrunk);
	seq_printf(m, "    policy_wrong_boundary_shrink: %lu\n",
		   mz->policy_worker_wrong_boundary_shrink);
	seq_printf(m, "    policy_repolluted_boundary_shrunk: %lu\n",
		   mz->policy_worker_repolluted_boundary_shrunk);
	seq_printf(m, "    policy_concurrent_stress_started: %lu\n",
		   mz->policy_concurrent_stress_started);
	seq_printf(m, "    policy_concurrent_stress_rc: %ld\n",
		   mz->policy_concurrent_stress_rc);
	seq_printf(m, "    policy_cycles_attempted_under_stress: %lu\n",
		   mz->policy_cycles_attempted_under_stress);
	seq_printf(m, "    policy_cycles_success_under_stress: %lu\n",
		   mz->policy_cycles_success_under_stress);
	seq_printf(m, "    policy_cycles_expected_refusal_under_stress: %lu\n",
		   mz->policy_cycles_expected_refusal_under_stress);
	seq_printf(m, "    policy_cycles_internal_failure_under_stress: %lu\n",
		   mz->policy_cycles_internal_failure_under_stress);
	seq_printf(m, "    policy_generation_changed_under_stress: %lu\n",
		   mz->policy_generation_changed_under_stress);
	seq_printf(m, "    policy_repollution_seen_under_stress: %lu\n",
		   mz->policy_repollution_seen_under_stress);
	seq_printf(m, "    policy_repollution_refused_under_stress: %lu\n",
		   mz->policy_repollution_refused_under_stress);
	seq_printf(m, "    policy_repollution_retried_under_stress: %lu\n",
		   mz->policy_repollution_retried_under_stress);
	seq_printf(m, "    policy_repollution_retry_success_under_stress: %lu\n",
		   mz->policy_repollution_retry_success_under_stress);
	seq_printf(m, "    policy_wrong_boundary_shrink_under_stress: %lu\n",
		   mz->policy_wrong_boundary_shrink_under_stress);
	seq_printf(m, "    policy_left_isolated_under_stress: %lu\n",
		   mz->policy_left_isolated_under_stress);
	seq_printf(m, "    policy_candidate_rediscovery_under_stress: %lu\n",
		   mz->policy_candidate_rediscovery_under_stress);
	seq_printf(m, "    policy_check_passed_under_stress: %lu\n",
		   mz->policy_check_passed_under_stress);
	seq_printf(m, "    policy_stale_check_passed_under_stress: %lu\n",
		   mz->policy_stale_check_passed_under_stress);
	seq_printf(m, "    policy_eventlog_schema_version: %lu\n",
		   mz->policy_eventlog_schema_version);
	seq_printf(m, "    policy_eventlog_capacity: %lu\n",
		   mz->policy_eventlog_capacity);
	seq_printf(m, "    policy_eventlog_high_watermark: %lu\n",
		   mz->policy_eventlog_high_watermark);
	seq_printf(m, "    policy_eventlog_events_written: %lu\n",
		   mz->policy_eventlog_events_written);
	seq_printf(m, "    policy_eventlog_events_dropped: %lu\n",
		   mz->policy_eventlog_events_dropped);
	seq_printf(m, "    policy_eventlog_overflow_seen: %lu\n",
		   mz->policy_eventlog_overflow_seen);
	seq_printf(m, "    policy_eventlog_drain_attempted: %lu\n",
		   mz->policy_eventlog_drain_attempted);
	seq_printf(m, "    policy_eventlog_drain_success: %lu\n",
		   mz->policy_eventlog_drain_success);
	seq_printf(m, "    policy_eventlog_snapshot_attempted: %lu\n",
		   mz->policy_eventlog_snapshot_attempted);
	seq_printf(m, "    policy_eventlog_snapshot_success: %lu\n",
		   mz->policy_eventlog_snapshot_success);
	seq_printf(m, "    policy_eventlog_epoch: %llu\n",
		   (unsigned long long)mz->policy_eventlog_epoch);
	seq_printf(m, "    policy_eventlog_epoch_reset_attempted: %lu\n",
		   mz->policy_eventlog_epoch_reset_attempted);
	seq_printf(m, "    policy_eventlog_epoch_reset_success: %lu\n",
		   mz->policy_eventlog_epoch_reset_success);
	seq_printf(m, "    policy_eventlog_epoch_reset_preserved_failures: %lu\n",
		   mz->policy_eventlog_epoch_reset_preserved_failures);
	seq_printf(m, "    policy_eventlog_bad_run_id: %lu\n",
		   mz->policy_eventlog_bad_run_id);
	seq_printf(m, "    policy_eventlog_bad_sequence: %lu\n",
		   mz->policy_eventlog_bad_sequence);
	seq_printf(m, "    policy_eventlog_missing_required_event: %lu\n",
		   mz->policy_eventlog_missing_required_event);
	seq_printf(m, "    policy_eventlog_summary_mismatch: %lu\n",
		   mz->policy_eventlog_summary_mismatch);
	seq_printf(m, "    policy_eventlog_per_cycle_complete: %lu\n",
		   mz->policy_eventlog_per_cycle_complete);
	seq_printf(m, "    policy_eventlog_stress_gate_no_drops: %lu\n",
		   mz->policy_eventlog_stress_gate_no_drops);
	seq_printf(m, "    policy_eventlog_drops_under_stress: %lu\n",
		   mz->policy_eventlog_drops_under_stress);
	seq_printf(m, "    policy_eventlog_drains_under_stress: %lu\n",
		   mz->policy_eventlog_drains_under_stress);
	seq_printf(m, "    policy_eventlog_candidate_events_seen: %lu\n",
		   mz->policy_eventlog_candidate_events_seen);
	seq_printf(m, "    policy_eventlog_score_events_seen: %lu\n",
		   mz->policy_eventlog_score_events_seen);
	seq_printf(m, "    policy_eventlog_retry_recovery_events_seen: %lu\n",
		   mz->policy_eventlog_retry_recovery_events_seen);
		seq_printf(m, "    policy_eventlog_dest_page_pb_events_seen: %lu\n",
			   mz->policy_eventlog_dest_page_pb_events_seen);
		seq_puts(m, "  movable_migration_normal_shrink:\n");
		seq_printf(m, "    movable_migration_candidate_scan_attempted: %lu\n",
			   mz->movable_migration_candidate_scan_attempted);
		seq_printf(m, "    movable_migration_candidate_scan_success: %lu\n",
			   mz->movable_migration_candidate_scan_success);
		seq_printf(m, "    movable_migration_candidate_current_right: %lu\n",
			   mz->movable_migration_candidate_current_right);
		seq_printf(m, "    movable_migration_candidate_has_live_movable: %lu\n",
			   mz->movable_migration_candidate_has_live_movable);
		seq_printf(m, "    movable_migration_candidate_pages_scanned: %lu\n",
			   mz->movable_migration_candidate_pages_scanned);
		seq_printf(m, "    movable_migration_candidate_pages_movable: %lu\n",
			   mz->movable_migration_candidate_pages_movable);
		seq_printf(m, "    movable_migration_candidate_pages_rejected_unknown: %lu\n",
			   mz->movable_migration_candidate_pages_rejected_unknown);
		seq_printf(m, "    movable_migration_candidate_pages_rejected_immovable: %lu\n",
			   mz->movable_migration_candidate_pages_rejected_immovable);
		seq_printf(m, "    movable_migration_candidate_pages_rejected_pinned: %lu\n",
			   mz->movable_migration_candidate_pages_rejected_pinned);
		seq_printf(m, "    movable_migration_candidate_pages_rejected_device: %lu\n",
			   mz->movable_migration_candidate_pages_rejected_device);
		seq_printf(m, "    movable_migration_candidate_pages_rejected_slab: %lu\n",
			   mz->movable_migration_candidate_pages_rejected_slab);
		seq_printf(m, "    movable_migration_candidate_pages_rejected_page_table: %lu\n",
			   mz->movable_migration_candidate_pages_rejected_page_table);
		seq_printf(m, "    movable_migration_candidate_pages_rejected_metadata: %lu\n",
			   mz->movable_migration_candidate_pages_rejected_metadata);
		seq_printf(m, "    movable_migration_candidate_wrong_boundary_rejected: %lu\n",
			   mz->movable_migration_candidate_wrong_boundary_rejected);
		seq_printf(m, "    movable_migration_candidate_stale_generation_rejected: %lu\n",
			   mz->movable_migration_candidate_stale_generation_rejected);
		seq_printf(m, "    normal_shrink_direct_attempted_with_live_movable: %lu\n",
			   mz->normal_shrink_direct_attempted_with_live_movable);
		seq_printf(m, "    normal_shrink_direct_refused_live_movable: %lu\n",
			   mz->normal_shrink_direct_refused_live_movable);
		seq_printf(m, "    normal_shrink_direct_refused_expected: %lu\n",
			   mz->normal_shrink_direct_refused_expected);
		seq_printf(m, "    normal_shrink_direct_refused_internal_failure: %lu\n",
			   mz->normal_shrink_direct_refused_internal_failure);
		seq_printf(m, "    normal_shrink_direct_window_unchanged: %lu\n",
			   mz->normal_shrink_direct_window_unchanged);
		seq_printf(m, "    normal_shrink_direct_left_isolated_pages: %lu\n",
			   mz->normal_shrink_direct_left_isolated_pages);
		seq_printf(m, "    movable_migration_cycle_attempted: %lu\n",
			   mz->movable_migration_cycle_attempted);
		seq_printf(m, "    movable_migration_cycle_success: %lu\n",
			   mz->movable_migration_cycle_success);
		seq_printf(m, "    movable_migration_pages_scanned_total: %lu\n",
			   mz->movable_migration_pages_scanned_total);
		seq_printf(m, "    movable_migration_pages_attempted_total: %lu\n",
			   mz->movable_migration_pages_attempted_total);
		seq_printf(m, "    movable_migration_pages_succeeded_total: %lu\n",
			   mz->movable_migration_pages_succeeded_total);
		seq_printf(m, "    movable_migration_pages_failed_expected_total: %lu\n",
			   mz->movable_migration_pages_failed_expected_total);
		seq_printf(m, "    movable_migration_pages_failed_retryable_total: %lu\n",
			   mz->movable_migration_pages_failed_retryable_total);
		seq_printf(m, "    movable_migration_pages_failed_internal_total: %lu\n",
			   mz->movable_migration_pages_failed_internal_total);
		seq_printf(m, "    movable_migration_left_isolated_pages: %lu\n",
			   mz->movable_migration_left_isolated_pages);
		seq_printf(m, "    movable_migration_putback_success: %lu\n",
			   mz->movable_migration_putback_success);
		seq_printf(m, "    movable_migration_putback_failed_internal: %lu\n",
			   mz->movable_migration_putback_failed_internal);
		seq_printf(m, "    movable_migration_source_current_right_confirmed: %lu\n",
			   mz->movable_migration_source_current_right_confirmed);
		seq_printf(m, "    movable_migration_source_generation_confirmed: %lu\n",
			   mz->movable_migration_source_generation_confirmed);
		seq_printf(m, "    movable_migration_stale_generation_refused: %lu\n",
			   mz->movable_migration_stale_generation_refused);
		seq_printf(m, "    movable_migration_wrong_boundary_refused: %lu\n",
			   mz->movable_migration_wrong_boundary_refused);
		seq_printf(m, "    movable_destlog_complete: %lu\n",
			   mz->movable_destlog_complete);
		seq_printf(m, "    movable_destlog_accepted_pages_recorded: %lu\n",
			   mz->movable_destlog_accepted_pages_recorded);
		seq_printf(m, "    movable_destlog_accepted_pbs_recorded: %lu\n",
			   mz->movable_destlog_accepted_pbs_recorded);
		seq_printf(m, "    movable_destlog_accepted_pages_eq_migrated: %lu\n",
			   mz->movable_destlog_accepted_pages_eq_migrated);
		seq_printf(m, "    movable_destlog_accepted_pbs_le_pages: %lu\n",
			   mz->movable_destlog_accepted_pbs_le_pages);
		seq_printf(m, "    movable_destlog_bad_page_pb_semantics: %lu\n",
			   mz->movable_destlog_bad_page_pb_semantics);
		seq_printf(m, "    movable_destlog_bad_inside_window: %lu\n",
			   mz->movable_destlog_bad_inside_window);
		seq_printf(m, "    movable_destlog_bad_source_pb: %lu\n",
			   mz->movable_destlog_bad_source_pb);
		seq_printf(m, "    movable_destlog_bad_madoki_metadata: %lu\n",
			   mz->movable_destlog_bad_madoki_metadata);
		seq_printf(m, "    movable_destlog_bad_selected_metadata: %lu\n",
			   mz->movable_destlog_bad_selected_metadata);
		seq_printf(m, "    movable_destlog_bad_consumed_supply: %lu\n",
			   mz->movable_destlog_bad_consumed_supply);
		seq_printf(m, "    movable_migration_direction_recorded: %lu\n",
			   mz->movable_migration_direction_recorded);
		seq_printf(m, "    movable_migration_direction_dest_outside_old_window: %lu\n",
			   mz->movable_migration_direction_dest_outside_old_window);
		seq_printf(m, "    movable_migration_direction_bad_source: %lu\n",
			   mz->movable_migration_direction_bad_source);
		seq_printf(m, "    movable_migration_direction_bad_dest: %lu\n",
			   mz->movable_migration_direction_bad_dest);
		seq_printf(m, "    migrated_boundary_reclassify_attempted: %lu\n",
			   mz->migrated_boundary_reclassify_attempted);
		seq_printf(m, "    migrated_boundary_reclassify_success: %lu\n",
			   mz->migrated_boundary_reclassify_success);
		seq_printf(m, "    migrated_boundary_reclassify_no_live_movable: %lu\n",
			   mz->migrated_boundary_reclassify_no_live_movable);
		seq_printf(m, "    migrated_boundary_reclassify_no_coverage: %lu\n",
			   mz->migrated_boundary_reclassify_no_coverage);
		seq_printf(m, "    migrated_boundary_reclassify_no_metadata: %lu\n",
			   mz->migrated_boundary_reclassify_no_metadata);
		seq_printf(m, "    migrated_boundary_reclassify_safe_for_shrink: %lu\n",
			   mz->migrated_boundary_reclassify_safe_for_shrink);
		seq_printf(m, "    migrated_boundary_reclassify_repolluted_refused: %lu\n",
			   mz->migrated_boundary_reclassify_repolluted_refused);
		seq_printf(m, "    migrated_boundary_reclassify_stale_refused: %lu\n",
			   mz->migrated_boundary_reclassify_stale_refused);
		seq_printf(m, "    migrated_boundary_reclassify_internal_failure: %lu\n",
			   mz->migrated_boundary_reclassify_internal_failure);
		seq_printf(m, "    normal_shrink_after_migration_attempted: %lu\n",
			   mz->normal_shrink_after_migration_attempted);
		seq_printf(m, "    normal_shrink_after_migration_success: %lu\n",
			   mz->normal_shrink_after_migration_success);
		seq_printf(m, "    normal_shrink_path_used: %lu\n",
			   mz->normal_shrink_path_used);
		seq_printf(m, "    normal_shrink_extent_update_success: %lu\n",
			   mz->normal_shrink_extent_update_success);
		seq_printf(m, "    normal_shrink_removed_current_right: %lu\n",
			   mz->normal_shrink_removed_current_right);
		seq_printf(m, "    normal_shrink_removed_block_seen: %lu\n",
			   mz->normal_shrink_removed_block_seen);
		seq_printf(m, "    normal_shrink_removed_block_no_coverage: %lu\n",
			   mz->normal_shrink_removed_block_no_coverage);
		seq_printf(m, "    normal_shrink_removed_block_no_metadata: %lu\n",
			   mz->normal_shrink_removed_block_no_metadata);
		seq_printf(m, "    normal_shrink_removed_block_no_selected_metadata: %lu\n",
			   mz->normal_shrink_removed_block_no_selected_metadata);
		seq_printf(m, "    normal_shrink_removed_block_no_consumed_supply: %lu\n",
			   mz->normal_shrink_removed_block_no_consumed_supply);
		seq_printf(m, "    normal_shrink_removed_block_no_live_movable: %lu\n",
			   mz->normal_shrink_removed_block_no_live_movable);
		seq_printf(m, "    normal_shrink_wrong_boundary: %lu\n",
			   mz->normal_shrink_wrong_boundary);
		seq_printf(m, "    normal_shrink_repolluted_boundary: %lu\n",
			   mz->normal_shrink_repolluted_boundary);
		seq_printf(m, "    normal_shrink_extent_update_failed: %lu\n",
			   mz->normal_shrink_extent_update_failed);
		seq_printf(m, "    normal_shrink_stale_after_shrink: %lu\n",
			   mz->normal_shrink_stale_after_shrink);
		seq_printf(m, "    movable_migration_eventlog_complete: %lu\n",
			   mz->movable_migration_eventlog_complete);
		seq_printf(m, "    movable_migration_eventlog_incomplete: %lu\n",
			   mz->movable_migration_eventlog_incomplete);
		seq_printf(m, "    normal_shrink_eventlog_complete: %lu\n",
			   mz->normal_shrink_eventlog_complete);
		seq_printf(m, "    normal_shrink_eventlog_incomplete: %lu\n",
			   mz->normal_shrink_eventlog_incomplete);
		seq_printf(m, "    migrate_shrink_summary_complete: %lu\n",
			   mz->migrate_shrink_summary_complete);
		seq_printf(m, "    migrate_shrink_summary_mismatch: %lu\n",
			   mz->migrate_shrink_summary_mismatch);
		seq_printf(m, "    hygiene_shrink_sustained_success: %lu\n",
			   mz->hygiene_shrink_sustained_success);
		seq_printf(m, "    hygiene_shrink_sustained_epochs: %lu\n",
			   mz->hygiene_shrink_sustained_epochs);
		seq_puts(m, "  pageblock_type_guard:\n");
	seq_printf(m, "    window_pageblock_type_seen_movable: %lu\n",
		   mz->window_pageblock_type_seen_movable);
	seq_printf(m, "    window_pageblock_type_seen_unmovable: %lu\n",
		   mz->window_pageblock_type_seen_unmovable);
	seq_printf(m, "    window_pageblock_type_seen_reclaimable: %lu\n",
		   mz->window_pageblock_type_seen_reclaimable);
	seq_printf(m, "    window_pageblock_type_seen_cma: %lu\n",
		   mz->window_pageblock_type_seen_cma);
	seq_printf(m, "    window_pageblock_type_changed_to_movable: %lu\n",
		   mz->window_pageblock_type_changed_to_movable);
	seq_printf(m, "    window_pageblock_type_change_to_movable_blocked: %lu\n",
		   mz->window_pageblock_type_change_to_movable_blocked);
	seq_printf(m, "    window_pageblock_type_reprotected: %lu\n",
		   mz->window_pageblock_type_reprotected);
	seq_printf(m, "    window_pageblock_type_outside_window_ignored: %lu\n",
		   mz->window_pageblock_type_outside_window_ignored);
	seq_printf(m, "    window_pageblock_guard_seen_movable: %lu\n",
		   mz->window_pageblock_guard_seen_movable);
	seq_printf(m, "    window_pageblock_guard_seen_unmovable: %lu\n",
		   mz->window_pageblock_guard_seen_unmovable);
	seq_printf(m, "    window_pageblock_guard_seen_reclaimable: %lu\n",
		   mz->window_pageblock_guard_seen_reclaimable);
	seq_printf(m, "    window_pageblock_guard_seen_cma: %lu\n",
		   mz->window_pageblock_guard_seen_cma);
	seq_printf(m, "    window_pageblock_guard_seen_isolate: %lu\n",
		   mz->window_pageblock_guard_seen_isolate);
	seq_printf(m, "    window_pageblock_guard_seen_highatomic: %lu\n",
		   mz->window_pageblock_guard_seen_highatomic);
	seq_printf(m, "    window_pageblock_guard_seen_other: %lu\n",
		   mz->window_pageblock_guard_seen_other);
	seq_printf(m, "    window_pageblock_guard_would_reprotect_movable: %lu\n",
		   mz->window_pageblock_guard_would_reprotect_movable);
	seq_printf(m, "    window_pageblock_guard_type_change_observed: %lu\n",
		   mz->window_pageblock_guard_type_change_observed);
	seq_printf(m, "    window_pageblock_guard_skipped_gate_disabled: %lu\n",
		   mz->window_pageblock_guard_skipped_gate_disabled);
	seq_printf(m, "    window_pageblock_guard_would_skip_cma: %lu\n",
		   mz->window_pageblock_guard_would_skip_cma);
	seq_printf(m, "    window_pageblock_guard_would_skip_isolate: %lu\n",
		   mz->window_pageblock_guard_would_skip_isolate);
	seq_printf(m, "    window_pageblock_guard_would_skip_highatomic: %lu\n",
		   mz->window_pageblock_guard_would_skip_highatomic);
	seq_printf(m, "    window_pageblock_guard_would_skip_unmanaged_zone: %lu\n",
		   mz->window_pageblock_guard_would_skip_unmanaged_zone);
	seq_printf(m, "    window_pageblock_guard_would_skip_outside_window: %lu\n",
		   mz->window_pageblock_guard_would_skip_outside_window);
	seq_printf(m, "    window_pageblock_guard_reprotect_attempted: %lu\n",
		   mz->window_pageblock_guard_reprotect_attempted);
	seq_printf(m, "    window_pageblock_guard_reprotect_success: %lu\n",
		   mz->window_pageblock_guard_reprotect_success);
	seq_printf(m, "    window_pageblock_guard_reprotect_skipped_unmovable: %lu\n",
		   mz->window_pageblock_guard_reprotect_skipped_unmovable);
	seq_printf(m, "    window_pageblock_guard_reprotect_skipped_reclaimable: %lu\n",
		   mz->window_pageblock_guard_reprotect_skipped_reclaimable);
	seq_printf(m, "    window_pageblock_guard_reprotect_skipped_cma: %lu\n",
		   mz->window_pageblock_guard_reprotect_skipped_cma);
	seq_printf(m, "    window_pageblock_guard_reprotect_skipped_isolate: %lu\n",
		   mz->window_pageblock_guard_reprotect_skipped_isolate);
	seq_printf(m, "    window_pageblock_guard_reprotect_skipped_highatomic: %lu\n",
		   mz->window_pageblock_guard_reprotect_skipped_highatomic);
	seq_printf(m, "    window_pageblock_guard_reprotect_skipped_not_eligible: %lu\n",
		   mz->window_pageblock_guard_reprotect_skipped_not_eligible);
	seq_printf(m, "    window_pageblock_guard_reprotect_skipped_lock_contended: %lu\n",
		   mz->window_pageblock_guard_reprotect_skipped_lock_contended);
	seq_printf(m, "    window_pageblock_guard_reprotect_skipped_unmanaged_zone: %lu\n",
		   mz->window_pageblock_guard_reprotect_skipped_unmanaged_zone);
	seq_printf(m, "    window_pageblock_guard_reprotect_skipped_outside_window: %lu\n",
		   mz->window_pageblock_guard_reprotect_skipped_outside_window);
	seq_printf(m, "    window_pageblock_guard_reprotect_on_expand: %lu\n",
		   mz->window_pageblock_guard_reprotect_on_expand);
	seq_printf(m, "    window_pageblock_guard_next_expand_seen_movable: %lu\n",
		   mz->window_pageblock_guard_next_expand_seen_movable);
	seq_printf(m, "    window_pageblock_guard_next_expand_seen_unmovable: %lu\n",
		   mz->window_pageblock_guard_next_expand_seen_unmovable);
	seq_printf(m, "    window_pageblock_guard_next_expand_seen_reclaimable: %lu\n",
		   mz->window_pageblock_guard_next_expand_seen_reclaimable);
	seq_printf(m, "    window_pageblock_guard_next_expand_seen_cma: %lu\n",
		   mz->window_pageblock_guard_next_expand_seen_cma);
	seq_printf(m, "    window_pageblock_guard_next_expand_seen_isolate: %lu\n",
		   mz->window_pageblock_guard_next_expand_seen_isolate);
	seq_printf(m, "    window_pageblock_guard_next_expand_seen_highatomic: %lu\n",
		   mz->window_pageblock_guard_next_expand_seen_highatomic);
	seq_printf(m, "    window_pageblock_guard_would_reprotect_on_next_expand: %lu\n",
		   mz->window_pageblock_guard_would_reprotect_on_next_expand);
	seq_puts(m, "  movable_alloc_exclude:\n");
	seq_printf(m, "    window_movable_alloc_candidate_inside: %lu\n",
		   mz->window_movable_alloc_candidate_inside);
	seq_printf(m, "    window_movable_alloc_candidate_outside: %lu\n",
		   mz->window_movable_alloc_candidate_outside);
	seq_printf(m, "    window_movable_alloc_inside_would_block: %lu\n",
		   mz->window_movable_alloc_inside_would_block);
	seq_printf(m, "    window_movable_alloc_pcp_inside: %lu\n",
		   mz->window_movable_alloc_pcp_inside);
	seq_printf(m, "    window_movable_alloc_bulk_inside: %lu\n",
		   mz->window_movable_alloc_bulk_inside);
	seq_printf(m, "    window_movable_alloc_fallback_inside: %lu\n",
		   mz->window_movable_alloc_fallback_inside);
	seq_printf(m, "    window_movable_alloc_direct_inside: %lu\n",
		   mz->window_movable_alloc_direct_inside);
	seq_printf(m, "    window_movable_alloc_fallback_outside: %lu\n",
		   mz->window_movable_alloc_fallback_outside);
	seq_printf(m, "    window_movable_alloc_highorder_inside: %lu\n",
		   mz->window_movable_alloc_highorder_inside);
	seq_printf(m, "    window_movable_alloc_overlap_inside: %lu\n",
		   mz->window_movable_alloc_overlap_inside);
	seq_printf(m, "    window_movable_alloc_non_movable_ignored: %lu\n",
		   mz->window_movable_alloc_non_movable_ignored);
	seq_printf(m, "    window_movable_alloc_zone_unmanaged_ignored: %lu\n",
		   mz->window_movable_alloc_zone_unmanaged_ignored);
	seq_printf(m, "    window_movable_alloc_inside_blocked: %lu\n",
		   mz->window_movable_alloc_inside_blocked);
	seq_printf(m, "    window_movable_alloc_outside_selected_after_block: %lu\n",
		   mz->window_movable_alloc_outside_selected_after_block);
	seq_printf(m, "    window_movable_alloc_no_outside_candidate: %lu\n",
		   mz->window_movable_alloc_no_outside_candidate);
	seq_printf(m, "    window_movable_alloc_inside_emergency_allowed: %lu\n",
		   mz->window_movable_alloc_inside_emergency_allowed);
	seq_printf(m, "    window_compaction_capture_inside_blocked: %lu\n",
		   mz->window_compaction_capture_inside_blocked);
	seq_printf(m, "    window_movable_alloc_inside_oom_rescue: %lu\n",
		   mz->window_movable_alloc_inside_oom_rescue);
	seq_printf(m, "    window_movable_alloc_pcp_inside_blocked: %lu\n",
		   mz->window_movable_alloc_pcp_inside_blocked);
	seq_printf(m, "    window_movable_alloc_bulk_inside_blocked: %lu\n",
		   mz->window_movable_alloc_bulk_inside_blocked);
	seq_printf(m, "    window_movable_alloc_fallback_inside_blocked: %lu\n",
		   mz->window_movable_alloc_fallback_inside_blocked);
	seq_printf(m, "    window_movable_alloc_direct_inside_blocked: %lu\n",
		   mz->window_movable_alloc_direct_inside_blocked);
	seq_printf(m, "    window_movable_alloc_pcp_retry_outside_success: %lu\n",
		   mz->window_movable_alloc_pcp_retry_outside_success);
	seq_printf(m, "    window_movable_alloc_bulk_retry_outside_success: %lu\n",
		   mz->window_movable_alloc_bulk_retry_outside_success);
	seq_printf(m, "    window_movable_alloc_fallback_retry_outside_success: %lu\n",
		   mz->window_movable_alloc_fallback_retry_outside_success);
	seq_printf(m, "    window_movable_alloc_direct_retry_outside_success: %lu\n",
		   mz->window_movable_alloc_direct_retry_outside_success);
	seq_printf(m, "    window_movable_alloc_special_ignored: %lu\n",
		   mz->window_movable_alloc_special_ignored);
	seq_printf(m, "    window_movable_alloc_highatomic_ignored: %lu\n",
		   mz->window_movable_alloc_highatomic_ignored);
	seq_printf(m, "    window_movable_alloc_cma_or_isolate_ignored: %lu\n",
		   mz->window_movable_alloc_cma_or_isolate_ignored);
	seq_printf(m, "    window_movable_alloc_watermark_risk_bypassed: %lu\n",
		   mz->window_movable_alloc_watermark_risk_bypassed);
	seq_printf(m, "    window_movable_alloc_wrong_migratetype_rejected: %lu\n",
		   mz->window_movable_alloc_wrong_migratetype_rejected);
	seq_printf(m, "    window_movable_alloc_internal_failure: %lu\n",
		   mz->window_movable_alloc_internal_failure);
	seq_printf(m, "    cache_validation_epoch: %lu\n",
		   mz->cache_validation_epoch);
	seq_printf(m, "    cache_validation_epoch_bumps: %lu\n",
		   mz->cache_validation_epoch_bumps);
	seq_printf(m, "    cache_validation_default_off_confirmed: %lu\n",
		   mz->cache_validation_default_off_confirmed);
	seq_printf(m, "    cache_validation_enable_attempted: %lu\n",
		   mz->cache_validation_enable_attempted);
	seq_printf(m, "    cache_validation_enable_success: %lu\n",
		   mz->cache_validation_enable_success);
	seq_printf(m, "    cache_validation_disable_attempted: %lu\n",
		   mz->cache_validation_disable_attempted);
	seq_printf(m, "    cache_validation_disable_success: %lu\n",
		   mz->cache_validation_disable_success);
	seq_printf(m, "    cache_validation_probe_attempted: %lu\n",
		   mz->cache_validation_probe_attempted);
	seq_printf(m, "    cache_validation_probe_success: %lu\n",
		   mz->cache_validation_probe_success);
	seq_printf(m, "    cache_validation_expected_no_candidate: %lu\n",
		   mz->cache_validation_expected_no_candidate);
	seq_printf(m, "    cache_validation_internal_failure: %lu\n",
		   mz->cache_validation_internal_failure);
	seq_printf(m, "    cache_pcp_existing_checked: %lu\n",
		   mz->cache_pcp_existing_checked);
	seq_printf(m, "    cache_pcp_refill_checked: %lu\n",
		   mz->cache_pcp_refill_checked);
	seq_printf(m, "    cache_bulk_checked: %lu\n",
		   mz->cache_bulk_checked);
	seq_printf(m, "    cache_direct_checked: %lu\n",
		   mz->cache_direct_checked);
	seq_printf(m, "    cache_fallback_checked: %lu\n",
		   mz->cache_fallback_checked);
	seq_printf(m, "    cache_inside_candidate_seen: %lu\n",
		   mz->cache_inside_candidate_seen);
	seq_printf(m, "    cache_inside_blocked: %lu\n",
		   mz->cache_inside_blocked);
	seq_printf(m, "    cache_outside_retry_success: %lu\n",
		   mz->cache_outside_retry_success);
	seq_printf(m, "    cache_expected_no_outside: %lu\n",
		   mz->cache_expected_no_outside);
	seq_printf(m, "    cache_strict_inside_returned: %lu\n",
		   mz->cache_strict_inside_returned);
	seq_printf(m, "    cache_free_to_pcp_checked: %lu\n",
		   mz->cache_free_to_pcp_checked);
	seq_printf(m, "    cache_free_to_pcp_inside: %lu\n",
		   mz->cache_free_to_pcp_inside);
	seq_printf(m, "    cache_stale_generation_seen: %lu\n",
		   mz->cache_stale_generation_seen);
	seq_printf(m, "    cache_stale_generation_refused: %lu\n",
		   mz->cache_stale_generation_refused);
	seq_printf(m, "    phase40_path_coverage_probe_attempted: %lu\n",
		   mz->phase40_path_coverage_probe_attempted);
	seq_printf(m, "    phase40_path_coverage_probe_success: %lu\n",
		   mz->phase40_path_coverage_probe_success);
	seq_printf(m, "    phase40_path_coverage_probe_skipped_disabled: %lu\n",
		   mz->phase40_path_coverage_probe_skipped_disabled);
	seq_printf(m, "    phase40_path_coverage_probe_no_window: %lu\n",
		   mz->phase40_path_coverage_probe_no_window);
	seq_printf(m, "    phase40_path_coverage_probe_bounds_changed: %lu\n",
		   mz->phase40_path_coverage_probe_bounds_changed);
	seq_printf(m, "    madoki_73ac_direct_seed_attempted: %lu\n",
		   mz->madoki_73ac_direct_seed_attempted);
	seq_printf(m, "    madoki_73ac_direct_seed_success: %lu\n",
		   mz->madoki_73ac_direct_seed_success);
	seq_printf(m, "    madoki_73ac_direct_seed_failed: %lu\n",
		   mz->madoki_73ac_direct_seed_failed);
	seq_printf(m, "    madoki_73ac_bestfit_seed_attempted: %lu\n",
		   mz->madoki_73ac_bestfit_seed_attempted);
	seq_printf(m, "    madoki_73ac_bestfit_seed_success: %lu\n",
		   mz->madoki_73ac_bestfit_seed_success);
	seq_printf(m, "    madoki_73ac_bestfit_seed_failed: %lu\n",
		   mz->madoki_73ac_bestfit_seed_failed);
	seq_printf(m, "    madoki_73ac_fallback_seed_attempted: %lu\n",
		   mz->madoki_73ac_fallback_seed_attempted);
	seq_printf(m, "    madoki_73ac_fallback_seed_success: %lu\n",
		   mz->madoki_73ac_fallback_seed_success);
	seq_printf(m, "    madoki_73ac_fallback_seed_failed: %lu\n",
		   mz->madoki_73ac_fallback_seed_failed);
	seq_printf(m, "    madoki_73ac_fallback_seed_prepare_attempted: %lu\n",
		   mz->madoki_73ac_fallback_seed_prepare_attempted);
	seq_printf(m, "    madoki_73ac_fallback_seed_prepare_converted: %lu\n",
		   mz->madoki_73ac_fallback_seed_prepare_converted);
	seq_printf(m, "    madoki_73ac_fallback_seed_prepare_limit_hit: %lu\n",
		   mz->madoki_73ac_fallback_seed_prepare_limit_hit);
	seq_printf(m, "    madoki_73ac_fallback_seed_prepare_no_pair: %lu\n",
		   mz->madoki_73ac_fallback_seed_prepare_no_pair);
	seq_printf(m, "    madoki_73ac_fallback_seed_prepare_existing_fallback: %lu\n",
		   mz->madoki_73ac_fallback_seed_prepare_existing_fallback);
	seq_printf(m, "    madoki_73ac_fallback_seed_diag_skip_pcp: %lu\n",
		   mz->madoki_73ac_fallback_seed_diag_skip_pcp);
	seq_printf(m, "    madoki_73ac_fallback_seed_diag_movable_available: %lu\n",
		   mz->madoki_73ac_fallback_seed_diag_movable_available);
	seq_printf(m, "    madoki_73ac_fallback_seed_diag_cannot_steal: %lu\n",
		   mz->madoki_73ac_fallback_seed_diag_cannot_steal);
	seq_printf(m, "    madoki_73ac_fallback_seed_diag_no_fallback_list: %lu\n",
		   mz->madoki_73ac_fallback_seed_diag_no_fallback_list);
	seq_printf(m, "    madoki_73ac_fallback_seed_diag_invalid_candidate: %lu\n",
		   mz->madoki_73ac_fallback_seed_diag_invalid_candidate);
	seq_printf(m, "    madoki_73ac_fallback_seed_diag_no_replacement: %lu\n",
		   mz->madoki_73ac_fallback_seed_diag_no_replacement);
	seq_printf(m, "    madoki_73ac_fallback_seed_diag_setup_failed: %lu\n",
		   mz->madoki_73ac_fallback_seed_diag_setup_failed);
	seq_printf(m, "    madoki_73ac_fallback_seed_diag_range_failed: %lu\n",
		   mz->madoki_73ac_fallback_seed_diag_range_failed);
	seq_puts(m, "  bounds_73ab:\n");
	seq_printf(m, "    bounds_transaction_total: %lu\n",
		   mz->bounds_transaction_total);
	seq_printf(m, "    bounds_outcome_committed: %lu\n",
		   mz->bounds_outcome_committed);
	seq_printf(m, "    bounds_outcome_refused: %lu\n",
		   mz->bounds_outcome_refused);
	seq_printf(m, "    bounds_outcome_rolled_back: %lu\n",
		   mz->bounds_outcome_rolled_back);
	seq_printf(m, "    bounds_outcome_no_change: %lu\n",
		   mz->bounds_outcome_no_change);
	seq_printf(m, "    bounds_commit_total: %lu\n",
		   mz->bounds_commit_total);
	seq_printf(m, "    bounds_commit_reason_init_adoption: %lu\n",
		   mz->bounds_commit_reason_init_adoption);
	seq_printf(m, "    bounds_commit_reason_anchor_rebase: %lu\n",
		   mz->bounds_commit_reason_anchor_rebase);
	seq_printf(m, "    bounds_commit_reason_exact_expand: %lu\n",
		   mz->bounds_commit_reason_exact_expand);
	seq_printf(m, "    bounds_commit_reason_normal_shrink: %lu\n",
		   mz->bounds_commit_reason_normal_shrink);
	seq_printf(m, "    bounds_commit_reason_reset_disable: %lu\n",
		   mz->bounds_commit_reason_reset_disable);
	seq_printf(m, "    bounds_commit_reason_manual_debug: %lu\n",
		   mz->bounds_commit_reason_manual_debug);
	seq_printf(m, "    bounds_commit_reason_rollback: %lu\n",
		   mz->bounds_commit_reason_rollback);
	seq_printf(m, "    bounds_change_unattributed: %lu\n",
		   mz->bounds_change_unattributed);
	seq_printf(m, "    bounds_change_duplicate_reason: %lu\n",
		   mz->bounds_change_duplicate_reason);
	seq_printf(m, "    bounds_change_invalid_generation: %lu\n",
		   mz->bounds_change_invalid_generation);
	seq_printf(m, "    bounds_change_invalid_zone: %lu\n",
		   mz->bounds_change_invalid_zone);
	seq_printf(m, "    bounds_change_invalid_interval: %lu\n",
		   mz->bounds_change_invalid_interval);
	seq_printf(m, "    bounds_change_event_dropped: %lu\n",
		   mz->bounds_change_event_dropped);
	seq_printf(m, "    bounds_change_summary_mismatch: %lu\n",
		   mz->bounds_change_summary_mismatch);
	seq_printf(m, "    provisional_bounds_published_before_transaction_commit: %lu\n",
		   mz->provisional_bounds_published_before_transaction_commit);
	seq_printf(m, "    bounds_transaction_next_id: %llu\n",
		   (unsigned long long)mz->bounds_transaction_next_id);
	seq_printf(m, "    bounds_eventlog_next_seq: %llu\n",
		   (unsigned long long)mz->bounds_eventlog_next_seq);
	seq_printf(m, "    bounds_eventlog_count: %u\n",
		   mz->bounds_eventlog_count);
	seq_puts(m, "  purity_audit_73ab:\n");
	seq_printf(m, "    window_purity_audit_enabled: %d\n",
		   READ_ONCE(madoki_window_purity_audit_enabled));
	seq_printf(m, "    window_purity_audit_start_pb: %u\n",
		   READ_ONCE(madoki_window_purity_audit_start_pb));
	seq_printf(m, "    window_purity_audit_pageblocks: %u\n",
		   READ_ONCE(madoki_window_purity_audit_pageblocks));
	seq_printf(m, "    window_purity_audit_attempted: %lu\n",
		   mz->window_purity_audit_attempted);
	seq_printf(m, "    window_purity_audit_success: %lu\n",
		   mz->window_purity_audit_success);
	seq_printf(m, "    window_purity_audit_skipped_disabled: %lu\n",
		   mz->window_purity_audit_skipped_disabled);
	seq_printf(m, "    window_purity_audit_no_window: %lu\n",
		   mz->window_purity_audit_no_window);
	seq_printf(m, "    window_purity_audit_invalid_interval: %lu\n",
		   mz->window_purity_audit_invalid_interval);
	seq_printf(m, "    window_purity_audit_budget_exhausted: %lu\n",
		   mz->window_purity_audit_budget_exhausted);
	seq_printf(m, "    window_purity_audit_epoch: %lu\n",
		   mz->window_purity_audit_epoch);
	seq_printf(m, "    window_purity_audit_last_start_pb: %u\n",
		   mz->window_purity_audit_last_start_pb);
	seq_printf(m, "    window_purity_audit_last_end_pb: %u\n",
		   mz->window_purity_audit_last_end_pb);
	seq_printf(m, "    window_purity_audit_last_scanned_pageblocks: %u\n",
		   mz->window_purity_audit_last_scanned_pageblocks);
	seq_printf(m, "    window_purity_audit_last_window_left_pb: %u\n",
		   mz->window_purity_audit_last_window_left_pb);
	seq_printf(m, "    window_purity_audit_last_window_right_pb: %u\n",
		   mz->window_purity_audit_last_window_right_pb);
	seq_printf(m, "    window_purity_audit_last_free_pages: %lu\n",
		   mz->window_purity_audit_last_free_pages);
	seq_printf(m, "    window_purity_audit_last_eligible_migratable_pages: %lu\n",
		   mz->window_purity_audit_last_eligible_migratable_pages);
	seq_printf(m, "    window_purity_audit_last_migrated_pages: %lu\n",
		   mz->window_purity_audit_last_migrated_pages);
	seq_printf(m, "    window_purity_audit_last_isolated_pages: %lu\n",
		   mz->window_purity_audit_last_isolated_pages);
	seq_printf(m, "    window_purity_audit_last_unevictable_pages: %lu\n",
		   mz->window_purity_audit_last_unevictable_pages);
	seq_printf(m, "    window_purity_audit_last_busy_or_refused_pages: %lu\n",
		   mz->window_purity_audit_last_busy_or_refused_pages);
	seq_printf(m, "    window_purity_audit_last_other_non_migratable_pages: %lu\n",
		   mz->window_purity_audit_last_other_non_migratable_pages);
	seq_printf(m, "    window_purity_audit_last_unknown_pages: %lu\n",
		   mz->window_purity_audit_last_unknown_pages);
	seq_printf(m, "    window_purity_audit_last_pinned_confirmed_pages: %lu\n",
		   mz->window_purity_audit_last_pinned_confirmed_pages);
	seq_printf(m, "    window_purity_audit_last_possibly_pinned_pages: %lu\n",
		   mz->window_purity_audit_last_possibly_pinned_pages);
	seq_printf(m, "    window_purity_audit_last_thp_pages: %lu\n",
		   mz->window_purity_audit_last_thp_pages);
	seq_printf(m, "    window_purity_audit_last_compound_pages: %lu\n",
		   mz->window_purity_audit_last_compound_pages);
	seq_printf(m, "    window_purity_audit_last_unsafe_pageblocks: %lu\n",
		   mz->window_purity_audit_last_unsafe_pageblocks);
	seq_printf(m, "    window_purity_audit_last_movable_clean_pageblocks: %lu\n",
		   mz->window_purity_audit_last_movable_clean_pageblocks);
	seq_printf(m, "    window_purity_audit_last_hybrid_pageblocks: %lu\n",
		   mz->window_purity_audit_last_hybrid_pageblocks);
	seq_printf(m, "    window_purity_audit_last_unmovable_pageblocks: %lu\n",
		   mz->window_purity_audit_last_unmovable_pageblocks);
	seq_printf(m, "    window_purity_audit_last_other_pageblocks: %lu\n",
		   mz->window_purity_audit_last_other_pageblocks);
	seq_puts(m, "  evac:\n");
	seq_printf(m, "    boundary_evac_attempt: %lu\n",
		   mz->boundary_evac_attempt);
	seq_printf(m, "    boundary_evac_candidate_found: %lu\n",
		   mz->boundary_evac_candidate_found);
	seq_printf(m, "    boundary_evac_candidate_reject_unsafe: %lu\n",
		   mz->boundary_evac_candidate_reject_unsafe);
	seq_printf(m, "    boundary_evac_candidate_reject_unmovable: %lu\n",
		   mz->boundary_evac_candidate_reject_unmovable);
	seq_printf(m, "    boundary_evac_candidate_reject_hybrid: %lu\n",
		   mz->boundary_evac_candidate_reject_hybrid);
	seq_printf(m, "    boundary_evac_candidate_reject_special: %lu\n",
		   mz->boundary_evac_candidate_reject_special);
	seq_printf(m, "    boundary_evac_skip_not_needed: %lu\n",
		   mz->boundary_evac_skip_not_needed);
	seq_printf(m, "    boundary_evac_skip_context: %lu\n",
		   mz->boundary_evac_skip_context);
	seq_printf(m, "    boundary_evac_attempt_before_fallback: %lu\n",
		   mz->boundary_evac_attempt_before_fallback);
	seq_printf(m, "    boundary_evac_attempt_after_rmqueue_miss: %lu\n",
		   mz->boundary_evac_attempt_after_rmqueue_miss);
	seq_printf(m, "    boundary_evac_isolate_attempt: %lu\n",
		   mz->boundary_evac_isolate_attempt);
	seq_printf(m, "    boundary_evac_pages_isolated: %lu\n",
		   mz->boundary_evac_pages_isolated);
	seq_printf(m, "    boundary_evac_pages_migrated: %lu\n",
		   mz->boundary_evac_pages_migrated);
	seq_printf(m, "    boundary_evac_pages_failed: %lu\n",
		   mz->boundary_evac_pages_failed);
	seq_printf(m, "    boundary_evac_pages_failed_expected: %lu\n",
		   mz->boundary_evac_pages_failed_expected);
	seq_printf(m, "    boundary_evac_pages_failed_internal: %lu\n",
		   mz->boundary_evac_pages_failed_internal);
	seq_printf(m, "    boundary_evac_fail_no_destination: %lu\n",
		   mz->boundary_evac_fail_no_destination);
	seq_printf(m, "    boundary_evac_fail_isolate: %lu\n",
		   mz->boundary_evac_fail_isolate);
	seq_printf(m, "    boundary_evac_fail_migrate: %lu\n",
		   mz->boundary_evac_fail_migrate);
	seq_printf(m, "    boundary_evac_success: %lu\n",
		   mz->boundary_evac_success);
	seq_printf(m, "    boundary_evac_success_partial: %lu\n",
		   mz->boundary_evac_success_partial);
	seq_printf(m, "    boundary_evac_success_full: %lu\n",
		   mz->boundary_evac_success_full);
	seq_printf(m, "    boundary_evac_putback: %lu\n",
		   mz->boundary_evac_putback);
	seq_printf(m, "    boundary_evac_fallback: %lu\n",
		   mz->boundary_evac_fallback);
	seq_printf(m, "    boundary_evac_rescued_before_fallback: %lu\n",
		   mz->boundary_evac_rescued_before_fallback);
	seq_printf(m, "    boundary_evac_left_isolated_pages: %lu\n",
		   mz->boundary_evac_left_isolated_pages);
	seq_printf(m, "    boundary_evac_eventlog_complete: %lu\n",
		   mz->boundary_evac_eventlog_complete);
	seq_printf(m, "    boundary_evac_eventlog_incomplete: %lu\n",
		   mz->boundary_evac_eventlog_incomplete);
	seq_printf(m, "    final_fallback_after_evac_fail: %lu\n",
		   mz->final_fallback_after_evac_fail);
	seq_printf(m, "    window_movable_scan_attempted: %lu\n",
		   mz->window_movable_scan_attempted);
	seq_printf(m, "    window_movable_scan_pages_seen: %lu\n",
		   mz->window_movable_scan_pages_seen);
	seq_printf(m, "    window_movable_source_candidate_lru_base: %lu\n",
		   mz->window_movable_source_candidate_lru_base);
	seq_printf(m, "    window_movable_source_isolated: %lu\n",
		   mz->window_movable_source_isolated);
	seq_printf(m, "    window_movable_source_isolate_failed: %lu\n",
		   mz->window_movable_source_isolate_failed);
	seq_printf(m, "    window_movable_target_isolated: %lu\n",
		   mz->window_movable_target_isolated);
	seq_printf(m, "    window_movable_migrate_success: %lu\n",
		   mz->window_movable_migrate_success);
	seq_printf(m, "    window_movable_migrate_failed: %lu\n",
		   mz->window_movable_migrate_failed);
	seq_printf(m, "    window_movable_putback: %lu\n",
		   mz->window_movable_putback);
	seq_printf(m, "    window_movable_no_source: %lu\n",
		   mz->window_movable_no_source);
	seq_printf(m, "    window_movable_no_target: %lu\n",
		   mz->window_movable_no_target);
	seq_printf(m, "    window_movable_budget_exhausted: %lu\n",
		   mz->window_movable_budget_exhausted);
	seq_printf(m, "    window_movable_aborted_contended: %lu\n",
		   mz->window_movable_aborted_contended);
	seq_printf(m, "    window_movable_skipped_thp: %lu\n",
		   mz->window_movable_skipped_thp);
	seq_printf(m, "    window_movable_skipped_compound: %lu\n",
		   mz->window_movable_skipped_compound);
	seq_printf(m, "    window_movable_skipped_pinned: %lu\n",
		   mz->window_movable_skipped_pinned);
	seq_printf(m, "    window_movable_skipped_unevictable: %lu\n",
		   mz->window_movable_skipped_unevictable);
	seq_printf(m, "    window_movable_skipped_non_lru: %lu\n",
		   mz->window_movable_skipped_non_lru);
	seq_printf(m, "    window_movable_skipped_not_movable_pageblock: %lu\n",
		   mz->window_movable_skipped_not_movable_pageblock);
	seq_printf(m, "    window_movable_skipped_free: %lu\n",
		   mz->window_movable_skipped_free);
	seq_printf(m, "    window_movable_skipped_reserved: %lu\n",
		   mz->window_movable_skipped_reserved);
	seq_printf(m, "    window_movable_skipped_offline: %lu\n",
		   mz->window_movable_skipped_offline);
	seq_printf(m, "    window_movable_skipped_dirty_writeback: %lu\n",
		   mz->window_movable_skipped_dirty_writeback);
	seq_printf(m, "    window_movable_skipped_unmovable: %lu\n",
		   mz->window_movable_skipped_unmovable);
	seq_printf(m, "    window_movable_target_inside_window_rejected: %lu\n",
		   mz->window_movable_target_inside_window_rejected);
	seq_printf(m, "    window_internal_adopt_attempted: %lu\n",
		   mz->window_internal_adopt_attempted);
	seq_printf(m, "    window_internal_adopt_candidate: %lu\n",
		   mz->window_internal_adopt_candidate);
	seq_printf(m, "    window_internal_adopt_success: %lu\n",
		   mz->window_internal_adopt_success);
	seq_printf(m, "    window_internal_adopt_reprotect_failed: %lu\n",
		   mz->window_internal_adopt_reprotect_failed);
	seq_printf(m, "    window_internal_adopt_extent_inserted: %lu\n",
		   mz->window_internal_adopt_extent_inserted);
	seq_printf(m, "    window_internal_adopt_retry_success: %lu\n",
		   mz->window_internal_adopt_retry_success);
	seq_printf(m, "    window_internal_adopt_retry_failed: %lu\n",
		   mz->window_internal_adopt_retry_failed);
	seq_printf(m, "    window_internal_adopt_internal_failure: %lu\n",
		   mz->window_internal_adopt_internal_failure);
	seq_printf(m, "    window_adopt_eventlog_complete: %lu\n",
		   mz->window_adopt_eventlog_complete);
	seq_printf(m, "    window_adopt_eventlog_incomplete: %lu\n",
		   mz->window_adopt_eventlog_incomplete);
	seq_printf(m, "    window_expand_avoided_by_internal_adopt: %lu\n",
		   mz->window_expand_avoided_by_internal_adopt);
	seq_printf(m, "    window_adopt_attempted: %lu\n",
		   mz->window_adopt_attempted);
	seq_printf(m, "    window_adopt_source_hygiene: %lu\n",
		   mz->window_adopt_source_hygiene);
	seq_printf(m, "    window_adopt_source_allocpath: %lu\n",
		   mz->window_adopt_source_allocpath);
	seq_printf(m, "    window_adopt_source_refresh: %lu\n",
		   mz->window_adopt_source_refresh);
	seq_printf(m, "    window_adopt_candidate_free: %lu\n",
		   mz->window_adopt_candidate_free);
	seq_printf(m, "    window_adopt_candidate_drained: %lu\n",
		   mz->window_adopt_candidate_drained);
	seq_printf(m, "    window_adopt_reprotect_success: %lu\n",
		   mz->window_adopt_reprotect_success);
	seq_printf(m, "    window_adopt_reprotect_failed: %lu\n",
		   mz->window_adopt_reprotect_failed);
	seq_printf(m, "    window_adopt_extent_dirty: %lu\n",
		   mz->window_adopt_extent_dirty);
	seq_printf(m, "    window_adopt_extent_visible: %lu\n",
		   mz->window_adopt_extent_visible);
	seq_printf(m, "    window_adopt_retry_alloc_success: %lu\n",
		   mz->window_adopt_retry_alloc_success);
	seq_printf(m, "    window_adopt_retry_alloc_failed: %lu\n",
		   mz->window_adopt_retry_alloc_failed);
	seq_printf(m, "    window_internal_refresh_attempts: %lu\n",
		   mz->window_internal_refresh_attempts);
	seq_printf(m, "    window_internal_refresh_scan_pageblocks: %lu\n",
		   mz->window_internal_refresh_scan_pageblocks);
	seq_printf(m, "    window_internal_refresh_full_scans: %lu\n",
		   mz->window_internal_refresh_full_scans);
	seq_printf(m, "    window_internal_refresh_cursor_wraps: %lu\n",
		   mz->window_internal_refresh_cursor_wraps);
	seq_printf(m, "    window_internal_refresh_scan_budget_exhausted: %lu\n",
		   mz->window_internal_refresh_scan_budget_exhausted);
	seq_printf(m, "    window_internal_refresh_adopt_budget_exhausted: %lu\n",
		   mz->window_internal_refresh_adopt_budget_exhausted);
	seq_printf(m, "    window_internal_refresh_scan_coverage_pageblocks: %lu\n",
		   mz->window_internal_refresh_scan_coverage_pageblocks);
	seq_printf(m, "    window_internal_refresh_seen_free_movable: %lu\n",
		   mz->window_internal_refresh_seen_free_movable);
	seq_printf(m, "    window_internal_refresh_reprotect_success: %lu\n",
		   mz->window_internal_refresh_reprotect_success);
	seq_printf(m, "    window_internal_refresh_reprotect_failed: %lu\n",
		   mz->window_internal_refresh_reprotect_failed);
	seq_printf(m, "    window_internal_refresh_extent_dirty: %lu\n",
		   mz->window_internal_refresh_extent_dirty);
	seq_printf(m, "    window_internal_refresh_extent_visible: %lu\n",
		   mz->window_internal_refresh_extent_visible);
	seq_printf(m, "    window_internal_refresh_no_candidate: %lu\n",
		   mz->window_internal_refresh_no_candidate);
	seq_printf(m, "    window_internal_refresh_budget_exhausted: %lu\n",
		   mz->window_internal_refresh_budget_exhausted);
	seq_printf(m, "    window_internal_refresh_internal_failure: %lu\n",
		   mz->window_internal_refresh_internal_failure);
	seq_printf(m, "    window_refresh_eventlog_complete: %lu\n",
		   mz->window_refresh_eventlog_complete);
	seq_printf(m, "    window_refresh_eventlog_incomplete: %lu\n",
		   mz->window_refresh_eventlog_incomplete);
	seq_printf(m, "    window_hygiene_attempts: %lu\n",
		   mz->window_hygiene_attempts);
	seq_printf(m, "    window_hygiene_scan_pageblocks: %lu\n",
		   mz->window_hygiene_scan_pageblocks);
	seq_printf(m, "    window_hygiene_seen_movable_clean: %lu\n",
		   mz->window_hygiene_seen_movable_clean);
	seq_printf(m, "    window_hygiene_seen_hybrid: %lu\n",
		   mz->window_hygiene_seen_hybrid);
	seq_printf(m, "    window_hygiene_seen_unmovable: %lu\n",
		   mz->window_hygiene_seen_unmovable);
	seq_printf(m, "    window_hygiene_seen_free: %lu\n",
		   mz->window_hygiene_seen_free);
	seq_printf(m, "    window_hygiene_movable_pages_seen: %lu\n",
		   mz->window_hygiene_movable_pages_seen);
	seq_printf(m, "    window_hygiene_migrate_attempted: %lu\n",
		   mz->window_hygiene_migrate_attempted);
	seq_printf(m, "    window_hygiene_migrate_success: %lu\n",
		   mz->window_hygiene_migrate_success);
	seq_printf(m, "    window_hygiene_migrate_failed: %lu\n",
		   mz->window_hygiene_migrate_failed);
	seq_printf(m, "    window_hygiene_target_not_found: %lu\n",
		   mz->window_hygiene_target_not_found);
	seq_printf(m, "    window_hygiene_skipped_pinned_or_unsafe: %lu\n",
		   mz->window_hygiene_skipped_pinned_or_unsafe);
	seq_printf(m, "    window_hygiene_skipped_budget_exhausted: %lu\n",
		   mz->window_hygiene_skipped_budget_exhausted);
	seq_printf(m, "    window_hygiene_pageblock_drained: %lu\n",
		   mz->window_hygiene_pageblock_drained);
	seq_printf(m, "    window_hygiene_pageblock_reprotected: %lu\n",
		   mz->window_hygiene_pageblock_reprotected);
	seq_printf(m, "    window_hygiene_pageblock_still_polluted: %lu\n",
		   mz->window_hygiene_pageblock_still_polluted);
	seq_printf(m, "    hygiene_enable_attempted: %lu\n",
		   mz->hygiene_enable_attempted);
	seq_printf(m, "    hygiene_enable_success: %lu\n",
		   mz->hygiene_enable_success);
	seq_printf(m, "    hygiene_disable_attempted: %lu\n",
		   mz->hygiene_disable_attempted);
	seq_printf(m, "    hygiene_disable_success: %lu\n",
		   mz->hygiene_disable_success);
	seq_printf(m, "    hygiene_default_off_confirmed: %lu\n",
		   mz->hygiene_default_off_confirmed);
	seq_printf(m, "    hygiene_epoch: %lu\n", mz->hygiene_epoch);
	seq_printf(m, "    hygiene_epoch_reset_attempted: %lu\n",
		   mz->hygiene_epoch_reset_attempted);
	seq_printf(m, "    hygiene_epoch_reset_success: %lu\n",
		   mz->hygiene_epoch_reset_success);
	seq_printf(m, "    hygiene_budget_exhausted: %lu\n",
		   mz->hygiene_budget_exhausted);
	seq_printf(m, "    hygiene_internal_failure: %lu\n",
		   mz->hygiene_internal_failure);
	seq_printf(m, "    hygiene_eventlog_complete: %lu\n",
		   mz->hygiene_eventlog_complete);
	seq_printf(m, "    hygiene_eventlog_incomplete: %lu\n",
		   mz->hygiene_eventlog_incomplete);
	seq_printf(m, "    hygiene_eventlog_summary_mismatch: %lu\n",
		   mz->hygiene_eventlog_summary_mismatch);
	seq_printf(m, "    hygiene_concurrent_stress_started: %lu\n",
		   mz->hygiene_concurrent_stress_started);
	seq_printf(m, "    hygiene_concurrent_stress_rc: %ld\n",
		   mz->hygiene_concurrent_stress_rc);
	seq_printf(m, "    hygiene_concurrent_stress_active: %d\n",
		   mz->hygiene_concurrent_stress_active);
	seq_printf(m, "    hygiene_cycles_attempted_under_stress: %lu\n",
		   mz->hygiene_cycles_attempted_under_stress);
	seq_printf(m, "    hygiene_cycles_success_under_stress: %lu\n",
		   mz->hygiene_cycles_success_under_stress);
	seq_printf(m, "    hygiene_expected_bypass_under_stress: %lu\n",
		   mz->hygiene_expected_bypass_under_stress);
	seq_printf(m, "    hygiene_internal_failure_under_stress: %lu\n",
		   mz->hygiene_internal_failure_under_stress);
	seq_printf(m, "    hygiene_movable_inside_blocked_under_stress: %lu\n",
		   mz->hygiene_movable_inside_blocked_under_stress);
	seq_printf(m, "    hygiene_outside_retry_success_under_stress: %lu\n",
		   mz->hygiene_outside_retry_success_under_stress);
	seq_printf(m, "    boundary_evac_success_under_stress: %lu\n",
		   mz->boundary_evac_success_under_stress);
	seq_printf(m, "    normal_shrink_success_under_stress: %lu\n",
		   mz->normal_shrink_success_under_stress);
	seq_printf(m, "    hygiene_eventlog_drops_under_stress: %lu\n",
		   mz->hygiene_eventlog_drops_under_stress);
	seq_printf(m, "    hygiene_left_isolated_under_stress: %lu\n",
		   mz->hygiene_left_isolated_under_stress);
	seq_printf(m, "    hygiene_wrong_boundary_shrink_under_stress: %lu\n",
		   mz->hygiene_wrong_boundary_shrink_under_stress);
	seq_puts(m, "  movable_scheduler:\n");
#define MADOKI_SCHED_COUNTER(_name)					\
	seq_printf(m, "    " #_name ": %lu\n", mz->_name)
#define MADOKI_SCHED_LONG(_name)					\
	seq_printf(m, "    " #_name ": %ld\n", mz->_name)
#define MADOKI_SCHED_BOOL(_name)					\
	seq_printf(m, "    " #_name ": %d\n", mz->_name ? 1 : 0)
	MADOKI_SCHED_COUNTER(movable_scheduler_schema_version);
	MADOKI_SCHED_COUNTER(movable_scheduler_default_off_confirmed);
	MADOKI_SCHED_COUNTER(movable_scheduler_enable_attempted);
	MADOKI_SCHED_COUNTER(movable_scheduler_enable_success);
	MADOKI_SCHED_COUNTER(movable_scheduler_disable_attempted);
	MADOKI_SCHED_COUNTER(movable_scheduler_disable_success);
	MADOKI_SCHED_COUNTER(movable_scheduler_quiesce_attempted);
	MADOKI_SCHED_COUNTER(movable_scheduler_quiesce_success);
	MADOKI_SCHED_COUNTER(movable_scheduler_quiesce_waited);
	MADOKI_SCHED_COUNTER(movable_scheduler_quiesce_timeout);
	MADOKI_SCHED_COUNTER(movable_scheduler_quiesce_left_isolated_pages);
	MADOKI_SCHED_COUNTER(movable_scheduler_epoch);
	MADOKI_SCHED_COUNTER(movable_scheduler_epoch_reset_attempted);
	MADOKI_SCHED_COUNTER(movable_scheduler_epoch_reset_success);
	MADOKI_SCHED_COUNTER(movable_scheduler_epoch_reset_preserved_failures);
	MADOKI_SCHED_COUNTER(movable_scheduler_reenable_attempted);
	MADOKI_SCHED_COUNTER(movable_scheduler_reenable_success);
	MADOKI_SCHED_COUNTER(movable_scheduler_epoch_monotonic);
	MADOKI_SCHED_COUNTER(movable_scheduler_pending_work);
	MADOKI_SCHED_COUNTER(movable_scheduler_inflight);
	MADOKI_SCHED_COUNTER(movable_scheduler_disabled_no_new_cycles);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycles_after_disable);
	MADOKI_SCHED_COUNTER(movable_scheduler_default_off_violation);
	MADOKI_SCHED_COUNTER(movable_scheduler_final_disabled_confirmed);
	MADOKI_SCHED_COUNTER(movable_scheduler_final_no_pending_work);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_attempted);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_success);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_expected_refusal);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_no_candidate_expected);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_budget_exhausted_expected);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_failed_internal);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_retried);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_retry_success);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_stale_expected);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_wrong_boundary_refused);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_repollution_refused);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_no_safe_destination_expected);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_max_cycles_hit);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_max_pages_hit);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_runtime_budget_hit);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_busy_loop_guard_hit);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_duplicate_rejected);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_replay_rejected);
	MADOKI_SCHED_COUNTER(movable_scheduler_cycle_reentrant_rejected);
	MADOKI_SCHED_COUNTER(scheduler_hygiene_candidates_seen);
	MADOKI_SCHED_COUNTER(scheduler_hygiene_inside_blocked);
	MADOKI_SCHED_COUNTER(scheduler_hygiene_outside_retry_success);
	MADOKI_SCHED_COUNTER(scheduler_hygiene_expected_bypass);
	MADOKI_SCHED_COUNTER(scheduler_boundary_evac_attempt);
	MADOKI_SCHED_COUNTER(scheduler_boundary_evac_success);
	MADOKI_SCHED_COUNTER(scheduler_boundary_evac_pages_migrated);
	MADOKI_SCHED_COUNTER(scheduler_boundary_evac_failed_internal);
	MADOKI_SCHED_COUNTER(scheduler_migration_cycle_success);
	MADOKI_SCHED_COUNTER(scheduler_migration_pages_succeeded);
	MADOKI_SCHED_COUNTER(scheduler_migration_pages_failed_internal);
	MADOKI_SCHED_COUNTER(scheduler_migration_left_isolated_pages);
	MADOKI_SCHED_COUNTER(scheduler_destlog_complete);
	MADOKI_SCHED_COUNTER(scheduler_destlog_bad_page_pb_semantics);
	MADOKI_SCHED_COUNTER(scheduler_destlog_bad_inside_window);
	MADOKI_SCHED_COUNTER(scheduler_destlog_bad_source_pb);
	MADOKI_SCHED_COUNTER(scheduler_destlog_bad_madoki_metadata);
	MADOKI_SCHED_COUNTER(scheduler_destlog_bad_selected_metadata);
	MADOKI_SCHED_COUNTER(scheduler_destlog_bad_consumed_supply);
	MADOKI_SCHED_COUNTER(scheduler_reclassification_attempt);
	MADOKI_SCHED_COUNTER(scheduler_reclassification_success);
	MADOKI_SCHED_COUNTER(scheduler_reclassification_failed_internal);
	MADOKI_SCHED_COUNTER(scheduler_normal_shrink_attempt);
	MADOKI_SCHED_COUNTER(scheduler_normal_shrink_success);
	MADOKI_SCHED_COUNTER(scheduler_normal_shrink_path_used);
	MADOKI_SCHED_COUNTER(scheduler_normal_shrink_wrong_boundary);
	MADOKI_SCHED_COUNTER(scheduler_normal_shrink_repolluted_boundary);
	MADOKI_SCHED_COUNTER(scheduler_normal_shrink_extent_update_failed);
	MADOKI_SCHED_COUNTER(scheduler_normal_shrink_stale_after_shrink);
	MADOKI_SCHED_COUNTER(scheduler_internal_refresh_attempt);
	MADOKI_SCHED_COUNTER(scheduler_internal_refresh_success);
	MADOKI_SCHED_COUNTER(scheduler_internal_refresh_no_candidate_expected);
	MADOKI_SCHED_COUNTER(scheduler_internal_refresh_internal_failure);
	MADOKI_SCHED_COUNTER(scheduler_internal_adopt_attempt);
	MADOKI_SCHED_COUNTER(scheduler_internal_adopt_success);
	MADOKI_SCHED_COUNTER(scheduler_internal_adopt_no_candidate_expected);
	MADOKI_SCHED_COUNTER(scheduler_internal_adopt_extent_inserted);
	MADOKI_SCHED_COUNTER(scheduler_internal_adopt_visible);
	MADOKI_SCHED_COUNTER(scheduler_internal_adopt_internal_failure);
	MADOKI_SCHED_COUNTER(scheduler_expand_avoided_by_internal_adopt);
	MADOKI_SCHED_COUNTER(scheduler_eventlog_schema_version);
	MADOKI_SCHED_COUNTER(scheduler_eventlog_events_written);
	MADOKI_SCHED_COUNTER(scheduler_eventlog_events_dropped);
	MADOKI_SCHED_COUNTER(scheduler_eventlog_overflow_seen);
	MADOKI_SCHED_COUNTER(scheduler_eventlog_bad_run_id);
	MADOKI_SCHED_COUNTER(scheduler_eventlog_bad_sequence);
	MADOKI_SCHED_COUNTER(scheduler_eventlog_missing_required_event);
	MADOKI_SCHED_COUNTER(scheduler_eventlog_summary_mismatch);
	MADOKI_SCHED_COUNTER(scheduler_eventlog_cycle_complete);
	MADOKI_SCHED_COUNTER(scheduler_eventlog_cycle_incomplete);
	MADOKI_SCHED_COUNTER(scheduler_eventlog_complete_for_success);
	MADOKI_SCHED_COUNTER(scheduler_eventlog_complete_for_refusal);
	MADOKI_SCHED_COUNTER(scheduler_eventlog_stress_gate_no_drops);
	MADOKI_SCHED_COUNTER(scheduler_summary_matches_counters);
	MADOKI_SCHED_COUNTER(scheduler_summary_mismatch);
	MADOKI_SCHED_COUNTER(scheduler_refusal_matrix_tested_total);
	MADOKI_SCHED_COUNTER(scheduler_refusal_no_candidate_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_stale_generation_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_wrong_boundary_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_duplicate_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_replay_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_reentrant_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_budget_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_no_safe_destination_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_emergency_allow_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_highatomic_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_cma_isolate_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_watermark_risk_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_consumed_supply_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_metadata_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_selected_metadata_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_immovable_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_live_movable_direct_shrink_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_repollution_tested);
	MADOKI_SCHED_COUNTER(scheduler_refusal_internal_failure);
	MADOKI_SCHED_COUNTER(scheduler_refusal_all_tested_check_pass);
	MADOKI_SCHED_COUNTER(scheduler_refusal_all_tested_stale_pass);
	MADOKI_SCHED_COUNTER(scheduler_refusal_all_tested_dmesg_zero);
	MADOKI_SCHED_COUNTER(scheduler_refusal_all_tested_left_isolated_zero);
	MADOKI_SCHED_COUNTER(scheduler_failed_legacy);
	MADOKI_SCHED_COUNTER(scheduler_failed_expected);
	MADOKI_SCHED_COUNTER(scheduler_failed_retryable);
	MADOKI_SCHED_COUNTER(scheduler_failed_internal);
	MADOKI_SCHED_COUNTER(scheduler_no_candidate_expected);
	MADOKI_SCHED_COUNTER(scheduler_no_destination_expected);
	MADOKI_SCHED_COUNTER(scheduler_retryable_stale_generation);
	MADOKI_SCHED_COUNTER(scheduler_retryable_repollution);
	MADOKI_SCHED_COUNTER(scheduler_legacy_failed_counter_documented);
	MADOKI_SCHED_COUNTER(scheduler_concurrent_stress_started);
	MADOKI_SCHED_LONG(scheduler_concurrent_stress_rc);
	MADOKI_SCHED_BOOL(scheduler_concurrent_stress_active);
	MADOKI_SCHED_COUNTER(scheduler_cycles_attempted_under_stress);
	MADOKI_SCHED_COUNTER(scheduler_cycles_success_under_stress);
	MADOKI_SCHED_COUNTER(scheduler_internal_failure_under_stress);
	MADOKI_SCHED_COUNTER(scheduler_left_isolated_under_stress);
	MADOKI_SCHED_COUNTER(scheduler_wrong_boundary_shrink_under_stress);
#undef MADOKI_SCHED_BOOL
#undef MADOKI_SCHED_LONG
#undef MADOKI_SCHED_COUNTER
	seq_puts(m, "  movable_pressure:\n");
#define MADOKI_PRESSURE_COUNTER(_name)					\
	seq_printf(m, "    " #_name ": %lu\n", mz->_name)
#define MADOKI_PRESSURE_BOOL(_name)					\
	seq_printf(m, "    " #_name ": %d\n", mz->_name ? 1 : 0)
	MADOKI_PRESSURE_COUNTER(pressure_schema_version);
	MADOKI_PRESSURE_COUNTER(pressure_default_off_confirmed);
	MADOKI_PRESSURE_COUNTER(pressure_default_off_suppressed);
	MADOKI_PRESSURE_COUNTER(pressure_default_off_violation);
	MADOKI_PRESSURE_COUNTER(pressure_pending_signals);
	MADOKI_PRESSURE_COUNTER(pressure_queued_work);
	MADOKI_PRESSURE_COUNTER(pressure_inflight_signal);
	MADOKI_PRESSURE_COUNTER(pressure_final_disabled_confirmed);
	MADOKI_PRESSURE_COUNTER(pressure_final_no_pending_work);
	MADOKI_PRESSURE_COUNTER(pressure_epoch);
	MADOKI_PRESSURE_COUNTER(pressure_epoch_reset_attempted);
	MADOKI_PRESSURE_COUNTER(pressure_epoch_reset_success);
	MADOKI_PRESSURE_COUNTER(pressure_epoch_reset_preserved_failures);
	MADOKI_PRESSURE_COUNTER(pressure_quiesce_attempted);
	MADOKI_PRESSURE_COUNTER(pressure_quiesce_success);
	MADOKI_PRESSURE_COUNTER(pressure_quiesce_timeout);
	MADOKI_PRESSURE_COUNTER(pressure_signal_observed_total);
	MADOKI_PRESSURE_COUNTER(pressure_observe_only_signals);
	MADOKI_PRESSURE_COUNTER(pressure_observe_only_would_schedule);
	MADOKI_PRESSURE_COUNTER(pressure_observe_only_scheduler_queued);
	MADOKI_PRESSURE_COUNTER(pressure_observe_only_migration_attempted);
	MADOKI_PRESSURE_COUNTER(pressure_observe_only_evac_attempted);
	MADOKI_PRESSURE_COUNTER(pressure_observe_only_reclassification_attempted);
	MADOKI_PRESSURE_COUNTER(pressure_observe_only_normal_shrink_attempted);
	MADOKI_PRESSURE_COUNTER(pressure_observe_only_extent_mutation);
	MADOKI_PRESSURE_COUNTER(pressure_observe_only_no_mutation_confirmed);
	MADOKI_PRESSURE_COUNTER(pressure_execute_disabled_suppressed);
	MADOKI_PRESSURE_COUNTER(pressure_scheduler_queue_attempted);
	MADOKI_PRESSURE_COUNTER(pressure_scheduler_queue_success);
	MADOKI_PRESSURE_COUNTER(pressure_scheduler_queue_coalesced);
	MADOKI_PRESSURE_COUNTER(pressure_scheduler_queue_deduped);
	MADOKI_PRESSURE_COUNTER(pressure_scheduler_queue_rate_limited_expected);
	MADOKI_PRESSURE_COUNTER(pressure_scheduler_queue_depth_max);
	MADOKI_PRESSURE_COUNTER(pressure_scheduler_queue_overflow);
	MADOKI_PRESSURE_COUNTER(pressure_scheduler_queue_failed_internal);
	MADOKI_PRESSURE_COUNTER(pressure_scheduler_cycle_attempted);
	MADOKI_PRESSURE_COUNTER(pressure_scheduler_cycle_success);
	MADOKI_PRESSURE_COUNTER(pressure_scheduler_cycle_expected_refusal);
	MADOKI_PRESSURE_COUNTER(pressure_scheduler_cycle_no_candidate_expected);
	MADOKI_PRESSURE_COUNTER(pressure_scheduler_cycle_failed_internal);
	MADOKI_PRESSURE_COUNTER(pressure_scheduler_cycles_after_disable);
	MADOKI_PRESSURE_COUNTER(pressure_boundary_evac_attempt);
	MADOKI_PRESSURE_COUNTER(pressure_boundary_evac_success);
	MADOKI_PRESSURE_COUNTER(pressure_boundary_evac_pages_migrated);
	MADOKI_PRESSURE_COUNTER(pressure_migration_cycle_success);
	MADOKI_PRESSURE_COUNTER(pressure_migration_pages_succeeded);
	MADOKI_PRESSURE_COUNTER(pressure_migration_pages_failed_internal);
	MADOKI_PRESSURE_COUNTER(pressure_migration_left_isolated_pages);
	MADOKI_PRESSURE_COUNTER(pressure_destlog_complete);
	MADOKI_PRESSURE_COUNTER(pressure_destlog_bad_inside_window);
	MADOKI_PRESSURE_COUNTER(pressure_destlog_bad_source_pb);
	MADOKI_PRESSURE_COUNTER(pressure_destlog_bad_metadata);
	MADOKI_PRESSURE_COUNTER(pressure_destlog_bad_selected_metadata);
	MADOKI_PRESSURE_COUNTER(pressure_destlog_bad_consumed_supply);
	MADOKI_PRESSURE_COUNTER(pressure_reclassification_success);
	MADOKI_PRESSURE_COUNTER(pressure_normal_shrink_success);
	MADOKI_PRESSURE_COUNTER(pressure_normal_shrink_path_used);
	MADOKI_PRESSURE_COUNTER(pressure_normal_shrink_wrong_boundary);
	MADOKI_PRESSURE_COUNTER(pressure_normal_shrink_repolluted_boundary);
	MADOKI_PRESSURE_COUNTER(pressure_normal_shrink_stale_after_shrink);
	MADOKI_PRESSURE_COUNTER(pressure_eventlog_events_written);
	MADOKI_PRESSURE_COUNTER(pressure_eventlog_events_dropped);
	MADOKI_PRESSURE_COUNTER(pressure_eventlog_overflow_seen);
	MADOKI_PRESSURE_COUNTER(pressure_eventlog_bad_run_id);
	MADOKI_PRESSURE_COUNTER(pressure_eventlog_bad_sequence);
	MADOKI_PRESSURE_COUNTER(pressure_eventlog_missing_required_event);
	MADOKI_PRESSURE_COUNTER(pressure_eventlog_summary_mismatch);
	MADOKI_PRESSURE_COUNTER(pressure_eventlog_signal_complete);
	MADOKI_PRESSURE_COUNTER(pressure_signal_incomplete);
	seq_printf(m, "    pressure_next_signal_id: %llu\n",
		   (unsigned long long)mz->pressure_next_signal_id);
	seq_printf(m, "    pressure_last_signal_id: %llu\n",
		   (unsigned long long)mz->pressure_last_signal_id);
	MADOKI_PRESSURE_COUNTER(pressure_last_stamp);
	MADOKI_PRESSURE_COUNTER(pressure_last_queue_jiffies);
	MADOKI_PRESSURE_COUNTER(pressure_last_window_generation);
	seq_printf(m, "    pressure_last_source_class: %u\n",
		   mz->pressure_last_source_class);
	seq_printf(m, "    pressure_last_old_right: %u\n",
		   mz->pressure_last_old_right);
	seq_printf(m, "    pressure_last_new_right: %u\n",
		   mz->pressure_last_new_right);
	MADOKI_PRESSURE_BOOL(pressure_last_observe_only);
	MADOKI_PRESSURE_BOOL(pressure_last_execute_mode);
		MADOKI_PRESSURE_BOOL(pressure_last_would_schedule);
		MADOKI_PRESSURE_BOOL(pressure_last_queued);
#undef MADOKI_PRESSURE_BOOL
#undef MADOKI_PRESSURE_COUNTER
		seq_puts(m, "  unmovable_pressure:\n");
#define MADOKI_UPRESSURE_COUNTER(_name)				\
		seq_printf(m, "    " #_name ": %lu\n", mz->_name)
#define MADOKI_UPRESSURE_BOOL(_name)				\
		seq_printf(m, "    " #_name ": %d\n", mz->_name ? 1 : 0)
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_schema_version);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_default_off_confirmed);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_default_off_suppressed);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_default_off_violation);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_pending_signals);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_queued_work);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_inflight_signal);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_final_disabled_confirmed);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_final_no_pending_work);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_epoch);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_epoch_reset_attempted);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_epoch_reset_success);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_epoch_reset_preserved_failures);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_quiesce_attempted);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_quiesce_success);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_signal_observed_total);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_observe_only_signals);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_observe_only_would_schedule);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_observe_only_no_mutation_confirmed);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_observe_only_worker_queued);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_observe_only_migration_attempted);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_observe_only_pending_recorded);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_observe_only_bounds_mutation);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_execute_disabled_suppressed);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_queue_attempted);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_queue_success);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_queue_coalesced);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_queue_deduped);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_queue_rate_limited_expected);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_queue_depth_max);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_queue_overflow);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_queue_failed_internal);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_skip_order);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_skip_context);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_skip_no_window);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_worker_cycle_attempted);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_worker_cycle_success);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_worker_cycle_no_candidate_expected);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_worker_cycle_failed_internal);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_worker_cycles_after_disable);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_worker_prepare_attempted);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_worker_prepare_success);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_worker_drain_attempted);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_worker_drain_success);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_worker_pending_recorded);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_worker_pending_live_refused);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_eventlog_schema_version);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_eventlog_events_written);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_eventlog_events_dropped);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_eventlog_overflow_seen);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_eventlog_bad_sequence);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_eventlog_missing_required_event);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_eventlog_summary_mismatch);
		seq_printf(m, "    unmovable_pressure_eventlog_next_seq: %llu\n",
			   (unsigned long long)mz->unmovable_pressure_eventlog_next_seq);
		seq_printf(m, "    unmovable_pressure_eventlog_count: %u\n",
			   mz->unmovable_pressure_eventlog_count);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_pending_cleared);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_claim_seen);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_claim_matched);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_claim_selected);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_claim_success);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_claim_lost);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_claim_order_mismatch);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_claim_expired);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_claim_generation_lost);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_claim_reprotect_attempted);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_claim_reprotect_success);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_internal_failure);
		seq_printf(m, "    unmovable_pressure_next_signal_id: %llu\n",
			   (unsigned long long)mz->unmovable_pressure_next_signal_id);
		seq_printf(m, "    unmovable_pressure_last_signal_id: %llu\n",
			   (unsigned long long)mz->unmovable_pressure_last_signal_id);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_last_stamp);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_last_queue_jiffies);
		MADOKI_UPRESSURE_COUNTER(unmovable_pressure_last_window_generation);
		seq_printf(m, "    unmovable_pressure_last_source_class: %u\n",
			   mz->unmovable_pressure_last_source_class);
		seq_printf(m, "    unmovable_pressure_last_order: %u\n",
			   mz->unmovable_pressure_last_order);
		seq_printf(m, "    unmovable_pressure_last_old_left: %u\n",
			   mz->unmovable_pressure_last_old_left);
		seq_printf(m, "    unmovable_pressure_last_old_right: %u\n",
			   mz->unmovable_pressure_last_old_right);
		seq_printf(m, "    unmovable_pressure_last_pending_pb: %u\n",
			   mz->unmovable_pressure_last_pending_pb);
		MADOKI_UPRESSURE_BOOL(unmovable_pressure_last_observe_only);
		MADOKI_UPRESSURE_BOOL(unmovable_pressure_last_execute_mode);
		MADOKI_UPRESSURE_BOOL(unmovable_pressure_last_would_schedule);
		MADOKI_UPRESSURE_BOOL(unmovable_pressure_last_queued);
#undef MADOKI_UPRESSURE_BOOL
#undef MADOKI_UPRESSURE_COUNTER
		seq_printf(m, "    window_movable_scan_cursor_pfn: %lu\n",
			   mz->window_movable_scan_cursor_pfn);
	seq_puts(m, "  dryrun:\n");
	seq_printf(m, "    enabled: %d\n", READ_ONCE(madoki_dryrun_enabled));
	seq_printf(m, "    requests: %lu\n", mz->dryrun_requests);
	seq_printf(m, "    unmovable_requests: %lu\n",
		   mz->dryrun_unmovable_requests);
	seq_printf(m, "    skipped_disabled: %lu\n",
		   mz->dryrun_skipped_disabled);
	seq_printf(m, "    skipped_unmanaged_zone: %lu\n",
		   mz->dryrun_skipped_unmanaged_zone);
	seq_printf(m, "    skipped_dirty: %lu\n", mz->dryrun_skipped_dirty);
	seq_printf(m, "    skipped_order: %lu\n", mz->dryrun_skipped_order);
	seq_printf(m, "    found: %lu\n", mz->dryrun_found);
	seq_printf(m, "    not_found: %lu\n", mz->dryrun_not_found);
	seq_printf(m, "    errors: %lu\n", mz->dryrun_errors);
	seq_putc(m, '\n');
}

static void madoki_debug_collect_unmanaged_totals(struct madoki_debug_counter_totals *totals)
{
	pg_data_t *pgdat;

	memset(totals, 0, sizeof(*totals));
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (madoki_managed_zone(zone))
				continue;

			spin_lock_irqsave(mz->lock, flags);
			totals->dma_zone_skips += mz->bypass_dma_zone_skips;
			totals->dma32_zone_skips += mz->bypass_dma32_zone_skips;
			totals->fallback_filter_bypassed_unmanaged_zone +=
				mz->fallback_filter_bypassed_unmanaged_zone;
			totals->rmqueue_fallback_unmanaged_zone +=
				mz->rmqueue_fallback_unmanaged_zone;
			totals->rmqueue_fallback_dma_skipped +=
				mz->rmqueue_fallback_dma_skipped;
			totals->rmqueue_fallback_dma32_skipped +=
				mz->rmqueue_fallback_dma32_skipped;
			totals->fallback_candidate_unmanaged_zone_seen +=
				mz->fallback_candidate_unmanaged_zone_seen;
			totals->window_bestfit_skipped_unmanaged_zone +=
				mz->window_bestfit_skipped_unmanaged_zone;
			totals->window_bestfit_pre_reject_invalid_zone +=
				mz->window_bestfit_pre_reject_invalid_zone;
			totals->window_pageblock_guard_would_skip_unmanaged_zone +=
				mz->window_pageblock_guard_would_skip_unmanaged_zone;
			totals->window_pageblock_guard_reprotect_skipped_unmanaged_zone +=
				mz->window_pageblock_guard_reprotect_skipped_unmanaged_zone;
			totals->window_movable_alloc_zone_unmanaged_ignored +=
				mz->window_movable_alloc_zone_unmanaged_ignored;
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
}

static int madoki_counters_show(struct seq_file *m, void *unused)
{
	struct madoki_debug_counter_totals totals;

	madoki_debug_collect_unmanaged_totals(&totals);
	seq_printf(m, "Madoki counters: dryrun=%d",
		   READ_ONCE(madoki_dryrun_enabled));
	seq_printf(m, " pre_fallback_evac=%d",
		   READ_ONCE(madoki_pre_fallback_evac_enabled));
	seq_printf(m, " bulk_refill=%d", READ_ONCE(madoki_bulk_refill_enabled));
	seq_printf(m, " window_expand=%d",
		   READ_ONCE(madoki_window_expand_enabled));
	seq_printf(m, " window_expand_direct_boundary=%d",
		   READ_ONCE(madoki_window_expand_direct_boundary_enabled));
	seq_printf(m, " window_expand_trigger_phase=%u",
		   READ_ONCE(madoki_window_expand_trigger_phase));
	seq_printf(m, " fallback_filter=%d",
		   READ_ONCE(madoki_fallback_filter_enabled));
	seq_printf(m, " fallback_filter_validate_first=%d",
		   READ_ONCE(madoki_fallback_filter_validate_first_enabled));
	seq_printf(m, " window_bestfit=%d",
		   READ_ONCE(madoki_window_bestfit_enabled));
	seq_printf(m, " window_bestfit_pcp_refill=%d",
		   READ_ONCE(madoki_window_bestfit_pcp_refill_enabled));
	seq_printf(m, " window_unmovable_prefer=%d",
		   READ_ONCE(madoki_window_unmovable_prefer_enabled));
	seq_printf(m, " source_attribution=%d",
		   READ_ONCE(madoki_source_attribution_enabled));
	seq_printf(m, " window_movable_exclude=%d",
		   READ_ONCE(madoki_window_movable_exclude_enabled));
	seq_printf(m, " window_pageblock_guard=%d",
		   READ_ONCE(madoki_window_pageblock_guard_enabled));
	seq_printf(m, " window_movable_evict=%d",
		   READ_ONCE(madoki_window_movable_evict_enabled));
	seq_printf(m, " window_movable_evict_dryrun=%d",
		   READ_ONCE(madoki_window_movable_evict_dryrun));
	seq_printf(m, " window_expand_boundary_prepare=%d",
		   READ_ONCE(madoki_window_expand_boundary_prepare_enabled));
	seq_printf(m, " window_expand_boundary_drain=%d",
		   READ_ONCE(madoki_window_expand_boundary_drain_enabled));
	seq_printf(m, " window_expand_boundary_thp_drain=%d",
		   READ_ONCE(madoki_window_expand_boundary_thp_drain_enabled));
	seq_printf(m, " window_movable_evict_budget_pages=%u",
		   READ_ONCE(madoki_window_movable_evict_budget_pages));
	seq_printf(m, " window_internal_refresh_scan_budget_pageblocks=%u",
		   READ_ONCE(madoki_window_internal_refresh_scan_budget_pageblocks));
	seq_printf(m, " window_internal_refresh_adopt_budget_pageblocks=%u",
		   READ_ONCE(madoki_window_internal_refresh_adopt_budget_pageblocks));
	seq_printf(m, " window_purity_audit_enabled=%d",
		   READ_ONCE(madoki_window_purity_audit_enabled));
	seq_printf(m, " window_purity_audit_start_pb=%u",
		   READ_ONCE(madoki_window_purity_audit_start_pb));
	seq_printf(m, " window_purity_audit_pageblocks=%u",
		   READ_ONCE(madoki_window_purity_audit_pageblocks));
	seq_printf(m, " movable_scheduler_enabled=%d",
		   READ_ONCE(madoki_movable_scheduler_enabled));
	seq_printf(m, " movable_scheduler_max_cycles=%u",
		   READ_ONCE(madoki_movable_scheduler_max_cycles));
	seq_printf(m, " movable_scheduler_max_pages_per_cycle=%u",
		   READ_ONCE(madoki_movable_scheduler_max_pages_per_cycle));
	seq_printf(m, " movable_scheduler_max_runtime_ms=%u",
		   READ_ONCE(madoki_movable_scheduler_max_runtime_ms));
	seq_printf(m, " movable_scheduler_interval_ms=%u",
		   READ_ONCE(madoki_movable_scheduler_interval_ms));
	seq_printf(m, " movable_scheduler_retry_budget=%u",
		   READ_ONCE(madoki_movable_scheduler_retry_budget));
	seq_printf(m,
		   " window_movable_evict_batch_pages=%u phase=4B+72B1+71C10\n",
		   READ_ONCE(madoki_window_movable_evict_batch_pages));
	seq_puts(m, "global_bypass:\n");
	seq_printf(m, "  dma_zone_skips: %lu\n", totals.dma_zone_skips);
	seq_printf(m, "  dma32_zone_skips: %lu\n", totals.dma32_zone_skips);
	seq_printf(m, "  fallback_filter_bypassed_unmanaged_zone: %lu\n",
		   totals.fallback_filter_bypassed_unmanaged_zone);
	seq_printf(m, "  rmqueue_fallback_unmanaged_zone: %lu\n",
		   totals.rmqueue_fallback_unmanaged_zone);
	seq_printf(m, "  rmqueue_fallback_dma_skipped: %lu\n",
		   totals.rmqueue_fallback_dma_skipped);
	seq_printf(m, "  rmqueue_fallback_dma32_skipped: %lu\n",
		   totals.rmqueue_fallback_dma32_skipped);
	seq_printf(m, "  fallback_candidate_unmanaged_zone_seen: %lu\n",
		   totals.fallback_candidate_unmanaged_zone_seen);
	seq_printf(m, "  window_bestfit_skipped_unmanaged_zone: %lu\n",
		   totals.window_bestfit_skipped_unmanaged_zone);
	seq_printf(m, "  window_bestfit_pre_reject_invalid_zone: %lu\n",
		   totals.window_bestfit_pre_reject_invalid_zone);
	seq_printf(m, "  window_pageblock_guard_would_skip_unmanaged_zone: %lu\n",
		   totals.window_pageblock_guard_would_skip_unmanaged_zone);
	seq_printf(m, "  window_pageblock_guard_reprotect_skipped_unmanaged_zone: %lu\n",
		   totals.window_pageblock_guard_reprotect_skipped_unmanaged_zone);
	seq_printf(m, "  window_movable_alloc_zone_unmanaged_ignored: %lu\n",
		   totals.window_movable_alloc_zone_unmanaged_ignored);
	madoki_debug_walk_zones(m, madoki_counters_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_counters);

static void
madoki_boundary_worker_events_show_zone(struct seq_file *m, pg_data_t *pgdat,
					struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	unsigned long capacity, high_watermark, written, dropped;
	unsigned long bad_run_id, bad_sequence;
	u64 epoch;
	u32 count, i;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	count = min_t(u32, mz->boundary_eventlog_count,
		      MADOKI_BOUNDARY_WORKER_EVENTLOG_SLOTS);
	capacity = mz->boundary_eventlog_capacity;
	high_watermark = mz->boundary_eventlog_high_watermark;
	epoch = mz->boundary_eventlog_epoch;
	written = mz->boundary_eventlog_events_written;
	dropped = mz->boundary_eventlog_events_dropped;
	bad_run_id = mz->boundary_eventlog_bad_run_id;
	bad_sequence = mz->boundary_eventlog_bad_sequence;
	spin_unlock_irqrestore(mz->lock, flags);

	seq_printf(m, "Node %d, zone %s worker_events count=%u capacity=%lu high_watermark=%lu epoch=%llu written=%lu dropped=%lu bad_run_id=%lu bad_sequence=%lu\n",
		   pgdat->node_id, zone->name, count, capacity,
		   high_watermark, (unsigned long long)epoch, written, dropped,
		   bad_run_id, bad_sequence);
	for (i = 0; i < count; i++) {
		struct madoki_boundary_worker_event event;
		const struct madoki_boundary_worker_event *e = &event;
		bool valid = false;

		spin_lock_irqsave(mz->lock, flags);
		if (mz->boundary_eventlog_epoch == epoch &&
		    i < mz->boundary_eventlog_count) {
			event = mz->boundary_eventlog[i];
			valid = event.eventlog_epoch == epoch;
		}
		spin_unlock_irqrestore(mz->lock, flags);
		if (!valid) {
			seq_printf(m, "  index=%u skipped=concurrent_overwrite_or_reset\n",
				   i);
			continue;
		}

		seq_printf(m,
				   "  run_id=%llu event_seq=%llu policy_candidate_id=%llu policy_discovery_run_id=%llu eventlog_epoch=%llu stamp=%lu event=%s state=%s old=[%u,%u] source_pb=%u current_right=%u new=[%u,%u] generation=%lu retry_count=%u guard_active=%u pages_scanned=%lu pages_movable=%lu pages_isolated=%lu pages_attempted=%lu pages_succeeded=%lu pages_failed=%lu left_isolated=%lu dest_last=%u dest_min=%u dest_max=%u accepted_dest_count=%lu accepted_dest_pages=%lu accepted_dest_pbs_seen=%lu accepted_dest_last=%u accepted_dest_min=%u accepted_dest_max=%u accepted_dest_all_outside_window=%lu accepted_dest_any_inside_window=%lu accepted_dest_any_source_pb=%lu accepted_dest_any_madoki_metadata=%lu accepted_dest_any_selected_metadata=%lu accepted_dest_any_consumed_supply=%lu accepted_dest_window=[%u,%u] accepted_dest_direction_left_count=%lu accepted_dest_direction_right_count=%lu accepted_dest_direction_mixed_count=%lu accepted_dest_direction_unknown_count=%lu policy_action=%s policy_score=%ld result=%d\n",
				   (unsigned long long)e->run_id,
				   (unsigned long long)e->event_seq,
				   (unsigned long long)e->policy_candidate_id,
				   (unsigned long long)e->policy_discovery_run_id,
				   (unsigned long long)e->eventlog_epoch,
			   e->stamp,
			   madoki_boundary_worker_event_name(e->event_type),
			   madoki_boundary_state_machine_name(e->state),
			   e->old_left, e->old_right, e->source_pb,
				   e->current_right_pb, e->new_left, e->new_right,
				   e->window_generation, e->retry_count,
				   e->guard_active ? 1 : 0, e->pages_scanned,
				   e->pages_movable, e->pages_isolated,
				   e->pages_attempted, e->pages_succeeded,
				   e->pages_failed, e->left_isolated,
				   e->dest_pb_last, e->dest_pb_min, e->dest_pb_max,
				   e->accepted_dest_count,
				   e->accepted_dest_pages,
				   e->accepted_dest_pbs_seen,
				   e->accepted_dest_pb_last,
				   e->accepted_dest_pb_min,
				   e->accepted_dest_pb_max,
				   e->accepted_dest_all_outside_window,
				   e->accepted_dest_any_inside_window,
				   e->accepted_dest_any_source_pb,
				   e->accepted_dest_any_madoki_metadata,
				   e->accepted_dest_any_selected_metadata,
				   e->accepted_dest_any_consumed_supply,
				   e->accepted_dest_window_left,
				   e->accepted_dest_window_right,
				   e->accepted_dest_direction_left_count,
				   e->accepted_dest_direction_right_count,
				   e->accepted_dest_direction_mixed_count,
				   e->accepted_dest_direction_unknown_count,
				   madoki_policy_candidate_action_name(e->policy_action),
				   e->policy_score,
				   e->result);
	}
}

static int madoki_boundary_worker_events_show(struct seq_file *m, void *unused)
{
	madoki_debug_walk_zones(m, madoki_boundary_worker_events_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_boundary_worker_events);

static void madoki_bounds_events_show_zone(struct seq_file *m, pg_data_t *pgdat,
					   struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	unsigned long dropped;
	u64 first_seq, next_seq;
	u32 count, i, start;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	count = min_t(u32, mz->bounds_eventlog_count,
		      MADOKI_BOUNDS_EVENT_SLOTS);
	next_seq = mz->bounds_eventlog_next_seq;
	dropped = mz->bounds_change_event_dropped;
	first_seq = count ? next_seq - count + 1 : 0;
	if (count == MADOKI_BOUNDS_EVENT_SLOTS)
		start = mz->bounds_eventlog_head;
	else
		start = 0;
	spin_unlock_irqrestore(mz->lock, flags);

	seq_printf(m, "Node %d, zone %s bounds_events count=%u capacity=%u next_seq=%llu dropped=%lu\n",
		   pgdat->node_id, zone->name, count,
		   MADOKI_BOUNDS_EVENT_SLOTS,
		   (unsigned long long)next_seq, dropped);
	for (i = 0; i < count; i++) {
		struct madoki_bounds_event event;
		const struct madoki_bounds_event *e = &event;
		u64 wanted = first_seq + i;
		u32 idx = (start + i) % MADOKI_BOUNDS_EVENT_SLOTS;
		bool valid = false;

		spin_lock_irqsave(mz->lock, flags);
		if (mz->bounds_eventlog[idx].seq == wanted) {
			event = mz->bounds_eventlog[idx];
			valid = true;
		}
		spin_unlock_irqrestore(mz->lock, flags);
		if (!valid) {
			seq_printf(m, "  seq=%llu skipped=concurrent_overwrite_or_reset\n",
				   (unsigned long long)wanted);
			continue;
		}

		seq_printf(m,
			   "  transaction_id=%llu seq=%llu stamp=%lu nid=%u zone_idx=%u reason=%s outcome=%s direction=%s old=[%u,%u] new=[%u,%u] gained=[%u,%u] gained2=[%u,%u] lost=[%u,%u] lost2=[%u,%u] pageblock_delta=%d anchor_before=[%u,%u] anchor_after=[%u,%u] generation=%lu->%lu cache_epoch=%lu->%lu cause_id=%llu cause_class=%u changed_unmovable=%u changed_hybrid=%u changed_movable_clean=%u changed_other=%u changed_summary_pageblocks=%u changed_summary_truncated=%u\n",
			   (unsigned long long)e->transaction_id,
			   (unsigned long long)e->seq,
			   e->stamp, e->nid, e->zone_idx,
			   madoki_bounds_reason_name(e->reason),
			   madoki_bounds_outcome_name(e->outcome),
			   madoki_bounds_direction_name(e->direction),
			   e->old_left, e->old_right, e->new_left, e->new_right,
			   e->gained_start, e->gained_end,
			   e->gained2_start, e->gained2_end,
			   e->lost_start, e->lost_end,
			   e->lost2_start, e->lost2_end,
			   e->pageblock_delta,
			   e->anchor_before_min, e->anchor_before_max,
			   e->anchor_after_min, e->anchor_after_max,
			   e->generation_before, e->generation_after,
			   e->cache_epoch_before, e->cache_epoch_after,
			   (unsigned long long)e->cause_id, e->cause_class,
			   e->changed_unmovable, e->changed_hybrid,
			   e->changed_movable_clean, e->changed_other,
			   e->changed_summary_pageblocks,
			   e->changed_summary_truncated);
	}
}

static int madoki_bounds_events_show(struct seq_file *m, void *unused)
{
	madoki_debug_walk_zones(m, madoki_bounds_events_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_bounds_events);

static void
madoki_boundary_worker_cycles_show_zone(struct seq_file *m, pg_data_t *pgdat,
					struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	unsigned long summaries;
	u64 epoch;
	u32 count, i, start;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	count = min_t(u32, mz->boundary_worker_cycle_count,
		      MADOKI_BOUNDARY_WORKER_CYCLE_SLOTS);
	summaries = mz->boundary_eventlog_per_cycle_summary_available;
	epoch = mz->boundary_eventlog_epoch;
	if (count == MADOKI_BOUNDARY_WORKER_CYCLE_SLOTS)
		start = mz->boundary_worker_cycle_head;
	else
		start = 0;
	spin_unlock_irqrestore(mz->lock, flags);

	seq_printf(m, "Node %d, zone %s worker_cycles count=%u capacity=%u summaries=%lu epoch=%llu\n",
		   pgdat->node_id, zone->name, count,
		   MADOKI_BOUNDARY_WORKER_CYCLE_SLOTS, summaries,
		   (unsigned long long)epoch);
	for (i = 0; i < count; i++) {
		struct madoki_boundary_worker_cycle_summary cycle;
		const struct madoki_boundary_worker_cycle_summary *c = &cycle;
		u32 idx = (start + i) %
			MADOKI_BOUNDARY_WORKER_CYCLE_SLOTS;
		bool valid = false;

		spin_lock_irqsave(mz->lock, flags);
		if (mz->boundary_eventlog_epoch == epoch) {
			cycle = mz->boundary_worker_cycles[idx];
			valid = cycle.eventlog_epoch == epoch;
		}
		spin_unlock_irqrestore(mz->lock, flags);
		if (!valid) {
			seq_printf(m, "  index=%u skipped=concurrent_overwrite_or_reset\n",
				   i);
			continue;
		}

			seq_printf(m,
				   "  cycle_id=%llu run_id=%llu policy_candidate_id=%llu policy_discovery_run_id=%llu eventlog_epoch=%llu source_pb=%u old=[%u,%u] new=[%u,%u] pages_attempted=%lu pages_succeeded=%lu pages_failed=%lu left_isolated=%lu dest_min=%u dest_max=%u dest_all_outside_window=%lu accepted_dest_count=%lu accepted_dest_pages=%lu accepted_dest_pbs_seen=%lu accepted_dest_last=%u accepted_dest_min=%u accepted_dest_max=%u accepted_dest_all_outside_window=%lu accepted_dest_any_inside_window=%lu accepted_dest_any_source_pb=%lu accepted_dest_any_madoki_metadata=%lu accepted_dest_any_selected_metadata=%lu accepted_dest_any_consumed_supply=%lu accepted_dest_window=[%u,%u] accepted_dest_direction_left_count=%lu accepted_dest_direction_right_count=%lu accepted_dest_direction_mixed_count=%lu accepted_dest_direction_unknown_count=%lu policy_action=%s policy_score=%ld policy_from_current_window=%u policy_from_planning_boundary=%u eventlog_complete=%u destlog_complete=%u removed_no_coverage=%lu removed_no_metadata=%lu removed_no_live_movable=%lu check_result=PASS stale_result=PASS result=%d\n",
				   (unsigned long long)c->cycle_id,
				   (unsigned long long)c->run_id,
				   (unsigned long long)c->policy_candidate_id,
				   (unsigned long long)c->policy_discovery_run_id,
				   (unsigned long long)c->eventlog_epoch,
				   c->source_pb,
			   c->old_left, c->old_right, c->new_left,
				   c->new_right, c->pages_attempted,
				   c->pages_succeeded, c->pages_failed,
				   c->left_isolated, c->dest_pb_min,
				   c->dest_pb_max, c->dest_all_outside_window,
				   c->accepted_dest_count,
				   c->accepted_dest_pages,
				   c->accepted_dest_pbs_seen,
				   c->accepted_dest_pb_last,
				   c->accepted_dest_pb_min,
				   c->accepted_dest_pb_max,
				   c->accepted_dest_all_outside_window,
				   c->accepted_dest_any_inside_window,
				   c->accepted_dest_any_source_pb,
				   c->accepted_dest_any_madoki_metadata,
				   c->accepted_dest_any_selected_metadata,
				   c->accepted_dest_any_consumed_supply,
				   c->accepted_dest_window_left,
				   c->accepted_dest_window_right,
				   c->accepted_dest_direction_left_count,
				   c->accepted_dest_direction_right_count,
				   c->accepted_dest_direction_mixed_count,
				   c->accepted_dest_direction_unknown_count,
				   madoki_policy_candidate_action_name(c->policy_action),
				   c->policy_score,
				   c->policy_from_current_window ? 1 : 0,
				   c->policy_from_planning_boundary ? 1 : 0,
				   c->eventlog_complete ? 1 : 0,
				   c->destlog_complete ? 1 : 0,
				   c->removed_no_coverage, c->removed_no_metadata,
				   c->removed_no_live_movable, c->result);
	}
}

static int madoki_boundary_worker_cycles_show(struct seq_file *m, void *unused)
{
	madoki_debug_walk_zones(m, madoki_boundary_worker_cycles_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_boundary_worker_cycles);

static void
madoki_policy_candidates_show_zone(struct seq_file *m, pg_data_t *pgdat,
				   struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	unsigned long emitted, attempted, success;
	u32 count, i, start;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	count = min_t(u32, mz->policy_candidate_count,
		      MADOKI_POLICY_CANDIDATE_SLOTS);
	emitted = mz->policy_candidate_records_emitted;
	attempted = mz->policy_candidate_discovery_attempted;
	success = mz->policy_candidate_discovery_success;
	if (count == MADOKI_POLICY_CANDIDATE_SLOTS)
		start = mz->policy_candidate_head;
	else
		start = 0;
	spin_unlock_irqrestore(mz->lock, flags);

	seq_printf(m, "Node %d, zone %s policy_candidates count=%u emitted=%lu discovery_attempted=%lu discovery_success=%lu\n",
		   pgdat->node_id, zone->name, count, emitted, attempted, success);
	for (i = 0; i < count; i++) {
		struct madoki_policy_candidate_record candidate;
		const struct madoki_policy_candidate_record *c = &candidate;
		u32 idx = (start + i) %
			MADOKI_POLICY_CANDIDATE_SLOTS;
		bool valid;

		spin_lock_irqsave(mz->lock, flags);
		candidate = mz->policy_candidates[idx];
		valid = candidate.candidate_id != 0;
		spin_unlock_irqrestore(mz->lock, flags);
		if (!valid) {
			seq_printf(m, "  index=%u skipped=concurrent_overwrite_or_reset\n",
				   i);
			continue;
		}

		seq_printf(m,
			   "  candidate_id=%llu discovery_run_id=%llu generation=%lu window=[%u,%u] source_pb=%u source_is_current_right=%u extent_covered=%u planning_boundary=%u class_free=%lu class_movable=%lu movable_pages=%lu immovable_pages=%lu unknown_pages=%lu metadata_pages=%lu consumed_supply_pages=%lu action=%s score=%ld reason=%s\n",
			   (unsigned long long)c->candidate_id,
			   (unsigned long long)c->discovery_run_id,
			   c->window_generation, c->window_left,
			   c->window_right, c->candidate_source_pb,
			   c->candidate_source_is_current_right ? 1 : 0,
			   c->candidate_extent_covered ? 1 : 0,
			   c->candidate_planning_boundary ? 1 : 0,
			   c->candidate_class_free,
			   c->candidate_class_movable,
			   c->candidate_class_movable_pages,
			   c->candidate_class_immovable_pages,
			   c->candidate_class_unknown_pages,
			   c->candidate_class_metadata_pages,
			   c->candidate_class_consumed_supply_pages,
			   madoki_policy_candidate_action_name(
				   c->candidate_policy_action),
			   c->candidate_score,
			   madoki_policy_candidate_reason_name(
				   c->candidate_reason));
	}
}

static int madoki_policy_candidates_show(struct seq_file *m, void *unused)
{
	madoki_debug_walk_zones(m, madoki_policy_candidates_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_policy_candidates);

static void madoki_boundary_drain_trace_print_residuals(struct seq_file *m,
							const char *label,
							const u32 *values)
{
	unsigned int i;

	seq_printf(m, "    %s:", label);
	for (i = 0; i < MADOKI_BOUNDARY_RESIDUAL_CLASSES; i++)
		seq_printf(m, " %s=%u", madoki_boundary_residual_name(i),
			   values[i]);
	seq_putc(m, '\n');
}

static void madoki_boundary_drain_trace_print_orders(struct seq_file *m,
						     const char *label,
						     const u32 *values)
{
	unsigned int i;

	seq_printf(m, "    %s:", label);
	for (i = 0; i < MADOKI_BOUNDARY_PREPARE_ORDER_SLOTS; i++)
		seq_printf(m, " order%u=%u", i, values[i]);
	seq_putc(m, '\n');
}

static void
madoki_boundary_drain_trace_show_zone(struct seq_file *m, pg_data_t *pgdat,
				      struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	u64 first, next;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	next = mz->window_expand_boundary_drain_trace_next;
	spin_unlock_irqrestore(mz->lock, flags);

	seq_printf(m, "Node %d, zone %s:\n", pgdat->node_id, zone->name);
	seq_printf(m, "  trace_next: %llu\n", (unsigned long long)next);
	if (!next) {
		seq_puts(m, "  entries: empty\n\n");
		return;
	}

	first = next > MADOKI_BOUNDARY_DRAIN_TRACE_SLOTS ?
		next - MADOKI_BOUNDARY_DRAIN_TRACE_SLOTS + 1 : 1;
	for (; first <= next; first++) {
		struct madoki_boundary_drain_trace_entry entry;
		const char *reason_name;
		unsigned int slot;

		slot = (unsigned int)(first - 1) %
		       MADOKI_BOUNDARY_DRAIN_TRACE_SLOTS;
		spin_lock_irqsave(mz->lock, flags);
		entry = mz->window_expand_boundary_drain_trace[slot];
		spin_unlock_irqrestore(mz->lock, flags);
		if (entry.attempt != first)
			continue;
		reason_name = madoki_boundary_drain_reason_name(entry.final_reason);

		seq_printf(m,
			   "  attempt=%llu pb=%u side=%s pfn=[%lu,%lu) reason=%s\n",
			   (unsigned long long)entry.attempt, entry.target_pb,
			   madoki_boundary_side_name(entry.side),
			   entry.start_pfn, entry.end_pfn, reason_name);
		seq_printf(m,
			   "    probe: left_pb=%u left_mt=%s left_reject=%s right_pb=%u right_mt=%s right_reject=%s\n",
			   entry.probe_left_pb,
			   madoki_debug_migratetype_name(entry.probe_left_mt),
			   madoki_expand_reject_name(entry.probe_left_reject),
			   entry.probe_right_pb,
			   madoki_debug_migratetype_name(entry.probe_right_mt),
			   madoki_expand_reject_name(entry.probe_right_reject));
		seq_printf(m,
			   "    mt_before=%d mt_after=%d free_before=%u free_after=%u movable_before=%u movable_after=%u\n",
			   entry.mt_before, entry.mt_after,
			   entry.free_before, entry.free_after,
			   entry.movable_before, entry.movable_after);
		seq_printf(m,
			   "    exact_buddy_before=%u exact_buddy_after=%u wrong_migratetype_before=%u wrong_migratetype_after=%u\n",
			   entry.exact_buddy_before,
			   entry.exact_buddy_after,
			   entry.wrong_migratetype_before,
			   entry.wrong_migratetype_after);
		seq_printf(m,
			   "    largest_order_before=%u largest_order_after=%u batches=%u target_excluded=%u target_inside_window_rejected=%u\n",
			   entry.largest_order_before,
			   entry.largest_order_after, entry.batches,
			   entry.target_excluded,
			   entry.target_inside_window_rejected);
		seq_printf(m,
			   "    migration_attempted=%u migration_success=%u migration_failed=%u putback=%u no_target=%u\n",
			   entry.migration_attempted,
			   entry.migration_success,
			   entry.migration_failed, entry.putback,
			   entry.no_target);
		seq_printf(m,
			   "    thp_seen=%u thp_full_pageblock=%u thp_action=%s thp_reject_reason=%s thp_migrate_success=%u thp_split_success=%u exact_buddy_after_thp_action=%u\n",
			   entry.thp_seen, entry.thp_full_pageblock,
			   madoki_boundary_thp_action_name(entry.thp_action),
			   madoki_boundary_thp_reject_name(entry.thp_reject_reason),
			   entry.thp_migrate_success,
			   entry.thp_split_success,
			   entry.exact_buddy_after_thp_action);
		madoki_boundary_drain_trace_print_residuals(m,
							    "residual_after_thp_action",
							    entry.residual_after_thp_action);
		madoki_boundary_drain_trace_print_residuals(m, "residual_before",
							    entry.residual_before);
		madoki_boundary_drain_trace_print_residuals(m, "residual_after",
							    entry.residual_after);
		madoki_boundary_drain_trace_print_orders(m, "order_before",
							 entry.order_before);
		madoki_boundary_drain_trace_print_orders(m, "order_after",
							 entry.order_after);
	}
	seq_putc(m, '\n');
}

static int madoki_boundary_drain_trace_show(struct seq_file *m, void *unused)
{
	madoki_debug_walk_zones(m, madoki_boundary_drain_trace_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_boundary_drain_trace);

static void madoki_extents_show_zone(struct seq_file *m, pg_data_t *pgdat,
					     struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_debug_tree_header header = {};
	unsigned long flags;
	u32 count, i, previous_start = 0;
	bool have_previous = false;
	int ret;

	if (!madoki_managed_zone(zone))
		return;

	ret = madoki_rebuild_intervals_if_dirty(mz);

	spin_lock_irqsave(mz->lock, flags);
	header.generation = mz->rebuild_seq;
	header.nr_intervals = mz->nr_intervals;
	count = header.nr_intervals;
	spin_unlock_irqrestore(mz->lock, flags);

	seq_printf(m, "Node %d, zone %s:\n", pgdat->node_id, zone->name);
	if (ret)
		seq_printf(m, "  rebuild_error: %d\n", ret);
	if (!count) {
		seq_puts(m, "  extents: empty\n\n");
		return;
	}

	for (i = 0; i < count; i++) {
		struct madoki_debug_interval_snapshot interval;

		if (!madoki_debug_tree_next_snapshot(mz, &header,
						     have_previous,
						     previous_start,
						     &interval)) {
			seq_puts(m, "  skipped=concurrent_tree_change\n");
			break;
		}
		seq_printf(m,
			   "  [pb_start=%u, pb_end=%u] len=%u start_pfn=%lu end_pfn=%lu flags=0x%lx\n",
			   interval.start_pb, interval.end_pb,
			   interval.nr_pageblocks, interval.start_pfn,
			   interval.end_pfn, interval.flags);
		previous_start = interval.start_pb;
		have_previous = true;
	}
	seq_putc(m, '\n');
}

static int madoki_extents_show(struct seq_file *m, void *unused)
{
	madoki_debug_walk_zones(m, madoki_extents_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_extents);

static void madoki_check_show_zone(struct seq_file *m, pg_data_t *pgdat,
				   struct zone *zone)
{
	struct madoki_debug_tree_check check;
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	u32 recorded_blocks, recorded_largest;
	bool pass, no_dma;
	int ret;

	if (!madoki_managed_zone(zone))
		return;

	ret = madoki_rebuild_intervals_if_dirty(mz);
	madoki_debug_check_tree(zone, mz, &check);

	spin_lock_irqsave(mz->lock, flags);
	no_dma = !madoki_debug_dma_zone(zone);
	pass = !ret && no_dma && madoki_debug_check_passed(&check);
	if (!pass)
		mz->tree_rb_check_failed++;
	recorded_blocks = mz->total_interval_pageblocks;
	recorded_largest = mz->max_interval_len;
	spin_unlock_irqrestore(mz->lock, flags);

	seq_printf(m, "Node %d, zone %s:\n", pgdat->node_id, zone->name);
	seq_printf(m, "  window_bounds: %s\n",
		   check.window_bounds_ok ? "PASS" : "FAIL");
	seq_printf(m, "  window_alignment: %s\n",
		   check.window_alignment_ok ? "PASS" : "FAIL");
	seq_printf(m, "  extents_in_window: %s errors=%u\n",
		   check.out_of_window_errors ? "FAIL" : "PASS",
		   check.out_of_window_errors);
	seq_printf(m, "  extent_order: %s errors=%u\n",
		   check.order_errors ? "FAIL" : "PASS", check.order_errors);
	seq_printf(m, "  extent_overlap: %s errors=%u\n",
		   check.overlap_errors ? "FAIL" : "PASS",
		   check.overlap_errors);
	seq_printf(m, "  blocks_covered: %s seen=%u recorded=%u\n",
		   check.blocks_covered == recorded_blocks ?
		   "PASS" : "FAIL",
		   check.blocks_covered, recorded_blocks);
	seq_printf(m, "  largest_extent: %s seen=%u recorded=%u\n",
		   check.largest_extent == recorded_largest ? "PASS" : "FAIL",
		   check.largest_extent, recorded_largest);
	seq_printf(m, "  zone_boundary: %s errors=%u\n",
		   check.zone_boundary_errors ? "FAIL" : "PASS",
		   check.zone_boundary_errors);
	seq_printf(m, "  bulk_unusable_unselectable: %s errors=%u\n",
		   check.bulk_unusable_selectable_errors ? "FAIL" : "PASS",
		   check.bulk_unusable_selectable_errors);
	seq_printf(m, "  managed_zone_not_dma: %s\n", no_dma ? "PASS" : "FAIL");
	seq_printf(m, "  rb_ok: %s\n", check.rb_ok ? "PASS" : "FAIL");
	if (check.stale_state_available)
		seq_printf(m, "  stale_state_check: %s errors=%u\n",
			   check.stale_state_errors ? "FAIL" : "PASS",
			   check.stale_state_errors);
	else
		seq_puts(m, "  stale_state_check: unavailable\n");
	if (ret)
		seq_printf(m, "  rebuild: FAIL error=%d\n", ret);
	else
		seq_puts(m, "  rebuild: PASS\n");
	seq_printf(m, "  result: %s\n\n", pass ? "PASS" : "FAIL");
}

static int madoki_check_show(struct seq_file *m, void *unused)
{
	seq_puts(m, "Madoki check: phase=4B\n");
	madoki_debug_walk_zones(m, madoki_check_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_check);

static ssize_t
madoki_window_movable_evict_once_write(struct file *file,
				       const char __user *buf, size_t count,
				       loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_window_movable_evict_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations madoki_window_movable_evict_once_fops = {
	.open = simple_open,
	.write = madoki_window_movable_evict_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_window_hygiene_once_write(struct file *file,
				 const char __user *buf, size_t count,
				 loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_window_hygiene_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations madoki_window_hygiene_once_fops = {
	.open = simple_open,
	.write = madoki_window_hygiene_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_window_internal_refresh_once_write(struct file *file,
					  const char __user *buf,
					  size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_window_internal_refresh_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations madoki_window_internal_refresh_once_fops = {
	.open = simple_open,
	.write = madoki_window_internal_refresh_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_window_expand_boundary_prepare_once_write(struct file *file,
						 const char __user *buf,
						 size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_window_expand_boundary_prepare_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_window_expand_boundary_prepare_once_fops = {
	.open = simple_open,
	.write = madoki_window_expand_boundary_prepare_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_window_expand_boundary_drain_once_write(struct file *file,
					       const char __user *buf,
					       size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_window_expand_boundary_drain_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_window_expand_boundary_drain_once_fops = {
	.open = simple_open,
	.write = madoki_window_expand_boundary_drain_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_window_expand_boundary_thp_drain_once_write(struct file *file,
						   const char __user *buf,
						   size_t count,
						   loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_window_expand_boundary_thp_drain_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_window_expand_boundary_thp_drain_once_fops = {
	.open = simple_open,
	.write = madoki_window_expand_boundary_thp_drain_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_window_expand_boundary_consume_once_write(struct file *file,
						 const char __user *buf,
						 size_t count,
						 loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_window_expand_boundary_consume_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_window_expand_boundary_consume_once_fops = {
	.open = simple_open,
	.write = madoki_window_expand_boundary_consume_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_window_expand_debug_trigger_once_write(struct file *file,
					      const char __user *buf,
					      size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_window_expand_debug_trigger_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_window_expand_debug_trigger_once_fops = {
	.open = simple_open,
	.write = madoki_window_expand_debug_trigger_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_window_expand_reuse_previous_supply_once_write(struct file *file,
						      const char __user *buf,
						      size_t count,
						      loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_window_expand_reuse_previous_supply_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_window_expand_reuse_previous_supply_once_fops = {
	.open = simple_open,
	.write = madoki_window_expand_reuse_previous_supply_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_window_shrink_release_right_once_write(struct file *file,
					      const char __user *buf,
					      size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_window_shrink_release_right_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_window_shrink_release_right_once_fops = {
	.open = simple_open,
	.write = madoki_window_shrink_release_right_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_window_shrink_right_once_write(struct file *file,
				      const char __user *buf,
				      size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_window_shrink_right_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_window_shrink_right_once_fops = {
	.open = simple_open,
	.write = madoki_window_shrink_right_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_movable_exclusion_scan_once_write(struct file *file,
					 const char __user *buf,
					 size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_movable_exclusion_scan_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_movable_exclusion_scan_once_fops = {
	.open = simple_open,
	.write = madoki_movable_exclusion_scan_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_migration_dryrun_once_write(struct file *file,
				   const char __user *buf,
				   size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_migration_dryrun_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_migration_dryrun_once_fops = {
	.open = simple_open,
	.write = madoki_migration_dryrun_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_boundary_movable_seed_once_write(struct file *file,
					const char __user *buf,
					size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_boundary_movable_seed_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_boundary_movable_seed_once_fops = {
	.open = simple_open,
	.write = madoki_boundary_movable_seed_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_boundary_real_migration_once_write(struct file *file,
					  const char __user *buf,
					  size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_boundary_real_migration_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_boundary_real_migration_once_fops = {
	.open = simple_open,
	.write = madoki_boundary_real_migration_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_shrink_after_migration_right_once_write(struct file *file,
					       const char __user *buf,
					       size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_shrink_after_migration_right_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_shrink_after_migration_right_once_fops = {
	.open = simple_open,
	.write = madoki_shrink_after_migration_right_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_boundary_migrate_then_shrink_once_write(struct file *file,
					       const char __user *buf,
					       size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_boundary_migrate_then_shrink_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_boundary_migrate_then_shrink_once_fops = {
	.open = simple_open,
	.write = madoki_boundary_migrate_then_shrink_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_boundary_guarded_migrate_shrink_once_write(struct file *file,
						  const char __user *buf,
						  size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_boundary_guarded_migrate_shrink_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_boundary_guarded_migrate_shrink_once_fops = {
	.open = simple_open,
	.write = madoki_boundary_guarded_migrate_shrink_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_boundary_guarded_migrate_shrink_repeated_once_write(struct file *file,
							   const char __user *buf,
							   size_t count,
							   loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_boundary_guarded_migrate_shrink_repeated_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_boundary_guarded_migrate_shrink_repeated_once_fops = {
	.open = simple_open,
	.write = madoki_boundary_guarded_migrate_shrink_repeated_once_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_boundary_refusal_branches_once_write(struct file *file,
					    const char __user *buf,
					    size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_boundary_refusal_branches_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_boundary_refusal_branches_once_fops = {
	.open = simple_open,
	.write = madoki_boundary_refusal_branches_once_write,
	.llseek = noop_llseek,
};

#define MADOKI_DEFINE_BOOL_TRIGGER_WRITE(_name, _func)			\
static ssize_t _name##_write(struct file *file, const char __user *buf,	\
			     size_t count, loff_t *ppos)		\
{									\
	bool trigger;							\
	int ret;							\
									\
	ret = kstrtobool_from_user(buf, count, &trigger);		\
	if (ret)							\
		return ret;						\
	if (!trigger)							\
		return count;						\
	ret = _func();							\
	if (ret)							\
		return ret;						\
	return count;							\
}									\
static const struct file_operations _name##_fops = {			\
	.open = simple_open,						\
	.write = _name##_write,					\
	.llseek = noop_llseek,						\
}

MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_boundary_worker_queue_once,
				 madoki_boundary_worker_queue_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_boundary_worker_repeated_once,
				 madoki_boundary_worker_repeated_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_boundary_worker_retry_once,
				 madoki_boundary_worker_retry_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_boundary_worker_destlog_once,
				 madoki_boundary_worker_destlog_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_boundary_worker_shrink_matrix_once,
				 madoki_boundary_worker_shrink_matrix_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_boundary_worker_repollution_retry_once,
				 madoki_boundary_worker_repollution_retry_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_boundary_worker_abort_after_classify_once,
				 madoki_boundary_worker_abort_after_classify_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_boundary_worker_abort_after_migration_once,
				 madoki_boundary_worker_abort_after_migration_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_boundary_worker_abort_after_reclassify_once,
				 madoki_boundary_worker_abort_after_reclassify_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_boundary_worker_duplicate_queue_once,
				 madoki_boundary_worker_duplicate_queue_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_boundary_worker_replay_completed_run_once,
				 madoki_boundary_worker_replay_completed_run_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_boundary_worker_wrong_boundary_once,
				 madoki_boundary_worker_wrong_boundary_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_boundary_worker_concurrent_stress_start,
				 madoki_boundary_worker_concurrent_stress_start);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_boundary_worker_concurrent_stress_finish_success,
				 madoki_boundary_worker_concurrent_stress_finish_success);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_policy_candidate_discovery_once,
				 madoki_policy_candidate_discovery_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_policy_worker_queue_once,
				 madoki_policy_worker_queue_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_policy_worker_repeated_once,
				 madoki_policy_worker_repeated_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_policy_worker_wrong_boundary_once,
				 madoki_policy_worker_wrong_boundary_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_policy_worker_repollution_retry_once,
				 madoki_policy_worker_repollution_retry_once);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_policy_worker_concurrent_stress_start,
				 madoki_policy_worker_concurrent_stress_start);
MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_policy_worker_concurrent_stress_finish_success,
				 madoki_policy_worker_concurrent_stress_finish_success);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_eventlog_epoch_reset,
					 madoki_eventlog_epoch_reset_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_migration_candidate_scan_once,
					 madoki_movable_migration_candidate_scan_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_anchor_observe_once,
					 madoki_anchor_observe_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_anchor_drift_guard_once,
					 madoki_anchor_drift_guard_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_anchor_movable_only_refusal_once,
					 madoki_anchor_movable_only_refusal_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_adopt_movable_only_refusal_once,
					 madoki_adopt_movable_only_refusal_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_expand_movable_only_refusal_once,
					 madoki_expand_movable_only_refusal_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_normal_shrink_direct_refusal_once,
					 madoki_normal_shrink_direct_refusal_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_migration_once,
					 madoki_movable_migration_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_normal_shrink_after_migration_once,
					 madoki_normal_shrink_after_migration_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_normal_migrate_shrink_once,
					 madoki_normal_migrate_shrink_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_normal_migrate_shrink_repeated_once,
					 madoki_normal_migrate_shrink_repeated_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_reclassification_integrity_once,
					 madoki_movable_reclassification_integrity_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_destination_safety_once,
					 madoki_movable_destination_safety_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_migrate_shrink_eventlog_summary_once,
					 madoki_migrate_shrink_eventlog_summary_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_refusal_internal_split_once,
					 madoki_movable_refusal_internal_split_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_default_off_check_once,
					 madoki_hygiene_default_off_check_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_enable_once,
					 madoki_hygiene_enable_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_disable_once,
					 madoki_hygiene_disable_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_epoch_reset_once,
					 madoki_hygiene_epoch_reset_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_observe_movable_alloc_once,
					 madoki_hygiene_observe_movable_alloc_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_pcp_movable_bypass_once,
					 madoki_hygiene_pcp_movable_bypass_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_bulk_movable_bypass_once,
					 madoki_hygiene_bulk_movable_bypass_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_direct_movable_bypass_once,
					 madoki_hygiene_direct_movable_bypass_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_fallback_movable_bypass_once,
					 madoki_hygiene_fallback_movable_bypass_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_expected_bypass_once,
					 madoki_hygiene_expected_bypass_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_boundary_evacuation_once,
					 madoki_hygiene_boundary_evacuation_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_internal_refresh_adopt_once,
					 madoki_hygiene_internal_refresh_adopt_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_migrate_shrink_once,
					 madoki_hygiene_migrate_shrink_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_repeated_migrate_shrink_once,
					 madoki_hygiene_repeated_migrate_shrink_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_eventlog_summary_once,
					 madoki_hygiene_eventlog_summary_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_refusal_internal_split_once,
					 madoki_hygiene_refusal_internal_split_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_concurrent_stress_start,
					 madoki_hygiene_concurrent_stress_start);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_hygiene_concurrent_stress_finish_success,
						 madoki_hygiene_concurrent_stress_finish_success);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_cache_validation_default_off_check_once,
						 madoki_cache_validation_default_off_check_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_cache_validation_enable_once,
						 madoki_cache_validation_enable_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_cache_validation_disable_once,
						 madoki_cache_validation_disable_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_cache_pcp_transition_probe_once,
						 madoki_cache_pcp_transition_probe_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_phase40_path_coverage_probe_once,
						 madoki_phase40_path_coverage_probe_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_73ac_observability_reset,
						 madoki_73ac_observability_reset_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_73ac_drain_pages_once,
						 madoki_73ac_drain_pages_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_73ac_direct_seed_once,
						 madoki_73ac_direct_seed_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_73ac_bestfit_seed_once,
						 madoki_73ac_bestfit_seed_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_73ac_fallback_seed_once,
						 madoki_73ac_fallback_seed_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_scheduler_default_off_check_once,
						 madoki_movable_scheduler_default_off_check_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_scheduler_enable_once,
					 madoki_movable_scheduler_enable_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_scheduler_disable_once,
					 madoki_movable_scheduler_disable_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_scheduler_trigger_once,
					 madoki_movable_scheduler_trigger_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_scheduler_quiesce,
					 madoki_movable_scheduler_quiesce_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_scheduler_epoch_reset,
					 madoki_movable_scheduler_epoch_reset_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_scheduler_refusal_matrix_once,
					 madoki_movable_scheduler_refusal_matrix_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_scheduler_concurrent_stress_start,
					 madoki_movable_scheduler_concurrent_stress_start);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_scheduler_concurrent_stress_finish_success,
					 madoki_movable_scheduler_concurrent_stress_finish_success);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_window_purity_audit_once,
					 madoki_window_purity_audit_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_pressure_default_off_check_once,
					 madoki_movable_pressure_default_off_check_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_pressure_observe_once,
					 madoki_movable_pressure_observe_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_pressure_no_mutation_check_once,
					 madoki_movable_pressure_no_mutation_check_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_pressure_quiesce,
						 madoki_movable_pressure_quiesce_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_movable_pressure_epoch_reset,
						 madoki_movable_pressure_epoch_reset_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_unmovable_pressure_default_off_check_once,
						 madoki_unmovable_pressure_default_off_check_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_unmovable_pressure_observe_once,
						 madoki_unmovable_pressure_observe_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_unmovable_pressure_no_mutation_check_once,
						 madoki_unmovable_pressure_no_mutation_check_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_unmovable_pressure_quiesce,
						 madoki_unmovable_pressure_quiesce_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_unmovable_pressure_epoch_reset,
						 madoki_unmovable_pressure_epoch_reset_once);
		MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_freshstate_setup_once,
						 madoki_freshstate_setup_once);
	MADOKI_DEFINE_BOOL_TRIGGER_WRITE(madoki_freshstate_expand_chain_once,
					 madoki_freshstate_expand_chain_once);

	static ssize_t madoki_test_seed_expand_right_write(struct file *file,
						   const char __user *buf,
						   size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_test_seed_expand_right_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations madoki_test_seed_expand_right_fops = {
	.open = simple_open,
	.write = madoki_test_seed_expand_right_write,
	.llseek = noop_llseek,
};

static ssize_t madoki_test_seed_append_right_write(struct file *file,
						   const char __user *buf,
						   size_t count, loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_test_seed_append_right_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations madoki_test_seed_append_right_fops = {
	.open = simple_open,
	.write = madoki_test_seed_append_right_write,
	.llseek = noop_llseek,
};

static ssize_t
madoki_window_expand_counters_reset_after_seed_write(struct file *file,
						     const char __user *buf,
						     size_t count,
						     loff_t *ppos)
{
	bool trigger;
	int ret;

	ret = kstrtobool_from_user(buf, count, &trigger);
	if (ret)
		return ret;

	if (!trigger)
		return count;

	ret = madoki_window_expand_counters_reset_after_seed_once();
	if (ret)
		return ret;

	return count;
}

static const struct file_operations
madoki_window_expand_counters_reset_after_seed_fops = {
	.open = simple_open,
	.write = madoki_window_expand_counters_reset_after_seed_write,
	.llseek = noop_llseek,
};

static int madoki_window_expand_target_inventory_debug_show(struct seq_file *m,
							    void *unused)
{
	return madoki_window_expand_target_inventory_show(m);
}

DEFINE_SHOW_ATTRIBUTE(madoki_window_expand_target_inventory_debug);

static const char *
madoki_unmovable_pressure_event_name(u32 type)
{
	switch ((enum madoki_unmovable_pressure_event_type)type) {
	case MADOKI_UPRESSURE_EVENT_PRESSURE_OBSERVED:
		return "PRESSURE_OBSERVED";
	case MADOKI_UPRESSURE_EVENT_PRESSURE_QUEUED:
		return "PRESSURE_QUEUED";
	case MADOKI_UPRESSURE_EVENT_WORKER_STARTED:
		return "WORKER_STARTED";
	case MADOKI_UPRESSURE_EVENT_BOUNDARY_REVALIDATED:
		return "BOUNDARY_REVALIDATED";
	case MADOKI_UPRESSURE_EVENT_DRAIN_BATCH:
		return "DRAIN_BATCH";
	case MADOKI_UPRESSURE_EVENT_EXACT_BUDDY_READY:
		return "EXACT_BUDDY_READY";
	case MADOKI_UPRESSURE_EVENT_PENDING_EXACT_PUBLISHED:
		return "PENDING_EXACT_PUBLISHED";
	case MADOKI_UPRESSURE_EVENT_SELECTOR_CLAIMED:
		return "SELECTOR_CLAIMED";
	case MADOKI_UPRESSURE_EVENT_BOUNDS_COMMITTED:
		return "BOUNDS_COMMITTED";
	case MADOKI_UPRESSURE_EVENT_ALLOCATION_COMPLETED:
		return "ALLOCATION_COMPLETED";
	case MADOKI_UPRESSURE_EVENT_METADATA_ATTACHED:
		return "METADATA_ATTACHED";
	case MADOKI_UPRESSURE_EVENT_WINDOW_REPROTECTED:
		return "WINDOW_REPROTECTED";
	case MADOKI_UPRESSURE_EVENT_CYCLE_COMPLETE:
		return "CYCLE_COMPLETE";
	case MADOKI_UPRESSURE_EVENT_EXPECTED_ABORT:
		return "EXPECTED_ABORT";
	case MADOKI_UPRESSURE_EVENT_INTERNAL_FAILURE:
		return "INTERNAL_FAILURE";
	case MADOKI_UPRESSURE_EVENT_QUIESCE_COMPLETE:
		return "QUIESCE_COMPLETE";
	default:
		return "NONE";
	}
}

static void
madoki_unmovable_pressure_events_show_zone(struct seq_file *m,
					   pg_data_t *pgdat,
					   struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	unsigned long written, dropped, overflow_seen, bad_sequence;
	unsigned long missing_required, summary_mismatch;
	u64 first_seq, next_seq;
	u32 count;
	u32 i;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	count = min_t(u32, mz->unmovable_pressure_eventlog_count,
		      MADOKI_UNMOVABLE_PRESSURE_EVENT_SLOTS);
	next_seq = mz->unmovable_pressure_eventlog_next_seq;
	written = mz->unmovable_pressure_eventlog_events_written;
	dropped = mz->unmovable_pressure_eventlog_events_dropped;
	overflow_seen = mz->unmovable_pressure_eventlog_overflow_seen;
	bad_sequence = mz->unmovable_pressure_eventlog_bad_sequence;
	missing_required = mz->unmovable_pressure_eventlog_missing_required_event;
	summary_mismatch = mz->unmovable_pressure_eventlog_summary_mismatch;
	first_seq = count ? next_seq - count + 1 : 0;
	spin_unlock_irqrestore(mz->lock, flags);

	seq_printf(m,
		   "Node %d, zone %s unmovable_pressure_events count=%u capacity=%u next_seq=%llu written=%lu dropped=%lu overflow_seen=%lu bad_sequence=%lu missing_required=%lu summary_mismatch=%lu\n",
		   pgdat->node_id, zone->name, count,
		   MADOKI_UNMOVABLE_PRESSURE_EVENT_SLOTS,
		   (unsigned long long)next_seq, written, dropped, overflow_seen,
		   bad_sequence, missing_required, summary_mismatch);
	if (!count)
		return;

	for (i = 0; i < count; i++) {
		struct madoki_unmovable_pressure_event event;
		const struct madoki_unmovable_pressure_event *e = &event;
		u64 wanted = first_seq + i;
		u32 slot = (u32)(wanted - 1) %
			MADOKI_UNMOVABLE_PRESSURE_EVENT_SLOTS;
		bool valid = false;

		spin_lock_irqsave(mz->lock, flags);
		if (mz->unmovable_pressure_eventlog[slot].seq == wanted) {
			event = mz->unmovable_pressure_eventlog[slot];
			valid = true;
		}
		spin_unlock_irqrestore(mz->lock, flags);
		if (!valid) {
			seq_printf(m, "  seq=%llu skipped=concurrent_overwrite_or_reset\n",
				   (unsigned long long)wanted);
			continue;
		}
		seq_printf(m,
			   "  run_id=%llu seq=%llu signal_id=%llu stamp=%lu event=%s source_class=%u order=%u pb=%u old=[%u,%u] new=[%u,%u] generation=%lu value=%lu\n",
			   (unsigned long long)e->run_id,
			   (unsigned long long)e->seq,
			   (unsigned long long)e->signal_id,
			   e->stamp,
			   madoki_unmovable_pressure_event_name(e->type),
			   e->source_class, e->order, e->pb, e->old_left,
			   e->old_right, e->new_left, e->new_right,
			   e->generation, e->value);
	}
}

static int madoki_unmovable_pressure_events_show(struct seq_file *m,
						 void *unused)
{
	madoki_debug_walk_zones(m, madoki_unmovable_pressure_events_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_unmovable_pressure_events);

static const char *madoki_73ac_real_path_name(u32 path)
{
	switch ((enum madoki_73ac_real_path_class)path) {
	case MADOKI_73AC_PATH_PCP_EXISTING_FINAL_RETURN:
		return "PCP_EXISTING_FINAL_RETURN";
	case MADOKI_73AC_PATH_PCP_REFILL:
		return "PCP_REFILL";
	case MADOKI_73AC_PATH_BULK:
		return "BULK";
	case MADOKI_73AC_PATH_DIRECT_BUDDY:
		return "DIRECT_BUDDY";
	case MADOKI_73AC_PATH_FALLBACK_STEAL_RETRY:
		return "FALLBACK_STEAL_RETRY";
	default:
		return "UNKNOWN";
	}
}

static const char *madoki_73ac_origin_name(u32 origin)
{
	switch ((enum madoki_73ac_decision_origin)origin) {
	case MADOKI_73AC_ORIGIN_NORMAL_ALLOCATOR:
		return "NORMAL_ALLOCATOR";
	case MADOKI_73AC_ORIGIN_SYNTHETIC_HELPER:
		return "SYNTHETIC_HELPER";
	default:
		return "NONE";
	}
}

static const char *madoki_73ac_generator_name(u32 generator)
{
	switch ((enum madoki_73ac_request_generator)generator) {
	case MADOKI_73AC_GENERATOR_USER_WORKLOAD:
		return "USER_WORKLOAD";
	case MADOKI_73AC_GENERATOR_TEST_MODULE:
		return "TEST_MODULE";
	case MADOKI_73AC_GENERATOR_DEBUG_SETUP:
		return "DEBUG_SETUP";
	default:
		return "UNKNOWN";
	}
}

static const char *madoki_73ac_bestfit_path_name(u32 path)
{
	switch ((enum madoki_73ac_bestfit_path)path) {
	case MADOKI_73AC_BESTFIT_DIRECT_PRE:
		return "DIRECT_PRE";
	case MADOKI_73AC_BESTFIT_PCP_REFILL:
		return "PCP_REFILL";
	case MADOKI_73AC_BESTFIT_FALLBACK:
		return "FALLBACK";
	default:
		return "UNKNOWN";
	}
}

static void madoki_73ac_real_path_events_show_zone(struct seq_file *m,
						   pg_data_t *pgdat,
						   struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct {
		unsigned long real_inside;
		unsigned long real_blocked;
		unsigned long requests_with_inside;
		unsigned long final_outside_success;
		unsigned long final_inside;
		unsigned long failed_cleanly;
		unsigned long caller_final_outside_success;
		unsigned long caller_final_inside;
		unsigned long caller_failed_cleanly;
		unsigned long synthetic_inside;
		unsigned long synthetic_blocked;
	} paths[MADOKI_73AC_PATH_COUNT];
	unsigned long flags;
	unsigned long written, dropped, bad_sequence, bad_cookie, bad_origin;
	unsigned long primary_double, summary_mismatch;
	u32 count, i;
	u64 first_seq, next_seq;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	count = min_t(u32, mz->madoki_73ac_real_event_count,
		      MADOKI_73AC_REAL_PATH_EVENT_SLOTS);
	next_seq = mz->madoki_73ac_real_next_seq;
	written = mz->madoki_73ac_real_events_written;
	dropped = mz->madoki_73ac_real_events_dropped;
	bad_sequence = mz->madoki_73ac_bad_sequence;
	bad_cookie = mz->madoki_73ac_bad_request_cookie;
	bad_origin = mz->madoki_73ac_bad_origin;
	primary_double = mz->madoki_73ac_primary_path_double_count;
	summary_mismatch = mz->madoki_73ac_request_event_summary_mismatch;
	first_seq = count ? next_seq - count + 1 : 0;
	for (i = 0; i < MADOKI_73AC_PATH_COUNT; i++) {
		paths[i].real_inside = mz->madoki_73ac_real_inside_candidate_events[i];
		paths[i].real_blocked = mz->madoki_73ac_real_blocked_candidate_events[i];
		paths[i].requests_with_inside =
			mz->madoki_73ac_real_requests_with_inside_candidate[i];
		paths[i].final_outside_success =
			mz->madoki_73ac_real_requests_final_outside_success[i];
		paths[i].final_inside = mz->madoki_73ac_real_requests_final_inside[i];
		paths[i].failed_cleanly = mz->madoki_73ac_real_requests_failed_cleanly[i];
		paths[i].caller_final_outside_success =
			mz->madoki_73ac_real_caller_final_outside_success[i];
		paths[i].caller_final_inside = mz->madoki_73ac_real_caller_final_inside[i];
		paths[i].caller_failed_cleanly = mz->madoki_73ac_real_caller_failed_cleanly[i];
		paths[i].synthetic_inside = mz->madoki_73ac_synthetic_inside_candidate_events[i];
		paths[i].synthetic_blocked = mz->madoki_73ac_synthetic_blocked_candidate_events[i];
	}
	spin_unlock_irqrestore(mz->lock, flags);
	seq_printf(m,
		   "Node %d, zone %s 73AC_real_path_events count=%u capacity=%u next_seq=%llu written=%lu dropped=%lu bad_sequence=%lu bad_request_cookie=%lu bad_origin=%lu primary_path_double_count=%lu request_event_summary_mismatch=%lu\n",
		   pgdat->node_id, zone->name, count,
		   MADOKI_73AC_REAL_PATH_EVENT_SLOTS,
		   (unsigned long long)next_seq, written, dropped, bad_sequence,
		   bad_cookie, bad_origin, primary_double, summary_mismatch);
	for (i = 0; i < MADOKI_73AC_PATH_COUNT; i++) {
		seq_printf(m,
			   "  path=%s real_inside=%lu real_blocked=%lu requests_with_inside=%lu final_outside_success=%lu final_inside=%lu failed_cleanly=%lu caller_final_outside_success=%lu caller_final_inside=%lu caller_failed_cleanly=%lu synthetic_inside=%lu synthetic_blocked=%lu\n",
			   madoki_73ac_real_path_name(i),
			   paths[i].real_inside, paths[i].real_blocked,
			   paths[i].requests_with_inside,
			   paths[i].final_outside_success, paths[i].final_inside,
			   paths[i].failed_cleanly,
			   paths[i].caller_final_outside_success,
			   paths[i].caller_final_inside,
			   paths[i].caller_failed_cleanly,
			   paths[i].synthetic_inside,
			   paths[i].synthetic_blocked);
	}
	if (!count)
		return;
	for (i = 0; i < count; i++) {
		struct madoki_73ac_real_path_event event;
		const struct madoki_73ac_real_path_event *e = &event;
		u64 wanted = first_seq + i;
		u32 slot = (u32)(wanted - 1) %
			   MADOKI_73AC_REAL_PATH_EVENT_SLOTS;
		bool valid = false;

		spin_lock_irqsave(mz->lock, flags);
		if (mz->madoki_73ac_real_events[slot].seq == wanted) {
			event = mz->madoki_73ac_real_events[slot];
			valid = true;
		}
		spin_unlock_irqrestore(mz->lock, flags);
		if (!valid) {
			seq_printf(m, "  seq=%llu skipped=concurrent_overwrite_or_reset\n",
				   (unsigned long long)wanted);
			continue;
		}
		seq_printf(m,
			   "  seq=%llu cookie=%llu origin=%s generator=%s path=%s candidate_source=%s retry=%s final_handoff=%s cpu=%u nid=%u zone=%u order=%u mt=%u gfp=0x%x alloc_flags=0x%x candidate_pfn=%lu candidate_pb=[%u,%u] inside_candidate=%u blocked=%u final_pfn=%lu final_pb=[%u,%u] final_inside=%u final_success=%u failed_cleanly=%u caller_handoff=%u window=[%u,%u] window_gen=%lu anchor_gen=%lu cache_epoch=%lu extent_gen=%lu synthetic=%u setup_active=%u debug_override=%u\n",
			   (unsigned long long)e->seq,
			   (unsigned long long)e->request_cookie,
			   madoki_73ac_origin_name(e->decision_origin),
			   madoki_73ac_generator_name(e->request_generator),
			   madoki_73ac_real_path_name(e->path),
			   madoki_73ac_real_path_name(e->candidate_source_path),
			   madoki_73ac_real_path_name(e->retry_path),
			   madoki_73ac_real_path_name(e->final_handoff_path),
			   e->cpu, e->nid, e->zone_idx, e->order,
			   e->migratetype, e->gfp_mask, e->alloc_flags,
			   e->candidate_pfn, e->candidate_start_pb,
			   e->candidate_end_pb, e->inside_candidate,
			   e->blocked, e->final_pfn, e->final_start_pb,
			   e->final_end_pb, e->final_inside,
			   e->final_success, e->failed_cleanly,
			   e->caller_handoff,
			   e->window_left_pb, e->window_right_pb,
			   e->window_generation, e->anchor_generation,
			   e->cache_epoch, e->extent_index_generation,
			   e->synthetic, e->setup_active,
			   e->debug_override_active);
	}
}

static int madoki_73ac_real_path_events_show(struct seq_file *m, void *unused)
{
	madoki_debug_walk_zones(m, madoki_73ac_real_path_events_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_73ac_real_path_events);

static void madoki_73ac_bestfit_events_show_zone(struct seq_file *m,
						 pg_data_t *pgdat,
						 struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	unsigned long written, dropped, truncated, bad_generation;
	unsigned long summary_mismatch, nonminimal, outside_with_fit;
	unsigned long movable_used;
	u32 count, i, j;
	u64 first_seq, next_seq;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	count = min_t(u32, mz->madoki_73ac_bestfit_event_count,
		      MADOKI_73AC_BESTFIT_EVENT_SLOTS);
	next_seq = mz->madoki_73ac_bestfit_next_seq;
	written = mz->madoki_73ac_bestfit_events_written;
	dropped = mz->madoki_73ac_bestfit_events_dropped;
	truncated = mz->madoki_73ac_bestfit_candidate_snapshot_truncated;
	bad_generation = mz->madoki_73ac_bestfit_candidate_snapshot_bad_generation;
	summary_mismatch = mz->madoki_73ac_bestfit_candidate_snapshot_summary_mismatch;
	nonminimal = mz->madoki_73ac_bestfit_nonminimal_selection;
	outside_with_fit = mz->madoki_73ac_bestfit_outside_return_while_valid_fit_existed;
	movable_used = mz->madoki_73ac_bestfit_movable_request_used_bestfit;
	first_seq = count ? next_seq - count + 1 : 0;
	spin_unlock_irqrestore(mz->lock, flags);
	seq_printf(m,
		   "Node %d, zone %s 73AC_bestfit_events count=%u capacity=%u next_seq=%llu written=%lu dropped=%lu truncated=%lu bad_generation=%lu summary_mismatch=%lu nonminimal=%lu outside_with_fit=%lu movable_request_used_bestfit=%lu\n",
		   pgdat->node_id, zone->name, count,
		   MADOKI_73AC_BESTFIT_EVENT_SLOTS,
		   (unsigned long long)next_seq, written, dropped, truncated,
		   bad_generation, summary_mismatch, nonminimal,
		   outside_with_fit, movable_used);
	if (!count)
		return;
	for (i = 0; i < count; i++) {
		struct madoki_73ac_bestfit_event event;
		const struct madoki_73ac_bestfit_event *e = &event;
		u32 recorded;
		u64 wanted = first_seq + i;
		u32 slot = (u32)(wanted - 1) %
			   MADOKI_73AC_BESTFIT_EVENT_SLOTS;
		bool valid = false;

		spin_lock_irqsave(mz->lock, flags);
		if (mz->madoki_73ac_bestfit_events[slot].seq == wanted) {
			event = mz->madoki_73ac_bestfit_events[slot];
			valid = true;
		}
		spin_unlock_irqrestore(mz->lock, flags);
		if (!valid) {
			seq_printf(m, "  seq=%llu skipped=concurrent_overwrite_or_reset\n",
				   (unsigned long long)wanted);
			continue;
		}
		recorded = min_t(u32, e->recorded_candidate_count,
				 MADOKI_73AC_BESTFIT_CANDIDATE_SLOTS);
		seq_printf(m,
			   "  seq=%llu cookie=%llu path=%s generator=%s cpu=%u nid=%u zone=%u order=%u mt=%u alloc_flags=0x%x selection_source=%u winner_index=%u eligible=%u recorded=%u truncated=%u bad_generation=%u summary_mismatch=%u selected_pfn=%lu selected_pb=[%u,%u] returned_pfn=%lu returned_pb=[%u,%u] returned_in_window=%u success=%u fallback_used=%u window=[%u,%u] window_gen=%lu anchor_gen=%lu cache_epoch=%lu extent_gen=%lu pre_gen_unchanged=%u post_gen_expected=%u post_gen_attributed=%u split_state_coherent=%u\n",
			   (unsigned long long)e->seq,
			   (unsigned long long)e->request_cookie,
			   madoki_73ac_bestfit_path_name(e->path),
			   madoki_73ac_generator_name(e->request_generator),
			   e->cpu, e->nid, e->zone_idx, e->order,
			   e->migratetype, e->alloc_flags,
			   e->selection_source, e->winner_index,
			   e->eligible_candidate_count,
			   e->recorded_candidate_count,
			   e->candidate_snapshot_truncated,
			   e->candidate_snapshot_bad_generation,
			   e->candidate_snapshot_summary_mismatch,
			   e->selected_pfn, e->selected_start_pb,
			   e->selected_end_pb, e->returned_pfn,
			   e->returned_start_pb, e->returned_end_pb,
			   e->returned_in_window, e->success,
			   e->normal_fallback_used, e->window_left_pb,
			   e->window_right_pb, e->window_generation,
			   e->anchor_generation, e->cache_epoch,
			   e->extent_index_generation,
			   e->pre_request_generation_unchanged,
			   e->post_selection_generation_advance_expected,
			   e->post_selection_generation_advance_attributed,
			   e->post_selection_split_state_coherent);
		for (j = 0; j < recorded; j++) {
			const struct madoki_73ac_bestfit_candidate *c =
				&e->candidates[j];

			seq_printf(m,
				   "    candidate[%u] pfn=%lu pb=[%u,%u] order=%u class=%u candidate_pages=%lu requested_pages=%lu waste_pages=%lu tie_pfn=%lu risk=%lu eligible=%u selected=%u\n",
				   j, c->pfn, c->start_pb, c->end_pb,
				   c->current_order, c->class,
				   c->candidate_pages, c->requested_pages,
				   c->waste_pages, c->tie_pfn, c->risk,
				   c->eligible, c->selected);
			}
		}
}

static int madoki_73ac_bestfit_events_show(struct seq_file *m, void *unused)
{
	madoki_debug_walk_zones(m, madoki_73ac_bestfit_events_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_73ac_bestfit_events);

static const char *madoki_fix1_result_name(u32 result)
{
	switch ((enum madoki_fix1_request_result)result) {
	case MADOKI_FIX1_RESULT_OUTSIDE_SUCCESS:
		return "OUTSIDE_SUCCESS";
	case MADOKI_FIX1_RESULT_INSIDE_SUCCESS:
		return "INSIDE_SUCCESS";
	case MADOKI_FIX1_RESULT_CLEAN_FAILURE:
		return "CLEAN_FAILURE";
	case MADOKI_FIX1_RESULT_EMERGENCY_BYPASS:
		return "EMERGENCY_BYPASS";
	case MADOKI_FIX1_RESULT_OOM_RESCUE:
		return "OOM_RESCUE";
	default:
		return "NONE";
	}
}

static void madoki_fix1_request_summaries_show_zone(struct seq_file *m,
						     pg_data_t *pgdat,
						     struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	unsigned long written, dropped, budget_exhausted, revisit_exhausted;
	unsigned long drain_exhausted;
	unsigned long refill_exhausted, fallback_exhausted, emergency_bypass;
	unsigned long latency_tripwire, detail_suppressed;
	unsigned long outside_candidate_failures, clean_failure_after_limit;
	unsigned long zero_lower_bound_continued;
	unsigned long zero_lower_bound_outside_success;
	unsigned long outside_free_movable_estimate_last;
	unsigned long progress_shrink_requests;
	u64 first_seq, next_seq;
	u32 count, i;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	count = min_t(u32, mz->madoki_fix1_summary_count,
		      MADOKI_FIX1_REQUEST_SUMMARY_SLOTS);
	next_seq = mz->madoki_fix1_summary_next_seq;
	first_seq = count ? next_seq - count + 1 : 0;
	written = mz->madoki_fix1_summaries_written;
	dropped = mz->madoki_fix1_summaries_dropped;
	budget_exhausted = mz->madoki_fix1_budget_exhausted;
	revisit_exhausted = mz->madoki_fix1_revisit_exhausted;
	drain_exhausted = mz->madoki_fix1_drain_exhausted;
	refill_exhausted = mz->madoki_fix1_refill_exhausted;
	fallback_exhausted = mz->madoki_fix1_fallback_exhausted;
	emergency_bypass = mz->madoki_fix1_emergency_bypass;
	latency_tripwire = mz->madoki_fix1_latency_tripwire;
	detail_suppressed = mz->madoki_fix1_detail_suppressed;
	outside_candidate_failures = mz->madoki_fix1_outside_candidate_failures;
	clean_failure_after_limit = mz->madoki_fix1_clean_failure_after_limit;
	zero_lower_bound_continued =
		mz->madoki_fix1_zero_lower_bound_continued;
	zero_lower_bound_outside_success =
		mz->madoki_fix1_zero_lower_bound_outside_success;
	outside_free_movable_estimate_last =
		mz->madoki_fix1_outside_free_movable_estimate_last;
	progress_shrink_requests = mz->madoki_fix1_progress_shrink_requests;
	spin_unlock_irqrestore(mz->lock, flags);

	seq_printf(m,
		   "Node %d, zone %s FIX1_request_summaries count=%u capacity=%u next_seq=%llu written=%lu dropped=%lu budget_exhausted=%lu revisit_exhausted=%lu drain_exhausted=%lu refill_exhausted=%lu fallback_exhausted=%lu emergency_bypass=%lu latency_tripwire=%lu detail_suppressed=%lu outside_candidate_failures=%lu clean_failure_after_limit=%lu zero_lower_bound_continued=%lu zero_lower_bound_outside_success=%lu outside_free_movable_estimate_last=%lu progress_shrink_requests=%lu configured_budget=%u configured_revisit_limit=%u pcp_drain_limit=0 pcp_refill_limit=8 fallback_limit=16 detail_limit=%u diag=%u summaries=%u details=%u tripwire=%u tripwire_ns=%llu\n",
		   pgdat->node_id, zone->name, count,
		   MADOKI_FIX1_REQUEST_SUMMARY_SLOTS,
		   (unsigned long long)next_seq, written, dropped,
		   budget_exhausted, revisit_exhausted, drain_exhausted,
		   refill_exhausted,
		   fallback_exhausted, emergency_bypass, latency_tripwire,
		   detail_suppressed, outside_candidate_failures,
		   clean_failure_after_limit, zero_lower_bound_continued,
		   zero_lower_bound_outside_success,
		   outside_free_movable_estimate_last,
		   progress_shrink_requests,
		   min_t(u32, max_t(u32, READ_ONCE(madoki_fix1_request_candidate_budget), 1), 512),
		   min_t(u32, max_t(u32, READ_ONCE(madoki_fix1_same_pfn_revisit_limit), 1), 2),
		   min_t(u32, max_t(u32, READ_ONCE(madoki_fix1_candidate_detail_limit), 1), 8),
		   READ_ONCE(madoki_fix1_diag_enabled),
		   READ_ONCE(madoki_fix1_request_summary_enabled),
		   READ_ONCE(madoki_fix1_candidate_detail_enabled),
		   READ_ONCE(madoki_fix1_tripwire_enabled),
		   (unsigned long long)READ_ONCE(madoki_fix1_tripwire_latency_ns));

	for (i = 0; i < count; i++) {
		struct madoki_fix1_request_summary summary;
		u64 wanted = first_seq + i;
		u32 slot = (u32)(wanted - 1) %
			MADOKI_FIX1_REQUEST_SUMMARY_SLOTS;
		bool valid = false;

		spin_lock_irqsave(mz->lock, flags);
		if (mz->madoki_fix1_summaries[slot].seq == wanted) {
			summary = mz->madoki_fix1_summaries[slot];
			valid = true;
		}
		spin_unlock_irqrestore(mz->lock, flags);
		if (!valid) {
			seq_printf(m, "  seq=%llu skipped=concurrent_overwrite_or_reset\n",
				   (unsigned long long)wanted);
			continue;
		}
		seq_printf(m,
			   "  seq=%llu cookie=%llu cpu=%u pid=%u nid=%u zone=%u order=%u mt=%u gfp=0x%x alloc_flags=0x%x start_ns=%llu end_ns=%llu latency_ns=%llu result=%s final_pfn=%lu final_pb=%u final_inside=%u candidates=%u unique_pfns=%u same_pfn_revisits=%u max_same_pfn_revisit=%u pcp_existing=%u pcp_refill=%u bulk=%u direct=%u fallback=%u retry=%u rotations=%u drains=%u refill_batches=%u fallback_transitions=%u budget_exhausted=%u revisit_exhausted=%u set_exhausted=%u drain_exhausted=%u refill_exhausted=%u fallback_exhausted=%u outside_found=%u outside_failures=%u outside_free_movable_estimate=%lu clean_failure=%u emergency_bypass=%u progress_shrink_requested=%u window_start=[%u,%u] window_end=[%u,%u] window_gen_start=%lu window_gen_end=%lu detail_records=%u detail_suppressed=%u latency_tripwire=%u\n",
			   (unsigned long long)summary.seq,
			   (unsigned long long)summary.request_cookie,
			   summary.cpu, summary.pid, summary.nid, summary.zone_idx,
			   summary.order, summary.migratetype, summary.gfp_mask,
			   summary.alloc_flags,
			   (unsigned long long)summary.start_ns,
			   (unsigned long long)summary.end_ns,
			   (unsigned long long)summary.latency_ns,
			   madoki_fix1_result_name(summary.result), summary.final_pfn,
			   summary.final_pageblock, summary.final_inside_window,
			   summary.total_candidate_checks,
			   summary.unique_candidate_pfns, summary.same_pfn_revisits,
			   summary.max_same_pfn_revisit,
			   summary.pcp_existing_checks, summary.pcp_refill_checks,
			   summary.bulk_checks, summary.direct_checks,
			   summary.fallback_checks, summary.retry_checks,
			   summary.pcp_rotations, summary.pcp_drains,
			   summary.pcp_refill_batches, summary.fallback_transitions,
			   summary.budget_exhausted,
			   summary.revisit_limit_exhausted,
			   summary.rejected_set_exhausted,
			   summary.drain_limit_exhausted,
			   summary.refill_limit_exhausted,
			   summary.fallback_limit_exhausted,
			   summary.outside_candidate_found,
			   summary.outside_candidate_failures,
			   summary.outside_free_movable_estimate,
			   summary.clean_allocation_failure,
			   summary.emergency_bypass,
			   summary.progress_shrink_requested,
			   summary.window_left_start, summary.window_right_start,
			   summary.window_left_end, summary.window_right_end,
			   summary.window_generation_start,
			   summary.window_generation_end, summary.detail_records,
			   summary.detail_suppressed, summary.latency_tripwire);
	}
}

static int madoki_fix1_request_summaries_show(struct seq_file *m, void *unused)
{
	madoki_debug_walk_zones(m, madoki_fix1_request_summaries_show_zone);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_fix1_request_summaries);

static bool madoki_73ac_bestfit_matrix_tree_show_zone(struct seq_file *m,
						      pg_data_t *pgdat,
						      struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_debug_tree_check check;
	bool pass;
	int rebuild_ret;

	rebuild_ret = madoki_rebuild_intervals_if_dirty(mz);
	madoki_debug_check_tree(zone, mz, &check);
	pass = !rebuild_ret && madoki_debug_check_passed(&check);
	seq_printf(m,
		   "phase45_tree nid=%d zone=%s rebuild_ret=%d nodes=%u selectable=%u bulk_unusable=%u blocks_covered=%u largest_extent=%u rb_ok=%u overlap_errors=%u out_of_window_errors=%u stale_state_errors=%u order_errors=%u length_errors=%u zone_boundary_errors=%u counter_errors=%u window_bounds_ok=%u window_alignment_ok=%u result=%s\n",
		   pgdat->node_id, zone->name, rebuild_ret, check.nodes,
		   check.selectable_nodes, check.bulk_unusable_nodes,
		   check.blocks_covered, check.largest_extent,
		   check.rb_ok ? 1 : 0, check.overlap_errors,
		   check.out_of_window_errors, check.stale_state_errors,
		   check.order_errors, check.length_errors,
		   check.zone_boundary_errors, check.counter_errors,
		   check.window_bounds_ok ? 1 : 0,
		   check.window_alignment_ok ? 1 : 0,
		   pass ? "PASS" : "FAIL");

	return pass;
}

static int madoki_73ac_bestfit_matrix_show(struct seq_file *m, void *unused)
{
	pg_data_t *pgdat;
	unsigned int managed_zones = 0;
	bool all_pass;

	all_pass = madoki_73ac_bestfit_matrix_synthetic_show(m);

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			if (!madoki_managed_zone(zone))
				continue;
			managed_zones++;
			all_pass &= madoki_73ac_bestfit_matrix_tree_show_zone(m,
									      pgdat,
									      zone);
			all_pass &= madoki_73ac_bestfit_matrix_zone_scan_show(m,
									     pgdat->node_id,
									     zone);
		}
	}

	seq_printf(m,
		   "phase45_summary managed_zones=%u accepted_phase50_positive=0 result=%s\n",
		   managed_zones, managed_zones && all_pass ? "PASS" : "FAIL");
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(madoki_73ac_bestfit_matrix);

static int __init madoki_debugfs_init(void)
{
	struct dentry *madoki_debug_root;

	madoki_debug_root = debugfs_create_dir("madoki", NULL);
	debugfs_create_bool("dryrun_enabled", 0644, madoki_debug_root,
			    &madoki_dryrun_enabled);
	debugfs_create_bool("pre_fallback_evac_enabled", 0644, madoki_debug_root,
			    &madoki_pre_fallback_evac_enabled);
	debugfs_create_bool("bulk_refill_enabled", 0644, madoki_debug_root,
			    &madoki_bulk_refill_enabled);
	debugfs_create_bool("window_expand_enabled", 0644, madoki_debug_root,
			    &madoki_window_expand_enabled);
	debugfs_create_bool("window_expand_direct_boundary_enabled", 0644,
			    madoki_debug_root,
			    &madoki_window_expand_direct_boundary_enabled);
	debugfs_create_bool("fallback_filter_enabled", 0644, madoki_debug_root,
			    &madoki_fallback_filter_enabled);
	debugfs_create_bool("fallback_filter_validate_first_enabled", 0644,
			    madoki_debug_root,
			    &madoki_fallback_filter_validate_first_enabled);
	debugfs_create_bool("window_bestfit_enabled", 0644, madoki_debug_root,
			    &madoki_window_bestfit_enabled);
	debugfs_create_bool("window_bestfit_pcp_refill_enabled", 0644,
			    madoki_debug_root,
			    &madoki_window_bestfit_pcp_refill_enabled);
	debugfs_create_bool("window_unmovable_prefer_enabled", 0644,
			    madoki_debug_root,
			    &madoki_window_unmovable_prefer_enabled);
	debugfs_create_bool("window_bounds_freeze_enabled", 0644,
			    madoki_debug_root,
			    &madoki_window_bounds_freeze_enabled);
	debugfs_create_bool("source_attribution_enabled", 0644,
			    madoki_debug_root,
			    &madoki_source_attribution_enabled);
	debugfs_create_bool("window_movable_exclude_enabled", 0644,
			    madoki_debug_root,
			    &madoki_window_movable_exclude_enabled);
	debugfs_create_bool("window_pageblock_guard_enabled", 0644,
			    madoki_debug_root,
			    &madoki_window_pageblock_guard_enabled);
	debugfs_create_bool("hygiene_enabled", 0644, madoki_debug_root,
			    &madoki_hygiene_enabled);
	debugfs_create_bool("cache_coherent_enabled", 0644, madoki_debug_root,
			    &madoki_cache_coherent_enabled);
	debugfs_create_bool("fix1_diag_enabled", 0644, madoki_debug_root,
			    &madoki_fix1_diag_enabled);
	debugfs_create_bool("fix1_request_summary_enabled", 0644,
			    madoki_debug_root,
			    &madoki_fix1_request_summary_enabled);
	debugfs_create_bool("fix1_candidate_detail_enabled", 0644,
			    madoki_debug_root,
			    &madoki_fix1_candidate_detail_enabled);
	debugfs_create_bool("fix1_tripwire_enabled", 0644, madoki_debug_root,
			    &madoki_fix1_tripwire_enabled);
	debugfs_create_u32("fix1_candidate_detail_limit", 0644,
			   madoki_debug_root,
			   &madoki_fix1_candidate_detail_limit);
	debugfs_create_u32("fix1_request_candidate_budget", 0644,
			   madoki_debug_root,
			   &madoki_fix1_request_candidate_budget);
	debugfs_create_u32("fix1_same_pfn_revisit_limit", 0644,
			   madoki_debug_root,
			   &madoki_fix1_same_pfn_revisit_limit);
	debugfs_create_u64("fix1_tripwire_latency_ns", 0644,
			   madoki_debug_root,
			   &madoki_fix1_tripwire_latency_ns);
	debugfs_create_bool("movable_scheduler_enabled", 0644,
			    madoki_debug_root,
			    &madoki_movable_scheduler_enabled);
	debugfs_create_bool("movable_pressure_enabled", 0644,
			    madoki_debug_root,
			    &madoki_movable_pressure_enabled);
	debugfs_create_bool("movable_pressure_observe_only", 0644,
			    madoki_debug_root,
			    &madoki_movable_pressure_observe_only);
	debugfs_create_bool("movable_pressure_execute_enabled", 0644,
			    madoki_debug_root,
			    &madoki_movable_pressure_execute_enabled);
	debugfs_create_bool("unmovable_pressure_enabled", 0644,
			    madoki_debug_root,
			    &madoki_unmovable_pressure_enabled);
	debugfs_create_bool("unmovable_pressure_observe_only", 0644,
			    madoki_debug_root,
			    &madoki_unmovable_pressure_observe_only);
	debugfs_create_bool("unmovable_pressure_execute_enabled", 0644,
			    madoki_debug_root,
			    &madoki_unmovable_pressure_execute_enabled);
	debugfs_create_bool("window_purity_audit_enabled", 0644,
			    madoki_debug_root,
			    &madoki_window_purity_audit_enabled);
	debugfs_create_bool("window_movable_evict_enabled", 0644,
			    madoki_debug_root,
			    &madoki_window_movable_evict_enabled);
	debugfs_create_bool("window_movable_evict_dryrun", 0644,
			    madoki_debug_root,
			    &madoki_window_movable_evict_dryrun);
	debugfs_create_bool("window_expand_boundary_prepare_enabled", 0644,
			    madoki_debug_root,
			    &madoki_window_expand_boundary_prepare_enabled);
	debugfs_create_bool("window_expand_boundary_drain_enabled", 0644,
			    madoki_debug_root,
			    &madoki_window_expand_boundary_drain_enabled);
	debugfs_create_bool("window_expand_boundary_thp_drain_enabled", 0644,
			    madoki_debug_root,
			    &madoki_window_expand_boundary_thp_drain_enabled);
	debugfs_create_u32("window_expand_trigger_phase", 0644,
			   madoki_debug_root,
			   &madoki_window_expand_trigger_phase);
	debugfs_create_u32("window_movable_evict_budget_pages", 0644,
			   madoki_debug_root,
			   &madoki_window_movable_evict_budget_pages);
	debugfs_create_u32("window_activation_max_pageblocks", 0644,
			   madoki_debug_root,
			   &madoki_window_activation_max_pageblocks);
	debugfs_create_u32("window_internal_refresh_scan_budget_pageblocks", 0644,
			   madoki_debug_root,
			   &madoki_window_internal_refresh_scan_budget_pageblocks);
	debugfs_create_u32("window_internal_refresh_adopt_budget_pageblocks", 0644,
			   madoki_debug_root,
			   &madoki_window_internal_refresh_adopt_budget_pageblocks);
	debugfs_create_u32("window_purity_audit_start_pb", 0644,
			   madoki_debug_root,
			   &madoki_window_purity_audit_start_pb);
	debugfs_create_u32("window_purity_audit_pageblocks", 0644,
			   madoki_debug_root,
			   &madoki_window_purity_audit_pageblocks);
	debugfs_create_u32("hygiene_max_cycles", 0644, madoki_debug_root,
			   &madoki_hygiene_max_cycles);
	debugfs_create_u32("movable_scheduler_max_cycles", 0644,
			   madoki_debug_root,
			   &madoki_movable_scheduler_max_cycles);
	debugfs_create_u32("movable_scheduler_max_pages_per_cycle", 0644,
			   madoki_debug_root,
			   &madoki_movable_scheduler_max_pages_per_cycle);
	debugfs_create_u32("movable_scheduler_max_runtime_ms", 0644,
			   madoki_debug_root,
			   &madoki_movable_scheduler_max_runtime_ms);
	debugfs_create_u32("movable_scheduler_interval_ms", 0644,
			   madoki_debug_root,
			   &madoki_movable_scheduler_interval_ms);
	debugfs_create_u32("movable_scheduler_retry_budget", 0644,
			   madoki_debug_root,
			   &madoki_movable_scheduler_retry_budget);
	debugfs_create_u32("movable_pressure_max_signals_per_epoch", 0644,
			   madoki_debug_root,
			   &madoki_movable_pressure_max_signals_per_epoch);
	debugfs_create_u32("movable_pressure_max_queue_depth", 0644,
			   madoki_debug_root,
			   &madoki_movable_pressure_max_queue_depth);
	debugfs_create_u32("movable_pressure_min_interval_ms", 0644,
			   madoki_debug_root,
			   &madoki_movable_pressure_min_interval_ms);
	debugfs_create_u32("unmovable_pressure_max_signals_per_epoch", 0644,
			   madoki_debug_root,
			   &madoki_unmovable_pressure_max_signals_per_epoch);
	debugfs_create_u32("unmovable_pressure_max_queue_depth", 0644,
			   madoki_debug_root,
			   &madoki_unmovable_pressure_max_queue_depth);
	debugfs_create_u32("unmovable_pressure_min_interval_ms", 0644,
			   madoki_debug_root,
			   &madoki_unmovable_pressure_min_interval_ms);
	debugfs_create_u32("unmovable_pressure_pending_timeout_ms", 0644,
			   madoki_debug_root,
			   &madoki_unmovable_pressure_pending_timeout_ms);
	debugfs_create_u32("window_movable_evict_batch_pages", 0644,
			   madoki_debug_root,
			   &madoki_window_movable_evict_batch_pages);
	debugfs_create_file("window_movable_evict_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_window_movable_evict_once_fops);
	debugfs_create_file("window_hygiene_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_window_hygiene_once_fops);
	debugfs_create_file("window_internal_refresh_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_window_internal_refresh_once_fops);
	debugfs_create_file("window_expand_boundary_prepare_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_window_expand_boundary_prepare_once_fops);
	debugfs_create_file("window_expand_boundary_drain_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_window_expand_boundary_drain_once_fops);
	debugfs_create_file("window_expand_boundary_thp_drain_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_window_expand_boundary_thp_drain_once_fops);
	debugfs_create_file("window_expand_boundary_consume_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_window_expand_boundary_consume_once_fops);
	debugfs_create_file("window_expand_debug_trigger_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_window_expand_debug_trigger_once_fops);
	debugfs_create_file("window_expand_reuse_previous_supply_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_window_expand_reuse_previous_supply_once_fops);
	debugfs_create_file("window_shrink_release_right_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_window_shrink_release_right_once_fops);
	debugfs_create_file("window_shrink_right_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_window_shrink_right_once_fops);
	debugfs_create_file("window_purity_audit_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_window_purity_audit_once_fops);
	debugfs_create_file("movable_exclusion_scan_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_movable_exclusion_scan_once_fops);
	debugfs_create_file("migration_dryrun_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_migration_dryrun_once_fops);
	debugfs_create_file("boundary_movable_seed_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_movable_seed_once_fops);
	debugfs_create_file("boundary_real_migration_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_real_migration_once_fops);
	debugfs_create_file("shrink_after_migration_right_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_shrink_after_migration_right_once_fops);
	debugfs_create_file("boundary_migrate_then_shrink_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_migrate_then_shrink_once_fops);
	debugfs_create_file("boundary_guarded_migrate_shrink_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_guarded_migrate_shrink_once_fops);
	debugfs_create_file("boundary_guarded_migrate_shrink_repeated_once",
			    0200, madoki_debug_root, NULL,
			    &madoki_boundary_guarded_migrate_shrink_repeated_once_fops);
	debugfs_create_file("boundary_refusal_branches_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_refusal_branches_once_fops);
	debugfs_create_file("boundary_worker_queue_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_worker_queue_once_fops);
	debugfs_create_file("boundary_worker_repeated_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_worker_repeated_once_fops);
	debugfs_create_file("boundary_worker_retry_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_worker_retry_once_fops);
	debugfs_create_file("boundary_worker_destlog_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_worker_destlog_once_fops);
	debugfs_create_file("boundary_worker_shrink_matrix_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_worker_shrink_matrix_once_fops);
	debugfs_create_file("boundary_worker_repollution_retry_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_worker_repollution_retry_once_fops);
	debugfs_create_file("boundary_worker_abort_after_classify_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_worker_abort_after_classify_once_fops);
	debugfs_create_file("boundary_worker_abort_after_migration_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_worker_abort_after_migration_once_fops);
	debugfs_create_file("boundary_worker_abort_after_reclassify_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_worker_abort_after_reclassify_once_fops);
	debugfs_create_file("boundary_worker_duplicate_queue_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_worker_duplicate_queue_once_fops);
	debugfs_create_file("boundary_worker_replay_completed_run_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_worker_replay_completed_run_once_fops);
	debugfs_create_file("boundary_worker_wrong_boundary_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_worker_wrong_boundary_once_fops);
	debugfs_create_file("boundary_worker_concurrent_stress_start", 0200,
			    madoki_debug_root, NULL,
			    &madoki_boundary_worker_concurrent_stress_start_fops);
	debugfs_create_file("boundary_worker_concurrent_stress_finish_success",
			    0200, madoki_debug_root, NULL,
			    &madoki_boundary_worker_concurrent_stress_finish_success_fops);
	debugfs_create_file("boundary_worker_events", 0444, madoki_debug_root,
			    NULL, &madoki_boundary_worker_events_fops);
	debugfs_create_file("boundary_worker_cycles", 0444, madoki_debug_root,
			    NULL, &madoki_boundary_worker_cycles_fops);
	debugfs_create_file("bounds_events", 0444, madoki_debug_root,
			    NULL, &madoki_bounds_events_fops);
	debugfs_create_file("policy_candidate_discovery_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_policy_candidate_discovery_once_fops);
	debugfs_create_file("policy_worker_queue_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_policy_worker_queue_once_fops);
	debugfs_create_file("policy_worker_repeated_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_policy_worker_repeated_once_fops);
	debugfs_create_file("policy_worker_wrong_boundary_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_policy_worker_wrong_boundary_once_fops);
	debugfs_create_file("policy_worker_repollution_retry_once", 0200,
			    madoki_debug_root, NULL,
			    &madoki_policy_worker_repollution_retry_once_fops);
	debugfs_create_file("policy_worker_concurrent_stress_start", 0200,
			    madoki_debug_root, NULL,
			    &madoki_policy_worker_concurrent_stress_start_fops);
	debugfs_create_file("policy_worker_concurrent_stress_finish_success",
			    0200, madoki_debug_root, NULL,
			    &madoki_policy_worker_concurrent_stress_finish_success_fops);
		debugfs_create_file("eventlog_epoch_reset", 0200,
				    madoki_debug_root, NULL,
				    &madoki_eventlog_epoch_reset_fops);
		debugfs_create_file("movable_migration_candidate_scan_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_migration_candidate_scan_once_fops);
		debugfs_create_file("anchor_observe_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_anchor_observe_once_fops);
		debugfs_create_file("anchor_drift_guard_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_anchor_drift_guard_once_fops);
		debugfs_create_file("anchor_movable_only_refusal_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_anchor_movable_only_refusal_once_fops);
		debugfs_create_file("adopt_movable_only_refusal_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_adopt_movable_only_refusal_once_fops);
		debugfs_create_file("expand_movable_only_refusal_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_expand_movable_only_refusal_once_fops);
		debugfs_create_file("normal_shrink_direct_refusal_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_normal_shrink_direct_refusal_once_fops);
		debugfs_create_file("movable_migration_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_migration_once_fops);
		debugfs_create_file("normal_shrink_after_migration_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_normal_shrink_after_migration_once_fops);
		debugfs_create_file("normal_migrate_shrink_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_normal_migrate_shrink_once_fops);
		debugfs_create_file("normal_migrate_shrink_repeated_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_normal_migrate_shrink_repeated_once_fops);
		debugfs_create_file("movable_reclassification_integrity_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_reclassification_integrity_once_fops);
		debugfs_create_file("movable_destination_safety_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_destination_safety_once_fops);
		debugfs_create_file("migrate_shrink_eventlog_summary_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_migrate_shrink_eventlog_summary_once_fops);
		debugfs_create_file("movable_refusal_internal_split_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_refusal_internal_split_once_fops);
		debugfs_create_file("hygiene_default_off_check_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_default_off_check_once_fops);
		debugfs_create_file("hygiene_enable_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_enable_once_fops);
		debugfs_create_file("hygiene_disable_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_disable_once_fops);
		debugfs_create_file("hygiene_epoch_reset_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_epoch_reset_once_fops);
		debugfs_create_file("hygiene_observe_movable_alloc_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_observe_movable_alloc_once_fops);
		debugfs_create_file("hygiene_pcp_movable_bypass_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_pcp_movable_bypass_once_fops);
		debugfs_create_file("hygiene_bulk_movable_bypass_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_bulk_movable_bypass_once_fops);
		debugfs_create_file("hygiene_direct_movable_bypass_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_direct_movable_bypass_once_fops);
		debugfs_create_file("hygiene_fallback_movable_bypass_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_fallback_movable_bypass_once_fops);
		debugfs_create_file("hygiene_expected_bypass_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_expected_bypass_once_fops);
		debugfs_create_file("hygiene_boundary_evacuation_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_boundary_evacuation_once_fops);
		debugfs_create_file("hygiene_internal_refresh_adopt_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_internal_refresh_adopt_once_fops);
		debugfs_create_file("hygiene_migrate_shrink_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_migrate_shrink_once_fops);
		debugfs_create_file("hygiene_repeated_migrate_shrink_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_repeated_migrate_shrink_once_fops);
		debugfs_create_file("hygiene_eventlog_summary_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_eventlog_summary_once_fops);
		debugfs_create_file("hygiene_refusal_internal_split_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_refusal_internal_split_once_fops);
		debugfs_create_file("hygiene_concurrent_stress_start", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_concurrent_stress_start_fops);
		debugfs_create_file("hygiene_concurrent_stress_finish_success", 0200,
				    madoki_debug_root, NULL,
				    &madoki_hygiene_concurrent_stress_finish_success_fops);
		debugfs_create_file("cache_validation_default_off_check_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_cache_validation_default_off_check_once_fops);
		debugfs_create_file("cache_validation_enable_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_cache_validation_enable_once_fops);
		debugfs_create_file("cache_validation_disable_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_cache_validation_disable_once_fops);
		debugfs_create_file("cache_pcp_transition_probe_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_cache_pcp_transition_probe_once_fops);
		debugfs_create_file("phase40_path_coverage_probe_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_phase40_path_coverage_probe_once_fops);
		debugfs_create_file("73ac_observability_reset", 0200,
				    madoki_debug_root, NULL,
				    &madoki_73ac_observability_reset_fops);
		debugfs_create_file("73ac_drain_pages_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_73ac_drain_pages_once_fops);
		debugfs_create_file("73ac_direct_seed_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_73ac_direct_seed_once_fops);
		debugfs_create_file("73ac_bestfit_seed_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_73ac_bestfit_seed_once_fops);
		debugfs_create_file("73ac_fallback_seed_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_73ac_fallback_seed_once_fops);
		debugfs_create_file("movable_scheduler_default_off_check_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_scheduler_default_off_check_once_fops);
		debugfs_create_file("movable_scheduler_enable_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_scheduler_enable_once_fops);
		debugfs_create_file("movable_scheduler_disable_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_scheduler_disable_once_fops);
		debugfs_create_file("movable_scheduler_trigger_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_scheduler_trigger_once_fops);
		debugfs_create_file("movable_scheduler_quiesce", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_scheduler_quiesce_fops);
		debugfs_create_file("movable_scheduler_epoch_reset", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_scheduler_epoch_reset_fops);
		debugfs_create_file("movable_scheduler_refusal_matrix_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_scheduler_refusal_matrix_once_fops);
		debugfs_create_file("movable_scheduler_concurrent_stress_start", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_scheduler_concurrent_stress_start_fops);
		debugfs_create_file("movable_scheduler_concurrent_stress_finish_success", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_scheduler_concurrent_stress_finish_success_fops);
		debugfs_create_file("movable_pressure_default_off_check_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_pressure_default_off_check_once_fops);
		debugfs_create_file("movable_pressure_observe_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_pressure_observe_once_fops);
		debugfs_create_file("movable_pressure_no_mutation_check_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_pressure_no_mutation_check_once_fops);
		debugfs_create_file("movable_pressure_quiesce", 0200,
				    madoki_debug_root, NULL,
				    &madoki_movable_pressure_quiesce_fops);
			debugfs_create_file("movable_pressure_epoch_reset", 0200,
					    madoki_debug_root, NULL,
					    &madoki_movable_pressure_epoch_reset_fops);
			debugfs_create_file("unmovable_pressure_default_off_check_once", 0200,
					    madoki_debug_root, NULL,
					    &madoki_unmovable_pressure_default_off_check_once_fops);
			debugfs_create_file("unmovable_pressure_observe_once", 0200,
					    madoki_debug_root, NULL,
					    &madoki_unmovable_pressure_observe_once_fops);
			debugfs_create_file("unmovable_pressure_no_mutation_check_once", 0200,
					    madoki_debug_root, NULL,
					    &madoki_unmovable_pressure_no_mutation_check_once_fops);
			debugfs_create_file("unmovable_pressure_quiesce", 0200,
					    madoki_debug_root, NULL,
					    &madoki_unmovable_pressure_quiesce_fops);
			debugfs_create_file("unmovable_pressure_epoch_reset", 0200,
					    madoki_debug_root, NULL,
					    &madoki_unmovable_pressure_epoch_reset_fops);
			debugfs_create_file("unmovable_pressure_events", 0444,
					    madoki_debug_root, NULL,
					    &madoki_unmovable_pressure_events_fops);
			debugfs_create_file("freshstate_setup_once", 0200,
					    madoki_debug_root, NULL,
				    &madoki_freshstate_setup_once_fops);
		debugfs_create_file("freshstate_expand_chain_once", 0200,
				    madoki_debug_root, NULL,
				    &madoki_freshstate_expand_chain_once_fops);
		debugfs_create_file("policy_candidates", 0444, madoki_debug_root,
				    NULL, &madoki_policy_candidates_fops);
	debugfs_create_file("test_seed_expand_right", 0200,
			    madoki_debug_root, NULL,
			    &madoki_test_seed_expand_right_fops);
	debugfs_create_file("test_seed_append_right", 0200,
			    madoki_debug_root, NULL,
			    &madoki_test_seed_append_right_fops);
	debugfs_create_file("window_expand_counters_reset_after_seed", 0200,
			    madoki_debug_root, NULL,
			    &madoki_window_expand_counters_reset_after_seed_fops);
	debugfs_create_file("state", 0444, madoki_debug_root, NULL,
			    &madoki_state_fops);
	debugfs_create_file("73ac_real_path_events", 0444, madoki_debug_root,
			    NULL, &madoki_73ac_real_path_events_fops);
	debugfs_create_file("73ac_bestfit_events", 0444, madoki_debug_root,
			    NULL, &madoki_73ac_bestfit_events_fops);
	debugfs_create_file("fix1_request_summaries", 0444, madoki_debug_root,
			    NULL, &madoki_fix1_request_summaries_fops);
	debugfs_create_file("73ac_bestfit_matrix", 0444, madoki_debug_root,
			    NULL, &madoki_73ac_bestfit_matrix_fops);
	debugfs_create_file("movable_scheduler_state", 0444,
			    madoki_debug_root, NULL, &madoki_state_fops);
	debugfs_create_file("counters", 0444, madoki_debug_root, NULL,
			    &madoki_counters_fops);
	debugfs_create_file("movable_pressure_state", 0444,
			    madoki_debug_root, NULL, &madoki_counters_fops);
	debugfs_create_file("unmovable_pressure_state", 0444,
			    madoki_debug_root, NULL, &madoki_counters_fops);
	debugfs_create_file("boundary_drain_trace", 0444, madoki_debug_root,
			    NULL, &madoki_boundary_drain_trace_fops);
	debugfs_create_file("window_expand_target_inventory", 0444,
			    madoki_debug_root, NULL,
			    &madoki_window_expand_target_inventory_debug_fops);
	debugfs_create_file("extents", 0444, madoki_debug_root, NULL,
			    &madoki_extents_fops);
	debugfs_create_file("check", 0444, madoki_debug_root, NULL,
			    &madoki_check_fops);
	debugfs_create_file("density", 0444, madoki_debug_root, NULL,
			    &madoki_density_fops);
	debugfs_create_file("quality", 0444, madoki_debug_root, NULL,
			    &madoki_quality_fops);
	return 0;
}

module_init(madoki_debugfs_init);
#endif

static const struct seq_operations fragmentation_op = {
	.start	= frag_start,
	.next	= frag_next,
	.stop	= frag_stop,
	.show	= frag_show,
};

static const struct seq_operations pagetypeinfo_op = {
	.start	= frag_start,
	.next	= frag_next,
	.stop	= frag_stop,
	.show	= pagetypeinfo_show,
};

static bool is_zone_first_populated(pg_data_t *pgdat, struct zone *zone)
{
	int zid;

	for (zid = 0; zid < MAX_NR_ZONES; zid++) {
		struct zone *compare = &pgdat->node_zones[zid];

		if (populated_zone(compare))
			return zone == compare;
	}

	return false;
}

static void zoneinfo_show_print(struct seq_file *m, pg_data_t *pgdat,
							struct zone *zone)
{
	int i;
	seq_printf(m, "Node %d, zone %8s", pgdat->node_id, zone->name);
	if (is_zone_first_populated(pgdat, zone)) {
		seq_printf(m, "\n  per-node stats");
		for (i = 0; i < NR_VM_NODE_STAT_ITEMS; i++) {
			unsigned long pages = node_page_state_pages(pgdat, i);

			if (vmstat_item_print_in_thp(i))
				pages /= HPAGE_PMD_NR;
			seq_printf(m, "\n      %-12s %lu", node_stat_name(i),
				   pages);
		}
	}
	seq_printf(m,
		   "\n  pages free     %lu"
		   "\n        boost    %lu"
		   "\n        min      %lu"
		   "\n        low      %lu"
		   "\n        high     %lu"
		   "\n        promo    %lu"
		   "\n        spanned  %lu"
		   "\n        present  %lu"
		   "\n        managed  %lu"
		   "\n        cma      %lu",
		   zone_page_state(zone, NR_FREE_PAGES),
		   zone->watermark_boost,
		   min_wmark_pages(zone),
		   low_wmark_pages(zone),
		   high_wmark_pages(zone),
		   promo_wmark_pages(zone),
		   zone->spanned_pages,
		   zone->present_pages,
		   zone_managed_pages(zone),
		   zone_cma_pages(zone));

	seq_printf(m,
		   "\n        protection: (%ld",
		   zone->lowmem_reserve[0]);
	for (i = 1; i < ARRAY_SIZE(zone->lowmem_reserve); i++)
		seq_printf(m, ", %ld", zone->lowmem_reserve[i]);
	seq_putc(m, ')');

	/* If unpopulated, no other information is useful */
	if (!populated_zone(zone)) {
		seq_putc(m, '\n');
		return;
	}

	for (i = 0; i < NR_VM_ZONE_STAT_ITEMS; i++)
		seq_printf(m, "\n      %-12s %lu", zone_stat_name(i),
			   zone_page_state(zone, i));

#ifdef CONFIG_NUMA
	fold_vm_zone_numa_events(zone);
	for (i = 0; i < NR_VM_NUMA_EVENT_ITEMS; i++)
		seq_printf(m, "\n      %-12s %lu", numa_stat_name(i),
			   zone_numa_event_state(zone, i));
#endif

	seq_printf(m, "\n  pagesets");
	for_each_online_cpu(i) {
		struct per_cpu_pages *pcp;
		struct per_cpu_zonestat __maybe_unused *pzstats;

		pcp = per_cpu_ptr(zone->per_cpu_pageset, i);
		seq_printf(m,
			   "\n    cpu: %i"
			   "\n              count: %i"
			   "\n              high:  %i"
			   "\n              batch: %i",
			   i,
			   pcp->count,
			   pcp->high,
			   pcp->batch);
#ifdef CONFIG_SMP
		pzstats = per_cpu_ptr(zone->per_cpu_zonestats, i);
		seq_printf(m, "\n  vm stats threshold: %d",
				pzstats->stat_threshold);
#endif
	}
	seq_printf(m,
		   "\n  node_unreclaimable:  %u"
		   "\n  start_pfn:           %lu",
		   pgdat->kswapd_failures >= MAX_RECLAIM_RETRIES,
		   zone->zone_start_pfn);
	seq_putc(m, '\n');
}

/*
 * Output information about zones in @pgdat.  All zones are printed regardless
 * of whether they are populated or not: lowmem_reserve_ratio operates on the
 * set of all zones and userspace would not be aware of such zones if they are
 * suppressed here (zoneinfo displays the effect of lowmem_reserve_ratio).
 */
static int zoneinfo_show(struct seq_file *m, void *arg)
{
	pg_data_t *pgdat = (pg_data_t *)arg;
	walk_zones_in_node(m, pgdat, false, false, zoneinfo_show_print);
	return 0;
}

static const struct seq_operations zoneinfo_op = {
	.start	= frag_start, /* iterate over all zones. The same as in
			       * fragmentation. */
	.next	= frag_next,
	.stop	= frag_stop,
	.show	= zoneinfo_show,
};

#define NR_VMSTAT_ITEMS (NR_VM_ZONE_STAT_ITEMS + \
			 NR_VM_NUMA_EVENT_ITEMS + \
			 NR_VM_NODE_STAT_ITEMS + \
			 NR_VM_STAT_ITEMS + \
			 (IS_ENABLED(CONFIG_VM_EVENT_COUNTERS) ? \
			  NR_VM_EVENT_ITEMS : 0))

static void *vmstat_start(struct seq_file *m, loff_t *pos)
{
	unsigned long *v;
	int i;

	if (*pos >= NR_VMSTAT_ITEMS)
		return NULL;

	BUILD_BUG_ON(ARRAY_SIZE(vmstat_text) < NR_VMSTAT_ITEMS);
	fold_vm_numa_events();
	v = kmalloc_array(NR_VMSTAT_ITEMS, sizeof(unsigned long), GFP_KERNEL);
	m->private = v;
	if (!v)
		return ERR_PTR(-ENOMEM);
	for (i = 0; i < NR_VM_ZONE_STAT_ITEMS; i++)
		v[i] = global_zone_page_state(i);
	v += NR_VM_ZONE_STAT_ITEMS;

#ifdef CONFIG_NUMA
	for (i = 0; i < NR_VM_NUMA_EVENT_ITEMS; i++)
		v[i] = global_numa_event_state(i);
	v += NR_VM_NUMA_EVENT_ITEMS;
#endif

	for (i = 0; i < NR_VM_NODE_STAT_ITEMS; i++) {
		v[i] = global_node_page_state_pages(i);
		if (vmstat_item_print_in_thp(i))
			v[i] /= HPAGE_PMD_NR;
	}
	v += NR_VM_NODE_STAT_ITEMS;

	global_dirty_limits(v + NR_DIRTY_BG_THRESHOLD,
			    v + NR_DIRTY_THRESHOLD);
	v[NR_MEMMAP_PAGES] = atomic_long_read(&nr_memmap_pages);
	v[NR_MEMMAP_BOOT_PAGES] = atomic_long_read(&nr_memmap_boot_pages);
	v += NR_VM_STAT_ITEMS;

#ifdef CONFIG_VM_EVENT_COUNTERS
	all_vm_events(v);
	v[PGPGIN] /= 2;		/* sectors -> kbytes */
	v[PGPGOUT] /= 2;
#endif
	return (unsigned long *)m->private + *pos;
}

static void *vmstat_next(struct seq_file *m, void *arg, loff_t *pos)
{
	(*pos)++;
	if (*pos >= NR_VMSTAT_ITEMS)
		return NULL;
	return (unsigned long *)m->private + *pos;
}

static int vmstat_show(struct seq_file *m, void *arg)
{
	unsigned long *l = arg;
	unsigned long off = l - (unsigned long *)m->private;

	seq_puts(m, vmstat_text[off]);
	seq_put_decimal_ull(m, " ", *l);
	seq_putc(m, '\n');

	if (off == NR_VMSTAT_ITEMS - 1) {
		/*
		 * We've come to the end - add any deprecated counters to avoid
		 * breaking userspace which might depend on them being present.
		 */
		seq_puts(m, "nr_unstable 0\n");
	}
	return 0;
}

static void vmstat_stop(struct seq_file *m, void *arg)
{
	kfree(m->private);
	m->private = NULL;
}

static const struct seq_operations vmstat_op = {
	.start	= vmstat_start,
	.next	= vmstat_next,
	.stop	= vmstat_stop,
	.show	= vmstat_show,
};
#endif /* CONFIG_PROC_FS */

#ifdef CONFIG_SMP
static DEFINE_PER_CPU(struct delayed_work, vmstat_work);
int sysctl_stat_interval __read_mostly = HZ;

#ifdef CONFIG_PROC_FS
static void refresh_vm_stats(struct work_struct *work)
{
	refresh_cpu_vm_stats(true);
}

int vmstat_refresh(const struct ctl_table *table, int write,
		   void *buffer, size_t *lenp, loff_t *ppos)
{
	long val;
	int err;
	int i;

	/*
	 * The regular update, every sysctl_stat_interval, may come later
	 * than expected: leaving a significant amount in per_cpu buckets.
	 * This is particularly misleading when checking a quantity of HUGE
	 * pages, immediately after running a test.  /proc/sys/vm/stat_refresh,
	 * which can equally be echo'ed to or cat'ted from (by root),
	 * can be used to update the stats just before reading them.
	 *
	 * Oh, and since global_zone_page_state() etc. are so careful to hide
	 * transiently negative values, report an error here if any of
	 * the stats is negative, so we know to go looking for imbalance.
	 */
	err = schedule_on_each_cpu(refresh_vm_stats);
	if (err)
		return err;
	for (i = 0; i < NR_VM_ZONE_STAT_ITEMS; i++) {
		/*
		 * Skip checking stats known to go negative occasionally.
		 */
		switch (i) {
		case NR_ZONE_WRITE_PENDING:
		case NR_FREE_CMA_PAGES:
			continue;
		}
		val = atomic_long_read(&vm_zone_stat[i]);
		if (val < 0) {
			pr_warn("%s: %s %ld\n",
				__func__, zone_stat_name(i), val);
		}
	}
	for (i = 0; i < NR_VM_NODE_STAT_ITEMS; i++) {
		/*
		 * Skip checking stats known to go negative occasionally.
		 */
		switch (i) {
		case NR_WRITEBACK:
			continue;
		}
		val = atomic_long_read(&vm_node_stat[i]);
		if (val < 0) {
			pr_warn("%s: %s %ld\n",
				__func__, node_stat_name(i), val);
		}
	}
	if (write)
		*ppos += *lenp;
	else
		*lenp = 0;
	return 0;
}
#endif /* CONFIG_PROC_FS */

static void vmstat_update(struct work_struct *w)
{
	if (refresh_cpu_vm_stats(true)) {
		/*
		 * Counters were updated so we expect more updates
		 * to occur in the future. Keep on running the
		 * update worker thread.
		 */
		queue_delayed_work_on(smp_processor_id(), mm_percpu_wq,
				this_cpu_ptr(&vmstat_work),
				round_jiffies_relative(sysctl_stat_interval));
	}
}

/*
 * Check if the diffs for a certain cpu indicate that
 * an update is needed.
 */
static bool need_update(int cpu)
{
	pg_data_t *last_pgdat = NULL;
	struct zone *zone;

	for_each_populated_zone(zone) {
		struct per_cpu_zonestat *pzstats = per_cpu_ptr(zone->per_cpu_zonestats, cpu);
		struct per_cpu_nodestat *n;

		/*
		 * The fast way of checking if there are any vmstat diffs.
		 */
		if (memchr_inv(pzstats->vm_stat_diff, 0, sizeof(pzstats->vm_stat_diff)))
			return true;

		if (last_pgdat == zone->zone_pgdat)
			continue;
		last_pgdat = zone->zone_pgdat;
		n = per_cpu_ptr(zone->zone_pgdat->per_cpu_nodestats, cpu);
		if (memchr_inv(n->vm_node_stat_diff, 0, sizeof(n->vm_node_stat_diff)))
			return true;
	}
	return false;
}

/*
 * Switch off vmstat processing and then fold all the remaining differentials
 * until the diffs stay at zero. The function is used by NOHZ and can only be
 * invoked when tick processing is not active.
 */
void quiet_vmstat(void)
{
	if (system_state != SYSTEM_RUNNING)
		return;

	if (!delayed_work_pending(this_cpu_ptr(&vmstat_work)))
		return;

	if (!need_update(smp_processor_id()))
		return;

	/*
	 * Just refresh counters and do not care about the pending delayed
	 * vmstat_update. It doesn't fire that often to matter and canceling
	 * it would be too expensive from this path.
	 * vmstat_shepherd will take care about that for us.
	 */
	refresh_cpu_vm_stats(false);
}

/*
 * Shepherd worker thread that checks the
 * differentials of processors that have their worker
 * threads for vm statistics updates disabled because of
 * inactivity.
 */
static void vmstat_shepherd(struct work_struct *w);

static DECLARE_DEFERRABLE_WORK(shepherd, vmstat_shepherd);

static void vmstat_shepherd(struct work_struct *w)
{
	int cpu;

	cpus_read_lock();
	/* Check processors whose vmstat worker threads have been disabled */
	for_each_online_cpu(cpu) {
		struct delayed_work *dw = &per_cpu(vmstat_work, cpu);

		/*
		 * In kernel users of vmstat counters either require the precise value and
		 * they are using zone_page_state_snapshot interface or they can live with
		 * an imprecision as the regular flushing can happen at arbitrary time and
		 * cumulative error can grow (see calculate_normal_threshold).
		 *
		 * From that POV the regular flushing can be postponed for CPUs that have
		 * been isolated from the kernel interference without critical
		 * infrastructure ever noticing. Skip regular flushing from vmstat_shepherd
		 * for all isolated CPUs to avoid interference with the isolated workload.
		 */
		if (cpu_is_isolated(cpu))
			continue;

		if (!delayed_work_pending(dw) && need_update(cpu))
			queue_delayed_work_on(cpu, mm_percpu_wq, dw, 0);

		cond_resched();
	}
	cpus_read_unlock();

	schedule_delayed_work(&shepherd,
		round_jiffies_relative(sysctl_stat_interval));
}

static void __init start_shepherd_timer(void)
{
	int cpu;

	for_each_possible_cpu(cpu)
		INIT_DEFERRABLE_WORK(per_cpu_ptr(&vmstat_work, cpu),
			vmstat_update);

	schedule_delayed_work(&shepherd,
		round_jiffies_relative(sysctl_stat_interval));
}

static void __init init_cpu_node_state(void)
{
	int node;

	for_each_online_node(node) {
		if (!cpumask_empty(cpumask_of_node(node)))
			node_set_state(node, N_CPU);
	}
}

static int vmstat_cpu_online(unsigned int cpu)
{
	refresh_zone_stat_thresholds();

	if (!node_state(cpu_to_node(cpu), N_CPU)) {
		node_set_state(cpu_to_node(cpu), N_CPU);
	}

	return 0;
}

static int vmstat_cpu_down_prep(unsigned int cpu)
{
	cancel_delayed_work_sync(&per_cpu(vmstat_work, cpu));
	return 0;
}

static int vmstat_cpu_dead(unsigned int cpu)
{
	const struct cpumask *node_cpus;
	int node;

	node = cpu_to_node(cpu);

	refresh_zone_stat_thresholds();
	node_cpus = cpumask_of_node(node);
	if (!cpumask_empty(node_cpus))
		return 0;

	node_clear_state(node, N_CPU);

	return 0;
}

#endif

struct workqueue_struct *mm_percpu_wq;

void __init init_mm_internals(void)
{
	int ret __maybe_unused;

	mm_percpu_wq = alloc_workqueue("mm_percpu_wq", WQ_MEM_RECLAIM, 0);

#ifdef CONFIG_SMP
	ret = cpuhp_setup_state_nocalls(CPUHP_MM_VMSTAT_DEAD, "mm/vmstat:dead",
					NULL, vmstat_cpu_dead);
	if (ret < 0)
		pr_err("vmstat: failed to register 'dead' hotplug state\n");

	ret = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN, "mm/vmstat:online",
					vmstat_cpu_online,
					vmstat_cpu_down_prep);
	if (ret < 0)
		pr_err("vmstat: failed to register 'online' hotplug state\n");

	cpus_read_lock();
	init_cpu_node_state();
	cpus_read_unlock();

	start_shepherd_timer();
#endif
#ifdef CONFIG_PROC_FS
	proc_create_seq("buddyinfo", 0444, NULL, &fragmentation_op);
	proc_create_seq("pagetypeinfo", 0400, NULL, &pagetypeinfo_op);
	proc_create_seq("vmstat", 0444, NULL, &vmstat_op);
	proc_create_seq("zoneinfo", 0444, NULL, &zoneinfo_op);
#endif
}

#if defined(CONFIG_DEBUG_FS) && defined(CONFIG_COMPACTION)

/*
 * Return an index indicating how much of the available free memory is
 * unusable for an allocation of the requested size.
 */
static int unusable_free_index(unsigned int order,
				struct contig_page_info *info)
{
	/* No free memory is interpreted as all free memory is unusable */
	if (info->free_pages == 0)
		return 1000;

	/*
	 * Index should be a value between 0 and 1. Return a value to 3
	 * decimal places.
	 *
	 * 0 => no fragmentation
	 * 1 => high fragmentation
	 */
	return div_u64((info->free_pages - (info->free_blocks_suitable << order)) * 1000ULL, info->free_pages);

}

static void unusable_show_print(struct seq_file *m,
					pg_data_t *pgdat, struct zone *zone)
{
	unsigned int order;
	int index;
	struct contig_page_info info;

	seq_printf(m, "Node %d, zone %8s ",
				pgdat->node_id,
				zone->name);
	for (order = 0; order < NR_PAGE_ORDERS; ++order) {
		fill_contig_page_info(zone, order, &info);
		index = unusable_free_index(order, &info);
		seq_printf(m, "%d.%03d ", index / 1000, index % 1000);
	}

	seq_putc(m, '\n');
}

/*
 * Display unusable free space index
 *
 * The unusable free space index measures how much of the available free
 * memory cannot be used to satisfy an allocation of a given size and is a
 * value between 0 and 1. The higher the value, the more of free memory is
 * unusable and by implication, the worse the external fragmentation is. This
 * can be expressed as a percentage by multiplying by 100.
 */
static int unusable_show(struct seq_file *m, void *arg)
{
	pg_data_t *pgdat = (pg_data_t *)arg;

	/* check memoryless node */
	if (!node_state(pgdat->node_id, N_MEMORY))
		return 0;

	walk_zones_in_node(m, pgdat, true, false, unusable_show_print);

	return 0;
}

static const struct seq_operations unusable_sops = {
	.start	= frag_start,
	.next	= frag_next,
	.stop	= frag_stop,
	.show	= unusable_show,
};

DEFINE_SEQ_ATTRIBUTE(unusable);

static void extfrag_show_print(struct seq_file *m,
					pg_data_t *pgdat, struct zone *zone)
{
	unsigned int order;
	int index;

	/* Alloc on stack as interrupts are disabled for zone walk */
	struct contig_page_info info;

	seq_printf(m, "Node %d, zone %8s ",
				pgdat->node_id,
				zone->name);
	for (order = 0; order < NR_PAGE_ORDERS; ++order) {
		fill_contig_page_info(zone, order, &info);
		index = __fragmentation_index(order, &info);
		seq_printf(m, "%2d.%03d ", index / 1000, index % 1000);
	}

	seq_putc(m, '\n');
}

/*
 * Display fragmentation index for orders that allocations would fail for
 */
static int extfrag_show(struct seq_file *m, void *arg)
{
	pg_data_t *pgdat = (pg_data_t *)arg;

	walk_zones_in_node(m, pgdat, true, false, extfrag_show_print);

	return 0;
}

static const struct seq_operations extfrag_sops = {
	.start	= frag_start,
	.next	= frag_next,
	.stop	= frag_stop,
	.show	= extfrag_show,
};

DEFINE_SEQ_ATTRIBUTE(extfrag);

static int __init extfrag_debug_init(void)
{
	struct dentry *extfrag_debug_root;

	extfrag_debug_root = debugfs_create_dir("extfrag", NULL);

	debugfs_create_file("unusable_index", 0444, extfrag_debug_root, NULL,
			    &unusable_fops);

	debugfs_create_file("extfrag_index", 0444, extfrag_debug_root, NULL,
			    &extfrag_fops);

	return 0;
}

module_init(extfrag_debug_init);

#endif
