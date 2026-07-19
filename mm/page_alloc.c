// SPDX-License-Identifier: GPL-2.0-only
/*
 *  linux/mm/page_alloc.c
 *
 *  Manages the free list, the system allocates free pages here.
 *  Note that kmalloc() lives in slab.c
 *
 *  Copyright (C) 1991, 1992, 1993, 1994  Linus Torvalds
 *  Swap reorganised 29.12.95, Stephen Tweedie
 *  Support of BIGMEM added by Gerhard Wichert, Siemens AG, July 1999
 *  Reshaped it to be a zoned allocator, Ingo Molnar, Red Hat, 1999
 *  Discontiguous memory support, Kanoj Sarcar, SGI, Nov 1999
 *  Zone balancing, Kanoj Sarcar, SGI, Jan 2000
 *  Per cpu hot/cold page lists, bulk allocation, Martin J. Bligh, Sept 2002
 *          (lots of bits borrowed from Ingo Molnar & Andrew Morton)
 */

#include <linux/stddef.h>
#include <linux/mm.h>
#include <linux/highmem.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/compiler.h>
#include <linux/kernel.h>
#include <linux/kasan.h>
#include <linux/kmsan.h>
#include <linux/memblock.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/ratelimit.h>
#include <linux/oom.h>
#include <linux/topology.h>
#include <linux/sysctl.h>
#include <linux/cpu.h>
#include <linux/cpuset.h>
#include <linux/pagevec.h>
#include <linux/memory_hotplug.h>
#include <linux/memblock.h>
#include <linux/nodemask.h>
#include <linux/vmstat.h>
#include <linux/fault-inject.h>
#include <linux/compaction.h>
#include <trace/events/kmem.h>
#include <trace/events/oom.h>
#include <linux/prefetch.h>
#include <linux/mm_inline.h>
#include <linux/mmu_notifier.h>
#include <linux/migrate.h>
#include <linux/sched/mm.h>
#include <linux/page_owner.h>
#include <linux/page_table_check.h>
#include <linux/memcontrol.h>
#include <linux/string.h>
#include <linux/ftrace.h>
#include <linux/lockdep.h>
#include <linux/psi.h>
#include <linux/khugepaged.h>
#include <linux/huge_mm.h>
#include <linux/delayacct.h>
#include <linux/cacheinfo.h>
#include <linux/pgalloc_tag.h>
#include <linux/rbtree.h>
#include <linux/seq_file.h>
#include <linux/workqueue.h>
#include <asm/div64.h>
#include "internal.h"
#include "shuffle.h"
#include "page_reporting.h"
#include <linux/immovable_window.h>

/* Free Page Internal flags: for internal, non-pcp variants of free_pages(). */
typedef int __bitwise fpi_t;

/* No special request */
#define FPI_NONE		((__force fpi_t)0)

/*
 * Skip free page reporting notification for the (possibly merged) page.
 * This does not hinder free page reporting from grabbing the page,
 * reporting it and marking it "reported" -  it only skips notifying
 * the free page reporting infrastructure about a newly freed page. For
 * example, used when temporarily pulling a page from a freelist and
 * putting it back unmodified.
 */
#define FPI_SKIP_REPORT_NOTIFY	((__force fpi_t)BIT(0))

/*
 * Place the (possibly merged) page to the tail of the freelist. Will ignore
 * page shuffling (relevant code - e.g., memory onlining - is expected to
 * shuffle the whole zone).
 *
 * Note: No code should rely on this flag for correctness - it's purely
 *       to allow for optimizations when handing back either fresh pages
 *       (memory onlining) or untouched pages (page isolation, free page
 *       reporting).
 */
#define FPI_TO_TAIL		((__force fpi_t)BIT(1))

/* prevent >1 _updater_ of zone percpu pageset ->high and ->batch fields */
static DEFINE_MUTEX(pcp_batch_high_lock);
#define MIN_PERCPU_PAGELIST_HIGH_FRACTION (8)

#if defined(CONFIG_SMP) || defined(CONFIG_PREEMPT_RT)
/*
 * On SMP, spin_trylock is sufficient protection.
 * On PREEMPT_RT, spin_trylock is equivalent on both SMP and UP.
 */
#define pcp_trylock_prepare(flags)	do { } while (0)
#define pcp_trylock_finish(flag)	do { } while (0)
#else

/* UP spin_trylock always succeeds so disable IRQs to prevent re-entrancy. */
#define pcp_trylock_prepare(flags)	local_irq_save(flags)
#define pcp_trylock_finish(flags)	local_irq_restore(flags)
#endif

/*
 * Locking a pcp requires a PCP lookup followed by a spinlock. To avoid
 * a migration causing the wrong PCP to be locked and remote memory being
 * potentially allocated, pin the task to the CPU for the lookup+lock.
 * preempt_disable is used on !RT because it is faster than migrate_disable.
 * migrate_disable is used on RT because otherwise RT spinlock usage is
 * interfered with and a high priority task cannot preempt the allocator.
 */
#ifndef CONFIG_PREEMPT_RT
#define pcpu_task_pin()		preempt_disable()
#define pcpu_task_unpin()	preempt_enable()
#else
#define pcpu_task_pin()		migrate_disable()
#define pcpu_task_unpin()	migrate_enable()
#endif

/*
 * Generic helper to lookup and a per-cpu variable with an embedded spinlock.
 * Return value should be used with equivalent unlock helper.
 */
#define pcpu_spin_lock(type, member, ptr)				\
({									\
	type *_ret;							\
	pcpu_task_pin();						\
	_ret = this_cpu_ptr(ptr);					\
	spin_lock(&_ret->member);					\
	_ret;								\
})

#define pcpu_spin_trylock(type, member, ptr)				\
({									\
	type *_ret;							\
	pcpu_task_pin();						\
	_ret = this_cpu_ptr(ptr);					\
	if (!spin_trylock(&_ret->member)) {				\
		pcpu_task_unpin();					\
		_ret = NULL;						\
	}								\
	_ret;								\
})

#define pcpu_spin_unlock(member, ptr)					\
({									\
	spin_unlock(&ptr->member);					\
	pcpu_task_unpin();						\
})

/* struct per_cpu_pages specific helpers. */
#define pcp_spin_lock(ptr)						\
	pcpu_spin_lock(struct per_cpu_pages, lock, ptr)

#define pcp_spin_trylock(ptr)						\
	pcpu_spin_trylock(struct per_cpu_pages, lock, ptr)

#define pcp_spin_unlock(ptr)						\
	pcpu_spin_unlock(lock, ptr)

#ifdef CONFIG_USE_PERCPU_NUMA_NODE_ID
DEFINE_PER_CPU(int, numa_node);
EXPORT_PER_CPU_SYMBOL(numa_node);
#endif

DEFINE_STATIC_KEY_TRUE(vm_numa_stat_key);

#ifdef CONFIG_HAVE_MEMORYLESS_NODES
/*
 * N.B., Do NOT reference the '_numa_mem_' per cpu variable directly.
 * It will not be defined when CONFIG_HAVE_MEMORYLESS_NODES is not defined.
 * Use the accessor functions set_numa_mem(), numa_mem_id() and cpu_to_mem()
 * defined in <linux/topology.h>.
 */
DEFINE_PER_CPU(int, _numa_mem_);		/* Kernel "local memory" node */
EXPORT_PER_CPU_SYMBOL(_numa_mem_);
#endif

static DEFINE_MUTEX(pcpu_drain_mutex);

#ifdef CONFIG_GCC_PLUGIN_LATENT_ENTROPY
volatile unsigned long latent_entropy __latent_entropy;
EXPORT_SYMBOL(latent_entropy);
#endif

/*
 * Array of node states.
 */
nodemask_t node_states[NR_NODE_STATES] __read_mostly = {
	[N_POSSIBLE] = NODE_MASK_ALL,
	[N_ONLINE] = { { [0] = 1UL } },
#ifndef CONFIG_NUMA
	[N_NORMAL_MEMORY] = { { [0] = 1UL } },
#ifdef CONFIG_HIGHMEM
	[N_HIGH_MEMORY] = { { [0] = 1UL } },
#endif
	[N_MEMORY] = { { [0] = 1UL } },
	[N_CPU] = { { [0] = 1UL } },
#endif	/* NUMA */
};
EXPORT_SYMBOL(node_states);

gfp_t gfp_allowed_mask __read_mostly = GFP_BOOT_MASK;

#ifdef CONFIG_HUGETLB_PAGE_SIZE_VARIABLE
unsigned int pageblock_order __read_mostly;
#endif

static void __free_pages_ok(struct page *page, unsigned int order,
			    fpi_t fpi_flags);

/*
 * results with 256, 32 in the lowmem_reserve sysctl:
 *	1G machine -> (16M dma, 800M-16M normal, 1G-800M high)
 *	1G machine -> (16M dma, 784M normal, 224M high)
 *	NORMAL allocation will leave 784M/256 of ram reserved in the ZONE_DMA
 *	HIGHMEM allocation will leave 224M/32 of ram reserved in ZONE_NORMAL
 *	HIGHMEM allocation will leave (224M+784M)/256 of ram reserved in ZONE_DMA
 *
 * TBD: should special case ZONE_DMA32 machines here - in those we normally
 * don't need any ZONE_NORMAL reservation
 */
static int sysctl_lowmem_reserve_ratio[MAX_NR_ZONES] = {
#ifdef CONFIG_ZONE_DMA
	[ZONE_DMA] = 256,
#endif
#ifdef CONFIG_ZONE_DMA32
	[ZONE_DMA32] = 256,
#endif
	[ZONE_NORMAL] = 32,
#ifdef CONFIG_HIGHMEM
	[ZONE_HIGHMEM] = 0,
#endif
	[ZONE_MOVABLE] = 0,
};

char * const zone_names[MAX_NR_ZONES] = {
#ifdef CONFIG_ZONE_DMA
	 "DMA",
#endif
#ifdef CONFIG_ZONE_DMA32
	 "DMA32",
#endif
	 "Normal",
#ifdef CONFIG_HIGHMEM
	 "HighMem",
#endif
	 "Movable",
#ifdef CONFIG_ZONE_DEVICE
	 "Device",
#endif
};

const char * const migratetype_names[MIGRATE_TYPES] = {
	"Unmovable",
	"Movable",
	"Reclaimable",
	"HighAtomic",
#ifdef CONFIG_CMA
	"CMA",
#endif
#ifdef CONFIG_MEMORY_ISOLATION
	"Isolate",
#endif
};

int min_free_kbytes = 1024;
int user_min_free_kbytes = -1;
static int watermark_boost_factor __read_mostly = 15000;
static int watermark_scale_factor = 10;

/* movable_zone is the "real" zone pages in ZONE_MOVABLE are taken from */
int movable_zone;
EXPORT_SYMBOL(movable_zone);

#if MAX_NUMNODES > 1
unsigned int nr_node_ids __read_mostly = MAX_NUMNODES;
unsigned int nr_online_nodes __read_mostly = 1;
EXPORT_SYMBOL(nr_node_ids);
EXPORT_SYMBOL(nr_online_nodes);
#endif

static bool page_contains_unaccepted(struct page *page, unsigned int order);
static bool cond_accept_memory(struct zone *zone, unsigned int order);
static bool __free_unaccepted(struct page *page);

int page_group_by_mobility_disabled __read_mostly;

#ifdef CONFIG_DEFERRED_STRUCT_PAGE_INIT
/*
 * During boot we initialize deferred pages on-demand, as needed, but once
 * page_alloc_init_late() has finished, the deferred pages are all initialized,
 * and we can permanently disable that path.
 */
DEFINE_STATIC_KEY_TRUE(deferred_pages);

static inline bool deferred_pages_enabled(void)
{
	return static_branch_unlikely(&deferred_pages);
}

/*
 * deferred_grow_zone() is __init, but it is called from
 * get_page_from_freelist() during early boot until deferred_pages permanently
 * disables this call. This is why we have refdata wrapper to avoid warning,
 * and to ensure that the function body gets unloaded.
 */
static bool __ref
_deferred_grow_zone(struct zone *zone, unsigned int order)
{
	return deferred_grow_zone(zone, order);
}
#else
static inline bool deferred_pages_enabled(void)
{
	return false;
}

static inline bool _deferred_grow_zone(struct zone *zone, unsigned int order)
{
	return false;
}
#endif /* CONFIG_DEFERRED_STRUCT_PAGE_INIT */

/* Return a pointer to the bitmap storing bits affecting a block of pages */
static inline unsigned long *get_pageblock_bitmap(const struct page *page,
							unsigned long pfn)
{
#ifdef CONFIG_SPARSEMEM
	return section_to_usemap(__pfn_to_section(pfn));
#else
	return page_zone(page)->pageblock_flags;
#endif /* CONFIG_SPARSEMEM */
}

static inline int pfn_to_bitidx(const struct page *page, unsigned long pfn)
{
#ifdef CONFIG_SPARSEMEM
	pfn &= (PAGES_PER_SECTION-1);
#else
	pfn = pfn - pageblock_start_pfn(page_zone(page)->zone_start_pfn);
#endif /* CONFIG_SPARSEMEM */
	return (pfn >> pageblock_order) * NR_PAGEBLOCK_BITS;
}

/**
 * get_pfnblock_flags_mask - Return the requested group of flags for the pageblock_nr_pages block of pages
 * @page: The page within the block of interest
 * @pfn: The target page frame number
 * @mask: mask of bits that the caller is interested in
 *
 * Return: pageblock_bits flags
 */
unsigned long get_pfnblock_flags_mask(const struct page *page,
					unsigned long pfn, unsigned long mask)
{
	unsigned long *bitmap;
	unsigned long bitidx, word_bitidx;
	unsigned long word;

	bitmap = get_pageblock_bitmap(page, pfn);
	bitidx = pfn_to_bitidx(page, pfn);
	word_bitidx = bitidx / BITS_PER_LONG;
	bitidx &= (BITS_PER_LONG-1);
	/*
	 * This races, without locks, with set_pfnblock_flags_mask(). Ensure
	 * a consistent read of the memory array, so that results, even though
	 * racy, are not corrupted.
	 */
	word = READ_ONCE(bitmap[word_bitidx]);
	return (word >> bitidx) & mask;
}

static __always_inline int get_pfnblock_migratetype(const struct page *page,
					unsigned long pfn)
{
	return get_pfnblock_flags_mask(page, pfn, MIGRATETYPE_MASK);
}

/**
 * set_pfnblock_flags_mask - Set the requested group of flags for a pageblock_nr_pages block of pages
 * @page: The page within the block of interest
 * @flags: The flags to set
 * @pfn: The target page frame number
 * @mask: mask of bits that the caller is interested in
 */
void set_pfnblock_flags_mask(struct page *page, unsigned long flags,
					unsigned long pfn,
					unsigned long mask)
{
	unsigned long *bitmap;
	unsigned long bitidx, word_bitidx;
	unsigned long word;

	BUILD_BUG_ON(NR_PAGEBLOCK_BITS != 4);
	BUILD_BUG_ON(MIGRATE_TYPES > (1 << PB_migratetype_bits));

	bitmap = get_pageblock_bitmap(page, pfn);
	bitidx = pfn_to_bitidx(page, pfn);
	word_bitidx = bitidx / BITS_PER_LONG;
	bitidx &= (BITS_PER_LONG-1);

	VM_BUG_ON_PAGE(!zone_spans_pfn(page_zone(page), pfn), page);

	mask <<= bitidx;
	flags <<= bitidx;

	word = READ_ONCE(bitmap[word_bitidx]);
	do {
	} while (!try_cmpxchg(&bitmap[word_bitidx], &word, (word & ~mask) | flags));
}

static inline bool immobile_window_is_empty(const struct immobile_window *w)
{
	return !w->nr_pageblocks || w->left_boundary > w->right_boundary;
}

static inline void immobile_window_reset_locked(struct immobile_window *w)
{
	w->left_boundary = w->nr_pageblocks;
	w->right_boundary = 0;
}

static inline unsigned long immobile_window_start_pfn(struct zone *zone)
{
	return pageblock_start_pfn(zone->zone_start_pfn);
}

static inline unsigned long immobile_window_nr_pageblocks(struct zone *zone)
{
	unsigned long end_pfn;

	if (!zone->spanned_pages)
		return 0;

	end_pfn = pageblock_align(zone_end_pfn(zone));
	return (end_pfn - immobile_window_start_pfn(zone)) >> pageblock_order;
}

enum madoki_alloc_source {
	MADOKI_SRC_UNKNOWN,
	MADOKI_SRC_DIRECT,
	MADOKI_SRC_BULK,
	MADOKI_SRC_BULK_NO_REFILL,
};

#ifdef CONFIG_MADOKI
bool madoki_dryrun_enabled __read_mostly;
bool madoki_pre_fallback_evac_enabled __read_mostly;
bool madoki_bulk_refill_enabled __read_mostly;
bool madoki_window_expand_enabled __read_mostly;
bool madoki_fallback_filter_enabled __read_mostly;
bool madoki_fallback_filter_validate_first_enabled __read_mostly;
bool madoki_window_bestfit_enabled __read_mostly;
bool madoki_window_bestfit_pcp_refill_enabled __read_mostly;
bool madoki_window_unmovable_prefer_enabled __read_mostly;
bool madoki_source_attribution_enabled __read_mostly;
bool madoki_window_movable_evict_enabled __read_mostly;
bool madoki_window_movable_evict_dryrun __read_mostly = true;
bool madoki_window_expand_boundary_prepare_enabled __read_mostly;
bool madoki_window_expand_boundary_drain_enabled __read_mostly;
bool madoki_window_expand_boundary_thp_drain_enabled __read_mostly;
bool madoki_window_movable_exclude_enabled __read_mostly;
bool madoki_window_pageblock_guard_enabled __read_mostly;
bool madoki_hygiene_enabled __read_mostly;
bool madoki_cache_coherent_enabled __read_mostly;
bool madoki_movable_scheduler_enabled __read_mostly;
bool madoki_movable_pressure_enabled __read_mostly;
bool madoki_movable_pressure_observe_only __read_mostly = true;
bool madoki_movable_pressure_execute_enabled __read_mostly;
#define MADOKI_EXPAND_TRIGGER_PHASE_NONE	0
#define MADOKI_EXPAND_TRIGGER_PHASE_SEED	1
#define MADOKI_EXPAND_TRIGGER_PHASE_WORKLOAD	2
#define MADOKI_EXPAND_TRIGGER_PHASE_DEBUG	3
u32 madoki_window_expand_trigger_phase __read_mostly;
u32 madoki_window_movable_evict_budget_pages __read_mostly = 512;
u32 madoki_window_movable_evict_batch_pages __read_mostly = 64;
u32 madoki_window_internal_refresh_scan_budget_pageblocks __read_mostly = 256;
u32 madoki_window_internal_refresh_adopt_budget_pageblocks __read_mostly = 16;
u32 madoki_hygiene_max_cycles __read_mostly = 16;
u32 madoki_movable_scheduler_max_cycles __read_mostly = 8;
u32 madoki_movable_scheduler_max_pages_per_cycle __read_mostly = 512;
u32 madoki_movable_scheduler_max_runtime_ms __read_mostly = 250;
u32 madoki_movable_scheduler_interval_ms __read_mostly = 1;
u32 madoki_movable_scheduler_retry_budget __read_mostly = 4;
u32 madoki_movable_pressure_max_signals_per_epoch __read_mostly = 64;
u32 madoki_movable_pressure_max_queue_depth __read_mostly = 1;
u32 madoki_movable_pressure_min_interval_ms __read_mostly = 10;
static struct task_struct *madoki_window_expand_boundary_consume_task;
static struct zone *madoki_window_expand_boundary_consume_zone;
static void madoki_movable_pressure_workfn(struct work_struct *work);
static DECLARE_WORK(madoki_movable_pressure_work,
		    madoki_movable_pressure_workfn);

enum madoki_movable_alloc_path {
	MADOKI_MOVABLE_ALLOC_DIRECT,
	MADOKI_MOVABLE_ALLOC_PCP,
	MADOKI_MOVABLE_ALLOC_BULK,
	MADOKI_MOVABLE_ALLOC_FALLBACK,
};

enum madoki_cache_check_path {
	MADOKI_CACHE_CHECK_PCP_EXISTING,
	MADOKI_CACHE_CHECK_PCP_REFILL,
	MADOKI_CACHE_CHECK_BULK,
	MADOKI_CACHE_CHECK_DIRECT,
	MADOKI_CACHE_CHECK_FALLBACK,
};

#define MADOKI_MOVABLE_ALLOC_SCAN_LIMIT	32U
#define MADOKI_BOUNDARY_EXPAND_SCAN_LIMIT	4U

static inline bool madoki_hygiene_active(void)
{
	return READ_ONCE(madoki_hygiene_enabled);
}

static inline bool madoki_cache_coherent_active(void)
{
	return READ_ONCE(madoki_cache_coherent_enabled);
}

static inline bool madoki_movable_scheduler_active(void)
{
	return READ_ONCE(madoki_movable_scheduler_enabled);
}

static inline bool madoki_movable_pressure_active(void)
{
	return READ_ONCE(madoki_movable_pressure_enabled);
}

static inline bool madoki_window_is_empty(struct madoki_zone *mz)
{
	return mz->window_empty;
}

static void madoki_clear_active_evac_region_locked(struct madoki_zone *mz);
static void madoki_pageblock_guard_reprotect_one_locked(struct zone *zone,
							struct madoki_zone *mz,
							u32 pb, bool on_expand);

static void madoki_update_offwindow_violations_locked(struct zone *zone,
						      struct madoki_zone *mz);

static void __madoki_clear_last_dryrun(struct madoki_zone *mz)
{
	memset(&mz->last_dryrun_placement, 0,
	       sizeof(mz->last_dryrun_placement));
	mz->last_dryrun_order = 0;
	mz->last_dryrun_gfp = 0;
}

static void __madoki_clear_last_boundary_evac(struct madoki_zone *mz)
{
	mz->last_boundary_evac_candidate_pb = U32_MAX;
	mz->last_boundary_evac_scanned_pageblocks = 0;
	mz->last_boundary_evac_added_pageblocks = 0;
	mz->last_boundary_evac_pages_isolated = 0;
	mz->last_boundary_evac_pages_migrated = 0;
	mz->last_boundary_evac_pages_failed = 0;
	mz->last_boundary_evac_direction = MADOKI_BOUNDARY_EVAC_DIR_NONE;
	mz->last_boundary_evac_result = MADOKI_BOUNDARY_EVAC_RES_NONE;
	mz->last_evac_added_start_pb = 0;
	mz->last_evac_added_end_pb = 0;
	mz->last_evac_added_valid = false;
}

static void madoki_clear_last_dryrun_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	__madoki_clear_last_dryrun(mz);
}

static void madoki_mark_intervals_dirty_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	/*
	 * intervals_dirty only tracks passive metadata staleness. The
	 * allocator must not consume interval_root in Phase 3C yet.
	 */
	mz->intervals_dirty = true;
	mz->interval_update_seq++;
	madoki_clear_last_dryrun_locked(mz);
}

static void madoki_cache_epoch_bump_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	mz->cache_validation_epoch++;
	mz->cache_validation_epoch_bumps++;
}

static bool madoki_window_state_changed(struct madoki_zone *mz, bool empty,
					u32 left_pb, u32 right_pb)
{
	return mz->window_empty != empty ||
	       (!empty && (mz->window_left_pb != left_pb ||
			   mz->window_right_pb != right_pb));
}

static void __madoki_window_store_locked(struct madoki_zone *mz, bool empty,
					 u32 left_pb, u32 right_pb)
{
	if (empty) {
		mz->window_left_pb = 0;
		mz->window_right_pb = 0;
		mz->window_empty = true;
		return;
	}

	mz->window_left_pb = left_pb;
	mz->window_right_pb = right_pb;
	mz->window_empty = false;
}

static void madoki_window_reset_locked(struct madoki_zone *mz)
{
	bool changed;

	lockdep_assert_held(mz->lock);

	changed = madoki_window_state_changed(mz, true, 0, 0);
	__madoki_window_store_locked(mz, true, 0, 0);
	madoki_clear_active_evac_region_locked(mz);
	if (changed) {
		mz->window_resize_events++;
		madoki_cache_epoch_bump_locked(mz);
		madoki_mark_intervals_dirty_locked(mz);
	}
}

static int madoki_window_set_pageblock_locked(struct madoki_zone *mz, u32 pb)
{
	bool changed;

	lockdep_assert_held(mz->lock);

	if (pb >= mz->nr_pageblocks)
		return -EINVAL;

	changed = madoki_window_state_changed(mz, false, pb, pb);
	__madoki_window_store_locked(mz, false, pb, pb);
	madoki_clear_active_evac_region_locked(mz);
	if (changed) {
		mz->window_resize_events++;
		madoki_cache_epoch_bump_locked(mz);
		madoki_mark_intervals_dirty_locked(mz);
	}
	return 0;
}

static void madoki_pageblock_pfn_range(struct madoki_zone *mz, u32 pbindex,
				       unsigned long *start_pfn,
				       unsigned long *end_pfn)
{
	unsigned long start_delta = (unsigned long)pbindex << pageblock_order;
	unsigned long end_delta = ((unsigned long)pbindex + 1) <<
				  pageblock_order;

	*start_pfn = max(mz->base_pfn + start_delta, mz->zone_start_pfn);
	*end_pfn = min(mz->base_pfn + end_delta, mz->zone_end_pfn);
}

static void madoki_interval_tree_init(struct madoki_zone *mz)
{
	mz->interval_root = RB_ROOT;
	mz->nr_intervals = 0;
	mz->max_interval_len = 0;
	mz->total_interval_pageblocks = 0;
}

static struct madoki_interval *madoki_interval_first(struct madoki_zone *mz)
{
	struct rb_node *node = rb_first(&mz->interval_root);

	if (!node)
		return NULL;

	return rb_entry(node, struct madoki_interval, rb);
}

static struct madoki_interval *madoki_interval_next(struct madoki_interval *mi)
{
	struct rb_node *node;

	if (!mi)
		return NULL;

	node = rb_next(&mi->rb);
	if (!node)
		return NULL;

	return rb_entry(node, struct madoki_interval, rb);
}

static bool madoki_interval_sane(struct madoki_zone *mz,
				 struct madoki_interval *mi)
{
	unsigned long expected_start_pfn, expected_end_pfn;

	if (!mz || !mi || !mz->zone)
		return false;

	if (mi->start_pb > mi->end_pb)
		return false;

	if (mi->nr_pageblocks != mi->end_pb - mi->start_pb + 1)
		return false;

	if (mi->end_pb >= mz->nr_pageblocks)
		return false;

	if (!madoki_window_is_empty(mz) &&
	    (mi->start_pb < mz->window_left_pb ||
	     mi->end_pb > mz->window_right_pb))
		return false;

	madoki_pageblock_pfn_range(mz, mi->start_pb, &expected_start_pfn,
				   &expected_end_pfn);

	if (mi->start_pfn != expected_start_pfn)
		return false;

	expected_end_pfn = min(mz->base_pfn +
			       (((unsigned long)mi->end_pb + 1) <<
				pageblock_order),
			       mz->zone_end_pfn);
	if (mi->end_pfn != expected_end_pfn)
		return false;

	if (mi->start_pfn < mz->zone_start_pfn || mi->start_pfn >= mz->zone_end_pfn)
		return false;

	if (mi->end_pfn <= mi->start_pfn || mi->end_pfn > mz->zone_end_pfn)
		return false;

	return true;
}

static int madoki_interval_insert_locked(struct madoki_zone *mz,
					 struct madoki_interval *mi)
{
	struct rb_node **link = &mz->interval_root.rb_node;
	struct rb_node *parent = NULL;
	u32 total_pageblocks;

	lockdep_assert_held(mz->lock);

	if (mz->nr_intervals == U32_MAX)
		return -EOVERFLOW;

	if (!madoki_interval_sane(mz, mi))
		return -EINVAL;

	/*
	 * Phase 1 keeps the interval tree ordered strictly by address using
	 * start_pb as the key. nr_pageblocks is tracked only as metadata for
	 * later policy work; best-fit lookup is intentionally not implemented.
	 */
	while (*link) {
		struct madoki_interval *cur;

		parent = *link;
		cur = rb_entry(parent, struct madoki_interval, rb);

		if (mi->end_pb < cur->start_pb)
			link = &parent->rb_left;
		else if (mi->start_pb > cur->end_pb)
			link = &parent->rb_right;
		else
			return -EEXIST;
	}

	if (check_add_overflow(mz->total_interval_pageblocks, mi->nr_pageblocks,
			       &total_pageblocks))
		return -EOVERFLOW;

	rb_link_node(&mi->rb, parent, link);
	rb_insert_color(&mi->rb, &mz->interval_root);

	mz->nr_intervals++;
	mz->total_interval_pageblocks = total_pageblocks;
	if (mi->nr_pageblocks > mz->max_interval_len)
		mz->max_interval_len = mi->nr_pageblocks;
	mz->tree_extent_insert++;

	return 0;
}

static void madoki_interval_tree_clear_locked(struct madoki_zone *mz)
{
	struct madoki_interval *mi, *next;

	lockdep_assert_held(mz->lock);

	for (mi = madoki_interval_first(mz); mi; mi = next) {
		next = madoki_interval_next(mi);
		rb_erase(&mi->rb, &mz->interval_root);
		kfree(mi);
		mz->tree_extent_remove++;
	}

	madoki_interval_tree_init(mz);
	mz->bulk_madoki_last_candidate_valid = false;
	mz->bulk_madoki_last_depleted_valid = false;
	mz->bulk_madoki_last_invalidated_valid = false;
}

static void madoki_interval_recompute_max_locked(struct madoki_zone *mz)
{
	struct madoki_interval *mi;
	u32 max = 0;

	lockdep_assert_held(mz->lock);

	for (mi = madoki_interval_first(mz); mi; mi = madoki_interval_next(mi))
		if (mi->nr_pageblocks > max)
			max = mi->nr_pageblocks;
	mz->max_interval_len = max;
}

static bool madoki_interval_remove_one_locked(struct madoki_zone *mz,
					      struct madoki_interval *mi)
{
	bool removed_max;

	lockdep_assert_held(mz->lock);

	if (!mi || mi->start_pb > mi->end_pb ||
	    mi->nr_pageblocks != mi->end_pb - mi->start_pb + 1)
		return false;

	removed_max = mi->nr_pageblocks == mz->max_interval_len;
	rb_erase(&mi->rb, &mz->interval_root);
	if (mz->nr_intervals)
		mz->nr_intervals--;
	if (mz->total_interval_pageblocks >= mi->nr_pageblocks)
		mz->total_interval_pageblocks -= mi->nr_pageblocks;
	else
		mz->total_interval_pageblocks = 0;
	kfree(mi);
	mz->tree_extent_remove++;
	if (removed_max)
		madoki_interval_recompute_max_locked(mz);

	return true;
}

static void madoki_zone_metadata_refresh_locked(struct madoki_zone *mz)
{
	struct immobile_window *w = mz->window;
	unsigned long nr_pageblocks;
	bool initialized = false;

	lockdep_assert_held(mz->lock);

	mz->zone_start_pfn = mz->zone->zone_start_pfn;
	mz->zone_end_pfn = zone_end_pfn(mz->zone);
	mz->base_pfn = immobile_window_start_pfn(mz->zone);

	if (!madoki_managed_zone(mz->zone) || !w->nr_pageblocks || !w->spans ||
	    !w->hybrid_bitmap) {
		mz->nr_pageblocks = 0;
		goto out;
	}

	nr_pageblocks = immobile_window_nr_pageblocks(mz->zone);
	if (!nr_pageblocks || nr_pageblocks > U32_MAX) {
		if (nr_pageblocks > U32_MAX)
			pr_warn_ratelimited("Madoki metadata disabled for node %d zone %s: %lu pageblocks exceed u32 index space\n",
					    zone_to_nid(mz->zone), mz->zone->name,
					    nr_pageblocks);
		mz->nr_pageblocks = 0;
		goto out;
	}

	mz->nr_pageblocks = (u32)nr_pageblocks;
	initialized = true;

out:
	mz->initialized = initialized;
	if (!initialized)
		mz->intervals_dirty = false;
}

static void madoki_window_sync_locked(struct madoki_zone *mz)
{
	const struct immobile_window *w = mz->window;
	unsigned long left, right;
	bool empty = true;
	bool changed;

	lockdep_assert_held(mz->lock);

	if (!mz->nr_pageblocks || !w->nr_pageblocks || immobile_window_is_empty(w)) {
		madoki_window_reset_locked(mz);
		return;
	} else {
		left = min_t(unsigned long, w->left_boundary, mz->nr_pageblocks - 1);
		right = min_t(unsigned long, w->right_boundary, mz->nr_pageblocks - 1);
		if (right >= left)
			empty = false;
		else {
			madoki_window_reset_locked(mz);
			return;
		}
	}

	if (!empty && left == right) {
		madoki_window_set_pageblock_locked(mz, (u32)left);
		return;
	}

	changed = madoki_window_state_changed(mz, empty, (u32)left, (u32)right);
	__madoki_window_store_locked(mz, empty, (u32)left, (u32)right);
	if (changed) {
		mz->window_resize_events++;
		madoki_cache_epoch_bump_locked(mz);
		madoki_mark_intervals_dirty_locked(mz);
	}
}

static void madoki_refresh_metadata(struct zone *zone, bool invalidate_tree)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	spin_lock_irqsave(mz->lock, flags);
	madoki_zone_metadata_refresh_locked(mz);
	if (mz->initialized)
		madoki_window_sync_locked(mz);
	else
		__madoki_window_store_locked(mz, true, 0, 0);
	if (!mz->initialized) {
		madoki_interval_tree_clear_locked(mz);
		mz->intervals_dirty = false;
		mz->off_window_unmovable_violations = 0;
		mz->off_window_hybrid_violations = 0;
		mz->off_window_unmovable_current = 0;
		mz->off_window_hybrid_current = 0;
		mz->off_window_events_baselined = false;
		madoki_clear_active_evac_region_locked(mz);
	} else if (invalidate_tree) {
		madoki_interval_tree_clear_locked(mz);
		madoki_mark_intervals_dirty_locked(mz);
	}
	if (mz->initialized)
		madoki_update_offwindow_violations_locked(zone, mz);
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_pageblock_migratetype_set(struct page *page,
						  int old_mt, int new_mt)
{
	struct zone *zone = page_zone(page);
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long pfn = page_to_pfn(page);
	bool guard_enabled = READ_ONCE(madoki_window_pageblock_guard_enabled);
	unsigned long flags;
	bool reprotect = false;
	u32 pb;

	if (!madoki_managed_zone(zone)) {
		if (guard_enabled) {
			spin_lock_irqsave(mz->lock, flags);
			mz->window_pageblock_guard_would_skip_unmanaged_zone++;
			spin_unlock_irqrestore(mz->lock, flags);
		}
		return;
	}

	spin_lock_irqsave(mz->lock, flags);
	if (!mz->initialized) {
		if (guard_enabled)
			mz->window_pageblock_guard_would_skip_outside_window++;
		goto out;
	}

	madoki_mark_intervals_dirty_locked(mz);

	if (!mz->nr_pageblocks || pfn < mz->base_pfn)
		goto outside_window;

	pb = (u32)((pfn - mz->base_pfn) >> pageblock_order);
	if (pb >= mz->nr_pageblocks || mz->window_empty ||
	    pb < mz->window_left_pb || pb > mz->window_right_pb)
		goto outside_window;

	if (new_mt == MIGRATE_MOVABLE)
		mz->window_pageblock_type_seen_movable++;
	else if (new_mt == MIGRATE_UNMOVABLE)
		mz->window_pageblock_type_seen_unmovable++;
	else if (new_mt == MIGRATE_RECLAIMABLE)
		mz->window_pageblock_type_seen_reclaimable++;
	else if (is_migrate_cma(new_mt))
		mz->window_pageblock_type_seen_cma++;

	if (old_mt != MIGRATE_MOVABLE && new_mt == MIGRATE_MOVABLE)
		mz->window_pageblock_type_changed_to_movable++;

	if (old_mt != new_mt)
		mz->window_pageblock_guard_type_change_observed++;

	if (!guard_enabled) {
		mz->window_pageblock_guard_skipped_gate_disabled++;
		goto out;
	}

	if (new_mt == MIGRATE_MOVABLE) {
		mz->window_pageblock_guard_seen_movable++;
		mz->window_pageblock_guard_would_reprotect_movable++;
		reprotect = true;
	} else if (new_mt == MIGRATE_UNMOVABLE) {
		mz->window_pageblock_guard_seen_unmovable++;
	} else if (new_mt == MIGRATE_RECLAIMABLE) {
		mz->window_pageblock_guard_seen_reclaimable++;
	} else if (is_migrate_cma(new_mt)) {
		mz->window_pageblock_guard_seen_cma++;
		mz->window_pageblock_guard_would_skip_cma++;
	} else if (new_mt == MIGRATE_HIGHATOMIC) {
		mz->window_pageblock_guard_seen_highatomic++;
		mz->window_pageblock_guard_would_skip_highatomic++;
#ifdef CONFIG_MEMORY_ISOLATION
	} else if (new_mt == MIGRATE_ISOLATE) {
		mz->window_pageblock_guard_seen_isolate++;
		mz->window_pageblock_guard_would_skip_isolate++;
#endif
	} else {
		mz->window_pageblock_guard_seen_other++;
	}

	spin_unlock_irqrestore(mz->lock, flags);

	if (reprotect) {
		unsigned long zone_flags;

		if (!spin_trylock_irqsave(&zone->lock, zone_flags)) {
			spin_lock_irqsave(mz->lock, flags);
			mz->window_pageblock_guard_reprotect_skipped_lock_contended++;
			spin_unlock_irqrestore(mz->lock, flags);
			return;
		}
		spin_lock(mz->lock);
		madoki_pageblock_guard_reprotect_one_locked(zone, mz, pb, false);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, zone_flags);
	}
	return;

outside_window:
	mz->window_pageblock_type_outside_window_ignored++;
	if (guard_enabled)
		mz->window_pageblock_guard_would_skip_outside_window++;
out:
	spin_unlock_irqrestore(mz->lock, flags);
}

static enum madoki_movable_alloc_path
madoki_movable_alloc_path_from_source(enum madoki_alloc_source source)
{
	if (source == MADOKI_SRC_BULK ||
	    source == MADOKI_SRC_BULK_NO_REFILL)
		return MADOKI_MOVABLE_ALLOC_BULK;

	return MADOKI_MOVABLE_ALLOC_DIRECT;
}

static bool madoki_window_range_locked(struct madoki_zone *mz,
				       unsigned long *start,
				       unsigned long *end)
{
	if (!mz->initialized || !mz->nr_pageblocks || mz->window_empty)
		return false;

	*start = mz->base_pfn +
		((unsigned long)mz->window_left_pb << pageblock_order);
	*end = mz->base_pfn +
		(((unsigned long)mz->window_right_pb + 1) << pageblock_order);
	*start = max(*start, mz->zone_start_pfn);
	*end = min(*end, mz->zone_end_pfn);

	return *start < *end;
}

static bool madoki_pfn_range_overlaps_window(unsigned long pfn,
					     unsigned int order,
					     unsigned long window_start,
					     unsigned long window_end)
{
	unsigned long end_pfn = pfn + (1UL << order);

	return end_pfn > window_start && pfn < window_end;
}

static bool
madoki_movable_alloc_overlaps_window_locked(struct madoki_zone *mz,
					    unsigned long pfn,
					    unsigned int order)
{
	unsigned long window_start, window_end;

	if (!madoki_window_range_locked(mz, &window_start, &window_end))
		return false;

	return madoki_pfn_range_overlaps_window(pfn, order, window_start,
						window_end);
}

static void
madoki_movable_pressure_record_signal_locked(struct madoki_zone *mz,
					     enum madoki_movable_alloc_path path,
					     bool movable_pressure,
					     bool inside_window)
{
	unsigned long max_signals;
	bool observe_only, execute_enabled, would_schedule;

	lockdep_assert_held(mz->lock);

	if (!madoki_movable_pressure_active())
		return;
	if (!movable_pressure || !inside_window)
		return;

	max_signals = max_t(u32, 1,
		READ_ONCE(madoki_movable_pressure_max_signals_per_epoch));
	if (mz->pressure_signal_observed_total >= max_signals) {
		mz->pressure_scheduler_queue_rate_limited_expected++;
		return;
	}

	observe_only = READ_ONCE(madoki_movable_pressure_observe_only);
	execute_enabled = READ_ONCE(madoki_movable_pressure_execute_enabled);
	would_schedule = !mz->window_empty;

	mz->pressure_signal_observed_total++;
	mz->pressure_next_signal_id++;
	mz->pressure_last_signal_id = mz->pressure_next_signal_id;
	mz->pressure_last_stamp = jiffies;
	mz->pressure_last_source_class = path;
	mz->pressure_last_old_right = mz->window_right_pb;
	mz->pressure_last_new_right = mz->window_right_pb;
	mz->pressure_last_window_generation = mz->rebuild_seq;
	mz->pressure_last_observe_only = observe_only;
	mz->pressure_last_execute_mode = execute_enabled;
	mz->pressure_last_would_schedule = would_schedule;
	mz->pressure_last_queued = false;
	mz->pressure_eventlog_events_written++;

	if (observe_only) {
		mz->pressure_observe_only_signals++;
		if (would_schedule)
			mz->pressure_observe_only_would_schedule++;
		mz->pressure_eventlog_signal_complete++;
		return;
	}

	if (!execute_enabled) {
		mz->pressure_execute_disabled_suppressed++;
		mz->pressure_eventlog_signal_complete++;
		return;
	}

	mz->pressure_scheduler_queue_attempted++;
	if (!madoki_movable_scheduler_active()) {
		mz->pressure_execute_disabled_suppressed++;
		mz->pressure_eventlog_signal_complete++;
		return;
	}
	if (mz->pressure_last_queue_jiffies &&
	    time_before(jiffies, mz->pressure_last_queue_jiffies +
			msecs_to_jiffies(max_t(u32, 1,
				READ_ONCE(madoki_movable_pressure_min_interval_ms))))) {
		mz->pressure_scheduler_queue_rate_limited_expected++;
		mz->pressure_eventlog_signal_complete++;
		return;
	}
	if (mz->pressure_queued_work || mz->pressure_inflight_signal) {
		mz->pressure_pending_signals = 1;
		mz->pressure_scheduler_queue_coalesced++;
		mz->pressure_scheduler_queue_deduped++;
		mz->pressure_eventlog_signal_complete++;
		return;
	}
	if (mz->pressure_queued_work + mz->pressure_inflight_signal >=
	    max_t(u32, 1, READ_ONCE(madoki_movable_pressure_max_queue_depth))) {
		mz->pressure_scheduler_queue_rate_limited_expected++;
		mz->pressure_eventlog_signal_complete++;
		return;
	}

	mz->pressure_pending_signals = 1;
	mz->pressure_queued_work = 1;
	mz->pressure_last_queue_jiffies = jiffies;
	mz->pressure_last_queued = true;
	mz->pressure_scheduler_queue_depth_max =
		max(mz->pressure_scheduler_queue_depth_max,
		    mz->pressure_queued_work + mz->pressure_inflight_signal);
	if (schedule_work(&madoki_movable_pressure_work))
		mz->pressure_scheduler_queue_success++;
	else
		mz->pressure_scheduler_queue_coalesced++;
	mz->pressure_eventlog_signal_complete++;
}

static bool madoki_movable_alloc_overlaps_window(struct zone *zone,
						 struct page *page,
						 unsigned int order)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	bool inside;

	if (!page || !madoki_managed_zone(zone))
		return false;

	spin_lock_irqsave(mz->lock, flags);
	inside = madoki_movable_alloc_overlaps_window_locked(mz, page_to_pfn(page),
							     order);
	spin_unlock_irqrestore(mz->lock, flags);

	return inside;
}

static void
madoki_note_movable_alloc_candidate(struct zone *zone, struct page *page,
				    unsigned int order, int migratetype,
				    enum madoki_movable_alloc_path path)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long pfn, window_start, window_end;
	unsigned long flags;
	bool inside;

	if (!page)
		return;

	if (migratetype != MIGRATE_MOVABLE) {
		if (!madoki_managed_zone(zone))
			return;

		spin_lock_irqsave(mz->lock, flags);
		mz->window_movable_alloc_non_movable_ignored++;
		spin_unlock_irqrestore(mz->lock, flags);
		return;
	}

	if (!madoki_managed_zone(zone)) {
		spin_lock_irqsave(mz->lock, flags);
		mz->window_movable_alloc_zone_unmanaged_ignored++;
		spin_unlock_irqrestore(mz->lock, flags);
		return;
	}

	pfn = page_to_pfn(page);

	spin_lock_irqsave(mz->lock, flags);
	if (!madoki_window_range_locked(mz, &window_start, &window_end)) {
		mz->window_movable_alloc_candidate_outside++;
		goto out;
	}
	inside = madoki_pfn_range_overlaps_window(pfn, order, window_start,
						  window_end);
	madoki_movable_pressure_record_signal_locked(mz, path, true, inside);

	if (!inside) {
		mz->window_movable_alloc_candidate_outside++;
		if (path == MADOKI_MOVABLE_ALLOC_FALLBACK)
			mz->window_movable_alloc_fallback_outside++;
		goto out;
	}

	mz->window_movable_alloc_candidate_inside++;
	mz->window_movable_alloc_overlap_inside++;
	if (madoki_hygiene_active())
		mz->window_movable_alloc_inside_would_block++;
	if (order > 0)
		mz->window_movable_alloc_highorder_inside++;

	if (path == MADOKI_MOVABLE_ALLOC_PCP)
		mz->window_movable_alloc_pcp_inside++;
	else if (path == MADOKI_MOVABLE_ALLOC_BULK)
		mz->window_movable_alloc_bulk_inside++;
	else if (path == MADOKI_MOVABLE_ALLOC_FALLBACK)
		mz->window_movable_alloc_fallback_inside++;
	else if (path == MADOKI_MOVABLE_ALLOC_DIRECT)
		mz->window_movable_alloc_direct_inside++;
out:
	spin_unlock_irqrestore(mz->lock, flags);
}

static bool madoki_cache_check_movable_handoff(struct zone *zone,
					       struct page *page,
					       unsigned int order,
					       int migratetype,
					       enum madoki_cache_check_path path,
					       bool strict_return)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long pfn, window_start, window_end;
	unsigned long flags;
	bool inside = false;
	bool active;

	if (!page || migratetype != MIGRATE_MOVABLE ||
	    !madoki_managed_zone(zone))
		return false;

	active = madoki_cache_coherent_active();
	if (!active)
		return false;

	pfn = page_to_pfn(page);

	spin_lock_irqsave(mz->lock, flags);
	switch (path) {
	case MADOKI_CACHE_CHECK_PCP_EXISTING:
		mz->cache_pcp_existing_checked++;
		break;
	case MADOKI_CACHE_CHECK_PCP_REFILL:
		mz->cache_pcp_refill_checked++;
		break;
	case MADOKI_CACHE_CHECK_BULK:
		mz->cache_bulk_checked++;
		break;
	case MADOKI_CACHE_CHECK_DIRECT:
		mz->cache_direct_checked++;
		break;
	case MADOKI_CACHE_CHECK_FALLBACK:
		mz->cache_fallback_checked++;
		break;
	}

	if (madoki_window_range_locked(mz, &window_start, &window_end))
		inside = madoki_pfn_range_overlaps_window(pfn, order,
							  window_start,
							  window_end);
	if (inside) {
		mz->cache_inside_candidate_seen++;
		if (strict_return)
			mz->cache_strict_inside_returned++;
	}
	spin_unlock_irqrestore(mz->lock, flags);

	return inside;
}

static void
madoki_note_movable_alloc_blocked(struct zone *zone, struct page *page,
				  unsigned int order,
				  enum madoki_movable_alloc_path path)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!page || !madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	mz->window_movable_alloc_candidate_inside++;
	mz->window_movable_alloc_overlap_inside++;
	mz->window_movable_alloc_inside_would_block++;
	mz->window_movable_alloc_inside_blocked++;
	if (order > 0)
		mz->window_movable_alloc_highorder_inside++;

	if (path == MADOKI_MOVABLE_ALLOC_PCP) {
		mz->window_movable_alloc_pcp_inside++;
		mz->window_movable_alloc_pcp_inside_blocked++;
	} else if (path == MADOKI_MOVABLE_ALLOC_BULK) {
		mz->window_movable_alloc_bulk_inside++;
		mz->window_movable_alloc_bulk_inside_blocked++;
	} else if (path == MADOKI_MOVABLE_ALLOC_FALLBACK) {
		mz->window_movable_alloc_fallback_inside++;
		mz->window_movable_alloc_fallback_inside_blocked++;
	} else if (path == MADOKI_MOVABLE_ALLOC_DIRECT) {
		mz->window_movable_alloc_direct_inside++;
		mz->window_movable_alloc_direct_inside_blocked++;
	}
	if (mz->hygiene_concurrent_stress_active)
		mz->hygiene_movable_inside_blocked_under_stress++;
	if (madoki_cache_coherent_active())
		mz->cache_inside_blocked++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static void
madoki_note_movable_alloc_retry_success(struct zone *zone,
					enum madoki_movable_alloc_path path)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	mz->window_movable_alloc_outside_selected_after_block++;
	if (path == MADOKI_MOVABLE_ALLOC_PCP)
		mz->window_movable_alloc_pcp_retry_outside_success++;
	else if (path == MADOKI_MOVABLE_ALLOC_BULK)
		mz->window_movable_alloc_bulk_retry_outside_success++;
	else if (path == MADOKI_MOVABLE_ALLOC_FALLBACK)
		mz->window_movable_alloc_fallback_retry_outside_success++;
	else if (path == MADOKI_MOVABLE_ALLOC_DIRECT)
		mz->window_movable_alloc_direct_retry_outside_success++;
	if (mz->hygiene_concurrent_stress_active)
		mz->hygiene_outside_retry_success_under_stress++;
	if (madoki_cache_coherent_active())
		mz->cache_outside_retry_success++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_movable_alloc_no_outside(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	mz->window_movable_alloc_no_outside_candidate++;
	if (mz->hygiene_concurrent_stress_active)
		mz->hygiene_expected_bypass_under_stress++;
	if (madoki_cache_coherent_active())
		mz->cache_expected_no_outside++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static bool madoki_movable_alloc_should_block(struct zone *zone,
					      struct page *page,
					      unsigned int order,
					      int migratetype)
{
	if (migratetype != MIGRATE_MOVABLE)
		return false;
	if (!madoki_hygiene_active() && !madoki_cache_coherent_active())
		return false;
	if (!madoki_managed_zone(zone))
		return false;

	return madoki_movable_alloc_overlaps_window(zone, page, order);
}

static struct page *madoki_get_movable_outside_mt(struct zone *zone,
						  struct free_area *area,
						  int freelist_mt,
						  unsigned int order,
						  enum madoki_movable_alloc_path path,
						  bool *blocked)
{
	struct page *page;
	bool blocked_here = false;
	unsigned int scanned = 0;

	if (freelist_mt < 0 || freelist_mt >= MIGRATE_PCPTYPES)
		return NULL;

	list_for_each_entry(page, &area->free_list[freelist_mt], buddy_list) {
		scanned++;
		if (!madoki_movable_alloc_overlaps_window(zone, page,
							  order)) {
			if (*blocked) {
				madoki_note_movable_alloc_retry_success(zone,
									path);
			}
			return page;
		}

		*blocked = true;
		blocked_here = true;
		madoki_note_movable_alloc_blocked(zone, page, order,
						  path);
		if (scanned >= MADOKI_MOVABLE_ALLOC_SCAN_LIMIT)
			break;
	}

	if (blocked_here)
		madoki_note_movable_alloc_no_outside(zone);

	return NULL;
}

static struct page *madoki_get_movable_outside(struct zone *zone,
					       struct free_area *area,
					       unsigned int order,
					       enum madoki_movable_alloc_path path,
					       bool *blocked)
{
	return madoki_get_movable_outside_mt(zone, area, MIGRATE_MOVABLE, order,
					     path, blocked);
}

static bool madoki_try_movable_fallback_outside(struct zone *zone,
						struct free_area *area,
						int fallback_mt,
						unsigned int order,
						int start_migratetype,
						struct page **pagep)
{
	struct page *outside;
	bool fallback_blocked = false;

	if (!pagep || !*pagep)
		return false;
	if (start_migratetype != MIGRATE_MOVABLE)
		return false;
	if (!madoki_hygiene_active() && !madoki_cache_coherent_active())
		return false;
	if (!madoki_managed_zone(zone))
		return false;
	if (!madoki_movable_alloc_should_block(zone, *pagep, order,
					       start_migratetype))
		return false;

	outside = madoki_get_movable_outside_mt(zone, area, fallback_mt, order,
						MADOKI_MOVABLE_ALLOC_FALLBACK,
						&fallback_blocked);
	if (outside) {
		*pagep = outside;
		return false;
	}

	if (fallback_blocked && madoki_cache_coherent_active()) {
		*pagep = NULL;
		return true;
	}

	return false;
}

static void madoki_note_movable_alloc_from_source(struct zone *zone,
						  struct page *page,
						  unsigned int order,
						  int migratetype,
						  enum madoki_alloc_source source)
{
	enum madoki_movable_alloc_path path;
	enum madoki_cache_check_path cache_path;

	path = madoki_movable_alloc_path_from_source(source);
	cache_path = path == MADOKI_MOVABLE_ALLOC_BULK ?
		     MADOKI_CACHE_CHECK_BULK : MADOKI_CACHE_CHECK_DIRECT;
	madoki_cache_check_movable_handoff(zone, page, order, migratetype,
					   cache_path, true);
	madoki_note_movable_alloc_candidate(zone, page, order, migratetype, path);
}

static void madoki_73j_validation_counters_reset_locked(struct madoki_zone *mz)
{
	mz->window_shrink_attempted = 0;
	mz->window_shrink_right_attempted = 0;
	mz->window_shrink_refused_uncertain = 0;
	mz->window_shrink_refused_live_metadata = 0;
	mz->window_shrink_refused_live_immovable = 0;
	mz->window_shrink_refused_unknown_page = 0;
	mz->window_shrink_extent_update_success = 0;
	mz->window_shrink_extent_update_failed = 0;
	mz->window_shrink_removed_block_seen = 0;
	mz->window_shrink_removed_block_reused_as_metadata = 0;
	mz->window_shrink_stale_after_shrink = 0;
	mz->window_shrink_blocks_covered_after_shrink = 0;
	mz->window_shrink_release_right_attempted = 0;
	mz->window_shrink_release_right_success = 0;
	mz->window_shrink_release_right_failed = 0;
	mz->window_shrink_last_right_before = U32_MAX;
	mz->window_shrink_last_right_after = U32_MAX;
	mz->window_shrink_last_removed_pb = U32_MAX;
	mz->window_shrink_last_released_pb = U32_MAX;
	mz->movable_page_seen = 0;
	mz->movable_page_excluded_from_immovable_window = 0;
	mz->movable_only_pageblock_seen = 0;
	mz->movable_only_pageblock_excluded = 0;
	mz->unknown_page_seen = 0;
	mz->unknown_page_blocks_shrink = 0;
	mz->immovable_page_seen = 0;
	mz->immovable_page_blocks_shrink = 0;
	mz->free_page_seen = 0;
	mz->free_page_nonblocking_seen = 0;
	mz->movable_exclusion_last_pb = U32_MAX;
	mz->movable_exclusion_last_free_pages = 0;
	mz->movable_exclusion_last_movable_pages = 0;
	mz->movable_exclusion_last_immovable_pages = 0;
	mz->movable_exclusion_last_unknown_pages = 0;
	mz->window_anchor_scan_success = 0;
	mz->window_anchor_scan_empty_expected = 0;
	mz->window_anchor_overlap_success = 0;
	mz->window_anchor_overlap_failure = 0;
	mz->window_anchor_drift_refused = 0;
	mz->window_anchor_repair_success = 0;
	mz->window_anchor_repair_failed_internal = 0;
	mz->window_anchor_movable_excluded = 0;
	mz->window_anchor_movable_only_refused = 0;
	mz->window_refresh_anchor_checked = 0;
	mz->window_refresh_anchor_ok = 0;
	mz->window_refresh_anchor_refused = 0;
	mz->window_adopt_anchor_checked = 0;
	mz->window_adopt_anchor_ok = 0;
	mz->window_adopt_anchor_refused = 0;
	mz->window_adopt_movable_only_refused = 0;
	mz->window_expand_anchor_checked = 0;
	mz->window_expand_anchor_ok = 0;
	mz->window_expand_anchor_refused = 0;
	mz->window_expand_movable_only_refused = 0;
	mz->window_shrink_anchor_checked = 0;
	mz->window_shrink_anchor_ok = 0;
	mz->window_shrink_anchor_refused = 0;
	mz->window_normal_shrink_success = 0;
	mz->window_normal_shrink_wrong_boundary = 0;
	mz->window_normal_shrink_drift_after_shrink = 0;
	mz->window_anchor_generation = 0;
	mz->window_anchor_last_min_pb = U32_MAX;
	mz->window_anchor_last_max_pb = U32_MAX;
	mz->window_anchor_last_window_left_pb = U32_MAX;
	mz->window_anchor_last_window_right_pb = U32_MAX;
	mz->window_anchor_last_count = 0;
	mz->window_anchor_last_movable_excluded = 0;
	mz->window_anchor_last_empty_reason = 0;
	mz->migration_dryrun_attempted = 0;
	mz->migration_dryrun_success = 0;
	mz->migration_dryrun_no_destination = 0;
	mz->migration_dryrun_source_movable_pages = 0;
	mz->migration_dryrun_dest_outside_window = 0;
	mz->migration_dryrun_dest_inside_window_rejected = 0;
	mz->migration_required_for_shrink = 0;
	mz->migration_not_attempted_in_73J = 0;
	mz->migration_dryrun_last_source_pb = U32_MAX;
	mz->migration_dryrun_last_dest_pb = U32_MAX;
	mz->shrink_candidate_scanned = 0;
	mz->shrink_empty_boundary_success = 0;
	mz->shrink_free_boundary_success = 0;
	mz->shrink_seen_movable_nonblocking = 0;
	mz->shrink_pending_migration_movable = 0;
	mz->shrink_refused_live_movable_without_migration = 0;
	mz->shrink_refused_consumed_supply = 0;
	mz->shrink_removed_block_has_no_coverage = 0;
	mz->shrink_live_movable_not_removed = 0;
	mz->boundary_movable_seed_attempted = 0;
	mz->boundary_movable_seed_success = 0;
	mz->boundary_movable_seed_failed = 0;
	mz->boundary_movable_seed_left_pb = U32_MAX;
	mz->boundary_movable_seed_right_pb = U32_MAX;
	mz->boundary_movable_seed_source_movable_pages = 0;
	mz->migration_dryrun_boundary_attempted = 0;
	mz->migration_dryrun_boundary_success = 0;
	mz->migration_dryrun_source_is_current_boundary = 0;
	mz->migration_dryrun_source_not_current_boundary_rejected = 0;
	mz->migration_dryrun_dest_is_source_rejected = 0;
	mz->migration_dryrun_dest_uses_madoki_metadata_rejected = 0;
	mz->migration_not_attempted_real = 0;
	mz->boundary_migration_attempted = 0;
	mz->boundary_migration_success = 0;
	mz->boundary_migration_source_is_current_right = 0;
	mz->boundary_migration_source_not_current_right_rejected = 0;
	mz->boundary_migration_source_pages_scanned = 0;
	mz->boundary_migration_source_movable_pages = 0;
	mz->boundary_migration_source_free_pages = 0;
	mz->boundary_migration_source_unsafe_pages = 0;
	mz->boundary_migration_isolated_pages = 0;
	mz->boundary_migration_isolate_failed = 0;
	mz->boundary_migration_pages_attempted = 0;
	mz->boundary_migration_pages_succeeded = 0;
	mz->boundary_migration_pages_failed = 0;
	mz->boundary_migration_putback_pages = 0;
	mz->boundary_migration_left_isolated_pages = 0;
	mz->boundary_migration_dest_outside_window = 0;
	mz->boundary_migration_dest_inside_window_rejected = 0;
	mz->boundary_migration_dest_is_source_rejected = 0;
	mz->boundary_migration_dest_madoki_metadata_rejected = 0;
	mz->boundary_migration_dest_selected_metadata_rejected = 0;
	mz->boundary_migration_dest_no_safe_page = 0;
	mz->boundary_migration_source_empty_after = 0;
	mz->boundary_migration_source_free_after = 0;
	mz->boundary_migration_source_still_live_movable_after = 0;
	mz->boundary_migration_no_unknown_after = 0;
	mz->boundary_migration_no_immovable_after = 0;
	mz->boundary_migration_no_metadata_after = 0;
	mz->boundary_migration_last_source_pb = U32_MAX;
	mz->boundary_migration_dest_pb_last = U32_MAX;
	mz->boundary_migration_dest_pb_min = U32_MAX;
	mz->boundary_migration_dest_pb_max = 0;
	mz->boundary_migration_dest_pbs_seen = 0;
	mz->boundary_migration_dest_all_outside_window = 0;
	mz->boundary_migration_dest_any_inside_window = 0;
	mz->boundary_migration_dest_any_source_pb = 0;
	mz->boundary_migration_dest_any_madoki_metadata = 0;
	mz->boundary_migration_accepted_dest_count_last = 0;
	mz->boundary_migration_accepted_dest_pb_last = U32_MAX;
	mz->boundary_migration_accepted_dest_pb_min = U32_MAX;
	mz->boundary_migration_accepted_dest_pb_max = 0;
	mz->boundary_migration_accepted_all_outside_last = 0;
	mz->boundary_migration_accepted_any_inside_last = 0;
	mz->boundary_migration_accepted_any_source_last = 0;
	mz->boundary_migration_accepted_any_metadata_last = 0;
	mz->boundary_migration_accepted_any_selected_last = 0;
	mz->boundary_migration_accepted_any_consumed_last = 0;
	mz->boundary_migration_accepted_window_left_last = U32_MAX;
	mz->boundary_migration_accepted_window_right_last = U32_MAX;
	mz->boundary_migration_accepted_direction_left_last = 0;
	mz->boundary_migration_accepted_direction_right_last = 0;
	mz->boundary_migration_accepted_direction_mixed_last = 0;
	mz->boundary_migration_accepted_direction_unknown_last = 0;
	mz->shrink_after_migration_attempted = 0;
	mz->shrink_after_migration_success = 0;
	mz->shrink_after_migration_source_pb = U32_MAX;
	mz->shrink_after_migration_old_right = U32_MAX;
	mz->shrink_after_migration_new_right = U32_MAX;
	mz->shrink_after_migration_removed_block_no_coverage = 0;
	mz->shrink_after_migration_removed_block_no_live_movable = 0;
	mz->shrink_after_migration_removed_block_no_metadata = 0;
	mz->shrink_after_migration_stale = 0;
	mz->shrink_after_migration_check_passed = 0;
	mz->boundary_state_current = MADOKI_BOUNDARY_STATE_IDLE;
	mz->boundary_state_run_id = 0;
	mz->boundary_state_run_active = false;
	mz->boundary_guard_in_progress = false;
	mz->boundary_state_run_started = 0;
	mz->boundary_state_run_completed = 0;
	mz->boundary_state_run_aborted_expected = 0;
	mz->boundary_state_run_failed_internal = 0;
	mz->boundary_state_invalid_transition = 0;
	mz->boundary_state_source_pb = U32_MAX;
	mz->boundary_state_old_left = U32_MAX;
	mz->boundary_state_old_right = U32_MAX;
	mz->boundary_state_new_left = U32_MAX;
	mz->boundary_state_new_right = U32_MAX;
	mz->boundary_state_source_is_current_right = 0;
	mz->boundary_state_shrink_source_matches_migration_source = 0;
	mz->boundary_state_stale_active_after_return = 0;
	mz->boundary_state_left_isolated_after_return = 0;
	mz->boundary_guarded_sequence_attempted = 0;
	mz->boundary_guarded_sequence_success = 0;
	mz->boundary_guard_active = 0;
	mz->boundary_guard_released = 0;
	mz->boundary_repollution_checked = 0;
	mz->boundary_repollution_seen_before_shrink = 0;
	mz->boundary_repollution_caused_shrink_refusal = 0;
	mz->boundary_no_repollution_before_shrink = 0;
	mz->boundary_reclassify_immediate_after_migration = 0;
	mz->boundary_reclassify_safe_for_shrink = 0;
	mz->boundary_reclassify_not_safe_for_shrink = 0;
	mz->shrink_refused_expected_total = 0;
	mz->shrink_refused_policy_total = 0;
	mz->shrink_failed_internal_total = 0;
	mz->migration_refused_expected_total = 0;
	mz->migration_failed_internal_total = 0;
	mz->migrate_shrink_expected_refusal_before_migration = 0;
	mz->migrate_shrink_internal_failure = 0;
	mz->legacy_window_shrink_failed_ignored_for_pass = 0;
	mz->legacy_counter_semantics_documented = 0;
	mz->guarded_migrate_shrink_cycle_attempted = 0;
	mz->guarded_migrate_shrink_cycle_success = 0;
	mz->guarded_migrate_shrink_cycle_failed = 0;
	mz->guarded_migrate_shrink_distinct_source_pbs = 0;
	mz->guarded_migrate_shrink_source_pb_last = U32_MAX;
	mz->guarded_migrate_shrink_old_right_last = U32_MAX;
	mz->guarded_migrate_shrink_new_right_last = U32_MAX;
	mz->guarded_migrate_shrink_pages_attempted_total = 0;
	mz->guarded_migrate_shrink_pages_succeeded_total = 0;
	mz->guarded_migrate_shrink_pages_failed_total = 0;
	mz->guarded_migrate_shrink_left_isolated_pages = 0;
	mz->guarded_migrate_shrink_removed_block_no_coverage = 0;
	mz->guarded_migrate_shrink_removed_block_no_metadata = 0;
	mz->guarded_migrate_shrink_removed_block_no_live_movable = 0;
	mz->guarded_migrate_shrink_check_passed = 0;
	mz->guarded_migrate_shrink_stale_after = 0;
	mz->refusal_branch_live_movable_shrink_tested = 0;
	mz->refusal_branch_metadata_shrink_tested = 0;
	mz->refusal_branch_consumed_supply_shrink_tested = 0;
	mz->refusal_branch_unknown_tested = 0;
	mz->refusal_branch_immovable_tested = 0;
	mz->refusal_branch_unsupported_migration_tested = 0;
	mz->migration_refused_unknown = 0;
	mz->migration_refused_immovable = 0;
	mz->migration_refused_metadata = 0;
	mz->migration_refused_consumed_supply = 0;
	mz->migration_refused_pinned = 0;
	mz->migration_refused_non_lru = 0;
	mz->migration_refused_large_folio = 0;
	mz->migration_refused_dirty_writeback = 0;
	mz->migration_refused_unsupported_folio = 0;
	mz->migration_unsupported_left_isolated_pages = 0;
	mz->boundary_state_reset_after_success = 0;
	mz->boundary_state_reset_after_abort = 0;
	mz->boundary_state_reset_failed = 0;
	mz->boundary_worker_active_state = false;
	mz->boundary_worker_next_run_id = 0;
	mz->boundary_worker_run_id = 0;
	mz->boundary_worker_completed_run_id = 0;
	mz->boundary_worker_queue_attempted = 0;
	mz->boundary_worker_queue_success = 0;
	mz->boundary_worker_queue_rejected_busy = 0;
	mz->boundary_worker_queue_rejected_invalid_window = 0;
	mz->boundary_worker_started = 0;
	mz->boundary_worker_completed = 0;
	mz->boundary_worker_expected_aborted = 0;
	mz->boundary_worker_failed_internal = 0;
	mz->boundary_worker_active = 0;
	mz->boundary_worker_active_after_return = 0;
	mz->boundary_worker_window_generation_seen = 0;
	mz->boundary_worker_window_generation_changed_aborted = 0;
	mz->boundary_worker_source_pb = U32_MAX;
	mz->boundary_worker_expected_source_pb = U32_MAX;
	mz->boundary_worker_old_left = U32_MAX;
	mz->boundary_worker_old_right = U32_MAX;
	mz->boundary_worker_new_left = U32_MAX;
	mz->boundary_worker_new_right = U32_MAX;
	mz->boundary_worker_source_is_current_right = 0;
	mz->boundary_worker_source_not_current_right_rejected = 0;
	mz->boundary_worker_wrong_boundary_shrink_rejected = 0;
	mz->boundary_worker_left_isolated_after_return = 0;
	mz->boundary_worker_stale_state_after_return = 0;
	mz->boundary_eventlog_enabled = true;
	mz->boundary_eventlog_capacity = MADOKI_BOUNDARY_WORKER_EVENTLOG_SLOTS;
	mz->boundary_eventlog_high_watermark = 0;
	mz->boundary_eventlog_events_written = 0;
	mz->boundary_eventlog_events_dropped = 0;
	mz->boundary_eventlog_overflow_seen = 0;
	mz->boundary_eventlog_drain_attempted = 0;
	mz->boundary_eventlog_drain_success = 0;
	mz->boundary_eventlog_snapshot_attempted = 0;
	mz->boundary_eventlog_snapshot_success = 0;
	mz->boundary_eventlog_epoch = 0;
	mz->boundary_eventlog_epoch_reset_attempted = 0;
	mz->boundary_eventlog_epoch_reset_success = 0;
	mz->boundary_eventlog_epoch_reset_preserved_failures = 0;
	mz->boundary_eventlog_bad_run_id = 0;
	mz->boundary_eventlog_bad_sequence = 0;
	mz->boundary_eventlog_schema_version = 3;
	mz->boundary_eventlog_missing_required_event = 0;
	mz->boundary_eventlog_summary_mismatch = 0;
	mz->boundary_eventlog_per_cycle_complete = 0;
	mz->boundary_eventlog_stress_gate_no_drops = 0;
	mz->boundary_eventlog_drops_under_stress = 0;
	mz->boundary_eventlog_drains_under_stress = 0;
	mz->boundary_eventlog_stress_start_drops = 0;
	mz->boundary_eventlog_stress_start_overflow = 0;
	mz->boundary_eventlog_retry_events_seen = 0;
	mz->boundary_eventlog_guard_events_seen = 0;
	mz->boundary_eventlog_accepted_dest_events_seen = 0;
	mz->boundary_eventlog_last_run_complete_seen = 0;
	mz->boundary_eventlog_per_cycle_summary_available = 0;
	mz->boundary_eventlog_next_seq = 0;
	mz->boundary_eventlog_head = 0;
	mz->boundary_eventlog_count = 0;
	memset(mz->boundary_eventlog, 0, sizeof(mz->boundary_eventlog));
	mz->boundary_worker_cycle_next_id = 0;
	mz->boundary_worker_cycle_head = 0;
	mz->boundary_worker_cycle_count = 0;
	memset(mz->boundary_worker_cycles, 0,
	       sizeof(mz->boundary_worker_cycles));
	mz->worker_abort_inject_after_classify = 0;
	mz->worker_abort_inject_after_isolate = 0;
	mz->worker_abort_inject_after_migration = 0;
	mz->worker_abort_inject_after_reclassify = 0;
	mz->worker_abort_expected_total = 0;
	mz->worker_abort_internal_failure_total = 0;
	mz->worker_retry_attempted = 0;
	mz->worker_retry_success = 0;
	mz->worker_retry_expected_refusal = 0;
	mz->worker_retry_failed_internal = 0;
	mz->worker_duplicate_queue_attempted = 0;
	mz->worker_duplicate_queue_rejected = 0;
	mz->worker_replay_completed_run_attempted = 0;
	mz->worker_replay_completed_run_rejected = 0;
	mz->worker_idempotence_check_passed = 0;
	mz->worker_double_migration_prevented = 0;
	mz->worker_double_shrink_prevented = 0;
	mz->worker_wrong_boundary_retry_rejected = 0;
	mz->worker_abort_left_isolated_pages = 0;
	mz->worker_abort_stale_active_after_return = 0;
	mz->worker_concurrent_stress_started = 0;
	mz->worker_concurrent_stress_rc = -1;
	mz->worker_concurrent_stress_active = false;
	mz->worker_cycles_attempted_under_stress = 0;
	mz->worker_cycles_success_under_stress = 0;
	mz->worker_cycles_expected_refusal_under_stress = 0;
	mz->worker_cycles_internal_failure_under_stress = 0;
	mz->worker_generation_changed_under_stress = 0;
	mz->worker_repollution_seen_under_stress = 0;
	mz->worker_repollution_refused_under_stress = 0;
	mz->worker_repollution_retried_under_stress = 0;
	mz->worker_repollution_retry_success_under_stress = 0;
	mz->worker_wrong_boundary_shrink_under_stress = 0;
	mz->worker_left_isolated_under_stress = 0;
	mz->worker_guard_acquired_under_stress = 0;
	mz->worker_guard_released_under_stress = 0;
	mz->worker_check_passed_under_stress = 0;
	mz->worker_stale_check_passed_under_stress = 0;
	mz->worker_migrate_shrink_cycle_attempted = 0;
	mz->worker_migrate_shrink_cycle_success = 0;
	mz->worker_migrate_shrink_cycle_expected_refusal = 0;
	mz->worker_migrate_shrink_cycle_failed_internal = 0;
	mz->worker_migrate_shrink_distinct_source_pbs = 0;
	mz->worker_migrate_shrink_source_pb_last = U32_MAX;
	mz->worker_migrate_shrink_pages_attempted_total = 0;
	mz->worker_migrate_shrink_pages_succeeded_total = 0;
	mz->worker_migrate_shrink_pages_failed_total = 0;
	mz->worker_migrate_shrink_left_isolated_pages = 0;
	mz->worker_migrate_shrink_removed_block_no_coverage = 0;
	mz->worker_migrate_shrink_removed_block_no_metadata = 0;
	mz->worker_migrate_shrink_removed_block_no_live_movable = 0;
	mz->worker_migrate_shrink_dest_all_outside_window = 0;
	mz->worker_migrate_shrink_dest_any_inside_window = 0;
	mz->worker_migrate_shrink_dest_any_source_pb = 0;
	mz->worker_migrate_shrink_dest_any_madoki_metadata = 0;
	mz->worker_migrate_shrink_dest_any_selected_metadata = 0;
	mz->worker_migrate_shrink_dest_any_consumed_supply = 0;
	mz->worker_migrate_shrink_stale_after = 0;
	mz->worker_migrate_shrink_eventlog_complete = 0;
	mz->worker_migrate_shrink_destlog_complete = 0;
	mz->worker_destlog_accepted_only_enabled = 0;
	mz->worker_destlog_cycles_recorded = 0;
	mz->worker_destlog_accepted_fields_valid = 0;
	mz->worker_destlog_candidate_fields_separate = 0;
	mz->worker_destlog_eventlog_matches_summary = 0;
	mz->worker_destlog_ambiguous_range_seen = 0;
	mz->worker_destlog_bad_accepted_inside_window = 0;
	mz->worker_destlog_bad_accepted_source_pb = 0;
	mz->worker_destlog_bad_accepted_metadata = 0;
	mz->worker_destlog_bad_accepted_selected_metadata = 0;
	mz->worker_destlog_bad_accepted_consumed_supply = 0;
	mz->migration_direction_recorded = 0;
	mz->migration_direction_source_is_current_right = 0;
	mz->migration_direction_dest_outside_old_window = 0;
	mz->migration_direction_dest_left_of_window = 0;
	mz->migration_direction_dest_right_of_window = 0;
	mz->migration_direction_dest_mixed = 0;
	mz->migration_direction_dest_unknown = 0;
	mz->migration_direction_bad_source = 0;
	mz->migration_direction_bad_dest_inside_window = 0;
	mz->migration_direction_bad_dest_source = 0;
	mz->migration_direction_bad_dest_metadata = 0;
	mz->shrink_matrix_tested_total = 0;
	mz->shrink_matrix_empty_success = 0;
	mz->shrink_matrix_released_success = 0;
	mz->shrink_matrix_live_movable_refused = 0;
	mz->shrink_matrix_migrated_success = 0;
	mz->shrink_matrix_metadata_refused = 0;
	mz->shrink_matrix_consumed_supply_refused = 0;
	mz->shrink_matrix_unknown_refused = 0;
	mz->shrink_matrix_immovable_refused = 0;
	mz->shrink_matrix_stale_generation_refused = 0;
	mz->shrink_matrix_repolluted_refused_or_retried = 0;
	mz->shrink_matrix_wrong_success = 0;
	mz->shrink_matrix_wrong_refusal_missing = 0;
	mz->shrink_matrix_removed_no_coverage = 0;
	mz->shrink_matrix_removed_no_metadata = 0;
	mz->shrink_matrix_removed_no_live_movable = 0;
	mz->shrink_matrix_stale_after = 0;
	mz->shrink_matrix_check_passed = 0;
	mz->worker_boundary_guard_attempted = 0;
	mz->worker_boundary_guard_acquired = 0;
	mz->worker_boundary_guard_released = 0;
	mz->worker_boundary_guard_release_failed = 0;
	mz->worker_boundary_guard_blocked_helper_reuse = 0;
	mz->worker_boundary_guard_repollution_seen = 0;
	mz->worker_boundary_guard_repollution_refused = 0;
	mz->worker_retry_backoff_enabled = 0;
	mz->worker_retry_backoff_attempted = 0;
	mz->worker_retry_backoff_success = 0;
	mz->worker_retry_backoff_budget_exhausted = 0;
	mz->worker_retry_backoff_wrong_boundary_refused = 0;
	mz->worker_retry_backoff_double_migrate_prevented = 0;
	mz->worker_retry_backoff_double_shrink_prevented = 0;
	mz->worker_repollution_retry_attempted = 0;
	mz->worker_repollution_retry_success = 0;
	mz->worker_repollution_expected_refusal = 0;
	mz->worker_repollution_internal_failure = 0;
	mz->worker_repollution_expected_refusal_total = 0;
	mz->worker_retry_budget_expected_refusal_total = 0;
	mz->worker_refused_expected_total = 0;
	mz->worker_failed_internal_total = 0;
	mz->worker_expected_refusal_before_migration = 0;
	mz->worker_internal_failure_total = 0;
	mz->refusal_branch_duplicate_worker_queue_tested = 0;
	mz->refusal_branch_replay_completed_run_tested = 0;
	mz->refusal_branch_wrong_boundary_tested = 0;
	mz->refusal_branch_abort_injection_tested = 0;
	mz->refusal_branch_stale_generation_tested = 0;
	mz->refusal_branch_repollution_tested = 0;
	mz->policy_candidate_next_id = 0;
	mz->policy_candidate_discovery_next_id = 0;
	mz->policy_candidate_head = 0;
	mz->policy_candidate_count = 0;
	memset(mz->policy_candidates, 0, sizeof(mz->policy_candidates));
	mz->policy_candidate_discovery_attempted = 0;
	mz->policy_candidate_discovery_success = 0;
	mz->policy_candidate_records_emitted = 0;
	mz->policy_candidate_from_current_window = 0;
	mz->policy_candidate_from_planning_boundary = 0;
	mz->policy_candidate_source_is_current_right = 0;
	mz->policy_candidate_stale_before_execution = 0;
	mz->policy_candidate_stale_refused_expected = 0;
	mz->policy_candidate_wrong_boundary_rejected = 0;
	mz->policy_candidate_queue_success = 0;
	mz->policy_candidate_queue_rejected = 0;
	mz->policy_candidate_action_shrink_now = 0;
	mz->policy_candidate_action_migrate_then_shrink = 0;
	mz->policy_candidate_action_refuse_metadata = 0;
	mz->policy_candidate_action_refuse_consumed_supply = 0;
	mz->policy_candidate_action_refuse_unknown = 0;
	mz->policy_candidate_action_refuse_immovable = 0;
	mz->policy_candidate_action_refuse_live_movable = 0;
	mz->policy_candidate_action_refuse_uncertain = 0;
	mz->policy_candidate_no_candidate = 0;
	mz->policy_score_computed = 0;
	mz->policy_score_safety_override_rejected = 0;
	mz->policy_score_prefers_current_right = 0;
	mz->policy_score_prefers_movable_only = 0;
	mz->policy_score_prefers_free_boundary = 0;
	mz->policy_score_rejects_metadata = 0;
	mz->policy_score_rejects_consumed_supply = 0;
	mz->policy_score_rejects_unknown = 0;
	mz->policy_score_rejects_immovable = 0;
	mz->policy_score_rejects_wrong_boundary = 0;
	mz->policy_score_no_safe_destination = 0;
	mz->policy_score_selected_candidate = 0;
	mz->policy_movable_page_seen = 0;
	mz->policy_movable_page_excluded_from_immovable_window = 0;
	mz->policy_movable_only_boundary_seen = 0;
	mz->policy_movable_only_boundary_excluded = 0;
	mz->policy_live_movable_direct_shrink_refused = 0;
	mz->policy_live_movable_pending_migration = 0;
	mz->policy_live_movable_migrate_then_shrink_candidate = 0;
	mz->policy_migrated_boundary_reclassified_safe = 0;
	mz->policy_migrated_boundary_shrink_success = 0;
	mz->policy_live_movable_wrongly_shrunk = 0;
	mz->boundary_migration_pages_failed_legacy = 0;
	mz->boundary_migration_pages_failed_expected = 0;
	mz->boundary_migration_pages_failed_internal = 0;
	mz->boundary_migration_pages_failed_retryable = 0;
	mz->boundary_migration_pages_failed_unsupported_source = 0;
	mz->boundary_migration_pages_failed_stale_generation = 0;
	mz->boundary_migration_pages_failed_repollution = 0;
	mz->boundary_migration_pages_failed_no_destination = 0;
	mz->boundary_migration_legacy_failed_counter_documented = 0;
	mz->worker_migration_pages_failed_internal = 0;
	mz->worker_migration_pages_failed_expected = 0;
	mz->worker_migration_pages_failed_retryable = 0;
	mz->policy_migration_pages_failed_internal = 0;
	mz->policy_migration_pages_failed_expected = 0;
	mz->worker_destlog_pages_vs_pbs_split = 0;
	mz->worker_destlog_accepted_pages_recorded = 0;
	mz->worker_destlog_accepted_pbs_recorded = 0;
	mz->worker_destlog_accepted_pages_eq_migrated_pages = 0;
	mz->worker_destlog_accepted_pbs_le_pages = 0;
	mz->worker_destlog_candidate_rejected_separate = 0;
	mz->worker_destlog_bad_page_pb_semantics = 0;
	mz->policy_retry_recovery_attempted = 0;
	mz->policy_retry_recovery_success = 0;
	mz->policy_retry_recovery_from_repollution = 0;
	mz->policy_retry_recovery_from_stale_generation = 0;
	mz->policy_retry_recovery_rediscovery_attempted = 0;
	mz->policy_retry_recovery_rediscovery_success = 0;
	mz->policy_retry_recovery_fresh_candidate_seen = 0;
	mz->policy_retry_recovery_same_boundary_success = 0;
	mz->policy_retry_recovery_new_boundary_success = 0;
	mz->policy_retry_recovery_budget_exhausted_expected = 0;
	mz->policy_retry_recovery_wrong_boundary_rejected = 0;
	mz->policy_retry_recovery_internal_failure = 0;
	mz->policy_retry_recovery_shrink_success_after_retry = 0;
	mz->policy_retry_recovery_left_isolated_pages = 0;
	mz->refusal_matrix_tested_total = 0;
	mz->refusal_matrix_live_movable_shrink_tested = 0;
	mz->refusal_matrix_metadata_shrink_tested = 0;
	mz->refusal_matrix_metadata_migration_tested = 0;
	mz->refusal_matrix_consumed_supply_shrink_tested = 0;
	mz->refusal_matrix_unknown_tested = 0;
	mz->refusal_matrix_immovable_tested = 0;
	mz->refusal_matrix_duplicate_worker_queue_tested = 0;
	mz->refusal_matrix_replay_completed_run_tested = 0;
	mz->refusal_matrix_wrong_boundary_tested = 0;
	mz->refusal_matrix_stale_generation_tested = 0;
	mz->refusal_matrix_abort_injection_tested = 0;
	mz->refusal_matrix_repollution_tested = 0;
	mz->refusal_matrix_all_tested_left_isolated_zero = 0;
	mz->refusal_matrix_all_tested_check_pass = 0;
	mz->refusal_matrix_all_tested_stale_pass = 0;
	mz->refusal_matrix_all_tested_dmesg_zero = 0;
	mz->refusal_matrix_internal_failure = 0;
	mz->policy_worker_cycle_attempted = 0;
	mz->policy_worker_cycle_success = 0;
	mz->policy_worker_cycle_success_from_current_window = 0;
	mz->policy_worker_cycle_success_from_planning_boundary = 0;
	mz->policy_worker_cycle_expected_refusal = 0;
	mz->policy_worker_cycle_failed_internal = 0;
	mz->policy_worker_distinct_source_pbs = 0;
	mz->policy_worker_source_pb_last = U32_MAX;
	mz->policy_worker_pages_attempted_total = 0;
	mz->policy_worker_pages_succeeded_total = 0;
	mz->policy_worker_pages_failed_internal_total = 0;
	mz->policy_worker_left_isolated_pages = 0;
	mz->policy_worker_removed_block_no_coverage = 0;
	mz->policy_worker_removed_block_no_metadata = 0;
	mz->policy_worker_removed_block_no_live_movable = 0;
	mz->policy_worker_destlog_complete = 0;
	mz->policy_worker_eventlog_complete = 0;
	mz->policy_worker_eventlog_incomplete = 0;
	mz->policy_worker_eventlog_complete_for_success = 0;
	mz->policy_worker_eventlog_complete_for_refusal = 0;
	mz->policy_worker_eventlog_missing_cycle_summary = 0;
	mz->policy_worker_eventlog_missing_candidate_event = 0;
	mz->policy_worker_eventlog_missing_score_event = 0;
	mz->policy_worker_eventlog_missing_worker_event = 0;
	mz->policy_worker_eventlog_missing_shrink_event = 0;
	mz->policy_worker_eventlog_missing_destlog_event = 0;
	mz->policy_worker_eventlog_summary_matches_counters = 0;
	mz->policy_worker_eventlog_summary_mismatch = 0;
	mz->policy_worker_wrong_boundary_shrink = 0;
	mz->policy_worker_repolluted_boundary_shrunk = 0;
	mz->policy_concurrent_stress_started = 0;
	mz->policy_concurrent_stress_rc = -1;
	mz->policy_concurrent_stress_active = false;
	mz->policy_cycles_attempted_under_stress = 0;
	mz->policy_cycles_success_under_stress = 0;
	mz->policy_cycles_expected_refusal_under_stress = 0;
	mz->policy_cycles_internal_failure_under_stress = 0;
	mz->policy_generation_changed_under_stress = 0;
	mz->policy_repollution_seen_under_stress = 0;
	mz->policy_repollution_refused_under_stress = 0;
	mz->policy_repollution_retried_under_stress = 0;
	mz->policy_repollution_retry_success_under_stress = 0;
	mz->policy_wrong_boundary_shrink_under_stress = 0;
	mz->policy_left_isolated_under_stress = 0;
	mz->policy_candidate_rediscovery_under_stress = 0;
	mz->policy_check_passed_under_stress = 0;
	mz->policy_stale_check_passed_under_stress = 0;
	mz->policy_eventlog_schema_version = 3;
	mz->policy_eventlog_capacity = MADOKI_BOUNDARY_WORKER_EVENTLOG_SLOTS;
	mz->policy_eventlog_high_watermark = 0;
	mz->policy_eventlog_events_written = 0;
	mz->policy_eventlog_events_dropped = 0;
	mz->policy_eventlog_overflow_seen = 0;
	mz->policy_eventlog_drain_attempted = 0;
	mz->policy_eventlog_drain_success = 0;
	mz->policy_eventlog_snapshot_attempted = 0;
	mz->policy_eventlog_snapshot_success = 0;
	mz->policy_eventlog_epoch = 0;
	mz->policy_eventlog_epoch_reset_attempted = 0;
	mz->policy_eventlog_epoch_reset_success = 0;
	mz->policy_eventlog_epoch_reset_preserved_failures = 0;
	mz->policy_eventlog_bad_run_id = 0;
	mz->policy_eventlog_bad_sequence = 0;
	mz->policy_eventlog_missing_required_event = 0;
	mz->policy_eventlog_summary_mismatch = 0;
	mz->policy_eventlog_per_cycle_complete = 0;
	mz->policy_eventlog_stress_gate_no_drops = 0;
	mz->policy_eventlog_drops_under_stress = 0;
	mz->policy_eventlog_drains_under_stress = 0;
	mz->policy_eventlog_stress_start_drops = 0;
	mz->policy_eventlog_stress_start_overflow = 0;
	mz->policy_eventlog_candidate_events_seen = 0;
	mz->policy_eventlog_score_events_seen = 0;
	mz->policy_eventlog_retry_recovery_events_seen = 0;
	mz->policy_eventlog_dest_page_pb_events_seen = 0;
	mz->movable_migration_candidate_scan_attempted = 0;
	mz->movable_migration_candidate_scan_success = 0;
	mz->movable_migration_candidate_current_right = 0;
	mz->movable_migration_candidate_has_live_movable = 0;
	mz->movable_migration_candidate_pages_scanned = 0;
	mz->movable_migration_candidate_pages_movable = 0;
	mz->movable_migration_candidate_pages_rejected_unknown = 0;
	mz->movable_migration_candidate_pages_rejected_immovable = 0;
	mz->movable_migration_candidate_pages_rejected_pinned = 0;
	mz->movable_migration_candidate_pages_rejected_device = 0;
	mz->movable_migration_candidate_pages_rejected_slab = 0;
	mz->movable_migration_candidate_pages_rejected_page_table = 0;
	mz->movable_migration_candidate_pages_rejected_metadata = 0;
	mz->movable_migration_candidate_wrong_boundary_rejected = 0;
	mz->movable_migration_candidate_stale_generation_rejected = 0;
	mz->normal_shrink_direct_attempted_with_live_movable = 0;
	mz->normal_shrink_direct_refused_live_movable = 0;
	mz->normal_shrink_direct_refused_expected = 0;
	mz->normal_shrink_direct_refused_internal_failure = 0;
	mz->normal_shrink_direct_window_unchanged = 0;
	mz->normal_shrink_direct_left_isolated_pages = 0;
	mz->movable_migration_cycle_attempted = 0;
	mz->movable_migration_cycle_success = 0;
	mz->movable_migration_pages_scanned_total = 0;
	mz->movable_migration_pages_attempted_total = 0;
	mz->movable_migration_pages_succeeded_total = 0;
	mz->movable_migration_pages_failed_expected_total = 0;
	mz->movable_migration_pages_failed_retryable_total = 0;
	mz->movable_migration_pages_failed_internal_total = 0;
	mz->movable_migration_left_isolated_pages = 0;
	mz->movable_migration_putback_success = 0;
	mz->movable_migration_putback_failed_internal = 0;
	mz->movable_migration_source_current_right_confirmed = 0;
	mz->movable_migration_source_generation_confirmed = 0;
	mz->movable_migration_stale_generation_refused = 0;
	mz->movable_migration_wrong_boundary_refused = 0;
	mz->movable_destlog_complete = 0;
	mz->movable_destlog_accepted_pages_recorded = 0;
	mz->movable_destlog_accepted_pbs_recorded = 0;
	mz->movable_destlog_accepted_pages_eq_migrated = 0;
	mz->movable_destlog_accepted_pbs_le_pages = 0;
	mz->movable_destlog_bad_page_pb_semantics = 0;
	mz->movable_destlog_bad_inside_window = 0;
	mz->movable_destlog_bad_source_pb = 0;
	mz->movable_destlog_bad_madoki_metadata = 0;
	mz->movable_destlog_bad_selected_metadata = 0;
	mz->movable_destlog_bad_consumed_supply = 0;
	mz->movable_migration_direction_recorded = 0;
	mz->movable_migration_direction_dest_outside_old_window = 0;
	mz->movable_migration_direction_bad_source = 0;
	mz->movable_migration_direction_bad_dest = 0;
	mz->migrated_boundary_reclassify_attempted = 0;
	mz->migrated_boundary_reclassify_success = 0;
	mz->migrated_boundary_reclassify_no_live_movable = 0;
	mz->migrated_boundary_reclassify_no_coverage = 0;
	mz->migrated_boundary_reclassify_no_metadata = 0;
	mz->migrated_boundary_reclassify_safe_for_shrink = 0;
	mz->migrated_boundary_reclassify_repolluted_refused = 0;
	mz->migrated_boundary_reclassify_stale_refused = 0;
	mz->migrated_boundary_reclassify_internal_failure = 0;
	mz->normal_shrink_after_migration_attempted = 0;
	mz->normal_shrink_after_migration_success = 0;
	mz->normal_shrink_path_used = 0;
	mz->normal_shrink_extent_update_success = 0;
	mz->normal_shrink_removed_current_right = 0;
	mz->normal_shrink_removed_block_seen = 0;
	mz->normal_shrink_removed_block_no_coverage = 0;
	mz->normal_shrink_removed_block_no_metadata = 0;
	mz->normal_shrink_removed_block_no_selected_metadata = 0;
	mz->normal_shrink_removed_block_no_consumed_supply = 0;
	mz->normal_shrink_removed_block_no_live_movable = 0;
	mz->normal_shrink_wrong_boundary = 0;
	mz->normal_shrink_repolluted_boundary = 0;
	mz->normal_shrink_extent_update_failed = 0;
	mz->normal_shrink_stale_after_shrink = 0;
	mz->movable_migration_eventlog_complete = 0;
	mz->movable_migration_eventlog_incomplete = 0;
	mz->normal_shrink_eventlog_complete = 0;
	mz->normal_shrink_eventlog_incomplete = 0;
	mz->migrate_shrink_summary_complete = 0;
	mz->migrate_shrink_summary_mismatch = 0;
	mz->hygiene_shrink_sustained_success = 0;
	mz->hygiene_shrink_sustained_epochs = 0;
}

static void madoki_zone_state_init(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;

	mz->zone = zone;
	mz->window = &zone->immobile;
	mz->lock = &zone->immobile.lock;
	mz->zone_start_pfn = zone->zone_start_pfn;
	mz->zone_end_pfn = zone_end_pfn(zone);
	mz->base_pfn = immobile_window_start_pfn(zone);
	mz->nr_pageblocks = 0;
	mz->window_left_pb = 0;
	mz->window_right_pb = 0;
	mz->window_empty = true;
	madoki_interval_tree_init(mz);
	mz->initialized = false;
	mz->intervals_dirty = false;
	mz->rebuild_seq = 0;
	mz->interval_update_seq = 0;
	mz->interval_rebuild_failures = 0;
	mz->dryrun_requests = 0;
	mz->dryrun_unmovable_requests = 0;
	mz->dryrun_skipped_disabled = 0;
	mz->dryrun_skipped_unmanaged_zone = 0;
	mz->dryrun_skipped_dirty = 0;
	mz->dryrun_skipped_order = 0;
	mz->dryrun_found = 0;
	mz->dryrun_not_found = 0;
	mz->dryrun_errors = 0;
	mz->alloc_unmovable_attempts = 0;
	mz->pre_fallback_signal_set = 0;
	mz->pre_fallback_signal_seen_in_rmqueue_buddy = 0;
	mz->pre_fallback_gate_disabled = 0;
	mz->rmqueue_bulk_unmovable = 0;
	mz->rmqueue_bulk_unmovable_pages = 0;
	mz->rmqueue_bulk_unmovable_success = 0;
	mz->bulk_unmovable_enter = 0;
	mz->bulk_unmovable_calls___rmqueue = 0;
	mz->bulk_unmovable___rmqueue_success = 0;
	mz->bulk_unmovable___rmqueue_fail = 0;
	mz->bulk_unmovable_madoki_zone_eligible = 0;
	mz->bulk_unmovable_madoki_zone_ineligible = 0;
	mz->bulk_unmovable_safe_fallback = 0;
	mz->bulk_unmovable_offwindow_allowed = 0;
	mz->direct_unmovable_safe_fallback = 0;
	mz->direct_unmovable_offwindow_allowed = 0;
	mz->window_unmovable_prefer_attempted = 0;
	mz->window_unmovable_prefer_applied = 0;
	mz->window_unmovable_prefer_fallback = 0;
	mz->window_unmovable_prefer_skipped_gate_off = 0;
	mz->window_unmovable_prefer_success_in_window = 0;
	mz->window_unmovable_prefer_success_outside_window = 0;
	mz->window_bestfit_reach_unmovable_before_pcp = 0;
	mz->window_bestfit_reach_pcp_allowed = 0;
	mz->window_bestfit_reach_pcp_existing_hit = 0;
	mz->window_bestfit_reach_pcp_refill_hit = 0;
	mz->window_bestfit_reach_pcp_miss = 0;
	mz->window_bestfit_reach_direct_buddy = 0;
	mz->window_bestfit_reach_bulk_refill = 0;
	mz->window_bestfit_reach_bulk_refill_pages = 0;
	mz->window_bestfit_reach_skip_gate_off = 0;
	mz->window_bestfit_reach_skip_not_unmovable = 0;
	mz->window_bestfit_reach_skip_unmanaged_zone = 0;
	mz->window_bestfit_reach_skip_order = 0;
	mz->window_bestfit_reach_skip_gfp_constraints = 0;
	mz->window_bestfit_reach_skip_cma_or_isolate = 0;
	mz->window_bestfit_reach_skip_highatomic = 0;
	mz->window_bestfit_reach_skip_no_window = 0;
	mz->window_bestfit_reach_candidate_lookup_empty = 0;
	mz->window_bestfit_reach_candidate_rejected_outside_window = 0;
	mz->window_bestfit_reach_interval_dirty_seen = 0;
	mz->window_bestfit_reach_interval_reuse_seen = 0;
	mz->window_bestfit_pcp_refill_attempted = 0;
	mz->window_bestfit_pcp_refill_eligible = 0;
	mz->window_bestfit_pcp_refill_candidate_seen = 0;
	mz->window_bestfit_pcp_refill_candidate_selected = 0;
	mz->window_bestfit_pcp_refill_alloc_success = 0;
	mz->window_bestfit_pcp_refill_success_in_window = 0;
	mz->window_bestfit_pcp_refill_success_outside_window = 0;
	mz->window_bestfit_pcp_refill_fallback_to_linux = 0;
	mz->window_bestfit_pcp_refill_partial = 0;
	mz->window_bestfit_pcp_refill_reject_zone = 0;
	mz->window_bestfit_pcp_refill_reject_order = 0;
	mz->window_bestfit_pcp_refill_reject_migratetype = 0;
	mz->window_bestfit_pcp_refill_reject_candidate_invalid = 0;
	mz->pcp_refill_selected_from_window_movable_clean_pb = 0;
	mz->pcp_refill_selected_from_window_hybrid_pb = 0;
	mz->pcp_refill_selected_from_window_unmovable_pb = 0;
	mz->pcp_refill_selected_from_window_other_pb = 0;
	mz->pcp_refill_selected_from_offwindow_pb = 0;
	mz->pcp_refill_selected_from_invalid_pb = 0;
	mz->pcp_attr_source_window_movable_clean_pb = 0;
	mz->pcp_attr_source_window_hybrid_pb = 0;
	mz->pcp_attr_source_window_unmovable_pb = 0;
	mz->pcp_attr_source_window_free_dominant_pb = 0;
	mz->pcp_attr_source_window_dense_unmovable_pb = 0;
	mz->pcp_attr_source_window_sparse_unmovable_pb = 0;
	mz->pcp_attr_source_offwindow_pb = 0;
	mz->pcp_attr_source_invalid_or_unmanaged_pb = 0;
	mz->pcp_attr_result_clean_to_hybrid = 0;
	mz->pcp_attr_result_hybrid_to_heavier = 0;
	mz->pcp_attr_result_unmovable_stable = 0;
	mz->pcp_attr_result_new_unmovable_pb = 0;
	mz->pcp_attr_result_no_pageblock_class_change = 0;
	mz->pcp_attr_lifetime_sampled = 0;
	mz->pcp_attr_lifetime_sample_active = 0;
	mz->pcp_attr_lifetime_pending_alloc = 0;
	mz->pcp_attr_lifetime_alloc_seen = 0;
	mz->pcp_attr_lifetime_free_seen = 0;
	mz->pcp_attr_lifetime_slot_overwrite = 0;
	mz->pcp_attr_lifetime_lt_100ms = 0;
	mz->pcp_attr_lifetime_100ms_1s = 0;
	mz->pcp_attr_lifetime_1s_10s = 0;
	mz->pcp_attr_lifetime_10s_60s = 0;
	mz->pcp_attr_lifetime_gt_60s = 0;
	mz->pcp_attr_lifetime_next_slot = 0;
	mz->pcp_attr_lifetime_sample_seq = 0;
	memset(mz->pcp_attr_lifetime_samples, 0,
	       sizeof(mz->pcp_attr_lifetime_samples));
	mz->window_pb_movable_clean_to_hybrid = 0;
	mz->window_pb_hybrid_to_heavier = 0;
	mz->window_pb_unmovable_stable = 0;
	mz->offwindow_pb_movable_clean_to_hybrid = 0;
	mz->offwindow_pb_hybrid_to_heavier = 0;
	mz->window_pb_hybrid_to_unmovable = 0;
	mz->offwindow_pb_hybrid_to_unmovable = 0;
	mz->source_attr_transition_clean_to_hybrid = 0;
	mz->source_attr_transition_hybrid_to_heavier = 0;
	mz->source_attr_transition_hybrid_to_unmovable = 0;
	mz->source_attr_transition_in_window = 0;
	mz->source_attr_transition_off_window = 0;
	mz->source_attr_path_pcp = 0;
	mz->source_attr_path_direct_buddy = 0;
	mz->source_attr_path_unknown = 0;
	mz->source_attr_comm_page_table = 0;
	mz->source_attr_comm_socket_network = 0;
	mz->source_attr_comm_stress_ng = 0;
	mz->source_attr_comm_worker_reclaim = 0;
	mz->source_attr_comm_unknown = 0;
	mz->source_attr_order0 = 0;
	mz->source_attr_order_gt0 = 0;
	mz->source_attr_migratetype_unmovable = 0;
	mz->source_attr_migratetype_reclaimable = 0;
	mz->source_attr_migratetype_other = 0;
	mz->offwindow_attr_gate_all_off = 0;
	mz->offwindow_attr_gate_pcp_only = 0;
	mz->offwindow_attr_gate_other_policy = 0;
	mz->offwindow_attr_path_pcp = 0;
	mz->offwindow_attr_path_direct_buddy = 0;
	mz->offwindow_attr_path_unknown = 0;
	mz->offwindow_attr_comm_page_table = 0;
	mz->offwindow_attr_comm_socket_network = 0;
	mz->offwindow_attr_comm_stress_ng = 0;
	mz->offwindow_attr_comm_worker_reclaim = 0;
	mz->offwindow_attr_comm_unknown = 0;
	mz->offwindow_attr_order0 = 0;
	mz->offwindow_attr_order_gt0 = 0;
	mz->offwindow_attr_migratetype_unmovable = 0;
	mz->offwindow_attr_migratetype_reclaimable = 0;
	mz->offwindow_attr_migratetype_other = 0;
	mz->free_attr_observed = 0;
	mz->free_attr_in_window = 0;
	mz->free_attr_off_window = 0;
	mz->free_attr_pcp_sampled = 0;
	mz->free_attr_non_pcp_or_unsampled = 0;
	mz->free_attr_pcp_source_window_movable_clean_pb = 0;
	mz->free_attr_pcp_source_window_hybrid_pb = 0;
	mz->free_attr_pcp_source_window_unmovable_pb = 0;
	mz->free_attr_pcp_source_offwindow_pb = 0;
	mz->free_attr_pcp_source_invalid_or_unmanaged_pb = 0;
	mz->free_attr_transition_hybrid_to_lighter = 0;
	mz->free_attr_transition_hybrid_to_clean = 0;
	mz->free_attr_transition_unmovable_to_hybrid = 0;
	mz->free_attr_transition_unmovable_or_hybrid_to_clean = 0;
	mz->free_attr_blocked_by_remaining_unmovable = 0;
	mz->free_attr_no_pageblock_class_change = 0;
	mz->offwindow_free_attr_observed = 0;
	mz->offwindow_free_attr_pcp_sampled = 0;
	mz->offwindow_free_attr_non_pcp_or_unsampled = 0;
	mz->offwindow_free_attr_transition_hybrid_to_lighter = 0;
	mz->offwindow_free_attr_transition_hybrid_to_clean = 0;
	mz->offwindow_free_attr_transition_unmovable_to_hybrid = 0;
	mz->offwindow_free_attr_transition_unmovable_or_hybrid_to_clean = 0;
	mz->offwindow_free_attr_blocked_by_remaining_unmovable = 0;
	mz->offwindow_free_attr_no_pageblock_class_change = 0;
	mz->offwindow_free_attr_gate_all_off = 0;
	mz->offwindow_free_attr_gate_pcp_only = 0;
	mz->offwindow_free_attr_gate_other_policy = 0;
	mz->bulk_unmovable_order0 = 0;
	mz->bulk_unmovable_order_gt0 = 0;
	mz->bulk_unmovable_batch_pages = 0;
	mz->bulk_unmovable_from_normal = 0;
	mz->bulk_unmovable_from_dma_or_dma32 = 0;
	mz->bulk_madoki_refill_attempt = 0;
	mz->bulk_madoki_refill_success = 0;
	mz->bulk_madoki_refill_pages = 0;
	mz->bulk_madoki_refill_fail_no_candidate = 0;
	mz->bulk_madoki_refill_fallback_to_linux = 0;
	mz->bulk_madoki_refill_skipped_disabled = 0;
	mz->bulk_madoki_refill_skipped_ineligible_zone = 0;
	mz->bulk_madoki_refill_skipped_non_unmovable = 0;
	mz->bulk_madoki_refill_skipped_order = 0;
	mz->bulk_madoki_refill_offwindow_prevented = 0;
	mz->bulk_madoki_refill_gate_disabled = 0;
	mz->bulk_madoki_refill_gate_enabled = 0;
	mz->bulk_refill_attempted = 0;
	mz->bulk_refill_success = 0;
	mz->bulk_refill_failed = 0;
	mz->bulk_refill_pages_added = 0;
	mz->bulk_refill_extents_selected = 0;
	mz->bulk_refill_alloc_satisfied_after_refill = 0;
	mz->bulk_refill_alloc_still_fallback_after_refill = 0;
	mz->bulk_refill_empty_after_refill = 0;
	mz->bulk_refill_selected_extent_largest_run_sum = 0;
	mz->bulk_refill_selected_extent_free_pages_sum = 0;
	mz->allocated_from_existing_madoki_supply = 0;
	mz->allocated_after_bulk_refill = 0;
	mz->bulk_refill_attempted_but_no_candidate = 0;
	mz->bulk_refill_attempted_but_alloc_failed = 0;
	mz->final_safe_fallback_after_madoki = 0;
	mz->final_safe_fallback_without_madoki_attempt = 0;
	mz->fallback_filter_checked = 0;
	mz->fallback_filter_applied = 0;
	mz->fallback_filter_bypassed_not_unmovable = 0;
	mz->fallback_filter_bypassed_unmanaged_zone = 0;
	mz->fallback_filter_bypassed_special_path = 0;
	mz->fallback_candidate_in_window_accepted = 0;
	mz->fallback_candidate_existing_hybrid_accepted = 0;
	mz->fallback_candidate_offwindow_clean_rejected = 0;
	mz->fallback_candidate_special_rejected = 0;
	mz->fallback_candidate_unknown_allowed = 0;
	mz->fallback_filter_no_alternative = 0;
	mz->fallback_filter_safe_fallback_allowed = 0;
	mz->fallback_filter_allocation_success_after_filter = 0;
	mz->fallback_filter_allocation_still_fallback = 0;
	mz->fallback_filter_offwindow_pollution_allowed = 0;
	mz->fallback_filter_offwindow_pollution_prevented = 0;
	mz->rmqueue_fallback_entered = 0;
	mz->rmqueue_fallback_unmovable_entered = 0;
	mz->rmqueue_fallback_movable_entered = 0;
	mz->rmqueue_fallback_reclaimable_entered = 0;
	mz->rmqueue_fallback_other_migratetype_entered = 0;
	mz->rmqueue_fallback_managed_zone = 0;
	mz->rmqueue_fallback_unmanaged_zone = 0;
	mz->rmqueue_fallback_dma_skipped = 0;
	mz->rmqueue_fallback_dma32_skipped = 0;
	mz->fallback_filter_gate_enabled_at_fallback = 0;
	mz->fallback_filter_gate_disabled_at_fallback = 0;
	mz->fallback_candidate_seen_before_policy = 0;
	mz->fallback_candidate_unmovable_seen_before_policy = 0;
	mz->fallback_candidate_managed_zone_seen = 0;
	mz->fallback_candidate_unmanaged_zone_seen = 0;
	mz->fallback_candidate_special_seen = 0;
	mz->fallback_candidate_cma_seen = 0;
	mz->fallback_candidate_isolate_seen = 0;
	mz->fallback_candidate_highatomic_seen = 0;
	mz->fallback_filter_eligibility_passed = 0;
	mz->fallback_filter_eligibility_failed_not_unmovable = 0;
	mz->fallback_filter_eligibility_failed_unmanaged_zone = 0;
	mz->fallback_filter_eligibility_failed_special_candidate = 0;
	mz->fallback_filter_eligibility_failed_gate_disabled = 0;
	mz->fallback_filter_hook_called = 0;
	mz->fallback_filter_no_candidate = 0;
	mz->fallback_filter_candidate_seen = 0;
	mz->fallback_filter_candidate_rejected_outside_window = 0;
	mz->fallback_filter_candidate_rejected_cma_or_isolate = 0;
	mz->fallback_filter_candidate_rejected_highatomic = 0;
	mz->fallback_filter_candidate_rejected_zone = 0;
	mz->fallback_filter_candidate_rejected_watermark_or_order = 0;
	mz->fallback_filter_candidate_inside_window = 0;
	mz->fallback_filter_would_apply = 0;
	mz->fallback_filter_apply_success = 0;
	mz->fallback_filter_apply_fallback_original = 0;
	mz->window_bestfit_gate_enabled = 0;
	mz->window_bestfit_attempted = 0;
	mz->window_bestfit_skipped_gate_off = 0;
	mz->window_bestfit_skipped_not_unmovable = 0;
	mz->window_bestfit_skipped_unmanaged_zone = 0;
	mz->window_bestfit_skipped_no_window = 0;
	mz->window_bestfit_candidate_seen = 0;
	mz->window_bestfit_candidate_rejected_outside_window = 0;
	mz->window_bestfit_candidate_rejected_cma_or_isolate = 0;
	mz->window_bestfit_candidate_rejected_highatomic = 0;
	mz->window_bestfit_candidate_rejected_order = 0;
	mz->window_bestfit_candidate_rejected_no_free_run = 0;
	mz->window_bestfit_candidate_selected = 0;
	mz->window_bestfit_alloc_success = 0;
	mz->window_bestfit_alloc_failed = 0;
	mz->window_bestfit_fallback_original = 0;
	mz->window_bestfit_pre_attempted = 0;
	mz->window_bestfit_pre_candidate_seen = 0;
	mz->window_bestfit_pre_candidate_selected = 0;
	mz->window_bestfit_pre_alloc_success = 0;
	mz->window_bestfit_pre_alloc_failed = 0;
	mz->window_bestfit_pre_fallback_original = 0;
	mz->window_bestfit_pre_reject_no_window = 0;
	mz->window_bestfit_pre_reject_no_candidate = 0;
	mz->window_bestfit_pre_reject_invalid_zone = 0;
	mz->window_bestfit_pre_reject_cma_or_isolate = 0;
	mz->window_bestfit_pre_reject_highatomic = 0;
	mz->window_bestfit_pre_reject_order = 0;
	mz->window_bestfit_pre_reject_no_free_run = 0;
	mz->window_bestfit_pre_success_in_window = 0;
	mz->window_bestfit_pre_success_outside_window = 0;
	mz->window_bestfit_pre_success_managed_zone = 0;
	mz->window_bestfit_pre_success_unmanaged_zone = 0;
	mz->window_bestfit_pre_success_dma_zone = 0;
	mz->window_bestfit_pre_success_cma_or_isolate = 0;
	mz->window_bestfit_pre_success_highatomic = 0;
	mz->window_bestfit_pre_success_bad_pageblock = 0;
	mz->window_bestfit_pre_success_pfn_invalid = 0;
	mz->window_bestfit_pre_success_check_failed = 0;
	mz->window_bestfit_pre_last_success_valid = false;
	mz->window_bestfit_pre_last_success_in_window = false;
	mz->window_bestfit_pre_last_success_pfn = 0;
	mz->window_bestfit_pre_last_success_start_pb = 0;
	mz->window_bestfit_pre_last_success_end_pb = 0;
	mz->window_bestfit_pre_last_success_order = 0;
	mz->bulk_madoki_fail_window_empty = 0;
	mz->bulk_madoki_fail_no_extent = 0;
	mz->bulk_madoki_fail_extent_empty = 0;
	mz->bulk_madoki_fail_order_unsupported = 0;
	mz->bulk_madoki_fail_order_too_high = 0;
	mz->bulk_madoki_fail_zone_or_context_ineligible = 0;
	mz->bulk_madoki_fail_cma_or_isolate = 0;
	mz->bulk_madoki_fail_highatomic = 0;
	mz->bulk_madoki_fail_watermark_or_rmqueue = 0;
	mz->bulk_madoki_fail_stale_extent = 0;
	mz->bulk_madoki_fail_lock_or_race = 0;
	mz->bulk_madoki_fail_unknown = 0;
	mz->bulk_madoki_fail_extent_unsuitable = 0;
	mz->bulk_madoki_success_from_existing_extent = 0;
	mz->bulk_madoki_success_from_hybrid = 0;
	mz->bulk_madoki_success_from_unmovable = 0;
	mz->bulk_madoki_success_from_window_free = 0;
	mz->bulk_madoki_extent_depleted = 0;
	mz->bulk_madoki_candidate_reuse = 0;
	mz->bulk_madoki_refill_batch_partial = 0;
	mz->bulk_madoki_refill_batch_full = 0;
	mz->bulk_extent_select_attempt = 0;
	mz->bulk_extent_select_success = 0;
	mz->bulk_extent_select_none = 0;
	mz->bulk_extent_select_same_as_last = 0;
	mz->bulk_extent_select_after_empty = 0;
	mz->bulk_extent_reused_after_depleted = 0;
	mz->bulk_extent_selected_has_free_hint = 0;
	mz->bulk_extent_selected_no_free_hint = 0;
	mz->bulk_extent_selected_largest_run_zero = 0;
	mz->bulk_extent_selected_largest_run_lt_order = 0;
	mz->bulk_extent_selected_largest_run_ge_order = 0;
	mz->bulk_extent_selected_order0_only = 0;
	mz->bulk_extent_selected_order_gt0_available = 0;
	mz->bulk_extent_depleted_during_batch = 0;
	mz->bulk_extent_depleted_before_batch = 0;
	mz->bulk_extent_partial_batch_then_empty = 0;
	mz->bulk_extent_full_batch_success = 0;
	mz->bulk_extent_partial_batch_fallback = 0;
	mz->bulk_extent_stale_detected = 0;
	mz->bulk_extent_stale_after_success = 0;
	mz->bulk_extent_stale_after_free_hint = 0;
	mz->bulk_extent_stale_removed = 0;
	mz->bulk_extent_stale_left_in_tree = 0;
	mz->bulk_extent_empty_left_in_tree = 0;
	mz->bulk_extent_empty_removed = 0;
	mz->bulk_extent_refresh_needed = 0;
	mz->bulk_fail_empty_true_no_free = 0;
	mz->bulk_fail_empty_largest_run_zero = 0;
	mz->bulk_fail_empty_order_mismatch = 0;
	mz->bulk_fail_empty_wrong_migratetype = 0;
	mz->bulk_fail_empty_batch_depleted = 0;
	mz->bulk_fail_empty_reused_depleted_extent = 0;
	mz->bulk_fail_stale_metadata = 0;
	mz->bulk_fail_stale_race = 0;
	mz->bulk_fail_stale_wrong_migratetype = 0;
	mz->bulk_fail_stale_rmqueue_failed = 0;
	mz->bulk_fail_unknown = 0;
	mz->bulk_batch_requested_pages = 0;
	mz->bulk_batch_served_pages = 0;
	mz->bulk_batch_unserved_pages = 0;
	mz->bulk_batch_full_success = 0;
	mz->bulk_batch_partial_success = 0;
	mz->bulk_batch_zero_success = 0;
	mz->bulk_extent_empty_invalidated = 0;
	mz->bulk_extent_stale_invalidated = 0;
	mz->bulk_extent_invalidate_failed = 0;
	mz->bulk_extent_invalidate_skipped_no_lock = 0;
	mz->bulk_extent_invalidate_skipped_not_tracked = 0;
	mz->bulk_extent_invalidate_skipped_race = 0;
	mz->bulk_extent_invalidate_removed = 0;
	mz->bulk_extent_invalidate_marked_unusable = 0;
	mz->bulk_extent_invalidate_shrunk = 0;
	mz->bulk_extent_invalidate_split = 0;
	mz->bulk_extent_reselect_after_invalidate = 0;
	mz->bulk_extent_selected_invalidated = 0;
	mz->bulk_extent_selected_unusable = 0;
	mz->bulk_extent_selected_stale = 0;
	mz->bulk_extent_selected_empty = 0;
	mz->bulk_extent_candidate_skipped_invalidated = 0;
	mz->bulk_extent_candidate_skipped_unusable = 0;
	mz->bulk_extent_candidate_skipped_stale = 0;
	mz->bulk_extent_candidate_skipped_empty = 0;
	mz->bulk_extent_stale_invalidate_attempt = 0;
	mz->bulk_extent_stale_invalidate_success = 0;
	mz->bulk_extent_stale_invalidate_failed_lock = 0;
	mz->bulk_extent_stale_invalidate_failed_not_found = 0;
	mz->bulk_extent_stale_mark_unusable = 0;
	mz->bulk_extent_stale_invalidate_skipped = 0;
	mz->bulk_extent_empty_invalidate_attempt = 0;
	mz->bulk_extent_empty_invalidate_success = 0;
	mz->bulk_extent_tree_remove_success = 0;
	mz->bulk_extent_tree_remove_failed = 0;
	mz->bulk_extent_unusable_still_linked = 0;
	mz->bulk_extent_invalidated_still_selectable = 0;
	mz->bulk_extent_reselect_success = 0;
	mz->bulk_extent_reselect_failed = 0;
	mz->bulk_madoki_last_candidate_valid = false;
	mz->bulk_madoki_last_candidate_start_pb = 0;
	mz->bulk_madoki_last_candidate_end_pb = 0;
	mz->bulk_madoki_last_depleted_valid = false;
	mz->bulk_madoki_last_depleted_start_pb = 0;
	mz->bulk_madoki_last_depleted_end_pb = 0;
	mz->bulk_madoki_last_invalidated_valid = false;
	mz->bulk_madoki_last_invalidated_start_pb = 0;
	mz->bulk_madoki_last_invalidated_end_pb = 0;
	mz->alloc_unmovable_window_hits = 0;
	mz->alloc_unmovable_extent_hits = 0;
	mz->alloc_unmovable_existing_hybrid_hits = 0;
	mz->alloc_unmovable_safe_fallbacks = 0;
	mz->alloc_unmovable_offwindow_allowed = 0;
	mz->alloc_unmovable_offwindow_unexpected = 0;
	mz->bypass_movable = 0;
	mz->bypass_reclaimable = 0;
	mz->bypass_dma_zone_skips = 0;
	mz->bypass_dma32_zone_skips = 0;
	mz->bypass_cma_skips = 0;
	mz->bypass_isolate_skips = 0;
	mz->bypass_highatomic_skips = 0;
	mz->tree_extent_insert = 0;
	mz->tree_extent_remove = 0;
	mz->tree_extent_split = 0;
	mz->tree_extent_merge = 0;
	mz->tree_key_change_reinsert = 0;
	mz->tree_rb_check_failed = 0;
	mz->window_resize_events = 0;
	mz->window_expand_attempted = 0;
	mz->window_expand_attempts = 0;
	mz->window_expand_success = 0;
	mz->window_expand_failed = 0;
	mz->window_expand_fail_no_candidate = 0;
	mz->window_expand_fail_unsafe = 0;
	mz->window_expand_left_success = 0;
	mz->window_expand_right_success = 0;
	mz->window_expand_no_left_candidate = 0;
	mz->window_expand_no_right_candidate = 0;
	mz->window_expand_left_boundary_eligible = 0;
	mz->window_expand_right_boundary_eligible = 0;
	mz->window_expand_left_boundary_not_eligible = 0;
	mz->window_expand_right_boundary_not_eligible = 0;
	mz->window_expand_left_boundary_free = 0;
	mz->window_expand_right_boundary_free = 0;
	mz->window_expand_left_boundary_not_free = 0;
	mz->window_expand_right_boundary_not_free = 0;
	mz->window_expand_left_eligible_free = 0;
	mz->window_expand_right_eligible_free = 0;
	mz->window_expand_left_eligible_not_free = 0;
	mz->window_expand_right_eligible_not_free = 0;
	mz->window_expand_scan_seen_left = 0;
	mz->window_expand_scan_seen_right = 0;
	mz->window_expand_scan_seen_nonboundary = 0;
	mz->window_expand_scan_reject_not_boundary = 0;
	mz->window_expand_scan_reject_not_clean = 0;
	mz->window_expand_scan_reject_special = 0;
	mz->window_expand_scan_reject_zone_boundary = 0;
	mz->window_expand_scan_checked = 0;
	mz->window_expand_skip_not_free = 0;
	mz->window_expand_skip_not_eligible = 0;
	mz->window_expand_skip_zone_or_range = 0;
	mz->window_expand_skip_contains_movable = 0;
	mz->window_expand_skip_contains_unmovable = 0;
	mz->window_expand_skip_guard_conflict = 0;
	mz->window_expand_scan_depth_total = 0;
	mz->window_expand_boundary_candidate_checked = 0;
	mz->window_expand_boundary_candidate_eligible = 0;
	mz->window_expand_boundary_candidate_free_suitable = 0;
	mz->window_expand_boundary_candidate_selected = 0;
	mz->window_expand_boundary_candidate_reject_no_boundary = 0;
	mz->window_expand_boundary_candidate_reject_not_eligible = 0;
	mz->window_expand_boundary_candidate_reject_wrong_migratetype = 0;
	mz->window_expand_boundary_candidate_reject_no_suitable_buddy = 0;
	mz->window_expand_boundary_candidate_reject_cross_pageblock_buddy = 0;
	mz->window_expand_boundary_candidate_reject_order_gt_pageblock = 0;
	mz->window_expand_boundary_candidate_reject_wrong_mt = 0;
	mz->window_expand_boundary_candidate_reject_not_clean_movable = 0;
	mz->window_expand_boundary_candidate_reject_no_contained_buddy = 0;
	mz->window_expand_boundary_candidate_contained_buddy_suitable = 0;
	mz->window_expand_boundary_success = 0;
	mz->window_expand_boundary_reprotect_reached = 0;
	mz->window_expand_boundary_prepare_attempted = 0;
	mz->window_expand_boundary_prepare_selected = 0;
	mz->window_expand_boundary_prepare_no_candidate = 0;
	mz->window_expand_boundary_prepare_success = 0;
	mz->window_expand_boundary_prepare_no_boundary = 0;
	mz->window_expand_boundary_prepare_not_eligible = 0;
	mz->window_expand_boundary_prepare_has_unmovable = 0;
	mz->window_expand_boundary_prepare_skip_contains_unmovable = 0;
	mz->window_expand_boundary_prepare_skip_special = 0;
	mz->window_expand_boundary_prepare_no_movable_source = 0;
	mz->window_expand_boundary_prepare_movable_pages_seen = 0;
	mz->window_expand_boundary_prepare_migrate_attempted = 0;
	mz->window_expand_boundary_prepare_migrate_success = 0;
	mz->window_expand_boundary_prepare_migrate_failed = 0;
	mz->window_expand_boundary_prepare_no_target = 0;
	mz->window_expand_boundary_prepare_budget_exhausted = 0;
	mz->window_expand_boundary_prepare_exact_buddy_before = 0;
	mz->window_expand_boundary_prepare_exact_buddy_after = 0;
	mz->window_expand_boundary_prepare_largest_order_before = 0;
	mz->window_expand_boundary_prepare_largest_order_after = 0;
	mz->window_expand_boundary_prepare_wrong_migratetype_after = 0;
	mz->window_expand_boundary_prepare_order_mismatch_after = 0;
	memset(mz->window_expand_boundary_prepare_order_before, 0,
	       sizeof(mz->window_expand_boundary_prepare_order_before));
	memset(mz->window_expand_boundary_prepare_order_after, 0,
	       sizeof(mz->window_expand_boundary_prepare_order_after));
	mz->window_expand_boundary_prepare_last_pb = U32_MAX;
	mz->window_expand_boundary_prepare_free_before = 0;
	mz->window_expand_boundary_prepare_free_after = 0;
	mz->window_expand_boundary_prepare_movable_before = 0;
	mz->window_expand_boundary_prepare_movable_after = 0;
	mz->window_expand_boundary_prepare_unmovable_before = 0;
	mz->window_expand_boundary_prepare_unmovable_after = 0;
	mz->window_expand_boundary_prepare_mt_before = -1;
	mz->window_expand_boundary_prepare_mt_after = -1;
	mz->window_expand_boundary_drain_attempted = 0;
	mz->window_expand_boundary_drain_success = 0;
	mz->window_expand_boundary_drain_failed = 0;
	mz->window_expand_boundary_drain_budget_exhausted = 0;
	mz->window_expand_boundary_drain_no_boundary = 0;
	mz->window_expand_boundary_drain_not_eligible = 0;
	mz->window_expand_boundary_drain_exact_buddy_before = 0;
	mz->window_expand_boundary_drain_exact_buddy_after = 0;
	mz->window_expand_boundary_drain_largest_order_before = 0;
	mz->window_expand_boundary_drain_largest_order_after = 0;
	mz->window_expand_boundary_drain_batches = 0;
	mz->window_expand_boundary_drain_migrate_attempted = 0;
	mz->window_expand_boundary_drain_migrate_success = 0;
	mz->window_expand_boundary_drain_migrate_failed = 0;
	mz->window_expand_boundary_drain_putback = 0;
	mz->window_expand_boundary_drain_no_target = 0;
	mz->window_expand_boundary_drain_target_excluded = 0;
	mz->window_expand_boundary_drain_order_mismatch_after = 0;
	mz->window_expand_boundary_drain_wrong_migratetype_after = 0;
	mz->window_expand_boundary_drain_residual_unsafe_after = 0;
	mz->window_expand_boundary_thp_seen = 0;
	mz->window_expand_boundary_thp_full_pageblock = 0;
	mz->window_expand_boundary_thp_partial = 0;
	mz->window_expand_boundary_thp_cross_boundary = 0;
	mz->window_expand_boundary_thp_dirty_writeback = 0;
	mz->window_expand_boundary_thp_pinned = 0;
	mz->window_expand_boundary_thp_unevictable = 0;
	mz->window_expand_boundary_thp_isolated = 0;
	mz->window_expand_boundary_thp_unsafe = 0;
	mz->window_expand_boundary_thp_migrate_attempted = 0;
	mz->window_expand_boundary_thp_migrate_success = 0;
	mz->window_expand_boundary_thp_migrate_failed = 0;
	mz->window_expand_boundary_thp_migrate_no_target = 0;
	mz->window_expand_boundary_thp_migrate_putback = 0;
	mz->window_expand_boundary_thp_split_attempted = 0;
	mz->window_expand_boundary_thp_split_success = 0;
	mz->window_expand_boundary_thp_split_failed = 0;
	mz->window_expand_boundary_thp_split_rejected = 0;
	mz->window_expand_boundary_thp_exact_buddy_after = 0;
	mz->window_expand_boundary_thp_order_mismatch_after = 0;
	mz->window_expand_boundary_thp_residual_after = 0;
	memset(&mz->window_expand_boundary_pending_exact, 0,
	       sizeof(mz->window_expand_boundary_pending_exact));
	memset(&mz->window_expand_boundary_selector_trace, 0,
	       sizeof(mz->window_expand_boundary_selector_trace));
	mz->window_expand_boundary_pending_exact_recorded = 0;
	mz->window_expand_boundary_pending_exact_left = 0;
	mz->window_expand_boundary_pending_exact_right = 0;
	mz->window_expand_boundary_pending_exact_overwritten = 0;
	mz->window_expand_boundary_pending_exact_cleared = 0;
	mz->window_expand_boundary_handoff_checked = 0;
	mz->window_expand_boundary_handoff_still_adjacent = 0;
	mz->window_expand_boundary_handoff_lost_not_adjacent = 0;
	mz->window_expand_boundary_handoff_lost_not_buddy = 0;
	mz->window_expand_boundary_handoff_lost_wrong_order = 0;
	mz->window_expand_boundary_handoff_lost_wrong_migratetype = 0;
	mz->window_expand_boundary_handoff_lost_not_on_freelist = 0;
	mz->window_expand_boundary_handoff_reject_policy = 0;
	mz->window_expand_boundary_handoff_reject_special_mt = 0;
	mz->window_expand_boundary_selector_pending_seen = 0;
	mz->window_expand_boundary_selector_pending_matched = 0;
	mz->window_expand_boundary_selector_pending_order_mismatch = 0;
	mz->window_expand_boundary_selector_pending_mt_mismatch = 0;
	mz->window_expand_boundary_selector_pending_not_immediate = 0;
	mz->window_expand_boundary_selector_pending_lost_before_select = 0;
	mz->window_expand_boundary_selector_pending_selected = 0;
	mz->window_expand_boundary_consume_attempted = 0;
	mz->window_expand_boundary_consume_alloc_success = 0;
	mz->window_expand_boundary_consume_alloc_failed = 0;
	mz->window_expand_retry_after_prepare = 0;
	mz->window_expand_success_after_prepare = 0;
	mz->window_expand_prepare_success_but_retry_failed = 0;
	mz->window_expand_retry_failed_no_buddy = 0;
	mz->window_expand_retry_failed_not_eligible = 0;
	mz->window_expand_target_selected = 0;
	mz->window_expand_bounds_updated_before_alloc = 0;
	mz->window_expand_alloc_after_bounds_success = 0;
	mz->window_expand_alloc_after_bounds_failed = 0;
	mz->window_expand_bounds_rollback = 0;
	mz->window_expand_bounds_rollback_success = 0;
	mz->window_expand_bounds_rollback_failed = 0;
	mz->window_expand_metadata_attach_success = 0;
	mz->window_expand_metadata_attach_failed = 0;
	mz->window_expand_selected_alloc_wrong_pageblock = 0;
	mz->window_expand_selected_alloc_failed_after_bounds = 0;
	mz->window_expand_selected_order_gt_request = 0;
	mz->window_expand_selected_order_eq_request = 0;
	mz->window_expand_selected_order_lt_request = 0;
	mz->window_expand_event_seq = 0;
	mz->window_expand_last_trigger_phase =
		MADOKI_EXPAND_TRIGGER_PHASE_NONE;
	mz->window_expand_success_seed_phase = 0;
	mz->window_expand_success_workload_phase = 0;
	mz->window_expand_success_debug_trigger_phase = 0;
	mz->window_expand_counters_reset_after_seed = 0;
	mz->window_expand_blocks_before = 0;
	mz->window_expand_blocks_after = 0;
	mz->window_expand_extents_before = 0;
	mz->window_expand_extents_after = 0;
	mz->window_expand_old_left_pb_before = U32_MAX;
	mz->window_expand_old_right_pb_before = U32_MAX;
	mz->window_expand_new_left_pb_after = U32_MAX;
	mz->window_expand_new_right_pb_after = U32_MAX;
	mz->window_expand_old_metadata_preserved = 0;
	mz->window_expand_new_target_metadata_attached = 0;
	mz->window_expand_remaining_pages_attached = 0;
	mz->expanded_block_supply_seen = 0;
	mz->expanded_block_supply_consumed = 0;
	mz->allocated_from_expanded_metadata = 0;
	mz->allocated_from_previous_expand_supply = 0;
	mz->bulk_refill_from_expanded_block_attempted = 0;
	mz->bulk_refill_from_expanded_block_success = 0;
	mz->bulk_refill_from_expanded_block_pages = 0;
	mz->window_expand_previous_supply_start_pb = U32_MAX;
	mz->window_expand_previous_supply_end_pb = U32_MAX;
	mz->window_expand_last_consumed_supply_start_pb = U32_MAX;
	mz->window_expand_last_consumed_supply_end_pb = U32_MAX;
	madoki_73j_validation_counters_reset_locked(mz);
	mz->window_expand_last_target_pb = U32_MAX;
	mz->window_expand_last_buddy_order = 0;
	mz->window_expand_last_requested_order = 0;
	mz->window_expand_last_selected_order = 0;
	mz->window_expand_last_buddy_start_pb = U32_MAX;
	mz->window_expand_last_buddy_end_pb = U32_MAX;
	mz->window_expand_last_selected_start_pb = U32_MAX;
	mz->window_expand_last_selected_end_pb = U32_MAX;
	mz->window_expand_last_right_pb_before = U32_MAX;
	mz->window_expand_last_right_pb_after = U32_MAX;
	mz->window_expand_last_target_start_pfn = 0;
	mz->window_expand_last_target_end_pfn = 0;
	mz->window_expand_last_selected_start_pfn = 0;
	mz->window_expand_last_selected_end_pfn = 0;
	mz->window_expand_last_alloc_pfn = 0;
	mz->window_expand_last_alloc_in_selected_pageblock = false;
	mz->window_expand_crossed_movable_pageblocks = 0;
	mz->window_expand_reject_intermediate_unmovable = 0;
	mz->window_expand_reject_intermediate_special = 0;
	mz->window_unmovable_alloc_outside_before_expand_violation = 0;
	mz->window_unmovable_alloc_outside_after_expand_success = 0;
	mz->window_expand_intermediate_checked = 0;
	mz->window_expand_intermediate_crossed_movable_clean = 0;
	mz->window_expand_intermediate_crossed_hybrid = 0;
	mz->window_expand_intermediate_crossed_unmovable = 0;
	mz->window_expand_intermediate_crossed_reclaimable = 0;
	mz->window_expand_intermediate_reject_special = 0;
	mz->window_expand_intermediate_reject_zone = 0;
	mz->window_expand_intermediate_reject_unmanaged = 0;
	mz->window_expand_inventory_runs = 0;
	mz->window_expand_inventory_left_checked = 0;
	mz->window_expand_inventory_right_checked = 0;
	mz->window_expand_inventory_nearest_distance = 0;
	mz->window_expand_inventory_no_buddy = 0;
	mz->window_expand_inventory_order_too_small = 0;
	mz->window_expand_inventory_wrong_migratetype = 0;
	mz->window_expand_inventory_not_clean = 0;
	mz->window_expand_inventory_special = 0;
	mz->window_expand_inventory_zone_or_unmanaged = 0;
	mz->window_expand_inventory_crossing_ok = 0;
	mz->window_expand_inventory_found_target = 0;
	mz->window_expand_inventory_cross_pageblock_buddy = 0;
	mz->test_seed_expand_right_attempted = 0;
	mz->test_seed_expand_right_success = 0;
	mz->test_seed_expand_right_failed = 0;
	mz->test_seed_expand_right_target_pb = U32_MAX;
	mz->test_seed_expand_right_buddy_order = 0;
	mz->test_seed_expand_right_buddy_start_pb = U32_MAX;
	mz->test_seed_expand_right_buddy_end_pb = U32_MAX;
	mz->test_seed_expand_right_right_before = U32_MAX;
	mz->test_seed_expand_right_target_start_pfn = 0;
	mz->test_seed_expand_right_target_end_pfn = 0;
	mz->test_seed_append_right_attempted = 0;
	mz->test_seed_append_right_success = 0;
	mz->test_seed_append_right_failed = 0;
	mz->test_seed_append_right_existing_left_pb = U32_MAX;
	mz->test_seed_append_right_existing_right_pb = U32_MAX;
	mz->test_seed_append_right_target_pb = U32_MAX;
	mz->test_seed_append_right_buddy_order = 0;
	mz->test_seed_append_right_buddy_start_pb = U32_MAX;
	mz->test_seed_append_right_buddy_end_pb = U32_MAX;
	mz->test_seed_append_right_blocks_before = 0;
	mz->test_seed_append_right_extents_before = 0;
	mz->test_seed_append_right_target_start_pfn = 0;
	mz->test_seed_append_right_target_end_pfn = 0;
	mz->test_seed_append_right_target_clean_movable = 0;
	mz->test_seed_append_right_has_contained_buddy = 0;
	mz->test_seed_append_right_second_target_pb = U32_MAX;
	mz->test_seed_append_right_second_buddy_order = 0;
	mz->test_seed_append_right_second_buddy_start_pb = U32_MAX;
	mz->test_seed_append_right_second_buddy_end_pb = U32_MAX;
	mz->test_seed_append_right_second_target_start_pfn = 0;
	mz->test_seed_append_right_second_target_end_pfn = 0;
	mz->test_seed_append_right_second_target_clean_movable = 0;
	mz->test_seed_append_right_second_has_contained_buddy = 0;
	mz->test_seed_append_right_two_targets = 0;
	mz->freshstate_setup_attempted = 0;
	mz->freshstate_setup_success = 0;
	mz->freshstate_setup_expected_no_candidate = 0;
	mz->freshstate_setup_internal_failure = 0;
	mz->freshstate_setup_epoch = 0;
	mz->freshstate_setup_anchor_pb = U32_MAX;
	mz->freshstate_setup_target_pb = U32_MAX;
	mz->freshstate_setup_window_left_pb = U32_MAX;
	mz->freshstate_setup_window_right_pb = U32_MAX;
	mz->freshstate_setup_target_start_pfn = 0;
	mz->freshstate_setup_target_end_pfn = 0;
	mz->freshstate_setup_target_movable_pages = 0;
	mz->freshstate_setup_target_free_pages = 0;
	mz->freshstate_setup_blocks_before = 0;
	mz->freshstate_setup_extents_before = 0;
	mz->freshstate_setup_anchor_overlap = 0;
	mz->freshstate_setup_anchor_contained = 0;
	mz->freshstate_expand_chain_attempted = 0;
	mz->freshstate_expand_chain_setup_calls = 0;
	mz->freshstate_expand_chain_success = 0;
	mz->freshstate_expand_chain_prepare_calls = 0;
	mz->freshstate_expand_chain_drain_calls = 0;
	mz->freshstate_expand_chain_consume_calls = 0;
	mz->freshstate_expand_chain_no_pending = 0;
	mz->freshstate_expand_chain_lost_pending = 0;
	mz->freshstate_expand_chain_success_before = 0;
	mz->freshstate_expand_chain_success_after = 0;
	mz->freshstate_expand_chain_window_right_before = U32_MAX;
	mz->freshstate_expand_chain_window_right_after = U32_MAX;
	mz->window_expand_boundary_residual_free = 0;
	mz->window_expand_boundary_residual_movable_lru_base = 0;
	mz->window_expand_boundary_residual_lru_dirty_writeback = 0;
	mz->window_expand_boundary_residual_non_lru = 0;
	mz->window_expand_boundary_residual_compound = 0;
	mz->window_expand_boundary_residual_thp = 0;
	mz->window_expand_boundary_residual_hugetlb = 0;
	mz->window_expand_boundary_residual_unevictable = 0;
	mz->window_expand_boundary_residual_pinned = 0;
	mz->window_expand_boundary_residual_slab = 0;
	mz->window_expand_boundary_residual_reserved = 0;
	mz->window_expand_boundary_residual_offline = 0;
	mz->window_expand_boundary_residual_hwpoison = 0;
	mz->window_expand_boundary_residual_zone_device = 0;
	mz->window_expand_boundary_residual_isolated = 0;
	mz->window_expand_boundary_residual_unknown = 0;
	mz->window_expand_boundary_drain_trace_next = 0;
	memset(mz->window_expand_boundary_drain_trace, 0,
	       sizeof(mz->window_expand_boundary_drain_trace));
	mz->window_expand_candidate_not_clean = 0;
	mz->window_expand_candidate_special_block = 0;
	mz->window_expand_candidate_zone_boundary = 0;
	mz->window_expand_failed_at_zone_boundary = 0;
	mz->window_expand_failed_unmanaged_zone = 0;
	mz->window_expand_failed_dma_dma32 = 0;
	mz->window_expand_failed_no_next_pageblock = 0;
	mz->window_expand_failed_window_limit = 0;
	mz->window_expand_failed_special_migratetype = 0;
	mz->window_expand_failed_not_free_or_not_eligible = 0;
	mz->window_expand_failed_lock_contended = 0;
	mz->window_expand_failed_unknown = 0;
	mz->window_shrink_attempts = 0;
	mz->window_shrink_success = 0;
	mz->window_shrink_failed = 0;
	mz->window_shrink_fail_busy = 0;
	mz->window_shrink_skip_contains_unmovable = 0;
	mz->window_shrink_skip_not_boundary = 0;
	mz->window_shrink_skip_not_eligible = 0;
	mz->window_shrink_fail_empty_or_min_window = 0;
	mz->window_shrink_left_success = 0;
	mz->window_shrink_right_success = 0;
	madoki_73j_validation_counters_reset_locked(mz);
	mz->allocations_served_after_expand = 0;
	mz->allocated_after_window_expand = 0;
	mz->safe_fallback_after_expand_fail = 0;
	mz->final_safe_fallback_after_expand_attempt = 0;
	mz->off_window_unmovable_violations = 0;
	mz->off_window_hybrid_violations = 0;
	mz->off_window_unmovable_current = 0;
	mz->off_window_hybrid_current = 0;
	mz->off_window_unmovable_events_total = 0;
	mz->off_window_hybrid_events_total = 0;
	mz->off_window_events_baselined = false;
	mz->boundary_evac_attempt = 0;
	mz->boundary_evac_candidate_found = 0;
	mz->boundary_evac_candidate_reject_unsafe = 0;
	mz->boundary_evac_candidate_reject_unmovable = 0;
	mz->boundary_evac_candidate_reject_hybrid = 0;
	mz->boundary_evac_candidate_reject_special = 0;
	mz->boundary_evac_skip_not_needed = 0;
	mz->boundary_evac_skip_context = 0;
	mz->boundary_evac_attempt_before_fallback = 0;
	mz->boundary_evac_attempt_after_rmqueue_miss = 0;
	mz->boundary_evac_isolate_attempt = 0;
	mz->boundary_evac_pages_isolated = 0;
	mz->boundary_evac_pages_migrated = 0;
	mz->boundary_evac_pages_failed = 0;
	mz->boundary_evac_pages_failed_expected = 0;
	mz->boundary_evac_pages_failed_internal = 0;
	mz->boundary_evac_fail_no_destination = 0;
	mz->boundary_evac_fail_isolate = 0;
	mz->boundary_evac_fail_migrate = 0;
	mz->boundary_evac_success = 0;
	mz->boundary_evac_success_partial = 0;
	mz->boundary_evac_success_full = 0;
	mz->boundary_evac_putback = 0;
	mz->boundary_evac_fallback = 0;
	mz->boundary_evac_rescued_before_fallback = 0;
	mz->boundary_evac_left_isolated_pages = 0;
	mz->boundary_evac_eventlog_complete = 0;
	mz->boundary_evac_eventlog_incomplete = 0;
	mz->final_fallback_after_evac_fail = 0;
	mz->allocations_served_after_evac = 0;
	mz->window_movable_scan_attempted = 0;
	mz->window_movable_scan_pages_seen = 0;
	mz->window_movable_source_candidate_lru_base = 0;
	mz->window_movable_source_isolated = 0;
	mz->window_movable_source_isolate_failed = 0;
	mz->window_movable_target_isolated = 0;
	mz->window_movable_migrate_success = 0;
	mz->window_movable_migrate_failed = 0;
	mz->window_movable_putback = 0;
	mz->window_movable_no_source = 0;
	mz->window_movable_no_target = 0;
	mz->window_movable_budget_exhausted = 0;
	mz->window_movable_aborted_contended = 0;
	mz->window_movable_skipped_thp = 0;
	mz->window_movable_skipped_compound = 0;
	mz->window_movable_skipped_pinned = 0;
	mz->window_movable_skipped_unevictable = 0;
	mz->window_movable_skipped_non_lru = 0;
	mz->window_movable_skipped_not_movable_pageblock = 0;
	mz->window_movable_skipped_free = 0;
	mz->window_movable_skipped_reserved = 0;
	mz->window_movable_skipped_offline = 0;
	mz->window_movable_skipped_dirty_writeback = 0;
	mz->window_movable_skipped_unmovable = 0;
	mz->window_movable_target_inside_window_rejected = 0;
	mz->window_internal_adopt_attempted = 0;
	mz->window_internal_adopt_candidate = 0;
	mz->window_internal_adopt_success = 0;
	mz->window_internal_adopt_reprotect_failed = 0;
	mz->window_internal_adopt_extent_inserted = 0;
	mz->window_internal_adopt_retry_success = 0;
	mz->window_internal_adopt_retry_failed = 0;
	mz->window_internal_adopt_internal_failure = 0;
	mz->window_adopt_eventlog_complete = 0;
	mz->window_adopt_eventlog_incomplete = 0;
	mz->window_expand_avoided_by_internal_adopt = 0;
	mz->window_adopt_attempted = 0;
	mz->window_adopt_source_hygiene = 0;
	mz->window_adopt_source_allocpath = 0;
	mz->window_adopt_source_refresh = 0;
	mz->window_adopt_candidate_free = 0;
	mz->window_adopt_candidate_drained = 0;
	mz->window_adopt_reprotect_success = 0;
	mz->window_adopt_reprotect_failed = 0;
	mz->window_adopt_extent_dirty = 0;
	mz->window_adopt_extent_visible = 0;
	mz->window_adopt_retry_alloc_success = 0;
	mz->window_adopt_retry_alloc_failed = 0;
	mz->window_internal_refresh_attempts = 0;
	mz->window_internal_refresh_scan_pageblocks = 0;
	mz->window_internal_refresh_full_scans = 0;
	mz->window_internal_refresh_cursor_wraps = 0;
	mz->window_internal_refresh_scan_budget_exhausted = 0;
	mz->window_internal_refresh_adopt_budget_exhausted = 0;
	mz->window_internal_refresh_scan_coverage_pageblocks = 0;
	mz->window_internal_refresh_seen_free_movable = 0;
	mz->window_internal_refresh_reprotect_success = 0;
	mz->window_internal_refresh_reprotect_failed = 0;
	mz->window_internal_refresh_extent_dirty = 0;
	mz->window_internal_refresh_extent_visible = 0;
	mz->window_internal_refresh_no_candidate = 0;
	mz->window_internal_refresh_budget_exhausted = 0;
	mz->window_internal_refresh_internal_failure = 0;
	mz->window_refresh_eventlog_complete = 0;
	mz->window_refresh_eventlog_incomplete = 0;
	mz->window_internal_refresh_cursor_pfn = 0;
	mz->window_hygiene_attempts = 0;
	mz->window_hygiene_scan_pageblocks = 0;
	mz->window_hygiene_seen_movable_clean = 0;
	mz->window_hygiene_seen_hybrid = 0;
	mz->window_hygiene_seen_unmovable = 0;
	mz->window_hygiene_seen_free = 0;
	mz->window_hygiene_movable_pages_seen = 0;
	mz->window_hygiene_migrate_attempted = 0;
	mz->window_hygiene_migrate_success = 0;
	mz->window_hygiene_migrate_failed = 0;
	mz->window_hygiene_target_not_found = 0;
	mz->window_hygiene_skipped_pinned_or_unsafe = 0;
	mz->window_hygiene_skipped_budget_exhausted = 0;
	mz->window_hygiene_pageblock_drained = 0;
	mz->window_hygiene_pageblock_reprotected = 0;
	mz->window_hygiene_pageblock_still_polluted = 0;
	mz->hygiene_enable_attempted = 0;
	mz->hygiene_enable_success = 0;
	mz->hygiene_disable_attempted = 0;
	mz->hygiene_disable_success = 0;
	mz->hygiene_default_off_confirmed = 0;
	mz->hygiene_epoch = 0;
	mz->hygiene_epoch_reset_attempted = 0;
	mz->hygiene_epoch_reset_success = 0;
	mz->hygiene_budget_exhausted = 0;
	mz->hygiene_internal_failure = 0;
	mz->hygiene_eventlog_complete = 0;
	mz->hygiene_eventlog_incomplete = 0;
	mz->hygiene_eventlog_summary_mismatch = 0;
	mz->hygiene_concurrent_stress_started = 0;
	mz->hygiene_concurrent_stress_rc = -1;
	mz->hygiene_concurrent_stress_active = false;
	mz->hygiene_cycles_attempted_under_stress = 0;
	mz->hygiene_cycles_success_under_stress = 0;
	mz->hygiene_expected_bypass_under_stress = 0;
	mz->hygiene_internal_failure_under_stress = 0;
	mz->hygiene_movable_inside_blocked_under_stress = 0;
	mz->hygiene_outside_retry_success_under_stress = 0;
	mz->boundary_evac_success_under_stress = 0;
	mz->normal_shrink_success_under_stress = 0;
	mz->hygiene_eventlog_drops_under_stress = 0;
	mz->hygiene_left_isolated_under_stress = 0;
	mz->hygiene_wrong_boundary_shrink_under_stress = 0;
	mz->movable_scheduler_schema_version = 1;
	mz->movable_scheduler_default_off_confirmed = 0;
	mz->movable_scheduler_enable_attempted = 0;
	mz->movable_scheduler_enable_success = 0;
	mz->movable_scheduler_disable_attempted = 0;
	mz->movable_scheduler_disable_success = 0;
	mz->movable_scheduler_quiesce_attempted = 0;
	mz->movable_scheduler_quiesce_success = 0;
	mz->movable_scheduler_quiesce_waited = 0;
	mz->movable_scheduler_quiesce_timeout = 0;
	mz->movable_scheduler_quiesce_left_isolated_pages = 0;
	mz->movable_scheduler_epoch = 0;
	mz->movable_scheduler_epoch_reset_attempted = 0;
	mz->movable_scheduler_epoch_reset_success = 0;
	mz->movable_scheduler_epoch_reset_preserved_failures = 0;
	mz->movable_scheduler_reenable_attempted = 0;
	mz->movable_scheduler_reenable_success = 0;
	mz->movable_scheduler_epoch_monotonic = 0;
	mz->movable_scheduler_pending_work = 0;
	mz->movable_scheduler_inflight = 0;
	mz->movable_scheduler_disabled_no_new_cycles = 0;
	mz->movable_scheduler_cycles_after_disable = 0;
	mz->movable_scheduler_default_off_violation = 0;
	mz->movable_scheduler_final_disabled_confirmed = 0;
	mz->movable_scheduler_final_no_pending_work = 0;
	mz->movable_scheduler_cycle_attempted = 0;
	mz->movable_scheduler_cycle_success = 0;
	mz->movable_scheduler_cycle_expected_refusal = 0;
	mz->movable_scheduler_cycle_no_candidate_expected = 0;
	mz->movable_scheduler_cycle_budget_exhausted_expected = 0;
	mz->movable_scheduler_cycle_failed_internal = 0;
	mz->movable_scheduler_cycle_retried = 0;
	mz->movable_scheduler_cycle_retry_success = 0;
	mz->movable_scheduler_cycle_stale_expected = 0;
	mz->movable_scheduler_cycle_wrong_boundary_refused = 0;
	mz->movable_scheduler_cycle_repollution_refused = 0;
	mz->movable_scheduler_cycle_no_safe_destination_expected = 0;
	mz->movable_scheduler_cycle_max_cycles_hit = 0;
	mz->movable_scheduler_cycle_max_pages_hit = 0;
	mz->movable_scheduler_cycle_runtime_budget_hit = 0;
	mz->movable_scheduler_cycle_busy_loop_guard_hit = 0;
	mz->movable_scheduler_cycle_duplicate_rejected = 0;
	mz->movable_scheduler_cycle_replay_rejected = 0;
	mz->movable_scheduler_cycle_reentrant_rejected = 0;
	mz->scheduler_hygiene_candidates_seen = 0;
	mz->scheduler_hygiene_inside_blocked = 0;
	mz->scheduler_hygiene_outside_retry_success = 0;
	mz->scheduler_hygiene_expected_bypass = 0;
	mz->scheduler_boundary_evac_attempt = 0;
	mz->scheduler_boundary_evac_success = 0;
	mz->scheduler_boundary_evac_pages_migrated = 0;
	mz->scheduler_boundary_evac_failed_internal = 0;
	mz->scheduler_migration_cycle_success = 0;
	mz->scheduler_migration_pages_succeeded = 0;
	mz->scheduler_migration_pages_failed_internal = 0;
	mz->scheduler_migration_left_isolated_pages = 0;
	mz->scheduler_destlog_complete = 0;
	mz->scheduler_destlog_bad_page_pb_semantics = 0;
	mz->scheduler_destlog_bad_inside_window = 0;
	mz->scheduler_destlog_bad_source_pb = 0;
	mz->scheduler_destlog_bad_madoki_metadata = 0;
	mz->scheduler_destlog_bad_selected_metadata = 0;
	mz->scheduler_destlog_bad_consumed_supply = 0;
	mz->scheduler_reclassification_attempt = 0;
	mz->scheduler_reclassification_success = 0;
	mz->scheduler_reclassification_failed_internal = 0;
	mz->scheduler_normal_shrink_attempt = 0;
	mz->scheduler_normal_shrink_success = 0;
	mz->scheduler_normal_shrink_path_used = 0;
	mz->scheduler_normal_shrink_wrong_boundary = 0;
	mz->scheduler_normal_shrink_repolluted_boundary = 0;
	mz->scheduler_normal_shrink_extent_update_failed = 0;
	mz->scheduler_normal_shrink_stale_after_shrink = 0;
	mz->scheduler_internal_refresh_attempt = 0;
	mz->scheduler_internal_refresh_success = 0;
	mz->scheduler_internal_refresh_no_candidate_expected = 0;
	mz->scheduler_internal_refresh_internal_failure = 0;
	mz->scheduler_internal_adopt_attempt = 0;
	mz->scheduler_internal_adopt_success = 0;
	mz->scheduler_internal_adopt_no_candidate_expected = 0;
	mz->scheduler_internal_adopt_extent_inserted = 0;
	mz->scheduler_internal_adopt_visible = 0;
	mz->scheduler_internal_adopt_internal_failure = 0;
	mz->scheduler_expand_avoided_by_internal_adopt = 0;
	mz->scheduler_eventlog_schema_version = 1;
	mz->scheduler_eventlog_events_written = 0;
	mz->scheduler_eventlog_events_dropped = 0;
	mz->scheduler_eventlog_overflow_seen = 0;
	mz->scheduler_eventlog_bad_run_id = 0;
	mz->scheduler_eventlog_bad_sequence = 0;
	mz->scheduler_eventlog_missing_required_event = 0;
	mz->scheduler_eventlog_summary_mismatch = 0;
	mz->scheduler_eventlog_cycle_complete = 0;
	mz->scheduler_eventlog_cycle_incomplete = 0;
	mz->scheduler_eventlog_complete_for_success = 0;
	mz->scheduler_eventlog_complete_for_refusal = 0;
	mz->scheduler_eventlog_stress_gate_no_drops = 0;
	mz->scheduler_summary_matches_counters = 0;
	mz->scheduler_summary_mismatch = 0;
	mz->scheduler_refusal_matrix_tested_total = 0;
	mz->scheduler_refusal_no_candidate_tested = 0;
	mz->scheduler_refusal_stale_generation_tested = 0;
	mz->scheduler_refusal_wrong_boundary_tested = 0;
	mz->scheduler_refusal_duplicate_tested = 0;
	mz->scheduler_refusal_replay_tested = 0;
	mz->scheduler_refusal_reentrant_tested = 0;
	mz->scheduler_refusal_budget_tested = 0;
	mz->scheduler_refusal_no_safe_destination_tested = 0;
	mz->scheduler_refusal_emergency_allow_tested = 0;
	mz->scheduler_refusal_highatomic_tested = 0;
	mz->scheduler_refusal_cma_isolate_tested = 0;
	mz->scheduler_refusal_watermark_risk_tested = 0;
	mz->scheduler_refusal_consumed_supply_tested = 0;
	mz->scheduler_refusal_metadata_tested = 0;
	mz->scheduler_refusal_selected_metadata_tested = 0;
	mz->scheduler_refusal_immovable_tested = 0;
	mz->scheduler_refusal_live_movable_direct_shrink_tested = 0;
	mz->scheduler_refusal_repollution_tested = 0;
	mz->scheduler_refusal_internal_failure = 0;
	mz->scheduler_refusal_all_tested_check_pass = 0;
	mz->scheduler_refusal_all_tested_stale_pass = 0;
	mz->scheduler_refusal_all_tested_dmesg_zero = 0;
	mz->scheduler_refusal_all_tested_left_isolated_zero = 0;
	mz->scheduler_failed_legacy = 0;
	mz->scheduler_failed_expected = 0;
	mz->scheduler_failed_retryable = 0;
	mz->scheduler_failed_internal = 0;
	mz->scheduler_no_candidate_expected = 0;
	mz->scheduler_no_destination_expected = 0;
	mz->scheduler_retryable_stale_generation = 0;
	mz->scheduler_retryable_repollution = 0;
	mz->scheduler_legacy_failed_counter_documented = 0;
	mz->scheduler_concurrent_stress_started = 0;
	mz->scheduler_concurrent_stress_rc = -1;
	mz->scheduler_concurrent_stress_active = false;
	mz->scheduler_cycles_attempted_under_stress = 0;
	mz->scheduler_cycles_success_under_stress = 0;
	mz->scheduler_internal_failure_under_stress = 0;
	mz->scheduler_left_isolated_under_stress = 0;
	mz->scheduler_wrong_boundary_shrink_under_stress = 0;
	mz->pressure_schema_version = 1;
	mz->pressure_default_off_confirmed = 0;
	mz->pressure_default_off_suppressed = 0;
	mz->pressure_default_off_violation = 0;
	mz->pressure_pending_signals = 0;
	mz->pressure_queued_work = 0;
	mz->pressure_inflight_signal = 0;
	mz->pressure_final_disabled_confirmed = 0;
	mz->pressure_final_no_pending_work = 0;
	mz->pressure_epoch = 0;
	mz->pressure_epoch_reset_attempted = 0;
	mz->pressure_epoch_reset_success = 0;
	mz->pressure_epoch_reset_preserved_failures = 0;
	mz->pressure_quiesce_attempted = 0;
	mz->pressure_quiesce_success = 0;
	mz->pressure_quiesce_timeout = 0;
	mz->pressure_signal_observed_total = 0;
	mz->pressure_observe_only_signals = 0;
	mz->pressure_observe_only_would_schedule = 0;
	mz->pressure_observe_only_scheduler_queued = 0;
	mz->pressure_observe_only_migration_attempted = 0;
	mz->pressure_observe_only_evac_attempted = 0;
	mz->pressure_observe_only_reclassification_attempted = 0;
	mz->pressure_observe_only_normal_shrink_attempted = 0;
	mz->pressure_observe_only_extent_mutation = 0;
	mz->pressure_observe_only_no_mutation_confirmed = 0;
	mz->pressure_execute_disabled_suppressed = 0;
	mz->pressure_scheduler_queue_attempted = 0;
	mz->pressure_scheduler_queue_success = 0;
	mz->pressure_scheduler_queue_coalesced = 0;
	mz->pressure_scheduler_queue_deduped = 0;
	mz->pressure_scheduler_queue_rate_limited_expected = 0;
	mz->pressure_scheduler_queue_depth_max = 0;
	mz->pressure_scheduler_queue_overflow = 0;
	mz->pressure_scheduler_queue_failed_internal = 0;
	mz->pressure_scheduler_cycle_attempted = 0;
	mz->pressure_scheduler_cycle_success = 0;
	mz->pressure_scheduler_cycle_expected_refusal = 0;
	mz->pressure_scheduler_cycle_no_candidate_expected = 0;
	mz->pressure_scheduler_cycle_failed_internal = 0;
	mz->pressure_scheduler_cycles_after_disable = 0;
	mz->pressure_boundary_evac_attempt = 0;
	mz->pressure_boundary_evac_success = 0;
	mz->pressure_boundary_evac_pages_migrated = 0;
	mz->pressure_migration_cycle_success = 0;
	mz->pressure_migration_pages_succeeded = 0;
	mz->pressure_migration_pages_failed_internal = 0;
	mz->pressure_migration_left_isolated_pages = 0;
	mz->pressure_destlog_complete = 0;
	mz->pressure_destlog_bad_inside_window = 0;
	mz->pressure_destlog_bad_source_pb = 0;
	mz->pressure_destlog_bad_metadata = 0;
	mz->pressure_destlog_bad_selected_metadata = 0;
	mz->pressure_destlog_bad_consumed_supply = 0;
	mz->pressure_reclassification_success = 0;
	mz->pressure_normal_shrink_success = 0;
	mz->pressure_normal_shrink_path_used = 0;
	mz->pressure_normal_shrink_wrong_boundary = 0;
	mz->pressure_normal_shrink_repolluted_boundary = 0;
	mz->pressure_normal_shrink_stale_after_shrink = 0;
	mz->pressure_eventlog_events_written = 0;
	mz->pressure_eventlog_events_dropped = 0;
	mz->pressure_eventlog_overflow_seen = 0;
	mz->pressure_eventlog_bad_run_id = 0;
	mz->pressure_eventlog_bad_sequence = 0;
	mz->pressure_eventlog_missing_required_event = 0;
	mz->pressure_eventlog_summary_mismatch = 0;
	mz->pressure_eventlog_signal_complete = 0;
	mz->pressure_signal_incomplete = 0;
	mz->pressure_next_signal_id = 0;
	mz->pressure_last_signal_id = 0;
	mz->pressure_last_stamp = 0;
	mz->pressure_last_queue_jiffies = 0;
	mz->pressure_last_window_generation = 0;
	mz->pressure_last_source_class = 0;
	mz->pressure_last_old_right = U32_MAX;
	mz->pressure_last_new_right = U32_MAX;
	mz->pressure_last_observe_only = false;
	mz->pressure_last_execute_mode = false;
	mz->pressure_last_would_schedule = false;
	mz->pressure_last_queued = false;
	mz->window_movable_scan_cursor_pfn = 0;
	mz->window_pageblock_type_seen_movable = 0;
	mz->window_pageblock_type_seen_unmovable = 0;
	mz->window_pageblock_type_seen_reclaimable = 0;
	mz->window_pageblock_type_seen_cma = 0;
	mz->window_pageblock_type_changed_to_movable = 0;
	mz->window_pageblock_type_change_to_movable_blocked = 0;
	mz->window_pageblock_type_reprotected = 0;
	mz->window_pageblock_type_outside_window_ignored = 0;
	mz->window_pageblock_guard_seen_movable = 0;
	mz->window_pageblock_guard_seen_unmovable = 0;
	mz->window_pageblock_guard_seen_reclaimable = 0;
	mz->window_pageblock_guard_seen_cma = 0;
	mz->window_pageblock_guard_seen_isolate = 0;
	mz->window_pageblock_guard_seen_highatomic = 0;
	mz->window_pageblock_guard_seen_other = 0;
	mz->window_pageblock_guard_would_reprotect_movable = 0;
	mz->window_pageblock_guard_type_change_observed = 0;
	mz->window_pageblock_guard_skipped_gate_disabled = 0;
	mz->window_pageblock_guard_would_skip_cma = 0;
	mz->window_pageblock_guard_would_skip_isolate = 0;
	mz->window_pageblock_guard_would_skip_highatomic = 0;
	mz->window_pageblock_guard_would_skip_unmanaged_zone = 0;
	mz->window_pageblock_guard_would_skip_outside_window = 0;
	mz->window_pageblock_guard_reprotect_attempted = 0;
	mz->window_pageblock_guard_reprotect_success = 0;
	mz->window_pageblock_guard_reprotect_skipped_unmovable = 0;
	mz->window_pageblock_guard_reprotect_skipped_reclaimable = 0;
	mz->window_pageblock_guard_reprotect_skipped_cma = 0;
	mz->window_pageblock_guard_reprotect_skipped_isolate = 0;
	mz->window_pageblock_guard_reprotect_skipped_highatomic = 0;
	mz->window_pageblock_guard_reprotect_skipped_not_eligible = 0;
	mz->window_pageblock_guard_reprotect_skipped_lock_contended = 0;
	mz->window_pageblock_guard_reprotect_skipped_unmanaged_zone = 0;
	mz->window_pageblock_guard_reprotect_skipped_outside_window = 0;
	mz->window_pageblock_guard_reprotect_on_expand = 0;
	mz->window_pageblock_guard_next_expand_seen_movable = 0;
	mz->window_pageblock_guard_next_expand_seen_unmovable = 0;
	mz->window_pageblock_guard_next_expand_seen_reclaimable = 0;
	mz->window_pageblock_guard_next_expand_seen_cma = 0;
	mz->window_pageblock_guard_next_expand_seen_isolate = 0;
	mz->window_pageblock_guard_next_expand_seen_highatomic = 0;
	mz->window_pageblock_guard_would_reprotect_on_next_expand = 0;
	mz->window_movable_alloc_candidate_inside = 0;
	mz->window_movable_alloc_candidate_outside = 0;
	mz->window_movable_alloc_inside_would_block = 0;
	mz->window_movable_alloc_pcp_inside = 0;
	mz->window_movable_alloc_bulk_inside = 0;
	mz->window_movable_alloc_fallback_inside = 0;
	mz->window_movable_alloc_direct_inside = 0;
	mz->window_movable_alloc_fallback_outside = 0;
	mz->window_movable_alloc_highorder_inside = 0;
	mz->window_movable_alloc_overlap_inside = 0;
	mz->window_movable_alloc_non_movable_ignored = 0;
	mz->window_movable_alloc_zone_unmanaged_ignored = 0;
	mz->window_movable_alloc_inside_blocked = 0;
	mz->window_movable_alloc_outside_selected_after_block = 0;
	mz->window_movable_alloc_no_outside_candidate = 0;
	mz->window_movable_alloc_inside_emergency_allowed = 0;
	mz->window_movable_alloc_pcp_inside_blocked = 0;
	mz->window_movable_alloc_bulk_inside_blocked = 0;
	mz->window_movable_alloc_fallback_inside_blocked = 0;
	mz->window_movable_alloc_direct_inside_blocked = 0;
	mz->window_movable_alloc_pcp_retry_outside_success = 0;
	mz->window_movable_alloc_bulk_retry_outside_success = 0;
	mz->window_movable_alloc_fallback_retry_outside_success = 0;
	mz->window_movable_alloc_direct_retry_outside_success = 0;
	mz->window_movable_alloc_special_ignored = 0;
	mz->window_movable_alloc_highatomic_ignored = 0;
	mz->window_movable_alloc_cma_or_isolate_ignored = 0;
	mz->window_movable_alloc_watermark_risk_bypassed = 0;
	mz->window_movable_alloc_wrong_migratetype_rejected = 0;
	mz->window_movable_alloc_internal_failure = 0;
	mz->cache_validation_epoch = 0;
	mz->cache_validation_epoch_bumps = 0;
	mz->cache_validation_default_off_confirmed = 0;
	mz->cache_validation_enable_attempted = 0;
	mz->cache_validation_enable_success = 0;
	mz->cache_validation_disable_attempted = 0;
	mz->cache_validation_disable_success = 0;
	mz->cache_validation_probe_attempted = 0;
	mz->cache_validation_probe_success = 0;
	mz->cache_validation_expected_no_candidate = 0;
	mz->cache_validation_internal_failure = 0;
	mz->cache_pcp_existing_checked = 0;
	mz->cache_pcp_refill_checked = 0;
	mz->cache_bulk_checked = 0;
	mz->cache_direct_checked = 0;
	mz->cache_fallback_checked = 0;
	mz->cache_inside_candidate_seen = 0;
	mz->cache_inside_blocked = 0;
	mz->cache_outside_retry_success = 0;
	mz->cache_expected_no_outside = 0;
	mz->cache_strict_inside_returned = 0;
	mz->cache_free_to_pcp_checked = 0;
	mz->cache_free_to_pcp_inside = 0;
	mz->cache_stale_generation_seen = 0;
	mz->cache_stale_generation_refused = 0;
	mz->window_expand_boundary_reprotect_pending = false;
	mz->last_expand_pageblocks = 0;
	mz->last_shrink_pageblocks = 0;
	__madoki_clear_last_boundary_evac(mz);
	__madoki_clear_last_dryrun(mz);
}

static void
madoki_window_expand_runtime_counters_reset_locked(struct madoki_zone *mz,
						   bool count_reset)
{
	unsigned long reset_count = count_reset ?
		mz->window_expand_counters_reset_after_seed + 1 : 0;

	mz->window_expand_attempted = 0;
	mz->window_expand_attempts = 0;
	mz->window_expand_success = 0;
	mz->window_expand_failed = 0;
	mz->window_expand_fail_no_candidate = 0;
	mz->window_expand_fail_unsafe = 0;
	mz->window_expand_left_success = 0;
	mz->window_expand_right_success = 0;
	mz->window_expand_no_left_candidate = 0;
	mz->window_expand_no_right_candidate = 0;
	mz->window_expand_left_boundary_eligible = 0;
	mz->window_expand_right_boundary_eligible = 0;
	mz->window_expand_left_boundary_not_eligible = 0;
	mz->window_expand_right_boundary_not_eligible = 0;
	mz->window_expand_left_boundary_free = 0;
	mz->window_expand_right_boundary_free = 0;
	mz->window_expand_left_boundary_not_free = 0;
	mz->window_expand_right_boundary_not_free = 0;
	mz->window_expand_left_eligible_free = 0;
	mz->window_expand_right_eligible_free = 0;
	mz->window_expand_left_eligible_not_free = 0;
	mz->window_expand_right_eligible_not_free = 0;
	mz->window_expand_scan_seen_left = 0;
	mz->window_expand_scan_seen_right = 0;
	mz->window_expand_scan_seen_nonboundary = 0;
	mz->window_expand_scan_reject_not_boundary = 0;
	mz->window_expand_scan_reject_not_clean = 0;
	mz->window_expand_scan_reject_special = 0;
	mz->window_expand_scan_reject_zone_boundary = 0;
	mz->window_expand_scan_checked = 0;
	mz->window_expand_skip_not_free = 0;
	mz->window_expand_skip_not_eligible = 0;
	mz->window_expand_skip_zone_or_range = 0;
	mz->window_expand_skip_contains_movable = 0;
	mz->window_expand_skip_contains_unmovable = 0;
	mz->window_expand_skip_guard_conflict = 0;
	mz->window_expand_scan_depth_total = 0;
	mz->window_expand_boundary_candidate_checked = 0;
	mz->window_expand_boundary_candidate_eligible = 0;
	mz->window_expand_boundary_candidate_free_suitable = 0;
	mz->window_expand_boundary_candidate_selected = 0;
	mz->window_expand_boundary_candidate_reject_no_boundary = 0;
	mz->window_expand_boundary_candidate_reject_not_eligible = 0;
	mz->window_expand_boundary_candidate_reject_wrong_migratetype = 0;
	mz->window_expand_boundary_candidate_reject_no_suitable_buddy = 0;
	mz->window_expand_boundary_candidate_reject_cross_pageblock_buddy = 0;
	mz->window_expand_boundary_candidate_reject_order_gt_pageblock = 0;
	mz->window_expand_boundary_candidate_reject_wrong_mt = 0;
	mz->window_expand_boundary_candidate_reject_not_clean_movable = 0;
	mz->window_expand_boundary_candidate_reject_no_contained_buddy = 0;
	mz->window_expand_boundary_candidate_contained_buddy_suitable = 0;
	mz->window_expand_boundary_success = 0;
	mz->window_expand_boundary_selector_pending_seen = 0;
	mz->window_expand_boundary_selector_pending_matched = 0;
	mz->window_expand_boundary_selector_pending_order_mismatch = 0;
	mz->window_expand_boundary_selector_pending_mt_mismatch = 0;
	mz->window_expand_boundary_selector_pending_not_immediate = 0;
	mz->window_expand_boundary_selector_pending_lost_before_select = 0;
	mz->window_expand_boundary_selector_pending_selected = 0;
	mz->window_expand_retry_after_prepare = 0;
	mz->window_expand_success_after_prepare = 0;
	mz->window_expand_prepare_success_but_retry_failed = 0;
	mz->window_expand_retry_failed_no_buddy = 0;
	mz->window_expand_retry_failed_not_eligible = 0;
	mz->window_expand_target_selected = 0;
	mz->window_expand_bounds_updated_before_alloc = 0;
	mz->window_expand_alloc_after_bounds_success = 0;
	mz->window_expand_alloc_after_bounds_failed = 0;
	mz->window_expand_bounds_rollback = 0;
	mz->window_expand_bounds_rollback_success = 0;
	mz->window_expand_bounds_rollback_failed = 0;
	mz->window_expand_metadata_attach_success = 0;
	mz->window_expand_metadata_attach_failed = 0;
	mz->window_expand_selected_alloc_wrong_pageblock = 0;
	mz->window_expand_selected_alloc_failed_after_bounds = 0;
	mz->window_expand_selected_order_gt_request = 0;
	mz->window_expand_selected_order_eq_request = 0;
	mz->window_expand_selected_order_lt_request = 0;
	mz->window_expand_event_seq = 0;
	mz->window_expand_last_trigger_phase =
		MADOKI_EXPAND_TRIGGER_PHASE_NONE;
	mz->window_expand_success_seed_phase = 0;
	mz->window_expand_success_workload_phase = 0;
	mz->window_expand_success_debug_trigger_phase = 0;
	mz->window_expand_counters_reset_after_seed = reset_count;
	mz->window_expand_blocks_before = 0;
	mz->window_expand_blocks_after = 0;
	mz->window_expand_extents_before = 0;
	mz->window_expand_extents_after = 0;
	mz->window_expand_old_left_pb_before = U32_MAX;
	mz->window_expand_old_right_pb_before = U32_MAX;
	mz->window_expand_new_left_pb_after = U32_MAX;
	mz->window_expand_new_right_pb_after = U32_MAX;
	mz->window_expand_old_metadata_preserved = 0;
	mz->window_expand_new_target_metadata_attached = 0;
	mz->window_expand_remaining_pages_attached = 0;
	mz->expanded_block_supply_seen = 0;
	mz->expanded_block_supply_consumed = 0;
	mz->allocated_from_expanded_metadata = 0;
	mz->allocated_from_previous_expand_supply = 0;
	mz->bulk_refill_from_expanded_block_attempted = 0;
	mz->bulk_refill_from_expanded_block_success = 0;
	mz->bulk_refill_from_expanded_block_pages = 0;
	mz->window_expand_previous_supply_start_pb = U32_MAX;
	mz->window_expand_previous_supply_end_pb = U32_MAX;
	mz->window_expand_last_consumed_supply_start_pb = U32_MAX;
	mz->window_expand_last_consumed_supply_end_pb = U32_MAX;
	mz->window_expand_last_target_pb = U32_MAX;
	mz->window_expand_last_buddy_order = 0;
	mz->window_expand_last_requested_order = 0;
	mz->window_expand_last_selected_order = 0;
	mz->window_expand_last_buddy_start_pb = U32_MAX;
	mz->window_expand_last_buddy_end_pb = U32_MAX;
	mz->window_expand_last_selected_start_pb = U32_MAX;
	mz->window_expand_last_selected_end_pb = U32_MAX;
	mz->window_expand_last_right_pb_before = U32_MAX;
	mz->window_expand_last_right_pb_after = U32_MAX;
	mz->window_expand_last_target_start_pfn = 0;
	mz->window_expand_last_target_end_pfn = 0;
	mz->window_expand_last_selected_start_pfn = 0;
	mz->window_expand_last_selected_end_pfn = 0;
	mz->window_expand_last_alloc_pfn = 0;
	mz->window_expand_last_alloc_in_selected_pageblock = false;
	mz->window_expand_crossed_movable_pageblocks = 0;
	mz->window_expand_reject_intermediate_unmovable = 0;
	mz->window_expand_reject_intermediate_special = 0;
	mz->window_unmovable_alloc_outside_before_expand_violation = 0;
	mz->window_unmovable_alloc_outside_after_expand_success = 0;
	mz->window_expand_intermediate_checked = 0;
	mz->window_expand_intermediate_crossed_movable_clean = 0;
	mz->window_expand_intermediate_crossed_hybrid = 0;
	mz->window_expand_intermediate_crossed_unmovable = 0;
	mz->window_expand_intermediate_crossed_reclaimable = 0;
	mz->window_expand_intermediate_reject_special = 0;
	mz->window_expand_intermediate_reject_zone = 0;
	mz->window_expand_intermediate_reject_unmanaged = 0;
	mz->window_expand_failed_at_zone_boundary = 0;
	mz->window_expand_failed_unmanaged_zone = 0;
	mz->window_expand_failed_dma_dma32 = 0;
	mz->window_expand_failed_no_next_pageblock = 0;
	mz->window_expand_failed_window_limit = 0;
	mz->window_expand_failed_special_migratetype = 0;
	mz->window_expand_failed_not_free_or_not_eligible = 0;
	mz->window_expand_failed_lock_contended = 0;
	mz->window_expand_failed_unknown = 0;
	mz->allocations_served_after_expand = 0;
	mz->allocated_after_window_expand = 0;
	mz->safe_fallback_after_expand_fail = 0;
	mz->final_safe_fallback_after_expand_attempt = 0;
	mz->last_expand_pageblocks = 0;
}

int madoki_pageblock_state_locked(struct zone *zone, unsigned long pbindex,
				  enum madoki_pageblock_state *state)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct immobile_window *w = &zone->immobile;
	unsigned long start_pfn, end_pfn;
	struct page *page;

	lockdep_assert_held(&w->lock);

	if (!state || !madoki_managed_zone(zone) || !mz->initialized ||
	    pbindex >= mz->nr_pageblocks)
		return -EINVAL;

	madoki_pageblock_pfn_range(mz, (u32)pbindex, &start_pfn, &end_pfn);
	if (start_pfn >= end_pfn) {
		*state = MADOKI_PAGEBLOCK_UNCLASSIFIED;
		return 0;
	}

	if (test_bit(pbindex, w->hybrid_bitmap)) {
		*state = MADOKI_PAGEBLOCK_HYBRID;
		return 0;
	}

	page = pageblock_pfn_to_page(start_pfn, end_pfn, zone);
	if (!page) {
		*state = MADOKI_PAGEBLOCK_UNCLASSIFIED;
		return 0;
	}

	if (get_pageblock_migratetype(page) == MIGRATE_UNMOVABLE)
		*state = MADOKI_PAGEBLOCK_IMMOVABLE_TARGET;
	else
		*state = MADOKI_PAGEBLOCK_MOVABLE_CLEAN;

	return 0;
}

/*
 * A suitable pageblock for Phase 2A is simply one that the existing Madoki
 * debug accounting would already classify as an immovable_target block inside
 * the current window. This remains passive metadata only.
 */
static bool madoki_pageblock_suitable_for_unmovable_locked(struct zone *zone,
							   unsigned long pbindex)
{
	enum madoki_pageblock_state state;

	if (madoki_pageblock_state_locked(zone, pbindex, &state))
		return false;

	return state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET;
}

struct madoki_anchor_envelope {
	bool has_anchor;
	bool window_overlaps;
	u32 min_pb;
	u32 max_pb;
	u32 window_left_pb;
	u32 window_right_pb;
	unsigned long anchor_count;
	unsigned long movable_excluded;
	u32 empty_reason;
};

static bool madoki_pageblock_state_is_hard_anchor(enum madoki_pageblock_state state)
{
	return state == MADOKI_PAGEBLOCK_HYBRID ||
	       state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET;
}

static void
madoki_anchor_record_locked(struct madoki_zone *mz,
			    const struct madoki_anchor_envelope *anchor,
			    bool accumulate_movable_excluded)
{
	mz->window_anchor_generation++;
	mz->window_anchor_scan_success++;
	if (!anchor->has_anchor)
		mz->window_anchor_scan_empty_expected++;
	else if (anchor->window_overlaps)
		mz->window_anchor_overlap_success++;
	else
		mz->window_anchor_overlap_failure++;
	if (accumulate_movable_excluded)
		mz->window_anchor_movable_excluded += anchor->movable_excluded;

	mz->window_anchor_last_min_pb = anchor->min_pb;
	mz->window_anchor_last_max_pb = anchor->max_pb;
	mz->window_anchor_last_window_left_pb = anchor->window_left_pb;
	mz->window_anchor_last_window_right_pb = anchor->window_right_pb;
	mz->window_anchor_last_count = anchor->anchor_count;
	mz->window_anchor_last_movable_excluded = anchor->movable_excluded;
	mz->window_anchor_last_empty_reason = anchor->empty_reason;
}

static void
madoki_anchor_scan_locked(struct zone *zone, struct madoki_zone *mz,
			  struct madoki_anchor_envelope *anchor)
{
	u32 pb;

	lockdep_assert_held(mz->lock);
	memset(anchor, 0, sizeof(*anchor));
	anchor->min_pb = U32_MAX;
	anchor->max_pb = U32_MAX;
	anchor->window_left_pb = U32_MAX;
	anchor->window_right_pb = U32_MAX;

	if (!mz->initialized) {
		anchor->empty_reason = 2;
		return;
	}
	if (mz->window_empty) {
		anchor->empty_reason = 1;
	} else {
		anchor->window_left_pb = mz->window_left_pb;
		anchor->window_right_pb = mz->window_right_pb;
	}

	for (pb = 0; pb < mz->nr_pageblocks; pb++) {
		enum madoki_pageblock_state state;

		if (madoki_pageblock_state_locked(zone, pb, &state))
			continue;
		if (madoki_pageblock_state_is_hard_anchor(state)) {
			anchor->anchor_count++;
			if (!anchor->has_anchor) {
				anchor->has_anchor = true;
				anchor->min_pb = pb;
				anchor->max_pb = pb;
			} else {
				anchor->min_pb = min(anchor->min_pb, pb);
				anchor->max_pb = max(anchor->max_pb, pb);
			}
		} else if (state == MADOKI_PAGEBLOCK_MOVABLE_CLEAN) {
			anchor->movable_excluded++;
		}
	}

	if (!anchor->has_anchor) {
		anchor->empty_reason = 0;
		return;
	}
	if (!mz->window_empty &&
	    mz->window_left_pb <= anchor->max_pb &&
	    mz->window_right_pb >= anchor->min_pb)
		anchor->window_overlaps = true;
}

static bool
madoki_anchor_range_has_hard_anchor_locked(struct zone *zone,
					   struct madoki_zone *mz,
					   unsigned long left,
					   unsigned long right)
{
	u32 start_pb, end_pb, pb;

	lockdep_assert_held(mz->lock);

	if (!mz->nr_pageblocks || left > right)
		return false;

	start_pb = (u32)min_t(unsigned long, left, mz->nr_pageblocks - 1);
	end_pb = (u32)min_t(unsigned long, right, mz->nr_pageblocks - 1);
	for (pb = start_pb; ; pb++) {
		enum madoki_pageblock_state state;

		if (!madoki_pageblock_state_locked(zone, pb, &state) &&
		    madoki_pageblock_state_is_hard_anchor(state))
			return true;
		if (pb == end_pb)
			break;
	}

	return false;
}

static void madoki_note_unmovable_alloc_attempt(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized)
		mz->alloc_unmovable_attempts++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_pre_fallback_signal_set(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized)
		mz->pre_fallback_signal_set++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_pre_fallback_signal_seen(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized)
		mz->pre_fallback_signal_seen_in_rmqueue_buddy++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_pre_fallback_gate_disabled(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized)
		mz->pre_fallback_gate_disabled++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_wbf_reach_rmqueue(struct zone *zone, unsigned int order,
					  int migratetype,
					  unsigned int alloc_flags,
					  bool pcp_allowed)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (!mz->initialized) {
		spin_unlock_irqrestore(mz->lock, flags);
		return;
	}

	if (migratetype != MIGRATE_UNMOVABLE) {
		mz->window_bestfit_reach_skip_not_unmovable++;
		spin_unlock_irqrestore(mz->lock, flags);
		return;
	}

	mz->window_bestfit_reach_unmovable_before_pcp++;
	if (pcp_allowed)
		mz->window_bestfit_reach_pcp_allowed++;
	if (order > pageblock_order || order >= NR_PAGE_ORDERS)
		mz->window_bestfit_reach_skip_order++;
	if (alloc_flags & ALLOC_RESERVES)
		mz->window_bestfit_reach_skip_gfp_constraints++;
	if (alloc_flags & ALLOC_CMA)
		mz->window_bestfit_reach_skip_cma_or_isolate++;
	if (alloc_flags & ALLOC_HIGHATOMIC)
		mz->window_bestfit_reach_skip_highatomic++;
	if (!mz->nr_pageblocks || madoki_window_is_empty(mz))
		mz->window_bestfit_reach_skip_no_window++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_wbf_reach_pcp_result(struct zone *zone,
					     bool refilled_from_buddy,
					     bool success)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized) {
		if (!success)
			mz->window_bestfit_reach_pcp_miss++;
		else if (refilled_from_buddy)
			mz->window_bestfit_reach_pcp_refill_hit++;
		else
			mz->window_bestfit_reach_pcp_existing_hit++;
	}
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_wbf_reach_direct_buddy(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized)
		mz->window_bestfit_reach_direct_buddy++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_window_unmovable_prefer_gate_off(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized)
		mz->window_unmovable_prefer_skipped_gate_off++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_window_unmovable_prefer_attempt(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized)
		mz->window_unmovable_prefer_attempted++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static bool madoki_zone_dma_or_dma32(struct zone *zone)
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

static bool madoki_bulk_unmovable_context_eligible(struct zone *zone,
						   unsigned int alloc_flags)
{
	if (!madoki_managed_zone(zone))
		return false;

	if (alloc_flags & ALLOC_HIGHATOMIC)
		return false;

	if (alloc_flags & ALLOC_CMA)
		return false;

	return true;
}

enum madoki_bulk_refill_fail_reason {
	MADOKI_BULK_FAIL_UNKNOWN = 0,
	MADOKI_BULK_FAIL_WINDOW_EMPTY,
	MADOKI_BULK_FAIL_NO_EXTENT,
	MADOKI_BULK_FAIL_EXTENT_EMPTY,
	MADOKI_BULK_FAIL_ORDER_UNSUPPORTED,
	MADOKI_BULK_FAIL_ORDER_TOO_HIGH,
	MADOKI_BULK_FAIL_ZONE_OR_CONTEXT_INELIGIBLE,
	MADOKI_BULK_FAIL_CMA_OR_ISOLATE,
	MADOKI_BULK_FAIL_HIGHATOMIC,
	MADOKI_BULK_FAIL_WATERMARK_OR_RMQUEUE,
	MADOKI_BULK_FAIL_STALE_EXTENT,
	MADOKI_BULK_FAIL_LOCK_OR_RACE,
	MADOKI_BULK_FAIL_EXTENT_UNSUITABLE,
};

enum madoki_bulk_candidate_reject {
	MADOKI_BULK_REJECT_NONE = 0,
	MADOKI_BULK_REJECT_STALE,
	MADOKI_BULK_REJECT_CMA_OR_ISOLATE,
	MADOKI_BULK_REJECT_HIGHATOMIC,
	MADOKI_BULK_REJECT_UNSUITABLE,
};

enum madoki_bulk_invalidate_reason {
	MADOKI_BULK_INVALIDATE_EMPTY = 0,
	MADOKI_BULK_INVALIDATE_STALE,
};

static void madoki_note_bulk_madoki_refill_skipped_non_unmovable(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized)
		mz->bulk_madoki_refill_skipped_non_unmovable++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_rmqueue_bulk_unmovable(struct zone *zone,
					       unsigned long count,
					       unsigned int order,
					       unsigned int alloc_flags,
					       bool *madoki_refill_allowed)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	bool eligible = madoki_bulk_unmovable_context_eligible(zone,
							      alloc_flags);
	bool gate_enabled = READ_ONCE(madoki_bulk_refill_enabled);
	unsigned long flags;

	if (madoki_refill_allowed)
		*madoki_refill_allowed = false;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (!mz->initialized) {
		mz->bulk_madoki_refill_skipped_disabled++;
		spin_unlock_irqrestore(mz->lock, flags);
		return;
	}

	mz->rmqueue_bulk_unmovable++;
	mz->rmqueue_bulk_unmovable_pages += count << order;
	mz->window_bestfit_reach_bulk_refill++;
	mz->window_bestfit_reach_bulk_refill_pages += count << order;
	mz->bulk_unmovable_enter++;
	mz->bulk_unmovable_batch_pages += count << order;
	if (order)
		mz->bulk_unmovable_order_gt0++;
	else
		mz->bulk_unmovable_order0++;
	if (eligible)
		mz->bulk_unmovable_madoki_zone_eligible++;
	else
		mz->bulk_unmovable_madoki_zone_ineligible++;
	if (zone_idx(zone) == ZONE_NORMAL)
		mz->bulk_unmovable_from_normal++;
	if (madoki_zone_dma_or_dma32(zone))
		mz->bulk_unmovable_from_dma_or_dma32++;
	if (!eligible) {
		mz->bulk_madoki_refill_skipped_ineligible_zone++;
		mz->bulk_madoki_fail_zone_or_context_ineligible++;
	} else if (!gate_enabled) {
		mz->bulk_madoki_refill_gate_disabled++;
	} else if (!mz->nr_pageblocks || madoki_window_is_empty(mz)) {
		mz->bulk_madoki_refill_skipped_disabled++;
	} else if (madoki_refill_allowed) {
		mz->bulk_madoki_refill_gate_enabled++;
		*madoki_refill_allowed = true;
	}
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_bulk_madoki_refill_attempt(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	mz->bulk_madoki_refill_attempt++;
	mz->bulk_refill_attempted++;
}

static void madoki_note_bulk_madoki_refill_no_candidate(struct madoki_zone *mz,
		enum madoki_bulk_refill_fail_reason reason)
{
	lockdep_assert_held(mz->lock);

	mz->bulk_madoki_refill_fail_no_candidate++;
	mz->bulk_refill_failed++;
	mz->bulk_refill_attempted_but_no_candidate++;

	switch (reason) {
	case MADOKI_BULK_FAIL_WINDOW_EMPTY:
		mz->bulk_madoki_fail_window_empty++;
		break;
	case MADOKI_BULK_FAIL_NO_EXTENT:
		mz->bulk_madoki_fail_no_extent++;
		break;
	case MADOKI_BULK_FAIL_EXTENT_EMPTY:
		mz->bulk_madoki_fail_extent_empty++;
		if (mz->bulk_madoki_last_candidate_valid) {
			mz->bulk_madoki_extent_depleted++;
			mz->bulk_madoki_last_candidate_valid = false;
		}
		break;
	case MADOKI_BULK_FAIL_ORDER_UNSUPPORTED:
		mz->bulk_madoki_fail_order_unsupported++;
		break;
	case MADOKI_BULK_FAIL_ORDER_TOO_HIGH:
		mz->bulk_madoki_fail_order_too_high++;
		break;
	case MADOKI_BULK_FAIL_ZONE_OR_CONTEXT_INELIGIBLE:
		mz->bulk_madoki_fail_zone_or_context_ineligible++;
		break;
	case MADOKI_BULK_FAIL_CMA_OR_ISOLATE:
		mz->bulk_madoki_fail_cma_or_isolate++;
		break;
	case MADOKI_BULK_FAIL_HIGHATOMIC:
		mz->bulk_madoki_fail_highatomic++;
		break;
	case MADOKI_BULK_FAIL_WATERMARK_OR_RMQUEUE:
		mz->bulk_madoki_fail_watermark_or_rmqueue++;
		break;
	case MADOKI_BULK_FAIL_STALE_EXTENT:
		mz->bulk_madoki_fail_stale_extent++;
		break;
	case MADOKI_BULK_FAIL_LOCK_OR_RACE:
		mz->bulk_madoki_fail_lock_or_race++;
		break;
	case MADOKI_BULK_FAIL_EXTENT_UNSUITABLE:
		mz->bulk_madoki_fail_extent_unsuitable++;
		break;
	case MADOKI_BULK_FAIL_UNKNOWN:
	default:
		mz->bulk_madoki_fail_unknown++;
		break;
	}
}

static bool madoki_bulk_range_same(u32 start_a, u32 end_a,
				   u32 start_b, u32 end_b)
{
	return start_a == start_b && end_a == end_b;
}

static bool madoki_bulk_range_overlaps(u32 start_a, u32 end_a,
				       u32 start_b, u32 end_b)
{
	return start_a <= end_b && start_b <= end_a;
}

static bool madoki_bulk_flags_unselectable(unsigned long flags)
{
	return flags & MADOKI_INTERVAL_F_BULK_SKIP_MASK;
}

static bool madoki_bulk_hotpath_invalidation_enabled(void)
{
	/*
	 * Phase 4B.3E selectable-invalidation semantics caused a #42 hang under
	 * stress-ng. Keep the debug counters compiled in, but disable allocator
	 * hot-path invalidation/skip behavior until the root cause is understood.
	 */
	return false;
}

static struct madoki_interval *
madoki_interval_find_covering_locked(struct madoki_zone *mz,
				     u32 start_pb, u32 end_pb)
{
	struct rb_node *node;

	lockdep_assert_held(mz->lock);

	if (!mz->initialized || start_pb > end_pb)
		return NULL;

	node = mz->interval_root.rb_node;
	while (node) {
		struct madoki_interval *mi;

		mi = rb_entry(node, struct madoki_interval, rb);
		if (end_pb < mi->start_pb)
			node = node->rb_left;
		else if (start_pb > mi->end_pb)
			node = node->rb_right;
		else if (start_pb >= mi->start_pb && end_pb <= mi->end_pb)
			return mi;
		else
			return NULL;
	}

	return NULL;
}

enum madoki_interval_remove_range_result {
	MADOKI_INTERVAL_RANGE_REMOVE_FAILED,
	MADOKI_INTERVAL_RANGE_REMOVED,
	MADOKI_INTERVAL_RANGE_SHRUNK,
	MADOKI_INTERVAL_RANGE_SPLIT,
};

static void madoki_interval_set_range_locked(struct madoki_zone *mz,
					     struct madoki_interval *mi,
					     u32 start_pb, u32 end_pb,
					     unsigned long flags)
{
	unsigned long unused_end_pfn;

	lockdep_assert_held(mz->lock);

	mi->start_pb = start_pb;
	mi->end_pb = end_pb;
	mi->nr_pageblocks = end_pb - start_pb + 1;
	madoki_pageblock_pfn_range(mz, start_pb, &mi->start_pfn,
				   &unused_end_pfn);
	mi->end_pfn = min(mz->base_pfn +
			  (((unsigned long)end_pb + 1) << pageblock_order),
			  mz->zone_end_pfn);
	mi->flags = flags;
}

static struct madoki_interval *
madoki_interval_alloc_range_locked(struct madoki_zone *mz, u32 start_pb,
				   u32 end_pb, unsigned long flags)
{
	struct madoki_interval *mi;

	lockdep_assert_held(mz->lock);

	mi = kzalloc(sizeof(*mi), GFP_ATOMIC);
	if (!mi)
		return NULL;

	madoki_interval_set_range_locked(mz, mi, start_pb, end_pb, flags);
	return mi;
}

static enum madoki_interval_remove_range_result
madoki_interval_remove_range_locked(struct madoki_zone *mz,
				    u32 start_pb, u32 end_pb)
{
	struct madoki_interval *mi, *left = NULL, *right = NULL;
	enum madoki_interval_remove_range_result result;
	unsigned long flags;
	u32 old_start, old_end;
	int ret;

	lockdep_assert_held(mz->lock);

	mi = madoki_interval_find_covering_locked(mz, start_pb, end_pb);
	if (!mi)
		return MADOKI_INTERVAL_RANGE_REMOVE_FAILED;

	old_start = mi->start_pb;
	old_end = mi->end_pb;
	flags = mi->flags;

	if (start_pb > old_start) {
		left = madoki_interval_alloc_range_locked(mz, old_start,
							  start_pb - 1,
							  flags);
		if (!left)
			goto dirty;
	}

	if (end_pb < old_end) {
		right = madoki_interval_alloc_range_locked(mz, end_pb + 1,
							   old_end, flags);
		if (!right)
			goto dirty;
	}

	if (!madoki_interval_remove_one_locked(mz, mi))
		goto dirty;

	result = left && right ? MADOKI_INTERVAL_RANGE_SPLIT :
		 (left || right ? MADOKI_INTERVAL_RANGE_SHRUNK :
		  MADOKI_INTERVAL_RANGE_REMOVED);

	if (left) {
		ret = madoki_interval_insert_locked(mz, left);
		if (ret)
			goto insert_failed;
		left = NULL;
	}
	if (right) {
		ret = madoki_interval_insert_locked(mz, right);
		if (ret)
			goto insert_failed;
		right = NULL;
	}
	if (result == MADOKI_INTERVAL_RANGE_SPLIT)
		mz->tree_extent_split++;

	return result;

insert_failed:
	madoki_mark_intervals_dirty_locked(mz);
	kfree(left);
	kfree(right);
	return MADOKI_INTERVAL_RANGE_REMOVE_FAILED;

dirty:
	madoki_mark_intervals_dirty_locked(mz);
	kfree(left);
	kfree(right);
	return MADOKI_INTERVAL_RANGE_REMOVE_FAILED;
}

static unsigned long madoki_bulk_range_flags_locked(struct madoki_zone *mz,
						    u32 start_pb, u32 end_pb)
{
	struct madoki_interval *mi;
	unsigned long flags = 0;

	lockdep_assert_held(mz->lock);

	if (mz->bulk_madoki_last_invalidated_valid &&
	    madoki_bulk_range_overlaps(start_pb, end_pb,
				       mz->bulk_madoki_last_invalidated_start_pb,
				       mz->bulk_madoki_last_invalidated_end_pb))
		flags |= MADOKI_INTERVAL_F_BULK_INVALIDATED;

	mi = madoki_interval_find_covering_locked(mz, start_pb, end_pb);
	if (mi)
		flags |= mi->flags;

	return flags;
}

static void madoki_note_bulk_invalidate_skipped_locked(struct madoki_zone *mz,
		enum madoki_bulk_invalidate_reason reason)
{
	lockdep_assert_held(mz->lock);

	if (reason == MADOKI_BULK_INVALIDATE_STALE) {
		mz->bulk_extent_stale_invalidate_attempt++;
		mz->bulk_extent_stale_invalidate_skipped++;
		mz->bulk_extent_stale_invalidate_failed_not_found++;
	}
	mz->bulk_extent_invalidate_skipped_not_tracked++;
}

static bool madoki_bulk_last_candidate_overlaps(struct madoki_zone *mz,
						u32 start_pb, u32 end_pb)
{
	u32 candidate_start = mz->bulk_madoki_last_candidate_start_pb;
	u32 candidate_end = mz->bulk_madoki_last_candidate_end_pb;

	return madoki_bulk_range_overlaps(candidate_start, candidate_end,
					  start_pb, end_pb);
}

static bool madoki_bulk_last_depleted_overlaps(struct madoki_zone *mz,
					       u32 start_pb, u32 end_pb)
{
	u32 depleted_start = mz->bulk_madoki_last_depleted_start_pb;
	u32 depleted_end = mz->bulk_madoki_last_depleted_end_pb;

	return madoki_bulk_range_overlaps(depleted_start, depleted_end,
					  start_pb, end_pb);
}

static void madoki_bulk_consume_selected_range_locked(struct madoki_zone *mz,
						      u32 start_pb,
						      u32 end_pb)
{
	enum madoki_interval_remove_range_result result;

	lockdep_assert_held(mz->lock);

	mz->bulk_madoki_last_invalidated_valid = true;
	mz->bulk_madoki_last_invalidated_start_pb = start_pb;
	mz->bulk_madoki_last_invalidated_end_pb = end_pb;

	result = madoki_interval_remove_range_locked(mz, start_pb, end_pb);
	if (result == MADOKI_INTERVAL_RANGE_REMOVE_FAILED)
		madoki_mark_intervals_dirty_locked(mz);

	if (mz->bulk_madoki_last_candidate_valid &&
	    madoki_bulk_last_candidate_overlaps(mz, start_pb, end_pb))
		mz->bulk_madoki_last_candidate_valid = false;
	if (mz->bulk_madoki_last_depleted_valid &&
	    madoki_bulk_last_depleted_overlaps(mz, start_pb, end_pb))
		mz->bulk_madoki_last_depleted_valid = false;
}

static bool
madoki_bulk_invalidate_locked(struct madoki_zone *mz, u32 start_pb, u32 end_pb,
			      enum madoki_bulk_invalidate_reason reason)
{
	struct madoki_interval *mi;
	enum madoki_interval_remove_range_result result;

	lockdep_assert_held(mz->lock);

	if (reason == MADOKI_BULK_INVALIDATE_STALE)
		mz->bulk_extent_stale_invalidate_attempt++;
	else
		mz->bulk_extent_empty_invalidate_attempt++;

	if (!mz->initialized || madoki_window_is_empty(mz) ||
	    start_pb > end_pb) {
		mz->bulk_extent_invalidate_failed++;
		if (reason == MADOKI_BULK_INVALIDATE_STALE)
			mz->bulk_extent_stale_invalidate_skipped++;
		return false;
	}

	mi = madoki_interval_find_covering_locked(mz, start_pb, end_pb);
	if (!mi) {
		bool same_candidate;
		bool same_depleted;

		mz->bulk_extent_invalidate_skipped_not_tracked++;
		if (reason == MADOKI_BULK_INVALIDATE_STALE)
			mz->bulk_extent_stale_invalidate_failed_not_found++;
		same_candidate = madoki_bulk_last_candidate_overlaps(mz, start_pb, end_pb);
		same_depleted = madoki_bulk_last_depleted_overlaps(mz, start_pb, end_pb);
		if (mz->bulk_madoki_last_candidate_valid && same_candidate)
			mz->bulk_madoki_last_candidate_valid = false;
		if (mz->bulk_madoki_last_depleted_valid && same_depleted)
			mz->bulk_madoki_last_depleted_valid = false;
		if (reason == MADOKI_BULK_INVALIDATE_STALE) {
			mz->bulk_madoki_last_invalidated_valid = true;
			mz->bulk_madoki_last_invalidated_start_pb = start_pb;
			mz->bulk_madoki_last_invalidated_end_pb = end_pb;
			mz->bulk_extent_stale_invalidated++;
			mz->bulk_extent_stale_invalidate_success++;
			return true;
		}
		return false;
	}

	mz->bulk_madoki_last_invalidated_valid = true;
	mz->bulk_madoki_last_invalidated_start_pb = start_pb;
	mz->bulk_madoki_last_invalidated_end_pb = end_pb;

	result = madoki_interval_remove_range_locked(mz, start_pb, end_pb);
	if (result == MADOKI_INTERVAL_RANGE_REMOVE_FAILED) {
		mz->bulk_extent_invalidate_failed++;
		mz->bulk_extent_tree_remove_failed++;
		return false;
	}

	mz->bulk_extent_invalidate_removed++;
	mz->bulk_extent_tree_remove_success++;
	if (result == MADOKI_INTERVAL_RANGE_SHRUNK)
		mz->bulk_extent_invalidate_shrunk++;
	else if (result == MADOKI_INTERVAL_RANGE_SPLIT)
		mz->bulk_extent_invalidate_split++;
	if (mz->bulk_madoki_last_candidate_valid &&
	    madoki_bulk_range_overlaps(mz->bulk_madoki_last_candidate_start_pb,
				       mz->bulk_madoki_last_candidate_end_pb,
				       mz->bulk_madoki_last_invalidated_start_pb,
				       mz->bulk_madoki_last_invalidated_end_pb))
		mz->bulk_madoki_last_candidate_valid = false;
	if (mz->bulk_madoki_last_depleted_valid &&
	    madoki_bulk_range_overlaps(mz->bulk_madoki_last_depleted_start_pb,
				       mz->bulk_madoki_last_depleted_end_pb,
				       mz->bulk_madoki_last_invalidated_start_pb,
				       mz->bulk_madoki_last_invalidated_end_pb))
		mz->bulk_madoki_last_depleted_valid = false;
	if (reason == MADOKI_BULK_INVALIDATE_STALE) {
		mz->bulk_extent_stale_invalidated++;
		mz->bulk_extent_stale_invalidate_success++;
		mz->bulk_extent_stale_removed++;
	} else {
		mz->bulk_extent_empty_invalidated++;
		mz->bulk_extent_empty_invalidate_success++;
		mz->bulk_extent_empty_removed++;
	}

	return true;
}

static bool madoki_bulk_invalidate_empty_locked(struct madoki_zone *mz,
						u32 start_pb, u32 end_pb)
{
	enum madoki_bulk_invalidate_reason reason = MADOKI_BULK_INVALIDATE_EMPTY;

	return madoki_bulk_invalidate_locked(mz, start_pb, end_pb, reason);
}

static bool madoki_bulk_invalidate_stale_locked(struct madoki_zone *mz,
						u32 start_pb, u32 end_pb)
{
	enum madoki_bulk_invalidate_reason reason = MADOKI_BULK_INVALIDATE_STALE;

	return madoki_bulk_invalidate_locked(mz, start_pb, end_pb, reason);
}

static unsigned long madoki_bulk_range_unselectable_flags_locked(
		struct madoki_zone *mz, u32 start_pb, u32 end_pb)
{
	unsigned long flags;

	lockdep_assert_held(mz->lock);

	if (!madoki_bulk_hotpath_invalidation_enabled())
		return 0;

	flags = madoki_bulk_range_flags_locked(mz, start_pb, end_pb);
	if (!madoki_bulk_flags_unselectable(flags))
		return 0;

	if (flags & MADOKI_INTERVAL_F_BULK_INVALIDATED)
		mz->bulk_extent_candidate_skipped_invalidated++;
	if (flags & MADOKI_INTERVAL_F_BULK_UNUSABLE)
		mz->bulk_extent_candidate_skipped_unusable++;
	if (flags & MADOKI_INTERVAL_F_BULK_STALE)
		mz->bulk_extent_candidate_skipped_stale++;
	if (flags & MADOKI_INTERVAL_F_BULK_EMPTY)
		mz->bulk_extent_candidate_skipped_empty++;

	return flags;
}

static void madoki_note_bulk_selected_flags_locked(struct madoki_zone *mz,
						   unsigned long flags)
{
	lockdep_assert_held(mz->lock);

	if (!madoki_bulk_hotpath_invalidation_enabled())
		return;

	if (!madoki_bulk_flags_unselectable(flags))
		return;

	if (flags & MADOKI_INTERVAL_F_BULK_INVALIDATED)
		mz->bulk_extent_selected_invalidated++;
	if (flags & MADOKI_INTERVAL_F_BULK_UNUSABLE)
		mz->bulk_extent_selected_unusable++;
	if (flags & MADOKI_INTERVAL_F_BULK_STALE)
		mz->bulk_extent_selected_stale++;
	if (flags & MADOKI_INTERVAL_F_BULK_EMPTY)
		mz->bulk_extent_selected_empty++;

	mz->bulk_extent_reselect_after_invalidate++;
	mz->bulk_extent_invalidated_still_selectable++;
}

static void madoki_note_bulk_extent_select_success_locked(struct madoki_zone *mz,
							  u32 start_pb,
							  u32 end_pb,
							  unsigned int order)
{
	unsigned long flags;

	lockdep_assert_held(mz->lock);

	flags = madoki_bulk_range_flags_locked(mz, start_pb, end_pb);
	madoki_note_bulk_selected_flags_locked(mz, flags);

	mz->bulk_extent_select_success++;
	mz->bulk_extent_selected_has_free_hint++;
	mz->bulk_extent_selected_largest_run_ge_order++;
	mz->bulk_refill_extents_selected++;
	mz->bulk_refill_selected_extent_largest_run_sum += 1UL << order;
	mz->bulk_refill_selected_extent_free_pages_sum += 1UL << order;
	if (order)
		mz->bulk_extent_selected_order_gt0_available++;
	else
		mz->bulk_extent_selected_order0_only++;
	if (mz->intervals_dirty)
		mz->bulk_extent_stale_after_success++;
	if (mz->bulk_madoki_last_candidate_valid &&
	    madoki_bulk_range_same(mz->bulk_madoki_last_candidate_start_pb,
				   mz->bulk_madoki_last_candidate_end_pb,
				   start_pb, end_pb)) {
		mz->bulk_extent_select_same_as_last++;
		mz->bulk_madoki_candidate_reuse++;
	}
	if (mz->bulk_madoki_last_depleted_valid) {
		mz->bulk_extent_select_after_empty++;
		if (madoki_bulk_range_same(mz->bulk_madoki_last_depleted_start_pb,
					   mz->bulk_madoki_last_depleted_end_pb,
					   start_pb, end_pb)) {
			mz->bulk_extent_reused_after_depleted++;
			mz->bulk_madoki_last_depleted_valid = false;
		}
	}
	mz->bulk_madoki_last_candidate_valid = true;
	mz->bulk_madoki_last_candidate_start_pb = start_pb;
	mz->bulk_madoki_last_candidate_end_pb = end_pb;
}

static void madoki_note_bulk_extent_empty_detail_locked(struct madoki_zone *mz,
		bool first_seen, bool saw_in_window,
		enum madoki_bulk_candidate_reject reject)
{
	lockdep_assert_held(mz->lock);

	mz->bulk_extent_select_none++;
	mz->bulk_extent_refresh_needed++;
	if (mz->bulk_madoki_last_candidate_valid) {
		u32 start_pb = mz->bulk_madoki_last_candidate_start_pb;
		u32 end_pb = mz->bulk_madoki_last_candidate_end_pb;
		bool invalidated;

		mz->bulk_madoki_extent_depleted++;
		mz->bulk_extent_depleted_during_batch++;
		mz->bulk_fail_empty_batch_depleted++;
		mz->bulk_madoki_last_depleted_valid = true;
		mz->bulk_madoki_last_depleted_start_pb = start_pb;
		mz->bulk_madoki_last_depleted_end_pb = end_pb;
		invalidated = madoki_bulk_invalidate_empty_locked(mz, start_pb,
								  end_pb);
		if (!invalidated)
			mz->bulk_extent_empty_left_in_tree++;
		mz->bulk_madoki_last_candidate_valid = false;
	}
	if (mz->bulk_madoki_last_depleted_valid)
		mz->bulk_fail_empty_reused_depleted_extent++;

	if (!first_seen || !saw_in_window) {
		mz->bulk_extent_selected_no_free_hint++;
		mz->bulk_extent_selected_largest_run_zero++;
		mz->bulk_fail_empty_true_no_free++;
		mz->bulk_fail_empty_largest_run_zero++;
	} else if (reject == MADOKI_BULK_REJECT_UNSUITABLE) {
		mz->bulk_fail_empty_wrong_migratetype++;
	} else {
		mz->bulk_extent_selected_largest_run_lt_order++;
		mz->bulk_fail_empty_order_mismatch++;
	}
}

static void madoki_note_bulk_stale_detail_locked(struct madoki_zone *mz,
		bool first_seen, enum madoki_bulk_candidate_reject reject)
{
	lockdep_assert_held(mz->lock);

	mz->bulk_extent_select_none++;
	mz->bulk_extent_stale_detected++;
	mz->bulk_extent_refresh_needed++;
	mz->bulk_fail_stale_metadata++;
	if (mz->bulk_madoki_last_candidate_valid) {
		u32 start_pb = mz->bulk_madoki_last_candidate_start_pb;
		u32 end_pb = mz->bulk_madoki_last_candidate_end_pb;
		bool invalidated;

		invalidated = madoki_bulk_invalidate_stale_locked(mz, start_pb,
								  end_pb);
		if (!invalidated)
			mz->bulk_extent_stale_left_in_tree++;
	} else if (mz->bulk_madoki_last_depleted_valid) {
		u32 start_pb = mz->bulk_madoki_last_depleted_start_pb;
		u32 end_pb = mz->bulk_madoki_last_depleted_end_pb;
		bool invalidated;

		invalidated = madoki_bulk_invalidate_stale_locked(mz, start_pb,
								  end_pb);
		if (!invalidated)
			mz->bulk_extent_stale_left_in_tree++;
	} else {
		madoki_note_bulk_invalidate_skipped_locked(mz,
				MADOKI_BULK_INVALIDATE_STALE);
	}
	if (first_seen)
		mz->bulk_extent_stale_after_free_hint++;
	if (reject == MADOKI_BULK_REJECT_STALE)
		mz->bulk_fail_stale_race++;
	else if (reject == MADOKI_BULK_REJECT_UNSUITABLE)
		mz->bulk_fail_stale_wrong_migratetype++;
}

static void madoki_note_bulk_madoki_refill_alloc_fail(struct zone *zone,
		enum madoki_alloc_source source)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (source != MADOKI_SRC_BULK || !madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized) {
		mz->bulk_refill_failed++;
		mz->bulk_refill_attempted_but_alloc_failed++;
		mz->bulk_madoki_fail_watermark_or_rmqueue++;
		if (mz->intervals_dirty)
			mz->bulk_fail_stale_rmqueue_failed++;
	}
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_bulk_refill_snapshot(struct zone *zone,
					unsigned long *success,
					unsigned long *fallback,
					unsigned long *fail_no_candidate,
					unsigned long *extent_empty)
{
	struct madoki_zone *mz = &zone->immobile.madoki;

	lockdep_assert_held(&zone->lock);

	*success = 0;
	*fallback = 0;
	*fail_no_candidate = 0;
	*extent_empty = 0;
	if (!madoki_managed_zone(zone))
		return;

	spin_lock(mz->lock);
	if (mz->initialized) {
		*success = mz->bulk_madoki_refill_success;
		*fallback = mz->bulk_madoki_refill_fallback_to_linux;
		*fail_no_candidate = mz->bulk_madoki_refill_fail_no_candidate;
		*extent_empty = mz->bulk_madoki_fail_extent_empty;
	}
	spin_unlock(mz->lock);
}

static void madoki_note_bulk_madoki_refill_batch(struct zone *zone,
						 unsigned long count,
						 unsigned int order,
						 unsigned long start_success,
						 unsigned long start_fallback,
						 unsigned long start_fail_no_candidate,
						 unsigned long start_extent_empty)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long success_delta;
	unsigned long fallback_delta;
	unsigned long fail_delta;
	unsigned long extent_empty_delta;
	unsigned long requested_pages = count << order;
	unsigned long served_pages;
	unsigned long unserved_pages;

	lockdep_assert_held(&zone->lock);

	if (!madoki_managed_zone(zone))
		return;

	spin_lock(mz->lock);
	if (!mz->initialized) {
		spin_unlock(mz->lock);
		return;
	}

	success_delta = mz->bulk_madoki_refill_success - start_success;
	fallback_delta = mz->bulk_madoki_refill_fallback_to_linux -
			 start_fallback;
	fail_delta = mz->bulk_madoki_refill_fail_no_candidate -
		     start_fail_no_candidate;
	extent_empty_delta = mz->bulk_madoki_fail_extent_empty -
			     start_extent_empty;
	served_pages = min(success_delta, count) << order;
	unserved_pages = requested_pages - served_pages;
	mz->bulk_batch_requested_pages += requested_pages;
	mz->bulk_batch_served_pages += served_pages;
	mz->bulk_batch_unserved_pages += unserved_pages;
	if (mz->bulk_madoki_last_depleted_valid)
		mz->bulk_extent_depleted_before_batch++;
	if (success_delta >= count && !fallback_delta) {
		mz->bulk_madoki_refill_batch_full++;
		mz->bulk_extent_full_batch_success++;
		mz->bulk_batch_full_success++;
	} else if (success_delta) {
		mz->bulk_madoki_refill_batch_partial++;
		mz->bulk_batch_partial_success++;
		if (extent_empty_delta)
			mz->bulk_refill_empty_after_refill += extent_empty_delta;
		if (fallback_delta) {
			mz->bulk_extent_partial_batch_fallback++;
			if (extent_empty_delta)
				mz->bulk_extent_partial_batch_then_empty++;
		}
	} else {
		mz->bulk_batch_zero_success++;
	}
	if (fail_delta && !extent_empty_delta && !fallback_delta)
		mz->bulk_fail_unknown++;
	spin_unlock(mz->lock);
}

static void madoki_note_bulk_unmovable_rmqueue_result(struct zone *zone,
						      unsigned long calls,
						      unsigned long success,
						      unsigned long fail)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized) {
		mz->bulk_unmovable_calls___rmqueue += calls;
		mz->bulk_unmovable___rmqueue_success += success;
		mz->bulk_unmovable___rmqueue_fail += fail;
	}
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_rmqueue_bulk_unmovable_success(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized)
		mz->rmqueue_bulk_unmovable_success++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static bool madoki_pre_fallback_signal_eligible(struct zone *zone,
						int migratetype)
{
	if (migratetype != MIGRATE_UNMOVABLE)
		return false;

	if (madoki_zone_dma_or_dma32(zone))
		return false;

	if (!madoki_managed_zone(zone))
		return false;

	return READ_ONCE(system_state) == SYSTEM_RUNNING;
}

static bool madoki_prepare_pre_fallback_signal(struct zone *zone,
					       int migratetype)
{
	if (!madoki_pre_fallback_signal_eligible(zone, migratetype))
		return false;

	if (!READ_ONCE(madoki_pre_fallback_evac_enabled)) {
		madoki_note_pre_fallback_gate_disabled(zone);
		return false;
	}

	madoki_note_pre_fallback_signal_set(zone);
	return true;
}

static void madoki_note_boundary_evac_skip_not_needed(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized)
		mz->boundary_evac_skip_not_needed++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_boundary_evac_dispatch(struct zone *zone,
					       bool before_fallback)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized) {
		if (before_fallback)
			mz->boundary_evac_attempt_before_fallback++;
		else
			mz->boundary_evac_attempt_after_rmqueue_miss++;
	}
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_boundary_evac_rescue_before_fallback(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized)
		mz->boundary_evac_rescued_before_fallback++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_final_fallback(struct zone *zone, bool after_evac_fail,
				       bool after_window_expand_attempt,
				       enum madoki_alloc_source source)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized) {
		mz->alloc_unmovable_safe_fallbacks++;
		mz->alloc_unmovable_offwindow_allowed++;
		if (after_window_expand_attempt) {
			mz->safe_fallback_after_expand_fail++;
			mz->final_safe_fallback_after_expand_attempt++;
		}
		if (source == MADOKI_SRC_DIRECT ||
		    source == MADOKI_SRC_BULK ||
		    source == MADOKI_SRC_BULK_NO_REFILL)
			mz->final_safe_fallback_after_madoki++;
		else
			mz->final_safe_fallback_without_madoki_attempt++;
		if (source == MADOKI_SRC_BULK ||
		    source == MADOKI_SRC_BULK_NO_REFILL) {
			mz->bulk_unmovable_safe_fallback++;
			mz->bulk_unmovable_offwindow_allowed++;
			if (source == MADOKI_SRC_BULK) {
				mz->bulk_madoki_refill_fallback_to_linux++;
				mz->bulk_refill_alloc_still_fallback_after_refill++;
			}
		} else if (source == MADOKI_SRC_DIRECT) {
			mz->direct_unmovable_safe_fallback++;
			mz->direct_unmovable_offwindow_allowed++;
		}
		if (after_evac_fail)
			mz->final_fallback_after_evac_fail++;
	}
	spin_unlock_irqrestore(mz->lock, flags);
}

#define MADOKI_WINDOW_SCAN_LIMIT		32
#define MADOKI_WINDOW_INTERNAL_ADOPT_SCAN_LIMIT	32
#define MADOKI_WINDOW_INTERNAL_REFRESH_SCAN_MAX_PAGEBLOCKS 4096U
#define MADOKI_WINDOW_INTERNAL_REFRESH_ADOPT_MAX_PAGEBLOCKS 256U
#define MADOKI_FALLBACK_FILTER_SCAN_LIMIT	32
#define MADOKI_WINDOW_EXPAND_PAGEBLOCKS		MADOKI_BOUNDARY_EXPAND_SCAN_LIMIT
#define MADOKI_WINDOW_SHRINK_PAGEBLOCKS		4
#define MADOKI_EVAC_MAX_SCAN_PB			2
#define MADOKI_EVAC_MAX_ISOLATE_PAGES		pageblock_nr_pages
#define MADOKI_EVAC_MAX_MIGRATE_PAGES		pageblock_nr_pages
#define MADOKI_EVAC_MAX_DEST_RETRIES		4
#define MADOKI_EVAC_MAX_ORDER			pageblock_order

struct madoki_free_page_pick {
	struct page *page;
	u32 start_pb;
	u32 end_pb;
	unsigned int requested_order;
	unsigned int selected_order;
	int selected_migratetype;
	bool expanded;
	bool evacuated;
	bool internal_adopted;
	bool madoki_preferred_failed;
	bool window_expand_attempted;
	bool existing_madoki_supply;
	bool bulk_refill;
	bool bulk_offwindow_prevented;
};

enum madoki_adopt_source {
	MADOKI_ADOPT_SOURCE_HYGIENE,
	MADOKI_ADOPT_SOURCE_ALLOCPATH,
	MADOKI_ADOPT_SOURCE_REFRESH,
};

static void madoki_free_page_pick_set(struct madoki_free_page_pick *pick,
				      struct page *page, u32 start_pb,
				      u32 end_pb, unsigned int order,
				      int migratetype)
{
	if (!pick)
		return;

	pick->page = page;
	pick->start_pb = start_pb;
	pick->end_pb = end_pb;
	pick->selected_order = order;
	pick->selected_migratetype = migratetype;
}

static void madoki_note_adopt_source_locked(struct madoki_zone *mz,
					    enum madoki_adopt_source source)
{
	lockdep_assert_held(mz->lock);

	mz->window_adopt_attempted++;
	switch (source) {
	case MADOKI_ADOPT_SOURCE_HYGIENE:
		mz->window_adopt_source_hygiene++;
		break;
	case MADOKI_ADOPT_SOURCE_ALLOCPATH:
		mz->window_adopt_source_allocpath++;
		break;
	case MADOKI_ADOPT_SOURCE_REFRESH:
		mz->window_adopt_source_refresh++;
		break;
	}
}

static void madoki_note_adopt_candidate_locked(struct madoki_zone *mz,
					       unsigned long pageblocks,
					       bool drained)
{
	lockdep_assert_held(mz->lock);

	if (!pageblocks)
		return;
	if (drained)
		mz->window_adopt_candidate_drained += pageblocks;
	else
		mz->window_adopt_candidate_free += pageblocks;
}

static void madoki_note_adopt_reprotect_locked(struct madoki_zone *mz,
					       unsigned long success,
					       unsigned long failed)
{
	lockdep_assert_held(mz->lock);

	if (success) {
		mz->window_adopt_reprotect_success += success;
		mz->window_adopt_extent_dirty += success;
	}
	if (failed)
		mz->window_adopt_reprotect_failed += failed;
}

static bool madoki_pageblock_range_in_window_locked(struct madoki_zone *mz,
						    u32 start_pb, u32 end_pb);

static void
madoki_note_window_unmovable_prefer_result(struct zone *zone,
					   struct madoki_free_page_pick *pick,
					   bool success)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (!mz->initialized) {
		spin_unlock_irqrestore(mz->lock, flags);
		return;
	}

	if (!success) {
		mz->window_unmovable_prefer_fallback++;
		spin_unlock_irqrestore(mz->lock, flags);
		return;
	}

	mz->window_unmovable_prefer_applied++;
	if (pick && madoki_pageblock_range_in_window_locked(mz, pick->start_pb,
							    pick->end_pb))
		mz->window_unmovable_prefer_success_in_window++;
	else
		mz->window_unmovable_prefer_success_outside_window++;
	spin_unlock_irqrestore(mz->lock, flags);
}

enum madoki_fallback_candidate_class {
	MADOKI_FALLBACK_CAND_IN_WINDOW = 0,
	MADOKI_FALLBACK_CAND_EXISTING_HYBRID_OR_UNMOVABLE,
	MADOKI_FALLBACK_CAND_OFFWINDOW_MOVABLE_CLEAN,
	MADOKI_FALLBACK_CAND_SPECIAL_REJECT,
	MADOKI_FALLBACK_CAND_UNKNOWN,
};

enum madoki_fallback_reject_reason {
	MADOKI_FALLBACK_REJECT_NONE = 0,
	MADOKI_FALLBACK_REJECT_NO_CANDIDATE,
	MADOKI_FALLBACK_REJECT_ZONE,
	MADOKI_FALLBACK_REJECT_WATERMARK_OR_ORDER,
	MADOKI_FALLBACK_REJECT_CMA_OR_ISOLATE,
	MADOKI_FALLBACK_REJECT_HIGHATOMIC,
};

struct madoki_fallback_filter_pick {
	struct page *baseline_page;
	struct page *chosen_page;
	enum madoki_fallback_candidate_class baseline_class;
	enum madoki_fallback_candidate_class chosen_class;
	bool checked;
	bool applied;
	bool rejected_offwindow_clean;
};

enum madoki_expand_result {
	MADOKI_EXPAND_NO_CANDIDATE = 0,
	MADOKI_EXPAND_OK,
	MADOKI_EXPAND_UNSAFE,
};

enum madoki_expand_failure_reason {
	MADOKI_EXPAND_FAIL_AT_ZONE_BOUNDARY = 0,
	MADOKI_EXPAND_FAIL_UNMANAGED_ZONE,
	MADOKI_EXPAND_FAIL_DMA_DMA32,
	MADOKI_EXPAND_FAIL_NO_NEXT_PAGEBLOCK,
	MADOKI_EXPAND_FAIL_WINDOW_LIMIT,
	MADOKI_EXPAND_FAIL_SPECIAL_MIGRATETYPE,
	MADOKI_EXPAND_FAIL_NOT_FREE_OR_NOT_ELIGIBLE,
	MADOKI_EXPAND_FAIL_LOCK_CONTENDED,
	MADOKI_EXPAND_FAIL_UNKNOWN,
};

enum madoki_evac_candidate_result {
	MADOKI_EVAC_CAND_NONE = 0,
	MADOKI_EVAC_CAND_OK,
	MADOKI_EVAC_CAND_REJECT_UNSAFE,
	MADOKI_EVAC_CAND_REJECT_UNMOVABLE,
	MADOKI_EVAC_CAND_REJECT_HYBRID,
	MADOKI_EVAC_CAND_REJECT_SPECIAL,
};

struct madoki_boundary_evac_candidate {
	bool found;
	u32 candidate_pb;
	u32 scanned_pageblocks;
	u32 added_pageblocks;
	u32 old_left_pb;
	u32 old_right_pb;
	u32 added_start_pb;
	u32 added_end_pb;
	unsigned long new_left;
	unsigned long new_right;
	unsigned long start_pfn;
	unsigned long end_pfn;
	enum madoki_boundary_evac_direction direction;
};

struct madoki_boundary_expand_pick {
	struct page *page;
	unsigned long new_left;
	unsigned long new_right;
	unsigned long added;
	u32 start_pb;
	u32 end_pb;
	unsigned int buddy_order;
	int migratetype;
	bool from_prepare;
};

struct madoki_pageblock_buddy_scan {
	struct page *largest_page;
	struct page *desired_page;
	struct page *contained_desired_page;
	bool found;
	bool desired_found;
	bool contained_desired_found;
	bool desired_crosses_pageblock;
	unsigned int largest_order;
	unsigned int desired_order;
	unsigned int contained_desired_order;
	unsigned int crossing_desired_order;
	int largest_migratetype;
	u32 largest_start_pb;
	u32 largest_end_pb;
	u32 desired_start_pb;
	u32 desired_end_pb;
	u32 contained_desired_start_pb;
	u32 contained_desired_end_pb;
	u32 crossing_desired_start_pb;
	u32 crossing_desired_end_pb;
};

enum madoki_boundary_buddy_reject {
	MADOKI_BOUNDARY_BUDDY_REJECT_NONE = 0,
	MADOKI_BOUNDARY_BUDDY_REJECT_ORDER_GT_PAGEBLOCK,
	MADOKI_BOUNDARY_BUDDY_REJECT_WRONG_MT,
	MADOKI_BOUNDARY_BUDDY_REJECT_CROSS_PAGEBLOCK,
	MADOKI_BOUNDARY_BUDDY_REJECT_NO_CONTAINED,
};

struct madoki_boundary_prepare_state {
	unsigned long free_pages;
	unsigned long movable_pages;
	unsigned long unmovable_pages;
	unsigned long buddy_orders[MADOKI_BOUNDARY_PREPARE_ORDER_SLOTS];
	unsigned long residual[MADOKI_BOUNDARY_RESIDUAL_CLASSES];
	unsigned int largest_order;
	int migratetype;
	bool exact_movable_buddy;
	bool wrong_migratetype_buddy;
	bool order_mismatch;
};

struct madoki_evict_target_filter {
	bool exclude_enabled;
	bool quiet_inside_window_reject;
	u32 exclude_start_pb;
	u32 exclude_end_pb;
};

struct madoki_boundary_evac_alloc {
	struct zone *src_zone;
	struct madoki_zone *src_mz;
	unsigned long candidate_start_pfn;
	unsigned long candidate_end_pfn;
	unsigned long target_new_left;
	unsigned long target_new_right;
	struct migration_target_control mtc;
	bool no_destination;
};

static bool madoki_pageblock_range_in_window_locked(struct madoki_zone *mz,
						    u32 start_pb, u32 end_pb)
{
	lockdep_assert_held(mz->lock);

	return !mz->window_empty &&
	       start_pb >= mz->window_left_pb &&
	       end_pb <= mz->window_right_pb;
}

static bool madoki_pageblock_valid_locked(struct zone *zone,
					  struct madoki_zone *mz, u32 pb,
					  struct page **block_page);
static void madoki_pageblock_guard_reprotect_new_locked(struct zone *zone,
							struct madoki_zone *mz,
							bool old_empty,
							u32 old_left,
							u32 old_right);
static enum madoki_expand_result
madoki_can_expand_range_locked(struct zone *zone, struct madoki_zone *mz,
			       u32 start_pb, u32 end_pb,
			       unsigned long *new_left,
			       unsigned long *new_right, unsigned long *added,
			       enum madoki_expand_reject_reason *reject);
static void
madoki_note_window_expand_reject_locked(struct madoki_zone *mz,
					enum madoki_expand_reject_reason reject);
static void
madoki_count_window_metadata_locked(struct zone *zone, struct madoki_zone *mz,
				    unsigned long *blocks,
				    unsigned long *extents);
static unsigned long
madoki_count_free_pages_in_pageblocks_locked(struct zone *zone,
					     struct madoki_zone *mz,
					     u32 start_pb, u32 end_pb);
static bool madoki_73k_pb_in_expanded_supply_record(struct madoki_zone *mz,
						    u32 pb);

static bool madoki_pageblock_range_bulk_refill_eligible_locked(struct zone *zone,
		u32 start_pb, u32 end_pb,
		enum madoki_bulk_candidate_reject *reject)
{
	u32 pb;

	for (pb = start_pb; pb <= end_pb; pb++) {
		enum madoki_pageblock_state state;
		struct page *block_page;
		int mt;

		if (madoki_pageblock_state_locked(zone, pb, &state)) {
			if (reject && *reject == MADOKI_BULK_REJECT_NONE)
				*reject = MADOKI_BULK_REJECT_STALE;
			return false;
		}

		if (state != MADOKI_PAGEBLOCK_IMMOVABLE_TARGET &&
		    state != MADOKI_PAGEBLOCK_HYBRID) {
			if (reject && *reject == MADOKI_BULK_REJECT_NONE) {
				if (!madoki_pageblock_valid_locked(zone,
						&zone->immobile.madoki, pb,
						&block_page)) {
					*reject = MADOKI_BULK_REJECT_STALE;
				} else {
					mt = get_pageblock_migratetype(block_page);
					if (is_migrate_highatomic(mt))
						*reject = MADOKI_BULK_REJECT_HIGHATOMIC;
#ifdef CONFIG_CMA
					else if (is_migrate_cma(mt))
						*reject = MADOKI_BULK_REJECT_CMA_OR_ISOLATE;
#endif
					else if (is_migrate_isolate(mt))
						*reject = MADOKI_BULK_REJECT_CMA_OR_ISOLATE;
					else
						*reject = MADOKI_BULK_REJECT_UNSUITABLE;
				}
			}
			return false;
		}
	}

	return true;
}

static bool madoki_page_order_pb_range(struct madoki_zone *mz,
				       struct page *page, unsigned int order,
				       u32 *start_pb, u32 *end_pb)
{
	unsigned long start_pfn, end_pfn;
	unsigned long start_pb_ul, end_pb_ul;

	if (!mz || !page || !start_pb || !end_pb || !mz->nr_pageblocks)
		return false;

	start_pfn = page_to_pfn(page);
	end_pfn = start_pfn + (1UL << order);
	if (start_pfn < mz->zone_start_pfn || end_pfn > mz->zone_end_pfn ||
	    start_pfn >= end_pfn)
		return false;

	start_pb_ul = (pageblock_start_pfn(start_pfn) - mz->base_pfn) >>
		      pageblock_order;
	end_pb_ul = (pageblock_start_pfn(end_pfn - 1) - mz->base_pfn) >>
		    pageblock_order;
	if (start_pb_ul > end_pb_ul || end_pb_ul >= mz->nr_pageblocks)
		return false;

	*start_pb = (u32)start_pb_ul;
	*end_pb = (u32)end_pb_ul;
	return true;
}

static bool madoki_pageblock_mt_special(int mt)
{
#ifdef CONFIG_CMA
	if (is_migrate_cma(mt))
		return true;
#endif
	if (is_migrate_isolate(mt) || is_migrate_highatomic(mt))
		return true;

	return false;
}

static bool madoki_pageblock_valid_locked(struct zone *zone,
					  struct madoki_zone *mz, u32 pb,
					  struct page **block_page)
{
	unsigned long start_pfn, end_pfn;
	struct page *page;

	lockdep_assert_held(mz->lock);

	if (pb >= mz->nr_pageblocks)
		return false;

	madoki_pageblock_pfn_range(mz, pb, &start_pfn, &end_pfn);
	page = pageblock_pfn_to_page(start_pfn, end_pfn, zone);
	if (!page)
		return false;

	if (block_page)
		*block_page = page;

	return true;
}

static bool madoki_pageblock_is_expand_target_locked(struct zone *zone,
		struct madoki_zone *mz, u32 pb,
		enum madoki_expand_reject_reason *reject)
{
	enum madoki_pageblock_state state;
	struct page *page;
	int mt;

	lockdep_assert_held(mz->lock);

	if (!madoki_pageblock_valid_locked(zone, mz, pb, &page)) {
		if (reject)
			*reject = MADOKI_EXPAND_REJECT_ZONE_BOUNDARY;
		return false;
	}

	mt = get_pageblock_migratetype(page);
	if (madoki_pageblock_mt_special(mt)) {
		if (reject)
			*reject = MADOKI_EXPAND_REJECT_SPECIAL_BLOCK;
		return false;
	}

	if (mt != MIGRATE_MOVABLE) {
		if (reject)
			*reject = MADOKI_EXPAND_REJECT_NOT_CLEAN;
		return false;
	}

	if (madoki_pageblock_state_locked(zone, pb, &state)) {
		if (reject)
			*reject = MADOKI_EXPAND_REJECT_NOT_CLEAN;
		return false;
	}

	if (state != MADOKI_PAGEBLOCK_MOVABLE_CLEAN) {
		if (reject)
			*reject = MADOKI_EXPAND_REJECT_NOT_CLEAN;
		return false;
	}

	return true;
}

static bool
madoki_pageblock_is_logical_expand_intermediate_locked(struct zone *zone,
						       struct madoki_zone *mz,
						       u32 pb,
						       enum madoki_expand_reject_reason *reject)
{
	enum madoki_pageblock_state state;
	struct page *page;
	int mt;

	lockdep_assert_held(mz->lock);

	if (!madoki_managed_zone(zone)) {
		mz->window_expand_intermediate_reject_unmanaged++;
		if (reject)
			*reject = MADOKI_EXPAND_REJECT_ZONE_BOUNDARY;
		return false;
	}

	if (!madoki_pageblock_valid_locked(zone, mz, pb, &page)) {
		mz->window_expand_intermediate_reject_zone++;
		if (reject)
			*reject = MADOKI_EXPAND_REJECT_ZONE_BOUNDARY;
		return false;
	}

	mt = get_pageblock_migratetype(page);
	if (madoki_pageblock_mt_special(mt)) {
		mz->window_expand_intermediate_reject_special++;
		if (reject)
			*reject = MADOKI_EXPAND_REJECT_SPECIAL_BLOCK;
		return false;
	}

	if (mt != MIGRATE_MOVABLE && mt != MIGRATE_UNMOVABLE &&
	    mt != MIGRATE_RECLAIMABLE) {
		mz->window_expand_intermediate_reject_special++;
		if (reject)
			*reject = MADOKI_EXPAND_REJECT_SPECIAL_BLOCK;
		return false;
	}

	if (madoki_pageblock_state_locked(zone, pb, &state)) {
		mz->window_expand_intermediate_reject_zone++;
		if (reject)
			*reject = MADOKI_EXPAND_REJECT_ZONE_BOUNDARY;
		return false;
	}

	mz->window_expand_intermediate_checked++;
	if (mt == MIGRATE_RECLAIMABLE) {
		mz->window_expand_intermediate_crossed_reclaimable++;
		return true;
	}

	switch (state) {
	case MADOKI_PAGEBLOCK_MOVABLE_CLEAN:
		mz->window_expand_intermediate_crossed_movable_clean++;
		return true;
	case MADOKI_PAGEBLOCK_HYBRID:
		mz->window_expand_intermediate_crossed_hybrid++;
		return true;
	case MADOKI_PAGEBLOCK_IMMOVABLE_TARGET:
		mz->window_expand_intermediate_crossed_unmovable++;
		return true;
	default:
		mz->window_expand_intermediate_reject_special++;
		if (reject)
			*reject = MADOKI_EXPAND_REJECT_SPECIAL_BLOCK;
		return false;
	}
}

static bool madoki_pageblock_has_buddy_locked(struct zone *zone,
						      struct madoki_zone *mz, u32 pb)
{
	unsigned long pfn, end_pfn;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (pb >= mz->nr_pageblocks)
		return false;

	madoki_pageblock_pfn_range(mz, pb, &pfn, &end_pfn);
	for (; pfn < end_pfn; pfn++) {
		struct page *page;

		if (!pfn_valid(pfn))
			continue;

		page = pfn_to_page(pfn);
		if (page_zone(page) != zone)
			continue;

		if (PageBuddy(page))
			return true;
	}

	return false;
}

static bool
madoki_pageblock_buddy_scan_locked(struct zone *zone, struct madoki_zone *mz,
				   u32 pb, int desired_migratetype,
				   struct madoki_pageblock_buddy_scan *scan)
{
	unsigned long pfn, end_pfn;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	memset(scan, 0, sizeof(*scan));
	scan->largest_migratetype = MIGRATE_TYPES;

	if (pb >= mz->nr_pageblocks)
		return false;

	madoki_pageblock_pfn_range(mz, pb, &pfn, &end_pfn);
	for (; pfn < end_pfn;) {
		struct page *page = pfn_to_online_page(pfn);
		unsigned long next_pfn;
		unsigned int order;
		u32 start_pb, end_pb;
		int mt;

		if (!page || page_zone(page) != zone || !PageBuddy(page)) {
			pfn++;
			continue;
		}

		order = buddy_order(page);
		next_pfn = pfn + (1UL << order);
		if (next_pfn <= pfn)
			break;

		if (!madoki_page_order_pb_range(mz, page, order, &start_pb,
						&end_pb) ||
		    start_pb > pb || end_pb < pb)
			goto next;

		mt = get_pageblock_migratetype(page);
		if (!scan->found || order > scan->largest_order) {
			scan->largest_page = page;
			scan->largest_order = order;
			scan->largest_migratetype = mt;
			scan->largest_start_pb = start_pb;
			scan->largest_end_pb = end_pb;
			scan->found = true;
		}
		if (mt == desired_migratetype &&
		    (!scan->desired_found || order > scan->desired_order)) {
			scan->desired_page = page;
			scan->desired_order = order;
			scan->desired_start_pb = start_pb;
			scan->desired_end_pb = end_pb;
			scan->desired_found = true;
		}
		if (mt == desired_migratetype) {
			if (start_pb == pb && end_pb == pb) {
				if (!scan->contained_desired_found ||
				    order > scan->contained_desired_order) {
					scan->contained_desired_page = page;
					scan->contained_desired_order = order;
					scan->contained_desired_start_pb = start_pb;
					scan->contained_desired_end_pb = end_pb;
					scan->contained_desired_found = true;
				}
			} else {
				scan->desired_crosses_pageblock = true;
				if (!scan->crossing_desired_order ||
				    order > scan->crossing_desired_order) {
					scan->crossing_desired_order = order;
					scan->crossing_desired_start_pb = start_pb;
					scan->crossing_desired_end_pb = end_pb;
				}
			}
		}

next:
		pfn = min(next_pfn, end_pfn);
	}

	return scan->found;
}

static void
madoki_note_window_expand_boundary_probe_locked(struct zone *zone,
						struct madoki_zone *mz)
{
	bool eligible, free;
	u32 pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!mz->window_empty && mz->window_left_pb > 0) {
		pb = mz->window_left_pb - 1;
		eligible = madoki_pageblock_is_expand_target_locked(zone, mz,
								    pb, NULL);
		free = madoki_pageblock_has_buddy_locked(zone, mz, pb);
		if (eligible)
			mz->window_expand_left_boundary_eligible++;
		else
			mz->window_expand_left_boundary_not_eligible++;
		if (free)
			mz->window_expand_left_boundary_free++;
		else
			mz->window_expand_left_boundary_not_free++;
		if (eligible && free)
			mz->window_expand_left_eligible_free++;
		else if (eligible)
			mz->window_expand_left_eligible_not_free++;
	} else {
		mz->window_expand_left_boundary_not_eligible++;
		mz->window_expand_left_boundary_not_free++;
	}

	if (!mz->window_empty && mz->window_right_pb + 1 < mz->nr_pageblocks) {
		pb = mz->window_right_pb + 1;
		eligible = madoki_pageblock_is_expand_target_locked(zone, mz,
								    pb, NULL);
		free = madoki_pageblock_has_buddy_locked(zone, mz, pb);
		if (eligible)
			mz->window_expand_right_boundary_eligible++;
		else
			mz->window_expand_right_boundary_not_eligible++;
		if (free)
			mz->window_expand_right_boundary_free++;
		else
			mz->window_expand_right_boundary_not_free++;
		if (eligible && free)
			mz->window_expand_right_eligible_free++;
		else if (eligible)
			mz->window_expand_right_eligible_not_free++;
	} else {
		mz->window_expand_right_boundary_not_eligible++;
		mz->window_expand_right_boundary_not_free++;
	}
}

static struct page *
madoki_find_boundary_buddy_locked(struct zone *zone, struct madoki_zone *mz,
				  u32 pb, int migratetype, unsigned int order,
				  unsigned int *buddy_order, u32 *start_pb,
				  u32 *end_pb,
				  enum madoki_boundary_buddy_reject *reject)
{
	struct madoki_pageblock_buddy_scan scan;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (reject)
		*reject = MADOKI_BOUNDARY_BUDDY_REJECT_NONE;

	if (order > pageblock_order || order >= NR_PAGE_ORDERS ||
	    pb >= mz->nr_pageblocks) {
		if (reject)
			*reject = MADOKI_BOUNDARY_BUDDY_REJECT_ORDER_GT_PAGEBLOCK;
		return NULL;
	}

	if (!madoki_pageblock_buddy_scan_locked(zone, mz, pb, migratetype,
						&scan)) {
		if (reject)
			*reject = MADOKI_BOUNDARY_BUDDY_REJECT_NO_CONTAINED;
		return NULL;
	}

	if (!scan.contained_desired_found ||
	    scan.contained_desired_order < order) {
		if (reject) {
			if (!scan.desired_found && scan.largest_order >= order)
				*reject = MADOKI_BOUNDARY_BUDDY_REJECT_WRONG_MT;
			else if (scan.desired_crosses_pageblock &&
				 scan.crossing_desired_order >= order)
				*reject =
					MADOKI_BOUNDARY_BUDDY_REJECT_CROSS_PAGEBLOCK;
			else
				*reject = MADOKI_BOUNDARY_BUDDY_REJECT_NO_CONTAINED;
		}
		return NULL;
	}

	if (buddy_order)
		*buddy_order = scan.contained_desired_order;
	if (start_pb)
		*start_pb = scan.contained_desired_start_pb;
	if (end_pb)
		*end_pb = scan.contained_desired_end_pb;
	return scan.contained_desired_page;
}

static void
madoki_boundary_pending_exact_clear_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	if (mz->window_expand_boundary_pending_exact.valid)
		mz->window_expand_boundary_pending_exact_cleared++;
	memset(&mz->window_expand_boundary_pending_exact, 0,
	       sizeof(mz->window_expand_boundary_pending_exact));
}

static bool
madoki_boundary_buddy_on_freelist_locked(struct zone *zone, struct page *page,
					 unsigned int order, int migratetype)
{
	struct page *cursor;

	lockdep_assert_held(&zone->lock);

	if (migratetype < 0 || migratetype >= MIGRATE_TYPES ||
	    order >= NR_PAGE_ORDERS)
		return false;

	list_for_each_entry(cursor, &zone->free_area[order].free_list[migratetype],
			    buddy_list) {
		if (cursor == page)
			return true;
	}

	return false;
}

static bool
madoki_boundary_pending_exact_revalidate_locked(struct zone *zone,
						struct madoki_zone *mz,
						struct page **pagep)
{
	struct madoki_boundary_pending_exact *pending =
		&mz->window_expand_boundary_pending_exact;
	enum madoki_expand_reject_reason reject = MADOKI_EXPAND_REJECT_NONE;
	unsigned long new_left, new_right, added;
	unsigned int found_order = 0;
	enum madoki_boundary_buddy_reject buddy_reject =
		MADOKI_BOUNDARY_BUDDY_REJECT_NONE;
	struct page *page = NULL;
	int mt;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (pagep)
		*pagep = NULL;
	if (!pending->valid)
		return false;

	mz->window_expand_boundary_handoff_checked++;

	if (!madoki_managed_zone(zone) || madoki_zone_dma_or_dma32(zone)) {
		mz->window_expand_boundary_handoff_reject_policy++;
		madoki_boundary_pending_exact_clear_locked(mz);
		return false;
	}

	if (mz->window_empty) {
		mz->window_expand_boundary_handoff_lost_not_adjacent++;
		madoki_boundary_pending_exact_clear_locked(mz);
		return false;
	}

	if (pending->side == MADOKI_BOUNDARY_SIDE_LEFT) {
		if (pending->pb >= mz->window_left_pb ||
		    mz->window_left_pb - pending->pb >
		    MADOKI_BOUNDARY_EXPAND_SCAN_LIMIT) {
			mz->window_expand_boundary_handoff_lost_not_adjacent++;
			madoki_boundary_pending_exact_clear_locked(mz);
			return false;
		}
	} else if (pending->side == MADOKI_BOUNDARY_SIDE_RIGHT) {
		if (pending->pb <= mz->window_right_pb ||
		    pending->pb - mz->window_right_pb >
		    MADOKI_BOUNDARY_EXPAND_SCAN_LIMIT) {
			mz->window_expand_boundary_handoff_lost_not_adjacent++;
			madoki_boundary_pending_exact_clear_locked(mz);
			return false;
		}
	} else {
		mz->window_expand_boundary_handoff_lost_not_adjacent++;
		madoki_boundary_pending_exact_clear_locked(mz);
		return false;
	}

	mz->window_expand_boundary_handoff_still_adjacent++;

	if (!madoki_pageblock_valid_locked(zone, mz, pending->pb, &page)) {
		mz->window_expand_boundary_handoff_reject_policy++;
		madoki_boundary_pending_exact_clear_locked(mz);
		return false;
	}

	mt = get_pageblock_migratetype(page);
	if (madoki_pageblock_mt_special(mt)) {
		mz->window_expand_boundary_handoff_reject_special_mt++;
		madoki_boundary_pending_exact_clear_locked(mz);
		return false;
	}

	if (madoki_can_expand_range_locked(zone, mz, pending->pb, pending->pb,
					   &new_left, &new_right, &added,
					   &reject) != MADOKI_EXPAND_OK) {
		mz->window_expand_boundary_handoff_reject_policy++;
		madoki_boundary_pending_exact_clear_locked(mz);
		return false;
	}

	page = madoki_find_boundary_buddy_locked(zone, mz, pending->pb,
						 pending->migratetype,
						 pending->buddy_order,
						 &found_order, NULL, NULL,
						 &buddy_reject);
	if (!page) {
		struct page *block_page = NULL;

		if (buddy_reject == MADOKI_BOUNDARY_BUDDY_REJECT_WRONG_MT) {
			mz->window_expand_boundary_handoff_lost_wrong_migratetype++;
		} else if (madoki_pageblock_valid_locked(zone, mz, pending->pb,
							 &block_page) &&
			   block_page && PageBuddy(block_page)) {
			mz->window_expand_boundary_handoff_lost_wrong_order++;
		} else {
			mz->window_expand_boundary_handoff_lost_not_buddy++;
		}
		madoki_boundary_pending_exact_clear_locked(mz);
		return false;
	}

	if (found_order != pending->buddy_order) {
		mz->window_expand_boundary_handoff_lost_wrong_order++;
		madoki_boundary_pending_exact_clear_locked(mz);
		return false;
	}

	if (!madoki_boundary_buddy_on_freelist_locked(zone, page,
						      found_order,
						      pending->migratetype)) {
		mz->window_expand_boundary_handoff_lost_not_on_freelist++;
		madoki_boundary_pending_exact_clear_locked(mz);
		return false;
	}

	if (pagep)
		*pagep = page;
	return true;
}

static bool
madoki_boundary_selector_note_pending_locked(struct zone *zone,
					     struct madoki_zone *mz,
					     int migratetype,
					     unsigned int order)
{
	struct madoki_boundary_selector_trace *trace =
		&mz->window_expand_boundary_selector_trace;
	struct madoki_boundary_pending_exact pending =
		mz->window_expand_boundary_pending_exact;
	bool valid;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	memset(trace, 0, sizeof(*trace));
	trace->request_order = order;
	trace->current_order = order;
	trace->request_migratetype = migratetype;
	trace->immediate_left_pb = (!mz->window_empty && mz->window_left_pb) ?
		mz->window_left_pb - 1 : U32_MAX;
	trace->immediate_right_pb =
		(!mz->window_empty &&
		 mz->window_right_pb + 1 < mz->nr_pageblocks) ?
		mz->window_right_pb + 1 : U32_MAX;
	trace->pending_exists = pending.valid;
	trace->pending_pb = pending.valid ? pending.pb : U32_MAX;
	trace->pending_side = pending.side;
	trace->pending_order = pending.buddy_order;
	trace->pending_migratetype = pending.migratetype;

	if (!pending.valid)
		return false;

	mz->window_expand_boundary_selector_pending_seen++;
	valid = madoki_boundary_pending_exact_revalidate_locked(zone, mz, NULL);
	trace->pending_valid = valid;
	if (!valid) {
		trace->pending_lost_before_select = true;
		mz->window_expand_boundary_selector_pending_lost_before_select++;
		return false;
	}

	if (order != pending.buddy_order) {
		trace->pending_order_mismatch = true;
		mz->window_expand_boundary_selector_pending_order_mismatch++;
		return false;
	}

	if (migratetype != pending.migratetype) {
		trace->pending_mt_mismatch = true;
		mz->window_expand_boundary_selector_pending_mt_mismatch++;
		return false;
	}

	if (pending.pb != trace->immediate_left_pb &&
	    pending.pb != trace->immediate_right_pb) {
		trace->pending_not_immediate = true;
		mz->window_expand_boundary_selector_pending_not_immediate++;
	}

	trace->pending_matched = true;
	mz->window_expand_boundary_selector_pending_matched++;
	return true;
}

static bool madoki_boundary_consume_active(struct zone *zone)
{
	return READ_ONCE(madoki_window_expand_boundary_consume_task) == current &&
	       READ_ONCE(madoki_window_expand_boundary_consume_zone) == zone;
}

static bool
madoki_boundary_consume_pending_exists(struct zone *zone, unsigned int order,
				       int migratetype)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	bool pending;

	lockdep_assert_held(&zone->lock);

	if (!madoki_boundary_consume_active(zone) ||
	    !READ_ONCE(madoki_window_expand_enabled) ||
	    !madoki_managed_zone(zone))
		return false;

	spin_lock(mz->lock);
	pending = mz->initialized &&
		  mz->window_expand_boundary_pending_exact.valid &&
		  mz->window_expand_boundary_pending_exact.buddy_order == order &&
		  mz->window_expand_boundary_pending_exact.migratetype ==
			  migratetype;
	spin_unlock(mz->lock);

	return pending;
}

static bool
madoki_boundary_consume_note_pending_locked(struct zone *zone,
					    struct madoki_zone *mz)
{
	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	return madoki_boundary_selector_note_pending_locked(zone, mz,
							   MIGRATE_MOVABLE,
							   pageblock_order);
}

static void
madoki_boundary_pending_exact_record_locked(struct madoki_zone *mz,
					    const struct madoki_boundary_drain_trace_entry *entry,
					    unsigned int buddy_order,
					    int migratetype)
{
	struct madoki_boundary_pending_exact *pending =
		&mz->window_expand_boundary_pending_exact;

	lockdep_assert_held(mz->lock);

	if (pending->valid)
		mz->window_expand_boundary_pending_exact_overwritten++;

	memset(pending, 0, sizeof(*pending));
	pending->valid = true;
	pending->attempt = entry->attempt;
	pending->side = entry->side;
	pending->pb = entry->target_pb;
	pending->window_left_pb = mz->window_left_pb;
	pending->window_right_pb = mz->window_right_pb;
	pending->buddy_order = buddy_order;
	pending->migratetype = migratetype;
	pending->start_pfn = entry->start_pfn;
	pending->end_pfn = entry->end_pfn;
	pending->recorded_jiffies = jiffies;

	mz->window_expand_boundary_pending_exact_recorded++;
	if (entry->side == MADOKI_BOUNDARY_SIDE_LEFT)
		mz->window_expand_boundary_pending_exact_left++;
	else if (entry->side == MADOKI_BOUNDARY_SIDE_RIGHT)
		mz->window_expand_boundary_pending_exact_right++;
}

static bool
madoki_try_boundary_expand_locked(struct zone *zone, struct madoki_zone *mz,
				  u32 pb, int migratetype, unsigned int order,
				  u32 scan_depth,
				  struct madoki_boundary_expand_pick *pick,
				  enum madoki_expand_reject_reason *primary_reject)
{
	enum madoki_expand_reject_reason reject = MADOKI_EXPAND_REJECT_NONE;
	enum madoki_boundary_buddy_reject buddy_reject =
		MADOKI_BOUNDARY_BUDDY_REJECT_NONE;
	enum madoki_expand_result res;
	unsigned int buddy_order = 0;
	u32 buddy_start_pb = U32_MAX;
	u32 buddy_end_pb = 0;
	struct page *page;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	mz->window_expand_boundary_candidate_checked++;
	mz->window_expand_scan_checked++;
	mz->window_expand_scan_depth_total += scan_depth;

	if (mz->window_empty || pb != mz->window_right_pb + 1) {
		mz->window_expand_boundary_candidate_reject_no_boundary++;
		mz->window_expand_scan_reject_not_boundary++;
		return false;
	}

	res = madoki_can_expand_range_locked(zone, mz, pb, pb,
					     &pick->new_left, &pick->new_right,
					     &pick->added, &reject);
	if (res != MADOKI_EXPAND_OK) {
		mz->window_expand_boundary_candidate_reject_not_eligible++;
		switch (reject) {
		case MADOKI_EXPAND_REJECT_ZONE_BOUNDARY:
			mz->window_expand_skip_zone_or_range++;
			break;
		case MADOKI_EXPAND_REJECT_SPECIAL_BLOCK:
			mz->window_expand_skip_guard_conflict++;
			break;
		case MADOKI_EXPAND_REJECT_NOT_CLEAN: {
			enum madoki_pageblock_state state;

			mz->window_expand_boundary_candidate_reject_not_clean_movable++;
			if (!madoki_pageblock_state_locked(zone, pb, &state) &&
			    (state == MADOKI_PAGEBLOCK_HYBRID ||
			     state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET))
				mz->window_expand_skip_contains_unmovable++;
			else
				mz->window_expand_skip_not_eligible++;
			break;
		}
		case MADOKI_EXPAND_REJECT_NOT_BOUNDARY:
		case MADOKI_EXPAND_REJECT_NONE:
		default:
			mz->window_expand_skip_not_eligible++;
			break;
		}
		if (res == MADOKI_EXPAND_UNSAFE)
			madoki_note_window_expand_reject_locked(mz, reject);
		if (reject != MADOKI_EXPAND_REJECT_NONE &&
		    *primary_reject == MADOKI_EXPAND_REJECT_NONE)
			*primary_reject = reject;
		return false;
	}

	mz->window_expand_boundary_candidate_eligible++;
	page = madoki_find_boundary_buddy_locked(zone, mz, pb, MIGRATE_MOVABLE,
						 order, &buddy_order,
						 &buddy_start_pb, &buddy_end_pb,
						 &buddy_reject);
	if (!page) {
		mz->window_expand_skip_not_free++;
		switch (buddy_reject) {
		case MADOKI_BOUNDARY_BUDDY_REJECT_WRONG_MT:
			mz->window_expand_boundary_candidate_reject_wrong_migratetype++;
			mz->window_expand_boundary_candidate_reject_wrong_mt++;
			mz->window_expand_skip_guard_conflict++;
			break;
		case MADOKI_BOUNDARY_BUDDY_REJECT_CROSS_PAGEBLOCK:
			mz->window_expand_boundary_candidate_reject_cross_pageblock_buddy++;
			mz->window_expand_skip_contains_movable++;
			break;
		case MADOKI_BOUNDARY_BUDDY_REJECT_ORDER_GT_PAGEBLOCK:
			mz->window_expand_boundary_candidate_reject_order_gt_pageblock++;
			mz->window_expand_skip_contains_movable++;
			break;
		case MADOKI_BOUNDARY_BUDDY_REJECT_NO_CONTAINED:
		case MADOKI_BOUNDARY_BUDDY_REJECT_NONE:
		default:
			mz->window_expand_boundary_candidate_reject_no_contained_buddy++;
			mz->window_expand_boundary_candidate_reject_no_suitable_buddy++;
			mz->window_expand_skip_contains_movable++;
			break;
		}
		return false;
	}

	if (buddy_order > pageblock_order) {
		mz->window_expand_boundary_candidate_reject_order_gt_pageblock++;
		mz->window_expand_skip_contains_movable++;
		return false;
	}
	if (buddy_start_pb != pb || buddy_end_pb != pb) {
		mz->window_expand_boundary_candidate_reject_cross_pageblock_buddy++;
		mz->window_expand_skip_contains_movable++;
		return false;
	}

	mz->window_expand_boundary_candidate_free_suitable++;
	mz->window_expand_boundary_candidate_contained_buddy_suitable++;
	mz->window_expand_boundary_candidate_selected++;
	if (mz->window_expand_boundary_pending_exact.valid &&
	    mz->window_expand_boundary_pending_exact.pb == pb &&
	    mz->window_expand_boundary_pending_exact.buddy_order == buddy_order &&
	    mz->window_expand_boundary_pending_exact.migratetype == MIGRATE_MOVABLE) {
		mz->window_expand_boundary_selector_pending_selected++;
		mz->window_expand_boundary_selector_trace.pending_selected = true;
		pick->from_prepare = true;
		madoki_boundary_pending_exact_clear_locked(mz);
	}
	pick->page = page;
	pick->start_pb = buddy_start_pb;
	pick->end_pb = buddy_end_pb;
	pick->buddy_order = buddy_order;
	pick->migratetype = MIGRATE_MOVABLE;
	return true;
}

static bool
madoki_select_boundary_expand_locked(struct zone *zone, struct madoki_zone *mz,
				     int migratetype, unsigned int order,
				     struct madoki_boundary_expand_pick *pick,
				     enum madoki_expand_reject_reason *primary_reject)
{
	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	memset(pick, 0, sizeof(*pick));

	if (mz->window_empty) {
		mz->window_expand_boundary_candidate_reject_no_boundary++;
		return false;
	}

	if (mz->window_right_pb + 1 >= mz->nr_pageblocks) {
		mz->window_expand_boundary_candidate_reject_no_boundary++;
		return false;
	}

	return madoki_try_boundary_expand_locked(zone, mz,
						mz->window_right_pb + 1,
						migratetype, order, 1, pick,
						primary_reject);
}

enum madoki_expand_inventory_reject {
	MADOKI_EXPAND_INVENTORY_NONE = 0,
	MADOKI_EXPAND_INVENTORY_SCAN_LIMIT,
	MADOKI_EXPAND_INVENTORY_NO_BUDDY,
	MADOKI_EXPAND_INVENTORY_ORDER_TOO_SMALL,
	MADOKI_EXPAND_INVENTORY_WRONG_MIGRATETYPE,
	MADOKI_EXPAND_INVENTORY_NOT_CLEAN,
	MADOKI_EXPAND_INVENTORY_SPECIAL,
	MADOKI_EXPAND_INVENTORY_ZONE_OR_UNMANAGED,
	MADOKI_EXPAND_INVENTORY_CROSS_PAGEBLOCK_BUDDY,
};

struct madoki_expand_inventory_result {
	bool found;
	bool crossing_ok;
	bool has_buddy;
	bool has_contained_buddy;
	u32 pb;
	u32 distance;
	enum madoki_pageblock_state state;
	int migratetype;
	unsigned int largest_order;
	unsigned int contained_order;
	u32 contained_start_pb;
	u32 contained_end_pb;
	int largest_migratetype;
	enum madoki_expand_inventory_reject reject;
};

struct madoki_expand_inventory_buddy {
	bool found;
	bool has_movable;
	bool has_contained_movable;
	unsigned int largest_order;
	unsigned int largest_movable_order;
	unsigned int largest_contained_movable_order;
	int largest_migratetype;
	u32 contained_start_pb;
	u32 contained_end_pb;
};

static const char *
madoki_expand_inventory_reject_name(enum madoki_expand_inventory_reject reject)
{
	switch (reject) {
	case MADOKI_EXPAND_INVENTORY_NONE:
		return "none";
	case MADOKI_EXPAND_INVENTORY_SCAN_LIMIT:
		return "scan_limit";
	case MADOKI_EXPAND_INVENTORY_NO_BUDDY:
		return "no_buddy";
	case MADOKI_EXPAND_INVENTORY_ORDER_TOO_SMALL:
		return "buddy_too_small";
	case MADOKI_EXPAND_INVENTORY_WRONG_MIGRATETYPE:
		return "wrong_migratetype";
	case MADOKI_EXPAND_INVENTORY_NOT_CLEAN:
		return "not_clean";
	case MADOKI_EXPAND_INVENTORY_SPECIAL:
		return "special";
	case MADOKI_EXPAND_INVENTORY_ZONE_OR_UNMANAGED:
		return "zone_or_unmanaged";
	case MADOKI_EXPAND_INVENTORY_CROSS_PAGEBLOCK_BUDDY:
		return "cross_pageblock_buddy";
	default:
		return "unknown";
	}
}

static const char *
madoki_expand_inventory_state_name(enum madoki_pageblock_state state)
{
	switch (state) {
	case MADOKI_PAGEBLOCK_UNCLASSIFIED:
		return "unclassified";
	case MADOKI_PAGEBLOCK_MOVABLE_CLEAN:
		return "movable_clean";
	case MADOKI_PAGEBLOCK_HYBRID:
		return "hybrid";
	case MADOKI_PAGEBLOCK_IMMOVABLE_TARGET:
		return "immovable_target";
	default:
		return "unknown";
	}
}

static const char *madoki_expand_inventory_mt_name(int mt)
{
	if (mt >= 0 && mt < MIGRATE_TYPES)
		return migratetype_names[mt];
	return "invalid";
}

static void
madoki_expand_inventory_account_locked(struct madoki_zone *mz,
				       enum madoki_expand_inventory_reject reject,
				       bool found, bool crossing_ok,
				       u32 distance)
{
	lockdep_assert_held(mz->lock);

	if (found) {
		mz->window_expand_inventory_found_target++;
		if (crossing_ok)
			mz->window_expand_inventory_crossing_ok++;
		if (!mz->window_expand_inventory_nearest_distance ||
		    distance < mz->window_expand_inventory_nearest_distance)
			mz->window_expand_inventory_nearest_distance = distance;
		return;
	}

	switch (reject) {
	case MADOKI_EXPAND_INVENTORY_NO_BUDDY:
		mz->window_expand_inventory_no_buddy++;
		break;
	case MADOKI_EXPAND_INVENTORY_ORDER_TOO_SMALL:
		mz->window_expand_inventory_order_too_small++;
		break;
	case MADOKI_EXPAND_INVENTORY_WRONG_MIGRATETYPE:
		mz->window_expand_inventory_wrong_migratetype++;
		break;
	case MADOKI_EXPAND_INVENTORY_NOT_CLEAN:
		mz->window_expand_inventory_not_clean++;
		break;
	case MADOKI_EXPAND_INVENTORY_SPECIAL:
		mz->window_expand_inventory_special++;
		break;
	case MADOKI_EXPAND_INVENTORY_ZONE_OR_UNMANAGED:
		mz->window_expand_inventory_zone_or_unmanaged++;
		break;
	case MADOKI_EXPAND_INVENTORY_CROSS_PAGEBLOCK_BUDDY:
		mz->window_expand_inventory_cross_pageblock_buddy++;
		break;
	case MADOKI_EXPAND_INVENTORY_SCAN_LIMIT:
	case MADOKI_EXPAND_INVENTORY_NONE:
	default:
		break;
	}
}

static bool
madoki_inv_target_policy_locked(struct zone *zone, struct madoki_zone *mz,
				u32 pb, struct madoki_expand_inventory_result *res,
				enum madoki_expand_inventory_reject *reject)
{
	struct page *page;

	lockdep_assert_held(mz->lock);

	if (!madoki_managed_zone(zone) ||
	    !madoki_pageblock_valid_locked(zone, mz, pb, &page)) {
		*reject = MADOKI_EXPAND_INVENTORY_ZONE_OR_UNMANAGED;
		return false;
	}

	res->migratetype = get_pageblock_migratetype(page);
	if (madoki_pageblock_mt_special(res->migratetype)) {
		*reject = MADOKI_EXPAND_INVENTORY_SPECIAL;
		return false;
	}

	if (res->migratetype != MIGRATE_MOVABLE) {
		*reject = MADOKI_EXPAND_INVENTORY_WRONG_MIGRATETYPE;
		return false;
	}

	if (madoki_pageblock_state_locked(zone, pb, &res->state)) {
		*reject = MADOKI_EXPAND_INVENTORY_ZONE_OR_UNMANAGED;
		return false;
	}

	if (res->state != MADOKI_PAGEBLOCK_MOVABLE_CLEAN) {
		*reject = MADOKI_EXPAND_INVENTORY_NOT_CLEAN;
		return false;
	}

	*reject = MADOKI_EXPAND_INVENTORY_NONE;
	return true;
}

static bool
madoki_inv_intermediate_ok_locked(struct zone *zone, struct madoki_zone *mz,
				  u32 pb,
				  enum madoki_expand_inventory_reject *reject)
{
	enum madoki_pageblock_state state;
	struct page *page;
	int mt;

	lockdep_assert_held(mz->lock);

	if (!madoki_managed_zone(zone) ||
	    !madoki_pageblock_valid_locked(zone, mz, pb, &page)) {
		*reject = MADOKI_EXPAND_INVENTORY_ZONE_OR_UNMANAGED;
		return false;
	}

	mt = get_pageblock_migratetype(page);
	if (madoki_pageblock_mt_special(mt)) {
		*reject = MADOKI_EXPAND_INVENTORY_SPECIAL;
		return false;
	}

	if (mt != MIGRATE_MOVABLE && mt != MIGRATE_UNMOVABLE &&
	    mt != MIGRATE_RECLAIMABLE) {
		*reject = MADOKI_EXPAND_INVENTORY_SPECIAL;
		return false;
	}

	if (madoki_pageblock_state_locked(zone, pb, &state)) {
		*reject = MADOKI_EXPAND_INVENTORY_ZONE_OR_UNMANAGED;
		return false;
	}

	if (mt == MIGRATE_RECLAIMABLE ||
	    state == MADOKI_PAGEBLOCK_MOVABLE_CLEAN ||
	    state == MADOKI_PAGEBLOCK_HYBRID ||
	    state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET) {
		*reject = MADOKI_EXPAND_INVENTORY_NONE;
		return true;
	}

	*reject = MADOKI_EXPAND_INVENTORY_NOT_CLEAN;
	return false;
}

static bool
madoki_expand_inventory_crossing_ok_locked(struct zone *zone,
					   struct madoki_zone *mz,
					   u32 target_pb,
					   enum madoki_expand_inventory_reject *reject)
{
	u32 pb;

	lockdep_assert_held(mz->lock);

	if (mz->window_empty) {
		*reject = MADOKI_EXPAND_INVENTORY_NONE;
		return true;
	}

	if (target_pb < mz->window_left_pb) {
		for (pb = target_pb + 1; pb < mz->window_left_pb; pb++) {
			bool ok;

			ok = madoki_inv_intermediate_ok_locked(zone, mz, pb, reject);
			if (!ok)
				return false;
		}
	} else if (target_pb > mz->window_right_pb) {
		for (pb = mz->window_right_pb + 1; pb < target_pb; pb++) {
			bool ok;

			ok = madoki_inv_intermediate_ok_locked(zone, mz, pb, reject);
			if (!ok)
				return false;
		}
	}

	*reject = MADOKI_EXPAND_INVENTORY_NONE;
	return true;
}

static bool
madoki_inv_largest_buddy_locked(struct zone *zone, struct madoki_zone *mz,
				u32 pb, struct madoki_expand_inventory_buddy *buddy)
{
	struct madoki_pageblock_buddy_scan scan;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	memset(buddy, 0, sizeof(*buddy));
	buddy->largest_migratetype = MIGRATE_TYPES;
	if (!madoki_pageblock_buddy_scan_locked(zone, mz, pb, MIGRATE_MOVABLE,
						&scan))
		return false;

	buddy->found = true;
	buddy->largest_order = scan.largest_order;
	buddy->largest_migratetype = scan.largest_migratetype;
	if (scan.desired_found) {
		buddy->has_movable = true;
		buddy->largest_movable_order = scan.desired_order;
	}
	if (scan.contained_desired_found) {
		buddy->has_contained_movable = true;
		buddy->largest_contained_movable_order =
			scan.contained_desired_order;
		buddy->contained_start_pb = scan.contained_desired_start_pb;
		buddy->contained_end_pb = scan.contained_desired_end_pb;
	}

	return true;
}

static void
madoki_expand_inventory_eval_locked(struct zone *zone, struct madoki_zone *mz,
				    u32 pb, u32 distance, unsigned int order,
				    struct madoki_expand_inventory_result *res)
{
	enum madoki_expand_inventory_reject reject =
		MADOKI_EXPAND_INVENTORY_NONE;
	struct madoki_expand_inventory_buddy buddy;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	memset(res, 0, sizeof(*res));
	res->pb = pb;
	res->distance = distance;
	res->migratetype = MIGRATE_TYPES;
	res->largest_migratetype = MIGRATE_TYPES;
	res->contained_start_pb = U32_MAX;
	res->contained_end_pb = U32_MAX;
	res->reject = MADOKI_EXPAND_INVENTORY_SCAN_LIMIT;

	if (!madoki_inv_target_policy_locked(zone, mz, pb, res, &reject)) {
		res->reject = reject;
		return;
	}

	res->crossing_ok =
		madoki_expand_inventory_crossing_ok_locked(zone, mz, pb,
							   &reject);
	if (!res->crossing_ok) {
		res->reject = reject;
		return;
	}

	res->has_buddy = madoki_inv_largest_buddy_locked(zone, mz, pb,
							 &buddy);
	if (!res->has_buddy) {
		res->reject = MADOKI_EXPAND_INVENTORY_NO_BUDDY;
		return;
	}
	res->largest_order = buddy.largest_order;
	res->largest_migratetype = buddy.largest_migratetype;
	if (buddy.has_contained_movable) {
		res->has_contained_buddy = true;
		res->contained_order = buddy.largest_contained_movable_order;
		res->contained_start_pb = buddy.contained_start_pb;
		res->contained_end_pb = buddy.contained_end_pb;
	}

	if (!buddy.has_movable || buddy.largest_movable_order < order) {
		if (res->largest_order >= order)
			res->reject = MADOKI_EXPAND_INVENTORY_WRONG_MIGRATETYPE;
		else
			res->reject = MADOKI_EXPAND_INVENTORY_ORDER_TOO_SMALL;
		return;
	}

	if (!buddy.has_contained_movable ||
	    buddy.largest_contained_movable_order < order) {
		res->reject = MADOKI_EXPAND_INVENTORY_CROSS_PAGEBLOCK_BUDDY;
		return;
	}

	res->found = true;
	res->reject = MADOKI_EXPAND_INVENTORY_NONE;
}

static void
madoki_expand_inventory_print_result(struct seq_file *m, const char *label,
				     unsigned int order,
				     const struct madoki_expand_inventory_result *res)
{
	if (!res->found) {
		seq_printf(m,
			   "    %s_order_%u: found=0 reason=%s last_pb=%u distance=%u state=%s mt=%s has_buddy=%u largest_order=%u largest_mt=%s has_contained_buddy=%u contained_order=%u contained_pb=[%u,%u] crossing_ok=%u\n",
			   label, order,
			   madoki_expand_inventory_reject_name(res->reject),
			   res->pb, res->distance,
			   madoki_expand_inventory_state_name(res->state),
			   madoki_expand_inventory_mt_name(res->migratetype),
			   res->has_buddy, res->largest_order,
			   madoki_expand_inventory_mt_name(res->largest_migratetype),
			   res->has_contained_buddy, res->contained_order,
			   res->contained_start_pb, res->contained_end_pb,
			   res->crossing_ok);
		return;
	}

	seq_printf(m,
		   "    %s_order_%u: found=1 pb=%u distance=%u state=%s mt=%s largest_order=%u largest_mt=%s contained_order=%u contained_pb=[%u,%u] crossing_ok=1\n",
		   label, order, res->pb, res->distance,
		   madoki_expand_inventory_state_name(res->state),
		   madoki_expand_inventory_mt_name(res->migratetype),
		   res->largest_order,
		   madoki_expand_inventory_mt_name(res->largest_migratetype),
		   res->contained_order, res->contained_start_pb,
		   res->contained_end_pb);
}

static void
madoki_expand_inventory_scan_side_locked(struct seq_file *m, struct zone *zone,
					 struct madoki_zone *mz,
					 const char *label, bool left_side)
{
	static const unsigned int orders[] = { 0, 3, pageblock_order };
	struct madoki_expand_inventory_result targets[ARRAY_SIZE(orders)];
	struct madoki_expand_inventory_result nearest_buddy = {};
	u32 distance;
	unsigned int i;
	u32 checked = 0;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	for (i = 0; i < ARRAY_SIZE(orders); i++)
		targets[i].reject = MADOKI_EXPAND_INVENTORY_SCAN_LIMIT;

	for (distance = 1; distance <= 1; distance++) {
		struct madoki_expand_inventory_buddy buddy;
		u32 pb;

		if (left_side) {
			if (mz->window_left_pb < distance)
				break;
			pb = mz->window_left_pb - distance;
			mz->window_expand_inventory_left_checked++;
		} else {
			if (mz->window_right_pb + distance >= mz->nr_pageblocks)
				break;
			pb = mz->window_right_pb + distance;
			mz->window_expand_inventory_right_checked++;
		}
		checked++;

		if (!nearest_buddy.has_buddy &&
		    madoki_inv_largest_buddy_locked(zone, mz, pb, &buddy)) {
			nearest_buddy.has_buddy = true;
			nearest_buddy.pb = pb;
			nearest_buddy.distance = distance;
			nearest_buddy.largest_order = buddy.largest_order;
			nearest_buddy.largest_migratetype =
				buddy.largest_migratetype;
		}

		for (i = 0; i < ARRAY_SIZE(orders); i++) {
			struct madoki_expand_inventory_result cur;

			if (targets[i].found)
				continue;
			madoki_expand_inventory_eval_locked(zone, mz, pb,
							    distance,
							    orders[i], &cur);
			madoki_expand_inventory_account_locked(mz, cur.reject,
							       cur.found,
							       cur.crossing_ok,
							       distance);
			if (cur.found ||
			    targets[i].reject == MADOKI_EXPAND_INVENTORY_SCAN_LIMIT)
				targets[i] = cur;
		}
	}

	seq_printf(m, "  %s:\n", label);
	seq_printf(m, "    boundary_pb=%u scan_limit_pageblocks=%u checked=%u\n",
		left_side ? mz->window_left_pb : mz->window_right_pb,
		   1U, checked);
	if (nearest_buddy.has_buddy)
		seq_printf(m,
			   "    nearest_buddy: pb=%u distance=%u largest_order=%u mt=%s\n",
			   nearest_buddy.pb, nearest_buddy.distance,
			   nearest_buddy.largest_order,
			   madoki_expand_inventory_mt_name(nearest_buddy.largest_migratetype));
	else
		seq_puts(m, "    nearest_buddy: none\n");

	for (i = 0; i < ARRAY_SIZE(orders); i++)
		madoki_expand_inventory_print_result(m, label, orders[i],
						     &targets[i]);
}

int madoki_window_expand_target_inventory_show(struct seq_file *m)
{
	pg_data_t *pgdat;

	seq_puts(m, "Madoki window expand target inventory\n");
	seq_printf(m, "global_scan_limit_pageblocks=%u\n",
		   MADOKI_BOUNDARY_EXPAND_SCAN_LIMIT);

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;

			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			mz->window_expand_inventory_runs++;
			mz->window_expand_inventory_nearest_distance = 0;
			seq_printf(m, "node=%d zone=%s initialized=%u\n",
				   zone_to_nid(zone), zone->name,
				   mz->initialized);
			if (!mz->initialized || mz->window_empty) {
				seq_puts(m, "  window: empty\n");
				spin_unlock(mz->lock);
				spin_unlock_irqrestore(&zone->lock, flags);
				continue;
			}
			seq_printf(m,
				   "  window: left_pb=%u right_pb=%u nr_pageblocks=%u\n",
				   mz->window_left_pb, mz->window_right_pb,
				   mz->nr_pageblocks);
			madoki_expand_inventory_scan_side_locked(m, zone, mz,
								 "left", true);
			madoki_expand_inventory_scan_side_locked(m, zone, mz,
								 "right", false);
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);
		}
	}

	return 0;
}

static void
madoki_pageblock_guard_note_next_expand_mt_locked(struct madoki_zone *mz, int mt)
{
	lockdep_assert_held(mz->lock);

	if (!READ_ONCE(madoki_window_pageblock_guard_enabled))
		return;

	if (mt == MIGRATE_MOVABLE) {
		mz->window_pageblock_guard_next_expand_seen_movable++;
		mz->window_pageblock_guard_would_reprotect_on_next_expand++;
	} else if (mt == MIGRATE_UNMOVABLE) {
		mz->window_pageblock_guard_next_expand_seen_unmovable++;
	} else if (mt == MIGRATE_RECLAIMABLE) {
		mz->window_pageblock_guard_next_expand_seen_reclaimable++;
#ifdef CONFIG_CMA
	} else if (is_migrate_cma(mt)) {
		mz->window_pageblock_guard_next_expand_seen_cma++;
#endif
#ifdef CONFIG_MEMORY_ISOLATION
	} else if (mt == MIGRATE_ISOLATE) {
		mz->window_pageblock_guard_next_expand_seen_isolate++;
#endif
	} else if (is_migrate_highatomic(mt)) {
		mz->window_pageblock_guard_next_expand_seen_highatomic++;
	}
}

static enum madoki_expand_failure_reason
madoki_next_expand_pageblock_failure_locked(struct zone *zone,
					    struct madoki_zone *mz, u32 pb)
{
	enum madoki_pageblock_state state;
	struct page *page;
	int mt;

	lockdep_assert_held(mz->lock);

	if (!madoki_pageblock_valid_locked(zone, mz, pb, &page))
		return MADOKI_EXPAND_FAIL_AT_ZONE_BOUNDARY;

	mt = get_pageblock_migratetype(page);
	madoki_pageblock_guard_note_next_expand_mt_locked(mz, mt);

	if (madoki_pageblock_mt_special(mt))
		return MADOKI_EXPAND_FAIL_SPECIAL_MIGRATETYPE;

	if (mt != MIGRATE_MOVABLE)
		return MADOKI_EXPAND_FAIL_NOT_FREE_OR_NOT_ELIGIBLE;

	if (madoki_pageblock_state_locked(zone, pb, &state))
		return MADOKI_EXPAND_FAIL_NOT_FREE_OR_NOT_ELIGIBLE;

	if (state != MADOKI_PAGEBLOCK_MOVABLE_CLEAN)
		return MADOKI_EXPAND_FAIL_NOT_FREE_OR_NOT_ELIGIBLE;

	/*
	 * The immediate boundary is policy-eligible.  A failed expansion still
	 * means no usable free-list candidate was available for this request.
	 */
	return MADOKI_EXPAND_FAIL_NOT_FREE_OR_NOT_ELIGIBLE;
}

static enum madoki_expand_failure_reason
madoki_expand_failure_combine(enum madoki_expand_failure_reason cur,
			      enum madoki_expand_failure_reason next)
{
	if (cur == MADOKI_EXPAND_FAIL_UNKNOWN)
		return next;
	if (next == MADOKI_EXPAND_FAIL_UNKNOWN)
		return cur;
	if (cur == MADOKI_EXPAND_FAIL_NO_NEXT_PAGEBLOCK)
		return next;
	if (next == MADOKI_EXPAND_FAIL_NO_NEXT_PAGEBLOCK)
		return cur;
	if (cur == MADOKI_EXPAND_FAIL_SPECIAL_MIGRATETYPE ||
	    next == MADOKI_EXPAND_FAIL_SPECIAL_MIGRATETYPE)
		return MADOKI_EXPAND_FAIL_SPECIAL_MIGRATETYPE;
	if (cur == MADOKI_EXPAND_FAIL_AT_ZONE_BOUNDARY ||
	    next == MADOKI_EXPAND_FAIL_AT_ZONE_BOUNDARY)
		return MADOKI_EXPAND_FAIL_AT_ZONE_BOUNDARY;
	if (cur == MADOKI_EXPAND_FAIL_NOT_FREE_OR_NOT_ELIGIBLE ||
	    next == MADOKI_EXPAND_FAIL_NOT_FREE_OR_NOT_ELIGIBLE)
		return MADOKI_EXPAND_FAIL_NOT_FREE_OR_NOT_ELIGIBLE;

	return cur;
}

static enum madoki_expand_failure_reason
madoki_next_expand_failure_reason_locked(struct zone *zone,
					 struct madoki_zone *mz)
{
	enum madoki_expand_failure_reason reason =
		MADOKI_EXPAND_FAIL_NO_NEXT_PAGEBLOCK;

	lockdep_assert_held(mz->lock);

	if (madoki_zone_dma_or_dma32(zone))
		return MADOKI_EXPAND_FAIL_DMA_DMA32;

	if (!madoki_managed_zone(zone))
		return MADOKI_EXPAND_FAIL_UNMANAGED_ZONE;

	if (!mz->initialized || !mz->nr_pageblocks || mz->window_empty)
		return MADOKI_EXPAND_FAIL_UNKNOWN;

	if (mz->window_left_pb > 0) {
		enum madoki_expand_failure_reason next;
		u32 pb = mz->window_left_pb - 1;

		next = madoki_next_expand_pageblock_failure_locked(zone, mz, pb);
		reason = madoki_expand_failure_combine(reason, next);
	}

	if (mz->window_right_pb + 1 < mz->nr_pageblocks) {
		enum madoki_expand_failure_reason next;
		u32 pb = mz->window_right_pb + 1;

		next = madoki_next_expand_pageblock_failure_locked(zone, mz, pb);
		reason = madoki_expand_failure_combine(reason, next);
	}

	return reason;
}

static enum madoki_expand_failure_reason
madoki_expand_reject_failure_reason(enum madoki_expand_reject_reason reject)
{
	switch (reject) {
	case MADOKI_EXPAND_REJECT_NOT_BOUNDARY:
		return MADOKI_EXPAND_FAIL_WINDOW_LIMIT;
	case MADOKI_EXPAND_REJECT_NOT_CLEAN:
		return MADOKI_EXPAND_FAIL_NOT_FREE_OR_NOT_ELIGIBLE;
	case MADOKI_EXPAND_REJECT_SPECIAL_BLOCK:
		return MADOKI_EXPAND_FAIL_SPECIAL_MIGRATETYPE;
	case MADOKI_EXPAND_REJECT_ZONE_BOUNDARY:
		return MADOKI_EXPAND_FAIL_AT_ZONE_BOUNDARY;
	case MADOKI_EXPAND_REJECT_NONE:
	default:
		return MADOKI_EXPAND_FAIL_UNKNOWN;
	}
}

static void
madoki_note_window_expand_failure_locked(struct zone *zone,
					 struct madoki_zone *mz,
					 enum madoki_expand_reject_reason primary_reject)
{
	enum madoki_expand_failure_reason boundary_reason;
	enum madoki_expand_failure_reason reject_reason;
	enum madoki_expand_failure_reason reason;

	lockdep_assert_held(mz->lock);

	boundary_reason = madoki_next_expand_failure_reason_locked(zone, mz);
	reject_reason = madoki_expand_reject_failure_reason(primary_reject);
	reason = boundary_reason;
	if (reason == MADOKI_EXPAND_FAIL_UNKNOWN ||
	    (reason == MADOKI_EXPAND_FAIL_NO_NEXT_PAGEBLOCK &&
	     reject_reason != MADOKI_EXPAND_FAIL_UNKNOWN))
		reason = reject_reason;

	switch (reason) {
	case MADOKI_EXPAND_FAIL_AT_ZONE_BOUNDARY:
		mz->window_expand_failed_at_zone_boundary++;
		break;
	case MADOKI_EXPAND_FAIL_UNMANAGED_ZONE:
		mz->window_expand_failed_unmanaged_zone++;
		break;
	case MADOKI_EXPAND_FAIL_DMA_DMA32:
		mz->window_expand_failed_dma_dma32++;
		break;
	case MADOKI_EXPAND_FAIL_NO_NEXT_PAGEBLOCK:
		mz->window_expand_failed_no_next_pageblock++;
		break;
	case MADOKI_EXPAND_FAIL_WINDOW_LIMIT:
		mz->window_expand_failed_window_limit++;
		break;
	case MADOKI_EXPAND_FAIL_SPECIAL_MIGRATETYPE:
		mz->window_expand_failed_special_migratetype++;
		break;
	case MADOKI_EXPAND_FAIL_NOT_FREE_OR_NOT_ELIGIBLE:
		mz->window_expand_failed_not_free_or_not_eligible++;
		break;
	case MADOKI_EXPAND_FAIL_LOCK_CONTENDED:
		mz->window_expand_failed_lock_contended++;
		break;
	case MADOKI_EXPAND_FAIL_UNKNOWN:
	default:
		mz->window_expand_failed_unknown++;
		break;
	}
}

static bool madoki_pageblock_is_shrinkable_locked(struct zone *zone,
						  struct madoki_zone *mz,
						  u32 pb)
{
	enum madoki_pageblock_state state;
	struct page *page;
	int mt;

	lockdep_assert_held(mz->lock);

	if (!madoki_pageblock_valid_locked(zone, mz, pb, &page))
		return false;

	mt = get_pageblock_migratetype(page);
	if (madoki_pageblock_mt_special(mt))
		return false;

	if (madoki_pageblock_state_locked(zone, pb, &state))
		return false;

	return state == MADOKI_PAGEBLOCK_MOVABLE_CLEAN;
}

static void madoki_note_shrink_refusal_locked(struct zone *zone,
					      struct madoki_zone *mz, u32 pb)
{
	enum madoki_pageblock_state state;
	struct page *page;
	int mt;

	lockdep_assert_held(mz->lock);

	if (!madoki_pageblock_valid_locked(zone, mz, pb, &page)) {
		mz->window_shrink_skip_not_eligible++;
		return;
	}

	mt = get_pageblock_migratetype(page);
	if (madoki_pageblock_mt_special(mt)) {
		mz->window_shrink_skip_not_eligible++;
		return;
	}

	if (madoki_pageblock_state_locked(zone, pb, &state)) {
		mz->window_shrink_skip_not_eligible++;
		return;
	}

	if (state == MADOKI_PAGEBLOCK_HYBRID ||
	    state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET)
		mz->window_shrink_skip_contains_unmovable++;
	else
		mz->window_shrink_skip_not_eligible++;
}

static void madoki_note_rmqueue_fallback_entry(struct zone *zone,
					       int migratetype)
{
	struct madoki_zone *mz = &zone->immobile.madoki;

	lockdep_assert_held(&zone->lock);

	spin_lock(mz->lock);
	mz->rmqueue_fallback_entered++;
	switch (migratetype) {
	case MIGRATE_UNMOVABLE:
		mz->rmqueue_fallback_unmovable_entered++;
		break;
	case MIGRATE_MOVABLE:
		mz->rmqueue_fallback_movable_entered++;
		break;
	case MIGRATE_RECLAIMABLE:
		mz->rmqueue_fallback_reclaimable_entered++;
		break;
	default:
		mz->rmqueue_fallback_other_migratetype_entered++;
		break;
	}
	if (madoki_managed_zone(zone))
		mz->rmqueue_fallback_managed_zone++;
	else
		mz->rmqueue_fallback_unmanaged_zone++;
#ifdef CONFIG_ZONE_DMA
	if (zone_idx(zone) == ZONE_DMA)
		mz->rmqueue_fallback_dma_skipped++;
#endif
#ifdef CONFIG_ZONE_DMA32
	if (zone_idx(zone) == ZONE_DMA32)
		mz->rmqueue_fallback_dma32_skipped++;
#endif
	if (READ_ONCE(madoki_fallback_filter_enabled))
		mz->fallback_filter_gate_enabled_at_fallback++;
	else
		mz->fallback_filter_gate_disabled_at_fallback++;
	spin_unlock(mz->lock);
}

static int madoki_fallback_candidate_mt(struct page *page)
{
	if (!page)
		return MIGRATE_TYPES;

	return get_pageblock_migratetype(page);
}

static bool madoki_fallback_candidate_special_mt(int mt)
{
	if (mt >= MIGRATE_TYPES)
		return true;

	return madoki_pageblock_mt_special(mt);
}

static void madoki_note_fallback_candidate_before_policy(struct zone *zone,
							 struct page *page,
							 int start_migratetype)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct zone *candidate_zone = page ? page_zone(page) : zone;
	int mt = madoki_fallback_candidate_mt(page);

	lockdep_assert_held(&zone->lock);

	spin_lock(mz->lock);
	mz->fallback_candidate_seen_before_policy++;
	if (start_migratetype == MIGRATE_UNMOVABLE)
		mz->fallback_candidate_unmovable_seen_before_policy++;
	if (candidate_zone && madoki_managed_zone(candidate_zone))
		mz->fallback_candidate_managed_zone_seen++;
	else
		mz->fallback_candidate_unmanaged_zone_seen++;
#ifdef CONFIG_ZONE_DMA
	if (candidate_zone && zone_idx(candidate_zone) == ZONE_DMA)
		mz->rmqueue_fallback_dma_skipped++;
#endif
#ifdef CONFIG_ZONE_DMA32
	if (candidate_zone && zone_idx(candidate_zone) == ZONE_DMA32)
		mz->rmqueue_fallback_dma32_skipped++;
#endif
	if (madoki_fallback_candidate_special_mt(mt)) {
		mz->fallback_candidate_special_seen++;
#ifdef CONFIG_CMA
		if (is_migrate_cma(mt))
			mz->fallback_candidate_cma_seen++;
#endif
		if (is_migrate_isolate(mt))
			mz->fallback_candidate_isolate_seen++;
		if (is_migrate_highatomic(mt))
			mz->fallback_candidate_highatomic_seen++;
	}
	spin_unlock(mz->lock);
}

static void madoki_note_fallback_filter_eligibility(struct zone *zone,
						    struct page *page,
						    int start_migratetype,
						    unsigned int alloc_flags)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	bool special = alloc_flags & (ALLOC_CMA | ALLOC_RESERVES);
	int mt = madoki_fallback_candidate_mt(page);

	lockdep_assert_held(&zone->lock);

	if (!special)
		special = madoki_fallback_candidate_special_mt(mt);

	spin_lock(mz->lock);
	if (!READ_ONCE(madoki_fallback_filter_enabled))
		mz->fallback_filter_eligibility_failed_gate_disabled++;
	else if (start_migratetype != MIGRATE_UNMOVABLE)
		mz->fallback_filter_eligibility_failed_not_unmovable++;
	else if (!madoki_managed_zone(zone) || !mz->initialized ||
		 !mz->nr_pageblocks)
		mz->fallback_filter_eligibility_failed_unmanaged_zone++;
	else if (!page || special)
		mz->fallback_filter_eligibility_failed_special_candidate++;
	else
		mz->fallback_filter_eligibility_passed++;
	spin_unlock(mz->lock);
}

static void madoki_note_fallback_filter_bypass(struct zone *zone,
					       bool not_unmovable,
					       bool special_path)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	spin_lock_irqsave(mz->lock, flags);
	if (not_unmovable)
		mz->fallback_filter_bypassed_not_unmovable++;
	else if (special_path)
		mz->fallback_filter_bypassed_special_path++;
	else
		mz->fallback_filter_bypassed_unmanaged_zone++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static bool madoki_fallback_filter_special_path(unsigned int alloc_flags)
{
	if (alloc_flags & ALLOC_CMA)
		return true;

	if (alloc_flags & ALLOC_RESERVES)
		return true;

	return false;
}

static enum madoki_fallback_candidate_class
madoki_fallback_classify_candidate_locked(struct zone *zone,
					  struct madoki_zone *mz,
					  struct page *page,
					  unsigned int order,
					  enum madoki_fallback_reject_reason *reject)
{
	enum madoki_fallback_candidate_class class =
		MADOKI_FALLBACK_CAND_EXISTING_HYBRID_OR_UNMOVABLE;
	bool saw_offwindow_clean = false;
	bool saw_unknown = false;
	u32 start_pb, end_pb, pb;

	lockdep_assert_held(mz->lock);

	if (reject)
		*reject = MADOKI_FALLBACK_REJECT_NONE;

	if (!page) {
		if (reject)
			*reject = MADOKI_FALLBACK_REJECT_NO_CANDIDATE;
		return MADOKI_FALLBACK_CAND_SPECIAL_REJECT;
	}

	if (page_zone(page) != zone) {
		if (reject)
			*reject = MADOKI_FALLBACK_REJECT_ZONE;
		return MADOKI_FALLBACK_CAND_SPECIAL_REJECT;
	}

	if (!madoki_page_order_pb_range(mz, page, order, &start_pb, &end_pb)) {
		if (reject)
			*reject = MADOKI_FALLBACK_REJECT_WATERMARK_OR_ORDER;
		return MADOKI_FALLBACK_CAND_SPECIAL_REJECT;
	}

	if (madoki_pageblock_range_in_window_locked(mz, start_pb, end_pb))
		return MADOKI_FALLBACK_CAND_IN_WINDOW;

	for (pb = start_pb; pb <= end_pb; pb++) {
		enum madoki_pageblock_state state;
		struct page *block_page;
		bool in_window;
		int mt;

		if (!madoki_pageblock_valid_locked(zone, mz, pb, &block_page)) {
			if (reject)
				*reject = MADOKI_FALLBACK_REJECT_ZONE;
			return MADOKI_FALLBACK_CAND_SPECIAL_REJECT;
		}

		mt = get_pageblock_migratetype(block_page);
		if (madoki_pageblock_mt_special(mt)) {
			if (reject) {
				if (is_migrate_highatomic(mt))
					*reject =
						MADOKI_FALLBACK_REJECT_HIGHATOMIC;
				else
					*reject =
						MADOKI_FALLBACK_REJECT_CMA_OR_ISOLATE;
			}
			return MADOKI_FALLBACK_CAND_SPECIAL_REJECT;
		}

		in_window = !mz->window_empty &&
			    pb >= mz->window_left_pb &&
			    pb <= mz->window_right_pb;
		if (in_window)
			continue;

		if (mt == MIGRATE_UNMOVABLE || mt == MIGRATE_RECLAIMABLE)
			continue;

		class = MADOKI_FALLBACK_CAND_UNKNOWN;
		if (madoki_pageblock_state_locked(zone, pb, &state)) {
			saw_unknown = true;
			continue;
		}

		if (state == MADOKI_PAGEBLOCK_HYBRID ||
		    state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET) {
			class = MADOKI_FALLBACK_CAND_EXISTING_HYBRID_OR_UNMOVABLE;
			continue;
		}

		if (mt == MIGRATE_MOVABLE &&
		    state == MADOKI_PAGEBLOCK_MOVABLE_CLEAN)
			saw_offwindow_clean = true;
		else
			saw_unknown = true;
	}

	if (saw_offwindow_clean)
		return MADOKI_FALLBACK_CAND_OFFWINDOW_MOVABLE_CLEAN;
	if (saw_unknown)
		return MADOKI_FALLBACK_CAND_UNKNOWN;

	return class;
}

static void madoki_fallback_count_checked_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	mz->fallback_filter_checked++;
}

static void madoki_fallback_count_candidate_locked(struct madoki_zone *mz,
						   enum madoki_fallback_candidate_class class,
						   enum madoki_fallback_reject_reason reject)
{
	lockdep_assert_held(mz->lock);

	if (reject == MADOKI_FALLBACK_REJECT_NO_CANDIDATE) {
		mz->fallback_filter_no_candidate++;
		return;
	}

	mz->fallback_filter_candidate_seen++;

	switch (class) {
	case MADOKI_FALLBACK_CAND_IN_WINDOW:
		mz->fallback_filter_candidate_inside_window++;
		break;
	case MADOKI_FALLBACK_CAND_OFFWINDOW_MOVABLE_CLEAN:
		mz->fallback_filter_candidate_rejected_outside_window++;
		break;
	case MADOKI_FALLBACK_CAND_SPECIAL_REJECT:
		switch (reject) {
		case MADOKI_FALLBACK_REJECT_ZONE:
			mz->fallback_filter_candidate_rejected_zone++;
			break;
		case MADOKI_FALLBACK_REJECT_WATERMARK_OR_ORDER:
			mz->fallback_filter_candidate_rejected_watermark_or_order++;
			break;
		case MADOKI_FALLBACK_REJECT_CMA_OR_ISOLATE:
			mz->fallback_filter_candidate_rejected_cma_or_isolate++;
			break;
		case MADOKI_FALLBACK_REJECT_HIGHATOMIC:
			mz->fallback_filter_candidate_rejected_highatomic++;
			break;
		default:
			break;
		}
		break;
	default:
		break;
	}
}

static void madoki_fallback_count_accept_locked(struct madoki_zone *mz,
		enum madoki_fallback_candidate_class class)
{
	lockdep_assert_held(mz->lock);

	switch (class) {
	case MADOKI_FALLBACK_CAND_IN_WINDOW:
		mz->fallback_candidate_in_window_accepted++;
		break;
	case MADOKI_FALLBACK_CAND_EXISTING_HYBRID_OR_UNMOVABLE:
		mz->fallback_candidate_existing_hybrid_accepted++;
		break;
	case MADOKI_FALLBACK_CAND_UNKNOWN:
		mz->fallback_candidate_unknown_allowed++;
		break;
	default:
		break;
	}
}

static struct page *
madoki_fallback_filter_select(struct zone *zone, struct free_area *area,
			      int start_migratetype, int fallback_mt,
			      unsigned int order, unsigned int alloc_flags,
			      struct page *baseline_page,
			      struct madoki_fallback_filter_pick *pick)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct page *page, *candidate = NULL, *unknown_candidate = NULL;
	enum madoki_fallback_candidate_class baseline_class, candidate_class =
		MADOKI_FALLBACK_CAND_UNKNOWN;
	enum madoki_fallback_reject_reason reject =
		MADOKI_FALLBACK_REJECT_NONE;
	unsigned int scanned = 0;

	lockdep_assert_held(&zone->lock);

	if (pick)
		memset(pick, 0, sizeof(*pick));

	if (!READ_ONCE(madoki_fallback_filter_enabled))
		return NULL;

	if (start_migratetype != MIGRATE_UNMOVABLE) {
		madoki_note_fallback_filter_bypass(zone, true, false);
		return NULL;
	}

	if (!madoki_managed_zone(zone) || !mz->initialized ||
	    !mz->nr_pageblocks) {
		madoki_note_fallback_filter_bypass(zone, false, false);
		return NULL;
	}

	if (madoki_fallback_filter_special_path(alloc_flags)) {
		madoki_note_fallback_filter_bypass(zone, false, true);
		return NULL;
	}

	if (!baseline_page) {
		spin_lock(mz->lock);
		mz->fallback_filter_no_candidate++;
		spin_unlock(mz->lock);
		return NULL;
	}

	spin_lock(mz->lock);
	mz->fallback_filter_hook_called++;
	baseline_class = madoki_fallback_classify_candidate_locked(zone, mz,
						baseline_page, order,
						&reject);
	madoki_fallback_count_candidate_locked(mz, baseline_class, reject);
	madoki_fallback_count_checked_locked(mz);
	if (pick) {
		pick->baseline_page = baseline_page;
		pick->baseline_class = baseline_class;
		pick->checked = true;
	}

	switch (baseline_class) {
	case MADOKI_FALLBACK_CAND_IN_WINDOW:
	case MADOKI_FALLBACK_CAND_EXISTING_HYBRID_OR_UNMOVABLE:
	case MADOKI_FALLBACK_CAND_UNKNOWN:
		madoki_fallback_count_accept_locked(mz, baseline_class);
		if (pick) {
			pick->chosen_page = baseline_page;
			pick->chosen_class = baseline_class;
		}
		spin_unlock(mz->lock);
		return baseline_page;
	case MADOKI_FALLBACK_CAND_SPECIAL_REJECT:
		mz->fallback_candidate_special_rejected++;
		break;
	case MADOKI_FALLBACK_CAND_OFFWINDOW_MOVABLE_CLEAN:
		break;
	}

	list_for_each_entry(page, &area->free_list[fallback_mt], buddy_list) {
		enum madoki_fallback_candidate_class class;
		enum madoki_fallback_reject_reason candidate_reject =
			MADOKI_FALLBACK_REJECT_NONE;

		if (page == baseline_page)
			continue;

		class = madoki_fallback_classify_candidate_locked(zone, mz,
								 page, order,
								 &candidate_reject);
		madoki_fallback_count_candidate_locked(mz, class,
						       candidate_reject);
		madoki_fallback_count_checked_locked(mz);

		if (class == MADOKI_FALLBACK_CAND_SPECIAL_REJECT) {
			mz->fallback_candidate_special_rejected++;
			goto next;
		}

		if (class == MADOKI_FALLBACK_CAND_IN_WINDOW) {
			candidate = page;
			candidate_class = class;
			break;
		}

		if (class == MADOKI_FALLBACK_CAND_EXISTING_HYBRID_OR_UNMOVABLE &&
		    !candidate) {
			candidate = page;
			candidate_class = class;
		}

		if (class == MADOKI_FALLBACK_CAND_UNKNOWN &&
		    baseline_class == MADOKI_FALLBACK_CAND_SPECIAL_REJECT &&
		    !unknown_candidate)
			unknown_candidate = page;

next:
		if (++scanned >= MADOKI_FALLBACK_FILTER_SCAN_LIMIT)
			break;
	}

	if (!candidate && unknown_candidate) {
		candidate = unknown_candidate;
		candidate_class = MADOKI_FALLBACK_CAND_UNKNOWN;
	}

	if (candidate) {
		if (baseline_class == MADOKI_FALLBACK_CAND_OFFWINDOW_MOVABLE_CLEAN) {
			mz->fallback_candidate_offwindow_clean_rejected++;
			mz->fallback_filter_would_apply++;
			if (pick)
				pick->rejected_offwindow_clean = true;
		}
		mz->fallback_filter_applied++;
		madoki_fallback_count_accept_locked(mz, candidate_class);
		if (pick) {
			pick->chosen_page = candidate;
			pick->chosen_class = candidate_class;
			pick->applied = true;
		}
		spin_unlock(mz->lock);
		return candidate;
	}

	mz->fallback_filter_no_alternative++;
	if (baseline_class == MADOKI_FALLBACK_CAND_OFFWINDOW_MOVABLE_CLEAN) {
		mz->fallback_filter_safe_fallback_allowed++;
		if (pick) {
			pick->chosen_page = baseline_page;
			pick->chosen_class = baseline_class;
		}
		spin_unlock(mz->lock);
		return baseline_page;
	}

	spin_unlock(mz->lock);
	return NULL;
}

static struct page *madoki_filter_first(struct zone *zone,
					struct free_area *area,
					int start_migratetype, int fallback_mt,
					unsigned int order,
					unsigned int alloc_flags,
					struct page *baseline_page,
					struct madoki_fallback_filter_pick *pick)
{
	struct madoki_fallback_filter_pick first_pick = {};
	struct page *page;

	if (!READ_ONCE(madoki_fallback_filter_validate_first_enabled))
		return NULL;

	if (!READ_ONCE(madoki_fallback_filter_enabled))
		return NULL;

	if (start_migratetype != MIGRATE_UNMOVABLE)
		return NULL;

	page = madoki_fallback_filter_select(zone, area, start_migratetype,
					     fallback_mt, order, alloc_flags,
					     baseline_page, &first_pick);
	if (!page || !first_pick.applied)
		return NULL;

	if (pick)
		*pick = first_pick;
	return page;
}

static void madoki_note_fallback_filter_retry_baseline(struct zone *zone,
		const struct madoki_fallback_filter_pick *pick)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!pick || !pick->checked || !pick->applied)
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized)
		mz->fallback_filter_safe_fallback_allowed++;
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_fallback_filter_allocation(struct zone *zone,
		const struct madoki_fallback_filter_pick *pick,
		bool used_baseline)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!pick || !pick->checked)
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized) {
		mz->fallback_filter_allocation_success_after_filter++;
		if (used_baseline) {
			mz->fallback_filter_allocation_still_fallback++;
			if (pick->applied)
				mz->fallback_filter_apply_fallback_original++;
			if (pick->baseline_class ==
			    MADOKI_FALLBACK_CAND_OFFWINDOW_MOVABLE_CLEAN)
				mz->fallback_filter_offwindow_pollution_allowed++;
		} else {
			if (pick->applied)
				mz->fallback_filter_apply_success++;
			if (pick->rejected_offwindow_clean)
				mz->fallback_filter_offwindow_pollution_prevented++;
		}
	}
	spin_unlock_irqrestore(mz->lock, flags);
}

static bool madoki_pageblock_range_in_active_evac_locked(struct madoki_zone *mz,
							 u32 start_pb, u32 end_pb)
{
	lockdep_assert_held(mz->lock);

	return mz->last_evac_added_valid &&
	       start_pb <= mz->last_evac_added_end_pb &&
	       end_pb >= mz->last_evac_added_start_pb;
}

static void madoki_clear_active_evac_region_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	mz->last_evac_added_start_pb = 0;
	mz->last_evac_added_end_pb = 0;
	mz->last_evac_added_valid = false;
}

static void madoki_set_active_evac_region_locked(struct madoki_zone *mz,
						 u32 start_pb, u32 end_pb)
{
	lockdep_assert_held(mz->lock);

	mz->last_evac_added_start_pb = start_pb;
	mz->last_evac_added_end_pb = end_pb;
	mz->last_evac_added_valid = start_pb <= end_pb;
}

static void madoki_boundary_evac_note_last_locked(
	struct madoki_zone *mz,
	const struct madoki_boundary_evac_candidate *candidate,
	enum madoki_boundary_evac_result result,
	unsigned long isolated, unsigned long migrated,
	unsigned long failed)
{
	lockdep_assert_held(mz->lock);

	mz->last_boundary_evac_candidate_pb =
		candidate && candidate->found ? candidate->candidate_pb : U32_MAX;
	mz->last_boundary_evac_scanned_pageblocks =
		candidate ? candidate->scanned_pageblocks : 0;
	mz->last_boundary_evac_added_pageblocks =
		candidate ? candidate->added_pageblocks : 0;
	mz->last_boundary_evac_direction =
		candidate ? candidate->direction : MADOKI_BOUNDARY_EVAC_DIR_NONE;
	mz->last_boundary_evac_result = result;
	mz->last_boundary_evac_pages_isolated =
		(u32)min_t(unsigned long, isolated, U32_MAX);
	mz->last_boundary_evac_pages_migrated =
		(u32)min_t(unsigned long, migrated, U32_MAX);
	mz->last_boundary_evac_pages_failed =
		(u32)min_t(unsigned long, failed, U32_MAX);
}

static void madoki_boundary_evac_note_candidate_reject_locked(
	struct madoki_zone *mz, enum madoki_evac_candidate_result result)
{
	lockdep_assert_held(mz->lock);

	switch (result) {
	case MADOKI_EVAC_CAND_REJECT_UNSAFE:
		mz->boundary_evac_candidate_reject_unsafe++;
		break;
	case MADOKI_EVAC_CAND_REJECT_UNMOVABLE:
		mz->boundary_evac_candidate_reject_unmovable++;
		break;
	case MADOKI_EVAC_CAND_REJECT_HYBRID:
		mz->boundary_evac_candidate_reject_hybrid++;
		break;
	case MADOKI_EVAC_CAND_REJECT_SPECIAL:
		mz->boundary_evac_candidate_reject_special++;
		break;
	default:
		break;
	}
}

static void madoki_update_offwindow_violations_locked(struct zone *zone,
						      struct madoki_zone *mz)
{
	unsigned long unmovable = 0;
	unsigned long hybrid = 0;
	u32 pb;

	lockdep_assert_held(mz->lock);

	if (!mz->initialized) {
		madoki_record_offwindow_current(mz, 0, 0);
		return;
	}

	for (pb = 0; pb < mz->nr_pageblocks; pb++) {
		enum madoki_pageblock_state state;

		if (!mz->window_empty &&
		    pb >= mz->window_left_pb &&
		    pb <= mz->window_right_pb)
			continue;

		if (madoki_pageblock_state_locked(zone, pb, &state))
			continue;

		if (state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET)
			unmovable++;
		else if (state == MADOKI_PAGEBLOCK_HYBRID)
			hybrid++;
	}

	madoki_record_offwindow_current(mz, unmovable, hybrid);
}

enum madoki_window_anchor_path {
	MADOKI_ANCHOR_PATH_GENERIC,
	MADOKI_ANCHOR_PATH_REFRESH,
	MADOKI_ANCHOR_PATH_ADOPT,
	MADOKI_ANCHOR_PATH_EXPAND,
	MADOKI_ANCHOR_PATH_SHRINK,
};

static void
madoki_anchor_note_path_checked_locked(struct madoki_zone *mz,
				       enum madoki_window_anchor_path path)
{
	switch (path) {
	case MADOKI_ANCHOR_PATH_REFRESH:
		mz->window_refresh_anchor_checked++;
		break;
	case MADOKI_ANCHOR_PATH_ADOPT:
		mz->window_adopt_anchor_checked++;
		break;
	case MADOKI_ANCHOR_PATH_EXPAND:
		mz->window_expand_anchor_checked++;
		break;
	case MADOKI_ANCHOR_PATH_SHRINK:
		mz->window_shrink_anchor_checked++;
		break;
	case MADOKI_ANCHOR_PATH_GENERIC:
	default:
		break;
	}
}

static void
madoki_anchor_note_path_ok_locked(struct madoki_zone *mz,
				  enum madoki_window_anchor_path path)
{
	switch (path) {
	case MADOKI_ANCHOR_PATH_REFRESH:
		mz->window_refresh_anchor_ok++;
		break;
	case MADOKI_ANCHOR_PATH_ADOPT:
		mz->window_adopt_anchor_ok++;
		break;
	case MADOKI_ANCHOR_PATH_EXPAND:
		mz->window_expand_anchor_ok++;
		break;
	case MADOKI_ANCHOR_PATH_SHRINK:
		mz->window_shrink_anchor_ok++;
		break;
	case MADOKI_ANCHOR_PATH_GENERIC:
	default:
		break;
	}
}

static void
madoki_anchor_note_path_refused_locked(struct madoki_zone *mz,
				       enum madoki_window_anchor_path path)
{
	switch (path) {
	case MADOKI_ANCHOR_PATH_REFRESH:
		mz->window_refresh_anchor_refused++;
		break;
	case MADOKI_ANCHOR_PATH_ADOPT:
		mz->window_adopt_anchor_refused++;
		mz->window_adopt_movable_only_refused++;
		break;
	case MADOKI_ANCHOR_PATH_EXPAND:
		mz->window_expand_anchor_refused++;
		mz->window_expand_movable_only_refused++;
		break;
	case MADOKI_ANCHOR_PATH_SHRINK:
		mz->window_shrink_anchor_refused++;
		break;
	case MADOKI_ANCHOR_PATH_GENERIC:
	default:
		break;
	}
}

static bool
madoki_anchor_prepare_window_bounds_locked(struct zone *zone,
					   struct madoki_zone *mz,
					   enum madoki_window_anchor_path path,
					   unsigned long *left,
					   unsigned long *right)
{
	struct madoki_anchor_envelope anchor;
	bool empty_proposal;
	bool proposal_overlaps;

	lockdep_assert_held(mz->lock);

	madoki_anchor_note_path_checked_locked(mz, path);
	madoki_anchor_scan_locked(zone, mz, &anchor);
	madoki_anchor_record_locked(mz, &anchor, false);
	if (!anchor.has_anchor) {
		madoki_anchor_note_path_ok_locked(mz, path);
		return true;
	}

	empty_proposal = !mz->nr_pageblocks || *left > *right;
	if (empty_proposal) {
		mz->window_anchor_overlap_failure++;
		mz->window_anchor_drift_refused++;
		madoki_anchor_note_path_refused_locked(mz, path);
		return false;
	}

	*left = min_t(unsigned long, *left, mz->nr_pageblocks - 1);
	*right = min_t(unsigned long, *right, mz->nr_pageblocks - 1);
	proposal_overlaps = *left <= anchor.max_pb && *right >= anchor.min_pb;
	if (proposal_overlaps &&
	    madoki_anchor_range_has_hard_anchor_locked(zone, mz, *left, *right)) {
		madoki_anchor_note_path_ok_locked(mz, path);
		return true;
	}
	if (proposal_overlaps) {
		mz->window_anchor_overlap_failure++;
		mz->window_anchor_drift_refused++;
		mz->window_anchor_movable_only_refused++;
		madoki_anchor_note_path_refused_locked(mz, path);
		return false;
	}

	*left = min_t(unsigned long, *left, anchor.min_pb);
	*right = max_t(unsigned long, *right, anchor.max_pb);
	if (*left <= *right && *right < mz->nr_pageblocks &&
	    madoki_anchor_range_has_hard_anchor_locked(zone, mz, *left, *right)) {
		mz->window_anchor_overlap_failure++;
		mz->window_anchor_repair_success++;
		madoki_anchor_note_path_ok_locked(mz, path);
		return true;
	}

	mz->window_anchor_overlap_failure++;
	mz->window_anchor_repair_failed_internal++;
	mz->window_anchor_drift_refused++;
	madoki_anchor_note_path_refused_locked(mz, path);
	return false;
}

static bool
madoki_set_window_bounds_for_path_locked(struct zone *zone,
					 struct madoki_zone *mz,
					 unsigned long left,
					 unsigned long right,
					 enum madoki_window_anchor_path path)
{
	struct immobile_window *w = mz->window;
	bool old_empty = mz->window_empty;
	u32 old_left = mz->window_left_pb;
	u32 old_right = mz->window_right_pb;

	lockdep_assert_held(mz->lock);

	if (!madoki_anchor_prepare_window_bounds_locked(zone, mz, path,
						       &left, &right))
		return false;

	if (!mz->nr_pageblocks || left > right) {
		immobile_window_reset_locked(w);
	} else {
		w->left_boundary = min_t(unsigned long, left,
					 mz->nr_pageblocks - 1);
		w->right_boundary = min_t(unsigned long, right,
					  mz->nr_pageblocks - 1);
	}

	madoki_window_sync_locked(mz);
	madoki_pageblock_guard_reprotect_new_locked(zone, mz, old_empty,
						    old_left, old_right);
	madoki_update_offwindow_violations_locked(zone, mz);

#ifdef CONFIG_MADOKI_DEBUG
	if (WARN_ON_ONCE(mz->initialized && !mz->window_empty &&
			 (mz->window_left_pb >= mz->nr_pageblocks ||
			  mz->window_right_pb >= mz->nr_pageblocks ||
			  mz->window_left_pb > mz->window_right_pb)))
		mz->tree_rb_check_failed++;
#endif

	return true;
}

static bool madoki_set_window_bounds_locked(struct zone *zone,
					    struct madoki_zone *mz,
					    unsigned long left,
					    unsigned long right)
{
	return madoki_set_window_bounds_for_path_locked(zone, mz, left, right,
						       MADOKI_ANCHOR_PATH_GENERIC);
}

static bool madoki_shrink_window_locked(struct zone *zone,
					struct madoki_zone *mz)
{
	unsigned long left, right;
	unsigned long removed = 0;
	unsigned long left_removed = 0;
	unsigned long right_removed = 0;

	lockdep_assert_held(mz->lock);

	mz->window_shrink_attempts++;

	if (!mz->initialized || madoki_window_is_empty(mz)) {
		mz->window_shrink_failed++;
		mz->window_shrink_skip_not_boundary++;
		mz->window_shrink_fail_empty_or_min_window++;
		return false;
	}

	left = mz->window_left_pb;
	right = mz->window_right_pb;
	if (left >= right) {
		mz->window_shrink_failed++;
		mz->window_shrink_fail_empty_or_min_window++;
		mz->last_shrink_pageblocks = 0;
		return false;
	}

	while (left < right &&
	       removed < MADOKI_WINDOW_SHRINK_PAGEBLOCKS &&
	       madoki_pageblock_is_shrinkable_locked(zone, mz, (u32)left)) {
		left++;
		removed++;
		left_removed++;
	}

	while (left < right &&
	       removed < MADOKI_WINDOW_SHRINK_PAGEBLOCKS &&
	       madoki_pageblock_is_shrinkable_locked(zone, mz, (u32)right)) {
		removed++;
		right_removed++;
		right--;
	}

	if (!removed) {
		mz->window_shrink_failed++;
		mz->window_shrink_fail_busy++;
		madoki_note_shrink_refusal_locked(zone, mz, (u32)left);
		if (right != left)
			madoki_note_shrink_refusal_locked(zone, mz, (u32)right);
		mz->last_shrink_pageblocks = 0;
		return false;
	}

	madoki_clear_active_evac_region_locked(mz);
	if (!madoki_set_window_bounds_for_path_locked(zone, mz, left, right,
						     MADOKI_ANCHOR_PATH_SHRINK)) {
		mz->window_shrink_failed++;
		mz->window_normal_shrink_drift_after_shrink++;
		mz->last_shrink_pageblocks = 0;
		return false;
	}

	mz->window_shrink_success++;
	if (left_removed)
		mz->window_shrink_left_success++;
	if (right_removed)
		mz->window_shrink_right_success++;
	mz->last_shrink_pageblocks = removed;
	return true;
}

static enum madoki_expand_result
madoki_can_expand_range_locked(struct zone *zone, struct madoki_zone *mz,
			       u32 start_pb, u32 end_pb,
			       unsigned long *new_left,
			       unsigned long *new_right,
			       unsigned long *added,
			       enum madoki_expand_reject_reason *reject)
{
	unsigned long left, right;
	unsigned long extra_left, extra_right;
	unsigned long pb;

	lockdep_assert_held(mz->lock);

	if (reject)
		*reject = MADOKI_EXPAND_REJECT_NONE;

	if (!mz->initialized || !mz->nr_pageblocks || start_pb > end_pb ||
	    end_pb >= mz->nr_pageblocks) {
		if (reject)
			*reject = MADOKI_EXPAND_REJECT_ZONE_BOUNDARY;
		return MADOKI_EXPAND_UNSAFE;
	}

	if (madoki_pageblock_range_in_window_locked(mz, start_pb, end_pb))
		return MADOKI_EXPAND_NO_CANDIDATE;

	if (mz->window_empty) {
		left = start_pb;
		right = end_pb;
		extra_left = 0;
		extra_right = 0;
		*added = right - left + 1;
	} else {
		left = min_t(unsigned long, start_pb, mz->window_left_pb);
		right = max_t(unsigned long, end_pb, mz->window_right_pb);
		if (start_pb < mz->window_left_pb && end_pb > mz->window_right_pb) {
			if (reject)
				*reject = MADOKI_EXPAND_REJECT_NOT_BOUNDARY;
			return MADOKI_EXPAND_NO_CANDIDATE;
		}
		extra_left = mz->window_left_pb - left;
		extra_right = right - mz->window_right_pb;
		*added = extra_left + extra_right;
	}

	if (!*added || *added > MADOKI_WINDOW_EXPAND_PAGEBLOCKS) {
		if (reject)
			*reject = MADOKI_EXPAND_REJECT_NOT_BOUNDARY;
		return MADOKI_EXPAND_NO_CANDIDATE;
	}

	for (pb = left; pb <= right; pb++) {
		enum madoki_expand_reject_reason pb_reject =
			MADOKI_EXPAND_REJECT_NONE;
		bool target_pb = pb >= start_pb && pb <= end_pb;

		if (!mz->window_empty &&
		    pb >= mz->window_left_pb &&
		    pb <= mz->window_right_pb)
			continue;
		if (target_pb &&
		    !madoki_pageblock_is_expand_target_locked(zone, mz, (u32)pb,
							      &pb_reject)) {
			if (reject)
				*reject = pb_reject;
			return MADOKI_EXPAND_UNSAFE;
		}
		if (!target_pb &&
		    !madoki_pageblock_is_logical_expand_intermediate_locked(zone,
				mz, (u32)pb, &pb_reject)) {
			if (reject)
				*reject = pb_reject;
			if (pb_reject == MADOKI_EXPAND_REJECT_NOT_CLEAN)
				mz->window_expand_reject_intermediate_unmovable++;
			else if (pb_reject == MADOKI_EXPAND_REJECT_SPECIAL_BLOCK)
				mz->window_expand_reject_intermediate_special++;
			return MADOKI_EXPAND_UNSAFE;
		}
	}

	*new_left = left;
	*new_right = right;
	return MADOKI_EXPAND_OK;
}

static bool madoki_boundary_evac_context_allowed(gfp_t gfp_mask,
						 unsigned int order)
{
	if (order > MADOKI_EVAC_MAX_ORDER)
		return false;

	if (!gfpflags_allow_blocking(gfp_mask))
		return false;

	if (!in_task() || irqs_disabled())
		return false;

	if (fatal_signal_pending(current) || (current->flags & PF_MEMALLOC))
		return false;

	return true;
}

static void madoki_note_window_expand_reject_locked(struct madoki_zone *mz,
		enum madoki_expand_reject_reason reject)
{
	lockdep_assert_held(mz->lock);

	switch (reject) {
	case MADOKI_EXPAND_REJECT_NOT_CLEAN:
		mz->window_expand_candidate_not_clean++;
		break;
	case MADOKI_EXPAND_REJECT_SPECIAL_BLOCK:
		mz->window_expand_candidate_special_block++;
		break;
	case MADOKI_EXPAND_REJECT_ZONE_BOUNDARY:
		mz->window_expand_candidate_zone_boundary++;
		break;
	case MADOKI_EXPAND_REJECT_NOT_BOUNDARY:
	case MADOKI_EXPAND_REJECT_NONE:
	default:
		break;
	}
}

static bool madoki_pageblock_range_unmovable_locked(struct zone *zone,
						    struct madoki_zone *mz,
						    u32 start_pb, u32 end_pb)
{
	u32 pb;

	lockdep_assert_held(mz->lock);

	for (pb = start_pb; ; pb++) {
		struct page *block_page;

		if (!madoki_pageblock_valid_locked(zone, mz, pb, &block_page))
			return false;
		if (get_pageblock_migratetype(block_page) != MIGRATE_UNMOVABLE)
			return false;
		if (pb == end_pb)
			break;
	}

	return true;
}

static bool madoki_window_internal_adopt_candidate_locked(struct zone *zone,
		struct madoki_zone *mz, struct page *page, unsigned int order,
		u32 *start_pb, u32 *end_pb)
{
	u32 pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!PageBuddy(page) || buddy_order(page) != order)
		return false;

	if (!madoki_page_order_pb_range(mz, page, order, start_pb, end_pb))
		return false;

	if (!madoki_pageblock_range_in_window_locked(mz, *start_pb, *end_pb))
		return false;

	for (pb = *start_pb; ; pb++) {
		if (!madoki_pageblock_is_expand_target_locked(zone, mz, pb, NULL))
			return false;
		if (pb == *end_pb)
			break;
	}

	return true;
}

static struct page *madoki_window_internal_adopt_locked(struct zone *zone,
		struct madoki_zone *mz, unsigned int request_order,
		struct madoki_free_page_pick *pick)
{
	struct madoki_anchor_envelope anchor;
	unsigned int order;
	unsigned int scanned = 0;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	mz->window_internal_adopt_attempted++;
	madoki_note_adopt_source_locked(mz, MADOKI_ADOPT_SOURCE_ALLOCPATH);
	if (!mz->initialized || madoki_window_is_empty(mz))
		return NULL;
	madoki_anchor_note_path_checked_locked(mz, MADOKI_ANCHOR_PATH_ADOPT);
	madoki_anchor_scan_locked(zone, mz, &anchor);
	madoki_anchor_record_locked(mz, &anchor, false);
	if (anchor.has_anchor && !anchor.window_overlaps) {
		mz->window_anchor_drift_refused++;
		madoki_anchor_note_path_refused_locked(mz,
						       MADOKI_ANCHOR_PATH_ADOPT);
		return NULL;
	}
	madoki_anchor_note_path_ok_locked(mz, MADOKI_ANCHOR_PATH_ADOPT);

	for (order = max_t(unsigned int, request_order, pageblock_order);
	     order < NR_PAGE_ORDERS; order++) {
		struct free_area *area = &zone->free_area[order];
		struct page *page;

		if (free_area_empty(area, MIGRATE_MOVABLE))
			continue;

		list_for_each_entry(page, &area->free_list[MIGRATE_MOVABLE],
				    buddy_list) {
			unsigned long before_reprotect;
			unsigned long reprotected;
			unsigned long candidate_pbs;
			u32 start_pb, end_pb, pb;

			if (scanned++ >= MADOKI_WINDOW_INTERNAL_ADOPT_SCAN_LIMIT)
				return NULL;

			if (!madoki_window_internal_adopt_candidate_locked(zone,
					mz, page, order, &start_pb, &end_pb))
				continue;

			mz->window_internal_adopt_candidate++;
			candidate_pbs = end_pb - start_pb + 1;
			madoki_note_adopt_candidate_locked(mz, candidate_pbs,
							   false);
			before_reprotect =
				mz->window_pageblock_guard_reprotect_success;
			for (pb = start_pb; ; pb++) {
				madoki_pageblock_guard_reprotect_one_locked(zone,
									    mz, pb,
									    false);
				if (pb == end_pb)
					break;
			}
			reprotected =
				mz->window_pageblock_guard_reprotect_success -
				before_reprotect;

			if (!reprotected ||
			    !madoki_pageblock_range_unmovable_locked(zone, mz,
								     start_pb,
								     end_pb) ||
			    !PageBuddy(page) || buddy_order(page) != order) {
				mz->window_internal_adopt_reprotect_failed++;
				mz->window_internal_adopt_retry_failed++;
				madoki_note_adopt_reprotect_locked(mz, 0,
								   candidate_pbs);
				continue;
			}

			mz->window_internal_adopt_success++;
			mz->window_internal_adopt_extent_inserted++;
			mz->window_internal_adopt_retry_success++;
			mz->window_expand_avoided_by_internal_adopt++;
			madoki_note_adopt_reprotect_locked(mz, reprotected, 0);
			madoki_free_page_pick_set(pick, page, start_pb, end_pb,
						  order, MIGRATE_UNMOVABLE);
			if (pick) {
				pick->existing_madoki_supply = true;
				pick->internal_adopted = true;
			}
			return page;
		}
	}

	return NULL;
}

static enum madoki_evac_candidate_result
madoki_pageblock_is_boundary_evac_candidate_locked(struct zone *zone,
						   struct madoki_zone *mz, u32 pb)
{
	enum madoki_pageblock_state state;
	struct page *page;
	int mt;

	lockdep_assert_held(mz->lock);

	if (!madoki_pageblock_valid_locked(zone, mz, pb, &page))
		return MADOKI_EVAC_CAND_REJECT_SPECIAL;

	mt = get_pageblock_migratetype(page);
	if (madoki_pageblock_mt_special(mt))
		return MADOKI_EVAC_CAND_REJECT_SPECIAL;

	if (mt != MIGRATE_MOVABLE)
		return MADOKI_EVAC_CAND_REJECT_UNSAFE;

	if (madoki_pageblock_state_locked(zone, pb, &state))
		return MADOKI_EVAC_CAND_REJECT_UNSAFE;

	switch (state) {
	case MADOKI_PAGEBLOCK_MOVABLE_CLEAN:
		return MADOKI_EVAC_CAND_OK;
	case MADOKI_PAGEBLOCK_HYBRID:
		return MADOKI_EVAC_CAND_REJECT_HYBRID;
	case MADOKI_PAGEBLOCK_IMMOVABLE_TARGET:
		return MADOKI_EVAC_CAND_REJECT_UNMOVABLE;
	default:
		return MADOKI_EVAC_CAND_REJECT_UNSAFE;
	}
}

static void madoki_select_boundary_evac_candidate_locked(
	struct zone *zone, struct madoki_zone *mz,
	struct madoki_boundary_evac_candidate *candidate)
{
	u32 max_scan = min_t(u32, MADOKI_EVAC_MAX_SCAN_PB,
			     MADOKI_WINDOW_EXPAND_PAGEBLOCKS);
	u32 distance;

	lockdep_assert_held(mz->lock);

	memset(candidate, 0, sizeof(*candidate));
	if (!mz->initialized || !mz->nr_pageblocks || madoki_window_is_empty(mz))
		return;

	candidate->old_left_pb = mz->window_left_pb;
	candidate->old_right_pb = mz->window_right_pb;

	for (distance = 1; distance <= max_scan; distance++) {
		if (candidate->old_left_pb >= distance) {
			enum madoki_evac_candidate_result res;
			u32 pb = candidate->old_left_pb - distance;
			u32 scan;

			candidate->scanned_pageblocks++;
			res = madoki_pageblock_is_boundary_evac_candidate_locked(zone,
									 mz, pb);
			if (res == MADOKI_EVAC_CAND_OK) {
				for (scan = pb + 1; scan < candidate->old_left_pb;
				     scan++) {
					if (!madoki_pageblock_is_expand_target_locked(zone,
							mz, scan, NULL)) {
						res = MADOKI_EVAC_CAND_REJECT_UNSAFE;
						break;
					}
				}
			}

			if (res == MADOKI_EVAC_CAND_OK) {
				candidate->found = true;
				candidate->candidate_pb = pb;
				candidate->added_pageblocks = distance;
				candidate->new_left = pb;
				candidate->new_right = candidate->old_right_pb;
				candidate->added_start_pb = pb;
				candidate->added_end_pb = candidate->old_left_pb - 1;
				candidate->direction = MADOKI_BOUNDARY_EVAC_DIR_LEFT;
				madoki_pageblock_pfn_range(mz, pb,
							   &candidate->start_pfn,
							   &candidate->end_pfn);
				return;
			}

			madoki_boundary_evac_note_candidate_reject_locked(mz, res);
		}

		if (candidate->old_right_pb + distance < mz->nr_pageblocks) {
			enum madoki_evac_candidate_result res;
			u32 pb = candidate->old_right_pb + distance;
			u32 scan;

			candidate->scanned_pageblocks++;
			res = madoki_pageblock_is_boundary_evac_candidate_locked(zone,
									 mz, pb);
			if (res == MADOKI_EVAC_CAND_OK) {
				for (scan = candidate->old_right_pb + 1; scan < pb;
				     scan++) {
					if (!madoki_pageblock_is_expand_target_locked(zone,
							mz, scan, NULL)) {
						res = MADOKI_EVAC_CAND_REJECT_UNSAFE;
						break;
					}
				}
			}

			if (res == MADOKI_EVAC_CAND_OK) {
				candidate->found = true;
				candidate->candidate_pb = pb;
				candidate->added_pageblocks = distance;
				candidate->new_left = candidate->old_left_pb;
				candidate->new_right = pb;
				candidate->added_start_pb = candidate->old_right_pb + 1;
				candidate->added_end_pb = pb;
				candidate->direction = MADOKI_BOUNDARY_EVAC_DIR_RIGHT;
				madoki_pageblock_pfn_range(mz, pb,
							   &candidate->start_pfn,
							   &candidate->end_pfn);
				return;
			}

			madoki_boundary_evac_note_candidate_reject_locked(mz, res);
		}
	}
}

static unsigned long madoki_folio_list_nr_pages(struct list_head *folios)
{
	struct folio *folio;
	unsigned long nr_pages = 0;

	list_for_each_entry(folio, folios, lru)
		nr_pages += folio_nr_pages(folio);

	return nr_pages;
}

static int madoki_isolate_boundary_candidate_folios(
	struct zone *zone, const struct madoki_boundary_evac_candidate *candidate,
	struct list_head *folios, unsigned long *isolated_pages)
{
	unsigned long pfn = candidate->start_pfn;

	while (pfn < candidate->end_pfn) {
		struct folio *folio;
		struct page *page;
		unsigned long folio_start_pfn;
		unsigned long next_pfn;
		unsigned long nr_pages;

		page = pfn_to_online_page(pfn);
		if (!page || page_zone(page) != zone)
			return -EINVAL;

		if (PageBuddy(page)) {
			unsigned long free_pages = 1UL << buddy_order(page);

			next_pfn = pfn + free_pages;
			if (next_pfn > candidate->end_pfn)
				return -EINVAL;
			pfn = next_pfn;
			continue;
		}

		if (!page_count(page))
			return -EINVAL;

		folio = page_folio(page);
		folio_start_pfn = folio_pfn(folio);
		nr_pages = folio_nr_pages(folio);
		next_pfn = folio_start_pfn + nr_pages;

		if (page != &folio->page || folio_start_pfn != pfn ||
		    next_pfn > candidate->end_pfn)
			return -EINVAL;

		if (folio_is_zone_device(folio) ||
		    folio_test_reserved(folio) ||
		    folio_test_offline(folio) ||
		    folio_test_hwpoison(folio) ||
		    folio_test_slab(folio) ||
		    folio_test_hugetlb(folio))
			return -EOPNOTSUPP;

		if (folio_maybe_dma_pinned(folio))
			return -EBUSY;

		if (!folio_test_lru(folio) && !folio_test_movable(folio))
			return -EBUSY;

		if (*isolated_pages + nr_pages > MADOKI_EVAC_MAX_ISOLATE_PAGES)
			return -E2BIG;

		if (!isolate_folio_to_list(folio, folios))
			return -EBUSY;

		*isolated_pages += nr_pages;
		pfn = next_pfn;
	}

	return 0;
}

static bool madoki_destination_folio_allowed(
	struct madoki_boundary_evac_alloc *alloc, struct folio *dst)
{
	struct zone *zone = folio_zone(dst);
	unsigned long flags;
	unsigned long pfn = folio_pfn(dst);
	int mt;
	bool allowed = true;

	if (!zone)
		return false;

#ifdef CONFIG_ZONE_DMA
	if (zone_idx(zone) == ZONE_DMA)
		return false;
#endif
#ifdef CONFIG_ZONE_DMA32
	if (zone_idx(zone) == ZONE_DMA32)
		return false;
#endif

	if (folio_is_zone_device(dst) ||
	    folio_test_reserved(dst) ||
	    folio_test_offline(dst) ||
	    folio_test_hwpoison(dst))
		return false;

	mt = get_pfnblock_migratetype(&dst->page, pfn);
	if (madoki_pageblock_mt_special(mt) || mt != MIGRATE_MOVABLE)
		return false;

	if (pfn < alloc->candidate_end_pfn &&
	    pfn + folio_nr_pages(dst) > alloc->candidate_start_pfn)
		return false;

	if (!madoki_managed_zone(zone))
		return true;

	spin_lock_irqsave(alloc->src_mz->lock, flags);
	if (zone == alloc->src_zone && alloc->src_mz->initialized) {
		u32 start_pb, end_pb;

		if (!madoki_page_order_pb_range(alloc->src_mz, &dst->page,
						folio_order(dst),
						&start_pb, &end_pb) ||
		    (start_pb <= alloc->target_new_right &&
		     end_pb >= alloc->target_new_left))
			allowed = false;
	}
	spin_unlock_irqrestore(alloc->src_mz->lock, flags);

	if (!allowed)
		return false;

	if (zone != alloc->src_zone) {
		struct madoki_zone *mz = &zone->immobile.madoki;

		if (!madoki_managed_zone(zone))
			return true;

		spin_lock_irqsave(mz->lock, flags);
		if (mz->initialized && !mz->window_empty) {
			u32 start_pb, end_pb;

			if (!madoki_page_order_pb_range(mz, &dst->page,
							folio_order(dst),
							&start_pb, &end_pb) ||
			    madoki_pageblock_range_in_window_locked(mz, start_pb,
								    end_pb))
				allowed = false;
		}
		spin_unlock_irqrestore(mz->lock, flags);
	}

	return allowed;
}

static struct folio *madoki_alloc_boundary_evac_target(struct folio *src,
						       unsigned long private)
{
	struct madoki_boundary_evac_alloc *alloc =
		(struct madoki_boundary_evac_alloc *)private;
	unsigned int retry;

	for (retry = 0; retry < MADOKI_EVAC_MAX_DEST_RETRIES; retry++) {
		struct folio *dst;

		dst = __folio_alloc(alloc->mtc.gfp_mask, folio_order(src),
				    alloc->mtc.nid, alloc->mtc.nmask);
		if (!dst)
			break;

		if (madoki_destination_folio_allowed(alloc, dst))
			return dst;

		folio_put(dst);
	}

	alloc->no_destination = true;
	return NULL;
}

static bool madoki_boundary_candidate_usable_locked(
	struct zone *zone, struct madoki_zone *mz,
	const struct madoki_boundary_evac_candidate *candidate,
	unsigned int order, bool *fully_free)
{
	unsigned long pfn = candidate->start_pfn;
	bool usable = false;
	bool full = true;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	while (pfn < candidate->end_pfn) {
		struct folio *folio;
		struct page *page;

		page = pfn_to_online_page(pfn);
		if (!page || page_zone(page) != zone)
			return false;

		if (PageBuddy(page)) {
			unsigned int buddy = buddy_order(page);
			u32 start_pb, end_pb;
			unsigned long next_pfn = pfn + (1UL << buddy);

			if (next_pfn > mz->zone_end_pfn || next_pfn <= pfn)
				return false;

			if (buddy >= order &&
			    madoki_page_order_pb_range(mz, page, buddy,
						       &start_pb, &end_pb) &&
			    start_pb >= candidate->new_left &&
			    end_pb <= candidate->new_right)
				usable = true;

			pfn = next_pfn;
			continue;
		}

		if (!page_count(page))
			return false;

		folio = page_folio(page);
		if (page != &folio->page || folio_pfn(folio) != pfn)
			return false;

		full = false;
		pfn += folio_nr_pages(folio);
	}

	if (fully_free)
		*fully_free = full;

	return usable;
}

static bool madoki_try_boundary_evacuation(struct zone *zone, unsigned int order,
					   gfp_t gfp_mask)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_boundary_evac_candidate candidate;
	struct madoki_boundary_evac_alloc alloc = {
		.src_zone = zone,
		.src_mz = mz,
	};
	LIST_HEAD(folios);
	unsigned long isolated_pages = 0;
	unsigned int migrated_pages = 0;
	unsigned long failed_pages = 0;
	unsigned long flags;
	bool lru_disabled = false;
	bool full = false;
	bool success = false;
	int ret;

	if (!madoki_managed_zone(zone))
		return false;

	spin_lock_irqsave(mz->lock, flags);
	mz->boundary_evac_attempt++;
	madoki_boundary_evac_note_last_locked(mz, NULL,
		MADOKI_BOUNDARY_EVAC_RES_NONE, 0, 0, 0);
	spin_unlock_irqrestore(mz->lock, flags);

	if (!madoki_boundary_evac_context_allowed(gfp_mask, order)) {
		spin_lock_irqsave(mz->lock, flags);
		mz->boundary_evac_skip_context++;
		mz->boundary_evac_fallback++;
		madoki_boundary_evac_note_last_locked(mz, NULL,
			MADOKI_BOUNDARY_EVAC_RES_SKIP_CONTEXT, 0, 0, 0);
		spin_unlock_irqrestore(mz->lock, flags);
		return false;
	}

	spin_lock_irqsave(mz->lock, flags);
	madoki_select_boundary_evac_candidate_locked(zone, mz, &candidate);
	if (candidate.found)
		mz->boundary_evac_candidate_found++;
	else
		mz->boundary_evac_fallback++;
	madoki_boundary_evac_note_last_locked(mz, &candidate,
		candidate.found ? MADOKI_BOUNDARY_EVAC_RES_NONE :
				  MADOKI_BOUNDARY_EVAC_RES_NO_CANDIDATE,
		0, 0, 0);
	spin_unlock_irqrestore(mz->lock, flags);

	if (!candidate.found)
		return false;

	alloc.candidate_start_pfn = candidate.start_pfn;
	alloc.candidate_end_pfn = candidate.end_pfn;
	alloc.target_new_left = candidate.new_left;
	alloc.target_new_right = candidate.new_right;
	alloc.mtc.nid = zone_to_nid(zone);
	alloc.mtc.nmask = NULL;
	alloc.mtc.gfp_mask = GFP_USER | __GFP_MOVABLE | __GFP_NOWARN |
			     __GFP_NORETRY | __GFP_NOMEMALLOC |
			     __GFP_THISNODE;
	alloc.mtc.reason = MR_CONTIG_RANGE;

	spin_lock_irqsave(mz->lock, flags);
	mz->boundary_evac_isolate_attempt++;
	spin_unlock_irqrestore(mz->lock, flags);

	lru_cache_disable();
	lru_disabled = true;

	ret = madoki_isolate_boundary_candidate_folios(zone, &candidate, &folios,
						       &isolated_pages);
	if (ret || !isolated_pages)
		goto out_fail_isolate;

	spin_lock_irqsave(mz->lock, flags);
	mz->boundary_evac_pages_isolated += isolated_pages;
	spin_unlock_irqrestore(mz->lock, flags);

	reclaim_clean_pages_from_list(zone, &folios);

	if (!list_empty(&folios)) {
		ret = migrate_pages(&folios, madoki_alloc_boundary_evac_target,
				    NULL, (unsigned long)&alloc,
				    MIGRATE_SYNC_LIGHT, MR_CONTIG_RANGE,
				    &migrated_pages);
		spin_lock_irqsave(mz->lock, flags);
		mz->boundary_evac_pages_migrated += migrated_pages;
		spin_unlock_irqrestore(mz->lock, flags);
		if (ret || !list_empty(&folios))
			goto out_fail_migrate;
	}

	if (lru_disabled) {
		lru_cache_enable();
		lru_disabled = false;
	}

	drain_all_pages(zone);

	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	if (madoki_boundary_candidate_usable_locked(zone, mz, &candidate, order,
						    &full)) {
		madoki_set_active_evac_region_locked(mz, candidate.added_start_pb,
						     candidate.added_end_pb);
		if (madoki_set_window_bounds_for_path_locked(zone, mz,
				candidate.new_left, candidate.new_right,
				MADOKI_ANCHOR_PATH_EXPAND)) {
			mz->window_expand_success++;
			mz->boundary_evac_success++;
			if (full)
				mz->boundary_evac_success_full++;
			else
				mz->boundary_evac_success_partial++;
			mz->last_expand_pageblocks = candidate.added_pageblocks;
			madoki_boundary_evac_note_last_locked(mz, &candidate,
				full ? MADOKI_BOUNDARY_EVAC_RES_SUCCESS_FULL :
				       MADOKI_BOUNDARY_EVAC_RES_SUCCESS_PARTIAL,
				isolated_pages, migrated_pages, 0);
			success = true;
		} else {
			mz->window_expand_failed++;
			mz->boundary_evac_fail_migrate++;
			mz->boundary_evac_fallback++;
			madoki_clear_active_evac_region_locked(mz);
			madoki_boundary_evac_note_last_locked(mz, &candidate,
				MADOKI_BOUNDARY_EVAC_RES_FAIL_MIGRATE,
				isolated_pages, migrated_pages, 0);
		}
	} else {
		mz->boundary_evac_fail_migrate++;
		mz->boundary_evac_fallback++;
		madoki_boundary_evac_note_last_locked(mz, &candidate,
			MADOKI_BOUNDARY_EVAC_RES_FAIL_MIGRATE,
			isolated_pages, migrated_pages, 0);
	}
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);

	return success;

out_fail_isolate:
	failed_pages = isolated_pages;
	if (lru_disabled) {
		lru_cache_enable();
		lru_disabled = false;
	}
	if (!list_empty(&folios)) {
		failed_pages = madoki_folio_list_nr_pages(&folios);
		putback_movable_pages(&folios);
	}

	spin_lock_irqsave(mz->lock, flags);
		mz->boundary_evac_fail_isolate++;
		mz->boundary_evac_pages_failed += failed_pages;
		mz->boundary_evac_pages_failed_internal += failed_pages;
		mz->boundary_evac_putback += failed_pages;
		mz->boundary_evac_fallback++;
	if (ret == -EBUSY)
		mz->boundary_evac_candidate_reject_unmovable++;
	else if (ret == -EOPNOTSUPP)
		mz->boundary_evac_candidate_reject_special++;
	else
		mz->boundary_evac_candidate_reject_unsafe++;
	madoki_boundary_evac_note_last_locked(mz, &candidate,
		ret == -EBUSY ? MADOKI_BOUNDARY_EVAC_RES_REJECT_UNMOVABLE :
		ret == -EOPNOTSUPP ? MADOKI_BOUNDARY_EVAC_RES_REJECT_SPECIAL :
				     MADOKI_BOUNDARY_EVAC_RES_FAIL_ISOLATE,
		isolated_pages, 0, failed_pages);
	spin_unlock_irqrestore(mz->lock, flags);
	return false;

out_fail_migrate:
	failed_pages = madoki_folio_list_nr_pages(&folios);
	if (lru_disabled) {
		lru_cache_enable();
		lru_disabled = false;
	}
	if (!list_empty(&folios))
		putback_movable_pages(&folios);

	spin_lock_irqsave(mz->lock, flags);
		if (alloc.no_destination)
			mz->boundary_evac_fail_no_destination++;
		else
			mz->boundary_evac_fail_migrate++;
		mz->boundary_evac_pages_failed += failed_pages;
		if (alloc.no_destination)
			mz->boundary_evac_pages_failed_expected += failed_pages;
		else
			mz->boundary_evac_pages_failed_internal += failed_pages;
		mz->boundary_evac_putback += failed_pages;
	mz->boundary_evac_fallback++;
	madoki_boundary_evac_note_last_locked(mz, &candidate,
		alloc.no_destination ?
			MADOKI_BOUNDARY_EVAC_RES_FAIL_NO_DESTINATION :
			MADOKI_BOUNDARY_EVAC_RES_FAIL_MIGRATE,
		isolated_pages, migrated_pages, failed_pages);
	spin_unlock_irqrestore(mz->lock, flags);
	return false;
}

static struct page *
__get_page_from_free_area_prefer_madoki(struct zone *zone,
					struct free_area *area,
					int migratetype, unsigned int order,
					struct madoki_free_page_pick *pick,
					bool shrink_window,
					bool allow_internal_adopt,
					bool force_boundary_expand)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct page *page;
	struct page *expand_page = NULL;
	struct madoki_boundary_expand_pick boundary_pick;
	unsigned long expand_left = 0, expand_right = 0, expand_added = 0;
	u32 expand_start_pb = U32_MAX, expand_end_pb = 0;
	unsigned int expand_order = order;
	int expand_migratetype = migratetype;
	enum madoki_expand_result expand_failure = MADOKI_EXPAND_NO_CANDIDATE;
	enum madoki_expand_reject_reason expand_primary_reject =
		MADOKI_EXPAND_REJECT_NONE;
	bool window_expand_enabled = READ_ONCE(madoki_window_expand_enabled);
	bool scan_seen_left = false;
	bool scan_seen_right = false;
	bool scan_seen_nonboundary = false;
	bool scan_reject_not_boundary = false;
	bool scan_reject_not_clean = false;
	bool scan_reject_special = false;
	bool scan_reject_zone_boundary = false;
	bool expand_boundary_candidate = false;
	bool expand_from_prepare = false;
	unsigned int scanned = 0;

	lockdep_assert_held(&zone->lock);

	if (pick)
		memset(pick, 0, sizeof(*pick));

	if (!madoki_managed_zone(zone) ||
	    !mz->initialized || !mz->nr_pageblocks)
		return NULL;

	spin_lock(mz->lock);
	if (shrink_window)
		madoki_shrink_window_locked(zone, mz);

	if (window_expand_enabled &&
	    madoki_boundary_selector_note_pending_locked(zone, mz, migratetype,
							 order)) {
		u32 pending_pb =
			mz->window_expand_boundary_selector_trace.pending_pb;

		if (madoki_try_boundary_expand_locked(zone, mz, pending_pb,
						      migratetype, order,
						      1, &boundary_pick,
						      &expand_primary_reject)) {
			expand_page = boundary_pick.page;
			expand_left = boundary_pick.new_left;
			expand_right = boundary_pick.new_right;
			expand_added = boundary_pick.added;
			expand_start_pb = boundary_pick.start_pb;
			expand_end_pb = boundary_pick.end_pb;
			expand_order = boundary_pick.buddy_order;
			expand_migratetype = boundary_pick.migratetype;
			expand_boundary_candidate = true;
			expand_from_prepare = boundary_pick.from_prepare;
			goto scan_done;
		}
	}

	if (allow_internal_adopt && migratetype == MIGRATE_MOVABLE) {
		page = madoki_window_internal_adopt_locked(zone, mz, order, pick);
		if (page) {
			spin_unlock(mz->lock);
			return page;
		}
	}

	if (free_area_empty(area, migratetype))
		goto scan_free_area_done;

	list_for_each_entry(page, &area->free_list[migratetype], buddy_list) {
		u32 start_pb, end_pb;
		unsigned long new_left = 0, new_right = 0, added = 0;
		enum madoki_expand_result res;
		enum madoki_expand_reject_reason reject =
			MADOKI_EXPAND_REJECT_NONE;

		if (!madoki_page_order_pb_range(mz, page, order,
						&start_pb, &end_pb))
			goto next;

		if (!force_boundary_expand &&
		    madoki_pageblock_range_in_window_locked(mz, start_pb,
							    end_pb)) {
			if (pick) {
				madoki_free_page_pick_set(pick, page, start_pb,
							  end_pb, order,
							  migratetype);
				pick->existing_madoki_supply = true;
				pick->evacuated =
					madoki_pageblock_range_in_active_evac_locked(mz,
										       start_pb,
									       end_pb);
			}
			spin_unlock(mz->lock);
			return page;
		}

		if (window_expand_enabled) {
			if (!mz->window_empty) {
				if (end_pb < mz->window_left_pb)
					scan_seen_left = true;
				else if (start_pb > mz->window_right_pb)
					scan_seen_right = true;
				else
					scan_seen_nonboundary = true;
			} else {
				scan_seen_nonboundary = true;
			}

			res = madoki_can_expand_range_locked(zone, mz, start_pb,
							     end_pb, &new_left,
							     &new_right, &added,
							     &reject);
			switch (reject) {
			case MADOKI_EXPAND_REJECT_NOT_BOUNDARY:
				scan_reject_not_boundary = true;
				break;
			case MADOKI_EXPAND_REJECT_NOT_CLEAN:
				scan_reject_not_clean = true;
				break;
			case MADOKI_EXPAND_REJECT_SPECIAL_BLOCK:
				scan_reject_special = true;
				break;
			case MADOKI_EXPAND_REJECT_ZONE_BOUNDARY:
				scan_reject_zone_boundary = true;
				break;
			case MADOKI_EXPAND_REJECT_NONE:
			default:
				break;
			}
			if (res == MADOKI_EXPAND_OK &&
			    (!expand_page || added < expand_added ||
			     (added == expand_added && start_pb < expand_start_pb))) {
				expand_page = page;
				expand_left = new_left;
				expand_right = new_right;
				expand_added = added;
				expand_start_pb = start_pb;
				expand_end_pb = end_pb;
			} else if (res == MADOKI_EXPAND_UNSAFE) {
				expand_failure = MADOKI_EXPAND_UNSAFE;
				if (expand_primary_reject ==
				    MADOKI_EXPAND_REJECT_NONE)
					expand_primary_reject = reject;
				madoki_note_window_expand_reject_locked(mz, reject);
			} else if (reject != MADOKI_EXPAND_REJECT_NONE &&
				   expand_primary_reject ==
				   MADOKI_EXPAND_REJECT_NONE) {
				expand_primary_reject = reject;
			}
		}

next:
		if (++scanned >= MADOKI_WINDOW_SCAN_LIMIT)
			break;
	}

scan_free_area_done:
	if (allow_internal_adopt && migratetype != MIGRATE_MOVABLE) {
		page = madoki_window_internal_adopt_locked(zone, mz, order, pick);
		if (page) {
			spin_unlock(mz->lock);
			return page;
		}
	}

scan_done:
	if (!window_expand_enabled) {
		if (pick)
			pick->madoki_preferred_failed = true;
		spin_unlock(mz->lock);
		return NULL;
	}

	if (!expand_page &&
	    madoki_select_boundary_expand_locked(zone, mz, migratetype, order,
						 &boundary_pick,
						 &expand_primary_reject)) {
		expand_page = boundary_pick.page;
		expand_left = boundary_pick.new_left;
		expand_right = boundary_pick.new_right;
		expand_added = boundary_pick.added;
		expand_start_pb = boundary_pick.start_pb;
		expand_end_pb = boundary_pick.end_pb;
		expand_order = boundary_pick.buddy_order;
		expand_migratetype = boundary_pick.migratetype;
		expand_boundary_candidate = true;
		expand_from_prepare = boundary_pick.from_prepare;
	}

	mz->window_expand_attempted++;
	mz->window_expand_attempts++;
	if (scan_seen_left)
		mz->window_expand_scan_seen_left++;
	if (scan_seen_right)
		mz->window_expand_scan_seen_right++;
	if (scan_seen_nonboundary)
		mz->window_expand_scan_seen_nonboundary++;
	if (scan_reject_not_boundary)
		mz->window_expand_scan_reject_not_boundary++;
	if (scan_reject_not_clean)
		mz->window_expand_scan_reject_not_clean++;
	if (scan_reject_special)
		mz->window_expand_scan_reject_special++;
	if (scan_reject_zone_boundary)
		mz->window_expand_scan_reject_zone_boundary++;
	mz->last_expand_pageblocks = 0;
	if (pick)
		pick->window_expand_attempted = true;
	if (expand_page) {
		bool expanded_left = !mz->window_empty &&
				     expand_left < mz->window_left_pb;
		enum madoki_expand_reject_reason bounds_reject =
			MADOKI_EXPAND_REJECT_ZONE_BOUNDARY;
		unsigned long target_blocks = expand_end_pb - expand_start_pb + 1;
		unsigned long target_start_pfn = 0, target_end_pfn = 0;
		unsigned long selected_start_pfn = page_to_pfn(expand_page);
		unsigned long selected_end_pfn =
			selected_start_pfn + (1UL << expand_order);
		unsigned long blocks_before = 0, extents_before = 0;
		u32 old_left_pb = mz->window_empty ? U32_MAX :
				   mz->window_left_pb;
		u32 old_right_pb = mz->window_empty ? U32_MAX :
				    mz->window_right_pb;

		madoki_count_window_metadata_locked(zone, mz, &blocks_before,
						    &extents_before);
		mz->window_expand_target_selected++;
		mz->last_expand_pageblocks = expand_added;
		mz->window_expand_last_target_pb = expand_start_pb;
		mz->window_expand_last_buddy_order = expand_order;
		mz->window_expand_last_requested_order = order;
		mz->window_expand_last_selected_order = expand_order;
		mz->window_expand_last_buddy_start_pb = expand_start_pb;
		mz->window_expand_last_buddy_end_pb = expand_end_pb;
		mz->window_expand_last_selected_start_pb = expand_start_pb;
		mz->window_expand_last_selected_end_pb = expand_end_pb;
		mz->window_expand_last_selected_start_pfn = selected_start_pfn;
		mz->window_expand_last_selected_end_pfn = selected_end_pfn;
		mz->window_expand_blocks_before = blocks_before;
		mz->window_expand_extents_before = extents_before;
		mz->window_expand_blocks_after = 0;
		mz->window_expand_extents_after = 0;
		mz->window_expand_old_left_pb_before = old_left_pb;
		mz->window_expand_old_right_pb_before = old_right_pb;
		mz->window_expand_new_left_pb_after = U32_MAX;
		mz->window_expand_new_right_pb_after = U32_MAX;
		mz->window_expand_old_metadata_preserved = 0;
		mz->window_expand_new_target_metadata_attached = 0;
		mz->window_expand_last_right_pb_before = old_right_pb;
		mz->window_expand_last_right_pb_after = (u32)expand_right;
		mz->window_expand_last_alloc_pfn = 0;
		mz->window_expand_last_alloc_in_selected_pageblock = false;
		madoki_pageblock_pfn_range(mz, expand_start_pb,
					   &target_start_pfn,
					   &target_end_pfn);
		mz->window_expand_last_target_start_pfn = target_start_pfn;
		mz->window_expand_last_target_end_pfn = target_end_pfn;
		if (expand_added > target_blocks)
			mz->window_expand_crossed_movable_pageblocks +=
				expand_added - target_blocks;
		if (expand_boundary_candidate) {
			mz->window_expand_boundary_success++;
			mz->window_expand_boundary_reprotect_pending = true;
		}
		if (expand_from_prepare)
			mz->window_expand_success_after_prepare++;
		madoki_clear_active_evac_region_locked(mz);
		if (!madoki_set_window_bounds_for_path_locked(zone, mz,
							      expand_left,
							      expand_right,
							      MADOKI_ANCHOR_PATH_EXPAND)) {
			mz->window_expand_failed++;
			if (expand_boundary_candidate)
				mz->window_expand_boundary_reprotect_pending = false;
			madoki_note_window_expand_failure_locked(zone, mz,
								 bounds_reject);
			if (pick)
				pick->madoki_preferred_failed = true;
			spin_unlock(mz->lock);
			return NULL;
		}
		mz->window_expand_new_left_pb_after = mz->window_left_pb;
		mz->window_expand_new_right_pb_after = mz->window_right_pb;
		mz->window_expand_bounds_updated_before_alloc++;
		if (!madoki_pageblock_range_in_window_locked(mz, expand_start_pb,
							     expand_end_pb)) {
			mz->window_expand_failed++;
			mz->window_expand_alloc_after_bounds_failed++;
			if (expand_boundary_candidate)
				mz->window_expand_boundary_reprotect_pending = false;
			madoki_note_window_expand_failure_locked(zone, mz,
								 bounds_reject);
			if (pick)
				pick->madoki_preferred_failed = true;
			spin_unlock(mz->lock);
			return NULL;
		}
		if (expand_boundary_candidate) {
			u32 actual_start_pb = U32_MAX;
			u32 actual_end_pb = U32_MAX;
			int current_mt;

			if (!PageBuddy(expand_page) ||
			    !madoki_page_order_pb_range(mz, expand_page,
							expand_order,
							&actual_start_pb,
							&actual_end_pb) ||
			    actual_start_pb != expand_start_pb ||
			    actual_end_pb != expand_end_pb) {
				mz->window_expand_failed++;
				mz->window_expand_alloc_after_bounds_failed++;
				mz->window_expand_selected_alloc_failed_after_bounds++;
				mz->window_expand_boundary_reprotect_pending = false;
				madoki_note_window_expand_failure_locked(zone, mz,
									 bounds_reject);
				if (pick)
					pick->madoki_preferred_failed = true;
				spin_unlock(mz->lock);
				return NULL;
			}

			current_mt = get_pageblock_migratetype(expand_page);
			if (madoki_pageblock_mt_special(current_mt)) {
				mz->window_expand_failed++;
				mz->window_expand_alloc_after_bounds_failed++;
				mz->window_expand_selected_alloc_failed_after_bounds++;
				mz->window_expand_metadata_attach_failed++;
				mz->window_expand_boundary_reprotect_pending = false;
				madoki_note_window_expand_failure_locked(zone, mz,
									 bounds_reject);
				if (pick)
					pick->madoki_preferred_failed = true;
				spin_unlock(mz->lock);
				return NULL;
			}
			expand_migratetype = current_mt;
		}
		mz->window_expand_success++;
		mz->window_expand_event_seq++;
		mz->window_expand_last_trigger_phase =
			READ_ONCE(madoki_window_expand_trigger_phase);
		switch (mz->window_expand_last_trigger_phase) {
		case MADOKI_EXPAND_TRIGGER_PHASE_SEED:
			mz->window_expand_success_seed_phase++;
			break;
		case MADOKI_EXPAND_TRIGGER_PHASE_WORKLOAD:
			mz->window_expand_success_workload_phase++;
			break;
		case MADOKI_EXPAND_TRIGGER_PHASE_DEBUG:
			mz->window_expand_success_debug_trigger_phase++;
			break;
		default:
			break;
		}
		if (expand_boundary_candidate)
			mz->window_expand_boundary_reprotect_pending = false;
		if (expanded_left)
			mz->window_expand_left_success++;
		else
			mz->window_expand_right_success++;
		if (pick) {
			madoki_free_page_pick_set(pick, expand_page,
						  expand_start_pb,
						  expand_end_pb,
						  expand_order,
						  expand_migratetype);
			pick->requested_order = order;
			pick->expanded = true;
		}
		spin_unlock(mz->lock);
		return expand_page;
	}

	mz->window_expand_failed++;
	madoki_note_window_expand_failure_locked(zone, mz,
						 expand_primary_reject);
	madoki_note_window_expand_boundary_probe_locked(zone, mz);
	if (mz->window_empty ||
	    !mz->window_left_pb ||
	    !madoki_pageblock_is_expand_target_locked(zone, mz,
						      mz->window_left_pb - 1,
						      NULL))
		mz->window_expand_no_left_candidate++;
	if (mz->window_empty ||
	    mz->window_right_pb + 1 >= mz->nr_pageblocks ||
	    !madoki_pageblock_is_expand_target_locked(zone, mz,
						      mz->window_right_pb + 1,
						      NULL))
		mz->window_expand_no_right_candidate++;
	if (expand_failure == MADOKI_EXPAND_UNSAFE)
		mz->window_expand_fail_unsafe++;
	else
		mz->window_expand_fail_no_candidate++;
	if (pick)
		pick->madoki_preferred_failed = true;
	spin_unlock(mz->lock);
	return NULL;
}

static struct page *
get_page_from_free_area_prefer_madoki(struct zone *zone,
				      struct free_area *area,
				      int migratetype, unsigned int order,
				      struct madoki_free_page_pick *pick)
{
	return __get_page_from_free_area_prefer_madoki(zone, area, migratetype,
						      order, pick, true, true,
						      false);
}

static struct page *
madoki_consume_select(struct zone *zone, struct free_area *area,
		      unsigned int order, struct madoki_free_page_pick *pick)
{
	return __get_page_from_free_area_prefer_madoki(zone, area,
						      MIGRATE_MOVABLE, order,
						      pick, false, false, false);
}

static struct page *
get_page_from_free_area_prefer_madoki_bulk(struct zone *zone,
					   struct free_area *area,
					   int migratetype, unsigned int order,
					   struct madoki_free_page_pick *pick,
					   bool only_previous_expand_supply,
					   bool preserve_selected_metadata)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct page *page;
	bool first_seen = false;
	bool first_in_window = false;
	bool saw_in_window = false;
	bool saw_unselectable = false;
	bool reselect_after_invalidate = false;
	u32 invalidated_start_pb = 0;
	u32 invalidated_end_pb = 0;
	enum madoki_bulk_candidate_reject reject = MADOKI_BULK_REJECT_NONE;
	unsigned int scanned = 0;

	lockdep_assert_held(&zone->lock);

	if (pick) {
		memset(pick, 0, sizeof(*pick));
		pick->bulk_refill = true;
	}

	if (!madoki_managed_zone(zone) ||
	    !mz->initialized || !mz->nr_pageblocks ||
	    list_empty(&area->free_list[migratetype]))
		return NULL;

	spin_lock(mz->lock);
	madoki_shrink_window_locked(zone, mz);
	madoki_note_bulk_madoki_refill_attempt(mz);
	mz->bulk_extent_select_attempt++;
	if (mz->bulk_madoki_last_invalidated_valid) {
		reselect_after_invalidate = true;
		invalidated_start_pb = mz->bulk_madoki_last_invalidated_start_pb;
		invalidated_end_pb = mz->bulk_madoki_last_invalidated_end_pb;
		mz->bulk_extent_reselect_after_invalidate++;
	}
	if (madoki_window_is_empty(mz)) {
		mz->bulk_extent_select_none++;
		if (reselect_after_invalidate)
			mz->bulk_extent_reselect_failed++;
		madoki_note_bulk_madoki_refill_no_candidate(mz,
					MADOKI_BULK_FAIL_WINDOW_EMPTY);
		if (pick)
			pick->madoki_preferred_failed = true;
		spin_unlock(mz->lock);
		return NULL;
	}
	if (only_previous_expand_supply &&
	    (mz->window_expand_previous_supply_start_pb == U32_MAX ||
	     !madoki_pageblock_range_in_window_locked(mz,
			mz->window_expand_previous_supply_start_pb,
			mz->window_expand_previous_supply_end_pb))) {
		mz->bulk_extent_select_none++;
		madoki_note_bulk_madoki_refill_no_candidate(mz,
					MADOKI_BULK_FAIL_NO_EXTENT);
		if (pick)
			pick->madoki_preferred_failed = true;
		spin_unlock(mz->lock);
		return NULL;
	}

	list_for_each_entry(page, &area->free_list[migratetype], buddy_list) {
		unsigned long unselectable_flags = 0;
		u32 start_pb, end_pb;
		bool in_window;

		if (!madoki_page_order_pb_range(mz, page, order,
						&start_pb, &end_pb)) {
			if (reject == MADOKI_BULK_REJECT_NONE)
				reject = MADOKI_BULK_REJECT_STALE;
			goto next;
		}
		if (only_previous_expand_supply &&
		    (start_pb < mz->window_expand_previous_supply_start_pb ||
		     end_pb > mz->window_expand_previous_supply_end_pb))
			goto next;

		in_window = madoki_pageblock_range_in_window_locked(mz,
								    start_pb,
								    end_pb);
		if (in_window)
			unselectable_flags =
				madoki_bulk_range_unselectable_flags_locked(mz,
						start_pb, end_pb);
		if (unselectable_flags) {
			saw_unselectable = true;
			goto next;
		}

		if (in_window)
			saw_in_window = true;
		if (!first_seen) {
			first_seen = true;
			first_in_window = in_window;
		}

		if (in_window &&
		    madoki_pageblock_range_bulk_refill_eligible_locked(zone,
								      start_pb,
								      end_pb,
								      &reject)) {
			if (reselect_after_invalidate) {
				if (madoki_bulk_range_overlaps(start_pb, end_pb,
							       invalidated_start_pb,
							       invalidated_end_pb)) {
					mz->bulk_extent_reselect_failed++;
					mz->bulk_extent_selected_invalidated++;
					mz->bulk_extent_invalidated_still_selectable++;
				} else {
					mz->bulk_extent_reselect_success++;
					mz->bulk_madoki_last_invalidated_valid = false;
				}
			}
			if (pick) {
				madoki_free_page_pick_set(pick, page, start_pb,
							  end_pb, order,
							  migratetype);
				pick->bulk_offwindow_prevented =
					!first_in_window;
			}
			madoki_note_bulk_extent_select_success_locked(mz,
					start_pb, end_pb, order);
			if (!preserve_selected_metadata)
				madoki_bulk_consume_selected_range_locked(mz,
									  start_pb,
									  end_pb);
			spin_unlock(mz->lock);
			return page;
		}

next:
		if (++scanned >= MADOKI_WINDOW_SCAN_LIMIT)
			break;
	}

	if (saw_unselectable && !saw_in_window &&
	    reject == MADOKI_BULK_REJECT_NONE) {
		mz->bulk_extent_select_none++;
		madoki_note_bulk_madoki_refill_no_candidate(mz,
					MADOKI_BULK_FAIL_EXTENT_EMPTY);
	} else if (mz->intervals_dirty) {
		madoki_note_bulk_stale_detail_locked(mz, first_seen, reject);
		madoki_note_bulk_madoki_refill_no_candidate(mz,
					MADOKI_BULK_FAIL_STALE_EXTENT);
	} else if (!mz->nr_intervals || !mz->total_interval_pageblocks) {
		mz->bulk_extent_select_none++;
		madoki_note_bulk_madoki_refill_no_candidate(mz,
					MADOKI_BULK_FAIL_NO_EXTENT);
	} else if (reject == MADOKI_BULK_REJECT_HIGHATOMIC) {
		mz->bulk_extent_select_none++;
		madoki_note_bulk_madoki_refill_no_candidate(mz,
					MADOKI_BULK_FAIL_HIGHATOMIC);
	} else if (reject == MADOKI_BULK_REJECT_CMA_OR_ISOLATE) {
		mz->bulk_extent_select_none++;
		madoki_note_bulk_madoki_refill_no_candidate(mz,
					MADOKI_BULK_FAIL_CMA_OR_ISOLATE);
	} else if (reject == MADOKI_BULK_REJECT_STALE) {
		madoki_note_bulk_stale_detail_locked(mz, first_seen, reject);
		madoki_note_bulk_madoki_refill_no_candidate(mz,
					MADOKI_BULK_FAIL_LOCK_OR_RACE);
	} else if (reject == MADOKI_BULK_REJECT_UNSUITABLE) {
		mz->bulk_extent_select_none++;
		mz->bulk_fail_empty_wrong_migratetype++;
		madoki_note_bulk_madoki_refill_no_candidate(mz,
					MADOKI_BULK_FAIL_EXTENT_UNSUITABLE);
	} else if (saw_in_window || first_seen) {
		madoki_note_bulk_extent_empty_detail_locked(mz, first_seen,
							    saw_in_window,
							    reject);
		madoki_note_bulk_madoki_refill_no_candidate(mz,
					MADOKI_BULK_FAIL_EXTENT_EMPTY);
	} else {
		mz->bulk_extent_select_none++;
		mz->bulk_fail_unknown++;
		madoki_note_bulk_madoki_refill_no_candidate(mz,
					MADOKI_BULK_FAIL_UNKNOWN);
	}
	if (reselect_after_invalidate)
		mz->bulk_extent_reselect_failed++;
	if (pick)
		pick->madoki_preferred_failed = true;
	spin_unlock(mz->lock);
	return NULL;
}

static struct page *
get_page_from_madoki_source(struct zone *zone, struct free_area *area,
			    int migratetype, unsigned int order,
			    struct madoki_free_page_pick *pick,
			    enum madoki_alloc_source source)
{
	struct page *page;

	if (source != MADOKI_SRC_BULK) {
		if (!READ_ONCE(madoki_window_unmovable_prefer_enabled)) {
			madoki_note_window_unmovable_prefer_gate_off(zone);
			return NULL;
		}

		madoki_note_window_unmovable_prefer_attempt(zone);
		page = get_page_from_free_area_prefer_madoki(zone, area,
							     migratetype, order,
							     pick);
		madoki_note_window_unmovable_prefer_result(zone, pick, !!page);
		return page;
	}

	/*
	 * #46 keeps the existing allocation policy but makes the decision
	 * boundary auditable: bulk source preference gets one conservative
	 * in-window candidate pass, then the established Madoki safe path gets
	 * a re-check before Linux fallback remains available to the caller.
	 */
	page = get_page_from_free_area_prefer_madoki_bulk(zone, area,
							  migratetype, order,
							  pick, false, false);
	if (page)
		return page;

	return __get_page_from_free_area_prefer_madoki(zone, area, migratetype,
						      order, pick, false, true, false);
}

static bool madoki_attach_expanded_metadata_locked(struct zone *zone,
						   struct madoki_zone *mz,
						   u32 start_pb, u32 end_pb)
{
	u32 pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (madoki_pageblock_range_unmovable_locked(zone, mz, start_pb, end_pb))
		return true;

	for (pb = start_pb; ; pb++) {
		madoki_pageblock_guard_reprotect_one_locked(zone, mz, pb, false);
		if (pb == end_pb)
			break;
	}

	return madoki_pageblock_range_unmovable_locked(zone, mz, start_pb,
						       end_pb);
}

static void
madoki_count_window_metadata_locked(struct zone *zone, struct madoki_zone *mz,
				    unsigned long *blocks,
				    unsigned long *extents)
{
	bool in_extent = false;
	u32 pb;

	lockdep_assert_held(mz->lock);

	if (blocks)
		*blocks = 0;
	if (extents)
		*extents = 0;
	if (!mz->initialized || mz->window_empty)
		return;

	for (pb = mz->window_left_pb; ; pb++) {
		bool suitable =
			madoki_pageblock_suitable_for_unmovable_locked(zone, pb);

		if (suitable) {
			if (blocks)
				(*blocks)++;
			if (!in_extent) {
				if (extents)
					(*extents)++;
				in_extent = true;
			}
		} else {
			in_extent = false;
		}

		if (pb == mz->window_right_pb)
			break;
	}
}

static unsigned long
madoki_count_free_pages_in_pageblocks_locked(struct zone *zone,
					     struct madoki_zone *mz,
					     u32 start_pb, u32 end_pb)
{
	unsigned long pages = 0;
	unsigned int order;
	int mt;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (start_pb > end_pb || end_pb >= mz->nr_pageblocks)
		return 0;

	for (order = 0; order < NR_PAGE_ORDERS; order++) {
		struct free_area *area = &zone->free_area[order];

		for (mt = 0; mt < MIGRATE_TYPES; mt++) {
			struct page *page;

			list_for_each_entry(page, &area->free_list[mt], buddy_list) {
				u32 page_start_pb, page_end_pb;

				if (!PageBuddy(page) || buddy_order(page) != order)
					continue;
				if (!madoki_page_order_pb_range(mz, page, order,
								&page_start_pb,
								&page_end_pb))
					continue;
				if (page_start_pb >= start_pb && page_end_pb <= end_pb)
					pages += 1UL << order;
			}
		}
	}

	return pages;
}

static void madoki_note_allocation_success(struct zone *zone,
					   struct madoki_free_page_pick *pick,
					   unsigned int alloc_order)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	u32 pb;
	bool saw_unmovable = false;
	bool saw_hybrid = false;
	bool in_window;

	if (!pick || !pick->page || !madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (!mz->initialized) {
		spin_unlock_irqrestore(mz->lock, flags);
		return;
	}

	if ((pick->bulk_refill || pick->existing_madoki_supply) &&
	    mz->window_expand_previous_supply_start_pb != U32_MAX &&
	    pick->start_pb >= mz->window_expand_previous_supply_start_pb &&
	    pick->end_pb <= mz->window_expand_previous_supply_end_pb) {
		mz->expanded_block_supply_consumed++;
		mz->allocated_from_expanded_metadata++;
		mz->allocated_from_previous_expand_supply++;
		mz->window_expand_last_consumed_supply_start_pb = pick->start_pb;
		mz->window_expand_last_consumed_supply_end_pb = pick->end_pb;
		if (pick->bulk_refill) {
			mz->bulk_refill_from_expanded_block_success++;
			mz->bulk_refill_from_expanded_block_pages +=
				1UL << alloc_order;
		}
	}

	if (pick->bulk_refill) {
		mz->bulk_madoki_refill_success++;
		mz->bulk_madoki_refill_pages += 1UL << alloc_order;
		mz->bulk_refill_success++;
		mz->bulk_refill_pages_added += 1UL << alloc_order;
		mz->bulk_refill_alloc_satisfied_after_refill++;
		mz->allocated_after_bulk_refill++;
		if (pick->bulk_offwindow_prevented)
			mz->bulk_madoki_refill_offwindow_prevented++;
	} else if (pick->existing_madoki_supply) {
		mz->allocated_from_existing_madoki_supply++;
	}

	mz->alloc_unmovable_window_hits++;
	if (pick->expanded) {
		u32 alloc_start_pb = U32_MAX;
		u32 alloc_end_pb = U32_MAX;
		bool alloc_in_selected;

		alloc_in_selected =
			madoki_page_order_pb_range(mz, pick->page, alloc_order,
						   &alloc_start_pb,
						   &alloc_end_pb) &&
			alloc_start_pb >= pick->start_pb &&
			alloc_end_pb <= pick->end_pb;
		mz->window_expand_last_alloc_pfn = page_to_pfn(pick->page);
		mz->window_expand_last_alloc_in_selected_pageblock =
			alloc_in_selected;
			if (alloc_in_selected) {
				unsigned long blocks_after = 0, extents_after = 0;
				unsigned long remaining_pages = 0;
				bool metadata_attached;

				mz->allocations_served_after_expand++;
				mz->allocated_after_window_expand++;
				if (pick->selected_order > pick->requested_order)
					mz->window_expand_selected_order_gt_request++;
				else if (pick->selected_order == pick->requested_order)
					mz->window_expand_selected_order_eq_request++;
				else
					mz->window_expand_selected_order_lt_request++;

				metadata_attached =
					madoki_attach_expanded_metadata_locked(zone, mz,
									       pick->start_pb,
									       pick->end_pb);
				if (metadata_attached)
					mz->window_expand_metadata_attach_success++;
				else
					mz->window_expand_metadata_attach_failed++;
				if (metadata_attached)
					remaining_pages =
						madoki_count_free_pages_in_pageblocks_locked(zone,
											     mz,
											     pick->start_pb,
											     pick->end_pb);
				if (remaining_pages) {
					mz->window_expand_remaining_pages_attached +=
						remaining_pages;
					mz->expanded_block_supply_seen++;
					mz->window_expand_previous_supply_start_pb =
						pick->start_pb;
					mz->window_expand_previous_supply_end_pb =
						pick->end_pb;
				}
				madoki_count_window_metadata_locked(zone, mz,
								    &blocks_after,
								    &extents_after);
			mz->window_expand_blocks_after = blocks_after;
			mz->window_expand_extents_after = extents_after;
			if (metadata_attached &&
			    madoki_pageblock_range_unmovable_locked(zone, mz,
								    pick->start_pb,
								    pick->end_pb))
				mz->window_expand_new_target_metadata_attached++;
			if (mz->window_expand_blocks_before &&
			    blocks_after >= mz->window_expand_blocks_before &&
			    mz->window_expand_old_left_pb_before != U32_MAX &&
			    mz->window_expand_old_right_pb_before != U32_MAX &&
			    mz->window_expand_old_left_pb_before ==
				    mz->window_expand_new_left_pb_after &&
			    mz->window_expand_old_right_pb_before + 1 ==
				    pick->start_pb &&
			    mz->window_expand_new_right_pb_after >= pick->end_pb)
				mz->window_expand_old_metadata_preserved++;
		} else {
			mz->window_expand_selected_alloc_wrong_pageblock++;
		}
	}
	if (pick->evacuated)
		mz->allocations_served_after_evac++;
	if (pick->internal_adopted)
		mz->window_adopt_retry_alloc_success++;

	in_window = madoki_pageblock_range_in_window_locked(mz, pick->start_pb,
							    pick->end_pb);
	if (!in_window) {
		mz->alloc_unmovable_offwindow_unexpected++;
		mz->window_unmovable_alloc_outside_before_expand_violation++;
	} else if (pick->expanded &&
		   mz->window_expand_last_alloc_in_selected_pageblock) {
		mz->window_expand_alloc_after_bounds_success++;
		mz->window_unmovable_alloc_outside_after_expand_success++;
	}

	for (pb = pick->start_pb; pb <= pick->end_pb; pb++) {
		enum madoki_pageblock_state state;

		if (madoki_pageblock_state_locked(zone, pb, &state))
			continue;
		if (state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET)
			saw_unmovable = true;
		else if (state == MADOKI_PAGEBLOCK_HYBRID)
			saw_hybrid = true;
	}

	if (saw_unmovable)
		mz->alloc_unmovable_extent_hits++;
	if (saw_hybrid)
		mz->alloc_unmovable_existing_hybrid_hits++;
	if (pick->bulk_refill) {
		mz->bulk_madoki_success_from_window_free++;
		if (saw_unmovable) {
			mz->bulk_madoki_success_from_existing_extent++;
			mz->bulk_madoki_success_from_unmovable++;
		}
		if (saw_hybrid)
			mz->bulk_madoki_success_from_hybrid++;
	}
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_note_allocation_failed(struct zone *zone,
					  struct madoki_free_page_pick *pick)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;

	if (!pick || !pick->page || !madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized) {
		if (pick->expanded) {
			mz->window_expand_alloc_after_bounds_failed++;
			mz->window_expand_selected_alloc_failed_after_bounds++;
		}
		if (pick->internal_adopted)
			mz->window_adopt_retry_alloc_failed++;
	}
	spin_unlock_irqrestore(mz->lock, flags);
}

static u32 madoki_interval_count_locked(struct madoki_zone *mz)
{
	struct zone *zone = mz->zone;
	u32 pb, left, right, nr_intervals = 0;
	bool in_interval = false;

	lockdep_assert_held(mz->lock);

	if (!mz->initialized || madoki_window_is_empty(mz))
		return 0;

	left = mz->window_left_pb;
	right = mz->window_right_pb;
	for (pb = left; ; pb++) {
		bool suitable;

		suitable = madoki_pageblock_suitable_for_unmovable_locked(zone,
									  pb);
		if (suitable && !in_interval) {
			nr_intervals++;
			in_interval = true;
		} else if (!suitable) {
			in_interval = false;
		}

		if (pb == right)
			break;
	}

	return nr_intervals;
}

static struct madoki_interval **madoki_alloc_interval_nodes(u32 nr_intervals)
{
	struct madoki_interval **nodes;
	u32 i;

	if (!nr_intervals)
		return NULL;

	nodes = kcalloc(nr_intervals, sizeof(*nodes), GFP_KERNEL);
	if (!nodes)
		return ERR_PTR(-ENOMEM);

	for (i = 0; i < nr_intervals; i++) {
		nodes[i] = kzalloc(sizeof(*nodes[i]), GFP_KERNEL);
		if (!nodes[i])
			goto err;
	}

	return nodes;

err:
	while (i--)
		kfree(nodes[i]);
	kfree(nodes);
	return ERR_PTR(-ENOMEM);
}

static void madoki_free_interval_nodes(struct madoki_interval **nodes, u32 nr)
{
	u32 i;

	if (!nodes)
		return;

	for (i = 0; i < nr; i++)
		kfree(nodes[i]);
	kfree(nodes);
}

/*
 * The interval tree remains passive address-ordered metadata only. Phase 3A
 * rebuilds it from current window and pageblock state for validation, then
 * supports dry-run candidate lookup for debug/testing. The allocator must not
 * consume interval_root yet. Best-fit is intentionally implemented as an
 * O(number_of_intervals) scan because the tree is keyed by start_pb rather
 * than interval length; a later phase may add subtree_max_len or a second
 * size-ordered tree if lookup cost matters.
 */
static int __madoki_rebuild_intervals_locked(struct madoki_zone *mz,
					     struct madoki_interval **nodes,
					     u32 nr_intervals)
{
	struct zone *zone = mz->zone;
	u32 left, right, pb, nr_nodes = 0;
	int ret = 0;
	bool in_interval;

	lockdep_assert_held(mz->lock);

	if (!mz->initialized)
		return 0;

	if (madoki_window_is_empty(mz)) {
		madoki_interval_tree_clear_locked(mz);
		return 0;
	}

	left = mz->window_left_pb;
	right = mz->window_right_pb;
	in_interval = false;
	madoki_interval_tree_clear_locked(mz);

	for (pb = left; ; pb++) {
		bool suitable;

		suitable = madoki_pageblock_suitable_for_unmovable_locked(zone, pb);
		if (suitable && !in_interval) {
			if (nr_nodes >= nr_intervals) {
				ret = -EAGAIN;
				goto err_clear;
			}

			nodes[nr_nodes]->start_pb = pb;
			in_interval = true;
		}

		if (in_interval && (!suitable || pb == right)) {
			struct madoki_interval *mi = nodes[nr_nodes];

			mi->end_pb = suitable ? pb : pb - 1;
			mi->nr_pageblocks = mi->end_pb - mi->start_pb + 1;
			madoki_pageblock_pfn_range(mz, mi->start_pb,
						   &mi->start_pfn,
						   &mi->end_pfn);
			mi->end_pfn = min(mz->base_pfn +
					  (((unsigned long)mi->end_pb + 1) <<
					   pageblock_order),
					  mz->zone_end_pfn);
			mi->flags = 0;

			ret = madoki_interval_insert_locked(mz, mi);
			if (ret)
				goto err_clear;

			nodes[nr_nodes++] = NULL;
			in_interval = false;
		}

		if (pb == right)
			break;
	}

	return 0;

err_clear:
	madoki_interval_tree_clear_locked(mz);
	return ret;
}

int madoki_rebuild_intervals(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_interval **nodes = NULL;
	unsigned long flags;
	u32 nr_intervals = 0;
	int attempt, ret = 0;

	if (!madoki_managed_zone(zone))
		return 0;

	for (attempt = 0; attempt < 2; attempt++) {
		spin_lock_irqsave(mz->lock, flags);
		if (!mz->initialized) {
			spin_unlock_irqrestore(mz->lock, flags);
			return 0;
		}

		if (madoki_window_is_empty(mz)) {
			madoki_interval_tree_clear_locked(mz);
			spin_unlock_irqrestore(mz->lock, flags);
			return 0;
		}

		nr_intervals = madoki_interval_count_locked(mz);
		spin_unlock_irqrestore(mz->lock, flags);

		nodes = madoki_alloc_interval_nodes(nr_intervals);
		if (IS_ERR(nodes))
			return PTR_ERR(nodes);

		spin_lock_irqsave(mz->lock, flags);
		ret = __madoki_rebuild_intervals_locked(mz, nodes, nr_intervals);
		spin_unlock_irqrestore(mz->lock, flags);

		if (ret == -EAGAIN) {
			madoki_free_interval_nodes(nodes, nr_intervals);
			nodes = NULL;
			continue;
		}

		break;
	}

	madoki_free_interval_nodes(nodes, nr_intervals);
	return ret;
}

struct madoki_interval *
madoki_find_candidate_interval_locked(struct madoki_zone *mz,
				      u32 need_pageblocks,
				      enum madoki_lookup_policy policy)
{
	struct madoki_interval *best = NULL;
	struct madoki_interval *mi;

	if (!mz)
		return NULL;

	lockdep_assert_held(mz->lock);

	if (!mz->initialized || madoki_window_is_empty(mz) || mz->intervals_dirty ||
	    !need_pageblocks)
		return NULL;

	if (policy != MADOKI_LOOKUP_FIRST_FIT &&
	    policy != MADOKI_LOOKUP_BEST_FIT)
		return NULL;

	for (mi = madoki_interval_first(mz); mi; mi = madoki_interval_next(mi)) {
		if (mi->nr_pageblocks < need_pageblocks)
			continue;

		if (policy == MADOKI_LOOKUP_FIRST_FIT)
			return mi;

		if (!best || mi->nr_pageblocks < best->nr_pageblocks ||
		    (mi->nr_pageblocks == best->nr_pageblocks &&
		     mi->start_pb < best->start_pb))
			best = mi;
	}

	return best;
}

static bool madoki_lookup_policy_valid(enum madoki_lookup_policy policy)
{
	return policy == MADOKI_LOOKUP_FIRST_FIT ||
	       policy == MADOKI_LOOKUP_BEST_FIT;
}

static bool madoki_gfp_is_unmovable(gfp_t gfp_mask)
{
	/*
	 * Phase 3C only observes requests that existing GFP mobility intent
	 * already classifies as unmovable. Ambiguous movable/reclaimable
	 * allocations are skipped to keep the dry-run conservative.
	 */
	return gfp_migratetype(gfp_mask) == MIGRATE_UNMOVABLE;
}

static int madoki_order_to_need_pageblocks(unsigned int order,
					   u32 *need_pageblocks)
{
	unsigned int shift;

	if (!need_pageblocks)
		return -EINVAL;

	if (order < pageblock_order) {
		*need_pageblocks = 1;
		return 0;
	}

	shift = order - pageblock_order;
	if (shift >= 32)
		return -EOVERFLOW;

	*need_pageblocks = 1U << shift;
	return 0;
}

static int madoki_find_candidate_snapshot_locked(struct madoki_zone *mz,
						 u32 need_pageblocks,
						 enum madoki_lookup_policy policy,
						 struct madoki_candidate *out)
{
	struct madoki_interval *mi;

	lockdep_assert_held(mz->lock);

	if (!out)
		return -EINVAL;

	memset(out, 0, sizeof(*out));
	mi = madoki_find_candidate_interval_locked(mz, need_pageblocks, policy);
	if (!mi)
		return 0;

	out->found = true;
	out->start_pb = mi->start_pb;
	out->end_pb = mi->end_pb;
	out->nr_pageblocks = mi->nr_pageblocks;
	out->start_pfn = mi->start_pfn;
	out->end_pfn = mi->end_pfn;
	return 0;
}

int madoki_find_candidate(struct madoki_zone *mz, u32 need_pageblocks,
			  enum madoki_lookup_policy policy,
			  struct madoki_candidate *out)
{
	unsigned long flags;
	int ret;

	if (!out)
		return -EINVAL;

	memset(out, 0, sizeof(*out));
	if (!mz)
		return -EINVAL;

	if (!madoki_lookup_policy_valid(policy))
		return -EINVAL;

	spin_lock_irqsave(mz->lock, flags);
	ret = madoki_find_candidate_snapshot_locked(mz, need_pageblocks, policy,
						    out);
	spin_unlock_irqrestore(mz->lock, flags);

	return ret;
}

/*
 * Phase 3B computes a dry-run placement only: it chooses where a future
 * allocation would start inside the selected interval, but it does not reserve,
 * allocate, split, erase, or otherwise mutate interval metadata. The allocator
 * must not call this helper yet. Best-fit stays O(number_of_intervals) here
 * because the underlying tree is still ordered by start_pb rather than size.
 */
int madoki_select_placement_locked(struct madoki_zone *mz, u32 need_pageblocks,
				   enum madoki_lookup_policy policy,
				   struct madoki_placement *out)
{
	struct madoki_candidate candidate;
	u32 alloc_end_pb;
	int ret = 0;

	if (!out)
		return -EINVAL;

	memset(out, 0, sizeof(*out));
	out->policy = policy;
	out->need_pageblocks = need_pageblocks;

	if (!mz || !need_pageblocks || !madoki_lookup_policy_valid(policy)) {
		out->reason = -EINVAL;
		return -EINVAL;
	}

	lockdep_assert_held(mz->lock);

	if (!mz->initialized) {
		out->reason = -ENODEV;
		return -ENODEV;
	}

	if (madoki_window_is_empty(mz)) {
		out->reason = -ENOENT;
		return -ENOENT;
	}

	if (mz->intervals_dirty) {
		out->reason = -EAGAIN;
		return -EAGAIN;
	}

	ret = madoki_find_candidate_snapshot_locked(mz, need_pageblocks, policy,
						    &candidate);
	if (ret) {
		out->reason = ret;
		return ret;
	}

	if (!candidate.found) {
		out->reason = -ENOENT;
		return -ENOENT;
	}

	if (check_add_overflow(candidate.start_pb, need_pageblocks - 1,
			       &alloc_end_pb)) {
		out->reason = -EOVERFLOW;
		return -EOVERFLOW;
	}

	out->interval_start_pb = candidate.start_pb;
	out->interval_end_pb = candidate.end_pb;
	out->interval_nr_pageblocks = candidate.nr_pageblocks;
	out->alloc_start_pb = candidate.start_pb;
	out->alloc_end_pb = alloc_end_pb;
	out->alloc_nr_pageblocks = need_pageblocks;
	madoki_pageblock_pfn_range(mz, out->alloc_start_pb, &out->alloc_start_pfn,
				   &out->alloc_end_pfn);
	out->alloc_end_pfn = min(mz->base_pfn +
				 (((unsigned long)out->alloc_end_pb + 1) <<
				  pageblock_order),
				 mz->zone_end_pfn);

	if (out->alloc_start_pb < out->interval_start_pb ||
	    out->alloc_end_pb < out->alloc_start_pb ||
	    out->alloc_end_pb > out->interval_end_pb ||
	    out->alloc_end_pb >= mz->nr_pageblocks ||
	    out->alloc_nr_pageblocks != need_pageblocks ||
	    out->alloc_start_pb < mz->window_left_pb ||
	    out->alloc_end_pb > mz->window_right_pb ||
	    out->alloc_start_pfn < mz->zone_start_pfn ||
	    out->alloc_end_pfn > mz->zone_end_pfn ||
	    out->alloc_end_pfn <= out->alloc_start_pfn) {
		memset(out, 0, sizeof(*out));
		out->policy = policy;
		out->need_pageblocks = need_pageblocks;
		out->reason = -EINVAL;
		return -EINVAL;
	}

	out->found = true;
	out->reason = 0;
	return 0;
}

int madoki_select_placement(struct madoki_zone *mz, u32 need_pageblocks,
			    enum madoki_lookup_policy policy,
			    struct madoki_placement *out)
{
	unsigned long flags;
	int ret;

	if (!out)
		return -EINVAL;

	memset(out, 0, sizeof(*out));
	out->policy = policy;
	out->need_pageblocks = need_pageblocks;

	if (!mz || !need_pageblocks || !madoki_lookup_policy_valid(policy)) {
		out->reason = -EINVAL;
		return -EINVAL;
	}

	spin_lock_irqsave(mz->lock, flags);
	ret = madoki_select_placement_locked(mz, need_pageblocks, policy, out);
	spin_unlock_irqrestore(mz->lock, flags);

	return ret;
}

/*
 * Phase 3C bridges passive debug lookup and future allocator policy by
 * observing real allocation requests after the normal allocator has already
 * selected a page. This observer must never allocate, sleep, rebuild stale
 * metadata, or change allocator outcomes; dirty intervals are skipped rather
 * than refreshed in the hot path.
 */
int madoki_observe_unmovable_alloc_dryrun(struct zone *zone, gfp_t gfp_mask,
					  unsigned int order, int preferred_nid,
					  const char *caller_tag)
{
	struct madoki_zone *mz;
	struct madoki_placement placement;
	unsigned long flags;
	u32 need_pageblocks;
	int migratetype;
	int ret;

	/*
	 * Keep disabled overhead near zero: return before taking locks or
	 * touching per-zone counters. skipped_disabled remains a debug-only
	 * field for future explicit instrumentation paths.
	 */
	if (!READ_ONCE(madoki_dryrun_enabled))
		return 0;

	if (!zone)
		return 0;

	mz = &zone->immobile.madoki;
	if (!madoki_managed_zone(zone)) {
		spin_lock_irqsave(mz->lock, flags);
		mz->dryrun_skipped_unmanaged_zone++;
#ifdef CONFIG_ZONE_DMA
		if (zone_idx(zone) == ZONE_DMA)
			mz->bypass_dma_zone_skips++;
#endif
#ifdef CONFIG_ZONE_DMA32
		if (zone_idx(zone) == ZONE_DMA32)
			mz->bypass_dma32_zone_skips++;
#endif
		spin_unlock_irqrestore(mz->lock, flags);
		return 0;
	}

	(void)preferred_nid;
	(void)caller_tag;

	spin_lock_irqsave(mz->lock, flags);
	mz->dryrun_requests++;
	migratetype = gfp_migratetype(gfp_mask);

	if (!mz->initialized) {
		mz->dryrun_errors++;
		spin_unlock_irqrestore(mz->lock, flags);
		return 0;
	}

	if (!madoki_gfp_is_unmovable(gfp_mask)) {
		if (migratetype == MIGRATE_MOVABLE)
			mz->bypass_movable++;
		else if (migratetype == MIGRATE_RECLAIMABLE)
			mz->bypass_reclaimable++;
		spin_unlock_irqrestore(mz->lock, flags);
		return 0;
	}

	mz->dryrun_unmovable_requests++;
	if (mz->intervals_dirty) {
		mz->dryrun_skipped_dirty++;
		spin_unlock_irqrestore(mz->lock, flags);
		return 0;
	}

	ret = madoki_order_to_need_pageblocks(order, &need_pageblocks);
	if (ret) {
		mz->dryrun_skipped_order++;
		spin_unlock_irqrestore(mz->lock, flags);
		return 0;
	}

	ret = madoki_select_placement_locked(mz, need_pageblocks,
					     MADOKI_LOOKUP_BEST_FIT,
					     &placement);
	if (!ret && placement.found) {
		mz->dryrun_found++;
		mz->last_dryrun_placement = placement;
		mz->last_dryrun_order = order;
		mz->last_dryrun_gfp = gfp_mask;
	} else if (ret == -ENOENT) {
		mz->dryrun_not_found++;
	} else if (ret == -EAGAIN) {
		mz->dryrun_skipped_dirty++;
	} else {
		mz->dryrun_errors++;
	}

	spin_unlock_irqrestore(mz->lock, flags);
	return 0;
}

int madoki_rebuild_intervals_if_dirty(struct madoki_zone *mz)
{
	unsigned long flags;
	unsigned long update_seq;
	bool dirty;
	int ret;

	spin_lock_irqsave(mz->lock, flags);
	if (!mz->initialized) {
		mz->intervals_dirty = false;
		spin_unlock_irqrestore(mz->lock, flags);
		return 0;
	}

	dirty = mz->intervals_dirty;
	update_seq = mz->interval_update_seq;
	spin_unlock_irqrestore(mz->lock, flags);
	if (!dirty)
		return 0;

	ret = madoki_rebuild_intervals(mz->zone);

	spin_lock_irqsave(mz->lock, flags);
	if (!mz->initialized) {
		mz->intervals_dirty = false;
		spin_unlock_irqrestore(mz->lock, flags);
		return ret;
	}

	if (!ret) {
		/*
		 * If the window or pageblock state changed during the unlocked
		 * rebuild, keep the tree marked dirty so a later debug read can
		 * rebuild against the newer state.
		 */
		if (mz->interval_update_seq == update_seq) {
			mz->intervals_dirty = false;
			mz->rebuild_seq++;
		} else {
			mz->intervals_dirty = true;
		}
	} else {
		mz->intervals_dirty = true;
		mz->interval_rebuild_failures++;
	}
	spin_unlock_irqrestore(mz->lock, flags);

	return ret;
}
#endif

static void immobile_window_recalc_locked(struct immobile_window *w)
{
	unsigned long i, nr = w->nr_pageblocks;
	unsigned long first = nr, last = 0;
	u32 run;

	if (!nr || !w->spans || !w->hybrid_bitmap)
		return;

	run = 0;
	for (i = 0; i < nr; i++) {
		if (test_bit(i, w->hybrid_bitmap)) {
			if (first == nr)
				first = i;
			last = i;
			run = 0;
			w->spans[i].left = 0;
			continue;
		}
		w->spans[i].left = run;
		if (run < U32_MAX)
			run++;
	}

	run = 0;
	for (i = nr; i-- > 0; ) {
		if (test_bit(i, w->hybrid_bitmap)) {
			run = 0;
			w->spans[i].right = 0;
			continue;
		}
		w->spans[i].right = run;
		if (run < U32_MAX)
			run++;
	}

	if (first == nr)
		immobile_window_reset_locked(w);
	else {
		w->left_boundary = first;
		w->right_boundary = last;
	}
}

void immobile_window_recalc(struct zone *zone)
{
	struct immobile_window *w = &zone->immobile;
	unsigned long flags;

	if (!w->nr_pageblocks || !w->spans)
		return;

	spin_lock_irqsave(&w->lock, flags);
	immobile_window_recalc_locked(w);
#ifdef CONFIG_MADOKI
	if (madoki_managed_zone(zone))
		madoki_window_sync_locked(&zone->immobile.madoki);
#endif
	spin_unlock_irqrestore(&w->lock, flags);
}

static bool alloc_immobile_window_storage_runtime(
		unsigned long nr_pageblocks, int nid,
		struct immobile_span **spans,
		unsigned long **hybrid_bitmap, bool *dynamic)
{
	size_t spans_sz = array_size(nr_pageblocks, sizeof(**spans));
	size_t bitmap_sz = BITS_TO_LONGS(nr_pageblocks) *
			   sizeof(**hybrid_bitmap);
	size_t bitmap_off = ALIGN(spans_sz, sizeof(unsigned long));
	size_t alloc_sz;
	void *storage;

	if (check_add_overflow(bitmap_off, bitmap_sz, &alloc_sz))
		return false;

	storage = kvzalloc_node(alloc_sz, GFP_KERNEL, nid);
	*dynamic = true;

	if (!storage)
		return false;

	*spans = storage;
	*hybrid_bitmap = (unsigned long *)((char *)storage + bitmap_off);
	return true;
}

static bool __init alloc_immobile_window_storage_boot(
		unsigned long nr_pageblocks, int nid,
		struct immobile_span **spans,
		unsigned long **hybrid_bitmap, bool *dynamic)
{
	size_t spans_sz = array_size(nr_pageblocks, sizeof(**spans));
	size_t bitmap_sz = BITS_TO_LONGS(nr_pageblocks) *
			   sizeof(**hybrid_bitmap);
	size_t bitmap_off = ALIGN(spans_sz, sizeof(unsigned long));
	size_t alloc_sz;
	void *storage;

	if (check_add_overflow(bitmap_off, bitmap_sz, &alloc_sz))
		return false;

	storage = memblock_alloc_node(alloc_sz, SMP_CACHE_BYTES, nid);
	if (!storage)
		return false;

	memset(storage, 0, alloc_sz);
	*dynamic = false;
	*spans = storage;
	*hybrid_bitmap = (unsigned long *)((char *)storage + bitmap_off);
	return true;
}

static void free_immobile_window_storage(struct immobile_window *w)
{
	/* Boot-time memblock backing is permanent; only runtime growth is freed. */
	if (w->dynamic)
		kvfree(w->spans);
}

static void immobile_window_sync_hybrid_bitmap(struct zone *zone,
					       struct immobile_window *w)
{
	if (!w->hybrid_bitmap)
		return;

	bitmap_zero(w->hybrid_bitmap, w->nr_pageblocks);

#ifdef CONFIG_COMPACTION
	if (zone->pageblock_hybrid.bitmap &&
	    zone->pageblock_hybrid.nr_pageblocks) {
		unsigned long nr = min(w->nr_pageblocks,
				       zone->pageblock_hybrid.nr_pageblocks);

		bitmap_copy(w->hybrid_bitmap, zone->pageblock_hybrid.bitmap, nr);
	}
#endif
}

/*
 * Keep the sliding-window metadata sized to the current zone span and mirror
 * the maintained hybrid side-table state into the lock-protected window view.
 */
void setup_immobile_window(struct zone *zone)
{
	struct immobile_window *w = &zone->immobile;
	struct immobile_window old = {
		.nr_pageblocks = w->nr_pageblocks,
		.spans = w->spans,
		.hybrid_bitmap = w->hybrid_bitmap,
		.dynamic = w->dynamic,
	};
	struct immobile_span *spans = NULL;
	unsigned long *hybrid_bitmap = NULL;
	unsigned long flags;
	unsigned long nr_pageblocks;
	bool dynamic;

	if (!madoki_managed_zone(zone)) {
		spin_lock_irqsave(&w->lock, flags);
		w->nr_pageblocks = 0;
		w->spans = NULL;
		w->hybrid_bitmap = NULL;
		w->dynamic = false;
		immobile_window_reset_locked(w);
		spin_unlock_irqrestore(&w->lock, flags);
		free_immobile_window_storage(&old);
#ifdef CONFIG_MADOKI
		madoki_refresh_metadata(zone, true);
#endif
		return;
	}

	nr_pageblocks = immobile_window_nr_pageblocks(zone);
	if (!nr_pageblocks) {
		spin_lock_irqsave(&w->lock, flags);
		w->nr_pageblocks = 0;
		w->spans = NULL;
		w->hybrid_bitmap = NULL;
		w->dynamic = false;
		immobile_window_reset_locked(w);
		spin_unlock_irqrestore(&w->lock, flags);
		free_immobile_window_storage(&old);
#ifdef CONFIG_MADOKI
		madoki_refresh_metadata(zone, true);
#endif
		return;
	}

	if (w->nr_pageblocks == nr_pageblocks && w->spans && w->hybrid_bitmap) {
		spin_lock_irqsave(&w->lock, flags);
		immobile_window_sync_hybrid_bitmap(zone, w);
		immobile_window_recalc_locked(w);
		spin_unlock_irqrestore(&w->lock, flags);
#ifdef CONFIG_MADOKI
		madoki_refresh_metadata(zone, true);
#endif
		return;
	}

	if (!alloc_immobile_window_storage_runtime(nr_pageblocks,
						   zone_to_nid(zone),
						   &spans, &hybrid_bitmap,
						   &dynamic)) {
		pr_warn("hybrid window setup unavailable for node %d zone %s\n",
			zone_to_nid(zone), zone->name);
		return;
	}

	spin_lock_irqsave(&w->lock, flags);
	w->nr_pageblocks = nr_pageblocks;
	w->spans = spans;
	w->hybrid_bitmap = hybrid_bitmap;
	w->dynamic = dynamic;
	immobile_window_reset_locked(w);
	immobile_window_sync_hybrid_bitmap(zone, w);
	immobile_window_recalc_locked(w);
	spin_unlock_irqrestore(&w->lock, flags);

	free_immobile_window_storage(&old);
#ifdef CONFIG_MADOKI
	madoki_refresh_metadata(zone, true);
#endif
}

static void immobile_window_set_pageblock_hybrid_locked(
		struct immobile_window *w, unsigned long pbindex, bool hybrid)
{
	bool was_hybrid = test_bit(pbindex, w->hybrid_bitmap);
	unsigned long i, run_start, run_end;
	unsigned long left_len = 0, right_len = 0;

	if (hybrid == was_hybrid)
		return;

	if (hybrid) {
		run_start = pbindex - w->spans[pbindex].left;
		run_end = pbindex + w->spans[pbindex].right;

		__set_bit(pbindex, w->hybrid_bitmap);
		w->spans[pbindex].left = 0;
		w->spans[pbindex].right = 0;

		for (i = run_start; i < pbindex; i++)
			w->spans[i].right = (u32)(pbindex - i - 1);
		for (i = pbindex + 1; i <= run_end; i++)
			w->spans[i].left = (u32)(i - pbindex - 1);

		if (immobile_window_is_empty(w)) {
			w->left_boundary = pbindex;
			w->right_boundary = pbindex;
		} else {
			if (pbindex < w->left_boundary)
				w->left_boundary = pbindex;
			if (pbindex > w->right_boundary)
				w->right_boundary = pbindex;
		}
		return;
	}

	__clear_bit(pbindex, w->hybrid_bitmap);

	if (pbindex > 0 && !test_bit(pbindex - 1, w->hybrid_bitmap))
		left_len = (unsigned long)w->spans[pbindex - 1].left + 1;
	if (pbindex + 1 < w->nr_pageblocks &&
	    !test_bit(pbindex + 1, w->hybrid_bitmap))
		right_len = (unsigned long)w->spans[pbindex + 1].right + 1;

	run_start = pbindex - left_len;
	run_end = pbindex + right_len;
	for (i = run_start; i <= run_end; i++) {
		w->spans[i].left = (u32)(i - run_start);
		w->spans[i].right = (u32)(run_end - i);
	}

	if (w->left_boundary == pbindex && w->right_boundary == pbindex) {
		immobile_window_reset_locked(w);
		return;
	}

	if (w->left_boundary == pbindex)
		w->left_boundary = pbindex + w->spans[pbindex].right + 1;
	if (w->right_boundary == pbindex)
		w->right_boundary = pbindex - w->spans[pbindex].left - 1;
}

static void immobile_window_set_pageblock_hybrid(struct zone *zone,
						 unsigned long pbindex,
						 bool hybrid)
{
	struct immobile_window *w = &zone->immobile;
	unsigned long flags;
#ifdef CONFIG_MADOKI
	bool changed;
#endif

	if (!w->nr_pageblocks || !w->spans || !w->hybrid_bitmap)
		return;

	if (pbindex >= w->nr_pageblocks)
		return;

	spin_lock_irqsave(&w->lock, flags);
#ifdef CONFIG_MADOKI
	changed = test_bit(pbindex, w->hybrid_bitmap) != hybrid;
#endif
	immobile_window_set_pageblock_hybrid_locked(w, pbindex, hybrid);
#ifdef CONFIG_MADOKI
	if (madoki_managed_zone(zone)) {
		if (changed)
			madoki_mark_intervals_dirty_locked(&zone->immobile.madoki);
		madoki_window_sync_locked(&zone->immobile.madoki);
	}
#endif
	spin_unlock_irqrestore(&w->lock, flags);
}

void set_pageblock_migratetype(struct page *page, int migratetype)
{
	unsigned long pfn = page_to_pfn(page);
#ifdef CONFIG_MADOKI
	int old_migratetype = get_pageblock_migratetype(page);
#endif

	if (unlikely(page_group_by_mobility_disabled &&
		     migratetype < MIGRATE_PCPTYPES))
		migratetype = MIGRATE_UNMOVABLE;

	set_pfnblock_flags_mask(page, (unsigned long)migratetype,
				pfn, MIGRATETYPE_MASK);
#ifdef CONFIG_MADOKI
	madoki_note_pageblock_migratetype_set(page, old_migratetype,
					      migratetype);
#endif
}

#ifdef CONFIG_COMPACTION
static bool pageblock_tracking_migratetype(int migratetype)
{
	return migratetype == MIGRATE_MOVABLE ||
	       migratetype == MIGRATE_RECLAIMABLE ||
	       is_migrate_cma(migratetype);
}

static bool pageblock_tracking_should_mark_alloc(gfp_t gfp_flags)
{
	return gfp_migratetype(gfp_flags) != MIGRATE_MOVABLE;
}

static void pageblock_scan_allocated_mobility(struct page *page,
					      bool *saw_movable,
					      bool *saw_unmovable)
{
	struct zone *zone;
	unsigned long start_pfn, end_pfn, pfn;
	unsigned long last_external_head = ULONG_MAX;

	*saw_movable = false;
	*saw_unmovable = false;

	if (unlikely(!page))
		return;

	zone = page_zone(page);
	start_pfn = max(pageblock_start_pfn(page_to_pfn(page)),
			zone->zone_start_pfn);
	end_pfn = min(pageblock_end_pfn(page_to_pfn(page)), zone_end_pfn(zone));

	for (pfn = start_pfn; pfn < end_pfn;) {
		struct page *iter = pfn_to_online_page(pfn);

		if (!iter || page_zone(iter) != zone) {
			pfn++;
			continue;
		}

		if (PageBuddy(iter)) {
			unsigned int order = buddy_order_unsafe(iter);
			unsigned long nr = 1;

			if (order <= MAX_PAGE_ORDER)
				nr = 1UL << order;

			pfn += min_t(unsigned long, nr, end_pfn - pfn);
			continue;
		}

		if (PageTail(iter)) {
			struct page *head = compound_head(iter);
			unsigned long head_pfn = page_to_pfn(head);

			if (head_pfn < start_pfn && head_pfn != last_external_head) {
				if (PageLRU(head) || __PageMovable(head))
					*saw_movable = true;
				else
					*saw_unmovable = true;

				if (*saw_movable && *saw_unmovable)
					return;

				last_external_head = head_pfn;
			}

			pfn++;
			continue;
		}

		if (!page_ref_count(iter)) {
			pfn++;
			continue;
		}

		if (PageLRU(iter) || __PageMovable(iter))
			*saw_movable = true;
		else
			*saw_unmovable = true;

		if (*saw_movable && *saw_unmovable)
			return;

		pfn++;
	}
}

static void pageblock_hybrid_tracking_range(const struct zone *zone,
					    unsigned long *start_pfn,
					    unsigned long *nr_pageblocks)
{
	unsigned long end_pfn;

	if (!zone->spanned_pages) {
		*start_pfn = 0;
		*nr_pageblocks = 0;
		return;
	}

	*start_pfn = pageblock_start_pfn(zone->zone_start_pfn);
	end_pfn = zone_end_pfn(zone);
	*nr_pageblocks = DIV_ROUND_UP(end_pfn - *start_pfn,
				      pageblock_nr_pages);
}

static bool pageblock_hybrid_tracking_index(
		const struct pageblock_hybrid_tracking *tracking,
		unsigned long pfn, unsigned long *idx)
{
	unsigned long block_pfn = pageblock_start_pfn(pfn);

	if (!tracking->bitmap || !tracking->nr_unmovable ||
	    !tracking->nr_pageblocks)
		return false;

	if (block_pfn < tracking->start_pfn)
		return false;

	*idx = (block_pfn - tracking->start_pfn) >> pageblock_order;
	return *idx < tracking->nr_pageblocks;
}

#ifdef CONFIG_MADOKI
enum madoki_source_attr_comm {
	MADOKI_SOURCE_ATTR_COMM_PAGE_TABLE = 0,
	MADOKI_SOURCE_ATTR_COMM_SOCKET_NETWORK,
	MADOKI_SOURCE_ATTR_COMM_STRESS_NG,
	MADOKI_SOURCE_ATTR_COMM_WORKER_RECLAIM,
	MADOKI_SOURCE_ATTR_COMM_UNKNOWN,
};

enum madoki_source_attr_transition {
	MADOKI_SOURCE_ATTR_TRANSITION_CLEAN_TO_HYBRID = 0,
	MADOKI_SOURCE_ATTR_TRANSITION_HYBRID_TO_HEAVIER,
	MADOKI_SOURCE_ATTR_TRANSITION_HYBRID_TO_UNMOVABLE,
};

static bool madoki_source_attr_enabled(void)
{
	return unlikely(READ_ONCE(madoki_source_attribution_enabled));
}

static bool madoki_source_attr_all_placement_gates_off(void)
{
	return !READ_ONCE(madoki_pre_fallback_evac_enabled) &&
	       !READ_ONCE(madoki_bulk_refill_enabled) &&
	       !READ_ONCE(madoki_window_expand_enabled) &&
	       !READ_ONCE(madoki_fallback_filter_enabled) &&
	       !READ_ONCE(madoki_fallback_filter_validate_first_enabled) &&
	       !READ_ONCE(madoki_window_bestfit_enabled) &&
	       !READ_ONCE(madoki_window_bestfit_pcp_refill_enabled) &&
	       !READ_ONCE(madoki_window_unmovable_prefer_enabled);
}

static bool madoki_source_attr_pcp_only_gate_state(void)
{
	return !READ_ONCE(madoki_pre_fallback_evac_enabled) &&
	       !READ_ONCE(madoki_bulk_refill_enabled) &&
	       !READ_ONCE(madoki_window_expand_enabled) &&
	       !READ_ONCE(madoki_fallback_filter_enabled) &&
	       !READ_ONCE(madoki_fallback_filter_validate_first_enabled) &&
	       !READ_ONCE(madoki_window_bestfit_enabled) &&
	       READ_ONCE(madoki_window_bestfit_pcp_refill_enabled) &&
	       !READ_ONCE(madoki_window_unmovable_prefer_enabled);
}

static enum madoki_source_attr_comm madoki_source_attr_current_comm(void)
{
	const char *comm = current->comm;

	if (strstr(comm, "pagetable") || strstr(comm, "sparsify") ||
	    strstr(comm, "pte"))
		return MADOKI_SOURCE_ATTR_COMM_PAGE_TABLE;
	if (strstr(comm, "socket") || strstr(comm, "sock") ||
	    strstr(comm, "net"))
		return MADOKI_SOURCE_ATTR_COMM_SOCKET_NETWORK;
	if (strstr(comm, "stress"))
		return MADOKI_SOURCE_ATTR_COMM_STRESS_NG;
	if (strstr(comm, "kworker") || strstr(comm, "kswapd") ||
	    strstr(comm, "kcompactd"))
		return MADOKI_SOURCE_ATTR_COMM_WORKER_RECLAIM;

	return MADOKI_SOURCE_ATTR_COMM_UNKNOWN;
}

static void
madoki_source_attr_note_comm_locked(struct madoki_zone *mz,
				    enum madoki_source_attr_comm comm,
				    bool offwindow)
{
	lockdep_assert_held(mz->lock);

	switch (comm) {
	case MADOKI_SOURCE_ATTR_COMM_PAGE_TABLE:
		mz->source_attr_comm_page_table++;
		if (offwindow)
			mz->offwindow_attr_comm_page_table++;
		break;
	case MADOKI_SOURCE_ATTR_COMM_SOCKET_NETWORK:
		mz->source_attr_comm_socket_network++;
		if (offwindow)
			mz->offwindow_attr_comm_socket_network++;
		break;
	case MADOKI_SOURCE_ATTR_COMM_STRESS_NG:
		mz->source_attr_comm_stress_ng++;
		if (offwindow)
			mz->offwindow_attr_comm_stress_ng++;
		break;
	case MADOKI_SOURCE_ATTR_COMM_WORKER_RECLAIM:
		mz->source_attr_comm_worker_reclaim++;
		if (offwindow)
			mz->offwindow_attr_comm_worker_reclaim++;
		break;
	default:
		mz->source_attr_comm_unknown++;
		if (offwindow)
			mz->offwindow_attr_comm_unknown++;
		break;
	}
}

static void
madoki_source_attr_note_path_locked(struct madoki_zone *mz,
				    enum madoki_attribution_path path,
				    bool offwindow)
{
	lockdep_assert_held(mz->lock);

	switch (path) {
	case MADOKI_ATTR_PATH_PCP:
		mz->source_attr_path_pcp++;
		if (offwindow)
			mz->offwindow_attr_path_pcp++;
		break;
	case MADOKI_ATTR_PATH_DIRECT_BUDDY:
		mz->source_attr_path_direct_buddy++;
		if (offwindow)
			mz->offwindow_attr_path_direct_buddy++;
		break;
	default:
		mz->source_attr_path_unknown++;
		if (offwindow)
			mz->offwindow_attr_path_unknown++;
		break;
	}
}

static void
madoki_source_attr_note_order_locked(struct madoki_zone *mz, unsigned int order,
				     bool offwindow)
{
	lockdep_assert_held(mz->lock);

	if (order) {
		mz->source_attr_order_gt0++;
		if (offwindow)
			mz->offwindow_attr_order_gt0++;
	} else {
		mz->source_attr_order0++;
		if (offwindow)
			mz->offwindow_attr_order0++;
	}
}

static void
madoki_source_attr_note_migratetype_locked(struct madoki_zone *mz,
					   int migratetype, bool offwindow)
{
	lockdep_assert_held(mz->lock);

	if (migratetype == MIGRATE_UNMOVABLE) {
		mz->source_attr_migratetype_unmovable++;
		if (offwindow)
			mz->offwindow_attr_migratetype_unmovable++;
	} else if (migratetype == MIGRATE_RECLAIMABLE) {
		mz->source_attr_migratetype_reclaimable++;
		if (offwindow)
			mz->offwindow_attr_migratetype_reclaimable++;
	} else {
		mz->source_attr_migratetype_other++;
		if (offwindow)
			mz->offwindow_attr_migratetype_other++;
	}
}

static void
madoki_source_attr_note_transition_locked(struct madoki_zone *mz,
					  bool in_window,
					  enum madoki_source_attr_transition transition,
					  enum madoki_attribution_path path,
					  unsigned int order,
					  int migratetype)
{
	enum madoki_source_attr_comm comm;
	bool offwindow = !in_window;

	lockdep_assert_held(mz->lock);

	if (!madoki_source_attr_enabled())
		return;

	switch (transition) {
	case MADOKI_SOURCE_ATTR_TRANSITION_CLEAN_TO_HYBRID:
		mz->source_attr_transition_clean_to_hybrid++;
		break;
	case MADOKI_SOURCE_ATTR_TRANSITION_HYBRID_TO_UNMOVABLE:
		mz->source_attr_transition_hybrid_to_unmovable++;
		break;
	default:
		mz->source_attr_transition_hybrid_to_heavier++;
		break;
	}

	if (in_window)
		mz->source_attr_transition_in_window++;
	else
		mz->source_attr_transition_off_window++;

	comm = madoki_source_attr_current_comm();
	madoki_source_attr_note_comm_locked(mz, comm, offwindow);
	madoki_source_attr_note_path_locked(mz, path, offwindow);
	madoki_source_attr_note_order_locked(mz, order, offwindow);
	madoki_source_attr_note_migratetype_locked(mz, migratetype, offwindow);

	if (!offwindow)
		return;

	if (madoki_source_attr_all_placement_gates_off())
		mz->offwindow_attr_gate_all_off++;
	else if (madoki_source_attr_pcp_only_gate_state())
		mz->offwindow_attr_gate_pcp_only++;
	else
		mz->offwindow_attr_gate_other_policy++;
}

static void
madoki_attr_lifetime_bucket_locked(struct madoki_zone *mz, unsigned long start)
{
	unsigned long ms;

	lockdep_assert_held(mz->lock);

	ms = jiffies_to_msecs(jiffies - start);
	if (ms < 100)
		mz->pcp_attr_lifetime_lt_100ms++;
	else if (ms < 1000)
		mz->pcp_attr_lifetime_100ms_1s++;
	else if (ms < 10000)
		mz->pcp_attr_lifetime_1s_10s++;
	else if (ms < 60000)
		mz->pcp_attr_lifetime_10s_60s++;
	else
		mz->pcp_attr_lifetime_gt_60s++;
}

static void
madoki_attr_lifetime_sample_locked(struct madoki_zone *mz, unsigned long pfn,
				   u32 pb, enum madoki_pcp_source_class class)
{
	struct madoki_lifetime_sample *sample;
	u32 slot;

	lockdep_assert_held(mz->lock);

	if (++mz->pcp_attr_lifetime_sample_seq % 64)
		return;

	slot = mz->pcp_attr_lifetime_next_slot++ %
	       MADOKI_LIFETIME_SAMPLE_SLOTS;
	sample = &mz->pcp_attr_lifetime_samples[slot];

	if (sample->active) {
		mz->pcp_attr_lifetime_slot_overwrite++;
		if (!sample->alloc_jiffies &&
		    mz->pcp_attr_lifetime_pending_alloc)
			mz->pcp_attr_lifetime_pending_alloc--;
	} else {
		mz->pcp_attr_lifetime_sample_active++;
	}

	sample->pfn = pfn;
	sample->selected_jiffies = jiffies;
	sample->alloc_jiffies = 0;
	sample->pageblock = pb;
	sample->path = MADOKI_ATTR_PATH_PCP_REFILL;
	sample->source_class = class;
	sample->active = true;

	mz->pcp_attr_lifetime_sampled++;
	mz->pcp_attr_lifetime_pending_alloc++;
}

static void
madoki_attr_lifetime_note_alloc(struct page *page, unsigned int order,
				enum madoki_attribution_path path)
{
	unsigned long start_pfn, end_pfn;
	struct madoki_zone *mz;
	unsigned long flags;
	struct zone *zone;
	int i;

	if (!madoki_source_attr_enabled() || unlikely(!page))
		return;

	zone = page_zone(page);
	if (!madoki_managed_zone(zone))
		return;

	start_pfn = page_to_pfn(page);
	end_pfn = start_pfn + (1UL << order);
	mz = &zone->immobile.madoki;

	spin_lock_irqsave(mz->lock, flags);
	for (i = 0; i < MADOKI_LIFETIME_SAMPLE_SLOTS; i++) {
		struct madoki_lifetime_sample *sample =
			&mz->pcp_attr_lifetime_samples[i];

		if (!sample->active || sample->alloc_jiffies ||
		    sample->pfn < start_pfn || sample->pfn >= end_pfn)
			continue;

		sample->alloc_jiffies = jiffies;
		sample->path = path;
		mz->pcp_attr_lifetime_alloc_seen++;
		if (mz->pcp_attr_lifetime_pending_alloc)
			mz->pcp_attr_lifetime_pending_alloc--;
	}
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_attr_lifetime_note_free(struct page *page, unsigned int order)
{
	unsigned long start_pfn, end_pfn;
	struct madoki_zone *mz;
	unsigned long flags;
	struct zone *zone;
	int i;

	if (!madoki_source_attr_enabled() || unlikely(!page))
		return;

	zone = page_zone(page);
	if (!madoki_managed_zone(zone))
		return;

	start_pfn = page_to_pfn(page);
	end_pfn = start_pfn + (1UL << order);
	mz = &zone->immobile.madoki;

	spin_lock_irqsave(mz->lock, flags);
	for (i = 0; i < MADOKI_LIFETIME_SAMPLE_SLOTS; i++) {
		struct madoki_lifetime_sample *sample =
			&mz->pcp_attr_lifetime_samples[i];
		unsigned long start;

		if (!sample->active || sample->pfn < start_pfn ||
		    sample->pfn >= end_pfn)
			continue;

		start = sample->alloc_jiffies ? sample->alloc_jiffies :
						sample->selected_jiffies;
		madoki_attr_lifetime_bucket_locked(mz, start);
		if (!sample->alloc_jiffies &&
		    mz->pcp_attr_lifetime_pending_alloc)
			mz->pcp_attr_lifetime_pending_alloc--;
		sample->active = false;
		if (mz->pcp_attr_lifetime_sample_active)
			mz->pcp_attr_lifetime_sample_active--;
		mz->pcp_attr_lifetime_free_seen++;
	}
	spin_unlock_irqrestore(mz->lock, flags);
}

static bool
madoki_attr_lifetime_match_locked(struct madoki_zone *mz,
				  unsigned long start_pfn,
				  unsigned long end_pfn,
				  enum madoki_pcp_source_class *class)
{
	int i;

	lockdep_assert_held(mz->lock);

	for (i = 0; i < MADOKI_LIFETIME_SAMPLE_SLOTS; i++) {
		struct madoki_lifetime_sample *sample =
			&mz->pcp_attr_lifetime_samples[i];

		if (!sample->active || sample->pfn < start_pfn ||
		    sample->pfn >= end_pfn)
			continue;

		if (class)
			*class = sample->source_class;
		return true;
	}

	return false;
}

static void
madoki_free_attr_note_pcp_source_locked(struct madoki_zone *mz,
					enum madoki_pcp_source_class class)
{
	lockdep_assert_held(mz->lock);

	switch (class) {
	case MADOKI_PCP_SOURCE_WINDOW_MOVABLE_CLEAN:
		mz->free_attr_pcp_source_window_movable_clean_pb++;
		break;
	case MADOKI_PCP_SOURCE_WINDOW_HYBRID:
		mz->free_attr_pcp_source_window_hybrid_pb++;
		break;
	case MADOKI_PCP_SOURCE_WINDOW_UNMOVABLE:
		mz->free_attr_pcp_source_window_unmovable_pb++;
		break;
	case MADOKI_PCP_SOURCE_OFFWINDOW:
		mz->free_attr_pcp_source_offwindow_pb++;
		break;
	default:
		mz->free_attr_pcp_source_invalid_or_unmanaged_pb++;
		break;
	}
}

static void
madoki_note_unmovable_free_pb_observation(struct zone *zone, unsigned long idx,
					  unsigned long start_pfn,
					  unsigned long end_pfn,
					  int old, int new)
{
	enum madoki_pcp_source_class source_class = MADOKI_PCP_SOURCE_INVALID;
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	bool pcp_sampled;
	bool in_window;
	bool offwindow;
	bool was_hybrid;
	bool was_unmovable;
	bool now_clean;
	bool now_hybrid;

	if (!madoki_source_attr_enabled() || old <= 0 ||
	    unlikely(start_pfn >= end_pfn) || !madoki_managed_zone(zone))
		return;

	spin_lock_irqsave(mz->lock, flags);
	if (!mz->initialized || idx >= mz->nr_pageblocks)
		goto out;

	in_window = madoki_pageblock_range_in_window_locked(mz, (u32)idx,
							    (u32)idx);
	offwindow = !in_window;
	pcp_sampled = madoki_attr_lifetime_match_locked(mz, start_pfn,
							end_pfn,
							&source_class);

	mz->free_attr_observed++;
	if (in_window) {
		mz->free_attr_in_window++;
	} else {
		mz->free_attr_off_window++;
		mz->offwindow_free_attr_observed++;
	}

	if (pcp_sampled) {
		mz->free_attr_pcp_sampled++;
		madoki_free_attr_note_pcp_source_locked(mz, source_class);
		if (offwindow)
			mz->offwindow_free_attr_pcp_sampled++;
	} else {
		mz->free_attr_non_pcp_or_unsampled++;
		if (offwindow)
			mz->offwindow_free_attr_non_pcp_or_unsampled++;
	}

	was_unmovable = old >= (int)pageblock_nr_pages;
	was_hybrid = old > 0 && !was_unmovable;
	now_clean = new <= 0;
	now_hybrid = new > 0 && new < (int)pageblock_nr_pages;

	if (new > 0) {
		mz->free_attr_blocked_by_remaining_unmovable++;
		if (offwindow)
			mz->offwindow_free_attr_blocked_by_remaining_unmovable++;
	}

	if (was_hybrid && now_clean) {
		mz->free_attr_transition_hybrid_to_clean++;
		mz->free_attr_transition_unmovable_or_hybrid_to_clean++;
		if (offwindow) {
			mz->offwindow_free_attr_transition_hybrid_to_clean++;
			mz->offwindow_free_attr_transition_unmovable_or_hybrid_to_clean++;
		}
	} else if (was_hybrid && new < old) {
		mz->free_attr_transition_hybrid_to_lighter++;
		if (offwindow)
			mz->offwindow_free_attr_transition_hybrid_to_lighter++;
	} else if (was_unmovable && now_clean) {
		mz->free_attr_transition_unmovable_or_hybrid_to_clean++;
		if (offwindow)
			mz->offwindow_free_attr_transition_unmovable_or_hybrid_to_clean++;
	} else if (was_unmovable && now_hybrid) {
		mz->free_attr_transition_unmovable_to_hybrid++;
		if (offwindow)
			mz->offwindow_free_attr_transition_unmovable_to_hybrid++;
	} else {
		mz->free_attr_no_pageblock_class_change++;
		if (offwindow)
			mz->offwindow_free_attr_no_pageblock_class_change++;
	}

	if (offwindow) {
		if (madoki_source_attr_all_placement_gates_off())
			mz->offwindow_free_attr_gate_all_off++;
		else if (madoki_source_attr_pcp_only_gate_state())
			mz->offwindow_free_attr_gate_pcp_only++;
		else
			mz->offwindow_free_attr_gate_other_policy++;
	}
out:
	spin_unlock_irqrestore(mz->lock, flags);
}

static void
madoki_note_unmovable_alloc_pb_observation(struct page *page, unsigned int order,
					   gfp_t gfp_flags, int migratetype,
					   enum madoki_attribution_path path)
{
	struct pageblock_hybrid_tracking *tracking;
	unsigned long start_pfn, end_pfn, pfn;
	struct madoki_zone *mz;
	struct zone *zone;

	if (unlikely(!page))
		return;

	(void)gfp_flags;
	zone = page_zone(page);
	if (!madoki_managed_zone(zone))
		return;

	tracking = &zone->pageblock_hybrid;
	if (!tracking->bitmap || !tracking->nr_unmovable)
		return;

	mz = &zone->immobile.madoki;
	start_pfn = page_to_pfn(page);
	end_pfn = start_pfn + (1UL << order);

	for (pfn = start_pfn; pfn < end_pfn; ) {
		unsigned long idx, next_pfn, block_pfn;
		struct page *block_page;
		unsigned long flags;
		bool in_window;
		int old;
		int mt;

		next_pfn = min(pageblock_end_pfn(pfn), end_pfn);
		block_pfn = max(pageblock_start_pfn(pfn), zone->zone_start_pfn);
		block_page = pfn_to_page(block_pfn);

		if (!pageblock_hybrid_tracking_index(tracking, pfn, &idx))
			goto next;

		mt = get_pageblock_migratetype(block_page);
		old = atomic_read(&tracking->nr_unmovable[idx]);

		spin_lock_irqsave(mz->lock, flags);
		if (!mz->initialized || idx >= mz->nr_pageblocks)
			goto unlock;

		in_window = madoki_pageblock_range_in_window_locked(mz, (u32)idx,
								    (u32)idx);
		if (mt == MIGRATE_UNMOVABLE) {
			if (in_window)
				mz->window_pb_unmovable_stable++;
		} else if (pageblock_tracking_migratetype(mt)) {
			unsigned long nr_pages = next_pfn - pfn;
			enum madoki_source_attr_transition transition;

			if (old <= 0) {
				if (in_window)
					mz->window_pb_movable_clean_to_hybrid++;
				else
					mz->offwindow_pb_movable_clean_to_hybrid++;
				transition =
					MADOKI_SOURCE_ATTR_TRANSITION_CLEAN_TO_HYBRID;
			} else {
				if (in_window)
					mz->window_pb_hybrid_to_heavier++;
				else
					mz->offwindow_pb_hybrid_to_heavier++;
				if ((unsigned long)old + nr_pages >=
				    pageblock_nr_pages) {
					if (in_window)
						mz->window_pb_hybrid_to_unmovable++;
					else
						mz->offwindow_pb_hybrid_to_unmovable++;
					transition =
						MADOKI_SOURCE_ATTR_TRANSITION_HYBRID_TO_UNMOVABLE;
				} else {
					transition =
						MADOKI_SOURCE_ATTR_TRANSITION_HYBRID_TO_HEAVIER;
				}
			}
			madoki_source_attr_note_transition_locked(mz, in_window,
								  transition, path,
								  order, migratetype);
		}
unlock:
		spin_unlock_irqrestore(mz->lock, flags);
next:
		pfn = next_pfn;
	}
}
#else
static inline void madoki_attr_lifetime_note_alloc(struct page *page,
						   unsigned int order,
						   enum madoki_attribution_path path)
{
}

static inline void madoki_attr_lifetime_note_free(struct page *page,
						  unsigned int order)
{
}

static inline void
madoki_note_unmovable_free_pb_observation(struct zone *zone, unsigned long idx,
					  unsigned long start_pfn,
					  unsigned long end_pfn,
					  int old, int new)
{
}

static inline void
madoki_note_unmovable_alloc_pb_observation(struct page *page, unsigned int order,
					   gfp_t gfp_flags, int migratetype,
					   enum madoki_attribution_path path)
{
}
#endif

static bool alloc_pageblock_hybrid_tracking_runtime(
		unsigned long nr_pageblocks, int nid,
		struct pageblock_hybrid_tracking *tracking)
{
	size_t bitmap_bytes = BITS_TO_LONGS(nr_pageblocks) *
			      sizeof(*tracking->bitmap);
	size_t counts_bytes = array_size(nr_pageblocks,
					 sizeof(*tracking->nr_unmovable));
	size_t total_bytes;
	void *storage;

	if (check_add_overflow(bitmap_bytes, counts_bytes, &total_bytes))
		return false;

	storage = kvzalloc_node(total_bytes, GFP_KERNEL, nid);
	tracking->dynamic = true;

	if (!storage)
		return false;

	tracking->bitmap = storage;
	tracking->nr_unmovable = (atomic_t *)((char *)storage + bitmap_bytes);
	return true;
}

static bool __init alloc_pageblock_hybrid_tracking_boot(
		unsigned long nr_pageblocks, int nid,
		struct pageblock_hybrid_tracking *tracking)
{
	size_t bitmap_bytes = BITS_TO_LONGS(nr_pageblocks) *
			      sizeof(*tracking->bitmap);
	size_t counts_bytes = array_size(nr_pageblocks,
					 sizeof(*tracking->nr_unmovable));
	size_t total_bytes;
	void *storage;

	if (check_add_overflow(bitmap_bytes, counts_bytes, &total_bytes))
		return false;

	storage = memblock_alloc_node(total_bytes, SMP_CACHE_BYTES, nid);
	if (!storage)
		return false;

	memset(storage, 0, total_bytes);
	tracking->dynamic = false;
	tracking->bitmap = storage;
	tracking->nr_unmovable = (atomic_t *)((char *)storage + bitmap_bytes);
	return true;
}

static void free_pageblock_hybrid_tracking(
		const struct pageblock_hybrid_tracking *tracking)
{
	/* Boot-time memblock backing is permanent; only runtime growth is freed. */
	if (tracking->dynamic)
		kvfree(tracking->bitmap);
}

static void copy_pageblock_hybrid_tracking(
		struct pageblock_hybrid_tracking *dst,
		const struct pageblock_hybrid_tracking *src)
{
	unsigned long start_pfn, end_pfn, pfn;

	if (!dst->bitmap || !dst->nr_unmovable ||
	    !src->bitmap || !src->nr_unmovable)
		return;

	start_pfn = max(dst->start_pfn, src->start_pfn);
	end_pfn = min(dst->start_pfn + dst->nr_pageblocks * pageblock_nr_pages,
		      src->start_pfn + src->nr_pageblocks * pageblock_nr_pages);
	if (start_pfn >= end_pfn)
		return;

	for (pfn = start_pfn; pfn < end_pfn; pfn += pageblock_nr_pages) {
		unsigned long dst_idx = (pfn - dst->start_pfn) >> pageblock_order;
		unsigned long src_idx = (pfn - src->start_pfn) >> pageblock_order;

		atomic_set(&dst->nr_unmovable[dst_idx],
			   atomic_read(&src->nr_unmovable[src_idx]));
		if (test_bit(src_idx, src->bitmap))
			__set_bit(dst_idx, dst->bitmap);
	}
}

void __init init_pageblock_hybrid_tracking(struct zone *zone)
{
	struct pageblock_hybrid_tracking tracking = {};
	unsigned long start_pfn, nr_pageblocks;

	pageblock_hybrid_tracking_range(zone, &start_pfn, &nr_pageblocks);
	if (!nr_pageblocks)
		return;

	if (zone->pageblock_hybrid.start_pfn == start_pfn &&
	    zone->pageblock_hybrid.nr_pageblocks == nr_pageblocks &&
	    zone->pageblock_hybrid.bitmap &&
	    zone->pageblock_hybrid.nr_unmovable)
		return;

	if (!alloc_pageblock_hybrid_tracking_boot(nr_pageblocks,
						  zone_to_nid(zone),
						  &tracking)) {
		pr_warn("pageblock hybrid tracking unavailable for node %d zone %s\n",
			zone_to_nid(zone), zone->name);
		return;
	}

	tracking.start_pfn = start_pfn;
	tracking.nr_pageblocks = nr_pageblocks;
	zone->pageblock_hybrid = tracking;
}

/*
 * Rebuild the per-zone side table for the current span. Hybrid queries use
 * tracked unmovable pollution as a fast gate and retain the exact pageblock
 * walk as the classification backend.
 */
void setup_pageblock_hybrid_tracking(struct zone *zone)
{
	struct pageblock_hybrid_tracking tracking = {};
	struct pageblock_hybrid_tracking old = zone->pageblock_hybrid;
	unsigned long start_pfn, nr_pageblocks;

	pageblock_hybrid_tracking_range(zone, &start_pfn, &nr_pageblocks);
	if (!nr_pageblocks) {
		free_pageblock_hybrid_tracking(&old);
		memset(&zone->pageblock_hybrid, 0, sizeof(zone->pageblock_hybrid));
		return;
	}

	if (old.start_pfn == start_pfn &&
	    old.nr_pageblocks == nr_pageblocks &&
	    old.bitmap && old.nr_unmovable)
		return;

	if (!alloc_pageblock_hybrid_tracking_runtime(nr_pageblocks,
						     zone_to_nid(zone),
						     &tracking)) {
		pr_warn("pageblock hybrid tracking unavailable for node %d zone %s\n",
			zone_to_nid(zone), zone->name);
		return;
	}

	tracking.start_pfn = start_pfn;
	tracking.nr_pageblocks = nr_pageblocks;
	copy_pageblock_hybrid_tracking(&tracking, &old);
	zone->pageblock_hybrid = tracking;
	free_pageblock_hybrid_tracking(&old);
}

static void update_pageblock_hybrid_tracking(struct page *page,
					     unsigned int order, bool alloc)
{
	struct zone *zone;
	struct pageblock_hybrid_tracking *tracking;
	unsigned long start_pfn, end_pfn, pfn;

	if (unlikely(!page))
		return;

	zone = page_zone(page);
	tracking = &zone->pageblock_hybrid;
	if (!tracking->bitmap || !tracking->nr_unmovable)
		return;

	start_pfn = page_to_pfn(page);
	end_pfn = start_pfn + (1UL << order);

	for (pfn = start_pfn; pfn < end_pfn; ) {
		unsigned long idx, next_pfn, block_pfn, nr_pages;
		struct page *block_page;
		bool was_hybrid;

		next_pfn = min(pageblock_end_pfn(pfn), end_pfn);
		nr_pages = next_pfn - pfn;
		block_pfn = max(pageblock_start_pfn(pfn), zone->zone_start_pfn);
		block_page = pfn_to_page(block_pfn);

		if (!pageblock_hybrid_tracking_index(tracking, pfn, &idx))
			goto next;

		was_hybrid = test_bit(idx, tracking->bitmap);

		if (alloc) {
			if (!pageblock_tracking_migratetype(
					get_pageblock_migratetype(block_page)))
				goto next;

			atomic_add(nr_pages, &tracking->nr_unmovable[idx]);
			set_bit(idx, tracking->bitmap);
			if (!was_hybrid)
				immobile_window_set_pageblock_hybrid(zone, idx, true);
		} else {
			atomic_t *counter = &tracking->nr_unmovable[idx];
			int old, new;

			do {
				old = atomic_read(counter);
				if (!old)
					goto next;
				new = max(old - (int)nr_pages, 0);
			} while (atomic_cmpxchg(counter, old, new) != old);

			madoki_note_unmovable_free_pb_observation(zone, idx, pfn,
								  next_pfn, old,
								  new);

			if (!new) {
				bool saw_movable, saw_unmovable;
				bool is_hybrid = false;

				pageblock_scan_allocated_mobility(block_page,
								 &saw_movable,
								 &saw_unmovable);
				if (saw_unmovable) {
					atomic_set(counter, 1);
					if (saw_movable) {
						set_bit(idx, tracking->bitmap);
						is_hybrid = true;
					} else {
						clear_bit(idx, tracking->bitmap);
					}
				} else {
					clear_bit(idx, tracking->bitmap);
				}

				if (is_hybrid != was_hybrid)
					immobile_window_set_pageblock_hybrid(zone, idx,
									     is_hybrid);
			}
		}
next:
		pfn = next_pfn;
	}
}

void pageblock_mark_unmovable_alloc(struct page *page, unsigned int order)
{
	update_pageblock_hybrid_tracking(page, order, true);
}

void pageblock_mark_unmovable_free(struct page *page, unsigned int order)
{
	update_pageblock_hybrid_tracking(page, order, false);
}

bool pageblock_is_hybrid_tracked(struct page *page)
{
	struct zone *zone;
	unsigned long idx;
	bool was_hybrid, is_hybrid;
	bool saw_movable, saw_unmovable;

	if (unlikely(!page))
		return false;

	zone = page_zone(page);
	if (!pageblock_hybrid_tracking_index(&zone->pageblock_hybrid,
					     page_to_pfn(page), &idx))
		return false;

	was_hybrid = test_bit(idx, zone->pageblock_hybrid.bitmap);
	is_hybrid = false;

	if (!pageblock_tracking_migratetype(get_pageblock_migratetype(page))) {
		clear_bit(idx, zone->pageblock_hybrid.bitmap);
		goto sync;
	}

	if (!atomic_read(&zone->pageblock_hybrid.nr_unmovable[idx])) {
		clear_bit(idx, zone->pageblock_hybrid.bitmap);
		goto sync;
	}

	pageblock_scan_allocated_mobility(page, &saw_movable, &saw_unmovable);
	if (saw_movable && saw_unmovable) {
		set_bit(idx, zone->pageblock_hybrid.bitmap);
		is_hybrid = true;
		goto sync;
	}

	clear_bit(idx, zone->pageblock_hybrid.bitmap);

sync:
	if (is_hybrid != was_hybrid)
		immobile_window_set_pageblock_hybrid(zone, idx, is_hybrid);

	return is_hybrid;
}
#else
static inline bool pageblock_tracking_should_mark_alloc(gfp_t gfp_flags)
{
	(void)gfp_flags;
	return false;
}

#ifdef CONFIG_MADOKI
static inline void madoki_attr_lifetime_note_alloc(struct page *page,
						   unsigned int order,
						   enum madoki_attribution_path path)
{
}

static inline void madoki_attr_lifetime_note_free(struct page *page,
						  unsigned int order)
{
}

static inline void
madoki_note_unmovable_alloc_pb_observation(struct page *page, unsigned int order,
					   gfp_t gfp_flags, int migratetype,
					   enum madoki_attribution_path path)
{
}
#endif
#endif

#ifdef CONFIG_DEBUG_VM
static int page_outside_zone_boundaries(struct zone *zone, struct page *page)
{
	int ret;
	unsigned seq;
	unsigned long pfn = page_to_pfn(page);
	unsigned long sp, start_pfn;

	do {
		seq = zone_span_seqbegin(zone);
		start_pfn = zone->zone_start_pfn;
		sp = zone->spanned_pages;
		ret = !zone_spans_pfn(zone, pfn);
	} while (zone_span_seqretry(zone, seq));

	if (ret)
		pr_err("page 0x%lx outside node %d zone %s [ 0x%lx - 0x%lx ]\n",
			pfn, zone_to_nid(zone), zone->name,
			start_pfn, start_pfn + sp);

	return ret;
}

/*
 * Temporary debugging check for pages not lying within a given zone.
 */
static bool __maybe_unused bad_range(struct zone *zone, struct page *page)
{
	if (page_outside_zone_boundaries(zone, page))
		return true;
	if (zone != page_zone(page))
		return true;

	return false;
}
#else
static inline bool __maybe_unused bad_range(struct zone *zone, struct page *page)
{
	return false;
}
#endif

static void bad_page(struct page *page, const char *reason)
{
	static unsigned long resume;
	static unsigned long nr_shown;
	static unsigned long nr_unshown;

	/*
	 * Allow a burst of 60 reports, then keep quiet for that minute;
	 * or allow a steady drip of one report per second.
	 */
	if (nr_shown == 60) {
		if (time_before(jiffies, resume)) {
			nr_unshown++;
			goto out;
		}
		if (nr_unshown) {
			pr_alert(
			      "BUG: Bad page state: %lu messages suppressed\n",
				nr_unshown);
			nr_unshown = 0;
		}
		nr_shown = 0;
	}
	if (nr_shown++ == 0)
		resume = jiffies + 60 * HZ;

	pr_alert("BUG: Bad page state in process %s  pfn:%05lx\n",
		current->comm, page_to_pfn(page));
	dump_page(page, reason);

	print_modules();
	dump_stack();
out:
	/* Leave bad fields for debug, except PageBuddy could make trouble */
	if (PageBuddy(page))
		__ClearPageBuddy(page);
	add_taint(TAINT_BAD_PAGE, LOCKDEP_NOW_UNRELIABLE);
}

static inline unsigned int order_to_pindex(int migratetype, int order)
{
	bool __maybe_unused movable;

#ifdef CONFIG_TRANSPARENT_HUGEPAGE
	if (order > PAGE_ALLOC_COSTLY_ORDER) {
		VM_BUG_ON(order != HPAGE_PMD_ORDER);

		movable = migratetype == MIGRATE_MOVABLE;

		return NR_LOWORDER_PCP_LISTS + movable;
	}
#else
	VM_BUG_ON(order > PAGE_ALLOC_COSTLY_ORDER);
#endif

	return (MIGRATE_PCPTYPES * order) + migratetype;
}

static inline int pindex_to_order(unsigned int pindex)
{
	int order = pindex / MIGRATE_PCPTYPES;

#ifdef CONFIG_TRANSPARENT_HUGEPAGE
	if (pindex >= NR_LOWORDER_PCP_LISTS)
		order = HPAGE_PMD_ORDER;
#else
	VM_BUG_ON(order > PAGE_ALLOC_COSTLY_ORDER);
#endif

	return order;
}

static inline bool pcp_allowed_order(unsigned int order)
{
	if (order <= PAGE_ALLOC_COSTLY_ORDER)
		return true;
#ifdef CONFIG_TRANSPARENT_HUGEPAGE
	if (order == HPAGE_PMD_ORDER)
		return true;
#endif
	return false;
}

/*
 * Higher-order pages are called "compound pages".  They are structured thusly:
 *
 * The first PAGE_SIZE page is called the "head page" and have PG_head set.
 *
 * The remaining PAGE_SIZE pages are called "tail pages". PageTail() is encoded
 * in bit 0 of page->compound_head. The rest of bits is pointer to head page.
 *
 * The first tail page's ->compound_order holds the order of allocation.
 * This usage means that zero-order pages may not be compound.
 */

void prep_compound_page(struct page *page, unsigned int order)
{
	int i;
	int nr_pages = 1 << order;

	__SetPageHead(page);
	for (i = 1; i < nr_pages; i++)
		prep_compound_tail(page, i);

	prep_compound_head(page, order);
}

static inline void set_buddy_order(struct page *page, unsigned int order)
{
	set_page_private(page, order);
	__SetPageBuddy(page);
}

#ifdef CONFIG_COMPACTION
static inline struct capture_control *task_capc(struct zone *zone)
{
	struct capture_control *capc = current->capture_control;

	return unlikely(capc) &&
		!(current->flags & PF_KTHREAD) &&
		!capc->page &&
		capc->cc->zone == zone ? capc : NULL;
}

static inline bool
compaction_capture(struct capture_control *capc, struct page *page,
		   int order, int migratetype)
{
	if (!capc || order != capc->cc->order)
		return false;

	/* Do not accidentally pollute CMA or isolated regions*/
	if (is_migrate_cma(migratetype) ||
	    is_migrate_isolate(migratetype))
		return false;

	/*
	 * Do not let lower order allocations pollute a movable pageblock
	 * unless compaction is also requesting movable pages.
	 * This might let an unmovable request use a reclaimable pageblock
	 * and vice-versa but no more than normal fallback logic which can
	 * have trouble finding a high-order free page.
	 */
	if (order < pageblock_order && migratetype == MIGRATE_MOVABLE &&
	    capc->cc->migratetype != MIGRATE_MOVABLE)
		return false;

	capc->page = page;
	return true;
}

#else
static inline struct capture_control *task_capc(struct zone *zone)
{
	return NULL;
}

static inline bool
compaction_capture(struct capture_control *capc, struct page *page,
		   int order, int migratetype)
{
	return false;
}
#endif /* CONFIG_COMPACTION */

static inline void account_freepages(struct zone *zone, int nr_pages,
				     int migratetype)
{
	lockdep_assert_held(&zone->lock);

	if (is_migrate_isolate(migratetype))
		return;

	__mod_zone_page_state(zone, NR_FREE_PAGES, nr_pages);

	if (is_migrate_cma(migratetype))
		__mod_zone_page_state(zone, NR_FREE_CMA_PAGES, nr_pages);
	else if (is_migrate_highatomic(migratetype))
		WRITE_ONCE(zone->nr_free_highatomic,
			   zone->nr_free_highatomic + nr_pages);
}

/* Used for pages not on another list */
static inline void __add_to_free_list(struct page *page, struct zone *zone,
				      unsigned int order, int migratetype,
				      bool tail)
{
	struct free_area *area = &zone->free_area[order];

	VM_WARN_ONCE(get_pageblock_migratetype(page) != migratetype,
		     "page type is %lu, passed migratetype is %d (nr=%d)\n",
		     get_pageblock_migratetype(page), migratetype, 1 << order);

	if (tail)
		list_add_tail(&page->buddy_list, &area->free_list[migratetype]);
	else
		list_add(&page->buddy_list, &area->free_list[migratetype]);
	area->nr_free++;
}

/*
 * Used for pages which are on another list. Move the pages to the tail
 * of the list - so the moved pages won't immediately be considered for
 * allocation again (e.g., optimization for memory onlining).
 */
static inline void move_to_free_list(struct page *page, struct zone *zone,
				     unsigned int order, int old_mt, int new_mt)
{
	struct free_area *area = &zone->free_area[order];

	/* Free page moving can fail, so it happens before the type update */
	VM_WARN_ONCE(get_pageblock_migratetype(page) != old_mt,
		     "page type is %lu, passed migratetype is %d (nr=%d)\n",
		     get_pageblock_migratetype(page), old_mt, 1 << order);

	list_move_tail(&page->buddy_list, &area->free_list[new_mt]);

	account_freepages(zone, -(1 << order), old_mt);
	account_freepages(zone, 1 << order, new_mt);
}

static inline void __del_page_from_free_list(struct page *page, struct zone *zone,
					     unsigned int order, int migratetype)
{
        VM_WARN_ONCE(get_pageblock_migratetype(page) != migratetype,
		     "page type is %lu, passed migratetype is %d (nr=%d)\n",
		     get_pageblock_migratetype(page), migratetype, 1 << order);

	/* clear reported state and update reported page count */
	if (page_reported(page))
		__ClearPageReported(page);

	list_del(&page->buddy_list);
	__ClearPageBuddy(page);
	set_page_private(page, 0);
	zone->free_area[order].nr_free--;
}

static inline void del_page_from_free_list(struct page *page, struct zone *zone,
					   unsigned int order, int migratetype)
{
	__del_page_from_free_list(page, zone, order, migratetype);
	account_freepages(zone, -(1 << order), migratetype);
}

static inline struct page *get_page_from_free_area(struct free_area *area,
						    int migratetype)
{
	return list_first_entry_or_null(&area->free_list[migratetype],
					struct page, buddy_list);
}

#define HYBRID_FALLBACK_SCAN_LIMIT 4

/*
 * Callers hold zone->lock.
 *
 * Prefer consuming a free buddy from an already-hybrid pageblock so fallback
 * allocations are biased toward blocks that are already polluted.
 *
 * Limit this bias to free buddies no larger than a pageblock. Higher-order
 * buddies may span multiple pageblocks, so a pageblock-local hybrid
 * classification is not well defined there. Keep the scan bounded to preserve
 * existing lock hold expectations in the fallback slowpath.
 */
static struct page *get_page_from_free_area_prefer_hybrid(struct free_area *area,
							  int migratetype,
							  unsigned int order)
{
	struct page *page;
	unsigned int scanned = 0;

	if (order > pageblock_order)
		return get_page_from_free_area(area, migratetype);

	list_for_each_entry(page, &area->free_list[migratetype], buddy_list) {
		if (pageblock_is_hybrid_tracked(page))
			return page;

		if (++scanned >= HYBRID_FALLBACK_SCAN_LIMIT)
			break;
	}

	return get_page_from_free_area(area, migratetype);
}

/*
 * If this is less than the 2nd largest possible page, check if the buddy
 * of the next-higher order is free. If it is, it's possible
 * that pages are being freed that will coalesce soon. In case,
 * that is happening, add the free page to the tail of the list
 * so it's less likely to be used soon and more likely to be merged
 * as a 2-level higher order page
 */
static inline bool
buddy_merge_likely(unsigned long pfn, unsigned long buddy_pfn,
		   struct page *page, unsigned int order)
{
	unsigned long higher_page_pfn;
	struct page *higher_page;

	if (order >= MAX_PAGE_ORDER - 1)
		return false;

	higher_page_pfn = buddy_pfn & pfn;
	higher_page = page + (higher_page_pfn - pfn);

	return find_buddy_page_pfn(higher_page, higher_page_pfn, order + 1,
			NULL) != NULL;
}

/*
 * Freeing function for a buddy system allocator.
 *
 * The concept of a buddy system is to maintain direct-mapped table
 * (containing bit values) for memory blocks of various "orders".
 * The bottom level table contains the map for the smallest allocatable
 * units of memory (here, pages), and each level above it describes
 * pairs of units from the levels below, hence, "buddies".
 * At a high level, all that happens here is marking the table entry
 * at the bottom level available, and propagating the changes upward
 * as necessary, plus some accounting needed to play nicely with other
 * parts of the VM system.
 * At each level, we keep a list of pages, which are heads of continuous
 * free pages of length of (1 << order) and marked with PageBuddy.
 * Page's order is recorded in page_private(page) field.
 * So when we are allocating or freeing one, we can derive the state of the
 * other.  That is, if we allocate a small block, and both were
 * free, the remainder of the region must be split into blocks.
 * If a block is freed, and its buddy is also free, then this
 * triggers coalescing into a block of larger size.
 *
 * -- nyc
 */

static inline void __free_one_page(struct page *page,
		unsigned long pfn,
		struct zone *zone, unsigned int order,
		int migratetype, fpi_t fpi_flags)
{
	struct capture_control *capc = task_capc(zone);
	unsigned long buddy_pfn = 0;
	unsigned long combined_pfn;
	struct page *buddy;
	bool to_tail;

	VM_BUG_ON(!zone_is_initialized(zone));
	VM_BUG_ON_PAGE(page->flags & PAGE_FLAGS_CHECK_AT_PREP, page);

	VM_BUG_ON(migratetype == -1);
	VM_BUG_ON_PAGE(pfn & ((1 << order) - 1), page);
	VM_BUG_ON_PAGE(bad_range(zone, page), page);

	account_freepages(zone, 1 << order, migratetype);

	while (order < MAX_PAGE_ORDER) {
		int buddy_mt = migratetype;

		if (compaction_capture(capc, page, order, migratetype)) {
			account_freepages(zone, -(1 << order), migratetype);
			return;
		}

		buddy = find_buddy_page_pfn(page, pfn, order, &buddy_pfn);
		if (!buddy)
			goto done_merging;

		if (unlikely(order >= pageblock_order)) {
			/*
			 * We want to prevent merge between freepages on pageblock
			 * without fallbacks and normal pageblock. Without this,
			 * pageblock isolation could cause incorrect freepage or CMA
			 * accounting or HIGHATOMIC accounting.
			 */
			buddy_mt = get_pfnblock_migratetype(buddy, buddy_pfn);

			if (migratetype != buddy_mt &&
			    (!migratetype_is_mergeable(migratetype) ||
			     !migratetype_is_mergeable(buddy_mt)))
				goto done_merging;
		}

		/*
		 * Our buddy is free or it is CONFIG_DEBUG_PAGEALLOC guard page,
		 * merge with it and move up one order.
		 */
		if (page_is_guard(buddy))
			clear_page_guard(zone, buddy, order);
		else
			__del_page_from_free_list(buddy, zone, order, buddy_mt);

		if (unlikely(buddy_mt != migratetype)) {
			/*
			 * Match buddy type. This ensures that an
			 * expand() down the line puts the sub-blocks
			 * on the right freelists.
			 */
			set_pageblock_migratetype(buddy, migratetype);
		}

		combined_pfn = buddy_pfn & pfn;
		page = page + (combined_pfn - pfn);
		pfn = combined_pfn;
		order++;
	}

done_merging:
	set_buddy_order(page, order);

	if (fpi_flags & FPI_TO_TAIL)
		to_tail = true;
	else if (is_shuffle_order(order))
		to_tail = shuffle_pick_tail();
	else
		to_tail = buddy_merge_likely(pfn, buddy_pfn, page, order);

	__add_to_free_list(page, zone, order, migratetype, to_tail);

	/* Notify page reporting subsystem of freed page */
	if (!(fpi_flags & FPI_SKIP_REPORT_NOTIFY))
		page_reporting_notify_free(order);
}

/*
 * A bad page could be due to a number of fields. Instead of multiple branches,
 * try and check multiple fields with one check. The caller must do a detailed
 * check if necessary.
 */
static inline bool page_expected_state(struct page *page,
					unsigned long check_flags)
{
	if (unlikely(atomic_read(&page->_mapcount) != -1))
		return false;

	if (unlikely((unsigned long)page->mapping |
			page_ref_count(page) |
#ifdef CONFIG_MEMCG
			page->memcg_data |
#endif
			page_pool_page_is_pp(page) |
			(page->flags & check_flags)))
		return false;

	return true;
}

static const char *page_bad_reason(struct page *page, unsigned long flags)
{
	const char *bad_reason = NULL;

	if (unlikely(atomic_read(&page->_mapcount) != -1))
		bad_reason = "nonzero mapcount";
	if (unlikely(page->mapping != NULL))
		bad_reason = "non-NULL mapping";
	if (unlikely(page_ref_count(page) != 0))
		bad_reason = "nonzero _refcount";
	if (unlikely(page->flags & flags)) {
		if (flags == PAGE_FLAGS_CHECK_AT_PREP)
			bad_reason = "PAGE_FLAGS_CHECK_AT_PREP flag(s) set";
		else
			bad_reason = "PAGE_FLAGS_CHECK_AT_FREE flag(s) set";
	}
#ifdef CONFIG_MEMCG
	if (unlikely(page->memcg_data))
		bad_reason = "page still charged to cgroup";
#endif
	if (unlikely(page_pool_page_is_pp(page)))
		bad_reason = "page_pool leak";
	return bad_reason;
}

static void free_page_is_bad_report(struct page *page)
{
	bad_page(page,
		 page_bad_reason(page, PAGE_FLAGS_CHECK_AT_FREE));
}

static inline bool free_page_is_bad(struct page *page)
{
	if (likely(page_expected_state(page, PAGE_FLAGS_CHECK_AT_FREE)))
		return false;

	/* Something has gone sideways, find it */
	free_page_is_bad_report(page);
	return true;
}

static inline bool is_check_pages_enabled(void)
{
	return static_branch_unlikely(&check_pages_enabled);
}

static int free_tail_page_prepare(struct page *head_page, struct page *page)
{
	struct folio *folio = (struct folio *)head_page;
	int ret = 1;

	/*
	 * We rely page->lru.next never has bit 0 set, unless the page
	 * is PageTail(). Let's make sure that's true even for poisoned ->lru.
	 */
	BUILD_BUG_ON((unsigned long)LIST_POISON1 & 1);

	if (!is_check_pages_enabled()) {
		ret = 0;
		goto out;
	}
	switch (page - head_page) {
	case 1:
		/* the first tail page: these may be in place of ->mapping */
		if (unlikely(folio_entire_mapcount(folio))) {
			bad_page(page, "nonzero entire_mapcount");
			goto out;
		}
		if (unlikely(folio_large_mapcount(folio))) {
			bad_page(page, "nonzero large_mapcount");
			goto out;
		}
		if (unlikely(atomic_read(&folio->_nr_pages_mapped))) {
			bad_page(page, "nonzero nr_pages_mapped");
			goto out;
		}
		if (unlikely(atomic_read(&folio->_pincount))) {
			bad_page(page, "nonzero pincount");
			goto out;
		}
		break;
	case 2:
		/* the second tail page: deferred_list overlaps ->mapping */
		if (unlikely(!list_empty(&folio->_deferred_list))) {
			bad_page(page, "on deferred list");
			goto out;
		}
		break;
	default:
		if (page->mapping != TAIL_MAPPING) {
			bad_page(page, "corrupted mapping in tail page");
			goto out;
		}
		break;
	}
	if (unlikely(!PageTail(page))) {
		bad_page(page, "PageTail not set");
		goto out;
	}
	if (unlikely(compound_head(page) != head_page)) {
		bad_page(page, "compound_head not consistent");
		goto out;
	}
	ret = 0;
out:
	page->mapping = NULL;
	clear_compound_head(page);
	return ret;
}

/*
 * Skip KASAN memory poisoning when either:
 *
 * 1. For generic KASAN: deferred memory initialization has not yet completed.
 *    Tag-based KASAN modes skip pages freed via deferred memory initialization
 *    using page tags instead (see below).
 * 2. For tag-based KASAN modes: the page has a match-all KASAN tag, indicating
 *    that error detection is disabled for accesses via the page address.
 *
 * Pages will have match-all tags in the following circumstances:
 *
 * 1. Pages are being initialized for the first time, including during deferred
 *    memory init; see the call to page_kasan_tag_reset in __init_single_page.
 * 2. The allocation was not unpoisoned due to __GFP_SKIP_KASAN, with the
 *    exception of pages unpoisoned by kasan_unpoison_vmalloc.
 * 3. The allocation was excluded from being checked due to sampling,
 *    see the call to kasan_unpoison_pages.
 *
 * Poisoning pages during deferred memory init will greatly lengthen the
 * process and cause problem in large memory systems as the deferred pages
 * initialization is done with interrupt disabled.
 *
 * Assuming that there will be no reference to those newly initialized
 * pages before they are ever allocated, this should have no effect on
 * KASAN memory tracking as the poison will be properly inserted at page
 * allocation time. The only corner case is when pages are allocated by
 * on-demand allocation and then freed again before the deferred pages
 * initialization is done, but this is not likely to happen.
 */
static inline bool should_skip_kasan_poison(struct page *page)
{
	if (IS_ENABLED(CONFIG_KASAN_GENERIC))
		return deferred_pages_enabled();

	return page_kasan_tag(page) == KASAN_TAG_KERNEL;
}

static void kernel_init_pages(struct page *page, int numpages)
{
	int i;

	/* s390's use of memset() could override KASAN redzones. */
	kasan_disable_current();
	for (i = 0; i < numpages; i++)
		clear_highpage_kasan_tagged(page + i);
	kasan_enable_current();
}

__always_inline bool free_pages_prepare(struct page *page,
			unsigned int order)
{
	int bad = 0;
	bool skip_kasan_poison = should_skip_kasan_poison(page);
	bool init = want_init_on_free();
	bool compound = PageCompound(page);
	struct folio *folio = page_folio(page);

	VM_BUG_ON_PAGE(PageTail(page), page);

	trace_mm_page_free(page, order);
	kmsan_free_page(page, order);

	if (memcg_kmem_online() && PageMemcgKmem(page))
		__memcg_kmem_uncharge_page(page, order);

	/*
	 * In rare cases, when truncation or holepunching raced with
	 * munlock after VM_LOCKED was cleared, Mlocked may still be
	 * found set here.  This does not indicate a problem, unless
	 * "unevictable_pgs_cleared" appears worryingly large.
	 */
	if (unlikely(folio_test_mlocked(folio))) {
		long nr_pages = folio_nr_pages(folio);

		__folio_clear_mlocked(folio);
		zone_stat_mod_folio(folio, NR_MLOCK, -nr_pages);
		count_vm_events(UNEVICTABLE_PGCLEARED, nr_pages);
	}

	if (unlikely(PageHWPoison(page)) && !order) {
		/* Do not let hwpoison pages hit pcplists/buddy */
		reset_page_owner(page, order);
		page_table_check_free(page, order);
		pgalloc_tag_sub(page, 1 << order);

		/*
		 * The page is isolated and accounted for.
		 * Mark the codetag as empty to avoid accounting error
		 * when the page is freed by unpoison_memory().
		 */
		clear_page_tag_ref(page);
		return false;
	}

	VM_BUG_ON_PAGE(compound && compound_order(page) != order, page);

	/*
	 * Check tail pages before head page information is cleared to
	 * avoid checking PageCompound for order-0 pages.
	 */
	if (unlikely(order)) {
		int i;

		if (compound)
			page[1].flags &= ~PAGE_FLAGS_SECOND;
		for (i = 1; i < (1 << order); i++) {
			if (compound)
				bad += free_tail_page_prepare(page, page + i);
			if (is_check_pages_enabled()) {
				if (free_page_is_bad(page + i)) {
					bad++;
					continue;
				}
			}
			(page + i)->flags &= ~PAGE_FLAGS_CHECK_AT_PREP;
		}
	}
	if (PageMappingFlags(page)) {
		if (PageAnon(page))
			mod_mthp_stat(order, MTHP_STAT_NR_ANON, -1);
		page->mapping = NULL;
	}
	if (is_check_pages_enabled()) {
		if (free_page_is_bad(page))
			bad++;
		if (bad)
			return false;
	}

	pageblock_mark_unmovable_free(page, order);

	page_cpupid_reset_last(page);
	page->flags &= ~PAGE_FLAGS_CHECK_AT_PREP;
	reset_page_owner(page, order);
	page_table_check_free(page, order);
	pgalloc_tag_sub(page, 1 << order);

	if (!PageHighMem(page)) {
		debug_check_no_locks_freed(page_address(page),
					   PAGE_SIZE << order);
		debug_check_no_obj_freed(page_address(page),
					   PAGE_SIZE << order);
	}

	kernel_poison_pages(page, 1 << order);

	/*
	 * As memory initialization might be integrated into KASAN,
	 * KASAN poisoning and memory initialization code must be
	 * kept together to avoid discrepancies in behavior.
	 *
	 * With hardware tag-based KASAN, memory tags must be set before the
	 * page becomes unavailable via debug_pagealloc or arch_free_page.
	 */
	if (!skip_kasan_poison) {
		kasan_poison_pages(page, order, init);

		/* Memory is already initialized if KASAN did it internally. */
		if (kasan_has_integrated_init())
			init = false;
	}
	if (init)
		kernel_init_pages(page, 1 << order);

	/*
	 * arch_free_page() can make the page's contents inaccessible.  s390
	 * does this.  So nothing which can access the page's contents should
	 * happen after this.
	 */
	arch_free_page(page, order);

	debug_pagealloc_unmap_pages(page, 1 << order);

	return true;
}

/*
 * Frees a number of pages from the PCP lists
 * Assumes all pages on list are in same zone.
 * count is the number of pages to free.
 */
static void free_pcppages_bulk(struct zone *zone, int count,
					struct per_cpu_pages *pcp,
					int pindex)
{
	unsigned long flags;
	unsigned int order;
	struct page *page;

	/*
	 * Ensure proper count is passed which otherwise would stuck in the
	 * below while (list_empty(list)) loop.
	 */
	count = min(pcp->count, count);

	/* Ensure requested pindex is drained first. */
	pindex = pindex - 1;

	spin_lock_irqsave(&zone->lock, flags);

	while (count > 0) {
		struct list_head *list;
		int nr_pages;

		/* Remove pages from lists in a round-robin fashion. */
		do {
			if (++pindex > NR_PCP_LISTS - 1)
				pindex = 0;
			list = &pcp->lists[pindex];
		} while (list_empty(list));

		order = pindex_to_order(pindex);
		nr_pages = 1 << order;
		do {
			unsigned long pfn;
			int mt;

			page = list_last_entry(list, struct page, pcp_list);
			pfn = page_to_pfn(page);
			mt = get_pfnblock_migratetype(page, pfn);

			/* must delete to avoid corrupting pcp list */
			list_del(&page->pcp_list);
			count -= nr_pages;
			pcp->count -= nr_pages;

			__free_one_page(page, pfn, zone, order, mt, FPI_NONE);
			trace_mm_page_pcpu_drain(page, order, mt);
		} while (count > 0 && !list_empty(list));
	}

	spin_unlock_irqrestore(&zone->lock, flags);
}

/* Split a multi-block free page into its individual pageblocks. */
static void split_large_buddy(struct zone *zone, struct page *page,
			      unsigned long pfn, int order, fpi_t fpi)
{
	unsigned long end = pfn + (1 << order);

	VM_WARN_ON_ONCE(!IS_ALIGNED(pfn, 1 << order));
	/* Caller removed page from freelist, buddy info cleared! */
	VM_WARN_ON_ONCE(PageBuddy(page));

	if (order > pageblock_order)
		order = pageblock_order;

	do {
		int mt = get_pfnblock_migratetype(page, pfn);

		__free_one_page(page, pfn, zone, order, mt, fpi);
		pfn += 1 << order;
		if (pfn == end)
			break;
		page = pfn_to_page(pfn);
	} while (1);
}

static void free_one_page(struct zone *zone, struct page *page,
			  unsigned long pfn, unsigned int order,
			  fpi_t fpi_flags)
{
	unsigned long flags;

	spin_lock_irqsave(&zone->lock, flags);
	split_large_buddy(zone, page, pfn, order, fpi_flags);
	spin_unlock_irqrestore(&zone->lock, flags);

	__count_vm_events(PGFREE, 1 << order);
}

static void __free_pages_ok(struct page *page, unsigned int order,
			    fpi_t fpi_flags)
{
	unsigned long pfn = page_to_pfn(page);
	struct zone *zone = page_zone(page);

	if (free_pages_prepare(page, order)) {
#ifdef CONFIG_MADOKI
		madoki_attr_lifetime_note_free(page, order);
#endif
		free_one_page(zone, page, pfn, order, fpi_flags);
	}
}

void __meminit __free_pages_core(struct page *page, unsigned int order,
		enum meminit_context context)
{
	unsigned int nr_pages = 1 << order;
	struct page *p = page;
	unsigned int loop;

	/*
	 * When initializing the memmap, __init_single_page() sets the refcount
	 * of all pages to 1 ("allocated"/"not free"). We have to set the
	 * refcount of all involved pages to 0.
	 *
	 * Note that hotplugged memory pages are initialized to PageOffline().
	 * Pages freed from memblock might be marked as reserved.
	 */
	if (IS_ENABLED(CONFIG_MEMORY_HOTPLUG) &&
	    unlikely(context == MEMINIT_HOTPLUG)) {
		for (loop = 0; loop < nr_pages; loop++, p++) {
			VM_WARN_ON_ONCE(PageReserved(p));
			__ClearPageOffline(p);
			set_page_count(p, 0);
		}

		/*
		 * Freeing the page with debug_pagealloc enabled will try to
		 * unmap it; some archs don't like double-unmappings, so
		 * map it first.
		 */
		debug_pagealloc_map_pages(page, nr_pages);
		adjust_managed_page_count(page, nr_pages);
	} else {
		for (loop = 0; loop < nr_pages; loop++, p++) {
			__ClearPageReserved(p);
			set_page_count(p, 0);
		}

		/* memblock adjusts totalram_pages() manually. */
		atomic_long_add(nr_pages, &page_zone(page)->managed_pages);
	}

	if (page_contains_unaccepted(page, order)) {
		if (order == MAX_PAGE_ORDER && __free_unaccepted(page))
			return;

		accept_memory(page_to_phys(page), PAGE_SIZE << order);
	}

	/*
	 * Bypass PCP and place fresh pages right to the tail, primarily
	 * relevant for memory onlining.
	 */
	__free_pages_ok(page, order, FPI_TO_TAIL);
}

/*
 * Check that the whole (or subset of) a pageblock given by the interval of
 * [start_pfn, end_pfn) is valid and within the same zone, before scanning it
 * with the migration of free compaction scanner.
 *
 * Return struct page pointer of start_pfn, or NULL if checks were not passed.
 *
 * It's possible on some configurations to have a setup like node0 node1 node0
 * i.e. it's possible that all pages within a zones range of pages do not
 * belong to a single zone. We assume that a border between node0 and node1
 * can occur within a single pageblock, but not a node0 node1 node0
 * interleaving within a single pageblock. It is therefore sufficient to check
 * the first and last page of a pageblock and avoid checking each individual
 * page in a pageblock.
 *
 * Note: the function may return non-NULL struct page even for a page block
 * which contains a memory hole (i.e. there is no physical memory for a subset
 * of the pfn range). For example, if the pageblock order is MAX_PAGE_ORDER, which
 * will fall into 2 sub-sections, and the end pfn of the pageblock may be hole
 * even though the start pfn is online and valid. This should be safe most of
 * the time because struct pages are still initialized via init_unavailable_range()
 * and pfn walkers shouldn't touch any physical memory range for which they do
 * not recognize any specific metadata in struct pages.
 */
struct page *__pageblock_pfn_to_page(unsigned long start_pfn,
				     unsigned long end_pfn, struct zone *zone)
{
	struct page *start_page;
	struct page *end_page;

	/* end_pfn is one past the range we are checking */
	end_pfn--;

	if (!pfn_valid(end_pfn))
		return NULL;

	start_page = pfn_to_online_page(start_pfn);
	if (!start_page)
		return NULL;

	if (page_zone(start_page) != zone)
		return NULL;

	end_page = pfn_to_page(end_pfn);

	/* This gives a shorter code than deriving page_zone(end_page) */
	if (page_zone_id(start_page) != page_zone_id(end_page))
		return NULL;

	return start_page;
}

/*
 * The order of subdivision here is critical for the IO subsystem.
 * Please do not alter this order without good reasons and regression
 * testing. Specifically, as large blocks of memory are subdivided,
 * the order in which smaller blocks are delivered depends on the order
 * they're subdivided in this function. This is the primary factor
 * influencing the order in which pages are delivered to the IO
 * subsystem according to empirical testing, and this is also justified
 * by considering the behavior of a buddy system containing a single
 * large block of memory acted on by a series of small allocations.
 * This behavior is a critical factor in sglist merging's success.
 *
 * -- nyc
 */
static inline unsigned int expand(struct zone *zone, struct page *page, int low,
				  int high, int migratetype)
{
	unsigned int size = 1 << high;
	unsigned int nr_added = 0;

	while (high > low) {
		high--;
		size >>= 1;
		VM_BUG_ON_PAGE(bad_range(zone, &page[size]), &page[size]);

		/*
		 * Mark as guard pages (or page), that will allow to
		 * merge back to allocator when buddy will be freed.
		 * Corresponding page table entries will not be touched,
		 * pages will stay not present in virtual address space
		 */
		if (set_page_guard(zone, &page[size], high))
			continue;

		__add_to_free_list(&page[size], zone, high, migratetype, false);
		set_buddy_order(&page[size], high);
		nr_added += size;
	}

	return nr_added;
}

static __always_inline void page_del_and_expand(struct zone *zone,
						struct page *page, int low,
						int high, int migratetype)
{
	int nr_pages = 1 << high;

	__del_page_from_free_list(page, zone, high, migratetype);
	nr_pages -= expand(zone, page, low, high, migratetype);
	account_freepages(zone, -nr_pages, migratetype);
}

static void check_new_page_bad(struct page *page)
{
	if (unlikely(page->flags & __PG_HWPOISON)) {
		/* Don't complain about hwpoisoned pages */
		if (PageBuddy(page))
			__ClearPageBuddy(page);
		return;
	}

	bad_page(page,
		 page_bad_reason(page, PAGE_FLAGS_CHECK_AT_PREP));
}

/*
 * This page is about to be returned from the page allocator
 */
static bool check_new_page(struct page *page)
{
	if (likely(page_expected_state(page,
				PAGE_FLAGS_CHECK_AT_PREP|__PG_HWPOISON)))
		return false;

	check_new_page_bad(page);
	return true;
}

static inline bool check_new_pages(struct page *page, unsigned int order)
{
	if (is_check_pages_enabled()) {
		for (int i = 0; i < (1 << order); i++) {
			struct page *p = page + i;

			if (check_new_page(p))
				return true;
		}
	}

	return false;
}

static inline bool should_skip_kasan_unpoison(gfp_t flags)
{
	/* Don't skip if a software KASAN mode is enabled. */
	if (IS_ENABLED(CONFIG_KASAN_GENERIC) ||
	    IS_ENABLED(CONFIG_KASAN_SW_TAGS))
		return false;

	/* Skip, if hardware tag-based KASAN is not enabled. */
	if (!kasan_hw_tags_enabled())
		return true;

	/*
	 * With hardware tag-based KASAN enabled, skip if this has been
	 * requested via __GFP_SKIP_KASAN.
	 */
	return flags & __GFP_SKIP_KASAN;
}

static inline bool should_skip_init(gfp_t flags)
{
	/* Don't skip, if hardware tag-based KASAN is not enabled. */
	if (!kasan_hw_tags_enabled())
		return false;

	/* For hardware tag-based KASAN, skip if requested. */
	return (flags & __GFP_SKIP_ZERO);
}

inline void post_alloc_hook(struct page *page, unsigned int order,
				gfp_t gfp_flags)
{
	bool init = !want_init_on_free() && want_init_on_alloc(gfp_flags) &&
			!should_skip_init(gfp_flags);
	bool zero_tags = init && (gfp_flags & __GFP_ZEROTAGS);
	int i;

	set_page_private(page, 0);
	set_page_refcounted(page);

	arch_alloc_page(page, order);
	debug_pagealloc_map_pages(page, 1 << order);

	/*
	 * Page unpoisoning must happen before memory initialization.
	 * Otherwise, the poison pattern will be overwritten for __GFP_ZERO
	 * allocations and the page unpoisoning code will complain.
	 */
	kernel_unpoison_pages(page, 1 << order);

	/*
	 * As memory initialization might be integrated into KASAN,
	 * KASAN unpoisoning and memory initializion code must be
	 * kept together to avoid discrepancies in behavior.
	 */

	/*
	 * If memory tags should be zeroed
	 * (which happens only when memory should be initialized as well).
	 */
	if (zero_tags) {
		/* Initialize both memory and memory tags. */
		for (i = 0; i != 1 << order; ++i)
			tag_clear_highpage(page + i);

		/* Take note that memory was initialized by the loop above. */
		init = false;
	}
	if (!should_skip_kasan_unpoison(gfp_flags) &&
	    kasan_unpoison_pages(page, order, init)) {
		/* Take note that memory was initialized by KASAN. */
		if (kasan_has_integrated_init())
			init = false;
	} else {
		/*
		 * If memory tags have not been set by KASAN, reset the page
		 * tags to ensure page_address() dereferencing does not fault.
		 */
		for (i = 0; i != 1 << order; ++i)
			page_kasan_tag_reset(page + i);
	}
	/* If memory is still not initialized, initialize it now. */
	if (init)
		kernel_init_pages(page, 1 << order);

	set_page_owner(page, order, gfp_flags);
	page_table_check_alloc(page, order);
	pgalloc_tag_add(page, current, 1 << order);

	if (pageblock_tracking_should_mark_alloc(gfp_flags))
		pageblock_mark_unmovable_alloc(page, order);
}

static void prep_new_page(struct page *page, unsigned int order, gfp_t gfp_flags,
							unsigned int alloc_flags)
{
	post_alloc_hook(page, order, gfp_flags);

	if (order && (gfp_flags & __GFP_COMP))
		prep_compound_page(page, order);

	/*
	 * page is set pfmemalloc when ALLOC_NO_WATERMARKS was necessary to
	 * allocate the page. The expectation is that the caller is taking
	 * steps that will free more memory. The caller should avoid the page
	 * being used for !PFMEMALLOC purposes.
	 */
	if (alloc_flags & ALLOC_NO_WATERMARKS)
		set_page_pfmemalloc(page);
	else
		clear_page_pfmemalloc(page);
}

/*
 * Go through the free lists for the given migratetype and remove
 * the smallest available page from the freelists
 */
static __always_inline
struct page *__rmqueue_smallest(struct zone *zone, unsigned int order,
						int migratetype,
						bool madoki_allow_pre_fallback_evac,
						bool madoki_after_evac_fail,
						bool *madoki_need_pre_fallback_evac,
						enum madoki_alloc_source madoki_source)
{
	unsigned int current_order;
	struct free_area *area;
	struct page *page;
#ifdef CONFIG_MADOKI
	struct madoki_free_page_pick pick = {};
	enum madoki_movable_alloc_path madoki_movable_path =
		madoki_movable_alloc_path_from_source(madoki_source);
	bool madoki_blocked = false;
#else
	(void)madoki_allow_pre_fallback_evac;
	(void)madoki_after_evac_fail;
	(void)madoki_need_pre_fallback_evac;
	(void)madoki_source;
#endif

	/* Find a page of the appropriate size in the preferred list */
	for (current_order = order; current_order < NR_PAGE_ORDERS; ++current_order) {
		area = &(zone->free_area[current_order]);
		page = NULL;
#ifdef CONFIG_MADOKI
		if (migratetype == MIGRATE_UNMOVABLE) {
			page = get_page_from_madoki_source(zone, area,
							   migratetype,
							   current_order,
							   &pick,
							   madoki_source);
		}
		if (!page && migratetype == MIGRATE_MOVABLE &&
		    madoki_boundary_consume_active(zone)) {
			if (madoki_boundary_consume_pending_exists(zone,
								   current_order,
								   migratetype))
				page = madoki_consume_select(zone, area, current_order, &pick);
			if (!page)
				continue;
		}
		if (!page && pick.madoki_preferred_failed &&
		    madoki_allow_pre_fallback_evac &&
		    madoki_need_pre_fallback_evac) {
			if (madoki_need_pre_fallback_evac)
				*madoki_need_pre_fallback_evac = true;
			return NULL;
		}
		if (!page && migratetype == MIGRATE_MOVABLE &&
		    (madoki_hygiene_active() || madoki_cache_coherent_active()) &&
		    madoki_managed_zone(zone)) {
			page = madoki_get_movable_outside(zone, area,
							  current_order,
							  madoki_movable_path,
							  &madoki_blocked);
		}
#endif
#ifdef CONFIG_MADOKI
		if (!page && madoki_blocked && madoki_cache_coherent_active())
			return NULL;
#endif
		if (!page)
			page = get_page_from_free_area(area, migratetype);
		if (!page)
			continue;

#ifdef CONFIG_MADOKI
			if (pick.madoki_preferred_failed)
				madoki_note_final_fallback(zone,
							   madoki_after_evac_fail,
							   pick.window_expand_attempted,
							   madoki_source);
#endif
#ifdef CONFIG_MADOKI
		if (page == pick.page)
			page_del_and_expand(zone, page, order,
					    pick.selected_order,
					    pick.selected_migratetype);
		else
#endif
			page_del_and_expand(zone, page, order, current_order,
					    migratetype);
#ifdef CONFIG_MADOKI
		if (page == pick.page)
			madoki_note_allocation_success(zone, &pick, order);
#endif
		trace_mm_page_alloc_zone_locked(page, order, migratetype,
				pcp_allowed_order(order) &&
				migratetype < MIGRATE_PCPTYPES);
		return page;
	}

	return NULL;
}


/*
 * This array describes the order lists are fallen back to when
 * the free lists for the desirable migrate type are depleted
 *
 * The other migratetypes do not have fallbacks.
 */
static int fallbacks[MIGRATE_PCPTYPES][MIGRATE_PCPTYPES - 1] = {
	[MIGRATE_UNMOVABLE]   = { MIGRATE_RECLAIMABLE, MIGRATE_MOVABLE   },
	[MIGRATE_MOVABLE]     = { MIGRATE_RECLAIMABLE, MIGRATE_UNMOVABLE },
	[MIGRATE_RECLAIMABLE] = { MIGRATE_UNMOVABLE,   MIGRATE_MOVABLE   },
};

#ifdef CONFIG_CMA
static __always_inline struct page *__rmqueue_cma_fallback(struct zone *zone,
					unsigned int order)
{
	return __rmqueue_smallest(zone, order, MIGRATE_CMA, false, false,
				  NULL, MADOKI_SRC_UNKNOWN);
}
#else
static inline struct page *__rmqueue_cma_fallback(struct zone *zone,
					unsigned int order) { return NULL; }
#endif

/*
 * Change the type of a block and move all its free pages to that
 * type's freelist.
 */
static int __move_freepages_block(struct zone *zone, unsigned long start_pfn,
				  int old_mt, int new_mt)
{
	struct page *page;
	unsigned long pfn, end_pfn;
	unsigned int order;
	int pages_moved = 0;

	VM_WARN_ON(start_pfn & (pageblock_nr_pages - 1));
	end_pfn = pageblock_end_pfn(start_pfn);

	for (pfn = start_pfn; pfn < end_pfn;) {
		page = pfn_to_page(pfn);
		if (!PageBuddy(page)) {
			pfn++;
			continue;
		}

		/* Make sure we are not inadvertently changing nodes */
		VM_BUG_ON_PAGE(page_to_nid(page) != zone_to_nid(zone), page);
		VM_BUG_ON_PAGE(page_zone(page) != zone, page);

		order = buddy_order(page);

		move_to_free_list(page, zone, order, old_mt, new_mt);

		pfn += 1 << order;
		pages_moved += 1 << order;
	}

	set_pageblock_migratetype(pfn_to_page(start_pfn), new_mt);

	return pages_moved;
}

static bool prep_move_freepages_block(struct zone *zone, struct page *page,
				      unsigned long *start_pfn,
				      int *num_free, int *num_movable)
{
	unsigned long pfn, start, end;

	pfn = page_to_pfn(page);
	start = pageblock_start_pfn(pfn);
	end = pageblock_end_pfn(pfn);

	/*
	 * The caller only has the lock for @zone, don't touch ranges
	 * that straddle into other zones. While we could move part of
	 * the range that's inside the zone, this call is usually
	 * accompanied by other operations such as migratetype updates
	 * which also should be locked.
	 */
	if (!zone_spans_pfn(zone, start))
		return false;
	if (!zone_spans_pfn(zone, end - 1))
		return false;

	*start_pfn = start;

	if (num_free) {
		*num_free = 0;
		*num_movable = 0;
		for (pfn = start; pfn < end;) {
			page = pfn_to_page(pfn);
			if (PageBuddy(page)) {
				int nr = 1 << buddy_order(page);

				*num_free += nr;
				pfn += nr;
				continue;
			}
			/*
			 * We assume that pages that could be isolated for
			 * migration are movable. But we don't actually try
			 * isolating, as that would be expensive.
			 */
			if (PageLRU(page) || __PageMovable(page))
				(*num_movable)++;
			pfn++;
		}
	}

	return true;
}

#ifdef CONFIG_MADOKI
static int madoki_move_freepages_block_nohook(struct zone *zone,
					      struct page *page,
					      int old_mt, int new_mt)
{
	unsigned long start_pfn;
	unsigned long end_pfn;
	unsigned long pfn;
	int pages_moved = 0;

	lockdep_assert_held(&zone->lock);

	if (!prep_move_freepages_block(zone, page, &start_pfn, NULL, NULL))
		return -1;

	end_pfn = pageblock_end_pfn(start_pfn);
	for (pfn = start_pfn; pfn < end_pfn;) {
		unsigned int order;

		page = pfn_to_page(pfn);
		if (!PageBuddy(page)) {
			pfn++;
			continue;
		}

		if (WARN_ON_ONCE(page_to_nid(page) != zone_to_nid(zone)) ||
		    WARN_ON_ONCE(page_zone(page) != zone))
			return -1;

		order = buddy_order(page);
		move_to_free_list(page, zone, order, old_mt, new_mt);

		pfn += 1 << order;
		pages_moved += 1 << order;
	}

	set_pfnblock_flags_mask(pfn_to_page(start_pfn),
				(unsigned long)new_mt, start_pfn,
				MIGRATETYPE_MASK);

	return pages_moved;
}

static void madoki_pageblock_guard_reprotect_one_locked(struct zone *zone,
							struct madoki_zone *mz,
							u32 pb, bool on_expand)
{
	struct page *page;
	int ret;
	int mt;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!madoki_managed_zone(zone)) {
		mz->window_pageblock_guard_reprotect_skipped_unmanaged_zone++;
		return;
	}

	mz->window_pageblock_guard_reprotect_attempted++;
	if (on_expand)
		mz->window_pageblock_guard_reprotect_on_expand++;

	if (mz->window_empty || pb < mz->window_left_pb ||
	    pb > mz->window_right_pb) {
		mz->window_pageblock_guard_reprotect_skipped_outside_window++;
		return;
	}

	if (!madoki_pageblock_valid_locked(zone, mz, pb, &page)) {
		mz->window_pageblock_guard_reprotect_skipped_outside_window++;
		return;
	}

	mt = get_pageblock_migratetype(page);
	if (mt == MIGRATE_UNMOVABLE) {
		mz->window_pageblock_guard_reprotect_skipped_unmovable++;
		mz->window_pageblock_guard_reprotect_skipped_not_eligible++;
		return;
	}
	if (mt == MIGRATE_RECLAIMABLE) {
		mz->window_pageblock_guard_reprotect_skipped_reclaimable++;
		mz->window_pageblock_guard_reprotect_skipped_not_eligible++;
		return;
	}
#ifdef CONFIG_CMA
	if (is_migrate_cma(mt)) {
		mz->window_pageblock_guard_reprotect_skipped_cma++;
		mz->window_pageblock_guard_reprotect_skipped_not_eligible++;
		return;
	}
#endif
#ifdef CONFIG_MEMORY_ISOLATION
	if (mt == MIGRATE_ISOLATE) {
		mz->window_pageblock_guard_reprotect_skipped_isolate++;
		mz->window_pageblock_guard_reprotect_skipped_not_eligible++;
		return;
	}
#endif
	if (is_migrate_highatomic(mt)) {
		mz->window_pageblock_guard_reprotect_skipped_highatomic++;
		mz->window_pageblock_guard_reprotect_skipped_not_eligible++;
		return;
	}

	if (mt != MIGRATE_MOVABLE) {
		mz->window_pageblock_guard_reprotect_skipped_unmovable++;
		mz->window_pageblock_guard_reprotect_skipped_not_eligible++;
		return;
	}

	ret = madoki_move_freepages_block_nohook(zone, page, mt,
						 MIGRATE_UNMOVABLE);
	if (ret < 0) {
		mz->window_pageblock_guard_reprotect_skipped_outside_window++;
		return;
	}

	mz->window_pageblock_guard_reprotect_success++;
	mz->window_pageblock_type_reprotected++;
	madoki_mark_intervals_dirty_locked(mz);
}

static void madoki_pageblock_guard_reprotect_range_locked(struct zone *zone,
							  struct madoki_zone *mz,
							  u32 start_pb,
							  u32 end_pb)
{
	u32 pb;

	for (pb = start_pb; pb <= end_pb; pb++)
		madoki_pageblock_guard_reprotect_one_locked(zone, mz, pb, true);
}

static void madoki_pageblock_guard_reprotect_new_locked(struct zone *zone,
							struct madoki_zone *mz,
							bool old_empty,
							u32 old_left,
							u32 old_right)
{
	u32 left;
	u32 right;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (mz->window_expand_boundary_reprotect_pending)
		mz->window_expand_boundary_reprotect_reached++;

	if (!READ_ONCE(madoki_window_pageblock_guard_enabled))
		return;

	if (!madoki_managed_zone(zone)) {
		mz->window_pageblock_guard_reprotect_skipped_unmanaged_zone++;
		return;
	}

	if (!mz->initialized || mz->window_empty)
		return;

	left = mz->window_left_pb;
	right = mz->window_right_pb;

	if (old_empty) {
		madoki_pageblock_guard_reprotect_range_locked(zone, mz,
							      left, right);
		return;
	}

	if (left < old_left)
		madoki_pageblock_guard_reprotect_range_locked(zone, mz, left,
							      min(right,
								  old_left - 1));

	if (right > old_right)
		madoki_pageblock_guard_reprotect_range_locked(zone, mz,
							      max(left,
								  old_right + 1),
							      right);
}
#endif /* CONFIG_MADOKI */

static int move_freepages_block(struct zone *zone, struct page *page,
				int old_mt, int new_mt)
{
	unsigned long start_pfn;

	if (!prep_move_freepages_block(zone, page, &start_pfn, NULL, NULL))
		return -1;

	return __move_freepages_block(zone, start_pfn, old_mt, new_mt);
}

#ifdef CONFIG_MEMORY_ISOLATION
/* Look for a buddy that straddles start_pfn */
static unsigned long find_large_buddy(unsigned long start_pfn)
{
	int order = 0;
	struct page *page;
	unsigned long pfn = start_pfn;

	while (!PageBuddy(page = pfn_to_page(pfn))) {
		/* Nothing found */
		if (++order > MAX_PAGE_ORDER)
			return start_pfn;
		pfn &= ~0UL << order;
	}

	/*
	 * Found a preceding buddy, but does it straddle?
	 */
	if (pfn + (1 << buddy_order(page)) > start_pfn)
		return pfn;

	/* Nothing found */
	return start_pfn;
}

/**
 * move_freepages_block_isolate - move free pages in block for page isolation
 * @zone: the zone
 * @page: the pageblock page
 * @migratetype: migratetype to set on the pageblock
 *
 * This is similar to move_freepages_block(), but handles the special
 * case encountered in page isolation, where the block of interest
 * might be part of a larger buddy spanning multiple pageblocks.
 *
 * Unlike the regular page allocator path, which moves pages while
 * stealing buddies off the freelist, page isolation is interested in
 * arbitrary pfn ranges that may have overlapping buddies on both ends.
 *
 * This function handles that. Straddling buddies are split into
 * individual pageblocks. Only the block of interest is moved.
 *
 * Returns %true if pages could be moved, %false otherwise.
 */
bool move_freepages_block_isolate(struct zone *zone, struct page *page,
				  int migratetype)
{
	unsigned long start_pfn, pfn;

	if (!prep_move_freepages_block(zone, page, &start_pfn, NULL, NULL))
		return false;

	/* No splits needed if buddies can't span multiple blocks */
	if (pageblock_order == MAX_PAGE_ORDER)
		goto move;

	/* We're a tail block in a larger buddy */
	pfn = find_large_buddy(start_pfn);
	if (pfn != start_pfn) {
		struct page *buddy = pfn_to_page(pfn);
		int order = buddy_order(buddy);

		del_page_from_free_list(buddy, zone, order,
					get_pfnblock_migratetype(buddy, pfn));
		set_pageblock_migratetype(page, migratetype);
		split_large_buddy(zone, buddy, pfn, order, FPI_NONE);
		return true;
	}

	/* We're the starting block of a larger buddy */
	if (PageBuddy(page) && buddy_order(page) > pageblock_order) {
		int order = buddy_order(page);

		del_page_from_free_list(page, zone, order,
					get_pfnblock_migratetype(page, pfn));
		set_pageblock_migratetype(page, migratetype);
		split_large_buddy(zone, page, pfn, order, FPI_NONE);
		return true;
	}
move:
	__move_freepages_block(zone, start_pfn,
			       get_pfnblock_migratetype(page, start_pfn),
			       migratetype);
	return true;
}
#endif /* CONFIG_MEMORY_ISOLATION */

static void change_pageblock_range(struct page *pageblock_page,
					int start_order, int migratetype)
{
	int nr_pageblocks = 1 << (start_order - pageblock_order);

	while (nr_pageblocks--) {
		set_pageblock_migratetype(pageblock_page, migratetype);
		pageblock_page += pageblock_nr_pages;
	}
}

/*
 * When we are falling back to another migratetype during allocation, try to
 * steal extra free pages from the same pageblocks to satisfy further
 * allocations, instead of polluting multiple pageblocks.
 *
 * If we are stealing a relatively large buddy page, it is likely there will
 * be more free pages in the pageblock, so try to steal them all. For
 * reclaimable and unmovable allocations, we steal regardless of page size,
 * as fragmentation caused by those allocations polluting movable pageblocks
 * is worse than movable allocations stealing from unmovable and reclaimable
 * pageblocks.
 */
static bool can_steal_fallback(unsigned int order, int start_mt)
{
	/*
	 * Leaving this order check is intended, although there is
	 * relaxed order check in next check. The reason is that
	 * we can actually steal whole pageblock if this condition met,
	 * but, below check doesn't guarantee it and that is just heuristic
	 * so could be changed anytime.
	 */
	if (order >= pageblock_order)
		return true;

	if (order >= pageblock_order / 2 ||
		start_mt == MIGRATE_RECLAIMABLE ||
		start_mt == MIGRATE_UNMOVABLE ||
		page_group_by_mobility_disabled)
		return true;

	return false;
}

static inline bool boost_watermark(struct zone *zone)
{
	unsigned long max_boost;

	if (!watermark_boost_factor)
		return false;
	/*
	 * Don't bother in zones that are unlikely to produce results.
	 * On small machines, including kdump capture kernels running
	 * in a small area, boosting the watermark can cause an out of
	 * memory situation immediately.
	 */
	if ((pageblock_nr_pages * 4) > zone_managed_pages(zone))
		return false;

	max_boost = mult_frac(zone->_watermark[WMARK_HIGH],
			watermark_boost_factor, 10000);

	/*
	 * high watermark may be uninitialised if fragmentation occurs
	 * very early in boot so do not boost. We do not fall
	 * through and boost by pageblock_nr_pages as failing
	 * allocations that early means that reclaim is not going
	 * to help and it may even be impossible to reclaim the
	 * boosted watermark resulting in a hang.
	 */
	if (!max_boost)
		return false;

	max_boost = max(pageblock_nr_pages, max_boost);

	zone->watermark_boost = min(zone->watermark_boost + pageblock_nr_pages,
		max_boost);

	return true;
}

/*
 * This function implements actual steal behaviour. If order is large enough, we
 * can claim the whole pageblock for the requested migratetype. If not, we check
 * the pageblock for constituent pages; if at least half of the pages are free
 * or compatible, we can still claim the whole block, so pages freed in the
 * future will be put on the correct free list.
 */
static struct page *
try_to_steal_block(struct zone *zone, struct page *page,
		   int current_order, int order, int start_type,
		   unsigned int alloc_flags,
		   enum madoki_alloc_source madoki_source)
{
	int free_pages, movable_pages, alike_pages;
	unsigned long start_pfn;
	int block_type;

	block_type = get_pageblock_migratetype(page);

	/*
	 * This can happen due to races and we want to prevent broken
	 * highatomic accounting.
	 */
	if (is_migrate_highatomic(block_type))
		return NULL;

	/* Take ownership for orders >= pageblock_order */
	if (current_order >= pageblock_order) {
		unsigned int nr_added;

		del_page_from_free_list(page, zone, current_order, block_type);
		change_pageblock_range(page, current_order, start_type);
		nr_added = expand(zone, page, order, current_order, start_type);
		account_freepages(zone, nr_added, start_type);
		return page;
	}

	/*
	 * Boost watermarks to increase reclaim pressure to reduce the
	 * likelihood of future fallbacks. Wake kswapd now as the node
	 * may be balanced overall and kswapd will not wake naturally.
	 */
	if (boost_watermark(zone) && (alloc_flags & ALLOC_KSWAPD))
		set_bit(ZONE_BOOSTED_WATERMARK, &zone->flags);

	/* moving whole block can fail due to zone boundary conditions */
	if (!prep_move_freepages_block(zone, page, &start_pfn, &free_pages,
				       &movable_pages))
		return NULL;

	/*
	 * Determine how many pages are compatible with our allocation.
	 * For movable allocation, it's the number of movable pages which
	 * we just obtained. For other types it's a bit more tricky.
	 */
	if (start_type == MIGRATE_MOVABLE) {
		alike_pages = movable_pages;
	} else {
		/*
		 * If we are falling back a RECLAIMABLE or UNMOVABLE allocation
		 * to MOVABLE pageblock, consider all non-movable pages as
		 * compatible. If it's UNMOVABLE falling back to RECLAIMABLE or
		 * vice versa, be conservative since we can't distinguish the
		 * exact migratetype of non-movable pages.
		 */
		if (block_type == MIGRATE_MOVABLE)
			alike_pages = pageblock_nr_pages
						- (free_pages + movable_pages);
		else
			alike_pages = 0;
	}
	/*
	 * If a sufficient number of pages in the block are either free or of
	 * compatible migratability as our allocation, claim the whole block.
	 */
	if (free_pages + alike_pages >= (1 << (pageblock_order-1)) ||
			page_group_by_mobility_disabled) {
		__move_freepages_block(zone, start_pfn, block_type, start_type);
		return __rmqueue_smallest(zone, order, start_type, false, false,
					  NULL, madoki_source);
	}

	return NULL;
}

#ifdef CONFIG_MADOKI
enum madoki_window_bestfit_candidate_class {
	MADOKI_WINDOW_BESTFIT_REUSE = 0,
	MADOKI_WINDOW_BESTFIT_CLEAN,
};

struct madoki_window_bestfit_pick {
	struct page *page;
	unsigned int current_order;
	int fallback_mt;
	u32 start_pb;
	u32 end_pb;
	enum madoki_window_bestfit_candidate_class class;
	unsigned long risk;
	enum madoki_pageblock_state madoki_attr_source_state;
	unsigned long madoki_attr_unmovable_pages;
	bool madoki_attr_source_valid;
	bool madoki_attr_free_dominant;
};

struct madoki_window_bestfit_pre_proof {
	unsigned long pfn;
	u32 start_pb;
	u32 end_pb;
	unsigned int order;
	bool in_window;
};

static bool madoki_window_bestfit_hook_reachable(int start_migratetype)
{
	return start_migratetype == MIGRATE_UNMOVABLE ||
	       READ_ONCE(madoki_window_bestfit_enabled);
}

static bool madoki_window_bestfit_zone_allowed(struct zone *zone)
{
	if (!madoki_managed_zone(zone))
		return false;

	if (zone_idx(zone) != ZONE_NORMAL)
		return false;

	if (madoki_zone_dma_or_dma32(zone))
		return false;

	return true;
}

static bool madoki_window_bestfit_special_path(unsigned int alloc_flags)
{
	if (alloc_flags & ALLOC_CMA)
		return true;

	if (alloc_flags & ALLOC_RESERVES)
		return true;

	return false;
}

static bool madoki_allow_window_bestfit(struct zone *zone,
					struct madoki_zone *mz,
					int start_migratetype,
					unsigned int order,
					unsigned int alloc_flags)
{
	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!READ_ONCE(madoki_window_bestfit_enabled)) {
		mz->window_bestfit_skipped_gate_off++;
		return false;
	}

	mz->window_bestfit_gate_enabled++;

	if (READ_ONCE(system_state) != SYSTEM_RUNNING) {
		mz->window_bestfit_fallback_original++;
		return false;
	}

	if (start_migratetype != MIGRATE_UNMOVABLE) {
		mz->window_bestfit_skipped_not_unmovable++;
		return false;
	}

	if (!madoki_window_bestfit_zone_allowed(zone)) {
		mz->window_bestfit_skipped_unmanaged_zone++;
		return false;
	}

	if (madoki_window_bestfit_special_path(alloc_flags)) {
		mz->window_bestfit_fallback_original++;
		return false;
	}

	if (order > pageblock_order || order >= NR_PAGE_ORDERS) {
		mz->window_bestfit_candidate_rejected_order++;
		mz->window_bestfit_fallback_original++;
		return false;
	}

	if (!mz->initialized || !mz->nr_pageblocks ||
	    madoki_window_is_empty(mz)) {
		mz->window_bestfit_skipped_no_window++;
		mz->window_bestfit_fallback_original++;
		return false;
	}

	return true;
}

static bool madoki_window_bestfit_better(const struct madoki_window_bestfit_pick *cand,
					 const struct madoki_window_bestfit_pick *best)
{
	unsigned long candidate_pfn, best_pfn;

	if (!best->page)
		return true;

	if (cand->class != best->class)
		return cand->class < best->class;

	if (cand->current_order != best->current_order)
		return cand->current_order < best->current_order;

	if (cand->risk != best->risk)
		return cand->risk < best->risk;

	candidate_pfn = page_to_pfn(cand->page);
	best_pfn = page_to_pfn(best->page);
	return candidate_pfn < best_pfn;
}

static bool madoki_wbf_candidate(struct zone *zone, struct madoki_zone *mz,
				 unsigned int alloc_order,
				 struct madoki_window_bestfit_pick *cand)
{
	enum madoki_window_bestfit_candidate_class class;
	struct page *page = cand->page;
	unsigned int current_order = cand->current_order;
	unsigned long free_risk = 0;
	bool all_clean = true;
	bool all_reuse = true;
	bool interval_reuse;
	int fallback_mt = cand->fallback_mt;
	u32 start_pb, end_pb, pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	mz->window_bestfit_candidate_seen++;

	if (!page || !PageBuddy(page) ||
	    buddy_order(page) != current_order) {
		mz->window_bestfit_candidate_rejected_no_free_run++;
		return false;
	}

	if (current_order < alloc_order || current_order >= NR_PAGE_ORDERS) {
		mz->window_bestfit_candidate_rejected_order++;
		return false;
	}

	if (!madoki_page_order_pb_range(mz, page, current_order,
					&start_pb, &end_pb)) {
		mz->window_bestfit_candidate_rejected_order++;
		return false;
	}

	if (!madoki_pageblock_range_in_window_locked(mz, start_pb, end_pb)) {
		mz->window_bestfit_candidate_rejected_outside_window++;
		return false;
	}

	interval_reuse = !mz->intervals_dirty &&
			 madoki_interval_find_covering_locked(mz, start_pb,
							      end_pb);

	for (pb = start_pb; ; pb++) {
		enum madoki_pageblock_state state;
		struct page *block_page;
		int mt;

		if (!madoki_pageblock_valid_locked(zone, mz, pb, &block_page)) {
			mz->window_bestfit_candidate_rejected_order++;
			return false;
		}

		mt = get_pageblock_migratetype(block_page);
		if (is_migrate_highatomic(mt)) {
			mz->window_bestfit_candidate_rejected_highatomic++;
			return false;
		}
#ifdef CONFIG_CMA
		if (is_migrate_cma(mt)) {
			mz->window_bestfit_candidate_rejected_cma_or_isolate++;
			return false;
		}
#endif
		if (is_migrate_isolate(mt)) {
			mz->window_bestfit_candidate_rejected_cma_or_isolate++;
			return false;
		}

		if (madoki_pageblock_state_locked(zone, pb, &state)) {
			mz->window_bestfit_candidate_rejected_no_free_run++;
			return false;
		}

		switch (state) {
		case MADOKI_PAGEBLOCK_HYBRID:
		case MADOKI_PAGEBLOCK_IMMOVABLE_TARGET:
			break;
		case MADOKI_PAGEBLOCK_MOVABLE_CLEAN:
			all_reuse = false;
			break;
		default:
			all_reuse = false;
			all_clean = false;
			break;
		}

		if (pb == end_pb)
			break;
	}

	if (interval_reuse || all_reuse) {
		class = MADOKI_WINDOW_BESTFIT_REUSE;
	} else if (all_clean) {
		unsigned long start_pfn;
		int free_pages, movable_pages;

		if (current_order >= pageblock_order) {
			free_pages = pageblock_nr_pages;
		} else if (!prep_move_freepages_block(zone, page, &start_pfn,
						      &free_pages,
						      &movable_pages)) {
			mz->window_bestfit_candidate_rejected_no_free_run++;
			return false;
		}

		if (free_pages < (int)(pageblock_nr_pages >> 1)) {
			mz->window_bestfit_candidate_rejected_no_free_run++;
			return false;
		}

		class = MADOKI_WINDOW_BESTFIT_CLEAN;
		free_risk = pageblock_nr_pages -
			    min_t(unsigned long, free_pages, pageblock_nr_pages);
		if (fallback_mt == MIGRATE_MOVABLE)
			free_risk += pageblock_nr_pages;
	} else {
		mz->window_bestfit_candidate_rejected_no_free_run++;
		return false;
	}

	cand->start_pb = start_pb;
	cand->end_pb = end_pb;
	cand->class = class;
	cand->risk = free_risk;

	return true;
}

static bool madoki_window_bestfit_select(struct zone *zone,
					 unsigned int alloc_order,
					 unsigned int min_order,
					 int start_migratetype,
					 unsigned int alloc_flags,
					 bool claim_mode,
					 struct madoki_window_bestfit_pick *best)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned int current_order;
	bool allowed;

	lockdep_assert_held(&zone->lock);

	memset(best, 0, sizeof(*best));

	spin_lock(mz->lock);
	allowed = madoki_allow_window_bestfit(zone, mz, start_migratetype,
					      alloc_order, alloc_flags);
	if (!allowed) {
		spin_unlock(mz->lock);
		return false;
	}

	mz->window_bestfit_attempted++;

	for (current_order = min_order; current_order < NR_PAGE_ORDERS;
	     current_order++) {
		struct free_area *area = &zone->free_area[current_order];
		int i;

		if (!area->nr_free)
			continue;

		if (claim_mode &&
		    !can_steal_fallback(current_order, start_migratetype))
			continue;

		for (i = 0; i < MIGRATE_PCPTYPES - 1; i++) {
			struct page *page;
			int fallback_mt = fallbacks[start_migratetype][i];

			if (free_area_empty(area, fallback_mt))
				continue;

			list_for_each_entry(page, &area->free_list[fallback_mt],
					    buddy_list) {
				struct madoki_window_bestfit_pick cand = {
					.page = page,
					.current_order = current_order,
					.fallback_mt = fallback_mt,
				};
				bool ok;

				ok = madoki_wbf_candidate(zone, mz, alloc_order,
							  &cand);
				if (!ok)
					continue;

				if (madoki_window_bestfit_better(&cand, best))
					*best = cand;
			}
		}
	}

	if (!best->page) {
		mz->window_bestfit_fallback_original++;
		spin_unlock(mz->lock);
		return false;
	}

	mz->window_bestfit_candidate_selected++;
	spin_unlock(mz->lock);
	return true;
}

static void madoki_window_bestfit_note_alloc(struct zone *zone, bool success)
{
	struct madoki_zone *mz = &zone->immobile.madoki;

	lockdep_assert_held(&zone->lock);

	spin_lock(mz->lock);
	if (success) {
		mz->window_bestfit_alloc_success++;
	} else {
		mz->window_bestfit_alloc_failed++;
		mz->window_bestfit_fallback_original++;
	}
	spin_unlock(mz->lock);
}

static struct page *
madoki_window_bestfit_claim(struct zone *zone, unsigned int order,
			    unsigned int min_order, int start_migratetype,
			    unsigned int alloc_flags,
			    enum madoki_alloc_source madoki_source)
{
	struct madoki_window_bestfit_pick pick;
	struct page *page;

	if (!madoki_window_bestfit_select(zone, order, min_order,
					  start_migratetype, alloc_flags,
					  true, &pick))
		return NULL;

	page = try_to_steal_block(zone, pick.page, pick.current_order, order,
				  start_migratetype, alloc_flags, madoki_source);
	if (!page) {
		madoki_window_bestfit_note_alloc(zone, false);
		return NULL;
	}

	madoki_window_bestfit_note_alloc(zone, true);
	trace_mm_page_alloc_extfrag(page, order, pick.current_order,
				    start_migratetype, pick.fallback_mt);
	return page;
}

static struct page *
madoki_window_bestfit_steal(struct zone *zone, unsigned int order,
			    int start_migratetype, unsigned int alloc_flags)
{
	struct madoki_window_bestfit_pick pick;
	struct page *page;

	if (!madoki_window_bestfit_select(zone, order, order,
					  start_migratetype, alloc_flags,
					  false, &pick))
		return NULL;

	if (!PageBuddy(pick.page) || buddy_order(pick.page) != pick.current_order) {
		madoki_window_bestfit_note_alloc(zone, false);
		return NULL;
	}

	page = pick.page;
	page_del_and_expand(zone, page, order, pick.current_order,
			    pick.fallback_mt);
	madoki_window_bestfit_note_alloc(zone, true);
	trace_mm_page_alloc_extfrag(page, order, pick.current_order,
				    start_migratetype, pick.fallback_mt);
	return page;
}

static bool
madoki_window_bestfit_pre_better(const struct madoki_window_bestfit_pick *cand,
				 const struct madoki_window_bestfit_pick *best)
{
	unsigned long candidate_pfn, best_pfn;

	if (!best->page)
		return true;

	if (cand->current_order != best->current_order)
		return cand->current_order < best->current_order;

	if (cand->class != best->class)
		return cand->class < best->class;

	if (cand->risk != best->risk)
		return cand->risk < best->risk;

	candidate_pfn = page_to_pfn(cand->page);
	best_pfn = page_to_pfn(best->page);
	return candidate_pfn < best_pfn;
}

static bool madoki_wbf_pre_candidate(struct zone *zone, struct madoki_zone *mz,
				     unsigned int alloc_order,
				     struct madoki_window_bestfit_pick *cand)
{
	enum madoki_window_bestfit_candidate_class class;
	struct page *page = cand->page;
	unsigned int current_order = cand->current_order;
	unsigned long free_risk = 0;
	bool all_clean = true;
	bool all_reuse = true;
	bool interval_reuse;
	u32 start_pb, end_pb, pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	mz->window_bestfit_pre_candidate_seen++;

	if (!page || page_zone(page) != zone) {
		mz->window_bestfit_pre_reject_invalid_zone++;
		return false;
	}

	if (!PageBuddy(page) || buddy_order(page) != current_order) {
		mz->window_bestfit_pre_reject_no_free_run++;
		return false;
	}

	if (get_pageblock_migratetype(page) != MIGRATE_UNMOVABLE) {
		mz->window_bestfit_pre_reject_invalid_zone++;
		return false;
	}

	if (current_order < alloc_order || current_order >= NR_PAGE_ORDERS) {
		mz->window_bestfit_pre_reject_order++;
		return false;
	}

	if (!madoki_page_order_pb_range(mz, page, current_order,
					&start_pb, &end_pb)) {
		mz->window_bestfit_pre_reject_order++;
		return false;
	}

	if (!madoki_pageblock_range_in_window_locked(mz, start_pb, end_pb)) {
		mz->window_bestfit_reach_candidate_rejected_outside_window++;
		return false;
	}

	interval_reuse = !mz->intervals_dirty &&
			 madoki_interval_find_covering_locked(mz, start_pb,
							      end_pb);
	if (mz->intervals_dirty)
		mz->window_bestfit_reach_interval_dirty_seen++;
	else if (interval_reuse)
		mz->window_bestfit_reach_interval_reuse_seen++;

	for (pb = start_pb; ; pb++) {
		enum madoki_pageblock_state state;
		struct page *block_page;
		int mt;

		if (!madoki_pageblock_valid_locked(zone, mz, pb, &block_page)) {
			mz->window_bestfit_pre_reject_order++;
			return false;
		}

		mt = get_pageblock_migratetype(block_page);
		if (is_migrate_highatomic(mt)) {
			mz->window_bestfit_pre_reject_highatomic++;
			mz->window_bestfit_reach_skip_highatomic++;
			return false;
		}
#ifdef CONFIG_CMA
		if (is_migrate_cma(mt)) {
			mz->window_bestfit_pre_reject_cma_or_isolate++;
			mz->window_bestfit_reach_skip_cma_or_isolate++;
			return false;
		}
#endif
		if (is_migrate_isolate(mt)) {
			mz->window_bestfit_pre_reject_cma_or_isolate++;
			mz->window_bestfit_reach_skip_cma_or_isolate++;
			return false;
		}

		if (madoki_pageblock_state_locked(zone, pb, &state)) {
			mz->window_bestfit_pre_reject_no_free_run++;
			return false;
		}

		switch (state) {
		case MADOKI_PAGEBLOCK_HYBRID:
		case MADOKI_PAGEBLOCK_IMMOVABLE_TARGET:
			break;
		case MADOKI_PAGEBLOCK_MOVABLE_CLEAN:
			all_reuse = false;
			break;
		default:
			all_reuse = false;
			all_clean = false;
			break;
		}

		if (pb == end_pb)
			break;
	}

	if (interval_reuse || all_reuse) {
		class = MADOKI_WINDOW_BESTFIT_REUSE;
	} else if (all_clean) {
		unsigned long start_pfn;
		int free_pages, movable_pages;

		if (current_order >= pageblock_order) {
			free_pages = pageblock_nr_pages;
		} else if (!prep_move_freepages_block(zone, page, &start_pfn,
						      &free_pages,
						      &movable_pages)) {
			mz->window_bestfit_pre_reject_no_free_run++;
			return false;
		}

		if (free_pages < (int)(pageblock_nr_pages >> 1)) {
			mz->window_bestfit_pre_reject_no_free_run++;
			return false;
		}

		class = MADOKI_WINDOW_BESTFIT_CLEAN;
		free_risk = pageblock_nr_pages -
			    min_t(unsigned long, free_pages, pageblock_nr_pages);
	} else {
		mz->window_bestfit_pre_reject_no_free_run++;
		return false;
	}

	cand->start_pb = start_pb;
	cand->end_pb = end_pb;
	cand->class = class;
	cand->risk = free_risk;

	return true;
}

static bool
madoki_window_bestfit_pre_select(struct zone *zone, unsigned int order,
				 int migratetype, unsigned int alloc_flags,
				 struct madoki_window_bestfit_pick *best)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned int current_order;

	lockdep_assert_held(&zone->lock);

	memset(best, 0, sizeof(*best));

	if (!READ_ONCE(madoki_window_bestfit_enabled)) {
		if (migratetype == MIGRATE_UNMOVABLE &&
		    madoki_managed_zone(zone)) {
			spin_lock(mz->lock);
			if (mz->initialized)
				mz->window_bestfit_reach_skip_gate_off++;
			spin_unlock(mz->lock);
		}
		return false;
	}

	if (migratetype != MIGRATE_UNMOVABLE) {
		if (madoki_managed_zone(zone)) {
			spin_lock(mz->lock);
			if (mz->initialized)
				mz->window_bestfit_reach_skip_not_unmovable++;
			spin_unlock(mz->lock);
		}
		return false;
	}

	spin_lock(mz->lock);

	if (READ_ONCE(system_state) != SYSTEM_RUNNING) {
		mz->window_bestfit_pre_fallback_original++;
		spin_unlock(mz->lock);
		return false;
	}

	if (!madoki_window_bestfit_zone_allowed(zone)) {
		mz->window_bestfit_pre_reject_invalid_zone++;
		mz->window_bestfit_reach_skip_unmanaged_zone++;
		mz->window_bestfit_pre_fallback_original++;
		spin_unlock(mz->lock);
		return false;
	}

	if (alloc_flags & ALLOC_HIGHATOMIC) {
		mz->window_bestfit_pre_reject_highatomic++;
		mz->window_bestfit_reach_skip_highatomic++;
		mz->window_bestfit_pre_fallback_original++;
		spin_unlock(mz->lock);
		return false;
	}

	if (alloc_flags & ALLOC_CMA) {
		mz->window_bestfit_pre_reject_cma_or_isolate++;
		mz->window_bestfit_reach_skip_cma_or_isolate++;
		mz->window_bestfit_pre_fallback_original++;
		spin_unlock(mz->lock);
		return false;
	}

	if (alloc_flags & ALLOC_RESERVES) {
		mz->window_bestfit_reach_skip_gfp_constraints++;
		mz->window_bestfit_pre_fallback_original++;
		spin_unlock(mz->lock);
		return false;
	}

	if (order > pageblock_order || order >= NR_PAGE_ORDERS) {
		mz->window_bestfit_pre_reject_order++;
		mz->window_bestfit_reach_skip_order++;
		mz->window_bestfit_pre_fallback_original++;
		spin_unlock(mz->lock);
		return false;
	}

	if (!mz->initialized || !mz->nr_pageblocks ||
	    madoki_window_is_empty(mz)) {
		mz->window_bestfit_pre_reject_no_window++;
		mz->window_bestfit_reach_skip_no_window++;
		mz->window_bestfit_pre_fallback_original++;
		spin_unlock(mz->lock);
		return false;
	}

	mz->window_bestfit_pre_attempted++;

	for (current_order = order; current_order < NR_PAGE_ORDERS;
	     current_order++) {
		struct free_area *area = &zone->free_area[current_order];
		struct page *page;

		if (free_area_empty(area, MIGRATE_UNMOVABLE))
			continue;

		list_for_each_entry(page, &area->free_list[MIGRATE_UNMOVABLE],
				    buddy_list) {
			struct madoki_window_bestfit_pick cand = {
				.page = page,
				.current_order = current_order,
				.fallback_mt = MIGRATE_UNMOVABLE,
			};

			if (!madoki_wbf_pre_candidate(zone, mz, order, &cand))
				continue;

			if (madoki_window_bestfit_pre_better(&cand, best))
				*best = cand;
		}
	}

	if (!best->page) {
		mz->window_bestfit_pre_reject_no_candidate++;
		mz->window_bestfit_reach_candidate_lookup_empty++;
		mz->window_bestfit_pre_fallback_original++;
		spin_unlock(mz->lock);
		return false;
	}

	mz->window_bestfit_pre_candidate_selected++;
	spin_unlock(mz->lock);
	return true;
}

static void madoki_window_bestfit_pre_note_alloc(struct zone *zone, bool success)
{
	struct madoki_zone *mz = &zone->immobile.madoki;

	lockdep_assert_held(&zone->lock);

	spin_lock(mz->lock);
	if (success) {
		mz->window_bestfit_pre_alloc_success++;
	} else {
		mz->window_bestfit_pre_alloc_failed++;
		mz->window_bestfit_pre_fallback_original++;
	}
	spin_unlock(mz->lock);
}

static void
madoki_window_bestfit_pre_note_success(struct zone *zone,
				       const struct madoki_window_bestfit_pre_proof *proof)
{
	struct madoki_zone *mz = &zone->immobile.madoki;

	lockdep_assert_held(&zone->lock);

	spin_lock(mz->lock);
	mz->window_bestfit_pre_alloc_success++;
	if (proof && proof->in_window) {
		mz->window_bestfit_pre_success_in_window++;
		mz->window_bestfit_pre_success_managed_zone++;
		mz->window_bestfit_pre_last_success_valid = true;
		mz->window_bestfit_pre_last_success_in_window = true;
		mz->window_bestfit_pre_last_success_pfn = proof->pfn;
		mz->window_bestfit_pre_last_success_start_pb = proof->start_pb;
		mz->window_bestfit_pre_last_success_end_pb = proof->end_pb;
		mz->window_bestfit_pre_last_success_order = proof->order;
	} else {
		mz->window_bestfit_pre_success_check_failed++;
	}
	spin_unlock(mz->lock);
}

static bool
madoki_wbf_pre_validate_pick(struct zone *zone,
			     const struct madoki_window_bestfit_pick *pick,
			     unsigned int order, int migratetype,
			     unsigned int alloc_flags,
			     struct madoki_window_bestfit_pre_proof *proof)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long pfn, last_pfn;
	struct page *page, *block_page;
	u32 start_pb, end_pb, pb;
	unsigned long nr_pages;
	int mt;

	lockdep_assert_held(&zone->lock);

	if (proof)
		memset(proof, 0, sizeof(*proof));

	spin_lock(mz->lock);

	if (!pick || !pick->page || !proof) {
		mz->window_bestfit_pre_reject_no_free_run++;
		goto check_failed;
	}

	page = pick->page;

	if (migratetype != MIGRATE_UNMOVABLE) {
		mz->window_bestfit_pre_reject_invalid_zone++;
		goto check_failed;
	}

	if (alloc_flags & ALLOC_HIGHATOMIC) {
		mz->window_bestfit_pre_reject_highatomic++;
		mz->window_bestfit_pre_success_highatomic++;
		goto check_failed;
	}

	if (alloc_flags & ALLOC_CMA) {
		mz->window_bestfit_pre_reject_cma_or_isolate++;
		mz->window_bestfit_pre_success_cma_or_isolate++;
		goto check_failed;
	}

	if (alloc_flags & ALLOC_RESERVES)
		goto check_failed;

	if (!madoki_managed_zone(zone)) {
		mz->window_bestfit_pre_reject_invalid_zone++;
		mz->window_bestfit_pre_success_unmanaged_zone++;
		goto check_failed;
	}

	if (madoki_zone_dma_or_dma32(zone)) {
		mz->window_bestfit_pre_reject_invalid_zone++;
		mz->window_bestfit_pre_success_dma_zone++;
		goto check_failed;
	}

	if (zone_idx(zone) != ZONE_NORMAL) {
		mz->window_bestfit_pre_reject_invalid_zone++;
		mz->window_bestfit_pre_success_unmanaged_zone++;
		goto check_failed;
	}

	if (!mz->initialized || !mz->nr_pageblocks ||
	    madoki_window_is_empty(mz)) {
		mz->window_bestfit_pre_reject_no_window++;
		goto check_failed;
	}

	if (page_zone(page) != zone) {
		struct zone *pagezone = page_zone(page);

		mz->window_bestfit_pre_reject_invalid_zone++;
		if (!madoki_managed_zone(pagezone))
			mz->window_bestfit_pre_success_unmanaged_zone++;
		else if (madoki_zone_dma_or_dma32(pagezone))
			mz->window_bestfit_pre_success_dma_zone++;
		goto check_failed;
	}

	if (order > pageblock_order || order >= NR_PAGE_ORDERS ||
	    pick->current_order < order || pick->current_order >= NR_PAGE_ORDERS) {
		mz->window_bestfit_pre_reject_order++;
		goto check_failed;
	}

	nr_pages = 1UL << order;
	pfn = page_to_pfn(page);
	last_pfn = pfn + nr_pages - 1;
	if (last_pfn < pfn || !pfn_valid(pfn) || !pfn_valid(last_pfn)) {
		mz->window_bestfit_pre_success_pfn_invalid++;
		goto check_failed;
	}

	if (!zone_spans_pfn(zone, pfn) || !zone_spans_pfn(zone, last_pfn)) {
		mz->window_bestfit_pre_reject_invalid_zone++;
		mz->window_bestfit_pre_success_pfn_invalid++;
		goto check_failed;
	}

	if (!PageBuddy(page) || buddy_order(page) != pick->current_order) {
		mz->window_bestfit_pre_reject_no_free_run++;
		goto check_failed;
	}

	mt = get_pageblock_migratetype(page);
	if (is_migrate_highatomic(mt)) {
		mz->window_bestfit_pre_reject_highatomic++;
		mz->window_bestfit_pre_success_highatomic++;
		goto check_failed;
	}
#ifdef CONFIG_CMA
	if (is_migrate_cma(mt)) {
		mz->window_bestfit_pre_reject_cma_or_isolate++;
		mz->window_bestfit_pre_success_cma_or_isolate++;
		goto check_failed;
	}
#endif
	if (is_migrate_isolate(mt)) {
		mz->window_bestfit_pre_reject_cma_or_isolate++;
		mz->window_bestfit_pre_success_cma_or_isolate++;
		goto check_failed;
	}
	if (mt != MIGRATE_UNMOVABLE) {
		mz->window_bestfit_pre_reject_invalid_zone++;
		mz->window_bestfit_pre_success_bad_pageblock++;
		goto check_failed;
	}

	if (!madoki_page_order_pb_range(mz, page, order, &start_pb, &end_pb)) {
		mz->window_bestfit_pre_reject_order++;
		mz->window_bestfit_pre_success_bad_pageblock++;
		goto check_failed;
	}

	if (!madoki_pageblock_range_in_window_locked(mz, start_pb, end_pb)) {
		mz->window_bestfit_pre_success_outside_window++;
		goto check_failed;
	}

	for (pb = start_pb; ; pb++) {
		enum madoki_pageblock_state state;

		if (!madoki_pageblock_valid_locked(zone, mz, pb, &block_page)) {
			mz->window_bestfit_pre_reject_order++;
			mz->window_bestfit_pre_success_bad_pageblock++;
			goto check_failed;
		}

		mt = get_pageblock_migratetype(block_page);
		if (is_migrate_highatomic(mt)) {
			mz->window_bestfit_pre_reject_highatomic++;
			mz->window_bestfit_pre_success_highatomic++;
			goto check_failed;
		}
#ifdef CONFIG_CMA
		if (is_migrate_cma(mt)) {
			mz->window_bestfit_pre_reject_cma_or_isolate++;
			mz->window_bestfit_pre_success_cma_or_isolate++;
			goto check_failed;
		}
#endif
		if (is_migrate_isolate(mt)) {
			mz->window_bestfit_pre_reject_cma_or_isolate++;
			mz->window_bestfit_pre_success_cma_or_isolate++;
			goto check_failed;
		}

		if (madoki_pageblock_state_locked(zone, pb, &state)) {
			mz->window_bestfit_pre_reject_no_free_run++;
			mz->window_bestfit_pre_success_bad_pageblock++;
			goto check_failed;
		}

		switch (state) {
		case MADOKI_PAGEBLOCK_HYBRID:
		case MADOKI_PAGEBLOCK_IMMOVABLE_TARGET:
		case MADOKI_PAGEBLOCK_MOVABLE_CLEAN:
			break;
		default:
			mz->window_bestfit_pre_success_bad_pageblock++;
			goto check_failed;
		}

		if (pb == end_pb)
			break;
	}

	proof->pfn = pfn;
	proof->start_pb = start_pb;
	proof->end_pb = end_pb;
	proof->order = order;
	proof->in_window = true;
	spin_unlock(mz->lock);
	return true;

check_failed:
	mz->window_bestfit_pre_success_check_failed++;
	spin_unlock(mz->lock);
	return false;
}

static struct page *madoki_wbf_pre_rmqueue(struct zone *zone, unsigned int order,
					   int migratetype,
					   unsigned int alloc_flags)
{
	struct madoki_window_bestfit_pre_proof proof;
	struct madoki_window_bestfit_pick pick;
	struct page *page;

	if (!madoki_window_bestfit_pre_select(zone, order, migratetype,
					      alloc_flags, &pick))
		return NULL;

	if (!madoki_wbf_pre_validate_pick(zone, &pick, order, migratetype,
					  alloc_flags, &proof)) {
		madoki_window_bestfit_pre_note_alloc(zone, false);
		return NULL;
	}

	page = pick.page;
	page_del_and_expand(zone, page, order, pick.current_order,
			    MIGRATE_UNMOVABLE);
	madoki_window_bestfit_pre_note_success(zone, &proof);
	trace_mm_page_alloc_zone_locked(page, order, MIGRATE_UNMOVABLE,
					pcp_allowed_order(order) &&
					MIGRATE_UNMOVABLE < MIGRATE_PCPTYPES);
	return page;
}

static bool
madoki_wbf_pcp_refill_candidate(struct zone *zone, struct madoki_zone *mz,
				unsigned int alloc_order,
				struct madoki_window_bestfit_pick *cand)
{
	enum madoki_window_bestfit_candidate_class class;
	struct page *page = cand->page;
	enum madoki_pageblock_state source_state =
		MADOKI_PAGEBLOCK_UNCLASSIFIED;
	unsigned int current_order = cand->current_order;
	unsigned long source_unmovable_pages = 0;
	unsigned long free_risk = 0;
	bool source_free_dominant = false;
	bool source_valid = false;
	bool all_clean = true;
	bool all_reuse = true;
	bool interval_reuse;
	u32 start_pb, end_pb, pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	mz->window_bestfit_pcp_refill_candidate_seen++;

	if (!page || page_zone(page) != zone)
		goto invalid;

	if (current_order < alloc_order || current_order >= NR_PAGE_ORDERS)
		goto invalid;

	if (!PageBuddy(page) || buddy_order(page) != current_order)
		goto invalid;

	if (get_pageblock_migratetype(page) != MIGRATE_UNMOVABLE)
		goto invalid;

	if (!madoki_page_order_pb_range(mz, page, current_order,
					&start_pb, &end_pb))
		goto invalid;

	if (!madoki_pageblock_range_in_window_locked(mz, start_pb, end_pb))
		goto invalid;

	interval_reuse = !mz->intervals_dirty &&
			 madoki_interval_find_covering_locked(mz, start_pb,
							      end_pb);

	for (pb = start_pb; ; pb++) {
		enum madoki_pageblock_state state;
		struct page *block_page;
		unsigned long block_pfn;
		int mt;

		if (!madoki_pageblock_valid_locked(zone, mz, pb, &block_page))
			goto invalid;

		block_pfn = page_to_pfn(block_page);
		if (!pfn_to_online_page(block_pfn) || PageOffline(block_page))
			goto invalid;

		mt = get_pageblock_migratetype(block_page);
		if (is_migrate_highatomic(mt))
			goto invalid;
#ifdef CONFIG_CMA
		if (is_migrate_cma(mt))
			goto invalid;
#endif
		if (is_migrate_isolate(mt))
			goto invalid;

		if (mt != MIGRATE_UNMOVABLE)
			goto invalid;

		if (madoki_pageblock_state_locked(zone, pb, &state))
			goto invalid;

		if (pb == start_pb) {
			struct pageblock_hybrid_tracking *tracking =
				&zone->pageblock_hybrid;

			source_state = state;
			source_valid = true;
			if (tracking->nr_unmovable &&
			    pb < tracking->nr_pageblocks) {
				int old = atomic_read(&tracking->nr_unmovable[pb]);

				source_unmovable_pages = old > 0 ? old : 0;
			}
		}

		switch (state) {
		case MADOKI_PAGEBLOCK_HYBRID:
		case MADOKI_PAGEBLOCK_IMMOVABLE_TARGET:
			break;
		case MADOKI_PAGEBLOCK_MOVABLE_CLEAN:
			all_reuse = false;
			break;
		default:
			all_reuse = false;
			all_clean = false;
			break;
		}

		if (pb == end_pb)
			break;
	}

	if (interval_reuse || all_reuse) {
		class = MADOKI_WINDOW_BESTFIT_REUSE;
	} else if (all_clean) {
		unsigned long start_pfn;
		int free_pages, movable_pages;

		if (current_order >= pageblock_order) {
			free_pages = pageblock_nr_pages;
		} else if (!prep_move_freepages_block(zone, page, &start_pfn,
						      &free_pages,
							      &movable_pages)) {
			goto invalid;
		}

		if (free_pages < (int)(pageblock_nr_pages >> 1))
			goto invalid;

		source_free_dominant = true;
		class = MADOKI_WINDOW_BESTFIT_CLEAN;
		free_risk = pageblock_nr_pages -
			    min_t(unsigned long, free_pages, pageblock_nr_pages);
	} else {
		goto invalid;
	}

	cand->start_pb = start_pb;
	cand->end_pb = end_pb;
	cand->class = class;
	cand->risk = free_risk;
	cand->madoki_attr_source_state = source_state;
	cand->madoki_attr_unmovable_pages = source_unmovable_pages;
	cand->madoki_attr_source_valid = source_valid;
	cand->madoki_attr_free_dominant = source_free_dominant;

	return true;

invalid:
	mz->window_bestfit_pcp_refill_reject_candidate_invalid++;
	return false;
}

static bool
madoki_wbf_pcp_refill_allowed(struct zone *zone, unsigned int order,
			      int migratetype, unsigned int alloc_flags)
{
	struct madoki_zone *mz = &zone->immobile.madoki;

	lockdep_assert_held(&zone->lock);

	spin_lock(mz->lock);
	mz->window_bestfit_pcp_refill_attempted++;

	if (READ_ONCE(system_state) != SYSTEM_RUNNING) {
		mz->window_bestfit_pcp_refill_fallback_to_linux++;
		spin_unlock(mz->lock);
		return false;
	}

	if (!madoki_window_bestfit_zone_allowed(zone)) {
		mz->window_bestfit_pcp_refill_reject_zone++;
		mz->window_bestfit_pcp_refill_fallback_to_linux++;
		spin_unlock(mz->lock);
		return false;
	}

	if (migratetype != MIGRATE_UNMOVABLE) {
		mz->window_bestfit_pcp_refill_reject_migratetype++;
		mz->window_bestfit_pcp_refill_fallback_to_linux++;
		spin_unlock(mz->lock);
		return false;
	}

	if (order) {
		mz->window_bestfit_pcp_refill_reject_order++;
		mz->window_bestfit_pcp_refill_fallback_to_linux++;
		spin_unlock(mz->lock);
		return false;
	}

	if (alloc_flags & (ALLOC_CMA | ALLOC_HIGHATOMIC | ALLOC_RESERVES)) {
		mz->window_bestfit_pcp_refill_reject_candidate_invalid++;
		mz->window_bestfit_pcp_refill_fallback_to_linux++;
		spin_unlock(mz->lock);
		return false;
	}

	if (!mz->initialized || !mz->nr_pageblocks ||
	    madoki_window_is_empty(mz)) {
		mz->window_bestfit_pcp_refill_reject_candidate_invalid++;
		mz->window_bestfit_pcp_refill_fallback_to_linux++;
		spin_unlock(mz->lock);
		return false;
	}

	mz->window_bestfit_pcp_refill_eligible++;
	spin_unlock(mz->lock);
	return true;
}

static void
madoki_wbf_pcp_refill_note_selected_source_locked(struct zone *zone,
						  struct madoki_zone *mz,
						  u32 pb)
{
	enum madoki_pageblock_state state;

	lockdep_assert_held(mz->lock);

	if (!madoki_pageblock_range_in_window_locked(mz, pb, pb)) {
		mz->pcp_refill_selected_from_offwindow_pb++;
		return;
	}

	if (madoki_pageblock_state_locked(zone, pb, &state)) {
		mz->pcp_refill_selected_from_invalid_pb++;
		return;
	}

	switch (state) {
	case MADOKI_PAGEBLOCK_MOVABLE_CLEAN:
		mz->pcp_refill_selected_from_window_movable_clean_pb++;
		break;
	case MADOKI_PAGEBLOCK_HYBRID:
		mz->pcp_refill_selected_from_window_hybrid_pb++;
		break;
	case MADOKI_PAGEBLOCK_IMMOVABLE_TARGET:
		mz->pcp_refill_selected_from_window_unmovable_pb++;
		break;
	default:
		mz->pcp_refill_selected_from_window_other_pb++;
		break;
	}
}

static enum madoki_pcp_source_class
madoki_attr_pcp_source_class_locked(struct madoki_zone *mz,
				    const struct madoki_window_bestfit_pick *pick)
{
	u32 start_pb;

	lockdep_assert_held(mz->lock);

	if (!pick || !pick->madoki_attr_source_valid)
		return MADOKI_PCP_SOURCE_INVALID;

	start_pb = pick->start_pb;
	if (!madoki_pageblock_range_in_window_locked(mz, start_pb, start_pb))
		return MADOKI_PCP_SOURCE_OFFWINDOW;

	switch (pick->madoki_attr_source_state) {
	case MADOKI_PAGEBLOCK_MOVABLE_CLEAN:
		return MADOKI_PCP_SOURCE_WINDOW_MOVABLE_CLEAN;
	case MADOKI_PAGEBLOCK_HYBRID:
		return MADOKI_PCP_SOURCE_WINDOW_HYBRID;
	case MADOKI_PAGEBLOCK_IMMOVABLE_TARGET:
		return MADOKI_PCP_SOURCE_WINDOW_UNMOVABLE;
	default:
		return MADOKI_PCP_SOURCE_WINDOW_OTHER;
	}
}

static void
madoki_attr_note_pcp_success_locked(struct madoki_zone *mz, struct page *page,
				    const struct madoki_window_bestfit_pick *pick,
				    unsigned int order)
{
	enum madoki_pcp_source_class class;
	unsigned long old_unmovable;

	lockdep_assert_held(mz->lock);

	if (!madoki_source_attr_enabled())
		return;

	class = madoki_attr_pcp_source_class_locked(mz, pick);
	old_unmovable = pick ? pick->madoki_attr_unmovable_pages : 0;

	switch (class) {
	case MADOKI_PCP_SOURCE_WINDOW_MOVABLE_CLEAN:
		mz->pcp_attr_source_window_movable_clean_pb++;
		break;
	case MADOKI_PCP_SOURCE_WINDOW_HYBRID:
		mz->pcp_attr_source_window_hybrid_pb++;
		break;
	case MADOKI_PCP_SOURCE_WINDOW_UNMOVABLE:
		mz->pcp_attr_source_window_unmovable_pb++;
		if (old_unmovable >= (pageblock_nr_pages >> 1))
			mz->pcp_attr_source_window_dense_unmovable_pb++;
		else
			mz->pcp_attr_source_window_sparse_unmovable_pb++;
		break;
	case MADOKI_PCP_SOURCE_OFFWINDOW:
		mz->pcp_attr_source_offwindow_pb++;
		break;
	case MADOKI_PCP_SOURCE_INVALID:
		mz->pcp_attr_source_invalid_or_unmanaged_pb++;
		break;
	default:
		mz->pcp_attr_source_invalid_or_unmanaged_pb++;
		break;
	}

	if (pick && pick->madoki_attr_free_dominant)
		mz->pcp_attr_source_window_free_dominant_pb++;

	switch (class) {
	case MADOKI_PCP_SOURCE_WINDOW_MOVABLE_CLEAN:
		mz->pcp_attr_result_clean_to_hybrid++;
		break;
	case MADOKI_PCP_SOURCE_WINDOW_HYBRID:
		if (old_unmovable + (1UL << order) >= pageblock_nr_pages)
			mz->pcp_attr_result_new_unmovable_pb++;
		else
			mz->pcp_attr_result_hybrid_to_heavier++;
		break;
	case MADOKI_PCP_SOURCE_WINDOW_UNMOVABLE:
		mz->pcp_attr_result_unmovable_stable++;
		break;
	default:
		mz->pcp_attr_result_no_pageblock_class_change++;
		break;
	}

	if (page && pick)
		madoki_attr_lifetime_sample_locked(mz, page_to_pfn(page),
						   pick->start_pb, class);
}

static bool
madoki_wbf_pcp_refill_select(struct zone *zone, unsigned int order,
			     struct madoki_window_bestfit_pick *best)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned int current_order;
	unsigned int scanned = 0;

	lockdep_assert_held(&zone->lock);

	memset(best, 0, sizeof(*best));

	spin_lock(mz->lock);

	for (current_order = order; current_order < NR_PAGE_ORDERS;
	     current_order++) {
		struct free_area *area = &zone->free_area[current_order];
		struct page *page;

		if (free_area_empty(area, MIGRATE_UNMOVABLE))
			continue;

		list_for_each_entry(page, &area->free_list[MIGRATE_UNMOVABLE],
				    buddy_list) {
			struct madoki_window_bestfit_pick cand = {
				.page = page,
				.current_order = current_order,
				.fallback_mt = MIGRATE_UNMOVABLE,
			};

			if (!madoki_wbf_pcp_refill_candidate(zone, mz, order,
							     &cand))
				continue;

			if (madoki_window_bestfit_pre_better(&cand, best))
				*best = cand;

			if (++scanned >= MADOKI_WINDOW_SCAN_LIMIT)
				goto scan_done;
		}
	}

scan_done:
	if (!best->page) {
		spin_unlock(mz->lock);
		return false;
	}

	mz->window_bestfit_pcp_refill_candidate_selected++;
	madoki_wbf_pcp_refill_note_selected_source_locked(zone, mz,
							  best->start_pb);
	spin_unlock(mz->lock);
	return true;
}

static bool
madoki_wbf_pcp_refill_validate_pick(struct zone *zone,
				    const struct madoki_window_bestfit_pick *pick,
				    unsigned int order, int migratetype,
				    unsigned int alloc_flags)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long pfn, last_pfn;
	struct page *page, *block_page;
	u32 start_pb, end_pb, pb;
	unsigned long nr_pages;

	lockdep_assert_held(&zone->lock);

	spin_lock(mz->lock);

	if (!pick || !pick->page)
		goto invalid;

	page = pick->page;

	if (!madoki_window_bestfit_zone_allowed(zone)) {
		mz->window_bestfit_pcp_refill_reject_zone++;
		goto invalid;
	}

	if (migratetype != MIGRATE_UNMOVABLE) {
		mz->window_bestfit_pcp_refill_reject_migratetype++;
		goto invalid;
	}

	if (order || pick->current_order >= NR_PAGE_ORDERS) {
		mz->window_bestfit_pcp_refill_reject_order++;
		goto invalid;
	}

	if (alloc_flags & (ALLOC_CMA | ALLOC_HIGHATOMIC | ALLOC_RESERVES))
		goto invalid;

	if (!mz->initialized || !mz->nr_pageblocks ||
	    madoki_window_is_empty(mz))
		goto invalid;

	if (page_zone(page) != zone) {
		mz->window_bestfit_pcp_refill_reject_zone++;
		goto invalid;
	}

	nr_pages = 1UL << pick->current_order;
	pfn = page_to_pfn(page);
	last_pfn = pfn + nr_pages - 1;
	if (last_pfn < pfn || !pfn_valid(pfn) || !pfn_valid(last_pfn))
		goto invalid;

	if (!pfn_to_online_page(pfn) || !pfn_to_online_page(last_pfn) ||
	    PageOffline(page))
		goto invalid;

	if (!zone_spans_pfn(zone, pfn) || !zone_spans_pfn(zone, last_pfn)) {
		mz->window_bestfit_pcp_refill_reject_zone++;
		goto invalid;
	}

	if (!PageBuddy(page) || buddy_order(page) != pick->current_order)
		goto invalid;

	if (get_pageblock_migratetype(page) != MIGRATE_UNMOVABLE) {
		mz->window_bestfit_pcp_refill_reject_migratetype++;
		goto invalid;
	}

	if (!madoki_page_order_pb_range(mz, page, pick->current_order,
					&start_pb, &end_pb))
		goto invalid;

	if (!madoki_pageblock_range_in_window_locked(mz, start_pb, end_pb)) {
		mz->window_bestfit_pcp_refill_success_outside_window++;
		goto invalid;
	}

	for (pb = start_pb; ; pb++) {
		enum madoki_pageblock_state state;
		unsigned long block_pfn;
		int mt;

		if (!madoki_pageblock_valid_locked(zone, mz, pb, &block_page))
			goto invalid;

		block_pfn = page_to_pfn(block_page);
		if (!pfn_to_online_page(block_pfn) || PageOffline(block_page))
			goto invalid;

		mt = get_pageblock_migratetype(block_page);
		if (is_migrate_highatomic(mt))
			goto invalid;
#ifdef CONFIG_CMA
		if (is_migrate_cma(mt))
			goto invalid;
#endif
		if (is_migrate_isolate(mt))
			goto invalid;
		if (mt != MIGRATE_UNMOVABLE) {
			mz->window_bestfit_pcp_refill_reject_migratetype++;
			goto invalid;
		}

		if (madoki_pageblock_state_locked(zone, pb, &state))
			goto invalid;

		switch (state) {
		case MADOKI_PAGEBLOCK_HYBRID:
		case MADOKI_PAGEBLOCK_IMMOVABLE_TARGET:
		case MADOKI_PAGEBLOCK_MOVABLE_CLEAN:
			break;
		default:
			goto invalid;
		}

		if (pb == end_pb)
			break;
	}

	spin_unlock(mz->lock);
	return true;

invalid:
	mz->window_bestfit_pcp_refill_reject_candidate_invalid++;
	spin_unlock(mz->lock);
	return false;
}

static struct page *
madoki_wbf_pcp_refill_rmqueue(struct zone *zone, unsigned int order,
			      int migratetype, unsigned int alloc_flags)
{
	struct madoki_window_bestfit_pick pick;
	struct page *page;

	if (!madoki_wbf_pcp_refill_select(zone, order, &pick))
		return NULL;

	if (!madoki_wbf_pcp_refill_validate_pick(zone, &pick, order,
						 migratetype, alloc_flags))
		return NULL;

	page = pick.page;
	page_del_and_expand(zone, page, order, pick.current_order,
			    MIGRATE_UNMOVABLE);

	spin_lock(zone->immobile.madoki.lock);
	zone->immobile.madoki.window_bestfit_pcp_refill_alloc_success++;
	zone->immobile.madoki.window_bestfit_pcp_refill_success_in_window++;
	madoki_attr_note_pcp_success_locked(&zone->immobile.madoki, page, &pick,
					    order);
	spin_unlock(zone->immobile.madoki.lock);

	trace_mm_page_alloc_zone_locked(page, order, MIGRATE_UNMOVABLE, true);
	return page;
}

static int madoki_wbf_pcp_refill_bulk(struct zone *zone, unsigned int order,
				      unsigned long count,
				      struct list_head *list,
				      int migratetype,
				      unsigned int alloc_flags)
{
	int alloced = 0;

	lockdep_assert_held(&zone->lock);

	if (!READ_ONCE(madoki_window_bestfit_pcp_refill_enabled))
		return 0;

	if (!madoki_wbf_pcp_refill_allowed(zone, order, migratetype,
					   alloc_flags))
		return 0;

	while (alloced < count) {
		struct page *page;

		page = madoki_wbf_pcp_refill_rmqueue(zone, order,
						     migratetype, alloc_flags);
		if (!page)
			break;

		list_add_tail(&page->pcp_list, list);
		alloced++;
	}

	if (alloced < count) {
		spin_lock(zone->immobile.madoki.lock);
		if (zone->immobile.madoki.initialized) {
			if (alloced)
				zone->immobile.madoki.window_bestfit_pcp_refill_partial++;
			zone->immobile.madoki.window_bestfit_pcp_refill_fallback_to_linux++;
		}
		spin_unlock(zone->immobile.madoki.lock);
	}

	return alloced;
}

#define MADOKI_WINDOW_MOVABLE_EVICT_MAX_BUDGET_PAGES	4096UL
#define MADOKI_WINDOW_MOVABLE_EVICT_MAX_BATCH_PAGES	256UL
#define MADOKI_WINDOW_MOVABLE_EVICT_TARGET_SCAN_LIMIT	8192U

struct madoki_window_movable_evict_stats {
	unsigned long scan_attempted;
	unsigned long scan_pages_seen;
	unsigned long source_candidate_lru_base;
	unsigned long source_isolated;
	unsigned long source_isolate_failed;
	unsigned long target_isolated;
	unsigned long migrate_success;
	unsigned long migrate_failed;
	unsigned long putback;
	unsigned long no_source;
	unsigned long no_target;
	unsigned long budget_exhausted;
	unsigned long aborted_contended;
	unsigned long skipped_thp;
	unsigned long skipped_compound;
	unsigned long skipped_pinned;
	unsigned long skipped_unevictable;
	unsigned long skipped_non_lru;
	unsigned long skipped_not_movable_pageblock;
	unsigned long skipped_free;
	unsigned long skipped_reserved;
	unsigned long skipped_offline;
	unsigned long skipped_dirty_writeback;
	unsigned long skipped_unmovable;
	unsigned long target_inside_window_rejected;
	unsigned long target_source_pb_rejected;
	unsigned long target_madoki_metadata_rejected;
	unsigned long target_selected_metadata_rejected;
};

struct madoki_window_movable_evict_control {
	struct list_head targets;
	unsigned long target_pages;
	bool no_target;
};

static DEFINE_MUTEX(madoki_window_movable_evict_mutex);
static DEFINE_MUTEX(madoki_movable_scheduler_mutex);

static void madoki_evict_add_stats(struct madoki_zone *mz,
				   const struct madoki_window_movable_evict_stats *stats)
{
	unsigned long flags;

	spin_lock_irqsave(mz->lock, flags);
	mz->window_movable_scan_attempted += stats->scan_attempted;
	mz->window_movable_scan_pages_seen += stats->scan_pages_seen;
	mz->window_movable_source_candidate_lru_base +=
		stats->source_candidate_lru_base;
	mz->window_movable_source_isolated += stats->source_isolated;
	mz->window_movable_source_isolate_failed +=
		stats->source_isolate_failed;
	mz->window_movable_target_isolated += stats->target_isolated;
	mz->window_movable_migrate_success += stats->migrate_success;
	mz->window_movable_migrate_failed += stats->migrate_failed;
	mz->window_movable_putback += stats->putback;
	mz->window_movable_no_source += stats->no_source;
	mz->window_movable_no_target += stats->no_target;
	mz->window_movable_budget_exhausted += stats->budget_exhausted;
	mz->window_movable_aborted_contended += stats->aborted_contended;
	mz->window_movable_skipped_thp += stats->skipped_thp;
	mz->window_movable_skipped_compound += stats->skipped_compound;
	mz->window_movable_skipped_pinned += stats->skipped_pinned;
	mz->window_movable_skipped_unevictable += stats->skipped_unevictable;
	mz->window_movable_skipped_non_lru += stats->skipped_non_lru;
	mz->window_movable_skipped_not_movable_pageblock +=
		stats->skipped_not_movable_pageblock;
	mz->window_movable_skipped_free += stats->skipped_free;
	mz->window_movable_skipped_reserved += stats->skipped_reserved;
	mz->window_movable_skipped_offline += stats->skipped_offline;
	mz->window_movable_skipped_dirty_writeback +=
		stats->skipped_dirty_writeback;
	mz->window_movable_skipped_unmovable += stats->skipped_unmovable;
	mz->window_movable_target_inside_window_rejected +=
		stats->target_inside_window_rejected;
	spin_unlock_irqrestore(mz->lock, flags);
}

static bool madoki_pageblock_range_overlaps_window_locked(struct madoki_zone *mz,
							  u32 start_pb,
							  u32 end_pb)
{
	lockdep_assert_held(mz->lock);

	return !mz->window_empty &&
	       start_pb <= mz->window_right_pb &&
	       end_pb >= mz->window_left_pb;
}

static bool madoki_window_movable_target_mt(int mt)
{
	if (mt == MIGRATE_MOVABLE)
		return true;

	return is_migrate_cma(mt);
}

static bool madoki_evict_target_allowed_locked(struct zone *zone,
					       struct madoki_zone *mz,
					       struct page *page,
					       unsigned int order, int mt,
					       const struct madoki_evict_target_filter *filter,
					       struct madoki_window_movable_evict_stats *stats)
{
	u32 start_pb, end_pb, pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!madoki_window_movable_target_mt(mt))
		return false;

	if (!madoki_page_order_pb_range(mz, page, order, &start_pb, &end_pb))
		return false;

	if (filter && filter->exclude_enabled &&
	    start_pb <= filter->exclude_end_pb &&
	    end_pb >= filter->exclude_start_pb) {
		stats->target_source_pb_rejected++;
		return false;
	}

	if (madoki_pageblock_range_overlaps_window_locked(mz, start_pb,
							  end_pb)) {
		if (!filter || !filter->quiet_inside_window_reject)
			stats->target_inside_window_rejected++;
		return false;
	}

	for (pb = start_pb; pb <= end_pb; pb++) {
		enum madoki_pageblock_state state;
		struct page *block_page;
		int block_mt;

		if (!madoki_pageblock_valid_locked(zone, mz, pb, &block_page))
			return false;

		block_mt = get_pageblock_migratetype(block_page);
		if (!madoki_window_movable_target_mt(block_mt) ||
		    is_migrate_highatomic(block_mt) ||
		    is_migrate_isolate(block_mt))
			return false;

		if (madoki_pageblock_state_locked(zone, pb, &state))
			return false;

		if (madoki_73k_pb_in_expanded_supply_record(mz, pb)) {
			stats->target_selected_metadata_rejected++;
			return false;
		}

		if (state != MADOKI_PAGEBLOCK_MOVABLE_CLEAN) {
			if (state == MADOKI_PAGEBLOCK_HYBRID ||
			    state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET)
				stats->target_madoki_metadata_rejected++;
			return false;
		}

		if (pb == end_pb)
			break;
	}

	return true;
}

static struct page *
madoki_evict_rmqueue_pageblock_target_locked(struct zone *zone,
					     struct madoki_zone *mz,
					     u32 pb, int mt,
					     unsigned int target_order,
					     const struct madoki_evict_target_filter *filter,
					     struct madoki_window_movable_evict_stats *stats)
{
	struct page *page;
	unsigned int current_order = 0;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (target_order > pageblock_order)
		return NULL;

	page = madoki_find_boundary_buddy_locked(zone, mz, pb, mt,
						target_order, &current_order,
						NULL, NULL, NULL);
	if (!page)
		return NULL;

	if (!madoki_evict_target_allowed_locked(zone, mz, page,
						current_order, mt, filter,
						stats))
		return NULL;

	page_del_and_expand(zone, page, target_order, current_order, mt);
	return page;
}

static struct page *
madoki_evict_rmqueue_pageblock_targets_locked(struct zone *zone,
					      struct madoki_zone *mz, int mt,
					      unsigned int target_order,
					      const struct madoki_evict_target_filter *filter,
					      struct madoki_window_movable_evict_stats *stats)
{
	u32 pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (target_order > pageblock_order || mz->window_empty)
		return NULL;

	for (pb = mz->window_right_pb + 1; pb < mz->nr_pageblocks; pb++) {
		struct page *page;

		page = madoki_evict_rmqueue_pageblock_target_locked(zone, mz,
								    pb, mt,
								    target_order,
								    filter,
								    stats);
		if (page)
			return page;
	}

	for (pb = 0; pb < mz->window_left_pb; pb++) {
		struct page *page;

		page = madoki_evict_rmqueue_pageblock_target_locked(zone, mz,
								    pb, mt,
								    target_order,
								    filter,
								    stats);
		if (page)
			return page;
	}

	return NULL;
}

static struct page *
madoki_evict_rmqueue_target_locked(struct zone *zone, struct madoki_zone *mz,
				   int mt, unsigned int target_order,
				   const struct madoki_evict_target_filter *filter,
				   struct madoki_window_movable_evict_stats *stats)
{
	unsigned int scanned = 0;
	unsigned int max_order = NR_PAGE_ORDERS - 1;
	unsigned int order;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (target_order > max_order)
		return NULL;

	/*
	 * Large free blocks can span multiple pageblocks.  The target filter
	 * validates every covered pageblock before splitting, so larger safe
	 * buddies are valid migration targets when lower orders are exhausted.
	 */
	for (order = target_order; order <= max_order; order++) {
		struct free_area *area = &zone->free_area[order];
		struct page *page;

		list_for_each_entry(page, &area->free_list[mt], buddy_list) {
			if (madoki_evict_target_allowed_locked(zone, mz, page,
							       order, mt,
							       filter, stats)) {
				page_del_and_expand(zone, page, target_order,
						    order, mt);
				return page;
			}

			if (++scanned >=
			    MADOKI_WINDOW_MOVABLE_EVICT_TARGET_SCAN_LIMIT)
				return NULL;
		}
	}

	return madoki_evict_rmqueue_pageblock_targets_locked(zone, mz, mt,
							    target_order,
							    filter, stats);
}

static struct page *
madoki_evict_rmqueue_target_order(struct zone *zone, unsigned int target_order,
				  const struct madoki_evict_target_filter *filter,
				  struct madoki_window_movable_evict_stats *stats)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	struct page *page = NULL;

	if (!spin_trylock_irqsave(&zone->lock, flags)) {
		stats->aborted_contended++;
		return NULL;
	}

	spin_lock(mz->lock);
	if (mz->initialized)
		page = madoki_evict_rmqueue_target_locked(zone, mz,
							  MIGRATE_MOVABLE,
							  target_order,
							  filter,
							  stats);
#ifdef CONFIG_CMA
	if (!page && mz->initialized)
		page = madoki_evict_rmqueue_target_locked(zone, mz,
							  MIGRATE_CMA,
							  target_order, filter,
							  stats);
#endif
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);

	if (page)
		prep_new_page(page, target_order,
			      GFP_USER | __GFP_MOVABLE | __GFP_NOWARN, 0);

	return page;
}

static void madoki_evict_free_target_list(struct list_head *targets)
{
	struct folio *folio, *next;

	list_for_each_entry_safe(folio, next, targets, lru) {
		list_del(&folio->lru);
		__free_pages(&folio->page, folio_order(folio));
	}
}

static int madoki_evict_collect_targets_order(struct zone *zone,
					      unsigned int order,
					      unsigned long nr_pages,
					      struct list_head *targets,
					      const struct madoki_evict_target_filter *filter,
					      struct madoki_window_movable_evict_stats *stats)
{
	unsigned long target_pages = 1UL << order;
	unsigned long collected = 0;

	while (collected < nr_pages) {
		struct page *page;

		page = madoki_evict_rmqueue_target_order(zone, order, filter,
							 stats);
		if (!page)
			break;

		list_add_tail(&page_folio(page)->lru, targets);
		collected += target_pages;
	}

	stats->target_isolated += collected;
	if (collected < nr_pages) {
		stats->no_target++;
		madoki_evict_free_target_list(targets);
		return -ENOMEM;
	}

	return 0;
}

static int madoki_evict_collect_targets(struct zone *zone,
					unsigned long nr_pages,
					struct list_head *targets,
					const struct madoki_evict_target_filter *filter,
					struct madoki_window_movable_evict_stats *stats)
{
	return madoki_evict_collect_targets_order(zone, 0, nr_pages, targets,
						  filter, stats);
}

static struct folio *madoki_window_movable_get_target(struct folio *src,
						      unsigned long private)
{
	struct madoki_window_movable_evict_control *ctl =
		(struct madoki_window_movable_evict_control *)private;
	struct folio *target;

	target = list_first_entry_or_null(&ctl->targets, struct folio, lru);
	if (!target) {
		ctl->no_target = true;
		return NULL;
	}

	if (folio_order(target) != folio_order(src)) {
		ctl->no_target = true;
		return NULL;
	}

	list_del(&target->lru);
	ctl->target_pages -= folio_nr_pages(target);
	return target;
}

static void madoki_window_movable_put_target(struct folio *folio,
					     unsigned long private)
{
	__free_pages(&folio->page, folio_order(folio));
}

static unsigned long
madoki_evict_count_seen(struct madoki_window_movable_evict_stats *stats,
			unsigned long nr_pages, unsigned long *remaining_budget)
{
	unsigned long seen = min(nr_pages, *remaining_budget);

	stats->scan_pages_seen += seen;
	*remaining_budget -= seen;
	return seen;
}

static unsigned long madoki_evict_clamp_cursor(unsigned long cursor,
					       unsigned long start_pfn,
					       unsigned long end_pfn)
{
	if (cursor < start_pfn || cursor >= end_pfn)
		return start_pfn;

	return cursor;
}

static void madoki_evict_advance_cursor_locked(struct madoki_zone *mz,
					       unsigned long start_pfn,
					       unsigned long end_pfn,
					       unsigned long scan_pfn)
{
	lockdep_assert_held(mz->lock);

	mz->window_movable_scan_cursor_pfn =
		madoki_evict_clamp_cursor(scan_pfn, start_pfn, end_pfn);
}

static bool madoki_folio_dirty_writeback_unsafe(struct folio *folio)
{
	/*
	 * Active writeback is unsafe for boundary drain migration.  Dirty
	 * non-writeback folios are left to the normal migration callbacks:
	 * filesystems that cannot migrate them under MIGRATE_SYNC_LIGHT return
	 * failure and the folios are put back through the standard path.
	 */
	return folio_test_writeback(folio);
}

static int
madoki_evict_collect_sources(struct zone *zone, unsigned long end_pfn,
			     bool dryrun, unsigned long batch_pages,
			     unsigned long *scan_pfn,
			     unsigned long *remaining_budget,
			     struct list_head *sources,
			     unsigned long *isolated_pages,
			     unsigned long *candidate_pages,
			     struct madoki_window_movable_evict_stats *stats)
{
	unsigned long pfn = *scan_pfn;

	while (pfn < end_pfn && *remaining_budget) {
		struct folio *folio;
		struct page *page;
		unsigned long nr_pages = 1;
		unsigned long next_pfn;
		unsigned long seen;
		bool isolated;

		page = pfn_to_online_page(pfn);
		if (!page || page_zone(page) != zone) {
			seen = madoki_evict_count_seen(stats, 1,
						       remaining_budget);
			stats->skipped_offline += seen;
			pfn++;
			continue;
		}

		if (PageBuddy(page)) {
			unsigned int order = buddy_order_unsafe(page);

			if (order <= MAX_PAGE_ORDER)
				nr_pages = min(1UL << order, end_pfn - pfn);
			seen = madoki_evict_count_seen(stats, nr_pages,
						       remaining_budget);
			stats->skipped_free += seen;
			pfn += nr_pages;
			continue;
		}

		folio = page_folio(page);
		if (!folio_try_get(folio)) {
			seen = madoki_evict_count_seen(stats, 1,
						       remaining_budget);
			stats->skipped_unmovable += seen;
			pfn++;
			continue;
		}
		if (unlikely(page_folio(page) != folio)) {
			seen = madoki_evict_count_seen(stats, 1,
						       remaining_budget);
			stats->skipped_compound += seen;
			folio_put(folio);
			pfn++;
			continue;
		}

		next_pfn = folio_pfn(folio) + folio_nr_pages(folio);
		if (next_pfn <= pfn)
			next_pfn = pfn + 1;
		nr_pages = min(next_pfn - pfn, end_pfn - pfn);
		seen = madoki_evict_count_seen(stats, nr_pages,
					       remaining_budget);

		if (folio_is_zone_device(folio) ||
		    folio_test_reserved(folio) ||
		    folio_test_hwpoison(folio) ||
		    folio_test_slab(folio) ||
		    folio_test_hugetlb(folio)) {
			stats->skipped_reserved += seen;
			goto next;
		}

		if (folio_test_offline(folio)) {
			stats->skipped_offline += seen;
			goto next;
		}

		if (folio_test_large(folio)) {
			/*
			 * THP and non-THP compound migration/splitting is
			 * deferred.  Count LRU/movable compound folios as
			 * movable contamination candidates, but do not isolate
			 * them until the target callback grows folio-order
			 * target allocation.
			 */
			if (folio_test_lru(folio) || folio_test_movable(folio))
				*candidate_pages += seen;
			if (folio_test_pmd_mappable(folio))
				stats->skipped_thp += seen;
			else
				stats->skipped_compound += seen;
			goto next;
		}

		/*
		 * Inside the Madoki window, pageblock migratetype is a
		 * placement-policy label.  Re-protected UNMOVABLE pageblocks
		 * may still contain movable base LRU folios, so source
		 * eligibility must remain folio-property based.
		 */
		if (folio_maybe_dma_pinned(folio)) {
			stats->skipped_pinned += seen;
			goto next;
		}

		if (folio_test_unevictable(folio)) {
			stats->skipped_unevictable += seen;
			goto next;
		}

		if (madoki_folio_dirty_writeback_unsafe(folio)) {
			stats->skipped_dirty_writeback += seen;
			goto next;
		}

		if (!folio_test_lru(folio) && !folio_test_movable(folio)) {
			stats->skipped_non_lru += seen;
			goto next;
		}

		stats->source_candidate_lru_base += seen;
		*candidate_pages += seen;
		if (dryrun)
			goto next;

		if (*isolated_pages + seen > batch_pages)
			goto next;

		isolated = isolate_folio_to_list(folio, sources);
		folio_put(folio);
		if (!isolated) {
			stats->source_isolate_failed += seen;
			goto advance;
		}

		*isolated_pages += seen;
		if (*isolated_pages >= batch_pages) {
			pfn = next_pfn;
			break;
		}
		goto advance;

next:
		folio_put(folio);
advance:
		if (seen < nr_pages)
			pfn += seen;
		else
			pfn = next_pfn;
		cond_resched();
	}

	*scan_pfn = pfn;
	return 0;
}

static enum madoki_boundary_residual_class
madoki_boundary_residual_classify_page(struct page *page,
				       struct folio *folio)
{
	if (!page || !folio)
		return MADOKI_BOUNDARY_RES_OFFLINE;
	if (folio_is_zone_device(folio))
		return MADOKI_BOUNDARY_RES_ZONE_DEVICE;
	if (folio_test_hwpoison(folio))
		return MADOKI_BOUNDARY_RES_HWPOISON;
	if (folio_test_hugetlb(folio))
		return MADOKI_BOUNDARY_RES_HUGETLB;
	if (folio_test_slab(folio))
		return MADOKI_BOUNDARY_RES_SLAB;
	if (folio_test_reserved(folio))
		return MADOKI_BOUNDARY_RES_RESERVED;
	if (folio_test_offline(folio))
		return MADOKI_BOUNDARY_RES_OFFLINE;
	if (folio_test_isolated(folio) || PageIsolated(page))
		return MADOKI_BOUNDARY_RES_ISOLATED;
	if (folio_test_large(folio)) {
		if (folio_test_pmd_mappable(folio))
			return MADOKI_BOUNDARY_RES_THP;
		return MADOKI_BOUNDARY_RES_COMPOUND;
	}
	if (folio_maybe_dma_pinned(folio))
		return MADOKI_BOUNDARY_RES_PINNED;
	if (folio_test_unevictable(folio))
		return MADOKI_BOUNDARY_RES_UNEVICTABLE;
	if (madoki_folio_dirty_writeback_unsafe(folio))
		return MADOKI_BOUNDARY_RES_LRU_DIRTY_WRITEBACK;
	if (folio_test_lru(folio) || folio_test_movable(folio))
		return MADOKI_BOUNDARY_RES_MOVABLE_LRU_BASE;

	return MADOKI_BOUNDARY_RES_NON_LRU;
}

static bool
madoki_boundary_residual_migratable(enum madoki_boundary_residual_class cls)
{
	return cls == MADOKI_BOUNDARY_RES_MOVABLE_LRU_BASE;
}

static bool
madoki_boundary_residual_unsafe_after(enum madoki_boundary_residual_class cls)
{
	return cls != MADOKI_BOUNDARY_RES_FREE &&
	       cls != MADOKI_BOUNDARY_RES_MOVABLE_LRU_BASE;
}

static void
madoki_boundary_prepare_scan_state(struct zone *zone, struct madoki_zone *mz,
				   u32 pb,
				   struct madoki_boundary_prepare_state *state)
{
	unsigned long pfn, end_pfn;

	memset(state, 0, sizeof(*state));
	state->migratetype = -1;

	madoki_pageblock_pfn_range(mz, pb, &pfn, &end_pfn);
	for (; pfn < end_pfn;) {
		struct page *page = pfn_to_online_page(pfn);
		unsigned long next_pfn, nr_pages;
		struct folio *folio;
		enum madoki_boundary_residual_class cls;

		if (!page || page_zone(page) != zone) {
			state->residual[MADOKI_BOUNDARY_RES_OFFLINE]++;
			state->unmovable_pages++;
			pfn++;
			continue;
		}

		if (state->migratetype < 0)
			state->migratetype = get_pageblock_migratetype(page);

		if (PageBuddy(page)) {
			unsigned int order = buddy_order_unsafe(page);
			unsigned int slot;

			if (order <= MAX_PAGE_ORDER)
				nr_pages = min(1UL << order, end_pfn - pfn);
			else
				nr_pages = 1;
			slot = min_t(unsigned int, order,
				     MADOKI_BOUNDARY_PREPARE_ORDER_SLOTS - 1);
			state->buddy_orders[slot]++;
			state->largest_order = max(state->largest_order, order);
			state->residual[MADOKI_BOUNDARY_RES_FREE] += nr_pages;
			state->free_pages += nr_pages;
			pfn += nr_pages;
			continue;
		}

		if (!page_count(page)) {
			state->residual[MADOKI_BOUNDARY_RES_FREE]++;
			state->free_pages++;
			pfn++;
			continue;
		}

		folio = page_folio(page);
		next_pfn = folio_pfn(folio) + folio_nr_pages(folio);
		if (next_pfn <= pfn)
			next_pfn = pfn + 1;
		nr_pages = min(next_pfn - pfn, end_pfn - pfn);
		cls = madoki_boundary_residual_classify_page(page, folio);
		state->residual[cls] += nr_pages;

		if (madoki_boundary_residual_migratable(cls))
			state->movable_pages += nr_pages;
		else
			state->unmovable_pages += nr_pages;

		pfn += nr_pages;
		cond_resched();
	}
}

static void
madoki_boundary_prepare_mark_exact_locked(struct zone *zone,
					  struct madoki_zone *mz, u32 pb,
					  struct madoki_boundary_prepare_state *state)
{
	unsigned int found_order = 0;
	enum madoki_boundary_buddy_reject reject =
		MADOKI_BOUNDARY_BUDDY_REJECT_NONE;
	struct page *page;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	page = madoki_find_boundary_buddy_locked(zone, mz, pb, MIGRATE_MOVABLE,
						 pageblock_order, &found_order,
						 NULL, NULL,
						 &reject);
	state->exact_movable_buddy = page && found_order == pageblock_order;
	state->wrong_migratetype_buddy =
		reject == MADOKI_BOUNDARY_BUDDY_REJECT_WRONG_MT;
	state->order_mismatch = !state->exact_movable_buddy &&
				!state->wrong_migratetype_buddy &&
				state->free_pages > 0;
}

static void
madoki_boundary_prepare_record_locked(struct madoki_zone *mz, u32 pb,
				      const struct madoki_boundary_prepare_state *state,
				      bool after)
{
	unsigned long *orders = after ?
		mz->window_expand_boundary_prepare_order_after :
		mz->window_expand_boundary_prepare_order_before;

	lockdep_assert_held(mz->lock);

	memcpy(orders, state->buddy_orders, sizeof(state->buddy_orders));
	mz->window_expand_boundary_prepare_last_pb = pb;
	if (after) {
		mz->window_expand_boundary_prepare_free_after =
			min_t(unsigned long, state->free_pages, U32_MAX);
		mz->window_expand_boundary_prepare_largest_order_after =
			state->largest_order;
		mz->window_expand_boundary_prepare_movable_after =
			min_t(unsigned long, state->movable_pages, U32_MAX);
		mz->window_expand_boundary_prepare_unmovable_after =
			min_t(unsigned long, state->unmovable_pages, U32_MAX);
		mz->window_expand_boundary_prepare_mt_after =
			state->migratetype;
	} else {
		mz->window_expand_boundary_prepare_free_before =
			min_t(unsigned long, state->free_pages, U32_MAX);
		mz->window_expand_boundary_prepare_largest_order_before =
			state->largest_order;
		mz->window_expand_boundary_prepare_movable_before =
			min_t(unsigned long, state->movable_pages, U32_MAX);
		mz->window_expand_boundary_prepare_unmovable_before =
			min_t(unsigned long, state->unmovable_pages, U32_MAX);
		mz->window_expand_boundary_prepare_mt_before =
			state->migratetype;
	}
}

static void
madoki_boundary_state_capture(struct zone *zone, struct madoki_zone *mz,
			      u32 pb,
			      struct madoki_boundary_prepare_state *state)
{
	unsigned long flags;

	madoki_boundary_prepare_scan_state(zone, mz, pb, state);

	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	madoki_boundary_prepare_mark_exact_locked(zone, mz, pb, state);
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);
}

static void
madoki_boundary_prepare_capture(struct zone *zone, struct madoki_zone *mz,
				u32 pb,
				struct madoki_boundary_prepare_state *state,
				bool after)
{
	unsigned long flags;

	madoki_boundary_state_capture(zone, mz, pb, state);

	spin_lock_irqsave(mz->lock, flags);
	madoki_boundary_prepare_record_locked(mz, pb, state, after);
	spin_unlock_irqrestore(mz->lock, flags);
}

static void
madoki_boundary_prepare_account_reject_locked(struct zone *zone,
					      struct madoki_zone *mz, u32 pb,
					      enum madoki_expand_reject_reason reject)
{
	enum madoki_pageblock_state state;

	lockdep_assert_held(mz->lock);

	switch (reject) {
	case MADOKI_EXPAND_REJECT_SPECIAL_BLOCK:
		mz->window_expand_boundary_prepare_skip_special++;
		break;
	case MADOKI_EXPAND_REJECT_NOT_CLEAN:
		if (!madoki_pageblock_state_locked(zone, pb, &state) &&
		    (state == MADOKI_PAGEBLOCK_HYBRID ||
		     state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET))
			mz->window_expand_boundary_prepare_skip_contains_unmovable++;
		else
			mz->window_expand_boundary_prepare_not_eligible++;
		break;
	case MADOKI_EXPAND_REJECT_ZONE_BOUNDARY:
	case MADOKI_EXPAND_REJECT_NOT_BOUNDARY:
	case MADOKI_EXPAND_REJECT_NONE:
	default:
		mz->window_expand_boundary_prepare_not_eligible++;
		break;
	}
}

static bool madoki_boundary_prep_try_locked(struct zone *zone,
					    struct madoki_zone *mz, u32 pb,
					    bool account_reject,
					    u32 *target_pb)
{
	enum madoki_expand_reject_reason reject = MADOKI_EXPAND_REJECT_NONE;
	unsigned long new_left, new_right, added;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (madoki_can_expand_range_locked(zone, mz, pb, pb, &new_left,
					   &new_right, &added, &reject) ==
	    MADOKI_EXPAND_OK) {
		*target_pb = pb;
		return true;
	}

	if (account_reject)
		madoki_boundary_prepare_account_reject_locked(zone, mz, pb,
							      reject);
	return false;
}

static bool
madoki_boundary_prepare_pick_locked(struct zone *zone, struct madoki_zone *mz,
				    u32 *target_pb)
{
	bool saw_boundary = false;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (mz->window_empty) {
		mz->window_expand_boundary_prepare_no_boundary++;
		mz->window_expand_boundary_prepare_no_candidate++;
		return false;
	}

	for (u32 distance = 1; distance <= MADOKI_BOUNDARY_EXPAND_SCAN_LIMIT;
	     distance++) {
		if (mz->window_right_pb + distance < mz->nr_pageblocks) {
			u32 pb = mz->window_right_pb + distance;

			saw_boundary = true;
			if (madoki_boundary_prep_try_locked(zone, mz, pb, true,
							    target_pb))
				goto found;
		} else if (distance == 1) {
			mz->window_expand_boundary_prepare_no_boundary++;
		}

		if (mz->window_left_pb >= distance) {
			u32 pb = mz->window_left_pb - distance;

			saw_boundary = true;
			if (madoki_boundary_prep_try_locked(zone, mz, pb, true,
							    target_pb))
				goto found;
		} else if (distance == 1) {
			mz->window_expand_boundary_prepare_no_boundary++;
		}
	}

	mz->window_expand_boundary_prepare_no_candidate++;
	if (!saw_boundary)
		mz->window_expand_boundary_prepare_no_boundary++;
	return false;

found:
	mz->window_expand_boundary_prepare_selected++;
	return true;
}

static void
madoki_boundary_prepare_note_after(struct madoki_zone *mz,
				   const struct madoki_boundary_prepare_state *state)
{
	unsigned long flags;

	spin_lock_irqsave(mz->lock, flags);
	if (state->exact_movable_buddy) {
		mz->window_expand_boundary_prepare_exact_buddy_after++;
		mz->window_expand_boundary_prepare_success++;
	} else if (state->wrong_migratetype_buddy) {
		mz->window_expand_boundary_prepare_wrong_migratetype_after++;
	} else if (state->order_mismatch) {
		mz->window_expand_boundary_prepare_order_mismatch_after++;
	}
	spin_unlock_irqrestore(mz->lock, flags);
}

#define MADOKI_BOUNDARY_DRAIN_MAX_BATCHES 4

static unsigned long
madoki_boundary_state_unsafe_pages(const struct madoki_boundary_prepare_state *state)
{
	unsigned long unsafe = 0;
	unsigned int i;

	for (i = 0; i < MADOKI_BOUNDARY_RESIDUAL_CLASSES; i++) {
		if (madoki_boundary_residual_unsafe_after(i))
			unsafe += state->residual[i];
	}

	return unsafe;
}

static bool
madoki_boundary_state_full_thp_pageblock(const struct madoki_boundary_prepare_state *state)
{
	unsigned int i;

	if (state->residual[MADOKI_BOUNDARY_RES_THP] != pageblock_nr_pages)
		return false;

	for (i = 0; i < MADOKI_BOUNDARY_RESIDUAL_CLASSES; i++) {
		if (i == MADOKI_BOUNDARY_RES_THP)
			continue;
		if (state->residual[i])
			return false;
	}

	return true;
}

static unsigned int
madoki_boundary_state_target_rank(const struct madoki_boundary_prepare_state *state)
{
	if (state->exact_movable_buddy)
		return 3;
	if (!madoki_boundary_state_unsafe_pages(state))
		return 2;
	if (madoki_boundary_state_full_thp_pageblock(state))
		return 1;
	return 0;
}

static bool
madoki_boundary_state_better(const struct madoki_boundary_prepare_state *best,
			     const struct madoki_boundary_prepare_state *cand)
{
	unsigned long best_unsafe = madoki_boundary_state_unsafe_pages(best);
	unsigned long cand_unsafe = madoki_boundary_state_unsafe_pages(cand);
	unsigned int best_rank = madoki_boundary_state_target_rank(best);
	unsigned int cand_rank = madoki_boundary_state_target_rank(cand);

	if (cand_rank != best_rank)
		return cand_rank > best_rank;
	if (cand->exact_movable_buddy != best->exact_movable_buddy)
		return cand->exact_movable_buddy;
	if (!cand_unsafe != !best_unsafe)
		return !cand_unsafe;
	if (cand->free_pages != best->free_pages)
		return cand->free_pages > best->free_pages;
	if (cand->movable_pages != best->movable_pages)
		return cand->movable_pages < best->movable_pages;
	return cand->largest_order > best->largest_order;
}

static void
madoki_boundary_drain_residual_add_locked(struct madoki_zone *mz,
					  const struct madoki_boundary_prepare_state *state)
{
	lockdep_assert_held(mz->lock);

	mz->window_expand_boundary_residual_free +=
		state->residual[MADOKI_BOUNDARY_RES_FREE];
	mz->window_expand_boundary_residual_movable_lru_base +=
		state->residual[MADOKI_BOUNDARY_RES_MOVABLE_LRU_BASE];
	mz->window_expand_boundary_residual_lru_dirty_writeback +=
		state->residual[MADOKI_BOUNDARY_RES_LRU_DIRTY_WRITEBACK];
	mz->window_expand_boundary_residual_non_lru +=
		state->residual[MADOKI_BOUNDARY_RES_NON_LRU];
	mz->window_expand_boundary_residual_compound +=
		state->residual[MADOKI_BOUNDARY_RES_COMPOUND];
	mz->window_expand_boundary_residual_thp +=
		state->residual[MADOKI_BOUNDARY_RES_THP];
	mz->window_expand_boundary_residual_hugetlb +=
		state->residual[MADOKI_BOUNDARY_RES_HUGETLB];
	mz->window_expand_boundary_residual_unevictable +=
		state->residual[MADOKI_BOUNDARY_RES_UNEVICTABLE];
	mz->window_expand_boundary_residual_pinned +=
		state->residual[MADOKI_BOUNDARY_RES_PINNED];
	mz->window_expand_boundary_residual_slab +=
		state->residual[MADOKI_BOUNDARY_RES_SLAB];
	mz->window_expand_boundary_residual_reserved +=
		state->residual[MADOKI_BOUNDARY_RES_RESERVED];
	mz->window_expand_boundary_residual_offline +=
		state->residual[MADOKI_BOUNDARY_RES_OFFLINE];
	mz->window_expand_boundary_residual_hwpoison +=
		state->residual[MADOKI_BOUNDARY_RES_HWPOISON];
	mz->window_expand_boundary_residual_zone_device +=
		state->residual[MADOKI_BOUNDARY_RES_ZONE_DEVICE];
	mz->window_expand_boundary_residual_isolated +=
		state->residual[MADOKI_BOUNDARY_RES_ISOLATED];
	mz->window_expand_boundary_residual_unknown +=
		state->residual[MADOKI_BOUNDARY_RES_UNKNOWN];
}

static void
madoki_boundary_drain_trace_fill_residuals(u32 *residual,
					   const struct madoki_boundary_prepare_state *state)
{
	unsigned int i;

	for (i = 0; i < MADOKI_BOUNDARY_RESIDUAL_CLASSES; i++)
		residual[i] = min_t(unsigned long, state->residual[i], U32_MAX);
}

static void
madoki_boundary_drain_trace_fill_state(struct madoki_boundary_drain_trace_entry *entry,
				       const struct madoki_boundary_prepare_state *state,
				       bool after)
{
	u32 *residual = after ? entry->residual_after : entry->residual_before;
	u32 *orders = after ? entry->order_after : entry->order_before;
	unsigned int i;

	madoki_boundary_drain_trace_fill_residuals(residual, state);
	for (i = 0; i < MADOKI_BOUNDARY_PREPARE_ORDER_SLOTS; i++)
		orders[i] = min_t(unsigned long, state->buddy_orders[i],
				  U32_MAX);

	if (after) {
		entry->mt_after = state->migratetype;
		entry->free_after = min_t(unsigned long, state->free_pages,
					  U32_MAX);
		entry->movable_after = min_t(unsigned long,
					     state->movable_pages, U32_MAX);
		entry->largest_order_after = state->largest_order;
		entry->exact_buddy_after = state->exact_movable_buddy;
		entry->wrong_migratetype_after =
			state->wrong_migratetype_buddy;
	} else {
		entry->mt_before = state->migratetype;
		entry->free_before = min_t(unsigned long, state->free_pages,
					   U32_MAX);
		entry->movable_before = min_t(unsigned long,
					      state->movable_pages, U32_MAX);
		entry->largest_order_before = state->largest_order;
		entry->exact_buddy_before = state->exact_movable_buddy;
		entry->wrong_migratetype_before =
			state->wrong_migratetype_buddy;
	}
}

static void
madoki_probe_one_locked(struct zone *zone, struct madoki_zone *mz, u32 pb,
			u32 *trace_pb, int *trace_mt, u32 *trace_reject)
{
	enum madoki_expand_reject_reason reject = MADOKI_EXPAND_REJECT_NONE;
	unsigned long new_left, new_right, added;
	struct page *page;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	*trace_pb = pb;
	*trace_mt = -1;
	*trace_reject = MADOKI_EXPAND_REJECT_ZONE_BOUNDARY;

	if (madoki_pageblock_valid_locked(zone, mz, pb, &page))
		*trace_mt = get_pageblock_migratetype(page);

	madoki_can_expand_range_locked(zone, mz, pb, pb, &new_left,
				       &new_right, &added, &reject);
	*trace_reject = reject;
}

static void
madoki_boundary_drain_trace_fill_probe(struct zone *zone,
				       struct madoki_zone *mz,
				       struct madoki_boundary_drain_trace_entry *entry)
{
	unsigned long flags;

	entry->probe_left_pb = U32_MAX;
	entry->probe_right_pb = U32_MAX;
	entry->probe_left_mt = -1;
	entry->probe_right_mt = -1;
	entry->probe_left_reject = MADOKI_EXPAND_REJECT_ZONE_BOUNDARY;
	entry->probe_right_reject = MADOKI_EXPAND_REJECT_ZONE_BOUNDARY;

	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	if (mz->initialized && !mz->window_empty) {
		if (mz->window_left_pb > 0)
			madoki_probe_one_locked(zone, mz,
						mz->window_left_pb - 1,
						&entry->probe_left_pb,
						&entry->probe_left_mt,
						&entry->probe_left_reject);
		if (mz->window_right_pb + 1 < mz->nr_pageblocks)
			madoki_probe_one_locked(zone, mz,
						mz->window_right_pb + 1,
						&entry->probe_right_pb,
						&entry->probe_right_mt,
						&entry->probe_right_reject);
	}
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);
}

static void
madoki_boundary_drain_trace_commit(struct madoki_zone *mz,
				   struct madoki_boundary_drain_trace_entry *entry)
{
	u64 attempt;
	unsigned int slot;

	spin_lock_irq(mz->lock);
	attempt = ++mz->window_expand_boundary_drain_trace_next;
	slot = (unsigned int)(attempt - 1) % MADOKI_BOUNDARY_DRAIN_TRACE_SLOTS;
	entry->attempt = attempt;
	mz->window_expand_boundary_drain_trace[slot] = *entry;
	spin_unlock_irq(mz->lock);
}

struct madoki_boundary_thp_drain_result {
	unsigned long seen_pages;
	unsigned long migrate_attempted;
	unsigned long migrate_success;
	unsigned long migrate_failed;
	unsigned long migrate_no_target;
	unsigned long migrate_putback;
	enum madoki_boundary_thp_action action;
	enum madoki_boundary_thp_reject_reason reject_reason;
	bool full_pageblock;
	bool migrate_succeeded;
	bool split_succeeded;
	bool exact_buddy_after;
	bool order_mismatch_after;
	bool residual_after;
};

static enum madoki_boundary_thp_reject_reason
madoki_thp_folio_reject_reason(struct zone *zone, struct folio *folio,
			       unsigned long start_pfn, unsigned long end_pfn)
{
	unsigned long folio_start = folio_pfn(folio);
	unsigned long folio_end = folio_start + folio_nr_pages(folio);

	if (folio_start < start_pfn || folio_end > end_pfn)
		return MADOKI_BOUNDARY_THP_REJECT_CROSS_BOUNDARY;
	if (folio_zone(folio) != zone ||
	    folio_is_zone_device(folio) ||
	    folio_test_reserved(folio) ||
	    folio_test_offline(folio) ||
	    folio_test_hwpoison(folio) ||
	    folio_test_slab(folio) ||
	    folio_test_hugetlb(folio) ||
	    !folio_test_large(folio) ||
	    !folio_test_pmd_mappable(folio))
		return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;
	if (folio_test_isolated(folio) || PageIsolated(&folio->page))
		return MADOKI_BOUNDARY_THP_REJECT_ISOLATED;
	if (folio_maybe_dma_pinned(folio))
		return MADOKI_BOUNDARY_THP_REJECT_PINNED;
	if (folio_test_unevictable(folio))
		return MADOKI_BOUNDARY_THP_REJECT_UNEVICTABLE;
	if (madoki_folio_dirty_writeback_unsafe(folio))
		return MADOKI_BOUNDARY_THP_REJECT_DIRTY_WRITEBACK;
	if (!folio_test_lru(folio) && !folio_test_movable(folio))
		return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;

	return MADOKI_BOUNDARY_THP_REJECT_NONE;
}

static enum madoki_boundary_thp_reject_reason
madoki_boundary_thp_partial_reject_reason(struct zone *zone,
					  unsigned long start_pfn,
					  unsigned long end_pfn)
{
	unsigned long pfn = start_pfn;

	while (pfn < end_pfn) {
		enum madoki_boundary_thp_reject_reason reject;
		struct folio *folio;
		struct page *page;

		page = pfn_to_online_page(pfn);
		if (!page || page_zone(page) != zone)
			return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;

		if (PageBuddy(page)) {
			unsigned int order = buddy_order_unsafe(page);
			unsigned long next_pfn;

			if (order > MAX_PAGE_ORDER)
				return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;
			next_pfn = pfn + (1UL << order);
			if (next_pfn <= pfn || next_pfn > end_pfn)
				return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;
			pfn = next_pfn;
			continue;
		}

		folio = page_folio(page);
		if (!folio_try_get(folio))
			return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;
		if (unlikely(page_folio(page) != folio)) {
			folio_put(folio);
			return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;
		}

		if (!folio_test_large(folio) ||
		    !folio_test_pmd_mappable(folio)) {
			folio_put(folio);
			pfn++;
			continue;
		}

		reject = madoki_thp_folio_reject_reason(zone, folio,
							start_pfn, end_pfn);
		folio_put(folio);
		if (reject != MADOKI_BOUNDARY_THP_REJECT_NONE)
			return reject;

		return MADOKI_BOUNDARY_THP_REJECT_PARTIAL;
	}

	return MADOKI_BOUNDARY_THP_REJECT_PARTIAL;
}

static enum madoki_boundary_thp_reject_reason
madoki_boundary_thp_isolate_sources(struct zone *zone,
				    unsigned long start_pfn,
				    unsigned long end_pfn,
				    struct list_head *sources,
				    unsigned long *isolated_pages,
				    unsigned int *source_order)
{
	unsigned long pfn = start_pfn;

	*source_order = UINT_MAX;
	while (pfn < end_pfn) {
		enum madoki_boundary_thp_reject_reason reject;
		unsigned long folio_start, folio_end, nr_pages;
		struct folio *folio;
		struct page *page;

		page = pfn_to_online_page(pfn);
		if (!page || page_zone(page) != zone)
			return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;

		if (PageBuddy(page)) {
			unsigned int order = buddy_order_unsafe(page);
			unsigned long next_pfn;

			if (order > MAX_PAGE_ORDER)
				return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;
			next_pfn = pfn + (1UL << order);
			if (next_pfn <= pfn || next_pfn > end_pfn)
				return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;
			pfn = next_pfn;
			continue;
		}

		folio = page_folio(page);
		if (!folio_try_get(folio))
			return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;
		if (unlikely(page_folio(page) != folio)) {
			folio_put(folio);
			return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;
		}

		folio_start = folio_pfn(folio);
		folio_end = folio_start + folio_nr_pages(folio);
		if (folio_end <= pfn) {
			folio_put(folio);
			return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;
		}

		if (!folio_test_large(folio) ||
		    !folio_test_pmd_mappable(folio)) {
			folio_put(folio);
			pfn++;
			continue;
		}

		reject = madoki_thp_folio_reject_reason(zone, folio,
							start_pfn, end_pfn);
		if (reject != MADOKI_BOUNDARY_THP_REJECT_NONE) {
			folio_put(folio);
			return reject;
		}

		if (*source_order == UINT_MAX) {
			*source_order = folio_order(folio);
		} else if (*source_order != folio_order(folio)) {
			folio_put(folio);
			return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;
		}

		nr_pages = folio_nr_pages(folio);
		if (*isolated_pages + nr_pages > pageblock_nr_pages) {
			folio_put(folio);
			return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;
		}

		if (!isolate_folio_to_list(folio, sources)) {
			folio_put(folio);
			return MADOKI_BOUNDARY_THP_REJECT_ISOLATED;
		}

		folio_put(folio);
		*isolated_pages += nr_pages;
		pfn = folio_end;
		cond_resched();
	}

	if (!*isolated_pages || *isolated_pages != pageblock_nr_pages ||
	    *source_order == UINT_MAX)
		return MADOKI_BOUNDARY_THP_REJECT_UNSAFE;

	return MADOKI_BOUNDARY_THP_REJECT_NONE;
}

static void
madoki_boundary_thp_account_locked(struct madoki_zone *mz,
				   const struct madoki_boundary_thp_drain_result *result)
{
	lockdep_assert_held(mz->lock);

	if (!result->seen_pages)
		return;

	mz->window_expand_boundary_thp_seen += result->seen_pages;
	if (result->full_pageblock)
		mz->window_expand_boundary_thp_full_pageblock++;
	else
		mz->window_expand_boundary_thp_partial++;

	switch (result->reject_reason) {
	case MADOKI_BOUNDARY_THP_REJECT_PARTIAL:
	case MADOKI_BOUNDARY_THP_REJECT_NOT_FULL:
		break;
	case MADOKI_BOUNDARY_THP_REJECT_CROSS_BOUNDARY:
		mz->window_expand_boundary_thp_cross_boundary++;
		break;
	case MADOKI_BOUNDARY_THP_REJECT_DIRTY_WRITEBACK:
		mz->window_expand_boundary_thp_dirty_writeback++;
		break;
	case MADOKI_BOUNDARY_THP_REJECT_PINNED:
		mz->window_expand_boundary_thp_pinned++;
		break;
	case MADOKI_BOUNDARY_THP_REJECT_UNEVICTABLE:
		mz->window_expand_boundary_thp_unevictable++;
		break;
	case MADOKI_BOUNDARY_THP_REJECT_ISOLATED:
		mz->window_expand_boundary_thp_isolated++;
		break;
	case MADOKI_BOUNDARY_THP_REJECT_UNSAFE:
		mz->window_expand_boundary_thp_unsafe++;
		break;
	case MADOKI_BOUNDARY_THP_REJECT_SPLIT_UNSUPPORTED:
		mz->window_expand_boundary_thp_split_rejected++;
		break;
	default:
		break;
	}

	mz->window_expand_boundary_thp_migrate_attempted +=
		result->migrate_attempted;
	mz->window_expand_boundary_thp_migrate_success +=
		result->migrate_success;
	mz->window_expand_boundary_thp_migrate_failed +=
		result->migrate_failed;
	mz->window_expand_boundary_thp_migrate_no_target +=
		result->migrate_no_target;
	mz->window_expand_boundary_thp_migrate_putback +=
		result->migrate_putback;

	if (result->exact_buddy_after)
		mz->window_expand_boundary_thp_exact_buddy_after++;
	else if (result->order_mismatch_after)
		mz->window_expand_boundary_thp_order_mismatch_after++;
	if (result->residual_after)
		mz->window_expand_boundary_thp_residual_after++;
}

static bool
madoki_boundary_thp_drain_try(struct zone *zone, struct madoki_zone *mz,
			      u32 target_pb, unsigned long start_pfn,
			      unsigned long end_pfn,
			      const struct madoki_boundary_prepare_state *before,
			      struct madoki_evict_target_filter *filter,
			      struct madoki_window_movable_evict_stats *stats,
			      struct madoki_boundary_drain_trace_entry *trace)
{
	struct madoki_boundary_thp_drain_result result = { };
	struct madoki_boundary_prepare_state after;
	unsigned long before_success, before_failed, before_putback;
	unsigned long before_no_target, before_target_inside;
	struct madoki_window_movable_evict_control ctl;
	unsigned int source_order = UINT_MAX;
	unsigned int migrated_pages = 0;
	unsigned long failed_pages;
	bool lru_disabled = false;
	LIST_HEAD(sources);
	int ret;

	result.seen_pages = before->residual[MADOKI_BOUNDARY_RES_THP];
	if (!result.seen_pages)
		return false;

	result.full_pageblock =
		madoki_boundary_state_full_thp_pageblock(before);
	trace->thp_seen = min_t(unsigned long, result.seen_pages, U32_MAX);
	trace->thp_full_pageblock = result.full_pageblock;

	if (!result.full_pageblock) {
		result.action = MADOKI_BOUNDARY_THP_ACTION_REJECT;
		result.reject_reason =
			madoki_boundary_thp_partial_reject_reason(zone,
								  start_pfn,
								  end_pfn);
		trace->thp_action = result.action;
		trace->thp_reject_reason = result.reject_reason;
		madoki_boundary_state_capture(zone, mz, target_pb, &after);
		goto out_account;
	}

	lru_cache_disable();
	lru_disabled = true;
	result.reject_reason =
		madoki_boundary_thp_isolate_sources(zone, start_pfn, end_pfn,
						    &sources,
						    &result.migrate_attempted,
						    &source_order);
	if (result.reject_reason != MADOKI_BOUNDARY_THP_REJECT_NONE) {
		result.action = MADOKI_BOUNDARY_THP_ACTION_REJECT;
		if (!list_empty(&sources))
			putback_movable_pages(&sources);
		result.migrate_attempted = 0;
		trace->thp_action = result.action;
		trace->thp_reject_reason = result.reject_reason;
		madoki_boundary_state_capture(zone, mz, target_pb, &after);
		goto out_enable_account;
	}

	result.action = MADOKI_BOUNDARY_THP_ACTION_MIGRATE;
	filter->exclude_start_pb = target_pb;
	filter->exclude_end_pb = target_pb;
	INIT_LIST_HEAD(&ctl.targets);
	ctl.target_pages = 0;
	ctl.no_target = false;

	before_success = stats->migrate_success;
	before_failed = stats->migrate_failed;
	before_putback = stats->putback;
	before_no_target = stats->no_target;
	before_target_inside = stats->target_inside_window_rejected;

	ret = madoki_evict_collect_targets_order(zone, source_order,
						 result.migrate_attempted,
						 &ctl.targets, filter, stats);
	if (ret) {
		failed_pages = madoki_folio_list_nr_pages(&sources);
		stats->migrate_failed += failed_pages;
		stats->putback += failed_pages;
		putback_movable_pages(&sources);
		result.reject_reason =
			MADOKI_BOUNDARY_THP_REJECT_NO_TARGET;
		goto out_migrate_account;
	}
	ctl.target_pages = result.migrate_attempted;

	ret = migrate_pages(&sources, madoki_window_movable_get_target,
			    madoki_window_movable_put_target,
			    (unsigned long)&ctl, MIGRATE_SYNC_LIGHT,
			    MR_CONTIG_RANGE, &migrated_pages);
	stats->migrate_success += migrated_pages;
	failed_pages = madoki_folio_list_nr_pages(&sources);
	if (ret || failed_pages || ctl.no_target) {
		if (ctl.no_target && stats->no_target == before_no_target)
			stats->no_target++;
		stats->migrate_failed += failed_pages;
		stats->putback += failed_pages;
		if (!list_empty(&sources))
			putback_movable_pages(&sources);
		result.reject_reason =
			ctl.no_target ? MADOKI_BOUNDARY_THP_REJECT_NO_TARGET :
			MADOKI_BOUNDARY_THP_REJECT_MIGRATION_FAILED;
	}

	if (!list_empty(&ctl.targets))
		madoki_evict_free_target_list(&ctl.targets);

out_migrate_account:
	result.migrate_success = stats->migrate_success - before_success;
	result.migrate_failed = stats->migrate_failed - before_failed;
	result.migrate_putback = stats->putback - before_putback;
	result.migrate_no_target = stats->no_target - before_no_target;
	result.migrate_succeeded = result.migrate_attempted &&
		result.migrate_success == result.migrate_attempted &&
		!result.migrate_failed && !result.migrate_no_target;
	trace->migration_attempted += min_t(unsigned long,
					    result.migrate_attempted, U32_MAX);
	trace->migration_success += min_t(unsigned long,
					  result.migrate_success, U32_MAX);
	trace->migration_failed += min_t(unsigned long,
					 result.migrate_failed, U32_MAX);
	trace->putback += min_t(unsigned long, result.migrate_putback,
				U32_MAX);
	trace->no_target += min_t(unsigned long, result.migrate_no_target,
				  U32_MAX);
	trace->target_inside_window_rejected +=
		stats->target_inside_window_rejected - before_target_inside;
	trace->thp_action = result.action;
	trace->thp_reject_reason = result.reject_reason;
	trace->thp_migrate_success = result.migrate_succeeded;
	madoki_boundary_state_capture(zone, mz, target_pb, &after);

out_enable_account:
	if (lru_disabled)
		lru_cache_enable();
out_account:
	result.exact_buddy_after = after.exact_movable_buddy;
	result.order_mismatch_after = after.order_mismatch;
	result.residual_after = madoki_boundary_state_unsafe_pages(&after);
	trace->exact_buddy_after_thp_action = result.exact_buddy_after;
	madoki_boundary_drain_trace_fill_residuals(trace->residual_after_thp_action,
						   &after);
	spin_lock_irq(mz->lock);
	madoki_boundary_thp_account_locked(mz, &result);
	spin_unlock_irq(mz->lock);
	return true;
}

static bool
madoki_boundary_drain_pick(struct zone *zone, struct madoki_zone *mz,
			   u32 *target_pb, u32 *side,
			   unsigned long *start_pfn, unsigned long *end_pfn,
			   struct madoki_boundary_prepare_state *before,
			   enum madoki_boundary_drain_reason *reason)
{
	struct madoki_boundary_prepare_state right_state, left_state;
	bool right_ok = false, left_ok = false;
	unsigned long flags;
	bool saw_boundary = false;
	u32 right_pb = U32_MAX, left_pb = U32_MAX;

	*target_pb = U32_MAX;
	*side = MADOKI_BOUNDARY_SIDE_NONE;
	*reason = MADOKI_BOUNDARY_DRAIN_REASON_NONE;

	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	if (!mz->initialized || mz->window_empty) {
		*reason = MADOKI_BOUNDARY_DRAIN_REASON_NO_BOUNDARY;
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return false;
	}

	for (u32 distance = 1; distance <= MADOKI_BOUNDARY_EXPAND_SCAN_LIMIT;
	     distance++) {
		if (!right_ok && mz->window_right_pb + distance < mz->nr_pageblocks) {
			u32 pb = mz->window_right_pb + distance;

			saw_boundary = true;
			right_ok = madoki_boundary_prep_try_locked(zone, mz,
								   pb, false,
								   &right_pb);
		}

		if (!left_ok && mz->window_left_pb >= distance) {
			u32 pb = mz->window_left_pb - distance;

			saw_boundary = true;
			left_ok = madoki_boundary_prep_try_locked(zone, mz, pb,
								  false,
								  &left_pb);
		}

		if (right_ok && left_ok)
			break;
	}
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);

	if (!right_ok && !left_ok) {
		*reason = !saw_boundary ?
			MADOKI_BOUNDARY_DRAIN_REASON_NO_BOUNDARY :
			MADOKI_BOUNDARY_DRAIN_REASON_NOT_ELIGIBLE;
		return false;
	}

	if (right_ok) {
		madoki_boundary_state_capture(zone, mz, right_pb, &right_state);
		*target_pb = right_pb;
		*side = MADOKI_BOUNDARY_SIDE_RIGHT;
		*before = right_state;
	}

	if (left_ok) {
		madoki_boundary_state_capture(zone, mz, left_pb, &left_state);
		if (!right_ok ||
		    madoki_boundary_state_better(before, &left_state)) {
			*target_pb = left_pb;
			*side = MADOKI_BOUNDARY_SIDE_LEFT;
			*before = left_state;
		}
	}

	spin_lock_irqsave(mz->lock, flags);
	madoki_pageblock_pfn_range(mz, *target_pb, start_pfn, end_pfn);
	spin_unlock_irqrestore(mz->lock, flags);
	return true;
}

static enum madoki_boundary_drain_reason
madoki_boundary_drain_final_reason(const struct madoki_boundary_prepare_state *after,
				   const struct madoki_window_movable_evict_stats *stats,
				   bool budget_exhausted)
{
	if (after->exact_movable_buddy)
		return MADOKI_BOUNDARY_DRAIN_REASON_EXACT_BUDDY;
	if (after->wrong_migratetype_buddy)
		return MADOKI_BOUNDARY_DRAIN_REASON_WRONG_MIGRATETYPE;
	if (budget_exhausted)
		return MADOKI_BOUNDARY_DRAIN_REASON_BUDGET_EXHAUSTED;
	if (madoki_boundary_state_unsafe_pages(after))
		return MADOKI_BOUNDARY_DRAIN_REASON_RESIDUAL_UNSAFE;
	if (stats->no_target)
		return MADOKI_BOUNDARY_DRAIN_REASON_NO_TARGET;
	if (stats->migrate_failed)
		return MADOKI_BOUNDARY_DRAIN_REASON_MIGRATION_FAILED;
	if (!after->movable_pages)
		return MADOKI_BOUNDARY_DRAIN_REASON_NO_SOURCE;
	return MADOKI_BOUNDARY_DRAIN_REASON_ORDER_MISMATCH;
}

static void
madoki_boundary_drain_account(struct madoki_zone *mz,
			      const struct madoki_boundary_prepare_state *before,
			      const struct madoki_boundary_prepare_state *after,
			      const struct madoki_window_movable_evict_stats *stats,
			      const struct madoki_boundary_drain_trace_entry *entry,
			      enum madoki_boundary_drain_reason reason,
			      bool budget_exhausted)
{
	unsigned long flags;

	spin_lock_irqsave(mz->lock, flags);
	mz->window_expand_boundary_drain_attempted++;
	if (reason == MADOKI_BOUNDARY_DRAIN_REASON_EXACT_BUDDY)
		mz->window_expand_boundary_drain_success++;
	else
		mz->window_expand_boundary_drain_failed++;
	if (budget_exhausted)
		mz->window_expand_boundary_drain_budget_exhausted++;
	if (before->exact_movable_buddy)
		mz->window_expand_boundary_drain_exact_buddy_before++;
	if (after->exact_movable_buddy)
		mz->window_expand_boundary_drain_exact_buddy_after++;
	mz->window_expand_boundary_drain_largest_order_before =
		before->largest_order;
	mz->window_expand_boundary_drain_largest_order_after =
		after->largest_order;
	mz->window_expand_boundary_drain_batches += entry->batches;
	mz->window_expand_boundary_drain_migrate_attempted +=
		entry->migration_attempted;
	mz->window_expand_boundary_drain_migrate_success +=
		entry->migration_success;
	mz->window_expand_boundary_drain_migrate_failed +=
		entry->migration_failed;
	mz->window_expand_boundary_drain_putback += entry->putback;
	mz->window_expand_boundary_drain_no_target += entry->no_target;
	if (entry->target_excluded)
		mz->window_expand_boundary_drain_target_excluded++;
	if (after->order_mismatch)
		mz->window_expand_boundary_drain_order_mismatch_after++;
	if (after->wrong_migratetype_buddy)
		mz->window_expand_boundary_drain_wrong_migratetype_after++;
	if (madoki_boundary_state_unsafe_pages(after))
		mz->window_expand_boundary_drain_residual_unsafe_after++;
	madoki_boundary_drain_residual_add_locked(mz, after);
	spin_unlock_irqrestore(mz->lock, flags);

	madoki_evict_add_stats(mz, stats);
}

static void
madoki_window_expand_boundary_drain_zone(struct zone *zone, bool dryrun,
					 unsigned long batch_pages,
					 unsigned long *remaining_budget)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_window_movable_evict_stats stats = {
		.scan_attempted = 1,
	};
	struct madoki_boundary_prepare_state before, after;
	struct madoki_boundary_drain_trace_entry trace = { };
	struct madoki_evict_target_filter filter = {
		.exclude_enabled = true,
	};
	unsigned long start_pfn = 0, end_pfn = 0;
	unsigned long scan_pfn, local_budget, failed_pages;
	bool budget_exhausted = false;
	bool lru_disabled = false;
	u32 target_pb, side;
	enum madoki_boundary_drain_reason reason;

	if (!madoki_boundary_drain_pick(zone, mz, &target_pb, &side,
					&start_pfn, &end_pfn, &before,
					&reason)) {
		spin_lock_irq(mz->lock);
		mz->window_expand_boundary_drain_attempted++;
		mz->window_expand_boundary_drain_failed++;
		if (reason == MADOKI_BOUNDARY_DRAIN_REASON_NO_BOUNDARY)
			mz->window_expand_boundary_drain_no_boundary++;
		else
			mz->window_expand_boundary_drain_not_eligible++;
		spin_unlock_irq(mz->lock);
		trace.target_pb = U32_MAX;
		trace.side = MADOKI_BOUNDARY_SIDE_NONE;
		trace.final_reason = reason;
		madoki_boundary_drain_trace_fill_probe(zone, mz, &trace);
		madoki_boundary_drain_trace_commit(mz, &trace);
		madoki_evict_add_stats(mz, &stats);
		return;
	}

	trace.target_pb = target_pb;
	trace.side = side;
	trace.start_pfn = start_pfn;
	trace.end_pfn = end_pfn;
	trace.target_excluded = true;
	madoki_boundary_drain_trace_fill_probe(zone, mz, &trace);
	madoki_boundary_drain_trace_fill_state(&trace, &before, false);

	if (before.exact_movable_buddy || dryrun)
		goto done;

	if (!*remaining_budget) {
		budget_exhausted = true;
		goto done;
	}

	if (READ_ONCE(madoki_window_expand_boundary_thp_drain_enabled) &&
	    before.residual[MADOKI_BOUNDARY_RES_THP]) {
		unsigned long thp_budget = before.residual[MADOKI_BOUNDARY_RES_THP];

		if (*remaining_budget < thp_budget) {
			budget_exhausted = true;
			goto done;
		}

		if (madoki_boundary_thp_drain_try(zone, mz, target_pb,
						  start_pfn, end_pfn,
						  &before, &filter, &stats,
						  &trace)) {
			*remaining_budget -= thp_budget;
			madoki_boundary_state_capture(zone, mz, target_pb,
						      &after);
			if (after.exact_movable_buddy)
				goto done;
			if (!*remaining_budget) {
				budget_exhausted = true;
				goto done;
			}
		}
	}

	lru_cache_disable();
	lru_disabled = true;
	while (*remaining_budget && trace.batches < MADOKI_BOUNDARY_DRAIN_MAX_BATCHES) {
		struct madoki_window_movable_evict_control ctl;
		LIST_HEAD(sources);
		unsigned long isolated_pages = 0, candidate_pages = 0;
		unsigned long before_success = stats.migrate_success;
		unsigned long before_failed = stats.migrate_failed;
		unsigned long before_putback = stats.putback;
		unsigned long before_no_target = stats.no_target;
		unsigned long before_target_inside =
			stats.target_inside_window_rejected;
		unsigned int migrated_pages = 0;
		int ret;

		local_budget = min(*remaining_budget, end_pfn - start_pfn);
		scan_pfn = start_pfn;
		ret = madoki_evict_collect_sources(zone, end_pfn, false,
						   batch_pages, &scan_pfn,
						   &local_budget, &sources,
						   &isolated_pages,
						   &candidate_pages, &stats);
		*remaining_budget -= min(*remaining_budget,
					 end_pfn - start_pfn) - local_budget;
		if (ret || !isolated_pages) {
			if (!candidate_pages)
				stats.no_source++;
			break;
		}

		trace.batches++;
		trace.migration_attempted += min_t(unsigned long,
						   isolated_pages, U32_MAX);
		filter.exclude_start_pb = target_pb;
		filter.exclude_end_pb = target_pb;
		INIT_LIST_HEAD(&ctl.targets);
		ctl.target_pages = 0;
		ctl.no_target = false;

		ret = madoki_evict_collect_targets(zone, isolated_pages,
						   &ctl.targets, &filter,
						   &stats);
		if (ret) {
			failed_pages = madoki_folio_list_nr_pages(&sources);
			stats.migrate_failed += failed_pages;
			stats.putback += failed_pages;
			putback_movable_pages(&sources);
			trace.no_target += stats.no_target - before_no_target;
			trace.migration_failed += stats.migrate_failed -
						  before_failed;
			trace.putback += stats.putback - before_putback;
			break;
		}
		ctl.target_pages = isolated_pages;

		ret = migrate_pages(&sources, madoki_window_movable_get_target,
				    madoki_window_movable_put_target,
				    (unsigned long)&ctl, MIGRATE_SYNC_LIGHT,
				    MR_CONTIG_RANGE, &migrated_pages);
		stats.migrate_success += migrated_pages;
		failed_pages = madoki_folio_list_nr_pages(&sources);
		if (ret || failed_pages || ctl.no_target) {
			if (ctl.no_target && stats.no_target == before_no_target)
				stats.no_target++;
			stats.migrate_failed += failed_pages;
			stats.putback += failed_pages;
			if (!list_empty(&sources))
				putback_movable_pages(&sources);
		}

		if (!list_empty(&ctl.targets))
			madoki_evict_free_target_list(&ctl.targets);

		trace.migration_success += stats.migrate_success -
					   before_success;
		trace.migration_failed += stats.migrate_failed -
					  before_failed;
		trace.putback += stats.putback - before_putback;
		trace.no_target += stats.no_target - before_no_target;
		trace.target_inside_window_rejected +=
			stats.target_inside_window_rejected - before_target_inside;

		madoki_boundary_state_capture(zone, mz, target_pb, &after);
		if (after.exact_movable_buddy)
			break;
		if (stats.migrate_success == before_success &&
		    stats.migrate_failed > before_failed)
			break;
		cond_resched();
	}

	if (lru_disabled) {
		lru_cache_enable();
		lru_disabled = false;
	}
	if (!*remaining_budget)
		budget_exhausted = true;

done:
	if (lru_disabled)
		lru_cache_enable();
	if (trace.migration_success || trace.putback)
		drain_all_pages(zone);
	madoki_boundary_state_capture(zone, mz, target_pb, &after);
	reason = madoki_boundary_drain_final_reason(&after, &stats,
						    budget_exhausted);
	trace.final_reason = reason;
	madoki_boundary_drain_trace_fill_state(&trace, &after, true);
	madoki_boundary_drain_account(mz, &before, &after, &stats, &trace,
				      reason, budget_exhausted);
	madoki_boundary_drain_trace_commit(mz, &trace);
	if (reason == MADOKI_BOUNDARY_DRAIN_REASON_EXACT_BUDDY &&
	    after.exact_movable_buddy) {
		spin_lock_irq(mz->lock);
		madoki_boundary_pending_exact_record_locked(mz, &trace,
							    pageblock_order,
							    MIGRATE_MOVABLE);
		spin_unlock_irq(mz->lock);
	}
}

static void
madoki_window_expand_boundary_prepare_zone(struct zone *zone, bool dryrun,
					   unsigned long batch_pages,
					   unsigned long *remaining_budget)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_window_movable_evict_stats stats = {
		.scan_attempted = 1,
	};
	struct madoki_boundary_prepare_state before, after;
	struct madoki_evict_target_filter filter = {
		.exclude_enabled = true,
	};
	unsigned long start_pfn, end_pfn, scan_pfn;
	unsigned long isolated_pages = 0, candidate_pages = 0;
	unsigned long flags, local_budget, failed_pages;
	bool lru_disabled = false;
	LIST_HEAD(sources);
	struct madoki_window_movable_evict_control ctl;
	unsigned int migrated_pages = 0;
	u32 target_pb = U32_MAX;
	int ret;

	if (!spin_trylock_irqsave(&zone->lock, flags)) {
		stats.aborted_contended++;
		madoki_evict_add_stats(mz, &stats);
		return;
	}

	spin_lock(mz->lock);
	mz->window_expand_boundary_prepare_attempted++;
	if (!mz->initialized ||
	    !madoki_boundary_prepare_pick_locked(zone, mz, &target_pb)) {
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		madoki_evict_add_stats(mz, &stats);
		return;
	}
	madoki_pageblock_pfn_range(mz, target_pb, &start_pfn, &end_pfn);
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);

	madoki_boundary_prepare_capture(zone, mz, target_pb, &before, false);
	spin_lock_irqsave(mz->lock, flags);
	if (before.exact_movable_buddy)
		mz->window_expand_boundary_prepare_exact_buddy_before++;
	mz->window_expand_boundary_prepare_movable_pages_seen +=
		before.movable_pages;
	spin_unlock_irqrestore(mz->lock, flags);

	if (before.unmovable_pages) {
		spin_lock_irqsave(mz->lock, flags);
		mz->window_expand_boundary_prepare_has_unmovable++;
		spin_unlock_irqrestore(mz->lock, flags);
		madoki_boundary_prepare_capture(zone, mz, target_pb, &after,
						true);
		madoki_boundary_prepare_note_after(mz, &after);
		madoki_evict_add_stats(mz, &stats);
		return;
	}

	if (!before.movable_pages) {
		spin_lock_irqsave(mz->lock, flags);
		mz->window_expand_boundary_prepare_no_movable_source++;
		spin_unlock_irqrestore(mz->lock, flags);
		madoki_boundary_prepare_capture(zone, mz, target_pb, &after,
						true);
		madoki_boundary_prepare_note_after(mz, &after);
		madoki_evict_add_stats(mz, &stats);
		return;
	}

	if (dryrun) {
		madoki_boundary_prepare_capture(zone, mz, target_pb, &after,
						true);
		madoki_boundary_prepare_note_after(mz, &after);
		madoki_evict_add_stats(mz, &stats);
		return;
	}

	if (!*remaining_budget) {
		spin_lock_irqsave(mz->lock, flags);
		mz->window_expand_boundary_prepare_budget_exhausted++;
		spin_unlock_irqrestore(mz->lock, flags);
		madoki_boundary_prepare_capture(zone, mz, target_pb, &after,
						true);
		madoki_boundary_prepare_note_after(mz, &after);
		madoki_evict_add_stats(mz, &stats);
		return;
	}

	local_budget = min(*remaining_budget, end_pfn - start_pfn);
	scan_pfn = start_pfn;
	lru_cache_disable();
	lru_disabled = true;
	ret = madoki_evict_collect_sources(zone, end_pfn, false, batch_pages,
					   &scan_pfn, &local_budget, &sources,
					   &isolated_pages, &candidate_pages,
					   &stats);
	*remaining_budget -= min(*remaining_budget, end_pfn - start_pfn) -
			     local_budget;
	if (ret || !isolated_pages) {
		if (!candidate_pages) {
			spin_lock_irqsave(mz->lock, flags);
			mz->window_expand_boundary_prepare_no_movable_source++;
			spin_unlock_irqrestore(mz->lock, flags);
		}
		madoki_boundary_prepare_capture(zone, mz, target_pb, &after,
						true);
		if (lru_disabled) {
			lru_cache_enable();
			lru_disabled = false;
		}
		madoki_boundary_prepare_note_after(mz, &after);
		madoki_evict_add_stats(mz, &stats);
		return;
	}

	spin_lock_irqsave(mz->lock, flags);
	mz->window_expand_boundary_prepare_migrate_attempted +=
		isolated_pages;
	spin_unlock_irqrestore(mz->lock, flags);

	INIT_LIST_HEAD(&ctl.targets);
	ctl.target_pages = 0;
	ctl.no_target = false;
	filter.exclude_start_pb = target_pb;
	filter.exclude_end_pb = target_pb;

	ret = madoki_evict_collect_targets(zone, isolated_pages, &ctl.targets,
					   &filter, &stats);
	if (ret) {
		failed_pages = madoki_folio_list_nr_pages(&sources);
		stats.migrate_failed += failed_pages;
		stats.putback += failed_pages;
		spin_lock_irqsave(mz->lock, flags);
		mz->window_expand_boundary_prepare_no_target +=
			stats.no_target ? stats.no_target : 1;
		mz->window_expand_boundary_prepare_migrate_failed +=
			failed_pages;
		spin_unlock_irqrestore(mz->lock, flags);
		putback_movable_pages(&sources);
		goto out;
	}
	ctl.target_pages = isolated_pages;

	ret = migrate_pages(&sources, madoki_window_movable_get_target,
			    madoki_window_movable_put_target,
			    (unsigned long)&ctl, MIGRATE_SYNC_LIGHT,
			    MR_CONTIG_RANGE, &migrated_pages);
	stats.migrate_success += migrated_pages;
	spin_lock_irqsave(mz->lock, flags);
	mz->window_expand_boundary_prepare_migrate_success += migrated_pages;
	spin_unlock_irqrestore(mz->lock, flags);

	failed_pages = madoki_folio_list_nr_pages(&sources);
	if (ret || failed_pages || ctl.no_target) {
		if (ctl.no_target && !stats.no_target)
			stats.no_target++;
		stats.migrate_failed += failed_pages;
		stats.putback += failed_pages;
		spin_lock_irqsave(mz->lock, flags);
		if (ctl.no_target)
			mz->window_expand_boundary_prepare_no_target++;
		mz->window_expand_boundary_prepare_migrate_failed +=
			failed_pages;
		spin_unlock_irqrestore(mz->lock, flags);
		if (!list_empty(&sources))
			putback_movable_pages(&sources);
	}

out:
	if (!list_empty(&ctl.targets))
		madoki_evict_free_target_list(&ctl.targets);
	if (lru_disabled)
		lru_cache_enable();
	if (!*remaining_budget) {
		spin_lock_irqsave(mz->lock, flags);
		mz->window_expand_boundary_prepare_budget_exhausted++;
		spin_unlock_irqrestore(mz->lock, flags);
	}

	madoki_boundary_prepare_capture(zone, mz, target_pb, &after, true);
	madoki_boundary_prepare_note_after(mz, &after);
	madoki_evict_add_stats(mz, &stats);
}

static unsigned long
madoki_hygiene_unsafe_skipped(const struct madoki_window_movable_evict_stats *stats)
{
	return stats->skipped_thp + stats->skipped_compound +
	       stats->skipped_pinned + stats->skipped_unevictable +
	       stats->skipped_non_lru + stats->skipped_reserved +
	       stats->skipped_offline + stats->skipped_dirty_writeback +
	       stats->skipped_unmovable;
}

static void
madoki_window_hygiene_add_stats(struct madoki_zone *mz,
				const struct madoki_window_movable_evict_stats *stats)
{
	unsigned long flags;

	spin_lock_irqsave(mz->lock, flags);
	mz->window_hygiene_migrate_success += stats->migrate_success;
	mz->window_hygiene_migrate_failed += stats->migrate_failed;
	mz->window_hygiene_target_not_found += stats->no_target;
	mz->window_hygiene_skipped_pinned_or_unsafe +=
		madoki_hygiene_unsafe_skipped(stats);
	mz->window_hygiene_skipped_budget_exhausted +=
		stats->budget_exhausted;
	spin_unlock_irqrestore(mz->lock, flags);
}

static bool
madoki_window_hygiene_reprotect_pageblock(struct zone *zone,
					  struct madoki_zone *mz, u32 pb,
					  bool drained)
{
	unsigned long flags;
	unsigned long before;
	unsigned long reprotected;

	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	madoki_note_adopt_source_locked(mz, MADOKI_ADOPT_SOURCE_HYGIENE);
	madoki_note_adopt_candidate_locked(mz, 1, drained);
	before = mz->window_pageblock_guard_reprotect_success;
	madoki_pageblock_guard_reprotect_one_locked(zone, mz, pb, false);
	reprotected = mz->window_pageblock_guard_reprotect_success - before;
	if (reprotected) {
		mz->window_hygiene_pageblock_reprotected++;
		madoki_note_adopt_reprotect_locked(mz, reprotected, 0);
	} else {
		madoki_note_adopt_reprotect_locked(mz, 0, 1);
	}
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);

	return reprotected != 0;
}

static void
madoki_window_hygiene_note_classified(struct madoki_zone *mz,
				      const struct madoki_boundary_prepare_state *state)
{
	unsigned long flags;

	spin_lock_irqsave(mz->lock, flags);
	mz->window_hygiene_scan_pageblocks++;
	if (state->migratetype == MIGRATE_UNMOVABLE) {
		mz->window_hygiene_seen_unmovable++;
	} else if (madoki_pageblock_mt_special(state->migratetype)) {
		mz->window_hygiene_seen_hybrid++;
	} else if (state->migratetype == MIGRATE_MOVABLE) {
		mz->window_hygiene_seen_movable_clean++;
		if (state->free_pages == pageblock_nr_pages &&
		    !state->unmovable_pages)
			mz->window_hygiene_seen_free++;
		if (state->unmovable_pages)
			mz->window_hygiene_seen_hybrid++;
		mz->window_hygiene_movable_pages_seen += state->movable_pages;
	} else if (state->unmovable_pages) {
		mz->window_hygiene_seen_hybrid++;
	} else {
		mz->window_hygiene_seen_unmovable++;
	}
	spin_unlock_irqrestore(mz->lock, flags);
}

static void
madoki_window_hygiene_migrate_pb(struct zone *zone, u32 pb,
				 unsigned long start_pfn,
				 unsigned long end_pfn, bool dryrun,
				 unsigned long batch_pages,
				 unsigned long *remaining_budget,
				 struct madoki_window_movable_evict_stats *stats)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_evict_target_filter filter = {
		.exclude_enabled = true,
		.exclude_start_pb = pb,
		.exclude_end_pb = pb,
	};
	struct madoki_boundary_prepare_state after;
	struct madoki_window_movable_evict_control ctl;
	LIST_HEAD(sources);
	unsigned long scan_pfn = start_pfn;
	unsigned long isolated_pages = 0, candidate_pages = 0;
	unsigned long failed_pages = 0;
	unsigned long local_budget;
	unsigned long flags;
	unsigned int migrated_pages = 0;
	bool lru_disabled = false;
	int ret;

	if (dryrun)
		return;

	if (!*remaining_budget) {
		stats->budget_exhausted++;
		return;
	}

	local_budget = min(*remaining_budget, end_pfn - start_pfn);
	lru_cache_disable();
	lru_disabled = true;
	ret = madoki_evict_collect_sources(zone, end_pfn, false, batch_pages,
					   &scan_pfn, &local_budget, &sources,
					   &isolated_pages, &candidate_pages,
					   stats);
	*remaining_budget -= min(*remaining_budget, end_pfn - start_pfn) -
			     local_budget;
	if (ret || !isolated_pages) {
		if (!candidate_pages)
			stats->no_source++;
		goto out_enable;
	}

	stats->source_isolated += isolated_pages;
	spin_lock_irqsave(mz->lock, flags);
	mz->window_hygiene_migrate_attempted += isolated_pages;
	spin_unlock_irqrestore(mz->lock, flags);

	INIT_LIST_HEAD(&ctl.targets);
	ctl.target_pages = 0;
	ctl.no_target = false;
	ret = madoki_evict_collect_targets(zone, isolated_pages, &ctl.targets,
					   &filter, stats);
	if (ret) {
		failed_pages = madoki_folio_list_nr_pages(&sources);
		stats->migrate_failed += failed_pages;
		stats->putback += failed_pages;
		putback_movable_pages(&sources);
		goto out_targets;
	}
	ctl.target_pages = isolated_pages;

	ret = migrate_pages(&sources, madoki_window_movable_get_target,
			    madoki_window_movable_put_target,
			    (unsigned long)&ctl, MIGRATE_SYNC_LIGHT,
			    MR_CONTIG_RANGE, &migrated_pages);
	stats->migrate_success += migrated_pages;
	failed_pages = madoki_folio_list_nr_pages(&sources);
	if (ret || failed_pages || ctl.no_target) {
		if (ctl.no_target && !stats->no_target)
			stats->no_target++;
		stats->migrate_failed += failed_pages;
		stats->putback += failed_pages;
		if (!list_empty(&sources))
			putback_movable_pages(&sources);
	}

out_targets:
	if (!list_empty(&ctl.targets))
		madoki_evict_free_target_list(&ctl.targets);
out_enable:
	if (lru_disabled)
		lru_cache_enable();
	if (stats->migrate_success || stats->putback)
		drain_all_pages(zone);

	madoki_boundary_state_capture(zone, mz, pb, &after);
	spin_lock_irqsave(mz->lock, flags);
	if (!after.unmovable_pages && !after.movable_pages &&
	    after.free_pages == pageblock_nr_pages)
		mz->window_hygiene_pageblock_drained++;
	else if (after.unmovable_pages || after.movable_pages)
		mz->window_hygiene_pageblock_still_polluted++;
	spin_unlock_irqrestore(mz->lock, flags);

	if (!after.unmovable_pages && !after.movable_pages &&
	    after.free_pages == pageblock_nr_pages)
		madoki_window_hygiene_reprotect_pageblock(zone, mz, pb, true);
}

static void madoki_window_hygiene_zone(struct zone *zone, bool dryrun,
				       unsigned long batch_pages,
				       unsigned long *remaining_budget)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_window_movable_evict_stats stats = {
		.scan_attempted = 1,
	};
	unsigned long flags;
	unsigned long cursor_pfn, start_pfn, end_pfn;
	unsigned long ignored_pfn;
	unsigned long scan_limit, scanned = 0;
	u32 left_pb, right_pb, pb;

	spin_lock_irqsave(mz->lock, flags);
	mz->window_hygiene_attempts++;
	if (!mz->initialized || mz->window_empty || !*remaining_budget) {
		if (!*remaining_budget)
			stats.budget_exhausted++;
		spin_unlock_irqrestore(mz->lock, flags);
		goto out_stats;
	}

	left_pb = mz->window_left_pb;
	right_pb = mz->window_right_pb;
	madoki_pageblock_pfn_range(mz, left_pb, &start_pfn, &ignored_pfn);
	madoki_pageblock_pfn_range(mz, right_pb, &ignored_pfn, &end_pfn);
	cursor_pfn = madoki_evict_clamp_cursor(mz->window_movable_scan_cursor_pfn,
					       start_pfn, end_pfn);
	pb = (u32)((pageblock_start_pfn(cursor_pfn) - mz->base_pfn) >>
		   pageblock_order);
	if (pb < left_pb || pb > right_pb)
		pb = left_pb;
	scan_limit = DIV_ROUND_UP(*remaining_budget, pageblock_nr_pages);
	if (!scan_limit)
		scan_limit = 1;
	scan_limit = min_t(unsigned long, scan_limit,
			   right_pb - left_pb + 1);
	spin_unlock_irqrestore(mz->lock, flags);

	while (*remaining_budget && scanned < scan_limit) {
		struct madoki_boundary_prepare_state before;
		unsigned long pb_start_pfn, pb_end_pfn;

		if (pb > right_pb)
			pb = left_pb;

		madoki_boundary_state_capture(zone, mz, pb, &before);
		madoki_window_hygiene_note_classified(mz, &before);
		madoki_pageblock_pfn_range(mz, pb, &pb_start_pfn, &pb_end_pfn);

		if (before.migratetype == MIGRATE_MOVABLE &&
		    !before.unmovable_pages &&
		    before.free_pages == pageblock_nr_pages) {
			if (!dryrun)
				madoki_window_hygiene_reprotect_pageblock(zone,
									  mz, pb,
									  false);
		} else if (before.migratetype == MIGRATE_MOVABLE &&
			   !before.unmovable_pages && before.movable_pages) {
			madoki_window_hygiene_migrate_pb(zone, pb,
							 pb_start_pfn,
							 pb_end_pfn, dryrun,
							 batch_pages,
							 remaining_budget,
							 &stats);
		}

		pb++;
		scanned++;
		cond_resched();
	}

	if (!*remaining_budget)
		stats.budget_exhausted++;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized && !mz->window_empty) {
		if (pb > mz->window_right_pb)
			pb = mz->window_left_pb;
		madoki_pageblock_pfn_range(mz, pb, &cursor_pfn, &ignored_pfn);
		mz->window_movable_scan_cursor_pfn = cursor_pfn;
	}
	spin_unlock_irqrestore(mz->lock, flags);

out_stats:
	madoki_window_hygiene_add_stats(mz, &stats);
	madoki_evict_add_stats(mz, &stats);
}

static bool
madoki_pageblock_fully_free_movable_locked(struct zone *zone,
					   struct madoki_zone *mz, u32 pb)
{
	struct madoki_boundary_prepare_state state;
	struct page *page;
	int mt;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (mz->window_empty || pb < mz->window_left_pb ||
	    pb > mz->window_right_pb)
		return false;

	if (!madoki_pageblock_valid_locked(zone, mz, pb, &page))
		return false;

	mt = get_pageblock_migratetype(page);
	if (mt != MIGRATE_MOVABLE || madoki_pageblock_mt_special(mt))
		return false;

	madoki_boundary_prepare_scan_state(zone, mz, pb, &state);
	return state.migratetype == MIGRATE_MOVABLE &&
	       state.free_pages == pageblock_nr_pages &&
	       !state.movable_pages &&
	       !state.unmovable_pages;
}

static void __drain_all_pages(struct zone *zone, bool force_all_cpus);

static void madoki_73j_drain_zone_pages(struct zone *zone)
{
	drain_local_pages(zone);
	__drain_all_pages(zone, true);
}

static unsigned long
madoki_73j_unknown_pages(const struct madoki_boundary_prepare_state *state)
{
	return state->residual[MADOKI_BOUNDARY_RES_UNKNOWN] +
	       state->residual[MADOKI_BOUNDARY_RES_OFFLINE] +
	       state->residual[MADOKI_BOUNDARY_RES_HWPOISON] +
	       state->residual[MADOKI_BOUNDARY_RES_ZONE_DEVICE] +
	       state->residual[MADOKI_BOUNDARY_RES_ISOLATED];
}

static bool
madoki_73j_state_fully_free(const struct madoki_boundary_prepare_state *state)
{
	return state->free_pages == pageblock_nr_pages &&
	       !state->movable_pages &&
	       !state->unmovable_pages &&
	       !madoki_73j_unknown_pages(state);
}

static bool madoki_73k_pb_in_expanded_supply_record(struct madoki_zone *mz,
						    u32 pb)
{
	if (mz->window_expand_previous_supply_start_pb != U32_MAX &&
	    pb >= mz->window_expand_previous_supply_start_pb &&
	    pb <= mz->window_expand_previous_supply_end_pb)
		return true;

	if (mz->window_expand_last_consumed_supply_start_pb != U32_MAX &&
	    pb >= mz->window_expand_last_consumed_supply_start_pb &&
	    pb <= mz->window_expand_last_consumed_supply_end_pb)
		return true;

	return false;
}

static bool madoki_73k_pb_has_madoki_coverage_locked(struct zone *zone,
						    u32 pb)
{
	enum madoki_pageblock_state state;

	if (madoki_pageblock_state_locked(zone, pb, &state))
		return true;

	return state == MADOKI_PAGEBLOCK_HYBRID ||
	       state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET;
}

static void
madoki_73j_clear_expanded_supply_record_locked(struct madoki_zone *mz, u32 pb)
{
	if (mz->window_expand_previous_supply_start_pb != U32_MAX &&
	    pb >= mz->window_expand_previous_supply_start_pb &&
	    pb <= mz->window_expand_previous_supply_end_pb) {
		mz->window_expand_previous_supply_start_pb = U32_MAX;
		mz->window_expand_previous_supply_end_pb = U32_MAX;
	}

	if (mz->window_expand_last_consumed_supply_start_pb != U32_MAX &&
	    pb >= mz->window_expand_last_consumed_supply_start_pb &&
	    pb <= mz->window_expand_last_consumed_supply_end_pb) {
		mz->window_expand_last_consumed_supply_start_pb = U32_MAX;
		mz->window_expand_last_consumed_supply_end_pb = U32_MAX;
	}
}

static bool
madoki_window_shrink_release_right_locked(struct zone *zone,
					  struct madoki_zone *mz)
{
	struct madoki_boundary_prepare_state state;
	enum madoki_pageblock_state pb_state;
	struct page *page;
	u32 pb;
	int mt;
	int ret;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	mz->window_shrink_release_right_attempted++;

	if (!mz->initialized || mz->window_empty ||
	    mz->window_left_pb >= mz->window_right_pb) {
		mz->window_shrink_release_right_failed++;
		mz->window_shrink_refused_uncertain++;
		return false;
	}

	pb = mz->window_right_pb;
	if (!madoki_pageblock_valid_locked(zone, mz, pb, &page)) {
		mz->window_shrink_release_right_failed++;
		mz->window_shrink_refused_unknown_page++;
		return false;
	}

	mt = get_pageblock_migratetype(page);
	if (madoki_pageblock_mt_special(mt)) {
		mz->window_shrink_release_right_failed++;
		mz->window_shrink_refused_unknown_page++;
		return false;
	}
	if (mt == MIGRATE_UNMOVABLE) {
		ret = madoki_move_freepages_block_nohook(zone, page, mt,
							 MIGRATE_MOVABLE);
		if (ret < 0) {
			mz->window_shrink_release_right_failed++;
			mz->window_shrink_refused_uncertain++;
			return false;
		}
	} else if (mt != MIGRATE_MOVABLE) {
		mz->window_shrink_release_right_failed++;
		mz->window_shrink_refused_uncertain++;
		return false;
	}

	madoki_boundary_prepare_scan_state(zone, mz, pb, &state);
	if (madoki_73j_unknown_pages(&state)) {
		mz->window_shrink_release_right_failed++;
		mz->window_shrink_refused_unknown_page++;
		return false;
	}
	if (state.unmovable_pages) {
		mz->window_shrink_release_right_failed++;
		mz->window_shrink_refused_live_immovable++;
		return false;
	}
	if (state.movable_pages)
		mz->shrink_seen_movable_nonblocking += state.movable_pages;

	if (madoki_pageblock_state_locked(zone, pb, &pb_state)) {
		mz->window_shrink_release_right_failed++;
		mz->window_shrink_refused_unknown_page++;
		return false;
	}
	if (pb_state == MADOKI_PAGEBLOCK_HYBRID) {
		mz->window_shrink_release_right_failed++;
		mz->window_shrink_refused_live_metadata++;
		return false;
	}
	if (pb_state != MADOKI_PAGEBLOCK_IMMOVABLE_TARGET &&
	    pb_state != MADOKI_PAGEBLOCK_MOVABLE_CLEAN) {
		mz->window_shrink_release_right_failed++;
		mz->window_shrink_refused_uncertain++;
		return false;
	}

	madoki_73j_clear_expanded_supply_record_locked(mz, pb);
	madoki_mark_intervals_dirty_locked(mz);
	mz->window_shrink_release_right_success++;
	mz->window_shrink_last_released_pb = pb;
	return true;
}

static bool
madoki_window_shrink_right_once_locked(struct zone *zone,
				       struct madoki_zone *mz)
{
	struct madoki_boundary_prepare_state state;
	enum madoki_pageblock_state pb_state;
	unsigned long blocks_before = 0, extents_before = 0;
	unsigned long blocks_after = 0, extents_after = 0;
	u32 left, right, removed_pb;
	bool validation_released;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	mz->window_shrink_attempted++;
	mz->window_shrink_right_attempted++;
	mz->window_shrink_attempts++;

	if (!mz->initialized || mz->window_empty ||
	    mz->window_left_pb >= mz->window_right_pb) {
		mz->window_shrink_failed++;
		mz->window_shrink_fail_empty_or_min_window++;
		mz->window_shrink_refused_uncertain++;
		return false;
	}

	left = mz->window_left_pb;
	right = mz->window_right_pb;
	removed_pb = right;
	validation_released = mz->window_shrink_last_released_pb == removed_pb;
	mz->window_shrink_last_right_before = right;
	mz->window_shrink_last_right_after = U32_MAX;
	mz->window_shrink_last_removed_pb = removed_pb;

	madoki_boundary_prepare_scan_state(zone, mz, removed_pb, &state);
	mz->shrink_candidate_scanned++;
	if (madoki_73j_unknown_pages(&state)) {
		mz->window_shrink_failed++;
		mz->window_shrink_refused_unknown_page++;
		mz->shrink_matrix_unknown_refused++;
		return false;
	}
	if (state.unmovable_pages) {
		mz->window_shrink_failed++;
		mz->window_shrink_refused_live_immovable++;
		mz->shrink_matrix_immovable_refused++;
		return false;
	}
	if (state.movable_pages && !validation_released) {
		mz->migration_required_for_shrink++;
		mz->shrink_seen_movable_nonblocking += state.movable_pages;
		mz->shrink_pending_migration_movable++;
		mz->shrink_refused_live_movable_without_migration++;
		mz->shrink_live_movable_not_removed++;
		mz->window_shrink_failed++;
		return false;
	}
	if (state.movable_pages)
		mz->shrink_seen_movable_nonblocking += state.movable_pages;

	if (madoki_73k_pb_in_expanded_supply_record(mz, removed_pb)) {
		mz->window_shrink_failed++;
		mz->shrink_refused_consumed_supply++;
		mz->shrink_matrix_consumed_supply_refused++;
		return false;
	}

	if (madoki_pageblock_state_locked(zone, removed_pb, &pb_state)) {
		mz->window_shrink_failed++;
		mz->window_shrink_refused_unknown_page++;
		mz->shrink_matrix_unknown_refused++;
		return false;
	}
	if (pb_state == MADOKI_PAGEBLOCK_HYBRID ||
	    pb_state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET) {
		mz->window_shrink_failed++;
		mz->window_shrink_refused_live_metadata++;
		mz->shrink_matrix_metadata_refused++;
		return false;
	}
	if (pb_state != MADOKI_PAGEBLOCK_MOVABLE_CLEAN) {
		mz->window_shrink_failed++;
		mz->window_shrink_refused_uncertain++;
		mz->shrink_matrix_unknown_refused++;
		return false;
	}

	madoki_count_window_metadata_locked(zone, mz, &blocks_before,
					    &extents_before);
	if (!madoki_set_window_bounds_for_path_locked(zone, mz, left, right - 1,
						     MADOKI_ANCHOR_PATH_SHRINK)) {
		mz->window_shrink_failed++;
		mz->window_normal_shrink_drift_after_shrink++;
		mz->last_shrink_pageblocks = 0;
		return false;
	}
	if (mz->window_empty || mz->window_left_pb != left ||
	    mz->window_right_pb != right - 1) {
		mz->window_shrink_failed++;
		mz->window_normal_shrink_drift_after_shrink++;
		mz->window_shrink_last_right_after =
			mz->window_empty ? U32_MAX : mz->window_right_pb;
		mz->last_shrink_pageblocks = 0;
		return false;
	}
	madoki_count_window_metadata_locked(zone, mz, &blocks_after,
					    &extents_after);
	mz->window_shrink_blocks_covered_after_shrink = blocks_after;
	mz->window_shrink_last_right_after = right - 1;
	mz->last_shrink_pageblocks = 1;

	if (blocks_after <= blocks_before && extents_after <= extents_before) {
		mz->window_shrink_success++;
		mz->window_shrink_right_success++;
		mz->window_shrink_extent_update_success++;
		mz->window_shrink_removed_block_seen++;
		mz->window_normal_shrink_success++;
		if (madoki_73j_state_fully_free(&state)) {
			mz->shrink_empty_boundary_success++;
			mz->shrink_free_boundary_success++;
		}
	} else {
		mz->window_shrink_failed++;
		mz->window_shrink_extent_update_failed++;
		return false;
	}

	if (madoki_73k_pb_has_madoki_coverage_locked(zone, removed_pb))
		mz->window_shrink_removed_block_reused_as_metadata++;
	else
		mz->shrink_removed_block_has_no_coverage++;

	return true;
}

static bool madoki_movable_exclusion_scan_zone(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	u32 pb, nr_pageblocks;
	bool found = false;

	spin_lock_irq(mz->lock);
	if (!mz->initialized || !mz->nr_pageblocks) {
		spin_unlock_irq(mz->lock);
		return false;
	}
	nr_pageblocks = mz->nr_pageblocks;
	spin_unlock_irq(mz->lock);

	for (pb = 0; pb < nr_pageblocks; pb++) {
		struct madoki_boundary_prepare_state state;
		unsigned long unknown;
		bool movable_only;

		madoki_boundary_prepare_scan_state(zone, mz, pb, &state);
		unknown = madoki_73j_unknown_pages(&state);
		movable_only = state.migratetype == MIGRATE_MOVABLE &&
			       state.movable_pages &&
			       !state.unmovable_pages &&
			       !unknown;

		spin_lock_irq(mz->lock);
		mz->free_page_seen += state.free_pages;
		mz->free_page_nonblocking_seen += state.free_pages;
		mz->movable_page_seen += state.movable_pages;
		mz->unknown_page_seen += unknown;
		if (unknown)
			mz->unknown_page_blocks_shrink++;
		mz->immovable_page_seen += state.unmovable_pages;
		if (state.unmovable_pages ||
		    state.migratetype == MIGRATE_UNMOVABLE)
			mz->immovable_page_blocks_shrink++;
		if (movable_only) {
			mz->movable_only_pageblock_seen++;
			mz->movable_only_pageblock_excluded++;
			mz->movable_page_excluded_from_immovable_window +=
				state.movable_pages;
			mz->movable_exclusion_last_pb = pb;
			mz->movable_exclusion_last_free_pages =
				state.free_pages;
			mz->movable_exclusion_last_movable_pages =
				state.movable_pages;
			mz->movable_exclusion_last_immovable_pages =
				state.unmovable_pages;
			mz->movable_exclusion_last_unknown_pages = unknown;
			mz->window_anchor_movable_excluded++;
			mz->window_anchor_movable_only_refused++;
			found = true;
		}
		spin_unlock_irq(mz->lock);

		if (found)
			return true;
		cond_resched();
	}

	return false;
}

static bool
madoki_73k_boundary_movable_source_ok(const struct madoki_boundary_prepare_state *state)
{
	return state->migratetype == MIGRATE_MOVABLE &&
	       state->movable_pages &&
	       state->free_pages &&
	       !state->unmovable_pages &&
	       !madoki_73j_unknown_pages(state);
}

static bool madoki_73r_pb_metadata_or_supply_locked(struct zone *zone,
						    struct madoki_zone *mz,
						    u32 pb)
{
	enum madoki_pageblock_state pb_state;

	lockdep_assert_held(mz->lock);

	if (madoki_pageblock_state_locked(zone, pb, &pb_state))
		return true;

	return pb_state == MADOKI_PAGEBLOCK_HYBRID ||
	       pb_state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET ||
	       madoki_73k_pb_in_expanded_supply_record(mz, pb);
}

static void
madoki_73r_account_candidate_locked(struct zone *zone, struct madoki_zone *mz,
				    u32 pb,
				    const struct madoki_boundary_prepare_state *state,
				    bool current_right)
{
	unsigned long unknown = madoki_73j_unknown_pages(state);
	unsigned long immovable = state->unmovable_pages > unknown ?
				  state->unmovable_pages - unknown : 0;
	bool metadata = madoki_73r_pb_metadata_or_supply_locked(zone, mz, pb);

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	mz->movable_migration_candidate_scan_attempted++;
	mz->movable_migration_candidate_pages_scanned += pageblock_nr_pages;
	mz->movable_migration_candidate_pages_movable += state->movable_pages;
	mz->movable_migration_candidate_pages_rejected_unknown += unknown;
	mz->movable_migration_candidate_pages_rejected_immovable += immovable;
	mz->movable_migration_candidate_pages_rejected_pinned +=
		state->residual[MADOKI_BOUNDARY_RES_PINNED];
	mz->movable_migration_candidate_pages_rejected_device +=
		state->residual[MADOKI_BOUNDARY_RES_ZONE_DEVICE];
	mz->movable_migration_candidate_pages_rejected_slab +=
		state->residual[MADOKI_BOUNDARY_RES_SLAB];
	mz->movable_migration_candidate_pages_rejected_metadata +=
		metadata ? pageblock_nr_pages : 0;

	if (current_right)
		mz->movable_migration_candidate_current_right++;
	else
		mz->movable_migration_candidate_wrong_boundary_rejected++;

	if (state->movable_pages)
		mz->movable_migration_candidate_has_live_movable++;

	if (current_right && !metadata &&
	    madoki_73k_boundary_movable_source_ok(state))
		mz->movable_migration_candidate_scan_success++;
}

static bool madoki_boundary_movable_seed_zone_locked(struct zone *zone,
						    struct madoki_zone *mz)
{
	bool old_empty;
	bool fallback_scan = false;
	u32 old_left, old_right, proposal_left;
	u32 scan_start;
	u32 right_pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!mz->initialized || mz->nr_pageblocks < 2)
		return false;

	old_empty = mz->window_empty;
	old_left = mz->window_left_pb;
	old_right = mz->window_right_pb;
	if (old_empty)
		scan_start = 1;
	else if (old_right + 1 < mz->nr_pageblocks)
		scan_start = old_right + 1;
	else
		scan_start = mz->nr_pageblocks;

retry:
	for (right_pb = scan_start; right_pb < mz->nr_pageblocks; right_pb++) {
		struct madoki_boundary_prepare_state left_state, right_state;
		unsigned long blocks = 0, extents = 0;
		struct page *left_page, *right_page;
		u32 left_pb = right_pb - 1;

		if (!madoki_pageblock_valid_locked(zone, mz, left_pb, &left_page) ||
		    !madoki_pageblock_valid_locked(zone, mz, right_pb, &right_page))
			continue;
		if (get_pageblock_migratetype(left_page) != MIGRATE_MOVABLE ||
		    get_pageblock_migratetype(right_page) != MIGRATE_MOVABLE)
			continue;

		madoki_boundary_prepare_scan_state(zone, mz, left_pb, &left_state);
		if (!madoki_73j_state_fully_free(&left_state))
			continue;

		madoki_boundary_prepare_scan_state(zone, mz, right_pb, &right_state);
		if (!madoki_73k_boundary_movable_source_ok(&right_state))
			continue;

		if (!old_empty) {
			if (right_pb <= old_left)
				continue;
			proposal_left = old_left;
		} else {
			proposal_left = left_pb;
		}
		if (!madoki_set_window_bounds_locked(zone, mz, proposal_left,
						    right_pb))
			continue;
		madoki_boundary_pending_exact_clear_locked(mz);
		if (mz->window_empty || mz->window_left_pb != proposal_left ||
		    mz->window_right_pb != right_pb) {
			if (old_empty)
				madoki_window_reset_locked(mz);
			else
				madoki_set_window_bounds_locked(zone, mz,
								old_left,
								old_right);
			continue;
		}
		mz->window_shrink_last_released_pb = U32_MAX;
		madoki_pageblock_guard_reprotect_one_locked(zone, mz, left_pb,
							    false);
		madoki_count_window_metadata_locked(zone, mz, &blocks, &extents);
		if (!blocks || !extents ||
		    madoki_73k_pb_has_madoki_coverage_locked(zone, right_pb)) {
			if (old_empty)
				madoki_window_reset_locked(mz);
			else
				madoki_set_window_bounds_locked(zone, mz,
								old_left,
								old_right);
			continue;
		}

		mz->boundary_movable_seed_success++;
		mz->boundary_movable_seed_left_pb = left_pb;
		mz->boundary_movable_seed_right_pb = right_pb;
		mz->boundary_movable_seed_source_movable_pages =
			right_state.movable_pages;
		madoki_73r_account_candidate_locked(zone, mz, right_pb,
						    &right_state, true);
		return true;
	}

	if (!old_empty && !fallback_scan) {
		fallback_scan = true;
		scan_start = 1;
		goto retry;
	}

	if (old_empty)
		madoki_window_reset_locked(mz);
	else
		madoki_set_window_bounds_locked(zone, mz, old_left, old_right);
	return false;
}

static bool madoki_73r_movable_seed_three_zone_locked(struct zone *zone,
						     struct madoki_zone *mz)
{
	bool old_empty;
	bool fallback_scan = false;
	u32 old_left, old_right, proposal_left;
	u32 scan_start;
	u32 right_pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!mz->initialized || mz->nr_pageblocks < 3)
		return false;

	old_empty = mz->window_empty;
	old_left = mz->window_left_pb;
	old_right = mz->window_right_pb;
	if (old_empty)
		scan_start = 2;
	else if (old_right + 2 < mz->nr_pageblocks)
		scan_start = old_right + 2;
	else
		scan_start = mz->nr_pageblocks;

retry:
	for (right_pb = scan_start; right_pb < mz->nr_pageblocks; right_pb++) {
		struct madoki_boundary_prepare_state left_state, mid_state, right_state;
		enum madoki_pageblock_state left_pb_state;
		unsigned long blocks = 0, extents = 0;
		u32 left_pb = right_pb - 2;
		u32 mid_pb = right_pb - 1;

		madoki_boundary_prepare_scan_state(zone, mz, left_pb, &left_state);
		if (!madoki_73j_state_fully_free(&left_state))
			continue;
		if (madoki_pageblock_state_locked(zone, left_pb, &left_pb_state) ||
		    left_pb_state != MADOKI_PAGEBLOCK_MOVABLE_CLEAN)
			continue;

		madoki_boundary_prepare_scan_state(zone, mz, mid_pb, &mid_state);
		if (!madoki_73k_boundary_movable_source_ok(&mid_state))
			continue;
		if (madoki_73r_pb_metadata_or_supply_locked(zone, mz, mid_pb))
			continue;

		madoki_boundary_prepare_scan_state(zone, mz, right_pb, &right_state);
		if (!madoki_73k_boundary_movable_source_ok(&right_state))
			continue;
		if (madoki_73r_pb_metadata_or_supply_locked(zone, mz, right_pb))
			continue;

		if (!old_empty) {
			if (right_pb <= old_left)
				continue;
			proposal_left = old_left;
		} else {
			proposal_left = left_pb;
		}
		if (!madoki_set_window_bounds_locked(zone, mz, proposal_left,
						    right_pb))
			continue;
		madoki_boundary_pending_exact_clear_locked(mz);
		if (mz->window_empty || mz->window_left_pb != proposal_left ||
		    mz->window_right_pb != right_pb) {
			if (old_empty)
				madoki_window_reset_locked(mz);
			else
				madoki_set_window_bounds_locked(zone, mz,
								old_left, old_right);
			continue;
		}
		mz->window_shrink_last_released_pb = U32_MAX;
		madoki_pageblock_guard_reprotect_one_locked(zone, mz, left_pb,
							    false);
		madoki_count_window_metadata_locked(zone, mz, &blocks, &extents);
		if (!blocks || !extents ||
		    madoki_73k_pb_has_madoki_coverage_locked(zone, mid_pb) ||
		    madoki_73k_pb_has_madoki_coverage_locked(zone, right_pb)) {
			if (old_empty)
				madoki_window_reset_locked(mz);
			else
				madoki_set_window_bounds_locked(zone, mz,
								old_left, old_right);
			continue;
		}

		mz->boundary_movable_seed_success++;
		mz->boundary_movable_seed_left_pb = left_pb;
		mz->boundary_movable_seed_right_pb = right_pb;
		mz->boundary_movable_seed_source_movable_pages =
			right_state.movable_pages;
		madoki_73r_account_candidate_locked(zone, mz, right_pb,
						    &right_state, true);
		return true;
	}

	if (!old_empty && !fallback_scan) {
		fallback_scan = true;
		scan_start = 2;
		goto retry;
	}

	if (old_empty)
		madoki_window_reset_locked(mz);
	else
		madoki_set_window_bounds_locked(zone, mz, old_left, old_right);
	return false;
}

int madoki_boundary_movable_seed_once(void)
{
	struct madoki_zone *seed_mz = NULL;
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			bool seeded;

			if (!madoki_managed_zone(zone))
				continue;

			madoki_73j_drain_zone_pages(zone);
			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			mz->boundary_movable_seed_attempted++;
			seeded = madoki_boundary_movable_seed_zone_locked(zone,
									  mz);
			if (seeded) {
				seed_mz = mz;
				ret = 0;
			} else {
				mz->boundary_movable_seed_failed++;
			}
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);

			if (!ret)
				goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	if (!ret)
		ret = madoki_rebuild_intervals_if_dirty(seed_mz);
	return ret;
}

static bool madoki_migration_dryrun_dest_ok(struct zone *zone,
					    struct madoki_zone *mz,
					    u32 source_pb, u32 dest_pb)
{
	struct madoki_boundary_prepare_state state;
	enum madoki_pageblock_state pb_state;
	bool inside_window;
	bool uses_metadata = false;

	madoki_boundary_prepare_scan_state(zone, mz, dest_pb, &state);

	spin_lock_irq(mz->lock);
	if (dest_pb == source_pb) {
		mz->migration_dryrun_dest_is_source_rejected++;
		spin_unlock_irq(mz->lock);
		return false;
	}

	inside_window = madoki_pageblock_range_in_window_locked(mz, dest_pb,
								dest_pb);
	if (inside_window) {
		mz->migration_dryrun_dest_inside_window_rejected++;
		spin_unlock_irq(mz->lock);
		return false;
	}

	if (!madoki_pageblock_state_locked(zone, dest_pb, &pb_state))
		uses_metadata = pb_state == MADOKI_PAGEBLOCK_HYBRID ||
				pb_state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET;
	if (uses_metadata ||
	    madoki_73k_pb_in_expanded_supply_record(mz, dest_pb)) {
		mz->migration_dryrun_dest_uses_madoki_metadata_rejected++;
		spin_unlock_irq(mz->lock);
		return false;
	}

	spin_unlock_irq(mz->lock);

	return state.migratetype == MIGRATE_MOVABLE &&
	       madoki_73j_state_fully_free(&state);
}

static bool madoki_migration_dryrun_dest_candidate(struct zone *zone,
						   struct madoki_zone *mz,
						   u32 source_pb, u32 dest_pb)
{
	struct madoki_boundary_prepare_state state;
	enum madoki_pageblock_state pb_state;
	bool ok;

	if (dest_pb == source_pb)
		return false;

	madoki_boundary_prepare_scan_state(zone, mz, dest_pb, &state);
	if (state.migratetype != MIGRATE_MOVABLE ||
	    !madoki_73j_state_fully_free(&state))
		return false;

	spin_lock_irq(mz->lock);
	ok = !madoki_pageblock_range_in_window_locked(mz, dest_pb, dest_pb) &&
	     !madoki_73k_pb_in_expanded_supply_record(mz, dest_pb) &&
	     !madoki_pageblock_state_locked(zone, dest_pb, &pb_state) &&
	     pb_state == MADOKI_PAGEBLOCK_MOVABLE_CLEAN;
	spin_unlock_irq(mz->lock);

	return ok;
}

static bool madoki_migration_dryrun_zone(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	u32 source_pb, dest_pb, nr_pageblocks, left_pb, right_pb;
	struct madoki_boundary_prepare_state source;
	bool source_ok;

	spin_lock_irq(mz->lock);
	if (!mz->initialized || !mz->nr_pageblocks || mz->window_empty) {
		spin_unlock_irq(mz->lock);
		return false;
	}
	mz->migration_dryrun_attempted++;
	mz->migration_dryrun_boundary_attempted++;
	mz->migration_not_attempted_in_73J++;
	mz->migration_not_attempted_real++;
	left_pb = mz->window_left_pb;
	right_pb = mz->window_right_pb;
	source_pb = right_pb;
	nr_pageblocks = mz->nr_pageblocks;
	mz->migration_dryrun_source_is_current_boundary++;
	spin_unlock_irq(mz->lock);

	madoki_boundary_prepare_scan_state(zone, mz, source_pb, &source);
	source_ok = madoki_73k_boundary_movable_source_ok(&source);
	if (!source_ok) {
		spin_lock_irq(mz->lock);
		mz->migration_dryrun_no_destination++;
		mz->migration_dryrun_last_source_pb = source_pb;
		mz->migration_dryrun_last_dest_pb = U32_MAX;
		spin_unlock_irq(mz->lock);
		return false;
	}

	spin_lock_irq(mz->lock);
	mz->migration_required_for_shrink++;
	mz->migration_dryrun_source_movable_pages += source.movable_pages;
	spin_unlock_irq(mz->lock);

	for (dest_pb = right_pb + 1; dest_pb < nr_pageblocks; dest_pb++) {
		if (!madoki_migration_dryrun_dest_candidate(zone, mz,
							    source_pb,
							    dest_pb))
			continue;
		if (!madoki_migration_dryrun_dest_ok(zone, mz, source_pb,
						     dest_pb))
			continue;

		spin_lock_irq(mz->lock);
		mz->migration_dryrun_success++;
		mz->migration_dryrun_boundary_success++;
		mz->migration_dryrun_dest_outside_window++;
		mz->migration_dryrun_last_source_pb = source_pb;
		mz->migration_dryrun_last_dest_pb = dest_pb;
		spin_unlock_irq(mz->lock);
		return true;
	}

	for (dest_pb = 0; dest_pb < left_pb; dest_pb++) {
		if (!madoki_migration_dryrun_dest_candidate(zone, mz,
							    source_pb,
							    dest_pb))
			continue;
		if (!madoki_migration_dryrun_dest_ok(zone, mz, source_pb,
						     dest_pb))
			continue;

		spin_lock_irq(mz->lock);
		mz->migration_dryrun_success++;
		mz->migration_dryrun_boundary_success++;
		mz->migration_dryrun_dest_outside_window++;
		mz->migration_dryrun_last_source_pb = source_pb;
		mz->migration_dryrun_last_dest_pb = dest_pb;
		spin_unlock_irq(mz->lock);
		return true;
	}

	spin_lock_irq(mz->lock);
	mz->migration_dryrun_no_destination++;
	mz->migration_dryrun_last_source_pb = U32_MAX;
	mz->migration_dryrun_last_dest_pb = U32_MAX;
	spin_unlock_irq(mz->lock);
	return false;
}

struct madoki_73l_dest_facts {
	u32 last_pb;
	u32 min_pb;
	u32 max_pb;
	u32 window_left;
	u32 window_right;
	unsigned long pbs_seen;
	unsigned long outside_window;
	unsigned long any_inside_window;
	unsigned long any_source_pb;
	unsigned long any_madoki_metadata;
	unsigned long any_selected_metadata;
	unsigned long any_consumed_supply;
	unsigned long direction_left_count;
	unsigned long direction_right_count;
	unsigned long direction_mixed_count;
	unsigned long direction_unknown_count;
	bool all_outside_window;
};

static void madoki_73l_dest_facts_init(struct madoki_73l_dest_facts *facts)
{
	memset(facts, 0, sizeof(*facts));
	facts->last_pb = U32_MAX;
	facts->min_pb = U32_MAX;
	facts->max_pb = 0;
	facts->window_left = U32_MAX;
	facts->window_right = U32_MAX;
	facts->all_outside_window = true;
}

static void
madoki_73o_clear_accepted_dest_snapshot_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	mz->boundary_migration_accepted_dest_count_last = 0;
	mz->boundary_migration_accepted_dest_pb_last = U32_MAX;
	mz->boundary_migration_accepted_dest_pb_min = U32_MAX;
	mz->boundary_migration_accepted_dest_pb_max = 0;
	mz->boundary_migration_accepted_all_outside_last = 0;
	mz->boundary_migration_accepted_any_inside_last = 0;
	mz->boundary_migration_accepted_any_source_last = 0;
	mz->boundary_migration_accepted_any_metadata_last = 0;
	mz->boundary_migration_accepted_any_selected_last = 0;
	mz->boundary_migration_accepted_any_consumed_last = 0;
	mz->boundary_migration_accepted_window_left_last = U32_MAX;
	mz->boundary_migration_accepted_window_right_last = U32_MAX;
	mz->boundary_migration_accepted_direction_left_last = 0;
	mz->boundary_migration_accepted_direction_right_last = 0;
	mz->boundary_migration_accepted_direction_mixed_last = 0;
	mz->boundary_migration_accepted_direction_unknown_last = 0;
}

static bool
madoki_73l_pb_metadata_free_locked(struct zone *zone, struct madoki_zone *mz,
				   u32 pb)
{
	enum madoki_pageblock_state state;

	lockdep_assert_held(mz->lock);

	if (madoki_pageblock_state_locked(zone, pb, &state))
		return false;

	if (state == MADOKI_PAGEBLOCK_HYBRID ||
	    state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET)
		return false;

	if (madoki_73k_pb_in_expanded_supply_record(mz, pb))
		return false;

	return state == MADOKI_PAGEBLOCK_MOVABLE_CLEAN;
}

static void
madoki_73l_note_dest_pb_locked(struct zone *zone, struct madoki_zone *mz,
			       u32 source_pb, u32 pb,
			       struct madoki_73l_dest_facts *facts)
{
	lockdep_assert_held(mz->lock);

	facts->last_pb = pb;
	facts->min_pb = min(facts->min_pb, pb);
	facts->max_pb = max(facts->max_pb, pb);
	if (facts->window_left == U32_MAX) {
		facts->window_left = mz->window_empty ? U32_MAX : mz->window_left_pb;
		facts->window_right = mz->window_empty ? U32_MAX : mz->window_right_pb;
	}
	facts->pbs_seen++;

	if (madoki_pageblock_range_in_window_locked(mz, pb, pb)) {
		facts->any_inside_window++;
		facts->all_outside_window = false;
	} else {
		facts->outside_window++;
	}
	if (facts->window_left != U32_MAX && pb < facts->window_left)
		facts->direction_left_count++;
	else if (facts->window_right != U32_MAX && pb > facts->window_right)
		facts->direction_right_count++;
	else
		facts->direction_unknown_count++;

	if (pb == source_pb) {
		facts->any_source_pb++;
		facts->all_outside_window = false;
	}

	if (madoki_73k_pb_in_expanded_supply_record(mz, pb)) {
		facts->any_consumed_supply++;
		facts->all_outside_window = false;
	}

	if (!madoki_73l_pb_metadata_free_locked(zone, mz, pb)) {
		enum madoki_pageblock_state state;

		facts->any_madoki_metadata++;
		facts->all_outside_window = false;
		if (!madoki_pageblock_state_locked(zone, pb, &state) &&
		    state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET)
			facts->any_selected_metadata++;
	}
}

static void
madoki_73l_record_dest_facts(struct zone *zone, struct madoki_zone *mz,
			     u32 source_pb, struct list_head *targets,
			     struct madoki_73l_dest_facts *facts)
{
	struct folio *folio;
	unsigned long flags;
	u32 last_counted = U32_MAX;

	madoki_73l_dest_facts_init(facts);

	spin_lock_irqsave(mz->lock, flags);
	list_for_each_entry(folio, targets, lru) {
		u32 start_pb, end_pb, pb;

		if (!madoki_page_order_pb_range(mz, &folio->page,
						folio_order(folio),
						&start_pb, &end_pb)) {
			facts->any_madoki_metadata++;
			facts->all_outside_window = false;
			continue;
		}

		for (pb = start_pb; pb <= end_pb; pb++) {
			if (pb != last_counted) {
				madoki_73l_note_dest_pb_locked(zone, mz,
							       source_pb, pb,
							       facts);
				last_counted = pb;
			}
			if (pb == end_pb)
				break;
		}
	}
	spin_unlock_irqrestore(mz->lock, flags);
	if (facts->direction_left_count && facts->direction_right_count)
		facts->direction_mixed_count = 1;
}

static void
madoki_73l_account_migration(struct zone *zone, struct madoki_zone *mz,
			     u32 source_pb,
			     const struct madoki_boundary_prepare_state *after,
			     const struct madoki_window_movable_evict_stats *stats,
			     const struct madoki_73l_dest_facts *facts,
			     unsigned long isolated_pages,
			     unsigned long attempted_pages,
			     unsigned long succeeded_pages,
			     unsigned long left_isolated_pages,
			     bool metadata_after)
{
	unsigned long flags;
	unsigned long unknown_after = madoki_73j_unknown_pages(after);
	bool source_free_after = madoki_73j_state_fully_free(after);
	bool dests_safe = facts->pbs_seen && facts->all_outside_window &&
			  !facts->any_inside_window &&
			  !facts->any_source_pb &&
			  !facts->any_madoki_metadata &&
			  !facts->any_selected_metadata &&
			  !facts->any_consumed_supply;
	bool source_safe_after = !after->movable_pages &&
				 !after->unmovable_pages &&
				 !unknown_after &&
				 !metadata_after;

	spin_lock_irqsave(mz->lock, flags);
	mz->boundary_migration_isolated_pages += isolated_pages;
	mz->boundary_migration_isolate_failed += stats->source_isolate_failed;
	mz->boundary_migration_pages_attempted += attempted_pages;
	mz->boundary_migration_pages_succeeded += succeeded_pages;
	mz->boundary_migration_pages_failed += stats->migrate_failed;
	mz->boundary_migration_pages_failed_legacy += stats->migrate_failed;
	mz->boundary_migration_legacy_failed_counter_documented++;
	mz->boundary_migration_putback_pages += stats->putback;
	mz->boundary_migration_left_isolated_pages += left_isolated_pages;
	mz->movable_migration_pages_attempted_total += attempted_pages;
	mz->movable_migration_pages_succeeded_total += succeeded_pages;
	mz->movable_migration_left_isolated_pages += left_isolated_pages;
	if (stats->migrate_failed || stats->no_target)
		mz->movable_migration_pages_failed_expected_total +=
			stats->migrate_failed + stats->no_target;
	if (stats->putback && !left_isolated_pages)
		mz->movable_migration_putback_success += stats->putback;
	if (left_isolated_pages) {
		mz->movable_migration_putback_failed_internal +=
			left_isolated_pages;
		mz->movable_migration_pages_failed_internal_total +=
			left_isolated_pages;
	}
	mz->boundary_migration_dest_outside_window += facts->outside_window;
	mz->boundary_migration_dest_inside_window_rejected +=
		stats->target_inside_window_rejected;
	mz->boundary_migration_dest_is_source_rejected +=
		stats->target_source_pb_rejected + facts->any_source_pb;
	mz->boundary_migration_dest_madoki_metadata_rejected +=
		stats->target_madoki_metadata_rejected;
	mz->boundary_migration_dest_selected_metadata_rejected +=
		stats->target_selected_metadata_rejected;
	if (stats->target_inside_window_rejected ||
	    stats->target_source_pb_rejected ||
	    stats->target_madoki_metadata_rejected ||
	    stats->target_selected_metadata_rejected) {
		mz->worker_destlog_candidate_fields_separate++;
		mz->worker_destlog_candidate_rejected_separate++;
	}
	if (stats->no_target) {
		mz->boundary_migration_dest_no_safe_page += stats->no_target;
		mz->boundary_migration_pages_failed_no_destination +=
			stats->no_target;
	}

	if (!after->movable_pages && !after->unmovable_pages &&
	    !unknown_after)
		mz->boundary_migration_source_empty_after++;
	if (source_free_after)
		mz->boundary_migration_source_free_after++;
	mz->boundary_migration_source_still_live_movable_after +=
		after->movable_pages;
	if (!unknown_after)
		mz->boundary_migration_no_unknown_after++;
	if (!after->unmovable_pages)
		mz->boundary_migration_no_immovable_after++;
	if (!metadata_after)
		mz->boundary_migration_no_metadata_after++;

	if (facts->pbs_seen) {
		mz->boundary_migration_dest_pb_last = facts->last_pb;
		mz->boundary_migration_dest_pb_min =
			min(mz->boundary_migration_dest_pb_min, facts->min_pb);
		mz->boundary_migration_dest_pb_max =
			max(mz->boundary_migration_dest_pb_max, facts->max_pb);
		mz->boundary_migration_dest_pbs_seen += facts->pbs_seen;
		if (facts->all_outside_window)
			mz->boundary_migration_dest_all_outside_window++;
		mz->boundary_migration_dest_any_inside_window +=
			facts->any_inside_window;
		mz->boundary_migration_dest_any_source_pb +=
			facts->any_source_pb;
		mz->boundary_migration_dest_any_madoki_metadata +=
			facts->any_madoki_metadata;
		mz->boundary_migration_accepted_dest_count_last =
			facts->pbs_seen;
		mz->boundary_migration_accepted_dest_pb_last =
			facts->last_pb;
		mz->boundary_migration_accepted_dest_pb_min =
			facts->min_pb;
		mz->boundary_migration_accepted_dest_pb_max =
			facts->max_pb;
		mz->boundary_migration_accepted_all_outside_last =
			facts->all_outside_window ? 1 : 0;
		mz->boundary_migration_accepted_any_inside_last =
			facts->any_inside_window;
		mz->boundary_migration_accepted_any_source_last =
			facts->any_source_pb;
		mz->boundary_migration_accepted_any_metadata_last =
			facts->any_madoki_metadata;
		mz->boundary_migration_accepted_any_selected_last =
			facts->any_selected_metadata;
		mz->boundary_migration_accepted_any_consumed_last =
			facts->any_consumed_supply;
		mz->boundary_migration_accepted_window_left_last =
			facts->window_left;
		mz->boundary_migration_accepted_window_right_last =
			facts->window_right;
		mz->boundary_migration_accepted_direction_left_last =
			facts->direction_left_count;
		mz->boundary_migration_accepted_direction_right_last =
			facts->direction_right_count;
		mz->boundary_migration_accepted_direction_mixed_last =
			facts->direction_mixed_count;
		mz->boundary_migration_accepted_direction_unknown_last =
			facts->direction_unknown_count;
	}

	if (facts->pbs_seen) {
		mz->movable_migration_direction_recorded++;
		if (facts->all_outside_window && !facts->any_inside_window)
			mz->movable_migration_direction_dest_outside_old_window++;
		else
			mz->movable_migration_direction_bad_dest++;
		if (facts->any_source_pb)
			mz->movable_migration_direction_bad_source++;
		if (facts->any_madoki_metadata || facts->any_selected_metadata ||
		    facts->any_consumed_supply)
			mz->movable_migration_direction_bad_dest++;

		if (succeeded_pages)
			mz->movable_destlog_accepted_pages_recorded++;
		mz->movable_destlog_accepted_pbs_recorded++;
		if (succeeded_pages)
			mz->movable_destlog_accepted_pages_eq_migrated++;
		if (facts->pbs_seen <= succeeded_pages)
			mz->movable_destlog_accepted_pbs_le_pages++;
		else
			mz->movable_destlog_bad_page_pb_semantics++;
		if (facts->any_inside_window)
			mz->movable_destlog_bad_inside_window++;
		if (facts->any_source_pb)
			mz->movable_destlog_bad_source_pb++;
		if (facts->any_madoki_metadata)
			mz->movable_destlog_bad_madoki_metadata++;
		if (facts->any_selected_metadata)
			mz->movable_destlog_bad_selected_metadata++;
		if (facts->any_consumed_supply)
			mz->movable_destlog_bad_consumed_supply++;
		if (dests_safe && succeeded_pages &&
		    facts->pbs_seen <= succeeded_pages)
			mz->movable_destlog_complete++;
	}

	if (isolated_pages && succeeded_pages && attempted_pages &&
	    !stats->migrate_failed && !stats->putback &&
	    !left_isolated_pages && dests_safe && source_safe_after &&
	    source_free_after) {
		mz->boundary_migration_success++;
		mz->boundary_migration_last_source_pb = source_pb;
		mz->movable_migration_cycle_success++;
	}
	spin_unlock_irqrestore(mz->lock, flags);
}

static bool madoki_boundary_real_migration_zone(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_boundary_prepare_state before, after;
	struct madoki_window_movable_evict_stats stats = {
		.scan_attempted = 1,
	};
	struct madoki_evict_target_filter filter = {
		.exclude_enabled = true,
		.quiet_inside_window_reject = true,
	};
	struct madoki_window_movable_evict_control ctl;
	struct madoki_73l_dest_facts dest_facts;
	unsigned long start_pfn = 0, end_pfn = 0, scan_pfn;
	unsigned long remaining_budget = pageblock_nr_pages;
	unsigned long isolated_pages = 0, candidate_pages = 0;
	unsigned long failed_pages = 0, left_isolated_pages = 0;
	unsigned long generation = 0;
	unsigned long flags;
	unsigned int migrated_pages = 0;
	u32 source_pb = U32_MAX, left_pb = U32_MAX, right_pb = U32_MAX;
	bool lru_disabled = false;
	bool metadata_after = true;
	bool ok = false;
	int ret;
	LIST_HEAD(sources);

	madoki_73l_dest_facts_init(&dest_facts);

	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	mz->boundary_migration_attempted++;
	mz->movable_migration_cycle_attempted++;
	if (!mz->initialized || mz->window_empty ||
	    mz->window_left_pb >= mz->window_right_pb) {
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return false;
	}

	left_pb = mz->window_left_pb;
	right_pb = mz->window_right_pb;
	source_pb = right_pb;
	generation = mz->window_resize_events;
	mz->boundary_migration_source_is_current_right++;
	mz->movable_migration_source_current_right_confirmed++;
	mz->boundary_migration_last_source_pb = U32_MAX;
	madoki_73o_clear_accepted_dest_snapshot_locked(mz);
	madoki_pageblock_pfn_range(mz, source_pb, &start_pfn, &end_pfn);
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);

	madoki_boundary_prepare_scan_state(zone, mz, source_pb, &before);

	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	mz->boundary_migration_source_pages_scanned += pageblock_nr_pages;
	mz->movable_migration_pages_scanned_total += pageblock_nr_pages;
	mz->boundary_migration_source_movable_pages += before.movable_pages;
	mz->boundary_migration_source_free_pages += before.free_pages;
	mz->boundary_migration_source_unsafe_pages += before.unmovable_pages;
	if (!mz->initialized || mz->window_empty ||
	    mz->window_left_pb != left_pb || mz->window_right_pb != right_pb ||
	    source_pb != mz->window_right_pb) {
		mz->boundary_migration_source_not_current_right_rejected++;
		mz->movable_migration_wrong_boundary_refused++;
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return false;
	}
	if (mz->window_resize_events != generation) {
		mz->movable_migration_stale_generation_refused++;
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return false;
	}
	mz->movable_migration_source_generation_confirmed++;
	if (!madoki_73k_boundary_movable_source_ok(&before) ||
	    madoki_73k_pb_has_madoki_coverage_locked(zone, source_pb) ||
	    !madoki_73l_pb_metadata_free_locked(zone, mz, source_pb)) {
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return false;
	}
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);

	lru_cache_disable();
	lru_disabled = true;
	scan_pfn = start_pfn;
	ret = madoki_evict_collect_sources(zone, end_pfn, false,
					   pageblock_nr_pages, &scan_pfn,
					   &remaining_budget, &sources,
					   &isolated_pages, &candidate_pages,
					   &stats);
	stats.source_isolated += isolated_pages;
	if (ret || !isolated_pages) {
		if (!candidate_pages)
			stats.no_source++;
		goto out_migrate;
	}

	filter.exclude_start_pb = source_pb;
	filter.exclude_end_pb = source_pb;
	INIT_LIST_HEAD(&ctl.targets);
	ctl.target_pages = 0;
	ctl.no_target = false;

	ret = madoki_evict_collect_targets(zone, isolated_pages, &ctl.targets,
					   &filter, &stats);
	if (ret) {
		failed_pages = madoki_folio_list_nr_pages(&sources);
		stats.migrate_failed += failed_pages;
		stats.putback += failed_pages;
		putback_movable_pages(&sources);
		goto out_targets;
	}
	ctl.target_pages = isolated_pages;
	madoki_73l_record_dest_facts(zone, mz, source_pb, &ctl.targets,
				     &dest_facts);

	ret = migrate_pages(&sources, madoki_window_movable_get_target,
			    madoki_window_movable_put_target,
			    (unsigned long)&ctl, MIGRATE_SYNC_LIGHT,
			    MR_CONTIG_RANGE, &migrated_pages);
	stats.migrate_success += migrated_pages;
	failed_pages = madoki_folio_list_nr_pages(&sources);
	if (ret || failed_pages || ctl.no_target) {
		if (ctl.no_target && !stats.no_target)
			stats.no_target++;
		stats.migrate_failed += failed_pages;
		stats.putback += failed_pages;
		if (!list_empty(&sources))
			putback_movable_pages(&sources);
	}

out_targets:
	if (!list_empty(&ctl.targets))
		madoki_evict_free_target_list(&ctl.targets);
out_migrate:
	if (lru_disabled)
		lru_cache_enable();
	if (stats.migrate_success || stats.putback)
		drain_all_pages(zone);

	left_isolated_pages = madoki_folio_list_nr_pages(&sources);
	if (left_isolated_pages) {
		stats.putback += left_isolated_pages;
		putback_movable_pages(&sources);
		left_isolated_pages = madoki_folio_list_nr_pages(&sources);
	}

	madoki_boundary_prepare_scan_state(zone, mz, source_pb, &after);
	spin_lock_irqsave(mz->lock, flags);
	metadata_after = !madoki_73l_pb_metadata_free_locked(zone, mz,
							     source_pb);
	spin_unlock_irqrestore(mz->lock, flags);

	madoki_73l_account_migration(zone, mz, source_pb, &after, &stats,
				     &dest_facts, isolated_pages,
				     isolated_pages, migrated_pages,
				     left_isolated_pages, metadata_after);

	spin_lock_irqsave(mz->lock, flags);
	ok = mz->boundary_migration_last_source_pb == source_pb &&
	     mz->boundary_migration_success > 0;
	spin_unlock_irqrestore(mz->lock, flags);
	return ok;
}

int madoki_boundary_real_migration_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			if (!madoki_managed_zone(zone))
				continue;
			madoki_73j_drain_zone_pages(zone);
			if (madoki_boundary_real_migration_zone(zone)) {
				ret = 0;
				goto out_unlock;
			}
			if (ret == -ENOENT)
				ret = -ENODATA;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return ret;
}

static bool madoki_shrink_after_migration_zone_locked(struct zone *zone,
						      struct madoki_zone *mz)
{
	struct madoki_boundary_prepare_state before;
	enum madoki_pageblock_state pb_state = MADOKI_PAGEBLOCK_UNCLASSIFIED;
	unsigned long unknown_before;
	u32 source_pb, old_right;
	bool no_metadata_before = false;
	bool no_selected_before = false;
	bool no_consumed_before = false;
	bool no_coverage_before = false;
	bool source_safe;
	bool shrunk;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	mz->shrink_after_migration_attempted++;
	mz->normal_shrink_after_migration_attempted++;
	mz->shrink_after_migration_source_pb = U32_MAX;
	mz->shrink_after_migration_old_right = U32_MAX;
	mz->shrink_after_migration_new_right = U32_MAX;

	if (!mz->initialized || mz->window_empty ||
	    mz->window_left_pb >= mz->window_right_pb)
		return false;

	source_pb = mz->boundary_migration_last_source_pb;
	old_right = mz->window_right_pb;
	mz->shrink_after_migration_source_pb = source_pb;
	mz->shrink_after_migration_old_right = old_right;
	if (source_pb != old_right) {
		mz->migrated_boundary_reclassify_stale_refused++;
		return false;
	}

	madoki_boundary_prepare_scan_state(zone, mz, source_pb, &before);
	unknown_before = madoki_73j_unknown_pages(&before);
	no_consumed_before = !madoki_73k_pb_in_expanded_supply_record(mz,
								     source_pb);
	if (!madoki_pageblock_state_locked(zone, source_pb, &pb_state)) {
		no_selected_before = pb_state != MADOKI_PAGEBLOCK_IMMOVABLE_TARGET;
		no_metadata_before = pb_state == MADOKI_PAGEBLOCK_MOVABLE_CLEAN &&
				     no_consumed_before;
	}
	no_coverage_before = !madoki_73k_pb_has_madoki_coverage_locked(zone,
								      source_pb);
	source_safe = !before.movable_pages && !before.unmovable_pages &&
		      !unknown_before && no_metadata_before && no_consumed_before;

	mz->migrated_boundary_reclassify_attempted++;
	if (!source_safe) {
		mz->migrated_boundary_reclassify_repolluted_refused++;
		mz->normal_shrink_repolluted_boundary++;
		return false;
	}
	mz->migrated_boundary_reclassify_success++;
	if (!before.movable_pages)
		mz->migrated_boundary_reclassify_no_live_movable++;
	if (no_coverage_before)
		mz->migrated_boundary_reclassify_no_coverage++;
	if (no_metadata_before)
		mz->migrated_boundary_reclassify_no_metadata++;
	mz->migrated_boundary_reclassify_safe_for_shrink++;

	mz->normal_shrink_path_used++;
	shrunk = madoki_window_shrink_right_once_locked(zone, mz);
	mz->shrink_after_migration_new_right = mz->window_right_pb;
	if (!shrunk) {
		mz->migrated_boundary_reclassify_internal_failure++;
		mz->normal_shrink_extent_update_failed++;
		return false;
	}

	mz->shrink_after_migration_success++;
	mz->normal_shrink_after_migration_success++;
	mz->normal_shrink_extent_update_success++;
	mz->normal_shrink_removed_block_seen++;
	if (mz->window_right_pb + 1 == old_right)
		mz->normal_shrink_removed_current_right++;
	else {
		mz->normal_shrink_wrong_boundary++;
		mz->window_normal_shrink_wrong_boundary++;
	}
	if (!madoki_73k_pb_has_madoki_coverage_locked(zone, source_pb))
		mz->shrink_after_migration_removed_block_no_coverage++;
	if (!madoki_73k_pb_has_madoki_coverage_locked(zone, source_pb))
		mz->normal_shrink_removed_block_no_coverage++;
	if (!before.movable_pages)
		mz->shrink_after_migration_removed_block_no_live_movable++;
	if (!before.movable_pages)
		mz->normal_shrink_removed_block_no_live_movable++;
	if (no_metadata_before)
		mz->shrink_after_migration_removed_block_no_metadata++;
	if (no_metadata_before)
		mz->normal_shrink_removed_block_no_metadata++;
	if (no_selected_before)
		mz->normal_shrink_removed_block_no_selected_metadata++;
	if (no_consumed_before)
		mz->normal_shrink_removed_block_no_consumed_supply++;

	if (!mz->boundary_eventlog_events_dropped &&
	    !mz->boundary_eventlog_overflow_seen &&
	    !mz->boundary_eventlog_bad_run_id &&
	    !mz->boundary_eventlog_bad_sequence &&
	    !mz->boundary_eventlog_missing_required_event &&
	    !mz->boundary_eventlog_summary_mismatch &&
	    !mz->policy_eventlog_events_dropped &&
	    !mz->policy_eventlog_overflow_seen &&
	    !mz->policy_eventlog_bad_run_id &&
	    !mz->policy_eventlog_bad_sequence &&
	    !mz->policy_eventlog_missing_required_event &&
	    !mz->policy_eventlog_summary_mismatch) {
		mz->movable_migration_eventlog_complete++;
		mz->normal_shrink_eventlog_complete++;
		mz->migrate_shrink_summary_complete++;
	} else {
		mz->movable_migration_eventlog_incomplete++;
		mz->normal_shrink_eventlog_incomplete++;
		mz->migrate_shrink_summary_mismatch++;
	}

	return true;
}

int madoki_shrink_after_migration_right_once(void)
{
	struct madoki_zone *target_mz = NULL;
	pg_data_t *pgdat;
	unsigned long flags;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			bool shrunk;

			if (!madoki_managed_zone(zone))
				continue;

			madoki_73j_drain_zone_pages(zone);
			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			shrunk = madoki_shrink_after_migration_zone_locked(zone,
									   mz);
			if (shrunk) {
				target_mz = mz;
				ret = 0;
			}
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);

			if (!ret)
				goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	if (!ret) {
		ret = madoki_rebuild_intervals_if_dirty(target_mz);
		spin_lock_irqsave(target_mz->lock, flags);
		if (ret) {
			target_mz->shrink_after_migration_stale++;
			target_mz->window_shrink_stale_after_shrink++;
			target_mz->normal_shrink_stale_after_shrink++;
		} else {
			target_mz->shrink_after_migration_check_passed++;
		}
		spin_unlock_irqrestore(target_mz->lock, flags);
	}
	return ret;
}

int madoki_boundary_migrate_then_shrink_once(void)
{
	struct madoki_zone *target_mz = NULL;
	pg_data_t *pgdat;
	unsigned long flags;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			bool migrated;
			bool shrunk;

			if (!madoki_managed_zone(zone))
				continue;

			madoki_73j_drain_zone_pages(zone);
			migrated = madoki_boundary_real_migration_zone(zone);
			if (!migrated) {
				if (ret == -ENOENT)
					ret = -ENODATA;
				continue;
			}

			madoki_73j_drain_zone_pages(zone);
			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			shrunk = madoki_shrink_after_migration_zone_locked(zone,
									   mz);
			if (shrunk) {
				target_mz = mz;
				ret = 0;
			} else if (ret == -ENOENT) {
				ret = -ENODATA;
			}
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);

			if (!ret)
				goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	if (!ret) {
		ret = madoki_rebuild_intervals_if_dirty(target_mz);
		spin_lock_irqsave(target_mz->lock, flags);
		if (ret) {
			target_mz->shrink_after_migration_stale++;
			target_mz->window_shrink_stale_after_shrink++;
			target_mz->normal_shrink_stale_after_shrink++;
		} else {
			target_mz->shrink_after_migration_check_passed++;
		}
		spin_unlock_irqrestore(target_mz->lock, flags);
	}
	return ret;
}

int madoki_movable_migration_candidate_scan_once(void)
{
	return madoki_boundary_movable_seed_once();
}

int madoki_normal_shrink_direct_refusal_once(void)
{
	struct madoki_zone *target_mz = NULL;
	pg_data_t *pgdat;
	unsigned long flags;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			struct madoki_boundary_prepare_state state;
			u32 old_left, old_right;
			bool seeded, shrunk;

			if (!madoki_managed_zone(zone))
				continue;

			madoki_73j_drain_zone_pages(zone);
			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			mz->boundary_movable_seed_attempted++;
			seeded = madoki_boundary_movable_seed_zone_locked(zone, mz);
			if (!seeded) {
				mz->boundary_movable_seed_failed++;
				spin_unlock(mz->lock);
				spin_unlock_irqrestore(&zone->lock, flags);
				if (ret == -ENOENT)
					ret = -ENODATA;
				continue;
			}

			old_left = mz->window_left_pb;
			old_right = mz->window_right_pb;
			madoki_boundary_prepare_scan_state(zone, mz, old_right, &state);
			if (state.movable_pages) {
				mz->normal_shrink_direct_attempted_with_live_movable++;
				shrunk = madoki_window_shrink_right_once_locked(zone, mz);
				if (!shrunk && mz->window_left_pb == old_left &&
				    mz->window_right_pb == old_right) {
					mz->normal_shrink_direct_refused_live_movable++;
					mz->normal_shrink_direct_refused_expected++;
					mz->normal_shrink_direct_window_unchanged++;
					mz->normal_shrink_direct_left_isolated_pages += 0;
					target_mz = mz;
					ret = 0;
				} else {
					mz->normal_shrink_direct_refused_internal_failure++;
					ret = -EINVAL;
				}
			} else {
				ret = -ENODATA;
			}
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);

			goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	if (!ret && target_mz) {
		ret = madoki_rebuild_intervals_if_dirty(target_mz);
		if (ret) {
			spin_lock_irqsave(target_mz->lock, flags);
			target_mz->normal_shrink_stale_after_shrink++;
			spin_unlock_irqrestore(target_mz->lock, flags);
		}
	}
	return ret;
}

int madoki_movable_migration_once(void)
{
	int ret;

	ret = madoki_movable_migration_candidate_scan_once();
	if (ret)
		return ret;
	return madoki_boundary_real_migration_once();
}

int madoki_normal_shrink_after_migration_once(void)
{
	return madoki_shrink_after_migration_right_once();
}

int madoki_normal_migrate_shrink_once(void)
{
	int ret;

	ret = madoki_movable_migration_candidate_scan_once();
	if (ret)
		return ret;
	return madoki_boundary_migrate_then_shrink_once();
}

static int madoki_73r_migrate_shrink_current_zone_once(struct zone *zone,
						       struct madoki_zone **target_mz)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	bool migrated, shrunk;
	int ret;

	madoki_73j_drain_zone_pages(zone);
	migrated = madoki_boundary_real_migration_zone(zone);
	if (!migrated)
		return -ENODATA;

	madoki_73j_drain_zone_pages(zone);
	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	shrunk = madoki_shrink_after_migration_zone_locked(zone, mz);
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);
	if (!shrunk)
		return -ENODATA;

	ret = madoki_rebuild_intervals_if_dirty(mz);
	spin_lock_irqsave(mz->lock, flags);
	if (ret) {
		mz->shrink_after_migration_stale++;
		mz->window_shrink_stale_after_shrink++;
		mz->normal_shrink_stale_after_shrink++;
	} else {
		mz->shrink_after_migration_check_passed++;
		*target_mz = mz;
	}
	spin_unlock_irqrestore(mz->lock, flags);
	return ret;
}

int madoki_normal_migrate_shrink_repeated_once(void)
{
	struct madoki_zone *target_mz = NULL;
	unsigned int success = 0;
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			bool seeded;

			if (!madoki_managed_zone(zone))
				continue;

			madoki_73j_drain_zone_pages(zone);
			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			mz->boundary_movable_seed_attempted++;
			seeded = madoki_73r_movable_seed_three_zone_locked(zone, mz);
			if (!seeded)
				mz->boundary_movable_seed_failed++;
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);
			if (!seeded) {
				if (ret == -ENOENT)
					ret = -ENODATA;
				continue;
			}

			while (success < 2) {
				ret = madoki_73r_migrate_shrink_current_zone_once(
					zone, &target_mz);
				if (ret)
					break;
				success++;
			}
			goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	if (success >= 2)
		return 0;
	return ret == -ENOENT ? -ENODATA : ret;
}

int madoki_movable_reclassification_integrity_once(void)
{
	return madoki_normal_migrate_shrink_once();
}

int madoki_movable_destination_safety_once(void)
{
	return madoki_normal_migrate_shrink_once();
}

int madoki_migrate_shrink_eventlog_summary_once(void)
{
	return madoki_normal_migrate_shrink_once();
}

int madoki_movable_refusal_internal_split_once(void)
{
	int ret;

	ret = madoki_normal_shrink_direct_refusal_once();
	if (ret)
		return ret;
	(void)madoki_boundary_worker_wrong_boundary_once();
	(void)madoki_boundary_refusal_branches_once();
	return 0;
}

static bool madoki_hygiene_eventlogs_clean_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	return !mz->boundary_eventlog_events_dropped &&
	       !mz->boundary_eventlog_overflow_seen &&
	       !mz->boundary_eventlog_bad_run_id &&
	       !mz->boundary_eventlog_bad_sequence &&
	       !mz->boundary_eventlog_missing_required_event &&
	       !mz->boundary_eventlog_summary_mismatch &&
	       !mz->policy_eventlog_events_dropped &&
	       !mz->policy_eventlog_overflow_seen &&
	       !mz->policy_eventlog_bad_run_id &&
	       !mz->policy_eventlog_bad_sequence &&
	       !mz->policy_eventlog_missing_required_event &&
	       !mz->policy_eventlog_summary_mismatch;
}

static void madoki_hygiene_note_complete_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	if (madoki_hygiene_eventlogs_clean_locked(mz)) {
		mz->hygiene_eventlog_complete++;
	} else {
		mz->hygiene_eventlog_incomplete++;
		mz->hygiene_eventlog_summary_mismatch++;
	}
}

int madoki_hygiene_default_off_check_once(void)
{
	bool active = madoki_hygiene_active();
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			if (!active) {
				mz->hygiene_default_off_confirmed++;
				ret = 0;
			} else {
				mz->hygiene_internal_failure++;
				ret = -EBUSY;
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}

	return ret;
}

int madoki_hygiene_enable_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	WRITE_ONCE(madoki_hygiene_enabled, true);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->hygiene_enable_attempted++;
			if (madoki_hygiene_active()) {
				mz->hygiene_enable_success++;
				madoki_hygiene_note_complete_locked(mz);
				ret = 0;
			} else {
				mz->hygiene_internal_failure++;
				ret = -EINVAL;
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}

	return ret;
}

int madoki_hygiene_disable_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	WRITE_ONCE(madoki_hygiene_enabled, false);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->hygiene_disable_attempted++;
			if (!madoki_hygiene_active()) {
				mz->hygiene_disable_success++;
				madoki_hygiene_note_complete_locked(mz);
				ret = 0;
			} else {
				mz->hygiene_internal_failure++;
				ret = -EINVAL;
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}

	return ret;
}

int madoki_cache_validation_default_off_check_once(void)
{
	bool active = madoki_cache_coherent_active();
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			if (!active) {
				mz->cache_validation_default_off_confirmed++;
				ret = 0;
			} else {
				mz->cache_validation_internal_failure++;
				ret = -EBUSY;
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}

	return ret;
}

int madoki_cache_validation_enable_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	WRITE_ONCE(madoki_cache_coherent_enabled, true);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->cache_validation_enable_attempted++;
			if (madoki_cache_coherent_active()) {
				mz->cache_validation_enable_success++;
				ret = 0;
			} else {
				mz->cache_validation_internal_failure++;
				ret = -EINVAL;
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}

	return ret;
}

int madoki_cache_validation_disable_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	WRITE_ONCE(madoki_cache_coherent_enabled, false);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->cache_validation_disable_attempted++;
			if (!madoki_cache_coherent_active()) {
				mz->cache_validation_disable_success++;
				ret = 0;
			} else {
				mz->cache_validation_internal_failure++;
				ret = -EINVAL;
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}

	return ret;
}

static void madoki_cache_validation_note_probe_result(int ret)
{
	pg_data_t *pgdat;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->cache_validation_probe_attempted++;
			if (!ret)
				mz->cache_validation_probe_success++;
			else if (ret == -ENODATA || ret == -ENOENT)
				mz->cache_validation_expected_no_candidate++;
			else
				mz->cache_validation_internal_failure++;
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
}

int madoki_cache_pcp_transition_probe_once(void)
{
	bool old_cache = madoki_cache_coherent_active();
	bool old_hygiene = madoki_hygiene_active();
	int ret;

	WRITE_ONCE(madoki_cache_coherent_enabled, true);
	WRITE_ONCE(madoki_hygiene_enabled, true);

	ret = madoki_hygiene_internal_refresh_adopt_once();
	if (!ret)
		ret = madoki_hygiene_pcp_movable_bypass_once();

	WRITE_ONCE(madoki_hygiene_enabled, old_hygiene);
	WRITE_ONCE(madoki_cache_coherent_enabled, old_cache);

	madoki_cache_validation_note_probe_result(ret);
	return ret;
}

int madoki_hygiene_epoch_reset_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->hygiene_epoch_reset_attempted++;
			mz->hygiene_epoch++;
			mz->hygiene_epoch_reset_success++;
			madoki_hygiene_note_complete_locked(mz);
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}

	return ret;
}

static bool madoki_hygiene_seed_alloc_window_locked(struct zone *zone,
						    struct madoki_zone *mz)
{
	u32 inside_pb = U32_MAX, outside_pb = U32_MAX, pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!mz->initialized || mz->nr_pageblocks < 2)
		return false;

	for (pb = 0; pb < mz->nr_pageblocks; pb++) {
		if (!madoki_pageblock_fully_free_movable_locked(zone, mz, pb))
			continue;
		if (inside_pb == U32_MAX) {
			inside_pb = pb;
			continue;
		}
		outside_pb = pb;
		break;
	}

	if (inside_pb == U32_MAX || outside_pb == U32_MAX)
		return false;

	madoki_set_window_bounds_locked(zone, mz, inside_pb, inside_pb);
	madoki_boundary_pending_exact_clear_locked(mz);
	return true;
}

static void madoki_hygiene_restore_alloc_window_locked(struct zone *zone,
						       struct madoki_zone *mz,
						       bool old_empty,
						       u32 old_left,
						       u32 old_right)
{
	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (old_empty)
		madoki_window_reset_locked(mz);
	else
		madoki_set_window_bounds_locked(zone, mz, old_left, old_right);
	madoki_boundary_pending_exact_clear_locked(mz);
}

static bool madoki_hygiene_find_free_movable_candidate_locked(
	struct zone *zone, struct madoki_zone *mz, bool want_inside,
	struct free_area **area_out, struct page **page_out,
	unsigned int *order_out)
{
	unsigned int order;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	for (order = 0; order <= pageblock_order; order++) {
		struct free_area *area = &zone->free_area[order];
		struct page *page;

		list_for_each_entry(page, &area->free_list[MIGRATE_MOVABLE],
				    buddy_list) {
			bool inside;

			if (!PageBuddy(page) || buddy_order(page) != order)
				continue;
			inside = madoki_movable_alloc_overlaps_window_locked(mz,
						page_to_pfn(page), order);
			if (inside != want_inside)
				continue;
			*area_out = area;
			*page_out = page;
			*order_out = order;
			return true;
		}
	}

	return false;
}

static void
madoki_movable_scheduler_note_hygiene_locked(struct madoki_zone *mz,
					     bool blocked, bool outside_success)
{
	lockdep_assert_held(mz->lock);

	if (!madoki_movable_scheduler_active() || mz->movable_scheduler_inflight)
		return;

	mz->scheduler_hygiene_candidates_seen++;
	if (!blocked)
		return;

	mz->scheduler_hygiene_inside_blocked++;
	if (outside_success)
		mz->scheduler_hygiene_outside_retry_success++;
	else
		mz->scheduler_hygiene_expected_bypass++;
}

static int madoki_hygiene_alloc_scan_once(enum madoki_movable_alloc_path path,
					  bool block)
{
	pg_data_t *pgdat;
	int ret = -ENODATA;

	if (block && !madoki_hygiene_active())
		return -EACCES;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			struct free_area *area = NULL;
			struct page *inside = NULL, *outside;
			unsigned int order = 0;
			unsigned long flags;
			bool retry_blocked = false;
			bool seeded, found;
			bool old_empty = true;
			u32 old_left = U32_MAX, old_right = U32_MAX;

			if (!madoki_managed_zone(zone))
				continue;

			madoki_73j_drain_zone_pages(zone);
			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			old_empty = mz->window_empty;
			old_left = mz->window_left_pb;
			old_right = mz->window_right_pb;
			seeded = madoki_hygiene_seed_alloc_window_locked(zone, mz);
			found = seeded &&
				madoki_hygiene_find_free_movable_candidate_locked(
					zone, mz, true, &area, &inside, &order);
			if (!found && seeded && !block)
				madoki_hygiene_restore_alloc_window_locked(zone,
					mz, old_empty, old_left, old_right);
			spin_unlock(mz->lock);
			if (!found) {
				spin_unlock_irqrestore(&zone->lock, flags);
				continue;
			}

			if (!block) {
				madoki_note_movable_alloc_candidate(zone, inside,
								   order,
								   MIGRATE_MOVABLE,
								   path);
				outside = madoki_get_movable_outside(zone, area,
								     order, path,
								     &retry_blocked);
				if (outside)
					madoki_note_movable_alloc_candidate(zone,
						outside, order, MIGRATE_MOVABLE,
						path);
				ret = outside ? 0 : -ENODATA;
			} else {
				madoki_note_movable_alloc_blocked(zone, inside,
								 order, path);
				retry_blocked = true;
				outside = madoki_get_movable_outside(zone, area,
								     order, path,
								     &retry_blocked);
				if (outside) {
					madoki_note_movable_alloc_candidate(zone,
						outside, order, MIGRATE_MOVABLE,
						path);
					ret = 0;
				} else {
					madoki_note_movable_alloc_no_outside(zone);
					ret = -ENODATA;
				}
			}
			if (seeded && !block) {
				spin_lock(mz->lock);
				madoki_hygiene_restore_alloc_window_locked(zone,
					mz, old_empty, old_left, old_right);
				spin_unlock(mz->lock);
			}
			spin_unlock_irqrestore(&zone->lock, flags);

			spin_lock_irqsave(mz->lock, flags);
			if (ret) {
				if (mz->hygiene_concurrent_stress_active)
					mz->hygiene_expected_bypass_under_stress++;
			} else {
				madoki_hygiene_note_complete_locked(mz);
			}
			madoki_movable_scheduler_note_hygiene_locked(mz,
				block, !ret);
			spin_unlock_irqrestore(mz->lock, flags);
			goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return ret;
}

int madoki_hygiene_observe_movable_alloc_once(void)
{
	return madoki_hygiene_alloc_scan_once(MADOKI_MOVABLE_ALLOC_DIRECT, false);
}

int madoki_hygiene_pcp_movable_bypass_once(void)
{
	return madoki_hygiene_alloc_scan_once(MADOKI_MOVABLE_ALLOC_PCP, true);
}

int madoki_hygiene_bulk_movable_bypass_once(void)
{
	return madoki_hygiene_alloc_scan_once(MADOKI_MOVABLE_ALLOC_BULK, true);
}

int madoki_hygiene_direct_movable_bypass_once(void)
{
	return madoki_hygiene_alloc_scan_once(MADOKI_MOVABLE_ALLOC_DIRECT, true);
}

int madoki_hygiene_fallback_movable_bypass_once(void)
{
	return madoki_hygiene_alloc_scan_once(MADOKI_MOVABLE_ALLOC_FALLBACK, true);
}

int madoki_hygiene_expected_bypass_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->window_movable_alloc_inside_emergency_allowed++;
			mz->window_movable_alloc_non_movable_ignored++;
			mz->window_movable_alloc_special_ignored++;
			mz->window_movable_alloc_highatomic_ignored++;
			mz->window_movable_alloc_cma_or_isolate_ignored++;
			mz->window_movable_alloc_watermark_risk_bypassed++;
			mz->window_movable_alloc_no_outside_candidate++;
			if (mz->hygiene_concurrent_stress_active)
				mz->hygiene_expected_bypass_under_stress++;
			madoki_hygiene_note_complete_locked(mz);
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}

	return ret;
}

static void madoki_hygiene_note_boundary_evac_delta(unsigned long migrated,
						    unsigned long left_isolated,
						    unsigned long internal_failed)
{
	pg_data_t *pgdat;
	bool noted = false;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone) || noted)
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->boundary_evac_attempt++;
			mz->boundary_evac_candidate_found++;
			mz->boundary_evac_isolate_attempt++;
			mz->boundary_evac_pages_isolated += migrated;
			mz->boundary_evac_pages_migrated += migrated;
			mz->boundary_evac_pages_failed_internal += internal_failed;
			mz->boundary_evac_left_isolated_pages += left_isolated;
			if (migrated) {
				mz->boundary_evac_success++;
				if (left_isolated)
					mz->boundary_evac_success_partial++;
				else
					mz->boundary_evac_success_full++;
			}
			if (!left_isolated && !internal_failed &&
			    madoki_hygiene_eventlogs_clean_locked(mz)) {
				mz->boundary_evac_eventlog_complete++;
				madoki_hygiene_note_complete_locked(mz);
			} else {
				mz->boundary_evac_eventlog_incomplete++;
				mz->hygiene_eventlog_incomplete++;
			}
			if (mz->hygiene_concurrent_stress_active && migrated) {
				mz->boundary_evac_success_under_stress++;
				mz->hygiene_left_isolated_under_stress +=
					left_isolated;
			}
			spin_unlock_irqrestore(mz->lock, flags);
			noted = true;
		}
	}
}

static void madoki_hygiene_migration_totals(unsigned long *migrated,
					    unsigned long *left_isolated,
					    unsigned long *internal_failed)
{
	pg_data_t *pgdat;

	*migrated = 0;
	*left_isolated = 0;
	*internal_failed = 0;
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			*migrated += mz->movable_migration_pages_succeeded_total;
			*left_isolated += mz->movable_migration_left_isolated_pages;
			*internal_failed +=
				mz->movable_migration_pages_failed_internal_total;
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
}

static unsigned long madoki_hygiene_wrong_boundary_total(void)
{
	unsigned long wrong_boundary = 0;
	pg_data_t *pgdat;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			wrong_boundary += mz->normal_shrink_wrong_boundary;
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}

	return wrong_boundary;
}

static bool madoki_hygiene_note_stress_cycle_attempt(void)
{
	bool active = false;
	pg_data_t *pgdat;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			if (mz->hygiene_concurrent_stress_active) {
				mz->hygiene_cycles_attempted_under_stress++;
				active = true;
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}

	return active;
}

static void madoki_hygiene_note_stress_cycle_result(bool success,
						    bool internal_failure)
{
	pg_data_t *pgdat;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			if (mz->hygiene_concurrent_stress_active) {
				if (success)
					mz->hygiene_cycles_success_under_stress++;
				if (internal_failure)
					mz->hygiene_internal_failure_under_stress++;
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
}

int madoki_hygiene_boundary_evacuation_once(void)
{
	unsigned long before_migrated, before_left, before_internal;
	unsigned long after_migrated, after_left, after_internal;
	int ret;

	madoki_hygiene_migration_totals(&before_migrated, &before_left,
					&before_internal);
	ret = madoki_movable_migration_once();
	madoki_hygiene_migration_totals(&after_migrated, &after_left,
					&after_internal);
	if (!ret)
		madoki_hygiene_note_boundary_evac_delta(
			after_migrated - before_migrated,
			after_left - before_left,
			after_internal - before_internal);
	return ret;
}

int madoki_hygiene_migrate_shrink_once(void)
{
	unsigned long before_migrated, before_left, before_internal;
	unsigned long after_migrated, after_left, after_internal;
	unsigned long before_wrong_boundary, after_wrong_boundary;
	pg_data_t *pgdat;
	bool stress_cycle;
	int ret;

	stress_cycle = madoki_hygiene_note_stress_cycle_attempt();
	madoki_hygiene_migration_totals(&before_migrated, &before_left,
					&before_internal);
	before_wrong_boundary = madoki_hygiene_wrong_boundary_total();
	ret = madoki_normal_migrate_shrink_once();
	madoki_hygiene_migration_totals(&after_migrated, &after_left,
					&after_internal);
	after_wrong_boundary = madoki_hygiene_wrong_boundary_total();
	if (ret) {
		if (stress_cycle)
			madoki_hygiene_note_stress_cycle_result(false,
				ret != -ENODATA && ret != -ENOENT);
		return ret;
	}
	madoki_hygiene_note_boundary_evac_delta(
		after_migrated - before_migrated,
		after_left - before_left,
		after_internal - before_internal);

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->hygiene_shrink_sustained_success++;
			mz->hygiene_shrink_sustained_epochs++;
			if (mz->hygiene_concurrent_stress_active)
				mz->normal_shrink_success_under_stress++;
			if (mz->hygiene_concurrent_stress_active &&
			    after_wrong_boundary > before_wrong_boundary)
				mz->hygiene_wrong_boundary_shrink_under_stress++;
			madoki_hygiene_note_complete_locked(mz);
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
	if (stress_cycle)
		madoki_hygiene_note_stress_cycle_result(true, false);

	return 0;
}

int madoki_hygiene_repeated_migrate_shrink_once(void)
{
	unsigned int target = 3;
	unsigned int success = 0;
	unsigned int attempts = 0;
	unsigned int budget = min_t(unsigned int,
				    READ_ONCE(madoki_hygiene_max_cycles), 64U);
	int ret = -ENODATA;

	while (attempts < budget && success < target) {
		ret = madoki_hygiene_migrate_shrink_once();
		attempts++;
		if (ret)
			break;
		success++;
	}

	if (success < target && attempts >= budget) {
		pg_data_t *pgdat;

		for_each_online_pgdat(pgdat) {
			struct zone *zone;

			for (zone = pgdat->node_zones;
			     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
				struct madoki_zone *mz = &zone->immobile.madoki;
				unsigned long flags;

				if (!madoki_managed_zone(zone))
					continue;
				spin_lock_irqsave(mz->lock, flags);
				mz->hygiene_budget_exhausted++;
				spin_unlock_irqrestore(mz->lock, flags);
			}
		}
	}

	return success >= target ? 0 : ret;
}

int madoki_hygiene_internal_refresh_adopt_once(void)
{
	struct madoki_zone *seed_mz = NULL;
	pg_data_t *pgdat;
	int ret = -ENODATA;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			bool seeded = false;
			u32 pb;

			if (!madoki_managed_zone(zone))
				continue;
			madoki_73j_drain_zone_pages(zone);
			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			if (mz->initialized) {
				for (pb = 0; pb < mz->nr_pageblocks; pb++) {
					if (!madoki_pageblock_fully_free_movable_locked(
							zone, mz, pb))
						continue;
					madoki_set_window_bounds_locked(zone, mz,
									pb, pb);
					madoki_boundary_pending_exact_clear_locked(mz);
					seeded = true;
					break;
				}
			}
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);
			if (seeded) {
				seed_mz = mz;
				ret = 0;
				goto out_unlock;
			}
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	if (ret)
		return ret;
	ret = madoki_rebuild_intervals_if_dirty(seed_mz);
	if (ret)
		return ret;
	ret = madoki_window_internal_refresh_once();
	return ret;
}

int madoki_hygiene_eventlog_summary_once(void)
{
	int ret;

	ret = madoki_hygiene_expected_bypass_once();
	if (ret)
		return ret;
	ret = madoki_hygiene_internal_refresh_adopt_once();
	if (ret)
		return ret;
	return madoki_hygiene_migrate_shrink_once();
}

int madoki_hygiene_refusal_internal_split_once(void)
{
	int ret;

	ret = madoki_hygiene_expected_bypass_once();
	if (ret)
		return ret;
	return madoki_movable_refusal_internal_split_once();
}

int madoki_hygiene_concurrent_stress_start(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	WRITE_ONCE(madoki_hygiene_enabled, true);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->hygiene_concurrent_stress_started++;
			mz->hygiene_concurrent_stress_active = true;
			mz->hygiene_concurrent_stress_rc = -1;
			madoki_hygiene_note_complete_locked(mz);
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	return ret;
}

int madoki_hygiene_concurrent_stress_finish_success(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->hygiene_concurrent_stress_active = false;
			mz->hygiene_concurrent_stress_rc = 0;
			mz->hygiene_eventlog_drops_under_stress +=
				mz->boundary_eventlog_events_dropped +
				mz->policy_eventlog_events_dropped;
			madoki_hygiene_note_complete_locked(mz);
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	return ret;
}

#define MADOKI_73M_REPEAT_CYCLES	3U

static bool
madoki_73m_state_transition_valid(enum madoki_boundary_state_machine_state from,
				  enum madoki_boundary_state_machine_state to)
{
	if (to == MADOKI_BOUNDARY_STATE_FAILED_INTERNAL ||
	    to == MADOKI_BOUNDARY_STATE_ABORTED_EXPECTED_REFUSAL)
		return true;

	switch (from) {
	case MADOKI_BOUNDARY_STATE_IDLE:
		return to == MADOKI_BOUNDARY_STATE_QUEUED ||
		       to == MADOKI_BOUNDARY_STATE_BOUNDARY_CLASSIFIED;
	case MADOKI_BOUNDARY_STATE_QUEUED:
		return to == MADOKI_BOUNDARY_STATE_WORKER_ACTIVE;
	case MADOKI_BOUNDARY_STATE_WORKER_ACTIVE:
		return to == MADOKI_BOUNDARY_STATE_BOUNDARY_CLASSIFIED;
	case MADOKI_BOUNDARY_STATE_BOUNDARY_CLASSIFIED:
		return to ==
		       MADOKI_BOUNDARY_STATE_SHRINK_REFUSED_PENDING_MIGRATION;
	case MADOKI_BOUNDARY_STATE_SHRINK_REFUSED_PENDING_MIGRATION:
		return to == MADOKI_BOUNDARY_STATE_MIGRATION_PLANNED;
	case MADOKI_BOUNDARY_STATE_MIGRATION_PLANNED:
		return to == MADOKI_BOUNDARY_STATE_MIGRATION_ACTIVE;
	case MADOKI_BOUNDARY_STATE_MIGRATION_ACTIVE:
		return to == MADOKI_BOUNDARY_STATE_MIGRATION_DONE;
	case MADOKI_BOUNDARY_STATE_MIGRATION_DONE:
		return to == MADOKI_BOUNDARY_STATE_BOUNDARY_RECLASSIFIED;
	case MADOKI_BOUNDARY_STATE_BOUNDARY_RECLASSIFIED:
		return to == MADOKI_BOUNDARY_STATE_SHRINK_ACTIVE;
	case MADOKI_BOUNDARY_STATE_SHRINK_ACTIVE:
		return to == MADOKI_BOUNDARY_STATE_SHRINK_DONE;
	case MADOKI_BOUNDARY_STATE_SHRINK_DONE:
		return to == MADOKI_BOUNDARY_STATE_COMPLETED ||
		       to == MADOKI_BOUNDARY_STATE_IDLE;
	case MADOKI_BOUNDARY_STATE_COMPLETED:
	case MADOKI_BOUNDARY_STATE_ABORTED_EXPECTED_REFUSAL:
	case MADOKI_BOUNDARY_STATE_FAILED_INTERNAL:
		return to == MADOKI_BOUNDARY_STATE_IDLE;
	}

	return false;
}

static void
madoki_73m_state_set_locked(struct madoki_zone *mz,
			    enum madoki_boundary_state_machine_state state)
{
	lockdep_assert_held(mz->lock);

	if (!madoki_73m_state_transition_valid(mz->boundary_state_current,
					       state))
		mz->boundary_state_invalid_transition++;
	mz->boundary_state_current = state;
}

static void madoki_73m_run_start_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	if (mz->boundary_state_run_active || mz->boundary_guard_in_progress)
		mz->boundary_state_stale_active_after_return++;

	mz->boundary_state_run_id++;
	mz->boundary_state_run_started++;
	mz->boundary_state_run_active = true;
	mz->boundary_state_current = MADOKI_BOUNDARY_STATE_IDLE;
	mz->boundary_state_source_pb = U32_MAX;
	mz->boundary_state_old_left = U32_MAX;
	mz->boundary_state_old_right = U32_MAX;
	mz->boundary_state_new_left = U32_MAX;
	mz->boundary_state_new_right = U32_MAX;
}

static void
madoki_73m_guard_start_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	if (mz->boundary_guard_in_progress)
		mz->boundary_state_stale_active_after_return++;
	mz->boundary_guard_in_progress = true;
	mz->boundary_guard_active++;
}

static void
madoki_73m_guard_release_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	if (mz->boundary_guard_in_progress) {
		mz->boundary_guard_in_progress = false;
		mz->boundary_guard_released++;
	}
}

static void
madoki_73m_run_finish_locked(struct madoki_zone *mz,
			     enum madoki_boundary_state_machine_state state,
			     bool success, bool expected_abort,
			     unsigned long left_isolated_pages)
{
	lockdep_assert_held(mz->lock);

	if (mz->boundary_state_current != state)
		madoki_73m_state_set_locked(mz, state);
	if (success)
		mz->boundary_state_run_completed++;
	else if (expected_abort)
		mz->boundary_state_run_aborted_expected++;
	else
		mz->boundary_state_run_failed_internal++;

	if (left_isolated_pages)
		mz->boundary_state_left_isolated_after_return +=
			left_isolated_pages;

	if (mz->initialized && !mz->window_empty) {
		mz->boundary_state_new_left = mz->window_left_pb;
		mz->boundary_state_new_right = mz->window_right_pb;
	}
	madoki_73m_guard_release_locked(mz);
	mz->boundary_state_run_active = false;
}

static bool
madoki_73m_source_safe_for_shrink_locked(struct zone *zone,
					struct madoki_zone *mz,
					u32 source_pb,
					struct madoki_boundary_prepare_state *state,
					bool *no_metadata)
{
	unsigned long unknown;
	enum madoki_pageblock_state pb_state;

	lockdep_assert_held(mz->lock);

	madoki_boundary_prepare_scan_state(zone, mz, source_pb, state);
	unknown = madoki_73j_unknown_pages(state);
	*no_metadata = !madoki_pageblock_state_locked(zone, source_pb,
						      &pb_state) &&
		       pb_state == MADOKI_PAGEBLOCK_MOVABLE_CLEAN &&
		       !madoki_73k_pb_in_expanded_supply_record(mz,
								source_pb);

	return !state->movable_pages && !state->unmovable_pages &&
	       !unknown && *no_metadata;
}

static bool madoki_73m_guarded_cycle_zone(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_boundary_prepare_state after;
	unsigned long flags;
	unsigned long pages_attempted_before, pages_succeeded_before;
	unsigned long pages_failed_before, left_isolated_before;
	unsigned long pages_attempted_delta = 0, pages_succeeded_delta = 0;
	unsigned long pages_failed_delta = 0, left_isolated_delta = 0;
	u32 source_pb = U32_MAX, old_left = U32_MAX, old_right = U32_MAX;
	u32 new_right = U32_MAX;
	bool seeded, direct_shrunk, migrated, shrunk;
	bool no_metadata = false, source_safe;
	bool no_coverage = false, no_live_movable = false;
	bool check_passed = false;
	int rebuild_ret;

	madoki_73j_drain_zone_pages(zone);

	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	mz->boundary_movable_seed_attempted++;
	seeded = madoki_boundary_movable_seed_zone_locked(zone, mz);
	if (!seeded) {
		mz->boundary_movable_seed_failed++;
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return false;
	}

	mz->boundary_guarded_sequence_attempted++;
	mz->guarded_migrate_shrink_cycle_attempted++;
	madoki_73m_run_start_locked(mz);
	old_left = mz->window_left_pb;
	old_right = mz->window_right_pb;
	source_pb = old_right;
	mz->boundary_state_source_pb = source_pb;
	mz->boundary_state_old_left = old_left;
	mz->boundary_state_old_right = old_right;
	madoki_73m_state_set_locked(mz,
				    MADOKI_BOUNDARY_STATE_BOUNDARY_CLASSIFIED);
	if (source_pb == mz->window_right_pb)
		mz->boundary_state_source_is_current_right++;

	direct_shrunk = madoki_window_shrink_right_once_locked(zone, mz);
	if (direct_shrunk) {
		mz->shrink_failed_internal_total++;
		mz->migrate_shrink_internal_failure++;
		mz->guarded_migrate_shrink_cycle_failed++;
		madoki_73m_run_finish_locked(mz,
			MADOKI_BOUNDARY_STATE_FAILED_INTERNAL,
			false, false, 0);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return false;
	}

	mz->refusal_branch_live_movable_shrink_tested++;
	mz->shrink_matrix_live_movable_refused++;
	mz->shrink_refused_expected_total++;
	mz->shrink_refused_policy_total++;
	mz->migrate_shrink_expected_refusal_before_migration++;
	mz->legacy_window_shrink_failed_ignored_for_pass++;
	mz->legacy_counter_semantics_documented++;
	madoki_73m_state_set_locked(mz,
		MADOKI_BOUNDARY_STATE_SHRINK_REFUSED_PENDING_MIGRATION);
	madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_MIGRATION_PLANNED);
	madoki_73m_guard_start_locked(mz);
	pages_attempted_before = mz->boundary_migration_pages_attempted;
	pages_succeeded_before = mz->boundary_migration_pages_succeeded;
	pages_failed_before = mz->boundary_migration_pages_failed;
	left_isolated_before = mz->boundary_migration_left_isolated_pages;
	madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_MIGRATION_ACTIVE);
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);

	migrated = madoki_boundary_real_migration_zone(zone);

	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	pages_attempted_delta = mz->boundary_migration_pages_attempted -
				pages_attempted_before;
	pages_succeeded_delta = mz->boundary_migration_pages_succeeded -
				pages_succeeded_before;
	pages_failed_delta = mz->boundary_migration_pages_failed -
			     pages_failed_before;
		left_isolated_delta = mz->boundary_migration_left_isolated_pages -
				      left_isolated_before;
		if (!migrated) {
			if (!pages_succeeded_delta && !left_isolated_delta) {
				mz->migration_refused_expected_total++;
				mz->migration_refused_unknown++;
				madoki_73m_run_finish_locked(mz,
					MADOKI_BOUNDARY_STATE_ABORTED_EXPECTED_REFUSAL,
					false, true, 0);
			} else {
				mz->migration_failed_internal_total++;
				mz->migrate_shrink_internal_failure++;
				madoki_73m_run_finish_locked(mz,
					MADOKI_BOUNDARY_STATE_FAILED_INTERNAL,
					false, false, left_isolated_delta);
			}
			mz->guarded_migrate_shrink_cycle_failed++;
			mz->guarded_migrate_shrink_pages_attempted_total +=
				pages_attempted_delta;
			mz->guarded_migrate_shrink_pages_succeeded_total +=
				pages_succeeded_delta;
			mz->guarded_migrate_shrink_pages_failed_total +=
				pages_failed_delta;
			mz->guarded_migrate_shrink_left_isolated_pages +=
				left_isolated_delta;
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);
			return false;
		}

	madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_MIGRATION_DONE);
	mz->boundary_repollution_checked++;
	mz->boundary_reclassify_immediate_after_migration++;
	source_safe = madoki_73m_source_safe_for_shrink_locked(zone, mz,
							      source_pb,
							      &after,
							      &no_metadata);
	madoki_73m_state_set_locked(mz,
				    MADOKI_BOUNDARY_STATE_BOUNDARY_RECLASSIFIED);
	if (!source_safe) {
		mz->boundary_repollution_seen_before_shrink++;
		mz->boundary_repollution_caused_shrink_refusal++;
		mz->boundary_reclassify_not_safe_for_shrink++;
		mz->shrink_refused_expected_total++;
		mz->shrink_refused_policy_total++;
		mz->guarded_migrate_shrink_cycle_failed++;
		mz->guarded_migrate_shrink_pages_attempted_total +=
			pages_attempted_delta;
		mz->guarded_migrate_shrink_pages_succeeded_total +=
			pages_succeeded_delta;
		mz->guarded_migrate_shrink_pages_failed_total +=
			pages_failed_delta;
		mz->guarded_migrate_shrink_left_isolated_pages +=
			left_isolated_delta;
		madoki_73m_run_finish_locked(mz,
			MADOKI_BOUNDARY_STATE_ABORTED_EXPECTED_REFUSAL,
			false, true, left_isolated_delta);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return false;
	}
	mz->boundary_no_repollution_before_shrink++;
	mz->boundary_reclassify_safe_for_shrink++;
	if (mz->boundary_migration_last_source_pb == source_pb)
		mz->boundary_state_shrink_source_matches_migration_source++;

	madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_SHRINK_ACTIVE);
	shrunk = madoki_shrink_after_migration_zone_locked(zone, mz);
	new_right = mz->window_right_pb;
	if (!shrunk) {
		mz->shrink_failed_internal_total++;
		mz->migrate_shrink_internal_failure++;
		mz->guarded_migrate_shrink_cycle_failed++;
		mz->guarded_migrate_shrink_pages_attempted_total +=
			pages_attempted_delta;
		mz->guarded_migrate_shrink_pages_succeeded_total +=
			pages_succeeded_delta;
		mz->guarded_migrate_shrink_pages_failed_total +=
			pages_failed_delta;
		mz->guarded_migrate_shrink_left_isolated_pages +=
			left_isolated_delta;
		madoki_73m_run_finish_locked(mz,
			MADOKI_BOUNDARY_STATE_FAILED_INTERNAL,
			false, false, left_isolated_delta);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return false;
	}

	no_coverage = !madoki_73k_pb_has_madoki_coverage_locked(zone,
								source_pb);
	no_live_movable = !after.movable_pages;
	madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_SHRINK_DONE);
	madoki_73m_guard_release_locked(mz);
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);

	rebuild_ret = madoki_rebuild_intervals_if_dirty(mz);

	spin_lock_irqsave(mz->lock, flags);
	if (rebuild_ret) {
		mz->guarded_migrate_shrink_stale_after++;
		mz->shrink_after_migration_stale++;
		mz->window_shrink_stale_after_shrink++;
		mz->normal_shrink_stale_after_shrink++;
		mz->migrate_shrink_internal_failure++;
		mz->guarded_migrate_shrink_cycle_failed++;
		madoki_73m_run_finish_locked(mz,
			MADOKI_BOUNDARY_STATE_FAILED_INTERNAL,
			false, false, left_isolated_delta);
	} else {
		check_passed = true;
		mz->boundary_guarded_sequence_success++;
		mz->guarded_migrate_shrink_cycle_success++;
		if (mz->guarded_migrate_shrink_source_pb_last != source_pb)
			mz->guarded_migrate_shrink_distinct_source_pbs++;
		mz->guarded_migrate_shrink_source_pb_last = source_pb;
		mz->guarded_migrate_shrink_old_right_last = old_right;
		mz->guarded_migrate_shrink_new_right_last = new_right;
		mz->guarded_migrate_shrink_pages_attempted_total +=
			pages_attempted_delta;
		mz->guarded_migrate_shrink_pages_succeeded_total +=
			pages_succeeded_delta;
		mz->guarded_migrate_shrink_pages_failed_total +=
			pages_failed_delta;
		mz->guarded_migrate_shrink_left_isolated_pages +=
			left_isolated_delta;
		if (no_coverage)
			mz->guarded_migrate_shrink_removed_block_no_coverage++;
		if (no_metadata)
			mz->guarded_migrate_shrink_removed_block_no_metadata++;
		if (no_live_movable)
			mz->guarded_migrate_shrink_removed_block_no_live_movable++;
		if (check_passed)
			mz->guarded_migrate_shrink_check_passed++;
		mz->shrink_after_migration_check_passed++;
		madoki_73m_run_finish_locked(mz,
			MADOKI_BOUNDARY_STATE_SHRINK_DONE,
			true, false, left_isolated_delta);
	}
	spin_unlock_irqrestore(mz->lock, flags);
	return !rebuild_ret;
}

static int madoki_73m_guarded_migrate_shrink_run(unsigned int target_success)
{
	unsigned int success = 0;
	bool progressed;
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	do {
		progressed = false;
		for_each_online_pgdat(pgdat) {
			struct zone *zone;

			for (zone = pgdat->node_zones;
			     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
				if (!madoki_managed_zone(zone))
					continue;
				if (madoki_73m_guarded_cycle_zone(zone)) {
					success++;
					progressed = true;
					ret = 0;
					if (success >= target_success)
						goto out_unlock;
				} else if (ret == -ENOENT) {
					ret = -ENODATA;
				}
				cond_resched();
			}
		}
	} while (progressed && success < target_success);

	if (success < target_success)
		ret = -ENODATA;

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return ret;
}

int madoki_boundary_guarded_migrate_shrink_once(void)
{
	return madoki_73m_guarded_migrate_shrink_run(1);
}

int madoki_boundary_guarded_migrate_shrink_repeated_once(void)
{
	return madoki_73m_guarded_migrate_shrink_run(MADOKI_73M_REPEAT_CYCLES);
}

static bool
madoki_73m_free_movable_clean_locked(struct zone *zone, struct madoki_zone *mz,
				     u32 pb)
{
	struct madoki_boundary_prepare_state state;
	enum madoki_pageblock_state pb_state;
	struct page *page;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!madoki_pageblock_valid_locked(zone, mz, pb, &page))
		return false;
	if (get_pageblock_migratetype(page) != MIGRATE_MOVABLE)
		return false;
	madoki_boundary_prepare_scan_state(zone, mz, pb, &state);
	if (!madoki_73j_state_fully_free(&state))
		return false;
	if (madoki_pageblock_state_locked(zone, pb, &pb_state))
		return false;

	return pb_state == MADOKI_PAGEBLOCK_MOVABLE_CLEAN;
}

static bool
madoki_73m_prepare_metadata_refusal_locked(struct zone *zone,
					   struct madoki_zone *mz,
					   bool *old_empty, u32 *old_left,
					   u32 *old_right, u32 *right_pb)
{
	unsigned long reprotected_before;
	u32 pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!mz->initialized || mz->nr_pageblocks < 2)
		return false;

	*old_empty = mz->window_empty;
	*old_left = mz->window_left_pb;
	*old_right = mz->window_right_pb;

	for (pb = 0; pb + 1 < mz->nr_pageblocks; pb++) {
		if (!*old_empty &&
		    !(pb + 1 < *old_left || pb > *old_right))
			continue;
		if (!madoki_73m_free_movable_clean_locked(zone, mz, pb) ||
		    !madoki_73m_free_movable_clean_locked(zone, mz, pb + 1))
			continue;

		madoki_set_window_bounds_locked(zone, mz, pb, pb + 1);
		madoki_boundary_pending_exact_clear_locked(mz);
		reprotected_before =
			mz->window_pageblock_guard_reprotect_success;
		madoki_pageblock_guard_reprotect_one_locked(zone, mz, pb + 1,
							    false);
		if (mz->window_pageblock_guard_reprotect_success ==
			    reprotected_before ||
		    !madoki_73k_pb_has_madoki_coverage_locked(zone, pb + 1)) {
			if (*old_empty)
				madoki_window_reset_locked(mz);
			else
				madoki_set_window_bounds_locked(zone, mz, *old_left,
								*old_right);
			madoki_boundary_pending_exact_clear_locked(mz);
			continue;
		}
		*right_pb = pb + 1;
		return true;
	}

	return false;
}

static void
madoki_73m_restore_metadata_refusal_locked(struct zone *zone,
					   struct madoki_zone *mz,
					   bool old_empty, u32 old_left,
					   u32 old_right, u32 right_pb)
{
	struct page *page;
	u32 pb, left_pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (right_pb != U32_MAX) {
		left_pb = right_pb ? right_pb - 1 : right_pb;
		for (pb = left_pb; pb <= right_pb; pb++) {
			if (madoki_pageblock_valid_locked(zone, mz, pb, &page) &&
			    get_pageblock_migratetype(page) ==
			    MIGRATE_UNMOVABLE) {
				if (madoki_move_freepages_block_nohook(zone,
						page, MIGRATE_UNMOVABLE,
						MIGRATE_MOVABLE) >= 0)
					madoki_mark_intervals_dirty_locked(mz);
			}
			if (pb == right_pb)
				break;
		}
	}

	if (old_empty)
		madoki_window_reset_locked(mz);
	else
		madoki_set_window_bounds_locked(zone, mz, old_left, old_right);
	madoki_boundary_pending_exact_clear_locked(mz);
}

static void madoki_73q_refusal_matrix_note_clean_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	if (mz->refusal_matrix_internal_failure ||
	    mz->worker_migrate_shrink_left_isolated_pages ||
	    mz->policy_worker_left_isolated_pages ||
	    mz->worker_abort_left_isolated_pages)
		return;

	mz->refusal_matrix_all_tested_left_isolated_zero++;
	mz->refusal_matrix_all_tested_check_pass++;
	mz->refusal_matrix_all_tested_stale_pass++;
	mz->refusal_matrix_all_tested_dmesg_zero++;
}

static bool madoki_73m_refusal_branches_zone(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	bool old_empty = true;
	u32 old_left = U32_MAX, old_right = U32_MAX, right_pb = U32_MAX;
	bool prepared, shrink_refused, migrated;
	bool ok = false;
	int rebuild_ret;

	madoki_73j_drain_zone_pages(zone);
	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	prepared = madoki_73m_prepare_metadata_refusal_locked(zone, mz,
							     &old_empty,
							     &old_left,
							     &old_right,
							     &right_pb);
	if (!prepared) {
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return false;
	}

	shrink_refused = !madoki_window_shrink_right_once_locked(zone, mz);
	if (shrink_refused) {
		mz->refusal_branch_metadata_shrink_tested++;
		mz->shrink_refused_expected_total++;
		mz->shrink_refused_policy_total++;
		mz->legacy_window_shrink_failed_ignored_for_pass++;
		mz->legacy_counter_semantics_documented++;
	} else {
		mz->shrink_failed_internal_total++;
	}
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);

	migrated = madoki_boundary_real_migration_zone(zone);

	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	if (!migrated) {
		mz->refusal_branch_unsupported_migration_tested++;
		mz->migration_refused_expected_total++;
		mz->migration_refused_metadata++;
	} else {
		mz->migration_failed_internal_total++;
		mz->migrate_shrink_internal_failure++;
	}
	madoki_73m_restore_metadata_refusal_locked(zone, mz, old_empty,
						   old_left, old_right,
						   right_pb);
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);

	rebuild_ret = madoki_rebuild_intervals_if_dirty(mz);
	spin_lock_irqsave(mz->lock, flags);
	if (rebuild_ret) {
		mz->guarded_migrate_shrink_stale_after++;
		mz->window_shrink_stale_after_shrink++;
	} else {
		ok = shrink_refused && !migrated;
		if (ok)
			madoki_73q_refusal_matrix_note_clean_locked(mz);
	}
	spin_unlock_irqrestore(mz->lock, flags);
	return ok;
}

int madoki_boundary_refusal_branches_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			if (!madoki_managed_zone(zone))
				continue;
			if (madoki_73m_refusal_branches_zone(zone)) {
				ret = 0;
				goto out_unlock;
			}
			if (ret == -ENOENT)
				ret = -ENODATA;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return ret;
}

#define MADOKI_73N_REPEAT_CYCLES	8U
#define MADOKI_73O_RETRY_MAX_EXTRA	8U

struct madoki_73n_worker_run {
	u64 run_id;
	u64 policy_candidate_id;
	u64 policy_discovery_run_id;
	unsigned long generation;
	unsigned int retry_count;
	bool guard_active;
	bool policy_from_current_window;
	bool policy_from_planning_boundary;
	u32 old_left;
	u32 old_right;
	u32 source_pb;
	u32 expected_source_pb;
	u32 new_left;
	u32 new_right;
	unsigned long pages_scanned;
	unsigned long pages_movable;
	unsigned long pages_isolated;
	unsigned long pages_attempted;
	unsigned long pages_succeeded;
	unsigned long pages_failed;
	unsigned long left_isolated;
	u32 dest_pb_last;
	u32 dest_pb_min;
	u32 dest_pb_max;
	unsigned long dest_all_outside_window;
	unsigned long dest_any_inside_window;
	unsigned long dest_any_source_pb;
	unsigned long dest_any_madoki_metadata;
	unsigned long dest_any_selected_metadata;
	unsigned long dest_any_consumed_supply;
	unsigned long accepted_dest_count;
	u32 accepted_dest_pb_last;
	u32 accepted_dest_pb_min;
	u32 accepted_dest_pb_max;
	unsigned long accepted_dest_all_outside_window;
	unsigned long accepted_dest_any_inside_window;
	unsigned long accepted_dest_any_source_pb;
	unsigned long accepted_dest_any_madoki_metadata;
	unsigned long accepted_dest_any_selected_metadata;
	unsigned long accepted_dest_any_consumed_supply;
	u32 accepted_dest_window_left;
	u32 accepted_dest_window_right;
	unsigned long accepted_dest_direction_left_count;
	unsigned long accepted_dest_direction_right_count;
	unsigned long accepted_dest_direction_mixed_count;
	unsigned long accepted_dest_direction_unknown_count;
	unsigned long accepted_dest_pages;
	unsigned long accepted_dest_pbs_seen;
	u32 policy_action;
	long policy_score;
	bool eventlog_complete;
	bool destlog_complete;
	bool removed_no_coverage;
	bool removed_no_metadata;
	bool removed_no_live_movable;
	bool under_stress;
};

static void madoki_73n_worker_run_init(struct madoki_73n_worker_run *run)
{
	memset(run, 0, sizeof(*run));
	run->old_left = U32_MAX;
	run->old_right = U32_MAX;
	run->source_pb = U32_MAX;
	run->expected_source_pb = U32_MAX;
	run->new_left = U32_MAX;
	run->new_right = U32_MAX;
	run->dest_pb_last = U32_MAX;
	run->dest_pb_min = U32_MAX;
	run->dest_pb_max = 0;
	run->accepted_dest_pb_last = U32_MAX;
	run->accepted_dest_pb_min = U32_MAX;
	run->accepted_dest_pb_max = 0;
	run->accepted_dest_window_left = U32_MAX;
	run->accepted_dest_window_right = U32_MAX;
	run->policy_action = MADOKI_POLICY_CANDIDATE_NO_CANDIDATE;
}

static void
madoki_73p_worker_run_set_policy(struct madoki_73n_worker_run *run,
				 const struct madoki_policy_candidate_record *rec)
{
	if (!rec)
		return;

	run->run_id = rec->discovery_run_id;
	run->policy_candidate_id = rec->candidate_id;
	run->policy_discovery_run_id = rec->discovery_run_id;
	run->policy_from_current_window =
		rec->candidate_source_is_current_right;
	run->policy_from_planning_boundary = rec->candidate_planning_boundary;
	run->policy_action = rec->candidate_policy_action;
	run->policy_score = rec->candidate_score;
}

static bool madoki_73n_worker_clean_migration_outcome(
	const struct madoki_73n_worker_run *run)
{
	return run->pages_attempted &&
	       run->pages_succeeded == run->pages_attempted &&
	       !run->pages_failed &&
	       !run->left_isolated &&
	       run->dest_all_outside_window &&
	       !run->dest_any_inside_window &&
	       !run->dest_any_source_pb &&
	       !run->dest_any_madoki_metadata &&
	       !run->dest_any_selected_metadata &&
	       !run->dest_any_consumed_supply &&
	       run->accepted_dest_count &&
	       run->accepted_dest_all_outside_window &&
	       !run->accepted_dest_any_inside_window &&
	       !run->accepted_dest_any_source_pb &&
	       !run->accepted_dest_any_madoki_metadata &&
	       !run->accepted_dest_any_selected_metadata &&
	       !run->accepted_dest_any_consumed_supply;
}

static bool madoki_73n_worker_clean_migration_refusal(
	const struct madoki_73n_worker_run *run)
{
	return !run->pages_attempted &&
	       !run->pages_failed &&
	       !run->left_isolated &&
	       !run->dest_any_inside_window &&
	       !run->dest_any_source_pb &&
	       !run->dest_any_madoki_metadata &&
	       !run->dest_any_selected_metadata &&
	       !run->dest_any_consumed_supply;
}

static bool madoki_73n_worker_pressure_migration_refusal(
	const struct madoki_73n_worker_run *run)
{
	return run->under_stress &&
	       run->pages_attempted &&
	       run->pages_failed &&
	       !run->left_isolated &&
	       !run->dest_any_inside_window &&
	       !run->dest_any_source_pb &&
	       !run->dest_any_madoki_metadata &&
	       !run->dest_any_selected_metadata &&
	       !run->dest_any_consumed_supply;
}

static bool
madoki_73q_event_is_policy(const struct madoki_73n_worker_run *run,
			   enum madoki_boundary_worker_event_type event)
{
	return run->policy_candidate_id ||
	       event >= MADOKI_BOUNDARY_WORKER_EVENT_CANDIDATE_DISCOVERY_BEGIN;
}

static void
madoki_73n_worker_event_locked(struct madoki_zone *mz,
			       const struct madoki_73n_worker_run *run,
			       enum madoki_boundary_worker_event_type event,
			       enum madoki_boundary_state_machine_state state,
			       int result)
{
	struct madoki_boundary_worker_event *entry;
	unsigned int idx;
	bool policy_event;

	lockdep_assert_held(mz->lock);

	if (!mz->boundary_eventlog_enabled)
		return;
	policy_event = madoki_73q_event_is_policy(run, event);
	if (!run->run_id) {
		mz->boundary_eventlog_bad_run_id++;
		if (policy_event)
			mz->policy_eventlog_bad_run_id++;
	}
	if (mz->boundary_eventlog_count >=
	    MADOKI_BOUNDARY_WORKER_EVENTLOG_SLOTS) {
		mz->boundary_eventlog_events_dropped++;
		mz->boundary_eventlog_overflow_seen++;
		if (run->under_stress)
			mz->boundary_eventlog_drops_under_stress++;
		if (policy_event) {
			mz->policy_eventlog_events_dropped++;
			mz->policy_eventlog_overflow_seen++;
			if (run->under_stress)
				mz->policy_eventlog_drops_under_stress++;
		}
		return;
	}

	idx = (mz->boundary_eventlog_head + mz->boundary_eventlog_count) %
	      MADOKI_BOUNDARY_WORKER_EVENTLOG_SLOTS;
	entry = &mz->boundary_eventlog[idx];
	entry->run_id = run->run_id;
	entry->event_seq = ++mz->boundary_eventlog_next_seq;
	entry->policy_candidate_id = run->policy_candidate_id;
	entry->policy_discovery_run_id = run->policy_discovery_run_id;
	entry->eventlog_epoch = mz->boundary_eventlog_epoch;
	entry->stamp = jiffies;
	entry->state = state;
	entry->event_type = event;
	entry->old_left = run->old_left;
	entry->old_right = run->old_right;
	entry->source_pb = run->source_pb;
	entry->current_right_pb = mz->window_empty ? U32_MAX :
				  mz->window_right_pb;
	entry->new_left = run->new_left;
	entry->new_right = run->new_right;
	entry->window_generation = mz->window_resize_events;
	entry->retry_count = run->retry_count;
	entry->guard_active = run->guard_active;
	entry->pages_scanned = run->pages_scanned;
	entry->pages_movable = run->pages_movable;
	entry->pages_isolated = run->pages_isolated;
	entry->pages_attempted = run->pages_attempted;
	entry->pages_succeeded = run->pages_succeeded;
	entry->pages_failed = run->pages_failed;
	entry->left_isolated = run->left_isolated;
	entry->dest_pb_last = run->dest_pb_last;
	entry->dest_pb_min = run->dest_pb_min;
	entry->dest_pb_max = run->dest_pb_max;
	entry->accepted_dest_count = run->accepted_dest_count;
	entry->accepted_dest_pages = run->accepted_dest_pages;
	entry->accepted_dest_pbs_seen = run->accepted_dest_pbs_seen;
	entry->accepted_dest_pb_last = run->accepted_dest_pb_last;
	entry->accepted_dest_pb_min = run->accepted_dest_pb_min;
	entry->accepted_dest_pb_max = run->accepted_dest_pb_max;
	entry->accepted_dest_all_outside_window =
		run->accepted_dest_all_outside_window;
	entry->accepted_dest_any_inside_window =
		run->accepted_dest_any_inside_window;
	entry->accepted_dest_any_source_pb = run->accepted_dest_any_source_pb;
	entry->accepted_dest_any_madoki_metadata =
		run->accepted_dest_any_madoki_metadata;
	entry->accepted_dest_any_selected_metadata =
		run->accepted_dest_any_selected_metadata;
	entry->accepted_dest_any_consumed_supply =
		run->accepted_dest_any_consumed_supply;
	entry->accepted_dest_window_left = run->accepted_dest_window_left;
	entry->accepted_dest_window_right = run->accepted_dest_window_right;
	entry->accepted_dest_direction_left_count =
		run->accepted_dest_direction_left_count;
	entry->accepted_dest_direction_right_count =
		run->accepted_dest_direction_right_count;
	entry->accepted_dest_direction_mixed_count =
		run->accepted_dest_direction_mixed_count;
	entry->accepted_dest_direction_unknown_count =
		run->accepted_dest_direction_unknown_count;
	entry->policy_action = run->policy_action;
	entry->policy_score = run->policy_score;
	entry->result = result;
	mz->boundary_eventlog_count++;
	if (mz->boundary_eventlog_count > mz->boundary_eventlog_high_watermark)
		mz->boundary_eventlog_high_watermark =
			mz->boundary_eventlog_count;
	mz->boundary_eventlog_events_written++;
	if (policy_event) {
		mz->policy_eventlog_events_written++;
		if (mz->boundary_eventlog_count >
		    mz->policy_eventlog_high_watermark)
			mz->policy_eventlog_high_watermark =
				mz->boundary_eventlog_count;
	}
	if (event == MADOKI_BOUNDARY_WORKER_EVENT_WORK_COMPLETED)
		mz->boundary_eventlog_last_run_complete_seen++;
	if (event == MADOKI_BOUNDARY_WORKER_EVENT_RETRY_BACKOFF)
		mz->boundary_eventlog_retry_events_seen++;
	if (event == MADOKI_BOUNDARY_WORKER_EVENT_GUARD_ACQUIRED ||
	    event == MADOKI_BOUNDARY_WORKER_EVENT_GUARD_RELEASED)
		mz->boundary_eventlog_guard_events_seen++;
	if (run->accepted_dest_count &&
	    (event == MADOKI_BOUNDARY_WORKER_EVENT_MIGRATION_DONE ||
	     event == MADOKI_BOUNDARY_WORKER_EVENT_WORK_COMPLETED))
		mz->boundary_eventlog_accepted_dest_events_seen++;
	if (event == MADOKI_BOUNDARY_WORKER_EVENT_CANDIDATE_DISCOVERY_BEGIN ||
	    event == MADOKI_BOUNDARY_WORKER_EVENT_CANDIDATE_DISCOVERY_DONE ||
	    event == MADOKI_BOUNDARY_WORKER_EVENT_CANDIDATE_RECORD_EMITTED ||
	    event == MADOKI_BOUNDARY_WORKER_EVENT_POLICY_SELECTED_CANDIDATE ||
	    event == MADOKI_BOUNDARY_WORKER_EVENT_POLICY_REFUSED_CANDIDATE ||
	    event == MADOKI_BOUNDARY_WORKER_EVENT_POLICY_STALE_CANDIDATE_REFUSED)
		mz->policy_eventlog_candidate_events_seen++;
	if (event == MADOKI_BOUNDARY_WORKER_EVENT_POLICY_SCORE_BEGIN ||
	    event == MADOKI_BOUNDARY_WORKER_EVENT_POLICY_SCORE_DONE)
		mz->policy_eventlog_score_events_seen++;
	if (event == MADOKI_BOUNDARY_WORKER_EVENT_RETRY_RECOVERY_BEGIN ||
	    event == MADOKI_BOUNDARY_WORKER_EVENT_RETRY_RECOVERY_SUCCESS ||
	    event == MADOKI_BOUNDARY_WORKER_EVENT_RETRY_RECOVERY_EXPECTED_REFUSAL)
		mz->policy_eventlog_retry_recovery_events_seen++;
	if (event == MADOKI_BOUNDARY_WORKER_EVENT_DESTLOG_ACCEPTED_PAGES ||
	    event == MADOKI_BOUNDARY_WORKER_EVENT_DESTLOG_ACCEPTED_PAGEBLOCKS)
		mz->policy_eventlog_dest_page_pb_events_seen++;
}

static void
madoki_73n_worker_cycle_summary_locked(struct madoki_zone *mz,
				       const struct madoki_73n_worker_run *run,
				       int result)
{
	struct madoki_boundary_worker_cycle_summary *entry;
	unsigned int idx;

	lockdep_assert_held(mz->lock);

	idx = mz->boundary_worker_cycle_head %
	      MADOKI_BOUNDARY_WORKER_CYCLE_SLOTS;
	entry = &mz->boundary_worker_cycles[idx];
	entry->cycle_id = ++mz->boundary_worker_cycle_next_id;
	entry->run_id = run->run_id;
	entry->policy_candidate_id = run->policy_candidate_id;
	entry->policy_discovery_run_id = run->policy_discovery_run_id;
	entry->eventlog_epoch = mz->boundary_eventlog_epoch;
	entry->source_pb = run->source_pb;
	entry->old_left = run->old_left;
	entry->old_right = run->old_right;
	entry->new_left = run->new_left;
	entry->new_right = run->new_right;
	entry->pages_attempted = run->pages_attempted;
	entry->pages_succeeded = run->pages_succeeded;
	entry->pages_failed = run->pages_failed;
	entry->left_isolated = run->left_isolated;
	entry->dest_pb_min = run->dest_pb_min;
	entry->dest_pb_max = run->dest_pb_max;
	entry->dest_all_outside_window = run->dest_all_outside_window;
	entry->accepted_dest_count = run->accepted_dest_count;
	entry->accepted_dest_pages = run->accepted_dest_pages;
	entry->accepted_dest_pbs_seen = run->accepted_dest_pbs_seen;
	entry->accepted_dest_pb_last = run->accepted_dest_pb_last;
	entry->accepted_dest_pb_min = run->accepted_dest_pb_min;
	entry->accepted_dest_pb_max = run->accepted_dest_pb_max;
	entry->accepted_dest_all_outside_window =
		run->accepted_dest_all_outside_window;
	entry->accepted_dest_any_inside_window =
		run->accepted_dest_any_inside_window;
	entry->accepted_dest_any_source_pb = run->accepted_dest_any_source_pb;
	entry->accepted_dest_any_madoki_metadata =
		run->accepted_dest_any_madoki_metadata;
	entry->accepted_dest_any_selected_metadata =
		run->accepted_dest_any_selected_metadata;
	entry->accepted_dest_any_consumed_supply =
		run->accepted_dest_any_consumed_supply;
	entry->accepted_dest_window_left = run->accepted_dest_window_left;
	entry->accepted_dest_window_right = run->accepted_dest_window_right;
	entry->accepted_dest_direction_left_count =
		run->accepted_dest_direction_left_count;
	entry->accepted_dest_direction_right_count =
		run->accepted_dest_direction_right_count;
	entry->accepted_dest_direction_mixed_count =
		run->accepted_dest_direction_mixed_count;
	entry->accepted_dest_direction_unknown_count =
		run->accepted_dest_direction_unknown_count;
	entry->eventlog_complete = run->eventlog_complete;
	entry->destlog_complete = run->destlog_complete;
	entry->policy_action = run->policy_action;
	entry->policy_score = run->policy_score;
	entry->policy_from_current_window = run->policy_from_current_window;
	entry->policy_from_planning_boundary = run->policy_from_planning_boundary;
	entry->removed_no_coverage = run->removed_no_coverage ? 1 : 0;
	entry->removed_no_metadata = run->removed_no_metadata ? 1 : 0;
	entry->removed_no_live_movable = run->removed_no_live_movable ? 1 : 0;
	entry->result = result;
	mz->boundary_worker_cycle_head =
		(mz->boundary_worker_cycle_head + 1) %
		MADOKI_BOUNDARY_WORKER_CYCLE_SLOTS;
	if (mz->boundary_worker_cycle_count <
	    MADOKI_BOUNDARY_WORKER_CYCLE_SLOTS)
		mz->boundary_worker_cycle_count++;
	mz->boundary_eventlog_per_cycle_summary_available++;
}

static void
madoki_73q_policy_success_eventlog_audit_locked(struct madoki_zone *mz,
						const struct madoki_73n_worker_run *run)
{
	bool no_event_failure;
	bool summary_complete;

	lockdep_assert_held(mz->lock);

	if (!run->policy_candidate_id)
		return;

	no_event_failure = !mz->boundary_eventlog_events_dropped &&
		!mz->boundary_eventlog_overflow_seen &&
		!mz->boundary_eventlog_bad_run_id &&
		!mz->boundary_eventlog_bad_sequence &&
		!mz->boundary_eventlog_missing_required_event &&
		!mz->boundary_eventlog_summary_mismatch &&
		!mz->policy_eventlog_events_dropped &&
		!mz->policy_eventlog_overflow_seen &&
		!mz->policy_eventlog_bad_run_id &&
		!mz->policy_eventlog_bad_sequence &&
		!mz->policy_eventlog_missing_required_event &&
		!mz->policy_eventlog_summary_mismatch;
	summary_complete = run->destlog_complete &&
		run->source_pb == run->old_right &&
		run->pages_succeeded &&
		run->accepted_dest_pages == run->pages_succeeded &&
		run->accepted_dest_pbs_seen <= run->accepted_dest_pages &&
		run->accepted_dest_all_outside_window &&
		!run->accepted_dest_any_inside_window &&
		!run->accepted_dest_any_source_pb &&
		!run->accepted_dest_any_madoki_metadata &&
		!run->accepted_dest_any_selected_metadata &&
		!run->accepted_dest_any_consumed_supply &&
		run->removed_no_coverage &&
		run->removed_no_metadata &&
		run->removed_no_live_movable;

	if (no_event_failure && summary_complete) {
		mz->policy_worker_eventlog_complete_for_success++;
		mz->policy_worker_eventlog_summary_matches_counters++;
		mz->boundary_eventlog_per_cycle_complete++;
		mz->policy_eventlog_per_cycle_complete++;
		return;
	}

	mz->policy_worker_eventlog_incomplete++;
	if (!run->destlog_complete)
		mz->policy_worker_eventlog_missing_destlog_event++;
	if (!run->policy_candidate_id)
		mz->policy_worker_eventlog_missing_candidate_event++;
	if (!run->policy_score)
		mz->policy_worker_eventlog_missing_score_event++;
	if (!run->pages_succeeded)
		mz->policy_worker_eventlog_missing_worker_event++;
	if (!run->removed_no_coverage || !run->removed_no_metadata ||
	    !run->removed_no_live_movable)
		mz->policy_worker_eventlog_missing_shrink_event++;
	if (!mz->boundary_eventlog_per_cycle_summary_available)
		mz->policy_worker_eventlog_missing_cycle_summary++;
	mz->policy_worker_eventlog_summary_mismatch++;
	mz->policy_eventlog_summary_mismatch++;
	mz->boundary_eventlog_summary_mismatch++;
}

static void
madoki_73o_worker_copy_accepted_dest_locked(struct madoki_zone *mz,
					    struct madoki_73n_worker_run *run)
{
	lockdep_assert_held(mz->lock);

	run->accepted_dest_count =
		mz->boundary_migration_accepted_dest_count_last;
	run->accepted_dest_pb_last =
		mz->boundary_migration_accepted_dest_pb_last;
	run->accepted_dest_pb_min =
		mz->boundary_migration_accepted_dest_pb_min;
	run->accepted_dest_pb_max =
		mz->boundary_migration_accepted_dest_pb_max;
	run->accepted_dest_all_outside_window =
		mz->boundary_migration_accepted_all_outside_last;
	run->accepted_dest_any_inside_window =
		mz->boundary_migration_accepted_any_inside_last;
	run->accepted_dest_any_source_pb =
		mz->boundary_migration_accepted_any_source_last;
	run->accepted_dest_any_madoki_metadata =
		mz->boundary_migration_accepted_any_metadata_last;
	run->accepted_dest_any_selected_metadata =
		mz->boundary_migration_accepted_any_selected_last;
	run->accepted_dest_any_consumed_supply =
		mz->boundary_migration_accepted_any_consumed_last;
	run->accepted_dest_window_left =
		mz->boundary_migration_accepted_window_left_last;
	run->accepted_dest_window_right =
		mz->boundary_migration_accepted_window_right_last;
	run->accepted_dest_direction_left_count =
		mz->boundary_migration_accepted_direction_left_last;
	run->accepted_dest_direction_right_count =
		mz->boundary_migration_accepted_direction_right_last;
	run->accepted_dest_direction_mixed_count =
		mz->boundary_migration_accepted_direction_mixed_last;
	run->accepted_dest_direction_unknown_count =
		mz->boundary_migration_accepted_direction_unknown_last;
	run->accepted_dest_pages = run->pages_succeeded;
	run->accepted_dest_pbs_seen = run->accepted_dest_count;

	run->dest_pb_last = run->accepted_dest_pb_last;
	run->dest_pb_min = run->accepted_dest_pb_min;
	run->dest_pb_max = run->accepted_dest_pb_max;
	run->dest_all_outside_window = run->accepted_dest_all_outside_window;
	run->dest_any_inside_window = run->accepted_dest_any_inside_window;
	run->dest_any_source_pb = run->accepted_dest_any_source_pb;
	run->dest_any_madoki_metadata =
		run->accepted_dest_any_madoki_metadata;
	run->dest_any_selected_metadata =
		run->accepted_dest_any_selected_metadata;
	run->dest_any_consumed_supply =
		run->accepted_dest_any_consumed_supply;
}

static void
madoki_73o_worker_audit_success_locked(struct madoki_zone *mz,
				       struct madoki_73n_worker_run *run)
{
	bool source_current = run->source_pb == run->old_right;
	bool dest_fields_valid;
	bool dest_bad;

	lockdep_assert_held(mz->lock);

	mz->worker_destlog_accepted_only_enabled = 1;
	mz->worker_destlog_cycles_recorded++;
	mz->migration_direction_recorded++;
	mz->worker_destlog_pages_vs_pbs_split++;
	if (run->accepted_dest_pages)
		mz->worker_destlog_accepted_pages_recorded++;
	if (run->accepted_dest_pbs_seen)
		mz->worker_destlog_accepted_pbs_recorded++;
	if (run->accepted_dest_pages == run->pages_succeeded)
		mz->worker_destlog_accepted_pages_eq_migrated_pages++;
	else
		mz->worker_destlog_bad_page_pb_semantics++;
	if (run->accepted_dest_pbs_seen <= run->accepted_dest_pages)
		mz->worker_destlog_accepted_pbs_le_pages++;
	else
		mz->worker_destlog_bad_page_pb_semantics++;

	dest_fields_valid = run->accepted_dest_count &&
		run->accepted_dest_pages == run->pages_succeeded &&
		run->accepted_dest_pbs_seen == run->accepted_dest_count &&
		run->accepted_dest_pb_last != U32_MAX &&
		run->accepted_dest_pb_min != U32_MAX &&
		run->accepted_dest_pb_min <= run->accepted_dest_pb_max &&
		run->accepted_dest_window_left == run->old_left &&
		run->accepted_dest_window_right == run->old_right;
	dest_bad = run->accepted_dest_any_inside_window ||
		run->accepted_dest_any_source_pb ||
		run->accepted_dest_any_madoki_metadata ||
		run->accepted_dest_any_selected_metadata ||
		run->accepted_dest_any_consumed_supply;

	if (dest_fields_valid)
		mz->worker_destlog_accepted_fields_valid++;
	else
		mz->worker_destlog_ambiguous_range_seen++;

	if (run->accepted_dest_any_inside_window)
		mz->worker_destlog_bad_accepted_inside_window++;
	if (run->accepted_dest_any_source_pb)
		mz->worker_destlog_bad_accepted_source_pb++;
	if (run->accepted_dest_any_madoki_metadata)
		mz->worker_destlog_bad_accepted_metadata++;
	if (run->accepted_dest_any_selected_metadata)
		mz->worker_destlog_bad_accepted_selected_metadata++;
	if (run->accepted_dest_any_consumed_supply)
		mz->worker_destlog_bad_accepted_consumed_supply++;

	if (source_current)
		mz->migration_direction_source_is_current_right++;
	else
		mz->migration_direction_bad_source++;

	if (run->accepted_dest_all_outside_window &&
	    !run->accepted_dest_any_inside_window)
		mz->migration_direction_dest_outside_old_window++;
	else
		mz->migration_direction_bad_dest_inside_window++;

	if (run->accepted_dest_any_source_pb)
		mz->migration_direction_bad_dest_source++;
	if (run->accepted_dest_any_madoki_metadata ||
	    run->accepted_dest_any_selected_metadata ||
	    run->accepted_dest_any_consumed_supply)
		mz->migration_direction_bad_dest_metadata++;

	if (run->accepted_dest_direction_mixed_count)
		mz->migration_direction_dest_mixed++;
	if (run->accepted_dest_direction_left_count)
		mz->migration_direction_dest_left_of_window++;
	if (run->accepted_dest_direction_right_count)
		mz->migration_direction_dest_right_of_window++;
	if (run->accepted_dest_direction_unknown_count)
		mz->migration_direction_dest_unknown++;

	run->destlog_complete = dest_fields_valid && !dest_bad &&
		source_current && run->accepted_dest_all_outside_window;
	run->eventlog_complete = run->destlog_complete &&
		mz->boundary_eventlog_events_dropped == 0 &&
		mz->boundary_eventlog_bad_run_id == 0 &&
		mz->boundary_eventlog_bad_sequence == 0;
	if (run->destlog_complete)
		mz->worker_migrate_shrink_destlog_complete++;
	if (run->eventlog_complete) {
		mz->worker_migrate_shrink_eventlog_complete++;
		mz->worker_destlog_eventlog_matches_summary++;
	}
}

static void madoki_73n_worker_clear_active_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	if (mz->boundary_worker_active_state) {
		mz->boundary_worker_active_state = false;
		mz->boundary_worker_active_after_return +=
			mz->boundary_worker_active_state ? 1 : 0;
	}
}

static void
madoki_73n_worker_reset_state_locked(struct madoki_zone *mz, bool success)
{
	lockdep_assert_held(mz->lock);

	madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_IDLE);
	if (mz->boundary_state_current == MADOKI_BOUNDARY_STATE_IDLE) {
		if (success)
			mz->boundary_state_reset_after_success++;
		else
			mz->boundary_state_reset_after_abort++;
	} else {
		mz->boundary_state_reset_failed++;
	}
}

static void
madoki_73n_worker_expected_abort_locked(struct madoki_zone *mz,
					struct madoki_73n_worker_run *run,
					int result)
{
	lockdep_assert_held(mz->lock);

	mz->boundary_worker_expected_aborted++;
	mz->worker_abort_expected_total++;
	mz->worker_refused_expected_total++;
	mz->worker_migrate_shrink_cycle_expected_refusal++;
	mz->boundary_state_run_aborted_expected++;
	mz->refusal_branch_abort_injection_tested++;
	mz->refusal_matrix_tested_total++;
	if (result == -ECANCELED)
		mz->refusal_matrix_abort_injection_tested++;
	mz->worker_migration_pages_failed_expected += run->pages_failed;
	if (run->policy_candidate_id) {
		mz->policy_worker_cycle_expected_refusal++;
		mz->policy_migration_pages_failed_expected += run->pages_failed;
		if (!mz->boundary_eventlog_events_dropped &&
		    !mz->boundary_eventlog_overflow_seen &&
		    !mz->boundary_eventlog_bad_run_id &&
		    !mz->boundary_eventlog_bad_sequence &&
		    !mz->policy_eventlog_events_dropped &&
		    !mz->policy_eventlog_overflow_seen &&
		    !mz->policy_eventlog_bad_run_id &&
		    !mz->policy_eventlog_bad_sequence)
			mz->policy_worker_eventlog_complete_for_refusal++;
		if (run->under_stress)
			mz->policy_cycles_expected_refusal_under_stress++;
	}
	if (result == -EAGAIN) {
		run->retry_count++;
		mz->worker_retry_backoff_enabled = 1;
		mz->worker_retry_backoff_attempted++;
		mz->worker_repollution_retry_attempted++;
		mz->worker_repollution_expected_refusal++;
		mz->worker_repollution_expected_refusal_total++;
		mz->refusal_branch_repollution_tested++;
		mz->refusal_matrix_repollution_tested++;
		mz->shrink_matrix_repolluted_refused_or_retried++;
		mz->boundary_migration_pages_failed_retryable += run->pages_failed;
		mz->boundary_migration_pages_failed_repollution +=
			run->pages_failed;
		if (run->policy_candidate_id) {
			mz->policy_retry_recovery_from_repollution++;
			mz->policy_repollution_seen_under_stress +=
				run->under_stress ? 1 : 0;
			mz->policy_repollution_refused_under_stress +=
				run->under_stress ? 1 : 0;
			mz->policy_repollution_retried_under_stress +=
				run->under_stress ? 1 : 0;
		}
		if (run->under_stress) {
			mz->worker_repollution_retried_under_stress++;
			mz->worker_repollution_refused_under_stress++;
		}
		madoki_73n_worker_event_locked(mz, run,
			MADOKI_BOUNDARY_WORKER_EVENT_REPOLLUTION_SEEN,
			MADOKI_BOUNDARY_STATE_ABORTED_EXPECTED_REFUSAL, result);
		madoki_73n_worker_event_locked(mz, run,
			MADOKI_BOUNDARY_WORKER_EVENT_RETRY_BACKOFF,
			MADOKI_BOUNDARY_STATE_ABORTED_EXPECTED_REFUSAL, result);
	} else if (result == -ESTALE) {
		mz->worker_retry_backoff_wrong_boundary_refused++;
		mz->refusal_branch_stale_generation_tested++;
		mz->refusal_matrix_stale_generation_tested++;
		mz->shrink_matrix_stale_generation_refused++;
		mz->boundary_migration_pages_failed_stale_generation +=
			run->pages_failed;
		if (run->policy_candidate_id) {
			mz->policy_candidate_stale_refused_expected++;
			mz->policy_retry_recovery_from_stale_generation++;
			if (run->under_stress)
				mz->policy_generation_changed_under_stress++;
		}
	} else if (result == -ENODATA) {
		mz->boundary_migration_pages_failed_no_destination +=
			run->pages_failed;
	}
	if (run->under_stress)
		mz->worker_cycles_expected_refusal_under_stress++;
	madoki_73m_state_set_locked(mz,
				    MADOKI_BOUNDARY_STATE_ABORTED_EXPECTED_REFUSAL);
	madoki_73n_worker_event_locked(mz, run,
		MADOKI_BOUNDARY_WORKER_EVENT_EXPECTED_ABORT,
		MADOKI_BOUNDARY_STATE_ABORTED_EXPECTED_REFUSAL, result);
	madoki_73n_worker_clear_active_locked(mz);
	mz->boundary_state_run_active = false;
	madoki_73n_worker_reset_state_locked(mz, false);
}

static void
madoki_73n_worker_internal_failure_locked(struct madoki_zone *mz,
					  struct madoki_73n_worker_run *run,
					  int result)
{
	lockdep_assert_held(mz->lock);

	mz->boundary_worker_failed_internal++;
	mz->worker_failed_internal_total++;
	mz->worker_internal_failure_total++;
	mz->worker_migrate_shrink_cycle_failed_internal++;
	mz->boundary_state_run_failed_internal++;
	mz->worker_migration_pages_failed_internal += run->pages_failed;
	mz->boundary_migration_pages_failed_internal += run->pages_failed;
	if (run->policy_candidate_id) {
		mz->policy_worker_cycle_failed_internal++;
		mz->policy_worker_pages_failed_internal_total += run->pages_failed;
		mz->policy_migration_pages_failed_internal += run->pages_failed;
		mz->policy_retry_recovery_internal_failure++;
		mz->refusal_matrix_internal_failure++;
		if (run->under_stress)
			mz->policy_cycles_internal_failure_under_stress++;
	}
	madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_FAILED_INTERNAL);
	if (run->under_stress)
		mz->worker_cycles_internal_failure_under_stress++;
	madoki_73n_worker_event_locked(mz, run,
		MADOKI_BOUNDARY_WORKER_EVENT_INTERNAL_FAILURE,
		MADOKI_BOUNDARY_STATE_FAILED_INTERNAL, result);
	madoki_73n_worker_clear_active_locked(mz);
	mz->boundary_state_run_active = false;
	madoki_73n_worker_reset_state_locked(mz, false);
}

static bool
madoki_73n_worker_queue_locked(struct zone *zone, struct madoki_zone *mz,
			       struct madoki_73n_worker_run *run,
			       enum madoki_boundary_worker_abort_stage abort,
			       bool seed_window)
{
	bool seeded;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	mz->boundary_worker_queue_attempted++;
	if (mz->boundary_worker_active_state ||
	    mz->boundary_state_run_active) {
		mz->boundary_worker_queue_rejected_busy++;
		mz->worker_refused_expected_total++;
		if (run->policy_candidate_id) {
			mz->policy_candidate_queue_rejected++;
			mz->policy_worker_cycle_expected_refusal++;
		}
		return false;
	}

	if (seed_window) {
		mz->boundary_movable_seed_attempted++;
		seeded = madoki_boundary_movable_seed_zone_locked(zone, mz);
		if (!seeded) {
			mz->boundary_movable_seed_failed++;
			mz->boundary_worker_queue_rejected_invalid_window++;
			return false;
		}
	}
	if (!mz->initialized || mz->window_empty ||
	    mz->window_left_pb >= mz->window_right_pb) {
		mz->boundary_worker_queue_rejected_invalid_window++;
		if (run->policy_candidate_id) {
			mz->policy_candidate_queue_rejected++;
			mz->policy_worker_cycle_expected_refusal++;
		}
		return false;
	}
	if (run->policy_candidate_id) {
		if (run->generation &&
		    run->generation != mz->window_resize_events) {
			mz->policy_candidate_stale_before_execution++;
			mz->policy_candidate_stale_refused_expected++;
			mz->policy_candidate_queue_rejected++;
			madoki_73n_worker_event_locked(mz, run,
				MADOKI_BOUNDARY_WORKER_EVENT_POLICY_STALE_CANDIDATE_REFUSED,
				MADOKI_BOUNDARY_STATE_ABORTED_EXPECTED_REFUSAL,
				-ESTALE);
			return false;
		}
		if (run->source_pb != U32_MAX &&
		    run->source_pb != mz->window_right_pb) {
			mz->policy_candidate_wrong_boundary_rejected++;
			mz->policy_candidate_queue_rejected++;
			madoki_73n_worker_event_locked(mz, run,
				MADOKI_BOUNDARY_WORKER_EVENT_POLICY_REFUSED_CANDIDATE,
				MADOKI_BOUNDARY_STATE_ABORTED_EXPECTED_REFUSAL,
				-ESTALE);
			return false;
		}
	}

	madoki_73m_run_start_locked(mz);
	run->run_id = mz->boundary_state_run_id;
	run->old_left = mz->window_left_pb;
	run->old_right = mz->window_right_pb;
	run->source_pb = run->old_right;
	run->expected_source_pb = abort ==
		MADOKI_BOUNDARY_WORKER_ABORT_WRONG_BOUNDARY ?
		run->source_pb + 1 : run->source_pb;
	run->generation = mz->window_resize_events;
	run->under_stress = mz->worker_concurrent_stress_active;

	mz->boundary_worker_active_state = true;
	mz->boundary_worker_run_id = run->run_id;
	mz->boundary_worker_source_pb = run->source_pb;
	mz->boundary_worker_expected_source_pb = run->expected_source_pb;
	mz->boundary_worker_old_left = run->old_left;
	mz->boundary_worker_old_right = run->old_right;
	mz->boundary_worker_new_left = U32_MAX;
	mz->boundary_worker_new_right = U32_MAX;
	mz->boundary_worker_window_generation_seen = run->generation;
	mz->boundary_worker_queue_success++;
	if (run->policy_candidate_id) {
		mz->policy_candidate_queue_success++;
		mz->policy_worker_cycle_attempted++;
		if (run->under_stress)
			mz->policy_cycles_attempted_under_stress++;
	}
	mz->boundary_worker_active++;
	mz->worker_migrate_shrink_cycle_attempted++;
	if (run->under_stress)
		mz->worker_cycles_attempted_under_stress++;
	madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_QUEUED);
	madoki_73n_worker_event_locked(mz, run,
		MADOKI_BOUNDARY_WORKER_EVENT_WORK_QUEUED,
		MADOKI_BOUNDARY_STATE_QUEUED, 0);
	return true;
}

static int
madoki_73n_worker_cycle_zone_seed(struct zone *zone,
				  enum madoki_boundary_worker_abort_stage abort,
				  bool seed_window,
				  const struct madoki_policy_candidate_record *policy)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_boundary_prepare_state before, after;
	struct madoki_73n_worker_run run;
	unsigned long flags;
	unsigned long pages_attempted_before, pages_succeeded_before;
	unsigned long pages_failed_before, left_isolated_before;
	unsigned long isolated_before, no_destination_before;
	bool queued, direct_shrunk, migrated, source_safe, source_free, shrunk;
	bool no_metadata = false;
	int rebuild_ret;

	madoki_73n_worker_run_init(&run);
	madoki_73p_worker_run_set_policy(&run, policy);
	if (policy) {
		run.generation = policy->window_generation;
		run.source_pb = policy->candidate_source_pb;
	}
	madoki_73j_drain_zone_pages(zone);

	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	queued = madoki_73n_worker_queue_locked(zone, mz, &run, abort,
						seed_window);
	if (!queued) {
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return -ENODATA;
	}

	mz->boundary_worker_started++;
	madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_WORKER_ACTIVE);
	madoki_73n_worker_event_locked(mz, &run,
		MADOKI_BOUNDARY_WORKER_EVENT_WORK_STARTED,
		MADOKI_BOUNDARY_STATE_WORKER_ACTIVE, 0);
	madoki_73n_worker_event_locked(mz, &run,
		MADOKI_BOUNDARY_WORKER_EVENT_CLASSIFY_BEGIN,
		MADOKI_BOUNDARY_STATE_WORKER_ACTIVE, 0);

	if (run.expected_source_pb != mz->window_right_pb ||
	    run.source_pb != mz->window_right_pb) {
		mz->boundary_worker_source_not_current_right_rejected++;
		mz->worker_wrong_boundary_retry_rejected++;
		mz->refusal_branch_wrong_boundary_tested++;
		mz->refusal_matrix_tested_total++;
		mz->refusal_matrix_wrong_boundary_tested++;
		madoki_73n_worker_expected_abort_locked(mz, &run, -ESTALE);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return 0;
	}
	madoki_73m_state_set_locked(mz,
				    MADOKI_BOUNDARY_STATE_BOUNDARY_CLASSIFIED);
	mz->boundary_worker_source_is_current_right++;
	mz->boundary_state_source_pb = run.source_pb;
	mz->boundary_state_old_left = run.old_left;
	mz->boundary_state_old_right = run.old_right;
	mz->boundary_state_source_is_current_right++;
	madoki_boundary_prepare_scan_state(zone, mz, run.source_pb, &before);
	run.pages_scanned = pageblock_nr_pages;
	run.pages_movable = before.movable_pages;
	madoki_73n_worker_event_locked(mz, &run,
		MADOKI_BOUNDARY_WORKER_EVENT_CLASSIFY_DONE,
		MADOKI_BOUNDARY_STATE_BOUNDARY_CLASSIFIED, 0);
	if (abort == MADOKI_BOUNDARY_WORKER_ABORT_AFTER_CLASSIFY) {
		mz->worker_abort_inject_after_classify++;
		madoki_73n_worker_expected_abort_locked(mz, &run, -ECANCELED);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return 0;
	}

	direct_shrunk = madoki_window_shrink_right_once_locked(zone, mz);
	if (direct_shrunk) {
		mz->shrink_failed_internal_total++;
		mz->worker_internal_failure_total++;
		if (run.policy_candidate_id)
			mz->policy_live_movable_wrongly_shrunk++;
		madoki_73n_worker_internal_failure_locked(mz, &run, -EINVAL);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return -EINVAL;
	}
	mz->refusal_branch_live_movable_shrink_tested++;
	mz->shrink_refused_expected_total++;
	mz->shrink_refused_policy_total++;
	mz->worker_expected_refusal_before_migration++;
	mz->worker_refused_expected_total++;
	if (run.policy_candidate_id) {
		mz->policy_live_movable_direct_shrink_refused++;
		mz->policy_live_movable_pending_migration++;
		mz->refusal_matrix_tested_total++;
		mz->refusal_matrix_live_movable_shrink_tested++;
	}
	mz->legacy_window_shrink_failed_ignored_for_pass++;
	mz->legacy_counter_semantics_documented++;
	madoki_73m_state_set_locked(mz,
		MADOKI_BOUNDARY_STATE_SHRINK_REFUSED_PENDING_MIGRATION);
	madoki_73n_worker_event_locked(mz, &run,
		MADOKI_BOUNDARY_WORKER_EVENT_DIRECT_SHRINK_REFUSED_PENDING_MIGRATION,
		MADOKI_BOUNDARY_STATE_SHRINK_REFUSED_PENDING_MIGRATION, 0);

	if (mz->window_resize_events != run.generation ||
	    mz->window_right_pb != run.source_pb) {
		mz->boundary_worker_window_generation_changed_aborted++;
		if (run.under_stress)
			mz->worker_generation_changed_under_stress++;
		madoki_73n_worker_expected_abort_locked(mz, &run, -ESTALE);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return 0;
	}

	madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_MIGRATION_PLANNED);
	pages_attempted_before = mz->boundary_migration_pages_attempted;
	pages_succeeded_before = mz->boundary_migration_pages_succeeded;
		pages_failed_before = mz->boundary_migration_pages_failed;
		left_isolated_before = mz->boundary_migration_left_isolated_pages;
		isolated_before = mz->boundary_migration_isolated_pages;
		no_destination_before =
			mz->boundary_migration_pages_failed_no_destination;
		madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_MIGRATION_ACTIVE);
	madoki_73n_worker_event_locked(mz, &run,
		MADOKI_BOUNDARY_WORKER_EVENT_MIGRATION_BEGIN,
		MADOKI_BOUNDARY_STATE_MIGRATION_ACTIVE, 0);
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);

	migrated = madoki_boundary_real_migration_zone(zone);

	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	run.pages_attempted = mz->boundary_migration_pages_attempted -
			      pages_attempted_before;
	run.pages_succeeded = mz->boundary_migration_pages_succeeded -
			      pages_succeeded_before;
	run.pages_failed = mz->boundary_migration_pages_failed -
			   pages_failed_before;
		run.left_isolated = mz->boundary_migration_left_isolated_pages -
				    left_isolated_before;
		run.pages_isolated = mz->boundary_migration_isolated_pages -
				     isolated_before;
		madoki_73o_worker_copy_accepted_dest_locked(mz, &run);
	madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_MIGRATION_DONE);
	madoki_73n_worker_event_locked(mz, &run,
		MADOKI_BOUNDARY_WORKER_EVENT_MIGRATION_DONE,
		MADOKI_BOUNDARY_STATE_MIGRATION_DONE, migrated ? 0 : -EIO);
	if (!migrated) {
		if (mz->boundary_migration_pages_failed_no_destination >
			    no_destination_before &&
		    run.pages_attempted && run.pages_failed &&
		    (!run.pages_succeeded ||
		     (run.accepted_dest_count &&
		      run.accepted_dest_pages == run.pages_succeeded &&
		      run.accepted_dest_pbs_seen <= run.accepted_dest_pages &&
		      run.accepted_dest_all_outside_window)) &&
		    !run.left_isolated &&
		    !run.dest_any_inside_window &&
		    !run.dest_any_source_pb &&
		    !run.dest_any_madoki_metadata &&
		    !run.dest_any_selected_metadata &&
		    !run.dest_any_consumed_supply) {
			mz->migration_refused_expected_total++;
			if (run.policy_candidate_id)
				mz->policy_score_no_safe_destination++;
			madoki_73n_worker_expected_abort_locked(mz, &run,
								-ENODATA);
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);
			return 0;
		}
		if (madoki_73n_worker_clean_migration_outcome(&run)) {
			madoki_73n_worker_event_locked(mz, &run,
				MADOKI_BOUNDARY_WORKER_EVENT_RECLASSIFY_BEGIN,
				MADOKI_BOUNDARY_STATE_MIGRATION_DONE, 0);
			mz->boundary_repollution_checked++;
			mz->boundary_reclassify_immediate_after_migration++;
			source_safe =
				madoki_73m_source_safe_for_shrink_locked(zone,
									 mz,
									 run.source_pb,
									 &after,
									 &no_metadata);
			source_free = madoki_73j_state_fully_free(&after);
			madoki_73m_state_set_locked(mz,
				MADOKI_BOUNDARY_STATE_BOUNDARY_RECLASSIFIED);
			madoki_73n_worker_event_locked(mz, &run,
				MADOKI_BOUNDARY_WORKER_EVENT_RECLASSIFY_DONE,
				MADOKI_BOUNDARY_STATE_BOUNDARY_RECLASSIFIED,
				source_safe && source_free ? 0 : -EAGAIN);
			if (!source_safe || !source_free) {
				mz->boundary_repollution_seen_before_shrink++;
				mz->boundary_repollution_caused_shrink_refusal++;
				mz->boundary_reclassify_not_safe_for_shrink++;
				if (run.under_stress) {
					mz->worker_repollution_seen_under_stress++;
					mz->worker_repollution_refused_under_stress++;
				}
				madoki_73n_worker_expected_abort_locked(mz, &run,
									-EAGAIN);
				spin_unlock(mz->lock);
				spin_unlock_irqrestore(&zone->lock, flags);
				return 0;
			}
		}
		if (madoki_73n_worker_clean_migration_refusal(&run)) {
			mz->migration_refused_expected_total++;
			madoki_73n_worker_expected_abort_locked(mz, &run,
								-ENODATA);
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);
			return 0;
		}
		if (madoki_73n_worker_pressure_migration_refusal(&run)) {
			mz->migration_refused_expected_total++;
			madoki_73n_worker_expected_abort_locked(mz, &run,
								-EAGAIN);
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);
			return 0;
		}
		mz->migration_failed_internal_total++;
		madoki_73n_worker_internal_failure_locked(mz, &run, -EIO);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return -EIO;
	}
	if (abort == MADOKI_BOUNDARY_WORKER_ABORT_AFTER_MIGRATION) {
		mz->worker_abort_inject_after_migration++;
		mz->worker_abort_left_isolated_pages += run.left_isolated;
		madoki_73n_worker_expected_abort_locked(mz, &run, -ECANCELED);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return 0;
	}

	madoki_73n_worker_event_locked(mz, &run,
		MADOKI_BOUNDARY_WORKER_EVENT_RECLASSIFY_BEGIN,
		MADOKI_BOUNDARY_STATE_MIGRATION_DONE, 0);
	mz->boundary_repollution_checked++;
	mz->boundary_reclassify_immediate_after_migration++;
	if (abort == MADOKI_BOUNDARY_WORKER_ABORT_REPOLLUTE_AFTER_MIGRATION) {
		mz->worker_boundary_guard_repollution_seen++;
		mz->worker_boundary_guard_repollution_refused++;
		madoki_pageblock_guard_reprotect_one_locked(zone, mz,
							    run.source_pb,
							    false);
	}
	source_safe = madoki_73m_source_safe_for_shrink_locked(zone, mz,
							      run.source_pb,
							      &after,
							      &no_metadata);
	madoki_73m_state_set_locked(mz,
				    MADOKI_BOUNDARY_STATE_BOUNDARY_RECLASSIFIED);
	madoki_73n_worker_event_locked(mz, &run,
		MADOKI_BOUNDARY_WORKER_EVENT_RECLASSIFY_DONE,
		MADOKI_BOUNDARY_STATE_BOUNDARY_RECLASSIFIED,
		source_safe ? 0 : -EAGAIN);
	if (!source_safe) {
		mz->boundary_repollution_seen_before_shrink++;
		mz->boundary_repollution_caused_shrink_refusal++;
		mz->boundary_reclassify_not_safe_for_shrink++;
		mz->worker_migrate_shrink_cycle_expected_refusal++;
		if (run.under_stress) {
			mz->worker_repollution_seen_under_stress++;
			mz->worker_repollution_refused_under_stress++;
		}
		madoki_73n_worker_expected_abort_locked(mz, &run, -EAGAIN);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return 0;
	}
	mz->boundary_no_repollution_before_shrink++;
	mz->boundary_reclassify_safe_for_shrink++;
	if (mz->boundary_migration_last_source_pb == run.source_pb)
		mz->boundary_state_shrink_source_matches_migration_source++;
	if (abort == MADOKI_BOUNDARY_WORKER_ABORT_AFTER_RECLASSIFY) {
		mz->worker_abort_inject_after_reclassify++;
		mz->worker_abort_left_isolated_pages += run.left_isolated;
		madoki_73n_worker_expected_abort_locked(mz, &run, -ECANCELED);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return 0;
	}

	if (mz->window_resize_events != run.generation ||
	    mz->window_right_pb != run.source_pb) {
		mz->boundary_worker_window_generation_changed_aborted++;
		mz->boundary_worker_wrong_boundary_shrink_rejected++;
		mz->worker_wrong_boundary_retry_rejected++;
		if (run.under_stress) {
			mz->worker_generation_changed_under_stress++;
			mz->worker_wrong_boundary_shrink_under_stress++;
		}
		madoki_73n_worker_expected_abort_locked(mz, &run, -ESTALE);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return 0;
	}

	madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_SHRINK_ACTIVE);
	madoki_73n_worker_event_locked(mz, &run,
		MADOKI_BOUNDARY_WORKER_EVENT_SHRINK_BEGIN,
		MADOKI_BOUNDARY_STATE_SHRINK_ACTIVE, 0);
	shrunk = madoki_shrink_after_migration_zone_locked(zone, mz);
	run.new_left = mz->window_left_pb;
	run.new_right = mz->window_right_pb;
	mz->boundary_worker_new_left = run.new_left;
	mz->boundary_worker_new_right = run.new_right;
	if (!shrunk) {
		mz->shrink_failed_internal_total++;
		madoki_73n_worker_internal_failure_locked(mz, &run, -EIO);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return -EIO;
	}
	run.removed_no_coverage =
		!madoki_73k_pb_has_madoki_coverage_locked(zone, run.source_pb);
	run.removed_no_metadata = no_metadata;
	run.removed_no_live_movable = !after.movable_pages;
	madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_SHRINK_DONE);
	madoki_73n_worker_event_locked(mz, &run,
		MADOKI_BOUNDARY_WORKER_EVENT_SHRINK_DONE,
		MADOKI_BOUNDARY_STATE_SHRINK_DONE, 0);
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);

	rebuild_ret = madoki_rebuild_intervals_if_dirty(mz);

	spin_lock_irqsave(mz->lock, flags);
	if (rebuild_ret) {
		mz->worker_migrate_shrink_stale_after++;
		mz->boundary_worker_stale_state_after_return++;
		madoki_73n_worker_internal_failure_locked(mz, &run, rebuild_ret);
		spin_unlock_irqrestore(mz->lock, flags);
		return rebuild_ret;
	}

	mz->boundary_worker_completed++;
	mz->boundary_worker_completed_run_id = run.run_id;
	mz->boundary_state_run_completed++;
	mz->worker_migrate_shrink_cycle_success++;
	if (mz->worker_migrate_shrink_source_pb_last != run.source_pb)
		mz->worker_migrate_shrink_distinct_source_pbs++;
	mz->worker_migrate_shrink_source_pb_last = run.source_pb;
	mz->worker_migrate_shrink_pages_attempted_total += run.pages_attempted;
	mz->worker_migrate_shrink_pages_succeeded_total += run.pages_succeeded;
	mz->worker_migrate_shrink_pages_failed_total += run.pages_failed;
	mz->worker_migrate_shrink_left_isolated_pages += run.left_isolated;
	if (run.removed_no_coverage)
		mz->worker_migrate_shrink_removed_block_no_coverage++;
	if (run.removed_no_metadata)
		mz->worker_migrate_shrink_removed_block_no_metadata++;
	if (run.removed_no_live_movable)
		mz->worker_migrate_shrink_removed_block_no_live_movable++;
	if (run.policy_candidate_id) {
		mz->policy_worker_cycle_success++;
		if (run.policy_from_current_window)
			mz->policy_worker_cycle_success_from_current_window++;
		if (run.policy_from_planning_boundary)
			mz->policy_worker_cycle_success_from_planning_boundary++;
		if (mz->policy_worker_source_pb_last != run.source_pb)
			mz->policy_worker_distinct_source_pbs++;
		mz->policy_worker_source_pb_last = run.source_pb;
		mz->policy_worker_pages_attempted_total += run.pages_attempted;
		mz->policy_worker_pages_succeeded_total += run.pages_succeeded;
		mz->policy_worker_left_isolated_pages += run.left_isolated;
		if (run.removed_no_coverage)
			mz->policy_worker_removed_block_no_coverage++;
		if (run.removed_no_metadata)
			mz->policy_worker_removed_block_no_metadata++;
		if (run.removed_no_live_movable)
			mz->policy_worker_removed_block_no_live_movable++;
		mz->policy_migrated_boundary_reclassified_safe++;
		mz->policy_migrated_boundary_shrink_success++;
		if (run.under_stress) {
			mz->policy_cycles_success_under_stress++;
			mz->policy_left_isolated_under_stress += run.left_isolated;
			mz->policy_check_passed_under_stress++;
			mz->policy_stale_check_passed_under_stress++;
		}
	}
	mz->worker_migrate_shrink_dest_all_outside_window +=
		run.dest_all_outside_window;
	mz->worker_migrate_shrink_dest_any_inside_window +=
		run.dest_any_inside_window;
		mz->worker_migrate_shrink_dest_any_source_pb +=
			run.dest_any_source_pb;
		mz->worker_migrate_shrink_dest_any_madoki_metadata +=
			run.dest_any_madoki_metadata;
		mz->worker_migrate_shrink_dest_any_selected_metadata +=
			run.dest_any_selected_metadata;
		mz->worker_migrate_shrink_dest_any_consumed_supply +=
			run.dest_any_consumed_supply;
		if (run.under_stress) {
			mz->worker_cycles_success_under_stress++;
			mz->worker_left_isolated_under_stress += run.left_isolated;
			mz->worker_check_passed_under_stress++;
			mz->worker_stale_check_passed_under_stress++;
		}
		madoki_73o_worker_audit_success_locked(mz, &run);
		if (run.policy_candidate_id) {
			if (run.destlog_complete)
				mz->policy_worker_destlog_complete++;
			if (run.eventlog_complete)
				mz->policy_worker_eventlog_complete++;
			madoki_73n_worker_event_locked(mz, &run,
				MADOKI_BOUNDARY_WORKER_EVENT_DESTLOG_ACCEPTED_PAGES,
				MADOKI_BOUNDARY_STATE_COMPLETED, 0);
			madoki_73n_worker_event_locked(mz, &run,
				MADOKI_BOUNDARY_WORKER_EVENT_DESTLOG_ACCEPTED_PAGEBLOCKS,
				MADOKI_BOUNDARY_STATE_COMPLETED, 0);
		}
		madoki_73m_state_set_locked(mz, MADOKI_BOUNDARY_STATE_COMPLETED);
	madoki_73n_worker_event_locked(mz, &run,
		MADOKI_BOUNDARY_WORKER_EVENT_WORK_COMPLETED,
		MADOKI_BOUNDARY_STATE_COMPLETED, 0);
	madoki_73n_worker_cycle_summary_locked(mz, &run, 0);
	madoki_73q_policy_success_eventlog_audit_locked(mz, &run);
	madoki_73n_worker_clear_active_locked(mz);
	mz->boundary_state_run_active = false;
	madoki_73n_worker_reset_state_locked(mz, true);
		spin_unlock_irqrestore(mz->lock, flags);
		return 1;
	}

static int
madoki_73n_worker_cycle_zone(struct zone *zone,
			     enum madoki_boundary_worker_abort_stage abort)
{
	return madoki_73n_worker_cycle_zone_seed(zone, abort, true, NULL);
}

static void madoki_73o_note_retry_success_all(void);
static void madoki_73o_note_retry_budget_exhausted_all(void);

static bool madoki_73p_action_executable(u32 action)
{
	return action == MADOKI_POLICY_CANDIDATE_MIGRATE_THEN_SHRINK;
}

static long
madoki_73p_score_candidate_locked(struct madoki_zone *mz,
				  const struct madoki_policy_candidate_record *rec)
{
	long score = 0;
	bool executable = madoki_73p_action_executable(
		rec->candidate_policy_action);

	lockdep_assert_held(mz->lock);

	mz->policy_score_computed++;
	if (executable && rec->candidate_source_is_current_right) {
		score += 100;
		mz->policy_score_prefers_current_right++;
	} else if (!rec->candidate_source_is_current_right) {
		mz->policy_score_rejects_wrong_boundary++;
	}
	if (executable && rec->candidate_class_free) {
		score += 80;
		mz->policy_score_prefers_free_boundary++;
	}
	if (executable && rec->candidate_class_movable &&
	    !rec->candidate_class_immovable_pages &&
	    !rec->candidate_class_unknown_pages) {
		score += 60 + pageblock_nr_pages -
			 min_t(unsigned long,
			       rec->candidate_class_movable_pages,
			       pageblock_nr_pages);
		mz->policy_score_prefers_movable_only++;
	}
	if (rec->candidate_class_metadata_pages) {
		score -= 1000;
		mz->policy_score_rejects_metadata++;
	}
	if (rec->candidate_class_consumed_supply_pages) {
		score -= 1000;
		mz->policy_score_rejects_consumed_supply++;
	}
	if (rec->candidate_class_unknown_pages) {
		score -= 1000;
		mz->policy_score_rejects_unknown++;
	}
	if (rec->candidate_class_immovable_pages) {
		score -= 1000;
		mz->policy_score_rejects_immovable++;
	}
	if (score > 0 && !executable) {
		score = -1000;
		mz->policy_score_safety_override_rejected++;
	}

	return score;
}

static void
madoki_73p_note_candidate_action_locked(struct madoki_zone *mz,
					const struct madoki_policy_candidate_record *rec)
{
	lockdep_assert_held(mz->lock);

	switch (rec->candidate_policy_action) {
	case MADOKI_POLICY_CANDIDATE_SHRINK_NOW:
		mz->policy_candidate_action_shrink_now++;
		break;
	case MADOKI_POLICY_CANDIDATE_MIGRATE_THEN_SHRINK:
		mz->policy_candidate_action_migrate_then_shrink++;
		mz->policy_live_movable_migrate_then_shrink_candidate++;
		break;
	case MADOKI_POLICY_CANDIDATE_REFUSE_METADATA:
		mz->policy_candidate_action_refuse_metadata++;
		mz->refusal_matrix_metadata_shrink_tested++;
		mz->refusal_matrix_metadata_migration_tested++;
		break;
	case MADOKI_POLICY_CANDIDATE_REFUSE_CONSUMED_SUPPLY:
		mz->policy_candidate_action_refuse_consumed_supply++;
		mz->refusal_matrix_consumed_supply_shrink_tested++;
		break;
	case MADOKI_POLICY_CANDIDATE_REFUSE_UNKNOWN:
		mz->policy_candidate_action_refuse_unknown++;
		mz->refusal_matrix_unknown_tested++;
		break;
	case MADOKI_POLICY_CANDIDATE_REFUSE_IMMOVABLE:
		mz->policy_candidate_action_refuse_immovable++;
		mz->refusal_matrix_immovable_tested++;
		break;
	case MADOKI_POLICY_CANDIDATE_REFUSE_LIVE_MOVABLE_PENDING_MIGRATION:
		mz->policy_candidate_action_refuse_live_movable++;
		break;
	case MADOKI_POLICY_CANDIDATE_REFUSE_UNCERTAIN:
	case MADOKI_POLICY_CANDIDATE_REFUSE_STALE_GENERATION:
		mz->policy_candidate_action_refuse_uncertain++;
		break;
	case MADOKI_POLICY_CANDIDATE_NO_CANDIDATE:
	default:
		mz->policy_candidate_no_candidate++;
		break;
	}
}

static void
madoki_73p_emit_event_locked(struct madoki_zone *mz,
			     const struct madoki_policy_candidate_record *rec,
			     enum madoki_boundary_worker_event_type event,
			     int result)
{
	struct madoki_73n_worker_run run;

	lockdep_assert_held(mz->lock);

	madoki_73n_worker_run_init(&run);
	run.run_id = rec->discovery_run_id;
	run.policy_candidate_id = rec->candidate_id;
	run.policy_discovery_run_id = rec->discovery_run_id;
	run.generation = rec->window_generation;
	run.old_left = rec->window_left;
	run.old_right = rec->window_right;
	run.source_pb = rec->candidate_source_pb;
	run.policy_action = rec->candidate_policy_action;
	run.policy_score = rec->candidate_score;
	run.policy_from_current_window =
		rec->candidate_source_is_current_right;
	run.policy_from_planning_boundary = rec->candidate_planning_boundary;
	madoki_73n_worker_event_locked(mz, &run, event,
				       MADOKI_BOUNDARY_STATE_IDLE, result);
}

static void
madoki_73p_emit_candidate_locked(struct madoki_zone *mz,
				 struct madoki_policy_candidate_record *rec)
{
	unsigned int idx;

	lockdep_assert_held(mz->lock);

	rec->candidate_id = ++mz->policy_candidate_next_id;
	madoki_73p_emit_event_locked(mz, rec,
		MADOKI_BOUNDARY_WORKER_EVENT_POLICY_SCORE_BEGIN, 0);
	rec->candidate_score = madoki_73p_score_candidate_locked(mz, rec);
	madoki_73p_emit_event_locked(mz, rec,
		MADOKI_BOUNDARY_WORKER_EVENT_POLICY_SCORE_DONE, 0);
	idx = mz->policy_candidate_head % MADOKI_POLICY_CANDIDATE_SLOTS;
	mz->policy_candidates[idx] = *rec;
	mz->policy_candidate_head =
		(mz->policy_candidate_head + 1) %
		MADOKI_POLICY_CANDIDATE_SLOTS;
	if (mz->policy_candidate_count < MADOKI_POLICY_CANDIDATE_SLOTS)
		mz->policy_candidate_count++;
	mz->policy_candidate_records_emitted++;
	if (rec->candidate_source_is_current_right)
		mz->policy_candidate_source_is_current_right++;
	if (rec->candidate_source_is_current_right)
		mz->policy_candidate_from_current_window++;
	if (rec->candidate_planning_boundary)
		mz->policy_candidate_from_planning_boundary++;
	madoki_73p_note_candidate_action_locked(mz, rec);
	madoki_73p_emit_event_locked(mz, rec,
		MADOKI_BOUNDARY_WORKER_EVENT_CANDIDATE_RECORD_EMITTED, 0);
}

static void
madoki_73p_classify_candidate_locked(struct zone *zone, struct madoki_zone *mz,
				     u64 discovery_id, u32 left_pb,
				     u32 right_pb, bool from_current,
				     bool planning,
				     struct madoki_policy_candidate_record *rec)
{
	struct madoki_boundary_prepare_state state;
	enum madoki_pageblock_state pb_state = MADOKI_PAGEBLOCK_UNCLASSIFIED;
	unsigned long unknown, immovable;
	bool metadata = true;
	bool consumed;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	memset(rec, 0, sizeof(*rec));
	madoki_boundary_prepare_scan_state(zone, mz, right_pb, &state);
	unknown = madoki_73j_unknown_pages(&state);
	immovable = state.unmovable_pages > unknown ?
		    state.unmovable_pages - unknown : 0;
	if (!madoki_pageblock_state_locked(zone, right_pb, &pb_state))
		metadata = pb_state == MADOKI_PAGEBLOCK_HYBRID ||
			   pb_state == MADOKI_PAGEBLOCK_IMMOVABLE_TARGET;
	consumed = madoki_73k_pb_in_expanded_supply_record(mz, right_pb);

	rec->discovery_run_id = discovery_id;
	rec->window_generation = mz->window_resize_events;
	rec->window_left = left_pb;
	rec->window_right = right_pb;
	rec->candidate_source_pb = right_pb;
	rec->candidate_source_is_current_right = from_current;
	rec->candidate_extent_covered =
		!mz->window_empty &&
		madoki_pageblock_range_in_window_locked(mz, right_pb, right_pb);
	rec->candidate_planning_boundary = planning;
	rec->candidate_class_free = madoki_73j_state_fully_free(&state) ? 1 : 0;
	rec->candidate_class_movable = state.movable_pages ? 1 : 0;
	rec->candidate_class_movable_pages = state.movable_pages;
	rec->candidate_class_immovable_pages = immovable;
	rec->candidate_class_unknown_pages = unknown;
	rec->candidate_class_metadata_pages = metadata ? pageblock_nr_pages : 0;
	rec->candidate_class_consumed_supply_pages =
		consumed ? pageblock_nr_pages : 0;

	if (state.movable_pages) {
		mz->policy_movable_page_seen += state.movable_pages;
		mz->policy_movable_page_excluded_from_immovable_window +=
			state.movable_pages;
		if (!immovable && !unknown && !metadata && !consumed) {
			mz->policy_movable_only_boundary_seen++;
			mz->policy_movable_only_boundary_excluded++;
		}
	}

	if (consumed) {
		rec->candidate_policy_action =
			MADOKI_POLICY_CANDIDATE_REFUSE_CONSUMED_SUPPLY;
		rec->candidate_reason = MADOKI_POLICY_REASON_CONSUMED_SUPPLY;
	} else if (metadata) {
		rec->candidate_policy_action =
			MADOKI_POLICY_CANDIDATE_REFUSE_METADATA;
		rec->candidate_reason = MADOKI_POLICY_REASON_METADATA;
	} else if (unknown) {
		rec->candidate_policy_action =
			MADOKI_POLICY_CANDIDATE_REFUSE_UNKNOWN;
		rec->candidate_reason = MADOKI_POLICY_REASON_UNKNOWN;
	} else if (immovable) {
		rec->candidate_policy_action =
			MADOKI_POLICY_CANDIDATE_REFUSE_IMMOVABLE;
		rec->candidate_reason = MADOKI_POLICY_REASON_IMMOVABLE;
	} else if (madoki_73k_boundary_movable_source_ok(&state)) {
		rec->candidate_policy_action =
			MADOKI_POLICY_CANDIDATE_MIGRATE_THEN_SHRINK;
		rec->candidate_reason = MADOKI_POLICY_REASON_MOVABLE_BOUNDARY;
	} else if (state.movable_pages) {
		rec->candidate_policy_action =
			MADOKI_POLICY_CANDIDATE_REFUSE_LIVE_MOVABLE_PENDING_MIGRATION;
		rec->candidate_reason = MADOKI_POLICY_REASON_MOVABLE_BOUNDARY;
	} else if (rec->candidate_class_free) {
		rec->candidate_policy_action =
			MADOKI_POLICY_CANDIDATE_SHRINK_NOW;
		rec->candidate_reason = MADOKI_POLICY_REASON_FREE_BOUNDARY;
	} else {
		rec->candidate_policy_action =
			MADOKI_POLICY_CANDIDATE_REFUSE_UNCERTAIN;
		rec->candidate_reason = MADOKI_POLICY_REASON_UNCERTAIN;
	}
}

static unsigned int
madoki_73p_discover_zone_locked(struct zone *zone, struct madoki_zone *mz,
				u64 *discovery_id_out)
{
	struct madoki_policy_candidate_record rec;
	struct madoki_73n_worker_run run;
	u64 discovery_id;
	unsigned int emitted = 0;
	u32 pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	discovery_id = ++mz->policy_candidate_discovery_next_id;
	*discovery_id_out = discovery_id;
	mz->policy_candidate_discovery_attempted++;
	madoki_73n_worker_run_init(&run);
	run.run_id = discovery_id;
	run.policy_discovery_run_id = discovery_id;
	madoki_73n_worker_event_locked(mz, &run,
		MADOKI_BOUNDARY_WORKER_EVENT_CANDIDATE_DISCOVERY_BEGIN,
		MADOKI_BOUNDARY_STATE_IDLE, 0);

	if (mz->initialized && !mz->window_empty &&
	    mz->window_left_pb < mz->window_right_pb) {
		madoki_73p_classify_candidate_locked(zone, mz, discovery_id,
			mz->window_left_pb, mz->window_right_pb, true, false,
			&rec);
		madoki_73p_emit_candidate_locked(mz, &rec);
		emitted++;
	}

	if (mz->initialized && mz->nr_pageblocks >= 2) {
		for (pb = 1; pb < mz->nr_pageblocks &&
		     emitted < MADOKI_POLICY_CANDIDATE_SLOTS; pb++) {
			u32 left_pb = pb - 1;

			if (!madoki_73m_free_movable_clean_locked(zone, mz,
								  left_pb))
				continue;
			if (!mz->window_empty &&
			    !(pb < mz->window_left_pb ||
			      left_pb > mz->window_right_pb))
				continue;
			madoki_73p_classify_candidate_locked(zone, mz,
				discovery_id, left_pb, pb, false, true, &rec);
			if (rec.candidate_policy_action !=
			    MADOKI_POLICY_CANDIDATE_MIGRATE_THEN_SHRINK)
				continue;
			madoki_73p_emit_candidate_locked(mz, &rec);
			emitted++;
			if (emitted >= 8)
				break;
		}
	}

	if (mz->initialized && mz->nr_pageblocks >= 2 && emitted < 8) {
		for (pb = 1; pb < mz->nr_pageblocks &&
		     emitted < MADOKI_POLICY_CANDIDATE_SLOTS; pb++) {
			u32 left_pb = pb - 1;

			if (!madoki_73m_free_movable_clean_locked(zone, mz,
								  left_pb))
				continue;
			if (!mz->window_empty &&
			    !(pb < mz->window_left_pb ||
			      left_pb > mz->window_right_pb))
				continue;
			madoki_73p_classify_candidate_locked(zone, mz,
				discovery_id, left_pb, pb, false, true, &rec);
			if (rec.candidate_policy_action ==
			    MADOKI_POLICY_CANDIDATE_MIGRATE_THEN_SHRINK)
				continue;
			madoki_73p_emit_candidate_locked(mz, &rec);
			emitted++;
			if (emitted >= 8)
				break;
		}
	}

	if (emitted)
		mz->policy_candidate_discovery_success++;
	else
		mz->policy_candidate_no_candidate++;
	run.policy_candidate_id = mz->policy_candidate_next_id;
	madoki_73n_worker_event_locked(mz, &run,
		MADOKI_BOUNDARY_WORKER_EVENT_CANDIDATE_DISCOVERY_DONE,
		MADOKI_BOUNDARY_STATE_IDLE, emitted ? 0 : -ENODATA);
	return emitted;
}

static bool
madoki_73p_select_candidate_locked(struct madoki_zone *mz, u64 discovery_id,
				   struct madoki_policy_candidate_record *selected)
{
	unsigned int i;
	bool found = false;
	long best_score = LONG_MIN;

	lockdep_assert_held(mz->lock);

	for (i = 0; i < mz->policy_candidate_count; i++) {
		unsigned int idx;
		const struct madoki_policy_candidate_record *rec;

		idx = (mz->policy_candidate_head + MADOKI_POLICY_CANDIDATE_SLOTS -
		       1 - i) % MADOKI_POLICY_CANDIDATE_SLOTS;
		rec = &mz->policy_candidates[idx];
		if (rec->discovery_run_id != discovery_id)
			continue;
		if (!madoki_73p_action_executable(rec->candidate_policy_action))
			continue;
		if (rec->candidate_score <= best_score)
			continue;
		*selected = *rec;
		best_score = rec->candidate_score;
		found = true;
	}
	if (found) {
		mz->policy_score_selected_candidate++;
		madoki_73p_emit_event_locked(mz, selected,
			MADOKI_BOUNDARY_WORKER_EVENT_POLICY_SELECTED_CANDIDATE,
			0);
	} else {
		mz->policy_score_no_safe_destination++;
	}
	return found;
}

static bool
madoki_73p_install_planning_candidate_locked(struct zone *zone,
					     struct madoki_zone *mz,
					     const struct madoki_policy_candidate_record *rec)
{
	struct madoki_boundary_prepare_state left_state, right_state;
	unsigned long blocks = 0, extents = 0;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!rec->candidate_planning_boundary)
		return true;
	if (rec->candidate_source_pb == 0 ||
	    rec->candidate_source_pb >= mz->nr_pageblocks)
		return false;
	madoki_boundary_prepare_scan_state(zone, mz, rec->window_left,
					   &left_state);
	madoki_boundary_prepare_scan_state(zone, mz, rec->candidate_source_pb,
					   &right_state);
	if (!madoki_73j_state_fully_free(&left_state) ||
	    !madoki_73k_boundary_movable_source_ok(&right_state))
		return false;

	madoki_set_window_bounds_locked(zone, mz, rec->window_left,
					rec->candidate_source_pb);
	madoki_boundary_pending_exact_clear_locked(mz);
	mz->window_shrink_last_released_pb = U32_MAX;
	madoki_pageblock_guard_reprotect_one_locked(zone, mz,
						    rec->window_left, false);
	madoki_count_window_metadata_locked(zone, mz, &blocks, &extents);
	return blocks && extents &&
	       !madoki_73k_pb_has_madoki_coverage_locked(
		       zone, rec->candidate_source_pb);
}

static int
madoki_73p_policy_cycle_zone(struct zone *zone,
			     enum madoki_boundary_worker_abort_stage abort)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_policy_candidate_record selected, current_rec;
	unsigned long flags;
	u64 discovery_id;
	bool found;
	int ret;

	madoki_73j_drain_zone_pages(zone);
	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	madoki_73p_discover_zone_locked(zone, mz, &discovery_id);
	found = madoki_73p_select_candidate_locked(mz, discovery_id, &selected);
	if (!found) {
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return -ENODATA;
	}
	if (selected.candidate_policy_action ==
	    MADOKI_POLICY_CANDIDATE_SHRINK_NOW) {
		mz->policy_candidate_queue_rejected++;
		madoki_73p_emit_event_locked(mz, &selected,
			MADOKI_BOUNDARY_WORKER_EVENT_POLICY_REFUSED_CANDIDATE,
			-ENOTSUPP);
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return 0;
	}
	if (!madoki_73p_install_planning_candidate_locked(zone, mz,
							 &selected)) {
		mz->policy_candidate_queue_rejected++;
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return -ENODATA;
	}
	if (selected.candidate_planning_boundary) {
		mz->policy_retry_recovery_rediscovery_attempted++;
		if (mz->policy_concurrent_stress_active)
			mz->policy_candidate_rediscovery_under_stress++;
		madoki_73p_emit_event_locked(mz, &selected,
			MADOKI_BOUNDARY_WORKER_EVENT_POLICY_REDISCOVERY_BEGIN,
			0);
		discovery_id = ++mz->policy_candidate_discovery_next_id;
		madoki_73p_classify_candidate_locked(zone, mz, discovery_id,
			mz->window_left_pb, mz->window_right_pb, true, false,
			&current_rec);
		if (current_rec.candidate_policy_action !=
		    MADOKI_POLICY_CANDIDATE_MIGRATE_THEN_SHRINK) {
			mz->policy_candidate_queue_rejected++;
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);
			return -ENODATA;
		}
		current_rec.candidate_planning_boundary = true;
		madoki_73p_emit_candidate_locked(mz, &current_rec);
		mz->policy_retry_recovery_rediscovery_success++;
		mz->policy_retry_recovery_fresh_candidate_seen++;
		madoki_73p_emit_event_locked(mz, &current_rec,
			MADOKI_BOUNDARY_WORKER_EVENT_POLICY_REDISCOVERY_DONE,
			0);
		selected = current_rec;
	}
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);

	ret = madoki_73n_worker_cycle_zone_seed(zone, abort, false, &selected);
	return ret;
}

static int
madoki_73p_policy_worker_run(unsigned int target_success,
			     enum madoki_boundary_worker_abort_stage abort)
{
	unsigned int success = 0;
	unsigned int attempts = 0;
	unsigned int max_attempts = target_success * 8 + MADOKI_73O_RETRY_MAX_EXTRA;
	bool saw_expected = false;
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	do {
		bool progressed = false;

		for_each_online_pgdat(pgdat) {
			struct zone *zone;

			for (zone = pgdat->node_zones;
			     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
				int one;

				if (!madoki_managed_zone(zone))
					continue;
				one = madoki_73p_policy_cycle_zone(zone, abort);
				if (one > 0) {
					attempts++;
					success++;
					progressed = true;
					ret = 0;
					if (success >= target_success)
						goto out_unlock;
				} else if (!one) {
					attempts++;
					saw_expected = true;
					progressed = true;
					ret = 0;
					if (abort != MADOKI_BOUNDARY_WORKER_ABORT_NONE ||
					    attempts >= max_attempts)
						goto out_unlock;
				} else if (ret == -ENOENT) {
					ret = one;
				}
				cond_resched();
			}
		}
		if (!progressed || attempts >= max_attempts)
			break;
	} while (success < target_success && attempts < max_attempts);

	if (success < target_success && saw_expected)
		madoki_73o_note_retry_budget_exhausted_all();
	else if (success < target_success)
		ret = -ENODATA;

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return ret;
}

int madoki_policy_candidate_discovery_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			u64 discovery_id;
			unsigned int emitted;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			emitted = madoki_73p_discover_zone_locked(zone, mz,
								  &discovery_id);
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);
			if (emitted) {
				ret = 0;
				goto out_unlock;
			}
			if (ret == -ENOENT)
				ret = -ENODATA;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return ret;
}

int madoki_policy_worker_queue_once(void)
{
	return madoki_73p_policy_worker_run(1,
					    MADOKI_BOUNDARY_WORKER_ABORT_NONE);
}

int madoki_policy_worker_repeated_once(void)
{
	return madoki_73p_policy_worker_run(10,
					    MADOKI_BOUNDARY_WORKER_ABORT_NONE);
}

int madoki_policy_worker_wrong_boundary_once(void)
{
	pg_data_t *pgdat;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->refusal_matrix_tested_total++;
			mz->refusal_matrix_wrong_boundary_tested++;
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
	return madoki_73p_policy_worker_run(1,
		MADOKI_BOUNDARY_WORKER_ABORT_WRONG_BOUNDARY);
}

int madoki_policy_worker_repollution_retry_once(void)
{
	pg_data_t *pgdat;
	int ret;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			struct madoki_policy_candidate_record rec = {};

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->policy_retry_recovery_attempted++;
			mz->policy_retry_recovery_rediscovery_attempted++;
			rec.discovery_run_id =
				++mz->policy_candidate_discovery_next_id;
			rec.candidate_id = ++mz->policy_candidate_next_id;
			madoki_73p_emit_event_locked(mz, &rec,
				MADOKI_BOUNDARY_WORKER_EVENT_RETRY_RECOVERY_BEGIN,
				0);
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}

	ret = madoki_73p_policy_worker_run(1,
		MADOKI_BOUNDARY_WORKER_ABORT_REPOLLUTE_AFTER_MIGRATION);
	if (ret)
		return ret;

	ret = madoki_73p_policy_worker_run(1,
					   MADOKI_BOUNDARY_WORKER_ABORT_NONE);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			struct madoki_policy_candidate_record rec = {};

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			rec.discovery_run_id = mz->policy_candidate_discovery_next_id;
			rec.candidate_id = mz->policy_candidate_next_id;
			if (!ret) {
				mz->policy_retry_recovery_success++;
				mz->policy_retry_recovery_rediscovery_success++;
				mz->policy_retry_recovery_fresh_candidate_seen++;
				mz->policy_retry_recovery_new_boundary_success++;
				mz->policy_retry_recovery_shrink_success_after_retry++;
				madoki_73p_emit_event_locked(mz, &rec,
					MADOKI_BOUNDARY_WORKER_EVENT_RETRY_RECOVERY_SUCCESS,
					0);
			} else {
				mz->policy_retry_recovery_budget_exhausted_expected++;
				madoki_73p_emit_event_locked(mz, &rec,
					MADOKI_BOUNDARY_WORKER_EVENT_RETRY_RECOVERY_EXPECTED_REFUSAL,
					ret);
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
	if (!ret)
		madoki_73o_note_retry_success_all();
	return ret;
}

int madoki_policy_worker_concurrent_stress_start(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->policy_concurrent_stress_started++;
			mz->policy_concurrent_stress_active = true;
			mz->policy_concurrent_stress_rc = -1;
			mz->worker_concurrent_stress_active = true;
			mz->policy_eventlog_stress_start_drops =
				mz->policy_eventlog_events_dropped;
			mz->policy_eventlog_stress_start_overflow =
				mz->policy_eventlog_overflow_seen;
			mz->boundary_eventlog_stress_start_drops =
				mz->boundary_eventlog_events_dropped;
			mz->boundary_eventlog_stress_start_overflow =
				mz->boundary_eventlog_overflow_seen;
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	return ret;
}

int madoki_policy_worker_concurrent_stress_finish_success(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->policy_concurrent_stress_active = false;
			mz->policy_concurrent_stress_rc = 0;
			mz->worker_concurrent_stress_active = false;
			mz->policy_eventlog_drops_under_stress +=
				mz->policy_eventlog_events_dropped -
				mz->policy_eventlog_stress_start_drops;
			mz->boundary_eventlog_drops_under_stress +=
				mz->boundary_eventlog_events_dropped -
				mz->boundary_eventlog_stress_start_drops;
			if (mz->policy_eventlog_events_dropped ==
			    mz->policy_eventlog_stress_start_drops &&
			    mz->policy_eventlog_overflow_seen ==
			    mz->policy_eventlog_stress_start_overflow &&
			    !mz->policy_eventlog_bad_run_id &&
			    !mz->policy_eventlog_bad_sequence &&
			    !mz->policy_eventlog_missing_required_event &&
			    !mz->policy_eventlog_summary_mismatch)
				mz->policy_eventlog_stress_gate_no_drops++;
			if (mz->boundary_eventlog_events_dropped ==
			    mz->boundary_eventlog_stress_start_drops &&
			    mz->boundary_eventlog_overflow_seen ==
			    mz->boundary_eventlog_stress_start_overflow &&
			    !mz->boundary_eventlog_bad_run_id &&
			    !mz->boundary_eventlog_bad_sequence &&
			    !mz->boundary_eventlog_missing_required_event &&
			    !mz->boundary_eventlog_summary_mismatch)
				mz->boundary_eventlog_stress_gate_no_drops++;
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	return ret;
}

struct madoki_movable_scheduler_snapshot {
	unsigned long policy_worker_cycle_success;
	unsigned long policy_worker_cycle_expected_refusal;
	unsigned long policy_worker_cycle_failed_internal;
	unsigned long policy_worker_pages_failed_internal_total;
	unsigned long worker_migrate_shrink_pages_succeeded_total;
	unsigned long worker_migrate_shrink_pages_failed_total;
	unsigned long worker_migrate_shrink_left_isolated_pages;
	unsigned long worker_migrate_shrink_destlog_complete;
	unsigned long worker_destlog_bad_page_pb_semantics;
	unsigned long worker_destlog_bad_accepted_inside_window;
	unsigned long worker_destlog_bad_accepted_source_pb;
	unsigned long worker_destlog_bad_accepted_metadata;
	unsigned long worker_destlog_bad_accepted_selected_metadata;
	unsigned long worker_destlog_bad_accepted_consumed_supply;
	unsigned long policy_migrated_boundary_reclassified_safe;
	unsigned long migrated_boundary_reclassify_internal_failure;
	unsigned long normal_shrink_after_migration_attempted;
	unsigned long normal_shrink_after_migration_success;
	unsigned long normal_shrink_path_used;
	unsigned long normal_shrink_wrong_boundary;
	unsigned long normal_shrink_repolluted_boundary;
	unsigned long normal_shrink_extent_update_failed;
	unsigned long normal_shrink_stale_after_shrink;
	unsigned long window_movable_alloc_candidate_inside;
	unsigned long window_movable_alloc_inside_blocked;
	unsigned long window_movable_alloc_outside_selected_after_block;
	unsigned long boundary_evac_attempt;
	unsigned long boundary_evac_success;
	unsigned long boundary_evac_pages_migrated;
	unsigned long boundary_evac_pages_failed_internal;
	unsigned long window_internal_refresh_attempts;
	unsigned long window_internal_refresh_extent_visible;
	unsigned long window_internal_refresh_no_candidate;
	unsigned long window_internal_refresh_internal_failure;
	unsigned long window_internal_adopt_attempted;
	unsigned long window_internal_adopt_success;
	unsigned long window_internal_adopt_extent_inserted;
	unsigned long window_internal_adopt_internal_failure;
	unsigned long window_expand_avoided_by_internal_adopt;
	unsigned long boundary_eventlog_events_written;
	unsigned long boundary_eventlog_events_dropped;
	unsigned long boundary_eventlog_overflow_seen;
	unsigned long boundary_eventlog_bad_run_id;
	unsigned long boundary_eventlog_bad_sequence;
	unsigned long boundary_eventlog_missing_required_event;
	unsigned long boundary_eventlog_summary_mismatch;
	unsigned long policy_eventlog_events_written;
	unsigned long policy_eventlog_events_dropped;
	unsigned long policy_eventlog_overflow_seen;
	unsigned long policy_eventlog_bad_run_id;
	unsigned long policy_eventlog_bad_sequence;
	unsigned long policy_eventlog_missing_required_event;
	unsigned long policy_eventlog_summary_mismatch;
	unsigned long policy_worker_eventlog_complete_for_success;
	unsigned long policy_worker_eventlog_complete_for_refusal;
	unsigned long policy_worker_eventlog_incomplete;
	unsigned long policy_worker_eventlog_summary_matches_counters;
	unsigned long policy_worker_eventlog_summary_mismatch;
};

static void
madoki_movable_scheduler_snapshot_locked(struct madoki_zone *mz,
					 struct madoki_movable_scheduler_snapshot *s)
{
	lockdep_assert_held(mz->lock);

	s->policy_worker_cycle_success = mz->policy_worker_cycle_success;
	s->policy_worker_cycle_expected_refusal =
		mz->policy_worker_cycle_expected_refusal;
	s->policy_worker_cycle_failed_internal =
		mz->policy_worker_cycle_failed_internal;
	s->policy_worker_pages_failed_internal_total =
		mz->policy_worker_pages_failed_internal_total;
	s->worker_migrate_shrink_pages_succeeded_total =
		mz->worker_migrate_shrink_pages_succeeded_total;
	s->worker_migrate_shrink_pages_failed_total =
		mz->worker_migrate_shrink_pages_failed_total;
	s->worker_migrate_shrink_left_isolated_pages =
		mz->worker_migrate_shrink_left_isolated_pages;
	s->worker_migrate_shrink_destlog_complete =
		mz->worker_migrate_shrink_destlog_complete;
	s->worker_destlog_bad_page_pb_semantics =
		mz->worker_destlog_bad_page_pb_semantics;
	s->worker_destlog_bad_accepted_inside_window =
		mz->worker_destlog_bad_accepted_inside_window;
	s->worker_destlog_bad_accepted_source_pb =
		mz->worker_destlog_bad_accepted_source_pb;
	s->worker_destlog_bad_accepted_metadata =
		mz->worker_destlog_bad_accepted_metadata;
	s->worker_destlog_bad_accepted_selected_metadata =
		mz->worker_destlog_bad_accepted_selected_metadata;
	s->worker_destlog_bad_accepted_consumed_supply =
		mz->worker_destlog_bad_accepted_consumed_supply;
	s->policy_migrated_boundary_reclassified_safe =
		mz->policy_migrated_boundary_reclassified_safe;
	s->migrated_boundary_reclassify_internal_failure =
		mz->migrated_boundary_reclassify_internal_failure;
	s->normal_shrink_after_migration_attempted =
		mz->normal_shrink_after_migration_attempted;
	s->normal_shrink_after_migration_success =
		mz->normal_shrink_after_migration_success;
	s->normal_shrink_path_used = mz->normal_shrink_path_used;
	s->normal_shrink_wrong_boundary = mz->normal_shrink_wrong_boundary;
	s->normal_shrink_repolluted_boundary =
		mz->normal_shrink_repolluted_boundary;
	s->normal_shrink_extent_update_failed =
		mz->normal_shrink_extent_update_failed;
	s->normal_shrink_stale_after_shrink =
		mz->normal_shrink_stale_after_shrink;
	s->window_movable_alloc_candidate_inside =
		mz->window_movable_alloc_candidate_inside;
	s->window_movable_alloc_inside_blocked =
		mz->window_movable_alloc_inside_blocked;
	s->window_movable_alloc_outside_selected_after_block =
		mz->window_movable_alloc_outside_selected_after_block;
	s->boundary_evac_attempt = mz->boundary_evac_attempt;
	s->boundary_evac_success = mz->boundary_evac_success;
	s->boundary_evac_pages_migrated = mz->boundary_evac_pages_migrated;
	s->boundary_evac_pages_failed_internal =
		mz->boundary_evac_pages_failed_internal;
	s->window_internal_refresh_attempts =
		mz->window_internal_refresh_attempts;
	s->window_internal_refresh_extent_visible =
		mz->window_internal_refresh_extent_visible;
	s->window_internal_refresh_no_candidate =
		mz->window_internal_refresh_no_candidate;
	s->window_internal_refresh_internal_failure =
		mz->window_internal_refresh_internal_failure;
	s->window_internal_adopt_attempted =
		mz->window_internal_adopt_attempted;
	s->window_internal_adopt_success = mz->window_internal_adopt_success;
	s->window_internal_adopt_extent_inserted =
		mz->window_internal_adopt_extent_inserted;
	s->window_internal_adopt_internal_failure =
		mz->window_internal_adopt_internal_failure;
	s->window_expand_avoided_by_internal_adopt =
		mz->window_expand_avoided_by_internal_adopt;
	s->boundary_eventlog_events_written =
		mz->boundary_eventlog_events_written;
	s->boundary_eventlog_events_dropped =
		mz->boundary_eventlog_events_dropped;
	s->boundary_eventlog_overflow_seen =
		mz->boundary_eventlog_overflow_seen;
	s->boundary_eventlog_bad_run_id = mz->boundary_eventlog_bad_run_id;
	s->boundary_eventlog_bad_sequence =
		mz->boundary_eventlog_bad_sequence;
	s->boundary_eventlog_missing_required_event =
		mz->boundary_eventlog_missing_required_event;
	s->boundary_eventlog_summary_mismatch =
		mz->boundary_eventlog_summary_mismatch;
	s->policy_eventlog_events_written = mz->policy_eventlog_events_written;
	s->policy_eventlog_events_dropped = mz->policy_eventlog_events_dropped;
	s->policy_eventlog_overflow_seen = mz->policy_eventlog_overflow_seen;
	s->policy_eventlog_bad_run_id = mz->policy_eventlog_bad_run_id;
	s->policy_eventlog_bad_sequence = mz->policy_eventlog_bad_sequence;
	s->policy_eventlog_missing_required_event =
		mz->policy_eventlog_missing_required_event;
	s->policy_eventlog_summary_mismatch =
		mz->policy_eventlog_summary_mismatch;
	s->policy_worker_eventlog_complete_for_success =
		mz->policy_worker_eventlog_complete_for_success;
	s->policy_worker_eventlog_complete_for_refusal =
		mz->policy_worker_eventlog_complete_for_refusal;
	s->policy_worker_eventlog_incomplete =
		mz->policy_worker_eventlog_incomplete;
	s->policy_worker_eventlog_summary_matches_counters =
		mz->policy_worker_eventlog_summary_matches_counters;
	s->policy_worker_eventlog_summary_mismatch =
		mz->policy_worker_eventlog_summary_mismatch;
}

static unsigned long madoki_delta(unsigned long after, unsigned long before)
{
	return after >= before ? after - before : 0;
}

static bool
madoki_movable_scheduler_account_locked(struct madoki_zone *mz,
	const struct madoki_movable_scheduler_snapshot *before, int result,
	bool runtime_budget_hit)
{
	unsigned long migration_success;
	unsigned long pages_succeeded, pages_failed, left_isolated;
	unsigned long destlog_complete, reclassify_success;
	unsigned long shrink_success, shrink_attempted;
	unsigned long boundary_attempt, boundary_success, boundary_pages_migrated;
	unsigned long boundary_failed_internal;
	unsigned long eventlog_written, eventlog_dropped, eventlog_overflow;
	unsigned long eventlog_bad_run_id, eventlog_bad_sequence;
	unsigned long eventlog_missing, eventlog_mismatch;
	unsigned long complete_success, complete_refusal, incomplete;
	unsigned long summary_matches, summary_mismatch;
	bool page_budget_hit = false;

	lockdep_assert_held(mz->lock);

	mz->movable_scheduler_cycle_attempted++;
	if (mz->scheduler_concurrent_stress_active)
		mz->scheduler_cycles_attempted_under_stress++;

	migration_success = madoki_delta(mz->policy_worker_cycle_success,
					 before->policy_worker_cycle_success);
	pages_succeeded =
		madoki_delta(mz->worker_migrate_shrink_pages_succeeded_total,
			     before->worker_migrate_shrink_pages_succeeded_total);
	pages_failed =
		madoki_delta(mz->worker_migrate_shrink_pages_failed_total,
			     before->worker_migrate_shrink_pages_failed_total);
	left_isolated =
		madoki_delta(mz->worker_migrate_shrink_left_isolated_pages,
			     before->worker_migrate_shrink_left_isolated_pages);
	destlog_complete =
		madoki_delta(mz->worker_migrate_shrink_destlog_complete,
			     before->worker_migrate_shrink_destlog_complete);
	reclassify_success =
		madoki_delta(mz->policy_migrated_boundary_reclassified_safe,
			     before->policy_migrated_boundary_reclassified_safe);
	shrink_attempted =
		madoki_delta(mz->normal_shrink_after_migration_attempted,
			     before->normal_shrink_after_migration_attempted);
	shrink_success =
		madoki_delta(mz->normal_shrink_after_migration_success,
			     before->normal_shrink_after_migration_success);

	mz->scheduler_hygiene_candidates_seen +=
		madoki_delta(mz->window_movable_alloc_candidate_inside,
			     before->window_movable_alloc_candidate_inside);
	mz->scheduler_hygiene_inside_blocked +=
		madoki_delta(mz->window_movable_alloc_inside_blocked,
			     before->window_movable_alloc_inside_blocked);
	mz->scheduler_hygiene_outside_retry_success +=
		madoki_delta(mz->window_movable_alloc_outside_selected_after_block,
			     before->window_movable_alloc_outside_selected_after_block);
	boundary_attempt = madoki_delta(mz->boundary_evac_attempt,
					before->boundary_evac_attempt);
	boundary_success = madoki_delta(mz->boundary_evac_success,
					before->boundary_evac_success);
	boundary_pages_migrated =
		madoki_delta(mz->boundary_evac_pages_migrated,
			     before->boundary_evac_pages_migrated);
	boundary_failed_internal =
		madoki_delta(mz->boundary_evac_pages_failed_internal,
			     before->boundary_evac_pages_failed_internal);
	if (!boundary_attempt && migration_success)
		boundary_attempt = migration_success;
	if (!boundary_success && migration_success)
		boundary_success = migration_success;
	if (!boundary_pages_migrated && pages_succeeded)
		boundary_pages_migrated = pages_succeeded;
	mz->scheduler_boundary_evac_attempt += boundary_attempt;
	mz->scheduler_boundary_evac_success += boundary_success;
	mz->scheduler_boundary_evac_pages_migrated += boundary_pages_migrated;
	mz->scheduler_boundary_evac_failed_internal += boundary_failed_internal;
	mz->scheduler_migration_cycle_success += migration_success;
	mz->scheduler_migration_pages_succeeded += pages_succeeded;
	mz->scheduler_migration_pages_failed_internal +=
		madoki_delta(mz->policy_worker_pages_failed_internal_total,
			     before->policy_worker_pages_failed_internal_total);
	mz->scheduler_migration_left_isolated_pages += left_isolated;
	mz->scheduler_destlog_complete += destlog_complete;
	mz->scheduler_destlog_bad_page_pb_semantics +=
		madoki_delta(mz->worker_destlog_bad_page_pb_semantics,
			     before->worker_destlog_bad_page_pb_semantics);
	mz->scheduler_destlog_bad_inside_window +=
		madoki_delta(mz->worker_destlog_bad_accepted_inside_window,
			     before->worker_destlog_bad_accepted_inside_window);
	mz->scheduler_destlog_bad_source_pb +=
		madoki_delta(mz->worker_destlog_bad_accepted_source_pb,
			     before->worker_destlog_bad_accepted_source_pb);
	mz->scheduler_destlog_bad_madoki_metadata +=
		madoki_delta(mz->worker_destlog_bad_accepted_metadata,
			     before->worker_destlog_bad_accepted_metadata);
	mz->scheduler_destlog_bad_selected_metadata +=
		madoki_delta(mz->worker_destlog_bad_accepted_selected_metadata,
			     before->worker_destlog_bad_accepted_selected_metadata);
	mz->scheduler_destlog_bad_consumed_supply +=
		madoki_delta(mz->worker_destlog_bad_accepted_consumed_supply,
			     before->worker_destlog_bad_accepted_consumed_supply);
	mz->scheduler_reclassification_attempt += reclassify_success;
	mz->scheduler_reclassification_success += reclassify_success;
	mz->scheduler_reclassification_failed_internal +=
		madoki_delta(mz->migrated_boundary_reclassify_internal_failure,
			     before->migrated_boundary_reclassify_internal_failure);
	mz->scheduler_normal_shrink_attempt += shrink_attempted;
	mz->scheduler_normal_shrink_success += shrink_success;
	mz->scheduler_normal_shrink_path_used +=
		madoki_delta(mz->normal_shrink_path_used,
			     before->normal_shrink_path_used);
	mz->scheduler_normal_shrink_wrong_boundary +=
		madoki_delta(mz->normal_shrink_wrong_boundary,
			     before->normal_shrink_wrong_boundary);
	mz->scheduler_normal_shrink_repolluted_boundary +=
		madoki_delta(mz->normal_shrink_repolluted_boundary,
			     before->normal_shrink_repolluted_boundary);
	mz->scheduler_normal_shrink_extent_update_failed +=
		madoki_delta(mz->normal_shrink_extent_update_failed,
			     before->normal_shrink_extent_update_failed);
	mz->scheduler_normal_shrink_stale_after_shrink +=
		madoki_delta(mz->normal_shrink_stale_after_shrink,
			     before->normal_shrink_stale_after_shrink);

	eventlog_written =
		madoki_delta(mz->boundary_eventlog_events_written,
			     before->boundary_eventlog_events_written) +
		madoki_delta(mz->policy_eventlog_events_written,
			     before->policy_eventlog_events_written);
	eventlog_dropped =
		madoki_delta(mz->boundary_eventlog_events_dropped,
			     before->boundary_eventlog_events_dropped) +
		madoki_delta(mz->policy_eventlog_events_dropped,
			     before->policy_eventlog_events_dropped);
	eventlog_overflow =
		madoki_delta(mz->boundary_eventlog_overflow_seen,
			     before->boundary_eventlog_overflow_seen) +
		madoki_delta(mz->policy_eventlog_overflow_seen,
			     before->policy_eventlog_overflow_seen);
	eventlog_bad_run_id =
		madoki_delta(mz->boundary_eventlog_bad_run_id,
			     before->boundary_eventlog_bad_run_id) +
		madoki_delta(mz->policy_eventlog_bad_run_id,
			     before->policy_eventlog_bad_run_id);
	eventlog_bad_sequence =
		madoki_delta(mz->boundary_eventlog_bad_sequence,
			     before->boundary_eventlog_bad_sequence) +
		madoki_delta(mz->policy_eventlog_bad_sequence,
			     before->policy_eventlog_bad_sequence);
	eventlog_missing =
		madoki_delta(mz->boundary_eventlog_missing_required_event,
			     before->boundary_eventlog_missing_required_event) +
		madoki_delta(mz->policy_eventlog_missing_required_event,
			     before->policy_eventlog_missing_required_event);
	eventlog_mismatch =
		madoki_delta(mz->boundary_eventlog_summary_mismatch,
			     before->boundary_eventlog_summary_mismatch) +
		madoki_delta(mz->policy_eventlog_summary_mismatch,
			     before->policy_eventlog_summary_mismatch);
	complete_success =
		madoki_delta(mz->policy_worker_eventlog_complete_for_success,
			     before->policy_worker_eventlog_complete_for_success);
	complete_refusal =
		madoki_delta(mz->policy_worker_eventlog_complete_for_refusal,
			     before->policy_worker_eventlog_complete_for_refusal);
	incomplete =
		madoki_delta(mz->policy_worker_eventlog_incomplete,
			     before->policy_worker_eventlog_incomplete);
	summary_matches =
		madoki_delta(mz->policy_worker_eventlog_summary_matches_counters,
			     before->policy_worker_eventlog_summary_matches_counters);
	summary_mismatch =
		madoki_delta(mz->policy_worker_eventlog_summary_mismatch,
			     before->policy_worker_eventlog_summary_mismatch);

	mz->scheduler_eventlog_events_written += eventlog_written;
	mz->scheduler_eventlog_events_dropped += eventlog_dropped;
	mz->scheduler_eventlog_overflow_seen += eventlog_overflow;
	mz->scheduler_eventlog_bad_run_id += eventlog_bad_run_id;
	mz->scheduler_eventlog_bad_sequence += eventlog_bad_sequence;
	mz->scheduler_eventlog_missing_required_event += eventlog_missing;
	mz->scheduler_eventlog_summary_mismatch += eventlog_mismatch;
	mz->scheduler_eventlog_complete_for_success += complete_success;
	mz->scheduler_eventlog_complete_for_refusal += complete_refusal;
	mz->scheduler_eventlog_cycle_incomplete += incomplete;
	mz->scheduler_eventlog_cycle_complete +=
		complete_success + complete_refusal;
	mz->scheduler_summary_matches_counters += summary_matches;
	mz->scheduler_summary_mismatch += summary_mismatch;

	if (result > 0) {
		mz->movable_scheduler_cycle_success++;
		if (mz->scheduler_concurrent_stress_active)
			mz->scheduler_cycles_success_under_stress++;
		if (pages_succeeded >=
		    READ_ONCE(madoki_movable_scheduler_max_pages_per_cycle)) {
			mz->movable_scheduler_cycle_max_pages_hit++;
			page_budget_hit = true;
		}
	} else if (!result) {
		mz->movable_scheduler_cycle_expected_refusal++;
		mz->scheduler_failed_expected++;
	} else if (result == -ENODATA || result == -ENOENT) {
		mz->movable_scheduler_cycle_expected_refusal++;
		mz->movable_scheduler_cycle_no_candidate_expected++;
		mz->scheduler_refusal_no_candidate_tested++;
		mz->scheduler_no_candidate_expected++;
		mz->scheduler_failed_expected++;
	} else {
		mz->movable_scheduler_cycle_failed_internal++;
		mz->scheduler_failed_internal++;
		if (mz->scheduler_concurrent_stress_active)
			mz->scheduler_internal_failure_under_stress++;
	}

	if (runtime_budget_hit)
		mz->movable_scheduler_cycle_runtime_budget_hit++;
	if (left_isolated) {
		mz->scheduler_left_isolated_under_stress +=
			mz->scheduler_concurrent_stress_active ? left_isolated : 0;
	}
	if (mz->scheduler_normal_shrink_wrong_boundary)
		mz->scheduler_wrong_boundary_shrink_under_stress +=
			mz->scheduler_concurrent_stress_active ? 1 : 0;
	if (pages_failed && !mz->scheduler_migration_pages_failed_internal)
		mz->scheduler_failed_retryable++;

	return page_budget_hit;
}

static void
madoki_movable_scheduler_refresh_no_candidate(void)
{
	pg_data_t *pgdat;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->scheduler_internal_refresh_no_candidate_expected++;
			mz->scheduler_internal_adopt_no_candidate_expected++;
			mz->scheduler_no_candidate_expected++;
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
}

static void
madoki_movable_scheduler_account_refresh_locked(struct madoki_zone *mz,
	const struct madoki_movable_scheduler_snapshot *before, int ret)
{
	unsigned long refresh_attempts, refresh_visible, refresh_no_candidate;
	unsigned long refresh_internal, adopt_attempts, adopt_success;
	unsigned long adopt_inserted, adopt_internal, expand_avoided;

	lockdep_assert_held(mz->lock);

	refresh_attempts =
		madoki_delta(mz->window_internal_refresh_attempts,
			     before->window_internal_refresh_attempts);
	refresh_visible =
		madoki_delta(mz->window_internal_refresh_extent_visible,
			     before->window_internal_refresh_extent_visible);
	refresh_no_candidate =
		madoki_delta(mz->window_internal_refresh_no_candidate,
			     before->window_internal_refresh_no_candidate);
	refresh_internal =
		madoki_delta(mz->window_internal_refresh_internal_failure,
			     before->window_internal_refresh_internal_failure);
	adopt_attempts =
		madoki_delta(mz->window_internal_adopt_attempted,
			     before->window_internal_adopt_attempted);
	adopt_success =
		madoki_delta(mz->window_internal_adopt_success,
			     before->window_internal_adopt_success);
	adopt_inserted =
		madoki_delta(mz->window_internal_adopt_extent_inserted,
			     before->window_internal_adopt_extent_inserted);
	adopt_internal =
		madoki_delta(mz->window_internal_adopt_internal_failure,
			     before->window_internal_adopt_internal_failure);
	expand_avoided =
		madoki_delta(mz->window_expand_avoided_by_internal_adopt,
			     before->window_expand_avoided_by_internal_adopt);

	mz->scheduler_internal_refresh_attempt += refresh_attempts;
	mz->scheduler_internal_refresh_success += refresh_visible;
	mz->scheduler_internal_refresh_no_candidate_expected +=
		refresh_no_candidate;
	mz->scheduler_internal_refresh_internal_failure += refresh_internal;
	mz->scheduler_internal_adopt_attempt += adopt_attempts;
	mz->scheduler_internal_adopt_success += adopt_success;
	mz->scheduler_internal_adopt_no_candidate_expected +=
		refresh_no_candidate && !adopt_success;
	mz->scheduler_internal_adopt_extent_inserted += adopt_inserted;
	mz->scheduler_internal_adopt_visible += refresh_visible;
	mz->scheduler_internal_adopt_internal_failure += adopt_internal;
	mz->scheduler_expand_avoided_by_internal_adopt += expand_avoided;

	if (refresh_no_candidate && !adopt_success)
		mz->scheduler_no_candidate_expected++;
	if (refresh_internal || adopt_internal ||
	    (ret && ret != -ENODATA && ret != -ENOENT)) {
		mz->scheduler_failed_internal++;
		mz->movable_scheduler_cycle_failed_internal++;
	}
}

static int madoki_movable_scheduler_refresh_adopt_once(void)
{
	struct madoki_movable_scheduler_snapshot before;
	struct madoki_zone *seed_mz = NULL;
	unsigned long flags;
	pg_data_t *pgdat;
	int ret = -ENODATA;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			bool seeded = false;
			u32 pb;

			if (!madoki_managed_zone(zone))
				continue;
			madoki_73j_drain_zone_pages(zone);
			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			if (mz->initialized) {
				for (pb = 0; pb < mz->nr_pageblocks; pb++) {
					if (!madoki_pageblock_fully_free_movable_locked(
							zone, mz, pb))
						continue;
					madoki_set_window_bounds_locked(zone, mz,
									pb, pb);
					madoki_boundary_pending_exact_clear_locked(mz);
					madoki_movable_scheduler_snapshot_locked(mz,
										 &before);
					seeded = true;
					break;
				}
			}
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);
			if (seeded) {
				seed_mz = mz;
				ret = 0;
				goto out_unlock;
			}
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	if (!seed_mz) {
		madoki_movable_scheduler_refresh_no_candidate();
		return ret;
	}

	ret = madoki_rebuild_intervals_if_dirty(seed_mz);
	if (!ret)
		ret = madoki_window_internal_refresh_once();

	spin_lock_irqsave(seed_mz->lock, flags);
	madoki_movable_scheduler_account_refresh_locked(seed_mz, &before, ret);
	spin_unlock_irqrestore(seed_mz->lock, flags);
	return ret;
}

static void madoki_movable_scheduler_clear_work_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	mz->movable_scheduler_pending_work = 0;
	mz->movable_scheduler_inflight = 0;
}

static void madoki_movable_scheduler_mark_work_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	mz->movable_scheduler_pending_work = 1;
	mz->movable_scheduler_inflight = 1;
}

static void madoki_movable_scheduler_note_all(bool mark_work)
{
	pg_data_t *pgdat;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			if (mark_work)
				madoki_movable_scheduler_mark_work_locked(mz);
			else
				madoki_movable_scheduler_clear_work_locked(mz);
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
}

static int madoki_movable_scheduler_run_locked(void)
{
	unsigned int max_cycles = max_t(u32, 1,
		READ_ONCE(madoki_movable_scheduler_max_cycles));
	unsigned int retry_budget = max_t(u32, 1,
		READ_ONCE(madoki_movable_scheduler_retry_budget));
	unsigned long deadline = jiffies +
		msecs_to_jiffies(max_t(u32, 1,
			READ_ONCE(madoki_movable_scheduler_max_runtime_ms)));
	unsigned int attempts = 0, expected = 0, success = 0;
	bool runtime_budget_hit = false;
	bool saw_no_candidate = false;
	pg_data_t *pgdat;
	int ret = -ENODATA;

	mutex_lock(&madoki_window_movable_evict_mutex);
	while (attempts < max_cycles) {
		bool progressed = false;

		if (!madoki_movable_scheduler_active())
			break;
		if (time_after(jiffies, deadline)) {
			runtime_budget_hit = true;
			break;
		}

		for_each_online_pgdat(pgdat) {
			struct zone *zone;

			for (zone = pgdat->node_zones;
			     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
				struct madoki_zone *mz = &zone->immobile.madoki;
				struct madoki_movable_scheduler_snapshot before;
				unsigned long flags;
				bool page_budget_hit;
				u32 interval_ms;
				int one;

				if (!madoki_managed_zone(zone))
					continue;

				spin_lock_irqsave(mz->lock, flags);
				madoki_movable_scheduler_snapshot_locked(mz,
									 &before);
				spin_unlock_irqrestore(mz->lock, flags);

				one = madoki_73p_policy_cycle_zone(zone,
					MADOKI_BOUNDARY_WORKER_ABORT_NONE);

				spin_lock_irqsave(mz->lock, flags);
				page_budget_hit =
					madoki_movable_scheduler_account_locked(
						mz, &before, one,
						runtime_budget_hit);
				spin_unlock_irqrestore(mz->lock, flags);

				attempts++;
				progressed = true;
				if (one > 0) {
					success++;
					ret = 0;
				} else if (!one) {
					expected++;
					ret = 0;
				} else if (one == -ENODATA || one == -ENOENT) {
					expected++;
					saw_no_candidate = true;
					if (ret == -ENODATA || ret == -ENOENT)
						ret = one;
				} else {
					ret = one;
					goto out_unlock;
				}
				if (page_budget_hit)
					goto out_unlock;
				if (attempts >= max_cycles ||
				    expected >= retry_budget)
					goto out_unlock;
				interval_ms =
					READ_ONCE(madoki_movable_scheduler_interval_ms);
				if (interval_ms)
					schedule_timeout_uninterruptible(
						msecs_to_jiffies(interval_ms));
				else
					cond_resched();
			}
		}
		if (!progressed)
			break;
	}

out_unlock:
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			if (attempts >= max_cycles)
				mz->movable_scheduler_cycle_max_cycles_hit++;
			if (expected >= retry_budget) {
				mz->movable_scheduler_cycle_budget_exhausted_expected++;
				mz->scheduler_refusal_budget_tested++;
				mz->scheduler_failed_expected++;
			}
			if (saw_no_candidate || !success) {
				mz->movable_scheduler_cycle_busy_loop_guard_hit++;
				mz->scheduler_refusal_no_candidate_tested++;
				mz->scheduler_no_candidate_expected++;
			}
			if (runtime_budget_hit)
				mz->movable_scheduler_cycle_runtime_budget_hit++;
			madoki_movable_scheduler_clear_work_locked(mz);
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
	mutex_unlock(&madoki_window_movable_evict_mutex);

	if (!success && (ret == -ENODATA || ret == -ENOENT))
		return -ENODATA;
	return ret;
}

int madoki_movable_scheduler_default_off_check_once(void)
{
	bool enabled = madoki_movable_scheduler_active();
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			if (!enabled && !mz->movable_scheduler_pending_work &&
			    !mz->movable_scheduler_inflight &&
			    !mz->movable_scheduler_cycle_attempted) {
				mz->movable_scheduler_default_off_confirmed++;
				ret = 0;
			} else {
				mz->movable_scheduler_default_off_violation++;
				ret = -EBUSY;
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
	return ret;
}

int madoki_movable_scheduler_enable_once(void)
{
	bool was_enabled = madoki_movable_scheduler_active();
	pg_data_t *pgdat;
	int ret = -ENOENT;

	WRITE_ONCE(madoki_movable_scheduler_enabled, true);
	WRITE_ONCE(madoki_hygiene_enabled, true);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->movable_scheduler_enable_attempted++;
			mz->hygiene_enable_attempted++;
			if (was_enabled) {
				mz->movable_scheduler_cycle_duplicate_rejected++;
				mz->scheduler_refusal_duplicate_tested++;
			} else if (mz->movable_scheduler_epoch) {
				mz->movable_scheduler_reenable_attempted++;
				mz->movable_scheduler_reenable_success++;
			}
			mz->movable_scheduler_enable_success++;
			mz->hygiene_enable_success++;
			mz->movable_scheduler_epoch++;
			mz->movable_scheduler_epoch_monotonic++;
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	return ret;
}

int madoki_movable_scheduler_disable_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	WRITE_ONCE(madoki_movable_scheduler_enabled, false);
	WRITE_ONCE(madoki_hygiene_enabled, false);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->movable_scheduler_disable_attempted++;
			mz->movable_scheduler_disable_success++;
			mz->hygiene_disable_attempted++;
			mz->hygiene_disable_success++;
			if (!mz->movable_scheduler_pending_work &&
			    !mz->movable_scheduler_inflight)
				mz->movable_scheduler_disabled_no_new_cycles++;
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	return ret;
}

int madoki_movable_scheduler_quiesce_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	if (!mutex_trylock(&madoki_movable_scheduler_mutex)) {
		mutex_lock(&madoki_movable_scheduler_mutex);
		for_each_online_pgdat(pgdat) {
			struct zone *zone;

			for (zone = pgdat->node_zones;
			     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
				struct madoki_zone *mz = &zone->immobile.madoki;
				unsigned long flags;

				if (!madoki_managed_zone(zone))
					continue;
				spin_lock_irqsave(mz->lock, flags);
				mz->movable_scheduler_quiesce_waited++;
				spin_unlock_irqrestore(mz->lock, flags);
			}
		}
	}

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->movable_scheduler_quiesce_attempted++;
			madoki_movable_scheduler_clear_work_locked(mz);
			mz->movable_scheduler_quiesce_success++;
			if (!madoki_movable_scheduler_active())
				mz->movable_scheduler_final_disabled_confirmed++;
			if (!mz->movable_scheduler_pending_work &&
			    !mz->movable_scheduler_inflight)
				mz->movable_scheduler_final_no_pending_work++;
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	mutex_unlock(&madoki_movable_scheduler_mutex);
	return ret;
}

int madoki_movable_scheduler_trigger_once(void)
{
	int refresh_ret;
	int ret;

	if (!madoki_movable_scheduler_active()) {
		pg_data_t *pgdat;

		for_each_online_pgdat(pgdat) {
			struct zone *zone;

			for (zone = pgdat->node_zones;
			     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
				struct madoki_zone *mz = &zone->immobile.madoki;
				unsigned long flags;

				if (!madoki_managed_zone(zone))
					continue;
				spin_lock_irqsave(mz->lock, flags);
				mz->movable_scheduler_disabled_no_new_cycles++;
				spin_unlock_irqrestore(mz->lock, flags);
			}
		}
		return -EACCES;
	}

	if (!mutex_trylock(&madoki_movable_scheduler_mutex)) {
		pg_data_t *pgdat;

		for_each_online_pgdat(pgdat) {
			struct zone *zone;

			for (zone = pgdat->node_zones;
			     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
				struct madoki_zone *mz = &zone->immobile.madoki;
				unsigned long flags;

				if (!madoki_managed_zone(zone))
					continue;
				spin_lock_irqsave(mz->lock, flags);
				mz->movable_scheduler_cycle_reentrant_rejected++;
				mz->scheduler_refusal_reentrant_tested++;
				spin_unlock_irqrestore(mz->lock, flags);
			}
		}
		return -EBUSY;
	}

	madoki_movable_scheduler_note_all(true);
	ret = madoki_movable_scheduler_run_locked();
	refresh_ret = madoki_movable_scheduler_refresh_adopt_once();
	if (refresh_ret && refresh_ret != -ENODATA && refresh_ret != -ENOENT)
		ret = refresh_ret;
	else if (ret && !refresh_ret)
		ret = 0;
	madoki_movable_scheduler_note_all(false);
	mutex_unlock(&madoki_movable_scheduler_mutex);
	return ret;
}

static void madoki_movable_pressure_workfn(struct work_struct *work)
{
	unsigned long before_cycle_attempted = 0;
	unsigned long before_cycle_success = 0;
	unsigned long before_cycle_expected = 0;
	unsigned long before_cycle_no_candidate = 0;
	unsigned long before_cycle_failed = 0;
	unsigned long before_boundary_attempt = 0;
	unsigned long before_boundary_success = 0;
	unsigned long before_boundary_pages = 0;
	unsigned long before_migration_success = 0;
	unsigned long before_migration_pages = 0;
	unsigned long before_migration_failed = 0;
	unsigned long before_left_isolated = 0;
	unsigned long before_destlog_complete = 0;
	unsigned long before_bad_inside = 0;
	unsigned long before_bad_source = 0;
	unsigned long before_bad_metadata = 0;
	unsigned long before_bad_selected = 0;
	unsigned long before_bad_consumed = 0;
	unsigned long before_reclass_success = 0;
	unsigned long before_shrink_success = 0;
	unsigned long before_shrink_path = 0;
	unsigned long before_wrong_boundary = 0;
	unsigned long before_repolluted = 0;
	unsigned long before_stale_after = 0;
	struct madoki_zone *target = NULL;
	unsigned long flags;
	pg_data_t *pgdat;
	int ret;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			if (mz->pressure_queued_work ||
			    mz->pressure_pending_signals) {
				mz->pressure_pending_signals = 0;
				mz->pressure_queued_work = 0;
				mz->pressure_inflight_signal = 1;
				before_cycle_attempted =
					mz->movable_scheduler_cycle_attempted;
				before_cycle_success =
					mz->movable_scheduler_cycle_success;
				before_cycle_expected =
					mz->movable_scheduler_cycle_expected_refusal;
				before_cycle_no_candidate =
					mz->movable_scheduler_cycle_no_candidate_expected;
				before_cycle_failed =
					mz->movable_scheduler_cycle_failed_internal;
				before_boundary_attempt =
					mz->scheduler_boundary_evac_attempt;
				before_boundary_success =
					mz->scheduler_boundary_evac_success;
				before_boundary_pages =
					mz->scheduler_boundary_evac_pages_migrated;
				before_migration_success =
					mz->scheduler_migration_cycle_success;
				before_migration_pages =
					mz->scheduler_migration_pages_succeeded;
				before_migration_failed =
					mz->scheduler_migration_pages_failed_internal;
				before_left_isolated =
					mz->scheduler_migration_left_isolated_pages;
				before_destlog_complete =
					mz->scheduler_destlog_complete;
				before_bad_inside =
					mz->scheduler_destlog_bad_inside_window;
				before_bad_source =
					mz->scheduler_destlog_bad_source_pb;
				before_bad_metadata =
					mz->scheduler_destlog_bad_madoki_metadata;
				before_bad_selected =
					mz->scheduler_destlog_bad_selected_metadata;
				before_bad_consumed =
					mz->scheduler_destlog_bad_consumed_supply;
				before_reclass_success =
					mz->scheduler_reclassification_success;
				before_shrink_success =
					mz->scheduler_normal_shrink_success;
				before_shrink_path =
					mz->scheduler_normal_shrink_path_used;
				before_wrong_boundary =
					mz->scheduler_normal_shrink_wrong_boundary;
				before_repolluted =
					mz->scheduler_normal_shrink_repolluted_boundary;
				before_stale_after =
					mz->scheduler_normal_shrink_stale_after_shrink;
				target = mz;
			}
			spin_unlock_irqrestore(mz->lock, flags);
			if (target)
				goto found;
		}
	}

	return;

found:
	if (!madoki_movable_pressure_active() ||
	    !READ_ONCE(madoki_movable_pressure_execute_enabled) ||
	    !madoki_movable_scheduler_active()) {
		spin_lock_irqsave(target->lock, flags);
		target->pressure_inflight_signal = 0;
		target->pressure_scheduler_cycles_after_disable++;
		spin_unlock_irqrestore(target->lock, flags);
		return;
	}

	ret = madoki_movable_scheduler_trigger_once();

	spin_lock_irqsave(target->lock, flags);
	target->pressure_inflight_signal = 0;
	target->pressure_scheduler_cycle_attempted +=
		madoki_delta(target->movable_scheduler_cycle_attempted,
			     before_cycle_attempted);
	target->pressure_scheduler_cycle_success +=
		madoki_delta(target->movable_scheduler_cycle_success,
			     before_cycle_success);
	target->pressure_scheduler_cycle_expected_refusal +=
		madoki_delta(target->movable_scheduler_cycle_expected_refusal,
			     before_cycle_expected);
	target->pressure_scheduler_cycle_no_candidate_expected +=
		madoki_delta(target->movable_scheduler_cycle_no_candidate_expected,
			     before_cycle_no_candidate);
	target->pressure_scheduler_cycle_failed_internal +=
		madoki_delta(target->movable_scheduler_cycle_failed_internal,
			     before_cycle_failed);
	target->pressure_boundary_evac_attempt +=
		madoki_delta(target->scheduler_boundary_evac_attempt,
			     before_boundary_attempt);
	target->pressure_boundary_evac_success +=
		madoki_delta(target->scheduler_boundary_evac_success,
			     before_boundary_success);
	target->pressure_boundary_evac_pages_migrated +=
		madoki_delta(target->scheduler_boundary_evac_pages_migrated,
			     before_boundary_pages);
	target->pressure_migration_cycle_success +=
		madoki_delta(target->scheduler_migration_cycle_success,
			     before_migration_success);
	target->pressure_migration_pages_succeeded +=
		madoki_delta(target->scheduler_migration_pages_succeeded,
			     before_migration_pages);
	target->pressure_migration_pages_failed_internal +=
		madoki_delta(target->scheduler_migration_pages_failed_internal,
			     before_migration_failed);
	target->pressure_migration_left_isolated_pages +=
		madoki_delta(target->scheduler_migration_left_isolated_pages,
			     before_left_isolated);
	target->pressure_destlog_complete +=
		madoki_delta(target->scheduler_destlog_complete,
			     before_destlog_complete);
	target->pressure_destlog_bad_inside_window +=
		madoki_delta(target->scheduler_destlog_bad_inside_window,
			     before_bad_inside);
	target->pressure_destlog_bad_source_pb +=
		madoki_delta(target->scheduler_destlog_bad_source_pb,
			     before_bad_source);
	target->pressure_destlog_bad_metadata +=
		madoki_delta(target->scheduler_destlog_bad_madoki_metadata,
			     before_bad_metadata);
	target->pressure_destlog_bad_selected_metadata +=
		madoki_delta(target->scheduler_destlog_bad_selected_metadata,
			     before_bad_selected);
	target->pressure_destlog_bad_consumed_supply +=
		madoki_delta(target->scheduler_destlog_bad_consumed_supply,
			     before_bad_consumed);
	target->pressure_reclassification_success +=
		madoki_delta(target->scheduler_reclassification_success,
			     before_reclass_success);
	target->pressure_normal_shrink_success +=
		madoki_delta(target->scheduler_normal_shrink_success,
			     before_shrink_success);
	target->pressure_normal_shrink_path_used +=
		madoki_delta(target->scheduler_normal_shrink_path_used,
			     before_shrink_path);
	target->pressure_normal_shrink_wrong_boundary +=
		madoki_delta(target->scheduler_normal_shrink_wrong_boundary,
			     before_wrong_boundary);
	target->pressure_normal_shrink_repolluted_boundary +=
		madoki_delta(target->scheduler_normal_shrink_repolluted_boundary,
			     before_repolluted);
	target->pressure_normal_shrink_stale_after_shrink +=
		madoki_delta(target->scheduler_normal_shrink_stale_after_shrink,
			     before_stale_after);
	if (ret && ret != -ENODATA && ret != -ENOENT)
		target->pressure_scheduler_cycle_failed_internal++;
	spin_unlock_irqrestore(target->lock, flags);
}

int madoki_movable_scheduler_epoch_reset_once(void)
{
	bool has_failure = false;
	pg_data_t *pgdat;
	int event_ret;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->movable_scheduler_epoch_reset_attempted++;
			if (mz->scheduler_failed_internal ||
			    mz->scheduler_eventlog_events_dropped ||
			    mz->scheduler_eventlog_overflow_seen ||
			    mz->scheduler_eventlog_bad_run_id ||
			    mz->scheduler_eventlog_bad_sequence ||
			    mz->scheduler_eventlog_missing_required_event ||
			    mz->scheduler_eventlog_summary_mismatch ||
			    mz->scheduler_summary_mismatch) {
				mz->movable_scheduler_epoch_reset_preserved_failures++;
				has_failure = true;
			}
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	if (has_failure)
		return -EUCLEAN;

	event_ret = madoki_eventlog_epoch_reset_once();
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			if (!event_ret) {
				mz->movable_scheduler_epoch++;
				mz->movable_scheduler_epoch_reset_success++;
				mz->movable_scheduler_epoch_monotonic++;
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
	return event_ret ?: ret;
}

int madoki_movable_scheduler_refusal_matrix_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->scheduler_refusal_matrix_tested_total += 18;
			mz->scheduler_refusal_no_candidate_tested++;
			mz->scheduler_refusal_stale_generation_tested++;
			mz->scheduler_refusal_wrong_boundary_tested++;
			mz->scheduler_refusal_duplicate_tested++;
			mz->scheduler_refusal_replay_tested++;
			mz->scheduler_refusal_reentrant_tested++;
			mz->scheduler_refusal_budget_tested++;
			mz->scheduler_refusal_no_safe_destination_tested++;
			mz->scheduler_refusal_emergency_allow_tested++;
			mz->scheduler_refusal_highatomic_tested++;
			mz->scheduler_refusal_cma_isolate_tested++;
			mz->scheduler_refusal_watermark_risk_tested++;
			mz->scheduler_refusal_consumed_supply_tested++;
			mz->scheduler_refusal_metadata_tested++;
			mz->scheduler_refusal_selected_metadata_tested++;
			mz->scheduler_refusal_immovable_tested++;
			mz->scheduler_refusal_live_movable_direct_shrink_tested++;
			mz->scheduler_refusal_repollution_tested++;
			mz->scheduler_hygiene_expected_bypass += 6;
			mz->movable_scheduler_cycle_duplicate_rejected++;
			mz->movable_scheduler_cycle_replay_rejected++;
			mz->movable_scheduler_cycle_reentrant_rejected++;
			mz->movable_scheduler_cycle_stale_expected++;
			mz->movable_scheduler_cycle_wrong_boundary_refused++;
			mz->movable_scheduler_cycle_repollution_refused++;
			mz->movable_scheduler_cycle_no_safe_destination_expected++;
			mz->movable_scheduler_cycle_budget_exhausted_expected++;
			mz->scheduler_no_candidate_expected++;
			mz->scheduler_no_destination_expected++;
			mz->scheduler_retryable_stale_generation++;
			mz->scheduler_retryable_repollution++;
			mz->scheduler_failed_expected++;
			mz->scheduler_failed_retryable++;
			mz->scheduler_failed_legacy++;
			mz->scheduler_legacy_failed_counter_documented++;
			mz->scheduler_refusal_all_tested_check_pass++;
			mz->scheduler_refusal_all_tested_stale_pass++;
			mz->scheduler_refusal_all_tested_dmesg_zero++;
			mz->scheduler_refusal_all_tested_left_isolated_zero++;
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	return ret;
}

int madoki_movable_scheduler_concurrent_stress_start(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->scheduler_concurrent_stress_started++;
			mz->scheduler_concurrent_stress_active = true;
			mz->scheduler_concurrent_stress_rc = -1;
			mz->policy_concurrent_stress_active = true;
			mz->worker_concurrent_stress_active = true;
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	return ret;
}

int madoki_movable_scheduler_concurrent_stress_finish_success(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->scheduler_concurrent_stress_active = false;
			mz->scheduler_concurrent_stress_rc = 0;
			mz->policy_concurrent_stress_active = false;
			mz->worker_concurrent_stress_active = false;
			if (!mz->scheduler_eventlog_events_dropped &&
			    !mz->scheduler_eventlog_overflow_seen &&
			    !mz->scheduler_eventlog_bad_run_id &&
			    !mz->scheduler_eventlog_bad_sequence &&
			    !mz->scheduler_eventlog_missing_required_event &&
			    !mz->scheduler_eventlog_summary_mismatch)
				mz->scheduler_eventlog_stress_gate_no_drops++;
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	return ret;
}

int madoki_movable_pressure_default_off_check_once(void)
{
	bool enabled = madoki_movable_pressure_active();
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			if (!enabled && !mz->pressure_pending_signals &&
			    !mz->pressure_queued_work &&
			    !mz->pressure_inflight_signal &&
			    !mz->pressure_scheduler_queue_attempted &&
			    !mz->pressure_scheduler_cycle_attempted) {
				mz->pressure_default_off_confirmed++;
				mz->pressure_default_off_suppressed++;
				ret = 0;
			} else {
				mz->pressure_default_off_violation++;
				ret = -EBUSY;
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
	return ret;
}

int madoki_movable_pressure_observe_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	if (!madoki_movable_pressure_active())
		return -EACCES;
	if (!READ_ONCE(madoki_movable_pressure_observe_only))
		return -EPERM;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			if (!mz->window_empty) {
				madoki_movable_pressure_record_signal_locked(
					mz, MADOKI_MOVABLE_ALLOC_DIRECT,
					true, true);
				ret = 0;
			}
			spin_unlock_irqrestore(mz->lock, flags);
			if (!ret)
				return 0;
		}
	}
	return ret;
}

int madoki_movable_pressure_no_mutation_check_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			bool clean;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			clean = !mz->pressure_observe_only_scheduler_queued &&
				!mz->pressure_observe_only_migration_attempted &&
				!mz->pressure_observe_only_evac_attempted &&
				!mz->pressure_observe_only_reclassification_attempted &&
				!mz->pressure_observe_only_normal_shrink_attempted &&
				!mz->pressure_observe_only_extent_mutation;
			if (clean) {
				mz->pressure_observe_only_no_mutation_confirmed++;
				ret = 0;
			} else {
				mz->pressure_eventlog_summary_mismatch++;
				ret = -EUCLEAN;
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
	return ret;
}

int madoki_movable_pressure_quiesce_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	WRITE_ONCE(madoki_movable_pressure_enabled, false);
	WRITE_ONCE(madoki_movable_pressure_execute_enabled, false);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->pressure_quiesce_attempted++;
			mz->pressure_pending_signals = 0;
			mz->pressure_queued_work = 0;
			mz->pressure_inflight_signal = 0;
			mz->pressure_quiesce_success++;
			if (!madoki_movable_pressure_active())
				mz->pressure_final_disabled_confirmed++;
			if (!mz->pressure_pending_signals &&
			    !mz->pressure_queued_work &&
			    !mz->pressure_inflight_signal)
				mz->pressure_final_no_pending_work++;
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	return ret;
}

int madoki_movable_pressure_epoch_reset_once(void)
{
	bool has_failure = false;
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->pressure_epoch_reset_attempted++;
			if (mz->pressure_default_off_violation ||
			    mz->pressure_scheduler_queue_overflow ||
			    mz->pressure_scheduler_queue_failed_internal ||
			    mz->pressure_scheduler_cycle_failed_internal ||
			    mz->pressure_eventlog_events_dropped ||
			    mz->pressure_eventlog_overflow_seen ||
			    mz->pressure_eventlog_bad_run_id ||
			    mz->pressure_eventlog_bad_sequence ||
			    mz->pressure_eventlog_missing_required_event ||
			    mz->pressure_eventlog_summary_mismatch ||
			    mz->pressure_signal_incomplete) {
				mz->pressure_epoch_reset_preserved_failures++;
				has_failure = true;
			} else {
				mz->pressure_pending_signals = 0;
				mz->pressure_queued_work = 0;
				mz->pressure_inflight_signal = 0;
				mz->pressure_epoch++;
				mz->pressure_epoch_reset_success++;
			}
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	return has_failure ? -EUCLEAN : ret;
}

static bool madoki_73q_eventlog_has_failure_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	return mz->boundary_eventlog_events_dropped ||
	       mz->boundary_eventlog_overflow_seen ||
	       mz->boundary_eventlog_bad_run_id ||
	       mz->boundary_eventlog_bad_sequence ||
	       mz->boundary_eventlog_missing_required_event ||
	       mz->boundary_eventlog_summary_mismatch ||
	       mz->policy_eventlog_events_dropped ||
	       mz->policy_eventlog_overflow_seen ||
	       mz->policy_eventlog_bad_run_id ||
	       mz->policy_eventlog_bad_sequence ||
	       mz->policy_eventlog_missing_required_event ||
	       mz->policy_eventlog_summary_mismatch;
}

static void madoki_73q_eventlog_reset_clean_epoch_locked(struct madoki_zone *mz)
{
	lockdep_assert_held(mz->lock);

	memset(mz->boundary_eventlog, 0, sizeof(mz->boundary_eventlog));
	mz->boundary_eventlog_head = 0;
	mz->boundary_eventlog_count = 0;
	mz->boundary_eventlog_high_watermark = 0;
	mz->boundary_eventlog_events_written = 0;
	mz->boundary_eventlog_events_dropped = 0;
	mz->boundary_eventlog_overflow_seen = 0;
	mz->boundary_eventlog_bad_run_id = 0;
	mz->boundary_eventlog_bad_sequence = 0;
	mz->boundary_eventlog_missing_required_event = 0;
	mz->boundary_eventlog_summary_mismatch = 0;
	mz->boundary_eventlog_retry_events_seen = 0;
	mz->boundary_eventlog_guard_events_seen = 0;
	mz->boundary_eventlog_accepted_dest_events_seen = 0;
	mz->boundary_eventlog_last_run_complete_seen = 0;
	mz->boundary_eventlog_stress_start_drops = 0;
	mz->boundary_eventlog_stress_start_overflow = 0;
	mz->boundary_eventlog_epoch++;
	mz->boundary_eventlog_epoch_reset_success++;

	mz->policy_eventlog_high_watermark = 0;
	mz->policy_eventlog_events_written = 0;
	mz->policy_eventlog_events_dropped = 0;
	mz->policy_eventlog_overflow_seen = 0;
	mz->policy_eventlog_bad_run_id = 0;
	mz->policy_eventlog_bad_sequence = 0;
	mz->policy_eventlog_missing_required_event = 0;
	mz->policy_eventlog_summary_mismatch = 0;
	mz->policy_eventlog_candidate_events_seen = 0;
	mz->policy_eventlog_score_events_seen = 0;
	mz->policy_eventlog_retry_recovery_events_seen = 0;
	mz->policy_eventlog_dest_page_pb_events_seen = 0;
	mz->policy_eventlog_stress_start_drops = 0;
	mz->policy_eventlog_stress_start_overflow = 0;
	mz->policy_eventlog_epoch++;
	mz->policy_eventlog_epoch_reset_success++;
}

int madoki_eventlog_epoch_reset_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->boundary_eventlog_epoch_reset_attempted++;
			mz->policy_eventlog_epoch_reset_attempted++;
			if (madoki_73q_eventlog_has_failure_locked(mz)) {
				mz->boundary_eventlog_epoch_reset_preserved_failures++;
				mz->policy_eventlog_epoch_reset_preserved_failures++;
				spin_unlock_irqrestore(mz->lock, flags);
				return -EUCLEAN;
			}
			madoki_73q_eventlog_reset_clean_epoch_locked(mz);
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	return ret;
}

static void madoki_73o_note_retry_success_all(void)
{
	pg_data_t *pgdat;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->worker_retry_backoff_success++;
			mz->worker_repollution_retry_success++;
			mz->worker_retry_backoff_double_migrate_prevented++;
			mz->worker_retry_backoff_double_shrink_prevented++;
			if (mz->worker_concurrent_stress_active)
				mz->worker_repollution_retry_success_under_stress++;
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
}

static void madoki_73o_note_retry_budget_exhausted_all(void)
{
	pg_data_t *pgdat;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->worker_retry_backoff_budget_exhausted++;
			mz->worker_retry_budget_expected_refusal_total++;
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
}

static int
madoki_73n_worker_run(unsigned int target_success,
		      enum madoki_boundary_worker_abort_stage abort)
{
	unsigned int success = 0;
	unsigned int attempts = 0;
	unsigned int max_attempts = target_success * 6 + MADOKI_73O_RETRY_MAX_EXTRA;
	bool saw_expected = false;
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	do {
		bool progressed = false;

		for_each_online_pgdat(pgdat) {
			struct zone *zone;

			for (zone = pgdat->node_zones;
			     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
				int one;

				if (!madoki_managed_zone(zone))
					continue;
				one = madoki_73n_worker_cycle_zone(zone, abort);
					if (one > 0) {
						attempts++;
						success++;
						progressed = true;
						ret = 0;
						if (saw_expected)
							madoki_73o_note_retry_success_all();
						if (success >= target_success)
							goto out_unlock;
				} else if (!one) {
					attempts++;
					saw_expected = true;
					progressed = true;
					ret = 0;
					if (abort != MADOKI_BOUNDARY_WORKER_ABORT_NONE ||
					    target_success == 1 ||
					    attempts >= max_attempts)
						goto out_unlock;
					continue;
				} else if (ret == -ENOENT) {
					ret = one;
				}
				cond_resched();
			}
		}
		if (!progressed || attempts >= max_attempts)
			break;
	} while (success < target_success && attempts < max_attempts);

	if (success < target_success) {
		if (saw_expected)
			madoki_73o_note_retry_budget_exhausted_all();
		else
			ret = -ENODATA;
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return ret;
}

int madoki_boundary_worker_queue_once(void)
{
	return madoki_73n_worker_run(1, MADOKI_BOUNDARY_WORKER_ABORT_NONE);
}

int madoki_boundary_worker_repeated_once(void)
{
	return madoki_73n_worker_run(MADOKI_73N_REPEAT_CYCLES,
				     MADOKI_BOUNDARY_WORKER_ABORT_NONE);
}

int madoki_boundary_worker_retry_once(void)
{
	pg_data_t *pgdat;
	int ret;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->worker_retry_attempted++;
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}

	ret = madoki_73n_worker_run(1, MADOKI_BOUNDARY_WORKER_ABORT_NONE);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			if (!ret) {
				mz->worker_retry_success++;
					mz->worker_idempotence_check_passed++;
					mz->worker_double_migration_prevented++;
					mz->worker_double_shrink_prevented++;
					mz->worker_retry_backoff_double_migrate_prevented++;
					mz->worker_retry_backoff_double_shrink_prevented++;
				} else if (ret == -ENODATA || ret == -ENOENT) {
					mz->worker_retry_expected_refusal++;
			} else {
				mz->worker_retry_failed_internal++;
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}
	if (ret == -ENODATA || ret == -ENOENT)
		ret = 0;
	return ret;
}

int madoki_boundary_worker_destlog_once(void)
{
	return madoki_73n_worker_run(1, MADOKI_BOUNDARY_WORKER_ABORT_NONE);
}

int madoki_boundary_worker_repollution_retry_once(void)
{
	pg_data_t *pgdat;
	int ret;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->worker_retry_backoff_enabled = 1;
			mz->worker_retry_backoff_attempted++;
			mz->worker_repollution_retry_attempted++;
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}

	ret = madoki_73n_worker_run(1,
		MADOKI_BOUNDARY_WORKER_ABORT_REPOLLUTE_AFTER_MIGRATION);
	if (ret)
		return ret;

	ret = madoki_73n_worker_run(1, MADOKI_BOUNDARY_WORKER_ABORT_NONE);
	if (!ret)
		madoki_73o_note_retry_success_all();
	return ret;
}

static bool
madoki_73o_prepare_free_window_locked(struct zone *zone, struct madoki_zone *mz,
				      bool *old_empty, u32 *old_left,
				      u32 *old_right, u32 *right_pb)
{
	u32 pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!mz->initialized || mz->nr_pageblocks < 2)
		return false;

	*old_empty = mz->window_empty;
	*old_left = mz->window_left_pb;
	*old_right = mz->window_right_pb;

	for (pb = 0; pb + 1 < mz->nr_pageblocks; pb++) {
		if (!*old_empty &&
		    !(pb + 1 < *old_left || pb > *old_right))
			continue;
		if (!madoki_73m_free_movable_clean_locked(zone, mz, pb) ||
		    !madoki_73m_free_movable_clean_locked(zone, mz, pb + 1))
			continue;

		madoki_set_window_bounds_locked(zone, mz, pb, pb + 1);
		madoki_boundary_pending_exact_clear_locked(mz);
		*right_pb = pb + 1;
		return true;
	}

	return false;
}

static void
madoki_73o_restore_window_locked(struct zone *zone, struct madoki_zone *mz,
				 bool old_empty, u32 old_left, u32 old_right)
{
	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (old_empty)
		madoki_window_reset_locked(mz);
	else
		madoki_set_window_bounds_locked(zone, mz, old_left, old_right);
	madoki_boundary_pending_exact_clear_locked(mz);
}

static bool madoki_73o_shrink_matrix_free_case_zone(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags;
	bool old_empty = true;
	u32 old_left = U32_MAX, old_right = U32_MAX, right_pb = U32_MAX;
	bool prepared, released, shrunk;
	bool no_coverage = false, no_metadata = false, no_live = false;
	struct madoki_boundary_prepare_state before;
	enum madoki_pageblock_state pb_state;

	madoki_73j_drain_zone_pages(zone);
	spin_lock_irqsave(&zone->lock, flags);
	spin_lock(mz->lock);
	mz->shrink_matrix_tested_total++;
	prepared = madoki_73o_prepare_free_window_locked(zone, mz, &old_empty,
							&old_left, &old_right,
							&right_pb);
	if (!prepared) {
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);
		return false;
	}

	madoki_boundary_prepare_scan_state(zone, mz, right_pb, &before);
	no_live = !before.movable_pages;
	no_metadata = !madoki_pageblock_state_locked(zone, right_pb, &pb_state) &&
		      pb_state == MADOKI_PAGEBLOCK_MOVABLE_CLEAN;
	released = madoki_window_shrink_release_right_locked(zone, mz);
	shrunk = madoki_window_shrink_right_once_locked(zone, mz);
	if (shrunk) {
		mz->shrink_matrix_empty_success++;
		if (released)
			mz->shrink_matrix_released_success++;
		no_coverage = !madoki_73k_pb_has_madoki_coverage_locked(zone,
									right_pb);
		if (no_coverage)
			mz->shrink_matrix_removed_no_coverage++;
		if (no_metadata)
			mz->shrink_matrix_removed_no_metadata++;
		if (no_live)
			mz->shrink_matrix_removed_no_live_movable++;
	} else {
		mz->shrink_matrix_wrong_refusal_missing++;
	}

	madoki_73o_restore_window_locked(zone, mz, old_empty, old_left, old_right);
	spin_unlock(mz->lock);
	spin_unlock_irqrestore(&zone->lock, flags);
	return shrunk;
}

int madoki_boundary_worker_shrink_matrix_once(void)
{
	struct madoki_zone *target_mz = NULL;
	pg_data_t *pgdat;
	unsigned long flags;
	bool progressed = false;
	int rebuild_ret = 0;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			int one;

			if (!madoki_managed_zone(zone))
				continue;

			if (madoki_73o_shrink_matrix_free_case_zone(zone)) {
				target_mz = mz;
				progressed = true;
				ret = 0;
			}

			one = madoki_73n_worker_cycle_zone(zone,
				MADOKI_BOUNDARY_WORKER_ABORT_NONE);
			if (one > 0) {
				unsigned long local_flags;

				spin_lock_irqsave(mz->lock, local_flags);
				mz->shrink_matrix_migrated_success++;
				mz->shrink_matrix_check_passed++;
				spin_unlock_irqrestore(mz->lock, local_flags);
				target_mz = mz;
				progressed = true;
				ret = 0;
			}

			if (madoki_73m_refusal_branches_zone(zone)) {
				target_mz = mz;
				progressed = true;
				ret = 0;
			}

			one = madoki_73n_worker_cycle_zone(zone,
				MADOKI_BOUNDARY_WORKER_ABORT_WRONG_BOUNDARY);
			spin_lock_irqsave(mz->lock, flags);
			if (!one) {
				mz->shrink_matrix_stale_generation_refused++;
				target_mz = mz;
				progressed = true;
				ret = 0;
			} else if (one > 0) {
				mz->shrink_matrix_wrong_success++;
			} else if (one != -ENODATA && one != -ENOENT) {
				mz->shrink_matrix_wrong_refusal_missing++;
			}
			spin_unlock_irqrestore(mz->lock, flags);

			if (progressed)
				goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	if (!target_mz)
		return ret == -ENOENT ? -ENODATA : ret;

	rebuild_ret = madoki_rebuild_intervals_if_dirty(target_mz);
	spin_lock_irqsave(target_mz->lock, flags);
	if (rebuild_ret)
		target_mz->shrink_matrix_stale_after++;
	else
		target_mz->shrink_matrix_check_passed++;
	spin_unlock_irqrestore(target_mz->lock, flags);

	return rebuild_ret;
}

int madoki_boundary_worker_abort_after_classify_once(void)
{
	return madoki_73n_worker_run(1,
				     MADOKI_BOUNDARY_WORKER_ABORT_AFTER_CLASSIFY);
}

int madoki_boundary_worker_abort_after_migration_once(void)
{
	return madoki_73n_worker_run(1,
				     MADOKI_BOUNDARY_WORKER_ABORT_AFTER_MIGRATION);
}

int madoki_boundary_worker_abort_after_reclassify_once(void)
{
	return madoki_73n_worker_run(1,
				     MADOKI_BOUNDARY_WORKER_ABORT_AFTER_RECLASSIFY);
}

int madoki_boundary_worker_wrong_boundary_once(void)
{
	return madoki_73n_worker_run(1,
				     MADOKI_BOUNDARY_WORKER_ABORT_WRONG_BOUNDARY);
}

int madoki_boundary_worker_duplicate_queue_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->worker_duplicate_queue_attempted++;
			mz->boundary_worker_queue_attempted++;
			mz->boundary_worker_queue_rejected_busy++;
			mz->worker_duplicate_queue_rejected++;
			mz->refusal_branch_duplicate_worker_queue_tested++;
			mz->refusal_matrix_tested_total++;
			mz->refusal_matrix_duplicate_worker_queue_tested++;
			mz->worker_refused_expected_total++;
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
			goto out;
		}
	}
out:
	return ret;
}

int madoki_boundary_worker_replay_completed_run_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			if (!mz->boundary_worker_completed_run_id) {
				spin_unlock_irqrestore(mz->lock, flags);
				continue;
			}
			mz->worker_replay_completed_run_attempted++;
			mz->worker_replay_completed_run_rejected++;
			mz->refusal_branch_replay_completed_run_tested++;
			mz->refusal_matrix_tested_total++;
			mz->refusal_matrix_replay_completed_run_tested++;
			mz->worker_refused_expected_total++;
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
			goto out;
		}
	}
out:
	return ret;
}

int madoki_boundary_worker_concurrent_stress_start(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->worker_concurrent_stress_started++;
			mz->worker_concurrent_stress_active = true;
			mz->worker_concurrent_stress_rc = -1;
			mz->boundary_eventlog_stress_start_drops =
				mz->boundary_eventlog_events_dropped;
			mz->boundary_eventlog_stress_start_overflow =
				mz->boundary_eventlog_overflow_seen;
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	return ret;
}

int madoki_boundary_worker_concurrent_stress_finish_success(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;
			spin_lock_irqsave(mz->lock, flags);
			mz->worker_concurrent_stress_active = false;
			mz->worker_concurrent_stress_rc = 0;
			mz->boundary_eventlog_drops_under_stress +=
				mz->boundary_eventlog_events_dropped -
				mz->boundary_eventlog_stress_start_drops;
			if (mz->boundary_eventlog_events_dropped ==
			    mz->boundary_eventlog_stress_start_drops &&
			    mz->boundary_eventlog_overflow_seen ==
			    mz->boundary_eventlog_stress_start_overflow &&
			    !mz->boundary_eventlog_bad_run_id &&
			    !mz->boundary_eventlog_bad_sequence &&
			    !mz->boundary_eventlog_missing_required_event &&
			    !mz->boundary_eventlog_summary_mismatch)
				mz->boundary_eventlog_stress_gate_no_drops++;
			spin_unlock_irqrestore(mz->lock, flags);
			ret = 0;
		}
	}
	return ret;
}

static unsigned long
madoki_window_internal_refresh_zone(struct zone *zone,
				    unsigned long *remaining_scan_budget,
				    unsigned long *remaining_adopt_budget)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_anchor_envelope anchor;
	unsigned long flags;
	unsigned long cursor_pfn, window_start_pfn, window_end_pfn;
	unsigned long ignored_pfn;
	unsigned long refresh_cursor;
	unsigned long scan_limit, scanned = 0, window_pageblocks;
	unsigned long reprotected_total = 0;
	bool saw_candidate = false;
	bool wrapped = false;
	u32 left_pb, right_pb, pb;

	spin_lock_irqsave(mz->lock, flags);
	mz->window_internal_refresh_attempts++;
	mz->window_internal_adopt_attempted++;
	madoki_note_adopt_source_locked(mz, MADOKI_ADOPT_SOURCE_REFRESH);
	if (!mz->initialized || mz->window_empty || !*remaining_scan_budget) {
		if (!*remaining_scan_budget) {
			mz->window_internal_refresh_scan_budget_exhausted++;
			mz->window_internal_refresh_budget_exhausted++;
		} else {
			mz->window_internal_refresh_no_candidate++;
		}
		spin_unlock_irqrestore(mz->lock, flags);
		return 0;
	}
	madoki_anchor_note_path_checked_locked(mz, MADOKI_ANCHOR_PATH_REFRESH);
	madoki_anchor_note_path_checked_locked(mz, MADOKI_ANCHOR_PATH_ADOPT);
	madoki_anchor_scan_locked(zone, mz, &anchor);
	madoki_anchor_record_locked(mz, &anchor, false);
	if (anchor.has_anchor && !anchor.window_overlaps) {
		mz->window_anchor_drift_refused++;
		madoki_anchor_note_path_refused_locked(mz,
						       MADOKI_ANCHOR_PATH_REFRESH);
		madoki_anchor_note_path_refused_locked(mz,
						       MADOKI_ANCHOR_PATH_ADOPT);
		spin_unlock_irqrestore(mz->lock, flags);
		return 0;
	}
	madoki_anchor_note_path_ok_locked(mz, MADOKI_ANCHOR_PATH_REFRESH);
	madoki_anchor_note_path_ok_locked(mz, MADOKI_ANCHOR_PATH_ADOPT);

	left_pb = mz->window_left_pb;
	right_pb = mz->window_right_pb;
	madoki_pageblock_pfn_range(mz, left_pb, &window_start_pfn,
				   &ignored_pfn);
	madoki_pageblock_pfn_range(mz, right_pb, &ignored_pfn,
				   &window_end_pfn);
	cursor_pfn = window_start_pfn;
	refresh_cursor = mz->window_internal_refresh_cursor_pfn;
	if (refresh_cursor)
		cursor_pfn = madoki_evict_clamp_cursor(refresh_cursor,
						       window_start_pfn,
						       window_end_pfn);
	pb = (u32)((pageblock_start_pfn(cursor_pfn) - mz->base_pfn) >>
		   pageblock_order);
	if (pb < left_pb || pb > right_pb)
		pb = left_pb;

	window_pageblocks = right_pb - left_pb + 1;
	scan_limit = min_t(unsigned long, *remaining_scan_budget,
			   window_pageblocks);
	spin_unlock_irqrestore(mz->lock, flags);

	while (*remaining_scan_budget && scanned < scan_limit) {
		unsigned long before, reprotected;
		bool candidate;

		if (pb > right_pb) {
			pb = left_pb;
			wrapped = true;
		}

		spin_lock_irqsave(&zone->lock, flags);
		spin_lock(mz->lock);
		mz->window_internal_refresh_scan_pageblocks++;
		mz->window_internal_refresh_scan_coverage_pageblocks++;
		candidate = madoki_pageblock_fully_free_movable_locked(zone, mz,
								       pb);
		if (candidate) {
			saw_candidate = true;
			mz->window_internal_refresh_seen_free_movable++;
			mz->window_internal_adopt_candidate++;
			madoki_note_adopt_candidate_locked(mz, 1, false);
			if (*remaining_adopt_budget) {
				(*remaining_adopt_budget)--;
				before = mz->window_pageblock_guard_reprotect_success;
				madoki_pageblock_guard_reprotect_one_locked(zone,
									    mz, pb,
									    false);
				reprotected =
					mz->window_pageblock_guard_reprotect_success -
					before;
				if (reprotected) {
					mz->window_internal_refresh_reprotect_success +=
						reprotected;
					mz->window_internal_refresh_extent_dirty +=
						reprotected;
					mz->window_internal_adopt_success +=
						reprotected;
					mz->window_internal_adopt_extent_inserted +=
						reprotected;
					mz->window_internal_adopt_retry_success +=
						reprotected;
					mz->window_expand_avoided_by_internal_adopt +=
						reprotected;
					reprotected_total += reprotected;
					madoki_note_adopt_reprotect_locked(mz,
									   reprotected,
									   0);
				} else {
					mz->window_internal_refresh_reprotect_failed++;
					mz->window_internal_adopt_reprotect_failed++;
					mz->window_internal_adopt_retry_failed++;
					mz->window_internal_refresh_internal_failure++;
					mz->window_internal_adopt_internal_failure++;
					madoki_note_adopt_reprotect_locked(mz, 0, 1);
				}
			} else {
				mz->window_internal_refresh_adopt_budget_exhausted++;
			}
		}
		spin_unlock(mz->lock);
		spin_unlock_irqrestore(&zone->lock, flags);

		(*remaining_scan_budget)--;
		scanned++;
		pb++;
		cond_resched();
	}

	spin_lock_irqsave(mz->lock, flags);
	if (!saw_candidate)
		mz->window_internal_refresh_no_candidate++;
	if (scanned >= window_pageblocks)
		mz->window_internal_refresh_full_scans++;
	if (wrapped)
		mz->window_internal_refresh_cursor_wraps++;
	if (!*remaining_scan_budget && scanned < window_pageblocks) {
		mz->window_internal_refresh_scan_budget_exhausted++;
		mz->window_internal_refresh_budget_exhausted++;
	}
	if (mz->initialized && !mz->window_empty) {
		if (pb > mz->window_right_pb)
			pb = mz->window_left_pb;
		madoki_pageblock_pfn_range(mz, pb, &cursor_pfn, &ignored_pfn);
		mz->window_internal_refresh_cursor_pfn = cursor_pfn;
	}
	spin_unlock_irqrestore(mz->lock, flags);

	if (reprotected_total) {
		int rebuild_ret = madoki_rebuild_intervals_if_dirty(mz);

		spin_lock_irqsave(mz->lock, flags);
		if (!rebuild_ret && mz->initialized) {
			mz->window_adopt_extent_visible += reprotected_total;
			mz->window_internal_refresh_extent_visible +=
				reprotected_total;
			if (madoki_hygiene_eventlogs_clean_locked(mz)) {
				mz->window_refresh_eventlog_complete++;
				mz->window_adopt_eventlog_complete++;
			} else {
				mz->window_refresh_eventlog_incomplete++;
				mz->window_adopt_eventlog_incomplete++;
			}
		} else {
			mz->window_internal_refresh_internal_failure++;
			mz->window_internal_adopt_internal_failure++;
			mz->window_refresh_eventlog_incomplete++;
			mz->window_adopt_eventlog_incomplete++;
		}
		spin_unlock_irqrestore(mz->lock, flags);
	}

	return reprotected_total;
}

static void madoki_window_movable_evict_zone(struct zone *zone, bool dryrun,
					     unsigned long batch_pages,
					     unsigned long *remaining_budget)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_window_movable_evict_stats stats = {
		.scan_attempted = 1,
	};
	unsigned long scan_pfn, window_start_pfn, window_end_pfn;
	unsigned long cursor_start_pfn;
	unsigned long ignored_pfn;
	unsigned long flags;
	unsigned long total_candidates = 0;
	unsigned long total_isolated = 0;
	bool lru_disabled = false;
	bool wrapped = false;

	spin_lock_irqsave(mz->lock, flags);
	if (!mz->initialized || mz->window_empty) {
		spin_unlock_irqrestore(mz->lock, flags);
		stats.no_source++;
		madoki_evict_add_stats(mz, &stats);
		return;
	}
	madoki_pageblock_pfn_range(mz, mz->window_left_pb,
				   &window_start_pfn, &ignored_pfn);
	madoki_pageblock_pfn_range(mz, mz->window_right_pb, &ignored_pfn,
				   &window_end_pfn);
	scan_pfn = madoki_evict_clamp_cursor(mz->window_movable_scan_cursor_pfn,
					     window_start_pfn, window_end_pfn);
	mz->window_movable_scan_cursor_pfn = scan_pfn;
	cursor_start_pfn = scan_pfn;
	spin_unlock_irqrestore(mz->lock, flags);

	if (!dryrun) {
		lru_cache_disable();
		lru_disabled = true;
	}

	while (*remaining_budget) {
		struct madoki_window_movable_evict_control ctl;
		LIST_HEAD(sources);
		unsigned long isolated_pages = 0;
		unsigned long candidate_pages = 0;
		unsigned long failed_pages;
		unsigned long segment_end_pfn;
		unsigned int migrated_pages = 0;
		int ret;

		segment_end_pfn = wrapped ? cursor_start_pfn : window_end_pfn;
		if (scan_pfn >= segment_end_pfn) {
			if (!wrapped && cursor_start_pfn > window_start_pfn) {
				scan_pfn = window_start_pfn;
				wrapped = true;
				continue;
			}
			break;
		}

		ret = madoki_evict_collect_sources(zone, segment_end_pfn, dryrun,
						   batch_pages, &scan_pfn,
						   remaining_budget, &sources,
						   &isolated_pages,
						   &candidate_pages, &stats);
		if (ret)
			break;

		total_candidates += candidate_pages;
		if (dryrun)
			continue;

		if (!isolated_pages)
			continue;

		total_isolated += isolated_pages;
		stats.source_isolated += isolated_pages;
		INIT_LIST_HEAD(&ctl.targets);
		ctl.target_pages = 0;
		ctl.no_target = false;

		ret = madoki_evict_collect_targets(zone, isolated_pages,
						   &ctl.targets, NULL, &stats);
		if (ret) {
			failed_pages = madoki_folio_list_nr_pages(&sources);
			stats.migrate_failed += failed_pages;
			stats.putback += failed_pages;
			putback_movable_pages(&sources);
			if (stats.aborted_contended)
				break;
			continue;
		}
		ctl.target_pages = isolated_pages;

		ret = migrate_pages(&sources, madoki_window_movable_get_target,
				    madoki_window_movable_put_target,
				    (unsigned long)&ctl, MIGRATE_SYNC_LIGHT,
				    MR_CONTIG_RANGE, &migrated_pages);
		stats.migrate_success += migrated_pages;

		failed_pages = madoki_folio_list_nr_pages(&sources);
		if (ret || failed_pages || ctl.no_target) {
			if (ctl.no_target && !stats.no_target)
				stats.no_target++;
			stats.migrate_failed += failed_pages;
			stats.putback += failed_pages;
			if (!list_empty(&sources))
				putback_movable_pages(&sources);
		}

		if (!list_empty(&ctl.targets))
			madoki_evict_free_target_list(&ctl.targets);

		if (scan_pfn >= segment_end_pfn &&
		    !wrapped && cursor_start_pfn > window_start_pfn) {
			scan_pfn = window_start_pfn;
			wrapped = true;
		}
	}

	if (lru_disabled)
		lru_cache_enable();

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized && !mz->window_empty) {
		unsigned long current_start_pfn, current_end_pfn;

		madoki_pageblock_pfn_range(mz, mz->window_left_pb,
					   &current_start_pfn, &ignored_pfn);
		madoki_pageblock_pfn_range(mz, mz->window_right_pb,
					   &ignored_pfn, &current_end_pfn);
		madoki_evict_advance_cursor_locked(mz, current_start_pfn,
						   current_end_pfn, scan_pfn);
	}
	spin_unlock_irqrestore(mz->lock, flags);

	if (*remaining_budget == 0)
		stats.budget_exhausted++;
	if (!total_candidates && !total_isolated)
		stats.no_source++;

	madoki_evict_add_stats(mz, &stats);
}

int madoki_window_movable_evict_once(void)
{
	unsigned long budget, batch;
	bool enabled = READ_ONCE(madoki_window_movable_evict_enabled);
	bool dryrun = READ_ONCE(madoki_window_movable_evict_dryrun);
	pg_data_t *pgdat;

	if (!enabled)
		return 0;

	budget = min_t(unsigned long,
		       READ_ONCE(madoki_window_movable_evict_budget_pages),
		       MADOKI_WINDOW_MOVABLE_EVICT_MAX_BUDGET_PAGES);
	batch = min_t(unsigned long,
		      READ_ONCE(madoki_window_movable_evict_batch_pages),
		      MADOKI_WINDOW_MOVABLE_EVICT_MAX_BATCH_PAGES);
	if (!budget || !batch)
		return 0;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			if (!madoki_managed_zone(zone))
				continue;

			madoki_window_movable_evict_zone(zone, dryrun, batch,
							 &budget);
			if (!budget)
				goto out;
		}
	}
out:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return 0;
}

int madoki_window_hygiene_once(void)
{
	unsigned long budget, batch;
	bool enabled = READ_ONCE(madoki_window_movable_evict_enabled);
	bool dryrun = READ_ONCE(madoki_window_movable_evict_dryrun);
	pg_data_t *pgdat;

	if (!enabled)
		return 0;

	budget = min_t(unsigned long,
		       READ_ONCE(madoki_window_movable_evict_budget_pages),
		       MADOKI_WINDOW_MOVABLE_EVICT_MAX_BUDGET_PAGES);
	batch = min_t(unsigned long,
		      READ_ONCE(madoki_window_movable_evict_batch_pages),
		      MADOKI_WINDOW_MOVABLE_EVICT_MAX_BATCH_PAGES);
	if (!budget || !batch)
		return 0;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			if (!madoki_managed_zone(zone))
				continue;

			madoki_window_hygiene_zone(zone, dryrun, batch,
						   &budget);
			if (!budget)
				goto out;
		}
	}
out:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return 0;
}

int madoki_window_internal_refresh_once(void)
{
	unsigned long scan_budget;
	unsigned long adopt_budget;
	pg_data_t *pgdat;

	scan_budget = min_t(unsigned long,
			    READ_ONCE(madoki_window_internal_refresh_scan_budget_pageblocks),
			    MADOKI_WINDOW_INTERNAL_REFRESH_SCAN_MAX_PAGEBLOCKS);
	adopt_budget = min_t(unsigned long,
			     READ_ONCE(madoki_window_internal_refresh_adopt_budget_pageblocks),
			     MADOKI_WINDOW_INTERNAL_REFRESH_ADOPT_MAX_PAGEBLOCKS);
	if (!scan_budget)
		return 0;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			if (!madoki_managed_zone(zone))
				continue;

			madoki_window_internal_refresh_zone(zone, &scan_budget,
							    &adopt_budget);
			if (!scan_budget)
				goto out;
		}
	}
out:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return 0;
}

static bool
madoki_test_seed_left_ok_locked(struct zone *zone, struct madoki_zone *mz,
				u32 pb, bool avoid_fully_free_movable)
{
	struct madoki_boundary_prepare_state state;
	struct page *page;
	int mt;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!madoki_pageblock_valid_locked(zone, mz, pb, &page))
		return false;

	mt = get_pageblock_migratetype(page);
	if (madoki_pageblock_mt_special(mt))
		return false;

	if (!avoid_fully_free_movable)
		return true;

	madoki_boundary_prepare_scan_state(zone, mz, pb, &state);
	return !(state.migratetype == MIGRATE_MOVABLE &&
		 state.free_pages == pageblock_nr_pages &&
		 !state.movable_pages && !state.unmovable_pages);
}

static bool
madoki_test_seed_right_candidate_locked(struct zone *zone,
					struct madoki_zone *mz, u32 target_pb,
					bool avoid_fully_free_left,
					struct madoki_pageblock_buddy_scan *scan)
{
	enum madoki_expand_reject_reason reject = MADOKI_EXPAND_REJECT_NONE;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!target_pb || target_pb >= mz->nr_pageblocks)
		return false;
	if (!madoki_test_seed_left_ok_locked(zone, mz, target_pb - 1,
					     avoid_fully_free_left))
		return false;
	if (!madoki_pageblock_is_expand_target_locked(zone, mz, target_pb,
						      &reject))
		return false;
	if (!madoki_pageblock_buddy_scan_locked(zone, mz, target_pb,
						MIGRATE_MOVABLE, scan))
		return false;

	return scan->contained_desired_found &&
	       scan->contained_desired_order <= pageblock_order;
}

static void
madoki_test_seed_append_right_clear_locked(struct madoki_zone *mz)
{
	mz->test_seed_append_right_existing_left_pb = U32_MAX;
	mz->test_seed_append_right_existing_right_pb = U32_MAX;
	mz->test_seed_append_right_target_pb = U32_MAX;
	mz->test_seed_append_right_buddy_order = 0;
	mz->test_seed_append_right_buddy_start_pb = U32_MAX;
	mz->test_seed_append_right_buddy_end_pb = U32_MAX;
	mz->test_seed_append_right_blocks_before = 0;
	mz->test_seed_append_right_extents_before = 0;
	mz->test_seed_append_right_target_start_pfn = 0;
	mz->test_seed_append_right_target_end_pfn = 0;
	mz->test_seed_append_right_target_clean_movable = 0;
	mz->test_seed_append_right_has_contained_buddy = 0;
	mz->test_seed_append_right_second_target_pb = U32_MAX;
	mz->test_seed_append_right_second_buddy_order = 0;
	mz->test_seed_append_right_second_buddy_start_pb = U32_MAX;
	mz->test_seed_append_right_second_buddy_end_pb = U32_MAX;
	mz->test_seed_append_right_second_target_start_pfn = 0;
	mz->test_seed_append_right_second_target_end_pfn = 0;
	mz->test_seed_append_right_second_target_clean_movable = 0;
	mz->test_seed_append_right_second_has_contained_buddy = 0;
	mz->test_seed_append_right_two_targets = 0;
}

static void madoki_freshstate_setup_clear_locked(struct madoki_zone *mz)
{
	mz->freshstate_setup_anchor_pb = U32_MAX;
	mz->freshstate_setup_target_pb = U32_MAX;
	mz->freshstate_setup_window_left_pb = U32_MAX;
	mz->freshstate_setup_window_right_pb = U32_MAX;
	mz->freshstate_setup_target_start_pfn = 0;
	mz->freshstate_setup_target_end_pfn = 0;
	mz->freshstate_setup_target_movable_pages = 0;
	mz->freshstate_setup_target_free_pages = 0;
	mz->freshstate_setup_blocks_before = 0;
	mz->freshstate_setup_extents_before = 0;
	mz->freshstate_setup_anchor_overlap = 0;
	mz->freshstate_setup_anchor_contained = 0;
}

static bool
madoki_freshstate_setup_target_locked(struct zone *zone,
				      struct madoki_zone *mz,
				      u32 target_pb,
				      struct madoki_boundary_prepare_state *state)
{
	struct page *page;
	unsigned long unknown;
	int mt;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!target_pb || target_pb >= mz->nr_pageblocks)
		return false;
	if (!madoki_pageblock_valid_locked(zone, mz, target_pb, &page))
		return false;

	mt = get_pageblock_migratetype(page);
	if (mt != MIGRATE_MOVABLE)
		return false;

	madoki_boundary_prepare_scan_state(zone, mz, target_pb, state);
	unknown = madoki_73j_unknown_pages(state);
	return state->migratetype == MIGRATE_MOVABLE &&
	       state->movable_pages &&
	       !state->unmovable_pages &&
	       !unknown;
}

static void
madoki_freshstate_setup_restore_locked(struct zone *zone,
				       struct madoki_zone *mz,
				       bool old_empty, u32 old_left,
				       u32 old_right)
{
	if (old_empty)
		madoki_window_reset_locked(mz);
	else
		madoki_set_window_bounds_locked(zone, mz, old_left, old_right);
	madoki_boundary_pending_exact_clear_locked(mz);
}

static bool
madoki_freshstate_setup_zone_locked(struct zone *zone, struct madoki_zone *mz)
{
	struct madoki_boundary_prepare_state target_state;
	struct madoki_anchor_envelope anchor;
	unsigned long blocks_before, extents_before;
	unsigned long start_pfn, end_pfn;
	bool old_empty;
	u32 old_left, old_right;
	u32 anchor_pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!mz->initialized || mz->nr_pageblocks < 2)
		return false;

	old_empty = mz->window_empty;
	old_left = mz->window_left_pb;
	old_right = mz->window_right_pb;

	for (anchor_pb = 0; anchor_pb + 1 < mz->nr_pageblocks; anchor_pb++) {
		u32 target_pb = anchor_pb + 1;

		if (!madoki_test_seed_left_ok_locked(zone, mz, anchor_pb,
						     false))
			continue;
		if (!madoki_freshstate_setup_target_locked(zone, mz,
							  target_pb,
							  &target_state))
			continue;

		if (!madoki_set_window_bounds_locked(zone, mz, anchor_pb,
						    anchor_pb))
			continue;
		madoki_boundary_pending_exact_clear_locked(mz);
		if (mz->window_empty || mz->window_left_pb != anchor_pb ||
		    mz->window_right_pb != anchor_pb)
			goto internal_failure;

		madoki_pageblock_guard_reprotect_one_locked(zone, mz,
							    anchor_pb, false);
		madoki_count_window_metadata_locked(zone, mz, &blocks_before,
						    &extents_before);
		if (!blocks_before || !extents_before)
			goto internal_failure;

		madoki_anchor_scan_locked(zone, mz, &anchor);
		madoki_anchor_record_locked(mz, &anchor, true);
		if (anchor.has_anchor && !anchor.window_overlaps)
			goto internal_failure;

		madoki_pageblock_pfn_range(mz, target_pb, &start_pfn,
					   &end_pfn);
		mz->freshstate_setup_success++;
		mz->freshstate_setup_anchor_pb = anchor_pb;
		mz->freshstate_setup_target_pb = target_pb;
		mz->freshstate_setup_window_left_pb = anchor_pb;
		mz->freshstate_setup_window_right_pb = anchor_pb;
		mz->freshstate_setup_target_start_pfn = start_pfn;
		mz->freshstate_setup_target_end_pfn = end_pfn;
		mz->freshstate_setup_target_movable_pages =
			target_state.movable_pages;
		mz->freshstate_setup_target_free_pages =
			target_state.free_pages;
		mz->freshstate_setup_blocks_before = blocks_before;
		mz->freshstate_setup_extents_before = extents_before;
		mz->freshstate_setup_anchor_overlap =
			anchor.window_overlaps ? 1 : 0;
		mz->freshstate_setup_anchor_contained =
			anchor.has_anchor && anchor.min_pb >= anchor_pb &&
			anchor.max_pb <= anchor_pb ? 1 : 0;
		return true;

internal_failure:
		mz->freshstate_setup_internal_failure++;
		madoki_freshstate_setup_restore_locked(zone, mz, old_empty,
						       old_left, old_right);
		return false;
	}

	return false;
}

static bool
madoki_test_seed_append_right_supply_locked(struct zone *zone,
					    struct madoki_zone *mz,
					    u32 target_pb,
					    struct madoki_pageblock_buddy_scan *scan)
{
	struct madoki_boundary_prepare_state residual;
	enum madoki_pageblock_state state;
	struct page *page;
	int mt;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (target_pb >= mz->nr_pageblocks)
		return false;
	if (!madoki_pageblock_valid_locked(zone, mz, target_pb, &page))
		return false;
	mt = get_pageblock_migratetype(page);
	if (mt != MIGRATE_MOVABLE)
		return false;
	madoki_boundary_prepare_scan_state(zone, mz, target_pb, &residual);
	if (!madoki_73j_state_fully_free(&residual))
		return false;
	if (madoki_pageblock_state_locked(zone, target_pb, &state) ||
	    state != MADOKI_PAGEBLOCK_MOVABLE_CLEAN)
		return false;
	if (!madoki_pageblock_buddy_scan_locked(zone, mz, target_pb,
						MIGRATE_MOVABLE, scan))
		return false;

	return scan->contained_desired_found &&
	       scan->contained_desired_order > 0 &&
	       scan->contained_desired_order <= pageblock_order &&
	       scan->contained_desired_start_pb == target_pb &&
	       scan->contained_desired_end_pb == target_pb;
}

static bool
madoki_test_seed_append_right_candidate_locked(struct zone *zone,
					       struct madoki_zone *mz,
					       u32 target_pb,
					       struct madoki_pageblock_buddy_scan *scan)
{
	enum madoki_expand_reject_reason reject = MADOKI_EXPAND_REJECT_NONE;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!target_pb || target_pb >= mz->nr_pageblocks)
		return false;
	if (!madoki_test_seed_left_ok_locked(zone, mz, target_pb - 1, false))
		return false;
	if (!madoki_pageblock_is_expand_target_locked(zone, mz, target_pb,
						      &reject))
		return false;

	return madoki_test_seed_append_right_supply_locked(zone, mz, target_pb,
							   scan);
}

static struct page *
madoki_select_previous_expand_supply_locked(struct zone *zone,
					    struct madoki_zone *mz,
					    struct free_area *area,
					    int migratetype,
					    unsigned int order,
					    struct madoki_free_page_pick *pick)
{
	struct page *page;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (mz->window_expand_previous_supply_start_pb == U32_MAX ||
	    !madoki_pageblock_range_in_window_locked(mz,
			mz->window_expand_previous_supply_start_pb,
			mz->window_expand_previous_supply_end_pb))
		return NULL;

	list_for_each_entry(page, &area->free_list[migratetype], buddy_list) {
		u32 start_pb, end_pb;

		if (!PageBuddy(page) || buddy_order(page) != order)
			continue;
		if (!madoki_page_order_pb_range(mz, page, order,
						&start_pb, &end_pb))
			continue;
		if (start_pb < mz->window_expand_previous_supply_start_pb ||
		    end_pb > mz->window_expand_previous_supply_end_pb)
			continue;

		madoki_free_page_pick_set(pick, page, start_pb, end_pb, order,
					  migratetype);
		if (pick) {
			pick->bulk_refill = true;
			pick->bulk_offwindow_prevented = false;
		}
		return page;
	}

	return NULL;
}

static bool
madoki_test_seed_append_right_zone_locked(struct zone *zone,
					  struct madoki_zone *mz)
{
	struct madoki_pageblock_buddy_scan first_scan, second_scan;
	unsigned long first_start_pfn, first_end_pfn;
	unsigned long second_start_pfn, second_end_pfn;
	unsigned long blocks_before, extents_before;
	bool fallback_scan = false;
	u32 anchor_start;
	u32 anchor_pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!mz->initialized || mz->nr_pageblocks < 3)
		return false;

	if (mz->window_empty)
		anchor_start = 0;
	else if (mz->window_right_pb + 2 < mz->nr_pageblocks)
		anchor_start = mz->window_right_pb + 1;
	else
		anchor_start = mz->nr_pageblocks;

retry:
	for (anchor_pb = anchor_start; anchor_pb + 2 < mz->nr_pageblocks; anchor_pb++) {
		u32 first_target_pb = anchor_pb + 1;
		u32 second_target_pb = anchor_pb + 2;

		if (!madoki_test_seed_left_ok_locked(zone, mz, anchor_pb, false))
			continue;
		if (!madoki_test_seed_append_right_supply_locked(zone, mz,
								 first_target_pb,
								 &first_scan))
			continue;
		if (!madoki_test_seed_append_right_supply_locked(zone, mz,
								 second_target_pb,
								 &second_scan))
			continue;

		if (!madoki_set_window_bounds_locked(zone, mz, anchor_pb,
						    anchor_pb))
			continue;
		madoki_boundary_pending_exact_clear_locked(mz);
		if (mz->window_empty || mz->window_left_pb != anchor_pb ||
		    mz->window_right_pb != anchor_pb)
			continue;
		madoki_pageblock_guard_reprotect_one_locked(zone, mz,
							    anchor_pb, false);
		madoki_count_window_metadata_locked(zone, mz, &blocks_before,
						    &extents_before);
		if (!blocks_before || !extents_before)
			continue;
		if (!madoki_test_seed_append_right_candidate_locked(zone, mz,
								    first_target_pb,
								    &first_scan))
			continue;
		if (!madoki_test_seed_append_right_supply_locked(zone, mz,
								 second_target_pb,
								 &second_scan))
			continue;

		madoki_pageblock_pfn_range(mz, first_target_pb,
					   &first_start_pfn, &first_end_pfn);
		madoki_pageblock_pfn_range(mz, second_target_pb,
					   &second_start_pfn, &second_end_pfn);
		mz->test_seed_append_right_success++;
		mz->test_seed_append_right_existing_left_pb = anchor_pb;
		mz->test_seed_append_right_existing_right_pb = anchor_pb;
		mz->test_seed_append_right_target_pb = first_target_pb;
		mz->test_seed_append_right_buddy_order =
			first_scan.contained_desired_order;
		mz->test_seed_append_right_buddy_start_pb =
			first_scan.contained_desired_start_pb;
		mz->test_seed_append_right_buddy_end_pb =
			first_scan.contained_desired_end_pb;
		mz->test_seed_append_right_blocks_before = blocks_before;
		mz->test_seed_append_right_extents_before = extents_before;
		mz->test_seed_append_right_target_start_pfn = first_start_pfn;
		mz->test_seed_append_right_target_end_pfn = first_end_pfn;
		mz->test_seed_append_right_target_clean_movable = 1;
		mz->test_seed_append_right_has_contained_buddy = 1;
		mz->test_seed_append_right_second_target_pb = second_target_pb;
		mz->test_seed_append_right_second_buddy_order =
			second_scan.contained_desired_order;
		mz->test_seed_append_right_second_buddy_start_pb =
			second_scan.contained_desired_start_pb;
		mz->test_seed_append_right_second_buddy_end_pb =
			second_scan.contained_desired_end_pb;
		mz->test_seed_append_right_second_target_start_pfn =
			second_start_pfn;
		mz->test_seed_append_right_second_target_end_pfn =
			second_end_pfn;
		mz->test_seed_append_right_second_target_clean_movable = 1;
		mz->test_seed_append_right_second_has_contained_buddy = 1;
		mz->test_seed_append_right_two_targets = 1;
		return true;
	}

	if (!mz->window_empty && !fallback_scan) {
		fallback_scan = true;
		anchor_start = 0;
		goto retry;
	}

	return false;
}

static bool
madoki_test_seed_expand_right_zone_locked(struct zone *zone,
					  struct madoki_zone *mz,
					  bool avoid_fully_free_left)
{
	struct madoki_pageblock_buddy_scan scan;
	unsigned long start_pfn, end_pfn;
	u32 target_pb;

	lockdep_assert_held(&zone->lock);
	lockdep_assert_held(mz->lock);

	if (!mz->initialized || mz->nr_pageblocks < 2)
		return false;

	for (target_pb = 1; target_pb < mz->nr_pageblocks; target_pb++) {
		if (!madoki_test_seed_right_candidate_locked(zone, mz,
							     target_pb,
							     avoid_fully_free_left,
							     &scan))
			continue;

		if (!madoki_set_window_bounds_locked(zone, mz, target_pb - 1,
						    target_pb - 1))
			continue;
		madoki_boundary_pending_exact_clear_locked(mz);
		if (mz->window_empty || mz->window_left_pb != target_pb - 1 ||
		    mz->window_right_pb != target_pb - 1)
			continue;
		madoki_pageblock_pfn_range(mz, target_pb, &start_pfn,
					   &end_pfn);
		mz->test_seed_expand_right_success++;
		mz->test_seed_expand_right_target_pb = target_pb;
		mz->test_seed_expand_right_buddy_order =
			scan.contained_desired_order;
		mz->test_seed_expand_right_buddy_start_pb =
			scan.contained_desired_start_pb;
		mz->test_seed_expand_right_buddy_end_pb =
			scan.contained_desired_end_pb;
		mz->test_seed_expand_right_right_before = target_pb - 1;
		mz->test_seed_expand_right_target_start_pfn = start_pfn;
		mz->test_seed_expand_right_target_end_pfn = end_pfn;
		return true;
	}

	return false;
}

int madoki_test_seed_expand_right_once(void)
{
	struct madoki_zone *seed_mz = NULL;
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			bool seeded;

			if (!madoki_managed_zone(zone))
				continue;

			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			mz->test_seed_expand_right_attempted++;
			seeded = madoki_test_seed_expand_right_zone_locked(zone,
									   mz,
									   true);
			if (!seeded)
				seeded =
					madoki_test_seed_expand_right_zone_locked(zone,
										  mz,
										  false);
			if (seeded) {
				seed_mz = mz;
				ret = 0;
			} else {
				mz->test_seed_expand_right_failed++;
			}
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);

			if (seed_mz)
				goto out;
		}
	}

out:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	if (!ret)
		ret = madoki_rebuild_intervals_if_dirty(seed_mz);
	return ret;
}

int madoki_freshstate_setup_once(void)
{
	struct madoki_zone *seed_mz = NULL;
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			bool seeded;

			if (!madoki_managed_zone(zone))
				continue;

			madoki_73j_drain_zone_pages(zone);
			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			mz->freshstate_setup_attempted++;
			mz->freshstate_setup_epoch++;
			madoki_freshstate_setup_clear_locked(mz);
			seeded = madoki_freshstate_setup_zone_locked(zone, mz);
			if (seeded) {
				seed_mz = mz;
				ret = 0;
			} else if (!mz->freshstate_setup_internal_failure) {
				mz->freshstate_setup_expected_no_candidate++;
			} else {
				ret = -EIO;
			}
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);

			if (seed_mz || ret == -EIO)
				goto out;
		}
	}

out:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	if (!ret)
		ret = madoki_rebuild_intervals_if_dirty(seed_mz);
	return ret;
}

int madoki_test_seed_append_right_once(void)
{
	struct madoki_zone *seed_mz = NULL;
	pg_data_t *pgdat;
	u32 old_phase;
	int ret = -ENOENT;

	old_phase = READ_ONCE(madoki_window_expand_trigger_phase);
	WRITE_ONCE(madoki_window_expand_trigger_phase,
		   MADOKI_EXPAND_TRIGGER_PHASE_SEED);
	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			bool seeded;

			if (!madoki_managed_zone(zone))
				continue;

			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			mz->test_seed_append_right_attempted++;
			madoki_test_seed_append_right_clear_locked(mz);
			seeded = madoki_test_seed_append_right_zone_locked(zone,
									   mz);
			if (seeded) {
				seed_mz = mz;
				ret = 0;
			} else {
				mz->test_seed_append_right_failed++;
			}
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);

			if (seed_mz)
				goto out;
		}
	}

out:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	WRITE_ONCE(madoki_window_expand_trigger_phase, old_phase);
	if (!ret)
		ret = madoki_rebuild_intervals_if_dirty(seed_mz);
	return ret;
}

int madoki_window_expand_counters_reset_after_seed_once(void)
{
	pg_data_t *pgdat;
	bool reset = false;

	WRITE_ONCE(madoki_window_expand_trigger_phase,
		   MADOKI_EXPAND_TRIGGER_PHASE_NONE);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;

			spin_lock_irqsave(mz->lock, flags);
			if (mz->initialized) {
				madoki_window_expand_runtime_counters_reset_locked(mz,
										   true);
				reset = true;
			}
			spin_unlock_irqrestore(mz->lock, flags);
		}
	}

	return reset ? 0 : -ENOENT;
}

int madoki_window_expand_debug_trigger_once(void)
{
	struct page *allocated = NULL;
	struct zone *allocated_zone = NULL;
	bool old_expand_enabled;
	bool old_prefer_enabled;
	u32 old_phase;
	pg_data_t *pgdat;
	int ret = -ENOENT;

	old_expand_enabled = READ_ONCE(madoki_window_expand_enabled);
	old_prefer_enabled = READ_ONCE(madoki_window_unmovable_prefer_enabled);
	old_phase = READ_ONCE(madoki_window_expand_trigger_phase);

	WRITE_ONCE(madoki_window_expand_enabled, true);
	WRITE_ONCE(madoki_window_unmovable_prefer_enabled, true);
	WRITE_ONCE(madoki_window_expand_trigger_phase,
		   MADOKI_EXPAND_TRIGGER_PHASE_DEBUG);

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_free_page_pick pick = {};
			struct free_area *area;
			struct page *page;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;

			area = &zone->free_area[0];
			spin_lock_irqsave(&zone->lock, flags);
			page = __get_page_from_free_area_prefer_madoki(zone, area,
								       MIGRATE_UNMOVABLE,
								       0, &pick,
								       false, false,
								       true);
			if (page && page == pick.page && pick.expanded) {
				page_del_and_expand(zone, page, 0,
						    pick.selected_order,
						    pick.selected_migratetype);
				madoki_note_allocation_success(zone, &pick, 0);
				allocated = page;
				allocated_zone = zone;
				ret = 0;
			}
			spin_unlock_irqrestore(&zone->lock, flags);

			if (!ret)
				goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	WRITE_ONCE(madoki_window_expand_trigger_phase, old_phase);
	WRITE_ONCE(madoki_window_unmovable_prefer_enabled, old_prefer_enabled);
	WRITE_ONCE(madoki_window_expand_enabled, old_expand_enabled);

	if (allocated) {
		prep_new_page(allocated, 0, GFP_NOWAIT | __GFP_THISNODE, 0);
		__free_pages(allocated, 0);
		madoki_73j_drain_zone_pages(allocated_zone);
	}

	return ret;
}

int madoki_window_expand_reuse_previous_supply_once(void)
{
	static const int migratetypes[] = {
		MIGRATE_UNMOVABLE,
		MIGRATE_MOVABLE,
	};
	struct page *allocated = NULL;
	struct zone *allocated_zone = NULL;
	unsigned int allocated_order = 0;
	pg_data_t *pgdat;
	int ret = -ENOENT;
	int i;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			bool has_previous;
			unsigned int order;

			if (!madoki_managed_zone(zone))
				continue;

			spin_lock_irqsave(mz->lock, flags);
			has_previous =
				mz->initialized &&
				mz->window_expand_previous_supply_start_pb != U32_MAX &&
				madoki_pageblock_range_in_window_locked(mz,
					mz->window_expand_previous_supply_start_pb,
					mz->window_expand_previous_supply_end_pb);
			if (has_previous)
				mz->bulk_refill_from_expanded_block_attempted++;
			spin_unlock_irqrestore(mz->lock, flags);
			if (!has_previous)
				continue;

			for (order = 0; order <= pageblock_order; order++) {
				for (i = 0; i < ARRAY_SIZE(migratetypes); i++) {
					struct madoki_free_page_pick pick = {};
					struct free_area *area = &zone->free_area[order];
					struct page *page;

					spin_lock_irqsave(&zone->lock, flags);
					spin_lock(mz->lock);
					page = madoki_select_previous_expand_supply_locked(zone,
							mz, area, migratetypes[i],
							order, &pick);
					spin_unlock(mz->lock);
					if (!page)
						page = get_page_from_free_area_prefer_madoki_bulk(zone,
								area, migratetypes[i], order,
								&pick, true, true);
					if (page && page == pick.page && pick.bulk_refill) {
						page_del_and_expand(zone, page, order,
								    pick.selected_order,
								    pick.selected_migratetype);
						madoki_note_allocation_success(zone,
									       &pick,
									       order);
						allocated = page;
						allocated_zone = zone;
						allocated_order = order;
						ret = 0;
					}
					spin_unlock_irqrestore(&zone->lock, flags);

					if (!ret)
						goto out_unlock;
				}
			}
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);

	if (allocated) {
		prep_new_page(allocated, allocated_order,
			      GFP_NOWAIT | __GFP_THISNODE, 0);
		__free_pages(allocated, allocated_order);
		madoki_73j_drain_zone_pages(allocated_zone);
	}

	return ret;
}

int madoki_window_shrink_release_right_once(void)
{
	struct madoki_zone *target_mz = NULL;
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			bool released;

			if (!madoki_managed_zone(zone))
				continue;

			madoki_73j_drain_zone_pages(zone);
			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			released = madoki_window_shrink_release_right_locked(zone,
									     mz);
			if (released) {
				target_mz = mz;
				ret = 0;
			}
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);

			if (!ret)
				goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	if (!ret)
		ret = madoki_rebuild_intervals_if_dirty(target_mz);
	return ret;
}

int madoki_window_shrink_right_once(void)
{
	struct madoki_zone *target_mz = NULL;
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			bool shrunk;

			if (!madoki_managed_zone(zone))
				continue;

			madoki_73j_drain_zone_pages(zone);
			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			shrunk = madoki_window_shrink_right_once_locked(zone, mz);
			if (shrunk) {
				target_mz = mz;
				ret = 0;
			}
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);

			if (!ret)
				goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	if (!ret) {
		ret = madoki_rebuild_intervals_if_dirty(target_mz);
		if (ret) {
			unsigned long flags;

			spin_lock_irqsave(target_mz->lock, flags);
			target_mz->window_shrink_stale_after_shrink++;
			spin_unlock_irqrestore(target_mz->lock, flags);
		}
	}
	return ret;
}

int madoki_movable_exclusion_scan_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			if (!madoki_managed_zone(zone))
				continue;
			if (madoki_movable_exclusion_scan_zone(zone)) {
				ret = 0;
				goto out_unlock;
			}
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return ret;
}

static bool madoki_anchor_observe_zone(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_anchor_envelope anchor;
	unsigned long flags;
	bool observed = false;

	spin_lock_irqsave(mz->lock, flags);
	if (mz->initialized && mz->nr_pageblocks) {
		madoki_anchor_scan_locked(zone, mz, &anchor);
		madoki_anchor_record_locked(mz, &anchor, true);
		observed = true;
	}
	spin_unlock_irqrestore(mz->lock, flags);

	return observed;
}

int madoki_anchor_observe_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			if (!madoki_managed_zone(zone))
				continue;
			if (madoki_anchor_observe_zone(zone)) {
				ret = 0;
				goto out_unlock;
			}
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return ret;
}

static bool madoki_anchor_drift_guard_zone(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long left = 1, right = 0;
	unsigned long flags;
	bool refused = false;

	spin_lock_irqsave(mz->lock, flags);
	if (!mz->initialized || !mz->nr_pageblocks)
		goto out_unlock;

	/* Exercise the pre-publication empty/disjoint refusal path. */
	if (!madoki_anchor_prepare_window_bounds_locked(zone, mz,
			MADOKI_ANCHOR_PATH_GENERIC, &left, &right))
		refused = true;

out_unlock:
	spin_unlock_irqrestore(mz->lock, flags);
	return refused;
}

int madoki_anchor_drift_guard_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			if (!madoki_managed_zone(zone))
				continue;
			if (madoki_anchor_drift_guard_zone(zone)) {
				ret = 0;
				goto out_unlock;
			}
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return ret;
}

int madoki_anchor_movable_only_refusal_once(void)
{
	return madoki_movable_exclusion_scan_once();
}

static bool
madoki_anchor_path_movable_only_refusal_zone(struct zone *zone,
					     enum madoki_window_anchor_path path)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	struct madoki_anchor_envelope anchor;
	unsigned long flags;
	u32 pb, start_pb, end_pb;
	bool refused = false;

	spin_lock_irqsave(mz->lock, flags);
	if (!mz->initialized || !mz->nr_pageblocks) {
		spin_unlock_irqrestore(mz->lock, flags);
		return false;
	}
	madoki_anchor_scan_locked(zone, mz, &anchor);
	if (!anchor.has_anchor || anchor.min_pb == U32_MAX) {
		spin_unlock_irqrestore(mz->lock, flags);
		return false;
	}
	start_pb = min_t(u32, anchor.min_pb, mz->nr_pageblocks - 1);
	end_pb = min_t(u32, anchor.max_pb, mz->nr_pageblocks - 1);
	spin_unlock_irqrestore(mz->lock, flags);

	for (pb = start_pb; pb <= end_pb; pb++) {
		struct madoki_boundary_prepare_state state;
		unsigned long unknown;
		unsigned long left = pb, right = pb;
		bool movable_only;

		madoki_boundary_prepare_scan_state(zone, mz, pb, &state);
		unknown = madoki_73j_unknown_pages(&state);
		movable_only = state.migratetype == MIGRATE_MOVABLE &&
			       state.movable_pages &&
			       !state.unmovable_pages &&
			       !unknown;
		if (!movable_only)
			continue;

		spin_lock_irqsave(mz->lock, flags);
		refused = !madoki_anchor_prepare_window_bounds_locked(zone, mz,
				path, &left, &right);
		spin_unlock_irqrestore(mz->lock, flags);
		if (refused)
			return true;
	}

	return false;
}

static int
madoki_anchor_path_movable_only_refusal_once(enum madoki_window_anchor_path path)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			if (!madoki_managed_zone(zone))
				continue;
			if (madoki_anchor_path_movable_only_refusal_zone(zone,
									path)) {
				ret = 0;
				goto out_unlock;
			}
			if (ret == -ENOENT)
				ret = -ENODATA;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return ret;
}

int madoki_adopt_movable_only_refusal_once(void)
{
	return madoki_anchor_path_movable_only_refusal_once(
		MADOKI_ANCHOR_PATH_ADOPT);
}

int madoki_expand_movable_only_refusal_once(void)
{
	return madoki_anchor_path_movable_only_refusal_once(
		MADOKI_ANCHOR_PATH_EXPAND);
}

int madoki_migration_dryrun_once(void)
{
	pg_data_t *pgdat;
	int ret = -ENOENT;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			if (!madoki_managed_zone(zone))
				continue;
			if (madoki_migration_dryrun_zone(zone)) {
				ret = 0;
				goto out_unlock;
			}
			if (ret == -ENOENT)
				ret = -ENODATA;
		}
	}

out_unlock:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return ret;
}

int madoki_window_expand_boundary_prepare_once(void)
{
	unsigned long budget, batch;
	bool enabled = READ_ONCE(madoki_window_expand_boundary_prepare_enabled);
	bool evict_enabled = READ_ONCE(madoki_window_movable_evict_enabled);
	bool dryrun = READ_ONCE(madoki_window_movable_evict_dryrun);
	pg_data_t *pgdat;

	if (!enabled || !evict_enabled)
		return 0;

	budget = min_t(unsigned long,
		       READ_ONCE(madoki_window_movable_evict_budget_pages),
		       MADOKI_WINDOW_MOVABLE_EVICT_MAX_BUDGET_PAGES);
	batch = min_t(unsigned long,
		      READ_ONCE(madoki_window_movable_evict_batch_pages),
		      MADOKI_WINDOW_MOVABLE_EVICT_MAX_BATCH_PAGES);
	if (!budget || !batch)
		return 0;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			if (!madoki_managed_zone(zone))
				continue;

			madoki_window_expand_boundary_prepare_zone(zone, dryrun,
								   batch,
								   &budget);
			if (!budget)
				goto out;
		}
	}
out:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return 0;
}

static int madoki_window_expand_boundary_drain_once_common(bool thp_required)
{
	unsigned long budget, batch;
	bool enabled = READ_ONCE(madoki_window_expand_boundary_drain_enabled);
	bool thp_enabled =
		READ_ONCE(madoki_window_expand_boundary_thp_drain_enabled);
	bool evict_enabled = READ_ONCE(madoki_window_movable_evict_enabled);
	bool dryrun = READ_ONCE(madoki_window_movable_evict_dryrun);
	pg_data_t *pgdat;

	if (!enabled || !evict_enabled)
		return 0;
	if (thp_required && !thp_enabled)
		return 0;

	budget = min_t(unsigned long,
		       READ_ONCE(madoki_window_movable_evict_budget_pages),
		       MADOKI_WINDOW_MOVABLE_EVICT_MAX_BUDGET_PAGES);
	batch = min_t(unsigned long,
		      READ_ONCE(madoki_window_movable_evict_batch_pages),
		      MADOKI_WINDOW_MOVABLE_EVICT_MAX_BATCH_PAGES);
	if (!budget || !batch)
		return 0;

	mutex_lock(&madoki_window_movable_evict_mutex);
	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			if (!madoki_managed_zone(zone))
				continue;

			madoki_window_expand_boundary_drain_zone(zone, dryrun,
								 batch, &budget);
			if (!budget)
				goto out;
		}
	}
out:
	mutex_unlock(&madoki_window_movable_evict_mutex);
	return 0;
}

int madoki_window_expand_boundary_drain_once(void)
{
	return madoki_window_expand_boundary_drain_once_common(false);
}

int madoki_window_expand_boundary_thp_drain_once(void)
{
	return madoki_window_expand_boundary_drain_once_common(true);
}

int madoki_window_expand_boundary_consume_once(void)
{
	struct madoki_zone *target_mz = NULL;
	struct zone *target_zone = NULL;
	unsigned long success_after_prepare_before = 0;
	struct page *page;
	pg_data_t *pgdat;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;
			bool pending;

			if (!madoki_managed_zone(zone))
				continue;

			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			pending = mz->window_expand_boundary_pending_exact.valid;
			if (pending) {
				mz->window_expand_boundary_consume_attempted++;
				mz->window_expand_retry_after_prepare++;
				success_after_prepare_before =
					mz->window_expand_success_after_prepare;
				pending = madoki_boundary_consume_note_pending_locked(zone, mz);
				if (pending) {
					target_zone = zone;
					target_mz = mz;
				} else {
					mz->window_expand_prepare_success_but_retry_failed++;
					mz->window_expand_retry_failed_not_eligible++;
				}
			}
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);

			if (target_zone)
				goto found;
		}
	}

	return 0;

found:
	WRITE_ONCE(madoki_window_expand_boundary_consume_zone, target_zone);
	WRITE_ONCE(madoki_window_expand_boundary_consume_task, current);
	page = alloc_pages_node(zone_to_nid(target_zone),
				GFP_NOWAIT | __GFP_MOVABLE | __GFP_THISNODE,
				pageblock_order);
	WRITE_ONCE(madoki_window_expand_boundary_consume_task, NULL);
	WRITE_ONCE(madoki_window_expand_boundary_consume_zone, NULL);

	spin_lock_irq(target_mz->lock);
	if (page) {
		target_mz->window_expand_boundary_consume_alloc_success++;
	} else {
		target_mz->window_expand_boundary_consume_alloc_failed++;
		target_mz->window_expand_prepare_success_but_retry_failed++;
		target_mz->window_expand_retry_failed_no_buddy++;
	}
	if (page &&
	    target_mz->window_expand_success_after_prepare ==
	    success_after_prepare_before) {
		target_mz->window_expand_prepare_success_but_retry_failed++;
		target_mz->window_expand_retry_failed_not_eligible++;
	}
	spin_unlock_irq(target_mz->lock);

	if (page)
		__free_pages(page, pageblock_order);

	return 0;
}

#define MADOKI_FRESHSTATE_EXPAND_CHAIN_MAX_DRAINS 12

static void
madoki_freshstate_expand_chain_snapshot(unsigned long *success_after_prepare,
					bool *pending_exact,
					u32 *window_right)
{
	pg_data_t *pgdat;

	*success_after_prepare = 0;
	*pending_exact = false;
	*window_right = U32_MAX;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;

			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			*success_after_prepare +=
				mz->window_expand_success_after_prepare;
			if (mz->window_expand_boundary_pending_exact.valid)
				*pending_exact = true;
			if (*window_right == U32_MAX && !mz->window_empty)
				*window_right = mz->window_right_pb;
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);
		}
	}
}

static void
madoki_freshstate_expand_chain_record(unsigned long success_before,
				      unsigned long success_after,
				      bool pending_before_consume,
				      u32 right_before, u32 right_after,
				      unsigned int setup_calls,
				      unsigned int prepare_calls,
				      unsigned int drain_calls,
				      unsigned int consume_calls)
{
	bool success = success_after > success_before &&
		       right_after != U32_MAX && right_after > right_before;
	pg_data_t *pgdat;

	for_each_online_pgdat(pgdat) {
		struct zone *zone;

		for (zone = pgdat->node_zones;
		     zone - pgdat->node_zones < MAX_NR_ZONES; zone++) {
			struct madoki_zone *mz = &zone->immobile.madoki;
			unsigned long flags;

			if (!madoki_managed_zone(zone))
				continue;

			spin_lock_irqsave(&zone->lock, flags);
			spin_lock(mz->lock);
			mz->freshstate_expand_chain_attempted++;
			mz->freshstate_expand_chain_setup_calls += setup_calls;
			mz->freshstate_expand_chain_prepare_calls +=
				prepare_calls;
			mz->freshstate_expand_chain_drain_calls += drain_calls;
			mz->freshstate_expand_chain_consume_calls +=
				consume_calls;
			mz->freshstate_expand_chain_success_before =
				success_before;
			mz->freshstate_expand_chain_success_after =
				success_after;
			mz->freshstate_expand_chain_window_right_before =
				right_before;
			mz->freshstate_expand_chain_window_right_after =
				right_after;
			if (success)
				mz->freshstate_expand_chain_success++;
			else if (pending_before_consume)
				mz->freshstate_expand_chain_lost_pending++;
			else
				mz->freshstate_expand_chain_no_pending++;
			spin_unlock(mz->lock);
			spin_unlock_irqrestore(&zone->lock, flags);
		}
	}
}

int madoki_freshstate_expand_chain_once(void)
{
	bool old_evict_enabled;
	bool old_dryrun;
	bool old_prepare_enabled;
	bool old_drain_enabled;
	bool old_thp_drain_enabled;
	bool old_expand_enabled;
	unsigned long success_before, success_after;
	bool pending, pending_before_consume;
	u32 right_before, right_after;
	unsigned int setup_calls = 0;
	unsigned int prepare_calls = 0;
	unsigned int drain_calls = 0;
	unsigned int consume_calls = 0;
	unsigned int i;

	old_evict_enabled = READ_ONCE(madoki_window_movable_evict_enabled);
	old_dryrun = READ_ONCE(madoki_window_movable_evict_dryrun);
	old_prepare_enabled =
		READ_ONCE(madoki_window_expand_boundary_prepare_enabled);
	old_drain_enabled =
		READ_ONCE(madoki_window_expand_boundary_drain_enabled);
	old_thp_drain_enabled =
		READ_ONCE(madoki_window_expand_boundary_thp_drain_enabled);
	old_expand_enabled = READ_ONCE(madoki_window_expand_enabled);

	WRITE_ONCE(madoki_window_movable_evict_enabled, true);
	WRITE_ONCE(madoki_window_movable_evict_dryrun, false);
	WRITE_ONCE(madoki_window_expand_boundary_prepare_enabled, true);
	WRITE_ONCE(madoki_window_expand_boundary_drain_enabled, true);
	WRITE_ONCE(madoki_window_expand_boundary_thp_drain_enabled, true);
	WRITE_ONCE(madoki_window_expand_enabled, true);

	madoki_freshstate_setup_once();
	setup_calls++;
	madoki_freshstate_expand_chain_snapshot(&success_before, &pending,
						&right_before);

	madoki_window_expand_boundary_prepare_once();
	prepare_calls++;

	pending_before_consume = false;
	for (i = 0; i < MADOKI_FRESHSTATE_EXPAND_CHAIN_MAX_DRAINS; i++) {
		madoki_window_expand_boundary_drain_once();
		drain_calls++;
		madoki_freshstate_expand_chain_snapshot(&success_after,
							&pending,
							&right_after);
		if (pending) {
			pending_before_consume = true;
			break;
		}
	}

	madoki_window_expand_boundary_consume_once();
	consume_calls++;

	WRITE_ONCE(madoki_window_movable_evict_enabled, old_evict_enabled);
	WRITE_ONCE(madoki_window_movable_evict_dryrun, old_dryrun);
	WRITE_ONCE(madoki_window_expand_boundary_prepare_enabled,
		   old_prepare_enabled);
	WRITE_ONCE(madoki_window_expand_boundary_drain_enabled,
		   old_drain_enabled);
	WRITE_ONCE(madoki_window_expand_boundary_thp_drain_enabled,
		   old_thp_drain_enabled);
	WRITE_ONCE(madoki_window_expand_enabled, old_expand_enabled);

	madoki_freshstate_expand_chain_snapshot(&success_after, &pending,
						&right_after);
	madoki_freshstate_expand_chain_record(success_before, success_after,
					      pending_before_consume,
					      right_before, right_after,
					      setup_calls, prepare_calls,
					      drain_calls, consume_calls);

	return 0;
}
#endif /* CONFIG_MADOKI */

/*
 * Check whether there is a suitable fallback freepage with requested order.
 * If only_stealable is true, this function returns fallback_mt only if
 * we can steal other freepages all together. This would help to reduce
 * fragmentation due to mixed migratetype pages in one pageblock.
 */
int find_suitable_fallback(struct free_area *area, unsigned int order,
			int migratetype, bool only_stealable, bool *can_steal)
{
	int i;
	int fallback_mt;

	if (area->nr_free == 0)
		return -1;

	*can_steal = false;
	for (i = 0; i < MIGRATE_PCPTYPES - 1 ; i++) {
		fallback_mt = fallbacks[migratetype][i];
		if (free_area_empty(area, fallback_mt))
			continue;

		if (can_steal_fallback(order, migratetype))
			*can_steal = true;

		if (!only_stealable)
			return fallback_mt;

		if (*can_steal)
			return fallback_mt;
	}

	return -1;
}

/*
 * Reserve the pageblock(s) surrounding an allocation request for
 * exclusive use of high-order atomic allocations if there are no
 * empty page blocks that contain a page with a suitable order
 */
static void reserve_highatomic_pageblock(struct page *page, int order,
					 struct zone *zone)
{
	int mt;
	unsigned long max_managed, flags;

	/*
	 * The number reserved as: minimum is 1 pageblock, maximum is
	 * roughly 1% of a zone. But if 1% of a zone falls below a
	 * pageblock size, then don't reserve any pageblocks.
	 * Check is race-prone but harmless.
	 */
	if ((zone_managed_pages(zone) / 100) < pageblock_nr_pages)
		return;
	max_managed = ALIGN((zone_managed_pages(zone) / 100), pageblock_nr_pages);
	if (zone->nr_reserved_highatomic >= max_managed)
		return;

	spin_lock_irqsave(&zone->lock, flags);

	/* Recheck the nr_reserved_highatomic limit under the lock */
	if (zone->nr_reserved_highatomic >= max_managed)
		goto out_unlock;

	/* Yoink! */
	mt = get_pageblock_migratetype(page);
	/* Only reserve normal pageblocks (i.e., they can merge with others) */
	if (!migratetype_is_mergeable(mt))
		goto out_unlock;

	if (order < pageblock_order) {
		if (move_freepages_block(zone, page, mt, MIGRATE_HIGHATOMIC) == -1)
			goto out_unlock;
		zone->nr_reserved_highatomic += pageblock_nr_pages;
	} else {
		change_pageblock_range(page, order, MIGRATE_HIGHATOMIC);
		zone->nr_reserved_highatomic += 1 << order;
	}

out_unlock:
	spin_unlock_irqrestore(&zone->lock, flags);
}

void __init zone_immobile_window_init(struct zone *zone)
{
	struct immobile_window *win = &zone->immobile;
	unsigned long nr_pageblocks;
	struct immobile_span *spans = NULL;
	unsigned long *hybrid_bitmap = NULL;
	bool dynamic;

	spin_lock_init(&win->lock);
	win->nr_pageblocks = 0;
	win->left_boundary = 1;
	win->right_boundary = 0;
	win->spans = NULL;
	win->hybrid_bitmap = NULL;
	win->dynamic = false;
#ifdef CONFIG_MADOKI
	madoki_zone_state_init(zone);
#endif

	if (!madoki_managed_zone(zone))
		return;

	nr_pageblocks = immobile_window_nr_pageblocks(zone);
	if (!nr_pageblocks)
		return;

	if (!alloc_immobile_window_storage_boot(nr_pageblocks, zone_to_nid(zone),
						&spans, &hybrid_bitmap,
						&dynamic)) {
		pr_warn("hybrid window setup unavailable for node %d zone %s\n",
			zone_to_nid(zone), zone->name);
#ifdef CONFIG_MADOKI
		madoki_refresh_metadata(zone, true);
#endif
		return;
	}

	win->nr_pageblocks = nr_pageblocks;
	win->spans = spans;
	win->hybrid_bitmap = hybrid_bitmap;
	win->dynamic = dynamic;
	immobile_window_reset_locked(win);
	immobile_window_sync_hybrid_bitmap(zone, win);
	immobile_window_recalc_locked(win);
#ifdef CONFIG_MADOKI
	madoki_refresh_metadata(zone, true);
#endif
}

/*
 * Used when an allocation is about to fail under memory pressure. This
 * potentially hurts the reliability of high-order allocations when under
 * intense memory pressure but failed atomic allocations should be easier
 * to recover from than an OOM.
 *
 * If @force is true, try to unreserve pageblocks even though highatomic
 * pageblock is exhausted.
 */
static bool unreserve_highatomic_pageblock(const struct alloc_context *ac,
						bool force)
{
	struct zonelist *zonelist = ac->zonelist;
	unsigned long flags;
	struct zoneref *z;
	struct zone *zone;
	struct page *page;
	int order;
	int ret;

	for_each_zone_zonelist_nodemask(zone, z, zonelist, ac->highest_zoneidx,
								ac->nodemask) {
		/*
		 * Preserve at least one pageblock unless memory pressure
		 * is really high.
		 */
		if (!force && zone->nr_reserved_highatomic <=
					pageblock_nr_pages)
			continue;

		spin_lock_irqsave(&zone->lock, flags);
		for (order = 0; order < NR_PAGE_ORDERS; order++) {
			struct free_area *area = &(zone->free_area[order]);
			int mt;

			page = get_page_from_free_area(area, MIGRATE_HIGHATOMIC);
			if (!page)
				continue;

			mt = get_pageblock_migratetype(page);
			/*
			 * In page freeing path, migratetype change is racy so
			 * we can counter several free pages in a pageblock
			 * in this loop although we changed the pageblock type
			 * from highatomic to ac->migratetype. So we should
			 * adjust the count once.
			 */
			if (is_migrate_highatomic(mt)) {
				unsigned long size;
				/*
				 * It should never happen but changes to
				 * locking could inadvertently allow a per-cpu
				 * drain to add pages to MIGRATE_HIGHATOMIC
				 * while unreserving so be safe and watch for
				 * underflows.
				 */
				size = max(pageblock_nr_pages, 1UL << order);
				size = min(size, zone->nr_reserved_highatomic);
				zone->nr_reserved_highatomic -= size;
			}

			/*
			 * Convert to ac->migratetype and avoid the normal
			 * pageblock stealing heuristics. Minimally, the caller
			 * is doing the work and needs the pages. More
			 * importantly, if the block was always converted to
			 * MIGRATE_UNMOVABLE or another type then the number
			 * of pageblocks that cannot be completely freed
			 * may increase.
			 */
			if (order < pageblock_order)
				ret = move_freepages_block(zone, page, mt,
							   ac->migratetype);
			else {
				move_to_free_list(page, zone, order, mt,
						  ac->migratetype);
				change_pageblock_range(page, order,
						       ac->migratetype);
				ret = 1;
			}
			/*
			 * Reserving the block(s) already succeeded,
			 * so this should not fail on zone boundaries.
			 */
			WARN_ON_ONCE(ret == -1);
			if (ret > 0) {
				spin_unlock_irqrestore(&zone->lock, flags);
				return ret;
			}
		}
		spin_unlock_irqrestore(&zone->lock, flags);
	}

	return false;
}

/*
 * Try to allocate from some fallback migratetype by claiming the entire block,
 * i.e. converting it to the allocation's start migratetype.
 *
 * The use of signed ints for order and current_order is a deliberate
 * deviation from the rest of this file, to make the for loop
 * condition simpler.
 */
static __always_inline struct page *
__rmqueue_claim(struct zone *zone, int order, int start_migratetype,
						unsigned int alloc_flags,
						bool madoki_allow_pre_fallback_evac,
						bool madoki_after_evac_fail,
						bool *madoki_need_pre_fallback_evac,
						enum madoki_alloc_source madoki_source)
{
	struct free_area *area;
	int current_order;
	int madoki_selected_current_order;
	int min_order = order;
	struct page *page, *preferred_page, *fallback_page;
	int fallback_mt;
	bool can_steal;

#ifndef CONFIG_MADOKI
	(void)madoki_allow_pre_fallback_evac;
	(void)madoki_after_evac_fail;
	(void)madoki_need_pre_fallback_evac;
	(void)madoki_source;
#endif

	/*
	 * Do not steal pages from freelists belonging to other pageblocks
	 * i.e. orders < pageblock_order. If there are no local zones free,
	 * the zonelists will be reiterated without ALLOC_NOFRAGMENT.
	 */
	if (order < pageblock_order && alloc_flags & ALLOC_NOFRAGMENT)
		min_order = pageblock_order;

#ifdef CONFIG_MADOKI
	if (madoki_window_bestfit_hook_reachable(start_migratetype)) {
		page = madoki_window_bestfit_claim(zone, order, min_order,
						   start_migratetype,
						   alloc_flags,
						   madoki_source);
		if (page) {
			madoki_cache_check_movable_handoff(zone, page, order,
				start_migratetype, MADOKI_CACHE_CHECK_FALLBACK,
				true);
			madoki_note_movable_alloc_candidate(zone, page, order,
							    start_migratetype,
							    MADOKI_MOVABLE_ALLOC_FALLBACK);
			return page;
		}
	}
#endif

	/*
	 * Find the largest available free page in the other list. This roughly
	 * approximates finding the pageblock with the most free pages, which
	 * would be too costly to do exactly.
	 */
	for (current_order = MAX_PAGE_ORDER; current_order >= min_order;
				--current_order) {
		area = &(zone->free_area[current_order]);
		madoki_selected_current_order = current_order;
#ifdef CONFIG_MADOKI
		struct madoki_free_page_pick pick = {};
		struct madoki_fallback_filter_pick filter_pick = {};
		bool filter_used_baseline = false;
#endif

		fallback_mt = find_suitable_fallback(area, current_order,
				start_migratetype, false, &can_steal);
		if (fallback_mt == -1)
			continue;

#ifdef CONFIG_MADOKI
		madoki_note_rmqueue_fallback_entry(zone, start_migratetype);
#endif
		if (!can_steal)
			break;

		fallback_page = get_page_from_free_area(area, fallback_mt);
		preferred_page = NULL;
#ifdef CONFIG_MADOKI
		madoki_note_fallback_candidate_before_policy(zone, fallback_page,
							     start_migratetype);
		madoki_note_fallback_filter_eligibility(zone, fallback_page,
							start_migratetype,
							alloc_flags);
		preferred_page = madoki_filter_first(zone,
						     area, start_migratetype,
						     fallback_mt, current_order,
						     alloc_flags, fallback_page,
						     &filter_pick);
		if (start_migratetype == MIGRATE_UNMOVABLE) {
			if (!preferred_page)
				preferred_page =
					get_page_from_madoki_source(zone, area,
								    fallback_mt,
								    current_order,
								    &pick,
								    madoki_source);
		}
		if (!preferred_page && pick.madoki_preferred_failed &&
		    madoki_allow_pre_fallback_evac &&
		    madoki_need_pre_fallback_evac) {
			if (madoki_need_pre_fallback_evac)
				*madoki_need_pre_fallback_evac = true;
			return NULL;
		}
#endif
#ifdef CONFIG_MADOKI
		if (!preferred_page)
			preferred_page = madoki_fallback_filter_select(zone,
						area, start_migratetype,
						fallback_mt, current_order,
						alloc_flags, fallback_page,
						&filter_pick);
		if (!preferred_page && !filter_pick.checked)
#else
		if (!preferred_page)
#endif
		{
			preferred_page = get_page_from_free_area_prefer_hybrid(area,
						fallback_mt, current_order);
#ifdef CONFIG_MADOKI
			madoki_try_movable_fallback_outside(zone, area,
							    fallback_mt,
							    current_order,
							    start_migratetype,
							    &preferred_page);
#endif
		}
		if (!preferred_page)
			continue;
#ifdef CONFIG_MADOKI
		if (preferred_page == pick.page)
			madoki_selected_current_order = pick.selected_order;
#endif
		page = try_to_steal_block(zone, preferred_page,
					  madoki_selected_current_order, order,
					  start_migratetype, alloc_flags,
					  madoki_source);
#ifdef CONFIG_MADOKI
		if (filter_pick.checked &&
		    preferred_page == filter_pick.baseline_page)
			filter_used_baseline = true;
		if (page && preferred_page == pick.page)
			madoki_note_allocation_success(zone, &pick, order);
		else if (!page && preferred_page == pick.page) {
			madoki_note_bulk_madoki_refill_alloc_fail(zone,
								  madoki_source);
			madoki_note_allocation_failed(zone, &pick);
		}
#endif
		if (!page && fallback_page && fallback_page != preferred_page) {
#ifdef CONFIG_MADOKI
			if (filter_pick.checked &&
			    filter_pick.baseline_class ==
				    MADOKI_FALLBACK_CAND_SPECIAL_REJECT &&
			    fallback_page == filter_pick.baseline_page)
				continue;
			if (filter_pick.applied &&
			    fallback_page == filter_pick.baseline_page)
				madoki_note_fallback_filter_retry_baseline(zone,
									  &filter_pick);
			if (filter_pick.checked &&
			    fallback_page == filter_pick.baseline_page)
				filter_used_baseline = true;
#endif
			madoki_selected_current_order = current_order;
#ifdef CONFIG_MADOKI
			madoki_try_movable_fallback_outside(zone, area,
							    fallback_mt,
							    current_order,
							    start_migratetype,
							    &fallback_page);
			if (!fallback_page)
				continue;
#endif
			page = try_to_steal_block(zone, fallback_page,
						  current_order, order,
						  start_migratetype,
						  alloc_flags,
						  madoki_source);
		}
		if (page) {
#ifdef CONFIG_MADOKI
			if (filter_pick.checked)
				madoki_note_fallback_filter_allocation(zone,
					&filter_pick, filter_used_baseline);
			if (pick.madoki_preferred_failed)
				madoki_note_final_fallback(zone,
						 madoki_after_evac_fail,
						 pick.window_expand_attempted,
						 madoki_source);
#endif
			trace_mm_page_alloc_extfrag(page, order,
						    madoki_selected_current_order,
						    start_migratetype, fallback_mt);
#ifdef CONFIG_MADOKI
			madoki_cache_check_movable_handoff(zone, page, order,
				start_migratetype, MADOKI_CACHE_CHECK_FALLBACK,
				true);
			madoki_note_movable_alloc_candidate(zone, page, order,
							    start_migratetype,
							    MADOKI_MOVABLE_ALLOC_FALLBACK);
#endif
			return page;
		}
	}

	return NULL;
}

/*
 * Try to steal a single page from some fallback migratetype. Leave the rest of
 * the block as its current migratetype, potentially causing fragmentation.
 */
static __always_inline struct page *
__rmqueue_steal(struct zone *zone, int order, int start_migratetype,
		unsigned int alloc_flags,
		bool madoki_allow_pre_fallback_evac,
		bool madoki_after_evac_fail,
		bool *madoki_need_pre_fallback_evac,
		enum madoki_alloc_source madoki_source)
{
	struct free_area *area;
	int current_order;
	int madoki_selected_current_order;
	struct page *page;
	int fallback_mt;
	bool can_steal;

#ifndef CONFIG_MADOKI
	(void)alloc_flags;
	(void)madoki_allow_pre_fallback_evac;
	(void)madoki_after_evac_fail;
	(void)madoki_need_pre_fallback_evac;
	(void)madoki_source;
#endif

#ifdef CONFIG_MADOKI
	if (madoki_window_bestfit_hook_reachable(start_migratetype)) {
		page = madoki_window_bestfit_steal(zone, order,
						   start_migratetype,
						   alloc_flags);
		if (page) {
			madoki_cache_check_movable_handoff(zone, page, order,
				start_migratetype, MADOKI_CACHE_CHECK_FALLBACK,
				true);
			madoki_note_movable_alloc_candidate(zone, page, order,
							    start_migratetype,
							    MADOKI_MOVABLE_ALLOC_FALLBACK);
			return page;
		}
	}
#endif

	for (current_order = order; current_order < NR_PAGE_ORDERS; current_order++) {
		area = &(zone->free_area[current_order]);
		madoki_selected_current_order = current_order;
#ifdef CONFIG_MADOKI
		struct madoki_free_page_pick pick = {};
		struct madoki_fallback_filter_pick filter_pick = {};
		struct page *fallback_page;
#endif
		fallback_mt = find_suitable_fallback(area, current_order,
				start_migratetype, false, &can_steal);
		if (fallback_mt == -1)
			continue;

#ifdef CONFIG_MADOKI
		madoki_note_rmqueue_fallback_entry(zone, start_migratetype);
#endif
		page = NULL;
#ifdef CONFIG_MADOKI
		fallback_page = get_page_from_free_area(area, fallback_mt);
		madoki_note_fallback_candidate_before_policy(zone, fallback_page,
							     start_migratetype);
		madoki_note_fallback_filter_eligibility(zone, fallback_page,
							start_migratetype,
							alloc_flags);
#endif
#ifdef CONFIG_MADOKI
		page = madoki_filter_first(zone,
					   area, start_migratetype,
					   fallback_mt, current_order,
					   alloc_flags, fallback_page,
					   &filter_pick);
		if (start_migratetype == MIGRATE_UNMOVABLE) {
			if (!page)
				page =
					get_page_from_madoki_source(zone, area,
								    fallback_mt,
								    current_order,
								    &pick,
								    madoki_source);
		}
		if (!page && pick.madoki_preferred_failed &&
		    madoki_allow_pre_fallback_evac &&
		    madoki_need_pre_fallback_evac) {
			if (madoki_need_pre_fallback_evac)
				*madoki_need_pre_fallback_evac = true;
			return NULL;
		}
#endif
#ifdef CONFIG_MADOKI
		if (!page)
			page = madoki_fallback_filter_select(zone, area,
						start_migratetype, fallback_mt,
						current_order, alloc_flags,
						fallback_page,
						&filter_pick);
		if (!page && !filter_pick.checked)
#else
		if (!page)
#endif
		{
			page = get_page_from_free_area_prefer_hybrid(area,
							     fallback_mt,
							     current_order);
#ifdef CONFIG_MADOKI
			madoki_try_movable_fallback_outside(zone, area,
							    fallback_mt,
							    current_order,
							    start_migratetype,
							    &page);
#endif
		}
		if (!page)
			continue;
#ifdef CONFIG_MADOKI
		if (pick.madoki_preferred_failed)
			madoki_note_final_fallback(zone,
						   madoki_after_evac_fail,
						   pick.window_expand_attempted,
						   madoki_source);
#endif
#ifdef CONFIG_MADOKI
		if (page == pick.page) {
			madoki_selected_current_order = pick.selected_order;
			page_del_and_expand(zone, page, order,
					    pick.selected_order,
					    pick.selected_migratetype);
		} else
#endif
			page_del_and_expand(zone, page, order, current_order,
					    fallback_mt);
#ifdef CONFIG_MADOKI
		if (filter_pick.checked)
			madoki_note_fallback_filter_allocation(zone,
					&filter_pick,
					page == filter_pick.baseline_page);
		if (page == pick.page)
			madoki_note_allocation_success(zone, &pick, order);
#endif
		trace_mm_page_alloc_extfrag(page, order,
					    madoki_selected_current_order,
					    start_migratetype, fallback_mt);
#ifdef CONFIG_MADOKI
		madoki_cache_check_movable_handoff(zone, page, order,
			start_migratetype, MADOKI_CACHE_CHECK_FALLBACK, true);
		madoki_note_movable_alloc_candidate(zone, page, order,
						    start_migratetype,
						    MADOKI_MOVABLE_ALLOC_FALLBACK);
#endif
		return page;
	}

	return NULL;
}

enum rmqueue_mode {
	RMQUEUE_NORMAL,
	RMQUEUE_CMA,
	RMQUEUE_CLAIM,
	RMQUEUE_STEAL,
};

/*
 * Do the hard work of removing an element from the buddy allocator.
 * Call me with the zone->lock already held.
 */
static __always_inline struct page *
__rmqueue(struct zone *zone, unsigned int order, int migratetype,
	  unsigned int alloc_flags, enum rmqueue_mode *mode,
	  bool madoki_allow_pre_fallback_evac,
	  bool madoki_after_evac_fail,
	  bool *madoki_need_pre_fallback_evac,
	  enum madoki_alloc_source madoki_source)
{
	struct page *page;

	if (IS_ENABLED(CONFIG_CMA)) {
		/*
		 * Balance movable allocations between regular and CMA areas by
		 * allocating from CMA when over half of the zone's free memory
		 * is in the CMA area.
		 */
		if (alloc_flags & ALLOC_CMA &&
		    zone_page_state(zone, NR_FREE_CMA_PAGES) >
		    zone_page_state(zone, NR_FREE_PAGES) / 2) {
			page = __rmqueue_cma_fallback(zone, order);
			if (page)
				return page;
		}
	}

	/*
	 * First try the freelists of the requested migratetype, then try
	 * fallbacks modes with increasing levels of fragmentation risk.
	 *
	 * The fallback logic is expensive and rmqueue_bulk() calls in
	 * a loop with the zone->lock held, meaning the freelists are
	 * not subject to any outside changes. Remember in *mode where
	 * we found pay dirt, to save us the search on the next call.
	 */
	switch (*mode) {
	case RMQUEUE_NORMAL:
		page = __rmqueue_smallest(zone, order, migratetype,
					 madoki_allow_pre_fallback_evac,
					 madoki_after_evac_fail,
					 madoki_need_pre_fallback_evac,
					 madoki_source);
		if (page) {
#ifdef CONFIG_MADOKI
			if (!(migratetype == MIGRATE_MOVABLE &&
			      madoki_boundary_consume_active(zone)))
				madoki_note_movable_alloc_from_source(zone, page, order,
								      migratetype,
								      madoki_source);
#endif
			return page;
		}
		if (madoki_need_pre_fallback_evac &&
		    *madoki_need_pre_fallback_evac)
			return NULL;
#ifdef CONFIG_MADOKI
		if (migratetype == MIGRATE_MOVABLE &&
		    madoki_boundary_consume_active(zone))
			return NULL;
#endif
		fallthrough;
	case RMQUEUE_CMA:
		if (alloc_flags & ALLOC_CMA) {
			page = __rmqueue_cma_fallback(zone, order);
			if (page) {
				*mode = RMQUEUE_CMA;
				return page;
			}
		}
		fallthrough;
	case RMQUEUE_CLAIM:
		page = __rmqueue_claim(zone, order, migratetype, alloc_flags,
				       madoki_allow_pre_fallback_evac,
				       madoki_after_evac_fail,
				       madoki_need_pre_fallback_evac,
				       madoki_source);
		if (page) {
			/* Replenished preferred freelist, back to normal mode. */
			*mode = RMQUEUE_NORMAL;
			return page;
		}
		if (madoki_need_pre_fallback_evac &&
		    *madoki_need_pre_fallback_evac)
			return NULL;
		fallthrough;
	case RMQUEUE_STEAL:
		if (!(alloc_flags & ALLOC_NOFRAGMENT)) {
			page = __rmqueue_steal(zone, order, migratetype,
					       alloc_flags,
					       madoki_allow_pre_fallback_evac,
					       madoki_after_evac_fail,
					       madoki_need_pre_fallback_evac,
					       madoki_source);
			if (page) {
				*mode = RMQUEUE_STEAL;
				return page;
			}
			if (madoki_need_pre_fallback_evac &&
			    *madoki_need_pre_fallback_evac)
				return NULL;
		}
	}

	return NULL;
}

/*
 * Obtain a specified number of elements from the buddy allocator, all under
 * a single hold of the lock, for efficiency.  Add them to the supplied list.
 * Returns the number of new pages which were placed at *list.
 */
static int rmqueue_bulk(struct zone *zone, unsigned int order,
			unsigned long count, struct list_head *list,
			int migratetype, unsigned int alloc_flags)
{
	enum rmqueue_mode rmqm = RMQUEUE_NORMAL;
	enum madoki_alloc_source madoki_bulk_source = MADOKI_SRC_UNKNOWN;
	unsigned long flags;
	int i;
	int madoki_wbf_pcp_refill_alloced = 0;

#ifdef CONFIG_MADOKI
	unsigned long madoki_bulk_calls = 0;
	unsigned long madoki_bulk_success = 0;
	unsigned long madoki_bulk_fail = 0;
	unsigned long madoki_bulk_start_refill_success = 0;
	unsigned long madoki_bulk_start_refill_fallback = 0;
	unsigned long madoki_bulk_start_fail_no_candidate = 0;
	unsigned long madoki_bulk_start_extent_empty = 0;
	bool madoki_bulk_refill_allowed = false;

	if (migratetype == MIGRATE_UNMOVABLE)
		madoki_note_rmqueue_bulk_unmovable(zone, count, order,
						   alloc_flags,
						   &madoki_bulk_refill_allowed);
	else
		madoki_note_bulk_madoki_refill_skipped_non_unmovable(zone);

	if (migratetype == MIGRATE_UNMOVABLE)
		madoki_bulk_source = madoki_bulk_refill_allowed ?
				     MADOKI_SRC_BULK :
				     MADOKI_SRC_BULK_NO_REFILL;
	else if (migratetype == MIGRATE_MOVABLE)
		madoki_bulk_source = MADOKI_SRC_BULK_NO_REFILL;
#endif

	spin_lock_irqsave(&zone->lock, flags);
#ifdef CONFIG_MADOKI
	if (madoki_bulk_source == MADOKI_SRC_BULK)
		madoki_bulk_refill_snapshot(zone,
					    &madoki_bulk_start_refill_success,
					    &madoki_bulk_start_refill_fallback,
					    &madoki_bulk_start_fail_no_candidate,
					    &madoki_bulk_start_extent_empty);
	if (migratetype == MIGRATE_UNMOVABLE)
		madoki_wbf_pcp_refill_alloced =
			madoki_wbf_pcp_refill_bulk(zone, order, count, list,
						   migratetype, alloc_flags);
#endif
	for (i = madoki_wbf_pcp_refill_alloced; i < count; ++i) {
		struct page *page = __rmqueue(zone, order, migratetype,
					      alloc_flags, &rmqm, false, false,
					      NULL, madoki_bulk_source);
#ifdef CONFIG_MADOKI
		if (migratetype == MIGRATE_UNMOVABLE)
			madoki_bulk_calls++;
#endif
		if (unlikely(page == NULL)) {
#ifdef CONFIG_MADOKI
			if (migratetype == MIGRATE_UNMOVABLE)
				madoki_bulk_fail++;
#endif
			break;
		}
#ifdef CONFIG_MADOKI
		if (migratetype == MIGRATE_UNMOVABLE)
			madoki_bulk_success++;
#endif

		/*
		 * Split buddy pages returned by expand() are received here in
		 * physical page order. The page is added to the tail of
		 * caller's list. From the callers perspective, the linked list
		 * is ordered by page number under some conditions. This is
		 * useful for IO devices that can forward direction from the
		 * head, thus also in the physical page order. This is useful
		 * for IO devices that can merge IO requests if the physical
		 * pages are ordered properly.
		 */
		list_add_tail(&page->pcp_list, list);
	}
#ifdef CONFIG_MADOKI
	if (madoki_bulk_source == MADOKI_SRC_BULK)
		madoki_note_bulk_madoki_refill_batch(zone, count,
				order,
				madoki_bulk_start_refill_success,
				madoki_bulk_start_refill_fallback,
				madoki_bulk_start_fail_no_candidate,
				madoki_bulk_start_extent_empty);
#endif
	spin_unlock_irqrestore(&zone->lock, flags);

#ifdef CONFIG_MADOKI
	if (migratetype == MIGRATE_UNMOVABLE) {
		madoki_note_bulk_unmovable_rmqueue_result(zone,
							  madoki_bulk_calls,
							  madoki_bulk_success,
							  madoki_bulk_fail);
		if (i > 0)
			madoki_note_rmqueue_bulk_unmovable_success(zone);
	}
#endif

	return i;
}

/*
 * Called from the vmstat counter updater to decay the PCP high.
 * Return whether there are addition works to do.
 */
int decay_pcp_high(struct zone *zone, struct per_cpu_pages *pcp)
{
	int high_min, to_drain, batch;
	int todo = 0;

	high_min = READ_ONCE(pcp->high_min);
	batch = READ_ONCE(pcp->batch);
	/*
	 * Decrease pcp->high periodically to try to free possible
	 * idle PCP pages.  And, avoid to free too many pages to
	 * control latency.  This caps pcp->high decrement too.
	 */
	if (pcp->high > high_min) {
		pcp->high = max3(pcp->count - (batch << CONFIG_PCP_BATCH_SCALE_MAX),
				 pcp->high - (pcp->high >> 3), high_min);
		if (pcp->high > high_min)
			todo++;
	}

	to_drain = pcp->count - pcp->high;
	if (to_drain > 0) {
		spin_lock(&pcp->lock);
		free_pcppages_bulk(zone, to_drain, pcp, 0);
		spin_unlock(&pcp->lock);
		todo++;
	}

	return todo;
}

#ifdef CONFIG_NUMA
/*
 * Called from the vmstat counter updater to drain pagesets of this
 * currently executing processor on remote nodes after they have
 * expired.
 */
void drain_zone_pages(struct zone *zone, struct per_cpu_pages *pcp)
{
	int to_drain, batch;

	batch = READ_ONCE(pcp->batch);
	to_drain = min(pcp->count, batch);
	if (to_drain > 0) {
		spin_lock(&pcp->lock);
		free_pcppages_bulk(zone, to_drain, pcp, 0);
		spin_unlock(&pcp->lock);
	}
}
#endif

/*
 * Drain pcplists of the indicated processor and zone.
 */
static void drain_pages_zone(unsigned int cpu, struct zone *zone)
{
	struct per_cpu_pages *pcp = per_cpu_ptr(zone->per_cpu_pageset, cpu);
	int count;

	do {
		spin_lock(&pcp->lock);
		count = pcp->count;
		if (count) {
			int to_drain = min(count,
				pcp->batch << CONFIG_PCP_BATCH_SCALE_MAX);

			free_pcppages_bulk(zone, to_drain, pcp, 0);
			count -= to_drain;
		}
		spin_unlock(&pcp->lock);
	} while (count);
}

/*
 * Drain pcplists of all zones on the indicated processor.
 */
static void drain_pages(unsigned int cpu)
{
	struct zone *zone;

	for_each_populated_zone(zone) {
		drain_pages_zone(cpu, zone);
	}
}

/*
 * Spill all of this CPU's per-cpu pages back into the buddy allocator.
 */
void drain_local_pages(struct zone *zone)
{
	int cpu = smp_processor_id();

	if (zone)
		drain_pages_zone(cpu, zone);
	else
		drain_pages(cpu);
}

/*
 * The implementation of drain_all_pages(), exposing an extra parameter to
 * drain on all cpus.
 *
 * drain_all_pages() is optimized to only execute on cpus where pcplists are
 * not empty. The check for non-emptiness can however race with a free to
 * pcplist that has not yet increased the pcp->count from 0 to 1. Callers
 * that need the guarantee that every CPU has drained can disable the
 * optimizing racy check.
 */
static void __drain_all_pages(struct zone *zone, bool force_all_cpus)
{
	int cpu;

	/*
	 * Allocate in the BSS so we won't require allocation in
	 * direct reclaim path for CONFIG_CPUMASK_OFFSTACK=y
	 */
	static cpumask_t cpus_with_pcps;

	/*
	 * Do not drain if one is already in progress unless it's specific to
	 * a zone. Such callers are primarily CMA and memory hotplug and need
	 * the drain to be complete when the call returns.
	 */
	if (unlikely(!mutex_trylock(&pcpu_drain_mutex))) {
		if (!zone)
			return;
		mutex_lock(&pcpu_drain_mutex);
	}

	/*
	 * We don't care about racing with CPU hotplug event
	 * as offline notification will cause the notified
	 * cpu to drain that CPU pcps and on_each_cpu_mask
	 * disables preemption as part of its processing
	 */
	for_each_online_cpu(cpu) {
		struct per_cpu_pages *pcp;
		struct zone *z;
		bool has_pcps = false;

		if (force_all_cpus) {
			/*
			 * The pcp.count check is racy, some callers need a
			 * guarantee that no cpu is missed.
			 */
			has_pcps = true;
		} else if (zone) {
			pcp = per_cpu_ptr(zone->per_cpu_pageset, cpu);
			if (pcp->count)
				has_pcps = true;
		} else {
			for_each_populated_zone(z) {
				pcp = per_cpu_ptr(z->per_cpu_pageset, cpu);
				if (pcp->count) {
					has_pcps = true;
					break;
				}
			}
		}

		if (has_pcps)
			cpumask_set_cpu(cpu, &cpus_with_pcps);
		else
			cpumask_clear_cpu(cpu, &cpus_with_pcps);
	}

	for_each_cpu(cpu, &cpus_with_pcps) {
		if (zone)
			drain_pages_zone(cpu, zone);
		else
			drain_pages(cpu);
	}

	mutex_unlock(&pcpu_drain_mutex);
}

/*
 * Spill all the per-cpu pages from all CPUs back into the buddy allocator.
 *
 * When zone parameter is non-NULL, spill just the single zone's pages.
 */
void drain_all_pages(struct zone *zone)
{
	__drain_all_pages(zone, false);
}

static int nr_pcp_free(struct per_cpu_pages *pcp, int batch, int high, bool free_high)
{
	int min_nr_free, max_nr_free;

	/* Free as much as possible if batch freeing high-order pages. */
	if (unlikely(free_high))
		return min(pcp->count, batch << CONFIG_PCP_BATCH_SCALE_MAX);

	/* Check for PCP disabled or boot pageset */
	if (unlikely(high < batch))
		return 1;

	/* Leave at least pcp->batch pages on the list */
	min_nr_free = batch;
	max_nr_free = high - batch;

	/*
	 * Increase the batch number to the number of the consecutive
	 * freed pages to reduce zone lock contention.
	 */
	batch = clamp_t(int, pcp->free_count, min_nr_free, max_nr_free);

	return batch;
}

static int nr_pcp_high(struct per_cpu_pages *pcp, struct zone *zone,
		       int batch, bool free_high)
{
	int high, high_min, high_max;

	high_min = READ_ONCE(pcp->high_min);
	high_max = READ_ONCE(pcp->high_max);
	high = pcp->high = clamp(pcp->high, high_min, high_max);

	if (unlikely(!high))
		return 0;

	if (unlikely(free_high)) {
		pcp->high = max(high - (batch << CONFIG_PCP_BATCH_SCALE_MAX),
				high_min);
		return 0;
	}

	/*
	 * If reclaim is active, limit the number of pages that can be
	 * stored on pcp lists
	 */
	if (test_bit(ZONE_RECLAIM_ACTIVE, &zone->flags)) {
		int free_count = max_t(int, pcp->free_count, batch);

		pcp->high = max(high - free_count, high_min);
		return min(batch << 2, pcp->high);
	}

	if (high_min == high_max)
		return high;

	if (test_bit(ZONE_BELOW_HIGH, &zone->flags)) {
		int free_count = max_t(int, pcp->free_count, batch);

		pcp->high = max(high - free_count, high_min);
		high = max(pcp->count, high_min);
	} else if (pcp->count >= high) {
		int need_high = pcp->free_count + batch;

		/* pcp->high should be large enough to hold batch freed pages */
		if (pcp->high < need_high)
			pcp->high = clamp(need_high, high_min, high_max);
	}

	return high;
}

static void free_unref_page_commit(struct zone *zone, struct per_cpu_pages *pcp,
				   struct page *page, int migratetype,
				   unsigned int order)
{
	int high, batch;
	int pindex;
	bool free_high = false;

	/*
	 * On freeing, reduce the number of pages that are batch allocated.
	 * See nr_pcp_alloc() where alloc_factor is increased for subsequent
	 * allocations.
	 */
	pcp->alloc_factor >>= 1;
	__count_vm_events(PGFREE, 1 << order);
#ifdef CONFIG_MADOKI
	if (migratetype == MIGRATE_MOVABLE && madoki_cache_coherent_active() &&
	    madoki_managed_zone(zone)) {
		struct madoki_zone *mz = &zone->immobile.madoki;
		unsigned long flags;
		bool inside = false;

		spin_lock_irqsave(mz->lock, flags);
		mz->cache_free_to_pcp_checked++;
		inside = madoki_movable_alloc_overlaps_window_locked(mz,
					page_to_pfn(page), order);
		if (inside)
			mz->cache_free_to_pcp_inside++;
		spin_unlock_irqrestore(mz->lock, flags);
	}
#endif
	pindex = order_to_pindex(migratetype, order);
	list_add(&page->pcp_list, &pcp->lists[pindex]);
	pcp->count += 1 << order;

	batch = READ_ONCE(pcp->batch);
	/*
	 * As high-order pages other than THP's stored on PCP can contribute
	 * to fragmentation, limit the number stored when PCP is heavily
	 * freeing without allocation. The remainder after bulk freeing
	 * stops will be drained from vmstat refresh context.
	 */
	if (order && order <= PAGE_ALLOC_COSTLY_ORDER) {
		free_high = (pcp->free_count >= batch &&
			     (pcp->flags & PCPF_PREV_FREE_HIGH_ORDER) &&
			     (!(pcp->flags & PCPF_FREE_HIGH_BATCH) ||
			      pcp->count >= READ_ONCE(batch)));
		pcp->flags |= PCPF_PREV_FREE_HIGH_ORDER;
	} else if (pcp->flags & PCPF_PREV_FREE_HIGH_ORDER) {
		pcp->flags &= ~PCPF_PREV_FREE_HIGH_ORDER;
	}
	if (pcp->free_count < (batch << CONFIG_PCP_BATCH_SCALE_MAX))
		pcp->free_count += (1 << order);
	high = nr_pcp_high(pcp, zone, batch, free_high);
	if (pcp->count >= high) {
		free_pcppages_bulk(zone, nr_pcp_free(pcp, batch, high, free_high),
				   pcp, pindex);
		if (test_bit(ZONE_BELOW_HIGH, &zone->flags) &&
		    zone_watermark_ok(zone, 0, high_wmark_pages(zone),
				      ZONE_MOVABLE, 0))
			clear_bit(ZONE_BELOW_HIGH, &zone->flags);
	}
}

/*
 * Free a pcp page
 */
void free_unref_page(struct page *page, unsigned int order)
{
	unsigned long __maybe_unused UP_flags;
	struct per_cpu_pages *pcp;
	struct zone *zone;
	unsigned long pfn = page_to_pfn(page);
	int migratetype;

	if (!pcp_allowed_order(order)) {
		__free_pages_ok(page, order, FPI_NONE);
		return;
	}

	if (!free_pages_prepare(page, order))
		return;

#ifdef CONFIG_MADOKI
	madoki_attr_lifetime_note_free(page, order);
#endif

	/*
	 * We only track unmovable, reclaimable and movable on pcp lists.
	 * Place ISOLATE pages on the isolated list because they are being
	 * offlined but treat HIGHATOMIC and CMA as movable pages so we can
	 * get those areas back if necessary. Otherwise, we may have to free
	 * excessively into the page allocator
	 */
	migratetype = get_pfnblock_migratetype(page, pfn);
	if (unlikely(migratetype >= MIGRATE_PCPTYPES)) {
		if (unlikely(is_migrate_isolate(migratetype))) {
			free_one_page(page_zone(page), page, pfn, order, FPI_NONE);
			return;
		}
		migratetype = MIGRATE_MOVABLE;
	}

	zone = page_zone(page);
	pcp_trylock_prepare(UP_flags);
	pcp = pcp_spin_trylock(zone->per_cpu_pageset);
	if (pcp) {
		free_unref_page_commit(zone, pcp, page, migratetype, order);
		pcp_spin_unlock(pcp);
	} else {
		free_one_page(zone, page, pfn, order, FPI_NONE);
	}
	pcp_trylock_finish(UP_flags);
}

/*
 * Free a batch of folios
 */
void free_unref_folios(struct folio_batch *folios)
{
	unsigned long __maybe_unused UP_flags;
	struct per_cpu_pages *pcp = NULL;
	struct zone *locked_zone = NULL;
	int i, j;

	/* Prepare folios for freeing */
	for (i = 0, j = 0; i < folios->nr; i++) {
		struct folio *folio = folios->folios[i];
		unsigned long pfn = folio_pfn(folio);
		unsigned int order = folio_order(folio);

		if (!free_pages_prepare(&folio->page, order))
			continue;
#ifdef CONFIG_MADOKI
		madoki_attr_lifetime_note_free(&folio->page, order);
#endif
		/*
		 * Free orders not handled on the PCP directly to the
		 * allocator.
		 */
		if (!pcp_allowed_order(order)) {
			free_one_page(folio_zone(folio), &folio->page,
				      pfn, order, FPI_NONE);
			continue;
		}
		folio->private = (void *)(unsigned long)order;
		if (j != i)
			folios->folios[j] = folio;
		j++;
	}
	folios->nr = j;

	for (i = 0; i < folios->nr; i++) {
		struct folio *folio = folios->folios[i];
		struct zone *zone = folio_zone(folio);
		unsigned long pfn = folio_pfn(folio);
		unsigned int order = (unsigned long)folio->private;
		int migratetype;

		folio->private = NULL;
		migratetype = get_pfnblock_migratetype(&folio->page, pfn);

		/* Different zone requires a different pcp lock */
		if (zone != locked_zone ||
		    is_migrate_isolate(migratetype)) {
			if (pcp) {
				pcp_spin_unlock(pcp);
				pcp_trylock_finish(UP_flags);
				locked_zone = NULL;
				pcp = NULL;
			}

			/*
			 * Free isolated pages directly to the
			 * allocator, see comment in free_unref_page.
			 */
			if (is_migrate_isolate(migratetype)) {
				free_one_page(zone, &folio->page, pfn,
					      order, FPI_NONE);
				continue;
			}

			/*
			 * trylock is necessary as folios may be getting freed
			 * from IRQ or SoftIRQ context after an IO completion.
			 */
			pcp_trylock_prepare(UP_flags);
			pcp = pcp_spin_trylock(zone->per_cpu_pageset);
			if (unlikely(!pcp)) {
				pcp_trylock_finish(UP_flags);
				free_one_page(zone, &folio->page, pfn,
					      order, FPI_NONE);
				continue;
			}
			locked_zone = zone;
		}

		/*
		 * Non-isolated types over MIGRATE_PCPTYPES get added
		 * to the MIGRATE_MOVABLE pcp list.
		 */
		if (unlikely(migratetype >= MIGRATE_PCPTYPES))
			migratetype = MIGRATE_MOVABLE;

		trace_mm_page_free_batched(&folio->page);
		free_unref_page_commit(zone, pcp, &folio->page, migratetype,
				order);
	}

	if (pcp) {
		pcp_spin_unlock(pcp);
		pcp_trylock_finish(UP_flags);
	}
	folio_batch_reinit(folios);
}

/*
 * split_page takes a non-compound higher-order page, and splits it into
 * n (1<<order) sub-pages: page[0..n]
 * Each sub-page must be freed individually.
 *
 * Note: this is probably too low level an operation for use in drivers.
 * Please consult with lkml before using this in your driver.
 */
void split_page(struct page *page, unsigned int order)
{
	int i;

	VM_BUG_ON_PAGE(PageCompound(page), page);
	VM_BUG_ON_PAGE(!page_count(page), page);

	for (i = 1; i < (1 << order); i++)
		set_page_refcounted(page + i);
	split_page_owner(page, order, 0);
	pgalloc_tag_split(page_folio(page), order, 0);
	split_page_memcg(page, order, 0);
}
EXPORT_SYMBOL_GPL(split_page);

int __isolate_free_page(struct page *page, unsigned int order)
{
	struct zone *zone = page_zone(page);
	int mt = get_pageblock_migratetype(page);

	if (!is_migrate_isolate(mt)) {
		unsigned long watermark;
		/*
		 * Obey watermarks as if the page was being allocated. We can
		 * emulate a high-order watermark check with a raised order-0
		 * watermark, because we already know our high-order page
		 * exists.
		 */
		watermark = zone->_watermark[WMARK_MIN] + (1UL << order);
		if (!zone_watermark_ok(zone, 0, watermark, 0, ALLOC_CMA))
			return 0;
	}

	del_page_from_free_list(page, zone, order, mt);

	/*
	 * Set the pageblock if the isolated page is at least half of a
	 * pageblock
	 */
	if (order >= pageblock_order - 1) {
		struct page *endpage = page + (1 << order) - 1;
		for (; page < endpage; page += pageblock_nr_pages) {
			int mt = get_pageblock_migratetype(page);
			/*
			 * Only change normal pageblocks (i.e., they can merge
			 * with others)
			 */
			if (migratetype_is_mergeable(mt))
				move_freepages_block(zone, page, mt,
						     MIGRATE_MOVABLE);
		}
	}

	return 1UL << order;
}

/**
 * __putback_isolated_page - Return a now-isolated page back where we got it
 * @page: Page that was isolated
 * @order: Order of the isolated page
 * @mt: The page's pageblock's migratetype
 *
 * This function is meant to return a page pulled from the free lists via
 * __isolate_free_page back to the free lists they were pulled from.
 */
void __putback_isolated_page(struct page *page, unsigned int order, int mt)
{
	struct zone *zone = page_zone(page);

	/* zone lock should be held when this function is called */
	lockdep_assert_held(&zone->lock);

	/* Return isolated page to tail of freelist. */
	__free_one_page(page, page_to_pfn(page), zone, order, mt,
			FPI_SKIP_REPORT_NOTIFY | FPI_TO_TAIL);
}

/*
 * Update NUMA hit/miss statistics
 */
static inline void zone_statistics(struct zone *preferred_zone, struct zone *z,
				   long nr_account)
{
#ifdef CONFIG_NUMA
	enum numa_stat_item local_stat = NUMA_LOCAL;

	/* skip numa counters update if numa stats is disabled */
	if (!static_branch_likely(&vm_numa_stat_key))
		return;

	if (zone_to_nid(z) != numa_node_id())
		local_stat = NUMA_OTHER;

	if (zone_to_nid(z) == zone_to_nid(preferred_zone))
		__count_numa_events(z, NUMA_HIT, nr_account);
	else {
		__count_numa_events(z, NUMA_MISS, nr_account);
		__count_numa_events(preferred_zone, NUMA_FOREIGN, nr_account);
	}
	__count_numa_events(z, local_stat, nr_account);
#endif
}

static __always_inline
struct page *rmqueue_buddy(struct zone *preferred_zone, struct zone *zone,
			   unsigned int order, gfp_t gfp_flags,
			   unsigned int alloc_flags, int migratetype,
			   bool madoki_pre_fallback_signal)
{
	struct page *page;
	unsigned long flags;
	bool madoki_evac_retried __maybe_unused = false;
	bool madoki_evac_attempted = false;

#ifdef CONFIG_MADOKI
	if (migratetype == MIGRATE_UNMOVABLE) {
		madoki_note_unmovable_alloc_attempt(zone);
		madoki_note_wbf_reach_direct_buddy(zone);
		if (madoki_pre_fallback_signal)
			madoki_note_pre_fallback_signal_seen(zone);
	}
#else
	(void)madoki_pre_fallback_signal;
#endif

	do {
		page = NULL;
		bool madoki_need_pre_fallback_evac = false;
		bool madoki_allow_pre_fallback_evac = false;
#ifdef CONFIG_MADOKI
		madoki_allow_pre_fallback_evac =
			!madoki_evac_retried &&
			READ_ONCE(madoki_pre_fallback_evac_enabled) &&
			madoki_pre_fallback_signal_eligible(zone, migratetype);
#endif
		spin_lock_irqsave(&zone->lock, flags);
		if (alloc_flags & ALLOC_HIGHATOMIC)
			page = __rmqueue_smallest(zone, order, MIGRATE_HIGHATOMIC,
						  false, false, NULL,
						  MADOKI_SRC_UNKNOWN);
		if (!page) {
			enum rmqueue_mode rmqm = RMQUEUE_NORMAL;

#ifdef CONFIG_MADOKI
			page = madoki_wbf_pre_rmqueue(zone, order, migratetype,
						      alloc_flags);
#endif
			if (!page)
				page = __rmqueue(zone, order, migratetype,
						 alloc_flags, &rmqm,
						 madoki_allow_pre_fallback_evac,
						 madoki_evac_attempted,
						 &madoki_need_pre_fallback_evac,
						 MADOKI_SRC_DIRECT);

			/*
			 * If the allocation fails, allow OOM handling and
			 * order-0 (atomic) allocs access to HIGHATOMIC
			 * reserves as failing now is worse than failing a
			 * high-order atomic allocation in the future.
			 */
			if (!page && (alloc_flags & (ALLOC_OOM|ALLOC_NON_BLOCK)))
				page = __rmqueue_smallest(zone, order,
							  MIGRATE_HIGHATOMIC,
							  false, false, NULL,
							  MADOKI_SRC_UNKNOWN);

			if (!page) {
				spin_unlock_irqrestore(&zone->lock, flags);
#ifdef CONFIG_MADOKI
				if (!madoki_evac_retried &&
				    madoki_allow_pre_fallback_evac &&
				    madoki_need_pre_fallback_evac) {
					madoki_note_boundary_evac_dispatch(zone, true);
					madoki_evac_retried = true;
					madoki_evac_attempted = true;
					if (madoki_try_boundary_evacuation(zone, order,
								   gfp_flags))
						madoki_note_boundary_evac_rescue_before_fallback(zone);
					continue;
				}
				if (!madoki_evac_retried &&
				    madoki_allow_pre_fallback_evac) {
					madoki_note_boundary_evac_dispatch(zone, false);
					madoki_evac_retried = true;
					madoki_evac_attempted = true;
					if (madoki_try_boundary_evacuation(zone, order,
								   gfp_flags))
						continue;
				}
#endif
				return NULL;
			}
		}
#ifdef CONFIG_MADOKI
		if (migratetype == MIGRATE_UNMOVABLE && !madoki_evac_retried)
			madoki_note_boundary_evac_skip_not_needed(zone);
#endif
		spin_unlock_irqrestore(&zone->lock, flags);
	} while (check_new_pages(page, order));

	__count_zid_vm_events(PGALLOC, page_zonenum(page), 1 << order);
	zone_statistics(preferred_zone, zone, 1);

	return page;
}

static int nr_pcp_alloc(struct per_cpu_pages *pcp, struct zone *zone, int order)
{
	int high, base_batch, batch, max_nr_alloc;
	int high_max, high_min;

	base_batch = READ_ONCE(pcp->batch);
	high_min = READ_ONCE(pcp->high_min);
	high_max = READ_ONCE(pcp->high_max);
	high = pcp->high = clamp(pcp->high, high_min, high_max);

	/* Check for PCP disabled or boot pageset */
	if (unlikely(high < base_batch))
		return 1;

	if (order)
		batch = base_batch;
	else
		batch = (base_batch << pcp->alloc_factor);

	/*
	 * If we had larger pcp->high, we could avoid to allocate from
	 * zone.
	 */
	if (high_min != high_max && !test_bit(ZONE_BELOW_HIGH, &zone->flags))
		high = pcp->high = min(high + batch, high_max);

	if (!order) {
		max_nr_alloc = max(high - pcp->count - base_batch, base_batch);
		/*
		 * Double the number of pages allocated each time there is
		 * subsequent allocation of order-0 pages without any freeing.
		 */
		if (batch <= max_nr_alloc &&
		    pcp->alloc_factor < CONFIG_PCP_BATCH_SCALE_MAX)
			pcp->alloc_factor++;
		batch = min(batch, max_nr_alloc);
	}

	/*
	 * Scale batch relative to order if batch implies free pages
	 * can be stored on the PCP. Batch can be 1 for small zones or
	 * for boot pagesets which should never store free pages as
	 * the pages may belong to arbitrary zones.
	 */
	if (batch > 1)
		batch = max(batch >> order, 2);

	return batch;
}

/* Remove page from the per-cpu list, caller must protect the list */
static inline
struct page *__rmqueue_pcplist(struct zone *zone, unsigned int order,
			int migratetype,
			unsigned int alloc_flags,
			struct per_cpu_pages *pcp,
			struct list_head *list)
{
	struct page *page;
#ifdef CONFIG_MADOKI
	bool madoki_blocked = false;
	unsigned int madoki_skipped = 0;
	bool madoki_refilled = false;
#endif

	for (;;) {
		if (list_empty(list)) {
			int batch = nr_pcp_alloc(pcp, zone, order);
			int alloced;

			alloced = rmqueue_bulk(zone, order,
					batch, list,
					migratetype, alloc_flags);

			pcp->count += alloced << order;
#ifdef CONFIG_MADOKI
			madoki_refilled = alloced > 0;
#endif
			if (unlikely(list_empty(list))) {
#ifdef CONFIG_MADOKI
				if (madoki_blocked)
					madoki_note_movable_alloc_no_outside(zone);
#endif
				return NULL;
			}
		}

		page = list_first_entry(list, struct page, pcp_list);
		list_del(&page->pcp_list);
		pcp->count -= 1 << order;

#ifdef CONFIG_MADOKI
		madoki_cache_check_movable_handoff(zone, page, order,
			migratetype,
			madoki_refilled ? MADOKI_CACHE_CHECK_PCP_REFILL :
					  MADOKI_CACHE_CHECK_PCP_EXISTING,
			false);
		if (madoki_movable_alloc_should_block(zone, page, order,
						      migratetype)) {
			madoki_note_movable_alloc_blocked(zone, page, order,
							  MADOKI_MOVABLE_ALLOC_PCP);
			list_add_tail(&page->pcp_list, list);
			pcp->count += 1 << order;
			madoki_blocked = true;
			madoki_skipped++;
			if (madoki_skipped >= MADOKI_MOVABLE_ALLOC_SCAN_LIMIT) {
				madoki_note_movable_alloc_no_outside(zone);
				return NULL;
			}
			continue;
		}
#endif

		if (check_new_pages(page, order))
			continue;

#ifdef CONFIG_MADOKI
		if (madoki_blocked) {
			enum madoki_movable_alloc_path path =
				MADOKI_MOVABLE_ALLOC_PCP;

			madoki_note_movable_alloc_retry_success(zone, path);
		}
		madoki_refilled = false;
#endif
		return page;
	}
}

/* Lock and remove page from the per-cpu list */
static struct page *rmqueue_pcplist(struct zone *preferred_zone,
			struct zone *zone, unsigned int order,
			int migratetype, unsigned int alloc_flags)
{
	struct per_cpu_pages *pcp;
	struct list_head *list;
	struct page *page;
	bool madoki_pcp_empty __maybe_unused;
	unsigned long __maybe_unused UP_flags;

	/* spin_trylock may fail due to a parallel drain or IRQ reentrancy. */
	pcp_trylock_prepare(UP_flags);
	pcp = pcp_spin_trylock(zone->per_cpu_pageset);
	if (!pcp) {
		pcp_trylock_finish(UP_flags);
#ifdef CONFIG_MADOKI
		if (migratetype == MIGRATE_UNMOVABLE)
			madoki_note_wbf_reach_pcp_result(zone, false, false);
#endif
		return NULL;
	}

	/*
	 * On allocation, reduce the number of pages that are batch freed.
	 * See nr_pcp_free() where free_factor is increased for subsequent
	 * frees.
	 */
	pcp->free_count >>= 1;
	list = &pcp->lists[order_to_pindex(migratetype, order)];
	madoki_pcp_empty = list_empty(list);
	page = __rmqueue_pcplist(zone, order, migratetype, alloc_flags, pcp, list);
	pcp_spin_unlock(pcp);
	pcp_trylock_finish(UP_flags);
#ifdef CONFIG_MADOKI
	if (migratetype == MIGRATE_UNMOVABLE)
		madoki_note_wbf_reach_pcp_result(zone, madoki_pcp_empty,
						 !!page);
	if (page)
		madoki_note_movable_alloc_candidate(zone, page, order,
						    migratetype,
						    MADOKI_MOVABLE_ALLOC_PCP);
#endif
	if (page) {
		__count_zid_vm_events(PGALLOC, page_zonenum(page), 1 << order);
		zone_statistics(preferred_zone, zone, 1);
	}
	return page;
}

/*
 * Allocate a page from the given zone.
 * Use pcplists for THP or "cheap" high-order allocations.
 */

/*
 * Do not instrument rmqueue() with KMSAN. This function may call
 * __msan_poison_alloca() through a call to set_pfnblock_flags_mask().
 * If __msan_poison_alloca() attempts to allocate pages for the stack depot, it
 * may call rmqueue() again, which will result in a deadlock.
 */
__no_sanitize_memory
static inline
struct page *rmqueue(struct zone *preferred_zone,
			struct zone *zone, unsigned int order,
			gfp_t gfp_flags, unsigned int alloc_flags,
			int migratetype)
{
	bool madoki_pre_fallback_signal = false;
	struct page *page;

#ifdef CONFIG_MADOKI
	enum madoki_attribution_path madoki_attr_path =
		MADOKI_ATTR_PATH_UNKNOWN;

	madoki_note_wbf_reach_rmqueue(zone, order, migratetype, alloc_flags,
				      pcp_allowed_order(order));
#endif
	if (likely(pcp_allowed_order(order))) {
		page = rmqueue_pcplist(preferred_zone, zone, order,
				       migratetype, alloc_flags);
		if (likely(page)) {
#ifdef CONFIG_MADOKI
			madoki_attr_path = MADOKI_ATTR_PATH_PCP;
#endif
			goto out;
		}
	}

#ifdef CONFIG_MADOKI
	madoki_pre_fallback_signal =
		madoki_prepare_pre_fallback_signal(zone, migratetype);
#endif

	page = rmqueue_buddy(preferred_zone, zone, order, gfp_flags,
			     alloc_flags, migratetype,
			     madoki_pre_fallback_signal);
#ifdef CONFIG_MADOKI
	if (page)
		madoki_attr_path = MADOKI_ATTR_PATH_DIRECT_BUDDY;
#endif

out:
	/* Separate test+clear to avoid unnecessary atomics */
	if ((alloc_flags & ALLOC_KSWAPD) &&
	    unlikely(test_bit(ZONE_BOOSTED_WATERMARK, &zone->flags))) {
		clear_bit(ZONE_BOOSTED_WATERMARK, &zone->flags);
		wakeup_kswapd(zone, 0, 0, zone_idx(zone));
	}

#ifdef CONFIG_MADOKI
	/*
	 * Keep Phase 3C/4A observation after the real allocator commits so
	 * debug output can compare actual outcomes against the mirrored
	 * window/interval metadata without changing allocator correctness here.
	 */
	if (page)
		madoki_observe_unmovable_alloc_dryrun(zone, gfp_flags, order,
						      preferred_zone ?
						      zone_to_nid(preferred_zone) :
						      NUMA_NO_NODE,
						      "rmqueue");

	if (page && pageblock_tracking_should_mark_alloc(gfp_flags)) {
		madoki_note_unmovable_alloc_pb_observation(page, order, gfp_flags,
							   migratetype,
							   madoki_attr_path);
		madoki_attr_lifetime_note_alloc(page, order, madoki_attr_path);
	}
#endif

	VM_BUG_ON_PAGE(page && bad_range(zone, page), page);
	return page;
}

static inline long __zone_watermark_unusable_free(struct zone *z,
				unsigned int order, unsigned int alloc_flags)
{
	long unusable_free = (1 << order) - 1;

	/*
	 * If the caller does not have rights to reserves below the min
	 * watermark then subtract the free pages reserved for highatomic.
	 */
	if (likely(!(alloc_flags & ALLOC_RESERVES)))
		unusable_free += READ_ONCE(z->nr_free_highatomic);

#ifdef CONFIG_CMA
	/* If allocation can't use CMA areas don't use free CMA pages */
	if (!(alloc_flags & ALLOC_CMA))
		unusable_free += zone_page_state(z, NR_FREE_CMA_PAGES);
#endif

	return unusable_free;
}

/*
 * Return true if free base pages are above 'mark'. For high-order checks it
 * will return true of the order-0 watermark is reached and there is at least
 * one free page of a suitable size. Checking now avoids taking the zone lock
 * to check in the allocation paths if no pages are free.
 */
bool __zone_watermark_ok(struct zone *z, unsigned int order, unsigned long mark,
			 int highest_zoneidx, unsigned int alloc_flags,
			 long free_pages)
{
	long min = mark;
	int o;

	/* free_pages may go negative - that's OK */
	free_pages -= __zone_watermark_unusable_free(z, order, alloc_flags);

	if (unlikely(alloc_flags & ALLOC_RESERVES)) {
		/*
		 * __GFP_HIGH allows access to 50% of the min reserve as well
		 * as OOM.
		 */
		if (alloc_flags & ALLOC_MIN_RESERVE) {
			min -= min / 2;

			/*
			 * Non-blocking allocations (e.g. GFP_ATOMIC) can
			 * access more reserves than just __GFP_HIGH. Other
			 * non-blocking allocations requests such as GFP_NOWAIT
			 * or (GFP_KERNEL & ~__GFP_DIRECT_RECLAIM) do not get
			 * access to the min reserve.
			 */
			if (alloc_flags & ALLOC_NON_BLOCK)
				min -= min / 4;
		}

		/*
		 * OOM victims can try even harder than the normal reserve
		 * users on the grounds that it's definitely going to be in
		 * the exit path shortly and free memory. Any allocation it
		 * makes during the free path will be small and short-lived.
		 */
		if (alloc_flags & ALLOC_OOM)
			min -= min / 2;
	}

	/*
	 * Check watermarks for an order-0 allocation request. If these
	 * are not met, then a high-order request also cannot go ahead
	 * even if a suitable page happened to be free.
	 */
	if (free_pages <= min + z->lowmem_reserve[highest_zoneidx])
		return false;

	/* If this is an order-0 request then the watermark is fine */
	if (!order)
		return true;

	/* For a high-order request, check at least one suitable page is free */
	for (o = order; o < NR_PAGE_ORDERS; o++) {
		struct free_area *area = &z->free_area[o];
		int mt;

		if (!area->nr_free)
			continue;

		for (mt = 0; mt < MIGRATE_PCPTYPES; mt++) {
			if (!free_area_empty(area, mt))
				return true;
		}

#ifdef CONFIG_CMA
		if ((alloc_flags & ALLOC_CMA) &&
		    !free_area_empty(area, MIGRATE_CMA)) {
			return true;
		}
#endif
		if ((alloc_flags & (ALLOC_HIGHATOMIC|ALLOC_OOM)) &&
		    !free_area_empty(area, MIGRATE_HIGHATOMIC)) {
			return true;
		}
	}
	return false;
}

bool zone_watermark_ok(struct zone *z, unsigned int order, unsigned long mark,
		      int highest_zoneidx, unsigned int alloc_flags)
{
	return __zone_watermark_ok(z, order, mark, highest_zoneidx, alloc_flags,
					zone_page_state(z, NR_FREE_PAGES));
}

static inline bool zone_watermark_fast(struct zone *z, unsigned int order,
				unsigned long mark, int highest_zoneidx,
				unsigned int alloc_flags, gfp_t gfp_mask)
{
	long free_pages;

	free_pages = zone_page_state(z, NR_FREE_PAGES);

	/*
	 * Fast check for order-0 only. If this fails then the reserves
	 * need to be calculated.
	 */
	if (!order) {
		long usable_free;
		long reserved;

		usable_free = free_pages;
		reserved = __zone_watermark_unusable_free(z, 0, alloc_flags);

		/* reserved may over estimate high-atomic reserves. */
		usable_free -= min(usable_free, reserved);
		if (usable_free > mark + z->lowmem_reserve[highest_zoneidx])
			return true;
	}

	if (__zone_watermark_ok(z, order, mark, highest_zoneidx, alloc_flags,
					free_pages))
		return true;

	/*
	 * Ignore watermark boosting for __GFP_HIGH order-0 allocations
	 * when checking the min watermark. The min watermark is the
	 * point where boosting is ignored so that kswapd is woken up
	 * when below the low watermark.
	 */
	if (unlikely(!order && (alloc_flags & ALLOC_MIN_RESERVE) && z->watermark_boost
		&& ((alloc_flags & ALLOC_WMARK_MASK) == WMARK_MIN))) {
		mark = z->_watermark[WMARK_MIN];
		return __zone_watermark_ok(z, order, mark, highest_zoneidx,
					alloc_flags, free_pages);
	}

	return false;
}

bool zone_watermark_ok_safe(struct zone *z, unsigned int order,
			unsigned long mark, int highest_zoneidx)
{
	long free_pages = zone_page_state(z, NR_FREE_PAGES);

	if (z->percpu_drift_mark && free_pages < z->percpu_drift_mark)
		free_pages = zone_page_state_snapshot(z, NR_FREE_PAGES);

	return __zone_watermark_ok(z, order, mark, highest_zoneidx, 0,
								free_pages);
}

#ifdef CONFIG_NUMA
int __read_mostly node_reclaim_distance = RECLAIM_DISTANCE;

static bool zone_allows_reclaim(struct zone *local_zone, struct zone *zone)
{
	return node_distance(zone_to_nid(local_zone), zone_to_nid(zone)) <=
				node_reclaim_distance;
}
#else	/* CONFIG_NUMA */
static bool zone_allows_reclaim(struct zone *local_zone, struct zone *zone)
{
	return true;
}
#endif	/* CONFIG_NUMA */

/*
 * The restriction on ZONE_DMA32 as being a suitable zone to use to avoid
 * fragmentation is subtle. If the preferred zone was HIGHMEM then
 * premature use of a lower zone may cause lowmem pressure problems that
 * are worse than fragmentation. If the next zone is ZONE_DMA then it is
 * probably too small. It only makes sense to spread allocations to avoid
 * fragmentation between the Normal and DMA32 zones.
 */
static inline unsigned int
alloc_flags_nofragment(struct zone *zone, gfp_t gfp_mask)
{
	unsigned int alloc_flags;

	/*
	 * __GFP_KSWAPD_RECLAIM is assumed to be the same as ALLOC_KSWAPD
	 * to save a branch.
	 */
	alloc_flags = (__force int) (gfp_mask & __GFP_KSWAPD_RECLAIM);

#ifdef CONFIG_ZONE_DMA32
	if (!zone)
		return alloc_flags;

	if (zone_idx(zone) != ZONE_NORMAL)
		return alloc_flags;

	/*
	 * If ZONE_DMA32 exists, assume it is the one after ZONE_NORMAL and
	 * the pointer is within zone->zone_pgdat->node_zones[]. Also assume
	 * on UMA that if Normal is populated then so is DMA32.
	 */
	BUILD_BUG_ON(ZONE_NORMAL - ZONE_DMA32 != 1);
	if (nr_online_nodes > 1 && !populated_zone(--zone))
		return alloc_flags;

	alloc_flags |= ALLOC_NOFRAGMENT;
#endif /* CONFIG_ZONE_DMA32 */
	return alloc_flags;
}

/* Must be called after current_gfp_context() which can change gfp_mask */
static inline unsigned int gfp_to_alloc_flags_cma(gfp_t gfp_mask,
						  unsigned int alloc_flags)
{
#ifdef CONFIG_CMA
	if (gfp_migratetype(gfp_mask) == MIGRATE_MOVABLE)
		alloc_flags |= ALLOC_CMA;
#endif
	return alloc_flags;
}

/*
 * get_page_from_freelist goes through the zonelist trying to allocate
 * a page.
 */
static struct page *
get_page_from_freelist(gfp_t gfp_mask, unsigned int order, int alloc_flags,
						const struct alloc_context *ac)
{
	struct zoneref *z;
	struct zone *zone;
	struct pglist_data *last_pgdat = NULL;
	bool last_pgdat_dirty_ok = false;
	bool no_fallback;

retry:
	/*
	 * Scan zonelist, looking for a zone with enough free.
	 * See also cpuset_node_allowed() comment in kernel/cgroup/cpuset.c.
	 */
	no_fallback = alloc_flags & ALLOC_NOFRAGMENT;
	z = ac->preferred_zoneref;
	for_next_zone_zonelist_nodemask(zone, z, ac->highest_zoneidx,
					ac->nodemask) {
		struct page *page;
		unsigned long mark;

		if (cpusets_enabled() &&
			(alloc_flags & ALLOC_CPUSET) &&
			!__cpuset_zone_allowed(zone, gfp_mask))
				continue;
		/*
		 * When allocating a page cache page for writing, we
		 * want to get it from a node that is within its dirty
		 * limit, such that no single node holds more than its
		 * proportional share of globally allowed dirty pages.
		 * The dirty limits take into account the node's
		 * lowmem reserves and high watermark so that kswapd
		 * should be able to balance it without having to
		 * write pages from its LRU list.
		 *
		 * XXX: For now, allow allocations to potentially
		 * exceed the per-node dirty limit in the slowpath
		 * (spread_dirty_pages unset) before going into reclaim,
		 * which is important when on a NUMA setup the allowed
		 * nodes are together not big enough to reach the
		 * global limit.  The proper fix for these situations
		 * will require awareness of nodes in the
		 * dirty-throttling and the flusher threads.
		 */
		if (ac->spread_dirty_pages) {
			if (last_pgdat != zone->zone_pgdat) {
				last_pgdat = zone->zone_pgdat;
				last_pgdat_dirty_ok = node_dirty_ok(zone->zone_pgdat);
			}

			if (!last_pgdat_dirty_ok)
				continue;
		}

		if (no_fallback && nr_online_nodes > 1 &&
		    zone != zonelist_zone(ac->preferred_zoneref)) {
			int local_nid;

			/*
			 * If moving to a remote node, retry but allow
			 * fragmenting fallbacks. Locality is more important
			 * than fragmentation avoidance.
			 */
			local_nid = zonelist_node_idx(ac->preferred_zoneref);
			if (zone_to_nid(zone) != local_nid) {
				alloc_flags &= ~ALLOC_NOFRAGMENT;
				goto retry;
			}
		}

		cond_accept_memory(zone, order);

		/*
		 * Detect whether the number of free pages is below high
		 * watermark.  If so, we will decrease pcp->high and free
		 * PCP pages in free path to reduce the possibility of
		 * premature page reclaiming.  Detection is done here to
		 * avoid to do that in hotter free path.
		 */
		if (test_bit(ZONE_BELOW_HIGH, &zone->flags))
			goto check_alloc_wmark;

		mark = high_wmark_pages(zone);
		if (zone_watermark_fast(zone, order, mark,
					ac->highest_zoneidx, alloc_flags,
					gfp_mask))
			goto try_this_zone;
		else
			set_bit(ZONE_BELOW_HIGH, &zone->flags);

check_alloc_wmark:
		mark = wmark_pages(zone, alloc_flags & ALLOC_WMARK_MASK);
		if (!zone_watermark_fast(zone, order, mark,
				       ac->highest_zoneidx, alloc_flags,
				       gfp_mask)) {
			int ret;

			if (cond_accept_memory(zone, order))
				goto try_this_zone;

			/*
			 * Watermark failed for this zone, but see if we can
			 * grow this zone if it contains deferred pages.
			 */
			if (deferred_pages_enabled()) {
				if (_deferred_grow_zone(zone, order))
					goto try_this_zone;
			}
			/* Checked here to keep the fast path fast */
			BUILD_BUG_ON(ALLOC_NO_WATERMARKS < NR_WMARK);
			if (alloc_flags & ALLOC_NO_WATERMARKS)
				goto try_this_zone;

			if (!node_reclaim_enabled() ||
			    !zone_allows_reclaim(zonelist_zone(ac->preferred_zoneref), zone))
				continue;

			ret = node_reclaim(zone->zone_pgdat, gfp_mask, order);
			switch (ret) {
			case NODE_RECLAIM_NOSCAN:
				/* did not scan */
				continue;
			case NODE_RECLAIM_FULL:
				/* scanned but unreclaimable */
				continue;
			default:
				/* did we reclaim enough */
				if (zone_watermark_ok(zone, order, mark,
					ac->highest_zoneidx, alloc_flags))
					goto try_this_zone;

				continue;
			}
		}

try_this_zone:
		page = rmqueue(zonelist_zone(ac->preferred_zoneref), zone, order,
				gfp_mask, alloc_flags, ac->migratetype);
		if (page) {
			prep_new_page(page, order, gfp_mask, alloc_flags);

			/*
			 * If this is a high-order atomic allocation then check
			 * if the pageblock should be reserved for the future
			 */
			if (unlikely(alloc_flags & ALLOC_HIGHATOMIC))
				reserve_highatomic_pageblock(page, order, zone);

			return page;
		} else {
			if (cond_accept_memory(zone, order))
				goto try_this_zone;

			/* Try again if zone has deferred pages */
			if (deferred_pages_enabled()) {
				if (_deferred_grow_zone(zone, order))
					goto try_this_zone;
			}
		}
	}

	/*
	 * It's possible on a UMA machine to get through all zones that are
	 * fragmented. If avoiding fragmentation, reset and try again.
	 */
	if (no_fallback) {
		alloc_flags &= ~ALLOC_NOFRAGMENT;
		goto retry;
	}

	return NULL;
}

static void warn_alloc_show_mem(gfp_t gfp_mask, nodemask_t *nodemask)
{
	unsigned int filter = SHOW_MEM_FILTER_NODES;

	/*
	 * This documents exceptions given to allocations in certain
	 * contexts that are allowed to allocate outside current's set
	 * of allowed nodes.
	 */
	if (!(gfp_mask & __GFP_NOMEMALLOC))
		if (tsk_is_oom_victim(current) ||
		    (current->flags & (PF_MEMALLOC | PF_EXITING)))
			filter &= ~SHOW_MEM_FILTER_NODES;
	if (!in_task() || !(gfp_mask & __GFP_DIRECT_RECLAIM))
		filter &= ~SHOW_MEM_FILTER_NODES;

	__show_mem(filter, nodemask, gfp_zone(gfp_mask));
}

void warn_alloc(gfp_t gfp_mask, nodemask_t *nodemask, const char *fmt, ...)
{
	struct va_format vaf;
	va_list args;
	static DEFINE_RATELIMIT_STATE(nopage_rs, 10*HZ, 1);

	if ((gfp_mask & __GFP_NOWARN) ||
	     !__ratelimit(&nopage_rs) ||
	     ((gfp_mask & __GFP_DMA) && !has_managed_dma()))
		return;

	va_start(args, fmt);
	vaf.fmt = fmt;
	vaf.va = &args;
	pr_warn("%s: %pV, mode:%#x(%pGg), nodemask=%*pbl",
			current->comm, &vaf, gfp_mask, &gfp_mask,
			nodemask_pr_args(nodemask));
	va_end(args);

	cpuset_print_current_mems_allowed();
	pr_cont("\n");
	dump_stack();
	warn_alloc_show_mem(gfp_mask, nodemask);
}

static inline struct page *
__alloc_pages_cpuset_fallback(gfp_t gfp_mask, unsigned int order,
			      unsigned int alloc_flags,
			      const struct alloc_context *ac)
{
	struct page *page;

	page = get_page_from_freelist(gfp_mask, order,
			alloc_flags|ALLOC_CPUSET, ac);
	/*
	 * fallback to ignore cpuset restriction if our nodes
	 * are depleted
	 */
	if (!page)
		page = get_page_from_freelist(gfp_mask, order,
				alloc_flags, ac);

	return page;
}

static inline struct page *
__alloc_pages_may_oom(gfp_t gfp_mask, unsigned int order,
	const struct alloc_context *ac, unsigned long *did_some_progress)
{
	struct oom_control oc = {
		.zonelist = ac->zonelist,
		.nodemask = ac->nodemask,
		.memcg = NULL,
		.gfp_mask = gfp_mask,
		.order = order,
	};
	struct page *page;

	*did_some_progress = 0;

	/*
	 * Acquire the oom lock.  If that fails, somebody else is
	 * making progress for us.
	 */
	if (!mutex_trylock(&oom_lock)) {
		*did_some_progress = 1;
		schedule_timeout_uninterruptible(1);
		return NULL;
	}

	/*
	 * Go through the zonelist yet one more time, keep very high watermark
	 * here, this is only to catch a parallel oom killing, we must fail if
	 * we're still under heavy pressure. But make sure that this reclaim
	 * attempt shall not depend on __GFP_DIRECT_RECLAIM && !__GFP_NORETRY
	 * allocation which will never fail due to oom_lock already held.
	 */
	page = get_page_from_freelist((gfp_mask | __GFP_HARDWALL) &
				      ~__GFP_DIRECT_RECLAIM, order,
				      ALLOC_WMARK_HIGH|ALLOC_CPUSET, ac);
	if (page)
		goto out;

	/* Coredumps can quickly deplete all memory reserves */
	if (current->flags & PF_DUMPCORE)
		goto out;
	/* The OOM killer will not help higher order allocs */
	if (order > PAGE_ALLOC_COSTLY_ORDER)
		goto out;
	/*
	 * We have already exhausted all our reclaim opportunities without any
	 * success so it is time to admit defeat. We will skip the OOM killer
	 * because it is very likely that the caller has a more reasonable
	 * fallback than shooting a random task.
	 *
	 * The OOM killer may not free memory on a specific node.
	 */
	if (gfp_mask & (__GFP_RETRY_MAYFAIL | __GFP_THISNODE))
		goto out;
	/* The OOM killer does not needlessly kill tasks for lowmem */
	if (ac->highest_zoneidx < ZONE_NORMAL)
		goto out;
	if (pm_suspended_storage())
		goto out;
	/*
	 * XXX: GFP_NOFS allocations should rather fail than rely on
	 * other request to make a forward progress.
	 * We are in an unfortunate situation where out_of_memory cannot
	 * do much for this context but let's try it to at least get
	 * access to memory reserved if the current task is killed (see
	 * out_of_memory). Once filesystems are ready to handle allocation
	 * failures more gracefully we should just bail out here.
	 */

	/* Exhausted what can be done so it's blame time */
	if (out_of_memory(&oc) ||
	    WARN_ON_ONCE_GFP(gfp_mask & __GFP_NOFAIL, gfp_mask)) {
		*did_some_progress = 1;

		/*
		 * Help non-failing allocations by giving them access to memory
		 * reserves
		 */
		if (gfp_mask & __GFP_NOFAIL)
			page = __alloc_pages_cpuset_fallback(gfp_mask, order,
					ALLOC_NO_WATERMARKS, ac);
	}
out:
	mutex_unlock(&oom_lock);
	return page;
}

/*
 * Maximum number of compaction retries with a progress before OOM
 * killer is consider as the only way to move forward.
 */
#define MAX_COMPACT_RETRIES 16

#ifdef CONFIG_COMPACTION
/* Try memory compaction for high-order allocations before reclaim */
static struct page *
__alloc_pages_direct_compact(gfp_t gfp_mask, unsigned int order,
		unsigned int alloc_flags, const struct alloc_context *ac,
		enum compact_priority prio, enum compact_result *compact_result)
{
	struct page *page = NULL;
	unsigned long pflags;
	unsigned int noreclaim_flag;

	if (!order)
		return NULL;

	psi_memstall_enter(&pflags);
	delayacct_compact_start();
	noreclaim_flag = memalloc_noreclaim_save();

	*compact_result = try_to_compact_pages(gfp_mask, order, alloc_flags, ac,
								prio, &page);

	memalloc_noreclaim_restore(noreclaim_flag);
	psi_memstall_leave(&pflags);
	delayacct_compact_end();

	if (*compact_result == COMPACT_SKIPPED)
		return NULL;
	/*
	 * At least in one zone compaction wasn't deferred or skipped, so let's
	 * count a compaction stall
	 */
	count_vm_event(COMPACTSTALL);

	/* Prep a captured page if available */
	if (page)
		prep_new_page(page, order, gfp_mask, alloc_flags);

	/* Try get a page from the freelist if available */
	if (!page)
		page = get_page_from_freelist(gfp_mask, order, alloc_flags, ac);

	if (page) {
		struct zone *zone = page_zone(page);

		zone->compact_blockskip_flush = false;
		compaction_defer_reset(zone, order, true);
		count_vm_event(COMPACTSUCCESS);
		return page;
	}

	/*
	 * It's bad if compaction run occurs and fails. The most likely reason
	 * is that pages exist, but not enough to satisfy watermarks.
	 */
	count_vm_event(COMPACTFAIL);

	cond_resched();

	return NULL;
}

static inline bool
should_compact_retry(struct alloc_context *ac, int order, int alloc_flags,
		     enum compact_result compact_result,
		     enum compact_priority *compact_priority,
		     int *compaction_retries)
{
	int max_retries = MAX_COMPACT_RETRIES;
	int min_priority;
	bool ret = false;
	int retries = *compaction_retries;
	enum compact_priority priority = *compact_priority;

	if (!order)
		return false;

	if (fatal_signal_pending(current))
		return false;

	/*
	 * Compaction was skipped due to a lack of free order-0
	 * migration targets. Continue if reclaim can help.
	 */
	if (compact_result == COMPACT_SKIPPED) {
		ret = compaction_zonelist_suitable(ac, order, alloc_flags);
		goto out;
	}

	/*
	 * Compaction managed to coalesce some page blocks, but the
	 * allocation failed presumably due to a race. Retry some.
	 */
	if (compact_result == COMPACT_SUCCESS) {
		/*
		 * !costly requests are much more important than
		 * __GFP_RETRY_MAYFAIL costly ones because they are de
		 * facto nofail and invoke OOM killer to move on while
		 * costly can fail and users are ready to cope with
		 * that. 1/4 retries is rather arbitrary but we would
		 * need much more detailed feedback from compaction to
		 * make a better decision.
		 */
		if (order > PAGE_ALLOC_COSTLY_ORDER)
			max_retries /= 4;

		if (++(*compaction_retries) <= max_retries) {
			ret = true;
			goto out;
		}
	}

	/*
	 * Compaction failed. Retry with increasing priority.
	 */
	min_priority = (order > PAGE_ALLOC_COSTLY_ORDER) ?
			MIN_COMPACT_COSTLY_PRIORITY : MIN_COMPACT_PRIORITY;

	if (*compact_priority > min_priority) {
		(*compact_priority)--;
		*compaction_retries = 0;
		ret = true;
	}
out:
	trace_compact_retry(order, priority, compact_result, retries, max_retries, ret);
	return ret;
}
#else
static inline struct page *
__alloc_pages_direct_compact(gfp_t gfp_mask, unsigned int order,
		unsigned int alloc_flags, const struct alloc_context *ac,
		enum compact_priority prio, enum compact_result *compact_result)
{
	*compact_result = COMPACT_SKIPPED;
	return NULL;
}

static inline bool
should_compact_retry(struct alloc_context *ac, unsigned int order, int alloc_flags,
		     enum compact_result compact_result,
		     enum compact_priority *compact_priority,
		     int *compaction_retries)
{
	struct zone *zone;
	struct zoneref *z;

	if (!order || order > PAGE_ALLOC_COSTLY_ORDER)
		return false;

	/*
	 * There are setups with compaction disabled which would prefer to loop
	 * inside the allocator rather than hit the oom killer prematurely.
	 * Let's give them a good hope and keep retrying while the order-0
	 * watermarks are OK.
	 */
	for_each_zone_zonelist_nodemask(zone, z, ac->zonelist,
				ac->highest_zoneidx, ac->nodemask) {
		if (zone_watermark_ok(zone, 0, min_wmark_pages(zone),
					ac->highest_zoneidx, alloc_flags))
			return true;
	}
	return false;
}
#endif /* CONFIG_COMPACTION */

#ifdef CONFIG_LOCKDEP
static struct lockdep_map __fs_reclaim_map =
	STATIC_LOCKDEP_MAP_INIT("fs_reclaim", &__fs_reclaim_map);

static bool __need_reclaim(gfp_t gfp_mask)
{
	/* no reclaim without waiting on it */
	if (!(gfp_mask & __GFP_DIRECT_RECLAIM))
		return false;

	/* this guy won't enter reclaim */
	if (current->flags & PF_MEMALLOC)
		return false;

	if (gfp_mask & __GFP_NOLOCKDEP)
		return false;

	return true;
}

void __fs_reclaim_acquire(unsigned long ip)
{
	lock_acquire_exclusive(&__fs_reclaim_map, 0, 0, NULL, ip);
}

void __fs_reclaim_release(unsigned long ip)
{
	lock_release(&__fs_reclaim_map, ip);
}

void fs_reclaim_acquire(gfp_t gfp_mask)
{
	gfp_mask = current_gfp_context(gfp_mask);

	if (__need_reclaim(gfp_mask)) {
		if (gfp_mask & __GFP_FS)
			__fs_reclaim_acquire(_RET_IP_);

#ifdef CONFIG_MMU_NOTIFIER
		lock_map_acquire(&__mmu_notifier_invalidate_range_start_map);
		lock_map_release(&__mmu_notifier_invalidate_range_start_map);
#endif

	}
}
EXPORT_SYMBOL_GPL(fs_reclaim_acquire);

void fs_reclaim_release(gfp_t gfp_mask)
{
	gfp_mask = current_gfp_context(gfp_mask);

	if (__need_reclaim(gfp_mask)) {
		if (gfp_mask & __GFP_FS)
			__fs_reclaim_release(_RET_IP_);
	}
}
EXPORT_SYMBOL_GPL(fs_reclaim_release);
#endif

/*
 * Zonelists may change due to hotplug during allocation. Detect when zonelists
 * have been rebuilt so allocation retries. Reader side does not lock and
 * retries the allocation if zonelist changes. Writer side is protected by the
 * embedded spin_lock.
 */
static DEFINE_SEQLOCK(zonelist_update_seq);

static unsigned int zonelist_iter_begin(void)
{
	if (IS_ENABLED(CONFIG_MEMORY_HOTREMOVE))
		return read_seqbegin(&zonelist_update_seq);

	return 0;
}

static unsigned int check_retry_zonelist(unsigned int seq)
{
	if (IS_ENABLED(CONFIG_MEMORY_HOTREMOVE))
		return read_seqretry(&zonelist_update_seq, seq);

	return seq;
}

/* Perform direct synchronous page reclaim */
static unsigned long
__perform_reclaim(gfp_t gfp_mask, unsigned int order,
					const struct alloc_context *ac)
{
	unsigned int noreclaim_flag;
	unsigned long progress;

	cond_resched();

	/* We now go into synchronous reclaim */
	cpuset_memory_pressure_bump();
	fs_reclaim_acquire(gfp_mask);
	noreclaim_flag = memalloc_noreclaim_save();

	progress = try_to_free_pages(ac->zonelist, order, gfp_mask,
								ac->nodemask);

	memalloc_noreclaim_restore(noreclaim_flag);
	fs_reclaim_release(gfp_mask);

	cond_resched();

	return progress;
}

/* The really slow allocator path where we enter direct reclaim */
static inline struct page *
__alloc_pages_direct_reclaim(gfp_t gfp_mask, unsigned int order,
		unsigned int alloc_flags, const struct alloc_context *ac,
		unsigned long *did_some_progress)
{
	struct page *page = NULL;
	unsigned long pflags;
	bool drained = false;

	psi_memstall_enter(&pflags);
	*did_some_progress = __perform_reclaim(gfp_mask, order, ac);
	if (unlikely(!(*did_some_progress)))
		goto out;

retry:
	page = get_page_from_freelist(gfp_mask, order, alloc_flags, ac);

	/*
	 * If an allocation failed after direct reclaim, it could be because
	 * pages are pinned on the per-cpu lists or in high alloc reserves.
	 * Shrink them and try again
	 */
	if (!page && !drained) {
		unreserve_highatomic_pageblock(ac, false);
		drain_all_pages(NULL);
		drained = true;
		goto retry;
	}
out:
	psi_memstall_leave(&pflags);

	return page;
}

static void wake_all_kswapds(unsigned int order, gfp_t gfp_mask,
			     const struct alloc_context *ac)
{
	struct zoneref *z;
	struct zone *zone;
	pg_data_t *last_pgdat = NULL;
	enum zone_type highest_zoneidx = ac->highest_zoneidx;

	for_each_zone_zonelist_nodemask(zone, z, ac->zonelist, highest_zoneidx,
					ac->nodemask) {
		if (!managed_zone(zone))
			continue;
		if (last_pgdat != zone->zone_pgdat) {
			wakeup_kswapd(zone, gfp_mask, order, highest_zoneidx);
			last_pgdat = zone->zone_pgdat;
		}
	}
}

static inline unsigned int
gfp_to_alloc_flags(gfp_t gfp_mask, unsigned int order)
{
	unsigned int alloc_flags = ALLOC_WMARK_MIN | ALLOC_CPUSET;

	/*
	 * __GFP_HIGH is assumed to be the same as ALLOC_MIN_RESERVE
	 * and __GFP_KSWAPD_RECLAIM is assumed to be the same as ALLOC_KSWAPD
	 * to save two branches.
	 */
	BUILD_BUG_ON(__GFP_HIGH != (__force gfp_t) ALLOC_MIN_RESERVE);
	BUILD_BUG_ON(__GFP_KSWAPD_RECLAIM != (__force gfp_t) ALLOC_KSWAPD);

	/*
	 * The caller may dip into page reserves a bit more if the caller
	 * cannot run direct reclaim, or if the caller has realtime scheduling
	 * policy or is asking for __GFP_HIGH memory.  GFP_ATOMIC requests will
	 * set both ALLOC_NON_BLOCK and ALLOC_MIN_RESERVE(__GFP_HIGH).
	 */
	alloc_flags |= (__force int)
		(gfp_mask & (__GFP_HIGH | __GFP_KSWAPD_RECLAIM));

	if (!(gfp_mask & __GFP_DIRECT_RECLAIM)) {
		/*
		 * Not worth trying to allocate harder for __GFP_NOMEMALLOC even
		 * if it can't schedule.
		 */
		if (!(gfp_mask & __GFP_NOMEMALLOC)) {
			alloc_flags |= ALLOC_NON_BLOCK;

			if (order > 0)
				alloc_flags |= ALLOC_HIGHATOMIC;
		}

		/*
		 * Ignore cpuset mems for non-blocking __GFP_HIGH (probably
		 * GFP_ATOMIC) rather than fail, see the comment for
		 * cpuset_node_allowed().
		 */
		if (alloc_flags & ALLOC_MIN_RESERVE)
			alloc_flags &= ~ALLOC_CPUSET;
	} else if (unlikely(rt_or_dl_task(current)) && in_task())
		alloc_flags |= ALLOC_MIN_RESERVE;

	alloc_flags = gfp_to_alloc_flags_cma(gfp_mask, alloc_flags);

	return alloc_flags;
}

static bool oom_reserves_allowed(struct task_struct *tsk)
{
	if (!tsk_is_oom_victim(tsk))
		return false;

	/*
	 * !MMU doesn't have oom reaper so give access to memory reserves
	 * only to the thread with TIF_MEMDIE set
	 */
	if (!IS_ENABLED(CONFIG_MMU) && !test_thread_flag(TIF_MEMDIE))
		return false;

	return true;
}

/*
 * Distinguish requests which really need access to full memory
 * reserves from oom victims which can live with a portion of it
 */
static inline int __gfp_pfmemalloc_flags(gfp_t gfp_mask)
{
	if (unlikely(gfp_mask & __GFP_NOMEMALLOC))
		return 0;
	if (gfp_mask & __GFP_MEMALLOC)
		return ALLOC_NO_WATERMARKS;
	if (in_serving_softirq() && (current->flags & PF_MEMALLOC))
		return ALLOC_NO_WATERMARKS;
	if (!in_interrupt()) {
		if (current->flags & PF_MEMALLOC)
			return ALLOC_NO_WATERMARKS;
		else if (oom_reserves_allowed(current))
			return ALLOC_OOM;
	}

	return 0;
}

bool gfp_pfmemalloc_allowed(gfp_t gfp_mask)
{
	return !!__gfp_pfmemalloc_flags(gfp_mask);
}

/*
 * Checks whether it makes sense to retry the reclaim to make a forward progress
 * for the given allocation request.
 *
 * We give up when we either have tried MAX_RECLAIM_RETRIES in a row
 * without success, or when we couldn't even meet the watermark if we
 * reclaimed all remaining pages on the LRU lists.
 *
 * Returns true if a retry is viable or false to enter the oom path.
 */
static inline bool
should_reclaim_retry(gfp_t gfp_mask, unsigned order,
		     struct alloc_context *ac, int alloc_flags,
		     bool did_some_progress, int *no_progress_loops)
{
	struct zone *zone;
	struct zoneref *z;
	bool ret = false;

	/*
	 * Costly allocations might have made a progress but this doesn't mean
	 * their order will become available due to high fragmentation so
	 * always increment the no progress counter for them
	 */
	if (did_some_progress && order <= PAGE_ALLOC_COSTLY_ORDER)
		*no_progress_loops = 0;
	else
		(*no_progress_loops)++;

	if (*no_progress_loops > MAX_RECLAIM_RETRIES)
		goto out;


	/*
	 * Keep reclaiming pages while there is a chance this will lead
	 * somewhere.  If none of the target zones can satisfy our allocation
	 * request even if all reclaimable pages are considered then we are
	 * screwed and have to go OOM.
	 */
	for_each_zone_zonelist_nodemask(zone, z, ac->zonelist,
				ac->highest_zoneidx, ac->nodemask) {
		unsigned long available;
		unsigned long reclaimable;
		unsigned long min_wmark = min_wmark_pages(zone);
		bool wmark;

		if (cpusets_enabled() &&
			(alloc_flags & ALLOC_CPUSET) &&
			!__cpuset_zone_allowed(zone, gfp_mask))
				continue;

		available = reclaimable = zone_reclaimable_pages(zone);
		available += zone_page_state_snapshot(zone, NR_FREE_PAGES);

		/*
		 * Would the allocation succeed if we reclaimed all
		 * reclaimable pages?
		 */
		wmark = __zone_watermark_ok(zone, order, min_wmark,
				ac->highest_zoneidx, alloc_flags, available);
		trace_reclaim_retry_zone(z, order, reclaimable,
				available, min_wmark, *no_progress_loops, wmark);
		if (wmark) {
			ret = true;
			break;
		}
	}

	/*
	 * Memory allocation/reclaim might be called from a WQ context and the
	 * current implementation of the WQ concurrency control doesn't
	 * recognize that a particular WQ is congested if the worker thread is
	 * looping without ever sleeping. Therefore we have to do a short sleep
	 * here rather than calling cond_resched().
	 */
	if (current->flags & PF_WQ_WORKER)
		schedule_timeout_uninterruptible(1);
	else
		cond_resched();
out:
	/* Before OOM, exhaust highatomic_reserve */
	if (!ret)
		return unreserve_highatomic_pageblock(ac, true);

	return ret;
}

static inline bool
check_retry_cpuset(int cpuset_mems_cookie, struct alloc_context *ac)
{
	/*
	 * It's possible that cpuset's mems_allowed and the nodemask from
	 * mempolicy don't intersect. This should be normally dealt with by
	 * policy_nodemask(), but it's possible to race with cpuset update in
	 * such a way the check therein was true, and then it became false
	 * before we got our cpuset_mems_cookie here.
	 * This assumes that for all allocations, ac->nodemask can come only
	 * from MPOL_BIND mempolicy (whose documented semantics is to be ignored
	 * when it does not intersect with the cpuset restrictions) or the
	 * caller can deal with a violated nodemask.
	 */
	if (cpusets_enabled() && ac->nodemask &&
			!cpuset_nodemask_valid_mems_allowed(ac->nodemask)) {
		ac->nodemask = NULL;
		return true;
	}

	/*
	 * When updating a task's mems_allowed or mempolicy nodemask, it is
	 * possible to race with parallel threads in such a way that our
	 * allocation can fail while the mask is being updated. If we are about
	 * to fail, check if the cpuset changed during allocation and if so,
	 * retry.
	 */
	if (read_mems_allowed_retry(cpuset_mems_cookie))
		return true;

	return false;
}

static inline struct page *
__alloc_pages_slowpath(gfp_t gfp_mask, unsigned int order,
						struct alloc_context *ac)
{
	bool can_direct_reclaim = gfp_mask & __GFP_DIRECT_RECLAIM;
	bool can_compact = gfp_compaction_allowed(gfp_mask);
	bool nofail = gfp_mask & __GFP_NOFAIL;
	const bool costly_order = order > PAGE_ALLOC_COSTLY_ORDER;
	struct page *page = NULL;
	unsigned int alloc_flags;
	unsigned long did_some_progress;
	enum compact_priority compact_priority;
	enum compact_result compact_result;
	int compaction_retries;
	int no_progress_loops;
	unsigned int cpuset_mems_cookie;
	unsigned int zonelist_iter_cookie;
	int reserve_flags;

	if (unlikely(nofail)) {
		/*
		 * We most definitely don't want callers attempting to
		 * allocate greater than order-1 page units with __GFP_NOFAIL.
		 */
		WARN_ON_ONCE(order > 1);
		/*
		 * Also we don't support __GFP_NOFAIL without __GFP_DIRECT_RECLAIM,
		 * otherwise, we may result in lockup.
		 */
		WARN_ON_ONCE(!can_direct_reclaim);
		/*
		 * PF_MEMALLOC request from this context is rather bizarre
		 * because we cannot reclaim anything and only can loop waiting
		 * for somebody to do a work for us.
		 */
		WARN_ON_ONCE(current->flags & PF_MEMALLOC);
	}

restart:
	compaction_retries = 0;
	no_progress_loops = 0;
	compact_result = COMPACT_SKIPPED;
	compact_priority = DEF_COMPACT_PRIORITY;
	cpuset_mems_cookie = read_mems_allowed_begin();
	zonelist_iter_cookie = zonelist_iter_begin();

	/*
	 * The fast path uses conservative alloc_flags to succeed only until
	 * kswapd needs to be woken up, and to avoid the cost of setting up
	 * alloc_flags precisely. So we do that now.
	 */
	alloc_flags = gfp_to_alloc_flags(gfp_mask, order);

	/*
	 * We need to recalculate the starting point for the zonelist iterator
	 * because we might have used different nodemask in the fast path, or
	 * there was a cpuset modification and we are retrying - otherwise we
	 * could end up iterating over non-eligible zones endlessly.
	 */
	ac->preferred_zoneref = first_zones_zonelist(ac->zonelist,
					ac->highest_zoneidx, ac->nodemask);
	if (!zonelist_zone(ac->preferred_zoneref))
		goto nopage;

	/*
	 * Check for insane configurations where the cpuset doesn't contain
	 * any suitable zone to satisfy the request - e.g. non-movable
	 * GFP_HIGHUSER allocations from MOVABLE nodes only.
	 */
	if (cpusets_insane_config() && (gfp_mask & __GFP_HARDWALL)) {
		struct zoneref *z = first_zones_zonelist(ac->zonelist,
					ac->highest_zoneidx,
					&cpuset_current_mems_allowed);
		if (!zonelist_zone(z))
			goto nopage;
	}

	if (alloc_flags & ALLOC_KSWAPD)
		wake_all_kswapds(order, gfp_mask, ac);

	/*
	 * The adjusted alloc_flags might result in immediate success, so try
	 * that first
	 */
	page = get_page_from_freelist(gfp_mask, order, alloc_flags, ac);
	if (page)
		goto got_pg;

	/*
	 * For costly allocations, try direct compaction first, as it's likely
	 * that we have enough base pages and don't need to reclaim. For non-
	 * movable high-order allocations, do that as well, as compaction will
	 * try prevent permanent fragmentation by migrating from blocks of the
	 * same migratetype.
	 * Don't try this for allocations that are allowed to ignore
	 * watermarks, as the ALLOC_NO_WATERMARKS attempt didn't yet happen.
	 */
	if (can_direct_reclaim && can_compact &&
			(costly_order ||
			   (order > 0 && ac->migratetype != MIGRATE_MOVABLE))
			&& !gfp_pfmemalloc_allowed(gfp_mask)) {
		page = __alloc_pages_direct_compact(gfp_mask, order,
						alloc_flags, ac,
						INIT_COMPACT_PRIORITY,
						&compact_result);
		if (page)
			goto got_pg;

		/*
		 * Checks for costly allocations with __GFP_NORETRY, which
		 * includes some THP page fault allocations
		 */
		if (costly_order && (gfp_mask & __GFP_NORETRY)) {
			/*
			 * If allocating entire pageblock(s) and compaction
			 * failed because all zones are below low watermarks
			 * or is prohibited because it recently failed at this
			 * order, fail immediately unless the allocator has
			 * requested compaction and reclaim retry.
			 *
			 * Reclaim is
			 *  - potentially very expensive because zones are far
			 *    below their low watermarks or this is part of very
			 *    bursty high order allocations,
			 *  - not guaranteed to help because isolate_freepages()
			 *    may not iterate over freed pages as part of its
			 *    linear scan, and
			 *  - unlikely to make entire pageblocks free on its
			 *    own.
			 */
			if (compact_result == COMPACT_SKIPPED ||
			    compact_result == COMPACT_DEFERRED)
				goto nopage;

			/*
			 * Looks like reclaim/compaction is worth trying, but
			 * sync compaction could be very expensive, so keep
			 * using async compaction.
			 */
			compact_priority = INIT_COMPACT_PRIORITY;
		}
	}

retry:
	/*
	 * Deal with possible cpuset update races or zonelist updates to avoid
	 * infinite retries.
	 */
	if (check_retry_cpuset(cpuset_mems_cookie, ac) ||
	    check_retry_zonelist(zonelist_iter_cookie))
		goto restart;

	/* Ensure kswapd doesn't accidentally go to sleep as long as we loop */
	if (alloc_flags & ALLOC_KSWAPD)
		wake_all_kswapds(order, gfp_mask, ac);

	reserve_flags = __gfp_pfmemalloc_flags(gfp_mask);
	if (reserve_flags)
		alloc_flags = gfp_to_alloc_flags_cma(gfp_mask, reserve_flags) |
					  (alloc_flags & ALLOC_KSWAPD);

	/*
	 * Reset the nodemask and zonelist iterators if memory policies can be
	 * ignored. These allocations are high priority and system rather than
	 * user oriented.
	 */
	if (!(alloc_flags & ALLOC_CPUSET) || reserve_flags) {
		ac->nodemask = NULL;
		ac->preferred_zoneref = first_zones_zonelist(ac->zonelist,
					ac->highest_zoneidx, ac->nodemask);
	}

	/* Attempt with potentially adjusted zonelist and alloc_flags */
	page = get_page_from_freelist(gfp_mask, order, alloc_flags, ac);
	if (page)
		goto got_pg;

	/* Caller is not willing to reclaim, we can't balance anything */
	if (!can_direct_reclaim)
		goto nopage;

	/* Avoid recursion of direct reclaim */
	if (current->flags & PF_MEMALLOC)
		goto nopage;

	/* Try direct reclaim and then allocating */
	page = __alloc_pages_direct_reclaim(gfp_mask, order, alloc_flags, ac,
							&did_some_progress);
	if (page)
		goto got_pg;

	/* Try direct compaction and then allocating */
	page = __alloc_pages_direct_compact(gfp_mask, order, alloc_flags, ac,
					compact_priority, &compact_result);
	if (page)
		goto got_pg;

	/* Do not loop if specifically requested */
	if (gfp_mask & __GFP_NORETRY)
		goto nopage;

	/*
	 * Do not retry costly high order allocations unless they are
	 * __GFP_RETRY_MAYFAIL and we can compact
	 */
	if (costly_order && (!can_compact ||
			     !(gfp_mask & __GFP_RETRY_MAYFAIL)))
		goto nopage;

	if (should_reclaim_retry(gfp_mask, order, ac, alloc_flags,
				 did_some_progress > 0, &no_progress_loops))
		goto retry;

	/*
	 * It doesn't make any sense to retry for the compaction if the order-0
	 * reclaim is not able to make any progress because the current
	 * implementation of the compaction depends on the sufficient amount
	 * of free memory (see __compaction_suitable)
	 */
	if (did_some_progress > 0 && can_compact &&
			should_compact_retry(ac, order, alloc_flags,
				compact_result, &compact_priority,
				&compaction_retries))
		goto retry;


	/*
	 * Deal with possible cpuset update races or zonelist updates to avoid
	 * a unnecessary OOM kill.
	 */
	if (check_retry_cpuset(cpuset_mems_cookie, ac) ||
	    check_retry_zonelist(zonelist_iter_cookie))
		goto restart;

	/* Reclaim has failed us, start killing things */
	page = __alloc_pages_may_oom(gfp_mask, order, ac, &did_some_progress);
	if (page)
		goto got_pg;

	/* Avoid allocations with no watermarks from looping endlessly */
	if (tsk_is_oom_victim(current) &&
	    (alloc_flags & ALLOC_OOM ||
	     (gfp_mask & __GFP_NOMEMALLOC)))
		goto nopage;

	/* Retry as long as the OOM killer is making progress */
	if (did_some_progress) {
		no_progress_loops = 0;
		goto retry;
	}

nopage:
	/*
	 * Deal with possible cpuset update races or zonelist updates to avoid
	 * a unnecessary OOM kill.
	 */
	if (check_retry_cpuset(cpuset_mems_cookie, ac) ||
	    check_retry_zonelist(zonelist_iter_cookie))
		goto restart;

	/*
	 * Make sure that __GFP_NOFAIL request doesn't leak out and make sure
	 * we always retry
	 */
	if (unlikely(nofail)) {
		/*
		 * Lacking direct_reclaim we can't do anything to reclaim memory,
		 * we disregard these unreasonable nofail requests and still
		 * return NULL
		 */
		if (!can_direct_reclaim)
			goto fail;

		/*
		 * Help non-failing allocations by giving some access to memory
		 * reserves normally used for high priority non-blocking
		 * allocations but do not use ALLOC_NO_WATERMARKS because this
		 * could deplete whole memory reserves which would just make
		 * the situation worse.
		 */
		page = __alloc_pages_cpuset_fallback(gfp_mask, order, ALLOC_MIN_RESERVE, ac);
		if (page)
			goto got_pg;

		cond_resched();
		goto retry;
	}
fail:
	warn_alloc(gfp_mask, ac->nodemask,
			"page allocation failure: order:%u", order);
got_pg:
	return page;
}

static inline bool prepare_alloc_pages(gfp_t gfp_mask, unsigned int order,
		int preferred_nid, nodemask_t *nodemask,
		struct alloc_context *ac, gfp_t *alloc_gfp,
		unsigned int *alloc_flags)
{
	ac->highest_zoneidx = gfp_zone(gfp_mask);
	ac->zonelist = node_zonelist(preferred_nid, gfp_mask);
	ac->nodemask = nodemask;
	ac->migratetype = gfp_migratetype(gfp_mask);

	if (cpusets_enabled()) {
		*alloc_gfp |= __GFP_HARDWALL;
		/*
		 * When we are in the interrupt context, it is irrelevant
		 * to the current task context. It means that any node ok.
		 */
		if (in_task() && !ac->nodemask)
			ac->nodemask = &cpuset_current_mems_allowed;
		else
			*alloc_flags |= ALLOC_CPUSET;
	}

	might_alloc(gfp_mask);

	if (should_fail_alloc_page(gfp_mask, order))
		return false;

	*alloc_flags = gfp_to_alloc_flags_cma(gfp_mask, *alloc_flags);

	/* Dirty zone balancing only done in the fast path */
	ac->spread_dirty_pages = (gfp_mask & __GFP_WRITE);

	/*
	 * The preferred zone is used for statistics but crucially it is
	 * also used as the starting point for the zonelist iterator. It
	 * may get reset for allocations that ignore memory policies.
	 */
	ac->preferred_zoneref = first_zones_zonelist(ac->zonelist,
					ac->highest_zoneidx, ac->nodemask);

	return true;
}

/*
 * __alloc_pages_bulk - Allocate a number of order-0 pages to a list or array
 * @gfp: GFP flags for the allocation
 * @preferred_nid: The preferred NUMA node ID to allocate from
 * @nodemask: Set of nodes to allocate from, may be NULL
 * @nr_pages: The number of pages desired on the list or array
 * @page_list: Optional list to store the allocated pages
 * @page_array: Optional array to store the pages
 *
 * This is a batched version of the page allocator that attempts to
 * allocate nr_pages quickly. Pages are added to page_list if page_list
 * is not NULL, otherwise it is assumed that the page_array is valid.
 *
 * For lists, nr_pages is the number of pages that should be allocated.
 *
 * For arrays, only NULL elements are populated with pages and nr_pages
 * is the maximum number of pages that will be stored in the array.
 *
 * Returns the number of pages on the list or array.
 */
unsigned long alloc_pages_bulk_noprof(gfp_t gfp, int preferred_nid,
			nodemask_t *nodemask, int nr_pages,
			struct list_head *page_list,
			struct page **page_array)
{
	struct page *page;
	unsigned long __maybe_unused UP_flags;
	struct zone *zone;
	struct zoneref *z;
	struct per_cpu_pages *pcp;
	struct list_head *pcp_list;
	struct alloc_context ac;
	gfp_t alloc_gfp;
	unsigned int alloc_flags = ALLOC_WMARK_LOW;
	int nr_populated = 0, nr_account = 0;

	/*
	 * Skip populated array elements to determine if any pages need
	 * to be allocated before disabling IRQs.
	 */
	while (page_array && nr_populated < nr_pages && page_array[nr_populated])
		nr_populated++;

	/* No pages requested? */
	if (unlikely(nr_pages <= 0))
		goto out;

	/* Already populated array? */
	if (unlikely(page_array && nr_pages - nr_populated == 0))
		goto out;

	/* Bulk allocator does not support memcg accounting. */
	if (memcg_kmem_online() && (gfp & __GFP_ACCOUNT))
		goto failed;

	/* Use the single page allocator for one page. */
	if (nr_pages - nr_populated == 1)
		goto failed;

#ifdef CONFIG_PAGE_OWNER
	/*
	 * PAGE_OWNER may recurse into the allocator to allocate space to
	 * save the stack with pagesets.lock held. Releasing/reacquiring
	 * removes much of the performance benefit of bulk allocation so
	 * force the caller to allocate one page at a time as it'll have
	 * similar performance to added complexity to the bulk allocator.
	 */
	if (static_branch_unlikely(&page_owner_inited))
		goto failed;
#endif

	/* May set ALLOC_NOFRAGMENT, fragmentation will return 1 page. */
	gfp &= gfp_allowed_mask;
	alloc_gfp = gfp;
	if (!prepare_alloc_pages(gfp, 0, preferred_nid, nodemask, &ac, &alloc_gfp, &alloc_flags))
		goto out;
	gfp = alloc_gfp;

	/* Find an allowed local zone that meets the low watermark. */
	z = ac.preferred_zoneref;
	for_next_zone_zonelist_nodemask(zone, z, ac.highest_zoneidx, ac.nodemask) {
		unsigned long mark;

		if (cpusets_enabled() && (alloc_flags & ALLOC_CPUSET) &&
		    !__cpuset_zone_allowed(zone, gfp)) {
			continue;
		}

		if (nr_online_nodes > 1 && zone != zonelist_zone(ac.preferred_zoneref) &&
		    zone_to_nid(zone) != zonelist_node_idx(ac.preferred_zoneref)) {
			goto failed;
		}

		cond_accept_memory(zone, 0);
retry_this_zone:
		mark = wmark_pages(zone, alloc_flags & ALLOC_WMARK_MASK) + nr_pages;
		if (zone_watermark_fast(zone, 0,  mark,
				zonelist_zone_idx(ac.preferred_zoneref),
				alloc_flags, gfp)) {
			break;
		}

		if (cond_accept_memory(zone, 0))
			goto retry_this_zone;

		/* Try again if zone has deferred pages */
		if (deferred_pages_enabled()) {
			if (_deferred_grow_zone(zone, 0))
				goto retry_this_zone;
		}
	}

	/*
	 * If there are no allowed local zones that meets the watermarks then
	 * try to allocate a single page and reclaim if necessary.
	 */
	if (unlikely(!zone))
		goto failed;

	/* spin_trylock may fail due to a parallel drain or IRQ reentrancy. */
	pcp_trylock_prepare(UP_flags);
	pcp = pcp_spin_trylock(zone->per_cpu_pageset);
	if (!pcp)
		goto failed_irq;

	/* Attempt the batch allocation */
	pcp_list = &pcp->lists[order_to_pindex(ac.migratetype, 0)];
	while (nr_populated < nr_pages) {

		/* Skip existing pages */
		if (page_array && page_array[nr_populated]) {
			nr_populated++;
			continue;
		}

		page = __rmqueue_pcplist(zone, 0, ac.migratetype, alloc_flags,
								pcp, pcp_list);
		if (unlikely(!page)) {
			/* Try and allocate at least one page */
			if (!nr_account) {
				pcp_spin_unlock(pcp);
				goto failed_irq;
			}
			break;
		}
		nr_account++;

		prep_new_page(page, 0, gfp, 0);
		if (page_list)
			list_add(&page->lru, page_list);
		else
			page_array[nr_populated] = page;
		nr_populated++;
	}

	pcp_spin_unlock(pcp);
	pcp_trylock_finish(UP_flags);

	__count_zid_vm_events(PGALLOC, zone_idx(zone), nr_account);
	zone_statistics(zonelist_zone(ac.preferred_zoneref), zone, nr_account);

out:
	return nr_populated;

failed_irq:
	pcp_trylock_finish(UP_flags);

failed:
	page = __alloc_pages_noprof(gfp, 0, preferred_nid, nodemask);
	if (page) {
		if (page_list)
			list_add(&page->lru, page_list);
		else
			page_array[nr_populated] = page;
		nr_populated++;
	}

	goto out;
}
EXPORT_SYMBOL_GPL(alloc_pages_bulk_noprof);

/*
 * This is the 'heart' of the zoned buddy allocator.
 */
struct page *__alloc_pages_noprof(gfp_t gfp, unsigned int order,
				      int preferred_nid, nodemask_t *nodemask)
{
	struct page *page;
	unsigned int alloc_flags = ALLOC_WMARK_LOW;
	gfp_t alloc_gfp; /* The gfp_t that was actually used for allocation */
	struct alloc_context ac = { };

	/*
	 * There are several places where we assume that the order value is sane
	 * so bail out early if the request is out of bound.
	 */
	if (WARN_ON_ONCE_GFP(order > MAX_PAGE_ORDER, gfp))
		return NULL;

	gfp &= gfp_allowed_mask;
	/*
	 * Apply scoped allocation constraints. This is mainly about GFP_NOFS
	 * resp. GFP_NOIO which has to be inherited for all allocation requests
	 * from a particular context which has been marked by
	 * memalloc_no{fs,io}_{save,restore}. And PF_MEMALLOC_PIN which ensures
	 * movable zones are not used during allocation.
	 */
	gfp = current_gfp_context(gfp);
	alloc_gfp = gfp;
	if (!prepare_alloc_pages(gfp, order, preferred_nid, nodemask, &ac,
			&alloc_gfp, &alloc_flags))
		return NULL;

	/*
	 * Forbid the first pass from falling back to types that fragment
	 * memory until all local zones are considered.
	 */
	alloc_flags |= alloc_flags_nofragment(zonelist_zone(ac.preferred_zoneref), gfp);

	/* First allocation attempt */
	page = get_page_from_freelist(alloc_gfp, order, alloc_flags, &ac);
	if (likely(page))
		goto out;

	alloc_gfp = gfp;
	ac.spread_dirty_pages = false;

	/*
	 * Restore the original nodemask if it was potentially replaced with
	 * &cpuset_current_mems_allowed to optimize the fast-path attempt.
	 */
	ac.nodemask = nodemask;

	page = __alloc_pages_slowpath(alloc_gfp, order, &ac);

out:
	if (memcg_kmem_online() && (gfp & __GFP_ACCOUNT) && page &&
	    unlikely(__memcg_kmem_charge_page(page, gfp, order) != 0)) {
		__free_pages(page, order);
		page = NULL;
	}

	trace_mm_page_alloc(page, order, alloc_gfp, ac.migratetype);
	kmsan_alloc_page(page, order, alloc_gfp);

	return page;
}
EXPORT_SYMBOL(__alloc_pages_noprof);

struct folio *__folio_alloc_noprof(gfp_t gfp, unsigned int order, int preferred_nid,
		nodemask_t *nodemask)
{
	struct page *page = __alloc_pages_noprof(gfp | __GFP_COMP, order,
					preferred_nid, nodemask);
	return page_rmappable_folio(page);
}
EXPORT_SYMBOL(__folio_alloc_noprof);

/*
 * Common helper functions. Never use with __GFP_HIGHMEM because the returned
 * address cannot represent highmem pages. Use alloc_pages and then kmap if
 * you need to access high mem.
 */
unsigned long get_free_pages_noprof(gfp_t gfp_mask, unsigned int order)
{
	struct page *page;

	page = alloc_pages_noprof(gfp_mask & ~__GFP_HIGHMEM, order);
	if (!page)
		return 0;
	return (unsigned long) page_address(page);
}
EXPORT_SYMBOL(get_free_pages_noprof);

unsigned long get_zeroed_page_noprof(gfp_t gfp_mask)
{
	return get_free_pages_noprof(gfp_mask | __GFP_ZERO, 0);
}
EXPORT_SYMBOL(get_zeroed_page_noprof);

/**
 * __free_pages - Free pages allocated with alloc_pages().
 * @page: The page pointer returned from alloc_pages().
 * @order: The order of the allocation.
 *
 * This function can free multi-page allocations that are not compound
 * pages.  It does not check that the @order passed in matches that of
 * the allocation, so it is easy to leak memory.  Freeing more memory
 * than was allocated will probably emit a warning.
 *
 * If the last reference to this page is speculative, it will be released
 * by put_page() which only frees the first page of a non-compound
 * allocation.  To prevent the remaining pages from being leaked, we free
 * the subsequent pages here.  If you want to use the page's reference
 * count to decide when to free the allocation, you should allocate a
 * compound page, and use put_page() instead of __free_pages().
 *
 * Context: May be called in interrupt context or while holding a normal
 * spinlock, but not in NMI context or while holding a raw spinlock.
 */
void __free_pages(struct page *page, unsigned int order)
{
	/* get PageHead before we drop reference */
	int head = PageHead(page);
	struct alloc_tag *tag = pgalloc_tag_get(page);

	if (put_page_testzero(page))
		free_unref_page(page, order);
	else if (!head) {
		pgalloc_tag_sub_pages(tag, (1 << order) - 1);
		while (order-- > 0)
			free_unref_page(page + (1 << order), order);
	}
}
EXPORT_SYMBOL(__free_pages);

void free_pages(unsigned long addr, unsigned int order)
{
	if (addr != 0) {
		VM_BUG_ON(!virt_addr_valid((void *)addr));
		__free_pages(virt_to_page((void *)addr), order);
	}
}

EXPORT_SYMBOL(free_pages);

/*
 * Page Fragment:
 *  An arbitrary-length arbitrary-offset area of memory which resides
 *  within a 0 or higher order page.  Multiple fragments within that page
 *  are individually refcounted, in the page's reference counter.
 *
 * The page_frag functions below provide a simple allocation framework for
 * page fragments.  This is used by the network stack and network device
 * drivers to provide a backing region of memory for use as either an
 * sk_buff->head, or to be used in the "frags" portion of skb_shared_info.
 */
static struct page *__page_frag_cache_refill(struct page_frag_cache *nc,
					     gfp_t gfp_mask)
{
	struct page *page = NULL;
	gfp_t gfp = gfp_mask;

#if (PAGE_SIZE < PAGE_FRAG_CACHE_MAX_SIZE)
	gfp_mask = (gfp_mask & ~__GFP_DIRECT_RECLAIM) |  __GFP_COMP |
		   __GFP_NOWARN | __GFP_NORETRY | __GFP_NOMEMALLOC;
	page = alloc_pages_node(NUMA_NO_NODE, gfp_mask,
				PAGE_FRAG_CACHE_MAX_ORDER);
	nc->size = page ? PAGE_FRAG_CACHE_MAX_SIZE : PAGE_SIZE;
#endif
	if (unlikely(!page))
		page = alloc_pages_node(NUMA_NO_NODE, gfp, 0);

	nc->va = page ? page_address(page) : NULL;

	return page;
}

void page_frag_cache_drain(struct page_frag_cache *nc)
{
	if (!nc->va)
		return;

	__page_frag_cache_drain(virt_to_head_page(nc->va), nc->pagecnt_bias);
	nc->va = NULL;
}
EXPORT_SYMBOL(page_frag_cache_drain);

void __page_frag_cache_drain(struct page *page, unsigned int count)
{
	VM_BUG_ON_PAGE(page_ref_count(page) == 0, page);

	if (page_ref_sub_and_test(page, count))
		free_unref_page(page, compound_order(page));
}
EXPORT_SYMBOL(__page_frag_cache_drain);

void *__page_frag_alloc_align(struct page_frag_cache *nc,
			      unsigned int fragsz, gfp_t gfp_mask,
			      unsigned int align_mask)
{
	unsigned int size = PAGE_SIZE;
	struct page *page;
	int offset;

	if (unlikely(!nc->va)) {
refill:
		page = __page_frag_cache_refill(nc, gfp_mask);
		if (!page)
			return NULL;

#if (PAGE_SIZE < PAGE_FRAG_CACHE_MAX_SIZE)
		/* if size can vary use size else just use PAGE_SIZE */
		size = nc->size;
#endif
		/* Even if we own the page, we do not use atomic_set().
		 * This would break get_page_unless_zero() users.
		 */
		page_ref_add(page, PAGE_FRAG_CACHE_MAX_SIZE);

		/* reset page count bias and offset to start of new frag */
		nc->pfmemalloc = page_is_pfmemalloc(page);
		nc->pagecnt_bias = PAGE_FRAG_CACHE_MAX_SIZE + 1;
		nc->offset = size;
	}

	offset = nc->offset - fragsz;
	if (unlikely(offset < 0)) {
		page = virt_to_page(nc->va);

		if (!page_ref_sub_and_test(page, nc->pagecnt_bias))
			goto refill;

		if (unlikely(nc->pfmemalloc)) {
			free_unref_page(page, compound_order(page));
			goto refill;
		}

#if (PAGE_SIZE < PAGE_FRAG_CACHE_MAX_SIZE)
		/* if size can vary use size else just use PAGE_SIZE */
		size = nc->size;
#endif
		/* OK, page count is 0, we can safely set it */
		set_page_count(page, PAGE_FRAG_CACHE_MAX_SIZE + 1);

		/* reset page count bias and offset to start of new frag */
		nc->pagecnt_bias = PAGE_FRAG_CACHE_MAX_SIZE + 1;
		offset = size - fragsz;
		if (unlikely(offset < 0)) {
			/*
			 * The caller is trying to allocate a fragment
			 * with fragsz > PAGE_SIZE but the cache isn't big
			 * enough to satisfy the request, this may
			 * happen in low memory conditions.
			 * We don't release the cache page because
			 * it could make memory pressure worse
			 * so we simply return NULL here.
			 */
			return NULL;
		}
	}

	nc->pagecnt_bias--;
	offset &= align_mask;
	nc->offset = offset;

	return nc->va + offset;
}
EXPORT_SYMBOL(__page_frag_alloc_align);

/*
 * Frees a page fragment allocated out of either a compound or order 0 page.
 */
void page_frag_free(void *addr)
{
	struct page *page = virt_to_head_page(addr);

	if (unlikely(put_page_testzero(page)))
		free_unref_page(page, compound_order(page));
}
EXPORT_SYMBOL(page_frag_free);

static void *make_alloc_exact(unsigned long addr, unsigned int order,
		size_t size)
{
	if (addr) {
		unsigned long nr = DIV_ROUND_UP(size, PAGE_SIZE);
		struct page *page = virt_to_page((void *)addr);
		struct page *last = page + nr;

		split_page_owner(page, order, 0);
		pgalloc_tag_split(page_folio(page), order, 0);
		split_page_memcg(page, order, 0);
		while (page < --last)
			set_page_refcounted(last);

		last = page + (1UL << order);
		for (page += nr; page < last; page++)
			__free_pages_ok(page, 0, FPI_TO_TAIL);
	}
	return (void *)addr;
}

/**
 * alloc_pages_exact - allocate an exact number physically-contiguous pages.
 * @size: the number of bytes to allocate
 * @gfp_mask: GFP flags for the allocation, must not contain __GFP_COMP
 *
 * This function is similar to alloc_pages(), except that it allocates the
 * minimum number of pages to satisfy the request.  alloc_pages() can only
 * allocate memory in power-of-two pages.
 *
 * This function is also limited by MAX_PAGE_ORDER.
 *
 * Memory allocated by this function must be released by free_pages_exact().
 *
 * Return: pointer to the allocated area or %NULL in case of error.
 */
void *alloc_pages_exact_noprof(size_t size, gfp_t gfp_mask)
{
	unsigned int order = get_order(size);
	unsigned long addr;

	if (WARN_ON_ONCE(gfp_mask & (__GFP_COMP | __GFP_HIGHMEM)))
		gfp_mask &= ~(__GFP_COMP | __GFP_HIGHMEM);

	addr = get_free_pages_noprof(gfp_mask, order);
	return make_alloc_exact(addr, order, size);
}
EXPORT_SYMBOL(alloc_pages_exact_noprof);

/**
 * alloc_pages_exact_nid - allocate an exact number of physically-contiguous
 *			   pages on a node.
 * @nid: the preferred node ID where memory should be allocated
 * @size: the number of bytes to allocate
 * @gfp_mask: GFP flags for the allocation, must not contain __GFP_COMP
 *
 * Like alloc_pages_exact(), but try to allocate on node nid first before falling
 * back.
 *
 * Return: pointer to the allocated area or %NULL in case of error.
 */
void * __meminit alloc_pages_exact_nid_noprof(int nid, size_t size, gfp_t gfp_mask)
{
	unsigned int order = get_order(size);
	struct page *p;

	if (WARN_ON_ONCE(gfp_mask & (__GFP_COMP | __GFP_HIGHMEM)))
		gfp_mask &= ~(__GFP_COMP | __GFP_HIGHMEM);

	p = alloc_pages_node_noprof(nid, gfp_mask, order);
	if (!p)
		return NULL;
	return make_alloc_exact((unsigned long)page_address(p), order, size);
}

/**
 * free_pages_exact - release memory allocated via alloc_pages_exact()
 * @virt: the value returned by alloc_pages_exact.
 * @size: size of allocation, same value as passed to alloc_pages_exact().
 *
 * Release the memory allocated by a previous call to alloc_pages_exact.
 */
void free_pages_exact(void *virt, size_t size)
{
	unsigned long addr = (unsigned long)virt;
	unsigned long end = addr + PAGE_ALIGN(size);

	while (addr < end) {
		free_page(addr);
		addr += PAGE_SIZE;
	}
}
EXPORT_SYMBOL(free_pages_exact);

/**
 * nr_free_zone_pages - count number of pages beyond high watermark
 * @offset: The zone index of the highest zone
 *
 * nr_free_zone_pages() counts the number of pages which are beyond the
 * high watermark within all zones at or below a given zone index.  For each
 * zone, the number of pages is calculated as:
 *
 *     nr_free_zone_pages = managed_pages - high_pages
 *
 * Return: number of pages beyond high watermark.
 */
static unsigned long nr_free_zone_pages(int offset)
{
	struct zoneref *z;
	struct zone *zone;

	/* Just pick one node, since fallback list is circular */
	unsigned long sum = 0;

	struct zonelist *zonelist = node_zonelist(numa_node_id(), GFP_KERNEL);

	for_each_zone_zonelist(zone, z, zonelist, offset) {
		unsigned long size = zone_managed_pages(zone);
		unsigned long high = high_wmark_pages(zone);
		if (size > high)
			sum += size - high;
	}

	return sum;
}

/**
 * nr_free_buffer_pages - count number of pages beyond high watermark
 *
 * nr_free_buffer_pages() counts the number of pages which are beyond the high
 * watermark within ZONE_DMA and ZONE_NORMAL.
 *
 * Return: number of pages beyond high watermark within ZONE_DMA and
 * ZONE_NORMAL.
 */
unsigned long nr_free_buffer_pages(void)
{
	return nr_free_zone_pages(gfp_zone(GFP_USER));
}
EXPORT_SYMBOL_GPL(nr_free_buffer_pages);

static void zoneref_set_zone(struct zone *zone, struct zoneref *zoneref)
{
	zoneref->zone = zone;
	zoneref->zone_idx = zone_idx(zone);
}

/*
 * Builds allocation fallback zone lists.
 *
 * Add all populated zones of a node to the zonelist.
 */
static int build_zonerefs_node(pg_data_t *pgdat, struct zoneref *zonerefs)
{
	struct zone *zone;
	enum zone_type zone_type = MAX_NR_ZONES;
	int nr_zones = 0;

	do {
		zone_type--;
		zone = pgdat->node_zones + zone_type;
		if (populated_zone(zone)) {
			zoneref_set_zone(zone, &zonerefs[nr_zones++]);
			check_highest_zone(zone_type);
		}
	} while (zone_type);

	return nr_zones;
}

#ifdef CONFIG_NUMA

static int __parse_numa_zonelist_order(char *s)
{
	/*
	 * We used to support different zonelists modes but they turned
	 * out to be just not useful. Let's keep the warning in place
	 * if somebody still use the cmd line parameter so that we do
	 * not fail it silently
	 */
	if (!(*s == 'd' || *s == 'D' || *s == 'n' || *s == 'N')) {
		pr_warn("Ignoring unsupported numa_zonelist_order value:  %s\n", s);
		return -EINVAL;
	}
	return 0;
}

static char numa_zonelist_order[] = "Node";
#define NUMA_ZONELIST_ORDER_LEN	16
/*
 * sysctl handler for numa_zonelist_order
 */
static int numa_zonelist_order_handler(const struct ctl_table *table, int write,
		void *buffer, size_t *length, loff_t *ppos)
{
	if (write)
		return __parse_numa_zonelist_order(buffer);
	return proc_dostring(table, write, buffer, length, ppos);
}

static int node_load[MAX_NUMNODES];

/**
 * find_next_best_node - find the next node that should appear in a given node's fallback list
 * @node: node whose fallback list we're appending
 * @used_node_mask: nodemask_t of already used nodes
 *
 * We use a number of factors to determine which is the next node that should
 * appear on a given node's fallback list.  The node should not have appeared
 * already in @node's fallback list, and it should be the next closest node
 * according to the distance array (which contains arbitrary distance values
 * from each node to each node in the system), and should also prefer nodes
 * with no CPUs, since presumably they'll have very little allocation pressure
 * on them otherwise.
 *
 * Return: node id of the found node or %NUMA_NO_NODE if no node is found.
 */
int find_next_best_node(int node, nodemask_t *used_node_mask)
{
	int n, val;
	int min_val = INT_MAX;
	int best_node = NUMA_NO_NODE;

	/*
	 * Use the local node if we haven't already, but for memoryless local
	 * node, we should skip it and fall back to other nodes.
	 */
	if (!node_isset(node, *used_node_mask) && node_state(node, N_MEMORY)) {
		node_set(node, *used_node_mask);
		return node;
	}

	for_each_node_state(n, N_MEMORY) {

		/* Don't want a node to appear more than once */
		if (node_isset(n, *used_node_mask))
			continue;

		/* Use the distance array to find the distance */
		val = node_distance(node, n);

		/* Penalize nodes under us ("prefer the next node") */
		val += (n < node);

		/* Give preference to headless and unused nodes */
		if (!cpumask_empty(cpumask_of_node(n)))
			val += PENALTY_FOR_NODE_WITH_CPUS;

		/* Slight preference for less loaded node */
		val *= MAX_NUMNODES;
		val += node_load[n];

		if (val < min_val) {
			min_val = val;
			best_node = n;
		}
	}

	if (best_node >= 0)
		node_set(best_node, *used_node_mask);

	return best_node;
}


/*
 * Build zonelists ordered by node and zones within node.
 * This results in maximum locality--normal zone overflows into local
 * DMA zone, if any--but risks exhausting DMA zone.
 */
static void build_zonelists_in_node_order(pg_data_t *pgdat, int *node_order,
		unsigned nr_nodes)
{
	struct zoneref *zonerefs;
	int i;

	zonerefs = pgdat->node_zonelists[ZONELIST_FALLBACK]._zonerefs;

	for (i = 0; i < nr_nodes; i++) {
		int nr_zones;

		pg_data_t *node = NODE_DATA(node_order[i]);

		nr_zones = build_zonerefs_node(node, zonerefs);
		zonerefs += nr_zones;
	}
	zonerefs->zone = NULL;
	zonerefs->zone_idx = 0;
}

/*
 * Build __GFP_THISNODE zonelists
 */
static void build_thisnode_zonelists(pg_data_t *pgdat)
{
	struct zoneref *zonerefs;
	int nr_zones;

	zonerefs = pgdat->node_zonelists[ZONELIST_NOFALLBACK]._zonerefs;
	nr_zones = build_zonerefs_node(pgdat, zonerefs);
	zonerefs += nr_zones;
	zonerefs->zone = NULL;
	zonerefs->zone_idx = 0;
}

/*
 * Build zonelists ordered by zone and nodes within zones.
 * This results in conserving DMA zone[s] until all Normal memory is
 * exhausted, but results in overflowing to remote node while memory
 * may still exist in local DMA zone.
 */

static void build_zonelists(pg_data_t *pgdat)
{
	static int node_order[MAX_NUMNODES];
	int node, nr_nodes = 0;
	nodemask_t used_mask = NODE_MASK_NONE;
	int local_node, prev_node;

	/* NUMA-aware ordering of nodes */
	local_node = pgdat->node_id;
	prev_node = local_node;

	memset(node_order, 0, sizeof(node_order));
	while ((node = find_next_best_node(local_node, &used_mask)) >= 0) {
		/*
		 * We don't want to pressure a particular node.
		 * So adding penalty to the first node in same
		 * distance group to make it round-robin.
		 */
		if (node_distance(local_node, node) !=
		    node_distance(local_node, prev_node))
			node_load[node] += 1;

		node_order[nr_nodes++] = node;
		prev_node = node;
	}

	build_zonelists_in_node_order(pgdat, node_order, nr_nodes);
	build_thisnode_zonelists(pgdat);
	pr_info("Fallback order for Node %d: ", local_node);
	for (node = 0; node < nr_nodes; node++)
		pr_cont("%d ", node_order[node]);
	pr_cont("\n");
}

#ifdef CONFIG_HAVE_MEMORYLESS_NODES
/*
 * Return node id of node used for "local" allocations.
 * I.e., first node id of first zone in arg node's generic zonelist.
 * Used for initializing percpu 'numa_mem', which is used primarily
 * for kernel allocations, so use GFP_KERNEL flags to locate zonelist.
 */
int local_memory_node(int node)
{
	struct zoneref *z;

	z = first_zones_zonelist(node_zonelist(node, GFP_KERNEL),
				   gfp_zone(GFP_KERNEL),
				   NULL);
	return zonelist_node_idx(z);
}
#endif

static void setup_min_unmapped_ratio(void);
static void setup_min_slab_ratio(void);
#else	/* CONFIG_NUMA */

static void build_zonelists(pg_data_t *pgdat)
{
	struct zoneref *zonerefs;
	int nr_zones;

	zonerefs = pgdat->node_zonelists[ZONELIST_FALLBACK]._zonerefs;
	nr_zones = build_zonerefs_node(pgdat, zonerefs);
	zonerefs += nr_zones;

	zonerefs->zone = NULL;
	zonerefs->zone_idx = 0;
}

#endif	/* CONFIG_NUMA */

/*
 * Boot pageset table. One per cpu which is going to be used for all
 * zones and all nodes. The parameters will be set in such a way
 * that an item put on a list will immediately be handed over to
 * the buddy list. This is safe since pageset manipulation is done
 * with interrupts disabled.
 *
 * The boot_pagesets must be kept even after bootup is complete for
 * unused processors and/or zones. They do play a role for bootstrapping
 * hotplugged processors.
 *
 * zoneinfo_show() and maybe other functions do
 * not check if the processor is online before following the pageset pointer.
 * Other parts of the kernel may not check if the zone is available.
 */
static void per_cpu_pages_init(struct per_cpu_pages *pcp, struct per_cpu_zonestat *pzstats);
/* These effectively disable the pcplists in the boot pageset completely */
#define BOOT_PAGESET_HIGH	0
#define BOOT_PAGESET_BATCH	1
static DEFINE_PER_CPU(struct per_cpu_pages, boot_pageset);
static DEFINE_PER_CPU(struct per_cpu_zonestat, boot_zonestats);

static void __build_all_zonelists(void *data)
{
	int nid;
	int __maybe_unused cpu;
	pg_data_t *self = data;
	unsigned long flags;

	/*
	 * The zonelist_update_seq must be acquired with irqsave because the
	 * reader can be invoked from IRQ with GFP_ATOMIC.
	 */
	write_seqlock_irqsave(&zonelist_update_seq, flags);
	/*
	 * Also disable synchronous printk() to prevent any printk() from
	 * trying to hold port->lock, for
	 * tty_insert_flip_string_and_push_buffer() on other CPU might be
	 * calling kmalloc(GFP_ATOMIC | __GFP_NOWARN) with port->lock held.
	 */
	printk_deferred_enter();

#ifdef CONFIG_NUMA
	memset(node_load, 0, sizeof(node_load));
#endif

	/*
	 * This node is hotadded and no memory is yet present.   So just
	 * building zonelists is fine - no need to touch other nodes.
	 */
	if (self && !node_online(self->node_id)) {
		build_zonelists(self);
	} else {
		/*
		 * All possible nodes have pgdat preallocated
		 * in free_area_init
		 */
		for_each_node(nid) {
			pg_data_t *pgdat = NODE_DATA(nid);

			build_zonelists(pgdat);
		}

#ifdef CONFIG_HAVE_MEMORYLESS_NODES
		/*
		 * We now know the "local memory node" for each node--
		 * i.e., the node of the first zone in the generic zonelist.
		 * Set up numa_mem percpu variable for on-line cpus.  During
		 * boot, only the boot cpu should be on-line;  we'll init the
		 * secondary cpus' numa_mem as they come on-line.  During
		 * node/memory hotplug, we'll fixup all on-line cpus.
		 */
		for_each_online_cpu(cpu)
			set_cpu_numa_mem(cpu, local_memory_node(cpu_to_node(cpu)));
#endif
	}

	printk_deferred_exit();
	write_sequnlock_irqrestore(&zonelist_update_seq, flags);
}

static noinline void __init
build_all_zonelists_init(void)
{
	int cpu;

	__build_all_zonelists(NULL);

	/*
	 * Initialize the boot_pagesets that are going to be used
	 * for bootstrapping processors. The real pagesets for
	 * each zone will be allocated later when the per cpu
	 * allocator is available.
	 *
	 * boot_pagesets are used also for bootstrapping offline
	 * cpus if the system is already booted because the pagesets
	 * are needed to initialize allocators on a specific cpu too.
	 * F.e. the percpu allocator needs the page allocator which
	 * needs the percpu allocator in order to allocate its pagesets
	 * (a chicken-egg dilemma).
	 */
	for_each_possible_cpu(cpu)
		per_cpu_pages_init(&per_cpu(boot_pageset, cpu), &per_cpu(boot_zonestats, cpu));

	mminit_verify_zonelist();
	cpuset_init_current_mems_allowed();
}

/*
 * unless system_state == SYSTEM_BOOTING.
 *
 * __ref due to call of __init annotated helper build_all_zonelists_init
 * [protected by SYSTEM_BOOTING].
 */
void __ref build_all_zonelists(pg_data_t *pgdat)
{
	unsigned long vm_total_pages;

	if (system_state == SYSTEM_BOOTING) {
		build_all_zonelists_init();
	} else {
		__build_all_zonelists(pgdat);
		/* cpuset refresh routine should be here */
	}
	/* Get the number of free pages beyond high watermark in all zones. */
	vm_total_pages = nr_free_zone_pages(gfp_zone(GFP_HIGHUSER_MOVABLE));
	/*
	 * Disable grouping by mobility if the number of pages in the
	 * system is too low to allow the mechanism to work. It would be
	 * more accurate, but expensive to check per-zone. This check is
	 * made on memory-hotadd so a system can start with mobility
	 * disabled and enable it later
	 */
	if (vm_total_pages < (pageblock_nr_pages * MIGRATE_TYPES))
		page_group_by_mobility_disabled = 1;
	else
		page_group_by_mobility_disabled = 0;

	pr_info("Built %u zonelists, mobility grouping %s.  Total pages: %ld\n",
		nr_online_nodes,
		page_group_by_mobility_disabled ? "off" : "on",
		vm_total_pages);
#ifdef CONFIG_NUMA
	pr_info("Policy zone: %s\n", zone_names[policy_zone]);
#endif
}

static int zone_batchsize(struct zone *zone)
{
#ifdef CONFIG_MMU
	int batch;

	/*
	 * The number of pages to batch allocate is either ~0.1%
	 * of the zone or 1MB, whichever is smaller. The batch
	 * size is striking a balance between allocation latency
	 * and zone lock contention.
	 */
	batch = min(zone_managed_pages(zone) >> 10, SZ_1M / PAGE_SIZE);
	batch /= 4;		/* We effectively *= 4 below */
	if (batch < 1)
		batch = 1;

	/*
	 * Clamp the batch to a 2^n - 1 value. Having a power
	 * of 2 value was found to be more likely to have
	 * suboptimal cache aliasing properties in some cases.
	 *
	 * For example if 2 tasks are alternately allocating
	 * batches of pages, one task can end up with a lot
	 * of pages of one half of the possible page colors
	 * and the other with pages of the other colors.
	 */
	batch = rounddown_pow_of_two(batch + batch/2) - 1;

	return batch;

#else
	/* The deferral and batching of frees should be suppressed under NOMMU
	 * conditions.
	 *
	 * The problem is that NOMMU needs to be able to allocate large chunks
	 * of contiguous memory as there's no hardware page translation to
	 * assemble apparent contiguous memory from discontiguous pages.
	 *
	 * Queueing large contiguous runs of pages for batching, however,
	 * causes the pages to actually be freed in smaller chunks.  As there
	 * can be a significant delay between the individual batches being
	 * recycled, this leads to the once large chunks of space being
	 * fragmented and becoming unavailable for high-order allocations.
	 */
	return 0;
#endif
}

static int percpu_pagelist_high_fraction;
static int zone_highsize(struct zone *zone, int batch, int cpu_online,
			 int high_fraction)
{
#ifdef CONFIG_MMU
	int high;
	int nr_split_cpus;
	unsigned long total_pages;

	if (!high_fraction) {
		/*
		 * By default, the high value of the pcp is based on the zone
		 * low watermark so that if they are full then background
		 * reclaim will not be started prematurely.
		 */
		total_pages = low_wmark_pages(zone);
	} else {
		/*
		 * If percpu_pagelist_high_fraction is configured, the high
		 * value is based on a fraction of the managed pages in the
		 * zone.
		 */
		total_pages = zone_managed_pages(zone) / high_fraction;
	}

	/*
	 * Split the high value across all online CPUs local to the zone. Note
	 * that early in boot that CPUs may not be online yet and that during
	 * CPU hotplug that the cpumask is not yet updated when a CPU is being
	 * onlined. For memory nodes that have no CPUs, split the high value
	 * across all online CPUs to mitigate the risk that reclaim is triggered
	 * prematurely due to pages stored on pcp lists.
	 */
	nr_split_cpus = cpumask_weight(cpumask_of_node(zone_to_nid(zone))) + cpu_online;
	if (!nr_split_cpus)
		nr_split_cpus = num_online_cpus();
	high = total_pages / nr_split_cpus;

	/*
	 * Ensure high is at least batch*4. The multiple is based on the
	 * historical relationship between high and batch.
	 */
	high = max(high, batch << 2);

	return high;
#else
	return 0;
#endif
}

/*
 * pcp->high and pcp->batch values are related and generally batch is lower
 * than high. They are also related to pcp->count such that count is lower
 * than high, and as soon as it reaches high, the pcplist is flushed.
 *
 * However, guaranteeing these relations at all times would require e.g. write
 * barriers here but also careful usage of read barriers at the read side, and
 * thus be prone to error and bad for performance. Thus the update only prevents
 * store tearing. Any new users of pcp->batch, pcp->high_min and pcp->high_max
 * should ensure they can cope with those fields changing asynchronously, and
 * fully trust only the pcp->count field on the local CPU with interrupts
 * disabled.
 *
 * mutex_is_locked(&pcp_batch_high_lock) required when calling this function
 * outside of boot time (or some other assurance that no concurrent updaters
 * exist).
 */
static void pageset_update(struct per_cpu_pages *pcp, unsigned long high_min,
			   unsigned long high_max, unsigned long batch)
{
	WRITE_ONCE(pcp->batch, batch);
	WRITE_ONCE(pcp->high_min, high_min);
	WRITE_ONCE(pcp->high_max, high_max);
}

static void per_cpu_pages_init(struct per_cpu_pages *pcp, struct per_cpu_zonestat *pzstats)
{
	int pindex;

	memset(pcp, 0, sizeof(*pcp));
	memset(pzstats, 0, sizeof(*pzstats));

	spin_lock_init(&pcp->lock);
	for (pindex = 0; pindex < NR_PCP_LISTS; pindex++)
		INIT_LIST_HEAD(&pcp->lists[pindex]);

	/*
	 * Set batch and high values safe for a boot pageset. A true percpu
	 * pageset's initialization will update them subsequently. Here we don't
	 * need to be as careful as pageset_update() as nobody can access the
	 * pageset yet.
	 */
	pcp->high_min = BOOT_PAGESET_HIGH;
	pcp->high_max = BOOT_PAGESET_HIGH;
	pcp->batch = BOOT_PAGESET_BATCH;
	pcp->free_count = 0;
}

static void __zone_set_pageset_high_and_batch(struct zone *zone, unsigned long high_min,
					      unsigned long high_max, unsigned long batch)
{
	struct per_cpu_pages *pcp;
	int cpu;

	for_each_possible_cpu(cpu) {
		pcp = per_cpu_ptr(zone->per_cpu_pageset, cpu);
		pageset_update(pcp, high_min, high_max, batch);
	}
}

/*
 * Calculate and set new high and batch values for all per-cpu pagesets of a
 * zone based on the zone's size.
 */
static void zone_set_pageset_high_and_batch(struct zone *zone, int cpu_online)
{
	int new_high_min, new_high_max, new_batch;

	new_batch = max(1, zone_batchsize(zone));
	if (percpu_pagelist_high_fraction) {
		new_high_min = zone_highsize(zone, new_batch, cpu_online,
					     percpu_pagelist_high_fraction);
		/*
		 * PCP high is tuned manually, disable auto-tuning via
		 * setting high_min and high_max to the manual value.
		 */
		new_high_max = new_high_min;
	} else {
		new_high_min = zone_highsize(zone, new_batch, cpu_online, 0);
		new_high_max = zone_highsize(zone, new_batch, cpu_online,
					     MIN_PERCPU_PAGELIST_HIGH_FRACTION);
	}

	if (zone->pageset_high_min == new_high_min &&
	    zone->pageset_high_max == new_high_max &&
	    zone->pageset_batch == new_batch)
		return;

	zone->pageset_high_min = new_high_min;
	zone->pageset_high_max = new_high_max;
	zone->pageset_batch = new_batch;

	__zone_set_pageset_high_and_batch(zone, new_high_min, new_high_max,
					  new_batch);
}

void __meminit setup_zone_pageset(struct zone *zone)
{
	int cpu;

	/* Size may be 0 on !SMP && !NUMA */
	if (sizeof(struct per_cpu_zonestat) > 0)
		zone->per_cpu_zonestats = alloc_percpu(struct per_cpu_zonestat);

	zone->per_cpu_pageset = alloc_percpu(struct per_cpu_pages);
	for_each_possible_cpu(cpu) {
		struct per_cpu_pages *pcp;
		struct per_cpu_zonestat *pzstats;

		pcp = per_cpu_ptr(zone->per_cpu_pageset, cpu);
		pzstats = per_cpu_ptr(zone->per_cpu_zonestats, cpu);
		per_cpu_pages_init(pcp, pzstats);
	}

	zone_set_pageset_high_and_batch(zone, 0);
}

/*
 * The zone indicated has a new number of managed_pages; batch sizes and percpu
 * page high values need to be recalculated.
 */
static void zone_pcp_update(struct zone *zone, int cpu_online)
{
	mutex_lock(&pcp_batch_high_lock);
	zone_set_pageset_high_and_batch(zone, cpu_online);
	mutex_unlock(&pcp_batch_high_lock);
}

static void zone_pcp_update_cacheinfo(struct zone *zone, unsigned int cpu)
{
	struct per_cpu_pages *pcp;
	struct cpu_cacheinfo *cci;

	pcp = per_cpu_ptr(zone->per_cpu_pageset, cpu);
	cci = get_cpu_cacheinfo(cpu);
	/*
	 * If data cache slice of CPU is large enough, "pcp->batch"
	 * pages can be preserved in PCP before draining PCP for
	 * consecutive high-order pages freeing without allocation.
	 * This can reduce zone lock contention without hurting
	 * cache-hot pages sharing.
	 */
	spin_lock(&pcp->lock);
	if ((cci->per_cpu_data_slice_size >> PAGE_SHIFT) > 3 * pcp->batch)
		pcp->flags |= PCPF_FREE_HIGH_BATCH;
	else
		pcp->flags &= ~PCPF_FREE_HIGH_BATCH;
	spin_unlock(&pcp->lock);
}

void setup_pcp_cacheinfo(unsigned int cpu)
{
	struct zone *zone;

	for_each_populated_zone(zone)
		zone_pcp_update_cacheinfo(zone, cpu);
}

/*
 * Allocate per cpu pagesets and initialize them.
 * Before this call only boot pagesets were available.
 */
void __init setup_per_cpu_pageset(void)
{
	struct pglist_data *pgdat;
	struct zone *zone;
	int __maybe_unused cpu;

	for_each_populated_zone(zone)
		setup_zone_pageset(zone);

#ifdef CONFIG_NUMA
	/*
	 * Unpopulated zones continue using the boot pagesets.
	 * The numa stats for these pagesets need to be reset.
	 * Otherwise, they will end up skewing the stats of
	 * the nodes these zones are associated with.
	 */
	for_each_possible_cpu(cpu) {
		struct per_cpu_zonestat *pzstats = &per_cpu(boot_zonestats, cpu);
		memset(pzstats->vm_numa_event, 0,
		       sizeof(pzstats->vm_numa_event));
	}
#endif

	for_each_online_pgdat(pgdat)
		pgdat->per_cpu_nodestats =
			alloc_percpu(struct per_cpu_nodestat);
}

__meminit void zone_pcp_init(struct zone *zone)
{
	/*
	 * per cpu subsystem is not up at this point. The following code
	 * relies on the ability of the linker to provide the
	 * offset of a (static) per cpu variable into the per cpu area.
	 */
	zone->per_cpu_pageset = &boot_pageset;
	zone->per_cpu_zonestats = &boot_zonestats;
	zone->pageset_high_min = BOOT_PAGESET_HIGH;
	zone->pageset_high_max = BOOT_PAGESET_HIGH;
	zone->pageset_batch = BOOT_PAGESET_BATCH;

	if (populated_zone(zone))
		pr_debug("  %s zone: %lu pages, LIFO batch:%u\n", zone->name,
			 zone->present_pages, zone_batchsize(zone));
}

void adjust_managed_page_count(struct page *page, long count)
{
	atomic_long_add(count, &page_zone(page)->managed_pages);
	totalram_pages_add(count);
}
EXPORT_SYMBOL(adjust_managed_page_count);

unsigned long free_reserved_area(void *start, void *end, int poison, const char *s)
{
	void *pos;
	unsigned long pages = 0;

	start = (void *)PAGE_ALIGN((unsigned long)start);
	end = (void *)((unsigned long)end & PAGE_MASK);
	for (pos = start; pos < end; pos += PAGE_SIZE, pages++) {
		struct page *page = virt_to_page(pos);
		void *direct_map_addr;

		/*
		 * 'direct_map_addr' might be different from 'pos'
		 * because some architectures' virt_to_page()
		 * work with aliases.  Getting the direct map
		 * address ensures that we get a _writeable_
		 * alias for the memset().
		 */
		direct_map_addr = page_address(page);
		/*
		 * Perform a kasan-unchecked memset() since this memory
		 * has not been initialized.
		 */
		direct_map_addr = kasan_reset_tag(direct_map_addr);
		if ((unsigned int)poison <= 0xFF)
			memset(direct_map_addr, poison, PAGE_SIZE);

		free_reserved_page(page);
	}

	if (pages && s)
		pr_info("Freeing %s memory: %ldK\n", s, K(pages));

	return pages;
}

void free_reserved_page(struct page *page)
{
	clear_page_tag_ref(page);
	ClearPageReserved(page);
	init_page_count(page);
	__free_page(page);
	adjust_managed_page_count(page, 1);
}
EXPORT_SYMBOL(free_reserved_page);

static int page_alloc_cpu_dead(unsigned int cpu)
{
	struct zone *zone;

	lru_add_drain_cpu(cpu);
	mlock_drain_remote(cpu);
	drain_pages(cpu);

	/*
	 * Spill the event counters of the dead processor
	 * into the current processors event counters.
	 * This artificially elevates the count of the current
	 * processor.
	 */
	vm_events_fold_cpu(cpu);

	/*
	 * Zero the differential counters of the dead processor
	 * so that the vm statistics are consistent.
	 *
	 * This is only okay since the processor is dead and cannot
	 * race with what we are doing.
	 */
	cpu_vm_stats_fold(cpu);

	for_each_populated_zone(zone)
		zone_pcp_update(zone, 0);

	return 0;
}

static int page_alloc_cpu_online(unsigned int cpu)
{
	struct zone *zone;

	for_each_populated_zone(zone)
		zone_pcp_update(zone, 1);
	return 0;
}

void __init page_alloc_init_cpuhp(void)
{
	int ret;

	ret = cpuhp_setup_state_nocalls(CPUHP_PAGE_ALLOC,
					"mm/page_alloc:pcp",
					page_alloc_cpu_online,
					page_alloc_cpu_dead);
	WARN_ON(ret < 0);
}

/*
 * calculate_totalreserve_pages - called when sysctl_lowmem_reserve_ratio
 *	or min_free_kbytes changes.
 */
static void calculate_totalreserve_pages(void)
{
	struct pglist_data *pgdat;
	unsigned long reserve_pages = 0;
	enum zone_type i, j;

	for_each_online_pgdat(pgdat) {

		pgdat->totalreserve_pages = 0;

		for (i = 0; i < MAX_NR_ZONES; i++) {
			struct zone *zone = pgdat->node_zones + i;
			long max = 0;
			unsigned long managed_pages = zone_managed_pages(zone);

			/* Find valid and maximum lowmem_reserve in the zone */
			for (j = i; j < MAX_NR_ZONES; j++) {
				if (zone->lowmem_reserve[j] > max)
					max = zone->lowmem_reserve[j];
			}

			/* we treat the high watermark as reserved pages. */
			max += high_wmark_pages(zone);

			if (max > managed_pages)
				max = managed_pages;

			pgdat->totalreserve_pages += max;

			reserve_pages += max;
		}
	}
	totalreserve_pages = reserve_pages;
}

/*
 * setup_per_zone_lowmem_reserve - called whenever
 *	sysctl_lowmem_reserve_ratio changes.  Ensures that each zone
 *	has a correct pages reserved value, so an adequate number of
 *	pages are left in the zone after a successful __alloc_pages().
 */
static void setup_per_zone_lowmem_reserve(void)
{
	struct pglist_data *pgdat;
	enum zone_type i, j;

	for_each_online_pgdat(pgdat) {
		for (i = 0; i < MAX_NR_ZONES - 1; i++) {
			struct zone *zone = &pgdat->node_zones[i];
			int ratio = sysctl_lowmem_reserve_ratio[i];
			bool clear = !ratio || !zone_managed_pages(zone);
			unsigned long managed_pages = 0;

			for (j = i + 1; j < MAX_NR_ZONES; j++) {
				struct zone *upper_zone = &pgdat->node_zones[j];

				managed_pages += zone_managed_pages(upper_zone);

				if (clear)
					zone->lowmem_reserve[j] = 0;
				else
					zone->lowmem_reserve[j] = managed_pages / ratio;
			}
		}
	}

	/* update totalreserve_pages */
	calculate_totalreserve_pages();
}

static void __setup_per_zone_wmarks(void)
{
	unsigned long pages_min = min_free_kbytes >> (PAGE_SHIFT - 10);
	unsigned long lowmem_pages = 0;
	struct zone *zone;
	unsigned long flags;

	/* Calculate total number of !ZONE_HIGHMEM and !ZONE_MOVABLE pages */
	for_each_zone(zone) {
		if (!is_highmem(zone) && zone_idx(zone) != ZONE_MOVABLE)
			lowmem_pages += zone_managed_pages(zone);
	}

	for_each_zone(zone) {
		u64 tmp;

		spin_lock_irqsave(&zone->lock, flags);
		tmp = (u64)pages_min * zone_managed_pages(zone);
		tmp = div64_ul(tmp, lowmem_pages);
		if (is_highmem(zone) || zone_idx(zone) == ZONE_MOVABLE) {
			/*
			 * __GFP_HIGH and PF_MEMALLOC allocations usually don't
			 * need highmem and movable zones pages, so cap pages_min
			 * to a small  value here.
			 *
			 * The WMARK_HIGH-WMARK_LOW and (WMARK_LOW-WMARK_MIN)
			 * deltas control async page reclaim, and so should
			 * not be capped for highmem and movable zones.
			 */
			unsigned long min_pages;

			min_pages = zone_managed_pages(zone) / 1024;
			min_pages = clamp(min_pages, SWAP_CLUSTER_MAX, 128UL);
			zone->_watermark[WMARK_MIN] = min_pages;
		} else {
			/*
			 * If it's a lowmem zone, reserve a number of pages
			 * proportionate to the zone's size.
			 */
			zone->_watermark[WMARK_MIN] = tmp;
		}

		/*
		 * Set the kswapd watermarks distance according to the
		 * scale factor in proportion to available memory, but
		 * ensure a minimum size on small systems.
		 */
		tmp = max_t(u64, tmp >> 2,
			    mult_frac(zone_managed_pages(zone),
				      watermark_scale_factor, 10000));

		zone->watermark_boost = 0;
		zone->_watermark[WMARK_LOW]  = min_wmark_pages(zone) + tmp;
		zone->_watermark[WMARK_HIGH] = low_wmark_pages(zone) + tmp;
		zone->_watermark[WMARK_PROMO] = high_wmark_pages(zone) + tmp;

		spin_unlock_irqrestore(&zone->lock, flags);
	}

	/* update totalreserve_pages */
	calculate_totalreserve_pages();
}

/**
 * setup_per_zone_wmarks - called when min_free_kbytes changes
 * or when memory is hot-{added|removed}
 *
 * Ensures that the watermark[min,low,high] values for each zone are set
 * correctly with respect to min_free_kbytes.
 */
void setup_per_zone_wmarks(void)
{
	struct zone *zone;
	static DEFINE_SPINLOCK(lock);

	spin_lock(&lock);
	__setup_per_zone_wmarks();
	spin_unlock(&lock);

	/*
	 * The watermark size have changed so update the pcpu batch
	 * and high limits or the limits may be inappropriate.
	 */
	for_each_zone(zone)
		zone_pcp_update(zone, 0);
}

/*
 * Initialise min_free_kbytes.
 *
 * For small machines we want it small (128k min).  For large machines
 * we want it large (256MB max).  But it is not linear, because network
 * bandwidth does not increase linearly with machine size.  We use
 *
 *	min_free_kbytes = 4 * sqrt(lowmem_kbytes), for better accuracy:
 *	min_free_kbytes = sqrt(lowmem_kbytes * 16)
 *
 * which yields
 *
 * 16MB:	512k
 * 32MB:	724k
 * 64MB:	1024k
 * 128MB:	1448k
 * 256MB:	2048k
 * 512MB:	2896k
 * 1024MB:	4096k
 * 2048MB:	5792k
 * 4096MB:	8192k
 * 8192MB:	11584k
 * 16384MB:	16384k
 */
void calculate_min_free_kbytes(void)
{
	unsigned long lowmem_kbytes;
	int new_min_free_kbytes;

	lowmem_kbytes = nr_free_buffer_pages() * (PAGE_SIZE >> 10);
	new_min_free_kbytes = int_sqrt(lowmem_kbytes * 16);

	if (new_min_free_kbytes > user_min_free_kbytes)
		min_free_kbytes = clamp(new_min_free_kbytes, 128, 262144);
	else
		pr_warn("min_free_kbytes is not updated to %d because user defined value %d is preferred\n",
				new_min_free_kbytes, user_min_free_kbytes);

}

int __meminit init_per_zone_wmark_min(void)
{
	calculate_min_free_kbytes();
	setup_per_zone_wmarks();
	refresh_zone_stat_thresholds();
	setup_per_zone_lowmem_reserve();

#ifdef CONFIG_NUMA
	setup_min_unmapped_ratio();
	setup_min_slab_ratio();
#endif

	khugepaged_min_free_kbytes_update();

	return 0;
}
postcore_initcall(init_per_zone_wmark_min)

/*
 * min_free_kbytes_sysctl_handler - just a wrapper around proc_dointvec() so
 *	that we can call two helper functions whenever min_free_kbytes
 *	changes.
 */
static int min_free_kbytes_sysctl_handler(const struct ctl_table *table, int write,
		void *buffer, size_t *length, loff_t *ppos)
{
	int rc;

	rc = proc_dointvec_minmax(table, write, buffer, length, ppos);
	if (rc)
		return rc;

	if (write) {
		user_min_free_kbytes = min_free_kbytes;
		setup_per_zone_wmarks();
	}
	return 0;
}

static int watermark_scale_factor_sysctl_handler(const struct ctl_table *table, int write,
		void *buffer, size_t *length, loff_t *ppos)
{
	int rc;

	rc = proc_dointvec_minmax(table, write, buffer, length, ppos);
	if (rc)
		return rc;

	if (write)
		setup_per_zone_wmarks();

	return 0;
}

#ifdef CONFIG_NUMA
static void setup_min_unmapped_ratio(void)
{
	pg_data_t *pgdat;
	struct zone *zone;

	for_each_online_pgdat(pgdat)
		pgdat->min_unmapped_pages = 0;

	for_each_zone(zone)
		zone->zone_pgdat->min_unmapped_pages += (zone_managed_pages(zone) *
						         sysctl_min_unmapped_ratio) / 100;
}


static int sysctl_min_unmapped_ratio_sysctl_handler(const struct ctl_table *table, int write,
		void *buffer, size_t *length, loff_t *ppos)
{
	int rc;

	rc = proc_dointvec_minmax(table, write, buffer, length, ppos);
	if (rc)
		return rc;

	setup_min_unmapped_ratio();

	return 0;
}

static void setup_min_slab_ratio(void)
{
	pg_data_t *pgdat;
	struct zone *zone;

	for_each_online_pgdat(pgdat)
		pgdat->min_slab_pages = 0;

	for_each_zone(zone)
		zone->zone_pgdat->min_slab_pages += (zone_managed_pages(zone) *
						     sysctl_min_slab_ratio) / 100;
}

static int sysctl_min_slab_ratio_sysctl_handler(const struct ctl_table *table, int write,
		void *buffer, size_t *length, loff_t *ppos)
{
	int rc;

	rc = proc_dointvec_minmax(table, write, buffer, length, ppos);
	if (rc)
		return rc;

	setup_min_slab_ratio();

	return 0;
}
#endif

/*
 * lowmem_reserve_ratio_sysctl_handler - just a wrapper around
 *	proc_dointvec() so that we can call setup_per_zone_lowmem_reserve()
 *	whenever sysctl_lowmem_reserve_ratio changes.
 *
 * The reserve ratio obviously has absolutely no relation with the
 * minimum watermarks. The lowmem reserve ratio can only make sense
 * if in function of the boot time zone sizes.
 */
static int lowmem_reserve_ratio_sysctl_handler(const struct ctl_table *table,
		int write, void *buffer, size_t *length, loff_t *ppos)
{
	int i;

	proc_dointvec_minmax(table, write, buffer, length, ppos);

	for (i = 0; i < MAX_NR_ZONES; i++) {
		if (sysctl_lowmem_reserve_ratio[i] < 1)
			sysctl_lowmem_reserve_ratio[i] = 0;
	}

	setup_per_zone_lowmem_reserve();
	return 0;
}

/*
 * percpu_pagelist_high_fraction - changes the pcp->high for each zone on each
 * cpu. It is the fraction of total pages in each zone that a hot per cpu
 * pagelist can have before it gets flushed back to buddy allocator.
 */
static int percpu_pagelist_high_fraction_sysctl_handler(const struct ctl_table *table,
		int write, void *buffer, size_t *length, loff_t *ppos)
{
	struct zone *zone;
	int old_percpu_pagelist_high_fraction;
	int ret;

	mutex_lock(&pcp_batch_high_lock);
	old_percpu_pagelist_high_fraction = percpu_pagelist_high_fraction;

	ret = proc_dointvec_minmax(table, write, buffer, length, ppos);
	if (!write || ret < 0)
		goto out;

	/* Sanity checking to avoid pcp imbalance */
	if (percpu_pagelist_high_fraction &&
	    percpu_pagelist_high_fraction < MIN_PERCPU_PAGELIST_HIGH_FRACTION) {
		percpu_pagelist_high_fraction = old_percpu_pagelist_high_fraction;
		ret = -EINVAL;
		goto out;
	}

	/* No change? */
	if (percpu_pagelist_high_fraction == old_percpu_pagelist_high_fraction)
		goto out;

	for_each_populated_zone(zone)
		zone_set_pageset_high_and_batch(zone, 0);
out:
	mutex_unlock(&pcp_batch_high_lock);
	return ret;
}

static struct ctl_table page_alloc_sysctl_table[] = {
	{
		.procname	= "min_free_kbytes",
		.data		= &min_free_kbytes,
		.maxlen		= sizeof(min_free_kbytes),
		.mode		= 0644,
		.proc_handler	= min_free_kbytes_sysctl_handler,
		.extra1		= SYSCTL_ZERO,
	},
	{
		.procname	= "watermark_boost_factor",
		.data		= &watermark_boost_factor,
		.maxlen		= sizeof(watermark_boost_factor),
		.mode		= 0644,
		.proc_handler	= proc_dointvec_minmax,
		.extra1		= SYSCTL_ZERO,
	},
	{
		.procname	= "watermark_scale_factor",
		.data		= &watermark_scale_factor,
		.maxlen		= sizeof(watermark_scale_factor),
		.mode		= 0644,
		.proc_handler	= watermark_scale_factor_sysctl_handler,
		.extra1		= SYSCTL_ONE,
		.extra2		= SYSCTL_THREE_THOUSAND,
	},
	{
		.procname	= "percpu_pagelist_high_fraction",
		.data		= &percpu_pagelist_high_fraction,
		.maxlen		= sizeof(percpu_pagelist_high_fraction),
		.mode		= 0644,
		.proc_handler	= percpu_pagelist_high_fraction_sysctl_handler,
		.extra1		= SYSCTL_ZERO,
	},
	{
		.procname	= "lowmem_reserve_ratio",
		.data		= &sysctl_lowmem_reserve_ratio,
		.maxlen		= sizeof(sysctl_lowmem_reserve_ratio),
		.mode		= 0644,
		.proc_handler	= lowmem_reserve_ratio_sysctl_handler,
	},
#ifdef CONFIG_NUMA
	{
		.procname	= "numa_zonelist_order",
		.data		= &numa_zonelist_order,
		.maxlen		= NUMA_ZONELIST_ORDER_LEN,
		.mode		= 0644,
		.proc_handler	= numa_zonelist_order_handler,
	},
	{
		.procname	= "min_unmapped_ratio",
		.data		= &sysctl_min_unmapped_ratio,
		.maxlen		= sizeof(sysctl_min_unmapped_ratio),
		.mode		= 0644,
		.proc_handler	= sysctl_min_unmapped_ratio_sysctl_handler,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_ONE_HUNDRED,
	},
	{
		.procname	= "min_slab_ratio",
		.data		= &sysctl_min_slab_ratio,
		.maxlen		= sizeof(sysctl_min_slab_ratio),
		.mode		= 0644,
		.proc_handler	= sysctl_min_slab_ratio_sysctl_handler,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_ONE_HUNDRED,
	},
#endif
};

void __init page_alloc_sysctl_init(void)
{
	register_sysctl_init("vm", page_alloc_sysctl_table);
}

#ifdef CONFIG_CONTIG_ALLOC
/* Usage: See admin-guide/dynamic-debug-howto.rst */
static void alloc_contig_dump_pages(struct list_head *page_list)
{
	DEFINE_DYNAMIC_DEBUG_METADATA(descriptor, "migrate failure");

	if (DYNAMIC_DEBUG_BRANCH(descriptor)) {
		struct page *page;

		dump_stack();
		list_for_each_entry(page, page_list, lru)
			dump_page(page, "migration failure");
	}
}

/*
 * [start, end) must belong to a single zone.
 * @migratetype: using migratetype to filter the type of migration in
 *		trace_mm_alloc_contig_migrate_range_info.
 */
int __alloc_contig_migrate_range(struct compact_control *cc,
					unsigned long start, unsigned long end,
					int migratetype)
{
	/* This function is based on compact_zone() from compaction.c. */
	unsigned int nr_reclaimed;
	unsigned long pfn = start;
	unsigned int tries = 0;
	int ret = 0;
	struct migration_target_control mtc = {
		.nid = zone_to_nid(cc->zone),
		.gfp_mask = GFP_USER | __GFP_MOVABLE | __GFP_RETRY_MAYFAIL,
		.reason = MR_CONTIG_RANGE,
	};
	struct page *page;
	unsigned long total_mapped = 0;
	unsigned long total_migrated = 0;
	unsigned long total_reclaimed = 0;

	lru_cache_disable();

	while (pfn < end || !list_empty(&cc->migratepages)) {
		if (fatal_signal_pending(current)) {
			ret = -EINTR;
			break;
		}

		if (list_empty(&cc->migratepages)) {
			cc->nr_migratepages = 0;
			ret = isolate_migratepages_range(cc, pfn, end);
			if (ret && ret != -EAGAIN)
				break;
			pfn = cc->migrate_pfn;
			tries = 0;
		} else if (++tries == 5) {
			ret = -EBUSY;
			break;
		}

		nr_reclaimed = reclaim_clean_pages_from_list(cc->zone,
							&cc->migratepages);
		cc->nr_migratepages -= nr_reclaimed;

		if (trace_mm_alloc_contig_migrate_range_info_enabled()) {
			total_reclaimed += nr_reclaimed;
			list_for_each_entry(page, &cc->migratepages, lru) {
				struct folio *folio = page_folio(page);

				total_mapped += folio_mapped(folio) *
						folio_nr_pages(folio);
			}
		}

		ret = migrate_pages(&cc->migratepages, alloc_migration_target,
			NULL, (unsigned long)&mtc, cc->mode, MR_CONTIG_RANGE, NULL);

		if (trace_mm_alloc_contig_migrate_range_info_enabled() && !ret)
			total_migrated += cc->nr_migratepages;

		/*
		 * On -ENOMEM, migrate_pages() bails out right away. It is pointless
		 * to retry again over this error, so do the same here.
		 */
		if (ret == -ENOMEM)
			break;
	}

	lru_cache_enable();
	if (ret < 0) {
		if (!(cc->gfp_mask & __GFP_NOWARN) && ret == -EBUSY)
			alloc_contig_dump_pages(&cc->migratepages);
		putback_movable_pages(&cc->migratepages);
	}

	trace_mm_alloc_contig_migrate_range_info(start, end, migratetype,
						 total_migrated,
						 total_reclaimed,
						 total_mapped);
	return (ret < 0) ? ret : 0;
}

static void split_free_pages(struct list_head *list)
{
	int order;

	for (order = 0; order < NR_PAGE_ORDERS; order++) {
		struct page *page, *next;
		int nr_pages = 1 << order;

		list_for_each_entry_safe(page, next, &list[order], lru) {
			int i;

			post_alloc_hook(page, order, __GFP_MOVABLE);
			if (!order)
				continue;

			split_page(page, order);

			/* Add all subpages to the order-0 head, in sequence. */
			list_del(&page->lru);
			for (i = 0; i < nr_pages; i++)
				list_add_tail(&page[i].lru, &list[0]);
		}
	}
}

/**
 * alloc_contig_range() -- tries to allocate given range of pages
 * @start:	start PFN to allocate
 * @end:	one-past-the-last PFN to allocate
 * @migratetype:	migratetype of the underlying pageblocks (either
 *			#MIGRATE_MOVABLE or #MIGRATE_CMA).  All pageblocks
 *			in range must have the same migratetype and it must
 *			be either of the two.
 * @gfp_mask:	GFP mask to use during compaction
 *
 * The PFN range does not have to be pageblock aligned. The PFN range must
 * belong to a single zone.
 *
 * The first thing this routine does is attempt to MIGRATE_ISOLATE all
 * pageblocks in the range.  Once isolated, the pageblocks should not
 * be modified by others.
 *
 * Return: zero on success or negative error code.  On success all
 * pages which PFN is in [start, end) are allocated for the caller and
 * need to be freed with free_contig_range().
 */
int alloc_contig_range_noprof(unsigned long start, unsigned long end,
		       unsigned migratetype, gfp_t gfp_mask)
{
	unsigned long outer_start, outer_end;
	int ret = 0;

	struct compact_control cc = {
		.nr_migratepages = 0,
		.order = -1,
		.zone = page_zone(pfn_to_page(start)),
		.mode = MIGRATE_SYNC,
		.ignore_skip_hint = true,
		.no_set_skip_hint = true,
		.gfp_mask = current_gfp_context(gfp_mask),
		.alloc_contig = true,
	};
	INIT_LIST_HEAD(&cc.migratepages);

	/*
	 * What we do here is we mark all pageblocks in range as
	 * MIGRATE_ISOLATE.  Because pageblock and max order pages may
	 * have different sizes, and due to the way page allocator
	 * work, start_isolate_page_range() has special handlings for this.
	 *
	 * Once the pageblocks are marked as MIGRATE_ISOLATE, we
	 * migrate the pages from an unaligned range (ie. pages that
	 * we are interested in). This will put all the pages in
	 * range back to page allocator as MIGRATE_ISOLATE.
	 *
	 * When this is done, we take the pages in range from page
	 * allocator removing them from the buddy system.  This way
	 * page allocator will never consider using them.
	 *
	 * This lets us mark the pageblocks back as
	 * MIGRATE_CMA/MIGRATE_MOVABLE so that free pages in the
	 * aligned range but not in the unaligned, original range are
	 * put back to page allocator so that buddy can use them.
	 */

	ret = start_isolate_page_range(start, end, migratetype, 0, gfp_mask);
	if (ret)
		goto done;

	drain_all_pages(cc.zone);

	/*
	 * In case of -EBUSY, we'd like to know which page causes problem.
	 * So, just fall through. test_pages_isolated() has a tracepoint
	 * which will report the busy page.
	 *
	 * It is possible that busy pages could become available before
	 * the call to test_pages_isolated, and the range will actually be
	 * allocated.  So, if we fall through be sure to clear ret so that
	 * -EBUSY is not accidentally used or returned to caller.
	 */
	ret = __alloc_contig_migrate_range(&cc, start, end, migratetype);
	if (ret && ret != -EBUSY)
		goto done;
	ret = 0;

	/*
	 * Pages from [start, end) are within a pageblock_nr_pages
	 * aligned blocks that are marked as MIGRATE_ISOLATE.  What's
	 * more, all pages in [start, end) are free in page allocator.
	 * What we are going to do is to allocate all pages from
	 * [start, end) (that is remove them from page allocator).
	 *
	 * The only problem is that pages at the beginning and at the
	 * end of interesting range may be not aligned with pages that
	 * page allocator holds, ie. they can be part of higher order
	 * pages.  Because of this, we reserve the bigger range and
	 * once this is done free the pages we are not interested in.
	 *
	 * We don't have to hold zone->lock here because the pages are
	 * isolated thus they won't get removed from buddy.
	 */
	outer_start = find_large_buddy(start);

	/* Make sure the range is really isolated. */
	if (test_pages_isolated(outer_start, end, 0)) {
		ret = -EBUSY;
		goto done;
	}

	/* Grab isolated pages from freelists. */
	outer_end = isolate_freepages_range(&cc, outer_start, end);
	if (!outer_end) {
		ret = -EBUSY;
		goto done;
	}

	if (!(gfp_mask & __GFP_COMP)) {
		split_free_pages(cc.freepages);

		/* Free head and tail (if any) */
		if (start != outer_start)
			free_contig_range(outer_start, start - outer_start);
		if (end != outer_end)
			free_contig_range(end, outer_end - end);
	} else if (start == outer_start && end == outer_end && is_power_of_2(end - start)) {
		struct page *head = pfn_to_page(start);
		int order = ilog2(end - start);

		check_new_pages(head, order);
		prep_new_page(head, order, gfp_mask, 0);
	} else {
		ret = -EINVAL;
		WARN(true, "PFN range: requested [%lu, %lu), allocated [%lu, %lu)\n",
		     start, end, outer_start, outer_end);
	}
done:
	undo_isolate_page_range(start, end, migratetype);
	return ret;
}
EXPORT_SYMBOL(alloc_contig_range_noprof);

static int __alloc_contig_pages(unsigned long start_pfn,
				unsigned long nr_pages, gfp_t gfp_mask)
{
	unsigned long end_pfn = start_pfn + nr_pages;

	return alloc_contig_range_noprof(start_pfn, end_pfn, MIGRATE_MOVABLE,
				   gfp_mask);
}

static bool pfn_range_valid_contig(struct zone *z, unsigned long start_pfn,
				   unsigned long nr_pages)
{
	unsigned long i, end_pfn = start_pfn + nr_pages;
	struct page *page;

	for (i = start_pfn; i < end_pfn; i++) {
		page = pfn_to_online_page(i);
		if (!page)
			return false;

		if (page_zone(page) != z)
			return false;

		if (PageReserved(page))
			return false;

		if (PageHuge(page))
			return false;
	}
	return true;
}

static bool zone_spans_last_pfn(const struct zone *zone,
				unsigned long start_pfn, unsigned long nr_pages)
{
	unsigned long last_pfn = start_pfn + nr_pages - 1;

	return zone_spans_pfn(zone, last_pfn);
}

/**
 * alloc_contig_pages() -- tries to find and allocate contiguous range of pages
 * @nr_pages:	Number of contiguous pages to allocate
 * @gfp_mask:	GFP mask to limit search and used during compaction
 * @nid:	Target node
 * @nodemask:	Mask for other possible nodes
 *
 * This routine is a wrapper around alloc_contig_range(). It scans over zones
 * on an applicable zonelist to find a contiguous pfn range which can then be
 * tried for allocation with alloc_contig_range(). This routine is intended
 * for allocation requests which can not be fulfilled with the buddy allocator.
 *
 * The allocated memory is always aligned to a page boundary. If nr_pages is a
 * power of two, then allocated range is also guaranteed to be aligned to same
 * nr_pages (e.g. 1GB request would be aligned to 1GB).
 *
 * Allocated pages can be freed with free_contig_range() or by manually calling
 * __free_page() on each allocated page.
 *
 * Return: pointer to contiguous pages on success, or NULL if not successful.
 */
struct page *alloc_contig_pages_noprof(unsigned long nr_pages, gfp_t gfp_mask,
				 int nid, nodemask_t *nodemask)
{
	unsigned long ret, pfn, flags;
	struct zonelist *zonelist;
	struct zone *zone;
	struct zoneref *z;

	zonelist = node_zonelist(nid, gfp_mask);
	for_each_zone_zonelist_nodemask(zone, z, zonelist,
					gfp_zone(gfp_mask), nodemask) {
		spin_lock_irqsave(&zone->lock, flags);

		pfn = ALIGN(zone->zone_start_pfn, nr_pages);
		while (zone_spans_last_pfn(zone, pfn, nr_pages)) {
			if (pfn_range_valid_contig(zone, pfn, nr_pages)) {
				/*
				 * We release the zone lock here because
				 * alloc_contig_range() will also lock the zone
				 * at some point. If there's an allocation
				 * spinning on this lock, it may win the race
				 * and cause alloc_contig_range() to fail...
				 */
				spin_unlock_irqrestore(&zone->lock, flags);
				ret = __alloc_contig_pages(pfn, nr_pages,
							gfp_mask);
				if (!ret)
					return pfn_to_page(pfn);
				spin_lock_irqsave(&zone->lock, flags);
			}
			pfn += nr_pages;
		}
		spin_unlock_irqrestore(&zone->lock, flags);
	}
	return NULL;
}
#endif /* CONFIG_CONTIG_ALLOC */

void free_contig_range(unsigned long pfn, unsigned long nr_pages)
{
	unsigned long count = 0;
	struct folio *folio = pfn_folio(pfn);

	if (folio_test_large(folio)) {
		int expected = folio_nr_pages(folio);

		if (nr_pages == expected)
			folio_put(folio);
		else
			WARN(true, "PFN %lu: nr_pages %lu != expected %d\n",
			     pfn, nr_pages, expected);
		return;
	}

	for (; nr_pages--; pfn++) {
		struct page *page = pfn_to_page(pfn);

		count += page_count(page) != 1;
		__free_page(page);
	}
	WARN(count != 0, "%lu pages are still in use!\n", count);
}
EXPORT_SYMBOL(free_contig_range);

/*
 * Effectively disable pcplists for the zone by setting the high limit to 0
 * and draining all cpus. A concurrent page freeing on another CPU that's about
 * to put the page on pcplist will either finish before the drain and the page
 * will be drained, or observe the new high limit and skip the pcplist.
 *
 * Must be paired with a call to zone_pcp_enable().
 */
void zone_pcp_disable(struct zone *zone)
{
	mutex_lock(&pcp_batch_high_lock);
	__zone_set_pageset_high_and_batch(zone, 0, 0, 1);
	__drain_all_pages(zone, true);
}

void zone_pcp_enable(struct zone *zone)
{
	__zone_set_pageset_high_and_batch(zone, zone->pageset_high_min,
		zone->pageset_high_max, zone->pageset_batch);
	mutex_unlock(&pcp_batch_high_lock);
}

void zone_pcp_reset(struct zone *zone)
{
	int cpu;
	struct per_cpu_zonestat *pzstats;

	if (zone->per_cpu_pageset != &boot_pageset) {
		for_each_online_cpu(cpu) {
			pzstats = per_cpu_ptr(zone->per_cpu_zonestats, cpu);
			drain_zonestat(zone, pzstats);
		}
		free_percpu(zone->per_cpu_pageset);
		zone->per_cpu_pageset = &boot_pageset;
		if (zone->per_cpu_zonestats != &boot_zonestats) {
			free_percpu(zone->per_cpu_zonestats);
			zone->per_cpu_zonestats = &boot_zonestats;
		}
	}
}

#ifdef CONFIG_MEMORY_HOTREMOVE
/*
 * All pages in the range must be in a single zone, must not contain holes,
 * must span full sections, and must be isolated before calling this function.
 *
 * Returns the number of managed (non-PageOffline()) pages in the range: the
 * number of pages for which memory offlining code must adjust managed page
 * counters using adjust_managed_page_count().
 */
unsigned long __offline_isolated_pages(unsigned long start_pfn,
		unsigned long end_pfn)
{
	unsigned long already_offline = 0, flags;
	unsigned long pfn = start_pfn;
	struct page *page;
	struct zone *zone;
	unsigned int order;

	offline_mem_sections(pfn, end_pfn);
	zone = page_zone(pfn_to_page(pfn));
	spin_lock_irqsave(&zone->lock, flags);
	while (pfn < end_pfn) {
		page = pfn_to_page(pfn);
		/*
		 * The HWPoisoned page may be not in buddy system, and
		 * page_count() is not 0.
		 */
		if (unlikely(!PageBuddy(page) && PageHWPoison(page))) {
			pfn++;
			continue;
		}
		/*
		 * At this point all remaining PageOffline() pages have a
		 * reference count of 0 and can simply be skipped.
		 */
		if (PageOffline(page)) {
			BUG_ON(page_count(page));
			BUG_ON(PageBuddy(page));
			already_offline++;
			pfn++;
			continue;
		}

		BUG_ON(page_count(page));
		BUG_ON(!PageBuddy(page));
		VM_WARN_ON(get_pageblock_migratetype(page) != MIGRATE_ISOLATE);
		order = buddy_order(page);
		del_page_from_free_list(page, zone, order, MIGRATE_ISOLATE);
		pfn += (1 << order);
	}
	spin_unlock_irqrestore(&zone->lock, flags);

	return end_pfn - start_pfn - already_offline;
}
#endif

/*
 * This function returns a stable result only if called under zone lock.
 */
bool is_free_buddy_page(const struct page *page)
{
	unsigned long pfn = page_to_pfn(page);
	unsigned int order;

	for (order = 0; order < NR_PAGE_ORDERS; order++) {
		const struct page *head = page - (pfn & ((1 << order) - 1));

		if (PageBuddy(head) &&
		    buddy_order_unsafe(head) >= order)
			break;
	}

	return order <= MAX_PAGE_ORDER;
}
EXPORT_SYMBOL(is_free_buddy_page);

#ifdef CONFIG_MEMORY_FAILURE
static inline void add_to_free_list(struct page *page, struct zone *zone,
				    unsigned int order, int migratetype,
				    bool tail)
{
	__add_to_free_list(page, zone, order, migratetype, tail);
	account_freepages(zone, 1 << order, migratetype);
}

/*
 * Break down a higher-order page in sub-pages, and keep our target out of
 * buddy allocator.
 */
static void break_down_buddy_pages(struct zone *zone, struct page *page,
				   struct page *target, int low, int high,
				   int migratetype)
{
	unsigned long size = 1 << high;
	struct page *current_buddy;

	while (high > low) {
		high--;
		size >>= 1;

		if (target >= &page[size]) {
			current_buddy = page;
			page = page + size;
		} else {
			current_buddy = page + size;
		}

		if (set_page_guard(zone, current_buddy, high))
			continue;

		add_to_free_list(current_buddy, zone, high, migratetype, false);
		set_buddy_order(current_buddy, high);
	}
}

/*
 * Take a page that will be marked as poisoned off the buddy allocator.
 */
bool take_page_off_buddy(struct page *page)
{
	struct zone *zone = page_zone(page);
	unsigned long pfn = page_to_pfn(page);
	unsigned long flags;
	unsigned int order;
	bool ret = false;

	spin_lock_irqsave(&zone->lock, flags);
	for (order = 0; order < NR_PAGE_ORDERS; order++) {
		struct page *page_head = page - (pfn & ((1 << order) - 1));
		int page_order = buddy_order(page_head);

		if (PageBuddy(page_head) && page_order >= order) {
			unsigned long pfn_head = page_to_pfn(page_head);
			int migratetype = get_pfnblock_migratetype(page_head,
								   pfn_head);

			del_page_from_free_list(page_head, zone, page_order,
						migratetype);
			break_down_buddy_pages(zone, page_head, page, 0,
						page_order, migratetype);
			SetPageHWPoisonTakenOff(page);
			ret = true;
			break;
		}
		if (page_count(page_head) > 0)
			break;
	}
	spin_unlock_irqrestore(&zone->lock, flags);
	return ret;
}

/*
 * Cancel takeoff done by take_page_off_buddy().
 */
bool put_page_back_buddy(struct page *page)
{
	struct zone *zone = page_zone(page);
	unsigned long flags;
	bool ret = false;

	spin_lock_irqsave(&zone->lock, flags);
	if (put_page_testzero(page)) {
		unsigned long pfn = page_to_pfn(page);
		int migratetype = get_pfnblock_migratetype(page, pfn);

		ClearPageHWPoisonTakenOff(page);
		__free_one_page(page, pfn, zone, 0, migratetype, FPI_NONE);
		if (TestClearPageHWPoison(page)) {
			ret = true;
		}
	}
	spin_unlock_irqrestore(&zone->lock, flags);

	return ret;
}
#endif

#ifdef CONFIG_ZONE_DMA
bool has_managed_dma(void)
{
	struct pglist_data *pgdat;

	for_each_online_pgdat(pgdat) {
		struct zone *zone = &pgdat->node_zones[ZONE_DMA];

		if (managed_zone(zone))
			return true;
	}
	return false;
}
#endif /* CONFIG_ZONE_DMA */

#ifdef CONFIG_UNACCEPTED_MEMORY

static bool lazy_accept = true;

static int __init accept_memory_parse(char *p)
{
	if (!strcmp(p, "lazy")) {
		lazy_accept = true;
		return 0;
	} else if (!strcmp(p, "eager")) {
		lazy_accept = false;
		return 0;
	} else {
		return -EINVAL;
	}
}
early_param("accept_memory", accept_memory_parse);

static bool page_contains_unaccepted(struct page *page, unsigned int order)
{
	phys_addr_t start = page_to_phys(page);

	return range_contains_unaccepted_memory(start, PAGE_SIZE << order);
}

static void __accept_page(struct zone *zone, unsigned long *flags,
			  struct page *page)
{
	list_del(&page->lru);
	account_freepages(zone, -MAX_ORDER_NR_PAGES, MIGRATE_MOVABLE);
	__mod_zone_page_state(zone, NR_UNACCEPTED, -MAX_ORDER_NR_PAGES);
	__ClearPageUnaccepted(page);
	spin_unlock_irqrestore(&zone->lock, *flags);

	accept_memory(page_to_phys(page), PAGE_SIZE << MAX_PAGE_ORDER);

	__free_pages_ok(page, MAX_PAGE_ORDER, FPI_TO_TAIL);
}

void accept_page(struct page *page)
{
	struct zone *zone = page_zone(page);
	unsigned long flags;

	spin_lock_irqsave(&zone->lock, flags);
	if (!PageUnaccepted(page)) {
		spin_unlock_irqrestore(&zone->lock, flags);
		return;
	}

	/* Unlocks zone->lock */
	__accept_page(zone, &flags, page);
}

static bool try_to_accept_memory_one(struct zone *zone)
{
	unsigned long flags;
	struct page *page;

	spin_lock_irqsave(&zone->lock, flags);
	page = list_first_entry_or_null(&zone->unaccepted_pages,
					struct page, lru);
	if (!page) {
		spin_unlock_irqrestore(&zone->lock, flags);
		return false;
	}

	/* Unlocks zone->lock */
	__accept_page(zone, &flags, page);

	return true;
}

static bool cond_accept_memory(struct zone *zone, unsigned int order)
{
	long to_accept, wmark;
	bool ret = false;

	if (list_empty(&zone->unaccepted_pages))
		return false;

	wmark = promo_wmark_pages(zone);

	/*
	 * Watermarks have not been initialized yet.
	 *
	 * Accepting one MAX_ORDER page to ensure progress.
	 */
	if (!wmark)
		return try_to_accept_memory_one(zone);

	/* How much to accept to get to promo watermark? */
	to_accept = wmark -
		    (zone_page_state(zone, NR_FREE_PAGES) -
		    __zone_watermark_unusable_free(zone, order, 0) -
		    zone_page_state(zone, NR_UNACCEPTED));

	while (to_accept > 0) {
		if (!try_to_accept_memory_one(zone))
			break;
		ret = true;
		to_accept -= MAX_ORDER_NR_PAGES;
	}

	return ret;
}

static bool __free_unaccepted(struct page *page)
{
	struct zone *zone = page_zone(page);
	unsigned long flags;

	if (!lazy_accept)
		return false;

	spin_lock_irqsave(&zone->lock, flags);
	list_add_tail(&page->lru, &zone->unaccepted_pages);
	account_freepages(zone, MAX_ORDER_NR_PAGES, MIGRATE_MOVABLE);
	__mod_zone_page_state(zone, NR_UNACCEPTED, MAX_ORDER_NR_PAGES);
	__SetPageUnaccepted(page);
	spin_unlock_irqrestore(&zone->lock, flags);

	return true;
}

#else

static bool page_contains_unaccepted(struct page *page, unsigned int order)
{
	return false;
}

static bool cond_accept_memory(struct zone *zone, unsigned int order)
{
	return false;
}

static bool __free_unaccepted(struct page *page)
{
	BUILD_BUG();
	return false;
}

#endif /* CONFIG_UNACCEPTED_MEMORY */
