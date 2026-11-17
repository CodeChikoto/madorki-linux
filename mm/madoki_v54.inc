// SPDX-License-Identifier: GPL-2.0
/*
 * Madoki #54-#57: window accounting, the Ki free list and window resizing.
 *
 * Included by mm/page_alloc.c after move_freepages_block().  Everything here
 * applies to the single Madoki-managed zone (node 0 ZONE_NORMAL) and is
 * inert until the profile is enabled through debugfs (madoki_v54/profile),
 * by madoki_v54=on (core_initcall) or by madoki_v54=early (#57: from the
 * hand-over of boot memory to the page allocator, see Boot below).
 *
 * Window.  [win_start, win_end) is a run of UNMOVABLE pageblocks; it only
 * changes under zone->lock, together with the Madoki mirror bounds.
 * Movable requests do not see its free pages in their watermark checks
 * (like free CMA pages for non-CMA requests).
 *
 * Ki (#56, #57).  The window's free memory is not on the buddy free lists.
 * It is a set of free extents -- maximal runs of free pages of any length,
 * possibly spanning pageblocks:
 *  - the size tree, a red-black tree keyed by (len, start), is the free
 *    list unmovable requests allocate from: augmented with the largest
 *    naturally aligned order each subtree can supply, its leftmost node
 *    that fits order k is the best fit, found in O(log n) (order 0: the
 *    cached leftmost node).  The aligned 2^k block is carved out of that
 *    extent and the rest of the extent stays free; an extent whose length
 *    changes keeps its place when it still sorts between its neighbours;
 *  - the address side (#57 replaces the #56 address-ordered tree) decides
 *    merging with boundary tags: the first and the last page of every
 *    extent point to its node (page->private), so a page freed inside the
 *    window finds the extent ending right before it and the one starting
 *    right after it by looking at its two neighbour pages, in O(1); a
 *    64-ary bitmap of extent heads gives the address order (the extent
 *    holding a pfn, walks from the window edges) in a few word scans.
 * Every free page of a (non-isolated) window block carries PageKi and lies
 * in exactly one extent, and no PageBuddy page lies in such a block.  Ki
 * pages still count in NR_FREE_PAGES and v54.nr_free.  Growing the window
 * moves the new block's buddy chunks into Ki; shrinking moves the edge
 * block's Ki pages back to the buddy lists; isolating a window block
 * (alloc_contig_range) moves its Ki pages to the MIGRATE_ISOLATE list and
 * unisolating moves them back.  Extents never touch, so there are at most
 * window_pages / 2 of them: the node pool is grown to that size before the
 * window grows, and a Ki operation never runs out of nodes.
 *
 * Boot (#57, madoki_v54=early).  memblock_free_all() first asks Madoki to
 * set the window up: it covers every memblock reservation of the zone (the
 * unmovable memory that exists before the page allocator does) and Ki's
 * own metadata, allocated from memblock just before.  The hand-over then
 * frees each window page straight into Ki, and the first buddy allocation
 * of the boot already meets the window.  Node 0 struct pages are not
 * deferred (all of them are initialised before the hand-over).  The worker
 * starts at early_initcall.
 *
 * Resizing (#60).  The window grows per request, never ahead of demand.
 * A steered request that Ki can fit anywhere in the window is served by
 * best fit.  Otherwise the window adds, at its free (non-anchored) edge,
 * the fewest whole pageblocks that -- with the free run of the window
 * touching that edge -- hold a naturally aligned 2^order run, counting
 * free and movable pages as usable and every other page as occupied:
 *  - blocks without movable pages cost no migration: at most 64 blocks
 *    with movable pages per request, the window's limits otherwise;
 *  - a request that may sleep (and do I/O, outside reclaim) adds them in
 *    get_page_from_freelist(), migrates every movable page out of them in
 *    its own context, as direct compaction does, and then allocates; if
 *    occupants still block the run, the next block is added;
 *  - a request that may not sleep only claims blocks whose free pages
 *    already form the run (zone->lock, no migration); otherwise it takes
 *    the Linux fallback and queues its order, and the worker extends for
 *    it right after;
 *  - movable pages a claim took in, or that could not be migrated, are
 *    recorded, and the worker retries them.
 * The worker shrinks edge pageblocks that hold no unmovable page (never
 * the anchored one) and evacuates movable impurities inside.
 *
 * #55 knobs (the #54 behaviour is grow_highatomic=0 shrink_hysteresis=0
 * soft_refill_cap=0 worker_guard=0 ki_tiebreak=0 soft_edge=0
 * seed_cluster=0):
 *  - a free HIGHATOMIC reserve next to the window no longer walls it in;
 *  - pressure shrinking keeps the reserve and does not undo fresh growth;
 *  - a soft-open PCP refill takes at most soft_refill_cap window pages;
 *  - the worker's own migrations never land in the window;
 *  - ties in best fit go to the most occupied pageblock, soft-open movable
 *    pages go next to the releasable edge;
 *  - madoki_v54=on enables the profile at core_initcall and the seed covers
 *    the boot cluster of live unmovable pages.
 * #56 knob ki_strict (default 1): UNMOVABLE requests, and frees of pages in
 * UNMOVABLE blocks, of the managed zone bypass the per-cpu lists, so every
 * unmovable request is placed through the size tree and every window free
 * is merged through the address tree at once.  0 keeps the per-cpu lists
 * (their refills are still best fit).
 * #59 knob anchor_hold (default 1): the window's edge at a zone boundary
 * (the early window's zone end, a runtime seed's first or last block) is
 * its anchor: it never shrinks and the window grows only at the other
 * edge, so the window cannot slide inward and divide the movable side.
 * #60 removes the worker's growth toward a free-page target (#58: the
 * slack_low floor plus the demand EWMA; #59 grow_minimal and
 * headroom_floor); slack_low now only sizes the reserve and the boot
 * window's free blocks.
 *
 * #61.  The pageblock side table (page_alloc.c) marks every page a
 * non-movable request holds, so "this block holds unmovable pages" is
 * known for any block at the cost of a counter.  On top of it:
 *  - near_reach (default 4 blocks, 0: off): a steered request Ki and a
 *    claim cannot serve takes the nearest free chunk within that many
 *    blocks beyond the free edge before the Linux fallback looks anywhere
 *    in the zone;
 *  - near_claim_reach (default 32 blocks, 0: off): when the free lists of
 *    its own type outside the window fail too, a block the Linux rules
 *    let the request claim is looked for within that many blocks of the
 *    free edge before the Linux fallback claims one anywhere, so the next
 *    block of unmovable pages outside the window lies where the window
 *    grows to;
 *  - cover (default 1): the worker extends the window over the blocks
 *    within near_reach of the free edge up to one that holds unmovable
 *    pages and evacuates their movable pages -- the only growth without a
 *    request, and only over memory that is polluted already;
 *  - the shrinker keeps an edge block the side table shows unmovable pages
 *    in (the tail of a non-compound allocation has no other trace);
 *  - cover_init_pct (default 25, 0: the #60 seed): a late start
 *    (madoki_v54=on, debugfs) covers the blocks with unmovable pages from
 *    one zone end, within that share of the zone (blocks that are reserved
 *    as a whole are taken in without counting toward it);
 *  - highatomic_reserve (default 0): while the profile is on the managed
 *    zone gets no new HIGHATOMIC reserve; Ki is what atomic requests are
 *    served from first, and movable requests cannot use it;
 *  - compact_skip_window (default 1): compaction takes no migration source
 *    inside the window.
 */

#ifdef CONFIG_MADOKI

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/kthread.h>
#include <linux/memblock.h>
#include <linux/page_owner.h>
#include <linux/random.h>
#include <linux/rbtree_augmented.h>
#include <linux/sched/clock.h>
#include <linux/seq_file.h>
#include <linux/timex.h>
#include <linux/wait_bit.h>
#include <linux/workqueue.h>
#ifdef CONFIG_X86
#include <asm/tsc.h>
#endif

#define MADOKI_V54_TICK_MS		200
#define MADOKI_V54_POOL_MIN		16384
#define MADOKI_V54_MAX_SHRINK_PER_TICK	8
#define MADOKI_V54_PURIFY_BLOCKS	4
#define MADOKI_V54_MAX_GROW_PER_TICK	64
/* #57: blocks the window may sync-grow at boot before the worker runs */
#define MADOKI_V57_BOOT_HEADROOM	128
#define MADOKI_V57_HMAP_LEVELS		6

/* #58: where a non-movable request of the managed zone went after Ki */
enum {
	MADOKI_V58_LEAVE_SMALLEST,	/* outside list of its own type */
	MADOKI_V58_LEAVE_CLAIM,		/* outside fallback, block claimed */
	MADOKI_V58_LEAVE_STEAL,		/* outside fallback, single steal */
	MADOKI_V58_LEAVE_LAST,		/* Ki last resort (RECLAIMABLE) */
	MADOKI_V58_LEAVE_SPILL,		/* nothing under NOFRAGMENT: next zone */
	MADOKI_V58_LEAVE_FAIL,		/* nothing at all */
	MADOKI_V58_LEAVE_HA_FIRST,	/* HIGHATOMIC list before Ki */
	MADOKI_V58_LEAVE_HA_AFTER,	/* HIGHATOMIC list after a failure */
	MADOKI_V58_LEAVE_NEAR,		/* #61: free chunk next to the window */
	MADOKI_V58_LEAVE_NEAR_CLAIM,	/* #61: block claimed near the window */
	MADOKI_V58_LEAVE_NR
};

/*
 * #60: who extended the window for a request -- the request itself (it
 * may sleep), a claim of free pages under zone->lock (it may not), or the
 * worker for a queued miss -- and the bounds of one extension.
 */
enum {
	MADOKI_V60_X_SYNC,
	MADOKI_V60_X_CLAIM,
	MADOKI_V60_X_WORKER,
	MADOKI_V60_X_COVER,	/* #61: the worker, over blocks with unmovable pages */
	MADOKI_V60_X_NR
};
static const char * const madoki_v60_kind_name[MADOKI_V60_X_NR] = {
	"sync", "claim", "worker", "cover",
};
#define MADOKI_V60_MAX_BLOCKS	MADOKI_V54_MAX_GROW_PER_TICK	/* to migrate */
#define MADOKI_V60_CLAIM_BLOCKS	4	/* order 10 and its alignment */
#define MADOKI_V60_PASSES	8
#define MADOKI_V60_PEND		64
#define MADOKI_V60_RETRY_MS	1000
#define MADOKI_V60_HIST		5	/* 1, 2, 3, 4-7, 8+ blocks */
#define MADOKI_V60_SLOTS	16	/* concurrent request-context extensions */
#define MADOKI_V60_WAIT_MS	20	/* for one in flight, before our own */

/* #59: the window edge that sits at a zone boundary */
#define MADOKI_V59_ANCHOR_NONE	0
#define MADOKI_V59_ANCHOR_LOW	1	/* win_start = the zone's first block */
#define MADOKI_V59_ANCHOR_HIGH	2	/* win_end = the end of its last block */

/* #58: why the OOM-path loan was not tried or did not get a page */
enum {
	MADOKI_V58_LS_INACTIVE,
	MADOKI_V58_LS_TYPE,
	MADOKI_V58_LS_ORDER,
	MADOKI_V58_LS_NOCTX,	/* #58 F5a: lent without a request context */
	MADOKI_V58_LS_STRICT,	/* (o58 only: not strict) */
	MADOKI_V58_LS_EMPTY,
	MADOKI_V58_LS_WORKER,
	MADOKI_V58_LS_WMARK,		/* tried: managed zone below min */
	MADOKI_V58_LS_RMQUEUE,		/* tried: watermark fine, no page */
	MADOKI_V58_LS_OFF,		/* #59 oom_loan=0 (control runs) */
	MADOKI_V58_LS_NR
};

/*
 * #59: what decided an OOM -- insufficient memory (no_space) or an
 * allocation error, by owner.  When Madorki could be the cause the verdict
 * names it (see madoki_v59_verdict()).
 */
enum {
	MADOKI_V59_V_NO_SPACE,
	MADOKI_V59_V_WMARK_OK,
	MADOKI_V59_V_WITHHELD,
	MADOKI_V59_V_KI_FRAG,
	MADOKI_V59_V_LINUX_FRAG,
	MADOKI_V59_V_LINUX_PCP,
	MADOKI_V59_V_UNCLASSIFIED,
	MADOKI_V59_V_NR
};
#define MADOKI_V59_VF_OVERHEAD	BIT(0)	/* Madorki metadata would close it */

/*
 * A free extent [start, start + len): one node of the size tree; its first
 * and last page point to it (page->private).  A free node is linked
 * through next_free.
 */
struct madoki_v54_ext {
	union {
		struct rb_node size_rb;
		struct madoki_v54_ext *next_free;
	};
	unsigned long start;
	unsigned long len;
	u8 fit;
	u8 sub_fit;
};

struct madoki_v54_pool_chunk {
	struct madoki_v54_pool_chunk *next;
	unsigned long nr;
	bool boot;			/* memblock memory, never freed */
	struct madoki_v54_ext nodes[];
};

/*
 * 64-ary multi-level bitmap over the zone's pfns (bit i: pfn base + i).
 * Level 0 has a bit per page; bit j of level l + 1 is set iff word j of
 * level l is not zero.  Set, clear, predecessor and successor cost one
 * word per level.
 */
struct madoki_v57_hmap {
	unsigned long *lvl[MADOKI_V57_HMAP_LEVELS];
	unsigned long words[MADOKI_V57_HMAP_LEVELS];
	unsigned long base, nbits, total_words;
	int levels;
};

struct madoki_v54_blkscan {
	unsigned long free;
	unsigned long movable;
	unsigned long unmovable;
	unsigned long other;
	unsigned long reserved;		/* PageReserved, part of other */
};

static struct {
	struct zone *zone;
	bool active;			/* profile on; hooks track the window */
	bool disabling;			/* disable in progress: no growth */
	bool retype_authorized;		/* v54 is retyping a window block */
	bool stray_pending;		/* a buddy chunk was added in the window */
	unsigned long win_start;	/* window [win_start, win_end) */
	unsigned long win_end;
	unsigned long nr_free;		/* pages in Ki */
	unsigned long gen;		/* bounds generation */

	/* Ki: the window's free list */
	struct rb_root_cached size_root;
	struct madoki_v57_hmap heads;	/* extent heads (address order) */
	int max_fit;			/* size-tree root sub_fit, -1 if empty */
	struct madoki_v54_ext *free_nodes;
	struct madoki_v54_pool_chunk *chunks;
	unsigned long pool_total;
	unsigned long pool_free;
	unsigned long nr_ext;

	struct workqueue_struct *wq;
	struct delayed_work work;
	unsigned long kick;		/* MADOKI_V54_KICK_* bits */
	atomic_long_t miss_pages;	/* demand Ki could not serve */
	unsigned long demand_ewma;	/* pages per tick, worker only */
	unsigned long demand_peak;	/* slowly decaying peak (~9 s) */
	bool drain;			/* excess free: keep edges clean */
	bool soft_right;		/* soft pages go near the right edge */
	bool boot_enabled;
	unsigned long purify_cursor;
	unsigned long last_miss_jiffies;
	unsigned long grown_at[2];	/* [0] right edge, [1] left edge */
	unsigned long released_pfn[2], released_at[2];
	u16 *blk_free;			/* Ki pages per pageblock (window) */
	unsigned long blk_base, blk_nr;
	unsigned long outside_tick;

	/* statistics */
	unsigned long ki_hit, ki_hit_pages, ki_miss, ki_edge_avoid;
	unsigned long soft_ki_hit, soft_ki_pages;
	unsigned long ki_miss_order[NR_PAGE_ORDERS];
	unsigned long oracle_tick, oracle_checks, oracle_mismatch;
	unsigned long ki_inconsistent, pool_grows;
	/* #56: Ki free-list operations */
	unsigned long ki_free_ops, ki_free_pages;
	unsigned long ki_merge_left, ki_merge_right, ki_merge_both, ki_new_ext;
	unsigned long ki_take_ops, ki_take_pages, ki_take_split, ki_take_end;
	unsigned long ki_absorb_chunks, ki_absorb_pages, ki_eject_pages;
	unsigned long ki_isolate_eject, ki_isolate_absorb, ki_isolate_refused;
	unsigned long ki_takeoff, ki_straddle_free, max_nr_ext;
	unsigned long ki_spill, ki_node_short, stray_buddy, stray_absorbed;
	unsigned long ki_rekey_inplace, ki_rekey_moved;	/* #57 */
	unsigned long shrink_hold_reserved;		/* #57 */
	unsigned long ki_last_resort[MIGRATE_PCPTYPES], ki_last_resort_pages;
	unsigned long expand_reject_pool;
	atomic_long_t strict_alloc_bypass, strict_free_bypass;
	unsigned long expand_sync, expand_async, expand_reject_cost;
	unsigned long expand_reject_type, expand_reject_max, expand_seed;
	unsigned long shrink_slack, shrink_pressure;
	unsigned long evac_calls, evac_pages_before, evac_pages_after;
	unsigned long purify_calls;
	unsigned long evac_ret_ok, evac_ret_busy, evac_ret_other;
	/* updated without zone->lock */
	atomic_long_t loans, loan_pages, loan_fail;
	atomic_long_t unmov_in_pages, unmov_out_pages, unmov_other_zone_pages;
	atomic_long_t movable_in_loan, movable_in_emergency, movable_in_other;
	atomic_long_t movable_in_race;	/* #57: window resized meanwhile */
	atomic_long_t reclaimable_in_pages, compaction_target_refused;
	atomic_long_t movable_in_soft;
	atomic_long_t reclaimable_out_pages;		/* #58 */
	atomic_long_t movable_in_soft_pcp, movable_in_soft_buddy;
	atomic_long_t movable_in_bulk, unmov_fallback_zone_pages;
	unsigned long expand_reject_mt[MIGRATE_TYPES];
	unsigned long highatomic_unreserved, highatomic_edge_refused;
	unsigned long soft_refill_capped, soft_pcp_returned, soft_edge_pick;
	unsigned long worker_guard_refused, regrow_recent;
	unsigned long shrink_hold_miss, shrink_hold_age;
	unsigned long migrated_pages, evac_stopped_early, evac_pages_left;
	unsigned long ki_tiebreak_moved, drains;
	unsigned long outside_polluted_free, outside_live_u_blocks;
	unsigned long seed_cluster_blocks;
	unsigned long merge_barrier, straddle_split;
	unsigned long steal_block_refused, highatomic_refused;
	unsigned long capture_refused;
	unsigned long retype_violation, mirror_drift;
	unsigned long pressure_ticks, worker_ticks;
	/* #57 */
	bool boot_early;		/* set up at memblock hand-over */
	bool init_evac;			/* worker: evacuate the whole window */
	u64 enabled_ns;			/* local_clock() at enable */
	unsigned long init_blocks, init_reserved_pages, init_clusters;
	unsigned long init_uncovered_pages;
	unsigned long init_evac_runs, init_evac_before, init_evac_after;
	unsigned long boot_headroom_blocks;
	/* pages allocated by request migratetype x pageblock migratetype */
	atomic_long_t alloc_mt[2][MIGRATE_PCPTYPES][MIGRATE_TYPES];
	/*
	 * #58 forensics.  [i]: 0 UNMOVABLE, 1 RECLAIMABLE request.
	 * leave: pages a request of the managed zone got elsewhere than Ki,
	 * by source (zone->lock); wmark_skip: pages of requests that skipped
	 * the managed zone at its watermark (with Ki able to fit them:
	 * _kifit); drain_outside: pages placed outside while the outside was
	 * below its min watermark; withheld: movable watermark failures that
	 * would pass if Ki counted, by mark (min, low, high).
	 */
	unsigned long leave[2][MADOKI_V58_LEAVE_NR];
	unsigned long grow_free_pages, grow_movable_pages;
	atomic_long_t wmark_skip[2], wmark_skip_kifit[2], drain_outside[2];
	atomic_long_t withheld[3];
	atomic_long_t loan_skip[MADOKI_V58_LS_NR];
	atomic_long_t loan_fail_wmark, loan_fail_rmqueue;
	/* page cache pages added in the managed zone: [bdev host][inside] */
	atomic_long_t pagecache[2][2];
	/* #58 M1: Ki packs toward the high end (size tree order, carve side) */
	bool pack_right;
	unsigned long pack_resorts;
	/* #58 F4, F5b, M5 */
	unsigned long grow_guard_stops, evac_target_refused;
	atomic_long_t oom_drains, oom_drain_rescues, bdev_movable;
	/* #59 anchor */
	int anchor;			/* MADOKI_V59_ANCHOR_* */
	unsigned long anchor_pfn;	/* the boundary the anchored edge is at */
	unsigned long shrink_hold_anchor, init_reach_blocks;
	/* #60 per-request extension */
	unsigned long x_queue;		/* orders of misses queued for the worker */
	atomic_t x_active;		/* extensions in request context */
	struct task_struct *x_task[MADOKI_V60_SLOTS];	/* ... by whom */
	unsigned long pend[MADOKI_V60_PEND];	/* blocks with movable pages left */
	unsigned int nr_pend;
	bool pend_fresh;		/* added since the last retry */
	unsigned long pend_next;	/* jiffies: next retry, 0: next tick */
	/* zone->lock (extensions add their record's counts when they log it) */
	unsigned long x_runs[MADOKI_V60_X_NR], x_fit[MADOKI_V60_X_NR];
	unsigned long x_blocks[MADOKI_V60_X_NR], x_fail[MADOKI_V60_X_NR];
	unsigned long x_hist[MADOKI_V60_HIST];	/* blocks per extension */
	unsigned long x_waited;		/* Ki fitted after another one */
	unsigned long x_replans, x_lru_drain_all, x_race;
	unsigned long x_stop_noplan, x_stop_cached, x_stop_pool, x_stop_signal;
	unsigned long x_fail_gen, x_fail_order, x_fail_at;	/* last no-plan */
	unsigned long x_movable, x_migrated, x_migrated_req, x_blocked, x_unmov;
	unsigned long x_blocks_clean, x_blocks_mixed, x_blocks_unmov;
	unsigned long x_claim_try, x_claim_more, x_queued;
	unsigned long x_ns_sum, x_ns_max;	/* request-context extensions */
	unsigned long pend_overflow;
	/* worker only */
	unsigned long x_queue_fit;
	unsigned long pend_retries, pend_cleared, pend_dropped;
	unsigned long pend_left;	/* movable pages left at the last retry */
	/* the allocation hook, lockless */
	atomic_long_t x_nested, x_skip_wmark, x_skip_ctx, x_skip_busy, x_wait_fit;
	/* #61: near-edge fallback (zone->lock) */
	unsigned long near_try, near_hit, near_pages;
	unsigned long near_dist[MADOKI_V60_CLAIM_BLOCKS];	/* blocks out */
	unsigned long near_claim_try, near_claim_hit, near_claim_pages;
	unsigned long near_claim_dist;		/* blocks out, summed */
	/* #61: worker only */
	unsigned long cover_race, cover_reject, cover_pressure;
	unsigned long shrink_hold_table;
	unsigned long outside_table_blocks, outside_table_pages;
	/* #61: late-start cover (profile mutex) */
	unsigned long cover_init_found, cover_init_covered, cover_init_blocks;
	unsigned long cover_init_limit, cover_init_reserved;
	int cover_init_side;		/* 0 high end, 1 low end, -1 none */
	bool building;			/* the enable builds the initial window */
	/* #61: lockless */
	atomic_long_t compact_source_refused, highatomic_zone_refused;
} v54 = { .max_fit = -1, .size_root = RB_ROOT_CACHED, .pack_right = true,
	  .x_fail_order = ULONG_MAX };

/* debugfs knobs */
static u32 madoki_v54_seed_pageblocks = 4;
static u32 madoki_v54_evac_budget = 512;
static u32 madoki_v54_slack_low = 4;
static u32 madoki_v54_slack_high = 16;
static u32 madoki_v54_max_pageblocks = 2048;
static bool madoki_v54_worker_frozen;
static u32 madoki_v54_oracle_every;	/* 0: off; N: check every Nth pick */
/* #55 knobs; 0 restores the #54 behaviour */
static bool madoki_v54_grow_highatomic = true;
static bool madoki_v54_shrink_hysteresis = true;
static u32 madoki_v54_shrink_min_age_ms = 5000;
static u32 madoki_v54_soft_refill_cap = 1;	/* 0: unlimited */
static bool madoki_v54_worker_guard = true;
static bool madoki_v54_ki_tiebreak = true;
static bool madoki_v54_soft_edge = true;
static bool madoki_v54_seed_cluster = true;
static u32 madoki_v54_seed_max = 64;
/* madoki_v54= boot parameter */
#define MADOKI_V54_BOOT_OFF	0
#define MADOKI_V54_BOOT_ON	1	/* core_initcall (#55, #56) */
#define MADOKI_V54_BOOT_EARLY	2	/* memblock hand-over (#57) */
static int madoki_v54_boot;
/* #56 */
static bool madoki_v54_ki_strict = true;	/* unmovable bypasses PCP */
/* #57 */
static bool madoki_v57_timing;			/* Ki operation cycle counts */
static unsigned long madoki_v57_boot_gap_max = ULONG_MAX; /* blocks */
/* #58 */
static int madoki_v58_loan_last = -1;		/* MADOKI_V58_LS_* */
static bool madoki_v58_memavail = true;		/* F2: MemAvailable hold-back */
static bool madoki_v58_pack_anchor = true;	/* M1: pack toward the anchor */
static bool madoki_v58_steer_reclaimable = true; /* M6 (user decision) */
static bool madoki_v58_highatomic_ki_first = true; /* M7 */
static u32 madoki_v58_soft_open_mark;		/* M2: 0 low, 1 min watermark */
/*
 * #58 fixes decided by the observation round (0: #57).  oom_drain is on:
 * in 33 of 43 Madorki debug kills (and in the upstream control) a zone
 * would have met min with its per-cpu pages.  No kill showed a worker
 * swing (grow_guard) or a reserve that kept soft-open shut (reserve_cap).
 */
static bool madoki_v58_oom_drain = true;	/* F5b */
static bool madoki_v58_grow_guard;		/* F4 */
static u32 madoki_v58_reserve_cap;		/* F6: pages, 0 = no cap */
static bool madoki_v58_bdev_movable = true;	/* M5 */
/* #59 */
static bool madoki_v59_anchor_hold = true;
static bool madoki_v59_oom_loan = true;		/* 0: no loan (controls) */
/* #61; near_reach=0 near_claim_reach=0 cover=0 cover_init_pct=0
 * highatomic_reserve=1 compact_skip_window=0 restore #60 */
static u32 madoki_v61_near_reach = MADOKI_V60_CLAIM_BLOCKS;
static u32 madoki_v61_near_claim_reach = 32;
static bool madoki_v61_cover = true;
static u32 madoki_v61_cover_init_pct = 25;
static bool madoki_v61_highatomic_reserve;
static bool madoki_v61_compact_skip = true;
static DEFINE_MUTEX(madoki_v54_profile_mutex);

#define MADOKI_V54_KICK_MISS		0
#define MADOKI_V54_KICK_PRESSURE	1
#define MADOKI_V54_KICK_QUEUED		2
#define MADOKI_V54_KICK_DRAIN		3

static bool madoki_v54_is_active(void)
{
	return READ_ONCE(v54.active);
}

/* #60: whether current is extending the window for its own request. */
static bool madoki_v60_extending(void)
{
	int i;

	if (!atomic_read(&v54.x_active) || !in_task())
		return false;
	for (i = 0; i < MADOKI_V60_SLOTS; i++)
		if (READ_ONCE(v54.x_task[i]) == current)
			return true;
	return false;
}

/*
 * True in the v54 worker, or (#60) in a task extending the window for its
 * request: their migrations must not be served from the window.
 */
static bool madoki_v54_worker_context(void)
{
	return READ_ONCE(madoki_v54_worker_guard) && v54.wq && in_task() &&
	       (current_work() == &v54.work.work || madoki_v60_extending());
}

/* Free window memory kept for unmovable demand even under pressure. */
static unsigned long madoki_v54_reserve(void)
{
	unsigned long peak = READ_ONCE(v54.demand_peak);
	u32 cap = READ_ONCE(madoki_v58_reserve_cap);

	/* #58 F6: a burst's peak may not hold more than reserve_cap back */
	if (cap && peak > cap)
		peak = cap;
	return ((unsigned long)READ_ONCE(madoki_v54_slack_low) <<
		pageblock_order) + peak;
}

/*
 * Soft isolation: once the outside drops below its low watermark (#58 M2:
 * or, with soft_open_mark=1, below min), the window's free memory above
 * the reserve is usable by movable requests (counted).  The window stays
 * closed while the outside can cope.
 */
static bool madoki_v54_soft_open(void)
{
	struct zone *zone = v54.zone;
	long nr_free, outside;

	if (!READ_ONCE(v54.active))
		return false;
	nr_free = READ_ONCE(v54.nr_free);
	if (nr_free <= (long)madoki_v54_reserve())
		return false;
	outside = zone_page_state(zone, NR_FREE_PAGES) - nr_free;
	return outside < (long)(READ_ONCE(madoki_v58_soft_open_mark) ?
				min_wmark_pages(zone) : low_wmark_pages(zone));
}

/*
 * #58 F2: MemAvailable (si_mem_available) counts every free page, but user
 * memory is movable and cannot use Ki: while the window is closed none of
 * it, while soft-open only what exceeds the reserve.  What user memory can
 * get once the outside runs low is Ki above the reserve, so the reserve
 * (at most Ki) is the part that is never available to it.
 */
unsigned long madoki_v58_memavail_holdback(void)
{
	if (!READ_ONCE(madoki_v58_memavail) || !READ_ONCE(v54.active))
		return 0;
	return min(READ_ONCE(v54.nr_free), madoki_v54_reserve());
}

static inline bool madoki_v54_tracking(struct zone *zone)
{
	return READ_ONCE(v54.active) && zone == v54.zone;
}

/* Lockless test; exact under zone->lock. */
static inline bool madoki_v54_in_window(unsigned long pfn)
{
	return pfn >= READ_ONCE(v54.win_start) && pfn < READ_ONCE(v54.win_end);
}

bool madoki_v54_pfn_in_window(struct zone *zone, unsigned long pfn)
{
	return madoki_v54_tracking(zone) && madoki_v54_in_window(pfn);
}

/*
 * Lockless window tests for the legacy exclusion paths.  The bounds only
 * change under zone->lock (WRITE_ONCE); a racing reader sees the old or
 * the new window, which the exclusion tolerates (placement accounting
 * still counts any page that lands inside).  Returns false when #54 is
 * not tracking this zone, so callers fall back to the locked mirror.
 */
static bool madoki_v54_range_overlaps(struct zone *zone, unsigned long pfn,
				      unsigned int order, bool *inside)
{
	if (!madoki_v54_tracking(zone))
		return false;
	*inside = pfn + (1UL << order) > READ_ONCE(v54.win_start) &&
		  pfn < READ_ONCE(v54.win_end);
	return true;
}

static bool madoki_v54_bind_window(struct madoki_fix1_request_ctx *ctx,
				   struct zone *zone,
				   unsigned long *window_pages)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long start, end;

	if (!madoki_v54_tracking(zone))
		return false;
	start = READ_ONCE(v54.win_start);
	end = READ_ONCE(v54.win_end);
	if (end > start) {
		ctx->window_left_start = (start - mz->base_pfn) >> pageblock_order;
		ctx->window_right_start = ((end - mz->base_pfn) >>
					   pageblock_order) - 1;
		*window_pages = end - start;
		if (ctx->causal_target)
			ctx->causal_sample_valid = true;
	}
	ctx->window_generation_start = READ_ONCE(v54.gen);
	return true;
}

/* Compaction must not pick migration targets inside the window. */
bool madoki_v54_compaction_target_refused(struct zone *zone, unsigned long pfn)
{
	if (!madoki_v54_pfn_in_window(zone, pfn))
		return false;
	atomic_long_inc(&v54.compaction_target_refused);
	return true;
}

/*
 * #61: nor take its sources there.  A window block cannot become a free
 * huge page, and the worker evacuates the window's movable pages itself.
 */
bool madoki_v61_compaction_source_refused(struct zone *zone, unsigned long pfn)
{
	if (!READ_ONCE(madoki_v61_compact_skip) ||
	    !madoki_v54_pfn_in_window(zone, pfn))
		return false;
	atomic_long_inc(&v54.compact_source_refused);
	return true;
}

static struct page *
get_page_from_freelist(gfp_t gfp_mask, unsigned int order, int alloc_flags,
		       const struct alloc_context *ac);

/* ------------------------------------------------------------------ */
/* Ki node pool                                                         */

static struct madoki_v54_ext *madoki_v54_node_alloc(void)
{
	struct madoki_v54_ext *x = v54.free_nodes;

	if (!x)
		return NULL;
	v54.free_nodes = x->next_free;
	v54.pool_free--;
	v54.nr_ext++;
	RB_CLEAR_NODE(&x->size_rb);
	return x;
}

static void madoki_v54_node_free(struct madoki_v54_ext *x)
{
	x->next_free = v54.free_nodes;
	v54.free_nodes = x;
	v54.pool_free++;
	v54.nr_ext--;
}

static struct madoki_v54_pool_chunk *madoki_v54_chunk_alloc(unsigned long nr)
{
	struct madoki_v54_pool_chunk *c;

	c = kvzalloc(struct_size(c, nodes, nr), GFP_KERNEL | __GFP_NOWARN);
	if (c)
		c->nr = nr;
	return c;
}

/* Link a new chunk into the pool; caller holds zone->lock. */
static void madoki_v54_chunk_link_locked(struct madoki_v54_pool_chunk *c)
{
	unsigned long i;

	c->next = v54.chunks;
	v54.chunks = c;
	v54.pool_total += c->nr;
	for (i = 0; i < c->nr; i++) {
		c->nodes[i].next_free = v54.free_nodes;
		v54.free_nodes = &c->nodes[i];
	}
	v54.pool_free += c->nr;
}

/*
 * Only when inactive and Ki is empty: no hook can reach the pool.  Boot
 * chunks (memblock memory) are kept and rejoin the empty pool.
 */
static void madoki_v54_pool_destroy(void)
{
	struct madoki_v54_pool_chunk *c, *next, *keep = NULL;

	for (c = v54.chunks; c; c = next) {
		next = c->next;
		if (c->boot) {
			c->next = keep;
			keep = c;
		} else {
			kvfree(c);
		}
	}
	v54.chunks = NULL;
	v54.free_nodes = NULL;
	v54.pool_total = v54.pool_free = v54.nr_ext = 0;
	v54.size_root = RB_ROOT_CACHED;
	WRITE_ONCE(v54.max_fit, -1);
	for (c = keep; c; c = next) {
		next = c->next;
		madoki_v54_chunk_link_locked(c);
	}
}

/*
 * Nodes for a window of @blocks pageblocks.  Extents are maximal, so two
 * of them are always separated by at least one page that is not in Ki and
 * a window of n pages never holds more than n / 2 extents -- whatever the
 * allocation pattern, and also in every intermediate state of a Ki
 * operation.  A pool of this size never runs out.
 */
static unsigned long madoki_v54_pool_need(unsigned long blocks)
{
	return blocks * (pageblock_nr_pages / 2) + 1;
}

static bool madoki_v54_pool_covers(unsigned long blocks)
{
	return v54.pool_total >= madoki_v54_pool_need(blocks);
}

/*
 * Grow the node pool to cover a window of @blocks pageblocks.  Process
 * context, zone->lock not held.  Returns whether the pool covers it.
 */
static bool madoki_v54_pool_ensure(struct zone *zone, unsigned long blocks)
{
	unsigned long need = madoki_v54_pool_need(blocks), have, flags;
	struct madoki_v54_pool_chunk *c;

	have = READ_ONCE(v54.pool_total);
	if (have >= need)
		return true;
	c = madoki_v54_chunk_alloc(max_t(unsigned long, need - have,
					 MADOKI_V54_POOL_MIN));
	if (!c)
		return false;
	spin_lock_irqsave(&zone->lock, flags);
	madoki_v54_chunk_link_locked(c);
	v54.pool_grows++;
	have = v54.pool_total;
	spin_unlock_irqrestore(&zone->lock, flags);
	return have >= need;
}

/* ------------------------------------------------------------------ */
/* Ki: head bitmap                                                      */

/* Lay the levels of @h out in @mem (@h->total_words words, zeroed). */
static void madoki_v57_hmap_setup(struct madoki_v57_hmap *h,
				  unsigned long *mem)
{
	int l;

	for (l = 0; l < h->levels; l++) {
		h->lvl[l] = mem;
		mem += h->words[l];
	}
}

/* Level sizes for @nbits bits; returns the words of all levels. */
static unsigned long madoki_v57_hmap_size(struct madoki_v57_hmap *h,
					  unsigned long base,
					  unsigned long nbits)
{
	unsigned long n = nbits;
	int l = 0;

	memset(h, 0, sizeof(*h));
	h->base = base;
	h->nbits = nbits;
	do {
		n = DIV_ROUND_UP(n, BITS_PER_LONG);
		h->words[l] = n;
		h->total_words += n;
		l++;
	} while (n > 1 && l < MADOKI_V57_HMAP_LEVELS);
	h->levels = l;
	return h->total_words;
}

static void madoki_v57_hmap_set(struct madoki_v57_hmap *h, unsigned long i)
{
	int l;

	for (l = 0; l < h->levels; l++) {
		unsigned long *w = &h->lvl[l][i / BITS_PER_LONG];
		bool was = *w;

		*w |= BIT(i % BITS_PER_LONG);
		if (was)
			break;
		i /= BITS_PER_LONG;
	}
}

static void madoki_v57_hmap_clear(struct madoki_v57_hmap *h, unsigned long i)
{
	int l;

	for (l = 0; l < h->levels; l++) {
		unsigned long *w = &h->lvl[l][i / BITS_PER_LONG];

		*w &= ~BIT(i % BITS_PER_LONG);
		if (*w)
			break;
		i /= BITS_PER_LONG;
	}
}

/*
 * Move a set bit from @from to the clear bit @to.  Within one word the word
 * stays non-zero and the levels above are unchanged: an extent's head that
 * moves by a few pages (allocation at its start, a free right before it)
 * costs one word.
 */
static void madoki_v57_hmap_move(struct madoki_v57_hmap *h, unsigned long from,
				 unsigned long to)
{
	if (from / BITS_PER_LONG == to / BITS_PER_LONG) {
		h->lvl[0][from / BITS_PER_LONG] ^= BIT(from % BITS_PER_LONG) |
						   BIT(to % BITS_PER_LONG);
		return;
	}
	madoki_v57_hmap_clear(h, from);
	madoki_v57_hmap_set(h, to);
}

/* Largest set bit <= i, or ULONG_MAX. */
static unsigned long madoki_v57_hmap_pred(struct madoki_v57_hmap *h,
					  unsigned long i)
{
	int l;

	if (!h->nbits)
		return ULONG_MAX;
	if (i >= h->nbits)
		i = h->nbits - 1;
	for (l = 0; l < h->levels; l++) {
		unsigned int b = i % BITS_PER_LONG;
		unsigned long w = h->lvl[l][i / BITS_PER_LONG];

		if (b < BITS_PER_LONG - 1)
			w &= BIT(b + 1) - 1;
		if (w) {
			i = (i - b) + __fls(w);
			while (l-- > 0)
				i = i * BITS_PER_LONG + __fls(h->lvl[l][i]);
			return i;
		}
		if (i < BITS_PER_LONG)
			return ULONG_MAX;
		i = i / BITS_PER_LONG - 1;
	}
	return ULONG_MAX;
}

/* Smallest set bit >= i, or ULONG_MAX. */
static unsigned long madoki_v57_hmap_succ(struct madoki_v57_hmap *h,
					  unsigned long i)
{
	int l;

	for (l = 0; l < h->levels; l++) {
		unsigned long wi = i / BITS_PER_LONG, w;

		if (wi >= h->words[l])
			return ULONG_MAX;
		w = h->lvl[l][wi] & (~0UL << (i % BITS_PER_LONG));
		if (w) {
			i = wi * BITS_PER_LONG + __ffs(w);
			while (l-- > 0)
				i = i * BITS_PER_LONG + __ffs(h->lvl[l][i]);
			return i;
		}
		i = wi + 1;
	}
	return ULONG_MAX;
}

/* ------------------------------------------------------------------ */
/* Ki: size tree and boundary tags                                      */

/* Largest k such that an aligned 2^k block lies inside [start, start+len). */
static u8 madoki_v54_fit(unsigned long start, unsigned long len)
{
	unsigned long end = start + len;
	int k;

	for (k = min_t(int, MAX_PAGE_ORDER, ilog2(len)); k > 0; k--)
		if (ALIGN(start, 1UL << k) + (1UL << k) <= end)
			return k;
	return 0;
}

#define MADOKI_V54_EXT_FIT(x) ((x)->fit)
RB_DECLARE_CALLBACKS_MAX(static, madoki_v54_size_cb, struct madoki_v54_ext,
			 size_rb, u8, sub_fit, MADOKI_V54_EXT_FIT)

/*
 * Order of equal-length extents in the size tree: lowest start first, or
 * (#58 M1, pack_right) highest start first, so best fit packs toward the
 * window's anchored high end.
 */
static inline bool madoki_v58_tie_before(unsigned long a, unsigned long b)
{
	return v54.pack_right ? a > b : a < b;
}

static inline bool madoki_v57_size_less(const struct madoki_v54_ext *a,
					const struct madoki_v54_ext *b)
{
	return a->len < b->len ||
	       (a->len == b->len && madoki_v58_tie_before(a->start, b->start));
}

static void madoki_v54_size_insert(struct madoki_v54_ext *x)
{
	struct rb_node **link = &v54.size_root.rb_root.rb_node, *parent = NULL;
	bool leftmost = true;

	x->fit = madoki_v54_fit(x->start, x->len);
	x->sub_fit = x->fit;
	while (*link) {
		struct madoki_v54_ext *p;

		parent = *link;
		p = rb_entry(parent, struct madoki_v54_ext, size_rb);
		if (p->sub_fit < x->fit)
			p->sub_fit = x->fit;
		if (madoki_v57_size_less(x, p)) {
			link = &parent->rb_left;
		} else {
			link = &parent->rb_right;
			leftmost = false;
		}
	}
	rb_link_node(&x->size_rb, parent, link);
	rb_insert_augmented_cached(&x->size_rb, &v54.size_root, leftmost,
				   &madoki_v54_size_cb);
}

static void madoki_v54_size_erase(struct madoki_v54_ext *x)
{
	rb_erase_augmented_cached(&x->size_rb, &v54.size_root,
				  &madoki_v54_size_cb);
}

/*
 * The start or length of @x (in the size tree) changed.  If it still sorts
 * between its neighbours it keeps its place and only the augmentation is
 * updated -- taking pages from the smallest extent always does -- else it
 * is erased and re-inserted.
 */
static void madoki_v57_size_rekey(struct madoki_v54_ext *x)
{
	struct rb_node *p = NULL, *n = rb_next(&x->size_rb);

	if (v54.size_root.rb_leftmost != &x->size_rb)
		p = rb_prev(&x->size_rb);
	if ((p && madoki_v57_size_less(x, rb_entry(p, struct madoki_v54_ext,
						     size_rb))) ||
	    (n && madoki_v57_size_less(rb_entry(n, struct madoki_v54_ext,
						size_rb), x))) {
		madoki_v54_size_erase(x);
		madoki_v54_size_insert(x);
		v54.ki_rekey_moved++;
		return;
	}
	x->fit = madoki_v54_fit(x->start, x->len);
	madoki_v54_size_cb_propagate(&x->size_rb, NULL);
	v54.ki_rekey_inplace++;
}

/* The extent a head or tail page points to. */
static inline struct madoki_v54_ext *madoki_v57_tag(unsigned long pfn)
{
	return (struct madoki_v54_ext *)page_private(pfn_to_page(pfn));
}

static inline void madoki_v57_set_tag(unsigned long pfn,
				      struct madoki_v54_ext *x)
{
	set_page_private(pfn_to_page(pfn), (unsigned long)x);
}

static inline void madoki_v57_head_set(unsigned long pfn)
{
	madoki_v57_hmap_set(&v54.heads, pfn - v54.heads.base);
}

static inline void madoki_v57_head_clear(unsigned long pfn)
{
	madoki_v57_hmap_clear(&v54.heads, pfn - v54.heads.base);
}

static inline void madoki_v57_head_move(unsigned long from, unsigned long to)
{
	madoki_v57_hmap_move(&v54.heads, from - v54.heads.base,
			     to - v54.heads.base);
}

/* The extent with the greatest start <= pfn, or NULL. */
static struct madoki_v54_ext *madoki_v57_ext_floor(unsigned long pfn)
{
	unsigned long h;

	if (pfn < v54.heads.base)
		return NULL;
	h = madoki_v57_hmap_pred(&v54.heads, pfn - v54.heads.base);
	return h == ULONG_MAX ? NULL : madoki_v57_tag(v54.heads.base + h);
}

/* The extent with the smallest start >= pfn, or NULL. */
static struct madoki_v54_ext *madoki_v57_ext_ceil(unsigned long pfn)
{
	unsigned long h;

	if (pfn < v54.heads.base)
		pfn = v54.heads.base;
	h = madoki_v57_hmap_succ(&v54.heads, pfn - v54.heads.base);
	return h == ULONG_MAX ? NULL : madoki_v57_tag(v54.heads.base + h);
}

/* Address-order walk of all extents. */
#define madoki_v57_for_each_ext(x)					\
	for (x = madoki_v57_ext_ceil(0); x;				\
	     x = madoki_v57_ext_ceil(x->start + max(x->len, 1UL)))

/*
 * The extent holding the Ki page @pfn: the page's own tag when it is a head
 * or a tail, else the nearest head at or below it.  NULL (counted) if the
 * structure disagrees.
 */
static struct madoki_v54_ext *madoki_v57_ext_of(unsigned long pfn)
{
	struct madoki_v54_ext *x;

	if (!PageKi(pfn_to_page(pfn)))
		return NULL;
	x = madoki_v57_tag(pfn);
	if (!x)
		x = madoki_v57_ext_floor(pfn);
	if (!x || pfn < x->start || pfn >= x->start + x->len) {
		v54.ki_inconsistent++;
		return NULL;
	}
	return x;
}

/* Publish the largest order Ki can supply (watermark checks read it). */
static void madoki_v54_ki_note_root(void)
{
	struct rb_node *r = v54.size_root.rb_root.rb_node;

	WRITE_ONCE(v54.max_fit, r ? rb_entry(r, struct madoki_v54_ext,
					     size_rb)->sub_fit : -1);
	if (v54.nr_ext > v54.max_nr_ext)
		v54.max_nr_ext = v54.nr_ext;
}

/*
 * The run [s, s+n), just marked PageKi, joins Ki.  Its neighbour pages
 * decide: page s-1 in Ki is the last page of the extent ending at s, page
 * s+n in Ki the first page of the one starting at s+n; the run merges with
 * them, so extents stay maximal.  @l and @r are those extents (looked up
 * by the caller before marking), a new extent takes a node the caller
 * made sure of.
 */
static void madoki_v57_ext_join(unsigned long s, unsigned long n,
				struct madoki_v54_ext *l,
				struct madoki_v54_ext *r)
{
	unsigned long e = s + n;
	struct madoki_v54_ext *x;

	if (l && r) {
		madoki_v54_size_erase(r);
		madoki_v57_head_clear(e);
		if (l->len > 1)			/* old tail, now inside */
			madoki_v57_set_tag(s - 1, NULL);
		if (r->len > 1)			/* old head, now inside */
			madoki_v57_set_tag(e, NULL);
		l->len += n + r->len;
		madoki_v57_set_tag(l->start + l->len - 1, l);
		madoki_v57_size_rekey(l);
		madoki_v54_node_free(r);
		v54.ki_merge_both++;
	} else if (l) {
		if (l->len > 1)
			madoki_v57_set_tag(s - 1, NULL);
		l->len += n;
		madoki_v57_set_tag(e - 1, l);
		madoki_v57_size_rekey(l);
		v54.ki_merge_left++;
	} else if (r) {
		madoki_v57_head_move(e, s);
		if (r->len > 1)
			madoki_v57_set_tag(e, NULL);
		r->start = s;
		r->len += n;
		madoki_v57_set_tag(s, r);
		madoki_v57_size_rekey(r);
		v54.ki_merge_right++;
	} else {
		x = madoki_v54_node_alloc();
		x->start = s;
		x->len = n;
		madoki_v57_head_set(s);
		madoki_v57_set_tag(s, x);
		madoki_v57_set_tag(e - 1, x);
		madoki_v54_size_insert(x);
		v54.ki_new_ext++;
	}
	madoki_v54_ki_note_root();
}

/*
 * Take [s, s+n) out of the extent @x holding it (the caller unmarks the
 * pages).  -ENOMEM: splitting @x in two needs a node and the pool is
 * empty (nothing changes).
 */
static int madoki_v57_ext_cut(struct madoki_v54_ext *x, unsigned long s,
			      unsigned long n)
{
	unsigned long end = x->start + x->len, e = s + n;
	struct madoki_v54_ext *y;

	if (!n || s < x->start || e > end) {
		v54.ki_inconsistent++;
		return -ENOENT;
	}
	if (x->start == s && end == e) {
		madoki_v54_size_erase(x);
		madoki_v57_head_clear(s);
		madoki_v54_node_free(x);
	} else if (x->start == s) {
		madoki_v57_head_move(s, e);
		x->start = e;
		x->len = end - e;
		madoki_v57_set_tag(e, x);
		madoki_v57_size_rekey(x);
	} else if (end == e) {
		x->len = s - x->start;
		madoki_v57_set_tag(s - 1, x);
		madoki_v57_size_rekey(x);
	} else {
		y = madoki_v54_node_alloc();
		if (!y) {
			v54.ki_node_short++;
			return -ENOMEM;
		}
		x->len = s - x->start;
		madoki_v57_set_tag(s - 1, x);
		madoki_v57_size_rekey(x);
		y->start = e;
		y->len = end - e;
		madoki_v57_head_set(e);
		madoki_v57_set_tag(e, y);
		madoki_v57_set_tag(end - 1, y);
		madoki_v54_size_insert(y);
	}
	madoki_v54_ki_note_root();
	return 0;
}

/* Best fit: smallest extent that can supply an aligned 2^order block. */
static struct madoki_v54_ext *madoki_v54_ki_best(unsigned int order)
{
	struct rb_node *n = v54.size_root.rb_root.rb_node;

	if (!n || rb_entry(n, struct madoki_v54_ext, size_rb)->sub_fit < order)
		return NULL;
	if (!order)			/* every extent fits: the smallest */
		return rb_entry(rb_first_cached(&v54.size_root),
				struct madoki_v54_ext, size_rb);
	while (n) {
		struct madoki_v54_ext *e = rb_entry(n, struct madoki_v54_ext,
						    size_rb);
		struct rb_node *l = n->rb_left;

		if (l && rb_entry(l, struct madoki_v54_ext, size_rb)->sub_fit >=
			 order) {
			n = l;
			continue;
		}
		if (e->fit >= order)
			return e;
		n = n->rb_right;
	}
	return NULL;
}

/* ------------------------------------------------------------------ */
/* Ki operation cost (debugfs ki_timing, ki_tstat)                      */

#define MADOKI_V57_T_FREE	0	/* a free into Ki (merge) */
#define MADOKI_V57_T_TAKE	1	/* a best-fit allocation from Ki */
#define MADOKI_V57_T_FREE0	2	/* the order-0 ones of each */
#define MADOKI_V57_T_TAKE0	3
#define MADOKI_V57_T_NR		4
#define MADOKI_V57_T_BUCKETS	128	/* 4 per octave of TSC cycles */

static struct madoki_v57_tstat {
	unsigned long n, sum;
	unsigned long hist[MADOKI_V57_T_BUCKETS];
} madoki_v57_tstat[MADOKI_V57_T_NR];

static inline u64 madoki_v57_t0(void)
{
	return READ_ONCE(madoki_v57_timing) ? get_cycles() : 0;
}

static inline void madoki_v57_tadd(int op, u64 c)
{
	struct madoki_v57_tstat *t = &madoki_v57_tstat[op];
	unsigned int b, k;

	if (c < 4) {
		b = c;
	} else {
		k = ilog2(c);
		b = 4 * (k - 1) + ((c >> (k - 2)) & 3);
	}
	t->n++;
	t->sum += c;
	t->hist[min_t(unsigned int, b, MADOKI_V57_T_BUCKETS - 1)]++;
}

/*
 * zone->lock held: the counters need no other protection.  Order-0
 * operations are also counted apart: they touch one page, so their cost
 * is mostly the free-list structure itself.
 */
static inline void madoki_v57_t1(int op, u64 t0, unsigned int order)
{
	u64 c;

	if (!t0)
		return;
	c = get_cycles() - t0;
	madoki_v57_tadd(op, c);
	if (!order)
		madoki_v57_tadd(op + MADOKI_V57_T_FREE0, c);
}

/* ------------------------------------------------------------------ */
/* Ki pages (zone->lock held)                                           */

/* [pfn, pfn + nr) joins (@add) or leaves Ki's free count. */
static void madoki_v54_ki_account(struct zone *zone, unsigned long pfn,
				  unsigned long nr, bool add)
{
	unsigned long p = pfn, e = pfn + nr;

	if (v54.blk_free) {
		while (p < e) {
			unsigned long idx = (p - v54.blk_base) >> pageblock_order;
			unsigned long k = min(e, ALIGN(p + 1, pageblock_nr_pages)) - p;

			if (idx < v54.blk_nr)
				v54.blk_free[idx] += add ? k : -k;
			p += k;
		}
	}
	WRITE_ONCE(v54.nr_free, add ? v54.nr_free + nr : v54.nr_free - nr);
	account_freepages(zone, add ? (int)nr : -(int)nr, MIGRATE_UNMOVABLE);
}

/*
 * The free range [s, s+n) enters Ki: its pages become PageKi (private 0)
 * and the run joins its neighbours.  -EEXIST: a page already is in Ki (a
 * double free; nothing changes); -ENOMEM: a new extent needs a node and
 * the pool is empty.
 */
static int madoki_v54_ki_put_range(struct zone *zone, unsigned long s,
				   unsigned long n)
{
	struct madoki_v54_ext *l = NULL, *r = NULL;
	unsigned long e = s + n, i;

	if (s > v54.win_start && PageKi(pfn_to_page(s - 1))) {
		l = madoki_v57_tag(s - 1);
		if (!l || l->start + l->len != s) {
			v54.ki_inconsistent++;
			return -EEXIST;
		}
	}
	if (e < v54.win_end && PageKi(pfn_to_page(e))) {
		r = madoki_v57_tag(e);
		if (!r || r->start != e) {
			v54.ki_inconsistent++;
			return -EEXIST;
		}
	}
	if (!l && !r && !v54.free_nodes) {
		v54.ki_node_short++;
		return -ENOMEM;
	}
	for (i = 0; i < n; i++) {
		struct page *page = pfn_to_page(s + i);

		if (unlikely(PageKi(page))) {
			while (i--)
				__ClearPageKi(pfn_to_page(s + i));
			v54.ki_inconsistent++;
			return -EEXIST;
		}
		__SetPageKi(page);
		set_page_private(page, 0);
	}
	madoki_v57_ext_join(s, n, l, r);
	madoki_v54_ki_account(zone, s, n, true);
	return 0;
}

/* [pfn, pfn + nr), inside the extent @x, leaves Ki (unmarked, uncounted). */
static int madoki_v54_ki_cut(struct zone *zone, struct madoki_v54_ext *x,
			     unsigned long pfn, unsigned long nr)
{
	unsigned long i;
	int ret = madoki_v57_ext_cut(x, pfn, nr);

	if (ret)
		return ret;
	for (i = 0; i < nr; i++) {
		struct page *page = pfn_to_page(pfn + i);

		__ClearPageKi(page);
		set_page_private(page, 0);
	}
	madoki_v54_ki_account(zone, pfn, nr, false);
	return 0;
}

/*
 * Hand the free range [s, e) -- out of Ki, inside one pageblock -- to the
 * buddy lists as @migratetype.  The block must already be outside the
 * window or isolated, so __free_one_page() does not send it back to Ki.
 */
static void madoki_v54_buddy_free_range(struct zone *zone, unsigned long s,
					unsigned long e, int migratetype)
{
	while (s < e) {
		unsigned int order = s ? min_t(unsigned int, __ffs(s),
					       pageblock_order) : pageblock_order;

		while (s + (1UL << order) > e)
			order--;
		__free_one_page(pfn_to_page(s), s, zone, order, migratetype,
				FPI_NONE);
		s += 1UL << order;
	}
}

/* Cutting [s, e) out of Ki needs a node only inside one longer extent. */
static bool madoki_v54_ki_can_cut(unsigned long s, unsigned long e)
{
	struct madoki_v54_ext *x = madoki_v57_ext_of(s);

	return !(x && x->start < s && x->start + x->len > e) || v54.free_nodes;
}

/*
 * Move every Ki page of the pageblock range [s, e) to the buddy lists as
 * @migratetype (the caller took the range out of the window or isolated
 * it).  Without the node a middle cut needs, nothing changes and false is
 * returned.
 */
static bool madoki_v54_ki_eject_range(struct zone *zone, unsigned long s,
				      unsigned long e, int migratetype)
{
	struct madoki_v54_ext *x;

	if (!madoki_v54_ki_can_cut(s, e)) {
		v54.ki_node_short++;
		return false;
	}
	for (;;) {
		unsigned long a, b;

		x = madoki_v57_ext_floor(e - 1);
		if (!x || x->start + x->len <= s)
			break;
		a = max(x->start, s);
		b = min(x->start + x->len, e);
		if (madoki_v54_ki_cut(zone, x, a, b - a))
			break;		/* counted as inconsistent */
		madoki_v54_buddy_free_range(zone, a, b, migratetype);
		v54.ki_eject_pages += b - a;
	}
	return true;
}

/*
 * Move the buddy chunks of the window block at @start (not isolated) to
 * Ki: a growing window takes its new block's free memory.
 */
static void madoki_v54_ki_absorb_block_locked(struct zone *zone,
					      unsigned long start)
{
	unsigned long pfn = start, end = start + pageblock_nr_pages;

	while (pfn < end) {
		struct page *page = pfn_to_page(pfn);
		unsigned int order;
		int mt;

		if (!PageBuddy(page)) {
			pfn++;
			continue;
		}
		order = buddy_order(page);
		mt = get_pfnblock_migratetype(page, pfn);
		del_page_from_free_list(page, zone, order, mt);
		if (madoki_v54_ki_put_range(zone, pfn, 1UL << order)) {
			/* no node (the pool bound rules it out): stay buddy */
			v54.ki_spill++;
			__add_to_free_list(page, zone, order, mt, false);
			set_buddy_order(page, order);
			account_freepages(zone, 1 << order, mt);
		} else {
			v54.ki_absorb_chunks++;
			v54.ki_absorb_pages += 1UL << order;
		}
		pfn += 1UL << order;
	}
}

/*
 * __free_one_page(): a page freed inside the window joins Ki instead of the
 * buddy lists (no buddy pairing inside the window: the boundary tags merge
 * it with the free runs on either side).  Returns true when Ki took the
 * pages.  An isolated block keeps buddy semantics.
 */
static bool madoki_v54_ki_free(struct zone *zone, struct page *page,
			       unsigned long pfn, unsigned int order,
			       int migratetype, fpi_t fpi_flags)
{
	unsigned long nr = 1UL << order, end = pfn + nr, p;
	u64 t0;
	int ret;

	if (!madoki_v54_tracking(zone) || is_migrate_isolate(migratetype) ||
	    end <= v54.win_start || pfn >= v54.win_end)
		return false;
	if (unlikely(pfn < v54.win_start || end > v54.win_end)) {
		/*
		 * Only a putback above pageblock order (page reporting,
		 * unisolation) can cross an edge: free it per pageblock.
		 */
		v54.ki_straddle_free++;
		for (p = pfn; p < end; p += pageblock_nr_pages) {
			struct page *pp = pfn_to_page(p);

			__free_one_page(pp, p, zone, pageblock_order,
					get_pfnblock_migratetype(pp, p),
					fpi_flags);
		}
		return true;
	}
	t0 = madoki_v57_t0();
	ret = madoki_v54_ki_put_range(zone, pfn, nr);
	madoki_v57_t1(MADOKI_V57_T_FREE, t0, order);
	if (!ret) {
		v54.ki_free_ops++;
		v54.ki_free_pages += nr;
		return true;
	}
	if (ret == -EEXIST)
		return true;	/* double free: never hand the pages out twice */
	v54.ki_spill++;		/* no node: keep them on the buddy lists */
	return false;
}

/* ------------------------------------------------------------------ */
/* Buddy-list hooks (zone->lock held)                                    */

/* A non-isolated buddy chunk added inside the window: a spill or a bug. */
static void madoki_v54_note_add(struct zone *zone, struct page *page,
				unsigned int order, int migratetype)
{
	unsigned long pfn;

	if (!madoki_v54_tracking(zone) || is_migrate_isolate(migratetype))
		return;
	pfn = page_to_pfn(page);
	if (pfn + (1UL << order) <= v54.win_start || pfn >= v54.win_end)
		return;
	if (!v54.stray_buddy++) {
		/* never expected: say where it came from */
		pr_warn("madoki_v54: stray buddy chunk pfn %lu order %u mt %d window [%lu,%lu) disabling %d\n",
			pfn, order, migratetype, v54.win_start, v54.win_end,
			READ_ONCE(v54.disabling));
		dump_stack();
	}
	v54.stray_pending = true;
}

/* Stop a merge whose two halves lie on different sides of a window edge. */
static bool madoki_v54_merge_barrier(struct zone *zone, unsigned long pfn,
				     unsigned long buddy_pfn)
{
	if (!madoki_v54_tracking(zone) ||
	    madoki_v54_in_window(pfn) == madoki_v54_in_window(buddy_pfn))
		return false;
	v54.merge_barrier++;
	return true;
}

/* Window blocks may only change type through v54 itself or isolation. */
static void madoki_v54_note_retype(struct page *page, int new_mt)
{
	if (!READ_ONCE(v54.active) || v54.retype_authorized ||
	    page_zone(page) != v54.zone ||
	    !madoki_v54_in_window(page_to_pfn(page)) ||
	    new_mt == MIGRATE_UNMOVABLE || is_migrate_isolate(new_mt))
		return;
	v54.retype_violation++;
}

/* ------------------------------------------------------------------ */
/* Resize events (#57, debugfs resize_log)                             */

#define MADOKI_V57_EV_INIT		0	/* boot window (blocks) */
#define MADOKI_V57_EV_SEED		1	/* enable: seed and its extension */
#define MADOKI_V57_EV_SYNC		2	/* grown on an unmovable miss */
#define MADOKI_V57_EV_ASYNC		3	/* grown by the worker */
#define MADOKI_V57_EV_SHRINK_SLACK	4	/* released: slack */
#define MADOKI_V57_EV_SHRINK_PRESSURE	5	/* released: outside pressure */
#define MADOKI_V57_EV_DISABLE		6	/* released: profile off */
#define MADOKI_V57_EV_MARK		7	/* boot milestone */
#define MADOKI_V57_EV_NR		8
#define MADOKI_V57_RLOG			8192

static const char * const madoki_v57_ev_name[MADOKI_V57_EV_NR] = {
	"init", "seed", "sync", "async", "shrink_slack", "shrink_pressure",
	"disable", "mark",
};

static struct madoki_v57_rev {
	u64 ns;				/* local_clock() */
	u32 blk;			/* block index in the zone */
	u16 win_blocks;			/* window size after the event */
	u8 type;
	u8 side;			/* 0: right edge, 1: left edge */
} madoki_v57_rlog[MADOKI_V57_RLOG];
static unsigned long madoki_v57_rlog_n;		/* events ever logged */
static unsigned long madoki_v57_ev_count[MADOKI_V57_EV_NR];

/* zone->lock held (or the single-threaded boot). */
static void madoki_v57_log(int type, unsigned long pfn, int side)
{
	struct madoki_v57_rev *ev = &madoki_v57_rlog[madoki_v57_rlog_n++ %
						     MADOKI_V57_RLOG];
	unsigned long wb = v54.win_end > v54.win_start ?
			   (v54.win_end - v54.win_start) >> pageblock_order : 0;

	ev->ns = local_clock();
	ev->blk = (pfn - v54.blk_base) >> pageblock_order;
	ev->win_blocks = min_t(unsigned long, wb, U16_MAX);
	ev->type = type;
	ev->side = side;
	madoki_v57_ev_count[type]++;
}

/* ------------------------------------------------------------------ */
/* Block walks and window bounds                                         */

static bool madoki_v54_block_ok(struct zone *zone, unsigned long start)
{
	unsigned long first = ALIGN(zone->zone_start_pfn, pageblock_nr_pages);
	unsigned long last = ALIGN_DOWN(zone_end_pfn(zone), pageblock_nr_pages);

	/* the head bitmap covers the zone span it was sized for */
	if (v54.heads.nbits &&
	    (start < v54.heads.base ||
	     start + pageblock_nr_pages > v54.heads.base + v54.heads.nbits))
		return false;
	return start >= first && start + pageblock_nr_pages <= last &&
	       pfn_to_online_page(start) &&
	       pfn_to_online_page(start + pageblock_nr_pages - 1);
}

/*
 * #59 anchor.  Side 0 is the right edge (win_end), side 1 the left one
 * (win_start), as in grown_at[].  The anchor is recorded whatever the knob;
 * anchor_hold decides whether it binds.
 */
static inline unsigned long madoki_v59_zone_low(struct zone *zone)
{
	return ALIGN(zone->zone_start_pfn, pageblock_nr_pages);
}

static inline unsigned long madoki_v59_zone_high(struct zone *zone)
{
	return ALIGN_DOWN(zone_end_pfn(zone), pageblock_nr_pages);
}

/* The window may neither grow past nor shrink at this side. */
static inline bool madoki_v59_anchored(int side)
{
	return READ_ONCE(madoki_v59_anchor_hold) &&
	       READ_ONCE(v54.anchor) == (side ? MADOKI_V59_ANCHOR_LOW :
					       MADOKI_V59_ANCHOR_HIGH);
}

/* zone->lock held, right after the initial window is set up. */
static void madoki_v59_anchor_set(struct zone *zone)
{
	int anchor = MADOKI_V59_ANCHOR_NONE;
	unsigned long pfn = 0;

	if (v54.win_start < v54.win_end) {
		if (v54.win_end == madoki_v59_zone_high(zone)) {
			anchor = MADOKI_V59_ANCHOR_HIGH;
			pfn = v54.win_end;
		} else if (v54.win_start == madoki_v59_zone_low(zone)) {
			anchor = MADOKI_V59_ANCHOR_LOW;
			pfn = v54.win_start;
		}
	}
	WRITE_ONCE(v54.anchor, anchor);
	v54.anchor_pfn = pfn;
}

/* Soft-open pages go to the free edge, Ki packs toward the anchor (M1). */
static bool madoki_v59_soft_right(struct zone *zone)
{
	if (READ_ONCE(madoki_v59_anchor_hold) && v54.anchor)
		return v54.anchor == MADOKI_V59_ANCHOR_LOW;
	/* #58: the edge not pinned by the zone boundary */
	return v54.win_end < madoki_v59_zone_high(zone);
}

static bool madoki_v54_block_type_ok(int mt)
{
	return mt == MIGRATE_UNMOVABLE || mt == MIGRATE_MOVABLE ||
	       mt == MIGRATE_RECLAIMABLE;
}

/*
 * Blocks the window may grow into.  A HIGHATOMIC reserve next to the window
 * would otherwise wall it in for as long as the reserve lives (#54 soak:
 * a nearly free reserve at the right edge for the whole hour); with
 * grow_highatomic the reserve is handed back when the window takes it.
 */
static bool madoki_v54_grow_type_ok(int mt)
{
	return madoki_v54_block_type_ok(mt) ||
	       (is_migrate_highatomic(mt) && READ_ONCE(madoki_v54_grow_highatomic));
}

static void madoki_v54_note_reject_mt(int mt)
{
	if (mt >= 0 && mt < MIGRATE_TYPES)
		v54.expand_reject_mt[mt]++;
}

/*
 * Pages of [start, start + pageblock) covered by a free chunk that begins
 * in an earlier block (only orders above pageblock_order can).
 */
static unsigned long madoki_v54_free_from_left(unsigned long start)
{
	int order;

	for (order = pageblock_order + 1; order <= MAX_PAGE_ORDER; order++) {
		unsigned long head = start & ~((1UL << order) - 1);
		struct page *page;

		if (head == start || !pfn_valid(head))
			continue;
		page = pfn_to_page(head);
		if (PageBuddy(page) && buddy_order_unsafe(page) == order)
			return min(head + (1UL << order) - start,
				   pageblock_nr_pages);
	}
	return 0;
}

/*
 * Split a free chunk larger than a pageblock that straddles @edge, so no
 * chunk crosses the window edge.  Only orders above pageblock_order can.
 */
static void madoki_v54_split_straddler_locked(struct zone *zone,
					      unsigned long edge)
{
	int order;

	for (order = pageblock_order + 1; order <= MAX_PAGE_ORDER; order++) {
		unsigned long head = edge & ~((1UL << order) - 1);
		unsigned long pfn;
		struct page *page;
		int mt;

		if (head == edge || !zone_spans_pfn(zone, head) ||
		    !zone_spans_pfn(zone, head + (1UL << order) - 1))
			continue;
		page = pfn_to_page(head);
		if (!PageBuddy(page) || buddy_order(page) != order)
			continue;
		mt = get_pfnblock_migratetype(page, head);
		del_page_from_free_list(page, zone, order, mt);
		for (pfn = head; pfn < head + (1UL << order);
		     pfn += pageblock_nr_pages) {
			struct page *p = pfn_to_page(pfn);
			int pmt = get_pfnblock_migratetype(p, pfn);

			__add_to_free_list(p, zone, pageblock_order, pmt, false);
			set_buddy_order(p, pageblock_order);
			account_freepages(zone, pageblock_nr_pages, pmt);
		}
		v54.straddle_split++;
		return;
	}
}

static void madoki_v54_retype_locked(struct zone *zone, unsigned long start,
				     int new_mt)
{
	struct page *page = pfn_to_page(start);
	int mt = get_pfnblock_migratetype(page, start);

	if (mt == new_mt)
		return;
	if (is_migrate_highatomic(mt) && new_mt == MIGRATE_UNMOVABLE &&
	    READ_ONCE(madoki_v54_grow_highatomic)) {
		/* as unreserve_highatomic_pageblock(), for this block only */
		zone->nr_reserved_highatomic -=
			min_t(unsigned long, pageblock_nr_pages,
			      zone->nr_reserved_highatomic);
		v54.highatomic_unreserved++;
	} else if (!madoki_v54_block_type_ok(mt)) {
		return;
	}
	/* Callers only pass blocks wholly inside the zone, so this succeeds. */
	v54.retype_authorized = true;
	if (move_freepages_block(zone, page, mt, new_mt) < 0)
		v54.retype_violation++;
	v54.retype_authorized = false;
}

/* Publish [win_start, win_end) to the Madoki mirror the allocator checks. */
static void madoki_v54_mirror_store_locked(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	bool empty = v54.win_start >= v54.win_end;
	u32 left = 0, right = 0;
	bool changed;

	if (!empty) {
		left = (v54.win_start - mz->base_pfn) >> pageblock_order;
		right = ((v54.win_end - mz->base_pfn) >> pageblock_order) - 1;
	}
	spin_lock(mz->lock);
	changed = madoki_window_state_changed(mz, empty, left, right);
	__madoki_window_store_locked(mz, empty, left, right);
	if (changed) {
		mz->window_resize_events++;
		madoki_cache_epoch_bump_locked(mz);
		madoki_mark_intervals_dirty_locked(mz);
	}
	spin_unlock(mz->lock);
}

/*
 * Add the pageblock at @start to an adjacent or empty window: Ki takes the
 * block's free buddy chunks.  The caller checked the block type and that
 * the node pool covers the grown window.  @ev: MADOKI_V57_EV_* for the log.
 */
static void madoki_v54_scan_block(unsigned long start,
				  struct madoki_v54_blkscan *b);

static void madoki_v54_grow_locked(struct zone *zone, unsigned long start,
				   int ev)
{
	unsigned long end = start + pageblock_nr_pages;
	bool empty = v54.win_start >= v54.win_end;
	unsigned long absorbed = v54.ki_absorb_pages;
	struct madoki_v54_blkscan b;
	int side = 0;

	/* #58: what the block brings in (free pages leave the movable side) */
	madoki_v54_scan_block(start, &b);
	v54.grow_movable_pages += b.movable;
	madoki_v54_split_straddler_locked(zone, start);
	madoki_v54_split_straddler_locked(zone, end);
	madoki_v54_retype_locked(zone, start, MIGRATE_UNMOVABLE);
	if (empty) {
		WRITE_ONCE(v54.win_start, start);
		WRITE_ONCE(v54.win_end, end);
		v54.grown_at[0] = v54.grown_at[1] = jiffies;
	} else {
		side = start == v54.win_end ? 0 : 1;
		if (side == 0)
			WRITE_ONCE(v54.win_end, end);
		else
			WRITE_ONCE(v54.win_start, start);
		v54.grown_at[side] = jiffies;
		if (start == v54.released_pfn[side] &&
		    time_before(jiffies, v54.released_at[side] + 10 * HZ))
			v54.regrow_recent++;
	}
	madoki_v54_ki_absorb_block_locked(zone, start);
	v54.grow_free_pages += v54.ki_absorb_pages - absorbed;
	v54.gen++;
	madoki_v54_mirror_store_locked(zone);
	madoki_v57_log(ev, start, side);
}

/*
 * Remove the edge pageblock at @start: its Ki pages go back to the buddy
 * lists.  The block returns to the movable side, or keeps its type while
 * the profile is being disabled.  An edge never cuts an extent in two, so
 * this needs no node.  An isolated block (only while disabling) has no Ki
 * pages and stays with its isolation owner.
 */
static void madoki_v54_release_locked(struct zone *zone, unsigned long start,
				      bool disabling, int ev)
{
	unsigned long end = start + pageblock_nr_pages;
	struct page *page = pfn_to_page(start);
	bool isolated = is_migrate_isolate(get_pfnblock_migratetype(page, start));
	int side = start == v54.win_start;

	madoki_v54_split_straddler_locked(zone, start);
	madoki_v54_split_straddler_locked(zone, end);
	if (start == v54.win_start) {
		WRITE_ONCE(v54.win_start, end);
		v54.released_pfn[1] = start;
		v54.released_at[1] = jiffies;
	} else {
		WRITE_ONCE(v54.win_end, start);
		v54.released_pfn[0] = start;
		v54.released_at[0] = jiffies;
	}
	/*
	 * The last block (only while disabling): an empty window has no
	 * position, else [end, end) would still "overlap" a free chunk that
	 * spans end -- e.g. this block merged with its free right buddy.
	 */
	if (v54.win_start >= v54.win_end) {
		WRITE_ONCE(v54.win_start, 0);
		WRITE_ONCE(v54.win_end, 0);
	}
	if (!isolated) {
		if (!disabling)
			madoki_v54_retype_locked(zone, start, MIGRATE_MOVABLE);
		madoki_v54_ki_eject_range(zone, start, end,
					  get_pfnblock_migratetype(page, start));
	}
	v54.gen++;
	madoki_v54_mirror_store_locked(zone);
	madoki_v57_log(ev, start, side);
}

static unsigned long madoki_v54_window_blocks(void)
{
	if (v54.win_start >= v54.win_end)
		return 0;
	return (v54.win_end - v54.win_start) >> pageblock_order;
}

/*
 * Lockless content scan of one pageblock.  Racy by design: it only ranks
 * candidates; commits re-check what correctness needs under zone->lock.
 */
static void madoki_v54_scan_block(unsigned long start,
				  struct madoki_v54_blkscan *b)
{
	unsigned long pfn = start, end = start + pageblock_nr_pages;

	memset(b, 0, sizeof(*b));
	b->free = madoki_v54_free_from_left(start);
	pfn += b->free;
	while (pfn < end) {
		struct page *page = pfn_to_page(pfn);
		struct page *head;

		if (PageKi(page)) {
			b->free++;
			pfn++;
			continue;
		}
		if (PageBuddy(page)) {
			unsigned int order = buddy_order_unsafe(page);
			unsigned long n;

			if (order > MAX_PAGE_ORDER)
				order = 0;
			n = min(1UL << order, end - pfn);
			b->free += n;
			pfn += n;
			continue;
		}
		head = compound_head(page);
		if (PageReserved(page))
			b->reserved++;
		if (!page_ref_count(head) || PageReserved(page) ||
		    PageOffline(page))
			b->other++;
		else if (PageSlab(head) || PageTable(page))
			/*
			 * Before the movable test: a full slab's poisoned
			 * slab_list overlays page->mapping and would look
			 * like a movable_ops page.
			 */
			b->unmovable++;
		else if (PageLRU(head) || PageHuge(head) ||
			 __PageMovable(head))
			b->movable++;
		else
			b->unmovable++;
		pfn++;
	}
}

/* ------------------------------------------------------------------ */
/* Allocation path                                                      */

/*
 * Best-fit oracle (debug knob): a linear scan of all extents for the
 * smallest one that can supply an aligned 2^order block, ties in the size
 * tree's order (lowest start, or highest with #58 pack_right), compared
 * with the augmented-tree answer.  zone->lock held.
 */
static void madoki_v54_oracle_check(unsigned int order)
{
	struct madoki_v54_ext *tree = madoki_v54_ki_best(order), *best = NULL;
	struct madoki_v54_ext *e;

	madoki_v57_for_each_ext(e) {
		if (madoki_v54_fit(e->start, e->len) < order)
			continue;
		if (!best || e->len < best->len ||
		    (e->len == best->len &&
		     madoki_v58_tie_before(e->start, best->start)))
			best = e;
	}
	v54.oracle_checks++;
	if (tree != best)
		v54.oracle_mismatch++;
}

static bool madoki_v54_ext_on_edge(struct madoki_v54_ext *e)
{
	return e->start < v54.win_start + pageblock_nr_pages ||
	       e->start + e->len > v54.win_end - pageblock_nr_pages;
}

static unsigned long madoki_v54_ext_blk_free(struct madoki_v54_ext *e)
{
	unsigned long idx;

	if (!v54.blk_free)
		return 0;
	idx = (e->start - v54.blk_base) >> pageblock_order;
	return idx < v54.blk_nr ? v54.blk_free[idx] : pageblock_nr_pages;
}

/*
 * Soft-open movable pages go next to the edge the shrinker can release, so
 * a soft-filled edge block leaves the window whole once pressure eases.
 * Bounded walk of the extents (head bitmap) inward from that edge.
 */
static struct madoki_v54_ext *madoki_v54_ki_pick_soft(unsigned int order)
{
	bool right = READ_ONCE(v54.soft_right);
	struct madoki_v54_ext *e = right ? madoki_v57_ext_floor(v54.win_end - 1) :
				   madoki_v57_ext_ceil(v54.win_start);
	int steps;

	for (steps = 0; e && steps < 32; steps++) {
		if (e->fit >= order) {
			v54.soft_edge_pick++;
			return e;
		}
		if (right)
			e = e->start > v54.win_start ?
			    madoki_v57_ext_floor(e->start - 1) : NULL;
		else
			e = madoki_v57_ext_ceil(e->start + e->len);
	}
	return madoki_v54_ki_best(order);
}

/*
 * Best fit with two refinements:
 *  - edge avoidance: while the window holds more free memory than it needs
 *    (drain mode), or -- with soft_edge -- while it is soft-open, prefer the
 *    next fitting extent off the two edge blocks so they can empty;
 *  - density tie-break (ki_tiebreak, Illuminator-style packing): among up
 *    to 16 extents of the same best length, take the one in the most
 *    occupied pageblock, so unmovable pages pack instead of spreading.
 * Neither changes the chosen length except edge avoidance, as in #54.
 */
static struct madoki_v54_ext *madoki_v54_ki_pick(unsigned int order, bool soft)
{
	struct madoki_v54_ext *best, *e, *pick;
	bool avoid_edge;
	struct rb_node *n;
	int steps = 0;

	if (soft && READ_ONCE(madoki_v54_soft_edge))
		return madoki_v54_ki_pick_soft(order);
	best = madoki_v54_ki_best(order);
	if (!best)
		return NULL;
	avoid_edge = READ_ONCE(v54.drain) ||
		     (READ_ONCE(madoki_v54_soft_edge) && madoki_v54_soft_open());
	pick = best;
	if (avoid_edge && madoki_v54_ext_on_edge(best)) {
		for (n = rb_next(&best->size_rb); n && steps < 32;
		     n = rb_next(n), steps++) {
			e = rb_entry(n, struct madoki_v54_ext, size_rb);
			if (e->fit >= order && !madoki_v54_ext_on_edge(e)) {
				v54.ki_edge_avoid++;
				pick = e;
				break;
			}
		}
	}
	if (READ_ONCE(madoki_v54_ki_tiebreak) && v54.blk_free) {
		unsigned long pick_free = madoki_v54_ext_blk_free(pick);
		struct madoki_v54_ext *first = pick;

		steps = 0;
		for (n = rb_next(&first->size_rb); n && steps < 16;
		     n = rb_next(n), steps++) {
			e = rb_entry(n, struct madoki_v54_ext, size_rb);
			if (e->len != first->len)
				break;
			/* equal length, different alignment: may not fit */
			if (e->fit < order ||
			    (avoid_edge && madoki_v54_ext_on_edge(e)))
				continue;
			if (madoki_v54_ext_blk_free(e) < pick_free) {
				pick = e;
				pick_free = madoki_v54_ext_blk_free(e);
			}
		}
		if (pick != first)
			v54.ki_tiebreak_moved++;
	}
	return pick;
}

/*
 * Allocate 2^order pages from Ki (zone->lock held): the picked extent gives
 * a naturally aligned block -- at its start when that is aligned, else at
 * its end when that is, else at the first aligned slot (soft-open pages:
 * at the side of the releasable edge) -- and the rest stays free in the
 * trees.  The pages lose PageKi and leave the free count; the caller
 * prepares them like pages taken off a buddy list.
 */
static struct page *madoki_v54_ki_take(struct zone *zone, unsigned int order,
				       bool soft)
{
	unsigned long sz = 1UL << order, s, end, pos;
	struct madoki_v54_ext *e;
	u32 every = READ_ONCE(madoki_v54_oracle_every);
	u64 t0;
	int ret;

	if (every && !(++v54.oracle_tick % every))
		madoki_v54_oracle_check(order);
	t0 = madoki_v57_t0();
	e = madoki_v54_ki_pick(order, soft);
	if (!e)
		return NULL;
	s = e->start;
	end = s + e->len;
	if (soft && READ_ONCE(v54.soft_right))
		pos = ALIGN_DOWN(end - sz, sz);
	else if (soft)
		pos = ALIGN(s, sz);
	else if (v54.pack_right)	/* #58 M1: at the anchored high end */
		pos = ALIGN_DOWN(end - sz, sz);
	else if (IS_ALIGNED(s, sz))
		pos = s;
	else if (IS_ALIGNED(end, sz))
		pos = end - sz;
	else
		pos = ALIGN(s, sz);
	ret = madoki_v54_ki_cut(zone, e, pos, sz);
	madoki_v57_t1(MADOKI_V57_T_TAKE, t0, order);
	if (ret)
		return NULL;
	v54.ki_take_ops++;
	v54.ki_take_pages += sz;
	if (pos == s || pos + sz == end)
		v54.ki_take_end++;
	else
		v54.ki_take_split++;
	return pfn_to_page(pos);
}

/* ------------------------------------------------------------------ */
/* #60: per-request extension -- plan, commit, claim                    */

/*
 * A plan: @blocks pageblocks added at the edge @edge of @side (0: win_end,
 * 1: win_start) hold the aligned run [@run, @run + 2^order).  The counts
 * are what the scan saw in those blocks: movable pages (bit j of
 * @mov_mask: block j has some), occupied pages (unmovable, reserved,
 * offline; @occ_mask) and free ones.  @blocks 0: the run lies in the
 * window already.
 */
struct madoki_v60_plan {
	int side;
	unsigned long edge, blocks, run, mov_blocks;
	unsigned long movable, unmov, free;
	u64 mov_mask, occ_mask;
};

/*
 * Occupancy of the blocks beyond one edge, classified block by block as
 * the search reaches them.  Pages are counted outward from the edge
 * (offset o: pfn edge + o on the right side, edge - 1 - o on the left), a
 * set bit is a page the run cannot use.  A candidate run spans at most two
 * blocks and only moves outward, so only the last MADOKI_V60_SPAN blocks
 * are kept (block j in slot j % MADOKI_V60_SPAN): a run of occupied
 * blocks of any length costs one classification per block.  Usable pages
 * are free buddy pages and, unless @claim (no migration), movable ones.
 * A page with refcount 0 that is not free is occupied: the tail of a
 * non-compound multi-page allocation (stack depot pools, ...) looks just
 * like a per-cpu page, so a request drains the per-cpu lists before it
 * plans instead.  @max bounds
 * the blocks, @max_mov those holding movable pages (the migration a
 * request may do); the sums cover the filled blocks.
 */
#define MADOKI_V60_SPAN		4

struct madoki_v60_scan {
	unsigned long occ[BITS_TO_LONGS(MADOKI_V60_SPAN << MAX_PAGE_ORDER)];
	int side;
	bool claim;
	unsigned long edge, filled, max, max_mov, mov_blocks;	/* blocks */
	unsigned long movable, unmov, free;
	u64 mov_mask, occ_mask;			/* blocks 0-63 */
};

/* Claims run under zone->lock; requests and the worker on this CPU's. */
static struct madoki_v60_scan madoki_v60_claim_scan;
static DEFINE_PER_CPU(struct madoki_v60_scan, madoki_v60_pcpu_scan);

/* The bit of outward offset @o. */
static inline unsigned long madoki_v60_bit(unsigned long o)
{
	return (((o >> pageblock_order) % MADOKI_V60_SPAN) << pageblock_order) +
	       (o & (pageblock_nr_pages - 1));
}

/* The @j-th block beyond the edge of a plan or scan. */
static inline unsigned long madoki_v60_block(int side, unsigned long edge,
					     unsigned long j)
{
	return side ? edge - ((j + 1) << pageblock_order) :
		      edge + (j << pageblock_order);
}

/*
 * Classify the next block beyond the edge (lockless, racy: a commit
 * re-checks what correctness needs).  False if the window cannot take it:
 * past @max, past @max_mov blocks to migrate, outside the zone span, or of
 * a type growth may not take.
 */
static bool madoki_v60_fill(struct zone *zone, struct madoki_v60_scan *s)
{
	unsigned long j = s->filled, start, end, pfn, free;
	unsigned long mov = 0, unmov = 0;
	int mt;

	if (j >= s->max ||
	    (s->side && s->edge < ((j + 1) << pageblock_order)))
		return false;
	start = madoki_v60_block(s->side, s->edge, j);
	if (!madoki_v54_block_ok(zone, start))
		return false;
	mt = get_pfnblock_migratetype(pfn_to_page(start), start);
	if (!madoki_v54_grow_type_ok(mt))
		return false;
	bitmap_clear(s->occ, madoki_v60_bit(j << pageblock_order),
		     pageblock_nr_pages);
	end = start + pageblock_nr_pages;
	free = madoki_v54_free_from_left(start);
	for (pfn = start + free; pfn < end; pfn++) {
		struct page *page = pfn_to_page(pfn), *head;
		bool occ;

		if (PageBuddy(page)) {
			unsigned int order = buddy_order_unsafe(page);
			unsigned long n;

			if (order > MAX_PAGE_ORDER)
				order = 0;
			n = min(1UL << order, end - pfn);
			free += n;
			pfn += n - 1;
			continue;
		}
		head = compound_head(page);
		if (PageReserved(page) || PageOffline(page) ||
		    !page_ref_count(head)) {
			occ = true;
			unmov++;
		} else if (PageSlab(head) || PageTable(page)) {
			/* before the movable test, as madoki_v54_scan_block() */
			occ = true;
			unmov++;
		} else if (PageLRU(head) || PageHuge(head) ||
			   __PageMovable(head)) {
			occ = s->claim;
			mov++;
		} else {
			occ = true;
			unmov++;
		}
		if (occ)
			__set_bit(madoki_v60_bit(s->side ? s->edge - 1 - pfn :
						 pfn - s->edge), s->occ);
	}
	if (mov && ++s->mov_blocks > s->max_mov)
		return false;
	s->movable += mov;
	s->unmov += unmov;
	s->free += free;
	if (j < 64) {
		if (mov)
			s->mov_mask |= BIT_ULL(j);
		if (unmov)
			s->occ_mask |= BIT_ULL(j);
	}
	s->filled++;
	return true;
}

/*
 * The first occupied offset in [@lo, @hi) (filled blocks), and in *@e the
 * end of the occupied stretch it starts, within its block; ULONG_MAX if
 * the range is clear.
 */
static unsigned long madoki_v60_first_occ(const struct madoki_v60_scan *s,
					  unsigned long lo, unsigned long hi,
					  unsigned long *e)
{
	while (lo < hi) {
		unsigned long blk = lo & ~(pageblock_nr_pages - 1);
		unsigned long seg = min(hi, blk + pageblock_nr_pages);
		unsigned long base = madoki_v60_bit(blk), b;

		b = find_next_bit(s->occ, base + (seg - blk), base + (lo - blk));
		if (b < base + (seg - blk)) {
			*e = blk + (find_next_zero_bit(s->occ,
						       base + pageblock_nr_pages,
						       b) - base);
			return blk + (b - base);
		}
		lo = seg;
	}
	return ULONG_MAX;
}

/*
 * The fewest blocks beyond s->edge that hold an aligned 2^order run, which
 * may begin in the window's free run at the edge: [@tail, edge) on the
 * right side, [edge, @tail) on the left.  An occupied stretch moves the
 * candidate run past it.  False if no run lies within the scan's bounds.
 */
static bool madoki_v60_plan_side(struct zone *zone, struct madoki_v60_scan *s,
				 unsigned int order, unsigned long tail,
				 struct madoki_v60_plan *p)
{
	unsigned long sz = 1UL << order, pos, k, lo, hi, e;

	s->filled = s->mov_blocks = s->movable = s->unmov = s->free = 0;
	s->mov_mask = s->occ_mask = 0;
	if (s->side == 0) {
		pos = ALIGN(tail, sz);
		for (;;) {
			if (pos + sz <= s->edge) {
				k = 0;
				break;
			}
			k = DIV_ROUND_UP(pos + sz - s->edge, pageblock_nr_pages);
			while (s->filled < k)
				if (!madoki_v60_fill(zone, s))
					return false;
			lo = pos > s->edge ? pos - s->edge : 0;
			hi = pos + sz - s->edge;
			if (madoki_v60_first_occ(s, lo, hi, &e) == ULONG_MAX)
				break;
			pos = ALIGN(s->edge + e, sz);
		}
	} else {
		if (tail < sz)
			return false;
		pos = ALIGN_DOWN(tail - sz, sz);
		for (;;) {
			if (pos >= s->edge) {
				k = 0;
				break;
			}
			k = DIV_ROUND_UP(s->edge - pos, pageblock_nr_pages);
			while (s->filled < k)
				if (!madoki_v60_fill(zone, s))
					return false;
			lo = s->edge - min(pos + sz, s->edge);
			hi = s->edge - pos;
			if (madoki_v60_first_occ(s, lo, hi, &e) == ULONG_MAX)
				break;
			if (s->edge - e < sz)
				return false;
			pos = ALIGN_DOWN(s->edge - e - sz, sz);
		}
	}
	memset(p, 0, sizeof(*p));
	p->side = s->side;
	p->edge = s->edge;
	p->blocks = k;
	p->run = pos;
	p->mov_blocks = s->mov_blocks;
	p->movable = s->movable;
	p->unmov = s->unmov;
	p->free = s->free;
	p->mov_mask = s->mov_mask;
	p->occ_mask = s->occ_mask;
	return true;
}

/*
 * The far end of the window's free run at the edge of @side (the edge
 * itself if Ki has no page there); zone->lock held.
 */
static unsigned long madoki_v60_tail_locked(int side)
{
	struct madoki_v54_ext *x;

	if (side == 0) {
		if (v54.win_end <= v54.win_start ||
		    !PageKi(pfn_to_page(v54.win_end - 1)))
			return v54.win_end;
		x = madoki_v57_ext_of(v54.win_end - 1);
		return x ? x->start : v54.win_end;
	}
	if (v54.win_start >= v54.win_end || !PageKi(pfn_to_page(v54.win_start)))
		return v54.win_start;
	x = madoki_v57_ext_of(v54.win_start);
	return x ? x->start + x->len : v54.win_start;
}

/*
 * The plan for a request of 2^order pages: over the edges that may grow
 * (not the anchored one), the fewest blocks, then the fewest movable pages
 * to migrate.  @max: blocks it may add (also bounded by max_pageblocks),
 * @max_mov: of those, blocks holding movable pages.  @locked: the caller
 * holds zone->lock; otherwise it is taken just to read the edges.
 */
static bool madoki_v60_plan(struct zone *zone, unsigned int order,
			    struct madoki_v60_scan *s, unsigned long max,
			    unsigned long max_mov, bool locked,
			    struct madoki_v60_plan *best)
{
	unsigned long edge[2], tail[2], room = 0, flags = 0, wb;
	struct madoki_v60_plan p;
	bool found = false;
	int side;

	if (!locked)
		spin_lock_irqsave(&zone->lock, flags);
	wb = madoki_v54_window_blocks();
	if (v54.active && wb && wb < madoki_v54_max_pageblocks)
		room = madoki_v54_max_pageblocks - wb;
	for (side = 0; side < 2; side++) {
		edge[side] = side ? v54.win_start : v54.win_end;
		tail[side] = madoki_v60_tail_locked(side);
	}
	if (!locked)
		spin_unlock_irqrestore(&zone->lock, flags);
	s->max = min(max, room);
	s->max_mov = max_mov;
	if (!s->max)
		return false;
	for (side = 0; side < 2; side++) {
		if (madoki_v59_anchored(side))
			continue;
		s->side = side;
		s->edge = edge[side];
		if (!madoki_v60_plan_side(zone, s, order, tail[side], &p))
			continue;
		if (!found || p.blocks < best->blocks ||
		    (p.blocks == best->blocks && p.movable < best->movable)) {
			*best = p;
			found = true;
		}
	}
	return found;
}

/*
 * Add the blocks of @p to the window (zone->lock held).  False, with
 * nothing changed, if the window moved since the plan or cannot take them.
 */
static bool madoki_v60_commit_locked(struct zone *zone,
				     const struct madoki_v60_plan *p, int ev)
{
	unsigned long j, blk;
	int mt;

	if (!v54.active || v54.disabling || !p->blocks ||
	    (p->side ? v54.win_start : v54.win_end) != p->edge ||
	    madoki_v59_anchored(p->side) ||
	    madoki_v54_window_blocks() + p->blocks > madoki_v54_max_pageblocks)
		return false;
	if (!madoki_v54_pool_covers(madoki_v54_window_blocks() + p->blocks)) {
		v54.expand_reject_pool++;
		return false;
	}
	for (j = 0; j < p->blocks; j++) {
		blk = madoki_v60_block(p->side, p->edge, j);
		if (!madoki_v54_block_ok(zone, blk))
			return false;
		mt = get_pfnblock_migratetype(pfn_to_page(blk), blk);
		if (!madoki_v54_grow_type_ok(mt)) {
			madoki_v54_note_reject_mt(mt);
			return false;
		}
	}
	for (j = 0; j < p->blocks; j++)
		madoki_v54_grow_locked(zone, madoki_v60_block(p->side, p->edge, j),
				       ev);
	return true;
}

/*
 * Window blocks whose movable pages the worker still has to move: what a
 * claim took in, or what migration could not move (zone->lock held).
 * @fresh: retry at the next tick rather than after MADOKI_V60_RETRY_MS.
 */
static void madoki_v60_pend_add_locked(unsigned long blk, bool fresh)
{
	unsigned int i;

	for (i = 0; i < v54.nr_pend; i++)
		if (v54.pend[i] == blk)
			goto out;
	if (v54.nr_pend == MADOKI_V60_PEND) {
		v54.pend_overflow++;	/* purify still visits it */
		return;
	}
	v54.pend[v54.nr_pend++] = blk;
out:
	if (fresh)
		v54.pend_fresh = true;
}

/* A miss of a request that did not extend: the worker extends for it. */
static void madoki_v60_queue_locked(unsigned int order)
{
	if (!test_and_set_bit(order, &v54.x_queue))
		v54.x_queued++;
	set_bit(MADOKI_V54_KICK_MISS, &v54.kick);
}

/*
 * One extension, as debugfs ext_log shows it: who (@kind, @pid), the
 * order, the edge it started from, the blocks it added and the last run it
 * planned, the movable pages of those blocks, what migration moved, what
 * it could not (blocked, left for the worker) and the occupied pages they
 * brought in; @fit: Ki fits the order at the end.
 */
struct madoki_v60_xrec {
	u64 ns;
	u32 us;
	pid_t pid;
	u8 kind, order, side, fit;
	u16 blocks, passes;
	unsigned long edge, run;
	u32 movable, migrated, blocked, unmov;
	u16 clean, mixed, uocc;		/* blocks: movable left, occupied only */
};

#define MADOKI_V60_XLOG	1024
static struct madoki_v60_xrec madoki_v60_xlog[MADOKI_V60_XLOG];
static unsigned long madoki_v60_xlog_n;		/* records ever logged */

/* Log @r and add it to the counters (zone->lock held). */
static void madoki_v60_log_locked(const struct madoki_v60_xrec *r)
{
	int h;

	madoki_v60_xlog[madoki_v60_xlog_n++ % MADOKI_V60_XLOG] = *r;
	v54.x_runs[r->kind]++;
	if (r->fit)
		v54.x_fit[r->kind]++;
	else
		v54.x_fail[r->kind]++;
	v54.x_blocks[r->kind] += r->blocks;
	if (r->blocks) {
		h = r->blocks <= 3 ? r->blocks - 1 : r->blocks < 8 ? 3 : 4;
		v54.x_hist[h]++;
	}
	v54.x_movable += r->movable;
	v54.x_migrated += r->migrated;
	if (r->kind == MADOKI_V60_X_SYNC) {
		v54.x_migrated_req += r->migrated;
		v54.x_ns_sum += (unsigned long)r->us * NSEC_PER_USEC;
		v54.x_ns_max = max_t(unsigned long, v54.x_ns_max,
				     (unsigned long)r->us * NSEC_PER_USEC);
	}
	v54.x_blocked += r->blocked;
	v54.x_unmov += r->unmov;
	v54.x_blocks_clean += r->clean;
	v54.x_blocks_mixed += r->mixed;
	v54.x_blocks_unmov += r->uocc;
}

/*
 * Rule for a request that cannot wait (zone->lock held): add edge blocks
 * whose free pages -- with the window's free run at the edge -- already
 * hold the aligned run, and only as many as the fewest a full extension
 * (with migration) would add: a free run further out does not justify
 * taking more blocks; the request then takes the fallback and the worker
 * extends.  No migration; the movable pages the blocks hold are left for
 * the worker.  Bounded by MADOKI_V60_CLAIM_BLOCKS (an order-10 run and its
 * alignment).
 */
static bool madoki_v60_claim_locked(struct zone *zone, unsigned int order)
{
	struct madoki_v60_scan *s = &madoki_v60_claim_scan;
	struct madoki_v60_xrec r = {
		.ns = local_clock(),
		.pid = in_task() ? current->pid : -1,
		.kind = MADOKI_V60_X_CLAIM,
		.order = order,
		.fit = 1,
		.passes = 1,
	};
	struct madoki_v60_plan p, fewest;
	unsigned long j;

	if (v54.disabling)
		return false;
	v54.x_claim_try++;
	s->claim = false;
	if (!madoki_v60_plan(zone, order, s, MADOKI_V60_CLAIM_BLOCKS,
			     MADOKI_V60_CLAIM_BLOCKS, true, &fewest) ||
	    !fewest.blocks)
		return false;
	s->claim = true;
	if (!madoki_v60_plan(zone, order, s, fewest.blocks, fewest.blocks, true,
			     &p) || p.blocks != fewest.blocks) {
		v54.x_claim_more++;
		return false;
	}
	if (!madoki_v60_commit_locked(zone, &p, MADOKI_V57_EV_SYNC))
		return false;
	v54.expand_sync += p.blocks;
	for (j = 0; j < p.blocks; j++)
		if (p.mov_mask & BIT_ULL(j))
			madoki_v60_pend_add_locked(madoki_v60_block(p.side, p.edge, j),
						   true);
	/* per-cpu lists may hold the blocks' free pages: drain from the worker */
	set_bit(MADOKI_V54_KICK_DRAIN, &v54.kick);
	r.side = p.side;
	r.edge = p.edge;
	r.run = p.run;
	r.blocks = p.blocks;
	r.movable = p.movable;
	r.blocked = p.movable;		/* left for the worker */
	r.unmov = p.unmov;
	r.mixed = hweight64(p.mov_mask);
	r.uocc = hweight64(p.occ_mask & ~p.mov_mask);
	r.clean = p.blocks - r.mixed - r.uocc;
	madoki_v60_log_locked(&r);
	return true;
}

/*
 * First choice for steered requests in the managed zone: best fit from the
 * size tree, then a claim of edge blocks whose free pages already hold the
 * run.  A miss falls back to the Linux path (the buddy lists outside the
 * window); unless the request extended the window in its own context
 * (@fix1), its order is queued and the worker extends for it right after.
 */
static struct page *madoki_v54_rmqueue_unmovable(struct zone *zone,
						 unsigned int order,
						 struct madoki_fix1_request_ctx *fix1)
{
	struct page *page;

	if (!madoki_v54_tracking(zone) || order > MAX_PAGE_ORDER)
		return NULL;
	page = madoki_v54_ki_take(zone, order, false);
	if (!page && !(fix1 && fix1->v60_claimed) &&
	    madoki_v60_claim_locked(zone, order))
		page = madoki_v54_ki_take(zone, order, false);
	if (page) {
		v54.ki_hit++;
		v54.ki_hit_pages += 1UL << order;
		return page;
	}
	v54.ki_miss++;
	v54.ki_miss_order[order]++;
	WRITE_ONCE(v54.last_miss_jiffies, jiffies);
	atomic_long_add(1UL << order, &v54.miss_pages);
	if (!fix1 || !fix1->v60_tried)
		madoki_v60_queue_locked(order);
	set_bit(MADOKI_V54_KICK_MISS, &v54.kick);
	return NULL;
}

/*
 * Soft-open movable requests take spare window memory straight from Ki
 * once the MOVABLE lists are empty.  Small orders only: THP never enters
 * the window.  zone->lock held.
 */
static struct page *madoki_v54_rmqueue_soft(struct zone *zone,
					    unsigned int order,
					    struct madoki_fix1_request_ctx *fix1)
{
	struct page *page;

	if (!madoki_v54_tracking(zone) || order > PAGE_ALLOC_COSTLY_ORDER ||
	    !madoki_v54_soft_open())
		return NULL;
	if (madoki_v54_worker_context()) {
		v54.worker_guard_refused++;
		return NULL;
	}
	page = madoki_v54_ki_take(zone, order, true);
	if (page) {
		v54.soft_ki_hit++;
		v54.soft_ki_pages += 1UL << order;
		if (fix1)
			fix1->v54_soft = true;
	}
	return page;
}

/*
 * Last resort of __rmqueue() once every outside list failed (second pass,
 * no ALLOC_NOFRAGMENT): requests allowed to use free window memory --
 * RECLAIMABLE and counted loans (ALLOC_MADOKI), and emergencies -- take
 * it from Ki.  In #54/#55 they reached it through the steal fallback on
 * the UNMOVABLE lists, which no longer hold window pages.  zone->lock held.
 */
static struct page *madoki_v54_rmqueue_last(struct zone *zone,
					    unsigned int order, int migratetype,
					    unsigned int alloc_flags,
					    struct madoki_fix1_request_ctx *fix1)
{
	bool movable = migratetype == MIGRATE_MOVABLE, emergency;
	struct page *page;

	if (!madoki_v54_tracking(zone) || migratetype == MIGRATE_UNMOVABLE ||
	    order > MAX_PAGE_ORDER || (alloc_flags & ALLOC_NOFRAGMENT))
		return NULL;
	emergency = (alloc_flags & (ALLOC_NO_WATERMARKS | ALLOC_OOM)) ||
		    (fix1 && fix1->active && fix1->emergency);
	if (!(alloc_flags & ALLOC_MADOKI) && !emergency)
		return NULL;
	if (movable && madoki_v54_worker_context())
		return NULL;
	page = madoki_v54_ki_take(zone, order, movable);
	if (!page)
		return NULL;
	if (migratetype < MIGRATE_PCPTYPES)
		v54.ki_last_resort[migratetype]++;
	v54.ki_last_resort_pages += 1UL << order;
	if (movable && fix1 && !fix1->oom_rescue && emergency)
		fix1->emergency_bypass = true;
	return page;
}

/*
 * Placement accounting after rmqueue(); covers PCP and buddy sources.
 * @from_pcp: the page came from a per-cpu list.  An UNMOVABLE page placed
 * in another zone although the managed zone was preferred is a zone
 * fallback (counted separately from explicit DMA32 requests).
 */
static void madoki_v54_note_placement(struct zone *preferred_zone,
				      struct zone *zone, struct page *page,
				      unsigned int order, int migratetype,
				      struct madoki_fix1_request_ctx *fix1,
				      bool from_pcp, unsigned long gen0)
{
	unsigned long nr = 1UL << order;
	bool inside;

	if (!READ_ONCE(v54.active) || !page)
		return;
	/* #57: request type against the type of the block it landed in */
	if (migratetype >= 0 && migratetype < MIGRATE_PCPTYPES) {
		int bmt = get_pfnblock_migratetype(page, page_to_pfn(page));

		if (bmt >= 0 && bmt < MIGRATE_TYPES)
			atomic_long_add(nr, &v54.alloc_mt[zone != v54.zone]
							 [migratetype][bmt]);
	}
	if (zone != v54.zone) {
		if (migratetype == MIGRATE_UNMOVABLE) {
			atomic_long_add(nr, &v54.unmov_other_zone_pages);
			if (preferred_zone == v54.zone)
				atomic_long_add(nr,
						&v54.unmov_fallback_zone_pages);
		}
		return;
	}
	inside = madoki_v54_in_window(page_to_pfn(page));
	/* #58: a non-movable page taken outside while the outside is short */
	if (!inside && (migratetype == MIGRATE_UNMOVABLE ||
			migratetype == MIGRATE_RECLAIMABLE) &&
	    zone_page_state(zone, NR_FREE_PAGES) - (long)READ_ONCE(v54.nr_free) <
	    (long)min_wmark_pages(zone))
		atomic_long_add(nr, &v54.drain_outside[migratetype ==
						       MIGRATE_RECLAIMABLE]);
	if (migratetype == MIGRATE_UNMOVABLE) {
		atomic_long_add(nr, inside ? &v54.unmov_in_pages :
					     &v54.unmov_out_pages);
	} else if (migratetype == MIGRATE_RECLAIMABLE) {
		atomic_long_add(nr, inside ? &v54.reclaimable_in_pages :
					     &v54.reclaimable_out_pages);
	} else if (inside) {
		if (fix1 && fix1->oom_rescue) {
			atomic_long_add(nr, &v54.movable_in_loan);
		} else if (fix1 && fix1->v54_soft) {
			atomic_long_add(nr, &v54.movable_in_soft);
			atomic_long_add(nr, from_pcp ? &v54.movable_in_soft_pcp :
						       &v54.movable_in_soft_buddy);
		} else if (fix1 && fix1->emergency_bypass)
			atomic_long_add(nr, &v54.movable_in_emergency);
		else if (READ_ONCE(v54.gen) != gen0)
			/*
			 * The bounds moved while the page was allocated (the
			 * window grew over its block): it may well have been
			 * taken outside.  Counted apart.
			 */
			atomic_long_add(nr, &v54.movable_in_race);
		else
			atomic_long_add(nr, &v54.movable_in_other);
	}
}

/*
 * rmqueue_bulk() for MOVABLE: stop the PCP refill once it has taken
 * soft_refill_cap pages from the window.  A soft-open request needs one
 * page; the batch (up to batch << alloc_factor pages) would otherwise park
 * window pages on a MOVABLE per-cpu list "for later".  zone->lock held.
 */
static bool madoki_v54_soft_refill_stop(struct zone *zone, struct page *page,
					unsigned int *taken)
{
	u32 cap = READ_ONCE(madoki_v54_soft_refill_cap);

	if (!cap || !madoki_v54_tracking(zone) ||
	    !madoki_v54_in_window(page_to_pfn(page)))
		return false;
	if (++*taken < cap)
		return false;
	v54.soft_refill_capped++;
	return true;
}

/* free_pcppages_bulk(): window pages drained back from MOVABLE pcp lists. */
static void madoki_v54_note_pcp_drain(struct zone *zone, struct page *page,
				      int pindex, unsigned int order)
{
	bool movable_list;

	if (!madoki_v54_tracking(zone) ||
	    !madoki_v54_in_window(page_to_pfn(page)))
		return;
	movable_list = pindex < NR_LOWORDER_PCP_LISTS ?
		       pindex % MIGRATE_PCPTYPES == MIGRATE_MOVABLE :
		       pindex == NR_LOWORDER_PCP_LISTS + 1;
	if (movable_list)
		v54.soft_pcp_returned += 1UL << order;
}

/* alloc_pages_bulk(): movable pages handed out from inside the window. */
static void madoki_v54_note_bulk(struct zone *zone, struct page *page,
				 int migratetype)
{
	if (READ_ONCE(v54.active) && migratetype >= 0 &&
	    migratetype < MIGRATE_PCPTYPES) {
		int bmt = get_pfnblock_migratetype(page, page_to_pfn(page));

		if (bmt >= 0 && bmt < MIGRATE_TYPES)
			atomic_long_inc(&v54.alloc_mt[zone != v54.zone]
						     [migratetype][bmt]);
	}
	if (migratetype == MIGRATE_MOVABLE && madoki_v54_tracking(zone) &&
	    madoki_v54_in_window(page_to_pfn(page)))
		atomic_long_inc(&v54.movable_in_bulk);
}

/* Called without zone->lock (end of rmqueue(), slowpath). */
static void madoki_v54_kick(void)
{
	unsigned long kick = READ_ONCE(v54.kick);

	if (!(kick & (BIT(MADOKI_V54_KICK_MISS) |
		      BIT(MADOKI_V54_KICK_PRESSURE) |
		      BIT(MADOKI_V54_KICK_DRAIN))) ||
	    !READ_ONCE(v54.active) || READ_ONCE(v54.disabling) || !v54.wq ||
	    test_and_set_bit(MADOKI_V54_KICK_QUEUED, &v54.kick))
		return;
	mod_delayed_work(v54.wq, &v54.work, 0);
}

/* A movable request entered the slowpath: the worker may need to shrink. */
static void madoki_v54_note_slowpath(const struct alloc_context *ac)
{
	if (!READ_ONCE(v54.active) || ac->migratetype != MIGRATE_MOVABLE ||
	    test_bit(MADOKI_V54_KICK_PRESSURE, &v54.kick))
		return;
	set_bit(MADOKI_V54_KICK_PRESSURE, &v54.kick);
	madoki_v54_kick();
}

/*
 * Unmovable compaction must not capture a page outside the window (#58:
 * nor steered RECLAIMABLE compaction).
 */
static bool madoki_v54_refuse_capture(struct zone *zone, int migratetype)
{
	if (!madoki_v54_tracking(zone) ||
	    (migratetype != MIGRATE_UNMOVABLE &&
	     !(migratetype == MIGRATE_RECLAIMABLE &&
	       READ_ONCE(madoki_v58_steer_reclaimable))))
		return false;
	v54.capture_refused++;
	return true;
}

/* Non-unmovable fallbacks must not claim (retype) a window block. */
static bool madoki_v54_refuse_steal(struct zone *zone, struct page *page)
{
	if (!madoki_v54_tracking(zone) ||
	    !madoki_v54_in_window(page_to_pfn(page)))
		return false;
	v54.steal_block_refused++;
	return true;
}

static bool madoki_v54_refuse_highatomic(struct zone *zone, struct page *page)
{
	unsigned long pfn = page_to_pfn(page), lo, hi;

	if (!madoki_v54_tracking(zone))
		return false;
	if (madoki_v54_in_window(pfn)) {
		v54.highatomic_refused++;
		return true;
	}
	/*
	 * #61: no new reserve in the managed zone.  A reserve is a block of
	 * unmovable pages outside the window; atomic high-order requests are
	 * served from Ki first (highatomic_ki_first), and Ki is kept from
	 * movable requests as a reserve is.
	 */
	if (!READ_ONCE(madoki_v61_highatomic_reserve)) {
		atomic_long_inc(&v54.highatomic_zone_refused);
		return true;
	}
	if (!READ_ONCE(madoki_v54_grow_highatomic))
		return false;
	/* nor right next to it, where it would wall the window in again */
	lo = v54.win_start >= pageblock_nr_pages ?
		v54.win_start - pageblock_nr_pages : 0;
	hi = v54.win_end + pageblock_nr_pages;
	if (pfn < lo || pfn >= hi)
		return false;
	v54.highatomic_edge_refused++;
	return true;
}

/* Non-movable requests may use free window pages (cf. ALLOC_CMA). */
static inline unsigned int madoki_v54_alloc_flags(gfp_t gfp_mask)
{
	return gfp_migratetype(gfp_mask) != MIGRATE_MOVABLE ? ALLOC_MADOKI : 0;
}

static inline long madoki_v54_unusable_free(struct zone *z,
					    unsigned int alloc_flags)
{
	unsigned long nr_free;

	if (alloc_flags & (ALLOC_MADOKI | ALLOC_OOM | ALLOC_NO_WATERMARKS) ||
	    !madoki_v54_tracking(z))
		return 0;
	nr_free = READ_ONCE(v54.nr_free);
	if (madoki_v54_soft_open())
		return min(nr_free, madoki_v54_reserve());
	return nr_free;
}

/*
 * Counted loan: once the outside cannot satisfy a small movable request,
 * let it use free window pages at the min watermark instead of failing or
 * invoking the OOM killer.  The worker later evacuates loaned pages.
 */
static struct page *madoki_v54_try_loan(gfp_t gfp_mask, unsigned int order,
					unsigned int alloc_flags,
					const struct alloc_context *ac)
{
	struct madoki_fix1_request_ctx *fix1 = ac->madoki_fix1;
	struct zone *zone = v54.zone;
	struct page *page;
	int skip = -1;

	/* #58: each reason not to lend is counted on its own */
	if (!READ_ONCE(v54.active))
		skip = MADOKI_V58_LS_INACTIVE;
	else if (ac->migratetype != MIGRATE_MOVABLE)
		skip = MADOKI_V58_LS_TYPE;
	else if (order > PAGE_ALLOC_COSTLY_ORDER)
		skip = MADOKI_V58_LS_ORDER;
	else if (!READ_ONCE(v54.nr_free))
		skip = MADOKI_V58_LS_EMPTY;
	else if (v54.wq && current_work() == &v54.work.work)
		skip = MADOKI_V58_LS_WORKER;
	else if (!READ_ONCE(madoki_v59_oom_loan))
		skip = MADOKI_V58_LS_OFF;
	if (skip >= 0) {
		atomic_long_inc(&v54.loan_skip[skip]);
		WRITE_ONCE(madoki_v58_loan_last, skip);
		return NULL;
	}
	/*
	 * #58 F5a: the loan is Madoki's own (ALLOC_MADOKI reaches Ki through
	 * rmqueue_last); it no longer needs the legacy strict request context,
	 * which only exists while the legacy cache-coherent gate is on.  With
	 * a context the loaned page is marked (and counted) as a loan.
	 */
	if (fix1 && fix1->active)
		fix1->oom_rescue = true;
	else
		atomic_long_inc(&v54.loan_skip[MADOKI_V58_LS_NOCTX]);
	page = get_page_from_freelist(gfp_mask & ~__GFP_DIRECT_RECLAIM, order,
			(alloc_flags & ~ALLOC_WMARK_MASK) | ALLOC_WMARK_MIN |
			ALLOC_MADOKI, ac);
	if (page) {
		atomic_long_inc(&v54.loans);
		atomic_long_add(1UL << order, &v54.loan_pages);
		return page;
	}
	if (fix1 && fix1->active)
		fix1->oom_rescue = false;
	atomic_long_inc(&v54.loan_fail);
	/* #58: below min with Ki counted, or no page although above it */
	skip = __zone_watermark_ok(zone, order, min_wmark_pages(zone),
				   ac->highest_zoneidx,
				   ALLOC_WMARK_MIN | ALLOC_MADOKI,
				   zone_page_state(zone, NR_FREE_PAGES)) ?
	       MADOKI_V58_LS_RMQUEUE : MADOKI_V58_LS_WMARK;
	atomic_long_inc(skip == MADOKI_V58_LS_RMQUEUE ? &v54.loan_fail_rmqueue :
							&v54.loan_fail_wmark);
	WRITE_ONCE(madoki_v58_loan_last, skip);
	return NULL;
}

/* Narrowed emergency: only true reserve contexts bypass exclusion. */
static inline bool madoki_v54_emergency(gfp_t gfp_mask,
					unsigned int alloc_flags)
{
	return (gfp_mask & __GFP_NOFAIL) ||
	       (alloc_flags & (ALLOC_NO_WATERMARKS | ALLOC_OOM));
}

/*
 * __zone_watermark_ok(): a high-order request that may use the window is
 * satisfiable when Ki can supply the order (Ki pages are on no free_area
 * list).  Lockless: max_fit is published under zone->lock.
 */
static inline bool madoki_v54_ki_fits(struct zone *z, unsigned int order,
				      unsigned int alloc_flags)
{
	if (!madoki_v54_tracking(z))
		return false;
	if (!(alloc_flags & (ALLOC_MADOKI | ALLOC_NO_WATERMARKS | ALLOC_OOM)) &&
	    !(order <= PAGE_ALLOC_COSTLY_ORDER && madoki_v54_soft_open()))
		return false;
	return READ_ONCE(v54.max_fit) >= (int)order;
}

/*
 * ki_strict: UNMOVABLE allocations and frees of pages in UNMOVABLE blocks
 * of the managed zone skip the per-cpu lists, so every unmovable request
 * is placed by the size tree and every window free reaches the address
 * tree at once.  (Free side: @migratetype is the block's.)
 */
static inline bool madoki_v54_pcp_bypass(struct zone *zone, int migratetype)
{
	return migratetype == MIGRATE_UNMOVABLE &&
	       READ_ONCE(madoki_v54_ki_strict) && madoki_v54_tracking(zone);
}

/*
 * #58 M6: request types the window serves first.  RECLAIMABLE (slab of
 * SLAB_RECLAIM_ACCOUNT caches: dentries, inodes, xarray nodes) cannot be
 * migrated either; outside the window it keeps blocks from compacting
 * until a shrinker frees it.  steer_reclaimable=0 restores #54-#57
 * (UNMOVABLE only).
 */
static inline bool madoki_v58_steered(int migratetype)
{
	return migratetype == MIGRATE_UNMOVABLE ||
	       (migratetype == MIGRATE_RECLAIMABLE &&
		READ_ONCE(madoki_v58_steer_reclaimable));
}

/* ki_strict, allocation side: steered requests skip the per-cpu lists. */
static inline bool madoki_v58_alloc_bypass(struct zone *zone, int migratetype)
{
	return madoki_v58_steered(migratetype) &&
	       READ_ONCE(madoki_v54_ki_strict) && madoki_v54_tracking(zone);
}

/*
 * #58 M7: a high-order atomic request (ALLOC_HIGHATOMIC) takes the
 * HIGHATOMIC reserve before anything else; a steered one of the managed
 * zone tries Ki first and leaves the reserve for when Ki cannot serve it.
 */
static inline bool madoki_v58_ki_before_highatomic(struct zone *zone,
						   int migratetype)
{
	return READ_ONCE(madoki_v58_highatomic_ki_first) &&
	       madoki_v58_steered(migratetype) && madoki_v54_tracking(zone);
}

/* Head pfn of a free chunk above pageblock order covering @start, or ULONG_MAX. */
static unsigned long madoki_v54_large_buddy(struct zone *zone,
					    unsigned long start)
{
	int order;

	for (order = pageblock_order + 1; order <= MAX_PAGE_ORDER; order++) {
		unsigned long head = start & ~((1UL << order) - 1);
		struct page *page;

		if (!zone_spans_pfn(zone, head))
			continue;
		page = pfn_to_page(head);
		if (PageBuddy(page) && buddy_order(page) == order)
			return head;
	}
	return ULONG_MAX;
}

/*
 * #61: the fallback of a steered request starts next to the window.  Ki
 * and a claim could not serve it; before the Linux fallback takes a free
 * page anywhere in the zone, look at the near_reach blocks beyond the free
 * edge, nearest first, for a free chunk of at least the order (the
 * smallest one of a block).  Only blocks whose free lists such a request
 * may use anyway are taken from -- its own type or a fallback type, never
 * CMA, an isolated block or a HIGHATOMIC reserve -- and a block the window
 * cannot grow over ends the search.  The block keeps its type: the side
 * table marks the page, and the worker extends the window over the block
 * (madoki_v61_cover_step()).  ALLOC_NOFRAGMENT does not apply: the page is
 * about to be inside the unmovable region.  zone->lock held.
 */
static struct page *madoki_v61_rmqueue_near(struct zone *zone,
					    unsigned int order)
{
	u32 reach = READ_ONCE(madoki_v61_near_reach);
	unsigned long j;
	int side;

	if (!reach || !madoki_v54_tracking(zone) || v54.disabling ||
	    order > MAX_PAGE_ORDER || v54.win_start >= v54.win_end)
		return NULL;
	v54.near_try++;
	for (side = 0; side < 2; side++) {
		unsigned long edge = side ? v54.win_start : v54.win_end;

		if (madoki_v59_anchored(side))
			continue;
		for (j = 0; j < reach; j++) {
			unsigned long blk, pfn, end, best = ULONG_MAX;
			unsigned int best_order = NR_PAGE_ORDERS;
			struct page *page;
			int mt;

			if (side && edge < ((j + 1) << pageblock_order))
				break;
			blk = madoki_v60_block(side, edge, j);
			if (!madoki_v54_block_ok(zone, blk))
				break;
			mt = get_pfnblock_migratetype(pfn_to_page(blk), blk);
			if (!madoki_v54_grow_type_ok(mt))
				break;
			if (!madoki_v54_block_type_ok(mt))
				continue;	/* a HIGHATOMIC reserve */
			pfn = madoki_v54_large_buddy(zone, blk);
			if (pfn != ULONG_MAX) {
				/* a chunk above pageblock order covers the block */
				best = pfn;
				best_order = buddy_order(pfn_to_page(pfn));
				if (best_order < order)
					best = ULONG_MAX;
			} else {
				end = blk + pageblock_nr_pages;
				for (pfn = blk; pfn < end;) {
					unsigned int o;

					page = pfn_to_page(pfn);
					if (!PageBuddy(page)) {
						pfn++;
						continue;
					}
					o = buddy_order(page);
					if (o >= order && o < best_order) {
						best = pfn;
						best_order = o;
						if (o == order)
							break;
					}
					pfn += 1UL << o;
				}
			}
			if (best == ULONG_MAX)
				continue;
			page = pfn_to_page(best);
			mt = get_pfnblock_migratetype(page, best);
			if (!madoki_v54_block_type_ok(mt))
				continue;
			page_del_and_expand(zone, page, order, best_order, mt);
			v54.near_hit++;
			v54.near_pages += 1UL << order;
			v54.near_dist[min_t(unsigned long, j,
					    ARRAY_SIZE(v54.near_dist) - 1)]++;
			return page;
		}
	}
	return NULL;
}

/*
 * #61: the block the fallback claims lies next to the window.  The free
 * lists of the request's own type outside the window had nothing either,
 * so the Linux fallback is about to claim a block of another type -- the
 * one holding the largest free chunk, wherever it is -- and later misses
 * are then served from that block for as long as it lives.  Look within
 * near_claim_reach blocks of the free edge first: the block there with the
 * largest free chunk that the Linux rules let the request claim
 * (try_to_steal_block(): a whole free block always, else one of which at
 * least half is free or already unmovable; under ALLOC_NOFRAGMENT only
 * whole free blocks), the nearest among equals.  Nothing is claimed that
 * Linux would not claim, and no single page is stolen here: if no block
 * in reach qualifies, the Linux fallback goes on as before.  (Claiming
 * the nearest block whatever it holds was tried in development: it fired
 * 0 to 3 times per 15-minute soak and changed nothing.)  zone->lock held.
 */
static struct page *madoki_v61_claim_near(struct zone *zone, unsigned int order,
					  int migratetype,
					  unsigned int alloc_flags,
					  enum madoki_alloc_source source)
{
	u32 reach = READ_ONCE(madoki_v61_near_claim_reach);
	unsigned int min_order = order, best_order = 0;
	unsigned long j, best = ULONG_MAX, best_j = 0;
	struct page *page;
	int side;

	if (!reach || !madoki_v54_tracking(zone) || v54.disabling ||
	    order > MAX_PAGE_ORDER || v54.win_start >= v54.win_end)
		return NULL;
	if (order < pageblock_order && (alloc_flags & ALLOC_NOFRAGMENT))
		min_order = pageblock_order;
	v54.near_claim_try++;
	for (side = 0; side < 2 && best_order < pageblock_order; side++) {
		unsigned long edge = side ? v54.win_start : v54.win_end;

		if (madoki_v59_anchored(side))
			continue;
		for (j = 0; j < reach && best_order < pageblock_order; j++) {
			unsigned long blk, pfn, end;
			unsigned int o;
			int mt;

			if (side && edge < ((j + 1) << pageblock_order))
				break;
			blk = madoki_v60_block(side, edge, j);
			if (!madoki_v54_block_ok(zone, blk))
				break;
			mt = get_pfnblock_migratetype(pfn_to_page(blk), blk);
			if (!madoki_v54_grow_type_ok(mt))
				break;
			/* its own type was tried; a reserve is not for it */
			if (!madoki_v54_block_type_ok(mt) || mt == migratetype)
				continue;
			pfn = madoki_v54_large_buddy(zone, blk);
			if (pfn != ULONG_MAX) {
				o = buddy_order(pfn_to_page(pfn));
				if (o >= min_order && o > best_order) {
					best = pfn;
					best_order = o;
					best_j = j;
				}
				continue;
			}
			end = blk + pageblock_nr_pages;
			for (pfn = blk; pfn < end;) {
				page = pfn_to_page(pfn);
				if (!PageBuddy(page)) {
					pfn++;
					continue;
				}
				o = buddy_order(page);
				if (o >= min_order && o > best_order) {
					best = pfn;
					best_order = o;
					best_j = j;
				}
				pfn += 1UL << o;
			}
		}
	}
	if (best == ULONG_MAX)
		return NULL;
	page = try_to_steal_block(zone, pfn_to_page(best), best_order, order,
				  migratetype, alloc_flags, source);
	if (!page)
		return NULL;
	v54.near_claim_hit++;
	v54.near_claim_pages += 1UL << order;
	v54.near_claim_dist += best_j + 1;
	return page;
}

/*
 * move_freepages_block_isolate() for a window block (zone->lock held).
 * To MIGRATE_ISOLATE: the block's Ki pages move to the isolate list, as
 * page isolation expects (test_pages_isolated, isolate_freepages_range,
 * __offline_isolated_pages).  Back from it: the block's free pages return
 * to Ki and the block stays UNMOVABLE whatever type the isolation saved.
 * Returns -1 for a block outside the window, else the bool result.
 */
static int madoki_v54_isolate_block(struct zone *zone, struct page *page,
				    int migratetype)
{
	unsigned long start = pageblock_start_pfn(page_to_pfn(page));
	unsigned long end = start + pageblock_nr_pages, pfn, head;
	struct page *bpage = pfn_to_page(start);
	LIST_HEAD(chunks);
	int cur;

	if (!madoki_v54_tracking(zone) || !madoki_v54_in_window(start))
		return -1;
	cur = get_pfnblock_migratetype(bpage, start);
	if (is_migrate_isolate(migratetype)) {
		if (is_migrate_isolate(cur))
			return 1;
		if (!madoki_v54_ki_can_cut(start, end)) {
			v54.ki_isolate_refused++;
			return 0;
		}
		/* also moves any stray buddy chunk, and sets the type */
		__move_freepages_block(zone, start, cur, MIGRATE_ISOLATE);
		madoki_v54_ki_eject_range(zone, start, end, MIGRATE_ISOLATE);
		v54.ki_isolate_eject++;
		return 1;
	}
	if (!is_migrate_isolate(cur))
		return -1;
	head = madoki_v54_large_buddy(zone, start);
	if (head != ULONG_MAX) {
		/* an isolated chunk above pageblock order covers the block */
		struct page *hp = pfn_to_page(head);
		int order = buddy_order(hp);

		del_page_from_free_list(hp, zone, order,
					get_pfnblock_migratetype(hp, head));
		set_pageblock_migratetype(bpage, MIGRATE_UNMOVABLE);
		split_large_buddy(zone, hp, head, order, FPI_NONE);
		v54.ki_isolate_absorb++;
		return 1;
	}
	for (pfn = start; pfn < end;) {
		struct page *p = pfn_to_page(pfn);
		unsigned int order;

		if (!PageBuddy(p)) {
			pfn++;
			continue;
		}
		order = buddy_order(p);
		del_page_from_free_list(p, zone, order, MIGRATE_ISOLATE);
		set_page_private(p, order);
		list_add_tail(&p->buddy_list, &chunks);
		pfn += 1UL << order;
	}
	set_pageblock_migratetype(bpage, MIGRATE_UNMOVABLE);
	while (!list_empty(&chunks)) {
		struct page *p = list_first_entry(&chunks, struct page,
						  buddy_list);
		unsigned int order = page_private(p);

		list_del(&p->buddy_list);
		set_page_private(p, 0);
		/* inside the window and UNMOVABLE now: goes to Ki */
		__free_one_page(p, page_to_pfn(p), zone, order,
				MIGRATE_UNMOVABLE, FPI_NONE);
	}
	v54.ki_isolate_absorb++;
	return 1;
}

/* take_page_off_buddy() for a Ki page (zone->lock held): it leaves Ki alone. */
static bool madoki_v54_ki_take_off(struct zone *zone, struct page *page)
{
	unsigned long pfn = page_to_pfn(page);
	struct madoki_v54_ext *x;

	if (!madoki_v54_tracking(zone) || !PageKi(page))
		return false;
	x = madoki_v57_ext_of(pfn);
	if (!x || madoki_v54_ki_cut(zone, x, pfn, 1))
		return false;
	v54.ki_takeoff++;
	return true;
}

/* One line per managed zone in show_free_areas() (OOM reports, sysrq-m). */
void madoki_v54_show_ki(struct zone *zone)
{
	unsigned long nr_free;

	if (!madoki_v54_tracking(zone))
		return;
	nr_free = READ_ONCE(v54.nr_free);
	printk("%s Ki: %lukB in %lu extents, max order %d, window %lu-%lu reserve:%lukB outside:%ldkB soft_open:%d highatomic_free:%lukB\n",
	       zone->name, nr_free << (PAGE_SHIFT - 10),
	       READ_ONCE(v54.nr_ext), READ_ONCE(v54.max_fit),
	       READ_ONCE(v54.win_start), READ_ONCE(v54.win_end),
	       madoki_v54_reserve() << (PAGE_SHIFT - 10),
	       (zone_page_state(zone, NR_FREE_PAGES) - (long)nr_free) <<
	       (PAGE_SHIFT - 10), madoki_v54_soft_open(),
	       READ_ONCE(zone->nr_free_highatomic) << (PAGE_SHIFT - 10));
}

/* ------------------------------------------------------------------ */
/* Worker                                                               */

static bool madoki_v54_pressure(struct zone *zone)
{
	long outside = zone_page_state(zone, NR_FREE_PAGES) -
		       (long)READ_ONCE(v54.nr_free);

	return outside < (long)high_wmark_pages(zone);
}

/* ------------------------------------------------------------------ */
/* #58: OOM and placement forensics (observation only)                  */

#define MADOKI_V58_TICKS	256
#define MADOKI_V58_OOM_KEEP	4

/* One worker tick; missed..loans count since the previous tick. */
struct madoki_v58_tick {
	u32 t_ms;		/* since the profile started */
	u32 outside;		/* free pages outside the window */
	u32 ki;			/* free pages in Ki */
	u32 reserve;
	u32 missed;		/* Ki miss pages (demand) */
	u32 absorbed;		/* free pages absorbed by growth */
	u32 migrated;		/* pages evacuated */
	u32 soft;		/* movable pages lent while soft-open */
	u16 blocks;		/* window blocks */
	u8 grown, shrunk;
	u8 flags;		/* MADOKI_V58_TF_* */
	u8 loans;
};
#define MADOKI_V58_TF_PRESSURE	BIT(0)
#define MADOKI_V58_TF_SOFT	BIT(1)
#define MADOKI_V58_TF_MISS	BIT(2)
#define MADOKI_V58_TF_DRAIN	BIT(3)

/* Written by the worker only (a work item never runs concurrently). */
static struct madoki_v58_tick madoki_v58_ring[MADOKI_V58_TICKS];
static unsigned long madoki_v58_ring_n;
static struct {
	unsigned long absorbed, migrated, soft, loans, grown, shrunk;
} madoki_v58_prev;

static inline u32 madoki_v58_u32(long v)
{
	return clamp_t(long, v, 0, U32_MAX);
}

static void madoki_v58_tick_note(struct zone *zone, bool pressure, bool miss,
				 unsigned long missed)
{
	struct madoki_v58_tick *t =
		&madoki_v58_ring[madoki_v58_ring_n % MADOKI_V58_TICKS];
	unsigned long nr_free = READ_ONCE(v54.nr_free);
	unsigned long absorbed = READ_ONCE(v54.ki_absorb_pages);
	unsigned long migrated = READ_ONCE(v54.migrated_pages);
	unsigned long soft = atomic_long_read(&v54.movable_in_soft);
	unsigned long loans = atomic_long_read(&v54.loans);
	unsigned long grown = READ_ONCE(v54.expand_sync) +
			      READ_ONCE(v54.expand_async);
	unsigned long shrunk = READ_ONCE(v54.shrink_slack) +
			       READ_ONCE(v54.shrink_pressure);

	t->t_ms = madoki_v58_u32(div_u64(local_clock() - v54.enabled_ns,
					 NSEC_PER_MSEC));
	t->outside = madoki_v58_u32(zone_page_state(zone, NR_FREE_PAGES) -
				    (long)nr_free);
	t->ki = madoki_v58_u32(nr_free);
	t->reserve = madoki_v58_u32(madoki_v54_reserve());
	t->missed = madoki_v58_u32(missed);
	t->absorbed = madoki_v58_u32(absorbed - madoki_v58_prev.absorbed);
	t->migrated = madoki_v58_u32(migrated - madoki_v58_prev.migrated);
	t->soft = madoki_v58_u32(soft - madoki_v58_prev.soft);
	t->blocks = min_t(unsigned long, madoki_v54_window_blocks(), U16_MAX);
	t->grown = min_t(unsigned long, grown - madoki_v58_prev.grown, U8_MAX);
	t->shrunk = min_t(unsigned long, shrunk - madoki_v58_prev.shrunk,
			  U8_MAX);
	t->loans = min_t(unsigned long, loans - madoki_v58_prev.loans, U8_MAX);
	t->flags = (pressure ? MADOKI_V58_TF_PRESSURE : 0) |
		   (madoki_v54_soft_open() ? MADOKI_V58_TF_SOFT : 0) |
		   (miss ? MADOKI_V58_TF_MISS : 0) |
		   (READ_ONCE(v54.drain) ? MADOKI_V58_TF_DRAIN : 0);
	madoki_v58_prev.absorbed = absorbed;
	madoki_v58_prev.migrated = migrated;
	madoki_v58_prev.soft = soft;
	madoki_v58_prev.loans = loans;
	madoki_v58_prev.grown = grown;
	madoki_v58_prev.shrunk = shrunk;
	WRITE_ONCE(madoki_v58_ring_n, madoki_v58_ring_n + 1);
}

/*
 * A zone at the OOM decision; ok_*: min watermark for the request.
 * #59 (verdict): eligible -- in the request's zonelist; hi_* -- the high
 * watermark, which the kernel's last attempt before a kill uses, under
 * the request's own (Madorki) rule (req) and with Ki counted (ki); cnt_*
 * -- the page count alone against the high watermark (order-0 test of
 * free - (2^order - 1)): all = with Ki and the per-cpu pages, ki = with
 * Ki, over = also with Madorki's metadata; block -- a free_area chunk of
 * the order; withheld -- free pages the request may not count (Ki for
 * movable).
 */
struct madoki_v58_zsnap {
	unsigned long free, min, low, high, lowmem, ha_free, ha_reserved;
	unsigned long pcp, pcp_high;
	bool populated, ok_req, ok_ki;
	bool eligible, managed, hi_req, hi_ki, cnt_all, cnt_ki, cnt_over;
	bool block;
	long withheld;
};

struct madoki_v58_oom {
	u64 t_ns;			/* local_clock() */
	unsigned long call;		/* out_of_memory() calls before */
	gfp_t gfp;
	int order, mt, zidx, max_fit, loan_last;
	bool active, soft_open, pressure, killed, steered;
	u8 verdict, vflags;			/* #59 */
	unsigned long overhead;			/* #59: Madorki metadata pages */
	pid_t pid;
	char comm[TASK_COMM_LEN];
	unsigned long ki, nr_ext, win_start, win_end, reserve;
	unsigned long demand_peak, demand_ewma;
	long outside, loans, loan_fail, loan_fail_wmark, loan_fail_rmqueue;
	struct madoki_v58_zsnap z[MAX_NR_ZONES];
	unsigned long ring_n, ring_len;
	struct madoki_v58_tick ring[MADOKI_V58_TICKS];	/* oldest first */
};

/* Staged and kept under oom_lock; read by debugfs without it. */
static struct madoki_v58_oom madoki_v58_stage;
static struct madoki_v58_oom madoki_v58_ooms[MADOKI_V58_OOM_KEEP];
static unsigned long madoki_v58_oom_calls, madoki_v58_oom_kills;
/* #59, under oom_lock: OOM-path entries (before F5b) and kills by verdict */
static struct madoki_v58_oom madoki_v59_entry;
static unsigned long madoki_v59_entry_verdict[MADOKI_V59_V_NR];
static unsigned long madoki_v59_kill_verdict[MADOKI_V59_V_NR];

static const char * const madoki_v59_verdict_name[MADOKI_V59_V_NR] = {
	"no_space", "wmark_ok", "madorki_withheld", "madorki_ki_frag",
	"linux_frag", "linux_pcp", "unclassified",
};

/* Pages of Madorki's own metadata: the node pool, blk_free, head bitmap. */
static unsigned long madoki_v59_overhead_pages(void)
{
	unsigned long bytes = v54.pool_total * sizeof(struct madoki_v54_ext) +
			      v54.blk_nr * sizeof(u16) +
			      v54.heads.total_words * sizeof(unsigned long);

	return DIV_ROUND_UP(bytes, PAGE_SIZE);
}

/* Some free_area chunk of @order or above (any list; lockless). */
static bool madoki_v59_any_block(struct zone *z, unsigned int order)
{
	unsigned int o;

	for (o = order; o < NR_PAGE_ORDERS; o++)
		if (READ_ONCE(z->free_area[o].nr_free))
			return true;
	return false;
}

/*
 * The verdict.  The line is the high watermark: right before out_of_memory()
 * the kernel tries once more at it, so a kernel without Madorki holding
 * exactly this free memory (Ki pages as ordinary free pages) kills unless
 * some eligible zone is above it.  At a real capacity edge the zones sit
 * within a few dozen pages of min, above or below, and far below high.
 * First match:
 *  no_space         even with Ki counted no zone is above the line: memory
 *                   is insufficient, as it would be without Madorki (flag
 *                   overhead: Madorki's metadata would lift a zone over it);
 *  linux_pcp        as no_space, but the per-cpu pages would lift a zone
 *                   over the line (they are not in the watermark count);
 * otherwise a kernel without Madorki would not kill here, so the kill is an
 * allocation error:
 *  madorki_withheld a movable request is over the line with Ki counted but
 *                   not under its own rule;
 *  madorki_ki_frag  steered, order > 0: Ki holds 2^order pages but no
 *                   aligned run of the order, and no zone has a chunk of it;
 *  linux_frag       order > 0, no chunk of the order anywhere;
 *  wmark_ok         the request's own rule is over the line (a race, or a
 *                   retry that failed);
 *  unclassified     anything else (must not happen).
 */
static void madoki_v59_verdict(struct madoki_v58_oom *o)
{
	bool all = false, cki = false, over = false, req = false;
	bool block = false, wh = false;
	int i, v;

	o->vflags = 0;
	for (i = 0; i < MAX_NR_ZONES; i++) {
		struct madoki_v58_zsnap *z = &o->z[i];

		if (!z->populated || !z->eligible)
			continue;
		all |= z->cnt_all;
		cki |= z->cnt_ki;
		over |= z->cnt_over;
		req |= z->hi_req;
		block |= z->block;
		if (!o->steered && z->withheld > 0 && z->hi_ki && !z->hi_req)
			wh = true;
	}
	if (o->steered && o->order && o->max_fit >= o->order)
		block = true;		/* Ki could serve the order */
	if (!cki) {
		if (all) {
			v = MADOKI_V59_V_LINUX_PCP;
		} else {
			v = MADOKI_V59_V_NO_SPACE;
			if (over)
				o->vflags |= MADOKI_V59_VF_OVERHEAD;
		}
	} else if (wh) {
		v = MADOKI_V59_V_WITHHELD;
	} else if (o->order && !block) {
		v = o->steered && o->ki >= (1UL << o->order) ?
		    MADOKI_V59_V_KI_FRAG : MADOKI_V59_V_LINUX_FRAG;
	} else if (req) {
		v = MADOKI_V59_V_WMARK_OK;
	} else {
		v = MADOKI_V59_V_UNCLASSIFIED;
	}
	o->verdict = v;
}

/*
 * Fill @o (everything but the tick ring) and decide its verdict.  oom_lock
 * held; nothing is allocated.
 */
static void madoki_v59_snap(struct madoki_v58_oom *o, gfp_t gfp,
			    unsigned int order, const struct alloc_context *ac)
{
	pg_data_t *pgdat = NODE_DATA(0);
	unsigned int rflags = ALLOC_WMARK_MIN | madoki_v54_alloc_flags(gfp);
	long adj = (1L << order) - 1;
	struct zoneref *zr;
	struct zone *zone;
	int i, cpu;

	memset(o, 0, offsetof(struct madoki_v58_oom, ring));
	o->t_ns = local_clock();
	o->call = madoki_v58_oom_calls;
	o->gfp = gfp;
	o->order = order;
	o->mt = ac->migratetype;
	o->zidx = ac->highest_zoneidx;
	o->steered = madoki_v58_steered(ac->migratetype);
	o->pid = current->pid;
	strscpy(o->comm, current->comm, sizeof(o->comm));
	o->loan_last = READ_ONCE(madoki_v58_loan_last);
#ifdef CONFIG_CMA
	if (ac->migratetype == MIGRATE_MOVABLE)
		rflags |= ALLOC_CMA;
#endif
	for_each_zone_zonelist_nodemask(zone, zr, ac->zonelist,
					ac->highest_zoneidx, ac->nodemask)
		if (zone_to_nid(zone) == 0)
			o->z[zone_idx(zone)].eligible = true;
	o->active = READ_ONCE(v54.active);
	if (o->active && v54.zone)
		o->overhead = madoki_v59_overhead_pages();
	for (i = 0; i < MAX_NR_ZONES; i++) {
		struct zone *z = &pgdat->node_zones[i];
		struct madoki_v58_zsnap *s = &o->z[i];
		long all;

		if (!populated_zone(z))
			continue;
		s->populated = true;
		s->managed = o->active && z == v54.zone;
		s->free = zone_page_state_snapshot(z, NR_FREE_PAGES);
		s->min = min_wmark_pages(z);
		s->low = low_wmark_pages(z);
		s->high = high_wmark_pages(z);
		s->lowmem = z->lowmem_reserve[ac->highest_zoneidx];
		s->ha_free = READ_ONCE(z->nr_free_highatomic);
		s->ha_reserved = READ_ONCE(z->nr_reserved_highatomic);
		for_each_online_cpu(cpu) {
			struct per_cpu_pages *pcp =
				per_cpu_ptr(z->per_cpu_pageset, cpu);

			s->pcp += READ_ONCE(pcp->count);
			s->pcp_high += READ_ONCE(pcp->high);
		}
		s->ok_req = __zone_watermark_ok(z, order, s->min,
						ac->highest_zoneidx, rflags,
						s->free);
		s->ok_ki = __zone_watermark_ok(z, order, s->min,
					       ac->highest_zoneidx,
					       rflags | ALLOC_MADOKI, s->free);
		s->hi_req = __zone_watermark_ok(z, order, s->high,
						ac->highest_zoneidx, rflags,
						s->free);
		s->hi_ki = __zone_watermark_ok(z, order, s->high,
					       ac->highest_zoneidx,
					       rflags | ALLOC_MADOKI, s->free);
		all = (long)(s->free + s->pcp) - adj;
		s->cnt_all = __zone_watermark_ok(z, 0, s->high,
						 ac->highest_zoneidx,
						 rflags | ALLOC_MADOKI, all);
		s->cnt_ki = __zone_watermark_ok(z, 0, s->high,
						ac->highest_zoneidx,
						rflags | ALLOC_MADOKI,
						(long)s->free - adj);
		s->cnt_over = s->managed &&
			      __zone_watermark_ok(z, 0, s->high,
						  ac->highest_zoneidx,
						  rflags | ALLOC_MADOKI,
						  all + (long)o->overhead);
		s->block = madoki_v59_any_block(z, order);
		s->withheld = madoki_v54_unusable_free(z, rflags);
	}
	o->loans = atomic_long_read(&v54.loans);
	o->loan_fail = atomic_long_read(&v54.loan_fail);
	o->loan_fail_wmark = atomic_long_read(&v54.loan_fail_wmark);
	o->loan_fail_rmqueue = atomic_long_read(&v54.loan_fail_rmqueue);
	if (o->active && v54.zone) {
		o->ki = READ_ONCE(v54.nr_free);
		o->nr_ext = READ_ONCE(v54.nr_ext);
		o->max_fit = READ_ONCE(v54.max_fit);
		o->win_start = READ_ONCE(v54.win_start);
		o->win_end = READ_ONCE(v54.win_end);
		o->reserve = madoki_v54_reserve();
		o->demand_peak = READ_ONCE(v54.demand_peak);
		o->demand_ewma = READ_ONCE(v54.demand_ewma);
		o->outside = zone_page_state_snapshot(v54.zone, NR_FREE_PAGES) -
			     (long)o->ki;
		o->soft_open = madoki_v54_soft_open();
		o->pressure = madoki_v54_pressure(v54.zone);
	} else {
		o->max_fit = -1;
	}
	madoki_v59_verdict(o);
}

/*
 * #59: __alloc_pages_may_oom(), oom_lock held, about to try the F5b drain
 * and then kill: count the verdict of every entry, so entries minus kills
 * shows what the drain and its retry rescued.
 */
static void madoki_v59_oom_entry(gfp_t gfp, unsigned int order,
				 const struct alloc_context *ac)
{
	if (!READ_ONCE(v54.active))
		return;
	madoki_v59_snap(&madoki_v59_entry, gfp, order, ac);
	madoki_v59_entry_verdict[madoki_v59_entry.verdict]++;
}

/*
 * __alloc_pages_may_oom(), oom_lock held, right before out_of_memory():
 * what every zone, Ki and the worker looked like when the kernel decided
 * that reclaim had failed.  Nothing is allocated.
 */
static void madoki_v58_oom_stage(gfp_t gfp, unsigned int order,
				 const struct alloc_context *ac)
{
	struct madoki_v58_oom *o = &madoki_v58_stage;
	unsigned long n, k;

	madoki_v59_snap(o, gfp, order, ac);
	n = READ_ONCE(madoki_v58_ring_n);
	o->ring_n = n;
	o->ring_len = min_t(unsigned long, n, MADOKI_V58_TICKS);
	for (k = 0; k < o->ring_len; k++)
		o->ring[k] = madoki_v58_ring[(n - o->ring_len + k) %
					     MADOKI_V58_TICKS];
}

/* After out_of_memory(): keep and print the staged record of a kill. */
static void madoki_v58_oom_commit(bool killed)
{
	static char zl[MAX_NR_ZONES * 224];	/* oom_lock held */
	struct madoki_v58_oom *o = &madoki_v58_stage;
	int i, len = 0;

	madoki_v58_oom_calls++;
	if (!killed)
		return;
	o->killed = true;
	madoki_v59_kill_verdict[o->verdict]++;
	if (madoki_v58_oom_kills < MADOKI_V58_OOM_KEEP)
		madoki_v58_ooms[madoki_v58_oom_kills] = *o;
	madoki_v58_oom_kills++;
	zl[0] = 0;
	for (i = 0; i < MAX_NR_ZONES; i++) {
		struct madoki_v58_zsnap *s = &o->z[i];

		if (s->populated)
			len += scnprintf(zl + len, sizeof(zl) - len,
				" %s:free=%lu,min=%lu,lowres=%lu,ha=%lu,pcp=%lu/%lu,ok=%d/%d,elig=%d,hi=%d/%d,cnt=%d%d%d,blk=%d,wh=%ld,high=%lu",
				NODE_DATA(0)->node_zones[i].name, s->free,
				s->min, s->lowmem, s->ha_free, s->pcp,
				s->pcp_high, s->ok_req, s->ok_ki, s->eligible,
				s->hi_req, s->hi_ki, s->cnt_all, s->cnt_ki,
				s->cnt_over, s->block, s->withheld, s->high);
	}
	pr_warn("madoki_v58 oom: kill=%lu call=%lu t_ns=%llu gfp=%#x(%pGg) order=%d mt=%d zidx=%d comm=%s pid=%d active=%d ki=%lu ext=%lu fit=%d win=%lu-%lu reserve=%lu peak=%lu ewma=%lu outside=%ld soft_open=%d pressure=%d loans=%ld loan_fail=%ld lf_wmark=%ld lf_rmqueue=%ld loan_last=%d ticks=%lu verdict=%s vflags=%#x steered=%d overhead=%lu\n",
		madoki_v58_oom_kills, o->call, o->t_ns, o->gfp, &o->gfp,
		o->order, o->mt, o->zidx, o->comm, o->pid, o->active, o->ki,
		o->nr_ext, o->max_fit, o->win_start, o->win_end, o->reserve,
		o->demand_peak, o->demand_ewma, o->outside, o->soft_open,
		o->pressure, o->loans, o->loan_fail, o->loan_fail_wmark,
		o->loan_fail_rmqueue, o->loan_last, o->ring_n,
		madoki_v59_verdict_name[o->verdict], o->vflags, o->steered,
		o->overhead);
	pr_warn("madoki_v58 oomz: kill=%lu%s\n", madoki_v58_oom_kills, zl);
}

/*
 * #58 F5b (oom_drain): __alloc_pages_may_oom(), oom_lock held, the loan
 * failed and a task is about to be killed.  Per-cpu pages are not in
 * NR_FREE_PAGES; the slowpath drains them once after direct reclaim, but
 * the lists refill before the decision (POST57 Q3: Normal 368 kB below
 * min with 17.9 MB on its per-cpu lists).  If some zone the request may
 * use would meet its min watermark with them, drain and retry once before
 * killing (movable requests as a loan, see below).  Sleepable context:
 * the OOM path is reached only with direct reclaim.
 */
static struct page *madoki_v58_oom_drain_retry(gfp_t gfp, unsigned int order,
						const struct alloc_context *ac)
{
	struct zoneref *z;
	struct zone *zone;
	struct page *page;
	bool worth = false;

	if (!READ_ONCE(madoki_v58_oom_drain) || !READ_ONCE(v54.active))
		return NULL;
	for_each_zone_zonelist_nodemask(zone, z, ac->zonelist,
					ac->highest_zoneidx, ac->nodemask) {
		unsigned long pcp = 0;
		int cpu;

		for_each_online_cpu(cpu)
			pcp += READ_ONCE(per_cpu_ptr(zone->per_cpu_pageset,
						     cpu)->count);
		if (zone_page_state_snapshot(zone, NR_FREE_PAGES) + pcp >
		    min_wmark_pages(zone) +
		    zone->lowmem_reserve[ac->highest_zoneidx]) {
			worth = true;
			break;
		}
	}
	if (!worth)
		return NULL;
	atomic_long_inc(&v54.oom_drains);
	drain_all_pages(NULL);
	/*
	 * A movable request retries as a counted loan (all of Ki at the min
	 * watermark): the zone may meet min only with the window's reserve
	 * counted -- 14 of 72 #58 debug kills (O2: 6, O3: 8) -- and a loan is
	 * what the window gives before a kill.  Others retry with their own
	 * flags.
	 */
	if (ac->migratetype == MIGRATE_MOVABLE)
		page = madoki_v54_try_loan(gfp | __GFP_HARDWALL, order,
					   ALLOC_CPUSET, ac);
	else
		page = get_page_from_freelist((gfp | __GFP_HARDWALL) &
					      ~__GFP_DIRECT_RECLAIM, order,
					      ALLOC_WMARK_MIN | ALLOC_CPUSET |
					      madoki_v54_alloc_flags(gfp), ac);
	if (page)
		atomic_long_inc(&v54.oom_drain_rescues);
	return page;
}

/*
 * get_page_from_freelist(): the managed zone failed the watermark @mark.
 * Movable: would it have passed with Ki counted (memory withheld)?
 * Non-movable: the request leaves the zone (its Ki may still fit it).
 */
static void madoki_v58_wmark_fail(struct zone *zone, unsigned int order,
				  unsigned long mark,
				  const struct alloc_context *ac,
				  unsigned int alloc_flags)
{
	int mt = ac->migratetype;

	if (!madoki_v54_tracking(zone))
		return;
	if (mt == MIGRATE_MOVABLE) {
		if (!(alloc_flags & (ALLOC_MADOKI | ALLOC_OOM |
				     ALLOC_NO_WATERMARKS)) &&
		    __zone_watermark_ok(zone, order, mark, ac->highest_zoneidx,
					alloc_flags | ALLOC_MADOKI,
					zone_page_state(zone, NR_FREE_PAGES)))
			atomic_long_inc(&v54.withheld[min_t(unsigned int,
				alloc_flags & ALLOC_WMARK_MASK, WMARK_HIGH)]);
		return;
	}
	if (mt == MIGRATE_UNMOVABLE || mt == MIGRATE_RECLAIMABLE) {
		int i = mt == MIGRATE_RECLAIMABLE;

		atomic_long_add(1UL << order, &v54.wmark_skip[i]);
		if (READ_ONCE(v54.max_fit) >= (int)order)
			atomic_long_add(1UL << order, &v54.wmark_skip_kifit[i]);
	}
}

/* __rmqueue()/rmqueue_buddy(), zone->lock held: a non-Ki outcome. */
static inline void madoki_v58_leave(struct zone *zone, int migratetype,
				    unsigned int order, int why)
{
	if ((migratetype != MIGRATE_UNMOVABLE &&
	     migratetype != MIGRATE_RECLAIMABLE) || !madoki_v54_tracking(zone))
		return;
	v54.leave[migratetype == MIGRATE_RECLAIMABLE][why] += 1UL << order;
}

/*
 * filemap_add_folio(): page cache entering the managed zone, inside or
 * outside the window, for block device hosts (GFP_USER, LRU pages that
 * the allocator places as unmovable) and for every other mapping.
 */
void madoki_v58_note_pagecache(struct address_space *mapping,
			       struct folio *folio)
{
	struct inode *host = mapping->host;
	bool bdev;

	if (!READ_ONCE(v54.active) || folio_zone(folio) != v54.zone)
		return;
	bdev = host && S_ISBLK(host->i_mode);
	atomic_long_add(folio_nr_pages(folio),
			&v54.pagecache[bdev][madoki_v54_in_window(
						folio_pfn(folio))]);
}

/*
 * #58 M5: block-device page cache is allocated with the mapping's GFP_USER
 * (block/bdev.c), unmovable by label although it is LRU, reclaimable and
 * migratable (def_blk_aops.migrate_folio), so Ki served it as unmovable:
 * in the #58 debug smoke 54 % of the window's unmovable pages were raw
 * block-device reads.  While Madorki is on, the read-side allocations of
 * such mappings (readahead, filemap_create_folio) get __GFP_MOVABLE.
 * Metadata read through getblk keeps its own gfp (sb_bread_unmovable is
 * untouched), and the mapping's gfp is not changed.  Knob bdev_movable.
 */
gfp_t madoki_v58_pagecache_gfp(struct address_space *mapping, gfp_t gfp)
{
	struct inode *host = mapping->host;

	if (!READ_ONCE(madoki_v58_bdev_movable) || !READ_ONCE(v54.active) ||
	    (gfp & __GFP_MOVABLE) || !host || !S_ISBLK(host->i_mode) ||
	    !mapping->a_ops->migrate_folio)
		return gfp;
	atomic_long_inc(&v54.bdev_movable);
	return gfp | __GFP_MOVABLE;
}

static const char * const madoki_v58_leave_name[MADOKI_V58_LEAVE_NR] = {
	"smallest", "claim", "steal", "last", "spill", "fail", "ha_first",
	"ha_after", "near", "near_claim",
};

static const char * const madoki_v58_ls_name[MADOKI_V58_LS_NR] = {
	"inactive", "type", "order", "noctx", "strict", "empty", "worker",
	"wmark", "rmqueue", "off",
};

static void madoki_v58_show_tick(struct seq_file *m,
				 const struct madoki_v58_tick *t)
{
	seq_printf(m, "%u %u %u %u %u %u %u %u %u %u %u %#x %u\n", t->t_ms,
		   t->outside, t->ki, t->reserve, t->missed, t->absorbed,
		   t->migrated, t->soft, t->blocks, t->grown, t->shrunk,
		   t->flags, t->loans);
}

#define MADOKI_V58_TICK_HDR \
	"t_ms outside ki reserve missed absorbed migrated soft blocks grown shrunk flags loans\n"

static int madoki_v58_ticks_show(struct seq_file *m, void *v)
{
	unsigned long n = READ_ONCE(madoki_v58_ring_n), k, len;

	len = min_t(unsigned long, n, MADOKI_V58_TICKS);
	seq_printf(m, "ticks %lu kept %lu flags: 1 pressure 2 soft_open 4 miss 8 drain\n",
		   n, len);
	seq_puts(m, MADOKI_V58_TICK_HDR);
	for (k = 0; k < len; k++)
		madoki_v58_show_tick(m, &madoki_v58_ring[(n - len + k) %
							 MADOKI_V58_TICKS]);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(madoki_v58_ticks);

static int madoki_v58_oom_show(struct seq_file *m, void *v)
{
	unsigned long kills = READ_ONCE(madoki_v58_oom_kills), k, j;
	int i;

	seq_printf(m, "oom_calls %lu oom_kills %lu kept %lu\n",
		   READ_ONCE(madoki_v58_oom_calls), kills,
		   min_t(unsigned long, kills, MADOKI_V58_OOM_KEEP));
	for (k = 0; k < min_t(unsigned long, kills, MADOKI_V58_OOM_KEEP); k++) {
		const struct madoki_v58_oom *o = &madoki_v58_ooms[k];

		seq_printf(m, "=== kill %lu call=%lu t_ns=%llu gfp=%#x(%pGg) order=%d mt=%d zidx=%d comm=%s pid=%d\n",
			   k + 1, o->call, o->t_ns, o->gfp, &o->gfp, o->order,
			   o->mt, o->zidx, o->comm, o->pid);
		seq_printf(m, "verdict %s vflags %#x steered %d overhead %lu\n",
			   madoki_v59_verdict_name[o->verdict], o->vflags,
			   o->steered, o->overhead);
		seq_printf(m, "madoki active=%d ki=%lu ext=%lu fit=%d win=%lu-%lu reserve=%lu peak=%lu ewma=%lu outside=%ld soft_open=%d pressure=%d loans=%ld loan_fail=%ld lf_wmark=%ld lf_rmqueue=%ld loan_last=%d\n",
			   o->active, o->ki, o->nr_ext, o->max_fit,
			   o->win_start, o->win_end, o->reserve,
			   o->demand_peak, o->demand_ewma, o->outside,
			   o->soft_open, o->pressure, o->loans, o->loan_fail,
			   o->loan_fail_wmark, o->loan_fail_rmqueue,
			   o->loan_last);
		for (i = 0; i < MAX_NR_ZONES; i++) {
			const struct madoki_v58_zsnap *s = &o->z[i];

			if (!s->populated)
				continue;
			seq_printf(m, "zone %s free=%lu min=%lu low=%lu high=%lu lowmem_reserve=%lu ha_free=%lu ha_reserved=%lu pcp=%lu pcp_high=%lu ok_req=%d ok_ki=%d eligible=%d hi_req=%d hi_ki=%d cnt_all=%d cnt_ki=%d cnt_over=%d block=%d withheld=%ld\n",
				   NODE_DATA(0)->node_zones[i].name, s->free,
				   s->min, s->low, s->high, s->lowmem,
				   s->ha_free, s->ha_reserved, s->pcp,
				   s->pcp_high, s->ok_req, s->ok_ki,
				   s->eligible, s->hi_req, s->hi_ki,
				   s->cnt_all, s->cnt_ki, s->cnt_over,
				   s->block, s->withheld);
		}
		seq_printf(m, "ring ticks=%lu kept=%lu\n", o->ring_n,
			   o->ring_len);
		seq_puts(m, MADOKI_V58_TICK_HDR);
		for (j = 0; j < o->ring_len; j++)
			madoki_v58_show_tick(m, &o->ring[j]);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(madoki_v58_oom);

/*
 * #58 F4 (grow_guard): evacuation moves free memory from the outside into
 * the window (a target outside, the source page freed to Ki).  Under
 * pressure (outside below its high watermark) that takes memory movable
 * requests need now, so no target is allocated then; migrate_range()
 * stops at the -ENOMEM and the pages stay for a later tick.
 */
static struct folio *madoki_v58_evac_target(struct folio *src,
					    unsigned long private)
{
	if (READ_ONCE(madoki_v58_grow_guard) && madoki_v54_pressure(v54.zone)) {
		v54.evac_target_refused++;
		return NULL;
	}
	return alloc_migration_target(src, private);
}

/*
 * Migrate the movable pages of [start, end) out of the window.  Targets
 * come from the normal movable path (never the window) without direct
 * reclaim: maintenance only uses memory that is already free.  #60: pages
 * that still fail after three passes are put back and the scan goes on,
 * so one pinned page no longer leaves the rest of the range in place (the
 * result is then -EBUSY).  @mode and @gfp (isolation) are the worker's
 * MIGRATE_SYNC and GFP_KERNEL, or a request's (madoki_v60_migrate_req());
 * @target_gfp is added to the targets' mask.
 */
static int __madoki_v54_migrate_range(struct zone *zone, unsigned long start,
				      unsigned long end, enum migrate_mode mode,
				      gfp_t gfp, gfp_t target_gfp,
				      unsigned long *migrated)
{
	struct compact_control cc = {
		.nr_migratepages = 0,
		.order = -1,
		.zone = zone,
		.mode = mode,
		.ignore_skip_hint = true,
		.no_set_skip_hint = true,
		.gfp_mask = gfp | __GFP_NOWARN,
		.alloc_contig = true,
	};
	struct migration_target_control mtc = {
		.nid = zone_to_nid(zone),
		.gfp_mask = (GFP_HIGHUSER_MOVABLE & ~__GFP_DIRECT_RECLAIM) |
			    __GFP_NOWARN | target_gfp,
		.reason = MR_COMPACTION,
	};
	unsigned long pfn = start;
	unsigned int succeeded;
	int ret, err = 0, tries = 0;
	bool busy = false;

	*migrated = 0;
	INIT_LIST_HEAD(&cc.migratepages);
	while (pfn < end || !list_empty(&cc.migratepages)) {
		if (fatal_signal_pending(current)) {
			err = -EINTR;
			break;
		}
		if (list_empty(&cc.migratepages)) {
			cc.nr_migratepages = 0;
			ret = isolate_migratepages_range(&cc, pfn, end);
			if (ret && ret != -EAGAIN) {
				err = ret;
				break;
			}
			pfn = cc.migrate_pfn;
			tries = 0;
		} else if (++tries == 3) {
			/* pinned or busy: they stay, the rest of the range goes */
			putback_movable_pages(&cc.migratepages);
			busy = true;
			continue;
		}
		succeeded = 0;
		ret = migrate_pages(&cc.migratepages, madoki_v58_evac_target,
				    NULL, (unsigned long)&mtc, cc.mode,
				    MR_COMPACTION, &succeeded);
		*migrated += succeeded;
		if (ret == -ENOMEM) {
			err = ret;
			break;
		}
	}
	putback_movable_pages(&cc.migratepages);
	return err ? err : busy ? -EBUSY : 0;
}

/* The worker's migration: every LRU batch drained and off, MIGRATE_SYNC. */
static int madoki_v54_migrate_range(struct zone *zone, unsigned long start,
				    unsigned long end, unsigned long *migrated)
{
	int ret;

	lru_cache_disable();
	ret = __madoki_v54_migrate_range(zone, start, end, MIGRATE_SYNC,
					 GFP_KERNEL, 0, migrated);
	lru_cache_enable();
	return ret;
}

/*
 * Evacuate window blocks (worker); the caller drains the per-cpu lists
 * once for all blocks it evacuated (migrated-out source pages are freed
 * there first).  Returns the pages migrated.
 */
static unsigned long madoki_v54_evacuate(struct zone *zone,
					 unsigned long start, unsigned long end)
{
	unsigned long migrated;
	int ret;

	v54.evac_calls++;
	ret = madoki_v54_migrate_range(zone, start, end, &migrated);
	v54.migrated_pages += migrated;
	if (!ret)
		v54.evac_ret_ok++;
	else if (ret == -EBUSY)
		v54.evac_ret_busy++;
	else
		v54.evac_ret_other++;
	return migrated;
}

static void madoki_v54_drain(struct zone *zone)
{
	v54.drains++;
	drain_all_pages(zone);
}

/* ------------------------------------------------------------------ */
/* #60: per-request extension -- evacuation, the worker's share, hook   */

/*
 * Migrate the movable pages of the blocks [s, e) a request added, in the
 * request's own context, as direct compaction does: PF_MEMALLOC (folios
 * are only trylocked, nothing reclaims), MIGRATE_SYNC_LIGHT (no wait for
 * writeback), a NOFS request isolates only pages without a mapping (anon),
 * and the targets take no reserve.  Only this CPU's LRU batch is drained,
 * unless @all.
 */
static unsigned long madoki_v60_migrate_req(struct zone *zone, unsigned long s,
					    unsigned long e, gfp_t gfp, bool all)
{
	unsigned int noreclaim;
	unsigned long migrated;

	if (all)
		lru_add_drain_all();
	else
		lru_add_drain();
	noreclaim = memalloc_noreclaim_save();
	__madoki_v54_migrate_range(zone, s, e, MIGRATE_SYNC_LIGHT,
				   gfp & __GFP_FS ? GFP_KERNEL : GFP_NOFS,
				   __GFP_NOMEMALLOC, &migrated);
	memalloc_noreclaim_restore(noreclaim);
	lru_add_drain();	/* what failed was put back into this batch */
	return migrated;
}

/*
 * Movable pages of the block at @blk as rule 4 counts what stays after an
 * evacuation: those madoki_v54_scan_block() sees (LRU, movable_ops,
 * hugetlb) and user pages off the LRU for the moment -- put back into a
 * per-cpu LRU batch after a failed migration, or isolated by someone
 * else -- which it would count as unmovable.  *@occ: the occupied pages
 * (unmovable, reserved).  Lockless.
 */
static unsigned long madoki_v60_movable(unsigned long blk, unsigned long *occ)
{
	struct madoki_v54_blkscan b;
	unsigned long pfn, off = 0;

	madoki_v54_scan_block(blk, &b);
	for (pfn = blk; b.unmovable && pfn < blk + pageblock_nr_pages; pfn++) {
		struct page *page = pfn_to_page(pfn), *head = compound_head(page);

		if (!page_ref_count(head) || PageReserved(page) ||
		    PageOffline(page) || PageSlab(head) || PageTable(page) ||
		    PageLRU(head) || PageHuge(head) || __PageMovable(head))
			continue;
		if (PageAnon(head) || READ_ONCE(head->mapping))
			off++;
	}
	off = min(off, b.unmovable);
	if (occ)
		*occ = b.unmovable - off + b.reserved;
	return b.movable + off;
}

/*
 * After the evacuation of the blocks [s, e) (rule 4): a block with movable
 * pages left (blocked: pinned, busy, under writeback, in an LRU batch, or
 * no target) goes on the pending list and counts as mixed; occupied pages
 * stay, and a block holding only those is not mixed.  Adds to @r.
 */
static void madoki_v60_note_left(struct zone *zone, unsigned long s,
				 unsigned long e, struct madoki_v60_xrec *r)
{
	unsigned long blk, flags, mov, occ;

	for (blk = s; blk < e; blk += pageblock_nr_pages) {
		mov = madoki_v60_movable(blk, &occ);
		r->blocked += mov;
		r->unmov += occ;
		if (mov) {
			r->mixed++;
			spin_lock_irqsave(&zone->lock, flags);
			if (madoki_v54_in_window(blk))
				madoki_v60_pend_add_locked(blk, false);
			spin_unlock_irqrestore(&zone->lock, flags);
		} else if (occ) {
			r->uocc++;
		} else {
			r->clean++;
		}
	}
}

/*
 * The node pool for @blocks more blocks.  In a request's context (@req)
 * its allocation does no I/O: the request may hold filesystem or block
 * locks (GFP_NOFS, GFP_NOIO) that reclaim would need.
 */
static bool madoki_v60_pool_ensure(struct zone *zone, unsigned long blocks,
				   bool req)
{
	unsigned int noio = req ? memalloc_noio_save() : 0;
	bool ok;

	ok = madoki_v54_pool_ensure(zone, madoki_v54_window_blocks() + blocks);
	if (req)
		memalloc_noio_restore(noio);
	return ok;
}

/*
 * Extend the window for one request of 2^order pages Ki cannot fit (rules
 * 2-4): plan the fewest blocks at the free edge, add them, drain the
 * per-cpu lists (their free pages join Ki), migrate every movable page out
 * of them, and record what stayed.  If the run is still blocked, a request
 * retries once with every CPU's LRU batch drained; then the plan starts
 * again from the new edge -- the next block -- with at most
 * MADOKI_V60_MAX_BLOCKS blocks to migrate in all.  @kind: MADOKI_V60_X_SYNC, the request in its own
 * context (@gfp), or MADOKI_V60_X_WORKER, the worker for a queued miss.
 * Returns whether Ki fits the order at the end.
 */
static bool madoki_v60_extend(struct zone *zone, unsigned int order,
			      gfp_t gfp, int kind)
{
	struct madoki_v60_xrec r = {
		.ns = local_clock(),
		.pid = current->pid,
		.kind = kind,
		.order = order,
	};
	unsigned long flags, mov_added = 0, lo, hi, blocked, gen;
	unsigned long race = 0, replans = 0, drain_all = 0;
	unsigned long noplan = 0, nopool = 0, signal = 0, cached = 0;
	bool req = kind == MADOKI_V60_X_SYNC, all = false, ok;
	struct madoki_v60_scan *s;
	struct madoki_v60_plan p;
	int pass;

	for (pass = 0; pass < MADOKI_V60_PASSES; pass++) {
		if (READ_ONCE(v54.max_fit) >= (int)order) {
			r.fit = 1;
			break;
		}
		if (!READ_ONCE(v54.active) || READ_ONCE(v54.disabling))
			break;
		if (fatal_signal_pending(current)) {
			signal++;
			break;
		}
		if (r.blocks)
			replans++;
		/* a plan just failed for this window and order: fall back */
		gen = READ_ONCE(v54.gen);
		if (gen == READ_ONCE(v54.x_fail_gen) &&
		    order >= READ_ONCE(v54.x_fail_order) &&
		    time_before(jiffies, READ_ONCE(v54.x_fail_at) + HZ)) {
			cached++;
			break;
		}
		/* per-cpu free pages show as free buddy pages to the plan */
		drain_all_pages(zone);
		s = get_cpu_ptr(&madoki_v60_pcpu_scan);
		s->claim = false;
		ok = madoki_v60_plan(zone, order, s, ULONG_MAX,
				     MADOKI_V60_MAX_BLOCKS - mov_added, false, &p);
		put_cpu_ptr(&madoki_v60_pcpu_scan);
		if (!ok) {
			noplan++;
			break;
		}
		if (!r.passes) {
			r.side = p.side;
			r.edge = p.edge;
		}
		r.passes++;
		r.run = p.run;
		if (!p.blocks)
			continue;	/* the run is in the window: Ki fits it */
		if (!madoki_v60_pool_ensure(zone, p.blocks, req)) {
			nopool++;
			break;
		}
		spin_lock_irqsave(&zone->lock, flags);
		ok = madoki_v60_commit_locked(zone, &p, req ? MADOKI_V57_EV_SYNC :
						       MADOKI_V57_EV_ASYNC);
		if (ok && req)
			v54.expand_sync += p.blocks;
		else if (ok)
			v54.expand_async += p.blocks;
		spin_unlock_irqrestore(&zone->lock, flags);
		if (!ok) {
			race++;		/* the edge moved: plan again */
			continue;
		}
		mov_added += p.mov_blocks;
		r.blocks += p.blocks;
		r.movable += p.movable;
		lo = p.side ? p.edge - (p.blocks << pageblock_order) : p.edge;
		hi = lo + (p.blocks << pageblock_order);
		drain_all_pages(zone);
		if (p.movable) {
			r.migrated += req ?
				madoki_v60_migrate_req(zone, lo, hi, gfp, false) :
				madoki_v54_evacuate(zone, lo, hi);
			if (req && !all && READ_ONCE(v54.max_fit) < (int)order) {
				all = true;
				drain_all++;
				r.migrated += madoki_v60_migrate_req(zone, lo, hi,
								     gfp, true);
			}
			/* with ki_strict=0 the sources went to per-cpu lists */
			if (!READ_ONCE(madoki_v54_ki_strict))
				drain_all_pages(zone);
		}
		blocked = r.blocked;
		madoki_v60_note_left(zone, lo, hi, &r);
		if (r.blocked > blocked)
			madoki_v54_kick();	/* the worker retries them */
	}
	r.us = div_u64(local_clock() - r.ns, NSEC_PER_USEC);
	spin_lock_irqsave(&zone->lock, flags);
	if (r.fit && !r.blocks)
		v54.x_waited++;
	v54.x_race += race;
	v54.x_replans += replans;
	v54.x_lru_drain_all += drain_all;
	v54.x_stop_noplan += noplan;
	v54.x_stop_cached += cached;
	v54.x_stop_pool += nopool;
	v54.x_stop_signal += signal;
	if (noplan) {
		/* no run of this order means none of a larger one either */
		if (gen != v54.x_fail_gen || order < v54.x_fail_order)
			WRITE_ONCE(v54.x_fail_order, order);
		WRITE_ONCE(v54.x_fail_gen, gen);
		WRITE_ONCE(v54.x_fail_at, jiffies);
	}
	madoki_v60_log_locked(&r);
	spin_unlock_irqrestore(&zone->lock, flags);
	return r.fit;
}

/* A slot for current among the request-context extensions, or -1. */
static int madoki_v60_enter(void)
{
	int i;

	for (i = 0; i < MADOKI_V60_SLOTS; i++)
		if (!cmpxchg(&v54.x_task[i], NULL, current)) {
			atomic_inc(&v54.x_active);
			/* pairs with madoki_v54_disable(): see disabling or be seen */
			smp_mb__after_atomic();
			return i;
		}
	return -1;
}

static void madoki_v60_exit(int slot)
{
	WRITE_ONCE(v54.x_task[slot], NULL);
	atomic_dec(&v54.x_active);
	wake_up_var(&v54.x_active);
}

/*
 * Whether a request may extend the window in its own context: it may
 * sleep and do I/O (as direct compaction needs), it is neither reclaim or
 * compaction (PF_MEMALLOC) nor the worker, and the worker exists (before
 * early_initcall, boot requests only claim).
 */
static bool madoki_v60_can_sleep(gfp_t gfp)
{
	return gfpflags_allow_blocking(gfp) && (gfp & __GFP_IO) && in_task() &&
	       !(current->flags & PF_MEMALLOC) && READ_ONCE(v54.wq) &&
	       current_work() != &v54.work.work;
}

/*
 * get_page_from_freelist(), before the watermark test of the managed zone.
 * Rule 1: nothing to do while Ki fits the order.  Otherwise a steered
 * request extends the window: in its own context if it may sleep (once the
 * zone passes its order-0 watermark -- below it, more blocks cannot serve
 * the request), else only by a claim of free pages, queueing its order for
 * the worker when that fails.  At most one extension per request (@fix1).
 * An extension in flight may already give the run: wait a little for it.
 */
static void madoki_v60_request(struct zone *zone, unsigned int order,
			       gfp_t gfp, unsigned int alloc_flags,
			       const struct alloc_context *ac)
{
	struct madoki_fix1_request_ctx *fix1 = ac->madoki_fix1;
	unsigned long flags, mark;
	int slot;

	if (!madoki_v54_tracking(zone) ||
	    !madoki_v58_steered(ac->migratetype) || order > MAX_PAGE_ORDER ||
	    READ_ONCE(v54.max_fit) >= (int)order ||
	    READ_ONCE(v54.disabling) || (fix1 && fix1->v60_tried))
		return;
	if (madoki_v60_extending()) {
		/* an allocation of the extension itself: no recursion */
		atomic_long_inc(&v54.x_nested);
		if (fix1)
			fix1->v60_tried = true;
		return;
	}
	if (!madoki_v60_can_sleep(gfp)) {
		atomic_long_inc(&v54.x_skip_ctx);
		spin_lock_irqsave(&zone->lock, flags);
		if (v54.active && v54.max_fit < (int)order &&
		    !madoki_v60_claim_locked(zone, order)) {
			madoki_v60_queue_locked(order);
			if (fix1)	/* no second scan on the miss */
				fix1->v60_claimed = true;
		}
		spin_unlock_irqrestore(&zone->lock, flags);
		madoki_v54_kick();
		return;
	}
	mark = wmark_pages(zone, alloc_flags & ALLOC_WMARK_MASK);
	if (!(alloc_flags & ALLOC_NO_WATERMARKS) &&
	    !zone_watermark_ok(zone, 0, mark, ac->highest_zoneidx,
			       alloc_flags)) {
		atomic_long_inc(&v54.x_skip_wmark);
		return;
	}
	if (fix1)
		fix1->v60_tried = true;
	if (atomic_read(&v54.x_active)) {
		wait_var_event_timeout(&v54.x_active,
				       !atomic_read(&v54.x_active) ||
				       READ_ONCE(v54.max_fit) >= (int)order,
				       msecs_to_jiffies(MADOKI_V60_WAIT_MS));
		if (READ_ONCE(v54.max_fit) >= (int)order) {
			atomic_long_inc(&v54.x_wait_fit);
			return;
		}
	}
	slot = madoki_v60_enter();
	if (slot < 0) {
		/* too many at once: the Linux fallback, the worker extends */
		atomic_long_inc(&v54.x_skip_busy);
		if (fix1)
			fix1->v60_tried = false;
		return;
	}
	madoki_v60_extend(zone, order, gfp, MADOKI_V60_X_SYNC);
	madoki_v60_exit(slot);
}

/*
 * The worker's share of rule 6: for each order a request that could not
 * wait missed (highest first), extend unless Ki fits it by now.  The
 * worker grows the window for nothing else.  Returns whether it grew.
 */
static bool madoki_v60_worker_extend(struct zone *zone)
{
	unsigned long q = xchg(&v54.x_queue, 0), wb;
	bool grew = false;
	int order;

	for (order = MAX_PAGE_ORDER; order >= 0; order--) {
		if (!(q & BIT(order)))
			continue;
		if (READ_ONCE(v54.max_fit) >= order) {
			v54.x_queue_fit++;
			continue;
		}
		wb = madoki_v54_window_blocks();
		madoki_v60_extend(zone, order, GFP_KERNEL, MADOKI_V60_X_WORKER);
		if (madoki_v54_window_blocks() > wb)
			grew = true;
	}
	return grew;
}

/*
 * Retry the movable pages left in window blocks (claims, failed
 * migrations): fresh entries at the next tick, the others every
 * MADOKI_V60_RETRY_MS.  Worker only.
 */
static void madoki_v60_pend_retry(struct zone *zone)
{
	unsigned long list[MADOKI_V60_PEND], flags, left = 0;
	unsigned int n, i, keep = 0;
	bool moved = false;

	spin_lock_irqsave(&zone->lock, flags);
	n = v54.nr_pend;
	if (!n || (!v54.pend_fresh && v54.pend_next &&
		   time_before(jiffies, v54.pend_next))) {
		spin_unlock_irqrestore(&zone->lock, flags);
		return;
	}
	memcpy(list, v54.pend, n * sizeof(list[0]));
	v54.nr_pend = 0;
	v54.pend_fresh = false;
	spin_unlock_irqrestore(&zone->lock, flags);

	for (i = 0; i < n; i++) {
		unsigned long mov;

		if (!madoki_v54_in_window(list[i])) {
			v54.pend_dropped++;
			continue;
		}
		mov = madoki_v60_movable(list[i], NULL);
		if (mov) {
			v54.pend_retries++;
			madoki_v54_evacuate(zone, list[i],
					    list[i] + pageblock_nr_pages);
			moved = true;
			mov = madoki_v60_movable(list[i], NULL);
		}
		if (mov) {
			list[keep++] = list[i];
			left += mov;
		} else {
			v54.pend_cleared++;
		}
		cond_resched();
	}
	if (moved)
		madoki_v54_drain(zone);
	WRITE_ONCE(v54.pend_left, left);
	spin_lock_irqsave(&zone->lock, flags);
	for (i = 0; i < keep; i++)
		madoki_v60_pend_add_locked(list[i], false);
	v54.pend_next = 0;		/* 0: at the next tick */
	if (keep)		/* | 1: never 0 */
		v54.pend_next = (jiffies +
				 msecs_to_jiffies(MADOKI_V60_RETRY_MS)) | 1;
	spin_unlock_irqrestore(&zone->lock, flags);
}

/*
 * Debug probe: report how one block's pages look to the isolation step.
 * Isolated pages are put back immediately; nothing is migrated.
 */
static int madoki_v54_evac_probe_set(void *data, u64 val)
{
	struct zone *zone = v54.zone;
	unsigned long start = ALIGN_DOWN((unsigned long)val, pageblock_nr_pages);
	unsigned long pfn, lru = 0, lru_ref = 0, movable_ops = 0;
	struct madoki_v54_blkscan b;
	struct compact_control cc = {
		.order = -1,
		.zone = zone,
		.mode = MIGRATE_SYNC,
		.ignore_skip_hint = true,
		.no_set_skip_hint = true,
		.gfp_mask = GFP_KERNEL | __GFP_NOWARN,
		.alloc_contig = true,
	};
	int ret;

	if (!zone || !madoki_v54_block_ok(zone, start))
		return -EINVAL;
	madoki_v54_scan_block(start, &b);
	for (pfn = start; pfn < start + pageblock_nr_pages; pfn++) {
		struct page *page = pfn_to_page(pfn);

		if (PageLRU(page)) {
			lru++;
			if (page_ref_count(page) > 0)
				lru_ref++;
		} else if (__PageMovable(page)) {
			movable_ops++;
		}
	}
	INIT_LIST_HEAD(&cc.migratepages);
	lru_add_drain_all();
	ret = isolate_migratepages_range(&cc, start, start + pageblock_nr_pages);
	pr_info("madoki_v54 probe pfn=%lu mt=%d scan_free=%lu scan_mov=%lu scan_unmov=%lu scan_other=%lu lru=%lu lru_ref=%lu movable_ops=%lu isolate_ret=%d nr_migratepages=%u migrate_pfn=%lu\n",
		start, get_pfnblock_migratetype(pfn_to_page(start), start),
		b.free, b.movable, b.unmovable, b.other, lru, lru_ref,
		movable_ops, ret, cc.nr_migratepages, cc.migrate_pfn);
	putback_movable_pages(&cc.migratepages);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(madoki_v54_evac_probe_fops, NULL,
			 madoki_v54_evac_probe_set, "%llu\n");

/*
 * Keep the node pool ahead of the window (it covers MAX_GROW_PER_TICK more
 * blocks, so growth never waits for it), and fold a stray buddy chunk of
 * the window -- only a spill, which the pool bound rules out -- into Ki.
 */
static void madoki_v54_pool_maintain(struct zone *zone)
{
	unsigned long flags, start, before;

	madoki_v54_pool_ensure(zone, madoki_v54_window_blocks() +
				     MADOKI_V54_MAX_GROW_PER_TICK);
	if (!READ_ONCE(v54.stray_pending))
		return;
	spin_lock_irqsave(&zone->lock, flags);
	if (v54.active) {
		v54.stray_pending = false;
		before = v54.ki_absorb_pages;
		for (start = v54.win_start; start < v54.win_end;
		     start += pageblock_nr_pages)
			if (!is_migrate_isolate(get_pfnblock_migratetype(
					pfn_to_page(start), start)))
				madoki_v54_ki_absorb_block_locked(zone, start);
		v54.stray_absorbed += v54.ki_absorb_pages - before;
	}
	spin_unlock_irqrestore(&zone->lock, flags);
}

static bool madoki_v54_try_shrink(struct zone *zone, bool pressure)
{
	unsigned long edge[2], flags;
	struct madoki_v54_blkscan b;
	bool done = false;
	int i;

	if (madoki_v54_window_blocks() <= 1)
		return false;
	edge[0] = v54.win_end - pageblock_nr_pages;
	edge[1] = v54.win_start;
	if (READ_ONCE(madoki_v54_shrink_hysteresis) && pressure &&
	    time_before(jiffies, READ_ONCE(v54.last_miss_jiffies) +
			msecs_to_jiffies(25 * MADOKI_V54_TICK_MS))) {
		/* unmovable demand just missed: releasing now means regrowing */
		v54.shrink_hold_miss++;
		return false;
	}
	for (i = 0; i < 2 && !done; i++) {
		unsigned long keep = pressure ? 0 :
			((unsigned long)madoki_v54_slack_high << pageblock_order) +
			v54.demand_peak;

		if (READ_ONCE(madoki_v54_shrink_hysteresis)) {
			/* edge[0] is the right edge, side 0 in grown_at */
			if (time_before(jiffies, v54.grown_at[i] +
				msecs_to_jiffies(READ_ONCE(madoki_v54_shrink_min_age_ms)))) {
				v54.shrink_hold_age++;
				continue;
			}
			/* under pressure keep the reserve soft-open keeps */
			if (pressure)
				keep = madoki_v54_reserve();
		}
		madoki_v54_scan_block(edge[i], &b);
		/*
		 * #57: reserved (memblock) pages are unmovable memory for good:
		 * the boot window covers them and keeps them -- releasing such
		 * an edge (e.g. the memmap at the zone end) would retype it
		 * MOVABLE and the worker would grow back into it.
		 */
		if (b.unmovable || b.reserved ||
		    READ_ONCE(v54.nr_free) < keep + b.free) {
			if (b.reserved && !b.unmovable)
				v54.shrink_hold_reserved++;
			continue;
		}
		/*
		 * #61: the tail pages of a non-compound allocation have no
		 * reference count and look like per-cpu free pages to the
		 * scan; the side table has them marked.
		 */
		if (pageblock_unmovable_content(zone, edge[i])) {
			v54.shrink_hold_table++;
			continue;
		}
		/* #59: releasable, but the anchored edge stays */
		if (madoki_v59_anchored(i)) {
			v54.shrink_hold_anchor++;
			continue;
		}
		spin_lock_irqsave(&zone->lock, flags);
		madoki_v54_scan_block(edge[i], &b);
		if (v54.active && !b.unmovable && !b.reserved &&
		    !pageblock_unmovable_content(zone, edge[i]) &&
		    madoki_v54_window_blocks() > 1 &&
		    (edge[i] == v54.win_start ||
		     edge[i] + pageblock_nr_pages == v54.win_end) &&
		    !is_migrate_isolate(get_pfnblock_migratetype(
				pfn_to_page(edge[i]), edge[i]))) {
			madoki_v54_release_locked(zone, edge[i], false,
						  pressure ?
						  MADOKI_V57_EV_SHRINK_PRESSURE :
						  MADOKI_V57_EV_SHRINK_SLACK);
			done = true;
		}
		spin_unlock_irqrestore(&zone->lock, flags);
	}
	if (done) {
		if (pressure)
			v54.shrink_pressure++;
		else
			v54.shrink_slack++;
	}
	return done;
}

/* Evacuate movable impurities (loans, absorbed pages) from a few blocks. */
static void madoki_v54_purify(struct zone *zone)
{
	unsigned long blocks = madoki_v54_window_blocks(), i, budget;

	if (!blocks)
		return;
	budget = madoki_v54_evac_budget;
	for (i = 0; i < min_t(unsigned long, blocks, MADOKI_V54_PURIFY_BLOCKS);
	     i++) {
		struct madoki_v54_blkscan b, after;
		unsigned long start;

		v54.purify_cursor = (v54.purify_cursor + 1) % blocks;
		start = v54.win_start +
			(v54.purify_cursor << pageblock_order);
		if (start >= v54.win_end)
			continue;
		madoki_v54_scan_block(start, &b);
		if (!b.movable || b.movable > budget)
			continue;
		budget -= b.movable;
		v54.purify_calls++;
		v54.evac_pages_before += b.movable;
		madoki_v54_evacuate(zone, start, start + pageblock_nr_pages);
		madoki_v54_drain(zone);
		madoki_v54_scan_block(start, &after);
		v54.evac_pages_after += after.movable;
	}
}

/*
 * #57: right after the profile starts, migrate every movable page of the
 * initial window out of it (no per-tick budget).  At memblock hand-over
 * there is none; a runtime enable may find some in the seed blocks.
 */
static void madoki_v57_init_evacuate(struct zone *zone)
{
	unsigned long start, moved = 0, before = 0, left = 0;

	v54.init_evac_runs++;
	for (start = READ_ONCE(v54.win_start); start < READ_ONCE(v54.win_end);
	     start += pageblock_nr_pages) {
		struct madoki_v54_blkscan b, after;

		madoki_v54_scan_block(start, &b);
		if (!b.movable)
			continue;
		before += b.movable;
		moved += madoki_v54_evacuate(zone, start,
					     start + pageblock_nr_pages);
		madoki_v54_scan_block(start, &after);
		left += after.movable;
		cond_resched();
	}
	if (before)
		madoki_v54_drain(zone);
	v54.init_evac_before += before;
	v54.init_evac_after += left;
	pr_info("madoki_v54: init evacuation window=[%lu,%lu) movable_before=%lu migrated=%lu movable_after=%lu\n",
		READ_ONCE(v54.win_start), READ_ONCE(v54.win_end), before,
		moved, left);
}

/*
 * Every 25 ticks: free pages in outside pageblocks that hold live
 * unmovable pages (the holes an Illuminator-style "mixed first" policy
 * could fill), and the number of such blocks.  Lockless estimate.
 */
static void madoki_v54_outside_gauge(struct zone *zone)
{
	unsigned long pfn, holes = 0, blocks = 0, tab_blocks = 0, tab_pages = 0;
	struct madoki_v54_blkscan b;

	if (++v54.outside_tick % 25)
		return;
	for (pfn = ALIGN(zone->zone_start_pfn, pageblock_nr_pages);
	     pfn + pageblock_nr_pages <= zone_end_pfn(zone);
	     pfn += pageblock_nr_pages) {
		unsigned int content;

		if (madoki_v54_in_window(pfn) || !madoki_v54_block_ok(zone, pfn))
			continue;
		madoki_v54_scan_block(pfn, &b);
		if (b.unmovable) {
			blocks++;
			holes += b.free;
		}
		/* #61: what the side table knows to be unmovable out there */
		content = pageblock_unmovable_content(zone, pfn);
		if (content) {
			tab_blocks++;
			tab_pages += content;
		}
		cond_resched();
	}
	WRITE_ONCE(v54.outside_polluted_free, holes);
	WRITE_ONCE(v54.outside_live_u_blocks, blocks);
	WRITE_ONCE(v54.outside_table_blocks, tab_blocks);
	WRITE_ONCE(v54.outside_table_pages, tab_pages);
}

/* Re-impose the v54 window if a legacy path rewrote the mirror. */
static void madoki_v54_check_mirror(struct zone *zone)
{
	struct madoki_zone *mz = &zone->immobile.madoki;
	unsigned long flags, start = 0, end = 0;
	bool drift;

	spin_lock_irqsave(&zone->lock, flags);
	if (!v54.active) {
		spin_unlock_irqrestore(&zone->lock, flags);
		return;
	}
	spin_lock(mz->lock);
	drift = !madoki_window_range_locked(mz, &start, &end) ||
		start != v54.win_start || end != v54.win_end;
	spin_unlock(mz->lock);
	if (drift) {
		v54.mirror_drift++;
		madoki_v54_mirror_store_locked(zone);
	}
	spin_unlock_irqrestore(&zone->lock, flags);
}

/*
 * #58 M1: unmovable pages pack toward the window's anchored side -- the
 * one soft-open pages are not sent to (soft_right) -- so the growable edge
 * empties first and the shrinker can release it.  Equal-length extents
 * sort with the one nearest the anchor first and a take carves at the
 * extent's anchored end.  Only the high end is supported as the anchor
 * (the early window's zone end); a low anchor keeps the #57 order, which
 * already packs low.  The size tree is re-sorted when the side changes.
 */
static void madoki_v58_pack_update(struct zone *zone)
{
	bool want = READ_ONCE(madoki_v58_pack_anchor) &&
		    !READ_ONCE(v54.soft_right);
	struct madoki_v54_ext *e;
	unsigned long flags;

	if (want == READ_ONCE(v54.pack_right))
		return;
	spin_lock_irqsave(&zone->lock, flags);
	if (v54.active && want != v54.pack_right) {
		WRITE_ONCE(v54.pack_right, want);
		v54.size_root = RB_ROOT_CACHED;
		madoki_v57_for_each_ext(e)
			madoki_v54_size_insert(e);
		madoki_v54_ki_note_root();
		v54.pack_resorts++;
	}
	spin_unlock_irqrestore(&zone->lock, flags);
}

/*
 * #61: whether the block at @blk holds pages that will not move: marked in
 * the side table and not movable by content, or reserved.  The side table
 * is the gate -- a movable page off the LRU for a moment looks unmovable
 * to a content scan.
 */
static bool madoki_v61_block_unmovable(struct zone *zone, unsigned long blk)
{
	return pageblock_unmovable_pages(zone, blk) &&
	       pageblock_unmovable_content(zone, blk);
}

/*
 * #61: cover.  If a block within near_reach beyond the free edge holds
 * unmovable pages -- a near-edge fallback put them there, or anything else
 * did -- the window takes the blocks up to it, and every movable page of
 * them is migrated out, as for an extension; what stays goes on the
 * pending list.  One step per tick: the next tick looks from the new edge.
 * Not under pressure (the blocks' free pages leave the movable side).
 * Returns whether the window grew.  Worker only.
 */
static bool madoki_v61_cover_step(struct zone *zone, bool pressure)
{
	u32 reach = READ_ONCE(madoki_v61_near_reach);
	bool grew = false;
	int side;

	if (!reach || !READ_ONCE(madoki_v61_cover))
		return false;
	for (side = 0; side < 2; side++) {
		struct madoki_v60_xrec r = {
			.ns = local_clock(),
			.pid = current->pid,
			.kind = MADOKI_V60_X_COVER,
			.side = side,
			.passes = 1,
			.fit = 1,
		};
		struct madoki_v60_plan p = { .side = side };
		unsigned long flags, edge, blk, j, k = 0, lo, hi;
		bool ok;

		if (madoki_v59_anchored(side))
			continue;
		spin_lock_irqsave(&zone->lock, flags);
		edge = side ? v54.win_start : v54.win_end;
		ok = v54.active && !v54.disabling && v54.win_start < v54.win_end;
		spin_unlock_irqrestore(&zone->lock, flags);
		if (!ok)
			continue;
		for (j = 0; j < reach; j++) {
			if (side && edge < ((j + 1) << pageblock_order))
				break;
			blk = madoki_v60_block(side, edge, j);
			if (!madoki_v54_block_ok(zone, blk) ||
			    !madoki_v54_grow_type_ok(get_pfnblock_migratetype(
						pfn_to_page(blk), blk)))
				break;
			if (madoki_v61_block_unmovable(zone, blk))
				k = j + 1;
		}
		if (!k)
			continue;
		if (pressure) {
			v54.cover_pressure++;
			continue;
		}
		if (madoki_v54_window_blocks() + k > madoki_v54_max_pageblocks ||
		    !madoki_v60_pool_ensure(zone, k, false)) {
			v54.cover_reject++;
			continue;
		}
		p.edge = edge;
		p.blocks = k;
		spin_lock_irqsave(&zone->lock, flags);
		ok = madoki_v60_commit_locked(zone, &p, MADOKI_V57_EV_ASYNC);
		if (ok)
			v54.expand_async += k;
		spin_unlock_irqrestore(&zone->lock, flags);
		if (!ok) {
			v54.cover_race++;	/* the edge moved: next tick */
			continue;
		}
		lo = side ? edge - (k << pageblock_order) : edge;
		hi = lo + (k << pageblock_order);
		drain_all_pages(zone);
		for (blk = lo; blk < hi; blk += pageblock_nr_pages)
			r.movable += madoki_v60_movable(blk, NULL);
		if (r.movable)
			r.migrated = madoki_v54_evacuate(zone, lo, hi);
		madoki_v60_note_left(zone, lo, hi, &r);
		r.edge = edge;
		r.run = side ? lo : hi - pageblock_nr_pages;
		r.blocks = k;
		r.us = div_u64(local_clock() - r.ns, NSEC_PER_USEC);
		spin_lock_irqsave(&zone->lock, flags);
		madoki_v60_log_locked(&r);
		spin_unlock_irqrestore(&zone->lock, flags);
		grew = true;
	}
	return grew;
}

static void madoki_v54_workfn(struct work_struct *work)
{
	struct zone *zone = v54.zone;
	unsigned long missed, delay = MADOKI_V54_TICK_MS;
	bool pressure, miss, grew;
	int i;

	if (!READ_ONCE(v54.active) || READ_ONCE(v54.disabling))
		return;
	/* #61: the enable builds the window; it queues the worker at its end */
	smp_rmb();			/* pairs with the enable's smp_wmb() */
	if (READ_ONCE(v54.building))
		return;
	v54.worker_ticks++;
	madoki_v54_pool_maintain(zone);
	madoki_v54_check_mirror(zone);
	clear_bit(MADOKI_V54_KICK_QUEUED, &v54.kick);
	if (test_and_clear_bit(MADOKI_V54_KICK_DRAIN, &v54.kick))
		madoki_v54_drain(zone);
	if (READ_ONCE(madoki_v54_worker_frozen))
		goto rearm;
	if (v54.init_evac) {
		v54.init_evac = false;
		madoki_v57_init_evacuate(zone);
	}

	pressure = madoki_v54_pressure(zone);
	if (pressure)
		v54.pressure_ticks++;
	clear_bit(MADOKI_V54_KICK_PRESSURE, &v54.kick);
	miss = test_and_clear_bit(MADOKI_V54_KICK_MISS, &v54.kick);

	/* soft pages go to the edge that is not pinned by the zone boundary */
	WRITE_ONCE(v54.soft_right, madoki_v59_soft_right(zone));
	madoki_v58_pack_update(zone);
	WRITE_ONCE(v54.drain, READ_ONCE(v54.nr_free) >
		   ((unsigned long)madoki_v54_slack_high << pageblock_order) +
		   v54.demand_peak + pageblock_nr_pages);
	/* #60: not while a request evacuates blocks it has just added */
	if (!atomic_read(&v54.x_active))
		for (i = 0; i < MADOKI_V54_MAX_SHRINK_PER_TICK; i++)
			if (!madoki_v54_try_shrink(zone, pressure))
				break;
	/*
	 * The demand Ki missed sizes the reserve (soft-open, MemAvailable
	 * hold-back); #60: it no longer sets a growth target.
	 */
	missed = atomic_long_xchg(&v54.miss_pages, 0);
	v54.demand_ewma = (3 * v54.demand_ewma + missed) / 4;
	v54.demand_peak = max(v54.demand_peak - v54.demand_peak / 64,
			      v54.demand_ewma + missed);
	/* #60: extend for the misses of requests that could not wait */
	grew = madoki_v60_worker_extend(zone);
	/* #61: and over the blocks next to the edge that hold unmovable pages */
	if (!atomic_read(&v54.x_active) && madoki_v61_cover_step(zone, pressure))
		grew = true;
	madoki_v60_pend_retry(zone);
	/*
	 * Movable pages inside the window go out, block by block; that covers
	 * a block that has lost its last unmovable page (#61 had a second
	 * pass for those, clean_evac: it moved 0 to 4 blocks per 15-minute
	 * soak and is gone).
	 */
	if (!pressure)
		madoki_v54_purify(zone);
	madoki_v54_outside_gauge(zone);
	madoki_v58_tick_note(zone, pressure, miss, missed);
	/* misses queued meanwhile: once more right away */
	if (grew && READ_ONCE(v54.x_queue))
		delay = 0;
rearm:
	if (READ_ONCE(v54.active) && !READ_ONCE(v54.disabling))
		queue_delayed_work(v54.wq, &v54.work, msecs_to_jiffies(delay));
}

/* ------------------------------------------------------------------ */
/* Profile                                                              */

static struct zone *madoki_v54_managed_zone(void)
{
	pg_data_t *pgdat = NODE_DATA(0);
	struct zone *zone = &pgdat->node_zones[ZONE_NORMAL];

	return populated_zone(zone) && madoki_managed_zone(zone) ? zone : NULL;
}

/*
 * Seed: the pageblock with the most unmovable (non-reserved) content.
 * #59 anchor_hold: only the zone's first and last blocks compete, so the
 * window starts at a boundary (the initial evacuation moves what is
 * movable in it).
 */
static unsigned long madoki_v54_pick_seed(struct zone *zone)
{
	unsigned long pfn, best = 0, best_score = 0;
	struct madoki_v54_blkscan b;

	if (READ_ONCE(madoki_v59_anchor_hold)) {
		unsigned long edge[2] = {
			madoki_v59_zone_high(zone) - pageblock_nr_pages,
			madoki_v59_zone_low(zone),
		};
		int i;

		for (i = 0; i < 2; i++) {
			unsigned long score;

			if (!madoki_v54_block_ok(zone, edge[i]) ||
			    !madoki_v54_block_type_ok(get_pfnblock_migratetype(
					pfn_to_page(edge[i]), edge[i])))
				continue;
			madoki_v54_scan_block(edge[i], &b);
			score = b.unmovable * 4 + b.free + 1;
			if (score > best_score) {
				best_score = score;
				best = edge[i];
			}
		}
		if (best_score)
			return best;
		pr_warn("madoki_v54: no usable boundary block, the window has no anchor\n");
	}
	for (pfn = ALIGN(zone->zone_start_pfn, pageblock_nr_pages);
	     pfn + pageblock_nr_pages <= zone_end_pfn(zone);
	     pfn += pageblock_nr_pages) {
		unsigned long score;

		if (!madoki_v54_block_ok(zone, pfn) ||
		    !madoki_v54_block_type_ok(get_pfnblock_migratetype(
				pfn_to_page(pfn), pfn)))
			continue;
		madoki_v54_scan_block(pfn, &b);
		if (b.movable > madoki_v54_evac_budget)
			continue;
		score = b.unmovable * 4 + b.free + 1;
		if (score > best_score) {
			best_score = score;
			best = pfn;
		}
		cond_resched();
	}
	return best_score ? best : ULONG_MAX;
}

struct madoki_v54_layout {
	unsigned long blocks, live_u_blocks, reserved_blocks;
	unsigned long first_u, last_u;		/* live unmovable span */
	unsigned long span_movable, span_free, span_u;
	unsigned long all_first, all_last;	/* live U or reserved span */
	unsigned long all_movable, all_free;
};

/*
 * Where unmovable content sits in the zone: the span of blocks with live
 * unmovable pages (what "cover every unmovable and mixed block at init"
 * would have to cover), the wider span when PageReserved (memblock) pages
 * count too, and the movable/free pages each span would hold.  Lockless.
 */
static void madoki_v54_layout_scan(struct zone *zone,
				   struct madoki_v54_layout *l)
{
	unsigned long base = ALIGN(zone->zone_start_pfn, pageblock_nr_pages);
	unsigned long pfn, idx;
	struct madoki_v54_blkscan b;

	memset(l, 0, sizeof(*l));
	l->first_u = l->all_first = ULONG_MAX;
	for (pfn = base; pfn + pageblock_nr_pages <= zone_end_pfn(zone);
	     pfn += pageblock_nr_pages) {
		idx = (pfn - base) >> pageblock_order;
		l->blocks++;
		if (!madoki_v54_block_ok(zone, pfn))
			continue;
		madoki_v54_scan_block(pfn, &b);
		if (b.unmovable) {
			l->live_u_blocks++;
			if (l->first_u == ULONG_MAX)
				l->first_u = idx;
			l->last_u = idx;
		}
		if (b.reserved)
			l->reserved_blocks++;
		if (b.unmovable || b.reserved) {
			if (l->all_first == ULONG_MAX)
				l->all_first = idx;
			l->all_last = idx;
		}
		cond_resched();
	}
	for (pfn = base; pfn + pageblock_nr_pages <= zone_end_pfn(zone);
	     pfn += pageblock_nr_pages) {
		idx = (pfn - base) >> pageblock_order;
		if (!madoki_v54_block_ok(zone, pfn))
			continue;
		if (idx < l->all_first || idx > l->all_last)
			continue;
		madoki_v54_scan_block(pfn, &b);
		l->all_movable += b.movable;
		l->all_free += b.free;
		if (idx >= l->first_u && idx <= l->last_u) {
			l->span_movable += b.movable;
			l->span_free += b.free;
			l->span_u += b.unmovable;
		}
		cond_resched();
	}
}

/*
 * Seed policy (seed_cluster): grow the seed over the contiguous cluster of
 * blocks with live unmovable pages around it, allowing gaps of at most two
 * blocks, while the movable pages taken in stay within evac_budget and
 * the window within seed_max blocks.  PageReserved (memblock) pages do not
 * count as live: no buddy-level policy can move or reuse them.
 */
static void madoki_v54_grow_seed_cluster(struct zone *zone)
{
	unsigned long budget = madoki_v54_evac_budget, flags;
	u32 max = madoki_v54_seed_max;
	bool grew = true;

	while (grew && madoki_v54_window_blocks() < max) {
		int side;

		grew = false;
		for (side = 0; side < 2; side++) {
			unsigned long pfn, cost = 0, k, target = ULONG_MAX;
			struct madoki_v54_blkscan b;

			if (madoki_v59_anchored(side))
				continue;
			for (k = 0; k < 3; k++) {
				if (side == 0) {
					pfn = v54.win_end + k * pageblock_nr_pages;
				} else {
					if (v54.win_start < (k + 1) * pageblock_nr_pages)
						break;
					pfn = v54.win_start -
					      (k + 1) * pageblock_nr_pages;
				}
				if (!madoki_v54_block_ok(zone, pfn) ||
				    !madoki_v54_grow_type_ok(get_pfnblock_migratetype(
						pfn_to_page(pfn), pfn)))
					break;
				madoki_v54_scan_block(pfn, &b);
				cost += b.movable;
				if (b.unmovable) {
					target = k;
					break;
				}
			}
			if (target == ULONG_MAX || cost > budget ||
			    madoki_v54_window_blocks() + target + 1 > max)
				continue;
			budget -= cost;
			for (k = 0; k <= target; k++) {
				if (!madoki_v54_pool_ensure(zone,
						madoki_v54_window_blocks() + 1))
					return;
				spin_lock_irqsave(&zone->lock, flags);
				pfn = side == 0 ? v54.win_end :
				      v54.win_start - pageblock_nr_pages;
				if (madoki_v54_pool_covers(madoki_v54_window_blocks() + 1) &&
				    madoki_v54_grow_type_ok(get_pfnblock_migratetype(
						pfn_to_page(pfn), pfn)))
					madoki_v54_grow_locked(zone, pfn,
							MADOKI_V57_EV_SEED);
				spin_unlock_irqrestore(&zone->lock, flags);
				v54.seed_cluster_blocks++;
				v54.expand_seed++;
			}
			grew = true;
		}
	}
}

/*
 * #61: a block the initial cover should take in: unmovable content, and
 * not reserved as a whole (nothing in such a block can mix).
 */
static bool madoki_v61_block_harmful(struct zone *zone, unsigned long blk)
{
	struct madoki_v54_blkscan b;

	if (!madoki_v61_block_unmovable(zone, blk))
		return false;
	madoki_v54_scan_block(blk, &b);
	return b.reserved < pageblock_nr_pages;
}

/*
 * #61: the initial window of a late start (madoki_v54=on, the debugfs
 * gate).  Pages were allocated before Madorki ran, so blocks with
 * unmovable pages lie anywhere -- typically the boot's own allocations at
 * the bottom of the zone and the memmap at its top -- and one window
 * cannot hold both ends.  The window starts at a zone boundary (its
 * anchor): it is a prefix or a suffix of the zone, of at most
 * cover_init_pct percent of its blocks.  A block that is reserved as a
 * whole does not count toward that limit: it holds nothing to evacuate and
 * no page Ki could hand out, so taking it in costs nothing (a debug kernel
 * has some 237 such blocks at the top of the zone, which used up the whole
 * limit before the blocks worth covering were reached).  Of the two sides,
 * the one that takes in more blocks with unmovable content, then the
 * shorter one; a block the window cannot take ends a side.  Returns the
 * number of blocks (0: no such block within the limit, the #60 seed is
 * used) and in *@low whether the window starts at the low end.  The blocks
 * left outside stay marked in the side table.
 */
static unsigned long madoki_v61_cover_init_plan(struct zone *zone, bool *low)
{
	unsigned long lo = madoki_v59_zone_low(zone);
	unsigned long hi = madoki_v59_zone_high(zone);
	unsigned long len[2] = { 0, 0 }, got[2] = { 0, 0 }, rsv[2] = { 0, 0 };
	unsigned long total, limit, maxlen, pfn, i, found = 0;
	u32 pct = min_t(u32, READ_ONCE(madoki_v61_cover_init_pct), 100);
	int side, pick;

	v54.cover_init_side = -1;
	v54.cover_init_found = v54.cover_init_covered = 0;
	v54.cover_init_blocks = v54.cover_init_limit = 0;
	v54.cover_init_reserved = 0;
	if (!pct || hi <= lo)
		return 0;
	total = (hi - lo) >> pageblock_order;
	limit = max_t(unsigned long, total * pct / 100,
		      madoki_v54_seed_pageblocks);
	maxlen = min_t(unsigned long, madoki_v54_max_pageblocks, total);
	limit = min(limit, maxlen);
	v54.cover_init_limit = limit;
	for (pfn = lo; pfn < hi; pfn += pageblock_nr_pages) {
		if (madoki_v54_block_ok(zone, pfn) &&
		    madoki_v61_block_harmful(zone, pfn))
			found++;
		cond_resched();
	}
	v54.cover_init_found = found;
	/* side 0: from the high end down; side 1: from the low end up */
	for (side = 0; side < 2; side++) {
		unsigned long counted = 0, reserved = 0;

		for (i = 0; i < maxlen; i++) {
			struct madoki_v54_blkscan b;

			pfn = side ? lo + (i << pageblock_order) :
				     hi - ((i + 1) << pageblock_order);
			if (!madoki_v54_block_ok(zone, pfn) ||
			    !madoki_v54_grow_type_ok(get_pfnblock_migratetype(
						pfn_to_page(pfn), pfn)))
				break;
			madoki_v54_scan_block(pfn, &b);
			if (b.reserved >= pageblock_nr_pages) {
				reserved++;	/* taken in, not counted */
				continue;
			}
			if (++counted > limit)
				break;
			if (madoki_v61_block_unmovable(zone, pfn)) {
				got[side]++;
				len[side] = i + 1;
				rsv[side] = reserved;
			}
			cond_resched();
		}
	}
	pick = got[1] > got[0] || (got[1] == got[0] && len[1] <= len[0]);
	if (!got[pick])
		return 0;
	v54.cover_init_covered = got[pick];
	v54.cover_init_blocks = len[pick];
	v54.cover_init_reserved = rsv[pick];
	v54.cover_init_side = pick;
	*low = pick;
	return len[pick];
}

static void madoki_v54_set_legacy_gates(bool on)
{
	/* Strict movable exclusion uses the existing cache-coherent checks. */
	WRITE_ONCE(madoki_cache_coherent_enabled, on);
	WRITE_ONCE(madoki_hygiene_enabled, false);
	/* Retypes are prevented at their sources instead of re-protected. */
	WRITE_ONCE(madoki_window_pageblock_guard_enabled, false);
	WRITE_ONCE(madoki_window_bounds_freeze_enabled, false);
	/* Ki replaces the list-walking placement paths. */
	WRITE_ONCE(madoki_window_bestfit_enabled, false);
	WRITE_ONCE(madoki_window_bestfit_pcp_refill_enabled, false);
	WRITE_ONCE(madoki_window_unmovable_prefer_enabled, false);
	WRITE_ONCE(madoki_fallback_filter_enabled, false);
	WRITE_ONCE(madoki_fallback_filter_validate_first_enabled, false);
	/* v54 owns the bounds; legacy resize and pressure paths stay off. */
	WRITE_ONCE(madoki_window_expand_enabled, false);
	WRITE_ONCE(madoki_window_expand_direct_boundary_enabled, false);
	WRITE_ONCE(madoki_pre_fallback_evac_enabled, false);
	WRITE_ONCE(madoki_bulk_refill_enabled, false);
	WRITE_ONCE(madoki_movable_scheduler_enabled, false);
	WRITE_ONCE(madoki_movable_pressure_enabled, false);
	WRITE_ONCE(madoki_unmovable_pressure_enabled, false);
	WRITE_ONCE(madoki_window_movable_evict_enabled, false);
	WRITE_ONCE(madoki_dryrun_enabled, false);
}

/*
 * Block free counts and the head bitmap of the managed zone.  The ones the
 * boot allocated from memblock are kept (and reused) across profile cycles.
 */
static u16 *madoki_v57_boot_blk;
static unsigned long madoki_v57_boot_blk_nr;
static unsigned long *madoki_v57_boot_hmap;
static unsigned long madoki_v57_boot_hmap_words;

static void madoki_v57_arrays_put(u16 *blk, unsigned long *hmem)
{
	if (blk != madoki_v57_boot_blk)
		kvfree(blk);
	if (hmem != madoki_v57_boot_hmap)
		kvfree(hmem);
}

/* Process context, profile off. */
static int madoki_v57_arrays_get(struct zone *zone, u16 **blk,
				 unsigned long *blk_base, unsigned long *blk_nr,
				 struct madoki_v57_hmap *h)
{
	unsigned long base = ALIGN_DOWN(zone->zone_start_pfn,
					pageblock_nr_pages);
	unsigned long nr = DIV_ROUND_UP(zone_end_pfn(zone) - base,
					pageblock_nr_pages);
	unsigned long words = madoki_v57_hmap_size(h, base,
						   nr << pageblock_order);
	unsigned long *hmem;
	u16 *b;

	if (madoki_v57_boot_blk && madoki_v57_boot_blk_nr == nr) {
		b = madoki_v57_boot_blk;
		memset(b, 0, nr * sizeof(*b));
	} else {
		b = kvcalloc(nr, sizeof(*b), GFP_KERNEL);
	}
	if (madoki_v57_boot_hmap && madoki_v57_boot_hmap_words == words) {
		hmem = madoki_v57_boot_hmap;
		memset(hmem, 0, words * sizeof(*hmem));
	} else {
		hmem = kvcalloc(words, sizeof(*hmem), GFP_KERNEL);
	}
	if (!b || !hmem) {
		madoki_v57_arrays_put(b, hmem);
		return -ENOMEM;
	}
	madoki_v57_hmap_setup(h, hmem);
	*blk = b;
	*blk_base = base;
	*blk_nr = nr;
	return 0;
}

/* ------------------------------------------------------------------ */
/* Placement snapshots from the start (#57, debugfs boot)               */

#define MADOKI_V57_SNAPS	8

static struct madoki_v57_snap {
	char tag[16];
	u64 ns;
	unsigned long win_start, win_end, nr_free, nr_ext;
	unsigned long unmov_in, unmov_out, unmov_other, unmov_fallback;
	unsigned long mov_soft, mov_loan, mov_emerg, mov_other, recl_in;
	unsigned long mov_race;
	unsigned long ev[MADOKI_V57_EV_NR];
	unsigned long alloc_mt[2][MIGRATE_PCPTYPES][MIGRATE_TYPES];
	/* content of the zone's blocks: [0] outside the window, [1] inside */
	bool census;
	unsigned long c_free[2], c_mov[2], c_unmov[2], c_res[2], c_other[2];
	unsigned long c_u_blocks[2];	/* blocks with live unmovable pages */
	unsigned long u_in_movable_blocks;	/* live unmovable, MOVABLE label */
	unsigned long m_in_unmovable_blocks;	/* movable, UNMOVABLE label */
	unsigned long bad_window_blocks;	/* window block not UNMOVABLE */
	/* #61: by the side table: blocks with unmovable content, its pages */
	unsigned long c_tab_blocks[2], c_tab_pages[2];
} madoki_v57_snaps[MADOKI_V57_SNAPS];
static int madoki_v57_nsnaps;
static DEFINE_MUTEX(madoki_v57_snap_mutex);

/* Lockless content census of the zone, as madoki_v54_layout_scan(). */
static void madoki_v57_census(struct zone *zone, struct madoki_v57_snap *s)
{
	unsigned long pfn, ws = READ_ONCE(v54.win_start);
	unsigned long we = READ_ONCE(v54.win_end);
	struct madoki_v54_blkscan b;

	for (pfn = ALIGN(zone->zone_start_pfn, pageblock_nr_pages);
	     pfn + pageblock_nr_pages <= zone_end_pfn(zone);
	     pfn += pageblock_nr_pages) {
		int in = pfn >= ws && pfn < we, mt;

		if (!pfn_to_online_page(pfn) ||
		    !pfn_to_online_page(pfn + pageblock_nr_pages - 1))
			continue;
		madoki_v54_scan_block(pfn, &b);
		mt = get_pfnblock_migratetype(pfn_to_page(pfn), pfn);
		s->c_free[in] += b.free;
		s->c_mov[in] += b.movable;
		s->c_unmov[in] += b.unmovable;
		s->c_res[in] += b.reserved;
		s->c_other[in] += b.other - b.reserved;
		if (b.unmovable)
			s->c_u_blocks[in]++;
		if (mt == MIGRATE_MOVABLE)
			s->u_in_movable_blocks += b.unmovable;
		if (mt == MIGRATE_UNMOVABLE)
			s->m_in_unmovable_blocks += b.movable;
		if (in && mt != MIGRATE_UNMOVABLE && !is_migrate_isolate(mt))
			s->bad_window_blocks++;
		mt = pageblock_unmovable_content(zone, pfn);
		if (mt) {
			s->c_tab_blocks[in]++;
			s->c_tab_pages[in] += mt;
		}
		cond_resched();
	}
	s->census = true;
}

/* Record the counters (and, with @census, the zone content) as @tag. */
static void madoki_v57_snapshot(const char *tag, bool census)
{
	struct madoki_v57_snap *s;
	int z, m, b;

	mutex_lock(&madoki_v57_snap_mutex);
	if (madoki_v57_nsnaps >= MADOKI_V57_SNAPS) {
		mutex_unlock(&madoki_v57_snap_mutex);
		return;
	}
	s = &madoki_v57_snaps[madoki_v57_nsnaps];
	memset(s, 0, sizeof(*s));
	strscpy(s->tag, tag, sizeof(s->tag));
	s->ns = local_clock();
	s->win_start = READ_ONCE(v54.win_start);
	s->win_end = READ_ONCE(v54.win_end);
	s->nr_free = READ_ONCE(v54.nr_free);
	s->nr_ext = READ_ONCE(v54.nr_ext);
	s->unmov_in = atomic_long_read(&v54.unmov_in_pages);
	s->unmov_out = atomic_long_read(&v54.unmov_out_pages);
	s->unmov_other = atomic_long_read(&v54.unmov_other_zone_pages);
	s->unmov_fallback = atomic_long_read(&v54.unmov_fallback_zone_pages);
	s->mov_soft = atomic_long_read(&v54.movable_in_soft);
	s->mov_loan = atomic_long_read(&v54.movable_in_loan);
	s->mov_emerg = atomic_long_read(&v54.movable_in_emergency);
	s->mov_other = atomic_long_read(&v54.movable_in_other);
	s->mov_race = atomic_long_read(&v54.movable_in_race);
	s->recl_in = atomic_long_read(&v54.reclaimable_in_pages);
	memcpy(s->ev, madoki_v57_ev_count, sizeof(s->ev));
	for (z = 0; z < 2; z++)
		for (m = 0; m < MIGRATE_PCPTYPES; m++)
			for (b = 0; b < MIGRATE_TYPES; b++)
				s->alloc_mt[z][m][b] =
					atomic_long_read(&v54.alloc_mt[z][m][b]);
	if (census && v54.zone)
		madoki_v57_census(v54.zone, s);
	madoki_v57_nsnaps++;
	mutex_unlock(&madoki_v57_snap_mutex);
}

static int madoki_v54_enable(void)
{
	struct zone *zone = madoki_v54_managed_zone();
	struct madoki_v54_pool_chunk *c;
	struct madoki_v54_blkscan b;
	struct madoki_v54_layout lay;
	struct madoki_v57_hmap hm;
	unsigned long seed, flags, blk_base, blk_nr, nodes, cover = 0;
	bool cover_low = false;
	u16 *blk_free;
	int ret, slot;
	u32 n;

	if (v54.active)
		return 0;
	if (!zone)
		return -ENODEV;
	/* Guard pages are free memory buddy merging alone gives back. */
	if (debug_guardpage_minorder())
		return -EINVAL;
	if (!v54.wq) {
		v54.wq = alloc_workqueue("madoki_v54",
					 WQ_UNBOUND | WQ_MEM_RECLAIM, 1);
		if (!v54.wq)
			return -ENOMEM;
		INIT_DELAYED_WORK(&v54.work, madoki_v54_workfn);
	}
	/* nodes for the largest initial window (seed cluster + extension) */
	nodes = madoki_v54_pool_need(max_t(u32, madoki_v54_seed_max,
					   madoki_v54_seed_pageblocks) + 1);
	c = madoki_v54_chunk_alloc(max_t(unsigned long, nodes,
					 MADOKI_V54_POOL_MIN));
	if (!c)
		return -ENOMEM;
	ret = madoki_v57_arrays_get(zone, &blk_free, &blk_base, &blk_nr, &hm);
	if (ret) {
		kvfree(c);
		return ret;
	}
	madoki_v54_set_legacy_gates(true);
	/* block_ok() checks the bitmap's coverage; inactive, no hook reads it */
	v54.heads = hm;
	/* #61: the blocks with unmovable pages next to a zone end, if any */
	if (READ_ONCE(madoki_v59_anchor_hold))
		cover = madoki_v61_cover_init_plan(zone, &cover_low);
	if (cover)
		seed = cover_low ? madoki_v59_zone_low(zone) :
		       madoki_v59_zone_high(zone) - pageblock_nr_pages;
	else
		seed = madoki_v54_pick_seed(zone);
	if (seed == ULONG_MAX) {
		kvfree(c);
		madoki_v57_arrays_put(blk_free, hm.lvl[0]);
		memset(&v54.heads, 0, sizeof(v54.heads));
		madoki_v54_set_legacy_gates(false);
		return -ENOSPC;
	}
	madoki_v54_layout_scan(zone, &lay);
	pr_info("madoki_v54: layout blocks=%lu live_u_blocks=%lu reserved_blocks=%lu live_u_span=[%ld,%ld] span_movable=%lu span_free=%lu span_u=%lu u_or_reserved_span=[%ld,%ld] its_movable=%lu its_free=%lu seed_pb=%lu\n",
		lay.blocks, lay.live_u_blocks, lay.reserved_blocks,
		(long)lay.first_u, (long)lay.last_u, lay.span_movable,
		lay.span_free, lay.span_u, (long)lay.all_first,
		(long)lay.all_last, lay.all_movable, lay.all_free,
		(seed - blk_base) >> pageblock_order);

	/*
	 * #61: from here to the end of the cover the window is being built,
	 * and at first it lies in memory that is reserved as a whole: Ki has
	 * no free page.  A request that plans an extension of its own in that
	 * time plans across all of it, grows the node pool for the plan and
	 * then loses the race for the edge; the pool chunk, an allocation
	 * made inside an extension, is served outside the window (4 of 10
	 * run-time re-enables on a debug guest, 256 or 512 pages each).  With
	 * an extension slot held here such a request waits for the cover as
	 * for any extension in flight, and this task's own allocations count
	 * as an extension's.  The worker, which a kick can start as soon as
	 * the profile is active, does nothing until the window is built: its
	 * extensions for queued misses lost the race for the edge pass after
	 * pass, and its node-pool top-up is an allocation that cannot extend.
	 */
	WRITE_ONCE(v54.building, true);
	smp_wmb();			/* seen before active */
	slot = madoki_v60_enter();
	madoki_v54_pool_destroy();	/* inactive: no hook uses the pool */
	spin_lock_irqsave(&zone->lock, flags);
	madoki_v54_chunk_link_locked(c);
	v54.zone = zone;
	v54.blk_free = blk_free;
	v54.blk_base = blk_base;
	v54.blk_nr = blk_nr;
	v54.win_start = v54.win_end = 0;
	v54.nr_free = 0;
	v54.stray_pending = false;
	v54.enabled_ns = local_clock();
	v54.x_queue = 0;		/* #60: nothing queued or pending */
	v54.nr_pend = 0;
	v54.pend_fresh = false;
	v54.x_fail_order = ULONG_MAX;
	WRITE_ONCE(v54.active, true);
	madoki_v54_grow_locked(zone, seed, MADOKI_V57_EV_SEED);
	madoki_v59_anchor_set(zone);
	v54.expand_seed++;
	spin_unlock_irqrestore(&zone->lock, flags);

	if (cover) {
		/* #61: from the anchor over every block the plan counted */
		while (madoki_v54_window_blocks() < cover) {
			unsigned long pfn;
			bool ok;

			if (!madoki_v54_pool_ensure(zone,
					madoki_v54_window_blocks() + 1))
				break;
			spin_lock_irqsave(&zone->lock, flags);
			pfn = cover_low ? v54.win_end :
			      v54.win_start - pageblock_nr_pages;
			ok = madoki_v54_pool_covers(madoki_v54_window_blocks() + 1) &&
			     madoki_v54_block_ok(zone, pfn) &&
			     madoki_v54_grow_type_ok(get_pfnblock_migratetype(
						pfn_to_page(pfn), pfn));
			if (ok) {
				madoki_v54_grow_locked(zone, pfn,
						       MADOKI_V57_EV_SEED);
				v54.expand_seed++;
			}
			spin_unlock_irqrestore(&zone->lock, flags);
			if (!ok)
				break;
			cond_resched();
		}
		pr_info("madoki_v54: cover_init side=%s limit=%lu planned=%lu window_blocks=%lu unmovable_blocks=%lu covered=%lu left_outside=%lu reserved=%lu\n",
			cover_low ? "low" : "high", v54.cover_init_limit, cover,
			madoki_v54_window_blocks(), v54.cover_init_found,
			v54.cover_init_covered,
			v54.cover_init_found - v54.cover_init_covered,
			v54.cover_init_reserved);
	} else if (READ_ONCE(madoki_v54_seed_cluster)) {
		madoki_v54_grow_seed_cluster(zone);
	}
	/* Extend the seed into cheap neighbours, up to seed_pageblocks. */
	for (n = madoki_v54_window_blocks(); n < madoki_v54_seed_pageblocks;
	     n++) {
		unsigned long cand[2], pick = ULONG_MAX, pick_mov = ULONG_MAX;
		int i;

		cand[0] = v54.win_end;
		cand[1] = v54.win_start - pageblock_nr_pages;
		for (i = 0; i < 2; i++) {
			if ((i == 1 && v54.win_start < pageblock_nr_pages) ||
			    madoki_v59_anchored(i) ||
			    !madoki_v54_block_ok(zone, cand[i]) ||
			    !madoki_v54_grow_type_ok(get_pfnblock_migratetype(
					pfn_to_page(cand[i]), cand[i])))
				continue;
			madoki_v54_scan_block(cand[i], &b);
			if (b.movable <= madoki_v54_evac_budget &&
			    b.movable < pick_mov) {
				pick = cand[i];
				pick_mov = b.movable;
			}
		}
		if (pick == ULONG_MAX ||
		    !madoki_v54_pool_ensure(zone, madoki_v54_window_blocks() + 1))
			break;
		spin_lock_irqsave(&zone->lock, flags);
		if (madoki_v54_pool_covers(madoki_v54_window_blocks() + 1) &&
		    madoki_v54_grow_type_ok(get_pfnblock_migratetype(
				pfn_to_page(pick), pick))) {
			madoki_v54_grow_locked(zone, pick, MADOKI_V57_EV_SEED);
			v54.expand_seed++;
		}
		spin_unlock_irqrestore(&zone->lock, flags);
	}
	WRITE_ONCE(v54.building, false);
	if (slot >= 0)
		madoki_v60_exit(slot);
	pr_info("madoki_v54: window=[%lu,%lu) anchor=%s\n", v54.win_start,
		v54.win_end, v54.anchor == MADOKI_V59_ANCHOR_HIGH ? "high" :
		v54.anchor == MADOKI_V59_ANCHOR_LOW ? "low" : "none");
	/* #57: the worker first migrates the initial window's movable pages */
	v54.init_evac = true;
	drain_all_pages(zone);
	queue_delayed_work(v54.wq, &v54.work, 0);
	return 0;
}

/*
 * Hand the window back block by block from the right edge: each release
 * moves one block's Ki pages to the buddy lists (keeping the block
 * UNMOVABLE) in a short zone->lock hold, while allocations and frees keep
 * using what is left.  Once the window is empty Ki is empty and the hooks
 * stop.
 */
static void madoki_v54_disable(void)
{
	struct zone *zone = v54.zone;
	unsigned long flags, *hmem;
	u16 *blk;

	if (!v54.active)
		return;
	WRITE_ONCE(v54.disabling, true);	/* no growth, no worker */
	cancel_delayed_work_sync(&v54.work);
	/* #60: extensions in request context see disabling and stop */
	smp_mb();
	wait_var_event(&v54.x_active, !atomic_read(&v54.x_active));
	for (;;) {
		spin_lock_irqsave(&zone->lock, flags);
		if (v54.win_start >= v54.win_end)
			break;
		madoki_v54_release_locked(zone, v54.win_end - pageblock_nr_pages,
					  true, MADOKI_V57_EV_DISABLE);
		spin_unlock_irqrestore(&zone->lock, flags);
		cond_resched();
	}
	WRITE_ONCE(v54.active, false);
	WRITE_ONCE(v54.win_start, 0);
	WRITE_ONCE(v54.win_end, 0);
	WRITE_ONCE(v54.anchor, MADOKI_V59_ANCHOR_NONE);
	madoki_v54_mirror_store_locked(zone);
	blk = v54.blk_free;
	v54.blk_free = NULL;
	WARN_ON_ONCE(madoki_v57_hmap_succ(&v54.heads, 0) != ULONG_MAX);
	hmem = v54.heads.lvl[0];
	memset(&v54.heads, 0, sizeof(v54.heads));
	spin_unlock_irqrestore(&zone->lock, flags);
	WARN_ON_ONCE(v54.nr_free || v54.nr_ext);
	WRITE_ONCE(v54.nr_free, 0);
	madoki_v54_set_legacy_gates(false);
	madoki_v54_pool_destroy();
	madoki_v57_arrays_put(blk, hmem);
	WRITE_ONCE(v54.disabling, false);
}

/* ------------------------------------------------------------------ */
/* debugfs                                                              */

static int madoki_v54_profile_get(void *data, u64 *val)
{
	*val = READ_ONCE(v54.active);
	return 0;
}

static int madoki_v54_profile_set(void *data, u64 val)
{
	int ret = 0;

	mutex_lock(&madoki_v54_profile_mutex);
	if (val)
		ret = madoki_v54_enable();
	else
		madoki_v54_disable();
	mutex_unlock(&madoki_v54_profile_mutex);
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(madoki_v54_profile_fops, madoki_v54_profile_get,
			 madoki_v54_profile_set, "%llu\n");

/* ------------------------------------------------------------------ */
/* Boot                                                                 */

/*
 * madoki_v54=on: enable at core_initcall (#55, #56), once deferred struct
 * pages are initialised (page_alloc_init_late) and workqueues and vmalloc
 * run.  Everything allocated before it (slab bootstrap, percpu, page
 * tables, SMP bring-up) was placed by the plain buddy allocator.
 *
 * madoki_v54=early (#57): from the memblock hand-over, the earliest point
 * a page-allocator policy can own -- memblock_free_all() puts every free
 * page on the free lists and no page is allocated from them before it.
 * An early_param: defer_init() must see it before the memmap is set up.
 */
static int __init madoki_v54_param(char *str)
{
	if (!str)
		return -EINVAL;
	if (!strcmp(str, "early"))
		madoki_v54_boot = MADOKI_V54_BOOT_EARLY;
	else if (!strcmp(str, "on"))
		madoki_v54_boot = MADOKI_V54_BOOT_ON;
	else
		madoki_v54_boot = MADOKI_V54_BOOT_OFF;
	return 0;
}
early_param("madoki_v54", madoki_v54_param);

/* madoki_v57_boot_gap=<blocks>: join reserved clusters across gaps <= it. */
static int __init madoki_v57_gap_param(char *str)
{
	return kstrtoul(str, 0, &madoki_v57_boot_gap_max);
}
early_param("madoki_v57_boot_gap", madoki_v57_gap_param);

/*
 * defer_init(): with madoki_v54=early every struct page of node 0 is
 * initialised in memmap_init(), before the hand-over, instead of later by
 * the deferred-init threads; the window and its scans need them from the
 * first freed page on (as early_page_ext does for page_ext).
 */
bool madoki_v54_boot_no_defer(int nid)
{
	return nid == 0 && madoki_v54_boot == MADOKI_V54_BOOT_EARLY;
}

/* Add the pages of [s, e) inside the zone to the per-block counts. */
static void __init madoki_v57_count_pfns(u16 *cnt, unsigned long base,
					 unsigned long nr, unsigned long zs,
					 unsigned long ze, unsigned long s,
					 unsigned long e)
{
	s = max(s, zs);
	e = min(e, ze);
	while (s < e) {
		unsigned long idx = (s - base) >> pageblock_order;
		unsigned long k = min(e, ALIGN(s + 1, pageblock_nr_pages)) - s;

		if (idx < nr)
			cnt[idx] = min_t(unsigned long, cnt[idx] + k,
					 pageblock_nr_pages);
		s += k;
	}
}

/*
 * Memblock view of the zone before the hand-over: pages per block that
 * are reserved (memblock allocations, the kernel image, initrd, firmware)
 * or NOMAP.  This is all the unmovable memory there is at that point: no
 * page has been allocated from the free lists yet, so there is no movable
 * page anywhere.  Returns the total.
 */
static unsigned long __init madoki_v57_memblock_scan(struct zone *zone,
						     u16 *cnt,
						     unsigned long base,
						     unsigned long nr)
{
	unsigned long zs = zone->zone_start_pfn, ze = zone_end_pfn(zone);
	unsigned long total = 0, i;
	struct memblock_region *r;

	memset(cnt, 0, nr * sizeof(*cnt));
	for_each_reserved_mem_region(r)
		madoki_v57_count_pfns(cnt, base, nr, zs, ze, PFN_DOWN(r->base),
				      PFN_UP(r->base + r->size));
	for_each_mem_region(r)
		if (memblock_is_nomap(r))
			madoki_v57_count_pfns(cnt, base, nr, zs, ze,
					      PFN_DOWN(r->base),
					      PFN_UP(r->base + r->size));
	for (i = 0; i < nr; i++)
		total += cnt[i];
	return total;
}

struct madoki_v57_span {
	unsigned long first, last, pages;	/* block indices, inclusive */
};

/*
 * The boot window: the blocks holding reserved pages, joined across gaps of
 * at most madoki_v57_boot_gap blocks (default: any gap, so one span covers
 * every reservation of the zone); of several spans the one with the most
 * reserved pages.  Then only whole, online blocks, at most max_pageblocks.
 */
static bool __init madoki_v57_boot_span(struct zone *zone, u16 *cnt,
					unsigned long base, unsigned long nr,
					struct madoki_v57_span *best,
					unsigned long *clusters)
{
	struct madoki_v57_span cur = { .first = ULONG_MAX }, run;
	unsigned long gap = madoki_v57_boot_gap_max, i, max_blocks, sum;

	memset(best, 0, sizeof(*best));
	*clusters = 0;
	for (i = 0; i <= nr; i++) {
		if (i < nr && !cnt[i])
			continue;
		if (i < nr && cur.first != ULONG_MAX && i - cur.last - 1 <= gap) {
			cur.last = i;
			cur.pages += cnt[i];
			continue;
		}
		if (cur.first != ULONG_MAX) {
			(*clusters)++;
			if (cur.pages > best->pages)
				*best = cur;
		}
		if (i < nr) {
			cur.first = cur.last = i;
			cur.pages = cnt[i];
		}
	}
	if (!best->pages)
		return false;
	/* the run of usable blocks inside the span with the most pages */
	cur = *best;
	memset(best, 0, sizeof(*best));
	run.first = ULONG_MAX;
	for (i = cur.first; i <= cur.last + 1; i++) {
		bool ok = i <= cur.last &&
			  madoki_v54_block_ok(zone, base + (i << pageblock_order));

		if (ok) {
			if (run.first == ULONG_MAX) {
				run.first = i;
				run.pages = 0;
			}
			run.last = i;
			run.pages += cnt[i];
			continue;
		}
		if (run.first != ULONG_MAX && run.pages > best->pages)
			*best = run;
		run.first = ULONG_MAX;
	}
	if (!best->pages)
		return false;
	/* at most max_pageblocks: the densest stretch of that length */
	max_blocks = max_t(u32, madoki_v54_max_pageblocks, 1);
	if (best->last - best->first + 1 > max_blocks) {
		cur = *best;
		for (sum = 0, i = cur.first; i < cur.first + max_blocks; i++)
			sum += cnt[i];
		best->last = cur.first + max_blocks - 1;
		best->pages = sum;
		for (i = cur.first + max_blocks; i <= cur.last; i++) {
			sum += cnt[i] - cnt[i - max_blocks];
			if (sum > best->pages) {
				best->first = i - max_blocks + 1;
				best->last = i;
				best->pages = sum;
			}
		}
	}
	return true;
}

/* memblock memory inside the managed zone if possible (so it is covered). */
static void * __init madoki_v57_boot_alloc(struct zone *zone,
					   unsigned long size)
{
	void *p = memblock_alloc_try_nid(size, SMP_CACHE_BYTES,
					 PFN_PHYS(zone->zone_start_pfn),
					 PFN_PHYS(zone_end_pfn(zone)), 0);

	return p ? p : memblock_alloc(size, SMP_CACHE_BYTES);
}

/*
 * The boot window of @span: its blocks, plus slack_low free blocks on the
 * side that has room.  #59 (anchor_hold): a window that touches neither
 * zone boundary is extended to the nearer one.  Nothing is allocated from
 * the free lists yet, so the extension holds only free pages and costs no
 * migration; it is skipped if it would cross an unusable block or pass
 * max_pageblocks (the window then has no anchor).  Returns the blocks the
 * extension added.
 */
static unsigned long __init madoki_v59_boot_bounds(struct zone *zone,
						   unsigned long base,
						   const struct madoki_v57_span *span,
						   unsigned long *wsp,
						   unsigned long *wep)
{
	unsigned long lo = madoki_v59_zone_low(zone);
	unsigned long hi = madoki_v59_zone_high(zone);
	unsigned long ws = base + (span->first << pageblock_order);
	unsigned long we = base + ((span->last + 1) << pageblock_order);
	unsigned long slack = READ_ONCE(madoki_v54_slack_low), i, s, e, pfn;

	for (i = 0; i < slack; i++) {
		if (ws >= base + pageblock_nr_pages &&
		    madoki_v54_block_ok(zone, ws - pageblock_nr_pages))
			ws -= pageblock_nr_pages;
		else if (madoki_v54_block_ok(zone, we))
			we += pageblock_nr_pages;
	}
	*wsp = ws;
	*wep = we;
	if (!READ_ONCE(madoki_v59_anchor_hold) || we == hi || ws == lo)
		return 0;
	if (hi - we <= ws - lo) {
		s = we;
		e = hi;
	} else {
		s = lo;
		e = ws;
	}
	if ((max(e, we) - min(s, ws)) >> pageblock_order >
	    max_t(u32, madoki_v54_max_pageblocks, 1))
		return 0;
	for (pfn = s; pfn < e; pfn += pageblock_nr_pages)
		if (!madoki_v54_block_ok(zone, pfn))
			return 0;
	if (s == we)
		*wep = e;
	else
		*wsp = s;
	return (e - s) >> pageblock_order;
}

/*
 * Called by memblock_free_all() before any page reaches the free lists
 * (madoki_v54=early).  Allocates Ki's metadata from memblock, scans the
 * reservations, sets the window up and turns the profile on; the hand-over
 * that follows frees each window page straight into Ki.  Single-threaded,
 * interrupts off; no worker yet (early_initcall starts it).
 */
void __init madoki_v54_memblock_init(void)
{
	struct zone *zone = madoki_v54_managed_zone();
	unsigned long base, nr, words, nodes, total, flags, i, ws, we, reach;
	struct madoki_v54_pool_chunk *c;
	struct madoki_v57_span span;
	unsigned long clusters;
	unsigned long *hmem;
	u16 *cnt;

	if (madoki_v54_boot != MADOKI_V54_BOOT_EARLY || !zone)
		return;
	if (debug_guardpage_minorder()) {
		pr_warn("madoki_v54: early start refused (guard pages)\n");
		return;
	}
	base = ALIGN_DOWN(zone->zone_start_pfn, pageblock_nr_pages);
	nr = DIV_ROUND_UP(zone_end_pfn(zone) - base, pageblock_nr_pages);
	words = madoki_v57_hmap_size(&v54.heads, base, nr << pageblock_order);
	cnt = madoki_v57_boot_alloc(zone, nr * sizeof(*cnt));
	hmem = madoki_v57_boot_alloc(zone, words * sizeof(*hmem));
	if (!cnt || !hmem)
		goto fail;
	madoki_v57_hmap_setup(&v54.heads, hmem);

	/* size the node pool for the span (plus growth before the worker) */
	madoki_v57_memblock_scan(zone, cnt, base, nr);
	if (!madoki_v57_boot_span(zone, cnt, base, nr, &span, &clusters))
		goto fail;
	madoki_v59_boot_bounds(zone, base, &span, &ws, &we);
	nodes = madoki_v54_pool_need(((we - ws) >> pageblock_order) + 16 +
				     MADOKI_V57_BOOT_HEADROOM);
	c = madoki_v57_boot_alloc(zone, struct_size(c, nodes, nodes));
	if (!c)
		goto fail;
	c->nr = nodes;
	c->boot = true;

	/* again, now with Ki's own metadata in memblock */
	total = madoki_v57_memblock_scan(zone, cnt, base, nr);
	if (!madoki_v57_boot_span(zone, cnt, base, nr, &span, &clusters))
		goto fail;
	reach = madoki_v59_boot_bounds(zone, base, &span, &ws, &we);
	if (madoki_v54_pool_need((we - ws) >> pageblock_order) > c->nr) {
		pr_err("madoki_v54: boot window of %lu blocks exceeds the node pool\n",
		       (we - ws) >> pageblock_order);
		goto fail;
	}

	v54.zone = zone;
	v54.blk_free = cnt;
	v54.blk_base = base;
	v54.blk_nr = nr;
	madoki_v57_boot_blk = cnt;
	madoki_v57_boot_blk_nr = nr;
	madoki_v57_boot_hmap = hmem;
	madoki_v57_boot_hmap_words = words;
	v54.init_blocks = (we - ws) >> pageblock_order;
	v54.init_reserved_pages = span.pages;
	v54.init_uncovered_pages = total - span.pages;
	v54.init_clusters = clusters;
	v54.init_reach_blocks = reach;
	v54.boot_headroom_blocks = c->nr / (pageblock_nr_pages / 2) -
				   v54.init_blocks;
	memset(cnt, 0, nr * sizeof(*cnt));	/* now: Ki pages per block */

	madoki_v54_set_legacy_gates(true);
	spin_lock_irqsave(&zone->lock, flags);
	madoki_v54_chunk_link_locked(c);
	v54.retype_authorized = true;
	for (i = ws; i < we; i += pageblock_nr_pages)
		set_pageblock_migratetype(pfn_to_page(i), MIGRATE_UNMOVABLE);
	v54.retype_authorized = false;
	WRITE_ONCE(v54.win_start, ws);
	WRITE_ONCE(v54.win_end, we);
	v54.grown_at[0] = v54.grown_at[1] = jiffies;
	v54.nr_free = 0;
	v54.stray_pending = false;
	v54.boot_early = true;
	v54.boot_enabled = true;
	v54.enabled_ns = local_clock();
	WRITE_ONCE(v54.active, true);
	madoki_v59_anchor_set(zone);
	v54.gen++;
	madoki_v54_mirror_store_locked(zone);
	madoki_v57_log(MADOKI_V57_EV_INIT, ws, 0);
	spin_unlock_irqrestore(&zone->lock, flags);
	pr_info("madoki_v54: early window=[%lu,%lu) blocks=%lu reserved_pages=%lu uncovered_pages=%lu clusters=%lu pool_nodes=%lu headroom_blocks=%lu anchor=%s reach_blocks=%lu\n",
		ws, we, v54.init_blocks, v54.init_reserved_pages,
		v54.init_uncovered_pages, clusters, c->nr,
		v54.boot_headroom_blocks,
		v54.anchor == MADOKI_V59_ANCHOR_HIGH ? "high" :
		v54.anchor == MADOKI_V59_ANCHOR_LOW ? "low" : "none", reach);
	return;
fail:
	/* memblock memory taken so far stays reserved (a few KiB) */
	memset(&v54.heads, 0, sizeof(v54.heads));
	pr_err("madoki_v54: early start failed, profile stays off\n");
}

/*
 * early_initcall: workqueues and GFP_KERNEL allocations work (before SMP
 * bring-up and the other initcalls).  Start the worker: it grows the node
 * pool ahead of the window and first evacuates any movable page from the
 * window.
 */
static int __init madoki_v57_boot_worker(void)
{
	struct zone *zone = v54.zone;

	if (!v54.boot_early || !READ_ONCE(v54.active))
		return 0;
	mutex_lock(&madoki_v54_profile_mutex);
	if (!v54.wq) {
		v54.wq = alloc_workqueue("madoki_v54",
					 WQ_UNBOUND | WQ_MEM_RECLAIM, 1);
		if (v54.wq)
			INIT_DELAYED_WORK(&v54.work, madoki_v54_workfn);
	}
	madoki_v54_pool_ensure(zone, madoki_v54_window_blocks() +
				     MADOKI_V54_MAX_GROW_PER_TICK);
	v54.init_evac = true;
	madoki_v57_snapshot("early_initcall", true);
	if (v54.wq)
		queue_delayed_work(v54.wq, &v54.work, 0);
	mutex_unlock(&madoki_v54_profile_mutex);
	pr_info("madoki_v54: worker started window=[%lu,%lu) nr_free=%lu nr_ext=%lu sync_grows=%lu pool_total=%lu wq=%d\n",
		v54.win_start, v54.win_end, v54.nr_free, v54.nr_ext,
		v54.expand_sync, v54.pool_total, !!v54.wq);
	return 0;
}
early_initcall(madoki_v57_boot_worker);

static int __init madoki_v54_boot_init(void)
{
	int ret;

	if (madoki_v54_boot != MADOKI_V54_BOOT_ON)
		return 0;
	mutex_lock(&madoki_v54_profile_mutex);
	ret = madoki_v54_enable();
	if (!ret)
		v54.boot_enabled = true;
	mutex_unlock(&madoki_v54_profile_mutex);
	madoki_v57_snapshot("core_initcall", true);
	pr_info("madoki_v54: boot enable ret=%d window=[%lu,%lu)\n", ret,
		v54.win_start, v54.win_end);
	return 0;
}
core_initcall(madoki_v54_boot_init);

/* End of kernel boot (before init runs): where everything landed. */
static int __init madoki_v57_boot_done(void)
{
	if (madoki_v54_boot != MADOKI_V54_BOOT_OFF)
		madoki_v57_snapshot("late_initcall", true);
	return 0;
}
late_initcall_sync(madoki_v57_boot_done);

static int madoki_v54_kick_set(void *data, u64 val)
{
	if (val)
		set_bit(MADOKI_V54_KICK_MISS, &v54.kick);
	madoki_v54_kick();
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(madoki_v54_kick_fops, NULL, madoki_v54_kick_set,
			 "%llu\n");

static int madoki_v54_stats_show(struct seq_file *m, void *v)
{
	struct zone *zone = v54.zone;
	struct rb_node *last;
	unsigned long largest = 0;
	u8 max_fit = 0;
	int i;

	if (zone && v54.active) {
		unsigned long flags;

		spin_lock_irqsave(&zone->lock, flags);
		last = rb_last(&v54.size_root.rb_root);
		if (last)
			largest = rb_entry(last, struct madoki_v54_ext,
					   size_rb)->len;
		if (v54.size_root.rb_root.rb_node)
			max_fit = rb_entry(v54.size_root.rb_root.rb_node,
					   struct madoki_v54_ext,
					   size_rb)->sub_fit;
		spin_unlock_irqrestore(&zone->lock, flags);
	}
#define P(x) seq_printf(m, "%s %lu\n", #x, (unsigned long)(x))
#define A(x) seq_printf(m, "v54.%s %ld\n", #x, atomic_long_read(&v54.x))
	seq_printf(m, "active %d\n", READ_ONCE(v54.active));
	P(v54.win_start);
	P(v54.win_end);
	seq_printf(m, "window_blocks %lu\n", madoki_v54_window_blocks());
	P(v54.gen);
	P(v54.nr_free);
	seq_printf(m, "zone_free %lu\n",
		   zone ? zone_page_state(zone, NR_FREE_PAGES) : 0);
	seq_printf(m, "v54.ki_valid %d\n", READ_ONCE(v54.active));
	P(v54.nr_ext);
	P(largest);
	P(max_fit);
	P(v54.pool_total);
	P(v54.pool_free);
	P(v54.ki_hit);
	P(v54.ki_hit_pages);
	P(v54.soft_ki_hit);
	P(v54.soft_ki_pages);
	P(v54.ki_miss);
	seq_puts(m, "ki_miss_order");
	for (i = 0; i < NR_PAGE_ORDERS; i++)
		seq_printf(m, " %lu", v54.ki_miss_order[i]);
	seq_putc(m, '\n');
	P(v54.pool_grows);
	P(v54.ki_inconsistent);
	/* #56: Ki free list */
	seq_printf(m, "v54.max_fit %d\n", READ_ONCE(v54.max_fit));
	P(v54.max_nr_ext);
	P(v54.ki_free_ops);
	P(v54.ki_free_pages);
	P(v54.ki_merge_left);
	P(v54.ki_merge_right);
	P(v54.ki_merge_both);
	P(v54.ki_new_ext);
	P(v54.ki_take_ops);
	P(v54.ki_take_pages);
	P(v54.ki_take_end);
	P(v54.ki_take_split);
	P(v54.ki_rekey_inplace);
	P(v54.ki_rekey_moved);
	P(v54.shrink_hold_reserved);
	P(v54.ki_absorb_chunks);
	P(v54.ki_absorb_pages);
	P(v54.ki_eject_pages);
	P(v54.ki_isolate_eject);
	P(v54.ki_isolate_absorb);
	P(v54.ki_isolate_refused);
	P(v54.ki_takeoff);
	P(v54.ki_straddle_free);
	P(v54.ki_spill);
	P(v54.ki_node_short);
	P(v54.stray_buddy);
	P(v54.stray_absorbed);
	seq_printf(m, "ki_last_resort %lu %lu %lu\n",
		   v54.ki_last_resort[MIGRATE_UNMOVABLE],
		   v54.ki_last_resort[MIGRATE_MOVABLE],
		   v54.ki_last_resort[MIGRATE_RECLAIMABLE]);
	P(v54.ki_last_resort_pages);
	P(v54.expand_reject_pool);
	A(strict_alloc_bypass);
	A(strict_free_bypass);
	seq_printf(m, "ki_strict %d\n", READ_ONCE(madoki_v54_ki_strict));
	P(v54.expand_seed);
	P(v54.expand_sync);
	P(v54.expand_async);
	P(v54.expand_reject_cost);
	P(v54.expand_reject_type);
	P(v54.expand_reject_max);
	P(v54.shrink_slack);
	P(v54.shrink_pressure);
	P(v54.evac_calls);
	P(v54.evac_pages_before);
	P(v54.evac_pages_after);
	P(v54.purify_calls);
	P(v54.evac_ret_ok);
	P(v54.evac_ret_busy);
	P(v54.evac_ret_other);
	A(loans);
	A(loan_pages);
	A(loan_fail);
	A(unmov_in_pages);
	A(unmov_out_pages);
	A(unmov_other_zone_pages);
	A(reclaimable_in_pages);
	A(movable_in_loan);
	A(movable_in_emergency);
	A(movable_in_other);
	A(movable_in_race);
	A(movable_in_soft);
	seq_printf(m, "soft_open %d\n", madoki_v54_soft_open());
	seq_printf(m, "reserve %lu\n", madoki_v54_reserve());
	P(v54.merge_barrier);
	P(v54.straddle_split);
	P(v54.steal_block_refused);
	P(v54.highatomic_refused);
	P(v54.capture_refused);
	A(compaction_target_refused);
	P(v54.retype_violation);
	P(v54.mirror_drift);
	P(v54.pressure_ticks);
	P(v54.demand_ewma);
	P(v54.demand_peak);
	P(v54.drain);
	P(v54.ki_edge_avoid);
	P(v54.oracle_checks);
	P(v54.oracle_mismatch);
	P(v54.worker_ticks);
	/* #55 */
	P(v54.boot_enabled);
	P(v54.seed_cluster_blocks);
	seq_puts(m, "expand_reject_mt");
	for (i = 0; i < MIGRATE_TYPES; i++)
		seq_printf(m, " %lu", v54.expand_reject_mt[i]);
	seq_putc(m, '\n');
	P(v54.highatomic_unreserved);
	P(v54.highatomic_edge_refused);
	seq_printf(m, "nr_reserved_highatomic %lu\n",
		   zone ? zone->nr_reserved_highatomic : 0);
	P(v54.regrow_recent);
	P(v54.shrink_hold_miss);
	P(v54.shrink_hold_age);
	P(v54.soft_refill_capped);
	P(v54.soft_pcp_returned);
	P(v54.soft_edge_pick);
	P(v54.soft_right);
	P(v54.worker_guard_refused);
	A(movable_in_soft_pcp);
	A(movable_in_soft_buddy);
	A(movable_in_bulk);
	A(unmov_fallback_zone_pages);
	P(v54.ki_tiebreak_moved);
	P(v54.migrated_pages);
	P(v54.evac_stopped_early);
	P(v54.evac_pages_left);
	P(v54.drains);
	P(v54.outside_polluted_free);
	P(v54.outside_live_u_blocks);
	/* #57 */
	seq_printf(m, "boot_mode %d\n", madoki_v54_boot);
	P(v54.boot_early);
	P(v54.init_blocks);
	P(v54.init_reserved_pages);
	P(v54.init_uncovered_pages);
	P(v54.init_clusters);
	P(v54.boot_headroom_blocks);
	P(v54.init_evac_runs);
	P(v54.init_evac_before);
	P(v54.init_evac_after);
	seq_puts(m, "resize_events");
	for (i = 0; i < MADOKI_V57_EV_NR; i++)
		seq_printf(m, " %s=%lu", madoki_v57_ev_name[i],
			   madoki_v57_ev_count[i]);
	seq_putc(m, '\n');
	for (i = 0; i < 2; i++) {
		int mt, b;

		seq_printf(m, "alloc_mt_%s", i ? "other" : "managed");
		for (mt = 0; mt < MIGRATE_PCPTYPES; mt++)
			for (b = 0; b < MIGRATE_TYPES; b++)
				seq_printf(m, " %ld",
					   atomic_long_read(&v54.alloc_mt[i][mt][b]));
		seq_putc(m, '\n');
	}
	/* #58: one "v58.<name> <value>" line each */
	for (i = 0; i < 2; i++) {
		const char *t = i ? "r" : "u";
		int k;

		for (k = 0; k < MADOKI_V58_LEAVE_NR; k++)
			seq_printf(m, "v58.leave_%s_%s %lu\n", t,
				   madoki_v58_leave_name[k], v54.leave[i][k]);
		seq_printf(m, "v58.wmark_skip_%s %ld\n", t,
			   atomic_long_read(&v54.wmark_skip[i]));
		seq_printf(m, "v58.wmark_skip_kifit_%s %ld\n", t,
			   atomic_long_read(&v54.wmark_skip_kifit[i]));
		seq_printf(m, "v58.drain_outside_%s %ld\n", t,
			   atomic_long_read(&v54.drain_outside[i]));
	}
	for (i = 0; i < 3; i++)
		seq_printf(m, "v58.withheld_%s %ld\n",
			   i == 0 ? "min" : i == 1 ? "low" : "high",
			   atomic_long_read(&v54.withheld[i]));
	for (i = 0; i < MADOKI_V58_LS_NR; i++)
		seq_printf(m, "v58.loan_skip_%s %ld\n", madoki_v58_ls_name[i],
			   atomic_long_read(&v54.loan_skip[i]));
	seq_printf(m, "v58.loan_fail_wmark %ld\n",
		   atomic_long_read(&v54.loan_fail_wmark));
	seq_printf(m, "v58.loan_fail_rmqueue %ld\n",
		   atomic_long_read(&v54.loan_fail_rmqueue));
	seq_printf(m, "v58.loan_last %d\n", READ_ONCE(madoki_v58_loan_last));
	seq_printf(m, "v58.grow_free_pages %lu\n", v54.grow_free_pages);
	seq_printf(m, "v58.grow_movable_pages %lu\n", v54.grow_movable_pages);
	for (i = 0; i < 4; i++)
		seq_printf(m, "v58.pagecache_%s_%s %ld\n",
			   i & 2 ? "bdev" : "other", i & 1 ? "in" : "out",
			   atomic_long_read(&v54.pagecache[i >> 1][i & 1]));
	seq_printf(m, "v58.oom_calls %lu\n", READ_ONCE(madoki_v58_oom_calls));
	seq_printf(m, "v58.oom_kills %lu\n", READ_ONCE(madoki_v58_oom_kills));
	seq_printf(m, "v58.ticks %lu\n", READ_ONCE(madoki_v58_ring_n));
	seq_printf(m, "v58.pack_right %d\n", READ_ONCE(v54.pack_right));
	seq_printf(m, "v58.pack_resorts %lu\n", v54.pack_resorts);
	seq_printf(m, "v58.reclaimable_out_pages %ld\n",
		   atomic_long_read(&v54.reclaimable_out_pages));
	seq_printf(m, "v58.grow_guard_stops %lu\n", v54.grow_guard_stops);
	seq_printf(m, "v58.evac_target_refused %lu\n", v54.evac_target_refused);
	seq_printf(m, "v58.oom_drains %ld\n", atomic_long_read(&v54.oom_drains));
	seq_printf(m, "v58.oom_drain_rescues %ld\n",
		   atomic_long_read(&v54.oom_drain_rescues));
	seq_printf(m, "v58.bdev_movable %ld\n",
		   atomic_long_read(&v54.bdev_movable));
	seq_printf(m, "knobs58 memavail_holdback=%d pack_anchor=%d steer_reclaimable=%d highatomic_ki_first=%d soft_open_mark=%u oom_drain=%d grow_guard=%d reserve_cap=%u bdev_movable=%d\n",
		   madoki_v58_memavail, madoki_v58_pack_anchor,
		   madoki_v58_steer_reclaimable,
		   madoki_v58_highatomic_ki_first, madoki_v58_soft_open_mark,
		   madoki_v58_oom_drain, madoki_v58_grow_guard,
		   madoki_v58_reserve_cap, madoki_v58_bdev_movable);
	seq_printf(m, "v59.anchor %d\n", READ_ONCE(v54.anchor));
	seq_printf(m, "v59.anchor_pfn %lu\n", v54.anchor_pfn);
	seq_printf(m, "v59.shrink_hold_anchor %lu\n", v54.shrink_hold_anchor);
	seq_printf(m, "v59.init_reach_blocks %lu\n", v54.init_reach_blocks);
	for (i = 0; i < MADOKI_V59_V_NR; i++)
		seq_printf(m, "v59.oom_entry_%s %lu\n", madoki_v59_verdict_name[i],
			   READ_ONCE(madoki_v59_entry_verdict[i]));
	for (i = 0; i < MADOKI_V59_V_NR; i++)
		seq_printf(m, "v59.oom_kill_%s %lu\n", madoki_v59_verdict_name[i],
			   READ_ONCE(madoki_v59_kill_verdict[i]));
	seq_printf(m, "knobs59 anchor_hold=%d oom_loan=%d\n",
		   madoki_v59_anchor_hold, madoki_v59_oom_loan);
	for (i = 0; i < MADOKI_V60_X_NR; i++) {
		const char *kn = madoki_v60_kind_name[i];

		seq_printf(m, "v60.%s_runs %lu\n", kn, v54.x_runs[i]);
		seq_printf(m, "v60.%s_fit %lu\n", kn, v54.x_fit[i]);
		seq_printf(m, "v60.%s_fail %lu\n", kn, v54.x_fail[i]);
		seq_printf(m, "v60.%s_blocks %lu\n", kn, v54.x_blocks[i]);
	}
	for (i = 0; i < MADOKI_V60_HIST; i++)
		seq_printf(m, "v60.blocks_hist%d %lu\n", i, v54.x_hist[i]);
	seq_printf(m, "v60.waited %lu\n", v54.x_waited);
	seq_printf(m, "v60.replans %lu\n", v54.x_replans);
	seq_printf(m, "v60.lru_drain_all %lu\n", v54.x_lru_drain_all);
	seq_printf(m, "v60.race %lu\n", v54.x_race);
	seq_printf(m, "v60.stop_noplan %lu\n", v54.x_stop_noplan);
	seq_printf(m, "v60.stop_cached %lu\n", v54.x_stop_cached);
	seq_printf(m, "v60.stop_pool %lu\n", v54.x_stop_pool);
	seq_printf(m, "v60.stop_signal %lu\n", v54.x_stop_signal);
	seq_printf(m, "v60.movable %lu\n", v54.x_movable);
	seq_printf(m, "v60.migrated %lu\n", v54.x_migrated);
	seq_printf(m, "v60.migrated_req %lu\n", v54.x_migrated_req);
	seq_printf(m, "v60.blocked %lu\n", v54.x_blocked);
	seq_printf(m, "v60.unmov %lu\n", v54.x_unmov);
	seq_printf(m, "v60.blocks_clean %lu\n", v54.x_blocks_clean);
	seq_printf(m, "v60.blocks_mixed %lu\n", v54.x_blocks_mixed);
	seq_printf(m, "v60.blocks_unmov %lu\n", v54.x_blocks_unmov);
	seq_printf(m, "v60.claim_try %lu\n", v54.x_claim_try);
	seq_printf(m, "v60.claim_more %lu\n", v54.x_claim_more);
	seq_printf(m, "v60.queued %lu\n", v54.x_queued);
	seq_printf(m, "v60.queue %lu\n", READ_ONCE(v54.x_queue));
	seq_printf(m, "v60.queue_fit %lu\n", v54.x_queue_fit);
	seq_printf(m, "v60.req_ns_sum %lu\n", v54.x_ns_sum);
	seq_printf(m, "v60.req_ns_max %lu\n", v54.x_ns_max);
	seq_printf(m, "v60.active %d\n", atomic_read(&v54.x_active));
	seq_printf(m, "v60.nested %ld\n", atomic_long_read(&v54.x_nested));
	seq_printf(m, "v60.skip_wmark %ld\n",
		   atomic_long_read(&v54.x_skip_wmark));
	seq_printf(m, "v60.skip_ctx %ld\n", atomic_long_read(&v54.x_skip_ctx));
	seq_printf(m, "v60.skip_busy %ld\n",
		   atomic_long_read(&v54.x_skip_busy));
	seq_printf(m, "v60.wait_fit %ld\n", atomic_long_read(&v54.x_wait_fit));
	seq_printf(m, "v60.pend %u\n", READ_ONCE(v54.nr_pend));
	seq_printf(m, "v60.pend_left %lu\n", READ_ONCE(v54.pend_left));
	seq_printf(m, "v60.pend_retries %lu\n", v54.pend_retries);
	seq_printf(m, "v60.pend_cleared %lu\n", v54.pend_cleared);
	seq_printf(m, "v60.pend_dropped %lu\n", v54.pend_dropped);
	seq_printf(m, "v60.pend_overflow %lu\n", v54.pend_overflow);
	seq_printf(m, "v60.ext_log %lu\n", READ_ONCE(madoki_v60_xlog_n));
	seq_printf(m, "v61.near_try %lu\n", v54.near_try);
	seq_printf(m, "v61.near_hit %lu\n", v54.near_hit);
	seq_printf(m, "v61.near_pages %lu\n", v54.near_pages);
	seq_printf(m, "v61.near_dist %lu %lu %lu %lu\n", v54.near_dist[0],
		   v54.near_dist[1], v54.near_dist[2], v54.near_dist[3]);
	seq_printf(m, "v61.near_claim_try %lu\n", v54.near_claim_try);
	seq_printf(m, "v61.near_claim_hit %lu\n", v54.near_claim_hit);
	seq_printf(m, "v61.near_claim_pages %lu\n", v54.near_claim_pages);
	seq_printf(m, "v61.near_claim_dist %lu\n", v54.near_claim_dist);
	seq_printf(m, "v61.cover_pressure %lu\n", v54.cover_pressure);
	seq_printf(m, "v61.cover_reject %lu\n", v54.cover_reject);
	seq_printf(m, "v61.cover_race %lu\n", v54.cover_race);
	seq_printf(m, "v61.shrink_hold_table %lu\n", v54.shrink_hold_table);
	seq_printf(m, "v61.outside_table_blocks %lu\n",
		   READ_ONCE(v54.outside_table_blocks));
	seq_printf(m, "v61.outside_table_pages %lu\n",
		   READ_ONCE(v54.outside_table_pages));
	seq_printf(m, "v61.compact_source_refused %ld\n",
		   atomic_long_read(&v54.compact_source_refused));
	seq_printf(m, "v61.highatomic_zone_refused %ld\n",
		   atomic_long_read(&v54.highatomic_zone_refused));
	seq_printf(m, "v61.cover_init side=%d limit=%lu blocks=%lu unmovable_blocks=%lu covered=%lu reserved=%lu\n",
		   v54.cover_init_side, v54.cover_init_limit,
		   v54.cover_init_blocks, v54.cover_init_found,
		   v54.cover_init_covered, v54.cover_init_reserved);
	seq_printf(m, "knobs61 near_reach=%u near_claim_reach=%u cover=%d cover_init_pct=%u highatomic_reserve=%d compact_skip_window=%d compact_skip_mixed_min_order=%u\n",
		   madoki_v61_near_reach, madoki_v61_near_claim_reach,
		   madoki_v61_cover, madoki_v61_cover_init_pct,
		   madoki_v61_highatomic_reserve, madoki_v61_compact_skip,
		   pageblock_hybrid_skip_min_order);
	seq_printf(m, "ki_timing %d\n", READ_ONCE(madoki_v57_timing));
	seq_printf(m, "knobs grow_highatomic=%d shrink_hysteresis=%d shrink_min_age_ms=%u soft_refill_cap=%u worker_guard=%d ki_tiebreak=%d soft_edge=%d seed_cluster=%d seed_max=%u\n",
		   madoki_v54_grow_highatomic, madoki_v54_shrink_hysteresis,
		   madoki_v54_shrink_min_age_ms, madoki_v54_soft_refill_cap,
		   madoki_v54_worker_guard, madoki_v54_ki_tiebreak,
		   madoki_v54_soft_edge, madoki_v54_seed_cluster,
		   madoki_v54_seed_max);
#undef P
#undef A
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(madoki_v54_stats);

struct madoki_v54_vres {
	bool active, pass;
	int max_fit, root_fit;
	unsigned long start, end, nr_free, nr_ext, pool_total, pool_free;
	unsigned long addr_nodes, size_nodes, sum, ki_pages, largest;
	unsigned long bad_order, bad_aug, bad_cover, bad_page, bad_type;
	unsigned long bad_buddy, isolate_ki, stray_ki, straddle, bad_blk;
	unsigned long bad_pool, bad_root, errors;
	unsigned long bad_tag, bad_hmap, head_bits;
	unsigned long buddy_free, nr_free_pages, unaccepted;
	long acct_diff;
	unsigned long ha_blocks, ha_reserved;
	int anchor;
	unsigned long anchor_pfn, anchor_detached;	/* #59 */
};

static u8 madoki_v54_sub_fit(struct rb_node *n)
{
	return n ? rb_entry(n, struct madoki_v54_ext, size_rb)->sub_fit : 0;
}

/*
 * Full consistency check of the Ki free list, under one hold of zone->lock:
 *  - extents in address order (head bitmap): inside the window, never
 *    touching, made only of PageKi pages of non-isolated blocks; the first
 *    and the last page point to the extent, every other page has private 0;
 *  - head bitmap: one bit per extent, upper levels consistent;
 *  - size tree order and augmentation, and the published max_fit;
 *  - node counts and the pool bound (window_pages / 2 nodes);
 *  - every PageKi page of the zone lies in the window and is counted
 *    (pages = sum of extents = nr_free, per block = blk_free), no PageBuddy
 *    page in a non-isolated window block, no buddy chunk across an edge,
 *    window blocks UNMOVABLE or ISOLATE;
 *  - NR_FREE_PAGES = non-isolated buddy pages + Ki pages (+ unaccepted);
 *  - no Ki error was ever counted (inconsistency, node shortage, spill,
 *    stray buddy chunk).
 * With the profile off only the zone scan and the accounting apply.
 */
static void madoki_v54_verify_locked(struct zone *zone,
				     struct madoki_v54_vres *r)
{
	unsigned long pfn, prev_end = 0, blk, zend = zone_end_pfn(zone);
	struct madoki_v54_ext *e, *prev = NULL;
	struct madoki_v57_hmap *h = &v54.heads;
	struct rb_node *n;
	int o, mt, tries, l;

	lockdep_assert_held(&zone->lock);
	memset(r, 0, sizeof(*r));
	r->active = v54.active && v54.zone == zone;
	r->start = r->active ? v54.win_start : 0;
	r->end = r->active ? v54.win_end : 0;
	r->nr_free = v54.nr_free;
	r->nr_ext = v54.nr_ext;
	r->pool_total = v54.pool_total;
	r->pool_free = v54.pool_free;
	r->max_fit = READ_ONCE(v54.max_fit);
	r->root_fit = v54.size_root.rb_root.rb_node ?
		      madoki_v54_sub_fit(v54.size_root.rb_root.rb_node) : -1;

	if (r->active && h->levels) {
		for (l = 0; l < h->levels; l++) {
			unsigned long w;

			for (w = 0; w < h->words[l]; w++) {
				unsigned long word = h->lvl[l][w];

				if (!l)
					r->head_bits += hweight_long(word);
				if (l + 1 < h->levels &&
				    !!word != !!(h->lvl[l + 1][w / BITS_PER_LONG] &
						 BIT(w % BITS_PER_LONG)))
					r->bad_hmap++;
			}
		}
		madoki_v57_for_each_ext(e) {
			unsigned long end;

			if (r->addr_nodes++ > r->nr_ext) {
				r->bad_hmap++;	/* a head without its extent */
				break;
			}
			end = e->start + e->len;
			r->sum += e->len;
			r->largest = max(r->largest, e->len);
			if (!e->len || (r->addr_nodes > 1 && e->start <= prev_end))
				r->bad_order++;	/* empty, overlapping or touching */
			prev_end = end;
			if (e->start < r->start || end > r->end || !e->len) {
				r->bad_cover++;
				continue;
			}
			if (madoki_v57_tag(end - 1) != e)
				r->bad_tag++;
			for (pfn = e->start; pfn < end; pfn++) {
				struct page *page = pfn_to_page(pfn);
				unsigned long want = 0;

				if (!PageKi(page))
					r->bad_page++;
				if (pfn == e->start || pfn == end - 1)
					want = (unsigned long)e;
				if (page_private(page) != want)
					r->bad_tag++;
			}
		}
		if (r->head_bits != r->addr_nodes)
			r->bad_hmap++;
	}
	for (n = rb_first(&v54.size_root.rb_root); n; n = rb_next(n)) {
		u8 want;

		e = rb_entry(n, struct madoki_v54_ext, size_rb);
		r->size_nodes++;
		/* strictly increasing in the tree's own order (#58: pack side) */
		if (prev && !madoki_v57_size_less(prev, e))
			r->bad_order++;
		want = madoki_v54_fit(e->start, e->len);
		if (e->fit != want)
			r->bad_aug++;
		want = max3(want, madoki_v54_sub_fit(n->rb_left),
			    madoki_v54_sub_fit(n->rb_right));
		if (e->sub_fit != want)
			r->bad_aug++;
		prev = e;
	}
	if (rb_first_cached(&v54.size_root) != rb_first(&v54.size_root.rb_root))
		r->bad_order++;
	if (r->root_fit != r->max_fit)
		r->bad_root++;
	if (r->addr_nodes != r->size_nodes || r->addr_nodes != r->nr_ext ||
	    r->nr_ext + r->pool_free != r->pool_total)
		r->bad_pool++;
	if (r->active && r->pool_total <
	    madoki_v54_pool_need((r->end - r->start) >> pageblock_order))
		r->bad_pool++;

	/* every page of the zone */
	for (blk = ALIGN_DOWN(zone->zone_start_pfn, pageblock_nr_pages);
	     blk < zend; blk += pageblock_nr_pages) {
		unsigned long s = max(blk, zone->zone_start_pfn);
		unsigned long t = min(blk + pageblock_nr_pages, zend), cnt = 0;
		bool in = blk >= r->start && blk < r->end, iso;

		if (!pfn_to_online_page(s))
			continue;
		mt = get_pfnblock_migratetype(pfn_to_page(s), s);
		iso = is_migrate_isolate(mt);
		if (in && mt != MIGRATE_UNMOVABLE && !iso)
			r->bad_type++;
		if (is_migrate_highatomic(mt))
			r->ha_blocks++;
		for (pfn = s; pfn < t;) {
			struct page *page = pfn_to_page(pfn);
			unsigned long nr;

			if (PageKi(page)) {
				cnt++;
				if (!in)
					r->stray_ki++;
				else if (iso)
					r->isolate_ki++;
				pfn++;
				continue;
			}
			if (!PageBuddy(page)) {
				pfn++;
				continue;
			}
			nr = 1UL << buddy_order(page);
			if (in && !iso)
				r->bad_buddy++;
			if (r->end > r->start && pfn < r->end &&
			    pfn + nr > r->start &&
			    (pfn < r->start || pfn + nr > r->end))
				r->straddle++;
			pfn += nr;
		}
		r->ki_pages += cnt;
		if (in && v54.blk_free) {
			unsigned long idx = (blk - v54.blk_base) >> pageblock_order;

			if (idx < v54.blk_nr && v54.blk_free[idx] != cnt)
				r->bad_blk++;
		}
	}

	/* NR_FREE_PAGES against the lists and Ki */
	for (o = 0; o < NR_PAGE_ORDERS; o++) {
		for (mt = 0; mt < MIGRATE_TYPES; mt++) {
			struct list_head *l;
			unsigned long cnt = 0;

			if (is_migrate_isolate(mt))
				continue;
			list_for_each(l, &zone->free_area[o].free_list[mt])
				cnt++;
			r->buddy_free += cnt << o;
		}
	}
#ifdef CONFIG_UNACCEPTED_MEMORY
	r->unaccepted = zone_page_state(zone, NR_UNACCEPTED);
#endif
	/* a concurrent vmstat fold can hide a per-cpu delta for a moment */
	for (tries = 0; tries < 16; tries++) {
		r->nr_free_pages = zone_page_state_snapshot(zone, NR_FREE_PAGES);
		r->acct_diff = (long)r->nr_free_pages -
			       (long)(r->buddy_free + r->ki_pages + r->unaccepted);
		if (!r->acct_diff)
			break;
		cpu_relax();
	}
	r->ha_reserved = zone->nr_reserved_highatomic;
	/* #59: a held anchor is where the window started */
	r->anchor = v54.anchor;
	r->anchor_pfn = v54.anchor_pfn;
	if (r->active && READ_ONCE(madoki_v59_anchor_hold) && r->anchor &&
	    (r->anchor == MADOKI_V59_ANCHOR_HIGH ? r->end : r->start) !=
	    r->anchor_pfn)
		r->anchor_detached++;
	r->errors = v54.ki_inconsistent + v54.ki_node_short + v54.ki_spill +
		    v54.stray_buddy;

	if (!r->active) {
		r->pass = !r->ki_pages && !r->acct_diff;
		return;
	}
	r->pass = r->sum == r->ki_pages && r->sum == r->nr_free &&
		  !r->bad_order && !r->bad_aug && !r->bad_cover &&
		  !r->bad_page && !r->bad_type && !r->bad_buddy &&
		  !r->isolate_ki && !r->stray_ki && !r->straddle &&
		  !r->bad_blk && !r->bad_pool && !r->bad_root &&
		  !r->bad_tag && !r->bad_hmap &&
		  !r->errors && !r->acct_diff && !r->anchor_detached &&
		  r->ha_reserved <= r->ha_blocks * pageblock_nr_pages;
}

static void madoki_v54_verify_print(struct seq_file *m,
				    struct madoki_v54_vres *r)
{
	seq_printf(m, "window %lu-%lu blocks %lu ki_valid %d\n", r->start,
		   r->end, (r->end - r->start) >> pageblock_order, r->active);
	seq_printf(m, "nr_free %lu walked_free %lu ki_sum %lu\n", r->nr_free,
		   r->ki_pages, r->sum);
	seq_printf(m, "addr_nodes %lu size_nodes %lu nr_ext %lu\n",
		   r->addr_nodes, r->size_nodes, r->nr_ext);
	seq_printf(m, "bad_order %lu bad_cover %lu bad_aug %lu bad_head %lu bad_type %lu straddle %lu bad_blk_free %lu\n",
		   r->bad_order, r->bad_cover, r->bad_aug, r->bad_page,
		   r->bad_type, r->straddle, r->bad_blk);
	seq_printf(m, "ki pool_total %lu pool_free %lu largest %lu max_fit %d root_fit %d bad_buddy %lu isolate_ki %lu stray_ki %lu bad_pool %lu bad_root %lu errors %lu\n",
		   r->pool_total, r->pool_free, r->largest, r->max_fit,
		   r->root_fit, r->bad_buddy, r->isolate_ki, r->stray_ki,
		   r->bad_pool, r->bad_root, r->errors);
	seq_printf(m, "tags bad_tag %lu bad_hmap %lu head_bits %lu\n",
		   r->bad_tag, r->bad_hmap, r->head_bits);
	seq_printf(m, "acct nr_free_pages %lu buddy_free %lu ki_pages %lu unaccepted %lu diff %ld\n",
		   r->nr_free_pages, r->buddy_free, r->ki_pages, r->unaccepted,
		   r->acct_diff);
	seq_printf(m, "highatomic blocks %lu reserved_pages %lu\n",
		   r->ha_blocks, r->ha_reserved);
	seq_printf(m, "anchor %d pfn %lu detached %lu\n", r->anchor,
		   r->anchor_pfn, r->anchor_detached);
	seq_printf(m, "result: %s\n", !r->pass ? "FAIL" :
		   r->active ? "PASS" : "INACTIVE");
}

static int madoki_v54_verify_show(struct seq_file *m, void *v)
{
	struct zone *zone = madoki_v54_managed_zone();
	struct madoki_v54_vres *r;
	unsigned long flags;

	if (!zone) {
		seq_puts(m, "result: INACTIVE\n");
		return 0;
	}
	r = kmalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	spin_lock_irqsave(&zone->lock, flags);
	madoki_v54_verify_locked(zone, r);
	spin_unlock_irqrestore(&zone->lock, flags);
	madoki_v54_verify_print(m, r);
	kfree(r);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(madoki_v54_verify);

/*
 * Ki summary: extents by length (log2 buckets) and by the largest aligned
 * order they hold, and how many span pageblocks.
 */
static int madoki_v54_ki_show(struct seq_file *m, void *v)
{
	unsigned long len_hist[24] = {}, fit_hist[NR_PAGE_ORDERS] = {};
	unsigned long flags, n_ext = 0, sum = 0, spanning = 0, largest = 0;
	struct zone *zone = v54.zone;
	struct madoki_v54_ext *e;
	int i;

	if (!zone || !READ_ONCE(v54.active))
		return 0;
	spin_lock_irqsave(&zone->lock, flags);
	if (!v54.active) {
		spin_unlock_irqrestore(&zone->lock, flags);
		return 0;
	}
	madoki_v57_for_each_ext(e) {
		n_ext++;
		sum += e->len;
		largest = max(largest, e->len);
		len_hist[min_t(int, ilog2(e->len), 23)]++;
		fit_hist[e->fit]++;
		if ((e->start >> pageblock_order) !=
		    ((e->start + e->len - 1) >> pageblock_order))
			spanning++;
	}
	spin_unlock_irqrestore(&zone->lock, flags);
	seq_printf(m, "extents %lu pages %lu largest %lu spanning_blocks %lu\n",
		   n_ext, sum, largest, spanning);
	seq_puts(m, "len_log2");
	for (i = 0; i < 24; i++)
		seq_printf(m, " %lu", len_hist[i]);
	seq_puts(m, "\nfit_order");
	for (i = 0; i < NR_PAGE_ORDERS; i++)
		seq_printf(m, " %lu", fit_hist[i]);
	seq_putc(m, '\n');
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(madoki_v54_ki);

static int madoki_v54_extents_show(struct seq_file *m, void *v)
{
	struct zone *zone = v54.zone;
	unsigned long flags, shown = 0;
	struct madoki_v54_ext *e;

	if (!zone || !v54.active)
		return 0;
	spin_lock_irqsave(&zone->lock, flags);
	if (v54.active) {
		madoki_v57_for_each_ext(e) {
			if (shown++ >= 512)
				break;
			seq_printf(m, "%lu %lu %u\n", e->start, e->len, e->fit);
		}
	}
	spin_unlock_irqrestore(&zone->lock, flags);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(madoki_v54_extents);

/* One line per window block: start_pfn type free movable unmovable other. */
static int madoki_v54_blocks_show(struct seq_file *m, void *v)
{
	unsigned long start;

	if (!v54.zone || !READ_ONCE(v54.active))
		return 0;
	for (start = READ_ONCE(v54.win_start); start < READ_ONCE(v54.win_end);
	     start += pageblock_nr_pages) {
		struct madoki_v54_blkscan b;

		madoki_v54_scan_block(start, &b);
		seq_printf(m, "%lu %d %lu %lu %lu %lu\n", start,
			   get_pfnblock_migratetype(pfn_to_page(start), start),
			   b.free, b.movable, b.unmovable, b.other);
		cond_resched();
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(madoki_v54_blocks);

/*
 * Attribution of in-window pages with movable-looking content (LRU,
 * hugetlb, movable_ops) by the gfp they were allocated with (page_owner):
 *   gfp_movable  -- a movable allocation inside the window (a leak unless
 *                   counted as soft-open, loan or emergency, or absorbed
 *                   when the window grew and not yet evacuated);
 *   gfp_other    -- allocated as unmovable/reclaimable but LRU-backed,
 *                   e.g. block-device page cache (GFP_USER): legitimate;
 *   unknown      -- no page_owner record (page_owner off or pre-boot).
 * Also counts all allocated pages by gfp migratetype.
 */
static int madoki_v54_window_attr_show(struct seq_file *m, void *v)
{
	unsigned long pfn, end, mov_content[3] = {}, by_mt[MIGRATE_PCPTYPES + 1] = {};

	if (!v54.zone || !READ_ONCE(v54.active))
		return 0;
	pfn = READ_ONCE(v54.win_start);
	end = READ_ONCE(v54.win_end);
	for (; pfn < end; pfn++) {
		struct page *page = pfn_to_page(pfn), *head;
		bool movable_content;
		gfp_t gfp;
		int mt;

		if (PageBuddy(page)) {
			unsigned int order = buddy_order_unsafe(page);

			if (order <= MAX_PAGE_ORDER)
				pfn += (1UL << order) - 1;
			continue;
		}
		head = compound_head(page);
		if (!page_ref_count(head) || PageReserved(page))
			continue;
		movable_content = !PageSlab(head) && !PageTable(page) &&
				  (PageLRU(head) || PageHuge(head) ||
				   __PageMovable(head));
		if (!page_owner_gfp(head, &gfp)) {
			by_mt[MIGRATE_PCPTYPES]++;
			if (movable_content)
				mov_content[2]++;
			continue;
		}
		mt = gfp_migratetype(gfp);
		by_mt[mt < MIGRATE_PCPTYPES ? mt : MIGRATE_PCPTYPES]++;
		if (movable_content)
			mov_content[mt == MIGRATE_MOVABLE ? 0 : 1]++;
		if (!(pfn & 1023))
			cond_resched();
	}
	seq_printf(m, "window %lu-%lu\n", READ_ONCE(v54.win_start), end);
	seq_printf(m, "alloc_gfp_unmovable %lu\nalloc_gfp_movable %lu\nalloc_gfp_reclaimable %lu\nalloc_gfp_unknown %lu\n",
		   by_mt[MIGRATE_UNMOVABLE], by_mt[MIGRATE_MOVABLE],
		   by_mt[MIGRATE_RECLAIMABLE], by_mt[MIGRATE_PCPTYPES]);
	seq_printf(m, "movable_content_gfp_movable %lu\nmovable_content_gfp_other %lu\nmovable_content_unknown %lu\n",
		   mov_content[0], mov_content[1], mov_content[2]);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(madoki_v54_window_attr);

/*
 * #61: the pageblock side table of every zone of node 0 -- how many blocks
 * hold marked pages, how many hold unmovable content (by pageblock label,
 * outside and inside the window for the managed zone), how many of those
 * are mixed and how many hold nothing else (entirely reserved: such a block
 * cannot mix) -- and its verification against the pages themselves
 * (pageblock_tracking_census()).  A zone's result is PASS when no counter
 * disagrees with its bits, no free page is marked, and no slab, page
 * table, boot-reserved or (with page_owner) non-movable page is unmarked.
 */
static int madoki_v61_sidetable_show(struct seq_file *m, void *v)
{
	static const char * const mtn[MIGRATE_TYPES] = {
		[MIGRATE_UNMOVABLE] = "unmovable",
		[MIGRATE_MOVABLE] = "movable",
		[MIGRATE_RECLAIMABLE] = "reclaimable",
		[MIGRATE_HIGHATOMIC] = "highatomic",
#ifdef CONFIG_CMA
		[MIGRATE_CMA] = "cma",
#endif
#ifdef CONFIG_MEMORY_ISOLATION
		[MIGRATE_ISOLATE] = "isolate",
#endif
	};
	struct pageblock_tracking_census *c;
	pg_data_t *pgdat = NODE_DATA(0);
	bool all = true;
	int zi, in, mt;

	c = kmalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	for (zi = 0; zi < MAX_NR_ZONES; zi++) {
		struct zone *zone = &pgdat->node_zones[zi];
		bool managed = madoki_v54_tracking(zone);
		unsigned long ws = managed ? READ_ONCE(v54.win_start) : 0;
		unsigned long we = managed ? READ_ONCE(v54.win_end) : 0;
		unsigned long bad;

		if (!populated_zone(zone))
			continue;
		pageblock_tracking_census(zone, ws, we, c);
		bad = c->bad_counter + c->stale_free + c->unmarked_kernel +
		      c->unmarked_reserved + c->unmarked_owner;
		if (bad)
			all = false;
		seq_printf(m, "zone %s managed %d window %lu-%lu blocks %lu hybrid_bits %lu\n",
			   zone->name, managed, ws, we, c->blocks, c->hybrid_bits);
		for (in = 0; in < 2; in++) {
			if (in && !managed)
				break;
			seq_printf(m, "%s.%s marked_blocks %lu marked_pages %lu unmovable_blocks %lu unmovable_pages %lu mixed_blocks %lu full_blocks %lu\n",
				   zone->name, in ? "inside" : "outside",
				   c->marked_blocks[in], c->marked_pages[in],
				   c->content_blocks[in], c->content_pages[in],
				   c->mixed_blocks[in], c->full_blocks[in]);
			seq_printf(m, "%s.%s unmovable_blocks_by_label", zone->name,
				   in ? "inside" : "outside");
			for (mt = 0; mt < MIGRATE_TYPES; mt++)
				if (mtn[mt])
					seq_printf(m, " %s=%lu", mtn[mt],
						   c->label_blocks[in][mt]);
			seq_putc(m, '\n');
		}
		seq_printf(m, "%s.verify bad_counter %lu stale_free %lu unmarked_kernel %lu unmarked_reserved %lu unmarked_owner %lu owner_checked %lu owner_migrated %lu marked_owner_movable %lu first_bad_pfn %lu => %s\n",
			   zone->name, c->bad_counter, c->stale_free,
			   c->unmarked_kernel, c->unmarked_reserved,
			   c->unmarked_owner, c->owner_checked, c->owner_migrated,
			   c->marked_owner_movable, c->first_bad_pfn,
			   bad ? "FAIL" : "PASS");
	}
	seq_printf(m, "result: %s\n", all ? "PASS" : "FAIL");
	kfree(c);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(madoki_v61_sidetable);

static int madoki_v54_layout_show(struct seq_file *m, void *v)
{
	struct zone *zone = madoki_v54_managed_zone();
	struct madoki_v54_layout l;

	if (!zone)
		return 0;
	madoki_v54_layout_scan(zone, &l);
	seq_printf(m, "blocks %lu\nlive_u_blocks %lu\nreserved_blocks %lu\n",
		   l.blocks, l.live_u_blocks, l.reserved_blocks);
	seq_printf(m, "live_u_span %ld %ld\nlive_u_span_movable %lu\nlive_u_span_free %lu\nlive_u_span_u %lu\n",
		   (long)l.first_u, (long)l.last_u, l.span_movable, l.span_free,
		   l.span_u);
	seq_printf(m, "u_or_reserved_span %ld %ld\nu_or_reserved_span_movable %lu\nu_or_reserved_span_free %lu\n",
		   (long)l.all_first, (long)l.all_last, l.all_movable,
		   l.all_free);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(madoki_v54_layout);

/* ------------------------------------------------------------------ */
/* #57 debugfs: boot snapshots, resize log, Ki operation cost         */

static void madoki_v57_show_mt(struct seq_file *m, const char *name,
			       unsigned long mt[MIGRATE_PCPTYPES][MIGRATE_TYPES])
{
	int r, b;

	seq_printf(m, "  alloc_mt_%s", name);
	for (r = 0; r < MIGRATE_PCPTYPES; r++)
		for (b = 0; b < MIGRATE_TYPES; b++)
			seq_printf(m, " %lu", mt[r][b]);
	seq_putc(m, '\n');
}

/*
 * Snapshots of where pages went since the profile started: at memblock
 * hand-over (window only), early_initcall, core_initcall (madoki_v54=on),
 * late_initcall and whenever a tag is written here.  alloc_mt is pages by
 * request migratetype (UNMOVABLE, MOVABLE, RECLAIMABLE) x pageblock
 * migratetype (MIGRATE_TYPES columns), managed zone and other zones.
 */
static int madoki_v57_boot_show(struct seq_file *m, void *v)
{
	int i, k;

	seq_printf(m, "mode %s\n", madoki_v54_boot == MADOKI_V54_BOOT_EARLY ?
		   "early" : madoki_v54_boot == MADOKI_V54_BOOT_ON ? "on" : "off");
	seq_printf(m, "migrate_types %d pcptypes %d\n", MIGRATE_TYPES,
		   MIGRATE_PCPTYPES);
	seq_printf(m, "enabled_ns %llu\n", v54.enabled_ns);
	seq_printf(m, "init blocks %lu reserved_pages %lu uncovered_pages %lu clusters %lu headroom_blocks %lu\n",
		   v54.init_blocks, v54.init_reserved_pages,
		   v54.init_uncovered_pages, v54.init_clusters,
		   v54.boot_headroom_blocks);
	mutex_lock(&madoki_v57_snap_mutex);
	for (i = 0; i < madoki_v57_nsnaps; i++) {
		struct madoki_v57_snap *s = &madoki_v57_snaps[i];

		seq_printf(m, "snap %s t_ns %llu window %lu-%lu blocks %lu nr_free %lu nr_ext %lu\n",
			   s->tag, s->ns, s->win_start, s->win_end,
			   s->win_end > s->win_start ?
			   (s->win_end - s->win_start) >> pageblock_order : 0,
			   s->nr_free, s->nr_ext);
		seq_printf(m, "  alloc unmov_in %lu unmov_out %lu unmov_other_zone %lu unmov_fallback_zone %lu mov_in_soft %lu mov_in_loan %lu mov_in_emergency %lu mov_in_other %lu recl_in %lu mov_in_race %lu\n",
			   s->unmov_in, s->unmov_out, s->unmov_other,
			   s->unmov_fallback, s->mov_soft, s->mov_loan,
			   s->mov_emerg, s->mov_other, s->recl_in,
			   s->mov_race);
		seq_puts(m, "  events");
		for (k = 0; k < MADOKI_V57_EV_NR; k++)
			seq_printf(m, " %s=%lu", madoki_v57_ev_name[k],
				   s->ev[k]);
		seq_putc(m, '\n');
		madoki_v57_show_mt(m, "managed", s->alloc_mt[0]);
		madoki_v57_show_mt(m, "other", s->alloc_mt[1]);
		if (s->census)
			seq_printf(m, "  census out free %lu movable %lu unmovable %lu reserved %lu other %lu u_blocks %lu in free %lu movable %lu unmovable %lu reserved %lu other %lu u_blocks %lu u_in_movable_blocks %lu m_in_unmovable_blocks %lu bad_window_blocks %lu\n",
				   s->c_free[0], s->c_mov[0], s->c_unmov[0],
				   s->c_res[0], s->c_other[0], s->c_u_blocks[0],
				   s->c_free[1], s->c_mov[1], s->c_unmov[1],
				   s->c_res[1], s->c_other[1], s->c_u_blocks[1],
				   s->u_in_movable_blocks,
				   s->m_in_unmovable_blocks,
				   s->bad_window_blocks);
		if (s->census)
			seq_printf(m, "  sidetable out unmovable_blocks %lu pages %lu in unmovable_blocks %lu pages %lu\n",
				   s->c_tab_blocks[0], s->c_tab_pages[0],
				   s->c_tab_blocks[1], s->c_tab_pages[1]);
	}
	mutex_unlock(&madoki_v57_snap_mutex);
	return 0;
}

static int madoki_v57_boot_open(struct inode *inode, struct file *file)
{
	return single_open(file, madoki_v57_boot_show, NULL);
}

/* Writing a tag (up to 15 characters) takes a snapshot with a census. */
static ssize_t madoki_v57_boot_write(struct file *file, const char __user *ubuf,
				     size_t len, loff_t *ppos)
{
	char tag[16];
	size_t n = min(len, sizeof(tag) - 1);

	if (copy_from_user(tag, ubuf, n))
		return -EFAULT;
	tag[n] = 0;
	madoki_v57_snapshot(strim(tag), true);
	return len;
}

static const struct file_operations madoki_v57_boot_fops = {
	.owner = THIS_MODULE,
	.open = madoki_v57_boot_open,
	.read = seq_read,
	.write = madoki_v57_boot_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* Resize events, oldest first: t_ns type block side window_blocks. */
static int madoki_v57_rlog_show(struct seq_file *m, void *v)
{
	struct madoki_v57_rev *copy;
	unsigned long n, first, i, flags;
	struct zone *zone = v54.zone;

	copy = kvmalloc_array(MADOKI_V57_RLOG, sizeof(*copy), GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	if (zone)
		spin_lock_irqsave(&zone->lock, flags);
	n = madoki_v57_rlog_n;
	memcpy(copy, madoki_v57_rlog, sizeof(madoki_v57_rlog));
	if (zone)
		spin_unlock_irqrestore(&zone->lock, flags);
	first = n > MADOKI_V57_RLOG ? n - MADOKI_V57_RLOG : 0;
	seq_printf(m, "events %lu dropped %lu blk_base %lu\n", n, first,
		   v54.blk_base);
	for (i = first; i < n; i++) {
		struct madoki_v57_rev *ev = &copy[i % MADOKI_V57_RLOG];

		seq_printf(m, "%llu %s %u %u %u\n", ev->ns,
			   madoki_v57_ev_name[ev->type % MADOKI_V57_EV_NR],
			   ev->blk, ev->side, ev->win_blocks);
	}
	kvfree(copy);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(madoki_v57_rlog);

/* #60: one line per window extension, oldest first. */
static int madoki_v60_xlog_show(struct seq_file *m, void *v)
{
	struct madoki_v60_xrec *copy;
	unsigned long n, first, i, flags;
	struct zone *zone = v54.zone;

	copy = kvmalloc_array(MADOKI_V60_XLOG, sizeof(*copy), GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	if (zone)
		spin_lock_irqsave(&zone->lock, flags);
	n = madoki_v60_xlog_n;
	memcpy(copy, madoki_v60_xlog, sizeof(madoki_v60_xlog));
	if (zone)
		spin_unlock_irqrestore(&zone->lock, flags);
	first = n > MADOKI_V60_XLOG ? n - MADOKI_V60_XLOG : 0;
	seq_printf(m, "records %lu dropped %lu\n", n, first);
	seq_puts(m, "# seq ns us pid kind order side fit blocks passes edge run movable migrated blocked unmov clean mixed uocc\n");
	for (i = first; i < n; i++) {
		struct madoki_v60_xrec *r = &copy[i % MADOKI_V60_XLOG];

		seq_printf(m, "%lu %llu %u %d %s %u %u %u %u %u %lu %lu %u %u %u %u %u %u %u\n",
			   i, r->ns, r->us, r->pid,
			   madoki_v60_kind_name[r->kind % MADOKI_V60_X_NR],
			   r->order, r->side, r->fit, r->blocks, r->passes,
			   r->edge, r->run, r->movable, r->migrated, r->blocked,
			   r->unmov, r->clean, r->mixed, r->uocc);
	}
	kvfree(copy);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(madoki_v60_xlog);

/* Ki operation cost: count, total and log histogram of TSC cycles. */
static int madoki_v57_tstat_show(struct seq_file *m, void *v)
{
	static const char * const name[MADOKI_V57_T_NR] = {
		"free", "take", "free0", "take0"
	};
	struct madoki_v57_tstat *copy;
	struct zone *zone = v54.zone;
	unsigned long flags;
	int i, b;

	copy = kmalloc(sizeof(madoki_v57_tstat), GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	if (zone)
		spin_lock_irqsave(&zone->lock, flags);
	memcpy(copy, madoki_v57_tstat, sizeof(madoki_v57_tstat));
	if (zone)
		spin_unlock_irqrestore(&zone->lock, flags);
#ifdef CONFIG_X86
	seq_printf(m, "tsc_khz %u\n", tsc_khz);
#endif
	seq_printf(m, "timing %d buckets %d\n", READ_ONCE(madoki_v57_timing),
		   MADOKI_V57_T_BUCKETS);
	for (i = 0; i < MADOKI_V57_T_NR; i++) {
		seq_printf(m, "op %s n %lu cycles %lu\n", name[i], copy[i].n,
			   copy[i].sum);
		seq_printf(m, "hist %s", name[i]);
		for (b = 0; b < MADOKI_V57_T_BUCKETS; b++)
			seq_printf(m, " %lu", copy[i].hist[b]);
		seq_putc(m, '\n');
	}
	kfree(copy);
	return 0;
}

static int madoki_v57_tstat_open(struct inode *inode, struct file *file)
{
	return single_open(file, madoki_v57_tstat_show, NULL);
}

/* Any write clears the counters. */
static ssize_t madoki_v57_tstat_write(struct file *file,
				      const char __user *ubuf, size_t len,
				      loff_t *ppos)
{
	struct zone *zone = v54.zone;
	unsigned long flags;

	if (zone)
		spin_lock_irqsave(&zone->lock, flags);
	memset(madoki_v57_tstat, 0, sizeof(madoki_v57_tstat));
	if (zone)
		spin_unlock_irqrestore(&zone->lock, flags);
	return len;
}

static const struct file_operations madoki_v57_tstat_fops = {
	.owner = THIS_MODULE,
	.open = madoki_v57_tstat_open,
	.read = seq_read,
	.write = madoki_v57_tstat_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* ------------------------------------------------------------------ */
/* Ki torture (debugfs ki_torture)                                      */

/*
 * High-pressure exercise of the Ki free list through the real allocator,
 * written to ki_torture (the write returns when the run is over):
 *   rand <threads> <seconds> <live_mib> <max_order>
 *	kthreads allocate (GFP_KERNEL|__GFP_NORETRY, 10% GFP_ATOMIC, some
 *	__GFP_COMP) and free random orders up to max_order, holding up to
 *	live_mib in all; every page carries a tag checked at free, every
 *	block is checked for natural alignment; the full verify runs every
 *	second;
 *   frag <live_mib>
 *	allocates order-0 pages, frees those with an odd pfn (Ki then holds
 *	one-page extents, up to its node bound), verifies, frees the rest
 *	(every extent merges back) and verifies;
 *   contig <attempts>
 *	alloc_contig_range() of free window blocks (one or two), which
 *	isolates them (Ki -> isolate list) and unisolates them (-> Ki);
 *   takeoff <count>
 *	take_page_off_buddy() / put_page_back_buddy() of random Ki pages;
 *   lastres <count>
 *	the __rmqueue() last resort directly: RECLAIMABLE and loan-like
 *	MOVABLE (ALLOC_MADOKI) requests of random small orders served by Ki,
 *	prepared, tagged and freed;
 *   hmap <iterations>
 *	(#57) the head bitmap alone, on a private 4-level instance: random
 *	sets and clears (dense phases, sparse clustered phases) with every
 *	predecessor and successor query checked against find_last_bit() /
 *	find_next_bit() on a flat bitmap;
 *   reset
 *	clears the counters.
 * Reading ki_torture prints the counters and "result: PASS" when no tag,
 * alignment or verify failure was seen.
 */
static DEFINE_MUTEX(madoki_v54_tt_mutex);

static struct {
	atomic_long_t allocs, alloc_fail, frees, pages;
	atomic_long_t in_window, outside_window, other_zone;
	atomic_long_t align_err, tag_err, verify_runs, verify_fail;
	unsigned long frag_kept, frag_freed, frag_outside;
	unsigned long frag_ext_peak, frag_ext_after;
	unsigned long contig_try, contig_ok, contig_busy;
	unsigned long takeoff_try, takeoff_ok;
	unsigned long lastres_try, lastres_ok;
	unsigned long hmap_checks, hmap_err;
	unsigned long runs, max_nr_ext;
	char last[64];
	int last_rc;
} ki_tt;

struct madoki_v54_tt_ent {
	struct page *page;
	u32 seq;
	u8 order;
};

struct madoki_v54_tt_arg {
	struct task_struct *task;
	unsigned long cap;		/* live pages of this thread */
	unsigned int id, max_order;
};

static u64 madoki_v54_tt_tag(unsigned int id, u32 seq, unsigned long i)
{
	return 0x4b69546f72747572ULL ^ ((u64)id << 56) ^ ((u64)seq << 16) ^ i;
}

static unsigned int madoki_v54_tt_order(u32 r, unsigned int max_order)
{
	unsigned int p = r % 100, o;

	if (p < 55)
		o = 0;
	else if (p < 70)
		o = 1;
	else if (p < 82)
		o = 2 + (r >> 8) % 2;
	else if (p < 95)
		o = 4 + (r >> 8) % 5;
	else
		o = 9 + (r >> 8) % 2;
	return min(o, max_order);
}

/* Full verify, counted; the first failure is printed. */
static void madoki_v54_tt_verify(void)
{
	struct zone *zone = madoki_v54_managed_zone();
	struct madoki_v54_vres *r;
	unsigned long flags;

	if (!zone)
		return;
	r = kmalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return;
	spin_lock_irqsave(&zone->lock, flags);
	madoki_v54_verify_locked(zone, r);
	spin_unlock_irqrestore(&zone->lock, flags);
	atomic_long_inc(&ki_tt.verify_runs);
	ki_tt.max_nr_ext = max(ki_tt.max_nr_ext, r->nr_ext);
	if (!r->pass && atomic_long_inc_return(&ki_tt.verify_fail) == 1)
		pr_err("madoki_v54: ki_torture verify FAIL active=%d sum=%lu ki_pages=%lu nr_free=%lu order=%lu aug=%lu cover=%lu page=%lu type=%lu buddy=%lu iso=%lu stray=%lu straddle=%lu blk=%lu pool=%lu root=%lu tag=%lu hmap=%lu errors=%lu acct=%ld\n",
		       r->active, r->sum, r->ki_pages, r->nr_free, r->bad_order,
		       r->bad_aug, r->bad_cover, r->bad_page, r->bad_type,
		       r->bad_buddy, r->isolate_ki, r->stray_ki, r->straddle,
		       r->bad_blk, r->bad_pool, r->bad_root, r->bad_tag,
		       r->bad_hmap, r->errors, r->acct_diff);
	kfree(r);
}

static void madoki_v54_tt_note_new(struct page *page, unsigned int order)
{
	unsigned long pfn = page_to_pfn(page);

	if (!IS_ALIGNED(pfn, 1UL << order))
		atomic_long_inc(&ki_tt.align_err);
	if (page_zone(page) != v54.zone)
		atomic_long_inc(&ki_tt.other_zone);
	else if (madoki_v54_in_window(pfn))
		atomic_long_inc(&ki_tt.in_window);
	else
		atomic_long_inc(&ki_tt.outside_window);
	atomic_long_inc(&ki_tt.allocs);
	atomic_long_add(1UL << order, &ki_tt.pages);
}

static void madoki_v54_tt_release(struct madoki_v54_tt_arg *a,
				  struct madoki_v54_tt_ent *x)
{
	unsigned long i;

	for (i = 0; i < (1UL << x->order); i++) {
		u64 *p = page_address(x->page + i);

		if (*p != madoki_v54_tt_tag(a->id, x->seq, i)) {
			if (atomic_long_inc_return(&ki_tt.tag_err) <= 4)
				pr_err("madoki_v54: ki_torture tag mismatch pfn %lu order %u page %lu\n",
				       page_to_pfn(x->page), x->order, i);
			break;
		}
	}
	__free_pages(x->page, x->order);
	atomic_long_inc(&ki_tt.frees);
}

static int madoki_v54_tt_thread(void *data)
{
	struct madoki_v54_tt_arg *a = data;
	struct madoki_v54_tt_ent *ent;
	unsigned long n = 0, live = 0, i;
	u32 seq = 0;

	ent = kvcalloc(a->cap, sizeof(*ent), GFP_KERNEL);
	while (!kthread_should_stop()) {
		u32 r = get_random_u32();

		if (!ent) {
			msleep(10);
			continue;
		}
		if (!n || (live < a->cap && n < a->cap && (r & 1))) {
			unsigned int order = madoki_v54_tt_order(r >> 1,
								 a->max_order);
			gfp_t gfp = (r >> 24) % 10 ? GFP_KERNEL | __GFP_NORETRY :
						      GFP_ATOMIC;
			struct page *page;

			if (live + (1UL << order) > a->cap)
				order = 0;
			gfp |= __GFP_NOWARN;
			if (order && ((r >> 28) & 1))
				gfp |= __GFP_COMP;
			page = alloc_pages(gfp, order);
			if (!page) {
				atomic_long_inc(&ki_tt.alloc_fail);
				cond_resched();
				continue;
			}
			madoki_v54_tt_note_new(page, order);
			for (i = 0; i < (1UL << order); i++)
				*(u64 *)page_address(page + i) =
					madoki_v54_tt_tag(a->id, seq, i);
			ent[n].page = page;
			ent[n].order = order;
			ent[n].seq = seq++;
			n++;
			live += 1UL << order;
		} else {
			i = (r >> 1) % n;
			live -= 1UL << ent[i].order;
			madoki_v54_tt_release(a, &ent[i]);
			ent[i] = ent[--n];
		}
		cond_resched();
	}
	while (n) {
		n--;
		madoki_v54_tt_release(a, &ent[n]);
	}
	kvfree(ent);
	return 0;
}

static int madoki_v54_tt_rand(unsigned int threads, unsigned int secs,
			      unsigned long live_mib, unsigned int max_order)
{
	struct madoki_v54_tt_arg *args;
	struct zone *zone = madoki_v54_managed_zone();
	unsigned int i, t;

	threads = clamp(threads, 1U, 64U);
	secs = min(secs, 86400U);
	max_order = min_t(unsigned int, max_order, MAX_PAGE_ORDER);
	args = kcalloc(threads, sizeof(*args), GFP_KERNEL);
	if (!args)
		return -ENOMEM;
	for (i = 0; i < threads; i++) {
		args[i].id = i;
		args[i].max_order = max_order;
		args[i].cap = max_t(unsigned long, 1UL << max_order,
				    (live_mib << (20 - PAGE_SHIFT)) / threads);
		args[i].task = kthread_run(madoki_v54_tt_thread, &args[i],
					   "ki_torture/%u", i);
		if (IS_ERR(args[i].task))
			args[i].task = NULL;
	}
	for (t = 0; t < secs; t++) {
		if (msleep_interruptible(1000))
			break;
		madoki_v54_tt_verify();
	}
	for (i = 0; i < threads; i++)
		if (args[i].task)
			kthread_stop(args[i].task);
	kfree(args);
	if (zone)
		drain_all_pages(zone);
	madoki_v54_tt_verify();
	return 0;
}

static int madoki_v54_tt_frag(unsigned long live_mib)
{
	unsigned long cap = live_mib << (20 - PAGE_SHIFT), nwin = 0, nout = 0, i;
	struct zone *zone = madoki_v54_managed_zone();
	struct page **win, **out;

	if (!zone || !cap)
		return -EINVAL;
	win = kvmalloc_array(cap, sizeof(*win), GFP_KERNEL);
	out = kvmalloc_array(cap, sizeof(*out), GFP_KERNEL);
	if (!win || !out) {
		kvfree(win);
		kvfree(out);
		return -ENOMEM;
	}
	while (nwin < cap && nout < cap) {
		struct page *page = alloc_page(GFP_KERNEL | __GFP_NORETRY |
					       __GFP_NOWARN);

		if (!page)
			break;
		if (page_zone(page) == zone &&
		    madoki_v54_in_window(page_to_pfn(page)))
			win[nwin++] = page;
		else
			out[nout++] = page;
		if (!((nwin + nout) & 1023))
			cond_resched();
	}
	ki_tt.frag_kept = nwin;
	ki_tt.frag_outside = nout;
	ki_tt.frag_freed = 0;
	for (i = 0; i < nwin; i++) {
		if (page_to_pfn(win[i]) & 1) {
			__free_page(win[i]);
			win[i] = NULL;
			ki_tt.frag_freed++;
		}
		if (!(i & 1023))
			cond_resched();
	}
	drain_all_pages(zone);
	madoki_v54_tt_verify();
	ki_tt.frag_ext_peak = READ_ONCE(v54.nr_ext);
	for (i = 0; i < nwin; i++) {
		if (win[i])
			__free_page(win[i]);
		if (!(i & 1023))
			cond_resched();
	}
	drain_all_pages(zone);
	madoki_v54_tt_verify();
	ki_tt.frag_ext_after = READ_ONCE(v54.nr_ext);
	for (i = 0; i < nout; i++)
		__free_page(out[i]);
	kvfree(win);
	kvfree(out);
	drain_all_pages(zone);
	madoki_v54_tt_verify();
	return 0;
}

#ifdef CONFIG_CONTIG_ALLOC
/* A random window block with the most free pages (ties: first seen). */
static unsigned long madoki_v54_tt_pick_block(struct zone *zone,
					      unsigned long nr)
{
	unsigned long flags, start, best = ULONG_MAX, best_free = 0, off;
	unsigned long blocks;

	spin_lock_irqsave(&zone->lock, flags);
	blocks = madoki_v54_window_blocks();
	if (v54.active && blocks && v54.blk_free) {
		off = get_random_u32() % blocks;
		for (start = 0; start < blocks; start++) {
			unsigned long pfn = v54.win_start +
				(((start + off) % blocks) << pageblock_order);
			unsigned long f = 0, k;

			if (!IS_ALIGNED(pfn, nr) || pfn + nr > v54.win_end)
				continue;
			for (k = 0; k < nr; k += pageblock_nr_pages)
				f += v54.blk_free[(pfn + k - v54.blk_base) >>
						  pageblock_order];
			if (f > best_free) {
				best = pfn;
				best_free = f;
			}
		}
	}
	spin_unlock_irqrestore(&zone->lock, flags);
	return best;
}

static int madoki_v54_tt_contig(unsigned int attempts)
{
	struct zone *zone = madoki_v54_managed_zone();
	unsigned int i;

	if (!zone)
		return -EINVAL;
	for (i = 0; i < attempts; i++) {
		unsigned long nr = (i & 3) == 3 ? 2 * pageblock_nr_pages :
				   pageblock_nr_pages, start;
		int ret;

		start = madoki_v54_tt_pick_block(zone, nr);
		if (start == ULONG_MAX)
			break;
		ki_tt.contig_try++;
		ret = alloc_contig_range(start, start + nr, MIGRATE_MOVABLE,
					 GFP_KERNEL | __GFP_NOWARN);
		if (!ret) {
			ki_tt.contig_ok++;
			madoki_v54_tt_verify();
			free_contig_range(start, nr);
		} else {
			ki_tt.contig_busy++;
		}
		madoki_v54_tt_verify();
		cond_resched();
	}
	return 0;
}
#else
static int madoki_v54_tt_contig(unsigned int attempts)
{
	return -EOPNOTSUPP;
}
#endif

#ifdef CONFIG_MEMORY_FAILURE
static int madoki_v54_tt_takeoff(unsigned int count)
{
	struct zone *zone = madoki_v54_managed_zone();
	unsigned int i;

	if (!zone)
		return -EINVAL;
	for (i = 0; i < count; i++) {
		struct madoki_v54_ext *e;
		unsigned long flags, pfn = 0;
		struct page *page;

		spin_lock_irqsave(&zone->lock, flags);
		if (v54.active && v54.win_end > v54.win_start) {
			pfn = v54.win_start + get_random_u32() %
				(v54.win_end - v54.win_start);
			e = madoki_v57_ext_floor(pfn);
			if (!e)
				e = madoki_v57_ext_ceil(v54.win_start);
			if (e && pfn >= e->start + e->len)
				pfn = e->start + e->len - 1;
			if (!e)
				pfn = 0;
		}
		spin_unlock_irqrestore(&zone->lock, flags);
		if (!pfn)
			break;
		page = pfn_to_page(pfn);
		ki_tt.takeoff_try++;
		if (!take_page_off_buddy(page))
			continue;
		ki_tt.takeoff_ok++;
		set_page_refcounted(page);	/* as memory_failure() keeps it */
		madoki_v54_tt_verify();
		put_page_back_buddy(page);
		cond_resched();
	}
	madoki_v54_tt_verify();
	return 0;
}
#else
static int madoki_v54_tt_takeoff(unsigned int count)
{
	return -EOPNOTSUPP;
}
#endif

static int madoki_v54_tt_lastres(unsigned int count)
{
	struct zone *zone = madoki_v54_managed_zone();
	struct madoki_v54_tt_arg a = { .id = 63 };
	unsigned int i;

	if (!zone)
		return -EINVAL;
	for (i = 0; i < count; i++) {
		int mt = (i & 1) ? MIGRATE_MOVABLE : MIGRATE_RECLAIMABLE;
		struct madoki_v54_tt_ent x = { .order = i % 4, .seq = i };
		unsigned long flags, k;
		struct page *page;

		spin_lock_irqsave(&zone->lock, flags);
		page = madoki_v54_rmqueue_last(zone, x.order, mt, ALLOC_MADOKI,
					       NULL);
		spin_unlock_irqrestore(&zone->lock, flags);
		ki_tt.lastres_try++;
		if (!page)
			continue;
		ki_tt.lastres_ok++;
		if (check_new_pages(page, x.order))
			continue;	/* a bad page is reported and leaked */
		prep_new_page(page, x.order, GFP_KERNEL, ALLOC_MADOKI);
		madoki_v54_tt_note_new(page, x.order);
		x.page = page;
		for (k = 0; k < (1UL << x.order); k++)
			*(u64 *)page_address(page + k) =
				madoki_v54_tt_tag(a.id, x.seq, k);
		madoki_v54_tt_release(&a, &x);
		if (!(i & 63))
			madoki_v54_tt_verify();
		cond_resched();
	}
	madoki_v54_tt_verify();
	return 0;
}

static int madoki_v57_tt_hmap(unsigned int iters)
{
	unsigned long nbits = 3 * 64 * 64 * 64 + 1234, words, *mem, *flat;
	unsigned long cluster = 0, i;
	struct madoki_v57_hmap h;

	words = madoki_v57_hmap_size(&h, 0, nbits);
	mem = kvcalloc(words, sizeof(*mem), GFP_KERNEL);
	flat = bitmap_zalloc(nbits, GFP_KERNEL);
	if (!mem || !flat) {
		kvfree(mem);
		bitmap_free(flat);
		return -ENOMEM;
	}
	madoki_v57_hmap_setup(&h, mem);
	for (i = 0; i < iters; i++) {
		u32 r = get_random_u32();
		/* phases of 32768 steps: filling (70 % sets) and emptying */
		bool fill = !((i >> 15) & 1);
		unsigned long x, to, a, b;

		if (!(i & 8191))
			cluster = get_random_u32() % nbits;
		x = (r & 1) ? get_random_u32() % nbits :
		    min(cluster + get_random_u32() % 4096, nbits - 1);
		to = x + 1 + (r >> 8) % 8;
		if ((r >> 1) % 10 == 9 && to < nbits && test_bit(x, flat) &&
		    !test_bit(to, flat)) {
			/* a head moving right by a few pages (merge, take) */
			madoki_v57_hmap_move(&h, x, to);
			__clear_bit(x, flat);
			__set_bit(to, flat);
		} else if ((r >> 1) % 10 < (fill ? 7 : 3)) {
			madoki_v57_hmap_set(&h, x);
			__set_bit(x, flat);
		} else {
			madoki_v57_hmap_clear(&h, x);
			__clear_bit(x, flat);
		}
		x = get_random_u32() % nbits;
		a = madoki_v57_hmap_pred(&h, x);
		b = find_last_bit(flat, x + 1);
		if (b == x + 1)
			b = ULONG_MAX;
		ki_tt.hmap_checks++;
		if (a != b && ki_tt.hmap_err++ < 4)
			pr_err("madoki_v54: hmap pred(%lu) %lu != %lu\n", x, a, b);
		a = madoki_v57_hmap_succ(&h, x);
		b = find_next_bit(flat, nbits, x);
		if (b >= nbits)
			b = ULONG_MAX;
		ki_tt.hmap_checks++;
		if (a != b && ki_tt.hmap_err++ < 4)
			pr_err("madoki_v54: hmap succ(%lu) %lu != %lu\n", x, a, b);
		if (!(i & 1023))
			cond_resched();
	}
	kvfree(mem);
	bitmap_free(flat);
	return 0;
}

static ssize_t madoki_v54_tt_write(struct file *file, const char __user *ubuf,
				   size_t len, loff_t *ppos)
{
	char buf[64], cmd[16];
	unsigned long c = 0;
	unsigned int a = 0, b = 0, d = 0;
	int n, ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	n = sscanf(buf, "%15s %u %u %lu %u", cmd, &a, &b, &c, &d);
	if (n < 1)
		return -EINVAL;
	if (!mutex_trylock(&madoki_v54_tt_mutex))
		return -EBUSY;
	if (!strcmp(cmd, "rand") && n == 5)
		ret = madoki_v54_tt_rand(a, b, c, d);
	else if (!strcmp(cmd, "frag") && n >= 2)
		ret = madoki_v54_tt_frag(a);
	else if (!strcmp(cmd, "contig") && n >= 2)
		ret = madoki_v54_tt_contig(a);
	else if (!strcmp(cmd, "takeoff") && n >= 2)
		ret = madoki_v54_tt_takeoff(a);
	else if (!strcmp(cmd, "lastres") && n >= 2)
		ret = madoki_v54_tt_lastres(a);
	else if (!strcmp(cmd, "hmap") && n >= 2)
		ret = madoki_v57_tt_hmap(a);
	else if (!strcmp(cmd, "reset")) {
		memset(&ki_tt, 0, sizeof(ki_tt));
		ret = 0;
	} else
		ret = -EINVAL;
	ki_tt.runs++;
	strscpy(ki_tt.last, strim(buf), sizeof(ki_tt.last));
	ki_tt.last_rc = ret;
	mutex_unlock(&madoki_v54_tt_mutex);
	return ret ? ret : len;
}

static int madoki_v54_tt_show(struct seq_file *m, void *v)
{
#define T(x) seq_printf(m, "%s %ld\n", #x, atomic_long_read(&ki_tt.x))
#define U(x) seq_printf(m, "%s %lu\n", #x, ki_tt.x)
	seq_printf(m, "last %s rc %d\n", ki_tt.last, ki_tt.last_rc);
	U(runs);
	T(allocs);
	T(alloc_fail);
	T(frees);
	T(pages);
	T(in_window);
	T(outside_window);
	T(other_zone);
	T(align_err);
	T(tag_err);
	T(verify_runs);
	T(verify_fail);
	U(max_nr_ext);
	U(frag_kept);
	U(frag_freed);
	U(frag_outside);
	U(frag_ext_peak);
	U(frag_ext_after);
	U(contig_try);
	U(contig_ok);
	U(contig_busy);
	U(takeoff_try);
	U(takeoff_ok);
	U(lastres_try);
	U(lastres_ok);
	U(hmap_checks);
	U(hmap_err);
	seq_printf(m, "result: %s\n",
		   atomic_long_read(&ki_tt.align_err) ||
		   atomic_long_read(&ki_tt.tag_err) ||
		   atomic_long_read(&ki_tt.verify_fail) || ki_tt.hmap_err ?
		   "FAIL" : "PASS");
#undef T
#undef U
	return 0;
}

static int madoki_v54_tt_open(struct inode *inode, struct file *file)
{
	return single_open(file, madoki_v54_tt_show, NULL);
}

static const struct file_operations madoki_v54_tt_fops = {
	.owner = THIS_MODULE,
	.open = madoki_v54_tt_open,
	.read = seq_read,
	.write = madoki_v54_tt_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* ------------------------------------------------------------------ */
/* #60: acceptance test of per-request extension (debugfs ext_test)     */

/*
 * Writing "run" runs the scenarios below in the writing task (it may
 * sleep, so its GFP_KERNEL requests extend in their own context); reading
 * shows the last report.  Every extension is checked against
 * madoki_v60_xt_oracle(), a brute-force count of the fewest blocks taken
 * straight from the rule, with the real order and pfn alignment.  The
 * worker stays frozen while requests run (no shrink, purify or retry in
 * between) and is thawed where a scenario needs it.  Pages the test holds
 * are freed at the end.  Meant for an otherwise idle guest whose movable
 * memory is filled (tmpfs): a concurrent unmovable request can move the
 * edge between the oracle and the request, and the report shows both.
 */

#define MADOKI_V60_XT_BUF	(16 * PAGE_SIZE)

static DEFINE_MUTEX(madoki_v60_xt_mutex);
static char *madoki_v60_xt_out;
static size_t madoki_v60_xt_len;

static struct {
	struct list_head held;		/* pages held; order in page->private */
	unsigned long nr_held;
	int pass, fail, skip;
} xt = { .held = LIST_HEAD_INIT(xt.held) };

static __printf(1, 2) void madoki_v60_xt_say(const char *fmt, ...)
{
	char line[384];
	va_list ap;

	va_start(ap, fmt);
	vscnprintf(line, sizeof(line), fmt, ap);
	va_end(ap);
	pr_info("madoki_v60 ext_test: %s\n", line);
	if (madoki_v60_xt_out && madoki_v60_xt_len < MADOKI_V60_XT_BUF)
		madoki_v60_xt_len += scnprintf(madoki_v60_xt_out +
					       madoki_v60_xt_len,
					       MADOKI_V60_XT_BUF -
					       madoki_v60_xt_len, "%s\n", line);
}

static void madoki_v60_xt_hold(struct page *page, unsigned int order)
{
	set_page_private(page, order);
	list_add(&page->lru, &xt.held);
	xt.nr_held++;
}

static void madoki_v60_xt_put(struct page *page)
{
	unsigned int order = page_private(page);

	list_del(&page->lru);
	set_page_private(page, 0);
	xt.nr_held--;
	__free_pages(page, order);
}

static void madoki_v60_xt_put_all(void)
{
	struct page *page, *next;
	unsigned long n = 0;

	list_for_each_entry_safe(page, next, &xt.held, lru) {
		madoki_v60_xt_put(page);
		if (!(++n & 1023))
			cond_resched();
	}
}

/* The window and its free edge (@side -1: neither edge is anchored). */
struct madoki_v60_xt_win {
	unsigned long ws, we, edge, xn;
	unsigned int nr_pend;
	int side, max_fit;
};

static void madoki_v60_xt_win(struct zone *zone, struct madoki_v60_xt_win *w)
{
	unsigned long flags;

	spin_lock_irqsave(&zone->lock, flags);
	w->ws = v54.win_start;
	w->we = v54.win_end;
	w->xn = madoki_v60_xlog_n;
	w->nr_pend = v54.nr_pend;
	w->max_fit = v54.max_fit;
	spin_unlock_irqrestore(&zone->lock, flags);
	w->side = madoki_v59_anchored(0) ? 1 : madoki_v59_anchored(1) ? 0 : -1;
	w->edge = w->side == 1 ? w->ws : w->we;
}

/* Block parity of an edge: an order-10 run crosses it only when odd. */
static inline unsigned long madoki_v60_xt_par(unsigned long edge)
{
	return (edge >> pageblock_order) & 1;
}

/*
 * Whether [pos, pos + sz) could serve the request, page by page: a page in
 * the window must be in Ki; a page beyond it must be free (buddy), or --
 * unless @claim -- movable, and not in [@xlo, @xhi).
 */
static bool madoki_v60_xt_run_ok(unsigned long pos, unsigned long sz,
				 unsigned long ws, unsigned long we,
				 bool claim, unsigned long xlo, unsigned long xhi)
{
	unsigned long pfn;

	for (pfn = pos; pfn < pos + sz; pfn++) {
		struct page *page = pfn_to_page(pfn), *head;

		if (pfn >= ws && pfn < we) {
			if (!PageKi(page))
				return false;
			continue;
		}
		if (pfn >= xlo && pfn < xhi)
			return false;
		if (is_free_buddy_page(page))
			continue;
		if (claim)
			return false;
		head = compound_head(page);
		if (PageReserved(page) || PageOffline(page) || PageSlab(head) ||
		    PageTable(page) || !page_ref_count(head))
			return false;
		if (!PageLRU(head) && !PageHuge(head) && !__PageMovable(head))
			return false;
	}
	return true;
}

/*
 * The oracle: the fewest blocks beyond a free edge that hold an aligned
 * 2^order run, by brute force -- for k = 0, 1, ... every aligned position
 * that needs exactly k blocks, each block one the window may take.
 * Returns k (0: Ki fits), or -1 if none within the bounds of a request
 * (the window's room, MADOKI_V60_MAX_BLOCKS blocks holding movable pages)
 * or, with @claim, of a claim (MADOKI_V60_CLAIM_BLOCKS).  *@sidep: the
 * edge.
 */
static long madoki_v60_xt_oracle(struct zone *zone, unsigned int order,
				 bool claim, unsigned long xlo,
				 unsigned long xhi, int *sidep)
{
	unsigned long sz = 1UL << order, ws, we, flags, k, kmax, wb, edge;
	unsigned long pos, end, lo, nmov;
	long best = -1;
	int side, mt;

	/*
	 * As the extension before it plans: a per-cpu free page has no
	 * reference and is on no buddy list, and would count as occupied
	 * here while the plan, after its own drain, uses it (a whole edge
	 * block sat on the per-cpu lists after the tmpfs fill: the oracle
	 * said 2 blocks, the extension took 1).
	 */
	drain_all_pages(zone);
	spin_lock_irqsave(&zone->lock, flags);
	ws = v54.win_start;
	we = v54.win_end;
	spin_unlock_irqrestore(&zone->lock, flags);
	wb = (we - ws) >> pageblock_order;
	kmax = claim ? MADOKI_V60_CLAIM_BLOCKS : ULONG_MAX;
	kmax = min_t(unsigned long, kmax, madoki_v54_max_pageblocks > wb ?
		     madoki_v54_max_pageblocks - wb : 0);
	if (sidep)
		*sidep = -1;
	for (side = 0; side < 2; side++) {
		if (madoki_v59_anchored(side))
			continue;
		edge = side ? ws : we;
		nmov = 0;
		for (k = 0; k <= kmax && (best < 0 || (long)k < best); k++) {
			bool found = false;

			if (k) {
				struct madoki_v54_blkscan b;
				unsigned long blk;

				if (side && edge < (k << pageblock_order))
					break;
				blk = madoki_v60_block(side, edge, k - 1);
				if (!madoki_v54_block_ok(zone, blk))
					break;
				mt = get_pfnblock_migratetype(pfn_to_page(blk), blk);
				if (!madoki_v54_grow_type_ok(mt))
					break;
				madoki_v54_scan_block(blk, &b);
				if (!claim && b.movable &&
				    ++nmov > MADOKI_V60_MAX_BLOCKS)
					break;
			}
			if (!k) {
				pos = ALIGN(ws, sz);
				end = we;
			} else if (side == 0) {
				/* runs ending in the k-th block */
				end = edge + (k << pageblock_order);
				lo = end - pageblock_nr_pages + 1;
				pos = ALIGN(max(ws, lo > sz ? lo - sz : 0UL), sz);
			} else {
				/* runs starting in the k-th block */
				lo = edge - (k << pageblock_order);
				pos = ALIGN(lo, sz);
				end = we;
			}
			for (; pos + sz <= end; pos += sz) {
				if (k && side && pos >= lo + pageblock_nr_pages)
					break;
				if (madoki_v60_xt_run_ok(pos, sz, ws, we, claim,
							 xlo, xhi)) {
					found = true;
					break;
				}
				cond_resched();
			}
			if (found) {
				best = k;
				if (sidep)
					*sidep = side;
				break;
			}
		}
	}
	return best;
}

/* Hold Ki's pages until it cannot fit @order (GFP_NOWAIT: no extension). */
static unsigned long madoki_v60_xt_drain(unsigned int order)
{
	unsigned long n = 0;

	while (READ_ONCE(v54.max_fit) >= (int)order && n < (1UL << 22)) {
		struct page *page = alloc_pages(GFP_NOWAIT | __GFP_NOWARN,
						order);

		if (!page)
			break;
		if (!madoki_v54_pfn_in_window(page_zone(page),
					      page_to_pfn(page))) {
			__free_pages(page, order);	/* not from Ki: stop */
			break;
		}
		madoki_v60_xt_hold(page, order);
		if (!(++n & 1023))
			cond_resched();
	}
	return n;
}

/*
 * Drain Ki for @order and take the oracle (pages in [@xlo, @xhi)
 * occupied); again if a free meanwhile let Ki fit the order (a busy
 * guest, the debug kernel's page_owner and KASAN).
 */
static long madoki_v60_xt_ready(struct zone *zone, unsigned int order,
				unsigned long xlo, unsigned long xhi)
{
	long want = 0;
	int i;

	for (i = 0; i < 3 && !want; i++) {
		madoki_v60_xt_drain(order);
		want = madoki_v60_xt_oracle(zone, order, false, xlo, xhi, NULL);
	}
	return want;
}

/* One request and the extension this task logged for it. */
struct madoki_v60_xt_req {
	struct page *page;
	unsigned long pfn;
	bool rec_ok;
	struct madoki_v60_xrec rec;
	struct madoki_v60_xt_win w0, w1;
};

static void madoki_v60_xt_request(struct zone *zone, gfp_t gfp,
				  unsigned int order, struct madoki_v60_xt_req *q)
{
	unsigned long i, flags;

	memset(q, 0, sizeof(*q));
	madoki_v60_xt_win(zone, &q->w0);
	q->page = alloc_pages(gfp | __GFP_NOWARN, order);
	if (q->page) {
		q->pfn = page_to_pfn(q->page);
		madoki_v60_xt_hold(q->page, order);
	}
	madoki_v60_xt_win(zone, &q->w1);
	spin_lock_irqsave(&zone->lock, flags);
	for (i = q->w0.xn; i < madoki_v60_xlog_n; i++) {
		struct madoki_v60_xrec *r = &madoki_v60_xlog[i % MADOKI_V60_XLOG];

		if (r->pid == current->pid && r->order == order) {
			q->rec = *r;
			q->rec_ok = true;
			break;
		}
	}
	spin_unlock_irqrestore(&zone->lock, flags);
}

/*
 * A request the scenario expects to extend the window: drain Ki and take
 * the oracle (and, with @claimp, the claim oracle), then request.  A free
 * that lets Ki fit the order in between serves the request from Ki with
 * no extension (rule 1); the scenario is then set up again, at most
 * MADOKI_V60_XT_TRIES times.  (Three were too few for an order-0 request
 * on a debug kernel, where KASAN and page_owner keep freeing pages: four
 * of five runs repeated the set-up, one of them three times in a row.)
 * Returns the oracle.
 */
#define MADOKI_V60_XT_TRIES	8

static long madoki_v60_xt_try(struct zone *zone, gfp_t gfp, unsigned int order,
			      unsigned long xlo, unsigned long xhi,
			      long *claimp, struct madoki_v60_xt_req *q)
{
	long want = 0;
	int i;

	for (i = 0; i < MADOKI_V60_XT_TRIES; i++) {
		want = madoki_v60_xt_ready(zone, order, xlo, xhi);
		if (claimp)
			*claimp = madoki_v60_xt_oracle(zone, order, true, xlo, xhi,
						       NULL);
		/* a page freed into the window while the oracle ran: held too */
		if (want)
			madoki_v60_xt_drain(order);
		madoki_v60_xt_request(zone, gfp, order, q);
		if (q->rec_ok || !q->page || !madoki_v54_in_window(q->pfn))
			break;
		madoki_v60_xt_say("   (a free let Ki fit order %u meanwhile; it served the request, rule 1: again)",
				  order);
	}
	return want;
}

/*
 * T3, T6 and T7 build their case in the block next to the edge.  Whatever
 * extends the window between that set-up and the scenario's request takes
 * the block, and the request then meets the block after it.  With Ki
 * drained, one request that cannot sleep does it by a claim; on a debug
 * kernel the test's own allocations cause such requests (page_owner and the
 * slab debug code allocate for them).  The scenario is then set up again at
 * the new edge, at most MADOKI_V60_XT_SETUPS times.  True when the loop is
 * over; *@built: the edge was where the set-up left it.
 */
#define MADOKI_V60_XT_SETUPS	4

static bool madoki_v60_xt_setup_done(const char *name,
				     const struct madoki_v60_xt_win *w,
				     const struct madoki_v60_xt_req *q, int i,
				     bool *built)
{
	*built = q->w0.edge == w->edge;
	if (*built)
		return true;
	madoki_v60_xt_say("   (%s: the window took the prepared block before the request, edge %lu -> %lu: %s)",
			  name, w->edge, q->w0.edge,
			  i + 1 < MADOKI_V60_XT_SETUPS ? "set up again" : "skipped");
	return i + 1 >= MADOKI_V60_XT_SETUPS;
}

/* The blocks an extension added. */
static void madoki_v60_xt_range(const struct madoki_v60_xrec *r,
				unsigned long *lo, unsigned long *hi)
{
	unsigned long n = (unsigned long)r->blocks << pageblock_order;

	*lo = r->side ? r->edge - n : r->edge;
	*hi = *lo + n;
}

static unsigned long madoki_v60_xt_movable(unsigned long lo, unsigned long hi)
{
	unsigned long blk, n = 0;

	for (blk = lo; blk < hi; blk += pageblock_nr_pages)
		n += madoki_v60_movable(blk, NULL);
	return n;
}

static void madoki_v60_xt_verdict(bool ok)
{
	if (ok)
		xt.pass++;
	else
		xt.fail++;
}

/*
 * A request Ki could not fit: it must have extended at the free edge by
 * exactly @want blocks (the oracle) and got an aligned page of the window.
 * Rule 4 allows more only after a re-plan, when an occupant the oracle
 * could not see (a page that would not migrate, or an allocation landing
 * in a new block meanwhile) blocked the run.  Every movable page left in
 * the added blocks must be recorded as blocked (the block then counts as
 * mixed); @blocked: some must be (a deliberate pin).
 */
static bool madoki_v60_xt_check(const char *name, const char *ecase,
				unsigned int order, long want,
				struct madoki_v60_xt_req *q, int kind,
				bool blocked)
{
	struct madoki_v60_xrec *r = &q->rec;
	unsigned long lo = 0, hi = 0, left = 0;
	bool ok, rule4 = false;

	if (q->rec_ok) {
		madoki_v60_xt_range(r, &lo, &hi);
		left = madoki_v60_xt_movable(lo, hi);
		rule4 = want > 0 && r->blocks > want && r->passes > 1 &&
			(r->blocked || r->unmov);
	}
	ok = q->rec_ok && r->kind == kind && r->fit && want > 0 &&
	     (r->blocks == want || rule4) && q->page &&
	     madoki_v54_in_window(q->pfn) && IS_ALIGNED(q->pfn, 1UL << order) &&
	     (q->w0.side < 0 || r->side == q->w0.side) &&
	     (q->w0.side < 0 || r->edge == q->w0.edge) &&
	     left <= r->blocked && (!r->blocked || r->mixed) &&
	     (!blocked || r->blocked);
	madoki_v60_xt_say("%s [%s] order=%u side=%d edge=%lu par=%lu oracle=%ld kind=%s blocks=%u passes=%u run=%lu page=%lu movable=%u migrated=%u blocked=%u left=%lu unmov=%u clean=%u mixed=%u uocc=%u us=%u => %s",
			  name, ecase, order, q->rec_ok ? r->side : -1,
			  q->w0.edge, madoki_v60_xt_par(q->w0.edge), want,
			  q->rec_ok ? madoki_v60_kind_name[r->kind % MADOKI_V60_X_NR] : "none",
			  r->blocks, r->passes, r->run, q->page ? q->pfn : 0,
			  r->movable, r->migrated, r->blocked, left, r->unmov,
			  r->clean, r->mixed, r->uocc, r->us,
			  !ok ? "FAIL" : rule4 && r->blocks != want ?
			  "PASS (rule 4: next block)" : "PASS");
	madoki_v60_xt_verdict(ok);
	return ok;
}

/*
 * One block more by an order-9 request (the oracle says one), checked;
 * the page is the whole new block.  Ki must not fit order 9 before.
 */
static struct page *madoki_v60_xt_ord9(struct zone *zone, const char *name)
{
	struct madoki_v60_xt_req q;
	unsigned long lo, hi;
	long want;

	want = madoki_v60_xt_try(zone, GFP_KERNEL, pageblock_order, 0, 0, NULL,
				 &q);
	if (!madoki_v60_xt_check(name, "whole block", pageblock_order, want, &q,
				 MADOKI_V60_X_SYNC, false))
		return NULL;
	madoki_v60_xt_range(&q.rec, &lo, &hi);
	/* the outermost new block (rule 4 may have added one before it) */
	return q.pfn == madoki_v60_block(q.rec.side, q.rec.edge,
					 q.rec.blocks - 1) ? q.page : NULL;
}

/*
 * Make the edge block a free Ki block at an edge of block parity @odd:
 * order-9 extensions, one block each, until the parity is right; then the
 * last one is freed.  Ki then fits order 9 there and nothing larger.
 */
static bool madoki_v60_xt_free_edge(struct zone *zone, unsigned long odd)
{
	struct madoki_v60_xt_win w;
	struct page *page;
	int i;

	for (i = 0; i < 3; i++) {
		page = madoki_v60_xt_ord9(zone, "  prep ord9");
		if (!page)
			return false;
		madoki_v60_xt_win(zone, &w);
		if (madoki_v60_xt_par(w.edge) == odd) {
			madoki_v60_xt_put(page);
			return READ_ONCE(v54.max_fit) == pageblock_order;
		}
	}
	return false;
}

/* A page range of the test's own (an occupant it plants), and back. */
#ifdef CONFIG_CONTIG_ALLOC
static int madoki_v60_xt_contig(unsigned long pfn, unsigned long nr)
{
	return alloc_contig_range(pfn, pfn + nr, MIGRATE_MOVABLE,
				  GFP_KERNEL | __GFP_NOWARN);
}

/* #61: the same as a movable request (the side table leaves it unmarked) */
static int madoki_v61_xt_contig_movable(unsigned long pfn, unsigned long nr)
{
	return alloc_contig_range(pfn, pfn + nr, MIGRATE_MOVABLE,
				  GFP_HIGHUSER_MOVABLE | __GFP_NOWARN);
}

static void madoki_v60_xt_uncontig(unsigned long pfn, unsigned long nr)
{
	free_contig_range(pfn, nr);
}
#else
static int madoki_v60_xt_contig(unsigned long pfn, unsigned long nr)
{
	return -EOPNOTSUPP;
}

static int madoki_v61_xt_contig_movable(unsigned long pfn, unsigned long nr)
{
	return -EOPNOTSUPP;
}

static void madoki_v60_xt_uncontig(unsigned long pfn, unsigned long nr)
{
}
#endif

/* madoki_v60_xt_populate(): what its last range evacuation returned */
static int madoki_v61_xt_contig_rc;

/* Thaw the worker until @cond holds or @ms pass; freeze it again. */
#define madoki_v60_xt_thaw(cond, ms) ({					\
	int __t;							\
	WRITE_ONCE(madoki_v54_worker_frozen, false);			\
	set_bit(MADOKI_V54_KICK_DRAIN, &v54.kick);			\
	madoki_v54_kick();						\
	for (__t = 0; __t < (ms) / 100 && !(cond); __t++)		\
		msleep(100);						\
	WRITE_ONCE(madoki_v54_worker_frozen, true);			\
	(cond);								\
})

/* An LRU folio in the block at @blk, held with an extra reference. */
static struct folio *madoki_v60_xt_pin(unsigned long blk, unsigned long *lo,
				       unsigned long *hi)
{
	unsigned long pfn;

	for (pfn = blk + pageblock_nr_pages / 4; pfn < blk + pageblock_nr_pages;
	     pfn++) {
		struct folio *folio;

		if (!PageLRU(pfn_to_page(pfn)))
			continue;
		folio = page_folio(pfn_to_page(pfn));
		if (!folio_try_get(folio))
			continue;
		if (!folio_test_lru(folio) || folio_pfn(folio) < blk ||
		    folio_pfn(folio) + folio_nr_pages(folio) >
		    blk + pageblock_nr_pages) {
			folio_put(folio);
			continue;
		}
		*lo = folio_pfn(folio);
		*hi = *lo + folio_nr_pages(folio);
		return folio;
	}
	return NULL;
}

/* The pending list holds @blk. */
static bool madoki_v60_xt_pending(struct zone *zone, unsigned long blk)
{
	unsigned long flags;
	bool found = false;
	unsigned int i;

	spin_lock_irqsave(&zone->lock, flags);
	for (i = 0; i < v54.nr_pend; i++)
		if (v54.pend[i] == blk)
			found = true;
	spin_unlock_irqrestore(&zone->lock, flags);
	return found;
}

/*
 * Movable content for a block next to the window (the test's occupants):
 * the whole block is taken (alloc_contig_range moves what it holds), @nr
 * of its pages receive order-0 LRU pages migrated from a block of the
 * tmpfs fill far from the edge, and the others are freed.
 */
static LIST_HEAD(madoki_v60_xt_dst);

static struct folio *madoki_v60_xt_dst_get(struct folio *src,
					   unsigned long private)
{
	struct page *page;

	if (folio_test_large(src) || list_empty(&madoki_v60_xt_dst))
		return NULL;
	page = list_first_entry(&madoki_v60_xt_dst, struct page, lru);
	list_del(&page->lru);
	return page_folio(page);
}

static void madoki_v60_xt_dst_put(struct folio *dst, unsigned long private)
{
	list_add(&dst->lru, &madoki_v60_xt_dst);
}

/* The block of the zone, 16 or more blocks from @near, with most LRU pages. */
static unsigned long madoki_v60_xt_source(struct zone *zone,
					  unsigned long near)
{
	unsigned long pfn, best = ULONG_MAX, best_n = 0;
	unsigned long span = 16UL << pageblock_order;
	struct madoki_v54_blkscan b;

	for (pfn = ALIGN(zone->zone_start_pfn, pageblock_nr_pages);
	     pfn + pageblock_nr_pages <= zone_end_pfn(zone);
	     pfn += pageblock_nr_pages) {
		if (madoki_v54_in_window(pfn) ||
		    (pfn + span > near && pfn < near + span) ||
		    !madoki_v54_block_ok(zone, pfn))
			continue;
		madoki_v54_scan_block(pfn, &b);
		if (b.movable > best_n) {
			best = pfn;
			best_n = b.movable;
		}
		if (best_n >= pageblock_nr_pages - 8)
			break;
		cond_resched();
	}
	return best;
}

static unsigned long madoki_v60_xt_populate(struct zone *zone,
					    unsigned long blk, unsigned long nr)
{
	struct compact_control cc = {
		.order = -1,
		.zone = zone,
		.mode = MIGRATE_SYNC,
		.ignore_skip_hint = true,
		.no_set_skip_hint = true,
		.gfp_mask = GFP_KERNEL,
		.alloc_contig = true,
	};
	unsigned long src, pfn, moved = 0, i = 0;
	struct page *page, *next;
	unsigned int succeeded;
	int tries;

	/*
	 * #61: taken as movable memory, so the LRU pages are not marked.  A
	 * page in a per-cpu LRU batch or under writeback fails the range
	 * once (a busy guest): again, twice.
	 */
	for (tries = 0; ; tries++) {
		madoki_v61_xt_contig_rc =
			madoki_v61_xt_contig_movable(blk, pageblock_nr_pages);
		if (!madoki_v61_xt_contig_rc || tries == 2)
			break;
		lru_add_drain_all();
		drain_all_pages(zone);
		msleep(50);
	}
	if (madoki_v61_xt_contig_rc)
		return 0;
	for (pfn = blk; pfn < blk + pageblock_nr_pages; pfn++) {
		page = pfn_to_page(pfn);
		if (i++ < nr)
			list_add_tail(&page->lru, &madoki_v60_xt_dst);
		else
			__free_page(page);
	}
	src = madoki_v60_xt_source(zone, blk);
	INIT_LIST_HEAD(&cc.migratepages);
	lru_cache_disable();
	for (pfn = src; src != ULONG_MAX && pfn < src + pageblock_nr_pages &&
	     !list_empty(&madoki_v60_xt_dst);) {
		int ret;

		cc.nr_migratepages = 0;
		ret = isolate_migratepages_range(&cc, pfn,
						 src + pageblock_nr_pages);
		if (ret && ret != -EAGAIN)
			break;
		if (cc.migrate_pfn <= pfn && list_empty(&cc.migratepages))
			break;
		pfn = cc.migrate_pfn;
		if (list_empty(&cc.migratepages))
			continue;
		succeeded = 0;
		migrate_pages(&cc.migratepages, madoki_v60_xt_dst_get,
			      madoki_v60_xt_dst_put, 0, MIGRATE_SYNC,
			      MR_COMPACTION, &succeeded);
		putback_movable_pages(&cc.migratepages);
		moved += succeeded;
	}
	lru_cache_enable();
	list_for_each_entry_safe(page, next, &madoki_v60_xt_dst, lru) {
		list_del(&page->lru);
		__free_page(page);
	}
	drain_all_pages(zone);
	return moved;
}

/* A request Ki can fit: best fit in the window, no extension (E3). */
static void madoki_v60_xt_fit(struct zone *zone, const char *name,
			      unsigned int order, unsigned long mismatch0)
{
	struct madoki_v60_xt_req q;
	bool ok;

	if (READ_ONCE(v54.max_fit) < (int)order) {
		madoki_v60_xt_say("%s order=%u: Ki cannot fit it, skipped", name,
				  order);
		xt.skip++;
		return;
	}
	madoki_v60_xt_request(zone, GFP_KERNEL, order, &q);
	ok = q.page && madoki_v54_in_window(q.pfn) &&
	     IS_ALIGNED(q.pfn, 1UL << order) && !q.rec_ok &&
	     v54.oracle_mismatch == mismatch0;
	madoki_v60_xt_say("%s [E3: best fit, no extension] order=%u page=%lu blocks_crossed=%lu window=[%lu,%lu)->[%lu,%lu) record=%d oracle_mismatch=%lu => %s",
			  name, order, q.page ? q.pfn : 0,
			  q.page ? (((q.pfn + (1UL << order) - 1) >>
				     pageblock_order) - (q.pfn >> pageblock_order)) : 0,
			  q.w0.ws, q.w0.we, q.w1.ws, q.w1.we, q.rec_ok,
			  v54.oracle_mismatch - mismatch0, ok ? "PASS" : "FAIL");
	madoki_v60_xt_verdict(ok);
}

static void madoki_v60_xt_run(struct zone *zone)
{
	unsigned long ord10 = pageblock_order + 1, lo, hi, blk, flags, n;
	unsigned long anchor_bound, anchor_pfn, mismatch0, shrinks0;
	struct page *keep9 = NULL, *keep10 = NULL;
	u32 oracle0 = READ_ONCE(madoki_v54_oracle_every), slack0;
	bool frozen0 = READ_ONCE(madoki_v54_worker_frozen), ok, built = false;
	struct madoki_v60_xt_win w0, w;
	struct madoki_v60_xt_req q;
	struct madoki_v54_vres *vr;
	struct folio *folio;
	long want, claim;
	int anchor, i, rc;

	madoki_v60_xt_win(zone, &w0);
	anchor = READ_ONCE(v54.anchor);
	anchor_pfn = v54.anchor_pfn;
	anchor_bound = w0.side == 1 ? w0.we : w0.ws;
	madoki_v60_xt_say("start window=[%lu,%lu) blocks=%lu anchor=%d anchor_pfn=%lu free_side=%d edge=%lu par=%lu max_fit=%d nr_free=%lu",
			  w0.ws, w0.we, (w0.we - w0.ws) >> pageblock_order,
			  anchor, anchor_pfn, w0.side, w0.edge,
			  madoki_v60_xt_par(w0.edge), w0.max_fit,
			  READ_ONCE(v54.nr_free));
	if (w0.side < 0 || ord10 > MAX_PAGE_ORDER) {
		madoki_v60_xt_say("needs an anchored window and order %lu: skipped",
				  ord10);
		xt.skip++;
		return;
	}
	drain_all_pages(zone);		/* per-cpu free pages: listed as free */
	for (i = 0; i < 4; i++) {
		struct madoki_v54_blkscan b;

		blk = madoki_v60_block(w0.side, w0.edge, i);
		madoki_v54_scan_block(blk, &b);
		madoki_v60_xt_say("next block %d pfn=%lu free=%lu movable=%lu unmovable=%lu other=%lu",
				  i, blk, b.free, b.movable, b.unmovable, b.other);
	}
	WRITE_ONCE(madoki_v54_worker_frozen, true);
	WRITE_ONCE(madoki_v54_oracle_every, 1);
	mismatch0 = v54.oracle_mismatch;
	shrinks0 = madoki_v57_ev_count[MADOKI_V57_EV_SHRINK_SLACK] +
		   madoki_v57_ev_count[MADOKI_V57_EV_SHRINK_PRESSURE];

	/* T1 (E3): Ki fits a 3-page request (order 2) -- no extension */
	madoki_v60_xt_fit(zone, "T1 fit", 2, mismatch0);

	/* T2 (E4): the same request when Ki cannot fit it */
	n = xt.nr_held;
	want = madoki_v60_xt_try(zone, GFP_KERNEL, 2, 0, 0, NULL, &q);
	madoki_v60_xt_check("T2 ord2", "E4: the fewest blocks", 2, want, &q,
			    MADOKI_V60_X_SYNC, false);
	madoki_v60_xt_say("   (held %lu order-2 pages of Ki first)",
			  xt.nr_held - n - 1);

	/* T3: one page, Ki empty, next block full of movable pages */
	for (i = 0; ; i++) {
		madoki_v60_xt_win(zone, &w);
		blk = madoki_v60_block(w.side, w.edge, 0);
		n = madoki_v60_xt_populate(zone, blk, 400);
		want = madoki_v60_xt_try(zone, GFP_KERNEL, 0, 0, 0, NULL, &q);
		if (madoki_v60_xt_setup_done("T3", &w, &q, i, &built))
			break;
	}
	ok = built && madoki_v60_xt_check("T3 ord0", "full evacuation", 0, want,
					   &q, MADOKI_V60_X_SYNC, false);
	if (!built) {
		xt.skip++;
	} else if (n < 300) {
		madoki_v60_xt_say("   T3: only %lu movable pages placed in block %lu: full evacuation not shown, skipped",
				  n, blk);
		xt.skip++;
	} else {
		ok = ok && q.rec.movable >= 300 && q.rec.migrated >= 300;
		madoki_v60_xt_say("   T3: %lu movable pages placed, %u seen, %u migrated for a 1-page request => %s",
				  n, q.rec.movable, q.rec.migrated,
				  ok ? "PASS" : "FAIL");
		madoki_v60_xt_verdict(ok);
	}

	/* T4 (E1/E2): order 10 next to a free edge block, both parities */
	madoki_v60_xt_drain(0);
	if (madoki_v60_xt_free_edge(zone, 1)) {
		want = madoki_v60_xt_try(zone, GFP_KERNEL, ord10, 0, 0, NULL, &q);
		madoki_v60_xt_check("T4a ord10 odd edge", want == 1 ?
				    "E2: free tail + 1 block" : "E2 not built",
				    ord10, want, &q, MADOKI_V60_X_SYNC, false);
	} else {
		madoki_v60_xt_say("T4a: no free edge block of odd parity, skipped");
		xt.skip++;
	}
	madoki_v60_xt_drain(0);
	if (madoki_v60_xt_free_edge(zone, 0)) {
		want = madoki_v60_xt_try(zone, GFP_KERNEL, ord10, 0, 0, NULL, &q);
		if (madoki_v60_xt_check("T4b ord10 even edge", want == 2 ?
					"E1: alignment leaves the tail, 2 blocks" :
					"E1 not built", ord10, want, &q,
					MADOKI_V60_X_SYNC, false))
			keep10 = q.page;
	} else {
		madoki_v60_xt_say("T4b: no free edge block of even parity, skipped");
		xt.skip++;
	}

	/* T5: order 10, odd edge, edge block in use -- alignment, 3 blocks */
	madoki_v60_xt_drain(0);
	madoki_v60_xt_win(zone, &w);
	if (!madoki_v60_xt_par(w.edge))
		madoki_v60_xt_ord9(zone, "  prep ord9");
	want = madoki_v60_xt_try(zone, GFP_KERNEL, ord10, 0, 0, NULL, &q);
	madoki_v60_xt_check("T5 ord10 odd edge, edge block used",
			    want == 3 ? "alignment needs a 3rd block" :
			    "3-block case not built", ord10, want, &q,
			    MADOKI_V60_X_SYNC, false);

	/* T6 (rule 4): an unmovable page in the next block -- the one after */
	madoki_v60_xt_drain(0);
	for (i = 0; ; i++) {
		madoki_v60_xt_win(zone, &w);
		blk = madoki_v60_block(w.side, w.edge, 0);
		lo = blk + pageblock_nr_pages / 2;
		rc = madoki_v60_xt_contig(lo, 1);
		if (rc)
			break;
		want = madoki_v60_xt_try(zone, GFP_KERNEL, pageblock_order, 0, 0,
					 NULL, &q);
		if (madoki_v60_xt_setup_done("T6", &w, &q, i, &built))
			break;
		madoki_v60_xt_uncontig(lo, 1);
	}
	if (!rc && !built) {
		madoki_v60_xt_uncontig(lo, 1);
		xt.skip++;
	} else if (!rc) {
		ok = madoki_v60_xt_check("T6 ord9 unmovable occupant",
					 "occupied page: next block", pageblock_order,
					 want, &q, MADOKI_V60_X_SYNC, false);
		if (ok)
			keep9 = q.page;
		ok = ok && want == 2 && q.rec.passes == 1 && q.rec.uocc >= 1 &&
		     !q.rec.mixed && madoki_v54_in_window(lo) &&
		     !madoki_v60_xt_pending(zone, blk);
		madoki_v60_xt_say("   T6: planted pfn=%lu in block %lu, in window=%d, block not mixed and not pending => %s",
				  lo, blk, madoki_v54_in_window(lo),
				  ok ? "PASS" : "FAIL");
		madoki_v60_xt_verdict(ok);
		madoki_v60_xt_uncontig(lo, 1);
	} else {
		madoki_v60_xt_say("T6: could not plant a page in block %lu, skipped",
				  blk);
		xt.skip++;
	}

	/* T7 (rule 4): a pinned movable page -- blocked, recorded, retried */
	for (i = 0; ; i++) {
		madoki_v60_xt_win(zone, &w);
		blk = madoki_v60_block(w.side, w.edge, 0);
		n = madoki_v60_xt_populate(zone, blk, 300);
		folio = madoki_v60_xt_pin(blk, &lo, &hi);
		if (!folio)
			break;
		want = madoki_v60_xt_try(zone, GFP_KERNEL, pageblock_order, lo, hi,
					 NULL, &q);
		if (madoki_v60_xt_setup_done("T7", &w, &q, i, &built))
			break;
		folio_put(folio);
	}
	if (folio && !built) {
		folio_put(folio);
		xt.skip++;
	} else if (folio) {
		ok = madoki_v60_xt_check("T7 ord9 pinned movable page",
					 "blocked: next block", pageblock_order,
					 want, &q, MADOKI_V60_X_SYNC, true);
		ok = ok && q.rec.passes >= 2 && q.rec.mixed >= 1 &&
		     madoki_v60_xt_pending(zone, blk);
		madoki_v60_xt_say("   T7: %lu movable placed, pinned pfn=%lu-%lu, block %lu pending=%d => %s",
				  n, lo, hi, blk, madoki_v60_xt_pending(zone, blk),
				  ok ? "PASS" : "FAIL");
		madoki_v60_xt_verdict(ok);
		folio_put(folio);
		n = v54.pend_cleared;
		ok = madoki_v60_xt_thaw(!madoki_v60_xt_pending(zone, blk) &&
					!madoki_v60_xt_movable(blk, blk +
							pageblock_nr_pages),
					5000);
		madoki_v60_xt_say("T7b retry after unpin: block %lu pending=%d movable=%lu cleared+%lu => %s",
				  blk, madoki_v60_xt_pending(zone, blk),
				  madoki_v60_xt_movable(blk, blk + pageblock_nr_pages),
				  v54.pend_cleared - n, ok ? "PASS" : "FAIL");
		madoki_v60_xt_verdict(ok);
	} else {
		madoki_v60_xt_say("T7: no LRU folio in block %lu (%lu placed), skipped",
				  blk, n);
		xt.skip++;
	}

	/*
	 * T8 (rule 6): a request that cannot wait; the next block holds
	 * movable pages, so its free pages form no order-9 run.  A free run
	 * one block further out would take two blocks where one evacuated
	 * block does: the Linux fallback, then the worker extends for it.
	 */
	madoki_v60_xt_win(zone, &w);
	n = madoki_v60_xt_populate(zone, madoki_v60_block(w.side, w.edge, 0),
				   pageblock_nr_pages / 2);
	want = madoki_v60_xt_try(zone, GFP_NOWAIT, pageblock_order, 0, 0, &claim,
				 &q);
	if (claim > 0 && claim == want) {
		madoki_v60_xt_say("T8: a free order-9 run within reach after placing %lu movable pages (claim oracle %ld), checked as a claim",
				  n, claim);
		madoki_v60_xt_check("T8 ord9 nowait", "free run: claim",
				    pageblock_order, claim, &q,
				    MADOKI_V60_X_CLAIM, q.rec.blocked > 0);
	} else {
		ok = !q.rec_ok && (!q.page || !madoki_v54_in_window(q.pfn)) &&
		     test_bit(pageblock_order, &v54.x_queue);
		madoki_v60_xt_say("T8a ord9 nowait [fallback] placed=%lu claim_oracle=%ld fewest=%ld window=[%lu,%lu)->[%lu,%lu) page=%lu outside=%d queued=%d => %s",
				  n, claim, want, q.w0.ws, q.w0.we, q.w1.ws, q.w1.we,
				  q.page ? q.pfn : 0,
				  !q.page || !madoki_v54_in_window(q.pfn),
				  test_bit(pageblock_order, &v54.x_queue),
				  ok ? "PASS" : "FAIL");
		madoki_v60_xt_verdict(ok);
		want = madoki_v60_xt_oracle(zone, pageblock_order, false, 0, 0,
					    NULL);
		madoki_v60_xt_win(zone, &w);
		ok = madoki_v60_xt_thaw(READ_ONCE(madoki_v60_xlog_n) > w.xn &&
					!test_bit(pageblock_order, &v54.x_queue),
					5000);
		spin_lock_irqsave(&zone->lock, flags);
		memset(&q.rec, 0, sizeof(q.rec));
		q.rec_ok = false;
		for (n = w.xn; n < madoki_v60_xlog_n; n++) {
			struct madoki_v60_xrec *r =
				&madoki_v60_xlog[n % MADOKI_V60_XLOG];

			if (r->kind == MADOKI_V60_X_WORKER &&
			    r->order == pageblock_order) {
				q.rec = *r;
				q.rec_ok = true;
				break;
			}
		}
		spin_unlock_irqrestore(&zone->lock, flags);
		madoki_v60_xt_range(&q.rec, &lo, &hi);
		ok = ok && q.rec_ok && q.rec.fit && want > 0 &&
		     (q.rec.blocks == want ||
		      (q.rec.blocks > want && q.rec.passes > 1 &&
		       (q.rec.blocked || q.rec.unmov))) &&
		     q.rec.edge == w.edge && q.rec.movable > 0 &&
		     madoki_v60_xt_movable(lo, hi) <= q.rec.blocked;
		madoki_v60_xt_say("T8b worker extends for it: oracle=%ld kind=%s blocks=%u edge=%lu movable=%u migrated=%u blocked=%u left=%lu => %s",
				  want, q.rec_ok ? "worker" : "none",
				  q.rec.blocks, q.rec.edge, q.rec.movable,
				  q.rec.migrated, q.rec.blocked,
				  madoki_v60_xt_movable(lo, hi),
				  ok ? "PASS" : "FAIL");
		madoki_v60_xt_verdict(ok);
	}

	/*
	 * T9 (rule 6): a free run in the next block, which also holds movable
	 * pages -- claimed at once, its movable pages moved by the worker.
	 */
	madoki_v60_xt_win(zone, &w);
	blk = madoki_v60_block(w.side, w.edge, 0);
	if (madoki_v60_xt_movable(blk, blk + pageblock_nr_pages) < 64)
		madoki_v60_xt_populate(zone, blk, pageblock_nr_pages / 2);
	want = madoki_v60_xt_try(zone, GFP_NOWAIT, 2, 0, 0, &claim, &q);
	if (claim > 0 && claim == want) {
		ok = madoki_v60_xt_check("T9 ord2 nowait", "free run: claim", 2,
					 claim, &q, MADOKI_V60_X_CLAIM,
					 q.rec.movable > 0);
		if (q.rec.movable) {
			ok = ok && madoki_v60_xt_pending(zone, blk);
			ok = madoki_v60_xt_thaw(!madoki_v60_xt_pending(zone, blk) &&
						!madoki_v60_xt_movable(blk, blk +
							pageblock_nr_pages),
						5000) && ok;
			madoki_v60_xt_say("T9b deferred cleanup of block %lu (%u movable): left=%lu => %s",
					  blk, q.rec.movable,
					  madoki_v60_xt_movable(blk, blk +
							pageblock_nr_pages),
					  ok ? "PASS" : "FAIL");
			madoki_v60_xt_verdict(ok);
		} else {
			madoki_v60_xt_say("   T9: the claimed block held no movable page: deferred cleanup not shown");
			xt.skip++;
		}
	} else {
		madoki_v60_xt_say("T9: no free order-2 run in block %lu (claim oracle %ld, fewest %ld), skipped",
				  blk, claim, want);
		xt.skip++;
	}

	/* T1b/T1c (E3): whole free blocks inside the window, order 9 and 10 */
	if (keep9) {
		madoki_v60_xt_put(keep9);
		madoki_v60_xt_fit(zone, "T1b fit", pageblock_order, mismatch0);
	}
	if (keep10) {
		madoki_v60_xt_put(keep10);
		madoki_v60_xt_fit(zone, "T1c fit", ord10, mismatch0);
	}

	/*
	 * T10 (rule 7): shrink at the free edge, the anchor stays.  The
	 * shrinker keeps slack_high blocks of free Ki pages (hysteresis); it
	 * is 0 here so a release does not depend on how much the guest freed.
	 */
	madoki_v60_xt_ord9(zone, "  prep ord9 (a clean edge block)");
	madoki_v60_xt_put_all();
	madoki_v60_xt_win(zone, &w);
	slack0 = READ_ONCE(madoki_v54_slack_high);
	WRITE_ONCE(madoki_v54_slack_high, 0);
	ok = madoki_v60_xt_thaw(READ_ONCE(v54.win_start) > w.ws ||
				READ_ONCE(v54.win_end) < w.we, 30000);
	WRITE_ONCE(madoki_v54_slack_high, slack0);
	madoki_v60_xt_win(zone, &q.w1);
	vr = kmalloc(sizeof(*vr), GFP_KERNEL);
	if (vr) {
		spin_lock_irqsave(&zone->lock, flags);
		madoki_v54_verify_locked(zone, vr);
		spin_unlock_irqrestore(&zone->lock, flags);
	}
	n = madoki_v57_ev_count[MADOKI_V57_EV_SHRINK_SLACK] +
	    madoki_v57_ev_count[MADOKI_V57_EV_SHRINK_PRESSURE] - shrinks0;
	ok = ok && (w0.side == 1 ? q.w1.we : q.w1.ws) == anchor_bound &&
	     v54.anchor_pfn == anchor_pfn && v54.anchor == anchor &&
	     (w0.side == 1 ? q.w1.ws > w.ws : q.w1.we < w.we) &&
	     vr && vr->pass;
	madoki_v60_xt_say("T10 shrink (slack_high 0): window=[%lu,%lu)->[%lu,%lu) shrinks=%lu anchor=%d pfn=%lu bound=%lu verify=%s => %s",
			  w.ws, w.we, q.w1.ws, q.w1.we, n, v54.anchor,
			  v54.anchor_pfn, anchor_bound,
			  vr ? (vr->pass ? "PASS" : "FAIL") : "none",
			  ok ? "PASS" : "FAIL");
	madoki_v60_xt_verdict(ok);
	kfree(vr);

	WRITE_ONCE(madoki_v54_oracle_every, oracle0);
	WRITE_ONCE(madoki_v54_worker_frozen, frozen0);
	madoki_v54_kick();
	madoki_v60_xt_say("oracle_mismatch=%lu (best fit, all requests)",
			  v54.oracle_mismatch - mismatch0);
	if (v54.oracle_mismatch != mismatch0)
		xt.fail++;
}

static ssize_t madoki_v60_xt_write(struct file *file, const char __user *ubuf,
				   size_t len, loff_t *ppos)
{
	struct zone *zone = v54.zone;
	char cmd[8] = {};

	if (copy_from_user(cmd, ubuf, min(len, sizeof(cmd) - 1)))
		return -EFAULT;
	if (strncmp(cmd, "run", 3))
		return -EINVAL;
	if (!zone || !READ_ONCE(v54.active))
		return -ENODEV;
	mutex_lock(&madoki_v60_xt_mutex);
	if (!madoki_v60_xt_out)
		madoki_v60_xt_out = kvmalloc(MADOKI_V60_XT_BUF, GFP_KERNEL);
	madoki_v60_xt_len = 0;
	xt.pass = xt.fail = xt.skip = 0;
	madoki_v60_xt_run(zone);
	madoki_v60_xt_put_all();
	madoki_v60_xt_say("result: %s pass=%d fail=%d skip=%d",
			  xt.fail ? "FAIL" : xt.pass ? "PASS" : "NONE",
			  xt.pass, xt.fail, xt.skip);
	mutex_unlock(&madoki_v60_xt_mutex);
	return len;
}

static int madoki_v60_xt_show(struct seq_file *m, void *v)
{
	mutex_lock(&madoki_v60_xt_mutex);
	if (madoki_v60_xt_out)
		seq_write(m, madoki_v60_xt_out, madoki_v60_xt_len);
	mutex_unlock(&madoki_v60_xt_mutex);
	return 0;
}

static int madoki_v60_xt_open(struct inode *inode, struct file *file)
{
	return single_open(file, madoki_v60_xt_show, NULL);
}

static const struct file_operations madoki_v60_xt_fops = {
	.owner = THIS_MODULE,
	.open = madoki_v60_xt_open,
	.read = seq_read,
	.write = madoki_v60_xt_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* ------------------------------------------------------------------ */
/* #61: acceptance test of the side table, the near-edge fallback, the  */
/* cover and the clean-block evacuation (debugfs cover_test)            */

/*
 * Writing "run" runs scenarios C1-C5 (C2 in three parts) in the writing task.
 * "compact_setup" and "compact_check" are the two halves of C6: a
 * compaction of the zone (/proc/sys/vm/compact_memory) goes between them.
 * Reading shows the reports.  The test shares ext_test's helpers, its
 * mutex and its page holder; the worker is frozen except where a scenario
 * lets it run.  Like ext_test it is meant for an otherwise idle guest
 * whose movable memory is filled (tmpfs): the scenarios plant their
 * occupants in the blocks next to the window, and a scenario whose
 * set-up does not hold is reported as skipped.
 */

#define MADOKI_V61_CT_BUF	(16 * PAGE_SIZE)
/* C2c: requests the free lists of the request's own type may serve first */
#define MADOKI_V61_CT_OWN	64

static char *madoki_v61_ct_out;
static size_t madoki_v61_ct_len;

static struct {
	int pass, fail, skip;
	/* C6, between its two writes */
	bool c_set, c_frozen0;
	unsigned long c_blk, c_movable;
	long c_refused;
	/* C2c: what the free lists of its own type served */
	struct page *own[MADOKI_V61_CT_OWN];
} ct;

static __printf(1, 2) void madoki_v61_ct_say(const char *fmt, ...)
{
	char line[384];
	va_list ap;

	va_start(ap, fmt);
	vscnprintf(line, sizeof(line), fmt, ap);
	va_end(ap);
	pr_info("madoki_v61 cover_test: %s\n", line);
	if (madoki_v61_ct_out && madoki_v61_ct_len < MADOKI_V61_CT_BUF)
		madoki_v61_ct_len += scnprintf(madoki_v61_ct_out +
					       madoki_v61_ct_len,
					       MADOKI_V61_CT_BUF -
					       madoki_v61_ct_len, "%s\n", line);
}

static void madoki_v61_ct_verdict(bool ok)
{
	if (ok)
		ct.pass++;
	else
		ct.fail++;
}

/* The @j-th block beyond the free edge of @w, or ULONG_MAX. */
static unsigned long madoki_v61_ct_block(struct zone *zone,
					 const struct madoki_v60_xt_win *w,
					 unsigned long j)
{
	unsigned long blk;

	if (w->side && w->edge < ((j + 1) << pageblock_order))
		return ULONG_MAX;
	blk = madoki_v60_block(w->side, w->edge, j);
	return madoki_v54_block_ok(zone, blk) ? blk : ULONG_MAX;
}

/* How many blocks beyond the free edge of @w the page at @pfn lies. */
static unsigned long madoki_v61_ct_dist(const struct madoki_v60_xt_win *w,
					unsigned long pfn)
{
	if (w->side)
		return pfn < w->edge ? (w->edge - 1 - pfn) >> pageblock_order :
				       ULONG_MAX;
	return pfn >= w->edge ? (pfn - w->edge) >> pageblock_order : ULONG_MAX;
}

/*
 * Take the aligned free range [@pfn, @pfn + 2^@order) out of the buddy
 * chunk that holds it; the rest of the chunk goes back to its free lists.
 * zone->lock held.
 */
static bool madoki_v61_ct_carve_locked(struct zone *zone, unsigned long pfn,
				       unsigned int order)
{
	unsigned int o;

	for (o = order; o <= MAX_PAGE_ORDER; o++) {
		unsigned long head = pfn & ~((1UL << o) - 1);
		struct page *hp;

		if (!zone_spans_pfn(zone, head))
			continue;
		hp = pfn_to_page(head);
		if (!PageBuddy(hp) || buddy_order(hp) != o)
			continue;
		del_page_from_free_list(hp, zone, o,
					get_pfnblock_migratetype(hp, head));
		while (o > order) {
			unsigned long back;
			struct page *bp;
			int mt;

			o--;
			if (pfn >= head + (1UL << o)) {
				back = head;
				head += 1UL << o;
			} else {
				back = head + (1UL << o);
			}
			bp = pfn_to_page(back);
			mt = get_pfnblock_migratetype(bp, back);
			__add_to_free_list(bp, zone, o, mt, false);
			set_buddy_order(bp, o);
			account_freepages(zone, 1 << o, mt);
		}
		return true;
	}
	return false;
}

/*
 * A page of the test's own in the block at @blk, outside the window: a
 * free aligned range of 2^@order pages there is taken off the free lists
 * and prepared as an allocation with @gfp, so the side table sees it like
 * any allocation.  It is held like the other test pages.  NULL: no such
 * free range.
 */
static struct page *madoki_v61_ct_take(struct zone *zone, unsigned long blk,
				       unsigned int order, gfp_t gfp)
{
	unsigned long flags, pfn;
	struct page *page = NULL;

	spin_lock_irqsave(&zone->lock, flags);
	for (pfn = blk; !madoki_v54_in_window(blk) &&
	     pfn < blk + pageblock_nr_pages; pfn += 1UL << order) {
		if (madoki_v61_ct_carve_locked(zone, pfn, order)) {
			page = pfn_to_page(pfn);
			break;
		}
	}
	spin_unlock_irqrestore(&zone->lock, flags);
	if (!page || check_new_pages(page, order))
		return NULL;
	prep_new_page(page, order, gfp, 0);
	madoki_v60_xt_hold(page, order);
	return page;
}

/* Empty the block at @blk: what it holds is migrated away, then freed. */
static bool madoki_v61_ct_free_block(struct zone *zone, unsigned long blk)
{
	if (madoki_v61_xt_contig_movable(blk, pageblock_nr_pages))
		return false;
	madoki_v60_xt_uncontig(blk, pageblock_nr_pages);
	drain_all_pages(zone);
	return true;
}

/* The first record of @kind logged since @x0; false: none. */
static bool madoki_v61_ct_record(struct zone *zone, unsigned long x0, int kind,
				 struct madoki_v60_xrec *out)
{
	unsigned long flags, n;
	bool found = false;

	spin_lock_irqsave(&zone->lock, flags);
	for (n = x0; n < madoki_v60_xlog_n; n++) {
		struct madoki_v60_xrec *r = &madoki_v60_xlog[n % MADOKI_V60_XLOG];

		if (r->kind == kind) {
			*out = *r;
			found = true;
			break;
		}
	}
	spin_unlock_irqrestore(&zone->lock, flags);
	return found;
}

static unsigned long madoki_v61_ct_blk_free(unsigned long blk)
{
	unsigned long idx = (blk - v54.blk_base) >> pageblock_order;

	return v54.blk_free && idx < v54.blk_nr ? READ_ONCE(v54.blk_free[idx]) : 0;
}

/* A window block that is entirely free (not the edge blocks' neighbour @not). */
static unsigned long madoki_v61_ct_free_window_block(unsigned long prefer)
{
	unsigned long ws = READ_ONCE(v54.win_start), we = READ_ONCE(v54.win_end);
	unsigned long blk;

	if (prefer >= ws && prefer < we &&
	    madoki_v61_ct_blk_free(prefer) == pageblock_nr_pages)
		return prefer;
	for (blk = ws; blk < we; blk += pageblock_nr_pages)
		if (madoki_v61_ct_blk_free(blk) == pageblock_nr_pages)
			return blk;
	return ULONG_MAX;
}

static void madoki_v61_ct_run(struct zone *zone)
{
	u32 reach = READ_ONCE(madoki_v61_near_reach);
	bool cover = READ_ONCE(madoki_v61_cover);
	bool frozen0 = READ_ONCE(madoki_v54_worker_frozen), ok, pre, own;
	unsigned long ord10 = pageblock_order + 1;
	unsigned long blk, b0, b1, b2, bf, flags, n, n1, j, x0, c0, h0, m0, wblk;
	unsigned long pfn;
	unsigned int a_cnt, a_con, c_cnt, d_cnt, t0, t1, ms0;
	struct madoki_v60_xt_win w, w1;
	struct madoki_v60_xt_req q;
	struct madoki_v60_xrec rec;
	struct page *u, *uf, *p;
	bool a_hyb, b_hyb, d_hyb;
	u32 slack0, age0, creach;
	int r1, r2, i;

	madoki_v60_xt_win(zone, &w);
	madoki_v61_ct_say("start window=[%lu,%lu) blocks=%lu free_side=%d edge=%lu near_reach=%u near_claim_reach=%u cover=%d compact_skip_window=%d nr_free=%lu max_fit=%d",
			  w.ws, w.we, (w.we - w.ws) >> pageblock_order, w.side,
			  w.edge, reach, READ_ONCE(madoki_v61_near_claim_reach),
			  cover, READ_ONCE(madoki_v61_compact_skip),
			  READ_ONCE(v54.nr_free), w.max_fit);
	if (w.side < 0) {
		madoki_v61_ct_say("needs an anchored window: skipped");
		ct.skip++;
		return;
	}
	WRITE_ONCE(madoki_v54_worker_frozen, true);
	msleep(2 * MADOKI_V54_TICK_MS);		/* a tick under way ends */

	/*
	 * C1 (F1): a block outside the window, beyond the reach of the cover,
	 * with movable pages.  It is relabelled UNMOVABLE (as a claim does),
	 * an unmovable page is allocated in it, and it is relabelled MOVABLE
	 * again (as a movable claim or an unreserve does): the side table
	 * must still know the page and call the block hybrid.  Movable
	 * allocations and frees in between leave the count alone.
	 */
	blk = ULONG_MAX;
	for (j = reach + 6; j < reach + 22 && blk == ULONG_MAX; j++) {
		b0 = madoki_v61_ct_block(zone, &w, j);
		if (b0 != ULONG_MAX &&
		    get_pfnblock_migratetype(pfn_to_page(b0), b0) ==
		    MIGRATE_MOVABLE && !pageblock_unmovable_pages(zone, b0))
			blk = b0;
	}
	n = blk != ULONG_MAX ?
	    madoki_v60_xt_populate(zone, blk, pageblock_nr_pages / 4) : 0;
	if (n && get_pfnblock_migratetype(pfn_to_page(blk), blk) ==
		 MIGRATE_MOVABLE) {
		c0 = pageblock_unmovable_pages(zone, blk);
		spin_lock_irqsave(&zone->lock, flags);
		r1 = move_freepages_block(zone, pfn_to_page(blk),
					  MIGRATE_MOVABLE, MIGRATE_UNMOVABLE);
		spin_unlock_irqrestore(&zone->lock, flags);
		u = madoki_v61_ct_take(zone, blk, 0, GFP_KERNEL);
		a_cnt = pageblock_unmovable_pages(zone, blk);
		a_con = pageblock_unmovable_content(zone, blk);
		a_hyb = pageblock_is_hybrid_tracked(pfn_to_page(blk));
		spin_lock_irqsave(&zone->lock, flags);
		r2 = move_freepages_block(zone, pfn_to_page(blk),
					  MIGRATE_UNMOVABLE, MIGRATE_MOVABLE);
		spin_unlock_irqrestore(&zone->lock, flags);
		b_hyb = pageblock_is_hybrid_tracked(pfn_to_page(blk));
		for (i = 0; i < 16; i++) {
			p = madoki_v61_ct_take(zone, blk, 0,
					       GFP_HIGHUSER_MOVABLE);
			if (p)
				madoki_v60_xt_put(p);
		}
		c_cnt = pageblock_unmovable_pages(zone, blk);
		if (u)
			madoki_v60_xt_put(u);
		d_cnt = pageblock_unmovable_pages(zone, blk);
		d_hyb = pageblock_is_hybrid_tracked(pfn_to_page(blk));
		ok = r1 >= 0 && r2 >= 0 && u && !c0 && a_cnt == 1 &&
		     a_con == 1 && !a_hyb && b_hyb && c_cnt == 1 && !d_cnt &&
		     !d_hyb;
		madoki_v61_ct_say("C1 side table across a relabel: block=%lu movable_placed=%lu before=%lu | UNMOVABLE label: page=%lu marked=%u unmovable=%u hybrid=%d | MOVABLE label again: hybrid=%d (compaction skips: %d) | after 16 movable alloc+free: marked=%u | page freed: marked=%u hybrid=%d => %s",
				  blk, n, c0, u ? page_to_pfn(u) : 0, a_cnt,
				  a_con, a_hyb, b_hyb,
				  b_hyb && pageblock_hybrid_compaction_skip(-1),
				  c_cnt, d_cnt, d_hyb, ok ? "PASS" : "FAIL");
		madoki_v61_ct_verdict(ok);
	} else {
		madoki_v61_ct_say("C1: no MOVABLE block with movable pages to work on (block %lu, placed %lu), skipped",
				  blk, n);
		ct.skip++;
	}

	/*
	 * C2 (point 3): a request that cannot wait.  The next block holds
	 * movable pages, a block further out is free: no claim (one
	 * evacuated block would do), so the request falls back -- now to
	 * the free block within reach, not anywhere in the zone.  Then the
	 * worker extends for the queued order and covers the page.
	 */
	madoki_v60_xt_win(zone, &w);
	b0 = reach ? madoki_v61_ct_block(zone, &w, 0) : ULONG_MAX;
	n = b0 != ULONG_MAX ?
	    madoki_v60_xt_populate(zone, b0, pageblock_nr_pages / 2) : 0;
	b1 = ULONG_MAX;
	for (j = 1; n && j < reach && b1 == ULONG_MAX; j++) {
		blk = madoki_v61_ct_block(zone, &w, j);
		if (blk != ULONG_MAX &&
		    get_pfnblock_migratetype(pfn_to_page(blk), blk) ==
		    MIGRATE_MOVABLE && madoki_v61_ct_free_block(zone, blk))
			b1 = blk;
	}
	if (!reach) {
		madoki_v61_ct_say("C2: near_reach is 0, no near-edge fallback: skipped");
		ct.skip++;
	} else if (n && b1 != ULONG_MAX) {
		madoki_v60_xt_drain(pageblock_order);
		spin_lock_irqsave(&zone->lock, flags);
		h0 = v54.near_hit;
		spin_unlock_irqrestore(&zone->lock, flags);
		madoki_v60_xt_request(zone, GFP_NOWAIT, pageblock_order, &q);
		j = q.page ? madoki_v61_ct_dist(&w, q.pfn) : ULONG_MAX;
		if (q.rec_ok || (q.page && madoki_v54_in_window(q.pfn))) {
			madoki_v61_ct_say("C2: Ki or a claim served the request (page %lu), skipped",
					  q.page ? q.pfn : 0);
			ct.skip++;
		} else {
			ok = q.page && j < reach && v54.near_hit > h0 &&
			     test_bit(pageblock_order, &v54.x_queue);
			madoki_v61_ct_say("C2a near-edge fallback: order=%u edge=%lu movable_in_next_block=%lu free_block=%lu page=%lu blocks_out=%ld near_hit+%lu queued=%d => %s",
					  pageblock_order, w.edge, n, b1,
					  q.page ? q.pfn : 0,
					  j == ULONG_MAX ? -1L : (long)j,
					  v54.near_hit - h0,
					  test_bit(pageblock_order, &v54.x_queue),
					  ok ? "PASS" : "FAIL");
			madoki_v61_ct_verdict(ok);
			if (ok && !cover) {
				madoki_v61_ct_say("C2b: cover is 0, nothing takes the page's block in: skipped");
				ct.skip++;
			} else if (ok) {
				x0 = w.xn;
				ok = madoki_v60_xt_thaw(
					madoki_v54_in_window(q.pfn) &&
					!test_bit(pageblock_order, &v54.x_queue),
					5000);
				/*
				 * The extension for the queued order may take
				 * the page's block in itself (the page is an
				 * occupant its plan has to pass); else the
				 * cover step does.
				 */
				pre = madoki_v61_ct_record(zone, x0,
						MADOKI_V60_X_COVER, &rec);
				madoki_v60_xt_win(zone, &w1);
				madoki_v61_ct_say("C2b the worker extends and covers it: window=[%lu,%lu)->[%lu,%lu) page_inside=%d by=%s cover_blocks=%u movable=%u migrated=%u blocked=%u => %s",
						  w.ws, w.we, w1.ws, w1.we,
						  madoki_v54_in_window(q.pfn),
						  pre ? "cover" : "the extension",
						  pre ? rec.blocks : 0,
						  pre ? rec.movable : 0,
						  pre ? rec.migrated : 0,
						  pre ? rec.blocked : 0,
						  ok ? "PASS" : "FAIL");
				madoki_v61_ct_verdict(ok);
			}
		}
	} else {
		madoki_v61_ct_say("C2: set-up failed (movable placed %lu, range evacuation rc %d, free block %lu), skipped",
				  n, n ? 0 : madoki_v61_xt_contig_rc, b1);
		ct.skip++;
	}

	/*
	 * C2c (point 3): the same request when no block within near_reach
	 * has a free order-9 chunk, but a block a little further out is
	 * free.  The fallback has to claim a block: it must be that one, not
	 * one anywhere in the zone.  Blocks of the request's own type
	 * outside the window come first (a late start leaves such blocks
	 * all over the zone): while one of them has a free chunk of the
	 * order no block is claimed, so those chunks are held first.
	 */
	madoki_v60_xt_win(zone, &w);
	creach = READ_ONCE(madoki_v61_near_claim_reach);
	pre = creach > reach + 3;
	n = 0;
	for (j = 0; pre && j < reach; j++) {
		struct madoki_v54_blkscan b;

		blk = madoki_v61_ct_block(zone, &w, j);
		if (blk == ULONG_MAX) {
			pre = false;
			break;
		}
		madoki_v54_scan_block(blk, &b);
		if (b.free < pageblock_nr_pages)
			continue;	/* no free order-9 chunk in it */
		if (!madoki_v60_xt_populate(zone, blk, pageblock_nr_pages / 2))
			pre = false;
		n++;
	}
	b1 = ULONG_MAX;
	for (j = reach + 1; pre && j < reach + 4 && b1 == ULONG_MAX; j++) {
		blk = madoki_v61_ct_block(zone, &w, j);
		if (blk != ULONG_MAX &&
		    get_pfnblock_migratetype(pfn_to_page(blk), blk) ==
		    MIGRATE_MOVABLE && madoki_v61_ct_free_block(zone, blk))
			b1 = blk;
	}
	if (!creach) {
		madoki_v61_ct_say("C2c: near_claim_reach is 0, no near claim: skipped");
		ct.skip++;
	} else if (pre && b1 != ULONG_MAX) {
		madoki_v60_xt_drain(pageblock_order);
		for (n1 = 0; ; n1++) {
			spin_lock_irqsave(&zone->lock, flags);
			h0 = v54.near_claim_hit;
			m0 = v54.leave[0][MADOKI_V58_LEAVE_SMALLEST];
			spin_unlock_irqrestore(&zone->lock, flags);
			madoki_v60_xt_request(zone, GFP_NOWAIT, pageblock_order,
					      &q);
			j = q.page ? madoki_v61_ct_dist(&w, q.pfn) : ULONG_MAX;
			/* from a block of its own type outside the window? */
			spin_lock_irqsave(&zone->lock, flags);
			own = q.page && !q.rec_ok &&
			      !madoki_v54_in_window(q.pfn) && j >= reach &&
			      v54.near_claim_hit == h0 &&
			      v54.leave[0][MADOKI_V58_LEAVE_SMALLEST] - m0 >=
			      pageblock_nr_pages;
			spin_unlock_irqrestore(&zone->lock, flags);
			if (!own || n1 == MADOKI_V61_CT_OWN)
				break;
			ct.own[n1] = q.page;
		}
		if (q.rec_ok || (q.page && madoki_v54_in_window(q.pfn)) ||
		    j < reach) {
			madoki_v61_ct_say("C2c: Ki, a claim or the near-edge fallback served the request (page %lu), skipped",
					  q.page ? q.pfn : 0);
			ct.skip++;
		} else if (own) {
			madoki_v61_ct_say("C2c: blocks of the request's own type outside the window still serve the order after %lu requests (page %lu), no block is claimed: skipped",
					  n1, q.pfn);
			ct.skip++;
		} else {
			r1 = q.page ? get_pfnblock_migratetype(q.page, q.pfn) : -1;
			ok = q.page && j < creach && v54.near_claim_hit > h0 &&
			     r1 == MIGRATE_UNMOVABLE;
			madoki_v61_ct_say("C2c the claimed block is near the window: order=%u edge=%lu free_block=%lu (%lu blocks out) own_type_first=%lu page=%lu blocks_out=%ld block_label=%d near_claim_hit+%lu => %s",
					  pageblock_order, w.edge, b1,
					  madoki_v61_ct_dist(&w, b1) + 1, n1,
					  q.page ? q.pfn : 0,
					  j == ULONG_MAX ? -1L : (long)j + 1, r1,
					  v54.near_claim_hit - h0,
					  ok ? "PASS" : "FAIL");
			madoki_v61_ct_verdict(ok);
		}
		/* the pages go back; the worker settles the queued order */
		if (q.page)
			madoki_v60_xt_put(q.page);
		while (n1--)
			madoki_v60_xt_put(ct.own[n1]);
		madoki_v60_xt_thaw(!test_bit(pageblock_order, &v54.x_queue),
				   5000);
	} else {
		madoki_v61_ct_say("C2c: set-up failed (reach %u/%u, free block %lu), skipped",
				  reach, creach, b1);
		ct.skip++;
	}

	/*
	 * C3 (point 3): cover.  Two blocks with movable pages, then a block
	 * with one unmovable page; one more unmovable page beyond the reach.
	 * The worker must take exactly the three blocks, move the movable
	 * pages out, and leave the far page alone.
	 */
	madoki_v60_xt_win(zone, &w);
	b0 = madoki_v61_ct_block(zone, &w, 0);
	b1 = madoki_v61_ct_block(zone, &w, 1);
	b2 = madoki_v61_ct_block(zone, &w, 2);
	bf = madoki_v61_ct_block(zone, &w, reach + 4);
	u = uf = NULL;
	n = n1 = 0;
	if (cover && b0 != ULONG_MAX && b1 != ULONG_MAX && b2 != ULONG_MAX &&
	    bf != ULONG_MAX && reach >= 3) {
		n = madoki_v60_xt_populate(zone, b0, pageblock_nr_pages / 4);
		n1 = madoki_v60_xt_populate(zone, b1, pageblock_nr_pages / 4);
		if (madoki_v61_ct_free_block(zone, b2))
			u = madoki_v61_ct_take(zone, b2, 0, GFP_KERNEL);
		uf = madoki_v61_ct_take(zone, bf, 0, GFP_KERNEL);
		if (!uf && madoki_v61_ct_free_block(zone, bf))
			uf = madoki_v61_ct_take(zone, bf, 0, GFP_KERNEL);
	}
	pre = u && uf && n && n1 &&
	      !pageblock_unmovable_content(zone, b0) &&
	      !pageblock_unmovable_content(zone, b1) &&
	      pageblock_unmovable_content(zone, b2) == 1;
	for (j = 3; pre && j < reach; j++) {
		blk = madoki_v61_ct_block(zone, &w, j);
		if (blk != ULONG_MAX && pageblock_unmovable_content(zone, blk))
			pre = false;	/* someone else's page further out */
	}
	if (!cover || reach < 3) {
		madoki_v61_ct_say("C3: cover is %d and near_reach %u (it needs cover and a reach of 3): skipped",
				  cover, reach);
		ct.skip++;
	} else if (pre) {
		x0 = w.xn;
		ok = madoki_v60_xt_thaw(madoki_v54_in_window(page_to_pfn(u)),
					5000);
		/* a few more ticks: nothing reaches the far page */
		madoki_v60_xt_thaw(madoki_v54_in_window(page_to_pfn(uf)), 1000);
		pre = madoki_v61_ct_record(zone, x0, MADOKI_V60_X_COVER, &rec);
		madoki_v60_xt_win(zone, &w1);
		m0 = 0;
		if (pre) {
			unsigned long lo, hi;

			madoki_v60_xt_range(&rec, &lo, &hi);
			m0 = madoki_v60_xt_movable(lo, hi);
		}
		ok = ok && pre && rec.blocks == 3 && rec.edge == w.edge &&
		     rec.movable > 0 && m0 <= rec.blocked &&
		     !madoki_v54_in_window(page_to_pfn(uf));
		madoki_v61_ct_say("C3 cover: edge=%lu movable_placed=%lu+%lu unmovable_page=%lu (2 blocks out) far_page=%lu (%u blocks out) | window=[%lu,%lu)->[%lu,%lu) record=%d blocks=%u movable=%u migrated=%u blocked=%u left=%lu page_inside=%d far_page_inside=%d => %s",
				  w.edge, n, n1, page_to_pfn(u),
				  page_to_pfn(uf), reach + 4, w.ws, w.we, w1.ws,
				  w1.we, pre, pre ? rec.blocks : 0,
				  pre ? rec.movable : 0, pre ? rec.migrated : 0,
				  pre ? rec.blocked : 0, m0,
				  madoki_v54_in_window(page_to_pfn(u)),
				  madoki_v54_in_window(page_to_pfn(uf)),
				  ok ? "PASS" : "FAIL");
		madoki_v61_ct_verdict(ok);
	} else {
		madoki_v61_ct_say("C3: set-up failed (blocks %lu %lu %lu far %lu, placed %lu+%lu, pages %d %d), skipped",
				  b0, b1, b2, bf, n, n1, !!u, !!uf);
		ct.skip++;
	}
	if (uf)
		madoki_v60_xt_put(uf);

	/*
	 * C4 (point 4): a window block with movable pages and one unmovable
	 * page loses the unmovable page.  The worker must move the movable
	 * pages out (purify, which reaches the block within one pass over
	 * the window: MADOKI_V54_PURIFY_BLOCKS blocks a tick); the block
	 * stays in the window.  Its pages are free Ki space again, which Ki
	 * may have handed out by the time the test looks (a debug guest takes
	 * some 200 pages a second), so the free count is reported, not
	 * required.
	 */
	wblk = madoki_v61_ct_free_window_block(b1);
	n = wblk != ULONG_MAX ?
	    madoki_v60_xt_populate(zone, wblk, pageblock_nr_pages / 4) : 0;
	pfn = wblk + pageblock_nr_pages - 64;
	if (n && !madoki_v60_xt_contig(pfn, 1)) {
		m0 = madoki_v60_movable(wblk, NULL);
		t0 = pageblock_unmovable_content(zone, wblk);
		pre = m0 && t0 == 1 && madoki_v54_in_window(wblk);
		madoki_v60_xt_uncontig(pfn, 1);
		t1 = pageblock_unmovable_content(zone, wblk);
		c0 = v54.purify_calls;
		madoki_v60_xt_win(zone, &w1);
		/* two passes of purify over the window, and a second of slack */
		j = 2 * DIV_ROUND_UP((w1.we - w1.ws) >> pageblock_order,
				     MADOKI_V54_PURIFY_BLOCKS) *
		    MADOKI_V54_TICK_MS + 1000;
		ms0 = jiffies_to_msecs(jiffies);
		ok = madoki_v60_xt_thaw(!madoki_v60_movable(wblk, NULL), j);
		ok = ok && pre && !t1 && v54.purify_calls > c0 &&
		     madoki_v54_in_window(wblk);
		madoki_v61_ct_say("C4 clean block: block=%lu movable_placed=%lu with the unmovable page: movable=%lu unmovable=%u | page freed: unmovable=%u | after the worker: movable=%lu free=%lu purify_calls+%lu in_window=%d waited_ms=%u of %lu => %s",
				  wblk, n, m0, t0, t1,
				  madoki_v60_movable(wblk, NULL),
				  madoki_v61_ct_blk_free(wblk),
				  v54.purify_calls - c0,
				  madoki_v54_in_window(wblk),
				  jiffies_to_msecs(jiffies) - ms0, j,
				  ok ? "PASS" : "FAIL");
		madoki_v61_ct_verdict(ok);
	} else {
		madoki_v61_ct_say("C4: set-up failed (free window block %lu, placed %lu), skipped",
				  wblk, n);
		ct.skip++;
	}

	/*
	 * C5 (F4): at a high free edge, a non-compound order-10 allocation
	 * ends in the edge block, which then holds only its tail pages (no
	 * reference count).  The shrinker must keep the block.  A worker tick
	 * that C4's thaw started may still run and extend the window past the
	 * page for a queued miss: that tick ends first, and if the window
	 * grows past the page all the same, the block is not at the edge and
	 * there is nothing to hold -- skipped, not failed.
	 */
	madoki_v60_xt_win(zone, &w);
	if (w.side == 0 && ord10 <= MAX_PAGE_ORDER) {
		msleep(2 * MADOKI_V54_TICK_MS);	/* a tick under way ends */
		madoki_v60_xt_drain(ord10);
		madoki_v60_xt_request(zone, GFP_KERNEL, ord10, &q);
		pre = q.page && madoki_v54_in_window(q.pfn) &&
		      q.pfn + (1UL << ord10) == READ_ONCE(v54.win_end);
		if (pre) {
			/* everything else the test holds becomes free Ki space */
			list_del(&q.page->lru);
			xt.nr_held--;
			madoki_v60_xt_put_all();
			madoki_v60_xt_hold(q.page, ord10);
			slack0 = READ_ONCE(madoki_v54_slack_high);
			age0 = READ_ONCE(madoki_v54_shrink_min_age_ms);
			WRITE_ONCE(madoki_v54_slack_high, 0);
			WRITE_ONCE(madoki_v54_shrink_min_age_ms, 0);
			h0 = v54.shrink_hold_table;
			madoki_v60_xt_thaw(READ_ONCE(v54.win_end) <
					   q.pfn + (1UL << ord10), 1500);
			WRITE_ONCE(madoki_v54_slack_high, slack0);
			WRITE_ONCE(madoki_v54_shrink_min_age_ms, age0);
			pfn = READ_ONCE(v54.win_end);
			if (pfn > q.pfn + (1UL << ord10) &&
			    v54.shrink_hold_table == h0) {
				madoki_v61_ct_say("C5: the window grew past the page meanwhile (win_end %lu -> %lu), the block was not at the edge: skipped",
						  q.pfn + (1UL << ord10), pfn);
				ct.skip++;
			} else {
				ok = pfn >= q.pfn + (1UL << ord10) &&
				     v54.shrink_hold_table > h0;
				madoki_v61_ct_say("C5 tail-only edge block: page=%lu..%lu edge_block=%lu marked=%u win_end=%lu shrink_hold_table+%lu => %s",
						  q.pfn, q.pfn + (1UL << ord10) - 1,
						  q.pfn + pageblock_nr_pages,
						  pageblock_unmovable_pages(zone,
							q.pfn + pageblock_nr_pages),
						  pfn, v54.shrink_hold_table - h0,
						  ok ? "PASS" : "FAIL");
				madoki_v61_ct_verdict(ok);
			}
		} else {
			madoki_v61_ct_say("C5: the order-10 page does not end at the edge (page %lu, win_end %lu), skipped",
					  q.page ? q.pfn : 0,
					  READ_ONCE(v54.win_end));
			ct.skip++;
		}
	} else {
		madoki_v61_ct_say("C5: the free edge is the low one: an allocation's tail-only block is never the edge block there (not applicable)");
		ct.skip++;
	}

	WRITE_ONCE(madoki_v54_worker_frozen, frozen0);
	madoki_v54_kick();
}

/*
 * C6 (point 4), first half: a free window block gets movable pages and the
 * worker stays frozen, so only compaction could move them.
 */
static void madoki_v61_ct_compact_setup(struct zone *zone)
{
	unsigned long n = 0;

	if (ct.c_set) {
		madoki_v61_ct_say("C6: already set up");
		return;
	}
	if (!READ_ONCE(madoki_v61_compact_skip)) {
		madoki_v61_ct_say("C6: compact_skip_window is 0: skipped");
		ct.skip++;
		return;
	}
	ct.c_frozen0 = READ_ONCE(madoki_v54_worker_frozen);
	WRITE_ONCE(madoki_v54_worker_frozen, true);
	msleep(2 * MADOKI_V54_TICK_MS);
	ct.c_blk = madoki_v61_ct_free_window_block(ULONG_MAX);
	if (ct.c_blk != ULONG_MAX)
		n = madoki_v60_xt_populate(zone, ct.c_blk,
					   pageblock_nr_pages / 4);
	ct.c_movable = n ? madoki_v60_movable(ct.c_blk, NULL) : 0;
	ct.c_refused = atomic_long_read(&v54.compact_source_refused);
	if (!ct.c_movable) {
		madoki_v61_ct_say("C6: set-up failed (free window block %lu, placed %lu), skipped",
				  ct.c_blk, n);
		ct.skip++;
		WRITE_ONCE(madoki_v54_worker_frozen, ct.c_frozen0);
		madoki_v54_kick();
		return;
	}
	ct.c_set = true;
	madoki_v61_ct_say("C6 set up: window=[%lu,%lu) block=%lu movable=%lu compact_source_refused=%ld; compact the zone now",
			  READ_ONCE(v54.win_start), READ_ONCE(v54.win_end),
			  ct.c_blk, ct.c_movable, ct.c_refused);
}

/* Second half: compaction must have skipped the block and left its pages. */
static void madoki_v61_ct_compact_check(struct zone *zone)
{
	unsigned long left;
	long refused;
	bool ok;

	if (!ct.c_set) {
		madoki_v61_ct_say("C6: not set up");
		return;
	}
	ct.c_set = false;
	left = madoki_v60_movable(ct.c_blk, NULL);
	refused = atomic_long_read(&v54.compact_source_refused) - ct.c_refused;
	ok = left == ct.c_movable && madoki_v54_in_window(ct.c_blk);
	if (ok && !refused) {
		madoki_v61_ct_say("C6 compaction: block=%lu movable=%lu->%lu, the migration scanner did not reach the window (compact_source_refused+0), skipped",
				  ct.c_blk, ct.c_movable, left);
		ct.skip++;
	} else {
		madoki_v61_ct_say("C6 compaction skips the window: block=%lu movable=%lu->%lu compact_source_refused+%ld => %s",
				  ct.c_blk, ct.c_movable, left, refused,
				  ok ? "PASS" : "FAIL");
		madoki_v61_ct_verdict(ok);
	}
	WRITE_ONCE(madoki_v54_worker_frozen, ct.c_frozen0);
	madoki_v54_kick();
}

static ssize_t madoki_v61_ct_write(struct file *file, const char __user *ubuf,
				   size_t len, loff_t *ppos)
{
	struct zone *zone = madoki_v54_managed_zone();
	char cmd[24];
	bool run;

	if (len >= sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, ubuf, len))
		return -EFAULT;
	cmd[len] = 0;
	strim(cmd);
	run = !strcmp(cmd, "run");
	if (!run && strcmp(cmd, "compact_setup") && strcmp(cmd, "compact_check"))
		return -EINVAL;
	if (!zone || !READ_ONCE(v54.active))
		return -ENODEV;
	mutex_lock(&madoki_v60_xt_mutex);
	if (!madoki_v61_ct_out)
		madoki_v61_ct_out = kvmalloc(MADOKI_V61_CT_BUF, GFP_KERNEL);
	if (run) {
		madoki_v61_ct_len = 0;
		ct.pass = ct.fail = ct.skip = 0;
		madoki_v61_ct_run(zone);
		madoki_v60_xt_put_all();
	} else if (!strcmp(cmd, "compact_setup")) {
		madoki_v61_ct_compact_setup(zone);
	} else {
		madoki_v61_ct_compact_check(zone);
	}
	if (run || !ct.c_set)
		madoki_v61_ct_say("cover_test result: %s pass=%d fail=%d skip=%d",
				  ct.fail ? "FAIL" : ct.pass ? "PASS" : "NONE",
				  ct.pass, ct.fail, ct.skip);
	mutex_unlock(&madoki_v60_xt_mutex);
	return len;
}

static int madoki_v61_ct_show(struct seq_file *m, void *v)
{
	mutex_lock(&madoki_v60_xt_mutex);
	if (madoki_v61_ct_out)
		seq_write(m, madoki_v61_ct_out, madoki_v61_ct_len);
	mutex_unlock(&madoki_v60_xt_mutex);
	return 0;
}

static int madoki_v61_ct_open(struct inode *inode, struct file *file)
{
	return single_open(file, madoki_v61_ct_show, NULL);
}

static const struct file_operations madoki_v61_ct_fops = {
	.owner = THIS_MODULE,
	.open = madoki_v61_ct_open,
	.read = seq_read,
	.write = madoki_v61_ct_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int __init madoki_v54_debugfs_init(void)
{
	struct dentry *d = debugfs_create_dir("madoki_v54", NULL);

	/* #58: what the legacy per-zone state costs (memblock, per node) */
	pr_info("madoki_v54: sizes struct_zone=%zu pglist_data=%zu madoki_zone=%zu\n",
		sizeof(struct zone), sizeof(pg_data_t),
		sizeof(struct madoki_zone));
	debugfs_create_file_unsafe("profile", 0600, d, NULL,
				   &madoki_v54_profile_fops);
	debugfs_create_file_unsafe("kick", 0200, d, NULL,
				   &madoki_v54_kick_fops);
	debugfs_create_file("stats", 0400, d, NULL, &madoki_v54_stats_fops);
	debugfs_create_file_unsafe("evac_probe", 0200, d, NULL,
				   &madoki_v54_evac_probe_fops);
	debugfs_create_file("verify", 0400, d, NULL, &madoki_v54_verify_fops);
	debugfs_create_file("extents", 0400, d, NULL, &madoki_v54_extents_fops);
	debugfs_create_file("ki", 0400, d, NULL, &madoki_v54_ki_fops);
	debugfs_create_file("ki_torture", 0600, d, NULL, &madoki_v54_tt_fops);
	debugfs_create_bool("ki_strict", 0600, d, &madoki_v54_ki_strict);
	debugfs_create_file("blocks", 0400, d, NULL, &madoki_v54_blocks_fops);
	debugfs_create_file("window_attr", 0400, d, NULL,
			    &madoki_v54_window_attr_fops);
	debugfs_create_u32("seed_pageblocks", 0600, d,
			   &madoki_v54_seed_pageblocks);
	debugfs_create_u32("evac_budget", 0600, d, &madoki_v54_evac_budget);
	debugfs_create_u32("slack_low", 0600, d, &madoki_v54_slack_low);
	debugfs_create_u32("slack_high", 0600, d, &madoki_v54_slack_high);
	debugfs_create_u32("max_pageblocks", 0600, d,
			   &madoki_v54_max_pageblocks);
	debugfs_create_bool("worker_frozen", 0600, d,
			    &madoki_v54_worker_frozen);
	debugfs_create_u32("oracle_every", 0600, d, &madoki_v54_oracle_every);
	debugfs_create_file("layout", 0400, d, NULL, &madoki_v54_layout_fops);
	debugfs_create_bool("grow_highatomic", 0600, d,
			    &madoki_v54_grow_highatomic);
	debugfs_create_bool("shrink_hysteresis", 0600, d,
			    &madoki_v54_shrink_hysteresis);
	debugfs_create_u32("shrink_min_age_ms", 0600, d,
			   &madoki_v54_shrink_min_age_ms);
	debugfs_create_u32("soft_refill_cap", 0600, d,
			   &madoki_v54_soft_refill_cap);
	debugfs_create_bool("worker_guard", 0600, d, &madoki_v54_worker_guard);
	debugfs_create_bool("ki_tiebreak", 0600, d, &madoki_v54_ki_tiebreak);
	debugfs_create_bool("soft_edge", 0600, d, &madoki_v54_soft_edge);
	debugfs_create_bool("seed_cluster", 0600, d, &madoki_v54_seed_cluster);
	debugfs_create_u32("seed_max", 0600, d, &madoki_v54_seed_max);
	/* #57 */
	debugfs_create_file("boot", 0600, d, NULL, &madoki_v57_boot_fops);
	debugfs_create_file("resize_log", 0400, d, NULL, &madoki_v57_rlog_fops);
	debugfs_create_bool("ki_timing", 0600, d, &madoki_v57_timing);
	debugfs_create_file("ki_tstat", 0600, d, NULL, &madoki_v57_tstat_fops);
	/* #58 */
	debugfs_create_bool("memavail_holdback", 0600, d, &madoki_v58_memavail);
	debugfs_create_bool("pack_anchor", 0600, d, &madoki_v58_pack_anchor);
	debugfs_create_bool("steer_reclaimable", 0600, d,
			    &madoki_v58_steer_reclaimable);
	debugfs_create_bool("highatomic_ki_first", 0600, d,
			    &madoki_v58_highatomic_ki_first);
	debugfs_create_u32("soft_open_mark", 0600, d,
			   &madoki_v58_soft_open_mark);
	debugfs_create_bool("oom_drain", 0600, d, &madoki_v58_oom_drain);
	debugfs_create_bool("grow_guard", 0600, d, &madoki_v58_grow_guard);
	debugfs_create_u32("reserve_cap", 0600, d, &madoki_v58_reserve_cap);
	debugfs_create_bool("bdev_movable", 0600, d, &madoki_v58_bdev_movable);
	debugfs_create_file("oom", 0400, d, NULL, &madoki_v58_oom_fops);
	debugfs_create_file("ticks", 0400, d, NULL, &madoki_v58_ticks_fops);
	/* #59 */
	debugfs_create_bool("anchor_hold", 0600, d, &madoki_v59_anchor_hold);
	debugfs_create_bool("oom_loan", 0600, d, &madoki_v59_oom_loan);
	/* #60 */
	debugfs_create_file("ext_log", 0400, d, NULL, &madoki_v60_xlog_fops);
	debugfs_create_file("ext_test", 0600, d, NULL, &madoki_v60_xt_fops);
	/* #61 */
	debugfs_create_u32("near_reach", 0600, d, &madoki_v61_near_reach);
	debugfs_create_u32("near_claim_reach", 0600, d,
			   &madoki_v61_near_claim_reach);
	debugfs_create_bool("cover", 0600, d, &madoki_v61_cover);
	debugfs_create_u32("cover_init_pct", 0600, d,
			   &madoki_v61_cover_init_pct);
	debugfs_create_bool("highatomic_reserve", 0600, d,
			    &madoki_v61_highatomic_reserve);
	debugfs_create_bool("compact_skip_window", 0600, d,
			    &madoki_v61_compact_skip);
	debugfs_create_u32("compact_skip_mixed_min_order", 0600, d,
			   &pageblock_hybrid_skip_min_order);
	debugfs_create_file("sidetable", 0400, d, NULL,
			    &madoki_v61_sidetable_fops);
	debugfs_create_file("cover_test", 0600, d, NULL, &madoki_v61_ct_fops);
	return 0;
}
late_initcall(madoki_v54_debugfs_init);

#endif /* CONFIG_MADOKI */
