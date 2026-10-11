// SPDX-License-Identifier: GPL-2.0
/*
 * Madoki #54-#56: window accounting, the Ki free list and window resizing.
 *
 * Included by mm/page_alloc.c after move_freepages_block().  Everything here
 * applies to the single Madoki-managed zone (node 0 ZONE_NORMAL) and is
 * inert until the profile is enabled through debugfs (madoki_v54/profile)
 * or by madoki_v54=on.
 *
 * Window.  [win_start, win_end) is a run of UNMOVABLE pageblocks; it only
 * changes under zone->lock, together with the Madoki mirror bounds.
 * Movable requests do not see its free pages in their watermark checks
 * (like free CMA pages for non-CMA requests).
 *
 * Ki (#56).  The window's free memory is not on the buddy free lists.  It
 * is a set of free extents -- maximal runs of free pages of any length,
 * possibly spanning pageblocks -- kept in two red-black trees:
 *  - the size tree, keyed by (len, start), is the free list unmovable
 *    requests allocate from: augmented with the largest naturally aligned
 *    order each subtree can supply, its leftmost node that fits order k is
 *    the best fit, found in O(log n).  The aligned 2^k block is carved out
 *    of that extent and the rest of the extent stays free;
 *  - the address tree, keyed by start, decides merging: a page freed inside
 *    the window joins the extent that ends right before it and the one
 *    that starts right after it.
 * Every free page of a (non-isolated) window block carries PageKi and lies
 * in exactly one extent, and no PageBuddy page lies in such a block.  Ki
 * pages still count in NR_FREE_PAGES and v54.nr_free.  Growing the window
 * moves the new block's buddy chunks into the trees; shrinking moves the
 * edge block's Ki pages back to the buddy lists; isolating a window block
 * (alloc_contig_range) moves its Ki pages to the MIGRATE_ISOLATE list and
 * unisolating moves them back.  Extents never touch, so there are at most
 * window_pages / 2 of them: the node pool is grown to that size before the
 * window grows, and a Ki operation never runs out of nodes.
 *
 * Resizing.  Unmovable misses first try a synchronous claim of a mostly
 * free neighbour pageblock; a worker otherwise grows the window into the
 * cheaper neighbour (fewest in-use movable pages, bounded by evac_budget)
 * and evacuates the movable pages it absorbed, shrinks edge pageblocks that
 * hold no unmovable pages, and evacuates movable impurities inside.
 *
 * #55 knobs (the #54 behaviour is grow_highatomic=0 shrink_hysteresis=0
 * soft_refill_cap=0 worker_guard=0 ki_tiebreak=0 soft_edge=0
 * evac_capacity=0 seed_cluster=0):
 *  - a free HIGHATOMIC reserve next to the window no longer walls it in;
 *  - pressure shrinking keeps the reserve and does not undo fresh growth;
 *  - a soft-open PCP refill takes at most soft_refill_cap window pages;
 *  - the worker's own migrations never land in the window;
 *  - ties in best fit go to the most occupied pageblock, soft-open movable
 *    pages go next to the releasable edge;
 *  - evacuation can stop once the window has enough free memory;
 *  - madoki_v54=on enables the profile at core_initcall and the seed covers
 *    the boot cluster of live unmovable pages.
 * #56 knob ki_strict (default 1): UNMOVABLE requests, and frees of pages in
 * UNMOVABLE blocks, of the managed zone bypass the per-cpu lists, so every
 * unmovable request is placed through the size tree and every window free
 * is merged through the address tree at once.  0 keeps the per-cpu lists
 * (their refills are still best fit).
 */

#ifdef CONFIG_MADOKI

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/kthread.h>
#include <linux/page_owner.h>
#include <linux/random.h>
#include <linux/rbtree_augmented.h>
#include <linux/seq_file.h>
#include <linux/workqueue.h>

#define MADOKI_V54_TICK_MS		200
#define MADOKI_V54_POOL_MIN		16384
#define MADOKI_V54_MAX_SHRINK_PER_TICK	8
#define MADOKI_V54_PURIFY_BLOCKS	4
#define MADOKI_V54_MAX_GROW_PER_TICK	64

struct madoki_v54_ext {
	struct rb_node addr_rb;
	struct rb_node size_rb;
	unsigned long start;
	unsigned long len;
	struct madoki_v54_ext *next_free;
	u8 fit;
	u8 sub_fit;
};

struct madoki_v54_pool_chunk {
	struct madoki_v54_pool_chunk *next;
	unsigned long nr;
	struct madoki_v54_ext nodes[];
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
	struct rb_root addr_root;
	struct rb_root size_root;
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
	atomic_long_t reclaimable_in_pages, compaction_target_refused;
	atomic_long_t movable_in_soft;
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
} v54 = { .max_fit = -1 };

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
static bool madoki_v54_evac_capacity;		/* arm E */
static bool madoki_v54_seed_cluster = true;
static u32 madoki_v54_seed_max = 64;
static bool madoki_v54_boot;			/* madoki_v54=on */
/* #56 */
static bool madoki_v54_ki_strict = true;	/* unmovable bypasses PCP */
static DEFINE_MUTEX(madoki_v54_profile_mutex);

#define MADOKI_V54_KICK_MISS		0
#define MADOKI_V54_KICK_PRESSURE	1
#define MADOKI_V54_KICK_QUEUED		2
#define MADOKI_V54_KICK_DRAIN		3

static bool madoki_v54_is_active(void)
{
	return READ_ONCE(v54.active);
}

/* True in the v54 worker: its migrations must not be served from the window. */
static bool madoki_v54_worker_context(void)
{
	return READ_ONCE(madoki_v54_worker_guard) && v54.wq && in_task() &&
	       current_work() == &v54.work.work;
}

/* Free window memory kept for unmovable demand even under pressure. */
static unsigned long madoki_v54_reserve(void)
{
	return ((unsigned long)READ_ONCE(madoki_v54_slack_low) <<
		pageblock_order) + READ_ONCE(v54.demand_peak);
}

/*
 * Soft isolation: once the outside drops below its low watermark, the
 * window's free memory above the reserve is usable by movable requests
 * (counted).  The window stays closed while the outside can cope.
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
	return outside < (long)low_wmark_pages(zone);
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
	RB_CLEAR_NODE(&x->addr_rb);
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

/* Only when inactive and Ki is empty: no hook can reach the pool. */
static void madoki_v54_pool_destroy(void)
{
	struct madoki_v54_pool_chunk *c, *next;

	for (c = v54.chunks; c; c = next) {
		next = c->next;
		kvfree(c);
	}
	v54.chunks = NULL;
	v54.free_nodes = NULL;
	v54.pool_total = v54.pool_free = v54.nr_ext = 0;
	v54.addr_root = RB_ROOT;
	v54.size_root = RB_ROOT;
	WRITE_ONCE(v54.max_fit, -1);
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
/* Ki trees                                                             */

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

static void madoki_v54_size_insert(struct madoki_v54_ext *x)
{
	struct rb_node **link = &v54.size_root.rb_node, *parent = NULL;

	x->fit = madoki_v54_fit(x->start, x->len);
	x->sub_fit = x->fit;
	while (*link) {
		struct madoki_v54_ext *p;

		parent = *link;
		p = rb_entry(parent, struct madoki_v54_ext, size_rb);
		if (p->sub_fit < x->fit)
			p->sub_fit = x->fit;
		if (x->len < p->len ||
		    (x->len == p->len && x->start < p->start))
			link = &parent->rb_left;
		else
			link = &parent->rb_right;
	}
	rb_link_node(&x->size_rb, parent, link);
	rb_insert_augmented(&x->size_rb, &v54.size_root, &madoki_v54_size_cb);
}

static void madoki_v54_size_erase(struct madoki_v54_ext *x)
{
	rb_erase_augmented(&x->size_rb, &v54.size_root, &madoki_v54_size_cb);
}

static void madoki_v54_addr_insert(struct madoki_v54_ext *x)
{
	struct rb_node **link = &v54.addr_root.rb_node, *parent = NULL;

	while (*link) {
		struct madoki_v54_ext *p;

		parent = *link;
		p = rb_entry(parent, struct madoki_v54_ext, addr_rb);
		link = x->start < p->start ? &parent->rb_left : &parent->rb_right;
	}
	rb_link_node(&x->addr_rb, parent, link);
	rb_insert_color(&x->addr_rb, &v54.addr_root);
}

/* Extent with the greatest start <= pfn. */
static struct madoki_v54_ext *madoki_v54_addr_floor(unsigned long pfn)
{
	struct rb_node *n = v54.addr_root.rb_node;
	struct madoki_v54_ext *best = NULL;

	while (n) {
		struct madoki_v54_ext *e = rb_entry(n, struct madoki_v54_ext,
						    addr_rb);

		if (e->start <= pfn) {
			best = e;
			n = n->rb_right;
		} else {
			n = n->rb_left;
		}
	}
	return best;
}

/* Publish the largest order Ki can supply (watermark checks read it). */
static void madoki_v54_ki_note_root(void)
{
	struct rb_node *r = v54.size_root.rb_node;

	WRITE_ONCE(v54.max_fit, r ? rb_entry(r, struct madoki_v54_ext,
					     size_rb)->sub_fit : -1);
	if (v54.nr_ext > v54.max_nr_ext)
		v54.max_nr_ext = v54.nr_ext;
}

/*
 * Add the free run [s, s+n) to the trees.  The address tree finds the
 * extent ending at s and the one starting at s+n; the run merges with
 * them, so extents stay maximal.  Returns -EEXIST if the run overlaps an
 * extent (a double free: nothing changes) or -ENOMEM if a new extent
 * needs a node and the pool is empty.
 */
static int madoki_v54_ki_tree_insert(unsigned long s, unsigned long n)
{
	struct madoki_v54_ext *l, *r = NULL, *x;
	struct rb_node *next;

	l = madoki_v54_addr_floor(s + n - 1);
	if (l && l->start + l->len > s) {
		v54.ki_inconsistent++;
		return -EEXIST;
	}
	if (l) {
		next = rb_next(&l->addr_rb);
		if (l->start + l->len != s)
			l = NULL;
	} else {
		next = rb_first(&v54.addr_root);
	}
	if (next) {
		r = rb_entry(next, struct madoki_v54_ext, addr_rb);
		if (r->start != s + n)
			r = NULL;
	}

	if (l && r) {
		madoki_v54_size_erase(l);
		madoki_v54_size_erase(r);
		rb_erase(&r->addr_rb, &v54.addr_root);
		l->len += n + r->len;
		madoki_v54_size_insert(l);
		madoki_v54_node_free(r);
		v54.ki_merge_both++;
	} else if (l) {
		madoki_v54_size_erase(l);
		l->len += n;
		madoki_v54_size_insert(l);
		v54.ki_merge_left++;
	} else if (r) {
		/* The address order is unchanged: no extent lies in [s, r). */
		madoki_v54_size_erase(r);
		r->start = s;
		r->len += n;
		madoki_v54_size_insert(r);
		v54.ki_merge_right++;
	} else {
		x = madoki_v54_node_alloc();
		if (!x) {
			v54.ki_node_short++;
			return -ENOMEM;
		}
		x->start = s;
		x->len = n;
		madoki_v54_addr_insert(x);
		madoki_v54_size_insert(x);
		v54.ki_new_ext++;
	}
	madoki_v54_ki_note_root();
	return 0;
}

/*
 * Remove the run [s, s+n), which must lie inside one extent.  Returns
 * -ENOENT if it does not (nothing changes) or -ENOMEM if splitting the
 * extent in two needs a node and the pool is empty.
 */
static int madoki_v54_ki_tree_remove(unsigned long s, unsigned long n)
{
	struct madoki_v54_ext *x = madoki_v54_addr_floor(s), *y = NULL;
	unsigned long end;

	if (!x || x->start + x->len < s + n) {
		v54.ki_inconsistent++;
		return -ENOENT;
	}
	end = x->start + x->len;
	if (x->start != s && end != s + n) {
		y = madoki_v54_node_alloc();
		if (!y) {
			v54.ki_node_short++;
			return -ENOMEM;
		}
	}
	madoki_v54_size_erase(x);
	if (x->start == s && end == s + n) {
		rb_erase(&x->addr_rb, &v54.addr_root);
		madoki_v54_node_free(x);
	} else if (x->start == s) {
		x->start = s + n;
		x->len = end - x->start;
		madoki_v54_size_insert(x);
	} else if (end == s + n) {
		x->len = s - x->start;
		madoki_v54_size_insert(x);
	} else {
		x->len = s - x->start;
		madoki_v54_size_insert(x);
		y->start = s + n;
		y->len = end - y->start;
		madoki_v54_addr_insert(y);
		madoki_v54_size_insert(y);
	}
	madoki_v54_ki_note_root();
	return 0;
}

/* Best fit: smallest extent that can supply an aligned 2^order block. */
static struct madoki_v54_ext *madoki_v54_ki_best(unsigned int order)
{
	struct rb_node *n = v54.size_root.rb_node;

	if (!n || rb_entry(n, struct madoki_v54_ext, size_rb)->sub_fit < order)
		return NULL;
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

static void madoki_v54_ki_mark(unsigned long pfn, unsigned long nr, bool set)
{
	unsigned long i;

	for (i = 0; i < nr; i++) {
		struct page *page = pfn_to_page(pfn + i);

		if (set)
			__SetPageKi(page);
		else
			__ClearPageKi(page);
	}
}

/* The free (unmarked) range [pfn, pfn + nr) enters Ki. */
static int madoki_v54_ki_put_range(struct zone *zone, unsigned long pfn,
				   unsigned long nr)
{
	int ret = madoki_v54_ki_tree_insert(pfn, nr);

	if (ret)
		return ret;
	madoki_v54_ki_mark(pfn, nr, true);
	madoki_v54_ki_account(zone, pfn, nr, true);
	return 0;
}

/* [pfn, pfn + nr), inside one extent, leaves Ki (unmarked, uncounted). */
static int madoki_v54_ki_cut(struct zone *zone, unsigned long pfn,
			     unsigned long nr)
{
	int ret = madoki_v54_ki_tree_remove(pfn, nr);

	if (ret)
		return ret;
	madoki_v54_ki_mark(pfn, nr, false);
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
	struct madoki_v54_ext *x = madoki_v54_addr_floor(s);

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

		x = madoki_v54_addr_floor(e - 1);
		if (!x || x->start + x->len <= s)
			break;
		a = max(x->start, s);
		b = min(x->start + x->len, e);
		if (madoki_v54_ki_cut(zone, a, b - a))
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
 * buddy lists (no buddy pairing inside the window: the address tree
 * merges it with the free runs on either side).  Returns true when Ki took
 * the pages.  An isolated block keeps buddy semantics.
 */
static bool madoki_v54_ki_free(struct zone *zone, struct page *page,
			       unsigned long pfn, unsigned int order,
			       int migratetype, fpi_t fpi_flags)
{
	unsigned long nr = 1UL << order, end = pfn + nr, p;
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
	ret = madoki_v54_ki_put_range(zone, pfn, nr);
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
	v54.stray_buddy++;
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
/* Block walks and window bounds                                         */

static bool madoki_v54_block_ok(struct zone *zone, unsigned long start)
{
	unsigned long first = ALIGN(zone->zone_start_pfn, pageblock_nr_pages);
	unsigned long last = ALIGN_DOWN(zone_end_pfn(zone), pageblock_nr_pages);

	return start >= first && start + pageblock_nr_pages <= last &&
	       pfn_to_online_page(start) &&
	       pfn_to_online_page(start + pageblock_nr_pages - 1);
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

/* Free non-isolated pages (buddy or Ki) in one block, under zone->lock. */
static unsigned long madoki_v54_block_free_locked(unsigned long start)
{
	unsigned long pfn = start, end = start + pageblock_nr_pages, nr;

	if (is_migrate_isolate(get_pfnblock_migratetype(pfn_to_page(start),
							 start)))
		return 0;
	nr = madoki_v54_free_from_left(start);
	pfn += nr;
	while (pfn < end) {
		struct page *page = pfn_to_page(pfn);

		if (PageKi(page)) {
			nr++;
			pfn++;
		} else if (PageBuddy(page)) {
			unsigned long n = 1UL << buddy_order(page);

			nr += min(n, end - pfn);
			pfn += n;
		} else {
			pfn++;
		}
	}
	return nr;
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
 * the node pool covers the grown window.
 */
static void madoki_v54_grow_locked(struct zone *zone, unsigned long start)
{
	unsigned long end = start + pageblock_nr_pages;
	bool empty = v54.win_start >= v54.win_end;

	madoki_v54_split_straddler_locked(zone, start);
	madoki_v54_split_straddler_locked(zone, end);
	madoki_v54_retype_locked(zone, start, MIGRATE_UNMOVABLE);
	if (empty) {
		WRITE_ONCE(v54.win_start, start);
		WRITE_ONCE(v54.win_end, end);
		v54.grown_at[0] = v54.grown_at[1] = jiffies;
	} else {
		int side = start == v54.win_end ? 0 : 1;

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
	v54.gen++;
	madoki_v54_mirror_store_locked(zone);
}

/*
 * Remove the edge pageblock at @start: its Ki pages go back to the buddy
 * lists.  The block returns to the movable side, or keeps its type while
 * the profile is being disabled.  An edge never cuts an extent in two, so
 * this needs no node.  An isolated block (only while disabling) has no Ki
 * pages and stays with its isolation owner.
 */
static void madoki_v54_release_locked(struct zone *zone, unsigned long start,
				      bool disabling)
{
	unsigned long end = start + pageblock_nr_pages;
	struct page *page = pfn_to_page(start);
	bool isolated = is_migrate_isolate(get_pfnblock_migratetype(page, start));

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
	if (!isolated) {
		if (!disabling)
			madoki_v54_retype_locked(zone, start, MIGRATE_MOVABLE);
		madoki_v54_ki_eject_range(zone, start, end,
					  get_pfnblock_migratetype(page, start));
	}
	v54.gen++;
	madoki_v54_mirror_store_locked(zone);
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
 * smallest one that can supply an aligned 2^order block, lowest start on
 * ties, compared with the augmented-tree answer.  zone->lock held.
 */
static void madoki_v54_oracle_check(unsigned int order)
{
	struct madoki_v54_ext *tree = madoki_v54_ki_best(order), *best = NULL;
	struct rb_node *n;

	for (n = rb_first(&v54.addr_root); n; n = rb_next(n)) {
		struct madoki_v54_ext *e = rb_entry(n, struct madoki_v54_ext,
						    addr_rb);

		if (madoki_v54_fit(e->start, e->len) < order)
			continue;
		if (!best || e->len < best->len ||
		    (e->len == best->len && e->start < best->start))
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
 * Bounded walk of the address tree inward from that edge.
 */
static struct madoki_v54_ext *madoki_v54_ki_pick_soft(unsigned int order)
{
	struct rb_node *n = READ_ONCE(v54.soft_right) ?
			    rb_last(&v54.addr_root) : rb_first(&v54.addr_root);
	int steps;

	for (steps = 0; n && steps < 32; steps++) {
		struct madoki_v54_ext *e = rb_entry(n, struct madoki_v54_ext,
						    addr_rb);

		if (e->fit >= order) {
			v54.soft_edge_pick++;
			return e;
		}
		n = READ_ONCE(v54.soft_right) ? rb_prev(n) : rb_next(n);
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

	if (every && !(++v54.oracle_tick % every))
		madoki_v54_oracle_check(order);
	e = madoki_v54_ki_pick(order, soft);
	if (!e)
		return NULL;
	s = e->start;
	end = s + e->len;
	if (soft && READ_ONCE(v54.soft_right))
		pos = ALIGN_DOWN(end - sz, sz);
	else if (soft || IS_ALIGNED(s, sz))
		pos = ALIGN(s, sz);
	else if (IS_ALIGNED(end, sz))
		pos = end - sz;
	else
		pos = ALIGN(s, sz);
	if (madoki_v54_ki_cut(zone, pos, sz))
		return NULL;
	v54.ki_take_ops++;
	v54.ki_take_pages += sz;
	if (pos == s || pos + sz == end)
		v54.ki_take_end++;
	else
		v54.ki_take_split++;
	return pfn_to_page(pos);
}

/* Grow into a neighbour that is at least a quarter free; zone->lock held. */
static bool madoki_v54_sync_grow_locked(struct zone *zone)
{
	unsigned long cand[2], best = 0, best_free = 0;
	int i, mt;

	if (madoki_v54_window_blocks() >= madoki_v54_max_pageblocks ||
	    READ_ONCE(v54.disabling))
		return false;
	if (!madoki_v54_pool_covers(madoki_v54_window_blocks() + 1)) {
		v54.expand_reject_pool++;
		return false;
	}
	cand[0] = v54.win_end;
	cand[1] = v54.win_start - pageblock_nr_pages;
	for (i = 0; i < 2; i++) {
		unsigned long nr;

		if (i == 1 && v54.win_start < pageblock_nr_pages)
			continue;
		if (!madoki_v54_block_ok(zone, cand[i]))
			continue;
		mt = get_pfnblock_migratetype(pfn_to_page(cand[i]), cand[i]);
		if (!madoki_v54_grow_type_ok(mt)) {
			madoki_v54_note_reject_mt(mt);
			continue;
		}
		nr = madoki_v54_block_free_locked(cand[i]);
		if (nr >= pageblock_nr_pages / 4 && nr > best_free) {
			best = cand[i];
			best_free = nr;
		}
	}
	if (!best_free)
		return false;
	madoki_v54_grow_locked(zone, best);
	v54.expand_sync++;
	/* PCP lists may still hold the block's pages: drain from the worker */
	set_bit(MADOKI_V54_KICK_DRAIN, &v54.kick);
	return true;
}

/*
 * First choice for UNMOVABLE requests in the managed zone: best fit from
 * the size tree, then a synchronous claim of a mostly free neighbour.  A
 * miss asks the worker to grow the window and falls back to the Linux
 * path (the buddy lists outside the window).
 */
static struct page *madoki_v54_rmqueue_unmovable(struct zone *zone,
						 unsigned int order)
{
	struct page *page;

	if (!madoki_v54_tracking(zone) || order > MAX_PAGE_ORDER)
		return NULL;
	page = madoki_v54_ki_take(zone, order, false);
	if (!page && madoki_v54_sync_grow_locked(zone))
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
				      bool from_pcp)
{
	unsigned long nr = 1UL << order;
	bool inside;

	if (!READ_ONCE(v54.active) || !page)
		return;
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
	if (migratetype == MIGRATE_UNMOVABLE) {
		atomic_long_add(nr, inside ? &v54.unmov_in_pages :
					     &v54.unmov_out_pages);
	} else if (inside && migratetype == MIGRATE_RECLAIMABLE) {
		atomic_long_add(nr, &v54.reclaimable_in_pages);
	} else if (inside) {
		if (fix1 && fix1->oom_rescue) {
			atomic_long_add(nr, &v54.movable_in_loan);
		} else if (fix1 && fix1->v54_soft) {
			atomic_long_add(nr, &v54.movable_in_soft);
			atomic_long_add(nr, from_pcp ? &v54.movable_in_soft_pcp :
						       &v54.movable_in_soft_buddy);
		} else if (fix1 && fix1->emergency_bypass)
			atomic_long_add(nr, &v54.movable_in_emergency);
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

/* Unmovable compaction must not capture a page outside the window. */
static bool madoki_v54_refuse_capture(struct zone *zone, int migratetype)
{
	if (!madoki_v54_tracking(zone) || migratetype != MIGRATE_UNMOVABLE)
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
	struct page *page;

	if (!READ_ONCE(v54.active) || ac->migratetype != MIGRATE_MOVABLE ||
	    order > PAGE_ALLOC_COSTLY_ORDER || !fix1 || !fix1->active ||
	    !fix1->strict || !READ_ONCE(v54.nr_free) ||
	    (v54.wq && current_work() == &v54.work.work))
		return NULL;
	fix1->oom_rescue = true;
	page = get_page_from_freelist(gfp_mask & ~__GFP_DIRECT_RECLAIM, order,
			(alloc_flags & ~ALLOC_WMARK_MASK) | ALLOC_WMARK_MIN |
			ALLOC_MADOKI, ac);
	if (page) {
		atomic_long_inc(&v54.loans);
		atomic_long_add(1UL << order, &v54.loan_pages);
	} else {
		fix1->oom_rescue = false;
		atomic_long_inc(&v54.loan_fail);
	}
	return page;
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
 * tree at once.
 */
static inline bool madoki_v54_pcp_bypass(struct zone *zone, int migratetype)
{
	return migratetype == MIGRATE_UNMOVABLE &&
	       READ_ONCE(madoki_v54_ki_strict) && madoki_v54_tracking(zone);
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
	if (!madoki_v54_tracking(zone) || !PageKi(page))
		return false;
	if (madoki_v54_ki_cut(zone, page_to_pfn(page), 1))
		return false;
	v54.ki_takeoff++;
	return true;
}

/* One line per managed zone in show_free_areas() (OOM reports, sysrq-m). */
void madoki_v54_show_ki(struct zone *zone)
{
	if (!madoki_v54_tracking(zone))
		return;
	printk("%s Ki: %lukB in %lu extents, max order %d, window %lu-%lu\n",
	       zone->name, READ_ONCE(v54.nr_free) << (PAGE_SHIFT - 10),
	       READ_ONCE(v54.nr_ext), READ_ONCE(v54.max_fit),
	       READ_ONCE(v54.win_start), READ_ONCE(v54.win_end));
}

/* ------------------------------------------------------------------ */
/* Worker                                                               */

static bool madoki_v54_pressure(struct zone *zone)
{
	long outside = zone_page_state(zone, NR_FREE_PAGES) -
		       (long)READ_ONCE(v54.nr_free);

	return outside < (long)high_wmark_pages(zone);
}

/*
 * Migrate the movable pages of [start, end) out of the window.  Targets
 * come from the normal movable path (never the window) without direct
 * reclaim: maintenance only uses memory that is already free.
 */
static int madoki_v54_migrate_range(struct zone *zone, unsigned long start,
				    unsigned long end, unsigned long stop_after,
				    unsigned long *migrated)
{
	struct compact_control cc = {
		.nr_migratepages = 0,
		.order = -1,
		.zone = zone,
		.mode = MIGRATE_SYNC,
		.ignore_skip_hint = true,
		.no_set_skip_hint = true,
		.gfp_mask = GFP_KERNEL | __GFP_NOWARN,
		.alloc_contig = true,
	};
	struct migration_target_control mtc = {
		.nid = zone_to_nid(zone),
		.gfp_mask = (GFP_HIGHUSER_MOVABLE & ~__GFP_DIRECT_RECLAIM) |
			    __GFP_NOWARN,
		.reason = MR_COMPACTION,
	};
	unsigned long pfn = start;
	unsigned int succeeded;
	int ret = 0, tries = 0;

	*migrated = 0;
	INIT_LIST_HEAD(&cc.migratepages);
	lru_cache_disable();
	while (pfn < end || !list_empty(&cc.migratepages)) {
		if (fatal_signal_pending(current)) {
			ret = -EINTR;
			break;
		}
		/* capacity mode: stop between 32-page batches, as compaction */
		if (stop_after && *migrated >= stop_after &&
		    list_empty(&cc.migratepages)) {
			ret = -EAGAIN;
			break;
		}
		if (list_empty(&cc.migratepages)) {
			cc.nr_migratepages = 0;
			ret = isolate_migratepages_range(&cc, pfn, end);
			if (ret && ret != -EAGAIN)
				break;
			pfn = cc.migrate_pfn;
			tries = 0;
		} else if (++tries == 3) {
			ret = -EBUSY;
			break;
		}
		succeeded = 0;
		ret = migrate_pages(&cc.migratepages, alloc_migration_target,
				    NULL, (unsigned long)&mtc, cc.mode,
				    MR_COMPACTION, &succeeded);
		*migrated += succeeded;
		if (ret == -ENOMEM)
			break;
	}
	lru_cache_enable();
	putback_movable_pages(&cc.migratepages);
	return ret;
}

/*
 * Evacuate one window block; the caller drains the per-cpu lists once for
 * all blocks it evacuated (migrated-out source pages are freed there
 * first).  Returns the pages migrated.
 */
static unsigned long madoki_v54_evacuate(struct zone *zone,
					 unsigned long start, unsigned long end,
					 unsigned long stop_after)
{
	unsigned long migrated;
	int ret;

	v54.evac_calls++;
	ret = madoki_v54_migrate_range(zone, start, end, stop_after,
				       &migrated);
	v54.migrated_pages += migrated;
	if (ret == -EAGAIN && stop_after) {
		v54.evac_stopped_early++;
		return migrated;
	}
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
		if (b.unmovable || READ_ONCE(v54.nr_free) < keep + b.free)
			continue;
		spin_lock_irqsave(&zone->lock, flags);
		madoki_v54_scan_block(edge[i], &b);
		if (v54.active && !b.unmovable &&
		    madoki_v54_window_blocks() > 1 &&
		    (edge[i] == v54.win_start ||
		     edge[i] + pageblock_nr_pages == v54.win_end) &&
		    !is_migrate_isolate(get_pfnblock_migratetype(
				pfn_to_page(edge[i]), edge[i]))) {
			madoki_v54_release_locked(zone, edge[i], false);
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

/*
 * Commit the cheaper neighbour block to the window.  The caller drains the
 * per-cpu lists and evacuates the committed blocks afterwards, once per
 * tick.  Returns the committed block (or ULONG_MAX) and its movable count.
 */
static unsigned long madoki_v54_try_grow(struct zone *zone, bool pressure,
					 unsigned long *movable)
{
	unsigned long cand[2], pick = 0, flags, gen;
	struct madoki_v54_blkscan b[2];
	bool found = false;
	int i, best = -1, mt;

	if (madoki_v54_window_blocks() >= madoki_v54_max_pageblocks) {
		v54.expand_reject_max++;
		return ULONG_MAX;
	}
	cand[0] = v54.win_end;
	cand[1] = v54.win_start >= pageblock_nr_pages ?
		v54.win_start - pageblock_nr_pages : 0;
	gen = v54.gen;
	for (i = 0; i < 2; i++) {
		if ((i == 1 && v54.win_start < pageblock_nr_pages) ||
		    !madoki_v54_block_ok(zone, cand[i])) {
			b[i].movable = ULONG_MAX;
			continue;
		}
		mt = get_pfnblock_migratetype(pfn_to_page(cand[i]), cand[i]);
		if (!madoki_v54_grow_type_ok(mt)) {
			v54.expand_reject_type++;
			madoki_v54_note_reject_mt(mt);
			b[i].movable = ULONG_MAX;
			continue;
		}
		madoki_v54_scan_block(cand[i], &b[i]);
		if (b[i].movable > (pressure ? 0 : madoki_v54_evac_budget)) {
			v54.expand_reject_cost++;
			b[i].movable = ULONG_MAX;
			continue;
		}
		if (best < 0 || b[i].movable < b[best].movable ||
		    (b[i].movable == b[best].movable && b[i].free > b[best].free))
			best = i;
	}
	if (best < 0)
		return ULONG_MAX;
	pick = cand[best];

	spin_lock_irqsave(&zone->lock, flags);
	if (!madoki_v54_pool_covers(madoki_v54_window_blocks() + 1)) {
		v54.expand_reject_pool++;
	} else if (v54.gen == gen && v54.active && !v54.disabling &&
		   (pick == v54.win_end ||
		    pick + pageblock_nr_pages == v54.win_start) &&
		   madoki_v54_grow_type_ok(get_pfnblock_migratetype(
				pfn_to_page(pick), pick))) {
		madoki_v54_grow_locked(zone, pick);
		found = true;
	}
	spin_unlock_irqrestore(&zone->lock, flags);
	if (!found)
		return ULONG_MAX;
	v54.expand_async++;
	*movable = b[best].movable;
	return pick;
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
		madoki_v54_evacuate(zone, start, start + pageblock_nr_pages, 0);
		madoki_v54_drain(zone);
		madoki_v54_scan_block(start, &after);
		v54.evac_pages_after += after.movable;
	}
}

/*
 * Every 25 ticks: free pages in outside pageblocks that hold live
 * unmovable pages (the holes an Illuminator-style "mixed first" policy
 * could fill), and the number of such blocks.  Lockless estimate.
 */
static void madoki_v54_outside_gauge(struct zone *zone)
{
	unsigned long pfn, holes = 0, blocks = 0;
	struct madoki_v54_blkscan b;

	if (++v54.outside_tick % 25)
		return;
	for (pfn = ALIGN(zone->zone_start_pfn, pageblock_nr_pages);
	     pfn + pageblock_nr_pages <= zone_end_pfn(zone);
	     pfn += pageblock_nr_pages) {
		if (madoki_v54_in_window(pfn) || !madoki_v54_block_ok(zone, pfn))
			continue;
		madoki_v54_scan_block(pfn, &b);
		if (b.unmovable) {
			blocks++;
			holes += b.free;
		}
		cond_resched();
	}
	WRITE_ONCE(v54.outside_polluted_free, holes);
	WRITE_ONCE(v54.outside_live_u_blocks, blocks);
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

static void madoki_v54_workfn(struct work_struct *work)
{
	struct zone *zone = v54.zone;
	unsigned long low, missed, delay = MADOKI_V54_TICK_MS;
	unsigned long grown[MADOKI_V54_MAX_GROW_PER_TICK];
	unsigned long grown_mov[MADOKI_V54_MAX_GROW_PER_TICK];
	unsigned long last_block;
	bool pressure, miss;
	int i, n_grown = 0;

	if (!READ_ONCE(v54.active) || READ_ONCE(v54.disabling))
		return;
	v54.worker_ticks++;
	madoki_v54_pool_maintain(zone);
	madoki_v54_check_mirror(zone);
	clear_bit(MADOKI_V54_KICK_QUEUED, &v54.kick);
	if (test_and_clear_bit(MADOKI_V54_KICK_DRAIN, &v54.kick))
		madoki_v54_drain(zone);
	if (READ_ONCE(madoki_v54_worker_frozen))
		goto rearm;

	pressure = madoki_v54_pressure(zone);
	if (pressure)
		v54.pressure_ticks++;
	clear_bit(MADOKI_V54_KICK_PRESSURE, &v54.kick);
	miss = test_and_clear_bit(MADOKI_V54_KICK_MISS, &v54.kick);

	/* soft pages go to the edge that is not pinned by the zone boundary */
	last_block = ALIGN_DOWN(zone_end_pfn(zone), pageblock_nr_pages);
	WRITE_ONCE(v54.soft_right, v54.win_end < last_block);
	WRITE_ONCE(v54.drain, READ_ONCE(v54.nr_free) >
		   ((unsigned long)madoki_v54_slack_high << pageblock_order) +
		   v54.demand_peak + pageblock_nr_pages);
	for (i = 0; i < MADOKI_V54_MAX_SHRINK_PER_TICK; i++)
		if (!madoki_v54_try_shrink(zone, pressure))
			break;
	/*
	 * Grow with demand: keep the static slack plus the recent unserved
	 * demand (EWMA over ticks) free inside the window.  Under pressure
	 * only actual misses justify growth.
	 */
	missed = atomic_long_xchg(&v54.miss_pages, 0);
	v54.demand_ewma = (3 * v54.demand_ewma + missed) / 4;
	v54.demand_peak = max(v54.demand_peak - v54.demand_peak / 64,
			      v54.demand_ewma + missed);
	low = ((unsigned long)madoki_v54_slack_low << pageblock_order) +
	      v54.demand_ewma + missed;
	if (pressure && !miss)
		low = 0;
	for (i = 0; i < MADOKI_V54_MAX_GROW_PER_TICK; i++) {
		unsigned long mov = 0, pick;

		if (READ_ONCE(v54.nr_free) >= low)
			break;
		pick = madoki_v54_try_grow(zone, pressure, &mov);
		if (pick == ULONG_MAX)
			break;
		grown[n_grown] = pick;
		grown_mov[n_grown++] = mov;
	}
	if (n_grown) {
		unsigned long need = 0, f = READ_ONCE(v54.nr_free);
		bool any = false;
		int k;

		/* commit all, drain once, evacuate, drain once */
		madoki_v54_drain(zone);
		if (READ_ONCE(madoki_v54_evac_capacity))
			need = f < low ? low - f : 0;
		for (k = 0; k < n_grown; k++) {
			struct madoki_v54_blkscan after;
			unsigned long stop = 0, done;

			if (!grown_mov[k])
				continue;
			if (READ_ONCE(madoki_v54_evac_capacity)) {
				if (!need) {
					/* enough free already: leave to purify */
					v54.evac_stopped_early++;
					v54.evac_pages_left += grown_mov[k];
					continue;
				}
				stop = need;
			}
			v54.evac_pages_before += grown_mov[k];
			done = madoki_v54_evacuate(zone, grown[k],
						   grown[k] + pageblock_nr_pages,
						   stop);
			any = true;
			need = need > done ? need - done : 0;
			madoki_v54_scan_block(grown[k], &after);
			v54.evac_pages_after += after.movable;
			if (stop)
				v54.evac_pages_left += after.movable;
		}
		if (any)
			madoki_v54_drain(zone);
	}
	if (i == MADOKI_V54_MAX_GROW_PER_TICK && READ_ONCE(v54.nr_free) < low)
		set_bit(MADOKI_V54_KICK_MISS, &v54.kick);	/* continue now */
	if (!pressure)
		madoki_v54_purify(zone);
	madoki_v54_outside_gauge(zone);
	/* Re-run at once only if growth succeeded but is still short. */
	if (n_grown > 0 && test_bit(MADOKI_V54_KICK_MISS, &v54.kick))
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

/* Seed: the pageblock with the most unmovable (non-reserved) content. */
static unsigned long madoki_v54_pick_seed(struct zone *zone)
{
	unsigned long pfn, best = 0, best_score = 0;
	struct madoki_v54_blkscan b;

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
					madoki_v54_grow_locked(zone, pfn);
				spin_unlock_irqrestore(&zone->lock, flags);
				v54.seed_cluster_blocks++;
				v54.expand_seed++;
			}
			grew = true;
		}
	}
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

static int madoki_v54_enable(void)
{
	struct zone *zone = madoki_v54_managed_zone();
	struct madoki_v54_pool_chunk *c;
	struct madoki_v54_blkscan b;
	struct madoki_v54_layout lay;
	unsigned long seed, flags, blk_base, blk_nr, nodes;
	u16 *blk_free;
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
	blk_base = ALIGN_DOWN(zone->zone_start_pfn, pageblock_nr_pages);
	blk_nr = DIV_ROUND_UP(zone_end_pfn(zone) - blk_base, pageblock_nr_pages);
	blk_free = kvcalloc(blk_nr, sizeof(u16), GFP_KERNEL);
	if (!blk_free) {
		kvfree(c);
		return -ENOMEM;
	}
	madoki_v54_set_legacy_gates(true);
	seed = madoki_v54_pick_seed(zone);
	if (seed == ULONG_MAX) {
		kvfree(c);
		kvfree(blk_free);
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
	WRITE_ONCE(v54.active, true);
	madoki_v54_grow_locked(zone, seed);
	v54.expand_seed++;
	spin_unlock_irqrestore(&zone->lock, flags);

	if (READ_ONCE(madoki_v54_seed_cluster))
		madoki_v54_grow_seed_cluster(zone);
	/* Extend the seed into cheap neighbours, up to seed_pageblocks. */
	for (n = madoki_v54_window_blocks(); n < madoki_v54_seed_pageblocks;
	     n++) {
		unsigned long cand[2], pick = ULONG_MAX, pick_mov = ULONG_MAX;
		int i;

		cand[0] = v54.win_end;
		cand[1] = v54.win_start - pageblock_nr_pages;
		for (i = 0; i < 2; i++) {
			if ((i == 1 && v54.win_start < pageblock_nr_pages) ||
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
			madoki_v54_grow_locked(zone, pick);
			v54.expand_seed++;
		}
		spin_unlock_irqrestore(&zone->lock, flags);
	}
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
	unsigned long flags;
	u16 *blk;

	if (!v54.active)
		return;
	WRITE_ONCE(v54.disabling, true);	/* no growth, no worker */
	cancel_delayed_work_sync(&v54.work);
	for (;;) {
		spin_lock_irqsave(&zone->lock, flags);
		if (v54.win_start >= v54.win_end)
			break;
		madoki_v54_release_locked(zone, v54.win_end - pageblock_nr_pages,
					  true);
		spin_unlock_irqrestore(&zone->lock, flags);
		cond_resched();
	}
	WRITE_ONCE(v54.active, false);
	WRITE_ONCE(v54.win_start, 0);
	WRITE_ONCE(v54.win_end, 0);
	madoki_v54_mirror_store_locked(zone);
	blk = v54.blk_free;
	v54.blk_free = NULL;
	spin_unlock_irqrestore(&zone->lock, flags);
	WARN_ON_ONCE(v54.nr_free || v54.nr_ext);
	WRITE_ONCE(v54.nr_free, 0);
	madoki_v54_set_legacy_gates(false);
	madoki_v54_pool_destroy();
	kvfree(blk);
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

/*
 * madoki_v54=on: enable at core_initcall, the earliest point with deferred
 * struct-page init finished (page_alloc_init_late), running workqueues and
 * vmalloc.  Allocations before it (memblock, slab bootstrap, percpu, SMP
 * bring-up) cannot be steered by a buddy-level policy.  Watermarks are set
 * at postcore, so soft-open stays closed until then.
 */
static int __init madoki_v54_setup(char *str)
{
	if (str && !strcmp(str, "on"))
		madoki_v54_boot = true;
	return 1;
}
__setup("madoki_v54=", madoki_v54_setup);

static int __init madoki_v54_boot_init(void)
{
	int ret;

	if (!madoki_v54_boot)
		return 0;
	mutex_lock(&madoki_v54_profile_mutex);
	ret = madoki_v54_enable();
	if (!ret)
		v54.boot_enabled = true;
	mutex_unlock(&madoki_v54_profile_mutex);
	pr_info("madoki_v54: boot enable ret=%d window=[%lu,%lu)\n", ret,
		v54.win_start, v54.win_end);
	return 0;
}
core_initcall(madoki_v54_boot_init);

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
		last = rb_last(&v54.size_root);
		if (last)
			largest = rb_entry(last, struct madoki_v54_ext,
					   size_rb)->len;
		if (v54.size_root.rb_node)
			max_fit = rb_entry(v54.size_root.rb_node,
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
	seq_printf(m, "knobs grow_highatomic=%d shrink_hysteresis=%d shrink_min_age_ms=%u soft_refill_cap=%u worker_guard=%d ki_tiebreak=%d soft_edge=%d evac_capacity=%d seed_cluster=%d seed_max=%u\n",
		   madoki_v54_grow_highatomic, madoki_v54_shrink_hysteresis,
		   madoki_v54_shrink_min_age_ms, madoki_v54_soft_refill_cap,
		   madoki_v54_worker_guard, madoki_v54_ki_tiebreak,
		   madoki_v54_soft_edge, madoki_v54_evac_capacity,
		   madoki_v54_seed_cluster, madoki_v54_seed_max);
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
	unsigned long buddy_free, nr_free_pages, unaccepted;
	long acct_diff;
	unsigned long ha_blocks, ha_reserved;
};

static u8 madoki_v54_sub_fit(struct rb_node *n)
{
	return n ? rb_entry(n, struct madoki_v54_ext, size_rb)->sub_fit : 0;
}

/*
 * Full consistency check of the Ki free list, under one hold of zone->lock:
 *  - address tree sorted, extents inside the window, never touching, made
 *    only of PageKi pages of non-isolated blocks;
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
	struct rb_node *n;
	int o, mt, tries;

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
	r->root_fit = v54.size_root.rb_node ?
		      madoki_v54_sub_fit(v54.size_root.rb_node) : -1;

	for (n = rb_first(&v54.addr_root); n; n = rb_next(n)) {
		e = rb_entry(n, struct madoki_v54_ext, addr_rb);
		r->addr_nodes++;
		r->sum += e->len;
		r->largest = max(r->largest, e->len);
		if (!e->len || (r->addr_nodes > 1 && e->start <= prev_end))
			r->bad_order++;		/* empty, overlapping or touching */
		if (e->start < r->start || e->start + e->len > r->end)
			r->bad_cover++;
		for (pfn = e->start; pfn < e->start + e->len; pfn++)
			if (!PageKi(pfn_to_page(pfn)))
				r->bad_page++;
		prev_end = e->start + e->len;
	}
	for (n = rb_first(&v54.size_root); n; n = rb_next(n)) {
		u8 want;

		e = rb_entry(n, struct madoki_v54_ext, size_rb);
		r->size_nodes++;
		if (prev && (prev->len > e->len ||
			     (prev->len == e->len && prev->start >= e->start)))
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
		  !r->errors && !r->acct_diff &&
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
	seq_printf(m, "acct nr_free_pages %lu buddy_free %lu ki_pages %lu unaccepted %lu diff %ld\n",
		   r->nr_free_pages, r->buddy_free, r->ki_pages, r->unaccepted,
		   r->acct_diff);
	seq_printf(m, "highatomic blocks %lu reserved_pages %lu\n",
		   r->ha_blocks, r->ha_reserved);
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
	struct rb_node *n;
	int i;

	if (!zone || !READ_ONCE(v54.active))
		return 0;
	spin_lock_irqsave(&zone->lock, flags);
	for (n = rb_first(&v54.addr_root); n; n = rb_next(n)) {
		struct madoki_v54_ext *e = rb_entry(n, struct madoki_v54_ext,
						    addr_rb);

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
	struct rb_node *n;

	if (!zone || !v54.active)
		return 0;
	spin_lock_irqsave(&zone->lock, flags);
	for (n = rb_first(&v54.addr_root); n && shown < 512;
	     n = rb_next(n), shown++) {
		struct madoki_v54_ext *e = rb_entry(n, struct madoki_v54_ext,
						    addr_rb);

		seq_printf(m, "%lu %lu %u\n", e->start, e->len, e->fit);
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
		pr_err("madoki_v54: ki_torture verify FAIL active=%d sum=%lu ki_pages=%lu nr_free=%lu order=%lu aug=%lu cover=%lu page=%lu type=%lu buddy=%lu iso=%lu stray=%lu straddle=%lu blk=%lu pool=%lu root=%lu errors=%lu acct=%ld\n",
		       r->active, r->sum, r->ki_pages, r->nr_free, r->bad_order,
		       r->bad_aug, r->bad_cover, r->bad_page, r->bad_type,
		       r->bad_buddy, r->isolate_ki, r->stray_ki, r->straddle,
		       r->bad_blk, r->bad_pool, r->bad_root, r->errors,
		       r->acct_diff);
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
			e = madoki_v54_addr_floor(pfn);
			if (!e && v54.addr_root.rb_node)
				e = rb_entry(rb_first(&v54.addr_root),
					     struct madoki_v54_ext, addr_rb);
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
	seq_printf(m, "result: %s\n",
		   atomic_long_read(&ki_tt.align_err) ||
		   atomic_long_read(&ki_tt.tag_err) ||
		   atomic_long_read(&ki_tt.verify_fail) ? "FAIL" : "PASS");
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

static int __init madoki_v54_debugfs_init(void)
{
	struct dentry *d = debugfs_create_dir("madoki_v54", NULL);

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
	debugfs_create_bool("evac_capacity", 0600, d,
			    &madoki_v54_evac_capacity);
	debugfs_create_bool("seed_cluster", 0600, d, &madoki_v54_seed_cluster);
	debugfs_create_u32("seed_max", 0600, d, &madoki_v54_seed_max);
	return 0;
}
late_initcall(madoki_v54_debugfs_init);

#endif /* CONFIG_MADOKI */
