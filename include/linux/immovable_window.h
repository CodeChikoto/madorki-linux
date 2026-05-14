/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_IMMOVABLE_WINDOW_H
#define _LINUX_IMMOVABLE_WINDOW_H

#include <linux/init.h>
#include <linux/rbtree_types.h>
#include <linux/types.h>
#include <linux/spinlock_types.h>

/*
 * Forward declarations to avoid heavy include dependencies.
 */
struct zone;
struct page;
struct immobile_window;

/*
 * For each pageblock, track how far a non-hybrid range can extend
 * to the left/right before hitting a pageblock currently tracked as
 * hybrid by the per-zone side table.
 *
 * Semantics:
 *   - left:  number of consecutive pageblocks to the left of this
 *            pageblock that are not currently tracked as hybrid.
 *   - right: number of consecutive pageblocks to the right of this
 *            pageblock that are not currently tracked as hybrid.
 *
 * If the pageblock itself is tracked as hybrid, both are typically 0.
 */
struct immobile_span {
	u32 left;
	u32 right;
};

#ifdef CONFIG_MADOKI
/*
 * Phase 1 keeps a single address-ordered interval tree keyed by start_pb.
 * nr_pageblocks is recorded for future allocation policy, but it is not the
 * rb-tree key. Best-fit lookup is intentionally not implemented yet; a later
 * phase may add subtree_max_len augmentation or a second size-ordered tree.
 */
struct madoki_interval {
	struct rb_node rb;
	/* Embedded red-black-tree node ordered by start_pb address. */
	u32 start_pb;
	/* First zone-relative pageblock index in this interval, inclusive. */
	u32 end_pb;
	/* Last zone-relative pageblock index in this interval, inclusive. */
	u32 nr_pageblocks;
	/* Interval length recorded for future policy, not as an rb-tree key. */
	unsigned long start_pfn;
	/* First PFN covered by this interval after clamping to zone bounds. */
	unsigned long end_pfn;
	/* PFN immediately after this interval after clamping to zone bounds. */
	unsigned long flags;
	/* Reserved for future interval attributes. */
};

struct madoki_zone {
	struct zone *zone;
	/* Zone owning this passive Madoki metadata. */
	struct immobile_window *window;
	/* Existing per-zone window state mirrored by Madoki metadata. */
	spinlock_t *lock;
	/* Alias of window->lock guarding the tree and cached window state. */
	struct rb_root interval_root;
	/* Root of the address-ordered interval tree keyed by start_pb. */
	u32 nr_intervals;
	/* Number of interval nodes currently linked into interval_root. */
	u32 max_interval_len;
	/* Largest interval currently known, in pageblocks. */
	u32 total_interval_pageblocks;
	/* Sum of nr_pageblocks across all interval nodes. */
	unsigned long zone_start_pfn;
	/* First PFN of the owning zone. */
	unsigned long zone_end_pfn;
	/* PFN immediately after the owning zone. */
	unsigned long base_pfn;
	/* Pageblock-aligned PFN used as the origin for pageblock indices. */
	u32 nr_pageblocks;
	/* Number of aligned pageblocks represented by this zone view. */
	u32 window_left_pb;
	/* Left boundary of the mirrored sliding window, inclusive. */
	u32 window_right_pb;
	/* Right boundary of the mirrored sliding window, inclusive. */
	bool window_empty;
	/* True when no mirrored sliding-window range is currently present. */
	bool initialized;
	/* True after this zone metadata has been initialized successfully. */
	unsigned long rebuild_seq;
	/* Debug generation incremented when metadata is reset or rebuilt. */
};
#endif

/*
 * Per-zone metadata for tracking the distribution of pageblocks whose
 * hybrid state is maintained by the generic side table.
 *
 * nr_pageblocks:
 *   Number of pageblocks spanned by this zone.
 *
 * left_boundary / right_boundary:
 *   Inclusive pageblock indices of the current sliding window.
 *   The window is empty when left_boundary > right_boundary.
 *
 * spans:
 *   Per-pageblock left/right span information.
 *
 * hybrid_bitmap:
 *   One bit per pageblock mirroring the maintained hybrid side-table state.
 *
 * lock:
 *   Protects spans[] and hybrid_bitmap.
 */
struct immobile_window {
	unsigned long nr_pageblocks;
	unsigned long left_boundary;
	unsigned long right_boundary;
	struct immobile_span *spans;
	unsigned long *hybrid_bitmap;
	bool dynamic;
	spinlock_t lock;
#ifdef CONFIG_MADOKI
	struct madoki_zone madoki;
	/* Passive interval-tracker metadata attached to this zone window. */
#endif
};

void __init zone_immobile_window_init(struct zone *zone);
void immobile_window_recalc(struct zone *zone);

#endif /* _LINUX_IMMOVABLE_WINDOW_H */
