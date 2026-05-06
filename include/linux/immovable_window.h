/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_IMMOVABLE_WINDOW_H
#define _LINUX_IMMOVABLE_WINDOW_H

#include <linux/init.h>
#include <linux/types.h>
#include <linux/spinlock_types.h>

/*
 * Forward declarations to avoid heavy include dependencies.
 */
struct zone;
struct page;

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
};

void __init zone_immobile_window_init(struct zone *zone);
void immobile_window_recalc(struct zone *zone);

#endif /* _LINUX_IMMOVABLE_WINDOW_H */
