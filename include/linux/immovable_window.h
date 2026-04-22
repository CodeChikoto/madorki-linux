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
 * For each pageblock, track how far a movable-only range can extend
 * to the left/right before hitting a pageblock classified as
 * MIGRATE_UNMOVABLE.
 *
 * Semantics:
 *   - left:  number of consecutive pageblocks to the left of this
 *            pageblock that do NOT contain unmovable pages.
 *   - right: number of consecutive pageblocks to the right of this
 *            pageblock that do NOT contain unmovable pages.
 *
 * If the pageblock itself is MIGRATE_UNMOVABLE, both are typically 0.
 */
struct immobile_span {
	u32 left;
	u32 right;
};

/*
 * Per-zone metadata for tracking distribution of pageblocks classified
 * as MIGRATE_UNMOVABLE.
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
 * unmovable_bitmap:
 *   One bit per pageblock. Bit == 1 means the pageblock migratetype is
 *   currently MIGRATE_UNMOVABLE.
 *
 * lock:
 *   Protects spans[] and unmovable_bitmap.
 */
struct immobile_window {
	unsigned long nr_pageblocks;
	unsigned long left_boundary;
	unsigned long right_boundary;
	struct immobile_span *spans;
	unsigned long *unmovable_bitmap;
	spinlock_t lock;
};

void __init zone_immobile_window_init(struct zone *zone);
void immobile_window_recalc(struct zone *zone);

#endif /* _LINUX_IMMOVABLE_WINDOW_H */
