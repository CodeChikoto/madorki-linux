/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_IMMOVABLE_WINDOW_H
#define _LINUX_IMMOVABLE_WINDOW_H

#include <linux/init.h>
#include <linux/gfp_types.h>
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

/*
 * Madoki keeps a single passive address-ordered interval tree keyed by
 * start_pb. The allocator must not consume interval_root in Phase 3C yet:
 * intervals_dirty only tracks passive metadata staleness while debug/proc
 * rebuilds validate correctness, dry-run lookup, dry-run placement, and
 * allocation observation. nr_pageblocks is recorded for future allocation
 * policy, but it is not the rb-tree key. Best-fit remains an O(n) dry-run
 * scan; a later phase may add subtree_max_len augmentation or a second
 * size-ordered tree.
 */
enum madoki_lookup_policy {
	MADOKI_LOOKUP_FIRST_FIT = 0,
	MADOKI_LOOKUP_BEST_FIT,
};

enum madoki_boundary_evac_direction {
	MADOKI_BOUNDARY_EVAC_DIR_NONE = 0,
	MADOKI_BOUNDARY_EVAC_DIR_LEFT,
	MADOKI_BOUNDARY_EVAC_DIR_RIGHT,
};

enum madoki_boundary_evac_result {
	MADOKI_BOUNDARY_EVAC_RES_NONE = 0,
	MADOKI_BOUNDARY_EVAC_RES_SKIP_CONTEXT,
	MADOKI_BOUNDARY_EVAC_RES_NO_CANDIDATE,
	MADOKI_BOUNDARY_EVAC_RES_REJECT_UNSAFE,
	MADOKI_BOUNDARY_EVAC_RES_REJECT_UNMOVABLE,
	MADOKI_BOUNDARY_EVAC_RES_REJECT_HYBRID,
	MADOKI_BOUNDARY_EVAC_RES_REJECT_SPECIAL,
	MADOKI_BOUNDARY_EVAC_RES_FAIL_NO_DESTINATION,
	MADOKI_BOUNDARY_EVAC_RES_FAIL_ISOLATE,
	MADOKI_BOUNDARY_EVAC_RES_FAIL_MIGRATE,
	MADOKI_BOUNDARY_EVAC_RES_SUCCESS_PARTIAL,
	MADOKI_BOUNDARY_EVAC_RES_SUCCESS_FULL,
};

struct madoki_candidate {
	bool found;
	/* True when a fitting interval snapshot was found. */
	u32 start_pb;
	/* First pageblock of the selected candidate interval, inclusive. */
	u32 end_pb;
	/* Last pageblock of the selected candidate interval, inclusive. */
	u32 nr_pageblocks;
	/* Length of the selected interval in pageblocks. */
	unsigned long start_pfn;
	/* First PFN of the candidate interval after zone-boundary clamping. */
	unsigned long end_pfn;
	/* Exclusive end PFN of the candidate interval after clamping. */
};

struct madoki_placement {
	bool found;
	/* True when a dry-run interval and placement subrange were found. */
	enum madoki_lookup_policy policy;
	/* Lookup policy used for this dry-run placement decision. */
	u32 need_pageblocks;
	/* Requested placement size in pageblocks. */
	u32 interval_start_pb;
	/* First pageblock of the selected candidate interval, inclusive. */
	u32 interval_end_pb;
	/* Last pageblock of the selected candidate interval, inclusive. */
	u32 interval_nr_pageblocks;
	/* Length of the selected candidate interval in pageblocks. */
	u32 alloc_start_pb;
	/* First pageblock of the simulated allocation, inclusive. */
	u32 alloc_end_pb;
	/* Last pageblock of the simulated allocation, inclusive. */
	u32 alloc_nr_pageblocks;
	/* Length of the simulated allocation in pageblocks. */
	unsigned long alloc_start_pfn;
	/* First PFN of the simulated allocation after zone-boundary clamping. */
	unsigned long alloc_end_pfn;
	/* Exclusive end PFN of the simulated allocation after clamping. */
	int reason;
	/* 0 on success, negative errno on failure for debug output only. */
};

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
	bool intervals_dirty;
	/* True when the passive interval metadata may be stale. */
	unsigned long rebuild_seq;
	/* Debug generation incremented when passive interval rebuild succeeds. */
	unsigned long interval_update_seq;
	/* Debug counter incremented whenever the tree is marked dirty. */
	unsigned long interval_rebuild_failures;
	/* Debug counter incremented when a passive interval rebuild fails. */
	unsigned long dryrun_requests;
	/* Number of allocation requests observed by dry-run logic. */
	unsigned long dryrun_unmovable_requests;
	/* Number of observed requests classified as unmovable candidates. */
	unsigned long dryrun_skipped_disabled;
	/* Requests skipped because dry-run observation was disabled. */
	unsigned long dryrun_skipped_unmanaged_zone;
	/* Requests skipped because the chosen zone was not Madoki-managed. */
	unsigned long dryrun_skipped_dirty;
	/* Requests skipped because interval metadata was stale. */
	unsigned long dryrun_skipped_order;
	/* Requests skipped because the order could not map cleanly to pageblocks. */
	unsigned long dryrun_found;
	/* Requests for which Madoki found a dry-run placement. */
	unsigned long dryrun_not_found;
	/* Requests for which Madoki found no dry-run placement. */
	unsigned long dryrun_errors;
	/* Requests that failed for reasons other than no placement. */
	unsigned long alloc_unmovable_attempts;
	/* Observed allocation requests with clear unmovable intent. */
	unsigned long pre_fallback_signal_set;
	/* Direct buddy unmovable requests carrying the 4B pre-fallback signal. */
	unsigned long pre_fallback_signal_seen_in_rmqueue_buddy;
	/* Direct buddy entries that received the 4B pre-fallback signal. */
	unsigned long pre_fallback_gate_disabled;
	/* Otherwise eligible 4B signals suppressed by the runtime gate. */
	unsigned long rmqueue_bulk_unmovable;
	/* PCP/bulk refill requests for unmovable allocation context. */
	unsigned long rmqueue_bulk_unmovable_pages;
	/* Base pages requested by unmovable PCP/bulk refill activity. */
	unsigned long rmqueue_bulk_unmovable_success;
	/* Unmovable PCP/bulk refill calls that obtained at least one page. */
	unsigned long alloc_unmovable_window_hits;
	/* Dry-run placements whose simulated range was inside the window. */
	unsigned long alloc_unmovable_extent_hits;
	/* Dry-run placements that found an addr_tree interval. */
	unsigned long alloc_unmovable_existing_hybrid_hits;
	/* Observed unmovable requests already associated with hybrid state. */
	unsigned long alloc_unmovable_safe_fallbacks;
	/* Placeholder for future safe fallback accounting; Phase 3C keeps zero. */
	unsigned long alloc_unmovable_offwindow_allowed;
	/* Placeholder for future off-window allowances; Phase 3C keeps zero. */
	unsigned long alloc_unmovable_offwindow_unexpected;
	/* Placeholder for unexpected off-window observations; Phase 3C keeps zero. */
	unsigned long bypass_movable;
	/* Observed movable allocations bypassed by Madoki dry-run logic. */
	unsigned long bypass_reclaimable;
	/* Observed reclaimable allocations bypassed by Madoki dry-run logic. */
	unsigned long bypass_dma_zone_skips;
	/* Observed requests skipped because the chosen zone was DMA. */
	unsigned long bypass_dma32_zone_skips;
	/* Observed requests skipped because the chosen zone was DMA32. */
	unsigned long bypass_cma_skips;
	/* Placeholder for CMA bypass accounting; Phase 3C keeps zero. */
	unsigned long bypass_isolate_skips;
	/* Placeholder for isolate bypass accounting; Phase 3C keeps zero. */
	unsigned long bypass_highatomic_skips;
	/* Placeholder for highatomic bypass accounting; Phase 3C keeps zero. */
	unsigned long tree_extent_insert;
	/* Number of addr_tree interval insertions during passive rebuilds. */
	unsigned long tree_extent_remove;
	/* Number of addr_tree interval removals during passive clears. */
	unsigned long tree_extent_split;
	/* Placeholder for future split accounting; Phase 3C keeps zero. */
	unsigned long tree_extent_merge;
	/* Placeholder for future merge accounting; Phase 3C keeps zero. */
	unsigned long tree_key_change_reinsert;
	/* Placeholder for future key-change accounting; Phase 3C keeps zero. */
	unsigned long tree_rb_check_failed;
	/* Number of debug rb-tree consistency checks that failed. */
	unsigned long window_resize_events;
	/* Number of effective window boundary changes observed by metadata. */
	unsigned long window_expand_attempts;
	/* Number of bounded window expansion attempts on real alloc paths. */
	unsigned long window_expand_success;
	/* Number of window expansions that updated the mirrored bounds. */
	unsigned long window_expand_fail_no_candidate;
	/* Expansion attempts that found no safe adjacent candidate block. */
	unsigned long window_expand_fail_unsafe;
	/* Expansion attempts rejected because the boundary path was unsafe. */
	unsigned long window_shrink_attempts;
	/* Number of opportunistic window shrink attempts. */
	unsigned long window_shrink_success;
	/* Number of shrink attempts that dropped at least one boundary block. */
	unsigned long window_shrink_fail_busy;
	/* Shrink attempts blocked by hybrid/unmovable boundary state. */
	unsigned long allocations_served_after_expand;
	/* Real unmovable allocations satisfied from newly expanded window area. */
	unsigned long safe_fallback_after_expand_fail;
	/* Real unmovable allocations that fell back after expansion failed. */
	unsigned long off_window_unmovable_violations;
	/* Current unmovable pageblocks outside the mirrored Madoki window. */
	unsigned long off_window_hybrid_violations;
	/* Current hybrid pageblocks outside the mirrored Madoki window. */
	unsigned long boundary_evac_attempt;
	/* Number of bounded boundary-evacuation attempts. */
	unsigned long boundary_evac_candidate_found;
	/* Attempts that selected a bounded boundary pageblock candidate. */
	unsigned long boundary_evac_candidate_reject_unsafe;
	/* Candidate scans rejected because the boundary path was unsafe. */
	unsigned long boundary_evac_candidate_reject_unmovable;
	/* Candidate scans rejected after finding non-migratable pages. */
	unsigned long boundary_evac_candidate_reject_hybrid;
	/* Candidate scans rejected because metadata reported hybrid state. */
	unsigned long boundary_evac_candidate_reject_special;
	/* Candidate scans rejected because the pageblock was allocator-special. */
	unsigned long boundary_evac_skip_not_needed;
	/* Buddy-path unmovable allocations that did not need boundary evacuation. */
	unsigned long boundary_evac_skip_context;
	/* Attempts skipped because the current allocation context could not sleep. */
	unsigned long boundary_evac_attempt_before_fallback;
	/* Attempts launched before the allocator would fall back off-window. */
	unsigned long boundary_evac_attempt_after_rmqueue_miss;
	/* Attempts launched only after the zone could not satisfy the request. */
	unsigned long boundary_evac_isolate_attempt;
	/* Attempts that reached bounded folio isolation. */
	unsigned long boundary_evac_pages_isolated;
	/* Base pages isolated from boundary candidates. */
	unsigned long boundary_evac_pages_migrated;
	/* Base pages migrated successfully out of boundary candidates. */
	unsigned long boundary_evac_pages_failed;
	/* Base pages left unmigrated on failed evacuation attempts. */
	unsigned long boundary_evac_fail_no_destination;
	/* Attempts that failed because no safe destination folio was found. */
	unsigned long boundary_evac_fail_isolate;
	/* Attempts that failed while isolating movable folios. */
	unsigned long boundary_evac_fail_migrate;
	/* Attempts that failed after isolation during migration. */
	unsigned long boundary_evac_success;
	/* Attempts that successfully expanded the window after evacuation. */
	unsigned long boundary_evac_success_partial;
	/* Successful attempts that freed only the needed boundary space. */
	unsigned long boundary_evac_success_full;
	/* Successful attempts that cleared the entire candidate pageblock. */
	unsigned long boundary_evac_putback;
	/* Base pages put back after an evacuation failure. */
	unsigned long boundary_evac_fallback;
	/* Attempts that returned to the original allocator path safely. */
	unsigned long boundary_evac_rescued_before_fallback;
	/* Before-fallback attempts that expanded the window for a retry. */
	unsigned long final_fallback_after_evac_fail;
	/* Off-window fallbacks taken after a boundary-evacuation attempt failed. */
	unsigned long allocations_served_after_evac;
	/* Real unmovable allocations satisfied from evacuated window area. */
	u32 last_expand_pageblocks;
	/* Number of pageblocks added by the last successful expansion. */
	u32 last_shrink_pageblocks;
	/* Number of pageblocks removed by the last successful shrink. */
	u32 last_boundary_evac_candidate_pb;
	/* Candidate pageblock index selected by the last evacuation attempt. */
	u32 last_boundary_evac_scanned_pageblocks;
	/* Number of pageblocks scanned during the last evacuation attempt. */
	u32 last_boundary_evac_added_pageblocks;
	/* Number of pageblocks added by the last evacuation-based expansion. */
	u32 last_boundary_evac_pages_isolated;
	/* Base pages isolated during the last evacuation attempt. */
	u32 last_boundary_evac_pages_migrated;
	/* Base pages migrated during the last evacuation attempt. */
	u32 last_boundary_evac_pages_failed;
	/* Base pages left unmigrated during the last evacuation attempt. */
	u32 last_evac_added_start_pb;
	/* First pageblock added by the last successful evacuation-based expansion. */
	u32 last_evac_added_end_pb;
	/* Last pageblock added by the last successful evacuation-based expansion. */
	enum madoki_boundary_evac_direction last_boundary_evac_direction;
	/* Direction chosen by the last evacuation attempt. */
	enum madoki_boundary_evac_result last_boundary_evac_result;
	/* Result code recorded by the last evacuation attempt. */
	bool last_evac_added_valid;
	/* True when last_evac_added_{start,end}_pb describe a valid range. */
	struct madoki_placement last_dryrun_placement;
	/* Last successful dry-run placement observed from a real alloc path. */
	unsigned int last_dryrun_order;
	/* Allocation order associated with last_dryrun_placement. */
	gfp_t last_dryrun_gfp;
	/* GFP mask associated with last_dryrun_placement. */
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
#ifdef CONFIG_MADOKI
	struct madoki_zone madoki;
	/* Passive interval-tracker metadata attached to this zone window. */
#endif
};

void __init zone_immobile_window_init(struct zone *zone);
void immobile_window_recalc(struct zone *zone);

#endif /* _LINUX_IMMOVABLE_WINDOW_H */
