/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_IMMOVABLE_WINDOW_H
#define _LINUX_IMMOVABLE_WINDOW_H

#include <linux/init.h>
#include <linux/gfp_types.h>
#include <linux/rbtree_types.h>
#include <linux/types.h>
#include <linux/spinlock_types.h>

#define MADOKI_BOUNDARY_PREPARE_ORDER_SLOTS 11
#define MADOKI_BOUNDARY_DRAIN_TRACE_SLOTS 8
#define MADOKI_BOUNDARY_RESIDUAL_CLASSES 16
#define MADOKI_BOUNDS_EVENT_SLOTS 64
#define MADOKI_BOUNDS_EVENT_SUMMARY_MAX_PAGEBLOCKS 64
/*
 * #58: the #51-#53 event logs below live in every struct zone of every
 * node (struct immobile_window); at their old sizes they took 12 MB per
 * zone, 60 MB of each node's memory (memblock, in ZONE_NORMAL).  Since #54
 * they only record legacy paths that are off, so they keep a few entries.
 * Every log wraps or drops on overflow and its reader walks 0..count.
 */
#define MADOKI_73AC_REAL_PATH_EVENT_SLOTS 64	/* was 4096 */
#define MADOKI_73AC_BESTFIT_EVENT_SLOTS 16	/* was 256 */
#define MADOKI_73AC_BESTFIT_CANDIDATE_SLOTS 16
#define MADOKI_FIX1_REQUEST_SUMMARY_SLOTS 32	/* was 128 */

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
 * allocation observation. Later Madoki phases may temporarily mark a tracked
 * interval unusable for conservative bulk-refill metadata hygiene; they must
 * not mutate rb-tree keys in place. nr_pageblocks is recorded for future
 * allocation policy, but it is not the rb-tree key. Best-fit remains an O(n)
 * dry-run scan; a later phase may add subtree_max_len augmentation or a
 * second size-ordered tree.
 */
enum madoki_lookup_policy {
	MADOKI_LOOKUP_FIRST_FIT = 0,
	MADOKI_LOOKUP_BEST_FIT,
};

enum madoki_73ac_real_path_class {
	MADOKI_73AC_PATH_PCP_EXISTING_FINAL_RETURN = 0,
	MADOKI_73AC_PATH_PCP_REFILL,
	MADOKI_73AC_PATH_BULK,
	MADOKI_73AC_PATH_DIRECT_BUDDY,
	MADOKI_73AC_PATH_FALLBACK_STEAL_RETRY,
	MADOKI_73AC_PATH_COUNT,
};

enum madoki_73ac_decision_origin {
	MADOKI_73AC_ORIGIN_NONE = 0,
	MADOKI_73AC_ORIGIN_NORMAL_ALLOCATOR,
	MADOKI_73AC_ORIGIN_SYNTHETIC_HELPER,
};

enum madoki_73ac_request_generator {
	MADOKI_73AC_GENERATOR_UNKNOWN = 0,
	MADOKI_73AC_GENERATOR_USER_WORKLOAD,
	MADOKI_73AC_GENERATOR_TEST_MODULE,
	MADOKI_73AC_GENERATOR_DEBUG_SETUP,
};

enum madoki_73ac_completion_status {
	MADOKI_73AC_COMPLETE_NONE = 0,
	MADOKI_73AC_COMPLETE_OUTSIDE_SUCCESS,
	MADOKI_73AC_COMPLETE_INSIDE_ERROR,
	MADOKI_73AC_COMPLETE_FAILED_CLEANLY,
};

enum madoki_73ac_bestfit_path {
	MADOKI_73AC_BESTFIT_DIRECT_PRE = 0,
	MADOKI_73AC_BESTFIT_PCP_REFILL,
	MADOKI_73AC_BESTFIT_FALLBACK,
};

struct madoki_73ac_real_path_event {
	u64 seq;
	u64 request_cookie;
	u32 cpu;
	u32 nid;
	u32 zone_idx;
	u32 path;
	u32 decision_origin;
	u32 request_generator;
	u32 order;
	u32 migratetype;
	u32 gfp_mask;
	u32 alloc_flags;
	u32 candidate_source_path;
	u32 retry_path;
	u32 final_handoff_path;
	u32 candidate_start_pb;
	u32 candidate_end_pb;
	u32 candidate_pageblock;
	u32 final_start_pb;
	u32 final_end_pb;
	u32 final_pageblock;
	u32 window_left_pb;
	u32 window_right_pb;
	u32 anchor_left_pb;
	u32 anchor_right_pb;
	unsigned long candidate_pfn;
	unsigned long final_pfn;
	unsigned long window_generation;
	unsigned long anchor_generation;
	unsigned long cache_epoch;
	unsigned long extent_index_generation;
	bool inside_candidate;
	bool blocked;
	bool final_inside;
	bool final_success;
	bool failed_cleanly;
	bool caller_handoff;
	bool synthetic;
	bool setup_active;
	bool debug_override_active;
};

struct madoki_73ac_bestfit_candidate {
	unsigned long pfn;
	u32 start_pb;
	u32 end_pb;
	u32 current_order;
	u32 class;
	unsigned long candidate_pages;
	unsigned long requested_pages;
	unsigned long waste_pages;
	unsigned long tie_pfn;
	unsigned long risk;
	bool eligible;
	bool selected;
};

struct madoki_73ac_bestfit_event {
	u64 seq;
	u64 request_cookie;
	u32 cpu;
	u32 nid;
	u32 zone_idx;
	u32 path;
	u32 request_generator;
	u32 order;
	u32 migratetype;
	u32 gfp_mask;
	u32 alloc_flags;
	u32 selection_source;
	u32 winner_index;
	u32 eligible_candidate_count;
	u32 recorded_candidate_count;
	u32 selected_start_pb;
	u32 selected_end_pb;
	u32 returned_start_pb;
	u32 returned_end_pb;
	u32 window_left_pb;
	u32 window_right_pb;
	unsigned long selected_pfn;
	unsigned long returned_pfn;
	unsigned long window_generation;
	unsigned long anchor_generation;
	unsigned long cache_epoch;
	unsigned long extent_index_generation;
	bool candidate_snapshot_truncated;
	bool candidate_snapshot_bad_generation;
	bool candidate_snapshot_summary_mismatch;
	bool pre_request_generation_unchanged;
	bool post_selection_generation_advance_expected;
	bool post_selection_generation_advance_attributed;
	bool post_selection_split_state_coherent;
	bool normal_fallback_used;
	bool returned_in_window;
	bool success;
	struct madoki_73ac_bestfit_candidate candidates[MADOKI_73AC_BESTFIT_CANDIDATE_SLOTS];
};

enum madoki_fix1_request_result {
	MADOKI_FIX1_RESULT_NONE = 0,
	MADOKI_FIX1_RESULT_OUTSIDE_SUCCESS,
	MADOKI_FIX1_RESULT_INSIDE_SUCCESS,
	MADOKI_FIX1_RESULT_CLEAN_FAILURE,
	MADOKI_FIX1_RESULT_EMERGENCY_BYPASS,
	MADOKI_FIX1_RESULT_OOM_RESCUE,
};

struct madoki_fix1_request_summary {
	u64 seq;
	u64 request_cookie;
	u64 start_ns;
	u64 end_ns;
	u64 latency_ns;
	unsigned long final_pfn;
	unsigned long outside_free_movable_estimate;
	unsigned long window_generation_start;
	unsigned long window_generation_end;
	u32 cpu;
	u32 pid;
	u32 nid;
	u32 zone_idx;
	u32 order;
	u32 migratetype;
	u32 gfp_mask;
	u32 alloc_flags;
	u32 result;
	u32 final_pageblock;
	u32 window_left_start;
	u32 window_right_start;
	u32 window_left_end;
	u32 window_right_end;
	u32 total_candidate_checks;
	u32 unique_candidate_pfns;
	u32 same_pfn_revisits;
	u32 max_same_pfn_revisit;
	u32 pcp_existing_checks;
	u32 pcp_refill_checks;
	u32 bulk_checks;
	u32 direct_checks;
	u32 fallback_checks;
	u32 retry_checks;
	u32 pcp_rotations;
	u32 pcp_drains;
	u32 pcp_refill_batches;
	u32 fallback_transitions;
	u32 detail_records;
	u32 detail_suppressed;
	u32 outside_candidate_failures;
	bool budget_exhausted;
	bool revisit_limit_exhausted;
	bool rejected_set_exhausted;
	bool drain_limit_exhausted;
	bool refill_limit_exhausted;
	bool fallback_limit_exhausted;
	bool outside_candidate_found;
	bool clean_allocation_failure;
	bool emergency_bypass;
	bool progress_shrink_requested;
	bool final_inside_window;
	bool latency_tripwire;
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

enum madoki_boundary_residual_class {
	MADOKI_BOUNDARY_RES_FREE = 0,
	MADOKI_BOUNDARY_RES_MOVABLE_LRU_BASE,
	MADOKI_BOUNDARY_RES_LRU_DIRTY_WRITEBACK,
	MADOKI_BOUNDARY_RES_NON_LRU,
	MADOKI_BOUNDARY_RES_COMPOUND,
	MADOKI_BOUNDARY_RES_THP,
	MADOKI_BOUNDARY_RES_HUGETLB,
	MADOKI_BOUNDARY_RES_UNEVICTABLE,
	MADOKI_BOUNDARY_RES_PINNED,
	MADOKI_BOUNDARY_RES_SLAB,
	MADOKI_BOUNDARY_RES_RESERVED,
	MADOKI_BOUNDARY_RES_OFFLINE,
	MADOKI_BOUNDARY_RES_HWPOISON,
	MADOKI_BOUNDARY_RES_ZONE_DEVICE,
	MADOKI_BOUNDARY_RES_ISOLATED,
	MADOKI_BOUNDARY_RES_UNKNOWN,
};

enum madoki_boundary_drain_reason {
	MADOKI_BOUNDARY_DRAIN_REASON_NONE = 0,
	MADOKI_BOUNDARY_DRAIN_REASON_EXACT_BUDDY,
	MADOKI_BOUNDARY_DRAIN_REASON_ORDER_MISMATCH,
	MADOKI_BOUNDARY_DRAIN_REASON_WRONG_MIGRATETYPE,
	MADOKI_BOUNDARY_DRAIN_REASON_RESIDUAL_UNSAFE,
	MADOKI_BOUNDARY_DRAIN_REASON_MIGRATION_FAILED,
	MADOKI_BOUNDARY_DRAIN_REASON_NO_TARGET,
	MADOKI_BOUNDARY_DRAIN_REASON_NOT_ELIGIBLE,
	MADOKI_BOUNDARY_DRAIN_REASON_NO_BOUNDARY,
	MADOKI_BOUNDARY_DRAIN_REASON_BUDGET_EXHAUSTED,
	MADOKI_BOUNDARY_DRAIN_REASON_NO_SOURCE,
};

enum madoki_expand_reject_reason {
	MADOKI_EXPAND_REJECT_NONE = 0,
	MADOKI_EXPAND_REJECT_NOT_BOUNDARY,
	MADOKI_EXPAND_REJECT_NOT_CLEAN,
	MADOKI_EXPAND_REJECT_SPECIAL_BLOCK,
	MADOKI_EXPAND_REJECT_ZONE_BOUNDARY,
};

enum madoki_boundary_side {
	MADOKI_BOUNDARY_SIDE_NONE = 0,
	MADOKI_BOUNDARY_SIDE_LEFT,
	MADOKI_BOUNDARY_SIDE_RIGHT,
};

enum madoki_bounds_change_reason {
	MADOKI_BOUNDS_REASON_NONE = 0,
	MADOKI_BOUNDS_REASON_INIT_ADOPTION,
	MADOKI_BOUNDS_REASON_ANCHOR_REBASE,
	MADOKI_BOUNDS_REASON_EXACT_EXPAND,
	MADOKI_BOUNDS_REASON_NORMAL_SHRINK,
	MADOKI_BOUNDS_REASON_RESET_DISABLE,
	MADOKI_BOUNDS_REASON_MANUAL_DEBUG,
	MADOKI_BOUNDS_REASON_ROLLBACK,
};

enum madoki_bounds_change_outcome {
	MADOKI_BOUNDS_OUTCOME_COMMITTED = 0,
	MADOKI_BOUNDS_OUTCOME_REFUSED,
	MADOKI_BOUNDS_OUTCOME_ROLLED_BACK,
	MADOKI_BOUNDS_OUTCOME_NO_CHANGE,
};

enum madoki_bounds_change_direction {
	MADOKI_BOUNDS_DIR_NONE = 0,
	MADOKI_BOUNDS_DIR_ENLARGE,
	MADOKI_BOUNDS_DIR_SHRINK,
	MADOKI_BOUNDS_DIR_RELOCATE,
	MADOKI_BOUNDS_DIR_RESET,
	MADOKI_BOUNDS_DIR_MIXED,
};

enum madoki_boundary_thp_action {
	MADOKI_BOUNDARY_THP_ACTION_NONE = 0,
	MADOKI_BOUNDARY_THP_ACTION_MIGRATE,
	MADOKI_BOUNDARY_THP_ACTION_SPLIT,
	MADOKI_BOUNDARY_THP_ACTION_REJECT,
};

enum madoki_boundary_thp_reject_reason {
	MADOKI_BOUNDARY_THP_REJECT_NONE = 0,
	MADOKI_BOUNDARY_THP_REJECT_NOT_FULL,
	MADOKI_BOUNDARY_THP_REJECT_PARTIAL,
	MADOKI_BOUNDARY_THP_REJECT_CROSS_BOUNDARY,
	MADOKI_BOUNDARY_THP_REJECT_DIRTY_WRITEBACK,
	MADOKI_BOUNDARY_THP_REJECT_PINNED,
	MADOKI_BOUNDARY_THP_REJECT_UNEVICTABLE,
	MADOKI_BOUNDARY_THP_REJECT_ISOLATED,
	MADOKI_BOUNDARY_THP_REJECT_UNSAFE,
	MADOKI_BOUNDARY_THP_REJECT_NO_TARGET,
	MADOKI_BOUNDARY_THP_REJECT_MIGRATION_FAILED,
	MADOKI_BOUNDARY_THP_REJECT_SPLIT_UNSUPPORTED,
};

enum madoki_boundary_state_machine_state {
	MADOKI_BOUNDARY_STATE_IDLE = 0,
	MADOKI_BOUNDARY_STATE_QUEUED,
	MADOKI_BOUNDARY_STATE_WORKER_ACTIVE,
	MADOKI_BOUNDARY_STATE_BOUNDARY_CLASSIFIED,
	MADOKI_BOUNDARY_STATE_SHRINK_REFUSED_PENDING_MIGRATION,
	MADOKI_BOUNDARY_STATE_MIGRATION_PLANNED,
	MADOKI_BOUNDARY_STATE_MIGRATION_ACTIVE,
	MADOKI_BOUNDARY_STATE_MIGRATION_DONE,
	MADOKI_BOUNDARY_STATE_BOUNDARY_RECLASSIFIED,
	MADOKI_BOUNDARY_STATE_SHRINK_ACTIVE,
	MADOKI_BOUNDARY_STATE_SHRINK_DONE,
	MADOKI_BOUNDARY_STATE_COMPLETED,
	MADOKI_BOUNDARY_STATE_ABORTED_EXPECTED_REFUSAL,
	MADOKI_BOUNDARY_STATE_FAILED_INTERNAL,
};

enum madoki_boundary_worker_event_type {
	MADOKI_BOUNDARY_WORKER_EVENT_NONE = 0,
	MADOKI_BOUNDARY_WORKER_EVENT_WORK_QUEUED,
	MADOKI_BOUNDARY_WORKER_EVENT_WORK_STARTED,
	MADOKI_BOUNDARY_WORKER_EVENT_CLASSIFY_BEGIN,
	MADOKI_BOUNDARY_WORKER_EVENT_CLASSIFY_DONE,
	MADOKI_BOUNDARY_WORKER_EVENT_DIRECT_SHRINK_REFUSED_PENDING_MIGRATION,
	MADOKI_BOUNDARY_WORKER_EVENT_GUARD_ACQUIRED,
	MADOKI_BOUNDARY_WORKER_EVENT_GUARD_RELEASED,
	MADOKI_BOUNDARY_WORKER_EVENT_MIGRATION_BEGIN,
	MADOKI_BOUNDARY_WORKER_EVENT_MIGRATION_DONE,
	MADOKI_BOUNDARY_WORKER_EVENT_RECLASSIFY_BEGIN,
	MADOKI_BOUNDARY_WORKER_EVENT_RECLASSIFY_DONE,
	MADOKI_BOUNDARY_WORKER_EVENT_REPOLLUTION_SEEN,
	MADOKI_BOUNDARY_WORKER_EVENT_RETRY_BACKOFF,
	MADOKI_BOUNDARY_WORKER_EVENT_SHRINK_BEGIN,
	MADOKI_BOUNDARY_WORKER_EVENT_SHRINK_DONE,
	MADOKI_BOUNDARY_WORKER_EVENT_EXPECTED_ABORT,
	MADOKI_BOUNDARY_WORKER_EVENT_INTERNAL_FAILURE,
	MADOKI_BOUNDARY_WORKER_EVENT_WORK_COMPLETED,
	MADOKI_BOUNDARY_WORKER_EVENT_CANDIDATE_DISCOVERY_BEGIN,
	MADOKI_BOUNDARY_WORKER_EVENT_CANDIDATE_DISCOVERY_DONE,
	MADOKI_BOUNDARY_WORKER_EVENT_CANDIDATE_RECORD_EMITTED,
	MADOKI_BOUNDARY_WORKER_EVENT_POLICY_SCORE_BEGIN,
	MADOKI_BOUNDARY_WORKER_EVENT_POLICY_SCORE_DONE,
	MADOKI_BOUNDARY_WORKER_EVENT_POLICY_SELECTED_CANDIDATE,
	MADOKI_BOUNDARY_WORKER_EVENT_POLICY_REFUSED_CANDIDATE,
	MADOKI_BOUNDARY_WORKER_EVENT_POLICY_STALE_CANDIDATE_REFUSED,
	MADOKI_BOUNDARY_WORKER_EVENT_POLICY_REDISCOVERY_BEGIN,
	MADOKI_BOUNDARY_WORKER_EVENT_POLICY_REDISCOVERY_DONE,
	MADOKI_BOUNDARY_WORKER_EVENT_RETRY_RECOVERY_BEGIN,
	MADOKI_BOUNDARY_WORKER_EVENT_RETRY_RECOVERY_SUCCESS,
	MADOKI_BOUNDARY_WORKER_EVENT_RETRY_RECOVERY_EXPECTED_REFUSAL,
	MADOKI_BOUNDARY_WORKER_EVENT_DESTLOG_ACCEPTED_PAGES,
	MADOKI_BOUNDARY_WORKER_EVENT_DESTLOG_ACCEPTED_PAGEBLOCKS,
};

enum madoki_boundary_worker_abort_stage {
	MADOKI_BOUNDARY_WORKER_ABORT_NONE = 0,
	MADOKI_BOUNDARY_WORKER_ABORT_AFTER_CLASSIFY,
	MADOKI_BOUNDARY_WORKER_ABORT_AFTER_MIGRATION,
	MADOKI_BOUNDARY_WORKER_ABORT_AFTER_RECLASSIFY,
	MADOKI_BOUNDARY_WORKER_ABORT_REPOLLUTE_AFTER_MIGRATION,
	MADOKI_BOUNDARY_WORKER_ABORT_WRONG_BOUNDARY,
};

enum madoki_policy_candidate_action {
	MADOKI_POLICY_CANDIDATE_NO_CANDIDATE = 0,
	MADOKI_POLICY_CANDIDATE_SHRINK_NOW,
	MADOKI_POLICY_CANDIDATE_MIGRATE_THEN_SHRINK,
	MADOKI_POLICY_CANDIDATE_REFUSE_METADATA,
	MADOKI_POLICY_CANDIDATE_REFUSE_CONSUMED_SUPPLY,
	MADOKI_POLICY_CANDIDATE_REFUSE_UNKNOWN,
	MADOKI_POLICY_CANDIDATE_REFUSE_IMMOVABLE,
	MADOKI_POLICY_CANDIDATE_REFUSE_LIVE_MOVABLE_PENDING_MIGRATION,
	MADOKI_POLICY_CANDIDATE_REFUSE_STALE_GENERATION,
	MADOKI_POLICY_CANDIDATE_REFUSE_UNCERTAIN,
};

enum madoki_policy_candidate_reason {
	MADOKI_POLICY_REASON_NONE = 0,
	MADOKI_POLICY_REASON_CURRENT_RIGHT,
	MADOKI_POLICY_REASON_PLANNING_BOUNDARY,
	MADOKI_POLICY_REASON_FREE_BOUNDARY,
	MADOKI_POLICY_REASON_MOVABLE_BOUNDARY,
	MADOKI_POLICY_REASON_METADATA,
	MADOKI_POLICY_REASON_CONSUMED_SUPPLY,
	MADOKI_POLICY_REASON_UNKNOWN,
	MADOKI_POLICY_REASON_IMMOVABLE,
	MADOKI_POLICY_REASON_UNCERTAIN,
	MADOKI_POLICY_REASON_STALE_GENERATION,
};

#define MADOKI_BOUNDARY_WORKER_EVENTLOG_SLOTS	64U	/* #58: was 32768 */
#define MADOKI_BOUNDARY_WORKER_CYCLE_SLOTS	64U	/* #58: was 1024 */
#define MADOKI_POLICY_CANDIDATE_SLOTS		512U

struct madoki_policy_candidate_record {
	u64 candidate_id;
	u64 discovery_run_id;
	unsigned long window_generation;
	u32 window_left;
	u32 window_right;
	u32 candidate_source_pb;
	bool candidate_source_is_current_right;
	bool candidate_extent_covered;
	bool candidate_planning_boundary;
	unsigned long candidate_class_free;
	unsigned long candidate_class_movable;
	unsigned long candidate_class_movable_pages;
	unsigned long candidate_class_immovable_pages;
	unsigned long candidate_class_unknown_pages;
	unsigned long candidate_class_metadata_pages;
	unsigned long candidate_class_consumed_supply_pages;
	u32 candidate_policy_action;
	long candidate_score;
	u32 candidate_reason;
};

struct madoki_boundary_worker_event {
	u64 run_id;
	u64 event_seq;
	u64 policy_candidate_id;
	u64 policy_discovery_run_id;
	u64 eventlog_epoch;
	unsigned long stamp;
	u32 state;
	u32 event_type;
	u32 old_left;
	u32 old_right;
	u32 source_pb;
	u32 current_right_pb;
	u32 new_left;
	u32 new_right;
	unsigned long window_generation;
	unsigned int retry_count;
	bool guard_active;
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
	unsigned long accepted_dest_count;
	unsigned long accepted_dest_pages;
	unsigned long accepted_dest_pbs_seen;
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
	u32 policy_action;
	long policy_score;
	int result;
};

struct madoki_boundary_worker_cycle_summary {
	u64 cycle_id;
	u64 run_id;
	u64 policy_candidate_id;
	u64 policy_discovery_run_id;
	u64 eventlog_epoch;
	u32 source_pb;
	u32 old_left;
	u32 old_right;
	u32 new_left;
	u32 new_right;
	unsigned long pages_attempted;
	unsigned long pages_succeeded;
	unsigned long pages_failed;
	unsigned long left_isolated;
	u32 dest_pb_min;
	u32 dest_pb_max;
	unsigned long dest_all_outside_window;
	unsigned long accepted_dest_count;
	unsigned long accepted_dest_pages;
	unsigned long accepted_dest_pbs_seen;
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
	bool eventlog_complete;
	bool destlog_complete;
	u32 policy_action;
	long policy_score;
	bool policy_from_current_window;
	bool policy_from_planning_boundary;
	unsigned long removed_no_coverage;
	unsigned long removed_no_metadata;
	unsigned long removed_no_live_movable;
	int result;
};

struct madoki_boundary_pending_exact {
	bool valid;
	bool unmovable_pressure;
	u64 attempt;
	u64 signal_id;
	u32 side;
	u32 pb;
	u32 window_left_pb;
	u32 window_right_pb;
	u32 requested_order;
	u32 buddy_order;
	int migratetype;
	unsigned long window_generation;
	unsigned long start_pfn;
	unsigned long end_pfn;
	unsigned long recorded_jiffies;
	unsigned long expires_jiffies;
	u32 source_class;
};

struct madoki_bounds_event {
	u64 transaction_id;
	u64 seq;
	unsigned long stamp;
	u32 nid;
	u32 zone_idx;
	u32 reason;
	u32 outcome;
	u32 direction;
	u32 old_left;
	u32 old_right;
	u32 new_left;
	u32 new_right;
	u32 gained_start;
	u32 gained_end;
	u32 gained2_start;
	u32 gained2_end;
	u32 lost_start;
	u32 lost_end;
	u32 lost2_start;
	u32 lost2_end;
	s32 pageblock_delta;
	u32 anchor_before_min;
	u32 anchor_before_max;
	u32 anchor_after_min;
	u32 anchor_after_max;
	unsigned long generation_before;
	unsigned long generation_after;
	unsigned long cache_epoch_before;
	unsigned long cache_epoch_after;
	u64 cause_id;
	u32 cause_class;
	u32 changed_unmovable;
	u32 changed_hybrid;
	u32 changed_movable_clean;
	u32 changed_other;
	u32 changed_summary_pageblocks;
	u32 changed_summary_truncated;
};

#define MADOKI_UNMOVABLE_PRESSURE_EVENT_SLOTS 64	/* #58: was 512 */

enum madoki_unmovable_pressure_event_type {
	MADOKI_UPRESSURE_EVENT_NONE = 0,
	MADOKI_UPRESSURE_EVENT_PRESSURE_OBSERVED,
	MADOKI_UPRESSURE_EVENT_PRESSURE_QUEUED,
	MADOKI_UPRESSURE_EVENT_WORKER_STARTED,
	MADOKI_UPRESSURE_EVENT_BOUNDARY_REVALIDATED,
	MADOKI_UPRESSURE_EVENT_DRAIN_BATCH,
	MADOKI_UPRESSURE_EVENT_EXACT_BUDDY_READY,
	MADOKI_UPRESSURE_EVENT_PENDING_EXACT_PUBLISHED,
	MADOKI_UPRESSURE_EVENT_SELECTOR_CLAIMED,
	MADOKI_UPRESSURE_EVENT_BOUNDS_COMMITTED,
	MADOKI_UPRESSURE_EVENT_ALLOCATION_COMPLETED,
	MADOKI_UPRESSURE_EVENT_METADATA_ATTACHED,
	MADOKI_UPRESSURE_EVENT_WINDOW_REPROTECTED,
	MADOKI_UPRESSURE_EVENT_CYCLE_COMPLETE,
	MADOKI_UPRESSURE_EVENT_EXPECTED_ABORT,
	MADOKI_UPRESSURE_EVENT_INTERNAL_FAILURE,
	MADOKI_UPRESSURE_EVENT_QUIESCE_COMPLETE,
};

struct madoki_unmovable_pressure_event {
	u64 run_id;
	u64 seq;
	u64 signal_id;
	unsigned long stamp;
	u32 type;
	u32 source_class;
	u32 order;
	u32 pb;
	u32 old_left;
	u32 old_right;
	u32 new_left;
	u32 new_right;
	unsigned long generation;
	unsigned long value;
};

struct madoki_boundary_selector_trace {
	bool pending_exists;
	bool pending_valid;
	bool pending_matched;
	bool pending_selected;
	bool pending_order_mismatch;
	bool pending_mt_mismatch;
	bool pending_not_immediate;
	bool pending_lost_before_select;
	u32 request_order;
	u32 current_order;
	int request_migratetype;
	u32 immediate_left_pb;
	u32 immediate_right_pb;
	u32 pending_pb;
	u32 pending_side;
	u32 pending_order;
	int pending_migratetype;
};

struct madoki_boundary_drain_trace_entry {
	u64 attempt;
	u32 target_pb;
	u32 side;
	unsigned long start_pfn;
	unsigned long end_pfn;
	u32 probe_left_pb;
	u32 probe_right_pb;
	int probe_left_mt;
	int probe_right_mt;
	u32 probe_left_reject;
	u32 probe_right_reject;
	int mt_before;
	int mt_after;
	u32 free_before;
	u32 free_after;
	u32 movable_before;
	u32 movable_after;
	u32 residual_before[MADOKI_BOUNDARY_RESIDUAL_CLASSES];
	u32 residual_after[MADOKI_BOUNDARY_RESIDUAL_CLASSES];
	u32 residual_after_thp_action[MADOKI_BOUNDARY_RESIDUAL_CLASSES];
	u32 order_before[MADOKI_BOUNDARY_PREPARE_ORDER_SLOTS];
	u32 order_after[MADOKI_BOUNDARY_PREPARE_ORDER_SLOTS];
	u32 largest_order_before;
	u32 largest_order_after;
	u32 migration_attempted;
	u32 migration_success;
	u32 migration_failed;
	u32 putback;
	u32 no_target;
	u32 batches;
	u32 target_inside_window_rejected;
	u32 thp_seen;
	u32 thp_action;
	u32 thp_reject_reason;
	bool exact_buddy_before;
	bool exact_buddy_after;
	bool wrong_migratetype_before;
	bool wrong_migratetype_after;
	bool target_excluded;
	bool thp_full_pageblock;
	bool thp_migrate_success;
	bool thp_split_success;
	bool exact_buddy_after_thp_action;
	u32 final_reason;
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

#define MADOKI_LIFETIME_SAMPLE_SLOTS	256

enum madoki_attribution_path {
	MADOKI_ATTR_PATH_UNKNOWN = 0,
	MADOKI_ATTR_PATH_PCP,
	MADOKI_ATTR_PATH_DIRECT_BUDDY,
	MADOKI_ATTR_PATH_PCP_REFILL,
};

enum madoki_pcp_source_class {
	MADOKI_PCP_SOURCE_INVALID = 0,
	MADOKI_PCP_SOURCE_WINDOW_MOVABLE_CLEAN,
	MADOKI_PCP_SOURCE_WINDOW_HYBRID,
	MADOKI_PCP_SOURCE_WINDOW_UNMOVABLE,
	MADOKI_PCP_SOURCE_WINDOW_OTHER,
	MADOKI_PCP_SOURCE_OFFWINDOW,
};

struct madoki_lifetime_sample {
	unsigned long pfn;
	unsigned long selected_jiffies;
	unsigned long alloc_jiffies;
	u32 pageblock;
	u8 path;
	u8 source_class;
	bool active;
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
	/* Interval attributes, such as temporary bulk-refill ineligibility. */
};

#define MADOKI_INTERVAL_F_BULK_UNUSABLE		0x1UL
#define MADOKI_INTERVAL_F_BULK_INVALIDATED	0x2UL
#define MADOKI_INTERVAL_F_BULK_EMPTY		0x4UL
#define MADOKI_INTERVAL_F_BULK_STALE		0x8UL
#define MADOKI_INTERVAL_F_BULK_SKIP_MASK	\
	(MADOKI_INTERVAL_F_BULK_UNUSABLE |	\
	 MADOKI_INTERVAL_F_BULK_INVALIDATED |	\
	 MADOKI_INTERVAL_F_BULK_EMPTY |		\
	 MADOKI_INTERVAL_F_BULK_STALE)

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
	unsigned long bulk_unmovable_enter;
	/* rmqueue_bulk() entries for unmovable refill context. */
	unsigned long bulk_unmovable_calls___rmqueue;
	/* __rmqueue() calls made by unmovable bulk refill. */
	unsigned long bulk_unmovable___rmqueue_success;
	/* __rmqueue() calls from unmovable bulk refill that returned a page. */
	unsigned long bulk_unmovable___rmqueue_fail;
	/* __rmqueue() calls from unmovable bulk refill that failed. */
	unsigned long bulk_unmovable_madoki_zone_eligible;
	/* Unmovable bulk refills in Madoki-eligible zone/context. */
	unsigned long bulk_unmovable_madoki_zone_ineligible;
	/* Unmovable bulk refills outside Madoki-eligible zone/context. */
	unsigned long bulk_unmovable_safe_fallback;
	/* Safe fallbacks attributed to unmovable bulk refill. */
	unsigned long bulk_unmovable_offwindow_allowed;
	/* Off-window allowances attributed to unmovable bulk refill. */
	unsigned long direct_unmovable_safe_fallback;
	/* Safe fallbacks attributed to direct buddy unmovable allocation. */
	unsigned long direct_unmovable_offwindow_allowed;
	/* Off-window allowances attributed to direct buddy unmovable allocation. */
	unsigned long window_unmovable_prefer_attempted;
	/* #67B: gate-enabled legacy in-window unmovable preference attempts. */
	unsigned long window_unmovable_prefer_applied;
	/* #67B: legacy preference attempts that supplied a page. */
	unsigned long window_unmovable_prefer_fallback;
	/* #67B: legacy preference attempts that returned to Linux fallback. */
	unsigned long window_unmovable_prefer_skipped_gate_off;
	/* #67B: legacy preference entries skipped because its gate was off. */
	unsigned long window_unmovable_prefer_success_in_window;
	/* #67B: selected legacy-preference pages validated inside the window. */
	unsigned long window_unmovable_prefer_success_outside_window;
	/* #67B: selected legacy-preference pages found outside the window. */
	unsigned long window_bestfit_reach_unmovable_before_pcp;
	/* #61: unmovable rmqueue() requests observed before PCP lookup. */
	unsigned long window_bestfit_reach_pcp_allowed;
	/* #61: unmovable requests eligible to try PCP before buddy rmqueue. */
	unsigned long window_bestfit_reach_pcp_existing_hit;
	/* #61: unmovable requests served from an already populated PCP list. */
	unsigned long window_bestfit_reach_pcp_refill_hit;
	/* #61: unmovable requests served after PCP bulk refill. */
	unsigned long window_bestfit_reach_pcp_miss;
	/* #61: unmovable PCP attempts that reached buddy rmqueue after miss. */
	unsigned long window_bestfit_reach_direct_buddy;
	/* #61: unmovable requests entering direct buddy rmqueue. */
	unsigned long window_bestfit_reach_bulk_refill;
	/* #61: unmovable rmqueue_bulk()/PCP refill entries. */
	unsigned long window_bestfit_reach_bulk_refill_pages;
	/* #61: base pages requested by unmovable bulk refill entries. */
	unsigned long window_bestfit_reach_skip_gate_off;
	/* #61: direct best-fit hook entries skipped because the gate was off. */
	unsigned long window_bestfit_reach_skip_not_unmovable;
	/* #61: managed-zone rmqueue() requests skipped as not unmovable. */
	unsigned long window_bestfit_reach_skip_unmanaged_zone;
	/* #61: requests/candidates skipped because the zone was unmanaged. */
	unsigned long window_bestfit_reach_skip_order;
	/* #61: unmovable requests skipped due to unsupported order. */
	unsigned long window_bestfit_reach_skip_gfp_constraints;
	/* #61: unmovable requests skipped due to reserve/special GFP context. */
	unsigned long window_bestfit_reach_skip_cma_or_isolate;
	/* #61: unmovable requests/candidates skipped due to CMA/isolate state. */
	unsigned long window_bestfit_reach_skip_highatomic;
	/* #61: unmovable requests/candidates skipped due to highatomic state. */
	unsigned long window_bestfit_reach_skip_no_window;
	/* #61: unmovable requests skipped because no Madoki window was usable. */
	unsigned long window_bestfit_reach_candidate_lookup_empty;
	/* #61: best-fit scans that found no usable in-window candidate. */
	unsigned long window_bestfit_reach_candidate_rejected_outside_window;
	/* #61: candidate buddy pages rejected because they were outside window. */
	unsigned long window_bestfit_reach_interval_dirty_seen;
	/* #61: in-window candidates examined while interval metadata was dirty. */
	unsigned long window_bestfit_reach_interval_reuse_seen;
	/* #61: in-window candidates covered by existing interval metadata. */
	unsigned long window_bestfit_pcp_refill_attempted;
	/* #62A: gated order-0 PCP refill entries observed. */
	unsigned long window_bestfit_pcp_refill_eligible;
	/* #62A: PCP refills passing gate/zone/order/migratetype checks. */
	unsigned long window_bestfit_pcp_refill_candidate_seen;
	/* #62A: in-window PCP refill candidate scan visits. */
	unsigned long window_bestfit_pcp_refill_candidate_selected;
	/* #62A: PCP refill candidate pages selected for final validation. */
	unsigned long window_bestfit_pcp_refill_alloc_success;
	/* #62A: PCP refill pages supplied by Madoki. */
	unsigned long window_bestfit_pcp_refill_success_in_window;
	/* #62A: supplied PCP refill pages validated inside the window. */
	unsigned long window_bestfit_pcp_refill_success_outside_window;
	/* #62A: selected PCP refill pages rejected outside the window. */
	unsigned long window_bestfit_pcp_refill_fallback_to_linux;
	/* #62A: PCP refills safely handed back to Linux for remaining pages. */
	unsigned long window_bestfit_pcp_refill_partial;
	/* #62A: PCP refills partially supplied by Madoki then Linux fallback. */
	unsigned long window_bestfit_pcp_refill_reject_zone;
	/* #62A: PCP refill rejected because zone/scope was invalid. */
	unsigned long window_bestfit_pcp_refill_reject_order;
	/* #62A: PCP refill rejected because order was unsupported. */
	unsigned long window_bestfit_pcp_refill_reject_migratetype;
	/* #62A: PCP refill rejected because migratetype was not unmovable. */
	unsigned long window_bestfit_pcp_refill_reject_candidate_invalid;
	/* #62A: PCP refill candidate failed final safety validation. */
	unsigned long pcp_refill_selected_from_window_movable_clean_pb;
	/* #65B: selected PCP refill source pageblocks that were movable-clean. */
	unsigned long pcp_refill_selected_from_window_hybrid_pb;
	/* #65B: selected PCP refill source pageblocks that were hybrid. */
	unsigned long pcp_refill_selected_from_window_unmovable_pb;
	/* #65B: selected PCP refill source pageblocks that were unmovable. */
	unsigned long pcp_refill_selected_from_window_other_pb;
	/* #65B: selected PCP refill source pageblocks with unclassified state. */
	unsigned long pcp_refill_selected_from_offwindow_pb;
	/* #65B: selected PCP refill source pageblocks outside the Madoki window. */
	unsigned long pcp_refill_selected_from_invalid_pb;
	/* #65B: selected PCP refill source pageblocks that could not be classified. */
	unsigned long pcp_attr_source_window_movable_clean_pb;
	/* #69A: successful PCP source pageblocks that were movable-clean. */
	unsigned long pcp_attr_source_window_hybrid_pb;
	/* #69A: successful PCP source pageblocks that were hybrid. */
	unsigned long pcp_attr_source_window_unmovable_pb;
	/* #69A: successful PCP source pageblocks that were unmovable. */
	unsigned long pcp_attr_source_window_free_dominant_pb;
	/* #69A: successful PCP source pageblocks with at least half free pages. */
	unsigned long pcp_attr_source_window_dense_unmovable_pb;
	/* #69A: successful unmovable sources already at least half dense. */
	unsigned long pcp_attr_source_window_sparse_unmovable_pb;
	/* #69A: successful unmovable sources below half density. */
	unsigned long pcp_attr_source_offwindow_pb;
	/* #69A: successful PCP sources classified outside the window. */
	unsigned long pcp_attr_source_invalid_or_unmanaged_pb;
	/* #69A: successful PCP sources whose pageblock could not be classified. */
	unsigned long pcp_attr_result_clean_to_hybrid;
	/* #69A: inferred PCP results that first polluted a clean pageblock. */
	unsigned long pcp_attr_result_hybrid_to_heavier;
	/* #69A: inferred PCP results that added density to a hybrid pageblock. */
	unsigned long pcp_attr_result_unmovable_stable;
	/* #69A: inferred PCP results from already-unmovable pageblocks. */
	unsigned long pcp_attr_result_new_unmovable_pb;
	/* #69A: inferred PCP results crossing to a full unmovable pageblock. */
	unsigned long pcp_attr_result_no_pageblock_class_change;
	/* #69A: inferred PCP results with no class-level change. */
	unsigned long pcp_attr_lifetime_sampled;
	/* #69A: sampled Madoki-selected PCP pages. */
	unsigned long pcp_attr_lifetime_sample_active;
	/* #69A: sampled pages still active at the last accounting update. */
	unsigned long pcp_attr_lifetime_pending_alloc;
	/* #69A: active samples not yet seen by the allocation path. */
	unsigned long pcp_attr_lifetime_alloc_seen;
	/* #69A: sampled pages observed when returned to an allocation. */
	unsigned long pcp_attr_lifetime_free_seen;
	/* #69A: sampled pages observed on free. */
	unsigned long pcp_attr_lifetime_slot_overwrite;
	/* #69A: active samples overwritten by bounded ring reuse. */
	unsigned long pcp_attr_lifetime_lt_100ms;
	/* #69A: sampled allocation lifetime below 100 ms. */
	unsigned long pcp_attr_lifetime_100ms_1s;
	/* #69A: sampled allocation lifetime from 100 ms to 1 s. */
	unsigned long pcp_attr_lifetime_1s_10s;
	/* #69A: sampled allocation lifetime from 1 s to 10 s. */
	unsigned long pcp_attr_lifetime_10s_60s;
	/* #69A: sampled allocation lifetime from 10 s to 60 s. */
	unsigned long pcp_attr_lifetime_gt_60s;
	/* #69A: sampled allocation lifetime above 60 s. */
	u32 pcp_attr_lifetime_next_slot;
	/* #69A: next bounded lifetime sample slot. */
	unsigned long pcp_attr_lifetime_sample_seq;
	/* #69A: decimation sequence for lifetime sampling. */
	struct madoki_lifetime_sample
		pcp_attr_lifetime_samples[MADOKI_LIFETIME_SAMPLE_SLOTS];
	/* #69A: bounded PCP-selected page lifetime samples. */
	unsigned long window_pb_movable_clean_to_hybrid;
	/* #65B: unmovable alloc observations that first polluted window blocks. */
	unsigned long window_pb_hybrid_to_heavier;
	/* #65B: unmovable alloc observations that added to window hybrid blocks. */
	unsigned long window_pb_unmovable_stable;
	/* #65B: unmovable alloc observations served from window unmovable blocks. */
	unsigned long offwindow_pb_movable_clean_to_hybrid;
	/* #65B: unmovable alloc observations that first polluted off-window blocks. */
	unsigned long offwindow_pb_hybrid_to_heavier;
	/* #65B: unmovable alloc observations that added to off-window hybrid blocks. */
	unsigned long window_pb_hybrid_to_unmovable;
	/* #69A-r2: in-window hybrid allocation observations reaching full density. */
	unsigned long offwindow_pb_hybrid_to_unmovable;
	/* #69A-r2: off-window hybrid allocation observations reaching full density. */
	unsigned long source_attr_transition_clean_to_hybrid;
	/* #69A: attributed transitions from clean to hybrid pageblocks. */
	unsigned long source_attr_transition_hybrid_to_heavier;
	/* #69A: attributed transitions that increased hybrid density. */
	unsigned long source_attr_transition_hybrid_to_unmovable;
	/* #69A: attributed transitions crossing to a full unmovable pageblock. */
	unsigned long source_attr_transition_in_window;
	/* #69A: attributed transition observations inside the window. */
	unsigned long source_attr_transition_off_window;
	/* #69A: attributed transition observations outside the window. */
	unsigned long source_attr_path_pcp;
	/* #69A: attributed transition observations served from PCP. */
	unsigned long source_attr_path_direct_buddy;
	/* #69A: attributed transition observations served from direct buddy. */
	unsigned long source_attr_path_unknown;
	/* #69A: attributed transition observations with unknown allocator path. */
	unsigned long source_attr_comm_page_table;
	/* #69A: attributed transition observations from page-table-like tasks. */
	unsigned long source_attr_comm_socket_network;
	/* #69A: attributed transition observations from socket/network-like tasks. */
	unsigned long source_attr_comm_stress_ng;
	/* #69A: attributed transition observations from stress-ng-like tasks. */
	unsigned long source_attr_comm_worker_reclaim;
	/* #69A: attributed transition observations from worker/reclaim tasks. */
	unsigned long source_attr_comm_unknown;
	/* #69A: attributed transition observations without a recognized source. */
	unsigned long source_attr_order0;
	/* #69A: attributed transition observations from order-0 allocations. */
	unsigned long source_attr_order_gt0;
	/* #69A: attributed transition observations from higher-order allocations. */
	unsigned long source_attr_migratetype_unmovable;
	/* #69A: attributed transition observations for MIGRATE_UNMOVABLE. */
	unsigned long source_attr_migratetype_reclaimable;
	/* #69A: attributed transition observations for MIGRATE_RECLAIMABLE. */
	unsigned long source_attr_migratetype_other;
	/* #69A: attributed transition observations for other non-movable types. */
	unsigned long offwindow_attr_gate_all_off;
	/* #69A: off-window attributed transitions while placement gates were off. */
	unsigned long offwindow_attr_gate_pcp_only;
	/* #69A: off-window attributed transitions while only PCP policy was on. */
	unsigned long offwindow_attr_gate_other_policy;
	/* #69A: off-window attributed transitions under other policy gates. */
	unsigned long offwindow_attr_path_pcp;
	/* #69A: off-window attributed transitions served from PCP. */
	unsigned long offwindow_attr_path_direct_buddy;
	/* #69A: off-window attributed transitions served from direct buddy. */
	unsigned long offwindow_attr_path_unknown;
	/* #69A: off-window attributed transitions with unknown allocator path. */
	unsigned long offwindow_attr_comm_page_table;
	/* #69A: off-window attributed transitions from page-table-like tasks. */
	unsigned long offwindow_attr_comm_socket_network;
	/* #69A: off-window attributed transitions from socket/network-like tasks. */
	unsigned long offwindow_attr_comm_stress_ng;
	/* #69A: off-window attributed transitions from stress-ng-like tasks. */
	unsigned long offwindow_attr_comm_worker_reclaim;
	/* #69A: off-window attributed transitions from worker/reclaim tasks. */
	unsigned long offwindow_attr_comm_unknown;
	/* #69A: off-window attributed transitions without recognized source. */
	unsigned long offwindow_attr_order0;
	/* #69A: off-window attributed transitions from order-0 allocations. */
	unsigned long offwindow_attr_order_gt0;
	/* #69A: off-window attributed transitions from higher-order allocations. */
	unsigned long offwindow_attr_migratetype_unmovable;
	/* #69A: off-window attributed transitions for MIGRATE_UNMOVABLE. */
	unsigned long offwindow_attr_migratetype_reclaimable;
	/* #69A: off-window attributed transitions for MIGRATE_RECLAIMABLE. */
	unsigned long offwindow_attr_migratetype_other;
	/* #69A: off-window attributed transitions for other non-movable types. */
	unsigned long free_attr_observed;
	/* #69A-r2: attributed frees touching tracked unmovable pageblock state. */
	unsigned long free_attr_in_window;
	/* #69A-r2: attributed tracked frees inside the Madoki window. */
	unsigned long free_attr_off_window;
	/* #69A-r2: attributed tracked frees outside the Madoki window. */
	unsigned long free_attr_pcp_sampled;
	/* #69A-r2: attributed frees matching a sampled Madoki PCP selection. */
	unsigned long free_attr_non_pcp_or_unsampled;
	/* #69A-r2: attributed frees without sampled PCP provenance. */
	unsigned long free_attr_pcp_source_window_movable_clean_pb;
	/* #69A-r2: sampled PCP frees originally selected from clean window blocks. */
	unsigned long free_attr_pcp_source_window_hybrid_pb;
	/* #69A-r2: sampled PCP frees originally selected from hybrid window blocks. */
	unsigned long free_attr_pcp_source_window_unmovable_pb;
	/* #69A-r2: sampled PCP frees originally selected from unmovable window blocks. */
	unsigned long free_attr_pcp_source_offwindow_pb;
	/* #69A-r2: sampled PCP frees originally selected from off-window blocks. */
	unsigned long free_attr_pcp_source_invalid_or_unmanaged_pb;
	/* #69A-r2: sampled PCP frees without valid source classification. */
	unsigned long free_attr_transition_hybrid_to_lighter;
	/* #69A-r2: tracked frees reducing hybrid density but leaving blockers. */
	unsigned long free_attr_transition_hybrid_to_clean;
	/* #69A-r2: tracked frees cleaning formerly hybrid pageblocks. */
	unsigned long free_attr_transition_unmovable_to_hybrid;
	/* #69A-r2: tracked frees reducing full-density blocks to hybrid. */
	unsigned long free_attr_transition_unmovable_or_hybrid_to_clean;
	/* #69A-r2: tracked frees clearing all tracked unmovable blockers. */
	unsigned long free_attr_blocked_by_remaining_unmovable;
	/* #69A-r2: tracked frees that still left unmovable blockers behind. */
	unsigned long free_attr_no_pageblock_class_change;
	/* #69A-r2: tracked frees with no pageblock-class improvement. */
	unsigned long offwindow_free_attr_observed;
	/* #69A-r2: attributed tracked frees outside the Madoki window. */
	unsigned long offwindow_free_attr_pcp_sampled;
	/* #69A-r2: off-window frees matching a sampled Madoki PCP selection. */
	unsigned long offwindow_free_attr_non_pcp_or_unsampled;
	/* #69A-r2: off-window frees without sampled PCP provenance. */
	unsigned long offwindow_free_attr_transition_hybrid_to_lighter;
	/* #69A-r2: off-window tracked frees reducing hybrid density. */
	unsigned long offwindow_free_attr_transition_hybrid_to_clean;
	/* #69A-r2: off-window tracked frees cleaning hybrid pageblocks. */
	unsigned long offwindow_free_attr_transition_unmovable_to_hybrid;
	/* #69A-r2: off-window tracked frees reducing full-density blocks. */
	unsigned long offwindow_free_attr_transition_unmovable_or_hybrid_to_clean;
	/* #69A-r2: off-window tracked frees clearing all blockers. */
	unsigned long offwindow_free_attr_blocked_by_remaining_unmovable;
	/* #69A-r2: off-window tracked frees still blocked after cleanup. */
	unsigned long offwindow_free_attr_no_pageblock_class_change;
	/* #69A-r2: off-window tracked frees with no class-level improvement. */
	unsigned long offwindow_free_attr_gate_all_off;
	/* #69A-r2: off-window tracked frees while placement gates were off. */
	unsigned long offwindow_free_attr_gate_pcp_only;
	/* #69A-r2: off-window tracked frees while only PCP policy was on. */
	unsigned long offwindow_free_attr_gate_other_policy;
	/* #69A-r2: off-window tracked frees under other policy gates. */
	unsigned long bulk_unmovable_order0;
	/* Unmovable bulk refill entries for order-0 requests. */
	unsigned long bulk_unmovable_order_gt0;
	/* Unmovable bulk refill entries for higher-order requests. */
	unsigned long bulk_unmovable_batch_pages;
	/* Base pages requested by unmovable bulk refill batches. */
	unsigned long bulk_unmovable_from_normal;
	/* Unmovable bulk refills whose source zone is Normal. */
	unsigned long bulk_unmovable_from_dma_or_dma32;
	/* Unmovable bulk refills whose source zone is DMA/DMA32. */
	unsigned long bulk_madoki_refill_attempt;
	/* Conservative Madoki candidate searches for unmovable bulk refill. */
	unsigned long bulk_madoki_refill_success;
	/* Bulk refill allocations served from conservative Madoki candidates. */
	unsigned long bulk_madoki_refill_pages;
	/* Base pages served from conservative Madoki bulk refill candidates. */
	unsigned long bulk_madoki_refill_fail_no_candidate;
	/* Conservative bulk refill searches that found no candidate. */
	unsigned long bulk_madoki_refill_fallback_to_linux;
	/* Bulk refill allocations that fell back to the Linux path. */
	unsigned long bulk_madoki_refill_skipped_disabled;
	/* Bulk refill attempts skipped because Madoki metadata was unavailable. */
	unsigned long bulk_madoki_refill_skipped_ineligible_zone;
	/* Bulk refill attempts skipped because the zone/context was ineligible. */
	unsigned long bulk_madoki_refill_skipped_non_unmovable;
	/* Bulk refill attempts skipped because the request was not unmovable. */
	unsigned long bulk_madoki_refill_skipped_order;
	/* Bulk refill attempts skipped because the order was unsupported. */
	unsigned long bulk_madoki_refill_offwindow_prevented;
	/* Bulk refill allocations kept in-window instead of taking first off-window. */
	unsigned long bulk_madoki_refill_gate_disabled;
	/* Eligible unmovable bulk refills suppressed by the bulk refill gate. */
	unsigned long bulk_madoki_refill_gate_enabled;
	/* Eligible unmovable bulk refills allowed to try bulk refill policy. */
	unsigned long bulk_refill_attempted;
	/* #45 rollup: bulk refill candidate path entries. */
	unsigned long bulk_refill_success;
	/* #45 rollup: bulk refill path entries that produced an allocation. */
	unsigned long bulk_refill_failed;
	/* #45 rollup: bulk refill path entries that produced no usable page. */
	unsigned long bulk_refill_pages_added;
	/* #45 rollup: base pages produced by the bulk refill path. */
	unsigned long bulk_refill_extents_selected;
	/* #45 rollup: selected extent/free-list hints used for refill. */
	unsigned long bulk_refill_alloc_satisfied_after_refill;
	/* #45 rollup: allocations satisfied by the bulk refill source. */
	unsigned long bulk_refill_alloc_still_fallback_after_refill;
	/* #45 rollup: allocations that still used Linux fallback after refill miss. */
	unsigned long bulk_refill_empty_after_refill;
	/* #45 rollup: successful batch later found eligible supply empty. */
	unsigned long bulk_refill_selected_extent_largest_run_sum;
	/* #45 rollup: selected buddy-block pages as largest-run approximation. */
	unsigned long bulk_refill_selected_extent_free_pages_sum;
	/* #45 rollup: selected buddy-block pages as free-pages approximation. */
	unsigned long allocated_from_existing_madoki_supply;
	/* #46: allocations served from already eligible in-window supply. */
	unsigned long allocated_after_bulk_refill;
	/* #46: allocations served by the bulk-refill Madoki source. */
	unsigned long bulk_refill_attempted_but_no_candidate;
	/* #46: bulk refill attempts that found no usable candidate. */
	unsigned long bulk_refill_attempted_but_alloc_failed;
	/* #46: selected bulk refill candidates that failed actual allocation. */
	unsigned long final_safe_fallback_after_madoki;
	/* #46: safe fallbacks after a Madoki direct/bulk attempt. */
	unsigned long final_safe_fallback_without_madoki_attempt;
	/* #46: safe fallbacks not attributable to a Madoki attempt. */
	unsigned long fallback_filter_checked;
	/* #49: fallback/steal candidates inspected by the Madoki filter. */
	unsigned long fallback_filter_applied;
	/* #49: fallback decisions changed from the baseline candidate. */
	unsigned long fallback_filter_bypassed_not_unmovable;
	/* #49: fallback filter skipped because the request was not unmovable. */
	unsigned long fallback_filter_bypassed_unmanaged_zone;
	/* #49: fallback filter skipped because the zone was not Madoki-managed. */
	unsigned long fallback_filter_bypassed_special_path;
	/* #49: fallback filter skipped for allocator-special/emergency paths. */
	unsigned long fallback_candidate_in_window_accepted;
	/* #49: fallback candidates accepted because they were in-window. */
	unsigned long fallback_candidate_existing_hybrid_accepted;
	/* #49: fallback candidates accepted because pollution already existed. */
	unsigned long fallback_candidate_offwindow_clean_rejected;
	/* #49: off-window clean movable fallback candidates skipped. */
	unsigned long fallback_candidate_special_rejected;
	/* #49: fallback candidates rejected due to special pageblock state. */
	unsigned long fallback_candidate_unknown_allowed;
	/* #49: fallback candidates allowed when metadata was insufficient. */
	unsigned long fallback_filter_no_alternative;
	/* #49: no better fallback candidate was found by the bounded scan. */
	unsigned long fallback_filter_safe_fallback_allowed;
	/* #49: original fallback was allowed to preserve allocation success. */
	unsigned long fallback_filter_allocation_success_after_filter;
	/* #49: allocations that succeeded after fallback filtering was checked. */
	unsigned long fallback_filter_allocation_still_fallback;
	/* #49: allocations that still used the original fallback candidate. */
	unsigned long fallback_filter_offwindow_pollution_allowed;
	/* #49: off-window clean fallback pollution allowed for safety. */
	unsigned long fallback_filter_offwindow_pollution_prevented;
	/* #49: off-window clean fallback pollution avoided by filtering. */
	unsigned long rmqueue_fallback_entered;
	/* #50: allocator fallback path entries before Madoki policy. */
	unsigned long rmqueue_fallback_unmovable_entered;
	/* #50: fallback entries for MIGRATE_UNMOVABLE requests. */
	unsigned long rmqueue_fallback_movable_entered;
	/* #50: fallback entries for MIGRATE_MOVABLE requests. */
	unsigned long rmqueue_fallback_reclaimable_entered;
	/* #50: fallback entries for MIGRATE_RECLAIMABLE requests. */
	unsigned long rmqueue_fallback_other_migratetype_entered;
	/* #50: fallback entries for other migratetypes. */
	unsigned long rmqueue_fallback_managed_zone;
	/* #50: fallback entries in Madoki-managed zones. */
	unsigned long rmqueue_fallback_unmanaged_zone;
	/* #50: fallback entries outside Madoki-managed zones. */
	unsigned long rmqueue_fallback_dma_skipped;
	/* #50: fallback entries/candidates in DMA zones skipped by Madoki. */
	unsigned long rmqueue_fallback_dma32_skipped;
	/* #50: fallback entries/candidates in DMA32 zones skipped by Madoki. */
	unsigned long fallback_filter_gate_enabled_at_fallback;
	/* #50: fallback entries while fallback_filter_enabled=Y. */
	unsigned long fallback_filter_gate_disabled_at_fallback;
	/* #50: fallback entries while fallback_filter_enabled=N. */
	unsigned long fallback_candidate_seen_before_policy;
	/* #50: baseline fallback candidates seen before Madoki policy. */
	unsigned long fallback_candidate_unmovable_seen_before_policy;
	/* #50: candidates seen for unmovable fallback requests. */
	unsigned long fallback_candidate_managed_zone_seen;
	/* #50: candidates observed in Madoki-managed zones. */
	unsigned long fallback_candidate_unmanaged_zone_seen;
	/* #50: candidates observed outside Madoki-managed zones. */
	unsigned long fallback_candidate_special_seen;
	/* #50: candidates with special pageblock migratetype. */
	unsigned long fallback_candidate_cma_seen;
	/* #50: candidates from CMA pageblocks. */
	unsigned long fallback_candidate_isolate_seen;
	/* #50: candidates from isolated pageblocks. */
	unsigned long fallback_candidate_highatomic_seen;
	/* #50: candidates from highatomic pageblocks. */
	unsigned long fallback_filter_eligibility_passed;
	/* #50: baseline candidates that satisfy filter preconditions. */
	unsigned long fallback_filter_eligibility_failed_not_unmovable;
	/* #50: filter precondition failed because request was not unmovable. */
	unsigned long fallback_filter_eligibility_failed_unmanaged_zone;
	/* #50: filter precondition failed because zone was unmanaged. */
	unsigned long fallback_filter_eligibility_failed_special_candidate;
	/* #50: filter precondition failed due to candidate/context special state. */
	unsigned long fallback_filter_eligibility_failed_gate_disabled;
	/* #50: filter precondition failed because gate was disabled. */
	unsigned long fallback_filter_hook_called;
	/* #50: existing fallback filter hook was invoked. */
	unsigned long fallback_filter_no_candidate;
	/* #52: fallback filter found no baseline candidate to inspect. */
	unsigned long fallback_filter_candidate_seen;
	/* #52: fallback filter candidates inspected by classifier. */
	unsigned long fallback_filter_candidate_rejected_outside_window;
	/* #52: filter candidates rejected as off-window clean movable blocks. */
	unsigned long fallback_filter_candidate_rejected_cma_or_isolate;
	/* #52: filter candidates rejected due to CMA or isolate state. */
	unsigned long fallback_filter_candidate_rejected_highatomic;
	/* #52: filter candidates rejected due to highatomic state. */
	unsigned long fallback_filter_candidate_rejected_zone;
	/* #52: filter candidates rejected because they were outside the zone. */
	unsigned long fallback_filter_candidate_rejected_watermark_or_order;
	/* #52: filter candidates rejected due to range/order mismatch. */
	unsigned long fallback_filter_candidate_inside_window;
	/* #52: filter candidates classified inside the Madoki window. */
	unsigned long fallback_filter_would_apply;
	/* #52: filter found an alternative to an off-window clean baseline. */
	unsigned long fallback_filter_apply_success;
	/* #52: applied filter choices that successfully allocated. */
	unsigned long fallback_filter_apply_fallback_original;
	/* #52: applied filter choices that safely retried the original page. */
	unsigned long window_bestfit_gate_enabled;
	/* #55: fallback entries while window_bestfit_enabled=Y. */
	unsigned long window_bestfit_attempted;
	/* #55: eligible fallback entries that scanned for a window candidate. */
	unsigned long window_bestfit_skipped_gate_off;
	/* #55: otherwise reachable entries skipped because the gate was off. */
	unsigned long window_bestfit_skipped_not_unmovable;
	/* #55: entries skipped because the request was not unmovable. */
	unsigned long window_bestfit_skipped_unmanaged_zone;
	/* #55: entries skipped because the zone is not eligible for best-fit. */
	unsigned long window_bestfit_skipped_no_window;
	/* #55: entries skipped because no initialized window was available. */
	unsigned long window_bestfit_candidate_seen;
	/* #55: free-list candidates inspected by window best-fit. */
	unsigned long window_bestfit_candidate_rejected_outside_window;
	/* #55: candidates rejected because the free run was outside the window. */
	unsigned long window_bestfit_candidate_rejected_cma_or_isolate;
	/* #55: candidates rejected due to CMA or isolate pageblock state. */
	unsigned long window_bestfit_candidate_rejected_highatomic;
	/* #55: candidates rejected due to highatomic pageblock state. */
	unsigned long window_bestfit_candidate_rejected_order;
	/* #55: candidates rejected due to unsupported order/range metadata. */
	unsigned long window_bestfit_candidate_rejected_no_free_run;
	/* #55: candidates rejected because no sufficient local free run existed. */
	unsigned long window_bestfit_candidate_selected;
	/* #55: best-fit scans that selected a candidate. */
	unsigned long window_bestfit_alloc_success;
	/* #55: allocations whose result was changed by window best-fit. */
	unsigned long window_bestfit_alloc_failed;
	/* #55: selected candidates that failed the existing allocator primitive. */
	unsigned long window_bestfit_fallback_original;
	/* #55: best-fit attempts that safely returned to original allocation. */
	unsigned long window_bestfit_pre_attempted;
	/* #57: eligible direct rmqueue entries that scanned the window. */
	unsigned long window_bestfit_pre_candidate_seen;
	/* #57: in-window direct rmqueue candidates inspected. */
	unsigned long window_bestfit_pre_candidate_selected;
	/* #57: direct rmqueue scans that selected an in-window candidate. */
	unsigned long window_bestfit_pre_alloc_success;
	/* #57: direct rmqueue allocations served by in-window best-fit. */
	unsigned long window_bestfit_pre_alloc_failed;
	/* #57: selected direct rmqueue candidates that became unusable. */
	unsigned long window_bestfit_pre_fallback_original;
	/* #57: direct best-fit attempts that safely returned to Linux rmqueue. */
	unsigned long window_bestfit_pre_reject_no_window;
	/* #57: direct best-fit rejected because the window was unavailable. */
	unsigned long window_bestfit_pre_reject_no_candidate;
	/* #57: direct best-fit found no usable in-window free candidate. */
	unsigned long window_bestfit_pre_reject_invalid_zone;
	/* #57: direct best-fit rejected because the zone was ineligible. */
	unsigned long window_bestfit_pre_reject_cma_or_isolate;
	/* #57: direct best-fit rejected due to CMA or isolate state. */
	unsigned long window_bestfit_pre_reject_highatomic;
	/* #57: direct best-fit rejected due to highatomic/reserve context. */
	unsigned long window_bestfit_pre_reject_order;
	/* #57: direct best-fit rejected due to unsupported order/range. */
	unsigned long window_bestfit_pre_reject_no_free_run;
	/* #57: direct best-fit rejected because no safe free run remained. */
	unsigned long window_bestfit_pre_success_in_window;
	/* #59: successful pre-rmqueue allocations validated inside the window. */
	unsigned long window_bestfit_pre_success_outside_window;
	/* #59: selected pre-rmqueue pages rejected for being outside the window. */
	unsigned long window_bestfit_pre_success_managed_zone;
	/* #59: successful pre-rmqueue allocations validated in a managed zone. */
	unsigned long window_bestfit_pre_success_unmanaged_zone;
	/* #59: selected pre-rmqueue pages rejected for unmanaged placement. */
	unsigned long window_bestfit_pre_success_dma_zone;
	/* #59: selected pre-rmqueue pages rejected for DMA/DMA32 placement. */
	unsigned long window_bestfit_pre_success_cma_or_isolate;
	/* #59: selected pre-rmqueue pages rejected due to CMA/isolate state. */
	unsigned long window_bestfit_pre_success_highatomic;
	/* #59: selected pre-rmqueue pages rejected due to highatomic state. */
	unsigned long window_bestfit_pre_success_bad_pageblock;
	/* #59: selected pre-rmqueue pages rejected due to pageblock metadata. */
	unsigned long window_bestfit_pre_success_pfn_invalid;
	/* #59: selected pre-rmqueue pages rejected due to invalid PFN/range. */
	unsigned long window_bestfit_pre_success_check_failed;
	/* #59: selected pre-rmqueue pages rejected by final placement proof. */
	bool window_bestfit_pre_last_success_valid;
	/* #59: true when last pre-rmqueue success state is populated. */
	bool window_bestfit_pre_last_success_in_window;
	/* #59: final in-window proof bit for the last pre-rmqueue success. */
	unsigned long window_bestfit_pre_last_success_pfn;
	/* #59: PFN returned by the last successful pre-rmqueue best-fit. */
	u32 window_bestfit_pre_last_success_start_pb;
	/* #59: first pageblock covered by the last pre-rmqueue success. */
	u32 window_bestfit_pre_last_success_end_pb;
	/* #59: last pageblock covered by the last pre-rmqueue success. */
	unsigned int window_bestfit_pre_last_success_order;
	/* #59: allocation order of the last pre-rmqueue best-fit success. */
	unsigned long bulk_madoki_fail_window_empty;
	/* Bulk refill candidate misses because the Madoki window was empty. */
	unsigned long bulk_madoki_fail_no_extent;
	/* Bulk refill candidate misses because no tracked extent existed. */
	unsigned long bulk_madoki_fail_extent_empty;
	/* Bulk refill candidate misses because tracked extents had no local free candidate. */
	unsigned long bulk_madoki_fail_order_unsupported;
	/* Bulk refill candidate misses because the order is unsupported. */
	unsigned long bulk_madoki_fail_order_too_high;
	/* Bulk refill candidate misses because the order is too high. */
	unsigned long bulk_madoki_fail_zone_or_context_ineligible;
	/* Bulk refill skipped after zone/context eligibility failed. */
	unsigned long bulk_madoki_fail_cma_or_isolate;
	/* Bulk refill candidate rejected due to CMA or isolated pageblock state. */
	unsigned long bulk_madoki_fail_highatomic;
	/* Bulk refill candidate rejected due to highatomic reservation state. */
	unsigned long bulk_madoki_fail_watermark_or_rmqueue;
	/* Bulk refill candidate selected but not allocated by the allocator. */
	unsigned long bulk_madoki_fail_stale_extent;
	/* Bulk refill miss attributed to stale extent metadata. */
	unsigned long bulk_madoki_fail_lock_or_race;
	/* Bulk refill miss attributed to a local race or invalid free-list entry. */
	unsigned long bulk_madoki_fail_unknown;
	/* Bulk refill miss without a more specific cheap attribution. */
	unsigned long bulk_madoki_fail_extent_unsuitable;
	/* Bulk refill miss because local in-window candidates were unsuitable. */
	unsigned long bulk_madoki_success_from_existing_extent;
	/* Bulk refill successes from existing unmovable extent metadata. */
	unsigned long bulk_madoki_success_from_hybrid;
	/* Bulk refill successes from hybrid pageblock state. */
	unsigned long bulk_madoki_success_from_unmovable;
	/* Bulk refill successes from unmovable pageblock state. */
	unsigned long bulk_madoki_success_from_window_free;
	/* Bulk refill successes from in-window free-list candidates. */
	unsigned long bulk_madoki_extent_depleted;
	/* Previously selected bulk refill extent later had no local candidate. */
	unsigned long bulk_madoki_candidate_reuse;
	/* Bulk refill reused the previous candidate extent/range. */
	unsigned long bulk_madoki_refill_batch_partial;
	/* Bulk refill batches partly served by the Madoki-aware source preference. */
	unsigned long bulk_madoki_refill_batch_full;
	/* Bulk refill batches fully served by the Madoki-aware source preference. */
	unsigned long bulk_extent_select_attempt;
	/* Bulk refill candidate selection attempts using local free-list hints. */
	unsigned long bulk_extent_select_success;
	/* Bulk refill candidate selections that found a usable local candidate. */
	unsigned long bulk_extent_select_none;
	/* Bulk refill candidate selections that found no usable local candidate. */
	unsigned long bulk_extent_select_same_as_last;
	/* Bulk refill candidate selections matching the previous selected range. */
	unsigned long bulk_extent_select_after_empty;
	/* Bulk refill candidate selections attempted after a depletion miss. */
	unsigned long bulk_extent_reused_after_depleted;
	/* Bulk refill candidate selections reusing a previously depleted range. */
	unsigned long bulk_extent_selected_has_free_hint;
	/* Selected bulk candidates backed by a local free-list hint. */
	unsigned long bulk_extent_selected_no_free_hint;
	/* Bulk misses where no local free-list hint was visible. */
	unsigned long bulk_extent_selected_largest_run_zero;
	/* Bulk misses where the local free-list hint was empty/zero. */
	unsigned long bulk_extent_selected_largest_run_lt_order;
	/* Bulk selections/misses where the hinted run was smaller than requested. */
	unsigned long bulk_extent_selected_largest_run_ge_order;
	/* Bulk selections where the hinted run satisfied the requested order. */
	unsigned long bulk_extent_selected_order0_only;
	/* Bulk selections from order-0 free-list hints. */
	unsigned long bulk_extent_selected_order_gt0_available;
	/* Bulk selections from higher-order free-list hints. */
	unsigned long bulk_extent_depleted_during_batch;
	/* Bulk batches that hit an extent-empty miss after serving pages. */
	unsigned long bulk_extent_depleted_before_batch;
	/* Bulk batches that began with a known depleted extent marker. */
	unsigned long bulk_extent_partial_batch_then_empty;
	/* Bulk batches that partially succeeded before an extent-empty miss. */
	unsigned long bulk_extent_full_batch_success;
	/* Bulk batches fully served by Madoki-aware refill diagnostics. */
	unsigned long bulk_extent_partial_batch_fallback;
	/* Bulk batches that partially succeeded then fell back to Linux. */
	unsigned long bulk_extent_stale_detected;
	/* Bulk misses where stale extent/window metadata was detected. */
	unsigned long bulk_extent_stale_after_success;
	/* Bulk successes that occurred while extent metadata was dirty. */
	unsigned long bulk_extent_stale_after_free_hint;
	/* Bulk stale misses that still observed a local free-list hint. */
	unsigned long bulk_extent_stale_removed;
	/* Stale extent metadata removals observed by diagnostics. */
	unsigned long bulk_extent_stale_left_in_tree;
	/* Stale extent metadata left in the passive tree. */
	unsigned long bulk_extent_empty_left_in_tree;
	/* Empty extent metadata left in the passive tree. */
	unsigned long bulk_extent_empty_removed;
	/* Empty extent metadata removals observed by diagnostics. */
	unsigned long bulk_extent_refresh_needed;
	/* Bulk diagnostics observed stale/empty metadata needing refresh. */
	unsigned long bulk_fail_empty_true_no_free;
	/* Extent-empty misses with no local free hint in the scanned range. */
	unsigned long bulk_fail_empty_largest_run_zero;
	/* Extent-empty misses attributed to zero local run. */
	unsigned long bulk_fail_empty_order_mismatch;
	/* Extent-empty misses attributed to requested-order mismatch. */
	unsigned long bulk_fail_empty_wrong_migratetype;
	/* Extent-empty misses attributed to unsuitable migratetype metadata. */
	unsigned long bulk_fail_empty_batch_depleted;
	/* Extent-empty misses after the current/previous batch depleted a range. */
	unsigned long bulk_fail_empty_reused_depleted_extent;
	/* Extent-empty misses that reused a previously depleted range. */
	unsigned long bulk_fail_stale_metadata;
	/* Stale-extent misses attributed to dirty passive metadata. */
	unsigned long bulk_fail_stale_race;
	/* Stale-extent misses attributed to a local race/invalid free hint. */
	unsigned long bulk_fail_stale_wrong_migratetype;
	/* Stale-extent misses attributed to stale migratetype metadata. */
	unsigned long bulk_fail_stale_rmqueue_failed;
	/* Stale-extent misses after allocator/rmqueue failure. */
	unsigned long bulk_fail_unknown;
	/* Bulk extent-empty/stale misses without a more specific attribution. */
	unsigned long bulk_batch_requested_pages;
	/* Base pages requested by Madoki-aware bulk refill batches. */
	unsigned long bulk_batch_served_pages;
	/* Base pages served by Madoki-aware bulk refill batches. */
	unsigned long bulk_batch_unserved_pages;
	/* Base pages not served by Madoki-aware bulk refill batches. */
	unsigned long bulk_batch_full_success;
	/* Madoki-aware bulk batches with all requested pages served. */
	unsigned long bulk_batch_partial_success;
	/* Madoki-aware bulk batches with partial Madoki service. */
	unsigned long bulk_batch_zero_success;
	/* Madoki-aware bulk batches with zero Madoki service. */
	unsigned long bulk_extent_empty_invalidated;
	/* Confirmed empty bulk extents marked temporarily unusable. */
	unsigned long bulk_extent_stale_invalidated;
	/* Confirmed stale bulk extents marked temporarily unusable. */
	unsigned long bulk_extent_invalidate_failed;
	/* Bulk extent invalidation attempts that could not update metadata. */
	unsigned long bulk_extent_invalidate_skipped_no_lock;
	/* Bulk extent invalidation skipped because the required lock was absent. */
	unsigned long bulk_extent_invalidate_skipped_not_tracked;
	/* Bulk extent invalidation skipped because no tracked interval covered it. */
	unsigned long bulk_extent_invalidate_skipped_race;
	/* Bulk extent invalidation skipped because metadata already changed. */
	unsigned long bulk_extent_invalidate_removed;
	/* Bulk extent invalidations that removed an interval node. */
	unsigned long bulk_extent_invalidate_marked_unusable;
	/* Bulk extent invalidations that marked an interval temporarily unusable. */
	unsigned long bulk_extent_invalidate_shrunk;
	/* Bulk extent invalidations that shrank an interval. */
	unsigned long bulk_extent_invalidate_split;
	/* Bulk extent invalidations that split an interval. */
	unsigned long bulk_extent_reselect_after_invalidate;
	/* Bulk candidates selected despite matching a previously invalidated extent. */
	unsigned long bulk_extent_selected_invalidated;
	/* Bulk candidates selected despite invalidated extent metadata. */
	unsigned long bulk_extent_selected_unusable;
	/* Bulk candidates selected despite unusable extent metadata. */
	unsigned long bulk_extent_selected_stale;
	/* Bulk candidates selected despite stale extent metadata. */
	unsigned long bulk_extent_selected_empty;
	/* Bulk candidates selected despite empty extent metadata. */
	unsigned long bulk_extent_candidate_skipped_invalidated;
	/* Bulk candidates skipped because they matched invalidated metadata. */
	unsigned long bulk_extent_candidate_skipped_unusable;
	/* Bulk candidates skipped because they matched unusable metadata. */
	unsigned long bulk_extent_candidate_skipped_stale;
	/* Bulk candidates skipped because they matched stale metadata. */
	unsigned long bulk_extent_candidate_skipped_empty;
	/* Bulk candidates skipped because they matched empty metadata. */
	unsigned long bulk_extent_stale_invalidate_attempt;
	/* Stale extent invalidation attempts from bulk refill diagnostics. */
	unsigned long bulk_extent_stale_invalidate_success;
	/* Stale extent invalidation attempts that made metadata unselectable. */
	unsigned long bulk_extent_stale_invalidate_failed_lock;
	/* Stale extent invalidations that could not take the required lock. */
	unsigned long bulk_extent_stale_invalidate_failed_not_found;
	/* Stale extent invalidations with no matching interval node. */
	unsigned long bulk_extent_stale_mark_unusable;
	/* Stale extent invalidations that marked an interval unusable. */
	unsigned long bulk_extent_stale_invalidate_skipped;
	/* Stale extent invalidation attempts skipped without a metadata update. */
	unsigned long bulk_extent_empty_invalidate_attempt;
	/* Empty extent invalidation attempts from bulk refill diagnostics. */
	unsigned long bulk_extent_empty_invalidate_success;
	/* Empty extent invalidation attempts that made metadata unselectable. */
	unsigned long bulk_extent_tree_remove_success;
	/* Bulk extent invalidations that unlinked an interval from addr_tree. */
	unsigned long bulk_extent_tree_remove_failed;
	/* Bulk extent invalidations that failed to unlink an interval. */
	unsigned long bulk_extent_unusable_still_linked;
	/* Bulk-unusable intervals intentionally left linked but unselectable. */
	unsigned long bulk_extent_invalidated_still_selectable;
	/* Bulk candidates selected after matching invalidated/unusable metadata. */
	unsigned long bulk_extent_reselect_success;
	/* Bulk selections that found usable supply after a prior invalidation. */
	unsigned long bulk_extent_reselect_failed;
	/* Bulk selections that still found no usable supply after invalidation. */
	bool bulk_madoki_last_candidate_valid;
	/* True when the previous bulk refill candidate range is cached. */
	u32 bulk_madoki_last_candidate_start_pb;
	/* Cached start pageblock for cheap candidate reuse/depletion attribution. */
	u32 bulk_madoki_last_candidate_end_pb;
	/* Cached end pageblock for cheap candidate reuse/depletion attribution. */
	bool bulk_madoki_last_depleted_valid;
	/* True when diagnostics remember the last depleted candidate range. */
	u32 bulk_madoki_last_depleted_start_pb;
	/* Cached start pageblock for the last depleted candidate range. */
	u32 bulk_madoki_last_depleted_end_pb;
	/* Cached end pageblock for the last depleted candidate range. */
	bool bulk_madoki_last_invalidated_valid;
	/* True when diagnostics remember the last invalidated bulk extent. */
	u32 bulk_madoki_last_invalidated_start_pb;
	/* Cached start pageblock for the last invalidated bulk extent. */
	u32 bulk_madoki_last_invalidated_end_pb;
	/* Cached end pageblock for the last invalidated bulk extent. */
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
	u64 bounds_transaction_next_id;
	/* #73AB: next unique bounds transaction identity. */
	u64 bounds_eventlog_next_seq;
	/* #73AB: next bounded bounds-event sequence. */
	u32 bounds_eventlog_head;
	/* #73AB: insertion cursor for the bounded bounds-event ring. */
	u32 bounds_eventlog_count;
	/* #73AB: populated entries in the bounded bounds-event ring. */
	struct madoki_bounds_event bounds_eventlog[MADOKI_BOUNDS_EVENT_SLOTS];
	/* #73AB: bounded ring of window-bounds transaction outcomes. */
	unsigned long bounds_transaction_total;
	/* #73AB: all attributed bounds transaction outcomes. */
	unsigned long bounds_outcome_committed;
	/* #73AB: transactions that committed public bounds. */
	unsigned long bounds_outcome_refused;
	/* #73AB: attributed refusals before public publication. */
	unsigned long bounds_outcome_rolled_back;
	/* #73AB: attributed rollback-restore outcomes. */
	unsigned long bounds_outcome_no_change;
	/* #73AB: attributed transactions leaving public bounds unchanged. */
	unsigned long bounds_commit_total;
	/* #73AB: committed public bounds mutations. */
	unsigned long bounds_commit_reason_init_adoption;
	/* #73AB: committed initialization/adoption bounds mutations. */
	unsigned long bounds_commit_reason_anchor_rebase;
	/* #73AB: committed anchor-refresh/rebase bounds mutations. */
	unsigned long bounds_commit_reason_exact_expand;
	/* #73AB: committed exact expansion bounds mutations. */
	unsigned long bounds_commit_reason_normal_shrink;
	/* #73AB: committed normal shrink bounds mutations. */
	unsigned long bounds_commit_reason_reset_disable;
	/* #73AB: committed reset/disable bounds mutations. */
	unsigned long bounds_commit_reason_manual_debug;
	/* #73AB: committed deterministic/manual/debug bounds mutations. */
	unsigned long bounds_commit_reason_rollback;
	/* #73AB: committed rollback-restore bounds mutations. */
	unsigned long bounds_change_unattributed;
	/* #73AB: bounds outcomes without a recognized reason. */
	unsigned long bounds_change_duplicate_reason;
	/* #73AB: impossible multi-reason transaction attribution. */
	unsigned long bounds_change_invalid_generation;
	/* #73AB: non-monotonic bounds generation or cache epoch. */
	unsigned long bounds_change_invalid_zone;
	/* #73AB: transactions for unmanaged or invalid zones. */
	unsigned long bounds_change_invalid_interval;
	/* #73AB: transactions with malformed public intervals. */
	unsigned long bounds_change_event_dropped;
	/* #73AB: bounded bounds-event ring overwrites. */
	unsigned long bounds_change_summary_mismatch;
	/* #73AB: transaction/outcome/commit reconciliation failures. */
	unsigned long provisional_bounds_published_before_transaction_commit;
	/* #73AB: public bounds changed without an attributed commit event. */
	unsigned long window_expand_attempted;
	/* #47: conservative boundary expansion attempts before safe fallback. */
	unsigned long window_expand_attempts;
	/* Number of bounded window expansion attempts on real alloc paths. */
	unsigned long window_expand_success;
	/* Number of window expansions that updated the mirrored bounds. */
	unsigned long window_expand_failed;
	/* #47: conservative boundary expansion attempts that found no page. */
	unsigned long window_expand_fail_no_candidate;
	/* Expansion attempts that found no safe adjacent candidate block. */
	unsigned long window_expand_fail_unsafe;
	/* Expansion attempts rejected because the boundary path was unsafe. */
	unsigned long window_expand_left_success;
	/* #47: successful expansions at the left boundary. */
	unsigned long window_expand_right_success;
	/* #47: successful expansions at the right boundary. */
	unsigned long window_expand_no_left_candidate;
	/* #47: attempts with no safe left boundary candidate. */
	unsigned long window_expand_no_right_candidate;
	/* #47: attempts with no safe right boundary candidate. */
	unsigned long window_expand_left_boundary_eligible;
	/* #71C5: failed attempts with eligible immediate left boundary. */
	unsigned long window_expand_right_boundary_eligible;
	/* #71C5: failed attempts with eligible immediate right boundary. */
	unsigned long window_expand_left_boundary_not_eligible;
	/* #71C5: failed attempts with ineligible immediate left boundary. */
	unsigned long window_expand_right_boundary_not_eligible;
	/* #71C5: failed attempts with ineligible immediate right boundary. */
	unsigned long window_expand_left_boundary_free;
	/* #71C5: failed attempts with buddy page on immediate left boundary. */
	unsigned long window_expand_right_boundary_free;
	/* #71C5: failed attempts with buddy page on immediate right boundary. */
	unsigned long window_expand_left_boundary_not_free;
	/* #71C5: failed attempts with no buddy page on immediate left boundary. */
	unsigned long window_expand_right_boundary_not_free;
	/* #71C5: failed attempts with no buddy page on immediate right boundary. */
	unsigned long window_expand_left_eligible_free;
	/* #71C5: failed attempts with eligible and free immediate left boundary. */
	unsigned long window_expand_right_eligible_free;
	/* #71C5: failed attempts with eligible and free immediate right boundary. */
	unsigned long window_expand_left_eligible_not_free;
	/* #71C5: failed attempts with eligible but not free left boundary. */
	unsigned long window_expand_right_eligible_not_free;
	/* #71C5: failed attempts with eligible but not free right boundary. */
	unsigned long window_expand_scan_seen_left;
	/* #71C5: attempts whose scanned free-list prefix had a left candidate. */
	unsigned long window_expand_scan_seen_right;
	/* #71C5: attempts whose scanned free-list prefix had a right candidate. */
	unsigned long window_expand_scan_seen_nonboundary;
	/* #71C5: attempts whose scanned prefix had non-adjacent candidates. */
	unsigned long window_expand_scan_reject_not_boundary;
	/* #71C5: attempts with a scanned candidate rejected as non-boundary. */
	unsigned long window_expand_scan_reject_not_clean;
	/* #71C5: attempts with a scanned candidate rejected as not clean. */
	unsigned long window_expand_scan_reject_special;
	/* #71C5: attempts with a scanned candidate rejected as special. */
	unsigned long window_expand_scan_reject_zone_boundary;
	/* #71C5: attempts with a scanned candidate rejected at zone boundary. */
	unsigned long window_expand_scan_checked;
	/* #73A: boundary pageblocks checked by bounded outward resize scan. */
	unsigned long window_expand_skip_not_free;
	/* #73A: checked expansion candidates without a suitable free buddy. */
	unsigned long window_expand_skip_not_eligible;
	/* #73A: checked expansion candidates rejected by ordinary eligibility. */
	unsigned long window_expand_skip_zone_or_range;
	/* #73A: checked expansion candidates outside the managed zone/range. */
	unsigned long window_expand_skip_contains_movable;
	/* #73A: checked candidates that appear to contain live movable pages. */
	unsigned long window_expand_skip_contains_unmovable;
	/* #73A: checked candidates that contain unmovable/hybrid state. */
	unsigned long window_expand_skip_guard_conflict;
	/* #73A: checked candidates rejected by CMA/isolate/highatomic guards. */
	unsigned long window_expand_scan_depth_total;
	/* #73A: sum of checked boundary scan distances. */
	unsigned long window_expand_boundary_candidate_checked;
	/* #71C6: immediate boundary candidates checked after scan miss. */
	unsigned long window_expand_boundary_candidate_eligible;
	/* #71C6: immediate boundary candidates passing expand policy. */
	unsigned long window_expand_boundary_candidate_free_suitable;
	/* #73F: boundary candidates with usable buddy order >= request order. */
	unsigned long window_expand_boundary_candidate_selected;
	/* #73F: usable boundary candidates selected for counted expansion. */
	unsigned long window_expand_boundary_candidate_reject_no_boundary;
	/* #71C6: candidate checks skipped because no adjacent boundary exists. */
	unsigned long window_expand_boundary_candidate_reject_not_eligible;
	/* #71C6: immediate boundary failed expand policy. */
	unsigned long window_expand_boundary_candidate_reject_wrong_migratetype;
	/* #73F: suitable-order boundary buddy was on the wrong free list. */
	unsigned long window_expand_boundary_candidate_reject_no_suitable_buddy;
	/* #73F: no free buddy with order >= request in an eligible boundary. */
	unsigned long window_expand_boundary_candidate_reject_cross_pageblock_buddy;
	/* #73G: suitable buddy crossed outside the single target pageblock. */
	unsigned long window_expand_boundary_candidate_reject_order_gt_pageblock;
	/* #73G: requested/selected boundary buddy order exceeded pageblock order. */
	unsigned long window_expand_boundary_candidate_reject_wrong_mt;
	/* #73G: contained suitable buddy existed only on the wrong migratetype. */
	unsigned long window_expand_boundary_candidate_reject_not_clean_movable;
	/* #73G: immediate boundary was not clean MOVABLE. */
	unsigned long window_expand_boundary_candidate_reject_no_contained_buddy;
	/* #73G: no pageblock-contained MOVABLE buddy satisfied the request. */
	unsigned long window_expand_boundary_candidate_contained_buddy_suitable;
	/* #73G: contained MOVABLE buddy order >= request was selected. */
	unsigned long window_expand_boundary_success;
	/* #71C6: counted expansions selected by immediate boundary lookup. */
	unsigned long window_expand_boundary_reprotect_reached;
	/* #71C6: re-protect path reached after boundary candidate success. */
	unsigned long window_expand_boundary_prepare_attempted;
	/* #71C7: explicit immediate-boundary preparation attempts. */
	unsigned long window_expand_boundary_prepare_selected;
	/* #73B: preparation attempts that selected a bounded boundary block. */
	unsigned long window_expand_boundary_prepare_no_candidate;
	/* #73B: preparation attempts with no bounded movable-clean candidate. */
	unsigned long window_expand_boundary_prepare_success;
	/* #71C7: preparations ending with an exact full-boundary buddy. */
	unsigned long window_expand_boundary_prepare_no_boundary;
	/* #71C7: preparation skipped because no adjacent boundary exists. */
	unsigned long window_expand_boundary_prepare_not_eligible;
	/* #71C7: preparation target failed expansion policy. */
	unsigned long window_expand_boundary_prepare_has_unmovable;
	/* #71C7: preparation target contained non-migratable pages. */
	unsigned long window_expand_boundary_prepare_skip_contains_unmovable;
	/* #73B: bounded preparation candidates skipped for unmovable content. */
	unsigned long window_expand_boundary_prepare_skip_special;
	/* #73B: bounded preparation candidates skipped for special migratetype. */
	unsigned long window_expand_boundary_prepare_no_movable_source;
	/* #71C7: preparation target had no movable source pages. */
	unsigned long window_expand_boundary_prepare_movable_pages_seen;
	/* #73B: movable base pages observed in selected preparation targets. */
	unsigned long window_expand_boundary_prepare_migrate_attempted;
	/* #71C7: base pages submitted to boundary preparation migration. */
	unsigned long window_expand_boundary_prepare_migrate_success;
	/* #71C7: base pages migrated by boundary preparation. */
	unsigned long window_expand_boundary_prepare_migrate_failed;
	/* #71C7: base pages left after boundary preparation migration. */
	unsigned long window_expand_boundary_prepare_no_target;
	/* #73B: preparation batches without enough outside-window targets. */
	unsigned long window_expand_boundary_prepare_budget_exhausted;
	/* #73B: preparation attempts stopped by the configured page budget. */
	unsigned long window_expand_boundary_prepare_exact_buddy_before;
	/* #71C7: attempts where target already had exact MOVABLE buddy. */
	unsigned long window_expand_boundary_prepare_exact_buddy_after;
	/* #71C7: attempts ending with exact MOVABLE buddy. */
	unsigned long window_expand_boundary_prepare_largest_order_before;
	/* #73B: largest buddy order before most recent preparation. */
	unsigned long window_expand_boundary_prepare_largest_order_after;
	/* #73B: largest buddy order after most recent preparation. */
	unsigned long window_expand_boundary_prepare_wrong_migratetype_after;
	/* #71C7: attempts ending with full buddy on wrong migratetype. */
	unsigned long window_expand_boundary_prepare_order_mismatch_after;
	/* #71C7: attempts ending with free buddies but no full-boundary buddy. */
	unsigned long window_expand_boundary_prepare_order_before
		[MADOKI_BOUNDARY_PREPARE_ORDER_SLOTS];
	/* #71C7: before-preparation buddy order histogram. */
	unsigned long window_expand_boundary_prepare_order_after
		[MADOKI_BOUNDARY_PREPARE_ORDER_SLOTS];
	/* #71C7: after-preparation buddy order histogram. */
	u32 window_expand_boundary_prepare_last_pb;
	/* #71C7: most recent prepared boundary pageblock. */
	u32 window_expand_boundary_prepare_free_before;
	/* #71C7: free base pages before most recent preparation. */
	u32 window_expand_boundary_prepare_free_after;
	/* #71C7: free base pages after most recent preparation. */
	u32 window_expand_boundary_prepare_movable_before;
	/* #71C7: movable base pages before most recent preparation. */
	u32 window_expand_boundary_prepare_movable_after;
	/* #71C7: movable base pages after most recent preparation. */
	u32 window_expand_boundary_prepare_unmovable_before;
	/* #71C7: unmovable base pages before most recent preparation. */
	u32 window_expand_boundary_prepare_unmovable_after;
	/* #71C7: unmovable base pages after most recent preparation. */
	int window_expand_boundary_prepare_mt_before;
	/* #71C7: pageblock migratetype before most recent preparation. */
	int window_expand_boundary_prepare_mt_after;
	/* #71C7: pageblock migratetype after most recent preparation. */
	unsigned long window_expand_boundary_drain_attempted;
	/* #71C8: explicit repeated boundary drain attempts. */
	unsigned long window_expand_boundary_drain_success;
	/* #71C8: drain attempts ending with exact MOVABLE buddy. */
	unsigned long window_expand_boundary_drain_failed;
	/* #71C8: drain attempts ending without exact buddy. */
	unsigned long window_expand_boundary_drain_budget_exhausted;
	/* #71C8: drain attempts stopped by bounded budget. */
	unsigned long window_expand_boundary_drain_no_boundary;
	/* #71C8: drain attempts with no adjacent boundary. */
	unsigned long window_expand_boundary_drain_not_eligible;
	/* #71C8: drain targets failing expansion policy. */
	unsigned long window_expand_boundary_drain_exact_buddy_before;
	/* #71C8: drain attempts starting with exact MOVABLE buddy. */
	unsigned long window_expand_boundary_drain_exact_buddy_after;
	/* #71C8: drain attempts ending with exact MOVABLE buddy. */
	unsigned long window_expand_boundary_drain_largest_order_before;
	/* #71C8: largest buddy order before most recent drain. */
	unsigned long window_expand_boundary_drain_largest_order_after;
	/* #71C8: largest buddy order after most recent drain. */
	unsigned long window_expand_boundary_drain_batches;
	/* #71C8: migration batches run by repeated drain. */
	unsigned long window_expand_boundary_drain_migrate_attempted;
	/* #71C8: pages submitted to repeated boundary drain migration. */
	unsigned long window_expand_boundary_drain_migrate_success;
	/* #71C8: pages migrated by repeated boundary drain. */
	unsigned long window_expand_boundary_drain_migrate_failed;
	/* #71C8: pages left after repeated boundary drain migration. */
	unsigned long window_expand_boundary_drain_putback;
	/* #71C8: pages put back after repeated boundary drain migration. */
	unsigned long window_expand_boundary_drain_no_target;
	/* #71C8: drain batches without enough outside targets. */
	unsigned long window_expand_boundary_drain_target_excluded;
	/* #71C8: drain attempts excluding the target boundary. */
	unsigned long window_expand_boundary_drain_order_mismatch_after;
	/* #71C8: drains ending with free pages but no exact buddy. */
	unsigned long window_expand_boundary_drain_wrong_migratetype_after;
	/* #71C8: drains ending with full buddy on wrong migratetype. */
	unsigned long window_expand_boundary_drain_residual_unsafe_after;
	/* #71C8: drains ending with unsafe residual pages. */
	unsigned long window_expand_boundary_thp_seen;
	/* #71C9: boundary drain targets containing THP/large folios. */
	unsigned long window_expand_boundary_thp_full_pageblock;
	/* #71C9: THP targets fully occupying one boundary pageblock. */
	unsigned long window_expand_boundary_thp_partial;
	/* #71C9: THP targets not fully occupying one boundary pageblock. */
	unsigned long window_expand_boundary_thp_cross_boundary;
	/* #71C9: THP folios crossing the immediate boundary pageblock. */
	unsigned long window_expand_boundary_thp_dirty_writeback;
	/* #71C9: THP drain rejected due to dirty/writeback folios. */
	unsigned long window_expand_boundary_thp_pinned;
	/* #71C9: THP drain rejected due to possibly pinned folios. */
	unsigned long window_expand_boundary_thp_unevictable;
	/* #71C9: THP drain rejected due to unevictable folios. */
	unsigned long window_expand_boundary_thp_isolated;
	/* #71C9: THP drain rejected due to already isolated folios. */
	unsigned long window_expand_boundary_thp_unsafe;
	/* #71C9: THP drain rejected by conservative safety checks. */
	unsigned long window_expand_boundary_thp_migrate_attempted;
	/* #71C9: THP/large-folio pages submitted to whole-folio migration. */
	unsigned long window_expand_boundary_thp_migrate_success;
	/* #71C9: THP/large-folio pages migrated as whole folios. */
	unsigned long window_expand_boundary_thp_migrate_failed;
	/* #71C9: THP/large-folio pages left after whole-folio migration. */
	unsigned long window_expand_boundary_thp_migrate_no_target;
	/* #71C9: THP migration attempts without a safe outside target. */
	unsigned long window_expand_boundary_thp_migrate_putback;
	/* #71C9: THP/large-folio pages put back after migration failure. */
	unsigned long window_expand_boundary_thp_split_attempted;
	/* #71C9: THP split fallback attempts. */
	unsigned long window_expand_boundary_thp_split_success;
	/* #71C9: THP split fallback successes. */
	unsigned long window_expand_boundary_thp_split_failed;
	/* #71C9: THP split fallback failures. */
	unsigned long window_expand_boundary_thp_split_rejected;
	/* #71C9: THP split fallback safety rejections. */
	unsigned long window_expand_boundary_thp_exact_buddy_after;
	/* #71C9: THP actions ending with an exact MOVABLE buddy. */
	unsigned long window_expand_boundary_thp_order_mismatch_after;
	/* #71C9: THP actions ending with free pages but no exact buddy. */
	unsigned long window_expand_boundary_thp_residual_after;
	/* #71C9: THP actions ending with residual unsafe pages. */
	struct madoki_boundary_pending_exact window_expand_boundary_pending_exact;
	struct madoki_boundary_selector_trace window_expand_boundary_selector_trace;
	unsigned long window_expand_boundary_pending_exact_recorded;
	/* #71C10: exact boundary buddies recorded after successful drain. */
	unsigned long window_expand_boundary_pending_exact_left;
	/* #71C10: pending exact records formed on the left boundary. */
	unsigned long window_expand_boundary_pending_exact_right;
	/* #71C10: pending exact records formed on the right boundary. */
	unsigned long window_expand_boundary_pending_exact_overwritten;
	/* #71C10: pending exact records replaced before consumption/loss. */
	unsigned long window_expand_boundary_pending_exact_cleared;
	/* #71C10: pending exact records cleared after selection or loss. */
	unsigned long window_expand_boundary_pending_exact_refused_live;
	/* #73AA: live pending exact records left intact instead of overwritten. */
	unsigned long window_expand_boundary_handoff_checked;
	/* #71C10: pending exact records revalidated before selection/handoff. */
	unsigned long window_expand_boundary_handoff_still_adjacent;
	/* #71C10: pending exact record remained an immediate boundary. */
	unsigned long window_expand_boundary_handoff_lost_not_adjacent;
	/* #71C10: pending exact record lost adjacency before selection. */
	unsigned long window_expand_boundary_handoff_lost_expired;
	/* #73AA: pending exact record expired before selection. */
	unsigned long window_expand_boundary_handoff_lost_generation;
	/* #73AA: pending exact record lost its source window generation. */
	unsigned long window_expand_boundary_handoff_lost_not_buddy;
	/* #71C10: pending exact record no longer PageBuddy. */
	unsigned long window_expand_boundary_handoff_lost_wrong_order;
	/* #71C10: pending exact record changed buddy order. */
	unsigned long window_expand_boundary_handoff_lost_wrong_migratetype;
	/* #71C10: pending exact record changed migratetype. */
	unsigned long window_expand_boundary_handoff_lost_not_on_freelist;
	/* #71C10: pending exact record absent from expected free list. */
	unsigned long window_expand_boundary_handoff_reject_policy;
	/* #71C10: pending exact record failed expansion policy. */
	unsigned long window_expand_boundary_handoff_reject_special_mt;
	/* #71C10: pending exact record had CMA/ISOLATE/HIGHATOMIC type. */
	unsigned long window_expand_boundary_selector_pending_seen;
	/* #71C10: selector/consume handoff observed a pending record. */
	unsigned long window_expand_boundary_selector_pending_matched;
	/* #71C10: pending record matched active boundary/order/migratetype. */
	unsigned long window_expand_boundary_selector_pending_order_mismatch;
	/* #71C10: pending record order did not match active order. */
	unsigned long window_expand_boundary_selector_pending_mt_mismatch;
	/* #71C10: pending record migratetype did not match active migratetype. */
	unsigned long window_expand_boundary_selector_pending_not_immediate;
	/* #71C10: pending record was not the active immediate boundary. */
	unsigned long window_expand_boundary_selector_pending_lost_before_select;
	/* #71C10: pending record was invalid before selection. */
	unsigned long window_expand_boundary_selector_pending_selected;
	/* #71C10: pending exact record was selected by boundary expansion. */
	unsigned long window_expand_boundary_consume_attempted;
	/* #71C10: explicit consume trigger attempts. */
	unsigned long window_expand_boundary_consume_alloc_success;
	/* #71C10: explicit consume trigger allocation successes. */
	unsigned long window_expand_boundary_consume_alloc_failed;
	/* #71C10: explicit consume trigger allocation failures. */
	unsigned long window_expand_retry_after_prepare;
	/* #73B: explicit expansion retries after prepared boundary handoff. */
	unsigned long window_expand_success_after_prepare;
	/* #73B: normal expansion successes selected from prepared boundary state. */
	unsigned long window_expand_prepare_success_but_retry_failed;
	/* #73B: prepared boundary records whose explicit retry failed. */
	unsigned long window_expand_retry_failed_no_buddy;
	/* #73B: explicit prepared-boundary retry failed to allocate a buddy. */
	unsigned long window_expand_retry_failed_not_eligible;
	/* #73B: prepared boundary was no longer eligible at retry time. */
	unsigned long window_expand_target_selected;
	/* #73C: outside-window free target selected for expansion. */
	unsigned long window_expand_bounds_updated_before_alloc;
	/* #73C: window bounds updated before committing an expanded allocation. */
	unsigned long window_expand_alloc_after_bounds_success;
	/* #73C: expanded allocations committed after bounds update. */
	unsigned long window_expand_alloc_after_bounds_failed;
	/* #73C: expanded target allocation failed after bounds update. */
	unsigned long window_expand_bounds_rollback;
	/* #73G: expansion attempts that chose rollback after bounds update. */
	unsigned long window_expand_bounds_rollback_success;
	/* #73G: bounds rollback attempts that restored metadata cleanly. */
	unsigned long window_expand_bounds_rollback_failed;
	/* #73G: bounds rollback attempts that left repair to metadata rebuild. */
	unsigned long window_expand_metadata_attach_success;
	/* #73G: newly expanded pageblock became valid unmovable metadata supply. */
	unsigned long window_expand_metadata_attach_failed;
	/* #73G: expanded pageblock stayed non-supply after bounds update. */
	unsigned long window_expand_selected_alloc_wrong_pageblock;
	/* #73G: returned expanded allocation was outside selected target block. */
	unsigned long window_expand_selected_alloc_failed_after_bounds;
	/* #73G: selected target was unavailable after bounds update/repair. */
	unsigned long window_expand_selected_order_gt_request;
	/* #73H: expanded allocation selected a larger buddy than requested. */
	unsigned long window_expand_selected_order_eq_request;
	/* #73H: expanded allocation selected exactly the requested order. */
	unsigned long window_expand_selected_order_lt_request;
	/* #73H: expanded allocation selected a smaller buddy than requested. */
	unsigned long window_expand_event_seq;
	/* #73H: successful active expansion event sequence after reset/boot. */
	u32 window_expand_last_trigger_phase;
	/* #73H: trigger phase recorded for the most recent active expansion. */
	unsigned long window_expand_success_seed_phase;
	/* #73H: active expansion successes while marked as seed phase. */
	unsigned long window_expand_success_workload_phase;
	/* #73H: active expansion successes while marked as workload phase. */
	unsigned long window_expand_success_debug_trigger_phase;
	/* #73H: active expansion successes while marked as debug trigger. */
	unsigned long window_expand_counters_reset_after_seed;
	/* #73H: post-seed expansion counter resets. */
	unsigned long window_expand_blocks_before;
	/* #73H: suitable metadata pageblocks before last expansion append. */
	unsigned long window_expand_blocks_after;
	/* #73H: suitable metadata pageblocks after last expansion append. */
	unsigned long window_expand_extents_before;
	/* #73H: suitable metadata extents before last expansion append. */
	unsigned long window_expand_extents_after;
	/* #73H: suitable metadata extents after last expansion append. */
	u32 window_expand_old_left_pb_before;
	/* #73H: left boundary before last append expansion. */
	u32 window_expand_old_right_pb_before;
	/* #73H: right boundary before last append expansion. */
	u32 window_expand_new_left_pb_after;
	/* #73H: left boundary after last append expansion. */
	u32 window_expand_new_right_pb_after;
	/* #73H: right boundary after last append expansion. */
	unsigned long window_expand_old_metadata_preserved;
	/* #73H: append expansion preserved pre-existing metadata supply. */
	unsigned long window_expand_new_target_metadata_attached;
	/* #73H: append expansion attached metadata to the new target. */
	unsigned long window_expand_remaining_pages_attached;
	/* #73I: residual free pages visible after expanded metadata attach. */
	unsigned long expanded_block_supply_seen;
	/* #73I: expanded pageblock retained reusable free supply. */
	unsigned long expanded_block_supply_consumed;
	/* #73I: later allocation consumed supply from an expanded pageblock. */
	unsigned long allocated_from_expanded_metadata;
	/* #73I: allocation came from metadata attached by expansion. */
	unsigned long allocated_from_previous_expand_supply;
	/* #73I: allocation came from the most recently recorded expanded supply. */
	unsigned long bulk_refill_from_expanded_block_attempted;
	/* #73I: explicit refill attempts against expanded supply. */
	unsigned long bulk_refill_from_expanded_block_success;
	/* #73I: explicit refill successes against expanded supply. */
	unsigned long bulk_refill_from_expanded_block_pages;
	/* #73I: pages consumed by explicit refill from expanded supply. */
	u32 window_expand_previous_supply_start_pb;
	/* #73I: first pageblock of latest expanded supply with residual pages. */
	u32 window_expand_previous_supply_end_pb;
	/* #73I: last pageblock of latest expanded supply with residual pages. */
	u32 window_expand_last_consumed_supply_start_pb;
	/* #73I: first pageblock of latest expanded supply consumption. */
	u32 window_expand_last_consumed_supply_end_pb;
	/* #73I: last pageblock of latest expanded supply consumption. */
	u32 window_expand_last_target_pb;
	/* #73G: most recent selected expansion target pageblock. */
	u32 window_expand_last_buddy_order;
	/* #73G: most recent selected contained buddy order. */
	u32 window_expand_last_requested_order;
	/* #73H: allocation order that requested the most recent expansion. */
	u32 window_expand_last_selected_order;
	/* #73H: buddy order selected for the most recent expansion. */
	u32 window_expand_last_buddy_start_pb;
	/* #73G: most recent selected buddy start pageblock. */
	u32 window_expand_last_buddy_end_pb;
	/* #73G: most recent selected buddy end pageblock. */
	u32 window_expand_last_selected_start_pb;
	/* #73H: most recent selected buddy start pageblock. */
	u32 window_expand_last_selected_end_pb;
	/* #73H: most recent selected buddy end pageblock. */
	u32 window_expand_last_right_pb_before;
	/* #73G: right boundary before most recent right expansion. */
	u32 window_expand_last_right_pb_after;
	/* #73G: right boundary after most recent right expansion. */
	unsigned long window_expand_last_target_start_pfn;
	/* #73G: selected target start PFN. */
	unsigned long window_expand_last_target_end_pfn;
	/* #73G: selected target end PFN. */
	unsigned long window_expand_last_selected_start_pfn;
	/* #73H: selected buddy start PFN for the most recent expansion. */
	unsigned long window_expand_last_selected_end_pfn;
	/* #73H: selected buddy end PFN for the most recent expansion. */
	unsigned long window_expand_last_alloc_pfn;
	/* #73G: PFN returned by most recent expanded allocation. */
	bool window_expand_last_alloc_in_selected_pageblock;
	/* #73G: most recent expanded allocation stayed inside selected block. */
	unsigned long window_expand_crossed_movable_pageblocks;
	/* #73C: MOVABLE-clean intermediate pageblocks crossed by expansion. */
	unsigned long window_expand_reject_intermediate_unmovable;
	/* #73C: expansion rejected by intermediate hybrid/unmovable pageblocks. */
	unsigned long window_expand_reject_intermediate_special;
	/* #73C: expansion rejected by intermediate special migratetype pageblocks. */
	unsigned long window_unmovable_alloc_outside_before_expand_violation;
	/* #73C: unmovable allocation committed outside the window before expand. */
	unsigned long window_unmovable_alloc_outside_after_expand_success;
	/* #73C: outside target committed only after successful window expansion. */
	unsigned long window_expand_intermediate_checked;
	/* #73D: newly covered intermediate pageblocks classified for expansion. */
	unsigned long window_expand_intermediate_crossed_movable_clean;
	/* #73D: logical expansion crossed MOVABLE-clean intermediates. */
	unsigned long window_expand_intermediate_crossed_hybrid;
	/* #73D: logical expansion crossed hybrid intermediates. */
	unsigned long window_expand_intermediate_crossed_unmovable;
	/* #73D: logical expansion crossed unmovable intermediates. */
	unsigned long window_expand_intermediate_crossed_reclaimable;
	/* #73D: logical expansion crossed reclaimable intermediates. */
	unsigned long window_expand_intermediate_reject_special;
	/* #73D: logical expansion rejected a special intermediate. */
	unsigned long window_expand_intermediate_reject_zone;
	/* #73D: logical expansion rejected an out-of-zone intermediate. */
	unsigned long window_expand_intermediate_reject_unmanaged;
	/* #73D: logical expansion rejected an unmanaged intermediate. */
	unsigned long window_expand_inventory_runs;
	/* #73E: read-only expansion target inventory reports generated. */
	unsigned long window_expand_inventory_left_checked;
	/* #73E: left-side inventory pageblocks checked. */
	unsigned long window_expand_inventory_right_checked;
	/* #73E: right-side inventory pageblocks checked. */
	unsigned long window_expand_inventory_nearest_distance;
	/* #73E: most recent nearest inventory target distance. */
	unsigned long window_expand_inventory_no_buddy;
	/* #73E: inventory rejects with no buddy in the candidate pageblock. */
	unsigned long window_expand_inventory_order_too_small;
	/* #73E: inventory rejects where largest buddy order was too small. */
	unsigned long window_expand_inventory_wrong_migratetype;
	/* #73E: inventory rejects due to wrong buddy or pageblock migratetype. */
	unsigned long window_expand_inventory_not_clean;
	/* #73E: inventory rejects due to non-clean pageblock state. */
	unsigned long window_expand_inventory_special;
	/* #73E: inventory rejects due to special migratetype/pageblock state. */
	unsigned long window_expand_inventory_zone_or_unmanaged;
	/* #73E: inventory rejects due to zone/range/unmanaged state. */
	unsigned long window_expand_inventory_crossing_ok;
	/* #73E: inventory targets with acceptable intermediate crossing. */
	unsigned long window_expand_inventory_found_target;
	/* #73E: inventory targets satisfying policy and buddy requirements. */
	unsigned long window_expand_inventory_cross_pageblock_buddy;
	/* #73G: inventory rejects where only a crossing MOVABLE buddy fit. */
	unsigned long test_seed_expand_right_attempted;
	/* #73G: debug right-expansion seed attempts. */
	unsigned long test_seed_expand_right_success;
	/* #73G: debug right-expansion seed installations. */
	unsigned long test_seed_expand_right_failed;
	/* #73G: debug right-expansion seed attempts with no install. */
	u32 test_seed_expand_right_target_pb;
	/* #73G: seeded right target pageblock. */
	u32 test_seed_expand_right_buddy_order;
	/* #73G: seeded target contained buddy order. */
	u32 test_seed_expand_right_buddy_start_pb;
	/* #73G: seeded contained buddy start pageblock. */
	u32 test_seed_expand_right_buddy_end_pb;
	/* #73G: seeded contained buddy end pageblock. */
	u32 test_seed_expand_right_right_before;
	/* #73G: seeded window right boundary before expansion. */
	unsigned long test_seed_expand_right_target_start_pfn;
	/* #73G: seeded target start PFN. */
	unsigned long test_seed_expand_right_target_end_pfn;
	/* #73G: seeded target end PFN. */
	unsigned long test_seed_append_right_attempted;
	/* #73H: debug append-seed attempts. */
	unsigned long test_seed_append_right_success;
	/* #73H: debug append-seed installations. */
	unsigned long test_seed_append_right_failed;
	/* #73H: debug append-seed attempts with no install. */
	u32 test_seed_append_right_existing_left_pb;
	/* #73H: existing window left pageblock installed by append seed. */
	u32 test_seed_append_right_existing_right_pb;
	/* #73H: existing window right pageblock installed by append seed. */
	u32 test_seed_append_right_target_pb;
	/* #73H: seeded append target immediately right of the window. */
	u32 test_seed_append_right_buddy_order;
	/* #73H: seeded target contained MOVABLE buddy order. */
	u32 test_seed_append_right_buddy_start_pb;
	/* #73H: seeded contained buddy start pageblock. */
	u32 test_seed_append_right_buddy_end_pb;
	/* #73H: seeded contained buddy end pageblock. */
	unsigned long test_seed_append_right_blocks_before;
	/* #73H: metadata pageblocks in the seeded non-empty window. */
	unsigned long test_seed_append_right_extents_before;
	/* #73H: metadata extents in the seeded non-empty window. */
	unsigned long test_seed_append_right_target_start_pfn;
	/* #73H: seeded append target start PFN. */
	unsigned long test_seed_append_right_target_end_pfn;
	/* #73H: seeded append target end PFN. */
	unsigned long test_seed_append_right_target_clean_movable;
	/* #73H: seeded append target verified clean MOVABLE. */
	unsigned long test_seed_append_right_has_contained_buddy;
	/* #73H: seeded append target had a contained MOVABLE buddy. */
	u32 test_seed_append_right_second_target_pb;
	/* #73I: second seeded append target immediately after the first. */
	u32 test_seed_append_right_second_buddy_order;
	/* #73I: second seeded target contained MOVABLE buddy order. */
	u32 test_seed_append_right_second_buddy_start_pb;
	/* #73I: second seeded contained buddy start pageblock. */
	u32 test_seed_append_right_second_buddy_end_pb;
	/* #73I: second seeded contained buddy end pageblock. */
	unsigned long test_seed_append_right_second_target_start_pfn;
	/* #73I: second seeded append target start PFN. */
	unsigned long test_seed_append_right_second_target_end_pfn;
	/* #73I: second seeded append target end PFN. */
	unsigned long test_seed_append_right_second_target_clean_movable;
	/* #73I: second seeded append target verified clean MOVABLE. */
	unsigned long test_seed_append_right_second_has_contained_buddy;
	/* #73I: second seeded append target had a contained MOVABLE buddy. */
	unsigned long test_seed_append_right_two_targets;
	/* #73I: seed installed two consecutive clean right targets. */
	unsigned long freshstate_setup_attempted;
	/* #73X: bounded fresh-state setup attempts. */
	unsigned long freshstate_setup_success;
	/* #73X: fresh-state setup installations. */
	unsigned long freshstate_setup_expected_no_candidate;
	/* #73X: fresh-state setup attempts with no suitable live-movable target. */
	unsigned long freshstate_setup_internal_failure;
	/* #73X: fresh-state setup invariant failures. */
	unsigned long freshstate_setup_epoch;
	/* #73X: fresh-state setup sequence number. */
	u32 freshstate_setup_anchor_pb;
	/* #73X: hard-anchor pageblock installed as the active window. */
	u32 freshstate_setup_target_pb;
	/* #73X: live MOVABLE pageblock immediately right of the anchor. */
	u32 freshstate_setup_window_left_pb;
	/* #73X: setup window left pageblock. */
	u32 freshstate_setup_window_right_pb;
	/* #73X: setup window right pageblock. */
	unsigned long freshstate_setup_target_start_pfn;
	/* #73X: selected live-movable target start PFN. */
	unsigned long freshstate_setup_target_end_pfn;
	/* #73X: selected live-movable target end PFN. */
	unsigned long freshstate_setup_target_movable_pages;
	/* #73X: movable pages present in the selected target. */
	unsigned long freshstate_setup_target_free_pages;
	/* #73X: free pages present in the selected target. */
	unsigned long freshstate_setup_blocks_before;
	/* #73X: metadata pageblocks in the installed anchor window. */
	unsigned long freshstate_setup_extents_before;
	/* #73X: metadata extents in the installed anchor window. */
	unsigned long freshstate_setup_anchor_overlap;
	/* #73X: installed window overlaps the hard-anchor envelope. */
	unsigned long freshstate_setup_anchor_contained;
	/* #73X: installed window contains the hard-anchor envelope. */
	unsigned long freshstate_expand_chain_attempted;
	/* #73X: bounded kernel-side prepare/drain/consume chain attempts. */
	unsigned long freshstate_expand_chain_setup_calls;
	/* #73X: fresh-state setup calls issued by the chain trigger. */
	unsigned long freshstate_expand_chain_success;
	/* #73X: chain attempts where the real expand path advanced. */
	unsigned long freshstate_expand_chain_prepare_calls;
	/* #73X: prepare calls issued by the bounded chain trigger. */
	unsigned long freshstate_expand_chain_drain_calls;
	/* #73X: drain calls issued before consume. */
	unsigned long freshstate_expand_chain_consume_calls;
	/* #73X: consume calls issued by the bounded chain trigger. */
	unsigned long freshstate_expand_chain_no_pending;
	/* #73X: chain attempts that reached consume without pending exact. */
	unsigned long freshstate_expand_chain_lost_pending;
	/* #73X: chain attempts with pending exact but no real expand. */
	unsigned long freshstate_expand_chain_success_before;
	/* #73X: window_expand_success_after_prepare before last chain. */
	unsigned long freshstate_expand_chain_success_after;
	/* #73X: window_expand_success_after_prepare after last chain. */
	u32 freshstate_expand_chain_window_right_before;
	/* #73X: active window right edge before last chain. */
	u32 freshstate_expand_chain_window_right_after;
	/* #73X: active window right edge after last chain. */
	unsigned long window_expand_boundary_residual_free;
	unsigned long window_expand_boundary_residual_movable_lru_base;
	unsigned long window_expand_boundary_residual_lru_dirty_writeback;
	unsigned long window_expand_boundary_residual_non_lru;
	unsigned long window_expand_boundary_residual_compound;
	unsigned long window_expand_boundary_residual_thp;
	unsigned long window_expand_boundary_residual_hugetlb;
	unsigned long window_expand_boundary_residual_unevictable;
	unsigned long window_expand_boundary_residual_pinned;
	unsigned long window_expand_boundary_residual_slab;
	unsigned long window_expand_boundary_residual_reserved;
	unsigned long window_expand_boundary_residual_offline;
	unsigned long window_expand_boundary_residual_hwpoison;
	unsigned long window_expand_boundary_residual_zone_device;
	unsigned long window_expand_boundary_residual_isolated;
	unsigned long window_expand_boundary_residual_unknown;
	u64 window_expand_boundary_drain_trace_next;
	/* #71C8: monotonically increasing trace attempt id. */
	struct madoki_boundary_drain_trace_entry
		window_expand_boundary_drain_trace[MADOKI_BOUNDARY_DRAIN_TRACE_SLOTS];
	/* #71C8: compact ring of recent drain attempts. */
	unsigned long window_expand_candidate_not_clean;
	/* #47: expansion candidates rejected because pageblock was not clean. */
	unsigned long window_expand_candidate_special_block;
	/* #47: expansion candidates rejected due to CMA/isolate/highatomic/etc. */
	unsigned long window_expand_candidate_zone_boundary;
	/* #47: expansion candidates rejected by zone/pageblock boundaries. */
	unsigned long window_expand_failed_at_zone_boundary;
	/* #71C2-r2: failed expansion attributed to zone/pageblock boundary. */
	unsigned long window_expand_failed_unmanaged_zone;
	/* #71C2-r2: failed expansion attributed to an unmanaged zone. */
	unsigned long window_expand_failed_dma_dma32;
	/* #71C2-r2: failed expansion attributed to DMA/DMA32 zone policy. */
	unsigned long window_expand_failed_no_next_pageblock;
	/* #71C2-r2: failed expansion because no adjacent pageblock exists. */
	unsigned long window_expand_failed_window_limit;
	/* #71C2-r2: failed expansion because the candidate exceeded the limit. */
	unsigned long window_expand_failed_special_migratetype;
	/* #71C2-r2: failed expansion because the next block is special. */
	unsigned long window_expand_failed_not_free_or_not_eligible;
	/* #71C2-r2: failed expansion because the next block is not eligible. */
	unsigned long window_expand_failed_lock_contended;
	/* #71C2-r2: failed expansion because a required lock was contended. */
	unsigned long window_expand_failed_unknown;
	/* #71C2-r2: failed expansion with no more precise attribution. */
	unsigned long window_shrink_attempts;
	/* Number of opportunistic window shrink attempts. */
	unsigned long window_shrink_success;
	/* Number of shrink attempts that dropped at least one boundary block. */
	unsigned long window_shrink_failed;
	/* #73A: shrink attempts that removed no boundary pageblocks. */
	unsigned long window_shrink_fail_busy;
	/* Shrink attempts blocked by hybrid/unmovable boundary state. */
	unsigned long window_shrink_skip_contains_unmovable;
	/* #73A: boundary shrink checks blocked by unmovable/hybrid state. */
	unsigned long window_shrink_skip_not_boundary;
	/* #73A: shrink requests rejected before a boundary could be tested. */
	unsigned long window_shrink_skip_not_eligible;
	/* #73A: boundary shrink checks rejected by zone/special eligibility. */
	unsigned long window_shrink_fail_empty_or_min_window;
	/* #73A: shrink attempts blocked by empty or minimum-size window. */
	unsigned long window_shrink_left_success;
	/* #73A: shrink operations that removed at least one left boundary block. */
	unsigned long window_shrink_right_success;
	/* #73A: shrink operations that removed at least one right boundary block. */
	unsigned long window_shrink_attempted;
	/* #73J: validation-controlled conservative shrink attempts. */
	unsigned long window_shrink_right_attempted;
	/* #73J: validation-controlled right-edge shrink attempts. */
	unsigned long window_shrink_refused_uncertain;
	/* #73J: conservative shrink refusals for uncertain classification. */
	unsigned long window_shrink_refused_live_metadata;
	/* #73J: shrink refused while right edge still had hard metadata. */
	unsigned long window_shrink_refused_live_immovable;
	/* #73J: shrink refused while right edge had immovable pages. */
	unsigned long window_shrink_refused_unknown_page;
	/* #73J: shrink refused due to unknown/unsafe page classification. */
	unsigned long window_shrink_extent_update_success;
	/* #73J: right shrink updated window/extent metadata consistently. */
	unsigned long window_shrink_extent_update_failed;
	/* #73J: right shrink failed metadata/window consistency update. */
	unsigned long window_shrink_removed_block_seen;
	/* #73J: right shrink removed an explicitly released pageblock. */
	unsigned long window_shrink_removed_block_reused_as_metadata;
	/* #73J: removed block still appeared as hard metadata after shrink. */
	unsigned long window_shrink_stale_after_shrink;
	/* #73J: post-shrink check observed stale interval state. */
	unsigned long window_shrink_blocks_covered_after_shrink;
	/* #73J: metadata pageblocks counted after the most recent shrink. */
	unsigned long window_shrink_release_right_attempted;
	/* #73J: validation releases of right-edge expanded metadata. */
	unsigned long window_shrink_release_right_success;
	/* #73J: right-edge release returned a fully free block to MOVABLE. */
	unsigned long window_shrink_release_right_failed;
	/* #73J: right-edge release was refused or failed. */
	u32 window_shrink_last_right_before;
	/* #73J: right boundary before the most recent right shrink. */
	u32 window_shrink_last_right_after;
	/* #73J: right boundary after the most recent right shrink. */
	u32 window_shrink_last_removed_pb;
	/* #73J: pageblock removed by the most recent right shrink. */
	u32 window_shrink_last_released_pb;
	/* #73J: pageblock released before right shrink. */
	unsigned long movable_page_seen;
	/* #73J: movable pages seen by live pageblock classifier. */
	unsigned long movable_page_excluded_from_immovable_window;
	/* #73J: movable pages excluded from hard immovable accounting. */
	unsigned long movable_only_pageblock_seen;
	/* #73J: pageblocks with movable pages and no hard immovable pages. */
	unsigned long movable_only_pageblock_excluded;
	/* #73J: movable-only pageblocks excluded from hard blockers. */
	unsigned long unknown_page_seen;
	/* #73J: unknown/unsafe pages seen by classifier. */
	unsigned long unknown_page_blocks_shrink;
	/* #73J: pageblocks where unknown pages block shrink. */
	unsigned long immovable_page_seen;
	/* #73J: hard immovable/unsafe pages seen by classifier. */
	unsigned long immovable_page_blocks_shrink;
	/* #73J: pageblocks where hard immovable pages block shrink. */
	unsigned long free_page_seen;
	/* #73J: free pages seen by classifier. */
	unsigned long free_page_nonblocking_seen;
	/* #73J: free pages counted as nonblocking for shrink. */
	u32 movable_exclusion_last_pb;
	/* #73J: most recent pageblock classified for movable exclusion. */
	unsigned long movable_exclusion_last_free_pages;
	unsigned long movable_exclusion_last_movable_pages;
	unsigned long movable_exclusion_last_immovable_pages;
	unsigned long movable_exclusion_last_unknown_pages;
	unsigned long window_anchor_scan_success;
	/* #73V: anchor-envelope scans that completed successfully. */
	unsigned long window_anchor_scan_empty_expected;
	/* #73V: scans with no hard anchors to protect. */
	unsigned long window_anchor_overlap_success;
	/* #73V: observed windows overlapping the hard-anchor envelope. */
	unsigned long window_anchor_overlap_failure;
	/* #73V: observed windows disjoint from hard-anchor evidence. */
	unsigned long window_anchor_drift_refused;
	/* #73V: disjoint anchor drift refused before publication. */
	unsigned long window_anchor_repair_success;
	/* #73V: disjoint proposals repaired to preserve anchors. */
	unsigned long window_anchor_repair_failed_internal;
	/* #73V: attempted anchor repair failed internal validation. */
	unsigned long window_anchor_movable_excluded;
	/* #73V: movable-only pageblocks excluded from anchor evidence. */
	unsigned long window_anchor_movable_only_refused;
	/* #73V: movable-only adoption/window proposals refused. */
	unsigned long window_refresh_anchor_checked;
	/* #73V: internal refresh paths checked anchor invariants. */
	unsigned long window_refresh_anchor_ok;
	/* #73V: internal refresh paths kept anchor invariants. */
	unsigned long window_refresh_anchor_refused;
	/* #73V: internal refresh paths refused anchor drift. */
	unsigned long window_adopt_anchor_checked;
	/* #73V: internal adopt paths checked anchor invariants. */
	unsigned long window_adopt_anchor_ok;
	/* #73V: internal adopt paths kept anchor invariants. */
	unsigned long window_adopt_anchor_refused;
	/* #73W: internal adopt paths refused anchor drift. */
	unsigned long window_adopt_movable_only_refused;
	/* #73V: internal adopt refused movable-only evidence. */
	unsigned long window_expand_anchor_checked;
	/* #73V: expansion paths checked anchor invariants. */
	unsigned long window_expand_anchor_ok;
	/* #73V: expansion paths kept anchor invariants. */
	unsigned long window_expand_anchor_refused;
	/* #73W: expansion paths refused anchor drift. */
	unsigned long window_expand_movable_only_refused;
	/* #73V: expansion refused movable-only evidence. */
	unsigned long window_shrink_anchor_checked;
	/* #73V: shrink paths checked anchor invariants. */
	unsigned long window_shrink_anchor_ok;
	/* #73V: shrink paths kept anchor invariants. */
	unsigned long window_shrink_anchor_refused;
	/* #73V: shrink paths refused anchor drift. */
	unsigned long window_normal_shrink_success;
	/* #73V: normal right-shrink success with anchor invariant held. */
	unsigned long window_normal_shrink_wrong_boundary;
	/* #73V: normal shrink reached a non-current boundary refusal. */
	unsigned long window_normal_shrink_drift_after_shrink;
	/* #73V: post-shrink anchor drift detected. */
	unsigned long window_anchor_generation;
	/* #73V: generation counter for latest anchor observation. */
	u32 window_anchor_last_min_pb;
	/* #73V: minimum pageblock containing hard anchor evidence. */
	u32 window_anchor_last_max_pb;
	/* #73V: maximum pageblock containing hard anchor evidence. */
	u32 window_anchor_last_window_left_pb;
	/* #73V: window left edge captured by latest anchor scan. */
	u32 window_anchor_last_window_right_pb;
	/* #73V: window right edge captured by latest anchor scan. */
	unsigned long window_anchor_last_count;
	/* #73V: hard anchor pageblocks counted in latest scan. */
	unsigned long window_anchor_last_movable_excluded;
	/* #73V: movable-only pageblocks excluded in latest scan. */
	u32 window_anchor_last_empty_reason;
	/* #73V: zero=no anchors, one=empty window, two=not initialized. */
	unsigned long migration_dryrun_attempted;
	/* #73J: migration direction dry-run attempts. */
	unsigned long migration_dryrun_success;
	/* #73J: dry-run plans with a safe outside-window destination. */
	unsigned long migration_dryrun_no_destination;
	/* #73J: dry-run plans blocked by no safe destination. */
	unsigned long migration_dryrun_source_movable_pages;
	/* #73J: movable pages in dry-run source pageblocks. */
	unsigned long migration_dryrun_dest_outside_window;
	/* #73J: dry-run destinations selected outside the Madoki window. */
	unsigned long migration_dryrun_dest_inside_window_rejected;
	/* #73J: candidate destinations rejected because they were inside window. */
	unsigned long migration_required_for_shrink;
	/* #73J: shrink would require migrating movable pages first. */
	unsigned long migration_not_attempted_in_73J;
	/* #73J: real page migration intentionally not attempted. */
	u32 migration_dryrun_last_source_pb;
	/* #73J: source pageblock selected by latest migration dry-run. */
	u32 migration_dryrun_last_dest_pb;
	/* #73J: destination pageblock selected by latest migration dry-run. */
	unsigned long shrink_candidate_scanned;
	/* #73K: current right-boundary shrink candidates classified. */
	unsigned long shrink_empty_boundary_success;
	/* #73K: successful right shrinks of an empty/free boundary. */
	unsigned long shrink_free_boundary_success;
	/* #73K: successful right shrinks where the removed boundary was free. */
	unsigned long shrink_seen_movable_nonblocking;
	/* #73K: movable pages seen as non-hard-immovable boundary contents. */
	unsigned long shrink_pending_migration_movable;
	/* #73K: right boundary needs migration before it can be removed. */
	unsigned long shrink_refused_live_movable_without_migration;
	/* #73K: right shrink refused live movable pages with no migration. */
	unsigned long shrink_refused_consumed_supply;
	/* #73K: right shrink refused consumed expanded supply. */
	unsigned long shrink_removed_block_has_no_coverage;
	/* #73K: removed right boundary no longer has Madoki coverage. */
	unsigned long shrink_live_movable_not_removed;
	/* #73K: live movable boundary was kept inside the window. */
	unsigned long boundary_movable_seed_attempted;
	/* #73K: planning-only movable-boundary seed attempts. */
	unsigned long boundary_movable_seed_success;
	/* #73K: planning windows with a live movable right boundary. */
	unsigned long boundary_movable_seed_failed;
	/* #73K: planning-only movable-boundary seed failures. */
	u32 boundary_movable_seed_left_pb;
	/* #73K: left metadata anchor for the latest planning window. */
	u32 boundary_movable_seed_right_pb;
	/* #73K: live movable right boundary for the latest planning window. */
	unsigned long boundary_movable_seed_source_movable_pages;
	/* #73K: movable pages in the seeded right boundary. */
	unsigned long migration_dryrun_boundary_attempted;
	/* #73K: boundary-bound migration dry-run attempts. */
	unsigned long migration_dryrun_boundary_success;
	/* #73K: boundary-bound dry-runs with a safe destination. */
	unsigned long migration_dryrun_source_is_current_boundary;
	/* #73K: dry-run source matched current right boundary. */
	unsigned long migration_dryrun_source_not_current_boundary_rejected;
	/* #73K: non-current-boundary migration sources rejected. */
	unsigned long migration_dryrun_dest_is_source_rejected;
	/* #73K: destination candidates rejected for matching source. */
	unsigned long migration_dryrun_dest_uses_madoki_metadata_rejected;
	/* #73K: destination candidates rejected for Madoki metadata/supply. */
	unsigned long migration_not_attempted_real;
	/* #73K: real page migration intentionally not attempted. */
	unsigned long boundary_migration_attempted;
	/* #73L: bounded real current-right-boundary migration attempts. */
	unsigned long boundary_migration_success;
	/* #73L: bounded real migrations that made the boundary shrink-safe. */
	unsigned long boundary_migration_source_is_current_right;
	/* #73L: migration source matched the current right boundary. */
	unsigned long boundary_migration_source_not_current_right_rejected;
	/* #73L: migration source was rejected for not being current right. */
	unsigned long boundary_migration_source_pages_scanned;
	/* #73L: source boundary pages classified for real migration. */
	unsigned long boundary_migration_source_movable_pages;
	/* #73L: movable pages found in the source boundary. */
	unsigned long boundary_migration_source_free_pages;
	/* #73L: free pages found in the source boundary. */
	unsigned long boundary_migration_source_unsafe_pages;
	/* #73L: unsafe/non-movable source pages that block migration. */
	unsigned long boundary_migration_isolated_pages;
	/* #73L: source pages isolated for real migration. */
	unsigned long boundary_migration_isolate_failed;
	/* #73L: source pages that failed isolation. */
	unsigned long boundary_migration_pages_attempted;
	/* #73L: source pages passed to migrate_pages(). */
	unsigned long boundary_migration_pages_succeeded;
	/* #73L: source pages migrated successfully. */
	unsigned long boundary_migration_pages_failed;
	/* #73L: source pages not migrated successfully. */
	unsigned long boundary_migration_putback_pages;
	/* #73L: isolated source pages put back after failure. */
	unsigned long boundary_migration_left_isolated_pages;
	/* #73L: source pages left isolated after the helper returned. */
	unsigned long boundary_migration_dest_outside_window;
	/* #73L: accepted destination pages outside the current window. */
	unsigned long boundary_migration_dest_inside_window_rejected;
	/* #73L: destination candidates rejected for being inside window. */
	unsigned long boundary_migration_dest_is_source_rejected;
	/* #73L: destination candidates rejected for matching source. */
	unsigned long boundary_migration_dest_madoki_metadata_rejected;
	/* #73L: destination candidates rejected for Madoki metadata. */
	unsigned long boundary_migration_dest_selected_metadata_rejected;
	/* #73L: destinations rejected for selected/consumed Madoki supply. */
	unsigned long boundary_migration_dest_no_safe_page;
	/* #73L: migration aborted because no safe destination was found. */
	unsigned long boundary_migration_source_empty_after;
	/* #73L: source boundary had no live pages after migration. */
	unsigned long boundary_migration_source_free_after;
	/* #73L: source boundary was fully free after migration. */
	unsigned long boundary_migration_source_still_live_movable_after;
	/* #73L: live movable pages still in source after migration. */
	unsigned long boundary_migration_no_unknown_after;
	/* #73L: post-migration source had no unknown pages. */
	unsigned long boundary_migration_no_immovable_after;
	/* #73L: post-migration source had no immovable/unsafe pages. */
	unsigned long boundary_migration_no_metadata_after;
	/* #73L: post-migration source had no Madoki metadata coverage. */
	u32 boundary_migration_last_source_pb;
	/* #73L: latest real migration source pageblock. */
	u32 boundary_migration_dest_pb_last;
	/* #73L: most recent accepted destination pageblock. */
	u32 boundary_migration_dest_pb_min;
	/* #73L: minimum accepted destination pageblock. */
	u32 boundary_migration_dest_pb_max;
	/* #73L: maximum accepted destination pageblock. */
	unsigned long boundary_migration_dest_pbs_seen;
	/* #73L: accepted destination pageblock observations. */
	unsigned long boundary_migration_dest_all_outside_window;
	/* #73L: migrations whose accepted destinations were all outside. */
	unsigned long boundary_migration_dest_any_inside_window;
	/* #73L: accepted destinations observed inside the current window. */
	unsigned long boundary_migration_dest_any_source_pb;
	/* #73L: accepted destinations observed in the source pageblock. */
	unsigned long boundary_migration_dest_any_madoki_metadata;
	/* #73L: accepted destinations observed on Madoki metadata. */
	unsigned long boundary_migration_accepted_dest_count_last;
	u32 boundary_migration_accepted_dest_pb_last;
	u32 boundary_migration_accepted_dest_pb_min;
	u32 boundary_migration_accepted_dest_pb_max;
	unsigned long boundary_migration_accepted_all_outside_last;
	unsigned long boundary_migration_accepted_any_inside_last;
	unsigned long boundary_migration_accepted_any_source_last;
	unsigned long boundary_migration_accepted_any_metadata_last;
	unsigned long boundary_migration_accepted_any_selected_last;
	unsigned long boundary_migration_accepted_any_consumed_last;
	u32 boundary_migration_accepted_window_left_last;
	u32 boundary_migration_accepted_window_right_last;
	unsigned long boundary_migration_accepted_direction_left_last;
	unsigned long boundary_migration_accepted_direction_right_last;
	unsigned long boundary_migration_accepted_direction_mixed_last;
	unsigned long boundary_migration_accepted_direction_unknown_last;
	unsigned long shrink_after_migration_attempted;
	/* #73L: right-shrink attempts after bounded real migration. */
	unsigned long shrink_after_migration_success;
	/* #73L: post-migration right shrinks that succeeded. */
	u32 shrink_after_migration_source_pb;
	/* #73L: migrated source pageblock used for post-migration shrink. */
	u32 shrink_after_migration_old_right;
	/* #73L: right boundary before post-migration shrink. */
	u32 shrink_after_migration_new_right;
	/* #73L: right boundary after post-migration shrink. */
	unsigned long shrink_after_migration_removed_block_no_coverage;
	/* #73L: removed block had no Madoki coverage. */
	unsigned long shrink_after_migration_removed_block_no_live_movable;
	/* #73L: removed block had no live movable pages. */
	unsigned long shrink_after_migration_removed_block_no_metadata;
	/* #73L: removed block had no metadata classification. */
	unsigned long shrink_after_migration_stale;
	/* #73L: post-migration shrink left stale interval state. */
	unsigned long shrink_after_migration_check_passed;
	/* #73L: post-migration shrink rebuild/check completed cleanly. */
	enum madoki_boundary_state_machine_state boundary_state_current;
	/* #73M: latest guarded boundary migrate-shrink state. */
	u64 boundary_state_run_id;
	/* #73M: monotonically increasing guarded state-machine run id. */
	bool boundary_state_run_active;
	/* #73M: true only while a guarded state-machine run is live. */
	bool boundary_guard_in_progress;
	/* #73M: guarded sequence is currently blocking validation re-entry. */
	unsigned long boundary_state_run_started;
	/* #73M: guarded state-machine runs started. */
	unsigned long boundary_state_run_completed;
	/* #73M: guarded state-machine runs completed successfully. */
	unsigned long boundary_state_run_aborted_expected;
	/* #73M: runs aborted through an expected refusal branch. */
	unsigned long boundary_state_run_failed_internal;
	/* #73M: runs failed due to internal validation failure. */
	unsigned long boundary_state_invalid_transition;
	/* #73M: invalid guarded state-machine transitions observed. */
	u32 boundary_state_source_pb;
	/* #73M: source pageblock for the latest guarded run. */
	u32 boundary_state_old_left;
	/* #73M: left boundary before latest guarded run. */
	u32 boundary_state_old_right;
	/* #73M: right boundary before latest guarded run. */
	u32 boundary_state_new_left;
	/* #73M: left boundary after latest guarded run. */
	u32 boundary_state_new_right;
	/* #73M: right boundary after latest guarded run. */
	unsigned long boundary_state_source_is_current_right;
	/* #73M: source was the current right boundary. */
	unsigned long boundary_state_shrink_source_matches_migration_source;
	/* #73M: shrink used the same pageblock migrated in the run. */
	unsigned long boundary_state_stale_active_after_return;
	/* #73M: run/guard active state leaked after helper return. */
	unsigned long boundary_state_left_isolated_after_return;
	/* #73M: isolated pages remained after helper return. */
	unsigned long boundary_guarded_sequence_attempted;
	/* #73M: guarded classify/refuse/migrate/reclassify/shrink attempts. */
	unsigned long boundary_guarded_sequence_success;
	/* #73M: guarded sequences that completed safely. */
	unsigned long boundary_guard_active;
	/* #73M: times the guarded sequence guard was activated. */
	unsigned long boundary_guard_released;
	/* #73M: times the guarded sequence guard was released. */
	unsigned long boundary_repollution_checked;
	/* #73M: post-migration source reclassification checks. */
	unsigned long boundary_repollution_seen_before_shrink;
	/* #73M: live/unsafe source contents seen before guarded shrink. */
	unsigned long boundary_repollution_caused_shrink_refusal;
	/* #73M: guarded shrink refused due to source repollution. */
	unsigned long boundary_no_repollution_before_shrink;
	/* #73M: post-migration source stayed shrink-safe. */
	unsigned long boundary_reclassify_immediate_after_migration;
	/* #73M: source reclassified immediately after migration. */
	unsigned long boundary_reclassify_safe_for_shrink;
	/* #73M: reclassified source was safe for shrink. */
	unsigned long boundary_reclassify_not_safe_for_shrink;
	/* #73M: reclassified source was not safe for shrink. */
	unsigned long shrink_refused_expected_total;
	/* #73M: expected shrink refusals in guarded validation. */
	unsigned long shrink_refused_policy_total;
	/* #73M: policy shrink refusals, distinct from internal failures. */
	unsigned long shrink_failed_internal_total;
	/* #73M: internal shrink failures in guarded validation. */
	unsigned long migration_refused_expected_total;
	/* #73M: expected migration refusals in guarded validation. */
	unsigned long migration_failed_internal_total;
	/* #73M: internal migration failures in guarded validation. */
	unsigned long migrate_shrink_expected_refusal_before_migration;
	/* #73M: direct shrink refused live movable source before migration. */
	unsigned long migrate_shrink_internal_failure;
	/* #73M: guarded migrate-shrink internal failures. */
	unsigned long legacy_window_shrink_failed_ignored_for_pass;
	/* #73M: legacy window_shrink_failed increments that are expected. */
	unsigned long legacy_counter_semantics_documented;
	/* #73M: split counter semantics are validation-visible. */
	unsigned long guarded_migrate_shrink_cycle_attempted;
	/* #73M: guarded migrate-shrink cycles attempted. */
	unsigned long guarded_migrate_shrink_cycle_success;
	/* #73M: guarded migrate-shrink cycles completed safely. */
	unsigned long guarded_migrate_shrink_cycle_failed;
	/* #73M: guarded migrate-shrink cycles failed. */
	unsigned long guarded_migrate_shrink_distinct_source_pbs;
	/* #73M: distinct consecutive source pageblocks completed. */
	u32 guarded_migrate_shrink_source_pb_last;
	/* #73M: latest guarded migrate-shrink source pageblock. */
	u32 guarded_migrate_shrink_old_right_last;
	/* #73M: latest guarded migrate-shrink old right boundary. */
	u32 guarded_migrate_shrink_new_right_last;
	/* #73M: latest guarded migrate-shrink new right boundary. */
	unsigned long guarded_migrate_shrink_pages_attempted_total;
	/* #73M: pages passed to migration in guarded cycles. */
	unsigned long guarded_migrate_shrink_pages_succeeded_total;
	/* #73M: pages migrated successfully in guarded cycles. */
	unsigned long guarded_migrate_shrink_pages_failed_total;
	/* #73M: pages failed in guarded cycles. */
	unsigned long guarded_migrate_shrink_left_isolated_pages;
	/* #73M: isolated pages left after guarded cycles. */
	unsigned long guarded_migrate_shrink_removed_block_no_coverage;
	/* #73M: removed source block had no Madoki coverage. */
	unsigned long guarded_migrate_shrink_removed_block_no_metadata;
	/* #73M: removed source block had no metadata state. */
	unsigned long guarded_migrate_shrink_removed_block_no_live_movable;
	/* #73M: removed source block had no live movable pages. */
	unsigned long guarded_migrate_shrink_check_passed;
	/* #73M: rebuild/check passed after guarded cycles. */
	unsigned long guarded_migrate_shrink_stale_after;
	/* #73M: stale state observed after guarded cycles. */
	unsigned long refusal_branch_live_movable_shrink_tested;
	/* #73M: direct live movable shrink refusal branch tested. */
	unsigned long refusal_branch_metadata_shrink_tested;
	/* #73M: metadata-boundary shrink refusal branch tested. */
	unsigned long refusal_branch_consumed_supply_shrink_tested;
	/* #73M: consumed-supply shrink refusal branch tested. */
	unsigned long refusal_branch_unknown_tested;
	/* #73M: unknown/unsafe refusal branch tested. */
	unsigned long refusal_branch_immovable_tested;
	/* #73M: live immovable refusal branch tested. */
	unsigned long refusal_branch_unsupported_migration_tested;
	/* #73M: unsupported migration refusal branch tested. */
	unsigned long migration_refused_unknown;
	/* #73M: migration refused unknown/unsafe source pages. */
	unsigned long migration_refused_immovable;
	/* #73M: migration refused live immovable source pages. */
	unsigned long migration_refused_metadata;
	/* #73M: migration refused Madoki metadata source pageblocks. */
	unsigned long migration_refused_consumed_supply;
	/* #73M: migration refused consumed expanded supply source. */
	unsigned long migration_refused_pinned;
	/* #73M: migration refused pinned source pages. */
	unsigned long migration_refused_non_lru;
	/* #73M: migration refused non-LRU source pages. */
	unsigned long migration_refused_large_folio;
	/* #73M: migration refused large folio source pages. */
	unsigned long migration_refused_dirty_writeback;
	/* #73M: migration refused dirty/writeback source pages. */
	unsigned long migration_refused_unsupported_folio;
	/* #73M: migration refused unsupported source folios. */
	unsigned long migration_unsupported_left_isolated_pages;
	/* #73M: isolated pages left after unsupported migration refusal. */
	unsigned long boundary_state_reset_after_success;
	/* #73N: worker/state reset after successful terminal state. */
	unsigned long boundary_state_reset_after_abort;
	/* #73N: worker/state reset after expected abort. */
	unsigned long boundary_state_reset_failed;
	/* #73N: worker/state reset failed validation. */
	bool boundary_worker_active_state;
	/* #73N: queued boundary worker is active. */
	u64 boundary_worker_next_run_id;
	/* #73N: next queued worker run id. */
	u64 boundary_worker_run_id;
	/* #73N: latest queued worker run id. */
	u64 boundary_worker_completed_run_id;
	/* #73N: latest completed worker run id. */
	unsigned long boundary_worker_queue_attempted;
	unsigned long boundary_worker_queue_success;
	unsigned long boundary_worker_queue_rejected_busy;
	unsigned long boundary_worker_queue_rejected_invalid_window;
	unsigned long boundary_worker_started;
	unsigned long boundary_worker_completed;
	unsigned long boundary_worker_expected_aborted;
	unsigned long boundary_worker_failed_internal;
	unsigned long boundary_worker_active;
	unsigned long boundary_worker_active_after_return;
	unsigned long boundary_worker_window_generation_seen;
	unsigned long boundary_worker_window_generation_changed_aborted;
	u32 boundary_worker_source_pb;
	u32 boundary_worker_expected_source_pb;
	u32 boundary_worker_old_left;
	u32 boundary_worker_old_right;
	u32 boundary_worker_new_left;
	u32 boundary_worker_new_right;
	unsigned long boundary_worker_source_is_current_right;
	unsigned long boundary_worker_source_not_current_right_rejected;
	unsigned long boundary_worker_wrong_boundary_shrink_rejected;
	unsigned long boundary_worker_left_isolated_after_return;
	unsigned long boundary_worker_stale_state_after_return;
	bool boundary_eventlog_enabled;
	unsigned long boundary_eventlog_capacity;
	unsigned long boundary_eventlog_high_watermark;
	unsigned long boundary_eventlog_events_written;
	unsigned long boundary_eventlog_events_dropped;
	unsigned long boundary_eventlog_overflow_seen;
	unsigned long boundary_eventlog_drain_attempted;
	unsigned long boundary_eventlog_drain_success;
	unsigned long boundary_eventlog_snapshot_attempted;
	unsigned long boundary_eventlog_snapshot_success;
	u64 boundary_eventlog_epoch;
	unsigned long boundary_eventlog_epoch_reset_attempted;
	unsigned long boundary_eventlog_epoch_reset_success;
	unsigned long boundary_eventlog_epoch_reset_preserved_failures;
	unsigned long boundary_eventlog_bad_run_id;
	unsigned long boundary_eventlog_bad_sequence;
	unsigned long boundary_eventlog_schema_version;
	unsigned long boundary_eventlog_missing_required_event;
	unsigned long boundary_eventlog_summary_mismatch;
	unsigned long boundary_eventlog_per_cycle_complete;
	unsigned long boundary_eventlog_stress_gate_no_drops;
	unsigned long boundary_eventlog_drops_under_stress;
	unsigned long boundary_eventlog_drains_under_stress;
	unsigned long boundary_eventlog_stress_start_drops;
	unsigned long boundary_eventlog_stress_start_overflow;
	unsigned long boundary_eventlog_retry_events_seen;
	unsigned long boundary_eventlog_guard_events_seen;
	unsigned long boundary_eventlog_accepted_dest_events_seen;
	unsigned long boundary_eventlog_last_run_complete_seen;
	unsigned long boundary_eventlog_per_cycle_summary_available;
	u64 boundary_eventlog_next_seq;
	unsigned int boundary_eventlog_head;
	unsigned int boundary_eventlog_count;
	struct madoki_boundary_worker_event
		boundary_eventlog[MADOKI_BOUNDARY_WORKER_EVENTLOG_SLOTS];
	u64 boundary_worker_cycle_next_id;
	unsigned int boundary_worker_cycle_head;
	unsigned int boundary_worker_cycle_count;
	struct madoki_boundary_worker_cycle_summary
		boundary_worker_cycles[MADOKI_BOUNDARY_WORKER_CYCLE_SLOTS];
	unsigned long worker_abort_inject_after_classify;
	unsigned long worker_abort_inject_after_isolate;
	unsigned long worker_abort_inject_after_migration;
	unsigned long worker_abort_inject_after_reclassify;
	unsigned long worker_abort_expected_total;
	unsigned long worker_abort_internal_failure_total;
	unsigned long worker_retry_attempted;
	unsigned long worker_retry_success;
	unsigned long worker_retry_expected_refusal;
	unsigned long worker_retry_failed_internal;
	unsigned long worker_duplicate_queue_attempted;
	unsigned long worker_duplicate_queue_rejected;
	unsigned long worker_replay_completed_run_attempted;
	unsigned long worker_replay_completed_run_rejected;
	unsigned long worker_idempotence_check_passed;
	unsigned long worker_double_migration_prevented;
	unsigned long worker_double_shrink_prevented;
	unsigned long worker_wrong_boundary_retry_rejected;
	unsigned long worker_abort_left_isolated_pages;
	unsigned long worker_abort_stale_active_after_return;
	unsigned long worker_concurrent_stress_started;
	long worker_concurrent_stress_rc;
	bool worker_concurrent_stress_active;
	unsigned long worker_cycles_attempted_under_stress;
	unsigned long worker_cycles_success_under_stress;
	unsigned long worker_cycles_expected_refusal_under_stress;
	unsigned long worker_cycles_internal_failure_under_stress;
	unsigned long worker_generation_changed_under_stress;
	unsigned long worker_repollution_seen_under_stress;
	unsigned long worker_repollution_refused_under_stress;
	unsigned long worker_repollution_retried_under_stress;
	unsigned long worker_repollution_retry_success_under_stress;
	unsigned long worker_wrong_boundary_shrink_under_stress;
	unsigned long worker_left_isolated_under_stress;
	unsigned long worker_guard_acquired_under_stress;
	unsigned long worker_guard_released_under_stress;
	unsigned long worker_check_passed_under_stress;
	unsigned long worker_stale_check_passed_under_stress;
	unsigned long worker_migrate_shrink_cycle_attempted;
	unsigned long worker_migrate_shrink_cycle_success;
	unsigned long worker_migrate_shrink_cycle_expected_refusal;
	unsigned long worker_migrate_shrink_cycle_failed_internal;
	unsigned long worker_migrate_shrink_distinct_source_pbs;
	u32 worker_migrate_shrink_source_pb_last;
	unsigned long worker_migrate_shrink_pages_attempted_total;
	unsigned long worker_migrate_shrink_pages_succeeded_total;
	unsigned long worker_migrate_shrink_pages_failed_total;
	unsigned long worker_migrate_shrink_left_isolated_pages;
	unsigned long worker_migrate_shrink_removed_block_no_coverage;
	unsigned long worker_migrate_shrink_removed_block_no_metadata;
	unsigned long worker_migrate_shrink_removed_block_no_live_movable;
	unsigned long worker_migrate_shrink_dest_all_outside_window;
	unsigned long worker_migrate_shrink_dest_any_inside_window;
	unsigned long worker_migrate_shrink_dest_any_source_pb;
	unsigned long worker_migrate_shrink_dest_any_madoki_metadata;
	unsigned long worker_migrate_shrink_dest_any_selected_metadata;
	unsigned long worker_migrate_shrink_dest_any_consumed_supply;
	unsigned long worker_migrate_shrink_stale_after;
	unsigned long worker_migrate_shrink_eventlog_complete;
	unsigned long worker_migrate_shrink_destlog_complete;
	unsigned long worker_destlog_accepted_only_enabled;
	unsigned long worker_destlog_cycles_recorded;
	unsigned long worker_destlog_accepted_fields_valid;
	unsigned long worker_destlog_candidate_fields_separate;
	unsigned long worker_destlog_eventlog_matches_summary;
	unsigned long worker_destlog_ambiguous_range_seen;
	unsigned long worker_destlog_bad_accepted_inside_window;
	unsigned long worker_destlog_bad_accepted_source_pb;
	unsigned long worker_destlog_bad_accepted_metadata;
	unsigned long worker_destlog_bad_accepted_selected_metadata;
	unsigned long worker_destlog_bad_accepted_consumed_supply;
	unsigned long migration_direction_recorded;
	unsigned long migration_direction_source_is_current_right;
	unsigned long migration_direction_dest_outside_old_window;
	unsigned long migration_direction_dest_left_of_window;
	unsigned long migration_direction_dest_right_of_window;
	unsigned long migration_direction_dest_mixed;
	unsigned long migration_direction_dest_unknown;
	unsigned long migration_direction_bad_source;
	unsigned long migration_direction_bad_dest_inside_window;
	unsigned long migration_direction_bad_dest_source;
	unsigned long migration_direction_bad_dest_metadata;
	unsigned long shrink_matrix_tested_total;
	unsigned long shrink_matrix_empty_success;
	unsigned long shrink_matrix_released_success;
	unsigned long shrink_matrix_live_movable_refused;
	unsigned long shrink_matrix_migrated_success;
	unsigned long shrink_matrix_metadata_refused;
	unsigned long shrink_matrix_consumed_supply_refused;
	unsigned long shrink_matrix_unknown_refused;
	unsigned long shrink_matrix_immovable_refused;
	unsigned long shrink_matrix_stale_generation_refused;
	unsigned long shrink_matrix_repolluted_refused_or_retried;
	unsigned long shrink_matrix_wrong_success;
	unsigned long shrink_matrix_wrong_refusal_missing;
	unsigned long shrink_matrix_removed_no_coverage;
	unsigned long shrink_matrix_removed_no_metadata;
	unsigned long shrink_matrix_removed_no_live_movable;
	unsigned long shrink_matrix_stale_after;
	unsigned long shrink_matrix_check_passed;
	unsigned long worker_boundary_guard_attempted;
	unsigned long worker_boundary_guard_acquired;
	unsigned long worker_boundary_guard_released;
	unsigned long worker_boundary_guard_release_failed;
	unsigned long worker_boundary_guard_blocked_helper_reuse;
	unsigned long worker_boundary_guard_repollution_seen;
	unsigned long worker_boundary_guard_repollution_refused;
	unsigned long worker_retry_backoff_enabled;
	unsigned long worker_retry_backoff_attempted;
	unsigned long worker_retry_backoff_success;
	unsigned long worker_retry_backoff_budget_exhausted;
	unsigned long worker_retry_backoff_wrong_boundary_refused;
	unsigned long worker_retry_backoff_double_migrate_prevented;
	unsigned long worker_retry_backoff_double_shrink_prevented;
	unsigned long worker_repollution_retry_attempted;
	unsigned long worker_repollution_retry_success;
	unsigned long worker_repollution_expected_refusal;
	unsigned long worker_repollution_internal_failure;
	unsigned long worker_repollution_expected_refusal_total;
	unsigned long worker_retry_budget_expected_refusal_total;
	unsigned long worker_refused_expected_total;
	unsigned long worker_failed_internal_total;
	unsigned long worker_expected_refusal_before_migration;
	unsigned long worker_internal_failure_total;
	unsigned long refusal_branch_duplicate_worker_queue_tested;
	unsigned long refusal_branch_replay_completed_run_tested;
	unsigned long refusal_branch_wrong_boundary_tested;
	unsigned long refusal_branch_abort_injection_tested;
	unsigned long refusal_branch_stale_generation_tested;
	unsigned long refusal_branch_repollution_tested;
	u64 policy_candidate_next_id;
	u64 policy_candidate_discovery_next_id;
	unsigned int policy_candidate_head;
	unsigned int policy_candidate_count;
	struct madoki_policy_candidate_record
		policy_candidates[MADOKI_POLICY_CANDIDATE_SLOTS];
	unsigned long policy_candidate_discovery_attempted;
	unsigned long policy_candidate_discovery_success;
	unsigned long policy_candidate_records_emitted;
	unsigned long policy_candidate_from_current_window;
	unsigned long policy_candidate_from_planning_boundary;
	unsigned long policy_candidate_source_is_current_right;
	unsigned long policy_candidate_stale_before_execution;
	unsigned long policy_candidate_stale_refused_expected;
	unsigned long policy_candidate_wrong_boundary_rejected;
	unsigned long policy_candidate_queue_success;
	unsigned long policy_candidate_queue_rejected;
	unsigned long policy_candidate_action_shrink_now;
	unsigned long policy_candidate_action_migrate_then_shrink;
	unsigned long policy_candidate_action_refuse_metadata;
	unsigned long policy_candidate_action_refuse_consumed_supply;
	unsigned long policy_candidate_action_refuse_unknown;
	unsigned long policy_candidate_action_refuse_immovable;
	unsigned long policy_candidate_action_refuse_live_movable;
	unsigned long policy_candidate_action_refuse_uncertain;
	unsigned long policy_candidate_no_candidate;
	unsigned long policy_score_computed;
	unsigned long policy_score_safety_override_rejected;
	unsigned long policy_score_prefers_current_right;
	unsigned long policy_score_prefers_movable_only;
	unsigned long policy_score_prefers_free_boundary;
	unsigned long policy_score_rejects_metadata;
	unsigned long policy_score_rejects_consumed_supply;
	unsigned long policy_score_rejects_unknown;
	unsigned long policy_score_rejects_immovable;
	unsigned long policy_score_rejects_wrong_boundary;
	unsigned long policy_score_no_safe_destination;
	unsigned long policy_score_selected_candidate;
	unsigned long policy_movable_page_seen;
	unsigned long policy_movable_page_excluded_from_immovable_window;
	unsigned long policy_movable_only_boundary_seen;
	unsigned long policy_movable_only_boundary_excluded;
	unsigned long policy_live_movable_direct_shrink_refused;
	unsigned long policy_live_movable_pending_migration;
	unsigned long policy_live_movable_migrate_then_shrink_candidate;
	unsigned long policy_migrated_boundary_reclassified_safe;
	unsigned long policy_migrated_boundary_shrink_success;
	unsigned long policy_live_movable_wrongly_shrunk;
	unsigned long boundary_migration_pages_failed_legacy;
	unsigned long boundary_migration_pages_failed_expected;
	unsigned long boundary_migration_pages_failed_internal;
	unsigned long boundary_migration_pages_failed_retryable;
	unsigned long boundary_migration_pages_failed_unsupported_source;
	unsigned long boundary_migration_pages_failed_stale_generation;
	unsigned long boundary_migration_pages_failed_repollution;
	unsigned long boundary_migration_pages_failed_no_destination;
	unsigned long boundary_migration_legacy_failed_counter_documented;
	unsigned long worker_migration_pages_failed_internal;
	unsigned long worker_migration_pages_failed_expected;
	unsigned long worker_migration_pages_failed_retryable;
	unsigned long policy_migration_pages_failed_internal;
	unsigned long policy_migration_pages_failed_expected;
	unsigned long worker_destlog_pages_vs_pbs_split;
	unsigned long worker_destlog_accepted_pages_recorded;
	unsigned long worker_destlog_accepted_pbs_recorded;
	unsigned long worker_destlog_accepted_pages_eq_migrated_pages;
	unsigned long worker_destlog_accepted_pbs_le_pages;
	unsigned long worker_destlog_candidate_rejected_separate;
	unsigned long worker_destlog_bad_page_pb_semantics;
	unsigned long policy_retry_recovery_attempted;
	unsigned long policy_retry_recovery_success;
	unsigned long policy_retry_recovery_from_repollution;
	unsigned long policy_retry_recovery_from_stale_generation;
	unsigned long policy_retry_recovery_rediscovery_attempted;
	unsigned long policy_retry_recovery_rediscovery_success;
	unsigned long policy_retry_recovery_fresh_candidate_seen;
	unsigned long policy_retry_recovery_same_boundary_success;
	unsigned long policy_retry_recovery_new_boundary_success;
	unsigned long policy_retry_recovery_budget_exhausted_expected;
	unsigned long policy_retry_recovery_wrong_boundary_rejected;
	unsigned long policy_retry_recovery_internal_failure;
	unsigned long policy_retry_recovery_shrink_success_after_retry;
	unsigned long policy_retry_recovery_left_isolated_pages;
	unsigned long refusal_matrix_tested_total;
	unsigned long refusal_matrix_live_movable_shrink_tested;
	unsigned long refusal_matrix_metadata_shrink_tested;
	unsigned long refusal_matrix_metadata_migration_tested;
	unsigned long refusal_matrix_consumed_supply_shrink_tested;
	unsigned long refusal_matrix_unknown_tested;
	unsigned long refusal_matrix_immovable_tested;
	unsigned long refusal_matrix_duplicate_worker_queue_tested;
	unsigned long refusal_matrix_replay_completed_run_tested;
	unsigned long refusal_matrix_wrong_boundary_tested;
	unsigned long refusal_matrix_stale_generation_tested;
	unsigned long refusal_matrix_abort_injection_tested;
	unsigned long refusal_matrix_repollution_tested;
	unsigned long refusal_matrix_all_tested_left_isolated_zero;
	unsigned long refusal_matrix_all_tested_check_pass;
	unsigned long refusal_matrix_all_tested_stale_pass;
	unsigned long refusal_matrix_all_tested_dmesg_zero;
	unsigned long refusal_matrix_internal_failure;
	unsigned long policy_worker_cycle_attempted;
	unsigned long policy_worker_cycle_success;
	unsigned long policy_worker_cycle_success_from_current_window;
	unsigned long policy_worker_cycle_success_from_planning_boundary;
	unsigned long policy_worker_cycle_expected_refusal;
	unsigned long policy_worker_cycle_failed_internal;
	unsigned long policy_worker_distinct_source_pbs;
	u32 policy_worker_source_pb_last;
	unsigned long policy_worker_pages_attempted_total;
	unsigned long policy_worker_pages_succeeded_total;
	unsigned long policy_worker_pages_failed_internal_total;
	unsigned long policy_worker_left_isolated_pages;
	unsigned long policy_worker_removed_block_no_coverage;
	unsigned long policy_worker_removed_block_no_metadata;
	unsigned long policy_worker_removed_block_no_live_movable;
	unsigned long policy_worker_destlog_complete;
	unsigned long policy_worker_eventlog_complete;
	unsigned long policy_worker_eventlog_incomplete;
	unsigned long policy_worker_eventlog_complete_for_success;
	unsigned long policy_worker_eventlog_complete_for_refusal;
	unsigned long policy_worker_eventlog_missing_cycle_summary;
	unsigned long policy_worker_eventlog_missing_candidate_event;
	unsigned long policy_worker_eventlog_missing_score_event;
	unsigned long policy_worker_eventlog_missing_worker_event;
	unsigned long policy_worker_eventlog_missing_shrink_event;
	unsigned long policy_worker_eventlog_missing_destlog_event;
	unsigned long policy_worker_eventlog_summary_matches_counters;
	unsigned long policy_worker_eventlog_summary_mismatch;
	unsigned long policy_worker_wrong_boundary_shrink;
	unsigned long policy_worker_repolluted_boundary_shrunk;
	unsigned long policy_concurrent_stress_started;
	long policy_concurrent_stress_rc;
	bool policy_concurrent_stress_active;
	unsigned long policy_cycles_attempted_under_stress;
	unsigned long policy_cycles_success_under_stress;
	unsigned long policy_cycles_expected_refusal_under_stress;
	unsigned long policy_cycles_internal_failure_under_stress;
	unsigned long policy_generation_changed_under_stress;
	unsigned long policy_repollution_seen_under_stress;
	unsigned long policy_repollution_refused_under_stress;
	unsigned long policy_repollution_retried_under_stress;
	unsigned long policy_repollution_retry_success_under_stress;
	unsigned long policy_wrong_boundary_shrink_under_stress;
	unsigned long policy_left_isolated_under_stress;
	unsigned long policy_candidate_rediscovery_under_stress;
	unsigned long policy_check_passed_under_stress;
	unsigned long policy_stale_check_passed_under_stress;
	unsigned long policy_eventlog_schema_version;
	unsigned long policy_eventlog_capacity;
	unsigned long policy_eventlog_high_watermark;
	unsigned long policy_eventlog_events_written;
	unsigned long policy_eventlog_events_dropped;
	unsigned long policy_eventlog_overflow_seen;
	unsigned long policy_eventlog_drain_attempted;
	unsigned long policy_eventlog_drain_success;
	unsigned long policy_eventlog_snapshot_attempted;
	unsigned long policy_eventlog_snapshot_success;
	u64 policy_eventlog_epoch;
	unsigned long policy_eventlog_epoch_reset_attempted;
	unsigned long policy_eventlog_epoch_reset_success;
	unsigned long policy_eventlog_epoch_reset_preserved_failures;
	unsigned long policy_eventlog_bad_run_id;
	unsigned long policy_eventlog_bad_sequence;
	unsigned long policy_eventlog_missing_required_event;
	unsigned long policy_eventlog_summary_mismatch;
	unsigned long policy_eventlog_per_cycle_complete;
	unsigned long policy_eventlog_stress_gate_no_drops;
	unsigned long policy_eventlog_drops_under_stress;
	unsigned long policy_eventlog_drains_under_stress;
	unsigned long policy_eventlog_stress_start_drops;
	unsigned long policy_eventlog_stress_start_overflow;
	unsigned long policy_eventlog_candidate_events_seen;
	unsigned long policy_eventlog_score_events_seen;
	unsigned long policy_eventlog_retry_recovery_events_seen;
	unsigned long policy_eventlog_dest_page_pb_events_seen;
	unsigned long movable_migration_candidate_scan_attempted;
	unsigned long movable_migration_candidate_scan_success;
	unsigned long movable_migration_candidate_current_right;
	unsigned long movable_migration_candidate_has_live_movable;
	unsigned long movable_migration_candidate_pages_scanned;
	unsigned long movable_migration_candidate_pages_movable;
	unsigned long movable_migration_candidate_pages_rejected_unknown;
	unsigned long movable_migration_candidate_pages_rejected_immovable;
	unsigned long movable_migration_candidate_pages_rejected_pinned;
	unsigned long movable_migration_candidate_pages_rejected_device;
	unsigned long movable_migration_candidate_pages_rejected_slab;
	unsigned long movable_migration_candidate_pages_rejected_page_table;
	unsigned long movable_migration_candidate_pages_rejected_metadata;
	unsigned long movable_migration_candidate_wrong_boundary_rejected;
	unsigned long movable_migration_candidate_stale_generation_rejected;
	unsigned long normal_shrink_direct_attempted_with_live_movable;
	unsigned long normal_shrink_direct_refused_live_movable;
	unsigned long normal_shrink_direct_refused_expected;
	unsigned long normal_shrink_direct_refused_internal_failure;
	unsigned long normal_shrink_direct_window_unchanged;
	unsigned long normal_shrink_direct_left_isolated_pages;
	unsigned long movable_migration_cycle_attempted;
	unsigned long movable_migration_cycle_success;
	unsigned long movable_migration_pages_scanned_total;
	unsigned long movable_migration_pages_attempted_total;
	unsigned long movable_migration_pages_succeeded_total;
	unsigned long movable_migration_pages_failed_expected_total;
	unsigned long movable_migration_pages_failed_retryable_total;
	unsigned long movable_migration_pages_failed_internal_total;
	unsigned long movable_migration_left_isolated_pages;
	unsigned long movable_migration_putback_success;
	unsigned long movable_migration_putback_failed_internal;
	unsigned long movable_migration_source_current_right_confirmed;
	unsigned long movable_migration_source_generation_confirmed;
	unsigned long movable_migration_stale_generation_refused;
	unsigned long movable_migration_wrong_boundary_refused;
	unsigned long movable_destlog_complete;
	unsigned long movable_destlog_accepted_pages_recorded;
	unsigned long movable_destlog_accepted_pbs_recorded;
	unsigned long movable_destlog_accepted_pages_eq_migrated;
	unsigned long movable_destlog_accepted_pbs_le_pages;
	unsigned long movable_destlog_bad_page_pb_semantics;
	unsigned long movable_destlog_bad_inside_window;
	unsigned long movable_destlog_bad_source_pb;
	unsigned long movable_destlog_bad_madoki_metadata;
	unsigned long movable_destlog_bad_selected_metadata;
	unsigned long movable_destlog_bad_consumed_supply;
	unsigned long movable_migration_direction_recorded;
	unsigned long movable_migration_direction_dest_outside_old_window;
	unsigned long movable_migration_direction_bad_source;
	unsigned long movable_migration_direction_bad_dest;
	unsigned long migrated_boundary_reclassify_attempted;
	unsigned long migrated_boundary_reclassify_success;
	unsigned long migrated_boundary_reclassify_no_live_movable;
	unsigned long migrated_boundary_reclassify_no_coverage;
	unsigned long migrated_boundary_reclassify_no_metadata;
	unsigned long migrated_boundary_reclassify_safe_for_shrink;
	unsigned long migrated_boundary_reclassify_repolluted_refused;
	unsigned long migrated_boundary_reclassify_stale_refused;
	unsigned long migrated_boundary_reclassify_internal_failure;
	unsigned long normal_shrink_after_migration_attempted;
	unsigned long normal_shrink_after_migration_success;
	unsigned long normal_shrink_path_used;
	unsigned long normal_shrink_extent_update_success;
	unsigned long normal_shrink_removed_current_right;
	unsigned long normal_shrink_removed_block_seen;
	unsigned long normal_shrink_removed_block_no_coverage;
	unsigned long normal_shrink_removed_block_no_metadata;
	unsigned long normal_shrink_removed_block_no_selected_metadata;
	unsigned long normal_shrink_removed_block_no_consumed_supply;
	unsigned long normal_shrink_removed_block_no_live_movable;
	unsigned long normal_shrink_wrong_boundary;
	unsigned long normal_shrink_repolluted_boundary;
	unsigned long normal_shrink_extent_update_failed;
	unsigned long normal_shrink_stale_after_shrink;
	unsigned long movable_migration_eventlog_complete;
	unsigned long movable_migration_eventlog_incomplete;
	unsigned long normal_shrink_eventlog_complete;
	unsigned long normal_shrink_eventlog_incomplete;
	unsigned long migrate_shrink_summary_complete;
	unsigned long migrate_shrink_summary_mismatch;
	unsigned long hygiene_shrink_sustained_success;
	unsigned long hygiene_shrink_sustained_epochs;
	unsigned long allocations_served_after_expand;
	/* Real unmovable allocations satisfied from newly expanded window area. */
	unsigned long allocated_after_window_expand;
	/* #47: allocations served after conservative window expansion. */
	unsigned long safe_fallback_after_expand_fail;
	/* Real unmovable allocations that fell back after expansion failed. */
	unsigned long final_safe_fallback_after_expand_attempt;
	/* #47: safe fallbacks after a conservative expansion attempt failed. */
	unsigned long off_window_unmovable_violations;
	/* ABI-compatible current unmovable pageblocks outside the window. */
	unsigned long off_window_hybrid_violations;
	/* ABI-compatible current hybrid pageblocks outside the window. */
	unsigned long off_window_unmovable_current;
	/* Current unmovable pageblocks outside the mirrored Madoki window. */
	unsigned long off_window_hybrid_current;
	/* Current hybrid pageblocks outside the mirrored Madoki window. */
	unsigned long off_window_unmovable_events_total;
	/* Monotonic total of observed off-window unmovable increases. */
	unsigned long off_window_hybrid_events_total;
	/* Monotonic total of observed off-window hybrid increases. */
	bool off_window_events_baselined;
	/* True after the current-state gauge has an initial event baseline. */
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
	unsigned long boundary_evac_pages_failed_expected;
	/* Expected no-destination/refusal pages left unmigrated. */
	unsigned long boundary_evac_pages_failed_internal;
	/* Internal-failure pages left unmigrated. */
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
	unsigned long boundary_evac_left_isolated_pages;
	/* Pages left isolated after boundary evacuation validation. */
	unsigned long boundary_evac_eventlog_complete;
	/* Boundary evacuation successful cycles with complete compact evidence. */
	unsigned long boundary_evac_eventlog_incomplete;
	/* Boundary evacuation cycles missing required compact evidence. */
	unsigned long final_fallback_after_evac_fail;
	/* Off-window fallbacks taken after a boundary-evacuation attempt failed. */
	unsigned long allocations_served_after_evac;
	/* Real unmovable allocations satisfied from evacuated window area. */
	unsigned long window_movable_scan_attempted;
	/* #70A: manual movable-evacuation scans of the Madoki window. */
	unsigned long window_movable_scan_pages_seen;
	/* #70A: base pages scanned inside the Madoki window. */
	unsigned long window_movable_source_candidate_lru_base;
	/* #70B-r2: base LRU pages in movable/CMA pageblocks seen as sources. */
	unsigned long window_movable_source_isolated;
	/* #70B: movable source base pages isolated from the Madoki window. */
	unsigned long window_movable_source_isolate_failed;
	/* #70B-r2: source base pages that failed isolation. */
	unsigned long window_movable_target_isolated;
	/* #70B: outside-window target base pages isolated for migration. */
	unsigned long window_movable_migrate_success;
	/* #70B: source base pages migrated out of the Madoki window. */
	unsigned long window_movable_migrate_failed;
	/* #70B: source base pages not migrated by a manual evacuation run. */
	unsigned long window_movable_putback;
	/* #70B: isolated source base pages returned after evacuation failure. */
	unsigned long window_movable_no_source;
	/* #70A: scans that found no bounded movable source page. */
	unsigned long window_movable_no_target;
	/* #70B: batches that could not collect enough outside-window targets. */
	unsigned long window_movable_budget_exhausted;
	/* #70A/#70B: scans stopped by the configured page budget. */
	unsigned long window_movable_aborted_contended;
	/* #70B: manual evacuation aborted after lock contention. */
	unsigned long window_movable_skipped_thp;
	/* #70A/#70B: large/THP source base pages skipped. */
	unsigned long window_movable_skipped_compound;
	/* #70B-r2: non-THP compound source base pages skipped. */
	unsigned long window_movable_skipped_pinned;
	/* #70A/#70B: source base pages skipped because they may be pinned. */
	unsigned long window_movable_skipped_unevictable;
	/* #70B-r2: source base pages skipped because they are unevictable. */
	unsigned long window_movable_skipped_non_lru;
	/* #70B-r2: source base pages skipped because they are not LRU pages. */
	unsigned long window_movable_skipped_not_movable_pageblock;
	/* #70B-r2: source base pages skipped by pageblock migratetype. */
	unsigned long window_movable_skipped_free;
	/* #70B-r2: free base pages seen inside the window. */
	unsigned long window_movable_skipped_reserved;
	/* #70B-r2: reserved/special source base pages skipped. */
	unsigned long window_movable_skipped_offline;
	/* #70B-r2: offline or out-of-zone source PFNs skipped. */
	unsigned long window_movable_skipped_dirty_writeback;
	/* #70A/#70B: dirty or writeback source base pages skipped. */
	unsigned long window_movable_skipped_unmovable;
	/* #70A/#70B: source base pages rejected as currently unmovable. */
	unsigned long window_movable_target_inside_window_rejected;
	/* #70B: target free-list candidates rejected for overlapping the window. */
	unsigned long window_internal_adopt_attempted;
	/* #73C: attempts to adopt fully-free MOVABLE pageblocks inside window. */
	unsigned long window_internal_adopt_candidate;
	/* #73C: in-window fully-free MOVABLE candidates found. */
	unsigned long window_internal_adopt_success;
	/* #73C: candidates reprotected for Madoki/unmovable use. */
	unsigned long window_internal_adopt_reprotect_failed;
	/* #73C: candidates that could not be reprotected. */
	unsigned long window_internal_adopt_extent_inserted;
	/* #73C: extent metadata dirtied/refreshed after internal adoption. */
	unsigned long window_internal_adopt_retry_success;
	/* #73C: original allocation satisfied after internal adoption. */
	unsigned long window_internal_adopt_retry_failed;
	/* #73C: original allocation still failed after internal adoption. */
	unsigned long window_internal_adopt_internal_failure;
	/* #73S: internal adoption failures distinct from expected no-candidate. */
	unsigned long window_adopt_eventlog_complete;
	/* #73S: adoption cycles with complete compact evidence. */
	unsigned long window_adopt_eventlog_incomplete;
	/* #73S: adoption cycles missing required compact evidence. */
	unsigned long window_expand_avoided_by_internal_adopt;
	/* #73C: expansion attempts avoided by internal free adoption. */
	unsigned long window_adopt_attempted;
	/* #73D: adoption attempts across hygiene, allocpath, and refresh. */
	unsigned long window_adopt_source_hygiene;
	/* #73D: adoption attempts sourced from hygiene. */
	unsigned long window_adopt_source_allocpath;
	/* #73D: adoption attempts sourced from the allocation path. */
	unsigned long window_adopt_source_refresh;
	/* #73D: adoption attempts sourced from internal refresh. */
	unsigned long window_adopt_candidate_free;
	/* #73D: fully-free pageblocks seen as adoption candidates. */
	unsigned long window_adopt_candidate_drained;
	/* #73D: pageblocks drained by hygiene and then adopted. */
	unsigned long window_adopt_reprotect_success;
	/* #73D: pageblocks successfully re-protected by adoption. */
	unsigned long window_adopt_reprotect_failed;
	/* #73D: adoption candidates that failed re-protection. */
	unsigned long window_adopt_extent_dirty;
	/* #73D: adoption successes that dirtied extent metadata. */
	unsigned long window_adopt_extent_visible;
	/* #73D: adopted pageblocks visible after an explicit extent refresh. */
	unsigned long window_adopt_retry_alloc_success;
	/* #73D: allocation retries that succeeded after adoption. */
	unsigned long window_adopt_retry_alloc_failed;
	/* #73D: allocation retries that failed after adoption. */
	unsigned long window_internal_refresh_attempts;
	/* #73D: explicit internal refresh trigger attempts. */
	unsigned long window_internal_refresh_scan_pageblocks;
	/* #73D: pageblocks scanned by internal refresh. */
	unsigned long window_internal_refresh_full_scans;
	/* #73E: refresh scans that covered the full current window. */
	unsigned long window_internal_refresh_cursor_wraps;
	/* #73E: refresh cursor wraps while scanning the current window. */
	unsigned long window_internal_refresh_scan_budget_exhausted;
	/* #73E: refresh scans stopped by the scan pageblock budget. */
	unsigned long window_internal_refresh_adopt_budget_exhausted;
	/* #73E: refresh candidates skipped after adopt budget exhaustion. */
	unsigned long window_internal_refresh_scan_coverage_pageblocks;
	/* #73E: cumulative pageblock coverage of refresh-only scans. */
	unsigned long window_internal_refresh_seen_free_movable;
	/* #73D: fully-free MOVABLE pageblocks seen by internal refresh. */
	unsigned long window_internal_refresh_reprotect_success;
	/* #73D: refresh candidates successfully re-protected. */
	unsigned long window_internal_refresh_reprotect_failed;
	/* #73D: refresh candidates that failed re-protection. */
	unsigned long window_internal_refresh_extent_dirty;
	/* #73D: refresh successes that dirtied extent metadata. */
	unsigned long window_internal_refresh_extent_visible;
	/* #73E: refresh successes visible after interval rebuild. */
	unsigned long window_internal_refresh_no_candidate;
	/* #73D: refresh runs that found no candidate. */
	unsigned long window_internal_refresh_budget_exhausted;
	/* #73D: refresh scans stopped by their pageblock budget. */
	unsigned long window_internal_refresh_internal_failure;
	/* #73S: internal refresh failures distinct from expected no-candidate. */
	unsigned long window_refresh_eventlog_complete;
	/* #73S: refresh cycles with complete compact evidence. */
	unsigned long window_refresh_eventlog_incomplete;
	/* #73S: refresh cycles missing required compact evidence. */
	unsigned long window_internal_refresh_cursor_pfn;
	/* #73D: next pageblock cursor for explicit internal refresh. */
	unsigned long window_hygiene_attempts;
	/* #73B: explicit in-window hygiene passes. */
	unsigned long window_hygiene_scan_pageblocks;
	/* #73B: in-window pageblocks classified by hygiene. */
	unsigned long window_hygiene_seen_movable_clean;
	/* #73B: classified pageblocks with MOVABLE clean policy state. */
	unsigned long window_hygiene_seen_hybrid;
	/* #73B: classified pageblocks containing unmovable or unsafe content. */
	unsigned long window_hygiene_seen_unmovable;
	/* #73B: classified pageblocks already protected as unmovable window. */
	unsigned long window_hygiene_seen_free;
	/* #73B: classified movable-clean pageblocks already fully free. */
	unsigned long window_hygiene_movable_pages_seen;
	/* #73B: movable base pages observed inside hygiene candidates. */
	unsigned long window_hygiene_migrate_attempted;
	/* #73B: base pages submitted to hygiene migration. */
	unsigned long window_hygiene_migrate_success;
	/* #73B: base pages migrated out of the active window by hygiene. */
	unsigned long window_hygiene_migrate_failed;
	/* #73B: base pages left after hygiene migration failure. */
	unsigned long window_hygiene_target_not_found;
	/* #73B: hygiene batches without enough outside-window targets. */
	unsigned long window_hygiene_skipped_pinned_or_unsafe;
	/* #73B: source pages skipped as pinned, unevictable, dirty, or unsafe. */
	unsigned long window_hygiene_skipped_budget_exhausted;
	/* #73B: hygiene scans stopped by the configured budget. */
	unsigned long window_hygiene_pageblock_drained;
	/* #73B: movable-clean pageblocks made fully free by hygiene. */
	unsigned long window_hygiene_pageblock_reprotected;
	/* #73B: hygiene pageblocks reprotected for unmovable window use. */
	unsigned long window_hygiene_pageblock_still_polluted;
	/* #73B: hygiene candidates still containing movable/unsafe pages after pass. */
	unsigned long hygiene_enable_attempted;
	/* #73S: explicit validation hygiene enable attempts. */
	unsigned long hygiene_enable_success;
	/* #73S: explicit validation hygiene enable successes. */
	unsigned long hygiene_disable_attempted;
	/* #73S: explicit validation hygiene disable attempts. */
	unsigned long hygiene_disable_success;
	/* #73S: explicit validation hygiene disable successes. */
	unsigned long hygiene_default_off_confirmed;
	/* #73S: boot/default state observed with hygiene disabled. */
	unsigned long hygiene_epoch;
	/* #73S: validation hygiene epoch. */
	unsigned long hygiene_epoch_reset_attempted;
	/* #73S: epoch reset attempts that do not clear internal failures. */
	unsigned long hygiene_epoch_reset_success;
	/* #73S: epoch reset successes. */
	unsigned long hygiene_budget_exhausted;
	/* #73S: bounded hygiene loops stopped by cycle budget. */
	unsigned long hygiene_internal_failure;
	/* #73S: internal hygiene failures distinct from expected bypasses. */
	unsigned long hygiene_eventlog_complete;
	/* #73S: hygiene cycles with complete compact evidence. */
	unsigned long hygiene_eventlog_incomplete;
	/* #73S: hygiene cycles missing required compact evidence. */
	unsigned long hygiene_eventlog_summary_mismatch;
	/* #73S: hygiene compact summary mismatches. */
	unsigned long hygiene_concurrent_stress_started;
	/* #73S: hygiene stress gate start markers. */
	long hygiene_concurrent_stress_rc;
	/* #73S: hygiene stress gate result code. */
	bool hygiene_concurrent_stress_active;
	/* #73S: true while the hygiene stress gate is active. */
	unsigned long hygiene_cycles_attempted_under_stress;
	/* #73S: bounded hygiene cycles attempted while stress-active. */
	unsigned long hygiene_cycles_success_under_stress;
	/* #73S: hygiene cycles that succeeded while stress-active. */
	unsigned long hygiene_expected_bypass_under_stress;
	/* #73S: expected bypass/refusal cases while stress-active. */
	unsigned long hygiene_internal_failure_under_stress;
	/* #73S: internal hygiene failures while stress-active. */
	unsigned long hygiene_movable_inside_blocked_under_stress;
	/* #73S: in-window movable candidates blocked while stress-active. */
	unsigned long hygiene_outside_retry_success_under_stress;
	/* #73S: outside retry successes while stress-active. */
	unsigned long boundary_evac_success_under_stress;
	/* #73S: boundary evacuation successes while stress-active. */
	unsigned long normal_shrink_success_under_stress;
	/* #73S: normal shrink successes while stress-active. */
	unsigned long hygiene_eventlog_drops_under_stress;
	/* #73S: eventlog drops observed during hygiene stress gate. */
	unsigned long hygiene_left_isolated_under_stress;
	/* #73S: isolated pages left during hygiene stress gate. */
	unsigned long hygiene_wrong_boundary_shrink_under_stress;
	/* #73S: wrong-boundary shrink during hygiene stress gate. */
	unsigned long movable_scheduler_schema_version;
	unsigned long movable_scheduler_default_off_confirmed;
	unsigned long movable_scheduler_enable_attempted;
	unsigned long movable_scheduler_enable_success;
	unsigned long movable_scheduler_disable_attempted;
	unsigned long movable_scheduler_disable_success;
	unsigned long movable_scheduler_quiesce_attempted;
	unsigned long movable_scheduler_quiesce_success;
	unsigned long movable_scheduler_quiesce_waited;
	unsigned long movable_scheduler_quiesce_timeout;
	unsigned long movable_scheduler_quiesce_left_isolated_pages;
	unsigned long movable_scheduler_epoch;
	unsigned long movable_scheduler_epoch_reset_attempted;
	unsigned long movable_scheduler_epoch_reset_success;
	unsigned long movable_scheduler_epoch_reset_preserved_failures;
	unsigned long movable_scheduler_reenable_attempted;
	unsigned long movable_scheduler_reenable_success;
	unsigned long movable_scheduler_epoch_monotonic;
	unsigned long movable_scheduler_pending_work;
	unsigned long movable_scheduler_inflight;
	unsigned long movable_scheduler_disabled_no_new_cycles;
	unsigned long movable_scheduler_cycles_after_disable;
	unsigned long movable_scheduler_default_off_violation;
	unsigned long movable_scheduler_final_disabled_confirmed;
	unsigned long movable_scheduler_final_no_pending_work;
	unsigned long movable_scheduler_cycle_attempted;
	unsigned long movable_scheduler_cycle_success;
	unsigned long movable_scheduler_cycle_expected_refusal;
	unsigned long movable_scheduler_cycle_no_candidate_expected;
	unsigned long movable_scheduler_cycle_budget_exhausted_expected;
	unsigned long movable_scheduler_cycle_failed_internal;
	unsigned long movable_scheduler_cycle_retried;
	unsigned long movable_scheduler_cycle_retry_success;
	unsigned long movable_scheduler_cycle_stale_expected;
	unsigned long movable_scheduler_cycle_wrong_boundary_refused;
	unsigned long movable_scheduler_cycle_repollution_refused;
	unsigned long movable_scheduler_cycle_no_safe_destination_expected;
	unsigned long movable_scheduler_cycle_max_cycles_hit;
	unsigned long movable_scheduler_cycle_max_pages_hit;
	unsigned long movable_scheduler_cycle_runtime_budget_hit;
	unsigned long movable_scheduler_cycle_busy_loop_guard_hit;
	unsigned long movable_scheduler_cycle_duplicate_rejected;
	unsigned long movable_scheduler_cycle_replay_rejected;
	unsigned long movable_scheduler_cycle_reentrant_rejected;
	unsigned long scheduler_hygiene_candidates_seen;
	unsigned long scheduler_hygiene_inside_blocked;
	unsigned long scheduler_hygiene_outside_retry_success;
	unsigned long scheduler_hygiene_expected_bypass;
	unsigned long scheduler_boundary_evac_attempt;
	unsigned long scheduler_boundary_evac_success;
	unsigned long scheduler_boundary_evac_pages_migrated;
	unsigned long scheduler_boundary_evac_failed_internal;
	unsigned long scheduler_migration_cycle_success;
	unsigned long scheduler_migration_pages_succeeded;
	unsigned long scheduler_migration_pages_failed_internal;
	unsigned long scheduler_migration_left_isolated_pages;
	unsigned long scheduler_destlog_complete;
	unsigned long scheduler_destlog_bad_page_pb_semantics;
	unsigned long scheduler_destlog_bad_inside_window;
	unsigned long scheduler_destlog_bad_source_pb;
	unsigned long scheduler_destlog_bad_madoki_metadata;
	unsigned long scheduler_destlog_bad_selected_metadata;
	unsigned long scheduler_destlog_bad_consumed_supply;
	unsigned long scheduler_reclassification_attempt;
	unsigned long scheduler_reclassification_success;
	unsigned long scheduler_reclassification_failed_internal;
	unsigned long scheduler_normal_shrink_attempt;
	unsigned long scheduler_normal_shrink_success;
	unsigned long scheduler_normal_shrink_path_used;
	unsigned long scheduler_normal_shrink_wrong_boundary;
	unsigned long scheduler_normal_shrink_repolluted_boundary;
	unsigned long scheduler_normal_shrink_extent_update_failed;
	unsigned long scheduler_normal_shrink_stale_after_shrink;
	unsigned long scheduler_internal_refresh_attempt;
	unsigned long scheduler_internal_refresh_success;
	unsigned long scheduler_internal_refresh_no_candidate_expected;
	unsigned long scheduler_internal_refresh_internal_failure;
	unsigned long scheduler_internal_adopt_attempt;
	unsigned long scheduler_internal_adopt_success;
	unsigned long scheduler_internal_adopt_no_candidate_expected;
	unsigned long scheduler_internal_adopt_extent_inserted;
	unsigned long scheduler_internal_adopt_visible;
	unsigned long scheduler_internal_adopt_internal_failure;
	unsigned long scheduler_expand_avoided_by_internal_adopt;
	unsigned long scheduler_eventlog_schema_version;
	unsigned long scheduler_eventlog_events_written;
	unsigned long scheduler_eventlog_events_dropped;
	unsigned long scheduler_eventlog_overflow_seen;
	unsigned long scheduler_eventlog_bad_run_id;
	unsigned long scheduler_eventlog_bad_sequence;
	unsigned long scheduler_eventlog_missing_required_event;
	unsigned long scheduler_eventlog_summary_mismatch;
	unsigned long scheduler_eventlog_cycle_complete;
	unsigned long scheduler_eventlog_cycle_incomplete;
	unsigned long scheduler_eventlog_complete_for_success;
	unsigned long scheduler_eventlog_complete_for_refusal;
	unsigned long scheduler_eventlog_stress_gate_no_drops;
	unsigned long scheduler_summary_matches_counters;
	unsigned long scheduler_summary_mismatch;
	unsigned long scheduler_refusal_matrix_tested_total;
	unsigned long scheduler_refusal_no_candidate_tested;
	unsigned long scheduler_refusal_stale_generation_tested;
	unsigned long scheduler_refusal_wrong_boundary_tested;
	unsigned long scheduler_refusal_duplicate_tested;
	unsigned long scheduler_refusal_replay_tested;
	unsigned long scheduler_refusal_reentrant_tested;
	unsigned long scheduler_refusal_budget_tested;
	unsigned long scheduler_refusal_no_safe_destination_tested;
	unsigned long scheduler_refusal_emergency_allow_tested;
	unsigned long scheduler_refusal_highatomic_tested;
	unsigned long scheduler_refusal_cma_isolate_tested;
	unsigned long scheduler_refusal_watermark_risk_tested;
	unsigned long scheduler_refusal_consumed_supply_tested;
	unsigned long scheduler_refusal_metadata_tested;
	unsigned long scheduler_refusal_selected_metadata_tested;
	unsigned long scheduler_refusal_immovable_tested;
	unsigned long scheduler_refusal_live_movable_direct_shrink_tested;
	unsigned long scheduler_refusal_repollution_tested;
	unsigned long scheduler_refusal_internal_failure;
	unsigned long scheduler_refusal_all_tested_check_pass;
	unsigned long scheduler_refusal_all_tested_stale_pass;
	unsigned long scheduler_refusal_all_tested_dmesg_zero;
	unsigned long scheduler_refusal_all_tested_left_isolated_zero;
	unsigned long scheduler_failed_legacy;
	unsigned long scheduler_failed_expected;
	unsigned long scheduler_failed_retryable;
	unsigned long scheduler_failed_internal;
	unsigned long scheduler_no_candidate_expected;
	unsigned long scheduler_no_destination_expected;
	unsigned long scheduler_retryable_stale_generation;
	unsigned long scheduler_retryable_repollution;
	unsigned long scheduler_legacy_failed_counter_documented;
	unsigned long scheduler_concurrent_stress_started;
	long scheduler_concurrent_stress_rc;
	bool scheduler_concurrent_stress_active;
	unsigned long scheduler_cycles_attempted_under_stress;
	unsigned long scheduler_cycles_success_under_stress;
	unsigned long scheduler_internal_failure_under_stress;
	unsigned long scheduler_left_isolated_under_stress;
	unsigned long scheduler_wrong_boundary_shrink_under_stress;
	unsigned long pressure_schema_version;
	unsigned long pressure_default_off_confirmed;
	unsigned long pressure_default_off_suppressed;
	unsigned long pressure_default_off_violation;
	unsigned long pressure_pending_signals;
	unsigned long pressure_queued_work;
	unsigned long pressure_inflight_signal;
	unsigned long pressure_final_disabled_confirmed;
	unsigned long pressure_final_no_pending_work;
	unsigned long pressure_epoch;
	unsigned long pressure_epoch_reset_attempted;
	unsigned long pressure_epoch_reset_success;
	unsigned long pressure_epoch_reset_preserved_failures;
	unsigned long pressure_quiesce_attempted;
	unsigned long pressure_quiesce_success;
	unsigned long pressure_quiesce_timeout;
	unsigned long pressure_signal_observed_total;
	unsigned long pressure_observe_only_signals;
	unsigned long pressure_observe_only_would_schedule;
	unsigned long pressure_observe_only_scheduler_queued;
	unsigned long pressure_observe_only_migration_attempted;
	unsigned long pressure_observe_only_evac_attempted;
	unsigned long pressure_observe_only_reclassification_attempted;
	unsigned long pressure_observe_only_normal_shrink_attempted;
	unsigned long pressure_observe_only_extent_mutation;
	unsigned long pressure_observe_only_no_mutation_confirmed;
	unsigned long pressure_execute_disabled_suppressed;
	unsigned long pressure_scheduler_queue_attempted;
	unsigned long pressure_scheduler_queue_success;
	unsigned long pressure_scheduler_queue_coalesced;
	unsigned long pressure_scheduler_queue_deduped;
	unsigned long pressure_scheduler_queue_rate_limited_expected;
	unsigned long pressure_scheduler_queue_depth_max;
	unsigned long pressure_scheduler_queue_overflow;
	unsigned long pressure_scheduler_queue_failed_internal;
	unsigned long pressure_scheduler_cycle_attempted;
	unsigned long pressure_scheduler_cycle_success;
	unsigned long pressure_scheduler_cycle_expected_refusal;
	unsigned long pressure_scheduler_cycle_no_candidate_expected;
	unsigned long pressure_scheduler_cycle_failed_internal;
	unsigned long pressure_scheduler_cycles_after_disable;
	unsigned long pressure_boundary_evac_attempt;
	unsigned long pressure_boundary_evac_success;
	unsigned long pressure_boundary_evac_pages_migrated;
	unsigned long pressure_migration_cycle_success;
	unsigned long pressure_migration_pages_succeeded;
	unsigned long pressure_migration_pages_failed_internal;
	unsigned long pressure_migration_left_isolated_pages;
	unsigned long pressure_destlog_complete;
	unsigned long pressure_destlog_bad_inside_window;
	unsigned long pressure_destlog_bad_source_pb;
	unsigned long pressure_destlog_bad_metadata;
	unsigned long pressure_destlog_bad_selected_metadata;
	unsigned long pressure_destlog_bad_consumed_supply;
	unsigned long pressure_reclassification_success;
	unsigned long pressure_normal_shrink_success;
	unsigned long pressure_normal_shrink_path_used;
	unsigned long pressure_normal_shrink_wrong_boundary;
	unsigned long pressure_normal_shrink_repolluted_boundary;
	unsigned long pressure_normal_shrink_stale_after_shrink;
	unsigned long pressure_eventlog_events_written;
	unsigned long pressure_eventlog_events_dropped;
	unsigned long pressure_eventlog_overflow_seen;
	unsigned long pressure_eventlog_bad_run_id;
	unsigned long pressure_eventlog_bad_sequence;
	unsigned long pressure_eventlog_missing_required_event;
	unsigned long pressure_eventlog_summary_mismatch;
	unsigned long pressure_eventlog_signal_complete;
	unsigned long pressure_signal_incomplete;
	u64 pressure_next_signal_id;
	u64 pressure_last_signal_id;
	unsigned long pressure_last_stamp;
	unsigned long pressure_last_queue_jiffies;
	unsigned long pressure_last_window_generation;
	u32 pressure_last_source_class;
	u32 pressure_last_old_right;
	u32 pressure_last_new_right;
	bool pressure_last_observe_only;
	bool pressure_last_execute_mode;
	bool pressure_last_would_schedule;
	bool pressure_last_queued;
	unsigned long unmovable_pressure_schema_version;
	unsigned long unmovable_pressure_default_off_confirmed;
	unsigned long unmovable_pressure_default_off_suppressed;
	unsigned long unmovable_pressure_default_off_violation;
	unsigned long unmovable_pressure_pending_signals;
	unsigned long unmovable_pressure_queued_work;
	unsigned long unmovable_pressure_inflight_signal;
	unsigned long unmovable_pressure_final_disabled_confirmed;
	unsigned long unmovable_pressure_final_no_pending_work;
	unsigned long unmovable_pressure_epoch;
	unsigned long unmovable_pressure_epoch_reset_attempted;
	unsigned long unmovable_pressure_epoch_reset_success;
	unsigned long unmovable_pressure_epoch_reset_preserved_failures;
	unsigned long unmovable_pressure_quiesce_attempted;
	unsigned long unmovable_pressure_quiesce_success;
	unsigned long unmovable_pressure_signal_observed_total;
	unsigned long unmovable_pressure_observe_only_signals;
	unsigned long unmovable_pressure_observe_only_would_schedule;
	unsigned long unmovable_pressure_observe_only_no_mutation_confirmed;
	unsigned long unmovable_pressure_observe_only_worker_queued;
	unsigned long unmovable_pressure_observe_only_migration_attempted;
	unsigned long unmovable_pressure_observe_only_pending_recorded;
	unsigned long unmovable_pressure_observe_only_bounds_mutation;
	unsigned long unmovable_pressure_execute_disabled_suppressed;
	unsigned long unmovable_pressure_queue_attempted;
	unsigned long unmovable_pressure_queue_success;
	unsigned long unmovable_pressure_queue_coalesced;
	unsigned long unmovable_pressure_queue_deduped;
	unsigned long unmovable_pressure_queue_rate_limited_expected;
	unsigned long unmovable_pressure_queue_depth_max;
	unsigned long unmovable_pressure_queue_overflow;
	unsigned long unmovable_pressure_queue_failed_internal;
	unsigned long unmovable_pressure_skip_order;
	unsigned long unmovable_pressure_skip_context;
	unsigned long unmovable_pressure_skip_no_window;
	unsigned long unmovable_pressure_worker_cycle_attempted;
	unsigned long unmovable_pressure_worker_cycle_success;
	unsigned long unmovable_pressure_worker_cycle_no_candidate_expected;
	unsigned long unmovable_pressure_worker_cycle_failed_internal;
	unsigned long unmovable_pressure_worker_cycles_after_disable;
	unsigned long unmovable_pressure_worker_prepare_attempted;
	unsigned long unmovable_pressure_worker_prepare_success;
	unsigned long unmovable_pressure_worker_drain_attempted;
	unsigned long unmovable_pressure_worker_drain_success;
	unsigned long unmovable_pressure_worker_pending_recorded;
	unsigned long unmovable_pressure_worker_pending_live_refused;
	unsigned long unmovable_pressure_pending_cleared;
	unsigned long unmovable_pressure_claim_seen;
	unsigned long unmovable_pressure_claim_matched;
	unsigned long unmovable_pressure_claim_selected;
	unsigned long unmovable_pressure_claim_success;
	unsigned long unmovable_pressure_claim_lost;
	unsigned long unmovable_pressure_claim_order_mismatch;
	unsigned long unmovable_pressure_claim_expired;
	unsigned long unmovable_pressure_claim_generation_lost;
	unsigned long unmovable_pressure_claim_reprotect_attempted;
	unsigned long unmovable_pressure_claim_reprotect_success;
	unsigned long unmovable_pressure_internal_failure;
	unsigned long unmovable_pressure_eventlog_schema_version;
	unsigned long unmovable_pressure_eventlog_events_written;
	unsigned long unmovable_pressure_eventlog_events_dropped;
	unsigned long unmovable_pressure_eventlog_overflow_seen;
	unsigned long unmovable_pressure_eventlog_bad_sequence;
	unsigned long unmovable_pressure_eventlog_missing_required_event;
	unsigned long unmovable_pressure_eventlog_summary_mismatch;
	struct madoki_unmovable_pressure_event
		unmovable_pressure_eventlog[MADOKI_UNMOVABLE_PRESSURE_EVENT_SLOTS];
	u64 unmovable_pressure_eventlog_next_seq;
	u32 unmovable_pressure_eventlog_count;
	u64 unmovable_pressure_next_signal_id;
	u64 unmovable_pressure_last_signal_id;
	unsigned long unmovable_pressure_last_stamp;
	unsigned long unmovable_pressure_last_queue_jiffies;
	unsigned long unmovable_pressure_last_window_generation;
	u32 unmovable_pressure_last_source_class;
	u32 unmovable_pressure_last_order;
	u32 unmovable_pressure_last_old_left;
	u32 unmovable_pressure_last_old_right;
	u32 unmovable_pressure_last_pending_pb;
	bool unmovable_pressure_last_observe_only;
	bool unmovable_pressure_last_execute_mode;
	bool unmovable_pressure_last_would_schedule;
	bool unmovable_pressure_last_queued;
	unsigned long window_movable_scan_cursor_pfn;
	/* #70B-r2: next manual source-scan PFN cursor, observability only. */
	unsigned long window_pageblock_type_seen_movable;
	/* #71B: in-window pageblock type-set observations to MOVABLE. */
	unsigned long window_pageblock_type_seen_unmovable;
	/* #71B: in-window pageblock type-set observations to UNMOVABLE. */
	unsigned long window_pageblock_type_seen_reclaimable;
	/* #71B: in-window pageblock type-set observations to RECLAIMABLE. */
	unsigned long window_pageblock_type_seen_cma;
	/* #71B: in-window pageblock type-set observations to CMA. */
	unsigned long window_pageblock_type_changed_to_movable;
	/* #71B: in-window non-MOVABLE to MOVABLE type-set observations. */
	unsigned long window_pageblock_type_change_to_movable_blocked;
	/* #71B: future guard counter; remains zero until guard policy exists. */
	unsigned long window_pageblock_type_reprotected;
	/* #71B: future guard counter; remains zero until guard policy exists. */
	unsigned long window_pageblock_type_outside_window_ignored;
	/* #71B: managed pageblock type-set observations outside the window. */
	unsigned long window_pageblock_guard_seen_movable;
	/* #71C1: dry-run guard observations of in-window MOVABLE sets. */
	unsigned long window_pageblock_guard_seen_unmovable;
	/* #71C1: dry-run guard observations of in-window UNMOVABLE sets. */
	unsigned long window_pageblock_guard_seen_reclaimable;
	/* #71C1: dry-run guard observations of in-window RECLAIMABLE sets. */
	unsigned long window_pageblock_guard_seen_cma;
	/* #71C1: dry-run guard observations of in-window CMA sets. */
	unsigned long window_pageblock_guard_seen_isolate;
	/* #71C1: dry-run guard observations of in-window ISOLATE sets. */
	unsigned long window_pageblock_guard_seen_highatomic;
	/* #71C1: dry-run guard observations of in-window HIGHATOMIC sets. */
	unsigned long window_pageblock_guard_seen_other;
	/* #71C1: dry-run guard observations of other in-window type sets. */
	unsigned long window_pageblock_guard_would_reprotect_movable;
	/* #71C1: in-window MOVABLE sets a future guard would re-protect. */
	unsigned long window_pageblock_guard_type_change_observed;
	/* #73A: inside-window pageblock migratetype observations under guard. */
	unsigned long window_pageblock_guard_skipped_gate_disabled;
	/* #73A: inside-window observations skipped because the guard gate was off. */
	unsigned long window_pageblock_guard_would_skip_cma;
	/* #71C1: in-window CMA sets a future guard would leave alone. */
	unsigned long window_pageblock_guard_would_skip_isolate;
	/* #71C1: in-window ISOLATE sets a future guard would leave alone. */
	unsigned long window_pageblock_guard_would_skip_highatomic;
	/* #71C1: in-window HIGHATOMIC sets a future guard would leave alone. */
	unsigned long window_pageblock_guard_would_skip_unmanaged_zone;
	/* #71C1: guard observations skipped because the zone is unmanaged. */
	unsigned long window_pageblock_guard_would_skip_outside_window;
	/* #71C1: guard observations skipped outside the Madoki window. */
	unsigned long window_pageblock_guard_reprotect_attempted;
	/* #71C2: newly in-window pageblocks checked for re-protection. */
	unsigned long window_pageblock_guard_reprotect_success;
	/* #71C2: newly in-window MOVABLE pageblocks re-protected. */
	unsigned long window_pageblock_guard_reprotect_skipped_unmovable;
	/* #71C2: already-UNMOVABLE pageblocks skipped during re-protect. */
	unsigned long window_pageblock_guard_reprotect_skipped_reclaimable;
	/* #71C2: RECLAIMABLE pageblocks left unchanged. */
	unsigned long window_pageblock_guard_reprotect_skipped_cma;
	/* #71C2: CMA pageblocks never re-protected. */
	unsigned long window_pageblock_guard_reprotect_skipped_isolate;
	/* #71C2: ISOLATE pageblocks never re-protected. */
	unsigned long window_pageblock_guard_reprotect_skipped_highatomic;
	/* #71C2: HIGHATOMIC pageblocks never re-protected. */
	unsigned long window_pageblock_guard_reprotect_skipped_not_eligible;
	/* #73A: re-protect skips because the pageblock was not safely eligible. */
	unsigned long window_pageblock_guard_reprotect_skipped_lock_contended;
	/* #73A: re-protect skips because zone lock could not be acquired safely. */
	unsigned long window_pageblock_guard_reprotect_skipped_unmanaged_zone;
	/* #71C2: re-protect skipped because the zone is unmanaged. */
	unsigned long window_pageblock_guard_reprotect_skipped_outside_window;
	/* #71C2: re-protect skipped outside the current Madoki window. */
	unsigned long window_pageblock_guard_reprotect_on_expand;
	/* #71C2: re-protect checks caused by window expansion. */
	unsigned long window_pageblock_guard_next_expand_seen_movable;
	/* #71C2-r2: next expansion boundary currently MOVABLE. */
	unsigned long window_pageblock_guard_next_expand_seen_unmovable;
	/* #71C2-r2: next expansion boundary currently UNMOVABLE. */
	unsigned long window_pageblock_guard_next_expand_seen_reclaimable;
	/* #71C2-r2: next expansion boundary currently RECLAIMABLE. */
	unsigned long window_pageblock_guard_next_expand_seen_cma;
	/* #71C2-r2: next expansion boundary currently CMA. */
	unsigned long window_pageblock_guard_next_expand_seen_isolate;
	/* #71C2-r2: next expansion boundary currently ISOLATE. */
	unsigned long window_pageblock_guard_next_expand_seen_highatomic;
	/* #71C2-r2: next expansion boundary currently HIGHATOMIC. */
	unsigned long window_pageblock_guard_would_reprotect_on_next_expand;
	/* #71C2-r2: next expansion boundary would be re-protected. */
	unsigned long window_movable_alloc_candidate_inside;
	/* #72A: movable allocation candidates overlapping the window. */
	unsigned long window_movable_alloc_candidate_outside;
	/* #72A: movable allocation candidates outside the window. */
	unsigned long window_movable_alloc_inside_would_block;
	/* #72A: in-window movable candidates that a future guard would block. */
	unsigned long window_movable_alloc_pcp_inside;
	/* #72A: PCP-pop movable candidates overlapping the window. */
	unsigned long window_movable_alloc_bulk_inside;
	/* #72A: bulk-refill movable candidates overlapping the window. */
	unsigned long window_movable_alloc_fallback_inside;
	/* #72A: fallback movable candidates overlapping the window. */
	unsigned long window_movable_alloc_direct_inside;
	/* #73S: direct-buddy movable candidates overlapping the window. */
	unsigned long window_movable_alloc_fallback_outside;
	/* #72A: fallback movable candidates outside the window. */
	unsigned long window_movable_alloc_highorder_inside;
	/* #72A: high-order movable candidates overlapping the window. */
	unsigned long window_movable_alloc_overlap_inside;
	/* #72A: selected movable PFN ranges overlapping the window. */
	unsigned long window_movable_alloc_non_movable_ignored;
	/* #72A: non-MOVABLE allocation candidates ignored by this observer. */
	unsigned long window_movable_alloc_zone_unmanaged_ignored;
	/* #72A: MOVABLE candidates ignored because the zone is unmanaged. */
	unsigned long window_movable_alloc_inside_blocked;
	/* #72B1: in-window movable candidates rejected by the gate. */
	unsigned long window_movable_alloc_outside_selected_after_block;
	/* #72B1: outside-window movable candidate selected after a reject. */
	unsigned long window_movable_alloc_no_outside_candidate;
	/* #72B1: no outside-window replacement found within bounded search. */
	unsigned long window_movable_alloc_inside_emergency_allowed;
	/* #72B1: explicit emergency allows; remains zero by default. */
	unsigned long window_compaction_capture_inside_blocked;
	/* Reject a movable direct-compaction capture inside the window. */
	unsigned long window_movable_alloc_inside_oom_rescue;
	/* Completed in-window handoffs at the final pre-OOM rescue attempt. */
	unsigned long window_movable_alloc_pcp_inside_blocked;
	/* #72B1: PCP-pop in-window movable candidates rejected. */
	unsigned long window_movable_alloc_bulk_inside_blocked;
	/* #72B1: bulk-refill in-window movable candidates rejected. */
	unsigned long window_movable_alloc_fallback_inside_blocked;
	/* #73S: fallback in-window movable candidates rejected. */
	unsigned long window_movable_alloc_direct_inside_blocked;
	/* #73S: direct-buddy in-window movable candidates rejected. */
	unsigned long window_movable_alloc_pcp_retry_outside_success;
	/* #72B1: PCP-pop outside replacement selected after a reject. */
	unsigned long window_movable_alloc_bulk_retry_outside_success;
	/* #72B1: bulk-refill outside replacement selected after a reject. */
	unsigned long window_movable_alloc_fallback_retry_outside_success;
	/* #73S: fallback outside replacement selected after a reject. */
	unsigned long window_movable_alloc_direct_retry_outside_success;
	/* #73S: direct-buddy outside replacement selected after a reject. */
	unsigned long window_movable_alloc_special_ignored;
	/* #73S: special movable candidates ignored or bypassed. */
	unsigned long window_movable_alloc_highatomic_ignored;
	/* #73S: highatomic movable contexts bypassed. */
	unsigned long window_movable_alloc_cma_or_isolate_ignored;
	/* #73S: CMA or isolate candidates bypassed. */
	unsigned long window_movable_alloc_watermark_risk_bypassed;
	/* #73S: watermark-risk contexts allowed instead of blocked. */
	unsigned long window_movable_alloc_wrong_migratetype_rejected;
	/* #73S: non-MOVABLE free-list migratetypes rejected as retry targets. */
	unsigned long window_movable_alloc_internal_failure;
	/* #73S: internal movable-allocation hygiene failures. */
	unsigned long cache_validation_epoch;
	/* #73Y: current movable cache validation epoch for window bounds. */
	unsigned long cache_validation_epoch_bumps;
	/* #73Y: accepted window publications that changed the cache epoch. */
	unsigned long cache_validation_default_off_confirmed;
	/* #73Y: cache coherence validation confirmed disabled by default. */
	unsigned long cache_validation_enable_attempted;
	/* #73Y: explicit cache validation enable attempts. */
	unsigned long cache_validation_enable_success;
	/* #73Y: explicit cache validation enable successes. */
	unsigned long cache_validation_disable_attempted;
	/* #73Y: explicit cache validation disable attempts. */
	unsigned long cache_validation_disable_success;
	/* #73Y: explicit cache validation disable successes. */
	unsigned long cache_validation_probe_attempted;
	/* #73Y: deterministic cache-transition probes attempted. */
	unsigned long cache_validation_probe_success;
	/* #73Y: deterministic cache-transition probes completed. */
	unsigned long cache_validation_expected_no_candidate;
	/* #73Y: probes with source-visible absent candidates. */
	unsigned long cache_validation_internal_failure;
	/* #73Y: internal cache-coherence validation failures. */
	unsigned long cache_pcp_existing_checked;
	/* #73Y: existing PCP entries checked against current window. */
	unsigned long cache_pcp_refill_checked;
	/* #73Y: PCP refill entries checked against current window. */
	unsigned long cache_bulk_checked;
	/* #73Y: exported/bulk-style movable entries checked. */
	unsigned long cache_direct_checked;
	/* #73Y: direct buddy movable returns observed at handoff. */
	unsigned long cache_fallback_checked;
	/* #73Y: fallback movable returns observed at handoff. */
	unsigned long cache_inside_candidate_seen;
	/* #73Y: strict-mode candidates overlapping the current window. */
	unsigned long cache_inside_blocked;
	/* #73Y: strict-mode inside-window candidates rejected. */
	unsigned long cache_outside_retry_success;
	/* #73Y: outside-window replacement after strict rejection. */
	unsigned long cache_expected_no_outside;
	/* #73Y: bounded retry found no outside replacement. */
	unsigned long cache_strict_inside_returned;
	/* #73Y: strict-mode inside-window movable pages returned to caller. */
	unsigned long cache_free_to_pcp_checked;
	/* #73Y: movable free-to-PCP entries checked against current window. */
	unsigned long cache_free_to_pcp_inside;
	/* #73Y: movable free-to-PCP entries inside current window. */
	unsigned long cache_stale_generation_seen;
	/* #73Y: stale cache generation observed at validation handoff. */
	unsigned long cache_stale_generation_refused;
	/* #73Y: stale cache generation rejected/retried. */
	unsigned long phase40_path_coverage_probe_attempted;
	/* #73AB: non-mutating fixed-window Phase40 path probes attempted. */
	unsigned long phase40_path_coverage_probe_success;
	/* #73AB: Phase40 path probes completed without bounds mutation. */
	unsigned long phase40_path_coverage_probe_skipped_disabled;
	/* #73AB: Phase40 path probes skipped because strict controls changed. */
	unsigned long phase40_path_coverage_probe_no_window;
	/* #73AB: Phase40 path probes skipped because no window was published. */
	unsigned long phase40_path_coverage_probe_bounds_changed;
	/* #73AB: Phase40 path probes rejected because bounds/generation changed. */
	unsigned long madoki_73ac_direct_seed_attempted;
	/* #73AC: setup-only direct-buddy movable free-list seeds attempted. */
	unsigned long madoki_73ac_direct_seed_success;
	/* #73AC: setup-only direct-buddy movable free-list seeds installed. */
	unsigned long madoki_73ac_direct_seed_failed;
	/* #73AC: setup-only direct-buddy movable free-list seeds unavailable. */
	unsigned long madoki_73ac_direct_seed_candidate_pfn;
	unsigned long madoki_73ac_direct_seed_replacement_pfn;
	u32 madoki_73ac_direct_seed_order;
	u32 madoki_73ac_direct_seed_candidate_start_pb;
	u32 madoki_73ac_direct_seed_candidate_end_pb;
	u32 madoki_73ac_direct_seed_replacement_start_pb;
	u32 madoki_73ac_direct_seed_replacement_end_pb;
	u32 madoki_73ac_direct_seed_window_left_pb;
	u32 madoki_73ac_direct_seed_window_right_pb;
	unsigned long madoki_73ac_bestfit_seed_attempted;
	/* #73AC: setup-only unmovable best-fit free-list seeds attempted. */
	unsigned long madoki_73ac_bestfit_seed_success;
	/* #73AC: setup-only unmovable best-fit free-list seeds installed. */
	unsigned long madoki_73ac_bestfit_seed_failed;
	/* #73AC: setup-only unmovable best-fit free-list seeds unavailable. */
	unsigned long madoki_73ac_bestfit_seed_candidate_pfn;
	unsigned long madoki_73ac_bestfit_seed_risk;
	u32 madoki_73ac_bestfit_seed_order;
	u32 madoki_73ac_bestfit_seed_migratetype;
	u32 madoki_73ac_bestfit_seed_class;
	u32 madoki_73ac_bestfit_seed_candidate_start_pb;
	u32 madoki_73ac_bestfit_seed_candidate_end_pb;
	u32 madoki_73ac_bestfit_seed_window_left_pb;
	u32 madoki_73ac_bestfit_seed_window_right_pb;
	unsigned long madoki_73ac_fallback_seed_attempted;
	/* #73AC: setup-only fallback/steal movable-path seeds attempted. */
	unsigned long madoki_73ac_fallback_seed_success;
	/* #73AC: setup-only fallback/steal movable-path seeds installed. */
	unsigned long madoki_73ac_fallback_seed_failed;
	/* #73AC: setup-only fallback/steal movable-path seeds unavailable. */
	unsigned long madoki_73ac_fallback_seed_prepare_attempted;
	/* #73AC: setup-only bounded fallback free-list preparation attempted. */
	unsigned long madoki_73ac_fallback_seed_prepare_converted;
	/* #73AC: setup-only bounded fallback free-list blocks converted. */
	unsigned long madoki_73ac_fallback_seed_prepare_limit_hit;
	/* #73AC: setup-only fallback preparation skipped by conversion cap. */
	unsigned long madoki_73ac_fallback_seed_prepare_no_pair;
	/* #73AC: setup-only fallback preparation skipped without an exact pair. */
	unsigned long madoki_73ac_fallback_seed_prepare_existing_fallback;
	/* #73AC: setup-only fallback preparation skipped for existing fallback list. */
	u32 madoki_73ac_fallback_seed_prepare_target_order;
	u32 madoki_73ac_fallback_seed_prepare_from_mt;
	u32 madoki_73ac_fallback_seed_prepare_to_mt;
	unsigned long madoki_73ac_fallback_seed_candidate_pfn;
	unsigned long madoki_73ac_fallback_seed_replacement_pfn;
	u32 madoki_73ac_fallback_seed_order;
	u32 madoki_73ac_fallback_seed_current_order;
	u32 madoki_73ac_fallback_seed_fallback_mt;
	u32 madoki_73ac_fallback_seed_candidate_start_pb;
	u32 madoki_73ac_fallback_seed_candidate_end_pb;
	u32 madoki_73ac_fallback_seed_replacement_start_pb;
	u32 madoki_73ac_fallback_seed_replacement_end_pb;
	u32 madoki_73ac_fallback_seed_window_left_pb;
	u32 madoki_73ac_fallback_seed_window_right_pb;
	u32 madoki_73ac_fallback_seed_diag_reason;
	u32 madoki_73ac_fallback_seed_diag_order;
	u32 madoki_73ac_fallback_seed_diag_mt;
	unsigned long madoki_73ac_fallback_seed_diag_candidate_pfn;
	unsigned long madoki_73ac_fallback_seed_diag_replacement_pfn;
	u32 madoki_73ac_fallback_seed_diag_candidate_start_pb;
	u32 madoki_73ac_fallback_seed_diag_candidate_end_pb;
	u32 madoki_73ac_fallback_seed_diag_replacement_start_pb;
	u32 madoki_73ac_fallback_seed_diag_replacement_end_pb;
	unsigned long madoki_73ac_fallback_seed_diag_skip_pcp;
	unsigned long madoki_73ac_fallback_seed_diag_movable_available;
	unsigned long madoki_73ac_fallback_seed_diag_cannot_steal;
	unsigned long madoki_73ac_fallback_seed_diag_no_fallback_list;
	unsigned long madoki_73ac_fallback_seed_diag_invalid_candidate;
	unsigned long madoki_73ac_fallback_seed_diag_no_replacement;
	unsigned long madoki_73ac_fallback_seed_diag_setup_failed;
	unsigned long madoki_73ac_fallback_seed_diag_range_failed;
	u64 madoki_73ac_real_next_seq;
	/* #73AC: next sequence for real/synthetic movable path event ring. */
	u64 madoki_73ac_real_next_cookie;
	/* #73AC: next request cookie for movable path correlation. */
	u32 madoki_73ac_real_event_count;
	/* #73AC: valid entries retained in the movable path event ring. */
	unsigned long madoki_73ac_real_events_written;
	unsigned long madoki_73ac_real_events_dropped;
	unsigned long madoki_73ac_bad_sequence;
	unsigned long madoki_73ac_bad_request_cookie;
	unsigned long madoki_73ac_bad_origin;
	unsigned long madoki_73ac_primary_path_double_count;
	unsigned long madoki_73ac_request_event_summary_mismatch;
	unsigned long madoki_73ac_real_inside_candidate_events[MADOKI_73AC_PATH_COUNT];
	unsigned long madoki_73ac_real_blocked_candidate_events[MADOKI_73AC_PATH_COUNT];
	unsigned long madoki_73ac_real_requests_with_inside_candidate[MADOKI_73AC_PATH_COUNT];
	unsigned long madoki_73ac_real_requests_final_outside_success[MADOKI_73AC_PATH_COUNT];
	unsigned long madoki_73ac_real_requests_final_inside[MADOKI_73AC_PATH_COUNT];
	unsigned long madoki_73ac_real_requests_failed_cleanly[MADOKI_73AC_PATH_COUNT];
	unsigned long madoki_73ac_real_caller_final_outside_success[MADOKI_73AC_PATH_COUNT];
	unsigned long madoki_73ac_real_caller_final_inside[MADOKI_73AC_PATH_COUNT];
	unsigned long madoki_73ac_real_caller_failed_cleanly[MADOKI_73AC_PATH_COUNT];
	unsigned long madoki_73ac_synthetic_inside_candidate_events[MADOKI_73AC_PATH_COUNT];
	unsigned long madoki_73ac_synthetic_blocked_candidate_events[MADOKI_73AC_PATH_COUNT];
	struct madoki_73ac_real_path_event
		madoki_73ac_real_events[MADOKI_73AC_REAL_PATH_EVENT_SLOTS];
	u64 madoki_73ac_bestfit_next_seq;
	/* #73AC: next sequence for best-fit candidate-set proof ring. */
	u64 madoki_73ac_bestfit_next_cookie;
	/* #73AC: next request cookie for best-fit proof correlation. */
	u32 madoki_73ac_bestfit_event_count;
	/* #73AC: valid entries retained in the best-fit proof ring. */
	unsigned long madoki_73ac_bestfit_events_written;
	unsigned long madoki_73ac_bestfit_events_dropped;
	unsigned long madoki_73ac_bestfit_candidate_snapshot_truncated;
	unsigned long madoki_73ac_bestfit_candidate_snapshot_bad_generation;
	unsigned long madoki_73ac_bestfit_candidate_snapshot_summary_mismatch;
	unsigned long madoki_73ac_bestfit_nonminimal_selection;
	unsigned long madoki_73ac_bestfit_outside_return_while_valid_fit_existed;
	unsigned long madoki_73ac_bestfit_movable_request_used_bestfit;
	struct madoki_73ac_bestfit_event
		madoki_73ac_bestfit_events[MADOKI_73AC_BESTFIT_EVENT_SLOTS];
	u64 madoki_fix1_summary_next_seq;
	u32 madoki_fix1_summary_count;
	unsigned long madoki_fix1_summaries_written;
	unsigned long madoki_fix1_summaries_dropped;
	unsigned long madoki_fix1_budget_exhausted;
	unsigned long madoki_fix1_revisit_exhausted;
	unsigned long madoki_fix1_drain_exhausted;
	unsigned long madoki_fix1_refill_exhausted;
	unsigned long madoki_fix1_fallback_exhausted;
	unsigned long madoki_fix1_emergency_bypass;
	unsigned long madoki_fix1_latency_tripwire;
	unsigned long madoki_fix1_detail_suppressed;
	unsigned long madoki_fix1_outside_candidate_failures;
	unsigned long madoki_fix1_clean_failure_after_limit;
	unsigned long madoki_fix1_zero_lower_bound_continued;
	unsigned long madoki_fix1_zero_lower_bound_outside_success;
	unsigned long madoki_fix1_outside_free_movable_estimate_last;
	unsigned long madoki_fix1_progress_shrink_requests;
	struct madoki_fix1_request_summary
		madoki_fix1_summaries[MADOKI_FIX1_REQUEST_SUMMARY_SLOTS];
	unsigned long window_purity_audit_attempted;
	/* #73AB: explicit bounded fixed-interval purity audits requested. */
	unsigned long window_purity_audit_success;
	/* #73AB: bounded purity audits with a cached snapshot. */
	unsigned long window_purity_audit_skipped_disabled;
	/* #73AB: purity audit triggers ignored while disabled/default-off. */
	unsigned long window_purity_audit_no_window;
	/* #73AB: purity audit triggers with no usable current window. */
	unsigned long window_purity_audit_invalid_interval;
	/* #73AB: purity audit triggers outside the current window. */
	unsigned long window_purity_audit_budget_exhausted;
	/* #73AB: purity audit interval clipped by the configured budget. */
	unsigned long window_purity_audit_epoch;
	/* #73AB: successful cached purity snapshot generation. */
	u32 window_purity_audit_last_start_pb;
	/* #73AB: first pageblock included in the last purity snapshot. */
	u32 window_purity_audit_last_end_pb;
	/* #73AB: last pageblock included in the last purity snapshot. */
	u32 window_purity_audit_last_scanned_pageblocks;
	/* #73AB: pageblocks scanned by the last purity snapshot. */
	u32 window_purity_audit_last_window_left_pb;
	/* #73AB: window left bound observed by the last purity snapshot. */
	u32 window_purity_audit_last_window_right_pb;
	/* #73AB: window right bound observed by the last purity snapshot. */
	unsigned long window_purity_audit_last_free_pages;
	/* #73AB: free pages in the audited interval. */
	unsigned long window_purity_audit_last_eligible_migratable_pages;
	/* #73AB: base LRU/movable pages eligible for bounded evacuation. */
	unsigned long window_purity_audit_last_migrated_pages;
	/* #73AB: pages migrated by this snapshot trigger; zero by design. */
	unsigned long window_purity_audit_last_isolated_pages;
	/* #73AB: pages isolated by this snapshot trigger; zero by design. */
	unsigned long window_purity_audit_last_unevictable_pages;
	/* #73AB: unevictable pages in the audited interval. */
	unsigned long window_purity_audit_last_busy_or_refused_pages;
	/* #73AB: temporarily unsafe dirty/writeback or isolated pages. */
	unsigned long window_purity_audit_last_other_non_migratable_pages;
	/* #73AB: source-audited non-migratable pages in the interval. */
	unsigned long window_purity_audit_last_unknown_pages;
	/* #73AB: unknown, offline, hwpoison, or zone-device pages. */
	unsigned long window_purity_audit_last_pinned_confirmed_pages;
	/* #73AB: confirmed pinned pages; stays zero without reliable proof. */
	unsigned long window_purity_audit_last_possibly_pinned_pages;
	/* #73AB: folio_maybe_dma_pinned pages, not counted as confirmed pins. */
	unsigned long window_purity_audit_last_thp_pages;
	/* #73AB: PMD-mappable THP pages observed by the bounded snapshot. */
	unsigned long window_purity_audit_last_compound_pages;
	/* #73AB: non-THP compound pages observed by the bounded snapshot. */
	unsigned long window_purity_audit_last_unsafe_pageblocks;
	/* #73AB: audited pageblocks containing unsafe/unvalidated pages. */
	unsigned long window_purity_audit_last_movable_clean_pageblocks;
	/* #73AB: audited pageblocks classified movable-clean by metadata. */
	unsigned long window_purity_audit_last_hybrid_pageblocks;
	/* #73AB: audited pageblocks classified hybrid by metadata. */
	unsigned long window_purity_audit_last_unmovable_pageblocks;
	/* #73AB: audited pageblocks classified unmovable by metadata. */
	unsigned long window_purity_audit_last_other_pageblocks;
	/* #73AB: audited pageblocks with other/unavailable metadata class. */
	bool window_expand_boundary_reprotect_pending;
	/* #71C6: transient marker for boundary expansion re-protect reach. */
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

static inline void madoki_record_offwindow_current(struct madoki_zone *mz,
						   unsigned long unmovable,
						   unsigned long hybrid)
{
	if (!mz->off_window_events_baselined) {
		mz->off_window_events_baselined = true;
		goto update_current;
	}

	if (unmovable > mz->off_window_unmovable_current)
		mz->off_window_unmovable_events_total +=
			unmovable - mz->off_window_unmovable_current;
	if (hybrid > mz->off_window_hybrid_current)
		mz->off_window_hybrid_events_total +=
			hybrid - mz->off_window_hybrid_current;

update_current:
	mz->off_window_unmovable_current = unmovable;
	mz->off_window_hybrid_current = hybrid;
	mz->off_window_unmovable_violations = unmovable;
	mz->off_window_hybrid_violations = hybrid;
}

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
