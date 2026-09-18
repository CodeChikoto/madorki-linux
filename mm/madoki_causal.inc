/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Private page_alloc.c observation implementation. No allocator decisions.
 * One registered native task; bounded nested scopes and four candidate slots.
 * The task is the only scope/operation writer. Publication uses causal_lock;
 * it never takes a zone lock, allocates, or prints while holding that lock.
 * Zone observations at allocator return happen before taking causal_lock.
 */
#define MADOKI_CAUSAL_SLOTS 4
#define MADOKI_CAUSAL_DEPTH 8

#define MADOKI_CAUSAL_FIELDS(F) \
	F(state) F(epoch) F(record_seq) F(cookie) F(parent_cookie) F(depth) \
	F(bulk) F(pid) F(tgid) F(task_start_ns) F(request_start_ns) \
	F(fault_cookie) F(fault_begin_ns) F(fault_end_ns) F(fault_address) \
	F(vma_start) F(vma_end) F(fault_flags) F(range_start) F(range_end) \
	F(operation_id) F(object_id) F(tick) F(phase) \
	F(site) F(marker_ns) F(marker_seq) F(marker_cpu) \
	F(ctx_present) F(active) F(strict) F(live_exhausted) \
	F(marker_emergency) F(marker_bypass) F(sample_valid) F(sample_ns) \
	F(sample_free) F(sample_capacity) F(cached_lower_bound) \
	F(bound_nid) F(bound_zone) F(sample_generation) \
	F(bound_start_pfn) F(bound_end_pfn) F(marker_generation) \
	F(marker_window_consistent) F(marker_policy_active) \
	F(candidate_budget) F(revisit_limit) F(candidate_checks) \
	F(unique_pfns) F(same_pfn_revisits) F(max_same_pfn_revisit) \
	F(budget_exhausted) F(revisit_exhausted) F(set_exhausted) \
	F(drain_exhausted) F(refill_exhausted) F(fallback_exhausted) \
	F(refills) F(fallbacks) F(gfp) F(alloc_flags_or) \
	F(last_attempt_gfp) F(last_attempt_flags) F(order) F(migratetype) \
	F(return_ns) F(return_seq) F(return_cpu) F(return_emergency) \
	F(return_bypass) F(return_flags_or) F(return_gfp) F(return_actual_flags) \
	F(return_pfn) F(return_order) F(return_nid) F(return_zone) \
	F(return_zone_start) F(return_zone_end) F(return_window_valid) \
	F(return_window_active) F(return_window_start) F(return_window_end) \
	F(return_generation) F(bound_generation_at_return) F(return_policy_active) \
	F(return_extent_valid) F(return_outside) F(pte_installed) F(pte_pfn) \
	F(pte_order) F(fault_end_seq) F(fault_end_policy_active) F(qualified) \
	F(payload_cookie) F(payload_parent_cookie) F(payload_depth) \
	F(payload_requests) F(payload_return_ns) F(payload_return_seq) \
	F(payload_pfn) F(payload_order) F(payload_valid)

struct madoki_causal_record {
#define MADOKI_CAUSAL_DECLARE(name) u64 name;
	MADOKI_CAUSAL_FIELDS(MADOKI_CAUSAL_DECLARE)
#undef MADOKI_CAUSAL_DECLARE
};

struct madoki_causal_scope {
	u64 cookie, start_ns, operation_id, object_id;
	unsigned long address, vma_start, vma_end, range_start, range_end;
	u32 flags, tick, phase;
	bool valid;
	u64 payload_cookie, payload_parent_cookie;
	u64 payload_return_ns, payload_return_seq;
	unsigned long payload_pfn;
	unsigned int payload_depth, payload_requests, payload_order;
	bool payload_finished, payload_success, payload_closed, payload_valid;
};

enum madoki_causal_counter {
	CAUSAL_REQUESTS, CAUSAL_VALID_SAMPLES, CAUSAL_ZERO_SAMPLES,
	CAUSAL_LIVE_EXHAUSTED_REQUESTS, CAUSAL_OLD_TRUE_REQUESTS,
	CAUSAL_OLD_TRUE_CHECKS, CAUSAL_RETURN_SUCCESS, CAUSAL_RETURN_FAILURE,
	CAUSAL_RETURN_EMERGENCY, CAUSAL_NATIVE_FAULTS, CAUSAL_PTE_RETURNS,
	CAUSAL_RETAINED, CAUSAL_CANDIDATE_FULL, CAUSAL_ORIGIN_GAP,
	CAUSAL_NESTING_LOSS, CAUSAL_AFTER_WITNESS, CAUSAL_UNQUALIFIED,
	CAUSAL_BULK_DIAGNOSTIC, CAUSAL_NONPAYLOAD, CAUSAL_COUNTER_COUNT
};

static const char * const madoki_causal_counter_names[] = {
	"registered_requests", "valid_samples", "zero_samples",
	"live_exhausted_requests", "old_true_requests", "old_true_checks",
	"allocator_success", "allocator_failure", "return_emergency",
	"native_faults", "pte_returns", "retained", "candidate_full",
	"origin_gap", "nesting_loss", "detail_after_witness_skipped",
	"unqualified_candidates", "bulk_diagnostic", "nonpayload_old_requests"
};

bool madoki_causal_enabled __read_mostly;
static DEFINE_MUTEX(madoki_causal_control_lock);
static DEFINE_RAW_SPINLOCK(madoki_causal_lock);
static atomic64_t madoki_causal_events = ATOMIC64_INIT(0);
static atomic64_t madoki_causal_counts[CAUSAL_COUNTER_COUNT];
static struct madoki_causal_record madoki_causal_slots[MADOKI_CAUSAL_SLOTS];
static struct madoki_causal_record madoki_causal_first, madoki_causal_witness;
static struct madoki_causal_scope madoki_causal_scopes[MADOKI_CAUSAL_DEPTH];
static u64 madoki_causal_request_stack[MADOKI_CAUSAL_DEPTH];
static unsigned int madoki_causal_fault_depth, madoki_causal_request_depth;
static pid_t madoki_causal_pid, madoki_causal_tgid;
static u64 madoki_causal_task_start, madoki_causal_start_ticks;
static u64 madoki_causal_epoch, madoki_causal_registered_ns, madoki_causal_disabled_ns;
static u64 madoki_causal_operation, madoki_causal_object;
static unsigned long madoki_causal_range_start, madoki_causal_range_end;
static u32 madoki_causal_tick, madoki_causal_phase;

static bool madoki_causal_task_matches(void)
{
	return in_task() && current->pid == READ_ONCE(madoki_causal_pid) &&
		current->start_boottime == READ_ONCE(madoki_causal_task_start);
}

static bool madoki_causal_target(void)
{
	return smp_load_acquire(&madoki_causal_enabled) &&
		madoki_causal_task_matches();
}

static bool madoki_causal_policy_active(void)
{
	return (madoki_hygiene_active() || madoki_cache_coherent_active()) &&
		READ_ONCE(madoki_window_bounds_freeze_enabled);
}

static void madoki_causal_request_init(struct madoki_fix1_request_ctx *ctx)
{
	ctx->causal_slot = -1;
	if (!madoki_causal_target())
		return;
	ctx->causal_target = true;
	ctx->causal_epoch = READ_ONCE(madoki_causal_epoch);
	atomic64_inc(&madoki_causal_counts[CAUSAL_REQUESTS]);
}

static void madoki_causal_request_enter(struct madoki_fix1_request_ctx *ctx)
{
	struct madoki_causal_scope *scope;
	unsigned int depth;

	if (!ctx->causal_target)
		return;
	ctx->causal_last_gfp = (__force u32)ctx->gfp_mask;
	ctx->causal_last_flags = ctx->alloc_flags;
	depth = ++madoki_causal_request_depth;
	ctx->causal_depth = depth;
	if (depth > MADOKI_CAUSAL_DEPTH) {
		atomic64_inc(&madoki_causal_counts[CAUSAL_NESTING_LOSS]);
		return;
	}
	ctx->causal_parent_cookie = depth > 1 ?
		madoki_causal_request_stack[depth - 2] : 0;
	madoki_causal_request_stack[depth - 1] = ctx->request_cookie;
	depth = madoki_causal_fault_depth;
	if (!depth || depth > MADOKI_CAUSAL_DEPTH)
		return;
	scope = &madoki_causal_scopes[depth - 1];
	if (scope->valid) {
		ctx->causal_fault_cookie = scope->cookie;
		ctx->causal_fault_depth = depth;
		/* Count direct invocations, not allocations nested inside them. */
		if (!scope->payload_closed &&
		    ctx->causal_depth == scope->payload_depth) {
			/* Saturate: two means ambiguous, never wrap back to one. */
			if (scope->payload_requests < 2)
				scope->payload_requests++;
			if (scope->payload_requests == 1) {
				scope->payload_cookie = ctx->request_cookie;
				scope->payload_parent_cookie = ctx->causal_parent_cookie;
			}
		}
	}
}

static bool madoki_causal_payload_primary(struct madoki_causal_scope *scope,
					 struct madoki_fix1_request_ctx *ctx)
{
	return scope->valid && !scope->payload_closed &&
		scope->payload_requests == 1 && !ctx->causal_bulk &&
		scope->payload_cookie == ctx->request_cookie &&
		scope->payload_parent_cookie == ctx->causal_parent_cookie &&
		scope->payload_depth == ctx->causal_depth;
}

unsigned int __madoki_causal_fault_enter(struct vm_fault *vmf)
{
	struct madoki_causal_scope *scope;
	unsigned int depth;

	if (!madoki_causal_target())
		return 0;
	depth = ++madoki_causal_fault_depth;
	if (depth > MADOKI_CAUSAL_DEPTH) {
		atomic64_inc(&madoki_causal_counts[CAUSAL_NESTING_LOSS]);
		return depth;
	}
	scope = &madoki_causal_scopes[depth - 1];
	memset(scope, 0, sizeof(*scope));
	scope->cookie = atomic64_inc_return(&madoki_causal_events);
	scope->start_ns = ktime_get_mono_fast_ns();
	scope->payload_depth = madoki_causal_request_depth + 1;
	scope->address = vmf->address;
	scope->vma_start = vmf->vma->vm_start;
	scope->vma_end = vmf->vma->vm_end;
	scope->flags = vmf->flags;
	scope->range_start = madoki_causal_range_start;
	scope->range_end = madoki_causal_range_end;
	scope->operation_id = madoki_causal_operation;
	scope->object_id = madoki_causal_object;
	scope->tick = madoki_causal_tick;
	scope->phase = madoki_causal_phase;
	scope->valid = (vmf->flags & FAULT_FLAG_WRITE) &&
		(vmf->flags & FAULT_FLAG_USER) &&
		vmf->vma->vm_mm == current->mm && vma_is_anonymous(vmf->vma) &&
		scope->operation_id && scope->object_id &&
		scope->vma_start <= scope->range_start &&
		scope->range_start <= scope->address &&
		scope->address < scope->range_end &&
		scope->range_end <= scope->vma_end;
	if (scope->valid)
		atomic64_inc(&madoki_causal_counts[CAUSAL_NATIVE_FAULTS]);
	return depth;
}

static void madoki_causal_mark(struct madoki_fix1_request_ctx *ctx, u32 site)
{
	struct madoki_causal_scope *scope;
	struct madoki_causal_record *r;
	struct madoki_zone *mz;
	unsigned long flags;
	unsigned int i;

	if (!ctx->causal_target)
		return;
	atomic64_inc(&madoki_causal_counts[CAUSAL_OLD_TRUE_CHECKS]);
	if (ctx->causal_seen)
		return;
	ctx->causal_seen = true;
	atomic64_inc(&madoki_causal_counts[CAUSAL_OLD_TRUE_REQUESTS]);
	if (!ctx->causal_fault_cookie || !ctx->causal_fault_depth ||
	    ctx->causal_fault_depth > MADOKI_CAUSAL_DEPTH ||
	    ctx->causal_depth > MADOKI_CAUSAL_DEPTH) {
		atomic64_inc(&madoki_causal_counts[CAUSAL_ORIGIN_GAP]);
		return;
	}
	scope = &madoki_causal_scopes[ctx->causal_fault_depth - 1];
	if (scope->cookie != ctx->causal_fault_cookie || !scope->valid) {
		atomic64_inc(&madoki_causal_counts[CAUSAL_ORIGIN_GAP]);
		return;
	}
	if (!madoki_causal_payload_primary(scope, ctx)) {
		/* Diagnosed non-payload requests must not consume witness slots. */
		atomic64_inc(&madoki_causal_counts[CAUSAL_NONPAYLOAD]);
		return;
	}
	raw_spin_lock_irqsave(&madoki_causal_lock, flags);
	if (madoki_causal_witness.state) {
		atomic64_inc(&madoki_causal_counts[CAUSAL_AFTER_WITNESS]);
		goto out;
	}
	for (i = 0; i < MADOKI_CAUSAL_SLOTS; i++)
		if (!madoki_causal_slots[i].state)
			break;
	if (i == MADOKI_CAUSAL_SLOTS) {
		atomic64_inc(&madoki_causal_counts[CAUSAL_CANDIDATE_FULL]);
		goto out;
	}
	ctx->causal_slot = i;
	r = &madoki_causal_slots[i];
	memset(r, 0, sizeof(*r));
	r->state = 1;
	r->epoch = ctx->causal_epoch;
	r->record_seq = atomic64_inc_return(&madoki_causal_events);
	r->cookie = ctx->request_cookie;
	r->parent_cookie = ctx->causal_parent_cookie;
	r->depth = ctx->causal_depth;
	r->bulk = ctx->causal_bulk;
	r->pid = current->pid;
	r->tgid = current->tgid;
	r->task_start_ns = current->start_boottime;
	r->request_start_ns = ctx->start_ns;
	r->fault_cookie = scope->cookie;
	r->payload_cookie = scope->payload_cookie;
	r->payload_parent_cookie = scope->payload_parent_cookie;
	r->payload_depth = scope->payload_depth;
	r->payload_requests = scope->payload_requests;
	r->fault_begin_ns = scope->start_ns;
	r->fault_address = scope->address;
	r->vma_start = scope->vma_start;
	r->vma_end = scope->vma_end;
	r->fault_flags = scope->flags;
	r->range_start = scope->range_start;
	r->range_end = scope->range_end;
	r->operation_id = scope->operation_id;
	r->object_id = scope->object_id;
	r->tick = scope->tick;
	r->phase = scope->phase;
	r->site = site;
	r->marker_ns = ktime_get_mono_fast_ns();
	r->marker_seq = atomic64_inc_return(&madoki_causal_events);
	r->marker_cpu = raw_smp_processor_id();
	r->ctx_present = 1;
	r->active = ctx->active;
	r->strict = ctx->strict;
	r->live_exhausted = ctx->exhausted;
	r->marker_emergency = ctx->emergency;
	r->marker_bypass = ctx->emergency_bypass;
	r->sample_valid = ctx->causal_sample_valid;
	r->sample_ns = ctx->causal_sample_ns;
	r->sample_free = ctx->causal_sample_free;
	r->sample_capacity = ctx->causal_sample_capacity;
	r->cached_lower_bound = ctx->outside_free_movable_estimate;
	r->marker_policy_active = madoki_causal_policy_active();
	if (ctx->zone) {
		mz = &ctx->zone->immobile.madoki;
		r->bound_nid = zone_to_nid(ctx->zone);
		r->bound_zone = zone_idx(ctx->zone);
		r->sample_generation = ctx->window_generation_start;
		r->marker_generation = READ_ONCE(mz->window_resize_events);
		r->marker_window_consistent = ctx->causal_sample_valid &&
			r->marker_generation == r->sample_generation &&
			READ_ONCE(mz->window_left_pb) == ctx->window_left_start &&
			READ_ONCE(mz->window_right_pb) == ctx->window_right_start;
		if (ctx->causal_sample_valid) {
			r->bound_start_pfn = mz->base_pfn +
				((unsigned long)ctx->window_left_start << pageblock_order);
			r->bound_end_pfn = r->bound_start_pfn + ctx->causal_sample_capacity;
		}
	}
	r->candidate_budget = ctx->candidate_budget;
	r->revisit_limit = ctx->revisit_limit;
	r->candidate_checks = ctx->total_candidate_checks;
	r->unique_pfns = ctx->unique_candidate_pfns;
	r->same_pfn_revisits = ctx->same_pfn_revisits;
	r->max_same_pfn_revisit = ctx->max_same_pfn_revisit;
	r->budget_exhausted = ctx->budget_exhausted;
	r->revisit_exhausted = ctx->revisit_limit_exhausted;
	r->set_exhausted = ctx->rejected_set_exhausted;
	r->drain_exhausted = ctx->drain_limit_exhausted;
	r->refill_exhausted = ctx->refill_limit_exhausted;
	r->fallback_exhausted = ctx->fallback_limit_exhausted;
	r->refills = ctx->pcp_refill_batches;
	r->fallbacks = ctx->fallback_transitions;
	r->gfp = (__force u32)ctx->gfp_mask;
	r->alloc_flags_or = ctx->alloc_flags;
	r->last_attempt_gfp = ctx->causal_last_gfp;
	r->last_attempt_flags = ctx->causal_last_flags;
	r->order = ctx->order;
	r->migratetype = ctx->migratetype;
	if (!madoki_causal_first.state)
		madoki_causal_first = *r;
out:
	raw_spin_unlock_irqrestore(&madoki_causal_lock, flags);
}

struct madoki_causal_window {
	unsigned long start, end, generation;
	bool valid, active;
};

static void madoki_causal_window_read(struct zone *zone,
				     struct madoki_causal_window *w)
{
	struct madoki_zone *mz;
	unsigned long flags;

	memset(w, 0, sizeof(*w));
	if (!madoki_managed_zone(zone)) {
		w->valid = true;
		return;
	}
	mz = &zone->immobile.madoki;
	spin_lock_irqsave(mz->lock, flags);
	w->valid = mz->initialized;
	w->active = madoki_window_range_locked(mz, &w->start, &w->end);
	w->generation = mz->window_resize_events;
	spin_unlock_irqrestore(mz->lock, flags);
}

static void madoki_causal_payload_finish(struct madoki_fix1_request_ctx *ctx,
					struct page *page)
{
	struct madoki_causal_scope *scope;

	if (!ctx->causal_fault_depth ||
	    ctx->causal_fault_depth > MADOKI_CAUSAL_DEPTH)
		return;
	scope = &madoki_causal_scopes[ctx->causal_fault_depth - 1];
	if (scope->cookie != ctx->causal_fault_cookie ||
	    !madoki_causal_payload_primary(scope, ctx))
		return;
	scope->payload_finished = true;
	scope->payload_success = page != NULL;
	scope->payload_pfn = page ? page_to_pfn(page) : 0;
	scope->payload_order = ctx->order;
}

void madoki_causal_payload_return(unsigned int token, unsigned long pfn,
				 unsigned int order, bool returned)
{
	struct madoki_causal_scope *scope;

	if (!token || token > MADOKI_CAUSAL_DEPTH ||
	    token != madoki_causal_fault_depth || !madoki_causal_task_matches())
		return;
	scope = &madoki_causal_scopes[token - 1];
	if (scope->payload_closed) {
		scope->payload_valid = false;
		atomic64_inc(&madoki_causal_counts[CAUSAL_NESTING_LOSS]);
		return;
	}
	scope->payload_closed = true;
	scope->payload_return_ns = ktime_get_mono_fast_ns();
	scope->payload_return_seq = atomic64_inc_return(&madoki_causal_events);
	/* A unique direct request returned this still-owned, post-charge folio. */
	scope->payload_valid = scope->valid && scope->payload_requests == 1 &&
		scope->payload_finished && scope->payload_success && returned &&
		scope->payload_pfn == pfn && scope->payload_order == order;
}

static void madoki_causal_finish(struct madoki_fix1_request_ctx *ctx,
				 struct page *page)
{
	struct madoki_causal_window w = {}, bound = {};
	struct madoki_causal_record *r;
	struct zone *zone = page ? page_zone(page) : NULL;
	unsigned long flags, pfn = page ? page_to_pfn(page) : 0;
	unsigned long end = pfn + (1UL << ctx->order);

	if (!ctx->causal_target)
		return;
	ctx->causal_target = false;
	atomic64_inc(&madoki_causal_counts[page ? CAUSAL_RETURN_SUCCESS : CAUSAL_RETURN_FAILURE]);
	if (ctx->exhausted)
		atomic64_inc(&madoki_causal_counts[CAUSAL_LIVE_EXHAUSTED_REQUESTS]);
	if (ctx->emergency)
		atomic64_inc(&madoki_causal_counts[CAUSAL_RETURN_EMERGENCY]);
	if (ctx->causal_depth) {
		if (madoki_causal_request_depth == ctx->causal_depth)
			madoki_causal_request_depth--;
		else
			atomic64_inc(&madoki_causal_counts[CAUSAL_NESTING_LOSS]);
	}
	madoki_causal_payload_finish(ctx, page);
	if (ctx->causal_slot < 0)
		return;
	if (zone)
		madoki_causal_window_read(zone, &w);
	if (ctx->zone)
		madoki_causal_window_read(ctx->zone, &bound);
	raw_spin_lock_irqsave(&madoki_causal_lock, flags);
	r = &madoki_causal_slots[ctx->causal_slot];
	if (r->state != 1 || r->cookie != ctx->request_cookie ||
	    r->epoch != ctx->causal_epoch) {
		atomic64_inc(&madoki_causal_counts[CAUSAL_NESTING_LOSS]);
		goto out;
	}
	r->state = 2;
	r->return_ns = ktime_get_mono_fast_ns();
	r->return_seq = atomic64_inc_return(&madoki_causal_events);
	r->return_cpu = raw_smp_processor_id();
	r->return_emergency = ctx->emergency;
	r->return_bypass = ctx->emergency_bypass;
	r->return_flags_or = ctx->alloc_flags;
	r->return_gfp = ctx->causal_last_gfp;
	r->return_actual_flags = ctx->causal_last_flags;
	r->return_pfn = pfn;
	r->return_order = ctx->order;
	r->return_window_valid = w.valid;
	r->return_window_active = w.active;
	r->return_window_start = w.start;
	r->return_window_end = w.end;
	r->return_generation = w.generation;
	r->bound_generation_at_return = bound.generation;
	r->return_policy_active = madoki_causal_policy_active() &&
		smp_load_acquire(&madoki_causal_enabled);
	if (zone) {
		r->return_nid = zone_to_nid(zone);
		r->return_zone = zone_idx(zone);
		r->return_zone_start = zone->zone_start_pfn;
		r->return_zone_end = zone_end_pfn(zone);
		r->return_extent_valid = pfn >= zone->zone_start_pfn &&
			end <= zone_end_pfn(zone) && pfn_valid(pfn) && pfn_valid(end - 1);
		r->return_outside = w.valid &&
			(!w.active || end <= w.start || pfn >= w.end) &&
			(!r->sample_valid || end <= r->bound_start_pfn || pfn >= r->bound_end_pfn);
	}
out:
	raw_spin_unlock_irqrestore(&madoki_causal_lock, flags);
}

void madoki_causal_fault_exit(unsigned int token, unsigned long pfn,
			     unsigned int order, bool installed)
{
	struct madoki_causal_scope *scope;
	struct madoki_causal_record *r;
	unsigned long flags;
	unsigned int i;

	if (!token || !madoki_causal_task_matches())
		return;
	if (token != madoki_causal_fault_depth) {
		atomic64_inc(&madoki_causal_counts[CAUSAL_NESTING_LOSS]);
		return;
	}
	madoki_causal_fault_depth--;
	if (token > MADOKI_CAUSAL_DEPTH)
		return;
	scope = &madoki_causal_scopes[token - 1];
	if (scope->valid && installed)
		atomic64_inc(&madoki_causal_counts[CAUSAL_PTE_RETURNS]);
	raw_spin_lock_irqsave(&madoki_causal_lock, flags);
	for (i = 0; i < MADOKI_CAUSAL_SLOTS; i++) {
		r = &madoki_causal_slots[i];
		if (!r->state || r->fault_cookie != scope->cookie)
			continue;
		r->fault_end_ns = ktime_get_mono_fast_ns();
		r->fault_end_seq = atomic64_inc_return(&madoki_causal_events);
		r->pte_installed = installed;
		r->pte_pfn = pfn;
		r->pte_order = order;
		r->payload_cookie = scope->payload_cookie;
		r->payload_parent_cookie = scope->payload_parent_cookie;
		r->payload_depth = scope->payload_depth;
		r->payload_requests = scope->payload_requests;
		r->payload_return_ns = scope->payload_return_ns;
		r->payload_return_seq = scope->payload_return_seq;
		r->payload_pfn = scope->payload_pfn;
		r->payload_order = scope->payload_order;
		r->payload_valid = scope->payload_valid;
		r->fault_end_policy_active = madoki_causal_policy_active() &&
			smp_load_acquire(&madoki_causal_enabled);
		r->qualified = r->state == 2 && installed && r->phase == 2 &&
			r->payload_valid && r->payload_requests == 1 &&
			r->payload_cookie == r->cookie &&
			r->payload_parent_cookie == r->parent_cookie &&
			r->payload_depth == r->depth &&
			r->payload_pfn == pfn && r->payload_order == order &&
			!r->bulk && r->sample_valid && !r->cached_lower_bound &&
			r->sample_capacity && r->sample_free <= r->sample_capacity &&
			r->active && r->strict && r->live_exhausted &&
			!r->marker_emergency && !r->marker_bypass &&
			!r->return_emergency && !r->return_bypass &&
			r->return_extent_valid && r->return_outside &&
			r->return_pfn == pfn && r->return_order == order &&
			r->marker_window_consistent && r->marker_policy_active &&
			r->return_policy_active && r->fault_end_policy_active &&
			r->sample_generation == r->bound_generation_at_return;
		r->state = r->qualified ? 3 : 4;
		if (r->qualified && !madoki_causal_witness.state) {
			madoki_causal_witness = *r;
			atomic64_inc(&madoki_causal_counts[CAUSAL_RETAINED]);
		} else {
			atomic64_inc(&madoki_causal_counts[CAUSAL_UNQUALIFIED]);
		}
		if (r->bulk)
			atomic64_inc(&madoki_causal_counts[CAUSAL_BULK_DIAGNOSTIC]);
		/* Fault completion retires failed candidates; no pending-slot monopoly. */
		r->state = 0;
	}
	raw_spin_unlock_irqrestore(&madoki_causal_lock, flags);
	scope->valid = false;
}

static struct task_struct *madoki_causal_get_task(pid_t pid)
{
	struct pid *ref = find_get_pid(pid);
	struct task_struct *task = ref ? get_pid_task(ref, PIDTYPE_PID) : NULL;
	put_pid(ref);
	return task;
}

static bool madoki_causal_old_task_alive(void)
{
	struct task_struct *task;
	bool alive;

	if (!madoki_causal_pid)
		return false;
	task = madoki_causal_get_task(madoki_causal_pid);
	alive = task && task->start_boottime == madoki_causal_task_start && pid_alive(task);
	if (task)
		put_task_struct(task);
	return alive;
}

static ssize_t madoki_causal_control_write(struct file *file,
		const char __user *buffer, size_t count, loff_t *ppos)
{
	char input[192], extra, *command;
	unsigned long lo, hi, flags;
	unsigned long long ticks, operation, object;
	unsigned int tick, phase, i;
	struct task_struct *task;
	pid_t pid;
	ssize_t result = -EINVAL;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!count || count >= sizeof(input))
		return -EINVAL;
	if (copy_from_user(input, buffer, count))
		return -EFAULT;
	input[count] = 0;
	command = strim(input);
	mutex_lock(&madoki_causal_control_lock);
	if (!strcmp(command, "disarm")) {
		smp_store_release(&madoki_causal_enabled, false);
		WRITE_ONCE(madoki_causal_disabled_ns, ktime_get_mono_fast_ns());
		result = count;
		goto out;
	}
	if (sscanf(command, "arm %d %llu %c", &pid, &ticks, &extra) == 2) {
		if (READ_ONCE(madoki_causal_enabled) || madoki_causal_old_task_alive()) {
			result = -EBUSY;
			goto out;
		}
		task = madoki_causal_get_task(pid);
		if (!task) {
			result = -ESRCH;
			goto out;
		}
		if (div_u64(task->start_boottime, NSEC_PER_SEC / USER_HZ) != ticks ||
		    task->pid != task->tgid || !pid_alive(task)) {
			put_task_struct(task);
			result = -ESTALE;
			goto out;
		}
		raw_spin_lock_irqsave(&madoki_causal_lock, flags);
		madoki_causal_pid = task->pid;
		madoki_causal_tgid = task->tgid;
		madoki_causal_task_start = task->start_boottime;
		madoki_causal_start_ticks = ticks;
		madoki_causal_epoch++;
		madoki_causal_registered_ns = ktime_get_mono_fast_ns();
		madoki_causal_disabled_ns = 0;
		madoki_causal_fault_depth = madoki_causal_request_depth = 0;
		madoki_causal_range_start = madoki_causal_range_end = 0;
		madoki_causal_operation = madoki_causal_object = 0;
		madoki_causal_tick = madoki_causal_phase = 0;
		memset(madoki_causal_slots, 0, sizeof(madoki_causal_slots));
		memset(&madoki_causal_first, 0, sizeof(madoki_causal_first));
		memset(&madoki_causal_witness, 0, sizeof(madoki_causal_witness));
		memset(madoki_causal_scopes, 0, sizeof(madoki_causal_scopes));
		for (i = 0; i < CAUSAL_COUNTER_COUNT; i++)
			atomic64_set(&madoki_causal_counts[i], 0);
		raw_spin_unlock_irqrestore(&madoki_causal_lock, flags);
		put_task_struct(task);
		smp_store_release(&madoki_causal_enabled, true);
		result = count;
		goto out;
	}
	if (!madoki_causal_target()) {
		result = -EPERM;
		goto out;
	}
	if (!strcmp(command, "clear")) {
		madoki_causal_range_start = madoki_causal_range_end = 0;
		result = count;
	} else if (sscanf(command, "op %llu %llu %u %u %lx %lx %c",
			  &operation, &object, &tick, &phase, &lo, &hi, &extra) == 6 &&
		   operation && object && lo < hi && hi - lo <= SZ_64M &&
		   phase >= 1 && phase <= 4 && tick <= 1500) {
		madoki_causal_operation = operation;
		madoki_causal_object = object;
		madoki_causal_tick = tick;
		madoki_causal_phase = phase;
		madoki_causal_range_start = lo;
		madoki_causal_range_end = hi;
		result = count;
	}
out:
	mutex_unlock(&madoki_causal_control_lock);
	return result;
}

static const struct file_operations madoki_causal_control_fops = {
	.open = nonseekable_open,
	.write = madoki_causal_control_write,
};

static void madoki_causal_print_record(struct seq_file *m, const char *kind,
				       struct madoki_causal_record *r)
{
	if (!r->state)
		return;
	seq_printf(m, "record kind=%s", kind);
#define MADOKI_CAUSAL_PRINT(name) seq_printf(m, " " #name "=%llu", (unsigned long long)r->name);
	MADOKI_CAUSAL_FIELDS(MADOKI_CAUSAL_PRINT)
#undef MADOKI_CAUSAL_PRINT
	seq_putc(m, '\n');
}

static int madoki_causal_status_show(struct seq_file *m, void *unused)
{
	struct madoki_causal_record *copy;
	unsigned long flags;
	u64 epoch, start, ticks, registered, disabled;
	pid_t pid, tgid;
	unsigned int i;
	bool enabled;

	copy = kcalloc(MADOKI_CAUSAL_SLOTS + 2, sizeof(*copy), GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	raw_spin_lock_irqsave(&madoki_causal_lock, flags);
	copy[0] = madoki_causal_first;
	copy[1] = madoki_causal_witness;
	memcpy(copy + 2, madoki_causal_slots, sizeof(madoki_causal_slots));
	epoch = madoki_causal_epoch;
	pid = madoki_causal_pid;
	tgid = madoki_causal_tgid;
	start = madoki_causal_task_start;
	ticks = madoki_causal_start_ticks;
	registered = madoki_causal_registered_ns;
	disabled = READ_ONCE(madoki_causal_disabled_ns);
	enabled = READ_ONCE(madoki_causal_enabled);
	raw_spin_unlock_irqrestore(&madoki_causal_lock, flags);
	seq_printf(m, "MADOKI_CAUSAL schema=2 enabled=%u epoch=%llu pid=%d tgid=%d task_start_ns=%llu start_ticks=%llu registered_ns=%llu disabled_ns=%llu candidate_capacity=%u depth_capacity=%u record_bytes=%zu per_request_bytes=%zu\n",
		enabled, epoch, pid, tgid, start, ticks, registered, disabled,
		MADOKI_CAUSAL_SLOTS, MADOKI_CAUSAL_DEPTH, sizeof(*copy),
		sizeof(struct madoki_fix1_request_ctx));
	seq_puts(m, "counters scope=registered-task snapshots=independent-atomic");
	for (i = 0; i < CAUSAL_COUNTER_COUNT; i++)
		seq_printf(m, " %s=%lld", madoki_causal_counter_names[i],
			   atomic64_read(&madoki_causal_counts[i]));
	seq_putc(m, '\n');
	madoki_causal_print_record(m, "first-marker", &copy[0]);
	madoki_causal_print_record(m, "witness", &copy[1]);
	for (i = 0; i < MADOKI_CAUSAL_SLOTS; i++)
		madoki_causal_print_record(m, "pending", &copy[i + 2]);
	kfree(copy);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(madoki_causal_status);

static int __init madoki_causal_debugfs_init(void)
{
	struct dentry *root;

	BUILD_BUG_ON(sizeof(struct madoki_causal_record) > 1024);
	BUILD_BUG_ON(ARRAY_SIZE(madoki_causal_counter_names) != CAUSAL_COUNTER_COUNT);
	root = debugfs_create_dir("madoki_causal", NULL);
	if (IS_ERR(root))
		return PTR_ERR(root);
	debugfs_create_file("control", 0200, root, NULL, &madoki_causal_control_fops);
	debugfs_create_file("status", 0400, root, NULL, &madoki_causal_status_fops);
	return 0;
}
late_initcall(madoki_causal_debugfs_init);
