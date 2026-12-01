#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Analyze one GOAL52 emergency-handoff VM run (serial.log -> verdict JSON).

Handoff classification (counters base->post, Normal zone):
  EXERCISED        emergency bypass allowed inside (E>0) AND a fallback-path
                   inside handoff occurred (F>0)
  PASS             exercised and cache_strict_inside_returned did not move
  REPRODUCED_51    exercised, strict moved, and no non-emergency inside THP
                   was observed (the #51 misclassification pattern)
  STRICT_WITH_NONEMERGENCY_INSIDE
                   strict moved and a defrag=always (direct reclaim) THP
                   landed inside the window: a real breach, never excused
  NOT_EXERCISED    the scenario did not occur; the run proves nothing about
                   the classification and must not be reported as a pass
Blind spot (reported separately, never folded into PASS):
  uncounted_nonemergency_inside = defrag=always THPs observed inside the
  window minus strict increments not explained by emergency fallback.  A
  positive value means a non-emergency movable page reached the window
  through a path the strict counter does not see (e.g. compaction capture).
Forward progress: workload DONE with rc 0, guest reached completion, taint 0,
and no OOM / allocation-failure / WARN / BUG / hung-task text in dmesg.
Each OOM event is reported with the Normal zone's free and min watermark
and its free-list migratetype letters, so an OOM taken while the Normal
zone is far above min (e.g. free memory only inside the window) is visible.
"""
import json
import re
import sys
from pathlib import Path

KEYS = [
    "cache_strict_inside_returned",
    "cache_inside_candidate_seen",
    "cache_fallback_checked",
    "window_movable_alloc_fallback_inside",
    "window_movable_alloc_inside_emergency_allowed",
    "window_movable_alloc_candidate_inside",
    "window_movable_alloc_inside_blocked",
]
BAD = [
    r"Out of memory", r"page allocation failure", r"WARNING:", r"BUG:",
    r"blocked for more than", r"Kernel panic", r"general protection",
    r"soft lockup", r"hard LOCKUP", r"rcu_.*stall",
]


def blocks(text):
    out, name, buf = {}, None, []
    for line in text.splitlines():
        if line.startswith("=== BEGIN "):
            name, buf = line[10:].strip(), []
        elif line.startswith("=== END") and name:
            out[name] = "\n".join(buf)
            name = None
        elif name:
            buf.append(line)
    return out


def normal_counters(text):
    vals, in_normal = {}, False
    for line in text.splitlines():
        if line.startswith("Node "):
            in_normal = "zone Normal" in line
            continue
        m = re.match(r"\s*([A-Za-z0-9_]+):\s*(-?\d+)\s*$", line)
        if m and in_normal:
            vals[m.group(1)] = vals.get(m.group(1), 0) + int(m.group(2))
    return vals


def oom_events(dmesg):
    events, cur = [], None
    for line in dmesg.splitlines():
        m = re.search(r"invoked oom-killer: gfp_mask=(\S+)\(([^)]*)\), order=(\d+)", line)
        if m:
            cur = {"gfp": m.group(1), "gfp_names": m.group(2),
                   "order": int(m.group(3))}
            events.append(cur)
            continue
        if cur is None:
            continue
        m = re.search(r"Node 0 (DMA32|Normal) free:(\d+)kB .*? min:(\d+)kB", line)
        if m:
            cur[m.group(1) + "_free_kb"] = int(m.group(2))
            cur[m.group(1) + "_min_kb"] = int(m.group(3))
        m = re.search(r"Node 0 Normal: (.*) = (\d+)kB", line)
        if m:
            cur["Normal_freelist_types"] = sorted(set("".join(
                re.findall(r"\(([A-Z]+)\)", m.group(1)))))
        m = re.search(r"Killed process \d+ \((\S+)\)", line)
        if m:
            cur["killed"] = m.group(1)
    return events


def main(outdir):
    out = Path(outdir)
    raw = (out / "serial.log").read_text(errors="replace") \
        if (out / "serial.log").exists() else ""
    b = blocks(raw)
    base = normal_counters(b.get("counters.base", ""))
    post = normal_counters(b.get("counters.post", ""))
    delta = {k: post.get(k, 0) - base.get(k, 0) for k in KEYS
             if k in base or k in post}
    missing = [k for k in KEYS if k not in base or k not in post]

    thp = [dict(kv.split("=", 1) for kv in l.split()[1:])
           for l in b.get("workload", "").splitlines() if l.startswith("THP ")]
    def count(kind, **cond):
        return sum(1 for t in thp if t.get("kind") == kind and
                   all(t.get(k) == v for k, v in cond.items()))
    light_inside = count("light", thp="1", inside="1")
    direct_inside = count("direct", thp="1", inside="1")

    summ = b.get("summaries", "")
    emerg_inside_o9 = len(re.findall(
        r"order=9\b[^\n]*result=EMERGENCY_BYPASS[^\n]*final_inside=1", summ))

    wl = b.get("workload", "")
    rc = re.search(r"workload_rc=(\d+)", wl)
    taints = re.findall(r"taint=(\d+)", raw)
    dmesg = b.get("dmesg", "")
    bad = sorted({p for p in BAD if re.search(p, dmesg)})
    progress = {
        "workload_done": "DONE steps=" in wl,
        "workload_rc": int(rc.group(1)) if rc else None,
        "guest_complete": "=== GUEST COMPLETE" in raw,
        "taint_values": taints,
        "dmesg_findings": bad,
        "last_workload_line": (wl.splitlines() or [""])[-1][:200],
        "oom_events": oom_events(dmesg),
    }
    progress["pass"] = (progress["workload_done"] and progress["workload_rc"] == 0
                        and progress["guest_complete"] and taints
                        and all(t == "0" for t in taints) and not bad)

    S = delta.get("cache_strict_inside_returned")
    E = delta.get("window_movable_alloc_inside_emergency_allowed", 0)
    F = delta.get("window_movable_alloc_fallback_inside", 0)
    exercised = E > 0 and F > 0
    if S is None or missing:
        handoff = "INCOMPLETE_COUNTERS"
    elif S > 0 and direct_inside > 0 and (max(S - E, 0) if S >= F else S) > 0:
        handoff = "STRICT_WITH_NONEMERGENCY_INSIDE"
    elif not exercised:
        handoff = "NOT_EXERCISED"
    elif S == 0:
        handoff = "PASS"
    else:
        handoff = "REPRODUCED_51"

    # Strict increments attributable to non-emergency requests.  If every
    # fallback-inside handoff was strict-counted (pre-repair semantics),
    # emergency ones must be subtracted; otherwise strict already excludes
    # emergency bypasses.
    s_ = S or 0
    nonemergency_strict = max(s_ - E, 0) if s_ >= F else s_
    uncounted = max(0, direct_inside - nonemergency_strict)

    ident = b.get("identity", "").splitlines()
    verdict = {
        "schema": 1,
        "kernel": ident[0] if ident else None,
        "guest_boot_id": ident[2] if len(ident) > 2 else None,
        "window_state_preactivation": b.get("state.preactivation", "").split("anchor_73v")[-1][:160],
        "window_state_base": b.get("state.base", "").split("anchor_73v")[-1][:200],
        "shape": [l for l in b.get("shape", "").splitlines() if l.startswith("SHAPE")],
        "counter_delta_base_to_post": delta,
        "missing_counters": missing,
        "thp_faults": {"light_total": count("light"),
                       "light_thp": count("light", thp="1"),
                       "light_inside": light_inside,
                       "direct_total": count("direct"),
                       "direct_thp": count("direct", thp="1"),
                       "direct_inside": direct_inside},
        "retained_emergency_inside_order9_summaries": emerg_inside_o9,
        "summary_ring_totals": {k: int(v) for k, v in re.findall(
            r"\b(written|dropped|emergency_bypass|clean_failure_after_limit|"
            r"fallback_exhausted|revisit_exhausted|zero_lower_bound_continued)=(\d+)",
            (summ.splitlines() or [""])[0])},
        "handoff_classification": handoff,
        "uncounted_nonemergency_inside": uncounted,
        "forward_progress": progress,
    }
    print(json.dumps(verdict, indent=2))


if __name__ == "__main__":
    main(sys.argv[1])
