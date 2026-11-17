#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Parse a Madoki #54-#56 guest serial log into a JSON verdict.

The verdict separates execution (guest completed, kernel clean) from the
#54 checks (verify results, window resizing, placement counters, OOM) and
the #56 Ki checks (ki_torture results, Ki free-list counters).
"""
import json
import re
import sys

# Kernel trouble anywhere in the console log (#55 analyze55 list + #56
# debug-build reports).  OOM lines are counted separately.
KERNEL_ISSUE = re.compile(r"BUG:|WARNING:|blocked for more than|soft lockup|"
                          r"hard LOCKUP|rcu_.*stall|circular locking|"
                          r"inconsistent lock state|Bad page|KASAN|"
                          r"list_add corruption|list_del corruption|"
                          r"general protection|Oops|kernel BUG|"
                          r"Kernel panic|ki_torture (?:verify FAIL|tag mismatch)")
OOM_LINE = re.compile(r"invoked oom-killer|Out of memory|Killed process|"
                      r"page allocation failure")


def blocks(text):
    out = {}
    for m in re.finditer(r"=== BEGIN (\S+)\n(.*?)=== END", text, re.S):
        out[m.group(1)] = m.group(2)
    return out


def kv(body):
    d = {}
    for line in body.splitlines():
        parts = line.split()
        if len(parts) == 2:
            try:
                d[parts[0]] = int(parts[1])
            except ValueError:
                pass
    return d


def pairs(s):
    """'name 1 name 2 ...' as a dict.  Stops at the first value that is not a
    number: the console may print a kernel message into a dump line."""
    out = {}
    f = s.split()
    for k, v in zip(f[0::2], f[1::2]):
        if not v.isdigit():
            break
        out[k] = int(v)
    return out


def main(outdir):
    text = open(f"{outdir}/serial.log", errors="replace").read()
    b = blocks(text)
    stats = {k[len("stats."):]: kv(v) for k, v in b.items() if k.startswith("stats.")}
    verify = {}
    for k, v in b.items():
        if k.startswith("verify."):
            m = re.search(r"result: (\w+)", v)
            verify[k[len("verify."):]] = m.group(1) if m else "MISSING"
    samples = []
    for m in re.finditer(r"^SAMPLE t=(\d+) (.*)$", text, re.M):
        s = {"t": int(m.group(1))}
        for kvp in m.group(2).split():
            if "=" in kvp:
                key, val = kvp.split("=", 1)
                try:
                    s[key] = int(val)
                except ValueError:
                    pass
        samples.append(s)
    widths = [s["window_blocks"] for s in samples if "window_blocks" in s]
    oom_body = b.get("oom", "")
    final = b.get("final", "")
    taint = re.search(r"taint=(\d+)", final)
    vmstat = kv(b.get("vmstat", ""))
    first = stats.get("base", {})
    last = stats[list(stats)[-1]] if stats else {}

    def delta(name):
        return last.get(name, 0) - first.get(name, 0)

    torture = {}
    for k, v in b.items():
        if k.startswith("tt."):
            t = {"result": (re.search(r"result: (\w+)", v) or [None, None])[1],
                 "rc": [int(x) for x in re.findall(r"tt_rc=(\d+)", v)]}
            t.update(kv(v))
            torture[k[len("tt."):]] = t
    kistat = {k[len("ki."):]: v.strip().splitlines() for k, v in b.items()
              if k.startswith("ki.")}
    # #60: the acceptance test's lines and result, and the extension log
    xt_body = b.get("ext_test", "")
    xt_lines = [l for l in xt_body.splitlines() if " => " in l]
    xt_res = re.search(r"result: (\w+) pass=(\d+) fail=(\d+) skip=(\d+)", xt_body)
    extlog = [l.split() for l in b.get("extlog", "").splitlines()
              if l and l[0].isdigit()]
    # #61: cover_test (the compaction step re-prints the whole report) and
    # the side table's own verification, per dump
    ct_body = b.get("cover_test.compact") or b.get("cover_test", "")
    ct_lines = [l for l in ct_body.splitlines() if " => " in l]
    ct_res = re.findall(r"result: (\w+) pass=(\d+) fail=(\d+) skip=(\d+)", ct_body)
    ct_res = ct_res[-1] if ct_res else None
    sidetable = {}
    for k, v in b.items():
        if k.startswith("sidetable."):
            m = re.search(r"^result: (\w+)", v, re.M)
            zones = {}
            for zm in re.finditer(r"^(\S+)\.verify (.*) => (\w+)$", v, re.M):
                zones[zm.group(1)] = dict(pairs(zm.group(2)), result=zm.group(3))
            for zm in re.finditer(r"^(\S+)\.(outside|inside) marked_blocks (.*)$", v, re.M):
                zones.setdefault(zm.group(1), {})[zm.group(2)] = \
                    pairs("marked_blocks " + zm.group(3))
            sidetable[k[len("sidetable."):]] = {
                "result": m.group(1) if m else "MISSING", "zones": zones}
    issues = [l for l in text.splitlines()
              if KERNEL_ISSUE.search(l) and not l.startswith("knob ")]
    keys = ["v54.expand_sync", "v54.expand_async", "v54.expand_reject_cost",
            "v54.expand_reject_type", "v54.shrink_slack", "v54.shrink_pressure",
            "v54.ki_hit", "v54.ki_miss", "v54.ki_degraded", "v54.ki_inconsistent",
            "v54.loans", "v54.loan_pages", "v54.unmov_in_pages",
            "v54.unmov_out_pages", "v54.unmov_other_zone_pages",
            "v54.reclaimable_in_pages", "v54.movable_in_loan",
            "v54.movable_in_emergency", "v54.movable_in_other",
            "v54.merge_barrier", "v54.straddle_split",
            "v54.steal_block_refused", "v54.highatomic_refused",
            "v54.capture_refused", "v54.compaction_target_refused",
            "v54.retype_violation", "v54.mirror_drift",
            "v54.evac_pages_before", "v54.evac_pages_after",
            "v54.ki_free_ops", "v54.ki_free_pages", "v54.ki_merge_left",
            "v54.ki_merge_right", "v54.ki_merge_both", "v54.ki_new_ext",
            "v54.ki_take_ops", "v54.ki_take_pages", "v54.ki_take_end",
            "v54.ki_take_split", "v54.ki_absorb_chunks", "v54.ki_absorb_pages",
            "v54.ki_eject_pages", "v54.ki_isolate_eject",
            "v54.ki_isolate_absorb", "v54.ki_isolate_refused",
            "v54.ki_takeoff", "v54.ki_straddle_free", "v54.ki_spill",
            "v54.ki_node_short", "v54.stray_buddy", "v54.stray_absorbed",
            "v54.ki_last_resort_pages", "v54.expand_reject_pool",
            "v54.strict_alloc_bypass", "v54.strict_free_bypass",
            "v54.oracle_checks", "v54.oracle_mismatch"]
    unmov_in = delta("v54.unmov_in_pages")
    unmov_out = delta("v54.unmov_out_pages")
    verdict = {
        "outdir": outdir,
        "completed": "=== GUEST COMPLETE" in text,
        "taint": int(taint.group(1)) if taint else None,
        "oom_kill": vmstat.get("oom_kill"),
        "oom_lines": [l for l in oom_body.splitlines() if l.strip()][:20],
        "verify": verify,
        # INACTIVE is expected while the profile is deliberately off (t6)
        "verify_all_pass": bool(verify) and all(v in ("PASS", "INACTIVE")
                                                for v in verify.values()) and
            "PASS" in verify.values(),
        "verify_failed": sorted(k for k, v in verify.items()
                                if v not in ("PASS", "INACTIVE")),
        "window_blocks": {
            "base": first.get("window_blocks"),
            "min": min(widths) if widths else None,
            "max": max(widths) if widths else None,
            "end": last.get("window_blocks"),
            "distinct": len(set(widths)),
        },
        "delta": {k: delta(k) for k in keys},
        "unmovable_in_window_fraction":
            round(unmov_in / (unmov_in + unmov_out), 4) if unmov_in + unmov_out else None,
        "phases": {k: {"window_blocks": v.get("window_blocks"),
                       "nr_free": v.get("v54.nr_free"),
                       "nr_ext": v.get("v54.nr_ext")} for k, v in stats.items()},
        "churn_rc": [int(x) for x in re.findall(r"^churn_rc=(\d+)", text, re.M)],
        "pressure_rc": [int(x) for x in re.findall(r"^pressure_rc=(\d+)", text, re.M)],
        "pressure_done": "PRESSURE done" in text,
        "oom_invocations": len(re.findall(r"invoked oom-killer", oom_body)),
        "alloc_failures": len(re.findall(r"page allocation failure", oom_body)),
        "kernel_warnings": len(re.findall(r"BUG:|WARNING:|circular locking|inconsistent lock state|Bad page", oom_body)),
        "kernel_issue_lines": len(issues),
        "kernel_issues": issues[:20],
        "oom_lines_full": len([l for l in text.splitlines() if OOM_LINE.search(l)]),
        "ki_torture": torture,
        "ki_torture_pass": (torture.get("final") or {}).get("result") == "PASS"
            if torture else None,
        "ki": kistat,
        "max_nr_ext": max([v.get("v54.max_nr_ext", 0) for v in stats.values()] or [0]),
        "ext_test": {"result": xt_res.group(1), "pass": int(xt_res.group(2)),
                     "fail": int(xt_res.group(3)), "skip": int(xt_res.group(4)),
                     "failed": [l for l in xt_lines if l.endswith("FAIL")]}
            if xt_res else None,
        "cover_test": {"result": ct_res[0], "pass": int(ct_res[1]),
                       "fail": int(ct_res[2]), "skip": int(ct_res[3]),
                       "failed": [l for l in ct_lines if l.endswith("FAIL")],
                       "skipped": [l for l in ct_body.splitlines()
                                   if "skipped" in l or "not applicable" in l]}
            if ct_res else None,
        "sidetable": sidetable,
        "sidetable_all_pass": all(v["result"] == "PASS" for v in sidetable.values())
            if sidetable else None,
        "v61": {k: v for k, v in last.items() if k.startswith("v61.")},
        "ext_log": {"records": len(extlog),
                    "by_kind": {k: sum(1 for r in extlog if r[4] == k)
                                for k in ("sync", "claim", "worker", "cover")},
                    "blocks": sum(int(r[8]) for r in extlog),
                    "fit": sum(int(r[7]) for r in extlog)},
        "v60": {k: v for k, v in last.items() if k.startswith("v60.")},
        "samples": len(samples),
        "workload": re.findall(r"^(?:FILL|CHURN|PRESSURE) .*$", text, re.M)[-6:],
    }
    json.dump(verdict, sys.stdout, indent=1)
    print()


if __name__ == "__main__":
    main(sys.argv[1])
