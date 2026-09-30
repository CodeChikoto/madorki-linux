#!/usr/bin/env python3
"""Pageblock content metrics from one raw pbcscan 'blocks' dump (version 1).

usage: pbc_metrics.py <blocks.txt> [--zone Normal]

Every metric is computed from page contents (U/R/M/F/Z/X columns), never
from the migratetype label; label counts are reported in a separate
section.  Denominator: pageblocks of the zone with present > 0.

Definitions (per pageblock, U = unmovable pages, R = reclaimable slab,
M = movable pages):
  any_unmovable      U >= 1
  hybrid             U >= 1 and M >= 1
  any_nonmovable     U + R >= 1          (secondary, includes reclaimable)
  hybrid_nonmovable  U + R >= 1 and M >= 1
  sparse_1_50        1 <= U <= 50        (declared bucket of the old paper)
  legacy_1_63        1 <= U <= 63        (what the old harness actually
                                          counted as "1-50"; reported only
                                          for mapping to historical data)
  clean              U == 0 and R == 0   (only movable, free or unowned)
  free_block         F == present
Density: mean and median U over any_unmovable blocks.
Clean runs: maximal runs of consecutive clean blocks (count, total blocks,
longest, histogram of run lengths).
"""
import json
import statistics
import sys

MT = {0: "Unmovable", 1: "Movable", 2: "Reclaimable", 3: "HighAtomic",
      4: "CMA", 5: "Isolate", -1: "unknown"}


def parse(path):
    header, cols, rows = {}, None, []
    for line in open(path):
        if line.startswith("# pbcscan"):
            header.update(kv.split("=", 1) for kv in line[2:].split()[1:])
        elif line.startswith("# columns:"):
            cols = line.split(":", 1)[1].split()
        elif line.startswith("# scan_ns="):
            header["scan_ns"] = int(line.split("=")[1])
        elif line.strip() and not line.startswith("#"):
            f = line.split()
            rows.append(dict(zip(cols, [f[0]] + [int(x) for x in f[1:]])))
    return header, rows


def runs(flags):
    out, cur = [], 0
    for f in flags:
        if f:
            cur += 1
        elif cur:
            out.append(cur)
            cur = 0
    if cur:
        out.append(cur)
    return out


def metrics(rows, zone):
    blocks = [r for r in rows if r["zone"].split(":")[1] == zone and r["present"] > 0]
    blocks.sort(key=lambda r: r["pb"])
    n = len(blocks)
    def cnt(pred):
        c = sum(1 for r in blocks if pred(r))
        return {"count": c, "rate": c / n if n else None}
    anyu = [r for r in blocks if r["U"] >= 1]
    dens = [r["U"] for r in anyu]
    clean_runs = runs([r["U"] == 0 and r["R"] == 0 for r in blocks])
    hist = {}
    for L in clean_runs:
        k = "1" if L == 1 else "2-7" if L < 8 else "8-63" if L < 64 else "64+"
        hist[k] = hist.get(k, 0) + 1
    labels = {}
    for r in blocks:
        labels[MT.get(r["label"], str(r["label"]))] = labels.get(MT.get(r["label"], str(r["label"])), 0) + 1
    cross = {}
    for r in blocks:
        key = MT.get(r["label"], str(r["label"])) + "|" + (
            "hybrid" if r["U"] and r["M"] else "unmovable_only" if r["U"] else
            "clean")
        cross[key] = cross.get(key, 0) + 1
    fine = [c for c in blocks[0].keys() if c not in (
        "zone", "pb", "start_pfn", "label", "present", "U", "R", "M", "F",
        "Z", "X")] if blocks else []
    return {
        "zone": zone,
        "denominator_pageblocks": n,
        "full_pageblocks": sum(1 for r in blocks if r["present"] == 512),
        "any_unmovable": cnt(lambda r: r["U"] >= 1),
        "hybrid": cnt(lambda r: r["U"] >= 1 and r["M"] >= 1),
        "any_nonmovable": cnt(lambda r: r["U"] + r["R"] >= 1),
        "hybrid_nonmovable": cnt(lambda r: r["U"] + r["R"] >= 1 and r["M"] >= 1),
        "unmovable_buckets": {
            "1-50": cnt(lambda r: 1 <= r["U"] <= 50)["count"],
            "51-250": cnt(lambda r: 51 <= r["U"] <= 250)["count"],
            "251-511": cnt(lambda r: 251 <= r["U"] <= 511)["count"],
            "512": cnt(lambda r: r["U"] >= 512)["count"],
            "legacy_1-63_NOT_1-50": cnt(lambda r: 1 <= r["U"] <= 63)["count"],
        },
        "unmovable_density_in_polluted": {
            "mean": statistics.mean(dens) if dens else None,
            "median": statistics.median(dens) if dens else None,
        },
        "clean_blocks": cnt(lambda r: r["U"] == 0 and r["R"] == 0)["count"],
        "clean_runs": {"count": len(clean_runs), "total_blocks": sum(clean_runs),
                       "longest": max(clean_runs) if clean_runs else 0,
                       "histogram": hist},
        "free_blocks": cnt(lambda r: r["F"] == r["present"])["count"],
        "page_totals": {c: sum(r[c] for r in blocks) for c in
                        ["U", "R", "M", "F", "Z", "X"] + fine},
        "migratetype_labels_SEPARATE_FROM_CONTENT": labels,
        "label_by_content": cross,
    }


def main():
    path = sys.argv[1]
    zone = sys.argv[sys.argv.index("--zone") + 1] if "--zone" in sys.argv else "Normal"
    header, rows = parse(path)
    out = {"source": path, "header": header, "metrics": metrics(rows, zone),
           "all_zones_page_totals": {}}
    for z in sorted({r["zone"] for r in rows}):
        zr = [r for r in rows if r["zone"] == z]
        out["all_zones_page_totals"][z] = {c: sum(r[c] for r in zr) for c in
                                           rows[0].keys() if c not in
                                           ("zone", "pb", "start_pfn", "label")}
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
