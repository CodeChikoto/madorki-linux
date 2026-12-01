#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Content-based pageblock map from one raw pbcscan 'blocks' dump.

usage: pbc_heatmap.py <blocks.txt> <out.png> [--zone Normal]
                      [--window L,R] [--per-row 128] [--title TEXT]

Unlike ~/memorybloc_heatmap (which colours migratetype labels from
/proc/pagetypeinfo), every cell here is classified from observed page
contents (pbcscan U/R/M/F columns):
  unmovable-only    U >= 1, M == 0
  hybrid            U >= 1, M >= 1
  movable-clean     U == 0, R == 0, M >= 1
  reclaimable-only  U == 0, R >= 1
  free              every present page free (buddy)
  not present       no present pages
A sidecar <out>.json records the input hash, zone extent, colour key,
class counts and window bounds.  One map shows one moment; it is an
illustration of that state, not evidence of a trend.
"""
import argparse
import hashlib
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402

# Categorical slots 1-4 in fixed order (reference palette), free/absent
# neutrals; validated all-pairs: normal-vision min dE 18.2, CVD min 9.2.
CLASSES = [
    ("unmovable-only", "#2a78d6"),
    ("hybrid", "#eb6834"),
    ("movable-clean", "#1baf7a"),
    ("reclaimable-only", "#f5c451"),
    ("free", "#f4f3ef"),
    ("not present", "#ffffff"),
]


def classify(r):
    if r["present"] == 0:
        return 5
    if r["U"] >= 1:
        return 1 if r["M"] >= 1 else 0
    if r["R"] >= 1:
        return 3
    if r["F"] == r["present"]:
        return 4
    return 2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("blocks")
    ap.add_argument("out")
    ap.add_argument("--zone", default="Normal")
    ap.add_argument("--window", default=None, help="L,R zone-relative pageblocks")
    ap.add_argument("--per-row", type=int, default=128)
    ap.add_argument("--title", default=None)
    a = ap.parse_args()

    raw = open(a.blocks, "rb").read()
    cols, rows, header = None, [], ""
    for line in raw.decode().splitlines():
        if line.startswith("# pbcscan"):
            header = line[2:]
        elif line.startswith("# columns:"):
            cols = line.split(":", 1)[1].split()
        elif line.strip() and not line.startswith("#"):
            f = line.split()
            r = dict(zip(cols, [f[0]] + [int(x) for x in f[1:]]))
            if r["zone"].split(":")[1] == a.zone:
                rows.append(r)
    rows.sort(key=lambda r: r["pb"])
    n, per = len(rows), a.per_row
    nrows = (n + per - 1) // per
    grid = [[5] * per for _ in range(nrows)]
    counts = [0] * len(CLASSES)
    for r in rows:
        c = classify(r)
        counts[c] += 1
        grid[r["pb"] // per][r["pb"] % per] = c

    fig_h = max(2.2, 1.0 + nrows * 0.18)
    fig, ax = plt.subplots(figsize=(11, fig_h), dpi=150)
    ax.imshow(grid, cmap=ListedColormap([c for _, c in CLASSES]),
              vmin=0, vmax=len(CLASSES) - 1, aspect="auto",
              interpolation="nearest")
    ax.set_xticks([0, per // 2, per - 1])
    ax.set_yticks(range(0, nrows, max(1, nrows // 8)))
    ax.set_yticklabels([str(i * per) for i in range(0, nrows, max(1, nrows // 8))])
    ax.set_xlabel("pageblock offset within row", color="#555")
    ax.set_ylabel("row start (pb)", color="#555")
    ax.tick_params(colors="#555", labelsize=7)
    for s in ax.spines.values():
        s.set_color("#bbb")
    if a.window:
        L, R = (int(x) for x in a.window.split(","))
        for pb, style in ((L, "-"), (R, "--")):
            ax.plot([pb % per - 0.5, pb % per - 0.5],
                    [pb // per - 0.5, pb // per + 0.5], color="#111",
                    lw=2, ls=style)
    ax.set_title(a.title or f"Pageblock contents, zone {a.zone} ({n} pageblocks)",
                 fontsize=9, loc="left", color="#222")
    ax.legend(handles=[Patch(facecolor=c, edgecolor="#999",
                             label=f"{name} ({counts[i]})")
                       for i, (name, c) in enumerate(CLASSES)],
              loc="center left", bbox_to_anchor=(1.01, 0.5),
              ncol=1, fontsize=7, frameon=False)
    fig.tight_layout()
    fig.savefig(a.out, bbox_inches="tight")

    side = {
        "input": a.blocks, "input_sha256": hashlib.sha256(raw).hexdigest(),
        "scanner_header": header, "zone": a.zone, "pageblocks": n,
        "first_pb": rows[0]["pb"] if rows else None,
        "first_pfn": rows[0]["start_pfn"] if rows else None,
        "window_zone_relative_pb": a.window,
        "color_key": {name: c for name, c in CLASSES},
        "class_counts": {CLASSES[i][0]: counts[i] for i in range(len(CLASSES))},
        "output": a.out,
        "output_sha256": hashlib.sha256(open(a.out, "rb").read()).hexdigest(),
        "tool": "tools/testing/madoki/pbcscan/pbc_heatmap.py",
        "classification": "page contents (pbcscan), not migratetype labels",
    }
    json.dump(side, open(a.out + ".json", "w"), indent=1)


if __name__ == "__main__":
    main()
