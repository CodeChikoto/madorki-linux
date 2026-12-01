#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Compare pbcscan per-class deltas with known workload sizes and meminfo.

usage: validate_report.py <outdir containing serial.log>
All counts are 4 KiB pages summed over every zone (meminfo is global).
"""
import json
import re
import sys
from pathlib import Path

STEPS = ["idle0", "idle1", "anon", "pipes", "ptables", "files", "release"]
# step -> (fine class, expected page delta or None, meminfo key or None)
EXPECT = {
    "anon": [("lru_anon", 65536, "AnonPages")],
    "pipes": [("kernel_other", 16384, None)],
    "ptables": [("pgtable", 8192, "PageTables"), ("lru_anon", 8192, "AnonPages")],
    "files": [("slab_recl", None, "SReclaimable")],
}
TOTALS = [("buddy", "MemFree"), ("lru_anon", "AnonPages"),
          ("pgtable", "PageTables"), ("slab_recl", "SReclaimable"),
          ("slab_unrecl", "SUnreclaim")]


def blocks(text):
    out, name, buf = {}, None, []
    for line in text.splitlines():
        if line.startswith("=== BEGIN "):
            name, buf = line[10:].strip(), []
        elif line.startswith("=== END") and name:
            out[name] = buf
            name = None
        elif name:
            buf.append(line)
    return out


def scan_totals(lines):
    cols, tot, hdr = None, {}, {}
    for l in lines:
        if l.startswith("# pbcscan"):
            hdr.update(kv.split("=", 1) for kv in l[2:].split()[1:])
        elif l.startswith("# columns:"):
            cols = l.split(":", 1)[1].split()
        elif l.startswith("# scan_ns="):
            hdr["scan_ns"] = int(l.split("=")[1])
        elif l.strip() and not l.startswith("#") and cols:
            for c, v in zip(cols[4:], l.split()[4:]):
                tot[c] = tot.get(c, 0) + int(v)
    return hdr, tot


def meminfo(lines):
    out = {}
    for l in lines:
        m = re.match(r"(\w+):\s+(\d+) kB", l)
        if m:
            out[m.group(1)] = int(m.group(2)) // 4
    return out


def main(outdir):
    raw = (Path(outdir) / "serial.log").read_text(errors="replace")
    b = blocks(raw)
    scans, mem = {}, {}
    for s in STEPS:
        if "scan." + s in b:
            scans[s] = scan_totals(b["scan." + s])
            mem[s] = meminfo(b.get("meminfo." + s, []))
    rep = {"identity": b.get("identity", [])[:1],
           "insmod": b.get("insmod", []),
           "scan_header": scans.get("idle0", ({}, {}))[0],
           "scan_ns": {s: scans[s][0].get("scan_ns") for s in scans},
           "steps_present": list(scans), "checks": [], "totals_vs_meminfo": {}}
    if "idle0" in scans and "idle1" in scans:
        a, c = scans["idle0"][1], scans["idle1"][1]
        rep["idle_noise_pages"] = {k: c.get(k, 0) - a.get(k, 0) for k in
                                   ("U", "R", "M", "F", "Z", "X")}
    prev = "idle1"
    for s in ["anon", "pipes", "ptables", "files", "release"]:
        if s not in scans or prev not in scans:
            break
        d = {k: scans[s][1].get(k, 0) - scans[prev][1].get(k, 0)
             for k in scans[s][1]}
        dm = {k: mem[s].get(k, 0) - mem[prev].get(k, 0) for k in mem[s]}
        for cls, exp, mk in EXPECT.get(s, []):
            rep["checks"].append({
                "step": s, "class": cls, "scanner_delta": d.get(cls),
                "expected": exp, "meminfo_key": mk,
                "meminfo_delta": dm.get(mk) if mk else None,
                "ratio_to_expected": (d.get(cls) / exp) if exp else None,
                "ratio_to_meminfo": (d.get(cls) / dm[mk]) if mk and dm.get(mk) else None})
        rep.setdefault("coarse_deltas", {})[s] = {k: d.get(k) for k in
                                                 ("U", "R", "M", "F", "Z", "X")}
        prev = s
    if "release" in scans:
        a, c = scans["idle1"][1], scans["release"][1]
        rep["release_minus_idle1"] = {k: c.get(k, 0) - a.get(k, 0) for k in
                                      ("U", "R", "M", "F", "Z", "X")}
    for s in scans:
        rep["totals_vs_meminfo"][s] = {
            f"{c}/{mk}": [scans[s][1].get(c), mem[s].get(mk)] for c, mk in TOTALS}
    rep["taint"] = re.findall(r"taint(?:_after_insmod)?=(\d+)", raw)
    rep["dmesg_findings"] = sorted({p for p in (r"WARNING:", r"BUG:", r"Oops",
                                                r"general protection")
                                    if re.search(p, "\n".join(b.get("dmesg", [])))})
    rep["complete"] = "VALIDATE_DONE" in raw and "=== GUEST COMPLETE" in raw
    print(json.dumps(rep, indent=1))


if __name__ == "__main__":
    main(sys.argv[1])
