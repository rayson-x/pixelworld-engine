#!/usr/bin/env python3
"""Pool complete runs of one fixed site. Keep independent run boundaries for streaks."""
import argparse
import csv
import math
from pathlib import Path
from statistics import fmean


def load(path):
    headers = {}
    data = {"call": [], "step": []}
    with path.open() as f:
        for row in csv.reader(f):
            if row[0] == "site":
                _, name, mode, cold, boxes, holds, awake, mass = row
                assert mode == "time", f"{path} includes diagnostics"
            elif row[0] in data:
                kind = row[0]
                if kind not in headers:
                    headers[kind] = row[1:]
                else:
                    assert len(row) == len(headers[kind]) + 1
                    data[kind].append(dict(zip(headers[kind], row[1:])))
    expected = 60 if name.startswith("push") or name == "mixed" else 1800 if name == "recovery" else 600
    assert [int(s["number"]) for s in data["step"]] == list(range(1, expected + 1))
    return name, int(cold), data["call"], data["step"]


def stats(label, runs, budget=0):
    ordered = sorted(v for run in runs for v in run)
    if not ordered:
        return
    times = [fmean(ordered)] + [ordered[math.ceil(p*len(ordered))-1] for p in (.50, .95, .99, 1)]
    suffix = ""
    if budget:
        count = longest = total = 0
        for run in runs:
            n = span = 0
            for value in run:
                if value > budget:
                    n += 1
                    span += value
                    count += 1
                    longest = max(n, longest)
                    total = max(span, total)
                else:
                    n = span = 0
        suffix = f" {count:6} {longest:5} {total:9.3f}"
    print(f"{label:20} {len(ordered):6}" + "".join(f" {v:9.4f}" for v in times) + suffix)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", type=Path, nargs="+")
    a = parser.parse_args()
    samples = [load(p) for p in a.files]
    names, cold, calls, steps = zip(*samples)
    assert len(set(names)) == 1
    assert all([(c["step"],c["sequence"],c["op"],c["target"],c["requested"],c["accepted"],c["balance_kj"]) for c in run]
               == [(c["step"],c["sequence"],c["op"],c["target"],c["requested"],c["accepted"],c["balance_kj"]) for c in calls[0]]
               for run in calls), "different requests or outcomes"
    n = sum(map(len,steps))
    wall = sum(float(run[-1]["wall_ns"]) for run in steps)/1e9
    print(f"{names[0]}  {len(steps)} runs  {n/wall:.2f} motion steps/s  {n/(60*wall):.3f}x offline")
    print("metric (ms)                n      mean       p50       p95       p99       max   over   run   span_ms")
    stats("opening",[[v/1e6] for v in cold])
    stats("world", [[float(s["step_ns"])/1e6 for s in run] for run in steps], 8)
    stats("world + input", [[(float(s["step_ns"])+float(s["api_ns"]))/1e6 for s in run] for run in steps],8)
    stats("input per step", [[float(s["api_ns"])/1e6 for s in run if int(s["api_ns"])] for run in steps])
    if int(steps[0][-1]["number"]) == 600:
        for label,low,high in [("settling",1,75),("cut step",76,76),("interaction",77,151),("after",152,600)]:
            stats(label, [[(float(s["step_ns"])+float(s["api_ns"]))/1e6 for s in run[low-1:high]] for run in steps],8)
    for op in sorted(set(c["op"] for run in calls for c in run)):
        stats(op, [[float(c["elapsed_ns"])/1e6 for c in run if c["op"]==op] for run in calls])
        stats(op+" M instructions", [[float(c["instructions"])/1e6 for c in run if c["op"]==op and int(c["instructions"])>0] for run in calls])
    stats("world M instructions", [[float(s["instructions"])/1e6 for s in run if int(s["instructions"])>0] for run in steps])
    for k in steps[0][0]:
        if k.endswith("_us"):
            stats(k[:-3],[[float(s[k])/1000 for s in run] for run in steps])
    for path,run in zip(a.files,steps):
        worst=max(run,key=lambda s:int(s["step_ns"])+int(s["api_ns"]))
        last=max((int(s["number"]) for s in run if int(s["unsettled"])),default=0)
        print(path.name,"peak awake",max(int(s["awake"]) for s in run),"final awake",run[-1]["awake"],
              "last unsettled",last,"worst",worst["number"],"world ns",worst["step_ns"],"api ns",worst["api_ns"])


if __name__ == "__main__":
    main()
