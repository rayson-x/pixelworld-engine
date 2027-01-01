#!/usr/bin/env python3
"""Summarize bench.tscn runs separately. Example: report.py --svg plots run1.json run2.json"""

import argparse
import json
import math
import statistics
from html import escape
from pathlib import Path

FRAME = 16.7
PERIOD = 1000 / 60


def require(ok, message):
    if not ok:
        raise ValueError(message)


def row(label, values, budget=None, durations=None):
    """Nearest rank. A missing reading interrupts an overrun streak."""
    values = list(values)
    ordered = sorted(x for x in values if x is not None)
    count = len(ordered)
    if not count:
        print(f"{label:24}   N/A")
        return
    stats = [statistics.fmean(ordered)]
    stats.extend(ordered[math.ceil(q * count) - 1] for q in (.50, .95, .99, 1))
    suffix = ""
    if budget is not None:
        over = run = longest = elapsed = most = 0
        for value, span in zip(values, durations if durations is not None else values):
            if value is not None and value > budget:
                over += 1
                run += 1
                elapsed += span
                longest = max(longest, run)
                most = max(most, elapsed)
            else:
                run = elapsed = 0
        suffix = f" {budget:6.2f} {over:6} {longest:6} {most:10.3f}"
    print(f"{label:24} {count:6}" + "".join(f"{x:10.3f}" for x in stats) + suffix)


def windows(data):
    """One window between consecutive post-draw callbacks, with all its steps and calls."""
    info, frames, steps = data["info"], data["frames"], data["steps"]
    n = len(steps)
    require(n == info["steps"] and n > 0, "incomplete step stream")
    require(frames[0]["step"] == 0 and frames[0]["frame"] == 0, "missing opening picture")
    end = next((i for i, f in enumerate(frames) if f["step"] == n), None)
    require(end and len(frames) == end + 8, "missing final picture or diagnostic tail")
    require(all(f["step"] == n for f in frames[end:]), "world moved during final hold")
    origin = frames[0]["post_draw_us"]
    out = []
    calls = data["calls"]
    cursor = 0
    for i in range(1, end + 1):
        prev, f = frames[i - 1], frames[i]
        before, after = prev["step"], f["step"]
        require(f["frame"] == i and before <= after <= n, f"bad frame sequence at {i}")
        lo, hi = prev["post_draw_us"], f["post_draw_us"]
        finish = f["start_us"] + f["packet_us"] + f["consume_us"]
        require(lo < hi and lo <= f["start_us"] <= finish <= hi, f"bad draw clock at {i}")
        world = steps[before:after]
        first = cursor
        clock = lo
        for j, step in enumerate(world, before):
            require(step["step"] == j + 1 and step["frame"] == i and step["cost"]["frames"] == 1,
                    f"mismatched callback for step {j + 1}")
            require(clock <= step["callback_us"], f"overlapping callbacks at step {j + 1}")
            clock = step["callback_us"]
            seq = 0
            while cursor < len(calls) and calls[cursor]["step"] == j:
                c = calls[cursor]
                require(c["sequence"] == seq and clock <= c["submitted_us"] <= c["returned_us"],
                        f"out-of-order command at step {j}, call {seq}")
                clock = c["returned_us"]
                seq += 1
                cursor += 1
            require(clock <= step["commands_done_us"] <= step["done_us"] <= f["start_us"],
                    f"bad callback clock at step {j + 1}")
            clock = step["done_us"]
        batch = calls[first:cursor]
        command = sum(c["returned_us"] - c["submitted_us"] for c in batch) / 1000
        prep = sum(s["cost"][k] for s in world for k in ("pictures", "things", "events"))
        packet = f["packet_us"] / 1000
        draw = packet + f["consume_us"] / 1000
        timed = sum(s["done_us"] - s["callback_us"] for s in world) / 1000 + draw
        elapsed = (hi - origin) / 1000
        ms = (hi - lo) / 1000
        gpu = f["viewport_gpu_ms"]
        out.append(dict(f=f, steps=world, calls=batch, advance=after-before, time=elapsed,
                        ms=ms, command=command, residual=ms-command, timed=timed-command,
                        delivery=prep+packet, gpu=gpu if gpu > 0 else None,
                        lag=max(0, elapsed-after*PERIOD)))
    require(cursor == len(calls), "orphaned or misordered commands")
    require(any(w["f"]["draw_calls"] > 0 and w["f"]["instances"] > 0 for w in out),
            "no active picture with draw calls and instances")
    return out


def report(path, data, ws):
    info, steps, calls = data["info"], data["steps"], data["calls"]
    wall = ws[-1]["time"] / 1000
    n = len(steps)
    gaps = [w["ms"] for w in ws]
    worst = max(ws, key=lambda w: w["ms"])
    slow = max(steps, key=lambda s: s["cost"]["max_step"])
    repeats = sum(w["advance"] == 0 for w in ws)
    skipped = sum(max(0, w["advance"] - 1) for w in ws)
    active = [w for w in ws if w["calls"]]
    print(f"\n{path.name}  {info['fixture']}  PW_THREADS={info['threads_env'] or 'default'}")
    print(f"{info['version']}  {info['gpu']}  {info['renderer']}/{info['driver']}  "
          f"{info['viewport']} x {info['scale_3d']}  vsync={info['vsync']}  load={info['load_us']/1000:.3f} ms")
    print(f"{wall:.4f} s wall, {sum(s['dt'] for s in steps):.4f} s callback dt, "
          f"{n} steps ({n/wall:.2f}/s, {n/60/wall:.4f}x), {n//3} full rule cycles")
    print(f"{len(ws)/wall:.2f} draw callbacks/s, {(len(ws)-repeats)/wall:.2f} new step numbers/s, "
          f"{repeats} repeated poses, {skipped} intermediate poses skipped, "
          f"{sum(w['f']['draw_calls'] <= 0 or w['f']['instances'] <= 0 for w in ws)} empty readings")
    print("ms unless labelled. Nearest rank. Short series have descriptive percentiles only.")
    print(f"Opening packet {data['frames'][0]['packet_us']/1000:.3f} ms and seven diagnostic holds excluded.")
    print(f"{'metric':24}      n      mean       p50       p95       p99       max  limit   over streak  streak_ms")
    row("post-draw interval", gaps, FRAME)
    row("world step", (s["cost"]["max_step"] for s in steps), 8)
    row("delivery per draw", (w["delivery"] for w in ws), .5, gaps)
    row("viewport GPU*", (w["gpu"] for w in ws), 8, gaps)
    row("viewport CPU*", (w["f"]["viewport_cpu_ms"] or None for w in ws))
    row("packet only", (w["f"]["packet_us"]/1000 for w in ws))
    row("inside packet", (w["f"]["inside_ms"] for w in ws))
    row("consume incl submit", (w["f"]["consume_us"]/1000 for w in ws))
    row("submit only", (w["f"]["submit_us"]/1000 for w in ws))
    row("packet KiB", (w["f"]["bytes"]/1024 for w in ws))
    row("growth KiB", (w["f"]["growth_bytes"]/1024 for w in ws))
    row("steps per draw", (w["advance"] for w in ws))
    row("lag vs 60 Hz", (w["lag"] for w in ws), PERIOD, gaps)
    row("physics thread wait", (s["cost"]["wait_ms"] for s in steps))
    row("physics callback", ((s["done_us"]-s["commands_done_us"])/1000 for s in steps))
    for key in ("pictures", "things", "events", "step_moving", "step_breaking", "step_weighing"):
        row(key, (s["cost"][key] for s in steps))
    row("step instructions (M)", (s["instructions"]/1e6 or None for s in steps))
    if all(s["instructions"] > 0 for s in steps):
        print(f"Process instructions during step windows, including concurrent workers: {sum(s['instructions'] for s in steps):,}")
    row("video memory MiB", (w["f"]["video_bytes"]/2**20 or None for w in ws))
    for op in sorted({c["op"] for c in calls}):
        row(op + " API", ((c["returned_us"]-c["submitted_us"])/1000 for c in calls if c["op"] == op))
    if active:
        row("API per active draw", (w["command"] for w in active))
        row("R wall incl pacing", (w["residual"] for w in active))
        row("R timed CPU", (w["timed"] for w in active))
        row("submit to step done", ((steps[c["step"]]["done_us"]-c["submitted_us"])/1000 for c in calls))
        row("submit to post-draw", ((w["f"]["post_draw_us"]-c["submitted_us"])/1000 for w in active for c in w["calls"]))
        c = calls[0]
        print(f"First {c['op']} at step {c['step']}, API {(c['returned_us']-c['submitted_us'])/1000:.3f} ms, "
              f"next draw callback {(active[0]['f']['post_draw_us']-c['submitted_us'])/1000:.3f} ms.")
        print("Minimum 16.7 - R on command windows: " +
              ", ".join(f"{FRAME-max(w[k] for w in active):.3f} ms ({k})" for k in ("residual", "timed")))
        last = calls[-1]["returned_us"]
        late = [i for i, w in enumerate(ws) if w["f"]["post_draw_us"] >= last and w["lag"] > PERIOD]
        delay = "no excess observed"
        if late:
            i = late[-1]+1
            delay = "still behind at end" if i == len(ws) else f"{(ws[i]['f']['post_draw_us']-last)/1000:.3f} ms"
        print(f"After final return, sustained lag <= one step: {delay}. Final balance {data['balance_kj']:.8g} kJ.")
    print(f"Longest draw interval #{worst['f']['frame']} at {worst['time']/1000:.4f} s, "
          f"steps {[s['step'] for s in worst['steps']]}, commands {[c['op'] for c in worst['calls']]}, "
          f"API {worst['command']:.3f} ms, R wall {worst['residual']:.3f} ms, R timed {worst['timed']:.3f} ms, "
          f"delivery {worst['delivery']:.3f} ms. Slowest world step #{slow['step']} in draw #{slow['frame']}.")
    print(f"* Viewport counters can lag or repeat. {sum(w['gpu'] is None for w in ws)} GPU samples unavailable.")
    print("Delivery = pictures + things + events for all steps in the window, plus frame() including mesh waits.")
    print("R wall = draw interval minus APIs. R timed = step callbacks + packet + consumption minus APIs.")
    print("R timed omits uninstrumented work. R wall includes pacing. Neither identifies spare time on the critical path.")
    print("Streak duration uses draw intervals, or summed step time for world steps. Missing samples break streaks.")
    print("Lag = positive wall drift from step zero. Actual queue depth, lost clock time, mesh-only waits, power,")
    print("process memory, physical presentation, effect visibility and input-to-photon latency are unmeasured.")


def chart(dest, name, data, ws):
    total = ws[-1]["time"]
    origin = data["frames"][0]["post_draw_us"]
    worst = max(ws, key=lambda w: w["ms"])
    left, width = 225, 1010
    x = lambda t: left + t / total * width
    frames = lambda key: [(w["time"], w[key]) for w in ws]
    steps = lambda key: [((s["done_us"] - origin)/1000, s["cost"][key]) for s in data["steps"]]
    series = [
        ("Draw interval", frames("ms"), FRAME, "#345e90"),
        ("API sum per draw", frames("command"), None, "#7b4e91"),
        ("World per step", steps("max_step"), 8, "#196955"),
        ("Delivery per draw", frames("delivery"), .5, "#94601e"),
        ("Viewport GPU*", frames("gpu"), 8, "#4858a5"),
        ("Physics thread wait", steps("wait_ms"), None, "#566677"),
        ("Lag vs 60 Hz", frames("lag"), PERIOD, "#a14d22"),
    ]
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1300" height="922" viewBox="0 0 1300 922">',
           '<rect width="100%" height="100%" fill="#fcfcfa"/>',
           '<g font-family="system-ui,sans-serif" fill="#192e3b">']
    def label(a, b, title, size=14, anchor="start"):
        svg.append(f'<text x="{a:.2f}" y="{b}" font-size="{size}" text-anchor="{anchor}">{escape(title)}</text>')
    def line(a, b, c, d, color, dash="none"):
        svg.append(f'<path d="M{a:.2f} {b:.2f} L{c:.2f} {d:.2f}" stroke="{color}" stroke-dasharray="{dash}"/>')
    label(22, 33, f"{name}   /   {len(data['steps'])} steps   /   {total/1000:.3f} s", 21)
    label(22, 58, f"Longest interval #{worst['f']['frame']}   {worst['ms']:.3f} ms   •   "
          f"{worst['advance']} steps   •   {worst['command']:.3f} ms API   •   "
          f"{sum(w['advance']==0 for w in ws)} repeats   •   {sum(max(0,w['advance']-1) for w in ws)} skipped poses")
    for i in range(9):
        at = left + width*i/8
        line(at, 86, at, 784, "#d9e0e5")
        label(at, 809, f"{total*i/8000:.2f}s", 13, "middle")
    start = x(worst["time"]-worst["ms"])
    svg.append(f'<rect x="{start:.2f}" y="86" width="{max(2, x(worst["time"])-start):.2f}" height="698" fill="#f6d9c5"/>')
    for i, (title, samples, limit, color) in enumerate(series):
        base = 171 + 101*i
        peak = max((v for _, v in samples if v is not None), default=None)
        ceiling = max(limit or 0, peak or 0, .01) * 1.08
        y = lambda v: base - v / ceiling * 80
        label(22, base-52, title, 16)
        label(22, base-30, "Unavailable" if peak is None else f"Peak {peak:.3f} ms")
        if limit:
            label(22, base-10, f"Guide {limit:.2f} ms", 12)
            line(left, y(limit), left+width, y(limit), "#b55e4b", "4 3")
        line(left, base, left+width, base, "#aab8bd")
        for at, v in samples:
            if v is None:
                continue
            a, b = x(at), y(v)
            line(a, base, a, b, color)
            if limit and v > limit:
                svg.append(f'<circle cx="{a:.2f}" cy="{b:.2f}" r="1.7" fill="#c43a17"/>')
    label(22, 844, "Wall time from opening post-draw. Steps at callback completion, other samples at post-draw. Shading marks the longest interval.")
    label(22, 869, "Delivery includes bridge preparation, notifications and packet fetch. Lag measures elapsed time beyond completed steps / 60.")
    label(22, 894, "* Viewport samples may be delayed or repeated. Queue depth, physical presentation and hardware input latency are unmeasured.")
    dest.write_text("\n".join(svg + ["</g></svg>"]), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--svg", type=Path, help="directory for one shared-clock chart per run")
    parser.add_argument("runs", type=Path, nargs="+")
    args = parser.parse_args()
    if args.svg:
        args.svg.mkdir(parents=True, exist_ok=True)
        if len({p.stem for p in args.runs}) != len(args.runs):
            parser.error("use distinct run names when writing charts")
    for path in args.runs:
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            ws = windows(data)
            report(path, data, ws)
            if args.svg:
                chart(args.svg / (path.stem + ".svg"), path.stem, data, ws)
        except (ValueError, OSError, KeyError, TypeError, IndexError) as e:
            parser.error(f"{path}: {e}")


if __name__ == "__main__":
    main()
