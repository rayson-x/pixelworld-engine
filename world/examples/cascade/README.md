# One cut, then the neighbouring frames fall

From the repository root, build once with the lockfile. The default profile has optimization level 3. Use one process per thread count. The motion library may choose to work alone on a light step even with a larger pool.

```sh
cargo build --locked -p world --example cascade --example crossing
bin=target/debug/examples/cascade
for site in pair-still pair pair-transfer still miss screen edge chain transfer loaded loaded-transfer recovery e1 e2 e4 e6 repeat mixed push4096
do
    PW_THREADS=1 "$bin" "$site" check > "$site.check" || exit 1
done
PW_THREADS=1 target/debug/examples/crossing
```

The small and large sites use the built-in materials, seed 7, 96 × 96 half-metre cells, no wind, rain or storm, and four storeys per frame. A central row is added first. In each storey a 0.72 × 2 × 1.1 m pier carries a 2 × 0.48 × 1.6 m slab offset by 0.3 m. Centre spacing is 2.5 m. Neighbouring buildings have no shared joints. The cut is made after 75 steps, beyond the initial reinforcement period. It only reaches the first pier. Gravity and collisions decide the rest.

* `pair` uses two frames. `chain` uses nine rows of nine. `pair-still` and `still` omit the cut. `miss` cuts empty space, `screen` tests an intervening obstacle and `edge` moves the cut onto the 32 m line of this resident map.
* `transfer` and `pair-transfer` add motion collection after steps 80 through 115 inclusive. The caller keeps each actual receipt. After 30 more steps it requests half the balance for a loose iron block, then the rest five steps later. A returned fraction can leave a small balance.
* `loaded` and `loaded-transfer` add four loose blocks per roof. `recovery` continues the loaded cut for 1,800 steps.
* `e1`, `e2`, `e4` and `e6` cut that many independent supports in one step. `repeat` cuts the same support six times in order. These actions need not commute.
* `mixed` interleaves 256 unattached two-part assemblies with 256 single bodies. Five radii exercise partial and full coverage.
* `push64` through `push4096` are separate scaling probes. The first 30 of 60 steps each have a full-area alternating push on an array of loose wooden boxes. These calls do not measure the cost of taking motion.
* `crossing` observes a single fast body with a following camera, a departing camera and an intervening save. It uses a separate resident-window configuration. Inspect its positions and returns for gaps in flight.

## Evidence

```sh
python3 -B world/examples/cascade/compare.py --self-test
for n in 1 3
do
    PW_THREADS=$n "$bin" transfer audit "$n.bin" > "$n.csv"
done
python3 -B world/examples/cascade/compare.py --steps 600 1.bin 3.bin
"$bin" transfer export > fixture.txt
```

Keep a separate reference executable. Compare two runs of each build, then compare across builds and thread counts. Use 60 for the push sites and `mixed` and 1800 for recovery. The comparator requires the independent expected length, inclusive of the final step, and checks bytes in order from step zero. It also reads gzip files. The export is the initial call record and the input to the [viewport harness](../../../example/bench/README.md).

The recorder covers the save format, each resident column, the moving parts, their displayed contacts, connections, blast witness, ordered events, caller balance, inputs and responses. It does not expose all internal work queues, inaccessible solver caches, or unloaded regions. A matching replay is evidence for these observations. For changes in calculation, compare the affected intermediate results directly too.

## Timing

```sh
for i in 0 1 2 3 4 5 6
do
    PW_THREADS=1 "$bin" chain time > "chain-$i.csv"
done
python3 -B world/examples/cascade/report.py chain-[2-6].csv
PW_THREADS=1 "$bin" chain profile > scopes.csv
```

Interleave reference and candidate runs in alternating order on an otherwise idle machine. Keep all runs, using rounds 0 and 1 only to warm up. Each CSV uses the first field as a record type. The site row gives the name, mode, time to open in ns, number of things, joins, awake bodies and mass of things in kg. Call steps count completed steps before a command. Step records count completed steps after the command. Step and API clocks exclude observer work. Elapsed wall time includes collection, bookkeeping and motion. Steps are exactly 1/60 s with no clock adjustment. The reported throughput is offline capacity. Process instructions are sampled on macOS when available. The external process timer can also report peak memory.

The world clocks are partial and can overlap. In particular the motion clock excludes early force preparation, and breaking includes work outside the motion loop. Scope tracing enables debug output and locks. Use that pass only for diagnosis. The unsettled flag records the engine's save restriction and does not measure every background queue.
