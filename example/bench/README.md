# Fixed input with a live viewport

Install the addon and import `example` as in the repository README. Run from the repository root with a display driver, a fixed window size, and absolute input and output paths.

```sh
PW_THREADS=1 godot --path example --resolution 1280x720 res://bench/bench.tscn -- "$PWD/fixture.txt" "$PWD/run.json"
```

The scene starts with one picture at step zero. It uses the normal 60 Hz synchronous physics callback. It rejects a skipped or duplicated motion step. It keeps the samples in memory and writes them out after eight samples of the last pose. Check the log for script, shader or renderer errors and verify that draw calls and instances are nonzero before using a run. Keep the fixture digest, build and display settings fixed for a comparison.

## Input

Use one space-separated record per line, in addition order for boxes and in submission order for calls at the same step. Each command runs after `step` motion steps have completed, starting at zero. Box sizes are full lengths in metres. The scene uses the default ground, no scattered stones and zero wind, rain and storm.

```text
world nx nz cell_size seed steps
thing stuff box held_0_or_1 x y z width height depth
cut step x y z nx ny nz radius kJ
slash step x y z nx ny nz radius kJ
blast step x y z kJ
push step x y z radius impulse_x impulse_y impulse_z
launch step index vx vy vz
take step x y z radius share most_kJ
give step index x y z radius dx dy dz kJ
```

`index` counts boxes from zero. `give` uses the original bridge ID or a radius for index −1. The driver adds actual motion receipts to an f32 balance and subtracts actual transfers. A negative request takes a fraction of the current balance, with −1 for all and −0.5 for half. A positive request is capped at the balance. The bridge takes blasts in MJ, so the script divides the kJ input by 1000.

## Reading a run

All timestamps ending in `_us` use the same monotonic clock. The arrays in the output JSON join by step and frame number.

- `calls` records the original command, sequence, submission and return times, response and balance. A return timestamps a synchronous response. A delayed strike can still be in flight.
- `steps` records the completed step, actual callback delta in seconds, the upcoming frame, times before commands, after commands and after physics. Each `cost` covers one callback and is read once. Its durations are in ms. `step` includes the simulation. `pictures`, `events` and `things` include height-map updates, events and preparation of the next packet. The optional process instruction delta includes concurrent work. If unavailable the field is zero.
- `frames` records every picture request, including repeats. Subtract successive `post_draw_us` for render-callback intervals. Check the increment of `step` for skipped or repeated poses. `packet_us` brackets the call to `frame()` and includes waiting for mesh jobs. `inside_ms` is the overlapping bridge timer. `consume_us` includes unpacking, copying and the `submit_us` subset for CPU-side graphics API calls. `bytes` counts changed shapes, rows and instance lists. `growth_bytes` separately counts full stores recreated on growth. Do not sum overlapping timers or byte counts.
- `viewport_gpu_ms` and `viewport_cpu_ms` are the latest viewport readings at the draw callback. They can lag, repeat or be unavailable (zero). Rendering statistics measure the viewport and engine, with no timestamps for physical presentation, GPU queue depth or hardware input. `video_bytes` is Godot's reported video memory usage.
- `final` and `blast_queue` are diagnostic checkpoints. They omit internal state. Use separate step-by-step evidence for simulation equivalence.

The reader draws the box scene, cut meshes, airborne chips and height map with lighting and shadows. It does not model a game's full rendering workload. When comparing throughput use the actual motion-step count divided by elapsed wall time, exclude the initial and trailing hold, and report repeated poses separately.
