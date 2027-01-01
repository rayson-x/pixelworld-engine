# Fixed input with a live viewport
#
# Install the addon and import example as in the repository README. Run from the repository root with a display driver, a fixed window size, and absolute input and output paths.
# Generate the input with target/debug/examples/cascade transfer export > fixture.txt.
#
# PW_THREADS=1 godot --path example --resolution 1280x720 res://bench/bench.tscn -- "$PWD/fixture.txt" "$PWD/run.json"
#
# The scene starts with one picture at step zero. It uses the normal 60 Hz synchronous physics callback. It rejects a skipped or duplicated motion step. It keeps the samples in memory and writes them out after eight samples of the last pose. Check the log for script, shader or renderer errors and verify that draw calls and instances are nonzero before using a run. Keep the fixture digest, build and display settings fixed for a comparison.
#
# Input
#
# Use one space-separated record per line, in addition order for boxes and in submission order for calls at the same step. Each command runs after step motion steps have completed, starting at zero. Box sizes are full lengths in metres. The scene uses the default ground, no scattered stones and zero wind, rain and storm.
#
# world nx nz cell_size seed steps
# thing stuff box held_0_or_1 x y z width height depth
# cut step x y z nx ny nz radius kJ
# slash step x y z nx ny nz radius kJ
# blast step x y z kJ
# push step x y z radius impulse_x impulse_y impulse_z
# launch step index vx vy vz
# take step x y z radius share most_kJ
# give step index x y z radius dx dy dz kJ
#
# index counts boxes from zero. give uses the original bridge ID or a radius for index −1. The driver adds actual motion receipts to an f32 balance and subtracts actual transfers. A negative request takes a fraction of the current balance, with −1 for all and −0.5 for half. A positive request is capped at the balance. The bridge takes blasts in MJ, so the script divides the kJ input by 1000.
#
# Reading a run
#
# All timestamps ending in _us use the same monotonic clock. The arrays in the output JSON join by step and frame number.
#
# - calls records the original command, sequence, submission and return times, response and balance. A return timestamps a synchronous response. A delayed strike can still be in flight.
# - steps records the completed step, actual callback delta in seconds, the upcoming frame, times before commands, after commands and after physics. Each cost covers one callback and is read once. Its durations are in ms. step includes the simulation. pictures, events and things include height-map updates, events and preparation of the next packet. The optional process instruction delta includes concurrent work. If unavailable the field is zero.
# - frames records every picture request, including repeats. Subtract successive post_draw_us for render-callback intervals. Check the increment of step for skipped or repeated poses. packet_us brackets the call to frame() and includes waiting for mesh jobs. inside_ms is the overlapping bridge timer. consume_us includes unpacking, copying and the submit_us subset for CPU-side graphics API calls. bytes counts changed shapes, rows and instance lists. growth_bytes separately counts full stores recreated on growth. Do not sum overlapping timers or byte counts.
# - viewport_gpu_ms and viewport_cpu_ms are the latest viewport readings at the draw callback. They can lag, repeat or be unavailable (zero). Rendering statistics measure the viewport and engine, with no timestamps for physical presentation, GPU queue depth or hardware input. video_bytes is Godot's reported video memory usage.
# - final and blast_queue are diagnostic checkpoints. They omit internal state. Use separate step-by-step evidence for simulation equivalence.
#
# The reader draws the box scene, cut meshes, airborne chips and height map with lighting and shadows. It does not model a game's full rendering workload. When comparing throughput use the actual motion-step count divided by elapsed wall time, exclude the initial and trailing hold, and report repeated poses separately.

extends Node3D
## One synchronous world, with calls before its physics callback, one cost reader after it,
## and an independent stream of pictures. No file I/O between the first and last steps.

const Picture := preload("res://bench/picture.gd")
const WIDTH := {"thing": 10, "slash": 10, "cut": 10, "push": 9, "blast": 6, "take": 8, "give": 11, "launch": 6}

var world := World.new()
var picture := Picture.new()
var ids: Array[int] = []
var scheduled := {}
var until_step := 0
var balance := 0.0
var output: String

var steps: Array[Dictionary] = []
var frames: Array[Dictionary] = []
var calls: Array[Dictionary] = []
var info := {}
var started := false
var callback_us: int
var commands_done_us: int
var tail := 0


func _ready() -> void:
	var args := OS.get_cmdline_user_args()
	if args.size() != 2 or Engine.physics_ticks_per_second != 60 or Engine.time_scale != 1.0:
		_fail("Expected a fixture and an output path, 60 Hz and time scale 1.")
		return
	output = args[1]
	var lines := FileAccess.get_file_as_string(args[0]).strip_edges().split("\n", false)
	if lines.is_empty():
		_fail("Empty or unreadable fixture.")
		return
	var header := lines[0].strip_edges().split(" ", false)
	if header.size() != 6 or header[0] != "world":
		_fail("Expected world nx nz cell_size seed steps.")
		return
	var load_us := Time.get_ticks_usec()
	if not header[1].is_valid_int() or not header[2].is_valid_int() or not header[3].is_valid_float() \
			or not header[4].is_valid_int() or not header[5].is_valid_int():
		_fail("Non-numeric world header.")
		return
	world.cells = Vector2i(int(header[1]), int(header[2]))
	world.cell_size = float(header[3])
	world.seed = int(header[4])
	world.strewn = 0.0
	until_step = int(header[5])
	if world.cells.x < 2 or world.cells.y < 2 or world.cell_size < 0.05 or not is_finite(world.cell_size):
		_fail("Invalid grid.")
		return
	add_child(world)
	world.set_physics_process(false)
	for pin in [&"wind_x", &"wind_z", &"rain", &"storm"]:
		world.sky_set(pin, 0.0)
	var bounds := AABB()
	for line in range(1, lines.size()):
		var fields := lines[line].strip_edges().split(" ", false)
		if fields.is_empty() or WIDTH.get(fields[0], -1) != fields.size():
			_fail("Bad fixture line %d" % (line + 1))
			return
		var adding := fields[0] == "thing"
		for k in range(3 if adding else 1, fields.size()):
			if not fields[k].is_valid_float() or not is_finite(float(fields[k])):
				_fail("Invalid number on line %d" % (line + 1))
				return
		if adding:
			if fields[2] != "box" or fields[3] not in ["0", "1"]:
				_fail("This fixture reader expects boxes and held = 0 or 1.")
				return
			var part := Thing.new()
			part.stuff = StringName(fields[1])
			part.held = fields[3] == "1"
			part.position = _vec(fields, 4)
			part.size = _vec(fields, 7)
			var box := AABB(part.position - part.size * 0.5, part.size)
			bounds = box if world.get_child_count() == 0 else bounds.merge(box)
			world.add_child(part)
		else:
			var step := int(fields[1])
			if step < 0 or step >= until_step or not fields[1].is_valid_int():
				_fail("Invalid step on line %d" % (line + 1))
				return
			if not scheduled.has(step):
				scheduled[step] = []
			scheduled[step].append(fields)
	world.begin()
	for part: Thing in world.get_children():
		if part.id < 0:
			_fail("Thing not admitted.")
			return
		ids.append(part.id)
	if ids.is_empty() or until_step <= 0:
		_fail("Need at least one box and one step.")
		return
	for batch: Array in scheduled.values():
		for fields: PackedStringArray in batch:
			if fields[0] in ["give", "launch"]:
				var index := int(fields[2])
				if not fields[2].is_valid_int() or index >= ids.size() or index < (-1 if fields[0] == "give" else 0):
					_fail("Unknown target index.")
					return
	info = {
		"fixture": FileAccess.get_sha256(args[0]), "steps": until_step, "boxes": ids.size(),
		"load_us": Time.get_ticks_usec() - load_us, "version": Engine.get_version_info().string,
		"viewport": str(get_viewport().get_visible_rect().size), "scale_3d": get_viewport().scaling_3d_scale,
		"renderer": RenderingServer.get_current_rendering_method(), "driver": RenderingServer.get_current_rendering_driver_name(),
		"gpu": RenderingServer.get_video_adapter_name(), "vsync": DisplayServer.window_get_vsync_mode(),
		"max_fps": Engine.max_fps, "max_physics_steps": Engine.max_physics_steps_per_frame,
		"instructions_available": world.benchmark_work() > 0, "threads_env": OS.get_environment("PW_THREADS"),
	}
	add_child(picture)
	picture.setup(world, bounds)
	RenderingServer.viewport_set_measure_render_time(get_viewport().get_viewport_rid(), true)
	RenderingServer.frame_post_draw.connect(_after_draw)
	get_tree().physics_frame.connect(_before_step)
	set_physics_process_priority(1) # World has priority 0.


func _fail(reason: String) -> void:
	push_error(reason)
	set_process(false)
	started = false
	get_tree().quit(1)


func _vec(fields: PackedStringArray, i: int) -> Vector3:
	return Vector3(float(fields[i]), float(fields[i + 1]), float(fields[i + 2]))


func _issue(f: PackedStringArray, sequence: int) -> void:
	var op := f[0]
	var target: Variant = null
	if op in ["give", "launch"] and int(f[2]) >= 0:
		target = ids[int(f[2])]
	var p := _vec(f, 3 if op in ["give", "launch"] else 2)
	var v := Vector3.ZERO
	if op in ["cut", "slash", "give", "push"]:
		v = _vec(f, {"cut": 5, "slash": 5, "give": 7, "push": 6}[op])
	var requested := float(f[-1])
	if op == "give":
		requested = Vector2(-requested * balance if requested < 0 else minf(requested, balance), 0).x
	var radius := 0.0
	if op in ["cut", "slash", "give", "push", "take"]:
		radius = float(f[{"cut": 8, "slash": 8, "give": 6, "push": 5, "take": 5}[op]])
	var share := float(f[6]) if op == "take" else 0.0
	var response: Variant = null
	var submitted := Time.get_ticks_usec()
	match op:
		"cut": response = world.cut(p, v, radius, requested)
		"slash": response = world.slash(p, v, radius, requested)
		"blast": world.blast(p, requested / 1000.0)
		"push": response = world.push(p, radius, v)
		"launch": response = world.launch(target, p)
		"take": response = world.take(&"motion", p, radius, share, requested)
		"give": response = world.give_to(&"motion", target, p, radius, requested, v)
	var returned := Time.get_ticks_usec()
	if op in ["take", "give"]:
		# The driver owns the balance. Round each update to f32, just as in the fixture.
		balance = Vector2(balance + (response if op == "take" else -response), 0).x
	calls.append({
		"step": int(f[1]), "sequence": sequence, "op": op, "input": " ".join(f),
		"target": target, "submitted_us": submitted, "returned_us": returned,
		"requested_kj": requested if op in ["give", "take", "cut", "slash", "blast"] else null,
		"response": response, "balance_kj": balance,
	})


func _before_step() -> void:
	if not started:
		return
	callback_us = Time.get_ticks_usec()
	var before := world.steps()
	if before != steps.size():
		_fail("Unexpected start step %d." % before)
		return
	var batch: Array = scheduled.get(before, [])
	for sequence in batch.size():
		_issue(batch[sequence], sequence)
	commands_done_us = Time.get_ticks_usec()


func _physics_process(delta: float) -> void:
	if not started:
		return
	var done := Time.get_ticks_usec()
	var after := world.steps()
	var cost := world.cost()
	if after != steps.size() + 1 or cost.frames != 1:
		_fail("Expected one callback and one motion step at %d." % steps.size())
		return
	steps.append({
		"step": after, "frame": frames.size(), "dt": delta, "callback_us": callback_us, "commands_done_us": commands_done_us,
		"done_us": done, "cost": cost, "instructions": world.benchmark_step(),
	})
	if after == until_step:
		world.set_physics_process(false)
		started = false


func _process(delta: float) -> void:
	# Drain a few more draw callbacks so delayed viewport measurements are visible as such.
	if tail == 8:
		var file := FileAccess.open(output, FileAccess.WRITE)
		if file == null:
			_fail("Cannot write benchmark output.")
			return
		var report := {"info": info, "calls": calls, "steps": steps, "frames": frames,
			"final": world.witness(), "blast_queue": world.blast_witness(), "balance_kj": balance}
		file.store_string(JSON.stringify(report, "", false, true))
		file.close()
		print("Recorded %d steps, %d calls and %d picture samples." % [steps.size(), calls.size(), frames.size()])
		set_process(false)
		get_tree().quit()
		return
	var step := world.steps()
	var frame: Dictionary = picture.draw_frame(world, delta, frames.is_empty())
	if frame.is_empty():
		_fail("Invalid frame packet or texture upload.")
		return
	frame.step = step
	frame.frame = frames.size()
	frame.drawn = Engine.get_frames_drawn()
	frames.append(frame)
	if frames.size() == 1:
		# Get the original skins before any command can split a part.
		started = true
		world.set_physics_process(true)
	if step == until_step:
		tail += 1


func _after_draw() -> void:
	if frames.is_empty():
		return
	var frame: Dictionary = frames.back()
	if frame.has("post_draw_us"):
		return
	frame.post_draw_us = Time.get_ticks_usec()
	var viewport := get_viewport().get_viewport_rid()
	frame.viewport_cpu_ms = RenderingServer.viewport_get_measured_render_time_cpu(viewport)
	frame.viewport_gpu_ms = RenderingServer.viewport_get_measured_render_time_gpu(viewport)
	frame.video_bytes = RenderingServer.get_rendering_info(RenderingServer.RENDERING_INFO_VIDEO_MEM_USED)
	frame.draw_calls = RenderingServer.get_rendering_info(RenderingServer.RENDERING_INFO_TOTAL_DRAW_CALLS_IN_FRAME)
