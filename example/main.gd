extends Node3D
## A hut on a meadow beside a pond, made of nothing but stuff from the table (content/stuff.toml). Nothing here says what
## fire or water do to it: that is the world's business.
##   left button   throw an iron ball       1  heat      2  water      3  lightning      4  blast
##   right button  turn the eye, wheel nearer and farther                                   N  start again

const COLORS := {
	&"wood": Color("8a623a"), &"thatch": Color("b39a55"), &"stone": Color("80827f"), &"iron": Color("565a62"), &"char": Color("1d1a18"),
	&"clay": Color("a5674a"), &"glass": Color("a8cfd0"), &"ice": Color("bfe2f0"), &"ash": Color("6f6c69"),
}
const HELD := {KEY_1: &"heat", KEY_2: &"water"}

var w := World.new()
var eye := Camera3D.new()
var words := Label.new()
var far := 16.0
var turn := Vector2(0.6, -0.55)
var mid := Vector3(16, 1, 16)
var draws := {}


func _ready() -> void:
	w.cells = Vector2i(64, 64)
	add_child(w)
	var n := w.cells.x * w.cells.y
	var high := PackedFloat32Array()
	var grass := PackedFloat32Array()
	var pond := PackedFloat32Array()
	for i in n:
		var at := Vector2(i % w.cells.x, i / w.cells.x) * w.cell_size
		var dip := smoothstep(5.0, 2.0, at.distance_to(Vector2(23, 21)))
		high.append(0.25 * sin(at.x * 0.4) * cos(at.y * 0.3) + 0.4 - 1.1 * dip)
		grass.append(0.8 * (1.0 - dip))
		pond.append(maxf(0.0, 0.1 - high[i]) if dip > 0.0 else 0.0)
	w.set_height(high)
	w.lay(&"soil", &"dirt", high.duplicate())
	w.lay(&"cover", &"grass", grass)
	w.lay(&"pool", &"water", pond)
	_hut(Vector3(14, 0.35, 14))
	w.begin()
	w.happened.connect(func(what: StringName, _at: Vector3, _size: float, stuff: StringName) -> void: words.text = "%s: %s\n%d fps" % [stuff, what, Engine.get_frames_per_second()])
	_light()
	_ground()
	for shape: StringName in [&"box", &"rod", &"ball"]:
		draws[shape] = _batch(shape)


## Posts in the ground, beams on the posts, planks between them and thatch on top. What touches is joined (`held`).
func _hut(at: Vector3) -> void:
	for x in [-1.6, 1.6]:
		for z in [-1.3, 1.3]:
			put(&"wood", at + Vector3(x, 0.9, z), Vector3(0.22, 2.8, 0.22))
		put(&"wood", at + Vector3(x, 2.36, 0), Vector3(0.2, 0.2, 3.0))
		put(&"wood", at + Vector3(x, 1.25, 0), Vector3(0.1, 2.06, 2.4))
	put(&"wood", at + Vector3(0, 1.25, -1.3), Vector3(3.0, 2.06, 0.1))
	for z in [-1.0, 0.0, 1.0]:
		put(&"wood", at + Vector3(0, 2.54, z), Vector3(3.8, 0.18, 0.18))
	put(&"thatch", at + Vector3(0, 2.76, 0), Vector3(4.2, 0.28, 3.6))
	put(&"clay", at + Vector3(0.6, 0.3, 2.6), Vector3(0.6, 0.6, 0.6), false)
	put(&"stone", at + Vector3(-2.9, 0.3, 0.9), Vector3(0.7, 0.6, 0.6), false)


func put(stuff: StringName, at: Vector3, size: Vector3, held := true, shape := &"box") -> Thing:
	var t := Thing.new()
	t.stuff = stuff
	t.shape = shape
	t.size = size
	t.held = held
	t.position = at
	w.add_child(t)
	return t


func _physics_process(_delta: float) -> void:
	var hit := _aim()
	for key: Key in HELD:
		if Input.is_key_pressed(key) and hit.hit:
			w.give(HELD[key], hit.at, 0.8, 600.0 if key == KEY_1 else 2.0) # kilojoules, kilograms, each step


func _process(_delta: float) -> void:
	eye.position = mid + Vector3.BACK.rotated(Vector3.RIGHT, turn.y).rotated(Vector3.UP, turn.x) * far
	eye.look_at(mid)
	var lots := {&"box": [], &"rod": [], &"ball": []}
	for id in w.near(mid, 30.0):
		var t := w.thing(id)
		if t:
			lots.get(t.shape, lots.box).append(t)
	for shape: StringName in lots:
		var many: MultiMesh = draws[shape]
		many.instance_count = maxi(many.instance_count, lots[shape].size())
		many.visible_instance_count = lots[shape].size()
		for i in lots[shape].size():
			var t: Dictionary = lots[shape][i]
			many.set_instance_transform(i, Transform3D(t.place.basis.scaled_local(t.size), t.place.origin))
			var c: Color = COLORS.get(t.stuff, Color.GRAY).lerp(Color("15110f"), (1.0 - t.left) * 0.9).darkened(0.35 * t.wet)
			many.set_instance_color(i, c)
			many.set_instance_custom_data(i, Color(clampf((t.temp - 450.0) / 900.0, 0.0, 1.0) + 0.6 * t.burning, 0, 0))


func _unhandled_input(e: InputEvent) -> void:
	if e is InputEventMouseMotion and Input.is_mouse_button_pressed(MOUSE_BUTTON_RIGHT):
		turn = Vector2(turn.x - e.relative.x * 0.006, clampf(turn.y - e.relative.y * 0.006, -1.4, -0.1))
	elif e is InputEventMouseButton and e.pressed:
		match e.button_index:
			MOUSE_BUTTON_WHEEL_UP: far = maxf(far * 0.9, 5.0)
			MOUSE_BUTTON_WHEEL_DOWN: far = minf(far * 1.1, 40.0)
			MOUSE_BUTTON_LEFT:
				var ball := put(&"iron", eye.position, Vector3.ONE * 0.5, false, &"ball")
				await get_tree().physics_frame
				await get_tree().physics_frame
				w.launch(ball, eye.project_ray_normal(e.position) * 28.0)
	elif e is InputEventKey and e.pressed and not e.echo:
		if e.keycode == KEY_3:
			w.bolt(_aim().get("at", mid), 120.0)
		elif e.keycode == KEY_4:
			w.blast(_aim().get("at", mid), 2.0) # megajoules
		elif e.keycode == KEY_N:
			get_tree().reload_current_scene()


func _aim() -> Dictionary:
	var mouse := get_viewport().get_mouse_position()
	return w.ray(eye.project_ray_origin(mouse), eye.project_ray_normal(mouse))


# ── a plain picture of it ──

func _light() -> void:
	var sun := DirectionalLight3D.new()
	sun.rotation_degrees = Vector3(-50, -35, 0)
	sun.shadow_enabled = true
	add_child(sun)
	var sky := WorldEnvironment.new()
	sky.environment = Environment.new()
	sky.environment.background_mode = Environment.BG_COLOR
	sky.environment.background_color = Color("a9c6dd")
	sky.environment.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	sky.environment.ambient_light_color = Color("b9c8d8")
	sky.environment.ambient_light_energy = 0.6
	add_child(sky)
	add_child(eye)
	words.position = Vector2(16, 12)
	words.text = "left button: iron ball   1 heat   2 water   3 lightning   4 blast   right button, wheel: look   N: again"
	add_child(words)


func _batch(shape: StringName) -> MultiMesh:
	var mesh: PrimitiveMesh = {&"box": BoxMesh, &"rod": CylinderMesh, &"ball": SphereMesh}[shape].new()
	if mesh is CylinderMesh:
		mesh.top_radius = 0.5
		mesh.height = 1.0
	var skin := ShaderMaterial.new()
	skin.shader = Shader.new()
	skin.shader.code = "shader_type spatial;
varying float glow;
void vertex() { glow = INSTANCE_CUSTOM.r; }
void fragment() { ALBEDO = COLOR.rgb; ROUGHNESS = 0.9; EMISSION = vec3(1.0, 0.25, 0.03) * glow * glow * 1.2; }"
	mesh.material = skin
	var many := MultiMesh.new()
	many.transform_format = MultiMesh.TRANSFORM_3D
	many.use_colors = true
	many.use_custom_data = true
	many.mesh = mesh
	var node := MultiMeshInstance3D.new()
	node.multimesh = many
	node.custom_aabb = AABB(Vector3.ONE * -100, Vector3.ONE * 300)
	add_child(node)
	return many


## The ground and the water, straight from the maps the world keeps (`texture`; world/src/view.rs says what is in them).
func _ground() -> void:
	var size := Vector2(w.cells) * w.cell_size
	for water in [false, true]:
		var plane := PlaneMesh.new()
		plane.size = size
		plane.subdivide_width = w.cells.x * 2
		plane.subdivide_depth = w.cells.y * 2
		var skin := ShaderMaterial.new()
		skin.shader = Shader.new()
		skin.shader.code = ("shader_type spatial;
" + ("render_mode blend_mix;" if water else "") + "
uniform sampler2D height : filter_linear, repeat_disable;
uniform sampler2D cover : filter_linear, repeat_disable;
uniform sampler2D pool : filter_linear, repeat_disable;
varying float deep;
void vertex() {
	deep = textureLod(pool, UV, 0.0).r;
	VERTEX.y = textureLod(height, UV, 0.0).r" + (" + deep - 0.02;" if water else ";") + "
}
void fragment() {
	vec4 c = textureLod(cover, UV, 0.0);
	vec3 p = (INV_VIEW_MATRIX * vec4(VERTEX, 1.0)).xyz;
	NORMAL = normalize((VIEW_MATRIX * vec4(cross(dFdy(p), dFdx(p)), 0.0)).xyz);
" + ("	if (deep < 0.03) discard;
	ALBEDO = vec3(0.10, 0.25, 0.30); ALPHA = 0.75; ROUGHNESS = 0.15;" if water else "	ALBEDO = mix(mix(vec3(0.30, 0.22, 0.14), vec3(0.20, 0.33, 0.10), smoothstep(0.1, 0.5, c.r)), vec3(0.03), c.a) * (1.0 - 0.35 * c.b);
	EMISSION = vec3(0.9, 0.25, 0.03) * c.g; ROUGHNESS = 1.0;") + "
}")
		for map: String in ["height", "cover", "pool"]:
			skin.set_shader_parameter(map, w.texture(map))
		var node := MeshInstance3D.new()
		node.mesh = plane
		node.material_override = skin
		node.position = Vector3(size.x, 0, size.y) * 0.5
		node.custom_aabb = AABB(Vector3.ONE * -100, Vector3.ONE * 300)
		add_child(node)
