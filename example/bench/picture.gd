extends Node3D
## A minimal reader for bridge/src/frame.rs. Upload the actual cut meshes, including new
## surface geometry, plus chips and ground height. The fixture needs no liquid or fire effects.

const WAYS := 9
const CHIP := 6
const PAGE := {"shapes": Vector2i(192, 16), "rows": Vector2i(8, 256)}
var pages := {"shapes": [], "rows": []}
var stores := {}
var draws: Array[MultiMesh] = []
var skin := ShaderMaterial.new()
var camera := Camera3D.new()
var sun := DirectionalLight3D.new()


func setup(world: World, bounds: AABB) -> void:
	world.dress(_box, PackedInt32Array(), 0, 0, false)
	add_child(camera)
	camera.position = bounds.get_center() + Vector3(0.4, 0.6, 1.0).normalized() * maxf(5.0, bounds.size.length())
	camera.look_at(bounds.get_center())
	camera.current = true
	sun.rotation_degrees = Vector3(-50, -35, 0)
	sun.shadow_enabled = true
	add_child(sun)
	var sky := WorldEnvironment.new()
	sky.environment = Environment.new()
	sky.environment.background_mode = Environment.BG_COLOR
	sky.environment.background_color = Color("b1c8da")
	sky.environment.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	sky.environment.ambient_light_color = Color("bec8d1")
	sky.environment.ambient_light_energy = 0.55
	add_child(sky)
	var plane := PlaneMesh.new()
	plane.size = Vector2(world.cells) * world.cell_size
	plane.subdivide_width = world.cells.x
	plane.subdivide_depth = world.cells.y
	var ground := ShaderMaterial.new()
	ground.shader = Shader.new()
	ground.shader.code = "shader_type spatial;
uniform sampler2D height_map : filter_linear, repeat_disable;
void vertex() { VERTEX.y = textureLod(height_map, UV, 0.0).r; }
void fragment() { ALBEDO = vec3(0.18, 0.20, 0.16); ROUGHNESS = 0.95; }"
	ground.set_shader_parameter("height_map", world.texture(&"height"))
	plane.material = ground
	var floor_mesh := MeshInstance3D.new()
	floor_mesh.mesh = plane
	floor_mesh.position = Vector3(plane.size.x, 0, plane.size.y) * 0.5
	add_child(floor_mesh)

	# One dummy triangle stream per run. VERTEX_ID addresses 96 actual vertices in the store.
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	var vertices := PackedVector3Array()
	vertices.resize(96)
	vertices[0] = Vector3.ONE
	arrays[Mesh.ARRAY_VERTEX] = vertices
	var triangles := ArrayMesh.new()
	triangles.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
	skin.shader = preload("res://bench/run.gdshader")
	triangles.surface_set_material(0, skin)
	var grain := BoxMesh.new()
	var dust := StandardMaterial3D.new()
	dust.albedo_color = Color("a59178")
	grain.material = dust
	for k in WAYS * 2:
		var many := MultiMesh.new()
		many.transform_format = MultiMesh.TRANSFORM_3D
		many.use_colors = true
		many.use_custom_data = true
		many.mesh = grain if k % WAYS == CHIP else triangles
		draws.append(many)
		var node := MultiMeshInstance3D.new()
		node.multimesh = many
		node.custom_aabb = bounds.grow(100.0)
		if k >= WAYS:
			node.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_SHADOWS_ONLY
		elif k == CHIP:
			node.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		add_child(node)


func _box(_stuff: StringName, _shape: StringName, size: Vector3, _look: StringName,
		_hollow: bool, _variant: int, _lean: int, _torn: bool) -> Array:
	var box := BoxMesh.new()
	box.size = size
	var arrays := box.get_mesh_arrays()
	var colors := PackedColorArray()
	var uv2 := PackedVector2Array()
	colors.resize(arrays[Mesh.ARRAY_VERTEX].size())
	colors.fill(Color.WHITE)
	uv2.resize(colors.size())
	arrays[Mesh.ARRAY_COLOR] = colors
	arrays[Mesh.ARRAY_TEX_UV2] = uv2
	return arrays


# The engine sends modified pages in ascending order. Keep the other pages on growth.
func _pages(key: String, changes: Array, sample: Dictionary) -> bool:
	if changes.is_empty():
		return true
	var size: Vector2i = PAGE[key]
	var images: Array = pages[key]
	var count := int(changes[-2]) + 1
	var growth := count > images.size()
	if growth:
		var blank := Image.create_empty(size.x, size.y, false, Image.FORMAT_RGBAF)
		while images.size() < nearest_po2(count):
			images.append(blank)
	for i in range(0, changes.size(), 2):
		var page: int = changes[i]
		var bytes: PackedByteArray = changes[i + 1]
		sample.bytes += bytes.size()
		var image := Image.create_from_data(size.x, size.y, false, Image.FORMAT_RGBAF, bytes)
		if image == null:
			return false
		images[page] = image
		if not growth:
			var submit := Time.get_ticks_usec()
			stores[key].update_layer(image, page)
			sample.submit_us += Time.get_ticks_usec() - submit
	if growth:
		var texture := Texture2DArray.new()
		var layers: Array[Image] = []
		layers.assign(images)
		var submit := Time.get_ticks_usec()
		if texture.create_from_images(layers) != OK:
			return false
		stores[key] = texture
		skin.set_shader_parameter(key, texture)
		sample.submit_us += Time.get_ticks_usec() - submit
		sample.growth_bytes += size.x * size.y * 16 * images.size()
	return true


func draw_frame(world: World, delta: float, first: bool) -> Dictionary:
	var frustum := camera.get_frustum()
	var light := -sun.global_basis.z
	var start := Time.get_ticks_usec()
	var packet := world.frame(delta, first, frustum, light)
	var received := Time.get_ticks_usec()
	var sample := {"start_us": start, "packet_us": received - start, "inside_ms": world.frame_ms,
		"bytes": 0, "growth_bytes": 0, "submit_us": 0, "instances": 0}
	for key: String in PAGE:
		if not _pages(key, packet.get(key, []), sample):
			return {}
	var lists: Array = packet.get("lists", [])
	if not lists.is_empty() and lists.size() != draws.size():
		return {}
	for k in draws.size():
		var many := draws[k]
		if not lists.is_empty() and lists[k] != null:
			var bytes: PackedByteArray = lists[k]
			if bytes.size() % 80 != 0:
				return {}
			sample.bytes += bytes.size()
			var buffer := bytes.to_float32_array()
			var count := int(buffer.size() / 20)
			var submit := Time.get_ticks_usec()
			if many.instance_count != count:
				many.instance_count = count
			if count:
				many.buffer = buffer
			sample.submit_us += Time.get_ticks_usec() - submit
		sample.instances += many.instance_count
	if first and (sample.instances == 0 or stores.size() != PAGE.size()):
		return {}
	sample.consume_us = Time.get_ticks_usec() - received
	return sample
