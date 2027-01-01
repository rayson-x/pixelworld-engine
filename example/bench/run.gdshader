shader_type spatial;

uniform highp sampler2DArray shapes : filter_nearest, repeat_disable;
uniform highp sampler2DArray rows : filter_nearest, repeat_disable;
varying vec3 surface_tint;

void vertex() {
	int run = int(INSTANCE_CUSTOM.y);
	ivec3 index = ivec3(VERTEX_ID * 2, run % 16, run / 16);
	VERTEX = texelFetch(shapes, index, 0).xyz;
	vec4 packed_data = texelFetch(shapes, index + ivec3(1, 0, 0), 0);

	// Unfold the octahedral normal from skin::facing.
	int folded = int(packed_data.y);
	vec2 xz = vec2(float(folded & 4095), float(folded >> 12)) / 2047.0 - 1.0;
	float up = 1.0 - abs(xz.x) - abs(xz.y);
	xz -= sign(xz) * max(-up, 0.0);
	NORMAL = normalize(vec3(xz.x, up, xz.y));

	int row = int(INSTANCE_CUSTOM.x);
	float stuff = texelFetch(rows, ivec3(2, row % 256, row / 256), 0).w;
	int tint = int(packed_data.w);
	vec3 rgb = vec3(float(tint & 255), float((tint >> 8) & 255), float(tint >> 16)) / 127.5;
	surface_tint = rgb * mix(vec3(0.50, 0.25, 0.10), vec3(0.30, 0.39, 0.46), fract(stuff * 0.618));
}

void fragment() {
	ALBEDO = surface_tint;
	ROUGHNESS = 0.85;
}
