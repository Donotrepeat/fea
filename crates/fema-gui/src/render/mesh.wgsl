// Triangle pipeline for the FEMA offscreen viewport (task M4-03).
//
// Lighting is deliberately simple and gamma-space (the color target is
// `Rgba8Unorm`, so no linear/sRGB conversion happens anywhere):
// a fixed key light plus a headlight attached to the camera eye.

struct MeshUniforms {
    view_proj: mat4x4<f32>,
    // xyz = eye position in world space (model units).
    eye: vec4<f32>,
    // xyz = unit direction pointing FROM the surface TOWARD the key light.
    key_light: vec4<f32>,
    // x = ambient light intensity; yzw unused (keeps the block 16-byte
    // aligned, matching the Rust `MeshUniforms`).
    light: vec4<f32>,
};

@group(0) @binding(0) var<uniform> uniforms: MeshUniforms;

struct VertexOut {
    @builtin(position) position: vec4<f32>,
    @location(0) color: vec4<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) world_pos: vec3<f32>,
};

@vertex
fn vs_main(
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec3<f32>,
) -> VertexOut {
    var out: VertexOut;
    out.position = uniforms.view_proj * vec4<f32>(position, 1.0);
    out.color = vec4<f32>(color, 1.0);
    out.normal = normal;
    out.world_pos = position;
    return out;
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    // `normalize(vec3(0.0))` is NaN in WGSL; degenerate faces carry zero
    // normals, so guard: a zero normal falls back to flat ambient lighting
    // (both dot terms clamp to 0) instead of poisoning the lit color.
    let len2 = dot(in.normal, in.normal);
    let n = select(vec3<f32>(0.0), in.normal / sqrt(len2), len2 > 0.0);
    let headlight = max(dot(n, normalize(uniforms.eye.xyz - in.world_pos)), 0.0);
    let key = max(dot(n, uniforms.key_light.xyz), 0.0);
    let light = uniforms.light.x + KEY_LIGHT_STRENGTH * key + HEADLIGHT_STRENGTH * headlight;
    return vec4<f32>(in.color.rgb * light, 1.0);
}

const KEY_LIGHT_STRENGTH: f32 = 0.45;
const HEADLIGHT_STRENGTH: f32 = 0.45;
