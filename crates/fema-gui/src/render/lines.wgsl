// Line pipeline for the FEMA offscreen viewport (task M4-03).
//
// Draws mesh edges as 1 px line-list segments. Because the lines share their
// depth with the surface triangles, each vertex is pushed toward the camera
// eye by a small fraction of its eye distance; this keeps the offset
// proportional to depth and prevents z-fighting.

struct LineUniforms {
    view_proj: mat4x4<f32>,
    // rgb = line color (sRGB 0..1), a = opacity.
    color: vec4<f32>,
    // xyz = eye position in world space (model units).
    eye: vec4<f32>,
};

@group(0) @binding(0) var<uniform> uniforms: LineUniforms;

struct LineOut {
    @builtin(position) position: vec4<f32>,
    @location(0) color: vec4<f32>,
};

@vertex
fn vs_main(@location(0) position: vec3<f32>) -> LineOut {
    let to_eye = uniforms.eye.xyz - position;
    let distance = length(to_eye);
    // Push toward the eye by 0.05% of the eye distance (0 when degenerate):
    // `to_eye` has length `distance`, so `to_eye * 5.0e-4` scales with it.
    let offset = select(vec3<f32>(0.0), to_eye * 5.0e-4, distance > 0.0);

    var out: LineOut;
    out.position = uniforms.view_proj * vec4<f32>(position + offset, 1.0);
    out.color = uniforms.color;
    return out;
}

@fragment
fn fs_main(in: LineOut) -> @location(0) vec4<f32> {
    return in.color;
}


// Colored line pipeline (M4-20/M4-22): per-vertex sRGB color for vector
// glyphs, streamlines and the undeformed wireframe overlay.
struct ColoredLineIn {
    @location(0) position: vec3<f32>,
    @location(1) color: vec4<f32>,
};

struct ColoredLineOut {
    @builtin(position) position: vec4<f32>,
    @location(0) color: vec4<f32>,
};

@vertex
fn vs_colored(in: ColoredLineIn) -> ColoredLineOut {
    let to_eye = uniforms.eye.xyz - in.position;
    let distance = length(to_eye);
    // Same depth-proportional bias as `vs_main` (0.05% of the eye distance).
    let offset = select(vec3<f32>(0.0), to_eye * 5.0e-4, distance > 0.0);

    var out: ColoredLineOut;
    out.position = uniforms.view_proj * vec4<f32>(in.position + offset, 1.0);
    out.color = in.color;
    return out;
}

@fragment
fn fs_colored(in: ColoredLineOut) -> @location(0) vec4<f32> {
    return in.color;
}
