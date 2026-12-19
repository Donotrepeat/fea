//! Offscreen wgpu renderer — task M4-03.
//!
//! Decision D16: the 3D scene is rendered into an *offscreen* wgpu texture
//! (color + depth, 4× MSAA with a resolved target) and the resolved image is
//! shown as a plain egui image. All wgpu code in the workspace lives in this
//! module tree; panels and `app.rs` only talk to
//! [`crate::render::Viewport`].
//!
//! The device/queue are created here (own device, no swap chain — see the
//! task notes on eframe 0.37's `egui_wgpu` re-export, which we still use for
//! the `wgpu` crate itself via `eframe::egui_wgpu::wgpu`).
//!
//! Device loss: `on_uncaptured_error` sets a flag (logged once); the caller
//! ([`crate::render::Viewport`]) performs the documented single rebuild and
//! retry, then gives up with a placeholder panel.
//!
//! # Hover overlay (task M4-05, additive to M4-03)
//!
//! Instead of extending [`Renderer::render`]'s parameter list, the hovered
//! face is *uploaded* through [`Renderer::set_hover`] (a small vertex/index
//! buffer holding just that face's triangles, recolored by
//! `scene::brighten`) and drawn as a **second small draw** right after the
//! mesh, with a pipeline identical to the mesh pipeline except that it does
//! not write depth and tests `LessEqual` — coincident geometry wins over the
//! mesh without z-fighting, and parts of the face hidden behind other
//! geometry stay hidden. This keeps hover changes off the scene upload path
//! (no `scene_version` bump).

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use bytemuck::{Pod, Zeroable};
use fema_core::ids::EntityTag;
use tracing::{debug, warn};

use crate::camera::Camera;
use crate::glyphs::GlyphData;
use crate::render::{BACKGROUND, HoverOverlay, SceneData};
use crate::state::ViewSettings;

// D16: use eframe's re-exported wgpu (eframe 0.37 ↔ wgpu 30); never add a
// separate wgpu dependency.
use eframe::egui_wgpu::wgpu;

/// Color target format of the offscreen viewport.
///
/// Plain `Rgba8Unorm` (no sRGB target conversion): vertex/clear colors are
/// given and read back exactly as displayed, in gamma space.
const COLOR_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;
/// Depth format of the offscreen viewport (occlusion, no stencil needs).
const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth24Plus;
/// MSAA sample count (decision D16: 4×).
const SAMPLES: u32 = 4;

/// Fixed world-space key light direction: unit vector pointing FROM the
/// surface TOWARD the light. With +Z up this lights the model from above,
/// slightly from +X/−Y.
const KEY_LIGHT: [f32; 4] = {
    // normalize([0.45, -0.35, 0.82]) precomputed.
    let x = 0.450_079_f32;
    let y = -0.349_506_f32;
    let z = 0.821_921_f32;
    [x, y, z, 0.0]
};
/// Ambient light intensity added to both diffuse terms (mirrored in
/// `mesh.wgsl` as `AMBIENT`-equivalent uniform input).
const AMBIENT: f32 = 0.22;

/// How a wgpu adapter/device are created; kept so the renderer can rebuild
/// itself after device loss with the same configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RendererArgs {
    /// Backends to consider when requesting the adapter.
    pub backends: wgpu::Backends,
    /// Adapter power preference.
    pub power_preference: wgpu::PowerPreference,
}

impl Default for RendererArgs {
    fn default() -> Self {
        Self {
            backends: wgpu::Backends::all(),
            power_preference: wgpu::PowerPreference::LowPower,
        }
    }
}

impl RendererArgs {
    /// Arguments forcing the GL backend (useful for llvmpipe-based headless
    /// test environments).
    #[must_use]
    pub fn gl() -> Self {
        Self {
            backends: wgpu::Backends::GL,
            power_preference: wgpu::PowerPreference::LowPower,
        }
    }

    /// Arguments restricted to `backends`.
    #[must_use]
    pub fn with_backends(backends: wgpu::Backends) -> Self {
        Self {
            backends,
            power_preference: wgpu::PowerPreference::LowPower,
        }
    }
}

/// Which overlay layers a render pass draws (M4-25).
///
/// The normal interactive viewport draws every overlay
/// ([`OverlayFlags::default`]); viewport captures render once with
/// [`OverlayFlags::capture`] so hover/selection highlights and colored line
/// overlays never leak into exported images.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OverlayFlags {
    /// Draw the hovered-face highlight overlay (M4-05).
    pub hover: bool,
    /// Use the selection-highlighted mesh colors. When `false`, the renderer
    /// selects the selection-neutral capture color buffer if one was uploaded
    /// (and falls back to the normal colors when it was not).
    pub selection_highlight: bool,
    /// Draw colored line overlays: vector glyphs, streamlines and the
    /// undeformed original wireframe (M4-19/M4-20/M4-22).
    pub line_overlays: bool,
}

impl Default for OverlayFlags {
    fn default() -> Self {
        Self::all()
    }
}

impl OverlayFlags {
    /// Every overlay layer enabled (normal interactive rendering).
    #[must_use]
    pub const fn all() -> Self {
        Self {
            hover: true,
            selection_highlight: true,
            line_overlays: true,
        }
    }

    /// Overlay-free capture render (M4-25): hover highlight, selection
    /// highlight and colored line overlays are suppressed.
    #[must_use]
    pub const fn capture() -> Self {
        Self {
            hover: false,
            selection_highlight: false,
            line_overlays: false,
        }
    }
}

/// Which mesh color buffer a render pass selects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MeshColorSource {
    /// Display colors (including the selected-face highlight).
    Highlighted,
    /// Selection-neutral capture colors (M4-25).
    SelectionNeutral,
}

/// Pure selection helper for the capture flag: suppress the selection
/// highlight only when requested *and* a neutral color buffer exists.
fn mesh_color_source(flags: OverlayFlags, has_capture_colors: bool) -> MeshColorSource {
    if flags.selection_highlight || !has_capture_colors {
        MeshColorSource::Highlighted
    } else {
        MeshColorSource::SelectionNeutral
    }
}

/// Per-vertex CPU data of the lit triangle mesh (positions, normals, colors).
///
/// M4-18 uploads this into two GPU vertex buffers (geometry + colors) so
/// contour recolors update only the color buffer; [`MeshVertex::LAYOUT`]
/// remains the interleaved CPU layout description.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
pub struct MeshVertex {
    /// Position in model units.
    pub position: [f32; 3],
    /// Unit normal; zero for degenerate faces.
    pub normal: [f32; 3],
    /// Vertex color (sRGB components in 0..1).
    pub color: [f32; 3],
}

impl MeshVertex {
    /// Vertex attribute layout matching `mesh.wgsl`.
    pub const LAYOUT: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<MeshVertex>() as u64,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &[
            // @location(0) position: vec3<f32>
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 0,
                shader_location: 0,
            },
            // @location(1) normal: vec3<f32>
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 12,
                shader_location: 1,
            },
            // @location(2) color: vec3<f32>
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 24,
                shader_location: 2,
            },
        ],
    };
}

/// GPU vertex data of the triangle mesh geometry (position + normal).
///
/// The main mesh and hover overlay split geometry and color into two vertex
/// buffers (M4-18 fast color path): this buffer holds positions/normals and
/// the color buffer below holds only colors, so a contour recolor uploads
/// only the color buffer (`queue.write_buffer`) without rebuilding or
/// touching geometry/index buffers.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
struct GeometryVertex {
    /// Position in model units.
    position: [f32; 3],
    /// Unit normal; zero for degenerate faces.
    normal: [f32; 3],
}

impl GeometryVertex {
    /// Vertex attribute layout matching `mesh.wgsl` locations 0 and 1.
    const LAYOUT: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<GeometryVertex>() as u64,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &[
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 0,
                shader_location: 0,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 12,
                shader_location: 1,
            },
        ],
    };
}

/// GPU vertex data of the triangle mesh colors. Kept in its own buffer so
/// [`Renderer::update_vertex_colors`] can rewrite only colors.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
struct ColorVertex {
    /// Vertex color (sRGB components in 0..1).
    color: [f32; 3],
}

impl ColorVertex {
    /// Vertex attribute layout matching `mesh.wgsl` location 2.
    const LAYOUT: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<ColorVertex>() as u64,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &[wgpu::VertexAttribute {
            format: wgpu::VertexFormat::Float32x3,
            offset: 0,
            shader_location: 2,
        }],
    };
}

/// Per-vertex data of the edge lines (layout must match `lines.wgsl`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
pub struct LineVertex {
    /// Position in model units.
    pub position: [f32; 3],
}

impl LineVertex {
    /// Vertex attribute layout matching `lines.wgsl`.
    pub const LAYOUT: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<LineVertex>() as u64,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &[wgpu::VertexAttribute {
            format: wgpu::VertexFormat::Float32x3,
            offset: 0,
            shader_location: 0,
        }],
    };
}

/// Per-vertex position + sRGB color of the colored line overlay (M4-20/M4-22:
/// vector glyphs, streamlines and the original wireframe). Layout matches the
/// `vs_colored` entry point of `lines.wgsl`.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
pub struct ColoredLineVertex {
    /// Position in model units.
    pub position: [f32; 3],
    /// sRGB color components in 0..1 plus alpha.
    pub color: [f32; 4],
}

impl ColoredLineVertex {
    /// Vertex attribute layout matching `vs_colored` in `lines.wgsl`.
    pub const LAYOUT: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<ColoredLineVertex>() as u64,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &[
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 0,
                shader_location: 0,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x4,
                offset: 12,
                shader_location: 1,
            },
        ],
    };
}

/// Uniform data of `mesh.wgsl` (112 bytes, WGSL `MeshUniforms`).
#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct MeshUniforms {
    /// Column-major world→clip matrix.
    view_proj: [[f32; 4]; 4],
    /// xyz = eye position, w unused.
    eye: [f32; 4],
    /// xyz = key-light direction, w unused.
    key_light: [f32; 4],
    /// x = ambient intensity; y..w unused (keeps the WGSL block aligned).
    light: [f32; 4],
}

/// Uniform data of `lines.wgsl` (112 bytes, WGSL `LineUniforms`).
#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct LineUniforms {
    /// Column-major world→clip matrix.
    view_proj: [[f32; 4]; 4],
    /// rgb = line color, a = opacity.
    color: [f32; 4],
    /// xyz = eye position, w unused.
    eye: [f32; 4],
}

/// GPU vertex/index buffers of one drawable.
struct Drawable {
    vertex: wgpu::Buffer,
    /// Separate color vertex buffer (mesh and hover overlay only; lines use
    /// the uniform line color).
    color: Option<wgpu::Buffer>,
    /// Optional selection-neutral color buffer used by overlay-free captures
    /// (M4-25; mesh only).
    capture_color: Option<wgpu::Buffer>,
    index: wgpu::Buffer,
    /// Number of indices to draw.
    count: u32,
    /// Number of vertices in `color` (used to validate in-place color
    /// updates).
    vertex_count: usize,
}

/// Inputs of the last successful [`Renderer::render`] call, reused by the
/// fresh overlay-free capture path (M4-25).
struct RenderInputs {
    camera: Camera,
    view: ViewSettings,
    size: [u32; 2],
}

/// Offscreen render targets for one viewport size.
struct RenderTarget {
    size: [u32; 2],
    /// 4× MSAA color attachment.
    msaa: wgpu::TextureView,
    /// Resolved (1×) color texture, copied into the egui image.
    resolved_texture: wgpu::Texture,
    resolved: wgpu::TextureView,
    depth: wgpu::TextureView,
    /// MAP_READ buffer receiving the resolved image (row-aligned copies).
    readback: wgpu::Buffer,
    /// Bytes per row in `readback` (padded to 256).
    pitch: u32,
}

/// The offscreen wgpu 3D renderer.
///
/// Owns its device/queue and everything wgpu. Create via [`Renderer::new`],
/// upload a [`SceneData`] with [`Renderer::upload`] and render with
/// [`Renderer::render`]; the resolved image is shown through an egui texture
/// and identified by the returned [`egui::TextureId`].
pub struct Renderer {
    args: RendererArgs,
    device: wgpu::Device,
    queue: wgpu::Queue,
    mesh_pipeline: wgpu::RenderPipeline,
    lines_pipeline: wgpu::RenderPipeline,
    /// Colored line overlay pipeline (M4-20/M4-22): same uniforms as the
    /// edge-line pipeline, per-vertex color attribute.
    colored_lines_pipeline: wgpu::RenderPipeline,
    /// Hover overlay pipeline (M4-05): the mesh pipeline without depth
    /// writes and with `LessEqual` testing, so the hovered face's triangles
    /// draw on top of the coincident mesh geometry.
    hover_pipeline: wgpu::RenderPipeline,
    mesh_bind_group: wgpu::BindGroup,
    lines_bind_group: wgpu::BindGroup,
    mesh_uniforms: wgpu::Buffer,
    lines_uniforms: wgpu::Buffer,
    /// Uploaded scene (triangle) buffers; `None` when the scene has no triangles.
    mesh: Option<Drawable>,
    /// Uploaded edge-line buffers; `None` when the scene has no lines.
    lines: Option<Drawable>,
    /// Uploaded colored line overlay (glyphs, streamlines, original
    /// wireframe); `None` when no overlay is active.
    overlay_lines: Option<Drawable>,
    /// Uploaded hover-overlay buffers (M4-05); `None` without a hovered face.
    hover: Option<Drawable>,
    /// Face id of the uploaded hover overlay (for bookkeeping/debug).
    hover_face: Option<EntityTag>,
    /// Line color from the last [`Renderer::upload`].
    line_color: [f32; 3],
    /// Render targets for the current size, rebuilt on resize.
    target: Option<RenderTarget>,
    /// Set by the uncaptured-error handler; a single rebuild is attempted.
    gpu_error: Arc<AtomicBool>,
    /// egui copy of the last resolved frame.
    texture: Option<egui::TextureHandle>,
    /// CPU copy of the last resolved frame (tests, egui fallback display).
    last_image: Option<egui::ColorImage>,
    /// Camera/view/size of the last successful interactive render, used to
    /// re-render fresh overlay-free captures without mutating the viewport.
    last_render: Option<RenderInputs>,
    /// Reused staging storage for in-place position updates (M4-19 fast
    /// path): holds the interleaved `GeometryVertex` rows written to the
    /// mesh vertex buffer each animation frame.
    geometry_scratch: Vec<GeometryVertex>,
}

impl Renderer {
    /// Creates the offscreen renderer: adapter + device/queue, pipelines and
    /// an empty scene.
    ///
    /// # Errors
    /// [`anyhow::Error`] describing why no suitable GPU backend was found or
    /// why the device request failed (callers degrade to a placeholder panel;
    /// no GPU code elsewhere may be touched afterwards).
    pub fn new(args: RendererArgs) -> anyhow::Result<Self> {
        let mut instance_descriptor = wgpu::InstanceDescriptor::new_without_display_handle();
        instance_descriptor.backends = args.backends;
        let instance = wgpu::Instance::new(instance_descriptor);
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: args.power_preference,
            force_fallback_adapter: false,
            compatible_surface: None,
            apply_limit_buckets: false,
        }))
        .map_err(|err| anyhow::anyhow!("no wgpu adapter available: {err}"))?;
        let info = adapter.get_info();
        debug!(backend = ?info.backend, device = %info.name, "wgpu adapter selected");

        let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
            label: Some("fema-gui device"),
            required_features: wgpu::Features::empty(),
            required_limits: wgpu::Limits::default(),
            experimental_features: wgpu::ExperimentalFeatures::disabled(),
            memory_hints: wgpu::MemoryHints::default(),
            trace: wgpu::Trace::Off,
        }))
        .map_err(|err| anyhow::anyhow!("wgpu device request failed: {err}"))?;

        // Device-loss / error bookkeeping: any uncaptured error is logged once
        // and flags the renderer so the owner rebuilds it (single retry).
        let gpu_error = Arc::new(AtomicBool::new(false));
        let handler_flag = Arc::clone(&gpu_error);
        device.on_uncaptured_error(Arc::new(move |err| {
            // Only the first error is logged; the flag is sticky either way.
            if !handler_flag.swap(true, Ordering::Relaxed) {
                warn!(error = %err, "wgpu device error; the renderer will be rebuilt");
            }
        }));

        let mesh_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("fema mesh shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("mesh.wgsl").into()),
        });
        let lines_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("fema lines shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("lines.wgsl").into()),
        });

        let mesh_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("fema mesh uniforms layout"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: wgpu::BufferSize::new(
                        std::mem::size_of::<MeshUniforms>() as u64
                    ),
                },
                count: None,
            }],
        });
        let lines_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("fema lines uniforms layout"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: wgpu::BufferSize::new(
                        std::mem::size_of::<LineUniforms>() as u64
                    ),
                },
                count: None,
            }],
        });

        let mesh_uniforms = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("fema mesh uniforms"),
            size: std::mem::size_of::<MeshUniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let lines_uniforms = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("fema lines uniforms"),
            size: std::mem::size_of::<LineUniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let mesh_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("fema mesh bind group"),
            layout: &mesh_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: mesh_uniforms.as_entire_binding(),
            }],
        });
        let lines_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("fema lines bind group"),
            layout: &lines_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: lines_uniforms.as_entire_binding(),
            }],
        });

        let mesh_pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("fema mesh pipeline layout"),
            bind_group_layouts: &[Some(&mesh_layout)],
            immediate_size: 0,
        });
        let lines_pipeline_layout =
            device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("fema lines pipeline layout"),
                bind_group_layouts: &[Some(&lines_layout)],
                immediate_size: 0,
            });

        let mesh_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("fema mesh pipeline"),
            layout: Some(&mesh_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &mesh_shader,
                entry_point: Some("vs_main"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[Some(GeometryVertex::LAYOUT), Some(ColorVertex::LAYOUT)],
            },
            fragment: Some(wgpu::FragmentState {
                module: &mesh_shader,
                entry_point: Some("fs_main"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: COLOR_FORMAT,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::Less),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: SAMPLES,
                ..wgpu::MultisampleState::default()
            },
            multiview_mask: None,
            cache: None,
        });

        let lines_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("fema lines pipeline"),
            layout: Some(&lines_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &lines_shader,
                entry_point: Some("vs_main"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[Some(LineVertex::LAYOUT)],
            },
            fragment: Some(wgpu::FragmentState {
                module: &lines_shader,
                entry_point: Some("fs_main"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: COLOR_FORMAT,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::LineList,
                ..wgpu::PrimitiveState::default()
            },
            // Drawn over the surface: test but never write depth.
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: SAMPLES,
                ..wgpu::MultisampleState::default()
            },
            multiview_mask: None,
            cache: None,
        });

        let colored_lines_pipeline =
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("fema colored lines pipeline"),
                layout: Some(&lines_pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &lines_shader,
                    entry_point: Some("vs_colored"),
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                    buffers: &[Some(ColoredLineVertex::LAYOUT)],
                },
                fragment: Some(wgpu::FragmentState {
                    module: &lines_shader,
                    entry_point: Some("fs_colored"),
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: COLOR_FORMAT,
                        blend: None,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::LineList,
                    ..wgpu::PrimitiveState::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: DEPTH_FORMAT,
                    depth_write_enabled: Some(false),
                    depth_compare: Some(wgpu::CompareFunction::LessEqual),
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: SAMPLES,
                    ..wgpu::MultisampleState::default()
                },
                multiview_mask: None,
                cache: None,
            });

        // Hover overlay pipeline (M4-05): same shader/layout/uniforms as the
        // mesh pipeline, but without depth writes and with `LessEqual` so
        // the coincident hovered-face triangles win the depth test.
        let hover_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("fema hover overlay pipeline"),
            layout: Some(&mesh_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &mesh_shader,
                entry_point: Some("vs_main"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[Some(GeometryVertex::LAYOUT), Some(ColorVertex::LAYOUT)],
            },
            fragment: Some(wgpu::FragmentState {
                module: &mesh_shader,
                entry_point: Some("fs_main"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: COLOR_FORMAT,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: SAMPLES,
                ..wgpu::MultisampleState::default()
            },
            multiview_mask: None,
            cache: None,
        });

        Ok(Self {
            args,
            device,
            queue,
            mesh_pipeline,
            lines_pipeline,
            colored_lines_pipeline,
            hover_pipeline,
            mesh_bind_group,
            lines_bind_group,
            mesh_uniforms,
            lines_uniforms,
            mesh: None,
            lines: None,
            overlay_lines: None,
            hover: None,
            hover_face: None,
            line_color: [0.1, 0.1, 0.1],
            target: None,
            gpu_error,
            texture: None,
            last_image: None,
            last_render: None,
            geometry_scratch: Vec::new(),
        })
    }

    /// Whether an uncaptured GPU error occurred (the owner rebuilds once).
    pub fn has_gpu_error(&self) -> bool {
        self.gpu_error.load(Ordering::Relaxed)
    }

    /// Arguments this renderer was created with (used for the rebuild).
    pub fn args(&self) -> RendererArgs {
        self.args
    }

    /// The CPU copy of the last resolved frame, if any.
    #[must_use]
    pub fn last_image(&self) -> Option<&egui::ColorImage> {
        self.last_image.as_ref()
    }

    /// The egui texture id of the last resolved frame, if any.
    #[must_use]
    pub fn texture_id(&self) -> Option<egui::TextureId> {
        self.texture.as_ref().map(egui::TextureHandle::id)
    }

    /// Uploads (replaces) the whole scene into GPU vertex/index buffers.
    ///
    /// Called once per `scene_version` bump (contracts §16); uploads are rare
    /// so buffers are simply recreated at the required size.
    pub fn upload(&mut self, scene: &SceneData) {
        debug_assert!(
            scene.is_consistent(),
            "SceneData indices must be in range (check before upload)"
        );
        self.line_color = scene.line_color;

        // Split the parallel per-vertex arrays into the geometry and color
        // vertex buffers of the mesh pipeline (M4-18: colors can then be
        // updated in place without touching positions/normals/indices).
        let geometry: Vec<GeometryVertex> = scene
            .positions
            .iter()
            .zip(&scene.normals)
            .map(|(&position, &normal)| GeometryVertex { position, normal })
            .collect();
        let colors: Vec<ColorVertex> = scene
            .colors
            .iter()
            .map(|&color| ColorVertex { color })
            .collect();
        let capture_colors: Option<Vec<ColorVertex>> = scene
            .capture_colors
            .as_ref()
            .filter(|colors| colors.len() == scene.positions.len())
            .map(|colors| colors.iter().map(|&color| ColorVertex { color }).collect());
        let line_vertices: Vec<LineVertex> = scene
            .line_positions
            .iter()
            .map(|&position| LineVertex { position })
            .collect();

        self.mesh = Self::create_drawable(
            &self.device,
            "mesh",
            bytemuck::cast_slice(&geometry),
            Some(bytemuck::cast_slice(&colors)),
            capture_colors.as_deref().map(bytemuck::cast_slice),
            bytemuck::cast_slice(&scene.indices),
        );
        self.lines = Self::create_drawable(
            &self.device,
            "lines",
            bytemuck::cast_slice(&line_vertices),
            None,
            None,
            bytemuck::cast_slice(&scene.line_indices),
        );
        debug!(
            triangles = scene.indices.len() / 3,
            lines = scene.line_indices.len() / 2,
            "scene uploaded to the renderer"
        );
    }

    /// Updates only the per-vertex color buffer of the uploaded scene mesh
    /// (task M4-18 contour fast path): geometry, normals, indices and the
    /// edge/hover buffers stay untouched.
    ///
    /// Returns `true` when the colors were written; `false` when no mesh is
    /// uploaded or `colors.len()` does not match the uploaded vertex count
    /// (the caller then falls back to a full [`Renderer::upload`]).
    pub fn update_vertex_colors(&mut self, colors: &[[f32; 3]]) -> bool {
        self.update_vertex_colors_with_capture(colors, None)
    }

    /// [`Renderer::update_vertex_colors`] with optional selection-neutral
    /// capture colors (M4-25). `capture_colors` replaces the mesh's capture
    /// color buffer (created on demand) or clears it when `None`, while the
    /// display colors keep the selection highlight.
    ///
    /// Returns `true` only when every provided buffer was written; length
    /// mismatches leave all uploaded colors unchanged and return `false`.
    pub fn update_vertex_colors_with_capture(
        &mut self,
        colors: &[[f32; 3]],
        capture_colors: Option<&[[f32; 3]]>,
    ) -> bool {
        let Self {
            device,
            queue,
            mesh,
            ..
        } = self;
        let Some(mesh) = mesh.as_mut() else {
            return false;
        };
        if colors.len() != mesh.vertex_count {
            warn!(
                expected = mesh.vertex_count,
                actual = colors.len(),
                "vertex color update has the wrong length; keeping the uploaded colors"
            );
            return false;
        }
        if capture_colors.is_some_and(|capture| capture.len() != mesh.vertex_count) {
            warn!(
                expected = mesh.vertex_count,
                actual = capture_colors.map_or(0, |capture| capture.len()),
                "capture color update has the wrong length; keeping the uploaded colors"
            );
            return false;
        }
        let Some(color_buffer) = mesh.color.as_ref() else {
            return false;
        };
        queue.write_buffer(color_buffer, 0, bytemuck::cast_slice(colors));
        match capture_colors {
            Some(capture) => {
                let bytes: &[u8] = bytemuck::cast_slice(capture);
                match mesh.capture_color.as_ref() {
                    Some(buffer) => queue.write_buffer(buffer, 0, bytes),
                    None => {
                        mesh.capture_color = Some(Self::buffer_with_data(
                            &*device,
                            "fema mesh capture colors",
                            bytes,
                            wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                        ));
                    }
                }
            }
            None => mesh.capture_color = None,
        }
        debug!(vertices = colors.len(), "vertex colors updated in place");
        true
    }

    /// Rewrites only the uploaded scene's vertex positions/normals (and the
    /// edge-line positions) in place (M4-19 animation fast path): colors,
    /// indices and all other buffers stay untouched; the existing GPU
    /// buffers are written via `queue.write_buffer`, never recreated. The
    /// interleaved `GeometryVertex` layout (position + normal, stride 24)
    /// is identical to [`Renderer::upload`]'s.
    ///
    /// Returns `true` when the buffers were written; `false` when no mesh
    /// is uploaded or the lengths do not match the uploaded buffers (the
    /// caller then falls back to a full [`Renderer::upload`]).
    pub fn update_vertex_positions(
        &mut self,
        positions: &[[f32; 3]],
        normals: &[[f32; 3]],
        line_positions: &[[f32; 3]],
    ) -> bool {
        let Some(mesh) = self.mesh.as_ref() else {
            return false;
        };
        if positions.len() != mesh.vertex_count {
            warn!(
                expected = mesh.vertex_count,
                actual = positions.len(),
                "vertex position update has the wrong length; keeping the uploaded geometry"
            );
            return false;
        }
        if normals.len() != positions.len() {
            warn!(
                expected = positions.len(),
                actual = normals.len(),
                "vertex position update has mismatched normals; keeping the uploaded geometry"
            );
            return false;
        }
        // The edge-line buffer must exist and have the exact byte size the
        // new line positions would occupy; anything else needs a full
        // upload (indices/colors are not touched here, so the counts must
        // already agree).
        if !line_positions.is_empty() {
            let expected = (line_positions.len() * std::mem::size_of::<LineVertex>()) as u64;
            let size_matches = self
                .lines
                .as_ref()
                .is_some_and(|lines| lines.vertex.size() == expected);
            if !size_matches {
                warn!(
                    expected_bytes = expected,
                    "vertex position update has no matching line buffer; keeping the uploaded geometry"
                );
                return false;
            }
        }
        // Staging rows are reused across frames (no per-frame allocation
        // beyond the first); the mesh vertex buffer has COPY_DST (see
        // `create_drawable`) so a write does not recreate it.
        self.geometry_scratch.clear();
        self.geometry_scratch.extend(
            positions
                .iter()
                .zip(normals)
                .map(|(&position, &normal)| GeometryVertex { position, normal }),
        );
        let vertex = &mesh.vertex;
        self.queue
            .write_buffer(vertex, 0, bytemuck::cast_slice(&self.geometry_scratch));
        if !line_positions.is_empty()
            && let Some(lines) = self.lines.as_ref()
        {
            let bytes: &[u8] = bytemuck::cast_slice(line_positions);
            self.queue.write_buffer(&lines.vertex, 0, bytes);
        }
        debug!(
            vertices = positions.len(),
            "vertex positions updated in place"
        );
        true
    }

    /// Uploads the hovered-face overlay (task M4-05, additive to M4-03).
    ///
    /// `None` clears the overlay. The overlay is a *separate small buffer*
    /// (only the hovered face's triangles), so a hover change does not
    /// re-upload the scene: the caller updates it between
    /// [`Renderer::upload`]s and [`Renderer::render`] draws it after the
    /// mesh. The buffers are rebuilt here every call (a face has at most a
    /// few hundred triangles, so the upload is trivial).
    pub fn set_hover(&mut self, overlay: Option<&HoverOverlay>) {
        self.hover_face = overlay.map(|o| o.face);
        self.hover = overlay.and_then(|o| {
            let geometry: Vec<GeometryVertex> = o
                .vertices
                .iter()
                .map(|v| GeometryVertex {
                    position: v.position,
                    normal: v.normal,
                })
                .collect();
            let colors: Vec<ColorVertex> = o
                .vertices
                .iter()
                .map(|v| ColorVertex { color: v.color })
                .collect();
            Self::create_drawable(
                &self.device,
                "hover overlay",
                bytemuck::cast_slice(&geometry),
                Some(bytemuck::cast_slice(&colors)),
                None,
                bytemuck::cast_slice(&o.indices),
            )
        });
    }

    /// Uploads (or clears) the colored line overlay (M4-20/M4-22): vector
    /// glyphs, streamlines and/or the undeformed wireframe. Separate small
    /// buffer, drawn after the mesh/edges with the colored line pipeline.
    pub fn set_overlay_lines(&mut self, glyphs: Option<&GlyphData>) {
        self.overlay_lines = glyphs
            .filter(|glyphs| !glyphs.is_empty())
            .and_then(|glyphs| {
                let vertices: Vec<ColoredLineVertex> = glyphs
                    .line_vertices
                    .iter()
                    .enumerate()
                    .map(|(index, &position)| {
                        let color = glyphs.colors.get(index).copied().unwrap_or([255, 255, 255]);
                        ColoredLineVertex {
                            position,
                            color: [
                                f32::from(color[0]) / 255.0,
                                f32::from(color[1]) / 255.0,
                                f32::from(color[2]) / 255.0,
                                1.0,
                            ],
                        }
                    })
                    .collect();
                Self::create_drawable(
                    &self.device,
                    "overlay lines",
                    bytemuck::cast_slice(&vertices),
                    None,
                    None,
                    bytemuck::cast_slice(&glyphs.indices),
                )
            });
    }

    /// Creates a vertex(+color)+index buffer set from raw bytes; `None` when
    /// there are no indices to draw.
    fn create_drawable(
        device: &wgpu::Device,
        label: &str,
        vertex_data: &[u8],
        color_data: Option<&[u8]>,
        capture_color_data: Option<&[u8]>,
        index_data: &[u8],
    ) -> Option<Drawable> {
        if index_data.is_empty() {
            return None;
        }
        // COPY_DST so the animation fast path can rewrite positions in place
        // (`queue.write_buffer`) instead of recreating the buffers.
        let vertex = Self::buffer_with_data(
            device,
            &format!("fema {label} vertices"),
            vertex_data,
            wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
        );
        let color = color_data.map(|data| {
            Self::buffer_with_data(
                device,
                &format!("fema {label} colors"),
                data,
                wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            )
        });
        let capture_color = capture_color_data.map(|data| {
            Self::buffer_with_data(
                device,
                &format!("fema {label} capture colors"),
                data,
                wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            )
        });
        let index = Self::buffer_with_data(
            device,
            &format!("fema {label} indices"),
            index_data,
            wgpu::BufferUsages::INDEX,
        );
        let vertex_count = color_data.map_or(0, |data| data.len() / 12);
        Some(Drawable {
            vertex,
            color,
            capture_color,
            index,
            count: index_data.len() as u32 / 4, // u32 indices
            vertex_count,
        })
    }

    /// Creates a mapped buffer, fills it with `data` and unmaps it.
    fn buffer_with_data(
        device: &wgpu::Device,
        label: &str,
        data: &[u8],
        usage: wgpu::BufferUsages,
    ) -> wgpu::Buffer {
        let buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(label),
            size: data.len() as u64,
            usage,
            mapped_at_creation: true,
        });
        match buffer.get_mapped_range_mut(..) {
            Ok(mut view) => view.copy_from_slice(data),
            Err(err) => warn!(label, error = %err, "mapping a freshly created buffer failed"),
        }
        buffer.unmap();
        buffer
    }

    /// Renders the scene at `size` physical pixels and shows the resolved
    /// image as an egui texture; returns its [`egui::TextureId`].
    ///
    /// The camera matrices come from [`Camera::view_matrix`] /
    /// [`Camera::projection`] (f32, +Z up). `view.show_edges` toggles the
    /// edge lines. The whole frame is a GPU round trip (blocking readback),
    /// so callers render only when camera / scene version / view settings /
    /// size changed.
    ///
    /// Returns `None` when the device errored (the owner rebuilds once) —
    /// zero-sized viewports are filtered by the owner before this call.
    pub fn render(
        &mut self,
        ctx: &egui::Context,
        camera: &Camera,
        view: &ViewSettings,
        size: [u32; 2],
    ) -> Option<egui::TextureId> {
        if self.gpu_error.load(Ordering::Relaxed) {
            return None;
        }
        let matches = self
            .target
            .as_ref()
            .is_some_and(|target| target.size == size);
        if !matches {
            self.target = Some(Self::create_targets(&self.device, size));
        }
        let image = {
            let target = self.target.as_ref().expect("targets created above");
            self.render_pass(target, camera, view, size, OverlayFlags::all())
                .ok()?
        };
        self.last_render = Some(RenderInputs {
            camera: *camera,
            view: view.clone(),
            size,
        });
        self.last_image = Some(image.clone());
        Some(Self::show(&mut self.texture, ctx, image))
    }

    /// Renders a fresh overlay-free frame for viewport capture (M4-25) and
    /// returns its CPU image without changing the interactive viewport state.
    ///
    /// Uses the camera, view settings and pixel size of the last successful
    /// [`Renderer::render`] call, re-renders the currently uploaded scene with
    /// [`OverlayFlags::capture`] into a temporary offscreen target (hover
    /// highlight, selection highlight and colored line overlays suppressed)
    /// and reads it back. The existing [`Renderer::last_image`], egui texture,
    /// hover/overlay buffers and interactive render settings are left
    /// untouched, so a capture neither shows stale frames nor disturbs the
    /// on-screen viewport or later interactive renders.
    ///
    /// # Errors
    /// Returns an error when no frame has been rendered yet, when the GPU
    /// render or readback fails (the renderer is flagged for the documented
    /// rebuild), or when the captured size is empty.
    pub fn capture_image(&self) -> anyhow::Result<egui::ColorImage> {
        let Some(inputs) = self.last_render.as_ref() else {
            anyhow::bail!(
                "the viewport has not rendered a frame yet; wait until the 3D view is visible \
                 before exporting"
            );
        };
        if self.gpu_error.load(Ordering::Relaxed) {
            anyhow::bail!(
                "the GPU viewport renderer reported an error; the viewport will be rebuilt"
            );
        }
        if inputs.size[0] == 0 || inputs.size[1] == 0 {
            anyhow::bail!(
                "the viewport image is empty ({}×{}); resize the window and try again",
                inputs.size[0],
                inputs.size[1]
            );
        }
        let target = Self::create_targets(&self.device, inputs.size);
        self.render_pass(
            &target,
            &inputs.camera,
            &inputs.view,
            inputs.size,
            OverlayFlags::capture(),
        )
        .map_err(|err| anyhow::anyhow!("rendering an overlay-free viewport capture failed: {err}"))
    }

    /// Records, submits and reads back one offscreen render pass with the
    /// selected overlay flags. Shared by the interactive [`Renderer::render`]
    /// path and the fresh overlay-free [`Renderer::capture_image`] path.
    fn render_pass(
        &self,
        target: &RenderTarget,
        camera: &Camera,
        view: &ViewSettings,
        size: [u32; 2],
        overlays: OverlayFlags,
    ) -> Result<egui::ColorImage, String> {
        let device = &self.device;
        let queue = &self.queue;
        let aspect = size[0] as f32 / size[1] as f32;
        let view_proj = camera.projection(aspect) * camera.view_matrix();

        queue.write_buffer(
            &self.mesh_uniforms,
            0,
            bytemuck::bytes_of(&MeshUniforms {
                view_proj: view_proj.to_cols_array_2d(),
                eye: camera.eye().extend(0.0).to_array(),
                key_light: KEY_LIGHT,
                light: [AMBIENT, 0.0, 0.0, 0.0],
            }),
        );
        queue.write_buffer(
            &self.lines_uniforms,
            0,
            bytemuck::bytes_of(&LineUniforms {
                view_proj: view_proj.to_cols_array_2d(),
                color: [
                    self.line_color[0],
                    self.line_color[1],
                    self.line_color[2],
                    1.0,
                ],
                eye: camera.eye().extend(0.0).to_array(),
            }),
        );

        let clear = wgpu::Color {
            r: f64::from(BACKGROUND[0]),
            g: f64::from(BACKGROUND[1]),
            b: f64::from(BACKGROUND[2]),
            a: 1.0,
        };

        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("fema viewport encoder"),
        });
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("fema viewport pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &target.msaa,
                    depth_slice: None,
                    resolve_target: Some(&target.resolved),
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(clear),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &target.depth,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });

            if let Some(mesh) = &self.mesh {
                pass.set_pipeline(&self.mesh_pipeline);
                pass.set_bind_group(0, Some(&self.mesh_bind_group), &[]);
                pass.set_vertex_buffer(0, mesh.vertex.slice(..));
                let colors = match mesh_color_source(overlays, mesh.capture_color.is_some()) {
                    MeshColorSource::SelectionNeutral => {
                        mesh.capture_color.as_ref().or(mesh.color.as_ref())
                    }
                    MeshColorSource::Highlighted => mesh.color.as_ref(),
                };
                if let Some(colors) = colors {
                    pass.set_vertex_buffer(1, colors.slice(..));
                }
                pass.set_index_buffer(mesh.index.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..mesh.count, 0, 0..1);
            }
            // Hover overlay (M4-05): the hovered face's triangles on top of
            // the mesh (no depth write, LessEqual — see the module docs).
            if overlays.hover
                && let Some(hover) = &self.hover
            {
                pass.set_pipeline(&self.hover_pipeline);
                pass.set_bind_group(0, Some(&self.mesh_bind_group), &[]);
                pass.set_vertex_buffer(0, hover.vertex.slice(..));
                if let Some(colors) = &hover.color {
                    pass.set_vertex_buffer(1, colors.slice(..));
                }
                pass.set_index_buffer(hover.index.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..hover.count, 0, 0..1);
            }
            if view.show_edges
                && let Some(lines) = &self.lines
            {
                pass.set_pipeline(&self.lines_pipeline);
                pass.set_bind_group(0, Some(&self.lines_bind_group), &[]);
                pass.set_vertex_buffer(0, lines.vertex.slice(..));
                pass.set_index_buffer(lines.index.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..lines.count, 0, 0..1);
            }
            // Colored overlay lines (M4-20/M4-22): glyphs, streamlines and
            // optional original wireframe; drawn unless suppressed (capture).
            if overlays.line_overlays
                && let Some(overlay) = &self.overlay_lines
            {
                pass.set_pipeline(&self.colored_lines_pipeline);
                pass.set_bind_group(0, Some(&self.lines_bind_group), &[]);
                pass.set_vertex_buffer(0, overlay.vertex.slice(..));
                pass.set_index_buffer(overlay.index.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..overlay.count, 0, 0..1);
            }
        }
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &target.resolved_texture,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &target.readback,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(target.pitch),
                    rows_per_image: Some(size[1]),
                },
            },
            wgpu::Extent3d {
                width: size[0],
                height: size[1],
                depth_or_array_layers: 1,
            },
        );

        queue.submit(Some(encoder.finish()));
        if device.poll(wgpu::PollType::wait_indefinitely()).is_err() {
            // Device lost (or another async failure): flag + bail out; the
            // owner performs the documented single rebuild + retry.
            Self::flag_gpu_error(&self.gpu_error);
            return Err("GPU device failed while waiting for the offscreen render".to_owned());
        }

        match Self::readback(device, &target.readback, target.pitch, size) {
            Ok(image) => Ok(image),
            Err(err) => {
                warn!(error = %err, "viewport readback failed");
                Self::flag_gpu_error(&self.gpu_error);
                Err(err)
            }
        }
    }

    /// Renders the resolved image into an egui texture and returns its id.
    fn show(
        texture: &mut Option<egui::TextureHandle>,
        ctx: &egui::Context,
        image: egui::ColorImage,
    ) -> egui::TextureId {
        match texture {
            Some(handle) => handle.set(image.clone(), egui::TextureOptions::LINEAR),
            None => {
                *texture = Some(ctx.load_texture(
                    "fema viewport",
                    image.clone(),
                    egui::TextureOptions::LINEAR,
                ));
            }
        }
        texture
            .as_ref()
            .map(egui::TextureHandle::id)
            .expect("texture handle exists after show")
    }

    /// Maps the readback buffer and turns the padded rows into a
    /// [`egui::ColorImage`].
    fn readback(
        device: &wgpu::Device,
        readback: &wgpu::Buffer,
        pitch: u32,
        size: [u32; 2],
    ) -> Result<egui::ColorImage, String> {
        let slice = readback.slice(..);
        let (sender, receiver) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |result| {
            let _ignored = sender.send(result);
        });
        // The map request was enqueued after the submission poll above, so it
        // needs its own poll; `wait_indefinitely` blocks until the callback
        // has fired.
        if device.poll(wgpu::PollType::wait_indefinitely()).is_err() {
            return Err("device failed while mapping the readback buffer".to_owned());
        }
        match receiver
            .recv_timeout(std::time::Duration::from_secs(10))
            .map_err(|err| format!("readback mapping was not signalled: {err}"))?
        {
            Ok(()) => {}
            Err(err) => return Err(format!("readback map failed: {err}")),
        }

        let width = size[0] as usize;
        let height = size[1] as usize;
        let pitch = pitch as usize;
        let pixels = {
            let view = slice
                .get_mapped_range()
                .map_err(|err| format!("readback access failed: {err}"))?;
            let mut pixels = Vec::with_capacity(width * height);
            for row in 0..height {
                let start = row * pitch;
                for &[r, g, b, _] in view[start..start + width * 4].as_chunks::<4>().0 {
                    pixels.push(egui::Color32::from_rgb(r, g, b));
                }
            }
            pixels
        };
        readback.unmap();
        Ok(egui::ColorImage::new([width, height], pixels))
    }

    /// Builds the MSAA color + resolved color + depth targets and the
    /// row-aligned readback buffer for `size`.
    fn create_targets(device: &wgpu::Device, size: [u32; 2]) -> RenderTarget {
        let extent = wgpu::Extent3d {
            width: size[0],
            height: size[1],
            depth_or_array_layers: 1,
        };
        let msaa_texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("fema viewport msaa color"),
            size: extent,
            mip_level_count: 1,
            sample_count: SAMPLES,
            dimension: wgpu::TextureDimension::D2,
            format: COLOR_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let resolved_texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("fema viewport resolved color"),
            size: extent,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: COLOR_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let depth_texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("fema viewport depth"),
            size: extent,
            mip_level_count: 1,
            sample_count: SAMPLES,
            dimension: wgpu::TextureDimension::D2,
            format: DEPTH_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        // Copies require row pitch alignment to 256 bytes.
        let bytes_per_row = size[0] * 4;
        let pitch = bytes_per_row.div_ceil(256) * 256;
        let readback = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("fema viewport readback"),
            size: u64::from(pitch) * u64::from(size[1]),
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let resolved_view = resolved_texture.create_view(&wgpu::TextureViewDescriptor::default());
        RenderTarget {
            size,
            msaa: msaa_texture.create_view(&wgpu::TextureViewDescriptor::default()),
            resolved_texture,
            resolved: resolved_view,
            depth: depth_texture.create_view(&wgpu::TextureViewDescriptor::default()),
            readback,
            pitch,
        }
    }

    /// Marks the renderer as broken (first occurrence is logged).
    fn flag_gpu_error(gpu_error: &AtomicBool) {
        if !gpu_error.swap(true, Ordering::Relaxed) {
            warn!("wgpu device error during rendering; the renderer will be rebuilt");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One face of a unit cube as two outward-facing CCW triangles.
    #[cfg(feature = "test-wgpu")]
    fn quad_face(positions: &mut Vec<[f32; 3]>, indices: &mut Vec<u32>, corners: [[f32; 3]; 4]) {
        let base = positions.len() as u32;
        positions.extend_from_slice(&corners);
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    /// A unit cube [0,1]³ with outward triangles and per-node values.
    #[cfg(feature = "test-wgpu")]
    fn cube_scene() -> SceneData {
        let mut positions = Vec::new();
        let mut indices = Vec::new();
        for corners in [
            // -Z face
            [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            // +Z face
            [
                [0.0, 0.0, 1.0],
                [0.0, 1.0, 1.0],
                [1.0, 1.0, 1.0],
                [1.0, 0.0, 1.0],
            ],
            // -Y face
            [
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
            ],
            // +Y face
            [
                [0.0, 1.0, 0.0],
                [1.0, 1.0, 0.0],
                [1.0, 1.0, 1.0],
                [0.0, 1.0, 1.0],
            ],
            // -X face
            [
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 1.0, 1.0],
                [0.0, 0.0, 1.0],
            ],
            // +X face
            [
                [1.0, 0.0, 0.0],
                [1.0, 0.0, 1.0],
                [1.0, 1.0, 1.0],
                [1.0, 1.0, 0.0],
            ],
        ] {
            quad_face(&mut positions, &mut indices, corners);
        }
        let normals = crate::render::smooth_normals(&positions, &indices);
        // Per-vertex grayscale value from the x coordinate (all 24 vertices).
        let values: Vec<f64> = positions.iter().map(|p| 100.0 * f64::from(p[0])).collect();
        let scale = fema_post::viz::ColorScale {
            min: 0.0,
            max: 100.0,
            colormap: fema_post::viz::Colormap::Grayscale,
            bands: None,
        };
        let nodes: Vec<u32> = (0..positions.len() as u32).collect();
        // The 12 cube edges as a line list over 8 corner vertices (exercises
        // the lines pipeline, including the eye-push depth bias).
        let corners: Vec<[f32; 3]> = (0..8)
            .map(|i| {
                [
                    f32::from(i & 1 != 0),
                    f32::from(i & 2 != 0),
                    f32::from(i & 4 != 0),
                ]
            })
            .collect();
        let edges: &[usize] = &[
            0, 1, 2, 3, 4, 5, 6, 7, 0, 2, 1, 3, 4, 6, 5, 7, 0, 4, 1, 5, 2, 6, 3, 7,
        ];
        SceneData {
            normals,
            colors: crate::render::colors_from_nodal(&values, &nodes, &scale),
            capture_colors: None,
            positions,
            indices,
            line_positions: corners,
            line_indices: edges.iter().map(|&i| i as u32).collect(),
            line_color: [1.0, 0.0, 0.0],
            face_ranges: std::collections::BTreeMap::new(),
            bounds: fema_core::math::Aabb {
                min: [0.0; 3],
                max: [1.0, 1.0, 1.0],
            },
        }
    }
    /// Vertex/index buffers must have the documented strides and the uniform
    /// blocks must match the WGSL structs (112 / 96 bytes).
    #[test]
    fn vertex_and_uniform_layouts_match_wgsl() {
        assert_eq!(std::mem::size_of::<MeshVertex>(), 36);
        assert_eq!(std::mem::size_of::<GeometryVertex>(), 24);
        assert_eq!(std::mem::size_of::<ColorVertex>(), 12);
        assert_eq!(std::mem::size_of::<LineVertex>(), 12);
        assert_eq!(std::mem::size_of::<ColoredLineVertex>(), 28);
        assert_eq!(std::mem::size_of::<MeshUniforms>(), 112);
        assert_eq!(std::mem::size_of::<LineUniforms>(), 96);
        assert_eq!(MeshVertex::LAYOUT.array_stride, 36);
        assert_eq!(GeometryVertex::LAYOUT.array_stride, 24);
        assert_eq!(ColorVertex::LAYOUT.array_stride, 12);
        assert_eq!(LineVertex::LAYOUT.array_stride, 12);
        assert_eq!(ColoredLineVertex::LAYOUT.array_stride, 28);
    }

    /// M4-25: capture flags suppress every overlay layer, while the default
    /// interactive flags enable all of them; the selection helper uses the
    /// neutral color buffer only under capture flags and falls back cleanly
    /// when no capture colors exist.
    #[test]
    fn capture_flags_suppress_overlays_and_select_neutral_colors() {
        let all = OverlayFlags::all();
        assert!(all.hover && all.selection_highlight && all.line_overlays);
        assert_eq!(OverlayFlags::default(), all);

        let capture = OverlayFlags::capture();
        assert!(!capture.hover, "hover highlight must be suppressed");
        assert!(
            !capture.selection_highlight,
            "selection highlight must be suppressed"
        );
        assert!(!capture.line_overlays, "line overlays must be suppressed");
        assert_ne!(capture, all);

        assert_eq!(
            mesh_color_source(all, true),
            MeshColorSource::Highlighted,
            "interactive rendering keeps the selection highlight"
        );
        assert_eq!(mesh_color_source(all, false), MeshColorSource::Highlighted);
        assert_eq!(
            mesh_color_source(capture, true),
            MeshColorSource::SelectionNeutral,
            "capture rendering uses the selection-neutral colors"
        );
        assert_eq!(
            mesh_color_source(capture, false),
            MeshColorSource::Highlighted,
            "without capture colors capture falls back to the uploaded colors"
        );
    }

    /// GPU smoke test: renders the colored unit cube offscreen and asserts
    /// the result is a non-blank image; also writes it as a PNG.
    ///
    /// Gated behind `--features test-wgpu` (off by default): needs a working
    /// wgpu backend without a window. On CI machines with Mesa, run with
    /// `WGPU_BACKEND=gl` for llvmpipe. If the feature is enabled and no
    /// backend is available, the test fails with a clear message.
    #[test]
    #[cfg(feature = "test-wgpu")]
    fn headless_render_produces_a_non_blank_png() {
        // Show wgpu/tracing diagnostics when the test fails.
        let _ = tracing_subscriber::fmt()
            .with_max_level(tracing::Level::DEBUG)
            .with_test_writer()
            .try_init();

        let args = match std::env::var("WGPU_BACKEND").as_deref() {
            Ok("gl") | Ok("gles") => RendererArgs::gl(),
            Ok("vulkan") => RendererArgs::with_backends(wgpu::Backends::VULKAN),
            _ => RendererArgs::default(),
        };
        let mut renderer = Renderer::new(args).unwrap_or_else(|err| {
            panic!("test-wgpu needs a working wgpu backend (try WGPU_BACKEND=gl): {err}")
        });

        let scene = cube_scene();
        renderer.upload(&scene);

        let ctx = egui::Context::default();
        let camera = Camera {
            target: glam::Vec3::new(0.5, 0.5, 0.5),
            distance: 3.0,
            azimuth: 0.7,
            elevation: 0.4,
            ..Camera::default()
        };
        let view = ViewSettings::default();
        let size = [128_u32, 128];
        let texture_id = renderer
            .render(&ctx, &camera, &view, size)
            .expect("offscreen render must succeed");
        let _ = texture_id; // opaque egui handle; existence is the assertion

        let image = renderer
            .last_image()
            .expect("render must leave a CPU image");
        assert_eq!(image.size, size.map(|s| s as usize));
        assert_eq!(image.pixels.len(), 128 * 128);

        // Non-blank: at least one pixel differs clearly from the background.
        let background = [
            (BACKGROUND[0] * 255.0) as u8,
            (BACKGROUND[1] * 255.0) as u8,
            (BACKGROUND[2] * 255.0) as u8,
        ];
        let differing = image
            .pixels
            .iter()
            .filter(|px| {
                let [r, g, _, _] = px.to_array();
                r.abs_diff(background[0]) > 8 || g.abs_diff(background[1]) > 8
            })
            .count();
        assert!(
            differing > 100,
            "the cube should cover a good part of the viewport, got {differing} pixels"
        );

        // The edges (line_color = pure red) must be visible over the faces
        // (the eye-push depth bias prevents z-fighting).
        let red = image
            .pixels
            .iter()
            .filter(|px| {
                let [r, g, b, _] = px.to_array();
                r > 100 && u16::from(r) > 2 * u16::from(g) && u16::from(r) > 2 * u16::from(b)
            })
            .count();
        assert!(red > 10, "red mesh edges must be drawn, got {red} pixels");

        // Store the PNG so failures can be inspected (and the task criterion
        // "produces a non-blank PNG" is literally met).
        let path = std::env::temp_dir().join("fema-test-viewport.png");
        write_png(&path, image).expect("PNG encode must succeed");
    }

    /// Minimal RGBA8 PNG writer (png crate, no interlacing).
    #[cfg(feature = "test-wgpu")]
    fn write_png(path: &std::path::Path, image: &egui::ColorImage) -> anyhow::Result<()> {
        let file = std::fs::File::create(path)?;
        let mut writer = std::io::BufWriter::new(file);
        let mut encoder =
            png::Encoder::new(&mut writer, image.size[0] as u32, image.size[1] as u32);
        encoder.set_color(png::ColorType::Rgba);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header()?;
        let bytes: Vec<u8> = image.pixels.iter().flat_map(|px| px.to_array()).collect();
        writer.write_image_data(&bytes)?;
        Ok(())
    }
}
