//! Desktop graphical user interface (milestone M4).

pub mod app;

pub mod camera;
pub use camera::Camera;

pub mod export;
pub use export::{capture_viewport, capture_viewport_with_watermark, use_in_report};

pub mod glyphs;
pub use glyphs::{
    GlyphData, MAX_GLYPHS, VECTOR_ACCENT, active_vector_field, active_vector_glyphs, build_glyphs,
    glyph_stride, merge_glyph_data, sampled_vertex_indices, vector_field_list,
};

pub mod jobs;
pub use jobs::{
    JobEvent, JobKind, JobOutput, JobResult, JobState, MAX_JOB_RESIDUALS, ResidualHistoryEntry,
    ResidualPoint, apply_event, poll, start, start_geometry_import, start_report_image,
};

pub mod panels;
pub use panels::analysis::{
    add_cfd_section, apply_every_n, default_cfd_spec, default_fluid_properties, expand_every_n,
    inapplicable_entries, panel_diagnostics, report_run_blocker, set_cfd_background_size,
    set_cfd_domain, set_cfd_flow, set_cfd_fluid, set_cfd_fluid_properties, set_cfd_layers,
    set_cfd_location_in_mesh, set_cfd_surface_level, set_cfd_turbulence, set_max_memory_mb,
    set_modal_fields, set_modal_free_free, set_output_times, set_pcg_max_iterations,
    set_pcg_tolerance, set_processes, set_solver_method, set_threads, set_transient_fields,
    solve_run_blocker, start_report_job, start_solve_job, switch_analysis_kind,
};
pub use panels::bcs_loads::{
    BcType, LoadType, add_bc, add_bc_from_selection, add_load, add_load_from_selection,
    bc_entry_diagnostics, bc_is_applicable, bc_label, bc_section_diagnostics, bc_types_for,
    default_bc_type, default_load_type, group_from_selection, group_names, load_entry_diagnostics,
    load_is_applicable, load_label, load_section_diagnostics, load_types_for, move_bc, move_load,
    preferred_group, remove_bc, remove_load, set_bc_group, set_bc_group_from_selection,
    set_bc_type, set_load_group, set_load_group_from_selection, set_load_type, set_pinned_dof,
    set_pinned_dofs,
};
pub use panels::cfd::{
    CFD_PIPELINE_BLOCKED_ON_M5_18, CfdValidationCache, LIVE_RESIDUAL_REPAINT_MS,
    cfd_case_diagnostics, cfd_plan_result, cfd_plan_summary, cfd_run_blocker, cfd_solver_for_kind,
    cfd_summary_cards, cfd_validation_cache_key, loaded_case_from_state, patch_kind_label,
    show_summary_cards, show_yplus_table, start_cfd_job, yplus_row,
};
pub use panels::groups::{
    GroupKind, GroupRow, add_group_from_selection_named, add_volume_group, delete_group,
    group_rows, next_group_name, rename_group, select_group, validate_group_name,
    volume_group_name,
};
pub use panels::log::format_log;
pub use panels::materials::{
    clear_inline, entry_diagnostics, is_volume_group, library_names, library_source,
    refresh_validation, remove_material, row_label, section_diagnostics, set_inline_from_library,
    set_inline_isotropic, set_inline_orthotropic, set_material_groups, set_material_name,
    set_orientation, toggle_material_group,
};
pub use panels::mesh::{
    FIXED_MESH_ORDER, add_refine_entry, default_mesh_spec, ensure_mesh_spec,
    geometry_import_blocker, mesh_quality_summary, mesh_run_blocker, refine_warnings,
    remove_refine_entry, set_mesh_optimize, set_mesh_size, set_refine_group, set_refine_size,
    set_refine_transition, start_geometry_import_job, start_mesh_job,
};
pub use panels::properties::{
    PanelKind, choose_geometry_dialog, choose_geometry_file, geometry_diagnostics, geometry_is_stl,
    geometry_settings_outdated, panel_for_selection, relativize_path, set_stl_feature_angle,
    set_stl_scale,
};
pub use panels::results::{
    ContourUnsupported, LEGEND_TICKS, MAGNITUDE_COMPONENT, active_contour_colors,
    active_contour_rejection, active_contour_scale, auto_scale_for_state, colormap_label,
    contour_bands, contour_color_scale, contour_colors, contour_component,
    contour_component_for_field, contour_controls, contour_field_support, deform_factor_for_state,
    deformation_animation_active, deformation_controls, deformation_field, deformed_skin_positions,
    export_controls, format_legend_value, legend_overlay, range_controls, selected_contour_field,
    set_auto_range, skin_displacements, toggle_auto_range,
};
pub use panels::validation::{SaveDecision, jump_target, run_validation, save_decision};

pub mod picking;
pub use picking::{ClipPlane, FacePicker, PickHit, apply_click};

pub mod plots;
pub use plots::{
    MAX_PLOT_POINTS, SERIES_PALETTE, downsample, force_history_has_data, force_plot, force_series,
    has_data, has_probe_data, log_transform_y, probe_plot, probe_series, residual_plot,
    residual_series, residuals_have_non_positive, series_color, toggle_probe,
};

pub mod render;
pub use render::{HoverOverlay, OverlayFlags, hover_overlay};

pub mod results_view;
pub use results_view::{
    contour_field_list_step, field_list, load_results, patch_name_for_tag, patch_names, patch_skin,
    remap_skin_to_internal_points,
};

pub mod scene;
pub use scene::{
    FULL_WIREFRAME_MAX_TRIS, GROUP_PALETTE, QualityField, SceneBase, apply_deformation_to_scene,
    auto_deform_scale, auto_deform_scale_for, build_scene, build_scene_with_view,
    contour_scene_colors, deformation_factor, deformed_positions, deformed_positions_with_factor,
    feature_edges, finish_scene, finish_scene_with_view, max_displacement, scene_base,
    scene_base_from_result_mesh, scene_base_from_skin, scene_base_from_unstructured,
    scene_base_from_unstructured_with_internal, unstructured_patch_groups, wireframe_edges,
};

pub mod section;

pub use section::{
    apply_section, default_section, flip_normal, model_bounds, origin_fraction,
    set_origin_fraction, show_controls, unit_normal,
};

pub mod state;
pub use state::{
    AppState, ContourSettings, DisplayMode, ExportAction, StreamlineColorBy, StreamlineSeedMode,
    StreamlineSettings, TreeItem, VectorColorMode, VectorSettings,
};

pub mod streamlines_view;
pub use streamlines_view::{
    INLINE_STEP_BUDGET, MAX_STREAMLINE_SEEDS, StreamlineSource, active_scalar_field,
    active_streamline_field, active_streamline_glyphs, build_streamline_scene,
    inline_budget_exceeded, plane_seed_points, sample_face_group_seeds, seed_face_groups,
    skin_face_tags, streamline_cache_key, streamlines_to_lines,
};

pub mod viewcube;
pub use viewcube::{CameraAnim, CubeFace, FACES};

pub use app::{FemaApp, run, run_with};
