pub mod breadcrumbs;
pub mod bvh;
pub mod camera;
pub mod diff_overlay;
pub mod gestures;
pub mod gizmos;
pub mod heads_up;
pub mod picking;
pub mod pmi_overlay;
pub mod renderer;
pub mod section_view;
pub mod selection;
pub mod view_cube;

pub use breadcrumbs::{build_selection_breadcrumbs, draw_selection_breadcrumbs, BreadcrumbAction};
pub use bvh::{AssemblyBvh, AssemblyBvhBuildKind, AssemblyBvhHitF64, AssemblyBvhStats, MeshBvh};
pub use camera::{OrbitCamera, ProjectionMode, StandardView};
pub use diff_overlay::{compute_visual_3d_diff_with_solid, VisualDiffState};
pub use gestures::{draw_mouse_gesture_wheel, GestureCommand, MouseGestureState};
pub use gizmos::{
    draw_drag_gizmo, draw_triad_gizmo, draw_viewport_error_callout, DragGizmoSpec, TriadGizmoSpec,
    ViewportErrorCallout,
};
pub use heads_up::{draw_heads_up_toolbar, HeadsUpAction, HeadsUpState};
pub use picking::{
    effective_viewport_planes, intersect_plane_frame_f64, pick_marquee, pick_mesh_bvh,
    pick_ref_planes_all, pick_sketch_plane_target, plane_target_of, project_world_f64_to_viewport,
    project_world_to_viewport, PickEntityKind, PickPrecision, PlaneTarget, SketchPlaneHover,
};
pub use pmi_overlay::{build_3d_pmi_anchors_with_hints, draw_3d_pmi_overlay};
pub use renderer::{
    build_cosmetic_thread_rings, build_culled_lod_assembly_batches_with_visibility,
    resolve_pbr_params, CadGpuResources, CadViewportCallback, DisplayMode, InstancedMeshBatch,
    InstancingStats, PlaneRenderItem, STUDIO_BG_BOTTOM, STUDIO_BG_TOP,
};
pub use section_view::{SectionAxis, SectionViewManager};
pub use selection::{MarqueeMode, SelectionEngine, SelectionFilter};
pub use view_cube::draw_view_cube;
