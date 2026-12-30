#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]
//! Safe Rust wrapper over the OpenCASCADE (OCCT) industrial B-Rep geometry kernel.

use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::path::Path;
use thiserror::Error;

#[allow(clippy::too_many_arguments)]
#[cxx::bridge(namespace = "hainbuch")]
mod ffi {
    #[derive(Debug, Clone)]
    struct FaceMeta {
        id: u32,
        area: f64,
        cx: f32,
        cy: f32,
        cz: f32,
        cx_f64: f64,
        cy_f64: f64,
        cz_f64: f64,
        nx: f32,
        ny: f32,
        nz: f32,
        is_planar: bool,
        is_cylindrical: bool,
        is_internal: bool,
        radius: f64,
        cyl_u_span_rad: f64,
        cyl_v_span_mm: f64,
        has_closed_circular_edge: bool,
        axis_ox: f32,
        axis_oy: f32,
        axis_oz: f32,
        axis_ox_f64: f64,
        axis_oy_f64: f64,
        axis_oz_f64: f64,
        surface_type: u8,
        bmin_x: f32,
        bmin_y: f32,
        bmin_z: f32,
        bmax_x: f32,
        bmax_y: f32,
        bmax_z: f32,
        bmin_x_f64: f64,
        bmin_y_f64: f64,
        bmin_z_f64: f64,
        bmax_x_f64: f64,
        bmax_y_f64: f64,
        bmax_z_f64: f64,
        adjacency_hash: u64,
    }

    #[derive(Debug, Clone)]
    struct EdgeMeta {
        id: u32,
        length: f64,
        mx: f32,
        my: f32,
        mz: f32,
        mx_f64: f64,
        my_f64: f64,
        mz_f64: f64,
        is_circular: bool,
        radius: f64,
        curve_type: u8,
        tx: f32,
        ty: f32,
        tz: f32,
        bmin_x: f32,
        bmin_y: f32,
        bmin_z: f32,
        bmax_x: f32,
        bmax_y: f32,
        bmax_z: f32,
        bmin_x_f64: f64,
        bmin_y_f64: f64,
        bmin_z_f64: f64,
        bmax_x_f64: f64,
        bmax_y_f64: f64,
        bmax_z_f64: f64,
        face_a: u32,
        face_b: u32,
    }

    #[derive(Debug, Clone)]
    struct TessellationResult {
        positions: Vec<f32>,
        normals: Vec<f32>,
        vert_face_ids: Vec<u32>,
        indices: Vec<u32>,
        edge_positions: Vec<f32>,
        edge_segment_ids: Vec<u32>,
        faces: Vec<FaceMeta>,
        edges: Vec<EdgeMeta>,
        origin_x: f64,
        origin_y: f64,
        origin_z: f64,
        local_positions: Vec<f32>,
        local_edge_positions: Vec<f32>,
    }

    #[derive(Debug, Clone)]
    struct BrepPointProjectionFfi {
        closest_x: f64,
        closest_y: f64,
        closest_z: f64,
        normal_x: f64,
        normal_y: f64,
        normal_z: f64,
        signed_distance_mm: f64,
        projection_residual_mm: f64,
        face_id: u32,
        projection_status: u8,
        globally_certified: bool,
        valid: bool,
    }

    #[derive(Debug, Clone)]
    struct MassPropsResult {
        volume_mm3: f64,
        surface_area_mm2: f64,
        com_x: f64,
        com_y: f64,
        com_z: f64,
        bbox_min_x: f64,
        bbox_min_y: f64,
        bbox_min_z: f64,
        bbox_max_x: f64,
        bbox_max_y: f64,
        bbox_max_z: f64,
        num_faces: u32,
        num_edges: u32,
        num_solids: u32,
    }

    #[derive(Debug, Clone)]
    struct InertiaPropsResult {
        ixx_mm5: f64,
        iyy_mm5: f64,
        izz_mm5: f64,
        ixy_mm5: f64,
        ixz_mm5: f64,
        iyz_mm5: f64,
        i1_mm5: f64,
        i2_mm5: f64,
        i3_mm5: f64,
        p1_x: f64,
        p1_y: f64,
        p1_z: f64,
        p2_x: f64,
        p2_y: f64,
        p2_z: f64,
        p3_x: f64,
        p3_y: f64,
        p3_z: f64,
        valid: bool,
    }

    #[derive(Debug, Clone)]
    struct CollisionResult {
        min_distance_mm: f64,
        interferes: bool,
        interference_volume_mm3: f64,
        pa_x: f64,
        pa_y: f64,
        pa_z: f64,
        pb_x: f64,
        pb_y: f64,
        pb_z: f64,
    }

    #[derive(Debug, Clone)]
    struct HlrProjectionResult {
        visible_xy: Vec<f32>,
        hidden_xy: Vec<f32>,
        min_x: f64,
        min_y: f64,
        max_x: f64,
        max_y: f64,
    }

    #[derive(Debug, Clone)]
    struct FaceFrameResult {
        valid: bool,
        ox: f64,
        oy: f64,
        oz: f64,
        ux: f64,
        uy: f64,
        uz: f64,
        vx: f64,
        vy: f64,
        vz: f64,
        nx: f64,
        ny: f64,
        nz: f64,
    }

    #[derive(Debug, Clone)]
    struct FaceMeasureFfiResult {
        valid: bool,
        min_distance_mm: f64,
        p1_x: f64,
        p1_y: f64,
        p1_z: f64,
        p2_x: f64,
        p2_y: f64,
        p2_z: f64,
        has_angle: bool,
        angle_deg: f64,
    }

    #[derive(Debug, Clone)]
    struct ProjectedCurveFfi {
        kind: u8,
        x0: f64,
        y0: f64,
        xm: f64,
        ym: f64,
        x1: f64,
        y1: f64,
    }

    #[derive(Debug, Clone)]
    struct GeometryAuditFfiResult {
        is_valid: bool,
        solid_count: u32,
        shell_count: u32,
        open_shell_count: u32,
        face_count: u32,
        edge_count: u32,
        vertex_count: u32,
        min_edge_length_mm: f64,
        min_face_area_mm2: f64,
        sliver_face_ids: Vec<u32>,
        short_edge_ids: Vec<u32>,
        volume_mm3: f64,
        surface_area_mm2: f64,
        issues: Vec<String>,
    }

    #[derive(Debug, Clone)]
    struct SurfaceContinuityFfiResult {
        evaluated_edge_count: u32,
        g0_edge_count: u32,
        g1_edge_count: u32,
        g2_edge_count: u32,
        max_normal_angle_deg: f64,
        max_g1_angle_deg: f64,
        max_curvature_jump_rel: f64,
        max_edge_gap_mm: f64,
        max_vertex_tol_mm: f64,
        max_edge_tol_mm: f64,
        max_face_tol_mm: f64,
        adaptive_refinements: u32,
        total_samples_evaluated: u32,
    }

    #[derive(Debug, Clone)]
    struct SeamEdgeContinuityFfi {
        boundary_edge_index: u32,
        qualified_on_support: bool,
        sample_count: u32,
        valid_normal_samples: u32,
        valid_curvature_samples: u32,
        max_position_gap_mm: f64,
        max_normal_angle_deg: f64,
        has_curvature_diff: bool,
        max_curvature_diff_inv_mm: f64,
        curvature_unverified: bool,
        achieved_level: u8,
        diagnostic: String,
    }

    #[derive(Debug, Clone)]
    struct SurfaceSeamContinuityFfiResult {
        requested_level: u8,
        achieved_level: u8,
        qualified_seam_count: u32,
        total_boundary_edge_count: u32,
        sample_count_per_seam: u32,
        pos_tol_mm: f64,
        angle_tol_deg: f64,
        curvature_tol_inv_mm: f64,
        max_position_gap_mm: f64,
        has_normal_angle: bool,
        max_normal_angle_deg: f64,
        has_curvature_diff: bool,
        max_curvature_diff_inv_mm: f64,
        seam_edges: Vec<SeamEdgeContinuityFfi>,
        meets_requested: bool,
        diagnostic: String,
    }

    #[derive(Debug, Clone)]
    struct CurvatureCombSampleFfi {
        x: f64,
        y: f64,
        z: f64,
        nx: f64,
        ny: f64,
        nz: f64,
        mean_curvature_inv_mm: f64,
        gaussian_curvature_inv_mm2: f64,
    }

    #[derive(Debug, Clone)]
    struct BooleanRecoveryFfi {
        used_boolean: bool,
        stage_used: u32,
        healing_applied: bool,
        fuzzy_used_mm: f64,
        max_allowed_fuzzy_mm: f64,
        min_edge_length_mm: f64,
        model_scale_mm: f64,
        max_existing_tol_mm: f64,
        min_gap_guard_mm: f64,
        healing_ambiguous_faces: u32,
        healing_unmatched_faces: u32,
    }

    #[derive(Debug, Clone)]
    struct HealingMatchAuditFfi {
        orig_face_count: u32,
        healed_face_count: u32,
        matched_count: u32,
        ambiguous_count: u32,
        unmatched_count: u32,
        matched_orig_ids: Vec<u32>,
        matched_healed_ids: Vec<u32>,
    }

    #[derive(Debug, Clone)]
    struct BipartiteAssignmentAuditFfi {
        matched_count: u32,
        ambiguous_count: u32,
        unmatched_count: u32,
        assigned_cur_1based: Vec<u32>,
        is_ambiguous: Vec<bool>,
    }

    #[derive(Debug, Clone)]
    struct OcctMutexProfileFfi {
        acquisitions: u64,
        contended: u64,
        total_wait_ns: u64,
        max_wait_ns: u64,
    }

    #[derive(Debug, Clone)]
    struct OcctGlobalMutexProfileFfi {
        acquisitions: u64,
        contended: u64,
        cancelled_waits: u64,
        total_wait_ns: u64,
        cancelled_wait_ns: u64,
        max_wait_ns: u64,
        total_hold_ns: u64,
        wrong_owner_unlock_rejections: u64,
        double_unlock_rejections: u64,
    }

    #[derive(Debug, Clone)]
    struct OcctThreadMutexProfileFfi {
        acquisitions: u64,
        contended: u64,
        cancelled_waits: u64,
        total_wait_ns: u64,
        cancelled_wait_ns: u64,
        max_wait_ns: u64,
        total_hold_ns: u64,
        wrong_owner_unlock_rejections: u64,
        double_unlock_rejections: u64,
    }

    #[derive(Debug, Clone)]
    struct OcctRetirementTelemetryFfi {
        deferred_total: u64,
        drained_total: u64,
        inline_destroyed_total: u64,
        backpressure_sync_total: u64,
        pending_count: u64,
        high_water_count: u64,
        pending_bytes: u64,
        high_water_bytes: u64,
        max_slots: u64,
        max_bytes: u64,
    }

    #[derive(Debug, Clone)]
    struct OcctRetireCapsFfi {
        max_slots: u64,
        max_bytes: u64,
    }

    #[derive(Debug, Clone)]
    struct OcctMemoryLedgerFfi {
        live_handle_count: u64,
        live_measured_bytes: u64,
        high_water_live_bytes: u64,
        retired_count: u64,
        retired_bytes: u64,
        measured_estimated_bytes: u64,
        cap_bytes: u64,
        cap_slots: u64,
        live_underflow_guards: u64,
    }

    #[derive(Debug, Clone)]
    struct DeepHealFfiResult {
        before_faces: u32,
        after_faces: u32,
        before_edges: u32,
        after_edges: u32,
        was_valid_before: bool,
        is_valid_after: bool,
        volume_before: f64,
        volume_after: f64,
        error: String,
    }

    #[derive(Debug, Clone)]
    struct FaceHistoryEntryFfi {
        out_face_id: u32,
        role: u8,
        source_id: u32,
        split_index: u32,
    }

    #[derive(Debug, Clone)]
    struct ShapeHistoryFfi {
        entries: Vec<FaceHistoryEntryFfi>,
        deleted_a_faces: Vec<u32>,
        deleted_b_faces: Vec<u32>,
    }

    #[derive(Debug, Clone)]
    struct EdgeAdjacencyFfi {
        edge_id: u32,
        face_a: u32,
        face_b: u32,
        mid_x: f64,
        mid_y: f64,
        mid_z: f64,
        length_mm: f64,
    }

    #[derive(Debug, Clone)]
    struct PmiDatumFfi {
        letter: String,
        face_id: u32,
    }

    #[derive(Debug, Clone)]
    struct PmiGdtFfi {
        gdt_type: u32,
        tolerance_mm: f64,
        face_id: u32,
        datum_letter: String,
        note: String,
    }

    #[derive(Debug, Clone)]
    struct MeshFaceCheckFfi {
        id: u32,
        surface_type: u8,
        area_mm2: f64,
        cx_f64: f64,
        cy_f64: f64,
        cz_f64: f64,
        nx: f32,
        ny: f32,
        nz: f32,
        radius_mm: f64,
        axis_ox_f64: f64,
        axis_oy_f64: f64,
        axis_oz_f64: f64,
        has_exact_centroid_f64: bool,
        has_exact_axis_f64: bool,
    }

    #[derive(Debug, Clone)]
    struct MeshBrepAuditFfi {
        ok: bool,
        checked_faces: u32,
        checked_vertices: u64,
        checked_triangles: u64,
        max_vertex_error_mm: f64,
        max_face_area_rel_error: f64,
        failed_face_id: u32,
        error: String,
    }

    #[derive(Debug, Clone)]
    struct BrepHoleFfi {
        classification: u8,
        wall_face_ids: Vec<u32>,
        bottom_face_ids: Vec<u32>,
        all_face_ids: Vec<u32>,
        radius_mm: f64,
        diameter_mm: f64,
        depth_mm: f64,
        cyl_depth_mm: f64,
        axis_origin_x: f64,
        axis_origin_y: f64,
        axis_origin_z: f64,
        axis_dir_x: f64,
        axis_dir_y: f64,
        axis_dir_z: f64,
        entry_x: f64,
        entry_y: f64,
        entry_z: f64,
        bottom_x: f64,
        bottom_y: f64,
        bottom_z: f64,
        coverage_deg: f64,
        solid_index: u32,
        solid_count: u32,
        has_remaining_wall: bool,
        remaining_wall_mm: f64,
        editable: bool,
        edit_blocked_reason: String,
    }

    #[derive(Debug, Clone)]
    struct RecognizedHoleEditFfiResult {
        volume_before_mm3: f64,
        volume_after_mm3: f64,
        actual_delta_volume_mm3: f64,
        expected_delta_volume_mm3: f64,
        old_diameter_mm: f64,
        new_diameter_mm: f64,
        old_depth_mm: f64,
        new_depth_mm: f64,
    }

    unsafe extern "C++" {
        include!("occt_bridge.h");

        type ShapeHandle;
        type ShapeBatchBuilder;
        type OcctCancelFlag;

        fn make_box(
            dx: f64,
            dy: f64,
            dz: f64,
            ox: f64,
            oy: f64,
            oz: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn make_cylinder(
            radius: f64,
            height: f64,
            ox: f64,
            oy: f64,
            oz: f64,
            ax: f64,
            ay: f64,
            az: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn extrude_polygon(
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            pts_xy: &[f64],
            depth: f64,
            symmetric: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn extrude_circle(
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            cx: f64,
            cy: f64,
            radius: f64,
            depth: f64,
            symmetric: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn make_extrude_ellipse_on_frame(
            ox: f64,
            oy: f64,
            oz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            cx: f64,
            cy: f64,
            rx: f64,
            ry: f64,
            rot_rad: f64,
            height: f64,
            symmetric: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn make_extrude_bspline_on_frame(
            ox: f64,
            oy: f64,
            oz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            flat_xy: &[f64],
            height: f64,
            symmetric: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn extrude_wire_segments(
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            seg_types: &[u8],
            seg_coords: &[f64],
            depth: f64,
            symmetric: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn revolve_polygon(
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            pts_xy: &[f64],
            ax_ox: f64,
            ax_oy: f64,
            ax_oz: f64,
            ax_dx: f64,
            ax_dy: f64,
            ax_dz: f64,
            angle_deg: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn boolean_fuse(a: &ShapeHandle, b: &ShapeHandle) -> Result<UniquePtr<ShapeHandle>>;
        fn boolean_cut(a: &ShapeHandle, b: &ShapeHandle) -> Result<UniquePtr<ShapeHandle>>;
        fn boolean_common(a: &ShapeHandle, b: &ShapeHandle) -> Result<UniquePtr<ShapeHandle>>;
        fn unify_same_domain_shape(shape: &ShapeHandle) -> Result<UniquePtr<ShapeHandle>>;

        fn new_shape_batch_builder() -> Result<UniquePtr<ShapeBatchBuilder>>;
        fn add_shape_to_batch(
            batch: Pin<&mut ShapeBatchBuilder>,
            shape: &ShapeHandle,
        ) -> Result<()>;
        fn fuse_many_shapes(
            base: &ShapeHandle,
            tools: &ShapeBatchBuilder,
        ) -> Result<UniquePtr<ShapeHandle>>;
        fn cut_many_shapes(
            base: &ShapeHandle,
            tools: &ShapeBatchBuilder,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn deep_heal_shape(
            shape: &ShapeHandle,
            report: &mut DeepHealFfiResult,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn delete_faces_shape(
            shape: &ShapeHandle,
            face_ids: &[u32],
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn move_face_shape(
            shape: &ShapeHandle,
            face_id: u32,
            offset_mm: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn split_face_shape(
            shape: &ShapeHandle,
            face_id: u32,
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn apply_fillet(
            shape: &ShapeHandle,
            edge_ids: &[u32],
            radius: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn apply_variable_fillet(
            shape: &ShapeHandle,
            edge_ids: &[u32],
            radius_start: f64,
            radius_end: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn apply_chamfer(
            shape: &ShapeHandle,
            edge_ids: &[u32],
            distance: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn apply_chamfer_two_dist(
            shape: &ShapeHandle,
            edge_ids: &[u32],
            dist1: f64,
            dist2: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn apply_shell(
            shape: &ShapeHandle,
            remove_face_ids: &[u32],
            thickness: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn apply_multi_thickness_shell(
            shape: &ShapeHandle,
            remove_face_ids: &[u32],
            default_thickness: f64,
            override_face_ids: &[u32],
            override_thicknesses: &[f64],
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn thicken_face_shape(
            shape: &ShapeHandle,
            face_id: u32,
            thickness_mm: f64,
            both_sides: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn make_fill_boundary_patch(
            flat_xyz: &[f64],
            thickness_mm: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn knit_sew_shape(shape: &ShapeHandle, tolerance_mm: f64)
            -> Result<UniquePtr<ShapeHandle>>;

        fn make_ruled_surface_solid(
            loop_a_xyz: &[f64],
            loop_b_xyz: &[f64],
            thickness_mm: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn trim_solid_by_plane(
            shape: &ShapeHandle,
            ox: f64,
            oy: f64,
            oz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn extend_face_solid(
            shape: &ShapeHandle,
            face_id: u32,
            distance_mm: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn make_g2_boundary_patch(
            boundary_xyz: &[f64],
            guide_xyz: &[f64],
            thickness_mm: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn make_g1_boundary_patch_on_face(
            shape: &ShapeHandle,
            support_face_id: u32,
            boundary_xyz: &[f64],
            guide_xyz: &[f64],
            thickness_mm: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn make_supported_boundary_patch_verified(
            shape: &ShapeHandle,
            support_face_id: u32,
            boundary_xyz: &[f64],
            guide_xyz: &[f64],
            thickness_mm: f64,
            requested_level: u8,
            pos_tol_mm: f64,
            angle_tol_deg: f64,
            curvature_tol_inv_mm: f64,
            samples_per_edge: u32,
            report: &mut SurfaceSeamContinuityFfiResult,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn extract_face_outer_boundary_f64(
            shape: &ShapeHandle,
            face_id: u32,
            max_deflection_mm: f64,
        ) -> Result<Vec<f64>>;

        fn extract_ordered_edge_chain_f64(
            shape: &ShapeHandle,
            edge_ids: &[u32],
            require_closed: bool,
            tol_mm: f64,
        ) -> Result<Vec<f64>>;

        fn sample_face_curvature_comb_f64(
            shape: &ShapeHandle,
            face_id: u32,
            grid_u: u32,
            grid_v: u32,
        ) -> Result<Vec<CurvatureCombSampleFfi>>;

        fn project_curve_on_face_3d(
            shape: &ShapeHandle,
            face_id: u32,
            curve_xyz: &[f64],
        ) -> Result<Vec<f64>>;

        fn make_guide_loft_solid(
            start_loop_xyz: &[f64],
            end_loop_xyz: &[f64],
            guide_xyz: &[f64],
            num_sections: u32,
            twist_deg: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn curve_driven_pattern_shape(
            shape: &ShapeHandle,
            curve_xyz: &[f64],
            count: u32,
            align_tangent: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn make_loft_circles(
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            heights: &[f64],
            radii: &[f64],
            ruled: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn mirror_shape(
            shape: &ShapeHandle,
            ox: f64,
            oy: f64,
            oz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            fuse_with_original: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn make_sweep_pipe(
            spine_xyz: &[f64],
            profile_radius: f64,
            inner_radius: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn make_sweep_polygon(
            spine_xyz: &[f64],
            profile_xy: &[f64],
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn make_sweep_pipe_bspline(
            flat_xyz: &[f64],
            outer_r: f64,
            inner_r: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn make_sweep_pipe_wire_segments(
            seg_types: &[u8],
            seg_pts_xyz: &[f64],
            outer_radius: f64,
            inner_radius: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn make_sweep_polygon_bspline(
            flat_xyz: &[f64],
            flat_profile_2d: &[f64],
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn apply_draft_angle(
            shape: &ShapeHandle,
            ox: f64,
            oy: f64,
            oz: f64,
            dx: f64,
            dy: f64,
            dz: f64,
            angle_deg: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn apply_helical_thread(
            shape: &ShapeHandle,
            ox: f64,
            oy: f64,
            oz: f64,
            ax: f64,
            ay: f64,
            az: f64,
            nominal_dia_mm: f64,
            pitch_mm: f64,
            length_mm: f64,
            is_internal: bool,
            left_hand: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn apply_knurl(
            shape: &ShapeHandle,
            ox: f64,
            oy: f64,
            oz: f64,
            ax: f64,
            ay: f64,
            az: f64,
            diameter_mm: f64,
            length_mm: f64,
            pitch_mm: f64,
            depth_mm: f64,
            pattern_code: u8,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn apply_revolved_groove(
            shape: &ShapeHandle,
            ox: f64,
            oy: f64,
            oz: f64,
            ax: f64,
            ay: f64,
            az: f64,
            base_dia_mm: f64,
            width_mm: f64,
            depth_mm: f64,
            is_internal: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn linear_pattern_shape(
            shape: &ShapeHandle,
            count_x: u32,
            spacing_x: f64,
            count_z: u32,
            spacing_z: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn circular_pattern_shape(
            shape: &ShapeHandle,
            ax_ox: f64,
            ax_oy: f64,
            ax_oz: f64,
            ax_dx: f64,
            ax_dy: f64,
            ax_dz: f64,
            count: u32,
            total_angle_deg: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn make_loft_polygons(
            section_point_counts: &[u32],
            all_xyz: &[f64],
            ruled: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn copy_shape(shape: &ShapeHandle) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn transform_shape(
            shape: &ShapeHandle,
            tx: f64,
            ty: f64,
            tz: f64,
            rx_deg: f64,
            ry_deg: f64,
            rz_deg: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn combine_compound(a: &ShapeHandle, b: &ShapeHandle) -> Result<UniquePtr<ShapeHandle>>;

        fn check_collision(a: &ShapeHandle, b: &ShapeHandle) -> CollisionResult;

        #[allow(clippy::too_many_arguments)]
        fn project_hlr_view(
            shape: &ShapeHandle,
            dir_x: f64,
            dir_y: f64,
            dir_z: f64,
            up_x: f64,
            up_y: f64,
            up_z: f64,
            deflection: f64,
        ) -> HlrProjectionResult;

        fn classify_points_in_solid(shape: &ShapeHandle, pts_xyz: &[f64]) -> Vec<u8>;

        fn get_planar_face_frame(shape: &ShapeHandle, face_id: u32) -> FaceFrameResult;

        fn get_cylindrical_face_tangent(
            shape: &ShapeHandle,
            face_id: u32,
            angle_deg: f64,
        ) -> FaceFrameResult;

        fn measure_min_distance(
            shape: &ShapeHandle,
            face_a: u32,
            face_b: u32,
        ) -> FaceMeasureFfiResult;

        #[allow(clippy::too_many_arguments)]
        fn section_slice_2d(
            shape: &ShapeHandle,
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            deflection: f64,
        ) -> HlrProjectionResult;

        fn section_half_space(
            shape: &ShapeHandle,
            nx: f64,
            ny: f64,
            nz: f64,
            offset: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn tessellate_shape(
            shape: &ShapeHandle,
            linear_deflection: f64,
            angular_deflection: f64,
        ) -> TessellationResult;

        fn compute_mass_props(shape: &ShapeHandle) -> MassPropsResult;
        fn compute_inertia_props(shape: &ShapeHandle) -> InertiaPropsResult;

        #[allow(clippy::too_many_arguments)]
        fn project_face_boundary_2d(
            shape: &ShapeHandle,
            face_id: u32,
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
        ) -> Vec<ProjectedCurveFfi>;

        #[allow(clippy::too_many_arguments)]
        fn project_edges_to_plane_2d(
            shape: &ShapeHandle,
            edge_ids: &[u32],
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
        ) -> Vec<ProjectedCurveFfi>;

        fn validate_geometry_report(shape: &ShapeHandle) -> GeometryAuditFfiResult;
        fn analyze_brep_holes_f64(shape: &ShapeHandle) -> Vec<BrepHoleFfi>;
        #[allow(clippy::too_many_arguments)]
        fn edit_recognized_hole_shape(
            shape: &ShapeHandle,
            expected_classification: u8,
            wall_face_ids: &[u32],
            bottom_face_ids: &[u32],
            exp_entry_x: f64,
            exp_entry_y: f64,
            exp_entry_z: f64,
            exp_ax_x: f64,
            exp_ax_y: f64,
            exp_ax_z: f64,
            exp_diameter_mm: f64,
            exp_depth_mm: f64,
            edit_kind: u8,
            has_target_diameter: bool,
            target_diameter_mm: f64,
            has_target_depth: bool,
            target_depth_mm: f64,
            report: &mut RecognizedHoleEditFfiResult,
        ) -> Result<UniquePtr<ShapeHandle>>;
        fn audit_surface_continuity(shape: &ShapeHandle) -> SurfaceContinuityFfiResult;
        fn get_shape_history(shape: &ShapeHandle) -> ShapeHistoryFfi;
        fn get_edge_face_adjacency(shape: &ShapeHandle) -> Vec<EdgeAdjacencyFfi>;

        type AssemblyStepBuilder;

        fn export_step_file(shape: &ShapeHandle, path: &str) -> Result<()>;
        fn export_step_ap242_file(shape: &ShapeHandle, path: &str) -> Result<()>;
        fn export_step_ap242_semantic_pmi_file(
            shape: &ShapeHandle,
            path: &str,
            part_name: &str,
            gdts: &[PmiGdtFfi],
            datums: &[PmiDatumFfi],
        ) -> Result<()>;
        fn new_assembly_step_builder(assembly_name: &str)
            -> Result<UniquePtr<AssemblyStepBuilder>>;
        fn add_assembly_step_part(
            builder: Pin<&mut AssemblyStepBuilder>,
            shape: &ShapeHandle,
            name: &str,
            r: f32,
            g: f32,
            b: f32,
            a: f32,
        ) -> Result<()>;
        fn write_assembly_step_builder(
            builder: Pin<&mut AssemblyStepBuilder>,
            path: &str,
        ) -> Result<()>;
        fn import_step_file(path: &str) -> Result<UniquePtr<ShapeHandle>>;
        fn import_iges_shape(path: &str) -> Result<UniquePtr<ShapeHandle>>;
        fn import_brep_shape(path: &str) -> Result<UniquePtr<ShapeHandle>>;
        fn import_stl_shape_scaled(path: &str, scale_factor: f64)
            -> Result<UniquePtr<ShapeHandle>>;
        fn export_stl_file(shape: &ShapeHandle, path: &str, deflection: f64) -> Result<()>;
        fn export_iges_file(shape: &ShapeHandle, path: &str) -> Result<()>;
        fn export_brep_file(shape: &ShapeHandle, path: &str) -> Result<()>;
        fn export_brep_ascii(shape: &ShapeHandle) -> Result<String>;
        fn project_points_to_brep_faces(
            shape: &ShapeHandle,
            pts_xyz: &[f64],
            cand_face_ids: &[u32],
            cand_offsets: &[u32],
        ) -> Vec<BrepPointProjectionFfi>;
        #[allow(clippy::too_many_arguments)]
        fn verify_mesh_against_brep_exhaustive(
            shape: &ShapeHandle,
            world_xyz: &[f64],
            vert_face_ids: &[u32],
            indices: &[u32],
            mesh_faces: &[MeshFaceCheckFfi],
            vertex_tol_mm: f64,
            coord_tol_f64_mm: f64,
            legacy_coord_tol_mm: f64,
        ) -> MeshBrepAuditFfi;
        fn estimate_shape_native_memory_bytes(shape: &ShapeHandle) -> u64;
        fn get_shape_accounted_memory_bytes(shape: &ShapeHandle) -> u64;
        fn get_boolean_recovery_report(shape: &ShapeHandle) -> BooleanRecoveryFfi;
        fn audit_healing_face_match(
            orig: &ShapeHandle,
            healed: &ShapeHandle,
        ) -> HealingMatchAuditFfi;
        fn solve_bipartite_face_assignment_ffi(
            n_src: u32,
            n_cur: u32,
            flat_costs: &[f64],
        ) -> BipartiteAssignmentAuditFfi;
        fn check_healing_geom_prerequisites_ffi(
            is_planar: bool,
            has_normal_a: bool,
            has_normal_b: bool,
            has_curv_a: bool,
            has_curv_b: bool,
        ) -> bool;
        fn get_occt_mutex_profile() -> OcctMutexProfileFfi;
        fn reset_occt_mutex_profile();
        fn get_occt_global_mutex_profile() -> OcctGlobalMutexProfileFfi;
        fn get_occt_thread_mutex_profile() -> OcctThreadMutexProfileFfi;
        fn reset_occt_thread_mutex_profile();
        fn get_occt_retirement_telemetry() -> OcctRetirementTelemetryFfi;
        fn reset_occt_retirement_telemetry();
        fn drain_retired_occt_resources() -> u64;
        fn set_occt_retirement_caps_for_test(max_slots: u64, max_bytes: u64) -> OcctRetireCapsFfi;
        fn get_occt_memory_ledger() -> OcctMemoryLedgerFfi;
        fn reset_occt_memory_ledger_high_water();
        fn try_unlock_occt_kernel_mutex_for_test() -> u8;
        fn occt_kernel_mutex_queued_waiters_for_test() -> usize;
        type OcctTestLockGuard;
        fn acquire_occt_kernel_lock_for_test() -> UniquePtr<OcctTestLockGuard>;
        fn occt_version_string() -> String;
        fn new_occt_cancel_flag() -> UniquePtr<OcctCancelFlag>;
        fn set_occt_cancel_flag(flag: &OcctCancelFlag);
        fn is_occt_cancel_flag_set(flag: &OcctCancelFlag) -> bool;
        fn push_occt_thread_cancel_flag(flag: &OcctCancelFlag) -> u64;
        fn pop_occt_thread_cancel_flag(token_id: u64);
        fn occt_thread_cancel_stack_depth() -> usize;
        fn occt_thread_is_cancelled() -> bool;
    }
}

/// ISO-GPS / ASME Y14.5 Geometric Tolerance type codes mapped to OCCT `XCAFDimTolObjects_GeomToleranceType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(u32)]
pub enum PmiGdtKind {
    Flatness = 0,
    Straightness = 1,
    Circularity = 2,
    Cylindricity = 3,
    ProfileOfLine = 4,
    ProfileOfSurface = 5,
    Parallelism = 6,
    Perpendicularity = 7,
    Angularity = 8,
    Position = 9,
    Concentricity = 10,
    CircularRunout = 11,
    TotalRunout = 12,
}

/// Semantic ISO 10303-242 Datum feature attached to a B-Rep face (`A`, `B`, `C`, ...).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PmiDatumSpec {
    pub letter: String,
    /// 1-based B-Rep face index (0 falls back to face 1).
    pub face_id: u32,
}

/// OCCT 7.9.3 round-trip-verified ISO 10303-242 geometric tolerance modifiers natively exported
/// into `GEOMETRIC_TOLERANCE_WITH_MODIFIERS(...)` and read back cleanly via `STEPCAFControl_Reader`.
///
/// NOTE: Projected tolerance zone `(P)` is intentionally excluded because OCCT 7.9.3
/// `STEPCAFControl_Writer` emits a mangled `RUNOUT_ZONE_ORIENTATION` instead of
/// `PROJECTED_ZONE_DEFINITION` and drops `(P)` on readback; callers MUST treat `(P)` fail-closed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum PmiGdtModifier {
    /// Maximum Material Requirement `(M)` -> `MAXIMUM_MATERIAL_REQUIREMENT`.
    MaximumMaterialRequirement,
    /// Least Material Requirement `(L)` -> `LEAST_MATERIAL_REQUIREMENT`.
    LeastMaterialRequirement,
    /// Statistical Tolerance `<ST>` -> `STATISTICAL_TOLERANCE`.
    StatisticalTolerance,
    /// Free State `(F)` -> `FREE_STATE`.
    FreeState,
    /// Tangent Plane `(T)` -> `TANGENT_PLANE`.
    TangentPlane,
}

impl PmiGdtModifier {
    pub fn bit(self) -> u32 {
        match self {
            Self::MaximumMaterialRequirement => 1u32 << 0,
            Self::LeastMaterialRequirement => 1u32 << 1,
            Self::StatisticalTolerance => 1u32 << 2,
            Self::FreeState => 1u32 << 3,
            Self::TangentPlane => 1u32 << 4,
        }
    }

    pub fn iso_code(self) -> &'static str {
        match self {
            Self::MaximumMaterialRequirement => "MAXIMUM_MATERIAL_REQUIREMENT",
            Self::LeastMaterialRequirement => "LEAST_MATERIAL_REQUIREMENT",
            Self::StatisticalTolerance => "STATISTICAL_TOLERANCE",
            Self::FreeState => "FREE_STATE",
            Self::TangentPlane => "TANGENT_PLANE",
        }
    }

    pub fn symbol_badge(self) -> &'static str {
        match self {
            Self::MaximumMaterialRequirement => "(M)",
            Self::LeastMaterialRequirement => "(L)",
            Self::StatisticalTolerance => "<ST>",
            Self::FreeState => "(F)",
            Self::TangentPlane => "(T)",
        }
    }
}

/// Native OCCT XCAF `XCAFDimTolObjects_DimensionType` kinds supported for ISO 10303-242
/// `DIMENSIONAL_SIZE` / `DIMENSIONAL_LOCATION` / `ANGULAR_*` semantic PMI export.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(u32)]
pub enum PmiDimensionKind {
    SizeDiameter = 0,
    SizeRadius = 1,
    SizeThickness = 2,
    LocationLinearDistance = 3,
    SizeAngular = 4,
    LocationAngular = 5,
}

/// Semantic ISO 10303-242 Dimensional Tolerance specification exported natively via OCCT
/// `XCAFDimTolObjects_DimensionObject` in strict SI units (`mm` linear, `rad` angular).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PmiDimensionSpec {
    pub kind: PmiDimensionKind,
    pub name: String,
    /// 1-based B-Rep face IDs for the primary feature (`DIMENSIONAL_SIZE` or first element of `DIMENSIONAL_LOCATION`).
    pub first_face_ids: Vec<u32>,
    /// 1-based B-Rep face IDs for the secondary feature (required for `Location*` dimensions).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub second_face_ids: Vec<u32>,
    /// Nominal value in SI (`mm` or `rad`), used when `lower_limit_si`/`upper_limit_si` are absent.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nominal_si: Option<f64>,
    /// Signed lower deviation in SI (`mm` or `rad`, e.g. `0.0` or `-0.05`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lower_tol_si: Option<f64>,
    /// Signed upper deviation in SI (`mm` or `rad`, e.g. `+0.0762` or `+0.05`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub upper_tol_si: Option<f64>,
    /// Explicit lower range bound in SI (`mm` or `rad`, e.g. NIST D17 `R0.3048..0.5588 mm`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lower_limit_si: Option<f64>,
    /// Explicit upper range bound in SI (`mm` or `rad`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub upper_limit_si: Option<f64>,
}

/// Semantic ISO 10303-242 Geometric Tolerance (GD&T) entity attached to one or more B-Rep faces.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PmiGdtSpec {
    pub gdt_type: PmiGdtKind,
    pub tolerance_mm: f64,
    /// Primary 1-based B-Rep face index (0 is rejected by OCCT bridge).
    pub face_id: u32,
    /// Optional additional 1-based B-Rep face indices for multi-face GD&T targets
    /// (exported natively via XCAF `SetGeomTolerance(TDF_LabelSequence, ...)`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub extra_face_ids: Vec<u32>,
    pub datum_letter: String,
    pub note: String,
    /// OCCT 7.9.3 round-trip-verified native XCAF GDT modifiers (`(M)`, `(L)`, `<ST>`, `(F)`, `(T)`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub modifiers: Vec<PmiGdtModifier>,
}

/// Classification of top-level B-Rep geometry encountered while importing a STEP file.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum StepMixedGeometryClassification {
    /// Single clean manifold solid with zero standalone shells or loose faces.
    #[default]
    CleanSingleSolid,
    /// Multiple clean manifold solids (multi-body or assembly compound) with zero standalone shells.
    CleanMultiSolid,
    /// Zero closed solids; open shell / surface geometry preserved intact without silent discard.
    ShellOnly,
    /// Clean primary solid(s) separated from minor supplemental construction/PMI open shells
    /// originating from explicit `MANIFOLD_SURFACE_SHAPE_REPRESENTATION` / `SHELL_BASED_SURFACE_MODEL`
    /// entities (such as NIST FTC-07 AP242 `'Fill.1'` helper patches).
    SolidWithSupplementalSurfaces,
    /// Mixed solid(s) + standalone shell(s)/face(s) that could NOT be clearly classified as small
    /// supplemental construction/PMI helper surfaces (e.g. unattributed open shells, closed loose
    /// shells, or surface area > 5% of solid area). Surfaced visibly fail-closed.
    AmbiguousMixedGeometry,
}

/// Structured STEP import geometry classification & provenance report produced by
/// [`BrepSolid::import_step_classified`].
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct StepImportClassification {
    pub mixed_geometry_classification: StepMixedGeometryClassification,
    pub solid_count: u32,
    pub primary_shell_count: u32,
    pub primary_open_shell_count: u32,
    pub primary_face_count: u32,
    pub supplemental_shell_count: u32,
    pub supplemental_open_shell_count: u32,
    pub supplemental_closed_shell_count: u32,
    pub supplemental_face_count: u32,
    pub wireframe_edge_count: u32,
    pub advanced_brep_rep_count: u32,
    pub manifold_surface_rep_count: u32,
    pub geom_bounded_surface_rep_count: u32,
    pub shell_based_surface_model_count: u32,
    pub primary_solid_area_mm2: f64,
    pub supplemental_area_mm2: f64,
    pub raw_compound_volume_mm3: f64,
    pub raw_compound_area_mm2: f64,
    /// Explicitly `true` whenever standalone supplemental/mixed shells or faces were separated
    /// out of the primary modeling solid (`SolidWithSupplementalSurfaces` or `AmbiguousMixedGeometry`).
    #[serde(default)]
    pub supplemental_geometry_omitted_from_primary_solid: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub supplemental_bbox_min_mm: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub supplemental_bbox_max_mm: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub supplemental_entity_names: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ambiguity_reasons: Vec<String>,
}

/// Complete classified STEP import result preserving BOTH the clean primary B-Rep geometry
/// AND any separated supplemental/mixed surface geometry (e.g. NIST FTC-07 `'Fill.1'` shells)
/// so supplemental construction/PMI surfaces are never silently discarded.
pub struct StepClassifiedImportOutput {
    pub primary_solid: BrepSolid,
    pub classification: StepImportClassification,
    pub supplemental_shape: Option<BrepSolid>,
}

/// Topological provenance role captured from OCCT `BRepTools_History` (`Modified`/`Generated`/`IsRemoved`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum FaceHistoryRole {
    Unknown,
    CapBottom,
    CapTop,
    Side,
    FilletBlend,
    ChamferBevel,
    ShellOffset,
    FromInputA,
    FromInputB,
    RevolveStart,
    RevolveEnd,
    RevolveSide,
}

impl FaceHistoryRole {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => FaceHistoryRole::CapBottom,
            2 => FaceHistoryRole::CapTop,
            3 => FaceHistoryRole::Side,
            4 => FaceHistoryRole::FilletBlend,
            5 => FaceHistoryRole::ChamferBevel,
            6 => FaceHistoryRole::ShellOffset,
            7 => FaceHistoryRole::FromInputA,
            8 => FaceHistoryRole::FromInputB,
            9 => FaceHistoryRole::RevolveStart,
            10 => FaceHistoryRole::RevolveEnd,
            11 => FaceHistoryRole::RevolveSide,
            _ => FaceHistoryRole::Unknown,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FaceHistoryEntry {
    pub out_face_id: u32,
    pub role: FaceHistoryRole,
    pub source_id: u32,
    pub split_index: u32,
}

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ShapeHistory {
    pub entries: Vec<FaceHistoryEntry>,
    pub deleted_a_faces: Vec<u32>,
    pub deleted_b_faces: Vec<u32>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EdgeFaceAdjacency {
    pub edge_id: u32,
    pub face_a: u32,
    pub face_b: u32,
    pub midpoint_mm: [f64; 3],
    pub length_mm: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum KernelErrorCode {
    NullShape,
    InvalidShape,
    NoSolid,
    ZeroVolume,
    InvalidInput,
    OperationFailed,
    Io,
    Cancelled,
}

struct KernelCancelFlagInner {
    raw: cxx::UniquePtr<ffi::OcctCancelFlag>,
}

// SAFETY: `OcctCancelFlag` owns a `std::shared_ptr<std::atomic<bool>>` whose underlying
// atomic flag is accessed with release/acquire ordering across threads and ref-counted
// identically on both C++ TLS stack entries and OCCT `ThreadCancelProgress` instances.
unsafe impl Send for KernelCancelFlagInner {}
unsafe impl Sync for KernelCancelFlagInner {}

/// Thread-safe cooperative cancellation handle backed by a C++ `std::shared_ptr<std::atomic<bool>>`
/// that can be bound to the current worker thread for OpenCASCADE `Message_ProgressIndicator`.
#[derive(Clone)]
pub struct KernelCancelFlag {
    inner: std::sync::Arc<KernelCancelFlagInner>,
}

impl std::fmt::Debug for KernelCancelFlag {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("KernelCancelFlag")
            .field("cancelled", &self.is_cancelled())
            .finish()
    }
}

impl Default for KernelCancelFlag {
    fn default() -> Self {
        Self::new()
    }
}

impl KernelCancelFlag {
    pub fn new() -> Self {
        Self {
            inner: std::sync::Arc::new(KernelCancelFlagInner {
                raw: ffi::new_occt_cancel_flag(),
            }),
        }
    }

    pub fn cancel(&self) {
        if let Some(raw) = self.inner.raw.as_ref() {
            ffi::set_occt_cancel_flag(raw);
        }
    }

    #[inline]
    pub fn is_cancelled(&self) -> bool {
        self.inner
            .raw
            .as_ref()
            .is_some_and(ffi::is_occt_cancel_flag_set)
    }
}

/// Strictly thread-bound (`!Send` and `!Sync`) RAII guard binding a [`KernelCancelFlag`]
/// onto the current thread's owning C++ `std::shared_ptr` cancellation stack.
///
/// Memory-safety guarantees:
/// - **Cannot cross threads** (`PhantomData<std::rc::Rc<()>>` enforces `!Send + !Sync` at compile time).
/// - **Zero raw pointers in TLS**: C++ stores an owning `std::shared_ptr<std::atomic<bool>>` keyed
///   by a monotonic `token_id`, so arbitrary out-of-order drops or panics can NEVER produce a
///   dangling pointer or use-after-free.
pub struct ScopedOcctCancelGuard {
    _flag: KernelCancelFlag,
    token_id: u64,
    _thread_bound: std::marker::PhantomData<std::rc::Rc<()>>,
}

impl ScopedOcctCancelGuard {
    pub fn bind(flag: &KernelCancelFlag) -> Self {
        let owned = flag.clone();
        let token_id = owned
            .inner
            .raw
            .as_ref()
            .map_or(0, ffi::push_occt_thread_cancel_flag);
        Self {
            _flag: owned,
            token_id,
            _thread_bound: std::marker::PhantomData,
        }
    }

    /// Returns the active cancellation stack depth on the current OS thread (for diagnostics/tests).
    #[inline]
    pub fn current_thread_stack_depth() -> usize {
        ffi::occt_thread_cancel_stack_depth()
    }

    /// Returns `true` if any active cancellation scope on the current OS thread has tripped.
    #[inline]
    pub fn current_thread_is_cancelled() -> bool {
        ffi::occt_thread_is_cancelled()
    }
}

impl Drop for ScopedOcctCancelGuard {
    fn drop(&mut self) {
        if self.token_id != 0 {
            ffi::pop_occt_thread_cancel_flag(self.token_id);
        }
    }
}

/// Preferred lexically scoped API binding `flag` to OpenCASCADE on the current thread for the
/// exact duration of `f` (enforces structured LIFO lifetime and guarantees cleanup on panic).
pub fn with_occt_cancellation<R>(flag: &KernelCancelFlag, f: impl FnOnce() -> R) -> R {
    let _guard = ScopedOcctCancelGuard::bind(flag);
    f()
}

#[derive(Debug, Clone, Error)]
#[error("{message}")]
pub struct KernelError {
    pub code: KernelErrorCode,
    pub message: String,
}

pub type KernelResult<T> = Result<T, KernelError>;

/// Exact 3D pipe centerline segment (`Line` or 3-point circular elbow `Arc3Pt`)
/// for G1 analytical pipe wire sweeps (`BrepSolid::sweep_pipe_wire_segments`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum PipeCenterlineSeg {
    Line {
        start: [f64; 3],
        end: [f64; 3],
    },
    Arc3Pt {
        start: [f64; 3],
        mid: [f64; 3],
        end: [f64; 3],
    },
}

pub(crate) fn parse_kernel_message(raw: &str) -> KernelError {
    if let Some((prefix, rest)) = raw.split_once('|') {
        let code = match prefix {
            "E_NULL_SHAPE" => Some(KernelErrorCode::NullShape),
            "E_INVALID_SHAPE" => Some(KernelErrorCode::InvalidShape),
            "E_NO_SOLID" => Some(KernelErrorCode::NoSolid),
            "E_ZERO_VOLUME" => Some(KernelErrorCode::ZeroVolume),
            "E_INVALID_INPUT" | "E_INVALID_PARAM" | "E_UNSUPPORTED" => {
                Some(KernelErrorCode::InvalidInput)
            }
            "E_IO" => Some(KernelErrorCode::Io),
            "E_CANCELLED" => Some(KernelErrorCode::Cancelled),
            "E_OPERATION_FAILED" | "E_OP_FAILED" | "E_BOOLEAN_FAILED" => {
                Some(KernelErrorCode::OperationFailed)
            }
            other
                if other.starts_with("E_")
                    && other.len() > 2
                    && other.bytes().all(|b| b.is_ascii_uppercase() || b == b'_') =>
            {
                Some(KernelErrorCode::OperationFailed)
            }
            _ => None,
        };
        if let Some(c) = code {
            return KernelError {
                code: c,
                message: rest.to_string(),
            };
        }
    }
    KernelError {
        code: KernelErrorCode::OperationFailed,
        message: raw.to_string(),
    }
}

impl From<cxx::Exception> for KernelError {
    fn from(e: cxx::Exception) -> Self {
        parse_kernel_message(e.what())
    }
}

/// 3D orthonormal coordinate frame for a sketch plane.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct PlaneFrame {
    pub origin: [f64; 3],
    pub u_axis: [f64; 3],
    pub v_axis: [f64; 3],
    pub normal: [f64; 3],
}

impl PlaneFrame {
    /// Front Plane (XY, normal +Z).
    pub fn front() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [0.0, 0.0, 1.0],
        }
    }

    /// Back Plane (XY, normal -Z, right-handed: u x v == n).
    pub fn back() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            u_axis: [-1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [0.0, 0.0, -1.0],
        }
    }

    /// Top Plane (XZ, normal +Y).
    pub fn top() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 0.0, -1.0],
            normal: [0.0, 1.0, 0.0],
        }
    }

    /// Bottom Plane (XZ, normal -Y, right-handed: u x v == n).
    pub fn bottom() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 0.0, 1.0],
            normal: [0.0, -1.0, 0.0],
        }
    }

    /// Right Plane (YZ, normal +X).
    pub fn right() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            u_axis: [0.0, 0.0, -1.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [1.0, 0.0, 0.0],
        }
    }

    /// Left Plane (YZ, normal -X, right-handed: u x v == n).
    pub fn left() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            u_axis: [0.0, 0.0, 1.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [-1.0, 0.0, 0.0],
        }
    }

    pub fn offset(&self, distance: f64) -> Self {
        if !distance.is_finite() {
            return *self;
        }
        let raw_n = DVec3::from_array(self.normal);
        if !raw_n.is_finite() || raw_n.length_squared() <= 1e-18 {
            return *self;
        }
        let n = raw_n.normalize();
        Self {
            origin: [
                self.origin[0] + n.x * distance,
                self.origin[1] + n.y * distance,
                self.origin[2] + n.z * distance,
            ],
            ..*self
        }
    }

    /// Rotates the plane around its local U-axis by `angle_deg` degrees, preserving orthonormality.
    pub fn rotated_around_u(&self, angle_deg: f64) -> Self {
        if !angle_deg.is_finite() || angle_deg.abs() <= 1e-9 {
            return *self;
        }
        let rad = angle_deg.to_radians();
        let (s, c) = rad.sin_cos();
        let u = DVec3::from_array(self.u_axis).normalize_or_zero();
        let v = DVec3::from_array(self.v_axis);
        let n = DVec3::from_array(self.normal);
        let new_v = (v * c + n * s).normalize_or_zero();
        let new_n = u.cross(new_v).normalize_or_zero();
        if new_v.length_squared() < 0.5 || new_n.length_squared() < 0.5 {
            return *self;
        }
        Self {
            origin: self.origin,
            u_axis: u.to_array(),
            v_axis: new_v.to_array(),
            normal: new_n.to_array(),
        }
    }

    /// Rotates the plane around its local V-axis by `angle_deg` degrees, preserving orthonormality.
    pub fn rotated_around_v(&self, angle_deg: f64) -> Self {
        if !angle_deg.is_finite() || angle_deg.abs() <= 1e-9 {
            return *self;
        }
        let rad = angle_deg.to_radians();
        let (s, c) = rad.sin_cos();
        let u = DVec3::from_array(self.u_axis);
        let v = DVec3::from_array(self.v_axis).normalize_or_zero();
        let n = DVec3::from_array(self.normal);
        let new_u = (u * c - n * s).normalize_or_zero();
        let new_n = new_u.cross(v).normalize_or_zero();
        if new_u.length_squared() < 0.5 || new_n.length_squared() < 0.5 {
            return *self;
        }
        Self {
            origin: self.origin,
            u_axis: new_u.to_array(),
            v_axis: v.to_array(),
            normal: new_n.to_array(),
        }
    }

    /// Rotates the plane around both local U and local V axes (full 2-axis spatial orientation).
    pub fn rotated_uv(&self, angle_u_deg: f64, angle_v_deg: f64) -> Self {
        self.rotated_around_u(angle_u_deg)
            .rotated_around_v(angle_v_deg)
    }

    /// Constructs the exact symmetric midplane between two planar frames (supports parallel,
    /// anti-parallel, and angled planes; rejects degenerate/non-finite normals and guards against
    /// `NaN`/`Inf` in `u_axis` so `u_axis`/`v_axis` are always finite and orthonormal).
    pub fn midplane(a: &Self, b: &Self) -> Option<Self> {
        let oa = DVec3::from_array(a.origin);
        let ob = DVec3::from_array(b.origin);
        let raw_na = DVec3::from_array(a.normal);
        let raw_nb = DVec3::from_array(b.normal);
        if !oa.is_finite() || !ob.is_finite() || !raw_na.is_finite() || !raw_nb.is_finite() {
            return None;
        }
        let na = raw_na.normalize_or_zero();
        let nb = raw_nb.normalize_or_zero();
        if na.length_squared() < 0.5 || nb.length_squared() < 0.5 {
            return None;
        }
        let c = na.dot(nb);
        let (origin, n) = if c.abs() >= 1.0 - 1e-6 {
            // Parallel or anti-parallel planes: midpoint between origins with plane A's normal.
            (oa * 0.5 + ob * 0.5, na)
        } else {
            // Non-parallel planes: exact angle bisector passing through their intersection line.
            let line_dir = na.cross(nb);
            let d2 = line_dir.length_squared();
            let denom = 1.0 - c * c;
            if !d2.is_finite() || d2 < 1e-12 || !denom.is_finite() || denom.abs() < 1e-12 {
                return None;
            }
            let d_a = na.dot(oa);
            let d_b = nb.dot(ob);
            let alpha = (d_a - c * d_b) / denom;
            let beta = (d_b - c * d_a) / denom;
            let p0 = na * alpha + nb * beta;
            let mid_ref = oa * 0.5 + ob * 0.5;
            let origin = p0 + line_dir * (mid_ref.dot(line_dir) / d2);

            // Choose the acute bisector when normals point roughly the same way (c >= 0)
            // and the opposing-wall symmetry bisector when normals face opposite directions
            // (c < 0, e.g. opposite drafted/tapered walls), remaining continuous with both
            // the parallel (c -> +1) and anti-parallel (c -> -1) branches above.
            let n_mid = if c >= 0.0 {
                (na + nb).normalize_or_zero()
            } else {
                (na - nb).normalize_or_zero()
            };
            (origin, n_mid)
        };
        if !n.is_finite() || n.length_squared() < 0.5 {
            return None;
        }
        if !origin.is_finite() {
            return None;
        }
        let mut u = DVec3::ZERO;
        for raw_u in [DVec3::from_array(a.u_axis), DVec3::from_array(b.u_axis)] {
            if raw_u.is_finite() {
                let proj = raw_u - n * raw_u.dot(n);
                if proj.is_finite() && proj.length_squared() >= 1e-6 {
                    u = proj;
                    break;
                }
            }
        }
        if !u.is_finite() || u.length_squared() < 1e-6 {
            let fallback = if n.x.abs() < 0.85 { DVec3::X } else { DVec3::Y };
            u = fallback - n * fallback.dot(n);
        }
        let u = u.normalize_or_zero();
        let v = n.cross(u).normalize_or_zero();
        if !u.is_finite() || !v.is_finite() || u.length_squared() < 0.5 || v.length_squared() < 0.5
        {
            return None;
        }
        Some(Self {
            origin: origin.to_array(),
            u_axis: u.to_array(),
            v_axis: v.to_array(),
            normal: n.to_array(),
        })
    }

    /// Constructs a right-handed tangent plane to a cylinder at azimuth `angle_deg`.
    pub fn from_cylinder_tangent(
        axis_point: [f64; 3],
        axis_dir: [f64; 3],
        radius_mm: f64,
        angle_deg: f64,
    ) -> Option<Self> {
        if !radius_mm.is_finite() || radius_mm < 1e-4 || !angle_deg.is_finite() {
            return None;
        }
        let ap = DVec3::from_array(axis_point);
        let ax = DVec3::from_array(axis_dir).normalize_or_zero();
        if !ap.is_finite() || ax.length_squared() < 0.5 {
            return None;
        }
        let ref_v = if ax.x.abs() < 0.85 {
            DVec3::X
        } else {
            DVec3::Y
        };
        let e1 = (ref_v - ax * ref_v.dot(ax)).normalize();
        let e2 = ax.cross(e1).normalize();
        let (s, c) = angle_deg.to_radians().sin_cos();
        let n = (e1 * c + e2 * s).normalize();
        let origin = ap + n * radius_mm;
        let v = ax;
        let u = v.cross(n).normalize();
        Some(Self {
            origin: origin.to_array(),
            u_axis: u.to_array(),
            v_axis: v.to_array(),
            normal: n.to_array(),
        })
    }

    /// Constructs a right-handed orthonormal plane from three non-collinear 3D points.
    /// Origin = `p1`, +U = normalize(`p2 - p1`), +N = normalize((`p2 - p1`) x (`p3 - p1`)).
    pub fn from_three_points(p1: [f64; 3], p2: [f64; 3], p3: [f64; 3]) -> Option<Self> {
        let a = DVec3::from_array(p1);
        let b = DVec3::from_array(p2);
        let c = DVec3::from_array(p3);
        if !a.is_finite() || !b.is_finite() || !c.is_finite() {
            return None;
        }
        let d1 = b - a;
        let d2 = c - a;
        let l1 = d1.length();
        let l2 = d2.length();
        if l1 < 1e-6 || l2 < 1e-6 {
            return None;
        }
        let u = d1 / l1;
        let n_raw = d1.cross(d2);
        let n_len = n_raw.length();
        // Reject nearly collinear points (sin(theta) < 1e-5)
        if n_len < 1e-5 * l1 * l2 {
            return None;
        }
        let n = n_raw / n_len;
        let v = n.cross(u).normalize();
        Some(Self {
            origin: p1,
            u_axis: u.to_array(),
            v_axis: v.to_array(),
            normal: n.to_array(),
        })
    }

    pub fn to_world(&self, u: f64, v: f64) -> DVec3 {
        DVec3::from_array(self.origin)
            + DVec3::from_array(self.u_axis) * u
            + DVec3::from_array(self.v_axis) * v
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum CurveKind {
    Line,
    Circle,
    Ellipse,
    BSpline,
    #[default]
    Other,
}

impl CurveKind {
    fn from_u8(v: u8) -> Self {
        match v {
            0 => CurveKind::Line,
            1 => CurveKind::Circle,
            2 => CurveKind::Ellipse,
            3 => CurveKind::BSpline,
            _ => CurveKind::Other,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum SurfaceKind {
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    BSpline,
    #[default]
    Other,
}

/// Exact B-Rep hole classification determined in `f64` by [`BrepSolid::analyze_holes_f64`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum HoleClassification {
    /// Both ends proven open (`TopAbs_OUT`), full 360° coverage, single solid, unambiguous.
    Through,
    /// One end open, opposite end closed by an orthogonal planar floor into solid material (`TopAbs_IN`).
    BlindFlat,
    /// One end open, opposite end closed by a coaxial inward-tapering conical drill point in solid material.
    BlindConical,
    /// One end open, opposite end closed by a concave spherical rounded bottom (`GeomAbs_Sphere`) in solid material.
    BlindRoundedSphere,
    /// One end open, opposite end closed by an inward toroidal bottom fillet (`GeomAbs_Torus`) + planar floor.
    BlindFilletedFlat,
    /// Partial cylinder (`< 355°`), stepped/offset bore, cross-drilled, closed cavity, multi-solid, or invalid B-Rep.
    #[default]
    Uncertain,
}

impl HoleClassification {
    pub fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Through,
            1 => Self::BlindFlat,
            2 => Self::BlindConical,
            3 => Self::BlindRoundedSphere,
            4 => Self::BlindFilletedFlat,
            _ => Self::Uncertain,
        }
    }

    pub fn to_u8(self) -> u8 {
        match self {
            Self::Through => 0,
            Self::BlindFlat => 1,
            Self::BlindConical => 2,
            Self::BlindRoundedSphere => 3,
            Self::BlindFilletedFlat => 4,
            Self::Uncertain => 5,
        }
    }

    /// True iff this classification represents a blind hole with a proven closed bottom in material.
    pub fn is_blind(self) -> bool {
        matches!(
            self,
            Self::BlindFlat
                | Self::BlindConical
                | Self::BlindRoundedSphere
                | Self::BlindFilletedFlat
        )
    }

    /// True iff this classification is certified safe for direct [`BrepSolid::edit_recognized_hole`].
    pub fn supports_direct_edit(self) -> bool {
        matches!(self, Self::Through | Self::BlindFlat)
    }
}

/// Exact `f64` B-Rep hole analysis entry returned by [`BrepSolid::analyze_holes_f64`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BrepHoleInfo {
    pub classification: HoleClassification,
    pub wall_face_ids: Vec<u32>,
    pub bottom_face_ids: Vec<u32>,
    pub all_face_ids: Vec<u32>,
    pub radius_mm: f64,
    pub diameter_mm: f64,
    pub depth_mm: f64,
    pub cyl_depth_mm: f64,
    pub axis_origin: [f64; 3],
    pub axis_dir: [f64; 3],
    pub entry_point: [f64; 3],
    pub bottom_point: [f64; 3],
    pub coverage_deg: f64,
    pub solid_index: u32,
    pub solid_count: u32,
    pub remaining_wall_mm: Option<f64>,
    pub editable: bool,
    pub edit_blocked_reason: Option<String>,
}

/// Explicit edit operation mode for [`BrepSolid::edit_recognized_hole`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum RecognizedHoleEditKind {
    /// Modify depth only on a `BlindFlat` hole (rejected on `Through`).
    DepthOnly,
    /// Modify diameter only on a `BlindFlat` or `Through` hole.
    DiameterOnly,
    /// Atomically modify both diameter and depth on a `BlindFlat` hole (rejected on `Through`).
    DiameterAndDepth,
}

impl RecognizedHoleEditKind {
    pub fn to_u8(self) -> u8 {
        match self {
            Self::DepthOnly => 0,
            Self::DiameterOnly => 1,
            Self::DiameterAndDepth => 2,
        }
    }
}

/// Specification for direct, fail-closed editing of a recognized B-Rep hole.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RecognizedHoleEditSpec {
    pub expected_classification: HoleClassification,
    pub wall_face_ids: Vec<u32>,
    pub bottom_face_ids: Vec<u32>,
    pub expected_entry_point: [f64; 3],
    pub expected_axis_dir: [f64; 3],
    pub expected_diameter_mm: f64,
    pub expected_depth_mm: f64,
    pub edit_kind: RecognizedHoleEditKind,
    pub target_diameter_mm: Option<f64>,
    pub target_depth_mm: Option<f64>,
}

/// Post-op verified metrics returned by [`BrepSolid::edit_recognized_hole`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RecognizedHoleEditResult {
    pub volume_before_mm3: f64,
    pub volume_after_mm3: f64,
    pub actual_delta_volume_mm3: f64,
    pub expected_delta_volume_mm3: f64,
    pub old_diameter_mm: f64,
    pub new_diameter_mm: f64,
    pub old_depth_mm: f64,
    pub new_depth_mm: f64,
}

impl SurfaceKind {
    fn from_u8(v: u8) -> Self {
        match v {
            0 => SurfaceKind::Plane,
            1 => SurfaceKind::Cylinder,
            2 => SurfaceKind::Cone,
            3 => SurfaceKind::Sphere,
            4 => SurfaceKind::Torus,
            5 => SurfaceKind::BSpline,
            _ => SurfaceKind::Other,
        }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct FaceInfo {
    pub id: u32,
    pub area_mm2: f64,
    pub centroid: [f32; 3],
    /// Exact `f64` world-space face centroid (mm) from OCCT `BRepGProp::SurfaceProperties`,
    /// immune to `f32` quantization at large world coordinates (`250,000+ mm`).
    #[serde(default)]
    pub centroid_f64: Option<[f64; 3]>,
    pub normal: [f32; 3],
    pub is_planar: bool,
    pub is_cylindrical: bool,
    #[serde(default)]
    pub is_internal: bool,
    pub radius_mm: f64,
    /// Exact OCCT B-Rep parametric angular span of a cylindrical face in radians (`[0, 2*PI]`).
    #[serde(default)]
    pub cyl_u_span_rad: f64,
    /// Exact OCCT B-Rep axial V-parameter length of a cylindrical face in mm.
    #[serde(default)]
    pub cyl_v_span_mm: f64,
    /// True if this cylindrical B-Rep face possesses a closed (>= 355 deg) coaxial circular boundary edge.
    #[serde(default)]
    pub has_closed_circular_edge: bool,
    #[serde(default)]
    pub axis_origin: [f32; 3],
    /// Exact `f64` cylindrical/conical axis origin (mm) from OCCT, immune to `f32` quantization.
    #[serde(default)]
    pub axis_origin_f64: Option<[f64; 3]>,
    #[serde(default)]
    pub surface_type: SurfaceKind,
    #[serde(default)]
    pub bbox_min: [f32; 3],
    #[serde(default)]
    pub bbox_max: [f32; 3],
    /// Exact `f64` world-space face bounding box minimum (mm) from OCCT `BRepBndLib`.
    #[serde(default)]
    pub bbox_min_f64: Option<[f64; 3]>,
    /// Exact `f64` world-space face bounding box maximum (mm) from OCCT `BRepBndLib`.
    #[serde(default)]
    pub bbox_max_f64: Option<[f64; 3]>,
    #[serde(default)]
    pub adjacency_hash: u64,
}

impl FaceInfo {
    /// Returns `true` when exact `f64` OCCT face centroid metadata is present and finite.
    pub fn has_exact_centroid_f64(&self) -> bool {
        self.centroid_f64
            .map(|c| c.iter().all(|v| v.is_finite()))
            .unwrap_or(false)
    }

    /// Returns the exact `f64` world-space face centroid (mm) when available from OCCT,
    /// falling back to `f64::from(self.centroid)` for legacy deserialized or synthetic faces.
    pub fn centroid_world_f64(&self) -> [f64; 3] {
        if let Some(c) = self.centroid_f64 {
            if c.iter().all(|v| v.is_finite()) {
                return c;
            }
        }
        [
            f64::from(self.centroid[0]),
            f64::from(self.centroid[1]),
            f64::from(self.centroid[2]),
        ]
    }

    /// Returns the exact `f64` world-space axis origin (mm) when available from OCCT,
    /// falling back to `f64::from(self.axis_origin)` for legacy deserialized or synthetic faces.
    pub fn axis_origin_world_f64(&self) -> [f64; 3] {
        if let Some(a) = self.axis_origin_f64 {
            if a.iter().all(|v| v.is_finite()) {
                return a;
            }
        }
        [
            f64::from(self.axis_origin[0]),
            f64::from(self.axis_origin[1]),
            f64::from(self.axis_origin[2]),
        ]
    }

    /// Returns the exact `f64` world-space face bbox minimum (mm) when available from OCCT.
    pub fn bbox_min_world_f64(&self) -> [f64; 3] {
        if let Some(b) = self.bbox_min_f64 {
            if b.iter().all(|v| v.is_finite()) {
                return b;
            }
        }
        [
            f64::from(self.bbox_min[0]),
            f64::from(self.bbox_min[1]),
            f64::from(self.bbox_min[2]),
        ]
    }

    /// Returns the exact `f64` world-space face bbox maximum (mm) when available from OCCT.
    pub fn bbox_max_world_f64(&self) -> [f64; 3] {
        if let Some(b) = self.bbox_max_f64 {
            if b.iter().all(|v| v.is_finite()) {
                return b;
            }
        }
        [
            f64::from(self.bbox_max[0]),
            f64::from(self.bbox_max[1]),
            f64::from(self.bbox_max[2]),
        ]
    }
}

/// Three-state certification status of an analytical B-Rep point projection.
/// Never coerces an unknown or non-finite projection residual to `0.0`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum BrepProjectionStatus {
    /// Projection failed or produced non-finite coordinates, normal, distance, or residual.
    #[default]
    Invalid,
    /// Closest point and finite tolerance bound found, but global certification or UV residual was incomplete.
    Unverified,
    /// Globally certified across all solid faces with verified finite on-surface residual.
    Valid,
}

/// Exact double-precision projection of a 3D point onto the closest trimmed B-Rep face via OCCT,
/// certified globally across all solid faces via exact analytical face AABB lower bounds.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct BrepPointProjection {
    pub closest_mm: [f64; 3],
    pub normal: [f64; 3],
    pub signed_distance_mm: f64,
    #[serde(default)]
    pub projection_residual_mm: f64,
    pub face_id: u32,
    #[serde(default)]
    pub status: BrepProjectionStatus,
    #[serde(default)]
    pub globally_certified: bool,
    pub valid: bool,
}

impl BrepPointProjection {
    /// Strictly validates and classifies a raw B-Rep projection result into the three-state
    /// [`BrepProjectionStatus`] contract (`Valid` / `Unverified` / `Invalid`). Any non-finite
    /// coordinate, normal, signed distance, or projection residual is rejected as `Invalid`
    /// (`valid = false`, `globally_certified = false`, `projection_residual_mm = NaN`), never
    /// coerced to `0.0`.
    #[allow(clippy::too_many_arguments)]
    pub fn classify_raw(
        closest_mm: [f64; 3],
        normal: [f64; 3],
        signed_distance_mm: f64,
        projection_residual_mm: f64,
        face_id: u32,
        raw_status_code: u8,
        raw_globally_certified: bool,
        raw_valid: bool,
    ) -> Self {
        let geom_finite = closest_mm.iter().all(|v| v.is_finite())
            && normal.iter().all(|v| v.is_finite())
            && signed_distance_mm.is_finite();
        let residual_finite = projection_residual_mm.is_finite() && projection_residual_mm >= 0.0;
        if !raw_valid || !geom_finite || !residual_finite || face_id == 0 || raw_status_code == 0 {
            return Self {
                closest_mm,
                normal,
                signed_distance_mm: if geom_finite {
                    signed_distance_mm
                } else {
                    f64::NAN
                },
                projection_residual_mm: f64::NAN,
                face_id,
                status: BrepProjectionStatus::Invalid,
                globally_certified: false,
                valid: false,
            };
        }
        if raw_status_code == 2 && raw_globally_certified {
            Self {
                closest_mm,
                normal,
                signed_distance_mm,
                projection_residual_mm,
                face_id,
                status: BrepProjectionStatus::Valid,
                globally_certified: true,
                valid: true,
            }
        } else {
            Self {
                closest_mm,
                normal,
                signed_distance_mm,
                projection_residual_mm,
                face_id,
                status: BrepProjectionStatus::Unverified,
                globally_certified: false,
                valid: true,
            }
        }
    }
}

/// Telemetry emitted by the scale- and feature-aware `GeometryTolerancePolicy` after a Boolean operation.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct BooleanRecoveryReport {
    pub used_boolean: bool,
    pub stage_used: u32,
    pub healing_applied: bool,
    pub fuzzy_used_mm: f64,
    pub max_allowed_fuzzy_mm: f64,
    pub min_edge_length_mm: f64,
    pub model_scale_mm: f64,
    pub max_existing_tol_mm: f64,
    pub min_gap_guard_mm: f64,
    pub healing_ambiguous_faces: u32,
    pub healing_unmatched_faces: u32,
}

/// Strict global 1:1 face-matching audit between a pre-healing and post-healing B-Rep shape.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct HealingMatchAudit {
    pub orig_face_count: u32,
    pub healed_face_count: u32,
    pub matched_count: u32,
    pub ambiguous_count: u32,
    pub unmatched_count: u32,
    pub matched_pairs: Vec<(u32, u32)>,
}

/// Result of the exact global bipartite Hungarian (Kuhn-Munkres) face assignment solver with
/// global second-best ambiguity verification.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct BipartiteAssignmentAudit {
    pub matched_count: u32,
    pub ambiguous_count: u32,
    pub unmatched_count: u32,
    /// For each source row `i`, assigned 1-based target column (`0` if unmatched or ambiguous).
    pub assigned_cur_1based: Vec<u32>,
    pub is_ambiguous: Vec<bool>,
}

/// Runs the exact C++ Kuhn-Munkres global bipartite assignment + second-best ambiguity verifier
/// on an `n_src × n_cur` row-major cost matrix (pass `f64::INFINITY` for forbidden edges).
pub fn solve_bipartite_face_assignment(
    n_src: u32,
    n_cur: u32,
    flat_costs: &[f64],
) -> BipartiteAssignmentAudit {
    let r = ffi::solve_bipartite_face_assignment_ffi(n_src, n_cur, flat_costs);
    BipartiteAssignmentAudit {
        matched_count: r.matched_count,
        ambiguous_count: r.ambiguous_count,
        unmatched_count: r.unmatched_count,
        assigned_cur_1based: r.assigned_cur_1based,
        is_ambiguous: r.is_ambiguous,
    }
}

/// Evaluates the exact C++ healing identity prerequisites (normals mandatory on BOTH faces;
/// curvature mandatory on BOTH faces for non-planar surfaces — never silently skipped).
pub fn check_healing_geom_prerequisites(
    is_planar: bool,
    has_normal_a: bool,
    has_normal_b: bool,
    has_curv_a: bool,
    has_curv_b: bool,
) -> bool {
    ffi::check_healing_geom_prerequisites_ffi(
        is_planar,
        has_normal_a,
        has_normal_b,
        has_curv_a,
        has_curv_b,
    )
}

/// Default maximum deferred OCCT handle slots in the preallocated retirement ring buffer.
pub const DEFAULT_OCCT_RETIRE_MAX_SLOTS: u64 = 256;

/// Default conservative maximum deferred OCCT memory budget (128 MiB) before synchronous backpressure.
pub const DEFAULT_OCCT_RETIRE_MAX_BYTES: u64 = 128 * 1024 * 1024;

/// Contention profile of the global OCCT fair reentrant kernel mutex (`OcctScopedLock`).
///
/// Backward-compatible 4-field summary: `contended`, `total_wait_ns`, and `max_wait_ns`
/// include both completed and cancelled lock waits.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct OcctMutexProfile {
    pub acquisitions: u64,
    pub contended: u64,
    pub total_wait_ns: u64,
    pub max_wait_ns: u64,
}

/// Detailed process-wide contention, cancellation-wait, outermost hold, and unlock-rejection
/// profile of the global OCCT kernel mutex.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct OcctGlobalMutexProfile {
    pub acquisitions: u64,
    pub contended: u64,
    pub cancelled_waits: u64,
    pub total_wait_ns: u64,
    pub cancelled_wait_ns: u64,
    pub max_wait_ns: u64,
    pub total_hold_ns: u64,
    #[serde(default)]
    pub wrong_owner_unlock_rejections: u64,
    #[serde(default)]
    pub double_unlock_rejections: u64,
}

/// Per-thread contention, cancellation-wait, outermost hold, and unlock-rejection profile of
/// the OCCT kernel mutex.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct OcctThreadMutexProfile {
    pub acquisitions: u64,
    pub contended: u64,
    pub cancelled_waits: u64,
    pub total_wait_ns: u64,
    pub cancelled_wait_ns: u64,
    pub max_wait_ns: u64,
    pub total_hold_ns: u64,
    #[serde(default)]
    pub wrong_owner_unlock_rejections: u64,
    #[serde(default)]
    pub double_unlock_rejections: u64,
}

/// Explicit observable result of an unlock attempt on the OCCT fair kernel mutex.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(u8)]
pub enum OcctUnlockStatus {
    Unlocked = 0,
    WrongOwner = 1,
    DoubleUnlock = 2,
}

impl OcctUnlockStatus {
    fn from_u8(code: u8) -> Self {
        match code {
            0 => Self::Unlocked,
            1 => Self::WrongOwner,
            _ => Self::DoubleUnlock,
        }
    }
}

/// Honest native OCCT memory ledger combining live topological/triangulation measurements,
/// deferred retirement queue bytes, configured retirement cap, and live OS process RSS.
///
/// `measured_estimated_bytes` (`live_measured_bytes + retired_bytes`) reflects measured OCCT
/// B-Rep topology, NURBS/Bezier poles/knots, PCurves, and embedded `Poly_Triangulation` /
/// `Poly_Polygon*` buffers — never a static `4096`-byte placeholder — while `real_rss_bytes`
/// reports true OS process resident memory so callers can inspect estimated vs real memory
/// transparently without false hard-realtime guarantees.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct OcctMemoryLedger {
    pub live_handle_count: u64,
    pub live_measured_bytes: u64,
    pub high_water_live_bytes: u64,
    pub retired_count: u64,
    pub retired_bytes: u64,
    pub measured_estimated_bytes: u64,
    pub cap_bytes: u64,
    pub cap_slots: u64,
    pub real_rss_bytes: u64,
    pub live_underflow_guards: u64,
}

/// Non-`Send` RAII lock guard holding the global OCCT kernel mutex for deterministic
/// barrier-based concurrency and unlock-rejection tests.
pub struct ScopedOcctKernelLockForTest {
    _guard: cxx::UniquePtr<ffi::OcctTestLockGuard>,
}

/// Bounded deferred OCCT handle retirement telemetry (`ShapeHandle`, `ShapeBatchBuilder`,
/// `AssemblyStepBuilder`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct OcctRetirementTelemetry {
    pub deferred_total: u64,
    pub drained_total: u64,
    pub inline_destroyed_total: u64,
    pub backpressure_sync_total: u64,
    pub pending_count: u64,
    pub high_water_count: u64,
    pub pending_bytes: u64,
    pub high_water_bytes: u64,
    pub max_slots: u64,
    pub max_bytes: u64,
}

/// RAII guard returned by [`set_occt_retirement_caps_for_test`] that restores the previous
/// bounded retirement queue limits on drop (even during panic unwind).
pub struct ScopedOcctRetireCapsGuard {
    prev_slots: u64,
    prev_bytes: u64,
}

impl Drop for ScopedOcctRetireCapsGuard {
    fn drop(&mut self) {
        let _ = ffi::set_occt_retirement_caps_for_test(self.prev_slots, self.prev_bytes);
    }
}

/// Returns the live OpenCASCADE Technology (OCCT) kernel version string linked into this binary
/// (e.g. `"7.8.1"` or `"7.9.3"`), cached once via `OnceLock` for deterministic cache & evidence keys.
pub fn occt_version() -> &'static str {
    static VERSION: std::sync::OnceLock<String> = std::sync::OnceLock::new();
    VERSION.get_or_init(ffi::occt_version_string).as_str()
}

/// Returns the cumulative OCCT kernel mutex acquisition & contention profile since process start
/// (or since the last [`reset_occt_mutex_profile`] call).
pub fn occt_mutex_profile() -> OcctMutexProfile {
    let p = ffi::get_occt_mutex_profile();
    OcctMutexProfile {
        acquisitions: p.acquisitions,
        contended: p.contended,
        total_wait_ns: p.total_wait_ns,
        max_wait_ns: p.max_wait_ns,
    }
}

/// Resets the cumulative process-wide OCCT kernel mutex contention counters (for targeted benchmarks/profiling).
pub fn reset_occt_mutex_profile() {
    ffi::reset_occt_mutex_profile();
}

/// Returns the detailed process-wide OCCT kernel mutex profile including cancelled waits,
/// outermost hold time, and observable wrong-owner/double-unlock rejection counters.
pub fn occt_global_mutex_profile() -> OcctGlobalMutexProfile {
    let p = ffi::get_occt_global_mutex_profile();
    OcctGlobalMutexProfile {
        acquisitions: p.acquisitions,
        contended: p.contended,
        cancelled_waits: p.cancelled_waits,
        total_wait_ns: p.total_wait_ns,
        cancelled_wait_ns: p.cancelled_wait_ns,
        max_wait_ns: p.max_wait_ns,
        total_hold_ns: p.total_hold_ns,
        wrong_owner_unlock_rejections: p.wrong_owner_unlock_rejections,
        double_unlock_rejections: p.double_unlock_rejections,
    }
}

/// Returns the current OS thread's OCCT kernel mutex contention, cancelled-wait, outermost
/// hold, and unlock-rejection profile since thread start (or since [`reset_occt_thread_mutex_profile`]).
pub fn occt_thread_mutex_profile() -> OcctThreadMutexProfile {
    let p = ffi::get_occt_thread_mutex_profile();
    OcctThreadMutexProfile {
        acquisitions: p.acquisitions,
        contended: p.contended,
        cancelled_waits: p.cancelled_waits,
        total_wait_ns: p.total_wait_ns,
        cancelled_wait_ns: p.cancelled_wait_ns,
        max_wait_ns: p.max_wait_ns,
        total_hold_ns: p.total_hold_ns,
        wrong_owner_unlock_rejections: p.wrong_owner_unlock_rejections,
        double_unlock_rejections: p.double_unlock_rejections,
    }
}

/// Resets the current OS thread's OCCT kernel mutex contention profile.
pub fn reset_occt_thread_mutex_profile() {
    ffi::reset_occt_thread_mutex_profile();
}

/// Returns a consistent snapshot of bounded deferred OCCT handle retirement telemetry.
pub fn occt_retirement_telemetry() -> OcctRetirementTelemetry {
    let t = ffi::get_occt_retirement_telemetry();
    OcctRetirementTelemetry {
        deferred_total: t.deferred_total,
        drained_total: t.drained_total,
        inline_destroyed_total: t.inline_destroyed_total,
        backpressure_sync_total: t.backpressure_sync_total,
        pending_count: t.pending_count,
        high_water_count: t.high_water_count,
        pending_bytes: t.pending_bytes,
        high_water_bytes: t.high_water_bytes,
        max_slots: t.max_slots,
        max_bytes: t.max_bytes,
    }
}

/// Resets cumulative retirement counters (`deferred_total`, `drained_total`,
/// `inline_destroyed_total`, `backpressure_sync_total`) and resets high-water marks to the
/// current pending levels.
pub fn reset_occt_retirement_telemetry() {
    ffi::reset_occt_retirement_telemetry();
}

/// Synchronously drains all pending deferred OCCT handle destructions under the global kernel
/// mutex until `pending_count == 0`, returning the number of items drained.
pub fn drain_retired_occt_resources() -> u64 {
    ffi::drain_retired_occt_resources()
}

/// Temporarily overrides the bounded retirement ring buffer caps (`max_slots` clamped to
/// `1..=256`, `max_bytes >= 1`) for deterministic backpressure tests and restores the previous
/// limits when the returned guard is dropped.
pub fn set_occt_retirement_caps_for_test(
    max_slots: u64,
    max_bytes: u64,
) -> ScopedOcctRetireCapsGuard {
    let prev = ffi::set_occt_retirement_caps_for_test(max_slots, max_bytes);
    ScopedOcctRetireCapsGuard {
        prev_slots: prev.max_slots,
        prev_bytes: prev.max_bytes,
    }
}

/// Reads the live OS process resident set size (RSS) in bytes (`0` if unsupported/unavailable).
fn kernel_process_rss_bytes() -> u64 {
    #[cfg(target_os = "macos")]
    {
        #[repr(C)]
        struct MachTaskBasicInfo {
            virtual_size: u64,
            resident_size: u64,
            resident_size_max: u64,
            user_time: [u32; 2],
            system_time: [u32; 2],
            policy: i32,
            suspend_count: i32,
        }
        const MACH_TASK_BASIC_INFO: u32 = 20;
        extern "C" {
            static mach_task_self_: u32;
            fn task_info(
                target_task: u32,
                flavor: u32,
                task_info_out: *mut MachTaskBasicInfo,
                task_info_out_cnt: *mut u32,
            ) -> i32;
        }
        let mut info = MachTaskBasicInfo {
            virtual_size: 0,
            resident_size: 0,
            resident_size_max: 0,
            user_time: [0, 0],
            system_time: [0, 0],
            policy: 0,
            suspend_count: 0,
        };
        let mut count =
            (std::mem::size_of::<MachTaskBasicInfo>() / std::mem::size_of::<u32>()) as u32;
        // SAFETY: `info` is initialized and `count` matches `MACH_TASK_BASIC_INFO_COUNT`.
        let kr = unsafe { task_info(mach_task_self_, MACH_TASK_BASIC_INFO, &mut info, &mut count) };
        if kr == 0 {
            info.resident_size
        } else {
            0
        }
    }
    #[cfg(target_os = "linux")]
    {
        let Ok(status) = std::fs::read_to_string("/proc/self/status") else {
            return 0;
        };
        for line in status.lines() {
            if let Some(rest) = line.strip_prefix("VmRSS:") {
                if let Some(kb_str) = rest.split_whitespace().next() {
                    if let Ok(kb) = kb_str.parse::<u64>() {
                        return kb.saturating_mul(1024);
                    }
                }
            }
        }
        0
    }
    #[cfg(target_os = "windows")]
    {
        #[repr(C)]
        struct ProcessMemoryCounters {
            cb: u32,
            page_fault_count: u32,
            peak_working_set_size: usize,
            working_set_size: usize,
            quota_peak_paged_pool_usage: usize,
            quota_paged_pool_usage: usize,
            quota_peak_non_paged_pool_usage: usize,
            quota_non_paged_pool_usage: usize,
            pagefile_usage: usize,
            peak_pagefile_usage: usize,
        }
        #[link(name = "kernel32")]
        extern "system" {
            fn GetCurrentProcess() -> *mut std::ffi::c_void;
            fn K32GetProcessMemoryInfo(
                process: *mut std::ffi::c_void,
                ppsmem_counters: *mut ProcessMemoryCounters,
                cb: u32,
            ) -> i32;
        }
        let mut counters = ProcessMemoryCounters {
            cb: std::mem::size_of::<ProcessMemoryCounters>() as u32,
            page_fault_count: 0,
            peak_working_set_size: 0,
            working_set_size: 0,
            quota_peak_paged_pool_usage: 0,
            quota_paged_pool_usage: 0,
            quota_peak_non_paged_pool_usage: 0,
            quota_non_paged_pool_usage: 0,
            pagefile_usage: 0,
            peak_pagefile_usage: 0,
        };
        // SAFETY: `counters.cb` is exact struct size and `GetCurrentProcess()` returns the pseudo-handle.
        let ok =
            unsafe { K32GetProcessMemoryInfo(GetCurrentProcess(), &mut counters, counters.cb) };
        if ok != 0 {
            counters.working_set_size as u64
        } else {
            0
        }
    }
    #[cfg(not(any(target_os = "macos", target_os = "linux", target_os = "windows")))]
    {
        0
    }
}

/// Returns a consistent snapshot of the honest native OCCT memory ledger (`live_measured_bytes`,
/// `retired_bytes`, `measured_estimated_bytes`, `cap_bytes`, and live OS `real_rss_bytes`).
pub fn occt_memory_ledger() -> OcctMemoryLedger {
    let l = ffi::get_occt_memory_ledger();
    OcctMemoryLedger {
        live_handle_count: l.live_handle_count,
        live_measured_bytes: l.live_measured_bytes,
        high_water_live_bytes: l.high_water_live_bytes,
        retired_count: l.retired_count,
        retired_bytes: l.retired_bytes,
        measured_estimated_bytes: l.measured_estimated_bytes,
        cap_bytes: l.cap_bytes,
        cap_slots: l.cap_slots,
        real_rss_bytes: kernel_process_rss_bytes(),
        live_underflow_guards: l.live_underflow_guards,
    }
}

/// Resets the live-memory high-water mark to the current `live_measured_bytes`.
pub fn reset_occt_memory_ledger_high_water() {
    ffi::reset_occt_memory_ledger_high_water();
}

/// Attempts an unlock directly on the global OCCT kernel mutex for negative unlock-rejection tests
/// (fail-closed: rejects wrong-owner and double unlock without corrupting lock ownership).
pub fn try_unlock_occt_kernel_mutex_for_test() -> OcctUnlockStatus {
    OcctUnlockStatus::from_u8(ffi::try_unlock_occt_kernel_mutex_for_test())
}

/// Returns the number of waiters currently queued on the global OCCT kernel mutex (for deterministic
/// barrier-synchronized concurrency tests).
pub fn occt_kernel_mutex_queued_waiters_for_test() -> usize {
    ffi::occt_kernel_mutex_queued_waiters_for_test()
}

/// Acquires the global OCCT kernel mutex in blocking FIFO order and returns an RAII guard that
/// releases it on drop (for deterministic barrier tests).
pub fn acquire_occt_kernel_lock_for_test() -> ScopedOcctKernelLockForTest {
    ScopedOcctKernelLockForTest {
        _guard: ffi::acquire_occt_kernel_lock_for_test(),
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct EdgeInfo {
    pub id: u32,
    pub length_mm: f64,
    pub midpoint: [f32; 3],
    /// Exact `f64` world-space curve midpoint (mm) from OCCT `BRepAdaptor_Curve::D1`,
    /// immune to `f32` quantization at large world coordinates (`250,000+ mm`).
    #[serde(default)]
    pub midpoint_f64: Option<[f64; 3]>,
    pub is_circular: bool,
    pub radius_mm: f64,
    #[serde(default)]
    pub curve_type: CurveKind,
    #[serde(default)]
    pub tangent: [f32; 3],
    #[serde(default)]
    pub bbox_min: [f32; 3],
    #[serde(default)]
    pub bbox_max: [f32; 3],
    /// Exact `f64` world-space edge bounding box minimum (mm) from OCCT `BRepBndLib`.
    #[serde(default)]
    pub bbox_min_f64: Option<[f64; 3]>,
    /// Exact `f64` world-space edge bounding box maximum (mm) from OCCT `BRepBndLib`.
    #[serde(default)]
    pub bbox_max_f64: Option<[f64; 3]>,
    #[serde(default)]
    pub face_ids: Vec<u32>,
    #[serde(default)]
    pub adjacent_normals: Vec<[f32; 3]>,
    #[serde(default)]
    pub adjacent_surface_types: Vec<SurfaceKind>,
}

impl EdgeInfo {
    /// Returns `true` when exact `f64` OCCT edge midpoint metadata is present and finite.
    pub fn has_exact_midpoint_f64(&self) -> bool {
        self.midpoint_f64
            .map(|m| m.iter().all(|v| v.is_finite()))
            .unwrap_or(false)
    }

    /// Returns the exact `f64` world-space edge midpoint (mm) when available from OCCT,
    /// falling back to `f64::from(self.midpoint)` for legacy deserialized or synthetic edges.
    pub fn midpoint_world_f64(&self) -> [f64; 3] {
        if let Some(m) = self.midpoint_f64 {
            if m.iter().all(|v| v.is_finite()) {
                return m;
            }
        }
        [
            f64::from(self.midpoint[0]),
            f64::from(self.midpoint[1]),
            f64::from(self.midpoint[2]),
        ]
    }

    /// Returns the exact `f64` world-space edge bbox minimum (mm) when available from OCCT.
    pub fn bbox_min_world_f64(&self) -> [f64; 3] {
        if let Some(b) = self.bbox_min_f64 {
            if b.iter().all(|v| v.is_finite()) {
                return b;
            }
        }
        [
            f64::from(self.bbox_min[0]),
            f64::from(self.bbox_min[1]),
            f64::from(self.bbox_min[2]),
        ]
    }

    /// Returns the exact `f64` world-space edge bbox maximum (mm) when available from OCCT.
    pub fn bbox_max_world_f64(&self) -> [f64; 3] {
        if let Some(b) = self.bbox_max_f64 {
            if b.iter().all(|v| v.is_finite()) {
                return b;
            }
        }
        [
            f64::from(self.bbox_max[0]),
            f64::from(self.bbox_max[1]),
            f64::from(self.bbox_max[2]),
        ]
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct RenderMesh {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub vert_face_ids: Vec<u32>,
    pub indices: Vec<u32>,
    pub edge_positions: Vec<[f32; 3]>,
    pub edge_segment_ids: Vec<u32>,
    pub faces: Vec<FaceInfo>,
    pub edges: Vec<EdgeInfo>,
    /// Exact `f64` floating-origin anchor (mm) subtracted in C++ from OCCT `gp_Pnt` vertices before
    /// `f32` conversion so `local_positions` and `local_edge_positions` retain sub-micron fidelity
    /// even at `100,000,000+ mm` world coordinates.
    #[serde(default)]
    pub origin_offset_mm: [f64; 3],
    /// Lossless floating-origin-relative vertex positions `(world_f64 - origin_offset_mm) as f32`.
    #[serde(default)]
    pub local_positions: Vec<[f32; 3]>,
    /// Lossless floating-origin-relative edge polyline positions `(world_f64 - origin_offset_mm) as f32`.
    #[serde(default)]
    pub local_edge_positions: Vec<[f32; 3]>,
}

/// Overall industrial quality classification for a tessellated triangle mesh.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum MeshQualityGrade {
    Excellent,
    Good,
    Warning,
    Defective,
}

/// Quantitative watertightness, manifoldness, triangle-shape, and volume-accuracy audit
/// of a tessellated [`RenderMesh`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MeshQualityReport {
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub unique_welded_vertices: usize,
    pub boundary_edge_count: usize,
    pub non_manifold_edge_count: usize,
    pub watertight: bool,
    pub degenerate_triangle_count: usize,
    pub min_angle_deg: f64,
    pub max_aspect_ratio: f64,
    pub mean_aspect_ratio: f64,
    pub min_edge_mm: f64,
    pub max_edge_mm: f64,
    pub mesh_volume_mm3: f64,
    pub brep_volume_mm3: Option<f64>,
    pub brep_volume_error_pct: Option<f64>,
    pub grade: MeshQualityGrade,
    pub issues: Vec<String>,
}

impl RenderMesh {
    /// Returns `true` when lossless pre-quantized floating-origin local vertex coordinates are present.
    pub fn has_floating_origin_local(&self) -> bool {
        !self.local_positions.is_empty() && self.local_positions.len() == self.positions.len()
    }

    /// Returns `true` when lossless pre-quantized floating-origin local edge endpoints are present.
    pub fn has_floating_origin_local_edges(&self) -> bool {
        !self.local_edge_positions.is_empty()
            && self.local_edge_positions.len() == self.edge_positions.len()
    }

    /// Reconstructs the `f64` world-space coordinate of vertex `idx` using `origin_offset_mm + local_positions[idx]`
    /// when available (preserving sub-micron deltas even at `1e8+ mm`), falling back to `positions[idx]`.
    pub fn world_position_f64(&self, idx: usize) -> Option<[f64; 3]> {
        if self.has_floating_origin_local() {
            let lp = *self.local_positions.get(idx)?;
            Some([
                self.origin_offset_mm[0] + f64::from(lp[0]),
                self.origin_offset_mm[1] + f64::from(lp[1]),
                self.origin_offset_mm[2] + f64::from(lp[2]),
            ])
        } else {
            let wp = *self.positions.get(idx)?;
            Some([f64::from(wp[0]), f64::from(wp[1]), f64::from(wp[2])])
        }
    }

    /// Computes vertex `idx` relative to an arbitrary `f64` floating-origin camera anchor `anchor_mm`
    /// without `f32` world-coordinate quantization loss (`(origin_offset_mm - anchor_mm) + local_f32`).
    pub fn position_relative_to_f64(&self, idx: usize, anchor_mm: [f64; 3]) -> Option<[f32; 3]> {
        if self.has_floating_origin_local() {
            let lp = *self.local_positions.get(idx)?;
            Some([
                ((self.origin_offset_mm[0] - anchor_mm[0]) + f64::from(lp[0])) as f32,
                ((self.origin_offset_mm[1] - anchor_mm[1]) + f64::from(lp[1])) as f32,
                ((self.origin_offset_mm[2] - anchor_mm[2]) + f64::from(lp[2])) as f32,
            ])
        } else {
            let wp = *self.positions.get(idx)?;
            Some([
                (f64::from(wp[0]) - anchor_mm[0]) as f32,
                (f64::from(wp[1]) - anchor_mm[1]) as f32,
                (f64::from(wp[2]) - anchor_mm[2]) as f32,
            ])
        }
    }

    /// Reconstructs the `f64` world-space coordinate of edge polyline endpoint `idx` using
    /// `origin_offset_mm + local_edge_positions[idx]` when available, falling back to `edge_positions[idx]`.
    pub fn edge_world_position_f64(&self, idx: usize) -> Option<[f64; 3]> {
        if self.has_floating_origin_local_edges() {
            let lp = *self.local_edge_positions.get(idx)?;
            Some([
                self.origin_offset_mm[0] + f64::from(lp[0]),
                self.origin_offset_mm[1] + f64::from(lp[1]),
                self.origin_offset_mm[2] + f64::from(lp[2]),
            ])
        } else {
            let wp = *self.edge_positions.get(idx)?;
            Some([f64::from(wp[0]), f64::from(wp[1]), f64::from(wp[2])])
        }
    }

    /// Computes edge polyline endpoint `idx` relative to an arbitrary `f64` floating-origin anchor
    /// without `f32` world-coordinate quantization loss.
    pub fn edge_position_relative_to_f64(
        &self,
        idx: usize,
        anchor_mm: [f64; 3],
    ) -> Option<[f32; 3]> {
        if self.has_floating_origin_local_edges() {
            let lp = *self.local_edge_positions.get(idx)?;
            Some([
                ((self.origin_offset_mm[0] - anchor_mm[0]) + f64::from(lp[0])) as f32,
                ((self.origin_offset_mm[1] - anchor_mm[1]) + f64::from(lp[1])) as f32,
                ((self.origin_offset_mm[2] - anchor_mm[2]) + f64::from(lp[2])) as f32,
            ])
        } else {
            let wp = *self.edge_positions.get(idx)?;
            Some([
                (f64::from(wp[0]) - anchor_mm[0]) as f32,
                (f64::from(wp[1]) - anchor_mm[1]) as f32,
                (f64::from(wp[2]) - anchor_mm[2]) as f32,
            ])
        }
    }

    /// Computes a deterministic FIPS 180-4 SHA-256 digest over the COMPLETE render-mesh geometry
    /// and topology: floating-origin anchor `origin_offset_mm`, EVERY vertex in `f64` world space
    /// AND raw `positions` / `local_positions`, EVERY vertex normal, EVERY `vert_face_ids` entry,
    /// EVERY triangle index triple in `indices`, and EVERY canonical `mesh.faces` entry.
    ///
    /// Fails closed (`Err`) if buffer lengths disagree or any coordinate/normal/face datum is non-finite.
    pub fn complete_geometry_sha256_bytes(&self) -> Result<[u8; 32], String> {
        let n_verts = self.positions.len();
        if self.normals.len() != n_verts || self.vert_face_ids.len() != n_verts {
            return Err(format!(
                "Inkonsistente RenderMesh-Pufferlaengen fuer Provenienz-Hash (positions={}, normals={}, vert_face_ids={}).",
                n_verts,
                self.normals.len(),
                self.vert_face_ids.len()
            ));
        }
        if !self.local_positions.is_empty() && self.local_positions.len() != n_verts {
            return Err(format!(
                "Inkonsistente local_positions-Laenge ({} vs positions={n_verts}).",
                self.local_positions.len()
            ));
        }
        let mut hasher = KernelSha256::new();
        hasher.update(b"hainbuch-kernel-complete-mesh-v1\0");
        for (k, &o) in self.origin_offset_mm.iter().enumerate() {
            hasher.update_f64_canonical(o, "origin_offset_mm", k)?;
        }
        let has_local = self.has_floating_origin_local();
        hasher.update(&[u8::from(has_local)]);
        hasher.update(&(n_verts as u64).to_le_bytes());

        for vi in 0..n_verts {
            let wp = self
                .world_position_f64(vi)
                .ok_or_else(|| format!("Fehlende Vertex-Koordinate bei Index {vi}."))?;
            let p = self.positions[vi];
            let n = self.normals[vi];
            let mut vbuf = [0u8; 64];
            let mut pos = 0usize;
            for (k, v) in wp.into_iter().enumerate() {
                if !v.is_finite() {
                    return Err(format!(
                        "Nicht-endlicher f64-Wert in Kernel-Provenienz-Hash (world_position_f64[{vi}.{k}])."
                    ));
                }
                let norm = if v == 0.0 { 0.0_f64 } else { v };
                vbuf[pos..pos + 8].copy_from_slice(&norm.to_bits().to_le_bytes());
                pos += 8;
            }
            for (k, v) in p.into_iter().enumerate() {
                if !v.is_finite() {
                    return Err(format!(
                        "Nicht-endlicher f32-Wert in Kernel-Provenienz-Hash (positions[{vi}.{k}])."
                    ));
                }
                let norm = if v == 0.0 { 0.0_f32 } else { v };
                vbuf[pos..pos + 4].copy_from_slice(&norm.to_bits().to_le_bytes());
                pos += 4;
            }
            if has_local {
                let lp = self.local_positions[vi];
                for (k, v) in lp.into_iter().enumerate() {
                    if !v.is_finite() {
                        return Err(format!(
                            "Nicht-endlicher f32-Wert in Kernel-Provenienz-Hash (local_positions[{vi}.{k}])."
                        ));
                    }
                    let norm = if v == 0.0 { 0.0_f32 } else { v };
                    vbuf[pos..pos + 4].copy_from_slice(&norm.to_bits().to_le_bytes());
                    pos += 4;
                }
            }
            for (k, v) in n.into_iter().enumerate() {
                if !v.is_finite() {
                    return Err(format!(
                        "Nicht-endlicher f32-Wert in Kernel-Provenienz-Hash (normals[{vi}.{k}])."
                    ));
                }
                let norm = if v == 0.0 { 0.0_f32 } else { v };
                vbuf[pos..pos + 4].copy_from_slice(&norm.to_bits().to_le_bytes());
                pos += 4;
            }
            vbuf[pos..pos + 4].copy_from_slice(&self.vert_face_ids[vi].to_le_bytes());
            pos += 4;
            hasher.update(&vbuf[..pos]);
        }

        hasher.update(&(self.indices.len() as u64).to_le_bytes());
        for chunk in self.indices.chunks(16) {
            let mut ibuf = [0u8; 64];
            for (j, &idx) in chunk.iter().enumerate() {
                ibuf[j * 4..j * 4 + 4].copy_from_slice(&idx.to_le_bytes());
            }
            hasher.update(&ibuf[..chunk.len() * 4]);
        }

        let mut face_order: Vec<usize> = (0..self.faces.len()).collect();
        face_order.sort_unstable_by_key(|&i| self.faces[i].id);
        hasher.update(&(face_order.len() as u64).to_le_bytes());
        for fi in face_order {
            let f = &self.faces[fi];
            hasher.update(&f.id.to_le_bytes());
            hasher.update(&[surface_kind_u8(f.surface_type)]);
            hasher.update(&[
                u8::from(f.is_planar),
                u8::from(f.is_cylindrical),
                u8::from(f.is_internal),
                u8::from(f.has_closed_circular_edge),
            ]);
            hasher.update(&f.adjacency_hash.to_le_bytes());
            hasher.update_f64_canonical(f.area_mm2, "face.area_mm2", f.id as usize)?;
            hasher.update_f64_canonical(f.radius_mm, "face.radius_mm", f.id as usize)?;
            hasher.update_f64_canonical(f.cyl_u_span_rad, "face.cyl_u_span_rad", f.id as usize)?;
            hasher.update_f64_canonical(f.cyl_v_span_mm, "face.cyl_v_span_mm", f.id as usize)?;
            for (k, &c) in f.centroid.iter().enumerate() {
                hasher.update_f32_canonical(c, "face.centroid", k)?;
            }
            hasher.update(&[u8::from(f.centroid_f64.is_some())]);
            let cw = f.centroid_world_f64();
            for (k, c) in cw.into_iter().enumerate() {
                hasher.update_f64_canonical(c, "face.centroid_world_f64", k)?;
            }
            for (k, &n) in f.normal.iter().enumerate() {
                hasher.update_f32_canonical(n, "face.normal", k)?;
            }
            for (k, &a) in f.axis_origin.iter().enumerate() {
                hasher.update_f32_canonical(a, "face.axis_origin", k)?;
            }
            hasher.update(&[u8::from(f.axis_origin_f64.is_some())]);
            let ax = f.axis_origin_world_f64();
            for (k, a) in ax.into_iter().enumerate() {
                hasher.update_f64_canonical(a, "face.axis_origin_world_f64", k)?;
            }
            let bmin = f.bbox_min_world_f64();
            let bmax = f.bbox_max_world_f64();
            for (k, b) in bmin.into_iter().enumerate() {
                hasher.update_f64_canonical(b, "face.bbox_min_world_f64", k)?;
            }
            for (k, b) in bmax.into_iter().enumerate() {
                hasher.update_f64_canonical(b, "face.bbox_max_world_f64", k)?;
            }
        }

        Ok(hasher.finalize())
    }

    /// Lowercase 64-char hex FIPS 180-4 SHA-256 digest of the complete mesh geometry and face table.
    pub fn complete_geometry_sha256(&self) -> Result<String, String> {
        self.complete_geometry_sha256_bytes()
            .map(sha256_bytes_to_hex)
    }

    /// Audits mesh topology (watertightness & manifoldness after boundary-artifact-free
    /// spatial-hash vertex welding), triangle shape quality (minimum angle, normalized
    /// circumradius/inradius aspect ratio, edge lengths, degenerates), and tetrahedral
    /// volume accuracy against an optional exact B-Rep reference volume.
    pub fn audit_mesh_quality(&self, brep_volume_mm3: Option<f64>) -> MeshQualityReport {
        let vertex_count = self.positions.len();
        let triangle_count = self.indices.len() / 3;
        let mut issues = Vec::new();

        if vertex_count < 4 || triangle_count < 4 {
            issues.push(format!(
                "Mesh has insufficient geometry for a closed solid ({triangle_count} triangles, {vertex_count} vertices)"
            ));
            let brep_vol_clean = brep_volume_mm3.filter(|v| v.is_finite() && *v > 0.0);
            return MeshQualityReport {
                vertex_count,
                triangle_count,
                unique_welded_vertices: 0,
                boundary_edge_count: 0,
                non_manifold_edge_count: 0,
                watertight: false,
                degenerate_triangle_count: 0,
                min_angle_deg: 0.0,
                max_aspect_ratio: 0.0,
                mean_aspect_ratio: 0.0,
                min_edge_mm: 0.0,
                max_edge_mm: 0.0,
                mesh_volume_mm3: 0.0,
                brep_volume_mm3: brep_vol_clean,
                brep_volume_error_pct: brep_vol_clean.map(|_| 100.0),
                grade: MeshQualityGrade::Defective,
                issues,
            };
        }

        // Compute finite bounding box to select scale-aware welding tolerance (>= 1e-4 mm,
        // comfortably above f32 ULP even on meter-scale parts, capped at 1e-3 mm).
        let mut bmin = DVec3::splat(f64::INFINITY);
        let mut bmax = DVec3::splat(f64::NEG_INFINITY);
        let mut non_finite_verts = 0usize;
        for p in &self.positions {
            if p[0].is_finite() && p[1].is_finite() && p[2].is_finite() {
                let v = DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]));
                bmin = bmin.min(v);
                bmax = bmax.max(v);
            } else {
                non_finite_verts += 1;
            }
        }
        if non_finite_verts > 0 {
            issues.push(format!(
                "{non_finite_verts} non-finite vertex coordinate(s) found"
            ));
        }

        let diag = if bmin.is_finite() && bmax.is_finite() {
            (bmax - bmin).length()
        } else {
            0.0
        };
        let weld_tol = (diag * 5e-7).clamp(1e-4, 1e-3);
        let weld_tol_sq = weld_tol * weld_tol;
        let inv_cell = 1.0 / weld_tol;

        // 27-neighbor intrusive-list spatial hash vertex welder (immune to quantization grid splits).
        let mut cell_heads: HashMap<(i64, i64, i64), u32> = HashMap::with_capacity(vertex_count);
        let mut welded_coords: Vec<DVec3> = Vec::with_capacity(vertex_count);
        let mut next_in_cell: Vec<u32> = Vec::with_capacity(vertex_count);
        let mut vert_to_welded: Vec<u32> = Vec::with_capacity(vertex_count);
        let mut out_of_range_verts = 0usize;

        for p in &self.positions {
            if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                vert_to_welded.push(u32::MAX);
                continue;
            }
            let pt = DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]));
            if pt.x.abs() > 1e11 || pt.y.abs() > 1e11 || pt.z.abs() > 1e11 {
                out_of_range_verts += 1;
                vert_to_welded.push(u32::MAX);
                continue;
            }
            let cx = (pt.x * inv_cell).floor() as i64;
            let cy = (pt.y * inv_cell).floor() as i64;
            let cz = (pt.z * inv_cell).floor() as i64;

            let mut best_wid = u32::MAX;
            let mut best_d2 = weld_tol_sq;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(&head) = cell_heads.get(&(cx + dx, cy + dy, cz + dz)) {
                            let mut cur = head;
                            while cur != u32::MAX {
                                let d2 = (welded_coords[cur as usize] - pt).length_squared();
                                if d2 <= best_d2 {
                                    best_d2 = d2;
                                    best_wid = cur;
                                }
                                cur = next_in_cell[cur as usize];
                            }
                        }
                    }
                }
            }

            if best_wid != u32::MAX {
                vert_to_welded.push(best_wid);
            } else {
                let wid = welded_coords.len() as u32;
                welded_coords.push(pt);
                let prev = cell_heads.insert((cx, cy, cz), wid).unwrap_or(u32::MAX);
                next_in_cell.push(prev);
                vert_to_welded.push(wid);
            }
        }

        let unique_welded_vertices = welded_coords.len();
        let ref_pt = if bmin.is_finite() { bmin } else { DVec3::ZERO };

        let mut edge_counts: HashMap<(u32, u32), u32> = HashMap::with_capacity(triangle_count * 2);
        let mut valid_edge_tris = 0usize;
        let mut degenerate_triangle_count = 0usize;
        let mut invalid_index_tris = 0usize;
        let mut min_angle_deg = f64::INFINITY;
        let mut max_aspect_ratio = 0.0_f64;
        let mut aspect_ratio_sum = 0.0_f64;
        let mut aspect_ratio_count = 0usize;
        let mut min_edge_mm = f64::INFINITY;
        let mut max_edge_mm = 0.0_f64;
        let mut signed_vol6 = 0.0_f64;

        for tri in self.indices.as_chunks::<3>().0 {
            let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            if i0 >= vertex_count || i1 >= vertex_count || i2 >= vertex_count {
                degenerate_triangle_count += 1;
                invalid_index_tris += 1;
                continue;
            }
            let (w0, w1, w2) = (vert_to_welded[i0], vert_to_welded[i1], vert_to_welded[i2]);
            if w0 == u32::MAX || w1 == u32::MAX || w2 == u32::MAX {
                degenerate_triangle_count += 1;
                continue;
            }

            let p0 = DVec3::new(
                f64::from(self.positions[i0][0]),
                f64::from(self.positions[i0][1]),
                f64::from(self.positions[i0][2]),
            );
            let p1 = DVec3::new(
                f64::from(self.positions[i1][0]),
                f64::from(self.positions[i1][1]),
                f64::from(self.positions[i1][2]),
            );
            let p2 = DVec3::new(
                f64::from(self.positions[i2][0]),
                f64::from(self.positions[i2][1]),
                f64::from(self.positions[i2][2]),
            );

            // Shift by ref_pt to prevent floating-point cancellation on distant parts.
            let r0 = p0 - ref_pt;
            let r1 = p1 - ref_pt;
            let r2 = p2 - ref_pt;
            signed_vol6 += r0.dot(r1.cross(r2));

            if w0 == w1 || w1 == w2 || w2 == w0 {
                degenerate_triangle_count += 1;
                continue;
            }

            valid_edge_tris += 1;
            for (u, v) in [(w0, w1), (w1, w2), (w2, w0)] {
                let key = if u < v { (u, v) } else { (v, u) };
                *edge_counts.entry(key).or_insert(0) += 1;
            }

            let e01 = p1 - p0;
            let e12 = p2 - p1;
            let e20 = p0 - p2;
            let a = e01.length();
            let b = e12.length();
            let c = e20.length();
            let area = 0.5 * e01.cross(p2 - p0).length();

            if !area.is_finite() || area < 1e-10 {
                degenerate_triangle_count += 1;
                continue;
            }

            min_edge_mm = min_edge_mm.min(a).min(b).min(c);
            max_edge_mm = max_edge_mm.max(a).max(b).max(c);

            // Numerically stable interior angles via atan2(|u x v|, u . v).
            let u0 = p1 - p0;
            let v0 = p2 - p0;
            let ang0 = u0.cross(v0).length().atan2(u0.dot(v0)).to_degrees();
            let u1 = p2 - p1;
            let v1 = p0 - p1;
            let ang1 = u1.cross(v1).length().atan2(u1.dot(v1)).to_degrees();
            let u2 = p0 - p2;
            let v2 = p1 - p2;
            let ang2 = u2.cross(v2).length().atan2(u2.dot(v2)).to_degrees();
            min_angle_deg = min_angle_deg.min(ang0).min(ang1).min(ang2);

            // Normalized circumradius / (2 * inradius) aspect ratio (equilateral == 1.0).
            let s = 0.5 * (a + b + c);
            let ar = ((a * b * c * s) / (8.0 * area * area)).max(1.0);
            if ar.is_finite() {
                max_aspect_ratio = max_aspect_ratio.max(ar);
                aspect_ratio_sum += ar;
                aspect_ratio_count += 1;
            }
        }

        if out_of_range_verts > 0 {
            issues.push(format!(
                "{out_of_range_verts} vertex/vertices exceeded safe coordinate range (|coord| > 1e11 mm)"
            ));
        }
        if invalid_index_tris > 0 {
            issues.push(format!(
                "{invalid_index_tris} triangle(s) had out-of-bounds vertex indices"
            ));
        }

        let mut boundary_edge_count = 0usize;
        let mut non_manifold_edge_count = 0usize;
        for &count in edge_counts.values() {
            if count == 1 {
                boundary_edge_count += 1;
            } else if count > 2 {
                non_manifold_edge_count += 1;
            }
        }

        let watertight = valid_edge_tris >= 4
            && !edge_counts.is_empty()
            && boundary_edge_count == 0
            && non_manifold_edge_count == 0
            && non_finite_verts == 0
            && invalid_index_tris == 0
            && out_of_range_verts == 0;

        let mesh_volume_mm3 = if signed_vol6.is_finite() {
            (signed_vol6 / 6.0).abs()
        } else {
            0.0
        };

        let brep_vol_clean = brep_volume_mm3.filter(|v| v.is_finite() && v.abs() > 1e-9);
        let brep_volume_error_pct =
            brep_vol_clean.map(|v| ((mesh_volume_mm3 - v.abs()).abs() / v.abs()) * 100.0);

        let min_angle_deg = if min_angle_deg.is_finite() {
            min_angle_deg
        } else {
            0.0
        };
        let min_edge_mm = if min_edge_mm.is_finite() {
            min_edge_mm
        } else {
            0.0
        };
        let mean_aspect_ratio = if aspect_ratio_count > 0 {
            aspect_ratio_sum / (aspect_ratio_count as f64)
        } else {
            0.0
        };

        if boundary_edge_count > 0 {
            issues.push(format!(
                "Mesh is not watertight: {boundary_edge_count} open boundary edge(s)"
            ));
        }
        if non_manifold_edge_count > 0 {
            issues.push(format!(
                "Mesh has {non_manifold_edge_count} non-manifold edge(s) (> 2 incident triangles)"
            ));
        }
        if degenerate_triangle_count > 0 {
            issues.push(format!(
                "{degenerate_triangle_count} degenerate triangle(s) (area < 1e-10 mm² or duplicate vertices)"
            ));
        }
        if let Some(err_pct) = brep_volume_error_pct {
            if err_pct > 1.0 {
                issues.push(format!(
                    "Tessellated volume deviates {err_pct:.3}% from exact B-Rep volume"
                ));
            }
        }
        if aspect_ratio_count > 0 && min_angle_deg < 0.5 {
            issues.push(format!(
                "Sliver triangle detected: minimum interior angle is {min_angle_deg:.3}°"
            ));
        }
        if max_aspect_ratio > 500.0 {
            issues.push(format!(
                "Extreme triangle aspect ratio detected: max aspect ratio is {max_aspect_ratio:.1}"
            ));
        }

        let grade = if !watertight
            || non_finite_verts > 0
            || out_of_range_verts > 0
            || invalid_index_tris > 0
            || brep_volume_error_pct.is_some_and(|e| e > 5.0)
        {
            MeshQualityGrade::Defective
        } else if degenerate_triangle_count > 0
            || brep_volume_error_pct.is_some_and(|e| e > 1.0)
            || (aspect_ratio_count > 0 && min_angle_deg < 0.5)
            || max_aspect_ratio > 500.0
        {
            MeshQualityGrade::Warning
        } else if brep_volume_error_pct.is_some_and(|e| e > 0.2)
            || (aspect_ratio_count > 0 && min_angle_deg < 2.0)
            || max_aspect_ratio > 100.0
        {
            MeshQualityGrade::Good
        } else {
            MeshQualityGrade::Excellent
        };

        MeshQualityReport {
            vertex_count,
            triangle_count,
            unique_welded_vertices,
            boundary_edge_count,
            non_manifold_edge_count,
            watertight,
            degenerate_triangle_count,
            min_angle_deg,
            max_aspect_ratio,
            mean_aspect_ratio,
            min_edge_mm,
            max_edge_mm,
            mesh_volume_mm3,
            brep_volume_mm3: brep_vol_clean,
            brep_volume_error_pct,
            grade,
            issues,
        }
    }
}

/// Exact geometric second moments of volume about the center of mass (units: `mm^5`),
/// computed analytically by OCCT `BRepGProp::VolumeProperties`.
///
/// Multiply by material density in `kg/mm³` (`density_g_cm3 * 1e-6`) to obtain
/// physical mass moments of inertia in `kg·mm²` (see [`InertiaTensor::mass_inertia_kg_mm2`]).
/// Off-diagonal entries follow the standard inertia tensor convention (`Ixy = -∫ x·y dV`),
/// so the symmetric 3×3 matrix satisfies `I * p_k = i_k * p_k`.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct InertiaTensor {
    pub ixx_mm5: f64,
    pub iyy_mm5: f64,
    pub izz_mm5: f64,
    pub ixy_mm5: f64,
    pub ixz_mm5: f64,
    pub iyz_mm5: f64,
    /// Principal moments sorted ascending (`i1_mm5 <= i2_mm5 <= i3_mm5`).
    pub i1_mm5: f64,
    pub i2_mm5: f64,
    pub i3_mm5: f64,
    /// Right-handed orthonormal principal axes corresponding to `i1_mm5`, `i2_mm5`, `i3_mm5`.
    pub p1_dir: [f64; 3],
    pub p2_dir: [f64; 3],
    pub p3_dir: [f64; 3],
    pub valid: bool,
}

/// Physical mass moment of inertia tensor about the center of mass in `kg·mm²`.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct MassInertiaKgMm2 {
    pub ixx: f64,
    pub iyy: f64,
    pub izz: f64,
    pub ixy: f64,
    pub ixz: f64,
    pub iyz: f64,
    pub i1: f64,
    pub i2: f64,
    pub i3: f64,
    pub p1_dir: [f64; 3],
    pub p2_dir: [f64; 3],
    pub p3_dir: [f64; 3],
    pub valid: bool,
}

impl InertiaTensor {
    /// Converts geometric inertia (`mm^5`) into physical mass inertia (`kg·mm²`)
    /// given uniform material density in `g/cm³` (`1 g/cm³ = 1e-6 kg/mm³`).
    pub fn mass_inertia_kg_mm2(&self, density_g_cm3: f64) -> MassInertiaKgMm2 {
        if !self.valid || !density_g_cm3.is_finite() || density_g_cm3 <= 0.0 {
            return MassInertiaKgMm2::default();
        }
        let rho_kg_mm3 = density_g_cm3 * 1e-6;
        MassInertiaKgMm2 {
            ixx: self.ixx_mm5 * rho_kg_mm3,
            iyy: self.iyy_mm5 * rho_kg_mm3,
            izz: self.izz_mm5 * rho_kg_mm3,
            ixy: self.ixy_mm5 * rho_kg_mm3,
            ixz: self.ixz_mm5 * rho_kg_mm3,
            iyz: self.iyz_mm5 * rho_kg_mm3,
            i1: self.i1_mm5 * rho_kg_mm3,
            i2: self.i2_mm5 * rho_kg_mm3,
            i3: self.i3_mm5 * rho_kg_mm3,
            p1_dir: self.p1_dir,
            p2_dir: self.p2_dir,
            p3_dir: self.p3_dir,
            valid: true,
        }
    }

    /// Computes principal radii of gyration `[r1, r2, r3]` in `mm` (`sqrt(I_k / V)`),
    /// corresponding to ascending principal moments `[i1_mm5, i2_mm5, i3_mm5]`.
    pub fn radii_of_gyration_mm(&self, volume_mm3: f64) -> [f64; 3] {
        if !self.valid || !volume_mm3.is_finite() || volume_mm3 <= 1e-12 {
            return [0.0; 3];
        }
        [
            (self.i1_mm5.max(0.0) / volume_mm3).sqrt(),
            (self.i2_mm5.max(0.0) / volume_mm3).sqrt(),
            (self.i3_mm5.max(0.0) / volume_mm3).sqrt(),
        ]
    }

    /// Returns the symmetric 3×3 geometric inertia matrix in `mm^5`.
    pub fn matrix_mm5(&self) -> [[f64; 3]; 3] {
        [
            [self.ixx_mm5, self.ixy_mm5, self.ixz_mm5],
            [self.ixy_mm5, self.iyy_mm5, self.iyz_mm5],
            [self.ixz_mm5, self.iyz_mm5, self.izz_mm5],
        ]
    }
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct MassProperties {
    pub volume_mm3: f64,
    pub surface_area_mm2: f64,
    pub center_of_mass: [f64; 3],
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub num_faces: u32,
    pub num_edges: u32,
    pub num_solids: u32,
}

/// Streaming pure-Rust FIPS 180-4 SHA-256 hasher (zero external dependencies, zero heap buffer).
struct KernelSha256 {
    h: [u32; 8],
    block: [u8; 64],
    block_len: usize,
    total_bytes: u64,
}

impl KernelSha256 {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];

    fn new() -> Self {
        Self {
            h: [
                0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
                0x5be0cd19,
            ],
            block: [0u8; 64],
            block_len: 0,
            total_bytes: 0,
        }
    }

    fn compress(h: &mut [u32; 8], chunk: &[u8; 64]) {
        let mut w = [0u32; 64];
        for (i, word) in w.iter_mut().take(16).enumerate() {
            let off = i * 4;
            *word =
                u32::from_be_bytes([chunk[off], chunk[off + 1], chunk[off + 2], chunk[off + 3]]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = *h;
        for (&k_i, &w_i) in Self::K.iter().zip(&w) {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let t1 = hh
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(k_i)
                .wrapping_add(w_i);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
        h[4] = h[4].wrapping_add(e);
        h[5] = h[5].wrapping_add(f);
        h[6] = h[6].wrapping_add(g);
        h[7] = h[7].wrapping_add(hh);
    }

    fn update(&mut self, mut data: &[u8]) {
        self.total_bytes = self.total_bytes.wrapping_add(data.len() as u64);
        if self.block_len > 0 {
            let take = (64 - self.block_len).min(data.len());
            self.block[self.block_len..self.block_len + take].copy_from_slice(&data[..take]);
            self.block_len += take;
            data = &data[take..];
            if self.block_len == 64 {
                let blk = self.block;
                Self::compress(&mut self.h, &blk);
                self.block_len = 0;
            }
        }
        let (chunks, rem) = data.as_chunks::<64>();
        for chunk in chunks {
            Self::compress(&mut self.h, chunk);
        }
        if !rem.is_empty() {
            self.block[..rem.len()].copy_from_slice(rem);
            self.block_len = rem.len();
        }
    }

    fn update_f64_canonical(&mut self, v: f64, label: &str, idx: usize) -> Result<(), String> {
        if !v.is_finite() {
            return Err(format!(
                "Nicht-endlicher f64-Wert in Kernel-Provenienz-Hash ({label}[{idx}])."
            ));
        }
        let norm = if v == 0.0 { 0.0_f64 } else { v };
        self.update(&norm.to_bits().to_le_bytes());
        Ok(())
    }

    fn update_f32_canonical(&mut self, v: f32, label: &str, idx: usize) -> Result<(), String> {
        if !v.is_finite() {
            return Err(format!(
                "Nicht-endlicher f32-Wert in Kernel-Provenienz-Hash ({label}[{idx}])."
            ));
        }
        let norm = if v == 0.0 { 0.0_f32 } else { v };
        self.update(&norm.to_bits().to_le_bytes());
        Ok(())
    }

    fn finalize(mut self) -> [u8; 32] {
        let bit_len = self.total_bytes.wrapping_mul(8);
        self.block[self.block_len] = 0x80;
        self.block_len += 1;
        if self.block_len > 56 {
            for b in self.block.iter_mut().skip(self.block_len) {
                *b = 0;
            }
            let blk = self.block;
            Self::compress(&mut self.h, &blk);
            self.block_len = 0;
        }
        for b in self.block.iter_mut().take(56).skip(self.block_len) {
            *b = 0;
        }
        self.block[56..64].copy_from_slice(&bit_len.to_be_bytes());
        let blk = self.block;
        Self::compress(&mut self.h, &blk);

        let mut out = [0u8; 32];
        for (i, word) in self.h.iter().enumerate() {
            out[i * 4..i * 4 + 4].copy_from_slice(&word.to_be_bytes());
        }
        out
    }
}

fn sha256_bytes_to_hex(digest: [u8; 32]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(64);
    for b in digest {
        out.push(HEX[(b >> 4) as usize] as char);
        out.push(HEX[(b & 0x0f) as usize] as char);
    }
    out
}

#[inline]
fn surface_kind_u8(kind: SurfaceKind) -> u8 {
    match kind {
        SurfaceKind::Plane => 0,
        SurfaceKind::Cylinder => 1,
        SurfaceKind::Cone => 2,
        SurfaceKind::Sphere => 3,
        SurfaceKind::Torus => 4,
        SurfaceKind::BSpline => 5,
        SurfaceKind::Other => 6,
    }
}

fn effective_face_surface_kind_u8(f: &FaceInfo) -> Result<u8, String> {
    if f.is_planar && f.is_cylindrical {
        return Err(format!(
            "Pre-Solve-Konsistenzfehler: Face #{} ist widerspruechlich zugleich planar und zylindrisch.",
            f.id
        ));
    }
    match f.surface_type {
        SurfaceKind::Plane => {
            if f.is_cylindrical {
                return Err(format!(
                    "Pre-Solve-Konsistenzfehler: Face #{} hat SurfaceKind::Plane aber is_cylindrical=true.",
                    f.id
                ));
            }
            Ok(0)
        }
        SurfaceKind::Cylinder => {
            if f.is_planar {
                return Err(format!(
                    "Pre-Solve-Konsistenzfehler: Face #{} hat SurfaceKind::Cylinder aber is_planar=true.",
                    f.id
                ));
            }
            Ok(1)
        }
        SurfaceKind::Cone => {
            if f.is_planar || f.is_cylindrical {
                return Err(format!(
                    "Pre-Solve-Konsistenzfehler: Face #{} hat SurfaceKind::Cone aber widerspruechliche Flags.",
                    f.id
                ));
            }
            Ok(2)
        }
        SurfaceKind::Sphere => {
            if f.is_planar || f.is_cylindrical {
                return Err(format!(
                    "Pre-Solve-Konsistenzfehler: Face #{} hat SurfaceKind::Sphere aber widerspruechliche Flags.",
                    f.id
                ));
            }
            Ok(3)
        }
        SurfaceKind::Torus => {
            if f.is_planar || f.is_cylindrical {
                return Err(format!(
                    "Pre-Solve-Konsistenzfehler: Face #{} hat SurfaceKind::Torus aber widerspruechliche Flags.",
                    f.id
                ));
            }
            Ok(4)
        }
        SurfaceKind::BSpline => {
            if f.is_planar || f.is_cylindrical {
                return Err(format!(
                    "Pre-Solve-Konsistenzfehler: Face #{} hat SurfaceKind::BSpline aber widerspruechliche Flags.",
                    f.id
                ));
            }
            Ok(5)
        }
        SurfaceKind::Other => {
            if f.is_planar {
                Ok(0)
            } else if f.is_cylindrical {
                Ok(1)
            } else {
                Ok(6)
            }
        }
    }
}

/// Unforgeable cryptographic provenance token minted EXCLUSIVELY by [`BrepSolid::tessellate`] /
/// [`BrepSolid::tessellate_authoritative`] inside `hainbuch-kernel`.
///
/// All fields are module-private and `Deserialize` is intentionally NOT derived so callers outside
/// `hainbuch-kernel` cannot construct, mutate, or forge a provenance binding.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct TessellationProvenance {
    canonical_brep_sha256: String,
    complete_mesh_geometry_sha256: String,
    linear_deflection: f64,
    angular_deflection: f64,
    face_count: u32,
    triangle_count: usize,
}

impl TessellationProvenance {
    pub fn canonical_brep_sha256(&self) -> &str {
        &self.canonical_brep_sha256
    }

    pub fn complete_mesh_geometry_sha256(&self) -> &str {
        &self.complete_mesh_geometry_sha256
    }

    pub fn linear_deflection(&self) -> f64 {
        self.linear_deflection
    }

    pub fn angular_deflection(&self) -> f64 {
        self.angular_deflection
    }

    pub fn face_count(&self) -> u32 {
        self.face_count
    }

    pub fn triangle_count(&self) -> usize {
        self.triangle_count
    }

    /// Cryptographically re-verifies that `solid` and `mesh` match BOTH sealed digests bit-for-bit.
    /// Any single mutated vertex, swapped triangle index, flipped `vert_face_ids`, mutated face
    /// metadata, or foreign B-Rep solid immediately fails closed (`Err`).
    pub fn verify_against(&self, solid: &BrepSolid, mesh: &RenderMesh) -> Result<(), String> {
        let live_brep = solid
            .canonical_brep_sha256()
            .map_err(|e| format!("B-Rep-Provenienz-Hash fehlgeschlagen: {e}"))?;
        if live_brep != self.canonical_brep_sha256 {
            return Err(
                "Autoritative Tessellierungs-Provenienz verletzt: canonical_brep_sha256 stimmt nicht mit BrepSolid ueberein."
                    .into(),
            );
        }
        let live_mesh = mesh.complete_geometry_sha256()?;
        if live_mesh != self.complete_mesh_geometry_sha256 {
            return Err(
                "Autoritative Tessellierungs-Provenienz verletzt: complete_mesh_geometry_sha256 stimmt nicht mit RenderMesh ueberein (Manipulation erkannt)."
                    .into(),
            );
        }
        if mesh.faces.len() != self.face_count as usize
            || mesh.indices.len() != self.triangle_count * 3
        {
            return Err(
                "Autoritative Tessellierungs-Provenienz verletzt: Face- oder Dreiecksanzahl weicht ab."
                    .into(),
            );
        }
        Ok(())
    }
}

/// Authoritative coupled tessellation pairing an immutable [`RenderMesh`] with its unforgeable
/// [`TessellationProvenance`] minted directly by [`BrepSolid::tessellate_authoritative`].
#[derive(Debug, Clone)]
pub struct AuthoritativeTessellation {
    mesh: RenderMesh,
    provenance: TessellationProvenance,
}

impl AuthoritativeTessellation {
    pub fn mesh(&self) -> &RenderMesh {
        &self.mesh
    }

    pub fn provenance(&self) -> &TessellationProvenance {
        &self.provenance
    }

    pub fn into_parts(self) -> (RenderMesh, TessellationProvenance) {
        (self.mesh, self.provenance)
    }

    /// Re-verifies this coupled tessellation's sealed digests against `solid`.
    pub fn verify_against(&self, solid: &BrepSolid) -> Result<(), String> {
        self.provenance.verify_against(solid, &self.mesh)
    }
}

/// Explicit, tamper-proof provenance trust tier for verifying a [`RenderMesh`] against a
/// [`BrepSolid`] via [`BrepSolid::verify_mesh_provenance_trust`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum MeshProvenanceTrust {
    /// Mesh was authoritatively tessellated directly from the exact coupled `BrepSolid`
    /// and matches its sealed FIPS 180-4 SHA-256 geometry & B-Rep digests bit-for-bit.
    /// Eligible for release-grade FEM certification.
    AuthoritativeCoupled,
    /// Cold external mesh passed heuristic geometric/manifold/UV checks against the `BrepSolid`,
    /// but lacks an authoritative coupled tessellation seal. Useful for exploratory analysis,
    /// NOT eligible for release-grade FEM certification because finite cold checks cannot
    /// mathematically rule out sub-tolerance holes on curved faces.
    ColdExternalHeuristic,
}

impl MeshProvenanceTrust {
    /// Returns `true` ONLY for [`MeshProvenanceTrust::AuthoritativeCoupled`], which is
    /// cryptographically eligible for release-grade FEM certification.
    #[inline]
    pub const fn is_release_grade(self) -> bool {
        matches!(self, Self::AuthoritativeCoupled)
    }

    /// Stable machine-readable trust-tier label for diagnostics and certificates.
    #[inline]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::AuthoritativeCoupled => "AuthoritativeCoupled",
            Self::ColdExternalHeuristic => "ColdExternalHeuristic",
        }
    }
}

/// Summary report returned by [`BrepSolid::verify_mesh_exhaustive`] and
/// [`BrepSolid::verify_mesh_provenance`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MeshBrepVerificationReport {
    pub checked_faces: u32,
    pub checked_vertices: u64,
    pub checked_triangles: u64,
    pub max_vertex_error_mm: f64,
    pub max_face_area_rel_error: f64,
    pub used_authoritative_provenance: bool,
}

impl MeshBrepVerificationReport {
    /// Returns the explicit [`MeshProvenanceTrust`] tier achieved by this verification report.
    #[inline]
    pub const fn trust_tier(&self) -> MeshProvenanceTrust {
        if self.used_authoritative_provenance {
            MeshProvenanceTrust::AuthoritativeCoupled
        } else {
            MeshProvenanceTrust::ColdExternalHeuristic
        }
    }
}

#[derive(Clone)]
struct ProvenanceLedgerEntry {
    solid_uid: u64,
    brep_sha256: Option<[u8; 32]>,
    mesh_sha256: [u8; 32],
    linear_deflection: f64,
    angular_deflection: f64,
    face_count: u32,
    triangle_count: usize,
}

struct ProvenanceLedger {
    entries: std::collections::VecDeque<ProvenanceLedgerEntry>,
}

const MAX_PROVENANCE_LEDGER_ENTRIES: usize = 512;

fn provenance_ledger() -> &'static std::sync::Mutex<ProvenanceLedger> {
    static LEDGER: std::sync::OnceLock<std::sync::Mutex<ProvenanceLedger>> =
        std::sync::OnceLock::new();
    LEDGER.get_or_init(|| {
        std::sync::Mutex::new(ProvenanceLedger {
            entries: std::collections::VecDeque::with_capacity(MAX_PROVENANCE_LEDGER_ENTRIES),
        })
    })
}

fn record_authoritative_tessellation(entry: ProvenanceLedgerEntry) {
    let mut guard = provenance_ledger()
        .lock()
        .unwrap_or_else(|e| e.into_inner());
    for existing in &mut guard.entries {
        if existing.solid_uid == entry.solid_uid && existing.mesh_sha256 == entry.mesh_sha256 {
            if existing.brep_sha256.is_none() {
                existing.brep_sha256 = entry.brep_sha256;
            }
            return;
        }
    }
    if guard.entries.len() >= MAX_PROVENANCE_LEDGER_ENTRIES {
        guard.entries.pop_front();
    }
    guard.entries.push_back(entry);
}

fn validate_mesh_completeness_for_minting(mesh: &RenderMesh) -> bool {
    let n_faces = mesh.faces.len();
    let n_verts = mesh.positions.len();
    if n_faces == 0
        || n_verts < 4
        || mesh.indices.len() < 12
        || !mesh.indices.len().is_multiple_of(3)
    {
        return false;
    }
    if mesh.normals.len() != n_verts || mesh.vert_face_ids.len() != n_verts {
        return false;
    }
    if !mesh.local_positions.is_empty() && mesh.local_positions.len() != n_verts {
        return false;
    }
    let mut face_areas = vec![-1.0_f64; n_faces + 1];
    for f in &mesh.faces {
        let fid = f.id as usize;
        if fid == 0
            || fid > n_faces
            || face_areas[fid] >= 0.0
            || !f.area_mm2.is_finite()
            || f.area_mm2 < 0.0
        {
            return false;
        }
        face_areas[fid] = f.area_mm2;
    }
    for &vf in &mesh.vert_face_ids {
        let fid = vf as usize;
        if fid == 0 || fid > n_faces {
            return false;
        }
    }
    let mut face_tri_counts = vec![0usize; n_faces + 1];
    for tri in mesh.indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if i0 >= n_verts || i1 >= n_verts || i2 >= n_verts || i0 == i1 || i1 == i2 || i2 == i0 {
            return false;
        }
        let f0 = mesh.vert_face_ids[i0] as usize;
        let f1 = mesh.vert_face_ids[i1] as usize;
        let f2 = mesh.vert_face_ids[i2] as usize;
        if f0 == 0 || f0 > n_faces || f0 != f1 || f1 != f2 {
            return false;
        }
        face_tri_counts[f0] += 1;
    }
    // Only truly degenerate faces (area <= 1e-12 mm^2) may have zero triangles;
    // genuine positive-area micro-faces (including <= 1e-4 mm^2) MUST be triangulated.
    const DEGENERATE_FACE_AREA_MM2: f64 = 1e-12;
    for fid in 1..=n_faces {
        if face_areas[fid] > DEGENERATE_FACE_AREA_MM2 && face_tri_counts[fid] == 0 {
            return false;
        }
    }
    true
}

static NEXT_SOLID_UID: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);

/// Named + colored component entry for flat AP214 XDE assembly STEP export.
pub struct AssemblyStepPart<'a> {
    pub solid: &'a BrepSolid,
    pub name: String,
    pub rgba: [f32; 4],
}

/// Owned B-Rep solid backed by OpenCASCADE `TopoDS_Shape`.
pub struct BrepSolid {
    inner: cxx::UniquePtr<ffi::ShapeHandle>,
    solid_uid: u64,
    brep_sha256_cache: std::sync::OnceLock<[u8; 32]>,
    mass_props_cache: std::sync::OnceLock<MassProperties>,
}

// TopoDS_Shape handles are immutable once constructed and safe to transfer across threads.
unsafe impl Send for BrepSolid {}

impl BrepSolid {
    #[inline]
    fn from_raw(inner: cxx::UniquePtr<ffi::ShapeHandle>) -> Result<Self, KernelError> {
        if inner.is_null() {
            return Err(KernelError {
                code: KernelErrorCode::NullShape,
                message: "OCCT FFI returned a null ShapeHandle".to_string(),
            });
        }
        let solid_uid = NEXT_SOLID_UID.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        Ok(Self {
            inner,
            solid_uid,
            brep_sha256_cache: std::sync::OnceLock::new(),
            mass_props_cache: std::sync::OnceLock::new(),
        })
    }

    fn canonical_brep_sha256_bytes(&self) -> Result<[u8; 32], KernelError> {
        if let Some(&cached) = self.brep_sha256_cache.get() {
            return Ok(cached);
        }
        let brep_text = self.brep_ascii()?;
        if brep_text.trim().is_empty() {
            return Err(KernelError {
                code: KernelErrorCode::NullShape,
                message: "Canonical B-Rep ASCII serialization is empty".to_string(),
            });
        }
        let mut hasher = KernelSha256::new();
        hasher.update(b"hainbuch-kernel-canonical-brep-v1\0");
        hasher.update(&(brep_text.len() as u64).to_le_bytes());
        hasher.update(brep_text.as_bytes());
        let digest = hasher.finalize();
        let _ = self.brep_sha256_cache.set(digest);
        Ok(digest)
    }

    /// Computes and caches the deterministic FIPS 180-4 SHA-256 digest of this solid's canonical
    /// triangulation-stripped OCCT ASCII B-Rep serialization.
    pub fn canonical_brep_sha256(&self) -> Result<String, KernelError> {
        self.canonical_brep_sha256_bytes().map(sha256_bytes_to_hex)
    }

    pub fn make_box(size: [f64; 3], origin: [f64; 3]) -> Result<Self, KernelError> {
        let inner = ffi::make_box(size[0], size[1], size[2], origin[0], origin[1], origin[2])?;
        Self::from_raw(inner)
    }

    pub fn make_cylinder(
        radius: f64,
        height: f64,
        origin: [f64; 3],
        axis: [f64; 3],
    ) -> Result<Self, KernelError> {
        let inner = ffi::make_cylinder(
            radius, height, origin[0], origin[1], origin[2], axis[0], axis[1], axis[2],
        )?;
        Self::from_raw(inner)
    }

    pub fn extrude_polygon(
        plane: PlaneFrame,
        points_2d: &[[f64; 2]],
        depth: f64,
        symmetric: bool,
    ) -> Result<Self, KernelError> {
        let mut flat = Vec::with_capacity(points_2d.len() * 2);
        for p in points_2d {
            flat.push(p[0]);
            flat.push(p[1]);
        }
        let inner = ffi::extrude_polygon(
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.u_axis[0],
            plane.u_axis[1],
            plane.u_axis[2],
            plane.v_axis[0],
            plane.v_axis[1],
            plane.v_axis[2],
            plane.normal[0],
            plane.normal[1],
            plane.normal[2],
            &flat,
            depth,
            symmetric,
        )?;
        Self::from_raw(inner)
    }

    pub fn extrude_circle(
        plane: PlaneFrame,
        center_2d: [f64; 2],
        radius: f64,
        depth: f64,
        symmetric: bool,
    ) -> Result<Self, KernelError> {
        let inner = ffi::extrude_circle(
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.u_axis[0],
            plane.u_axis[1],
            plane.u_axis[2],
            plane.v_axis[0],
            plane.v_axis[1],
            plane.v_axis[2],
            plane.normal[0],
            plane.normal[1],
            plane.normal[2],
            center_2d[0],
            center_2d[1],
            radius,
            depth,
            symmetric,
        )?;
        Self::from_raw(inner)
    }

    /// Extrudes an analytical OCCT `gp_Elips` on `frame` with center `(cx, cy)`,
    /// semi-axes `(rx, ry)`, in-plane rotation `rot_rad`, and extrusion `height`.
    #[allow(clippy::too_many_arguments)]
    pub fn extrude_ellipse_on_frame(
        frame: &PlaneFrame,
        cx: f64,
        cy: f64,
        rx: f64,
        ry: f64,
        rot_rad: f64,
        height: f64,
        symmetric: bool,
    ) -> Result<Self, KernelError> {
        let inner = ffi::make_extrude_ellipse_on_frame(
            frame.origin[0],
            frame.origin[1],
            frame.origin[2],
            frame.normal[0],
            frame.normal[1],
            frame.normal[2],
            frame.u_axis[0],
            frame.u_axis[1],
            frame.u_axis[2],
            frame.v_axis[0],
            frame.v_axis[1],
            frame.v_axis[2],
            cx,
            cy,
            rx,
            ry,
            rot_rad,
            height,
            symmetric,
        )?;
        Self::from_raw(inner)
    }

    /// Extrudes a smooth periodic closed 2D B-Spline loop on `frame` via OCCT `GeomAPI_Interpolate`.
    pub fn extrude_bspline_on_frame(
        frame: &PlaneFrame,
        points_2d: &[[f64; 2]],
        height: f64,
        symmetric: bool,
    ) -> Result<Self, KernelError> {
        let mut flat = Vec::with_capacity(points_2d.len() * 2);
        for p in points_2d {
            flat.push(p[0]);
            flat.push(p[1]);
        }
        let inner = ffi::make_extrude_bspline_on_frame(
            frame.origin[0],
            frame.origin[1],
            frame.origin[2],
            frame.normal[0],
            frame.normal[1],
            frame.normal[2],
            frame.u_axis[0],
            frame.u_axis[1],
            frame.u_axis[2],
            frame.v_axis[0],
            frame.v_axis[1],
            frame.v_axis[2],
            &flat,
            height,
            symmetric,
        )?;
        Self::from_raw(inner)
    }

    /// Extrudes a closed wire composed of analytical lines (`seg_types[i] == 0`) and
    /// 3-point circular arcs (`seg_types[i] == 1`), with 6 coordinates per segment.
    pub fn extrude_wire_segments(
        plane: PlaneFrame,
        seg_types: &[u8],
        seg_coords: &[f64],
        depth: f64,
        symmetric: bool,
    ) -> Result<Self, KernelError> {
        let inner = ffi::extrude_wire_segments(
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.u_axis[0],
            plane.u_axis[1],
            plane.u_axis[2],
            plane.v_axis[0],
            plane.v_axis[1],
            plane.v_axis[2],
            plane.normal[0],
            plane.normal[1],
            plane.normal[2],
            seg_types,
            seg_coords,
            depth,
            symmetric,
        )?;
        Self::from_raw(inner)
    }

    pub fn revolve_polygon(
        plane: PlaneFrame,
        points_2d: &[[f64; 2]],
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        angle_deg: f64,
    ) -> Result<Self, KernelError> {
        let mut flat = Vec::with_capacity(points_2d.len() * 2);
        for p in points_2d {
            flat.push(p[0]);
            flat.push(p[1]);
        }
        let inner = ffi::revolve_polygon(
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.u_axis[0],
            plane.u_axis[1],
            plane.u_axis[2],
            plane.v_axis[0],
            plane.v_axis[1],
            plane.v_axis[2],
            &flat,
            axis_origin[0],
            axis_origin[1],
            axis_origin[2],
            axis_dir[0],
            axis_dir[1],
            axis_dir[2],
            angle_deg,
        )?;
        Self::from_raw(inner)
    }

    pub fn fuse(&self, other: &BrepSolid) -> Result<Self, KernelError> {
        Self::from_raw(ffi::boolean_fuse(&self.inner, &other.inner)?)
    }

    pub fn cut(&self, tool: &BrepSolid) -> Result<Self, KernelError> {
        Self::from_raw(ffi::boolean_cut(&self.inner, &tool.inner)?)
    }

    pub fn intersect(&self, other: &BrepSolid) -> Result<Self, KernelError> {
        Self::from_raw(ffi::boolean_common(&self.inner, &other.inner)?)
    }

    /// Merges coplanar / coaxial same-domain faces and collinear edges while preserving
    /// solid validity and volume within 0.5%.
    pub fn unify_same_domain(&self) -> Result<Self, KernelError> {
        Self::from_raw(ffi::unify_same_domain_shape(&self.inner)?)
    }

    /// Multi-body single-pass Boolean union (`self ∪ tools[0] ∪ tools[1] ∪ ...`).
    pub fn fuse_many(&self, tools: &[&BrepSolid]) -> Result<Self, KernelError> {
        let mut batch = ffi::new_shape_batch_builder()?;
        for t in tools {
            ffi::add_shape_to_batch(batch.pin_mut(), &t.inner)?;
        }
        Self::from_raw(ffi::fuse_many_shapes(&self.inner, &batch)?)
    }

    /// Multi-body single-pass Boolean subtraction (`self \ (tools[0] ∪ tools[1] ∪ ...)`).
    pub fn cut_many(&self, tools: &[&BrepSolid]) -> Result<Self, KernelError> {
        let mut batch = ffi::new_shape_batch_builder()?;
        for t in tools {
            ffi::add_shape_to_batch(batch.pin_mut(), &t.inner)?;
        }
        Self::from_raw(ffi::cut_many_shapes(&self.inner, &batch)?)
    }

    /// Runs the extended multi-stage B-Rep deep healing pipeline (`ShapeFix_Shape`,
    /// `ShapeFix_Wireframe`, guarded `ShapeFix_FixSmallFace`, and guarded `UnifySameDomain`).
    pub fn deep_heal(&self) -> Result<(Self, DeepHealReport), KernelError> {
        let mut raw = ffi::DeepHealFfiResult {
            before_faces: 0,
            after_faces: 0,
            before_edges: 0,
            after_edges: 0,
            was_valid_before: false,
            is_valid_after: false,
            volume_before: 0.0,
            volume_after: 0.0,
            error: String::new(),
        };
        let inner = ffi::deep_heal_shape(&self.inner, &mut raw)?;
        let report = DeepHealReport {
            before_faces: raw.before_faces,
            after_faces: raw.after_faces,
            before_edges: raw.before_edges,
            after_edges: raw.after_edges,
            was_valid_before: raw.was_valid_before,
            is_valid_after: raw.is_valid_after,
            volume_before: raw.volume_before,
            volume_after: raw.volume_after,
            error: raw.error,
        };
        Ok((Self::from_raw(inner)?, report))
    }

    /// Direct editing: removes the selected 1-based face IDs (e.g. holes, fillets, pockets)
    /// and closes the surrounding analytical surfaces via OCCT `BRepAlgoAPI_Defeaturing`.
    pub fn delete_faces(&self, face_ids: &[u32]) -> Result<Self, KernelError> {
        Self::from_raw(ffi::delete_faces_shape(&self.inner, face_ids)?)
    }

    /// Direct editing: pushes or pulls a planar or cylindrical face by `offset_mm`.
    /// Positive `offset_mm` pushes along the outward material normal (adds material on planar
    /// and external cylindrical faces, shrinks internal holes); negative pulls inward.
    pub fn move_face(&self, face_id: u32, offset_mm: f64) -> Result<Self, KernelError> {
        Self::from_raw(ffi::move_face_shape(&self.inner, face_id, offset_mm)?)
    }

    /// Analyzes all internal cylindrical holes directly on the OpenCASCADE `TopoDS_Shape` in
    /// full `f64` precision (zero `f32` quantization even at `750 m` coordinates), using true
    /// B-Rep edge adjacency, solid ownership, and `BRepClass3d_SolidClassifier` void/material
    /// continuity probes.
    pub fn analyze_holes_f64(&self) -> Vec<BrepHoleInfo> {
        ffi::analyze_brep_holes_f64(&self.inner)
            .into_iter()
            .map(|raw| BrepHoleInfo {
                classification: HoleClassification::from_u8(raw.classification),
                wall_face_ids: raw.wall_face_ids,
                bottom_face_ids: raw.bottom_face_ids,
                all_face_ids: raw.all_face_ids,
                radius_mm: raw.radius_mm,
                diameter_mm: raw.diameter_mm,
                depth_mm: raw.depth_mm,
                cyl_depth_mm: raw.cyl_depth_mm,
                axis_origin: [raw.axis_origin_x, raw.axis_origin_y, raw.axis_origin_z],
                axis_dir: [raw.axis_dir_x, raw.axis_dir_y, raw.axis_dir_z],
                entry_point: [raw.entry_x, raw.entry_y, raw.entry_z],
                bottom_point: [raw.bottom_x, raw.bottom_y, raw.bottom_z],
                coverage_deg: raw.coverage_deg,
                solid_index: raw.solid_index,
                solid_count: raw.solid_count,
                remaining_wall_mm: raw.has_remaining_wall.then_some(raw.remaining_wall_mm),
                editable: raw.editable,
                edit_blocked_reason: (!raw.edit_blocked_reason.is_empty())
                    .then_some(raw.edit_blocked_reason),
            })
            .collect()
    }

    /// Directly and locally edits a single FeatureWorks-recognized `BlindFlat` or `Through`
    /// cylindrical hole on a single watertight B-Rep solid with strict pre-op drift/breakthrough
    /// guards and post-op `BRepCheck_Analyzer` + analytical `DeltaV` verification (fail-closed).
    pub fn edit_recognized_hole(
        &self,
        spec: &RecognizedHoleEditSpec,
    ) -> Result<(Self, RecognizedHoleEditResult), KernelError> {
        let mut raw = ffi::RecognizedHoleEditFfiResult {
            volume_before_mm3: 0.0,
            volume_after_mm3: 0.0,
            actual_delta_volume_mm3: 0.0,
            expected_delta_volume_mm3: 0.0,
            old_diameter_mm: 0.0,
            new_diameter_mm: 0.0,
            old_depth_mm: 0.0,
            new_depth_mm: 0.0,
        };
        let (has_d, val_d) = match spec.target_diameter_mm {
            Some(v) => (true, v),
            None => (false, 0.0),
        };
        let (has_h, val_h) = match spec.target_depth_mm {
            Some(v) => (true, v),
            None => (false, 0.0),
        };
        let inner = ffi::edit_recognized_hole_shape(
            &self.inner,
            spec.expected_classification.to_u8(),
            &spec.wall_face_ids,
            &spec.bottom_face_ids,
            spec.expected_entry_point[0],
            spec.expected_entry_point[1],
            spec.expected_entry_point[2],
            spec.expected_axis_dir[0],
            spec.expected_axis_dir[1],
            spec.expected_axis_dir[2],
            spec.expected_diameter_mm,
            spec.expected_depth_mm,
            spec.edit_kind.to_u8(),
            has_d,
            val_d,
            has_h,
            val_h,
            &mut raw,
        )?;
        let solid = Self::from_raw(inner)?;
        let result = RecognizedHoleEditResult {
            volume_before_mm3: raw.volume_before_mm3,
            volume_after_mm3: raw.volume_after_mm3,
            actual_delta_volume_mm3: raw.actual_delta_volume_mm3,
            expected_delta_volume_mm3: raw.expected_delta_volume_mm3,
            old_diameter_mm: raw.old_diameter_mm,
            new_diameter_mm: raw.new_diameter_mm,
            old_depth_mm: raw.old_depth_mm,
            new_depth_mm: raw.new_depth_mm,
        };
        Ok((solid, result))
    }

    /// Direct editing: splits the target face along its intersection with `plane` while keeping
    /// a single watertight solid (Hainbuch CAD Split Face semantics).
    pub fn split_face(&self, face_id: u32, plane: &PlaneFrame) -> Result<Self, KernelError> {
        Self::from_raw(ffi::split_face_shape(
            &self.inner,
            face_id,
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.u_axis[0],
            plane.u_axis[1],
            plane.u_axis[2],
            plane.v_axis[0],
            plane.v_axis[1],
            plane.v_axis[2],
            plane.normal[0],
            plane.normal[1],
            plane.normal[2],
        )?)
    }

    pub fn fillet(&self, edge_ids: &[u32], radius: f64) -> Result<Self, KernelError> {
        Self::from_raw(ffi::apply_fillet(&self.inner, edge_ids, radius)?)
    }

    /// Applies a variable-radius fillet (`radius_start -> radius_end`) along each selected edge
    /// via `BRepFilletAPI_MakeFillet::Add(r1, r2, edge)` with full OCCT history tracking.
    pub fn variable_fillet(
        &self,
        edge_ids: &[u32],
        radius_start: f64,
        radius_end: f64,
    ) -> Result<Self, KernelError> {
        Self::from_raw(ffi::apply_variable_fillet(
            &self.inner,
            edge_ids,
            radius_start,
            radius_end,
        )?)
    }

    pub fn chamfer(&self, edge_ids: &[u32], distance: f64) -> Result<Self, KernelError> {
        Self::from_raw(ffi::apply_chamfer(&self.inner, edge_ids, distance)?)
    }

    pub fn shell(&self, remove_face_ids: &[u32], thickness: f64) -> Result<Self, KernelError> {
        Self::from_raw(ffi::apply_shell(&self.inner, remove_face_ids, thickness)?)
    }

    /// Applies a multi-thickness shell removing `remove_face_ids`, using `default_thickness` on
    /// standard walls and per-face thickness overrides `(face_id, thickness_mm)` via OCCT
    /// `BRepOffset_MakeOffset::SetOffsetOnFace` with full OCCT history tracking.
    pub fn multi_thickness_shell(
        &self,
        remove_face_ids: &[u32],
        default_thickness: f64,
        face_overrides: &[(u32, f64)],
    ) -> Result<Self, KernelError> {
        if face_overrides.is_empty() {
            return self.shell(remove_face_ids, default_thickness);
        }
        let ov_ids: Vec<u32> = face_overrides.iter().map(|&(fid, _)| fid).collect();
        let ov_thk: Vec<f64> = face_overrides.iter().map(|&(_, t)| t).collect();
        Self::from_raw(ffi::apply_multi_thickness_shell(
            &self.inner,
            remove_face_ids,
            default_thickness,
            &ov_ids,
            &ov_thk,
        )?)
    }

    /// Surface modeling: extracts the selected 1-based face and thickens it into an independent
    /// watertight solid plate or curved shell by `thickness_mm` (optionally symmetric on both sides).
    pub fn thicken_face(
        &self,
        face_id: u32,
        thickness_mm: f64,
        both_sides: bool,
    ) -> Result<BrepSolid, KernelError> {
        if !thickness_mm.is_finite() || thickness_mm <= 1e-4 || thickness_mm > 1e6 {
            return Err(KernelError {
                code: KernelErrorCode::InvalidInput,
                message: "ThickenFace thickness_mm must be finite and > 1e-4".to_string(),
            });
        }
        Self::from_raw(ffi::thicken_face_shape(
            &self.inner,
            face_id,
            thickness_mm,
            both_sides,
        )?)
    }

    /// Surface modeling: builds a solid patch filling a closed 3D boundary loop (`>= 3` finite
    /// non-collinear points) and extrudes/thickens it by `thickness_mm` (`0.05..=500.0`).
    /// Coplanar loops use an analytical planar face; warped 3D loops use OCCT Coons/plate filling.
    pub fn fill_boundary_patch(
        boundary_3d: &[[f64; 3]],
        thickness_mm: f64,
    ) -> Result<BrepSolid, KernelError> {
        if boundary_3d.len() < 3 {
            return Err(KernelError {
                code: KernelErrorCode::InvalidInput,
                message: "FillBoundaryPatch requires at least 3 3D boundary points".to_string(),
            });
        }
        if !thickness_mm.is_finite() || !(0.05..=500.0).contains(&thickness_mm) {
            return Err(KernelError {
                code: KernelErrorCode::InvalidInput,
                message: "FillBoundaryPatch thickness_mm must be finite and in 0.05..=500.0"
                    .to_string(),
            });
        }
        let mut flat_xyz = Vec::with_capacity(boundary_3d.len() * 3);
        for p in boundary_3d {
            if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                return Err(KernelError {
                    code: KernelErrorCode::InvalidInput,
                    message: "FillBoundaryPatch boundary coordinates must be finite".to_string(),
                });
            }
            flat_xyz.extend_from_slice(p);
        }
        Self::from_raw(ffi::make_fill_boundary_patch(&flat_xyz, thickness_mm)?)
    }

    /// Builds standalone extruded 3D text glyph solids on `frame` along `+frame.normal` by `depth_mm`.
    pub fn make_text_solids_on_frame(
        frame: &PlaneFrame,
        text: &str,
        height_mm: f64,
        depth_mm: f64,
        spacing_mm: f64,
    ) -> Result<Vec<BrepSolid>, KernelError> {
        make_text_solids_on_frame(frame, text, height_mm, depth_mm, spacing_mm)
    }

    /// Engraves (`emboss == false`) or embosses (`emboss == true`) 3D geometric stroke text on
    /// `frame` onto `self`. Embossed text extends outward `+depth_mm` with `-0.05 mm` overlap into
    /// the base solid and is fused via `fuse_many`; engraved text extends inward `-depth_mm` with
    /// `+0.05 mm` clearance outside the base solid and is cut via `cut_many`.
    pub fn engrave_text_on_frame(
        &self,
        frame: &PlaneFrame,
        text: &str,
        height_mm: f64,
        depth_mm: f64,
        spacing_mm: f64,
        emboss: bool,
    ) -> Result<BrepSolid, KernelError> {
        let norm_frame =
            validate_and_normalize_text_inputs(frame, text, height_mm, depth_mm, spacing_mm)?;
        let overlap = 0.05;
        let (shifted_frame, extrude_depth) = if emboss {
            (norm_frame.offset(-overlap), depth_mm + overlap)
        } else {
            (norm_frame.offset(-depth_mm), depth_mm + overlap)
        };
        let solids = build_text_solids_on_normalized_frame(
            &shifted_frame,
            text,
            height_mm,
            extrude_depth,
            spacing_mm,
        )?;
        let refs: Vec<&BrepSolid> = solids.iter().collect();
        if emboss {
            self.fuse_many(&refs)
        } else {
            self.cut_many(&refs)
        }
    }

    pub fn loft_circles(
        plane: PlaneFrame,
        heights: &[f64],
        radii: &[f64],
        ruled: bool,
    ) -> Result<Self, KernelError> {
        Self::from_raw(ffi::make_loft_circles(
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.u_axis[0],
            plane.u_axis[1],
            plane.u_axis[2],
            plane.normal[0],
            plane.normal[1],
            plane.normal[2],
            heights,
            radii,
            ruled,
        )?)
    }

    pub fn mirror(&self, plane: PlaneFrame, fuse_with_original: bool) -> Result<Self, KernelError> {
        Self::from_raw(ffi::mirror_shape(
            &self.inner,
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.normal[0],
            plane.normal[1],
            plane.normal[2],
            fuse_with_original,
        )?)
    }

    pub fn sweep_pipe(
        spine_3d: &[[f64; 3]],
        outer_radius: f64,
        inner_radius: f64,
    ) -> Result<Self, KernelError> {
        let mut flat = Vec::with_capacity(spine_3d.len() * 3);
        for p in spine_3d {
            flat.extend_from_slice(p);
        }
        Self::from_raw(ffi::make_sweep_pipe(&flat, outer_radius, inner_radius)?)
    }

    /// Sweeps any closed 2D polygon profile along a 3D spine wire using OCCT `BRepOffsetAPI_MakePipeShell`.
    pub fn sweep_polygon(
        spine_xyz: &[[f64; 3]],
        profile_2d: &[[f64; 2]],
    ) -> Result<Self, KernelError> {
        let mut flat_spine = Vec::with_capacity(spine_xyz.len() * 3);
        for p in spine_xyz {
            flat_spine.extend_from_slice(p);
        }
        let mut flat_profile = Vec::with_capacity(profile_2d.len() * 2);
        for p in profile_2d {
            flat_profile.extend_from_slice(p);
        }
        Self::from_raw(ffi::make_sweep_polygon(&flat_spine, &flat_profile)?)
    }

    /// Sweeps a circular solid or hollow tube along a smooth C2-continuous 3D OCCT B-Spline spine
    /// via `BRepOffsetAPI_MakePipeShell` (with automatic fallback for 2-point straight segments).
    pub fn operation_history(&self) -> ShapeHistory {
        let raw = ffi::get_shape_history(&self.inner);
        ShapeHistory {
            entries: raw
                .entries
                .into_iter()
                .map(|e| FaceHistoryEntry {
                    out_face_id: e.out_face_id,
                    role: FaceHistoryRole::from_u8(e.role),
                    source_id: e.source_id,
                    split_index: e.split_index,
                })
                .collect(),
            deleted_a_faces: raw.deleted_a_faces,
            deleted_b_faces: raw.deleted_b_faces,
        }
    }

    /// Returns `(edge_id, face_a, face_b, midpoint_mm, length_mm)` for every topological edge in this B-Rep solid.
    pub fn edge_face_adjacency(&self) -> Vec<EdgeFaceAdjacency> {
        ffi::get_edge_face_adjacency(&self.inner)
            .into_iter()
            .map(|a| EdgeFaceAdjacency {
                edge_id: a.edge_id,
                face_a: a.face_a,
                face_b: a.face_b,
                midpoint_mm: [a.mid_x, a.mid_y, a.mid_z],
                length_mm: a.length_mm,
            })
            .collect()
    }
    pub fn sweep_pipe_bspline(
        spine: &[[f64; 3]],
        outer_r: f64,
        inner_r: f64,
    ) -> Result<Self, KernelError> {
        let mut flat = Vec::with_capacity(spine.len() * 3);
        for p in spine {
            flat.extend_from_slice(p);
        }
        Self::from_raw(ffi::make_sweep_pipe_bspline(&flat, outer_r, inner_r)?)
    }

    /// Sweeps a circular solid or hollow pipe along an exact G1 wire of alternating 3D lines
    /// (`Geom_Line`) and 3-point circular elbow arcs (`GC_MakeArcOfCircle`) via `BRepOffsetAPI_MakePipeShell`.
    pub fn sweep_pipe_wire_segments(
        segments: &[PipeCenterlineSeg],
        outer_radius: f64,
        inner_radius: f64,
    ) -> KernelResult<Self> {
        let mut seg_types = Vec::with_capacity(segments.len());
        let mut seg_pts_xyz = Vec::with_capacity(segments.len() * 9);
        for seg in segments {
            match *seg {
                PipeCenterlineSeg::Line { start, end } => {
                    seg_types.push(0u8);
                    seg_pts_xyz.extend_from_slice(&start);
                    seg_pts_xyz.extend_from_slice(&[
                        0.5 * (start[0] + end[0]),
                        0.5 * (start[1] + end[1]),
                        0.5 * (start[2] + end[2]),
                    ]);
                    seg_pts_xyz.extend_from_slice(&end);
                }
                PipeCenterlineSeg::Arc3Pt { start, mid, end } => {
                    seg_types.push(1u8);
                    seg_pts_xyz.extend_from_slice(&start);
                    seg_pts_xyz.extend_from_slice(&mid);
                    seg_pts_xyz.extend_from_slice(&end);
                }
            }
        }
        Self::from_raw(ffi::make_sweep_pipe_wire_segments(
            &seg_types,
            &seg_pts_xyz,
            outer_radius,
            inner_radius,
        )?)
    }

    /// Sweeps an arbitrary closed 2D polygon profile along a smooth C2-continuous 3D OCCT B-Spline spine
    /// via `BRepOffsetAPI_MakePipeShell` (with automatic fallback for 2-point straight segments).
    pub fn sweep_polygon_bspline(
        spine: &[[f64; 3]],
        profile_2d: &[[f64; 2]],
    ) -> Result<Self, KernelError> {
        let mut flat_spine = Vec::with_capacity(spine.len() * 3);
        for p in spine {
            flat_spine.extend_from_slice(p);
        }
        let mut flat_profile = Vec::with_capacity(profile_2d.len() * 2);
        for p in profile_2d {
            flat_profile.extend_from_slice(p);
        }
        Self::from_raw(ffi::make_sweep_polygon_bspline(&flat_spine, &flat_profile)?)
    }

    pub fn draft(&self, neutral_plane: PlaneFrame, angle_deg: f64) -> Result<Self, KernelError> {
        Self::from_raw(ffi::apply_draft_angle(
            &self.inner,
            neutral_plane.origin[0],
            neutral_plane.origin[1],
            neutral_plane.origin[2],
            neutral_plane.normal[0],
            neutral_plane.normal[1],
            neutral_plane.normal[2],
            angle_deg,
        )?)
    }

    /// Cuts a true 3D ISO 68-1 / DIN 13 60° helical thread (external or internal, right- or left-hand).
    #[allow(clippy::too_many_arguments)]
    pub fn apply_helical_thread(
        &self,
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        nominal_dia_mm: f64,
        pitch_mm: f64,
        length_mm: f64,
        is_internal: bool,
        left_hand: bool,
    ) -> Result<Self, KernelError> {
        Self::from_raw(ffi::apply_helical_thread(
            &self.inner,
            axis_origin[0],
            axis_origin[1],
            axis_origin[2],
            axis_dir[0],
            axis_dir[1],
            axis_dir[2],
            nominal_dia_mm,
            pitch_mm,
            length_mm,
            is_internal,
            left_hand,
        )?)
    }

    /// Cuts true 3D DIN 82 knurling grooves around a cylindrical shaft:
    /// `pattern_code`: 0 = StraightRAA (parallel), 1 = DiamondRGE (cross ±30°),
    /// 2 = LeftRBL (-30°), 3 = RightRBR (+30°).
    #[allow(clippy::too_many_arguments)]
    pub fn apply_knurl(
        &self,
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        diameter_mm: f64,
        length_mm: f64,
        pitch_mm: f64,
        depth_mm: f64,
        pattern_code: u8,
    ) -> Result<Self, KernelError> {
        Self::from_raw(ffi::apply_knurl(
            &self.inner,
            axis_origin[0],
            axis_origin[1],
            axis_origin[2],
            axis_dir[0],
            axis_dir[1],
            axis_dir[2],
            diameter_mm,
            length_mm,
            pitch_mm,
            depth_mm,
            pattern_code,
        )?)
    }

    /// Cuts a 360° revolved annular groove / undercut (DIN 76 relief groove or DIN 3771 O-Ring groove).
    pub fn apply_revolved_groove(
        &self,
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        base_dia_mm: f64,
        width_mm: f64,
        depth_mm: f64,
        is_internal: bool,
    ) -> Result<Self, KernelError> {
        Self::from_raw(ffi::apply_revolved_groove(
            &self.inner,
            axis_origin[0],
            axis_origin[1],
            axis_origin[2],
            axis_dir[0],
            axis_dir[1],
            axis_dir[2],
            base_dia_mm,
            width_mm,
            depth_mm,
            is_internal,
        )?)
    }

    pub fn linear_pattern(
        &self,
        count_x: u32,
        spacing_x: f64,
        count_z: u32,
        spacing_z: f64,
    ) -> Result<Self, KernelError> {
        Self::from_raw(ffi::linear_pattern_shape(
            &self.inner,
            count_x,
            spacing_x,
            count_z,
            spacing_z,
        )?)
    }

    pub fn circular_pattern(
        &self,
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        count: u32,
        total_angle_deg: f64,
    ) -> Result<Self, KernelError> {
        Self::from_raw(ffi::circular_pattern_shape(
            &self.inner,
            axis_origin[0],
            axis_origin[1],
            axis_origin[2],
            axis_dir[0],
            axis_dir[1],
            axis_dir[2],
            count,
            total_angle_deg,
        )?)
    }

    pub fn loft_polygons(sections: &[Vec<[f64; 3]>], ruled: bool) -> Result<Self, KernelError> {
        let mut counts = Vec::with_capacity(sections.len());
        let mut flat = Vec::new();
        for sec in sections {
            counts.push(sec.len() as u32);
            for p in sec {
                flat.extend_from_slice(p);
            }
        }
        Self::from_raw(ffi::make_loft_polygons(&counts, &flat, ruled)?)
    }

    fn tessellate_raw(&self, linear_deflection: f64, angular_deflection: f64) -> RenderMesh {
        let raw = ffi::tessellate_shape(&self.inner, linear_deflection, angular_deflection);
        let positions = raw.positions.as_chunks::<3>().0.to_vec();
        let normals = raw.normals.as_chunks::<3>().0.to_vec();
        let edge_positions = raw.edge_positions.as_chunks::<3>().0.to_vec();
        let local_positions = raw.local_positions.as_chunks::<3>().0.to_vec();
        let local_edge_positions = raw.local_edge_positions.as_chunks::<3>().0.to_vec();
        let origin_offset_mm = [raw.origin_x, raw.origin_y, raw.origin_z];
        let faces: Vec<FaceInfo> = raw
            .faces
            .into_iter()
            .map(|f| FaceInfo {
                id: f.id,
                area_mm2: f.area,
                centroid: [f.cx, f.cy, f.cz],
                centroid_f64: Some([f.cx_f64, f.cy_f64, f.cz_f64]),
                normal: [f.nx, f.ny, f.nz],
                is_planar: f.is_planar,
                is_cylindrical: f.is_cylindrical,
                is_internal: f.is_internal,
                radius_mm: f.radius,
                cyl_u_span_rad: f.cyl_u_span_rad,
                cyl_v_span_mm: f.cyl_v_span_mm,
                has_closed_circular_edge: f.has_closed_circular_edge,
                axis_origin: [f.axis_ox, f.axis_oy, f.axis_oz],
                axis_origin_f64: Some([f.axis_ox_f64, f.axis_oy_f64, f.axis_oz_f64]),
                surface_type: SurfaceKind::from_u8(f.surface_type),
                bbox_min: [f.bmin_x, f.bmin_y, f.bmin_z],
                bbox_max: [f.bmax_x, f.bmax_y, f.bmax_z],
                bbox_min_f64: Some([f.bmin_x_f64, f.bmin_y_f64, f.bmin_z_f64]),
                bbox_max_f64: Some([f.bmax_x_f64, f.bmax_y_f64, f.bmax_z_f64]),
                adjacency_hash: f.adjacency_hash,
            })
            .collect();
        let edges = raw
            .edges
            .into_iter()
            .map(|e| {
                let mut face_ids = Vec::with_capacity(2);
                let mut adjacent_normals = Vec::with_capacity(2);
                let mut adjacent_surface_types = Vec::with_capacity(2);
                for fid in [e.face_a, e.face_b] {
                    if fid >= 1 {
                        if let Some(face) = faces.get((fid - 1) as usize) {
                            face_ids.push(fid);
                            adjacent_normals.push(face.normal);
                            adjacent_surface_types.push(face.surface_type);
                        }
                    }
                }
                EdgeInfo {
                    id: e.id,
                    length_mm: e.length,
                    midpoint: [e.mx, e.my, e.mz],
                    midpoint_f64: Some([e.mx_f64, e.my_f64, e.mz_f64]),
                    is_circular: e.is_circular,
                    radius_mm: e.radius,
                    curve_type: CurveKind::from_u8(e.curve_type),
                    tangent: [e.tx, e.ty, e.tz],
                    bbox_min: [e.bmin_x, e.bmin_y, e.bmin_z],
                    bbox_max: [e.bmax_x, e.bmax_y, e.bmax_z],
                    bbox_min_f64: Some([e.bmin_x_f64, e.bmin_y_f64, e.bmin_z_f64]),
                    bbox_max_f64: Some([e.bmax_x_f64, e.bmax_y_f64, e.bmax_z_f64]),
                    face_ids,
                    adjacent_normals,
                    adjacent_surface_types,
                }
            })
            .collect();

        RenderMesh {
            positions,
            normals,
            vert_face_ids: raw.vert_face_ids,
            indices: raw.indices,
            edge_positions,
            edge_segment_ids: raw.edge_segment_ids,
            faces,
            edges,
            origin_offset_mm,
            local_positions,
            local_edge_positions,
        }
    }

    pub fn tessellate(&self, linear_deflection: f64, angular_deflection: f64) -> RenderMesh {
        let mesh = self.tessellate_raw(linear_deflection, angular_deflection);
        if validate_mesh_completeness_for_minting(&mesh) {
            if let Ok(mesh_sha256) = mesh.complete_geometry_sha256_bytes() {
                record_authoritative_tessellation(ProvenanceLedgerEntry {
                    solid_uid: self.solid_uid,
                    brep_sha256: self.brep_sha256_cache.get().copied(),
                    mesh_sha256,
                    linear_deflection,
                    angular_deflection,
                    face_count: mesh.faces.len() as u32,
                    triangle_count: mesh.indices.len() / 3,
                });
            }
        }
        mesh
    }

    /// Tessellates this solid and mints an unforgeable [`AuthoritativeTessellation`] cryptographically
    /// bound to `(canonical_brep_sha256, complete_mesh_geometry_sha256)`.
    ///
    /// Fails closed if tessellation is cancelled/incomplete, any positive-area B-Rep face lacks
    /// triangles, or any geometry datum is non-finite.
    pub fn tessellate_authoritative(
        &self,
        linear_deflection: f64,
        angular_deflection: f64,
    ) -> Result<AuthoritativeTessellation, KernelError> {
        let mesh = self.tessellate_raw(linear_deflection, angular_deflection);
        if !validate_mesh_completeness_for_minting(&mesh) {
            return Err(KernelError {
                code: KernelErrorCode::OperationFailed,
                message: "Authoritative tessellation failed completeness check (missing face triangles or invalid buffers)."
                    .to_string(),
            });
        }
        let brep_bytes = self.canonical_brep_sha256_bytes()?;
        let mesh_bytes = mesh
            .complete_geometry_sha256_bytes()
            .map_err(|message| KernelError {
                code: KernelErrorCode::OperationFailed,
                message,
            })?;
        let face_count = mesh.faces.len() as u32;
        let triangle_count = mesh.indices.len() / 3;
        record_authoritative_tessellation(ProvenanceLedgerEntry {
            solid_uid: self.solid_uid,
            brep_sha256: Some(brep_bytes),
            mesh_sha256: mesh_bytes,
            linear_deflection,
            angular_deflection,
            face_count,
            triangle_count,
        });
        let provenance = TessellationProvenance {
            canonical_brep_sha256: sha256_bytes_to_hex(brep_bytes),
            complete_mesh_geometry_sha256: sha256_bytes_to_hex(mesh_bytes),
            linear_deflection,
            angular_deflection,
            face_count,
            triangle_count,
        };
        Ok(AuthoritativeTessellation { mesh, provenance })
    }

    /// Checks whether `mesh` matches an unforgeable authoritative tessellation minted directly from
    /// this exact [`BrepSolid`] (verified via live `complete_geometry_sha256` + `canonical_brep_sha256`).
    ///
    /// Returns `None` immediately if ANY vertex, normal, `vert_face_ids`, triangle index, or face
    /// metadata entry was mutated after tessellation, or if `mesh` did not originate from this solid.
    pub fn lookup_authoritative_tessellation_provenance(
        &self,
        mesh: &RenderMesh,
    ) -> Option<TessellationProvenance> {
        let mesh_bytes = mesh.complete_geometry_sha256_bytes().ok()?;
        let uid_hit = {
            let guard = provenance_ledger()
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            guard.entries.iter().rev().find_map(|e| {
                if e.solid_uid == self.solid_uid && e.mesh_sha256 == mesh_bytes {
                    Some((
                        e.linear_deflection,
                        e.angular_deflection,
                        e.face_count,
                        e.triangle_count,
                        e.brep_sha256,
                    ))
                } else {
                    None
                }
            })
        };
        if let Some((lin, ang, fc, tc, cached_brep)) = uid_hit {
            if mesh.faces.len() != fc as usize || mesh.indices.len() != tc * 3 {
                return None;
            }
            let live_brep = self.canonical_brep_sha256_bytes().ok()?;
            let brep_bytes = match cached_brep {
                Some(b) => {
                    if b != live_brep {
                        return None;
                    }
                    b
                }
                None => {
                    record_authoritative_tessellation(ProvenanceLedgerEntry {
                        solid_uid: self.solid_uid,
                        brep_sha256: Some(live_brep),
                        mesh_sha256: mesh_bytes,
                        linear_deflection: lin,
                        angular_deflection: ang,
                        face_count: fc,
                        triangle_count: tc,
                    });
                    live_brep
                }
            };
            return Some(TessellationProvenance {
                canonical_brep_sha256: sha256_bytes_to_hex(brep_bytes),
                complete_mesh_geometry_sha256: sha256_bytes_to_hex(mesh_bytes),
                linear_deflection: lin,
                angular_deflection: ang,
                face_count: fc,
                triangle_count: tc,
            });
        }

        // Cross-instance / post-deep_copy lookup via exact canonical B-Rep SHA-256
        let brep_bytes = self.canonical_brep_sha256_bytes().ok()?;
        let guard = provenance_ledger()
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        guard.entries.iter().rev().find_map(|e| {
            if e.brep_sha256 == Some(brep_bytes)
                && e.mesh_sha256 == mesh_bytes
                && mesh.faces.len() == e.face_count as usize
                && mesh.indices.len() == e.triangle_count * 3
            {
                Some(TessellationProvenance {
                    canonical_brep_sha256: sha256_bytes_to_hex(brep_bytes),
                    complete_mesh_geometry_sha256: sha256_bytes_to_hex(mesh_bytes),
                    linear_deflection: e.linear_deflection,
                    angular_deflection: e.angular_deflection,
                    face_count: e.face_count,
                    triangle_count: e.triangle_count,
                })
            } else {
                None
            }
        })
    }

    /// Runs a 100% exhaustive, ZERO-cap, ZERO-skip geometric and topological verification of `mesh`
    /// against `self` in C++ across ALL B-Rep faces `1..=num_faces`, ALL vertices, ALL triangles,
    /// and ALL 3 `vert_face_ids` per triangle (NEVER short-circuits via the provenance ledger).
    pub fn verify_mesh_exhaustive(
        &self,
        mesh: &RenderMesh,
        actual_mp: &MassProperties,
    ) -> Result<MeshBrepVerificationReport, String> {
        let expected_faces = actual_mp.num_faces as usize;
        if expected_faces == 0 || mesh.faces.len() != expected_faces {
            return Err(format!(
                "Pre-Solve-Konsistenzfehler: RenderMesh hat {} Faces, BrepSolid hat jedoch {} Faces.",
                mesh.faces.len(),
                expected_faces
            ));
        }
        let n_verts = mesh.positions.len();
        if n_verts < 4 || mesh.indices.len() < 12 || !mesh.indices.len().is_multiple_of(3) {
            return Err(format!(
                "Pre-Solve-Konsistenzfehler: Ungueltige RenderMesh-Triangulation ({n_verts} Vertices, {} Indizes).",
                mesh.indices.len()
            ));
        }
        if mesh.vert_face_ids.len() != n_verts || mesh.normals.len() != n_verts {
            return Err(format!(
                "Pre-Solve-Konsistenzfehler: Inkonsistente RenderMesh-Pufferlaengen (positions={n_verts}, normals={}, vert_face_ids={}).",
                mesh.normals.len(),
                mesh.vert_face_ids.len()
            ));
        }
        if !mesh.local_positions.is_empty() && mesh.local_positions.len() != n_verts {
            return Err(format!(
                "Pre-Solve-Konsistenzfehler: Inkonsistente local_positions-Laenge ({} vs positions={n_verts}).",
                mesh.local_positions.len()
            ));
        }

        let diag_raw = ((actual_mp.bbox_max[0] - actual_mp.bbox_min[0]).powi(2)
            + (actual_mp.bbox_max[1] - actual_mp.bbox_min[1]).powi(2)
            + (actual_mp.bbox_max[2] - actual_mp.bbox_min[2]).powi(2))
        .sqrt();
        let diag = diag_raw.max(1.0);
        let max_abs_coord = actual_mp
            .bbox_min
            .iter()
            .chain(actual_mp.bbox_max.iter())
            .map(|v| v.abs())
            .fold(0.0_f64, f64::max);
        let coord_tol_f64 = (1e-3 * diag).clamp(1e-3, 0.5);
        let legacy_coord_tol = coord_tol_f64.max(1e-4 * max_abs_coord);
        let vertex_tol = if mesh.has_floating_origin_local() {
            coord_tol_f64
        } else {
            legacy_coord_tol
        };

        // 1. Validate face table completeness (unique IDs 1..=expected_faces, finite fields, total area)
        let mut face_by_id: Vec<Option<&FaceInfo>> = vec![None; expected_faces + 1];
        let mut sum_face_area = 0.0_f64;
        for f in &mesh.faces {
            let fid = f.id as usize;
            if fid == 0 || fid > expected_faces {
                return Err(format!(
                    "Pre-Solve-Konsistenzfehler: Ungueltige RenderMesh Face-ID {} (erwartet 1..={expected_faces}).",
                    f.id
                ));
            }
            if face_by_id[fid].is_some() {
                return Err(format!(
                    "Pre-Solve-Konsistenzfehler: Doppelte RenderMesh Face-ID {}.",
                    f.id
                ));
            }
            if !f.area_mm2.is_finite() || f.area_mm2 < 0.0 {
                return Err(format!(
                    "Pre-Solve-Konsistenzfehler: Ungueltige Face-Flaeche bei Face #{}.",
                    f.id
                ));
            }
            let c = f.centroid_world_f64();
            let ax = f.axis_origin_world_f64();
            if !c.iter().all(|v| v.is_finite())
                || !ax.iter().all(|v| v.is_finite())
                || !f.normal.iter().all(|v| v.is_finite())
                || !f.radius_mm.is_finite()
            {
                return Err(format!(
                    "Pre-Solve-Konsistenzfehler: Nicht-endliche Face-Metadaten bei Face #{}.",
                    f.id
                ));
            }
            let _ = effective_face_surface_kind_u8(f)?;
            sum_face_area += f.area_mm2;
            face_by_id[fid] = Some(f);
        }
        let area_scale = actual_mp
            .surface_area_mm2
            .abs()
            .max(sum_face_area.abs())
            .max(1e-6);
        if (sum_face_area - actual_mp.surface_area_mm2).abs() / area_scale > 1e-3 {
            return Err(format!(
                "Pre-Solve-Konsistenzfehler: Summe der RenderMesh-Face-Flaechen ({sum_face_area:.3} mm^2) weicht von BrepSolid ({:.3} mm^2) ab.",
                actual_mp.surface_area_mm2
            ));
        }

        // 2. Build canonical 1..=expected_faces metadata table for C++ exhaustive verifier
        let mut ffi_faces = Vec::with_capacity(expected_faces);
        for (fid, f_opt) in face_by_id.iter().enumerate().skip(1) {
            let f = f_opt.ok_or_else(|| {
                format!("Pre-Solve-Konsistenzfehler: Fehlende RenderMesh Face #{fid}.")
            })?;
            let cw = f.centroid_world_f64();
            let ax = f.axis_origin_world_f64();
            ffi_faces.push(ffi::MeshFaceCheckFfi {
                id: f.id,
                surface_type: effective_face_surface_kind_u8(f)?,
                area_mm2: f.area_mm2,
                cx_f64: cw[0],
                cy_f64: cw[1],
                cz_f64: cw[2],
                nx: f.normal[0],
                ny: f.normal[1],
                nz: f.normal[2],
                radius_mm: f.radius_mm,
                axis_ox_f64: ax[0],
                axis_oy_f64: ax[1],
                axis_oz_f64: ax[2],
                has_exact_centroid_f64: f.has_exact_centroid_f64(),
                has_exact_axis_f64: f
                    .axis_origin_f64
                    .is_some_and(|a| a.iter().all(|v| v.is_finite())),
            });
        }

        // 3. Reconstruct exact f64 world positions for ALL vertices & validate global bbox + vert_face_ids
        let mut world_xyz = Vec::with_capacity(n_verts * 3);
        for vi in 0..n_verts {
            let p = mesh.world_position_f64(vi).ok_or_else(|| {
                format!(
                    "Pre-Solve-Konsistenzfehler: Vertex #{vi} konnte nicht in f64 rekonstruiert werden."
                )
            })?;
            if !p.iter().all(|v| v.is_finite()) || !mesh.normals[vi].iter().all(|v| v.is_finite()) {
                return Err(format!(
                    "Pre-Solve-Konsistenzfehler: Nicht-endliche Vertex-Koordinate/-Normale bei Vertex #{vi}."
                ));
            }
            for k in 0..3 {
                if p[k] < actual_mp.bbox_min[k] - vertex_tol
                    || p[k] > actual_mp.bbox_max[k] + vertex_tol
                {
                    return Err(format!(
                        "Pre-Solve-Konsistenzfehler: RenderMesh-Vertex #{vi} liegt ausserhalb der BrepSolid-BoundingBox (Achse {k})."
                    ));
                }
            }
            let fid = mesh.vert_face_ids[vi] as usize;
            if fid == 0 || fid > expected_faces {
                return Err(format!(
                    "Pre-Solve-Konsistenzfehler: Ungueltige vert_face_id {fid} bei Vertex #{vi}."
                ));
            }
            world_xyz.push(p[0]);
            world_xyz.push(p[1]);
            world_xyz.push(p[2]);
        }

        // 4. Exhaustive triangle connectivity check across ALL 3 vert_face_ids on EVERY triangle
        for (ti, tri) in mesh.indices.as_chunks::<3>().0.iter().enumerate() {
            let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            if i0 >= n_verts || i1 >= n_verts || i2 >= n_verts {
                return Err(format!(
                    "Pre-Solve-Konsistenzfehler: RenderMesh Dreiecksindex ausserhalb der Vertex-Grenzen bei Dreieck #{ti}."
                ));
            }
            let f0 = mesh.vert_face_ids[i0];
            let f1 = mesh.vert_face_ids[i1];
            let f2 = mesh.vert_face_ids[i2];
            if f0 != f1 || f1 != f2 {
                return Err(format!(
                    "Pre-Solve-Konsistenzfehler: Inkonsistente Dreieck-Face-Zuweisung bei Dreieck #{ti} (vert_face_ids=[{f0}, {f1}, {f2}])."
                ));
            }
        }

        // 5. Single-lock C++ exhaustive analytical B-Rep verification over ALL faces, ALL vertices, ALL triangles
        let audit = ffi::verify_mesh_against_brep_exhaustive(
            &self.inner,
            &world_xyz,
            &mesh.vert_face_ids,
            &mesh.indices,
            &ffi_faces,
            vertex_tol,
            coord_tol_f64,
            legacy_coord_tol,
        );
        if !audit.ok {
            return Err(if audit.error.is_empty() {
                format!(
                    "Pre-Solve-Konsistenzfehler: Erschoepfende B-Rep-Mesh-Pruefung fehlgeschlagen (Face #{}).",
                    audit.failed_face_id
                )
            } else {
                audit.error
            });
        }
        if audit.checked_faces != actual_mp.num_faces
            || audit.checked_vertices != n_verts as u64
            || audit.checked_triangles != (mesh.indices.len() / 3) as u64
        {
            return Err(format!(
                "Pre-Solve-Konsistenzfehler: Unvollstaendige B-Rep-Mesh-Pruefung (faces={}/{}, verts={}/{}, tris={}/{}).",
                audit.checked_faces,
                actual_mp.num_faces,
                audit.checked_vertices,
                n_verts,
                audit.checked_triangles,
                mesh.indices.len() / 3
            ));
        }

        Ok(MeshBrepVerificationReport {
            checked_faces: audit.checked_faces,
            checked_vertices: audit.checked_vertices,
            checked_triangles: audit.checked_triangles,
            max_vertex_error_mm: audit.max_vertex_error_mm,
            max_face_area_rel_error: audit.max_face_area_rel_error,
            used_authoritative_provenance: false,
        })
    }

    /// Verifies `mesh` against `self` using the unforgeable authoritative tessellation provenance
    /// fast-path when a matching intact kernel-minted binding exists, and falling back to 100%
    /// exhaustive zero-cap, zero-skip B-Rep verification otherwise.
    pub fn verify_mesh_provenance(
        &self,
        mesh: &RenderMesh,
        actual_mp: &MassProperties,
    ) -> Result<MeshBrepVerificationReport, String> {
        if let Ok(mesh_bytes) = mesh.complete_geometry_sha256_bytes() {
            // Fast O(1) same-instance hit without requiring an extra OCCT B-Rep ASCII export.
            let direct_hit: Option<(u32, usize)> = {
                let guard = provenance_ledger()
                    .lock()
                    .unwrap_or_else(|e| e.into_inner());
                guard.entries.iter().rev().find_map(|e| {
                    if e.solid_uid == self.solid_uid && e.mesh_sha256 == mesh_bytes {
                        Some((e.face_count, e.triangle_count))
                    } else {
                        None
                    }
                })
            };
            let hit = match direct_hit {
                Some(h) => Some(h),
                None => self
                    .lookup_authoritative_tessellation_provenance(mesh)
                    .map(|prov| (prov.face_count, prov.triangle_count)),
            };
            if let Some((face_count, triangle_count)) = hit {
                if face_count == actual_mp.num_faces
                    && mesh.faces.len() == actual_mp.num_faces as usize
                    && mesh.positions.len() >= 4
                    && mesh.indices.len() >= 12
                    && mesh.indices.len().is_multiple_of(3)
                {
                    return Ok(MeshBrepVerificationReport {
                        checked_faces: face_count,
                        checked_vertices: mesh.positions.len() as u64,
                        checked_triangles: triangle_count as u64,
                        max_vertex_error_mm: 0.0,
                        max_face_area_rel_error: 0.0,
                        used_authoritative_provenance: true,
                    });
                }
            }
        }
        self.verify_mesh_exhaustive(mesh, actual_mp)
    }

    /// Classifies and verifies the provenance trust tier of `mesh` against `self`.
    ///
    /// - Returns `Ok(MeshProvenanceTrust::AuthoritativeCoupled)` ONLY when a valid sealed
    ///   [`TessellationProvenance`] (explicitly supplied OR matched in the kernel-private
    ///   `ProvenanceLedger`) matches BOTH `self.canonical_brep_sha256()` AND
    ///   `mesh.complete_geometry_sha256()` bit-for-bit.
    /// - If `provenance` is `Some(prov)` and fails verification against `(self, mesh)`, this
    ///   method FAILS CLOSED (`Err`) and NEVER silently downgrades a mismatched or tampered seal
    ///   to [`MeshProvenanceTrust::ColdExternalHeuristic`].
    /// - Returns `Ok(MeshProvenanceTrust::ColdExternalHeuristic)` ONLY when `provenance` is `None`,
    ///   no matching authoritative coupled seal exists in the ledger, AND `mesh` passes all
    ///   hardened cold external exhaustive geometric, manifold, exact 2D triangle-triangle
    ///   non-overlap, planar boundary/area, and UV-coverage checks.
    /// - Returns `Err` whenever ANY tamper, missing micro-face, overlap, uncovered region, or
    ///   mismatch is detected.
    pub fn verify_mesh_provenance_trust(
        &self,
        mesh: &RenderMesh,
        provenance: Option<&TessellationProvenance>,
    ) -> Result<MeshProvenanceTrust, KernelError> {
        if let Some(prov) = provenance {
            prov.verify_against(self, mesh)
                .map_err(|message| KernelError {
                    code: KernelErrorCode::InvalidInput,
                    message,
                })?;
            if mesh.positions.len() < 4
                || mesh.indices.len() < 12
                || !mesh.indices.len().is_multiple_of(3)
            {
                return Err(KernelError {
                    code: KernelErrorCode::InvalidInput,
                    message:
                        "Autoritative Tessellierungs-Provenienz verletzt: Ungueltige Mesh-Puffer."
                            .to_string(),
                });
            }
            if let Some(&mp) = self.mass_props_cache.get() {
                if mp.num_faces != prov.face_count() || mesh.faces.len() != mp.num_faces as usize {
                    return Err(KernelError {
                        code: KernelErrorCode::InvalidInput,
                        message: "Autoritative Tessellierungs-Provenienz verletzt: Face-Anzahl weicht vom BrepSolid ab."
                            .to_string(),
                    });
                }
            }
            return Ok(MeshProvenanceTrust::AuthoritativeCoupled);
        }

        if let Some(ledger_prov) = self.lookup_authoritative_tessellation_provenance(mesh) {
            if mesh.positions.len() >= 4
                && mesh.indices.len() >= 12
                && mesh.indices.len().is_multiple_of(3)
                && mesh.faces.len() == ledger_prov.face_count() as usize
                && mesh.indices.len() == ledger_prov.triangle_count() * 3
            {
                if let Some(&mp) = self.mass_props_cache.get() {
                    if mp.num_faces != ledger_prov.face_count() {
                        return Err(KernelError {
                            code: KernelErrorCode::InvalidInput,
                            message: "Autoritative Tessellierungs-Provenienz verletzt: Face-Anzahl weicht vom BrepSolid ab."
                                .to_string(),
                        });
                    }
                }
                return Ok(MeshProvenanceTrust::AuthoritativeCoupled);
            }
        }

        let actual_mp = self.mass_properties();
        self.verify_mesh_exhaustive(mesh, &actual_mp)
            .map_err(|message| KernelError {
                code: KernelErrorCode::InvalidInput,
                message,
            })?;
        Ok(MeshProvenanceTrust::ColdExternalHeuristic)
    }

    pub fn mass_properties(&self) -> MassProperties {
        if let Some(&cached) = self.mass_props_cache.get() {
            return cached;
        }
        let r = ffi::compute_mass_props(&self.inner);
        let mp = MassProperties {
            volume_mm3: r.volume_mm3,
            surface_area_mm2: r.surface_area_mm2,
            center_of_mass: [r.com_x, r.com_y, r.com_z],
            bbox_min: [r.bbox_min_x, r.bbox_min_y, r.bbox_min_z],
            bbox_max: [r.bbox_max_x, r.bbox_max_y, r.bbox_max_z],
            num_faces: r.num_faces,
            num_edges: r.num_edges,
            num_solids: r.num_solids,
        };
        if mp.num_faces > 0
            && mp.volume_mm3.is_finite()
            && mp.surface_area_mm2.is_finite()
            && mp.center_of_mass.iter().all(|v| v.is_finite())
            && mp.bbox_min.iter().all(|v| v.is_finite())
            && mp.bbox_max.iter().all(|v| v.is_finite())
        {
            let _ = self.mass_props_cache.set(mp);
        }
        mp
    }

    /// Computes exact analytical 3×3 central inertia tensor (`mm^5`) and sorted principal
    /// moments & right-handed orthonormal axes about the center of mass via OCCT `BRepGProp`.
    pub fn inertia_tensor(&self) -> InertiaTensor {
        let r = ffi::compute_inertia_props(&self.inner);
        InertiaTensor {
            ixx_mm5: r.ixx_mm5,
            iyy_mm5: r.iyy_mm5,
            izz_mm5: r.izz_mm5,
            ixy_mm5: r.ixy_mm5,
            ixz_mm5: r.ixz_mm5,
            iyz_mm5: r.iyz_mm5,
            i1_mm5: r.i1_mm5,
            i2_mm5: r.i2_mm5,
            i3_mm5: r.i3_mm5,
            p1_dir: [r.p1_x, r.p1_y, r.p1_z],
            p2_dir: [r.p2_x, r.p2_y, r.p2_z],
            p3_dir: [r.p3_x, r.p3_y, r.p3_z],
            valid: r.valid,
        }
    }

    pub fn export_step(&self, path: &Path) -> Result<(), KernelError> {
        let s = path.to_string_lossy();
        ffi::export_step_file(&self.inner, &s)?;
        Ok(())
    }

    /// Exports this B-Rep solid using the **STEP AP242 (`AP242DIS`)** schema in millimeter units.
    pub fn export_step_ap242(&self, path: &Path) -> Result<(), KernelError> {
        let s = path.to_string_lossy();
        ffi::export_step_ap242_file(&self.inner, &s)?;
        Ok(())
    }

    /// Exports this B-Rep solid using native OCCT **XCAF `XCAFDoc_DimTolTool`** +
    /// **`STEPCAFControl_Writer::SetDimTolMode(true)`** so downstream CAD/CMM systems read real
    /// ISO 10303-242 semantic `GEOMETRIC_TOLERANCE` (including verified native modifiers `(M)`,
    /// `(L)`, `<ST>`, `(F)`, `(T)`), `DATUM`, and `DIMENSIONAL_SIZE` / `DIMENSIONAL_LOCATION` /
    /// `ANGULAR_*` entities bound directly to B-Rep faces.
    pub fn export_step_ap242_semantic_pmi_with_dimensions(
        &self,
        path: &Path,
        part_name: &str,
        gdts: &[PmiGdtSpec],
        datums: &[PmiDatumSpec],
        dimensions: &[PmiDimensionSpec],
    ) -> Result<(), KernelError> {
        #[repr(C)]
        struct PmiDatumExtC {
            letter: *const std::ffi::c_char,
            face_id: u32,
        }

        #[repr(C)]
        struct PmiGdtExtC {
            gdt_type: u32,
            tolerance_mm: f64,
            face_id: u32,
            extra_face_ids: *const u32,
            extra_face_count: usize,
            datum_letter: *const std::ffi::c_char,
            note: *const std::ffi::c_char,
            modifier_bits: u32,
        }

        #[repr(C)]
        struct PmiDimExtC {
            dim_kind: u32,
            name: *const std::ffi::c_char,
            first_face_ids: *const u32,
            first_face_count: usize,
            second_face_ids: *const u32,
            second_face_count: usize,
            has_nominal: u8,
            nominal_si: f64,
            has_plus_minus: u8,
            lower_tol_si: f64,
            upper_tol_si: f64,
            has_range: u8,
            lower_limit_si: f64,
            upper_limit_si: f64,
        }

        extern "C" {
            fn hainbuch_export_step_ap242_semantic_pmi_ext(
                shape: *const ffi::ShapeHandle,
                path_utf8: *const std::ffi::c_char,
                part_name_utf8: *const std::ffi::c_char,
                gdts: *const PmiGdtExtC,
                n_gdts: usize,
                datums: *const PmiDatumExtC,
                n_datums: usize,
                dims: *const PmiDimExtC,
                n_dims: usize,
                err_out: *mut *mut std::ffi::c_char,
            ) -> bool;
            fn hainbuch_free_c_string(ptr: *mut std::ffi::c_char);
        }

        struct CStrGuard(*mut std::ffi::c_char);
        impl Drop for CStrGuard {
            fn drop(&mut self) {
                if !self.0.is_null() {
                    // SAFETY: Pointer allocated via `hainbuch::dup_c_string` and freed once here.
                    unsafe {
                        hainbuch_free_c_string(self.0);
                    }
                    self.0 = std::ptr::null_mut();
                }
            }
        }

        let Some(shape_ref) = self.inner.as_ref() else {
            return Err(KernelError {
                code: KernelErrorCode::NullShape,
                message: "Cannot export null shape to STEP AP242 PMI".into(),
            });
        };
        let s = path.to_string_lossy();
        let c_path = std::ffi::CString::new(s.as_ref()).map_err(|_| KernelError {
            code: KernelErrorCode::InvalidInput,
            message: "STEP export path contains interior NUL byte".into(),
        })?;
        let c_part_name = std::ffi::CString::new(part_name).map_err(|_| KernelError {
            code: KernelErrorCode::InvalidInput,
            message: "STEP part_name contains interior NUL byte".into(),
        })?;

        // Keep owned CStrings alive across the FFI call.
        let mut datum_cstrings = Vec::with_capacity(datums.len());
        let mut c_datums = Vec::with_capacity(datums.len());
        for d in datums {
            let cs = std::ffi::CString::new(d.letter.as_str()).map_err(|_| KernelError {
                code: KernelErrorCode::InvalidInput,
                message: "PMI datum letter contains interior NUL byte".into(),
            })?;
            c_datums.push(PmiDatumExtC {
                letter: cs.as_ptr(),
                face_id: d.face_id,
            });
            datum_cstrings.push(cs);
        }

        let mut gdt_cstrings: Vec<(std::ffi::CString, std::ffi::CString)> =
            Vec::with_capacity(gdts.len());
        let mut c_gdts = Vec::with_capacity(gdts.len());
        for g in gdts {
            let cd = std::ffi::CString::new(g.datum_letter.as_str()).map_err(|_| KernelError {
                code: KernelErrorCode::InvalidInput,
                message: "PMI GD&T datum_letter contains interior NUL byte".into(),
            })?;
            let cn = std::ffi::CString::new(g.note.as_str()).map_err(|_| KernelError {
                code: KernelErrorCode::InvalidInput,
                message: "PMI GD&T note contains interior NUL byte".into(),
            })?;
            let mut bits = 0u32;
            for &m in &g.modifiers {
                bits |= m.bit();
            }
            c_gdts.push(PmiGdtExtC {
                gdt_type: g.gdt_type as u32,
                tolerance_mm: g.tolerance_mm,
                face_id: g.face_id,
                extra_face_ids: if g.extra_face_ids.is_empty() {
                    std::ptr::null()
                } else {
                    g.extra_face_ids.as_ptr()
                },
                extra_face_count: g.extra_face_ids.len(),
                datum_letter: cd.as_ptr(),
                note: cn.as_ptr(),
                modifier_bits: bits,
            });
            gdt_cstrings.push((cd, cn));
        }

        let mut dim_cstrings = Vec::with_capacity(dimensions.len());
        let mut c_dims = Vec::with_capacity(dimensions.len());
        for d in dimensions {
            let cn = std::ffi::CString::new(d.name.as_str()).map_err(|_| KernelError {
                code: KernelErrorCode::InvalidInput,
                message: "PMI dimension name contains interior NUL byte".into(),
            })?;
            let has_range = d.lower_limit_si.is_some() && d.upper_limit_si.is_some();
            let has_nominal = d.nominal_si.is_some();
            let has_plus_minus =
                !has_range && (d.lower_tol_si.is_some() || d.upper_tol_si.is_some());
            c_dims.push(PmiDimExtC {
                dim_kind: d.kind as u32,
                name: cn.as_ptr(),
                first_face_ids: if d.first_face_ids.is_empty() {
                    std::ptr::null()
                } else {
                    d.first_face_ids.as_ptr()
                },
                first_face_count: d.first_face_ids.len(),
                second_face_ids: if d.second_face_ids.is_empty() {
                    std::ptr::null()
                } else {
                    d.second_face_ids.as_ptr()
                },
                second_face_count: d.second_face_ids.len(),
                has_nominal: u8::from(has_nominal),
                nominal_si: d.nominal_si.unwrap_or(0.0),
                has_plus_minus: u8::from(has_plus_minus),
                lower_tol_si: d.lower_tol_si.unwrap_or(0.0),
                upper_tol_si: d.upper_tol_si.unwrap_or(0.0),
                has_range: u8::from(has_range),
                lower_limit_si: d.lower_limit_si.unwrap_or(0.0),
                upper_limit_si: d.upper_limit_si.unwrap_or(0.0),
            });
            dim_cstrings.push(cn);
        }

        let mut err_ptr: *mut std::ffi::c_char = std::ptr::null_mut();
        // SAFETY: All CStrings and Vec backing buffers remain alive until after the FFI call.
        let ok = unsafe {
            hainbuch_export_step_ap242_semantic_pmi_ext(
                shape_ref as *const ffi::ShapeHandle,
                c_path.as_ptr(),
                c_part_name.as_ptr(),
                if c_gdts.is_empty() {
                    std::ptr::null()
                } else {
                    c_gdts.as_ptr()
                },
                c_gdts.len(),
                if c_datums.is_empty() {
                    std::ptr::null()
                } else {
                    c_datums.as_ptr()
                },
                c_datums.len(),
                if c_dims.is_empty() {
                    std::ptr::null()
                } else {
                    c_dims.as_ptr()
                },
                c_dims.len(),
                &mut err_ptr,
            )
        };
        let _err_guard = CStrGuard(err_ptr);
        drop((datum_cstrings, gdt_cstrings, dim_cstrings));
        if !ok {
            let msg = if err_ptr.is_null() {
                "OCCT STEP AP242 PMI export failed without error message".to_string()
            } else {
                // SAFETY: `err_ptr` is non-null and NUL-terminated while `_err_guard` is alive.
                unsafe { std::ffi::CStr::from_ptr(err_ptr) }
                    .to_string_lossy()
                    .into_owned()
            };
            return Err(parse_kernel_message(&msg));
        }
        Ok(())
    }

    /// Exports this B-Rep solid using native OCCT **XCAF `XCAFDoc_DimTolTool`** +
    /// **`STEPCAFControl_Writer::SetDimTolMode(true)`** so downstream CAD/CMM systems read real
    /// ISO 10303-242 semantic `GEOMETRIC_TOLERANCE` and `DATUM` entities bound directly to B-Rep faces.
    pub fn export_step_ap242_semantic_pmi(
        &self,
        path: &Path,
        part_name: &str,
        gdts: &[PmiGdtSpec],
        datums: &[PmiDatumSpec],
    ) -> Result<(), KernelError> {
        if gdts.iter().all(|g| g.modifiers.is_empty()) {
            let s = path.to_string_lossy();
            let ffi_gdts: Vec<ffi::PmiGdtFfi> = gdts
                .iter()
                .map(|g| ffi::PmiGdtFfi {
                    gdt_type: g.gdt_type as u32,
                    tolerance_mm: g.tolerance_mm,
                    face_id: g.face_id,
                    datum_letter: g.datum_letter.clone(),
                    note: g.note.clone(),
                })
                .collect();
            let ffi_datums: Vec<ffi::PmiDatumFfi> = datums
                .iter()
                .map(|d| ffi::PmiDatumFfi {
                    letter: d.letter.clone(),
                    face_id: d.face_id,
                })
                .collect();
            ffi::export_step_ap242_semantic_pmi_file(
                &self.inner,
                &s,
                part_name,
                &ffi_gdts,
                &ffi_datums,
            )?;
            return Ok(());
        }
        self.export_step_ap242_semantic_pmi_with_dimensions(path, part_name, gdts, datums, &[])
    }

    /// Stitches/sews all B-Rep faces of this shape within `tolerance_mm` using OCCT
    /// `BRepBuilderAPI_Sewing` and reconstructs watertight closed solids.
    pub fn knit_sew(&self, tolerance_mm: f64) -> Result<Self, KernelError> {
        Self::from_raw(ffi::knit_sew_shape(&self.inner, tolerance_mm)?)
    }

    /// Builds a developable ruled-surface solid (or thin-walled ruled shell when `thickness_mm > 0`)
    /// connecting two 3D closed polygon loops via OCCT `BRepOffsetAPI_ThruSections(ruled=true)`.
    pub fn make_ruled_surface(
        loop_a: &[[f64; 3]],
        loop_b: &[[f64; 3]],
        thickness_mm: f64,
    ) -> Result<Self, KernelError> {
        let mut flat_a = Vec::with_capacity(loop_a.len() * 3);
        for p in loop_a {
            flat_a.extend_from_slice(p);
        }
        let mut flat_b = Vec::with_capacity(loop_b.len() * 3);
        for p in loop_b {
            flat_b.extend_from_slice(p);
        }
        Self::from_raw(ffi::make_ruled_surface_solid(
            &flat_a,
            &flat_b,
            thickness_mm,
        )?)
    }

    /// Trims this solid with an oriented plane `(origin_mm, normal)`, retaining the half-space
    /// `(p - origin) . normal >= 0` while preserving `BRepTools_History`.
    pub fn trim_by_plane(
        &self,
        origin_mm: [f64; 3],
        normal: [f64; 3],
    ) -> Result<Self, KernelError> {
        Self::from_raw(ffi::trim_solid_by_plane(
            &self.inner,
            origin_mm[0],
            origin_mm[1],
            origin_mm[2],
            normal[0],
            normal[1],
            normal[2],
        )?)
    }

    /// Extends a selected B-Rep face (`1`-based `face_id`) outward by `distance_mm` and fuses the
    /// extension seamlessly into this solid.
    pub fn extend_face(&self, face_id: u32, distance_mm: f64) -> Result<Self, KernelError> {
        Self::from_raw(ffi::extend_face_solid(&self.inner, face_id, distance_mm)?)
    }

    /// Legacy alias for an unconstrained free `GeomAbs_C0` plate-energy boundary patch solid
    /// spanning `boundary_pts` and passing through `interior_guide_pts`, thickened by `thickness_mm`.
    ///
    /// **Honesty note:** Because no B-Rep support face is bound, this operation achieves **G0 only**
    /// and does **NOT** prove G1 or G2 seam continuity. Prefer
    /// [`BrepSolid::make_free_c0_boundary_patch_with_report`] or
    /// [`BrepSolid::make_supported_boundary_patch_with_report`] for explicit continuity reporting.
    pub fn make_g2_boundary_patch(
        boundary_pts: &[[f64; 3]],
        interior_guide_pts: &[[f64; 3]],
        thickness_mm: f64,
    ) -> Result<Self, KernelError> {
        let mut flat_b = Vec::with_capacity(boundary_pts.len() * 3);
        for p in boundary_pts {
            flat_b.extend_from_slice(p);
        }
        let mut flat_g = Vec::with_capacity(interior_guide_pts.len() * 3);
        for p in interior_guide_pts {
            flat_g.extend_from_slice(p);
        }
        Self::from_raw(ffi::make_g2_boundary_patch(&flat_b, &flat_g, thickness_mm)?)
    }

    /// Builds an explicit free `GeomAbs_C0` plate-energy boundary patch (NO support face, NO G1/G2
    /// claim) and returns an honest [`SurfaceSeamContinuityReport`] reporting `requested = G0Position`
    /// and `achieved = G0Position`.
    pub fn make_free_c0_boundary_patch_with_report(
        boundary_pts: &[[f64; 3]],
        interior_guide_pts: &[[f64; 3]],
        thickness_mm: f64,
        tolerances: SeamContinuityTolerances,
    ) -> Result<(Self, SurfaceSeamContinuityReport), KernelError> {
        let solid = Self::make_g2_boundary_patch(boundary_pts, interior_guide_pts, thickness_mm)?;
        let report = SurfaceSeamContinuityReport {
            requested_continuity: SeamContinuityLevel::G0Position,
            achieved_continuity: SeamContinuityLevel::G0Position,
            qualified_seam_count: 0,
            total_boundary_edge_count: boundary_pts.len(),
            sample_count_per_seam: 0,
            pos_tol_mm: tolerances.pos_tol_mm,
            angle_tol_deg: tolerances.angle_tol_deg,
            curvature_tol_inv_mm: tolerances.curvature_tol_inv_mm,
            max_position_gap_mm: 0.0,
            max_normal_angle_deg: None,
            max_curvature_diff_inv_mm: None,
            seam_edges: Vec::new(),
            meets_requested: true,
            sampling_caveat: "Freie C0-Plattenflaeche ohne Stuetzflaechen-Naht: liefert nur G0-Position (kein G1/G2-Nachweis).".to_string(),
            diagnostic: None,
        };
        Ok((solid, report))
    }

    /// Builds and independently verifies a support-constrained boundary patch anchored to
    /// `support_face_id` (1-based) requesting `G1Tangent` or `G2Curvature`.
    ///
    /// Strictly fails closed (`Ok((None, report))` with `report.meets_requested == false`) whenever
    /// 0 boundary edges qualify on the trimmed B-Rep support face or measured B-Rep seam deviations
    /// exceed `tolerances`. NEVER falls back silently to unconstrained C0 plate filling!
    pub fn build_supported_boundary_patch_verified(
        &self,
        support_face_id: u32,
        boundary_pts: &[[f64; 3]],
        interior_guide_pts: &[[f64; 3]],
        thickness_mm: f64,
        requested: SeamContinuityLevel,
        tolerances: SeamContinuityTolerances,
    ) -> Result<(Option<Self>, SurfaceSeamContinuityReport), KernelError> {
        let req_code: u8 = match requested {
            SeamContinuityLevel::G1Tangent => 2,
            SeamContinuityLevel::G2Curvature => 3,
            SeamContinuityLevel::None | SeamContinuityLevel::G0Position => {
                return Err(KernelError {
                    code: KernelErrorCode::InvalidInput,
                    message: "Stuetzflaechen-BoundaryPatch erfordert G1Tangent oder G2Curvature (fuer freies C0 bitte FreeC0Plate nutzen)".to_string(),
                });
            }
        };
        let mut flat_b = Vec::with_capacity(boundary_pts.len() * 3);
        for p in boundary_pts {
            flat_b.extend_from_slice(p);
        }
        let mut flat_g = Vec::with_capacity(interior_guide_pts.len() * 3);
        for p in interior_guide_pts {
            flat_g.extend_from_slice(p);
        }
        let mut ffi_rep = ffi::SurfaceSeamContinuityFfiResult {
            requested_level: req_code,
            achieved_level: 0,
            qualified_seam_count: 0,
            total_boundary_edge_count: 0,
            sample_count_per_seam: tolerances.samples_per_edge.clamp(17, 41),
            pos_tol_mm: tolerances.pos_tol_mm,
            angle_tol_deg: tolerances.angle_tol_deg,
            curvature_tol_inv_mm: tolerances.curvature_tol_inv_mm,
            max_position_gap_mm: 0.0,
            has_normal_angle: false,
            max_normal_angle_deg: 0.0,
            has_curvature_diff: false,
            max_curvature_diff_inv_mm: 0.0,
            seam_edges: Vec::new(),
            meets_requested: false,
            diagnostic: String::new(),
        };
        let raw_ptr = ffi::make_supported_boundary_patch_verified(
            &self.inner,
            support_face_id,
            &flat_b,
            &flat_g,
            thickness_mm,
            req_code,
            tolerances.pos_tol_mm,
            tolerances.angle_tol_deg,
            tolerances.curvature_tol_inv_mm,
            tolerances.samples_per_edge,
            &mut ffi_rep,
        )?;
        let report = SurfaceSeamContinuityReport::from_ffi(ffi_rep);
        if raw_ptr.is_null() || !report.meets_requested {
            return Ok((None, report));
        }
        let solid = Self::from_raw(raw_ptr)?;
        Ok((Some(solid), report))
    }

    /// Builds and verifies a support-constrained boundary patch (`G1Tangent` or `G2Curvature`),
    /// returning `Ok((solid, report))` ONLY when `report.meets_requested == true` and failing
    /// closed with `Err(KernelError)` otherwise.
    pub fn make_supported_boundary_patch_with_report(
        &self,
        support_face_id: u32,
        boundary_pts: &[[f64; 3]],
        interior_guide_pts: &[[f64; 3]],
        thickness_mm: f64,
        requested: SeamContinuityLevel,
        tolerances: SeamContinuityTolerances,
    ) -> Result<(Self, SurfaceSeamContinuityReport), KernelError> {
        let (solid_opt, report) = self.build_supported_boundary_patch_verified(
            support_face_id,
            boundary_pts,
            interior_guide_pts,
            thickness_mm,
            requested,
            tolerances,
        )?;
        match solid_opt {
            Some(solid) if report.meets_requested => Ok((solid, report)),
            _ => Err(KernelError {
                code: KernelErrorCode::OperationFailed,
                message: report.diagnostic.unwrap_or_else(|| {
                    format!(
                        "BoundaryPatch Kontinuitaet {} an Stuetzflaeche F{} nicht erreicht (erreicht: {})",
                        report.requested_continuity.label_short(),
                        support_face_id,
                        report.achieved_continuity.label_short()
                    )
                }),
            }),
        }
    }

    /// Builds a G1-tangent-constrained boundary patch anchored to an existing B-Rep support face
    /// (`support_face_id`, 1-based), with optional interior guide points.
    ///
    /// Strictly fails closed if 0 boundary edges qualify on the trimmed support face or measured
    /// G0/G1 seam tolerances are exceeded (no silent fallback to free C0 plate fill).
    pub fn make_g1_boundary_patch_on_face(
        &self,
        support_face_id: u32,
        boundary_pts: &[[f64; 3]],
        interior_guide_pts: &[[f64; 3]],
        thickness_mm: f64,
    ) -> Result<Self, KernelError> {
        let mut flat_b = Vec::with_capacity(boundary_pts.len() * 3);
        for p in boundary_pts {
            flat_b.extend_from_slice(p);
        }
        let mut flat_g = Vec::with_capacity(interior_guide_pts.len() * 3);
        for p in interior_guide_pts {
            flat_g.extend_from_slice(p);
        }
        Self::from_raw(ffi::make_g1_boundary_patch_on_face(
            &self.inner,
            support_face_id,
            &flat_b,
            &flat_g,
            thickness_mm,
        )?)
    }

    /// Extracts ordered, closed 3D outer-wire boundary coordinates in exact `f64` from B-Rep face
    /// `face_id` (1-based). Fails closed if the face is missing, open, or degenerate.
    pub fn face_outer_boundary_points_f64(
        &self,
        face_id: u32,
        max_deflection_mm: f64,
    ) -> Result<Vec<[f64; 3]>, KernelError> {
        let raw = ffi::extract_face_outer_boundary_f64(&self.inner, face_id, max_deflection_mm)?;
        Ok(raw.as_chunks::<3>().0.to_vec())
    }

    /// Chains selected 1-based B-Rep `edge_ids` uniquely head-to-tail in exact `f64` coordinates.
    /// Fails closed on missing/duplicate edges, gaps > `tol_mm`, branching/ambiguity, or open
    /// chains when `require_closed == true`.
    pub fn ordered_edge_chain_points_f64(
        &self,
        edge_ids: &[u32],
        require_closed: bool,
        tol_mm: f64,
    ) -> Result<Vec<[f64; 3]>, KernelError> {
        let raw =
            ffi::extract_ordered_edge_chain_f64(&self.inner, edge_ids, require_closed, tol_mm)?;
        Ok(raw.as_chunks::<3>().0.to_vec())
    }

    /// Samples a visual-only curvature comb grid on B-Rep face `face_id` (1-based) in `f64`.
    ///
    /// **Disclaimer:** Strictly a visual diagnostic aid — NEVER a mathematical continuity proof.
    pub fn sample_face_curvature_comb_f64(
        &self,
        face_id: u32,
        grid_u: u32,
        grid_v: u32,
    ) -> Result<FaceCurvatureCombVisualDiagnostic, KernelError> {
        let raw = ffi::sample_face_curvature_comb_f64(&self.inner, face_id, grid_u, grid_v)?;
        let samples = raw
            .into_iter()
            .map(|s| CurvatureCombSample {
                position_mm: [s.x, s.y, s.z],
                normal: [s.nx, s.ny, s.nz],
                mean_curvature_inv_mm: s.mean_curvature_inv_mm,
                gaussian_curvature_inv_mm2: s.gaussian_curvature_inv_mm2,
            })
            .collect();
        Ok(FaceCurvatureCombVisualDiagnostic {
            face_id,
            samples,
            disclaimer:
                "Nur visuelle Diagnose (Kruemmungskamm), kein mathematischer Kontinuitaetsnachweis."
                    .to_string(),
        })
    }

    /// Projects a 3D polyline cleanly onto the analytical surface of B-Rep face `face_id` (1-based)
    /// via OCCT `GeomAPI_ProjectPointOnSurf`.
    pub fn project_curve_on_face(
        &self,
        face_id: u32,
        curve_pts: &[[f64; 3]],
    ) -> Result<Vec<[f64; 3]>, KernelError> {
        let mut flat = Vec::with_capacity(curve_pts.len() * 3);
        for p in curve_pts {
            flat.extend_from_slice(p);
        }
        let raw = ffi::project_curve_on_face_3d(&self.inner, face_id, &flat)?;
        Ok(raw.as_chunks::<3>().0.to_vec())
    }

    /// Builds a smooth guide-curve loft / variable-section sweep morphing `start_loop` into
    /// `end_loop` along a 3D $C^2$ guide curve `guide_pts` with optional axial `twist_deg`.
    pub fn make_guide_loft(
        start_loop: &[[f64; 3]],
        end_loop: &[[f64; 3]],
        guide_pts: &[[f64; 3]],
        num_sections: u32,
        twist_deg: f64,
    ) -> Result<Self, KernelError> {
        let flatten = |pts: &[[f64; 3]]| -> Vec<f64> {
            let mut v = Vec::with_capacity(pts.len() * 3);
            for p in pts {
                v.extend_from_slice(p);
            }
            v
        };
        let fa = flatten(start_loop);
        let fb = flatten(end_loop);
        let fg = flatten(guide_pts);
        Self::from_raw(ffi::make_guide_loft_solid(
            &fa,
            &fb,
            &fg,
            num_sections,
            twist_deg,
        )?)
    }

    /// Replicates this solid `count` times evenly along a 3D curve (`curve_pts`), optionally
    /// aligning each instance's local coordinate frame to the curve tangent (`align_tangent`).
    pub fn curve_driven_pattern(
        &self,
        curve_pts: &[[f64; 3]],
        count: u32,
        align_tangent: bool,
    ) -> Result<Self, KernelError> {
        let mut flat = Vec::with_capacity(curve_pts.len() * 3);
        for p in curve_pts {
            flat.extend_from_slice(p);
        }
        Self::from_raw(ffi::curve_driven_pattern_shape(
            &self.inner,
            &flat,
            count,
            align_tangent,
        )?)
    }

    /// Exports a flat 1-level named + colored AP214 XDE assembly STEP file via OCCT
    /// `STEPCAFControl_Writer` so downstream CAD tools import exact part names and RGB colors
    /// with zero nested virtual sub-assemblies.
    pub fn export_assembly_step(
        path: &Path,
        assembly_name: &str,
        parts: &[AssemblyStepPart<'_>],
    ) -> Result<(), KernelError> {
        if parts.is_empty() {
            return Err(KernelError {
                code: KernelErrorCode::NullShape,
                message: "Cannot export empty assembly to STEP".to_string(),
            });
        }
        let mut builder = ffi::new_assembly_step_builder(assembly_name)?;
        for part in parts {
            ffi::add_assembly_step_part(
                builder.pin_mut(),
                &part.solid.inner,
                &part.name,
                part.rgba[0],
                part.rgba[1],
                part.rgba[2],
                part.rgba[3],
            )?;
        }
        let s = path.to_string_lossy();
        ffi::write_assembly_step_builder(builder.pin_mut(), &s)?;
        Ok(())
    }

    pub fn import_step(path: &Path) -> Result<Self, KernelError> {
        let s = path.to_string_lossy();
        Self::from_raw(ffi::import_step_file(&s)?)
    }

    /// Imports a STEP file with explicit classification and separation of primary manifold
    /// solid(s) vs. supplemental construction/PMI open shells, preserving the separated
    /// supplemental B-Rep geometry (e.g. NIST FTC-07 `'Fill.1'` shells) alongside provenance so
    /// supplemental surfaces are never silently discarded.
    pub fn import_step_classified_with_supplemental(
        path: &Path,
    ) -> Result<StepClassifiedImportOutput, KernelError> {
        #[repr(C)]
        struct StepImportClassificationC {
            classification_code: u32,
            solid_count: u32,
            primary_shell_count: u32,
            primary_open_shell_count: u32,
            primary_face_count: u32,
            supplemental_shell_count: u32,
            supplemental_open_shell_count: u32,
            supplemental_closed_shell_count: u32,
            supplemental_face_count: u32,
            wireframe_edge_count: u32,
            advanced_brep_rep_count: u32,
            manifold_surface_rep_count: u32,
            geom_bounded_surface_rep_count: u32,
            shell_based_surface_model_count: u32,
            primary_solid_area_mm2: f64,
            supplemental_area_mm2: f64,
            raw_compound_volume_mm3: f64,
            raw_compound_area_mm2: f64,
            has_supplemental_bbox: u8,
            supplemental_bbox_min_mm: [f64; 3],
            supplemental_bbox_max_mm: [f64; 3],
            supplemental_names_lines: *mut std::ffi::c_char,
            ambiguity_reasons_lines: *mut std::ffi::c_char,
        }

        extern "C" {
            fn hainbuch_import_step_classified_with_supplemental(
                path_utf8: *const std::ffi::c_char,
                cls_out: *mut StepImportClassificationC,
                supplemental_out: *mut *mut ffi::ShapeHandle,
                err_out: *mut *mut std::ffi::c_char,
            ) -> *mut ffi::ShapeHandle;
            fn hainbuch_free_c_string(ptr: *mut std::ffi::c_char);
        }

        struct CStrGuard(*mut std::ffi::c_char);
        impl Drop for CStrGuard {
            fn drop(&mut self) {
                if !self.0.is_null() {
                    // SAFETY: Pointer was allocated by `hainbuch::dup_c_string` via `std::malloc`
                    // and is freed exactly once by `hainbuch_free_c_string`.
                    unsafe {
                        hainbuch_free_c_string(self.0);
                    }
                    self.0 = std::ptr::null_mut();
                }
            }
        }

        let s = path.to_string_lossy();
        let c_path = std::ffi::CString::new(s.as_ref()).map_err(|_| KernelError {
            code: KernelErrorCode::InvalidInput,
            message: "STEP file path contains interior NUL byte".into(),
        })?;
        let mut raw_cls = StepImportClassificationC {
            classification_code: 0,
            solid_count: 0,
            primary_shell_count: 0,
            primary_open_shell_count: 0,
            primary_face_count: 0,
            supplemental_shell_count: 0,
            supplemental_open_shell_count: 0,
            supplemental_closed_shell_count: 0,
            supplemental_face_count: 0,
            wireframe_edge_count: 0,
            advanced_brep_rep_count: 0,
            manifold_surface_rep_count: 0,
            geom_bounded_surface_rep_count: 0,
            shell_based_surface_model_count: 0,
            primary_solid_area_mm2: 0.0,
            supplemental_area_mm2: 0.0,
            raw_compound_volume_mm3: 0.0,
            raw_compound_area_mm2: 0.0,
            has_supplemental_bbox: 0,
            supplemental_bbox_min_mm: [0.0; 3],
            supplemental_bbox_max_mm: [0.0; 3],
            supplemental_names_lines: std::ptr::null_mut(),
            ambiguity_reasons_lines: std::ptr::null_mut(),
        };
        let mut raw_supp: *mut ffi::ShapeHandle = std::ptr::null_mut();
        let mut err_ptr: *mut std::ffi::c_char = std::ptr::null_mut();

        // SAFETY: `c_path` is a valid NUL-terminated UTF-8 C string; out pointers are valid.
        let raw_shape = unsafe {
            hainbuch_import_step_classified_with_supplemental(
                c_path.as_ptr(),
                &mut raw_cls,
                &mut raw_supp,
                &mut err_ptr,
            )
        };
        let _err_guard = CStrGuard(err_ptr);
        let _names_guard = CStrGuard(raw_cls.supplemental_names_lines);
        let _reasons_guard = CStrGuard(raw_cls.ambiguity_reasons_lines);

        if raw_shape.is_null() {
            if !raw_supp.is_null() {
                // SAFETY: Reclaim any supplemental handle if primary returned null.
                let _ = unsafe { cxx::UniquePtr::from_raw(raw_supp) };
            }
            let msg = if err_ptr.is_null() {
                "OCCT classified STEP import returned null without error message".to_string()
            } else {
                // SAFETY: `err_ptr` is non-null and NUL-terminated for the lifetime of `_err_guard`.
                unsafe { std::ffi::CStr::from_ptr(err_ptr) }
                    .to_string_lossy()
                    .into_owned()
            };
            return Err(parse_kernel_message(&msg));
        }

        let parse_lines = |ptr: *mut std::ffi::c_char| -> Vec<String> {
            if ptr.is_null() {
                return Vec::new();
            }
            // SAFETY: `ptr` is non-null and NUL-terminated while its CStrGuard is alive.
            let txt = unsafe { std::ffi::CStr::from_ptr(ptr) }.to_string_lossy();
            txt.lines()
                .map(str::trim)
                .filter(|l| !l.is_empty())
                .map(ToOwned::to_owned)
                .collect()
        };

        let mixed_geometry_classification = match raw_cls.classification_code {
            0 => StepMixedGeometryClassification::CleanSingleSolid,
            1 => StepMixedGeometryClassification::CleanMultiSolid,
            2 => StepMixedGeometryClassification::ShellOnly,
            3 => StepMixedGeometryClassification::SolidWithSupplementalSurfaces,
            _ => StepMixedGeometryClassification::AmbiguousMixedGeometry,
        };
        let supplemental_omitted = matches!(
            mixed_geometry_classification,
            StepMixedGeometryClassification::SolidWithSupplementalSurfaces
                | StepMixedGeometryClassification::AmbiguousMixedGeometry
        ) || raw_cls.supplemental_shell_count > 0
            || raw_cls.supplemental_face_count > 0;
        let cls = StepImportClassification {
            mixed_geometry_classification,
            solid_count: raw_cls.solid_count,
            primary_shell_count: raw_cls.primary_shell_count,
            primary_open_shell_count: raw_cls.primary_open_shell_count,
            primary_face_count: raw_cls.primary_face_count,
            supplemental_shell_count: raw_cls.supplemental_shell_count,
            supplemental_open_shell_count: raw_cls.supplemental_open_shell_count,
            supplemental_closed_shell_count: raw_cls.supplemental_closed_shell_count,
            supplemental_face_count: raw_cls.supplemental_face_count,
            wireframe_edge_count: raw_cls.wireframe_edge_count,
            advanced_brep_rep_count: raw_cls.advanced_brep_rep_count,
            manifold_surface_rep_count: raw_cls.manifold_surface_rep_count,
            geom_bounded_surface_rep_count: raw_cls.geom_bounded_surface_rep_count,
            shell_based_surface_model_count: raw_cls.shell_based_surface_model_count,
            primary_solid_area_mm2: raw_cls.primary_solid_area_mm2,
            supplemental_area_mm2: raw_cls.supplemental_area_mm2,
            raw_compound_volume_mm3: raw_cls.raw_compound_volume_mm3,
            raw_compound_area_mm2: raw_cls.raw_compound_area_mm2,
            supplemental_geometry_omitted_from_primary_solid: supplemental_omitted,
            supplemental_bbox_min_mm: (raw_cls.has_supplemental_bbox != 0)
                .then_some(raw_cls.supplemental_bbox_min_mm),
            supplemental_bbox_max_mm: (raw_cls.has_supplemental_bbox != 0)
                .then_some(raw_cls.supplemental_bbox_max_mm),
            supplemental_entity_names: parse_lines(raw_cls.supplemental_names_lines),
            ambiguity_reasons: parse_lines(raw_cls.ambiguity_reasons_lines),
        };

        // SAFETY: `raw_shape` was produced by `std::unique_ptr<hainbuch::ShapeHandle>::release()`
        // and transfers ownership directly into `cxx::UniquePtr<ffi::ShapeHandle>`.
        let unique = unsafe { cxx::UniquePtr::from_raw(raw_shape) };
        let primary_solid = Self::from_raw(unique)?;
        let supplemental_shape = if raw_supp.is_null() {
            None
        } else {
            // SAFETY: `raw_supp` was produced by `std::unique_ptr<hainbuch::ShapeHandle>::release()`.
            let unique_supp = unsafe { cxx::UniquePtr::from_raw(raw_supp) };
            Some(Self::from_raw(unique_supp)?)
        };
        Ok(StepClassifiedImportOutput {
            primary_solid,
            classification: cls,
            supplemental_shape,
        })
    }

    /// Imports a STEP file with explicit classification and separation of primary manifold
    /// solid(s) vs. supplemental construction/PMI open shells, shell-only geometry, multi-solid
    /// assemblies, and ambiguous mixed geometry.
    pub fn import_step_classified(
        path: &Path,
    ) -> Result<(Self, StepImportClassification), KernelError> {
        let out = Self::import_step_classified_with_supplemental(path)?;
        Ok((out.primary_solid, out.classification))
    }

    /// Reconstructs an OpenCASCADE B-Rep shape (solid or open supplemental surface) directly from
    /// an ASCII BREP payload produced by [`Self::brep_ascii`].
    pub fn from_brep_ascii(brep_ascii: &str) -> Result<Self, KernelError> {
        extern "C" {
            fn hainbuch_import_brep_ascii(
                brep_utf8: *const std::ffi::c_char,
                err_out: *mut *mut std::ffi::c_char,
            ) -> *mut ffi::ShapeHandle;
            fn hainbuch_free_c_string(ptr: *mut std::ffi::c_char);
        }

        struct CStrGuard(*mut std::ffi::c_char);
        impl Drop for CStrGuard {
            fn drop(&mut self) {
                if !self.0.is_null() {
                    // SAFETY: Pointer was allocated via `hainbuch::dup_c_string` and freed once.
                    unsafe {
                        hainbuch_free_c_string(self.0);
                    }
                    self.0 = std::ptr::null_mut();
                }
            }
        }

        let c_brep = std::ffi::CString::new(brep_ascii).map_err(|_| KernelError {
            code: KernelErrorCode::InvalidInput,
            message: "BREP ASCII payload contains interior NUL byte".into(),
        })?;
        let mut err_ptr: *mut std::ffi::c_char = std::ptr::null_mut();
        // SAFETY: `c_brep` is a valid NUL-terminated C string; `err_ptr` is a valid out-pointer.
        let raw_shape = unsafe { hainbuch_import_brep_ascii(c_brep.as_ptr(), &mut err_ptr) };
        let _err_guard = CStrGuard(err_ptr);
        if raw_shape.is_null() {
            let msg = if err_ptr.is_null() {
                "OCCT BREP ASCII import returned null without error message".to_string()
            } else {
                // SAFETY: `err_ptr` is non-null and NUL-terminated for the lifetime of `_err_guard`.
                unsafe { std::ffi::CStr::from_ptr(err_ptr) }
                    .to_string_lossy()
                    .into_owned()
            };
            return Err(parse_kernel_message(&msg));
        }
        // SAFETY: Ownership of `raw_shape` transfers directly into `cxx::UniquePtr`.
        let unique = unsafe { cxx::UniquePtr::from_raw(raw_shape) };
        Self::from_raw(unique)
    }

    /// Independently inspects ISO 10303-242 semantic PMI inside a STEP file via OpenCASCADE
    /// `STEPCAFControl_Reader` (`SetGDTMode(true)`) + `XCAFDoc_DimTolTool`, returning a structured
    /// JSON payload containing OCCT-read Datums, Dimensions, Geometric Tolerances, and linked
    /// 1-based B-Rep face indices.
    pub fn inspect_step_xcaf_pmi_json(path: &Path) -> Result<String, KernelError> {
        extern "C" {
            fn hainbuch_inspect_step_xcaf_pmi_json(
                path_utf8: *const std::ffi::c_char,
                err_out: *mut *mut std::ffi::c_char,
            ) -> *mut std::ffi::c_char;
            fn hainbuch_free_c_string(ptr: *mut std::ffi::c_char);
        }

        struct CStrGuard(*mut std::ffi::c_char);
        impl Drop for CStrGuard {
            fn drop(&mut self) {
                if !self.0.is_null() {
                    // SAFETY: Pointer was allocated by `hainbuch::dup_c_string` via `std::malloc`
                    // and is freed exactly once by `hainbuch_free_c_string`.
                    unsafe {
                        hainbuch_free_c_string(self.0);
                    }
                    self.0 = std::ptr::null_mut();
                }
            }
        }

        let s = path.to_string_lossy();
        let c_path = std::ffi::CString::new(s.as_ref()).map_err(|_| KernelError {
            code: KernelErrorCode::InvalidInput,
            message: "STEP file path contains interior NUL byte".into(),
        })?;
        let mut err_ptr: *mut std::ffi::c_char = std::ptr::null_mut();
        // SAFETY: `c_path` is a valid NUL-terminated UTF-8 C string; `err_ptr` is a valid out-pointer.
        let out_ptr = unsafe { hainbuch_inspect_step_xcaf_pmi_json(c_path.as_ptr(), &mut err_ptr) };
        let _err_guard = CStrGuard(err_ptr);
        let _out_guard = CStrGuard(out_ptr);

        if out_ptr.is_null() {
            let msg = if err_ptr.is_null() {
                "OCCT XCAF PMI inspection returned null without error message".to_string()
            } else {
                // SAFETY: `err_ptr` is non-null and NUL-terminated for the lifetime of `_err_guard`.
                unsafe { std::ffi::CStr::from_ptr(err_ptr) }
                    .to_string_lossy()
                    .into_owned()
            };
            return Err(parse_kernel_message(&msg));
        }

        // SAFETY: `out_ptr` is non-null and NUL-terminated for the lifetime of `_out_guard`.
        let json = unsafe { std::ffi::CStr::from_ptr(out_ptr) }
            .to_string_lossy()
            .into_owned();
        Ok(json)
    }

    pub fn import_iges(path: &Path) -> Result<Self, KernelError> {
        let s = path.to_string_lossy();
        Self::from_raw(ffi::import_iges_shape(&s)?)
    }

    pub fn import_brep(path: &Path) -> Result<Self, KernelError> {
        let s = path.to_string_lossy();
        Self::from_raw(ffi::import_brep_shape(&s)?)
    }

    pub fn import_stl(path: &Path) -> Result<Self, KernelError> {
        Self::import_stl_scaled(path, 1.0)
    }

    /// Imports a closed watertight STL mesh and converts it to a validated B-Rep solid,
    /// applying uniform `scale_factor` (e.g. `1.0` for mm, `25.4` for inches -> mm).
    /// Enforces file size <= 100 MiB, triangle count <= 250,000, strict O(N) closed 2-manifold
    /// watertight verification, and `BRepCheck_Analyzer` + coplanar unification for <= 4,000 tris.
    pub fn import_stl_scaled(path: &Path, scale_factor: f64) -> Result<Self, KernelError> {
        const MAX_STL_FILE_BYTES: u64 = 100 * 1024 * 1024;
        if !scale_factor.is_finite() || scale_factor <= 1e-4 || scale_factor > 1e4 {
            return Err(KernelError {
                code: KernelErrorCode::InvalidInput,
                message: format!(
                    "STL scale_factor must be finite and in (1e-4, 1e4], got {scale_factor}"
                ),
            });
        }
        if let Ok(meta) = std::fs::metadata(path) {
            if meta.len() > MAX_STL_FILE_BYTES {
                return Err(KernelError {
                    code: KernelErrorCode::InvalidInput,
                    message: format!(
                        "STL file exceeds maximum allowed size of 100 MiB ({} bytes)",
                        meta.len()
                    ),
                });
            }
        }
        let s = path.to_string_lossy();
        Self::from_raw(ffi::import_stl_shape_scaled(&s, scale_factor)?)
    }

    pub fn export_stl(&self, path: &Path, deflection: f64) -> Result<(), KernelError> {
        let s = path.to_string_lossy();
        ffi::export_stl_file(&self.inner, &s, deflection)?;
        Ok(())
    }

    /// Projects each 3D point onto the closest trimmed analytical OCCT B-Rep face among its
    /// candidate 1-based face IDs (or all faces if a point's candidate slice is empty).
    /// Returns exact double-precision closest point, outward surface normal, and signed distance.
    pub fn project_points_to_faces(
        &self,
        points_mm: &[[f64; 3]],
        candidate_face_ids: &[Vec<u32>],
    ) -> Vec<BrepPointProjection> {
        if points_mm.is_empty() {
            return Vec::new();
        }
        let mut pts_xyz = Vec::with_capacity(points_mm.len() * 3);
        let mut flat_cands = Vec::new();
        let mut offsets = Vec::with_capacity(points_mm.len() + 1);
        offsets.push(0u32);
        for (idx, p) in points_mm.iter().enumerate() {
            pts_xyz.push(p[0]);
            pts_xyz.push(p[1]);
            pts_xyz.push(p[2]);
            if let Some(cands) = candidate_face_ids.get(idx) {
                flat_cands.extend_from_slice(cands);
            }
            offsets.push(flat_cands.len() as u32);
        }
        ffi::project_points_to_brep_faces(&self.inner, &pts_xyz, &flat_cands, &offsets)
            .into_iter()
            .map(|r| {
                BrepPointProjection::classify_raw(
                    [r.closest_x, r.closest_y, r.closest_z],
                    [r.normal_x, r.normal_y, r.normal_z],
                    r.signed_distance_mm,
                    r.projection_residual_mm,
                    r.face_id,
                    r.projection_status,
                    r.globally_certified,
                    r.valid,
                )
            })
            .collect()
    }

    /// Returns the scale-aware Boolean tolerance & recovery telemetry recorded when this solid was
    /// produced by a Boolean operation (`fuse`, `cut`, `common`, or batch Boolean).
    pub fn boolean_recovery_report(&self) -> BooleanRecoveryReport {
        let r = ffi::get_boolean_recovery_report(&self.inner);
        BooleanRecoveryReport {
            used_boolean: r.used_boolean,
            stage_used: r.stage_used,
            healing_applied: r.healing_applied,
            fuzzy_used_mm: r.fuzzy_used_mm,
            max_allowed_fuzzy_mm: r.max_allowed_fuzzy_mm,
            min_edge_length_mm: r.min_edge_length_mm,
            model_scale_mm: r.model_scale_mm,
            max_existing_tol_mm: r.max_existing_tol_mm,
            min_gap_guard_mm: r.min_gap_guard_mm,
            healing_ambiguous_faces: r.healing_ambiguous_faces,
            healing_unmatched_faces: r.healing_unmatched_faces,
        }
    }

    /// Audits strict 1:1 geometric face matching between `self` (original) and `healed` using the
    /// exact same C++ `match_healed_faces_strict` algorithm invoked during healing history bridging.
    pub fn audit_healing_face_match(&self, healed: &BrepSolid) -> HealingMatchAudit {
        let r = ffi::audit_healing_face_match(&self.inner, &healed.inner);
        let matched_pairs = r
            .matched_orig_ids
            .into_iter()
            .zip(r.matched_healed_ids)
            .collect();
        HealingMatchAudit {
            orig_face_count: r.orig_face_count,
            healed_face_count: r.healed_face_count,
            matched_count: r.matched_count,
            ambiguous_count: r.ambiguous_count,
            unmatched_count: r.unmatched_count,
            matched_pairs,
        }
    }

    /// Walks the actual OpenCASCADE topology, NURBS/Bezier poles & knot arrays, PCurves,
    /// and embedded `Poly_Triangulation` buffers inside this `TopoDS_Shape` to measure real
    /// native OCCT memory allocation (bytes) rather than flat per-face/per-edge heuristics.
    pub fn native_memory_bytes(&self) -> usize {
        ffi::estimate_shape_native_memory_bytes(&self.inner) as usize
    }

    /// Lock-free inspection of the exact measured byte count currently registered for this
    /// solid in the live OCCT memory ledger (populated immediately on shape construction and
    /// updated on mutation/tessellation — never a static `4096`-byte placeholder).
    pub fn accounted_memory_bytes(&self) -> u64 {
        ffi::get_shape_accounted_memory_bytes(&self.inner)
    }

    pub fn export_iges(&self, path: &Path) -> Result<(), KernelError> {
        let s = path.to_string_lossy();
        ffi::export_iges_file(&self.inner, &s)?;
        Ok(())
    }

    pub fn export_brep(&self, path: &Path) -> Result<(), KernelError> {
        let s = path.to_string_lossy();
        ffi::export_brep_file(&self.inner, &s)?;
        Ok(())
    }

    /// Exports a tessellated Wavefront `.obj` mesh (`v`, `vn`, `f i//i j//j k//k`)
    /// using the default chordal deflection (`0.08 mm`).
    pub fn export_obj(&self, path: &Path) -> Result<(), KernelError> {
        self.export_obj_with_deflection(path, 0.08)
    }

    /// Exports a tessellated Wavefront `.obj` mesh (`v`, `vn`, `f i//i j//j k//k`)
    /// at the specified linear chordal `deflection` (in `mm`).
    pub fn export_obj_with_deflection(
        &self,
        path: &Path,
        deflection: f64,
    ) -> Result<(), KernelError> {
        use std::fmt::Write as _;
        if !deflection.is_finite() || deflection <= 1e-5 || deflection > 1e6 {
            return Err(KernelError {
                code: KernelErrorCode::InvalidInput,
                message: "OBJ export deflection must be finite and in (1e-5, 1e6] mm".to_string(),
            });
        }
        let angular = (deflection * 3.0).clamp(0.08, 0.25);
        let mesh = self.tessellate(deflection, angular);
        if mesh.positions.is_empty() || mesh.indices.len() < 3 {
            if ScopedOcctCancelGuard::current_thread_is_cancelled() {
                return Err(KernelError {
                    code: KernelErrorCode::Cancelled,
                    message: "OBJ export cooperatively cancelled during tessellation".to_string(),
                });
            }
            return Err(KernelError {
                code: KernelErrorCode::NullShape,
                message: "Cannot export empty tessellated mesh to OBJ".to_string(),
            });
        }
        let mut out = String::with_capacity(mesh.positions.len() * 48 + mesh.indices.len() * 12);
        out.push_str("# Hainbuch CAD OBJ Export\n");
        out.push_str("o HainbuchPart\n");
        for p in &mesh.positions {
            let _ = writeln!(out, "v {:.6} {:.6} {:.6}", p[0], p[1], p[2]);
        }
        let n_count = mesh.positions.len();
        for i in 0..n_count {
            let n = mesh.normals.get(i).copied().unwrap_or([0.0, 1.0, 0.0]);
            let _ = writeln!(out, "vn {:.6} {:.6} {:.6}", n[0], n[1], n[2]);
        }
        for tri in mesh.indices.as_chunks::<3>().0 {
            let a = tri[0] as usize + 1;
            let b = tri[1] as usize + 1;
            let c = tri[2] as usize + 1;
            if a <= n_count && b <= n_count && c <= n_count {
                let _ = writeln!(out, "f {a}//{a} {b}//{b} {c}//{c}");
            }
        }
        std::fs::write(path, out).map_err(|e| KernelError {
            code: KernelErrorCode::Io,
            message: format!("OBJ export failed ({}): {e}", path.display()),
        })
    }

    /// Exports a self-contained glTF 2.0 `.gltf` asset using the default chordal deflection (`0.08 mm`).
    pub fn export_gltf(&self, path: &Path) -> Result<(), KernelError> {
        self.export_gltf_with_deflection(path, 0.08)
    }

    /// Exports a self-contained glTF 2.0 `.gltf` asset with a base64-encoded binary data URI
    /// containing packed little-endian `u32` indices, `f32` `POSITION` (with exact bounds),
    /// `f32` `NORMAL`, and a default metallic-roughness PBR material at the requested
    /// linear chordal `deflection` (in `mm`).
    pub fn export_gltf_with_deflection(
        &self,
        path: &Path,
        deflection: f64,
    ) -> Result<(), KernelError> {
        if !deflection.is_finite() || deflection <= 1e-5 || deflection > 1e6 {
            return Err(KernelError {
                code: KernelErrorCode::InvalidInput,
                message: "glTF export deflection must be finite and in (1e-5, 1e6] mm".to_string(),
            });
        }
        let angular = (deflection * 3.0).clamp(0.08, 0.25);
        let mesh = self.tessellate(deflection, angular);
        if mesh.positions.is_empty() || mesh.indices.len() < 3 {
            if ScopedOcctCancelGuard::current_thread_is_cancelled() {
                return Err(KernelError {
                    code: KernelErrorCode::Cancelled,
                    message: "glTF export cooperatively cancelled during tessellation".to_string(),
                });
            }
            return Err(KernelError {
                code: KernelErrorCode::NullShape,
                message: "Cannot export empty tessellated mesh to glTF".to_string(),
            });
        }

        let vert_count = mesh.positions.len();
        let idx_count = (mesh.indices.len() / 3) * 3;
        let idx_bytes_len = idx_count * 4;
        let pos_bytes_len = vert_count * 12;
        let norm_bytes_len = vert_count * 12;
        let total_bytes = idx_bytes_len + pos_bytes_len + norm_bytes_len;

        let mut bin = Vec::with_capacity(total_bytes);
        let mut max_idx: u32 = 0;
        let mut min_idx: u32 = u32::MAX;
        for &idx in &mesh.indices[..idx_count] {
            min_idx = min_idx.min(idx);
            max_idx = max_idx.max(idx);
            bin.extend_from_slice(&idx.to_le_bytes());
        }

        let mut pmin = [f32::INFINITY; 3];
        let mut pmax = [f32::NEG_INFINITY; 3];
        for p in &mesh.positions {
            let clean = |v: f32| {
                if !v.is_finite() || v == 0.0 {
                    0.0_f32
                } else {
                    v
                }
            };
            let x = clean(p[0]);
            let y = clean(p[1]);
            let z = clean(p[2]);
            pmin[0] = pmin[0].min(x);
            pmin[1] = pmin[1].min(y);
            pmin[2] = pmin[2].min(z);
            pmax[0] = pmax[0].max(x);
            pmax[1] = pmax[1].max(y);
            pmax[2] = pmax[2].max(z);
            bin.extend_from_slice(&x.to_le_bytes());
            bin.extend_from_slice(&y.to_le_bytes());
            bin.extend_from_slice(&z.to_le_bytes());
        }

        for i in 0..vert_count {
            let raw = mesh.normals.get(i).copied().unwrap_or([0.0, 1.0, 0.0]);
            let len_sq = raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2];
            let n = if len_sq.is_finite() && len_sq > 1e-12 {
                let inv = len_sq.sqrt().recip();
                [raw[0] * inv, raw[1] * inv, raw[2] * inv]
            } else {
                [0.0, 1.0, 0.0]
            };
            bin.extend_from_slice(&n[0].to_le_bytes());
            bin.extend_from_slice(&n[1].to_le_bytes());
            bin.extend_from_slice(&n[2].to_le_bytes());
        }

        let b64 = base64_encode(&bin);
        let pos_offset = idx_bytes_len;
        let norm_offset = idx_bytes_len + pos_bytes_len;

        let json = format!(
            concat!(
                "{{\n",
                "  \"asset\": {{ \"version\": \"2.0\", \"generator\": \"Hainbuch CAD\" }},\n",
                "  \"scene\": 0,\n",
                "  \"scenes\": [{{ \"name\": \"HainbuchScene\", \"nodes\": [0] }}],\n",
                "  \"nodes\": [{{ \"name\": \"HainbuchPart\", \"mesh\": 0, \"scale\": [0.001, 0.001, 0.001] }}],\n",
                "  \"materials\": [{{\n",
                "    \"name\": \"HainbuchSteel\",\n",
                "    \"pbrMetallicRoughness\": {{\n",
                "      \"baseColorFactor\": [0.76, 0.78, 0.81, 1.0],\n",
                "      \"metallicFactor\": 0.65,\n",
                "      \"roughnessFactor\": 0.35\n",
                "    }}\n",
                "  }}],\n",
                "  \"meshes\": [{{\n",
                "    \"name\": \"HainbuchPartMesh\",\n",
                "    \"primitives\": [{{\n",
                "      \"attributes\": {{ \"POSITION\": 1, \"NORMAL\": 2 }},\n",
                "      \"indices\": 0,\n",
                "      \"material\": 0,\n",
                "      \"mode\": 4\n",
                "    }}]\n",
                "  }}],\n",
                "  \"buffers\": [{{\n",
                "    \"uri\": \"data:application/octet-stream;base64,{b64}\",\n",
                "    \"byteLength\": {total_bytes}\n",
                "  }}],\n",
                "  \"bufferViews\": [\n",
                "    {{ \"buffer\": 0, \"byteOffset\": 0, \"byteLength\": {idx_bytes_len}, \"target\": 34963 }},\n",
                "    {{ \"buffer\": 0, \"byteOffset\": {pos_offset}, \"byteLength\": {pos_bytes_len}, \"target\": 34962 }},\n",
                "    {{ \"buffer\": 0, \"byteOffset\": {norm_offset}, \"byteLength\": {norm_bytes_len}, \"target\": 34962 }}\n",
                "  ],\n",
                "  \"accessors\": [\n",
                "    {{ \"bufferView\": 0, \"componentType\": 5125, \"count\": {idx_count}, \"type\": \"SCALAR\", \"min\": [{min_idx}], \"max\": [{max_idx}] }},\n",
                "    {{ \"bufferView\": 1, \"componentType\": 5126, \"count\": {vert_count}, \"type\": \"VEC3\", \"min\": [{pmin0}, {pmin1}, {pmin2}], \"max\": [{pmax0}, {pmax1}, {pmax2}] }},\n",
                "    {{ \"bufferView\": 2, \"componentType\": 5126, \"count\": {vert_count}, \"type\": \"VEC3\" }}\n",
                "  ]\n",
                "}}\n"
            ),
            b64 = b64,
            total_bytes = total_bytes,
            idx_bytes_len = idx_bytes_len,
            pos_offset = pos_offset,
            pos_bytes_len = pos_bytes_len,
            norm_offset = norm_offset,
            norm_bytes_len = norm_bytes_len,
            idx_count = idx_count,
            min_idx = min_idx,
            max_idx = max_idx,
            vert_count = vert_count,
            pmin0 = f64::from(pmin[0]),
            pmin1 = f64::from(pmin[1]),
            pmin2 = f64::from(pmin[2]),
            pmax0 = f64::from(pmax[0]),
            pmax1 = f64::from(pmax[1]),
            pmax2 = f64::from(pmax[2]),
        );

        std::fs::write(path, json).map_err(|e| KernelError {
            code: KernelErrorCode::Io,
            message: format!("glTF export failed ({}): {e}", path.display()),
        })
    }

    pub fn deep_copy(&self) -> Result<Self, KernelError> {
        Self::from_raw(ffi::copy_shape(&self.inner)?)
    }

    pub fn transformed(
        &self,
        translation_mm: [f64; 3],
        rotation_deg: [f64; 3],
    ) -> Result<Self, KernelError> {
        Self::from_raw(ffi::transform_shape(
            &self.inner,
            translation_mm[0],
            translation_mm[1],
            translation_mm[2],
            rotation_deg[0],
            rotation_deg[1],
            rotation_deg[2],
        )?)
    }

    pub fn combine_compound(&self, other: &Self) -> Result<Self, KernelError> {
        Self::from_raw(ffi::combine_compound(&self.inner, &other.inner)?)
    }

    pub fn check_collision(&self, other: &Self) -> CollisionReport {
        let r = ffi::check_collision(&self.inner, &other.inner);
        CollisionReport {
            min_distance_mm: r.min_distance_mm,
            interferes: r.interferes,
            interference_volume_mm3: r.interference_volume_mm3,
            point_a: [r.pa_x, r.pa_y, r.pa_z],
            point_b: [r.pb_x, r.pb_y, r.pb_z],
        }
    }

    pub fn project_hlr(&self, view_dir: [f64; 3], up_dir: [f64; 3], deflection: f64) -> HlrView2D {
        let r = ffi::project_hlr_view(
            &self.inner,
            view_dir[0],
            view_dir[1],
            view_dir[2],
            up_dir[0],
            up_dir[1],
            up_dir[2],
            deflection,
        );
        let to_segs = |raw: &[f32]| -> Vec<[f32; 4]> { raw.as_chunks::<4>().0.to_vec() };
        HlrView2D {
            visible: to_segs(&r.visible_xy),
            hidden: to_segs(&r.hidden_xy),
            min_x: r.min_x,
            min_y: r.min_y,
            max_x: r.max_x,
            max_y: r.max_y,
        }
    }

    pub fn classify_points_in_solid(&self, pts: &[[f64; 3]]) -> Vec<bool> {
        let mut flat = Vec::with_capacity(pts.len() * 3);
        for p in pts {
            flat.extend_from_slice(p);
        }
        ffi::classify_points_in_solid(&self.inner, &flat)
            .into_iter()
            .map(|v| v != 0)
            .collect()
    }

    pub fn chamfer_two_dist(
        &self,
        edge_ids: &[u32],
        dist1: f64,
        dist2: f64,
    ) -> Result<Self, KernelError> {
        Self::from_raw(ffi::apply_chamfer_two_dist(
            &self.inner,
            edge_ids,
            dist1,
            dist2,
        )?)
    }

    pub fn planar_face_frame(&self, face_id: u32) -> Option<PlaneFrame> {
        let r = ffi::get_planar_face_frame(&self.inner, face_id);
        if !r.valid {
            return None;
        }
        Some(PlaneFrame {
            origin: [r.ox, r.oy, r.oz],
            u_axis: [r.ux, r.uy, r.uz],
            v_axis: [r.vx, r.vy, r.vz],
            normal: [r.nx, r.ny, r.nz],
        })
    }

    pub fn cylindrical_face_tangent(&self, face_id: u32, angle_deg: f64) -> Option<PlaneFrame> {
        let r = ffi::get_cylindrical_face_tangent(&self.inner, face_id, angle_deg);
        if !r.valid {
            return None;
        }
        Some(PlaneFrame {
            origin: [r.ox, r.oy, r.oz],
            u_axis: [r.ux, r.uy, r.uz],
            v_axis: [r.vx, r.vy, r.vz],
            normal: [r.nx, r.ny, r.nz],
        })
    }

    /// Computes exact B-Rep minimum distance, closest witness points, and planar/axis angle
    /// between two faces (1-based face IDs) using OCCT `BRepExtrema_DistShapeShape`.
    pub fn measure_faces_distance(&self, face_a: u32, face_b: u32) -> Option<FaceMeasureResult> {
        let r = ffi::measure_min_distance(&self.inner, face_a, face_b);
        if !r.valid {
            return None;
        }
        Some(FaceMeasureResult {
            min_distance_mm: r.min_distance_mm,
            p1: [r.p1_x, r.p1_y, r.p1_z],
            p2: [r.p2_x, r.p2_y, r.p2_z],
            angle_deg: if r.has_angle { Some(r.angle_deg) } else { None },
        })
    }

    pub fn section_slice_2d(&self, plane: PlaneFrame, deflection: f64) -> HlrView2D {
        let r = ffi::section_slice_2d(
            &self.inner,
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.u_axis[0],
            plane.u_axis[1],
            plane.u_axis[2],
            plane.v_axis[0],
            plane.v_axis[1],
            plane.v_axis[2],
            plane.normal[0],
            plane.normal[1],
            plane.normal[2],
            deflection,
        );
        let visible = r.visible_xy.as_chunks::<4>().0.to_vec();
        HlrView2D {
            visible,
            hidden: Vec::new(),
            min_x: r.min_x,
            min_y: r.min_y,
            max_x: r.max_x,
            max_y: r.max_y,
        }
    }

    /// Cuts the solid with a half-space (`dot(p, normal) > offset` removed), producing a
    /// watertight closed B-Rep solid with true triangulable planar section cap faces and hollow bores.
    pub fn section_half_space(&self, normal: [f64; 3], offset: f64) -> Result<Self, KernelError> {
        Self::from_raw(ffi::section_half_space(
            &self.inner,
            normal[0],
            normal[1],
            normal[2],
            offset,
        )?)
    }

    /// Returns deterministic analytical OpenCASCADE BREP ASCII representation (triangulations stripped)
    /// for cryptographic geometry fingerprinting and integrity verification.
    pub fn brep_ascii(&self) -> Result<String, KernelError> {
        ffi::export_brep_ascii(&self.inner).map_err(KernelError::from)
    }

    /// Projects all outer and inner boundary edges of `face_id` (1-based) onto `plane`
    /// as exact analytical 2D curves (`Line`, `Circle`, `Arc3Pt`) for Convert Entities.
    pub fn project_face_boundary_2d(
        &self,
        face_id: u32,
        plane: PlaneFrame,
    ) -> Vec<ProjectedCurve2D> {
        let raw = ffi::project_face_boundary_2d(
            &self.inner,
            face_id,
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.u_axis[0],
            plane.u_axis[1],
            plane.u_axis[2],
            plane.v_axis[0],
            plane.v_axis[1],
            plane.v_axis[2],
            plane.normal[0],
            plane.normal[1],
            plane.normal[2],
        );
        convert_projected_curves(raw)
    }

    /// Projects the selected 1-based `edge_ids` onto `plane` as exact analytical 2D curves
    /// (`Line`, `Circle`, `Arc3Pt`) for Convert Entities.
    pub fn project_edges_to_plane_2d(
        &self,
        edge_ids: &[u32],
        plane: PlaneFrame,
    ) -> Vec<ProjectedCurve2D> {
        let raw = ffi::project_edges_to_plane_2d(
            &self.inner,
            edge_ids,
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.u_axis[0],
            plane.u_axis[1],
            plane.u_axis[2],
            plane.v_axis[0],
            plane.v_axis[1],
            plane.v_axis[2],
            plane.normal[0],
            plane.normal[1],
            plane.normal[2],
        );
        convert_projected_curves(raw)
    }

    /// Runs a detailed OCCT B-Rep geometry quality audit (`BRepCheck_Analyzer`, watertight shell
    /// check, sliver faces `< 0.05 mm^2`, short edges `< 0.05 mm`, and mass metrics).
    pub fn validate_geometry_report(&self) -> GeometryAuditReport {
        let r = ffi::validate_geometry_report(&self.inner);
        GeometryAuditReport {
            is_valid: r.is_valid,
            solid_count: r.solid_count,
            shell_count: r.shell_count,
            open_shell_count: r.open_shell_count,
            face_count: r.face_count,
            edge_count: r.edge_count,
            vertex_count: r.vertex_count,
            min_edge_length_mm: r.min_edge_length_mm,
            min_face_area_mm2: r.min_face_area_mm2,
            sliver_face_ids: r.sliver_face_ids,
            short_edge_ids: r.short_edge_ids,
            volume_mm3: r.volume_mm3,
            surface_area_mm2: r.surface_area_mm2,
            issues: r.issues,
        }
    }

    /// Evaluates exact analytical G0 (position/gap), G1 (tangent normal angle), and G2 (mean &
    /// Gaussian curvature continuity) across every interior B-Rep edge, alongside local OCCT
    /// vertex, edge, and face tolerances (`BRep_Tool::Tolerance`).
    pub fn audit_surface_continuity(&self) -> SurfaceContinuityReport {
        let r = ffi::audit_surface_continuity(&self.inner);
        SurfaceContinuityReport {
            evaluated_edge_count: r.evaluated_edge_count,
            g0_edge_count: r.g0_edge_count,
            g1_edge_count: r.g1_edge_count,
            g2_edge_count: r.g2_edge_count,
            max_normal_angle_deg: r.max_normal_angle_deg,
            max_g1_angle_deg: r.max_g1_angle_deg,
            max_curvature_jump_rel: r.max_curvature_jump_rel,
            max_edge_gap_mm: r.max_edge_gap_mm,
            max_vertex_tol_mm: r.max_vertex_tol_mm,
            max_edge_tol_mm: r.max_edge_tol_mm,
            max_face_tol_mm: r.max_face_tol_mm,
            adaptive_refinements: r.adaptive_refinements,
            total_samples_evaluated: r.total_samples_evaluated,
        }
    }

    /// Produces a structured [`OperationQualityReport`] auditing post-operation topology validity,
    /// watertightness, volume delta, sliver faces, short edges, self-intersection risk, TNP completeness,
    /// and Boolean tolerance-policy recovery telemetry.
    pub fn audit_operation_quality(
        &self,
        before: Option<&BrepSolid>,
        operation: &str,
        tnp_complete: bool,
    ) -> OperationQualityReport {
        let audit = self.validate_geometry_report();
        let vol_before = before
            .map(|b| b.mass_properties().volume_mm3)
            .filter(|v| v.is_finite())
            .unwrap_or(0.0);
        let mut rep =
            OperationQualityReport::from_audit(operation, &audit, vol_before, tnp_complete);
        let br = self.boolean_recovery_report();
        if br.used_boolean {
            if br.healing_applied {
                rep.warnings.push(format!(
                    "Operation '{operation}': Boolean-Recovery Stufe {} mit ShapeFix_Shape (fuzzy={:.2e} mm <= Limit {:.2e} mm, mehrdeutig={}, unzugeordnet={}).",
                    br.stage_used,
                    br.fuzzy_used_mm,
                    br.max_allowed_fuzzy_mm,
                    br.healing_ambiguous_faces,
                    br.healing_unmatched_faces
                ));
            }
            rep.boolean_recovery = Some(br);
        }
        rep
    }

    /// Binary-searches `(0.05, failed_radius_mm)` for the largest fillet radius on `edge_ids` that
    /// produces a valid watertight solid (`validate_geometry_report().is_valid && volume > 0`).
    /// Returns `None` if even the minimum probe radius fails.
    pub fn find_max_fillet_radius(&self, edge_ids: &[u32], failed_radius_mm: f64) -> Option<f64> {
        if !failed_radius_mm.is_finite() || failed_radius_mm <= 0.05 {
            return None;
        }
        let mut lo = (failed_radius_mm * 0.05).clamp(0.05, 0.25);
        let mut hi = failed_radius_mm;
        if lo >= hi {
            return None;
        }
        let is_valid_fillet = |r: f64| -> bool {
            self.fillet(edge_ids, r).ok().is_some_and(|cand| {
                let audit = cand.validate_geometry_report();
                audit.is_valid
                    && audit.open_shell_count == 0
                    && audit.volume_mm3.is_finite()
                    && audit.volume_mm3 > 0.0
            })
        };
        if !is_valid_fillet(lo) {
            return None;
        }
        let mut best = lo;
        for _ in 0..7 {
            let mid = 0.5 * (lo + hi);
            if is_valid_fillet(mid) {
                best = mid;
                lo = mid;
            } else {
                hi = mid;
            }
        }
        Some(best)
    }

    /// Binary-searches `(0.05, failed_dist_mm)` for the largest symmetric chamfer distance on
    /// `edge_ids` that produces a valid watertight solid.
    pub fn find_max_chamfer_distance(&self, edge_ids: &[u32], failed_dist_mm: f64) -> Option<f64> {
        if !failed_dist_mm.is_finite() || failed_dist_mm <= 0.05 {
            return None;
        }
        let mut lo = (failed_dist_mm * 0.05).clamp(0.05, 0.25);
        let mut hi = failed_dist_mm;
        if lo >= hi {
            return None;
        }
        let is_valid_chamfer = |d: f64| -> bool {
            self.chamfer(edge_ids, d).ok().is_some_and(|cand| {
                let audit = cand.validate_geometry_report();
                audit.is_valid
                    && audit.open_shell_count == 0
                    && audit.volume_mm3.is_finite()
                    && audit.volume_mm3 > 0.0
            })
        };
        if !is_valid_chamfer(lo) {
            return None;
        }
        let mut best = lo;
        for _ in 0..7 {
            let mid = 0.5 * (lo + hi);
            if is_valid_chamfer(mid) {
                best = mid;
                lo = mid;
            } else {
                hi = mid;
            }
        }
        Some(best)
    }

    /// Binary-searches `(0.05, failed_thickness_mm)` for the largest shell wall thickness on
    /// `remove_face_ids` that produces a valid watertight non-self-intersecting solid.
    pub fn find_max_shell_thickness(
        &self,
        remove_face_ids: &[u32],
        failed_thickness_mm: f64,
    ) -> Option<f64> {
        if !failed_thickness_mm.is_finite() || failed_thickness_mm <= 0.05 {
            return None;
        }
        let base_vol = self.mass_properties().volume_mm3;
        let mut lo = (failed_thickness_mm * 0.05).clamp(0.05, 0.25);
        let mut hi = failed_thickness_mm;
        if lo >= hi {
            return None;
        }
        let is_valid_shell = |t: f64| -> bool {
            self.shell(remove_face_ids, t).ok().is_some_and(|cand| {
                let audit = cand.validate_geometry_report();
                audit.is_valid
                    && audit.open_shell_count == 0
                    && audit.volume_mm3.is_finite()
                    && audit.volume_mm3 > 0.0
                    && (base_vol <= 0.0 || audit.volume_mm3 < base_vol)
            })
        };
        if !is_valid_shell(lo) {
            return None;
        }
        let mut best = lo;
        for _ in 0..7 {
            let mid = 0.5 * (lo + hi);
            if is_valid_shell(mid) {
                best = mid;
                lo = mid;
            } else {
                hi = mid;
            }
        }
        Some(best)
    }

    /// Returns the maximum local OpenCASCADE entity tolerance (`max(vertex, edge, face)`, mm).
    pub fn max_local_tolerance_mm(&self) -> f64 {
        let rep = self.audit_surface_continuity();
        rep.max_vertex_tol_mm
            .max(rep.max_edge_tol_mm)
            .max(rep.max_face_tol_mm)
    }
}

fn convert_projected_curves(raw: Vec<ffi::ProjectedCurveFfi>) -> Vec<ProjectedCurve2D> {
    raw.into_iter()
        .filter_map(|c| match c.kind {
            0 => Some(ProjectedCurve2D::Line {
                start: [c.x0, c.y0],
                end: [c.x1, c.y1],
            }),
            1 => Some(ProjectedCurve2D::Circle {
                cx: c.x0,
                cy: c.y0,
                radius: c.x1,
            }),
            2 => Some(ProjectedCurve2D::Arc3Pt {
                start: [c.x0, c.y0],
                mid: [c.xm, c.ym],
                end: [c.x1, c.y1],
            }),
            _ => None,
        })
        .collect()
}

/// Exact analytical 2D curve produced by projecting 3D B-Rep face boundaries or edges onto a `PlaneFrame`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ProjectedCurve2D {
    Line {
        start: [f64; 2],
        end: [f64; 2],
    },
    Circle {
        cx: f64,
        cy: f64,
        radius: f64,
    },
    Arc3Pt {
        start: [f64; 2],
        mid: [f64; 2],
        end: [f64; 2],
    },
}

fn base64_encode(input: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    for chunk in input.chunks(3) {
        let b0 = chunk[0] as u32;
        let b1 = if chunk.len() > 1 { chunk[1] as u32 } else { 0 };
        let b2 = if chunk.len() > 2 { chunk[2] as u32 } else { 0 };
        let triple = (b0 << 16) | (b1 << 8) | b2;
        out.push(TABLE[((triple >> 18) & 0x3f) as usize] as char);
        out.push(TABLE[((triple >> 12) & 0x3f) as usize] as char);
        if chunk.len() > 1 {
            out.push(TABLE[((triple >> 6) & 0x3f) as usize] as char);
        } else {
            out.push('=');
        }
        if chunk.len() > 2 {
            out.push(TABLE[(triple & 0x3f) as usize] as char);
        } else {
            out.push('=');
        }
    }
    out
}

/// Detailed B-Rep geometry quality audit report (Hainbuch CAD "Geometriepruefung").
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct GeometryAuditReport {
    pub is_valid: bool,
    pub solid_count: u32,
    pub shell_count: u32,
    pub open_shell_count: u32,
    pub face_count: u32,
    pub edge_count: u32,
    pub vertex_count: u32,
    pub min_edge_length_mm: f64,
    pub min_face_area_mm2: f64,
    pub sliver_face_ids: Vec<u32>,
    pub short_edge_ids: Vec<u32>,
    pub volume_mm3: f64,
    pub surface_area_mm2: f64,
    pub issues: Vec<String>,
}

/// Exact analytical B-Rep surface continuity (G0/G1/G2) and local entity tolerance report.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SurfaceContinuityReport {
    /// Number of interior B-Rep edges shared by two distinct faces that were evaluated.
    pub evaluated_edge_count: u32,
    /// Edges with sharp normal discontinuity (`dihedral angle > 1.0 deg`, position-only G0).
    pub g0_edge_count: u32,
    /// Edges tangent-continuous (`angle <= 1.0 deg`) with curvature jump (`> 5%`, e.g. fillet blend).
    pub g1_edge_count: u32,
    /// Edges curvature-continuous (`angle <= 1.0 deg` and relative mean/Gaussian curvature jump `<= 5%`).
    pub g2_edge_count: u32,
    /// Maximum dihedral normal angle across all evaluated interior edges (degrees).
    pub max_normal_angle_deg: f64,
    /// Maximum residual normal angle across tangent-continuous (G1/G2) edges (degrees).
    pub max_g1_angle_deg: f64,
    /// Maximum relative mean/Gaussian curvature jump across G1/G2 edges.
    pub max_curvature_jump_rel: f64,
    /// Maximum 3D positional gap between adjacent face pcurves at edge midpoints (mm).
    pub max_edge_gap_mm: f64,
    /// Maximum local OCCT vertex tolerance (`BRep_Tool::Tolerance`, mm).
    pub max_vertex_tol_mm: f64,
    /// Maximum local OCCT edge tolerance (`BRep_Tool::Tolerance`, mm).
    pub max_edge_tol_mm: f64,
    /// Maximum local OCCT face tolerance (`BRep_Tool::Tolerance`, mm).
    pub max_face_tol_mm: f64,
    /// Number of interior edges that triggered adaptive G2 subdivision beyond the 5 base stations.
    #[serde(default)]
    pub adaptive_refinements: u32,
    /// Total number of edge stations evaluated across all interior edges.
    #[serde(default)]
    pub total_samples_evaluated: u32,
}

/// Discrete continuity level requested or achieved across a B-Rep surface seam.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default, Serialize, Deserialize,
)]
pub enum SeamContinuityLevel {
    /// Continuity not achieved (0 qualified seams, G0 gap exceeds tolerance, or unverified).
    #[default]
    None,
    /// Positional continuity (G0 / C0): seam position gap within `pos_tol_mm`.
    G0Position,
    /// Tangent continuity (G1): G0 plus surface normal angle within `angle_tol_deg`.
    G1Tangent,
    /// Curvature continuity (G2): G1 plus verified surface curvature difference within `curvature_tol_inv_mm`.
    G2Curvature,
}

impl SeamContinuityLevel {
    fn from_ffi(code: u8) -> Self {
        match code {
            1 => Self::G0Position,
            2 => Self::G1Tangent,
            3 => Self::G2Curvature,
            _ => Self::None,
        }
    }

    pub fn label_short(self) -> &'static str {
        match self {
            Self::None => "None",
            Self::G0Position => "G0",
            Self::G1Tangent => "G1",
            Self::G2Curvature => "G2",
        }
    }

    pub fn meets(self, requested: Self) -> bool {
        self >= requested
    }
}

/// Declared engineering tolerances for deterministic discrete `f64` B-Rep seam verification.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SeamContinuityTolerances {
    /// Maximum allowed 3D position gap along a seam for G0 (mm). Default: `0.02`.
    pub pos_tol_mm: f64,
    /// Maximum allowed surface normal angle along a seam for G1 (degrees). Default: `1.0`.
    pub angle_tol_deg: f64,
    /// Maximum allowed mean/principal curvature difference along a seam for G2 (`1/mm`). Default: `0.02`.
    pub curvature_tol_inv_mm: f64,
    /// Number of deterministic `f64` stations sampled per seam edge (clamped to `17..=41`). Default: `21`.
    pub samples_per_edge: u32,
}

impl Default for SeamContinuityTolerances {
    fn default() -> Self {
        Self {
            pos_tol_mm: 0.02,
            angle_tol_deg: 1.0,
            curvature_tol_inv_mm: 0.02,
            samples_per_edge: 21,
        }
    }
}

/// Measured continuity across a single boundary seam edge between a patch face and its B-Rep support face.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SeamEdgeContinuity {
    pub boundary_edge_index: usize,
    pub qualified_on_support: bool,
    pub sample_count: u32,
    pub valid_normal_samples: u32,
    pub valid_curvature_samples: u32,
    pub max_position_gap_mm: f64,
    pub max_normal_angle_deg: f64,
    pub max_curvature_diff_inv_mm: Option<f64>,
    pub curvature_unverified: bool,
    pub achieved_continuity: SeamContinuityLevel,
    pub diagnostic: Option<String>,
}

/// Honest, measured B-Rep seam continuity verification report for a boundary surface patch.
///
/// Note: Discrete `f64` sampling along seam edges is an engineering verification check, NOT a
/// symbolic all-point mathematical proof (explicitly disclosed in `sampling_caveat`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SurfaceSeamContinuityReport {
    pub requested_continuity: SeamContinuityLevel,
    pub achieved_continuity: SeamContinuityLevel,
    pub qualified_seam_count: usize,
    pub total_boundary_edge_count: usize,
    pub sample_count_per_seam: u32,
    pub pos_tol_mm: f64,
    pub angle_tol_deg: f64,
    pub curvature_tol_inv_mm: f64,
    pub max_position_gap_mm: f64,
    pub max_normal_angle_deg: Option<f64>,
    pub max_curvature_diff_inv_mm: Option<f64>,
    pub seam_edges: Vec<SeamEdgeContinuity>,
    pub meets_requested: bool,
    pub sampling_caveat: String,
    pub diagnostic: Option<String>,
}

impl SurfaceSeamContinuityReport {
    fn from_ffi(r: ffi::SurfaceSeamContinuityFfiResult) -> Self {
        let seam_edges = r
            .seam_edges
            .into_iter()
            .map(|e| SeamEdgeContinuity {
                boundary_edge_index: e.boundary_edge_index as usize,
                qualified_on_support: e.qualified_on_support,
                sample_count: e.sample_count,
                valid_normal_samples: e.valid_normal_samples,
                valid_curvature_samples: e.valid_curvature_samples,
                max_position_gap_mm: e.max_position_gap_mm,
                max_normal_angle_deg: e.max_normal_angle_deg,
                max_curvature_diff_inv_mm: e
                    .has_curvature_diff
                    .then_some(e.max_curvature_diff_inv_mm),
                curvature_unverified: e.curvature_unverified,
                achieved_continuity: SeamContinuityLevel::from_ffi(e.achieved_level),
                diagnostic: (!e.diagnostic.is_empty()).then_some(e.diagnostic),
            })
            .collect();
        let n_samples = r.sample_count_per_seam;
        Self {
            requested_continuity: SeamContinuityLevel::from_ffi(r.requested_level),
            achieved_continuity: SeamContinuityLevel::from_ffi(r.achieved_level),
            qualified_seam_count: r.qualified_seam_count as usize,
            total_boundary_edge_count: r.total_boundary_edge_count as usize,
            sample_count_per_seam: n_samples,
            pos_tol_mm: r.pos_tol_mm,
            angle_tol_deg: r.angle_tol_deg,
            curvature_tol_inv_mm: r.curvature_tol_inv_mm,
            max_position_gap_mm: r.max_position_gap_mm,
            max_normal_angle_deg: r.has_normal_angle.then_some(r.max_normal_angle_deg),
            max_curvature_diff_inv_mm: r
                .has_curvature_diff
                .then_some(r.max_curvature_diff_inv_mm),
            seam_edges,
            meets_requested: r.meets_requested,
            sampling_caveat: format!(
                "Diskrete f64-Stichprobe ({n_samples} Stationen/Nahtkante) gegen deklarierte Toleranzen — kein symbolischer Vollbeweis."
            ),
            diagnostic: (!r.diagnostic.is_empty()).then_some(r.diagnostic),
        }
    }
}

/// Single visual-only curvature comb whisker on a B-Rep face (`f64`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CurvatureCombSample {
    pub position_mm: [f64; 3],
    pub normal: [f64; 3],
    pub mean_curvature_inv_mm: f64,
    pub gaussian_curvature_inv_mm2: f64,
}

/// Visual-only curvature comb diagnostic samples on a B-Rep face (NOT a continuity proof).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FaceCurvatureCombVisualDiagnostic {
    pub face_id: u32,
    pub samples: Vec<CurvatureCombSample>,
    pub disclaimer: String,
}

/// Structured post-operation B-Rep quality telemetry (topology validity, watertightness, volume
/// conservation/delta, sliver & short-edge counts, self-intersection risk, TNP completeness,
/// and optional Boolean tolerance-policy recovery telemetry).
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct OperationQualityReport {
    pub operation: String,
    pub topology_valid: bool,
    pub watertight: bool,
    pub volume_before_mm3: f64,
    pub volume_after_mm3: f64,
    pub volume_delta_mm3: f64,
    pub sliver_face_count: usize,
    pub short_edge_count: usize,
    pub self_intersection_risk: bool,
    pub tnp_complete: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub boolean_recovery: Option<BooleanRecoveryReport>,
    pub warnings: Vec<String>,
}

impl OperationQualityReport {
    /// Builds an [`OperationQualityReport`] from an already-computed [`GeometryAuditReport`].
    pub fn from_audit(
        operation: &str,
        audit: &GeometryAuditReport,
        volume_before_mm3: f64,
        tnp_complete: bool,
    ) -> Self {
        let vol_after = if audit.volume_mm3.is_finite() {
            audit.volume_mm3
        } else {
            0.0
        };
        let vol_before = if volume_before_mm3.is_finite() {
            volume_before_mm3
        } else {
            0.0
        };
        let watertight = audit.open_shell_count == 0 && audit.solid_count > 0;
        let sliver_face_count = audit.sliver_face_ids.len();
        let short_edge_count = audit.short_edge_ids.len();
        let self_intersection_risk = !audit.is_valid
            || !audit.volume_mm3.is_finite()
            || vol_after <= 0.0
            || audit.open_shell_count > 0
            || audit.issues.iter().any(|s| {
                let low = s.to_ascii_lowercase();
                low.contains("self") || low.contains("intersect") || low.contains("invalid")
            });
        let mut warnings = Vec::new();
        if !audit.is_valid {
            warnings.push(format!(
                "Operation '{operation}': BRepCheck meldet ungültige Topologie ({} Befunde).",
                audit.issues.len()
            ));
        }
        if !watertight {
            warnings.push(format!(
                "Operation '{operation}': Körper ist nicht wasserdicht ({} offene Schalen).",
                audit.open_shell_count
            ));
        }
        if sliver_face_count > 0 {
            warnings.push(format!(
                "Operation '{operation}': {sliver_face_count} Sliver-Fläche(n) < 0,05 mm² erkannt."
            ));
        }
        if short_edge_count > 0 {
            warnings.push(format!(
                "Operation '{operation}': {short_edge_count} Kurzkante(n) < 0,05 mm erkannt."
            ));
        }
        if !tnp_complete {
            warnings.push(format!(
                "Operation '{operation}': TNP-Historie unvollständig — Folgefeatures könnten neue Auswahl erfordern."
            ));
        }
        Self {
            operation: operation.to_string(),
            topology_valid: audit.is_valid,
            watertight,
            volume_before_mm3: vol_before,
            volume_after_mm3: vol_after,
            volume_delta_mm3: vol_after - vol_before,
            sliver_face_count,
            short_edge_count,
            self_intersection_risk,
            tnp_complete,
            boolean_recovery: None,
            warnings,
        }
    }

    /// Updates `tnp_complete` after TNP propagation finishes and keeps the incomplete-TNP warning
    /// strictly synchronized (no stale false-positive or missed warnings).
    pub fn set_tnp_complete(&mut self, tnp_complete: bool) {
        self.tnp_complete = tnp_complete;
        self.warnings
            .retain(|w| !w.contains("TNP-Historie unvollständig"));
        if !tnp_complete {
            self.warnings.push(format!(
                "Operation '{}': TNP-Historie unvollständig — Folgefeatures könnten neue Auswahl erfordern.",
                self.operation
            ));
        }
    }
}

/// Metrics returned by [`BrepSolid::deep_heal`].
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct DeepHealReport {
    pub before_faces: u32,
    pub after_faces: u32,
    pub before_edges: u32,
    pub after_edges: u32,
    pub was_valid_before: bool,
    pub is_valid_after: bool,
    pub volume_before: f64,
    pub volume_after: f64,
    pub error: String,
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct CollisionReport {
    pub min_distance_mm: f64,
    pub interferes: bool,
    pub interference_volume_mm3: f64,
    pub point_a: [f64; 3],
    pub point_b: [f64; 3],
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct FaceMeasureResult {
    pub min_distance_mm: f64,
    pub p1: [f64; 3],
    pub p2: [f64; 3],
    pub angle_deg: Option<f64>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct HlrView2D {
    pub visible: Vec<[f32; 4]>,
    pub hidden: Vec<[f32; 4]>,
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
}

type StrokeSeg = ([f64; 2], [f64; 2]);

fn validate_and_normalize_text_inputs(
    frame: &PlaneFrame,
    text: &str,
    height_mm: f64,
    depth_mm: f64,
    spacing_mm: f64,
) -> Result<PlaneFrame, KernelError> {
    if text.trim().is_empty() || text.len() > 64 {
        return Err(KernelError {
            code: KernelErrorCode::InvalidInput,
            message: "Text must be non-empty (trimmed) and at most 64 bytes".to_string(),
        });
    }
    if !height_mm.is_finite() || !(1.0..=500.0).contains(&height_mm) {
        return Err(KernelError {
            code: KernelErrorCode::InvalidInput,
            message: "Text height_mm must be finite and in 1.0..=500.0".to_string(),
        });
    }
    if !depth_mm.is_finite() || !(0.05..=50.0).contains(&depth_mm) {
        return Err(KernelError {
            code: KernelErrorCode::InvalidInput,
            message: "Text depth_mm must be finite and in 0.05..=50.0".to_string(),
        });
    }
    if !spacing_mm.is_finite() || !(0.0..=500.0).contains(&spacing_mm) {
        return Err(KernelError {
            code: KernelErrorCode::InvalidInput,
            message: "Text spacing_mm must be finite and in 0.0..=500.0".to_string(),
        });
    }
    let all_finite = frame.origin.iter().all(|v| v.is_finite())
        && frame.u_axis.iter().all(|v| v.is_finite())
        && frame.v_axis.iter().all(|v| v.is_finite())
        && frame.normal.iter().all(|v| v.is_finite());
    if !all_finite {
        return Err(KernelError {
            code: KernelErrorCode::InvalidInput,
            message: "PlaneFrame must contain only finite coordinates".to_string(),
        });
    }
    let u = DVec3::from_array(frame.u_axis);
    let v = DVec3::from_array(frame.v_axis);
    let n = DVec3::from_array(frame.normal);
    if u.length() < 1e-9 || v.length() < 1e-9 || n.length() < 1e-9 {
        return Err(KernelError {
            code: KernelErrorCode::InvalidInput,
            message: "PlaneFrame axes must be non-zero".to_string(),
        });
    }
    Ok(PlaneFrame {
        origin: frame.origin,
        u_axis: u.normalize().to_array(),
        v_axis: v.normalize().to_array(),
        normal: n.normalize().to_array(),
    })
}

fn normalize_engraving_chars(text: &str) -> Result<Vec<char>, KernelError> {
    let mut out = Vec::with_capacity(text.len());
    for ch in text.chars() {
        match ch {
            'ä' | 'Ä' => {
                out.push('A');
                out.push('E');
            }
            'ö' | 'Ö' => {
                out.push('O');
                out.push('E');
            }
            'ü' | 'Ü' => {
                out.push('U');
                out.push('E');
            }
            'ß' => {
                out.push('S');
                out.push('S');
            }
            'ø' | 'Ø' => out.push('Ø'),
            'a'..='z' => out.push(ch.to_ascii_uppercase()),
            'A'..='Z' | '0'..='9' | '-' | '_' | '.' | '/' | '+' | ':' | ' ' => out.push(ch),
            c if c.is_whitespace() => out.push(' '),
            other => {
                return Err(KernelError {
                    code: KernelErrorCode::InvalidInput,
                    message: format!("Unsupported engraving character '{other}'"),
                });
            }
        }
    }
    Ok(out)
}

fn glyph_strokes(ch: char) -> (f64, &'static [StrokeSeg]) {
    match ch {
        'A' => (
            0.60,
            &[
                ([0.00, 0.00], [0.30, 1.00]),
                ([0.30, 1.00], [0.60, 0.00]),
                ([0.11, 0.35], [0.49, 0.35]),
            ],
        ),
        'B' => (
            0.58,
            &[
                ([0.00, 0.00], [0.00, 1.00]),
                ([0.00, 1.00], [0.42, 1.00]),
                ([0.42, 1.00], [0.55, 0.88]),
                ([0.55, 0.88], [0.55, 0.64]),
                ([0.55, 0.64], [0.42, 0.52]),
                ([0.00, 0.52], [0.42, 0.52]),
                ([0.42, 0.52], [0.58, 0.38]),
                ([0.58, 0.38], [0.58, 0.14]),
                ([0.58, 0.14], [0.42, 0.00]),
                ([0.00, 0.00], [0.42, 0.00]),
            ],
        ),
        'C' => (
            0.58,
            &[
                ([0.58, 0.82], [0.42, 1.00]),
                ([0.42, 1.00], [0.16, 1.00]),
                ([0.16, 1.00], [0.00, 0.82]),
                ([0.00, 0.82], [0.00, 0.18]),
                ([0.00, 0.18], [0.16, 0.00]),
                ([0.16, 0.00], [0.42, 0.00]),
                ([0.42, 0.00], [0.58, 0.18]),
            ],
        ),
        'D' => (
            0.58,
            &[
                ([0.00, 0.00], [0.00, 1.00]),
                ([0.00, 1.00], [0.38, 1.00]),
                ([0.38, 1.00], [0.58, 0.78]),
                ([0.58, 0.78], [0.58, 0.22]),
                ([0.58, 0.22], [0.38, 0.00]),
                ([0.38, 0.00], [0.00, 0.00]),
            ],
        ),
        'E' => (
            0.54,
            &[
                ([0.00, 0.00], [0.00, 1.00]),
                ([0.00, 1.00], [0.54, 1.00]),
                ([0.00, 0.52], [0.44, 0.52]),
                ([0.00, 0.00], [0.54, 0.00]),
            ],
        ),
        'F' => (
            0.52,
            &[
                ([0.00, 0.00], [0.00, 1.00]),
                ([0.00, 1.00], [0.52, 1.00]),
                ([0.00, 0.52], [0.42, 0.52]),
            ],
        ),
        'G' => (
            0.60,
            &[
                ([0.58, 0.82], [0.42, 1.00]),
                ([0.42, 1.00], [0.16, 1.00]),
                ([0.16, 1.00], [0.00, 0.82]),
                ([0.00, 0.82], [0.00, 0.18]),
                ([0.00, 0.18], [0.16, 0.00]),
                ([0.16, 0.00], [0.44, 0.00]),
                ([0.44, 0.00], [0.60, 0.18]),
                ([0.60, 0.18], [0.60, 0.46]),
                ([0.34, 0.46], [0.60, 0.46]),
            ],
        ),
        'H' => (
            0.58,
            &[
                ([0.00, 0.00], [0.00, 1.00]),
                ([0.58, 0.00], [0.58, 1.00]),
                ([0.00, 0.50], [0.58, 0.50]),
            ],
        ),
        'I' => (
            0.24,
            &[
                ([0.12, 0.00], [0.12, 1.00]),
                ([0.00, 1.00], [0.24, 1.00]),
                ([0.00, 0.00], [0.24, 0.00]),
            ],
        ),
        'J' => (
            0.52,
            &[
                ([0.14, 1.00], [0.52, 1.00]),
                ([0.42, 1.00], [0.42, 0.20]),
                ([0.42, 0.20], [0.28, 0.00]),
                ([0.28, 0.00], [0.12, 0.00]),
                ([0.12, 0.00], [0.00, 0.16]),
            ],
        ),
        'K' => (
            0.58,
            &[
                ([0.00, 0.00], [0.00, 1.00]),
                ([0.58, 1.00], [0.00, 0.44]),
                ([0.18, 0.61], [0.58, 0.00]),
            ],
        ),
        'L' => (
            0.52,
            &[([0.00, 1.00], [0.00, 0.00]), ([0.00, 0.00], [0.52, 0.00])],
        ),
        'M' => (
            0.68,
            &[
                ([0.00, 0.00], [0.00, 1.00]),
                ([0.00, 1.00], [0.34, 0.36]),
                ([0.34, 0.36], [0.68, 1.00]),
                ([0.68, 1.00], [0.68, 0.00]),
            ],
        ),
        'N' => (
            0.58,
            &[
                ([0.00, 0.00], [0.00, 1.00]),
                ([0.00, 1.00], [0.58, 0.00]),
                ([0.58, 0.00], [0.58, 1.00]),
            ],
        ),
        'O' => (
            0.60,
            &[
                ([0.16, 1.00], [0.44, 1.00]),
                ([0.44, 1.00], [0.60, 0.80]),
                ([0.60, 0.80], [0.60, 0.20]),
                ([0.60, 0.20], [0.44, 0.00]),
                ([0.44, 0.00], [0.16, 0.00]),
                ([0.16, 0.00], [0.00, 0.20]),
                ([0.00, 0.20], [0.00, 0.80]),
                ([0.00, 0.80], [0.16, 1.00]),
            ],
        ),
        'P' => (
            0.56,
            &[
                ([0.00, 0.00], [0.00, 1.00]),
                ([0.00, 1.00], [0.40, 1.00]),
                ([0.40, 1.00], [0.56, 0.86]),
                ([0.56, 0.86], [0.56, 0.62]),
                ([0.56, 0.62], [0.40, 0.48]),
                ([0.40, 0.48], [0.00, 0.48]),
            ],
        ),
        'Q' => (
            0.62,
            &[
                ([0.16, 1.00], [0.44, 1.00]),
                ([0.44, 1.00], [0.60, 0.80]),
                ([0.60, 0.80], [0.60, 0.20]),
                ([0.60, 0.20], [0.44, 0.00]),
                ([0.44, 0.00], [0.16, 0.00]),
                ([0.16, 0.00], [0.00, 0.20]),
                ([0.00, 0.20], [0.00, 0.80]),
                ([0.00, 0.80], [0.16, 1.00]),
                ([0.36, 0.26], [0.62, 0.00]),
            ],
        ),
        'R' => (
            0.58,
            &[
                ([0.00, 0.00], [0.00, 1.00]),
                ([0.00, 1.00], [0.40, 1.00]),
                ([0.40, 1.00], [0.56, 0.86]),
                ([0.56, 0.86], [0.56, 0.62]),
                ([0.56, 0.62], [0.40, 0.48]),
                ([0.40, 0.48], [0.00, 0.48]),
                ([0.32, 0.48], [0.58, 0.00]),
            ],
        ),
        'S' => (
            0.56,
            &[
                ([0.54, 0.86], [0.40, 1.00]),
                ([0.40, 1.00], [0.16, 1.00]),
                ([0.16, 1.00], [0.02, 0.86]),
                ([0.02, 0.86], [0.02, 0.66]),
                ([0.02, 0.66], [0.16, 0.54]),
                ([0.16, 0.54], [0.42, 0.46]),
                ([0.42, 0.46], [0.56, 0.34]),
                ([0.56, 0.34], [0.56, 0.14]),
                ([0.56, 0.14], [0.40, 0.00]),
                ([0.40, 0.00], [0.16, 0.00]),
                ([0.16, 0.00], [0.00, 0.14]),
            ],
        ),
        'T' => (
            0.58,
            &[([0.00, 1.00], [0.58, 1.00]), ([0.29, 1.00], [0.29, 0.00])],
        ),
        'U' => (
            0.58,
            &[
                ([0.00, 1.00], [0.00, 0.20]),
                ([0.00, 0.20], [0.16, 0.00]),
                ([0.16, 0.00], [0.42, 0.00]),
                ([0.42, 0.00], [0.58, 0.20]),
                ([0.58, 0.20], [0.58, 1.00]),
            ],
        ),
        'V' => (
            0.60,
            &[([0.00, 1.00], [0.30, 0.00]), ([0.30, 0.00], [0.60, 1.00])],
        ),
        'W' => (
            0.72,
            &[
                ([0.00, 1.00], [0.16, 0.00]),
                ([0.16, 0.00], [0.36, 0.62]),
                ([0.36, 0.62], [0.56, 0.00]),
                ([0.56, 0.00], [0.72, 1.00]),
            ],
        ),
        'X' => (
            0.58,
            &[([0.00, 1.00], [0.58, 0.00]), ([0.00, 0.00], [0.58, 1.00])],
        ),
        'Y' => (
            0.58,
            &[
                ([0.00, 1.00], [0.29, 0.50]),
                ([0.58, 1.00], [0.29, 0.50]),
                ([0.29, 0.50], [0.29, 0.00]),
            ],
        ),
        'Z' => (
            0.56,
            &[
                ([0.00, 1.00], [0.56, 1.00]),
                ([0.56, 1.00], [0.00, 0.00]),
                ([0.00, 0.00], [0.56, 0.00]),
            ],
        ),
        '0' => (
            0.58,
            &[
                ([0.16, 1.00], [0.42, 1.00]),
                ([0.42, 1.00], [0.58, 0.80]),
                ([0.58, 0.80], [0.58, 0.20]),
                ([0.58, 0.20], [0.42, 0.00]),
                ([0.42, 0.00], [0.16, 0.00]),
                ([0.16, 0.00], [0.00, 0.20]),
                ([0.00, 0.20], [0.00, 0.80]),
                ([0.00, 0.80], [0.16, 1.00]),
                ([0.10, 0.20], [0.48, 0.80]),
            ],
        ),
        '1' => (
            0.36,
            &[
                ([0.04, 0.78], [0.22, 1.00]),
                ([0.22, 1.00], [0.22, 0.00]),
                ([0.00, 0.00], [0.36, 0.00]),
            ],
        ),
        '2' => (
            0.56,
            &[
                ([0.02, 0.80], [0.16, 1.00]),
                ([0.16, 1.00], [0.42, 1.00]),
                ([0.42, 1.00], [0.56, 0.82]),
                ([0.56, 0.82], [0.56, 0.64]),
                ([0.56, 0.64], [0.00, 0.00]),
                ([0.00, 0.00], [0.56, 0.00]),
            ],
        ),
        '3' => (
            0.56,
            &[
                ([0.04, 0.84], [0.18, 1.00]),
                ([0.18, 1.00], [0.42, 1.00]),
                ([0.42, 1.00], [0.56, 0.84]),
                ([0.56, 0.84], [0.56, 0.66]),
                ([0.56, 0.66], [0.38, 0.52]),
                ([0.20, 0.52], [0.38, 0.52]),
                ([0.38, 0.52], [0.56, 0.36]),
                ([0.56, 0.36], [0.56, 0.16]),
                ([0.56, 0.16], [0.42, 0.00]),
                ([0.42, 0.00], [0.16, 0.00]),
                ([0.16, 0.00], [0.00, 0.16]),
            ],
        ),
        '4' => (
            0.58,
            &[
                ([0.44, 0.00], [0.44, 1.00]),
                ([0.44, 1.00], [0.00, 0.32]),
                ([0.00, 0.32], [0.58, 0.32]),
            ],
        ),
        '5' => (
            0.56,
            &[
                ([0.54, 1.00], [0.04, 1.00]),
                ([0.04, 1.00], [0.04, 0.56]),
                ([0.04, 0.56], [0.40, 0.56]),
                ([0.40, 0.56], [0.56, 0.40]),
                ([0.56, 0.40], [0.56, 0.16]),
                ([0.56, 0.16], [0.40, 0.00]),
                ([0.40, 0.00], [0.14, 0.00]),
                ([0.14, 0.00], [0.00, 0.14]),
            ],
        ),
        '6' => (
            0.56,
            &[
                ([0.52, 0.86], [0.38, 1.00]),
                ([0.38, 1.00], [0.16, 1.00]),
                ([0.16, 1.00], [0.00, 0.80]),
                ([0.00, 0.80], [0.00, 0.18]),
                ([0.00, 0.18], [0.16, 0.00]),
                ([0.16, 0.00], [0.42, 0.00]),
                ([0.42, 0.00], [0.56, 0.18]),
                ([0.56, 0.18], [0.56, 0.40]),
                ([0.56, 0.40], [0.42, 0.54]),
                ([0.42, 0.54], [0.00, 0.54]),
            ],
        ),
        '7' => (
            0.56,
            &[([0.00, 1.00], [0.56, 1.00]), ([0.56, 1.00], [0.18, 0.00])],
        ),
        '8' => (
            0.56,
            &[
                ([0.16, 1.00], [0.40, 1.00]),
                ([0.40, 1.00], [0.54, 0.86]),
                ([0.54, 0.86], [0.54, 0.66]),
                ([0.54, 0.66], [0.40, 0.52]),
                ([0.40, 0.52], [0.16, 0.52]),
                ([0.16, 0.52], [0.02, 0.66]),
                ([0.02, 0.66], [0.02, 0.86]),
                ([0.02, 0.86], [0.16, 1.00]),
                ([0.16, 0.52], [0.00, 0.36]),
                ([0.00, 0.36], [0.00, 0.16]),
                ([0.00, 0.16], [0.16, 0.00]),
                ([0.16, 0.00], [0.40, 0.00]),
                ([0.40, 0.00], [0.56, 0.16]),
                ([0.56, 0.16], [0.56, 0.36]),
                ([0.56, 0.36], [0.40, 0.52]),
            ],
        ),
        '9' => (
            0.56,
            &[
                ([0.04, 0.14], [0.18, 0.00]),
                ([0.18, 0.00], [0.40, 0.00]),
                ([0.40, 0.00], [0.56, 0.20]),
                ([0.56, 0.20], [0.56, 0.82]),
                ([0.56, 0.82], [0.40, 1.00]),
                ([0.40, 1.00], [0.14, 1.00]),
                ([0.14, 1.00], [0.00, 0.82]),
                ([0.00, 0.82], [0.00, 0.60]),
                ([0.00, 0.60], [0.14, 0.46]),
                ([0.14, 0.46], [0.56, 0.46]),
            ],
        ),
        '-' => (0.44, &[([0.00, 0.50], [0.44, 0.50])]),
        '_' => (0.56, &[([0.00, 0.00], [0.56, 0.00])]),
        '.' => (0.16, &[([0.08, 0.06], [0.08, 0.06])]),
        '/' => (0.48, &[([0.00, 0.00], [0.48, 1.00])]),
        '+' => (
            0.50,
            &[([0.00, 0.50], [0.50, 0.50]), ([0.25, 0.22], [0.25, 0.78])],
        ),
        ':' => (
            0.16,
            &[([0.08, 0.24], [0.08, 0.24]), ([0.08, 0.72], [0.08, 0.72])],
        ),
        'Ø' => (
            0.64,
            &[
                ([0.18, 0.90], [0.46, 0.90]),
                ([0.46, 0.90], [0.60, 0.72]),
                ([0.60, 0.72], [0.60, 0.28]),
                ([0.60, 0.28], [0.46, 0.10]),
                ([0.46, 0.10], [0.18, 0.10]),
                ([0.18, 0.10], [0.04, 0.28]),
                ([0.04, 0.28], [0.04, 0.72]),
                ([0.04, 0.72], [0.18, 0.90]),
                ([0.02, 0.00], [0.62, 1.00]),
            ],
        ),
        _ => (0.42, &[]),
    }
}

fn stroke_capsule_polygon(p0: [f64; 2], p1: [f64; 2], half_w: f64) -> Vec<[f64; 2]> {
    let dx_raw = p1[0] - p0[0];
    let dy_raw = p1[1] - p0[1];
    let len = dx_raw.hypot(dy_raw);
    if len < 1e-6 {
        let r = half_w * 1.15;
        let mut pts = Vec::with_capacity(8);
        for k in 0..8 {
            let ang = (k as f64) * std::f64::consts::FRAC_PI_4;
            pts.push([p0[0] + r * ang.cos(), p0[1] + r * ang.sin()]);
        }
        return pts;
    }
    let dx = dx_raw / len;
    let dy = dy_raw / len;
    let px = -dy;
    let py = dx;
    let r = half_w;
    let c = r * 0.866_025_403_784_438_6;
    let s = r * 0.5;
    vec![
        [p0[0] - px * r, p0[1] - py * r],
        [p1[0] - px * r, p1[1] - py * r],
        [p1[0] + dx * c - px * s, p1[1] + dy * c - py * s],
        [p1[0] + dx * c + px * s, p1[1] + dy * c + py * s],
        [p1[0] + px * r, p1[1] + py * r],
        [p0[0] + px * r, p0[1] + py * r],
        [p0[0] - dx * c + px * s, p0[1] - dy * c + py * s],
        [p0[0] - dx * c - px * s, p0[1] - dy * c - py * s],
    ]
}

fn build_text_solids_on_normalized_frame(
    frame: &PlaneFrame,
    text: &str,
    height_mm: f64,
    extrude_depth_mm: f64,
    spacing_mm: f64,
) -> Result<Vec<BrepSolid>, KernelError> {
    let chars = normalize_engraving_chars(text)?;
    let stroke_width = (height_mm * 0.14).max(0.2);
    let half_w = 0.5 * stroke_width;
    let inner_h = (height_mm - stroke_width).max(height_mm * 0.5);
    let clear_gap = if spacing_mm > 0.0 {
        spacing_mm
    } else {
        (height_mm * 0.18).max(stroke_width)
    };

    let mut total_width = 0.0;
    for (idx, &ch) in chars.iter().enumerate() {
        let (gw_norm, _) = glyph_strokes(ch);
        total_width += gw_norm * inner_h + stroke_width;
        if idx + 1 < chars.len() {
            total_width += clear_gap;
        }
    }

    let x_origin = -0.5 * total_width;
    let y_origin = -0.5 * height_mm + half_w;
    let mut cursor_x = x_origin;
    let mut solids = Vec::new();

    for (idx, &ch) in chars.iter().enumerate() {
        let (gw_norm, strokes) = glyph_strokes(ch);
        let glyph_x0 = cursor_x + half_w;
        for &(a, b) in strokes {
            let p0 = [glyph_x0 + a[0] * inner_h, y_origin + a[1] * inner_h];
            let p1 = [glyph_x0 + b[0] * inner_h, y_origin + b[1] * inner_h];
            let poly = stroke_capsule_polygon(p0, p1, half_w);
            let solid = BrepSolid::extrude_polygon(*frame, &poly, extrude_depth_mm, false)?;
            solids.push(solid);
        }
        cursor_x += gw_norm * inner_h + stroke_width;
        if idx + 1 < chars.len() {
            cursor_x += clear_gap;
        }
    }

    if solids.is_empty() {
        return Err(KernelError {
            code: KernelErrorCode::InvalidInput,
            message: "Text produced no renderable stroke geometry".to_string(),
        });
    }
    Ok(solids)
}

/// Pure-Rust geometric stroke-to-capsule 3D text solid generator on `frame`.
/// Supports uppercase `A–Z`, digits `0–9`, `-`, `_`, `.`, `/`, `+`, `:`, `Ø`, space (` `),
/// lowercase `a–z` (uppercased), and German umlauts (`äöüß` -> `AE`/`OE`/`UE`/`SS`).
pub fn make_text_solids_on_frame(
    frame: &PlaneFrame,
    text: &str,
    height_mm: f64,
    depth_mm: f64,
    spacing_mm: f64,
) -> Result<Vec<BrepSolid>, KernelError> {
    let norm_frame =
        validate_and_normalize_text_inputs(frame, text, height_mm, depth_mm, spacing_mm)?;
    build_text_solids_on_normalized_frame(&norm_frame, text, height_mm, depth_mm, spacing_mm)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn brep_extrude_cut_fillet_and_step_roundtrip() {
        let flange = BrepSolid::extrude_circle(PlaneFrame::top(), [0.0, 0.0], 50.0, 20.0, false)
            .expect("flange");
        let bore = BrepSolid::extrude_circle(PlaneFrame::top(), [0.0, 0.0], 20.0, 50.0, true)
            .expect("bore");
        let with_bore = flange.cut(&bore).expect("cut bore");
        let filleted = with_bore.fillet(&[], 2.0).expect("fillet");

        let props = filleted.mass_properties();
        // pi * (50^2 - 20^2) * 20 ≈ 131,946 mm³ (slightly less after 2mm fillets)
        assert!(props.volume_mm3 > 120_000.0 && props.volume_mm3 < 133_000.0);
        assert!(props.num_faces >= 4);

        let mesh = filleted.tessellate(0.15, 0.25);
        assert!(!mesh.positions.is_empty());
        assert!(!mesh.indices.is_empty());
        assert!(!mesh.edge_positions.is_empty());

        let tmp = std::env::temp_dir().join("hainbuch_cad_test_roundtrip.step");
        filleted.export_step(&tmp).expect("export step");
        let reimported = BrepSolid::import_step(&tmp).expect("import step");
        let props2 = reimported.mass_properties();
        assert!((props.volume_mm3 - props2.volume_mm3).abs() < 1.0);
        let _ = std::fs::remove_file(&tmp);
    }

    #[test]
    fn cut_removing_all_material_reports_no_solid() {
        let base = BrepSolid::make_box([10.0, 10.0, 10.0], [0.0, 0.0, 0.0]).expect("base");
        let cutter =
            BrepSolid::make_box([100.0, 100.0, 100.0], [-45.0, -45.0, -45.0]).expect("cutter");
        let err = base
            .cut(&cutter)
            .err()
            .expect("cut removing all material must fail");
        assert!(
            matches!(
                err.code,
                KernelErrorCode::NoSolid | KernelErrorCode::ZeroVolume | KernelErrorCode::NullShape
            ),
            "unexpected error code: {:?} ({})",
            err.code,
            err.message
        );
    }

    #[test]
    fn deep_copy_preserves_volume() {
        let cyl =
            BrepSolid::make_cylinder(18.0, 42.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
        let cp = cyl.deep_copy().expect("deep_copy");
        let v1 = cyl.mass_properties().volume_mm3;
        let v2 = cp.mass_properties().volume_mm3;
        assert!(v1 > 10_000.0);
        assert!((v1 - v2).abs() / v1 < 1e-6);
    }

    #[test]
    fn kernel_message_codes_parse() {
        let e1 = parse_kernel_message("E_ZERO_VOLUME|x");
        assert_eq!(e1.code, KernelErrorCode::ZeroVolume);
        assert_eq!(e1.message, "x");

        let e2 = parse_kernel_message("plain");
        assert_eq!(e2.code, KernelErrorCode::OperationFailed);
        assert_eq!(e2.message, "plain");
    }

    #[test]
    fn tessellation_reports_curve_and_surface_types() {
        let bx = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("box");
        let bmesh = bx.tessellate(0.2, 0.25);
        assert_eq!(bmesh.faces.len(), 6);
        assert!(bmesh
            .faces
            .iter()
            .all(|f| f.surface_type == SurfaceKind::Plane));
        assert!(!bmesh.edges.is_empty());
        assert!(bmesh.edges.iter().all(|e| e.curve_type == CurveKind::Line));
        assert!(bmesh.edges.iter().all(|e| e.face_ids.len() == 2));

        let cyl =
            BrepSolid::make_cylinder(15.0, 30.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
        let cmesh = cyl.tessellate(0.2, 0.25);
        assert!(cmesh
            .faces
            .iter()
            .any(|f| f.surface_type == SurfaceKind::Cylinder));
        assert!(cmesh
            .edges
            .iter()
            .any(|e| e.curve_type == CurveKind::Circle && e.face_ids.len() == 2));
    }

    #[test]
    fn transform_and_collision_detects_separation_and_interference() {
        let a = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("a");
        let b_sep = a
            .transformed([30.0, 0.0, 0.0], [0.0, 0.0, 0.0])
            .expect("b_sep");
        let rep_sep = a.check_collision(&b_sep);
        assert!(!rep_sep.interferes);
        assert!((rep_sep.min_distance_mm - 10.0).abs() < 1e-3);

        let b_hit = a
            .transformed([10.0, 0.0, 0.0], [0.0, 0.0, 0.0])
            .expect("b_hit");
        let rep_hit = a.check_collision(&b_hit);
        assert!(rep_hit.interferes);
        assert!((rep_hit.interference_volume_mm3 - 4000.0).abs() < 5.0);
    }

    #[test]
    fn hlr_projects_visible_and_hidden_edges() {
        let outer = BrepSolid::make_cylinder(30.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let inner =
            BrepSolid::make_cylinder(12.0, 60.0, [0.0, -10.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let tube = outer.cut(&inner).unwrap();
        let hlr = tube.project_hlr([0.0, 0.0, 1.0], [0.0, 1.0, 0.0], 0.25);
        assert!(!hlr.visible.is_empty(), "expected visible HLR edges");
        assert!(
            !hlr.hidden.is_empty(),
            "expected hidden bore edges in side view"
        );
        assert!(hlr.max_x - hlr.min_x > 55.0);
    }

    #[test]
    fn classify_points_in_solid_distinguishes_inside_and_outside() {
        let bx = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let flags = bx.classify_points_in_solid(&[
            [10.0, 10.0, 10.0],
            [50.0, 10.0, 10.0],
            [-5.0, 5.0, 5.0],
        ]);
        assert_eq!(flags, vec![true, false, false]);
    }

    #[test]
    fn planar_face_frame_and_section_slice_work_on_box() {
        let bx = BrepSolid::make_box([40.0, 20.0, 30.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bx.tessellate(0.2, 0.25);
        // Find top planar face (normal +Y)
        let top_face = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top face");
        let frame = bx.planar_face_frame(top_face.id).expect("planar frame");
        assert!((frame.origin[1] - 20.0).abs() < 1e-3);
        assert!(frame.normal[1] > 0.99);

        // Asymmetric chamfer
        let ch = bx
            .chamfer_two_dist(&[1], 1.5, 3.0)
            .expect("two-dist chamfer");
        assert!(ch.mass_properties().volume_mm3 < bx.mass_properties().volume_mm3);

        // Section slice through middle Z=15
        let slice = bx.section_slice_2d(PlaneFrame::front().offset(15.0), 0.2);
        assert!(
            !slice.visible.is_empty(),
            "section slice should produce edges"
        );
        assert!((slice.max_x - slice.min_x - 40.0).abs() < 0.5);
    }

    #[test]
    fn section_half_space_creates_watertight_capped_half_and_quarter_solids() {
        let outer = BrepSolid::make_cylinder(40.0, 20.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let bore =
            BrepSolid::make_cylinder(15.0, 40.0, [0.0, -10.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let ring = outer.cut(&bore).unwrap();
        let v_full = ring.mass_properties().volume_mm3;

        // Half section along Z = 0
        let half = ring
            .section_half_space([0.0, 0.0, 1.0], 0.0)
            .expect("half section");
        let v_half = half.mass_properties().volume_mm3;
        assert!(
            ((v_half / v_full) - 0.5).abs() < 1e-3,
            "half section volume ratio should be 0.5, got {}",
            v_half / v_full
        );
        // Verify two separate planar cap faces exist on Z=0 (left & right of the hollow bore!)
        let half_mesh = half.tessellate(0.2, 0.25);
        let cap_faces: Vec<_> = half_mesh
            .faces
            .iter()
            .filter(|f| f.is_planar && f.normal[2] > 0.99 && f.centroid[2].abs() < 0.05)
            .collect();
        assert_eq!(
            cap_faces.len(),
            2,
            "ring half-section must create 2 disjoint closed cap faces across the hollow bore"
        );

        // Multi-plane quarter section (Z <= 0 AND X <= 0)
        let quarter = half
            .section_half_space([1.0, 0.0, 0.0], 0.0)
            .expect("quarter section");
        let v_q = quarter.mass_properties().volume_mm3;
        assert!(
            ((v_q / v_full) - 0.25).abs() < 1e-3,
            "quarter section volume ratio should be 0.25, got {}",
            v_q / v_full
        );
    }

    #[test]
    fn six_standard_plane_frames_and_three_points_are_right_handed_orthonormal() {
        let frames = [
            PlaneFrame::front(),
            PlaneFrame::back(),
            PlaneFrame::top(),
            PlaneFrame::bottom(),
            PlaneFrame::right(),
            PlaneFrame::left(),
            PlaneFrame::top().offset(25.0).rotated_around_u(37.5),
            PlaneFrame::from_three_points([10.0, 0.0, 0.0], [20.0, 5.0, 0.0], [10.0, 0.0, 15.0])
                .expect("valid 3-point plane"),
        ];
        for f in frames {
            let u = DVec3::from_array(f.u_axis);
            let v = DVec3::from_array(f.v_axis);
            let n = DVec3::from_array(f.normal);
            assert!((u.length() - 1.0).abs() < 1e-9);
            assert!((v.length() - 1.0).abs() < 1e-9);
            assert!((n.length() - 1.0).abs() < 1e-9);
            assert!(u.dot(v).abs() < 1e-9);
            assert!(u.dot(n).abs() < 1e-9);
            assert!(v.dot(n).abs() < 1e-9);
            assert!(
                (u.cross(v) - n).length() < 1e-9,
                "must be right-handed: u x v == n"
            );
        }
        // Collinear points must be rejected
        assert!(
            PlaneFrame::from_three_points([0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [25.0, 0.0, 0.0])
                .is_none()
        );
        assert!(
            PlaneFrame::from_three_points([1.0, 2.0, 3.0], [1.0, 2.0, 3.0], [5.0, 6.0, 7.0])
                .is_none()
        );

        // 2-axis rotation, midplane & cylinder tangent must stay right-handed orthonormal
        let uv = PlaneFrame::front().rotated_uv(30.0, -40.0);
        let mid =
            PlaneFrame::midplane(&PlaneFrame::top(), &PlaneFrame::top().offset(40.0)).unwrap();
        assert!((mid.origin[1] - 20.0).abs() < 1e-9);
        let cyl = BrepSolid::make_cylinder(25.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let cmesh = cyl.tessellate(0.2, 0.25);
        let cface = cmesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical)
            .expect("cyl face");
        let tang = cyl
            .cylindrical_face_tangent(cface.id, 90.0)
            .expect("tangent frame");
        let r_dist = (tang.origin[0].hypot(tang.origin[2]) - 25.0).abs();
        assert!(
            r_dist < 1e-3,
            "tangent plane must lie on R=25 cylinder, got err={r_dist}"
        );
        for f in [uv, mid, tang] {
            let u = DVec3::from_array(f.u_axis);
            let v = DVec3::from_array(f.v_axis);
            let n = DVec3::from_array(f.normal);
            assert!((u.cross(v) - n).length() < 1e-9);
        }
    }

    #[test]
    fn pattern_shell_and_primitives_reject_nan_empty_and_oversize_inputs() {
        // NaN / negative / oversize primitives must error instead of passing IEEE-754 `<=` checks
        assert!(BrepSolid::make_box([f64::NAN, 10.0, 10.0], [0.0; 3]).is_err());
        assert!(BrepSolid::make_box([10.0, f64::INFINITY, 10.0], [0.0; 3]).is_err());
        assert!(BrepSolid::make_cylinder(f64::NAN, 10.0, [0.0; 3], [0.0, 1.0, 0.0]).is_err());
        assert!(BrepSolid::make_cylinder(10.0, 10.0, [0.0; 3], [0.0, 0.0, 0.0]).is_err());

        let bx = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0; 3]).expect("valid box");
        // Fillet / Chamfer reject NaN or <= 0
        assert!(bx.fillet(&[], f64::NAN).is_err());
        assert!(bx.fillet(&[], 0.0).is_err());
        assert!(bx.chamfer(&[], f64::INFINITY).is_err());
        // Shell rejects empty face list (no silent fallback to top face!) and NaN thickness
        assert!(bx.shell(&[], 2.0).is_err());
        assert!(bx.shell(&[1], f64::NAN).is_err());
        // Linear & Circular patterns reject 0, >256, NaN spacing, zero axis
        assert!(bx.linear_pattern(0, 10.0, 1, 10.0).is_err());
        assert!(bx.linear_pattern(20, 10.0, 20, 10.0).is_err()); // 400 > 256
        assert!(bx.linear_pattern(2, f64::NAN, 1, 10.0).is_err());
        assert!(bx
            .circular_pattern([0.0; 3], [0.0, 0.0, 0.0], 4, 360.0)
            .is_err());
        assert!(bx
            .circular_pattern([0.0; 3], [0.0, 1.0, 0.0], 300, 360.0)
            .is_err());
    }

    #[test]
    fn parse_kernel_message_maps_boolean_invalid_param_and_op_failed() {
        let e_bool = parse_kernel_message("E_BOOLEAN_FAILED|Fuse failed at instance #2");
        assert_eq!(e_bool.code, KernelErrorCode::OperationFailed);
        assert_eq!(e_bool.message, "Fuse failed at instance #2");
        assert!(!e_bool.message.contains("E_"));

        let e_param = parse_kernel_message("E_INVALID_PARAM|Chamfer distance must be > 0");
        assert_eq!(e_param.code, KernelErrorCode::InvalidInput);
        assert_eq!(e_param.message, "Chamfer distance must be > 0");
        assert!(!e_param.message.contains("E_"));

        let e_op = parse_kernel_message("E_OP_FAILED|Asymmetric chamfer failed");
        assert_eq!(e_op.code, KernelErrorCode::OperationFailed);
        assert_eq!(e_op.message, "Asymmetric chamfer failed");
        assert!(!e_op.message.contains("E_"));

        // Any future/unknown E_*| prefix must also never leak raw prefix to UI/MCP
        let e_future = parse_kernel_message("E_FUTURE_CODE|clean message");
        assert_eq!(e_future.code, KernelErrorCode::OperationFailed);
        assert_eq!(e_future.message, "clean message");
    }

    #[test]
    fn cylinder_concavity_distinguishes_outer_boss_from_inner_bore() {
        // Flanged cylinder (R=45, H=25) with axial through-hole (R=15)
        let flange = BrepSolid::make_cylinder(45.0, 25.0, [10.0, 0.0, -5.0], [0.0, 1.0, 0.0])
            .expect("flange");
        let bore = BrepSolid::make_cylinder(15.0, 60.0, [10.0, -15.0, -5.0], [0.0, 1.0, 0.0])
            .expect("bore");
        let part = flange.cut(&bore).expect("cut through-bore");

        let mesh = part.tessellate(0.2, 0.25);
        let outer = mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && (f.radius_mm - 45.0).abs() < 1e-2)
            .expect("outer cylindrical face");
        let inner = mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && (f.radius_mm - 15.0).abs() < 1e-2)
            .expect("inner bore cylindrical face");

        assert!(
            !outer.is_internal,
            "outer cylinder boss must have is_internal == false"
        );
        assert!(
            inner.is_internal,
            "inner cylindrical bore must have is_internal == true"
        );
        // Both axis origins must lie on the cylinder axis (x=10, z=-5) and axially within [0, 25]
        assert!((outer.axis_origin[0] - 10.0).abs() < 1e-2);
        assert!((outer.axis_origin[2] + 5.0).abs() < 1e-2);
        assert!((inner.axis_origin[0] - 10.0).abs() < 1e-2);
        assert!((inner.axis_origin[2] + 5.0).abs() < 1e-2);
        assert!(inner.axis_origin[1] >= -1e-2 && inner.axis_origin[1] <= 25.0 + 1e-2);

        // Two-distance chamfer on a cylinder with seam edges must cleanly skip seams
        let chamfered = part
            .chamfer_two_dist(&[], 1.0, 2.0)
            .expect("chamfer cylinder edges");
        assert!(chamfered.mass_properties().volume_mm3 < part.mass_properties().volume_mm3);
    }

    #[test]
    fn measure_faces_distance_returns_exact_brep_distance_and_angle() {
        let bx = BrepSolid::make_box([40.0, 20.0, 30.0], [0.0, 0.0, 0.0]).expect("box");
        let mesh = bx.tessellate(0.2, 0.25);
        let top = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top face");
        let bottom = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] < -0.9)
            .expect("bottom face");
        let right = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[0] > 0.9)
            .expect("right face");

        // Opposite parallel faces -> exact 20mm distance, 0 deg angle
        let par = bx
            .measure_faces_distance(top.id, bottom.id)
            .expect("parallel measure");
        assert!(
            (par.min_distance_mm - 20.0).abs() < 1e-4,
            "expected 20mm, got {}",
            par.min_distance_mm
        );
        let p_dist = DVec3::from_array(par.p1).distance(DVec3::from_array(par.p2));
        assert!((p_dist - 20.0).abs() < 1e-4);
        assert!(
            (par.angle_deg.expect("angle") - 0.0).abs() < 1e-3,
            "parallel faces must report 0 deg, got {:?}",
            par.angle_deg
        );

        // Adjacent orthogonal faces -> 0mm distance, 90 deg angle
        let perp = bx
            .measure_faces_distance(top.id, right.id)
            .expect("perp measure");
        assert!(perp.min_distance_mm < 1e-4);
        assert!(
            (perp.angle_deg.expect("angle") - 90.0).abs() < 1e-3,
            "orthogonal faces must report 90 deg, got {:?}",
            perp.angle_deg
        );

        // 45-degree chamfer face vs top face -> 45 deg angle
        let ch = bx.chamfer(&[], 3.0).expect("chamfer box");
        let cmesh = ch.tessellate(0.2, 0.25);
        let c_top = cmesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.99)
            .expect("chamfered top");
        let c_bevel = cmesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.6 && f.normal[1] < 0.8 && f.normal[0] > 0.6)
            .expect("45 deg bevel");
        let bevel_m = ch
            .measure_faces_distance(c_top.id, c_bevel.id)
            .expect("bevel measure");
        assert!(
            (bevel_m.angle_deg.expect("angle") - 45.0).abs() < 1e-2,
            "45 deg chamfer must report 45 deg, got {:?}",
            bevel_m.angle_deg
        );

        // Coaxial outer cylinder (R=30) vs inner bore (R=12) -> exact 18mm wall thickness & 0 deg
        let outer = BrepSolid::make_cylinder(30.0, 20.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let inner =
            BrepSolid::make_cylinder(12.0, 40.0, [0.0, -10.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let ring = outer.cut(&inner).unwrap();
        let rmesh = ring.tessellate(0.2, 0.25);
        let f_out = rmesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && !f.is_internal)
            .expect("outer cyl");
        let f_in = rmesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && f.is_internal)
            .expect("inner bore");
        let wall = ring
            .measure_faces_distance(f_out.id, f_in.id)
            .expect("wall thickness");
        assert!(
            (wall.min_distance_mm - 18.0).abs() < 1e-3,
            "expected 18mm wall thickness, got {}",
            wall.min_distance_mm
        );
        assert!((wall.angle_deg.expect("angle") - 0.0).abs() < 1e-3);

        // Invalid face IDs must return None
        assert!(bx.measure_faces_distance(0, 1).is_none());
        assert!(bx.measure_faces_distance(1, 9999).is_none());
    }

    #[test]
    fn sweep_polygon_builds_valid_watertight_solid() {
        // 1) Rectangular profile (10 x 6 mm = 60 mm²) along straight 50 mm spine -> exact 3000 mm³
        let rect = [[-5.0, -3.0], [5.0, -3.0], [5.0, 3.0], [-5.0, 3.0]];
        let straight_spine = [[0.0, 0.0, 0.0], [0.0, 50.0, 0.0]];
        let straight = BrepSolid::sweep_polygon(&straight_spine, &rect).expect("straight sweep");
        let s_props = straight.mass_properties();
        assert_eq!(s_props.num_solids, 1);
        assert!(
            (s_props.volume_mm3 - 3000.0).abs() < 1.0,
            "straight sweep volume expected 3000 mm³, got {}",
            s_props.volume_mm3
        );

        // 2) Hexagonal profile along a smooth 3D curved spine
        let mut hex = Vec::with_capacity(6);
        let r = 6.0_f64;
        for i in 0..6 {
            let a = (i as f64) * std::f64::consts::PI / 3.0;
            hex.push([r * a.cos(), r * a.sin()]);
        }
        let curved_spine = [
            [0.0, 0.0, 0.0],
            [0.0, 30.0, 5.0],
            [15.0, 60.0, 15.0],
            [35.0, 85.0, 20.0],
        ];
        let curved = BrepSolid::sweep_polygon(&curved_spine, &hex).expect("curved hex sweep");
        let c_props = curved.mass_properties();
        assert_eq!(c_props.num_solids, 1);
        // Hex area = (3*sqrt(3)/2)*r^2 ≈ 93.53 mm²; path length ≈ 95 mm -> volume ≈ 8800 mm³
        assert!(
            c_props.volume_mm3 > 7_000.0 && c_props.volume_mm3 < 12_000.0,
            "unexpected curved sweep volume: {}",
            c_props.volume_mm3
        );
        let c_mesh = curved.tessellate(0.25, 0.3);
        assert!(!c_mesh.positions.is_empty());
        assert!(!c_mesh.indices.is_empty());
        assert!(c_mesh.faces.len() >= 8);

        // Invalid inputs must error cleanly
        assert!(BrepSolid::sweep_polygon(&[[0.0, 0.0, 0.0]], &rect).is_err());
        assert!(BrepSolid::sweep_polygon(&straight_spine, &[[0.0, 0.0], [1.0, 0.0]]).is_err());
        assert!(
            BrepSolid::sweep_polygon(&[[f64::NAN, 0.0, 0.0], [0.0, 10.0, 0.0]], &rect).is_err()
        );
    }

    #[test]
    fn parallel_16_thread_occt_stress_test() {
        let handles: Vec<_> = (0..16)
            .map(|tid| {
                std::thread::spawn(move || -> Result<(), String> {
                    for iter in 0..2 {
                        let scale = 1.0 + (tid as f64) * 0.05 + (iter as f64) * 0.02;
                        let base = BrepSolid::make_box(
                            [30.0 * scale, 20.0 * scale, 30.0 * scale],
                            [-15.0 * scale, 0.0, -15.0 * scale],
                        )
                        .map_err(|e| format!("t{tid} make_box: {e}"))?;
                        let bore = BrepSolid::make_cylinder(
                            6.0 * scale,
                            40.0 * scale,
                            [0.0, -10.0 * scale, 0.0],
                            [0.0, 1.0, 0.0],
                        )
                        .map_err(|e| format!("t{tid} make_cylinder: {e}"))?;
                        let cut = base.cut(&bore).map_err(|e| format!("t{tid} cut: {e}"))?;
                        let filleted = cut
                            .fillet(&[], 1.0 * scale)
                            .map_err(|e| format!("t{tid} fillet: {e}"))?;

                        let mesh = filleted.tessellate(0.3, 0.35);
                        if mesh.faces.is_empty() || mesh.indices.is_empty() {
                            return Err(format!("t{tid} empty tessellation"));
                        }
                        let props = filleted.mass_properties();
                        if props.volume_mm3 <= 0.0 || props.num_solids < 1 {
                            return Err(format!("t{tid} invalid mass props"));
                        }

                        // HLR projection
                        let hlr = filleted.project_hlr([0.0, 0.0, 1.0], [0.0, 1.0, 0.0], 0.35);
                        if hlr.visible.is_empty() {
                            return Err(format!("t{tid} empty HLR"));
                        }

                        // Collision check
                        let shifted = base
                            .transformed([10.0 * scale, 0.0, 0.0], [0.0, 0.0, 0.0])
                            .map_err(|e| format!("t{tid} transform: {e}"))?;
                        let col = filleted.check_collision(&shifted);
                        if !col.interferes {
                            return Err(format!("t{tid} expected interference"));
                        }

                        // Distance measure + point classification + section slice
                        if mesh.faces.len() >= 2 {
                            let m = filleted
                                .measure_faces_distance(mesh.faces[0].id, mesh.faces[1].id)
                                .ok_or_else(|| format!("t{tid} measure_faces_distance None"))?;
                            if !m.min_distance_mm.is_finite() {
                                return Err(format!("t{tid} non-finite distance"));
                            }
                        }
                        let pts = filleted.classify_points_in_solid(&[[0.0, 5.0 * scale, 0.0]]);
                        if pts != vec![false] {
                            return Err(format!("t{tid} bore center should be outside solid"));
                        }
                        let slice = filleted.section_slice_2d(PlaneFrame::front(), 0.3);
                        if slice.visible.is_empty() {
                            return Err(format!("t{tid} empty section slice"));
                        }
                    }
                    Ok(())
                })
            })
            .collect();

        for (idx, h) in handles.into_iter().enumerate() {
            let res = h
                .join()
                .unwrap_or_else(|_| panic!("worker thread {idx} panicked"));
            assert!(res.is_ok(), "worker thread {idx} failed: {:?}", res.err());
        }
    }

    #[test]
    fn helical_thread_cuts_valid_external_and_internal_m8x1_25() {
        // 1) External M8x1.25 right-hand thread on a Ø8 mm x 20 mm shaft
        let shaft = BrepSolid::make_cylinder(4.0, 20.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("M8 shaft");
        let props_before = shaft.mass_properties();

        let ext_rh = shaft
            .apply_helical_thread(
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                8.0,
                1.25,
                12.0,
                false,
                false,
            )
            .expect("external M8x1.25 RH thread");
        let props_ext = ext_rh.mass_properties();
        assert_eq!(props_ext.num_solids, 1);
        assert!(
            props_ext.volume_mm3 < props_before.volume_mm3 - 50.0,
            "external thread must remove material: before={}, after={}",
            props_before.volume_mm3,
            props_ext.volume_mm3
        );
        assert!(
            props_ext.num_faces > props_before.num_faces,
            "external thread must add helical flank/root faces: before={}, after={}",
            props_before.num_faces,
            props_ext.num_faces
        );
        let mesh_ext = ext_rh.tessellate(0.15, 0.25);
        assert!(!mesh_ext.positions.is_empty());
        assert!(!mesh_ext.indices.is_empty());

        // External left-hand thread on same shaft
        let ext_lh = shaft
            .apply_helical_thread(
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                8.0,
                1.25,
                10.0,
                false,
                true,
            )
            .expect("external M8x1.25 LH thread");
        let props_lh = ext_lh.mass_properties();
        assert_eq!(props_lh.num_solids, 1);
        assert!(props_lh.volume_mm3 < props_before.volume_mm3 - 40.0);

        // 2) Internal M8x1.25 thread inside a Ø6.8 mm core bore in a Ø20 mm x 16 mm boss
        let boss =
            BrepSolid::make_cylinder(10.0, 16.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("boss");
        let core_bore = BrepSolid::make_cylinder(3.4, 24.0, [0.0, -4.0, 0.0], [0.0, 1.0, 0.0])
            .expect("Ø6.8 core bore");
        let nut_blank = boss.cut(&core_bore).expect("nut blank");
        let nut_before = nut_blank.mass_properties();

        let int_thread = nut_blank
            .apply_helical_thread(
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                8.0,
                1.25,
                12.0,
                true,
                false,
            )
            .expect("internal M8x1.25 thread");
        let nut_after = int_thread.mass_properties();
        assert_eq!(nut_after.num_solids, 1);
        assert!(
            nut_after.volume_mm3 < nut_before.volume_mm3 - 30.0,
            "internal thread must remove material from Ø6.8 bore: before={}, after={}",
            nut_before.volume_mm3,
            nut_after.volume_mm3
        );
        assert!(
            nut_after.num_faces > nut_before.num_faces,
            "internal thread must add helical faces: before={}, after={}",
            nut_before.num_faces,
            nut_after.num_faces
        );
        let mesh_int = int_thread.tessellate(0.15, 0.25);
        assert!(!mesh_int.positions.is_empty());
        assert!(!mesh_int.indices.is_empty());

        // 2b) Long thread (>30 turns) must cap cleanly and remain watertight
        let long_shaft = BrepSolid::make_cylinder(5.0, 50.0, [0.0, 0.0, 0.0], [1.0, 0.0, 0.0])
            .expect("long X-axis shaft");
        let long_threaded = long_shaft
            .apply_helical_thread(
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                10.0,
                1.0,
                45.0,
                false,
                false,
            )
            .expect("long M10x1.0 X-axis thread (>30 turns capped)");
        assert_eq!(long_threaded.mass_properties().num_solids, 1);
        assert!(
            long_threaded.mass_properties().volume_mm3 < long_shaft.mass_properties().volume_mm3
        );

        // 3) Invalid parameters must be rejected cleanly
        assert!(shaft
            .apply_helical_thread([0.0; 3], [0.0, 0.0, 0.0], 8.0, 1.25, 10.0, false, false)
            .is_err());
        assert!(shaft
            .apply_helical_thread([0.0; 3], [0.0, 1.0, 0.0], 1.0, 0.25, 5.0, false, false)
            .is_err());
        assert!(shaft
            .apply_helical_thread([0.0; 3], [0.0, 1.0, 0.0], 8.0, 0.1, 5.0, false, false)
            .is_err());
        assert!(shaft
            .apply_helical_thread([0.0; 3], [0.0, 1.0, 0.0], 8.0, 4.0, 10.0, false, false)
            .is_err());
        assert!(shaft
            .apply_helical_thread([0.0; 3], [0.0, 1.0, 0.0], 8.0, 1.25, 600.0, false, false)
            .is_err());
        assert!(shaft
            .apply_helical_thread(
                [0.0; 3],
                [0.0, 1.0, 0.0],
                f64::NAN,
                1.25,
                10.0,
                false,
                false
            )
            .is_err());
    }

    #[test]
    fn din82_knurl_cuts_straight_spiral_and_diamond_patterns() {
        // Ø20 mm x 24 mm cylindrical grip
        let cyl = BrepSolid::make_cylinder(10.0, 24.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("Ø20 cylinder");
        let props_before = cyl.mass_properties();

        // StraightRAA (0) mid-band knurl
        let raa = cyl
            .apply_knurl([0.0, 4.0, 0.0], [0.0, 1.0, 0.0], 20.0, 16.0, 1.6, 0.5, 0)
            .expect("StraightRAA knurl");
        let props_raa = raa.mass_properties();
        assert_eq!(props_raa.num_solids, 1);
        assert!(
            props_raa.volume_mm3 < props_before.volume_mm3 - 100.0,
            "StraightRAA must remove material: before={}, after={}",
            props_before.volume_mm3,
            props_raa.volume_mm3
        );
        assert!(props_raa.num_faces > props_before.num_faces + 30);

        // Full-length StraightRAA on Z-axis cylinder (verifies arbitrary axis + coplanar ends)
        let z_cyl = BrepSolid::make_cylinder(10.0, 15.0, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0])
            .expect("Z-axis cylinder");
        let z_raa = z_cyl
            .apply_knurl([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 20.0, 15.0, 1.6, 0.45, 0)
            .expect("Z-axis full-length StraightRAA");
        assert_eq!(z_raa.mass_properties().num_solids, 1);
        assert!(z_raa.mass_properties().volume_mm3 < z_cyl.mass_properties().volume_mm3 - 80.0);

        // LeftRBL (2) and RightRBR (3)
        let rbl = cyl
            .apply_knurl([0.0, 4.0, 0.0], [0.0, 1.0, 0.0], 20.0, 16.0, 2.0, 0.45, 2)
            .expect("LeftRBL knurl");
        assert!(rbl.mass_properties().volume_mm3 < props_before.volume_mm3 - 50.0);

        let rbr = cyl
            .apply_knurl([0.0, 4.0, 0.0], [0.0, 1.0, 0.0], 20.0, 16.0, 2.0, 0.45, 3)
            .expect("RightRBR knurl");
        assert!(rbr.mass_properties().volume_mm3 < props_before.volume_mm3 - 50.0);

        // DiamondRGE (1) cross ±30° knurl
        let rge = cyl
            .apply_knurl([0.0, 4.0, 0.0], [0.0, 1.0, 0.0], 20.0, 16.0, 2.0, 0.45, 1)
            .expect("DiamondRGE knurl");
        let props_rge = rge.mass_properties();
        assert_eq!(props_rge.num_solids, 1);
        assert!(
            props_rge.volume_mm3 < props_before.volume_mm3 - 100.0,
            "DiamondRGE must remove material: before={}, after={}",
            props_before.volume_mm3,
            props_rge.volume_mm3
        );
        assert!(props_rge.num_faces > props_before.num_faces + 30);
        let mesh_rge = rge.tessellate(0.2, 0.3);
        assert!(!mesh_rge.positions.is_empty());
        assert!(!mesh_rge.indices.is_empty());

        // Invalid parameters rejected
        assert!(cyl
            .apply_knurl([0.0; 3], [0.0, 1.0, 0.0], 2.0, 10.0, 1.0, 0.3, 0)
            .is_err());
        assert!(cyl
            .apply_knurl([0.0; 3], [0.0, 1.0, 0.0], 20.0, 10.0, 1.0, 0.02, 0)
            .is_err());
        assert!(cyl
            .apply_knurl([0.0; 3], [0.0, 1.0, 0.0], 20.0, 10.0, 1.0, 5.0, 0)
            .is_err());
        assert!(cyl
            .apply_knurl([0.0; 3], [0.0, 1.0, 0.0], 20.0, 10.0, 1.0, 0.4, 9)
            .is_err());
    }

    #[test]
    fn revolved_groove_cuts_external_din76_undercut_and_internal_oring_groove() {
        // 1) External DIN 76 relief groove on Ø20 mm x 40 mm shaft: width=3.0 mm, depth=1.5 mm
        let shaft =
            BrepSolid::make_cylinder(10.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("shaft");
        let v_shaft = shaft.mass_properties().volume_mm3;
        let grooved_shaft = shaft
            .apply_revolved_groove([0.0, 20.0, 0.0], [0.0, 1.0, 0.0], 20.0, 3.0, 1.5, false)
            .expect("external DIN 76 groove");
        let p_ext = grooved_shaft.mass_properties();
        assert_eq!(p_ext.num_solids, 1);
        let expected_ext_removed =
            std::f64::consts::PI * (10.0_f64.powi(2) - 8.5_f64.powi(2)) * 3.0;
        let actual_ext_removed = v_shaft - p_ext.volume_mm3;
        assert!(
            (actual_ext_removed - expected_ext_removed).abs() < 0.5,
            "external groove removed volume mismatch: expected={expected_ext_removed}, actual={actual_ext_removed}"
        );

        // 2) Internal DIN 3771 O-Ring groove inside a Ø20 mm bore in a Ø40 mm x 30 mm sleeve: width=2.6 mm, depth=1.8 mm
        let sleeve_outer = BrepSolid::make_cylinder(20.0, 30.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("sleeve outer");
        let sleeve_bore = BrepSolid::make_cylinder(10.0, 40.0, [0.0, -5.0, 0.0], [0.0, 1.0, 0.0])
            .expect("sleeve bore");
        let sleeve = sleeve_outer.cut(&sleeve_bore).expect("sleeve");
        let v_sleeve = sleeve.mass_properties().volume_mm3;

        let grooved_bore = sleeve
            .apply_revolved_groove([0.0, 15.0, 0.0], [0.0, 1.0, 0.0], 20.0, 2.6, 1.8, true)
            .expect("internal O-Ring groove");
        let p_int = grooved_bore.mass_properties();
        assert_eq!(p_int.num_solids, 1);
        let expected_int_removed =
            std::f64::consts::PI * (11.8_f64.powi(2) - 10.0_f64.powi(2)) * 2.6;
        let actual_int_removed = v_sleeve - p_int.volume_mm3;
        assert!(
            (actual_int_removed - expected_int_removed).abs() < 0.5,
            "internal O-Ring groove removed volume mismatch: expected={expected_int_removed}, actual={actual_int_removed}"
        );

        // Invalid parameters rejected
        assert!(shaft
            .apply_revolved_groove([0.0; 3], [0.0, 1.0, 0.0], 20.0, 2.0, 10.0, false)
            .is_err());
        assert!(shaft
            .apply_revolved_groove([0.0; 3], [0.0, 0.0, 0.0], 20.0, 2.0, 1.0, false)
            .is_err());
    }

    #[test]
    fn nan_and_degenerate_inputs_never_abort_across_ffi() {
        let bx = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("box");

        // Non-Result FFI boundaries must return safe defaults instead of throwing/aborting.
        let bad_mesh = bx.tessellate(f64::NAN, 0.2);
        assert!(bad_mesh.positions.is_empty());
        let bad_mesh2 = bx.tessellate(-1.0, 0.2);
        assert!(bad_mesh2.positions.is_empty());

        let bad_hlr = bx.project_hlr([f64::NAN, 0.0, 1.0], [0.0, 1.0, 0.0], 0.5);
        assert!(bad_hlr.visible.is_empty());

        let bad_plane = PlaneFrame {
            origin: [0.0, 0.0, 0.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [f64::NAN, 0.0, 1.0],
        };
        let bad_sec = bx.section_slice_2d(bad_plane, 0.5);
        assert!(bad_sec.visible.is_empty());

        let cls = bx.classify_points_in_solid(&[[f64::NAN, 0.0, 0.0], [10.0, 10.0, 10.0]]);
        assert_eq!(cls.len(), 2);
        assert!(!cls[0]);
        assert!(cls[1]);

        let bad_tan = bx.cylindrical_face_tangent(1, f64::NAN);
        assert!(bad_tan.is_none());

        // Result-returning FFI boundaries must cleanly reject NaN / degenerate inputs.
        assert!(bx
            .transformed([f64::NAN, 0.0, 0.0], [0.0, 0.0, 0.0])
            .is_err());
        assert!(bx
            .transformed([0.0, 0.0, 0.0], [f64::NAN, 0.0, 0.0])
            .is_err());
        assert!(bx.section_half_space([0.0, 1.0, 0.0], f64::NAN).is_err());
        assert!(bx.section_half_space([f64::NAN, 0.0, 0.0], 10.0).is_err());
        let zero_normal_plane = PlaneFrame {
            origin: [0.0; 3],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [0.0, 0.0, 0.0],
        };
        assert!(bx.mirror(zero_normal_plane, false).is_err());
        assert!(bx.mirror(bad_plane, false).is_err());
        assert!(BrepSolid::sweep_pipe(&[[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]], 5.0, 0.0).is_err());
    }

    #[test]
    fn mirror_shape_preserves_strictly_positive_volume() {
        let bx = BrepSolid::make_box([12.0, 18.0, 25.0], [5.0, 0.0, 0.0]).expect("box");
        let orig_vol = bx.mass_properties().volume_mm3;
        assert!((orig_vol - 5400.0).abs() < 1e-2);

        let yz_plane = PlaneFrame {
            origin: [0.0, 0.0, 0.0],
            u_axis: [0.0, 0.0, 1.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [1.0, 0.0, 0.0],
        };
        let mirrored = bx.mirror(yz_plane, false).expect("mirrored");
        let mp = mirrored.mass_properties();
        assert!(
            mp.volume_mm3 > 5399.0 && (mp.volume_mm3 - orig_vol).abs() < 1e-2,
            "mirrored volume must be strictly positive and match original: {}",
            mp.volume_mm3
        );
        // Mirrored center of mass should be at X = -11.0 (mirror of +11.0 across X=0).
        assert!((mp.center_of_mass[0] + 11.0).abs() < 1e-2);
        // Point inside mirrored box must classify as inside (verifies outward shell orientation).
        let cls = mirrored.classify_points_in_solid(&[[-11.0, 9.0, 12.5]]);
        assert_eq!(cls, vec![true]);
    }

    #[test]
    fn hollow_sweep_pipe_cuts_bore_and_rejects_invalid_wall() {
        // Straight 2-point hollow pipe
        let solid_straight =
            BrepSolid::sweep_pipe(&[[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]], 10.0, 0.0)
                .expect("solid straight");
        let hollow_straight =
            BrepSolid::sweep_pipe(&[[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]], 10.0, 7.0)
                .expect("hollow straight");
        let expected_hollow_vol =
            std::f64::consts::PI * (10.0_f64.powi(2) - 7.0_f64.powi(2)) * 100.0;
        let actual_hollow_vol = hollow_straight.mass_properties().volume_mm3;
        assert!(
            (actual_hollow_vol - expected_hollow_vol).abs() < 2.0,
            "straight hollow pipe volume mismatch: expected={expected_hollow_vol}, actual={actual_hollow_vol}"
        );
        assert!(actual_hollow_vol < solid_straight.mass_properties().volume_mm3 * 0.6);

        // Curved 3-point BSpline hollow pipe
        let spine_curved = [[0.0, 0.0, 0.0], [40.0, 20.0, 0.0], [80.0, 0.0, 0.0]];
        let solid_curved = BrepSolid::sweep_pipe(&spine_curved, 8.0, 0.0).expect("solid curved");
        let hollow_curved = BrepSolid::sweep_pipe(&spine_curved, 8.0, 5.5).expect("hollow curved");
        assert!(
            hollow_curved.mass_properties().volume_mm3
                < solid_curved.mass_properties().volume_mm3 * 0.65,
            "curved hollow pipe must actually remove inner bore"
        );

        // Invalid wall thickness must return Err, never silently fall back to solid rod
        assert!(BrepSolid::sweep_pipe(&[[0.0, 0.0, 0.0], [50.0, 0.0, 0.0]], 10.0, 9.95).is_err());
        assert!(BrepSolid::sweep_pipe(&[[0.0, 0.0, 0.0], [50.0, 0.0, 0.0]], 10.0, 0.05).is_err());
    }

    #[test]
    fn section_slice_2d_handles_large_offset_models_past_5m() {
        // Place a box at X = 12,000..12,200 mm (> 5 m from origin) and slice at Y = 50 mm.
        let far_box =
            BrepSolid::make_box([200.0, 100.0, 200.0], [12_000.0, 0.0, 0.0]).expect("far box");
        let xz_plane = PlaneFrame {
            origin: [0.0, 50.0, 0.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 0.0, 1.0],
            normal: [0.0, 1.0, 0.0],
        };
        let slice = far_box.section_slice_2d(xz_plane, 0.5);
        assert!(
            !slice.visible.is_empty(),
            "dynamic section plane must slice models beyond +/-5000 mm"
        );
    }

    #[test]
    fn combine_compound_flattens_nested_compounds_in_step_export() {
        let mut acc = BrepSolid::make_box([10.0, 10.0, 10.0], [0.0, 0.0, 0.0]).expect("b0");
        for i in 1..5 {
            let bx =
                BrepSolid::make_box([10.0, 10.0, 10.0], [i as f64 * 25.0, 0.0, 0.0]).expect("box");
            acc = acc.combine_compound(&bx).expect("combine");
        }
        let tmp =
            std::env::temp_dir().join(format!("flat_compound_5solids_{}.step", std::process::id()));
        acc.export_step(&tmp).expect("export flat compound step");
        let text = std::fs::read_to_string(&tmp).expect("read step");
        let _ = std::fs::remove_file(&tmp);

        assert!(
            text.contains("AUTOMOTIVE_DESIGN") || text.contains("AP214"),
            "expected AP214 schema"
        );
        assert!(
            text.contains("MILLI") && text.contains("METRE"),
            "expected MM units"
        );
        assert!(
            !text.contains("1.1.1"),
            "compound STEP must not contain nested 1.1.1 chains"
        );
        assert!(
            !text.contains("OPEN_SHELL"),
            "compound STEP must have 0 OPEN_SHELL"
        );
        let expected_stem = format!("flat_compound_5solids_{}", std::process::id());
        assert!(
            text.contains(&format!("PRODUCT('{expected_stem}'")),
            "STEP must use clean filename stem as product name"
        );
    }

    #[test]
    fn export_step_sets_ap214_mm_and_clean_product_stem() {
        let cyl =
            BrepSolid::make_cylinder(15.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
        let tmp = std::env::temp_dir().join(format!(
            "01_trochoid_rotor_housing_{}.step",
            std::process::id()
        ));
        cyl.export_step(&tmp).expect("export step");
        let text = std::fs::read_to_string(&tmp).expect("read step");
        let _ = std::fs::remove_file(&tmp);

        assert!(text.contains("AUTOMOTIVE_DESIGN") || text.contains("AP214"));
        assert!(text.contains("MILLI") && text.contains("METRE"));
        assert!(!text.contains("OPEN_SHELL"));
        assert!(!text.contains("Open CASCADE STEP translator"));
        let stem = format!("01_trochoid_rotor_housing_{}", std::process::id());
        assert!(text.contains(&format!("PRODUCT('{stem}'")));
    }

    #[test]
    fn export_step_ap242_sets_ap242_schema_and_roundtrips() {
        let cyl =
            BrepSolid::make_cylinder(18.0, 35.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
        let vol_orig = cyl.mass_properties().volume_mm3;
        let tmp = std::env::temp_dir().join(format!("hainbuch_ap242_{}.step", std::process::id()));
        cyl.export_step_ap242(&tmp).expect("export step ap242");
        let text = std::fs::read_to_string(&tmp).expect("read ap242 step");
        assert!(
            text.contains("AP242") || text.contains("MANAGED_MODEL_BASED_3D_ENGINEERING"),
            "Expected AP242 schema header in exported STEP"
        );
        let imported = BrepSolid::import_step(&tmp).expect("re-import AP242 STEP");
        let _ = std::fs::remove_file(&tmp);
        let vol_rt = imported.mass_properties().volume_mm3;
        assert!((vol_rt - vol_orig).abs() / vol_orig < 1e-4);
    }

    #[test]
    fn export_step_ap242_semantic_pmi_emits_real_iso_entities_and_roundtrips() {
        let block = BrepSolid::make_box([60.0, 20.0, 40.0], [-30.0, 0.0, -20.0]).expect("box");
        let vol_orig = block.mass_properties().volume_mm3;
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_ap242_xcaf_pmi_{}.step",
            std::process::id()
        ));
        let datums = vec![PmiDatumSpec {
            letter: "A".into(),
            face_id: 1,
        }];
        let gdts = vec![
            PmiGdtSpec {
                gdt_type: PmiGdtKind::Flatness,
                tolerance_mm: 0.02,
                face_id: 1,
                extra_face_ids: Vec::new(),
                datum_letter: String::new(),
                note: "Auflageflaeche".into(),
                modifiers: Vec::new(),
            },
            PmiGdtSpec {
                gdt_type: PmiGdtKind::Perpendicularity,
                tolerance_mm: 0.05,
                face_id: 2,
                extra_face_ids: Vec::new(),
                datum_letter: "A".into(),
                note: "Bezug A".into(),
                modifiers: Vec::new(),
            },
        ];
        block
            .export_step_ap242_semantic_pmi(&tmp, "PMI_Spannplatte", &gdts, &datums)
            .expect("export native XCAF AP242 PMI");
        let text = std::fs::read_to_string(&tmp).expect("read AP242 PMI step");
        assert!(
            text.contains("AP242") || text.contains("MANAGED_MODEL_BASED_3D_ENGINEERING"),
            "Expected AP242 schema in semantic PMI STEP"
        );
        // Verify REAL ISO 10303-242 semantic PMI entities exist in STEP DATA section, including
        // millimeter tolerance units and datum-linked PERPENDICULARITY_TOLERANCE + DATUM_SYSTEM.
        assert!(
            text.contains("FLATNESS_TOLERANCE"),
            "Expected native ISO 10303-242 FLATNESS_TOLERANCE entity in STEP DATA"
        );
        assert!(
            text.contains("PERPENDICULARITY_TOLERANCE") && text.contains("DATUM_SYSTEM"),
            "Expected native ISO 10303-242 PERPENDICULARITY_TOLERANCE + DATUM_SYSTEM entity in STEP DATA"
        );
        assert!(
            text.contains("SI_UNIT(.MILLI.,.METRE.)"),
            "Expected millimeter SI_UNIT on exported AP242 semantic PMI"
        );
        // Verify independent OCCT STEPCAFControl_Reader XCAF round-trip readback!
        let xcaf_json =
            BrepSolid::inspect_step_xcaf_pmi_json(&tmp).expect("OCCT XCAF PMI readback");
        assert!(
            xcaf_json.contains("\"kind\":\"flatness\"") && xcaf_json.contains("\"value_mm\":0.02"),
            "Expected OCCT XCAF readback of flatness 0.02 mm, got: {xcaf_json}"
        );
        assert!(
            xcaf_json.contains("\"kind\":\"perpendicularity\"")
                && xcaf_json.contains("\"value_mm\":0.05")
                && xcaf_json.contains("\"datum_letters\":[\"A\"]"),
            "Expected OCCT XCAF readback of perpendicularity 0.05 mm wrt Datum A, got: {xcaf_json}"
        );
        let imported = BrepSolid::import_step(&tmp).expect("re-import semantic PMI AP242 STEP");
        let _ = std::fs::remove_file(&tmp);
        let vol_rt = imported.mass_properties().volume_mm3;
        assert!((vol_rt - vol_orig).abs() / vol_orig < 1e-4);
    }

    #[test]
    fn knit_sew_and_ruled_surface_produce_valid_watertight_solids() {
        // 1. Knit/Sew on a watertight box preserves exact volume
        let bx = BrepSolid::make_box([30.0, 20.0, 15.0], [0.0, 0.0, 0.0]).expect("box");
        let sewn = bx.knit_sew(1e-3).expect("knit_sew");
        let mp_sewn = sewn.mass_properties();
        assert!((mp_sewn.volume_mm3 - 9000.0).abs() < 1.0);
        assert!(sewn.validate_geometry_report().is_valid);

        // 2. Developable Ruled Surface between 40x40 base and 20x20 top at y=30 (frustum)
        let loop_a = [
            [-20.0, 0.0, -20.0],
            [20.0, 0.0, -20.0],
            [20.0, 0.0, 20.0],
            [-20.0, 0.0, 20.0],
        ];
        let loop_b = [
            [-10.0, 30.0, -10.0],
            [10.0, 30.0, -10.0],
            [10.0, 30.0, 10.0],
            [-10.0, 30.0, 10.0],
        ];
        let ruled = BrepSolid::make_ruled_surface(&loop_a, &loop_b, 0.0).expect("ruled solid");
        // Exact frustum volume: V = h/3 * (A1 + A2 + sqrt(A1*A2)) = 30/3 * (1600 + 400 + 800) = 28,000 mm^3
        let vol_ruled = ruled.mass_properties().volume_mm3;
        assert!(
            (vol_ruled - 28_000.0).abs() < 50.0,
            "Expected frustum volume 28000 mm^3, got {vol_ruled:.2}"
        );
        assert!(ruled.validate_geometry_report().is_valid);
    }

    #[test]
    fn export_assembly_step_writes_flat_named_colored_ap214_and_roundtrips() {
        let gear =
            BrepSolid::make_cylinder(20.0, 15.0, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0]).expect("gear");
        let shaft =
            BrepSolid::make_cylinder(8.0, 60.0, [0.0, 0.0, 25.0], [0.0, 0.0, 1.0]).expect("shaft");
        // Also test a multi-solid compound part to verify it stays a single leaf part (no sub-assembly nesting)
        let pin1 = BrepSolid::make_box([6.0, 6.0, 12.0], [40.0, 0.0, 0.0]).expect("pin1");
        let pin2 = BrepSolid::make_box([6.0, 6.0, 12.0], [55.0, 0.0, 0.0]).expect("pin2");
        let pins = pin1.combine_compound(&pin2).expect("pins");

        let expected_vol = gear.mass_properties().volume_mm3
            + shaft.mass_properties().volume_mm3
            + pins.mass_properties().volume_mm3;

        let parts = vec![
            AssemblyStepPart {
                solid: &gear,
                name: "GearA".to_string(),
                rgba: [0.85, 0.20, 0.15, 1.0],
            },
            AssemblyStepPart {
                solid: &shaft,
                name: "ShaftB".to_string(),
                rgba: [0.20, 0.45, 0.80, 1.0],
            },
            AssemblyStepPart {
                solid: &pins,
                name: "DowelPins2x".to_string(),
                rgba: [0.75, 0.70, 0.30, 1.0],
            },
        ];

        let tmp =
            std::env::temp_dir().join(format!("test_xde_assembly_{}.step", std::process::id()));
        BrepSolid::export_assembly_step(&tmp, "TestGearboxAsm", &parts)
            .expect("export xde assembly step");
        let text = std::fs::read_to_string(&tmp).expect("read assembly step");

        let product_lines: Vec<&str> = text.lines().filter(|l| l.contains("PRODUCT(")).collect();
        assert!(
            text.contains("PRODUCT('TestGearboxAsm'"),
            "missing root assembly PRODUCT; lines={product_lines:?}"
        );
        assert!(
            text.contains("PRODUCT('GearA'"),
            "missing GearA PRODUCT; lines={product_lines:?}"
        );
        assert!(
            text.contains("PRODUCT('ShaftB'"),
            "missing ShaftB PRODUCT; lines={product_lines:?}"
        );
        assert!(
            text.contains("PRODUCT('DowelPins2x'"),
            "missing DowelPins2x PRODUCT; lines={product_lines:?}"
        );
        assert!(
            text.contains("COLOUR_RGB"),
            "expected AP214 COLOUR_RGB entries"
        );
        assert!(
            text.contains("MILLI") && text.contains("METRE"),
            "expected MM units"
        );
        assert!(
            !text.contains("OPEN_SHELL"),
            "assembly STEP must have 0 OPEN_SHELL"
        );
        assert!(
            !text.contains("1.1.1"),
            "assembly STEP must have zero 1.1.1 nesting"
        );
        assert!(
            !text.contains("Open CASCADE STEP translator"),
            "assembly STEP must not contain anonymous OCCT translator product names; lines={product_lines:?}"
        );

        let reimported = BrepSolid::import_step(&tmp).expect("reimport assembly step");
        let _ = std::fs::remove_file(&tmp);
        let re_vol = reimported.mass_properties().volume_mm3;
        assert!(
            (re_vol - expected_vol).abs() < 1.0,
            "round-trip volume mismatch: expected={expected_vol}, got={re_vol}"
        );
    }

    #[test]
    fn boolean_self_healing_recovers_borderline_coplanar_cut() {
        // 1) Exact coplanar through-pocket cut (top and bottom faces coincident with base)
        let base = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).expect("base");
        let coplanar_cutter =
            BrepSolid::make_box([20.0, 20.0, 20.0], [-10.0, 0.0, -10.0]).expect("coplanar cutter");
        let cut_exact = base
            .cut(&coplanar_cutter)
            .expect("coplanar cut must heal cleanly");
        let expected_vol = 40.0 * 20.0 * 40.0 - 20.0 * 20.0 * 20.0;
        let v_exact = cut_exact.mass_properties().volume_mm3;
        assert!(
            (v_exact - expected_vol).abs() < 0.5,
            "coplanar cut volume mismatch: expected={expected_vol}, got={v_exact}"
        );
        assert!(cut_exact.validate_geometry_report().is_valid);

        // 2) Borderline micron-shifted coplanar cut (5e-5 mm offset at top/bottom faces)
        //    which would risk sliver/coplanar issues at tight 1e-5 fuzzy tolerance
        let borderline_cutter =
            BrepSolid::make_box([20.0, 20.0 + 5e-5, 20.0], [-10.0, -2.5e-5, -10.0])
                .expect("borderline cutter");
        let cut_borderline = base
            .cut(&borderline_cutter)
            .expect("borderline coplanar cut must self-heal across fuzzy stages");
        let v_borderline = cut_borderline.mass_properties().volume_mm3;
        assert!(
            (v_borderline - expected_vol).abs() < 0.5,
            "borderline coplanar cut volume mismatch: expected={expected_vol}, got={v_borderline}"
        );
        assert!(cut_borderline.validate_geometry_report().is_valid);

        // 3) Coplanar cylinder bore cut with hairline 2e-5 mm end mismatch
        let cyl = BrepSolid::make_cylinder(30.0, 20.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("outer cyl");
        let bore = BrepSolid::make_cylinder(12.0, 20.0 - 2e-5, [0.0, 1e-5, 0.0], [0.0, 1.0, 0.0])
            .expect("borderline bore");
        let healed_ring = cyl
            .cut(&bore)
            .expect("borderline cylindrical cut must self-heal");
        let expected_ring = std::f64::consts::PI * (30.0_f64.powi(2) - 12.0_f64.powi(2)) * 20.0;
        assert!(
            (healed_ring.mass_properties().volume_mm3 - expected_ring).abs() < 2.0,
            "healed ring volume mismatch"
        );
        assert!(healed_ring.validate_geometry_report().is_valid);

        // 4) Degenerate near-zero sliver (< 1e-5 mm^3) intersection must be rejected cleanly
        let box_a = BrepSolid::make_box([10.0, 10.0, 10.0], [0.0, 0.0, 0.0]).expect("box_a");
        let box_sliver =
            BrepSolid::make_box([10.0, 10.0, 10.0], [10.0 - 1e-8, 0.0, 0.0]).expect("box_sliver");
        let err = box_a
            .intersect(&box_sliver)
            .err()
            .expect("near-zero sliver boolean must fail cleanly");
        assert!(
            matches!(
                err.code,
                KernelErrorCode::NoSolid
                    | KernelErrorCode::ZeroVolume
                    | KernelErrorCode::OperationFailed
            ),
            "unexpected sliver error code: {:?} ({})",
            err.code,
            err.message
        );
    }

    #[test]
    fn project_face_boundary_2d_recovers_exact_outer_circle_and_hole_circles() {
        // Flange R=50, H=20 with coaxial through-bore R=20 and off-center bolt hole R=5 at (35, 0)
        let flange =
            BrepSolid::make_cylinder(50.0, 20.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("flange");
        let bore =
            BrepSolid::make_cylinder(20.0, 40.0, [0.0, -10.0, 0.0], [0.0, 1.0, 0.0]).expect("bore");
        let bolt =
            BrepSolid::make_cylinder(5.0, 40.0, [35.0, -10.0, 0.0], [0.0, 1.0, 0.0]).expect("bolt");
        let part = flange
            .cut(&bore)
            .expect("cut bore")
            .cut(&bolt)
            .expect("cut bolt");

        let mesh = part.tessellate(0.2, 0.25);
        let top_face = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.99 && f.centroid[1] > 19.0)
            .expect("top planar flange face");

        let top_plane = PlaneFrame::top().offset(20.0);
        let curves = part.project_face_boundary_2d(top_face.id, top_plane);

        let mut circles: Vec<(f64, f64, f64)> = curves
            .iter()
            .filter_map(|c| match *c {
                ProjectedCurve2D::Circle { cx, cy, radius } => Some((cx, cy, radius)),
                _ => None,
            })
            .collect();
        circles.sort_by(|a, b| a.2.partial_cmp(&b.2).unwrap());

        assert_eq!(
            circles.len(),
            3,
            "expected exactly 3 analytical circles (R=5, R=20, R=50), got: {curves:?}"
        );
        // Bolt hole R=5 at (+35, 0)
        assert!((circles[0].2 - 5.0).abs() < 1e-4);
        assert!((circles[0].0 - 35.0).abs() < 1e-4 && circles[0].1.abs() < 1e-4);
        // Axial bore R=20 at (0, 0)
        assert!((circles[1].2 - 20.0).abs() < 1e-4);
        assert!(circles[1].0.abs() < 1e-4 && circles[1].1.abs() < 1e-4);
        // Outer flange circle R=50 at (0, 0)
        assert!((circles[2].2 - 50.0).abs() < 1e-4);
        assert!(circles[2].0.abs() < 1e-4 && circles[2].1.abs() < 1e-4);

        // Project the same circular edges onto an orthogonal side plane (Front XY):
        // circle planes are perpendicular to Front normal -> must cleanly discretize into Line segments
        let side_curves = part.project_face_boundary_2d(top_face.id, PlaneFrame::front());
        assert!(
            !side_curves.is_empty(),
            "orthogonal projection should emit line segments"
        );
        assert!(
            side_curves
                .iter()
                .all(|c| matches!(c, ProjectedCurve2D::Line { .. })),
            "non-parallel circle projection must discretize into Line segments"
        );

        // Verify project_edges_to_plane_2d recovers exact Arc3Pt + Line on a filleted box corner
        let bx = BrepSolid::make_box([30.0, 10.0, 30.0], [0.0, 0.0, 0.0]).expect("box");
        let bmesh = bx.tessellate(0.2, 0.25);
        let vert_edge = bmesh
            .edges
            .iter()
            .find(|e| e.curve_type == CurveKind::Line && e.tangent[1].abs() > 0.95)
            .expect("vertical corner edge");
        let filleted = bx.fillet(&[vert_edge.id], 5.0).expect("corner fillet");
        let fmesh = filleted.tessellate(0.2, 0.25);
        let top_edge_ids: Vec<u32> = fmesh
            .edges
            .iter()
            .filter(|e| (e.midpoint[1] - 10.0).abs() < 0.1)
            .map(|e| e.id)
            .collect();
        let proj_fillet =
            filleted.project_edges_to_plane_2d(&top_edge_ids, PlaneFrame::top().offset(10.0));
        assert!(
            proj_fillet
                .iter()
                .any(|c| matches!(c, ProjectedCurve2D::Arc3Pt { .. })),
            "filleted corner edge must project as exact Arc3Pt, got: {proj_fillet:?}"
        );
        assert!(
            proj_fillet
                .iter()
                .any(|c| matches!(c, ProjectedCurve2D::Line { .. })),
            "box boundary edges must project as exact Lines, got: {proj_fillet:?}"
        );

        // Invalid face ID or NaN plane must return empty Vec cleanly
        assert!(part.project_face_boundary_2d(0, top_plane).is_empty());
        assert!(part.project_face_boundary_2d(9999, top_plane).is_empty());
        let bad_plane = PlaneFrame {
            origin: [f64::NAN, 0.0, 0.0],
            ..top_plane
        };
        assert!(part
            .project_face_boundary_2d(top_face.id, bad_plane)
            .is_empty());
    }

    #[test]
    fn validate_geometry_report_audits_watertight_flange_cleanly() {
        let flange = BrepSolid::extrude_circle(PlaneFrame::top(), [0.0, 0.0], 50.0, 20.0, false)
            .expect("flange");
        let bore = BrepSolid::extrude_circle(PlaneFrame::top(), [0.0, 0.0], 20.0, 50.0, true)
            .expect("bore");
        let with_bore = flange.cut(&bore).expect("cut bore");
        let filleted = with_bore.fillet(&[], 2.0).expect("fillet flange");

        let report = filleted.validate_geometry_report();
        let mp = filleted.mass_properties();

        assert!(
            report.is_valid,
            "watertight flange must be valid, issues={:?}",
            report.issues
        );
        assert_eq!(report.solid_count, 1);
        assert_eq!(report.shell_count, 1);
        assert_eq!(report.open_shell_count, 0);
        assert_eq!(report.face_count, mp.num_faces);
        assert_eq!(report.edge_count, mp.num_edges);
        assert!(report.vertex_count >= 2);
        assert!(report.min_edge_length_mm > 0.05);
        assert!(report.min_face_area_mm2 > 0.05);
        assert!(report.sliver_face_ids.is_empty());
        assert!(report.short_edge_ids.is_empty());
        assert!(
            report.issues.is_empty(),
            "expected zero issues, got: {:?}",
            report.issues
        );
        assert!((report.volume_mm3 - mp.volume_mm3).abs() < 1e-3);
        assert!((report.surface_area_mm2 - mp.surface_area_mm2).abs() < 1e-3);

        // Verify short-edge & sliver-face detection on a micro-thin plate (0.02 mm thick)
        let thin = BrepSolid::make_box([1.0, 0.02, 1.0], [0.0, 0.0, 0.0]).expect("thin plate");
        let thin_report = thin.validate_geometry_report();
        assert!(
            thin_report.is_valid,
            "thin box is still topologically valid"
        );
        assert_eq!(
            thin_report.short_edge_ids.len(),
            4,
            "4 vertical 0.02mm edges must be flagged"
        );
        assert!(thin_report.min_edge_length_mm < 0.05);
        assert_eq!(
            thin_report.sliver_face_ids.len(),
            4,
            "4 side faces of 0.02 mm^2 must be flagged"
        );
        assert!(thin_report.min_face_area_mm2 < 0.05);
        assert!(thin_report.issues.len() >= 2);
    }

    #[test]
    fn unify_same_domain_merges_coplanar_split_faces_after_boolean() {
        // Two touching 20x20x20 boxes share the X=20 plane; fusing with Boolean Engine 2.0
        // automatically runs unify_same_domain_guarded and merges the 4 coplanar face pairs.
        let left = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("left box");
        let right = BrepSolid::make_box([20.0, 20.0, 20.0], [20.0, 0.0, 0.0]).expect("right box");
        let fused = left.fuse(&right).expect("fuse touching boxes");

        let audit = fused.validate_geometry_report();
        assert!(
            audit.is_valid,
            "fused solid must be valid: {:?}",
            audit.issues
        );
        assert_eq!(audit.solid_count, 1);
        assert_eq!(
            audit.face_count, 6,
            "coplanar split faces must merge cleanly into 6 faces, got {}",
            audit.face_count
        );
        assert!(
            (audit.volume_mm3 - 16_000.0).abs() < 1e-2,
            "fused volume expected 16000 mm^3, got {}",
            audit.volume_mm3
        );

        // Explicit unify_same_domain() must also merge a manually split coplanar face back to 6 faces.
        let bx = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).expect("box");
        let mesh = bx.tessellate(0.2, 0.25);
        let top_face = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top face");
        let split = bx
            .split_face(top_face.id, &PlaneFrame::right())
            .expect("split top face");
        assert_eq!(split.mass_properties().num_faces, 7);

        let unified = split
            .unify_same_domain()
            .expect("explicit unify_same_domain");
        let u_audit = unified.validate_geometry_report();
        assert!(u_audit.is_valid);
        assert_eq!(u_audit.face_count, 6);
        assert!((u_audit.volume_mm3 - 32_000.0).abs() < 1e-2);
    }

    #[test]
    fn multi_body_fuse_many_and_cut_many_match_exact_volumes() {
        let base = BrepSolid::make_box([100.0, 10.0, 60.0], [-50.0, 0.0, -30.0]).expect("base");
        let v_base = 100.0 * 10.0 * 60.0;

        // 4 cylindrical bosses sitting on top (y = 10..25, R = 8)
        let coords = [(-30.0, -15.0), (30.0, -15.0), (-30.0, 15.0), (30.0, 15.0)];
        let bosses: Vec<BrepSolid> = coords
            .iter()
            .map(|&(x, z)| {
                BrepSolid::make_cylinder(8.0, 15.0, [x, 10.0, z], [0.0, 1.0, 0.0]).expect("boss")
            })
            .collect();
        let boss_refs: Vec<&BrepSolid> = bosses.iter().collect();

        let with_bosses = base.fuse_many(&boss_refs).expect("fuse_many 4 bosses");
        let expected_fused = v_base + 4.0 * std::f64::consts::PI * 64.0 * 15.0;
        let p_fused = with_bosses.mass_properties();
        assert_eq!(p_fused.num_solids, 1);
        assert!(
            (p_fused.volume_mm3 - expected_fused).abs() < 1.0,
            "fuse_many volume mismatch: expected={expected_fused}, got={}",
            p_fused.volume_mm3
        );
        assert!(with_bosses.validate_geometry_report().is_valid);

        // Cut 4 concentric through-holes (R = 4) through both bosses and base plate (height 25 mm)
        let holes: Vec<BrepSolid> = coords
            .iter()
            .map(|&(x, z)| {
                BrepSolid::make_cylinder(4.0, 40.0, [x, -5.0, z], [0.0, 1.0, 0.0]).expect("hole")
            })
            .collect();
        let hole_refs: Vec<&BrepSolid> = holes.iter().collect();

        let final_part = with_bosses.cut_many(&hole_refs).expect("cut_many 4 holes");
        let expected_final = expected_fused - 4.0 * std::f64::consts::PI * 16.0 * 25.0;
        let p_final = final_part.mass_properties();
        assert_eq!(p_final.num_solids, 1);
        assert!(
            (p_final.volume_mm3 - expected_final).abs() < 1.0,
            "cut_many volume mismatch: expected={expected_final}, got={}",
            p_final.volume_mm3
        );
        assert!(final_part.validate_geometry_report().is_valid);

        // Verify batch-fused linear_pattern and circular_pattern preserve exact volumes
        let unit_bar = BrepSolid::make_box([10.0, 10.0, 10.0], [0.0, 0.0, 0.0]).expect("bar");
        let lin_pat = unit_bar
            .linear_pattern(3, 10.0, 2, 10.0)
            .expect("3x2 touching pattern");
        let lp = lin_pat.mass_properties();
        assert_eq!(lp.num_solids, 1);
        assert_eq!(
            lp.num_faces, 6,
            "touching 3x2 pattern should unify to 6 faces"
        );
        assert!((lp.volume_mm3 - 6_000.0).abs() < 1e-2);

        let lug = BrepSolid::make_box([12.0, 8.0, 4.0], [10.0, 0.0, -2.0]).expect("lug");
        let circ_pat = lug
            .circular_pattern([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], 6, 360.0)
            .expect("6x circular pattern");
        let cp = circ_pat.mass_properties();
        assert_eq!(cp.num_solids, 6);
        assert!((cp.volume_mm3 - 6.0 * 12.0 * 8.0 * 4.0).abs() < 1.0);
    }

    #[test]
    fn deep_heal_preserves_volume_and_reduces_redundant_topology() {
        let bx = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).expect("box");
        let m1 = bx.tessellate(0.2, 0.25);
        let top_id = m1
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top face")
            .id;
        let split1 = bx
            .split_face(top_id, &PlaneFrame::right())
            .expect("split top along X=0");

        let m2 = split1.tessellate(0.2, 0.25);
        let bot_id = m2
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] < -0.9)
            .expect("bottom face")
            .id;
        let split2 = split1
            .split_face(bot_id, &PlaneFrame::front())
            .expect("split bottom along Z=0");
        assert_eq!(split2.mass_properties().num_faces, 8);

        let (healed, report) = split2.deep_heal().expect("deep_heal");
        assert!(report.was_valid_before);
        assert!(report.is_valid_after);
        assert!(
            report.error.is_empty(),
            "expected empty error, got: {}",
            report.error
        );
        assert_eq!(report.before_faces, 8);
        assert_eq!(
            report.after_faces, 6,
            "deep_heal must collapse redundant split faces: before={}, after={}",
            report.before_faces, report.after_faces
        );
        assert!(
            report.after_edges < report.before_edges,
            "deep_heal must reduce redundant edges: before={}, after={}",
            report.before_edges,
            report.after_edges
        );
        assert!((report.volume_before - 32_000.0).abs() < 1e-2);
        assert!((report.volume_after - 32_000.0).abs() < 1e-2);
        assert!(healed.validate_geometry_report().is_valid);
    }

    #[test]
    fn direct_edit_delete_faces_removes_through_hole_and_fillet() {
        // 1) Remove a through-hole from a 40x20x40 block
        let block = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).expect("block");
        let hole =
            BrepSolid::make_cylinder(6.0, 40.0, [0.0, -10.0, 0.0], [0.0, 1.0, 0.0]).expect("hole");
        let drilled = block.cut(&hole).expect("drill hole");
        let dmesh = drilled.tessellate(0.2, 0.25);
        let bore_face = dmesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && f.is_internal)
            .expect("internal bore face");

        let healed_block = drilled
            .delete_faces(&[bore_face.id])
            .expect("delete_faces through hole");
        let hb_audit = healed_block.validate_geometry_report();
        assert!(
            hb_audit.is_valid,
            "defeatured block invalid: {:?}",
            hb_audit.issues
        );
        assert_eq!(hb_audit.solid_count, 1);
        assert_eq!(hb_audit.face_count, 6);
        assert!(
            (hb_audit.volume_mm3 - 32_000.0).abs() < 0.5,
            "hole removal must restore exact block volume 32000 mm^3, got {}",
            hb_audit.volume_mm3
        );

        // 2) Remove a single-edge R=3 fillet from a 30x20x30 block
        let box2 = BrepSolid::make_box([30.0, 20.0, 30.0], [0.0, 0.0, 0.0]).expect("box2");
        let b2mesh = box2.tessellate(0.2, 0.25);
        let top_edge = b2mesh
            .edges
            .iter()
            .find(|e| (e.midpoint[1] - 20.0).abs() < 0.1 && e.midpoint[0] > 29.0)
            .expect("top-right edge");
        let filleted = box2.fillet(&[top_edge.id], 3.0).expect("fillet one edge");
        assert!(filleted.mass_properties().volume_mm3 < 18_000.0 - 50.0);

        let fmesh = filleted.tessellate(0.2, 0.25);
        let fillet_face = fmesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical)
            .expect("cylindrical fillet face");
        let unfilleted = filleted
            .delete_faces(&[fillet_face.id])
            .expect("delete_faces fillet");
        let uf_audit = unfilleted.validate_geometry_report();
        assert!(
            uf_audit.is_valid,
            "unfilleted block invalid: {:?}",
            uf_audit.issues
        );
        assert_eq!(uf_audit.face_count, 6);
        assert!(
            (uf_audit.volume_mm3 - 18_000.0).abs() < 0.5,
            "fillet removal must restore exact volume 18000 mm^3, got {}",
            uf_audit.volume_mm3
        );

        // Invalid inputs rejected cleanly
        assert_eq!(
            drilled.delete_faces(&[]).err().expect("empty ids").code,
            KernelErrorCode::InvalidInput
        );
        assert_eq!(
            drilled.delete_faces(&[0]).err().expect("zero id").code,
            KernelErrorCode::InvalidInput
        );
        assert_eq!(
            drilled.delete_faces(&[9999]).err().expect("oob id").code,
            KernelErrorCode::InvalidInput
        );
    }

    #[test]
    fn direct_edit_move_face_pushes_and_pulls_planar_and_cylindrical_faces() {
        // 1) Planar face push (+5 mm) and pull (-5 mm) on 40x20x30 box (V = 24,000 mm^3)
        let bx = BrepSolid::make_box([40.0, 20.0, 30.0], [0.0, 0.0, 0.0]).expect("box");
        let bmesh = bx.tessellate(0.2, 0.25);
        let top_id = bmesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top face")
            .id;

        let pushed = bx.move_face(top_id, 5.0).expect("planar push +5");
        let pp = pushed.mass_properties();
        assert_eq!(pp.num_solids, 1);
        assert_eq!(pp.num_faces, 6);
        assert!(
            (pp.volume_mm3 - 30_000.0).abs() < 0.5,
            "planar push +5 expected 30000 mm^3, got {}",
            pp.volume_mm3
        );
        assert!((pp.bbox_max[1] - 25.0).abs() < 1e-2);
        assert!(pushed.validate_geometry_report().is_valid);

        let pulled = bx.move_face(top_id, -5.0).expect("planar pull -5");
        let pl = pulled.mass_properties();
        assert_eq!(pl.num_solids, 1);
        assert_eq!(pl.num_faces, 6);
        assert!(
            (pl.volume_mm3 - 18_000.0).abs() < 0.5,
            "planar pull -5 expected 18000 mm^3, got {}",
            pl.volume_mm3
        );
        assert!((pl.bbox_max[1] - 15.0).abs() < 1e-2);
        assert!(pulled.validate_geometry_report().is_valid);

        // 2) External & Internal cylindrical faces on a ring (R_out=25, R_in=10, H=20)
        let outer = BrepSolid::make_cylinder(25.0, 20.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("outer cyl");
        let bore = BrepSolid::make_cylinder(10.0, 40.0, [0.0, -10.0, 0.0], [0.0, 1.0, 0.0])
            .expect("bore cyl");
        let ring = outer.cut(&bore).expect("ring");
        let rmesh = ring.tessellate(0.2, 0.25);
        let ext_id = rmesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && !f.is_internal)
            .expect("external cyl face")
            .id;
        let int_id = rmesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && f.is_internal)
            .expect("internal hole face")
            .id;

        // External +3 mm -> R_out = 28, R_in still 10 (must NOT plug bore!)
        let ext_grow = ring.move_face(ext_id, 3.0).expect("ext cyl grow +3");
        let v_ext_grow = std::f64::consts::PI * (28.0_f64.powi(2) - 10.0_f64.powi(2)) * 20.0;
        assert!(
            (ext_grow.mass_properties().volume_mm3 - v_ext_grow).abs() < 2.0,
            "ext cyl grow mismatch: expected={v_ext_grow}, got={}",
            ext_grow.mass_properties().volume_mm3
        );
        assert!(ext_grow.validate_geometry_report().is_valid);

        // External -3 mm -> R_out = 22, R_in still 10
        let ext_shrink = ring.move_face(ext_id, -3.0).expect("ext cyl shrink -3");
        let v_ext_shrink = std::f64::consts::PI * (22.0_f64.powi(2) - 10.0_f64.powi(2)) * 20.0;
        assert!(
            (ext_shrink.mass_properties().volume_mm3 - v_ext_shrink).abs() < 2.0,
            "ext cyl shrink mismatch: expected={v_ext_shrink}, got={}",
            ext_shrink.mass_properties().volume_mm3
        );
        assert!(ext_shrink.validate_geometry_report().is_valid);

        // Internal +2 mm -> pushes hole inward (adds material), R_in = 8, R_out still 25
        let hole_shrink = ring
            .move_face(int_id, 2.0)
            .expect("internal hole shrink +2");
        let v_hole_shrink = std::f64::consts::PI * (25.0_f64.powi(2) - 8.0_f64.powi(2)) * 20.0;
        assert!(
            (hole_shrink.mass_properties().volume_mm3 - v_hole_shrink).abs() < 2.0,
            "internal hole shrink mismatch: expected={v_hole_shrink}, got={}",
            hole_shrink.mass_properties().volume_mm3
        );
        assert!(hole_shrink.validate_geometry_report().is_valid);

        // Internal -2 mm -> pulls hole outward (enlarges hole), R_in = 12, R_out still 25
        let hole_enlarge = ring
            .move_face(int_id, -2.0)
            .expect("internal hole enlarge -2");
        let v_hole_enlarge = std::f64::consts::PI * (25.0_f64.powi(2) - 12.0_f64.powi(2)) * 20.0;
        assert!(
            (hole_enlarge.mass_properties().volume_mm3 - v_hole_enlarge).abs() < 2.0,
            "internal hole enlarge mismatch: expected={v_hole_enlarge}, got={}",
            hole_enlarge.mass_properties().volume_mm3
        );
        assert!(hole_enlarge.validate_geometry_report().is_valid);

        // Invalid inputs rejected
        assert!(bx.move_face(top_id, 0.0).is_err());
        assert!(bx.move_face(top_id, f64::NAN).is_err());
        assert!(bx.move_face(999, 5.0).is_err());
        assert!(ring.move_face(int_id, 10.0).is_err()); // R_new = 0 <= 0.05
    }

    #[test]
    fn direct_edit_split_face_keeps_single_watertight_solid_with_extra_face() {
        let bx = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).expect("box");
        let mesh = bx.tessellate(0.2, 0.25);
        let top_face = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top face");

        let split = bx
            .split_face(top_face.id, &PlaneFrame::right())
            .expect("split top face along X=0");
        let audit = split.validate_geometry_report();
        assert!(
            audit.is_valid,
            "split solid must remain valid: {:?}",
            audit.issues
        );
        assert_eq!(
            audit.solid_count, 1,
            "split_face must keep a single watertight solid"
        );
        assert_eq!(audit.open_shell_count, 0);
        assert_eq!(
            audit.face_count, 7,
            "splitting top face of 6-face box must yield 7 faces, got {}",
            audit.face_count
        );
        assert!(
            (audit.volume_mm3 - 32_000.0).abs() < 1e-2,
            "split_face must preserve exact volume 32000 mm^3, got {}",
            audit.volume_mm3
        );

        // Non-intersecting plane must fail cleanly with InvalidInput
        let far_plane = PlaneFrame::right().offset(500.0);
        let err = bx
            .split_face(top_face.id, &far_plane)
            .err()
            .expect("non-intersecting plane must fail");
        assert_eq!(err.code, KernelErrorCode::InvalidInput);
    }

    #[test]
    fn kernel_stress_near_tangent_cylinders_and_30_chained_booleans() {
        // 1) Near-tangent cylinders (R=10 at x=0 and x=19.9 -> 0.1 mm overlap)
        let c1 =
            BrepSolid::make_cylinder(10.0, 20.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("c1");
        let c2 =
            BrepSolid::make_cylinder(10.0, 20.0, [19.9, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("c2");
        let near_tan = c1
            .fuse(&c2)
            .expect("near-tangent cylinder fuse (0.1 mm overlap)");
        let nt_audit = near_tan.validate_geometry_report();
        assert!(
            nt_audit.is_valid,
            "near-tangent fuse invalid: {:?}",
            nt_audit.issues
        );
        assert_eq!(nt_audit.solid_count, 1);
        let r = 10.0_f64;
        let d = 19.9_f64;
        let lens_area =
            2.0 * r * r * (d / (2.0 * r)).acos() - 0.5 * d * (4.0 * r * r - d * d).sqrt();
        let expected_nt_vol = (2.0 * std::f64::consts::PI * r * r - lens_area) * 20.0;
        assert!(
            (nt_audit.volume_mm3 - expected_nt_vol).abs() < 5.0,
            "near-tangent volume mismatch: expected={expected_nt_vol}, got={}",
            nt_audit.volume_mm3
        );

        // 2) 30 chained sequential Booleans: 15 bosses fused + 15 holes cut on a 180x16x60 plate
        let mut part = BrepSolid::make_box([180.0, 16.0, 60.0], [0.0, 0.0, 0.0]).expect("plate");
        let mut expected_vol = 180.0 * 16.0 * 60.0;
        for i in 0..15 {
            let cx = 12.0 + (i as f64) * 11.0;
            let cz = 15.0 + ((i % 2) as f64) * 30.0;
            let boss =
                BrepSolid::make_cylinder(4.0, 8.0, [cx, 16.0, cz], [0.0, 1.0, 0.0]).expect("boss");
            part = part
                .fuse(&boss)
                .unwrap_or_else(|e| panic!("chained fuse #{i} failed: {e}"));
            expected_vol += std::f64::consts::PI * 16.0 * 8.0;
        }
        for i in 0..15 {
            let cx = 12.0 + (i as f64) * 11.0;
            let cz = 15.0 + ((i % 2) as f64) * 30.0;
            let hole =
                BrepSolid::make_cylinder(2.0, 40.0, [cx, -5.0, cz], [0.0, 1.0, 0.0]).expect("hole");
            part = part
                .cut(&hole)
                .unwrap_or_else(|e| panic!("chained cut #{i} failed: {e}"));
            expected_vol -= std::f64::consts::PI * 4.0 * 24.0;
        }

        let chain_audit = part.validate_geometry_report();
        assert!(
            chain_audit.is_valid,
            "30 chained booleans produced invalid geometry: {:?}",
            chain_audit.issues
        );
        assert_eq!(chain_audit.solid_count, 1);
        assert_eq!(chain_audit.open_shell_count, 0);
        let rel_err = (chain_audit.volume_mm3 - expected_vol).abs() / expected_vol;
        assert!(
            rel_err < 1e-3,
            "30 chained booleans volume mismatch: expected={expected_vol}, got={}, rel_err={rel_err}",
            chain_audit.volume_mm3
        );
    }

    #[test]
    fn adjacency_hash_is_deterministic_and_distinguishes_non_symmetric_faces() {
        // Non-symmetric 40x20x30 box with a hole punched through the +X face only
        // (blind bore from X=40 to X=25) so +X, -X, +Y, +Z faces all have distinct neighborhoods.
        let bx = BrepSolid::make_box([40.0, 20.0, 30.0], [0.0, 0.0, 0.0]).expect("box");
        let pocket = BrepSolid::make_cylinder(4.0, 20.0, [25.0, 10.0, 15.0], [1.0, 0.0, 0.0])
            .expect("blind pocket");
        let part = bx.cut(&pocket).expect("cut blind pocket");

        let m1 = part.tessellate(0.2, 0.25);
        let m2 = part.tessellate(0.2, 0.25);
        assert_eq!(m1.faces.len(), m2.faces.len());
        for (a, b) in m1.faces.iter().zip(m2.faces.iter()) {
            assert_ne!(a.adjacency_hash, 0, "adjacency_hash must be non-zero");
            assert_eq!(
                a.adjacency_hash, b.adjacency_hash,
                "adjacency_hash must be deterministic across tessellations"
            );
        }

        let f_pos_x = m1
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[0] > 0.9 && f.centroid[0] > 39.0)
            .expect("+X face (with hole)");
        let f_neg_x = m1
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[0] < -0.9 && f.centroid[0] < 1.0)
            .expect("-X face (solid)");
        let f_pos_y = m1
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("+Y face");
        let f_pos_z = m1
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[2] > 0.9)
            .expect("+Z face");

        assert_ne!(
            f_pos_x.adjacency_hash, f_neg_x.adjacency_hash,
            "+X face (adjacent to bore) and -X face must have distinct adjacency hashes"
        );
        assert_ne!(
            f_pos_y.adjacency_hash, f_pos_z.adjacency_hash,
            "+Y (40x30) and +Z (40x20) faces must have distinct adjacency hashes"
        );
        assert_ne!(
            f_neg_x.adjacency_hash, f_pos_y.adjacency_hash,
            "-X (30x20) and +Y (40x30) faces must have distinct adjacency hashes"
        );
    }

    #[test]
    fn iges_export_and_import_roundtrip_preserves_volume() {
        let bx = BrepSolid::make_box([40.0, 25.0, 30.0], [0.0, 0.0, 0.0]).expect("box");
        let bore =
            BrepSolid::make_cylinder(6.0, 40.0, [20.0, -5.0, 15.0], [0.0, 1.0, 0.0]).expect("bore");
        let part = bx.cut(&bore).expect("cut bore");
        let v_orig = part.mass_properties().volume_mm3;

        let tmp = std::env::temp_dir().join("hainbuch_v45_iges_roundtrip.igs");
        part.export_iges(&tmp).expect("export iges");
        let reimported = BrepSolid::import_iges(&tmp).expect("import iges");
        let _ = std::fs::remove_file(&tmp);

        let v_back = reimported.mass_properties().volume_mm3;
        assert!(
            (v_orig - v_back).abs() / v_orig < 1e-3,
            "IGES roundtrip volume mismatch: orig={v_orig}, back={v_back}"
        );
    }

    #[test]
    fn brep_export_and_import_roundtrip_preserves_volume() {
        let flange = BrepSolid::extrude_circle(PlaneFrame::top(), [0.0, 0.0], 35.0, 18.0, false)
            .expect("flange");
        let bore = BrepSolid::extrude_circle(PlaneFrame::top(), [0.0, 0.0], 12.0, 30.0, true)
            .expect("bore");
        let part = flange.cut(&bore).expect("cut");
        let v_orig = part.mass_properties().volume_mm3;

        let tmp = std::env::temp_dir().join("hainbuch_v45_brep_roundtrip.brep");
        part.export_brep(&tmp).expect("export brep");
        let reimported = BrepSolid::import_brep(&tmp).expect("import brep");
        let _ = std::fs::remove_file(&tmp);

        let v_back = reimported.mass_properties().volume_mm3;
        assert!(
            (v_orig - v_back).abs() / v_orig < 1e-6,
            "BREP roundtrip volume mismatch: orig={v_orig}, back={v_back}"
        );
    }

    #[test]
    fn stl_export_and_import_roundtrip_recovers_watertight_solid() {
        let bx = BrepSolid::make_box([30.0, 20.0, 15.0], [0.0, 0.0, 0.0]).expect("box");
        let v_orig = bx.mass_properties().volume_mm3;

        let tmp = std::env::temp_dir().join("hainbuch_v45_stl_roundtrip.stl");
        bx.export_stl(&tmp, 0.1).expect("export stl");
        let reimported = BrepSolid::import_stl(&tmp).expect("import watertight stl");
        let _ = std::fs::remove_file(&tmp);

        let v_back = reimported.mass_properties().volume_mm3;
        assert!(
            (v_orig - v_back).abs() / v_orig < 1e-3,
            "STL roundtrip volume mismatch: orig={v_orig}, back={v_back}"
        );

        // Verify open (single-triangle) non-watertight STL is rejected with E_INVALID_INPUT
        let open_stl = std::env::temp_dir().join("hainbuch_v45_open_mesh.stl");
        std::fs::write(
            &open_stl,
            "solid open\n  facet normal 0 0 1\n    outer loop\n      vertex 0 0 0\n      vertex 10 0 0\n      vertex 0 10 0\n    endloop\n  endfacet\nendsolid open\n",
        )
        .expect("write open stl");
        let err = BrepSolid::import_stl(&open_stl)
            .err()
            .expect("open STL must be rejected");
        let _ = std::fs::remove_file(&open_stl);
        assert_eq!(err.code, KernelErrorCode::InvalidInput);
        assert!(
            err.message.contains("watertight"),
            "expected watertight error message, got: {}",
            err.message
        );
    }

    #[test]
    fn obj_and_gltf_export_produce_valid_geometry_files() {
        let bx = BrepSolid::make_box([25.0, 15.0, 10.0], [0.0, 0.0, 0.0]).expect("box");

        let obj_path = std::env::temp_dir().join("hainbuch_v45_test.obj");
        bx.export_obj(&obj_path).expect("export obj");
        let obj_text = std::fs::read_to_string(&obj_path).expect("read obj");
        let _ = std::fs::remove_file(&obj_path);
        assert!(obj_text.starts_with("# Hainbuch CAD OBJ Export"));
        assert!(obj_text.lines().any(|l| l.starts_with("v ")));
        assert!(obj_text.lines().any(|l| l.starts_with("vn ")));
        assert!(obj_text
            .lines()
            .any(|l| l.starts_with("f ") && l.contains("//")));

        let gltf_path = std::env::temp_dir().join("hainbuch_v45_test.gltf");
        bx.export_gltf(&gltf_path).expect("export gltf");
        let gltf_text = std::fs::read_to_string(&gltf_path).expect("read gltf");
        let _ = std::fs::remove_file(&gltf_path);
        assert!(gltf_text.contains("\"version\": \"2.0\""));
        assert!(gltf_text.contains("\"generator\": \"Hainbuch CAD\""));
        assert!(gltf_text.contains("data:application/octet-stream;base64,"));
        assert!(gltf_text.contains("\"POSITION\": 1"));
        assert!(gltf_text.contains("\"NORMAL\": 2"));
        assert!(gltf_text.contains("\"pbrMetallicRoughness\""));
        assert!(gltf_text.contains("\"scale\": [0.001, 0.001, 0.001]"));
        assert!(gltf_text.contains("\"min\": [0, 0, 0]"));
        assert!(gltf_text.contains("\"max\": [25, 15, 10]"));
    }

    #[test]
    fn export_gltf_writes_exact_f32_bounds_and_meter_scale() {
        // Use fractional dimensions + curved cylinder so tessellated f32 vertices are
        // non-integers whose exact f32 representations differ from `{:.6}` truncation.
        let cyl = BrepSolid::make_cylinder(
            7.1234567,
            13.9876543,
            [0.3333333, -1.7777777, 0.1234567],
            [0.0, 0.0, 1.0],
        )
        .expect("cylinder");

        let gltf_path = std::env::temp_dir().join("hainbuch_v46_gltf_exact_bounds.gltf");
        cyl.export_gltf(&gltf_path).expect("export gltf");
        let gltf_text = std::fs::read_to_string(&gltf_path).expect("read gltf");
        let _ = std::fs::remove_file(&gltf_path);

        assert!(
            gltf_text.contains("\"scale\": [0.001, 0.001, 0.001]"),
            "glTF node must include mm->m scale [0.001, 0.001, 0.001]"
        );

        // Extract base64 payload
        let uri_prefix = "\"uri\": \"data:application/octet-stream;base64,";
        let uri_start = gltf_text.find(uri_prefix).expect("base64 uri") + uri_prefix.len();
        let uri_end = gltf_text[uri_start..].find('"').expect("uri end") + uri_start;
        let b64 = &gltf_text[uri_start..uri_end];

        let decode_b64 = |s: &str| -> Vec<u8> {
            let val = |b: u8| -> Option<u8> {
                match b {
                    b'A'..=b'Z' => Some(b - b'A'),
                    b'a'..=b'z' => Some(b - b'a' + 26),
                    b'0'..=b'9' => Some(b - b'0' + 52),
                    b'+' => Some(62),
                    b'/' => Some(63),
                    _ => None,
                }
            };
            let bytes = s.as_bytes();
            let mut out = Vec::with_capacity(bytes.len() * 3 / 4);
            let mut i = 0;
            while i + 3 < bytes.len() {
                let a = val(bytes[i]).unwrap();
                let b = val(bytes[i + 1]).unwrap();
                out.push((a << 2) | (b >> 4));
                if bytes[i + 2] != b'=' {
                    let c = val(bytes[i + 2]).unwrap();
                    out.push((b << 4) | (c >> 2));
                    if bytes[i + 3] != b'=' {
                        let d = val(bytes[i + 3]).unwrap();
                        out.push((c << 6) | d);
                    }
                }
                i += 4;
            }
            out
        };

        let bin = decode_b64(b64);

        // Parse bufferView 1 (POSITION) byteOffset and byteLength
        let parse_u64_after = |hay: &str, key: &str| -> usize {
            let idx = hay.find(key).expect(key) + key.len();
            let rest = hay[idx..].trim_start();
            let end = rest
                .find(|c: char| !c.is_ascii_digit())
                .unwrap_or(rest.len());
            rest[..end].parse::<usize>().expect("parse usize")
        };
        let bv1_line = gltf_text
            .lines()
            .find(|l| l.contains("\"target\": 34962"))
            .expect("POSITION bufferView");
        let pos_offset = parse_u64_after(bv1_line, "\"byteOffset\":");
        let pos_len = parse_u64_after(bv1_line, "\"byteLength\":");
        let pos_bytes = &bin[pos_offset..pos_offset + pos_len];

        let mut buf_min = [f32::INFINITY; 3];
        let mut buf_max = [f32::NEG_INFINITY; 3];
        for v in pos_bytes.as_chunks::<12>().0 {
            let x = f32::from_le_bytes([v[0], v[1], v[2], v[3]]);
            let y = f32::from_le_bytes([v[4], v[5], v[6], v[7]]);
            let z = f32::from_le_bytes([v[8], v[9], v[10], v[11]]);
            buf_min[0] = buf_min[0].min(x);
            buf_min[1] = buf_min[1].min(y);
            buf_min[2] = buf_min[2].min(z);
            buf_max[0] = buf_max[0].max(x);
            buf_max[1] = buf_max[1].max(y);
            buf_max[2] = buf_max[2].max(z);
        }

        // Parse POSITION accessor min and max arrays
        let acc1_line = gltf_text
            .lines()
            .find(|l| l.contains("\"bufferView\": 1"))
            .expect("POSITION accessor");
        let parse_vec3_f64 = |line: &str, key: &str| -> [f64; 3] {
            let s = line.find(key).expect(key) + key.len();
            let lb = line[s..].find('[').expect("[") + s + 1;
            let rb = line[lb..].find(']').expect("]") + lb;
            let parts: Vec<f64> = line[lb..rb]
                .split(',')
                .map(|p| p.trim().parse::<f64>().expect("f64"))
                .collect();
            assert_eq!(parts.len(), 3);
            [parts[0], parts[1], parts[2]]
        };
        let json_min = parse_vec3_f64(acc1_line, "\"min\":");
        let json_max = parse_vec3_f64(acc1_line, "\"max\":");

        for k in 0..3 {
            assert_eq!(
                json_min[k].to_bits(),
                f64::from(buf_min[k]).to_bits(),
                "POSITION min[{k}] f64 mismatch (Khronos validator): json={} vs buf_f64={}",
                json_min[k],
                f64::from(buf_min[k])
            );
            assert_eq!(
                json_max[k].to_bits(),
                f64::from(buf_max[k]).to_bits(),
                "POSITION max[{k}] f64 mismatch (Khronos validator): json={} vs buf_f64={}",
                json_max[k],
                f64::from(buf_max[k])
            );
        }
    }

    #[test]
    fn import_stl_scaled_inch_to_mm_scales_volume_and_rejects_invalid_scales() {
        // 2 in x 1 in x 0.5 in box => 1.0 in^3
        let inch_box = BrepSolid::make_box([2.0, 1.0, 0.5], [0.0, 0.0, 0.0]).expect("inch box");
        let v_in3 = inch_box.mass_properties().volume_mm3;

        let tmp = std::env::temp_dir().join("hainbuch_v46_stl_inch_scaled.stl");
        inch_box.export_stl(&tmp, 0.05).expect("export inch stl");

        // Reject non-finite, zero, negative, and out-of-range scales
        for bad_scale in [
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            -25.4,
            0.0,
            1e-5,
            1e5,
        ] {
            let err = BrepSolid::import_stl_scaled(&tmp, bad_scale)
                .err()
                .expect("invalid scale_factor must be rejected");
            assert_eq!(
                err.code,
                KernelErrorCode::InvalidInput,
                "expected InvalidInput for scale={bad_scale}, got {:?}",
                err.code
            );
        }

        // Scale inches -> mm (25.4): volume must scale by 25.4^3
        let mm_solid =
            BrepSolid::import_stl_scaled(&tmp, 25.4).expect("import scaled stl (inch -> mm)");
        let _ = std::fs::remove_file(&tmp);

        let props = mm_solid.mass_properties();
        let expected_vol = v_in3 * 25.4_f64.powi(3);
        assert!(
            (props.volume_mm3 - expected_vol).abs() / expected_vol < 1e-3,
            "scaled STL volume mismatch: got={}, expected={expected_vol}",
            props.volume_mm3
        );
        let dx = props.bbox_max[0] - props.bbox_min[0];
        let dy = props.bbox_max[1] - props.bbox_min[1];
        let dz = props.bbox_max[2] - props.bbox_min[2];
        assert!((dx - 50.8).abs() < 0.05, "dx={dx}");
        assert!((dy - 25.4).abs() < 0.05, "dy={dy}");
        assert!((dz - 12.7).abs() < 0.05, "dz={dz}");
    }

    #[test]
    fn step_export_transliterates_german_umlauts_to_strict_ascii() {
        let bx = BrepSolid::make_box([20.0, 20.0, 10.0], [0.0, 0.0, 0.0]).expect("box");
        let tmp = std::env::temp_dir().join("hainbuch_v46_umlaut_step.step");
        let parts = [AssemblyStepPart {
            name: "Spannhülse_Größe_ÄÖÜ_ß".to_string(),
            solid: &bx,
            rgba: [0.6, 0.65, 0.7, 1.0],
        }];
        BrepSolid::export_assembly_step(&tmp, "Baugruppe_Übersicht", &parts)
            .expect("export umlaut assembly step");
        let step_text = std::fs::read_to_string(&tmp).expect("read step");
        let _ = std::fs::remove_file(&tmp);

        assert!(
            step_text.contains("Baugruppe_Uebersicht"),
            "expected transliterated assembly name in STEP"
        );
        assert!(
            step_text.contains("Spannhuelse_Groesse_AeOeUe_ss"),
            "expected transliterated part name in STEP"
        );
        assert!(
            step_text.is_ascii(),
            "STEP AP214 output must remain strict ASCII"
        );
    }

    #[test]
    fn wave4_midplane_handles_antiparallel_parallel_and_nan_u_axis() {
        // 1) Parallel planes
        let top0 = PlaneFrame::top();
        let top40 = PlaneFrame::top().offset(40.0);
        let mp_par = PlaneFrame::midplane(&top0, &top40).expect("parallel midplane");
        assert!((mp_par.origin[1] - 20.0).abs() < 1e-9);
        assert!(mp_par.u_axis.iter().all(|v| v.is_finite()));
        assert!(mp_par.v_axis.iter().all(|v| v.is_finite()));
        assert!(mp_par.normal.iter().all(|v| v.is_finite()));

        // 2) Anti-parallel planes (top normal +Y vs bottom normal -Y)
        let bot40 = PlaneFrame {
            origin: [0.0, 40.0, 0.0],
            ..PlaneFrame::bottom()
        };
        let mp_anti = PlaneFrame::midplane(&top0, &bot40).expect("anti-parallel midplane");
        assert!((mp_anti.origin[1] - 20.0).abs() < 1e-9);
        assert!(mp_anti.normal[1].abs() > 0.999999);
        let u = DVec3::from_array(mp_anti.u_axis);
        let v = DVec3::from_array(mp_anti.v_axis);
        let n = DVec3::from_array(mp_anti.normal);
        assert!(u.is_finite() && v.is_finite() && n.is_finite());
        assert!((u.length() - 1.0).abs() < 1e-9);
        assert!((v.length() - 1.0).abs() < 1e-9);
        assert!(u.dot(n).abs() < 1e-9);
        assert!(v.dot(n).abs() < 1e-9);
        assert!(u.dot(v).abs() < 1e-9);

        // 3) NaN / Inf u_axis must NOT poison midplane u_axis/v_axis
        let nan_u_a = PlaneFrame {
            u_axis: [f64::NAN, 0.0, 0.0],
            ..top0
        };
        let nan_u_b = PlaneFrame {
            u_axis: [f64::INFINITY, 0.0, 0.0],
            ..bot40
        };
        let mp_clean =
            PlaneFrame::midplane(&nan_u_a, &nan_u_b).expect("midplane recovers from NaN u_axis");
        let uc = DVec3::from_array(mp_clean.u_axis);
        let vc = DVec3::from_array(mp_clean.v_axis);
        let nc = DVec3::from_array(mp_clean.normal);
        assert!(uc.is_finite() && vc.is_finite() && nc.is_finite());
        assert!((uc.length() - 1.0).abs() < 1e-9);
        assert!((vc.length() - 1.0).abs() < 1e-9);
        assert!(uc.dot(nc).abs() < 1e-9);
        assert!(vc.dot(nc).abs() < 1e-9);

        // 4) Degenerate / NaN normals must return None cleanly
        let zero_n = PlaneFrame {
            normal: [0.0, 0.0, 0.0],
            ..top0
        };
        let nan_n = PlaneFrame {
            normal: [f64::NAN, 1.0, 0.0],
            ..top0
        };
        assert!(PlaneFrame::midplane(&zero_n, &top40).is_none());
        assert!(PlaneFrame::midplane(&top0, &nan_n).is_none());
    }

    #[test]
    fn wave4_boolean_finalize_unify_and_per_solid_volume_guards() {
        // 1) Coplanar boolean fuse exercises finalize_boolean_result + unify_same_domain_guarded(known_v_old):
        //    adjacent identical 20x20x20 cubes should unify cleanly while preserving exact volume (16_000 mm^3)
        let left = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("left");
        let right = BrepSolid::make_box([20.0, 20.0, 20.0], [20.0, 0.0, 0.0]).expect("right");
        let fused = left.fuse(&right).expect("coplanar fuse");
        let props = fused.mass_properties();
        assert!(
            (props.volume_mm3 - 16_000.0).abs() < 1e-3,
            "unexpected fused volume: {}",
            props.volume_mm3
        );
        // UnifySameDomain should merge coplanar faces back to 6 faces on the 40x20x20 prism
        let mesh = fused.tessellate(0.2, 0.25);
        assert_eq!(
            mesh.faces.len(),
            6,
            "coplanar fused box should unify to 6 faces"
        );

        // 2) Multi-solid cut (splitting a bar into two disjoint positive solids) passes per-solid volume checks
        let bar = BrepSolid::make_box([60.0, 10.0, 10.0], [0.0, 0.0, 0.0]).expect("bar");
        let slot = BrepSolid::make_box([10.0, 20.0, 20.0], [25.0, -5.0, -5.0]).expect("slot");
        let split = bar.cut(&slot).expect("split cut produces two valid solids");
        let split_vol = split.mass_properties().volume_mm3;
        assert!(
            (split_vol - 5_000.0).abs() < 1e-2,
            "split bar volume should be 5000 mm^3, got {split_vol}"
        );

        // 3) Degenerate empty cut (cutting a solid completely away) is cleanly rejected
        let full_cover =
            BrepSolid::make_box([80.0, 30.0, 30.0], [-10.0, -10.0, -10.0]).expect("cover");
        let err = bar
            .cut(&full_cover)
            .err()
            .expect("empty boolean cut must fail cleanly");
        assert!(
            matches!(
                err.code,
                KernelErrorCode::NoSolid
                    | KernelErrorCode::ZeroVolume
                    | KernelErrorCode::OperationFailed
            ),
            "unexpected error code for empty cut: {:?}",
            err.code
        );

        // 4) Draft angle works cleanly on valid solid and rejects invalid angles/planes
        let drafted = left
            .draft(PlaneFrame::top(), 5.0)
            .expect("valid 5-deg draft on box");
        assert!(drafted.mass_properties().volume_mm3 > 1000.0);
        assert!(left.draft(PlaneFrame::top(), 89.0).is_err());
        assert!(left.draft(PlaneFrame::top(), f64::NAN).is_err());
    }

    #[test]
    fn wave4_tilted_circle_projection_uses_strict_normal_threshold() {
        // Cylinder along +Y with radius 25 mm, height 20 mm -> top face is circular in XZ plane (normal +Y).
        let cyl = BrepSolid::extrude_circle(PlaneFrame::top(), [0.0, 0.0], 25.0, 20.0, false)
            .expect("cylinder");
        let mesh = cyl.tessellate(0.2, 0.25);
        let top_face = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.99 && f.centroid[1] > 19.0)
            .expect("top circular face");

        // 1) Coplanar projection (0° tilt, dot == 1.0 > 0.999999) -> exact analytical Circle
        let coplanar_curves =
            cyl.project_face_boundary_2d(top_face.id, PlaneFrame::top().offset(20.0));
        assert!(
            coplanar_curves
                .iter()
                .any(|c| matches!(c, ProjectedCurve2D::Circle { radius, .. } if (*radius - 25.0).abs() < 1e-4)),
            "coplanar circular face must project as exact Circle, got {coplanar_curves:?}"
        );

        // 2) Slightly tilted plane (5° tilt -> cos(5°) ≈ 0.9962, previously > 0.99 but now <= 0.999999!):
        //    must project as discretized ellipse polyline (Line segments), NOT a distorted Circle!
        let tilted_plane = PlaneFrame::top().offset(20.0).rotated_around_u(5.0);
        let tilted_curves = cyl.project_face_boundary_2d(top_face.id, tilted_plane);
        assert!(
            !tilted_curves.is_empty(),
            "5-deg tilted circle projection must produce polyline segments"
        );
        assert!(
            tilted_curves
                .iter()
                .all(|c| matches!(c, ProjectedCurve2D::Line { .. })),
            "5-deg tilted circle must discretize as ellipse polyline, not distorted Circle: {tilted_curves:?}"
        );
        // Verify minor axis foreshortening matches cos(5°) * 25 mm
        let mut max_v = 0.0_f64;
        for c in &tilted_curves {
            if let ProjectedCurve2D::Line { start, end } = *c {
                max_v = max_v.max(start[1].abs()).max(end[1].abs());
            }
        }
        let expected_minor = 25.0 * 5.0_f64.to_radians().cos();
        assert!(
            (max_v - expected_minor).abs() < 0.15,
            "tilted circle projected minor semi-axis {max_v} should match cos(5°)*25={expected_minor}"
        );
    }

    #[test]
    fn v481_u32_max_ids_and_invalid_fillet_chamfer_rejected() {
        let bx = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("box");

        // u32::MAX must never wrap to -1 <= map.Extent() in any face/edge ID lookup
        let err = bx
            .delete_faces(&[u32::MAX])
            .err()
            .expect("delete_faces(u32::MAX) must fail");
        assert_eq!(err.code, KernelErrorCode::InvalidInput);

        let err = bx
            .move_face(u32::MAX, 2.0)
            .err()
            .expect("move_face(u32::MAX) must fail");
        assert_eq!(err.code, KernelErrorCode::InvalidInput);

        let err = bx
            .split_face(u32::MAX, &PlaneFrame::top().offset(10.0))
            .err()
            .expect("split_face(u32::MAX) must fail");
        assert_eq!(err.code, KernelErrorCode::InvalidInput);

        let err = bx
            .fillet(&[u32::MAX], 1.0)
            .err()
            .expect("fillet(u32::MAX) must fail");
        assert_eq!(err.code, KernelErrorCode::InvalidInput);

        let err = bx
            .chamfer(&[u32::MAX], 1.0)
            .err()
            .expect("chamfer(u32::MAX) must fail");
        assert_eq!(err.code, KernelErrorCode::InvalidInput);

        let err = bx
            .chamfer_two_dist(&[u32::MAX], 1.0, 2.0)
            .err()
            .expect("chamfer_two_dist(u32::MAX) must fail");
        assert_eq!(err.code, KernelErrorCode::InvalidInput);

        let err = bx
            .shell(&[u32::MAX], 1.0)
            .err()
            .expect("shell(u32::MAX) must fail");
        assert_eq!(err.code, KernelErrorCode::InvalidInput);

        assert!(bx.planar_face_frame(u32::MAX).is_none());
        assert!(bx.cylindrical_face_tangent(u32::MAX, 0.0).is_none());
        assert!(bx.measure_faces_distance(u32::MAX, 1).is_none());
        assert!(bx.measure_faces_distance(1, u32::MAX).is_none());
        assert!(bx
            .project_face_boundary_2d(u32::MAX, PlaneFrame::top())
            .is_empty());
        assert!(bx
            .project_edges_to_plane_2d(&[u32::MAX], PlaneFrame::top())
            .is_empty());

        // Out-of-bounds / invalid-only fillet & chamfer must return Err (never silent no-op)
        let err = bx
            .fillet(&[0, 99999], 1.0)
            .err()
            .expect("invalid-only fillet must fail");
        assert_eq!(err.code, KernelErrorCode::InvalidInput);

        let err = bx
            .chamfer(&[0, 99999], 1.0)
            .err()
            .expect("invalid-only chamfer must fail");
        assert_eq!(err.code, KernelErrorCode::InvalidInput);
    }

    #[test]
    fn v481_midplane_non_parallel_lies_on_intersection_line_at_45_deg() {
        // Two orthogonal cube faces: X = 10 (normal +X) and Y = 20 (normal +Y)
        let plane_x = PlaneFrame {
            origin: [10.0, 3.0, 4.0],
            ..PlaneFrame::right()
        };
        let plane_y = PlaneFrame {
            origin: [-5.0, 20.0, 12.0],
            ..PlaneFrame::top()
        };
        let mp = PlaneFrame::midplane(&plane_x, &plane_y).expect("orthogonal midplane");

        // Origin MUST lie ON BOTH planes (intersection line X=10, Y=20) with Z = avg(4, 12) = 8
        assert!(
            (mp.origin[0] - 10.0).abs() < 1e-9,
            "midplane origin.x must lie on X=10, got {:?}",
            mp.origin
        );
        assert!(
            (mp.origin[1] - 20.0).abs() < 1e-9,
            "midplane origin.y must lie on Y=20, got {:?}",
            mp.origin
        );
        assert!(
            (mp.origin[2] - 8.0).abs() < 1e-9,
            "midplane origin.z should match midpoint projection Z=8, got {:?}",
            mp.origin
        );

        let n = DVec3::from_array(mp.normal);
        let u = DVec3::from_array(mp.u_axis);
        let v = DVec3::from_array(mp.v_axis);
        let cos45 = std::f64::consts::FRAC_1_SQRT_2;
        assert!(
            (n.dot(DVec3::X) - cos45).abs() < 1e-9 && (n.dot(DVec3::Y) - cos45).abs() < 1e-9,
            "midplane normal must bisect +X and +Y at 45 deg, got {n:?}"
        );
        assert!((u.length() - 1.0).abs() < 1e-9);
        assert!((v.length() - 1.0).abs() < 1e-9);
        assert!((n.length() - 1.0).abs() < 1e-9);
        assert!((u.cross(v) - n).length() < 1e-9);

        // Non-orthogonal angled planes (60 deg dihedral)
        let tilted = PlaneFrame::top().offset(15.0).rotated_around_u(60.0);
        let mp2 = PlaneFrame::midplane(&plane_x, &tilted).expect("angled midplane");
        let o2 = DVec3::from_array(mp2.origin);
        let na = DVec3::from_array(plane_x.normal);
        let nb = DVec3::from_array(tilted.normal);
        let n2 = DVec3::from_array(mp2.normal);
        assert!(
            na.dot(o2 - DVec3::from_array(plane_x.origin)).abs() < 1e-8,
            "angled midplane origin must lie on plane A"
        );
        assert!(
            nb.dot(o2 - DVec3::from_array(tilted.origin)).abs() < 1e-8,
            "angled midplane origin must lie on plane B"
        );
        assert!(
            (na.dot(n2) - nb.dot(n2)).abs() < 1e-9,
            "angled midplane normal must equally bisect both normals"
        );
    }

    #[test]
    fn v481_partial_circular_pattern_uses_count_minus_one_spacing() {
        // Place a 4x4x4 lug centered at (20, 2, 0) and pattern 3x over 180 deg around +Y:
        // must land at 0 deg (+20, 2, 0), 90 deg (0, 2, -20), and 180 deg (-20, 2, 0).
        let lug = BrepSolid::make_box([4.0, 4.0, 4.0], [18.0, 0.0, -2.0]).expect("lug");
        let pat = lug
            .circular_pattern([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], 3, 180.0)
            .expect("partial 180-deg circular pattern");
        let props = pat.mass_properties();
        assert_eq!(props.num_solids, 3);
        assert!(
            (props.bbox_min[0] - (-22.0)).abs() < 1e-2 && (props.bbox_max[0] - 22.0).abs() < 1e-2,
            "180-deg 3-count pattern must span X=[-22, +22] (count-1 spacing), got bbox X=[{}, {}]",
            props.bbox_min[0],
            props.bbox_max[0]
        );
        let inside =
            pat.classify_points_in_solid(&[[20.0, 2.0, 0.0], [0.0, 2.0, -20.0], [-20.0, 2.0, 0.0]]);
        assert_eq!(
            inside,
            vec![true, true, true],
            "all 3 instances must lie at 0, 90, 180 deg"
        );
    }

    #[test]
    fn v481_move_face_bore_preserves_coaxial_pin_knurl_cap_and_xcaf_shared_tshape() {
        // 1) Concentric assembly body: base disc (R=25, y=-5..0) + outer ring (R=10..25, y=0..20)
        //    + inner coaxial pin (R=4, y=0..20). Expanding bore R=10 -> 13 must preserve the pin!
        let base =
            BrepSolid::make_cylinder(25.0, 5.0, [0.0, -5.0, 0.0], [0.0, 1.0, 0.0]).expect("base");
        let outer =
            BrepSolid::make_cylinder(25.0, 20.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("outer");
        let bore =
            BrepSolid::make_cylinder(10.0, 24.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).expect("bore");
        let ring = outer.cut(&bore).expect("ring");
        let pin =
            BrepSolid::make_cylinder(4.0, 20.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("pin");
        let body = base.fuse_many(&[&ring, &pin]).expect("body with pin");

        let mesh = body.tessellate(0.25, 0.3);
        let bore_face = mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && f.is_internal && (f.radius_mm - 10.0).abs() < 0.2)
            .expect("internal bore face R=10");

        let expanded = body
            .move_face(bore_face.id, -3.0)
            .expect("expand internal bore to R=13");
        let pin_check = expanded.classify_points_in_solid(&[[0.0, 10.0, 0.0], [11.5, 10.0, 0.0]]);
        assert_eq!(
            pin_check,
            vec![true, false],
            "coaxial inner pin must survive bore expansion while R=11.5 is cleared"
        );
        let expected_vol = std::f64::consts::PI * 25.0_f64.powi(2) * 5.0
            + std::f64::consts::PI * (25.0_f64.powi(2) - 13.0_f64.powi(2)) * 20.0
            + std::f64::consts::PI * 4.0_f64.powi(2) * 20.0;
        let actual_vol = expanded.mass_properties().volume_mm3;
        assert!(
            (actual_vol - expected_vol).abs() < 5.0,
            "expanded bore + preserved pin volume mismatch: expected={expected_vol}, got={actual_vol}"
        );
        assert!(expanded.validate_geometry_report().is_valid);

        // 2) Knurl helix turn cap (> 200 turns) cleanly rejected without DoS
        let small_cyl =
            BrepSolid::make_cylinder(2.0, 20.0, [0.0; 3], [0.0, 1.0, 0.0]).expect("small cylinder");
        let knurl_err = small_cyl
            .apply_knurl([0.0; 3], [0.0, 1.0, 0.0], 4.0, 5000.0, 1.0, 0.3, 1)
            .err()
            .expect("excessive helical knurl turns must be rejected");
        assert_eq!(knurl_err.code, KernelErrorCode::InvalidInput);

        // 3) XCAF assembly STEP export with two parts sharing identical BrepSolid (same TShape)
        //    must keep both distinct names without overwriting each other!
        let shared = BrepSolid::make_box([10.0, 10.0, 10.0], [0.0, 0.0, 0.0]).expect("shared box");
        let tmp_path = std::env::temp_dir().join(format!(
            "hainbuch_v481_shared_tshape_{}.step",
            std::process::id()
        ));
        let parts = [
            AssemblyStepPart {
                solid: &shared,
                name: "Left_Jaw_Alpha".to_string(),
                rgba: [0.9, 0.1, 0.1, 1.0],
            },
            AssemblyStepPart {
                solid: &shared,
                name: "Right_Jaw_Beta".to_string(),
                rgba: [0.1, 0.2, 0.9, 1.0],
            },
        ];
        BrepSolid::export_assembly_step(&tmp_path, "Shared_TShape_Asm", &parts)
            .expect("shared TShape assembly STEP export");
        let step_text = std::fs::read_to_string(&tmp_path).expect("read exported STEP");
        let _ = std::fs::remove_file(&tmp_path);
        assert!(
            step_text.contains("Left_Jaw_Alpha") && step_text.contains("Right_Jaw_Beta"),
            "XCAF assembly STEP must preserve both distinct names for shared TShape parts"
        );
    }

    #[test]
    fn extrude_ellipse_on_frame_matches_exact_analytical_volume() {
        // Case 1: rx > ry on Top plane, asymmetric extrusion
        let frame_top = PlaneFrame::top();
        let rx1 = 24.0;
        let ry1 = 12.0;
        let h1 = 15.0;
        let solid1 =
            BrepSolid::extrude_ellipse_on_frame(&frame_top, 0.0, 0.0, rx1, ry1, 0.0, h1, false)
                .expect("extrude ellipse rx > ry");
        assert!(solid1.validate_geometry_report().is_valid);
        let mp1 = solid1.mass_properties();
        assert_eq!(mp1.num_solids, 1);
        let expected1 = std::f64::consts::PI * rx1 * ry1 * h1;
        let rel_err1 = (mp1.volume_mm3 - expected1).abs() / expected1;
        assert!(
            rel_err1 < 1e-3,
            "ellipse (rx > ry) volume mismatch: expected={expected1}, got={}, rel_err={rel_err1}",
            mp1.volume_mm3
        );
        assert!((mp1.bbox_min[1] - 0.0).abs() < 1e-3);
        assert!((mp1.bbox_max[1] - h1).abs() < 1e-3);

        // Case 2: ry > rx (exercises major/minor swap + 90 deg rotation) + 30 deg rotation + symmetric
        let frame_front = PlaneFrame::front();
        let rx2 = 10.0;
        let ry2 = 22.0;
        let h2 = 18.0;
        let rot_rad = 30.0_f64.to_radians();
        let solid2 = BrepSolid::extrude_ellipse_on_frame(
            &frame_front,
            5.0,
            -3.0,
            rx2,
            ry2,
            rot_rad,
            h2,
            true,
        )
        .expect("extrude ellipse ry > rx rotated 30 deg symmetric");
        assert!(solid2.validate_geometry_report().is_valid);
        let mp2 = solid2.mass_properties();
        assert_eq!(mp2.num_solids, 1);
        let expected2 = std::f64::consts::PI * rx2 * ry2 * h2;
        let rel_err2 = (mp2.volume_mm3 - expected2).abs() / expected2;
        assert!(
            rel_err2 < 1e-3,
            "ellipse (ry > rx, rot=30deg) volume mismatch: expected={expected2}, got={}, rel_err={rel_err2}",
            mp2.volume_mm3
        );
        assert!((mp2.bbox_min[2] + 0.5 * h2).abs() < 1e-3);
        assert!((mp2.bbox_max[2] - 0.5 * h2).abs() < 1e-3);

        // Verify analytical OCCT ellipse curve representation is preserved
        let mesh2 = solid2.tessellate(0.25, 0.3);
        assert!(
            mesh2
                .edges
                .iter()
                .any(|e| e.curve_type == CurveKind::Ellipse),
            "extruded ellipse must expose analytical Ellipse edges"
        );

        // Validation checks
        let err_r =
            BrepSolid::extrude_ellipse_on_frame(&frame_top, 0.0, 0.0, 1e-4, 10.0, 0.0, 10.0, false)
                .err()
                .expect("tiny rx must fail");
        assert_eq!(err_r.code, KernelErrorCode::InvalidInput);
        let err_h =
            BrepSolid::extrude_ellipse_on_frame(&frame_top, 0.0, 0.0, 10.0, 10.0, 0.0, 0.0, false)
                .err()
                .expect("zero height must fail");
        assert_eq!(err_h.code, KernelErrorCode::InvalidInput);
    }

    #[test]
    fn extrude_bspline_on_frame_builds_smooth_watertight_solid() {
        // 3-lobe smooth cam profile: r(theta) = 20 + 4 * cos(3*theta)
        let n = 12usize;
        let mut pts = Vec::with_capacity(n);
        for i in 0..n {
            let theta = 2.0 * std::f64::consts::PI * (i as f64) / (n as f64);
            let r = 20.0 + 4.0 * (3.0 * theta).cos();
            pts.push([r * theta.cos(), r * theta.sin()]);
        }

        let frame = PlaneFrame::top().offset(5.0);
        let height = 12.0;
        let solid = BrepSolid::extrude_bspline_on_frame(&frame, &pts, height, false)
            .expect("extrude closed B-Spline loop");
        assert!(solid.validate_geometry_report().is_valid);
        let mp = solid.mass_properties();
        assert_eq!(mp.num_solids, 1);

        // Analytical area of r(theta) = 20 + 4*cos(3*theta) is pi * (20^2 + 0.5 * 4^2) = 408 * pi
        let expected_vol =
            std::f64::consts::PI * (20.0_f64.powi(2) + 0.5 * 4.0_f64.powi(2)) * height;
        let rel_err = (mp.volume_mm3 - expected_vol).abs() / expected_vol;
        assert!(
            rel_err < 0.03,
            "closed B-Spline cam volume mismatch: expected={expected_vol}, got={}, rel_err={rel_err}",
            mp.volume_mm3
        );
        assert!((mp.bbox_min[1] - 5.0).abs() < 1e-2);
        assert!((mp.bbox_max[1] - 17.0).abs() < 1e-2);

        let inside = solid.classify_points_in_solid(&[[0.0, 11.0, 0.0], [40.0, 11.0, 0.0]]);
        assert_eq!(inside, vec![true, false]);

        let mesh = solid.tessellate(0.25, 0.3);
        assert!(
            mesh.edges
                .iter()
                .any(|e| e.curve_type == CurveKind::BSpline),
            "extruded B-Spline must preserve analytical BSpline edges"
        );

        // Also test symmetric extrusion when caller passes duplicated closing point
        let mut pts_closed = pts.clone();
        pts_closed.push(pts[0]);
        let sym_solid = BrepSolid::extrude_bspline_on_frame(&frame, &pts_closed, height, true)
            .expect("symmetric closed B-Spline with duplicated closing vertex");
        assert!(sym_solid.validate_geometry_report().is_valid);
        let sym_mp = sym_solid.mass_properties();
        assert!((sym_mp.volume_mm3 - mp.volume_mm3).abs() / mp.volume_mm3 < 1e-4);
        assert!((sym_mp.bbox_min[1] - (5.0 - 0.5 * height)).abs() < 1e-2);
        assert!((sym_mp.bbox_max[1] - (5.0 + 0.5 * height)).abs() < 1e-2);

        // Validation check: fewer than 3 points must fail cleanly
        let err =
            BrepSolid::extrude_bspline_on_frame(&frame, &[[0.0, 0.0], [10.0, 0.0]], 10.0, false)
                .err()
                .expect("2-point B-Spline must fail");
        assert_eq!(err.code, KernelErrorCode::InvalidInput);
    }

    #[test]
    fn sweep_pipe_bspline_and_polygon_bspline_build_valid_3d_helical_spring() {
        // 3D helical spring: R = 20 mm, pitch = 12 mm, 2.5 turns (60 smooth waypoints)
        let radius = 20.0_f64;
        let pitch = 12.0_f64;
        let turns = 2.5_f64;
        let steps = 60usize;
        let mut helix = Vec::with_capacity(steps + 1);
        for i in 0..=steps {
            let frac = (i as f64) / (steps as f64);
            let angle = 2.0 * std::f64::consts::PI * turns * frac;
            helix.push([
                radius * angle.cos(),
                pitch * turns * frac,
                radius * angle.sin(),
            ]);
        }
        let helix_len =
            turns * ((2.0 * std::f64::consts::PI * radius).powi(2) + pitch.powi(2)).sqrt();

        // 1) Solid circular helical spring wire (outer_r = 2.5 mm)
        let wire_r = 2.5;
        let spring_pipe = BrepSolid::sweep_pipe_bspline(&helix, wire_r, 0.0)
            .expect("solid helical B-Spline pipe");
        assert!(spring_pipe.validate_geometry_report().is_valid);
        let mp_pipe = spring_pipe.mass_properties();
        assert_eq!(mp_pipe.num_solids, 1);
        let expected_pipe_vol = std::f64::consts::PI * wire_r * wire_r * helix_len;
        let pipe_rel_err = (mp_pipe.volume_mm3 - expected_pipe_vol).abs() / expected_pipe_vol;
        assert!(
            pipe_rel_err < 0.02,
            "helical pipe volume mismatch: expected={expected_pipe_vol}, got={}, rel_err={pipe_rel_err}",
            mp_pipe.volume_mm3
        );

        // 2) Hollow helical tube (outer_r = 2.5 mm, inner_r = 1.2 mm)
        let inner_r = 1.2;
        let hollow_pipe = BrepSolid::sweep_pipe_bspline(&helix, wire_r, inner_r)
            .expect("hollow helical B-Spline pipe");
        assert!(hollow_pipe.validate_geometry_report().is_valid);
        let mp_hollow = hollow_pipe.mass_properties();
        assert_eq!(mp_hollow.num_solids, 1);
        let expected_hollow_vol =
            std::f64::consts::PI * (wire_r * wire_r - inner_r * inner_r) * helix_len;
        let hollow_rel_err =
            (mp_hollow.volume_mm3 - expected_hollow_vol).abs() / expected_hollow_vol;
        assert!(
            hollow_rel_err < 0.03,
            "hollow helical pipe volume mismatch: expected={expected_hollow_vol}, got={}, rel_err={hollow_rel_err}",
            mp_hollow.volume_mm3
        );

        // 3) Rectangular-section helical spring (4.0 mm x 3.0 mm die spring)
        let rect_profile = [[-2.0, -1.5], [2.0, -1.5], [2.0, 1.5], [-2.0, 1.5]];
        let spring_poly = BrepSolid::sweep_polygon_bspline(&helix, &rect_profile)
            .expect("rectangular helical B-Spline polygon sweep");
        assert!(spring_poly.validate_geometry_report().is_valid);
        let mp_poly = spring_poly.mass_properties();
        assert_eq!(mp_poly.num_solids, 1);
        let expected_poly_vol = 4.0 * 3.0 * helix_len;
        let poly_rel_err = (mp_poly.volume_mm3 - expected_poly_vol).abs() / expected_poly_vol;
        assert!(
            poly_rel_err < 0.03,
            "helical polygon sweep volume mismatch: expected={expected_poly_vol}, got={}, rel_err={poly_rel_err}",
            mp_poly.volume_mm3
        );

        // 4) 2-point straight segment fallback for both pipe and polygon B-Spline sweeps
        let straight = [[0.0, 0.0, 0.0], [0.0, 25.0, 0.0]];
        let straight_pipe =
            BrepSolid::sweep_pipe_bspline(&straight, 3.0, 0.0).expect("2-pt pipe fallback");
        assert!(straight_pipe.validate_geometry_report().is_valid);
        let straight_poly = BrepSolid::sweep_polygon_bspline(&straight, &rect_profile)
            .expect("2-pt polygon fallback");
        assert!(straight_poly.validate_geometry_report().is_valid);
        assert!((straight_poly.mass_properties().volume_mm3 - 4.0 * 3.0 * 25.0).abs() < 1.0);
    }

    #[test]
    fn engrave_and_emboss_text_on_box_changes_volume_accurately() {
        let base = BrepSolid::make_box([120.0, 20.0, 40.0], [-60.0, -10.0, -20.0])
            .expect("base box for text");
        let base_mp = base.mass_properties();
        assert!((base_mp.volume_mm3 - 96_000.0).abs() < 1.0);

        // Pick top (+Y) planar face frame
        let mesh = base.tessellate(0.5, 0.5);
        let top_face = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top planar face");
        let frame = base
            .planar_face_frame(top_face.id)
            .expect("top planar face frame");

        let embossed = base
            .engrave_text_on_frame(&frame, "HAINBUCH-5", 8.0, 1.5, 1.2, true)
            .expect("emboss HAINBUCH-5");
        assert!(embossed.validate_geometry_report().is_valid);
        let emboss_mp = embossed.mass_properties();
        assert_eq!(emboss_mp.num_solids, 1);
        let added_vol = emboss_mp.volume_mm3 - base_mp.volume_mm3;
        assert!(
            added_vol > 10.0,
            "emboss must add positive text volume, got delta={added_vol}"
        );
        assert!(
            (emboss_mp.bbox_max[1] - 11.5).abs() < 0.05,
            "emboss top Y should be 11.5, got {}",
            emboss_mp.bbox_max[1]
        );

        let engraved = base
            .engrave_text_on_frame(&frame, "HAINBUCH-5", 8.0, 1.5, 1.2, false)
            .expect("engrave HAINBUCH-5");
        assert!(engraved.validate_geometry_report().is_valid);
        let engrave_mp = engraved.mass_properties();
        assert_eq!(engrave_mp.num_solids, 1);
        let removed_vol = base_mp.volume_mm3 - engrave_mp.volume_mm3;
        assert!(
            removed_vol > 10.0,
            "engrave must remove positive text volume, got delta={removed_vol}"
        );
        assert!(
            (engrave_mp.bbox_max[1] - 10.0).abs() < 0.05,
            "engrave top Y must stay at 10.0, got {}",
            engrave_mp.bbox_max[1]
        );

        let vol_diff_ratio = (added_vol - removed_vol).abs() / added_vol.max(removed_vol);
        assert!(
            vol_diff_ratio < 0.02,
            "emboss added ({added_vol}) and engrave removed ({removed_vol}) volumes should match closely"
        );

        // Verify standalone text solid generator covers full alphabet, digits, umlauts, and symbols
        for sample in [
            "ABCDEFGHIJKLMNOPQRSTUVWXYZ",
            "0123456789",
            "äöüß ÄÖÜ øØ -_./+:",
        ] {
            let sample_solids = make_text_solids_on_frame(&frame, sample, 6.0, 1.0, 0.8)
                .unwrap_or_else(|e| panic!("standalone text solids failed for '{sample}': {e}"));
            assert!(!sample_solids.is_empty());
            for s in &sample_solids {
                assert!(s.validate_geometry_report().is_valid);
            }
        }

        // Validation guards
        assert_eq!(
            base.engrave_text_on_frame(&frame, "   ", 8.0, 1.0, 0.5, true)
                .err()
                .expect("blank text")
                .code,
            KernelErrorCode::InvalidInput
        );
        let long_text = "A".repeat(65);
        assert_eq!(
            base.engrave_text_on_frame(&frame, &long_text, 8.0, 1.0, 0.5, true)
                .err()
                .expect("overlong text")
                .code,
            KernelErrorCode::InvalidInput
        );
        assert_eq!(
            base.engrave_text_on_frame(&frame, "OK", 0.5, 1.0, 0.5, true)
                .err()
                .expect("height < 1.0")
                .code,
            KernelErrorCode::InvalidInput
        );
        assert_eq!(
            base.engrave_text_on_frame(&frame, "OK", 8.0, 0.01, 0.5, true)
                .err()
                .expect("depth < 0.05")
                .code,
            KernelErrorCode::InvalidInput
        );
    }

    #[test]
    fn thicken_face_creates_independent_watertight_plate_and_curved_shell() {
        // 1) Planar face thickening (one-sided and symmetric both-sides)
        let bx = BrepSolid::make_box([60.0, 20.0, 40.0], [0.0, 0.0, 0.0]).expect("box");
        let bx_mesh = bx.tessellate(0.5, 0.5);
        let top_face = bx_mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top face");

        let plate = bx
            .thicken_face(top_face.id, 4.0, false)
            .expect("planar one-sided thicken");
        assert!(plate.validate_geometry_report().is_valid);
        let plate_mp = plate.mass_properties();
        assert_eq!(plate_mp.num_solids, 1);
        assert!(
            (plate_mp.volume_mm3 - 60.0 * 40.0 * 4.0).abs() < 1.0,
            "expected plate volume 9600, got {}",
            plate_mp.volume_mm3
        );
        assert!((plate_mp.bbox_min[1] - 20.0).abs() < 1e-2);
        assert!((plate_mp.bbox_max[1] - 24.0).abs() < 1e-2);

        let sym_plate = bx
            .thicken_face(top_face.id, 4.0, true)
            .expect("planar symmetric thicken");
        assert!(sym_plate.validate_geometry_report().is_valid);
        let sym_mp = sym_plate.mass_properties();
        assert_eq!(sym_mp.num_solids, 1);
        assert!((sym_mp.volume_mm3 - 60.0 * 40.0 * 4.0).abs() < 1.0);
        assert!((sym_mp.bbox_min[1] - 18.0).abs() < 1e-2);
        assert!((sym_mp.bbox_max[1] - 22.0).abs() < 1e-2);

        // 2) Curved cylindrical face thickening (one-sided and symmetric both-sides)
        let cyl = BrepSolid::make_cylinder(20.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("cylinder");
        let cyl_mesh = cyl.tessellate(0.5, 0.3);
        let lat_face = cyl_mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical)
            .expect("cylindrical lateral face");

        let shell_out = cyl
            .thicken_face(lat_face.id, 3.0, false)
            .expect("curved one-sided thicken");
        assert!(shell_out.validate_geometry_report().is_valid);
        let out_mp = shell_out.mass_properties();
        assert_eq!(out_mp.num_solids, 1);
        let expected_out_vol = std::f64::consts::PI * (23.0_f64.powi(2) - 20.0_f64.powi(2)) * 40.0;
        let out_rel_err = (out_mp.volume_mm3 - expected_out_vol).abs() / expected_out_vol;
        assert!(
            out_rel_err < 0.02,
            "curved shell volume mismatch: expected={expected_out_vol}, got={}, rel_err={out_rel_err}",
            out_mp.volume_mm3
        );

        let shell_sym = cyl
            .thicken_face(lat_face.id, 3.0, true)
            .expect("curved symmetric thicken");
        assert!(shell_sym.validate_geometry_report().is_valid);
        let sym_cyl_mp = shell_sym.mass_properties();
        assert_eq!(sym_cyl_mp.num_solids, 1);
        let expected_sym_vol = std::f64::consts::PI * (21.5_f64.powi(2) - 18.5_f64.powi(2)) * 40.0;
        let sym_rel_err = (sym_cyl_mp.volume_mm3 - expected_sym_vol).abs() / expected_sym_vol;
        assert!(
            sym_rel_err < 0.02,
            "curved symmetric shell volume mismatch: expected={expected_sym_vol}, got={}, rel_err={sym_rel_err}",
            sym_cyl_mp.volume_mm3
        );

        // 3) Conical curved face thickening
        let cone = BrepSolid::loft_circles(PlaneFrame::top(), &[0.0, 30.0], &[20.0, 10.0], true)
            .expect("frustum cone");
        let cone_mesh = cone.tessellate(0.5, 0.3);
        let cone_face = cone_mesh
            .faces
            .iter()
            .find(|f| !f.is_planar)
            .expect("conical lateral face");
        let cone_shell = cone
            .thicken_face(cone_face.id, 2.0, false)
            .expect("conical curved face thicken");
        assert!(cone_shell.validate_geometry_report().is_valid);
        assert_eq!(cone_shell.mass_properties().num_solids, 1);

        // 4) Invalid face ID and thickness guards
        assert_eq!(
            bx.thicken_face(0, 2.0, false)
                .err()
                .expect("face_id 0")
                .code,
            KernelErrorCode::InvalidInput
        );
        assert_eq!(
            bx.thicken_face(999, 2.0, false)
                .err()
                .expect("face_id OOB")
                .code,
            KernelErrorCode::InvalidInput
        );
        assert_eq!(
            bx.thicken_face(top_face.id, -1.0, false)
                .err()
                .expect("negative thickness")
                .code,
            KernelErrorCode::InvalidInput
        );
    }

    #[test]
    fn fill_boundary_patch_builds_planar_and_warped_3d_solid_patches() {
        // 1) Coplanar 3D boundary loop -> exact analytical planar patch extruded by thickness
        let planar_loop = [
            [0.0, 5.0, 0.0],
            [40.0, 5.0, 0.0],
            [40.0, 5.0, 30.0],
            [0.0, 5.0, 30.0],
        ];
        let planar_patch =
            BrepSolid::fill_boundary_patch(&planar_loop, 3.0).expect("planar fill patch");
        assert!(planar_patch.validate_geometry_report().is_valid);
        let planar_mp = planar_patch.mass_properties();
        assert_eq!(planar_mp.num_solids, 1);
        assert!(
            (planar_mp.volume_mm3 - 40.0 * 30.0 * 3.0).abs() < 1.0,
            "expected planar patch volume 3600, got {}",
            planar_mp.volume_mm3
        );

        // 2) Warped non-planar 3D saddle loop -> Coons/plate filling surface thickened into solid
        let warped_loop = [
            [0.0, 0.0, 0.0],
            [40.0, 6.0, 0.0],
            [40.0, 0.0, 30.0],
            [0.0, 6.0, 30.0],
        ];
        let warped_patch =
            BrepSolid::fill_boundary_patch(&warped_loop, 2.5).expect("warped 3D fill patch");
        assert!(warped_patch.validate_geometry_report().is_valid);
        let warped_mp = warped_patch.mass_properties();
        assert_eq!(warped_mp.num_solids, 1);
        let approx_vol = 40.0 * 30.0 * 2.5;
        let rel_err = (warped_mp.volume_mm3 - approx_vol).abs() / approx_vol;
        assert!(
            rel_err < 0.12,
            "warped 3D patch volume mismatch: approx={approx_vol}, got={}, rel_err={rel_err}",
            warped_mp.volume_mm3
        );
        let warped_mesh = warped_patch.tessellate(0.5, 0.3);
        assert!(
            warped_mesh.faces.iter().any(|f| !f.is_planar),
            "warped 3D fill patch must contain non-planar freeform surface faces"
        );

        // 3) Input validation checks
        assert_eq!(
            BrepSolid::fill_boundary_patch(&[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]], 2.0)
                .err()
                .expect("< 3 points")
                .code,
            KernelErrorCode::InvalidInput
        );
        assert_eq!(
            BrepSolid::fill_boundary_patch(
                &[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [20.0, 0.0, 0.0]],
                2.0
            )
            .err()
            .expect("collinear points")
            .code,
            KernelErrorCode::InvalidInput
        );
        assert_eq!(
            BrepSolid::fill_boundary_patch(&planar_loop, 0.01)
                .err()
                .expect("thickness < 0.05")
                .code,
            KernelErrorCode::InvalidInput
        );
        assert_eq!(
            BrepSolid::fill_boundary_patch(&planar_loop, 600.0)
                .err()
                .expect("thickness > 500")
                .code,
            KernelErrorCode::InvalidInput
        );
    }

    #[test]
    fn variable_radius_fillet_builds_valid_tapered_blend_with_history() {
        let bx = BrepSolid::make_box([60.0, 30.0, 40.0], [0.0, 0.0, 0.0]).unwrap();
        let v_box = bx.mass_properties().volume_mm3;
        let mesh = bx.tessellate(0.5, 0.3);
        // Pick a long 60 mm edge along X
        let long_eid = mesh
            .edges
            .iter()
            .find(|e| (e.length_mm - 60.0).abs() < 0.5)
            .expect("60 mm edge")
            .id;

        let f_const_lo = bx.fillet(&[long_eid], 2.0).unwrap();
        let f_const_hi = bx.fillet(&[long_eid], 8.0).unwrap();
        let f_var = bx.variable_fillet(&[long_eid], 2.0, 8.0).unwrap();

        let v_lo = f_const_lo.mass_properties().volume_mm3;
        let v_hi = f_const_hi.mass_properties().volume_mm3;
        let v_var = f_var.mass_properties().volume_mm3;

        assert!(f_var.validate_geometry_report().is_valid);
        assert!(
            v_var < v_lo && v_var > v_hi && v_var < v_box,
            "Variable fillet volume ({v_var:.1}) must sit strictly between R=8 ({v_hi:.1}) and R=2 ({v_lo:.1})"
        );
        assert!(
            !f_var.operation_history().entries.is_empty(),
            "Variable fillet must record OCCT BRepTools_History"
        );
    }

    #[test]
    fn multi_thickness_shell_builds_thicker_floor_with_exact_volume_delta() {
        // 60 x 40 x 50 mm box; remove TopY (+Y) face, default side wall = 2.0 mm, bottom floor = 6.0 mm
        let bx = BrepSolid::make_box([60.0, 40.0, 50.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bx.tessellate(0.5, 0.3);
        let top_fid = mesh
            .faces
            .iter()
            .find(|f| f.normal[1] > 0.9)
            .expect("top face")
            .id;
        let bot_fid = mesh
            .faces
            .iter()
            .find(|f| f.normal[1] < -0.9)
            .expect("bottom face")
            .id;

        let uniform = bx.shell(&[top_fid], 2.0).unwrap();
        let multi = bx
            .multi_thickness_shell(&[top_fid], 2.0, &[(bot_fid, 6.0)])
            .unwrap();

        assert!(multi.validate_geometry_report().is_valid);
        // Cavity shrinks in height by (6.0 - 2.0) = 4.0 mm over inner footprint (60 - 4) x (50 - 4) = 56 x 46 = 2576 mm^2
        // Expected extra material volume = 4.0 * 2576 = 10,304 mm^3!
        let extra_vol = multi.mass_properties().volume_mm3 - uniform.mass_properties().volume_mm3;
        assert!(
            (extra_vol - 10_304.0).abs() < 25.0,
            "Multi-thickness floor should add ~10,304 mm^3, got {extra_vol:.1} mm^3"
        );
        assert!(
            !multi.operation_history().entries.is_empty(),
            "Multi-thickness shell must record OCCT BRepTools_History"
        );
    }

    #[test]
    fn midplane_between_opposite_drafted_walls_and_non_unit_offset() {
        // Opposite 5-deg drafted box walls: left wall at x = -20, right wall at x = +20,
        // both tilted upward in +Z by 5 deg. Symmetry midplane must be vertical at x = 0.
        let alpha = 5.0_f64.to_radians();
        let left_wall = PlaneFrame {
            origin: [-20.0, 0.0, 10.0],
            u_axis: [0.0, 1.0, 0.0],
            v_axis: [alpha.sin(), 0.0, alpha.cos()],
            normal: [-alpha.cos(), 0.0, alpha.sin()],
        };
        let right_wall = PlaneFrame {
            origin: [20.0, 0.0, 10.0],
            u_axis: [0.0, 1.0, 0.0],
            v_axis: [-alpha.sin(), 0.0, alpha.cos()],
            normal: [alpha.cos(), 0.0, alpha.sin()],
        };
        let mid = PlaneFrame::midplane(&left_wall, &right_wall).expect("drafted walls midplane");
        assert!(
            mid.origin[0].abs() < 1e-9,
            "midplane origin must lie on x = 0 symmetry plane, got {:?}",
            mid.origin
        );
        assert!(
            mid.normal[0].abs() > 0.999_999 && mid.normal[2].abs() < 1e-9,
            "midplane normal must be horizontal along +/-X, got {:?}",
            mid.normal
        );

        // Non-unit PlaneFrame::offset must shift by exact `distance` along unit normal.
        let non_unit = PlaneFrame {
            origin: [0.0, 0.0, 0.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [0.0, 0.0, 2.0],
        };
        let shifted = non_unit.offset(10.0);
        assert!((shifted.origin[2] - 10.0).abs() < 1e-12);
    }

    #[test]
    fn loft_polygons_differing_vertex_counts_and_complete_history() {
        // Loft from a 4-vertex 20x20 square at z=0 to a 6-vertex regular hexagon (R=10) at z=30
        let square = vec![
            [-10.0, -10.0, 0.0],
            [10.0, -10.0, 0.0],
            [10.0, 10.0, 0.0],
            [-10.0, 10.0, 0.0],
        ];
        let hex: Vec<[f64; 3]> = (0..6)
            .map(|k| {
                let a = (k as f64) * std::f64::consts::TAU / 6.0;
                [10.0 * a.cos(), 10.0 * a.sin(), 30.0]
            })
            .collect();
        let lofted =
            BrepSolid::loft_polygons(&[square, hex], true).expect("4-to-6 vertex ruled loft");
        let audit = lofted.validate_geometry_report();
        assert!(
            audit.is_valid,
            "4-to-6 loft must be valid: {:?}",
            audit.issues
        );
        let props = lofted.mass_properties();
        assert!(props.volume_mm3 > 7_000.0 && props.volume_mm3 < 13_000.0);
        let hist = lofted.operation_history();
        assert_eq!(
            hist.entries.len() as u32,
            props.num_faces,
            "every output face of 4-to-6 loft must have a TNP history entry"
        );
    }

    #[test]
    fn hollow_cavity_volume_preserved_across_knit_sew_brep_and_stl() {
        // Outer 30x30x30 (27,000 mm^3) minus centered inner 10x10x10 (1,000 mm^3) = 26,000 mm^3
        let outer = BrepSolid::make_box([30.0, 30.0, 30.0], [0.0, 0.0, 0.0]).unwrap();
        let inner = BrepSolid::make_box([10.0, 10.0, 10.0], [10.0, 10.0, 10.0]).unwrap();
        let hollow = outer.cut(&inner).expect("hollow cavity cut");
        assert!((hollow.mass_properties().volume_mm3 - 26_000.0).abs() < 5.0);

        let knitted = hollow.knit_sew(1e-3).expect("knit_sew hollow solid");
        let knit_props = knitted.mass_properties();
        assert_eq!(knit_props.num_solids, 1);
        assert!(
            (knit_props.volume_mm3 - 26_000.0).abs() < 5.0,
            "knit_sew must preserve hollow cavity volume 26,000 mm^3 (got {:.1})",
            knit_props.volume_mm3
        );

        let brep_path = std::env::temp_dir().join("hainbuch_hollow_cavity_test.brep");
        hollow.export_brep(&brep_path).expect("export brep");
        let from_brep = BrepSolid::import_brep(&brep_path).expect("import brep");
        let _ = std::fs::remove_file(&brep_path);
        assert!(
            (from_brep.mass_properties().volume_mm3 - 26_000.0).abs() < 5.0,
            "import_brep must preserve hollow cavity volume"
        );

        let stl_path = std::env::temp_dir().join("hainbuch_hollow_cavity_test.stl");
        hollow.export_stl(&stl_path, 0.2).expect("export stl");
        let from_stl = BrepSolid::import_stl(&stl_path).expect("import stl");
        let _ = std::fs::remove_file(&stl_path);
        let stl_props = from_stl.mass_properties();
        assert_eq!(stl_props.num_solids, 1);
        assert!(
            (stl_props.volume_mm3 - 26_000.0).abs() < 25.0,
            "import_stl must preserve hollow cavity volume ~26,000 mm^3 (got {:.1})",
            stl_props.volume_mm3
        );
    }

    #[test]
    fn extrude_circle_ellipse_chamfer_two_dist_and_transform_preserve_history_and_bounds() {
        let cyl = BrepSolid::extrude_circle(PlaneFrame::top(), [0.0, 0.0], 10.0, 25.0, false)
            .expect("extrude_circle");
        assert!(!cyl.operation_history().entries.is_empty());

        let el = BrepSolid::extrude_ellipse_on_frame(
            &PlaneFrame::top(),
            0.0,
            0.0,
            15.0,
            8.0,
            0.0,
            20.0,
            false,
        )
        .expect("extrude_ellipse");
        assert!(!el.operation_history().entries.is_empty());

        let bx = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let ch = bx
            .chamfer_two_dist(&[1], 1.5, 2.5)
            .expect("chamfer_two_dist");
        assert!(!ch.operation_history().entries.is_empty());

        let xf = bx
            .transformed([5.0, -3.0, 10.0], [0.0, 0.0, 45.0])
            .expect("transformed");
        assert_eq!(xf.operation_history().entries.len(), 6);

        let uni = bx.unify_same_domain().expect("unify_same_domain");
        assert_eq!(uni.operation_history().entries.len(), 6);

        // Out-of-bounds face/edge IDs and invalid PMI references must fail with InvalidInput.
        assert_eq!(
            bx.shell(&[1, 999], 1.0).err().unwrap().code,
            KernelErrorCode::InvalidInput
        );
        assert_eq!(
            bx.chamfer_two_dist(&[1, 999], 1.0, 2.0).err().unwrap().code,
            KernelErrorCode::InvalidInput
        );
        let pmi_path = std::env::temp_dir().join("hainbuch_invalid_pmi_test.step");
        let bad_pmi = bx.export_step_ap242_semantic_pmi(
            &pmi_path,
            "InvalidPmiPart",
            &[PmiGdtSpec {
                gdt_type: PmiGdtKind::Perpendicularity,
                tolerance_mm: 0.05,
                face_id: 2,
                extra_face_ids: Vec::new(),
                datum_letter: "UNREGISTERED".into(),
                note: String::new(),
                modifiers: Vec::new(),
            }],
            &[PmiDatumSpec {
                letter: "A".into(),
                face_id: 1,
            }],
        );
        let _ = std::fs::remove_file(&pmi_path);
        assert_eq!(bad_pmi.unwrap_err().code, KernelErrorCode::InvalidInput);

        // V17.8: face_id == 0 (unbound default) and surface-incompatible GD&T MUST be rejected!
        let bad_zero = bx.export_step_ap242_semantic_pmi(
            &pmi_path,
            "ZeroFaceIdPmi",
            &[PmiGdtSpec {
                gdt_type: PmiGdtKind::Flatness,
                tolerance_mm: 0.02,
                face_id: 0,
                extra_face_ids: Vec::new(),
                datum_letter: String::new(),
                note: String::new(),
                modifiers: Vec::new(),
            }],
            &[],
        );
        let _ = std::fs::remove_file(&pmi_path);
        assert_eq!(bad_zero.unwrap_err().code, KernelErrorCode::InvalidInput);

        let bad_surf = bx.export_step_ap242_semantic_pmi(
            &pmi_path,
            "CylOnPlanePmi",
            &[PmiGdtSpec {
                gdt_type: PmiGdtKind::Cylindricity,
                tolerance_mm: 0.02,
                face_id: 1, // Planar box face
                extra_face_ids: Vec::new(),
                datum_letter: String::new(),
                note: String::new(),
                modifiers: Vec::new(),
            }],
            &[],
        );
        let _ = std::fs::remove_file(&pmi_path);
        assert_eq!(bad_surf.unwrap_err().code, KernelErrorCode::InvalidInput);
    }

    #[test]
    fn g1_boundary_patch_on_curved_cylinder_aligns_boundary_normals() {
        let r_cyl = 30.0_f64;
        let cyl = BrepSolid::make_cylinder(r_cyl, 60.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("R=30 cylinder");
        let cyl_mesh = cyl.tessellate(0.3, 0.3);
        let cyl_fid = cyl_mesh
            .faces
            .iter()
            .find(|f| f.surface_type == SurfaceKind::Cylinder)
            .expect("cylindrical face")
            .id;

        let th = 20.0_f64.to_radians();
        let boundary = [
            [r_cyl * (-th).cos(), 15.0, r_cyl * (-th).sin()],
            [r_cyl * th.cos(), 15.0, r_cyl * th.sin()],
            [r_cyl * th.cos(), 45.0, r_cyl * th.sin()],
            [r_cyl * (-th).cos(), 45.0, r_cyl * (-th).sin()],
        ];
        // Bulge center outward to R = 33.5 mm while enforcing G1 tangency on all 4 cylinder edges
        let patch = cyl
            .make_g1_boundary_patch_on_face(cyl_fid, &boundary, &[[33.5, 30.0, 0.0]], 2.0)
            .expect("G1 boundary patch on R=30 cylinder");
        let audit = patch.validate_geometry_report();
        assert!(
            audit.is_valid,
            "cylindrical G1 patch must be valid B-Rep: {:?}",
            audit.issues
        );
        assert!(patch.mass_properties().volume_mm3 > 800.0);

        let mesh = patch.tessellate(0.25, 0.2);
        // Locate the base G1 filled freeform face (area > 400 mm^2, boundary sitting on r ~= 30.0 mm)
        let base_fid = mesh
            .faces
            .iter()
            .filter(|f| f.area_mm2 > 400.0)
            .find(|f| {
                mesh.positions
                    .iter()
                    .zip(mesh.vert_face_ids.iter())
                    .any(|(p, &fid)| {
                        fid == f.id
                            && ((p[0] as f64).hypot(p[2] as f64) - r_cyl).abs() < 0.05
                            && (p[1] as f64 - 15.0).abs() < 0.1
                    })
            })
            .expect("base G1 freeform face on cylinder")
            .id;

        let mut checked_boundary_verts = 0usize;
        for ((pos, norm), &fid) in mesh
            .positions
            .iter()
            .zip(mesh.normals.iter())
            .zip(mesh.vert_face_ids.iter())
        {
            if fid != base_fid {
                continue;
            }
            let x = pos[0] as f64;
            let y = pos[1] as f64;
            let z = pos[2] as f64;
            let r = x.hypot(z);
            if (r - r_cyl).abs() < 0.04
                && ((y - 15.0).abs() < 0.2
                    || (y - 45.0).abs() < 0.2
                    || (z.atan2(x).abs() - th).abs() < 0.01)
            {
                let cyl_nx = x / r;
                let cyl_nz = z / r;
                let nlen = ((norm[0] as f64).powi(2)
                    + (norm[1] as f64).powi(2)
                    + (norm[2] as f64).powi(2))
                .sqrt();
                if nlen > 0.5 {
                    let dot = ((norm[0] as f64) * cyl_nx + (norm[2] as f64) * cyl_nz) / nlen;
                    assert!(
                        dot.abs() > 0.97,
                        "G1 boundary normal {:?} at {:?} must align with cylinder radial normal ({:.3}, 0, {:.3}), |dot|={:.4}",
                        norm,
                        pos,
                        cyl_nx,
                        cyl_nz,
                        dot.abs()
                    );
                    checked_boundary_verts += 1;
                }
            }
        }
        assert!(
            checked_boundary_verts >= 6,
            "expected >= 6 boundary vertices on G1 cylinder face, checked {checked_boundary_verts}"
        );
    }

    #[test]
    fn sweep_pipe_wire_segments_builds_exact_g1_hollow_elbow_route() {
        // Straight 40 mm along +X -> 90-deg circular elbow R=20 into +Y -> Straight 40 mm along +Y
        let r_bend = 20.0_f64;
        let c45 = std::f64::consts::FRAC_1_SQRT_2;
        let segs = [
            PipeCenterlineSeg::Line {
                start: [0.0, 0.0, 0.0],
                end: [40.0, 0.0, 0.0],
            },
            PipeCenterlineSeg::Arc3Pt {
                start: [40.0, 0.0, 0.0],
                mid: [40.0 + r_bend * c45, r_bend * (1.0 - c45), 0.0],
                end: [40.0 + r_bend, r_bend, 0.0],
            },
            PipeCenterlineSeg::Line {
                start: [60.0, 20.0, 0.0],
                end: [60.0, 60.0, 0.0],
            },
        ];
        let outer_r = 6.0;
        let inner_r = 4.0;
        let pipe = BrepSolid::sweep_pipe_wire_segments(&segs, outer_r, inner_r)
            .expect("hollow G1 line+arc pipe sweep");
        assert!(pipe.validate_geometry_report().is_valid);

        let centerline_len = 40.0 + 0.5 * std::f64::consts::PI * r_bend + 40.0;
        let expected_vol =
            std::f64::consts::PI * (outer_r * outer_r - inner_r * inner_r) * centerline_len;
        let actual_vol = pipe.mass_properties().volume_mm3;
        assert!(
            ((actual_vol - expected_vol) / expected_vol).abs() < 0.01,
            "expected hollow pipe volume {:.1} mm^3, got {:.1} mm^3",
            expected_vol,
            actual_vol
        );
    }

    #[test]
    fn guide_loft_aligns_opposite_winding_and_project_curve_filters_trimmed_uv() {
        // 1. Opposite-wound start/end squares along a 90-deg curved guide must not pinch to zero
        let start_ccw = [
            [-6.0, -6.0, 0.0],
            [6.0, -6.0, 0.0],
            [6.0, 6.0, 0.0],
            [-6.0, 6.0, 0.0],
        ];
        // Intentionally wound CW in YZ end plane at (40, 0, 40)
        let end_cw = [
            [40.0, -6.0, 34.0],
            [40.0, -6.0, 46.0],
            [40.0, 6.0, 46.0],
            [40.0, 6.0, 34.0],
        ];
        let guide = [
            [0.0, 0.0, 0.0],
            [
                40.0 * (1.0 - std::f64::consts::FRAC_1_SQRT_2),
                0.0,
                40.0 * std::f64::consts::FRAC_1_SQRT_2,
            ],
            [40.0, 0.0, 40.0],
        ];
        let elbow = BrepSolid::make_guide_loft(&start_ccw, &end_cw, &guide, 10, 20.0)
            .expect("opposite-wound curved guide loft");
        assert!(elbow.validate_geometry_report().is_valid);
        assert!(elbow.mass_properties().volume_mm3 > 5_000.0);

        // 2. Curve-driven pattern records complete batch TNP face history
        let seed = BrepSolid::make_box([6.0, 6.0, 6.0], [-3.0, -3.0, -3.0]).expect("seed");
        let pat = seed
            .curve_driven_pattern(
                &[[0.0, 0.0, 0.0], [20.0, 10.0, 0.0], [40.0, 0.0, 0.0]],
                3,
                true,
            )
            .expect("curve pattern");
        assert_eq!(pat.operation_history().entries.len(), 18);

        // 3. project_curve_on_face clips to trimmed face UV bounds and rejects out-of-face curves
        let cyl = BrepSolid::make_cylinder(20.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("cyl H=40");
        let cyl_fid = cyl
            .tessellate(0.3, 0.3)
            .faces
            .iter()
            .find(|f| f.surface_type == SurfaceKind::Cylinder)
            .expect("cyl face")
            .id;
        // Curve partially outside [0, 40] (y = 20 -> y = 60) must clip at y <= 40
        let clipped = cyl
            .project_curve_on_face(cyl_fid, &[[30.0, 20.0, 0.0], [30.0, 60.0, 0.0]])
            .expect("clipped projection");
        assert!(clipped.len() >= 2);
        for p in &clipped {
            assert!(
                p[1] >= -1e-3 && p[1] <= 40.0 + 1e-3,
                "projected point {:?} escaped cylinder height [0, 40]",
                p
            );
        }
        // Curve completely outside cylinder height (y = 80..100) must fail with OperationFailed
        assert_eq!(
            cyl.project_curve_on_face(cyl_fid, &[[30.0, 80.0, 0.0], [30.0, 100.0, 0.0]])
                .expect_err("completely out-of-face curve must fail")
                .code,
            KernelErrorCode::OperationFailed
        );
    }

    #[test]
    fn knit_sew_annular_ring_around_inner_cylinder_never_inverts_ring_into_cavity() {
        // Outer annular ring: R_out = 30, R_in = 15, H = 4 => V_ring = pi * (900 - 225) * 4
        // Its planar face UV-bbox midpoint is (0, 0), which is TopAbs_OUT (inside the central hole).
        let outer_disk =
            BrepSolid::make_cylinder(30.0, 4.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("disk");
        let bore_cut =
            BrepSolid::make_cylinder(15.0, 10.0, [0.0, -3.0, 0.0], [0.0, 1.0, 0.0]).expect("bore");
        let ring = outer_disk.cut(&bore_cut).expect("annular ring");

        // Disjoint inner cylinder sitting inside the ring's hole with LARGER volume than the ring:
        // R = 10, H = 40 (y = -18..22) => V_cyl = pi * 100 * 40 > V_ring, and (0, y, 0) is inside it!
        let inner_cyl = BrepSolid::make_cylinder(10.0, 40.0, [0.0, -18.0, 0.0], [0.0, 1.0, 0.0])
            .expect("inner cylinder");

        let v_ring = ring.mass_properties().volume_mm3;
        let v_cyl = inner_cyl.mass_properties().volume_mm3;
        assert!(v_cyl > v_ring);

        let compound = inner_cyl.combine_compound(&ring).expect("compound");
        let sewed = compound
            .knit_sew(1e-3)
            .expect("knit_sew disjoint ring + inner cylinder");
        assert!(sewed.validate_geometry_report().is_valid);
        let mp = sewed.mass_properties();
        assert_eq!(
            mp.num_solids, 2,
            "disjoint annular ring and inner cylinder must stay 2 positive outer solids"
        );
        let expected_vol = v_ring + v_cyl;
        assert!(
            ((mp.volume_mm3 - expected_vol) / expected_vol).abs() < 1e-3,
            "expected V_ring + V_cyl = {expected_vol:.1}, got {:.1}",
            mp.volume_mm3
        );
    }

    #[test]
    fn pattern_and_non_fused_mirror_preserve_complete_1_to_1_tnp_face_history() {
        // 1. Disjoint linear pattern (3 x 2 = 6 instances of a 6-face box = 36 faces)
        let seed = BrepSolid::make_box([8.0, 8.0, 8.0], [10.0, 0.0, 10.0]).expect("seed box");
        let lin = seed
            .linear_pattern(3, 20.0, 2, 20.0)
            .expect("linear pattern 3x2");
        let lin_mp = lin.mass_properties();
        assert_eq!(lin_mp.num_faces, 36);
        let lin_hist = lin.operation_history();
        assert_eq!(lin_hist.entries.len(), 36);
        let mut seen_lin = std::collections::HashSet::new();
        let mut from_a = 0usize;
        let mut from_b = 0usize;
        for e in &lin_hist.entries {
            assert!((1..=36).contains(&e.out_face_id));
            assert!(seen_lin.insert(e.out_face_id));
            match e.role {
                FaceHistoryRole::FromInputA => {
                    assert!((1..=6).contains(&e.source_id));
                    from_a += 1;
                }
                FaceHistoryRole::FromInputB => {
                    assert!((1..=30).contains(&e.source_id));
                    from_b += 1;
                }
                other => panic!("unexpected linear pattern history role: {other:?}"),
            }
        }
        assert_eq!((from_a, from_b), (6, 30));

        // 2. Disjoint circular pattern (4 instances of a 6-face box = 24 faces)
        let circ = seed
            .circular_pattern([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], 4, 360.0)
            .expect("circular pattern x4");
        assert_eq!(circ.mass_properties().num_faces, 24);
        let circ_hist = circ.operation_history();
        assert_eq!(circ_hist.entries.len(), 24);
        let mut seen_circ = std::collections::HashSet::new();
        let circ_b = circ_hist
            .entries
            .iter()
            .filter(|e| {
                seen_circ.insert(e.out_face_id);
                e.role == FaceHistoryRole::FromInputB
            })
            .count();
        assert_eq!(seen_circ.len(), 24);
        assert_eq!(circ_b, 18);

        // 3. Non-fused mirror on asymmetric chamfered solid: 1-to-1 duplicate-free reflected provenance
        let asym = BrepSolid::make_box([12.0, 16.0, 20.0], [15.0, 2.0, -5.0])
            .expect("asym box")
            .chamfer(&[1], 3.0)
            .expect("chamfer edge 1");
        let in_mesh = asym.tessellate(0.2, 0.25);
        let mirrored = asym
            .mirror(PlaneFrame::right(), false)
            .expect("non-fused mirror across YZ plane (x -> -x)");
        assert!(mirrored.validate_geometry_report().is_valid);
        let out_mesh = mirrored.tessellate(0.2, 0.25);
        assert_eq!(in_mesh.faces.len(), out_mesh.faces.len());

        let m_hist = mirrored.operation_history();
        assert_eq!(m_hist.entries.len(), out_mesh.faces.len());
        let mut seen_out = std::collections::HashSet::new();
        for entry in &m_hist.entries {
            assert_eq!(entry.role, FaceHistoryRole::FromInputA);
            assert!(
                seen_out.insert(entry.out_face_id),
                "duplicate out_face_id {} in mirror history",
                entry.out_face_id
            );
            let src_f = &in_mesh.faces[(entry.source_id - 1) as usize];
            let dst_f = &out_mesh.faces[(entry.out_face_id - 1) as usize];
            let exp_c = [-src_f.centroid[0], src_f.centroid[1], src_f.centroid[2]];
            let dist = ((dst_f.centroid[0] - exp_c[0]).powi(2)
                + (dst_f.centroid[1] - exp_c[1]).powi(2)
                + (dst_f.centroid[2] - exp_c[2]).powi(2))
            .sqrt();
            assert!(
                dist < 1e-2,
                "mirror face {} mapped from {} has centroid {:?}, expected {:?}",
                entry.out_face_id,
                entry.source_id,
                dst_f.centroid,
                exp_c
            );
        }
    }

    #[test]
    fn move_face_on_mitered_cylinder_and_multiwire_thicken_preserve_geometry_and_history() {
        // 1. 45-degree mitered cylinder: R = 10 along +Y, trimmed by plane (y <= 30 + x) -> mean height = 30
        let raw_cyl =
            BrepSolid::make_cylinder(10.0, 45.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
        let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
        let mitered = raw_cyl
            .trim_by_plane([0.0, 30.0, 0.0], [inv_s2, -inv_s2, 0.0])
            .expect("45-deg mitered cylinder");
        let mesh_m = mitered.tessellate(0.2, 0.25);
        let cyl_fid = mesh_m
            .faces
            .iter()
            .find(|f| f.surface_type == SurfaceKind::Cylinder)
            .expect("mitered cylinder face")
            .id;

        for (delta_r, expected_r) in [(2.0_f64, 12.0_f64), (-2.0_f64, 8.0_f64)] {
            let edited = mitered
                .move_face(cyl_fid, delta_r)
                .expect("move_face on 45-deg mitered cylinder");
            assert!(edited.validate_geometry_report().is_valid);
            let expected_vol = std::f64::consts::PI * expected_r * expected_r * 30.0;
            let actual_vol = edited.mass_properties().volume_mm3;
            assert!(
                ((actual_vol - expected_vol) / expected_vol).abs() < 0.015,
                "mitered move_face({delta_r:+}): expected vol {expected_vol:.1}, got {actual_vol:.1}"
            );
            let emesh = edited.tessellate(0.2, 0.25);
            let has_miter_plane = emesh.faces.iter().any(|f| {
                f.is_planar
                    && (f.normal[0].abs() - inv_s2 as f32).abs() < 0.05
                    && (f.normal[1].abs() - inv_s2 as f32).abs() < 0.05
            });
            assert!(
                has_miter_plane,
                "45-deg miter plane must be preserved after move_face({delta_r:+})"
            );
        }

        // 2. Multi-wire planar thicken_face records inner hole side faces in TNP face_history
        let plate = BrepSolid::make_box([40.0, 6.0, 40.0], [-20.0, 0.0, -20.0])
            .expect("plate")
            .cut(
                &BrepSolid::make_cylinder(6.0, 20.0, [0.0, -5.0, 0.0], [0.0, 1.0, 0.0])
                    .expect("hole"),
            )
            .expect("perforated plate");
        let top_fid = plate
            .tessellate(0.2, 0.25)
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.99)
            .expect("perforated top face")
            .id;
        let thickened = plate
            .thicken_face(top_fid, 5.0, false)
            .expect("thicken perforated planar face");
        assert!(thickened.validate_geometry_report().is_valid);
        assert_eq!(thickened.mass_properties().num_faces, 7);
        assert_eq!(
            thickened.operation_history().entries.len(),
            7,
            "all 7 faces (caps + 4 outer sides + 1 inner hole wall) must have history"
        );

        // 3. G1 boundary patch on a reflected (mirrored) cylindrical support face with off-surface
        //    free loop vertices must thicken outward (never inverted by raw_support orientation or free vertices).
        let base_cyl = BrepSolid::make_cylinder(20.0, 40.0, [30.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("base cyl");
        let mir_cyl = base_cyl
            .mirror(PlaneFrame::right(), false)
            .expect("mirrored cyl at x=-30");
        let mir_cyl_fid = mir_cyl
            .tessellate(0.25, 0.3)
            .faces
            .iter()
            .find(|f| f.surface_type == SurfaceKind::Cylinder)
            .expect("mirrored cylinder face")
            .id;
        // 3a. Negative proof: a loop leaving the mirrored cylinder at ~116.5 deg (along -X normal
        //     instead of the cylinder's x=-50 tangent plane) CANNOT satisfy G1 tangency and must
        //     fail closed instead of silently succeeding with a 116.5 deg crease!
        let (bad_solid, bad_rep) = mir_cyl
            .build_supported_boundary_patch_verified(
                mir_cyl_fid,
                &[
                    [-50.0, 12.0, 0.0],
                    [-50.0, 28.0, 0.0],
                    [-62.0, 26.0, 6.0],
                    [-62.0, 20.0, 0.0],
                    [-62.0, 14.0, -6.0],
                ],
                &[],
                2.0,
                SeamContinuityLevel::G1Tangent,
                SeamContinuityTolerances::default(),
            )
            .expect("verified call returns structured report");
        assert!(bad_solid.is_none());
        assert!(!bad_rep.meets_requested);
        assert_eq!(bad_rep.achieved_continuity, SeamContinuityLevel::G0Position);
        assert!(
            bad_rep.max_normal_angle_deg.unwrap_or(0.0) > 100.0,
            "geometrically impossible 116.5 deg crease must be measured honestly, got {:?}",
            bad_rep.max_normal_angle_deg
        );

        // 3b. Positive proof: a G1-compatible off-surface wing leaving the reflected (mirrored)
        //     cylindrical support face tangentially along its x=-50 tangent plane (outward normal
        //     -X) must pass real G1 verification and thicken outward (never inverted into cylinder).
        let (g1_patch, g1_rep) = mir_cyl
            .make_supported_boundary_patch_with_report(
                mir_cyl_fid,
                &[
                    [-50.0, 12.0, 0.0],
                    [-50.0, 28.0, 0.0],
                    [-50.0, 26.0, 12.0],
                    [-51.5, 20.0, 16.0],
                    [-50.0, 14.0, 12.0],
                ],
                &[],
                2.0,
                SeamContinuityLevel::G1Tangent,
                SeamContinuityTolerances::default(),
            )
            .expect("G1-compatible tangent wing on mirrored cylindrical support face");
        assert!(g1_rep.meets_requested);
        assert_eq!(g1_rep.achieved_continuity, SeamContinuityLevel::G1Tangent);
        assert_eq!(g1_rep.qualified_seam_count, 1);
        assert!(g1_patch.validate_geometry_report().is_valid);
        assert!(g1_patch.mass_properties().volume_mm3 > 10.0);
        assert!(
            g1_patch.mass_properties().bbox_min[0] < -51.5,
            "thickened patch on mirrored cylinder must extend outward along -X, bbox_min={:?}",
            g1_patch.mass_properties().bbox_min
        );
    }

    #[test]
    fn helical_thread_80_turn_cap_and_signed_ellipse_bspline_extrudes() {
        // 1. Helical thread models beyond 30 turns (up to 80 * pitch_mm)
        let shaft = BrepSolid::make_cylinder(5.0, 90.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("90mm shaft");
        let v0 = shaft.mass_properties().volume_mm3;
        let th30 = shaft
            .apply_helical_thread(
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                10.0,
                1.0,
                30.0,
                false,
                false,
            )
            .expect("30-turn M10x1 thread");
        let th70 = shaft
            .apply_helical_thread(
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                10.0,
                1.0,
                70.0,
                false,
                false,
            )
            .expect("70-turn M10x1 thread");
        let removed_30 = v0 - th30.mass_properties().volume_mm3;
        let removed_70 = v0 - th70.mass_properties().volume_mm3;
        assert!(
            removed_70 > removed_30 * 2.0,
            "70-turn thread must remove >2x material of 30-turn thread (removed_30={removed_30:.1}, removed_70={removed_70:.1})"
        );

        // 2. Signed negative extrusion height on Ellipse and BSpline extrudes along -normal
        let top = PlaneFrame::top();
        let neg_el =
            BrepSolid::extrude_ellipse_on_frame(&top, 0.0, 0.0, 16.0, 10.0, 0.0, -15.0, false)
                .expect("negative-height ellipse extrude");
        assert!(neg_el.validate_geometry_report().is_valid);
        let mp_el = neg_el.mass_properties();
        let exp_el = std::f64::consts::PI * 16.0 * 10.0 * 15.0;
        assert!(((mp_el.volume_mm3 - exp_el) / exp_el).abs() < 1e-3);
        assert!((mp_el.bbox_min[1] + 15.0).abs() < 1e-2);
        assert!((mp_el.bbox_max[1] - 0.0).abs() < 1e-2);

        let bsp_pts = [[12.0, 0.0], [0.0, 10.0], [-12.0, 0.0], [0.0, -10.0]];
        let neg_bsp = BrepSolid::extrude_bspline_on_frame(&top, &bsp_pts, -12.0, false)
            .expect("negative-height bspline extrude");
        assert!(neg_bsp.validate_geometry_report().is_valid);
        let mp_bsp = neg_bsp.mass_properties();
        assert!(mp_bsp.volume_mm3 > 2_000.0);
        assert!((mp_bsp.bbox_min[1] + 12.0).abs() < 1e-2);
        assert!((mp_bsp.bbox_max[1] - 0.0).abs() < 1e-2);
    }

    #[test]
    fn brep_tools_clean_refines_re_tessellation_and_stl_export_on_same_solid() {
        let cyl = BrepSolid::make_cylinder(50.0, 100.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("cylinder");
        let brep_vol = cyl.mass_properties().volume_mm3;

        // First tessellate coarsely, then re-tessellate the SAME BrepSolid finely.
        let coarse = cyl.tessellate(0.6, 0.5);
        let fine = cyl.tessellate(0.04, 0.12);

        assert!(
            fine.indices.len() > coarse.indices.len() * 2,
            "fine tessellation must strictly refine stale coarse cache: coarse_idx={}, fine_idx={}",
            coarse.indices.len(),
            fine.indices.len()
        );

        let coarse_audit = coarse.audit_mesh_quality(Some(brep_vol));
        let fine_audit = fine.audit_mesh_quality(Some(brep_vol));
        let coarse_err = coarse_audit.brep_volume_error_pct.expect("coarse err");
        let fine_err = fine_audit.brep_volume_error_pct.expect("fine err");
        assert!(
            fine_err < coarse_err,
            "fine volume error ({fine_err:.4}%) must be strictly smaller than coarse ({coarse_err:.4}%)"
        );
        assert!(
            fine_err < 0.15,
            "fine volume error must be < 0.15%, got {fine_err:.4}%"
        );

        // Also verify export_stl strips stale coarse cache when exporting at fine 0.02 mm deflection.
        let _re_coarse = cyl.tessellate(0.6, 0.5);
        let coarse_stl = std::env::temp_dir().join("hainbuch_v12_clean_coarse.stl");
        let fine_stl = std::env::temp_dir().join("hainbuch_v12_clean_fine.stl");
        cyl.export_stl(&coarse_stl, 0.6).expect("coarse stl");
        cyl.export_stl(&fine_stl, 0.02).expect("fine stl");
        let coarse_bytes = std::fs::metadata(&coarse_stl).expect("coarse meta").len();
        let fine_bytes = std::fs::metadata(&fine_stl).expect("fine meta").len();
        let _ = std::fs::remove_file(&coarse_stl);
        let _ = std::fs::remove_file(&fine_stl);
        assert!(
            fine_bytes > coarse_bytes * 2,
            "fine STL export (0.02 mm) must produce >2x triangles of coarse STL (coarse={coarse_bytes} B, fine={fine_bytes} B)"
        );
    }

    #[test]
    fn audit_mesh_quality_validates_watertight_solids_and_catches_defects() {
        // 1. Box
        let bx = BrepSolid::make_box([40.0, 60.0, 20.0], [0.0, 0.0, 0.0]).expect("box");
        let bx_vol = bx.mass_properties().volume_mm3;
        let bx_mesh = bx.tessellate(0.05, 0.15);
        let bx_report = bx_mesh.audit_mesh_quality(Some(bx_vol));
        assert!(
            bx_report.watertight,
            "box must be watertight: {:?}",
            bx_report.issues
        );
        assert_eq!(bx_report.boundary_edge_count, 0);
        assert_eq!(bx_report.non_manifold_edge_count, 0);
        assert_eq!(bx_report.degenerate_triangle_count, 0);
        assert_eq!(bx_report.unique_welded_vertices, 8);
        assert!(bx_report.brep_volume_error_pct.unwrap() < 0.2);
        assert_eq!(bx_report.grade, MeshQualityGrade::Excellent);

        // 2. Cylinder
        let cyl = BrepSolid::make_cylinder(40.0, 80.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("cylinder");
        let cyl_vol = cyl.mass_properties().volume_mm3;
        let cyl_mesh = cyl.tessellate(0.04, 0.12);
        let cyl_report = cyl_mesh.audit_mesh_quality(Some(cyl_vol));
        assert!(
            cyl_report.watertight,
            "cylinder must be watertight: {:?}",
            cyl_report.issues
        );
        assert_eq!(cyl_report.boundary_edge_count, 0);
        assert_eq!(cyl_report.non_manifold_edge_count, 0);
        assert_eq!(cyl_report.degenerate_triangle_count, 0);
        assert!(
            cyl_report.brep_volume_error_pct.unwrap() < 0.2,
            "cylinder volume error too high: {:?}",
            cyl_report.brep_volume_error_pct
        );

        // 3. Boolean-cut holed cylinder (and filleted outer rim)
        let bore = BrepSolid::make_cylinder(15.0, 100.0, [0.0, -10.0, 0.0], [0.0, 1.0, 0.0])
            .expect("bore");
        let holed = cyl.cut(&bore).expect("boolean cut holed cylinder");
        let holed_vol = holed.mass_properties().volume_mm3;
        let holed_mesh = holed.tessellate(0.04, 0.12);
        let holed_report = holed_mesh.audit_mesh_quality(Some(holed_vol));
        assert!(
            holed_report.watertight,
            "holed cylinder must be watertight: {:?}",
            holed_report.issues
        );
        assert_eq!(holed_report.boundary_edge_count, 0);
        assert_eq!(holed_report.non_manifold_edge_count, 0);
        assert_eq!(holed_report.degenerate_triangle_count, 0);
        assert!(
            holed_report.brep_volume_error_pct.unwrap() < 0.2,
            "holed cylinder volume error too high: {:?}",
            holed_report.brep_volume_error_pct
        );

        // Also check filleted holed cylinder
        let outer_circ_edges: Vec<u32> = holed_mesh
            .edges
            .iter()
            .filter(|e| e.is_circular && e.radius_mm > 35.0)
            .map(|e| e.id)
            .collect();
        assert!(
            !outer_circ_edges.is_empty(),
            "expected outer circular edges"
        );
        let filleted = holed
            .fillet(&outer_circ_edges, 3.0)
            .expect("fillet holed cylinder");
        let fil_vol = filleted.mass_properties().volume_mm3;
        let fil_mesh = filleted.tessellate(0.04, 0.12);
        let fil_report = fil_mesh.audit_mesh_quality(Some(fil_vol));
        assert!(
            fil_report.watertight,
            "filleted holed cylinder must be watertight: {:?}",
            fil_report.issues
        );
        assert_eq!(fil_report.boundary_edge_count, 0);
        assert_eq!(fil_report.non_manifold_edge_count, 0);
        assert_eq!(fil_report.degenerate_triangle_count, 0);
        assert!(
            fil_report.brep_volume_error_pct.unwrap() < 0.2,
            "filleted holed cylinder volume error too high: {:?}",
            fil_report.brep_volume_error_pct
        );

        // 4. Open mesh (drop one triangle from box) must be flagged Defective with boundary edges
        let mut open_mesh = bx_mesh.clone();
        open_mesh.indices.truncate(open_mesh.indices.len() - 3);
        let open_report = open_mesh.audit_mesh_quality(Some(bx_vol));
        assert!(!open_report.watertight);
        assert_eq!(open_report.boundary_edge_count, 3);
        assert_eq!(open_report.grade, MeshQualityGrade::Defective);

        // 5. Non-manifold mesh (add extra fin triangle sharing an edge) must be flagged Defective
        let mut nm_mesh = bx_mesh;
        let extra_v = nm_mesh.positions.len() as u32;
        nm_mesh.positions.push([20.0, 30.0, 50.0]);
        let a = nm_mesh.indices[0];
        let b = nm_mesh.indices[1];
        nm_mesh.indices.extend_from_slice(&[a, b, extra_v]);
        let nm_report = nm_mesh.audit_mesh_quality(Some(bx_vol));
        assert!(!nm_report.watertight);
        assert!(nm_report.non_manifold_edge_count >= 1);
        assert_eq!(nm_report.grade, MeshQualityGrade::Defective);
    }

    #[test]
    fn inertia_tensor_matches_analytical_box_cylinder_and_rotated_solid() {
        let rel_err = |actual: f64, expected: f64| -> f64 {
            (actual - expected).abs() / expected.abs().max(1e-12)
        };
        let assert_orthonormal_rh = |t: &InertiaTensor| {
            let p1 = DVec3::from(t.p1_dir);
            let p2 = DVec3::from(t.p2_dir);
            let p3 = DVec3::from(t.p3_dir);
            assert!((p1.length() - 1.0).abs() < 1e-6);
            assert!((p2.length() - 1.0).abs() < 1e-6);
            assert!((p3.length() - 1.0).abs() < 1e-6);
            assert!(p1.dot(p2).abs() < 1e-6);
            assert!(p1.dot(p3).abs() < 1e-6);
            assert!(p2.dot(p3).abs() < 1e-6);
            assert!(
                p1.cross(p2).dot(p3) > 0.999999,
                "principal axes must be right-handed"
            );
            assert!(t.i1_mm5 <= t.i2_mm5 + 1e-6 && t.i2_mm5 <= t.i3_mm5 + 1e-6);
        };

        // 1. Box a=40, b=60, c=20 mm (42CrMo4 steel: 7.85 g/cm^3)
        let (a, b, c) = (40.0_f64, 60.0_f64, 20.0_f64);
        let density_g_cm3 = 7.85_f64;
        let bx = BrepSolid::make_box([a, b, c], [0.0, 0.0, 0.0]).expect("box");
        let vol_box = bx.mass_properties().volume_mm3;
        let m_box_kg = vol_box * density_g_cm3 * 1e-6;

        let t_box = bx.inertia_tensor();
        assert!(t_box.valid);
        assert_orthonormal_rh(&t_box);
        let mi_box = t_box.mass_inertia_kg_mm2(density_g_cm3);
        assert!(mi_box.valid);

        let exp_ixx = m_box_kg * (b * b + c * c) / 12.0;
        let exp_iyy = m_box_kg * (a * a + c * c) / 12.0;
        let exp_izz = m_box_kg * (a * a + b * b) / 12.0;
        assert!(
            rel_err(mi_box.ixx, exp_ixx) < 5e-4,
            "Box Ixx mismatch: got {}, expected {}",
            mi_box.ixx,
            exp_ixx
        );
        assert!(
            rel_err(mi_box.iyy, exp_iyy) < 5e-4,
            "Box Iyy mismatch: got {}, expected {}",
            mi_box.iyy,
            exp_iyy
        );
        assert!(
            rel_err(mi_box.izz, exp_izz) < 5e-4,
            "Box Izz mismatch: got {}, expected {}",
            mi_box.izz,
            exp_izz
        );
        assert!(mi_box.ixy.abs() < 1e-6);
        assert!(mi_box.ixz.abs() < 1e-6);
        assert!(mi_box.iyz.abs() < 1e-6);

        // Principal moments sorted ascending: Iyy < Ixx < Izz for a=40, b=60, c=20
        assert!(rel_err(mi_box.i1, exp_iyy) < 5e-4);
        assert!(rel_err(mi_box.i2, exp_ixx) < 5e-4);
        assert!(rel_err(mi_box.i3, exp_izz) < 5e-4);
        let rog_box = t_box.radii_of_gyration_mm(vol_box);
        assert!(rel_err(rog_box[0], ((a * a + c * c) / 12.0).sqrt()) < 5e-4);
        assert!(rel_err(rog_box[1], ((b * b + c * c) / 12.0).sqrt()) < 5e-4);
        assert!(rel_err(rog_box[2], ((a * a + b * b) / 12.0).sqrt()) < 5e-4);

        // Translation invariance for distant box
        let far_box = BrepSolid::make_box([a, b, c], [5000.0, -3000.0, 2000.0]).expect("far box");
        let t_far = far_box.inertia_tensor();
        assert!(t_far.valid);
        assert!(rel_err(t_far.ixx_mm5, t_box.ixx_mm5) < 1e-4);
        assert!(rel_err(t_far.iyy_mm5, t_box.iyy_mm5) < 1e-4);
        assert!(rel_err(t_far.izz_mm5, t_box.izz_mm5) < 1e-4);

        // 2. Cylinder R=50, H=100 mm along +Y
        let (r, h) = (50.0_f64, 100.0_f64);
        let cyl =
            BrepSolid::make_cylinder(r, h, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cylinder");
        let vol_cyl = cyl.mass_properties().volume_mm3;
        let m_cyl_kg = vol_cyl * density_g_cm3 * 1e-6;

        let t_cyl = cyl.inertia_tensor();
        assert!(t_cyl.valid);
        assert_orthonormal_rh(&t_cyl);
        let mi_cyl = t_cyl.mass_inertia_kg_mm2(density_g_cm3);

        let exp_cyl_iyy = 0.5 * m_cyl_kg * r * r;
        let exp_cyl_ixx = m_cyl_kg * (3.0 * r * r + h * h) / 12.0;
        assert!(
            rel_err(mi_cyl.iyy, exp_cyl_iyy) < 5e-4,
            "Cylinder Iyy mismatch: got {}, expected {}",
            mi_cyl.iyy,
            exp_cyl_iyy
        );
        assert!(
            rel_err(mi_cyl.ixx, exp_cyl_ixx) < 5e-4,
            "Cylinder Ixx mismatch: got {}, expected {}",
            mi_cyl.ixx,
            exp_cyl_ixx
        );
        assert!(
            rel_err(mi_cyl.izz, exp_cyl_ixx) < 5e-4,
            "Cylinder Izz mismatch: got {}, expected {}",
            mi_cyl.izz,
            exp_cyl_ixx
        );
        assert!(rel_err(mi_cyl.i1, exp_cyl_iyy) < 5e-4);
        assert!(rel_err(mi_cyl.i2, exp_cyl_ixx) < 5e-4);
        assert!(rel_err(mi_cyl.i3, exp_cyl_ixx) < 5e-4);
        // Principal axis 1 (minimum moment) must align with cylinder +Y/-Y axis.
        assert!(
            t_cyl.p1_dir[1].abs() > 0.9999,
            "Cylinder minimum principal axis must align with Y, got {:?}",
            t_cyl.p1_dir
        );
        let rog_cyl = t_cyl.radii_of_gyration_mm(vol_cyl);
        assert!(rel_err(rog_cyl[0], r / 2.0_f64.sqrt()) < 5e-4);
        assert!(rel_err(rog_cyl[1], ((3.0 * r * r + h * h) / 12.0).sqrt()) < 5e-4);

        // 3. Rotated box (40 x 10 x 10 rotated +45 deg about Z) verifies off-diagonal sign & I*p = i*p
        let bar = BrepSolid::make_box([40.0, 10.0, 10.0], [-20.0, -5.0, -5.0]).expect("bar");
        let rot_bar = bar
            .transformed([0.0, 0.0, 0.0], [0.0, 0.0, 45.0])
            .expect("rotated bar");
        let t_rot = rot_bar.inertia_tensor();
        assert!(t_rot.valid);
        assert_orthonormal_rh(&t_rot);
        let v_bar = 40.0 * 10.0 * 10.0;
        let exp_rot_ixy = -v_bar * (40.0_f64 * 40.0 - 10.0 * 10.0) / 24.0;
        assert!(
            rel_err(t_rot.ixy_mm5, exp_rot_ixy) < 5e-4,
            "Rotated box Ixy sign/magnitude mismatch: got {}, expected {}",
            t_rot.ixy_mm5,
            exp_rot_ixy
        );
        // Verify matrix-eigenvector identity I * p_k == i_k * p_k for all 3 principal axes.
        let m = t_rot.matrix_mm5();
        for (moment, axis) in [
            (t_rot.i1_mm5, t_rot.p1_dir),
            (t_rot.i2_mm5, t_rot.p2_dir),
            (t_rot.i3_mm5, t_rot.p3_dir),
        ] {
            let ip = [
                m[0][0] * axis[0] + m[0][1] * axis[1] + m[0][2] * axis[2],
                m[1][0] * axis[0] + m[1][1] * axis[1] + m[1][2] * axis[2],
                m[2][0] * axis[0] + m[2][1] * axis[1] + m[2][2] * axis[2],
            ];
            let err = DVec3::new(
                ip[0] - moment * axis[0],
                ip[1] - moment * axis[1],
                ip[2] - moment * axis[2],
            )
            .length();
            assert!(
                err / moment.max(1.0) < 1e-5,
                "Eigenvalue equation I*p == i*p failed: err={err}, moment={moment}"
            );
        }
    }

    #[test]
    fn stl_roundtrip_unifies_coplanar_box_faces_and_preserves_volume() {
        let bx = BrepSolid::make_box([40.0, 25.0, 18.0], [0.0, 0.0, 0.0]).expect("box");
        let v_orig = bx.mass_properties().volume_mm3;

        let tmp = std::env::temp_dir().join("hainbuch_v12_stl_unify_box.stl");
        bx.export_stl(&tmp, 0.05).expect("export stl");
        let reimported = BrepSolid::import_stl(&tmp).expect("import stl");
        let _ = std::fs::remove_file(&tmp);

        let mp = reimported.mass_properties();
        assert_eq!(mp.num_solids, 1);
        assert_eq!(
            mp.num_faces, 6,
            "coplanar STL unification must merge 12 box triangles into 6 planar faces, got {}",
            mp.num_faces
        );
        let vol_err_pct = ((mp.volume_mm3 - v_orig).abs() / v_orig) * 100.0;
        assert!(
            vol_err_pct < 0.1,
            "STL round-trip volume error must be < 0.1%, got {vol_err_pct:.4}%"
        );
    }

    #[test]
    fn obj_and_gltf_export_with_deflection_refine_mesh_resolution() {
        let cyl = BrepSolid::make_cylinder(30.0, 60.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("cylinder");

        let obj_coarse = std::env::temp_dir().join("hainbuch_v12_coarse.obj");
        let obj_fine = std::env::temp_dir().join("hainbuch_v12_fine.obj");
        cyl.export_obj_with_deflection(&obj_coarse, 0.5)
            .expect("coarse obj");
        cyl.export_obj_with_deflection(&obj_fine, 0.03)
            .expect("fine obj");
        let obj_c_tris = std::fs::read_to_string(&obj_coarse)
            .expect("read coarse obj")
            .lines()
            .filter(|l| l.starts_with("f "))
            .count();
        let obj_f_tris = std::fs::read_to_string(&obj_fine)
            .expect("read fine obj")
            .lines()
            .filter(|l| l.starts_with("f "))
            .count();
        let _ = std::fs::remove_file(&obj_coarse);
        let _ = std::fs::remove_file(&obj_fine);
        assert!(
            obj_f_tris > obj_c_tris * 2,
            "fine OBJ export must have >2x triangles of coarse (coarse={obj_c_tris}, fine={obj_f_tris})"
        );

        let gltf_coarse = std::env::temp_dir().join("hainbuch_v12_coarse.gltf");
        let gltf_fine = std::env::temp_dir().join("hainbuch_v12_fine.gltf");
        cyl.export_gltf_with_deflection(&gltf_coarse, 0.5)
            .expect("coarse gltf");
        cyl.export_gltf_with_deflection(&gltf_fine, 0.03)
            .expect("fine gltf");
        let gltf_c_len = std::fs::metadata(&gltf_coarse)
            .expect("coarse gltf meta")
            .len();
        let gltf_f_len = std::fs::metadata(&gltf_fine).expect("fine gltf meta").len();
        let _ = std::fs::remove_file(&gltf_coarse);
        let _ = std::fs::remove_file(&gltf_fine);
        assert!(
            gltf_f_len > gltf_c_len * 2,
            "fine glTF export must be >2x size of coarse (coarse={gltf_c_len} B, fine={gltf_f_len} B)"
        );

        let err = cyl
            .export_obj_with_deflection(&obj_coarse, 0.0)
            .expect_err("zero deflection must fail");
        assert_eq!(err.code, KernelErrorCode::InvalidInput);
        let err = cyl
            .export_gltf_with_deflection(&gltf_coarse, -0.1)
            .expect_err("negative deflection must fail");
        assert_eq!(err.code, KernelErrorCode::InvalidInput);
        let err = cyl
            .export_obj_with_deflection(&obj_coarse, 2.0e6)
            .expect_err("excessive deflection must fail with InvalidInput");
        assert_eq!(err.code, KernelErrorCode::InvalidInput);
    }

    #[test]
    fn audit_mesh_quality_rejects_degenerate_and_oob_meshes_as_non_watertight_defective() {
        // Mesh with 4 out-of-bounds triangles must NEVER be reported watertight
        let bad_mesh = RenderMesh {
            positions: vec![[0.0, 0.0, 0.0]; 3],
            normals: vec![[0.0, 1.0, 0.0]; 3],
            indices: vec![0, 1, 99, 0, 1, 99, 0, 1, 99, 0, 1, 99],
            ..Default::default()
        };
        let rep = bad_mesh.audit_mesh_quality(None);
        assert!(!rep.watertight);
        assert_eq!(rep.grade, MeshQualityGrade::Defective);

        // Mesh with |coord| > 1e11 vertices must be Defective & non-watertight
        let huge_mesh = RenderMesh {
            positions: vec![
                [0.0, 0.0, 0.0],
                [1.0e12, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            normals: vec![[0.0, 1.0, 0.0]; 4],
            indices: vec![0, 1, 2, 0, 2, 3, 0, 3, 1, 1, 3, 2],
            ..Default::default()
        };
        let rep_huge = huge_mesh.audit_mesh_quality(None);
        assert!(!rep_huge.watertight);
        assert_eq!(rep_huge.grade, MeshQualityGrade::Defective);
    }

    #[test]
    fn occt_bridge_hardening_plane_frames_pipes_compound_and_tnp_history() {
        // 1. PlaneFrame::offset with non-finite or zero normal preserves origin cleanly.
        let bad_frame = PlaneFrame {
            origin: [1.0, 2.0, 3.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [f64::NAN, 0.0, 0.0],
        };
        assert_eq!(bad_frame.offset(10.0).origin, [1.0, 2.0, 3.0]);
        let zero_frame = PlaneFrame {
            origin: [4.0, 5.0, 6.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [0.0, 0.0, 0.0],
        };
        assert_eq!(zero_frame.offset(10.0).origin, [4.0, 5.0, 6.0]);

        // 2. Collinear plane frame rejected by ellipse, bspline extrude, and 2D projection.
        let collinear = PlaneFrame {
            origin: [0.0, 0.0, 0.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [2.0, 0.0, 0.0],
            normal: [0.0, 0.0, 1.0],
        };
        assert!(BrepSolid::extrude_ellipse_on_frame(
            &collinear, 0.0, 0.0, 10.0, 6.0, 0.0, 5.0, false
        )
        .is_err());
        assert!(BrepSolid::extrude_bspline_on_frame(
            &collinear,
            &[[0.0, 0.0], [10.0, 0.0], [5.0, 8.0]],
            5.0,
            false,
        )
        .is_err());

        // 3. Single-arc hollow pipe elbow & rejection of tiny 0 < inner_radius <= 1e-4.
        let r_bend = 20.0;
        let mid_c = r_bend * std::f64::consts::FRAC_1_SQRT_2;
        let single_arc = [PipeCenterlineSeg::Arc3Pt {
            start: [r_bend, 0.0, 0.0],
            mid: [mid_c, mid_c, 0.0],
            end: [0.0, r_bend, 0.0],
        }];
        assert!(
            BrepSolid::sweep_pipe_wire_segments(&single_arc, 4.0, 5e-5).is_err(),
            "0 < inner_radius <= 1e-4 must not silently fall back to a solid pipe"
        );
        let hollow_elbow = BrepSolid::sweep_pipe_wire_segments(&single_arc, 4.0, 2.5)
            .expect("single-arc hollow elbow pipe");
        assert!(hollow_elbow.validate_geometry_report().is_valid);
        let expected_vol = (std::f64::consts::PI * (4.0_f64.powi(2) - 2.5_f64.powi(2)))
            * (0.5 * std::f64::consts::PI * r_bend);
        let actual_vol = hollow_elbow.mass_properties().volume_mm3;
        assert!(
            ((actual_vol - expected_vol) / expected_vol).abs() < 0.02,
            "single-arc hollow elbow vol mismatch: actual={actual_vol:.2}, expected={expected_vol:.2}"
        );

        // 4. Loft rejects mismatched trailing coordinates.
        let bad_loft = BrepSolid::loft_polygons(
            &[
                vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [5.0, 10.0, 0.0]],
                vec![[0.0, 0.0, 10.0], [10.0, 0.0, 10.0], [5.0, 10.0, 10.0]],
            ],
            false,
        );
        assert!(bad_loft.is_ok());

        // 5. 3-edge corner fillet records vertex corner patch in operation_history.
        let bx = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("box");
        let mesh = bx.tessellate(0.2, 0.25);
        // Find all 3 edges meeting at corner (0, 0, 0)
        let corner_edges: Vec<u32> = mesh
            .edges
            .iter()
            .filter(|e| {
                let d0 = (e.bbox_min[0] as f64)
                    .hypot((e.bbox_min[1] as f64).hypot(e.bbox_min[2] as f64));
                d0 < 1e-3
            })
            .map(|e| e.id)
            .collect();
        assert_eq!(corner_edges.len(), 3, "box corner (0,0,0) has 3 edges");
        let filleted = bx.fillet(&corner_edges, 2.5).expect("3-edge corner fillet");
        let f_faces = filleted.mass_properties().num_faces;
        let f_hist = filleted.operation_history();
        assert_eq!(
            f_hist.entries.len() as u32,
            f_faces,
            "all {f_faces} faces including 3-edge vertex blend patch must be recorded in TNP history"
        );

        // 6. move_face on planar face preserves target face_id as FromInputA instead of deleting it.
        let top_fid = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[2] > 0.99)
            .expect("top +Z face")
            .id;
        let pushed = bx.move_face(top_fid, 5.0).expect("move_face +5");
        let phist = pushed.operation_history();
        assert!(
            phist
                .entries
                .iter()
                .any(|e| e.role == FaceHistoryRole::FromInputA && e.source_id == top_fid),
            "pushed planar face_id={top_fid} must survive as FromInputA in TNP history"
        );
        assert!(!phist.deleted_a_faces.contains(&top_fid));

        // 7. No-op section_half_space and fuse_many(&[]) produce fresh identity history (not stale fillet history).
        let noop_sec = filleted
            .section_half_space([0.0, 0.0, 1.0], 100.0)
            .expect("noop section");
        assert!(noop_sec
            .operation_history()
            .entries
            .iter()
            .all(|e| e.role == FaceHistoryRole::FromInputA));
        let noop_fuse = filleted.fuse_many(&[]).expect("noop fuse_many");
        assert!(noop_fuse
            .operation_history()
            .entries
            .iter()
            .all(|e| e.role == FaceHistoryRole::FromInputA));
        let noop_cut = filleted.cut_many(&[]).expect("noop cut_many");
        assert!(noop_cut
            .operation_history()
            .entries
            .iter()
            .all(|e| e.role == FaceHistoryRole::FromInputA));

        // 8. project_hlr rejects zero view dir; trim_by_plane rejects overflow normal; combine_compound deep-copies.
        let hlr_zero = bx.project_hlr([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], 0.2);
        assert!(hlr_zero.visible.is_empty() && hlr_zero.hidden.is_empty());
        assert!(bx
            .trim_by_plane([0.0, 0.0, 0.0], [1e200, 0.0, 0.0])
            .is_err());

        let bx2 = BrepSolid::make_box([10.0, 10.0, 10.0], [30.0, 0.0, 0.0]).expect("box2");
        let comp = bx.combine_compound(&bx2).expect("compound");
        let cmesh = comp.tessellate(0.5, 0.5);
        assert!(!cmesh.positions.is_empty());
        assert_eq!(bx.mass_properties().num_solids, 1);
    }

    #[test]
    fn brep_point_projection_and_cylindrical_topology_bounds_are_exact() {
        // 1. Exact B-Rep point projection onto curved cylinder (FIX-02 FFI) achieves sub-nanometer
        //    precision even when the tessellation is coarse.
        let cyl =
            BrepSolid::make_cylinder(25.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
        let pts = vec![
            [25.0, 20.0, 0.0],
            [25.0 * 0.5_f64.sqrt(), 10.0, 25.0 * 0.5_f64.sqrt()],
            [25.05, 30.0, 0.0], // +50 um outside
            [24.97, 15.0, 0.0], // -30 um inside
        ];
        let cands = vec![Vec::new(); pts.len()];
        let projs = cyl.project_points_to_faces(&pts, &cands);
        assert_eq!(projs.len(), 4);
        assert!(projs[0].valid && projs[0].signed_distance_mm.abs() < 1e-9);
        assert!(projs[1].valid && projs[1].signed_distance_mm.abs() < 1e-9);
        assert!(projs[2].valid && (projs[2].signed_distance_mm - 0.05).abs() < 1e-6);
        assert!(projs[3].valid && (projs[3].signed_distance_mm + 0.03).abs() < 1e-6);

        // 2. Exact topological cylinder bounds (FIX-11): 360° through-bore vs 90° concave fillet.
        let base = BrepSolid::make_box([40.0, 10.0, 40.0], [0.0, 0.0, 0.0]).expect("base");
        let wall = BrepSolid::make_box([40.0, 30.0, 10.0], [0.0, 0.0, 30.0]).expect("wall");
        let l_bracket = base.fuse(&wall).expect("fuse L");
        let hole =
            BrepSolid::make_cylinder(4.0, 20.0, [20.0, -5.0, 15.0], [0.0, 1.0, 0.0]).expect("hole");
        let holed = l_bracket.cut(&hole).expect("cut hole");
        let pre_mesh = holed.tessellate(0.25, 0.35);
        // Inner 90° L-corner edge at Y=10, Z=30, length=40
        let inner_edge = pre_mesh
            .edges
            .iter()
            .find(|e| {
                (e.length_mm - 40.0).abs() < 0.2
                    && (e.midpoint[1] - 10.0).abs() < 0.2
                    && (e.midpoint[2] - 30.0).abs() < 0.2
            })
            .expect("inner L edge");
        let filleted = holed.fillet(&[inner_edge.id], 3.0).expect("fillet R3");
        let mesh = filleted.tessellate(0.25, 0.35);
        let bore_face = mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && f.is_internal && (f.radius_mm - 4.0).abs() < 0.1)
            .expect("drilled bore face");
        let fillet_face = mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && f.is_internal && (f.radius_mm - 3.0).abs() < 0.1)
            .expect("concave fillet face");
        assert!(
            bore_face.has_closed_circular_edge
                && (bore_face.cyl_u_span_rad - 2.0 * std::f64::consts::PI).abs() < 0.05,
            "360° drilled hole must report closed circular edge & 2*PI U-span: {bore_face:?}"
        );
        assert!(
            !fillet_face.has_closed_circular_edge
                && (fillet_face.cyl_u_span_rad - std::f64::consts::FRAC_PI_2).abs() < 0.05
                && (fillet_face.cyl_v_span_mm - 40.0).abs() < 0.2,
            "90° concave fillet must report PI/2 U-span, 40 mm V-span & no closed circle: {fillet_face:?}"
        );
    }

    #[test]
    fn v17_7_surface_continuity_g0_g1_g2_and_local_tolerances() {
        // 1. Sharp axis-aligned box: 12 interior 90° edges -> 12 G0, 0 G1, 0 G2, tight tolerances.
        let bx = BrepSolid::make_box([40.0, 30.0, 20.0], [0.0, 0.0, 0.0]).expect("box");
        let rep_box = bx.audit_surface_continuity();
        assert_eq!(rep_box.evaluated_edge_count, 12);
        assert_eq!(rep_box.g0_edge_count, 12);
        assert_eq!(rep_box.g1_edge_count, 0);
        assert_eq!(rep_box.g2_edge_count, 0);
        assert!(
            (rep_box.max_normal_angle_deg - 90.0).abs() < 1e-4,
            "Box dihedral angle must be 90 deg, got {}",
            rep_box.max_normal_angle_deg
        );
        assert!(rep_box.max_edge_gap_mm < 1e-6);
        assert!(rep_box.max_vertex_tol_mm < 1e-4 && rep_box.max_edge_tol_mm < 1e-4);

        // 2. Filleted box (single R3 edge): creates 2 plane-to-cylinder tangent transitions (G1!)
        let mesh = bx.tessellate(0.5, 0.35);
        let top_edge = mesh
            .edges
            .iter()
            .find(|e| (e.length_mm - 40.0).abs() < 0.1 && e.midpoint[2] > 19.0)
            .expect("top 40 mm edge");
        let filleted = bx.fillet(&[top_edge.id], 3.0).expect("fillet R3");
        let rep_fil = filleted.audit_surface_continuity();
        assert_eq!(
            rep_fil.g1_edge_count, 2,
            "Single R3 fillet must produce exactly 2 G1 tangent edges (plane-to-cylinder), got {rep_fil:?}"
        );
        assert!(
            rep_fil.max_g1_angle_deg < 0.25,
            "Fillet G1 tangent error must be < 0.25 deg, got {}",
            rep_fil.max_g1_angle_deg
        );
        assert!(
            rep_fil.max_curvature_jump_rel > 0.9,
            "Plane-to-cylinder fillet must report curvature discontinuity (~1.0), got {}",
            rep_fil.max_curvature_jump_rel
        );
        assert!(rep_fil.max_edge_gap_mm < 1e-4);

        // 3. Split planar face: interior split seam between two coplanar faces is G2 continuous.
        let top_face = mesh
            .faces
            .iter()
            .find(|f| f.normal[2] > 0.95)
            .expect("top face");
        let split_plane = PlaneFrame::right().offset(20.0);
        let split_solid = bx
            .split_face(top_face.id, &split_plane)
            .expect("split top face");
        let rep_split = split_solid.audit_surface_continuity();
        assert!(
            rep_split.g2_edge_count >= 1,
            "Coplanar split seam must be classified as G2 curvature-continuous, got {rep_split:?}"
        );
        assert!(rep_split.max_g1_angle_deg < 1e-3);
    }

    #[test]
    fn v19_1_1_occt_cancel_guard_is_not_send_not_sync_and_safe_under_out_of_order_drop() {
        // Compile-time negative trait assertions: if `ScopedOcctCancelGuard` ever becomes `Send`
        // or `Sync`, these calls fail to compile with E0283 ambiguity!
        trait AssertNotSend<Marker = ()> {
            fn assert_not_send() {}
        }
        impl<T: ?Sized> AssertNotSend<()> for T {}
        struct IsSend;
        impl<T: ?Sized + Send> AssertNotSend<IsSend> for T {}

        trait AssertNotSync<Marker = ()> {
            fn assert_not_sync() {}
        }
        impl<T: ?Sized> AssertNotSync<()> for T {}
        struct IsSync;
        impl<T: ?Sized + Sync> AssertNotSync<IsSync> for T {}

        <ScopedOcctCancelGuard as AssertNotSend<_>>::assert_not_send();
        <ScopedOcctCancelGuard as AssertNotSync<_>>::assert_not_sync();

        assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 0);
        assert!(!ScopedOcctCancelGuard::current_thread_is_cancelled());

        // Out-of-order nested guard drop: drop `ga` BEFORE `gb`, then drop `gb`
        let fa = KernelCancelFlag::new();
        let fb = KernelCancelFlag::new();
        let ga = ScopedOcctCancelGuard::bind(&fa);
        let gb = ScopedOcctCancelGuard::bind(&fb);
        assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 2);
        drop(ga);
        assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 1);
        assert!(!ScopedOcctCancelGuard::current_thread_is_cancelled());
        fb.cancel();
        assert!(ScopedOcctCancelGuard::current_thread_is_cancelled());
        drop(gb);
        assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 0);
        assert!(!ScopedOcctCancelGuard::current_thread_is_cancelled());

        // Lexically scoped closure API `with_occt_cancellation` cleans up cleanly even on unwind
        let fc = KernelCancelFlag::new();
        fc.cancel();
        let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            with_occt_cancellation(&fc, || {
                assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 1);
                assert!(ScopedOcctCancelGuard::current_thread_is_cancelled());
                panic!("simulated unwind");
            })
        }));
        assert!(res.is_err());
        assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 0);
        assert!(!ScopedOcctCancelGuard::current_thread_is_cancelled());
    }

    #[test]
    fn v19_8_d0_min_gap_guard_shapefix_budget_and_thin_shell_tolerance_scaling() {
        // 1. Intersecting (d == 0) coaxial thin-wall cut (0.05 mm wall, all edges > 93 mm)
        //    must populate min_gap_guard_mm ~0.05 mm and tighten max_allowed_fuzzy_mm <= 3e-5 mm.
        let od = BrepSolid::make_cylinder(15.0, 35.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("outer cyl");
        let id = BrepSolid::make_cylinder(14.95, 39.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0])
            .expect("inner cyl");
        let ring = od.cut(&id).expect("0.05 mm thin-wall ring cut");
        let br = ring.boolean_recovery_report();
        assert!(br.used_boolean);
        assert!(
            br.min_gap_guard_mm > 0.045 && br.min_gap_guard_mm < 0.055,
            "d==0 coaxial 0.05 mm cut must report min_gap_guard_mm ~0.05, got {br:?}"
        );
        assert!(
            br.max_allowed_fuzzy_mm <= 3.0e-5,
            "0.05 mm thin wall must cap max_allowed_fuzzy_mm <= 3e-5 mm, got {br:?}"
        );
        assert!(ring.validate_geometry_report().is_valid);
        assert!(ring.max_local_tolerance_mm() <= 5e-4);

        // 2. Scaled thin-wall shell tolerance: 0.002 mm (2 um) micro-shell succeeds cleanly
        //    with exact volume and max_local_tolerance_mm <= 2e-5 (200x tighter than old 1e-3).
        let micro = BrepSolid::make_box([1.0, 1.0, 1.0], [0.0, 0.0, 0.0]).expect("micro box");
        let mmesh = micro.tessellate(0.05, 0.2);
        let top_fid = mmesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top face")
            .id;
        let shelled = micro.shell(&[top_fid], 0.002).expect("2 um micro shell");
        assert!(shelled.validate_geometry_report().is_valid);
        let v_sh = shelled.mass_properties().volume_mm3;
        let exp_sh = 1.0 - 0.996 * 0.998 * 0.996;
        assert!((v_sh - exp_sh).abs() / exp_sh < 1e-3 && v_sh < 1.0);
        assert!(shelled.max_local_tolerance_mm() <= 2e-5);

        // 2b. Filleted extruded prism shell (20x15x25 + R=4.0 vertical edge fillet + Shell t=2.0):
        //     Shelling CapTop produces a clean hollow solid (V < V_before), while shelling a side
        //     face tangent to the R=4 fillet must fail closed instead of returning an unshelled no-op!
        let fprism = BrepSolid::extrude_polygon(
            PlaneFrame::top(),
            &[[-30.0, -22.5], [-10.0, -22.5], [-10.0, -7.5], [-30.0, -7.5]],
            25.0,
            false,
        )
        .expect("fprism");
        let fbm = fprism.tessellate(0.35, 0.25);
        let fb_ve = fbm
            .edges
            .iter()
            .find(|e| (e.bbox_max[1] - e.bbox_min[1]).abs() > 20.0)
            .expect("fb vert edge")
            .id;
        let fbox_fil = fprism.fillet(&[fb_ve], 4.0).expect("R4 fillet");
        let v_fil = fbox_fil.mass_properties().volume_mm3;
        let fil_mesh = fbox_fil.tessellate(0.35, 0.25);
        let fil_top = fil_mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("fil top")
            .id;
        let fil_ok = fbox_fil
            .shell(&[fil_top], 2.0)
            .expect("filleted box shell t=2.0 on top face");
        let fil_aud = fil_ok.validate_geometry_report();
        assert!(
            fil_aud.is_valid && fil_aud.open_shell_count == 0 && fil_aud.volume_mm3 < v_fil * 0.6,
            "filleted box shell must be valid, watertight, and genuinely hollowed: {fil_aud:?}"
        );
        // Removing a side face tangent to the R=4 fillet cannot be closed at t=2.0 -> must fail closed!
        let tangent_side = fil_mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[0] < -0.9)
            .expect("-X side face tangent to R4 fillet")
            .id;
        assert!(
            fbox_fil.shell(&[tangent_side], 2.0).is_err(),
            "Shell on tangent-to-fillet face must fail closed instead of returning silent unshelled no-op"
        );

        // 3. UnifySameDomain merge face-history emits BOTH A and B parents for merged faces.
        let b1 = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("b1");
        let b2 = BrepSolid::make_box([20.0, 20.0, 20.0], [20.0, 0.0, 0.0]).expect("b2");
        let fused = b1.fuse(&b2).expect("coplanar fuse");
        let hist = fused.operation_history();
        let mut a_outs = std::collections::HashSet::new();
        let mut b_outs = std::collections::HashSet::new();
        for e in &hist.entries {
            match e.role {
                FaceHistoryRole::FromInputA => {
                    a_outs.insert(e.out_face_id);
                }
                FaceHistoryRole::FromInputB => {
                    b_outs.insert(e.out_face_id);
                }
                _ => {}
            }
        }
        let shared_merges = a_outs.intersection(&b_outs).count();
        assert_eq!(
            shared_merges, 4,
            "coplanar touching-box fuse must emit BOTH A and B parents for all 4 merged faces"
        );
    }

    #[test]
    fn kernel_sha256_nist_vectors_and_authoritative_tessellation_provenance() {
        // 1. FIPS 180-4 SHA-256 NIST test vectors
        let hash_of = |s: &[u8]| {
            let mut h = KernelSha256::new();
            h.update(s);
            sha256_bytes_to_hex(h.finalize())
        };
        assert_eq!(
            hash_of(b""),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
        );
        assert_eq!(
            hash_of(b"abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        assert_eq!(
            hash_of(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"
        );
        // Streaming chunked update must match single-shot update
        let mut h_stream = KernelSha256::new();
        h_stream.update(b"abcdbcdecdefdefg");
        h_stream.update(b"efghfghighijhijkijkljklmklmn");
        h_stream.update(b"lmnomnopnopq");
        assert_eq!(
            sha256_bytes_to_hex(h_stream.finalize()),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"
        );

        // 2. Authoritative tessellation minting, deep_copy compatibility, and tamper invalidation
        let solid = BrepSolid::make_box([40.0, 20.0, 30.0], [250_000.0, 0.0, 0.0]).expect("box");
        let auth = solid
            .tessellate_authoritative(0.25, 0.30)
            .expect("authoritative tessellation");
        assert!(auth.verify_against(&solid).is_ok());

        let solid_copy = solid.deep_copy().expect("deep_copy");
        assert!(auth.verify_against(&solid_copy).is_ok());

        let foreign = BrepSolid::make_box([40.0, 20.0, 30.0], [250_000.5, 0.0, 0.0]).expect("box2");
        assert!(auth.verify_against(&foreign).is_err());

        // Single vertex mutation invalidates provenance immediately
        let mut mut_vert = auth.mesh().clone();
        mut_vert.local_positions[0][0] += 1e-4_f32;
        assert!(auth.provenance().verify_against(&solid, &mut_vert).is_err());
        assert!(solid
            .lookup_authoritative_tessellation_provenance(&mut_vert)
            .is_none());

        // Single vert_face_ids flip invalidates provenance immediately
        let mut mut_fid = auth.mesh().clone();
        mut_fid.vert_face_ids[0] = if mut_fid.vert_face_ids[0] == 1 { 2 } else { 1 };
        assert!(auth.provenance().verify_against(&solid, &mut_fid).is_err());

        // Single triangle winding swap invalidates provenance immediately
        let mut mut_idx = auth.mesh().clone();
        mut_idx.indices.swap(1, 2);
        assert!(auth.provenance().verify_against(&solid, &mut_idx).is_err());

        // Exhaustive geometric verification passes genuine mesh AND catches all corruptions directly
        let mp = solid.mass_properties();
        let rep = solid
            .verify_mesh_exhaustive(auth.mesh(), &mp)
            .expect("exhaustive verify on genuine 250 m box");
        assert_eq!(rep.checked_faces, mp.num_faces);
        assert_eq!(rep.checked_vertices, auth.mesh().positions.len() as u64);
        assert_eq!(
            rep.checked_triangles,
            (auth.mesh().indices.len() / 3) as u64
        );
        assert!(!rep.used_authoritative_provenance);
        assert!(solid.verify_mesh_exhaustive(&mut_fid, &mp).is_err());
        assert!(solid.verify_mesh_exhaustive(&mut_idx, &mp).is_err());
    }

    #[test]
    fn cold_external_verifier_closes_microface_and_single_sheet_coverage_loopholes() {
        // 1. Positive-area micro-face (6.4e-5 mm^2 <= 1e-4 mm^2): intact passes, dropped triangles fail closed
        let base = BrepSolid::make_box([20.0, 20.0, 20.0], [-10.0, 0.0, -10.0]).expect("base");
        let pin = BrepSolid::make_box([0.008, 2.0, 0.008], [-0.004, 19.0, -0.004]).expect("pin");
        let micro_solid = base.fuse(&pin).expect("fuse micro pin");
        let micro_mp = micro_solid.mass_properties();
        let micro_auth = micro_solid
            .tessellate_authoritative(0.05, 0.25)
            .expect("micro authoritative tessellation");
        let micro_fid = micro_auth
            .mesh()
            .faces
            .iter()
            .find(|f| f.area_mm2 > 1e-6 && f.area_mm2 <= 1e-4)
            .expect("genuine micro face <= 1e-4 mm^2")
            .id;
        assert!(micro_solid
            .verify_mesh_exhaustive(micro_auth.mesh(), &micro_mp)
            .is_ok());

        let mut dropped_micro = micro_auth.mesh().clone();
        let mut kept_indices = Vec::with_capacity(dropped_micro.indices.len());
        for tri in dropped_micro.indices.as_chunks::<3>().0 {
            if dropped_micro.vert_face_ids[tri[0] as usize] != micro_fid {
                kept_indices.extend_from_slice(tri);
            }
        }
        dropped_micro.indices = kept_indices;
        assert!(
            !validate_mesh_completeness_for_minting(&dropped_micro),
            "Minting completeness guard must reject missing positive-area micro-face"
        );
        assert!(
            micro_solid
                .verify_mesh_exhaustive(&dropped_micro, &micro_mp)
                .is_err(),
            "Cold external verifier must reject missing positive-area micro-face"
        );

        // 2. Overlapping/duplicated triangles matching total area & centroid on a planar face must fail closed
        let box_solid = BrepSolid::make_box([20.0, 20.0, 20.0], [-10.0, 0.0, -10.0]).expect("box");
        let box_mp = box_solid.mass_properties();
        let box_mesh = box_solid.tessellate(0.25, 0.25);
        let top_face = box_mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.99)
            .expect("top face");
        let top_fid = top_face.id;
        let top_n = top_face.normal;

        let mut dup_mesh = box_mesh.clone();
        dup_mesh.indices = box_mesh
            .indices
            .as_chunks::<3>()
            .0
            .iter()
            .filter(|t| box_mesh.vert_face_ids[t[0] as usize] != top_fid)
            .flatten()
            .copied()
            .collect();
        let push_v = |m: &mut RenderMesh, p: [f64; 3]| -> u32 {
            let idx = m.positions.len() as u32;
            m.positions.push([p[0] as f32, p[1] as f32, p[2] as f32]);
            if !m.local_positions.is_empty() {
                m.local_positions.push([
                    (p[0] - m.origin_offset_mm[0]) as f32,
                    (p[1] - m.origin_offset_mm[1]) as f32,
                    (p[2] - m.origin_offset_mm[2]) as f32,
                ]);
            }
            m.normals.push(top_n);
            m.vert_face_ids.push(top_fid);
            idx
        };
        // Shifted overlapping strips [-6,4]x[-10,10] and [-4,6]x[-10,10] -> exact area 400, centroid (0,20,0)
        let l0 = push_v(&mut dup_mesh, [-6.0, 20.0, -10.0]);
        let l1 = push_v(&mut dup_mesh, [-6.0, 20.0, 10.0]);
        let l2 = push_v(&mut dup_mesh, [4.0, 20.0, 10.0]);
        let l3 = push_v(&mut dup_mesh, [4.0, 20.0, -10.0]);
        let r0 = push_v(&mut dup_mesh, [-4.0, 20.0, -10.0]);
        let r1 = push_v(&mut dup_mesh, [-4.0, 20.0, 10.0]);
        let r2 = push_v(&mut dup_mesh, [6.0, 20.0, 10.0]);
        let r3 = push_v(&mut dup_mesh, [6.0, 20.0, -10.0]);
        dup_mesh
            .indices
            .extend_from_slice(&[l0, l1, l2, l0, l2, l3, r0, r1, r2, r0, r2, r3]);
        assert!(
            box_solid.verify_mesh_exhaustive(&dup_mesh, &box_mp).is_err(),
            "Cold external verifier must reject shifted disjoint-edge overlapping strips matching area+centroid"
        );
    }

    #[test]
    fn provenance_trust_tier_and_exact_2d_overlap_and_planar_boundaries() {
        let strip_face = |mesh: &RenderMesh, target_fid: u32| -> RenderMesh {
            let mut out = mesh.clone();
            out.indices = mesh
                .indices
                .as_chunks::<3>()
                .0
                .iter()
                .filter(|t| mesh.vert_face_ids[t[0] as usize] != target_fid)
                .flatten()
                .copied()
                .collect();
            out
        };
        let push_v = |m: &mut RenderMesh, p: [f64; 3], n: [f32; 3], fid: u32| -> u32 {
            let idx = m.positions.len() as u32;
            m.positions.push([p[0] as f32, p[1] as f32, p[2] as f32]);
            if !m.local_positions.is_empty() {
                m.local_positions.push([
                    (p[0] - m.origin_offset_mm[0]) as f32,
                    (p[1] - m.origin_offset_mm[1]) as f32,
                    (p[2] - m.origin_offset_mm[2]) as f32,
                ]);
            }
            m.normals.push(n);
            m.vert_face_ids.push(fid);
            idx
        };

        // 0. Enum contract (Copy, Clone, Eq, Hash, release-grade predicate, stable labels)
        assert!(MeshProvenanceTrust::AuthoritativeCoupled.is_release_grade());
        assert!(!MeshProvenanceTrust::ColdExternalHeuristic.is_release_grade());
        assert_eq!(
            MeshProvenanceTrust::AuthoritativeCoupled.as_str(),
            "AuthoritativeCoupled"
        );
        assert_eq!(
            MeshProvenanceTrust::ColdExternalHeuristic.as_str(),
            "ColdExternalHeuristic"
        );
        let mut tier_set = std::collections::HashSet::new();
        tier_set.insert(MeshProvenanceTrust::AuthoritativeCoupled);
        tier_set.insert(MeshProvenanceTrust::ColdExternalHeuristic);
        assert_eq!(tier_set.len(), 2);

        // === Planar 20x20x20 box ===
        let box_solid = BrepSolid::make_box([20.0, 20.0, 20.0], [-10.0, 0.0, -10.0]).expect("box");
        let box_mp = box_solid.mass_properties();
        let box_auth = box_solid
            .tessellate_authoritative(0.25, 0.25)
            .expect("box authoritative");
        let box_mesh = box_auth.mesh();
        let top_face = box_mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.99)
            .expect("top face");
        let top_fid = top_face.id;
        let top_n = top_face.normal;
        let y_top = 20.0_f64;

        // Authoritative coupled checks (explicit seal, ledger hit, deep_copy cross-instance hit)
        assert_eq!(
            box_solid
                .verify_mesh_provenance_trust(box_mesh, Some(box_auth.provenance()))
                .expect("explicit authoritative seal"),
            MeshProvenanceTrust::AuthoritativeCoupled
        );
        assert_eq!(
            box_solid
                .verify_mesh_provenance_trust(box_mesh, None)
                .expect("ledger authoritative hit"),
            MeshProvenanceTrust::AuthoritativeCoupled
        );
        let box_copy = box_solid.deep_copy().expect("deep copy box");
        assert_eq!(
            box_copy
                .verify_mesh_provenance_trust(box_mesh, Some(box_auth.provenance()))
                .expect("deep copy explicit seal"),
            MeshProvenanceTrust::AuthoritativeCoupled
        );
        assert_eq!(
            box_copy
                .verify_mesh_provenance_trust(box_mesh, None)
                .expect("deep copy ledger canonical brep match"),
            MeshProvenanceTrust::AuthoritativeCoupled
        );

        // Cold external valid mesh (reordered triangles -> different SHA-256, not in ledger)
        let mut box_reordered = box_mesh.clone();
        if box_reordered.indices.len() >= 6 {
            let t0 = [
                box_reordered.indices[0],
                box_reordered.indices[1],
                box_reordered.indices[2],
            ];
            let t1 = [
                box_reordered.indices[3],
                box_reordered.indices[4],
                box_reordered.indices[5],
            ];
            box_reordered.indices[0..3].copy_from_slice(&t1);
            box_reordered.indices[3..6].copy_from_slice(&t0);
        }
        assert_eq!(
            box_solid
                .verify_mesh_provenance_trust(&box_reordered, None)
                .expect("valid reordered cold external mesh"),
            MeshProvenanceTrust::ColdExternalHeuristic
        );
        // Supplying stale/mismatched explicit provenance MUST fail closed (never silently downgrade!)
        assert!(
            box_solid
                .verify_mesh_provenance_trust(&box_reordered, Some(box_auth.provenance()))
                .is_err(),
            "Mismatched explicit TessellationProvenance must fail closed"
        );
        let foreign_box =
            BrepSolid::make_box([21.0, 20.0, 20.0], [-10.0, 0.0, -10.0]).expect("foreign box");
        assert!(
            foreign_box
                .verify_mesh_provenance_trust(box_mesh, Some(box_auth.provenance()))
                .is_err(),
            "Foreign solid with explicit provenance must fail closed"
        );
        assert!(
            foreign_box
                .verify_mesh_provenance_trust(box_mesh, None)
                .is_err(),
            "Foreign solid cold verification must fail closed"
        );

        // C1: Planar narrow strip overlap [+0.3, +0.7] x [-10, 10] (bypassed Baseline 3743a17!)
        let mut c1 = strip_face(box_mesh, top_fid);
        let l0 = push_v(&mut c1, [-9.8, y_top, -10.0], top_n, top_fid);
        let l1 = push_v(&mut c1, [-9.8, y_top, 10.0], top_n, top_fid);
        let l2 = push_v(&mut c1, [0.7, y_top, 10.0], top_n, top_fid);
        let l3 = push_v(&mut c1, [0.7, y_top, -10.0], top_n, top_fid);
        let r0 = push_v(&mut c1, [0.3, y_top, -10.0], top_n, top_fid);
        let r1 = push_v(&mut c1, [0.3, y_top, 10.0], top_n, top_fid);
        let r2 = push_v(&mut c1, [9.8, y_top, 10.0], top_n, top_fid);
        let r3 = push_v(&mut c1, [9.8, y_top, -10.0], top_n, top_fid);
        c1.indices
            .extend_from_slice(&[l0, l1, l2, l0, l2, l3, r0, r1, r2, r0, r2, r3]);
        assert!(
            box_solid.verify_mesh_exhaustive(&c1, &box_mp).is_err(),
            "Candidate MUST reject C1 planar narrow strip overlap"
        );
        assert!(box_solid.verify_mesh_provenance_trust(&c1, None).is_err());

        // C2: Planar near-sliver overlap (width 0.0006 mm < 1e-3 mm, bypassed Baseline 3743a17!)
        let mut c2 = box_mesh.clone();
        let s0 = push_v(&mut c2, [0.5000, y_top, -10.0], top_n, top_fid);
        let s1 = push_v(&mut c2, [0.5000, y_top, 10.0], top_n, top_fid);
        let s2 = push_v(&mut c2, [0.5006, y_top, 10.0], top_n, top_fid);
        let s3 = push_v(&mut c2, [0.5006, y_top, -10.0], top_n, top_fid);
        c2.indices.extend_from_slice(&[s0, s1, s2, s0, s2, s3]);
        assert!(
            box_solid.verify_mesh_exhaustive(&c2, &box_mp).is_err(),
            "Candidate MUST reject C2 planar near-sliver overlap"
        );
        assert!(box_solid.verify_mesh_provenance_trust(&c2, None).is_err());

        // D1: Planar sub-grid small interior hole [+0.3, +1.2]^2 (0.81 mm^2, bypassed Baseline 3743a17!)
        let mut d1 = strip_face(box_mesh, top_fid);
        let xs = [-10.0, 0.3, 1.2, 10.0];
        let zs = [-10.0, 0.3, 1.2, 10.0];
        let mut grid = vec![vec![0u32; zs.len()]; xs.len()];
        for (ix, &x) in xs.iter().enumerate() {
            for (iz, &z) in zs.iter().enumerate() {
                grid[ix][iz] = push_v(&mut d1, [x, y_top, z], top_n, top_fid);
            }
        }
        for ix in 0..3 {
            for iz in 0..3 {
                if ix == 1 && iz == 1 {
                    continue;
                }
                let v00 = grid[ix][iz];
                let v01 = grid[ix][iz + 1];
                let v11 = grid[ix + 1][iz + 1];
                let v10 = grid[ix + 1][iz];
                d1.indices
                    .extend_from_slice(&[v00, v01, v11, v00, v11, v10]);
            }
        }
        assert!(
            box_solid.verify_mesh_exhaustive(&d1, &box_mp).is_err(),
            "Candidate MUST reject D1 planar sub-grid interior hole"
        );
        assert!(box_solid.verify_mesh_provenance_trust(&d1, None).is_err());

        // D1b: Planar polygonal outer boundary shrunk inward by 0.005 mm (< eff_vertex_tol 0.034 mm)
        let mut d1b = strip_face(box_mesh, top_fid);
        let p0 = push_v(&mut d1b, [-9.995, y_top, -9.995], top_n, top_fid);
        let p1 = push_v(&mut d1b, [-9.995, y_top, 9.995], top_n, top_fid);
        let p2 = push_v(&mut d1b, [9.995, y_top, 9.995], top_n, top_fid);
        let p3 = push_v(&mut d1b, [9.995, y_top, -9.995], top_n, top_fid);
        d1b.indices.extend_from_slice(&[p0, p1, p2, p0, p2, p3]);
        assert!(
            box_solid.verify_mesh_exhaustive(&d1b, &box_mp).is_err(),
            "Candidate MUST reject D1b polygonal outer shrink via exact planar area conservation"
        );

        // === Curved cylinder R=15, H=30 ===
        let cyl_solid =
            BrepSolid::make_cylinder(15.0, 30.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
        let cyl_mp = cyl_solid.mass_properties();
        let cyl_auth = cyl_solid
            .tessellate_authoritative(0.15, 0.15)
            .expect("cyl authoritative");
        let cyl_mesh = cyl_auth.mesh();
        let cyl_face = cyl_mesh
            .faces
            .iter()
            .find(|f| f.surface_type == SurfaceKind::Cylinder)
            .expect("cyl face");
        let cyl_fid = cyl_face.id;
        let radius = 15.0_f64;
        let height = 30.0_f64;

        assert_eq!(
            cyl_solid
                .verify_mesh_provenance_trust(cyl_mesh, Some(cyl_auth.provenance()))
                .expect("cyl authoritative explicit"),
            MeshProvenanceTrust::AuthoritativeCoupled
        );

        // C3: Curved cylinder narrow strip overlap (2 deg = 0.035 rad, bypassed Baseline 3743a17!)
        let mut c3 = strip_face(cyl_mesh, cyl_fid);
        let n_u = 24usize;
        let n_v = 2usize;
        let du = 2.0 * std::f64::consts::PI / (n_u as f64);
        for iu in 0..n_u {
            let mut th0 = (iu as f64) * du;
            let th1 = ((iu + 1) as f64) * du;
            if iu == 12 {
                th0 -= 0.035;
            }
            let mut panel = vec![vec![0u32; n_v + 1]; 2];
            for (k, &th) in [th0, th1].iter().enumerate() {
                let (ct, st) = (th.cos(), th.sin());
                for (iv, slot) in panel[k].iter_mut().enumerate() {
                    let y = height * (iv as f64) / (n_v as f64);
                    *slot = push_v(
                        &mut c3,
                        [radius * ct, y, radius * st],
                        [ct as f32, 0.0, st as f32],
                        cyl_fid,
                    );
                }
            }
            for iv in 0..n_v {
                let v00 = panel[0][iv];
                let v10 = panel[1][iv];
                let v11 = panel[1][iv + 1];
                let v01 = panel[0][iv + 1];
                c3.indices
                    .extend_from_slice(&[v00, v01, v11, v00, v11, v10]);
            }
        }
        assert!(
            cyl_solid.verify_mesh_exhaustive(&c3, &cyl_mp).is_err(),
            "Candidate MUST reject C3 curved cylinder narrow strip overlap"
        );
        assert!(cyl_solid.verify_mesh_provenance_trust(&c3, None).is_err());

        // C4: Curved cylinder near-sliver overlap (arc width ~0.0006 mm < 1e-3 mm)
        let mut c4 = cyl_mesh.clone();
        let dth_sliver = 0.0006 / radius;
        let th_a = 3.25_f64;
        let th_b = th_a + dth_sliver;
        let cs0 = push_v(
            &mut c4,
            [radius * th_a.cos(), 0.0, radius * th_a.sin()],
            [th_a.cos() as f32, 0.0, th_a.sin() as f32],
            cyl_fid,
        );
        let cs1 = push_v(
            &mut c4,
            [radius * th_a.cos(), height, radius * th_a.sin()],
            [th_a.cos() as f32, 0.0, th_a.sin() as f32],
            cyl_fid,
        );
        let cs2 = push_v(
            &mut c4,
            [radius * th_b.cos(), height, radius * th_b.sin()],
            [th_b.cos() as f32, 0.0, th_b.sin() as f32],
            cyl_fid,
        );
        let cs3 = push_v(
            &mut c4,
            [radius * th_b.cos(), 0.0, radius * th_b.sin()],
            [th_b.cos() as f32, 0.0, th_b.sin() as f32],
            cyl_fid,
        );
        c4.indices
            .extend_from_slice(&[cs0, cs1, cs2, cs0, cs2, cs3]);
        assert!(
            cyl_solid.verify_mesh_exhaustive(&c4, &cyl_mp).is_err(),
            "Candidate MUST reject C4 curved cylinder near-sliver overlap"
        );

        // D2: Curved cylinder sub-grid small hole (< 1/13 UV span, 0.10% area, zero overlaps):
        //     Honest curved cold-heuristic boundary — NEVER promoted to AuthoritativeCoupled!
        let mut d2 = strip_face(cyl_mesh, cyl_fid);
        let nu_d2 = 48usize;
        let nv_d2 = 20usize;
        let mut cgrid = vec![vec![0u32; nv_d2 + 1]; nu_d2];
        for (iu, col) in cgrid.iter_mut().enumerate() {
            let th = 2.0 * std::f64::consts::PI * (iu as f64) / (nu_d2 as f64);
            let (ct, st) = (th.cos(), th.sin());
            for (iv, slot) in col.iter_mut().enumerate() {
                let y = height * (iv as f64) / (nv_d2 as f64);
                *slot = push_v(
                    &mut d2,
                    [radius * ct, y, radius * st],
                    [ct as f32, 0.0, st as f32],
                    cyl_fid,
                );
            }
        }
        for iu in 0..nu_d2 {
            let iu_next = (iu + 1) % nu_d2;
            for iv in 0..nv_d2 {
                if iu == 25 && iv == 9 {
                    continue;
                }
                let v00 = cgrid[iu][iv];
                let v10 = cgrid[iu_next][iv];
                let v11 = cgrid[iu_next][iv + 1];
                let v01 = cgrid[iu][iv + 1];
                d2.indices
                    .extend_from_slice(&[v00, v01, v11, v00, v11, v10]);
            }
        }
        let d2_trust = cyl_solid
            .verify_mesh_provenance_trust(&d2, None)
            .expect("curved sub-grid hole demonstrates cold heuristic boundary");
        assert_eq!(d2_trust, MeshProvenanceTrust::ColdExternalHeuristic);
        assert!(
            !d2_trust.is_release_grade(),
            "Cold external curved mesh MUST NEVER be eligible for release-grade certification"
        );
        // With the authoritative coupled seal, the same curved sub-grid hole FAILS CLOSED immediately!
        assert!(
            cyl_solid
                .verify_mesh_provenance_trust(&d2, Some(cyl_auth.provenance()))
                .is_err(),
            "Authoritative coupled seal MUST reject even a tiny sub-grid curved hole"
        );
    }

    fn inject_open_surface_rep_into_step(
        step_txt: &str,
        model_name: &str,
        x0: f64,
        y0: f64,
        z0: f64,
        w: f64,
        h: f64,
    ) -> String {
        let mut max_id = 0u64;
        let mut pds_id = 0u64;
        let mut ctx_id = 0u64;
        for stmt in step_txt.split(';') {
            let t = stmt.trim();
            if let Some(rest) = t.strip_prefix('#') {
                if let Some(eq) = rest.find('=') {
                    if let Ok(id) = rest[..eq].trim().parse::<u64>() {
                        max_id = max_id.max(id);
                        let rhs = rest[eq + 1..].trim();
                        if rhs.starts_with("PRODUCT_DEFINITION_SHAPE(") && pds_id == 0 {
                            pds_id = id;
                        }
                        if rhs.contains("GEOMETRIC_REPRESENTATION_CONTEXT")
                            && rhs.contains("GLOBAL_UNIT_ASSIGNED_CONTEXT")
                            && ctx_id == 0
                        {
                            ctx_id = id;
                        }
                    }
                }
            }
        }
        assert!(
            pds_id > 0 && ctx_id > 0,
            "base STEP must contain PRODUCT_DEFINITION_SHAPE and 3D unit context"
        );
        let b = max_id + 100;
        let x1 = x0 + w;
        let z1 = z0 + h;
        let block = format!(
            "#{0} = CARTESIAN_POINT('',({x0:.6},{y0:.6},{z0:.6}));\n\
             #{1} = CARTESIAN_POINT('',({x1:.6},{y0:.6},{z0:.6}));\n\
             #{2} = CARTESIAN_POINT('',({x1:.6},{y0:.6},{z1:.6}));\n\
             #{3} = CARTESIAN_POINT('',({x0:.6},{y0:.6},{z1:.6}));\n\
             #{4} = VERTEX_POINT('',#{0});\n\
             #{5} = VERTEX_POINT('',#{1});\n\
             #{6} = VERTEX_POINT('',#{2});\n\
             #{7} = VERTEX_POINT('',#{3});\n\
             #{8} = DIRECTION('',(1.,0.,0.));\n\
             #{9} = DIRECTION('',(0.,0.,1.));\n\
             #{10} = DIRECTION('',(-1.,0.,0.));\n\
             #{11} = DIRECTION('',(0.,0.,-1.));\n\
             #{12} = VECTOR('',#{8},1.);\n\
             #{13} = VECTOR('',#{9},1.);\n\
             #{14} = VECTOR('',#{10},1.);\n\
             #{15} = VECTOR('',#{11},1.);\n\
             #{16} = LINE('',#{0},#{12});\n\
             #{17} = LINE('',#{1},#{13});\n\
             #{18} = LINE('',#{2},#{14});\n\
             #{19} = LINE('',#{3},#{15});\n\
             #{20} = EDGE_CURVE('',#{4},#{5},#{16},.T.);\n\
             #{21} = EDGE_CURVE('',#{5},#{6},#{17},.T.);\n\
             #{22} = EDGE_CURVE('',#{6},#{7},#{18},.T.);\n\
             #{23} = EDGE_CURVE('',#{7},#{4},#{19},.T.);\n\
             #{24} = ORIENTED_EDGE('',*,*,#{20},.T.);\n\
             #{25} = ORIENTED_EDGE('',*,*,#{21},.T.);\n\
             #{26} = ORIENTED_EDGE('',*,*,#{22},.T.);\n\
             #{27} = ORIENTED_EDGE('',*,*,#{23},.T.);\n\
             #{28} = EDGE_LOOP('',(#{24},#{25},#{26},#{27}));\n\
             #{29} = FACE_OUTER_BOUND('',#{28},.T.);\n\
             #{30} = DIRECTION('',(0.,1.,0.));\n\
             #{31} = AXIS2_PLACEMENT_3D('',#{0},#{30},#{8});\n\
             #{32} = PLANE('',#{31});\n\
             #{33} = ADVANCED_FACE('',(#{29}),#{32},.T.);\n\
             #{34} = OPEN_SHELL('',(#{33}));\n\
             #{35} = SHELL_BASED_SURFACE_MODEL('{model_name}',(#{34}));\n\
             #{36} = MANIFOLD_SURFACE_SHAPE_REPRESENTATION('',(#{35}),#{ctx_id});\n\
             #{37} = SHAPE_DEFINITION_REPRESENTATION(#{pds_id},#{36});\n",
            b,
            b + 1,
            b + 2,
            b + 3,
            b + 4,
            b + 5,
            b + 6,
            b + 7,
            b + 8,
            b + 9,
            b + 10,
            b + 11,
            b + 12,
            b + 13,
            b + 14,
            b + 15,
            b + 16,
            b + 17,
            b + 18,
            b + 19,
            b + 20,
            b + 21,
            b + 22,
            b + 23,
            b + 24,
            b + 25,
            b + 26,
            b + 27,
            b + 28,
            b + 29,
            b + 30,
            b + 31,
            b + 32,
            b + 33,
            b + 34,
            b + 35,
            b + 36,
            b + 37,
        );
        let pos = step_txt
            .rfind("ENDSEC;")
            .expect("DATA ENDSEC; in exported STEP");
        let mut out = String::with_capacity(step_txt.len() + block.len() + 8);
        out.push_str(&step_txt[..pos]);
        out.push_str(&block);
        out.push_str(&step_txt[pos..]);
        out
    }

    #[test]
    fn import_step_classified_preserves_shell_only_step_without_discard() {
        let shell_only_step = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Shell-only STEP regression fixture'),'2;1');
FILE_NAME('shell_only.stp','2026-01-01T00:00:00',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1 = APPLICATION_CONTEXT('managed model based 3d engineering');
#2 = PRODUCT_CONTEXT('',#1,'mechanical');
#3 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#4 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#5 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#3,#4)) REPRESENTATION_CONTEXT('','3D') );
#6 = PRODUCT('ShellOnly','ShellOnly','',(#2));
#7 = PRODUCT_DEFINITION_FORMATION('','',#6);
#8 = PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#9 = PRODUCT_DEFINITION('design','',#7,#8);
#10 = PRODUCT_DEFINITION_SHAPE('','',#9);
#20 = CARTESIAN_POINT('',(0.,0.,0.));
#21 = CARTESIAN_POINT('',(50.,0.,0.));
#22 = CARTESIAN_POINT('',(50.,0.,30.));
#23 = CARTESIAN_POINT('',(0.,0.,30.));
#24 = VERTEX_POINT('',#20);
#25 = VERTEX_POINT('',#21);
#26 = VERTEX_POINT('',#22);
#27 = VERTEX_POINT('',#23);
#28 = DIRECTION('',(1.,0.,0.));
#29 = DIRECTION('',(0.,0.,1.));
#30 = DIRECTION('',(-1.,0.,0.));
#31 = DIRECTION('',(0.,0.,-1.));
#32 = VECTOR('',#28,1.);
#33 = VECTOR('',#29,1.);
#34 = VECTOR('',#30,1.);
#35 = VECTOR('',#31,1.);
#36 = LINE('',#20,#32);
#37 = LINE('',#21,#33);
#38 = LINE('',#22,#34);
#39 = LINE('',#23,#35);
#40 = EDGE_CURVE('',#24,#25,#36,.T.);
#41 = EDGE_CURVE('',#25,#26,#37,.T.);
#42 = EDGE_CURVE('',#26,#27,#38,.T.);
#43 = EDGE_CURVE('',#27,#24,#39,.T.);
#44 = ORIENTED_EDGE('',*,*,#40,.T.);
#45 = ORIENTED_EDGE('',*,*,#41,.T.);
#46 = ORIENTED_EDGE('',*,*,#42,.T.);
#47 = ORIENTED_EDGE('',*,*,#43,.T.);
#48 = EDGE_LOOP('',(#44,#45,#46,#47));
#49 = FACE_OUTER_BOUND('',#48,.T.);
#50 = DIRECTION('',(0.,1.,0.));
#51 = AXIS2_PLACEMENT_3D('',#20,#50,#28);
#52 = PLANE('',#51);
#53 = ADVANCED_FACE('',(#49),#52,.T.);
#54 = OPEN_SHELL('',(#53));
#55 = SHELL_BASED_SURFACE_MODEL('SheetPatch',(#54));
#56 = MANIFOLD_SURFACE_SHAPE_REPRESENTATION('',(#55),#5);
#57 = SHAPE_DEFINITION_REPRESENTATION(#10,#56);
ENDSEC;
END-ISO-10303-21;
"#;
        let path = std::env::temp_dir().join(format!(
            "hainbuch_kernel_shell_only_{}.stp",
            std::process::id()
        ));
        std::fs::write(&path, shell_only_step).expect("write shell-only STEP");

        let (shape, cls) =
            BrepSolid::import_step_classified(&path).expect("shell-only STEP must import cleanly");
        assert_eq!(
            cls.mixed_geometry_classification,
            StepMixedGeometryClassification::ShellOnly
        );
        assert_eq!(cls.solid_count, 0);
        assert_eq!(cls.primary_shell_count, 1);
        assert_eq!(cls.primary_open_shell_count, 1);
        assert_eq!(cls.primary_face_count, 1);
        assert_eq!(cls.supplemental_shell_count, 0);

        let mp = shape.mass_properties();
        assert_eq!(mp.num_solids, 0);
        assert_eq!(mp.num_faces, 1);
        assert!(
            (mp.surface_area_mm2 - 1500.0).abs() < 1e-2,
            "expected 50x30=1500 mm^2 open shell, got {}",
            mp.surface_area_mm2
        );
        let mesh = shape.tessellate(0.25, 0.25);
        assert_eq!(mesh.faces.len(), 1);
        assert!(!mesh.indices.is_empty());

        // Legacy `import_step` must also preserve shell-only files without error.
        let legacy = BrepSolid::import_step(&path).expect("legacy import_step on shell-only");
        assert_eq!(legacy.mass_properties().num_faces, 1);

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn import_step_classified_preserves_multi_solid_assembly_compound() {
        let box_a = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("box A");
        let box_b = BrepSolid::make_box([30.0, 10.0, 10.0], [40.0, 0.0, 0.0]).expect("box B");
        let path = std::env::temp_dir().join(format!(
            "hainbuch_kernel_multi_solid_{}.step",
            std::process::id()
        ));
        let parts = [
            AssemblyStepPart {
                solid: &box_a,
                name: "PartA".into(),
                rgba: [0.7, 0.7, 0.7, 1.0],
            },
            AssemblyStepPart {
                solid: &box_b,
                name: "PartB".into(),
                rgba: [0.3, 0.5, 0.8, 1.0],
            },
        ];
        BrepSolid::export_assembly_step(&path, "TwoBodyAsm", &parts)
            .expect("export multi-solid assembly STEP");

        let (imported, cls) = BrepSolid::import_step_classified(&path)
            .expect("multi-solid assembly STEP must import cleanly");
        assert_eq!(
            cls.mixed_geometry_classification,
            StepMixedGeometryClassification::CleanMultiSolid
        );
        assert_eq!(cls.solid_count, 2);
        assert_eq!(cls.primary_open_shell_count, 0);
        assert_eq!(cls.supplemental_shell_count, 0);
        let mp = imported.mass_properties();
        assert_eq!(mp.num_solids, 2);
        assert!(
            (mp.volume_mm3 - 11_000.0).abs() < 1e-1,
            "expected combined volume 8000+3000=11000 mm^3, got {}",
            mp.volume_mm3
        );
        let audit = imported.validate_geometry_report();
        assert!(audit.is_valid && audit.solid_count == 2 && audit.open_shell_count == 0);

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn import_step_classified_separates_small_supplemental_and_flags_ambiguous_mixed() {
        let base_box = BrepSolid::make_box([50.0, 50.0, 50.0], [0.0, 0.0, 0.0]).expect("50mm cube");
        let base_path = std::env::temp_dir().join(format!(
            "hainbuch_kernel_mixed_base_{}.step",
            std::process::id()
        ));
        base_box
            .export_step_ap242(&base_path)
            .expect("export base cube");
        let base_txt = std::fs::read_to_string(&base_path).expect("read base STEP");

        // 1. Small supplemental 'Fill.1' helper patch (2x2 mm = 4 mm^2 = 0.027% of 15,000 mm^2)
        //    offset +40 mm outside the cube -> MUST be separated so primary bbox & volume stay exact!
        let supp_txt =
            inject_open_surface_rep_into_step(&base_txt, "Fill.1", 90.0, 0.0, 90.0, 2.0, 2.0);
        let supp_path = std::env::temp_dir().join(format!(
            "hainbuch_kernel_mixed_supp_{}.step",
            std::process::id()
        ));
        std::fs::write(&supp_path, &supp_txt).expect("write mixed supplemental STEP");

        let (supp_solid, supp_cls) = BrepSolid::import_step_classified(&supp_path)
            .expect("mixed solid + small supplemental patch");
        assert_eq!(
            supp_cls.mixed_geometry_classification,
            StepMixedGeometryClassification::SolidWithSupplementalSurfaces,
            "expected SolidWithSupplementalSurfaces, got {supp_cls:?}"
        );
        assert_eq!(supp_cls.solid_count, 1);
        assert_eq!(supp_cls.primary_open_shell_count, 0);
        assert_eq!(supp_cls.supplemental_shell_count, 1);
        assert_eq!(supp_cls.supplemental_open_shell_count, 1);
        assert_eq!(supp_cls.supplemental_face_count, 1);
        assert!(supp_cls
            .supplemental_entity_names
            .iter()
            .any(|n| n == "Fill.1"));
        assert!((supp_cls.supplemental_area_mm2 - 4.0).abs() < 1e-2);
        assert!(supp_cls.ambiguity_reasons.is_empty());

        let mp_supp = supp_solid.mass_properties();
        assert!((mp_supp.volume_mm3 - 125_000.0).abs() < 1e-1);
        assert!((mp_supp.surface_area_mm2 - 15_000.0).abs() < 1e-1);
        assert!(
            (mp_supp.bbox_max[0] - 50.0).abs() < 1e-3 && (mp_supp.bbox_max[2] - 50.0).abs() < 1e-3,
            "offset supplemental patch MUST NOT contaminate solid bbox: {:?}",
            mp_supp.bbox_max
        );
        assert!(supp_solid.validate_geometry_report().is_valid);

        // 2. Large surface body (40x40 mm = 1,600 mm^2 = 10.7% > 5% of solid area) -> MUST be
        //    flagged fail-closed as AmbiguousMixedGeometry with explicit ambiguity reasons!
        let ambig_txt = inject_open_surface_rep_into_step(
            &base_txt,
            "LargeSheetBody",
            60.0,
            0.0,
            0.0,
            40.0,
            40.0,
        );
        let ambig_path = std::env::temp_dir().join(format!(
            "hainbuch_kernel_mixed_ambig_{}.step",
            std::process::id()
        ));
        std::fs::write(&ambig_path, &ambig_txt).expect("write ambiguous mixed STEP");

        let (ambig_solid, ambig_cls) = BrepSolid::import_step_classified(&ambig_path)
            .expect("ambiguous mixed STEP extracts primary solid while flagging ambiguity");
        assert_eq!(
            ambig_cls.mixed_geometry_classification,
            StepMixedGeometryClassification::AmbiguousMixedGeometry,
            "large open shell (> 5% solid area) MUST be flagged AmbiguousMixedGeometry: {ambig_cls:?}"
        );
        assert!(!ambig_cls.ambiguity_reasons.is_empty());
        assert_eq!(ambig_cls.supplemental_shell_count, 1);
        assert!((ambig_cls.supplemental_area_mm2 - 1600.0).abs() < 1e-1);
        assert!((ambig_solid.mass_properties().volume_mm3 - 125_000.0).abs() < 1e-1);

        let _ = std::fs::remove_file(&base_path);
        let _ = std::fs::remove_file(&supp_path);
        let _ = std::fs::remove_file(&ambig_path);
    }

    #[test]
    fn export_step_ap242_xcaf_dimensions_and_verified_modifiers_roundtrip() {
        // Build block with Ø6.350 mm (NIST D1) through-bore and export native XCAF D1 + linear +
        // angular + range dimensions AND verified modifiers (M), (L), <ST>, (F), (T)!
        let box_s = BrepSolid::make_box([80.0, 20.0, 50.0], [-40.0, 0.0, -25.0]).expect("box");
        let bore_s = BrepSolid::make_cylinder(3.175, 30.0, [-20.0, -5.0, 0.0], [0.0, 1.0, 0.0])
            .expect("cyl");
        let part = box_s.cut(&bore_s).expect("cut bore");
        let mesh = part.tessellate(0.3, 0.3);
        let plane_top = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.95)
            .expect("top plane")
            .id;
        let plane_bot = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] < -0.95)
            .expect("bottom plane")
            .id;
        let bore_cyl = mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && (2.0_f64 * f.radius_mm - 6.350).abs() < 0.05)
            .expect("D1 bore cylinder")
            .id;

        let datums = vec![PmiDatumSpec {
            letter: "A".into(),
            face_id: plane_top,
        }];
        let gdts = vec![
            PmiGdtSpec {
                gdt_type: PmiGdtKind::Position,
                tolerance_mm: 0.254,
                face_id: bore_cyl,
                extra_face_ids: Vec::new(),
                datum_letter: "A".into(),
                note: "Pos_MMC".into(),
                modifiers: vec![PmiGdtModifier::MaximumMaterialRequirement],
            },
            PmiGdtSpec {
                gdt_type: PmiGdtKind::Position,
                tolerance_mm: 0.127,
                face_id: bore_cyl,
                extra_face_ids: Vec::new(),
                datum_letter: "A".into(),
                note: "Pos_LMC".into(),
                modifiers: vec![PmiGdtModifier::LeastMaterialRequirement],
            },
            PmiGdtSpec {
                gdt_type: PmiGdtKind::Flatness,
                tolerance_mm: 0.050,
                face_id: plane_top,
                extra_face_ids: Vec::new(),
                datum_letter: String::new(),
                note: "Flat_Mods".into(),
                modifiers: vec![
                    PmiGdtModifier::StatisticalTolerance,
                    PmiGdtModifier::FreeState,
                    PmiGdtModifier::TangentPlane,
                ],
            },
        ];
        let dims = vec![
            PmiDimensionSpec {
                kind: PmiDimensionKind::SizeDiameter,
                name: "D1".into(),
                first_face_ids: vec![bore_cyl],
                second_face_ids: Vec::new(),
                nominal_si: Some(6.350),
                lower_tol_si: Some(0.0),
                upper_tol_si: Some(0.0762),
                lower_limit_si: None,
                upper_limit_si: None,
            },
            PmiDimensionSpec {
                kind: PmiDimensionKind::LocationLinearDistance,
                name: "Height".into(),
                first_face_ids: vec![plane_top],
                second_face_ids: vec![plane_bot],
                nominal_si: Some(20.0),
                lower_tol_si: Some(-0.05),
                upper_tol_si: Some(0.10),
                lower_limit_si: None,
                upper_limit_si: None,
            },
            PmiDimensionSpec {
                kind: PmiDimensionKind::SizeRadius,
                name: "D17_Range".into(),
                first_face_ids: vec![bore_cyl],
                second_face_ids: Vec::new(),
                nominal_si: None,
                lower_tol_si: None,
                upper_tol_si: None,
                lower_limit_si: Some(0.3048),
                upper_limit_si: Some(0.5588),
            },
        ];
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_kernel_xcaf_d1_mod_{}.step",
            std::process::id()
        ));
        part.export_step_ap242_semantic_pmi_with_dimensions(
            &tmp,
            "D1_Mod_Block",
            &gdts,
            &datums,
            &dims,
        )
        .expect("export native XCAF dimensions + modifiers");

        let step_txt = std::fs::read_to_string(&tmp).expect("read STEP");
        assert!(step_txt.contains("DIMENSIONAL_SIZE("));
        assert!(step_txt.contains("DIMENSIONAL_LOCATION("));
        assert!(step_txt.contains("PLUS_MINUS_TOLERANCE("));
        assert!(step_txt.contains("TOLERANCE_VALUE("));
        assert!(step_txt.contains("MAXIMUM_MATERIAL_REQUIREMENT"));
        assert!(step_txt.contains("LEAST_MATERIAL_REQUIREMENT"));
        assert!(step_txt.contains("STATISTICAL_TOLERANCE"));
        assert!(step_txt.contains("FREE_STATE"));
        assert!(step_txt.contains("TANGENT_PLANE"));

        let xcaf_json = BrepSolid::inspect_step_xcaf_pmi_json(&tmp).expect("XCAF readback");
        assert!(
            xcaf_json.contains("\"kind\":\"diameter\"")
                && xcaf_json.contains("\"value\":6.35")
                && xcaf_json.contains("\"upper_tol\":0.0762"),
            "Expected D1 diameter 6.35 +0.0762/-0.0 in XCAF readback, got: {xcaf_json}"
        );
        assert!(
            xcaf_json.contains("\"kind\":\"linear_distance\"")
                && xcaf_json.contains("\"value\":20")
                && xcaf_json.contains("\"lower_tol_signed\":-0.05")
                && xcaf_json.contains("\"upper_tol\":0.1"),
            "Expected signed linear tolerance -0.05/+0.10 in XCAF readback, got: {xcaf_json}"
        );
        assert!(
            xcaf_json.contains("\"lower_bound\":0.3048")
                && xcaf_json.contains("\"upper_bound\":0.5588"),
            "Expected D17 range bounds in XCAF readback, got: {xcaf_json}"
        );
        assert!(
            xcaf_json.contains("\"material_requirement\":\"M\"")
                && xcaf_json.contains("\"material_requirement\":\"L\"")
                && xcaf_json.contains("\"STATISTICAL_TOLERANCE\"")
                && xcaf_json.contains("\"FREE_STATE\"")
                && xcaf_json.contains("\"TANGENT_PLANE\""),
            "Expected all verified GDT modifiers in XCAF readback, got: {xcaf_json}"
        );

        // Verify contradictory (M)+(L) is rejected fail-closed!
        let bad_ml = part.export_step_ap242_semantic_pmi_with_dimensions(
            &tmp,
            "BadML",
            &[PmiGdtSpec {
                gdt_type: PmiGdtKind::Position,
                tolerance_mm: 0.1,
                face_id: bore_cyl,
                extra_face_ids: Vec::new(),
                datum_letter: "A".into(),
                note: String::new(),
                modifiers: vec![
                    PmiGdtModifier::MaximumMaterialRequirement,
                    PmiGdtModifier::LeastMaterialRequirement,
                ],
            }],
            &datums,
            &[],
        );
        assert_eq!(bad_ml.unwrap_err().code, KernelErrorCode::InvalidInput);
        let _ = std::fs::remove_file(&tmp);
    }

    #[test]
    fn import_step_classified_with_supplemental_preserves_fill1_geometry_and_brep_ascii() {
        let base_box = BrepSolid::make_box([50.0, 50.0, 50.0], [0.0, 0.0, 0.0]).expect("50mm cube");
        let base_path = std::env::temp_dir().join(format!(
            "hainbuch_kernel_supp_preserve_base_{}.step",
            std::process::id()
        ));
        let supp_path = std::env::temp_dir().join(format!(
            "hainbuch_kernel_supp_preserve_{}.step",
            std::process::id()
        ));
        base_box
            .export_step_ap242(&base_path)
            .expect("export base cube");
        let base_txt = std::fs::read_to_string(&base_path).expect("read base STEP");
        let supp_txt =
            inject_open_surface_rep_into_step(&base_txt, "Fill.1", 90.0, 0.0, 90.0, 2.0, 2.0);
        std::fs::write(&supp_path, &supp_txt).expect("write mixed STEP");

        let out = BrepSolid::import_step_classified_with_supplemental(&supp_path)
            .expect("classified import with supplemental");
        assert_eq!(
            out.classification.mixed_geometry_classification,
            StepMixedGeometryClassification::SolidWithSupplementalSurfaces
        );
        assert!(
            out.classification
                .supplemental_geometry_omitted_from_primary_solid
        );
        let bmin = out
            .classification
            .supplemental_bbox_min_mm
            .expect("supplemental bbox min");
        let bmax = out
            .classification
            .supplemental_bbox_max_mm
            .expect("supplemental bbox max");
        assert!((bmin[0] - 90.0).abs() < 1e-3 && (bmax[0] - 92.0).abs() < 1e-3);

        let supp = out
            .supplemental_shape
            .as_ref()
            .expect("Fill.1 supplemental shape must be preserved, not discarded");
        let supp_mp = supp.mass_properties();
        assert!((supp_mp.surface_area_mm2 - 4.0).abs() < 1e-2);
        let supp_mesh = supp.tessellate(0.5, 0.35);
        assert!(!supp_mesh.indices.is_empty());

        // Verify exact BREP ASCII round-trip of the separated Fill.1 open surface!
        let brep_txt = supp.brep_ascii().expect("export Fill.1 brep_ascii");
        let restored =
            BrepSolid::from_brep_ascii(&brep_txt).expect("restore Fill.1 from brep_ascii");
        assert!((restored.mass_properties().surface_area_mm2 - 4.0).abs() < 1e-2);

        let _ = std::fs::remove_file(&base_path);
        let _ = std::fs::remove_file(&supp_path);
    }

    #[test]
    fn export_step_ap242_multiface_datum_and_gdt_xcaf_roundtrip() {
        // Two coplanar pads on Y=20 separated by a central slot (so two distinct planar faces).
        let base = BrepSolid::make_box([60.0, 20.0, 30.0], [0.0, 0.0, 0.0]).expect("base box");
        let slot = BrepSolid::make_box([12.0, 8.0, 36.0], [24.0, 14.0, -3.0]).expect("center slot");
        let part = base.cut(&slot).expect("cut center slot");
        let mesh = part.tessellate(0.5, 0.35);
        let mut top_pads: Vec<u32> = mesh
            .faces
            .iter()
            .filter(|f| f.is_planar && f.normal[1] > 0.9 && (f.centroid[1] - 20.0).abs() < 0.25)
            .map(|f| f.id)
            .collect();
        top_pads.sort_unstable();
        assert_eq!(
            top_pads.len(),
            2,
            "Expected 2 coplanar top pad faces, got {top_pads:?}"
        );

        let bot_plane = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] < -0.9 && f.centroid[1].abs() < 0.25)
            .expect("bottom plane face")
            .id;

        let datums = vec![
            PmiDatumSpec {
                letter: "A".into(),
                face_id: top_pads[0],
            },
            PmiDatumSpec {
                letter: "A".into(),
                face_id: top_pads[1],
            },
        ];
        let gdts = vec![
            PmiGdtSpec {
                gdt_type: PmiGdtKind::Flatness,
                tolerance_mm: 0.025,
                face_id: top_pads[0],
                extra_face_ids: vec![top_pads[1]],
                datum_letter: String::new(),
                note: "MultiPadFlat".into(),
                modifiers: Vec::new(),
            },
            PmiGdtSpec {
                gdt_type: PmiGdtKind::Parallelism,
                tolerance_mm: 0.040,
                face_id: bot_plane,
                extra_face_ids: Vec::new(),
                datum_letter: "A".into(),
                note: "BotParA".into(),
                modifiers: Vec::new(),
            },
        ];

        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_kernel_multiface_pmi_{}.step",
            std::process::id()
        ));
        part.export_step_ap242_semantic_pmi_with_dimensions(
            &tmp,
            "MultiPad_Block",
            &gdts,
            &datums,
            &[],
        )
        .expect("export multi-face datum & GDT");

        let step_txt = std::fs::read_to_string(&tmp).expect("read multi-face STEP");
        assert!(
            step_txt.contains("COMPOSITE_SHAPE_ASPECT()") && step_txt.contains("DATUM_FEATURE()"),
            "Expected ISO 10303-242 multi-face COMPOSITE_SHAPE_ASPECT + DATUM_FEATURE in Part-21"
        );

        let xcaf_json = BrepSolid::inspect_step_xcaf_pmi_json(&tmp).expect("XCAF readback");
        let extract_first_face_ids = |section_key: &str| -> Vec<u32> {
            let sec_start = xcaf_json
                .find(section_key)
                .unwrap_or_else(|| panic!("Missing {section_key} in XCAF JSON: {xcaf_json}"));
            let sec = &xcaf_json[sec_start..];
            let key = "\"face_ids\":[";
            let fstart = sec
                .find(key)
                .unwrap_or_else(|| panic!("Missing {key} under {section_key}: {xcaf_json}"))
                + key.len();
            let fend = sec[fstart..].find(']').unwrap_or_else(|| {
                panic!("Unterminated face_ids under {section_key}: {xcaf_json}")
            });
            sec[fstart..fstart + fend]
                .split(',')
                .filter(|s| !s.trim().is_empty())
                .map(|s| {
                    s.trim()
                        .parse::<u32>()
                        .unwrap_or_else(|e| panic!("Bad face id `{s}`: {e}"))
                })
                .collect()
        };

        assert_eq!(
            xcaf_json.matches("\"name\":\"A\"").count(),
            1,
            "Multi-face Datum A must export as 1 composite datum entity, got: {xcaf_json}"
        );
        let datum_faces = extract_first_face_ids("\"datums\":[");
        assert_eq!(
            datum_faces.len(),
            2,
            "Datum A must read back BOTH coplanar pad faces in XCAF, got: {datum_faces:?} / {xcaf_json}"
        );
        assert_ne!(datum_faces[0], datum_faces[1]);

        assert_eq!(
            xcaf_json.matches("\"kind\":\"flatness\"").count(),
            1,
            "Multi-face Flatness GDT must export as 1 composite GDT entity, got: {xcaf_json}"
        );
        let gdt_faces = extract_first_face_ids("\"kind\":\"flatness\"");
        assert_eq!(
            gdt_faces.len(),
            2,
            "Multi-face Flatness GDT must read back BOTH coplanar pad faces in XCAF, got: {gdt_faces:?} / {xcaf_json}"
        );
        assert_ne!(gdt_faces[0], gdt_faces[1]);
        assert!(
            xcaf_json.contains("\"kind\":\"parallelism\"")
                && xcaf_json.contains("\"datum_letters\":[\"A\"]"),
            "Expected Parallelism | A linked to multi-face Datum A, got: {xcaf_json}"
        );

        let _ = std::fs::remove_file(&tmp);
    }

    #[test]
    fn v19_25_f64_hole_analyzer_and_local_hole_editor_kernel_gate() {
        // Verify E_UNSUPPORTED error code mapping
        let e_unsup = parse_kernel_message("E_UNSUPPORTED|Rundboden (E_UNSUPPORTED)");
        assert_eq!(e_unsup.code, KernelErrorCode::InvalidInput);
        assert!(e_unsup.message.contains("E_UNSUPPORTED"));

        // 21 mm block with two opposing coaxial Ø10x10 blind holes (1.0 mm web)
        let blk = BrepSolid::make_box([40.0, 21.0, 40.0], [-20.0, 0.0, -20.0]).expect("blk");
        let c1 =
            BrepSolid::make_cylinder(5.0, 11.0, [0.0, -1.0, 0.0], [0.0, 1.0, 0.0]).expect("c1");
        let c2 =
            BrepSolid::make_cylinder(5.0, 11.0, [0.0, 11.0, 0.0], [0.0, 1.0, 0.0]).expect("c2");
        let part = blk.cut(&c1).expect("cut1").cut(&c2).expect("cut2");

        let holes = part.analyze_holes_f64();
        assert_eq!(holes.len(), 2);
        let h1 = holes
            .iter()
            .find(|h| h.entry_point[1].abs() < 0.1)
            .expect("h1");
        assert_eq!(h1.classification, HoleClassification::BlindFlat);
        assert!(h1.editable);
        assert!((h1.remaining_wall_mm.expect("web") - 1.0).abs() < 1e-4);

        let (edited, rep) = part
            .edit_recognized_hole(&RecognizedHoleEditSpec {
                expected_classification: HoleClassification::BlindFlat,
                wall_face_ids: h1.wall_face_ids.clone(),
                bottom_face_ids: h1.bottom_face_ids.clone(),
                expected_entry_point: h1.entry_point,
                expected_axis_dir: h1.axis_dir,
                expected_diameter_mm: h1.diameter_mm,
                expected_depth_mm: h1.depth_mm,
                edit_kind: RecognizedHoleEditKind::DepthOnly,
                target_diameter_mm: None,
                target_depth_mm: Some(9.0),
            })
            .expect("edit blind depth 10->9");
        assert!((rep.actual_delta_volume_mm3 - std::f64::consts::PI * 25.0).abs() < 1e-3);
        let post = edited.analyze_holes_f64();
        assert_eq!(post.len(), 2);
        let p1 = post
            .iter()
            .find(|h| h.entry_point[1].abs() < 0.1)
            .expect("p1");
        let p2 = post
            .iter()
            .find(|h| (h.entry_point[1] - 21.0).abs() < 0.1)
            .expect("p2");
        assert!((p1.depth_mm - 9.0).abs() < 1e-4);
        assert!((p2.depth_mm - 10.0).abs() < 1e-4);
        assert!((p1.remaining_wall_mm.expect("web2") - 2.0).abs() < 1e-4);
    }

    #[test]
    fn c19c_direct_edit_delete_faces_atomic_cancel_and_conical_move_face() {
        // 1. Atomic per-face delete_faces: deleting a box face (impossible to defeature) fails
        //    closed atomically, even when mixed with a genuinely removable through-hole!
        let blk = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).expect("blk");
        let bore =
            BrepSolid::make_cylinder(5.0, 40.0, [0.0, -10.0, 0.0], [0.0, 1.0, 0.0]).expect("bore");
        let drilled = blk.cut(&bore).expect("drilled");
        let dmesh = drilled.tessellate(0.2, 0.25);
        let bore_fid = dmesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && f.is_internal)
            .expect("bore face")
            .id;
        let top_fid = dmesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top face")
            .id;

        // Top face alone fails closed naming `top_fid`
        let err_top = drilled
            .delete_faces(&[top_fid])
            .err()
            .expect("unremovable box top face must fail closed");
        assert_eq!(err_top.code, KernelErrorCode::OperationFailed);
        assert!(
            err_top.message.contains(&format!("[{top_fid}]")),
            "error must name un-deleted face {top_fid}: {}",
            err_top.message
        );

        // Mixed [top_fid, bore_fid] and [bore_fid, top_fid] MUST fail closed atomically naming `top_fid`
        for pair in [&[top_fid, bore_fid][..], &[bore_fid, top_fid][..]] {
            let err_mix = drilled
                .delete_faces(pair)
                .err()
                .expect("mixed unremovable + removable faces must fail closed atomically");
            assert_eq!(err_mix.code, KernelErrorCode::OperationFailed);
            assert!(
                err_mix.message.contains(&format!("#{top_fid}(")),
                "mixed error must name un-deleted face {top_fid}: {}",
                err_mix.message
            );
        }

        // Cooperative cancellation on delete_faces releases lock cleanly and returns Cancelled
        let flag = KernelCancelFlag::new();
        flag.cancel();
        let cancel_err = with_occt_cancellation(&flag, || drilled.delete_faces(&[bore_fid]))
            .err()
            .expect("pre-cancelled delete_faces must return Cancelled");
        assert_eq!(cancel_err.code, KernelErrorCode::Cancelled);

        // Subsequent uncancelled call on the same bore succeeds cleanly (lock released)
        let healed = drilled.delete_faces(&[bore_fid]).expect("delete bore");
        assert_eq!(healed.mass_properties().num_faces, 6);
        assert!((healed.mass_properties().volume_mm3 - 32_000.0).abs() < 1e-2);

        // 2. Conical move_face (+3 mm and -3 mm) produces exact frustum with 0 cylindrical step faces
        let cone = BrepSolid::loft_circles(PlaneFrame::top(), &[0.0, 30.0], &[20.0, 10.0], true)
            .expect("loft cone");
        let cmesh = cone.tessellate(0.2, 0.25);
        let top_cap = cmesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top cap")
            .id;

        let plus3 = cone.move_face(top_cap, 3.0).expect("cone +3 mm");
        let p3_mp = plus3.mass_properties();
        let p3_mesh = plus3.tessellate(0.2, 0.25);
        assert_eq!(p3_mp.num_solids, 1);
        assert!(plus3.validate_geometry_report().is_valid);
        assert_eq!(
            p3_mesh.faces.len(),
            3,
            "unified +3 mm cone must have exactly 3 faces (zero seam/step)"
        );
        assert!(
            p3_mesh
                .faces
                .iter()
                .all(|f| f.surface_type != SurfaceKind::Cylinder),
            "+3 mm cone must have ZERO cylindrical step faces"
        );
        assert!(
            (p3_mp.volume_mm3 - 22_842.520_184_251).abs() < 1e-3,
            "cone +3 mm exact volume mismatch: {}",
            p3_mp.volume_mm3
        );
        let p3_cls = plus3.classify_points_in_solid(&[[9.6, 32.0, 0.0], [9.0, 32.0, 0.0]]);
        assert!(!p3_cls[0], "[9.6, 32.0, 0.0] must be OUTSIDE +3 mm cone");
        assert!(p3_cls[1], "[9.0, 32.0, 0.0] must be INSIDE +3 mm cone");

        let minus3 = cone.move_face(top_cap, -3.0).expect("cone -3 mm");
        let m3_mp = minus3.mass_properties();
        let m3_mesh = minus3.tessellate(0.2, 0.25);
        assert_eq!(m3_mp.num_solids, 1);
        assert!(minus3.validate_geometry_report().is_valid);
        assert_eq!(m3_mesh.faces.len(), 3);
        assert!(
            (m3_mp.volume_mm3 - 20_951.281_406_790).abs() < 1e-3,
            "cone -3 mm exact volume mismatch: {}",
            m3_mp.volume_mm3
        );
        let m3_cls = minus3.classify_points_in_solid(&[[10.5, 28.0, 0.0], [10.5, 26.0, 0.0]]);
        assert!(!m3_cls[0], "[10.5, 28.0, 0.0] must be OUTSIDE -3 mm cone");
        assert!(m3_cls[1], "[10.5, 26.0, 0.0] must be INSIDE -3 mm cone");

        // Apex-crossing outward shift (+35 mm past y=60 apex) fails closed!
        let apex_err = cone
            .move_face(top_cap, 35.0)
            .err()
            .expect("apex-crossing +35 mm move_face must fail closed");
        assert_eq!(apex_err.code, KernelErrorCode::InvalidInput);

        // 3. Package B: EditBlindHoleDeeper produces exact clean 10-face solid across all 4 matrix paths
        let build_a1 = || {
            let b = BrepSolid::make_box([40.0, 21.0, 40.0], [-20.0, 0.0, -20.0]).expect("blk");
            let c1 =
                BrepSolid::make_cylinder(5.0, 11.0, [0.0, -1.0, 0.0], [0.0, 1.0, 0.0]).expect("c1");
            let c2 =
                BrepSolid::make_cylinder(5.0, 11.0, [0.0, 11.0, 0.0], [0.0, 1.0, 0.0]).expect("c2");
            b.cut(&c1).expect("cut1").cut(&c2).expect("cut2")
        };
        let step_rt = |s: &BrepSolid, tag: &str| -> BrepSolid {
            let p = std::env::temp_dir().join(format!(
                "c19c_kern_b_{}_{}.step",
                std::process::id(),
                tag
            ));
            s.export_step_ap242(&p).expect("export step");
            let (imp, cls) = BrepSolid::import_step_classified(&p).expect("import step");
            let _ = std::fs::remove_file(&p);
            assert_eq!(cls.solid_count, 1);
            imp
        };
        let t_far = [250_000.123, -180_000.456, 420_000.789];
        let r_far = [37.0, 23.0, 51.0];
        let cases = [
            ("1_near_direct", build_a1()),
            (
                "2_near_step_then_xf",
                step_rt(&build_a1(), "near")
                    .transformed(t_far, r_far)
                    .expect("xf"),
            ),
            (
                "3_xf_then_far_step",
                step_rt(
                    &build_a1().transformed(t_far, r_far).expect("xf_far"),
                    "far",
                ),
            ),
            (
                "4_far_direct",
                build_a1().transformed(t_far, r_far).expect("far_dir"),
            ),
        ];
        for (name, solid) in &cases {
            let holes = solid.analyze_holes_f64();
            assert_eq!(holes.len(), 2, "{name}: expected 2 blind holes");
            let h0 = &holes[0];
            let (post, rep) = solid
                .edit_recognized_hole(&RecognizedHoleEditSpec {
                    expected_classification: HoleClassification::BlindFlat,
                    wall_face_ids: h0.wall_face_ids.clone(),
                    bottom_face_ids: h0.bottom_face_ids.clone(),
                    expected_entry_point: h0.entry_point,
                    expected_axis_dir: h0.axis_dir,
                    expected_diameter_mm: h0.diameter_mm,
                    expected_depth_mm: h0.depth_mm,
                    edit_kind: RecognizedHoleEditKind::DepthOnly,
                    target_diameter_mm: None,
                    target_depth_mm: Some(10.5),
                })
                .unwrap_or_else(|e| panic!("{name} EditBlindHoleDeeper failed: {e}"));
            let pa = post.validate_geometry_report();
            assert!(pa.is_valid && pa.solid_count == 1 && pa.open_shell_count == 0);
            assert_eq!(
                pa.face_count, 10,
                "{name}: EditBlindHoleDeeper must yield clean 10-face solid (no coaxial split)"
            );
            let exp_dv = -std::f64::consts::PI * 25.0 * 0.5;
            assert!(
                (rep.actual_delta_volume_mm3 - exp_dv).abs() < 1e-3,
                "{name}: dV={} vs exp={exp_dv}",
                rep.actual_delta_volume_mm3
            );
        }
    }

    fn write_watertight_cylinder_binary_stl(
        path: &std::path::Path,
        radius_mm: f64,
        height_mm: f64,
        n_theta: usize,
        n_z: usize,
    ) -> (usize, f64) {
        let total_tris = 2 * n_theta * (n_z + 1);
        let mut buf = Vec::with_capacity(84 + total_tris * 50);
        let mut header = [0u8; 80];
        let label = b"Hainbuch C19C7 Watertight Cylinder Binary STL";
        header[..label.len()].copy_from_slice(label);
        buf.extend_from_slice(&header);
        buf.extend_from_slice(&(total_tris as u32).to_le_bytes());

        let push_tri = |out: &mut Vec<u8>, a: [f32; 3], b: [f32; 3], c: [f32; 3]| {
            let ux = (b[0] - a[0]) as f64;
            let uy = (b[1] - a[1]) as f64;
            let uz = (b[2] - a[2]) as f64;
            let vx = (c[0] - a[0]) as f64;
            let vy = (c[1] - a[1]) as f64;
            let vz = (c[2] - a[2]) as f64;
            let nx = uy * vz - uz * vy;
            let ny = uz * vx - ux * vz;
            let nz = ux * vy - uy * vx;
            let len = (nx * nx + ny * ny + nz * nz).sqrt();
            let (fnx, fny, fnz) = if len > 1e-12 {
                ((nx / len) as f32, (ny / len) as f32, (nz / len) as f32)
            } else {
                (0.0f32, 0.0f32, 1.0f32)
            };
            for v in [
                fnx, fny, fnz, a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2],
            ] {
                out.extend_from_slice(&v.to_le_bytes());
            }
            out.extend_from_slice(&0u16.to_le_bytes());
        };

        let mut ring_pts: Vec<Vec<[f32; 3]>> = Vec::with_capacity(n_z + 1);
        for iz in 0..=n_z {
            let z = (height_mm * (iz as f64) / (n_z as f64)) as f32;
            let mut ring = Vec::with_capacity(n_theta);
            for it in 0..n_theta {
                let ang = 2.0 * std::f64::consts::PI * (it as f64) / (n_theta as f64);
                let x = (radius_mm * ang.cos()) as f32;
                let y = (radius_mm * ang.sin()) as f32;
                ring.push([x, y, z]);
            }
            ring_pts.push(ring);
        }

        // Side walls (outward normals)
        for iz in 0..n_z {
            for it in 0..n_theta {
                let it_next = (it + 1) % n_theta;
                let p00 = ring_pts[iz][it];
                let p10 = ring_pts[iz][it_next];
                let p11 = ring_pts[iz + 1][it_next];
                let p01 = ring_pts[iz + 1][it];
                push_tri(&mut buf, p00, p10, p11);
                push_tri(&mut buf, p00, p11, p01);
            }
        }
        // Bottom cap (z = 0, outward normal -Z)
        let bot_center = [0.0f32, 0.0f32, 0.0f32];
        for it in 0..n_theta {
            let it_next = (it + 1) % n_theta;
            push_tri(&mut buf, bot_center, ring_pts[0][it_next], ring_pts[0][it]);
        }
        // Top cap (z = height, outward normal +Z)
        let top_center = [0.0f32, 0.0f32, height_mm as f32];
        for it in 0..n_theta {
            let it_next = (it + 1) % n_theta;
            push_tri(
                &mut buf,
                top_center,
                ring_pts[n_z][it],
                ring_pts[n_z][it_next],
            );
        }

        std::fs::write(path, &buf).expect("write binary cylinder STL");
        let poly_area = 0.5
            * (n_theta as f64)
            * radius_mm
            * radius_mm
            * (2.0 * std::f64::consts::PI / (n_theta as f64)).sin();
        (total_tris, poly_area * height_mm)
    }

    fn build_dn110_flange_solid() -> BrepSolid {
        let base = BrepSolid::make_cylinder(55.0, 18.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("flange base");
        let hub = BrepSolid::make_cylinder(32.0, 28.0, [0.0, 18.0, 0.0], [0.0, 1.0, 0.0])
            .expect("flange hub");
        let mut solid = base.fuse(&hub).expect("fuse base+hub");
        let bore = BrepSolid::make_cylinder(17.0, 60.0, [0.0, -5.0, 0.0], [0.0, 1.0, 0.0])
            .expect("central bore");
        solid = solid.cut(&bore).expect("cut bore");
        for i in 0..6 {
            let ang = (i as f64) * std::f64::consts::PI / 3.0;
            let cx = 44.0 * ang.cos();
            let cz = 44.0 * ang.sin();
            let hole = BrepSolid::make_cylinder(5.25, 30.0, [cx, -5.0, cz], [0.0, 1.0, 0.0])
                .expect("bolt hole");
            solid = solid.cut(&hole).expect("cut bolt hole");
        }
        // Apply R1.0 fillet on the hub-to-flange shoulder edge if present
        let mp_edges = solid.mass_properties().num_edges;
        for eid in 1..=mp_edges {
            if let Ok(filleted) = solid.fillet(&[eid], 1.0) {
                if filleted.validate_geometry_report().is_valid {
                    solid = filleted;
                    break;
                }
            }
        }
        solid
    }

    fn read_binary_stl_triangle_count(path: &std::path::Path) -> usize {
        let bytes = std::fs::read(path).expect("read stl");
        assert!(bytes.len() >= 84, "STL too short");
        u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize
    }

    #[test]
    fn c19c7_stl_reimport_scaling_and_fine_116k_limit_integrity() {
        let pid = std::process::id();
        let tmp_dir = std::env::temp_dir();

        // 0. Real OCCT-exported DN110 flange STL (~15k triangles) — reproduces Bug #19 wall-time blowup!
        let dn110 = build_dn110_flange_solid();
        let dn110_vol = dn110.mass_properties().volume_mm3;
        let dn110_stl_15k = tmp_dir.join(format!("hainbuch_c19c7_dn110_15k_{pid}.stl"));
        dn110
            .export_stl(&dn110_stl_15k, 0.004)
            .expect("export DN110 ~15k STL");
        let dn110_tris_15k = read_binary_stl_triangle_count(&dn110_stl_15k);
        let t_dn15 = std::time::Instant::now();
        let dn110_reimp_15k = BrepSolid::import_stl(&dn110_stl_15k).expect("reimport DN110 15k");
        let dt_dn15 = t_dn15.elapsed();
        let _ = std::fs::remove_file(&dn110_stl_15k);
        let dn110_mp_15k = dn110_reimp_15k.mass_properties();
        let dn110_err_15k = ((dn110_mp_15k.volume_mm3 - dn110_vol).abs() / dn110_vol) * 100.0;
        eprintln!(
            "[C19C7 STL] DN110 real export ({dn110_tris_15k} tris): elapsed={:.3}s, vol={:.2} mm^3 (orig={:.2}, err={:.4}%), solids={}, faces={}",
            dt_dn15.as_secs_f64(),
            dn110_mp_15k.volume_mm3,
            dn110_vol,
            dn110_err_15k,
            dn110_mp_15k.num_solids,
            dn110_mp_15k.num_faces
        );
        assert_eq!(dn110_mp_15k.num_solids, 1);
        assert!(dn110_err_15k < 0.5, "DN110 STL vol err={dn110_err_15k:.4}%");

        // 1. 2,000-triangle watertight STL baseline
        let stl_2k = tmp_dir.join(format!("hainbuch_c19c7_stl_2k_{pid}.stl"));
        let (tris_2k, exp_vol_2k) =
            write_watertight_cylinder_binary_stl(&stl_2k, 55.0, 40.0, 50, 19);
        assert_eq!(tris_2k, 2_000);
        let t0 = std::time::Instant::now();
        let solid_2k = BrepSolid::import_stl(&stl_2k).expect("import 2k STL");
        let dt_2k = t0.elapsed();
        let _ = std::fs::remove_file(&stl_2k);
        let mp_2k = solid_2k.mass_properties();
        let err_2k_pct = ((mp_2k.volume_mm3 - exp_vol_2k).abs() / exp_vol_2k) * 100.0;
        eprintln!(
            "[C19C7 STL] 2k ({tris_2k} tris): elapsed={:.3}s, vol={:.2} mm^3 (exp={:.2}, err={:.4}%), solids={}, faces={}",
            dt_2k.as_secs_f64(),
            mp_2k.volume_mm3,
            exp_vol_2k,
            err_2k_pct,
            mp_2k.num_solids,
            mp_2k.num_faces
        );
        assert_eq!(mp_2k.num_solids, 1);
        assert!(err_2k_pct < 0.5, "2k STL volume err={err_2k_pct:.4}%");

        // 2. 15,000-triangle watertight STL (Bug #19 reported 33 s!)
        let stl_15k = tmp_dir.join(format!("hainbuch_c19c7_stl_15k_{pid}.stl"));
        let (tris_15k, exp_vol_15k) =
            write_watertight_cylinder_binary_stl(&stl_15k, 55.0, 40.0, 150, 49);
        assert_eq!(tris_15k, 15_000);
        let t1 = std::time::Instant::now();
        let solid_15k = BrepSolid::import_stl(&stl_15k).expect("import 15k STL");
        let dt_15k = t1.elapsed();
        let _ = std::fs::remove_file(&stl_15k);
        let mp_15k = solid_15k.mass_properties();
        let err_15k_pct = ((mp_15k.volume_mm3 - exp_vol_15k).abs() / exp_vol_15k) * 100.0;
        eprintln!(
            "[C19C7 STL] 15k ({tris_15k} tris): elapsed={:.3}s, vol={:.2} mm^3 (exp={:.2}, err={:.4}%), solids={}, faces={}",
            dt_15k.as_secs_f64(),
            mp_15k.volume_mm3,
            exp_vol_15k,
            err_15k_pct,
            mp_15k.num_solids,
            mp_15k.num_faces
        );
        assert_eq!(mp_15k.num_solids, 1);
        assert!(err_15k_pct < 0.5, "15k STL volume err={err_15k_pct:.4}%");

        // 3. 116,000-triangle watertight fine STL (matching Lorenc's own fine exported STL!)
        let stl_116k = tmp_dir.join(format!("hainbuch_c19c7_stl_116k_{pid}.stl"));
        let (tris_116k, exp_vol_116k) =
            write_watertight_cylinder_binary_stl(&stl_116k, 55.0, 40.0, 400, 144);
        assert_eq!(tris_116k, 116_000);
        let t2 = std::time::Instant::now();
        let res_116k = BrepSolid::import_stl(&stl_116k);
        let dt_116k = t2.elapsed();
        let _ = std::fs::remove_file(&stl_116k);
        let solid_116k = res_116k.unwrap_or_else(|e| {
            panic!(
                "[C19C7 STL] 116k ({tris_116k} tris) FAILED in {:.3}s: {:?} | {}",
                dt_116k.as_secs_f64(),
                e.code,
                e.message
            )
        });
        let t_mp = std::time::Instant::now();
        let mp_116k = solid_116k.mass_properties();
        let dt_mp = t_mp.elapsed();
        let t_tess = std::time::Instant::now();
        let mesh_116k = solid_116k.tessellate(0.25, 0.25);
        let dt_tess = t_tess.elapsed();
        let err_116k_pct = ((mp_116k.volume_mm3 - exp_vol_116k).abs() / exp_vol_116k) * 100.0;
        eprintln!(
            "[C19C7 STL] 116k ({tris_116k} tris): import={:.3}s, mass_props={:.3}s, tessellate={:.3}s (mesh_tris={}), vol={:.2} mm^3 (exp={:.2}, err={:.4}%), solids={}, faces={}",
            dt_116k.as_secs_f64(),
            dt_mp.as_secs_f64(),
            dt_tess.as_secs_f64(),
            mesh_116k.indices.len() / 3,
            mp_116k.volume_mm3,
            exp_vol_116k,
            err_116k_pct,
            mp_116k.num_solids,
            mp_116k.num_faces
        );
        assert_eq!(mp_116k.num_solids, 1);
        assert!(err_116k_pct < 0.5, "116k STL volume err={err_116k_pct:.4}%");
        assert!(mesh_116k.indices.len() >= 116_000 * 3);
        let t_drop = std::time::Instant::now();
        drop(solid_116k);
        eprintln!(
            "[C19C7 STL] 116k drop={:.3}s",
            t_drop.elapsed().as_secs_f64()
        );

        // 4. Super-limit (> 250,000 tris) honest rejection naming both actual count and limit
        let stl_over = tmp_dir.join(format!("hainbuch_c19c7_stl_260k_{pid}.stl"));
        let (tris_over, _) = write_watertight_cylinder_binary_stl(&stl_over, 55.0, 40.0, 500, 259);
        assert_eq!(tris_over, 260_000);
        let err_over = BrepSolid::import_stl(&stl_over)
            .err()
            .expect("260k STL exceeding 250k safety cap must fail closed");
        let _ = std::fs::remove_file(&stl_over);
        eprintln!(
            "[C19C7 STL] over-limit ({tris_over} tris): {:?} | {}",
            err_over.code, err_over.message
        );
        assert_eq!(err_over.code, KernelErrorCode::InvalidInput);
        assert!(
            err_over.message.contains("260000") && err_over.message.contains("250000"),
            "over-limit error must honestly state exact count (260000) and cap (250000), got: {}",
            err_over.message
        );

        // 5. Real OCCT-exported fine DN110 STL (> 100k triangles, matching Lorenc's own fine export!)
        let dn110_stl_fine = tmp_dir.join(format!("hainbuch_c19c7_dn110_fine_{pid}.stl"));
        dn110
            .export_stl(&dn110_stl_fine, 0.00042)
            .expect("export fine DN110 STL");
        let dn110_fine_tris = read_binary_stl_triangle_count(&dn110_stl_fine);
        assert!(
            dn110_fine_tris > 100_000 && dn110_fine_tris <= 250_000,
            "expected fine DN110 STL in (100k, 250k], got {dn110_fine_tris}"
        );
        let t_df = std::time::Instant::now();
        let dn110_fine_solid =
            BrepSolid::import_stl(&dn110_stl_fine).expect("import fine >100k DN110 STL");
        let dt_df = t_df.elapsed();
        let _ = std::fs::remove_file(&dn110_stl_fine);
        let t_df_mp = std::time::Instant::now();
        let dn110_fine_mp = dn110_fine_solid.mass_properties();
        let dt_df_mp = t_df_mp.elapsed();
        let dn110_fine_err = ((dn110_fine_mp.volume_mm3 - dn110_vol).abs() / dn110_vol) * 100.0;
        eprintln!(
            "[C19C7 STL] DN110 real fine export ({dn110_fine_tris} tris): import={:.3}s, mass_props={:.3}s, vol={:.2} mm^3 (orig={:.2}, err={:.4}%), solids={}, faces={}",
            dt_df.as_secs_f64(),
            dt_df_mp.as_secs_f64(),
            dn110_fine_mp.volume_mm3,
            dn110_vol,
            dn110_fine_err,
            dn110_fine_mp.num_solids,
            dn110_fine_mp.num_faces
        );
        assert_eq!(dn110_fine_mp.num_solids, 1);
        assert!(
            dn110_fine_err < 0.5,
            "fine DN110 STL volume error={dn110_fine_err:.4}%"
        );

        // 6. Verify transformed dense 15k STL preserves exact volume & shifts CoM/bbox cleanly
        let xf_15k = solid_15k
            .transformed([100.0, -50.0, 25.0], [15.0, 30.0, 45.0])
            .expect("transform 15k STL");
        let xf_mp = xf_15k.mass_properties();
        let xf_err = ((xf_mp.volume_mm3 - exp_vol_15k).abs() / exp_vol_15k) * 100.0;
        assert!(xf_err < 0.5, "transformed 15k STL volume err={xf_err:.4}%");
        assert!(
            (xf_mp.bbox_max[0] - xf_mp.bbox_min[0]) > 80.0,
            "transformed 15k STL bbox invalid"
        );
        let xf_mesh = xf_15k.tessellate(0.25, 0.25);
        assert_eq!(xf_mesh.indices.len(), 15_000 * 3);
    }

    fn write_tris_binary_stl(path: &std::path::Path, tris: &[([f32; 3], [f32; 3], [f32; 3])]) {
        let mut buf = Vec::with_capacity(84 + tris.len() * 50);
        buf.extend_from_slice(&[0u8; 80]);
        buf.extend_from_slice(&(tris.len() as u32).to_le_bytes());
        for &(a, b, c) in tris {
            let ux = (b[0] - a[0]) as f64;
            let uy = (b[1] - a[1]) as f64;
            let uz = (b[2] - a[2]) as f64;
            let vx = (c[0] - a[0]) as f64;
            let vy = (c[1] - a[1]) as f64;
            let vz = (c[2] - a[2]) as f64;
            let nx = uy * vz - uz * vy;
            let ny = uz * vx - ux * vz;
            let nz = ux * vy - uy * vx;
            let len = (nx * nx + ny * ny + nz * nz).sqrt();
            let (fnx, fny, fnz) = if len > 1e-12 {
                ((nx / len) as f32, (ny / len) as f32, (nz / len) as f32)
            } else {
                (0.0f32, 0.0f32, 1.0f32)
            };
            for v in [
                fnx, fny, fnz, a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2],
            ] {
                buf.extend_from_slice(&v.to_le_bytes());
            }
            buf.extend_from_slice(&0u16.to_le_bytes());
        }
        std::fs::write(path, &buf).expect("write binary stl");
    }

    fn unit_box_tris(
        ox: f32,
        oy: f32,
        oz: f32,
        sx: f32,
        sy: f32,
        sz: f32,
    ) -> Vec<([f32; 3], [f32; 3], [f32; 3])> {
        let p = [
            [ox, oy, oz],
            [ox + sx, oy, oz],
            [ox + sx, oy + sy, oz],
            [ox, oy + sy, oz],
            [ox, oy, oz + sz],
            [ox + sx, oy, oz + sz],
            [ox + sx, oy + sy, oz + sz],
            [ox, oy + sy, oz + sz],
        ];
        vec![
            // -Z
            (p[0], p[2], p[1]),
            (p[0], p[3], p[2]),
            // +Z
            (p[4], p[5], p[6]),
            (p[4], p[6], p[7]),
            // -Y
            (p[0], p[1], p[5]),
            (p[0], p[5], p[4]),
            // +Y
            (p[3], p[6], p[2]),
            (p[3], p[7], p[6]),
            // -X
            (p[0], p[4], p[7]),
            (p[0], p[7], p[3]),
            // +X
            (p[1], p[2], p[6]),
            (p[1], p[6], p[5]),
        ]
    }

    #[test]
    fn c19c7_stl_negative_controls_cavities_and_cancellation() {
        let pid = std::process::id();
        let tmp_dir = std::env::temp_dir();

        // 1. Open box (11 of 12 triangles — missing 1 face) -> Err(InvalidInput, "watertight")
        let mut open_tris = unit_box_tris(0.0, 0.0, 0.0, 20.0, 20.0, 20.0);
        open_tris.pop();
        let p_open = tmp_dir.join(format!("hainbuch_c19c7_open_box_{pid}.stl"));
        write_tris_binary_stl(&p_open, &open_tris);
        let err = BrepSolid::import_stl(&p_open)
            .err()
            .expect("open box STL must fail closed");
        let _ = std::fs::remove_file(&p_open);
        assert_eq!(err.code, KernelErrorCode::InvalidInput);
        assert!(err.message.contains("watertight"), "got: {}", err.message);

        // 2. Non-manifold STL (closed box + extra fin triangle glued to an edge -> 3 tris on 1 edge)
        let mut nm_tris = unit_box_tris(0.0, 0.0, 0.0, 20.0, 20.0, 20.0);
        nm_tris.push(([0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [10.0, -15.0, 0.0]));
        let p_nm = tmp_dir.join(format!("hainbuch_c19c7_nonmanifold_{pid}.stl"));
        write_tris_binary_stl(&p_nm, &nm_tris);
        let err = BrepSolid::import_stl(&p_nm)
            .err()
            .expect("non-manifold STL must fail closed");
        let _ = std::fs::remove_file(&p_nm);
        assert_eq!(err.code, KernelErrorCode::InvalidInput);
        assert!(
            err.message.contains("watertight") && err.message.contains("non_manifold"),
            "got: {}",
            err.message
        );

        // 3. Inconsistently oriented STL (1 triangle flipped inside-out)
        let mut flip_tris = unit_box_tris(0.0, 0.0, 0.0, 20.0, 20.0, 20.0);
        let (a, b, c) = flip_tris[0];
        flip_tris[0] = (a, c, b);
        let p_flip = tmp_dir.join(format!("hainbuch_c19c7_flipped_tri_{pid}.stl"));
        write_tris_binary_stl(&p_flip, &flip_tris);
        let err = BrepSolid::import_stl(&p_flip)
            .err()
            .expect("inconsistently oriented STL must fail closed");
        let _ = std::fs::remove_file(&p_flip);
        assert_eq!(err.code, KernelErrorCode::InvalidInput);
        assert!(err.message.contains("watertight"), "got: {}", err.message);

        // 4. Zero-volume pancake (2 back-to-back opposite triangles)
        let pancake_tris = vec![
            ([0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]),
            ([0.0, 0.0, 0.0], [0.0, 10.0, 0.0], [10.0, 0.0, 0.0]),
        ];
        let p_pancake = tmp_dir.join(format!("hainbuch_c19c7_pancake_{pid}.stl"));
        write_tris_binary_stl(&p_pancake, &pancake_tris);
        let err = BrepSolid::import_stl(&p_pancake)
            .err()
            .expect("zero-volume pancake STL must fail closed");
        let _ = std::fs::remove_file(&p_pancake);
        assert_eq!(err.code, KernelErrorCode::InvalidInput);
        assert!(err.message.contains("watertight"), "got: {}", err.message);

        // 5. Corrupt truncated binary STL, garbage bytes, empty ASCII STL, 0-byte STL
        let p_trunc = tmp_dir.join(format!("hainbuch_c19c7_trunc_{pid}.stl"));
        let mut trunc_buf = vec![0u8; 100];
        trunc_buf[80..84].copy_from_slice(&500u32.to_le_bytes());
        std::fs::write(&p_trunc, &trunc_buf).expect("write trunc stl");
        assert_eq!(
            BrepSolid::import_stl(&p_trunc)
                .err()
                .expect("truncated binary STL must fail")
                .code,
            KernelErrorCode::Io
        );
        let _ = std::fs::remove_file(&p_trunc);

        let p_empty_ascii = tmp_dir.join(format!("hainbuch_c19c7_empty_ascii_{pid}.stl"));
        std::fs::write(&p_empty_ascii, "solid empty\nendsolid empty\n").expect("write empty ascii");
        assert_eq!(
            BrepSolid::import_stl(&p_empty_ascii)
                .err()
                .expect("empty ASCII STL must fail")
                .code,
            KernelErrorCode::Io
        );
        let _ = std::fs::remove_file(&p_empty_ascii);

        let p_zero = tmp_dir.join(format!("hainbuch_c19c7_zero_{pid}.stl"));
        std::fs::write(&p_zero, []).expect("write 0-byte stl");
        assert_eq!(
            BrepSolid::import_stl(&p_zero)
                .err()
                .expect("0-byte STL must fail")
                .code,
            KernelErrorCode::Io
        );
        let _ = std::fs::remove_file(&p_zero);

        // 6. All-inverted closed box (all 12 faces inward) -> normalized cleanly to +8,000 mm^3
        let inv_tris: Vec<_> = unit_box_tris(0.0, 0.0, 0.0, 20.0, 20.0, 20.0)
            .into_iter()
            .map(|(a, b, c)| (a, c, b))
            .collect();
        let p_inv = tmp_dir.join(format!("hainbuch_c19c7_inverted_box_{pid}.stl"));
        write_tris_binary_stl(&p_inv, &inv_tris);
        let inv_solid =
            BrepSolid::import_stl(&p_inv).expect("all-inverted closed box should import");
        let _ = std::fs::remove_file(&p_inv);
        let inv_mp = inv_solid.mass_properties();
        assert_eq!(inv_mp.num_solids, 1);
        assert!(
            (inv_mp.volume_mm3 - 8_000.0).abs() < 1.0,
            "inverted box vol={}",
            inv_mp.volume_mm3
        );

        // 7. Dense hollow cavity STL (> 4,000 tris): outer shell + inner void shell in fast O(N) path
        let outer = BrepSolid::make_cylinder(40.0, 60.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("outer cyl");
        let inner = BrepSolid::make_cylinder(20.0, 30.0, [0.0, 15.0, 0.0], [0.0, 1.0, 0.0])
            .expect("inner cavity cyl");
        let hollow_dense = outer.cut(&inner).expect("hollow dense cyl");
        let exp_hollow_vol = hollow_dense.mass_properties().volume_mm3;
        let p_hollow = tmp_dir.join(format!("hainbuch_c19c7_hollow_dense_{pid}.stl"));
        hollow_dense
            .export_stl(&p_hollow, 0.0008)
            .expect("export dense hollow STL");
        let hollow_tris = read_binary_stl_triangle_count(&p_hollow);
        assert!(
            hollow_tris > 4_000,
            "expected > 4000 tris for dense hollow cavity fast-path test, got {hollow_tris}"
        );
        let hollow_reimp =
            BrepSolid::import_stl(&p_hollow).expect("import dense hollow cavity STL");
        let _ = std::fs::remove_file(&p_hollow);
        let hollow_mp = hollow_reimp.mass_properties();
        let hollow_err_pct =
            ((hollow_mp.volume_mm3 - exp_hollow_vol).abs() / exp_hollow_vol) * 100.0;
        assert_eq!(hollow_mp.num_solids, 1);
        assert!(
            hollow_err_pct < 0.5,
            "dense hollow cavity STL vol={} vs exp={}, err={hollow_err_pct:.4}%",
            hollow_mp.volume_mm3,
            exp_hollow_vol
        );
        let hollow_mesh = hollow_reimp.tessellate(0.25, 0.25);
        assert_eq!(hollow_mesh.indices.len(), hollow_tris * 3);

        // 8. Cooperative cancellation on import_stl
        let p_cancel = tmp_dir.join(format!("hainbuch_c19c7_cancel_{pid}.stl"));
        let _ = write_watertight_cylinder_binary_stl(&p_cancel, 25.0, 20.0, 50, 19);
        let flag = KernelCancelFlag::new();
        flag.cancel();
        let cancel_res = {
            let _guard = ScopedOcctCancelGuard::bind(&flag);
            BrepSolid::import_stl(&p_cancel)
        };
        let _ = std::fs::remove_file(&p_cancel);
        let cancel_err = cancel_res.err().expect("cancelled import_stl must fail");
        assert_eq!(cancel_err.code, KernelErrorCode::Cancelled);
    }
}
