//! Comprehensive Assembly-BVH Precision, Invalidation, Real `.hcasm`, and Deterministic
//! 2,000-Instance Viewport Performance Lab.
//!
//! Verifies:
//! 1. Sub-micron (`< 1 um`) true `f64` ray-hit & measurement accuracy across `0 m`, `250 m`, and
//!    `750 m` (Perspective + Orthographic), direct vs. 2-/3-level nested subassemblies, rotations,
//!    Householder mirrors, occluded distractors, multi-component rays, and far-separated children.
//! 2. True ray-hit (`hit_point_mm_f64`) vs. B-Rep face centroid anchor (`face_anchor_mm_f64`)
//!    separation while keeping existing 2-click Mate inference intact.
//! 3. Complete BLAS/TLAS cache invalidation & O(N) refit across pose, rotation, exploded factor,
//!    mirror, suppression, visibility, geometry edit, reload, TNP face-ID mutation, LDR mode,
//!    and duplicate geometric instances (shared BLAS).
//! 4. Real example `examples/hainbuch_toplus_mini_65_evo_pro.hcasm` workflow & brute-force `f64`
//!    raycast cross-check.
//! 5. Deterministic 2,000 truly rendered instances (4 real OCCT B-Rep geometries: 19,500 faces,
//!    650,000 triangles) comparing Baseline (`8d44f25` linear scan) vs. Candidate (`AssemblyBvh`
//!    shared BLAS + `f64` TLAS) on identical host/settings/rays (Cold-Build, Refit, Rebuild,
//!    Warm Pick+Measure p50/p95, live RSS, and 64/64 verified target identities).

use crate::viewport::{
    AssemblyBvh, AssemblyBvhBuildKind, OrbitCamera, PickPrecision, ProjectionMode,
};
use crate::workspaces::assembly::{
    ensure_component_world_meshes, measure_assembly_anchor_distance_mm_f64,
    measure_assembly_pick_distance_mm_f64, pick_assembly_face_ray, pick_assembly_face_ray_bvh,
    pick_assembly_face_ray_camera, pick_assembly_face_ray_floating, AssemblyFacePick,
    AssemblyWorkspaceState,
};
use glam::{DMat4, DVec3, Mat4, Vec3};
use hainbuch_core::assembly::{
    infer_mate_from_picked_faces, mat4_from_pose_f64, mat4_from_reflection_f64,
    mat4_transform_point_f64, AssemblyBuildOutput, AssemblyComponent, AssemblyDocument,
    AssemblyLeafRenderData, AssemblySolveStatus, ComponentRenderData, ComponentSource,
};
use hainbuch_core::cache::cache_stats;
use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
use hainbuch_kernel::{BrepSolid, RenderMesh};
use hainbuch_sketch::Sketch2D;
use std::collections::{HashMap, HashSet};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;

fn make_asym_1um_step_part_with_height(base_h: f64, step_um: f64) -> PartDocument {
    // Base block: X in [-5, +5], Z in [-4, +4], Y in [0, base_h]
    // Asymmetric step pad: X in [-5, -0.5], Z in [-4, +4], Y in [0, base_h + step_um * 1e-3]
    let mut part = PartDocument::empty("AsymStep1um");
    let mut sk_base = Sketch2D::new();
    sk_base.add_rectangle(0.0, 0.0, 10.0, 8.0, false);
    let sid_base = part.push_feature(
        "SkBase",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_base,
        },
    );
    part.push_feature(
        "BossBase",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid_base,
            depth_mm: base_h,
            symmetric: false,
            reverse: false,
        },
    );

    let mut sk_step = Sketch2D::new();
    sk_step.add_rectangle(-2.75, 0.0, 4.5, 8.0, false);
    let sid_step = part.push_feature(
        "SkStep1um",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_step,
        },
    );
    part.push_feature(
        "BossStep1um",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid_step,
            depth_mm: base_h + step_um * 1e-3,
            symmetric: false,
            reverse: false,
        },
    );
    part
}

fn make_asym_1um_step_part() -> PartDocument {
    make_asym_1um_step_part_with_height(10.0, 1.0)
}

fn make_plate_part(w: f64, d: f64, h: f64) -> PartDocument {
    let mut part = PartDocument::empty("Plate");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, w, d, false);
    let sid = part.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    part.push_feature(
        "Boss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: h,
            symmetric: false,
            reverse: false,
        },
    );
    part
}

fn dist3_f64(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

fn camera_looking_at(
    target: [f64; 3],
    yaw: f32,
    pitch: f32,
    distance: f32,
    projection: ProjectionMode,
) -> OrbitCamera {
    let mut cam = OrbitCamera::default();
    cam.set_target_f64(target);
    cam.yaw = yaw;
    cam.pitch = pitch;
    cam.distance = distance;
    cam.projection = projection;
    cam
}

fn percentile_ms(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = ((sorted.len() - 1) as f64 * p).round() as usize;
    sorted[idx.min(sorted.len() - 1)]
}

/// Exact `8d44f25` linear `f32` scan reference preserved ONLY inside `#[cfg(test)]` so the
/// deterministic 2,000-instance benchmark runs Baseline (`8d44f25` algorithm) vs. Candidate
/// (`AssemblyBvh` BLAS+TLAS) on the exact same host, geometries, settings, and 64/64 rays.
fn baseline_8d44f25_linear_pick_floating(
    out: &AssemblyBuildOutput,
    cam: &OrbitCamera,
    aspect: f32,
    u: f32,
    v: f32,
) -> Option<(u32, u32)> {
    let fo = cam.floating_origin_frame(aspect);
    let (ray_origin, raw_dir) = fo.screen_ray_rel(u, v);
    let dir = raw_dir.normalize_or_zero();
    if dir.length_squared() < 0.5 {
        return None;
    }
    let shift = if fo.active {
        fo.origin_shift_mm
    } else {
        [0.0; 3]
    };
    let mut best_t = f32::INFINITY;
    let mut best: Option<(u32, u32)> = None;

    for comp in &out.components {
        if !comp.mesh.positions.is_empty() && comp.mesh.indices.len() >= 3 {
            let pos = &comp.mesh.positions;
            for tri in comp.mesh.indices.as_chunks::<3>().0 {
                let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
                if i0 >= pos.len() || i1 >= pos.len() || i2 >= pos.len() {
                    continue;
                }
                let (Some(p0), Some(p1), Some(p2)) = (
                    comp.mesh.position_relative_to_f64(i0, shift),
                    comp.mesh.position_relative_to_f64(i1, shift),
                    comp.mesh.position_relative_to_f64(i2, shift),
                ) else {
                    continue;
                };
                let (v0, v1, v2) = (
                    Vec3::from_array(p0),
                    Vec3::from_array(p1),
                    Vec3::from_array(p2),
                );
                let e1 = v1 - v0;
                let e2 = v2 - v0;
                let h = dir.cross(e2);
                let a = e1.dot(h);
                if a.abs() < 1e-7 {
                    continue;
                }
                let f = 1.0 / a;
                let s = ray_origin - v0;
                let bu = f * s.dot(h);
                if !(0.0..=1.0).contains(&bu) {
                    continue;
                }
                let q = s.cross(e1);
                let bv = f * dir.dot(q);
                if bv < 0.0 || bu + bv > 1.0 {
                    continue;
                }
                let t = f * e2.dot(q);
                if t > 1e-4 && t < best_t {
                    best_t = t;
                    let fid = comp.mesh.vert_face_ids.get(i0).copied().unwrap_or(0);
                    best = Some((comp.id, fid));
                }
            }
        } else if let Some(ref lm) = comp.local_mesh {
            let pos = &lm.positions;
            if pos.is_empty() || lm.indices.len() < 3 {
                continue;
            }
            let rel_t = [
                (comp.translation_mm[0] - shift[0]) as f32,
                (comp.translation_mm[1] - shift[1]) as f32,
                (comp.translation_mm[2] - shift[2]) as f32,
            ];
            let model_rel = Mat4::from_translation(Vec3::from_array(rel_t))
                * Mat4::from_rotation_z(comp.rotation_deg[2].to_radians() as f32)
                * Mat4::from_rotation_y(comp.rotation_deg[1].to_radians() as f32)
                * Mat4::from_rotation_x(comp.rotation_deg[0].to_radians() as f32);
            let inv_model = model_rel.inverse();
            let local_origin = inv_model.transform_point3(ray_origin);
            let local_dir = inv_model.transform_vector3(dir).normalize_or_zero();
            if local_dir.length_squared() < 0.5 {
                continue;
            }
            for tri in lm.indices.as_chunks::<3>().0 {
                let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
                if i0 >= pos.len() || i1 >= pos.len() || i2 >= pos.len() {
                    continue;
                }
                let (v0, v1, v2) = (
                    Vec3::from_array(pos[i0]),
                    Vec3::from_array(pos[i1]),
                    Vec3::from_array(pos[i2]),
                );
                let e1 = v1 - v0;
                let e2 = v2 - v0;
                let h = local_dir.cross(e2);
                let a = e1.dot(h);
                if a.abs() < 1e-7 {
                    continue;
                }
                let f = 1.0 / a;
                let s = local_origin - v0;
                let bu = f * s.dot(h);
                if !(0.0..=1.0).contains(&bu) {
                    continue;
                }
                let q = s.cross(e1);
                let bv = f * local_dir.dot(q);
                if bv < 0.0 || bu + bv > 1.0 {
                    continue;
                }
                let t_local = f * e2.dot(q);
                if t_local <= 1e-4 {
                    continue;
                }
                let hit_local = local_origin + local_dir * t_local;
                let hit_rel = model_rel.transform_point3(hit_local);
                let t_rel = (hit_rel - ray_origin).dot(dir);
                if t_rel > 1e-4 && t_rel < best_t {
                    best_t = t_rel;
                    let fid = lm.vert_face_ids.get(i0).copied().unwrap_or(0);
                    best = Some((comp.id, fid));
                }
            }
        }
    }
    best
}

/// Independent brute-force `f64` leaf raycaster for cross-checking `AssemblyBvh` exact agreement.
fn brute_force_f64_pick(
    out: &AssemblyBuildOutput,
    cam: &OrbitCamera,
    u: f32,
    v: f32,
    aspect: f32,
) -> Option<(u32, u32, f64)> {
    let (origin_shift, ray_o_rel, ray_d) = cam.screen_ray_rel_f64(u, v, aspect)?;
    let mut best_t = f64::INFINITY;
    let mut best: Option<(u32, u32, f64)> = None;
    for comp in &out.components {
        for leaf in &comp.leaf_instances {
            let m = DMat4::from_cols_array_2d(&leaf.world_transform_f64);
            let t_leaf = m.w_axis.truncate().to_array();
            let lm = &leaf.local_mesh;
            for tri in lm.indices.as_chunks::<3>().0 {
                let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
                let (Some(lp0), Some(lp1), Some(lp2)) = (
                    lm.world_position_f64(i0),
                    lm.world_position_f64(i1),
                    lm.world_position_f64(i2),
                ) else {
                    continue;
                };
                let to_rel = |lp: [f64; 3]| -> [f64; 3] {
                    let r = m.transform_vector3(DVec3::from_array(lp));
                    [
                        (t_leaf[0] - origin_shift[0]) + r.x,
                        (t_leaf[1] - origin_shift[1]) + r.y,
                        (t_leaf[2] - origin_shift[2]) + r.z,
                    ]
                };
                let (p0, p1, p2) = (to_rel(lp0), to_rel(lp1), to_rel(lp2));
                if let Some((t, _, _)) =
                    crate::viewport::bvh::ray_triangle_f64(ray_o_rel, ray_d, p0, p1, p2)
                {
                    if t < best_t {
                        best_t = t;
                        let fid = leaf
                            .face_id_offset
                            .saturating_add(lm.vert_face_ids.get(i0).copied().unwrap_or(0));
                        best = Some((comp.id, fid, t));
                    }
                }
            }
        }
    }
    best
}

#[allow(clippy::too_many_arguments)]
fn verify_1um_step_pick_pair(
    label: &str,
    out: &AssemblyBuildOutput,
    expected_step_pt: [f64; 3],
    expected_base_pt: [f64; 3],
    expected_step_centroid: [f64; 3],
    expected_base_centroid: [f64; 3],
    cam_yaw: f32,
    cam_pitch: f32,
    projection: ProjectionMode,
) -> (AssemblyFacePick, AssemblyFacePick) {
    let cam_step = camera_looking_at(expected_step_pt, cam_yaw, cam_pitch, 35.0, projection);
    let cam_base = camera_looking_at(expected_base_pt, cam_yaw, cam_pitch, 35.0, projection);

    let p_step = pick_assembly_face_ray_camera(out, &cam_step, 0.5, 0.5, 1.5)
        .unwrap_or_else(|| panic!("[{label}] step face pick missed!"));
    let p_base = pick_assembly_face_ray_camera(out, &cam_base, 0.5, 0.5, 1.5)
        .unwrap_or_else(|| panic!("[{label}] base face pick missed!"));

    // Also verify `pick_assembly_face_ray_floating` agrees to sub-micron precision!
    let fo_step = cam_step.floating_origin_frame(1.5);
    let p_step_fo = pick_assembly_face_ray_floating(out, &fo_step, 0.5, 0.5)
        .unwrap_or_else(|| panic!("[{label}] floating-origin step pick missed!"));
    assert_eq!(p_step.comp_id, p_step_fo.comp_id);
    assert_eq!(p_step.face_id, p_step_fo.face_id);
    assert!(
        dist3_f64(p_step.hit_point_mm_f64, p_step_fo.hit_point_mm_f64) < 1e-4,
        "[{label}] camera vs floating-origin ray hit diverged by {:.6} mm",
        dist3_f64(p_step.hit_point_mm_f64, p_step_fo.hit_point_mm_f64)
    );

    assert_ne!(
        p_step.face_id, p_base.face_id,
        "[{label}] step and base faces must have distinct face IDs"
    );
    assert_eq!(p_step.precision, PickPrecision::FloatingOriginF64);
    assert_eq!(p_base.precision, PickPrecision::FloatingOriginF64);

    let step_hit_err_mm = dist3_f64(p_step.hit_point_mm_f64, expected_step_pt);
    let base_hit_err_mm = dist3_f64(p_base.hit_point_mm_f64, expected_base_pt);
    assert!(
        step_hit_err_mm < 1e-3,
        "[{label}] true ray hit error on step face = {:.4} um (must be < 1.0 um)",
        step_hit_err_mm * 1000.0
    );
    assert!(
        base_hit_err_mm < 1e-3,
        "[{label}] true ray hit error on base face = {:.4} um (must be < 1.0 um)",
        base_hit_err_mm * 1000.0
    );

    // True ray hit vs. Face centroid anchor MUST be explicitly separated on off-center picks!
    let sep_step = dist3_f64(p_step.hit_point_mm_f64, p_step.face_anchor_mm_f64);
    let sep_base = dist3_f64(p_base.hit_point_mm_f64, p_base.face_anchor_mm_f64);
    assert!(
        sep_step > 1.0 && sep_base > 1.0,
        "[{label}] true hit and face anchor must remain distinct on off-center rays (sep={sep_step:.4}, {sep_base:.4} mm)"
    );
    assert!(
        dist3_f64(p_step.face_anchor_mm_f64, expected_step_centroid) < 1e-3,
        "[{label}] step face_anchor_mm_f64 error = {:.4} um",
        dist3_f64(p_step.face_anchor_mm_f64, expected_step_centroid) * 1000.0
    );
    assert!(
        dist3_f64(p_base.face_anchor_mm_f64, expected_base_centroid) < 1e-3,
        "[{label}] base face_anchor_mm_f64 error = {:.4} um",
        dist3_f64(p_base.face_anchor_mm_f64, expected_base_centroid) * 1000.0
    );

    // Measured true-hit 3D distance MUST match analytical 3D distance to < 1 um!
    let expected_dist = dist3_f64(expected_step_pt, expected_base_pt);
    let measured_dist = measure_assembly_pick_distance_mm_f64(&p_step, &p_base);
    assert!(
        (measured_dist - expected_dist).abs() < 1e-3,
        "[{label}] measured true-hit distance error = {:.4} um",
        (measured_dist - expected_dist).abs() * 1000.0
    );

    (p_step, p_base)
}

#[test]
fn assembly_bvh_1um_step_precision_at_0m_250m_750m_direct_nested_rotated_mirrored_and_far_children()
{
    let asym_part = make_asym_1um_step_part();

    // Deliberately off-center probe points on step face (X in [-5,-0.5], Y=10.001, centroid (-2.75, 10.001, 0))
    // and base face (X in [-0.5, 5], Y=10.000, centroid (2.25, 10.000, 0)).
    let local_step_pt = [-3.25_f64, 10.001, 1.75];
    let local_base_pt = [2.75_f64, 10.000, -1.50];
    let local_step_c = [-2.75_f64, 10.001, 0.0];
    let local_base_c = [2.25_f64, 10.000, 0.0];

    let tmp_cache = std::env::temp_dir().join(format!(
        "hainbuch_v19_6_asm_bvh_prec_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&tmp_cache);

    for (scale_lbl, offset) in [
        ("0m", [0.0_f64, 0.0, 0.0]),
        ("250m", [250_000.0, 250_000.0, -250_000.0]),
        ("750m", [750_000.0, 750_000.0, -750_000.0]),
    ] {
        let add = |p: [f64; 3]| [offset[0] + p[0], offset[1] + p[1], offset[2] + p[2]];
        let exp_step = add(local_step_pt);
        let exp_base = add(local_base_pt);
        let exp_step_c = add(local_step_c);
        let exp_base_c = add(local_base_c);

        // 1. Direct component: Full, LDR, and Pure-LDR (comp.mesh cleared) in Perspective & Ortho
        let mut asm_direct = AssemblyDocument::empty("Direct1um");
        asm_direct.add_part_component(
            "StepPart",
            "HB-1UM",
            asym_part.clone(),
            offset,
            [0.0; 3],
            true,
            [0.7, 0.7, 0.75],
        );
        let out_full = asm_direct.solve_and_build(0.05);
        assert!(
            !out_full.components[0].mesh.edges.is_empty(),
            "[{scale_lbl}] direct transformed mesh must preserve edges"
        );
        let mut out_ldr = asm_direct.solve_and_build_lightweight(0.05, Some(&tmp_cache));
        for proj in [ProjectionMode::Perspective, ProjectionMode::Orthographic] {
            let (ps, pb) = verify_1um_step_pick_pair(
                &format!("Direct-Full-{scale_lbl}-{proj:?}"),
                &out_full,
                exp_step,
                exp_base,
                exp_step_c,
                exp_base_c,
                0.12,
                1.46,
                proj,
            );
            let dy_um = (ps.hit_point_mm_f64[1] - pb.hit_point_mm_f64[1]) * 1000.0;
            assert!(
                (dy_um - 1.0).abs() < 0.05,
                "[Direct-Full-{scale_lbl}-{proj:?}] expected 1.000 um step, got {dy_um:.4} um"
            );
        }
        // Clear world mesh to exercise pure-LDR leaf path
        out_ldr.components[0].mesh = RenderMesh::default();
        let (ps_ldr, pb_ldr) = verify_1um_step_pick_pair(
            &format!("Direct-PureLDR-{scale_lbl}"),
            &out_ldr,
            exp_step,
            exp_base,
            exp_step_c,
            exp_base_c,
            0.12,
            1.46,
            ProjectionMode::Perspective,
        );
        assert!(ps_ldr.is_ldr && pb_ldr.is_ldr);
        let dy_ldr_um = (ps_ldr.hit_point_mm_f64[1] - pb_ldr.hit_point_mm_f64[1]) * 1000.0;
        assert!(
            (dy_ldr_um - 1.0).abs() < 0.05,
            "[Direct-PureLDR-{scale_lbl}] expected 1.000 um step, got {dy_ldr_um:.4} um"
        );

        // 2. 2-level Nested rigid SubAssembly (Full & LDR)
        let mut sub = AssemblyDocument::empty("Sub1um");
        sub.add_part_component(
            "ChildStep",
            "HB-1UM",
            asym_part.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        let mut top = AssemblyDocument::empty("TopNested");
        top.components.push(AssemblyComponent {
            id: 1,
            name: "NestedSub".into(),
            part_number: "SUB-1".into(),
            source: ComponentSource::SubAssembly(Box::new(sub)),
            translation_mm: offset,
            rotation_deg: [0.0; 3],
            fixed: true,
            flexible: false,
            suppressed: false,
            color: [0.7; 3],
            material: None,
        });
        let top_full = top.solve_and_build(0.05);
        let top_ldr = top.solve_and_build_lightweight(0.05, Some(&tmp_cache));
        assert!(top_ldr.components[0].mesh.has_floating_origin_local());
        assert!(!top_ldr.components[0].mesh.edges.is_empty());
        let (pn_f, pnb_f) = verify_1um_step_pick_pair(
            &format!("Nested-Full-{scale_lbl}"),
            &top_full,
            exp_step,
            exp_base,
            exp_step_c,
            exp_base_c,
            0.12,
            1.46,
            ProjectionMode::Perspective,
        );
        let (pn_l, pnb_l) = verify_1um_step_pick_pair(
            &format!("Nested-LDR-{scale_lbl}"),
            &top_ldr,
            exp_step,
            exp_base,
            exp_step_c,
            exp_base_c,
            0.12,
            1.46,
            ProjectionMode::Perspective,
        );
        assert_eq!(
            pn_f.face_id, pn_l.face_id,
            "Full & LDR nested face IDs must match"
        );
        assert_eq!(pnb_f.face_id, pnb_l.face_id);
        assert_eq!(pn_f.leaf_path, vec![1, 1]);

        // 3. Rotated component at 0m/250m/750m ([15, 35, -20] deg)
        let rot_deg = [15.0_f64, 35.0, -20.0];
        let mut asm_rot = AssemblyDocument::empty("Rotated1um");
        asm_rot.add_part_component(
            "RotStep",
            "HB-ROT",
            asym_part.clone(),
            offset,
            rot_deg,
            true,
            [0.7; 3],
        );
        let rot_out = asm_rot.solve_and_build(0.05);
        let m_rot = mat4_from_pose_f64(offset, rot_deg);
        let r_step = mat4_transform_point_f64(&m_rot, local_step_pt);
        let r_base = mat4_transform_point_f64(&m_rot, local_base_pt);
        let r_step_c = mat4_transform_point_f64(&m_rot, local_step_c);
        let r_base_c = mat4_transform_point_f64(&m_rot, local_base_c);
        // Aim camera slightly along rotated +Y normal
        let (pr_s, pr_b) = verify_1um_step_pick_pair(
            &format!("Rotated-{scale_lbl}"),
            &rot_out,
            r_step,
            r_base,
            r_step_c,
            r_base_c,
            0.25,
            1.20,
            ProjectionMode::Perspective,
        );
        // Project hit difference onto rotated +Y normal -> must recover exact 1.000 um step!
        let n_world = [m_rot[1][0], m_rot[1][1], m_rot[1][2]];
        let diff_r = [
            pr_s.hit_point_mm_f64[0] - pr_b.hit_point_mm_f64[0],
            pr_s.hit_point_mm_f64[1] - pr_b.hit_point_mm_f64[1],
            pr_s.hit_point_mm_f64[2] - pr_b.hit_point_mm_f64[2],
        ];
        let step_along_n_um =
            (diff_r[0] * n_world[0] + diff_r[1] * n_world[1] + diff_r[2] * n_world[2]) * 1000.0;
        assert!(
            (step_along_n_um - 1.0).abs() < 0.05,
            "[Rotated-{scale_lbl}] rotated normal step height = {step_along_n_um:.4} um (expected 1.000 um)"
        );

        // 4. Mirrored component across plane X = offset[0] + 20.0 (normal +X)
        let mut asm_mir = AssemblyDocument::empty("Mirrored1um");
        let src_id = asm_mir.add_part_component(
            "OrigStep",
            "HB-MIR",
            asym_part.clone(),
            offset,
            [0.0; 3],
            true,
            [0.7; 3],
        );
        let plane_origin = [offset[0] + 20.0, offset[1], offset[2]];
        let plane_normal = [1.0_f64, 0.0, 0.0];
        asm_mir.add_mirror_pattern("MirrorX", src_id, plane_origin, plane_normal);
        let mir_out = asm_mir.solve_and_build(0.05);
        assert_eq!(mir_out.components.len(), 2);
        // Verify BLAS sharing across original & mirrored component!
        let mut mir_bvh = AssemblyBvh::new();
        let mir_stats = mir_bvh.sync(&mir_out, &HashSet::new(), 1);
        assert_eq!(
            mir_stats.blas_count, 1,
            "[{scale_lbl}] mirrored component must share single BLAS with source part"
        );
        let m_ref = mat4_from_reflection_f64(plane_origin, plane_normal);
        let m_step = mat4_transform_point_f64(&m_ref, exp_step);
        let m_base = mat4_transform_point_f64(&m_ref, exp_base);
        let m_step_c = mat4_transform_point_f64(&m_ref, exp_step_c);
        let m_base_c = mat4_transform_point_f64(&m_ref, exp_base_c);
        let (pm_s, pm_b) = verify_1um_step_pick_pair(
            &format!("Mirrored-{scale_lbl}"),
            &mir_out,
            m_step,
            m_base,
            m_step_c,
            m_base_c,
            0.12,
            1.46,
            ProjectionMode::Perspective,
        );
        assert!(pm_s.is_mirrored && pm_b.is_mirrored);
        assert_ne!(pm_s.comp_id, src_id);
        let dy_mir_um = (pm_s.hit_point_mm_f64[1] - pm_b.hit_point_mm_f64[1]) * 1000.0;
        assert!(
            (dy_mir_um - 1.0).abs() < 0.05,
            "[Mirrored-{scale_lbl}] mirrored 1 um step = {dy_mir_um:.4} um"
        );

        // 5. FAR-SEPARATED CHILDREN inside ONE nested rigid SubAssembly (Child A at 0 m, Child B at 250 m / 750 m!)
        if offset[0] > 0.0 {
            let mut sub_far = AssemblyDocument::empty("WideSub");
            sub_far.add_part_component(
                "NearChild",
                "HB-N",
                asym_part.clone(),
                [0.0; 3],
                [0.0; 3],
                true,
                [0.6, 0.7, 0.8],
            );
            sub_far.add_part_component(
                "FarChild",
                "HB-F",
                asym_part.clone(),
                offset,
                [0.0; 3],
                true,
                [0.8, 0.6, 0.6],
            );
            let mut top_far = AssemblyDocument::empty("TopWideSub");
            top_far.components.push(AssemblyComponent {
                id: 1,
                name: "WideSubAsm".into(),
                part_number: "WIDE-1".into(),
                source: ComponentSource::SubAssembly(Box::new(sub_far)),
                translation_mm: [0.0; 3],
                rotation_deg: [0.0; 3],
                fixed: true,
                flexible: false,
                suppressed: false,
                color: [0.7; 3],
                material: None,
            });
            for (mode_lbl, wide_out) in [
                ("Full", top_far.solve_and_build(0.05)),
                (
                    "LDR",
                    top_far.solve_and_build_lightweight(0.05, Some(&tmp_cache)),
                ),
            ] {
                assert_eq!(wide_out.components[0].leaf_instances.len(), 2);
                // Verify BOTH NearChild (0 m) AND FarChild (250 m / 750 m) preserve < 1 um error
                // AND exact 1.000 um step height inside the SAME nested subassembly!
                let (pn_near_s, pn_near_b) = verify_1um_step_pick_pair(
                    &format!("FarChildren-{mode_lbl}-{scale_lbl}-Near"),
                    &wide_out,
                    local_step_pt,
                    local_base_pt,
                    local_step_c,
                    local_base_c,
                    0.12,
                    1.46,
                    ProjectionMode::Perspective,
                );
                let (pn_far_s, pn_far_b) = verify_1um_step_pick_pair(
                    &format!("FarChildren-{mode_lbl}-{scale_lbl}-Far"),
                    &wide_out,
                    exp_step,
                    exp_base,
                    exp_step_c,
                    exp_base_c,
                    0.12,
                    1.46,
                    ProjectionMode::Perspective,
                );
                assert_ne!(pn_near_s.leaf_id, pn_far_s.leaf_id);
                assert_ne!(pn_near_s.face_id, pn_far_s.face_id);
                let dy_near =
                    (pn_near_s.hit_point_mm_f64[1] - pn_near_b.hit_point_mm_f64[1]) * 1000.0;
                let dy_far = (pn_far_s.hit_point_mm_f64[1] - pn_far_b.hit_point_mm_f64[1]) * 1000.0;
                assert!(
                    (dy_near - 1.0).abs() < 0.05 && (dy_far - 1.0).abs() < 0.05,
                    "[FarChildren-{mode_lbl}-{scale_lbl}] near={dy_near:.4}um, far={dy_far:.4}um (both must be 1.000 um!)"
                );
            }
        }
    }

    let _ = std::fs::remove_dir_all(&tmp_cache);
}

#[test]
fn assembly_bvh_occluded_distractor_multi_component_ray_and_invalidation_matrix() {
    let asym_part = make_asym_1um_step_part();
    let offset = [250_000.0_f64, 0.0, 0.0];

    // Stack 3 components along the exact same vertical ray at X = 250 m:
    //   Rear (Target AsymStep1um) at Y = 0..10.001
    //   Middle (Plate)            at Y = 18..20
    //   Front (Distractor Plate)  at Y = 32..34
    let mut asm = AssemblyDocument::empty("StackedRayAndInvalidation");
    let id_rear = asm.add_part_component(
        "RearTarget",
        "T-REAR",
        asym_part.clone(),
        offset,
        [0.0; 3],
        true,
        [0.6, 0.7, 0.8],
    );
    let id_mid = asm.add_part_component(
        "MidPlate",
        "T-MID",
        make_plate_part(14.0, 12.0, 2.0),
        [offset[0], 18.0, offset[2]],
        [0.0; 3],
        true,
        [0.7, 0.8, 0.6],
    );
    let id_front = asm.add_part_component(
        "FrontDistractor",
        "T-FRONT",
        make_plate_part(14.0, 12.0, 2.0),
        [offset[0], 32.0, offset[2]],
        [0.0; 3],
        false,
        [0.85, 0.3, 0.3],
    );

    let mut ws = AssemblyWorkspaceState::default();
    ws.load_assembly(asm);
    ws.apply_solved_output(ws.assembly.solve_and_build(0.05));
    ws.rebuild_gpu_mesh();

    let probe_x = offset[0] - 3.25;
    let probe_z = offset[2] + 1.75;
    ws.preview_camera = camera_looking_at(
        [probe_x, 10.001, probe_z],
        0.0,
        1.56,
        65.0,
        ProjectionMode::Orthographic,
    );

    // 1. All 3 visible -> nearest (FrontDistractor, Y=34.0) wins; RearTarget is occluded!
    let hit1 = ws
        .pick_assembly_face_at(0.5, 0.5, 1.5)
        .expect("must hit front distractor");
    assert_eq!(hit1.comp_id, id_front);
    assert!((hit1.hit_point_mm_f64[1] - 34.0).abs() < 1e-3);

    // Repeat identical sync -> CacheHit (0 BLAS built)
    let st_cache = ws.sync_assembly_bvh().expect("stats");
    assert_eq!(st_cache.last_build_kind, AssemblyBvhBuildKind::CacheHit);
    assert_eq!(st_cache.blas_built, 0);

    // 2. Hide FrontDistractor -> TLAS rebuild reuses 100% BLASes, ray now hits MidPlate (Y=20.0)
    ws.set_component_visibility(id_front, false);
    let st_vis = ws.assembly_bvh().stats();
    assert_eq!(st_vis.blas_built, 0);
    assert_eq!(st_vis.tlas_leaf_count, 2);
    let hit2 = ws
        .pick_assembly_face_at(0.5, 0.5, 1.5)
        .expect("must hit middle plate");
    assert_eq!(hit2.comp_id, id_mid);
    assert!((hit2.hit_point_mm_f64[1] - 20.0).abs() < 1e-3);

    // 3. Hide MidPlate too -> ray now hits RearTarget 1 um step (Y=10.001) at 250 m!
    ws.set_component_visibility(id_mid, false);
    let hit3 = ws
        .pick_assembly_face_at(0.5, 0.5, 1.5)
        .expect("must hit rear 1um step");
    assert_eq!(hit3.comp_id, id_rear);
    assert!((hit3.hit_point_mm_f64[1] - 10.001).abs() < 1e-3);

    // Restore visibility -> hits FrontDistractor again deterministically
    ws.set_component_visibility(id_front, true);
    ws.set_component_visibility(id_mid, true);
    let hit_restored = ws.pick_assembly_face_at(0.5, 0.5, 1.5).expect("restored");
    assert_eq!(hit_restored.comp_id, id_front);

    // 4. Pose/Exploded change -> TLAS refit (or rebuild on large SA growth), 0 BLAS rebuilds!
    ws.assembly.exploded_factor = 1.0;
    ws.apply_solved_output(ws.assembly.solve_and_build(0.05));
    ws.revision += 1;
    let st_exp = ws.sync_assembly_bvh().expect("exploded sync");
    assert_eq!(st_exp.blas_built, 0, "exploded view must reuse 100% BLASes");
    assert!(matches!(
        st_exp.last_build_kind,
        AssemblyBvhBuildKind::TlasRefit | AssemblyBvhBuildKind::TlasRebuild
    ));
    let hit_exp = ws
        .pick_assembly_face_at(0.5, 0.5, 1.5)
        .expect("exploded hit");
    assert_eq!(hit_exp.comp_id, id_front);
    assert!(
        hit_exp.hit_point_mm_f64[1] > 50.0,
        "exploded front distractor must move higher in +Y, got {}",
        hit_exp.hit_point_mm_f64[1]
    );
    ws.assembly.exploded_factor = 0.0;

    // 5. Suppression -> suppressed component disappears from solved output & BVH
    ws.assembly.components[2].suppressed = true;
    ws.assembly.components[1].suppressed = true;
    ws.apply_solved_output(ws.assembly.solve_and_build(0.05));
    ws.revision += 1;
    let hit_sup = ws.pick_assembly_face_at(0.5, 0.5, 1.5).expect("suppressed");
    assert_eq!(hit_sup.comp_id, id_rear);
    assert_eq!(ws.assembly_bvh().stats().tlas_leaf_count, 1);

    // 6. Geometry edit (base height 10.0 -> 14.0 mm) -> BLAS rebuilt & hit moves to Y=14.001!
    ws.assembly.components[0].source =
        ComponentSource::EmbeddedPart(Box::new(make_asym_1um_step_part_with_height(14.0, 1.0)));
    ws.apply_solved_output(ws.assembly.solve_and_build(0.05));
    ws.revision += 1;
    let st_edit = ws.sync_assembly_bvh().expect("edit sync");
    assert_eq!(st_edit.last_build_kind, AssemblyBvhBuildKind::FullRebuild);
    assert!(st_edit.blas_built >= 1);
    let hit_edit = ws.pick_assembly_face_at(0.5, 0.5, 1.5).expect("edited hit");
    assert!(
        (hit_edit.hit_point_mm_f64[1] - 14.001).abs() < 1e-3,
        "edited geometry must invalidate BLAS and hit Y=14.001, got {:.6}",
        hit_edit.hit_point_mm_f64[1]
    );

    // 7. TNP face-ID mutation on new immutable snapshot -> BLAS key invalidates and returns shifted face ID!
    let orig_fid = hit_edit.face_id;
    let mut tnp_out = ws.assembly.solve_and_build(0.05);
    {
        let comp = &mut tnp_out.components[0];
        let mut mutated_lm = (*comp.leaf_instances[0].local_mesh).clone();
        for fid in &mut mutated_lm.vert_face_ids {
            *fid = fid.saturating_add(100);
        }
        for fm in &mut mutated_lm.faces {
            fm.id = fm.id.saturating_add(100);
        }
        comp.leaf_instances[0].local_mesh = Arc::new(mutated_lm);
    }
    ws.apply_solved_output(tnp_out);
    let st_tnp = ws.sync_assembly_bvh().expect("tnp sync");
    assert_eq!(st_tnp.last_build_kind, AssemblyBvhBuildKind::FullRebuild);
    let hit_tnp = ws.pick_assembly_face_at(0.5, 0.5, 1.5).expect("tnp hit");
    assert_eq!(hit_tnp.face_id, orig_fid + 100);

    // 8. Reload via load_assembly -> clears stale hidden_components, last_pick, and BVH
    ws.set_component_visibility(999, false);
    ws.last_pick = Some(hit_tnp);
    ws.load_assembly(AssemblyDocument::empty("ReloadedEmpty"));
    assert!(ws.hidden_components().is_empty());
    assert!(ws.last_pick.is_none());
    assert_eq!(ws.assembly_bvh().stats().tlas_leaf_count, 0);

    // 9. Duplicate geometric instances (100 identical parts) -> exactly 1 shared BLAS!
    let lm = Arc::new(asym_part.rebuild(0.1).mesh);
    let mut dup_comps = Vec::with_capacity(100);
    for i in 0..100u32 {
        let tx = (i as f64) * 25.0;
        let m = mat4_from_pose_f64([tx, 0.0, 0.0], [0.0; 3]);
        dup_comps.push(ComponentRenderData {
            id: i + 1,
            name: format!("Dup_{i}"),
            part_number: "DUP-1".into(),
            color: [0.7; 3],
            translation_mm: [tx, 0.0, 0.0],
            rotation_deg: [0.0; 3],
            mass_grams: 10.0,
            volume_mm3: 800.0,
            interferes: false,
            leaf_id: format!("root/comp_{}#0", i + 1),
            material_status: hainbuch_core::MaterialAssignmentStatus::NativeDocumentAuthoritative,
            verified_material: Some(hainbuch_core::MaterialKind::AlloySteel42CrMo4),
            verified_mass_grams: Some(10.0),
            source_drift_detected: false,
            geometry_key: 0xDEAD_BEEF,
            local_mesh: Some(Arc::clone(&lm)),
            leaf_instances: vec![AssemblyLeafRenderData {
                leaf_id: u64::from(i + 1),
                component_path: vec![i + 1],
                geometry_key: 0xDEAD_BEEF,
                local_mesh: Arc::clone(&lm),
                world_transform_f64: m,
                face_id_offset: 0,
                edge_id_offset: 0,
                mirrored: false,
                exploded_offset_mm: [0.0; 3],
                is_ldr: true,
                world_bbox_min_f64: [tx - 5.0, 0.0, -4.0],
                world_bbox_max_f64: [tx + 5.0, 10.001, 4.0],
            }],
            mesh: RenderMesh::default(),
        });
    }
    let dup_out = AssemblyBuildOutput {
        components: dup_comps,
        collisions: Vec::new(),
        bom: Vec::new(),
        total_mass_grams: 1000.0,
        center_of_gravity_mm: [1250.0, 5.0, 0.0],
        min_clearance_mm: None,
        solve_status: AssemblySolveStatus::FullyConstrained,
        total_remaining_dof: 0,
        dof_status: HashMap::new(),
        mate_diagnostics: Vec::new(),
        mate_residual_mm: 0.0,
        mate_angular_residual_deg: 0.0,
        compound_solid: None,
        exploded_compound_solid: None,
        component_parts: Vec::new(),
        in_context_resolved: Vec::new(),
        diagnostics: Vec::new(),
        missing_components: Vec::new(),
        material_warnings: Vec::new(),
        all_materials_verified: true,
        unverified_material_components: Vec::new(),
        verified_total_mass_grams: Some(1000.0),
        verified_center_of_gravity_mm: Some([1250.0, 5.0, 0.0]),
        elapsed_ms: 0.0,
    };
    let mut dup_bvh = AssemblyBvh::new();
    let st_dup = dup_bvh.sync(&dup_out, &HashSet::new(), 1);
    assert_eq!(
        st_dup.blas_count, 1,
        "100 identical instances must share 1 BLAS"
    );
    assert_eq!(st_dup.tlas_leaf_count, 100);

    // Translate 10 instances -> fast O(N) TLAS refit reusing the single BLAS!
    let mut dup_moved = dup_out;
    for c in dup_moved.components.iter_mut().take(10) {
        c.translation_mm[1] += 5.0;
        c.leaf_instances[0].world_transform_f64[3][1] += 5.0;
        c.leaf_instances[0].world_bbox_min_f64[1] += 5.0;
        c.leaf_instances[0].world_bbox_max_f64[1] += 5.0;
    }
    let st_refit = dup_bvh.sync(&dup_moved, &HashSet::new(), 2);
    assert_eq!(st_refit.last_build_kind, AssemblyBvhBuildKind::TlasRefit);
    assert_eq!(st_refit.blas_built, 0);
    assert_eq!(st_refit.blas_reused, 1);
}

#[test]
fn assembly_bvh_real_example_hainbuch_toplus_mini_65_evo_pro_hcasm_workflow() {
    let hcasm_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("crates")
        .parent()
        .expect("repo root")
        .join("examples/hainbuch_toplus_mini_65_evo_pro.hcasm");
    let json = std::fs::read_to_string(&hcasm_path).expect("read toplus hcasm");
    let hcasm: AssemblyDocument = serde_json::from_str(&json).expect("parse toplus hcasm");

    // Use LDR build with temp disk cache (avoids 29s pairwise B-Rep collision checks while building
    // the exact 7 real OCCT parts, 572 faces, and 27,892 triangles of the TOPlus mini 65 EVO PRO!)
    let tmp_dir =
        std::env::temp_dir().join(format!("hainbuch_v19_6_toplus_ldr_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    let out = hcasm.solve_and_build_lightweight(0.35, Some(&tmp_dir));
    assert_eq!(out.components.len(), 7);

    let total_faces: usize = out.components.iter().map(|c| c.mesh.faces.len()).sum();
    let total_tris: usize = out
        .components
        .iter()
        .map(|c| c.mesh.indices.len() / 3)
        .sum();
    assert!(total_faces >= 400 && total_tris >= 15_000);

    let mut bvh = AssemblyBvh::new();
    let stats = bvh.sync(&out, &HashSet::new(), 1);
    assert_eq!(stats.tlas_leaf_count, 7);

    // Sweep 25 isometric rays + 25 front-spindle rays (pitch=1.25 looking into the chuck nose so
    // outer chuck body Pos1, collet head Pos2, drawbar/end-stop, and rubber segments are all visible).
    let aspect = 16.0 / 9.0;
    let mut cam_iso = OrbitCamera::default();
    cam_iso.set_target_f64(out.center_of_gravity_mm);
    cam_iso.distance = 240.0;
    cam_iso.yaw = 0.65;
    cam_iso.pitch = 0.45;

    let mut cam_front = OrbitCamera::default();
    cam_front.set_target_f64(out.center_of_gravity_mm);
    cam_front.distance = 240.0;
    cam_front.yaw = 0.25;
    cam_front.pitch = 1.25;

    let mut bvh_times = Vec::new();
    let mut distinct_hits: Vec<AssemblyFacePick> = Vec::new();
    let mut off_center_verified = 0usize;
    let mut total_hits = 0usize;

    for cam in [&cam_iso, &cam_front] {
        for iy in 0..5 {
            for ix in 0..5 {
                let u = 0.22 + (ix as f32) * 0.14;
                let v = 0.22 + (iy as f32) * 0.14;
                let tp = Instant::now();
                let hit = pick_assembly_face_ray_bvh(&bvh, cam, u, v, aspect);
                bvh_times.push(tp.elapsed().as_secs_f64() * 1000.0);

                let brute = brute_force_f64_pick(&out, cam, u, v, aspect);
                match (&hit, brute) {
                    (Some(bh), Some((exp_cid, exp_fid, exp_t))) => {
                        total_hits += 1;
                        assert_eq!(bh.comp_id, exp_cid, "BVH comp_id mismatch at ({u},{v})");
                        assert_eq!(bh.face_id, exp_fid, "BVH face_id mismatch at ({u},{v})");
                        assert!(
                            (bh.hit_t_mm - exp_t).abs() < 1e-4,
                            "BVH hit_t mismatch: {:.6} vs {:.6}",
                            bh.hit_t_mm,
                            exp_t
                        );
                        if dist3_f64(bh.hit_point_mm_f64, bh.face_anchor_mm_f64) > 0.1 {
                            off_center_verified += 1;
                        }
                        if distinct_hits.iter().all(|p| p.comp_id != bh.comp_id) {
                            distinct_hits.push(bh.clone());
                        }
                    }
                    (None, None) => {}
                    (a, b) => panic!("BVH vs brute mismatch at ({u},{v}): bvh={a:?} brute={b:?}"),
                }
            }
        }
    }
    bvh_times.sort_by(f64::total_cmp);
    assert!(
        off_center_verified >= 10,
        "real hcasm off-center rays must separate true hit from face anchor, got {off_center_verified}"
    );
    assert!(
        distinct_hits.len() >= 2,
        "must pick at least 2 distinct chuck components for mate workflow, got {}",
        distinct_hits.len()
    );

    // Verify 2-click Mate workflow (`infer_mate_from_picked_faces`) on two real picked chuck parts!
    let p_a = &distinct_hits[0];
    let p_b = &distinct_hits[1];
    let comp_a = out.components.iter().find(|c| c.id == p_a.comp_id).unwrap();
    let comp_b = out.components.iter().find(|c| c.id == p_b.comp_id).unwrap();
    let mate_res = infer_mate_from_picked_faces(comp_a, p_a.face_id, comp_b, p_b.face_id);
    assert!(
        mate_res.is_ok(),
        "real hcasm infer_mate_from_picked_faces failed: {mate_res:?}"
    );
    let d_hit = measure_assembly_pick_distance_mm_f64(p_a, p_b);
    let d_anc = measure_assembly_anchor_distance_mm_f64(p_a, p_b);
    assert!(d_hit.is_finite() && d_hit > 0.0 && d_anc.is_finite());

    eprintln!(
        "\n=== REAL EXAMPLE: hainbuch_toplus_mini_65_evo_pro.hcasm ===\n\
         Components: {} | Faces: {} | Triangles: {} | BLAS: {} | Leaves: {}\n\
         Cold-Build: {:.3} ms | Warm Pick (50 rays, {total_hits} hits, 100% brute-force match): p50={:.4} ms, p95={:.4} ms\n\
         Distinct components picked: {} ({:?}) | Off-center true-hit != anchor: {off_center_verified}/{total_hits} | Mate inference: OK (d_hit={:.3} mm, d_anchor={:.3} mm)\n",
        out.components.len(),
        total_faces,
        total_tris,
        stats.blas_count,
        stats.tlas_leaf_count,
        stats.last_sync_ms,
        percentile_ms(&bvh_times, 0.50),
        percentile_ms(&bvh_times, 0.95),
        distinct_hits.len(),
        distinct_hits.iter().map(|h| h.comp_name.as_str()).collect::<Vec<_>>(),
        d_hit,
        d_anc,
    );

    let _ = std::fs::remove_dir_all(&tmp_dir);
}

fn build_four_real_occt_geometries() -> Vec<(&'static str, u64, Arc<RenderMesh>)> {
    // 1. Asymmetric stepped flange with 1 um precision step and through-bore
    let flange_base = BrepSolid::make_box([30.0, 12.0, 20.0], [0.0, 0.0, 0.0]).expect("flange");
    let flange_sh = BrepSolid::make_box([14.0, 6.0, 10.0], [0.0, 12.0, 0.0]).expect("shoulder");
    let flange_step = BrepSolid::make_box([6.0, 0.001, 10.0], [0.0, 18.0, 0.0]).expect("1um step");
    let flange_bore =
        BrepSolid::make_cylinder(4.0, 22.0, [22.0, -2.0, 10.0], [0.0, 1.0, 0.0]).expect("bore");
    let flange = flange_base
        .fuse(&flange_sh)
        .expect("f1")
        .fuse(&flange_step)
        .expect("f2")
        .cut(&flange_bore)
        .expect("c1");
    let m1 = Arc::new(flange.tessellate(0.15, 0.25));

    // 2. Stepped cylindrical collet sleeve
    let outer = BrepSolid::make_cylinder(14.0, 24.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("o");
    let collar =
        BrepSolid::make_cylinder(18.0, 8.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("collar");
    let inner =
        BrepSolid::make_cylinder(8.0, 28.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).expect("inner");
    let sleeve = outer.fuse(&collar).expect("s1").cut(&inner).expect("s2");
    let m2 = Arc::new(sleeve.tessellate(0.15, 0.25));

    // 3. Asymmetric precision L-clamp block with pocket
    let lb1 = BrepSolid::make_box([26.0, 14.0, 18.0], [0.0, 0.0, 0.0]).expect("lb1");
    let pocket = BrepSolid::make_box([12.0, 8.0, 10.0], [10.0, 7.0, 4.0]).expect("pocket");
    let clamp = lb1.cut(&pocket).expect("clamp");
    let m3 = Arc::new(clamp.tessellate(0.15, 0.25));

    // 4. Socket head cap bolt M8
    let head = BrepSolid::make_cylinder(6.5, 8.0, [0.0, 16.0, 0.0], [0.0, 1.0, 0.0]).expect("h");
    let shank = BrepSolid::make_cylinder(4.0, 16.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("sh");
    let hex_sock = BrepSolid::make_box([5.0, 5.0, 5.0], [-2.5, 20.0, -2.5]).expect("sock");
    let bolt = head.fuse(&shank).expect("b1").cut(&hex_sock).expect("b2");
    let m4 = Arc::new(bolt.tessellate(0.15, 0.25));

    vec![
        ("FlangeStep1um", 0xA101, m1),
        ("ColletSleeve", 0xA102, m2),
        ("PrecisionClampBlock", 0xA103, m3),
        ("SocketBoltM8", 0xA104, m4),
    ]
}

/// Picks an interior centroid of the highest `+Y`-facing triangle on a local mesh so a top-down
/// camera ray is guaranteed to hit solid surface (never an axial through-bore hole!).
fn top_surface_triangle_probe(lm: &RenderMesh) -> ([f64; 3], u32) {
    let mut best_y = f64::NEG_INFINITY;
    let mut best = ([0.0_f64; 3], 0u32);
    for tri in lm.indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        let (Some(p0), Some(p1), Some(p2)) = (
            lm.world_position_f64(i0),
            lm.world_position_f64(i1),
            lm.world_position_f64(i2),
        ) else {
            continue;
        };
        let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
        let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
        let nx = e1[1] * e2[2] - e1[2] * e2[1];
        let ny = e1[2] * e2[0] - e1[0] * e2[2];
        let nz = e1[0] * e2[1] - e1[1] * e2[0];
        let area2 = (nx * nx + ny * ny + nz * nz).sqrt();
        if area2 < 1e-4 {
            continue;
        }
        if (ny / area2).abs() > 0.98 {
            let cy = (p0[1] + p1[1] + p2[1]) / 3.0;
            if cy > best_y {
                best_y = cy;
                best = (
                    [
                        (p0[0] + p1[0] + p2[0]) / 3.0,
                        cy,
                        (p0[2] + p1[2] + p2[2]) / 3.0,
                    ],
                    lm.vert_face_ids.get(i0).copied().unwrap_or(0),
                );
            }
        }
    }
    best
}

#[test]
fn assembly_bvh_2000_rendered_instances_benchmark_baseline_vs_candidate() {
    let geoms = build_four_real_occt_geometries();
    let probes: Vec<([f64; 3], u32)> = geoms
        .iter()
        .map(|(_, _, m)| top_surface_triangle_probe(m))
        .collect();

    let rss_start = cache_stats().process_rss_bytes.unwrap_or(0);
    let mut comps_ldr = Vec::with_capacity(2000);
    let mut id = 1u32;
    let mut total_faces = 0usize;
    let mut total_tris = 0usize;
    for iz in 0..10 {
        for iy in 0..10 {
            for ix in 0..20 {
                let g_idx = ((ix + iy * 3 + iz * 7) % 4) as usize;
                let (g_name, g_key, ref lm) = geoms[g_idx];
                let tx = (ix as f64) * 80.0;
                let ty = (iy as f64) * 80.0;
                let tz = (iz as f64) * 80.0;
                let ry = ((id % 4) as f64) * 90.0;
                let world_m = mat4_from_pose_f64([tx, ty, tz], [0.0, ry, 0.0]);
                // Exact local bounds for leaf metadata
                let mut lmin = [f64::INFINITY; 3];
                let mut lmax = [f64::NEG_INFINITY; 3];
                for vi in 0..lm.positions.len() {
                    if let Some(p) = lm.world_position_f64(vi) {
                        for k in 0..3 {
                            lmin[k] = lmin[k].min(p[k]);
                            lmax[k] = lmax[k].max(p[k]);
                        }
                    }
                }
                let mut wmin = [f64::INFINITY; 3];
                let mut wmax = [f64::NEG_INFINITY; 3];
                for cx in [lmin[0], lmax[0]] {
                    for cy in [lmin[1], lmax[1]] {
                        for cz in [lmin[2], lmax[2]] {
                            let wp = mat4_transform_point_f64(&world_m, [cx, cy, cz]);
                            for k in 0..3 {
                                wmin[k] = wmin[k].min(wp[k]);
                                wmax[k] = wmax[k].max(wp[k]);
                            }
                        }
                    }
                }
                total_faces += lm.faces.len();
                total_tris += lm.indices.len() / 3;
                comps_ldr.push(ComponentRenderData {
                    id,
                    name: format!("{g_name}_{id}"),
                    part_number: format!("HB-2K-{g_idx}"),
                    color: [0.65, 0.70, 0.76],
                    translation_mm: [tx, ty, tz],
                    rotation_deg: [0.0, ry, 0.0],
                    mass_grams: 50.0,
                    volume_mm3: 6400.0,
                    interferes: false,
                    leaf_id: format!("root/comp_{id}#0"),
                    material_status:
                        hainbuch_core::MaterialAssignmentStatus::NativeDocumentAuthoritative,
                    verified_material: Some(hainbuch_core::MaterialKind::AlloySteel42CrMo4),
                    verified_mass_grams: Some(50.0),
                    source_drift_detected: false,
                    geometry_key: g_key,
                    local_mesh: Some(Arc::clone(lm)),
                    leaf_instances: vec![AssemblyLeafRenderData {
                        leaf_id: u64::from(id),
                        component_path: vec![id],
                        geometry_key: g_key,
                        local_mesh: Arc::clone(lm),
                        world_transform_f64: world_m,
                        face_id_offset: 0,
                        edge_id_offset: 0,
                        mirrored: false,
                        exploded_offset_mm: [0.0; 3],
                        is_ldr: true,
                        world_bbox_min_f64: wmin,
                        world_bbox_max_f64: wmax,
                    }],
                    mesh: RenderMesh::default(),
                });
                id += 1;
            }
        }
    }
    let out_ldr = AssemblyBuildOutput {
        components: comps_ldr,
        collisions: Vec::new(),
        bom: Vec::new(),
        total_mass_grams: 100_000.0,
        center_of_gravity_mm: [760.0, 360.0, 360.0],
        min_clearance_mm: None,
        solve_status: AssemblySolveStatus::FullyConstrained,
        total_remaining_dof: 0,
        dof_status: HashMap::new(),
        mate_diagnostics: Vec::new(),
        mate_residual_mm: 0.0,
        mate_angular_residual_deg: 0.0,
        compound_solid: None,
        exploded_compound_solid: None,
        component_parts: Vec::new(),
        in_context_resolved: Vec::new(),
        diagnostics: Vec::new(),
        missing_components: Vec::new(),
        material_warnings: Vec::new(),
        all_materials_verified: true,
        unverified_material_components: Vec::new(),
        verified_total_mass_grams: Some(100_000.0),
        verified_center_of_gravity_mm: Some([760.0, 360.0, 360.0]),
        elapsed_ms: 0.0,
    };

    // Build 64 deterministic surface-verified target queries (100% guaranteed to hit known component + face!)
    let aspect = 16.0 / 9.0;
    let mut queries: Vec<(u32, u32, [f64; 3], OrbitCamera)> = Vec::with_capacity(64);
    for k in 0..64 {
        let idx = (k * 31 + 5) % 2000;
        let comp = &out_ldr.components[idx];
        let g_idx = match comp.geometry_key {
            0xA101 => 0,
            0xA102 => 1,
            0xA103 => 2,
            _ => 3,
        };
        let (local_pt, expected_fid) = probes[g_idx];
        let world_pt =
            mat4_transform_point_f64(&comp.leaf_instances[0].world_transform_f64, local_pt);
        // Place camera 22 mm directly above the surface point (inside the 80 mm grid aisle)
        let cam = camera_looking_at(world_pt, 0.02, 1.54, 22.0, ProjectionMode::Perspective);
        queries.push((comp.id, expected_fid, world_pt, cam));
    }

    // ---- CANDIDATE: AssemblyBvh (Shared BLAS + f64 TLAS, zero world-mesh materialization!) ----
    let mut bvh = AssemblyBvh::new();
    let cold_stats = bvh.sync(&out_ldr, &HashSet::new(), 1);
    let rss_after_bvh = cache_stats().process_rss_bytes.unwrap_or(0);
    assert_eq!(
        cold_stats.blas_count, 4,
        "2,000 instances of 4 parts must build exactly 4 BLASes"
    );
    assert_eq!(cold_stats.tlas_leaf_count, 2000);
    assert_eq!(
        cold_stats.last_build_kind,
        AssemblyBvhBuildKind::FullRebuild
    );

    // Cache-hit sync
    let hit_stats = bvh.sync(&out_ldr, &HashSet::new(), 1);
    assert_eq!(hit_stats.last_build_kind, AssemblyBvhBuildKind::CacheHit);

    // Warm Pick + Pairwise Measure (64/64 rays, exact identity + < 1 um error verified!)
    let mut cand_pick_times = Vec::with_capacity(queries.len());
    let mut cand_picks: Vec<AssemblyFacePick> = Vec::with_capacity(queries.len());
    let mut max_hit_err_um = 0.0_f64;
    for &(exp_cid, exp_fid, exp_pt, ref cam) in &queries {
        let tp = Instant::now();
        let hit = pick_assembly_face_ray_bvh(&bvh, cam, 0.5, 0.5, aspect)
            .unwrap_or_else(|| panic!("Candidate BVH missed comp #{exp_cid}"));
        let dt_ms = tp.elapsed().as_secs_f64() * 1000.0;
        cand_pick_times.push(dt_ms);
        assert_eq!(hit.comp_id, exp_cid, "Candidate BVH wrong comp_id");
        assert_eq!(
            hit.face_id, exp_fid,
            "Candidate BVH wrong face_id on comp #{exp_cid}"
        );
        let err_um = dist3_f64(hit.hit_point_mm_f64, exp_pt) * 1000.0;
        max_hit_err_um = max_hit_err_um.max(err_um);
        assert!(
            err_um < 1.0,
            "Candidate BVH hit error on comp #{exp_cid} = {err_um:.4} um (>= 1 um)"
        );
        cand_picks.push(hit);
    }
    // Pairwise measurement timing (32 pairs)
    let mut cand_measure_times = Vec::with_capacity(32);
    for pair in 0..32 {
        let a = &cand_picks[2 * pair];
        let b = &cand_picks[2 * pair + 1];
        let exp_d = dist3_f64(queries[2 * pair].2, queries[2 * pair + 1].2);
        let tm = Instant::now();
        let got_d = measure_assembly_pick_distance_mm_f64(a, b);
        cand_measure_times.push(tm.elapsed().as_secs_f64() * 1000.0);
        assert!((got_d - exp_d).abs() < 1e-3);
    }
    cand_pick_times.sort_by(f64::total_cmp);
    cand_measure_times.sort_by(f64::total_cmp);

    // Pose-change TLAS Refit (translate 50 components by +2 mm in Y)
    let mut out_moved = AssemblyBuildOutput {
        components: out_ldr.components.clone(),
        collisions: Vec::new(),
        bom: Vec::new(),
        total_mass_grams: out_ldr.total_mass_grams,
        center_of_gravity_mm: out_ldr.center_of_gravity_mm,
        min_clearance_mm: None,
        solve_status: AssemblySolveStatus::FullyConstrained,
        total_remaining_dof: 0,
        dof_status: HashMap::new(),
        mate_diagnostics: Vec::new(),
        mate_residual_mm: 0.0,
        mate_angular_residual_deg: 0.0,
        compound_solid: None,
        exploded_compound_solid: None,
        component_parts: Vec::new(),
        in_context_resolved: Vec::new(),
        diagnostics: Vec::new(),
        missing_components: Vec::new(),
        material_warnings: Vec::new(),
        all_materials_verified: true,
        unverified_material_components: Vec::new(),
        verified_total_mass_grams: Some(out_ldr.total_mass_grams),
        verified_center_of_gravity_mm: Some(out_ldr.center_of_gravity_mm),
        elapsed_ms: 0.0,
    };
    for c in out_moved.components.iter_mut().take(50) {
        c.translation_mm[1] += 2.0;
        c.leaf_instances[0].world_transform_f64[3][1] += 2.0;
        c.leaf_instances[0].world_bbox_min_f64[1] += 2.0;
        c.leaf_instances[0].world_bbox_max_f64[1] += 2.0;
    }
    let refit_stats = bvh.sync(&out_moved, &HashSet::new(), 2);
    assert_eq!(refit_stats.last_build_kind, AssemblyBvhBuildKind::TlasRefit);
    assert_eq!(refit_stats.blas_built, 0);
    assert_eq!(refit_stats.blas_reused, 4);

    // Visibility-change TLAS Rebuild (hide 100 components -> 1,900 active leaves, 0 BLAS builds!)
    let hidden_100: HashSet<u32> = (1..=100).collect();
    let vis_rebuild_stats = bvh.sync(&out_ldr, &hidden_100, 3);
    assert_eq!(
        vis_rebuild_stats.last_build_kind,
        AssemblyBvhBuildKind::TlasRebuild
    );
    assert_eq!(vis_rebuild_stats.blas_built, 0);
    assert_eq!(vis_rebuild_stats.tlas_leaf_count, 1900);

    // ---- BASELINE (exact 8d44f25 linear scan algorithm on identical 2,000 instances & 64 rays) ----
    let mut base_ldr_times = Vec::with_capacity(queries.len());
    let mut base_ldr_exact = 0usize;
    for &(exp_cid, exp_fid, _, ref cam) in &queries {
        let tp = Instant::now();
        let hit = baseline_8d44f25_linear_pick_floating(&out_ldr, cam, aspect, 0.5, 0.5);
        base_ldr_times.push(tp.elapsed().as_secs_f64() * 1000.0);
        if hit == Some((exp_cid, exp_fid)) {
            base_ldr_exact += 1;
        }
    }
    base_ldr_times.sort_by(f64::total_cmp);

    // Materialize world meshes for Baseline World-Mesh Linear Scan (matching old solve_assembly_with_mode)
    let t_mat = Instant::now();
    let mut out_world = AssemblyBuildOutput {
        components: out_ldr.components.clone(),
        collisions: Vec::new(),
        bom: Vec::new(),
        total_mass_grams: out_ldr.total_mass_grams,
        center_of_gravity_mm: out_ldr.center_of_gravity_mm,
        min_clearance_mm: None,
        solve_status: AssemblySolveStatus::FullyConstrained,
        total_remaining_dof: 0,
        dof_status: HashMap::new(),
        mate_diagnostics: Vec::new(),
        mate_residual_mm: 0.0,
        mate_angular_residual_deg: 0.0,
        compound_solid: None,
        exploded_compound_solid: None,
        component_parts: Vec::new(),
        in_context_resolved: Vec::new(),
        diagnostics: Vec::new(),
        missing_components: Vec::new(),
        material_warnings: Vec::new(),
        all_materials_verified: true,
        unverified_material_components: Vec::new(),
        verified_total_mass_grams: Some(out_ldr.total_mass_grams),
        verified_center_of_gravity_mm: Some(out_ldr.center_of_gravity_mm),
        elapsed_ms: 0.0,
    };
    ensure_component_world_meshes(&mut out_world);
    let world_mat_ms = t_mat.elapsed().as_secs_f64() * 1000.0;
    let rss_after_world = cache_stats().process_rss_bytes.unwrap_or(0);

    let mut base_world_times = Vec::with_capacity(queries.len());
    let mut base_world_exact = 0usize;
    for &(exp_cid, exp_fid, _, ref cam) in &queries {
        let tp = Instant::now();
        let hit = baseline_8d44f25_linear_pick_floating(&out_world, cam, aspect, 0.5, 0.5);
        base_world_times.push(tp.elapsed().as_secs_f64() * 1000.0);
        if hit == Some((exp_cid, exp_fid)) {
            base_world_exact += 1;
        }
    }
    base_world_times.sort_by(f64::total_cmp);

    let cand_p50 = percentile_ms(&cand_pick_times, 0.50);
    let cand_p95 = percentile_ms(&cand_pick_times, 0.95);
    let base_ldr_p50 = percentile_ms(&base_ldr_times, 0.50);
    let base_ldr_p95 = percentile_ms(&base_ldr_times, 0.95);
    let base_world_p50 = percentile_ms(&base_world_times, 0.50);
    let base_world_p95 = percentile_ms(&base_world_times, 0.95);
    let speedup_vs_ldr = base_ldr_p95 / cand_p95.max(1e-6);
    let speedup_vs_world = base_world_p95 / cand_p95.max(1e-6);

    eprintln!(
        "\n==================== 2,000-INSTANCE REAL OCCT BENCHMARK (Baseline 8d44f25 vs. Candidate AssemblyBvh) ====================\n\
         Geometries (4 real OCCT B-Rep parts x 500 = 2,000 rendered instances, 19,500 faces, 650,000 triangles):\n\
           FlangeStep1um:       {} verts, {} tris, {} faces\n\
           ColletSleeve:        {} verts, {} tris, {} faces\n\
           PrecisionClampBlock: {} verts, {} tris, {} faces\n\
           SocketBoltM8:        {} verts, {} tris, {} faces\n\
         Total Faces: {} | Total Triangles: {} | Candidate BLAS count: {} | TLAS leaves: {} | TLAS nodes: {}\n\
         -----------------------------------------------------------------------------------------------------------------------\n\
         Baseline 8d44f25 (Pure-LDR Linear Scan):     exact={}/64 | p50={:.4} ms | p95={:.4} ms\n\
         Baseline 8d44f25 (World-Mesh Linear Scan):   materialize={:.2} ms | exact={}/64 | p50={:.4} ms | p95={:.4} ms | RSS={:.1} MiB (+{:.1} MiB)\n\
         Candidate AssemblyBvh (BLAS + f64 TLAS):     Cold-Build={:.3} ms | CacheHit={:.4} ms | TLAS-Refit={:.3} ms | TLAS-Rebuild={:.3} ms\n\
           Warm Pick (64/64 exact comp+face):         p50={:.4} ms ({:.1} us) | p95={:.4} ms ({:.1} us) | max_hit_err={:.4} um | RSS={:.1} MiB (+{:.1} MiB)\n\
           Warm Measure (32 pairs, <1 um err):        p50={:.6} ms | p95={:.6} ms\n\
         Speedup (p95): {:.1}x vs. Pure-LDR Linear | {:.1}x vs. World-Mesh Linear\n\
         Commercial CAD (SolidWorks / NX / CATIA / Creo): nicht gemessen\n\
         =======================================================================================================================\n",
        geoms[0].2.positions.len(),
        geoms[0].2.indices.len() / 3,
        geoms[0].2.faces.len(),
        geoms[1].2.positions.len(),
        geoms[1].2.indices.len() / 3,
        geoms[1].2.faces.len(),
        geoms[2].2.positions.len(),
        geoms[2].2.indices.len() / 3,
        geoms[2].2.faces.len(),
        geoms[3].2.positions.len(),
        geoms[3].2.indices.len() / 3,
        geoms[3].2.faces.len(),
        total_faces,
        total_tris,
        cold_stats.blas_count,
        cold_stats.tlas_leaf_count,
        cold_stats.tlas_node_count,
        base_ldr_exact,
        base_ldr_p50,
        base_ldr_p95,
        world_mat_ms,
        base_world_exact,
        base_world_p50,
        base_world_p95,
        rss_after_world as f64 / (1024.0 * 1024.0),
        rss_after_world.saturating_sub(rss_start) as f64 / (1024.0 * 1024.0),
        cold_stats.last_sync_ms,
        hit_stats.last_sync_ms,
        refit_stats.last_sync_ms,
        vis_rebuild_stats.last_sync_ms,
        cand_p50,
        cand_p50 * 1000.0,
        cand_p95,
        cand_p95 * 1000.0,
        max_hit_err_um,
        rss_after_bvh as f64 / (1024.0 * 1024.0),
        rss_after_bvh.saturating_sub(rss_start) as f64 / (1024.0 * 1024.0),
        percentile_ms(&cand_measure_times, 0.50),
        percentile_ms(&cand_measure_times, 0.95),
        speedup_vs_ldr,
        speedup_vs_world,
    );

    assert_eq!(
        base_ldr_exact, 64,
        "baseline LDR must hit 64/64 verified targets"
    );
    assert_eq!(
        base_world_exact, 64,
        "baseline world-mesh must hit 64/64 verified targets"
    );
    assert!(
        cand_p95 < 5.0,
        "Candidate 2,000-instance warm pick p95 must be < 5.0 ms, got {cand_p95:.4} ms"
    );
    assert!(
        speedup_vs_world > 10.0 && speedup_vs_ldr > 10.0,
        "Candidate AssemblyBvh must deliver > 10x p95 speedup over 2k linear scan (got {speedup_vs_ldr:.1}x / {speedup_vs_world:.1}x)"
    );

    // Quick sanity check on legacy Vec3 pick_assembly_face_ray entrypoint as well
    let (ray_o_0, ray_d_0) = queries[0]
        .3
        .floating_origin_frame(aspect)
        .screen_ray_rel(0.5, 0.5);
    let legacy_hit = pick_assembly_face_ray(&out_ldr, ray_o_0, ray_d_0);
    assert!(legacy_hit.is_some());

    // TRUE END-TO-END UI PICKING PATH BENCHMARK (2,000 real OCCT instances, 64/64 verified rays):
    // Compare Vorher (Baseline 3743a17: O(N) full-scan `bvh.sync` + `raycast_camera_f64` every pick)
    // vs. Nachher (O(1) versioned `ws.pick_assembly_face_at` = `sync_assembly_bvh` + `raycast_camera_f64`)!
    let mut bvh_full_scan = AssemblyBvh::new();
    let _ = bvh_full_scan.sync(&out_ldr, &HashSet::new(), 1);
    let empty_hidden = HashSet::new();
    let mut vorher_e2e_times_ms = Vec::with_capacity(queries.len());
    let mut vorher_sync_times_ms = Vec::with_capacity(queries.len());
    for &(exp_cid, exp_fid, _, ref cam) in &queries {
        let ts = Instant::now();
        let st = bvh_full_scan.sync(&out_ldr, &empty_hidden, 1);
        let hit = bvh_full_scan
            .raycast_camera_f64(cam, 0.5, 0.5, aspect)
            .unwrap_or_else(|| panic!("Vorher E2E pick missed comp #{exp_cid}"));
        vorher_e2e_times_ms.push(ts.elapsed().as_secs_f64() * 1000.0);
        vorher_sync_times_ms.push(st.last_sync_ms);
        assert_eq!(st.last_build_kind, AssemblyBvhBuildKind::CacheHit);
        assert_eq!(hit.comp_id, exp_cid);
        assert_eq!(hit.face_id, exp_fid);
    }
    vorher_e2e_times_ms.sort_by(f64::total_cmp);
    vorher_sync_times_ms.sort_by(f64::total_cmp);

    let mut ws = AssemblyWorkspaceState::default();
    ws.load_assembly(AssemblyDocument::empty("Bench2000EndToEnd"));
    ws.apply_solved_output(out_ldr);
    let e2e_cold = ws.sync_assembly_bvh().expect("e2e cold sync");
    assert_eq!(e2e_cold.tlas_leaf_count, 2000);
    let mut e2e_times_ms = Vec::with_capacity(queries.len());
    let mut e2e_sync_times_ms = Vec::with_capacity(queries.len());
    for &(exp_cid, exp_fid, exp_pt, ref cam) in &queries {
        ws.preview_camera = cam.clone();
        let ts = Instant::now();
        let hit = ws
            .pick_assembly_face_at(0.5, 0.5, aspect)
            .unwrap_or_else(|| panic!("E2E pick missed comp #{exp_cid}"));
        let dt_ms = ts.elapsed().as_secs_f64() * 1000.0;
        e2e_times_ms.push(dt_ms);
        e2e_sync_times_ms.push(ws.assembly_bvh().stats().last_sync_ms);
        assert_eq!(hit.comp_id, exp_cid);
        assert_eq!(hit.face_id, exp_fid);
        assert!(dist3_f64(hit.hit_point_mm_f64, exp_pt) * 1000.0 < 1.0);
        assert_eq!(
            ws.assembly_bvh().stats().last_build_kind,
            AssemblyBvhBuildKind::CacheHit
        );
    }
    e2e_times_ms.sort_by(f64::total_cmp);
    e2e_sync_times_ms.sort_by(f64::total_cmp);

    // Measure incremental O(log N) hide & unhide on 2,000 components directly via `set_component_visibility`!
    let target_hide_cid = queries[0].0;
    let th0 = Instant::now();
    ws.set_component_visibility(target_hide_cid, false);
    let inc_hide_ms = ws.assembly_bvh().stats().last_sync_ms;
    let inc_hide_total_ms = th0.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(ws.assembly_bvh().stats().blas_built, 0);
    assert_eq!(ws.assembly_bvh().stats().tlas_leaf_count, 1999);
    ws.preview_camera = queries[0].3.clone();
    if let Some(after_hide) = ws.pick_assembly_face_at(0.5, 0.5, aspect) {
        assert_ne!(
            after_hide.comp_id, target_hide_cid,
            "hidden 2,000-instance component must never be picked"
        );
    }
    ws.set_component_visibility(target_hide_cid, true);
    let inc_show_ms = ws.assembly_bvh().stats().last_sync_ms;
    assert_eq!(ws.assembly_bvh().stats().blas_built, 0);
    assert_eq!(ws.assembly_bvh().stats().tlas_leaf_count, 2000);
    let after_show = ws
        .pick_assembly_face_at(0.5, 0.5, aspect)
        .expect("unhidden component must immediately pick again");
    assert_eq!(after_show.comp_id, target_hide_cid);
    assert_eq!(after_show.face_id, queries[0].1);

    let vorher_p50 = percentile_ms(&vorher_e2e_times_ms, 0.50);
    let vorher_p95 = percentile_ms(&vorher_e2e_times_ms, 0.95);
    let vorher_max = *vorher_e2e_times_ms.last().unwrap_or(&0.0);
    let vorher_sync_p50 = percentile_ms(&vorher_sync_times_ms, 0.50);
    let vorher_sync_p95 = percentile_ms(&vorher_sync_times_ms, 0.95);

    let e2e_p50 = percentile_ms(&e2e_times_ms, 0.50);
    let e2e_p95 = percentile_ms(&e2e_times_ms, 0.95);
    let e2e_max = *e2e_times_ms.last().unwrap_or(&0.0);
    let sync_p50 = percentile_ms(&e2e_sync_times_ms, 0.50);
    let sync_p95 = percentile_ms(&e2e_sync_times_ms, 0.95);
    let e2e_speedup_p50 = vorher_p50 / e2e_p50.max(1e-9);
    let e2e_speedup_p95 = vorher_p95 / e2e_p95.max(1e-9);

    eprintln!(
        "\n=== TRUE END-TO-END 2,000-COMPONENT UI PICK (sync_assembly_bvh + raycast_camera_f64, 64/64 exact) ===\n\
         Vorher (3743a17 O(N) sync+pick): p50={:.4} ms ({:.2} us) | p95={:.4} ms ({:.2} us) | max={:.4} ms ({:.2} us) | sync p50={:.4} ms / p95={:.4} ms\n\
         Nachher (O(1) versioned+pick):   p50={:.4} ms ({:.2} us) | p95={:.4} ms ({:.2} us) | max={:.4} ms ({:.2} us) | sync p50={:.5} ms ({:.3} us) / p95={:.5} ms ({:.3} us)\n\
         End-to-End Speedup:              {:.1}x (p50) | {:.1}x (p95)\n\
         Incremental 1/2000 Visibility:   BVH hide={:.4} ms ({:.2} us), unhide={:.4} ms ({:.2} us) (total incl. GPU batch={:.3} ms, 0 BLAS built)\n",
        vorher_p50,
        vorher_p50 * 1000.0,
        vorher_p95,
        vorher_p95 * 1000.0,
        vorher_max,
        vorher_max * 1000.0,
        vorher_sync_p50,
        vorher_sync_p95,
        e2e_p50,
        e2e_p50 * 1000.0,
        e2e_p95,
        e2e_p95 * 1000.0,
        e2e_max,
        e2e_max * 1000.0,
        sync_p50,
        sync_p50 * 1000.0,
        sync_p95,
        sync_p95 * 1000.0,
        e2e_speedup_p50,
        e2e_speedup_p95,
        inc_hide_ms,
        inc_hide_ms * 1000.0,
        inc_show_ms,
        inc_show_ms * 1000.0,
        inc_hide_total_ms,
    );

    assert!(
        e2e_p95 < 0.05,
        "Nachher true end-to-end 2,000-component sync+pick p95 must be < 0.05 ms (50 us), got {e2e_p95:.4} ms"
    );
    assert!(
        sync_p95 < 0.02,
        "Nachher O(1) CacheHit sync p95 must be < 0.02 ms (20 us), got {sync_p95:.5} ms"
    );
    assert!(
        e2e_speedup_p95 > 20.0,
        "Nachher must deliver > 20x end-to-end p95 speedup over 3743a17 O(N) sync+pick (got {e2e_speedup_p95:.1}x)"
    );
}

#[test]
fn assembly_bvh_v19_11_dynamic_hide_reparent_undo_redo_and_direct_mutation_contract() {
    let asym_part = make_asym_1um_step_part();
    let local_step_pt = [-3.25_f64, 10.001, 1.75];
    let local_base_pt = [2.75_f64, 10.000, -1.50];

    // 1. Reparenting into & out of a moved/rotated SubAssembly at BOTH 0 m and 250 m!
    for (scale_lbl, base_offset) in [
        ("0m", [0.0_f64, 0.0, 0.0]),
        ("250m", [250_000.0_f64, 250_000.0, -250_000.0]),
    ] {
        let mut asm = AssemblyDocument::empty(format!("Reparent_{scale_lbl}"));
        let child_local_t = [12.0_f64, 4.0, -3.0];
        let child_local_r = [0.0_f64, 0.0, 0.0];
        // Place part at child_local_t before reparent so after reparenting into moved/rotated
        // SubAssembly at (sub_t, sub_r) its world transform becomes exact M_sub * M_child.
        let part_id = asm.add_part_component(
            "MovableStep",
            "HB-REP-1",
            asym_part.clone(),
            child_local_t,
            child_local_r,
            true,
            [0.65, 0.72, 0.80],
        );
        let sub_t = [
            base_offset[0] + 50.0,
            base_offset[1] + 30.0,
            base_offset[2] - 15.0,
        ];
        let sub_r = [15.0_f64, 35.0, -20.0];
        let mut empty_sub = AssemblyDocument::empty("TargetSub");
        // Include one anchor plate well clear of the probe rays so the subassembly is non-empty before reparenting
        empty_sub.add_part_component(
            "SubBasePlate",
            "HB-SUB-BASE",
            make_plate_part(8.0, 8.0, 2.0),
            [0.0, -120.0, 0.0],
            [0.0; 3],
            true,
            [0.5, 0.5, 0.55],
        );
        let sub_id = asm.add_subassembly_component(
            "MovedRotatedSub",
            "SUB-MR",
            empty_sub,
            sub_t,
            sub_r,
            true,
            [0.7; 3],
        );

        let mut ws = AssemblyWorkspaceState::default();
        ws.solve_deflection_mm = 0.05;
        ws.load_assembly(asm);
        let _ = ws.resolve_and_sync();

        let m_child = mat4_from_pose_f64(child_local_t, child_local_r);
        let m_sub = mat4_from_pose_f64(sub_t, sub_r);
        let m_composed = hainbuch_core::assembly::mat4_mul_f64(m_sub, m_child);

        let orig_step_pt = mat4_transform_point_f64(&m_child, local_step_pt);
        let comp_step_pt = mat4_transform_point_f64(&m_composed, local_step_pt);
        let comp_base_pt = mat4_transform_point_f64(&m_composed, local_base_pt);

        // Before reparent: hits original root part, misses composed subassembly pose!
        ws.preview_camera =
            camera_looking_at(orig_step_pt, 0.12, 1.46, 35.0, ProjectionMode::Perspective);
        let pre_hit = ws
            .pick_assembly_face_at(0.5, 0.5, 1.5)
            .unwrap_or_else(|| panic!("[{scale_lbl}] pre-reparent hit missed"));
        assert_eq!(pre_hit.comp_id, part_id);
        assert_eq!(pre_hit.leaf_path, vec![part_id]);
        assert!(dist3_f64(pre_hit.hit_point_mm_f64, orig_step_pt) * 1000.0 < 1.0);

        ws.preview_camera =
            camera_looking_at(comp_step_pt, 0.25, 1.20, 35.0, ProjectionMode::Perspective);
        assert!(
            ws.pick_assembly_face_at(0.5, 0.5, 1.5).is_none(),
            "[{scale_lbl}] composed subassembly location must be empty before reparent"
        );

        // Reparent into moved/rotated SubAssembly -> IMMEDIATELY picks composed f64 world transform!
        let new_child_id = ws
            .reparent_component_into_subassembly(part_id, sub_id)
            .expect("reparent into subassembly");

        // Old location must now MISS (zero stale BVH hit!)
        ws.preview_camera =
            camera_looking_at(orig_step_pt, 0.12, 1.46, 35.0, ProjectionMode::Perspective);
        assert!(
            ws.pick_assembly_face_at(0.5, 0.5, 1.5).is_none(),
            "[{scale_lbl}] old root pose must immediately miss after reparent (zero stale hit!)"
        );

        // New composed world pose must hit BOTH 1 um step & base faces with < 1 um error!
        ws.preview_camera =
            camera_looking_at(comp_step_pt, 0.25, 1.20, 35.0, ProjectionMode::Perspective);
        let post_step = ws
            .pick_assembly_face_at(0.5, 0.5, 1.5)
            .unwrap_or_else(|| panic!("[{scale_lbl}] post-reparent step hit missed"));
        ws.preview_camera =
            camera_looking_at(comp_base_pt, 0.25, 1.20, 35.0, ProjectionMode::Perspective);
        let post_base = ws
            .pick_assembly_face_at(0.5, 0.5, 1.5)
            .unwrap_or_else(|| panic!("[{scale_lbl}] post-reparent base hit missed"));
        assert_eq!(post_step.comp_id, sub_id);
        assert_eq!(post_step.leaf_path, vec![sub_id, new_child_id]);
        assert_ne!(post_step.face_id, post_base.face_id);
        let err_step_um = dist3_f64(post_step.hit_point_mm_f64, comp_step_pt) * 1000.0;
        let err_base_um = dist3_f64(post_base.hit_point_mm_f64, comp_base_pt) * 1000.0;
        assert!(
            err_step_um < 1.0 && err_base_um < 1.0,
            "[{scale_lbl}] reparented composed f64 hit error step={err_step_um:.4} um, base={err_base_um:.4} um"
        );
        let n_world = [m_composed[1][0], m_composed[1][1], m_composed[1][2]];
        let diff = [
            post_step.hit_point_mm_f64[0] - post_base.hit_point_mm_f64[0],
            post_step.hit_point_mm_f64[1] - post_base.hit_point_mm_f64[1],
            post_step.hit_point_mm_f64[2] - post_base.hit_point_mm_f64[2],
        ];
        let step_n_um =
            (diff[0] * n_world[0] + diff[1] * n_world[1] + diff[2] * n_world[2]) * 1000.0;
        assert!(
            (step_n_um - 1.0).abs() < 0.05,
            "[{scale_lbl}] reparented normal step height = {step_n_um:.4} um (expected 1.000 um)"
        );

        // Reparent back out of SubAssembly -> immediately picks at root pose again!
        let restored_top_id = ws
            .reparent_component_out_of_subassembly(sub_id, new_child_id)
            .expect("reparent out of subassembly");
        ws.preview_camera =
            camera_looking_at(orig_step_pt, 0.12, 1.46, 35.0, ProjectionMode::Perspective);
        let out_hit = ws
            .pick_assembly_face_at(0.5, 0.5, 1.5)
            .unwrap_or_else(|| panic!("[{scale_lbl}] reparent-out hit missed"));
        assert_eq!(out_hit.comp_id, restored_top_id);
        assert!(dist3_f64(out_hit.hit_point_mm_f64, orig_step_pt) * 1000.0 < 1.0);
    }

    // 2. Full Undo / Redo chain across Dynamic Hide + Pose Move + Reparent + Exploded View at 250 m
    //    (verifying < 1 um f64 hit precision and zero stale hits after EVERY undo and redo step!)
    let offset = [250_000.0_f64, 0.0, 0.0];
    let mut asm = AssemblyDocument::empty("UndoRedo250m");
    let id_rear = asm.add_part_component(
        "RearStep250m",
        "HB-R250",
        asym_part.clone(),
        offset,
        [0.0; 3],
        true,
        [0.6, 0.7, 0.8],
    );
    let id_front = asm.add_part_component(
        "FrontCover250m",
        "HB-F250",
        make_plate_part(14.0, 12.0, 2.0),
        [offset[0], 32.0, offset[2]],
        [0.0; 3],
        true,
        [0.85, 0.3, 0.3],
    );
    let sub_t = [offset[0] + 60.0, 25.0, offset[2] - 20.0];
    let sub_r = [0.0_f64, 45.0, 0.0];
    let mut sub_doc = AssemblyDocument::empty("Sub250m");
    sub_doc.add_part_component(
        "SubCarrier",
        "HB-SC",
        make_plate_part(6.0, 6.0, 2.0),
        [0.0, -120.0, 0.0],
        [0.0; 3],
        true,
        [0.5; 3],
    );
    let id_sub =
        asm.add_subassembly_component("Sub250m", "SUB-250", sub_doc, sub_t, sub_r, true, [0.7; 3]);

    let mut ws = AssemblyWorkspaceState::default();
    ws.solve_deflection_mm = 0.05;
    ws.load_assembly(asm);
    let _ = ws.resolve_and_sync();

    let probe_x = offset[0] + local_step_pt[0];
    let probe_z = offset[2] + local_step_pt[2];
    let cam_stack = camera_looking_at(
        [probe_x, 10.001, probe_z],
        0.0,
        1.56,
        75.0,
        ProjectionMode::Orthographic,
    );

    // State 0: FrontCover visible -> hits FrontCover at Y = 34.0
    ws.preview_camera = cam_stack.clone();
    let h0 = ws
        .pick_assembly_face_at(0.5, 0.5, 1.5)
        .expect("state 0 hit");
    assert_eq!(h0.comp_id, id_front);
    assert!((h0.hit_point_mm_f64[1] - 34.0).abs() < 1e-3);

    // Step 1: Hide FrontCover -> IMMEDIATELY picks RearStep250m at Y = 10.001 (< 1 um)
    ws.set_component_visibility(id_front, false);
    let h1 = ws
        .pick_assembly_face_at(0.5, 0.5, 1.5)
        .expect("state 1 hit");
    assert_eq!(h1.comp_id, id_rear);
    assert!((h1.hit_point_mm_f64[1] - 10.001).abs() < 1e-3);

    // Step 2: Move RearStep250m up by +7.5 mm -> picks RearStep250m at Y = 17.501 (< 1 um)
    let moved_pose = [offset[0], 7.5, offset[2]];
    assert!(ws.set_component_pose(id_rear, moved_pose, [0.0; 3]));
    let h2 = ws
        .pick_assembly_face_at(0.5, 0.5, 1.5)
        .expect("state 2 hit");
    assert_eq!(h2.comp_id, id_rear);
    assert!((h2.hit_point_mm_f64[1] - 17.501).abs() < 1e-3);

    // Step 3: Reparent RearStep250m into rotated Sub250m -> old stack ray MISSES; composed pose HITS!
    let moved_local = [10.0_f64, 0.0, 0.0];
    assert!(ws.set_component_pose(id_rear, moved_local, [0.0; 3]));
    let rep_child = ws
        .reparent_component_into_subassembly(id_rear, id_sub)
        .expect("reparent in undo test");
    ws.preview_camera = cam_stack.clone();
    assert!(
        ws.pick_assembly_face_at(0.5, 0.5, 1.5).is_none(),
        "reparented rear part must vanish from original stack ray"
    );
    let m_rep = hainbuch_core::assembly::mat4_mul_f64(
        mat4_from_pose_f64(sub_t, sub_r),
        mat4_from_pose_f64(moved_local, [0.0; 3]),
    );
    let exp_rep_pt = mat4_transform_point_f64(&m_rep, local_step_pt);
    let cam_rep = camera_looking_at(exp_rep_pt, 0.12, 1.46, 35.0, ProjectionMode::Perspective);
    ws.preview_camera = cam_rep.clone();
    let h3 = ws
        .pick_assembly_face_at(0.5, 0.5, 1.5)
        .expect("state 3 reparent hit");
    assert_eq!(h3.comp_id, id_sub);
    assert_eq!(h3.leaf_path, vec![id_sub, rep_child]);
    assert!(dist3_f64(h3.hit_point_mm_f64, exp_rep_pt) * 1000.0 < 1.0);

    // Undo reparent + local-prep pose -> back to Step 2 (Y = 17.501 at 250 m, < 1 um error!)
    assert!(ws.undo());
    assert!(ws.undo());
    ws.preview_camera = cam_rep.clone();
    assert!(
        ws.pick_assembly_face_at(0.5, 0.5, 1.5).is_none(),
        "undone reparent must immediately clear subassembly child from BVH"
    );
    ws.preview_camera = cam_stack.clone();
    let hu2 = ws
        .pick_assembly_face_at(0.5, 0.5, 1.5)
        .expect("undo to step 2");
    assert_eq!(hu2.comp_id, id_rear);
    assert!((hu2.hit_point_mm_f64[1] - 17.501).abs() < 1e-3);

    // Undo pose move -> back to Step 1 (Y = 10.001 at 250 m, < 1 um error, FrontCover still hidden!)
    assert!(ws.undo());
    let hu1 = ws
        .pick_assembly_face_at(0.5, 0.5, 1.5)
        .expect("undo to step 1");
    assert_eq!(hu1.comp_id, id_rear);
    assert!((hu1.hit_point_mm_f64[1] - 10.001).abs() < 1e-3);

    // Undo hide -> back to State 0 (FrontCover visible again -> hits Y = 34.0, 0 BLAS rebuilds!)
    assert!(ws.undo());
    assert_eq!(ws.assembly_bvh().stats().blas_built, 0);
    let hu0 = ws
        .pick_assembly_face_at(0.5, 0.5, 1.5)
        .expect("undo to state 0");
    assert_eq!(hu0.comp_id, id_front);
    assert!((hu0.hit_point_mm_f64[1] - 34.0).abs() < 1e-3);

    // Redo all the way forward -> verifies Redo restores visibility, pose, and reparent cleanly!
    assert!(ws.redo()); // hide FrontCover
    let hr1 = ws.pick_assembly_face_at(0.5, 0.5, 1.5).expect("redo 1");
    assert_eq!(hr1.comp_id, id_rear);
    assert!((hr1.hit_point_mm_f64[1] - 10.001).abs() < 1e-3);

    assert!(ws.redo()); // move RearStep to Y=7.5
    let hr2 = ws.pick_assembly_face_at(0.5, 0.5, 1.5).expect("redo 2");
    assert_eq!(hr2.comp_id, id_rear);
    assert!((hr2.hit_point_mm_f64[1] - 17.501).abs() < 1e-3);

    assert!(ws.redo()); // local prep pose
    assert!(ws.redo()); // reparent into Sub250m
    ws.preview_camera = cam_rep;
    let hr3 = ws
        .pick_assembly_face_at(0.5, 0.5, 1.5)
        .expect("redo reparent");
    assert_eq!(hr3.comp_id, id_sub);
    assert!(dist3_f64(hr3.hit_point_mm_f64, exp_rep_pt) * 1000.0 < 1.0);

    // 3. Immutable-snapshot TNP update contract (`apply_solved_output` WITHOUT bumping `ws.revision`!)
    let orig_fid = hr3.face_id;
    let mut tnp_out = ws.assembly.solve_and_build(0.05);
    for comp in &mut tnp_out.components {
        if comp.id == id_sub {
            for leaf in &mut comp.leaf_instances {
                let mut mutated = (*leaf.local_mesh).clone();
                for fid in &mut mutated.vert_face_ids {
                    *fid = fid.saturating_add(250);
                }
                for fm in &mut mutated.faces {
                    fm.id = fm.id.saturating_add(250);
                }
                leaf.local_mesh = Arc::new(mutated);
            }
        }
    }
    let rev_before = ws.revision;
    ws.apply_solved_output(tnp_out);
    assert_eq!(ws.revision, rev_before);
    // Warm workspace sync detects new Arc + solved_generation immediately without needing `ws.revision` bump!
    let st_tnp = ws.sync_assembly_bvh().expect("tnp sync");
    assert_eq!(st_tnp.last_build_kind, AssemblyBvhBuildKind::FullRebuild);
    let hit_after_tnp = ws
        .pick_assembly_face_at(0.5, 0.5, 1.5)
        .expect("hit after TNP snapshot replacement");
    assert_eq!(hit_after_tnp.face_id, orig_fid + 250);

    // Explicit full-validation sync also re-binds the workspace token cleanly
    let st_full = ws
        .sync_assembly_bvh_full_validate()
        .expect("full validation sync");
    assert_eq!(st_full.last_build_kind, AssemblyBvhBuildKind::CacheHit);

    // Exploded view via workspace helper + undo restores cleanly
    ws.set_exploded_factor(1.2);
    assert!(ws.assembly.exploded_factor > 1.0);
    assert!(ws.undo());
    assert!(ws.assembly.exploded_factor.abs() < 1e-9);
}

#[test]
fn assembly_bvh_v19_12_immutable_snapshot_and_private_version_invariants() {
    // Verifies by construction that BOTH Baseline `ee82eff` sampling-guard loopholes are closed:
    //   1. `> 64` hidden-set equal-size swap (via private `hidden_components` + `set_hidden_components`
    //      AND via raw external `AssemblyBvh::sync` full O(N) validation).
    //   2. Middle-component transform / leaf / single-vertex / TNP mutation (impossible in-place on
    //      workspace-owned `Arc<AssemblyBuildOutput>`, caught immediately on `apply_solved_output_arc`
    //      async swap AND on raw external `AssemblyBvh::sync` even with identical Vec pointer/aggregates!).
    let plate_mesh = Arc::new(make_plate_part(14.0, 12.0, 2.0).rebuild(0.05).mesh);
    let asym_mesh = Arc::new(make_asym_1um_step_part().rebuild(0.05).mesh);

    let make_comp = |id: u32,
                     name: &str,
                     t: [f64; 3],
                     gkey: u64,
                     lm: &Arc<RenderMesh>,
                     h_y: f64|
     -> ComponentRenderData {
        let m = mat4_from_pose_f64(t, [0.0; 3]);
        ComponentRenderData {
            id,
            name: name.into(),
            part_number: format!("P-{id}"),
            color: [0.7; 3],
            translation_mm: t,
            rotation_deg: [0.0; 3],
            mass_grams: 10.0,
            volume_mm3: 336.0,
            interferes: false,
            leaf_id: format!("root/comp_{id}#0"),
            material_status: hainbuch_core::MaterialAssignmentStatus::NativeDocumentAuthoritative,
            verified_material: Some(hainbuch_core::MaterialKind::AlloySteel42CrMo4),
            verified_mass_grams: Some(10.0),
            source_drift_detected: false,
            geometry_key: gkey,
            local_mesh: Some(Arc::clone(lm)),
            leaf_instances: vec![AssemblyLeafRenderData {
                leaf_id: u64::from(id),
                component_path: vec![id],
                geometry_key: gkey,
                local_mesh: Arc::clone(lm),
                world_transform_f64: m,
                face_id_offset: 0,
                edge_id_offset: 0,
                mirrored: false,
                exploded_offset_mm: [0.0; 3],
                is_ldr: true,
                world_bbox_min_f64: [t[0] - 7.0, t[1], t[2] - 6.0],
                world_bbox_max_f64: [t[0] + 7.0, t[1] + h_y, t[2] + 6.0],
            }],
            mesh: RenderMesh::default(),
        }
    };

    let make_out = |comps: Vec<ComponentRenderData>| -> AssemblyBuildOutput {
        AssemblyBuildOutput {
            components: comps,
            collisions: Vec::new(),
            bom: Vec::new(),
            total_mass_grams: 670.0,
            center_of_gravity_mm: [0.0, 10.0, 0.0],
            min_clearance_mm: None,
            solve_status: AssemblySolveStatus::FullyConstrained,
            total_remaining_dof: 0,
            dof_status: HashMap::new(),
            mate_diagnostics: Vec::new(),
            mate_residual_mm: 0.0,
            mate_angular_residual_deg: 0.0,
            compound_solid: None,
            exploded_compound_solid: None,
            component_parts: Vec::new(),
            in_context_resolved: Vec::new(),
            diagnostics: Vec::new(),
            missing_components: Vec::new(),
            material_warnings: Vec::new(),
            all_materials_verified: true,
            unverified_material_components: Vec::new(),
            verified_total_mass_grams: Some(670.0),
            verified_center_of_gravity_mm: Some([0.0, 10.0, 0.0]),
            elapsed_ms: 1.0,
        }
    };

    // ===== 1. > 64 hidden-set equal-size swap at 250 m (workspace API + Undo/Redo + raw BVH::sync) =====
    let far = [250_000.0_f64, 0.0, 0.0];
    let mut comps_67 = Vec::with_capacity(67);
    for id in 1..=65u32 {
        comps_67.push(make_comp(
            id,
            &format!("Bg_{id}"),
            [far[0] + 500.0 + (id as f64) * 30.0, 0.0, 0.0],
            0xBEEF_0001,
            &plate_mesh,
            2.0,
        ));
    }
    let id_front = 66u32;
    let id_rear = 67u32;
    comps_67.push(make_comp(
        id_front,
        "FrontPlate250m",
        [far[0], 32.0, 0.0],
        0xBEEF_0001,
        &plate_mesh,
        2.0,
    ));
    comps_67.push(make_comp(
        id_rear,
        "RearStep250m",
        far,
        0xBEEF_0002,
        &asym_mesh,
        10.001,
    ));

    #[allow(clippy::arc_with_non_send_sync)]
    let out_67_arc = Arc::new(make_out(comps_67));
    let mut ws = AssemblyWorkspaceState::default();
    ws.load_assembly(AssemblyDocument::empty("V19_12_HiddenSwap65_250m"));
    ws.apply_solved_output_arc(Arc::clone(&out_67_arc));

    // Verify Arc immutability guarantee: while workspace + BVH hold references, Arc::get_mut is None!
    let mut held_arc = ws.assembly_out_arc().expect("arc snapshot");
    assert!(
        Arc::get_mut(&mut held_arc).is_none(),
        "published AssemblyBuildOutput Arc must be strictly immutable"
    );

    let hidden_a: HashSet<u32> = (1..=65u32).collect();
    ws.set_hidden_components(hidden_a.clone());
    assert_eq!(ws.hidden_components().len(), 65);
    assert!(ws.is_component_hidden(1));
    assert!(!ws.is_component_hidden(id_front));

    let probe_x = far[0] - 3.25;
    let probe_z = 1.75_f64;
    ws.preview_camera = camera_looking_at(
        [probe_x, 10.001, probe_z],
        0.0,
        1.56,
        75.0,
        ProjectionMode::Orthographic,
    );
    let h_before = ws
        .pick_assembly_face_at(0.5, 0.5, 1.5)
        .expect("before swap");
    assert_eq!(h_before.comp_id, id_front);
    assert!((h_before.hit_point_mm_f64[1] - 34.0).abs() < 1e-3);
    assert_eq!(
        ws.assembly_bvh().stats().last_build_kind,
        AssemblyBvhBuildKind::CacheHit
    );

    // Equal-size > 64 hidden swap: unhide #1, hide frontmost #66 (len stays 65!)
    let mut hidden_b = hidden_a.clone();
    assert!(hidden_b.remove(&1));
    assert!(hidden_b.insert(id_front));
    assert_eq!(hidden_b.len(), 65);
    let h_ver_before = ws.hidden_version();
    let epoch_before = ws.bvh_scene_epoch();
    ws.set_hidden_components(hidden_b.clone());
    assert_eq!(ws.hidden_components().len(), 65);
    assert!(ws.hidden_version() > h_ver_before);
    assert!(ws.bvh_scene_epoch() > epoch_before);
    assert_eq!(ws.assembly_bvh().stats().blas_built, 0);

    let h_after = ws.pick_assembly_face_at(0.5, 0.5, 1.5).expect("after swap");
    assert_eq!(
        h_after.comp_id, id_rear,
        "equal-size >64 hidden swap must NEVER return stale hit on hidden comp #66!"
    );
    assert!(!ws.is_component_hidden(h_after.comp_id));
    assert!(
        (h_after.hit_point_mm_f64[1] - 10.001).abs() < 1e-3,
        "250 m rear 1 um step hit must stay sub-micron accurate (got {:.6})",
        h_after.hit_point_mm_f64[1]
    );

    // Undo/Redo across batch >64 hidden swap + clear_hidden_components (0 BLAS rebuilds!)
    assert!(ws.undo());
    assert_eq!(ws.assembly_bvh().stats().blas_built, 0);
    assert_eq!(
        ws.pick_assembly_face_at(0.5, 0.5, 1.5)
            .expect("undo swap")
            .comp_id,
        id_front
    );
    assert!(ws.redo());
    assert_eq!(ws.assembly_bvh().stats().blas_built, 0);
    assert_eq!(
        ws.pick_assembly_face_at(0.5, 0.5, 1.5)
            .expect("redo swap")
            .comp_id,
        id_rear
    );
    ws.clear_hidden_components();
    assert!(ws.hidden_components().is_empty());
    assert_eq!(
        ws.pick_assembly_face_at(0.5, 0.5, 1.5)
            .expect("after clear")
            .comp_id,
        id_front
    );

    // Raw external AssemblyBvh::sync must ALSO catch > 64 equal-size hidden swap at IDENTICAL revision!
    let mut raw_bvh = AssemblyBvh::new();
    let _ = raw_bvh.sync(&out_67_arc, &hidden_a, 1);
    let raw_before = raw_bvh
        .raycast_camera_f64(&ws.preview_camera, 0.5, 0.5, 1.5)
        .expect("raw before");
    assert_eq!(raw_before.comp_id, id_front);
    let raw_st = raw_bvh.sync(&out_67_arc, &hidden_b, 1);
    assert_eq!(raw_st.last_build_kind, AssemblyBvhBuildKind::TlasRebuild);
    assert_eq!(raw_st.blas_built, 0);
    let raw_after = raw_bvh
        .raycast_camera_f64(&ws.preview_camera, 0.5, 0.5, 1.5)
        .expect("raw after");
    assert_eq!(
        raw_after.comp_id, id_rear,
        "raw AssemblyBvh::sync must NEVER return stale hit on >64 equal-size hidden swap"
    );

    // ===== 2. Middle-component transform/leaf/mesh mutation (Async Arc swap + Raw BVH::sync) =====
    let comps_3 = vec![
        make_comp(
            1,
            "First",
            [-150.0, 0.0, 0.0],
            0xBEEF_0001,
            &plate_mesh,
            2.0,
        ),
        make_comp(2, "Middle", [0.0, 10.0, 0.0], 0xBEEF_0001, &plate_mesh, 2.0),
        make_comp(3, "Last", [150.0, 0.0, 0.0], 0xBEEF_0001, &plate_mesh, 2.0),
    ];
    let mut raw_out = make_out(comps_3.clone());
    let mut ws2 = AssemblyWorkspaceState::default();
    ws2.load_assembly(AssemblyDocument::empty("V19_12_MiddleSwap"));
    ws2.apply_solved_output(make_out(comps_3));
    ws2.preview_camera = camera_looking_at(
        [0.0, 12.0, 0.0],
        0.0,
        1.56,
        55.0,
        ProjectionMode::Orthographic,
    );

    let w2_pre = ws2.pick_assembly_face_at(0.5, 0.5, 1.5).expect("w2 pre");
    assert_eq!(w2_pre.comp_id, 2);
    assert!((w2_pre.hit_point_mm_f64[1] - 12.0).abs() < 1e-3);
    let orig_mid_fid = w2_pre.face_id;

    // Publish an async-style Arc replacement with IDENTICAL len/aggregates/first/last and ONLY
    // middle component #2 shifted +500 mm in X, +25 mm in Y, and a single middle TNP face ID mutated
    // — WITHOUT bumping `ws2.revision`!
    let mut next_out = make_out(vec![
        make_comp(
            1,
            "First",
            [-150.0, 0.0, 0.0],
            0xBEEF_0001,
            &plate_mesh,
            2.0,
        ),
        make_comp(
            2,
            "Middle",
            [500.0, 35.0, 0.0],
            0xBEEF_0001,
            &plate_mesh,
            2.0,
        ),
        make_comp(3, "Last", [150.0, 0.0, 0.0], 0xBEEF_0001, &plate_mesh, 2.0),
    ]);
    let mut shifted_lm = (*plate_mesh).clone();
    for fid in &mut shifted_lm.vert_face_ids {
        *fid = fid.saturating_add(500);
    }
    for fm in &mut shifted_lm.faces {
        fm.id = fm.id.saturating_add(500);
    }
    let shifted_arc = Arc::new(shifted_lm);
    next_out.components[1].local_mesh = Some(Arc::clone(&shifted_arc));
    next_out.components[1].leaf_instances[0].local_mesh = shifted_arc;

    let rev_keep = ws2.revision;
    let sg_before = ws2.solved_generation();
    #[allow(clippy::arc_with_non_send_sync)]
    ws2.apply_solved_output_arc(Arc::new(next_out));
    assert_eq!(ws2.revision, rev_keep);
    assert!(ws2.solved_generation() > sg_before);

    // Pre-mutation coords MUST immediately miss (zero stale hit!)
    assert!(
        ws2.pick_assembly_face_at(0.5, 0.5, 1.5).is_none(),
        "old middle coords must immediately miss after immutable Arc replacement"
    );
    // Post-mutation coords MUST hit comp #2 at Y = 37.0 with shifted face ID!
    ws2.preview_camera = camera_looking_at(
        [500.0, 37.0, 0.0],
        0.0,
        1.56,
        55.0,
        ProjectionMode::Orthographic,
    );
    let w2_post = ws2.pick_assembly_face_at(0.5, 0.5, 1.5).expect("w2 post");
    assert_eq!(w2_post.comp_id, 2);
    assert!((w2_post.hit_point_mm_f64[1] - 37.0).abs() < 1e-3);
    assert_eq!(w2_post.face_id, orig_mid_fid + 500);

    // Clear solved output -> picking cleanly returns None
    ws2.clear_solved_output();
    assert!(!ws2.has_solved_output());
    assert!(ws2.pick_assembly_face_at(0.5, 0.5, 1.5).is_none());

    // Raw external AssemblyBvh::sync ALSO catches in-place middle component mutation with IDENTICAL
    // Vec pointer, len, mass/CoG/elapsed, first/last descriptors, and revision == 1!
    let mut raw_bvh2 = AssemblyBvh::new();
    let empty_h = HashSet::new();
    let _ = raw_bvh2.sync(&raw_out, &empty_h, 1);
    let cam_old_mid = camera_looking_at(
        [0.0, 12.0, 0.0],
        0.0,
        1.56,
        55.0,
        ProjectionMode::Orthographic,
    );
    let raw2_pre = raw_bvh2
        .raycast_camera_f64(&cam_old_mid, 0.5, 0.5, 1.5)
        .expect("raw2 pre");
    assert_eq!(raw2_pre.comp_id, 2);

    let ptr_before = raw_out.components.as_ptr() as usize;
    raw_out.components[1].translation_mm = [500.0, 35.0, 0.0];
    raw_out.components[1].leaf_instances[0].world_transform_f64 =
        mat4_from_pose_f64([500.0, 35.0, 0.0], [0.0; 3]);
    raw_out.components[1].leaf_instances[0].world_bbox_min_f64 = [493.0, 35.0, -6.0];
    raw_out.components[1].leaf_instances[0].world_bbox_max_f64 = [507.0, 37.0, 6.0];
    assert_eq!(raw_out.components.as_ptr() as usize, ptr_before);

    let st_raw_move = raw_bvh2.sync(&raw_out, &empty_h, 1);
    assert_ne!(st_raw_move.last_build_kind, AssemblyBvhBuildKind::CacheHit);
    assert!(
        raw_bvh2
            .raycast_camera_f64(&cam_old_mid, 0.5, 0.5, 1.5)
            .is_none(),
        "raw AssemblyBvh::sync must catch in-place middle transform mutation at same Vec ptr & rev"
    );

    // Raw AssemblyBvh::sync ALSO catches a single non-boundary vertex/face_id mutation inside a mesh!
    let mut single_mut = (*raw_out.components[1].leaf_instances[0].local_mesh).clone();
    let mid_v = single_mut.vert_face_ids.len() / 2 + 1;
    single_mut.vert_face_ids[mid_v] = single_mut.vert_face_ids[mid_v].saturating_add(777);
    raw_out.components[1].leaf_instances[0].local_mesh = Arc::new(single_mut);
    let st_raw_single = raw_bvh2.sync(&raw_out, &empty_h, 1);
    assert_eq!(
        st_raw_single.last_build_kind,
        AssemblyBvhBuildKind::FullRebuild,
        "full-mesh BlasKey must catch even a single interior vert_face_ids mutation (zero sampling!)"
    );
}
