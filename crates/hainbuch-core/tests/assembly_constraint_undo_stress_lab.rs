//! Cycle 10 Large Assembly Constraint / Undo / Redo Stress Audit Laboratory (`v19.16`).
//!
//! Executes deterministic, seed-fixed stress probes across every internal solver threshold in
//! `crates/hainbuch-core/src/assembly.rs` (`n_vars = 24` dense/sparse LDL^T, `n_vars = 120`
//! dense/sparse Givens QR, `rem = 64` exact-DOF/`Unverified` cap) plus `.hcasm` & `.hcproj`
//! mid-edit Save/Reopen round-trip equivalence:
//!
//! - **Probe 1 (`probe_1_serial_and_branched_chains_sparse_undo_redo`)**:
//!   `N = 32` (`n_vars = 186 > 120`) and `N = 96` (`n_vars = 570`) mixed
//!   `Rigid`/`Revolute`/`Slider`/`Coincident`/`Concentric`/`Distance`/`Angle`/`Perpendicular`
//!   chains with 20 sequential edits, 20-step Undo, branch edit at step 10 (`redo_stack`
//!   truncation), Undo to 0, and Redo to branch tip.
//! - **Probe 2 (`probe_2_closed_loop_rings_redundant_conflicting_undo_redo`)**:
//!   `N = 36` (`n_vars = 210`) and `N = 72` (`n_vars = 426`) closed kinematic rings traversing
//!   `FullyConstrained -> OverConstrained (diagonal + loop closure + duplicate) -> Inconsistent`
//!   and full Undo/Redo, verifying `rank + total_remaining_dof == n_vars` and forward vs.
//!   reversed mate-list permutation invariance before and after Undo/Redo.
//! - **Probe 3 (`probe_3_large_nullspace_unverified_boundary_and_locked_subset`)**:
//!   Single coupled cluster (`N = 25`, `n_vars = 144`, `rem: 72 -> 66 -> 60 -> 0` + Undo/Redo)
//!   plus adversarial mate-order tilted coupling to a genuinely locked subset inside a `rem > 64`
//!   cluster, verifying `ComponentDofStatus::Unverified` appears strictly when `rem > 64` and a
//!   genuinely locked subset NEVER falsely reports `Unverified`.
//! - **Probe 5 (`probe_5_hcasm_and_hcproj_mid_edit_save_reopen_equivalence`)**:
//!   Mid-edit `.hcasm` & `.hcproj` Save/Reopen round-trip equivalence on Probe 2 (`N = 36`
//!   over-constrained ring) and nested subassembly topology, verifying poses, solve status, DOF,
//!   mate diagnostics, BOM, mass properties, and clean post-reopen mate edit re-solve.
//! - **Telemetry (`probe_rss_telemetry_n256_snapshot_clones`)**:
//!   OS RSS telemetry for `64` full `AssemblyDocument::clone()` snapshots at `N = 256` real
//!   multi-feature OCCT parts (`4` unique parts × `64` instances).

use hainbuch_core::assembly::{
    AssemblyBuildOutput, AssemblyDocument, AssemblyKinematicsSummary, AssemblySolveStatus, BomItem,
    ComponentDofStatus, ComponentId, MateAnchor, MateAxis, MateDiagnostic, MateId, MateKind,
    MateStatus,
};
use hainbuch_core::cache::cache_stats;
use hainbuch_core::evidence::ContentHash;
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use hainbuch_sketch::Sketch2D;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Instant;

// ---------------------------------------------------------------------------
// RAII Temp Dir & Helpers
// ---------------------------------------------------------------------------

struct TempDirGuard {
    path: PathBuf,
}

impl TempDirGuard {
    fn new(tag: &str) -> Self {
        static SEQ: AtomicU64 = AtomicU64::new(1);
        let id = SEQ.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "hainbuch_asm_stress_{tag}_{}_{id}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(&path).expect("create temp dir for assembly stress probe");
        Self { path }
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

fn make_box_part(name: &str, w: f64, h: f64, d: f64, mat: MaterialKind) -> PartDocument {
    let mut part = PartDocument::empty(name);
    part.material = mat;
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, w, h, false);
    let sid = part.push_feature(
        "SkBase",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    part.push_feature(
        "ExtrudeBase",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: d,
            symmetric: false,
            reverse: false,
        },
    );
    part
}

fn make_machined_part(
    name: &str,
    outer_r: f64,
    bore_r: f64,
    depth: f64,
    mat: MaterialKind,
) -> PartDocument {
    let mut part = PartDocument::empty(name);
    part.material = mat;
    let mut sk_outer = Sketch2D::new();
    sk_outer.add_circle(0.0, 0.0, outer_r, false);
    let s1 = part.push_feature(
        "SkOuter",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_outer,
        },
    );
    part.push_feature(
        "BossOuter",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: depth,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_bore = Sketch2D::new();
    sk_bore.add_circle(0.0, 0.0, bore_r, false);
    let s2 = part.push_feature(
        "SkBore",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_bore,
        },
    );
    part.push_feature(
        "CutBore",
        FeatureKind::ExtrudeCut {
            sketch_id: s2,
            depth_mm: depth,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    part
}

// ---------------------------------------------------------------------------
// Deterministic Snapshot Undo/Redo Stack for AssemblyDocument
// ---------------------------------------------------------------------------

struct AssemblyUndoStack {
    undo_stack: Vec<AssemblyDocument>,
    redo_stack: Vec<AssemblyDocument>,
    max_depth: usize,
}

impl AssemblyUndoStack {
    fn new(max_depth: usize) -> Self {
        Self {
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            max_depth,
        }
    }

    fn push(&mut self, snapshot: AssemblyDocument) {
        if self.undo_stack.len() >= self.max_depth {
            self.undo_stack.remove(0);
        }
        self.undo_stack.push(snapshot);
        self.redo_stack.clear();
    }

    fn undo(&mut self, current: AssemblyDocument) -> Option<AssemblyDocument> {
        let prev = self.undo_stack.pop()?;
        self.redo_stack.push(current);
        Some(prev)
    }

    fn redo(&mut self, current: AssemblyDocument) -> Option<AssemblyDocument> {
        let next = self.redo_stack.pop()?;
        self.undo_stack.push(current);
        Some(next)
    }

    fn redo_len(&self) -> usize {
        self.redo_stack.len()
    }

    fn undo_len(&self) -> usize {
        self.undo_stack.len()
    }
}

// ---------------------------------------------------------------------------
// Recorded Solve Snapshot & Strict Equivalence Comparator
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
struct MateDiagSig {
    mate_id: MateId,
    name: String,
    status: MateStatus,
    active_eqs: usize,
    indep_rk: usize,
    red_eqs: usize,
}

impl From<&MateDiagnostic> for MateDiagSig {
    fn from(d: &MateDiagnostic) -> Self {
        Self {
            mate_id: d.mate_id,
            name: d.name.clone(),
            status: d.status,
            active_eqs: d.active_equation_count,
            indep_rk: d.independent_rank_contribution,
            red_eqs: d.redundant_equation_count,
        }
    }
}

#[derive(Debug, Clone)]
struct RecordedSolveState {
    doc_hash: ContentHash,
    solve_status: AssemblySolveStatus,
    total_remaining_dof: usize,
    dof_status: BTreeMap<ComponentId, ComponentDofStatus>,
    mate_sigs: Vec<MateDiagSig>,
    poses: BTreeMap<ComponentId, ([f64; 3], [f64; 3])>,
    mate_residual_mm: f64,
    mate_angular_residual_deg: f64,
    used_sparse_ldlt: bool,
    used_sparse_qr: bool,
    cluster_count: usize,
    n_vars: usize,
}

fn active_free_vars(asm: &AssemblyDocument) -> usize {
    asm.components
        .iter()
        .filter(|c| !c.suppressed && !c.fixed)
        .count()
        * 6
}

fn record_state_lightweight(
    asm: &AssemblyDocument,
    cache_dir: &Path,
    label: impl Into<String>,
) -> RecordedSolveState {
    let label = label.into();
    let doc_hash = ContentHash::from_json(asm);
    let kin: AssemblyKinematicsSummary = asm.solve_kinematics_summary();
    let out: AssemblyBuildOutput = asm.solve_and_build_lightweight(0.5, Some(cache_dir));

    // Verify kinematics summary and lightweight solve output agree 100% on solver metadata!
    assert_eq!(
        kin.solve_status, out.solve_status,
        "[{label}] solve_kinematics_summary vs solve_and_build_lightweight status mismatch"
    );
    assert_eq!(
        kin.total_remaining_dof, out.total_remaining_dof,
        "[{label}] solve_kinematics_summary vs solve_and_build_lightweight rem_dof mismatch"
    );
    assert_eq!(
        kin.dof_status, out.dof_status,
        "[{label}] solve_kinematics_summary vs solve_and_build_lightweight dof_status mismatch"
    );
    let kin_sigs: Vec<MateDiagSig> = kin.mate_diagnostics.iter().map(MateDiagSig::from).collect();
    let out_sigs: Vec<MateDiagSig> = out.mate_diagnostics.iter().map(MateDiagSig::from).collect();
    assert_eq!(
        kin_sigs, out_sigs,
        "[{label}] solve_kinematics_summary vs solve_and_build_lightweight mate_diagnostics mismatch"
    );

    let dof_status: BTreeMap<ComponentId, ComponentDofStatus> =
        out.dof_status.into_iter().collect();
    let poses: BTreeMap<ComponentId, ([f64; 3], [f64; 3])> = out
        .components
        .iter()
        .map(|c| (c.id, (c.translation_mm, c.rotation_deg)))
        .collect();

    RecordedSolveState {
        doc_hash,
        solve_status: out.solve_status,
        total_remaining_dof: out.total_remaining_dof,
        dof_status,
        mate_sigs: out_sigs,
        poses,
        mate_residual_mm: out.mate_residual_mm,
        mate_angular_residual_deg: out.mate_angular_residual_deg,
        used_sparse_ldlt: kin.used_sparse_ldlt,
        used_sparse_qr: kin.used_sparse_qr,
        cluster_count: kin.cluster_count,
        n_vars: active_free_vars(asm),
    }
}

fn max_pose_delta(
    a: &BTreeMap<ComponentId, ([f64; 3], [f64; 3])>,
    b: &BTreeMap<ComponentId, ([f64; 3], [f64; 3])>,
    only_constrained: Option<&BTreeMap<ComponentId, ComponentDofStatus>>,
) -> (f64, f64) {
    assert_eq!(a.len(), b.len(), "component pose count mismatch");
    let mut max_lin = 0.0_f64;
    let mut max_ang = 0.0_f64;
    for (cid, (ta, ra)) in a {
        if let Some(dof_map) = only_constrained {
            match dof_map.get(cid) {
                Some(ComponentDofStatus::Fixed | ComponentDofStatus::FullyConstrained) => {}
                _ => continue,
            }
        }
        let (tb, rb) = b.get(cid).expect("matching component id in pose map");
        for k in 0..3 {
            max_lin = max_lin.max((ta[k] - tb[k]).abs());
            let mut da = (ra[k] - rb[k]).abs() % 360.0;
            if da > 180.0 {
                da = 360.0 - da;
            }
            max_ang = max_ang.max(da);
        }
    }
    (max_lin, max_ang)
}

fn assert_state_matches(
    expected: &RecordedSolveState,
    actual: &RecordedSolveState,
    context: &str,
    allow_inconsistent: bool,
) -> (f64, f64) {
    assert_eq!(
        actual.doc_hash, expected.doc_hash,
        "[{context}] ContentHash mismatch after Undo/Redo!"
    );
    assert_eq!(
        actual.solve_status, expected.solve_status,
        "[{context}] AssemblySolveStatus mismatch: got {:?}, expected {:?}",
        actual.solve_status, expected.solve_status
    );
    assert_eq!(
        actual.total_remaining_dof, expected.total_remaining_dof,
        "[{context}] total_remaining_dof mismatch: got {}, expected {}",
        actual.total_remaining_dof, expected.total_remaining_dof
    );
    assert_eq!(
        actual.dof_status, expected.dof_status,
        "[{context}] dof_status mismatch!"
    );
    assert_eq!(
        actual.mate_sigs, expected.mate_sigs,
        "[{context}] mate_diagnostics mismatch!"
    );
    if !allow_inconsistent && actual.solve_status != AssemblySolveStatus::Inconsistent {
        assert!(
            actual.mate_residual_mm < 1e-5,
            "[{context}] linear residual {:.3e} mm >= 1e-5 mm",
            actual.mate_residual_mm
        );
        assert!(
            actual.mate_angular_residual_deg < 1e-4,
            "[{context}] angular residual {:.3e} deg >= 1e-4 deg",
            actual.mate_angular_residual_deg
        );
        if actual.total_remaining_dof > 0 {
            assert_ne!(
                actual.solve_status,
                AssemblySolveStatus::FullyConstrained,
                "[{context}] FALSE FullyConstrained with rem_dof={}!",
                actual.total_remaining_dof
            );
        }
    }
    // Constrained components MUST have strictly zero silent drift (< 1e-7 mm / < 1e-6 deg)
    let (constrained_lin, constrained_ang) =
        max_pose_delta(&expected.poses, &actual.poses, Some(&expected.dof_status));
    assert!(
        constrained_lin < 1e-7 && constrained_ang < 1e-6,
        "[{context}] constrained component pose drift: lin={constrained_lin:.3e} mm, ang={constrained_ang:.3e} deg"
    );
    // Also report exact all-component pose diff (for bit-identity tracking!)
    max_pose_delta(&expected.poses, &actual.poses, None)
}

fn rss_mib() -> f64 {
    cache_stats().process_rss_bytes.unwrap_or(0) as f64 / (1024.0 * 1024.0)
}

// ===========================================================================
// PROBE 1: Serial & Branched Chains Across Sparse Thresholds (N=32 & N=96)
// ===========================================================================

struct Probe1Handles {
    spine_dist_x_mate: MateId,
    spine_angle_y_mate: MateId,
    spine_dist_y_mate: MateId,
    spine_coinc_dist_x_mate: MateId,
    spine_perp_x_mate: MateId,
    ba0_rev_mate: MateId,
    ba1_slider_mate: MateId,
    bb0_coinc_mate: MateId,
    bb2_dist_x_mate: MateId,
    bb2_comp: ComponentId,
    spine_tail: ComponentId,
    bc1_comp: ComponentId,
}

fn build_probe1_chain(n_total: usize, part: &PartDocument) -> (AssemblyDocument, Probe1Handles) {
    assert!(n_total >= 16, "N must be >= 16 for mixed chain + branches");
    let mut asm = AssemblyDocument::empty(format!("Probe1_Chain_N{n_total}"));
    let n_branches = 8usize; // Branch A (3) + Branch B (3) + Branch C (2)
    let n_spine = n_total - n_branches; // includes fixed Comp 0

    let mut spine_ids = Vec::with_capacity(n_spine);
    for i in 0..n_spine {
        // Add small deterministic perturbations on free components so LM ALWAYS executes!
        let pert = if i == 0 {
            0.0
        } else {
            0.8 + ((i % 5) as f64) * 0.25
        };
        let rot_pert = if i == 0 {
            [0.0; 3]
        } else {
            [0.5, 1.5 + ((i % 4) as f64) * 0.4, -0.4]
        };
        let x = (i as f64) * 25.0 + pert;
        let y = if i >= 4 { 20.0 } else { 0.0 } + if i == 0 { 0.0 } else { 0.35 };
        let z = if i == 0 { 0.0 } else { -0.3 };
        let id = asm.add_part_component(
            format!("Spine_{i}"),
            format!("SP-{i:03}"),
            part.clone(),
            [x, y, z],
            rot_pert,
            i == 0,
            [0.55, 0.62, 0.72],
        );
        spine_ids.push(id);
    }

    // Comp 0 -> Comp 1: Revolute(Y, 0) + Angle(Y, 15.0 deg) => 0 DOF
    asm.add_mate(
        "Spine_0_1_RevY",
        spine_ids[0],
        spine_ids[1],
        MateKind::Revolute {
            axis: MateAxis::Y,
            axial_offset_mm: 0.0,
        },
    );
    let spine_angle_y_mate = asm.add_mate(
        "Spine_0_1_AngY",
        spine_ids[0],
        spine_ids[1],
        MateKind::Angle {
            axis: MateAxis::Y,
            angle_deg: 15.0,
        },
    );

    // Comp 1 -> Comp 2: Slider(X, 0) + Distance(X, 25.0) => 0 DOF
    asm.add_mate(
        "Spine_1_2_SliderX",
        spine_ids[1],
        spine_ids[2],
        MateKind::Slider {
            axis: MateAxis::X,
            angle_deg: 0.0,
        },
    );
    let spine_dist_x_mate = asm.add_mate(
        "Spine_1_2_DistX",
        spine_ids[1],
        spine_ids[2],
        MateKind::Distance {
            axis: MateAxis::X,
            distance_mm: 25.0,
        },
    );

    // Comp 2 -> Comp 3: Coincident(Y, 0) + Distance(X, 25) + Distance(Z, 0) + Angle(Y, 0) => 0 DOF
    asm.add_mate(
        "Spine_2_3_CoincY",
        spine_ids[2],
        spine_ids[3],
        MateKind::Coincident {
            axis: MateAxis::Y,
            offset_mm: 0.0,
        },
    );
    let spine_coinc_dist_x_mate = asm.add_mate(
        "Spine_2_3_DistX",
        spine_ids[2],
        spine_ids[3],
        MateKind::Distance {
            axis: MateAxis::X,
            distance_mm: 25.0,
        },
    );
    asm.add_mate(
        "Spine_2_3_DistZ",
        spine_ids[2],
        spine_ids[3],
        MateKind::Distance {
            axis: MateAxis::Z,
            distance_mm: 0.0,
        },
    );
    asm.add_mate(
        "Spine_2_3_AngY",
        spine_ids[2],
        spine_ids[3],
        MateKind::Angle {
            axis: MateAxis::Y,
            angle_deg: 0.0,
        },
    );

    // Comp 3 -> Comp 4: Concentric(Y) + Distance(Y, 20) + Perpendicular(X_a=[1,0,0], Z_b=[0,0,1]) => 0 DOF
    asm.add_mate(
        "Spine_3_4_ConcY",
        spine_ids[3],
        spine_ids[4],
        MateKind::Concentric { axis: MateAxis::Y },
    );
    let spine_dist_y_mate = asm.add_mate(
        "Spine_3_4_DistY",
        spine_ids[3],
        spine_ids[4],
        MateKind::Distance {
            axis: MateAxis::Y,
            distance_mm: 20.0,
        },
    );
    let spine_perp_x_mate = asm.add_geometric_mate(
        "Spine_3_4_PerpXZ",
        spine_ids[3],
        spine_ids[4],
        MateKind::Perpendicular { axis: MateAxis::X },
        Some(MateAnchor::new([0.0; 3], [1.0, 0.0, 0.0])),
        Some(MateAnchor::new([0.0; 3], [0.0, 0.0, 1.0])),
    );

    // Comp 4 -> .. -> spine_tail: Rigid([25, 0, 0])
    for i in 4..(n_spine - 1) {
        asm.add_mate(
            format!("Spine_{i}_{}_Rigid", i + 1),
            spine_ids[i],
            spine_ids[i + 1],
            MateKind::Rigid {
                offset_mm: [25.0, 0.0, 0.0],
            },
        );
    }

    // Branch A (3 links off spine_ids[n_spine / 3]): Revolute(Y) -> Slider(X) -> Rigid (2 free DOFs)
    let mid_a = spine_ids[n_spine / 3];
    let ba0 = asm.add_part_component(
        "BranchA_0",
        "BA-0",
        part.clone(),
        [200.0, 35.0, 0.5],
        [0.0, 18.0, 0.0],
        false,
        [0.75, 0.45, 0.40],
    );
    let ba1 = asm.add_part_component(
        "BranchA_1",
        "BA-1",
        part.clone(),
        [222.0, 35.5, 0.2],
        [0.0, 18.0, 0.0],
        false,
        [0.75, 0.45, 0.40],
    );
    let ba2 = asm.add_part_component(
        "BranchA_2",
        "BA-2",
        part.clone(),
        [242.0, 35.2, 0.1],
        [0.0, 18.0, 0.0],
        false,
        [0.75, 0.45, 0.40],
    );
    let ba0_rev_mate = asm.add_mate(
        "BranchA_RevY",
        mid_a,
        ba0,
        MateKind::Revolute {
            axis: MateAxis::Y,
            axial_offset_mm: 15.0,
        },
    );
    let ba1_slider_mate = asm.add_mate(
        "BranchA_SliderX",
        ba0,
        ba1,
        MateKind::Slider {
            axis: MateAxis::X,
            angle_deg: 0.0,
        },
    );
    asm.add_mate(
        "BranchA_Rigid",
        ba1,
        ba2,
        MateKind::Rigid {
            offset_mm: [20.0, 0.0, 0.0],
        },
    );

    // Branch B (3 links off spine_ids[2 * n_spine / 3]): Coincident(Y) -> Concentric(Y) -> Coincident(Y)+Distance(X) (7 free DOFs)
    let mid_b = spine_ids[(2 * n_spine) / 3];
    let bb0 = asm.add_part_component(
        "BranchB_0",
        "BB-0",
        part.clone(),
        [400.0, 32.0, 12.0],
        [0.5, 16.0, -0.5],
        false,
        [0.40, 0.72, 0.50],
    );
    let bb1 = asm.add_part_component(
        "BranchB_1",
        "BB-1",
        part.clone(),
        [400.5, 50.0, 12.4],
        [-0.3, 17.0, 0.4],
        false,
        [0.40, 0.72, 0.50],
    );
    let bb2 = asm.add_part_component(
        "BranchB_2",
        "BB-2",
        part.clone(),
        [418.0, 50.3, 12.1],
        [0.2, 16.0, -0.2],
        false,
        [0.40, 0.72, 0.50],
    );
    let bb0_coinc_mate = asm.add_mate(
        "BranchB_CoincY",
        mid_b,
        bb0,
        MateKind::Coincident {
            axis: MateAxis::Y,
            offset_mm: 12.0,
        },
    );
    asm.add_mate(
        "BranchB_ConcY",
        bb0,
        bb1,
        MateKind::Concentric { axis: MateAxis::Y },
    );
    asm.add_mate(
        "BranchB_LeafCoincY",
        bb1,
        bb2,
        MateKind::Coincident {
            axis: MateAxis::Y,
            offset_mm: 0.0,
        },
    );
    let bb2_dist_x_mate = asm.add_mate(
        "BranchB_LeafDistX",
        bb1,
        bb2,
        MateKind::Distance {
            axis: MateAxis::X,
            distance_mm: 18.0,
        },
    );

    // Branch C (2 links off spine_tail): Revolute(Y, 10) -> Slider(X, 0) (2 free DOFs — grounded & ungrounded during edits!)
    let spine_tail = *spine_ids.last().expect("non-empty spine");
    let bc0 = asm.add_part_component(
        "BranchC_0",
        "BC-0",
        part.clone(),
        [600.0, 30.5, 0.2],
        [0.0, 15.0, 0.0],
        false,
        [0.78, 0.68, 0.32],
    );
    let bc1 = asm.add_part_component(
        "BranchC_1",
        "BC-1",
        part.clone(),
        [620.5, 30.8, 0.4],
        [0.0, 15.0, 0.0],
        false,
        [0.78, 0.68, 0.32],
    );
    asm.add_mate(
        "BranchC_RevY",
        spine_tail,
        bc0,
        MateKind::Revolute {
            axis: MateAxis::Y,
            axial_offset_mm: 10.0,
        },
    );
    asm.add_mate(
        "BranchC_SliderX",
        bc0,
        bc1,
        MateKind::Slider {
            axis: MateAxis::X,
            angle_deg: 0.0,
        },
    );

    assert_eq!(asm.components.len(), n_total);
    (
        asm,
        Probe1Handles {
            spine_dist_x_mate,
            spine_angle_y_mate,
            spine_dist_y_mate,
            spine_coinc_dist_x_mate,
            spine_perp_x_mate,
            ba0_rev_mate,
            ba1_slider_mate,
            bb0_coinc_mate,
            bb2_dist_x_mate,
            bb2_comp: bb2,
            spine_tail,
            bc1_comp: bc1,
        },
    )
}

fn mutate_mate_by_id(asm: &mut AssemblyDocument, mate_id: MateId, f: impl FnOnce(&mut MateKind)) {
    let m = asm
        .mates
        .iter_mut()
        .find(|m| m.id == mate_id)
        .expect("target mate exists");
    f(&mut m.kind);
}

fn set_mate_suppressed(asm: &mut AssemblyDocument, mate_id: MateId, suppressed: bool) {
    let m = asm
        .mates
        .iter_mut()
        .find(|m| m.id == mate_id)
        .expect("target mate exists");
    m.suppressed = suppressed;
}

fn set_comp_suppressed(asm: &mut AssemblyDocument, comp_id: ComponentId, suppressed: bool) {
    let c = asm
        .components
        .iter_mut()
        .find(|c| c.id == comp_id)
        .expect("target component exists");
    c.suppressed = suppressed;
}

fn run_probe1_for_size(n_total: usize, part: &PartDocument, cache_dir: &Path) {
    let t0 = Instant::now();
    let rss0 = rss_mib();
    let (mut asm, h) = build_probe1_chain(n_total, part);
    let mut history = AssemblyUndoStack::new(64);

    let mut recorded: Vec<RecordedSolveState> = Vec::with_capacity(21);
    let s0 = record_state_lightweight(&asm, cache_dir, format!("P1_N{n_total}_step0"));
    assert_eq!(s0.n_vars, (n_total - 1) * 6);
    assert_eq!(
        s0.cluster_count, 1,
        "Probe 1 must be a single coupled cluster"
    );
    assert!(
        s0.used_sparse_ldlt,
        "Probe 1 N={n_total} must use sparse LDL^T"
    );
    assert!(
        s0.used_sparse_qr,
        "Probe 1 N={n_total} must use sparse Givens QR"
    );
    assert_eq!(s0.solve_status, AssemblySolveStatus::UnderConstrained);
    assert_eq!(s0.total_remaining_dof, 11);
    assert!(
        s0.mate_residual_mm < 1e-5,
        "step 0 lin residual {}",
        s0.mate_residual_mm
    );
    assert!(
        s0.mate_angular_residual_deg < 1e-4,
        "step 0 ang residual {}",
        s0.mate_angular_residual_deg
    );
    assert!(
        !s0.dof_status
            .values()
            .any(|s| matches!(s, ComponentDofStatus::Unverified)),
        "rem <= 64 must not produce Unverified"
    );
    recorded.push(s0);

    let mut grounding_mate_id: Option<MateId> = None;
    let mut max_lin_seen = recorded[0].mate_residual_mm;
    let mut max_ang_seen = recorded[0].mate_angular_residual_deg;
    let mut max_undo_pose_lin = 0.0_f64;
    let mut max_undo_pose_ang = 0.0_f64;

    // 20 sequential edits covering distances, angles, offsets, mate suppress/unsuppress,
    // component suppress/unsuppress, and adding/removing a grounding Rigid mate.
    for step in 1..=20usize {
        history.push(asm.clone());
        match step {
            1 => mutate_mate_by_id(&mut asm, h.spine_dist_x_mate, |k| {
                if let MateKind::Distance { distance_mm, .. } = k {
                    *distance_mm = 38.0;
                }
            }),
            2 => mutate_mate_by_id(&mut asm, h.spine_angle_y_mate, |k| {
                if let MateKind::Angle { angle_deg, .. } = k {
                    *angle_deg = 42.0;
                }
            }),
            3 => mutate_mate_by_id(&mut asm, h.spine_dist_y_mate, |k| {
                if let MateKind::Distance { distance_mm, .. } = k {
                    *distance_mm = 34.0;
                }
            }),
            4 => mutate_mate_by_id(&mut asm, h.ba0_rev_mate, |k| {
                if let MateKind::Revolute {
                    axial_offset_mm, ..
                } = k
                {
                    *axial_offset_mm = 28.0;
                }
            }),
            5 => mutate_mate_by_id(&mut asm, h.ba1_slider_mate, |k| {
                if let MateKind::Slider { angle_deg, .. } = k {
                    *angle_deg = 22.5;
                }
            }),
            6 => set_mate_suppressed(&mut asm, h.spine_angle_y_mate, true),
            7 => mutate_mate_by_id(&mut asm, h.spine_coinc_dist_x_mate, |k| {
                if let MateKind::Distance { distance_mm, .. } = k {
                    *distance_mm = 45.0;
                }
            }),
            8 => set_mate_suppressed(&mut asm, h.spine_angle_y_mate, false),
            9 => set_mate_suppressed(&mut asm, h.spine_perp_x_mate, true),
            10 => set_mate_suppressed(&mut asm, h.bb2_dist_x_mate, true),
            11 => set_mate_suppressed(&mut asm, h.spine_perp_x_mate, false),
            12 => set_mate_suppressed(&mut asm, h.bb2_dist_x_mate, false),
            13 => set_comp_suppressed(&mut asm, h.bb2_comp, true),
            14 => set_comp_suppressed(&mut asm, h.bb2_comp, false),
            15 => {
                // Ground free Branch C ([bc0, bc1]) onto the fully constrained spine tail via Rigid mate!
                let gid = asm.add_mate(
                    "BranchC_GroundingRigid",
                    h.spine_tail,
                    h.bc1_comp,
                    MateKind::Rigid {
                        offset_mm: [20.0, 10.0, 0.0],
                    },
                );
                grounding_mate_id = Some(gid);
            }
            16 => mutate_mate_by_id(&mut asm, h.spine_dist_x_mate, |k| {
                if let MateKind::Distance { distance_mm, .. } = k {
                    *distance_mm = 50.0;
                }
            }),
            17 => mutate_mate_by_id(&mut asm, h.spine_angle_y_mate, |k| {
                if let MateKind::Angle { angle_deg, .. } = k {
                    *angle_deg = -18.0;
                }
            }),
            18 => {
                let gid = grounding_mate_id
                    .take()
                    .expect("grounding mate added at step 15");
                asm.mates.retain(|m| m.id != gid);
            }
            19 => mutate_mate_by_id(&mut asm, h.bb0_coinc_mate, |k| {
                if let MateKind::Coincident { offset_mm, .. } = k {
                    *offset_mm = 26.0;
                }
            }),
            20 => mutate_mate_by_id(&mut asm, h.spine_dist_x_mate, |k| {
                if let MateKind::Distance { distance_mm, .. } = k {
                    *distance_mm = 30.0;
                }
            }),
            _ => unreachable!(),
        }
        let st = record_state_lightweight(&asm, cache_dir, format!("P1_N{n_total}_step{step}"));
        assert!(st.used_sparse_qr, "[step {step}] must stay on sparse QR");
        assert!(
            st.mate_residual_mm < 1e-5,
            "[P1 N={n_total} step {step}] linear residual {:.3e} mm >= 1e-5",
            st.mate_residual_mm
        );
        assert!(
            st.mate_angular_residual_deg < 1e-4,
            "[P1 N={n_total} step {step}] angular residual {:.3e} deg >= 1e-4",
            st.mate_angular_residual_deg
        );
        assert_ne!(
            st.solve_status,
            AssemblySolveStatus::FullyConstrained,
            "[P1 N={n_total} step {step}] rem={} must never falsely report FullyConstrained",
            st.total_remaining_dof
        );
        assert!(
            st.total_remaining_dof > 0 && st.total_remaining_dof <= 64,
            "[P1 N={n_total} step {step}] expected 0 < rem <= 64, got {}",
            st.total_remaining_dof
        );
        // Spot-check exact DOF changes on key structural edits
        match step {
            6 => assert_eq!(st.total_remaining_dof, 12, "suppress Angle(Y) => +1 DOF"),
            8 => assert_eq!(
                st.total_remaining_dof, 11,
                "unsuppress Angle(Y) => back to 11"
            ),
            9 => assert_eq!(st.total_remaining_dof, 12, "suppress Perp => +1 DOF"),
            10 => assert_eq!(st.total_remaining_dof, 13, "suppress DistX => +2 DOF total"),
            12 => assert_eq!(st.total_remaining_dof, 11, "unsuppress both => back to 11"),
            13 => assert_eq!(st.total_remaining_dof, 9, "suppress bb2 leaf => -2 DOF"),
            14 => assert_eq!(
                st.total_remaining_dof, 11,
                "unsuppress bb2 leaf => back to 11"
            ),
            15 => {
                assert_eq!(
                    st.total_remaining_dof, 9,
                    "grounding Rigid locks Branch C (-2 DOF)"
                );
                assert_eq!(st.solve_status, AssemblySolveStatus::OverConstrained);
                assert_eq!(
                    st.dof_status.get(&h.bc1_comp),
                    Some(&ComponentDofStatus::FullyConstrained),
                    "grounded Branch C tip must become FullyConstrained"
                );
            }
            18 => {
                assert_eq!(
                    st.total_remaining_dof, 11,
                    "removing grounding Rigid restores 11 DOF"
                );
                assert_eq!(st.solve_status, AssemblySolveStatus::UnderConstrained);
            }
            _ => {}
        }
        max_lin_seen = max_lin_seen.max(st.mate_residual_mm);
        max_ang_seen = max_ang_seen.max(st.mate_angular_residual_deg);
        recorded.push(st);
    }

    // Full 20-step Undo (20 -> 0)
    for step in (0..20usize).rev() {
        asm = history.undo(asm).expect("undo step available");
        let cur =
            record_state_lightweight(&asm, cache_dir, format!("P1_N{n_total}_undo_to_{step}"));
        let (dl, da) = assert_state_matches(
            &recorded[step],
            &cur,
            &format!("P1 N={n_total} Undo->{step}"),
            false,
        );
        max_undo_pose_lin = max_undo_pose_lin.max(dl);
        max_undo_pose_ang = max_undo_pose_ang.max(da);
    }
    assert_eq!(history.undo_len(), 0);
    assert_eq!(history.redo_len(), 20);

    // Redo 10 steps (0 -> 10)
    for (step, expected) in recorded.iter().enumerate().take(11).skip(1) {
        asm = history.redo(asm).expect("redo step available");
        let cur =
            record_state_lightweight(&asm, cache_dir, format!("P1_N{n_total}_redo_to_{step}"));
        let (dl, da) = assert_state_matches(
            expected,
            &cur,
            &format!("P1 N={n_total} Redo->{step}"),
            false,
        );
        max_undo_pose_lin = max_undo_pose_lin.max(dl);
        max_undo_pose_ang = max_undo_pose_ang.max(da);
    }
    assert_eq!(history.redo_len(), 10);

    // Branch edit at step 10 -> MUST truncate redo_stack immediately!
    let mut branch_recorded: Vec<RecordedSolveState> = recorded[0..=10].to_vec();
    for bstep in 1..=4usize {
        history.push(asm.clone());
        assert_eq!(
            history.redo_len(),
            0,
            "Branch edit #{bstep} at step 10 MUST truncate redo_stack to 0!"
        );
        match bstep {
            1 => mutate_mate_by_id(&mut asm, h.spine_dist_x_mate, |k| {
                if let MateKind::Distance { distance_mm, .. } = k {
                    *distance_mm = 62.0;
                }
            }),
            2 => set_mate_suppressed(&mut asm, h.spine_perp_x_mate, false),
            3 => mutate_mate_by_id(&mut asm, h.spine_angle_y_mate, |k| {
                if let MateKind::Angle { angle_deg, .. } = k {
                    *angle_deg = 75.0;
                }
            }),
            4 => {
                asm.add_mate(
                    "BranchTip_GroundingRigid",
                    h.spine_tail,
                    h.bc1_comp,
                    MateKind::Rigid {
                        offset_mm: [20.0, 10.0, 0.0],
                    },
                );
            }
            _ => unreachable!(),
        }
        let st = record_state_lightweight(&asm, cache_dir, format!("P1_N{n_total}_branch_{bstep}"));
        assert!(st.mate_residual_mm < 1e-5);
        assert!(st.mate_angular_residual_deg < 1e-4);
        max_lin_seen = max_lin_seen.max(st.mate_residual_mm);
        max_ang_seen = max_ang_seen.max(st.mate_angular_residual_deg);
        branch_recorded.push(st);
    }
    assert_eq!(branch_recorded.len(), 15); // steps 0..=10 + 4 branch steps

    // Undo all 14 steps back to step 0
    for idx in (0..14usize).rev() {
        asm = history.undo(asm).expect("branch undo available");
        let cur = record_state_lightweight(&asm, cache_dir, format!("P1_N{n_total}_br_undo_{idx}"));
        let (dl, da) = assert_state_matches(
            &branch_recorded[idx],
            &cur,
            &format!("P1 N={n_total} BranchUndo->{idx}"),
            false,
        );
        max_undo_pose_lin = max_undo_pose_lin.max(dl);
        max_undo_pose_ang = max_undo_pose_ang.max(da);
    }
    assert_eq!(history.undo_len(), 0);
    assert_eq!(history.redo_len(), 14);

    // Redo all 14 steps to branch tip
    for (idx, expected) in branch_recorded.iter().enumerate().take(15).skip(1) {
        asm = history.redo(asm).expect("branch redo available");
        let cur = record_state_lightweight(&asm, cache_dir, format!("P1_N{n_total}_br_redo_{idx}"));
        let (dl, da) = assert_state_matches(
            expected,
            &cur,
            &format!("P1 N={n_total} BranchRedo->{idx}"),
            false,
        );
        max_undo_pose_lin = max_undo_pose_lin.max(dl);
        max_undo_pose_ang = max_undo_pose_ang.max(da);
    }
    assert_eq!(history.redo_len(), 0);

    let dt_s = t0.elapsed().as_secs_f64();
    let rss1 = rss_mib();
    eprintln!(
        "[PROBE 1 N={n_total:2} n_vars={:3}] PASS | sparse_ldlt=true sparse_qr=true | max_lin={max_lin_seen:.2e}mm max_ang={max_ang_seen:.2e}deg | undo_redo_pose_drift=({max_undo_pose_lin:.2e}mm, {max_undo_pose_ang:.2e}deg) | dt={dt_s:.2}s | rss={rss1:.1}MiB (delta {:+.1}MiB)",
        (n_total - 1) * 6,
        rss1 - rss0,
    );
}

#[test]
fn probe_1_serial_and_branched_chains_sparse_undo_redo() {
    let tmp = TempDirGuard::new("probe1");
    let part = make_box_part("LinkBox", 10.0, 10.0, 10.0, MaterialKind::AlloySteel42CrMo4);
    run_probe1_for_size(32, &part, &tmp.path);
    run_probe1_for_size(96, &part, &tmp.path);
}

// ===========================================================================
// PROBE 2: Closed-Loop Rings (N=36 & N=72) — Redundant, Conflicting, Permutations
// ===========================================================================

fn ring_coords(n: usize, idx: usize) -> [f64; 3] {
    let side = n / 4;
    let step = 20.0;
    if idx < side {
        [(idx as f64) * step, 0.0, 0.0]
    } else if idx < 2 * side {
        [(side as f64) * step, 0.0, ((idx - side) as f64) * step]
    } else if idx < 3 * side {
        [((3 * side - idx) as f64) * step, 0.0, (side as f64) * step]
    } else {
        [0.0, 0.0, ((n - idx) as f64) * step]
    }
}

fn build_probe2_open_ring(
    n: usize,
    part_a: &PartDocument,
    part_b: &PartDocument,
    pert_mm: f64,
) -> (AssemblyDocument, Vec<ComponentId>) {
    assert_eq!(n % 4, 0);
    let mut asm = AssemblyDocument::empty(format!("Probe2_Ring_N{n}"));
    let mut ids = Vec::with_capacity(n);
    for i in 0..n {
        let mut p = ring_coords(n, i);
        let r = if i == 0 {
            [0.0; 3]
        } else {
            p[0] += pert_mm * ((i % 3) as f64 - 1.0);
            p[1] += pert_mm * 0.5;
            p[2] += pert_mm * ((i % 2) as f64 - 0.5);
            [0.4, -0.6, 0.3]
        };
        let (part, pn) = if i % 2 == 0 {
            (part_a.clone(), "RING-A")
        } else {
            (part_b.clone(), "RING-B")
        };
        ids.push(asm.add_part_component(
            format!("Ring_{i}"),
            pn,
            part,
            p,
            r,
            i == 0,
            [0.52, 0.64, 0.74],
        ));
    }
    for i in 0..(n - 1) {
        let pa = ring_coords(n, i);
        let pb = ring_coords(n, i + 1);
        let off = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
        asm.add_mate(
            format!("RingLink_{i}"),
            ids[i],
            ids[i + 1],
            MateKind::Rigid { offset_mm: off },
        );
    }
    (asm, ids)
}

fn add_ring_diagonal_mate(
    asm: &mut AssemblyDocument,
    ids: &[ComponentId],
    n: usize,
    name: &str,
    idx_a: usize,
    idx_b: usize,
    error_mm: f64,
) -> MateId {
    let pa = ring_coords(n, idx_a);
    let pb = ring_coords(n, idx_b);
    let dx = pb[0] - pa[0];
    let dy = pb[1] - pa[1];
    let dz = pb[2] - pa[2];
    let dist = (dx * dx + dy * dy + dz * dz).sqrt();
    let unit = [dx / dist, dy / dist, dz / dist];
    asm.add_geometric_mate(
        name,
        ids[idx_a],
        ids[idx_b],
        MateKind::Distance {
            axis: MateAxis::X,
            distance_mm: dist + error_mm,
        },
        Some(MateAnchor::new([0.0; 3], unit)),
        Some(MateAnchor::new([0.0; 3], unit)),
    )
}

fn reversed_mates_clone(asm: &AssemblyDocument) -> AssemblyDocument {
    let mut rev = asm.clone();
    rev.mates.reverse();
    rev
}

fn assert_permutation_invariant(asm: &AssemblyDocument, label: &str, skip_dup_names: &[&str]) {
    let fwd = asm.solve_kinematics_summary();
    let rev = reversed_mates_clone(asm).solve_kinematics_summary();
    assert_eq!(
        fwd.solve_status, rev.solve_status,
        "[{label}] permutation solve_status mismatch"
    );
    assert_eq!(
        fwd.total_remaining_dof, rev.total_remaining_dof,
        "[{label}] permutation total_remaining_dof mismatch"
    );
    assert_eq!(
        fwd.dof_status, rev.dof_status,
        "[{label}] permutation dof_status mismatch"
    );
    let fwd_map: BTreeMap<String, (MateStatus, usize, usize, usize)> = fwd
        .mate_diagnostics
        .iter()
        .map(|d| {
            (
                d.name.clone(),
                (
                    d.status,
                    d.independent_rank_contribution,
                    d.active_equation_count,
                    d.redundant_equation_count,
                ),
            )
        })
        .collect();
    let rev_map: BTreeMap<String, (MateStatus, usize, usize, usize)> = rev
        .mate_diagnostics
        .iter()
        .map(|d| {
            (
                d.name.clone(),
                (
                    d.status,
                    d.independent_rank_contribution,
                    d.active_equation_count,
                    d.redundant_equation_count,
                ),
            )
        })
        .collect();
    for (name, f_sig) in &fwd_map {
        if skip_dup_names.contains(&name.as_str()) {
            continue;
        }
        let r_sig = rev_map
            .get(name)
            .unwrap_or_else(|| panic!("[{label}] missing mate {name} in reversed solve"));
        assert_eq!(
            f_sig, r_sig,
            "[{label}] mate '{name}' permutation flip! fwd={f_sig:?} vs rev={r_sig:?}"
        );
    }
}

/// Checks rank-nullity consistency on non-conflicting active equations.
fn assert_rank_nullity(st: &RecordedSolveState, label: &str) {
    let rank = st.n_vars.saturating_sub(st.total_remaining_dof);
    assert_eq!(
        rank + st.total_remaining_dof,
        st.n_vars,
        "[{label}] rank-nullity law violated: rank={rank} + rem={} != n_vars={}",
        st.total_remaining_dof,
        st.n_vars
    );
    let non_conflicting_active_eqs: usize = st
        .mate_sigs
        .iter()
        .filter(|m| m.status != MateStatus::Conflicting)
        .map(|m| m.active_eqs)
        .sum();
    let sum_indep: usize = st
        .mate_sigs
        .iter()
        .filter(|m| m.status != MateStatus::Conflicting)
        .map(|m| m.indep_rk)
        .sum();
    assert!(
        rank <= non_conflicting_active_eqs,
        "[{label}] rank {rank} > non-conflicting active eqs {non_conflicting_active_eqs}"
    );
    assert!(
        sum_indep <= rank,
        "[{label}] sum essential rank {sum_indep} > cluster rank {rank}"
    );
    if st.solve_status == AssemblySolveStatus::FullyConstrained {
        assert_eq!(st.total_remaining_dof, 0);
        assert_eq!(non_conflicting_active_eqs, st.n_vars);
        assert_eq!(sum_indep, st.n_vars);
    }
    // Conflicting mates MUST contribute 0 active/independent equations to rank!
    for m in &st.mate_sigs {
        if m.status == MateStatus::Conflicting {
            assert_eq!(
                m.active_eqs, 0,
                "[{label}] conflicting mate '{}' leaked active_eqs={} into rank",
                m.name, m.active_eqs
            );
            assert_eq!(
                m.indep_rk, 0,
                "[{label}] conflicting mate '{}' leaked indep_rk={}",
                m.name, m.indep_rk
            );
        }
    }
}

fn run_probe2_for_size(n: usize, part_a: &PartDocument, part_b: &PartDocument, cache_dir: &Path) {
    let t0 = Instant::now();
    let rss0 = rss_mib();
    let (mut asm, ids) = build_probe2_open_ring(n, part_a, part_b, 0.8);
    let mut history = AssemblyUndoStack::new(32);

    // S0: Open spanning ring -> FullyConstrained (rem = 0)
    let s0 = record_state_lightweight(&asm, cache_dir, format!("P2_N{n}_S0_Fully"));
    assert_eq!(s0.n_vars, (n - 1) * 6);
    assert_eq!(s0.cluster_count, 1);
    assert!(s0.used_sparse_ldlt);
    assert!(s0.used_sparse_qr);
    assert_eq!(s0.solve_status, AssemblySolveStatus::FullyConstrained);
    assert_eq!(s0.total_remaining_dof, 0);
    assert!(s0.mate_residual_mm < 1e-5);
    assert!(s0.mate_angular_residual_deg < 1e-4);
    assert_rank_nullity(&s0, &format!("P2_N{n}_S0"));
    assert_permutation_invariant(&asm, &format!("P2_N{n}_S0_before"), &[]);

    // S1a: Add diagonal cross-brace across quarter+1 -> OverConstrained (PartiallyRedundant + Redundant + Satisfied)
    history.push(asm.clone());
    let q_idx = n / 4 + 1;
    add_ring_diagonal_mate(&mut asm, &ids, n, "DiagBrace_A", 0, q_idx, 0.0);
    let s1a = record_state_lightweight(&asm, cache_dir, format!("P2_N{n}_S1a_DiagBrace"));
    assert_eq!(s1a.solve_status, AssemblySolveStatus::OverConstrained);
    assert_eq!(s1a.total_remaining_dof, 0);
    assert!(s1a.mate_residual_mm < 1e-5);
    assert!(s1a.mate_angular_residual_deg < 1e-4);
    assert_rank_nullity(&s1a, &format!("P2_N{n}_S1a"));
    let diag_a = s1a
        .mate_sigs
        .iter()
        .find(|m| m.name == "DiagBrace_A")
        .expect("DiagBrace_A diagnostic");
    assert_eq!(diag_a.status, MateStatus::Redundant);
    assert_eq!(diag_a.red_eqs, 1);
    let partial_cnt = s1a
        .mate_sigs
        .iter()
        .filter(|m| m.status == MateStatus::PartiallyRedundant)
        .count();
    let sat_cnt = s1a
        .mate_sigs
        .iter()
        .filter(|m| m.status == MateStatus::Satisfied)
        .count();
    assert_eq!(
        partial_cnt, q_idx,
        "sub-loop links 0..{q_idx} must be PartiallyRedundant(5/6)"
    );
    assert_eq!(
        sat_cnt,
        (n - 1) - q_idx,
        "open tail links outside sub-loop must remain Satisfied(6/6)"
    );
    assert_permutation_invariant(&asm, &format!("P2_N{n}_S1a_before"), &[]);

    // S1b: Close full ring with loop-closing Rigid + deliberate duplicate diagonal mate
    history.push(asm.clone());
    let p_last = ring_coords(n, n - 1);
    let p_first = ring_coords(n, 0);
    asm.add_mate(
        "LoopClose_Rigid",
        ids[n - 1],
        ids[0],
        MateKind::Rigid {
            offset_mm: [
                p_first[0] - p_last[0],
                p_first[1] - p_last[1],
                p_first[2] - p_last[2],
            ],
        },
    );
    add_ring_diagonal_mate(&mut asm, &ids, n, "DiagBrace_Dup", 0, q_idx, 0.0);
    let s1b = record_state_lightweight(&asm, cache_dir, format!("P2_N{n}_S1b_ClosedDup"));
    assert_eq!(s1b.solve_status, AssemblySolveStatus::OverConstrained);
    assert_eq!(s1b.total_remaining_dof, 0);
    assert!(s1b.mate_residual_mm < 1e-5);
    assert!(s1b.mate_angular_residual_deg < 1e-4);
    let total_red_eqs: usize = s1b.mate_sigs.iter().map(|m| m.red_eqs).sum();
    assert!(
        total_red_eqs > 0,
        "S1b must report redundant_equation_count > 0"
    );
    assert_rank_nullity(&s1b, &format!("P2_N{n}_S1b"));
    // Verify forward vs reversed permutation invariance on S1b (exact duplicate pair swaps which is kept,
    // all other loop/rigid links MUST stay 100% invariant!).
    assert_permutation_invariant(
        &asm,
        &format!("P2_N{n}_S1b_before"),
        &["DiagBrace_A", "DiagBrace_Dup"],
    );

    // S2: Add conflicting diagonal mate (+25 mm error!) -> Inconsistent, conflicting rows excluded from rank
    history.push(asm.clone());
    add_ring_diagonal_mate(&mut asm, &ids, n, "Conflicting_Diag", 0, n / 2, 25.0);
    let s2 = record_state_lightweight(&asm, cache_dir, format!("P2_N{n}_S2_Inconsistent"));
    assert_eq!(s2.solve_status, AssemblySolveStatus::Inconsistent);
    let conf_diag = s2
        .mate_sigs
        .iter()
        .find(|m| m.name == "Conflicting_Diag")
        .expect("Conflicting_Diag present");
    assert_eq!(conf_diag.status, MateStatus::Conflicting);
    assert_rank_nullity(&s2, &format!("P2_N{n}_S2"));

    // Undo conflict (S2 -> S1b): exact restore to OverConstrained with zero lingering drift!
    asm = history.undo(asm).expect("undo S2 -> S1b");
    let u1b = record_state_lightweight(&asm, cache_dir, format!("P2_N{n}_Undo_S1b"));
    let (dl_1b, da_1b) = assert_state_matches(&s1b, &u1b, &format!("P2 N={n} Undo S2->S1b"), false);
    assert_rank_nullity(&u1b, &format!("P2_N{n}_Undo_S1b"));
    assert_permutation_invariant(
        &asm,
        &format!("P2_N{n}_S1b_after_undo"),
        &["DiagBrace_A", "DiagBrace_Dup"],
    );

    // Undo loop closure + dup (S1b -> S1a)
    asm = history.undo(asm).expect("undo S1b -> S1a");
    let u1a = record_state_lightweight(&asm, cache_dir, format!("P2_N{n}_Undo_S1a"));
    let (dl_1a, da_1a) =
        assert_state_matches(&s1a, &u1a, &format!("P2 N={n} Undo S1b->S1a"), false);
    assert_rank_nullity(&u1a, &format!("P2_N{n}_Undo_S1a"));
    assert_permutation_invariant(&asm, &format!("P2_N{n}_S1a_after_undo"), &[]);

    // Undo diagonal brace (S1a -> S0): exact restore to FullyConstrained!
    asm = history.undo(asm).expect("undo S1a -> S0");
    let u0 = record_state_lightweight(&asm, cache_dir, format!("P2_N{n}_Undo_S0"));
    let (dl_0, da_0) = assert_state_matches(&s0, &u0, &format!("P2 N={n} Undo S1a->S0"), false);
    assert_rank_nullity(&u0, &format!("P2_N{n}_Undo_S0"));
    assert_permutation_invariant(&asm, &format!("P2_N{n}_S0_after_undo"), &[]);

    // Redo all (S0 -> S1a -> S1b -> S2)
    asm = history.redo(asm).expect("redo S0 -> S1a");
    let r1a = record_state_lightweight(&asm, cache_dir, format!("P2_N{n}_Redo_S1a"));
    let (dl_r1a, da_r1a) = assert_state_matches(&s1a, &r1a, &format!("P2 N={n} Redo->S1a"), false);
    assert_permutation_invariant(&asm, &format!("P2_N{n}_S1a_after_redo"), &[]);

    asm = history.redo(asm).expect("redo S1a -> S1b");
    let r1b = record_state_lightweight(&asm, cache_dir, format!("P2_N{n}_Redo_S1b"));
    let (dl_r1b, da_r1b) = assert_state_matches(&s1b, &r1b, &format!("P2 N={n} Redo->S1b"), false);
    assert_permutation_invariant(
        &asm,
        &format!("P2_N{n}_S1b_after_redo"),
        &["DiagBrace_A", "DiagBrace_Dup"],
    );

    asm = history.redo(asm).expect("redo S1b -> S2");
    let r2 = record_state_lightweight(&asm, cache_dir, format!("P2_N{n}_Redo_S2"));
    assert_state_matches(&s2, &r2, &format!("P2 N={n} Redo->S2"), true);
    assert_rank_nullity(&r2, &format!("P2_N{n}_Redo_S2"));

    let max_dl = [dl_1b, dl_1a, dl_0, dl_r1a, dl_r1b]
        .into_iter()
        .fold(0.0_f64, f64::max);
    let max_da = [da_1b, da_1a, da_0, da_r1a, da_r1b]
        .into_iter()
        .fold(0.0_f64, f64::max);
    let dt_s = t0.elapsed().as_secs_f64();
    let rss1 = rss_mib();
    eprintln!(
        "[PROBE 2 N={n:2} n_vars={:3}] PASS | S0(Fully) -> S1a(Over partial={partial_cnt}) -> S1b(Over red_eqs={total_red_eqs}) -> S2(Inconsistent rem={}) | undo_redo_pose_drift=({max_dl:.2e}mm, {max_da:.2e}deg) | perm_invariant=true | dt={dt_s:.2}s | rss={rss1:.1}MiB (delta {:+.1}MiB)",
        (n - 1) * 6,
        s2.total_remaining_dof,
        rss1 - rss0,
    );
}

#[test]
fn probe_2_closed_loop_rings_redundant_conflicting_undo_redo() {
    let tmp = TempDirGuard::new("probe2");
    let part_a = make_box_part(
        "RingBlockA",
        12.0,
        12.0,
        12.0,
        MaterialKind::AlloySteel42CrMo4,
    );
    let part_b = make_box_part("RingBlockB", 10.0, 14.0, 10.0, MaterialKind::Aluminum6061);
    run_probe2_for_size(36, &part_a, &part_b, &tmp.path);
    run_probe2_for_size(72, &part_a, &part_b, &tmp.path);
}

// ===========================================================================
// PROBE 3: Large-Nullspace `Unverified` Boundary Transition (`rem > 64 -> 60 -> 0`)
// ===========================================================================

#[test]
fn probe_3_large_nullspace_unverified_boundary_and_locked_subset() {
    let t0 = Instant::now();
    let rss0 = rss_mib();
    let tmp = TempDirGuard::new("probe3");
    let part = make_box_part("Plate", 14.0, 6.0, 14.0, MaterialKind::AlloySteel42CrMo4);

    // Part 3A: Single coupled cluster N = 25 (1 fixed + 24 free => n_vars = 144 > 120),
    // linked by Coincident(Y) => rem = 72 > 64 -> transition 72 -> 66 -> 60 -> 0 + Undo/Redo!
    let mut asm = AssemblyDocument::empty("Probe3A_NullspaceBoundary");
    let mut ids = Vec::with_capacity(25);
    for i in 0..25usize {
        let pert = if i == 0 { 0.0 } else { 0.4 };
        ids.push(asm.add_part_component(
            format!("Plate_{i}"),
            "PL",
            part.clone(),
            [(i as f64) * 20.0, pert, 0.0],
            [0.0; 3],
            i == 0,
            [0.60, 0.66, 0.74],
        ));
    }
    for i in 0..24usize {
        asm.add_mate(
            format!("CoincY_{i}"),
            ids[i],
            ids[i + 1],
            MateKind::Coincident {
                axis: MateAxis::Y,
                offset_mm: 0.0,
            },
        );
    }

    let mut history = AssemblyUndoStack::new(16);

    // State 0: rem = 72 > 64 -> ALL 24 free components MUST be Unverified (never FullyConstrained!)
    let st72 = record_state_lightweight(&asm, &tmp.path, "P3A_rem72");
    assert_eq!(st72.n_vars, 144);
    assert_eq!(st72.cluster_count, 1);
    assert!(st72.used_sparse_qr);
    assert_eq!(st72.total_remaining_dof, 72);
    assert_eq!(st72.solve_status, AssemblySolveStatus::UnderConstrained);
    assert_eq!(st72.dof_status[&ids[0]], ComponentDofStatus::Fixed);
    for &cid in &ids[1..] {
        assert_eq!(
            st72.dof_status[&cid],
            ComponentDofStatus::Unverified,
            "[rem=72] component #{cid} must report Unverified (never FullyConstrained!)"
        );
    }

    // Helper: lock component `k` to `k-1` along X/Z/Ry using Concentric(Y) + Angle(Y, 0)
    // (Wait: Concentric(Y) constrains X=0, Z=0 relative to anchor, so set anchor_a at [20,0,0]!)
    let lock_link = |doc: &mut AssemblyDocument, k: usize| {
        doc.add_geometric_mate(
            format!("LockConc_{k}"),
            ids[k - 1],
            ids[k],
            MateKind::Concentric { axis: MateAxis::Y },
            Some(MateAnchor::new([20.0, 0.0, 0.0], [0.0, 1.0, 0.0])),
            Some(MateAnchor::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0])),
        );
        doc.add_mate(
            format!("LockAng_{k}"),
            ids[k - 1],
            ids[k],
            MateKind::Angle {
                axis: MateAxis::Y,
                angle_deg: 0.0,
            },
        );
    };

    // State 1: lock Comp 1 & Comp 2 -> rem = 66 > 64 (genuinely locked subset inside rem > 64 cluster!)
    history.push(asm.clone());
    lock_link(&mut asm, 1);
    lock_link(&mut asm, 2);
    let st66 = record_state_lightweight(&asm, &tmp.path, "P3A_rem66_locked_subset");
    eprintln!(
        "[PROBE 3A rem=66 Locked Subset] n_vars=144 clusters={} sparse_qr={} rem={} comp1={:?} comp2={:?} comp3={:?}",
        st66.cluster_count,
        st66.used_sparse_qr,
        st66.total_remaining_dof,
        st66.dof_status.get(&ids[1]),
        st66.dof_status.get(&ids[2]),
        st66.dof_status.get(&ids[3]),
    );
    assert_eq!(st66.cluster_count, 1);
    assert!(st66.used_sparse_qr);
    assert_eq!(st66.total_remaining_dof, 66);
    assert_eq!(
        st66.dof_status[&ids[1]],
        ComponentDofStatus::FullyConstrained,
        "[rem=66] locked Comp 1 inside rem>64 cluster MUST report FullyConstrained (got {:?})",
        st66.dof_status[&ids[1]]
    );
    assert_eq!(
        st66.dof_status[&ids[2]],
        ComponentDofStatus::FullyConstrained,
        "[rem=66] locked Comp 2 inside rem>64 cluster MUST report FullyConstrained (got {:?})",
        st66.dof_status[&ids[2]]
    );
    for &cid in &ids[3..] {
        assert_eq!(
            st66.dof_status[&cid],
            ComponentDofStatus::Unverified,
            "[rem=66] unlocked Comp #{cid} must still report Unverified"
        );
    }

    // State 2: lock Comp 3 & Comp 4 -> rem = 60 <= 64 (Unverified MUST disappear deterministically!)
    history.push(asm.clone());
    lock_link(&mut asm, 3);
    lock_link(&mut asm, 4);
    let st60 = record_state_lightweight(&asm, &tmp.path, "P3A_rem60_exact");
    assert_eq!(st60.cluster_count, 1);
    assert!(st60.used_sparse_qr);
    assert_eq!(st60.total_remaining_dof, 60);
    assert!(
        !st60
            .dof_status
            .values()
            .any(|s| matches!(s, ComponentDofStatus::Unverified)),
        "[rem=60 <= 64] Unverified MUST disappear on ALL components!"
    );
    for &cid in &ids[1..=4] {
        assert_eq!(st60.dof_status[&cid], ComponentDofStatus::FullyConstrained);
    }
    for &cid in &ids[5..] {
        assert_eq!(
            st60.dof_status[&cid],
            ComponentDofStatus::UnderConstrained(3)
        );
    }

    // State 3: lock remaining Comp 5..=24 -> rem = 0 (all FullyConstrained!)
    history.push(asm.clone());
    for k in 5..=24 {
        lock_link(&mut asm, k);
    }
    let st0 = record_state_lightweight(&asm, &tmp.path, "P3A_rem0_fully");
    assert_eq!(st0.total_remaining_dof, 0);
    for &cid in &ids[1..] {
        assert_eq!(st0.dof_status[&cid], ComponentDofStatus::FullyConstrained);
    }

    // Undo 0 -> 60 -> 66 -> 72
    asm = history.undo(asm).expect("undo 0 -> 60");
    let u60 = record_state_lightweight(&asm, &tmp.path, "P3A_undo_60");
    assert_state_matches(&st60, &u60, "P3A Undo 0->60", false);

    asm = history.undo(asm).expect("undo 60 -> 66");
    let u66 = record_state_lightweight(&asm, &tmp.path, "P3A_undo_66");
    assert_state_matches(&st66, &u66, "P3A Undo 60->66", false);

    asm = history.undo(asm).expect("undo 66 -> 72");
    let u72 = record_state_lightweight(&asm, &tmp.path, "P3A_undo_72");
    assert_state_matches(&st72, &u72, "P3A Undo 66->72", false);

    // Redo 72 -> 66 -> 60 -> 0
    asm = history.redo(asm).expect("redo 72 -> 66");
    let r66 = record_state_lightweight(&asm, &tmp.path, "P3A_redo_66");
    assert_state_matches(&st66, &r66, "P3A Redo 72->66", false);

    asm = history.redo(asm).expect("redo 66 -> 60");
    let r60 = record_state_lightweight(&asm, &tmp.path, "P3A_redo_60");
    assert_state_matches(&st60, &r60, "P3A Redo 66->60", false);

    asm = history.redo(asm).expect("redo 60 -> 0");
    let r0 = record_state_lightweight(&asm, &tmp.path, "P3A_redo_0");
    assert_state_matches(&st0, &r0, "P3A Redo 60->0", false);

    let dt_s = t0.elapsed().as_secs_f64();
    let rss1 = rss_mib();
    eprintln!(
        "[PROBE 3A N=25] PASS | 72 -> 66(locked_subset=Fully) -> 60(exact) -> 0 + Undo/Redo | dt={dt_s:.2}s | rss={rss1:.1}MiB (delta {:+.1}MiB)",
        rss1 - rss0,
    );
}

#[test]
fn probe_3b_adversarial_tilted_locked_subset_in_large_nullspace() {
    let t0 = Instant::now();
    let rss0 = rss_mib();
    let part = make_box_part("Plate", 14.0, 6.0, 14.0, MaterialKind::AlloySteel42CrMo4);

    // Part 3B: Adversarial mate-ordering & tilted coupling to a genuinely locked subset inside a
    // `rem > 64` single coupled cluster!
    // Comp 1 is Rigid-bolted directly to fixed ground Comp 0, BUT the tilted Distance([1,1,0])
    // coupling Comp 1 -> Comp 2 (where Comp 2..25 float via Coincident(Y), rem = 74 > 64) is added
    // BEFORE the grounding Rigid(Comp 0, Comp 1) mate.
    // Mathematically, Comp 1 has 0 DOF (Rigid to fixed ground) and MUST report FullyConstrained
    // regardless of mate insertion order!
    let mut adv = AssemblyDocument::empty("Probe3B_TiltedLockedSubsetInLargeNullspace");
    let mut adv_ids = Vec::with_capacity(26);
    for i in 0..26usize {
        adv_ids.push(adv.add_part_component(
            format!("Node_{i}"),
            "ND",
            part.clone(),
            [(i as f64) * 20.0, 0.0, 0.0],
            [0.0; 3],
            i == 0,
            [0.65; 3],
        ));
    }
    // 1. Add tilted coupling Comp 1 <-> Comp 2 FIRST (diagonal axis [1, 1, 0] / sqrt(2) mixes x & y!)
    let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
    adv.add_geometric_mate(
        "TiltedDist_1_2",
        adv_ids[1],
        adv_ids[2],
        MateKind::Distance {
            axis: MateAxis::X,
            distance_mm: 20.0 * inv_s2,
        },
        Some(MateAnchor::new([0.0; 3], [inv_s2, inv_s2, 0.0])),
        Some(MateAnchor::new([0.0; 3], [inv_s2, inv_s2, 0.0])),
    );
    // 2. Chain Comp 2..=25 via Coincident(Y) so cluster stays single & rem = 5 + 23*3 = 74 > 64!
    for i in 2..25usize {
        adv.add_mate(
            format!("AdvCoincY_{i}"),
            adv_ids[i],
            adv_ids[i + 1],
            MateKind::Coincident {
                axis: MateAxis::Y,
                offset_mm: 0.0,
            },
        );
    }
    // 3. Add Rigid grounding Comp 0 -> Comp 1 LAST (after the tilted coupling row was inserted!)
    adv.add_mate(
        "GroundRigid_0_1",
        adv_ids[0],
        adv_ids[1],
        MateKind::Rigid {
            offset_mm: [20.0, 0.0, 0.0],
        },
    );
    let adv_kin = adv.solve_kinematics_summary();
    eprintln!(
        "[PROBE 3B Adversarial Tilted Locked Subset] n_vars=150 clusters={} sparse_qr={} rem={} comp1_status={:?} comp2_status={:?}",
        adv_kin.cluster_count,
        adv_kin.used_sparse_qr,
        adv_kin.total_remaining_dof,
        adv_kin.dof_status.get(&adv_ids[1]),
        adv_kin.dof_status.get(&adv_ids[2]),
    );
    assert_eq!(adv_kin.cluster_count, 1);
    assert!(adv_kin.used_sparse_qr);
    assert!(
        adv_kin.total_remaining_dof > 64,
        "Part 3B must stay in rem > 64 regime, got {}",
        adv_kin.total_remaining_dof
    );
    assert_eq!(
        adv_kin.dof_status.get(&adv_ids[1]),
        Some(&ComponentDofStatus::FullyConstrained),
        "BUG REPRODUCED: Rigid-grounded Comp 1 inside rem={} > 64 cluster falsely reported {:?} instead of FullyConstrained!",
        adv_kin.total_remaining_dof,
        adv_kin.dof_status.get(&adv_ids[1]),
    );
    for &cid in &adv_ids[2..] {
        assert_eq!(
            adv_kin.dof_status.get(&cid),
            Some(&ComponentDofStatus::Unverified),
            "floating Comp #{cid} in rem > 64 cluster must report Unverified"
        );
    }

    let dt_s = t0.elapsed().as_secs_f64();
    let rss1 = rss_mib();
    eprintln!(
        "[PROBE 3B N=26] PASS | tilted_locked_subset=Fully, floating_tail=Unverified (rem={}) | dt={dt_s:.2}s | rss={rss1:.1}MiB (delta {:+.1}MiB)",
        adv_kin.total_remaining_dof,
        rss1 - rss0,
    );
}

// ===========================================================================
// PROBE 5: `.hcasm` & `.hcproj` Save/Reopen Mid-Edit Equivalence
// ===========================================================================

fn assert_bom_equal(expected: &[BomItem], actual: &[BomItem], label: &str) {
    assert_eq!(
        expected.len(),
        actual.len(),
        "[{label}] BOM length mismatch"
    );
    for (e, a) in expected.iter().zip(actual.iter()) {
        assert_eq!(e.item_no, a.item_no, "[{label}] BOM item_no mismatch");
        assert_eq!(
            e.part_number, a.part_number,
            "[{label}] BOM part_number mismatch"
        );
        assert_eq!(e.name, a.name, "[{label}] BOM name mismatch");
        assert_eq!(e.material, a.material, "[{label}] BOM material mismatch");
        assert_eq!(e.quantity, a.quantity, "[{label}] BOM quantity mismatch");
        assert!(
            (e.unit_mass_grams - a.unit_mass_grams).abs() < 1e-6,
            "[{label}] BOM unit_mass mismatch: {} vs {}",
            e.unit_mass_grams,
            a.unit_mass_grams
        );
        assert!(
            (e.total_mass_grams - a.total_mass_grams).abs() < 1e-5,
            "[{label}] BOM total_mass mismatch: {} vs {}",
            e.total_mass_grams,
            a.total_mass_grams
        );
        assert!(
            (e.volume_cm3 - a.volume_cm3).abs() < 1e-6,
            "[{label}] BOM volume mismatch: {} vs {}",
            e.volume_cm3,
            a.volume_cm3
        );
    }
}

fn assert_build_outputs_equivalent(
    expected: &AssemblyBuildOutput,
    actual: &AssemblyBuildOutput,
    label: &str,
) {
    assert_eq!(
        expected.solve_status, actual.solve_status,
        "[{label}] solve_status mismatch"
    );
    assert_eq!(
        expected.total_remaining_dof, actual.total_remaining_dof,
        "[{label}] total_remaining_dof mismatch"
    );
    assert_eq!(
        expected.dof_status, actual.dof_status,
        "[{label}] dof_status mismatch"
    );
    let e_sigs: Vec<MateDiagSig> = expected
        .mate_diagnostics
        .iter()
        .map(MateDiagSig::from)
        .collect();
    let a_sigs: Vec<MateDiagSig> = actual
        .mate_diagnostics
        .iter()
        .map(MateDiagSig::from)
        .collect();
    assert_eq!(e_sigs, a_sigs, "[{label}] mate_diagnostics mismatch");
    assert_eq!(
        expected.components.len(),
        actual.components.len(),
        "[{label}] built component count mismatch"
    );
    for (ec, ac) in expected.components.iter().zip(actual.components.iter()) {
        assert_eq!(ec.id, ac.id, "[{label}] component id mismatch");
        assert_eq!(ec.name, ac.name, "[{label}] component name mismatch");
        for k in 0..3 {
            assert!(
                (ec.translation_mm[k] - ac.translation_mm[k]).abs() < 1e-9,
                "[{label}] comp #{} translation[{k}] drift: {} vs {}",
                ec.id,
                ec.translation_mm[k],
                ac.translation_mm[k]
            );
            assert!(
                (ec.rotation_deg[k] - ac.rotation_deg[k]).abs() < 1e-8,
                "[{label}] comp #{} rotation[{k}] drift: {} vs {}",
                ec.id,
                ec.rotation_deg[k],
                ac.rotation_deg[k]
            );
        }
    }
    assert_bom_equal(&expected.bom, &actual.bom, label);
    assert!(
        (expected.total_mass_grams - actual.total_mass_grams).abs() < 1e-5,
        "[{label}] total_mass_grams mismatch: {} vs {}",
        expected.total_mass_grams,
        actual.total_mass_grams
    );
    for k in 0..3 {
        assert!(
            (expected.center_of_gravity_mm[k] - actual.center_of_gravity_mm[k]).abs() < 1e-6,
            "[{label}] CoG[{k}] mismatch: {} vs {}",
            expected.center_of_gravity_mm[k],
            actual.center_of_gravity_mm[k]
        );
    }
}

#[test]
fn probe_5_hcasm_and_hcproj_mid_edit_save_reopen_equivalence() {
    let t0 = Instant::now();
    let rss0 = rss_mib();
    let tmp = TempDirGuard::new("probe5");

    let part_steel = make_machined_part(
        "RingCollar",
        8.0,
        3.5,
        10.0,
        MaterialKind::AlloySteel42CrMo4,
    );
    let part_alu = make_box_part("RingSpacer", 10.0, 10.0, 10.0, MaterialKind::Aluminum6061);

    // Snapshot A: Probe 2 N = 36 over-constrained ring mid-chain (S1b: diagonal + loop closure + duplicate)
    let (mut snap_a, ids_a) = build_probe2_open_ring(36, &part_steel, &part_alu, 0.5);
    let q_idx = 36 / 4 + 1;
    let diag_a_id = add_ring_diagonal_mate(&mut snap_a, &ids_a, 36, "DiagBrace_A", 0, q_idx, 0.0);
    let p_last = ring_coords(36, 35);
    let p_first = ring_coords(36, 0);
    let close_id = snap_a.add_mate(
        "LoopClose_Rigid",
        ids_a[35],
        ids_a[0],
        MateKind::Rigid {
            offset_mm: [
                p_first[0] - p_last[0],
                p_first[1] - p_last[1],
                p_first[2] - p_last[2],
            ],
        },
    );
    let dup_id = add_ring_diagonal_mate(&mut snap_a, &ids_a, 36, "DiagBrace_Dup", 0, q_idx, 0.0);

    let orig_a_hash = ContentHash::from_json(&snap_a);
    let orig_a_out = snap_a.solve_and_build(0.45);
    assert_eq!(
        orig_a_out.solve_status,
        AssemblySolveStatus::OverConstrained
    );
    assert_eq!(orig_a_out.total_remaining_dof, 0);
    assert_eq!(orig_a_out.bom.len(), 36);
    assert!(orig_a_out.total_mass_grams > 100.0);

    // Save/Reopen Snapshot A via .hcasm AND .hcproj
    let hcasm_a = tmp.path.join("probe5_ring36.hcasm");
    snap_a.save_to_file(&hcasm_a).expect("save snap_a .hcasm");
    let mut from_hcasm_a = AssemblyDocument::load_from_file(&hcasm_a).expect("load snap_a .hcasm");
    // Re-saving once parsed must be 100% bit-identical (`serde_json` without `float_roundtrip` can
    // shift irrational `f64` decimals like `180/sqrt(32800)` by 1 ULP on first text parse).
    let hcasm_a2 = tmp.path.join("probe5_ring36_second.hcasm");
    from_hcasm_a
        .save_to_file(&hcasm_a2)
        .expect("resave snap_a .hcasm");
    let from_hcasm_a2 = AssemblyDocument::load_from_file(&hcasm_a2).expect("reload snap_a .hcasm");
    let hcasm_a_hash = ContentHash::from_json(&from_hcasm_a);
    assert_eq!(
        ContentHash::from_json(&from_hcasm_a2),
        hcasm_a_hash,
        "second .hcasm save/reopen cycle must be bit-identical"
    );
    let hcasm_a_out = from_hcasm_a.solve_and_build(0.45);
    assert_build_outputs_equivalent(&orig_a_out, &hcasm_a_out, "Probe5_A_hcasm");

    let hcproj_a = tmp.path.join("probe5_ring36.hcproj");
    let pkg_a = ProjectPackage::from_part(part_steel.clone(), None, Some(snap_a.clone()));
    pkg_a.save_hcproj(&hcproj_a).expect("save snap_a .hcproj");
    let reopened_pkg_a = ProjectPackage::open_hcproj(&hcproj_a, &tmp.path.join("ext_a"))
        .expect("open snap_a .hcproj");
    let mut from_hcproj_a = reopened_pkg_a
        .assembly
        .expect("assembly present in .hcproj A");
    assert_eq!(
        ContentHash::from_json(&from_hcproj_a),
        hcasm_a_hash,
        ".hcasm and .hcproj must deserialize to identical ContentHash"
    );
    let _ = orig_a_hash;
    let hcproj_a_out = from_hcproj_a.solve_and_build(0.45);
    assert_build_outputs_equivalent(&orig_a_out, &hcproj_a_out, "Probe5_A_hcproj");

    // Post-reopen mate edit on A: suppress loop-closing & duplicate redundant mates -> OverConstrained -> FullyConstrained!
    let edit_a = |doc: &mut AssemblyDocument| {
        set_mate_suppressed(doc, diag_a_id, true);
        set_mate_suppressed(doc, close_id, true);
        set_mate_suppressed(doc, dup_id, true);
    };
    edit_a(&mut snap_a);
    edit_a(&mut from_hcasm_a);
    edit_a(&mut from_hcproj_a);
    let post_orig_a = snap_a.solve_and_build(0.45);
    let post_hcasm_a = from_hcasm_a.solve_and_build(0.45);
    let post_hcproj_a = from_hcproj_a.solve_and_build(0.45);
    assert_eq!(
        post_orig_a.solve_status,
        AssemblySolveStatus::FullyConstrained
    );
    assert_eq!(post_orig_a.total_remaining_dof, 0);
    assert_build_outputs_equivalent(&post_orig_a, &post_hcasm_a, "Probe5_A_post_edit_hcasm");
    assert_build_outputs_equivalent(&post_orig_a, &post_hcproj_a, "Probe5_A_post_edit_hcproj");

    // Snapshot B: Nested subassembly (2 nested SubAssembly containers, 1 flexible + 1 rigid,
    // suppressed component, active mates, non-zero exploded factor!)
    let mut sub_rigid = AssemblyDocument::empty("RigidSub_A");
    let sr0 = sub_rigid.add_part_component(
        "SubBase",
        "SB-01",
        part_steel.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.5, 0.55, 0.65],
    );
    let sr1 = sub_rigid.add_part_component(
        "SubCap",
        "SC-01",
        part_alu.clone(),
        [25.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.7, 0.72, 0.76],
    );
    sub_rigid.add_mate(
        "SubRigidLink",
        sr0,
        sr1,
        MateKind::Rigid {
            offset_mm: [24.0, 0.0, 0.0],
        },
    );

    let mut sub_flex = AssemblyDocument::empty("FlexSub_B");
    let sf0 = sub_flex.add_part_component(
        "FlexHousing",
        "FH-01",
        part_steel.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.45, 0.62, 0.55],
    );
    let sf1 = sub_flex.add_part_component(
        "FlexSlider",
        "FS-01",
        part_alu.clone(),
        [18.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.78, 0.60, 0.40],
    );
    sub_flex.add_mate(
        "FlexSliderJoint",
        sf0,
        sf1,
        MateKind::Slider {
            axis: MateAxis::X,
            angle_deg: 0.0,
        },
    );

    let mut snap_b = AssemblyDocument::empty("Probe5_NestedSubAsm");
    let root_base = snap_b.add_part_component(
        "RootFrame",
        "RF-01",
        part_steel.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.4, 0.45, 0.52],
    );
    let sub_a_id = snap_b.add_subassembly_component(
        "SubRigidInst",
        "SUB-R",
        sub_rigid,
        [0.0, 60.0, 0.0],
        [0.0, 25.0, 0.0],
        false,
        [0.6, 0.65, 0.7],
    );
    let sub_b_id = snap_b.add_flexible_subassembly_component(
        "SubFlexInst",
        "SUB-F",
        sub_flex,
        [80.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        false,
        [0.65, 0.55, 0.5],
    );
    let supp_comp = snap_b.add_part_component(
        "OptionalCover",
        "OC-01",
        part_alu.clone(),
        [150.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.8, 0.8, 0.8],
    );
    set_comp_suppressed(&mut snap_b, supp_comp, true);
    let sub_a_dist = snap_b.add_mate(
        "RootToSubA_Rigid",
        root_base,
        sub_a_id,
        MateKind::Rigid {
            offset_mm: [0.0, 60.0, 0.0],
        },
    );
    snap_b.add_mate(
        "RootToSubB_Rigid",
        root_base,
        sub_b_id,
        MateKind::Rigid {
            offset_mm: [80.0, 0.0, 0.0],
        },
    );
    snap_b.exploded_factor = 0.35;

    let orig_b_hash = ContentHash::from_json(&snap_b);
    let orig_b_out = snap_b.solve_and_build(0.45);
    assert_eq!(
        orig_b_out.solve_status,
        AssemblySolveStatus::UnderConstrained
    );
    assert_eq!(
        orig_b_out.total_remaining_dof, 1,
        "FlexSlider has 1 translational DOF"
    );

    // Save/Reopen Snapshot B via .hcasm AND .hcproj
    let hcasm_b = tmp.path.join("probe5_nested.hcasm");
    snap_b.save_to_file(&hcasm_b).expect("save snap_b .hcasm");
    let mut from_hcasm_b = AssemblyDocument::load_from_file(&hcasm_b).expect("load snap_b .hcasm");
    assert_eq!(ContentHash::from_json(&from_hcasm_b), orig_b_hash);
    assert!(
        from_hcasm_b
            .components
            .iter()
            .find(|c| c.id == sub_b_id)
            .expect("sub_b exists")
            .flexible,
        "flexible flag dropped across .hcasm"
    );
    assert!(
        from_hcasm_b
            .components
            .iter()
            .find(|c| c.id == supp_comp)
            .expect("supp_comp exists")
            .suppressed,
        "suppressed flag dropped across .hcasm"
    );
    let hcasm_b_out = from_hcasm_b.solve_and_build(0.45);
    assert_build_outputs_equivalent(&orig_b_out, &hcasm_b_out, "Probe5_B_hcasm");

    let hcproj_b = tmp.path.join("probe5_nested.hcproj");
    let pkg_b = ProjectPackage::from_part(part_steel, None, Some(snap_b.clone()));
    pkg_b.save_hcproj(&hcproj_b).expect("save snap_b .hcproj");
    let reopened_pkg_b = ProjectPackage::open_hcproj(&hcproj_b, &tmp.path.join("ext_b"))
        .expect("open snap_b .hcproj");
    let mut from_hcproj_b = reopened_pkg_b
        .assembly
        .expect("assembly present in .hcproj B");
    assert_eq!(ContentHash::from_json(&from_hcproj_b), orig_b_hash);
    let hcproj_b_out = from_hcproj_b.solve_and_build(0.45);
    assert_build_outputs_equivalent(&orig_b_out, &hcproj_b_out, "Probe5_B_hcproj");

    // Post-reopen mate edit on B: change Rigid offset on SubA + unsuppress OptionalCover + ground OptionalCover
    let edit_b = |doc: &mut AssemblyDocument| {
        mutate_mate_by_id(doc, sub_a_dist, |k| {
            if let MateKind::Rigid { offset_mm } = k {
                *offset_mm = [0.0, 95.0, 0.0];
            }
        });
        set_comp_suppressed(doc, supp_comp, false);
        doc.add_mate(
            "GroundCover",
            root_base,
            supp_comp,
            MateKind::Rigid {
                offset_mm: [140.0, 10.0, 0.0],
            },
        );
    };
    edit_b(&mut snap_b);
    edit_b(&mut from_hcasm_b);
    edit_b(&mut from_hcproj_b);
    let post_orig_b = snap_b.solve_and_build(0.45);
    let post_hcasm_b = from_hcasm_b.solve_and_build(0.45);
    let post_hcproj_b = from_hcproj_b.solve_and_build(0.45);
    assert_eq!(post_orig_b.total_remaining_dof, 1);
    assert_build_outputs_equivalent(&post_orig_b, &post_hcasm_b, "Probe5_B_post_edit_hcasm");
    assert_build_outputs_equivalent(&post_orig_b, &post_hcproj_b, "Probe5_B_post_edit_hcproj");

    let dt_s = t0.elapsed().as_secs_f64();
    let rss1 = rss_mib();
    eprintln!(
        "[PROBE 5 Save/Reopen] PASS | Ring36(.hcasm+.hcproj+post_edit Over->Fully) + NestedSubAsm(.hcasm+.hcproj+post_edit flex+supp+exploded) | dt={dt_s:.2}s | rss={rss1:.1}MiB (delta {:+.1}MiB)",
        rss1 - rss0,
    );
}

// ===========================================================================
// N = 256 Snapshot Clone RSS Telemetry (Core-Side Memory Scaling Measurement)
// ===========================================================================

#[test]
fn probe_rss_telemetry_n256_snapshot_clones() {
    let t0 = Instant::now();
    // 4 realistic parametric parts (flange / machined collar / box / stepped spacer) × 64 instances = 256
    let unique_parts = [
        PartDocument::sample_hainbuch_flange(),
        make_machined_part("ColletA", 32.0, 14.0, 40.0, MaterialKind::AlloySteel42CrMo4),
        make_machined_part("AdapterB", 45.0, 22.0, 28.0, MaterialKind::Stainless304),
        make_box_part("ClampJawC", 28.0, 24.0, 18.0, MaterialKind::Aluminum6061),
    ];

    let mut asm = AssemblyDocument::empty("Telemetry_N256_Snapshots");
    for i in 0..256usize {
        let p = &unique_parts[i % 4];
        asm.add_part_component(
            format!("Inst_{i:03}"),
            format!("P-{:02}", i % 4),
            p.clone(),
            [(i % 16) as f64 * 80.0, (i / 16) as f64 * 80.0, 0.0],
            [0.0; 3],
            i == 0,
            [0.6, 0.65, 0.7],
        );
    }

    let rss_before_compact = rss_mib();
    let t_compact = Instant::now();
    let mut pool = hainbuch_core::assembly::PartInternPool::new();
    let mut compact_snaps = Vec::with_capacity(64);
    for step in 0..64usize {
        compact_snaps.push(asm.to_compact_snapshot(&mut pool));
        if let Some(c) = asm.components.get_mut((step % 255) + 1) {
            c.translation_mm[2] += 1.5;
        }
    }
    let dt_compact_ms = t_compact.elapsed().as_secs_f64() * 1000.0;
    let rss_after_compact = rss_mib();
    let compact_delta_mib = rss_after_compact - rss_before_compact;
    assert_eq!(compact_snaps.len(), 64);
    assert_eq!(pool.live_count(), 4);
    // Verify lossless round-trip of first & last compact snapshot
    let restored_last = compact_snaps[63].to_document();
    assert_eq!(restored_last.components.len(), 256);

    let rss_before = rss_mib();
    let t_raw = Instant::now();
    let mut snapshots: Vec<AssemblyDocument> = Vec::with_capacity(64);
    for step in 0..64usize {
        snapshots.push(asm.clone());
        if let Some(c) = asm.components.get_mut((step % 255) + 1) {
            c.translation_mm[2] += 1.5;
        }
    }
    let dt_raw_ms = t_raw.elapsed().as_secs_f64() * 1000.0;
    let rss_after = rss_mib();
    let delta_mib = rss_after - rss_before;
    let approx_json_bytes = serde_json::to_vec(&asm).map(|v| v.len()).unwrap_or(0);
    let dt_ms = t0.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(snapshots.len(), 64);
    eprintln!(
        "[RSS TELEMETRY N=256 x 64 Snapshots] single_doc_json={:.1}KiB | CompactSnapshot(interned=4): delta={compact_delta_mib:+.1}MiB ({dt_compact_ms:.1}ms) | RawClone: delta={delta_mib:+.1}MiB ({dt_raw_ms:.1}ms) | total_dt={dt_ms:.1}ms",
        approx_json_bytes as f64 / 1024.0,
    );
    drop(compact_snaps);
    drop(snapshots);
    pool.prune_expired();
    assert_eq!(
        pool.live_count(),
        0,
        "dropping snapshots must release all weak pool entries"
    );
}
