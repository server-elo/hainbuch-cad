use crate::{CoreError, MaterialKind, PartDocument};
use hainbuch_kernel::{BrepSolid, CollisionReport, RenderMesh};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::time::Instant;

pub const ASSEMBLY_SCHEMA_VERSION: u32 = 1;

pub type ComponentId = u32;
pub type MateId = u32;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum ComponentSource {
    EmbeddedPart(Box<PartDocument>),
    StepFile { path: PathBuf },
    SubAssembly(Box<AssemblyDocument>),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblyComponent {
    pub id: ComponentId,
    pub name: String,
    #[serde(default)]
    pub part_number: String,
    pub source: ComponentSource,
    #[serde(default)]
    pub translation_mm: [f64; 3],
    #[serde(default)]
    pub rotation_deg: [f64; 3],
    #[serde(default)]
    pub fixed: bool,
    #[serde(default)]
    pub suppressed: bool,
    #[serde(default = "default_comp_color")]
    pub color: [f32; 3],
}

fn default_comp_color() -> [f32; 3] {
    [0.72, 0.76, 0.80]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MateAxis {
    X,
    Y,
    Z,
}

impl MateAxis {
    pub fn unit_vec(self) -> [f64; 3] {
        match self {
            MateAxis::X => [1.0, 0.0, 0.0],
            MateAxis::Y => [0.0, 1.0, 0.0],
            MateAxis::Z => [0.0, 0.0, 1.0],
        }
    }
}

/// Local 3D geometric reference (point + unit axis) attached in a component's own body frame
/// (e.g. a planar face centroid + normal, or a cylindrical bore axis).
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MateAnchor {
    pub origin_mm: [f64; 3],
    pub axis: [f64; 3],
}

impl MateAnchor {
    pub fn new(origin_mm: [f64; 3], axis: [f64; 3]) -> Self {
        Self {
            origin_mm,
            axis: v3_norm(axis),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum MateKind {
    Rigid { offset_mm: [f64; 3] },
    Coincident { axis: MateAxis, offset_mm: f64 },
    Concentric { axis: MateAxis },
    Distance { axis: MateAxis, distance_mm: f64 },
    /// Revolute (hinge) joint: constrains all 3 translations + 2 axis tilts (5 DOF),
    /// leaving 1 rotational DOF free about the mate axis.
    Revolute {
        axis: MateAxis,
        #[serde(default)]
        axial_offset_mm: f64,
    },
    /// Prismatic (slider) joint: constrains 2 transverse translations + all 3 rotations (5 DOF),
    /// leaving 1 translational DOF free along the mate axis.
    Slider {
        axis: MateAxis,
        #[serde(default)]
        angle_deg: f64,
    },
    Parallel { axis: MateAxis },
    Perpendicular { axis: MateAxis },
    Angle { axis: MateAxis, angle_deg: f64 },
    LimitDistance { axis: MateAxis, min_mm: f64, max_mm: f64 },
    GearRatio { axis: MateAxis, ratio: f64 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ComponentDofStatus {
    Fixed,
    FullyConstrained,
    UnderConstrained(u8),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AssemblySolveStatus {
    FullyConstrained,
    UnderConstrained,
    OverConstrained,
    Inconsistent,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MateStatus {
    Satisfied,
    Redundant,
    Conflicting,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MateDiagnostic {
    pub mate_id: MateId,
    pub name: String,
    pub status: MateStatus,
    /// Strictly linear position residual in millimetres (never mixed with degrees).
    pub residual_mm: f64,
    /// Strictly angular orientation residual in degrees.
    #[serde(default)]
    pub angular_residual_deg: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblyMate {
    pub id: MateId,
    pub name: String,
    pub comp_a: ComponentId,
    pub comp_b: ComponentId,
    pub kind: MateKind,
    #[serde(default)]
    pub anchor_a: Option<MateAnchor>,
    #[serde(default)]
    pub anchor_b: Option<MateAnchor>,
    #[serde(default)]
    pub suppressed: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblyDocument {
    #[serde(default = "default_asm_version")]
    pub schema_version: u32,
    pub name: String,
    pub components: Vec<AssemblyComponent>,
    #[serde(default)]
    pub mates: Vec<AssemblyMate>,
    #[serde(default)]
    pub exploded_factor: f64,
    #[serde(default = "default_next_id")]
    next_comp_id: ComponentId,
    #[serde(default = "default_next_id")]
    next_mate_id: MateId,
}

fn default_asm_version() -> u32 {
    ASSEMBLY_SCHEMA_VERSION
}

fn default_next_id() -> u32 {
    1
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblyCollision {
    pub comp_a_id: ComponentId,
    pub comp_a_name: String,
    pub comp_b_id: ComponentId,
    pub comp_b_name: String,
    pub report: CollisionReport,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BomItem {
    pub item_no: usize,
    pub part_number: String,
    pub name: String,
    pub material: String,
    pub quantity: usize,
    pub unit_mass_grams: f64,
    pub total_mass_grams: f64,
    pub volume_cm3: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct ComponentRenderData {
    pub id: ComponentId,
    pub name: String,
    pub part_number: String,
    pub color: [f32; 3],
    pub translation_mm: [f64; 3],
    pub rotation_deg: [f64; 3],
    pub mass_grams: f64,
    pub volume_mm3: f64,
    pub interferes: bool,
    pub mesh: RenderMesh,
}

pub struct AssemblyBuildOutput {
    pub components: Vec<ComponentRenderData>,
    pub collisions: Vec<AssemblyCollision>,
    pub bom: Vec<BomItem>,
    pub total_mass_grams: f64,
    pub center_of_gravity_mm: [f64; 3],
    pub min_clearance_mm: Option<f64>,
    pub solve_status: AssemblySolveStatus,
    pub total_remaining_dof: usize,
    pub dof_status: HashMap<ComponentId, ComponentDofStatus>,
    pub mate_diagnostics: Vec<MateDiagnostic>,
    /// Maximum linear position residual across all active mates (strictly in mm).
    pub mate_residual_mm: f64,
    /// Maximum angular orientation residual across all active mates (strictly in degrees).
    pub mate_angular_residual_deg: f64,
    pub compound_solid: Option<BrepSolid>,
    pub diagnostics: Vec<String>,
    pub elapsed_ms: f64,
}

impl AssemblyDocument {
    pub fn empty(name: impl Into<String>) -> Self {
        Self {
            schema_version: ASSEMBLY_SCHEMA_VERSION,
            name: name.into(),
            components: Vec::new(),
            mates: Vec::new(),
            exploded_factor: 0.0,
            next_comp_id: 1,
            next_mate_id: 1,
        }
    }

    pub fn add_part_component(
        &mut self,
        name: impl Into<String>,
        part_number: impl Into<String>,
        part: PartDocument,
        translation_mm: [f64; 3],
        rotation_deg: [f64; 3],
        fixed: bool,
        color: [f32; 3],
    ) -> ComponentId {
        let id = self.next_comp_id;
        self.next_comp_id += 1;
        self.components.push(AssemblyComponent {
            id,
            name: name.into(),
            part_number: part_number.into(),
            source: ComponentSource::EmbeddedPart(Box::new(part)),
            translation_mm,
            rotation_deg,
            fixed,
            suppressed: false,
            color,
        });
        id
    }

    pub fn add_step_component(
        &mut self,
        name: impl Into<String>,
        part_number: impl Into<String>,
        path: PathBuf,
        translation_mm: [f64; 3],
        rotation_deg: [f64; 3],
        fixed: bool,
        color: [f32; 3],
    ) -> ComponentId {
        let id = self.next_comp_id;
        self.next_comp_id += 1;
        self.components.push(AssemblyComponent {
            id,
            name: name.into(),
            part_number: part_number.into(),
            source: ComponentSource::StepFile { path },
            translation_mm,
            rotation_deg,
            fixed,
            suppressed: false,
            color,
        });
        id
    }

    pub fn add_subassembly_component(
        &mut self,
        name: impl Into<String>,
        part_number: impl Into<String>,
        sub: AssemblyDocument,
        translation_mm: [f64; 3],
        rotation_deg: [f64; 3],
        fixed: bool,
        color: [f32; 3],
    ) -> ComponentId {
        let id = self.next_comp_id;
        self.next_comp_id += 1;
        self.components.push(AssemblyComponent {
            id,
            name: name.into(),
            part_number: part_number.into(),
            source: ComponentSource::SubAssembly(Box::new(sub)),
            translation_mm,
            rotation_deg,
            fixed,
            suppressed: false,
            color,
        });
        id
    }

    pub fn add_mate(
        &mut self,
        name: impl Into<String>,
        comp_a: ComponentId,
        comp_b: ComponentId,
        kind: MateKind,
    ) -> MateId {
        self.add_geometric_mate(name, comp_a, comp_b, kind, None, None)
    }

    pub fn add_geometric_mate(
        &mut self,
        name: impl Into<String>,
        comp_a: ComponentId,
        comp_b: ComponentId,
        kind: MateKind,
        anchor_a: Option<MateAnchor>,
        anchor_b: Option<MateAnchor>,
    ) -> MateId {
        let id = self.next_mate_id;
        self.next_mate_id += 1;
        self.mates.push(AssemblyMate {
            id,
            name: name.into(),
            comp_a,
            comp_b,
            kind,
            anchor_a,
            anchor_b,
            suppressed: false,
        });
        id
    }

    pub fn save_to_file(&self, path: &Path) -> Result<(), CoreError> {
        let mut out = self.clone();
        out.schema_version = ASSEMBLY_SCHEMA_VERSION;
        let json = serde_json::to_string_pretty(&out)?;
        std::fs::write(path, json)?;
        Ok(())
    }

    pub fn load_from_file(path: &Path) -> Result<Self, CoreError> {
        let json = std::fs::read_to_string(path)?;
        Self::from_json_str(&json)
    }

    pub fn from_json_str(s: &str) -> Result<Self, CoreError> {
        let mut doc: Self = serde_json::from_str(s)?;
        if doc.schema_version > ASSEMBLY_SCHEMA_VERSION {
            return Err(CoreError::UnsupportedVersion {
                found: doc.schema_version,
                supported: ASSEMBLY_SCHEMA_VERSION,
            });
        }
        let max_cid = doc.components.iter().map(|c| c.id).max().unwrap_or(0);
        if doc.next_comp_id <= max_cid {
            doc.next_comp_id = max_cid + 1;
        }
        let max_mid = doc.mates.iter().map(|m| m.id).max().unwrap_or(0);
        if doc.next_mate_id <= max_mid {
            doc.next_mate_id = max_mid + 1;
        }
        Ok(doc)
    }

    /// Industrial Hainbuch TOPlus clamping system assembly preset (4 constrained parts, 0 collisions).
    pub fn sample_hainbuch_chuck_assembly() -> Self {
        use crate::{BasePlane, FeatureKind, PlaneRef};
        use hainbuch_sketch::Sketch2D;

        let mut asm = Self::empty("Hainbuch_Spannsystem_TOPlus_65");

        // 1. Base Clamping Flange (Fixed)
        let flange = PartDocument::sample_hainbuch_flange();
        let flange_id = asm.add_part_component(
            "Spannflansch DN110",
            "HB-1001-DN110",
            flange,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.72, 0.76, 0.81],
        );

        // 2. Clamping Collet Head (SK65) seated cleanly above flange (Y = 36.2 mm)
        let mut collet = PartDocument::empty("Spannkopf_SK65");
        collet.material = MaterialKind::AlloySteel42CrMo4;
        collet.push_feature(
            "Außenkegel",
            FeatureKind::LoftConic {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                bottom_dia_mm: 66.0,
                mid_dia_mm: 56.0,
                top_dia_mm: 46.0,
                height_mm: 42.0,
                ruled: false,
            },
        );
        collet.push_feature(
            "Spannbohrung Ø30",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: 0.0,
                y_mm: 0.0,
                diameter_mm: 30.0,
                depth_mm: 55.0,
                through_all: true,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );
        let collet_id = asm.add_part_component(
            "Spannkopf SK65",
            "HB-2040-SK65",
            collet,
            [0.0, 46.5, 0.0],
            [0.0, 0.0, 0.0],
            false,
            [0.36, 0.40, 0.46],
        );

        // 3. Precision Workpiece Shaft Ø28 seated cleanly inside the Ø30 collet bore
        let mut shaft = PartDocument::empty("Werkstueck_Welle_D28");
        shaft.material = MaterialKind::BrassCuZn39Pb3;
        let mut sk_shaft = Sketch2D::new();
        sk_shaft.add_circle(0.0, 0.0, 14.0, false);
        let sk_sid = shaft.push_feature(
            "Wellenprofil Ø28",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_shaft,
            },
        );
        shaft.push_feature(
            "Welle austragen",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_sid,
                depth_mm: 58.0,
                symmetric: false,
                reverse: false,
            },
        );
        let shaft_id = asm.add_part_component(
            "Werkstück Welle Ø28",
            "WK-0280-CU",
            shaft,
            [0.0, 44.0, 0.0],
            [0.0, 0.0, 0.0],
            false,
            [0.82, 0.67, 0.32],
        );

        // 4. Lower Hainbuch Protective Collar Ring below flange
        let mut ring = PartDocument::empty("Schutzring_DN110");
        ring.material = MaterialKind::Aluminum6061;
        let mut sk_ring = Sketch2D::new();
        sk_ring.add_circle(0.0, 0.0, 56.0, false);
        let sk_rid = ring.push_feature(
            "Ringprofil",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_ring,
            },
        );
        ring.push_feature(
            "Ring austragen",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_rid,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );
        ring.push_feature(
            "Innenbohrung Ø82",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: 0.0,
                y_mm: 0.0,
                diameter_mm: 82.0,
                depth_mm: 20.0,
                through_all: true,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );
        let ring_id = asm.add_part_component(
            "Hainbuch Schutzring",
            "HB-3090-RED",
            ring,
            [0.0, -10.5, 0.0],
            [0.0, 0.0, 0.0],
            false,
            [0.78, 0.14, 0.20],
        );

        // Kinematic Mates
        asm.add_mate(
            "Konzentrisch Flansch–Spannkopf",
            flange_id,
            collet_id,
            MateKind::Concentric { axis: MateAxis::Y },
        );
        asm.add_mate(
            "Auflage Flansch–Spannkopf",
            flange_id,
            collet_id,
            MateKind::Distance {
                axis: MateAxis::Y,
                distance_mm: 46.5,
            },
        );
        asm.add_mate(
            "Drehgelenk Spannkopf–Welle",
            collet_id,
            shaft_id,
            MateKind::Revolute {
                axis: MateAxis::Y,
                axial_offset_mm: 7.5,
            },
        );
        asm.add_mate(
            "Konzentrisch Flansch–Schutzring",
            flange_id,
            ring_id,
            MateKind::Concentric { axis: MateAxis::Y },
        );
        asm.add_mate(
            "Abstand Schutzring",
            flange_id,
            ring_id,
            MateKind::Distance {
                axis: MateAxis::Y,
                distance_mm: -10.5,
            },
        );

        asm
    }

    pub fn solve_and_build(&self, linear_deflection: f64) -> AssemblyBuildOutput {
        let t0 = Instant::now();
        let mut diagnostics = Vec::new();

        // 1. Build 6-DOF SE(3) pose state (translation + unit quaternion) for all active components
        let mut pos: HashMap<ComponentId, [f64; 3]> = HashMap::new();
        let mut rot: HashMap<ComponentId, [f64; 3]> = HashMap::new();
        let mut fixed_poses: HashMap<ComponentId, Pose3D> = HashMap::new();
        let mut free_index: HashMap<ComponentId, usize> = HashMap::new();
        let mut free_ids: Vec<ComponentId> = Vec::new();
        let mut free_poses: Vec<Pose3D> = Vec::new();
        for c in &self.components {
            pos.insert(c.id, c.translation_mm);
            rot.insert(c.id, c.rotation_deg);
            let p3 = Pose3D {
                t: c.translation_mm,
                q: Quat::from_euler_xyz_deg(c.rotation_deg),
            };
            if !c.suppressed && !c.fixed {
                let idx = free_ids.len();
                free_index.insert(c.id, idx);
                free_ids.push(c.id);
                free_poses.push(p3);
            } else {
                fixed_poses.insert(c.id, p3);
            }
        }
        let n_vars = free_ids.len() * 6;

        // 2. Real SE(3) Quaternion Tangent-Space Levenberg-Marquardt Jacobian Constraint Solver
        // Characteristic length L_CHAR scales angular residuals (rad) into mm-equivalent units
        // for well-conditioned least-squares solves without mixing units in diagnostics.
        const L_CHAR_MM: f64 = 50.0;
        let active_mates: Vec<&AssemblyMate> = self
            .mates
            .iter()
            .filter(|m| {
                !m.suppressed && pos.contains_key(&m.comp_a) && pos.contains_key(&m.comp_b)
            })
            .collect();

        let eval_pose = |poses: &[Pose3D], cid: ComponentId| -> Pose3D {
            if let Some(&k) = free_index.get(&cid) {
                poses[k]
            } else {
                fixed_poses[&cid]
            }
        };

        struct ResidualBuf {
            scaled: Vec<f64>,
            raw: Vec<f64>,
            is_ang: Vec<bool>,
        }
        impl ResidualBuf {
            fn lin(&mut self, v_mm: f64) {
                self.scaled.push(v_mm);
                self.raw.push(v_mm);
                self.is_ang.push(false);
            }
            fn ang(&mut self, v_rad: f64) {
                self.scaled.push(v_rad * L_CHAR_MM);
                self.raw.push(v_rad);
                self.is_ang.push(true);
            }
        }

        // Returns (scaled_residuals, raw_residuals, is_angular_rad, mate_spans)
        let eval_residuals = |poses: &[Pose3D]| -> (Vec<f64>, Vec<f64>, Vec<bool>, Vec<(usize, usize)>) {
            let mut buf = ResidualBuf {
                scaled: Vec::new(),
                raw: Vec::new(),
                is_ang: Vec::new(),
            };
            let mut spans = Vec::with_capacity(active_mates.len());

            for mate in &active_mates {
                let start = buf.scaled.len();
                let pa_pose = eval_pose(poses, mate.comp_a);
                let pb_pose = eval_pose(poses, mate.comp_b);

                let default_axis = match &mate.kind {
                    MateKind::Rigid { .. } => [0.0, 1.0, 0.0],
                    MateKind::Coincident { axis, .. }
                    | MateKind::Concentric { axis }
                    | MateKind::Distance { axis, .. }
                    | MateKind::Revolute { axis, .. }
                    | MateKind::Slider { axis, .. }
                    | MateKind::Parallel { axis }
                    | MateKind::Perpendicular { axis }
                    | MateKind::Angle { axis, .. }
                    | MateKind::LimitDistance { axis, .. }
                    | MateKind::GearRatio { axis, .. } => axis.unit_vec(),
                };
                let anc_a = mate
                    .anchor_a
                    .unwrap_or(MateAnchor::new([0.0; 3], default_axis));
                let anc_b = mate
                    .anchor_b
                    .unwrap_or(MateAnchor::new([0.0; 3], default_axis));

                // Transform local anchor points & unit axes into world space via exact SO(3) quaternions
                let wa_p = v3_add(pa_pose.t, pa_pose.q.rot_vec(anc_a.origin_mm));
                let wb_p = v3_add(pb_pose.t, pb_pose.q.rot_vec(anc_b.origin_mm));
                let wa_n = v3_norm(pa_pose.q.rot_vec(anc_a.axis));
                let wb_n = v3_norm(pb_pose.q.rot_vec(anc_b.axis));
                let (ua, va) = ortho_basis(wa_n);
                let dp = v3_sub(wb_p, wa_p);

                match &mate.kind {
                    MateKind::Rigid { offset_mm } => {
                        let target = v3_add(wa_p, pa_pose.q.rot_vec(*offset_mm));
                        let err_p = v3_sub(wb_p, target);
                        for k in 0..3 {
                            buf.lin(err_p[k]);
                        }
                        let q_rel = pa_pose.q.conjugate().mul(pb_pose.q);
                        let rv = q_rel.to_rotvec();
                        for k in 0..3 {
                            buf.ang(rv[k]);
                        }
                    }
                    MateKind::Coincident { offset_mm, .. } => {
                        buf.lin(v3_dot(dp, wa_n) - *offset_mm);
                        let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                        buf.ang(ea);
                        buf.ang(eb);
                    }
                    MateKind::Concentric { .. } => {
                        buf.lin(v3_dot(dp, ua));
                        buf.lin(v3_dot(dp, va));
                        let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                        buf.ang(ea);
                        buf.ang(eb);
                    }
                    MateKind::Distance { distance_mm, .. } => {
                        buf.lin(v3_dot(dp, wa_n) - *distance_mm);
                    }
                    MateKind::Revolute { axial_offset_mm, .. } => {
                        // True Revolute (Hinge) joint: locks all 3 translations + 2 axis tilts = 5 constraints.
                        // Rotation about the mate axis `wa_n` remains FREE (1 rotational DOF).
                        buf.lin(v3_dot(dp, ua));
                        buf.lin(v3_dot(dp, va));
                        buf.lin(v3_dot(dp, wa_n) - *axial_offset_mm);
                        let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                        buf.ang(ea);
                        buf.ang(eb);
                    }
                    MateKind::Slider { angle_deg, .. } => {
                        // True Prismatic (Slider) joint: locks 2 transverse translations + all 3 rotations = 5 constraints.
                        // Translation along the mate axis `wa_n` remains FREE (1 translational DOF).
                        buf.lin(v3_dot(dp, ua));
                        buf.lin(v3_dot(dp, va));
                        let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                        buf.ang(ea);
                        buf.ang(eb);
                        let rel_rad = twist_between_frames(pa_pose.q, anc_a.axis, pb_pose.q, anc_b.axis);
                        buf.ang(wrap_rad(rel_rad - angle_deg.to_radians()));
                    }
                    MateKind::Parallel { .. } => {
                        let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                        buf.ang(ea);
                        buf.ang(eb);
                    }
                    MateKind::Perpendicular { .. } => {
                        buf.ang(v3_dot(wa_n, wb_n).clamp(-1.0, 1.0).asin());
                    }
                    MateKind::Angle { angle_deg, .. } => {
                        let rel_rad = twist_between_frames(pa_pose.q, anc_a.axis, pb_pose.q, anc_b.axis);
                        buf.ang(wrap_rad(rel_rad - angle_deg.to_radians()));
                    }
                    MateKind::LimitDistance { min_mm, max_mm, .. } => {
                        let rel = v3_dot(dp, wa_n);
                        if rel < *min_mm {
                            buf.lin(rel - *min_mm);
                        } else if rel > *max_mm {
                            buf.lin(rel - *max_mm);
                        } else {
                            buf.lin(0.0);
                        }
                    }
                    MateKind::GearRatio { axis, ratio } => {
                        let ax = axis.unit_vec();
                        let ta = twist_between_frames(Quat::IDENTITY, ax, pa_pose.q, ax);
                        let tb = twist_between_frames(Quat::IDENTITY, ax, pb_pose.q, ax);
                        buf.ang(wrap_rad(tb + ta * (*ratio)));
                    }
                }
                spans.push((start, buf.scaled.len() - start));
            }
            (buf.scaled, buf.raw, buf.is_ang, spans)
        };

        let apply_tangent_step = |base: &[Pose3D], dx: &[f64]| -> Vec<Pose3D> {
            let mut out = base.to_vec();
            for k in 0..base.len() {
                out[k].t[0] += dx[6 * k];
                out[k].t[1] += dx[6 * k + 1];
                out[k].t[2] += dx[6 * k + 2];
                // Retract angular step (in rad) onto SO(3) via exponential map
                let w = [
                    dx[6 * k + 3] / L_CHAR_MM,
                    dx[6 * k + 4] / L_CHAR_MM,
                    dx[6 * k + 5] / L_CHAR_MM,
                ];
                out[k].q = Quat::from_rotvec(w).mul(out[k].q).normalized();
            }
            out
        };

        let compute_jacobian = |poses: &[Pose3D], m_rows: usize| -> Vec<f64> {
            let mut jac = vec![0.0_f64; m_rows * n_vars];
            if m_rows == 0 || n_vars == 0 {
                return jac;
            }
            let eps = 1e-6_f64;
            let mut dx = vec![0.0_f64; n_vars];
            for c in 0..n_vars {
                dx[c] = eps;
                let pp = apply_tangent_step(poses, &dx);
                dx[c] = -eps;
                let pm = apply_tangent_step(poses, &dx);
                dx[c] = 0.0;
                let (rp, _, _, _) = eval_residuals(&pp);
                let (rm, _, _, _) = eval_residuals(&pm);
                let inv_2eps = 0.5 / eps;
                for row in 0..m_rows.min(rp.len()).min(rm.len()) {
                    jac[row * n_vars + c] = (rp[row] - rm[row]) * inv_2eps;
                }
            }
            jac
        };

        let mut lambda = 1e-4_f64;
        if n_vars > 0 && !active_mates.is_empty() {
            for _iter in 0..50 {
                let (r_cur, _, _, _) = eval_residuals(&free_poses);
                let m = r_cur.len();
                if m == 0 {
                    break;
                }
                let max_r = r_cur.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
                if max_r < 1e-8 {
                    break;
                }
                let cost_cur: f64 = r_cur.iter().map(|v| v * v).sum();
                let jac = compute_jacobian(&free_poses, m);

                // Form H = J^T J + lambda * I and g = -J^T r
                let mut h_mat = vec![0.0_f64; n_vars * n_vars];
                let mut g_vec = vec![0.0_f64; n_vars];
                for i in 0..n_vars {
                    let mut gs = 0.0;
                    for row in 0..m {
                        gs -= jac[row * n_vars + i] * r_cur[row];
                    }
                    g_vec[i] = gs;
                    for j in i..n_vars {
                        let mut s = 0.0;
                        for row in 0..m {
                            s += jac[row * n_vars + i] * jac[row * n_vars + j];
                        }
                        h_mat[i * n_vars + j] = s;
                        h_mat[j * n_vars + i] = s;
                    }
                    h_mat[i * n_vars + i] += lambda;
                }

                let Some(dq) = solve_dense_linear(&mut h_mat, &mut g_vec, n_vars) else {
                    lambda = (lambda * 10.0).min(1e8);
                    continue;
                };
                let max_dq = dq.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
                if max_dq < 1e-10 {
                    break;
                }

                // Cap single rotational step for global convergence from large initial misorientations
                let mut dq_clamped = dq;
                for k in 0..free_ids.len() {
                    let w_norm = (dq_clamped[6 * k + 3].powi(2)
                        + dq_clamped[6 * k + 4].powi(2)
                        + dq_clamped[6 * k + 5].powi(2))
                    .sqrt()
                        / L_CHAR_MM;
                    if w_norm > 0.7 {
                        let s = 0.7 / w_norm;
                        dq_clamped[6 * k + 3] *= s;
                        dq_clamped[6 * k + 4] *= s;
                        dq_clamped[6 * k + 5] *= s;
                    }
                }

                let poses_try = apply_tangent_step(&free_poses, &dq_clamped);
                let (r_try, _, _, _) = eval_residuals(&poses_try);
                let cost_try: f64 = r_try.iter().map(|v| v * v).sum();
                if cost_try < cost_cur {
                    free_poses = poses_try;
                    lambda = (lambda * 0.3).max(1e-10);
                } else {
                    lambda = (lambda * 5.0).min(1e8);
                }
            }
        }

        // 2b. Jacobian Rank-Based DOF, Redundancy & Separated Linear/Angular Conflict Diagnostics
        let (_r_final_scaled, r_raw_final, is_ang_final, mate_spans) = eval_residuals(&free_poses);
        let m_total = r_raw_final.len();
        let jac_final = compute_jacobian(&free_poses, m_total);

        let mut mate_residual_mm = 0.0_f64;
        let mut mate_angular_residual_deg = 0.0_f64;
        for row in 0..m_total {
            if is_ang_final[row] {
                mate_angular_residual_deg =
                    mate_angular_residual_deg.max(r_raw_final[row].abs().to_degrees());
            } else {
                mate_residual_mm = mate_residual_mm.max(r_raw_final[row].abs());
            }
        }

        // Write solved SE(3) poses back into pos/rot maps (exact Rz*Ry*Rx Euler matching OCCT)
        for (k, &cid) in free_ids.iter().enumerate() {
            pos.insert(cid, free_poses[k].t);
            rot.insert(cid, free_poses[k].q.to_euler_xyz_deg());
        }

        // Filter out strictly-zero inactive rows (e.g. LimitDistance inside valid window) for rank analysis
        let mut active_row_indices: Vec<usize> = Vec::new();
        for row in 0..m_total {
            let row_norm2: f64 = (0..n_vars)
                .map(|c| {
                    let v = jac_final[row * n_vars + c];
                    v * v
                })
                .sum();
            if row_norm2 > 1e-12 {
                active_row_indices.push(row);
            }
        }
        let (jac_rank, null_basis) =
            dense_nullspace_subset(&jac_final, n_vars, &active_row_indices, 1e-6);
        let total_remaining_dof = n_vars.saturating_sub(jac_rank);

        // Per-mate status (Conflicting / Redundant / Satisfied) with separate mm & deg residuals
        let mut mate_diagnostics = Vec::with_capacity(active_mates.len());
        let mut basis_rows: Vec<usize> = Vec::new();
        let mut basis_rank = 0usize;
        let mut any_conflicting = false;
        let mut any_redundant = false;

        for (mi, mate) in active_mates.iter().enumerate() {
            let (start, cnt) = mate_spans[mi];
            let mut m_lin_mm = 0.0_f64;
            let mut m_ang_deg = 0.0_f64;
            for idx in start..start + cnt {
                if is_ang_final[idx] {
                    m_ang_deg = m_ang_deg.max(r_raw_final[idx].abs().to_degrees());
                } else {
                    m_lin_mm = m_lin_mm.max(r_raw_final[idx].abs());
                }
            }

            let mut mate_active_rows = Vec::new();
            for row in start..start + cnt {
                let rn2: f64 = (0..n_vars)
                    .map(|c| {
                        let v = jac_final[row * n_vars + c];
                        v * v
                    })
                    .sum();
                if rn2 > 1e-12 {
                    mate_active_rows.push(row);
                }
            }

            let status = if m_lin_mm > 1e-2 || m_ang_deg > 0.1 {
                any_conflicting = true;
                diagnostics.push(format!(
                    "Konflikt in Verknüpfung '{}': Restfehler {:.3} mm / {:.2}°",
                    mate.name, m_lin_mm, m_ang_deg
                ));
                MateStatus::Conflicting
            } else if !mate_active_rows.is_empty() {
                let mut candidate_rows = basis_rows.clone();
                candidate_rows.extend_from_slice(&mate_active_rows);
                let new_rank = matrix_rank_subset(&jac_final, n_vars, &candidate_rows, 1e-6);
                let expected = basis_rank + mate_active_rows.len();
                basis_rows = candidate_rows;
                basis_rank = new_rank;
                if new_rank < expected {
                    any_redundant = true;
                    diagnostics.push(format!(
                        "Überbestimmt / Redundant: Verknüpfung '{}' fügt keine neuen unabhängigen Zwangsbedingungen hinzu",
                        mate.name
                    ));
                    MateStatus::Redundant
                } else {
                    MateStatus::Satisfied
                }
            } else {
                MateStatus::Satisfied
            };

            mate_diagnostics.push(MateDiagnostic {
                mate_id: mate.id,
                name: mate.name.clone(),
                status,
                residual_mm: m_lin_mm,
                angular_residual_deg: m_ang_deg,
            });
        }

        let solve_status = if any_conflicting {
            AssemblySolveStatus::Inconsistent
        } else if any_redundant || active_row_indices.len() > jac_rank {
            AssemblySolveStatus::OverConstrained
        } else if total_remaining_dof == 0 {
            AssemblySolveStatus::FullyConstrained
        } else {
            AssemblySolveStatus::UnderConstrained
        };

        // Per-component remaining DOF via projection of the global Jacobian right-nullspace
        // ker(J) onto each component's 6 tangent coordinates: dim(pi_k(ker(J))) = rank(N_k).
        // Unlike local 6-column block rank, this correctly detects floating/ungrounded rigid
        // chains (e.g. two unfixed rigidly-mated parts each have 6 remaining DOF, not 0).
        let mut dof_status = HashMap::new();
        let d_null = null_basis.len();
        for c in &self.components {
            let st = if c.fixed {
                ComponentDofStatus::Fixed
            } else if let Some(&k) = free_index.get(&c.id) {
                if d_null == 0 {
                    ComponentDofStatus::FullyConstrained
                } else {
                    let mut sub = vec![0.0_f64; 6 * d_null];
                    for (j, vec_j) in null_basis.iter().enumerate() {
                        for r in 0..6 {
                            sub[r * d_null + j] = vec_j[6 * k + r];
                        }
                    }
                    let comp_dof = dense_rank(sub, 6, d_null, 1e-6);
                    if comp_dof == 0 {
                        ComponentDofStatus::FullyConstrained
                    } else {
                        ComponentDofStatus::UnderConstrained(comp_dof.min(6) as u8)
                    }
                }
            } else {
                ComponentDofStatus::UnderConstrained(6)
            };
            dof_status.insert(c.id, st);
        }

        // 3. Build local B-Rep solids and apply solved + exploded transforms
        struct BuiltComp {
            id: ComponentId,
            name: String,
            part_number: String,
            material_name: String,
            color: [f32; 3],
            translation: [f64; 3],
            rotation: [f64; 3],
            mass_grams: f64,
            volume_mm3: f64,
            center_of_mass: [f64; 3],
            bbox_min: [f64; 3],
            bbox_max: [f64; 3],
            sub_bom: Option<Vec<BomItem>>,
            solid: BrepSolid,
            display_solid: BrepSolid,
        }

        let mut built: Vec<BuiltComp> = Vec::new();
        let active_count = self.components.iter().filter(|c| !c.suppressed).count();
        let exp_f = self.exploded_factor.clamp(0.0, 2.5);

        for (ord, comp) in self.components.iter().enumerate() {
            if comp.suppressed {
                continue;
            }
            let (local_solid_opt, mat_kind, sub_override) = match &comp.source {
                ComponentSource::EmbeddedPart(part) => {
                    let out = part.rebuild(linear_deflection);
                    for d in &out.diagnostics {
                        diagnostics.push(format!("{}: {}", comp.name, d.message));
                    }
                    (out.solid, part.material, None)
                }
                ComponentSource::StepFile { path } => match BrepSolid::import_step(path) {
                    Ok(s) => (Some(s), MaterialKind::AlloySteel42CrMo4, None),
                    Err(e) => {
                        diagnostics.push(format!("{}: STEP-Import fehlgeschlagen ({})", comp.name, e));
                        (None, MaterialKind::AlloySteel42CrMo4, None)
                    }
                },
                ComponentSource::SubAssembly(sub) => {
                    let sub_out = sub.solve_and_build(linear_deflection);
                    for d in sub_out.diagnostics {
                        diagnostics.push(format!("{} > {}", comp.name, d));
                    }
                    let sub_vol_mm3: f64 = sub_out
                        .bom
                        .iter()
                        .map(|b| b.volume_cm3 * (b.quantity as f64) * 1000.0)
                        .sum();
                    (
                        sub_out.compound_solid,
                        MaterialKind::AlloySteel42CrMo4,
                        Some((
                            sub_out.total_mass_grams,
                            sub_out.center_of_gravity_mm,
                            sub_vol_mm3,
                            sub_out.bom,
                        )),
                    )
                }
            };
            let Some(local_solid) = local_solid_opt else {
                continue;
            };
            let p = *pos.get(&comp.id).unwrap_or(&comp.translation_mm);
            let r = *rot.get(&comp.id).unwrap_or(&comp.rotation_deg);
            let assembled = match local_solid.transformed(p, r) {
                Ok(s) => s,
                Err(e) => {
                    diagnostics.push(format!("{}: Transformation fehlgeschlagen ({})", comp.name, e));
                    continue;
                }
            };
            let mp = assembled.mass_properties();
            let (mass_grams, volume_mm3, center_of_mass, sub_bom) =
                if let Some((sub_mass, sub_cog_local, sub_vol, sbom)) = sub_override {
                    let world_cog = if sub_mass > 1e-6 {
                        v3_add(p, Quat::from_euler_xyz_deg(r).rot_vec(sub_cog_local))
                    } else {
                        mp.center_of_mass
                    };
                    let vol = if sub_vol > 0.0 { sub_vol } else { mp.volume_mm3 };
                    (sub_mass, vol, world_cog, Some(sbom))
                } else {
                    let mg = (mp.volume_mm3 / 1000.0) * mat_kind.density_g_cm3();
                    (mg, mp.volume_mm3, mp.center_of_mass, None)
                };

            // Exploded displacement along spindle Y axis relative to fixed anchor
            let display_p = if exp_f > 1e-4 && !comp.fixed {
                let sign = if p[1] >= 0.0 { 1.0 } else { -1.0 };
                let rank = if active_count > 1 {
                    (ord as f64) * 28.0
                } else {
                    0.0
                };
                [p[0], p[1] + sign * exp_f * (22.0 + rank), p[2]]
            } else {
                p
            };
            let display_solid = if exp_f > 1e-4 && !comp.fixed {
                local_solid
                    .transformed(display_p, r)
                    .unwrap_or_else(|_| assembled.deep_copy().expect("copy"))
            } else {
                assembled.deep_copy().expect("copy")
            };

            built.push(BuiltComp {
                id: comp.id,
                name: comp.name.clone(),
                part_number: comp.part_number.clone(),
                material_name: mat_kind.name().to_string(),
                color: comp.color,
                translation: display_p,
                rotation: r,
                mass_grams,
                volume_mm3,
                center_of_mass,
                bbox_min: mp.bbox_min,
                bbox_max: mp.bbox_max,
                sub_bom,
                solid: assembled,
                display_solid,
            });
        }

        // 4. Pairwise Collision Check with fast AABB broadphase pre-filter before OCCT narrowphase
        const BROADPHASE_MARGIN_MM: f64 = 1e-3;
        let mut collisions = Vec::new();
        let mut interfering_ids: HashMap<ComponentId, bool> = HashMap::new();
        for i in 0..built.len() {
            for j in (i + 1)..built.len() {
                let (aabb_dist, pa, pb) = aabb_closest_points(
                    built[i].bbox_min,
                    built[i].bbox_max,
                    built[j].bbox_min,
                    built[j].bbox_max,
                );
                let rep = if aabb_dist > BROADPHASE_MARGIN_MM {
                    // Disjoint AABBs cannot collide: skip expensive OCCT narrowphase check.
                    CollisionReport {
                        min_distance_mm: aabb_dist,
                        interferes: false,
                        interference_volume_mm3: 0.0,
                        point_a: pa,
                        point_b: pb,
                    }
                } else {
                    built[i].solid.check_collision(&built[j].solid)
                };
                if rep.interferes {
                    interfering_ids.insert(built[i].id, true);
                    interfering_ids.insert(built[j].id, true);
                }
                collisions.push(AssemblyCollision {
                    comp_a_id: built[i].id,
                    comp_a_name: built[i].name.clone(),
                    comp_b_id: built[j].id,
                    comp_b_name: built[j].name.clone(),
                    report: rep,
                });
            }
        }

        // 5. Build combined assembled STEP compound (non-exploded), assembly CoG, clearance & render meshes
        let mut compound_solid: Option<BrepSolid> = None;
        let mut render_components = Vec::with_capacity(built.len());
        let mut total_mass_grams = 0.0;
        let mut cog_accum = [0.0_f64; 3];
        for b in &built {
            total_mass_grams += b.mass_grams;
            cog_accum[0] += b.center_of_mass[0] * b.mass_grams;
            cog_accum[1] += b.center_of_mass[1] * b.mass_grams;
            cog_accum[2] += b.center_of_mass[2] * b.mass_grams;
            compound_solid = match compound_solid {
                None => b.solid.deep_copy().ok(),
                Some(acc) => acc.combine_compound(&b.solid).ok().or(Some(acc)),
            };
            let mesh = b.display_solid.tessellate(linear_deflection, 0.25);
            render_components.push(ComponentRenderData {
                id: b.id,
                name: b.name.clone(),
                part_number: b.part_number.clone(),
                color: b.color,
                translation_mm: b.translation,
                rotation_deg: b.rotation,
                mass_grams: b.mass_grams,
                volume_mm3: b.volume_mm3,
                interferes: *interfering_ids.get(&b.id).unwrap_or(&false),
                mesh,
            });
        }
        let center_of_gravity_mm = if total_mass_grams > 1e-6 {
            [
                cog_accum[0] / total_mass_grams,
                cog_accum[1] / total_mass_grams,
                cog_accum[2] / total_mass_grams,
            ]
        } else {
            [0.0; 3]
        };
        let min_clearance_mm = collisions
            .iter()
            .filter(|c| !c.report.interferes)
            .map(|c| c.report.min_distance_mm)
            .reduce(f64::min);

        // 6. Recursive Bill of Materials (BOM): expands SubAssembly children with true materials & masses
        let mut bom_order: Vec<(String, String, String)> = Vec::new();
        let mut bom_map: HashMap<(String, String, String), (usize, f64, f64)> = HashMap::new();
        for b in &built {
            if let Some(ref sub_items) = b.sub_bom {
                for item in sub_items {
                    let key = (
                        item.part_number.clone(),
                        item.name.clone(),
                        item.material.clone(),
                    );
                    if !bom_map.contains_key(&key) {
                        bom_order.push(key.clone());
                    }
                    let entry = bom_map
                        .entry(key)
                        .or_insert((0, item.unit_mass_grams, item.volume_cm3));
                    entry.0 += item.quantity;
                }
            } else {
                let key = (b.part_number.clone(), b.name.clone(), b.material_name.clone());
                if !bom_map.contains_key(&key) {
                    bom_order.push(key.clone());
                }
                let entry = bom_map
                    .entry(key)
                    .or_insert((0, b.mass_grams, b.volume_mm3 / 1000.0));
                entry.0 += 1;
            }
        }
        let bom: Vec<BomItem> = bom_order
            .into_iter()
            .enumerate()
            .map(|(i, key)| {
                let (qty, unit_m, vol_cm3) = bom_map[&key];
                BomItem {
                    item_no: i + 1,
                    part_number: key.0,
                    name: key.1,
                    material: key.2,
                    quantity: qty,
                    unit_mass_grams: unit_m,
                    total_mass_grams: unit_m * (qty as f64),
                    volume_cm3: vol_cm3,
                }
            })
            .collect();

        AssemblyBuildOutput {
            components: render_components,
            collisions,
            bom,
            total_mass_grams,
            center_of_gravity_mm,
            min_clearance_mm,
            solve_status,
            total_remaining_dof,
            dof_status,
            mate_diagnostics,
            mate_residual_mm,
            mate_angular_residual_deg,
            compound_solid,
            diagnostics,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        }
    }
}

/// Dense Gaussian elimination with partial pivoting for small N x N normal equations.
#[derive(Debug, Clone, Copy)]
struct Pose3D {
    t: [f64; 3],
    q: Quat,
}

#[derive(Debug, Clone, Copy)]
struct Quat {
    w: f64,
    x: f64,
    y: f64,
    z: f64,
}

impl Quat {
    const IDENTITY: Self = Self {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    fn normalized(self) -> Self {
        let n = (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt();
        if n < 1e-15 {
            Self::IDENTITY
        } else {
            Self {
                w: self.w / n,
                x: self.x / n,
                y: self.y / n,
                z: self.z / n,
            }
        }
    }

    fn conjugate(self) -> Self {
        Self {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    fn mul(self, o: Self) -> Self {
        Self {
            w: self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
            x: self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            y: self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            z: self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
        }
    }

    /// Extrinsic XYZ (`R = Rz(rz) * Ry(ry) * Rx(rx)`) matching OpenCASCADE `transform_shape`.
    fn from_euler_xyz_deg(deg: [f64; 3]) -> Self {
        let (hx, hy, hz) = (
            deg[0].to_radians() * 0.5,
            deg[1].to_radians() * 0.5,
            deg[2].to_radians() * 0.5,
        );
        let qx = Self { w: hx.cos(), x: hx.sin(), y: 0.0, z: 0.0 };
        let qy = Self { w: hy.cos(), x: 0.0, y: hy.sin(), z: 0.0 };
        let qz = Self { w: hz.cos(), x: 0.0, y: 0.0, z: hz.sin() };
        qz.mul(qy).mul(qx).normalized()
    }

    /// Extracts extrinsic XYZ degrees (`R = Rz(rz) * Ry(ry) * Rx(rx)`).
    fn to_euler_xyz_deg(self) -> [f64; 3] {
        let q = self.normalized();
        let sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
        let cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
        let rx = sinr_cosp.atan2(cosr_cosp);

        let sinp = (2.0 * (q.w * q.y - q.z * q.x)).clamp(-1.0, 1.0);
        let ry = sinp.asin();

        let siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        let cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        let rz = siny_cosp.atan2(cosy_cosp);
        [rx.to_degrees(), ry.to_degrees(), rz.to_degrees()]
    }

    fn from_rotvec(w: [f64; 3]) -> Self {
        let theta = (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt();
        if theta < 1e-12 {
            Self {
                w: 1.0,
                x: 0.5 * w[0],
                y: 0.5 * w[1],
                z: 0.5 * w[2],
            }
            .normalized()
        } else {
            let s = (0.5 * theta).sin() / theta;
            Self {
                w: (0.5 * theta).cos(),
                x: w[0] * s,
                y: w[1] * s,
                z: w[2] * s,
            }
            .normalized()
        }
    }

    fn to_rotvec(self) -> [f64; 3] {
        let mut q = self.normalized();
        if q.w < 0.0 {
            q.w = -q.w;
            q.x = -q.x;
            q.y = -q.y;
            q.z = -q.z;
        }
        let vnorm = (q.x * q.x + q.y * q.y + q.z * q.z).sqrt();
        if vnorm < 1e-12 {
            [2.0 * q.x, 2.0 * q.y, 2.0 * q.z]
        } else {
            let theta = 2.0 * vnorm.atan2(q.w);
            let k = theta / vnorm;
            [q.x * k, q.y * k, q.z * k]
        }
    }

    fn rot_vec(self, v: [f64; 3]) -> [f64; 3] {
        let u = [self.x, self.y, self.z];
        let uv = v3_cross(u, v);
        let uuv = v3_cross(u, uv);
        [
            v[0] + 2.0 * (self.w * uv[0] + uuv[0]),
            v[1] + 2.0 * (self.w * uv[1] + uuv[1]),
            v[2] + 2.0 * (self.w * uv[2] + uuv[2]),
        ]
    }
}

fn v3_add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn v3_sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn v3_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn v3_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn v3_norm(a: [f64; 3]) -> [f64; 3] {
    let n = v3_dot(a, a).sqrt();
    if n < 1e-12 {
        [0.0, 1.0, 0.0]
    } else {
        [a[0] / n, a[1] / n, a[2] / n]
    }
}

fn ortho_basis(n: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let helper = if n[0].abs() < 0.8 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = v3_norm(v3_cross(n, helper));
    let v = v3_cross(n, u);
    (u, v)
}

fn wrap_rad(mut a: f64) -> f64 {
    while a > std::f64::consts::PI {
        a -= std::f64::consts::TAU;
    }
    while a < -std::f64::consts::PI {
        a += std::f64::consts::TAU;
    }
    a
}

/// Geodesic 2D axis-alignment residual (in radians) projecting the exact minimal rotation vector
/// from `wa_n` to `wb_n` onto the tangent basis `(ua, va)`.
/// Equals `[0, 0]` IF AND ONLY IF `wb_n == +wa_n` (never vanishes at the 180-deg inverted state!).
fn axis_align_err(wa_n: [f64; 3], wb_n: [f64; 3], ua: [f64; 3], va: [f64; 3]) -> [f64; 2] {
    let c = v3_cross(wa_n, wb_n);
    let sin_t = v3_dot(c, c).sqrt();
    let cos_t = v3_dot(wa_n, wb_n).clamp(-1.0, 1.0);
    if sin_t > 1e-8 {
        let theta = sin_t.atan2(cos_t);
        let scale = theta / sin_t;
        let rv = [c[0] * scale, c[1] * scale, c[2] * scale];
        [v3_dot(rv, ua), v3_dot(rv, va)]
    } else if cos_t >= 0.0 {
        [0.0, 0.0]
    } else {
        // Exact 180-degree antiparallel inversion: non-zero pi residual breaks the saddle point
        [std::f64::consts::PI, 0.0]
    }
}

/// Signed twist angle (radians) of body B's local anchor tangent relative to body A's local anchor
/// tangent projected perpendicular to world axis `wa_n = qa * local_ax_a`.
/// Works cleanly even when `local_ax_a != local_ax_b` and at arbitrary 3D orientations.
fn twist_between_frames(qa: Quat, local_ax_a: [f64; 3], qb: Quat, local_ax_b: [f64; 3]) -> f64 {
    let ax_a = v3_norm(local_ax_a);
    let ax_b = v3_norm(local_ax_b);
    let (ref_a, _) = ortho_basis(ax_a);
    let (ref_b, _) = ortho_basis(ax_b);
    let wa_n = v3_norm(qa.rot_vec(ax_a));
    let ta = v3_norm(qa.rot_vec(ref_a));
    let tb_raw = qb.rot_vec(ref_b);
    let dot_n = v3_dot(tb_raw, wa_n);
    let tb_proj = [
        tb_raw[0] - dot_n * wa_n[0],
        tb_raw[1] - dot_n * wa_n[1],
        tb_raw[2] - dot_n * wa_n[2],
    ];
    let tb_norm = v3_dot(tb_proj, tb_proj).sqrt();
    if tb_norm < 1e-9 {
        return 0.0;
    }
    let tb = [tb_proj[0] / tb_norm, tb_proj[1] / tb_norm, tb_proj[2] / tb_norm];
    let sin_a = v3_dot(wa_n, v3_cross(ta, tb));
    let cos_a = v3_dot(ta, tb);
    sin_a.atan2(cos_a)
}

fn solve_dense_linear(a: &mut [f64], b: &mut [f64], n: usize) -> Option<Vec<f64>> {
    for col in 0..n {
        let mut pivot_row = col;
        let mut max_val = a[col * n + col].abs();
        for r in (col + 1)..n {
            let v = a[r * n + col].abs();
            if v > max_val {
                max_val = v;
                pivot_row = r;
            }
        }
        if max_val < 1e-14 {
            return None;
        }
        if pivot_row != col {
            for k in col..n {
                a.swap(col * n + k, pivot_row * n + k);
            }
            b.swap(col, pivot_row);
        }
        let piv = a[col * n + col];
        for r in (col + 1)..n {
            let factor = a[r * n + col] / piv;
            if factor.abs() < 1e-18 {
                continue;
            }
            for k in col..n {
                a[r * n + k] -= factor * a[col * n + k];
            }
            b[r] -= factor * b[col];
        }
    }
    let mut x = vec![0.0_f64; n];
    for i in (0..n).rev() {
        let mut sum = b[i];
        for k in (i + 1)..n {
            sum -= a[i * n + k] * x[k];
        }
        x[i] = sum / a[i * n + i];
    }
    Some(x)
}

/// Computes exact numerical rank of a row-subset matrix using Gaussian/Householder elimination with complete pivoting.
fn dense_rank(mut mat: Vec<f64>, rows: usize, cols: usize, tol: f64) -> usize {
    if rows == 0 || cols == 0 {
        return 0;
    }
    let mut rank = 0usize;
    let limit = rows.min(cols);
    for step in 0..limit {
        // Complete pivoting over submatrix [step..rows, step..cols]
        let mut best_r = step;
        let mut best_c = step;
        let mut best_v = 0.0_f64;
        for r in step..rows {
            for c in step..cols {
                let v = mat[r * cols + c].abs();
                if v > best_v {
                    best_v = v;
                    best_r = r;
                    best_c = c;
                }
            }
        }
        if best_v <= tol {
            break;
        }
        if best_r != step {
            for c in step..cols {
                mat.swap(step * cols + c, best_r * cols + c);
            }
        }
        if best_c != step {
            for r in 0..rows {
                mat.swap(r * cols + step, r * cols + best_c);
            }
        }
        let piv = mat[step * cols + step];
        for r in (step + 1)..rows {
            let f = mat[r * cols + step] / piv;
            if f.abs() < 1e-18 {
                continue;
            }
            for c in step..cols {
                mat[r * cols + c] -= f * mat[step * cols + c];
            }
        }
        rank += 1;
    }
    rank
}

fn matrix_rank_subset(jac: &[f64], n_cols: usize, rows: &[usize], tol: f64) -> usize {
    if rows.is_empty() || n_cols == 0 {
        return 0;
    }
    let mut sub = Vec::with_capacity(rows.len() * n_cols);
    for &r in rows {
        sub.extend_from_slice(&jac[r * n_cols..(r + 1) * n_cols]);
    }
    dense_rank(sub, rows.len(), n_cols, tol)
}

/// Computes exact minimum Euclidean distance and closest boundary points between two AABBs.
fn aabb_closest_points(
    a_min: [f64; 3],
    a_max: [f64; 3],
    b_min: [f64; 3],
    b_max: [f64; 3],
) -> (f64, [f64; 3], [f64; 3]) {
    let mut pa = [0.0_f64; 3];
    let mut pb = [0.0_f64; 3];
    let mut d2 = 0.0_f64;
    for k in 0..3 {
        if a_max[k] < b_min[k] {
            pa[k] = a_max[k];
            pb[k] = b_min[k];
            let g = b_min[k] - a_max[k];
            d2 += g * g;
        } else if b_max[k] < a_min[k] {
            pa[k] = a_min[k];
            pb[k] = b_max[k];
            let g = a_min[k] - b_max[k];
            d2 += g * g;
        } else {
            let mid = 0.5 * (a_min[k].max(b_min[k]) + a_max[k].min(b_max[k]));
            pa[k] = mid;
            pb[k] = mid;
        }
    }
    (d2.sqrt(), pa, pb)
}

/// Computes `(rank, null_basis)` of a row-subset of `jac` via Gauss-Jordan RREF with complete pivoting.
/// Each vector in `null_basis` has length `n_cols` and satisfies `J_sub * v = 0`.
fn dense_nullspace_subset(
    jac: &[f64],
    n_cols: usize,
    rows: &[usize],
    tol: f64,
) -> (usize, Vec<Vec<f64>>) {
    if n_cols == 0 {
        return (0, Vec::new());
    }
    let m = rows.len();
    if m == 0 {
        let mut basis = Vec::with_capacity(n_cols);
        for c in 0..n_cols {
            let mut v = vec![0.0_f64; n_cols];
            v[c] = 1.0;
            basis.push(v);
        }
        return (0, basis);
    }

    let mut mat = Vec::with_capacity(m * n_cols);
    for &r in rows {
        mat.extend_from_slice(&jac[r * n_cols..(r + 1) * n_cols]);
    }
    let mut col_perm: Vec<usize> = (0..n_cols).collect();
    let mut rank = 0usize;
    let limit = m.min(n_cols);

    for step in 0..limit {
        let mut best_r = step;
        let mut best_c = step;
        let mut best_v = 0.0_f64;
        for r in step..m {
            for c in step..n_cols {
                let v = mat[r * n_cols + c].abs();
                if v > best_v {
                    best_v = v;
                    best_r = r;
                    best_c = c;
                }
            }
        }
        if best_v <= tol {
            break;
        }
        if best_r != step {
            for c in 0..n_cols {
                mat.swap(step * n_cols + c, best_r * n_cols + c);
            }
        }
        if best_c != step {
            for r in 0..m {
                mat.swap(r * n_cols + step, r * n_cols + best_c);
            }
            col_perm.swap(step, best_c);
        }

        let piv = mat[step * n_cols + step];
        for c in step..n_cols {
            mat[step * n_cols + c] /= piv;
        }
        for r in 0..m {
            if r == step {
                continue;
            }
            let f = mat[r * n_cols + step];
            if f.abs() < 1e-18 {
                continue;
            }
            for c in step..n_cols {
                mat[r * n_cols + c] -= f * mat[step * n_cols + c];
            }
        }
        rank += 1;
    }

    let mut basis = Vec::with_capacity(n_cols.saturating_sub(rank));
    for free_c in rank..n_cols {
        let mut v = vec![0.0_f64; n_cols];
        v[col_perm[free_c]] = 1.0;
        for p in 0..rank {
            v[col_perm[p]] = -mat[p * n_cols + free_c];
        }
        basis.push(v);
    }
    (rank, basis)
}

pub fn bom_to_csv(bom: &[BomItem]) -> String {
    let mut out = String::from("Pos;Artikelnummer;Benennung;Werkstoff;Menge;Einzelmasse_g;Gesamtmasse_g;Volumen_cm3\n");
    for row in bom {
        out.push_str(&format!(
            "{};{};{};{};{};{:.1};{:.1};{:.2}\n",
            row.item_no,
            row.part_number,
            row.name,
            row.material,
            row.quantity,
            row.unit_mass_grams,
            row.total_mass_grams,
            row.volume_cm3
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sample_chuck_assembly_builds_without_collision_and_generates_bom() {
        let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        let out = asm.solve_and_build(0.25);
        assert_eq!(out.components.len(), 4);
        assert_eq!(out.bom.len(), 4);
        assert!(out.total_mass_grams > 1000.0);
        let hits: Vec<_> = out.collisions.iter().filter(|c| c.report.interferes).collect();
        assert!(hits.is_empty(), "expected 0 collisions in default assembly, got: {:?}", hits);
        assert!(out.compound_solid.is_some());
        let csv = bom_to_csv(&out.bom);
        assert!(csv.contains("HB-1001-DN110"));
    }

    #[test]
    fn mate_collision_detected_when_components_overlap() {
        let mut asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        // Force collet down into flange so they overlap volumetrically
        for m in &mut asm.mates {
            if let MateKind::Distance { distance_mm, .. } = &mut m.kind {
                if *distance_mm > 20.0 {
                    *distance_mm = 10.0;
                }
            }
        }
        let out = asm.solve_and_build(0.3);
        let hits: Vec<_> = out.collisions.iter().filter(|c| c.report.interferes).collect();
        assert!(!hits.is_empty(), "expected volumetric collision when collet overlaps flange");
        assert!(hits[0].report.interference_volume_mm3 > 100.0);
    }

    #[test]
    fn hcasm_json_roundtrip_and_exploded_view() {
        let mut asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        asm.exploded_factor = 1.0;
        let json = serde_json::to_string(&asm).unwrap();
        let loaded = AssemblyDocument::from_json_str(&json).unwrap();
        assert_eq!(loaded.components.len(), 4);
        assert_eq!(loaded.mates.len(), 5);
        let out = loaded.solve_and_build(0.3);
        // Collet should be exploded higher than its assembled Y=36.5
        assert!(out.components[1].translation_mm[1] > 50.0);
    }

    #[test]
    fn subassembly_limit_gear_mates_clearance_and_cog() {
        let mut sub = AssemblyDocument::empty("SubSpindle");
        let base_part = PartDocument::sample_hainbuch_flange();
        sub.add_part_component("FlanschSub", "SUB-01", base_part.clone(), [0.0, 0.0, 0.0], [0.0; 3], true, [0.7, 0.7, 0.75]);

        let mut top = AssemblyDocument::empty("TopMachine");
        let c1 = top.add_subassembly_component("SpindelBaugruppe", "ASM-100", sub, [0.0, 0.0, 0.0], [0.0; 3], true, [0.7, 0.7, 0.75]);
        let c2 = top.add_part_component("Gegenstueck", "PRT-200", base_part, [0.0, 200.0, 0.0], [0.0; 3], false, [0.8, 0.2, 0.2]);
        top.add_mate("LimitY", c1, c2, MateKind::LimitDistance { axis: MateAxis::Y, min_mm: 70.0, max_mm: 120.0 });
        top.add_mate("GearY", c1, c2, MateKind::GearRatio { axis: MateAxis::Y, ratio: 2.0 });

        let out = top.solve_and_build(0.35);
        assert_eq!(out.components.len(), 2);
        assert!(out.mate_residual_mm < 1e-4);
        assert!((out.components[1].translation_mm[1] - 120.0).abs() < 1e-3);
        assert!(out.min_clearance_mm.unwrap_or(0.0) > 10.0);
        assert!(out.center_of_gravity_mm[1] > 40.0);
        assert_eq!(out.dof_status.get(&c1), Some(&ComponentDofStatus::Fixed));
    }

    #[test]
    fn jacobian_solver_detects_redundant_and_conflicting_mates_with_true_dof() {
        let base_part = PartDocument::sample_hainbuch_flange();

        // Case 1: TWO duplicate Coincident(Y) mates MUST NOT falsely report 0 remaining DOF!
        // Rank of two identical Coincident(Y) mates is 3 -> remaining DOF = 3, status = OverConstrained.
        let mut red_asm = AssemblyDocument::empty("RedundantTest");
        let a = red_asm.add_part_component("Base", "A", base_part.clone(), [0.0; 3], [0.0; 3], true, [0.7; 3]);
        let b = red_asm.add_part_component("PartB", "B", base_part.clone(), [10.0, 50.0, 0.0], [5.0, 0.0, 0.0], false, [0.8; 3]);
        red_asm.add_mate("Coinc1", a, b, MateKind::Coincident { axis: MateAxis::Y, offset_mm: 20.0 });
        red_asm.add_mate("Coinc2_Dup", a, b, MateKind::Coincident { axis: MateAxis::Y, offset_mm: 20.0 });
        let out_red = red_asm.solve_and_build(0.4);
        assert_eq!(out_red.solve_status, AssemblySolveStatus::OverConstrained);
        assert_eq!(out_red.total_remaining_dof, 3, "duplicate Coincident(Y) must leave 3 DOF, not 0");
        assert_eq!(out_red.dof_status.get(&b), Some(&ComponentDofStatus::UnderConstrained(3)));
        assert_eq!(out_red.mate_diagnostics[0].status, MateStatus::Satisfied);
        assert_eq!(out_red.mate_diagnostics[1].status, MateStatus::Redundant);
        assert!(out_red.mate_residual_mm < 1e-4);

        // Case 2: Conflicting Distance(Y, 40) + Distance(Y, 80) MUST report Inconsistent + Conflicting mates!
        let mut conf_asm = AssemblyDocument::empty("ConflictTest");
        let ca = conf_asm.add_part_component("Base", "A", base_part.clone(), [0.0; 3], [0.0; 3], true, [0.7; 3]);
        let cb = conf_asm.add_part_component("PartB", "B", base_part, [0.0, 50.0, 0.0], [0.0; 3], false, [0.8; 3]);
        conf_asm.add_mate("Dist40", ca, cb, MateKind::Distance { axis: MateAxis::Y, distance_mm: 40.0 });
        conf_asm.add_mate("Dist80", ca, cb, MateKind::Distance { axis: MateAxis::Y, distance_mm: 80.0 });
        let out_conf = conf_asm.solve_and_build(0.4);
        assert_eq!(out_conf.solve_status, AssemblySolveStatus::Inconsistent);
        assert!(out_conf.mate_residual_mm > 15.0);
        assert!(out_conf.mate_diagnostics.iter().all(|d| d.status == MateStatus::Conflicting));
    }

    #[test]
    fn geometric_3d_local_frame_mates_align_rotated_anchors_and_separate_residuals() {
        let base_part = PartDocument::sample_hainbuch_flange();
        let mut asm = AssemblyDocument::empty("Rotated3DMateTest");
        let rot_a = [30.0, 10.0, 45.0];
        let a = asm.add_part_component("TiltedBase", "A", base_part.clone(), [15.0, -5.0, 8.0], rot_a, true, [0.7; 3]);
        let b = asm.add_part_component("FreeSpindle", "B", base_part, [80.0, -40.0, 50.0], [20.0, -35.0, 15.0], false, [0.8; 3]);

        let anc_a = MateAnchor::new([10.0, 20.0, 5.0], [0.0, 1.0, 0.0]);
        let anc_b = MateAnchor::new([0.0, -15.0, 0.0], [0.0, 1.0, 0.0]);
        asm.add_geometric_mate("GeoConcentric", a, b, MateKind::Concentric { axis: MateAxis::Y }, Some(anc_a), Some(anc_b));
        asm.add_geometric_mate("GeoDist12", a, b, MateKind::Distance { axis: MateAxis::Y, distance_mm: 12.0 }, Some(anc_a), Some(anc_b));

        let out = asm.solve_and_build(0.4);
        assert_eq!(out.solve_status, AssemblySolveStatus::UnderConstrained);
        assert_eq!(out.total_remaining_dof, 1, "expected 1 spin DOF around tilted 3D axis");
        assert!(out.mate_residual_mm < 1e-4, "linear residual too high: {} mm", out.mate_residual_mm);
        assert!(out.mate_angular_residual_deg < 1e-3, "angular residual too high: {} deg", out.mate_angular_residual_deg);

        // Verify exact 3D world-space alignment of the two local anchors
        let qa = Quat::from_euler_xyz_deg(rot_a);
        let qb = Quat::from_euler_xyz_deg(out.components[1].rotation_deg);
        let wa_n = qa.rot_vec(anc_a.axis);
        let wb_n = qb.rot_vec(anc_b.axis);
        assert!((v3_dot(wa_n, wb_n) - 1.0).abs() < 1e-5, "3D axes not aligned");

        let wa_p = v3_add([15.0, -5.0, 8.0], qa.rot_vec(anc_a.origin_mm));
        let wb_p = v3_add(out.components[1].translation_mm, qb.rot_vec(anc_b.origin_mm));
        let sep = v3_sub(wb_p, wa_p);
        let expected_sep = [wa_n[0] * 12.0, wa_n[1] * 12.0, wa_n[2] * 12.0];
        let pos_err = v3_dot(v3_sub(sep, expected_sep), v3_sub(sep, expected_sep)).sqrt();
        assert!(pos_err < 1e-3, "3D anchor offset error: {} mm", pos_err);
    }

    #[test]
    fn revolute_leaves_only_axial_rotation_free_and_slider_leaves_only_axial_translation_free() {
        let base_part = PartDocument::sample_hainbuch_flange();

        // 1. REVOLUTE JOINT: perturb axial Y, transverse X/Z, tilt X/Z, AND spin around Y (37 deg & -112 deg)
        for &spin_deg in &[37.0_f64, -112.0_f64] {
            let mut asm = AssemblyDocument::empty("RevoluteDofTest");
            let a = asm.add_part_component("Base", "A", base_part.clone(), [0.0; 3], [0.0; 3], true, [0.7; 3]);
            let b = asm.add_part_component("Rotor", "B", base_part.clone(), [15.0, 42.0, -9.0], [18.0, spin_deg, -14.0], false, [0.8; 3]);
            asm.add_mate("HingeY", a, b, MateKind::Revolute { axis: MateAxis::Y, axial_offset_mm: 20.0 });
            let out = asm.solve_and_build(0.5);
            assert_eq!(out.solve_status, AssemblySolveStatus::UnderConstrained);
            assert_eq!(out.total_remaining_dof, 1, "Revolute must leave exactly 1 rotational DOF");
            assert!(out.mate_residual_mm < 1e-4);
            assert!(out.mate_angular_residual_deg < 1e-3);
            // Axial position MUST be locked to 20.0 mm, transverse to 0.0 mm
            let p = out.components[1].translation_mm;
            assert!((p[0]).abs() < 1e-3 && (p[1] - 20.0).abs() < 1e-3 && (p[2]).abs() < 1e-3, "Revolute translation not locked: {:?}", p);
            // Verify exact SO(3) axis alignment (zero tilt) and preserved free spin around Y
            // (checked via quaternion invariants rather than Euler branches which flip at |ry|>90 deg!)
            let qb = Quat::from_euler_xyz_deg(out.components[1].rotation_deg);
            let wb_n = qb.rot_vec([0.0, 1.0, 0.0]);
            assert!(wb_n[1] > 0.99999, "Revolute tilt not zeroed: world axis = {:?}", wb_n);
            let solved_spin = twist_between_frames(Quat::IDENTITY, [0.0, 1.0, 0.0], qb, [0.0, 1.0, 0.0]).to_degrees();
            let spin_diff = wrap_rad((solved_spin - spin_deg).to_radians()).to_degrees().abs();
            assert!(spin_diff < 25.0, "Revolute should leave spin free near {spin_deg}, got {solved_spin}");
        }

        // 2. SLIDER (PRISMATIC) JOINT: perturb axial Y (25 mm & 95 mm), transverse X/Z, AND all 3 rotations
        for &slide_y in &[25.0_f64, 95.0_f64] {
            let mut asm = AssemblyDocument::empty("SliderDofTest");
            let a = asm.add_part_component("Rail", "A", base_part.clone(), [0.0; 3], [0.0; 3], true, [0.7; 3]);
            let b = asm.add_part_component("Carriage", "B", base_part.clone(), [12.0, slide_y, -8.0], [15.0, 40.0, -12.0], false, [0.8; 3]);
            asm.add_mate("SlideY", a, b, MateKind::Slider { axis: MateAxis::Y, angle_deg: 0.0 });
            let out = asm.solve_and_build(0.5);
            assert_eq!(out.solve_status, AssemblySolveStatus::UnderConstrained);
            assert_eq!(out.total_remaining_dof, 1, "Slider must leave exactly 1 translational DOF");
            assert!(out.mate_residual_mm < 1e-4);
            assert!(out.mate_angular_residual_deg < 1e-3);
            // Transverse X, Z locked to 0; axial Y MUST stay free at slide_y!
            let p = out.components[1].translation_mm;
            assert!(p[0].abs() < 1e-3 && p[2].abs() < 1e-3, "Slider transverse not locked: {:?}", p);
            assert!((p[1] - slide_y).abs() < 1e-3, "Slider must preserve free axial position {slide_y}, got {}", p[1]);
            // ALL 3 rotations (including axial spin!) MUST be locked to 0 deg!
            let r = out.components[1].rotation_deg;
            assert!(r[0].abs() < 1e-2 && r[1].abs() < 1e-2 && r[2].abs() < 1e-2, "Slider must lock all 3 rotations: {:?}", r);
        }

        // 3. 170-deg INVERTED AXIS MUST ALIGN TO +axis (NEVER CONVERGE TO 180-deg ANTIPARALLEL!)
        let mut inv_asm = AssemblyDocument::empty("InvertedAxisTest");
        let a = inv_asm.add_part_component("Base", "A", base_part.clone(), [0.0; 3], [0.0; 3], true, [0.7; 3]);
        let b = inv_asm.add_part_component("Flipped", "B", base_part.clone(), [0.0, 30.0, 0.0], [170.0, 0.0, 0.0], false, [0.8; 3]);
        inv_asm.add_mate("CoincFlip", a, b, MateKind::Coincident { axis: MateAxis::Y, offset_mm: 10.0 });
        let out_inv = inv_asm.solve_and_build(0.5);
        assert!(out_inv.mate_residual_mm < 1e-3 && out_inv.mate_angular_residual_deg < 0.05);
        let qb = Quat::from_euler_xyz_deg(out_inv.components[1].rotation_deg);
        let wb_n = qb.rot_vec([0.0, 1.0, 0.0]);
        assert!(wb_n[1] > 0.9999, "170-deg flipped body must align to +Y, not -Y! got {:?}", wb_n);

        // 4. MULTIPLE FIXED COMPONENTS CONFLICT DETECTION
        let mut two_fix = AssemblyDocument::empty("TwoFixedConflict");
        let fa = two_fix.add_part_component("FixA", "A", base_part.clone(), [0.0, 0.0, 0.0], [0.0; 3], true, [0.7; 3]);
        let fb = two_fix.add_part_component("FixB", "B", base_part, [0.0, 50.0, 0.0], [0.0; 3], true, [0.8; 3]);
        two_fix.add_mate("ImpossibleDist", fa, fb, MateKind::Distance { axis: MateAxis::Y, distance_mm: 20.0 });
        let out_two = two_fix.solve_and_build(0.5);
        assert_eq!(out_two.solve_status, AssemblySolveStatus::Inconsistent);
        assert!((out_two.mate_residual_mm - 30.0).abs() < 1e-3);
    }

    #[test]
    fn unfixed_rigidly_mated_chain_reports_6_remaining_dof_not_fully_constrained() {
        let mut part = PartDocument::empty("Block");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        let sid = part.push_feature(
            "Sk",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        part.push_feature(
            "Ext",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );

        // Two unfixed parts rigidly mated together -> 6 global floating DOF, NOT FullyConstrained!
        let mut asm = AssemblyDocument::empty("FloatingChain");
        let a = asm.add_part_component("PartA", "A-1", part.clone(), [0.0, 0.0, 0.0], [0.0; 3], false, [0.7; 3]);
        let b = asm.add_part_component("PartB", "B-1", part, [0.0, 15.0, 0.0], [0.0; 3], false, [0.8; 3]);
        asm.add_mate("RigidAB", a, b, MateKind::Rigid { offset_mm: [0.0, 15.0, 0.0] });

        let out = asm.solve_and_build(0.5);
        assert_eq!(out.total_remaining_dof, 6);
        assert_eq!(out.solve_status, AssemblySolveStatus::UnderConstrained);
        assert_eq!(out.dof_status.get(&a), Some(&ComponentDofStatus::UnderConstrained(6)));
        assert_eq!(out.dof_status.get(&b), Some(&ComponentDofStatus::UnderConstrained(6)));
    }

    #[test]
    fn exploded_compound_solid_remains_assembled_and_subassembly_bom_is_recursive() {
        let mut alu_part = PartDocument::empty("AluPlate");
        alu_part.material = MaterialKind::Aluminum6061;
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        let sid = alu_part.push_feature(
            "S",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        alu_part.push_feature(
            "E",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );
        let expected_alu_mass = (4000.0 / 1000.0) * MaterialKind::Aluminum6061.density_g_cm3();

        let mut sub = AssemblyDocument::empty("AluSub");
        sub.add_part_component("AluLeaf", "ALU-01", alu_part.clone(), [0.0; 3], [0.0; 3], true, [0.7; 3]);

        let mut top = AssemblyDocument::empty("TopAsm");
        top.exploded_factor = 1.5;
        let c1 = top.add_subassembly_component("Sub1", "SUB-TOP", sub, [0.0; 3], [0.0; 3], true, [0.7; 3]);
        let c2 = top.add_part_component("AluLeaf", "ALU-01", alu_part, [0.0, 12.0, 0.0], [0.0; 3], false, [0.8; 3]);
        top.add_mate("Rigid", c1, c2, MateKind::Rigid { offset_mm: [0.0, 12.0, 0.0] });

        let out = top.solve_and_build(0.4);
        // Display component is exploded (Y > 40), but compound_solid MUST remain assembled (max Y <= 23)!
        assert!(out.components[1].translation_mm[1] > 40.0);
        let comp_mp = out.compound_solid.as_ref().unwrap().mass_properties();
        assert!(
            comp_mp.bbox_max[1] < 25.0,
            "compound_solid must export assembled (non-exploded) geometry, got max Y = {}",
            comp_mp.bbox_max[1]
        );
        // Recursive BOM merges the identical Aluminum leaf part from subassembly + top level -> qty 2
        assert_eq!(out.bom.len(), 1);
        assert_eq!(out.bom[0].quantity, 2);
        assert!((out.total_mass_grams - 2.0 * expected_alu_mass).abs() < 0.2);
    }
}
