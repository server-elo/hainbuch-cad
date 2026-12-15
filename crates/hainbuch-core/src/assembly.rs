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
    fn index(self) -> usize {
        match self {
            MateAxis::X => 0,
            MateAxis::Y => 1,
            MateAxis::Z => 2,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum MateKind {
    Rigid { offset_mm: [f64; 3] },
    Coincident { axis: MateAxis, offset_mm: f64 },
    Concentric { axis: MateAxis },
    Distance { axis: MateAxis, distance_mm: f64 },
    Revolute { axis: MateAxis, angle_deg: f64 },
    Slider { axis: MateAxis, travel_mm: f64 },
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
    pub residual_mm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblyMate {
    pub id: MateId,
    pub name: String,
    pub comp_a: ComponentId,
    pub comp_b: ComponentId,
    pub kind: MateKind,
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
    pub mate_residual_mm: f64,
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
        let id = self.next_mate_id;
        self.next_mate_id += 1;
        self.mates.push(AssemblyMate {
            id,
            name: name.into(),
            comp_a,
            comp_b,
            kind,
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
                angle_deg: 0.0,
            },
        );
        asm.add_mate(
            "Einschubtiefe Welle",
            collet_id,
            shaft_id,
            MateKind::Distance {
                axis: MateAxis::Y,
                distance_mm: 7.5,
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

        // 1. Build 6-DOF pose state vector q for all active free components
        let mut pos: HashMap<ComponentId, [f64; 3]> = HashMap::new();
        let mut rot: HashMap<ComponentId, [f64; 3]> = HashMap::new();
        let mut free_index: HashMap<ComponentId, usize> = HashMap::new();
        let mut free_ids: Vec<ComponentId> = Vec::new();
        for c in &self.components {
            pos.insert(c.id, c.translation_mm);
            rot.insert(c.id, c.rotation_deg);
            if !c.suppressed && !c.fixed {
                let idx = free_ids.len();
                free_index.insert(c.id, idx);
                free_ids.push(c.id);
            }
        }
        let n_vars = free_ids.len() * 6;
        let mut q = vec![0.0_f64; n_vars];
        for (k, &cid) in free_ids.iter().enumerate() {
            let p = pos[&cid];
            let r = rot[&cid];
            q[6 * k] = p[0];
            q[6 * k + 1] = p[1];
            q[6 * k + 2] = p[2];
            q[6 * k + 3] = r[0];
            q[6 * k + 4] = r[1];
            q[6 * k + 5] = r[2];
        }

        // 2. Real Numerical 6-DOF Levenberg-Marquardt Jacobian Constraint Solver
        let active_mates: Vec<&AssemblyMate> = self
            .mates
            .iter()
            .filter(|m| {
                !m.suppressed && pos.contains_key(&m.comp_a) && pos.contains_key(&m.comp_b)
            })
            .collect();

        let eval_pose = |q_vec: &[f64], cid: ComponentId| -> [f64; 6] {
            if let Some(&k) = free_index.get(&cid) {
                [
                    q_vec[6 * k],
                    q_vec[6 * k + 1],
                    q_vec[6 * k + 2],
                    q_vec[6 * k + 3],
                    q_vec[6 * k + 4],
                    q_vec[6 * k + 5],
                ]
            } else {
                let p = pos[&cid];
                let r = rot[&cid];
                [p[0], p[1], p[2], r[0], r[1], r[2]]
            }
        };

        let eval_residuals = |q_vec: &[f64]| -> (Vec<f64>, Vec<(usize, usize)>) {
            let mut r = Vec::new();
            let mut spans = Vec::with_capacity(active_mates.len());
            for mate in &active_mates {
                let start = r.len();
                let a = eval_pose(q_vec, mate.comp_a);
                let b = eval_pose(q_vec, mate.comp_b);
                match &mate.kind {
                    MateKind::Rigid { offset_mm } => {
                        for k in 0..3 {
                            r.push(b[k] - a[k] - offset_mm[k]);
                        }
                        for k in 3..6 {
                            r.push(b[k] - a[k]);
                        }
                    }
                    MateKind::Coincident { axis, offset_mm } => {
                        let i = axis.index();
                        r.push(b[i] - a[i] - *offset_mm);
                        for k in 0..3 {
                            if k != i {
                                r.push(b[3 + k] - a[3 + k]);
                            }
                        }
                    }
                    MateKind::Concentric { axis } => {
                        let i = axis.index();
                        for k in 0..3 {
                            if k != i {
                                r.push(b[k] - a[k]);
                            }
                        }
                        for k in 0..3 {
                            if k != i {
                                r.push(b[3 + k] - a[3 + k]);
                            }
                        }
                    }
                    MateKind::Distance { axis, distance_mm } => {
                        let i = axis.index();
                        r.push(b[i] - a[i] - *distance_mm);
                    }
                    MateKind::Revolute { axis, angle_deg } => {
                        let i = axis.index();
                        for k in 0..3 {
                            if k != i {
                                r.push(b[k] - a[k]);
                            }
                        }
                        for k in 0..3 {
                            if k != i {
                                r.push(b[3 + k] - a[3 + k]);
                            }
                        }
                        r.push(b[3 + i] - a[3 + i] - *angle_deg);
                    }
                    MateKind::Slider { axis, travel_mm } => {
                        let i = axis.index();
                        for k in 0..3 {
                            if k != i {
                                r.push(b[k] - a[k]);
                            }
                        }
                        for k in 0..3 {
                            if k != i {
                                r.push(b[3 + k] - a[3 + k]);
                            }
                        }
                        r.push(b[i] - a[i] - *travel_mm);
                    }
                    MateKind::Parallel { axis } => {
                        let i = axis.index();
                        for k in 0..3 {
                            if k != i {
                                r.push(b[3 + k] - a[3 + k]);
                            }
                        }
                    }
                    MateKind::Perpendicular { axis } => {
                        let i = axis.index();
                        r.push(b[3 + i] - a[3 + i] - 90.0);
                    }
                    MateKind::Angle { axis, angle_deg } => {
                        let i = axis.index();
                        r.push(b[3 + i] - a[3 + i] - *angle_deg);
                    }
                    MateKind::LimitDistance {
                        axis,
                        min_mm,
                        max_mm,
                    } => {
                        let i = axis.index();
                        let rel = b[i] - a[i];
                        if rel < *min_mm {
                            r.push(rel - *min_mm);
                        } else if rel > *max_mm {
                            r.push(rel - *max_mm);
                        } else {
                            // Inside valid limit window: 0 residual (inactive inequality)
                            r.push(0.0);
                        }
                    }
                    MateKind::GearRatio { axis, ratio } => {
                        let i = axis.index();
                        r.push(b[3 + i] + a[3 + i] * (*ratio));
                    }
                }
                spans.push((start, r.len() - start));
            }
            (r, spans)
        };

        let compute_jacobian = |q_vec: &[f64], m_rows: usize| -> Vec<f64> {
            let mut jac = vec![0.0_f64; m_rows * n_vars];
            if m_rows == 0 || n_vars == 0 {
                return jac;
            }
            let eps = 1e-6_f64;
            let mut qp = q_vec.to_vec();
            let mut qm = q_vec.to_vec();
            for c in 0..n_vars {
                qp[c] = q_vec[c] + eps;
                qm[c] = q_vec[c] - eps;
                let (rp, _) = eval_residuals(&qp);
                let (rm, _) = eval_residuals(&qm);
                let inv_2eps = 0.5 / eps;
                for row in 0..m_rows.min(rp.len()).min(rm.len()) {
                    jac[row * n_vars + c] = (rp[row] - rm[row]) * inv_2eps;
                }
                qp[c] = q_vec[c];
                qm[c] = q_vec[c];
            }
            jac
        };

        let mut lambda = 1e-4_f64;
        if n_vars > 0 && !active_mates.is_empty() {
            for _iter in 0..40 {
                let (r_cur, _) = eval_residuals(&q);
                let m = r_cur.len();
                if m == 0 {
                    break;
                }
                let max_r = r_cur.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
                if max_r < 1e-8 {
                    break;
                }
                let cost_cur: f64 = r_cur.iter().map(|v| v * v).sum();
                let jac = compute_jacobian(&q, m);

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

                let mut q_try = q.clone();
                for i in 0..n_vars {
                    q_try[i] += dq[i];
                }
                let (r_try, _) = eval_residuals(&q_try);
                let cost_try: f64 = r_try.iter().map(|v| v * v).sum();
                if cost_try < cost_cur {
                    q = q_try;
                    lambda = (lambda * 0.3).max(1e-10);
                } else {
                    lambda = (lambda * 5.0).min(1e8);
                }
            }
        }

        // 2b. Jacobian Rank-Based DOF, Redundancy & Conflict Diagnostics
        let (r_final, mate_spans) = eval_residuals(&q);
        let m_total = r_final.len();
        let mate_residual_mm = r_final.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
        let jac_final = compute_jacobian(&q, m_total);

        // Write solved poses back into pos/rot maps (after closures borrowing pos/rot end)
        for (k, &cid) in free_ids.iter().enumerate() {
            pos.insert(cid, [q[6 * k], q[6 * k + 1], q[6 * k + 2]]);
            rot.insert(cid, [q[6 * k + 3], q[6 * k + 4], q[6 * k + 5]]);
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
        let jac_rank = matrix_rank_subset(&jac_final, n_vars, &active_row_indices, 1e-6);
        let total_remaining_dof = n_vars.saturating_sub(jac_rank);

        // Per-mate status (Conflicting / Redundant / Satisfied)
        let mut mate_diagnostics = Vec::with_capacity(active_mates.len());
        let mut basis_rows: Vec<usize> = Vec::new();
        let mut basis_rank = 0usize;
        let mut any_conflicting = false;
        let mut any_redundant = false;

        for (mi, mate) in active_mates.iter().enumerate() {
            let (start, cnt) = mate_spans[mi];
            let m_res = (start..start + cnt)
                .map(|idx| r_final[idx].abs())
                .fold(0.0_f64, f64::max);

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

            let status = if m_res > 1e-2 {
                any_conflicting = true;
                diagnostics.push(format!(
                    "Konflikt in Verknüpfung '{}': Restfehler {:.3} mm",
                    mate.name, m_res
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
                residual_mm: m_res,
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

        // Per-component remaining DOF via rank of component's 6-column Jacobian block
        let mut dof_status = HashMap::new();
        for c in &self.components {
            let st = if c.fixed {
                ComponentDofStatus::Fixed
            } else if let Some(&k) = free_index.get(&c.id) {
                let comp_rank = matrix_col_block_rank(
                    &jac_final,
                    n_vars,
                    &active_row_indices,
                    6 * k,
                    6,
                    1e-6,
                );
                if comp_rank >= 6 {
                    ComponentDofStatus::FullyConstrained
                } else {
                    ComponentDofStatus::UnderConstrained((6 - comp_rank) as u8)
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
            let (local_solid_opt, mat_kind) = match &comp.source {
                ComponentSource::EmbeddedPart(part) => {
                    let out = part.rebuild(linear_deflection);
                    for d in &out.diagnostics {
                        diagnostics.push(format!("{}: {}", comp.name, d.message));
                    }
                    (out.solid, part.material)
                }
                ComponentSource::StepFile { path } => match BrepSolid::import_step(path) {
                    Ok(s) => (Some(s), MaterialKind::AlloySteel42CrMo4),
                    Err(e) => {
                        diagnostics.push(format!("{}: STEP-Import fehlgeschlagen ({})", comp.name, e));
                        (None, MaterialKind::AlloySteel42CrMo4)
                    }
                },
                ComponentSource::SubAssembly(sub) => {
                    let sub_out = sub.solve_and_build(linear_deflection);
                    for d in sub_out.diagnostics {
                        diagnostics.push(format!("{} > {}", comp.name, d));
                    }
                    (sub_out.compound_solid, MaterialKind::AlloySteel42CrMo4)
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
            let mass_grams = (mp.volume_mm3 / 1000.0) * mat_kind.density_g_cm3();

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
                volume_mm3: mp.volume_mm3,
                solid: assembled,
                display_solid,
            });
        }

        // 4. Real-time Pairwise OpenCASCADE Collision Check on assembled transforms
        let mut collisions = Vec::new();
        let mut interfering_ids: HashMap<ComponentId, bool> = HashMap::new();
        for i in 0..built.len() {
            for j in (i + 1)..built.len() {
                let rep = built[i].solid.check_collision(&built[j].solid);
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

        // 5. Build combined STEP compound, assembly CoG, min clearance & render meshes
        let mut compound_solid: Option<BrepSolid> = None;
        let mut render_components = Vec::with_capacity(built.len());
        let mut total_mass_grams = 0.0;
        let mut cog_accum = [0.0_f64; 3];
        for b in &built {
            total_mass_grams += b.mass_grams;
            let mp_a = b.solid.mass_properties();
            cog_accum[0] += mp_a.center_of_mass[0] * b.mass_grams;
            cog_accum[1] += mp_a.center_of_mass[1] * b.mass_grams;
            cog_accum[2] += mp_a.center_of_mass[2] * b.mass_grams;
            compound_solid = match compound_solid {
                None => b.display_solid.deep_copy().ok(),
                Some(acc) => acc.combine_compound(&b.display_solid).ok().or(Some(acc)),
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

        // 6. Bill of Materials (BOM)
        let mut bom_order: Vec<(String, String, String)> = Vec::new();
        let mut bom_map: HashMap<(String, String, String), (usize, f64, f64)> = HashMap::new();
        for b in &built {
            let key = (b.part_number.clone(), b.name.clone(), b.material_name.clone());
            if !bom_map.contains_key(&key) {
                bom_order.push(key.clone());
            }
            let entry = bom_map.entry(key).or_insert((0, b.mass_grams, b.volume_mm3 / 1000.0));
            entry.0 += 1;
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
            compound_solid,
            diagnostics,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        }
    }
}

/// Dense Gaussian elimination with partial pivoting for small N x N normal equations.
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

fn matrix_col_block_rank(
    jac: &[f64],
    n_cols: usize,
    rows: &[usize],
    col_start: usize,
    col_len: usize,
    tol: f64,
) -> usize {
    if rows.is_empty() || col_len == 0 || col_start + col_len > n_cols {
        return 0;
    }
    let mut sub = Vec::with_capacity(rows.len() * col_len);
    for &r in rows {
        sub.extend_from_slice(&jac[r * n_cols + col_start..r * n_cols + col_start + col_len]);
    }
    dense_rank(sub, rows.len(), col_len, tol)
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
        assert_eq!(loaded.mates.len(), 6);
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
}
