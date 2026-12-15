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
    pub dof_status: HashMap<ComponentId, ComponentDofStatus>,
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
            MateKind::Slider {
                axis: MateAxis::Y,
                travel_mm: 7.5,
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

        // 1. Initialize component transforms
        let mut pos: HashMap<ComponentId, [f64; 3]> = HashMap::new();
        let mut rot: HashMap<ComponentId, [f64; 3]> = HashMap::new();
        let mut fixed_map: HashMap<ComponentId, bool> = HashMap::new();
        for c in &self.components {
            pos.insert(c.id, c.translation_mm);
            rot.insert(c.id, c.rotation_deg);
            fixed_map.insert(c.id, c.fixed);
        }

        // 2. Coupled Iterative 6-DOF Mate Solver (up to 24 Gauss-Seidel passes with convergence check)
        let mut mate_residual_mm = 0.0_f64;
        let mut constrained_dofs: HashMap<ComponentId, u8> = HashMap::new();
        for _ in 0..24 {
            let mut max_delta = 0.0_f64;
            for mate in &self.mates {
                if mate.suppressed {
                    continue;
                }
                let Some(&pa) = pos.get(&mate.comp_a) else {
                    continue;
                };
                let Some(&ra) = rot.get(&mate.comp_a) else {
                    continue;
                };
                if !pos.contains_key(&mate.comp_b) || *fixed_map.get(&mate.comp_b).unwrap_or(&false)
                {
                    continue;
                }
                let prev_p = *pos.get(&mate.comp_b).unwrap();
                let prev_r = *rot.get(&mate.comp_b).unwrap();
                let mut pb = prev_p;
                let mut rb = prev_r;
                match &mate.kind {
                    MateKind::Rigid { offset_mm } => {
                        pb = [
                            pa[0] + offset_mm[0],
                            pa[1] + offset_mm[1],
                            pa[2] + offset_mm[2],
                        ];
                        rb = ra;
                    }
                    MateKind::Coincident { axis, offset_mm } => {
                        let i = axis.index();
                        pb[i] = pa[i] + *offset_mm;
                    }
                    MateKind::Concentric { axis } => {
                        let i = axis.index();
                        for k in 0..3 {
                            if k != i {
                                pb[k] = pa[k];
                            }
                        }
                    }
                    MateKind::Distance { axis, distance_mm } => {
                        let i = axis.index();
                        pb[i] = pa[i] + *distance_mm;
                    }
                    MateKind::Revolute { axis, angle_deg } => {
                        let i = axis.index();
                        for k in 0..3 {
                            if k != i {
                                pb[k] = pa[k];
                            }
                        }
                        rb[i] = ra[i] + *angle_deg;
                    }
                    MateKind::Slider { axis, travel_mm } => {
                        let i = axis.index();
                        for k in 0..3 {
                            if k != i {
                                pb[k] = pa[k];
                            }
                        }
                        pb[i] = pa[i] + *travel_mm;
                    }
                    MateKind::Parallel { axis } => {
                        let i = axis.index();
                        rb[i] = ra[i];
                    }
                    MateKind::Perpendicular { axis } => {
                        let i = axis.index();
                        rb[i] = ra[i] + 90.0;
                    }
                    MateKind::Angle { axis, angle_deg } => {
                        let i = axis.index();
                        rb[i] = ra[i] + *angle_deg;
                    }
                    MateKind::LimitDistance {
                        axis,
                        min_mm,
                        max_mm,
                    } => {
                        let i = axis.index();
                        let rel = pb[i] - pa[i];
                        let clamped = rel.clamp(*min_mm, *max_mm);
                        pb[i] = pa[i] + clamped;
                    }
                    MateKind::GearRatio { axis, ratio } => {
                        let i = axis.index();
                        rb[i] = -ra[i] * (*ratio);
                    }
                }
                for k in 0..3 {
                    max_delta = max_delta
                        .max((pb[k] - prev_p[k]).abs())
                        .max((rb[k] - prev_r[k]).abs());
                }
                pos.insert(mate.comp_b, pb);
                rot.insert(mate.comp_b, rb);
            }
            mate_residual_mm = max_delta;
            if max_delta < 1e-5 {
                break;
            }
        }

        for mate in &self.mates {
            if mate.suppressed {
                continue;
            }
            let removed: u8 = match &mate.kind {
                MateKind::Rigid { .. } => 6,
                MateKind::Revolute { .. } | MateKind::Slider { .. } => 5,
                MateKind::Concentric { .. } => 4,
                MateKind::Coincident { .. } => 3,
                MateKind::Parallel { .. } | MateKind::Perpendicular { .. } | MateKind::Angle { .. } => 2,
                MateKind::Distance { .. } | MateKind::LimitDistance { .. } | MateKind::GearRatio { .. } => 1,
            };
            let entry = constrained_dofs.entry(mate.comp_b).or_insert(0);
            *entry = (*entry).saturating_add(removed);
        }
        let mut dof_status = HashMap::new();
        for c in &self.components {
            let st = if c.fixed {
                ComponentDofStatus::Fixed
            } else {
                let rem = *constrained_dofs.get(&c.id).unwrap_or(&0);
                if rem >= 6 {
                    ComponentDofStatus::FullyConstrained
                } else {
                    ComponentDofStatus::UnderConstrained(6 - rem)
                }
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
            dof_status,
            mate_residual_mm,
            compound_solid,
            diagnostics,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        }
    }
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
}
