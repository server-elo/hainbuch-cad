//! Real OpenCASCADE Closed-Cap Section View Manager:
//! Uses `BrepSolid::section_half_space()` to build true watertight sectioned B-Rep solids with
//! closed planar cap faces (preserving hollow bores!), multi-plane quarter sections, and saved presets.

use hainbuch_kernel::{BrepSolid, RenderMesh};
use std::sync::Arc;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SectionAxis {
    ZFront,
    XRight,
    YTop,
}

impl SectionAxis {
    pub fn label_de(self) -> &'static str {
        match self {
            SectionAxis::ZFront => "Z (Vorne)",
            SectionAxis::XRight => "X (Rechts)",
            SectionAxis::YTop => "Y (Oben)",
        }
    }

    pub fn normal(self, flip: bool) -> [f64; 3] {
        let s = if flip { -1.0 } else { 1.0 };
        match self {
            SectionAxis::ZFront => [0.0, 0.0, s],
            SectionAxis::XRight => [s, 0.0, 0.0],
            SectionAxis::YTop => [0.0, s, 0.0],
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectionPlaneCfg {
    pub enabled: bool,
    pub axis: SectionAxis,
    pub offset_mm: f32,
    pub flip: bool,
}

#[derive(Debug, Clone)]
pub struct SectionPreset {
    pub name: String,
    pub plane1: SectionPlaneCfg,
    pub plane2: SectionPlaneCfg,
}

pub struct SectionViewManager {
    pub enabled: bool,
    pub plane1: SectionPlaneCfg,
    pub plane2: SectionPlaneCfg,
    pub cap_color: [f32; 3],
    pub presets: Vec<SectionPreset>,

    // Cached sectioned mesh & cap face IDs keyed by (base_revision, params)
    cached_base_rev: u64,
    cached_key: (bool, i32, u8, bool, bool, i32, u8, bool),
    cached_attempted: bool,
    #[cfg(test)]
    compute_count: u64,
    pub sectioned_mesh: Option<Arc<RenderMesh>>,
    pub sectioned_revision: u64,
    pub cap_face_ids: Vec<u32>,
    pub last_error: Option<String>,
}

impl Default for SectionViewManager {
    fn default() -> Self {
        Self {
            enabled: false,
            plane1: SectionPlaneCfg {
                enabled: true,
                axis: SectionAxis::ZFront,
                offset_mm: 0.0,
                flip: false,
            },
            plane2: SectionPlaneCfg {
                enabled: false,
                axis: SectionAxis::XRight,
                offset_mm: 0.0,
                flip: false,
            },
            cap_color: [0.82, 0.20, 0.22], // Industrial Hainbuch red-tinted machined cap
            presets: vec![
                SectionPreset {
                    name: "Halbschnitt Z=0".into(),
                    plane1: SectionPlaneCfg {
                        enabled: true,
                        axis: SectionAxis::ZFront,
                        offset_mm: 0.0,
                        flip: false,
                    },
                    plane2: SectionPlaneCfg {
                        enabled: false,
                        axis: SectionAxis::XRight,
                        offset_mm: 0.0,
                        flip: false,
                    },
                },
                SectionPreset {
                    name: "Viertelschnitt X+Z".into(),
                    plane1: SectionPlaneCfg {
                        enabled: true,
                        axis: SectionAxis::ZFront,
                        offset_mm: 0.0,
                        flip: false,
                    },
                    plane2: SectionPlaneCfg {
                        enabled: true,
                        axis: SectionAxis::XRight,
                        offset_mm: 0.0,
                        flip: false,
                    },
                },
            ],
            cached_base_rev: 0,
            cached_key: (false, 0, 0, false, false, 0, 0, false),
            cached_attempted: false,
            #[cfg(test)]
            compute_count: 0,
            sectioned_mesh: None,
            sectioned_revision: 100_000,
            cap_face_ids: Vec::new(),
            last_error: None,
        }
    }
}

impl SectionViewManager {
    pub fn clear(&mut self) {
        self.enabled = false;
        self.cached_base_rev = 0;
        self.cached_attempted = false;
        self.sectioned_mesh = None;
        self.cap_face_ids.clear();
        self.last_error = None;
    }

    fn param_key(&self) -> (bool, i32, u8, bool, bool, i32, u8, bool) {
        (
            self.plane1.enabled,
            (self.plane1.offset_mm * 10.0).round() as i32,
            self.plane1.axis as u8,
            self.plane1.flip,
            self.plane2.enabled,
            (self.plane2.offset_mm * 10.0).round() as i32,
            self.plane2.axis as u8,
            self.plane2.flip,
        )
    }

    pub fn save_current_preset(&mut self) {
        let n = self.presets.len() + 1;
        self.presets.push(SectionPreset {
            name: format!("Schnitt #{n}"),
            plane1: self.plane1,
            plane2: self.plane2,
        });
    }

    pub fn apply_preset(&mut self, idx: usize) {
        if let Some(p) = self.presets.get(idx) {
            self.plane1 = p.plane1;
            self.plane2 = p.plane2;
            self.enabled = true;
            self.cached_attempted = false;
        }
    }

    /// Ensures the real OpenCASCADE closed-cap sectioned mesh is up to date when `enabled == true`.
    /// Returns `(mesh_to_render, revision_to_render, cap_face_ids)`.
    pub fn resolve_display_mesh(
        &mut self,
        base_solid: Option<&BrepSolid>,
        base_mesh: &Arc<RenderMesh>,
        base_revision: u64,
    ) -> (Arc<RenderMesh>, u64, Vec<u32>) {
        if !self.enabled {
            return (base_mesh.clone(), base_revision, Vec::new());
        }
        let Some(solid) = base_solid else {
            return (base_mesh.clone(), base_revision, Vec::new());
        };
        let key = self.param_key();
        if self.cached_base_rev == base_revision && self.cached_key == key && self.cached_attempted
        {
            if let Some(mesh) = &self.sectioned_mesh {
                return (
                    mesh.clone(),
                    self.sectioned_revision,
                    self.cap_face_ids.clone(),
                );
            }
            return (base_mesh.clone(), base_revision, Vec::new());
        }

        // Key or mesh revision changed (or first attempt): reset and compute once for this key.
        self.cached_attempted = false;
        self.cached_base_rev = base_revision;
        self.cached_key = key;
        self.sectioned_mesh = None;
        self.cap_face_ids.clear();
        self.last_error = None;
        self.cached_attempted = true;
        #[cfg(test)]
        {
            self.compute_count += 1;
        }

        let mut active_planes: Vec<([f64; 3], f64)> = Vec::new();
        let mut cur = match solid.deep_copy() {
            Ok(s) => s,
            Err(e) => {
                self.last_error = Some(e.to_string());
                return (base_mesh.clone(), base_revision, Vec::new());
            }
        };

        for cfg in [self.plane1, self.plane2] {
            if !cfg.enabled {
                continue;
            }
            let n = cfg.axis.normal(cfg.flip);
            let off = if cfg.flip {
                -(cfg.offset_mm as f64)
            } else {
                cfg.offset_mm as f64
            };
            match cur.section_half_space(n, off) {
                Ok(cut_solid) => {
                    cur = cut_solid;
                    active_planes.push((n, off));
                }
                Err(e) => {
                    self.last_error = Some(e.message);
                    self.sectioned_mesh = None;
                    self.cap_face_ids.clear();
                    return (base_mesh.clone(), base_revision, Vec::new());
                }
            }
        }

        if active_planes.is_empty() {
            return (base_mesh.clone(), base_revision, Vec::new());
        }

        let sec_mesh = cur.tessellate(0.18, 0.25);
        // Identify exact newly created planar cap faces lying on any active cut plane
        let mut caps = Vec::new();
        for f in &sec_mesh.faces {
            if !f.is_planar {
                continue;
            }
            for &(n, off) in &active_planes {
                let dot_n = f.normal[0] as f64 * n[0]
                    + f.normal[1] as f64 * n[1]
                    + f.normal[2] as f64 * n[2];
                let dist = (f.centroid[0] as f64 * n[0]
                    + f.centroid[1] as f64 * n[1]
                    + f.centroid[2] as f64 * n[2]
                    - off)
                    .abs();
                if dot_n.abs() > 0.985 && dist < 0.08 {
                    caps.push(f.id);
                    break;
                }
            }
        }

        let arc = Arc::new(sec_mesh);
        self.sectioned_mesh = Some(arc.clone());
        self.sectioned_revision = self.sectioned_revision.wrapping_add(1);
        self.cap_face_ids = caps.clone();
        (arc, self.sectioned_revision, caps)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missed_section_cut_caches_attempt_and_avoids_recompute_on_same_key() {
        let solid = BrepSolid::make_cylinder(20.0, 30.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("cylinder solid");
        let base_mesh = Arc::new(solid.tessellate(0.2, 0.25));

        let mut mgr = SectionViewManager {
            enabled: true,
            plane1: SectionPlaneCfg {
                enabled: true,
                axis: SectionAxis::YTop,
                offset_mm: -500.0,
                flip: false,
            },
            ..SectionViewManager::default()
        };
        mgr.plane2.enabled = false;

        // Pick a direction/offset where the half-space completely cuts away the solid (missed cut).
        let (mesh1, rev1, caps1) = mgr.resolve_display_mesh(Some(&solid), &base_mesh, 1);
        if mgr.sectioned_mesh.is_some() {
            // Try flipped direction if unflipped kept the entire solid
            mgr.plane1.flip = true;
            mgr.compute_count = 0;
            let (m_flip, r_flip, c_flip) = mgr.resolve_display_mesh(Some(&solid), &base_mesh, 1);
            assert_eq!(r_flip, 1);
            assert!(c_flip.is_empty());
            assert!(Arc::ptr_eq(&m_flip, &base_mesh));
        } else {
            assert_eq!(rev1, 1);
            assert!(caps1.is_empty());
            assert!(Arc::ptr_eq(&mesh1, &base_mesh));
        }

        assert!(
            mgr.sectioned_mesh.is_none(),
            "missed section cut must leave sectioned_mesh as None"
        );
        assert!(
            mgr.cached_attempted,
            "missed section cut must set cached_attempted = true"
        );
        assert_eq!(mgr.compute_count, 1);

        // Repeated calls with identical key/revision must NOT re-run the failing OCCT boolean
        for _ in 0..10 {
            let (m_again, r_again, c_again) = mgr.resolve_display_mesh(Some(&solid), &base_mesh, 1);
            assert_eq!(r_again, 1);
            assert!(c_again.is_empty());
            assert!(Arc::ptr_eq(&m_again, &base_mesh));
        }
        assert_eq!(
            mgr.compute_count, 1,
            "subsequent frames with same key must not recompute failed section cut"
        );

        // Changing parameters triggers recomputation once
        mgr.plane1.offset_mm = 15.0;
        mgr.plane1.flip = false;
        let (_m2, _r2, _c2) = mgr.resolve_display_mesh(Some(&solid), &base_mesh, 1);
        assert_eq!(mgr.compute_count, 2);
        assert!(mgr.cached_attempted);

        // Changing mesh revision triggers recomputation once
        let (_m3, _r3, _c3) = mgr.resolve_display_mesh(Some(&solid), &base_mesh, 2);
        assert_eq!(mgr.compute_count, 3);
        assert!(mgr.cached_attempted);

        // clear() resets cached_attempted = false
        mgr.clear();
        assert!(!mgr.cached_attempted);
        assert!(!mgr.enabled);
    }
}
