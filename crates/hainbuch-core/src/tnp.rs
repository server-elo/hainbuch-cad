//! OCCT `BRepTools_History`-Backed Topological Naming Protocol (TNP).
//!
//! Replaces brittle geometric-centroid guessing with exact topological provenance:
//! - Every generated face receives a stable logical key `(feature_id, role, local_index, split_index)`.
//! - Every boolean (`Fuse` / `Cut` / `Common`), `Fillet`, `Chamfer`, and `Shell` propagates existing
//!   face keys forward via OCCT's `BRepTools_History` (`Modified`, `Generated`, `IsRemoved`)!
//! - Every topological edge is named canonically by the sorted pair of its two adjacent face keys:
//!   `(face_a_key, face_b_key, intersection_index)`.
//! - Geometric `FaceSignature` / `EdgeSignature` remains strictly as a fallback for imported STEP/IGES
//!   bodies that carry no construction history.

use hainbuch_kernel::{BrepSolid, FaceHistoryRole, RenderMesh};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// Semantic topological role of a B-Rep face created by a parametric feature.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum TnpRole {
    Unknown,
    CapBottom,
    CapTop,
    Side,
    FilletBlend,
    ChamferBevel,
    ShellOffset,
    RevolveStart,
    RevolveEnd,
    RevolveSide,
    Imported,
}

impl TnpRole {
    pub fn from_kernel(role: FaceHistoryRole) -> Self {
        match role {
            FaceHistoryRole::CapBottom => TnpRole::CapBottom,
            FaceHistoryRole::CapTop => TnpRole::CapTop,
            FaceHistoryRole::Side => TnpRole::Side,
            FaceHistoryRole::FilletBlend => TnpRole::FilletBlend,
            FaceHistoryRole::ChamferBevel => TnpRole::ChamferBevel,
            FaceHistoryRole::ShellOffset => TnpRole::ShellOffset,
            FaceHistoryRole::RevolveStart => TnpRole::RevolveStart,
            FaceHistoryRole::RevolveEnd => TnpRole::RevolveEnd,
            FaceHistoryRole::RevolveSide => TnpRole::RevolveSide,
            _ => TnpRole::Unknown,
        }
    }
}

/// Stable topological provenance key identifying a B-Rep face across parametric rebuilds,
/// dramatic dimension resizes, and face splits.
#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct TnpFaceKey {
    pub feature_id: u32,
    pub role: TnpRole,
    pub local_index: u32,
    pub split_index: u32,
}

/// Stable topological provenance key identifying a B-Rep edge as the intersection of two named faces.
#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct TnpEdgeKey {
    pub face_a: TnpFaceKey,
    pub face_b: TnpFaceKey,
    pub intersection_index: u32,
}

impl TnpEdgeKey {
    /// Creates a canonical order-independent edge key (`face_a <= face_b`).
    pub fn canonical(a: TnpFaceKey, b: TnpFaceKey, intersection_index: u32) -> Self {
        if a <= b {
            Self {
                face_a: a,
                face_b: b,
                intersection_index,
            }
        } else {
            Self {
                face_a: b,
                face_b: a,
                intersection_index,
            }
        }
    }
}

/// Explicit resolution policy governing how split parent faces or edges are handled during TNP lookup.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum TnpResolutionPolicy {
    /// Succeeds ONLY when the reference resolves to a single unambiguous entity;
    /// if a parent entity split into 2+ descendants, returns `AmbiguousSplit`.
    #[default]
    ExactOne,
    /// Returns all surviving descendants of a split parent face (useful for multi-face operations).
    AllDescendants,
    /// Succeeds on exact unique key match; any split fallback requires explicit user selection.
    RequireUserSelection,
}

/// Outcome of policy-controlled TNP face resolution.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TnpResolutionOutcome {
    Resolved(Vec<u32>),
    AmbiguousSplit(Vec<u32>),
    Missing,
}

/// Live TNP registry mapping current B-Rep `face_id` / `edge_id` (1-based OCCT indices)
/// to/from stable [`TnpFaceKey`] and [`TnpEdgeKey`] descriptors.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TnpRegistry {
    pub face_id_to_key: HashMap<u32, TnpFaceKey>,
    pub key_to_face_ids: HashMap<TnpFaceKey, Vec<u32>>,
    pub edge_id_to_key: HashMap<u32, TnpEdgeKey>,
    pub key_to_edge_ids: HashMap<TnpEdgeKey, Vec<u32>>,
}

impl TnpRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    fn rebuild_reverse_face_index(&mut self) {
        self.key_to_face_ids.clear();
        let mut pairs: Vec<(u32, TnpFaceKey)> = self
            .face_id_to_key
            .iter()
            .map(|(&fid, k)| (fid, k.clone()))
            .collect();
        pairs.sort_unstable_by_key(|(fid, _)| *fid);
        for (fid, k) in pairs {
            self.key_to_face_ids.entry(k).or_default().push(fid);
        }
    }

    /// Initializes a registry for a freshly created generator solid (e.g. `Extrude`, `Revolve`,
    /// `Box`, `Cylinder`) using the OCCT `ShapeHistory` recorded directly on `solid`.
    pub fn from_generated_solid(feature_id: u32, solid: &BrepSolid) -> Self {
        let mut reg = Self::new();
        let hist = solid.operation_history();
        for entry in &hist.entries {
            if entry.out_face_id == 0 {
                continue;
            }
            let key = TnpFaceKey {
                feature_id,
                role: TnpRole::from_kernel(entry.role),
                local_index: entry.source_id,
                split_index: entry.split_index,
            };
            reg.face_id_to_key.insert(entry.out_face_id, key);
        }
        // Any faces without explicit role (e.g. primitive box/cylinder/imported STEP) get deterministic fallback keys
        let adj = solid.edge_face_adjacency();
        let mut max_fid = reg.face_id_to_key.keys().copied().max().unwrap_or(0);
        for a in &adj {
            max_fid = max_fid.max(a.face_a).max(a.face_b);
        }
        for fid in 1..=max_fid {
            reg.face_id_to_key.entry(fid).or_insert(TnpFaceKey {
                feature_id,
                role: TnpRole::Imported,
                local_index: fid,
                split_index: 0,
            });
        }
        reg.rebuild_reverse_face_index();
        reg.populate_edge_keys(solid);
        reg
    }

    /// Propagates stable face keys across a Boolean (`Fuse`/`Cut`/`Common`), `Fillet`, `Chamfer`,
    /// or `Shell` operation using the exact OCCT `BRepTools_History` recorded on `result_solid`!
    pub fn propagate_operation(
        feature_id: u32,
        prev_a: &TnpRegistry,
        prev_b: Option<&TnpRegistry>,
        result_solid: &BrepSolid,
    ) -> Self {
        let mut next = Self::new();
        let hist = result_solid.operation_history();

        // Track maximum allocated split_index per (feature_id, role, local_index) across all
        // input registries so sequential splitting operations never collide (e.g. splitting one
        // half of an already-split face into 0/2 while the untouched sibling retains split_index=1).
        let mut max_split: HashMap<(u32, TnpRole, u32), u32> = HashMap::new();
        for k in prev_a
            .face_id_to_key
            .values()
            .chain(prev_b.into_iter().flat_map(|b| b.face_id_to_key.values()))
        {
            let e = max_split
                .entry((k.feature_id, k.role, k.local_index))
                .or_insert(0);
            *e = (*e).max(k.split_index);
        }
        let mut seen_src_a: std::collections::HashSet<u32> = std::collections::HashSet::new();
        let mut seen_src_b: std::collections::HashSet<u32> = std::collections::HashSet::new();

        for entry in &hist.entries {
            if entry.out_face_id == 0 || next.face_id_to_key.contains_key(&entry.out_face_id) {
                continue;
            }
            let key = match entry.role {
                FaceHistoryRole::FromInputA => {
                    if let Some(base_key) = prev_a.face_id_to_key.get(&entry.source_id) {
                        let split_index = if entry.split_index == 0
                            && seen_src_a.insert(entry.source_id)
                        {
                            base_key.split_index
                        } else {
                            let m = max_split
                                .entry((base_key.feature_id, base_key.role, base_key.local_index))
                                .or_insert(base_key.split_index);
                            *m = m.saturating_add(1);
                            *m
                        };
                        TnpFaceKey {
                            feature_id: base_key.feature_id,
                            role: base_key.role,
                            local_index: base_key.local_index,
                            split_index,
                        }
                    } else {
                        TnpFaceKey {
                            feature_id,
                            role: TnpRole::Imported,
                            local_index: entry.source_id,
                            split_index: entry.split_index,
                        }
                    }
                }
                FaceHistoryRole::FromInputB => {
                    if let Some(b_reg) = prev_b {
                        if let Some(b_key) = b_reg.face_id_to_key.get(&entry.source_id) {
                            let split_index =
                                if entry.split_index == 0 && seen_src_b.insert(entry.source_id) {
                                    b_key.split_index
                                } else {
                                    let m = max_split
                                        .entry((b_key.feature_id, b_key.role, b_key.local_index))
                                        .or_insert(b_key.split_index);
                                    *m = m.saturating_add(1);
                                    *m
                                };
                            TnpFaceKey {
                                feature_id: b_key.feature_id,
                                role: b_key.role,
                                local_index: b_key.local_index,
                                split_index,
                            }
                        } else {
                            TnpFaceKey {
                                feature_id,
                                role: TnpRole::Side,
                                local_index: entry.source_id,
                                split_index: entry.split_index,
                            }
                        }
                    } else {
                        TnpFaceKey {
                            feature_id,
                            role: TnpRole::Side,
                            local_index: entry.source_id,
                            split_index: entry.split_index,
                        }
                    }
                }
                other => TnpFaceKey {
                    feature_id,
                    role: TnpRole::from_kernel(other),
                    local_index: entry.source_id,
                    split_index: entry.split_index,
                },
            };
            next.face_id_to_key.insert(entry.out_face_id, key);
        }

        // Populate deterministic fallback keys for any remaining faces + derive canonical edge keys
        let adj = result_solid.edge_face_adjacency();
        let mut max_fid = next.face_id_to_key.keys().copied().max().unwrap_or(0);
        for a in &adj {
            max_fid = max_fid.max(a.face_a).max(a.face_b);
        }
        for fid in 1..=max_fid {
            next.face_id_to_key.entry(fid).or_insert(TnpFaceKey {
                feature_id,
                role: TnpRole::Unknown,
                local_index: fid,
                split_index: 0,
            });
        }
        next.rebuild_reverse_face_index();
        next.populate_edge_keys(result_solid);
        next
    }

    /// Computes canonical edge keys `(face_a_key, face_b_key, intersection_idx)` from B-Rep
    /// edge-face adjacency, sorting edges that share the same face pair by quantized 3D geometric
    /// midpoint `(x, y, z)` and edge length rather than OCCT traversal order.
    pub fn populate_edge_keys(&mut self, solid: &BrepSolid) {
        self.edge_id_to_key.clear();
        self.key_to_edge_ids.clear();
        let adj = solid.edge_face_adjacency();
        type EdgeSortEntry = (i64, i64, i64, i64, u32);
        let mut grouped: HashMap<(TnpFaceKey, TnpFaceKey), Vec<EdgeSortEntry>> = HashMap::new();
        for a in adj {
            if a.face_a == 0 || a.face_b == 0 {
                continue;
            }
            if let (Some(ka), Some(kb)) = (
                self.face_id_to_key.get(&a.face_a).cloned(),
                self.face_id_to_key.get(&a.face_b).cloned(),
            ) {
                let ordered = if ka <= kb { (ka, kb) } else { (kb, ka) };
                // Quantize midpoint & length to 0.01 mm for deterministic geometric ordering
                // completely independent of OCCT internal edge map traversal order.
                let qx = (a.midpoint_mm[0] * 100.0).round() as i64;
                let qy = (a.midpoint_mm[1] * 100.0).round() as i64;
                let qz = (a.midpoint_mm[2] * 100.0).round() as i64;
                let qlen = (a.length_mm * 100.0).round() as i64;
                grouped
                    .entry(ordered)
                    .or_default()
                    .push((qx, qy, qz, qlen, a.edge_id));
            }
        }
        for (ordered, mut edges) in grouped {
            edges.sort_unstable();
            for (inter_idx, (_qx, _qy, _qz, _qlen, edge_id)) in edges.into_iter().enumerate() {
                let ek =
                    TnpEdgeKey::canonical(ordered.0.clone(), ordered.1.clone(), inter_idx as u32);
                self.edge_id_to_key.insert(edge_id, ek.clone());
                self.key_to_edge_ids.entry(ek).or_default().push(edge_id);
            }
        }
    }

    /// Resolves a face using an explicit [`TnpResolutionPolicy`] so single-face operations never
    /// silently attach to multiple split descendants.
    pub fn resolve_face_with_policy(
        &self,
        key: &TnpFaceKey,
        policy: TnpResolutionPolicy,
    ) -> TnpResolutionOutcome {
        // When resolving an original/unsplit key (`split_index == 0`), collect ALL descendants
        // sharing `(feature_id, role, local_index)` first: because `propagate_operation` reuses
        // `split_index = 0` for the first split child and assigns `1, 2, ...` to siblings,
        // returning early from `key_to_face_ids.get(key)` would silently hide split siblings
        // and defeat both `ExactOne`/`RequireUserSelection` and `AllDescendants`.
        if key.split_index != 0 {
            if let Some(exact) = self.key_to_face_ids.get(key) {
                if !exact.is_empty() {
                    if exact.len() == 1 || matches!(policy, TnpResolutionPolicy::AllDescendants) {
                        return TnpResolutionOutcome::Resolved(exact.clone());
                    }
                    return TnpResolutionOutcome::AmbiguousSplit(exact.clone());
                }
            }
        }
        let mut splits: Vec<u32> = self
            .face_id_to_key
            .iter()
            .filter(|(_, k)| {
                k.feature_id == key.feature_id
                    && k.role == key.role
                    && k.local_index == key.local_index
            })
            .map(|(&fid, _)| fid)
            .collect();
        splits.sort_unstable();
        if splits.is_empty() {
            return TnpResolutionOutcome::Missing;
        }
        if splits.len() == 1 {
            return TnpResolutionOutcome::Resolved(splits);
        }
        match policy {
            TnpResolutionPolicy::AllDescendants => TnpResolutionOutcome::Resolved(splits),
            TnpResolutionPolicy::ExactOne | TnpResolutionPolicy::RequireUserSelection => {
                TnpResolutionOutcome::AmbiguousSplit(splits)
            }
        }
    }

    /// Resolves a face by exact `TnpFaceKey` first, then by same `(feature_id, role, local_index)`
    /// across splits (`TnpResolutionPolicy::AllDescendants`).
    pub fn resolve_face(&self, key: &TnpFaceKey) -> Vec<u32> {
        match self.resolve_face_with_policy(key, TnpResolutionPolicy::AllDescendants) {
            TnpResolutionOutcome::Resolved(ids) | TnpResolutionOutcome::AmbiguousSplit(ids) => ids,
            TnpResolutionOutcome::Missing => Vec::new(),
        }
    }

    /// Resolves an edge using an explicit [`TnpResolutionPolicy`] symmetric to
    /// [`Self::resolve_face_with_policy`] so single-edge operations (fillets, chamfers, CAM/drawing
    /// probes) never silently attach to unexpected split segments.
    pub fn resolve_edge_with_policy(
        &self,
        key: &TnpEdgeKey,
        policy: TnpResolutionPolicy,
    ) -> TnpResolutionOutcome {
        // Same split-sibling invariant as faces: when either adjacent face has `split_index == 0`,
        // gather all descendant edges matching the parent `(feature_id, role, local_index)` pair
        // first so split edge segments are never silently dropped or falsely resolved as unique.
        if key.face_a.split_index != 0 && key.face_b.split_index != 0 {
            if let Some(exact) = self.key_to_edge_ids.get(key) {
                if !exact.is_empty() {
                    if exact.len() == 1 || matches!(policy, TnpResolutionPolicy::AllDescendants) {
                        return TnpResolutionOutcome::Resolved(exact.clone());
                    }
                    return TnpResolutionOutcome::AmbiguousSplit(exact.clone());
                }
            }
        }
        let mut matched: Vec<u32> = self
            .edge_id_to_key
            .iter()
            .filter(|(_, ek)| {
                let same = |x: &TnpFaceKey, y: &TnpFaceKey| {
                    x.feature_id == y.feature_id
                        && x.role == y.role
                        && x.local_index == y.local_index
                };
                (same(&ek.face_a, &key.face_a) && same(&ek.face_b, &key.face_b))
                    || (same(&ek.face_a, &key.face_b) && same(&ek.face_b, &key.face_a))
            })
            .map(|(&eid, _)| eid)
            .collect();
        matched.sort_unstable();
        if matched.is_empty() {
            return TnpResolutionOutcome::Missing;
        }
        if matched.len() == 1 {
            return TnpResolutionOutcome::Resolved(matched);
        }
        match policy {
            TnpResolutionPolicy::AllDescendants => TnpResolutionOutcome::Resolved(matched),
            TnpResolutionPolicy::ExactOne | TnpResolutionPolicy::RequireUserSelection => {
                TnpResolutionOutcome::AmbiguousSplit(matched)
            }
        }
    }

    /// Resolves an edge by exact `TnpEdgeKey` first, then by parent-face pair across splits
    /// (`TnpResolutionPolicy::AllDescendants`).
    pub fn resolve_edge(&self, key: &TnpEdgeKey) -> Vec<u32> {
        match self.resolve_edge_with_policy(key, TnpResolutionPolicy::AllDescendants) {
            TnpResolutionOutcome::Resolved(ids) | TnpResolutionOutcome::AmbiguousSplit(ids) => ids,
            TnpResolutionOutcome::Missing => Vec::new(),
        }
    }
}

/// Hybrid industrial resolver: resolves by exact OCCT `BRepTools_History` TNP key FIRST;
/// falls back to geometric [`crate::FaceSignature`] ONLY when no TNP history is present (e.g. imported STEP).
pub fn resolve_face_tnp_or_signature(
    registry: Option<&TnpRegistry>,
    mesh: &RenderMesh,
    tnp_key: Option<&TnpFaceKey>,
    signature: Option<&crate::FaceSignature>,
) -> Vec<u32> {
    if let (Some(reg), Some(key)) = (registry, tnp_key) {
        let hits = reg.resolve_face(key);
        if !hits.is_empty() {
            return hits;
        }
    }
    if let Some(sig) = signature {
        let res = crate::naming::resolve_faces(mesh, &[], std::slice::from_ref(sig));
        if !res.ids.is_empty() {
            return res.ids;
        }
    }
    Vec::new()
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_kernel::PlaneFrame;

    #[test]
    fn tnp_brep_tools_history_survives_dramatic_resize_and_face_split() {
        // 1. Create a 40x40x20 mm rectangular boss via ExtrudePolygon (Feature #1)
        let poly_small = vec![[-20.0, -20.0], [20.0, -20.0], [20.0, 20.0], [-20.0, 20.0]];
        let boss_small =
            BrepSolid::extrude_polygon(PlaneFrame::top(), &poly_small, 20.0, false).unwrap();
        let reg1 = TnpRegistry::from_generated_solid(1, &boss_small);

        // Locate the logical CapTop face key and Side(0) face key + their intersection edge key
        let top_fid = reg1
            .face_id_to_key
            .iter()
            .find(|(_, k)| k.role == TnpRole::CapTop)
            .map(|(&fid, _)| fid)
            .expect("ExtrudePolygon must produce CapTop in OCCT history");
        let top_key = reg1.face_id_to_key[&top_fid].clone();

        let side0_fid = reg1
            .face_id_to_key
            .iter()
            .find(|(_, k)| k.role == TnpRole::Side && k.local_index == 0)
            .map(|(&fid, _)| fid)
            .expect("ExtrudePolygon must produce Side(0) in OCCT history");
        let side0_key = reg1.face_id_to_key[&side0_fid].clone();

        let top_side0_edge_key = reg1
            .edge_id_to_key
            .values()
            .find(|ek| {
                (ek.face_a == top_key && ek.face_b == side0_key)
                    || (ek.face_b == top_key && ek.face_a == side0_key)
            })
            .cloned()
            .expect("Intersection edge between CapTop and Side(0) must have canonical TnpEdgeKey");

        // 2. Cut a deep central slot completely splitting CapTop into 2 separate faces! (Feature #2)
        let slot = BrepSolid::make_box([10.0, 15.0, 60.0], [-5.0, 10.0, -30.0]).unwrap();
        let reg_slot = TnpRegistry::from_generated_solid(2, &slot);
        let slotted = boss_small.cut(&slot).unwrap();
        let reg2 = TnpRegistry::propagate_operation(2, &reg1, Some(&reg_slot), &slotted);

        // OCCT BRepTools_History must trace the split CapTop into 2 faces sharing (feat=1, CapTop)!
        let resolved_top_after_split = reg2.resolve_face(&top_key);
        assert!(
            !resolved_top_after_split.is_empty(),
            "CapTop must survive slot cut via BRepTools_History"
        );
        let split_count = reg2
            .face_id_to_key
            .values()
            .filter(|k| k.feature_id == 1 && k.role == TnpRole::CapTop)
            .count();
        assert_eq!(
            split_count, 2,
            "Splitting CapTop with a through-slot must produce exactly 2 tracked TNP split faces"
        );

        // 3. Dramatically resize boss 3x (40 -> 120 mm, height 20 -> 55 mm) where EVERY centroid & area fails signature matching!
        let poly_big = vec![[-60.0, -60.0], [60.0, -60.0], [60.0, 60.0], [-60.0, 60.0]];
        let boss_big =
            BrepSolid::extrude_polygon(PlaneFrame::top(), &poly_big, 55.0, false).unwrap();
        let reg_big = TnpRegistry::from_generated_solid(1, &boss_big);
        assert_eq!(reg_big.resolve_face(&top_key).len(), 1);
        assert_eq!(reg_big.resolve_edge(&top_side0_edge_key).len(), 1);

        // 4. Policy enforcement on split CapTop: ExactOne/RequireUserSelection flag AmbiguousSplit
        // when the exact split_index=0 key no longer exists uniquely and multiple splits survive.
        let mut reg_ambig = TnpRegistry::new();
        let parent_key = TnpFaceKey {
            feature_id: 1,
            role: TnpRole::CapTop,
            local_index: 0,
            split_index: 0,
        };
        reg_ambig.face_id_to_key.insert(
            10,
            TnpFaceKey {
                feature_id: 1,
                role: TnpRole::CapTop,
                local_index: 0,
                split_index: 1,
            },
        );
        reg_ambig.face_id_to_key.insert(
            11,
            TnpFaceKey {
                feature_id: 1,
                role: TnpRole::CapTop,
                local_index: 0,
                split_index: 2,
            },
        );
        reg_ambig.rebuild_reverse_face_index();
        assert_eq!(
            reg_ambig.resolve_face_with_policy(&parent_key, TnpResolutionPolicy::ExactOne),
            TnpResolutionOutcome::AmbiguousSplit(vec![10, 11])
        );
        assert_eq!(
            reg_ambig
                .resolve_face_with_policy(&parent_key, TnpResolutionPolicy::RequireUserSelection),
            TnpResolutionOutcome::AmbiguousSplit(vec![10, 11])
        );
        assert_eq!(
            reg_ambig.resolve_face_with_policy(&parent_key, TnpResolutionPolicy::AllDescendants),
            TnpResolutionOutcome::Resolved(vec![10, 11])
        );

        // 5. Symmetric edge policy enforcement: a split edge returns AmbiguousSplit under
        // ExactOne / RequireUserSelection and Resolved under AllDescendants.
        let mut reg_edge_ambig = TnpRegistry::new();
        let side_key = TnpFaceKey {
            feature_id: 1,
            role: TnpRole::Side,
            local_index: 0,
            split_index: 0,
        };
        let parent_edge_key = TnpEdgeKey::canonical(parent_key.clone(), side_key.clone(), 0);
        let seg1 = TnpEdgeKey::canonical(
            TnpFaceKey {
                feature_id: 1,
                role: TnpRole::CapTop,
                local_index: 0,
                split_index: 1,
            },
            side_key.clone(),
            0,
        );
        let seg2 = TnpEdgeKey::canonical(
            TnpFaceKey {
                feature_id: 1,
                role: TnpRole::CapTop,
                local_index: 0,
                split_index: 2,
            },
            side_key,
            0,
        );
        reg_edge_ambig.edge_id_to_key.insert(21, seg1.clone());
        reg_edge_ambig.edge_id_to_key.insert(22, seg2.clone());
        reg_edge_ambig.key_to_edge_ids.insert(seg1, vec![21]);
        reg_edge_ambig.key_to_edge_ids.insert(seg2, vec![22]);
        assert_eq!(
            reg_edge_ambig
                .resolve_edge_with_policy(&parent_edge_key, TnpResolutionPolicy::ExactOne),
            TnpResolutionOutcome::AmbiguousSplit(vec![21, 22])
        );
        assert_eq!(
            reg_edge_ambig.resolve_edge_with_policy(
                &parent_edge_key,
                TnpResolutionPolicy::RequireUserSelection
            ),
            TnpResolutionOutcome::AmbiguousSplit(vec![21, 22])
        );
        assert_eq!(
            reg_edge_ambig
                .resolve_edge_with_policy(&parent_edge_key, TnpResolutionPolicy::AllDescendants),
            TnpResolutionOutcome::Resolved(vec![21, 22])
        );
    }
}
