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

use hainbuch_kernel::{BrepSolid, FaceHistoryRole};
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

impl std::fmt::Display for TnpFaceKey {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.split_index == 0 {
            write!(
                f,
                "F{}:{:?}[{}]",
                self.feature_id, self.role, self.local_index
            )
        } else {
            write!(
                f,
                "F{}:{:?}[{}#{}]",
                self.feature_id, self.role, self.local_index, self.split_index
            )
        }
    }
}

/// Stable topological provenance key identifying a B-Rep edge as the intersection of two named faces.
#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct TnpEdgeKey {
    pub face_a: TnpFaceKey,
    pub face_b: TnpFaceKey,
    pub intersection_index: u32,
}

impl std::fmt::Display for TnpEdgeKey {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "E({}∩{}#{})",
            self.face_a, self.face_b, self.intersection_index
        )
    }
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

/// Persistent split-ancestry edge recording that a parent face split into strictly unique
/// non-zero child keys across a boolean, direct-edit, or modification operation.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TnpSplitLink {
    pub parent: TnpFaceKey,
    pub children: Vec<TnpFaceKey>,
}

/// Persistent merge-ancestry edge recording that two or more input faces (`parents`) coalesced
/// into one surviving canonical output face (`merged`) — e.g. via OCCT `UnifySameDomain` —
/// so every merged parent key remains tracked and deterministically resolvable with full
/// provenance instead of silently dropping secondary parents to `Missing`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TnpMergeLink {
    pub merged: TnpFaceKey,
    pub parents: Vec<TnpFaceKey>,
}

/// Multi-factor geometric fingerprint captured per named B-Rep face for TNP 3.0 deterministic
/// tie-breaking across complex multi-splits (strictly supplemental to OCCT BRepTools_History;
/// NEVER overrides deleted `Missing` keys).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TnpGeometryFingerprint {
    pub surface_kind: hainbuch_kernel::SurfaceKind,
    pub adjacency_hash: u64,
    pub area_mm2: f64,
    pub centroid_mm: [f64; 3],
    pub normal: [f64; 3],
}

/// Multi-factor geometric fingerprint captured per named B-Rep edge for TNP 3.0 persistent
/// edge verification across parametric rebuilds and split tie-breaking (strictly fail-closed on
/// deleted edges).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TnpEdgeFingerprint {
    pub curve_kind: hainbuch_kernel::CurveKind,
    pub length_mm: f64,
    pub midpoint_mm: [f64; 3],
    pub tangent: [f64; 3],
    pub bbox_min_mm: [f64; 3],
    pub bbox_max_mm: [f64; 3],
    pub is_circular: bool,
    pub radius_mm: f64,
}

/// Live TNP registry mapping current B-Rep `face_id` / `edge_id` (1-based OCCT indices)
/// to/from stable [`TnpFaceKey`] and [`TnpEdgeKey`] descriptors, plus persistent split ancestry
/// and TNP 3.0 dimensionless multi-factor geometric fingerprints.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TnpRegistry {
    pub face_id_to_key: HashMap<u32, TnpFaceKey>,
    pub key_to_face_ids: HashMap<TnpFaceKey, Vec<u32>>,
    pub edge_id_to_key: HashMap<u32, TnpEdgeKey>,
    pub key_to_edge_ids: HashMap<TnpEdgeKey, Vec<u32>>,
    /// Append-only split-ancestry DAG mapping every split parent key to its unique child keys.
    /// Separates persistent face identity (unique non-zero `split_index` per split child) from
    /// parent ancestry and resolution policy.
    #[serde(default)]
    pub split_ancestry: Vec<TnpSplitLink>,
    /// Append-only merge-ancestry DAG mapping every merged surviving canonical face key to all
    /// distinct parent face keys that coalesced into it (e.g. coplanar/coaxial `UnifySameDomain`).
    #[serde(default)]
    pub merge_ancestry: Vec<TnpMergeLink>,
    /// TNP 3.0 multi-factor geometric face fingerprints keyed by persistent [`TnpFaceKey`].
    #[serde(default)]
    pub face_fingerprints: HashMap<TnpFaceKey, TnpGeometryFingerprint>,
    /// TNP 3.0 multi-factor geometric edge fingerprints keyed by persistent [`TnpEdgeKey`].
    #[serde(default)]
    pub edge_fingerprints: HashMap<TnpEdgeKey, TnpEdgeFingerprint>,
    /// Characteristic bounding diagonal of the solid (mm) for scale-invariant dimensionless scoring.
    #[serde(default)]
    pub characteristic_length_mm: f64,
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
        let mut seen_pair: std::collections::HashSet<(u32, TnpRole, u32)> =
            std::collections::HashSet::with_capacity(hist.entries.len());
        let mut grouped_out: Vec<(u32, Vec<(TnpRole, u32)>)> = Vec::new();
        let mut out_idx_map: HashMap<u32, usize> = HashMap::new();
        let mut group_counts: HashMap<(TnpRole, u32), usize> = HashMap::new();
        for entry in &hist.entries {
            if entry.out_face_id == 0 {
                continue;
            }
            let role = TnpRole::from_kernel(entry.role);
            if !seen_pair.insert((entry.out_face_id, role, entry.source_id)) {
                continue;
            }
            *group_counts.entry((role, entry.source_id)).or_insert(0) += 1;
            if let Some(&slot) = out_idx_map.get(&entry.out_face_id) {
                grouped_out[slot].1.push((role, entry.source_id));
            } else {
                let slot = grouped_out.len();
                out_idx_map.insert(entry.out_face_id, slot);
                grouped_out.push((entry.out_face_id, vec![(role, entry.source_id)]));
            }
        }
        let mut next_split_for_group: HashMap<(TnpRole, u32), u32> = HashMap::new();
        let mut new_splits: HashMap<TnpFaceKey, Vec<TnpFaceKey>> = HashMap::new();
        let mut new_merges: Vec<(TnpFaceKey, Vec<TnpFaceKey>)> = Vec::new();
        for (out_face_id, sources) in grouped_out {
            let mut cand_keys: Vec<TnpFaceKey> = Vec::with_capacity(sources.len());
            for (role, source_id) in sources {
                let count = group_counts.get(&(role, source_id)).copied().unwrap_or(1);
                let split_index = if count <= 1 {
                    0
                } else {
                    let s = next_split_for_group.entry((role, source_id)).or_insert(0);
                    *s = s.saturating_add(1).max(1);
                    *s
                };
                let key = TnpFaceKey {
                    feature_id,
                    role,
                    local_index: source_id,
                    split_index,
                };
                if count >= 2 {
                    let parent = TnpFaceKey {
                        feature_id,
                        role,
                        local_index: source_id,
                        split_index: 0,
                    };
                    new_splits.entry(parent).or_default().push(key.clone());
                }
                cand_keys.push(key);
            }
            cand_keys.sort();
            cand_keys.dedup();
            if let Some(primary) = cand_keys.first().cloned() {
                if cand_keys.len() >= 2 {
                    new_merges.push((primary.clone(), cand_keys));
                }
                reg.face_id_to_key.insert(out_face_id, primary);
            }
        }
        for (parent, children) in new_splits {
            reg.record_split_link(parent, children);
        }
        for (merged, parents) in new_merges {
            reg.record_merge_link(merged, parents);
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

    fn record_split_link(&mut self, parent: TnpFaceKey, children: Vec<TnpFaceKey>) {
        if children.is_empty() {
            return;
        }
        if let Some(existing) = self
            .split_ancestry
            .iter_mut()
            .find(|link| link.parent == parent)
        {
            for ch in children {
                if !existing.children.contains(&ch) {
                    existing.children.push(ch);
                }
            }
        } else {
            self.split_ancestry.push(TnpSplitLink { parent, children });
        }
    }

    fn record_merge_link(&mut self, merged: TnpFaceKey, mut parents: Vec<TnpFaceKey>) {
        parents.sort();
        parents.dedup();
        if parents.len() < 2 {
            return;
        }
        if let Some(existing) = self
            .merge_ancestry
            .iter_mut()
            .find(|link| link.merged == merged)
        {
            for p in parents {
                if !existing.parents.contains(&p) {
                    existing.parents.push(p);
                }
            }
            existing.parents.sort();
            existing.parents.dedup();
        } else {
            self.merge_ancestry.push(TnpMergeLink { merged, parents });
        }
    }

    /// Returns all merged parent keys recorded for canonical surviving key `merged` (empty if unmerged).
    pub fn merged_parents_of(&self, merged: &TnpFaceKey) -> Vec<TnpFaceKey> {
        self.merge_ancestry
            .iter()
            .find(|link| &link.merged == merged)
            .map(|link| link.parents.clone())
            .unwrap_or_default()
    }

    /// Propagates stable face keys across a Boolean (`Fuse`/`Cut`/`Common`), `Fillet`, `Chamfer`,
    /// or `Shell` operation using the exact OCCT `BRepTools_History` recorded on `result_solid`!
    ///
    /// Persistent identity invariants:
    /// - A 1-to-1 surviving face retains its exact `base_key` (`split_index` unchanged).
    /// - A face that splits into `>= 2` descendants NEVER reuses the parent's `split_index`:
    ///   EVERY split child receives a strictly unique, non-zero `split_index >= 1`, and the
    ///   `parent -> [children]` edge is recorded in `split_ancestry` so both individual split
    ///   children and original unsplit parent references resolve unambiguously under policy.
    /// - When 2+ input faces merge into one output face (e.g. via `UnifySameDomain`), EVERY
    ///   parent key is preserved via `merge_ancestry` (`merged <- [parent_1, parent_2, ...]`)
    ///   while `face_id_to_key` keeps a strict 1-to-1 bijection on live output faces.
    pub fn propagate_operation(
        feature_id: u32,
        prev_a: &TnpRegistry,
        prev_b: Option<&TnpRegistry>,
        result_solid: &BrepSolid,
    ) -> Self {
        let mut next = Self::new();
        let hist = result_solid.operation_history();

        // Inherit full persistent split-ancestry and merge-ancestry DAGs from both input registries.
        for link in prev_a
            .split_ancestry
            .iter()
            .chain(prev_b.into_iter().flat_map(|b| b.split_ancestry.iter()))
        {
            next.record_split_link(link.parent.clone(), link.children.clone());
        }
        for link in prev_a
            .merge_ancestry
            .iter()
            .chain(prev_b.into_iter().flat_map(|b| b.merge_ancestry.iter()))
        {
            next.record_merge_link(link.merged.clone(), link.parents.clone());
        }

        // Track maximum allocated split_index per (feature_id, role, local_index) AND occupied
        // (feature_id, role, local_index) slots across all live input keys & split/merge ancestry so:
        // - Sequential splits never collide even if an earlier sibling was removed.
        // - Multi-op features calling `propagate_operation` repeatedly with the same `feature_id`
        //   (e.g. `CircularHolePattern` 6x holes, `LinearPattern`, multi-profile extrudes) allocate
        //   strictly distinct `local_index` values instead of aliasing all instances to one key!
        let mut max_split: HashMap<(u32, TnpRole, u32), u32> = HashMap::new();
        let mut occupied_slots: std::collections::HashSet<(u32, TnpRole, u32)> =
            std::collections::HashSet::new();
        let mut max_local_for_role: HashMap<(u32, TnpRole), u32> = HashMap::new();
        let mut track_key = |k: &TnpFaceKey| {
            let e = max_split
                .entry((k.feature_id, k.role, k.local_index))
                .or_insert(0);
            *e = (*e).max(k.split_index);
            occupied_slots.insert((k.feature_id, k.role, k.local_index));
            let ml = max_local_for_role
                .entry((k.feature_id, k.role))
                .or_insert(0);
            *ml = (*ml).max(k.local_index);
        };
        for k in prev_a
            .face_id_to_key
            .values()
            .chain(prev_b.into_iter().flat_map(|b| b.face_id_to_key.values()))
        {
            track_key(k);
        }
        for link in &next.split_ancestry {
            track_key(&link.parent);
            for ch in &link.children {
                track_key(ch);
            }
        }
        for link in &next.merge_ancestry {
            track_key(&link.merged);
            for p in &link.parents {
                track_key(p);
            }
        }

        // Pass 1: Group ALL distinct `(out_face_id, role, source_id)` provenance entries per output
        // face (NEVER dropping secondary merged parents!) and count surviving output faces per
        // source face so 1-to-1 survival vs >=2-way splitting is known exactly beforehand.
        let mut seen_pair: std::collections::HashSet<(u32, FaceHistoryRole, u32)> =
            std::collections::HashSet::with_capacity(hist.entries.len());
        let mut grouped_out: Vec<(u32, Vec<hainbuch_kernel::FaceHistoryEntry>)> = Vec::new();
        let mut out_idx_map: HashMap<u32, usize> = HashMap::new();
        let mut count_a: HashMap<u32, usize> = HashMap::new();
        let mut count_b: HashMap<u32, usize> = HashMap::new();
        let mut count_gen: HashMap<(TnpRole, u32), usize> = HashMap::new();
        for entry in &hist.entries {
            if entry.out_face_id == 0 {
                continue;
            }
            if !seen_pair.insert((entry.out_face_id, entry.role, entry.source_id)) {
                continue;
            }
            match entry.role {
                FaceHistoryRole::FromInputA => {
                    *count_a.entry(entry.source_id).or_insert(0) += 1;
                }
                FaceHistoryRole::FromInputB => {
                    *count_b.entry(entry.source_id).or_insert(0) += 1;
                }
                other => {
                    *count_gen
                        .entry((TnpRole::from_kernel(other), entry.source_id))
                        .or_insert(0) += 1;
                }
            }
            if let Some(&slot) = out_idx_map.get(&entry.out_face_id) {
                grouped_out[slot].1.push(entry.clone());
            } else {
                let slot = grouped_out.len();
                out_idx_map.insert(entry.out_face_id, slot);
                grouped_out.push((entry.out_face_id, vec![entry.clone()]));
            }
        }

        let mut new_splits: HashMap<TnpFaceKey, Vec<TnpFaceKey>> = HashMap::new();
        let mut new_merges: Vec<(TnpFaceKey, Vec<TnpFaceKey>)> = Vec::new();
        let mut gen_next_split: HashMap<(TnpRole, u32), u32> = HashMap::new();
        let mut op_fresh_local: HashMap<(u8, TnpRole, u32), u32> = HashMap::new();
        let mut alloc_fresh_local = |tag: u8, role: TnpRole, source_id: u32| -> u32 {
            if let Some(&existing) = op_fresh_local.get(&(tag, role, source_id)) {
                return existing;
            }
            let chosen = if occupied_slots.insert((feature_id, role, source_id)) {
                let ml = max_local_for_role.entry((feature_id, role)).or_insert(0);
                *ml = (*ml).max(source_id);
                source_id
            } else {
                let ml = max_local_for_role.entry((feature_id, role)).or_insert(0);
                *ml = ml.saturating_add(1).max(1);
                occupied_slots.insert((feature_id, role, *ml));
                *ml
            };
            op_fresh_local.insert((tag, role, source_id), chosen);
            chosen
        };
        let mut assigned_live_keys: std::collections::HashSet<TnpFaceKey> =
            std::collections::HashSet::with_capacity(grouped_out.len());

        // Pass 2: Assign strictly unique persistent canonical keys per live output face, recording
        // exact parent -> children split links AND full merged <- [parents] merge provenance!
        for (out_face_id, entries) in &grouped_out {
            let mut candidates: Vec<(u8, TnpFaceKey)> = Vec::with_capacity(entries.len());
            for entry in entries {
                let (priority, key) = match entry.role {
                    FaceHistoryRole::FromInputA => {
                        let k = if let Some(base_key) = prev_a.face_id_to_key.get(&entry.source_id)
                        {
                            let n_out = count_a.get(&entry.source_id).copied().unwrap_or(1);
                            if n_out <= 1 {
                                base_key.clone()
                            } else {
                                let m = max_split
                                    .entry((
                                        base_key.feature_id,
                                        base_key.role,
                                        base_key.local_index,
                                    ))
                                    .or_insert(base_key.split_index);
                                *m = m.saturating_add(1).max(1);
                                let child_key = TnpFaceKey {
                                    feature_id: base_key.feature_id,
                                    role: base_key.role,
                                    local_index: base_key.local_index,
                                    split_index: *m,
                                };
                                new_splits
                                    .entry(base_key.clone())
                                    .or_default()
                                    .push(child_key.clone());
                                child_key
                            }
                        } else {
                            let n_out = count_a.get(&entry.source_id).copied().unwrap_or(1);
                            let loc = alloc_fresh_local(1, TnpRole::Imported, entry.source_id);
                            let split_index = if n_out <= 1 {
                                0
                            } else {
                                let m = max_split
                                    .entry((feature_id, TnpRole::Imported, loc))
                                    .or_insert(0);
                                *m = m.saturating_add(1).max(1);
                                *m
                            };
                            let k = TnpFaceKey {
                                feature_id,
                                role: TnpRole::Imported,
                                local_index: loc,
                                split_index,
                            };
                            if n_out >= 2 {
                                let parent = TnpFaceKey {
                                    feature_id,
                                    role: TnpRole::Imported,
                                    local_index: loc,
                                    split_index: 0,
                                };
                                new_splits.entry(parent).or_default().push(k.clone());
                            }
                            k
                        };
                        (0_u8, k)
                    }
                    FaceHistoryRole::FromInputB => {
                        let k = if let Some(b_reg) = prev_b {
                            if let Some(b_key) = b_reg.face_id_to_key.get(&entry.source_id) {
                                let n_out = count_b.get(&entry.source_id).copied().unwrap_or(1);
                                if n_out <= 1 {
                                    b_key.clone()
                                } else {
                                    let m = max_split
                                        .entry((b_key.feature_id, b_key.role, b_key.local_index))
                                        .or_insert(b_key.split_index);
                                    *m = m.saturating_add(1).max(1);
                                    let child_key = TnpFaceKey {
                                        feature_id: b_key.feature_id,
                                        role: b_key.role,
                                        local_index: b_key.local_index,
                                        split_index: *m,
                                    };
                                    new_splits
                                        .entry(b_key.clone())
                                        .or_default()
                                        .push(child_key.clone());
                                    child_key
                                }
                            } else {
                                let n_out = count_b.get(&entry.source_id).copied().unwrap_or(1);
                                let loc = alloc_fresh_local(2, TnpRole::Side, entry.source_id);
                                let split_index = if n_out <= 1 {
                                    0
                                } else {
                                    let m = max_split
                                        .entry((feature_id, TnpRole::Side, loc))
                                        .or_insert(0);
                                    *m = m.saturating_add(1).max(1);
                                    *m
                                };
                                let k = TnpFaceKey {
                                    feature_id,
                                    role: TnpRole::Side,
                                    local_index: loc,
                                    split_index,
                                };
                                if n_out >= 2 {
                                    let parent = TnpFaceKey {
                                        feature_id,
                                        role: TnpRole::Side,
                                        local_index: loc,
                                        split_index: 0,
                                    };
                                    new_splits.entry(parent).or_default().push(k.clone());
                                }
                                k
                            }
                        } else {
                            let n_out = count_b.get(&entry.source_id).copied().unwrap_or(1);
                            let loc = alloc_fresh_local(2, TnpRole::Side, entry.source_id);
                            let split_index = if n_out <= 1 {
                                0
                            } else {
                                let m = max_split
                                    .entry((feature_id, TnpRole::Side, loc))
                                    .or_insert(0);
                                *m = m.saturating_add(1).max(1);
                                *m
                            };
                            let k = TnpFaceKey {
                                feature_id,
                                role: TnpRole::Side,
                                local_index: loc,
                                split_index,
                            };
                            if n_out >= 2 {
                                let parent = TnpFaceKey {
                                    feature_id,
                                    role: TnpRole::Side,
                                    local_index: loc,
                                    split_index: 0,
                                };
                                new_splits.entry(parent).or_default().push(k.clone());
                            }
                            k
                        };
                        (1_u8, k)
                    }
                    other => {
                        let role = TnpRole::from_kernel(other);
                        let n_out = count_gen
                            .get(&(role, entry.source_id))
                            .copied()
                            .unwrap_or(1);
                        let loc = alloc_fresh_local(3, role, entry.source_id);
                        let split_index = if n_out <= 1 {
                            0
                        } else {
                            let s = gen_next_split.entry((role, loc)).or_insert(0);
                            *s = s.saturating_add(1).max(1);
                            *s
                        };
                        let gen_key = TnpFaceKey {
                            feature_id,
                            role,
                            local_index: loc,
                            split_index,
                        };
                        if n_out >= 2 {
                            let parent = TnpFaceKey {
                                feature_id,
                                role,
                                local_index: loc,
                                split_index: 0,
                            };
                            new_splits.entry(parent).or_default().push(gen_key.clone());
                        }
                        (2_u8, gen_key)
                    }
                };
                candidates.push((priority, key));
            }
            // Deterministic canonical primary key selection: prefer FromInputA over FromInputB
            // over newly generated, and break ties lexicographically by TnpFaceKey (independent
            // of OCCT internal TopTools_IndexedMapOfShape traversal order).
            candidates.sort();
            let mut distinct_parents: Vec<TnpFaceKey> = Vec::with_capacity(candidates.len());
            for (_, k) in candidates {
                if !distinct_parents.contains(&k) {
                    distinct_parents.push(k);
                }
            }
            let Some(mut primary_key) = distinct_parents.first().cloned() else {
                continue;
            };
            // Hard bijective invariant guard: if two distinct output faces ever map to the same
            // live key (e.g. fusing a cloned body with overlapping prev_b keys), disambiguate cleanly.
            if !assigned_live_keys.insert(primary_key.clone()) {
                let m = max_split
                    .entry((
                        primary_key.feature_id,
                        primary_key.role,
                        primary_key.local_index,
                    ))
                    .or_insert(primary_key.split_index);
                *m = m.saturating_add(1).max(1);
                primary_key.split_index = *m;
                assigned_live_keys.insert(primary_key.clone());
            }
            if distinct_parents.len() >= 2 {
                new_merges.push((primary_key.clone(), distinct_parents));
            }
            next.face_id_to_key.insert(*out_face_id, primary_key);
        }
        for (parent, children) in new_splits {
            next.record_split_link(parent, children);
        }
        for (merged, parents) in new_merges {
            next.record_merge_link(merged, parents);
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

    /// Traverses `self.split_ancestry` and `self.merge_ancestry` transitively forward from `key`,
    /// returning all strictly descendant/merged [`TnpFaceKey`]s created by one or more sequential
    /// splits or coplanar/coaxial face merges starting from `key`.
    fn collect_descendant_face_keys(&self, key: &TnpFaceKey) -> Vec<TnpFaceKey> {
        let mut visited: std::collections::HashSet<TnpFaceKey> = std::collections::HashSet::new();
        let mut queue: std::collections::VecDeque<TnpFaceKey> = std::collections::VecDeque::new();
        visited.insert(key.clone());
        queue.push_back(key.clone());
        let mut out = Vec::new();
        while let Some(cur) = queue.pop_front() {
            for link in &self.split_ancestry {
                if link.parent == cur {
                    for ch in &link.children {
                        if visited.insert(ch.clone()) {
                            out.push(ch.clone());
                            queue.push_back(ch.clone());
                        }
                    }
                }
            }
            for link in &self.merge_ancestry {
                if link.parents.contains(&cur) && visited.insert(link.merged.clone()) {
                    out.push(link.merged.clone());
                    queue.push_back(link.merged.clone());
                }
            }
        }
        out
    }

    /// Resolves a face using an explicit [`TnpResolutionPolicy`] so single-face operations never
    /// silently attach to multiple split descendants, while every individual split child retains
    /// a strictly unique persistent identity (`split_index >= 1`).
    pub fn resolve_face_with_policy(
        &self,
        key: &TnpFaceKey,
        policy: TnpResolutionPolicy,
    ) -> TnpResolutionOutcome {
        // Legacy manual registries (without `split_ancestry`) may insert both `split_index = 0`
        // and `split_index > 0` for the same parent face; detect that case so parent lookup still
        // surfaces all siblings instead of hiding split children.
        let has_legacy_split_siblings = key.split_index == 0
            && self.split_ancestry.is_empty()
            && self.face_id_to_key.values().any(|k| {
                k.feature_id == key.feature_id
                    && k.role == key.role
                    && k.local_index == key.local_index
                    && k.split_index > 0
            });

        // 1. Exact live persistent identity match (covers unsplit faces AND unique split children).
        if !has_legacy_split_siblings {
            if let Some(exact) = self.key_to_face_ids.get(key) {
                if !exact.is_empty() {
                    if exact.len() == 1 || matches!(policy, TnpResolutionPolicy::AllDescendants) {
                        return TnpResolutionOutcome::Resolved(exact.clone());
                    }
                    return TnpResolutionOutcome::AmbiguousSplit(exact.clone());
                }
            }
        }

        // 2. Explicit persistent split-ancestry DAG traversal (handles sequential multi-splits
        //    precisely without conflating unrelated siblings).
        let desc_keys = self.collect_descendant_face_keys(key);
        if !desc_keys.is_empty() {
            let mut desc_ids = Vec::new();
            for dk in &desc_keys {
                if let Some(fids) = self.key_to_face_ids.get(dk) {
                    desc_ids.extend_from_slice(fids);
                }
            }
            desc_ids.sort_unstable();
            desc_ids.dedup();
            if desc_ids.is_empty() {
                return TnpResolutionOutcome::Missing;
            }
            if desc_ids.len() == 1 {
                return TnpResolutionOutcome::Resolved(desc_ids);
            }
            return match policy {
                TnpResolutionPolicy::AllDescendants => TnpResolutionOutcome::Resolved(desc_ids),
                TnpResolutionPolicy::ExactOne | TnpResolutionPolicy::RequireUserSelection => {
                    TnpResolutionOutcome::AmbiguousSplit(desc_ids)
                }
            };
        }

        // 3. Fallback for unsplit parent queries (`split_index == 0`) against manually populated
        //    registries that have no `split_ancestry` links. Deleted specific split children
        //    (`split_index > 0`) strictly return `Missing` and NEVER hijack surviving siblings!
        if key.split_index != 0 {
            return TnpResolutionOutcome::Missing;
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

    /// Populates TNP 3.0 multi-factor geometric face & edge fingerprints (`surface_kind`, sorted
    /// neighbor-key `adjacency_hash`, `area_mm2`, `centroid_mm`, `normal`, `curve_kind`, `length_mm`,
    /// `midpoint_mm`, `tangent`) and part `characteristic_length_mm` from an already-tessellated
    /// `RenderMesh` and its source `BrepSolid`. Zero extra tessellation overhead.
    pub fn populate_fingerprints_from_mesh(
        &mut self,
        mesh: &hainbuch_kernel::RenderMesh,
        solid: &BrepSolid,
    ) {
        use std::hash::{Hash, Hasher};

        self.face_fingerprints.clear();
        self.edge_fingerprints.clear();

        // Compute scale-invariant characteristic length L_char = solid bounding diagonal (mm).
        // Prefer lossless floating-origin `local_positions` when present so L_char is immune to
        // raw f32 world-coordinate quantization at 250 m / 750 m offsets.
        let mut bmin = [f64::INFINITY; 3];
        let mut bmax = [f64::NEG_INFINITY; 3];
        let verts = if mesh.has_floating_origin_local() {
            &mesh.local_positions
        } else {
            &mesh.positions
        };
        for p in verts {
            for k in 0..3 {
                let v = f64::from(p[k]);
                if v.is_finite() {
                    bmin[k] = bmin[k].min(v);
                    bmax[k] = bmax[k].max(v);
                }
            }
        }
        self.characteristic_length_mm = if bmin[0].is_finite() && bmax[0].is_finite() {
            ((bmax[0] - bmin[0]).powi(2)
                + (bmax[1] - bmin[1]).powi(2)
                + (bmax[2] - bmin[2]).powi(2))
            .sqrt()
            .max(1e-3)
        } else {
            1.0
        };

        let adj = solid.edge_face_adjacency();
        let mut neighbors: HashMap<u32, Vec<TnpFaceKey>> = HashMap::new();
        for a in adj {
            if a.face_a == 0 || a.face_b == 0 {
                continue;
            }
            if let (Some(ka), Some(kb)) = (
                self.face_id_to_key.get(&a.face_a).cloned(),
                self.face_id_to_key.get(&a.face_b).cloned(),
            ) {
                neighbors.entry(a.face_a).or_default().push(kb);
                neighbors.entry(a.face_b).or_default().push(ka);
            }
        }

        for f in &mesh.faces {
            let Some(key) = self.face_id_to_key.get(&f.id).cloned() else {
                continue;
            };
            let mut nbr_keys = neighbors.remove(&f.id).unwrap_or_default();
            nbr_keys.sort();
            nbr_keys.dedup();
            let mut hasher = std::collections::hash_map::DefaultHasher::new();
            nbr_keys.hash(&mut hasher);
            let adjacency_hash = hasher.finish();
            self.face_fingerprints.insert(
                key,
                TnpGeometryFingerprint {
                    surface_kind: f.surface_type,
                    adjacency_hash,
                    area_mm2: f.area_mm2,
                    centroid_mm: f.centroid_world_f64(),
                    normal: [
                        f64::from(f.normal[0]),
                        f64::from(f.normal[1]),
                        f64::from(f.normal[2]),
                    ],
                },
            );
        }

        for e in &mesh.edges {
            let Some(ek) = self.edge_id_to_key.get(&e.id).cloned() else {
                continue;
            };
            self.edge_fingerprints.insert(
                ek,
                TnpEdgeFingerprint {
                    curve_kind: e.curve_type,
                    length_mm: e.length_mm,
                    midpoint_mm: e.midpoint_world_f64(),
                    tangent: [
                        f64::from(e.tangent[0]),
                        f64::from(e.tangent[1]),
                        f64::from(e.tangent[2]),
                    ],
                    bbox_min_mm: e.bbox_min_world_f64(),
                    bbox_max_mm: e.bbox_max_world_f64(),
                    is_circular: e.is_circular,
                    radius_mm: e.radius_mm,
                },
            );
        }
    }

    /// Returns a human-readable list of bijective and geometric completeness violations (empty iff
    /// the registry is 100% complete and bijective for `1..=face_count`).
    pub fn completeness_issues(
        &self,
        face_count: usize,
        mesh: Option<&hainbuch_kernel::RenderMesh>,
    ) -> Vec<String> {
        let mut issues = Vec::new();
        if face_count == 0 {
            issues.push("face_count == 0".into());
            return issues;
        }
        if self.face_id_to_key.len() != face_count {
            issues.push(format!(
                "face_id_to_key.len() ({}) != face_count ({face_count})",
                self.face_id_to_key.len()
            ));
        }
        let mut seen_keys = std::collections::HashSet::with_capacity(face_count);
        for fid in 1..=(face_count as u32) {
            let Some(key) = self.face_id_to_key.get(&fid) else {
                issues.push(format!("missing face_id {fid}"));
                continue;
            };
            if key.role == TnpRole::Unknown {
                issues.push(format!("face_id {fid} has TnpRole::Unknown ({key:?})"));
            }
            if !seen_keys.insert(key) {
                issues.push(format!("duplicate TnpFaceKey on face_id {fid}: {key:?}"));
            }
            match self.key_to_face_ids.get(key) {
                None => issues.push(format!(
                    "missing reverse mapping for face_id {fid} ({key:?})"
                )),
                Some(rev_ids) if rev_ids.len() != 1 || rev_ids[0] != fid => {
                    issues.push(format!(
                        "asymmetric reverse mapping for face_id {fid} ({key:?}): {rev_ids:?}"
                    ));
                }
                _ => {}
            }
        }
        for (mi, link) in self.merge_ancestry.iter().enumerate() {
            if link.merged.role == TnpRole::Unknown {
                issues.push(format!(
                    "merge_ancestry[{mi}] has TnpRole::Unknown merged key ({:?})",
                    link.merged
                ));
            }
            if link.parents.len() < 2 {
                issues.push(format!(
                    "merge_ancestry[{mi}] ({}) has fewer than 2 parents ({})",
                    link.merged,
                    link.parents.len()
                ));
            }
            let mut seen_p = std::collections::HashSet::with_capacity(link.parents.len());
            for p in &link.parents {
                if p.role == TnpRole::Unknown {
                    issues.push(format!(
                        "merge_ancestry[{mi}] has TnpRole::Unknown parent ({p:?})"
                    ));
                }
                if !seen_p.insert(p) {
                    issues.push(format!("merge_ancestry[{mi}] has duplicate parent ({p:?})"));
                }
            }
        }
        if let Some(m) = mesh {
            if m.faces.len() != face_count {
                issues.push(format!(
                    "mesh.faces.len() ({}) != face_count ({face_count})",
                    m.faces.len()
                ));
            }
            // Precision centroid tolerance: 0.1% of characteristic length, tightly clamped to [0.001, 0.25] mm
            // (never 10 mm on a 1,000 mm part!), paired with strict surface kind, normal & area checks.
            let char_tol = (self.characteristic_length_mm.max(1.0) * 1e-3).clamp(1e-3, 0.25);
            for f in &m.faces {
                let Some(key) = self.face_id_to_key.get(&f.id) else {
                    issues.push(format!("mesh face_id {} missing from face_id_to_key", f.id));
                    continue;
                };
                let Some(fp) = self.face_fingerprints.get(key) else {
                    issues.push(format!(
                        "face_id {} ({key:?}) missing geometric TnpGeometryFingerprint",
                        f.id
                    ));
                    continue;
                };
                if fp.surface_kind != f.surface_type {
                    issues.push(format!(
                        "face_id {} surface_kind mismatch: fp={:?} vs mesh={:?}",
                        f.id, fp.surface_kind, f.surface_type
                    ));
                }
                let live_centroid = f.centroid_world_f64();
                if !fp.centroid_mm.iter().all(|v| v.is_finite()) {
                    issues.push(format!(
                        "face_id {} fingerprint centroid contains non-finite coordinate ({:?})",
                        f.id, fp.centroid_mm
                    ));
                } else if !live_centroid.iter().all(|v| v.is_finite()) {
                    issues.push(format!(
                        "face_id {} mesh centroid contains non-finite coordinate ({:?})",
                        f.id, live_centroid
                    ));
                } else {
                    let d = ((fp.centroid_mm[0] - live_centroid[0]).powi(2)
                        + (fp.centroid_mm[1] - live_centroid[1]).powi(2)
                        + (fp.centroid_mm[2] - live_centroid[2]).powi(2))
                    .sqrt();
                    if !d.is_finite() || d > char_tol {
                        issues.push(format!(
                            "face_id {} centroid drift {d:.4} mm > tol {char_tol:.4} mm",
                            f.id
                        ));
                    }
                }
                let fp_n_finite = fp.normal.iter().all(|v| v.is_finite());
                let mesh_n_finite = f.normal.iter().all(|v| v.is_finite());
                let n1 =
                    (fp.normal[0].powi(2) + fp.normal[1].powi(2) + fp.normal[2].powi(2)).sqrt();
                let n2 = (f64::from(f.normal[0]).powi(2)
                    + f64::from(f.normal[1]).powi(2)
                    + f64::from(f.normal[2]).powi(2))
                .sqrt();
                if !fp_n_finite || !n1.is_finite() || n1 <= 1e-6 {
                    issues.push(format!(
                        "face_id {} fingerprint normal is degenerate or non-finite ({:?})",
                        f.id, fp.normal
                    ));
                } else if !mesh_n_finite || !n2.is_finite() || n2 <= 1e-6 {
                    issues.push(format!(
                        "face_id {} mesh normal is degenerate or non-finite ({:?})",
                        f.id, f.normal
                    ));
                } else {
                    let dot = (fp.normal[0] * f64::from(f.normal[0])
                        + fp.normal[1] * f64::from(f.normal[1])
                        + fp.normal[2] * f64::from(f.normal[2]))
                        / (n1 * n2);
                    if !dot.is_finite() || dot < 0.995 {
                        issues.push(format!(
                            "face_id {} normal alignment mismatch (dot={dot:.4} < 0.995)",
                            f.id
                        ));
                    }
                }
                if !fp.area_mm2.is_finite() || fp.area_mm2 <= 0.0 {
                    issues.push(format!(
                        "face_id {} fingerprint area is non-finite or non-positive ({})",
                        f.id, fp.area_mm2
                    ));
                } else if !f.area_mm2.is_finite() || f.area_mm2 <= 0.0 {
                    issues.push(format!(
                        "face_id {} mesh area is non-finite or non-positive ({})",
                        f.id, f.area_mm2
                    ));
                } else {
                    let area_denom = fp.area_mm2.abs().max(f.area_mm2.abs()).max(1e-6);
                    let rel_area = (fp.area_mm2 - f.area_mm2).abs() / area_denom;
                    if !rel_area.is_finite() || rel_area > 0.05 {
                        issues.push(format!(
                            "face_id {} area mismatch {:.2}% > 5.0%",
                            f.id,
                            rel_area * 100.0
                        ));
                    }
                }
            }
        }
        issues
    }

    /// Strict bijective & geometric TNP completeness verification.
    ///
    /// Unlike a naive `face_id_to_key.len() >= face_count` count check (which silently misses
    /// stale IDs `> face_count`, duplicate keys, `Unknown` roles, or geometric drift), this
    /// verifies:
    /// 1. Exact cardinality (`face_id_to_key.len() == face_count`) covering every `1..=face_count`.
    /// 2. Every face maps to a unique non-`Unknown` [`TnpFaceKey`].
    /// 3. Exact reverse-map symmetry (`key_to_face_ids[key] == [fid]`).
    /// 4. When `mesh` is provided, verifies `mesh.faces.len() == face_count` and checks that any
    ///    populated `face_fingerprints` entry matches the live face's `surface_type` and finite geometry.
    pub fn verify_completeness(
        &self,
        face_count: usize,
        mesh: Option<&hainbuch_kernel::RenderMesh>,
    ) -> bool {
        self.completeness_issues(face_count, mesh).is_empty()
    }

    fn effective_char_length_mm(&self, cands: &[u32]) -> f64 {
        if self.characteristic_length_mm.is_finite() && self.characteristic_length_mm > 1e-6 {
            return self.characteristic_length_mm;
        }
        let mut bmin = [f64::INFINITY; 3];
        let mut bmax = [f64::NEG_INFINITY; 3];
        let mut max_area = 0.0_f64;
        for &fid in cands {
            if let Some(fp) = self
                .face_id_to_key
                .get(&fid)
                .and_then(|fk| self.face_fingerprints.get(fk))
            {
                max_area = max_area.max(fp.area_mm2.abs());
                for k in 0..3 {
                    bmin[k] = bmin[k].min(fp.centroid_mm[k]);
                    bmax[k] = bmax[k].max(fp.centroid_mm[k]);
                }
            }
        }
        let span = if bmin[0].is_finite() && bmax[0].is_finite() {
            ((bmax[0] - bmin[0]).powi(2)
                + (bmax[1] - bmin[1]).powi(2)
                + (bmax[2] - bmin[2]).powi(2))
            .sqrt()
        } else {
            0.0
        };
        span.max(max_area.sqrt()).max(1e-3)
    }

    /// Dimensionless, scale-invariant TNP 3.0 face resolution using all 5 fingerprint factors
    /// (`surface_kind`, normal angle, normalized centroid distance `d / L_char`, relative area ratio,
    /// and topological `adjacency_hash`). Strictly fail-closed on `Missing` keys and symmetric splits.
    pub fn resolve_face_with_full_fingerprint_hint(
        &self,
        key: &TnpFaceKey,
        hint: &TnpGeometryFingerprint,
        policy: TnpResolutionPolicy,
    ) -> TnpResolutionOutcome {
        self.resolve_face_dimensionless_inner(
            key,
            Some(hint.centroid_mm),
            Some(hint.normal),
            Some(hint.surface_kind),
            (hint.area_mm2.is_finite() && hint.area_mm2 > 0.0).then_some(hint.area_mm2),
            (hint.adjacency_hash != 0).then_some(hint.adjacency_hash),
            policy,
        )
    }

    /// TNP 3.0 resolution with scale-invariant geometric fingerprint tie-breaking for split children.
    ///
    /// Strictly fail-closed:
    /// - Deleted keys (`Missing`) ALWAYS remain `Missing` (never hijack surviving unrelated faces).
    /// - Under `ExactOne`, if a parent face split into 2+ descendants, tie-breaks ONLY when one
    ///   descendant's dimensionless score matches the caller hint decisively better than every
    ///   other descendant (`best_score < 0.25 && best_score < 0.25 * second_score`).
    pub fn resolve_face_with_fingerprint_hint(
        &self,
        key: &TnpFaceKey,
        hint_centroid_mm: Option<[f64; 3]>,
        hint_normal: Option<[f64; 3]>,
        hint_surface: Option<hainbuch_kernel::SurfaceKind>,
        policy: TnpResolutionPolicy,
    ) -> TnpResolutionOutcome {
        self.resolve_face_dimensionless_inner(
            key,
            hint_centroid_mm,
            hint_normal,
            hint_surface,
            None,
            None,
            policy,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn resolve_face_dimensionless_inner(
        &self,
        key: &TnpFaceKey,
        hint_centroid_mm: Option<[f64; 3]>,
        hint_normal: Option<[f64; 3]>,
        hint_surface: Option<hainbuch_kernel::SurfaceKind>,
        hint_area_mm2: Option<f64>,
        hint_adjacency_hash: Option<u64>,
        policy: TnpResolutionPolicy,
    ) -> TnpResolutionOutcome {
        let base = self.resolve_face_with_policy(key, policy);
        let TnpResolutionOutcome::AmbiguousSplit(ref cands) = base else {
            return base;
        };
        if policy != TnpResolutionPolicy::ExactOne
            || (hint_centroid_mm.is_none()
                && hint_normal.is_none()
                && hint_surface.is_none()
                && hint_area_mm2.is_none()
                && hint_adjacency_hash.is_none())
        {
            return base;
        }
        let l_char = self.effective_char_length_mm(cands);
        // Apply the adjacency_hash penalty ONLY when at least one candidate matches the caller's
        // hint hash; otherwise (e.g. every split child gained a new cut-wall neighbor, or the hint
        // carries OCCT's FaceInfo adjacency hash), adding a uniform +0.35 bias to all candidates
        // provides zero discrimination while pushing best_score >= 0.35 above the 0.25 gate.
        let adj_discriminates = hint_adjacency_hash.is_some_and(|hh| {
            cands.iter().any(|fid| {
                self.face_id_to_key
                    .get(fid)
                    .and_then(|fk| self.face_fingerprints.get(fk))
                    .is_some_and(|fp| fp.adjacency_hash == hh)
            })
        });
        let mut scored: Vec<(f64, u32)> = Vec::with_capacity(cands.len());
        for &fid in cands {
            let Some(fk) = self.face_id_to_key.get(&fid) else {
                continue;
            };
            let Some(fp) = self.face_fingerprints.get(fk) else {
                continue;
            };
            let mut score = 0.0_f64;
            if let Some(surf) = hint_surface {
                if fp.surface_kind != surf {
                    score += 2.0;
                }
            }
            if let Some(hn) = hint_normal {
                let n1 = (hn[0] * hn[0] + hn[1] * hn[1] + hn[2] * hn[2]).sqrt();
                let n2 = (fp.normal[0] * fp.normal[0]
                    + fp.normal[1] * fp.normal[1]
                    + fp.normal[2] * fp.normal[2])
                    .sqrt();
                if n1 > 1e-12 && n2 > 1e-12 {
                    let dot = (hn[0] * fp.normal[0] + hn[1] * fp.normal[1] + hn[2] * fp.normal[2])
                        / (n1 * n2);
                    score += 1.0 - dot.clamp(-1.0, 1.0);
                }
            }
            if let Some(hc) = hint_centroid_mm {
                let dx = hc[0] - fp.centroid_mm[0];
                let dy = hc[1] - fp.centroid_mm[1];
                let dz = hc[2] - fp.centroid_mm[2];
                score += (dx * dx + dy * dy + dz * dz).sqrt() / l_char;
            }
            if let Some(ha) = hint_area_mm2 {
                let denom = ha.abs().max(fp.area_mm2.abs()).max(1e-9);
                score += 0.5 * ((ha - fp.area_mm2).abs() / denom);
            }
            if adj_discriminates {
                if let Some(hh) = hint_adjacency_hash {
                    if fp.adjacency_hash != hh {
                        score += 0.35;
                    }
                }
            }
            if score.is_finite() {
                scored.push((score, fid));
            }
        }
        if scored.len() != cands.len() || scored.len() < 2 {
            return base;
        }
        scored.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
        let (best_score, best_fid) = scored[0];
        let (second_score, _) = scored[1];
        if best_score < 0.25 && best_score < 0.25 * second_score {
            TnpResolutionOutcome::Resolved(vec![best_fid])
        } else {
            base
        }
    }

    /// TNP 3.0 dimensionless edge resolution with persistent edge-fingerprint tie-breaking on split
    /// edges. Strictly fail-closed on deleted (`Missing`) edges and symmetric splits.
    pub fn resolve_edge_with_fingerprint_hint(
        &self,
        key: &TnpEdgeKey,
        hint: &TnpEdgeFingerprint,
        policy: TnpResolutionPolicy,
    ) -> TnpResolutionOutcome {
        let base = self.resolve_edge_with_policy(key, policy);
        let TnpResolutionOutcome::AmbiguousSplit(ref cands) = base else {
            return base;
        };
        if policy != TnpResolutionPolicy::ExactOne {
            return base;
        }
        let l_char =
            if self.characteristic_length_mm.is_finite() && self.characteristic_length_mm > 1e-6 {
                self.characteristic_length_mm
            } else {
                hint.length_mm.abs().max(1e-3)
            };
        let mut scored: Vec<(f64, u32)> = Vec::with_capacity(cands.len());
        for &eid in cands {
            let Some(ek) = self.edge_id_to_key.get(&eid) else {
                continue;
            };
            let Some(efp) = self.edge_fingerprints.get(ek) else {
                continue;
            };
            let mut score = 0.0_f64;
            if efp.curve_kind != hint.curve_kind {
                score += 2.0;
            }
            let len_denom = hint.length_mm.abs().max(efp.length_mm.abs()).max(1e-6);
            score += 0.5 * ((hint.length_mm - efp.length_mm).abs() / len_denom);
            let dx = hint.midpoint_mm[0] - efp.midpoint_mm[0];
            let dy = hint.midpoint_mm[1] - efp.midpoint_mm[1];
            let dz = hint.midpoint_mm[2] - efp.midpoint_mm[2];
            score += (dx * dx + dy * dy + dz * dz).sqrt() / l_char;
            let t1 = (hint.tangent[0].powi(2) + hint.tangent[1].powi(2) + hint.tangent[2].powi(2))
                .sqrt();
            let t2 =
                (efp.tangent[0].powi(2) + efp.tangent[1].powi(2) + efp.tangent[2].powi(2)).sqrt();
            if t1 > 1e-12 && t2 > 1e-12 {
                let dot = (hint.tangent[0] * efp.tangent[0]
                    + hint.tangent[1] * efp.tangent[1]
                    + hint.tangent[2] * efp.tangent[2])
                    / (t1 * t2);
                score += 1.0 - dot.abs().clamp(0.0, 1.0);
            }
            if score.is_finite() {
                scored.push((score, eid));
            }
        }
        if scored.len() != cands.len() || scored.len() < 2 {
            return base;
        }
        scored.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
        let (best_score, best_eid) = scored[0];
        let (second_score, _) = scored[1];
        if best_score < 0.25 && best_score < 0.25 * second_score {
            TnpResolutionOutcome::Resolved(vec![best_eid])
        } else {
            base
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
        let same_parent = |x: &TnpFaceKey, y: &TnpFaceKey| {
            x.feature_id == y.feature_id && x.role == y.role && x.local_index == y.local_index
        };
        let has_legacy_edge_siblings = |fk: &TnpFaceKey| -> bool {
            fk.split_index == 0
                && self.split_ancestry.is_empty()
                && self.edge_id_to_key.values().any(|ek| {
                    (same_parent(&ek.face_a, fk) && ek.face_a.split_index > 0)
                        || (same_parent(&ek.face_b, fk) && ek.face_b.split_index > 0)
                })
        };

        // 1. Exact live edge identity match when neither adjacent face has legacy unrecorded siblings.
        if !has_legacy_edge_siblings(&key.face_a) && !has_legacy_edge_siblings(&key.face_b) {
            if let Some(exact) = self.key_to_edge_ids.get(key) {
                if !exact.is_empty() {
                    if exact.len() == 1 || matches!(policy, TnpResolutionPolicy::AllDescendants) {
                        return TnpResolutionOutcome::Resolved(exact.clone());
                    }
                    return TnpResolutionOutcome::AmbiguousSplit(exact.clone());
                }
            }
        }

        // 2. Match split-descendant edges ONLY when at least one adjacent face actually split into
        //    descendants! P0 Fail-Closed Guard: if neither `face_a` nor `face_b` split and exact
        //    `key` (including `intersection_index`) is missing from `key_to_edge_ids`, that edge
        //    was deleted — NEVER silently hijack another surviving edge of the same unsplit face pair!
        let desc_a: std::collections::HashSet<TnpFaceKey> = self
            .collect_descendant_face_keys(&key.face_a)
            .into_iter()
            .collect();
        let desc_b: std::collections::HashSet<TnpFaceKey> = self
            .collect_descendant_face_keys(&key.face_b)
            .into_iter()
            .collect();
        let face_a_split = !desc_a.is_empty() || has_legacy_edge_siblings(&key.face_a);
        let face_b_split = !desc_b.is_empty() || has_legacy_edge_siblings(&key.face_b);
        if !face_a_split && !face_b_split {
            return TnpResolutionOutcome::Missing;
        }
        let matches_face = |cand: &TnpFaceKey,
                            target: &TnpFaceKey,
                            desc: &std::collections::HashSet<TnpFaceKey>|
         -> bool {
            if !desc.is_empty() {
                cand == target || desc.contains(cand)
            } else if target.split_index == 0 {
                same_parent(cand, target)
            } else {
                cand == target
            }
        };

        let mut matched: Vec<u32> = self
            .edge_id_to_key
            .iter()
            .filter(|(_, ek)| {
                (matches_face(&ek.face_a, &key.face_a, &desc_a)
                    && matches_face(&ek.face_b, &key.face_b, &desc_b))
                    || (matches_face(&ek.face_a, &key.face_b, &desc_b)
                        && matches_face(&ek.face_b, &key.face_a, &desc_a))
            })
            .map(|(&eid, _)| eid)
            .collect();
        matched.sort_unstable();
        matched.dedup();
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

        // 6. V17.7 P0 Fail-Closed Edge Guard: if an unsplit face pair originally had 2 intersection
        //    edges (index 0 and index 1) and edge #1 was deleted, resolving edge #1 MUST return
        //    `Missing` and NEVER hijack surviving edge #0!
        let mut reg_deleted_edge = TnpRegistry::new();
        let fa = TnpFaceKey {
            feature_id: 2,
            role: TnpRole::CapTop,
            local_index: 0,
            split_index: 0,
        };
        let fb = TnpFaceKey {
            feature_id: 2,
            role: TnpRole::Side,
            local_index: 1,
            split_index: 0,
        };
        let e0 = TnpEdgeKey::canonical(fa.clone(), fb.clone(), 0);
        let e1_deleted = TnpEdgeKey::canonical(fa, fb, 1);
        reg_deleted_edge.edge_id_to_key.insert(40, e0.clone());
        reg_deleted_edge
            .key_to_edge_ids
            .insert(e0.clone(), vec![40]);
        assert_eq!(
            reg_deleted_edge.resolve_edge_with_policy(&e0, TnpResolutionPolicy::ExactOne),
            TnpResolutionOutcome::Resolved(vec![40])
        );
        assert_eq!(
            reg_deleted_edge.resolve_edge_with_policy(&e1_deleted, TnpResolutionPolicy::ExactOne),
            TnpResolutionOutcome::Missing
        );
        assert_eq!(
            reg_deleted_edge
                .resolve_edge_with_policy(&e1_deleted, TnpResolutionPolicy::AllDescendants),
            TnpResolutionOutcome::Missing
        );
    }

    #[test]
    fn tnp_face_merge_preserves_both_parents_across_merge_split_delete_and_bijection() {
        // 1. Live OCCT coplanar fuse (A + B): two adjacent boxes of equal height Y=[0..20] touching
        //    at X=0 -> UnifySameDomain merges CapTop, CapBottom, Front, and Back faces!
        let poly_a = vec![[-25.0, -15.0], [0.0, -15.0], [0.0, 15.0], [-25.0, 15.0]];
        let poly_b = vec![[0.0, -15.0], [25.0, -15.0], [25.0, 15.0], [0.0, 15.0]];
        let box_a = BrepSolid::extrude_polygon(PlaneFrame::top(), &poly_a, 20.0, false).unwrap();
        let box_b = BrepSolid::extrude_polygon(PlaneFrame::top(), &poly_b, 20.0, false).unwrap();
        let reg_a = TnpRegistry::from_generated_solid(1, &box_a);
        let reg_b = TnpRegistry::from_generated_solid(2, &box_b);

        let top_a = reg_a
            .face_id_to_key
            .values()
            .find(|k| k.feature_id == 1 && k.role == TnpRole::CapTop)
            .cloned()
            .expect("box A CapTop");
        let top_b = reg_b
            .face_id_to_key
            .values()
            .find(|k| k.feature_id == 2 && k.role == TnpRole::CapTop)
            .cloned()
            .expect("box B CapTop");

        let fused = box_a.fuse(&box_b).unwrap();
        let mut reg_merged = TnpRegistry::propagate_operation(2, &reg_a, Some(&reg_b), &fused);
        let fused_mesh = fused.tessellate(0.25, 0.5);
        reg_merged.populate_fingerprints_from_mesh(&fused_mesh, &fused);

        let res_a = reg_merged.resolve_face_with_policy(&top_a, TnpResolutionPolicy::ExactOne);
        let res_b = reg_merged.resolve_face_with_policy(&top_b, TnpResolutionPolicy::ExactOne);
        assert_eq!(
            res_a, res_b,
            "Both merged CapTop parents must resolve to the exact same face"
        );
        let TnpResolutionOutcome::Resolved(merged_ids) = res_a else {
            panic!("Expected Resolved for merged CapTop, got {res_a:?}");
        };
        assert_eq!(merged_ids.len(), 1);
        let merged_key = reg_merged.face_id_to_key[&merged_ids[0]].clone();
        let parents = reg_merged.merged_parents_of(&merged_key);
        assert!(
            parents.contains(&top_a) && parents.contains(&top_b),
            "merge_ancestry must record BOTH parents ({top_a}, {top_b}), got {parents:?}"
        );
        assert!(
            reg_merged
                .completeness_issues(
                    fused.mass_properties().num_faces as usize,
                    Some(&fused_mesh)
                )
                .is_empty(),
            "Merged TnpRegistry must remain 100% bijective and geometrically complete"
        );

        // 2. Subsequent SPLIT of the merged face: cutting a through-slot splits the unified CapTop
        //    into 2 faces -> BOTH original parents (top_a and top_b) must transitively follow
        //    merge_ancestry -> split_ancestry and return AmbiguousSplit under ExactOne!
        let slot = BrepSolid::make_box([8.0, 12.0, 40.0], [-4.0, 12.0, -20.0]).unwrap();
        let reg_slot = TnpRegistry::from_generated_solid(3, &slot);
        let slotted = fused.cut(&slot).unwrap();
        let reg_split = TnpRegistry::propagate_operation(3, &reg_merged, Some(&reg_slot), &slotted);
        for parent in [&top_a, &top_b] {
            match reg_split.resolve_face_with_policy(parent, TnpResolutionPolicy::ExactOne) {
                TnpResolutionOutcome::AmbiguousSplit(ids) => assert_eq!(ids.len(), 2),
                other => panic!(
                    "Merged-then-split parent {parent} must report AmbiguousSplit(2), got {other:?}"
                ),
            }
            match reg_split.resolve_face_with_policy(parent, TnpResolutionPolicy::AllDescendants) {
                TnpResolutionOutcome::Resolved(ids) => assert_eq!(ids.len(), 2),
                other => panic!(
                    "Merged-then-split parent {parent} must resolve both children under AllDescendants, got {other:?}"
                ),
            }
        }

        // 3. Subsequent DELETION of the merged face: shaving off the entire top Y=[15..25] deletes
        //    both split halves -> BOTH original parents MUST fail closed with Missing!
        let shave = BrepSolid::make_box([80.0, 10.0, 50.0], [-40.0, 15.0, -25.0]).unwrap();
        let reg_shave = TnpRegistry::from_generated_solid(4, &shave);
        let shaved = slotted.cut(&shave).unwrap();
        let reg_del = TnpRegistry::propagate_operation(4, &reg_split, Some(&reg_shave), &shaved);
        assert_eq!(
            reg_del.resolve_face_with_policy(&top_a, TnpResolutionPolicy::ExactOne),
            TnpResolutionOutcome::Missing
        );
        assert_eq!(
            reg_del.resolve_face_with_policy(&top_b, TnpResolutionPolicy::ExactOne),
            TnpResolutionOutcome::Missing
        );

        // 4. Honest bijection check rejects corrupt merge_ancestry links (<2 parents / duplicate).
        let mut corrupt = reg_merged.clone();
        corrupt.merge_ancestry.push(TnpMergeLink {
            merged: top_a.clone(),
            parents: vec![top_a],
        });
        assert!(
            !corrupt
                .completeness_issues(fused.mass_properties().num_faces as usize, None)
                .is_empty(),
            "completeness_issues must reject malformed merge_ancestry link with <2 parents"
        );
    }
}
