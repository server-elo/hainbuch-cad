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

/// Persistent split-ancestry edge recording that a parent face split into strictly unique
/// non-zero child keys across a boolean, direct-edit, or modification operation.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TnpSplitLink {
    pub parent: TnpFaceKey,
    pub children: Vec<TnpFaceKey>,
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

/// Live TNP registry mapping current B-Rep `face_id` / `edge_id` (1-based OCCT indices)
/// to/from stable [`TnpFaceKey`] and [`TnpEdgeKey`] descriptors, plus persistent split ancestry
/// and TNP 3.0 multi-factor geometric fingerprints.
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
    /// TNP 3.0 multi-factor geometric fingerprints keyed by persistent [`TnpFaceKey`].
    #[serde(default)]
    pub face_fingerprints: HashMap<TnpFaceKey, TnpGeometryFingerprint>,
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
        let mut unique_entries = Vec::with_capacity(hist.entries.len());
        let mut seen_out = std::collections::HashSet::new();
        let mut group_counts: HashMap<(TnpRole, u32), usize> = HashMap::new();
        for entry in &hist.entries {
            if entry.out_face_id == 0 || !seen_out.insert(entry.out_face_id) {
                continue;
            }
            let role = TnpRole::from_kernel(entry.role);
            *group_counts.entry((role, entry.source_id)).or_insert(0) += 1;
            unique_entries.push((entry.out_face_id, role, entry.source_id));
        }
        let mut next_split_for_group: HashMap<(TnpRole, u32), u32> = HashMap::new();
        let mut new_splits: HashMap<TnpFaceKey, Vec<TnpFaceKey>> = HashMap::new();
        for (out_face_id, role, source_id) in unique_entries {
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
            reg.face_id_to_key.insert(out_face_id, key);
        }
        for (parent, children) in new_splits {
            reg.record_split_link(parent, children);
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

    /// Propagates stable face keys across a Boolean (`Fuse`/`Cut`/`Common`), `Fillet`, `Chamfer`,
    /// or `Shell` operation using the exact OCCT `BRepTools_History` recorded on `result_solid`!
    ///
    /// Persistent identity invariant:
    /// - A 1-to-1 surviving face retains its exact `base_key` (`split_index` unchanged).
    /// - A face that splits into `>= 2` descendants NEVER reuses the parent's `split_index`:
    ///   EVERY split child receives a strictly unique, non-zero `split_index >= 1`, and the
    ///   `parent -> [children]` edge is recorded in `split_ancestry` so both individual split
    ///   children and original unsplit parent references resolve unambiguously under policy.
    pub fn propagate_operation(
        feature_id: u32,
        prev_a: &TnpRegistry,
        prev_b: Option<&TnpRegistry>,
        result_solid: &BrepSolid,
    ) -> Self {
        let mut next = Self::new();
        let hist = result_solid.operation_history();

        // Inherit full persistent split-ancestry DAG from both input registries.
        for link in prev_a
            .split_ancestry
            .iter()
            .chain(prev_b.into_iter().flat_map(|b| b.split_ancestry.iter()))
        {
            next.record_split_link(link.parent.clone(), link.children.clone());
        }

        // Track maximum allocated split_index per (feature_id, role, local_index) across all
        // live input keys AND historical split ancestry so sequential splits never collide even
        // if an earlier sibling was removed.
        let mut max_split: HashMap<(u32, TnpRole, u32), u32> = HashMap::new();
        let mut track_key = |k: &TnpFaceKey| {
            let e = max_split
                .entry((k.feature_id, k.role, k.local_index))
                .or_insert(0);
            *e = (*e).max(k.split_index);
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

        // Pass 1: Deduplicate output face IDs and count surviving descendants per source face so
        // 1-to-1 survival vs >=2-way splitting is known exactly before assigning child keys.
        let mut unique_entries = Vec::with_capacity(hist.entries.len());
        let mut seen_out: std::collections::HashSet<u32> = std::collections::HashSet::new();
        let mut count_a: HashMap<u32, usize> = HashMap::new();
        let mut count_b: HashMap<u32, usize> = HashMap::new();
        let mut count_gen: HashMap<(TnpRole, u32), usize> = HashMap::new();
        for entry in &hist.entries {
            if entry.out_face_id == 0 || !seen_out.insert(entry.out_face_id) {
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
            unique_entries.push(entry.clone());
        }

        let mut new_splits: HashMap<TnpFaceKey, Vec<TnpFaceKey>> = HashMap::new();
        let mut gen_next_split: HashMap<(TnpRole, u32), u32> = HashMap::new();

        // Pass 2: Assign strictly unique persistent keys and record exact parent -> children links.
        for entry in &unique_entries {
            let key = match entry.role {
                FaceHistoryRole::FromInputA => {
                    if let Some(base_key) = prev_a.face_id_to_key.get(&entry.source_id) {
                        let n_out = count_a.get(&entry.source_id).copied().unwrap_or(1);
                        if n_out <= 1 {
                            base_key.clone()
                        } else {
                            let m = max_split
                                .entry((base_key.feature_id, base_key.role, base_key.local_index))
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
                        let split_index = if n_out <= 1 {
                            0
                        } else {
                            let m = max_split
                                .entry((feature_id, TnpRole::Imported, entry.source_id))
                                .or_insert(0);
                            *m = m.saturating_add(1).max(1);
                            *m
                        };
                        TnpFaceKey {
                            feature_id,
                            role: TnpRole::Imported,
                            local_index: entry.source_id,
                            split_index,
                        }
                    }
                }
                FaceHistoryRole::FromInputB => {
                    if let Some(b_reg) = prev_b {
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
                            let split_index = if n_out <= 1 {
                                0
                            } else {
                                let m = max_split
                                    .entry((feature_id, TnpRole::Side, entry.source_id))
                                    .or_insert(0);
                                *m = m.saturating_add(1).max(1);
                                *m
                            };
                            TnpFaceKey {
                                feature_id,
                                role: TnpRole::Side,
                                local_index: entry.source_id,
                                split_index,
                            }
                        }
                    } else {
                        let n_out = count_b.get(&entry.source_id).copied().unwrap_or(1);
                        let split_index = if n_out <= 1 {
                            0
                        } else {
                            let m = max_split
                                .entry((feature_id, TnpRole::Side, entry.source_id))
                                .or_insert(0);
                            *m = m.saturating_add(1).max(1);
                            *m
                        };
                        TnpFaceKey {
                            feature_id,
                            role: TnpRole::Side,
                            local_index: entry.source_id,
                            split_index,
                        }
                    }
                }
                other => {
                    let role = TnpRole::from_kernel(other);
                    let n_out = count_gen
                        .get(&(role, entry.source_id))
                        .copied()
                        .unwrap_or(1);
                    let split_index = if n_out <= 1 {
                        0
                    } else {
                        let s = gen_next_split.entry((role, entry.source_id)).or_insert(0);
                        *s = s.saturating_add(1).max(1);
                        *s
                    };
                    let gen_key = TnpFaceKey {
                        feature_id,
                        role,
                        local_index: entry.source_id,
                        split_index,
                    };
                    if n_out >= 2 {
                        let parent = TnpFaceKey {
                            feature_id,
                            role,
                            local_index: entry.source_id,
                            split_index: 0,
                        };
                        new_splits.entry(parent).or_default().push(gen_key.clone());
                    }
                    gen_key
                }
            };
            next.face_id_to_key.insert(entry.out_face_id, key);
        }
        for (parent, children) in new_splits {
            next.record_split_link(parent, children);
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

    /// Traverses `self.split_ancestry` transitively from `key`, returning all strictly descendant
    /// [`TnpFaceKey`]s created by one or more sequential splits of `key`.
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

    /// Populates TNP 3.0 multi-factor geometric fingerprints (`surface_kind`, sorted neighbor-key
    /// `adjacency_hash`, `area_mm2`, `centroid_mm`, `normal`) from an already-tessellated `RenderMesh`
    /// and its source `BrepSolid`. Zero extra tessellation overhead.
    pub fn populate_fingerprints_from_mesh(
        &mut self,
        mesh: &hainbuch_kernel::RenderMesh,
        solid: &BrepSolid,
    ) {
        use std::hash::{Hash, Hasher};

        self.face_fingerprints.clear();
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
                    centroid_mm: [
                        f64::from(f.centroid[0]),
                        f64::from(f.centroid[1]),
                        f64::from(f.centroid[2]),
                    ],
                    normal: [
                        f64::from(f.normal[0]),
                        f64::from(f.normal[1]),
                        f64::from(f.normal[2]),
                    ],
                },
            );
        }
    }

    /// TNP 3.0 resolution with multi-factor geometric fingerprint tie-breaking for split children.
    ///
    /// Strictly fail-closed:
    /// - Deleted keys (`Missing`) ALWAYS remain `Missing` (never hijack surviving unrelated faces).
    /// - Under `ExactOne`, if a parent face split into 2+ descendants, tie-breaks ONLY when one
    ///   descendant's geometric fingerprint matches the caller hint decisively better than every
    ///   other descendant (`best_score < 0.25 * second_score && best_score < 5.0`); symmetric
    ///   ambiguous splits remain `AmbiguousSplit`.
    pub fn resolve_face_with_fingerprint_hint(
        &self,
        key: &TnpFaceKey,
        hint_centroid_mm: Option<[f64; 3]>,
        hint_normal: Option<[f64; 3]>,
        hint_surface: Option<hainbuch_kernel::SurfaceKind>,
        policy: TnpResolutionPolicy,
    ) -> TnpResolutionOutcome {
        let base = self.resolve_face_with_policy(key, policy);
        let TnpResolutionOutcome::AmbiguousSplit(ref cands) = base else {
            return base;
        };
        if policy != TnpResolutionPolicy::ExactOne
            || (hint_centroid_mm.is_none() && hint_normal.is_none() && hint_surface.is_none())
        {
            return base;
        }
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
                    score += 50.0;
                }
            }
            if let Some(hn) = hint_normal {
                let dot = hn[0] * fp.normal[0] + hn[1] * fp.normal[1] + hn[2] * fp.normal[2];
                score += (1.0 - dot.clamp(-1.0, 1.0)) * 20.0;
            }
            if let Some(hc) = hint_centroid_mm {
                let dx = hc[0] - fp.centroid_mm[0];
                let dy = hc[1] - fp.centroid_mm[1];
                let dz = hc[2] - fp.centroid_mm[2];
                score += (dx * dx + dy * dy + dz * dz).sqrt();
            }
            if score.is_finite() {
                scored.push((score, fid));
            }
        }
        if scored.len() < 2 {
            return base;
        }
        scored.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
        let (best_score, best_fid) = scored[0];
        let (second_score, _) = scored[1];
        if best_score < 5.0 && best_score < 0.25 * second_score {
            TnpResolutionOutcome::Resolved(vec![best_fid])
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

        // 2. Match edges whose adjacent faces are `key.face_a` / `key.face_b` or their exact
        //    persistent split-ancestry descendants (falling back to parent family only for
        //    `split_index == 0` queries when no explicit ancestry links exist).
        let desc_a: std::collections::HashSet<TnpFaceKey> = self
            .collect_descendant_face_keys(&key.face_a)
            .into_iter()
            .collect();
        let desc_b: std::collections::HashSet<TnpFaceKey> = self
            .collect_descendant_face_keys(&key.face_b)
            .into_iter()
            .collect();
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
    }
}
