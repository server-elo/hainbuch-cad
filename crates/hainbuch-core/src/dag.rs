//! Explicit feature dependency DAG (parent/child relationships and safe reordering checks).

use crate::{FeatureId, FeatureKind, FeatureNode, RefPlaneDef};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct DependencyGraph {
    /// feature_id -> direct parent feature_ids
    pub parents: HashMap<FeatureId, Vec<FeatureId>>,
    /// feature_id -> direct child feature_ids
    pub children: HashMap<FeatureId, Vec<FeatureId>>,
}

impl DependencyGraph {
    pub fn build(features: &[FeatureNode]) -> Self {
        let mut parents: HashMap<FeatureId, Vec<FeatureId>> = HashMap::new();
        let mut children: HashMap<FeatureId, Vec<FeatureId>> = HashMap::new();
        let existing_ids: HashSet<FeatureId> = features.iter().map(|f| f.id).collect();

        let mut last_solid_id: Option<FeatureId> = None;

        for node in features {
            let mut p = Vec::new();
            let produces_solid;
            match &node.kind {
                FeatureKind::Sketch {
                    plane_feature_id, ..
                } => {
                    produces_solid = false;
                    if let Some(pid) = plane_feature_id {
                        if existing_ids.contains(pid) {
                            p.push(*pid);
                        }
                    }
                }
                FeatureKind::SketchOnFace { .. } => {
                    produces_solid = false;
                    if let Some(base) = last_solid_id {
                        p.push(base);
                    }
                }
                FeatureKind::ExtrudeBoss { sketch_id, .. }
                | FeatureKind::RevolveBoss { sketch_id, .. }
                | FeatureKind::SweepProfile { sketch_id, .. } => {
                    produces_solid = true;
                    if existing_ids.contains(sketch_id) {
                        p.push(*sketch_id);
                    }
                    if let Some(base) = last_solid_id {
                        p.push(base);
                    }
                }
                FeatureKind::ExtrudeCut { sketch_id, .. }
                | FeatureKind::RevolveCut { sketch_id, .. } => {
                    produces_solid = true;
                    if existing_ids.contains(sketch_id) {
                        p.push(*sketch_id);
                    }
                    if let Some(base) = last_solid_id {
                        p.push(base);
                    }
                }
                FeatureKind::MultiSketchLoft { sketch_ids, .. } => {
                    produces_solid = true;
                    for sid in sketch_ids {
                        if existing_ids.contains(sid) {
                            p.push(*sid);
                        }
                    }
                    if let Some(base) = last_solid_id {
                        p.push(base);
                    }
                }
                FeatureKind::CircularBodyPattern { axis_ref, .. } => {
                    produces_solid = true;
                    if let Some(aid) = axis_ref {
                        if existing_ids.contains(aid) {
                            p.push(*aid);
                        }
                    }
                    if let Some(base) = last_solid_id {
                        p.push(base);
                    }
                }
                FeatureKind::HoleWizard { .. }
                | FeatureKind::CircularHolePattern { .. }
                | FeatureKind::Fillet { .. }
                | FeatureKind::Chamfer { .. }
                | FeatureKind::AsymmetricChamfer { .. }
                | FeatureKind::Shell { .. }
                | FeatureKind::MirrorBody { .. }
                | FeatureKind::Draft { .. }
                | FeatureKind::LinearPattern { .. }
                | FeatureKind::Rib { .. }
                | FeatureKind::Thread { .. }
                | FeatureKind::Knurl { .. }
                | FeatureKind::Groove { .. } => {
                    produces_solid = true;
                    if let Some(base) = last_solid_id {
                        p.push(base);
                    }
                }
                FeatureKind::BooleanCombine {
                    secondary_sketch_id,
                    ..
                } => {
                    produces_solid = true;
                    if existing_ids.contains(secondary_sketch_id) {
                        p.push(*secondary_sketch_id);
                    }
                    if let Some(base) = last_solid_id {
                        p.push(base);
                    }
                }
                FeatureKind::LoftConic { .. }
                | FeatureKind::SweepPipe { .. }
                | FeatureKind::ImportedStep { .. } => {
                    produces_solid = true;
                    if let Some(base) = last_solid_id {
                        p.push(base);
                    }
                }
                FeatureKind::RefPlane { definition, .. } => {
                    produces_solid = false;
                    match definition {
                        Some(RefPlaneDef::OffsetAngle {
                            parent_plane_id: Some(pid),
                            ..
                        }) => {
                            if existing_ids.contains(pid) {
                                p.push(*pid);
                            }
                        }
                        Some(RefPlaneDef::ParallelToFace { .. })
                        | Some(RefPlaneDef::MidplaneBetweenFaces { .. })
                        | Some(RefPlaneDef::TangentToCylinder { .. }) => {
                            if let Some(base) = last_solid_id {
                                p.push(base);
                            }
                        }
                        _ => {}
                    }
                }
                FeatureKind::RefAxis { .. } | FeatureKind::RefPoint { .. } => {
                    produces_solid = false;
                }
            }

            p.sort_unstable();
            p.dedup();
            for &parent_id in &p {
                children.entry(parent_id).or_default().push(node.id);
            }
            parents.insert(node.id, p);
            children.entry(node.id).or_default();

            if produces_solid && !node.suppressed {
                last_solid_id = Some(node.id);
            }
        }

        Self { parents, children }
    }

    pub fn parents_of(&self, id: FeatureId) -> &[FeatureId] {
        self.parents.get(&id).map(Vec::as_slice).unwrap_or(&[])
    }

    pub fn children_of(&self, id: FeatureId) -> &[FeatureId] {
        self.children.get(&id).map(Vec::as_slice).unwrap_or(&[])
    }

    pub fn descendants_of(&self, id: FeatureId) -> HashSet<FeatureId> {
        let mut out = HashSet::new();
        let mut stack = vec![id];
        while let Some(cur) = stack.pop() {
            for &ch in self.children_of(cur) {
                if out.insert(ch) {
                    stack.push(ch);
                }
            }
        }
        out
    }

    /// Returns true if the feature creates a brand-new solid without needing an existing base body.
    pub fn creates_base_solid(kind: &FeatureKind) -> bool {
        match kind {
            FeatureKind::ExtrudeBoss { .. }
            | FeatureKind::RevolveBoss { .. }
            | FeatureKind::LoftConic { .. }
            | FeatureKind::MultiSketchLoft { .. }
            | FeatureKind::Rib { .. }
            | FeatureKind::ImportedStep { .. } => true,
            FeatureKind::SweepPipe { cut, .. } | FeatureKind::SweepProfile { cut, .. } => !*cut,
            _ => false,
        }
    }

    /// Returns true if the feature strictly requires an existing base solid body before it.
    pub fn requires_base_body(kind: &FeatureKind) -> bool {
        match kind {
            FeatureKind::ExtrudeCut { .. }
            | FeatureKind::RevolveCut { .. }
            | FeatureKind::HoleWizard { .. }
            | FeatureKind::CircularHolePattern { .. }
            | FeatureKind::Fillet { .. }
            | FeatureKind::Chamfer { .. }
            | FeatureKind::AsymmetricChamfer { .. }
            | FeatureKind::Shell { .. }
            | FeatureKind::MirrorBody { .. }
            | FeatureKind::Draft { .. }
            | FeatureKind::LinearPattern { .. }
            | FeatureKind::CircularBodyPattern { .. }
            | FeatureKind::BooleanCombine { .. }
            | FeatureKind::SketchOnFace { .. }
            | FeatureKind::Thread { .. }
            | FeatureKind::Knurl { .. }
            | FeatureKind::Groove { .. } => true,
            FeatureKind::RefPlane {
                definition:
                    Some(RefPlaneDef::ParallelToFace { .. })
                    | Some(RefPlaneDef::MidplaneBetweenFaces { .. })
                    | Some(RefPlaneDef::TangentToCylinder { .. }),
                ..
            } => true,
            FeatureKind::SweepPipe { cut, .. } | FeatureKind::SweepProfile { cut, .. } => *cut,
            _ => false,
        }
    }

    /// Returns true if this feature anchors topological face/edge references to its parent solid.
    pub(crate) fn has_topological_body_ref(kind: &FeatureKind) -> bool {
        match kind {
            FeatureKind::SketchOnFace { .. } => true,
            FeatureKind::RefPlane {
                definition:
                    Some(RefPlaneDef::ParallelToFace { .. })
                    | Some(RefPlaneDef::MidplaneBetweenFaces { .. })
                    | Some(RefPlaneDef::TangentToCylinder { .. }),
                ..
            } => true,
            FeatureKind::Fillet { edge_signatures, .. }
            | FeatureKind::Chamfer { edge_signatures, .. }
            | FeatureKind::AsymmetricChamfer { edge_signatures, .. } => !edge_signatures.is_empty(),
            FeatureKind::Shell { face_signatures, .. } => !face_signatures.is_empty(),
            FeatureKind::Thread { face_signature, .. }
            | FeatureKind::Knurl { face_signature, .. }
            | FeatureKind::Groove { face_signature, .. } => face_signature.is_some(),
            _ => false,
        }
    }

    /// Authoritative move check enforcing:
    /// 1. Explicit sketch / reference-axis parent-before-child ordering
    /// 2. Topological face/edge parent-before-child ordering (`SketchOnFace`, signatured Fillet/Chamfer/Shell)
    /// 3. Body-history prerequisite: every body-modifying feature must still have an active solid producer before it
    pub fn can_move(features: &[FeatureNode], id: FeatureId, target_idx: usize) -> Result<(), String> {
        let Some(from_idx) = features.iter().position(|f| f.id == id) else {
            return Err(format!("Feature #{id} nicht gefunden"));
        };
        if target_idx >= features.len() {
            return Err("Zielposition außerhalb des Feature-Baums".to_string());
        }
        let orig_dag = Self::build(features);
        let mut order: Vec<&FeatureNode> = features.iter().collect();
        let moved = order.remove(from_idx);
        order.insert(target_idx, moved);

        let pos_map: HashMap<FeatureId, usize> = order
            .iter()
            .enumerate()
            .map(|(i, f)| (f.id, i))
            .collect();

        let mut has_active_solid = false;
        for (i, f) in order.iter().enumerate() {
            // 1. Explicit sketch/plane/axis references
            let direct_refs: Vec<FeatureId> = match &f.kind {
                FeatureKind::Sketch {
                    plane_feature_id, ..
                } => plane_feature_id.into_iter().copied().collect(),
                FeatureKind::RefPlane {
                    definition:
                        Some(RefPlaneDef::OffsetAngle {
                            parent_plane_id: Some(pid),
                            ..
                        }),
                    ..
                } => vec![*pid],
                FeatureKind::ExtrudeBoss { sketch_id, .. }
                | FeatureKind::ExtrudeCut { sketch_id, .. }
                | FeatureKind::RevolveBoss { sketch_id, .. }
                | FeatureKind::RevolveCut { sketch_id, .. }
                | FeatureKind::SweepProfile { sketch_id, .. } => vec![*sketch_id],
                FeatureKind::MultiSketchLoft { sketch_ids, .. } => sketch_ids.clone(),
                FeatureKind::BooleanCombine {
                    secondary_sketch_id,
                    ..
                } => vec![*secondary_sketch_id],
                FeatureKind::CircularBodyPattern { axis_ref, .. } => {
                    axis_ref.into_iter().copied().collect()
                }
                _ => Vec::new(),
            };
            for r in direct_refs {
                if let Some(&ref_pos) = pos_map.get(&r) {
                    if ref_pos > i {
                        return Err(format!(
                            "Ungültige Reihenfolge: '{}' (#{}) hängt von Referenz #{} ab und kann nicht davor verschoben werden",
                            f.name, f.id, r
                        ));
                    }
                }
            }

            // 2. Topological face/edge parent ordering (SketchOnFace, signatured Fillet/Chamfer/Shell)
            if Self::has_topological_body_ref(&f.kind) {
                for &parent_id in orig_dag.parents_of(f.id) {
                    if let Some(&p_pos) = pos_map.get(&parent_id) {
                        if p_pos > i {
                            return Err(format!(
                                "Ungültige Reihenfolge: '{}' (#{}) referenziert Topologie von Körper-Feature #{}",
                                f.name, f.id, parent_id
                            ));
                        }
                    }
                }
            }

            // 3. Body-history prerequisite: modifying features cannot precede the first active solid creator
            if !f.suppressed && Self::requires_base_body(&f.kind) && !has_active_solid {
                return Err(format!(
                    "Ungültige Körper-Historie: '{}' (#{}) benötigt einen vorhandenen Grundkörper davor",
                    f.name, f.id
                ));
            }
            if !f.suppressed && Self::creates_base_solid(&f.kind) {
                has_active_solid = true;
            }
        }
        Ok(())
    }

    /// Authoritative deletion check: blocks deleting `id` if any downstream feature explicitly
    /// references `id`, anchors topological references to `id`, or would lose its sole base body.
    pub fn can_delete(features: &[FeatureNode], id: FeatureId) -> Result<(), Vec<(FeatureId, String)>> {
        let mut dependents: Vec<(FeatureId, String)> = Vec::new();
        let dag = Self::build(features);

        let remaining_without_id: Vec<&FeatureNode> =
            features.iter().filter(|f| f.id != id).collect();
        let mut has_solid_after_delete = false;
        let mut orphaned_body_mods: HashSet<FeatureId> = HashSet::new();
        for f in &remaining_without_id {
            if !f.suppressed && Self::requires_base_body(&f.kind) && !has_solid_after_delete {
                orphaned_body_mods.insert(f.id);
            }
            if !f.suppressed && Self::creates_base_solid(&f.kind) {
                has_solid_after_delete = true;
            }
        }

        for f in features {
            if f.id == id {
                continue;
            }
            let explicit_ref = match &f.kind {
                FeatureKind::Sketch {
                    plane_feature_id, ..
                } => *plane_feature_id == Some(id),
                FeatureKind::RefPlane {
                    definition:
                        Some(RefPlaneDef::OffsetAngle {
                            parent_plane_id, ..
                        }),
                    ..
                } => *parent_plane_id == Some(id),
                FeatureKind::ExtrudeBoss { sketch_id, .. }
                | FeatureKind::ExtrudeCut { sketch_id, .. }
                | FeatureKind::RevolveBoss { sketch_id, .. }
                | FeatureKind::RevolveCut { sketch_id, .. }
                | FeatureKind::SweepProfile { sketch_id, .. } => *sketch_id == id,
                FeatureKind::MultiSketchLoft { sketch_ids, .. } => sketch_ids.contains(&id),
                FeatureKind::BooleanCombine {
                    secondary_sketch_id,
                    ..
                } => *secondary_sketch_id == id,
                FeatureKind::CircularBodyPattern { axis_ref, .. } => *axis_ref == Some(id),
                _ => false,
            };
            let topo_ref = Self::has_topological_body_ref(&f.kind) && dag.parents_of(f.id).contains(&id);
            if explicit_ref || topo_ref || orphaned_body_mods.contains(&f.id) {
                dependents.push((f.id, f.name.clone()));
            }
        }

        if dependents.is_empty() {
            Ok(())
        } else {
            Err(dependents)
        }
    }

    /// Computes all downstream features that must be cascade-suppressed when suppressing `id`
    /// (SOLIDWORKS-style parent->child suppression cascade).
    pub fn suppression_cascade(features: &[FeatureNode], id: FeatureId) -> Vec<FeatureId> {
        let mut to_suppress = HashSet::new();
        let mut ordered = Vec::new();
        let mut queue = vec![id];
        to_suppress.insert(id);

        while let Some(cur) = queue.pop() {
            let active_view: Vec<FeatureNode> = features
                .iter()
                .filter(|f| !to_suppress.contains(&f.id) || f.id == cur)
                .cloned()
                .collect();
            if let Err(deps) = Self::can_delete(&active_view, cur) {
                for (dep_id, _) in deps {
                    if to_suppress.insert(dep_id) {
                        ordered.push(dep_id);
                        queue.push(dep_id);
                    }
                }
            }
        }
        ordered
    }
}
