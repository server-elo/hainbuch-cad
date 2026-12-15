//! Explicit feature dependency DAG (parent/child relationships and safe reordering checks).

use crate::{FeatureId, FeatureKind, FeatureNode};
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
                FeatureKind::Sketch { .. } => {
                    produces_solid = false;
                }
                FeatureKind::SketchOnFace { .. } => {
                    produces_solid = false;
                    if let Some(base) = last_solid_id {
                        p.push(base);
                    }
                }
                FeatureKind::ExtrudeBoss { sketch_id, .. }
                | FeatureKind::RevolveBoss { sketch_id, .. } => {
                    produces_solid = true;
                    if existing_ids.contains(sketch_id) {
                        p.push(*sketch_id);
                    }
                    if let Some(base) = last_solid_id {
                        p.push(base);
                    }
                }
                FeatureKind::ExtrudeCut { sketch_id, .. } => {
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
                | FeatureKind::Rib { .. } => {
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
                FeatureKind::RefPlane { .. }
                | FeatureKind::RefAxis { .. }
                | FeatureKind::RefPoint { .. } => {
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

    /// Check whether moving `id` to `target_idx` in `features` preserves explicit reference order
    /// (a feature cannot be placed before a sketch/axis it directly references, and a referenced
    /// sketch/axis cannot be moved after a feature that uses it).
    pub fn can_move(features: &[FeatureNode], id: FeatureId, target_idx: usize) -> Result<(), String> {
        let Some(from_idx) = features.iter().position(|f| f.id == id) else {
            return Err(format!("Feature #{id} nicht gefunden"));
        };
        if target_idx >= features.len() {
            return Err("Zielposition außerhalb des Feature-Baums".to_string());
        }
        let mut order: Vec<&FeatureNode> = features.iter().collect();
        let moved = order.remove(from_idx);
        order.insert(target_idx, moved);

        let pos_map: HashMap<FeatureId, usize> = order
            .iter()
            .enumerate()
            .map(|(i, f)| (f.id, i))
            .collect();

        for (i, f) in order.iter().enumerate() {
            let direct_refs: Vec<FeatureId> = match &f.kind {
                FeatureKind::ExtrudeBoss { sketch_id, .. }
                | FeatureKind::ExtrudeCut { sketch_id, .. }
                | FeatureKind::RevolveBoss { sketch_id, .. } => vec![*sketch_id],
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
        }
        Ok(())
    }

    /// Check whether deleting `id` would break active child features that directly depend on it
    /// (e.g., an Extrude referencing a Sketch, a CircularBodyPattern referencing a RefAxis, or a
    /// SketchOnFace directly anchored on the solid produced by `id`).
    pub fn can_delete(features: &[FeatureNode], id: FeatureId) -> Result<(), Vec<(FeatureId, String)>> {
        let mut dependents: Vec<(FeatureId, String)> = Vec::new();
        let dag = Self::build(features);

        for f in features {
            if f.id == id {
                continue;
            }
            let explicit_ref = match &f.kind {
                FeatureKind::ExtrudeBoss { sketch_id, .. }
                | FeatureKind::ExtrudeCut { sketch_id, .. }
                | FeatureKind::RevolveBoss { sketch_id, .. } => *sketch_id == id,
                FeatureKind::MultiSketchLoft { sketch_ids, .. } => sketch_ids.contains(&id),
                FeatureKind::BooleanCombine {
                    secondary_sketch_id,
                    ..
                } => *secondary_sketch_id == id,
                FeatureKind::CircularBodyPattern { axis_ref, .. } => *axis_ref == Some(id),
                FeatureKind::SketchOnFace { .. } => dag.parents_of(f.id).contains(&id),
                _ => false,
            };
            if explicit_ref {
                dependents.push((f.id, f.name.clone()));
            }
        }

        if dependents.is_empty() {
            Ok(())
        } else {
            Err(dependents)
        }
    }
}
