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
        Self::build_with_tnp(features, &HashMap::new(), &HashMap::new())
    }

    pub fn build_with_tnp(
        features: &[FeatureNode],
        tnp_face_refs: &HashMap<FeatureId, Vec<crate::tnp::TnpFaceKey>>,
        tnp_edge_refs: &HashMap<FeatureId, Vec<crate::tnp::TnpEdgeKey>>,
    ) -> Self {
        let mut parents: HashMap<FeatureId, Vec<FeatureId>> = HashMap::new();
        let mut children: HashMap<FeatureId, Vec<FeatureId>> = HashMap::new();
        let existing_ids: HashSet<FeatureId> = features.iter().map(|f| f.id).collect();
        let mut seen_upstream: HashSet<FeatureId> = HashSet::new();

        let mut last_active_solid_id: Option<FeatureId> = None;
        let mut pending_suppressed_solids: Vec<FeatureId> = Vec::new();
        let push_solid_parents =
            |p: &mut Vec<FeatureId>,
             last_active: Option<FeatureId>,
             suppressed_solids: &[FeatureId]| {
                if let Some(base) = last_active {
                    p.push(base);
                }
                for &sid in suppressed_solids {
                    p.push(sid);
                }
            };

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
                    push_solid_parents(&mut p, last_active_solid_id, &pending_suppressed_solids);
                }
                FeatureKind::Sketch3D { .. } => {
                    produces_solid = false;
                }
                FeatureKind::ExtrudeBoss { sketch_id, .. }
                | FeatureKind::RevolveBoss { sketch_id, .. } => {
                    produces_solid = true;
                    if existing_ids.contains(sketch_id) {
                        p.push(*sketch_id);
                    }
                    push_solid_parents(&mut p, last_active_solid_id, &pending_suppressed_solids);
                }
                FeatureKind::SweepProfile {
                    sketch_id,
                    spine_sketch_3d_id,
                    ..
                } => {
                    produces_solid = true;
                    if existing_ids.contains(sketch_id) {
                        p.push(*sketch_id);
                    }
                    if let Some(s3d_id) = spine_sketch_3d_id {
                        if existing_ids.contains(s3d_id) {
                            p.push(*s3d_id);
                        }
                    }
                    push_solid_parents(&mut p, last_active_solid_id, &pending_suppressed_solids);
                }
                FeatureKind::ExtrudeCut { sketch_id, .. }
                | FeatureKind::RevolveCut { sketch_id, .. } => {
                    produces_solid = true;
                    if existing_ids.contains(sketch_id) {
                        p.push(*sketch_id);
                    }
                    push_solid_parents(&mut p, last_active_solid_id, &pending_suppressed_solids);
                }
                FeatureKind::MultiSketchLoft { sketch_ids, .. } => {
                    produces_solid = true;
                    for sid in sketch_ids {
                        if existing_ids.contains(sid) {
                            p.push(*sid);
                        }
                    }
                    push_solid_parents(&mut p, last_active_solid_id, &pending_suppressed_solids);
                }
                FeatureKind::CircularBodyPattern { axis_ref, .. } => {
                    produces_solid = true;
                    if let Some(aid) = axis_ref {
                        if existing_ids.contains(aid) {
                            p.push(*aid);
                        }
                    }
                    push_solid_parents(&mut p, last_active_solid_id, &pending_suppressed_solids);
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
                | FeatureKind::Groove { .. }
                | FeatureKind::DeleteFace { .. }
                | FeatureKind::MoveFace { .. }
                | FeatureKind::EditRecognizedHole { .. }
                | FeatureKind::DeepHeal
                | FeatureKind::SurfaceKnit { .. }
                | FeatureKind::SurfaceTrim { .. }
                | FeatureKind::SurfaceExtend { .. }
                | FeatureKind::CurveDrivenPattern { .. }
                | FeatureKind::ThickenSurface { .. } => {
                    produces_solid = true;
                    push_solid_parents(&mut p, last_active_solid_id, &pending_suppressed_solids);
                }
                FeatureKind::SplitFace {
                    plane_feature_id, ..
                }
                | FeatureKind::TextEngrave {
                    plane_feature_id, ..
                } => {
                    produces_solid = true;
                    if let Some(pid) = plane_feature_id {
                        if existing_ids.contains(pid) {
                            p.push(*pid);
                        }
                    }
                    push_solid_parents(&mut p, last_active_solid_id, &pending_suppressed_solids);
                }
                FeatureKind::BooleanCombine {
                    secondary_sketch_id,
                    ..
                } => {
                    produces_solid = true;
                    if existing_ids.contains(secondary_sketch_id) {
                        p.push(*secondary_sketch_id);
                    }
                    push_solid_parents(&mut p, last_active_solid_id, &pending_suppressed_solids);
                }
                FeatureKind::SweepPipe {
                    spine_sketch_3d_id, ..
                } => {
                    produces_solid = true;
                    if let Some(s3d_id) = spine_sketch_3d_id {
                        if existing_ids.contains(s3d_id) {
                            p.push(*s3d_id);
                        }
                    }
                    push_solid_parents(&mut p, last_active_solid_id, &pending_suppressed_solids);
                }
                FeatureKind::LoftConic { .. }
                | FeatureKind::ImportedStep { .. }
                | FeatureKind::SheetMetal { .. }
                | FeatureKind::SheetBaseFlange { .. }
                | FeatureKind::SheetEdgeFlange { .. }
                | FeatureKind::SheetUnfold { .. }
                | FeatureKind::WeldmentFrame { .. }
                | FeatureKind::PipeRouting { .. } => {
                    produces_solid = true;
                    push_solid_parents(&mut p, last_active_solid_id, &pending_suppressed_solids);
                }
                FeatureKind::FillPatch { boundary_ref, .. }
                | FeatureKind::BoundaryPatchG2 { boundary_ref, .. } => {
                    produces_solid = true;
                    if let Some(sid) = boundary_ref
                        .as_ref()
                        .and_then(crate::document::SurfaceProfileRef::referenced_sketch_id)
                    {
                        if existing_ids.contains(&sid) {
                            p.push(sid);
                        }
                    }
                    push_solid_parents(&mut p, last_active_solid_id, &pending_suppressed_solids);
                }
                FeatureKind::RuledSurface {
                    profile_a_ref,
                    profile_b_ref,
                    ..
                } => {
                    produces_solid = true;
                    for pref in [profile_a_ref.as_ref(), profile_b_ref.as_ref()]
                        .into_iter()
                        .flatten()
                    {
                        if let Some(sid) = pref.referenced_sketch_id() {
                            if existing_ids.contains(&sid) {
                                p.push(sid);
                            }
                        }
                    }
                    push_solid_parents(&mut p, last_active_solid_id, &pending_suppressed_solids);
                }
                FeatureKind::GuideLoft {
                    start_profile_ref,
                    end_profile_ref,
                    guide_ref,
                    ..
                } => {
                    produces_solid = true;
                    for pref in [start_profile_ref.as_ref(), end_profile_ref.as_ref()]
                        .into_iter()
                        .flatten()
                    {
                        if let Some(sid) = pref.referenced_sketch_id() {
                            if existing_ids.contains(&sid) {
                                p.push(sid);
                            }
                        }
                    }
                    if let Some(sid) = guide_ref
                        .as_ref()
                        .and_then(crate::document::SurfaceGuideRef::referenced_sketch_id)
                    {
                        if existing_ids.contains(&sid) {
                            p.push(sid);
                        }
                    }
                    push_solid_parents(&mut p, last_active_solid_id, &pending_suppressed_solids);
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
                            push_solid_parents(
                                &mut p,
                                last_active_solid_id,
                                &pending_suppressed_solids,
                            );
                        }
                        _ => {}
                    }
                }
                FeatureKind::RefAxis { .. } | FeatureKind::RefPoint { .. } => {
                    produces_solid = false;
                }
            }

            // Connect explicit OCCT BRepTools_History TNP face/edge provenance parents
            if let Some(fkeys) = tnp_face_refs.get(&node.id) {
                for k in fkeys {
                    if k.feature_id != node.id
                        && existing_ids.contains(&k.feature_id)
                        && seen_upstream.contains(&k.feature_id)
                    {
                        p.push(k.feature_id);
                    }
                }
            }
            if let Some(ekeys) = tnp_edge_refs.get(&node.id) {
                for k in ekeys {
                    for efid in [k.face_a.feature_id, k.face_b.feature_id] {
                        if efid != node.id
                            && existing_ids.contains(&efid)
                            && seen_upstream.contains(&efid)
                        {
                            p.push(efid);
                        }
                    }
                }
            }

            p.sort_unstable();
            p.dedup();
            for &parent_id in &p {
                children.entry(parent_id).or_default().push(node.id);
            }
            parents.insert(node.id, p);
            children.entry(node.id).or_default();
            seen_upstream.insert(node.id);

            let has_prior_solid =
                last_active_solid_id.is_some() || !pending_suppressed_solids.is_empty();
            if produces_solid && (Self::creates_base_solid(&node.kind) || has_prior_solid) {
                if node.suppressed {
                    pending_suppressed_solids.push(node.id);
                } else {
                    last_active_solid_id = Some(node.id);
                    pending_suppressed_solids.clear();
                }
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

    pub fn ancestors_of(&self, id: FeatureId) -> HashSet<FeatureId> {
        let mut out = HashSet::new();
        let mut stack = vec![id];
        while let Some(cur) = stack.pop() {
            for &pa in self.parents_of(cur) {
                if out.insert(pa) {
                    stack.push(pa);
                }
            }
        }
        out
    }

    /// Returns all features affected by edits to `edited_ids` (including `edited_ids` themselves
    /// and all transitive downstream children in the dependency graph).
    pub fn affected_downstream(&self, edited_ids: &[FeatureId]) -> HashSet<FeatureId> {
        let mut dirty = HashSet::new();
        let mut stack: Vec<FeatureId> = Vec::with_capacity(edited_ids.len());
        for &id in edited_ids {
            if dirty.insert(id) {
                stack.push(id);
            }
        }
        while let Some(cur) = stack.pop() {
            for &ch in self.children_of(cur) {
                if dirty.insert(ch) {
                    stack.push(ch);
                }
            }
        }
        dirty
    }

    /// Detects any directed dependency cycles in the feature graph using deterministic 3-color DFS.
    /// Returns an empty vector for valid acyclic DAGs; otherwise returns each detected cycle path.
    pub fn detect_cycles(&self) -> Vec<Vec<FeatureId>> {
        let mut all_nodes: Vec<FeatureId> = self
            .parents
            .keys()
            .chain(self.children.keys())
            .copied()
            .collect();
        all_nodes.sort_unstable();
        all_nodes.dedup();

        // 0 = unvisited, 1 = on current DFS stack, 2 = finished
        let mut state: HashMap<FeatureId, u8> = HashMap::with_capacity(all_nodes.len());
        let mut stack: Vec<FeatureId> = Vec::new();
        let mut cycles: Vec<Vec<FeatureId>> = Vec::new();

        fn dfs(
            u: FeatureId,
            graph: &DependencyGraph,
            state: &mut HashMap<FeatureId, u8>,
            stack: &mut Vec<FeatureId>,
            cycles: &mut Vec<Vec<FeatureId>>,
        ) {
            state.insert(u, 1);
            stack.push(u);
            let mut nexts: Vec<FeatureId> = graph.children_of(u).to_vec();
            nexts.sort_unstable();
            for v in nexts {
                match state.get(&v).copied().unwrap_or(0) {
                    0 => dfs(v, graph, state, stack, cycles),
                    1 => {
                        if let Some(pos) = stack.iter().position(|&x| x == v) {
                            let mut cyc = stack[pos..].to_vec();
                            cyc.push(v);
                            cycles.push(cyc);
                        }
                    }
                    _ => {}
                }
            }
            stack.pop();
            state.insert(u, 2);
        }

        for node in all_nodes {
            if state.get(&node).copied().unwrap_or(0) == 0 {
                dfs(node, self, &mut state, &mut stack, &mut cycles);
            }
        }
        cycles
    }

    /// Returns true if the feature creates a brand-new solid without needing an existing base body.
    pub fn creates_base_solid(kind: &FeatureKind) -> bool {
        match kind {
            FeatureKind::ExtrudeBoss { .. }
            | FeatureKind::RevolveBoss { .. }
            | FeatureKind::LoftConic { .. }
            | FeatureKind::MultiSketchLoft { .. }
            | FeatureKind::Rib { .. }
            | FeatureKind::ImportedStep { .. }
            | FeatureKind::SheetMetal { .. }
            | FeatureKind::SheetBaseFlange { .. }
            | FeatureKind::WeldmentFrame { .. }
            | FeatureKind::PipeRouting { .. } => true,
            FeatureKind::FillPatch { boundary_ref, .. } => !boundary_ref
                .as_ref()
                .is_some_and(crate::document::SurfaceProfileRef::requires_base_body),
            FeatureKind::RuledSurface {
                profile_a_ref,
                profile_b_ref,
                ..
            } => {
                !profile_a_ref
                    .as_ref()
                    .is_some_and(crate::document::SurfaceProfileRef::requires_base_body)
                    && !profile_b_ref
                        .as_ref()
                        .is_some_and(crate::document::SurfaceProfileRef::requires_base_body)
            }
            FeatureKind::GuideLoft {
                start_profile_ref,
                end_profile_ref,
                guide_ref,
                ..
            } => {
                !start_profile_ref
                    .as_ref()
                    .is_some_and(crate::document::SurfaceProfileRef::requires_base_body)
                    && !end_profile_ref
                        .as_ref()
                        .is_some_and(crate::document::SurfaceProfileRef::requires_base_body)
                    && !guide_ref
                        .as_ref()
                        .is_some_and(crate::document::SurfaceGuideRef::requires_base_body)
            }
            FeatureKind::BoundaryPatchG2 {
                boundary_ref,
                support_face_id,
                support_face_signature,
                continuity_mode,
                ..
            } => {
                let mode = crate::document::BoundaryPatchMode::effective_for_legacy(
                    *continuity_mode,
                    support_face_id.is_some() || support_face_signature.is_some(),
                );
                !mode.requires_support_face()
                    && !boundary_ref
                        .as_ref()
                        .is_some_and(crate::document::SurfaceProfileRef::requires_base_body)
            }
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
            | FeatureKind::Groove { .. }
            | FeatureKind::DeleteFace { .. }
            | FeatureKind::MoveFace { .. }
            | FeatureKind::EditRecognizedHole { .. }
            | FeatureKind::SplitFace { .. }
            | FeatureKind::DeepHeal
            | FeatureKind::SurfaceKnit { .. }
            | FeatureKind::SurfaceTrim { .. }
            | FeatureKind::SurfaceExtend { .. }
            | FeatureKind::SheetEdgeFlange { .. }
            | FeatureKind::SheetUnfold { .. }
            | FeatureKind::CurveDrivenPattern { .. }
            | FeatureKind::TextEngrave { .. }
            | FeatureKind::ThickenSurface { .. } => true,
            FeatureKind::FillPatch { boundary_ref, .. } => boundary_ref
                .as_ref()
                .is_some_and(crate::document::SurfaceProfileRef::requires_base_body),
            FeatureKind::RuledSurface {
                profile_a_ref,
                profile_b_ref,
                ..
            } => {
                profile_a_ref
                    .as_ref()
                    .is_some_and(crate::document::SurfaceProfileRef::requires_base_body)
                    || profile_b_ref
                        .as_ref()
                        .is_some_and(crate::document::SurfaceProfileRef::requires_base_body)
            }
            FeatureKind::GuideLoft {
                start_profile_ref,
                end_profile_ref,
                guide_ref,
                ..
            } => {
                start_profile_ref
                    .as_ref()
                    .is_some_and(crate::document::SurfaceProfileRef::requires_base_body)
                    || end_profile_ref
                        .as_ref()
                        .is_some_and(crate::document::SurfaceProfileRef::requires_base_body)
                    || guide_ref
                        .as_ref()
                        .is_some_and(crate::document::SurfaceGuideRef::requires_base_body)
            }
            FeatureKind::BoundaryPatchG2 {
                boundary_ref,
                support_face_id,
                support_face_signature,
                continuity_mode,
                ..
            } => {
                let mode = crate::document::BoundaryPatchMode::effective_for_legacy(
                    *continuity_mode,
                    support_face_id.is_some() || support_face_signature.is_some(),
                );
                mode.requires_support_face()
                    || boundary_ref
                        .as_ref()
                        .is_some_and(crate::document::SurfaceProfileRef::requires_base_body)
            }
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
            FeatureKind::Fillet {
                edge_ids,
                edge_signatures,
                ..
            }
            | FeatureKind::Chamfer {
                edge_ids,
                edge_signatures,
                ..
            }
            | FeatureKind::AsymmetricChamfer {
                edge_ids,
                edge_signatures,
                ..
            } => !edge_ids.is_empty() || !edge_signatures.is_empty(),
            FeatureKind::Shell {
                remove_face_ids,
                face_signatures,
                face_thickness_overrides,
                ..
            } => {
                !remove_face_ids.is_empty()
                    || !face_signatures.is_empty()
                    || !face_thickness_overrides.is_empty()
            }
            FeatureKind::DeleteFace {
                face_ids,
                face_signatures,
                ..
            } => !face_ids.is_empty() || !face_signatures.is_empty(),
            FeatureKind::EditRecognizedHole {
                wall_face_ids,
                bottom_face_ids,
                wall_face_signatures,
                bottom_face_signatures,
                ..
            } => {
                !wall_face_ids.is_empty()
                    || !bottom_face_ids.is_empty()
                    || !wall_face_signatures.is_empty()
                    || !bottom_face_signatures.is_empty()
            }
            FeatureKind::Thread {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::Knurl {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::Groove {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::MoveFace {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::SplitFace {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::ThickenSurface {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::SurfaceExtend {
                face_id,
                face_signature,
                ..
            } => *face_id > 0 || face_signature.is_some(),
            FeatureKind::FillPatch { boundary_ref, .. } => boundary_ref
                .as_ref()
                .is_some_and(crate::document::SurfaceProfileRef::has_topological_ref),
            FeatureKind::RuledSurface {
                profile_a_ref,
                profile_b_ref,
                ..
            } => {
                profile_a_ref
                    .as_ref()
                    .is_some_and(crate::document::SurfaceProfileRef::has_topological_ref)
                    || profile_b_ref
                        .as_ref()
                        .is_some_and(crate::document::SurfaceProfileRef::has_topological_ref)
            }
            FeatureKind::GuideLoft {
                start_profile_ref,
                end_profile_ref,
                guide_ref,
                ..
            } => {
                start_profile_ref
                    .as_ref()
                    .is_some_and(crate::document::SurfaceProfileRef::has_topological_ref)
                    || end_profile_ref
                        .as_ref()
                        .is_some_and(crate::document::SurfaceProfileRef::has_topological_ref)
                    || guide_ref
                        .as_ref()
                        .is_some_and(crate::document::SurfaceGuideRef::has_topological_ref)
            }
            FeatureKind::BoundaryPatchG2 {
                boundary_ref,
                support_face_id,
                support_face_signature,
                ..
            } => {
                support_face_id.is_some_and(|id| id > 0)
                    || support_face_signature.is_some()
                    || boundary_ref
                        .as_ref()
                        .is_some_and(crate::document::SurfaceProfileRef::has_topological_ref)
            }
            FeatureKind::TextEngrave {
                face_id,
                face_signature,
                ..
            } => face_id.is_some_and(|id| id > 0) || face_signature.is_some(),
            _ => false,
        }
    }

    pub(crate) fn has_topological_ref_for(
        id: FeatureId,
        kind: &FeatureKind,
        tnp_face_refs: &HashMap<FeatureId, Vec<crate::tnp::TnpFaceKey>>,
        tnp_edge_refs: &HashMap<FeatureId, Vec<crate::tnp::TnpEdgeKey>>,
    ) -> bool {
        Self::has_topological_body_ref(kind)
            || tnp_face_refs.get(&id).is_some_and(|v| !v.is_empty())
            || tnp_edge_refs.get(&id).is_some_and(|v| !v.is_empty())
    }

    /// Authoritative move check enforcing:
    /// 1. Explicit sketch / reference-axis parent-before-child ordering
    /// 2. Topological face/edge parent-before-child ordering (including TNP provenance & transitive upstream solids)
    /// 3. Body-history prerequisite: every body-modifying feature must still have an active solid producer before it
    pub fn can_move(
        features: &[FeatureNode],
        id: FeatureId,
        target_idx: usize,
    ) -> Result<(), String> {
        Self::can_move_with_tnp(features, id, target_idx, &HashMap::new(), &HashMap::new())
    }

    pub fn can_move_with_tnp(
        features: &[FeatureNode],
        id: FeatureId,
        target_idx: usize,
        tnp_face_refs: &HashMap<FeatureId, Vec<crate::tnp::TnpFaceKey>>,
        tnp_edge_refs: &HashMap<FeatureId, Vec<crate::tnp::TnpEdgeKey>>,
    ) -> Result<(), String> {
        let Some(from_idx) = features.iter().position(|f| f.id == id) else {
            return Err(format!("Feature #{id} nicht gefunden"));
        };
        if target_idx >= features.len() {
            return Err("Zielposition außerhalb des Feature-Baums".to_string());
        }
        let orig_dag = Self::build_with_tnp(features, tnp_face_refs, tnp_edge_refs);
        let mut order: Vec<&FeatureNode> = features.iter().collect();
        let moved = order.remove(from_idx);
        order.insert(target_idx, moved);

        let pos_map: HashMap<FeatureId, usize> =
            order.iter().enumerate().map(|(i, f)| (f.id, i)).collect();

        let mut has_active_solid = false;
        let mut has_any_solid = false;
        for (i, f) in order.iter().enumerate() {
            // 1. Explicit sketch/plane/axis references
            let direct_refs: Vec<FeatureId> = match &f.kind {
                FeatureKind::Sketch {
                    plane_feature_id, ..
                }
                | FeatureKind::SplitFace {
                    plane_feature_id, ..
                }
                | FeatureKind::TextEngrave {
                    plane_feature_id, ..
                } => plane_feature_id.iter().copied().collect(),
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
                | FeatureKind::RevolveCut { sketch_id, .. } => vec![*sketch_id],
                FeatureKind::SweepPipe {
                    spine_sketch_3d_id, ..
                } => spine_sketch_3d_id.iter().copied().collect(),
                FeatureKind::SweepProfile {
                    sketch_id,
                    spine_sketch_3d_id,
                    ..
                } => {
                    let mut refs = vec![*sketch_id];
                    if let Some(s3d_id) = spine_sketch_3d_id {
                        refs.push(*s3d_id);
                    }
                    refs
                }
                FeatureKind::MultiSketchLoft { sketch_ids, .. } => sketch_ids.clone(),
                FeatureKind::BooleanCombine {
                    secondary_sketch_id,
                    ..
                } => vec![*secondary_sketch_id],
                FeatureKind::CircularBodyPattern { axis_ref, .. } => {
                    axis_ref.iter().copied().collect()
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

            // 2. Topological face/edge parent ordering (TNP provenance + transitive upstream body ancestors)
            if Self::has_topological_ref_for(f.id, &f.kind, tnp_face_refs, tnp_edge_refs) {
                for parent_id in orig_dag.ancestors_of(f.id) {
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

            // 3. Body-history prerequisite: modifying features cannot precede the first solid creator
            if Self::requires_base_body(&f.kind) {
                if !f.suppressed && !has_active_solid {
                    return Err(format!(
                        "Ungültige Körper-Historie: '{}' (#{}) benötigt einen vorhandenen Grundkörper davor",
                        f.name, f.id
                    ));
                }
                if f.suppressed && !has_any_solid {
                    return Err(format!(
                        "Ungültige Körper-Historie: unterdrücktes Feature '{}' (#{}) kann nicht vor den ersten Grundkörper verschoben werden",
                        f.name, f.id
                    ));
                }
            }
            if Self::creates_base_solid(&f.kind) {
                has_any_solid = true;
                if !f.suppressed {
                    has_active_solid = true;
                }
            }
        }
        Ok(())
    }

    /// Authoritative deletion check: blocks deleting `id` if any downstream feature explicitly
    /// references `id`, anchors topological references to `id`, or would lose its sole base body.
    pub fn can_delete(
        features: &[FeatureNode],
        id: FeatureId,
    ) -> Result<(), Vec<(FeatureId, String)>> {
        Self::can_delete_with_tnp(features, id, &HashMap::new(), &HashMap::new())
    }

    pub fn can_delete_with_tnp(
        features: &[FeatureNode],
        id: FeatureId,
        tnp_face_refs: &HashMap<FeatureId, Vec<crate::tnp::TnpFaceKey>>,
        tnp_edge_refs: &HashMap<FeatureId, Vec<crate::tnp::TnpEdgeKey>>,
    ) -> Result<(), Vec<(FeatureId, String)>> {
        let mut dependents: Vec<(FeatureId, String)> = Vec::new();
        let dag = Self::build_with_tnp(features, tnp_face_refs, tnp_edge_refs);

        let remaining_without_id: Vec<&FeatureNode> =
            features.iter().filter(|f| f.id != id).collect();
        let mut has_active_solid_after_delete = false;
        let mut has_any_solid_after_delete = false;
        let mut orphaned_body_mods: HashSet<FeatureId> = HashSet::new();
        for f in &remaining_without_id {
            if Self::requires_base_body(&f.kind)
                && ((!f.suppressed && !has_active_solid_after_delete)
                    || (f.suppressed && !has_any_solid_after_delete))
            {
                orphaned_body_mods.insert(f.id);
            }
            if Self::creates_base_solid(&f.kind) {
                has_any_solid_after_delete = true;
                if !f.suppressed {
                    has_active_solid_after_delete = true;
                }
            }
        }

        for f in features {
            if f.id == id {
                continue;
            }
            let explicit_ref = match &f.kind {
                FeatureKind::Sketch {
                    plane_feature_id, ..
                }
                | FeatureKind::SplitFace {
                    plane_feature_id, ..
                }
                | FeatureKind::TextEngrave {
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
                | FeatureKind::RevolveCut { sketch_id, .. } => *sketch_id == id,
                FeatureKind::SweepPipe {
                    spine_sketch_3d_id, ..
                } => *spine_sketch_3d_id == Some(id),
                FeatureKind::SweepProfile {
                    sketch_id,
                    spine_sketch_3d_id,
                    ..
                } => *sketch_id == id || *spine_sketch_3d_id == Some(id),
                FeatureKind::MultiSketchLoft { sketch_ids, .. } => sketch_ids.contains(&id),
                FeatureKind::BooleanCombine {
                    secondary_sketch_id,
                    ..
                } => *secondary_sketch_id == id,
                FeatureKind::CircularBodyPattern { axis_ref, .. } => *axis_ref == Some(id),
                _ => false,
            };
            let topo_ref =
                Self::has_topological_ref_for(f.id, &f.kind, tnp_face_refs, tnp_edge_refs)
                    && dag.ancestors_of(f.id).contains(&id);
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
    /// (parametric parent->child suppression cascade).
    ///
    /// Preserves the original topological DAG (toggling `suppressed = true` in-place rather than
    /// removing nodes) so intermediate solid suppressions never re-parent downstream topological
    /// features onto an earlier unrelated body.
    pub fn suppression_cascade(features: &[FeatureNode], id: FeatureId) -> Vec<FeatureId> {
        Self::suppression_cascade_with_tnp(features, id, &HashMap::new(), &HashMap::new())
    }

    pub fn suppression_cascade_with_tnp(
        features: &[FeatureNode],
        id: FeatureId,
        tnp_face_refs: &HashMap<FeatureId, Vec<crate::tnp::TnpFaceKey>>,
        tnp_edge_refs: &HashMap<FeatureId, Vec<crate::tnp::TnpEdgeKey>>,
    ) -> Vec<FeatureId> {
        let orig_dag = Self::build_with_tnp(features, tnp_face_refs, tnp_edge_refs);
        let mut to_suppress = HashSet::new();
        let mut ordered = Vec::new();
        to_suppress.insert(id);

        loop {
            let mut added_any = false;
            let mut has_active_solid = false;

            for f in features {
                let is_suppressed_now = f.suppressed || to_suppress.contains(&f.id);
                if is_suppressed_now {
                    continue;
                }

                let explicit_ref = match &f.kind {
                    FeatureKind::Sketch {
                        plane_feature_id, ..
                    }
                    | FeatureKind::SplitFace {
                        plane_feature_id, ..
                    }
                    | FeatureKind::TextEngrave {
                        plane_feature_id, ..
                    } => plane_feature_id.is_some_and(|pid| to_suppress.contains(&pid)),
                    FeatureKind::RefPlane {
                        definition:
                            Some(RefPlaneDef::OffsetAngle {
                                parent_plane_id: Some(pid),
                                ..
                            }),
                        ..
                    } => to_suppress.contains(pid),
                    FeatureKind::ExtrudeBoss { sketch_id, .. }
                    | FeatureKind::ExtrudeCut { sketch_id, .. }
                    | FeatureKind::RevolveBoss { sketch_id, .. }
                    | FeatureKind::RevolveCut { sketch_id, .. } => to_suppress.contains(sketch_id),
                    FeatureKind::SweepPipe {
                        spine_sketch_3d_id, ..
                    } => spine_sketch_3d_id.is_some_and(|sid| to_suppress.contains(&sid)),
                    FeatureKind::SweepProfile {
                        sketch_id,
                        spine_sketch_3d_id,
                        ..
                    } => {
                        to_suppress.contains(sketch_id)
                            || spine_sketch_3d_id.is_some_and(|sid| to_suppress.contains(&sid))
                    }
                    FeatureKind::MultiSketchLoft { sketch_ids, .. } => {
                        sketch_ids.iter().any(|sid| to_suppress.contains(sid))
                    }
                    FeatureKind::BooleanCombine {
                        secondary_sketch_id,
                        ..
                    } => to_suppress.contains(secondary_sketch_id),
                    FeatureKind::CircularBodyPattern { axis_ref, .. } => {
                        axis_ref.is_some_and(|aid| to_suppress.contains(&aid))
                    }
                    _ => false,
                };

                let topo_ref =
                    Self::has_topological_ref_for(f.id, &f.kind, tnp_face_refs, tnp_edge_refs)
                        && orig_dag
                            .ancestors_of(f.id)
                            .iter()
                            .any(|pid| to_suppress.contains(pid));

                let orphaned_body_mod = Self::requires_base_body(&f.kind) && !has_active_solid;

                if explicit_ref || topo_ref || orphaned_body_mod {
                    if to_suppress.insert(f.id) {
                        ordered.push(f.id);
                        added_any = true;
                    }
                } else if Self::creates_base_solid(&f.kind) {
                    has_active_solid = true;
                }
            }

            if !added_any {
                break;
            }
        }
        ordered
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BasePlane, PartDocument, PlaneRef};
    use hainbuch_sketch::Sketch2D;

    #[test]
    fn wave4_dag_enforces_structural_body_history_in_can_move_and_can_delete() {
        let mut doc = PartDocument::empty("DagStructuralTest");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
        let sk_id = doc.push_feature(
            "SkBase",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        let boss_id = doc.push_feature(
            "Boss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let hole_id = doc.push_feature(
            "Hole",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: 0.0,
                y_mm: 0.0,
                diameter_mm: 8.0,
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
        let fillet_id = doc.push_feature(
            "EdgeFillet",
            FeatureKind::Fillet {
                edge_ids: vec![1],
                edge_signatures: Vec::new(),
                radius_mm: 1.0,
                radius_end_mm: None,
            },
        );

        // Topological edge_ids dependency blocks moving EdgeFillet before Hole AND deleting Hole
        assert!(DependencyGraph::can_move(&doc.features, fillet_id, 2).is_err());
        assert!(DependencyGraph::can_move(&doc.features, hole_id, 3).is_err());
        assert!(DependencyGraph::can_delete(&doc.features, hole_id).is_err());

        // Even when Hole & EdgeFillet are suppressed, deleting the sole Boss is blocked consistently
        doc.feature_mut(hole_id).unwrap().suppressed = true;
        doc.feature_mut(fillet_id).unwrap().suppressed = true;
        assert!(DependencyGraph::can_move(&doc.features, hole_id, 0).is_err());
        assert!(
            DependencyGraph::can_delete(&doc.features, boss_id).is_err(),
            "deleting sole base solid must be blocked even when downstream body-mods are suppressed"
        );
        // Transitive topological parent links across suppressed intermediate feature (Hole) MUST be preserved!
        assert!(
            DependencyGraph::can_delete(&doc.features, hole_id).is_err(),
            "deleting suppressed intermediate feature Hole must remain blocked while EdgeFillet depends on it"
        );
        assert!(
            DependencyGraph::can_move(&doc.features, fillet_id, 2).is_err(),
            "moving EdgeFillet before suppressed intermediate Hole must remain blocked"
        );
        assert!(
            DependencyGraph::can_move(&doc.features, hole_id, 3).is_err(),
            "moving suppressed intermediate Hole after EdgeFillet must remain blocked"
        );
    }

    #[test]
    fn v17_6_dag_detects_cycles_and_computes_affected_downstream() {
        let doc = PartDocument::sample_hainbuch_flange();
        let dag = DependencyGraph::build(&doc.features);
        assert!(
            dag.detect_cycles().is_empty(),
            "Valid parametric part DAG must have zero cycles"
        );
        let first_id = doc.features[0].id;
        let downstream = dag.affected_downstream(&[first_id]);
        assert!(downstream.contains(&first_id));
        assert!(
            downstream.len() >= 3,
            "Editing base sketch must mark downstream solid features dirty, got {:?}",
            downstream
        );

        // Inject synthetic A -> B -> C -> A cycle and verify deterministic detection
        let mut cyclic = DependencyGraph::default();
        cyclic.children.insert(10, vec![20]);
        cyclic.children.insert(20, vec![30]);
        cyclic.children.insert(30, vec![10]);
        cyclic.parents.insert(10, vec![30]);
        cyclic.parents.insert(20, vec![10]);
        cyclic.parents.insert(30, vec![20]);
        let cycles = cyclic.detect_cycles();
        assert_eq!(cycles.len(), 1);
        assert_eq!(cycles[0], vec![10, 20, 30, 10]);
    }
}
