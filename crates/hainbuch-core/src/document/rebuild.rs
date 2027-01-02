//! Feature-tree rebuild, incremental/staged caching, and parameter-binding evaluation.

use super::*;
use std::hash::{Hash, Hasher};

/// Minimum count of active solid-mutating features before `PartDocument::rebuild` /
/// `rebuild_incremental` / `rebuild_incremental_cancellable` persists and consults the on-disk
/// `PartRebuild` cache. Keeps lightweight synthetic/interactive parts (`<= 10` solid ops) in-memory
/// with zero disk I/O overhead and zero OCCT ASCII `.brep` roundtrip drift against live direct-edit
/// previews, while complex industrial parts (e.g. 33-feature `futterkoerper`) reload in `< 1 s`.
const PART_DISK_CACHE_MIN_SOLID_OPS: usize = 11;

#[inline]
fn is_non_solid_metadata_feature(kind: &FeatureKind) -> bool {
    matches!(
        kind,
        FeatureKind::Sketch { .. }
            | FeatureKind::SketchOnFace { .. }
            | FeatureKind::Sketch3D { .. }
            | FeatureKind::RefPlane { .. }
            | FeatureKind::RefAxis { .. }
            | FeatureKind::RefPoint { .. }
    )
}

fn is_eligible_for_part_disk_cache(eval_features: &[FeatureNode]) -> bool {
    let solid_ops = eval_features
        .iter()
        .filter(|f| !f.suppressed && !is_non_solid_metadata_feature(&f.kind))
        .count();
    solid_ops >= PART_DISK_CACHE_MIN_SOLID_OPS
}

#[inline]
fn canonical_f64_bits(v: f64) -> Option<u64> {
    if !v.is_finite() {
        return None;
    }
    if v == 0.0 {
        Some(0.0_f64.to_bits())
    } else {
        Some(v.to_bits())
    }
}

fn compute_part_rebuild_cache_key_from_eval(
    doc: &PartDocument,
    eval_features: &[FeatureNode],
    resolved_parameters: &HashMap<String, f64>,
    linear_deflection: f64,
) -> Option<String> {
    if !linear_deflection.is_finite() || linear_deflection <= 0.0 {
        return None;
    }
    let mut payload = Vec::with_capacity(4096);
    payload.extend_from_slice(b"HAINBUCH_PART_REBUILD_CACHE_V1|OCCT_BREP_V11|");
    payload.extend_from_slice(&canonical_f64_bits(linear_deflection)?.to_le_bytes());
    payload.push(b'|');
    payload.extend_from_slice(&0.25_f64.to_bits().to_le_bytes());
    payload.push(b'|');

    payload.extend_from_slice(&serde_json::to_vec(eval_features).ok()?);
    payload.push(b'|');
    payload.extend_from_slice(&serde_json::to_vec(&doc.parameters).ok()?);
    payload.push(b'|');

    let mut sorted_resolved: BTreeMap<&str, u64> = BTreeMap::new();
    for (k, &v) in resolved_parameters {
        sorted_resolved.insert(k.as_str(), canonical_f64_bits(v)?);
    }
    payload.extend_from_slice(&serde_json::to_vec(&sorted_resolved).ok()?);
    payload.push(b'|');

    payload.extend_from_slice(&serde_json::to_vec(&doc.parameter_bindings).ok()?);
    payload.push(b'|');
    payload.extend_from_slice(&serde_json::to_vec(&doc.pattern_threads).ok()?);
    payload.push(b'|');

    let sorted_tnp_faces: BTreeMap<FeatureId, &Vec<crate::tnp::TnpFaceKey>> =
        doc.tnp_face_refs.iter().map(|(&k, v)| (k, v)).collect();
    payload.extend_from_slice(&serde_json::to_vec(&sorted_tnp_faces).ok()?);
    payload.push(b'|');

    let sorted_tnp_edges: BTreeMap<FeatureId, &Vec<crate::tnp::TnpEdgeKey>> =
        doc.tnp_edge_refs.iter().map(|(&k, v)| (k, v)).collect();
    payload.extend_from_slice(&serde_json::to_vec(&sorted_tnp_edges).ok()?);
    payload.push(b'|');

    payload.extend_from_slice(&serde_json::to_vec(&doc.material).ok()?);
    payload.push(b'|');
    payload.extend_from_slice(&serde_json::to_vec(&doc.material_status).ok()?);
    payload.push(b'|');
    payload.extend_from_slice(&serde_json::to_vec(&doc.geometry_provenance).ok()?);
    payload.push(b'|');
    payload.extend_from_slice(&serde_json::to_vec(&doc.standard_plane_visibility).ok()?);

    // Mix live cryptographic SHA-256 of any external linked STEP files + PMI sidecars
    // (fail closed to `None` if an external file cannot be safely read).
    for feat in eval_features {
        if feat.suppressed {
            continue;
        }
        if let FeatureKind::ImportedStep { path } = &feat.kind {
            let bytes = read_regular_file_bytes_bounded(path, MAX_LINKED_CAD_FILE_BYTES).ok()?;
            payload.extend_from_slice(b"|STEP|");
            payload.extend_from_slice(&feat.id.to_le_bytes());
            payload.push(b'|');
            payload.extend_from_slice(crate::drawing::sha256_hex(&bytes).as_bytes());
            let sidecar = probe_step_sidecar(path);
            payload.push(b'|');
            payload.push(u8::from(sidecar.present));
            if let Some(ref sc_sha) = sidecar.sha256 {
                payload.extend_from_slice(sc_sha.as_bytes());
            }
            if let Some(ref sc_err) = sidecar.read_error {
                payload.extend_from_slice(sc_err.as_bytes());
            }
        }
    }

    Some(crate::drawing::sha256_hex(&payload))
}

/// Computes the feature chain hash while mixing in the live cryptographic SHA-256 of any external
/// linked CAD file (`FeatureKind::ImportedStep`), ensuring `RebuildCache` invalidates
/// deterministically even when an external STEP file is overwritten in-place with identical byte
/// length and filesystem mtime.
fn compute_feature_chain_hash_live(
    prev_hash: u64,
    feat: &FeatureNode,
    tnp_faces: Option<&[crate::tnp::TnpFaceKey]>,
    tnp_edges: Option<&[crate::tnp::TnpEdgeKey]>,
    pattern_thread: Option<&PatternThreadSpec>,
    is_blocked: bool,
) -> Option<u64> {
    let base = compute_feature_chain_hash(
        prev_hash,
        feat,
        tnp_faces,
        tnp_edges,
        pattern_thread,
        is_blocked,
    )?;
    if let FeatureKind::ImportedStep { path } = &feat.kind {
        let mut hasher = std::collections::hash_map::DefaultHasher::new();
        base.hash(&mut hasher);
        match read_regular_file_bytes_bounded(path, MAX_LINKED_CAD_FILE_BYTES) {
            Ok(bytes) => {
                1u8.hash(&mut hasher);
                crate::drawing::sha256_hex(&bytes).hash(&mut hasher);
            }
            Err(_) => {
                0u8.hash(&mut hasher);
            }
        }
        return Some(hasher.finish());
    }
    Some(base)
}

struct PreparedEvalPlan {
    resolved_parameters: HashMap<String, f64>,
    eval_features: Vec<FeatureNode>,
    pre_diagnostics: Vec<FeatureDiagnostic>,
    blocked_features: HashSet<FeatureId>,
    geometry_stale: bool,
}

impl PartDocument {
    /// Computes the deterministic SHA-256 key used by the persistent `PartRebuild` disk cache for
    /// this document at `linear_deflection`, or `None` if inputs are non-finite, stale, or contain
    /// unreadable linked external CAD files.
    pub fn part_rebuild_cache_key(&self, linear_deflection: f64) -> Option<String> {
        let dag = DependencyGraph::build_with_tnp(
            &self.features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        );
        let prep = self.prepare_eval_features(&dag);
        let has_pre_errors = prep.pre_diagnostics.iter().any(FeatureDiagnostic::is_error);
        if prep.geometry_stale || has_pre_errors {
            return None;
        }
        let limit = self
            .rollback_count
            .unwrap_or(prep.eval_features.len())
            .min(prep.eval_features.len());
        if limit == 0 {
            return None;
        }
        compute_part_rebuild_cache_key_from_eval(
            self,
            &prep.eval_features[..limit],
            &prep.resolved_parameters,
            linear_deflection,
        )
    }

    pub fn rebuild(&self, linear_deflection: f64) -> RebuildOutput {
        self.rebuild_impl(None, linear_deflection, true, None)
    }

    /// Evaluates the feature tree incrementally using a prefix `RebuildCache`.
    pub fn rebuild_incremental(
        &self,
        cache: &mut RebuildCache,
        linear_deflection: f64,
    ) -> RebuildOutput {
        self.rebuild_impl(Some(cache), linear_deflection, true, None)
    }

    /// Evaluates the feature tree incrementally with end-to-end cooperative cancellation
    /// propagated into both the feature evaluation loop AND OpenCASCADE C++ operations
    /// (`Message_ProgressIndicator`). On cancellation, returns early with `cancelled == true`
    /// without mutating or corrupting `cache`.
    pub fn rebuild_incremental_cancellable(
        &self,
        cache: &mut RebuildCache,
        linear_deflection: f64,
        cancel: Option<&crate::job::CancellationToken>,
    ) -> RebuildOutput {
        self.rebuild_impl(Some(cache), linear_deflection, true, cancel)
    }

    /// Resolves global parameters, validates the dependency DAG for cycles, applies live parameter
    /// bindings, and computes the exact set of blocked features (cycle members + features with
    /// invalid parameter bindings + all their transitive DAG dependents).
    fn prepare_eval_features(&self, dag: &DependencyGraph) -> PreparedEvalPlan {
        let (resolved_parameters, param_errors) = resolve_parameters(&self.parameters);
        let mut pre_diagnostics = Vec::new();
        let mut direct_blocked: HashSet<FeatureId> = HashSet::new();
        let mut has_dangling_binding = false;

        for cyc in dag.detect_cycles() {
            let cyc_str: Vec<String> = cyc.iter().map(|id| format!("#{id}")).collect();
            for &fid in &cyc {
                direct_blocked.insert(fid);
            }
            pre_diagnostics.push(FeatureDiagnostic::error(
                cyc.first().copied().unwrap_or(0),
                DiagCode::InvalidParameter,
                format!(
                    "Zyklische Feature-Abhängigkeit im DAG erkannt (betroffene Features blockiert): {}",
                    cyc_str.join(" -> ")
                ),
            ));
        }
        for (pname, perr) in param_errors {
            pre_diagnostics.push(FeatureDiagnostic::error(
                0,
                DiagCode::InvalidParameter,
                format!("Parameter '{pname}': {perr}"),
            ));
        }

        // Apply live parameter bindings onto evaluation features so cache hashes reflect resolved values.
        // Any invalid field, missing target feature, non-finite value, or failed expression is an ERROR
        // that blocks the affected feature (and its transitive DAG dependents) instead of silently
        // evaluating stale geometry!
        let eval_features: Vec<FeatureNode> = if self.parameter_bindings.is_empty() {
            self.features.clone()
        } else {
            let mut cloned = self.features.clone();
            for b in &self.parameter_bindings {
                match eval_expression(&b.expr, &resolved_parameters) {
                    Ok(val) if val.is_finite() => {
                        if let Some(node) = cloned.iter_mut().find(|f| f.id == b.feature_id) {
                            if !apply_feature_field(&mut node.kind, &b.field, val) {
                                direct_blocked.insert(b.feature_id);
                                pre_diagnostics.push(FeatureDiagnostic::error(
                                    b.feature_id,
                                    DiagCode::InvalidParameter,
                                    format!(
                                        "Parameterbindung blockiert: Feld '{}' existiert nicht oder Wert ({val:.4}) ungültig auf '{}'",
                                        b.field, node.name
                                    ),
                                ));
                            }
                        } else {
                            has_dangling_binding = true;
                            direct_blocked.insert(b.feature_id);
                            pre_diagnostics.push(FeatureDiagnostic::error(
                                b.feature_id,
                                DiagCode::MissingReference,
                                format!(
                                    "Parameterbindung blockiert: Ziel-Feature #{} existiert nicht",
                                    b.feature_id
                                ),
                            ));
                        }
                    }
                    Ok(val) => {
                        direct_blocked.insert(b.feature_id);
                        pre_diagnostics.push(FeatureDiagnostic::error(
                            b.feature_id,
                            DiagCode::InvalidParameter,
                            format!(
                                "Parameterbindung für Feld '{}' liefert nicht-endlichen Wert ({val})",
                                b.field
                            ),
                        ));
                    }
                    Err(e) => {
                        direct_blocked.insert(b.feature_id);
                        pre_diagnostics.push(FeatureDiagnostic::error(
                            b.feature_id,
                            DiagCode::InvalidParameter,
                            format!("Gleichung für Feld '{}': {e}", b.field),
                        ));
                    }
                }
            }
            cloned
        };

        let blocked_features: HashSet<FeatureId> = if direct_blocked.is_empty() {
            HashSet::new()
        } else {
            let seeds: Vec<FeatureId> = direct_blocked.iter().copied().collect();
            dag.affected_downstream(&seeds)
        };
        let geometry_stale = !blocked_features.is_empty() || has_dangling_binding;
        PreparedEvalPlan {
            resolved_parameters,
            eval_features,
            pre_diagnostics,
            blocked_features,
            geometry_stale,
        }
    }

    /// Evaluates the feature tree and returns a zero-copy shared `Arc<RenderMesh>` directly from
    /// Cache 2.0. On an exact warm cache hit this bypasses both OCCT `EvalState` cloning and
    /// `RenderMesh` vertex/index cloning (`O(1)` atomic refcount bump); on a cold build it
    /// tessellates once and shares the `Arc` without cloning vertex buffers.
    pub fn rebuild_shared_mesh(
        &self,
        cache: &mut RebuildCache,
        linear_deflection: f64,
    ) -> Option<std::sync::Arc<RenderMesh>> {
        let deflection_bits = linear_deflection.to_bits();
        if let Some(fa) = cache.final_artifacts.as_ref() {
            if fa.deflection_bits == deflection_bits {
                let dag = DependencyGraph::build_with_tnp(
                    &self.features,
                    &self.tnp_face_refs,
                    &self.tnp_edge_refs,
                );
                let prep = self.prepare_eval_features(&dag);
                let has_pre_errors = prep
                    .pre_diagnostics
                    .iter()
                    .any(|d| d.severity == crate::eval::Severity::Error);
                if !prep.geometry_stale && !has_pre_errors {
                    let limit = self
                        .rollback_count
                        .unwrap_or(prep.eval_features.len())
                        .min(prep.eval_features.len());
                    let mut prev_hash: Option<u64> = Some(CACHE_FORMAT);
                    for feat in &prep.eval_features[..limit] {
                        prev_hash = prev_hash.and_then(|ph| {
                            compute_feature_chain_hash_live(
                                ph,
                                feat,
                                self.tnp_face_refs.get(&feat.id).map(Vec::as_slice),
                                self.tnp_edge_refs.get(&feat.id).map(Vec::as_slice),
                                self.pattern_threads.get(&feat.id),
                                prep.blocked_features.contains(&feat.id),
                            )
                        });
                    }
                    if limit > 0 && prev_hash == Some(fa.chain_hash) {
                        return Some(std::sync::Arc::clone(&fa.mesh));
                    }
                }
            }
        }
        self.rebuild_impl(Some(cache), linear_deflection, false, None)
            .mesh_arc
    }
}

impl PartDocument {
    /// Returns structured `Severity::Error` diagnostic identities `(feature_id, code, kernel_code, message)`
    /// on the current document using the caller's warm `RebuildCache` (`O(1)` on warm hit, zero redundant
    /// cold rebuild) so transactional command rollback detects both new-feature errors AND error swaps
    /// inside the same feature.
    pub(crate) fn cached_error_identities(
        &self,
        cache: &mut RebuildCache,
        linear_deflection: f64,
    ) -> HashSet<ErrorDiagnosticIdentity> {
        let dag = DependencyGraph::build_with_tnp(
            &self.features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        );
        let prep = self.prepare_eval_features(&dag);
        let mut err_ids: HashSet<ErrorDiagnosticIdentity> = prep
            .pre_diagnostics
            .iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .map(diagnostic_error_identity)
            .collect();
        let limit = self
            .rollback_count
            .unwrap_or(prep.eval_features.len())
            .min(prep.eval_features.len());
        if limit == 0 {
            return err_ids;
        }
        if !prep.geometry_stale && cache.chain_hashes.len() >= limit && cache.entries.len() >= limit
        {
            let mut prev_hash: Option<u64> = Some(CACHE_FORMAT);
            let mut all_match = true;
            for (i, feat) in prep.eval_features[..limit].iter().enumerate() {
                prev_hash = prev_hash.and_then(|ph| {
                    compute_feature_chain_hash_live(
                        ph,
                        feat,
                        self.tnp_face_refs.get(&feat.id).map(Vec::as_slice),
                        self.tnp_edge_refs.get(&feat.id).map(Vec::as_slice),
                        self.pattern_threads.get(&feat.id),
                        prep.blocked_features.contains(&feat.id),
                    )
                });
                if prev_hash != Some(cache.chain_hashes[i]) {
                    all_match = false;
                    break;
                }
            }
            if all_match {
                if let Some(Some(entry)) = cache.entries.get(limit - 1) {
                    err_ids.extend(
                        entry
                            .state
                            .diagnostics
                            .iter()
                            .filter(|d| d.severity == crate::eval::Severity::Error)
                            .map(diagnostic_error_identity),
                    );
                    return err_ids;
                }
            }
        }
        self.rebuild_impl(Some(cache), linear_deflection, false, None)
            .diagnostics
            .iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .map(diagnostic_error_identity)
            .collect()
    }
}

impl PartDocument {
    /// Returns the set of `FeatureId`s currently carrying a `Severity::Error` diagnostic using the
    /// caller's warm `RebuildCache` (`O(1)` on warm hit, zero redundant cold rebuild).
    pub fn cached_error_features(
        &self,
        cache: &mut RebuildCache,
        linear_deflection: f64,
    ) -> HashSet<FeatureId> {
        let dag = DependencyGraph::build_with_tnp(
            &self.features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        );
        let prep = self.prepare_eval_features(&dag);
        let mut err_fids: HashSet<FeatureId> = prep
            .pre_diagnostics
            .iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .map(|d| d.feature_id)
            .collect();
        let limit = self
            .rollback_count
            .unwrap_or(prep.eval_features.len())
            .min(prep.eval_features.len());
        if limit == 0 {
            return err_fids;
        }
        if !prep.geometry_stale && cache.chain_hashes.len() >= limit && cache.entries.len() >= limit
        {
            let mut prev_hash: Option<u64> = Some(CACHE_FORMAT);
            let mut all_match = true;
            for (i, feat) in prep.eval_features[..limit].iter().enumerate() {
                prev_hash = prev_hash.and_then(|ph| {
                    compute_feature_chain_hash_live(
                        ph,
                        feat,
                        self.tnp_face_refs.get(&feat.id).map(Vec::as_slice),
                        self.tnp_edge_refs.get(&feat.id).map(Vec::as_slice),
                        self.pattern_threads.get(&feat.id),
                        prep.blocked_features.contains(&feat.id),
                    )
                });
                if prev_hash != Some(cache.chain_hashes[i]) {
                    all_match = false;
                    break;
                }
            }
            if all_match {
                if let Some(Some(entry)) = cache.entries.get(limit - 1) {
                    err_fids.extend(
                        entry
                            .state
                            .diagnostics
                            .iter()
                            .filter(|d| d.severity == crate::eval::Severity::Error)
                            .map(|d| d.feature_id),
                    );
                    return err_fids;
                }
            }
        }
        self.rebuild_impl(Some(cache), linear_deflection, false, None)
            .diagnostics
            .into_iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .map(|d| d.feature_id)
            .collect()
    }

    /// Evaluates `self` against an immutable reference to `base_cache` (reusing warm prefix
    /// snapshots, selective DAG branch caches, and final artifacts at full speed) while staging
    /// EVERY cache write into a [`crate::eval::StagedCacheCommit`] so a rollback or cancellation
    /// leaves `base_cache` 100% untouched.
    pub(crate) fn rebuild_staged_against_cache(
        &self,
        base_cache: &RebuildCache,
        linear_deflection: f64,
    ) -> (RebuildOutput, crate::eval::StagedCacheCommit) {
        self.rebuild_staged_impl(base_cache, linear_deflection, true, None)
    }

    /// Returns the number of `Severity::Error` diagnostics on the current document using the
    /// caller's warm `RebuildCache` without performing a redundant cold rebuild. On a warm cache
    /// hit this reads directly from the cached terminal `EvalState` in `O(1)` (`~10 us`, zero
    /// OCCT rebuild and zero `RenderMesh` clone).
    pub fn cached_error_count(&self, cache: &mut RebuildCache, linear_deflection: f64) -> usize {
        let dag = DependencyGraph::build_with_tnp(
            &self.features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        );
        let prep = self.prepare_eval_features(&dag);
        let pre_err_count = prep
            .pre_diagnostics
            .iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .count();
        let limit = self
            .rollback_count
            .unwrap_or(prep.eval_features.len())
            .min(prep.eval_features.len());
        if limit == 0 {
            return pre_err_count;
        }
        if !prep.geometry_stale && cache.chain_hashes.len() >= limit && cache.entries.len() >= limit
        {
            let mut prev_hash: Option<u64> = Some(CACHE_FORMAT);
            let mut all_match = true;
            for (i, feat) in prep.eval_features[..limit].iter().enumerate() {
                prev_hash = prev_hash.and_then(|ph| {
                    compute_feature_chain_hash_live(
                        ph,
                        feat,
                        self.tnp_face_refs.get(&feat.id).map(Vec::as_slice),
                        self.tnp_edge_refs.get(&feat.id).map(Vec::as_slice),
                        self.pattern_threads.get(&feat.id),
                        prep.blocked_features.contains(&feat.id),
                    )
                });
                if prev_hash != Some(cache.chain_hashes[i]) {
                    all_match = false;
                    break;
                }
            }
            if all_match {
                if let Some(Some(entry)) = cache.entries.get(limit - 1) {
                    let eval_errs = entry
                        .state
                        .diagnostics
                        .iter()
                        .filter(|d| d.severity == crate::eval::Severity::Error)
                        .count();
                    return pre_err_count + eval_errs;
                }
            }
        }
        // Cache miss on unmodified baseline: warm the caller's cache once (no mesh clone needed).
        let build = self.rebuild_impl(Some(cache), linear_deflection, false, None);
        build
            .diagnostics
            .iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .count()
    }

    fn rebuild_impl(
        &self,
        mut cache: Option<&mut RebuildCache>,
        linear_deflection: f64,
        materialize_owned_mesh: bool,
        cancel: Option<&crate::job::CancellationToken>,
    ) -> RebuildOutput {
        let t0 = Instant::now();
        let _occt_cancel_guard =
            cancel.map(|tok| hainbuch_kernel::ScopedOcctCancelGuard::bind(tok.kernel_flag()));
        let is_cancelled = || cancel.is_some_and(crate::job::CancellationToken::is_cancelled);
        let dag = DependencyGraph::build_with_tnp(
            &self.features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        );
        let PreparedEvalPlan {
            resolved_parameters,
            eval_features,
            mut pre_diagnostics,
            blocked_features,
            geometry_stale,
        } = self.prepare_eval_features(&dag);
        let directly_diagnosed_blocked: HashSet<FeatureId> = pre_diagnostics
            .iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .map(|d| d.feature_id)
            .collect();
        let mut blocked_feature_ids: Vec<FeatureId> = blocked_features.iter().copied().collect();
        blocked_feature_ids.sort_unstable();

        let limit = self
            .rollback_count
            .unwrap_or(eval_features.len())
            .min(eval_features.len());

        let has_pre_errors = pre_diagnostics.iter().any(FeatureDiagnostic::is_error);

        let dag_branch_hashes = compute_dag_branch_hashes(
            &eval_features[..limit],
            &blocked_features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
            &self.pattern_threads,
        );

        if cancel.is_some() {
            if let Some(c) = cache {
                let (out, staged) =
                    self.rebuild_staged_impl(c, linear_deflection, materialize_owned_mesh, cancel);
                if !out.cancelled && !is_cancelled() {
                    staged.commit_into(c);
                }
                return out;
            }
        }

        let part_disk_cache_eligible = !geometry_stale
            && !has_pre_errors
            && limit > 0
            && !crate::disk_cache::is_disk_cache_disabled()
            && is_eligible_for_part_disk_cache(&eval_features[..limit]);

        // Persistent SHA-256 `PartRebuild` disk cache fast path for standalone `rebuild()` (`cache: None`).
        let standalone_part_cache_key =
            if cache.is_none() && part_disk_cache_eligible && !is_cancelled() {
                compute_part_rebuild_cache_key_from_eval(
                    self,
                    &eval_features[..limit],
                    &resolved_parameters,
                    linear_deflection,
                )
            } else {
                None
            };
        if let Some(ref key) = standalone_part_cache_key {
            let cache_dir = crate::disk_cache::default_part_rebuild_cache_dir();
            if let Some(hit) =
                crate::disk_cache::load_cached_part_rebuild(&cache_dir, key, linear_deflection)
            {
                return self.build_output_from_disk_cache_hit(
                    hit,
                    resolved_parameters,
                    dag,
                    limit,
                    materialize_owned_mesh,
                    t0,
                );
            }
        }

        let (
            mut state,
            feature_timings,
            reused_features,
            evaluated_features,
            selective_cache_hits,
            final_chain_hash,
            mut cancelled,
        ) = if let Some(c) = cache.as_deref_mut() {
            if is_cancelled() {
                (
                    EvalState::new(
                        self.tnp_face_refs.clone(),
                        self.tnp_edge_refs.clone(),
                        self.pattern_threads.clone(),
                    ),
                    Vec::new(),
                    0,
                    0,
                    0,
                    None,
                    true,
                )
            } else {
                let mut chain_hashes: Vec<Option<u64>> = Vec::with_capacity(eval_features.len());
                let mut prev_hash: Option<u64> = Some(CACHE_FORMAT);
                for feat in &eval_features {
                    let h = prev_hash.and_then(|ph| {
                        compute_feature_chain_hash_live(
                            ph,
                            feat,
                            self.tnp_face_refs.get(&feat.id).map(Vec::as_slice),
                            self.tnp_edge_refs.get(&feat.id).map(Vec::as_slice),
                            self.pattern_threads.get(&feat.id),
                            blocked_features.contains(&feat.id),
                        )
                    });
                    chain_hashes.push(h);
                    prev_hash = h;
                }

                let mut k = 0usize;
                while k < c.chain_hashes.len()
                    && k < chain_hashes.len()
                    && chain_hashes[k] == Some(c.chain_hashes[k])
                {
                    k += 1;
                }

                // Cold `RebuildCache` fast path for complex multi-feature parts (e.g. GUI open on
                // 33-feature `futterkoerper`): consult persistent `PartRebuild` disk cache and seed
                // the terminal in-memory cache slot + `final_artifacts` for O(1) subsequent hits.
                if k == 0 && c.chain_hashes.is_empty() && part_disk_cache_eligible {
                    if let Some(key) = compute_part_rebuild_cache_key_from_eval(
                        self,
                        &eval_features[..limit],
                        &resolved_parameters,
                        linear_deflection,
                    ) {
                        let cache_dir = crate::disk_cache::default_part_rebuild_cache_dir();
                        if let Some(hit) = crate::disk_cache::load_cached_part_rebuild(
                            &cache_dir,
                            &key,
                            linear_deflection,
                        ) {
                            let out = self.build_output_from_disk_cache_hit_and_warm_cache(
                                hit,
                                c,
                                &eval_features[..limit],
                                &chain_hashes[..limit],
                                linear_deflection,
                                resolved_parameters,
                                dag,
                                limit,
                                materialize_owned_mesh,
                                t0,
                            );
                            return out;
                        }
                    }
                }

                c.chain_hashes.truncate(k);
                c.entries.truncate(k);

                // Find nearest retained snapshot <= k.min(limit) (supports byte-budgeted prefix eviction!).
                let max_resume = k.min(limit);
                let mut start = 0usize;
                let mut st = EvalState::new(
                    self.tnp_face_refs.clone(),
                    self.tnp_edge_refs.clone(),
                    self.pattern_threads.clone(),
                );
                if max_resume > 0 {
                    if let Some(snap_idx) =
                        c.entries[..max_resume].iter().rposition(|e| e.is_some())
                    {
                        if let Some(ref entry) = c.entries[snap_idx] {
                            match entry.state.try_clone() {
                                Ok(mut cloned) => {
                                    cloned.tnp_face_refs = self.tnp_face_refs.clone();
                                    cloned.tnp_edge_refs = self.tnp_edge_refs.clone();
                                    cloned.pattern_threads = self.pattern_threads.clone();
                                    start = snap_idx + 1;
                                    st = cloned;
                                }
                                Err(_) => {
                                    c.clear();
                                }
                            }
                        }
                    }
                }

                let mut timings = Vec::with_capacity(limit);
                for (i, feat) in eval_features.iter().enumerate().take(start) {
                    let (fc, ec) = c
                        .entries
                        .get(i)
                        .and_then(|e| e.as_ref())
                        .map(|ce| (ce.state.last_face_count, ce.state.last_edge_count))
                        .unwrap_or((st.last_face_count, st.last_edge_count));
                    timings.push(FeatureTiming {
                        feature_id: feat.id,
                        name: feat.name.clone(),
                        icon: feat.icon().to_string(),
                        elapsed_ms: 0.0,
                        from_cache: true,
                        face_count: fc,
                        edge_count: ec,
                    });
                }

                let mut snapshot_ok = true;
                let mut selective_hits = 0usize;
                let mut eval_count = 0usize;
                let mut aborted = false;
                for i in start..limit {
                    if is_cancelled() {
                        aborted = true;
                        break;
                    }
                    let feat = &eval_features[i];
                    if blocked_features.contains(&feat.id) {
                        if !directly_diagnosed_blocked.contains(&feat.id) {
                            st.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::InvalidParameter,
                                format!(
                                    "Feature '{}' (#{}) blockiert wegen vorgelagerter ungültiger Parameterbindung oder Zyklus (Geometrie veraltet).",
                                    feat.name, feat.id
                                ),
                            ));
                        }
                        timings.push(FeatureTiming {
                            feature_id: feat.id,
                            name: feat.name.clone(),
                            icon: feat.icon().to_string(),
                            elapsed_ms: 0.0,
                            from_cache: false,
                            face_count: st.last_face_count,
                            edge_count: st.last_edge_count,
                        });
                        snapshot_ok = false;
                        eval_count += 1;
                        continue;
                    }

                    let prev_gen = st.solid_generation;
                    let prev_had_solid = st.current_solid.is_some();
                    st.tnp_advanced_inline = false;
                    let ft0 = Instant::now();
                    let mut target = crate::eval::SelectiveCacheTarget::Direct(c);
                    let selective_hit = st.apply_feature_with_selective_cache(
                        feat,
                        dag_branch_hashes.get(&feat.id).copied(),
                        &mut target,
                    );
                    let felapsed = ft0.elapsed().as_secs_f64() * 1000.0;
                    eval_count += 1;
                    if is_cancelled() {
                        aborted = true;
                        break;
                    }
                    if selective_hit {
                        selective_hits += 1;
                    }
                    if st.solid_generation != prev_gen {
                        if let Some(ch) = chain_hashes[i] {
                            st.last_solid_chain_hash = ch;
                        }
                        if !st.tnp_advanced_inline {
                            st.advance_tnp_after_feature(feat.id, prev_had_solid);
                        }
                        st.refresh_topology_counts();
                        if let Some(ref mut q) = st.last_operation_quality {
                            let tnp_ok = st
                                .tnp_registry
                                .verify_completeness(st.last_face_count, None);
                            q.set_tnp_complete(tnp_ok);
                        }
                    }
                    timings.push(FeatureTiming {
                        feature_id: feat.id,
                        name: feat.name.clone(),
                        icon: feat.icon().to_string(),
                        elapsed_ms: felapsed,
                        from_cache: selective_hit,
                        face_count: st.last_face_count,
                        edge_count: st.last_edge_count,
                    });
                    if let Some(ch) = chain_hashes[i] {
                        if snapshot_ok && !geometry_stale && i < MAX_CACHE_ENTRIES {
                            if i < c.chain_hashes.len() {
                                c.chain_hashes[i] = ch;
                                if c.entries[i].is_none() {
                                    if let Ok(cloned) = st.try_clone() {
                                        let est_b = cloned.estimated_memory_bytes();
                                        c.entries[i] = Some(CacheEntry {
                                            state: cloned,
                                            estimated_bytes: est_b,
                                        });
                                    }
                                }
                            } else if i == c.chain_hashes.len() {
                                match st.try_clone() {
                                    Ok(cloned) => {
                                        let est_b = cloned.estimated_memory_bytes();
                                        c.chain_hashes.push(ch);
                                        c.entries.push(Some(CacheEntry {
                                            state: cloned,
                                            estimated_bytes: est_b,
                                        }));
                                    }
                                    Err(_) => {
                                        c.clear();
                                        snapshot_ok = false;
                                    }
                                }
                            }
                            c.enforce_memory_budget();
                        }
                    } else {
                        snapshot_ok = false;
                    }
                }
                let fin_ch = if !aborted && limit > 0 && !geometry_stale {
                    chain_hashes[limit - 1]
                } else {
                    None
                };
                (
                    st,
                    timings,
                    start,
                    eval_count,
                    selective_hits,
                    fin_ch,
                    aborted,
                )
            }
        } else {
            let mut st = EvalState::new(
                self.tnp_face_refs.clone(),
                self.tnp_edge_refs.clone(),
                self.pattern_threads.clone(),
            );
            let mut timings = Vec::with_capacity(limit);
            let mut eval_count = 0usize;
            let mut aborted = false;
            for feat in &eval_features[..limit] {
                if is_cancelled() {
                    aborted = true;
                    break;
                }
                if blocked_features.contains(&feat.id) {
                    if !directly_diagnosed_blocked.contains(&feat.id) {
                        st.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            format!(
                                "Feature '{}' (#{}) blockiert wegen vorgelagerter ungültiger Parameterbindung oder Zyklus (Geometrie veraltet).",
                                feat.name, feat.id
                            ),
                        ));
                    }
                    timings.push(FeatureTiming {
                        feature_id: feat.id,
                        name: feat.name.clone(),
                        icon: feat.icon().to_string(),
                        elapsed_ms: 0.0,
                        from_cache: false,
                        face_count: st.last_face_count,
                        edge_count: st.last_edge_count,
                    });
                    continue;
                }
                let prev_gen = st.solid_generation;
                let prev_had_solid = st.current_solid.is_some();
                st.tnp_advanced_inline = false;
                let ft0 = Instant::now();
                st.apply_feature(feat);
                let felapsed = ft0.elapsed().as_secs_f64() * 1000.0;
                eval_count += 1;
                if is_cancelled() {
                    aborted = true;
                    break;
                }
                if st.solid_generation != prev_gen {
                    if !st.tnp_advanced_inline {
                        st.advance_tnp_after_feature(feat.id, prev_had_solid);
                    }
                    st.refresh_topology_counts();
                    if let Some(ref mut q) = st.last_operation_quality {
                        let tnp_ok = st
                            .tnp_registry
                            .verify_completeness(st.last_face_count, None);
                        q.set_tnp_complete(tnp_ok);
                    }
                }
                timings.push(FeatureTiming {
                    feature_id: feat.id,
                    name: feat.name.clone(),
                    icon: feat.icon().to_string(),
                    elapsed_ms: felapsed,
                    from_cache: false,
                    face_count: st.last_face_count,
                    edge_count: st.last_edge_count,
                });
            }
            (st, timings, 0, eval_count, 0, None, aborted)
        };

        if !cancelled && is_cancelled() {
            cancelled = true;
        }

        if cancelled {
            return RebuildOutput {
                solid: None,
                mesh: RenderMesh::default(),
                mesh_arc: None,
                mass_props: MassProperties::default(),
                mass_grams: 0.0,
                diagnostics: state.diagnostics,
                sketch_reports: state.sketch_reports,
                reference_geometry: Vec::new(),
                resolved_planes: Vec::new(),
                resolved_parameters,
                dag,
                detected_threads: Vec::new(),
                detected_knurls: Vec::new(),
                feature_timings,
                geometry_audit: None,
                last_operation_quality: None,
                last_heal_report: None,
                step_import_reports: state.step_import_reports,
                surface_continuity_reports: state.surface_continuity_reports,
                tnp_registry: state.tnp_registry,
                elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
                reused_features,
                evaluated_features,
                selective_cache_hits,
                blocked_feature_ids,
                geometry_stale,
                cancelled: true,
            };
        }

        if !pre_diagnostics.is_empty() {
            pre_diagnostics.extend(state.diagnostics);
            state.diagnostics = pre_diagnostics;
        }

        // Stamp cryptographic & TNP provenance onto every structured GeometryFailureReport so
        // stale one-click repairs against a later document revision are rejected deterministically.
        if state
            .diagnostics
            .iter()
            .any(|d| d.failure_report.as_ref().is_some_and(|r| r.fit.is_some()))
        {
            let doc_hash = crate::evidence::ContentHash::from_json(self);
            for diag in &mut state.diagnostics {
                if let Some(ref mut rep) = diag.failure_report {
                    if let Some(fit) = rep.fit {
                        rep.provenance =
                            self.build_repair_provenance(diag.feature_id, fit.measure, &doc_hash);
                    }
                }
            }
        }

        let deflection_bits = linear_deflection.to_bits();
        let has_errors = state
            .diagnostics
            .iter()
            .any(|d| d.severity == crate::eval::Severity::Error);
        // Cache 2.0 final-artifact fast path (never serves stale geometry as clean cached artifact!).
        let cached_hit = if geometry_stale {
            if let Some(c) = cache.as_deref_mut() {
                c.final_artifacts = None;
            }
            None
        } else if let Some(c) = cache.as_deref_mut() {
            c.final_artifacts.as_mut().and_then(|fa| {
                let is_exact_chain_hit =
                    evaluated_features == 0 && Some(fa.chain_hash) == final_chain_hash;
                let is_solid_gen_hit = state.current_solid.is_some()
                    && state.solid_generation > 0
                    && state.last_solid_chain_hash != 0
                    && fa.solid_generation == state.solid_generation
                    && fa.solid_chain_hash == state.last_solid_chain_hash;
                if fa.deflection_bits == deflection_bits && (is_exact_chain_hit || is_solid_gen_hit)
                {
                    if is_solid_gen_hit && !has_errors {
                        if let Some(fin_ch) = final_chain_hash {
                            fa.chain_hash = fin_ch;
                        }
                    }
                    Some((
                        std::sync::Arc::clone(&fa.mesh),
                        fa.mass_props,
                        fa.geometry_audit.clone(),
                    ))
                } else {
                    None
                }
            })
        } else {
            None
        };

        let (mut mesh_arc_opt, mut mesh, mass_props, geometry_audit) =
            if let Some((m_arc, mp, ga)) = cached_hit {
                let m_owned = if materialize_owned_mesh {
                    (*m_arc).clone()
                } else {
                    RenderMesh::default()
                };
                (Some(m_arc), m_owned, mp, ga)
            } else if let Some(ref solid) = state.current_solid {
                let m_raw = solid.tessellate(linear_deflection, 0.25);
                if is_cancelled() {
                    return RebuildOutput {
                        solid: None,
                        mesh: RenderMesh::default(),
                        mesh_arc: None,
                        mass_props: MassProperties::default(),
                        mass_grams: 0.0,
                        diagnostics: state.diagnostics,
                        sketch_reports: state.sketch_reports,
                        reference_geometry: Vec::new(),
                        resolved_planes: Vec::new(),
                        resolved_parameters,
                        dag,
                        detected_threads: Vec::new(),
                        detected_knurls: Vec::new(),
                        feature_timings,
                        geometry_audit: None,
                        last_operation_quality: None,
                        last_heal_report: None,
                        step_import_reports: state.step_import_reports,
                        surface_continuity_reports: state.surface_continuity_reports,
                        tnp_registry: state.tnp_registry,
                        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
                        reused_features,
                        evaluated_features,
                        selective_cache_hits,
                        blocked_feature_ids,
                        geometry_stale,
                        cancelled: true,
                    };
                }
                let mp = solid.mass_properties();
                let ga = Some(solid.validate_geometry_report());
                let m_arc = std::sync::Arc::new(m_raw);
                let m_owned = if materialize_owned_mesh {
                    (*m_arc).clone()
                } else {
                    RenderMesh::default()
                };
                if let (Some(c), Some(fin_ch)) = (cache.as_deref_mut(), final_chain_hash) {
                    if !has_errors {
                        let est_b = crate::eval::estimate_mesh_bytes(&m_arc);
                        c.final_artifacts = Some(crate::eval::CachedFinalArtifacts {
                            chain_hash: fin_ch,
                            solid_chain_hash: state.last_solid_chain_hash,
                            solid_generation: state.solid_generation,
                            deflection_bits,
                            mesh: std::sync::Arc::clone(&m_arc),
                            mass_props: mp,
                            geometry_audit: ga.clone(),
                            estimated_bytes: est_b,
                        });
                        c.enforce_memory_budget();
                    } else {
                        c.final_artifacts = None;
                    }
                }
                (Some(m_arc), m_owned, mp, ga)
            } else {
                if let Some(c) = cache.as_deref_mut() {
                    c.final_artifacts = None;
                }
                (None, RenderMesh::default(), MassProperties::default(), None)
            };

        if let (Some(ref solid), Some(ref m_arc)) = (&state.current_solid, &mesh_arc_opt) {
            if !m_arc.faces.is_empty()
                && state.tnp_registry.face_fingerprints.len() != m_arc.faces.len()
            {
                state
                    .tnp_registry
                    .populate_fingerprints_from_mesh(m_arc, solid);
            }
        }

        let last_operation_quality = state.last_operation_quality.or_else(|| {
            let tnp_ok = state
                .tnp_registry
                .verify_completeness(mass_props.num_faces as usize, mesh_arc_opt.as_deref());
            geometry_audit.as_ref().map(|audit| {
                hainbuch_kernel::OperationQualityReport::from_audit("Rebuild", audit, 0.0, tnp_ok)
            })
        });

        if mass_props.num_solids > 1 {
            if let Some(fid) = state.last_evaluated_id {
                state.diagnostics.push(FeatureDiagnostic::warning(
                    fid,
                    DiagCode::MultipleSolids,
                    format!(
                        "Bauteil besteht aus {} getrennten Volumenkörpern",
                        mass_props.num_solids
                    ),
                ));
            }
        }

        // 1 cm³ = 1000 mm³
        let link_audit = self.audit_linked_cad_sources_from_parts(Some((
            state.current_solid.is_some(),
            mass_props,
            &state.step_import_reports,
        )));
        let mass_grams = if self.has_verified_material() && link_audit.effective_material_verified {
            (mass_props.volume_mm3 / 1000.0) * self.material.density_g_cm3()
        } else {
            0.0
        };

        for up in &mut state.resolved_user_planes {
            if let Some(fid) = up.feature_id {
                if let Some(f) = self.features.iter().find(|n| n.id == fid) {
                    up.name = f.name.clone();
                }
            }
        }
        for rg in &mut state.ref_geometry {
            let (rg_id, rg_name) = match rg {
                crate::eval::RefGeometry::Plane { id, name, .. }
                | crate::eval::RefGeometry::Axis { id, name, .. }
                | crate::eval::RefGeometry::Point { id, name, .. } => (*id, name),
            };
            if let Some(f) = self.features.iter().find(|n| n.id == rg_id) {
                *rg_name = f.name.clone();
            }
        }

        let mut resolved_planes = Vec::with_capacity(6 + state.resolved_user_planes.len());
        for bp in BasePlane::ALL_SIX {
            resolved_planes.push(ResolvedRefPlane {
                feature_id: None,
                base_plane: Some(bp),
                name: bp.label().to_string(),
                frame: bp.frame(),
                visible: self.standard_plane_visibility[bp.index()],
                color: bp.color(),
                is_standard: true,
            });
        }
        resolved_planes.extend(state.resolved_user_planes);

        let detected_knurls = state.detected_knurls;

        // Persist clean, error-free builds of eligible multi-feature parts into the content-addressed
        // SHA-256 `PartRebuild` disk cache, and canonicalize the returned `(solid, mesh)` from the
        // written `.pbrep` via live authoritative tessellation so cold and warm builds share
        // bit-exact `canonical_brep_sha256()` AND unforgeable in-process `TessellationProvenance`.
        if !cancelled && !has_errors && part_disk_cache_eligible {
            // Only persist synchronously on cold full builds (`reused_features == 0`) so interactive
            // incremental warm-cache edits never incur OCCT export/import + disk I/O latency.
            let should_persist = standalone_part_cache_key.is_some()
                || (reused_features == 0 && evaluated_features > 0);
            if should_persist {
                let mut reimported_canon: Option<(BrepSolid, RenderMesh)> = None;
                if let (Some(ref solid), Some(ref m_arc)) = (&state.current_solid, &mesh_arc_opt) {
                    let key_opt = standalone_part_cache_key.or_else(|| {
                        compute_part_rebuild_cache_key_from_eval(
                            self,
                            &eval_features[..limit],
                            &resolved_parameters,
                            linear_deflection,
                        )
                    });
                    if let Some(ref key) = key_opt {
                        let user_planes: Vec<ResolvedRefPlane> = resolved_planes
                            .iter()
                            .filter(|p| !p.is_standard)
                            .cloned()
                            .collect();
                        let payload = crate::disk_cache::PartRebuildCachePayload {
                            solid,
                            mesh: m_arc.as_ref(),
                            mass_props,
                            resolved_parameters: &resolved_parameters,
                            explicit_threads: &state.explicit_threads,
                            detected_knurls: &detected_knurls,
                            tnp_registry: &state.tnp_registry,
                            ref_planes: &user_planes,
                            reference_geometry: &state.ref_geometry,
                            diagnostics: &state.diagnostics,
                            sketch_reports: &state.sketch_reports,
                            feature_timings: &feature_timings,
                            geometry_audit: geometry_audit.as_ref(),
                            last_operation_quality: last_operation_quality.as_ref(),
                            last_heal_report: state.last_heal_report.as_ref(),
                            step_import_reports: &state.step_import_reports,
                            surface_continuity_reports: &state.surface_continuity_reports,
                            last_face_count: state.last_face_count,
                            last_edge_count: state.last_edge_count,
                        };
                        let cache_dir = crate::disk_cache::default_part_rebuild_cache_dir();
                        if crate::disk_cache::store_cached_part_rebuild(
                            &cache_dir,
                            key,
                            linear_deflection,
                            &payload,
                        )
                        .is_ok()
                        {
                            let (brep_path, _, _) =
                                crate::disk_cache::part_rebuild_cache_file_paths(&cache_dir, key);
                            if let Ok(canon) = BrepSolid::import_brep(&brep_path) {
                                let canon_mesh =
                                    match canon.tessellate_authoritative(linear_deflection, 0.25) {
                                        Ok(auth) => auth.into_parts().0,
                                        Err(_) => canon.tessellate(linear_deflection, 0.25),
                                    };
                                if !canon_mesh.positions.is_empty()
                                    && !canon_mesh.indices.is_empty()
                                    && canon
                                        .lookup_authoritative_tessellation_provenance(&canon_mesh)
                                        .is_some()
                                {
                                    reimported_canon = Some((canon, canon_mesh));
                                }
                            }
                        }
                    }
                }
                if let Some((canon, canon_mesh)) = reimported_canon {
                    let canon_arc = std::sync::Arc::new(canon_mesh);
                    if materialize_owned_mesh {
                        mesh = (*canon_arc).clone();
                    }
                    mesh_arc_opt = Some(std::sync::Arc::clone(&canon_arc));
                    if let Some(c) = cache {
                        if let Some(Some(term)) =
                            limit.checked_sub(1).and_then(|idx| c.entries.get_mut(idx))
                        {
                            if let Ok(dup) = canon.deep_copy() {
                                term.state.current_solid = Some(dup);
                            }
                        }
                        if let Some(ref mut fa) = c.final_artifacts {
                            fa.mesh = std::sync::Arc::clone(&canon_arc);
                            fa.estimated_bytes = crate::eval::estimate_mesh_bytes(&canon_arc);
                        }
                    }
                    state.current_solid = Some(canon);
                }
            }
        }

        let detected_threads = recognize_threads_from_mesh(
            mesh_arc_opt.as_deref().unwrap_or(&mesh),
            &state.explicit_threads,
        );

        RebuildOutput {
            solid: state.current_solid,
            mesh,
            mesh_arc: mesh_arc_opt,
            mass_props,
            mass_grams,
            diagnostics: state.diagnostics,
            sketch_reports: state.sketch_reports,
            reference_geometry: state.ref_geometry,
            resolved_planes,
            resolved_parameters,
            dag,
            detected_threads,
            detected_knurls,
            feature_timings,
            geometry_audit,
            last_operation_quality,
            last_heal_report: state.last_heal_report,
            step_import_reports: state.step_import_reports,
            surface_continuity_reports: state.surface_continuity_reports,
            tnp_registry: state.tnp_registry,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            reused_features,
            evaluated_features,
            selective_cache_hits,
            blocked_feature_ids,
            geometry_stale,
            cancelled: false,
        }
    }

    fn rebuild_staged_impl(
        &self,
        base_cache: &RebuildCache,
        linear_deflection: f64,
        materialize_owned_mesh: bool,
        cancel: Option<&crate::job::CancellationToken>,
    ) -> (RebuildOutput, crate::eval::StagedCacheCommit) {
        let t0 = Instant::now();
        let _occt_cancel_guard =
            cancel.map(|tok| hainbuch_kernel::ScopedOcctCancelGuard::bind(tok.kernel_flag()));
        let is_cancelled = || cancel.is_some_and(crate::job::CancellationToken::is_cancelled);

        let dag = DependencyGraph::build_with_tnp(
            &self.features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        );
        let PreparedEvalPlan {
            resolved_parameters,
            eval_features,
            mut pre_diagnostics,
            blocked_features,
            geometry_stale,
        } = self.prepare_eval_features(&dag);
        let directly_diagnosed_blocked: HashSet<FeatureId> = pre_diagnostics
            .iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .map(|d| d.feature_id)
            .collect();
        let mut blocked_feature_ids: Vec<FeatureId> = blocked_features.iter().copied().collect();
        blocked_feature_ids.sort_unstable();

        let limit = self
            .rollback_count
            .unwrap_or(eval_features.len())
            .min(eval_features.len());
        let has_pre_errors = pre_diagnostics.iter().any(FeatureDiagnostic::is_error);
        let dag_branch_hashes = compute_dag_branch_hashes(
            &eval_features[..limit],
            &blocked_features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
            &self.pattern_threads,
        );

        let mut staged = crate::eval::StagedCacheCommit {
            clear_first: false,
            truncate_prefix: base_cache.chain_hashes.len(),
            replace_entries: Vec::new(),
            append_entries: Vec::new(),
            selective_overlay: RebuildCache::default(),
            update_final_artifacts: false,
            final_artifacts: None,
        };

        let make_cancelled =
            |st: EvalState,
             timings: Vec<FeatureTiming>,
             reused: usize,
             evaluated: usize,
             sel_hits: usize,
             res_params: HashMap<String, f64>,
             dep_graph: DependencyGraph,
             blocked_ids: Vec<FeatureId>,
             stale: bool,
             staged_commit: crate::eval::StagedCacheCommit| {
                (
                    RebuildOutput {
                        solid: None,
                        mesh: RenderMesh::default(),
                        mesh_arc: None,
                        mass_props: MassProperties::default(),
                        mass_grams: 0.0,
                        diagnostics: st.diagnostics,
                        sketch_reports: st.sketch_reports,
                        reference_geometry: Vec::new(),
                        resolved_planes: Vec::new(),
                        resolved_parameters: res_params,
                        dag: dep_graph,
                        detected_threads: Vec::new(),
                        detected_knurls: Vec::new(),
                        feature_timings: timings,
                        geometry_audit: None,
                        last_operation_quality: None,
                        last_heal_report: None,
                        step_import_reports: st.step_import_reports,
                        surface_continuity_reports: st.surface_continuity_reports,
                        tnp_registry: st.tnp_registry,
                        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
                        reused_features: reused,
                        evaluated_features: evaluated,
                        selective_cache_hits: sel_hits,
                        blocked_feature_ids: blocked_ids,
                        geometry_stale: stale,
                        cancelled: true,
                    },
                    staged_commit,
                )
            };

        if is_cancelled() {
            return make_cancelled(
                EvalState::new(
                    self.tnp_face_refs.clone(),
                    self.tnp_edge_refs.clone(),
                    self.pattern_threads.clone(),
                ),
                Vec::new(),
                0,
                0,
                0,
                resolved_parameters,
                dag,
                blocked_feature_ids,
                geometry_stale,
                staged,
            );
        }

        let mut chain_hashes: Vec<Option<u64>> = Vec::with_capacity(eval_features.len());
        let mut prev_hash: Option<u64> = Some(CACHE_FORMAT);
        for feat in &eval_features {
            let h = prev_hash.and_then(|ph| {
                compute_feature_chain_hash_live(
                    ph,
                    feat,
                    self.tnp_face_refs.get(&feat.id).map(Vec::as_slice),
                    self.tnp_edge_refs.get(&feat.id).map(Vec::as_slice),
                    self.pattern_threads.get(&feat.id),
                    blocked_features.contains(&feat.id),
                )
            });
            chain_hashes.push(h);
            prev_hash = h;
        }

        let mut k = 0usize;
        while k < base_cache.chain_hashes.len()
            && k < chain_hashes.len()
            && chain_hashes[k] == Some(base_cache.chain_hashes[k])
        {
            k += 1;
        }

        // Cold staged/cancellable open fast path for complex multi-feature parts (e.g. Desktop GUI
        // async `file_loader` opening `futterkoerper`): always checked AFTER pre-cancel guard above
        // and re-checked immediately after disk load so cancellation never commits stale cache state!
        let part_disk_cache_eligible = !geometry_stale
            && !has_pre_errors
            && limit > 0
            && !crate::disk_cache::is_disk_cache_disabled()
            && is_eligible_for_part_disk_cache(&eval_features[..limit]);
        if k == 0 && base_cache.chain_hashes.is_empty() && part_disk_cache_eligible {
            if let Some(key) = compute_part_rebuild_cache_key_from_eval(
                self,
                &eval_features[..limit],
                &resolved_parameters,
                linear_deflection,
            ) {
                let cache_dir = crate::disk_cache::default_part_rebuild_cache_dir();
                if let Some(hit) =
                    crate::disk_cache::load_cached_part_rebuild(&cache_dir, &key, linear_deflection)
                {
                    if is_cancelled() {
                        return make_cancelled(
                            EvalState::new(
                                self.tnp_face_refs.clone(),
                                self.tnp_edge_refs.clone(),
                                self.pattern_threads.clone(),
                            ),
                            Vec::new(),
                            0,
                            0,
                            0,
                            resolved_parameters,
                            dag,
                            blocked_feature_ids,
                            geometry_stale,
                            staged,
                        );
                    }
                    return self.build_staged_output_from_disk_cache_hit(
                        hit,
                        staged,
                        &chain_hashes[..limit],
                        linear_deflection,
                        resolved_parameters,
                        dag,
                        limit,
                        materialize_owned_mesh,
                        t0,
                    );
                }
            }
        }

        staged.truncate_prefix = k;

        let max_resume = k.min(limit);
        let mut start = 0usize;
        let mut state = EvalState::new(
            self.tnp_face_refs.clone(),
            self.tnp_edge_refs.clone(),
            self.pattern_threads.clone(),
        );
        let mut virtual_len = k;
        if max_resume > 0 {
            if let Some(snap_idx) = base_cache.entries[..max_resume]
                .iter()
                .rposition(|e| e.is_some())
            {
                if let Some(ref entry) = base_cache.entries[snap_idx] {
                    match entry.state.try_clone() {
                        Ok(mut cloned) => {
                            cloned.tnp_face_refs = self.tnp_face_refs.clone();
                            cloned.tnp_edge_refs = self.tnp_edge_refs.clone();
                            cloned.pattern_threads = self.pattern_threads.clone();
                            start = snap_idx + 1;
                            state = cloned;
                        }
                        Err(_) => {
                            staged.clear_first = true;
                            staged.truncate_prefix = 0;
                            virtual_len = 0;
                        }
                    }
                }
            }
        }

        let mut feature_timings = Vec::with_capacity(limit);
        for (i, feat) in eval_features.iter().enumerate().take(start) {
            let (fc, ec) = base_cache
                .entries
                .get(i)
                .and_then(|e| e.as_ref())
                .map(|ce| (ce.state.last_face_count, ce.state.last_edge_count))
                .unwrap_or((state.last_face_count, state.last_edge_count));
            feature_timings.push(FeatureTiming {
                feature_id: feat.id,
                name: feat.name.clone(),
                icon: feat.icon().to_string(),
                elapsed_ms: 0.0,
                from_cache: true,
                face_count: fc,
                edge_count: ec,
            });
        }

        let mut snapshot_ok = true;
        let mut selective_cache_hits = 0usize;
        let mut evaluated_features = 0usize;
        for i in start..limit {
            if is_cancelled() {
                return make_cancelled(
                    state,
                    feature_timings,
                    start,
                    evaluated_features,
                    selective_cache_hits,
                    resolved_parameters,
                    dag,
                    blocked_feature_ids,
                    geometry_stale,
                    staged,
                );
            }
            let feat = &eval_features[i];
            if blocked_features.contains(&feat.id) {
                if !directly_diagnosed_blocked.contains(&feat.id) {
                    state.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        format!(
                            "Feature '{}' (#{}) blockiert wegen vorgelagerter ungültiger Parameterbindung oder Zyklus (Geometrie veraltet).",
                            feat.name, feat.id
                        ),
                    ));
                }
                feature_timings.push(FeatureTiming {
                    feature_id: feat.id,
                    name: feat.name.clone(),
                    icon: feat.icon().to_string(),
                    elapsed_ms: 0.0,
                    from_cache: false,
                    face_count: state.last_face_count,
                    edge_count: state.last_edge_count,
                });
                snapshot_ok = false;
                evaluated_features += 1;
                continue;
            }

            let prev_gen = state.solid_generation;
            let prev_had_solid = state.current_solid.is_some();
            state.tnp_advanced_inline = false;
            let ft0 = Instant::now();
            let mut target = crate::eval::SelectiveCacheTarget::Staged {
                base: base_cache,
                overlay: &mut staged.selective_overlay,
            };
            let selective_hit = state.apply_feature_with_selective_cache(
                feat,
                dag_branch_hashes.get(&feat.id).copied(),
                &mut target,
            );
            let felapsed = ft0.elapsed().as_secs_f64() * 1000.0;
            evaluated_features += 1;
            if is_cancelled() {
                return make_cancelled(
                    state,
                    feature_timings,
                    start,
                    evaluated_features,
                    selective_cache_hits,
                    resolved_parameters,
                    dag,
                    blocked_feature_ids,
                    geometry_stale,
                    staged,
                );
            }
            if selective_hit {
                selective_cache_hits += 1;
            }
            if state.solid_generation != prev_gen {
                if let Some(ch) = chain_hashes[i] {
                    state.last_solid_chain_hash = ch;
                }
                if !state.tnp_advanced_inline {
                    state.advance_tnp_after_feature(feat.id, prev_had_solid);
                }
                state.refresh_topology_counts();
                if let Some(ref mut q) = state.last_operation_quality {
                    let tnp_ok = state
                        .tnp_registry
                        .verify_completeness(state.last_face_count, None);
                    q.set_tnp_complete(tnp_ok);
                }
            }
            feature_timings.push(FeatureTiming {
                feature_id: feat.id,
                name: feat.name.clone(),
                icon: feat.icon().to_string(),
                elapsed_ms: felapsed,
                from_cache: selective_hit,
                face_count: state.last_face_count,
                edge_count: state.last_edge_count,
            });
            if let Some(ch) = chain_hashes[i] {
                if snapshot_ok && !geometry_stale && i < MAX_CACHE_ENTRIES {
                    if !staged.clear_first && i < staged.truncate_prefix {
                        if base_cache.entries.get(i).is_none_or(Option::is_none) {
                            if let Ok(cloned) = state.try_clone() {
                                let est_b = cloned.estimated_memory_bytes();
                                staged.replace_entries.push((
                                    i,
                                    ch,
                                    CacheEntry {
                                        state: cloned,
                                        estimated_bytes: est_b,
                                    },
                                ));
                            }
                        }
                    } else if i == virtual_len {
                        match state.try_clone() {
                            Ok(cloned) => {
                                let est_b = cloned.estimated_memory_bytes();
                                staged.append_entries.push((
                                    ch,
                                    Some(CacheEntry {
                                        state: cloned,
                                        estimated_bytes: est_b,
                                    }),
                                ));
                                virtual_len += 1;
                            }
                            Err(_) => {
                                snapshot_ok = false;
                            }
                        }
                    }
                }
            } else {
                snapshot_ok = false;
            }
        }

        let final_chain_hash = if limit > 0 && !geometry_stale {
            chain_hashes[limit - 1]
        } else {
            None
        };

        if is_cancelled() {
            return make_cancelled(
                state,
                feature_timings,
                start,
                evaluated_features,
                selective_cache_hits,
                resolved_parameters,
                dag,
                blocked_feature_ids,
                geometry_stale,
                staged,
            );
        }

        if !pre_diagnostics.is_empty() {
            pre_diagnostics.extend(state.diagnostics);
            state.diagnostics = pre_diagnostics;
        }

        if state
            .diagnostics
            .iter()
            .any(|d| d.failure_report.as_ref().is_some_and(|r| r.fit.is_some()))
        {
            let doc_hash = crate::evidence::ContentHash::from_json(self);
            for diag in &mut state.diagnostics {
                if let Some(ref mut rep) = diag.failure_report {
                    if let Some(fit) = rep.fit {
                        rep.provenance =
                            self.build_repair_provenance(diag.feature_id, fit.measure, &doc_hash);
                    }
                }
            }
        }

        let deflection_bits = linear_deflection.to_bits();
        let has_errors = state
            .diagnostics
            .iter()
            .any(|d| d.severity == crate::eval::Severity::Error);
        let cached_hit = if geometry_stale {
            staged.update_final_artifacts = true;
            staged.final_artifacts = None;
            None
        } else {
            base_cache.final_artifacts.as_ref().and_then(|fa| {
                let is_exact_chain_hit =
                    evaluated_features == 0 && Some(fa.chain_hash) == final_chain_hash;
                let is_solid_gen_hit = state.current_solid.is_some()
                    && state.solid_generation > 0
                    && state.last_solid_chain_hash != 0
                    && fa.solid_generation == state.solid_generation
                    && fa.solid_chain_hash == state.last_solid_chain_hash;
                if fa.deflection_bits == deflection_bits && (is_exact_chain_hit || is_solid_gen_hit)
                {
                    if is_solid_gen_hit && !has_errors {
                        if let Some(fin_ch) = final_chain_hash {
                            if fa.chain_hash != fin_ch {
                                staged.update_final_artifacts = true;
                                staged.final_artifacts = Some(crate::eval::CachedFinalArtifacts {
                                    chain_hash: fin_ch,
                                    solid_chain_hash: fa.solid_chain_hash,
                                    solid_generation: fa.solid_generation,
                                    deflection_bits: fa.deflection_bits,
                                    mesh: std::sync::Arc::clone(&fa.mesh),
                                    mass_props: fa.mass_props,
                                    geometry_audit: fa.geometry_audit.clone(),
                                    estimated_bytes: fa.estimated_bytes,
                                });
                            }
                        }
                    }
                    Some((
                        std::sync::Arc::clone(&fa.mesh),
                        fa.mass_props,
                        fa.geometry_audit.clone(),
                    ))
                } else {
                    None
                }
            })
        };

        let (mut mesh_arc_opt, mut mesh, mass_props, geometry_audit) =
            if let Some((m_arc, mp, ga)) = cached_hit {
                let m_owned = if materialize_owned_mesh {
                    (*m_arc).clone()
                } else {
                    RenderMesh::default()
                };
                (Some(m_arc), m_owned, mp, ga)
            } else if let Some(ref solid) = state.current_solid {
                let m_raw = solid.tessellate(linear_deflection, 0.25);
                if is_cancelled() {
                    return make_cancelled(
                        state,
                        feature_timings,
                        start,
                        evaluated_features,
                        selective_cache_hits,
                        resolved_parameters,
                        dag,
                        blocked_feature_ids,
                        geometry_stale,
                        staged,
                    );
                }
                let mp = solid.mass_properties();
                let ga = Some(solid.validate_geometry_report());
                if is_cancelled() {
                    return make_cancelled(
                        state,
                        feature_timings,
                        start,
                        evaluated_features,
                        selective_cache_hits,
                        resolved_parameters,
                        dag,
                        blocked_feature_ids,
                        geometry_stale,
                        staged,
                    );
                }
                let m_arc = std::sync::Arc::new(m_raw);
                let m_owned = if materialize_owned_mesh {
                    (*m_arc).clone()
                } else {
                    RenderMesh::default()
                };
                if let Some(fin_ch) = final_chain_hash {
                    if !has_errors {
                        let est_b = crate::eval::estimate_mesh_bytes(&m_arc);
                        staged.update_final_artifacts = true;
                        staged.final_artifacts = Some(crate::eval::CachedFinalArtifacts {
                            chain_hash: fin_ch,
                            solid_chain_hash: state.last_solid_chain_hash,
                            solid_generation: state.solid_generation,
                            deflection_bits,
                            mesh: std::sync::Arc::clone(&m_arc),
                            mass_props: mp,
                            geometry_audit: ga.clone(),
                            estimated_bytes: est_b,
                        });
                    } else {
                        staged.update_final_artifacts = true;
                        staged.final_artifacts = None;
                    }
                }
                (Some(m_arc), m_owned, mp, ga)
            } else {
                staged.update_final_artifacts = true;
                staged.final_artifacts = None;
                (None, RenderMesh::default(), MassProperties::default(), None)
            };

        if let (Some(ref solid), Some(ref m_arc)) = (&state.current_solid, &mesh_arc_opt) {
            if !m_arc.faces.is_empty()
                && state.tnp_registry.face_fingerprints.len() != m_arc.faces.len()
            {
                state
                    .tnp_registry
                    .populate_fingerprints_from_mesh(m_arc, solid);
            }
        }

        let last_operation_quality = state.last_operation_quality.or_else(|| {
            let tnp_ok = state
                .tnp_registry
                .verify_completeness(mass_props.num_faces as usize, mesh_arc_opt.as_deref());
            geometry_audit.as_ref().map(|audit| {
                hainbuch_kernel::OperationQualityReport::from_audit("Rebuild", audit, 0.0, tnp_ok)
            })
        });

        if mass_props.num_solids > 1 {
            if let Some(fid) = state.last_evaluated_id {
                state.diagnostics.push(FeatureDiagnostic::warning(
                    fid,
                    DiagCode::MultipleSolids,
                    format!(
                        "Bauteil besteht aus {} getrennten Volumenkörpern",
                        mass_props.num_solids
                    ),
                ));
            }
        }

        let link_audit = self.audit_linked_cad_sources_from_parts(Some((
            state.current_solid.is_some(),
            mass_props,
            &state.step_import_reports,
        )));
        let mass_grams = if self.has_verified_material() && link_audit.effective_material_verified {
            (mass_props.volume_mm3 / 1000.0) * self.material.density_g_cm3()
        } else {
            0.0
        };

        for up in &mut state.resolved_user_planes {
            if let Some(fid) = up.feature_id {
                if let Some(f) = self.features.iter().find(|n| n.id == fid) {
                    up.name = f.name.clone();
                }
            }
        }
        for rg in &mut state.ref_geometry {
            let (rg_id, rg_name) = match rg {
                crate::eval::RefGeometry::Plane { id, name, .. }
                | crate::eval::RefGeometry::Axis { id, name, .. }
                | crate::eval::RefGeometry::Point { id, name, .. } => (*id, name),
            };
            if let Some(f) = self.features.iter().find(|n| n.id == rg_id) {
                *rg_name = f.name.clone();
            }
        }

        let mut resolved_planes = Vec::with_capacity(6 + state.resolved_user_planes.len());
        for bp in BasePlane::ALL_SIX {
            resolved_planes.push(ResolvedRefPlane {
                feature_id: None,
                base_plane: Some(bp),
                name: bp.label().to_string(),
                frame: bp.frame(),
                visible: self.standard_plane_visibility[bp.index()],
                color: bp.color(),
                is_standard: true,
            });
        }
        resolved_planes.extend(state.resolved_user_planes);

        let detected_knurls = state.detected_knurls;

        if !is_cancelled()
            && !has_errors
            && start == 0
            && evaluated_features > 0
            && part_disk_cache_eligible
        {
            let mut reimported_canon: Option<(BrepSolid, RenderMesh)> = None;
            if let (Some(ref solid), Some(ref m_arc)) = (&state.current_solid, &mesh_arc_opt) {
                if let Some(key) = compute_part_rebuild_cache_key_from_eval(
                    self,
                    &eval_features[..limit],
                    &resolved_parameters,
                    linear_deflection,
                ) {
                    let user_planes: Vec<ResolvedRefPlane> = resolved_planes
                        .iter()
                        .filter(|p| !p.is_standard)
                        .cloned()
                        .collect();
                    let payload = crate::disk_cache::PartRebuildCachePayload {
                        solid,
                        mesh: m_arc.as_ref(),
                        mass_props,
                        resolved_parameters: &resolved_parameters,
                        explicit_threads: &state.explicit_threads,
                        detected_knurls: &detected_knurls,
                        tnp_registry: &state.tnp_registry,
                        ref_planes: &user_planes,
                        reference_geometry: &state.ref_geometry,
                        diagnostics: &state.diagnostics,
                        sketch_reports: &state.sketch_reports,
                        feature_timings: &feature_timings,
                        geometry_audit: geometry_audit.as_ref(),
                        last_operation_quality: last_operation_quality.as_ref(),
                        last_heal_report: state.last_heal_report.as_ref(),
                        step_import_reports: &state.step_import_reports,
                        surface_continuity_reports: &state.surface_continuity_reports,
                        last_face_count: state.last_face_count,
                        last_edge_count: state.last_edge_count,
                    };
                    let cache_dir = crate::disk_cache::default_part_rebuild_cache_dir();
                    if crate::disk_cache::store_cached_part_rebuild(
                        &cache_dir,
                        &key,
                        linear_deflection,
                        &payload,
                    )
                    .is_ok()
                    {
                        let (brep_path, _, _) =
                            crate::disk_cache::part_rebuild_cache_file_paths(&cache_dir, &key);
                        if let Ok(canon) = BrepSolid::import_brep(&brep_path) {
                            let canon_mesh =
                                match canon.tessellate_authoritative(linear_deflection, 0.25) {
                                    Ok(auth) => auth.into_parts().0,
                                    Err(_) => canon.tessellate(linear_deflection, 0.25),
                                };
                            if !canon_mesh.positions.is_empty()
                                && !canon_mesh.indices.is_empty()
                                && canon
                                    .lookup_authoritative_tessellation_provenance(&canon_mesh)
                                    .is_some()
                            {
                                reimported_canon = Some((canon, canon_mesh));
                            }
                        }
                    }
                }
            }
            if let Some((canon, canon_mesh)) = reimported_canon {
                let canon_arc = std::sync::Arc::new(canon_mesh);
                if materialize_owned_mesh {
                    mesh = (*canon_arc).clone();
                }
                mesh_arc_opt = Some(std::sync::Arc::clone(&canon_arc));
                if let Some((_, Some(term))) = staged.append_entries.last_mut() {
                    if let Ok(dup) = canon.deep_copy() {
                        term.state.current_solid = Some(dup);
                    }
                }
                if let Some(ref mut fa) = staged.final_artifacts {
                    fa.mesh = std::sync::Arc::clone(&canon_arc);
                    fa.estimated_bytes = crate::eval::estimate_mesh_bytes(&canon_arc);
                }
                state.current_solid = Some(canon);
            }
        }

        let detected_threads = recognize_threads_from_mesh(
            mesh_arc_opt.as_deref().unwrap_or(&mesh),
            &state.explicit_threads,
        );

        (
            RebuildOutput {
                solid: state.current_solid,
                mesh,
                mesh_arc: mesh_arc_opt,
                mass_props,
                mass_grams,
                diagnostics: state.diagnostics,
                sketch_reports: state.sketch_reports,
                reference_geometry: state.ref_geometry,
                resolved_planes,
                resolved_parameters,
                dag,
                detected_threads,
                detected_knurls,
                feature_timings,
                geometry_audit,
                last_operation_quality,
                last_heal_report: state.last_heal_report,
                step_import_reports: state.step_import_reports,
                surface_continuity_reports: state.surface_continuity_reports,
                tnp_registry: state.tnp_registry,
                elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
                reused_features: start,
                evaluated_features,
                selective_cache_hits,
                blocked_feature_ids,
                geometry_stale,
                cancelled: false,
            },
            staged,
        )
    }

    fn build_output_from_disk_cache_hit(
        &self,
        mut hit: crate::disk_cache::CachedPartRebuildEntry,
        resolved_parameters: HashMap<String, f64>,
        dag: DependencyGraph,
        limit: usize,
        materialize_owned_mesh: bool,
        t0: Instant,
    ) -> RebuildOutput {
        let mass_props = hit.mass_props;
        let link_audit = self.audit_linked_cad_sources_from_parts(Some((
            true,
            mass_props,
            &hit.step_import_reports,
        )));
        let mass_grams = if self.has_verified_material() && link_audit.effective_material_verified {
            (mass_props.volume_mm3 / 1000.0) * self.material.density_g_cm3()
        } else {
            0.0
        };

        for up in &mut hit.ref_planes {
            if let Some(fid) = up.feature_id {
                if let Some(f) = self.features.iter().find(|n| n.id == fid) {
                    up.name = f.name.clone();
                }
            }
        }
        for rg in &mut hit.reference_geometry {
            let (rg_id, rg_name) = match rg {
                crate::eval::RefGeometry::Plane { id, name, .. }
                | crate::eval::RefGeometry::Axis { id, name, .. }
                | crate::eval::RefGeometry::Point { id, name, .. } => (*id, name),
            };
            if let Some(f) = self.features.iter().find(|n| n.id == rg_id) {
                *rg_name = f.name.clone();
            }
        }

        let mut resolved_planes = Vec::with_capacity(6 + hit.ref_planes.len());
        for bp in BasePlane::ALL_SIX {
            resolved_planes.push(ResolvedRefPlane {
                feature_id: None,
                base_plane: Some(bp),
                name: bp.label().to_string(),
                frame: bp.frame(),
                visible: self.standard_plane_visibility[bp.index()],
                color: bp.color(),
                is_standard: true,
            });
        }
        resolved_planes.extend(hit.ref_planes);

        let m_arc = std::sync::Arc::new(hit.mesh);
        let mesh = if materialize_owned_mesh {
            (*m_arc).clone()
        } else {
            RenderMesh::default()
        };
        let detected_threads = recognize_threads_from_mesh(&m_arc, &hit.explicit_threads);
        for ft in &mut hit.feature_timings {
            ft.elapsed_ms = 0.0;
            ft.from_cache = true;
        }

        RebuildOutput {
            solid: Some(hit.solid),
            mesh,
            mesh_arc: Some(m_arc),
            mass_props,
            mass_grams,
            diagnostics: hit.diagnostics,
            sketch_reports: hit.sketch_reports,
            reference_geometry: hit.reference_geometry,
            resolved_planes,
            resolved_parameters,
            dag,
            detected_threads,
            detected_knurls: hit.detected_knurls,
            feature_timings: hit.feature_timings,
            geometry_audit: hit.geometry_audit,
            last_operation_quality: hit.last_operation_quality,
            last_heal_report: hit.last_heal_report,
            step_import_reports: hit.step_import_reports,
            surface_continuity_reports: hit.surface_continuity_reports,
            tnp_registry: hit.tnp_registry,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            reused_features: limit,
            evaluated_features: 0,
            selective_cache_hits: 0,
            blocked_feature_ids: Vec::new(),
            geometry_stale: false,
            cancelled: false,
        }
    }

    fn is_trailing_non_solid_ref_feature(feat: &FeatureNode) -> bool {
        feat.suppressed
            || matches!(
                feat.kind,
                FeatureKind::RefPlane { .. }
                    | FeatureKind::RefAxis { .. }
                    | FeatureKind::RefPoint { .. }
            )
    }

    fn strip_trailing_ref_ids(st: &mut EvalState, stripped_ids: &HashSet<FeatureId>) {
        if stripped_ids.is_empty() {
            return;
        }
        st.ref_planes.retain(|fid, _| !stripped_ids.contains(fid));
        st.resolved_user_planes
            .retain(|rp| !rp.feature_id.is_some_and(|fid| stripped_ids.contains(&fid)));
        st.ref_geometry.retain(|rg| {
            let rg_id = match rg {
                crate::eval::RefGeometry::Plane { id, .. }
                | crate::eval::RefGeometry::Axis { id, .. }
                | crate::eval::RefGeometry::Point { id, .. } => *id,
            };
            !stripped_ids.contains(&rg_id)
        });
    }

    fn reconstruct_terminal_eval_state_from_hit(
        &self,
        hit: &crate::disk_cache::CachedPartRebuildEntry,
        solid_ch: u64,
    ) -> Option<EvalState> {
        let cloned_solid = hit.solid.deep_copy().ok()?;
        let mut st = EvalState::new(
            self.tnp_face_refs.clone(),
            self.tnp_edge_refs.clone(),
            self.pattern_threads.clone(),
        );
        st.current_solid = Some(cloned_solid);
        st.explicit_threads = hit.explicit_threads.clone();
        st.detected_knurls = hit.detected_knurls.clone();
        st.tnp_registry = hit.tnp_registry.clone();
        st.resolved_user_planes = hit.ref_planes.clone();
        for rp in &hit.ref_planes {
            if let Some(fid) = rp.feature_id {
                st.ref_planes.insert(fid, rp.frame);
            }
        }
        st.ref_geometry = hit.reference_geometry.clone();
        st.diagnostics = hit.diagnostics.clone();
        st.sketch_reports = hit.sketch_reports.clone();
        st.step_import_reports = hit.step_import_reports.clone();
        st.surface_continuity_reports = hit.surface_continuity_reports.clone();
        st.last_operation_quality = hit.last_operation_quality.clone();
        st.last_heal_report = hit.last_heal_report.clone();
        st.last_face_count = hit.last_face_count;
        st.last_edge_count = hit.last_edge_count;
        st.solid_generation = 1;
        st.last_solid_chain_hash = solid_ch;
        Some(st)
    }

    #[allow(clippy::too_many_arguments)]
    fn build_output_from_disk_cache_hit_and_warm_cache(
        &self,
        hit: crate::disk_cache::CachedPartRebuildEntry,
        cache: &mut RebuildCache,
        eval_features: &[FeatureNode],
        chain_hashes: &[Option<u64>],
        linear_deflection: f64,
        resolved_parameters: HashMap<String, f64>,
        dag: DependencyGraph,
        limit: usize,
        materialize_owned_mesh: bool,
        t0: Instant,
    ) -> RebuildOutput {
        let mut trailing_start = limit;
        while trailing_start > 0
            && Self::is_trailing_non_solid_ref_feature(&eval_features[trailing_start - 1])
        {
            trailing_start -= 1;
        }
        let all_hashes: Option<Vec<u64>> = chain_hashes.iter().copied().collect();
        let terminal_state = all_hashes.as_ref().and_then(|hs| {
            let fin_ch = *hs.last()?;
            let solid_ch = if trailing_start > 0 {
                hs[trailing_start - 1]
            } else {
                fin_ch
            };
            self.reconstruct_terminal_eval_state_from_hit(&hit, solid_ch)
                .map(|st| (hs.clone(), fin_ch, solid_ch, st))
        });

        let out = self.build_output_from_disk_cache_hit(
            hit,
            resolved_parameters,
            dag,
            limit,
            materialize_owned_mesh,
            t0,
        );

        if let (Some((hs, fin_ch, solid_ch, st)), Some(ref m_arc)) = (terminal_state, &out.mesh_arc)
        {
            if limit <= MAX_CACHE_ENTRIES {
                cache.clear();
                let pre_last_slot = if trailing_start < limit && limit >= 2 {
                    let mut ids = HashSet::new();
                    ids.insert(eval_features[limit - 1].id);
                    st.try_clone().ok().map(|mut cloned| {
                        Self::strip_trailing_ref_ids(&mut cloned, &ids);
                        let est = cloned.estimated_memory_bytes();
                        (
                            limit - 2,
                            CacheEntry {
                                state: cloned,
                                estimated_bytes: est,
                            },
                        )
                    })
                } else {
                    None
                };
                let pre_trailing_slot =
                    if trailing_start > 0 && limit >= 2 && trailing_start < limit - 1 {
                        let ids: HashSet<FeatureId> = eval_features[trailing_start..limit]
                            .iter()
                            .map(|f| f.id)
                            .collect();
                        st.try_clone().ok().map(|mut cloned| {
                            Self::strip_trailing_ref_ids(&mut cloned, &ids);
                            let est = cloned.estimated_memory_bytes();
                            (
                                trailing_start - 1,
                                CacheEntry {
                                    state: cloned,
                                    estimated_bytes: est,
                                },
                            )
                        })
                    } else {
                        None
                    };
                let est_state = st.estimated_memory_bytes();
                let mut pre_last_opt = pre_last_slot;
                let mut pre_trailing_opt = pre_trailing_slot;
                let mut terminal_opt = Some(CacheEntry {
                    state: st,
                    estimated_bytes: est_state,
                });
                for (idx, ch) in hs.into_iter().enumerate() {
                    cache.chain_hashes.push(ch);
                    if idx + 1 == limit {
                        cache.entries.push(terminal_opt.take());
                    } else if pre_last_opt.as_ref().is_some_and(|(s, _)| *s == idx) {
                        cache.entries.push(pre_last_opt.take().map(|(_, e)| e));
                    } else if pre_trailing_opt.as_ref().is_some_and(|(s, _)| *s == idx) {
                        cache.entries.push(pre_trailing_opt.take().map(|(_, e)| e));
                    } else {
                        cache.entries.push(None);
                    }
                }
                let est_mesh = crate::eval::estimate_mesh_bytes(m_arc);
                cache.final_artifacts = Some(crate::eval::CachedFinalArtifacts {
                    chain_hash: fin_ch,
                    solid_chain_hash: solid_ch,
                    solid_generation: 1,
                    deflection_bits: linear_deflection.to_bits(),
                    mesh: std::sync::Arc::clone(m_arc),
                    mass_props: out.mass_props,
                    geometry_audit: out.geometry_audit.clone(),
                    estimated_bytes: est_mesh,
                });
                cache.enforce_memory_budget();
            }
        }
        out
    }

    #[allow(clippy::too_many_arguments)]
    fn build_staged_output_from_disk_cache_hit(
        &self,
        hit: crate::disk_cache::CachedPartRebuildEntry,
        mut staged: crate::eval::StagedCacheCommit,
        chain_hashes: &[Option<u64>],
        linear_deflection: f64,
        resolved_parameters: HashMap<String, f64>,
        dag: DependencyGraph,
        limit: usize,
        materialize_owned_mesh: bool,
        t0: Instant,
    ) -> (RebuildOutput, crate::eval::StagedCacheCommit) {
        let all_hashes: Option<Vec<u64>> = chain_hashes.iter().copied().collect();
        let terminal_state = all_hashes.as_ref().and_then(|hs| {
            let fin_ch = *hs.last()?;
            self.reconstruct_terminal_eval_state_from_hit(&hit, fin_ch)
                .map(|st| (hs.clone(), fin_ch, st))
        });

        let out = self.build_output_from_disk_cache_hit(
            hit,
            resolved_parameters,
            dag,
            limit,
            materialize_owned_mesh,
            t0,
        );

        if let (Some((hs, fin_ch, st)), Some(ref m_arc)) = (terminal_state, &out.mesh_arc) {
            if limit <= MAX_CACHE_ENTRIES {
                staged.clear_first = true;
                staged.truncate_prefix = 0;
                let est_state = st.estimated_memory_bytes();
                for (idx, ch) in hs.into_iter().enumerate() {
                    if idx + 1 == limit {
                        staged.append_entries.push((
                            ch,
                            Some(CacheEntry {
                                state: st,
                                estimated_bytes: est_state,
                            }),
                        ));
                        break;
                    } else {
                        staged.append_entries.push((ch, None));
                    }
                }
                let est_mesh = crate::eval::estimate_mesh_bytes(m_arc);
                staged.update_final_artifacts = true;
                staged.final_artifacts = Some(crate::eval::CachedFinalArtifacts {
                    chain_hash: fin_ch,
                    solid_chain_hash: fin_ch,
                    solid_generation: 1,
                    deflection_bits: linear_deflection.to_bits(),
                    mesh: std::sync::Arc::clone(m_arc),
                    mass_props: out.mass_props,
                    geometry_audit: out.geometry_audit.clone(),
                    estimated_bytes: est_mesh,
                });
            }
        }
        (out, staged)
    }
}

fn apply_sketch_dimension_field(sketch: &mut Sketch2D, field: &str, val: f64) -> bool {
    if let Some(rest) = field.strip_prefix("circle_radius:") {
        if let Ok(eid) = rest.parse::<hainbuch_sketch::EntityId>() {
            return sketch.set_circle_radius(eid, val);
        }
        return false;
    }
    if let Some(rest) = field.strip_prefix("rect_w:") {
        if let Ok(eid) = rest.parse::<hainbuch_sketch::EntityId>() {
            let cur_h = sketch.entities.iter().find_map(|e| match *e {
                hainbuch_sketch::SketchEntity::Rectangle { id, height, .. } if id == eid => {
                    Some(height)
                }
                _ => None,
            });
            if let Some(h) = cur_h {
                return sketch.set_rectangle_dims(eid, val, h);
            }
        }
        return false;
    }
    if let Some(rest) = field.strip_prefix("rect_h:") {
        if let Ok(eid) = rest.parse::<hainbuch_sketch::EntityId>() {
            let cur_w = sketch.entities.iter().find_map(|e| match *e {
                hainbuch_sketch::SketchEntity::Rectangle { id, width, .. } if id == eid => {
                    Some(width)
                }
                _ => None,
            });
            if let Some(w) = cur_w {
                return sketch.set_rectangle_dims(eid, w, val);
            }
        }
        return false;
    }
    if let Some(rest) = field.strip_prefix("ellipse_rx:") {
        if let Ok(eid) = rest.parse::<hainbuch_sketch::EntityId>() {
            let cur = sketch.entities.iter().find_map(|e| match *e {
                hainbuch_sketch::SketchEntity::Ellipse {
                    id,
                    ry,
                    rotation_rad,
                    ..
                } if id == eid => Some((ry, rotation_rad)),
                _ => None,
            });
            if let Some((ry, rot)) = cur {
                return sketch.set_ellipse_dims(eid, val, ry, rot);
            }
        }
        return false;
    }
    if let Some(rest) = field.strip_prefix("ellipse_ry:") {
        if let Ok(eid) = rest.parse::<hainbuch_sketch::EntityId>() {
            let cur = sketch.entities.iter().find_map(|e| match *e {
                hainbuch_sketch::SketchEntity::Ellipse {
                    id,
                    rx,
                    rotation_rad,
                    ..
                } if id == eid => Some((rx, rotation_rad)),
                _ => None,
            });
            if let Some((rx, rot)) = cur {
                return sketch.set_ellipse_dims(eid, rx, val, rot);
            }
        }
        return false;
    }
    if let Some(rest) = field.strip_prefix("constraint:") {
        if let Ok(cid) = rest.parse::<hainbuch_sketch::ConstraintId>() {
            return sketch.set_constraint_value(cid, val);
        }
        return false;
    }
    if field == "polygon_circumradius" {
        if !val.is_finite() || val <= 1e-4 {
            return false;
        }
        let mut updated = false;
        for ent in &mut sketch.entities {
            if let hainbuch_sketch::SketchEntity::Point { x, y, .. } = ent {
                let r = x.hypot(*y);
                if r > 1e-9 {
                    let s = val / r;
                    *x *= s;
                    *y *= s;
                    updated = true;
                }
            }
        }
        return updated;
    }
    if let Some(rest) = field.strip_prefix("point_x:") {
        if !val.is_finite() {
            return false;
        }
        if let Ok(pid) = rest.parse::<hainbuch_sketch::EntityId>() {
            for ent in &mut sketch.entities {
                if let hainbuch_sketch::SketchEntity::Point { id, x, .. } = ent {
                    if *id == pid {
                        *x = val;
                        return true;
                    }
                }
            }
        }
        return false;
    }
    if let Some(rest) = field.strip_prefix("point_y:") {
        if !val.is_finite() {
            return false;
        }
        if let Ok(pid) = rest.parse::<hainbuch_sketch::EntityId>() {
            for ent in &mut sketch.entities {
                if let hainbuch_sketch::SketchEntity::Point { id, y, .. } = ent {
                    if *id == pid {
                        *y = val;
                        return true;
                    }
                }
            }
        }
        return false;
    }
    let mut map = HashMap::new();
    map.insert(field.to_string(), val);
    sketch.apply_named_dimensions(&map) > 0
}

pub(crate) fn apply_feature_field(kind: &mut FeatureKind, field: &str, val: f64) -> bool {
    match (kind, field) {
        (FeatureKind::ExtrudeBoss { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::ExtrudeCut { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::Fillet { radius_mm, .. }, "radius_mm") => *radius_mm = val,
        (FeatureKind::Fillet { radius_end_mm, .. }, "radius_end_mm") => *radius_end_mm = Some(val),
        (FeatureKind::Chamfer { distance_mm, .. }, "distance_mm") => *distance_mm = val,
        (FeatureKind::AsymmetricChamfer { dist1_mm, .. }, "dist1_mm" | "distance_1_mm") => {
            *dist1_mm = val
        }
        (FeatureKind::AsymmetricChamfer { dist2_mm, .. }, "dist2_mm" | "distance_2_mm") => {
            *dist2_mm = val
        }
        (FeatureKind::Shell { thickness_mm, .. }, "thickness_mm") => *thickness_mm = val,
        (FeatureKind::HoleWizard { diameter_mm, .. }, "diameter_mm") => *diameter_mm = val,
        (FeatureKind::HoleWizard { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::HoleWizard { x_mm, .. }, "x_mm") => *x_mm = val,
        (FeatureKind::HoleWizard { y_mm, .. }, "y_mm") => *y_mm = val,
        (
            FeatureKind::HoleWizard {
                counterbore_dia_mm, ..
            },
            "counterbore_dia_mm",
        ) => *counterbore_dia_mm = val,
        (
            FeatureKind::HoleWizard {
                counterbore_depth_mm,
                ..
            },
            "counterbore_depth_mm",
        ) => *counterbore_depth_mm = val,
        (
            FeatureKind::HoleWizard {
                countersink_dia_mm, ..
            },
            "countersink_dia_mm",
        ) => *countersink_dia_mm = val,
        (
            FeatureKind::HoleWizard {
                countersink_angle_deg,
                ..
            },
            "countersink_angle_deg",
        ) => *countersink_angle_deg = val,
        (FeatureKind::Thread { nominal_dia_mm, .. }, "nominal_dia_mm") => *nominal_dia_mm = val,
        (FeatureKind::Thread { pitch_mm, .. }, "pitch_mm") => *pitch_mm = val,
        (FeatureKind::Thread { length_mm, .. }, "length_mm") => *length_mm = val,
        (FeatureKind::Thread { x_mm, .. }, "x_mm") => *x_mm = val,
        (FeatureKind::Thread { y_mm, .. }, "y_mm") => *y_mm = val,
        (FeatureKind::Thread { plane, .. }, "offset_mm") => plane.offset_mm = val,
        (FeatureKind::Knurl { pitch_mm, .. }, "pitch_mm") => *pitch_mm = val,
        (FeatureKind::Knurl { length_mm, .. }, "length_mm") => *length_mm = val,
        (FeatureKind::Knurl { offset_mm, .. }, "offset_mm") => *offset_mm = val,
        (FeatureKind::Knurl { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::Groove { offset_mm, .. }, "offset_mm") => *offset_mm = val,
        (FeatureKind::Groove { width_mm, .. }, "width_mm") => *width_mm = val,
        (FeatureKind::Groove { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::MoveFace { offset_mm, .. }, "offset_mm") => *offset_mm = val,
        (
            FeatureKind::EditRecognizedHole {
                target_diameter_mm, ..
            },
            "target_diameter_mm" | "diameter_mm",
        ) => *target_diameter_mm = Some(val),
        (
            FeatureKind::EditRecognizedHole {
                target_depth_mm, ..
            },
            "target_depth_mm" | "depth_mm",
        ) => *target_depth_mm = Some(val),
        (FeatureKind::SplitFace { plane, .. }, "offset_mm") => plane.offset_mm = val,
        (FeatureKind::SplitFace { plane, .. }, "angle_deg") => plane.angle_deg = val,
        (FeatureKind::TextEngrave { height_mm, .. }, "height_mm") => *height_mm = val,
        (FeatureKind::TextEngrave { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::TextEngrave { spacing_mm, .. }, "spacing_mm") => *spacing_mm = val,
        (FeatureKind::TextEngrave { plane, .. }, "offset_mm") => plane.offset_mm = val,
        (FeatureKind::TextEngrave { plane, .. }, "angle_deg") => plane.angle_deg = val,
        (FeatureKind::ThickenSurface { thickness_mm, .. }, "thickness_mm") => *thickness_mm = val,
        (FeatureKind::FillPatch { thickness_mm, .. }, "thickness_mm") => *thickness_mm = val,
        (FeatureKind::SurfaceKnit { tolerance_mm }, "tolerance_mm") => *tolerance_mm = val,
        (FeatureKind::RuledSurface { thickness_mm, .. }, "thickness_mm") => *thickness_mm = val,
        (FeatureKind::SurfaceExtend { distance_mm, .. }, "distance_mm") => *distance_mm = val,
        (FeatureKind::BoundaryPatchG2 { thickness_mm, .. }, "thickness_mm") => *thickness_mm = val,
        (FeatureKind::GuideLoft { twist_deg, .. }, "twist_deg") => *twist_deg = val,
        (FeatureKind::CurveDrivenPattern { count, .. }, "count") => {
            *count = (val.round() as u32).clamp(2, 64)
        }
        (FeatureKind::SheetBaseFlange { base_width_mm, .. }, "base_width_mm") => {
            *base_width_mm = val
        }
        (FeatureKind::SheetBaseFlange { base_depth_mm, .. }, "base_depth_mm") => {
            *base_depth_mm = val
        }
        (FeatureKind::SheetBaseFlange { params, .. }, "thickness_mm") => params.thickness_mm = val,
        (FeatureKind::SheetBaseFlange { params, .. }, "bend_radius_mm") => {
            params.bend_radius_mm = val
        }
        (FeatureKind::SheetBaseFlange { params, .. }, "k_factor") => params.k_factor = val,
        (FeatureKind::SheetEdgeFlange { flange }, "length_mm") => flange.length_mm = val,
        (FeatureKind::SheetEdgeFlange { flange }, "angle_deg") => flange.angle_deg = val,
        (FeatureKind::SheetMetal { part }, "base_width_mm") => part.base_width_mm = val,
        (FeatureKind::SheetMetal { part }, "base_depth_mm") => part.base_depth_mm = val,
        (FeatureKind::SheetMetal { part }, "thickness_mm") => part.params.thickness_mm = val,
        (FeatureKind::SheetMetal { part }, "bend_radius_mm") => part.params.bend_radius_mm = val,
        (FeatureKind::SheetMetal { part }, "k_factor") => part.params.k_factor = val,
        (FeatureKind::SheetMetal { part }, "relief_width_mm") => part.params.relief_width_mm = val,
        (FeatureKind::SheetMetal { part }, "relief_depth_mm") => part.params.relief_depth_mm = val,
        (
            FeatureKind::CircularHolePattern {
                bolt_circle_dia_mm, ..
            },
            "bolt_circle_dia_mm",
        ) => *bolt_circle_dia_mm = val,
        (FeatureKind::CircularHolePattern { hole_dia_mm, .. }, "hole_dia_mm") => *hole_dia_mm = val,
        (FeatureKind::CircularHolePattern { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::RevolveBoss { angle_deg, .. }, "angle_deg") => *angle_deg = val,
        (FeatureKind::RevolveCut { angle_deg, .. }, "angle_deg") => *angle_deg = val,
        (FeatureKind::Draft { angle_deg, .. }, "angle_deg" | "draft_angle_deg") => *angle_deg = val,
        (FeatureKind::LoftConic { bottom_dia_mm, .. }, "bottom_dia_mm") => *bottom_dia_mm = val,
        (FeatureKind::LoftConic { mid_dia_mm, .. }, "mid_dia_mm") => *mid_dia_mm = val,
        (FeatureKind::LoftConic { top_dia_mm, .. }, "top_dia_mm") => *top_dia_mm = val,
        (FeatureKind::LoftConic { height_mm, .. }, "height_mm") => *height_mm = val,
        (FeatureKind::LinearPattern { spacing_x_mm, .. }, "spacing_x_mm") => *spacing_x_mm = val,
        (FeatureKind::LinearPattern { spacing_z_mm, .. }, "spacing_z_mm") => *spacing_z_mm = val,
        (
            FeatureKind::RefPlane {
                plane, definition, ..
            },
            "offset_mm",
        ) => {
            plane.offset_mm = val;
            match definition {
                Some(RefPlaneDef::OffsetAngle { offset_mm, .. })
                | Some(RefPlaneDef::ParallelToFace { offset_mm, .. }) => *offset_mm = val,
                _ => {}
            }
        }
        (
            FeatureKind::RefPlane {
                plane, definition, ..
            },
            "angle_deg",
        ) => {
            plane.angle_deg = val;
            match definition {
                Some(RefPlaneDef::OffsetAngle { angle_deg, .. })
                | Some(RefPlaneDef::TangentToCylinder { angle_deg, .. }) => *angle_deg = val,
                _ => {}
            }
        }
        (FeatureKind::RefPlane { definition, .. }, "angle_v_deg") => {
            if let Some(RefPlaneDef::OffsetAngle { angle_v_deg, .. }) = definition {
                *angle_v_deg = val;
            }
        }
        (FeatureKind::Sketch { plane, .. }, "offset_mm") => plane.offset_mm = val,
        (FeatureKind::Sketch { plane, .. }, "angle_deg") => plane.angle_deg = val,
        (FeatureKind::Sketch { sketch, .. }, other)
        | (FeatureKind::SketchOnFace { sketch, .. }, other) => {
            return apply_sketch_dimension_field(sketch, other, val);
        }
        (FeatureKind::HoleWizard { plane, .. }, "offset_mm")
        | (FeatureKind::LoftConic { plane, .. }, "offset_mm")
        | (FeatureKind::MirrorBody { plane, .. }, "offset_mm")
        | (FeatureKind::Rib { plane, .. }, "offset_mm") => plane.offset_mm = val,
        (FeatureKind::Draft { neutral_plane, .. }, "offset_mm") => neutral_plane.offset_mm = val,
        (FeatureKind::SweepPipe { outer_dia_mm, .. }, "outer_dia_mm") => *outer_dia_mm = val,
        (FeatureKind::SweepPipe { wall_mm, .. }, "wall_mm") => *wall_mm = val,
        (
            FeatureKind::CircularBodyPattern {
                total_angle_deg, ..
            },
            "total_angle_deg",
        ) => *total_angle_deg = val,
        (FeatureKind::Rib { thickness_mm, .. }, "thickness_mm") => *thickness_mm = val,
        (FeatureKind::Rib { height_mm, .. }, "height_mm") => *height_mm = val,
        (FeatureKind::BooleanCombine { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        _ => return false,
    }
    true
}

fn read_sketch_dimension_field(sketch: &Sketch2D, field: &str) -> Option<f64> {
    if let Some(rest) = field.strip_prefix("circle_radius:") {
        let eid = rest.parse::<hainbuch_sketch::EntityId>().ok()?;
        return sketch.entities.iter().find_map(|e| match *e {
            hainbuch_sketch::SketchEntity::Circle { id, radius, .. } if id == eid => Some(radius),
            _ => None,
        });
    }
    if let Some(rest) = field.strip_prefix("rect_w:") {
        let eid = rest.parse::<hainbuch_sketch::EntityId>().ok()?;
        return sketch.entities.iter().find_map(|e| match *e {
            hainbuch_sketch::SketchEntity::Rectangle { id, width, .. } if id == eid => Some(width),
            _ => None,
        });
    }
    if let Some(rest) = field.strip_prefix("rect_h:") {
        let eid = rest.parse::<hainbuch_sketch::EntityId>().ok()?;
        return sketch.entities.iter().find_map(|e| match *e {
            hainbuch_sketch::SketchEntity::Rectangle { id, height, .. } if id == eid => {
                Some(height)
            }
            _ => None,
        });
    }
    if let Some(rest) = field.strip_prefix("ellipse_rx:") {
        let eid = rest.parse::<hainbuch_sketch::EntityId>().ok()?;
        return sketch.entities.iter().find_map(|e| match *e {
            hainbuch_sketch::SketchEntity::Ellipse { id, rx, .. } if id == eid => Some(rx),
            _ => None,
        });
    }
    if let Some(rest) = field.strip_prefix("ellipse_ry:") {
        let eid = rest.parse::<hainbuch_sketch::EntityId>().ok()?;
        return sketch.entities.iter().find_map(|e| match *e {
            hainbuch_sketch::SketchEntity::Ellipse { id, ry, .. } if id == eid => Some(ry),
            _ => None,
        });
    }
    if let Some(rest) = field.strip_prefix("constraint:") {
        let cid = rest.parse::<hainbuch_sketch::ConstraintId>().ok()?;
        return sketch.constraints.iter().find_map(|c| {
            if c.id() != cid {
                return None;
            }
            match *c {
                hainbuch_sketch::SketchConstraint::Distance { value, .. }
                | hainbuch_sketch::SketchConstraint::HorizontalDistance { value, .. }
                | hainbuch_sketch::SketchConstraint::VerticalDistance { value, .. }
                | hainbuch_sketch::SketchConstraint::Radius { value, .. } => Some(value),
                hainbuch_sketch::SketchConstraint::Angle { angle_deg, .. } => Some(angle_deg),
                _ => None,
            }
        });
    }
    if field == "polygon_circumradius" {
        return sketch.entities.iter().find_map(|ent| match *ent {
            hainbuch_sketch::SketchEntity::Point { x, y, .. } => {
                let r = x.hypot(y);
                (r > 1e-9).then_some(r)
            }
            _ => None,
        });
    }
    if let Some(rest) = field.strip_prefix("point_x:") {
        let pid = rest.parse::<hainbuch_sketch::EntityId>().ok()?;
        return sketch.entities.iter().find_map(|e| match *e {
            hainbuch_sketch::SketchEntity::Point { id, x, .. } if id == pid => Some(x),
            _ => None,
        });
    }
    if let Some(rest) = field.strip_prefix("point_y:") {
        let pid = rest.parse::<hainbuch_sketch::EntityId>().ok()?;
        return sketch.entities.iter().find_map(|e| match *e {
            hainbuch_sketch::SketchEntity::Point { id, y, .. } if id == pid => Some(y),
            _ => None,
        });
    }
    None
}

/// Reads the current scalar value of a bindable feature field, mirroring [`apply_feature_field`].
pub(crate) fn read_feature_field(kind: &FeatureKind, field: &str) -> Option<f64> {
    match (kind, field) {
        (FeatureKind::ExtrudeBoss { depth_mm, .. }, "depth_mm") => Some(*depth_mm),
        (FeatureKind::ExtrudeCut { depth_mm, .. }, "depth_mm") => Some(*depth_mm),
        (FeatureKind::Fillet { radius_mm, .. }, "radius_mm") => Some(*radius_mm),
        (FeatureKind::Fillet { radius_end_mm, .. }, "radius_end_mm") => *radius_end_mm,
        (FeatureKind::Chamfer { distance_mm, .. }, "distance_mm") => Some(*distance_mm),
        (FeatureKind::AsymmetricChamfer { dist1_mm, .. }, "dist1_mm" | "distance_1_mm") => {
            Some(*dist1_mm)
        }
        (FeatureKind::AsymmetricChamfer { dist2_mm, .. }, "dist2_mm" | "distance_2_mm") => {
            Some(*dist2_mm)
        }
        (FeatureKind::Shell { thickness_mm, .. }, "thickness_mm") => Some(*thickness_mm),
        (FeatureKind::HoleWizard { diameter_mm, .. }, "diameter_mm") => Some(*diameter_mm),
        (FeatureKind::HoleWizard { depth_mm, .. }, "depth_mm") => Some(*depth_mm),
        (FeatureKind::HoleWizard { x_mm, .. }, "x_mm") => Some(*x_mm),
        (FeatureKind::HoleWizard { y_mm, .. }, "y_mm") => Some(*y_mm),
        (
            FeatureKind::HoleWizard {
                counterbore_dia_mm, ..
            },
            "counterbore_dia_mm",
        ) => Some(*counterbore_dia_mm),
        (
            FeatureKind::HoleWizard {
                counterbore_depth_mm,
                ..
            },
            "counterbore_depth_mm",
        ) => Some(*counterbore_depth_mm),
        (
            FeatureKind::HoleWizard {
                countersink_dia_mm, ..
            },
            "countersink_dia_mm",
        ) => Some(*countersink_dia_mm),
        (
            FeatureKind::HoleWizard {
                countersink_angle_deg,
                ..
            },
            "countersink_angle_deg",
        ) => Some(*countersink_angle_deg),
        (FeatureKind::Thread { nominal_dia_mm, .. }, "nominal_dia_mm") => Some(*nominal_dia_mm),
        (FeatureKind::Thread { pitch_mm, .. }, "pitch_mm") => Some(*pitch_mm),
        (FeatureKind::Thread { length_mm, .. }, "length_mm") => Some(*length_mm),
        (FeatureKind::Thread { x_mm, .. }, "x_mm") => Some(*x_mm),
        (FeatureKind::Thread { y_mm, .. }, "y_mm") => Some(*y_mm),
        (FeatureKind::Thread { plane, .. }, "offset_mm") => Some(plane.offset_mm),
        (FeatureKind::Knurl { pitch_mm, .. }, "pitch_mm") => Some(*pitch_mm),
        (FeatureKind::Knurl { length_mm, .. }, "length_mm") => Some(*length_mm),
        (FeatureKind::Knurl { offset_mm, .. }, "offset_mm") => Some(*offset_mm),
        (FeatureKind::Knurl { depth_mm, .. }, "depth_mm") => Some(*depth_mm),
        (FeatureKind::Groove { offset_mm, .. }, "offset_mm") => Some(*offset_mm),
        (FeatureKind::Groove { width_mm, .. }, "width_mm") => Some(*width_mm),
        (FeatureKind::Groove { depth_mm, .. }, "depth_mm") => Some(*depth_mm),
        (FeatureKind::MoveFace { offset_mm, .. }, "offset_mm") => Some(*offset_mm),
        (
            FeatureKind::EditRecognizedHole {
                target_diameter_mm, ..
            },
            "target_diameter_mm" | "diameter_mm",
        ) => *target_diameter_mm,
        (
            FeatureKind::EditRecognizedHole {
                target_depth_mm, ..
            },
            "target_depth_mm" | "depth_mm",
        ) => *target_depth_mm,
        (FeatureKind::SplitFace { plane, .. }, "offset_mm") => Some(plane.offset_mm),
        (FeatureKind::SplitFace { plane, .. }, "angle_deg") => Some(plane.angle_deg),
        (FeatureKind::TextEngrave { height_mm, .. }, "height_mm") => Some(*height_mm),
        (FeatureKind::TextEngrave { depth_mm, .. }, "depth_mm") => Some(*depth_mm),
        (FeatureKind::TextEngrave { spacing_mm, .. }, "spacing_mm") => Some(*spacing_mm),
        (FeatureKind::TextEngrave { plane, .. }, "offset_mm") => Some(plane.offset_mm),
        (FeatureKind::TextEngrave { plane, .. }, "angle_deg") => Some(plane.angle_deg),
        (FeatureKind::ThickenSurface { thickness_mm, .. }, "thickness_mm") => Some(*thickness_mm),
        (FeatureKind::FillPatch { thickness_mm, .. }, "thickness_mm") => Some(*thickness_mm),
        (FeatureKind::SurfaceKnit { tolerance_mm }, "tolerance_mm") => Some(*tolerance_mm),
        (FeatureKind::RuledSurface { thickness_mm, .. }, "thickness_mm") => Some(*thickness_mm),
        (FeatureKind::SurfaceExtend { distance_mm, .. }, "distance_mm") => Some(*distance_mm),
        (FeatureKind::BoundaryPatchG2 { thickness_mm, .. }, "thickness_mm") => Some(*thickness_mm),
        (FeatureKind::GuideLoft { twist_deg, .. }, "twist_deg") => Some(*twist_deg),
        (FeatureKind::CurveDrivenPattern { count, .. }, "count") => Some(f64::from(*count)),
        (FeatureKind::SheetBaseFlange { base_width_mm, .. }, "base_width_mm") => {
            Some(*base_width_mm)
        }
        (FeatureKind::SheetBaseFlange { base_depth_mm, .. }, "base_depth_mm") => {
            Some(*base_depth_mm)
        }
        (FeatureKind::SheetBaseFlange { params, .. }, "thickness_mm") => Some(params.thickness_mm),
        (FeatureKind::SheetBaseFlange { params, .. }, "bend_radius_mm") => {
            Some(params.bend_radius_mm)
        }
        (FeatureKind::SheetBaseFlange { params, .. }, "k_factor") => Some(params.k_factor),
        (FeatureKind::SheetEdgeFlange { flange }, "length_mm") => Some(flange.length_mm),
        (FeatureKind::SheetEdgeFlange { flange }, "angle_deg") => Some(flange.angle_deg),
        (FeatureKind::SheetMetal { part }, "base_width_mm") => Some(part.base_width_mm),
        (FeatureKind::SheetMetal { part }, "base_depth_mm") => Some(part.base_depth_mm),
        (FeatureKind::SheetMetal { part }, "thickness_mm") => Some(part.params.thickness_mm),
        (FeatureKind::SheetMetal { part }, "bend_radius_mm") => Some(part.params.bend_radius_mm),
        (FeatureKind::SheetMetal { part }, "k_factor") => Some(part.params.k_factor),
        (FeatureKind::SheetMetal { part }, "relief_width_mm") => Some(part.params.relief_width_mm),
        (FeatureKind::SheetMetal { part }, "relief_depth_mm") => Some(part.params.relief_depth_mm),
        (
            FeatureKind::CircularHolePattern {
                bolt_circle_dia_mm, ..
            },
            "bolt_circle_dia_mm",
        ) => Some(*bolt_circle_dia_mm),
        (FeatureKind::CircularHolePattern { hole_dia_mm, .. }, "hole_dia_mm") => Some(*hole_dia_mm),
        (FeatureKind::CircularHolePattern { depth_mm, .. }, "depth_mm") => Some(*depth_mm),
        (FeatureKind::RevolveBoss { angle_deg, .. }, "angle_deg") => Some(*angle_deg),
        (FeatureKind::RevolveCut { angle_deg, .. }, "angle_deg") => Some(*angle_deg),
        (FeatureKind::Draft { angle_deg, .. }, "angle_deg" | "draft_angle_deg") => Some(*angle_deg),
        (FeatureKind::LoftConic { bottom_dia_mm, .. }, "bottom_dia_mm") => Some(*bottom_dia_mm),
        (FeatureKind::LoftConic { mid_dia_mm, .. }, "mid_dia_mm") => Some(*mid_dia_mm),
        (FeatureKind::LoftConic { top_dia_mm, .. }, "top_dia_mm") => Some(*top_dia_mm),
        (FeatureKind::LoftConic { height_mm, .. }, "height_mm") => Some(*height_mm),
        (FeatureKind::LinearPattern { spacing_x_mm, .. }, "spacing_x_mm") => Some(*spacing_x_mm),
        (FeatureKind::LinearPattern { spacing_z_mm, .. }, "spacing_z_mm") => Some(*spacing_z_mm),
        (FeatureKind::RefPlane { plane, .. }, "offset_mm") => Some(plane.offset_mm),
        (FeatureKind::RefPlane { plane, .. }, "angle_deg") => Some(plane.angle_deg),
        (
            FeatureKind::RefPlane {
                definition: Some(RefPlaneDef::OffsetAngle { angle_v_deg, .. }),
                ..
            },
            "angle_v_deg",
        ) => Some(*angle_v_deg),
        (FeatureKind::Sketch { plane, .. }, "offset_mm") => Some(plane.offset_mm),
        (FeatureKind::Sketch { plane, .. }, "angle_deg") => Some(plane.angle_deg),
        (FeatureKind::Sketch { sketch, .. }, other)
        | (FeatureKind::SketchOnFace { sketch, .. }, other) => {
            read_sketch_dimension_field(sketch, other)
        }
        (FeatureKind::HoleWizard { plane, .. }, "offset_mm")
        | (FeatureKind::LoftConic { plane, .. }, "offset_mm")
        | (FeatureKind::MirrorBody { plane, .. }, "offset_mm")
        | (FeatureKind::Rib { plane, .. }, "offset_mm") => Some(plane.offset_mm),
        (FeatureKind::Draft { neutral_plane, .. }, "offset_mm") => Some(neutral_plane.offset_mm),
        (FeatureKind::SweepPipe { outer_dia_mm, .. }, "outer_dia_mm") => Some(*outer_dia_mm),
        (FeatureKind::SweepPipe { wall_mm, .. }, "wall_mm") => Some(*wall_mm),
        (
            FeatureKind::CircularBodyPattern {
                total_angle_deg, ..
            },
            "total_angle_deg",
        ) => Some(*total_angle_deg),
        (FeatureKind::Rib { thickness_mm, .. }, "thickness_mm") => Some(*thickness_mm),
        (FeatureKind::Rib { height_mm, .. }, "height_mm") => Some(*height_mm),
        (FeatureKind::BooleanCombine { depth_mm, .. }, "depth_mm") => Some(*depth_mm),
        _ => None,
    }
}
