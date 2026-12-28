//! Parametric geometry-fit & strict transactional TNP reference repair.

use super::*;

/// Structured identity of a `Severity::Error` diagnostic used to detect error swaps inside
/// the exact same feature (where feature ID and total error count remain unchanged).
pub(crate) type ErrorDiagnosticIdentity = (FeatureId, String, Option<String>, String);

pub(crate) fn diagnostic_error_identity(
    d: &crate::eval::FeatureDiagnostic,
) -> ErrorDiagnosticIdentity {
    (
        d.feature_id,
        format!("{:?}", d.code),
        d.kernel_code.map(|kc| format!("{kc:?}")),
        d.message.clone(),
    )
}

impl PartDocument {
    /// Extracts the repair parameter name, original numeric value, and sorted persistent TNP keys
    /// for `(feature_id, measure)` so a [`crate::failure::RepairProvenance`] stamp can bind a
    /// failure report to the exact document revision and topology references that produced it.
    pub(crate) fn extract_repair_binding(
        &self,
        feature_id: FeatureId,
        measure: crate::failure::FitMeasure,
    ) -> Option<(String, f64, Vec<String>)> {
        let node = self.features.iter().find(|f| f.id == feature_id)?;
        let (param_name, orig_val) = match (&node.kind, measure) {
            (
                FeatureKind::Fillet {
                    radius_mm,
                    radius_end_mm,
                    ..
                },
                crate::failure::FitMeasure::Radius,
            ) => {
                let eff = radius_end_mm
                    .filter(|r2| r2.is_finite())
                    .map_or(*radius_mm, |r2| radius_mm.max(r2));
                ("radius_mm".to_string(), eff)
            }
            (
                FeatureKind::Chamfer { distance_mm, .. },
                crate::failure::FitMeasure::ChamferDistance,
            ) => ("distance_mm".to_string(), *distance_mm),
            (
                FeatureKind::AsymmetricChamfer {
                    dist1_mm, dist2_mm, ..
                },
                crate::failure::FitMeasure::ChamferDistance,
            ) => ("dist1_mm/dist2_mm".to_string(), dist1_mm.max(*dist2_mm)),
            (
                FeatureKind::Shell {
                    thickness_mm,
                    face_thickness_overrides,
                    ..
                },
                crate::failure::FitMeasure::WallThickness,
            ) => {
                let eff = face_thickness_overrides
                    .iter()
                    .fold(*thickness_mm, |acc, &(_, ov_t)| {
                        if ov_t.is_finite() {
                            acc.max(ov_t)
                        } else {
                            acc
                        }
                    });
                ("thickness_mm".to_string(), eff)
            }
            _ => return None,
        };
        let mut keys = Vec::new();
        if let Some(edges) = self.tnp_edge_refs.get(&feature_id) {
            for k in edges {
                keys.push(serde_json::to_string(k).unwrap_or_else(|_| format!("{k:?}")));
            }
        }
        if let Some(faces) = self.tnp_face_refs.get(&feature_id) {
            for k in faces {
                keys.push(serde_json::to_string(k).unwrap_or_else(|_| format!("{k:?}")));
            }
        }
        keys.sort();
        Some((param_name, orig_val, keys))
    }

    /// Verifies that EVERY dimension governed by `fit.measure` on `feature_id` (including
    /// variable fillet `radius_end_mm`, BOTH asymmetric chamfer distances `dist1_mm` & `dist2_mm`,
    /// and ALL shell `face_thickness_overrides`) satisfies `fit.is_satisfied_by(...)`.
    pub(crate) fn feature_satisfies_geometry_fit(
        &self,
        feature_id: FeatureId,
        fit: &crate::failure::GeometryFit,
    ) -> Result<f64, String> {
        let Some(node) = self.features.iter().find(|f| f.id == feature_id) else {
            return Err(format!("Feature #{feature_id} nicht gefunden"));
        };
        let check_val = |label: &str, v: f64| -> Result<(), String> {
            if !fit.is_satisfied_by(v) {
                return Err(format!(
                    "Parameter '{label}' = {} {} verletzt zertifizierte Grenze {}",
                    crate::failure::GeometryFit::format_size_value(v),
                    fit.measure.unit(),
                    fit.format_bound_de()
                ));
            }
            Ok(())
        };
        match (&node.kind, fit.measure) {
            (
                FeatureKind::Fillet {
                    radius_mm,
                    radius_end_mm,
                    ..
                },
                crate::failure::FitMeasure::Radius,
            ) => {
                check_val("radius_mm", *radius_mm)?;
                if let Some(r2) = *radius_end_mm {
                    check_val("radius_end_mm", r2)?;
                }
                Ok(*radius_mm)
            }
            (
                FeatureKind::Chamfer { distance_mm, .. },
                crate::failure::FitMeasure::ChamferDistance,
            ) => {
                check_val("distance_mm", *distance_mm)?;
                Ok(*distance_mm)
            }
            (
                FeatureKind::AsymmetricChamfer {
                    dist1_mm, dist2_mm, ..
                },
                crate::failure::FitMeasure::ChamferDistance,
            ) => {
                check_val("dist1_mm", *dist1_mm)?;
                check_val("dist2_mm", *dist2_mm)?;
                Ok(match fit.bound {
                    crate::failure::FitBound::AtMost => dist1_mm.max(*dist2_mm),
                    crate::failure::FitBound::AtLeast => dist1_mm.min(*dist2_mm),
                })
            }
            (
                FeatureKind::Shell {
                    thickness_mm,
                    face_thickness_overrides,
                    ..
                },
                crate::failure::FitMeasure::WallThickness,
            ) => {
                check_val("thickness_mm", *thickness_mm)?;
                for &(fid, ov_t) in face_thickness_overrides {
                    check_val(&format!("face_thickness_overrides[{fid}]"), ov_t)?;
                }
                Ok(*thickness_mm)
            }
            _ => Err(format!(
                "Feature #{feature_id} besitzt keinen passenden {:?}-Parameter",
                fit.measure
            )),
        }
    }

    /// Builds a cryptographic & topological [`crate::failure::RepairProvenance`] binding
    /// `(feature_id, measure)` to the current document revision hash and persistent TNP references.
    pub fn build_repair_provenance(
        &self,
        feature_id: FeatureId,
        measure: crate::failure::FitMeasure,
        doc_hash: &crate::evidence::ContentHash,
    ) -> Option<crate::failure::RepairProvenance> {
        let (parameter_name, original_value, tnp_ref_keys) =
            self.extract_repair_binding(feature_id, measure)?;
        Some(crate::failure::RepairProvenance {
            doc_hash: doc_hash.clone(),
            feature_id,
            parameter_name,
            original_value,
            tnp_ref_keys,
        })
    }

    /// Applies a verified [`crate::failure::GeometryFit`] repair bound directly to a single
    /// [`FeatureKind`] (shared single source of truth for committed document repairs AND live
    /// pending-feature previews in Desktop/Web).
    ///
    /// Guarantees every mutated dimension (including variable fillet `radius_end_mm`, asymmetric
    /// chamfer `dist1_mm`/`dist2_mm`, and shell `face_thickness_overrides`) satisfies
    /// `fit.is_satisfied_by(...)` for BOTH `FitBound::AtMost` and `FitBound::AtLeast`, while
    /// preserving already-compliant primary values when only a secondary override/end-radius failed.
    pub fn apply_geometry_fit_to_kind(
        kind: &mut FeatureKind,
        label: &str,
        fit: &crate::failure::GeometryFit,
    ) -> Result<String, String> {
        let Some(target_val) = fit.suggested_repair_value() else {
            return Err(
                "Kein gueltiger grenzwertkonformer Reparaturwert im GeometryFit enthalten".into(),
            );
        };
        if !fit.is_satisfied_by(target_val) {
            return Err(format!(
                "Interner Sicherheitsabbruch: Reparaturwert {} verletzt Grenze {}",
                crate::failure::GeometryFit::format_size_value(target_val),
                fit.format_bound_de()
            ));
        }
        let target_str = crate::failure::GeometryFit::format_size_value(target_val);
        match (kind, fit.measure) {
            (
                FeatureKind::Fillet {
                    radius_mm,
                    radius_end_mm,
                    ..
                },
                crate::failure::FitMeasure::Radius,
            ) => {
                let end_violates = radius_end_mm.is_some_and(|r2| !fit.is_satisfied_by(r2));
                if !fit.is_satisfied_by(*radius_mm) || !end_violates {
                    *radius_mm = target_val;
                }
                if let Some(r2) = radius_end_mm.as_mut() {
                    if !fit.is_satisfied_by(*r2) {
                        *r2 = target_val;
                    }
                }
                Ok(format!(
                    "'{label}': Radius auf {target_str} mm angepasst ({})",
                    fit.format_bound_de()
                ))
            }
            (
                FeatureKind::Chamfer { distance_mm, .. },
                crate::failure::FitMeasure::ChamferDistance,
            ) => {
                *distance_mm = target_val;
                Ok(format!(
                    "'{label}': Fasenabstand auf {target_str} mm angepasst ({})",
                    fit.format_bound_de()
                ))
            }
            (
                FeatureKind::AsymmetricChamfer {
                    dist1_mm, dist2_mm, ..
                },
                crate::failure::FitMeasure::ChamferDistance,
            ) => {
                let d1_orig = *dist1_mm;
                let d2_orig = *dist2_mm;
                let (new_d1, new_d2) = match fit.bound {
                    crate::failure::FitBound::AtMost => {
                        let max_d = d1_orig.max(d2_orig);
                        if d1_orig.is_finite()
                            && d2_orig.is_finite()
                            && max_d.is_finite()
                            && max_d > 1e-12
                            && d1_orig > 0.0
                            && d2_orig > 0.0
                        {
                            let scale = target_val / max_d;
                            let s1 = fit
                                .round_within_bound(d1_orig * scale)
                                .unwrap_or(target_val);
                            let s2 = fit
                                .round_within_bound(d2_orig * scale)
                                .unwrap_or(target_val);
                            (s1, s2)
                        } else {
                            (target_val, target_val)
                        }
                    }
                    crate::failure::FitBound::AtLeast => {
                        let min_d = d1_orig.min(d2_orig);
                        if d1_orig.is_finite()
                            && d2_orig.is_finite()
                            && min_d.is_finite()
                            && min_d > 1e-12
                            && d1_orig > 0.0
                            && d2_orig > 0.0
                        {
                            let scale = (target_val / min_d).max(1.0);
                            let s1 = fit
                                .round_within_bound(d1_orig * scale)
                                .unwrap_or(target_val);
                            let s2 = fit
                                .round_within_bound(d2_orig * scale)
                                .unwrap_or(target_val);
                            (s1, s2)
                        } else {
                            (target_val, target_val)
                        }
                    }
                };
                if !fit.is_satisfied_by(new_d1) || !fit.is_satisfied_by(new_d2) {
                    return Err(format!(
                        "Asymmetrische Fase konnte nicht grenzwertkonform skaliert werden ({})",
                        fit.format_bound_de()
                    ));
                }
                *dist1_mm = new_d1;
                *dist2_mm = new_d2;
                Ok(format!(
                    "'{label}': Fasenabstaende auf {}/{} mm angepasst ({})",
                    crate::failure::GeometryFit::format_size_value(new_d1),
                    crate::failure::GeometryFit::format_size_value(new_d2),
                    fit.format_bound_de()
                ))
            }
            (
                FeatureKind::Shell {
                    thickness_mm,
                    face_thickness_overrides,
                    ..
                },
                crate::failure::FitMeasure::WallThickness,
            ) => {
                let any_override_violates = face_thickness_overrides
                    .iter()
                    .any(|(_, ov_t)| !fit.is_satisfied_by(*ov_t));
                if !fit.is_satisfied_by(*thickness_mm) || !any_override_violates {
                    *thickness_mm = target_val;
                }
                for (_, ov_t) in face_thickness_overrides.iter_mut() {
                    if !fit.is_satisfied_by(*ov_t) {
                        *ov_t = target_val;
                    }
                }
                Ok(format!(
                    "'{label}': Wandstaerke auf {target_str} mm angepasst ({})",
                    fit.format_bound_de()
                ))
            }
            _ => Err(format!(
                "Feature '{label}' unterstuetzt keine automatische {:?}-Reparatur",
                fit.measure
            )),
        }
    }

    /// Applies a [`crate::failure::GeometryFit`] repair bound with **mandatory** cryptographic &
    /// topological [`crate::failure::RepairProvenance`] verification.
    ///
    /// Strictly verifies that the live `PartDocument` SHA-256 hash, target feature ID, parameter
    /// binding, original parameter value, and persistent TNP keys still match the exact revision
    /// that produced the failure report, and rejects equation-driven parameter bindings.
    ///
    /// NOTE: This mutates the parameter only (`BoundConformingUnverified`). For full transactional
    /// commit gated by a live OpenCASCADE B-Rep rebuild, prefer
    /// [`Self::apply_transactional_geometry_fit_repair`] or `command_engine`.
    pub fn apply_verified_geometry_fit_repair(
        &mut self,
        feature_id: FeatureId,
        fit: &crate::failure::GeometryFit,
        expected_provenance: &crate::failure::RepairProvenance,
    ) -> Result<String, String> {
        let live_hash = crate::evidence::ContentHash::from_json(self);
        self.apply_verified_geometry_fit_repair_for_revision(
            feature_id,
            fit,
            expected_provenance,
            &live_hash,
        )
    }

    pub(crate) fn apply_verified_geometry_fit_repair_for_revision(
        &mut self,
        feature_id: FeatureId,
        fit: &crate::failure::GeometryFit,
        expected_provenance: &crate::failure::RepairProvenance,
        live_hash: &crate::evidence::ContentHash,
    ) -> Result<String, String> {
        if expected_provenance.feature_id != feature_id {
            return Err(format!(
                "Reparaturvorschlag gehoert zu Feature #{}, nicht zu Feature #{feature_id}",
                expected_provenance.feature_id
            ));
        }
        if *live_hash != expected_provenance.doc_hash {
            return Err(
                "Reparaturvorschlag veraltet: Das Modell wurde seit der Diagnose geaendert (Dokument-Hash weicht ab) — bitte neu berechnen."
                    .into(),
            );
        }
        let Some((live_param, live_val, live_tnp)) =
            self.extract_repair_binding(feature_id, fit.measure)
        else {
            return Err(format!(
                "Reparaturvorschlag veraltet: Feature #{feature_id} besitzt keinen passenden {:?}-Parameter mehr",
                fit.measure
            ));
        };
        if live_param != expected_provenance.parameter_name
            || (live_val - expected_provenance.original_value).abs() > 1e-9
        {
            return Err(format!(
                "Reparaturvorschlag veraltet: Parameter '{}' hat sich von {:.6} auf {:.6} geaendert",
                expected_provenance.parameter_name, expected_provenance.original_value, live_val
            ));
        }
        if live_tnp != expected_provenance.tnp_ref_keys {
            return Err(
                "Reparaturvorschlag veraltet: Persistente TNP-Referenzen des Features wurden seit der Diagnose geaendert."
                    .into(),
            );
        }

        // Guard against equation-driven parameter bindings that would silently overwrite the repair on rebuild
        let controlled_fields: &[&str] = match fit.measure {
            crate::failure::FitMeasure::Radius => &["radius_mm", "radius_end_mm"],
            crate::failure::FitMeasure::ChamferDistance => &[
                "distance_mm",
                "dist1_mm",
                "distance_1_mm",
                "dist2_mm",
                "distance_2_mm",
            ],
            crate::failure::FitMeasure::WallThickness => &["thickness_mm"],
            _ => &[],
        };
        if let Some(binding) = self
            .parameter_bindings
            .iter()
            .find(|b| b.feature_id == feature_id && controlled_fields.contains(&b.field.as_str()))
        {
            return Err(format!(
                "Feature #{feature_id} wird ueber die Gleichungsbindung '{} = {}' gesteuert — bitte den globalen Parameter anpassen (Ziel: {}).",
                binding.field,
                binding.expr,
                fit.format_bound_de()
            ));
        }

        let Some(node) = self.features.iter_mut().find(|f| f.id == feature_id) else {
            return Err(format!("Feature #{feature_id} nicht gefunden"));
        };
        let label = node.name.clone();
        Self::apply_geometry_fit_to_kind(&mut node.kind, &label, fit)
    }

    /// Transactionally applies a provenance-verified [`crate::failure::GeometryFit`] repair AND
    /// verifies full geometric feasibility via [`crate::failure::GeometryVerificationPolicy::strict`]
    /// on a live speculative OpenCASCADE B-Rep rebuild BEFORE committing any mutation.
    ///
    /// On verification pass, commits BOTH the verified candidate document AND the exact verified
    /// `RebuildCache` + `RebuildOutput` atomically (zero redundant second unverified rebuild).
    pub fn apply_transactional_geometry_fit_repair(
        &mut self,
        feature_id: FeatureId,
        fit: &crate::failure::GeometryFit,
        expected_provenance: &crate::failure::RepairProvenance,
        cache: &mut RebuildCache,
        linear_deflection: f64,
    ) -> Result<(crate::failure::TransactionalRepairOutcome, RebuildOutput), String> {
        if !linear_deflection.is_finite() || linear_deflection <= 0.0 {
            return Err("linear_deflection muss endlich und > 0 sein".into());
        }
        // Validate provenance, parameter bindings, and bound conformance FIRST so rejected/stale
        // repairs NEVER touch or warm the caller's `RebuildCache`!
        let mut candidate = self.clone();
        let summary_de =
            candidate.apply_verified_geometry_fit_repair(feature_id, fit, expected_provenance)?;
        let Some((param_name, _, tnp_ref_keys)) =
            candidate.extract_repair_binding(feature_id, fit.measure)
        else {
            return Err(format!(
                "Repariertes Feature #{feature_id} besitzt keinen passenden {:?}-Parameter",
                fit.measure
            ));
        };
        let attempted_val = candidate.feature_satisfies_geometry_fit(feature_id, fit)?;

        // Capture pre-repair non-target error features on a warm baseline (O(1) on warm hit) so
        // we detect any newly introduced downstream breakage while allowing repairs on parts with
        // unrelated pre-existing errors.
        let mut baseline_non_target_errors = self.cached_error_features(cache, linear_deflection);
        baseline_non_target_errors.remove(&feature_id);

        // Speculative staged rebuild reading warm prefix entries from `cache` with ZERO mutations
        // to `cache` until strict verification succeeds!
        let (build, staged_commit) =
            candidate.rebuild_staged_against_cache(cache, linear_deflection);
        let policy = crate::failure::GeometryVerificationPolicy::strict();
        let verified_vol = match policy.verify_rebuild_for_feature_in_document(
            &candidate,
            &build,
            feature_id,
            &baseline_non_target_errors,
        ) {
            Ok(vol) => vol,
            Err(reason) => {
                return Err(format!(
                    "Geometrie-Reparatur abgebrochen (BoundConformingButInfeasible bei {} {}): {reason} — Originalmodell unveraendert.",
                    crate::failure::GeometryFit::format_size_value(attempted_val),
                    fit.measure.unit()
                ));
            }
        };

        // Atomically commit BOTH verified document AND staged cache delta (preserving cache budget,
        // eviction counters, warm prefix, and unaffected selective caches — zero second rebuild!).
        *self = candidate;
        staged_commit.commit_into(cache);
        let verification = crate::failure::RepairVerificationStatus::GeometricallyVerified {
            verified_value: attempted_val,
            rebuilt_volume_mm3: verified_vol,
        };
        let record = crate::failure::RepairVerificationRecord {
            feature_id,
            parameter_name: param_name,
            tnp_ref_keys,
            verified_value: Some(attempted_val),
            status: verification.clone(),
        };
        let outcome = crate::failure::TransactionalRepairOutcome {
            summary_de,
            verification,
            record,
        };
        Ok((outcome, build))
    }

    /// Evaluates the feature tree sequentially through OpenCASCADE up to the rollback bar.
    /// Repairs a broken/ambiguous topological reference (`MissingReference`, `AmbiguousReference`,
    /// `ReferenceUncertain`) on `feature_id` by re-binding it to newly picked 3D face/edge IDs,
    /// clearing stale geometric signatures and stale TNP history entries so the next rebuild
    /// binds cleanly to the replacement topology.
    pub fn repair_broken_reference(
        &mut self,
        feature_id: FeatureId,
        replacement_face_ids: &[u32],
        replacement_edge_ids: &[u32],
    ) -> Result<String, String> {
        {
            let mut seen_f = HashSet::new();
            for &id in replacement_face_ids {
                if id == 0 {
                    return Err("Ungueltige Ersatz-Flaechen-ID #0 abgelehnt".into());
                }
                if !seen_f.insert(id) {
                    return Err(format!(
                        "Doppelte Ersatz-Flaechen-ID #{id} abgelehnt (eindeutige Auswahl erforderlich)"
                    ));
                }
            }
            let mut seen_e = HashSet::new();
            for &id in replacement_edge_ids {
                if id == 0 {
                    return Err("Ungueltige Ersatz-Kanten-ID #0 abgelehnt".into());
                }
                if !seen_e.insert(id) {
                    return Err(format!(
                        "Doppelte Ersatz-Kanten-ID #{id} abgelehnt (eindeutige Auswahl erforderlich)"
                    ));
                }
            }
        }
        let Some(node) = self.features.iter_mut().find(|f| f.id == feature_id) else {
            return Err(format!("Feature #{feature_id} nicht gefunden"));
        };
        let label = node.name.clone();
        match &mut node.kind {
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
            } => {
                if replacement_edge_ids.is_empty() {
                    return Err("Bitte mindestens 1 Ersatz-Kante im 3D-Viewport waehlen".into());
                }
                *edge_ids = replacement_edge_ids.to_vec();
                edge_signatures.clear();
            }
            FeatureKind::Shell {
                remove_face_ids,
                face_signatures,
                ..
            } => {
                if replacement_face_ids.is_empty() {
                    return Err(
                        "Bitte mindestens 1 Ersatz-Oeffnungsflaeche im 3D-Viewport waehlen".into(),
                    );
                }
                *remove_face_ids = replacement_face_ids.to_vec();
                face_signatures.clear();
            }
            FeatureKind::DeleteFace {
                face_ids,
                face_signatures,
            } => {
                if replacement_face_ids.is_empty() {
                    return Err("Bitte mindestens 1 Ersatz-Flaeche im 3D-Viewport waehlen".into());
                }
                *face_ids = replacement_face_ids.to_vec();
                face_signatures.clear();
            }
            FeatureKind::EditRecognizedHole {
                classification,
                wall_face_ids,
                bottom_face_ids,
                wall_face_signatures,
                bottom_face_signatures,
                ..
            } => {
                if *classification == HoleClassification::BlindFlat {
                    if replacement_face_ids.len() < 2 {
                        return Err(
                            "Bitte Wandflaeche(n) und Bodenflaeche (mindestens 2 Flaechen) fuer Sackloch-Bearbeitung waehlen"
                                .into(),
                        );
                    }
                    let split_at = replacement_face_ids.len() - 1;
                    *wall_face_ids = replacement_face_ids[..split_at].to_vec();
                    *bottom_face_ids = replacement_face_ids[split_at..].to_vec();
                } else {
                    if replacement_face_ids.is_empty() {
                        return Err(
                            "Bitte mindestens 1 Bohrungswand-Flaeche im 3D-Viewport waehlen".into(),
                        );
                    }
                    *wall_face_ids = replacement_face_ids.to_vec();
                    bottom_face_ids.clear();
                }
                wall_face_signatures.clear();
                bottom_face_signatures.clear();
            }
            FeatureKind::SketchOnFace {
                face_id,
                face_signature,
                ..
            } => {
                let Some(&fid) = replacement_face_ids.first() else {
                    return Err("Bitte 1 Ersatz-Flaeche im 3D-Viewport waehlen".into());
                };
                *face_id = fid;
                *face_signature = FaceSignature::default();
            }
            FeatureKind::TextEngrave {
                face_id,
                face_signature,
                ..
            } => {
                let Some(&fid) = replacement_face_ids.first() else {
                    return Err("Bitte 1 Ersatz-Flaeche im 3D-Viewport waehlen".into());
                };
                *face_id = Some(fid);
                *face_signature = None;
            }
            FeatureKind::BoundaryPatchG2 {
                support_face_id,
                support_face_signature,
                boundary_ref,
                ..
            } => {
                let mut rebound = false;
                if let Some(&fid) = replacement_face_ids.first() {
                    if support_face_id.is_some() || support_face_signature.is_some() {
                        *support_face_id = Some(fid);
                        *support_face_signature = None;
                        rebound = true;
                    } else if let Some(SurfaceProfileRef::FaceOuterLoop {
                        face_id,
                        face_signature,
                        ..
                    }) = boundary_ref.as_mut()
                    {
                        *face_id = fid;
                        *face_signature = None;
                        rebound = true;
                    } else {
                        *support_face_id = Some(fid);
                        *support_face_signature = None;
                        rebound = true;
                    }
                }
                if !replacement_edge_ids.is_empty() {
                    if let Some(SurfaceProfileRef::EdgeChain {
                        edge_ids,
                        edge_signatures,
                        ..
                    }) = boundary_ref.as_mut()
                    {
                        *edge_ids = replacement_edge_ids.to_vec();
                        edge_signatures.clear();
                        rebound = true;
                    }
                }
                if !rebound {
                    return Err(
                        "Bitte 1 Ersatz-Flaeche oder Kantenkette im 3D-Viewport waehlen".into(),
                    );
                }
            }
            FeatureKind::FillPatch {
                boundary_ref: Some(bref),
                ..
            } => match bref {
                SurfaceProfileRef::FaceOuterLoop {
                    face_id,
                    face_signature,
                    ..
                } => {
                    let Some(&fid) = replacement_face_ids.first() else {
                        return Err(
                            "Bitte 1 Ersatz-Flaeche fuer FillPatch im 3D-Viewport waehlen".into(),
                        );
                    };
                    *face_id = fid;
                    *face_signature = None;
                }
                SurfaceProfileRef::EdgeChain {
                    edge_ids,
                    edge_signatures,
                    ..
                } => {
                    if replacement_edge_ids.is_empty() {
                        return Err(
                            "Bitte Ersatz-Kanten fuer FillPatch im 3D-Viewport waehlen".into()
                        );
                    }
                    *edge_ids = replacement_edge_ids.to_vec();
                    edge_signatures.clear();
                }
                _ => {
                    return Err(format!(
                        "Feature '{}' besitzt keine reparierbare Flaechen-/Kantenreferenz",
                        label
                    ));
                }
            },
            FeatureKind::RefPlane {
                definition: Some(def),
                ..
            } => match def {
                RefPlaneDef::ParallelToFace {
                    face_id,
                    face_signature,
                    ..
                }
                | RefPlaneDef::TangentToCylinder {
                    face_id,
                    face_signature,
                    ..
                } => {
                    let Some(&fid) = replacement_face_ids.first() else {
                        return Err("Bitte 1 Ersatz-Flaeche im 3D-Viewport waehlen".into());
                    };
                    *face_id = fid;
                    *face_signature = FaceSignature::default();
                }
                RefPlaneDef::MidplaneBetweenFaces {
                    face1_id,
                    face1_signature,
                    face2_id,
                    face2_signature,
                } => {
                    if replacement_face_ids.len() < 2 {
                        return Err(
                            "Bitte 2 Ersatz-Flaechen fuer Mittelebene im 3D-Viewport waehlen"
                                .into(),
                        );
                    }
                    *face1_id = replacement_face_ids[0];
                    *face2_id = replacement_face_ids[1];
                    *face1_signature = FaceSignature::default();
                    *face2_signature = FaceSignature::default();
                }
                _ => {
                    return Err(format!(
                        "Bezugsebene '{}' besitzt keine reparierbare Flaechenreferenz",
                        label
                    ));
                }
            },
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
            } => {
                let Some(&fid) = replacement_face_ids.first() else {
                    return Err("Bitte 1 Ersatz-Flaeche im 3D-Viewport waehlen".into());
                };
                *face_id = fid;
                *face_signature = None;
            }
            _ => {
                return Err(format!(
                    "Feature '{}' besitzt keine reparierbare Flaechen-/Kantenreferenz",
                    label
                ));
            }
        }
        self.tnp_face_refs.remove(&feature_id);
        self.tnp_edge_refs.remove(&feature_id);
        Ok(format!(
            "TNP-Referenz fuer '{}' neu gebunden ({} Flaechen, {} Kanten)",
            label,
            replacement_face_ids.len(),
            replacement_edge_ids.len()
        ))
    }

    /// Strict transactional TNP reference repair used by
    /// [`crate::command_engine::DomainCommand::RepairTnpReference`].
    ///
    /// Guarantees:
    /// 1. Rejects zero (`0`), duplicate, missing, or count-mismatched replacement IDs.
    /// 2. Rebuilds the exact upstream pre-`feature_id` solid (`rollback_count = Some(idx)`).
    /// 3. Verifies EVERY replacement face/edge ID exists unambiguously (`ExactOne` 1-to-1 bijection)
    ///    in BOTH `pre_out.mesh` AND `pre_out.tnp_registry`.
    /// 4. Atomically binds exact upstream [`FaceSignature`]/[`EdgeSignature`] AND persistent
    ///    [`crate::tnp::TnpFaceKey`]/[`crate::tnp::TnpEdgeKey`] descriptors (returning bound key labels).
    pub fn repair_broken_reference_strict(
        &mut self,
        feature_id: FeatureId,
        replacement_face_ids: &[u32],
        replacement_edge_ids: &[u32],
        deflection_mm: f64,
    ) -> Result<(String, Vec<String>), String> {
        if !deflection_mm.is_finite() || deflection_mm <= 0.0 {
            return Err("deflection_mm muss endlich und > 0 sein".into());
        }
        let mut seen_f = HashSet::new();
        for &id in replacement_face_ids {
            if id == 0 {
                return Err("Ungueltige Ersatz-Flaechen-ID #0 abgelehnt".into());
            }
            if !seen_f.insert(id) {
                return Err(format!(
                    "Doppelte Ersatz-Flaechen-ID #{id} abgelehnt (eindeutige Auswahl erforderlich)"
                ));
            }
        }
        let mut seen_e = HashSet::new();
        for &id in replacement_edge_ids {
            if id == 0 {
                return Err("Ungueltige Ersatz-Kanten-ID #0 abgelehnt".into());
            }
            if !seen_e.insert(id) {
                return Err(format!(
                    "Doppelte Ersatz-Kanten-ID #{id} abgelehnt (eindeutige Auswahl erforderlich)"
                ));
            }
        }
        let Some(idx_of_fid) = self.features.iter().position(|f| f.id == feature_id) else {
            return Err(format!("Feature #{feature_id} nicht gefunden"));
        };
        if self.features[idx_of_fid].suppressed {
            return Err(format!(
                "TNP-Reparatur abgelehnt: Feature #{feature_id} ist unterdrueckt"
            ));
        }
        if self.rollback_count.is_some_and(|rc| idx_of_fid >= rc) {
            return Err(format!(
                "TNP-Reparatur abgelehnt: Feature #{feature_id} liegt hinter der Rollback-Leiste"
            ));
        }

        let mut pre_doc = self.clone();
        pre_doc.rollback_count = Some(idx_of_fid);
        let pre_out = pre_doc.rebuild(deflection_mm);
        if pre_out.solid.is_none() {
            return Err(format!(
                "TNP-Reparatur abgelehnt: Kein gueltiger Upstream-B-Rep-Koerper vor Feature #{feature_id} vorhanden"
            ));
        }

        let verify_upstream_face = |fid: u32| -> Result<(FaceSignature, String), String> {
            let Some(mf) = pre_out.mesh.faces.iter().find(|f| f.id == fid) else {
                return Err(format!(
                    "Ersatz-Flaeche #{fid} existiert nicht im Upstream-Koerper vor Feature #{feature_id}"
                ));
            };
            let Some(key) = pre_out.tnp_registry.face_id_to_key.get(&fid) else {
                return Err(format!(
                    "Ersatz-Flaeche #{fid} besitzt keinen persistenten TNP-Schluessel im Upstream-Koerper"
                ));
            };
            let exact_one = pre_out
                .tnp_registry
                .key_to_face_ids
                .get(key)
                .is_some_and(|ids| ids.len() == 1 && ids[0] == fid);
            if !exact_one {
                return Err(format!(
                    "Ersatz-Flaeche #{fid} ist im Upstream-TNP-Register mehrdeutig (kein ExactOne-Schluessel)"
                ));
            }
            let key_lbl = format!(
                "F:{}:{:?}:{}:{}",
                key.feature_id, key.role, key.local_index, key.split_index
            );
            Ok((FaceSignature::from(mf), key_lbl))
        };

        let verify_upstream_edge = |eid: u32| -> Result<(EdgeSignature, String), String> {
            let Some(me) = pre_out.mesh.edges.iter().find(|e| e.id == eid) else {
                return Err(format!(
                    "Ersatz-Kante #{eid} existiert nicht im Upstream-Koerper vor Feature #{feature_id}"
                ));
            };
            let Some(key) = pre_out.tnp_registry.edge_id_to_key.get(&eid) else {
                return Err(format!(
                    "Ersatz-Kante #{eid} besitzt keinen persistenten TNP-Schluessel im Upstream-Koerper"
                ));
            };
            let exact_one = pre_out
                .tnp_registry
                .key_to_edge_ids
                .get(key)
                .is_some_and(|ids| ids.len() == 1 && ids[0] == eid);
            if !exact_one {
                return Err(format!(
                    "Ersatz-Kante #{eid} ist im Upstream-TNP-Register mehrdeutig (kein ExactOne-Schluessel)"
                ));
            }
            let key_lbl = format!(
                "E:({}:{:?}:{}:{})-({}:{:?}:{}:{}):{}",
                key.face_a.feature_id,
                key.face_a.role,
                key.face_a.local_index,
                key.face_a.split_index,
                key.face_b.feature_id,
                key.face_b.role,
                key.face_b.local_index,
                key.face_b.split_index,
                key.intersection_index
            );
            Ok((EdgeSignature::from(me), key_lbl))
        };

        let mut bound_key_labels: Vec<String> = Vec::new();
        let mut expected_face_keys = 0usize;
        let mut expected_edge_keys = 0usize;
        let label = self.features[idx_of_fid].name.clone();

        match &mut self.features[idx_of_fid].kind {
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
            } => {
                if replacement_edge_ids.is_empty() {
                    return Err(
                        "Bitte mindestens 1 Ersatz-Kante im Upstream-Koerper waehlen".into(),
                    );
                }
                let mut sigs = Vec::with_capacity(replacement_edge_ids.len());
                for &eid in replacement_edge_ids {
                    let (sig, klbl) = verify_upstream_edge(eid)?;
                    sigs.push(sig);
                    bound_key_labels.push(klbl);
                }
                *edge_ids = replacement_edge_ids.to_vec();
                *edge_signatures = sigs;
                expected_edge_keys = replacement_edge_ids.len();
            }
            FeatureKind::Shell {
                remove_face_ids,
                face_signatures,
                ..
            } => {
                if replacement_face_ids.is_empty() {
                    return Err(
                        "Bitte mindestens 1 Ersatz-Oeffnungsflaeche im Upstream-Koerper waehlen"
                            .into(),
                    );
                }
                let mut sigs = Vec::with_capacity(replacement_face_ids.len());
                for &fid in replacement_face_ids {
                    let (sig, klbl) = verify_upstream_face(fid)?;
                    sigs.push(sig);
                    bound_key_labels.push(klbl);
                }
                *remove_face_ids = replacement_face_ids.to_vec();
                *face_signatures = sigs;
                expected_face_keys = replacement_face_ids.len();
            }
            FeatureKind::DeleteFace {
                face_ids,
                face_signatures,
            } => {
                if replacement_face_ids.is_empty() {
                    return Err(
                        "Bitte mindestens 1 Ersatz-Flaeche im Upstream-Koerper waehlen".into(),
                    );
                }
                let mut sigs = Vec::with_capacity(replacement_face_ids.len());
                for &fid in replacement_face_ids {
                    let (sig, klbl) = verify_upstream_face(fid)?;
                    sigs.push(sig);
                    bound_key_labels.push(klbl);
                }
                *face_ids = replacement_face_ids.to_vec();
                *face_signatures = sigs;
                expected_face_keys = replacement_face_ids.len();
            }
            FeatureKind::EditRecognizedHole {
                classification,
                wall_face_ids,
                bottom_face_ids,
                wall_face_signatures,
                bottom_face_signatures,
                ..
            } => {
                if *classification == HoleClassification::BlindFlat {
                    if replacement_face_ids.len() < 2 {
                        return Err(
                            "Bitte Wandflaeche(n) und Bodenflaeche (mindestens 2 Flaechen) im Upstream-Koerper waehlen"
                                .into(),
                        );
                    }
                    let mut sigs = Vec::with_capacity(replacement_face_ids.len());
                    for &fid in replacement_face_ids {
                        let (sig, klbl) = verify_upstream_face(fid)?;
                        sigs.push(sig);
                        bound_key_labels.push(klbl);
                    }
                    let split_at = replacement_face_ids.len() - 1;
                    *wall_face_ids = replacement_face_ids[..split_at].to_vec();
                    *bottom_face_ids = replacement_face_ids[split_at..].to_vec();
                    *wall_face_signatures = sigs[..split_at].to_vec();
                    *bottom_face_signatures = sigs[split_at..].to_vec();
                    expected_face_keys = replacement_face_ids.len();
                } else {
                    if replacement_face_ids.is_empty() {
                        return Err(
                            "Bitte mindestens 1 Bohrungswand-Flaeche im Upstream-Koerper waehlen"
                                .into(),
                        );
                    }
                    let mut sigs = Vec::with_capacity(replacement_face_ids.len());
                    for &fid in replacement_face_ids {
                        let (sig, klbl) = verify_upstream_face(fid)?;
                        sigs.push(sig);
                        bound_key_labels.push(klbl);
                    }
                    *wall_face_ids = replacement_face_ids.to_vec();
                    bottom_face_ids.clear();
                    *wall_face_signatures = sigs;
                    bottom_face_signatures.clear();
                    expected_face_keys = replacement_face_ids.len();
                }
            }
            FeatureKind::SketchOnFace {
                face_id,
                face_signature,
                ..
            } => {
                if replacement_face_ids.len() != 1 {
                    return Err(
                        "Bitte exakt 1 eindeutige Ersatz-Flaeche fuer SketchOnFace waehlen".into(),
                    );
                }
                let fid = replacement_face_ids[0];
                let (sig, klbl) = verify_upstream_face(fid)?;
                *face_id = fid;
                *face_signature = sig;
                bound_key_labels.push(klbl);
                expected_face_keys = 1;
            }
            FeatureKind::TextEngrave {
                face_id,
                face_signature,
                ..
            } => {
                if replacement_face_ids.len() != 1 {
                    return Err(
                        "Bitte exakt 1 eindeutige Ersatz-Flaeche fuer TextEngrave waehlen".into(),
                    );
                }
                let fid = replacement_face_ids[0];
                let (sig, klbl) = verify_upstream_face(fid)?;
                *face_id = Some(fid);
                *face_signature = Some(sig);
                bound_key_labels.push(klbl);
                expected_face_keys = 1;
            }
            FeatureKind::BoundaryPatchG2 {
                support_face_id,
                support_face_signature,
                boundary_ref,
                ..
            } => {
                let has_support = support_face_id.is_some() || support_face_signature.is_some();
                let boundary_is_face =
                    matches!(boundary_ref, Some(SurfaceProfileRef::FaceOuterLoop { .. }));
                let boundary_is_edges =
                    matches!(boundary_ref, Some(SurfaceProfileRef::EdgeChain { .. }));

                if has_support || (!boundary_is_face && !boundary_is_edges) {
                    if replacement_face_ids.is_empty() && !boundary_is_edges {
                        return Err(
                            "Bitte exakt 1 eindeutige Ersatz-Flaeche fuer BoundaryPatchG2 waehlen"
                                .into(),
                        );
                    }
                    if !replacement_face_ids.is_empty() {
                        if replacement_face_ids.len() != 1
                            && !(has_support && boundary_is_face && replacement_face_ids.len() == 2)
                        {
                            return Err(
                                "Bitte exakt 1 eindeutige Ersatz-Flaeche fuer BoundaryPatchG2 waehlen"
                                    .into(),
                            );
                        }
                        let fid = replacement_face_ids[0];
                        let (sig, klbl) = verify_upstream_face(fid)?;
                        *support_face_id = Some(fid);
                        *support_face_signature = Some(sig);
                        bound_key_labels.push(klbl);
                        expected_face_keys += 1;
                        if replacement_face_ids.len() == 2 {
                            if let Some(SurfaceProfileRef::FaceOuterLoop {
                                face_id,
                                face_signature,
                                ..
                            }) = boundary_ref.as_mut()
                            {
                                let bfid = replacement_face_ids[1];
                                let (bsig, bklbl) = verify_upstream_face(bfid)?;
                                *face_id = bfid;
                                *face_signature = Some(bsig);
                                bound_key_labels.push(bklbl);
                                expected_face_keys += 1;
                            }
                        } else if boundary_is_face {
                            // Keep existing boundary face key count consistent
                            expected_face_keys += 1;
                        }
                    } else if has_support {
                        expected_face_keys += 1;
                    }
                } else if boundary_is_face {
                    if replacement_face_ids.len() != 1 {
                        return Err(
                            "Bitte exakt 1 eindeutige Ersatz-Flaeche fuer BoundaryPatchG2-Randkontur waehlen"
                                .into(),
                        );
                    }
                    if let Some(SurfaceProfileRef::FaceOuterLoop {
                        face_id,
                        face_signature,
                        ..
                    }) = boundary_ref.as_mut()
                    {
                        let fid = replacement_face_ids[0];
                        let (sig, klbl) = verify_upstream_face(fid)?;
                        *face_id = fid;
                        *face_signature = Some(sig);
                        bound_key_labels.push(klbl);
                        expected_face_keys = 1;
                    }
                }

                if boundary_is_edges {
                    if !replacement_edge_ids.is_empty() {
                        let mut sigs = Vec::with_capacity(replacement_edge_ids.len());
                        for &eid in replacement_edge_ids {
                            let (sig, klbl) = verify_upstream_edge(eid)?;
                            sigs.push(sig);
                            bound_key_labels.push(klbl);
                        }
                        if let Some(SurfaceProfileRef::EdgeChain {
                            edge_ids,
                            edge_signatures,
                            ..
                        }) = boundary_ref.as_mut()
                        {
                            *edge_ids = replacement_edge_ids.to_vec();
                            *edge_signatures = sigs;
                        }
                        expected_edge_keys = replacement_edge_ids.len();
                    } else if let Some(SurfaceProfileRef::EdgeChain { edge_ids, .. }) =
                        boundary_ref.as_ref()
                    {
                        expected_edge_keys = edge_ids.len();
                    }
                }
            }
            FeatureKind::FillPatch {
                boundary_ref: Some(bref),
                ..
            } => match bref {
                SurfaceProfileRef::FaceOuterLoop {
                    face_id,
                    face_signature,
                    ..
                } => {
                    if replacement_face_ids.len() != 1 {
                        return Err(
                            "Bitte exakt 1 eindeutige Ersatz-Flaeche fuer FillPatch waehlen".into(),
                        );
                    }
                    let fid = replacement_face_ids[0];
                    let (sig, klbl) = verify_upstream_face(fid)?;
                    *face_id = fid;
                    *face_signature = Some(sig);
                    bound_key_labels.push(klbl);
                    expected_face_keys = 1;
                }
                SurfaceProfileRef::EdgeChain {
                    edge_ids,
                    edge_signatures,
                    ..
                } => {
                    if replacement_edge_ids.is_empty() {
                        return Err(
                            "Bitte mindestens 1 Ersatz-Kante fuer FillPatch im Upstream-Koerper waehlen"
                                .into(),
                        );
                    }
                    let mut sigs = Vec::with_capacity(replacement_edge_ids.len());
                    for &eid in replacement_edge_ids {
                        let (sig, klbl) = verify_upstream_edge(eid)?;
                        sigs.push(sig);
                        bound_key_labels.push(klbl);
                    }
                    *edge_ids = replacement_edge_ids.to_vec();
                    *edge_signatures = sigs;
                    expected_edge_keys = replacement_edge_ids.len();
                }
                _ => {
                    return Err(format!(
                        "Feature '{}' besitzt keine reparierbare Flaechen-/Kantenreferenz",
                        label
                    ));
                }
            },
            FeatureKind::RefPlane {
                definition: Some(def),
                ..
            } => match def {
                RefPlaneDef::ParallelToFace {
                    face_id,
                    face_signature,
                    ..
                }
                | RefPlaneDef::TangentToCylinder {
                    face_id,
                    face_signature,
                    ..
                } => {
                    if replacement_face_ids.len() != 1 {
                        return Err(
                            "Bitte exakt 1 eindeutige Ersatz-Flaeche fuer Bezugsebene waehlen"
                                .into(),
                        );
                    }
                    let fid = replacement_face_ids[0];
                    let (sig, klbl) = verify_upstream_face(fid)?;
                    *face_id = fid;
                    *face_signature = sig;
                    bound_key_labels.push(klbl);
                    expected_face_keys = 1;
                }
                RefPlaneDef::MidplaneBetweenFaces {
                    face1_id,
                    face1_signature,
                    face2_id,
                    face2_signature,
                } => {
                    if replacement_face_ids.len() != 2 {
                        return Err(
                            "Bitte exakt 2 eindeutige Ersatz-Flaechen fuer Mittelebene waehlen"
                                .into(),
                        );
                    }
                    let (sig1, klbl1) = verify_upstream_face(replacement_face_ids[0])?;
                    let (sig2, klbl2) = verify_upstream_face(replacement_face_ids[1])?;
                    *face1_id = replacement_face_ids[0];
                    *face2_id = replacement_face_ids[1];
                    *face1_signature = sig1;
                    *face2_signature = sig2;
                    bound_key_labels.push(klbl1);
                    bound_key_labels.push(klbl2);
                    expected_face_keys = 2;
                }
                _ => {
                    return Err(format!(
                        "Bezugsebene '{}' besitzt keine reparierbare Flaechenreferenz",
                        label
                    ));
                }
            },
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
            } => {
                if replacement_face_ids.len() != 1 {
                    return Err("Bitte exakt 1 eindeutige Ersatz-Flaeche waehlen".into());
                }
                let fid = replacement_face_ids[0];
                let (sig, klbl) = verify_upstream_face(fid)?;
                *face_id = fid;
                *face_signature = Some(sig);
                bound_key_labels.push(klbl);
                expected_face_keys = 1;
            }
            _ => {
                return Err(format!(
                    "Feature '{}' besitzt keine reparierbare Flaechen-/Kantenreferenz",
                    label
                ));
            }
        }

        self.tnp_face_refs.remove(&feature_id);
        self.tnp_edge_refs.remove(&feature_id);
        self.auto_bind_tnp_for_feature(feature_id, &pre_out.tnp_registry);

        let bound_faces_actual = self.tnp_face_refs.get(&feature_id).map_or(0, |v| v.len());
        let bound_edges_actual = self.tnp_edge_refs.get(&feature_id).map_or(0, |v| v.len());
        if expected_face_keys > 0 && bound_faces_actual < expected_face_keys {
            return Err(format!(
                "TNP-Bindung unvollstaendig fuer '{}': {bound_faces_actual}/{expected_face_keys} Flaechen-Schluessel gebunden",
                label
            ));
        }
        if expected_edge_keys > 0 && bound_edges_actual < expected_edge_keys {
            return Err(format!(
                "TNP-Bindung unvollstaendig fuer '{}': {bound_edges_actual}/{expected_edge_keys} Kanten-Schluessel gebunden",
                label
            ));
        }

        let summary = format!(
            "TNP-Referenz fuer '{}' strikt & eindeutig neu gebunden ({} Flaechen, {} Kanten, {} TNP-Schluessel)",
            label,
            expected_face_keys,
            expected_edge_keys,
            bound_key_labels.len()
        );
        Ok((summary, bound_key_labels))
    }
}
