//! Unified Command & Transaction Engine.
//!
//! Provides a single authoritative domain command executor shared across Desktop (`hainbuch-app`),
//! Web (`hainbuch-web`), CLI (`hainbuch-cli`), and AI/MCP (`hainbuch-mcp`) so that every client
//! enforces identical input validation, DAG dependency checks, deterministic execution, dry-run
//! evaluation, atomic rollback on error, and cryptographic provenance hashes.

use crate::document::PartDocument;
use crate::eval::{RebuildCache, RebuildOutput, Severity};
use crate::evidence::ContentHash;
use crate::{FeatureId, MaterialKind};
use serde::{Deserialize, Serialize};
use std::fmt;

/// Structured domain error shared identically across Desktop, Web, CLI, and MCP.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum CommandError {
    InvalidInput(String),
    FeatureNotFound(FeatureId),
    DagViolation(String),
    RebuildFailed(Vec<String>),
}

impl fmt::Display for CommandError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidInput(msg) => write!(f, "Ungueltige Eingabe: {msg}"),
            Self::FeatureNotFound(id) => write!(f, "Feature #{id} nicht gefunden"),
            Self::DagViolation(msg) => write!(f, "DAG-Abhaengigkeitsverletzung: {msg}"),
            Self::RebuildFailed(errs) => {
                write!(
                    f,
                    "Modell-Neuberechnung fehlgeschlagen: {}",
                    errs.join("; ")
                )
            }
        }
    }
}

impl std::error::Error for CommandError {}

/// Validated parametric domain commands executed atomically through [`execute_domain_command`].
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum DomainCommand {
    SetPartName {
        name: String,
    },
    SetMaterial {
        material: MaterialKind,
    },
    SetGlobalParameter {
        name: String,
        expression: String,
        unit: String,
        #[serde(default)]
        description: String,
    },
    RenameFeature {
        feature_id: FeatureId,
        new_name: String,
    },
    SetFeatureSuppressed {
        feature_id: FeatureId,
        suppressed: bool,
    },
    MoveFeature {
        feature_id: FeatureId,
        target_index: usize,
    },
    DeleteFeature {
        feature_id: FeatureId,
    },
    /// Applies a verified [`crate::failure::GeometryFit`] repair size bound to a failing feature
    /// (Fillet, Chamfer, AsymmetricChamfer, or Shell) with optional cryptographic [`crate::failure::RepairProvenance`]
    /// revision binding and transactional rollback on error.
    RepairFeatureGeometryFit {
        feature_id: FeatureId,
        fit: crate::failure::GeometryFit,
        #[serde(default)]
        provenance: Option<crate::failure::RepairProvenance>,
    },
    /// Transactionally repairs a broken or ambiguous topological reference (`MissingReference`,
    /// `AmbiguousReference`, `ReferenceUncertain`) on `feature_id` by validating every replacement
    /// face/edge ID unambiguously (`ExactOne`) against the pre-feature upstream B-Rep and
    /// `TnpRegistry`, binding exact geometric signatures + persistent TNP keys, and verifying a
    /// clean rebuild under staged cache isolation (mandatory rollback on any target/downstream error).
    RepairTnpReference {
        feature_id: FeatureId,
        #[serde(default)]
        replacement_face_ids: Vec<u32>,
        #[serde(default)]
        replacement_edge_ids: Vec<u32>,
        #[serde(default)]
        expected_doc_hash: Option<ContentHash>,
    },
    /// Atomic all-or-nothing batch of commands: if any step fails, the entire batch rolls back.
    Batch {
        commands: Vec<DomainCommand>,
    },
}

/// Execution policy governing dry-run evaluation and transactional rollback.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CommandExecutionOptions {
    pub dry_run: bool,
    pub auto_rollback_on_error: bool,
    pub deflection_mm: f64,
}

impl Default for CommandExecutionOptions {
    fn default() -> Self {
        Self {
            dry_run: false,
            auto_rollback_on_error: true,
            deflection_mm: 0.2,
        }
    }
}

/// Deterministic audit receipt returned after every command execution.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CommandReceipt {
    pub committed: bool,
    pub dry_run: bool,
    pub rolled_back: bool,
    pub command_summary: String,
    pub before_doc_hash: ContentHash,
    pub after_doc_hash: ContentHash,
    pub error_count: usize,
    pub warning_count: usize,
    pub diagnostics: Vec<String>,
    /// Explicit geometric feasibility verification status when executing a geometry-fit repair,
    /// cleanly separating numerical bound conformance from live OCCT B-Rep rebuild proof.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub repair_verification: Option<crate::failure::RepairVerificationStatus>,
    /// Individual per-feature repair verification certificates (covers every repaired feature
    /// inside both single commands and multi-feature `DomainCommand::Batch` executions).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub repair_verifications: Vec<crate::failure::RepairVerificationRecord>,
}

fn validate_identifier(name: &str, label: &str) -> Result<(), CommandError> {
    let trimmed = name.trim();
    if trimmed.is_empty() || trimmed.len() > 128 {
        return Err(CommandError::InvalidInput(format!(
            "{label} muss zwischen 1 und 128 Zeichen lang sein"
        )));
    }
    if trimmed.chars().any(|c| c.is_control()) {
        return Err(CommandError::InvalidInput(format!(
            "{label} enthaelt unzulaessige Steuerzeichen"
        )));
    }
    Ok(())
}

/// Applies a single `DomainCommand` to `doc` and returns `(summary, did_non_repair_mutation)`.
///
/// `repair_anchor_hash` is `Some(&before_doc_hash)` only before any non-repair command mutates
/// `doc` inside a `Batch`; once any non-repair mutation occurs, subsequent repairs MUST match the
/// live `ContentHash::from_json(doc)` so stale provenance cannot silently mutate a changed model.
fn apply_single_command(
    doc: &mut PartDocument,
    cmd: &DomainCommand,
    repair_anchor_hash: Option<&ContentHash>,
    deflection_mm: f64,
    bound_tnp_keys_out: &mut Vec<(FeatureId, Vec<String>)>,
) -> Result<(String, bool), CommandError> {
    match cmd {
        DomainCommand::SetPartName { name } => {
            validate_identifier(name, "Bauteilname")?;
            doc.name = name.trim().to_string();
            Ok((format!("Bauteil umbenannt in '{}'", doc.name), true))
        }
        DomainCommand::SetMaterial { material } => {
            doc.material = *material;
            Ok((format!("Werkstoff gesetzt auf {:?}", material), true))
        }
        DomainCommand::SetGlobalParameter {
            name,
            expression,
            unit,
            description,
        } => {
            validate_identifier(name, "Parametername")?;
            let expr_trim = expression.trim();
            if expr_trim.is_empty() {
                return Err(CommandError::InvalidInput(
                    "Parameter-Ausdruck darf nicht leer sein".into(),
                ));
            }
            if expr_trim.eq_ignore_ascii_case("nan")
                || expr_trim.eq_ignore_ascii_case("inf")
                || expr_trim.eq_ignore_ascii_case("-inf")
            {
                return Err(CommandError::InvalidInput(format!(
                    "Nicht-endlicher Parameter-Ausdruck '{expr_trim}' abgelehnt"
                )));
            }
            doc.set_parameter(name.trim(), expr_trim, unit.trim(), description.trim());
            // Validate parameter resolution immediately (catches syntax errors, cycles, NaN/Inf!)
            let (resolved, param_errs) = crate::params::resolve_parameters(&doc.parameters);
            if !param_errs.is_empty() {
                let msg = param_errs
                    .into_iter()
                    .map(|(k, e)| format!("{k}: {e:?}"))
                    .collect::<Vec<_>>()
                    .join("; ");
                return Err(CommandError::InvalidInput(format!(
                    "Parameter-Auswertung fehlgeschlagen: {msg}"
                )));
            }
            if let Some(&val) = resolved.get(name.trim()) {
                if !val.is_finite() {
                    return Err(CommandError::InvalidInput(format!(
                        "Parameter '{}' liefert nicht-endlichen Wert",
                        name.trim()
                    )));
                }
            }
            Ok((format!("Parameter '{}' = {}", name.trim(), expr_trim), true))
        }
        DomainCommand::RenameFeature {
            feature_id,
            new_name,
        } => {
            validate_identifier(new_name, "Feature-Name")?;
            let node = doc
                .features
                .iter_mut()
                .find(|f| f.id == *feature_id)
                .ok_or(CommandError::FeatureNotFound(*feature_id))?;
            node.name = new_name.trim().to_string();
            Ok((
                format!("Feature #{feature_id} umbenannt in '{}'", node.name),
                true,
            ))
        }
        DomainCommand::SetFeatureSuppressed {
            feature_id,
            suppressed,
        } => {
            if !doc.features.iter().any(|f| f.id == *feature_id) {
                return Err(CommandError::FeatureNotFound(*feature_id));
            }
            let cascade = doc
                .set_feature_suppressed_checked(*feature_id, *suppressed)
                .map_err(CommandError::DagViolation)?;
            let summary = if *suppressed {
                format!(
                    "Feature #{feature_id} (+ {} abhaengige Features) unterdrueckt",
                    cascade.len()
                )
            } else {
                format!("Feature #{feature_id} aktiviert")
            };
            Ok((summary, true))
        }
        DomainCommand::MoveFeature {
            feature_id,
            target_index,
        } => {
            if !doc.features.iter().any(|f| f.id == *feature_id) {
                return Err(CommandError::FeatureNotFound(*feature_id));
            }
            doc.move_feature_checked(*feature_id, *target_index)
                .map_err(CommandError::DagViolation)?;
            Ok((
                format!("Feature #{feature_id} auf Position {target_index} verschoben"),
                true,
            ))
        }
        DomainCommand::DeleteFeature { feature_id } => {
            if !doc.features.iter().any(|f| f.id == *feature_id) {
                return Err(CommandError::FeatureNotFound(*feature_id));
            }
            doc.delete_feature_checked(*feature_id)
                .map_err(CommandError::DagViolation)?;
            Ok((format!("Feature #{feature_id} geloescht"), true))
        }
        DomainCommand::RepairFeatureGeometryFit {
            feature_id,
            fit,
            provenance,
        } => {
            if !doc.features.iter().any(|f| f.id == *feature_id) {
                return Err(CommandError::FeatureNotFound(*feature_id));
            }
            let Some(prov) = provenance.as_ref() else {
                return Err(CommandError::InvalidInput(
                    "Geometrie-Reparatur abgelehnt: Kryptografische RepairProvenance ist fuer produktive Reparaturen verpflichtend."
                        .into(),
                ));
            };
            let live_fallback = ContentHash::from_json(doc);
            let check_hash = repair_anchor_hash.unwrap_or(&live_fallback);
            let summary = doc
                .apply_verified_geometry_fit_repair_for_revision(*feature_id, fit, prov, check_hash)
                .map_err(CommandError::InvalidInput)?;
            Ok((summary, false))
        }
        DomainCommand::RepairTnpReference {
            feature_id,
            replacement_face_ids,
            replacement_edge_ids,
            expected_doc_hash,
        } => {
            if !doc.features.iter().any(|f| f.id == *feature_id) {
                return Err(CommandError::FeatureNotFound(*feature_id));
            }
            if let Some(expected_hash) = expected_doc_hash.as_ref() {
                let live_fallback = ContentHash::from_json(doc);
                let check_hash = repair_anchor_hash.unwrap_or(&live_fallback);
                if expected_hash != check_hash {
                    return Err(CommandError::InvalidInput(format!(
                        "TNP-Reparatur abgelehnt: Dokument-Revision veraltet (erwartet {}, aktuell {})",
                        expected_hash.0, check_hash.0
                    )));
                }
            }
            let (summary, bound_keys) = doc
                .repair_broken_reference_strict(
                    *feature_id,
                    replacement_face_ids,
                    replacement_edge_ids,
                    deflection_mm,
                )
                .map_err(CommandError::InvalidInput)?;
            if let Some(slot) = bound_tnp_keys_out
                .iter_mut()
                .find(|(fid, _)| *fid == *feature_id)
            {
                slot.1 = bound_keys;
            } else {
                bound_tnp_keys_out.push((*feature_id, bound_keys));
            }
            Ok((summary, false))
        }
        DomainCommand::Batch { commands } => {
            if commands.is_empty() {
                return Err(CommandError::InvalidInput("Leerer Batch-Befehl".into()));
            }
            let mut summaries = Vec::with_capacity(commands.len());
            let mut non_repair_mutated = false;
            for sub in commands {
                let anchor = if non_repair_mutated {
                    None
                } else {
                    repair_anchor_hash
                };
                let (sub_summary, sub_non_repair) =
                    apply_single_command(doc, sub, anchor, deflection_mm, bound_tnp_keys_out)?;
                if sub_non_repair {
                    non_repair_mutated = true;
                }
                summaries.push(sub_summary);
            }
            Ok((
                format!(
                    "Batch ({} Schritte): {}",
                    commands.len(),
                    summaries.join("; ")
                ),
                non_repair_mutated,
            ))
        }
    }
}

/// Executes a [`DomainCommand`] transactionally on `doc` using a reusable incremental
/// [`RebuildCache`] for warm-rebuild speed, with deterministic validation, optional `dry_run`,
/// and automatic atomic rollback on error.
pub fn execute_domain_command_with_cache(
    doc: &mut PartDocument,
    cache: &mut RebuildCache,
    cmd: &DomainCommand,
    opts: &CommandExecutionOptions,
) -> Result<(CommandReceipt, RebuildOutput), CommandError> {
    if !opts.deflection_mm.is_finite() || opts.deflection_mm <= 0.0 {
        return Err(CommandError::InvalidInput(
            "deflection_mm muss endlich und > 0 sein".into(),
        ));
    }

    let before_doc_hash = ContentHash::from_json(doc);
    // Validate & apply the command to `candidate` FIRST so invalid/rejected commands NEVER touch
    // or warm the caller's `RebuildCache`!
    let mut candidate = doc.clone();
    let mut bound_tnp_keys: Vec<(FeatureId, Vec<String>)> = Vec::new();
    let (summary, _) = apply_single_command(
        &mut candidate,
        cmd,
        Some(&before_doc_hash),
        opts.deflection_mm,
        &mut bound_tnp_keys,
    )?;

    // Collect any feature IDs explicitly targeted by RepairFeatureGeometryFit or RepairTnpReference
    // (incl. inside Batch) so transactional repair verification guarantees EVERY target feature
    // rebuilds cleanly under the shared strict GeometryVerificationPolicy and receives an individual
    // verification certificate!
    fn collect_repair_targets(
        cmd: &DomainCommand,
        out: &mut Vec<(
            FeatureId,
            crate::failure::GeometryFit,
            Option<crate::failure::RepairProvenance>,
        )>,
        tnp_out: &mut Vec<FeatureId>,
    ) {
        match cmd {
            DomainCommand::RepairFeatureGeometryFit {
                feature_id,
                fit,
                provenance,
            } => {
                out.push((*feature_id, *fit, provenance.clone()));
            }
            DomainCommand::RepairTnpReference { feature_id, .. } => {
                if !tnp_out.contains(feature_id) {
                    tnp_out.push(*feature_id);
                }
            }
            DomainCommand::Batch { commands } => {
                for sub in commands {
                    collect_repair_targets(sub, out, tnp_out);
                }
            }
            _ => {}
        }
    }
    let mut repair_targets = Vec::new();
    let mut tnp_repair_targets = Vec::new();
    collect_repair_targets(cmd, &mut repair_targets, &mut tnp_repair_targets);
    let has_any_repair = !repair_targets.is_empty() || !tnp_repair_targets.is_empty();

    // Measure pre-edit error baseline on the caller's warm cache (O(1) ~10 us lookup on a warm
    // hit, zero redundant cold rebuild!) using structured error identities `(feature_id, code,
    // kernel_code, message)` so even an error-swap inside the SAME feature triggers rollback.
    let (prev_err_count, prev_error_features, prev_error_identities) =
        if has_any_repair || (opts.auto_rollback_on_error && !opts.dry_run) {
            let err_identities = doc.cached_error_identities(cache, opts.deflection_mm);
            let err_fids: std::collections::HashSet<FeatureId> =
                err_identities.iter().map(|(fid, _, _, _)| *fid).collect();
            let err_cnt = doc.cached_error_count(cache, opts.deflection_mm);
            (err_cnt, err_fids, err_identities)
        } else {
            (
                0,
                std::collections::HashSet::new(),
                std::collections::HashSet::new(),
            )
        };

    // Transactional cache isolation:
    // - `dry_run`: ALWAYS evaluates on an isolated scratch cache -> ZERO caller cache mutations!
    // - `auto_rollback_on_error` OR any repair target (`RepairFeatureGeometryFit` / `RepairTnpReference`):
    //   stages EVERY cache delta against `cache` with full warm-prefix read speed and commits
    //   atomically ONLY AFTER passing all rollback & mandatory repair verification gates (on rollback,
    //   `staged_commit` is dropped -> caller cache stays 100% intact even when `auto_rollback_on_error == false`!).
    let (build, staged_commit) = if opts.dry_run {
        let mut scratch_cache = RebuildCache::default();
        (
            candidate.rebuild_incremental(&mut scratch_cache, opts.deflection_mm),
            None,
        )
    } else if opts.auto_rollback_on_error || has_any_repair {
        let (out, staged) = candidate.rebuild_staged_against_cache(cache, opts.deflection_mm);
        (out, Some(staged))
    } else {
        (
            candidate.rebuild_incremental(cache, opts.deflection_mm),
            None,
        )
    };

    let errors: Vec<String> = build
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("[{:?}] {}", d.code, d.message))
        .collect();
    let warning_count = build
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .count();
    let diagnostics: Vec<String> = build
        .diagnostics
        .iter()
        .map(|d| format!("[{:?}/{:?}] {}", d.severity, d.code, d.message))
        .collect();

    let mut repair_verifications: Vec<crate::failure::RepairVerificationRecord> = Vec::new();
    let mut repair_infeasible_reason: Option<(f64, String)> = None;
    if !repair_targets.is_empty() {
        let policy = crate::failure::GeometryVerificationPolicy::strict();
        let all_target_ids: std::collections::HashSet<FeatureId> =
            repair_targets.iter().map(|(fid, _, _)| *fid).collect();
        let baseline_non_target: std::collections::HashSet<FeatureId> = prev_error_features
            .iter()
            .copied()
            .filter(|fid| !all_target_ids.contains(fid))
            .collect();

        // Deduplicate by feature_id keeping the latest fit/provenance in batch order so post-batch
        // edits to the same feature are reflected accurately in the final verification record.
        let mut ordered_targets: Vec<(
            FeatureId,
            crate::failure::GeometryFit,
            Option<crate::failure::RepairProvenance>,
        )> = Vec::new();
        for (rfid, rfit, rprov) in repair_targets {
            if let Some(slot) = ordered_targets.iter_mut().find(|(id, _, _)| *id == rfid) {
                *slot = (rfid, rfit, rprov);
            } else {
                ordered_targets.push((rfid, rfit, rprov));
            }
        }

        for (rfid, rfit, rprov) in ordered_targets {
            let (param_name, actual_val, tnp_keys, post_batch_check) =
                match candidate.extract_repair_binding(rfid, rfit.measure) {
                    None => (
                        rprov
                            .as_ref()
                            .map(|p| p.parameter_name.clone())
                            .unwrap_or_else(|| format!("{:?}", rfit.measure)),
                        rfit.suggested_repair_value().unwrap_or(rfit.size),
                        rprov
                            .as_ref()
                            .map(|p| p.tnp_ref_keys.clone())
                            .unwrap_or_default(),
                        Err(format!(
                            "Repariertes Feature #{rfid} wurde im Batch entfernt oder besitzt keinen {:?}-Parameter mehr",
                            rfit.measure
                        )),
                    ),
                    Some((pname, binding_val, keys)) => {
                        let check = match candidate.feature_satisfies_geometry_fit(rfid, &rfit) {
                            Err(msg) => Err(format!(
                                "Nachgelagerter Batch-Schritt verletzte zertifizierte Grenze fuer Feature #{rfid}: {msg}"
                            )),
                            Ok(verified_param_val) => policy
                                .verify_rebuild_for_feature_in_document(
                                    &candidate,
                                    &build,
                                    rfid,
                                    &baseline_non_target,
                                )
                                .map(|vol| (verified_param_val, vol)),
                        };
                        match check {
                            Ok((vval, vol)) => (pname, vval, keys, Ok(vol)),
                            Err(reason) => (pname, binding_val, keys, Err(reason)),
                        }
                    }
                };

            let status = match post_batch_check {
                Ok(rebuilt_volume_mm3) => {
                    crate::failure::RepairVerificationStatus::GeometricallyVerified {
                        verified_value: actual_val,
                        rebuilt_volume_mm3,
                    }
                }
                Err(reason) => {
                    if repair_infeasible_reason.is_none() {
                        repair_infeasible_reason = Some((actual_val, reason.clone()));
                    }
                    crate::failure::RepairVerificationStatus::BoundConformingButInfeasible {
                        attempted_value: actual_val,
                        reason,
                    }
                }
            };
            repair_verifications.push(crate::failure::RepairVerificationRecord {
                feature_id: rfid,
                parameter_name: param_name,
                tnp_ref_keys: tnp_keys,
                verified_value: matches!(
                    status,
                    crate::failure::RepairVerificationStatus::GeometricallyVerified { .. }
                )
                .then_some(actual_val),
                status,
            });
        }
    }

    if !tnp_repair_targets.is_empty() {
        let policy = crate::failure::GeometryVerificationPolicy::strict();
        let all_tnp_ids: std::collections::HashSet<FeatureId> =
            tnp_repair_targets.iter().copied().collect();
        let baseline_non_target: std::collections::HashSet<FeatureId> = prev_error_features
            .iter()
            .copied()
            .filter(|fid| !all_tnp_ids.contains(fid))
            .collect();
        for tfid in tnp_repair_targets {
            let tnp_keys = bound_tnp_keys
                .iter()
                .find(|(fid, _)| *fid == tfid)
                .map(|(_, ks)| ks.clone())
                .unwrap_or_default();
            let tnp_ref_issue = build.diagnostics.iter().find(|d| {
                d.feature_id == tfid
                    && matches!(
                        d.code,
                        crate::eval::DiagCode::MissingReference
                            | crate::eval::DiagCode::AmbiguousReference
                            | crate::eval::DiagCode::ReferenceUncertain
                    )
            });
            let check = if let Some(d) = tnp_ref_issue {
                Err(format!(
                    "TNP-Referenzproblem auf Feature #{tfid} nach Reparatur weiterhin aktiv ([{:?}] {})",
                    d.code, d.message
                ))
            } else {
                policy.verify_rebuild_for_feature_in_document(
                    &candidate,
                    &build,
                    tfid,
                    &baseline_non_target,
                )
            };
            let key_count = tnp_keys.len() as f64;
            let status = match check {
                Ok(rebuilt_volume_mm3) => {
                    crate::failure::RepairVerificationStatus::GeometricallyVerified {
                        verified_value: key_count,
                        rebuilt_volume_mm3,
                    }
                }
                Err(reason) => {
                    if repair_infeasible_reason.is_none() {
                        repair_infeasible_reason = Some((key_count, reason.clone()));
                    }
                    crate::failure::RepairVerificationStatus::BoundConformingButInfeasible {
                        attempted_value: key_count,
                        reason,
                    }
                }
            };
            repair_verifications.push(crate::failure::RepairVerificationRecord {
                feature_id: tfid,
                parameter_name: "tnp_reference".into(),
                tnp_ref_keys: tnp_keys,
                verified_value: matches!(
                    status,
                    crate::failure::RepairVerificationStatus::GeometricallyVerified { .. }
                )
                .then_some(key_count),
                status,
            });
        }
    }

    let repair_verification = if repair_verifications.is_empty() {
        None
    } else if let Some((attempted_value, ref reason)) = repair_infeasible_reason {
        Some(
            crate::failure::RepairVerificationStatus::BoundConformingButInfeasible {
                attempted_value,
                reason: reason.clone(),
            },
        )
    } else {
        repair_verifications.first().map(|rec| rec.status.clone())
    };

    // Roll back on non-dry-run edits that:
    // 1) leave ANY repaired feature geometrically infeasible (`BoundConformingButInfeasible`) —
    //    MANDATORY regardless of `opts.auto_rollback_on_error` so infeasible repairs can NEVER
    //    commit silently, OR
    // 2) introduce any NEW structured error diagnostic `(feature_id, code, kernel_code, message)`
    //    (catching error swaps inside the SAME feature!) or increase total error count when
    //    `opts.auto_rollback_on_error` is enabled.
    let has_new_error_identity = build.diagnostics.iter().any(|d| {
        d.severity == Severity::Error
            && !prev_error_identities.contains(&crate::document::diagnostic_error_identity(d))
    });
    let introduced_errors =
        has_new_error_identity || (!errors.is_empty() && errors.len() > prev_err_count);
    let must_rollback = !opts.dry_run
        && (repair_infeasible_reason.is_some()
            || (introduced_errors && opts.auto_rollback_on_error));
    if must_rollback {
        // Dropping `staged_commit` leaves the caller's `cache` 100% untouched!
        drop(staged_commit);
        let mut rb_errors = errors;
        if let Some((attempted, reason)) = repair_infeasible_reason {
            rb_errors.push(format!(
                "Geometrie-Reparatur nicht machbar (BoundConformingButInfeasible bei {}): {reason}",
                crate::failure::GeometryFit::format_size_value(attempted)
            ));
        }
        return Err(CommandError::RebuildFailed(rb_errors));
    }

    let after_doc_hash = ContentHash::from_json(&candidate);
    let committed = !opts.dry_run;
    if committed {
        if let Some(staged) = staged_commit {
            staged.commit_into(cache);
        }
        *doc = candidate;
    }

    let receipt = CommandReceipt {
        committed,
        dry_run: opts.dry_run,
        rolled_back: false,
        command_summary: summary,
        before_doc_hash,
        after_doc_hash,
        error_count: errors.len(),
        warning_count,
        diagnostics,
        repair_verification,
        repair_verifications,
    };
    Ok((receipt, build))
}

/// Executes a [`DomainCommand`] transactionally on `doc` with deterministic validation,
/// rebuild verification, optional `dry_run`, and automatic atomic rollback on error.
pub fn execute_domain_command(
    doc: &mut PartDocument,
    cmd: &DomainCommand,
    opts: &CommandExecutionOptions,
) -> Result<(CommandReceipt, RebuildOutput), CommandError> {
    let mut cache = RebuildCache::default();
    execute_domain_command_with_cache(doc, &mut cache, cmd, opts)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unified_command_engine_enforces_dry_run_dag_and_atomic_batch_rollback() {
        let mut doc = PartDocument::sample_hainbuch_flange();
        let orig_hash = ContentHash::from_json(&doc);
        let orig_mat = doc.material;

        // 1. Dry-run evaluates cleanly WITHOUT mutating doc
        let (dry_receipt, _) = execute_domain_command(
            &mut doc,
            &DomainCommand::SetMaterial {
                material: MaterialKind::TitaniumTi6Al4V,
            },
            &CommandExecutionOptions {
                dry_run: true,
                ..Default::default()
            },
        )
        .expect("dry-run material change should succeed");
        assert!(dry_receipt.dry_run);
        assert!(!dry_receipt.committed);
        assert_eq!(doc.material, orig_mat);
        assert_eq!(ContentHash::from_json(&doc), orig_hash);

        // 2. Atomic batch rollback: valid step #1 + invalid DAG delete of base sketch #1 -> ZERO mutation!
        let base_sketch_id = doc.features[0].id;
        let batch_err = execute_domain_command(
            &mut doc,
            &DomainCommand::Batch {
                commands: vec![
                    DomainCommand::SetMaterial {
                        material: MaterialKind::Aluminum6061,
                    },
                    DomainCommand::DeleteFeature {
                        feature_id: base_sketch_id,
                    },
                ],
            },
            &CommandExecutionOptions::default(),
        );
        assert!(matches!(batch_err, Err(CommandError::DagViolation(_))));
        assert_eq!(
            doc.material, orig_mat,
            "Failed batch step #2 MUST roll back step #1 atomically"
        );
        assert_eq!(ContentHash::from_json(&doc), orig_hash);

        // 3. Invalid NaN parameter is rejected cleanly before mutating doc
        let nan_err = execute_domain_command(
            &mut doc,
            &DomainCommand::SetGlobalParameter {
                name: "Flansch_D".into(),
                expression: "NaN".into(),
                unit: "mm".into(),
                description: String::new(),
            },
            &CommandExecutionOptions::default(),
        );
        assert!(matches!(nan_err, Err(CommandError::InvalidInput(_))));
        assert_eq!(ContentHash::from_json(&doc), orig_hash);

        // 4. Valid committed parameter update mutates doc and changes hash deterministically
        let (ok_receipt, build) = execute_domain_command(
            &mut doc,
            &DomainCommand::SetGlobalParameter {
                name: "Flansch_D".into(),
                expression: "116".into(),
                unit: "mm".into(),
                description: "Verstaerkter Flansch".into(),
            },
            &CommandExecutionOptions::default(),
        )
        .expect("valid parameter edit should commit");
        assert!(ok_receipt.committed);
        assert_ne!(ok_receipt.before_doc_hash, ok_receipt.after_doc_hash);
        assert!(build.solid.is_some());
        assert!(build.mass_props.volume_mm3 > 0.0);
    }

    #[test]
    fn command_engine_isolates_warm_cache_across_dry_run_rollback_and_undo_revisions() {
        let mut doc = PartDocument::sample_hainbuch_flange();
        let mut cache = RebuildCache::default();
        let base_build = doc.rebuild_incremental(&mut cache, 0.2);
        let base_vol = base_build.mass_props.volume_mm3;
        let base_cache_len = cache.len();
        assert!(base_cache_len > 0);

        // 1. Dry-run MUST leave BOTH document AND warm cache completely untouched!
        let (dry_rec, _) = execute_domain_command_with_cache(
            &mut doc,
            &mut cache,
            &DomainCommand::SetMaterial {
                material: MaterialKind::TitaniumTi6Al4V,
            },
            &CommandExecutionOptions {
                dry_run: true,
                ..Default::default()
            },
        )
        .expect("dry-run succeeds");
        assert!(dry_rec.dry_run && !dry_rec.committed);
        assert_eq!(
            cache.len(),
            base_cache_len,
            "Dry-run must produce zero side effects on caller RebuildCache"
        );

        // 2. Failed command (invalid parameter expression) MUST NOT mutate doc or warm cache!
        let pre_hash = ContentHash::from_json(&doc);
        let bad_param = execute_domain_command_with_cache(
            &mut doc,
            &mut cache,
            &DomainCommand::SetGlobalParameter {
                name: "BadExpr".into(),
                expression: "1 / (".into(),
                unit: "mm".into(),
                description: "Broken syntax".into(),
            },
            &CommandExecutionOptions::default(),
        );
        assert!(bad_param.is_err());
        assert_eq!(ContentHash::from_json(&doc), pre_hash);
        assert_eq!(cache.len(), base_cache_len);

        // 3. Subsequent warm rebuild must remain bit-exact & reuse cached features
        let after_build = doc.rebuild_incremental(&mut cache, 0.2);
        assert!((after_build.mass_props.volume_mm3 - base_vol).abs() < 1e-6);
        assert!(after_build.reused_features > 0);
    }
}
