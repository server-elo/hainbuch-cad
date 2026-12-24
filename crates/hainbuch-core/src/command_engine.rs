//! Unified Command & Transaction Engine.
//!
//! Provides a single authoritative domain command executor shared across Desktop (`hainbuch-app`),
//! Web (`hainbuch-web`), CLI (`hainbuch-cli`), and AI/MCP (`hainbuch-mcp`) so that every client
//! enforces identical input validation, DAG dependency checks, deterministic execution, dry-run
//! evaluation, atomic rollback on error, and cryptographic provenance hashes.

use crate::dag::DependencyGraph;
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

fn apply_single_command(
    doc: &mut PartDocument,
    cmd: &DomainCommand,
    tx_base_doc_hash: &ContentHash,
) -> Result<String, CommandError> {
    match cmd {
        DomainCommand::SetPartName { name } => {
            validate_identifier(name, "Bauteilname")?;
            doc.name = name.trim().to_string();
            Ok(format!("Bauteil umbenannt in '{}'", doc.name))
        }
        DomainCommand::SetMaterial { material } => {
            doc.material = *material;
            Ok(format!("Werkstoff gesetzt auf {:?}", material))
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
            Ok(format!("Parameter '{}' = {}", name.trim(), expr_trim))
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
            Ok(format!(
                "Feature #{feature_id} umbenannt in '{}'",
                node.name
            ))
        }
        DomainCommand::SetFeatureSuppressed {
            feature_id,
            suppressed,
        } => {
            if !doc.features.iter().any(|f| f.id == *feature_id) {
                return Err(CommandError::FeatureNotFound(*feature_id));
            }
            if *suppressed {
                let cascade = DependencyGraph::suppression_cascade(&doc.features, *feature_id);
                for f in &mut doc.features {
                    if f.id == *feature_id || cascade.contains(&f.id) {
                        f.suppressed = true;
                    }
                }
                Ok(format!(
                    "Feature #{feature_id} (+ {} abhaengige Features) unterdrueckt",
                    cascade.len()
                ))
            } else {
                let dag = DependencyGraph::build(&doc.features);
                let ancestors = dag.ancestors_of(*feature_id);
                let suppressed_parent = doc
                    .features
                    .iter()
                    .find(|f| ancestors.contains(&f.id) && f.suppressed);
                if let Some(p) = suppressed_parent {
                    return Err(CommandError::DagViolation(format!(
                        "Feature #{feature_id} kann nicht aktiviert werden solange Eltern-Feature #{} ('{}') unterdrueckt ist",
                        p.id, p.name
                    )));
                }
                if let Some(f) = doc.features.iter_mut().find(|f| f.id == *feature_id) {
                    f.suppressed = false;
                }
                Ok(format!("Feature #{feature_id} aktiviert"))
            }
        }
        DomainCommand::MoveFeature {
            feature_id,
            target_index,
        } => {
            if !doc.features.iter().any(|f| f.id == *feature_id) {
                return Err(CommandError::FeatureNotFound(*feature_id));
            }
            DependencyGraph::can_move(&doc.features, *feature_id, *target_index)
                .map_err(CommandError::DagViolation)?;
            let from_idx = doc
                .features
                .iter()
                .position(|f| f.id == *feature_id)
                .ok_or(CommandError::FeatureNotFound(*feature_id))?;
            let node = doc.features.remove(from_idx);
            doc.features.insert(*target_index, node);
            Ok(format!(
                "Feature #{feature_id} auf Position {target_index} verschoben"
            ))
        }
        DomainCommand::DeleteFeature { feature_id } => {
            if !doc.features.iter().any(|f| f.id == *feature_id) {
                return Err(CommandError::FeatureNotFound(*feature_id));
            }
            doc.delete_feature_checked(*feature_id)
                .map_err(CommandError::DagViolation)?;
            Ok(format!("Feature #{feature_id} geloescht"))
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
            doc.apply_verified_geometry_fit_repair_for_revision(
                *feature_id,
                fit,
                prov,
                tx_base_doc_hash,
            )
            .map_err(CommandError::InvalidInput)
        }
        DomainCommand::Batch { commands } => {
            if commands.is_empty() {
                return Err(CommandError::InvalidInput("Leerer Batch-Befehl".into()));
            }
            let mut summaries = Vec::with_capacity(commands.len());
            for sub in commands {
                summaries.push(apply_single_command(doc, sub, tx_base_doc_hash)?);
            }
            Ok(format!(
                "Batch ({} Schritte): {}",
                commands.len(),
                summaries.join("; ")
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
    // Measure pre-edit error baseline on the caller's warm cache (O(1) ~10 us lookup on a warm
    // hit, zero cold rebuild!) so users are NEVER locked out of fixing/deleting broken features
    // on a part that already has pre-existing errors.
    let prev_err_count = if opts.auto_rollback_on_error && !opts.dry_run {
        doc.cached_error_count(cache, opts.deflection_mm)
    } else {
        0
    };
    let mut candidate = doc.clone();

    let summary = apply_single_command(&mut candidate, cmd, &before_doc_hash)?;

    // FIX-11 Transactional cache isolation:
    // - `dry_run`: ALWAYS evaluates on an isolated scratch cache -> ZERO caller cache mutations!
    // - committed / failed: record existing chain hashes beforehand; if auto-rollback triggers,
    //   evict every entry added during the failed candidate rebuild so caller cache stays pure.
    let (build, pre_cache_hashes) = if opts.dry_run {
        let mut scratch_cache = RebuildCache::default();
        (
            candidate.rebuild_incremental(&mut scratch_cache, opts.deflection_mm),
            None,
        )
    } else {
        let existing: std::collections::HashSet<u64> = cache.chain_hashes.iter().copied().collect();
        (
            candidate.rebuild_incremental(cache, opts.deflection_mm),
            Some(existing),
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

    // Collect any feature IDs explicitly targeted by RepairFeatureGeometryFit (incl. inside Batch)
    // so transactional repair verification guarantees EVERY target feature rebuilds cleanly under
    // the shared strict GeometryVerificationPolicy and receives an individual certificate!
    fn collect_repair_targets(
        cmd: &DomainCommand,
        out: &mut Vec<(
            FeatureId,
            crate::failure::GeometryFit,
            Option<crate::failure::RepairProvenance>,
        )>,
    ) {
        match cmd {
            DomainCommand::RepairFeatureGeometryFit {
                feature_id,
                fit,
                provenance,
            } => {
                out.push((*feature_id, *fit, provenance.clone()));
            }
            DomainCommand::Batch { commands } => {
                for sub in commands {
                    collect_repair_targets(sub, out);
                }
            }
            _ => {}
        }
    }
    let mut repair_targets = Vec::new();
    collect_repair_targets(cmd, &mut repair_targets);

    // Baseline non-target error features for strict downstream regression checks when repairing
    let baseline_error_features: std::collections::HashSet<FeatureId> = if repair_targets.is_empty()
    {
        std::collections::HashSet::new()
    } else {
        let mut scratch = RebuildCache::default();
        let pre_build = doc.rebuild_incremental(&mut scratch, opts.deflection_mm);
        pre_build
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .map(|d| d.feature_id)
            .collect()
    };

    let mut repair_verifications: Vec<crate::failure::RepairVerificationRecord> = Vec::new();
    let mut repair_infeasible_reason: Option<(f64, String)> = None;
    if !repair_targets.is_empty() {
        let policy = crate::failure::GeometryVerificationPolicy::strict();
        let all_target_ids: std::collections::HashSet<FeatureId> =
            repair_targets.iter().map(|(fid, _, _)| *fid).collect();
        let baseline_non_target: std::collections::HashSet<FeatureId> = baseline_error_features
            .into_iter()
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
            let (param_name, actual_val, tnp_keys) = candidate
                .extract_repair_binding(rfid, rfit.measure)
                .unwrap_or_else(|| {
                    (
                        rprov
                            .as_ref()
                            .map(|p| p.parameter_name.clone())
                            .unwrap_or_else(|| format!("{:?}", rfit.measure)),
                        rfit.suggested_repair_value().unwrap_or(rfit.size),
                        rprov
                            .as_ref()
                            .map(|p| p.tnp_ref_keys.clone())
                            .unwrap_or_default(),
                    )
                });
            // Also verify the final post-batch parameter STILL satisfies the certified fit bound!
            let post_batch_check = if !rfit.is_satisfied_by(actual_val) {
                Err(format!(
                    "Nachgelagerter Batch-Schritt setzte {} auf {} {} ausserhalb der Grenze {}",
                    param_name,
                    crate::failure::GeometryFit::format_size_value(actual_val),
                    rfit.measure.unit(),
                    rfit.format_bound_de()
                ))
            } else {
                policy.verify_rebuild_for_feature(&build, rfid, &baseline_non_target)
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

    // Roll back on non-dry-run edits that introduce NEW errors OR leave a repaired feature broken!
    let introduced_errors =
        (!errors.is_empty() && errors.len() > prev_err_count) || repair_infeasible_reason.is_some();
    if introduced_errors && opts.auto_rollback_on_error && !opts.dry_run {
        if let Some(pre) = pre_cache_hashes {
            let keep_len = cache
                .chain_hashes
                .iter()
                .take_while(|h| pre.contains(h))
                .count();
            cache.chain_hashes.truncate(keep_len);
            cache.entries.truncate(keep_len);
            cache.final_artifacts = None;
        }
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
