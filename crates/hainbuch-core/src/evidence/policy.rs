//! Release-stage validation policies and governance reports.

use super::{ValidationLevel, NODE_BALANCING, NODE_CLAMPING};
use crate::engineering::VerificationVerdict;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Governance policy defining minimum evidentiary rigor, staleness rules, and uncertainty caps
/// required to approve an [`crate::evidence::EngineeringEvidenceGraph`] for a specific release stage.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ValidationPolicy {
    pub name: String,
    /// Minimum required [`ValidationLevel`] across every analysis node.
    pub min_validation_level: ValidationLevel,
    /// Optional stricter per-node validation requirements (e.g. physical test rig for clamping/balancing).
    #[serde(default)]
    pub per_node_min_level: BTreeMap<String, ValidationLevel>,
    /// Require every analysis node to hold `EvidenceStatus::Valid` and `VerificationVerdict::Pass`.
    pub require_all_pass: bool,
    /// Reject any graph containing `EvidenceStatus::Stale` nodes.
    pub forbid_stale: bool,
    /// Require cryptographic SHA-256 certificate verification to succeed (tamper detection).
    pub require_valid_certificate: bool,
    /// Optional per-node maximum allowed expanded uncertainty (in each node's native unit).
    #[serde(default)]
    pub max_node_uncertainty: BTreeMap<String, f64>,
    /// Optional per-node maximum allowed simulation/model uncertainty (checked independently of physical measurement uncertainty).
    #[serde(default)]
    pub max_model_uncertainty: BTreeMap<String, f64>,
    /// Optional per-node maximum allowed calibrated physical measurement uncertainty.
    #[serde(default)]
    pub max_measurement_uncertainty: BTreeMap<String, f64>,
    /// Require an HMAC-SHA256 cryptographic signature (`certificate_hmac_sha256`) on the graph.
    #[serde(default)]
    pub require_signed_certificate: bool,
    /// Require a cryptographically revision-bound `ManufacturerSpecBinding` backed by a verified
    /// external source document (`ManufacturerSpecProvenance::VerifiedSourceDocument` with real
    /// 64-hex file SHA-256 and matching product/revision metadata).
    #[serde(default)]
    pub require_manufacturer_spec: bool,
    /// Require every `PhysicallyValidated` node to carry a validated, non-expired `PhysicalCalibrationCertificate`.
    #[serde(default)]
    pub require_calibrated_physical_certificates: bool,
    /// Require every `PhysicallyValidated` node's calibration certificate to be cryptographically
    /// signed by an active accredited laboratory in `TrustedCalibrationLabRegistry` (ISO/IEC 17025 / DAkkS).
    #[serde(default)]
    pub require_lab_signed_certificates: bool,
    /// Require an attached, integrity-verified `NODE_STRUCTURAL_FEM` node (`FemIntegrityCertificate`).
    #[serde(default)]
    pub require_verified_fem: bool,
    /// Reject unverified non-conformal `VoxelHex8` (or unknown) FEM fallback solves on
    /// `NODE_STRUCTURAL_FEM` (and `NODE_MODAL_FEM`) for release-grade approval.
    #[serde(default)]
    pub forbid_voxel_fem_fallback: bool,
    /// Require an attached, integrity-verified `NODE_THERMAL_FEM` node (`MultiPhysicsIntegrityCertificate`).
    #[serde(default)]
    pub require_verified_thermal_fem: bool,
    /// Require an attached, integrity-verified `NODE_THERMOMECHANICAL_FEM` node (`MultiPhysicsIntegrityCertificate`).
    #[serde(default)]
    pub require_verified_thermomechanical_fem: bool,
    /// Require an attached, integrity-verified `NODE_MODAL_FEM` node (`MultiPhysicsIntegrityCertificate`).
    #[serde(default)]
    pub require_verified_modal_fem: bool,
    /// Require an attached, integrity-verified `NODE_BUCKLING_FEM` node (`MultiPhysicsIntegrityCertificate`).
    #[serde(default)]
    pub require_verified_buckling_fem: bool,
    /// Require an attached, integrity-verified `NODE_ELASTOPLASTIC_FEM` node (`MultiPhysicsIntegrityCertificate`).
    #[serde(default)]
    pub require_verified_elastoplastic_fem: bool,
    /// Require an attached, integrity-verified `NODE_CONTACT_FEM` node (`MultiPhysicsIntegrityCertificate`).
    #[serde(default)]
    pub require_verified_contact_fem: bool,
    /// Require an attached, integrity-verified `NODE_NLGEOM_FEM` node (`MultiPhysicsIntegrityCertificate`).
    #[serde(default)]
    pub require_verified_nlgeom_fem: bool,
}

impl ValidationPolicy {
    /// Early-stage digital screening: analytical estimates allowed, but all checks must pass and be fresh.
    pub fn concept_design() -> Self {
        Self {
            name: "concept_design".into(),
            min_validation_level: ValidationLevel::AnalyticalEstimate,
            per_node_min_level: BTreeMap::new(),
            require_all_pass: true,
            forbid_stale: true,
            require_valid_certificate: true,
            max_node_uncertainty: BTreeMap::new(),
            max_model_uncertainty: BTreeMap::new(),
            max_measurement_uncertainty: BTreeMap::new(),
            require_signed_certificate: false,
            require_manufacturer_spec: false,
            require_calibrated_physical_certificates: false,
            require_lab_signed_certificates: false,
            require_verified_fem: false,
            forbid_voxel_fem_fallback: false,
            require_verified_thermal_fem: false,
            require_verified_thermomechanical_fem: false,
            require_verified_modal_fem: false,
            require_verified_buckling_fem: false,
            require_verified_elastoplastic_fem: false,
            require_verified_contact_fem: false,
            require_verified_nlgeom_fem: false,
        }
    }

    /// Industrial digital-twin release: every analysis node must be at least `IndependentlyBenchmarked`.
    pub fn industrial_release() -> Self {
        Self {
            name: "industrial_release".into(),
            min_validation_level: ValidationLevel::IndependentlyBenchmarked,
            per_node_min_level: BTreeMap::new(),
            require_all_pass: true,
            forbid_stale: true,
            require_valid_certificate: true,
            max_node_uncertainty: BTreeMap::new(),
            max_model_uncertainty: BTreeMap::new(),
            max_measurement_uncertainty: BTreeMap::new(),
            require_signed_certificate: false,
            require_manufacturer_spec: false,
            require_calibrated_physical_certificates: false,
            require_lab_signed_certificates: false,
            require_verified_fem: false,
            forbid_voxel_fem_fallback: true,
            require_verified_thermal_fem: false,
            require_verified_thermomechanical_fem: false,
            require_verified_modal_fem: false,
            require_verified_buckling_fem: false,
            require_verified_elastoplastic_fem: false,
            require_verified_contact_fem: false,
            require_verified_nlgeom_fem: false,
        }
    }

    /// Safety-critical production workholding sign-off: requires `PhysicallyValidated` test-rig
    /// evidence on clamping force (DIN 6386) and dynamic balancing (ISO 21940-11).
    pub fn safety_critical_production() -> Self {
        Self {
            name: "safety_critical_production".into(),
            min_validation_level: ValidationLevel::IndependentlyBenchmarked,
            per_node_min_level: BTreeMap::from([
                (
                    NODE_CLAMPING.to_string(),
                    ValidationLevel::PhysicallyValidated,
                ),
                (
                    NODE_BALANCING.to_string(),
                    ValidationLevel::PhysicallyValidated,
                ),
            ]),
            require_all_pass: true,
            forbid_stale: true,
            require_valid_certificate: true,
            max_node_uncertainty: BTreeMap::new(),
            max_model_uncertainty: BTreeMap::new(),
            max_measurement_uncertainty: BTreeMap::new(),
            require_signed_certificate: false,
            require_manufacturer_spec: false,
            require_calibrated_physical_certificates: false,
            require_lab_signed_certificates: false,
            require_verified_fem: false,
            forbid_voxel_fem_fallback: true,
            require_verified_thermal_fem: false,
            require_verified_thermomechanical_fem: false,
            require_verified_modal_fem: false,
            require_verified_buckling_fem: false,
            require_verified_elastoplastic_fem: false,
            require_verified_contact_fem: false,
            require_verified_nlgeom_fem: false,
        }
    }

    /// Accredited production release: combines `safety_critical_production`, HMAC-SHA256 signing,
    /// verified external-source `ManufacturerSpecBinding` (`VerifiedSourceDocument`), AND mandatory
    /// non-expired calibration certificates (`PhysicalCalibrationCertificate`) with raw sample data
    /// on every `PhysicallyValidated` node.
    pub fn accredited_production_release() -> Self {
        Self {
            name: "accredited_production_release".into(),
            min_validation_level: ValidationLevel::IndependentlyBenchmarked,
            per_node_min_level: BTreeMap::from([
                (
                    NODE_CLAMPING.to_string(),
                    ValidationLevel::PhysicallyValidated,
                ),
                (
                    NODE_BALANCING.to_string(),
                    ValidationLevel::PhysicallyValidated,
                ),
            ]),
            require_all_pass: true,
            forbid_stale: true,
            require_valid_certificate: true,
            max_node_uncertainty: BTreeMap::new(),
            max_model_uncertainty: BTreeMap::new(),
            max_measurement_uncertainty: BTreeMap::new(),
            require_signed_certificate: true,
            require_manufacturer_spec: true,
            require_calibrated_physical_certificates: true,
            require_lab_signed_certificates: false,
            require_verified_fem: false,
            forbid_voxel_fem_fallback: true,
            require_verified_thermal_fem: false,
            require_verified_thermomechanical_fem: false,
            require_verified_modal_fem: false,
            require_verified_buckling_fem: false,
            require_verified_elastoplastic_fem: false,
            require_verified_contact_fem: false,
            require_verified_nlgeom_fem: false,
        }
    }

    /// Highest-rigor accredited lab-signed production release: extends `accredited_production_release`
    /// by requiring cryptographic laboratory signatures verified against an active
    /// `TrustedCalibrationLabRegistry` (ISO/IEC 17025 / DAkkS) and external certificate SHA-256 hashes.
    pub fn accredited_lab_signed_release() -> Self {
        let mut pol = Self::accredited_production_release();
        pol.name = "accredited_lab_signed_release".into();
        pol.require_lab_signed_certificates = true;
        pol
    }

    /// Full Digital Twin release policy: requires `IndependentlyBenchmarked` rigor, keyed
    /// HMAC-SHA256 certificate verification, AND a verified external-source
    /// [`ManufacturerSpecBinding`] (`VerifiedSourceDocument`).
    pub fn digital_twin_release() -> Self {
        Self {
            name: "digital_twin_release".into(),
            min_validation_level: ValidationLevel::IndependentlyBenchmarked,
            per_node_min_level: BTreeMap::new(),
            require_all_pass: true,
            forbid_stale: true,
            require_valid_certificate: true,
            max_node_uncertainty: BTreeMap::new(),
            max_model_uncertainty: BTreeMap::new(),
            max_measurement_uncertainty: BTreeMap::new(),
            require_signed_certificate: true,
            require_manufacturer_spec: true,
            require_calibrated_physical_certificates: false,
            require_lab_signed_certificates: false,
            require_verified_fem: false,
            forbid_voxel_fem_fallback: true,
            require_verified_thermal_fem: false,
            require_verified_thermomechanical_fem: false,
            require_verified_modal_fem: false,
            require_verified_buckling_fem: false,
            require_verified_elastoplastic_fem: false,
            require_verified_contact_fem: false,
            require_verified_nlgeom_fem: false,
        }
    }

    /// Deterministic canonical SHA-256 digest covering the policy name and every governance rule.
    pub fn policy_digest_sha256(&self) -> String {
        #[derive(Serialize)]
        struct PolicyDigestPayload<'a> {
            domain: &'static str,
            policy: &'a ValidationPolicy,
        }
        super::ContentHash::from_json(&PolicyDigestPayload {
            domain: "hainbuch-validation-policy-v1",
            policy: self,
        })
        .0
    }
}

/// Authoritative unified release decision produced by [`EngineeringEvidenceGraph::evaluate_release`],
/// guaranteeing a single consistent verdict across policy governance and release gates.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReleaseDecision {
    pub verdict: VerificationVerdict,
    pub release_allowed: bool,
    pub policy_report: PolicyEvaluationReport,
}

/// One concrete rule violation found when auditing an [`EngineeringEvidenceGraph`] against a [`ValidationPolicy`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PolicyViolation {
    pub node_id: String,
    pub code: String,
    pub message_de: String,
}

/// Result of evaluating an [`EngineeringEvidenceGraph`] against a [`ValidationPolicy`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PolicyEvaluationReport {
    pub policy_name: String,
    pub compliant: bool,
    pub certificate_intact: bool,
    pub lowest_validation_level: ValidationLevel,
    pub violations: Vec<PolicyViolation>,
    pub summary_de: String,
}
