//! Traceable physical calibration certificates, GUM sample statistics, and accredited lab signatures.

use super::ContentHash;
use crate::drawing::hmac_sha256_hex;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Distinguishes self-declared calibration metadata from an externally accredited,
/// cryptographically signed calibration laboratory certificate (e.g. DAkkS / ISO/IEC 17025).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum CalibrationVerificationTier {
    /// Structurally valid calibration metadata & raw samples without a verified external lab signature.
    SelfDeclared,
    /// Cryptographically authenticated against an active, non-expired laboratory entry in
    /// [`TrustedCalibrationLabRegistry`] with a 64-hex external certificate document digest.
    AccreditedLabSigned,
}

/// Trusted accredited calibration laboratory entry (e.g. DAkkS / ISO/IEC 17025 / NIST / UKAS)
/// registered by QA governance for cryptographic authenticity verification of calibration certificates.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TrustedCalibrationLab {
    pub lab_key_id: String,
    pub lab_name: String,
    pub accreditation_body: String,
    pub accreditation_number: String,
    /// ISO-8601 `YYYY-MM-DD` date until which this laboratory accreditation & key remain valid.
    pub valid_until_iso: String,
    pub active: bool,
    /// Shared RFC 2104 HMAC-SHA256 verification key (>= 16 bytes, never serialized into evidence graphs).
    #[serde(skip_serializing, default)]
    pub hmac_secret_key: Vec<u8>,
}

/// Registry of trusted accredited calibration laboratories used by
/// [`crate::evidence::EngineeringEvidenceGraph::evaluate_policy_with_registries`].
#[derive(Debug, Clone, Default)]
pub struct TrustedCalibrationLabRegistry {
    labs: BTreeMap<String, TrustedCalibrationLab>,
}

impl TrustedCalibrationLabRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    /// Registers a trusted calibration laboratory after validating its accreditation metadata & key strength.
    pub fn register_lab(&mut self, lab: TrustedCalibrationLab) -> Result<(), String> {
        if lab.lab_key_id.trim().is_empty()
            || lab.lab_name.trim().is_empty()
            || lab.accreditation_body.trim().is_empty()
            || lab.accreditation_number.trim().is_empty()
        {
            return Err("Akkreditiertes Labor benoetigt lab_key_id, lab_name, accreditation_body und accreditation_number.".into());
        }
        if !is_valid_iso_date(lab.valid_until_iso.trim()) {
            return Err(format!(
                "Ungueltiges Labor-Ablaufdatum '{}' (erwartet YYYY-MM-DD).",
                lab.valid_until_iso
            ));
        }
        if lab.hmac_secret_key.len() < 16 {
            return Err("Labor-Signaturschluessel muss mindestens 16 Bytes lang sein.".into());
        }
        self.labs.insert(lab.lab_key_id.clone(), lab);
        Ok(())
    }

    /// Revokes a previously trusted laboratory key so certificates signed by it fail verification.
    pub fn revoke_lab(&mut self, lab_key_id: &str) -> bool {
        if let Some(lab) = self.labs.get_mut(lab_key_id) {
            lab.active = false;
            true
        } else {
            false
        }
    }

    pub fn get(&self, lab_key_id: &str) -> Option<&TrustedCalibrationLab> {
        self.labs.get(lab_key_id)
    }
}

/// One individual physical measurement sample recorded on a calibrated workholding test rig
/// (e.g., DIN 6386 clamping force gauge, ISO 21940-11 balancing machine, or ISO 10360 CMM).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PhysicalMeasuredSample {
    pub label: String,
    pub measured_value: f64,
    pub unit: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nominal_or_limit: Option<f64>,
}

/// Traceable calibration certificate & experimental measurement data backing a physical test sign-off.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PhysicalCalibrationCertificate {
    pub instrument_id: String,
    pub calibration_certificate_id: String,
    /// Calibration expiration date in ISO-8601 `YYYY-MM-DD` format.
    pub calibration_valid_until_iso: String,
    /// Measurement execution date in ISO-8601 `YYYY-MM-DD` format.
    pub test_date_iso: String,
    /// Normative test standard (e.g. `"DIN 6386"`, `"ISO 21940-11"`, `"ISO 10360-2"`).
    pub standard_ref: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ambient_temp_c: Option<f64>,
    #[serde(default)]
    pub samples: Vec<PhysicalMeasuredSample>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sample_mean: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sample_std_dev: Option<f64>,
    /// Type-B instrument calibration expanded uncertainty ($k = 2$, 95% confidence).
    pub instrument_uncertainty_k2: f64,
    pub uncertainty_unit: String,
    /// Optional accreditation body (e.g. `"DAkkS"`, `"UKAS"`, `"NIST"` / ISO/IEC 17025).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub accreditation_body: Option<String>,
    /// Optional accreditation registration number (e.g. `"D-K-15001-01-00"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub accreditation_number: Option<String>,
    /// Optional 64-hex SHA-256 digest of the external lab PDF/XML calibration certificate document.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub raw_certificate_sha256: Option<String>,
    /// Optional trusted calibration laboratory key identifier that signed this certificate.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lab_signature_key_id: Option<String>,
    /// Optional RFC 2104 HMAC-SHA256 laboratory authenticity signature sealing the canonical certificate payload.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lab_signature_hmac_sha256: Option<String>,
}

fn is_valid_iso_date(s: &str) -> bool {
    let b = s.as_bytes();
    if b.len() != 10 || b[4] != b'-' || b[7] != b'-' {
        return false;
    }
    let (Ok(y), Ok(m), Ok(d)) = (
        s[0..4].parse::<u32>(),
        s[5..7].parse::<u32>(),
        s[8..10].parse::<u32>(),
    ) else {
        return false;
    };
    if !(1990..=2100).contains(&y) || !(1..=12).contains(&m) || d == 0 {
        return false;
    }
    let leap = (y % 4 == 0 && y % 100 != 0) || (y % 400 == 0);
    let max_d = match m {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 => {
            if leap {
                29
            } else {
                28
            }
        }
        _ => return false,
    };
    d <= max_d
}

impl PhysicalCalibrationCertificate {
    /// Computes Type-A sample statistics (`mean`, Bessel-corrected `std_dev`) from `self.samples`.
    pub fn compute_sample_stats(&self) -> Option<(f64, f64)> {
        if self.samples.is_empty() || !self.samples.iter().all(|s| s.measured_value.is_finite()) {
            return None;
        }
        let n = self.samples.len() as f64;
        let mean = self.samples.iter().map(|s| s.measured_value).sum::<f64>() / n;
        if !mean.is_finite() {
            return None;
        }
        let std_dev = if self.samples.len() >= 2 {
            let var = self
                .samples
                .iter()
                .map(|s| (s.measured_value - mean).powi(2))
                .sum::<f64>()
                / (n - 1.0);
            var.max(0.0).sqrt()
        } else {
            0.0
        };
        if !std_dev.is_finite() {
            return None;
        }
        Some((mean, std_dev))
    }

    /// Returns a normalized copy with `sample_mean` and `sample_std_dev` populated from `samples`.
    pub fn with_computed_stats(mut self) -> Self {
        if let Some((mean, std_dev)) = self.compute_sample_stats() {
            self.sample_mean = Some(mean);
            self.sample_std_dev = Some(std_dev);
        }
        self
    }

    /// Combines Type-A repeatability uncertainty of the mean ($u_A = s / \sqrt{n}$) with Type-B
    /// instrument calibration uncertainty ($u_B = U_{\text{inst},k=2} / 2$) into expanded $k = 2$
    /// physical measurement uncertainty $U_{\text{meas},k=2} = 2\sqrt{u_A^2 + u_B^2}$ (JCGM 100:2008).
    pub fn combined_measurement_uncertainty_k2(&self) -> f64 {
        let u_b = 0.5 * self.instrument_uncertainty_k2.max(0.0);
        let u_a = match self.compute_sample_stats() {
            Some((_, s)) if self.samples.len() >= 2 => s / (self.samples.len() as f64).sqrt(),
            _ => 0.0,
        };
        2.0 * u_a.hypot(u_b)
    }

    /// Strictly validates calibration traceability, non-expired calibration date, ambient conditions,
    /// finite measurement samples, and consistent sample statistics.
    pub fn validate(&self) -> Result<(), String> {
        if self.instrument_id.trim().is_empty() {
            return Err("Messgeraete-ID (instrument_id) darf nicht leer sein.".into());
        }
        if self.calibration_certificate_id.trim().is_empty() {
            return Err(
                "Kalibrierschein-Nummer (calibration_certificate_id) darf nicht leer sein.".into(),
            );
        }
        if self.standard_ref.trim().is_empty() {
            return Err(
                "Pruefnorm (standard_ref, z. B. DIN 6386 / ISO 21940-11) darf nicht leer sein."
                    .into(),
            );
        }
        if !is_valid_iso_date(self.test_date_iso.trim()) {
            return Err(format!(
                "Ungueltiges Pruefdatum '{}' (erwartet YYYY-MM-DD).",
                self.test_date_iso
            ));
        }
        if !is_valid_iso_date(self.calibration_valid_until_iso.trim()) {
            return Err(format!(
                "Ungueltiges Kalibrier-Ablaufdatum '{}' (erwartet YYYY-MM-DD).",
                self.calibration_valid_until_iso
            ));
        }
        if self.test_date_iso.trim() > self.calibration_valid_until_iso.trim() {
            return Err(format!(
                "Kalibrierzertifikat '{}' war am Pruefdatum {} bereits abgelaufen (gueltig bis {}).",
                self.calibration_certificate_id,
                self.test_date_iso,
                self.calibration_valid_until_iso
            ));
        }
        if let Some(t) = self.ambient_temp_c {
            if !t.is_finite() || !(-40.0..=120.0).contains(&t) {
                return Err(format!(
                    "Ungueltige Umgebungstemperatur ({t} C) im Kalibrierprotokoll."
                ));
            }
        }
        if !self.instrument_uncertainty_k2.is_finite() || self.instrument_uncertainty_k2 < 0.0 {
            return Err("Kalibrierte Geraeteunsicherheit (instrument_uncertainty_k2) muss endlich und >= 0 sein.".into());
        }
        if self.uncertainty_unit.trim().is_empty() {
            return Err("Unsicherheitseinheit (uncertainty_unit) darf nicht leer sein.".into());
        }
        if self.samples.is_empty() {
            return Err(
                "Kalibrierter Pruefbericht muss mindestens 1 Messstichprobe (samples) enthalten."
                    .into(),
            );
        }
        fn norm_u(s: &str) -> &str {
            let t = s.trim();
            if t == "µm" {
                "um"
            } else {
                t
            }
        }
        let expected_unit = norm_u(&self.uncertainty_unit);
        for (i, sample) in self.samples.iter().enumerate() {
            if sample.label.trim().is_empty() || sample.unit.trim().is_empty() {
                return Err(format!(
                    "Messstichprobe #{i} hat leeres Label oder leere Einheit."
                ));
            }
            if norm_u(&sample.unit) != expected_unit {
                return Err(format!(
                    "Einheitenkonflikt in Messstichprobe #{i} ('{}'): Einheit '{}' weicht von uncertainty_unit '{}' ab (GUM erfordert einheitliche Dimension).",
                    sample.label, sample.unit, self.uncertainty_unit
                ));
            }
            if !sample.measured_value.is_finite() {
                return Err(format!(
                    "Messstichprobe #{i} ('{}') ist nicht endlich.",
                    sample.label
                ));
            }
            if let Some(lim) = sample.nominal_or_limit {
                if !lim.is_finite() {
                    return Err(format!(
                        "Soll-/Grenzwert in Messstichprobe #{i} ('{}') ist nicht endlich.",
                        sample.label
                    ));
                }
            }
        }
        let Some((calc_mean, calc_std)) = self.compute_sample_stats() else {
            return Err(
                "Statistik der physischen Messstichproben konnte nicht endlich berechnet werden."
                    .into(),
            );
        };
        if let Some(stated_mean) = self.sample_mean {
            let tol = 1e-6 * calc_mean.abs().max(1.0);
            if !stated_mean.is_finite() || (stated_mean - calc_mean).abs() > tol {
                return Err(format!(
                    "Angegebener Stichproben-Mittelwert ({stated_mean}) weicht vom berechneten Wert ({calc_mean:.6}) ab."
                ));
            }
        }
        if let Some(stated_std) = self.sample_std_dev {
            let tol = 1e-6 * calc_std.abs().max(1.0);
            if !stated_std.is_finite() || (stated_std - calc_std).abs() > tol {
                return Err(format!(
                    "Angegebene Stichproben-Standardabweichung ({stated_std}) weicht vom berechneten Wert ({calc_std:.6}) ab."
                ));
            }
        }
        if !self.combined_measurement_uncertainty_k2().is_finite() {
            return Err("Kombinierte physische Messunsicherheit ist nicht endlich.".into());
        }
        if let Some(ref doc_hash) = self.raw_certificate_sha256 {
            if doc_hash.len() != 64 || !doc_hash.bytes().all(|b| b.is_ascii_hexdigit()) {
                return Err(
                    "raw_certificate_sha256 muss ein gueltiger 64-stelliger SHA-256-Hex-Hash sein."
                        .into(),
                );
            }
        }
        if let Some(ref sig) = self.lab_signature_hmac_sha256 {
            if sig.len() != 64 || !sig.bytes().all(|b| b.is_ascii_hexdigit()) {
                return Err(
                    "lab_signature_hmac_sha256 muss ein gueltiger 64-stelliger HMAC-SHA256-Hex-Hash sein."
                        .into(),
                );
            }
        }
        Ok(())
    }

    fn canonical_lab_signing_bytes(&self, lab_key_id: &str) -> Vec<u8> {
        #[derive(Serialize)]
        struct CanonicalCertSignPayload<'a> {
            lab_key_id: &'a str,
            instrument_id: &'a str,
            calibration_certificate_id: &'a str,
            calibration_valid_until_iso: &'a str,
            test_date_iso: &'a str,
            standard_ref: &'a str,
            ambient_temp_c: Option<f64>,
            samples: &'a [PhysicalMeasuredSample],
            instrument_uncertainty_k2: f64,
            uncertainty_unit: &'a str,
            accreditation_body: &'a Option<String>,
            accreditation_number: &'a Option<String>,
            raw_certificate_sha256: &'a Option<String>,
        }
        let payload = CanonicalCertSignPayload {
            lab_key_id,
            instrument_id: &self.instrument_id,
            calibration_certificate_id: &self.calibration_certificate_id,
            calibration_valid_until_iso: &self.calibration_valid_until_iso,
            test_date_iso: &self.test_date_iso,
            standard_ref: &self.standard_ref,
            ambient_temp_c: self.ambient_temp_c,
            samples: &self.samples,
            instrument_uncertainty_k2: self.instrument_uncertainty_k2,
            uncertainty_unit: &self.uncertainty_unit,
            accreditation_body: &self.accreditation_body,
            accreditation_number: &self.accreditation_number,
            raw_certificate_sha256: &self.raw_certificate_sha256,
        };
        let mut out = String::with_capacity(512);
        if let Ok(v) = crate::cache::canonical_serde::to_canonical_value(&payload) {
            crate::cache::write_canonical_json(&v, &mut out);
        } else if let Ok(fb) = serde_json::to_value(&payload) {
            crate::cache::write_canonical_json(&fb, &mut out);
        }
        out.into_bytes()
    }

    /// Cryptographically signs this calibration certificate on behalf of an accredited laboratory
    /// in [`TrustedCalibrationLabRegistry`], binding its accreditation body/number and external
    /// document SHA-256 (`raw_certificate_sha256`) into an RFC 2104 HMAC-SHA256 seal.
    pub fn sign_as_laboratory(
        &mut self,
        lab: &TrustedCalibrationLab,
        raw_certificate_sha256: impl Into<String>,
    ) -> Result<String, String> {
        if !lab.active {
            return Err(format!(
                "Labor '{}' ist widerrufen (nicht aktiv).",
                lab.lab_key_id
            ));
        }
        if lab.hmac_secret_key.len() < 16 {
            return Err("Labor-Signaturschluessel muss mindestens 16 Bytes lang sein.".into());
        }
        let doc_hash = raw_certificate_sha256.into();
        if doc_hash.len() != 64 || !doc_hash.bytes().all(|b| b.is_ascii_hexdigit()) {
            return Err(
                "raw_certificate_sha256 muss ein gueltiger 64-stelliger SHA-256-Hex-Hash des Pruefzertifikats sein."
                    .into(),
            );
        }
        self.accreditation_body = Some(lab.accreditation_body.clone());
        self.accreditation_number = Some(lab.accreditation_number.clone());
        self.raw_certificate_sha256 = Some(doc_hash);
        if let Some((mean, std_dev)) = self.compute_sample_stats() {
            self.sample_mean = Some(mean);
            self.sample_std_dev = Some(std_dev);
        }
        self.validate()?;
        if self.test_date_iso.trim() > lab.valid_until_iso.trim() {
            return Err(format!(
                "Akkreditierung des Labors '{}' war am Pruefdatum {} abgelaufen (gueltig bis {}).",
                lab.lab_key_id, self.test_date_iso, lab.valid_until_iso
            ));
        }
        let bytes = self.canonical_lab_signing_bytes(&lab.lab_key_id);
        let mac = hmac_sha256_hex(&lab.hmac_secret_key, &bytes);
        self.lab_signature_key_id = Some(lab.lab_key_id.clone());
        self.lab_signature_hmac_sha256 = Some(mac.clone());
        Ok(mac)
    }

    /// Verifies cryptographic authenticity, accreditation match, document hash format, and active
    /// non-expired laboratory status against `registry` (constant-time HMAC comparison).
    pub fn verify_laboratory_signature(
        &self,
        registry: &TrustedCalibrationLabRegistry,
    ) -> Result<(), String> {
        self.validate()?;
        let Some(ref raw_doc_hash) = self.raw_certificate_sha256 else {
            return Err(
                "Externer Zertifikats-SHA-256 (raw_certificate_sha256) fehlt fuer akkreditierte Rueckfuehrbarkeit."
                    .into(),
            );
        };
        if raw_doc_hash.len() != 64 || !raw_doc_hash.bytes().all(|b| b.is_ascii_hexdigit()) {
            return Err("raw_certificate_sha256 ist kein gueltiger 64-Hex-SHA-256.".into());
        }
        let Some(ref key_id) = self.lab_signature_key_id else {
            return Err("Labor-Signatur-Key-ID (lab_signature_key_id) fehlt.".into());
        };
        let Some(ref stored_mac) = self.lab_signature_hmac_sha256 else {
            return Err("Labor-Signatur (lab_signature_hmac_sha256) fehlt.".into());
        };
        if stored_mac.len() != 64 || !stored_mac.bytes().all(|b| b.is_ascii_hexdigit()) {
            return Err("Labor-Signatur hat ungueltiges Format (erwartet 64 Hex-Zeichen).".into());
        }
        let Some(lab) = registry.get(key_id) else {
            return Err(format!(
                "Labor-Key-ID '{key_id}' ist im TrustedCalibrationLabRegistry nicht registriert."
            ));
        };
        if !lab.active {
            return Err(format!(
                "Kalibrierlabor '{key_id}' ({}) wurde widerrufen.",
                lab.lab_name
            ));
        }
        if self.test_date_iso.trim() > lab.valid_until_iso.trim() {
            return Err(format!(
                "Labor-Akkreditierung '{key_id}' war am Pruefdatum {} abgelaufen (gueltig bis {}).",
                self.test_date_iso, lab.valid_until_iso
            ));
        }
        if self.accreditation_body.as_deref() != Some(lab.accreditation_body.as_str())
            || self.accreditation_number.as_deref() != Some(lab.accreditation_number.as_str())
        {
            return Err(format!(
                "Akkreditierungsangaben ({:?} / {:?}) stimmen nicht mit Labor '{}' ({} / {}) ueberein.",
                self.accreditation_body,
                self.accreditation_number,
                lab.lab_name,
                lab.accreditation_body,
                lab.accreditation_number
            ));
        }
        let bytes = self.canonical_lab_signing_bytes(key_id);
        let expected = hmac_sha256_hex(&lab.hmac_secret_key, &bytes);
        let mut diff = 0u8;
        for (a, b) in stored_mac.as_bytes().iter().zip(expected.as_bytes().iter()) {
            diff |= a ^ b;
        }
        if diff != 0 {
            return Err(format!(
                "Kryptografische Labor-Signaturpruefung fuer Zertifikat '{}' (Labor '{key_id}') fehlgeschlagen.",
                self.calibration_certificate_id
            ));
        }
        Ok(())
    }

    /// Classifies whether this certificate is self-declared or cryptographically authenticated by
    /// an active accredited calibration laboratory in `registry`.
    pub fn verification_tier(
        &self,
        registry: Option<&TrustedCalibrationLabRegistry>,
    ) -> CalibrationVerificationTier {
        if let Some(reg) = registry {
            if self.verify_laboratory_signature(reg).is_ok() {
                return CalibrationVerificationTier::AccreditedLabSigned;
            }
        }
        CalibrationVerificationTier::SelfDeclared
    }
}

/// Immutable physical test-rig evidence attached alongside a simulation node.
/// NEVER overwrites the underlying `solver_verdict` or erases a `SolverError`, and is chained
/// append-only in `EvidenceNodeRecord::physical_validation_history`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PhysicalValidationRecord {
    /// Monotonic 1-based sequence number inside this node's append-only audit log.
    #[serde(default)]
    pub sequence: u64,
    /// SHA-256 digest of the immediately preceding record in `physical_validation_history` (tamper-evident chain).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub prev_record_sha256: Option<String>,
    pub test_report_ref: String,
    pub passed_physical_test: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub measured_uncertainty: Option<f64>,
    pub unit: String,
    /// Upstream `input_hash` bound at test time (any design edit invalidates this sign-off).
    pub bound_input_hash: ContentHash,
    /// Optional traceable calibration certificate & raw measurement samples from the test rig.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub calibration: Option<PhysicalCalibrationCertificate>,
}
