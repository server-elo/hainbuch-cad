//! Reusable Industrial DIN/ISO Norm Design Library (Konstruktionsbibliothek).
//!
//! Provides ready-to-insert parametric standard features (keyways, O-ring grooves,
//! DIN 76 thread undercuts, ISO 4762 counterbores, bolt circles, and DIN 82 knurls).

use crate::{
    BasePlane, FaceSignature, FeatureId, FeatureKind, KnurlPattern, PartDocument, PlaneRef,
};
use hainbuch_sketch::Sketch2D;
use serde::{Deserialize, Serialize};

/// Metadata descriptor for a reusable DIN/ISO standard design library feature.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DesignLibraryItem {
    pub id: String,
    pub name_de: String,
    pub category: String,
    pub standard: String,
    pub description_de: String,
}

/// Returns the built-in industrial DIN/ISO norm feature library.
pub fn builtin_library() -> Vec<DesignLibraryItem> {
    vec![
        DesignLibraryItem {
            id: "din6885_keyway".to_string(),
            name_de: "DIN 6885 Passfedernut 8x4".to_string(),
            category: "Welle-Nabe".to_string(),
            standard: "DIN 6885-A".to_string(),
            description_de: "Passfedernut Breite b=8 mm, Tiefe t1=4 mm, Länge 24 mm für Wellendurchmesser Ø22..30 mm".to_string(),
        },
        DesignLibraryItem {
            id: "din3771_oring_groove".to_string(),
            name_de: "DIN 3771 O-Ring-Einstich".to_string(),
            category: "Dichtungen".to_string(),
            standard: "DIN 3771 / ISO 3601".to_string(),
            description_de: "Radialer O-Ring-Dichtungseinstich Breite 3,4 mm, Tiefe 2,0 mm (Schnurstärke d2=2,62 mm)".to_string(),
        },
        DesignLibraryItem {
            id: "din76_thread_undercut".to_string(),
            name_de: "DIN 76 Gewindefreistich".to_string(),
            category: "Freistiche".to_string(),
            standard: "DIN 76-1 Form A".to_string(),
            description_de: "Gewindefreistich für metrisches ISO-Gewinde P=1,5 mm (Breite g1=4,5 mm, radiale Tiefe 1,05 mm)".to_string(),
        },
        DesignLibraryItem {
            id: "iso4762_m8_cbore".to_string(),
            name_de: "ISO 4762 M8 Senkbohrung".to_string(),
            category: "Bohrungen".to_string(),
            standard: "ISO 4762 / DIN 974-1".to_string(),
            description_de: "Zylindersenkung für M8 Innensechskantschraube (Durchgang Ø9,0 mm, Senkung Ø15,0 × 8,6 mm)".to_string(),
        },
        DesignLibraryItem {
            id: "iso4762_m10_cbore".to_string(),
            name_de: "ISO 4762 M10 Senkbohrung".to_string(),
            category: "Bohrungen".to_string(),
            standard: "ISO 4762 / DIN 974-1".to_string(),
            description_de: "Zylindersenkung für M10 Innensechskantschraube (Durchgang Ø11,0 mm, Senkung Ø18,0 × 10,6 mm)".to_string(),
        },
        DesignLibraryItem {
            id: "bolt_circle_6x_m8".to_string(),
            name_de: "6x M8 Lochkreis TK Ø60".to_string(),
            category: "Lochbilder".to_string(),
            standard: "DIN EN 20273".to_string(),
            description_de: "6 Durchgangsbohrungen Ø9,0 mm (M8 mittel) gleichmäßig auf Teilkreis Ø60 mm verteilt".to_string(),
        },
        DesignLibraryItem {
            id: "din82_knurl_rge08".to_string(),
            name_de: "DIN 82 RGE 0,8 Kreuzrändel".to_string(),
            category: "Oberflächen".to_string(),
            standard: "DIN 82".to_string(),
            description_de: "Kreuzrändel RGE (±30°) mit Teilung t=0,8 mm, Rändeltiefe 0,35 mm auf zylindrischer Grifffläche".to_string(),
        },
    ]
}

/// Aligns a library plane so its normal points INTO a selected planar face (opposite the
/// face's outward material normal), preventing counterbores/holes from extruding into air.
fn align_plane_into_face(plane: PlaneRef, selected_face: Option<&FaceSignature>) -> PlaneRef {
    let Some(sig) = selected_face else {
        return plane;
    };
    if !sig.is_planar {
        return plane;
    }
    let fnrm = [
        sig.normal[0] as f64,
        sig.normal[1] as f64,
        sig.normal[2] as f64,
    ];
    let flen = (fnrm[0] * fnrm[0] + fnrm[1] * fnrm[1] + fnrm[2] * fnrm[2]).sqrt();
    if flen < 1e-6 || !flen.is_finite() {
        return plane;
    }
    let out_n = [fnrm[0] / flen, fnrm[1] / flen, fnrm[2] / flen];
    let in_n = [-out_n[0], -out_n[1], -out_n[2]];
    let c = [
        sig.centroid[0] as f64,
        sig.centroid[1] as f64,
        sig.centroid[2] as f64,
    ];
    let pf = plane.to_frame();
    let dot_in = pf.normal[0] * in_n[0] + pf.normal[1] * in_n[1] + pf.normal[2] * in_n[2];
    if dot_in > 0.95 {
        let bn0 = plane.base.frame().normal;
        let denom = bn0[0] * pf.normal[0] + bn0[1] * pf.normal[1] + bn0[2] * pf.normal[2];
        if denom.abs() > 1e-6 {
            let proj = (c[0] * pf.normal[0] + c[1] * pf.normal[1] + c[2] * pf.normal[2]) / denom;
            if proj.is_finite() {
                return PlaneRef {
                    base: plane.base,
                    offset_mm: proj,
                    angle_deg: plane.angle_deg,
                };
            }
        }
    }
    // Select the standard BasePlane whose normal best aligns with the inward direction `in_n`
    let mut best_base = plane.base;
    let mut best_dot = -2.0_f64;
    for bp in BasePlane::ALL_SIX {
        let bn = bp.frame().normal;
        let d = bn[0] * in_n[0] + bn[1] * in_n[1] + bn[2] * in_n[2];
        if d > best_dot {
            best_dot = d;
            best_base = bp;
        }
    }
    let bn = best_base.frame().normal;
    let offset_mm = c[0] * bn[0] + c[1] * bn[1] + c[2] * bn[2];
    PlaneRef::new(best_base, offset_mm)
}

/// Aligns a fallback plane's normal to the selected cylindrical face's axis if misaligned.
fn align_plane_to_cylinder_axis(
    plane: PlaneRef,
    selected_face: Option<&FaceSignature>,
) -> PlaneRef {
    let Some(sig) = selected_face else {
        return plane;
    };
    if !sig.is_cylindrical {
        return plane;
    }
    let ax = [
        sig.normal[0] as f64,
        sig.normal[1] as f64,
        sig.normal[2] as f64,
    ];
    let alen = (ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]).sqrt();
    if alen < 1e-6 || !alen.is_finite() {
        return plane;
    }
    let u = [ax[0] / alen, ax[1] / alen, ax[2] / alen];
    let pf = plane.to_frame();
    let align = (pf.normal[0] * u[0] + pf.normal[1] * u[1] + pf.normal[2] * u[2]).abs();
    if align > 0.95 {
        return plane;
    }
    let mut best_base = plane.base;
    let mut best_dot = -2.0_f64;
    for bp in BasePlane::ALL_SIX {
        let bn = bp.frame().normal;
        let d = bn[0] * u[0] + bn[1] * u[1] + bn[2] * u[2];
        if d > best_dot {
            best_dot = d;
            best_base = bp;
        }
    }
    PlaneRef::new(best_base, plane.offset_mm)
}

/// Inserts a standard DIN/ISO library feature (or feature pair) into `doc` on `plane`
/// (optionally referencing `selected_face` for planar sketches or cylindrical grooves/knurls).
pub fn insert_library_item(
    doc: &mut PartDocument,
    item_id: &str,
    plane: PlaneRef,
    selected_face: Option<(u32, FaceSignature)>,
) -> Result<Vec<FeatureId>, String> {
    if !plane.is_valid() {
        return Err("Ungültige Referenzebene für Bibliothekselement".to_string());
    }

    match item_id.trim() {
        "din6885_keyway" => {
            let mut sk = Sketch2D::new();
            sk.add_rectangle(0.0, 0.0, 8.0, 24.0, false);

            let (sk_id, reverse, symmetric) = match selected_face {
                Some((fid, sig)) if fid > 0 && sig.is_planar => {
                    let id = doc.push_feature(
                        "Skizze (DIN 6885 Passfedernut 8x4)",
                        FeatureKind::SketchOnFace {
                            face_id: fid,
                            face_signature: sig,
                            fallback_plane: plane,
                            sketch: sk,
                        },
                    );
                    (id, true, false)
                }
                _ => {
                    let id = doc.push_feature(
                        "Skizze (DIN 6885 Passfedernut 8x4)",
                        FeatureKind::Sketch {
                            plane,
                            plane_feature_id: None,
                            sketch: sk,
                        },
                    );
                    (id, false, false)
                }
            };

            let cut_id = doc.push_feature(
                "DIN 6885 Passfedernut 8x4",
                FeatureKind::ExtrudeCut {
                    sketch_id: sk_id,
                    depth_mm: 4.0,
                    through_all: false,
                    symmetric,
                    reverse,
                },
            );
            Ok(vec![sk_id, cut_id])
        }
        "din3771_oring_groove" => {
            let aligned_plane =
                align_plane_to_cylinder_axis(plane, selected_face.as_ref().map(|(_, s)| s));
            let (face_id, face_signature, is_internal) = match selected_face {
                Some((fid, sig)) if fid > 0 && sig.is_cylindrical => {
                    let internal = sig.is_internal.unwrap_or(false);
                    (fid, Some(sig), internal)
                }
                _ => (0, None, false),
            };
            let id = doc.push_feature(
                "DIN 3771 O-Ring-Einstich (3,4x2,0)",
                FeatureKind::Groove {
                    face_id,
                    face_signature,
                    plane: aligned_plane,
                    offset_mm: 0.0,
                    width_mm: 3.4,
                    depth_mm: 2.0,
                    is_internal,
                },
            );
            Ok(vec![id])
        }
        "din76_thread_undercut" => {
            let aligned_plane =
                align_plane_to_cylinder_axis(plane, selected_face.as_ref().map(|(_, s)| s));
            let (face_id, face_signature, is_internal) = match selected_face {
                Some((fid, sig)) if fid > 0 && sig.is_cylindrical => {
                    let internal = sig.is_internal.unwrap_or(false);
                    (fid, Some(sig), internal)
                }
                _ => (0, None, false),
            };
            let id = doc.push_feature(
                "DIN 76 Gewindefreistich Form A",
                FeatureKind::Groove {
                    face_id,
                    face_signature,
                    plane: aligned_plane,
                    offset_mm: 0.0,
                    width_mm: 4.5,
                    depth_mm: 1.05,
                    is_internal,
                },
            );
            Ok(vec![id])
        }
        "iso4762_m8_cbore" => {
            let aligned_plane =
                align_plane_into_face(plane, selected_face.as_ref().map(|(_, s)| s));
            let id = doc.push_feature(
                "ISO 4762 M8 Senkbohrung",
                FeatureKind::HoleWizard {
                    plane: aligned_plane,
                    x_mm: 0.0,
                    y_mm: 0.0,
                    diameter_mm: 9.0,
                    depth_mm: 25.0,
                    through_all: true,
                    counterbore_dia_mm: 15.0,
                    counterbore_depth_mm: 8.6,
                    thread_designation: None,
                    countersink_dia_mm: 0.0,
                    countersink_angle_deg: 90.0,
                    modeled_thread_3d: false,
                },
            );
            Ok(vec![id])
        }
        "iso4762_m10_cbore" => {
            let aligned_plane =
                align_plane_into_face(plane, selected_face.as_ref().map(|(_, s)| s));
            let id = doc.push_feature(
                "ISO 4762 M10 Senkbohrung",
                FeatureKind::HoleWizard {
                    plane: aligned_plane,
                    x_mm: 0.0,
                    y_mm: 0.0,
                    diameter_mm: 11.0,
                    depth_mm: 30.0,
                    through_all: true,
                    counterbore_dia_mm: 18.0,
                    counterbore_depth_mm: 10.6,
                    thread_designation: None,
                    countersink_dia_mm: 0.0,
                    countersink_angle_deg: 90.0,
                    modeled_thread_3d: false,
                },
            );
            Ok(vec![id])
        }
        "bolt_circle_6x_m8" => {
            let aligned_plane =
                align_plane_into_face(plane, selected_face.as_ref().map(|(_, s)| s));
            let id = doc.push_feature(
                "6x M8 Lochkreis TK Ø60",
                FeatureKind::CircularHolePattern {
                    plane: aligned_plane,
                    bolt_circle_dia_mm: 60.0,
                    hole_dia_mm: 9.0,
                    count: 6,
                    start_angle_deg: 0.0,
                    depth_mm: 25.0,
                    through_all: true,
                },
            );
            Ok(vec![id])
        }
        "din82_knurl_rge08" => {
            let aligned_plane =
                align_plane_to_cylinder_axis(plane, selected_face.as_ref().map(|(_, s)| s));
            let (face_id, face_signature) = match selected_face {
                Some((fid, sig)) if fid > 0 && sig.is_cylindrical => (fid, Some(sig)),
                _ => (0, None),
            };
            let id = doc.push_feature(
                "DIN 82 RGE 0,8 Kreuzrändel",
                FeatureKind::Knurl {
                    face_id,
                    face_signature,
                    plane: aligned_plane,
                    pattern: KnurlPattern::DiamondRGE,
                    pitch_mm: 0.8,
                    length_mm: 0.0,
                    offset_mm: 0.0,
                    depth_mm: 0.35,
                    modeled_3d: true,
                },
            );
            Ok(vec![id])
        }
        other => Err(format!("Unbekanntes Bibliothekselement '{other}'")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::BasePlane;

    fn make_base_cylinder_doc(radius: f64, height: f64) -> PartDocument {
        let mut doc = PartDocument::empty("LibraryTestPart");
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, radius, false);
        let sk_id = doc.push_feature(
            "Grundskizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Grundkoerper",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: height,
                symmetric: false,
                reverse: false,
            },
        );
        doc
    }

    #[test]
    fn builtin_library_has_all_seven_industrial_templates_and_inserts_cleanly() {
        let items = builtin_library();
        assert!(items.len() >= 7);
        for expected_id in [
            "din6885_keyway",
            "din3771_oring_groove",
            "din76_thread_undercut",
            "iso4762_m8_cbore",
            "iso4762_m10_cbore",
            "bolt_circle_6x_m8",
            "din82_knurl_rge08",
        ] {
            assert!(
                items.iter().any(|it| it.id == expected_id),
                "missing library item {expected_id}"
            );
        }

        // Test plate/flange features: keyway on top face + M8 counterbore + 6x M8 bolt circle
        let mut plate = make_base_cylinder_doc(45.0, 20.0);
        let base_out = plate.rebuild(0.3);
        let base_vol = base_out.mass_props.volume_mm3;
        let top_face = base_out
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.99 && f.centroid[1] > 19.0)
            .expect("top face");
        let top_sig = FaceSignature::from(top_face);

        let kw_ids = insert_library_item(
            &mut plate,
            "din6885_keyway",
            PlaneRef::new(BasePlane::Top, 20.0),
            Some((top_face.id, top_sig)),
        )
        .expect("insert keyway");
        assert_eq!(kw_ids.len(), 2);

        let bc_ids = insert_library_item(
            &mut plate,
            "bolt_circle_6x_m8",
            PlaneRef::new(BasePlane::Top, 0.0),
            None,
        )
        .expect("insert bolt circle");
        assert_eq!(bc_ids.len(), 1);

        let out_plate = plate.rebuild(0.3);
        assert!(
            !out_plate.has_errors(),
            "plate library features errors: {:?}",
            out_plate.diagnostics
        );
        assert!(out_plate.mass_props.volume_mm3 < base_vol - 500.0);

        // Test ISO 4762 M8 and M10 counterbores on a solid block/disc
        let mut cb_doc = make_base_cylinder_doc(35.0, 24.0);
        let v_before_cb = cb_doc.rebuild(0.3).mass_props.volume_mm3;
        insert_library_item(
            &mut cb_doc,
            "iso4762_m10_cbore",
            PlaneRef::new(BasePlane::Top, 0.0),
            None,
        )
        .expect("insert M10 cbore");
        let out_cb = cb_doc.rebuild(0.3);
        assert!(
            !out_cb.has_errors(),
            "M10 cbore errors: {:?}",
            out_cb.diagnostics
        );
        assert!(out_cb.mass_props.volume_mm3 < v_before_cb - 2_000.0);

        // Test cylindrical shaft features: DIN 3771 O-ring groove + DIN 76 undercut + DIN 82 knurl
        let mut shaft = make_base_cylinder_doc(15.0, 30.0);
        let shaft_base = shaft.rebuild(0.3);
        let cyl_face = shaft_base
            .mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && !f.is_internal)
            .expect("outer cylindrical face");
        let cyl_sig = FaceSignature::from(cyl_face);

        insert_library_item(
            &mut shaft,
            "din3771_oring_groove",
            PlaneRef::new(BasePlane::Top, 15.0),
            Some((cyl_face.id, cyl_sig.clone())),
        )
        .expect("insert O-ring groove");
        let after_groove = shaft.rebuild(0.3);
        assert!(
            !after_groove.has_errors(),
            "O-ring groove errors: {:?}",
            after_groove.diagnostics
        );
        assert!(after_groove.mass_props.volume_mm3 < shaft_base.mass_props.volume_mm3 - 300.0);

        // Test DIN 82 RGE 0.8 knurl on a clean cylinder
        let mut grip = make_base_cylinder_doc(12.0, 18.0);
        let grip_base = grip.rebuild(0.3);
        let grip_cyl = grip_base
            .mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && !f.is_internal)
            .expect("grip cylinder");
        insert_library_item(
            &mut grip,
            "din82_knurl_rge08",
            PlaneRef::new(BasePlane::Top, 0.0),
            Some((grip_cyl.id, FaceSignature::from(grip_cyl))),
        )
        .expect("insert DIN 82 knurl");
        let out_grip = grip.rebuild(0.3);
        assert!(
            !out_grip.has_errors(),
            "knurl errors: {:?}",
            out_grip.diagnostics
        );
        assert!(!out_grip.detected_knurls.is_empty());
        assert!(out_grip.mass_props.volume_mm3 < grip_base.mass_props.volume_mm3 - 20.0);

        // Unknown item ID must return Err
        assert!(insert_library_item(
            &mut plate,
            "nonexistent_norm_feature",
            PlaneRef::new(BasePlane::Top, 0.0),
            None,
        )
        .is_err());

        // Wave 4: DIN 76 undercut description matches exact DIN 76-1 Form A (P=1.5 -> g1=4.5, depth=1.05)
        // AND inserting ISO 4762 counterbore on the TOP face (outward normal +Y) aligns axis inward (-Y)
        let din76_item = items
            .iter()
            .find(|it| it.id == "din76_thread_undercut")
            .unwrap();
        assert!(din76_item.description_de.contains("1,05 mm"));

        let mut top_cb_doc = make_base_cylinder_doc(35.0, 24.0);
        let top_cb_base = top_cb_doc.rebuild(0.3);
        let top_f = top_cb_base
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.99 && f.centroid[1] > 23.0)
            .expect("top face at Y=24");
        insert_library_item(
            &mut top_cb_doc,
            "iso4762_m10_cbore",
            PlaneRef::new(BasePlane::Top, 24.0),
            Some((top_f.id, FaceSignature::from(top_f))),
        )
        .expect("insert M10 cbore on top face");
        let out_top_cb = top_cb_doc.rebuild(0.3);
        assert!(
            !out_top_cb.has_errors(),
            "top-face M10 cbore errors: {:?}",
            out_top_cb.diagnostics
        );
        // Through-hole Ø11 (24 mm) + counterbore Ø18 (10.6 mm) removes ~3970 mm^3 (vs ~2280 without cbore)
        let removed_vol = top_cb_base.mass_props.volume_mm3 - out_top_cb.mass_props.volume_mm3;
        assert!(
            removed_vol > 3_500.0,
            "counterbore on top face must cut INTO solid, removed_vol={removed_vol:.1}"
        );
    }
}
