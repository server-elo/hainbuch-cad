use crate::eval::extend_sweep_cutter_spine;
use crate::naming::resolve_faces;
use crate::*;
use hainbuch_kernel::{BrepSolid, RenderMesh};
use hainbuch_sketch::Sketch2D;
use std::collections::HashMap;

#[test]
fn sample_hainbuch_flange_rebuilds_cleanly() {
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.15);
    assert!(
        out.diagnostics.is_empty(),
        "unexpected diagnostics: {:?}",
        out.diagnostics
    );
    assert!(out.solid.is_some());
    assert!(out.mass_props.volume_mm3 > 100_000.0);
    assert!(out.mass_grams > 1000.0); // > 1 kg of alloy steel
    assert!(!out.mesh.indices.is_empty());
    assert!(!out.mesh.edge_positions.is_empty());
}

#[test]
fn analytical_slot_and_topological_edge_naming_survive_edit() {
    let mut doc = PartDocument::empty("SlotPlate");
    let mut sk_plate = Sketch2D::new();
    sk_plate.add_rectangle(0.0, 0.0, 100.0, 60.0, false);
    let s1 = doc.push_feature(
        "Skizze1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_plate,
        },
    );
    doc.push_feature(
        "Austragen1",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut sk_slot = Sketch2D::new();
    sk_slot.add_slot(-20.0, 0.0, 20.0, 0.0, 14.0, false);
    let s2 = doc.push_feature(
        "Skizze2 (Langloch)",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_slot,
        },
    );
    doc.push_feature(
        "Schnitt1 (Langloch)",
        FeatureKind::ExtrudeCut {
            sketch_id: s2,
            depth_mm: 20.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );

    let pre = doc.rebuild(0.2);
    assert!(pre.diagnostics.is_empty(), "{:?}", pre.diagnostics);
    // Grab a circular arc edge of the slot via semantic signature
    let slot_edge = pre
        .mesh
        .edges
        .iter()
        .find(|e| e.is_circular && (e.radius_mm - 7.0).abs() < 0.2)
        .expect("analytical cylindrical slot edge R=7mm");
    let sig = EdgeSignature::from(slot_edge);

    doc.push_feature(
        "Verrundung1",
        FeatureKind::Fillet {
            edge_ids: vec![slot_edge.id],
            edge_signatures: vec![sig],
            radius_mm: 1.5,
            radius_end_mm: None,
        },
    );

    let out1 = doc.rebuild(0.2);
    assert!(out1.diagnostics.is_empty(), "{:?}", out1.diagnostics);

    // Edit plate width upstream (100 -> 120 mm) and verify targeted fillet still resolves cleanly!
    if let FeatureKind::Sketch { sketch, .. } = &mut doc.features[0].kind {
        if let hainbuch_sketch::SketchEntity::Rectangle { width, .. } = &mut sketch.entities[0] {
            *width = 120.0;
        }
    }
    let out2 = doc.rebuild(0.2);
    assert!(out2.diagnostics.is_empty(), "{:?}", out2.diagnostics);
    assert!(out2.mass_props.volume_mm3 > out1.mass_props.volume_mm3);
}

#[test]
fn m3_draft_sweep_rib_and_patterns_build_cleanly() {
    let mut doc = PartDocument::empty("M3_Casting_Manifold");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 90.0, 60.0, false);
    let s1 = doc.push_feature(
        "Skizze1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Austragen1",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );
    doc.push_feature(
        "Formschräge1 (5°)",
        FeatureKind::Draft {
            neutral_plane: PlaneRef::new(BasePlane::Top, 0.0),
            angle_deg: 5.0,
        },
    );
    doc.push_feature(
        "Rippe1",
        FeatureKind::Rib {
            plane: PlaneRef::new(BasePlane::Top, 30.0),
            x1_mm: -30.0,
            y1_mm: 0.0,
            x2_mm: 30.0,
            y2_mm: 0.0,
            thickness_mm: 8.0,
            height_mm: 14.0,
        },
    );
    doc.push_feature(
        "Kühlkanal1 (3D Sweep)",
        FeatureKind::SweepPipe {
            spine_points: vec![[-55.0, 14.0, 0.0], [0.0, 14.0, 12.0], [55.0, 14.0, 0.0]],
            spine_sketch_3d_id: None,
            outer_dia_mm: 10.0,
            wall_mm: 0.0,
            cut: true,
        },
    );

    let out = doc.rebuild(0.25);
    assert!(out.diagnostics.is_empty(), "{:?}", out.diagnostics);
    assert!(out.solid.is_some());
    assert!(out.mass_props.volume_mm3 > 100_000.0);

    // Also test Linear Pattern on a small block
    let mut pat_doc = PartDocument::empty("PatternTest");
    let mut psk = Sketch2D::new();
    psk.add_rectangle(0.0, 0.0, 15.0, 15.0, false);
    let ps = pat_doc.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: psk,
        },
    );
    pat_doc.push_feature(
        "Boss",
        FeatureKind::ExtrudeBoss {
            sketch_id: ps,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );
    pat_doc.push_feature(
        "Muster",
        FeatureKind::LinearPattern {
            count_x: 3,
            spacing_x_mm: 25.0,
            count_z: 2,
            spacing_z_mm: 25.0,
        },
    );
    let pat_out = pat_doc.rebuild(0.3);
    assert!(
        !pat_out.has_errors(),
        "unexpected errors: {:?}",
        pat_out.diagnostics
    );
    assert_eq!(
        pat_out
            .diagnostics
            .iter()
            .filter(|d| d.code == DiagCode::MultipleSolids && d.severity == Severity::Warning)
            .count(),
        1
    );
    // 6 blocks * 15*15*10 = 13,500 mm³
    assert!((pat_out.mass_props.volume_mm3 - 13_500.0).abs() < 20.0);
}

#[test]
fn inconsistent_sketch_blocks_dependent_extrude() {
    let mut doc = PartDocument::empty("BrokenSketch");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 40.0, 20.0, false);
    let p1 = sk.add_point(0.0, 0.0, true);
    let p2 = sk.add_point(10.0, 0.0, false);
    sk.add_constraint(hainbuch_sketch::SketchConstraint::Distance {
        id: 0,
        a: p1,
        b: p2,
        value: 50.0,
    });
    sk.add_constraint(hainbuch_sketch::SketchConstraint::HorizontalDistance {
        id: 0,
        a: p1,
        b: p2,
        value: 80.0,
    });
    sk.add_constraint(hainbuch_sketch::SketchConstraint::VerticalDistance {
        id: 0,
        a: p1,
        b: p2,
        value: 0.0,
    });
    let sid = doc.push_feature(
        "Skizze1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Austragen1",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );
    let out = doc.rebuild(0.2);
    assert!(out.solid.is_none());
    assert!(out
        .diagnostics
        .iter()
        .any(|d| d.severity == Severity::Error && d.code == DiagCode::SketchInconsistent));
    assert!(out
        .diagnostics
        .iter()
        .any(|d| d.severity == Severity::Error && d.code == DiagCode::MissingReference));
}

#[test]
fn cut_without_base_body_reports_error() {
    let mut doc = PartDocument::empty("CutNoBase");
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 15.0, false);
    let sid = doc.push_feature(
        "Skizze1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Schnitt1",
        FeatureKind::ExtrudeCut {
            sketch_id: sid,
            depth_mm: 10.0,
            through_all: false,
            symmetric: false,
            reverse: false,
        },
    );
    let out = doc.rebuild(0.2);
    assert!(out.solid.is_none());
    assert!(out
        .diagnostics
        .iter()
        .any(|d| d.severity == Severity::Error && d.code == DiagCode::NoBaseBody));
}

#[test]
fn cut_with_missing_sketch_keeps_body() {
    let mut doc = PartDocument::empty("CutMissingSketch");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 30.0, 20.0, false);
    let sid = doc.push_feature(
        "Skizze1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Austragen1",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );
    let vol_before = doc.rebuild(0.2).mass_props.volume_mm3;
    doc.push_feature(
        "SchnittFehlt",
        FeatureKind::ExtrudeCut {
            sketch_id: 999,
            depth_mm: 10.0,
            through_all: false,
            symmetric: false,
            reverse: false,
        },
    );
    let out = doc.rebuild(0.2);
    assert!(out.solid.is_some());
    assert!((out.mass_props.volume_mm3 - vol_before).abs() < 1e-3);
    assert!(out
        .diagnostics
        .iter()
        .any(|d| d.severity == Severity::Error && d.code == DiagCode::MissingReference));
}

#[test]
fn schema_v1_document_migrates() {
    let doc = PartDocument::sample_hainbuch_flange();
    let mut val = serde_json::to_value(&doc).unwrap();
    val.as_object_mut().unwrap().remove("schema_version");
    let json = serde_json::to_string(&val).unwrap();
    let migrated = PartDocument::from_json_str(&json).expect("v1 migration");
    assert_eq!(migrated.schema_version, CURRENT_SCHEMA_VERSION);
    let out = migrated.rebuild(0.2);
    assert!(out.diagnostics.is_empty(), "{:?}", out.diagnostics);
}

#[test]
fn future_schema_version_rejected() {
    let doc = PartDocument::empty("FutureDoc");
    let mut val = serde_json::to_value(&doc).unwrap();
    val.as_object_mut()
        .unwrap()
        .insert("schema_version".into(), serde_json::Value::from(999));
    let json = serde_json::to_string(&val).unwrap();
    let err = PartDocument::from_json_str(&json).unwrap_err();
    assert!(matches!(
        err,
        CoreError::UnsupportedVersion {
            found: 999,
            supported: CURRENT_SCHEMA_VERSION
        }
    ));
}

#[test]
fn duplicate_feature_ids_rejected() {
    let mut doc = PartDocument::empty("DupIds");
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 10.0, false);
    doc.push_feature(
        "S1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk.clone(),
        },
    );
    doc.features.push(FeatureNode {
        id: 1,
        name: "Dup".into(),
        suppressed: false,
        folder: None,
        kind: FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    });
    let json = serde_json::to_string(&doc).unwrap();
    let err = PartDocument::from_json_str(&json).unwrap_err();
    assert!(matches!(err, CoreError::InvalidDocument(_)));
}

#[test]
fn ambiguous_edge_reference_reports_error() {
    let mut doc = PartDocument::empty("AmbiguousPlate");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 100.0, 60.0, false);
    let sid = doc.push_feature(
        "Skizze1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Austragen1",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );
    let vol_plate = doc.rebuild(0.2).mass_props.volume_mm3;

    doc.push_feature(
        "VerrundungAmbig",
        FeatureKind::Fillet {
            edge_ids: Vec::new(),
            edge_signatures: vec![EdgeSignature {
                midpoint: [0.0, 15.0, 0.0],
                length_mm: 100.0,
                is_circular: false,
                curve_type: Some(CurveKind::Line),
                tangent: Some([1.0, 0.0, 0.0]),
                ..Default::default()
            }],
            radius_mm: 2.0,
            radius_end_mm: None,
        },
    );
    let out = doc.rebuild(0.2);
    assert!(out
        .diagnostics
        .iter()
        .any(|d| d.severity == Severity::Error && d.code == DiagCode::AmbiguousReference));
    assert!((out.mass_props.volume_mm3 - vol_plate).abs() < 1e-3);
}

#[test]
fn corner_fillet_follows_upstream_resize() {
    let mut doc = PartDocument::empty("CornerPlate");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 100.0, 60.0, false);
    let sid = doc.push_feature(
        "Skizze1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Austragen1",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );
    let pre = doc.rebuild(0.2);
    let edge = pre
        .mesh
        .edges
        .iter()
        .find(|e| {
            e.curve_type == CurveKind::Line
                && (e.length_mm - 15.0).abs() < 0.1
                && (e.midpoint[0] - 50.0).abs() < 0.5
                && (e.midpoint[2] + 30.0).abs() < 0.5
        })
        .expect("front-right vertical corner edge");
    let sig = EdgeSignature::from(edge);

    doc.push_feature(
        "VerrundungEcke",
        FeatureKind::Fillet {
            edge_ids: vec![edge.id],
            edge_signatures: vec![sig],
            radius_mm: 3.0,
            radius_end_mm: None,
        },
    );
    let out1 = doc.rebuild(0.2);
    assert!(out1.diagnostics.is_empty(), "{:?}", out1.diagnostics);

    if let FeatureKind::Sketch { sketch, .. } = &mut doc.features[0].kind {
        if let hainbuch_sketch::SketchEntity::Rectangle { width, .. } = &mut sketch.entities[0] {
            *width = 120.0;
        }
    }
    let out2 = doc.rebuild(0.2);
    assert!(!out2.has_errors(), "{:?}", out2.diagnostics);
    let unfilleted_120 = 120.0 * 60.0 * 15.0;
    let expected_loss = (1.0 - std::f64::consts::FRAC_PI_4) * 9.0 * 15.0; // ~28.97 mm³
    let actual_loss = unfilleted_120 - out2.mass_props.volume_mm3;
    assert!(
        (actual_loss - expected_loss).abs() < 5.0,
        "expected loss ~{expected_loss}, got {actual_loss}"
    );
}

#[test]
fn incremental_rebuild_matches_full_and_reuses_prefix() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let n = doc.features.len();
    let mut cache = RebuildCache::default();

    let o1 = doc.rebuild_incremental(&mut cache, 0.18);
    assert_eq!(o1.reused_features, 0);
    assert_eq!(o1.evaluated_features, n);
    assert!(o1.diagnostics.is_empty());

    let o2 = doc.rebuild_incremental(&mut cache, 0.18);
    assert_eq!(o2.reused_features, n);
    assert_eq!(o2.evaluated_features, 0);
    let rel_diff =
        (o1.mass_props.volume_mm3 - o2.mass_props.volume_mm3).abs() / o1.mass_props.volume_mm3;
    assert!(rel_diff < 1e-9);

    // Edit last feature via bound parameter (Fillet radius 1.0 -> 0.8)
    doc.set_parameter("Verrundung_R", "0.8", "mm", "Kantenverrundung");
    let o3 = doc.rebuild_incremental(&mut cache, 0.18);
    assert_eq!(o3.reused_features, n - 1);
    assert_eq!(o3.evaluated_features, 1);
    let full3 = doc.rebuild(0.18);
    let rel3 = (o3.mass_props.volume_mm3 - full3.mass_props.volume_mm3).abs()
        / full3.mass_props.volume_mm3;
    assert!(rel3 < 1e-6);
    assert_eq!(o3.diagnostics, full3.diagnostics);

    // Edit first feature via bound parameter (Flange OD 110 -> 104 mm)
    doc.set_parameter("Flansch_D", "104", "mm", "Aussendurchmesser Grundflansch");
    let o4 = doc.rebuild_incremental(&mut cache, 0.18);
    assert_eq!(o4.reused_features, 0);
    assert_eq!(o4.evaluated_features, n);

    // Rollback
    doc.rollback_count = Some(n - 2);
    let o5 = doc.rebuild_incremental(&mut cache, 0.18);
    assert_eq!(o5.reused_features, n - 2);
    assert_eq!(o5.evaluated_features, 0);
    let full5 = doc.rebuild(0.18);
    let rel5 = (o5.mass_props.volume_mm3 - full5.mass_props.volume_mm3).abs()
        / full5.mass_props.volume_mm3;
    assert!(rel5 < 1e-6);
}

#[test]
fn suppress_toggle_invalidates_from_toggled_feature() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let mut cache = RebuildCache::default();
    let _ = doc.rebuild_incremental(&mut cache, 0.18);

    let j = 3;
    doc.features[j].suppressed = true;
    let out = doc.rebuild_incremental(&mut cache, 0.18);
    assert_eq!(out.reused_features, j);
}

#[test]
fn plane_ref_angle_rotates_frame() {
    let p = PlaneRef::with_angle(BasePlane::Top, 10.0, 30.0);
    let f = p.to_frame();
    let rad = 30.0_f64.to_radians();
    assert!((f.origin[1] - 10.0).abs() < 1e-9);
    assert!((f.u_axis[0] - 1.0).abs() < 1e-9);
    assert!((f.normal[1] - rad.cos()).abs() < 1e-9);
    assert!((f.normal[2] - rad.sin()).abs() < 1e-9);
    // Orthonormality check
    let len_n =
        (f.normal[0] * f.normal[0] + f.normal[1] * f.normal[1] + f.normal[2] * f.normal[2]).sqrt();
    let dot_un = f.u_axis[0] * f.normal[0] + f.u_axis[1] * f.normal[1] + f.u_axis[2] * f.normal[2];
    let dot_vn = f.v_axis[0] * f.normal[0] + f.v_axis[1] * f.normal[1] + f.v_axis[2] * f.normal[2];
    assert!((len_n - 1.0).abs() < 1e-9);
    assert!(dot_un.abs() < 1e-9);
    assert!(dot_vn.abs() < 1e-9);
}

#[test]
fn sketch_on_angled_ref_plane_extrudes() {
    let mut doc = PartDocument::empty("AngledPlaneTest");
    let plane = PlaneRef::with_angle(BasePlane::Top, 0.0, 30.0);
    doc.push_feature(
        "Bezugsebene1",
        FeatureKind::RefPlane {
            plane,
            definition: None,
            visible: true,
        },
    );
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 10.0, false);
    let sid = doc.push_feature(
        "Skizze1",
        FeatureKind::Sketch {
            plane,
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Austragen1",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let out = doc.rebuild(0.2);
    assert!(!out.has_errors(), "diagnostics: {:?}", out.diagnostics);
    assert_eq!(out.reference_geometry.len(), 1);
    let expected_vol = std::f64::consts::PI * 100.0 * 20.0;
    let rel = (out.mass_props.volume_mm3 - expected_vol).abs() / expected_vol;
    assert!(
        rel < 0.01,
        "expected vol ~{expected_vol}, got {}",
        out.mass_props.volume_mm3
    );
}

#[test]
fn circular_pattern_uses_ref_axis() {
    let mut doc = PartDocument::empty("PatternRefAxis");
    let ax_id = doc.push_feature(
        "Bezugsachse1",
        FeatureKind::RefAxis {
            origin: [0.0, 0.0, 0.0],
            direction: [0.0, 2.0, 0.0], // non-unit direction gets normalized
        },
    );
    let mut sk = Sketch2D::new();
    sk.add_circle(25.0, 0.0, 5.0, false);
    let sid = doc.push_feature(
        "Skizze1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Zapfen1",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );
    doc.push_feature(
        "Kreismuster1",
        FeatureKind::CircularBodyPattern {
            axis_plane: PlaneRef::new(BasePlane::Top, 0.0),
            axis_ref: Some(ax_id),
            count: 4,
            total_angle_deg: 360.0,
        },
    );
    let out = doc.rebuild(0.2);
    assert!(!out.has_errors(), "diagnostics: {:?}", out.diagnostics);
    let single_vol = std::f64::consts::PI * 25.0 * 10.0;
    let expected_vol = 4.0 * single_vol;
    let rel = (out.mass_props.volume_mm3 - expected_vol).abs() / expected_vol;
    assert!(
        rel < 0.02,
        "expected 4x vol ~{expected_vol}, got {}",
        out.mass_props.volume_mm3
    );
}

#[test]
fn ref_axis_zero_direction_is_invalid() {
    let mut doc = PartDocument::empty("ZeroAxis");
    doc.push_feature(
        "AchseNull",
        FeatureKind::RefAxis {
            origin: [0.0, 0.0, 0.0],
            direction: [0.0, 0.0, 0.0],
        },
    );
    let out = doc.rebuild(0.2);
    assert!(out.has_errors());
    assert_eq!(out.diagnostics[0].code, DiagCode::InvalidParameter);
}

#[test]
fn move_feature_reorders_and_preserves_ids() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let orig_ids: Vec<FeatureId> = doc.features.iter().map(|f| f.id).collect();
    let last_id = *orig_ids.last().unwrap();
    assert!(doc.move_feature(last_id, 2));
    assert_eq!(doc.features[2].id, last_id);
    let mut sorted = doc.features.iter().map(|f| f.id).collect::<Vec<_>>();
    sorted.sort();
    let mut orig_sorted = orig_ids.clone();
    orig_sorted.sort();
    assert_eq!(sorted, orig_sorted);
    assert!(!doc.move_feature(last_id, 2)); // no-op returns false
    assert!(!doc.move_feature(99999, 0)); // missing returns false
}

#[test]
fn configurations_save_switch_and_restore_suppression() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let last_idx = doc.features.len() - 1;
    let fillet_id = doc.features[last_idx].id;
    assert!(!doc.features[last_idx].suppressed);

    doc.save_configuration("Voll");
    assert_eq!(doc.active_configuration.as_deref(), Some("Voll"));

    doc.features[last_idx].suppressed = true;
    doc.save_configuration("Rohling");
    assert_eq!(doc.active_configuration.as_deref(), Some("Rohling"));

    assert!(doc.activate_configuration("Voll"));
    assert!(!doc.feature(fillet_id).unwrap().suppressed);
    assert_eq!(doc.active_configuration.as_deref(), Some("Voll"));

    assert!(doc.activate_configuration("Rohling"));
    assert!(doc.feature(fillet_id).unwrap().suppressed);

    assert!(doc.delete_configuration("Rohling"));
    assert_eq!(doc.configurations.len(), 1);
}

#[test]
fn feature_folder_does_not_invalidate_rebuild_cache() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let n = doc.features.len();
    let mut cache = RebuildCache::default();

    let o1 = doc.rebuild_incremental(&mut cache, 0.18);
    assert_eq!(o1.evaluated_features, n);

    let fid = doc.features[4].id;
    assert!(doc.set_feature_folder(fid, Some("  Bohrungen  ".into())));
    assert_eq!(
        doc.feature(fid).unwrap().folder.as_deref(),
        Some("Bohrungen")
    );
    doc.features[4].name = "Umbenannt".into();

    let o2 = doc.rebuild_incremental(&mut cache, 0.18);
    assert_eq!(o2.reused_features, n);
    assert_eq!(o2.evaluated_features, 0);
}

#[test]
fn global_parameters_drive_extrude_depth_and_volume() {
    let mut doc = PartDocument::empty("ParamBlock");
    doc.set_parameter("H", "20", "mm", "Blockhoehe");
    doc.set_parameter("DoubleH", "H * 2", "mm", "Doppelte Hoehe");

    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 30.0, 30.0, false);
    let sk_id = doc.push_feature(
        "Skizze1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    let ext_id = doc.push_feature(
        "Austragen1",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 5.0, // overridden by binding
            symmetric: false,
            reverse: false,
        },
    );
    doc.bind_parameter(ext_id, "depth_mm", "H");

    let o1 = doc.rebuild(0.2);
    assert!(!o1.has_errors(), "unexpected errors: {:?}", o1.diagnostics);
    assert!((o1.mass_props.volume_mm3 - 18_000.0).abs() < 10.0);

    doc.bind_parameter(ext_id, "depth_mm", "DoubleH");
    let o2 = doc.rebuild(0.2);
    assert!(!o2.has_errors());
    assert!((o2.mass_props.volume_mm3 - 36_000.0).abs() < 10.0);
}

#[test]
fn sketch_on_face_follows_upstream_extrude_height() {
    let mut doc = PartDocument::empty("FaceSketchPart");
    let mut sk1 = Sketch2D::new();
    sk1.add_rectangle(-25.0, -25.0, 25.0, 25.0, false);
    let sk1_id = doc.push_feature(
        "BasisSkizze",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    let ext1_id = doc.push_feature(
        "BasisBlock",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk1_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    let initial = doc.rebuild(0.2);
    let top_face = initial
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("top face");
    let top_sig = FaceSignature::from(top_face);

    let mut sk2 = Sketch2D::new();
    sk2.add_circle(0.0, 0.0, 10.0, false);
    let sk2_id = doc.push_feature(
        "SkizzeAufOberseite",
        FeatureKind::SketchOnFace {
            face_id: top_face.id,
            face_signature: top_sig,
            fallback_plane: PlaneRef::new(BasePlane::Top, 20.0),
            sketch: sk2,
        },
    );
    doc.push_feature(
        "Zapfen",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk2_id,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );

    let out1 = doc.rebuild(0.2);
    assert!(!out1.has_errors(), "errors: {:?}", out1.diagnostics);
    assert!((out1.mass_props.bbox_max[1] - 35.0).abs() < 0.5);

    // Increase base block height from 20 -> 45 mm; top boss must ride along to Y=60 mm!
    if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut doc.feature_mut(ext1_id).unwrap().kind {
        *depth_mm = 45.0;
    }
    let out2 = doc.rebuild(0.2);
    assert!(
        !out2.has_errors(),
        "errors after height resize: {:?}",
        out2.diagnostics
    );
    assert!(
        (out2.mass_props.bbox_max[1] - 60.0).abs() < 0.5,
        "expected boss to follow face to Y=60, got {}",
        out2.mass_props.bbox_max[1]
    );
}

#[test]
fn asymmetric_chamfer_boolean_common_and_dag_move_guard() {
    let mut doc = PartDocument::empty("Stage2Comb");
    let mut sk1 = Sketch2D::new();
    sk1.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
    let s1 = doc.push_feature(
        "S1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    let e1 = doc.push_feature(
        "E1",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    // Moving ExtrudeBoss before its referenced Sketch must be blocked by DAG guard
    assert!(doc.move_feature_checked(e1, 0).is_err());

    doc.push_feature(
        "AsymFase",
        FeatureKind::AsymmetricChamfer {
            edge_ids: vec![1],
            edge_signatures: Vec::new(),
            dist1_mm: 1.5,
            dist2_mm: 3.0,
        },
    );
    let mut sk2 = Sketch2D::new();
    sk2.add_circle(0.0, 0.0, 18.0, false);
    let s2 = doc.push_feature(
        "S2",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk2,
        },
    );
    doc.push_feature(
        "Schnittmenge",
        FeatureKind::BooleanCombine {
            op: BooleanOp::Common,
            secondary_sketch_id: s2,
            depth_mm: 30.0,
            symmetric: true,
        },
    );

    let out = doc.rebuild(0.2);
    assert!(!out.has_errors(), "errors: {:?}", out.diagnostics);
    assert!(out.mass_props.volume_mm3 > 10_000.0 && out.mass_props.volume_mm3 < 22_000.0);
    assert!(out.dag.parents_of(e1).contains(&s1));
}

#[test]
fn broken_sketch_on_face_preserves_last_valid_solid_and_blocks_parent_delete() {
    let mut doc = PartDocument::empty("BrokenRefPart");
    let mut sk1 = Sketch2D::new();
    sk1.add_rectangle(-20.0, -20.0, 20.0, 20.0, false);
    let sk1_id = doc.push_feature(
        "Sk1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    let ext1_id = doc.push_feature(
        "Block1",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk1_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    // Deleting Sk1 while Block1 references it MUST be blocked!
    assert!(doc.delete_feature_checked(sk1_id).is_err());

    // Attach a SketchOnFace referencing a non-existent diagonal planar face (normal [0.707, 0.707, 0])
    let broken_sig = FaceSignature {
        centroid: [0.0, 20.0, 0.0],
        normal: [0.707, 0.707, 0.0],
        is_planar: true,
        is_cylindrical: false,
        radius_mm: 0.0,
        surface_type: Some(SurfaceKind::Plane),
        area_mm2: Some(1600.0),
        bbox_min: None,
        bbox_max: None,
        is_internal: None,
        adjacency_hash: 0,
        ..Default::default()
    };
    let mut sk2 = Sketch2D::new();
    sk2.add_circle(0.0, 0.0, 8.0, false);
    let sk2_id = doc.push_feature(
        "SkizzeGebrochen",
        FeatureKind::SketchOnFace {
            face_id: 999,
            face_signature: broken_sig,
            fallback_plane: PlaneRef::new(BasePlane::Top, 20.0),
            sketch: sk2,
        },
    );
    let ext2_id = doc.push_feature(
        "ZapfenGebrochen",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk2_id,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );

    // Deleting Block1 while SkizzeGebrochen depends on it must also be blocked!
    assert!(doc.delete_feature_checked(ext1_id).is_err());

    let out = doc.rebuild(0.2);
    // Must report MissingReference errors for both the broken SketchOnFace and downstream ExtrudeBoss
    assert!(out.has_errors());
    assert!(out
        .diagnostics
        .iter()
        .any(|d| d.feature_id == sk2_id && d.code == DiagCode::MissingReference));
    assert!(out
        .diagnostics
        .iter()
        .any(|d| d.feature_id == ext2_id && d.code == DiagCode::MissingReference));
    // AND last valid solid (20x20x20 = 8,000 mm^3) MUST remain intact — NOT silently extruded on fallback plane!
    assert!(out.solid.is_some());
    assert!(
        (out.mass_props.volume_mm3 - 8_000.0).abs() < 20.0,
        "expected preserved base block volume 8000 mm^3, got {}",
        out.mass_props.volume_mm3
    );

    // Deleting leaf features in reverse order succeeds cleanly
    assert!(doc.delete_feature_checked(ext2_id).is_ok());
    assert!(doc.delete_feature_checked(sk2_id).is_ok());
}

#[test]
fn dag_enforces_body_history_move_and_suppression_cascade() {
    let mut doc = PartDocument::empty("DagAuthorityTest");
    let mut sk1 = Sketch2D::new();
    sk1.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
    let s1 = doc.push_feature(
        "Sk1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    let e1 = doc.push_feature(
        "Boss1",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let f1 = doc.push_feature(
        "Fillet1",
        FeatureKind::Fillet {
            edge_ids: Vec::new(),
            edge_signatures: Vec::new(),
            radius_mm: 1.5,
            radius_end_mm: None,
        },
    );

    // Moving Fillet before the sole ExtrudeBoss MUST be blocked by body-history DAG check!
    assert!(doc.move_feature_checked(f1, 0).is_err());
    assert!(doc.move_feature_checked(f1, 1).is_err());

    // Suppressing Sk1 MUST cascade-suppress Boss1 and Fillet1 cleanly!
    let cascaded = doc
        .set_feature_suppressed_checked(s1, true)
        .expect("suppress cascade");
    assert!(cascaded.contains(&e1));
    assert!(cascaded.contains(&f1));
    assert!(doc.feature(e1).unwrap().suppressed);
    assert!(doc.feature(f1).unwrap().suppressed);

    // Unsuppressing Boss1 while its sketch Sk1 is still suppressed MUST be blocked!
    assert!(doc.set_feature_suppressed_checked(e1, false).is_err());
    assert!(doc.set_feature_suppressed_checked(s1, false).is_ok());
    assert!(doc.set_feature_suppressed_checked(e1, false).is_ok());
    assert!(doc.set_feature_suppressed_checked(f1, false).is_ok());
}

#[test]
fn step_export_reimport_preserves_volume_bbox_and_supports_downstream_boolean() {
    let orig = PartDocument::sample_hainbuch_flange();
    let out_orig = orig.rebuild(0.25);
    let solid_orig = out_orig.solid.expect("flange solid");
    let step_path =
        std::env::temp_dir().join(format!("hainbuch_step_rt_{}.step", std::process::id()));
    solid_orig.export_step(&step_path).expect("export STEP");

    let mut reimp = PartDocument::empty("ReimportedFlange");
    reimp.push_feature(
        "STEP Import",
        FeatureKind::ImportedStep {
            path: step_path.clone(),
        },
    );
    let out_imp = reimp.rebuild(0.25);
    assert!(
        !out_imp.has_errors(),
        "reimport errors: {:?}",
        out_imp.diagnostics
    );
    let vol_diff_pct = ((out_imp.mass_props.volume_mm3 - out_orig.mass_props.volume_mm3).abs()
        / out_orig.mass_props.volume_mm3)
        * 100.0;
    assert!(
        vol_diff_pct < 0.05,
        "STEP round-trip volume drift {vol_diff_pct:.4}%"
    );
    for k in 0..3 {
        assert!((out_imp.mass_props.bbox_min[k] - out_orig.mass_props.bbox_min[k]).abs() < 0.05);
        assert!((out_imp.mass_props.bbox_max[k] - out_orig.mass_props.bbox_max[k]).abs() < 0.05);
    }

    // Downstream boolean hole cut MUST succeed cleanly on the re-imported STEP B-Rep solid!
    reimp.push_feature(
        "Zusatzbohrung",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            x_mm: 24.0,
            y_mm: 0.0,
            diameter_mm: 6.0,
            depth_mm: 50.0,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    let out_cut = reimp.rebuild(0.25);
    assert!(
        !out_cut.has_errors(),
        "cut on imported STEP failed: {:?}",
        out_cut.diagnostics
    );
    assert!(out_cut.mass_props.volume_mm3 < out_imp.mass_props.volume_mm3 - 300.0);
    let _ = std::fs::remove_file(&step_path);
}

#[test]
fn six_standard_planes_and_visibility_toggle_work() {
    let mut doc = PartDocument::empty("SixPlanes");
    let out = doc.rebuild(0.2);
    assert_eq!(out.resolved_planes.len(), 6);
    assert!(out.resolved_planes[BasePlane::Front.index()].visible);
    assert!(!out.resolved_planes[BasePlane::Back.index()].visible);
    assert!(out.resolved_planes[BasePlane::Top.index()].visible);
    assert!(!out.resolved_planes[BasePlane::Bottom.index()].visible);
    assert!(out.resolved_planes[BasePlane::Right.index()].visible);
    assert!(!out.resolved_planes[BasePlane::Left.index()].visible);

    // Toggle Back and Left visible; verify rebuild reflects changes without breaking cache
    let mut cache = RebuildCache::default();
    let _ = doc.rebuild_incremental(&mut cache, 0.2);
    assert!(doc.toggle_standard_plane_visible(BasePlane::Back));
    assert!(doc.toggle_standard_plane_visible(BasePlane::Left));
    let out2 = doc.rebuild_incremental(&mut cache, 0.2);
    assert!(out2.resolved_planes[BasePlane::Back.index()].visible);
    assert!(out2.resolved_planes[BasePlane::Left.index()].visible);
}

#[test]
fn parametric_ref_plane_chain_cascades_to_bound_sketch_and_dag() {
    let mut doc = PartDocument::empty("ChainedRefPlanes");
    // RefPlane 1: Offset 10 mm along Back plane (-Z -> origin Z = -10)
    let rp1 = doc.push_feature(
        "Ebene_Hinten_10",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Back, 10.0),
            definition: Some(RefPlaneDef::OffsetAngle {
                parent_plane_id: None,
                base: BasePlane::Back,
                offset_mm: 10.0,
                angle_deg: 0.0,
                angle_v_deg: 0.0,
            }),
            visible: true,
        },
    );
    // RefPlane 2: Chained +15 mm onto RefPlane 1 -> origin Z = -25
    let rp2 = doc.push_feature(
        "Ebene_Kette_25",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Back, 25.0),
            definition: Some(RefPlaneDef::OffsetAngle {
                parent_plane_id: Some(rp1),
                base: BasePlane::Back,
                offset_mm: 15.0,
                angle_deg: 0.0,
                angle_v_deg: 0.0,
            }),
            visible: true,
        },
    );
    // Sketch permanently bound to RefPlane 2 via plane_feature_id
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
    let sk_id = doc.push_feature(
        "Skizze_Auf_Kette",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Front, 0.0), // ignored because plane_feature_id is set
            plane_feature_id: Some(rp2),
            sketch: sk,
        },
    );
    let boss_id = doc.push_feature(
        "Austragen_Auf_Kette",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 10.0, // extrudes along -Z from Z=-25 to Z=-35 -> CoM Z = -30
            symmetric: false,
            reverse: false,
        },
    );

    // DAG guards: cannot delete rp1 or rp2, cannot move sk_id before rp2
    assert!(doc.delete_feature_checked(rp1).is_err());
    assert!(doc.delete_feature_checked(rp2).is_err());
    assert!(doc.move_feature_checked(sk_id, 0).is_err());
    assert!(doc.move_feature_checked(rp2, 0).is_err());

    let out1 = doc.rebuild(0.2);
    assert!(!out1.has_errors(), "errors: {:?}", out1.diagnostics);
    assert_eq!(out1.resolved_planes.len(), 8); // 6 standard + 2 user planes
    assert!(
        (out1.mass_props.center_of_mass[2] - (-30.0)).abs() < 0.05,
        "expected CoM Z=-30, got {}",
        out1.mass_props.center_of_mass[2]
    );

    // Now shift RefPlane 1 from 10 mm -> 35 mm (+25 mm along Back normal = -Z):
    // RefPlane 2 -> Z=-50, Boss -> Z=-50..-60, CoM Z = -55!
    if let FeatureKind::RefPlane {
        definition: Some(RefPlaneDef::OffsetAngle { offset_mm, .. }),
        ..
    } = &mut doc.feature_mut(rp1).unwrap().kind
    {
        *offset_mm = 35.0;
    }
    let out2 = doc.rebuild(0.2);
    assert!(
        !out2.has_errors(),
        "errors after plane edit: {:?}",
        out2.diagnostics
    );
    assert!(
        (out2.mass_props.center_of_mass[2] - (-55.0)).abs() < 0.05,
        "expected CoM Z=-55 after RefPlane1 cascade, got {}",
        out2.mass_props.center_of_mass[2]
    );

    // Suppressing rp1 must cascade-suppress rp2, sk_id, and boss_id!
    let cascade = doc
        .set_feature_suppressed_checked(rp1, true)
        .expect("cascade");
    assert!(cascade.contains(&rp2));
    assert!(cascade.contains(&sk_id));
    assert!(cascade.contains(&boss_id));
    // Unsuppressing sk_id while rp2 is suppressed must be blocked!
    assert!(doc.set_feature_suppressed_checked(sk_id, false).is_err());
}

#[test]
fn ref_plane_parallel_to_face_tracks_resize_and_three_points_validates() {
    let mut doc = PartDocument::empty("FaceParallelPlane");
    let mut sk1 = Sketch2D::new();
    sk1.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
    let sk1_id = doc.push_feature(
        "Sk1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    let ext1_id = doc.push_feature(
        "Block1",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk1_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let pre = doc.rebuild(0.2);
    let top_face = pre
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("top face");
    let top_sig = FaceSignature::from(top_face);

    let rp_face = doc.push_feature(
        "Ebene_Parallel_Oben",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Top, 30.0),
            definition: Some(RefPlaneDef::ParallelToFace {
                face_id: top_face.id,
                face_signature: top_sig,
                offset_mm: 10.0,
            }),
            visible: true,
        },
    );
    let mut sk2 = Sketch2D::new();
    sk2.add_circle(0.0, 0.0, 8.0, false);
    let sk2_id = doc.push_feature(
        "Sk2_Auf_ParallelEbene",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: Some(rp_face),
            sketch: sk2,
        },
    );
    doc.push_feature(
        "Zapfen2",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk2_id,
            depth_mm: 12.0, // starts at Y=20+10=30 -> top Y=42
            symmetric: false,
            reverse: false,
        },
    );

    let o1 = doc.rebuild(0.2);
    assert!(!o1.has_errors(), "errors: {:?}", o1.diagnostics);
    assert!((o1.mass_props.bbox_max[1] - 42.0).abs() < 0.2);

    // Resize Block1 from 20 -> 45 mm: parallel plane shifts to Y=55 -> Zapfen2 top reaches Y=67!
    if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut doc.feature_mut(ext1_id).unwrap().kind {
        *depth_mm = 45.0;
    }
    let o2 = doc.rebuild(0.2);
    assert!(
        !o2.has_errors(),
        "errors after resize: {:?}",
        o2.diagnostics
    );
    assert!(
        (o2.mass_props.bbox_max[1] - 67.0).abs() < 0.2,
        "expected bbox_max Y=67 after ParallelToFace tracking, got {}",
        o2.mass_props.bbox_max[1]
    );

    // 3-point plane: valid non-collinear succeeds, collinear reports InvalidParameter
    let mut doc3 = PartDocument::empty("ThreePointPlanes");
    let good_rp = doc3.push_feature(
        "Ebene_3Pkt_OK",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            definition: Some(RefPlaneDef::ThroughThreePoints {
                p1: [0.0, 0.0, 0.0],
                p2: [30.0, 0.0, 0.0],
                p3: [0.0, 30.0, 30.0],
            }),
            visible: true,
        },
    );
    let bad_rp = doc3.push_feature(
        "Ebene_3Pkt_Kollinear",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            definition: Some(RefPlaneDef::ThroughThreePoints {
                p1: [0.0, 0.0, 0.0],
                p2: [10.0, 10.0, 10.0],
                p3: [20.0, 20.0, 20.0],
            }),
            visible: true,
        },
    );
    let o3 = doc3.rebuild(0.2);
    assert!(o3
        .resolved_planes
        .iter()
        .any(|p| p.feature_id == Some(good_rp)));
    assert!(!o3
        .resolved_planes
        .iter()
        .any(|p| p.feature_id == Some(bad_rp)));
    assert!(o3
        .diagnostics
        .iter()
        .any(|d| d.feature_id == bad_rp && d.code == DiagCode::InvalidParameter));
}

#[test]
fn ref_plane_midplane_and_tangent_to_cylinder_track_geometry_and_saved_views_persist() {
    let mut doc = PartDocument::empty("MidAndTangent");
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 25.0, false);
    let s1 = doc.push_feature(
        "Sk1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    let e1 = doc.push_feature(
        "Zylinder",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    let pre = doc.rebuild(0.2);
    let bot = pre
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] < -0.9)
        .expect("bottom planar face");
    let top = pre
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("top planar face");
    let cyl = pre
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical)
        .expect("cylindrical face");

    let mid_rp = doc.push_feature(
        "Mittelebene1",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Top, 10.0),
            definition: Some(RefPlaneDef::MidplaneBetweenFaces {
                face1_id: bot.id,
                face1_signature: FaceSignature::from(bot),
                face2_id: top.id,
                face2_signature: FaceSignature::from(top),
            }),
            visible: true,
        },
    );
    let tang_rp = doc.push_feature(
        "Tangential1",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Right, 25.0),
            definition: Some(RefPlaneDef::TangentToCylinder {
                face_id: cyl.id,
                face_signature: FaceSignature::from(cyl),
                angle_deg: 0.0,
            }),
            visible: true,
        },
    );

    // Persist a custom SavedCameraView in the document and verify JSON roundtrip
    doc.saved_views.push(SavedCameraView {
        name: "Spannkontrolle".into(),
        target: [1.0, 10.0, 2.0],
        yaw: 0.5,
        pitch: 0.4,
        distance: 180.0,
        orthographic: true,
    });
    let json = serde_json::to_string(&doc).expect("serialize");
    let doc_rt = PartDocument::from_json_str(&json).expect("deserialize");
    assert_eq!(doc_rt.saved_views.len(), 1);
    assert_eq!(doc_rt.saved_views[0].name, "Spannkontrolle");
    assert!(doc_rt.saved_views[0].orthographic);

    let o1 = doc.rebuild(0.2);
    assert!(!o1.has_errors(), "errors: {:?}", o1.diagnostics);
    let m1 = o1
        .resolved_planes
        .iter()
        .find(|p| p.feature_id == Some(mid_rp))
        .expect("resolved midplane");
    assert!((m1.frame.origin[1] - 10.0).abs() < 0.05);
    let t1 = o1
        .resolved_planes
        .iter()
        .find(|p| p.feature_id == Some(tang_rp))
        .expect("resolved tangent plane");
    assert!((t1.frame.origin[0].hypot(t1.frame.origin[2]) - 25.0).abs() < 0.05);

    // Resize cylinder height 20 -> 50 mm: midplane MUST track to Y = 25 mm!
    if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut doc.feature_mut(e1).unwrap().kind {
        *depth_mm = 50.0;
    }
    let o2 = doc.rebuild(0.2);
    assert!(
        !o2.has_errors(),
        "errors after resize: {:?}",
        o2.diagnostics
    );
    let m2 = o2
        .resolved_planes
        .iter()
        .find(|p| p.feature_id == Some(mid_rp))
        .expect("resolved midplane after resize");
    assert!(
        (m2.frame.origin[1] - 25.0).abs() < 0.05,
        "expected midplane at Y=25, got {}",
        m2.frame.origin[1]
    );
}

#[test]
fn ref_plane_preview_returns_none_instead_of_stale_face_id_fallback() {
    let mut doc = PartDocument::empty("RefPlaneStrict");
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 20.0, false);
    let s1 = doc.push_feature(
        "Skizze1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Zylinder",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let out = doc.rebuild(0.2);
    let solid = out.solid.as_ref().expect("solid");

    // Bogus signature that cannot match any planar face on the cylinder (surface_type = Sphere)
    let bogus_sig = FaceSignature {
        centroid: [9999.0, 9999.0, 9999.0],
        normal: [0.0, 1.0, 0.0],
        is_planar: true,
        is_cylindrical: false,
        radius_mm: 0.0,
        surface_type: Some(SurfaceKind::Sphere),
        area_mm2: Some(1.0),
        bbox_min: None,
        bbox_max: None,
        is_internal: None,
        adjacency_hash: 0,
        ..Default::default()
    };
    let def_parallel = RefPlaneDef::ParallelToFace {
        face_id: 1, // valid numeric ID on solid, MUST NOT be used as fallback!
        face_signature: bogus_sig.clone(),
        offset_mm: 5.0,
    };
    assert!(
        def_parallel
            .resolve_preview_with_mesh(&out.resolved_planes, Some(solid), Some(&out.mesh))
            .is_none(),
        "ParallelToFace preview must never silently fall back to stale numeric face_id"
    );

    let def_tangent = RefPlaneDef::TangentToCylinder {
        face_id: 1,
        face_signature: bogus_sig,
        angle_deg: 0.0,
    };
    assert!(
        def_tangent
            .resolve_preview_with_mesh(&out.resolved_planes, Some(solid), Some(&out.mesh))
            .is_none(),
        "TangentToCylinder preview must never silently fall back to stale numeric face_id"
    );
}

#[test]
fn nan_inf_negative_and_empty_shell_rejected_with_invalid_parameter_diag() {
    let mut doc = PartDocument::empty("StrictValidation");
    let mut sk_ok = Sketch2D::new();
    sk_ok.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
    let s_ok = doc.push_feature(
        "SkizzeOK",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_ok,
        },
    );
    doc.push_feature(
        "Basis",
        FeatureKind::ExtrudeBoss {
            sketch_id: s_ok,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let f_nan_extrude = doc.push_feature(
        "BadExtrudeNaN",
        FeatureKind::ExtrudeBoss {
            sketch_id: s_ok,
            depth_mm: f64::NAN,
            symmetric: false,
            reverse: false,
        },
    );
    let f_empty_shell = doc.push_feature(
        "EmptyShell",
        FeatureKind::Shell {
            remove_face_ids: vec![],
            face_signatures: vec![],
            thickness_mm: 2.0,
            face_thickness_overrides: vec![],
        },
    );
    let f_big_pattern = doc.push_feature(
        "HugePattern",
        FeatureKind::LinearPattern {
            count_x: 50,
            spacing_x_mm: 10.0,
            count_z: 10,
            spacing_z_mm: 10.0,
        },
    );
    let mut sk_nan = Sketch2D::new();
    sk_nan.add_circle(0.0, 0.0, f64::NAN, false);
    let f_nan_sketch = doc.push_feature(
        "BadSketchNaN",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_nan,
        },
    );

    let out = doc.rebuild(0.3);
    // Valid base solid must survive all downstream bad features!
    assert!(out.solid.is_some());
    for bad_id in [f_nan_extrude, f_empty_shell, f_big_pattern, f_nan_sketch] {
        assert!(
            out.diagnostics
                .iter()
                .any(|d| d.feature_id == bad_id && d.code == DiagCode::InvalidParameter),
            "Feature #{bad_id} must emit DiagCode::InvalidParameter, got: {:?}",
            out.diagnostics
        );
    }
}

#[test]
fn through_all_cuts_2000mm_tall_solid_completely() {
    // 100 x 2000 x 100 mm column with a Ø40 through_all ExtrudeCut from Y=0.
    // Previously hardcoded 500 mm cut stopped partway; dynamic through_all must cut all 2000 mm!
    let mut doc = PartDocument::empty("TallColumn2000");
    let mut sk_base = Sketch2D::new();
    sk_base.add_rectangle(0.0, 0.0, 100.0, 100.0, false);
    let s_base = doc.push_feature(
        "BaseRect",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_base,
        },
    );
    doc.push_feature(
        "TallBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: s_base,
            depth_mm: 2000.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut sk_cut = Sketch2D::new();
    sk_cut.add_circle(0.0, 0.0, 20.0, false);
    let s_cut = doc.push_feature(
        "BoreSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_cut,
        },
    );
    doc.push_feature(
        "ThroughBore",
        FeatureKind::ExtrudeCut {
            sketch_id: s_cut,
            depth_mm: 10.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );

    let out = doc.rebuild(0.5);
    assert!(!out.has_errors(), "errors: {:?}", out.diagnostics);
    let box_vol = 100.0 * 100.0 * 2000.0;
    let bore_vol = std::f64::consts::PI * 20.0 * 20.0 * 2000.0;
    let expected_vol = box_vol - bore_vol;
    assert!(
        (out.mass_props.volume_mm3 - expected_vol).abs() < 500.0,
        "through_all did not cut full 2000mm height: got {}, expected {}",
        out.mass_props.volume_mm3,
        expected_vol
    );
}

#[test]
fn sample_flange_global_parameter_edit_updates_3d_volume() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let out0 = doc.rebuild(0.35);
    assert!(
        !out0.has_errors(),
        "initial flange errors: {:?}",
        out0.diagnostics
    );
    let vol0 = out0.mass_props.volume_mm3;

    // Increase Flansch_D (110 -> 130), Flansch_H (18 -> 24), Nabe_H (28 -> 34), Verrundung_R (1.0 -> 0.8)
    doc.set_parameter("Flansch_D", "130", "mm", "Groesserer Flansch");
    doc.set_parameter("Flansch_H", "24", "mm", "Hoeherer Flansch");
    doc.set_parameter("Nabe_H", "34", "mm", "Hoehere Nabe");
    doc.set_parameter("Verrundung_R", "0.8", "mm", "Kleinere Verrundung");

    let out1 = doc.rebuild(0.35);
    assert!(
        !out1.has_errors(),
        "edited flange errors: {:?}",
        out1.diagnostics
    );
    let vol1 = out1.mass_props.volume_mm3;
    assert!(
        vol1 > vol0 * 1.45,
        "editing global flange parameters must substantially update 3D volume: vol0={vol0}, vol1={vol1}"
    );
    // Verify outer diameter grew to ~130 mm (X/Z span) and total height grew to 24 + 34 = 58 mm
    let span_x = out1.mass_props.bbox_max[0] - out1.mass_props.bbox_min[0];
    let span_y = out1.mass_props.bbox_max[1] - out1.mass_props.bbox_min[1];
    assert!(
        (span_x - 130.0).abs() < 1.0,
        "expected OD ~130mm, got {span_x}"
    );
    assert!(
        (span_y - 58.0).abs() < 1.0,
        "expected height ~58mm, got {span_y}"
    );
}

#[test]
fn revolve_cut_and_sweep_profile_build_valid_solids() {
    // 1. RevolveCut: cut an external annular groove out of a Ø60 x 40 cylinder
    let mut doc_rev = PartDocument::empty("RevolveCutPart");
    let mut sk_cyl = Sketch2D::new();
    sk_cyl.add_circle(0.0, 0.0, 30.0, false);
    let s_cyl = doc_rev.push_feature(
        "BaseCyl",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_cyl,
        },
    );
    doc_rev.push_feature(
        "CylBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: s_cyl,
            depth_mm: 40.0,
            symmetric: false,
            reverse: false,
        },
    );
    let vol_before = doc_rev.rebuild(0.35).mass_props.volume_mm3;

    // Groove profile on Front plane (u=X radial, v=Y axial): x in [24, 32], y in [15, 25]
    let mut sk_groove = Sketch2D::new();
    sk_groove.add_rectangle(28.0, 20.0, 8.0, 10.0, false);
    let s_groove = doc_rev.push_feature(
        "GrooveSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            plane_feature_id: None,
            sketch: sk_groove,
        },
    );
    doc_rev.push_feature(
        "GrooveCut",
        FeatureKind::RevolveCut {
            sketch_id: s_groove,
            angle_deg: 360.0,
        },
    );
    let out_rev = doc_rev.rebuild(0.35);
    assert!(
        !out_rev.has_errors(),
        "revolve cut errors: {:?}",
        out_rev.diagnostics
    );
    // Groove volume = pi * (30^2 - 24^2) * 10 = pi * 324 * 10 ≈ 10178.8 mm^3
    let expected_cut = std::f64::consts::PI * (30.0_f64.powi(2) - 24.0_f64.powi(2)) * 10.0;
    let actual_cut = vol_before - out_rev.mass_props.volume_mm3;
    assert!(
        (actual_cut - expected_cut).abs() < 250.0,
        "RevolveCut removed {actual_cut} mm^3, expected ~{expected_cut} mm^3"
    );

    // 2. SweepProfile: sweep a 10 x 6 rectangular cross-section along a 60 mm 3D spine
    let mut doc_sw = PartDocument::empty("SweepProfilePart");
    let mut sk_prof = Sketch2D::new();
    sk_prof.add_rectangle(0.0, 0.0, 10.0, 6.0, false);
    let s_prof = doc_sw.push_feature(
        "ProfileRect",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            plane_feature_id: None,
            sketch: sk_prof,
        },
    );
    doc_sw.push_feature(
        "SweptBar",
        FeatureKind::SweepProfile {
            sketch_id: s_prof,
            spine_points: vec![[0.0, 0.0, 0.0], [0.0, 30.0, 0.0], [0.0, 60.0, 0.0]],
            spine_sketch_3d_id: None,
            cut: false,
        },
    );
    let out_sw = doc_sw.rebuild(0.35);
    assert!(
        !out_sw.has_errors(),
        "sweep profile errors: {:?}",
        out_sw.diagnostics
    );
    let expected_sw_vol = 10.0 * 6.0 * 60.0;
    assert!(
        (out_sw.mass_props.volume_mm3 - expected_sw_vol).abs() < 50.0,
        "SweepProfile volume={}, expected ~{expected_sw_vol}",
        out_sw.mass_props.volume_mm3
    );
}

#[test]
fn imported_step_file_content_change_invalidates_rebuild_cache() {
    let tmp_dir = std::env::temp_dir().join("hainbuch_step_cache_invalidation_test");
    let _ = std::fs::remove_dir_all(&tmp_dir);
    std::fs::create_dir_all(&tmp_dir).unwrap();

    let step_path = tmp_dir.join("external_part.step");
    let box_small = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
    box_small.export_step(&step_path).unwrap();

    let mut doc = PartDocument::empty("StepCacheTest");
    doc.push_feature(
        "ImportStep",
        FeatureKind::ImportedStep {
            path: step_path.clone(),
        },
    );

    let mut cache = RebuildCache::default();
    let out1 = doc.rebuild_incremental(&mut cache, 0.3);
    assert!(!out1.has_errors());
    assert!((out1.mass_props.volume_mm3 - 8_000.0).abs() < 10.0);

    // Second rebuild with unchanged file must hit cache (reused_features == 1)
    let out2 = doc.rebuild_incremental(&mut cache, 0.3);
    assert_eq!(out2.reused_features, 1);
    assert_eq!(out2.evaluated_features, 0);

    // Overwrite external STEP file at the SAME path with a larger 40x40x40 box!
    let box_big = BrepSolid::make_box([40.0, 40.0, 40.0], [0.0, 0.0, 0.0]).unwrap();
    box_big.export_step(&step_path).unwrap();

    let out3 = doc.rebuild_incremental(&mut cache, 0.3);
    assert!(!out3.has_errors());
    assert_eq!(
        out3.reused_features, 0,
        "modified STEP file bytes must invalidate RebuildCache!"
    );
    assert_eq!(out3.evaluated_features, 1);
    assert!(
        (out3.mass_props.volume_mm3 - 64_000.0).abs() < 20.0,
        "expected updated volume ~64000, got {}",
        out3.mass_props.volume_mm3
    );

    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn unsuppress_blocked_when_parent_or_base_body_suppressed() {
    let mut doc = PartDocument::empty("UnsuppressGuard");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
    let sk_id = doc.push_feature(
        "BaseSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    let boss_id = doc.push_feature(
        "BaseBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let fillet_id = doc.push_feature(
        "EdgeFillet",
        FeatureKind::Fillet {
            edge_ids: Vec::new(),
            edge_signatures: Vec::new(),
            radius_mm: 2.0,
            radius_end_mm: None,
        },
    );

    // Suppressing BaseBoss cascade-suppresses EdgeFillet
    let cascaded = doc.set_feature_suppressed_checked(boss_id, true).unwrap();
    assert!(cascaded.contains(&fillet_id));

    // Trying to unsuppress EdgeFillet while BaseBoss is suppressed MUST be rejected!
    assert!(
        doc.set_feature_suppressed_checked(fillet_id, false)
            .is_err(),
        "unsuppressing body-modifying feature without active base body must fail"
    );

    // Unsuppress BaseBoss first, then EdgeFillet succeeds
    doc.set_feature_suppressed_checked(boss_id, false).unwrap();
    doc.set_feature_suppressed_checked(fillet_id, false)
        .unwrap();
    assert!(!doc.feature(fillet_id).unwrap().suppressed);
}

#[test]
fn horizontal_m8_core_bore_auto_recognized_as_iso_m8_thread() {
    let mut doc = PartDocument::empty("HorizontalM8Block");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 30.0, 30.0, false);
    let sk_id = doc.push_feature(
        "BlockSkizze",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Block30",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 30.0,
            symmetric: true,
            reverse: false,
        },
    );
    // Horizontal Ø6.8 mm bore along Z-axis (BasePlane::Front normal = +Z)
    doc.push_feature(
        "Kernloch_M8_Z",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            x_mm: 0.0,
            y_mm: 0.0,
            diameter_mm: 6.8,
            depth_mm: 30.0,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );

    let out = doc.rebuild(0.2);
    assert!(
        !out.has_errors(),
        "horizontal M8 block rebuild failed: {:?}",
        out.diagnostics
    );
    let m8 = out
        .detected_threads
        .iter()
        .find(|t| t.designation == "M8" && t.is_internal)
        .expect("horizontal Ø6.8 mm Z-axis bore must auto-recognize as internal M8 thread");
    assert!((m8.nominal_dia_mm - 8.0).abs() < 1e-6);
    assert!((m8.pitch_mm - 1.25).abs() < 1e-6);
    assert!((m8.core_dia_mm - 6.8).abs() < 1e-6);
    assert_eq!(m8.source, ThreadDetectionSource::IsoCoreDrillMatch);
    assert!(
        m8.axis_dir[2].abs() > 0.99,
        "expected Z-axis direction, got {:?}",
        m8.axis_dir
    );
}

#[test]
fn explicit_3d_external_and_internal_thread_knurl_groove_and_threaded_hole_wizard_build_cleanly() {
    // 1. External shaft (Ø20 mm × 40 mm) with DIN 82 DiamondRGE knurl + DIN 76 groove + stepped M8 external 3D thread
    let mut shaft_doc = PartDocument::empty("KnurlGrooveThreadShaft");
    let mut sk_main = Sketch2D::new();
    sk_main.add_circle(0.0, 0.0, 10.0, false);
    let sk_main_id = shaft_doc.push_feature(
        "SchaftD20",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            plane_feature_id: None,
            sketch: sk_main,
        },
    );
    shaft_doc.push_feature(
        "SchaftExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_main_id,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );
    let base_out = shaft_doc.rebuild(0.25);
    assert!(!base_out.has_errors());
    let cyl_face = base_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && !f.is_internal)
        .expect("shaft outer cylinder face");
    let cyl_sig = FaceSignature::from(cyl_face);

    shaft_doc.push_feature(
        "Raendel_RGE",
        FeatureKind::Knurl {
            face_id: cyl_face.id,
            face_signature: Some(cyl_sig.clone()),
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            pattern: KnurlPattern::DiamondRGE,
            pitch_mm: 1.0,
            length_mm: 12.0,
            offset_mm: 2.0,
            depth_mm: 0.35,
            modeled_3d: true,
        },
    );
    shaft_doc.push_feature(
        "Einstich_DIN76",
        FeatureKind::Groove {
            face_id: cyl_face.id,
            face_signature: Some(cyl_sig),
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            offset_mm: 8.0,
            width_mm: 3.0,
            depth_mm: 1.5,
            is_internal: false,
        },
    );
    let out_kg = shaft_doc.rebuild(0.3);
    assert!(
        !out_kg.has_errors(),
        "knurl + groove rebuild failed: {:?}",
        out_kg.diagnostics
    );
    assert!(out_kg.mass_props.volume_mm3 < base_out.mass_props.volume_mm3 - 50.0);
    assert_eq!(out_kg.detected_knurls.len(), 1);
    assert_eq!(out_kg.detected_knurls[0].callout, "RGE 1,0 DIN 82");

    // 2. External M8x1.25 3D helical thread on Ø8 mm × 16 mm stud
    let mut bolt_doc = PartDocument::empty("ExternalM8Bolt");
    let mut sk_bolt = Sketch2D::new();
    sk_bolt.add_circle(0.0, 0.0, 4.0, false);
    let sk_bolt_id = bolt_doc.push_feature(
        "BolzenD8",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            plane_feature_id: None,
            sketch: sk_bolt,
        },
    );
    bolt_doc.push_feature(
        "BolzenExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_bolt_id,
            depth_mm: 16.0,
            symmetric: false,
            reverse: false,
        },
    );
    let bolt_base = bolt_doc.rebuild(0.25);
    let bolt_cyl = bolt_base
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && !f.is_internal)
        .expect("bolt cylinder");
    bolt_doc.push_feature(
        "Aussengewinde_M8",
        FeatureKind::Thread {
            face_id: bolt_cyl.id,
            face_signature: Some(FaceSignature::from(bolt_cyl)),
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            x_mm: 0.0,
            y_mm: 0.0,
            designation: "M8".to_string(),
            nominal_dia_mm: 8.0,
            pitch_mm: 1.25,
            length_mm: 10.0,
            through_all: false,
            is_internal: false,
            left_hand: false,
            modeled_3d: true,
            add_chamfer_lead: false,
        },
    );
    let bolt_out = bolt_doc.rebuild(0.3);
    assert!(
        !bolt_out.has_errors(),
        "external 3D M8 thread failed: {:?}",
        bolt_out.diagnostics
    );
    assert!(bolt_out.mass_props.volume_mm3 < bolt_base.mass_props.volume_mm3 - 5.0);
    assert!(bolt_out.detected_threads.iter().any(|t| {
        t.designation == "M8"
            && !t.is_internal
            && t.modeled_3d
            && t.source == ThreadDetectionSource::ExplicitFeature
    }));

    // 3. Block with threaded HoleWizard (M8 internal 3D helical thread + 90° countersink)
    let mut block_doc = PartDocument::empty("ThreadedHoleBlock");
    let mut sk_blk = Sketch2D::new();
    sk_blk.add_rectangle(0.0, 0.0, 30.0, 30.0, false);
    let sk_blk_id = block_doc.push_feature(
        "BlockSkizze",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_blk,
        },
    );
    block_doc.push_feature(
        "BlockExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_blk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let blk_base = block_doc.rebuild(0.25);
    block_doc.push_feature(
        "Gewindebohrung_M8",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            x_mm: 0.0,
            y_mm: 0.0,
            diameter_mm: 8.0, // auto-resolves to DIN 336 core drill Ø6.8 mm!
            depth_mm: 14.0,
            through_all: false,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: Some("M8".to_string()),
            countersink_dia_mm: 10.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: true,
        },
    );
    let blk_out = block_doc.rebuild(0.3);
    assert!(
        !blk_out.has_errors(),
        "threaded HoleWizard with 3D thread + countersink failed: {:?}",
        blk_out.diagnostics
    );
    assert!(blk_out.mass_props.volume_mm3 < blk_base.mass_props.volume_mm3 - 400.0);
    let hw_thread = blk_out
        .detected_threads
        .iter()
        .find(|t| {
            t.designation == "M8"
                && t.is_internal
                && t.modeled_3d
                && t.source == ThreadDetectionSource::ExplicitFeature
        })
        .expect("explicit M8 internal thread from HoleWizard must be reported");
    assert!((hw_thread.core_dia_mm - 6.8).abs() < 1e-6);
    assert!((hw_thread.pitch_mm - 1.25).abs() < 1e-6);
}

#[test]
fn expanded_material_library_properties_and_aliases() {
    assert_eq!(MaterialKind::ALL.len(), 11);
    for mat in MaterialKind::ALL {
        assert!(!mat.name().is_empty());
        assert!(mat.density_g_cm3() > 0.5 && mat.density_g_cm3() < 20.0);
        assert!(mat.youngs_modulus_mpa() > 10.0);
        assert!(mat.poissons_ratio() > 0.0 && mat.poissons_ratio() < 0.5);
        assert!(mat.yield_strength_mpa() > 0.0);
        let c = mat.base_color();
        assert!(c.iter().all(|&v| (0.0..=1.0).contains(&v)));
        // Serde JSON round-trip
        let json_str = serde_json::to_string(&mat).unwrap();
        let roundtrip: MaterialKind = serde_json::from_str(&json_str).unwrap();
        assert_eq!(roundtrip, mat);
    }

    // Exact property verification for the 5 new high-performance materials
    assert!((MaterialKind::CarbonFiberCFRP.density_g_cm3() - 1.58).abs() < 1e-9);
    assert!((MaterialKind::CarbonFiberCFRP.youngs_modulus_mpa() - 70_000.0).abs() < 1e-9);
    assert!((MaterialKind::CarbonFiberCFRP.poissons_ratio() - 0.30).abs() < 1e-9);
    assert!((MaterialKind::CarbonFiberCFRP.yield_strength_mpa() - 600.0).abs() < 1e-9);

    assert!((MaterialKind::Inconel718.density_g_cm3() - 8.19).abs() < 1e-9);
    assert!((MaterialKind::Inconel718.youngs_modulus_mpa() - 205_000.0).abs() < 1e-9);
    assert!((MaterialKind::Inconel718.poissons_ratio() - 0.29).abs() < 1e-9);
    assert!((MaterialKind::Inconel718.yield_strength_mpa() - 1_035.0).abs() < 1e-9);

    assert!((MaterialKind::MagnesiumAZ91D.density_g_cm3() - 1.81).abs() < 1e-9);
    assert!((MaterialKind::MagnesiumAZ91D.youngs_modulus_mpa() - 45_000.0).abs() < 1e-9);
    assert!((MaterialKind::MagnesiumAZ91D.poissons_ratio() - 0.35).abs() < 1e-9);
    assert!((MaterialKind::MagnesiumAZ91D.yield_strength_mpa() - 160.0).abs() < 1e-9);

    assert!((MaterialKind::CarbonCeramicCCMR.density_g_cm3() - 2.45).abs() < 1e-9);
    assert!((MaterialKind::CarbonCeramicCCMR.youngs_modulus_mpa() - 180_000.0).abs() < 1e-9);
    assert!((MaterialKind::CarbonCeramicCCMR.poissons_ratio() - 0.20).abs() < 1e-9);
    assert!((MaterialKind::CarbonCeramicCCMR.yield_strength_mpa() - 350.0).abs() < 1e-9);

    assert!((MaterialKind::RubberMotorsport.density_g_cm3() - 1.15).abs() < 1e-9);
    assert!((MaterialKind::RubberMotorsport.youngs_modulus_mpa() - 50.0).abs() < 1e-9);
    assert!((MaterialKind::RubberMotorsport.poissons_ratio() - 0.48).abs() < 1e-9);
    assert!((MaterialKind::RubberMotorsport.yield_strength_mpa() - 25.0).abs() < 1e-9);

    // String alias parsing & serde alias deserialization
    let alias_cases = [
        ("42CrMo4", MaterialKind::AlloySteel42CrMo4),
        ("6061", MaterialKind::Aluminum6061),
        ("304", MaterialKind::Stainless304),
        ("Ti6Al4V", MaterialKind::TitaniumTi6Al4V),
        ("Brass", MaterialKind::BrassCuZn39Pb3),
        ("POM", MaterialKind::PomDelrin),
        ("CFRP", MaterialKind::CarbonFiberCFRP),
        ("Carbon", MaterialKind::CarbonFiberCFRP),
        ("CarbonFiber", MaterialKind::CarbonFiberCFRP),
        ("CarbonFiberCFRP", MaterialKind::CarbonFiberCFRP),
        ("Inconel", MaterialKind::Inconel718),
        ("Inconel718", MaterialKind::Inconel718),
        ("IN718", MaterialKind::Inconel718),
        ("Magnesium", MaterialKind::MagnesiumAZ91D),
        ("AZ91D", MaterialKind::MagnesiumAZ91D),
        ("MagnesiumAZ91D", MaterialKind::MagnesiumAZ91D),
        ("CCMR", MaterialKind::CarbonCeramicCCMR),
        ("CarbonCeramic", MaterialKind::CarbonCeramicCCMR),
        ("CarbonCeramicCCMR", MaterialKind::CarbonCeramicCCMR),
        ("Rubber", MaterialKind::RubberMotorsport),
        ("Gummi", MaterialKind::RubberMotorsport),
        ("RubberMotorsport", MaterialKind::RubberMotorsport),
    ];
    for (alias, expected) in alias_cases {
        assert_eq!(
            MaterialKind::from_str_alias(alias),
            Some(expected),
            "alias '{}' failed from_str_alias",
            alias
        );
    }
    assert_eq!(MaterialKind::from_str_alias("Unobtainium"), None);

    // Serde alias support in JSON (.hcad files)
    assert_eq!(
        serde_json::from_str::<MaterialKind>("\"CFRP\"").unwrap(),
        MaterialKind::CarbonFiberCFRP
    );
    assert_eq!(
        serde_json::from_str::<MaterialKind>("\"IN718\"").unwrap(),
        MaterialKind::Inconel718
    );
    assert_eq!(
        serde_json::from_str::<MaterialKind>("\"AZ91D\"").unwrap(),
        MaterialKind::MagnesiumAZ91D
    );
    assert_eq!(
        serde_json::from_str::<MaterialKind>("\"CCMR\"").unwrap(),
        MaterialKind::CarbonCeramicCCMR
    );
    assert_eq!(
        serde_json::from_str::<MaterialKind>("\"Rubber\"").unwrap(),
        MaterialKind::RubberMotorsport
    );
}

#[test]
fn nested_concentric_circles_extrude_boss_creates_hollow_tube() {
    let mut doc = PartDocument::empty("HollowTubeSingleSketch");
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 40.0, false); // OD 80 mm
    sk.add_circle(0.0, 0.0, 25.0, false); // ID 50 mm (nested hole!)
    let sk_id = doc.push_feature(
        "SkizzeRohr",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "AustragenRohr",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );
    let out = doc.rebuild(0.2);
    assert!(!out.has_errors(), "diags: {:?}", out.diagnostics);
    let expected_vol = std::f64::consts::PI * (40.0_f64.powi(2) - 25.0_f64.powi(2)) * 30.0;
    assert!(
        (out.mass_props.volume_mm3 - expected_vol).abs() < 25.0,
        "nested concentric sketch must extrude as hollow tube (expected {expected_vol:.1} mm³, got {:.1} mm³)",
        out.mass_props.volume_mm3
    );
}

#[test]
fn tnp_max_score_cutoff_routes_deleted_topology_to_missing() {
    let mut doc = PartDocument::empty("TnpCutoffTest");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
    let sk_id = doc.push_feature(
        "SkizzeBlock",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Block",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let base_out = doc.rebuild(0.2);
    let base_vol = base_out.mass_props.volume_mm3;

    // Fabricate a deleted edge signature far away (midpoint at [200, 200, 200])
    let distant_edge_sig = EdgeSignature {
        midpoint: [200.0, 200.0, 200.0],
        length_mm: 20.0,
        is_circular: false,
        radius_mm: 0.0,
        curve_type: Some(CurveKind::Line),
        tangent: Some([0.0, 1.0, 0.0]),
        ..Default::default()
    };
    let fillet_id = doc.push_feature(
        "VerrundungGeloescht",
        FeatureKind::Fillet {
            edge_ids: vec![999],
            edge_signatures: vec![distant_edge_sig],
            radius_mm: 2.0,
            radius_end_mm: None,
        },
    );
    let out = doc.rebuild(0.2);
    assert!(
        out.diagnostics
            .iter()
            .any(|d| d.feature_id == fillet_id && d.code == DiagCode::MissingReference),
        "deleted distant edge must emit MissingReference instead of filleting unrelated edge: {:?}",
        out.diagnostics
    );
    assert!(
        (out.mass_props.volume_mm3 - base_vol).abs() < 1e-2,
        "solid must remain unmodified when target edge is missing"
    );

    // Also verify internal vs external cylinder signatures never cross-match
    let ext_cyl_sig = FaceSignature {
        centroid: [0.0, 10.0, 0.0],
        normal: [0.0, 1.0, 0.0],
        is_planar: false,
        is_cylindrical: true,
        radius_mm: 10.0,
        surface_type: Some(SurfaceKind::Cylinder),
        is_internal: Some(false),
        ..Default::default()
    };
    let mut fake_mesh = RenderMesh::default();
    fake_mesh.faces.push(hainbuch_kernel::FaceInfo {
        id: 7,
        area_mm2: 1256.0,
        centroid: [0.0, 10.0, 0.0],
        normal: [0.0, 1.0, 0.0],
        is_planar: false,
        is_cylindrical: true,
        is_internal: true, // internal bore!
        radius_mm: 10.0,
        axis_origin: [0.0, 0.0, 0.0],
        surface_type: SurfaceKind::Cylinder,
        bbox_min: [-10.0, 0.0, -10.0],
        bbox_max: [10.0, 20.0, 10.0],
        adjacency_hash: 0,
        ..Default::default()
    });
    let res = resolve_faces(&fake_mesh, &[7], &[ext_cyl_sig]);
    assert!(res.ids.is_empty() && res.missing == vec![0]);
}

#[test]
fn dag_suppression_cascade_and_rollback_decrement_and_validation() {
    // 1. DAG suppression_cascade preserves original topological parent on intermediate boss
    let mut doc = PartDocument::empty("DagCascadeTest");
    let mut sk1 = Sketch2D::new();
    sk1.add_rectangle(0.0, 0.0, 60.0, 60.0, false);
    let s1 = doc.push_feature(
        "Sk1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    let _b1 = doc.push_feature(
        "Boss1",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk2 = Sketch2D::new();
    sk2.add_circle(0.0, 0.0, 15.0, false);
    let s2 = doc.push_feature(
        "Sk2",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 10.0),
            plane_feature_id: None,
            sketch: sk2,
        },
    );
    let b2 = doc.push_feature(
        "Boss2",
        FeatureKind::ExtrudeBoss {
            sketch_id: s2,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_face = Sketch2D::new();
    sk_face.add_circle(0.0, 0.0, 5.0, false);
    let sof = doc.push_feature(
        "SkizzeAufBoss2",
        FeatureKind::SketchOnFace {
            face_id: 1,
            face_signature: FaceSignature::default(),
            fallback_plane: PlaneRef::new(BasePlane::Top, 30.0),
            sketch: sk_face,
        },
    );
    let cut = doc.push_feature(
        "CutAufBoss2",
        FeatureKind::ExtrudeCut {
            sketch_id: sof,
            depth_mm: 5.0,
            through_all: false,
            symmetric: false,
            reverse: false,
        },
    );
    let cascade = DependencyGraph::suppression_cascade(&doc.features, b2);
    assert!(
        cascade.contains(&sof),
        "SketchOnFace must cascade with Boss2: {cascade:?}"
    );
    assert!(
        cascade.contains(&cut),
        "ExtrudeCut must cascade with SketchOnFace: {cascade:?}"
    );

    // 2. delete_feature_checked decrements rollback_count when deleting before bar
    let extra = doc.push_feature(
        "RefPt",
        FeatureKind::RefPoint {
            position: [1.0, 2.0, 3.0],
        },
    );
    doc.rollback_count = Some(doc.features.len());
    let prev_rc = doc.rollback_count.unwrap();
    doc.delete_feature_checked(extra).unwrap();
    assert_eq!(doc.rollback_count, Some(prev_rc - 1));

    // 3. PlaneRef NaN, BooleanCombine::Cut without base body, LinearPattern spacing=0
    let mut bad = PartDocument::empty("BadInputs");
    let bad_sk = bad.push_feature(
        "NanPlaneSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, f64::NAN),
            plane_feature_id: None,
            sketch: Sketch2D::new(),
        },
    );
    let mut sk_ok = Sketch2D::new();
    sk_ok.add_circle(0.0, 0.0, 10.0, false);
    let ok_sk = bad.push_feature(
        "OkSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_ok,
        },
    );
    let bad_bool = bad.push_feature(
        "CutNoBase",
        FeatureKind::BooleanCombine {
            op: BooleanOp::Cut,
            secondary_sketch_id: ok_sk,
            depth_mm: 10.0,
            symmetric: false,
        },
    );
    let bad_lp = bad.push_feature(
        "ZeroSpacingLP",
        FeatureKind::LinearPattern {
            count_x: 3,
            spacing_x_mm: 0.0,
            count_z: 1,
            spacing_z_mm: 0.0,
        },
    );
    let out = bad.rebuild(0.2);
    assert!(out
        .diagnostics
        .iter()
        .any(|d| d.feature_id == bad_sk && d.code == DiagCode::InvalidParameter));
    assert!(out
        .diagnostics
        .iter()
        .any(|d| d.feature_id == bad_bool && d.code == DiagCode::NoBaseBody));
    assert!(out
        .diagnostics
        .iter()
        .any(|d| d.feature_id == bad_lp && d.code == DiagCode::InvalidParameter));
}

#[test]
fn rebuild_profiler_records_feature_timings_cache_hits_and_geometry_audit() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let mut cache = RebuildCache::default();

    // First cold incremental rebuild: all features evaluated live
    let out1 = doc.rebuild_incremental(&mut cache, 0.3);
    assert!(
        !out1.has_errors(),
        "cold rebuild errors: {:?}",
        out1.diagnostics
    );
    assert_eq!(out1.feature_timings.len(), doc.features.len());
    assert!(out1.feature_timings.iter().all(|t| !t.from_cache));
    assert!(out1.feature_timings.last().unwrap().face_count > 0);
    assert!(out1.feature_timings.last().unwrap().edge_count > 0);

    let audit = out1
        .geometry_audit
        .as_ref()
        .expect("rebuild must populate geometry_audit");
    assert!(
        audit.is_valid,
        "sample flange audit failed: {:?}",
        audit.issues
    );
    assert_eq!(audit.solid_count, 1);
    assert_eq!(audit.open_shell_count, 0);

    // Modify only the final fillet radius -> prefix features must be reused from cache
    doc.set_parameter("Verrundung_R", "0.8", "mm", "Edited fillet");
    let out2 = doc.rebuild_incremental(&mut cache, 0.3);
    assert!(
        !out2.has_errors(),
        "warm rebuild errors: {:?}",
        out2.diagnostics
    );
    assert_eq!(out2.feature_timings.len(), doc.features.len());
    assert!(out2.reused_features >= doc.features.len() - 1);
    assert!(out2.feature_timings[0].from_cache);
    assert!(!out2.feature_timings.last().unwrap().from_cache);
    assert!(out2.geometry_audit.as_ref().expect("audit").is_valid);
}

#[test]
fn direct_edit_delete_face_move_face_split_face_and_deep_heal_in_document() {
    let mut doc = PartDocument::empty("DirectEditTest");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
    let sk_id = doc.push_feature(
        "SkizzeBasis",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    let boss_id = doc.push_feature(
        "BasisBlock",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let hole_id = doc.push_feature(
        "Durchgangsbohrung",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            x_mm: 10.0,
            y_mm: 0.0,
            diameter_mm: 8.0,
            depth_mm: 20.0,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            thread_designation: None,
            modeled_thread_3d: false,
        },
    );

    let base_out = doc.rebuild(0.2);
    assert!(
        !base_out.has_errors(),
        "base rebuild errors: {:?}",
        base_out.diagnostics
    );
    let expected_hole_vol = 40.0 * 40.0 * 20.0 - std::f64::consts::PI * 16.0 * 20.0;
    assert!(
        (base_out.mass_props.volume_mm3 - expected_hole_vol).abs() < 20.0,
        "base volume mismatch: got {}, expected {}",
        base_out.mass_props.volume_mm3,
        expected_hole_vol
    );

    // 1. MoveFace: push top planar face (+Y) by +5 mm
    let top_face = base_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9 && f.centroid[1] > 19.0)
        .expect("top face must exist");
    let move_id = doc.add_move_face("FlaecheVerschieben", top_face.id, 5.0, Some(&base_out.mesh));
    assert_eq!(
        doc.feature(move_id).unwrap().kind.kind_label(),
        "Flaeche verschieben"
    );
    let after_move = doc.rebuild(0.2);
    assert!(
        !after_move.has_errors(),
        "move_face rebuild errors: {:?}",
        after_move.diagnostics
    );
    let expected_moved_vol = 40.0 * 40.0 * 25.0 - std::f64::consts::PI * 16.0 * 25.0;
    assert!(
        after_move.mass_props.volume_mm3 > base_out.mass_props.volume_mm3 + 5000.0,
        "MoveFace +5 mm must increase volume: before={}, after={}",
        base_out.mass_props.volume_mm3,
        after_move.mass_props.volume_mm3
    );
    assert!(
        (after_move.mass_props.volume_mm3 - expected_moved_vol).abs() < 25.0,
        "MoveFace volume mismatch: got {}, expected {}",
        after_move.mass_props.volume_mm3,
        expected_moved_vol
    );

    // 2. SplitFace: split the moved top face along Right plane (X = 0)
    let moved_top = after_move
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9 && f.centroid[1] > 24.0)
        .expect("moved top face must exist");
    let faces_before_split = after_move.mass_props.num_faces;
    let split_id = doc.add_split_face(
        "FlaecheTeilen",
        moved_top.id,
        PlaneRef::new(BasePlane::Right, 0.0),
        Some(&after_move.mesh),
    );
    assert_eq!(
        doc.feature(split_id).unwrap().kind.kind_label(),
        "Flaeche teilen"
    );
    let after_split = doc.rebuild(0.2);
    assert!(
        !after_split.has_errors(),
        "split_face rebuild errors: {:?}",
        after_split.diagnostics
    );
    assert_eq!(
        after_split.mass_props.num_faces,
        faces_before_split + 1,
        "SplitFace must add exactly 1 face"
    );
    assert!(
        (after_split.mass_props.volume_mm3 - after_move.mass_props.volume_mm3).abs() < 5.0,
        "SplitFace must preserve solid volume"
    );

    // 3. DeleteFace: remove the internal through-hole cylinder face(s) -> restores full 40x40x25 block volume
    let hole_cyl_ids: Vec<u32> = after_split
        .mesh
        .faces
        .iter()
        .filter(|f| f.is_cylindrical && f.is_internal)
        .map(|f| f.id)
        .collect();
    assert!(
        !hole_cyl_ids.is_empty(),
        "internal hole cylinder face(s) must exist"
    );
    let del_id = doc.add_delete_face("BohrungEntfernen", hole_cyl_ids, Some(&after_split.mesh));
    assert_eq!(
        doc.feature(del_id).unwrap().kind.kind_label(),
        "Flaeche loeschen"
    );
    let after_delete = doc.rebuild(0.2);
    assert!(
        !after_delete.has_errors(),
        "delete_face rebuild errors: {:?}",
        after_delete.diagnostics
    );
    let expected_full_vol = 40.0 * 40.0 * 25.0;
    assert!(
        (after_delete.mass_props.volume_mm3 - expected_full_vol).abs() < 25.0,
        "DeleteFace on through-hole must restore full box volume: got {}, expected {}",
        after_delete.mass_props.volume_mm3,
        expected_full_vol
    );

    // 4. DeepHeal: run multi-stage healing pipeline
    let heal_id = doc.add_deep_heal("GeometrieHeilen");
    assert_eq!(
        doc.feature(heal_id).unwrap().kind.kind_label(),
        "Geometrie heilen"
    );
    let after_heal = doc.rebuild(0.2);
    assert!(
        !after_heal.has_errors(),
        "deep_heal rebuild errors: {:?}",
        after_heal.diagnostics
    );
    let heal_rep = after_heal
        .last_heal_report
        .as_ref()
        .expect("DeepHeal must populate last_heal_report");
    assert!(heal_rep.is_valid_after);
    assert!(
        (after_heal.mass_props.volume_mm3 - expected_full_vol).abs() < 25.0,
        "DeepHeal must preserve valid volume"
    );

    // Verify DAG parent wiring
    let dag = doc.dependency_graph();
    assert!(dag.parents_of(move_id).contains(&hole_id));
    assert!(dag.parents_of(split_id).contains(&move_id));
    assert!(dag.parents_of(del_id).contains(&split_id));
    assert!(dag.parents_of(heal_id).contains(&del_id));
    assert!(dag.parents_of(hole_id).contains(&boss_id));

    // 5. Rollback before DeleteFace -> hole returns!
    doc.rollback_count = Some(5); // Sketch, Boss, Hole, MoveFace, SplitFace
    let rolled = doc.rebuild(0.2);
    assert!(!rolled.has_errors());
    assert!(
        (rolled.mass_props.volume_mm3 - expected_moved_vol).abs() < 25.0,
        "rollback before DeleteFace must restore the hole"
    );
    doc.rollback_count = None;

    // 6. .hcad JSON serialization roundtrip
    let json = serde_json::to_string(&doc).expect("serialize .hcad");
    let reloaded: PartDocument = serde_json::from_str(&json).expect("deserialize .hcad");
    let reloaded_out = reloaded.rebuild(0.2);
    assert!(
        !reloaded_out.has_errors(),
        "reloaded rebuild errors: {:?}",
        reloaded_out.diagnostics
    );
    assert!(
        (reloaded_out.mass_props.volume_mm3 - expected_full_vol).abs() < 25.0,
        "reloaded volume mismatch"
    );
    assert!(reloaded_out.last_heal_report.is_some());

    // 7. Strict error diagnostics: invalid MoveFace offset & missing FaceSignature
    let mut err_doc = doc.clone();
    let bad_move = err_doc.add_move_face("ZeroMove", 1, 0.0, None);
    let bad_del = err_doc.push_feature(
        "MissingDel",
        FeatureKind::DeleteFace {
            face_ids: vec![1],
            face_signatures: vec![FaceSignature {
                centroid: [5000.0, 5000.0, 5000.0],
                normal: [0.0, 1.0, 0.0],
                is_planar: true,
                surface_type: Some(SurfaceKind::Sphere),
                ..Default::default()
            }],
        },
    );
    let err_out = err_doc.rebuild(0.2);
    assert!(err_out
        .diagnostics
        .iter()
        .any(|d| d.feature_id == bad_move && d.code == DiagCode::InvalidParameter));
    assert!(err_out
        .diagnostics
        .iter()
        .any(|d| d.feature_id == bad_del && d.code == DiagCode::MissingReference));
}

#[test]
fn face_signature_adjacency_hash_breaks_ties_deterministically() {
    let face_a = hainbuch_kernel::FaceInfo {
        id: 11,
        area_mm2: 400.0,
        centroid: [0.0, 20.0, 0.0],
        normal: [0.0, 1.0, 0.0],
        is_planar: true,
        is_cylindrical: false,
        is_internal: false,
        radius_mm: 0.0,
        axis_origin: [0.0, 0.0, 0.0],
        surface_type: SurfaceKind::Plane,
        bbox_min: [-10.0, 20.0, -10.0],
        bbox_max: [10.0, 20.0, 10.0],
        adjacency_hash: 0x1111_2222_3333_4444,
        ..Default::default()
    };
    let face_b = hainbuch_kernel::FaceInfo {
        id: 22,
        adjacency_hash: 0x9999_8888_7777_6666,
        ..face_a.clone()
    };

    let sig_a = FaceSignature::from(&face_a);
    assert_eq!(sig_a.adjacency_hash, 0x1111_2222_3333_4444);

    let sig_b = FaceSignature::from(&face_b);
    assert_eq!(sig_b.adjacency_hash, 0x9999_8888_7777_6666);

    let mut mesh = RenderMesh::default();
    mesh.faces.push(face_a.clone());
    mesh.faces.push(face_b);

    // Even with identical geometry, adjacency_hash deterministically selects face_a
    let res_a = resolve_faces(&mesh, &[999], &[sig_a]);
    assert_eq!(res_a.ids, vec![11]);
    assert!(res_a.ambiguous.is_empty());
    assert!(res_a.missing.is_empty());

    // And sig_b deterministically selects face_b
    let res_b = resolve_faces(&mesh, &[999], &[sig_b]);
    assert_eq!(res_b.ids, vec![22]);
    assert!(res_b.ambiguous.is_empty());
    assert!(res_b.missing.is_empty());

    // When both faces share the exact same adjacency_hash too, ambiguity is still reported
    let mut tie_mesh = RenderMesh::default();
    tie_mesh.faces.push(face_a.clone());
    tie_mesh.faces.push(hainbuch_kernel::FaceInfo {
        id: 33,
        ..face_a.clone()
    });
    let res_tie = resolve_faces(&tie_mesh, &[11], &[FaceSignature::from(&face_a)]);
    assert!(res_tie.ids.is_empty());
    assert_eq!(res_tie.ambiguous, vec![0]);
}

#[test]
fn imported_cad_dispatches_iges_brep_and_stl_with_fingerprint_cache() {
    let bx = BrepSolid::make_box([30.0, 20.0, 15.0], [0.0, 0.0, 0.0]).expect("box");
    let expected_vol = bx.mass_properties().volume_mm3;

    let iges_path = std::env::temp_dir().join("hainbuch_core_v45_import.iges");
    let brep_path = std::env::temp_dir().join("hainbuch_core_v45_import.brep");
    let stl_path = std::env::temp_dir().join("hainbuch_core_v45_import.stl");
    bx.export_iges(&iges_path).expect("export iges");
    bx.export_brep(&brep_path).expect("export brep");
    bx.export_stl(&stl_path, 0.1).expect("export stl");

    for (label, path) in [
        ("IGES", &iges_path),
        ("BREP", &brep_path),
        ("STL", &stl_path),
    ] {
        let mut doc = PartDocument::empty(format!("Import_{label}"));
        doc.push_feature(
            format!("Import_{label}"),
            FeatureKind::ImportedStep { path: path.clone() },
        );
        let mut cache = RebuildCache::default();
        let out1 = doc.rebuild_incremental(&mut cache, 0.25);
        assert!(
            !out1.has_errors(),
            "{label} import produced diagnostics: {:?}",
            out1.diagnostics
        );
        let vol = out1.mass_props.volume_mm3;
        assert!(
            (vol - expected_vol).abs() / expected_vol < 1e-3,
            "{label} volume mismatch: expected={expected_vol}, got={vol}"
        );
        // Second cached rebuild should be a 100% cache hit via SHA-256 file fingerprint
        let out2 = doc.rebuild_incremental(&mut cache, 0.25);
        assert!(out2.feature_timings.iter().all(|t| t.from_cache));
    }

    let _ = std::fs::remove_file(&iges_path);
    let _ = std::fs::remove_file(&brep_path);
    let _ = std::fs::remove_file(&stl_path);
}

#[test]
fn wave4_config_baseline_reset_prevents_override_leakage() {
    let mut doc = PartDocument::empty("ConfigResetTest");
    doc.parameters.push(GlobalParameter::new("D", "20"));
    doc.parameters.push(GlobalParameter::new("L", "100"));

    // Add two partial configurations: A overrides only D, B overrides only L
    let mut ov_a = HashMap::new();
    ov_a.insert("D".to_string(), "35".to_string());
    doc.configurations.push(PartConfiguration {
        name: "CfgA".into(),
        suppressed_features: Vec::new(),
        parameter_overrides: ov_a,
        material_override: None,
    });
    let mut ov_b = HashMap::new();
    ov_b.insert("L".to_string(), "180".to_string());
    doc.configurations.push(PartConfiguration {
        name: "CfgB".into(),
        suppressed_features: Vec::new(),
        parameter_overrides: ov_b,
        material_override: None,
    });

    assert!(doc.activate_configuration("CfgA"));
    assert_eq!(
        doc.parameters.iter().find(|p| p.name == "D").unwrap().expr,
        "35"
    );
    assert_eq!(
        doc.parameters.iter().find(|p| p.name == "L").unwrap().expr,
        "100"
    );

    // Switching to CfgB must cleanly reset D back to baseline "20" (no leak from CfgA!)
    assert!(doc.activate_configuration("CfgB"));
    assert_eq!(
        doc.parameters.iter().find(|p| p.name == "D").unwrap().expr,
        "20",
        "D leaked from CfgA into CfgB!"
    );
    assert_eq!(
        doc.parameters.iter().find(|p| p.name == "L").unwrap().expr,
        "180"
    );

    // Backward compatibility: legacy JSON without config_baseline_parameters deserializes cleanly
    let mut val = serde_json::to_value(&doc).unwrap();
    val.as_object_mut()
        .unwrap()
        .remove("config_baseline_parameters");
    let legacy: PartDocument = serde_json::from_value(val).unwrap();
    assert!(legacy.config_baseline_parameters.is_empty());
}

#[test]
fn wave4_mirrored_and_patterned_thread_knurl_callouts_and_sweep_cutter_extension() {
    // 1. Part with M8 RH thread + RBL knurl mirrored (fuse: true) -> RH + LH threads & RBL + RBR knurls
    let mut doc = PartDocument::empty("MirrorThreadKnurl");
    let mut sk = Sketch2D::new();
    sk.add_circle(25.0, 0.0, 12.0, false);
    let sk_id = doc.push_feature(
        "SkBoss",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Boss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );
    doc.push_feature(
        "M8Gewinde",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            x_mm: 25.0,
            y_mm: 0.0,
            diameter_mm: 6.8,
            depth_mm: 20.0,
            through_all: false,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: Some("M8".into()),
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    doc.push_feature(
        "LinksRaendel",
        FeatureKind::Knurl {
            face_id: 0,
            face_signature: None,
            plane: PlaneRef::new(BasePlane::Top, 5.0),
            pattern: KnurlPattern::LeftRBL,
            pitch_mm: 0.8,
            length_mm: 15.0,
            offset_mm: 0.0,
            depth_mm: 0.3,
            modeled_3d: false,
        },
    );
    doc.push_feature(
        "Spiegeln",
        FeatureKind::MirrorBody {
            plane: PlaneRef::new(BasePlane::Right, 0.0),
            fuse: true,
        },
    );

    let out = doc.rebuild(0.35);
    assert!(!out.has_errors(), "mirror errors: {:?}", out.diagnostics);

    let (resolved_threads, resolved_knurls) =
        collect_resolved_explicit_threads_and_knurls(&doc, &out.mesh);
    assert_eq!(resolved_threads.len(), 2);
    assert!(
        resolved_threads
            .iter()
            .any(|t| !t.left_hand && t.designation == "M8"),
        "expected original RH M8, got: {:?}",
        resolved_threads
    );
    assert!(
        resolved_threads
            .iter()
            .any(|t| t.left_hand && t.designation == "M8 LH" && t.label_de.contains("LH")),
        "expected mirrored LH M8 with updated callout, got: {:?}",
        resolved_threads
    );
    assert_eq!(resolved_knurls.len(), 2);
    assert!(resolved_knurls
        .iter()
        .any(|k| k.callout == "RBL 0,8 DIN 82"));
    assert!(resolved_knurls
        .iter()
        .any(|k| k.callout == "RBR 0,8 DIN 82"));

    // 2. Sweep cutter spine extension prevents coplanar entry/exit membrane slivers
    let extended = extend_sweep_cutter_spine(&[[0.0, 0.0, 0.0], [0.0, 20.0, 0.0]], 0.5);
    assert!((extended[0][1] - (-0.5)).abs() < 1e-9);
    assert!((extended[1][1] - 20.5).abs() < 1e-9);

    let mut sw_doc = PartDocument::empty("SweepCutSliverGuard");
    let mut sk_blk = Sketch2D::new();
    sk_blk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
    let sk_blk_id = sw_doc.push_feature(
        "SkBlk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_blk,
        },
    );
    sw_doc.push_feature(
        "Block",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_blk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    sw_doc.push_feature(
        "ThroughPipeCut",
        FeatureKind::SweepPipe {
            spine_points: vec![[0.0, 0.0, 0.0], [0.0, 20.0, 0.0]],
            spine_sketch_3d_id: None,
            outer_dia_mm: 10.0,
            wall_mm: 0.0,
            cut: true,
        },
    );
    let sw_out = sw_doc.rebuild(0.35);
    assert!(
        !sw_out.has_errors(),
        "sweep cut errors: {:?}",
        sw_out.diagnostics
    );
    let expected_vol = 40.0 * 40.0 * 20.0 - std::f64::consts::PI * 25.0 * 20.0;
    assert!(
        (sw_out.mass_props.volume_mm3 - expected_vol).abs() < 50.0,
        "expected clean through channel vol ~{expected_vol:.1}, got {:.1}",
        sw_out.mass_props.volume_mm3
    );
}

#[test]
fn v481_thread_parameter_bindings_midpoint_and_config_material_empty_baseline_restore() {
    // 1. collect_resolved_explicit_threads_and_knurls applies parameter_bindings & emits midpoint
    let mut doc = PartDocument::empty("ParamThreadMidpoint");
    doc.set_parameter("TH_DIA", "12.0", "mm", "");
    doc.set_parameter("TH_PITCH", "1.75", "mm", "");
    doc.set_parameter("TH_LEN", "20.0", "mm", "");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 50.0, 50.0, false);
    let sk_id = doc.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Blk",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 40.0,
            symmetric: false,
            reverse: false,
        },
    );
    // Horizontal thread on Front plane offset=5.0 (+Z normal), starting at Z=5.0 with bound length=20.0
    // => threaded axial interval is Z=[5.0, 25.0], so midpoint MUST be Z=15.0!
    let th_id = doc.push_feature(
        "ParamThread",
        FeatureKind::Thread {
            face_id: 0,
            face_signature: None,
            plane: PlaneRef::new(BasePlane::Front, 5.0),
            x_mm: 0.0,
            y_mm: 20.0,
            designation: "M8".into(),
            nominal_dia_mm: 8.0,
            pitch_mm: 1.25,
            length_mm: 10.0,
            through_all: false,
            is_internal: true,
            left_hand: false,
            modeled_3d: false,
            add_chamfer_lead: false,
        },
    );
    doc.bind_parameter(th_id, "nominal_dia_mm", "TH_DIA");
    doc.bind_parameter(th_id, "pitch_mm", "TH_PITCH");
    doc.bind_parameter(th_id, "length_mm", "TH_LEN");

    let out = doc.rebuild(0.35);
    assert!(!out.has_errors(), "rebuild errors: {:?}", out.diagnostics);
    let (threads, _) = collect_resolved_explicit_threads_and_knurls(&doc, &out.mesh);
    assert_eq!(threads.len(), 1);
    let th = &threads[0];
    assert!(
        (th.nominal_dia_mm - 12.0).abs() < 1e-6,
        "bound nominal_dia_mm must be 12.0, got {}",
        th.nominal_dia_mm
    );
    assert!(
        (th.pitch_mm - 1.75).abs() < 1e-6,
        "bound pitch_mm must be 1.75, got {}",
        th.pitch_mm
    );
    assert!(
        (th.length_mm - 20.0).abs() < 1e-6,
        "bound length_mm must be 20.0, got {}",
        th.length_mm
    );
    assert!(
        (th.axis_origin[2] - 15.0).abs() < 1e-6,
        "thread axis_origin must be at axial midpoint Z=15.0 (not entry Z=5.0), got {:?}",
        th.axis_origin
    );

    // 2. activate_configuration restores baseline material AND resets empty baseline parameters cleanly
    let mut cfg_doc = PartDocument::empty("EmptyBaselineConfigTest");
    cfg_doc.material = MaterialKind::Aluminum6061;
    assert!(cfg_doc.parameters.is_empty());
    cfg_doc.configurations.push(PartConfiguration {
        name: "TitaniumOverride".into(),
        suppressed_features: Vec::new(),
        parameter_overrides: HashMap::from([("TEMP_P".into(), "42.0".into())]),
        material_override: Some(MaterialKind::TitaniumTi6Al4V),
    });
    cfg_doc.configurations.push(PartConfiguration {
        name: "DefaultNoOverrides".into(),
        suppressed_features: Vec::new(),
        parameter_overrides: HashMap::new(),
        material_override: None,
    });
    assert!(cfg_doc.activate_configuration("TitaniumOverride"));
    assert_eq!(cfg_doc.material, MaterialKind::TitaniumTi6Al4V);
    assert_eq!(cfg_doc.parameters.len(), 1);

    assert!(cfg_doc.activate_configuration("DefaultNoOverrides"));
    assert_eq!(
        cfg_doc.material,
        MaterialKind::Aluminum6061,
        "baseline material must be restored when target config has material_override=None"
    );
    assert!(
        cfg_doc.parameters.is_empty(),
        "empty baseline parameters must be restored cleanly without leaking TEMP_P: {:?}",
        cfg_doc.parameters
    );
}

#[test]
fn v500_ellipse_and_bspline_extrude_produce_exact_solids() {
    // 1. Analytical Ellipse Extrude (rotated 30°) + exact volume PI * rx * ry * h
    let rx = 25.0_f64;
    let ry = 14.0_f64;
    let h = 18.0_f64;
    let mut doc_el = PartDocument::empty("V500_EllipseExtrude");
    let mut sk_el = Sketch2D::new();
    sk_el
        .add_ellipse(0.0, 0.0, rx, ry, 30.0_f64.to_radians(), false)
        .expect("valid ellipse");
    let sk_el_id = doc_el.push_feature(
        "SkizzeEllipse",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_el,
        },
    );
    doc_el.push_feature(
        "AustragenEllipse",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_el_id,
            depth_mm: h,
            symmetric: false,
            reverse: false,
        },
    );
    let out_el = doc_el.rebuild(0.25);
    assert!(
        !out_el.has_errors(),
        "ellipse extrude errors: {:?}",
        out_el.diagnostics
    );
    assert!(out_el.solid.is_some());
    let expected_el_vol = std::f64::consts::PI * rx * ry * h;
    let rel_err = (out_el.mass_props.volume_mm3 - expected_el_vol).abs() / expected_el_vol;
    assert!(
        rel_err < 1e-3,
        "ellipse extrude volume {:.3} vs exact {:.3} (rel_err {:.5})",
        out_el.mass_props.volume_mm3,
        expected_el_vol,
        rel_err
    );

    // Also verify Ellipse ExtrudeCut (negative/reverse direction) subtracts cleanly
    let mut sk_cut = Sketch2D::new();
    sk_cut
        .add_ellipse(0.0, 0.0, 10.0, 6.0, 0.0, false)
        .expect("valid inner ellipse");
    let sk_cut_id = doc_el.push_feature(
        "SkizzeEllipseCut",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_cut,
        },
    );
    doc_el.push_feature(
        "SchnittEllipse",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_cut_id,
            depth_mm: h,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    let out_cut = doc_el.rebuild(0.25);
    assert!(
        !out_cut.has_errors(),
        "ellipse cut errors: {:?}",
        out_cut.diagnostics
    );
    let expected_cut_vol = expected_el_vol - std::f64::consts::PI * 10.0 * 6.0 * h;
    let cut_rel_err = (out_cut.mass_props.volume_mm3 - expected_cut_vol).abs() / expected_cut_vol;
    assert!(
        cut_rel_err < 2e-3,
        "ellipse cut volume {:.3} vs exact {:.3}",
        out_cut.mass_props.volume_mm3,
        expected_cut_vol
    );

    // 2. Analytical Closed B-Spline Extrude + RevolveBoss compatibility + JSON roundtrip
    let mut doc_sp = PartDocument::empty("V500_BSplineExtrude");
    let mut sk_sp = Sketch2D::new();
    sk_sp
        .add_spline(
            &[
                [20.0, 0.0],
                [10.0, 18.0],
                [-14.0, 14.0],
                [-20.0, -4.0],
                [-6.0, -18.0],
                [14.0, -14.0],
            ],
            true,
            false,
        )
        .expect("valid closed spline");
    let sk_sp_id = doc_sp.push_feature(
        "SkizzeBSpline",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_sp,
        },
    );
    doc_sp.push_feature(
        "AustragenBSpline",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_sp_id,
            depth_mm: 15.0,
            symmetric: true,
            reverse: false,
        },
    );
    let out_sp = doc_sp.rebuild(0.25);
    assert!(
        !out_sp.has_errors(),
        "bspline extrude errors: {:?}",
        out_sp.diagnostics
    );
    assert!(out_sp.solid.is_some());
    assert!(
        out_sp.mass_props.volume_mm3 > 8_000.0 && out_sp.mass_props.volume_mm3 < 30_000.0,
        "unexpected closed B-Spline volume: {}",
        out_sp.mass_props.volume_mm3
    );

    // .hcad JSON roundtrip preserves Ellipse and B-Spline features cleanly
    let json_el = serde_json::to_string(&doc_el).expect("serialize ellipse doc");
    let round_el = PartDocument::from_json_str(&json_el).expect("deserialize ellipse doc");
    assert_eq!(round_el.features.len(), doc_el.features.len());
    let json_sp = serde_json::to_string(&doc_sp).expect("serialize bspline doc");
    let round_sp = PartDocument::from_json_str(&json_sp).expect("deserialize bspline doc");
    assert_eq!(round_sp.features.len(), doc_sp.features.len());
}

#[test]
fn v500_sketch3d_helix_sweep_pipe_builds_valid_3d_spring_and_dag() {
    let mut doc = PartDocument::empty("V500_HelixSpring3D");
    let mut s3d = Sketch3D::new();
    let radius_mm = 12.0_f64;
    let pitch_mm = 8.0_f64;
    let turns = 2.5_f64;
    s3d.add_helix(
        [0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        radius_mm,
        pitch_mm,
        turns,
        true,
    )
    .expect("valid helix");
    let expected_len = s3d.total_length_mm();
    let s3d_id = doc.add_sketch_3d("3D-Skizze1 (Schraubenfeder)", s3d);

    let s3d_node = doc.feature(s3d_id).expect("sketch3d node");
    assert_eq!(s3d_node.kind.kind_label(), "3D-Skizze");
    assert_eq!(s3d_node.icon(), "[3D]");

    let wire_dia = 3.0_f64;
    let sweep_id = doc.push_feature(
        "Rohraustragung1 (Feder)",
        FeatureKind::SweepPipe {
            spine_points: Vec::new(),
            spine_sketch_3d_id: Some(s3d_id),
            outer_dia_mm: wire_dia,
            wall_mm: 0.0,
            cut: false,
        },
    );

    let out = doc.rebuild(0.35);
    assert!(
        !out.has_errors(),
        "sketch3d helix sweep errors: {:?}",
        out.diagnostics
    );
    assert!(out.solid.is_some());
    let wire_r = wire_dia * 0.5;
    let approx_vol = std::f64::consts::PI * wire_r * wire_r * expected_len;
    let rel_err = (out.mass_props.volume_mm3 - approx_vol).abs() / approx_vol;
    assert!(
        rel_err < 0.12,
        "helical spring volume {:.1} vs approx {:.1} (rel_err {:.3})",
        out.mass_props.volume_mm3,
        approx_vol,
        rel_err
    );

    // Verify DAG wiring: parents, children, can_delete, can_move, suppression_cascade
    let dag = doc.dependency_graph();
    assert!(
        dag.parents_of(sweep_id).contains(&s3d_id),
        "SweepPipe must depend on Sketch3D parent in DAG"
    );
    assert!(
        dag.children_of(s3d_id).contains(&sweep_id),
        "Sketch3D must list SweepPipe as DAG child"
    );
    assert!(
        DependencyGraph::can_delete(&doc.features, s3d_id).is_err(),
        "deleting referenced Sketch3D must be blocked"
    );
    assert!(
        DependencyGraph::can_move(&doc.features, sweep_id, 0).is_err(),
        "moving SweepPipe before its Sketch3D must be blocked"
    );
    let cascade = DependencyGraph::suppression_cascade(&doc.features, s3d_id);
    assert!(
        cascade.contains(&sweep_id),
        "suppressing Sketch3D must cascade to SweepPipe: {cascade:?}"
    );

    // Verify JSON roundtrip + backward compatibility for legacy SweepPipe without spine_sketch_3d_id
    let json_str = serde_json::to_string(&doc).expect("serialize spring doc");
    let parsed = PartDocument::from_json_str(&json_str).expect("deserialize spring doc");
    assert_eq!(parsed.features.len(), 2);

    let legacy_sweep_json = r#"{
        "SweepPipe": {
            "spine_points": [[0.0, 0.0, 0.0], [0.0, 20.0, 0.0]],
            "outer_dia_mm": 6.0,
            "wall_mm": 0.0,
            "cut": false
        }
    }"#;
    let legacy_kind: FeatureKind =
        serde_json::from_str(legacy_sweep_json).expect("legacy SweepPipe JSON must parse");
    assert!(matches!(
        legacy_kind,
        FeatureKind::SweepPipe {
            spine_sketch_3d_id: None,
            ..
        }
    ));

    // Verify SweepProfile with Sketch3D smooth 3D spline rail + elliptical 2D cross-section
    let mut doc_sp = PartDocument::empty("V500_SweepProfile3DSpline");
    let mut sk_prof = Sketch2D::new();
    sk_prof
        .add_ellipse(0.0, 0.0, 4.0, 2.5, 0.0, false)
        .expect("valid ellipse profile");
    let sk_prof_id = doc_sp.push_feature(
        "SkizzeProfil",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            plane_feature_id: None,
            sketch: sk_prof,
        },
    );
    let mut rail = Sketch3D::new();
    rail.add_spline(
        &[
            [0.0, 0.0, 0.0],
            [0.0, 20.0, 8.0],
            [0.0, 40.0, -4.0],
            [0.0, 60.0, 0.0],
        ],
        false,
        false,
    )
    .expect("valid 3D spline rail");
    let rail_id = doc_sp.add_sketch_3d("3D-Leitkurve", rail);
    let sp_id = doc_sp.push_feature(
        "ProfilSweep3D",
        FeatureKind::SweepProfile {
            sketch_id: sk_prof_id,
            spine_points: Vec::new(),
            spine_sketch_3d_id: Some(rail_id),
            cut: false,
        },
    );
    let out_sp = doc_sp.rebuild(0.35);
    assert!(
        !out_sp.has_errors(),
        "sweep_profile 3D spline errors: {:?}",
        out_sp.diagnostics
    );
    assert!(out_sp.solid.is_some());
    assert!(out_sp.mass_props.volume_mm3 > 1_000.0);
    let dag_sp = doc_sp.dependency_graph();
    assert!(dag_sp.parents_of(sp_id).contains(&sk_prof_id));
    assert!(dag_sp.parents_of(sp_id).contains(&rail_id));
    assert!(DependencyGraph::can_delete(&doc_sp.features, rail_id).is_err());
}

#[test]
fn v500_wave_a_sheet_metal_text_engrave_thicken_and_fill_patch_rebuild_and_roundtrip() {
    // 1. SheetMetal parametric feature + .hcad JSON roundtrip
    let mut sm_doc = PartDocument::empty("V500_Blechteil");
    let sm_part = crate::sheet_metal::SheetMetalPart::sample_bracket();
    let sm_id = sm_doc.add_sheet_metal("Blech-U-Winkel", sm_part);
    assert_eq!(sm_doc.feature(sm_id).unwrap().kind.kind_label(), "Blech");
    assert_eq!(sm_doc.feature(sm_id).unwrap().icon(), "[BL]");
    let sm_out = sm_doc.rebuild(0.35);
    assert!(
        !sm_out.has_errors(),
        "SheetMetal rebuild errors: {:?}",
        sm_out.diagnostics
    );
    let sm_vol = sm_out.mass_props.volume_mm3;
    assert!(
        sm_vol > 10_000.0,
        "expected SheetMetal volume > 10000, got {sm_vol}"
    );
    let sm_json = serde_json::to_string(&sm_doc).expect("serialize SheetMetal .hcad");
    let sm_rt: PartDocument = serde_json::from_str(&sm_json).expect("deserialize SheetMetal .hcad");
    let sm_rt_out = sm_rt.rebuild(0.35);
    assert!(!sm_rt_out.has_errors());
    assert!((sm_rt_out.mass_props.volume_mm3 - sm_vol).abs() < 1e-2);

    // 2. TextEngrave ("HAINBUCH-5") emboss & engrave + DAG plane_feature_id + NoBaseBody check
    let mut no_base = PartDocument::empty("V500_TextNoBase");
    no_base.add_text_engrave(
        "GravurOhneKoerper",
        "HAINBUCH-5",
        PlaneRef::new(BasePlane::Top, 0.0),
        None,
        None,
        8.0,
        1.0,
        1.2,
        false,
        None,
    );
    let no_base_out = no_base.rebuild(0.35);
    assert!(
        no_base_out
            .diagnostics
            .iter()
            .any(|d| d.code == DiagCode::NoBaseBody),
        "TextEngrave without base body must emit NoBaseBody"
    );

    let mut tx_doc = PartDocument::empty("V500_TextEngrave");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 120.0, 40.0, false);
    let sk_id = tx_doc.push_feature(
        "SkizzeBasis",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    tx_doc.push_feature(
        "Basisplatte",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 12.0,
            symmetric: false,
            reverse: false,
        },
    );
    let base_out = tx_doc.rebuild(0.35);
    assert!(!base_out.has_errors());
    let base_vol = base_out.mass_props.volume_mm3;

    let ref_plane_id = tx_doc.push_feature(
        "Gravurebene",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Top, 12.0),
            visible: true,
            definition: Some(RefPlaneDef::OffsetAngle {
                parent_plane_id: None,
                base: BasePlane::Top,
                offset_mm: 12.0,
                angle_deg: 0.0,
                angle_v_deg: 0.0,
            }),
        },
    );

    // Emboss "HAINBUCH-5" on top ref plane
    let mut emboss_doc = tx_doc.clone();
    let emboss_id = emboss_doc.add_text_engrave(
        "Praegung1",
        "HAINBUCH-5",
        PlaneRef::new(BasePlane::Top, 12.0),
        Some(ref_plane_id),
        None,
        8.0,
        1.5,
        1.2,
        true,
        None,
    );
    assert_eq!(
        emboss_doc.feature(emboss_id).unwrap().kind.kind_label(),
        "3D-Gravur"
    );
    assert_eq!(emboss_doc.feature(emboss_id).unwrap().icon(), "[TX]");
    // DAG must track plane_feature_id dependency
    let tx_dag = emboss_doc.dependency_graph();
    assert!(tx_dag.parents_of(emboss_id).contains(&ref_plane_id));
    assert!(DependencyGraph::can_delete(&emboss_doc.features, ref_plane_id).is_err());
    assert!(
        DependencyGraph::suppression_cascade(&emboss_doc.features, ref_plane_id)
            .contains(&emboss_id)
    );

    let emboss_out = emboss_doc.rebuild(0.35);
    assert!(
        !emboss_out.has_errors(),
        "TextEngrave emboss errors: {:?}",
        emboss_out.diagnostics
    );
    assert!(
        emboss_out.mass_props.volume_mm3 > base_vol + 10.0,
        "emboss must increase volume: base={base_vol}, got={}",
        emboss_out.mass_props.volume_mm3
    );
    let emboss_json = serde_json::to_string(&emboss_doc).expect("serialize TextEngrave .hcad");
    let emboss_rt: PartDocument =
        serde_json::from_str(&emboss_json).expect("deserialize TextEngrave .hcad");
    let emboss_rt_out = emboss_rt.rebuild(0.35);
    assert!(!emboss_rt_out.has_errors());
    assert!((emboss_rt_out.mass_props.volume_mm3 - emboss_out.mass_props.volume_mm3).abs() < 1.0);

    // Engrave (cut) "HAINBUCH-5" using planar top face signature
    let top_face = base_out
        .mesh
        .faces
        .iter()
        .find(|f| f.surface_type == SurfaceKind::Plane && f.normal[1] > 0.9)
        .expect("top planar face");
    let mut engrave_doc = tx_doc.clone();
    engrave_doc.add_text_engrave(
        "Gravur1",
        "HAINBUCH-5",
        PlaneRef::new(BasePlane::Top, 12.0),
        None,
        Some(top_face.id),
        8.0,
        1.5,
        1.2,
        false,
        Some(&base_out.mesh),
    );
    let engrave_out = engrave_doc.rebuild(0.35);
    assert!(
        !engrave_out.has_errors(),
        "TextEngrave cut errors: {:?}",
        engrave_out.diagnostics
    );
    assert!(
        engrave_out.mass_props.volume_mm3 < base_vol - 10.0,
        "engrave must decrease volume: base={base_vol}, got={}",
        engrave_out.mass_props.volume_mm3
    );

    // 3. ThickenSurface + .hcad JSON roundtrip
    let mut thick_doc = tx_doc.clone();
    let thick_id =
        thick_doc.add_thicken_surface("Aufdicken1", top_face.id, 4.0, false, Some(&base_out.mesh));
    assert_eq!(
        thick_doc.feature(thick_id).unwrap().kind.kind_label(),
        "Flaeche aufdicken"
    );
    assert_eq!(thick_doc.feature(thick_id).unwrap().icon(), "[TH]");
    let thick_out = thick_doc.rebuild(0.35);
    assert!(
        !thick_out.has_errors(),
        "ThickenSurface errors: {:?}",
        thick_out.diagnostics
    );
    // 120 * 40 * 4 = 19_200 mm^3
    assert!(
        (thick_out.mass_props.volume_mm3 - 19_200.0).abs() < 50.0,
        "expected ~19200 mm^3, got {}",
        thick_out.mass_props.volume_mm3
    );
    let thick_json = serde_json::to_string(&thick_doc).expect("serialize ThickenSurface .hcad");
    let thick_rt: PartDocument =
        serde_json::from_str(&thick_json).expect("deserialize ThickenSurface .hcad");
    assert!(!thick_rt.rebuild(0.35).has_errors());

    // 4. FillPatch + .hcad JSON roundtrip
    let mut fill_doc = PartDocument::empty("V500_FillPatch");
    let fill_id = fill_doc.add_fill_patch(
        "FlaecheFuellen1",
        vec![
            [0.0, 0.0, 0.0],
            [50.0, 0.0, 0.0],
            [50.0, 0.0, 30.0],
            [0.0, 0.0, 30.0],
        ],
        3.0,
    );
    assert_eq!(
        fill_doc.feature(fill_id).unwrap().kind.kind_label(),
        "Flaeche fuellen"
    );
    assert_eq!(fill_doc.feature(fill_id).unwrap().icon(), "[FP]");
    let fill_out = fill_doc.rebuild(0.35);
    assert!(
        !fill_out.has_errors(),
        "FillPatch errors: {:?}",
        fill_out.diagnostics
    );
    // 50 * 30 * 3 = 4_500 mm^3
    assert!(
        (fill_out.mass_props.volume_mm3 - 4_500.0).abs() < 50.0,
        "expected ~4500 mm^3, got {}",
        fill_out.mass_props.volume_mm3
    );
    let fill_json = serde_json::to_string(&fill_doc).expect("serialize FillPatch .hcad");
    let fill_rt: PartDocument =
        serde_json::from_str(&fill_json).expect("deserialize FillPatch .hcad");
    assert!(!fill_rt.rebuild(0.35).has_errors());
}

#[test]
fn tnp_repair_wizard_rebinds_broken_fillet_and_shell_cleanly() {
    let mut doc = PartDocument::empty("TnpRepairTest");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(-20.0, -15.0, 20.0, 15.0, false);
    let sid = doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "BaseExt",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 25.0,
            symmetric: false,
            reverse: false,
        },
    );
    let base_out = doc.rebuild(0.35);
    let vert_eid = base_out
        .mesh
        .edges
        .iter()
        .find(|e| (e.bbox_max[1] - e.bbox_min[1]).abs() > 20.0)
        .expect("vertical side edge")
        .id;

    // Deliberately create a Fillet with an invalid/broken edge ID (9999) and Shell with invalid face ID (9999)
    // Use radius_mm = 4.0 > thickness_mm = 2.0 on an orthogonal vertical edge so inner offset r_inner = +2.0 mm > 0
    // across OCCT 7.6 (Linux) and OCCT 7.8 (macOS/Windows).
    let fil_id = doc.push_feature(
        "BrokenFillet",
        FeatureKind::Fillet {
            edge_ids: vec![9999],
            edge_signatures: vec![],
            radius_mm: 4.0,
            radius_end_mm: None,
        },
    );
    let sh_id = doc.push_feature(
        "BrokenShell",
        FeatureKind::Shell {
            remove_face_ids: vec![9999],
            face_signatures: vec![],
            thickness_mm: 2.0,
            face_thickness_overrides: vec![],
        },
    );
    let broken_out = doc.rebuild(0.35);
    assert!(broken_out.has_errors(), "Invalid IDs must produce errors");

    // Repair Fillet first, rebuild to obtain post-fillet CapTop face ID (normal[1] > 0.9),
    // then repair Shell with that post-fillet top face ID and verify genuine shelling.
    doc.repair_broken_reference(fil_id, &[], &[vert_eid])
        .expect("repair fillet");
    let filleted_out = doc.rebuild(0.35);
    let top_fid = filleted_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("post-fillet top face")
        .id;
    doc.repair_broken_reference(sh_id, &[top_fid], &[])
        .expect("repair shell");
    let fixed_out = doc.rebuild(0.35);
    assert!(
        !fixed_out.has_errors(),
        "Repaired features must rebuild cleanly: {:?}",
        fixed_out.diagnostics
    );
    assert!(
        1000.0 < fixed_out.mass_props.volume_mm3
            && fixed_out.mass_props.volume_mm3 < filleted_out.mass_props.volume_mm3 * 0.85,
        "Repaired shell must genuinely reduce volume: fixed={:.2} mm^3 vs filleted={:.2} mm^3",
        fixed_out.mass_props.volume_mm3,
        filleted_out.mass_props.volume_mm3
    );
}

#[test]
fn face_and_edge_signature_f64_precision_and_legacy_fail_closed() {
    use crate::naming::{resolve_edges, SignaturePrecision};

    let y0 = 750_000.0_f64;
    let face_a = hainbuch_kernel::FaceInfo {
        id: 11,
        area_mm2: 100.0,
        centroid: [0.0, y0 as f32, 0.0],
        centroid_f64: Some([0.0, y0, 0.0]),
        normal: [0.0, 1.0, 0.0],
        is_planar: true,
        surface_type: SurfaceKind::Plane,
        bbox_min: [-5.0, y0 as f32, -5.0],
        bbox_max: [5.0, y0 as f32, 5.0],
        bbox_min_f64: Some([-5.0, y0, -5.0]),
        bbox_max_f64: Some([5.0, y0, 5.0]),
        ..Default::default()
    };
    let face_b = hainbuch_kernel::FaceInfo {
        id: 22,
        centroid: [0.0, (y0 + 0.005) as f32, 0.0],
        centroid_f64: Some([0.0, y0 + 0.005, 0.0]),
        bbox_min: [-5.0, (y0 + 0.005) as f32, -5.0],
        bbox_max: [5.0, (y0 + 0.005) as f32, 5.0],
        bbox_min_f64: Some([-5.0, y0 + 0.005, -5.0]),
        bbox_max_f64: Some([5.0, y0 + 0.005, 5.0]),
        ..face_a.clone()
    };
    assert_eq!(face_a.centroid[1], face_b.centroid[1]);

    let exact_sig = FaceSignature::from(&face_a);
    assert_eq!(
        exact_sig.precision_provenance(),
        SignaturePrecision::ExactF64
    );
    assert!(exact_sig.matches_live_face(&face_a, 2.0));
    assert!(!exact_sig.matches_live_face(&face_b, 2.0));

    let mut mesh = RenderMesh::default();
    mesh.faces.push(face_a.clone());
    mesh.faces.push(face_b);
    let r_exact = resolve_faces(&mesh, &[], &[exact_sig]);
    assert_eq!(r_exact.ids, vec![11]);
    assert!(r_exact.ambiguous.is_empty());

    // Legacy f32-only signature (no *_world_f64) must fail closed on 5 um neighbors at 750 m
    let legacy_sig = FaceSignature {
        centroid: face_a.centroid,
        normal: face_a.normal,
        is_planar: true,
        surface_type: Some(SurfaceKind::Plane),
        bbox_min: Some(face_a.bbox_min),
        bbox_max: Some(face_a.bbox_max),
        area_mm2: Some(100.0),
        is_internal: Some(false),
        ..Default::default()
    };
    assert_eq!(
        legacy_sig.precision_provenance(),
        SignaturePrecision::LegacyF32Quantized
    );
    let r_leg = resolve_faces(&mesh, &[], &[legacy_sig]);
    assert!(r_leg.ids.is_empty());
    assert_eq!(r_leg.ambiguous, vec![0]);

    // Same for EdgeSignature at 750 m
    let edge_a = hainbuch_kernel::EdgeInfo {
        id: 31,
        length_mm: 20.0,
        midpoint: [0.0, y0 as f32, 0.0],
        midpoint_f64: Some([0.0, y0, 0.0]),
        curve_type: CurveKind::Line,
        tangent: [0.0, 0.0, 1.0],
        bbox_min: [0.0, y0 as f32, -10.0],
        bbox_max: [0.0, y0 as f32, 10.0],
        bbox_min_f64: Some([0.0, y0, -10.0]),
        bbox_max_f64: Some([0.0, y0, 10.0]),
        ..Default::default()
    };
    let edge_b = hainbuch_kernel::EdgeInfo {
        id: 32,
        midpoint: [0.0, (y0 + 0.005) as f32, 0.0],
        midpoint_f64: Some([0.0, y0 + 0.005, 0.0]),
        bbox_min: [0.0, (y0 + 0.005) as f32, -10.0],
        bbox_max: [0.0, (y0 + 0.005) as f32, 10.0],
        bbox_min_f64: Some([0.0, y0 + 0.005, -10.0]),
        bbox_max_f64: Some([0.0, y0 + 0.005, 10.0]),
        ..edge_a.clone()
    };
    let mut emesh = RenderMesh::default();
    emesh.edges.push(edge_a.clone());
    emesh.edges.push(edge_b);
    let exact_esig = EdgeSignature::from(&edge_a);
    let re_exact = resolve_edges(&emesh, &[], &[exact_esig]);
    assert_eq!(re_exact.ids, vec![31]);
    assert!(re_exact.ambiguous.is_empty());
}
