//! Built-in parametric sample part templates.

use super::*;

impl PartDocument {
    /// Creates a realistic parametric Hainbuch precision clamping flange on launch.
    pub fn sample_hainbuch_flange() -> Self {
        let mut doc = Self::empty("Hainbuch_Spannflansch_DN110");
        doc.material = MaterialKind::AlloySteel42CrMo4;
        doc.set_parameter("Flansch_D", "110", "mm", "Aussendurchmesser Grundflansch");
        doc.set_parameter("Flansch_H", "18", "mm", "Flanschhoehe");
        doc.set_parameter("Nabe_H", "28", "mm", "Spannnabenhoehe");
        doc.set_parameter(
            "Lochkreis_D",
            "Flansch_D * 0.8",
            "mm",
            "Lochkreisdurchmesser 6x M10",
        );
        doc.set_parameter("Verrundung_R", "1.0", "mm", "Kantenverrundung");

        // 1. Base Flange Sketch (Ø110 mm on Top Plane)
        let mut sk_base = Sketch2D::new();
        let base_circle_id = sk_base.add_circle(0.0, 0.0, 55.0, false);
        let sk_base_id = doc.push_feature(
            "Skizze1 (Grundflansch Ø110)",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_base,
            },
        );

        let ext_base_id = doc.push_feature(
            "Austragen1 (Flansch 18 mm)",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_base_id,
                depth_mm: 18.0,
                symmetric: false,
                reverse: false,
            },
        );

        // 2. Precision Clamping Hub Sketch (Ø64 mm at Y = 18 mm)
        let mut sk_hub = Sketch2D::new();
        sk_hub.add_circle(0.0, 0.0, 32.0, false);
        let sk_hub_id = doc.push_feature(
            "Skizze2 (Spannnabe Ø64)",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 18.0),
                plane_feature_id: None,
                sketch: sk_hub,
            },
        );

        let ext_hub_id = doc.push_feature(
            "Austragen2 (Spannnabe)",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_hub_id,
                depth_mm: 28.0,
                symmetric: false,
                reverse: false,
            },
        );

        // 3. Keyway / Indexing Slot Sketch on top of hub (cleanly exits OD without slivers)
        let mut sk_key = Sketch2D::new();
        sk_key.add_rectangle(0.0, 29.0, 12.0, 18.0, false);
        let sk_key_id = doc.push_feature(
            "Skizze3 (Mitnehmernut)",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 36.0),
                plane_feature_id: None,
                sketch: sk_key,
            },
        );

        doc.push_feature(
            "Schnitt1 (Mitnehmernut)",
            FeatureKind::ExtrudeCut {
                sketch_id: sk_key_id,
                depth_mm: 14.0,
                through_all: false,
                symmetric: false,
                reverse: false,
            },
        );

        // 4. Central Precision Bore (Ø34 mm through all)
        let mut sk_bore = Sketch2D::new();
        sk_bore.add_circle(0.0, 0.0, 17.0, false);
        let sk_bore_id = doc.push_feature(
            "Skizze4 (Zentralbohrung Ø34)",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_bore,
            },
        );

        doc.push_feature(
            "Schnitt2 (Durchgangsbohrung)",
            FeatureKind::ExtrudeCut {
                sketch_id: sk_bore_id,
                depth_mm: 60.0,
                through_all: true,
                symmetric: false,
                reverse: false,
            },
        );

        // 5. 6x M10 Mounting Bolt Circle (Ø88 mm pitch circle, Ø10.5 mm clearance holes)
        let lochkreis_id = doc.push_feature(
            "Lochkreis1 (6× M10, TK Ø88)",
            FeatureKind::CircularHolePattern {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                bolt_circle_dia_mm: 88.0,
                hole_dia_mm: 10.5,
                count: 6,
                start_angle_deg: 0.0,
                depth_mm: 24.0,
                through_all: true,
            },
        );

        // 6. Machined Edge Fillet (1.0 mm)
        let fillet_id = doc.push_feature(
            "Verrundung1 (R1,0 mm)",
            FeatureKind::Fillet {
                edge_ids: Vec::new(),
                edge_signatures: Vec::new(),
                radius_mm: 1.0,
                radius_end_mm: None,
            },
        );

        // Live parametric bindings so editing any global flange parameter updates the 3D solid.
        doc.bind_parameter(
            sk_base_id,
            format!("circle_radius:{base_circle_id}"),
            "Flansch_D * 0.5",
        );
        doc.bind_parameter(ext_base_id, "depth_mm", "Flansch_H");
        doc.bind_parameter(sk_hub_id, "offset_mm", "Flansch_H");
        doc.bind_parameter(ext_hub_id, "depth_mm", "Nabe_H");
        doc.bind_parameter(sk_key_id, "offset_mm", "Flansch_H + Nabe_H - 10");
        doc.bind_parameter(lochkreis_id, "bolt_circle_dia_mm", "Lochkreis_D");
        doc.bind_parameter(fillet_id, "radius_mm", "Verrundung_R");

        doc
    }
}
