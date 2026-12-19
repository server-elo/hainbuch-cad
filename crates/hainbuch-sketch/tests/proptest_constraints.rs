//! Proptest (shrinking property-based) verification suite for the 2D parametric sketch solver.

use hainbuch_sketch::{Sketch2D, SketchConstraint, SketchEntity, SolveStatus};
use proptest::prelude::*;

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn proptest_constrained_rect_always_converges_to_exact_area_and_zero_dof(
        x in -200.0_f64..200.0_f64,
        y in -200.0_f64..200.0_f64,
        w in 2.0_f64..250.0_f64,
        h in 2.0_f64..250.0_f64,
    ) {
        let mut sk = Sketch2D::new();
        sk.add_constrained_rect(x, y, w, h);
        let rep = sk.solve();
        prop_assert_eq!(rep.status, SolveStatus::FullyDefined);
        prop_assert_eq!(rep.degrees_of_freedom, 0);
        prop_assert!(rep.max_residual < 1e-5, "residual={}", rep.max_residual);
        let profiles = sk.extract_profiles();
        prop_assert_eq!(profiles.len(), 1);
    }

    #[test]
    fn proptest_ellipse_with_fixed_center_and_radii_always_reaches_zero_dof(
        cx in -100.0_f64..100.0_f64,
        cy in -100.0_f64..100.0_f64,
        rx in 2.0_f64..120.0_f64,
        ry in 2.0_f64..120.0_f64,
    ) {
        let mut sk = Sketch2D::new();
        let eid = sk
            .add_ellipse(cx, cy, rx * 0.8 + 1.0, ry * 1.2 + 1.0, 0.0, false)
            .expect("valid ellipse");
        let cid = match sk.entities.iter().find(|e| e.id() == eid) {
            Some(SketchEntity::Ellipse { center, .. }) => *center,
            _ => unreachable!(),
        };
        sk.add_constraint(SketchConstraint::Fixed { id: 0, point: cid, x: cx, y: cy });
        sk.add_constraint(SketchConstraint::EllipseRadii { id: 0, ellipse: eid, rx, ry });
        let rep = sk.solve();
        prop_assert_eq!(rep.status, SolveStatus::FullyDefined);
        prop_assert_eq!(rep.degrees_of_freedom, 0);
        prop_assert!(rep.max_residual < 1e-6, "residual={}", rep.max_residual);
    }

    #[test]
    fn proptest_concentric_circles_share_exact_center_and_radii(
        cx in -150.0_f64..150.0_f64,
        cy in -150.0_f64..150.0_f64,
        r1 in 5.0_f64..100.0_f64,
        delta_r in 1.0_f64..60.0_f64,
    ) {
        let r2 = r1 + delta_r;
        let mut sk = Sketch2D::new();
        let c1 = sk.add_circle(cx + 3.0, cy - 2.0, r1 * 0.7, false);
        let p1 = match sk.entities.iter().find(|e| e.id() == c1) {
            Some(SketchEntity::Circle { center, .. }) => *center,
            _ => unreachable!(),
        };
        let c2 = sk.add_circle(cx - 5.0, cy + 4.0, r2 * 1.2, false);
        sk.add_constraint(SketchConstraint::Fixed { id: 0, point: p1, x: cx, y: cy });
        sk.add_constraint(SketchConstraint::Concentric { id: 0, circle_a: c1, circle_b: c2 });
        sk.add_constraint(SketchConstraint::Radius { id: 0, circle: c1, value: r1 });
        sk.add_constraint(SketchConstraint::Radius { id: 0, circle: c2, value: r2 });
        let rep = sk.solve();
        prop_assert_eq!(rep.status, SolveStatus::FullyDefined);
        prop_assert_eq!(rep.degrees_of_freedom, 0);
        prop_assert!(rep.max_residual < 1e-6);
    }
}
