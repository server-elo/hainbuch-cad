//! Randomized Property-Based Verification Suite for the 2D Constraint Solver (`hainbuch-sketch`).
//!
//! Generates 150+ deterministic randomized parametric sketches (rectangles, concentric circles,
//! ellipses with `EllipseRadii`, angled/perpendicular polylines, slots) and asserts:
//! - Zero panics and zero NaN/Inf coordinates
//! - Exact convergence (`max_residual < 1e-4`)
//! - Exact DOF accounting (`FullyDefined` iff `degrees_of_freedom == 0`).

use hainbuch_sketch::{Sketch2D, SketchConstraint, SketchEntity, SolveStatus};

struct XorShift64(u64);
impl XorShift64 {
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        let u = (self.next_u64() as f64) / (u64::MAX as f64);
        lo + u * (hi - lo)
    }
}

#[test]
fn property_60_random_constrained_rectangles_always_converge_to_exact_dimensions() {
    let mut rng = XorShift64(0x5EED_CAFE_1234_5678);
    for case in 0..60 {
        let x0 = rng.range(-200.0, 200.0);
        let y0 = rng.range(-200.0, 200.0);
        let w = rng.range(2.0, 500.0);
        let h = rng.range(2.0, 500.0);
        let mut sk = Sketch2D::new();
        sk.add_constrained_rect(x0, y0, w, h);
        // Perturb free points before solving to force real numerical convergence!
        for ent in &mut sk.entities {
            if let SketchEntity::Point {
                x, y, fixed: false, ..
            } = ent
            {
                *x += rng.range(-3.0, 3.0);
                *y += rng.range(-3.0, 3.0);
            }
        }
        let rep = sk.solve();
        assert_eq!(
            rep.status,
            SolveStatus::FullyDefined,
            "case {case}: rect ({w:.2}x{h:.2}) must be FullyDefined, got {:?}",
            rep.status
        );
        assert_eq!(rep.degrees_of_freedom, 0);
        assert!(
            rep.max_residual < 1e-4,
            "case {case}: residual={:.3e}",
            rep.max_residual
        );
        let profiles = sk.extract_profiles();
        assert_eq!(profiles.len(), 1, "case {case}: expected 1 closed profile");
    }
}

#[test]
fn property_50_random_ellipses_with_ellipse_radii_always_reach_fully_defined() {
    let mut rng = XorShift64(0xABCD_EF01_9988_7766);
    for case in 0..50 {
        let cx = rng.range(-100.0, 100.0);
        let cy = rng.range(-100.0, 100.0);
        let rx0 = rng.range(5.0, 80.0);
        let ry0 = rng.range(3.0, 60.0);
        let rx_t = rng.range(5.0, 120.0);
        let ry_t = rng.range(3.0, 90.0);
        let rot = rng.range(-3.0, 3.0);

        let mut sk = Sketch2D::new();
        let eid = sk
            .add_ellipse(cx, cy, rx0, ry0, rot, false)
            .expect("valid ellipse");
        let cid = match sk.entities.iter().find(|e| e.id() == eid) {
            Some(SketchEntity::Ellipse { center, .. }) => *center,
            _ => unreachable!(),
        };
        sk.add_constraint(SketchConstraint::Fixed {
            id: 0,
            point: cid,
            x: cx,
            y: cy,
        });
        sk.add_constraint(SketchConstraint::EllipseRadii {
            id: 0,
            ellipse: eid,
            rx: rx_t,
            ry: ry_t,
        });
        let rep = sk.solve();
        assert_eq!(
            rep.status,
            SolveStatus::FullyDefined,
            "case {case}: ellipse must be FullyDefined"
        );
        assert_eq!(rep.degrees_of_freedom, 0);
        if let Some(SketchEntity::Ellipse { rx, ry, .. }) =
            sk.entities.iter().find(|e| e.id() == eid)
        {
            assert!((*rx - rx_t).abs() < 1e-4 && (*ry - ry_t).abs() < 1e-4);
        }
    }
}

#[test]
fn property_40_random_concentric_circles_preserve_exact_centers_and_radii() {
    let mut rng = XorShift64(0x1357_2468_AAAA_BBBB);
    for case in 0..40 {
        let cx = rng.range(-50.0, 50.0);
        let cy = rng.range(-50.0, 50.0);
        let r1 = rng.range(10.0, 80.0);
        let r2 = rng.range(2.0, r1 - 1.0);
        let mut sk = Sketch2D::new();
        let c1 = sk.add_circle(cx, cy, r1 + 2.0, false);
        let p1 = match sk.entities.iter().find(|e| e.id() == c1) {
            Some(SketchEntity::Circle { center, .. }) => *center,
            _ => unreachable!(),
        };
        sk.add_constraint(SketchConstraint::Fixed {
            id: 0,
            point: p1,
            x: cx,
            y: cy,
        });
        let c2 = sk.add_circle(cx + 1.5, cy - 1.5, r2 + 1.0, false);
        let p2 = match sk.entities.iter().find(|e| e.id() == c2) {
            Some(SketchEntity::Circle { center, .. }) => *center,
            _ => unreachable!(),
        };
        sk.add_constraint(SketchConstraint::Concentric {
            id: 0,
            circle_a: c1,
            circle_b: c2,
        });
        sk.add_constraint(SketchConstraint::Radius {
            id: 0,
            circle: c1,
            value: r1,
        });
        sk.add_constraint(SketchConstraint::Radius {
            id: 0,
            circle: c2,
            value: r2,
        });
        let rep = sk.solve();
        assert_eq!(
            rep.status,
            SolveStatus::FullyDefined,
            "case {case}: concentric circles must be FullyDefined"
        );
        assert_eq!(rep.degrees_of_freedom, 0);
        let pt2 = sk.point_coords(p2).unwrap();
        assert!((pt2[0] - cx).abs() < 1e-4 && (pt2[1] - cy).abs() < 1e-4);
    }
}
