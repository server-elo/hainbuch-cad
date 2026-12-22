use super::*;

#[test]
fn constrained_rectangle_solves_and_extracts_loop() {
    let mut sk = Sketch2D::new();
    sk.add_constrained_rect(0.0, 0.0, 80.0, 50.0);
    if let SketchEntity::Point { x, y, .. } = &mut sk.entities[2] {
        *x = 92.0;
        *y = 41.0;
    }
    let report = sk.solve();
    assert_eq!(report.status, SolveStatus::FullyDefined);
    assert!(report.max_residual < 1e-5, "res={}", report.max_residual);

    let profiles = sk.extract_profiles();
    assert_eq!(profiles.len(), 1);
    match &profiles[0] {
        ClosedProfile2D::Polygon { points, .. } => {
            assert_eq!(points.len(), 4);
            assert!((points[2][0] - 80.0).abs() < 1e-4);
            assert!((points[2][1] - 50.0).abs() < 1e-4);
        }
        _ => panic!("expected polygon"),
    }
}

#[test]
fn concentric_equal_radius_and_slot_extraction() {
    let mut sk = Sketch2D::new();
    let c1 = sk.add_circle(10.0, 15.0, 20.0, false);
    let c2 = sk.add_circle(45.0, -8.0, 12.0, false);
    // Fix c1 center and radius, make c2 concentric and equal radius
    if let SketchEntity::Point { fixed, .. } = &mut sk.entities[0] {
        *fixed = true;
    }
    sk.add_constraint(SketchConstraint::Radius {
        id: 0,
        circle: c1,
        value: 25.0,
    });
    sk.add_constraint(SketchConstraint::Concentric {
        id: 0,
        circle_a: c1,
        circle_b: c2,
    });
    sk.add_constraint(SketchConstraint::EqualRadius {
        id: 0,
        circle_a: c1,
        circle_b: c2,
    });
    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::FullyDefined);
    assert!(rep.max_residual < 1e-5);

    sk.add_slot(-20.0, 0.0, 20.0, 0.0, 12.0, false);
    let profs = sk.extract_profiles();
    assert_eq!(profs.len(), 3);
    assert!(matches!(profs[2], ClosedProfile2D::WireLoop { .. }));
}

#[test]
fn offset_mirror_and_trim_ops() {
    let mut sk = Sketch2D::new();
    let c = sk.add_circle(30.0, 0.0, 10.0, false);
    assert_eq!(sk.offset_all(5.0), 1);
    assert_eq!(sk.mirror_all(true), 2);
    assert!(sk.trim_entity(c));
    assert_eq!(sk.extract_profiles().len(), 3);
}

#[test]
fn rank_based_dof_counts_correctly() {
    let mut sk = Sketch2D::new();
    let p1 = sk.add_point(0.0, 0.0, false);
    let p2 = sk.add_point(30.0, 12.0, false);
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: p1,
        b: p2,
    });
    let rep = sk.solve();
    assert_eq!(rep.num_variables, 4);
    assert_eq!(rep.rank, 1);
    assert_eq!(rep.degrees_of_freedom, 3);
    assert_eq!(rep.status, SolveStatus::UnderDefined);
}

#[test]
fn redundant_but_consistent_is_overdefined() {
    let mut sk = Sketch2D::new();
    let p1 = sk.add_point(0.0, 0.0, true);
    let p2 = sk.add_point(10.0, 5.0, false);
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: p1,
        b: p2,
        value: 50.0,
    });
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: p1,
        b: p2,
    });
    sk.add_constraint(SketchConstraint::VerticalDistance {
        id: 0,
        a: p1,
        b: p2,
        value: 0.0,
    });
    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::OverDefined);
    assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);
    assert!(rep.redundant_equations >= 1);
    assert_eq!(rep.degrees_of_freedom, 0);
}

#[test]
fn conflicting_dimensions_are_inconsistent() {
    let mut sk = Sketch2D::new();
    let p1 = sk.add_point(0.0, 0.0, true);
    let p2 = sk.add_point(20.0, 5.0, false);
    sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: p1,
        b: p2,
        value: 50.0,
    });
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: p1,
        b: p2,
        value: 80.0,
    });
    sk.add_constraint(SketchConstraint::VerticalDistance {
        id: 0,
        a: p1,
        b: p2,
        value: 0.0,
    });
    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::Inconsistent);
    assert!(!rep.conflicting_constraints.is_empty());
    let coords = sk.point_coords(p2).unwrap();
    assert!(coords[0].is_finite() && coords[1].is_finite());
}

#[test]
fn ad_jacobian_matches_central_differences() {
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(23.5, 4.2, false);
    let p2 = sk.add_point(41.0, 29.0, false);
    let p3 = sk.add_point(12.3, 33.7, false);
    let p4 = sk.add_point(-18.0, 14.5, false);
    let p5 = sk.add_point(-5.0, -21.0, false);

    let l1 = sk.add_line(p0, p1, false);
    let l2 = sk.add_line(p2, p3, false);
    let l3 = sk.add_line(p4, p5, false);
    let c1 = sk.add_circle(9.5, -6.5, 11.2, false);
    let c2 = sk.add_circle(12.1, -8.3, 7.4, false);
    let _arc = sk.add_arc(p1, p2, p3, true, false);

    sk.add_constraint(SketchConstraint::Fixed {
        id: 0,
        point: p1,
        x: 20.0,
        y: 0.0,
    });
    sk.add_constraint(SketchConstraint::Coincident {
        id: 0,
        a: p1,
        b: p2,
    });
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: p1,
        b: p2,
    });
    sk.add_constraint(SketchConstraint::Vertical {
        id: 0,
        a: p2,
        b: p3,
    });
    sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: p1,
        b: p3,
        value: 35.0,
    });
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: p1,
        b: p4,
        value: -40.0,
    });
    sk.add_constraint(SketchConstraint::VerticalDistance {
        id: 0,
        a: p2,
        b: p5,
        value: -45.0,
    });
    sk.add_constraint(SketchConstraint::Radius {
        id: 0,
        circle: c1,
        value: 15.0,
    });
    sk.add_constraint(SketchConstraint::Parallel {
        id: 0,
        line_a: l1,
        line_b: l2,
    });
    sk.add_constraint(SketchConstraint::Perpendicular {
        id: 0,
        line_a: l1,
        line_b: l3,
    });
    sk.add_constraint(SketchConstraint::EqualLength {
        id: 0,
        line_a: l1,
        line_b: l2,
    });
    sk.add_constraint(SketchConstraint::EqualRadius {
        id: 0,
        circle_a: c1,
        circle_b: c2,
    });
    sk.add_constraint(SketchConstraint::Concentric {
        id: 0,
        circle_a: c1,
        circle_b: c2,
    });
    sk.add_constraint(SketchConstraint::TangentLineCircle {
        id: 0,
        line: l2,
        circle: c1,
    });
    sk.add_constraint(SketchConstraint::Symmetric {
        id: 0,
        a: p2,
        b: p4,
        axis_line: l3,
    });
    sk.add_constraint(SketchConstraint::Angle {
        id: 0,
        line_a: l1,
        line_b: l3,
        angle_deg: 37.0,
    });

    let sys = sk.build_system();
    let x = &sys.x0;
    let (r0, _) = sys.residuals(x);
    let m = r0.len();
    let n = x.len();
    let rows = sys.jacobian_sparse(x);
    assert_eq!(rows.len(), m);

    let mut ad_dense = vec![0.0_f64; m * n];
    for (i, row) in rows.iter().enumerate() {
        for &(c, v) in row {
            ad_dense[i * n + c] = v;
        }
    }
    let num_dense = compute_jacobian(x, m, &|v| sys.residuals(v));
    for i in 0..m {
        for j in 0..n {
            let diff = (ad_dense[i * n + j] - num_dense[i * n + j]).abs();
            let tol = 1e-4 * x[j].abs().max(1.0);
            assert!(
                diff < tol,
                "J[{i},{j}] mismatch: ad={} num={} diff={diff} tol={tol}",
                ad_dense[i * n + j],
                num_dense[i * n + j]
            );
        }
    }
}

#[test]
fn large_sketch_solves_fast() {
    let mut sk = Sketch2D::new();
    for k in 0..40 {
        let ox = (k as f64) * 100.0;
        sk.add_constrained_rect(ox, 0.0, 50.0, 30.0);
    }
    let mut free_idx = 0usize;
    for ent in &mut sk.entities {
        if let SketchEntity::Point {
            x, y, fixed: false, ..
        } = ent
        {
            if free_idx.is_multiple_of(3) {
                *x += 3.0;
                *y += 3.0;
            }
            free_idx += 1;
        }
    }
    let t0 = std::time::Instant::now();
    let rep = sk.solve();
    let elapsed = t0.elapsed();
    eprintln!(
        "large_sketch_solves_fast (40 rects, n={}, m={}): {:?} ({} iters)",
        rep.num_variables, rep.num_equations, elapsed, rep.iterations
    );
    assert!(elapsed.as_secs_f64() < 2.0, "took {:?}", elapsed);
    assert_eq!(rep.status, SolveStatus::FullyDefined);
    assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);
}

#[test]
fn redundant_constraints_are_localized() {
    let mut sk = Sketch2D::new();
    let p1 = sk.add_point(0.0, 0.0, true);
    let p2 = sk.add_point(10.0, 5.0, false);
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: p1,
        b: p2,
        value: 50.0,
    });
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: p1,
        b: p2,
    });
    let red_id = sk.add_constraint(SketchConstraint::VerticalDistance {
        id: 0,
        a: p1,
        b: p2,
        value: 0.0,
    });
    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::OverDefined);
    assert!(
        rep.redundant_constraints.contains(&red_id),
        "expected #{red_id} in {:?}",
        rep.redundant_constraints
    );
}

#[test]
fn infer_relations_adds_hv_and_coincident() {
    let mut sk = Sketch2D::new();
    // Near-rectangle with 0.5 deg tilt on top edge + two close points (0.3 mm)
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(40.0, 0.35, false); // ~0.5 deg from horizontal
    let p2 = sk.add_point(40.1, 25.0, false);
    let p3 = sk.add_point(0.0, 25.0, false);
    sk.add_line(p0, p1, false);
    sk.add_line(p1, p2, false);
    sk.add_line(p2, p3, false);
    sk.add_line(p3, p0, false);

    let pa = sk.add_point(80.0, 10.0, false);
    let pb = sk.add_point(80.3, 10.0, false);

    let added = sk.infer_relations(1.0, 3.0);
    assert!(added >= 5, "expected >=5 inferred relations, got {added}");
    let ca = sk.point_coords(pa).unwrap();
    let cb = sk.point_coords(pb).unwrap();
    let dist = ((cb[0] - ca[0]).powi(2) + (cb[1] - ca[1]).powi(2)).sqrt();
    assert!(dist < 1e-6, "coincident points did not merge: dist={dist}");
}

#[test]
fn infer_relations_skips_existing() {
    let mut sk = Sketch2D::new();
    sk.add_constrained_rect(0.0, 0.0, 80.0, 50.0);
    assert_eq!(sk.infer_relations(1.0, 3.0), 0);
}

#[test]
fn sketch_fillet_chamfer_polygon_and_patterns_work() {
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(40.0, 0.0, false);
    let p2 = sk.add_point(40.0, 30.0, false);
    let p3 = sk.add_point(0.0, 30.0, false);
    let l0 = sk.add_line(p0, p1, false);
    let l1 = sk.add_line(p1, p2, false);
    let l2 = sk.add_line(p2, p3, false);
    let l3 = sk.add_line(p3, p0, false);

    // Fillet corner at (40,0) with R=5
    let arc_id = sk.fillet_corner(l0, l1, 5.0).expect("fillet arc");
    assert!(sk.entities.iter().any(|e| e.id() == arc_id));

    // Chamfer corner at (0,30) with d=4
    let ch_id = sk.chamfer_corner(l2, l3, 4.0).expect("chamfer line");
    assert!(sk.entities.iter().any(|e| e.id() == ch_id));

    // Toggle construction excludes entity from solid profile
    let mut sk_c = Sketch2D::new();
    let c1 = sk_c.add_circle(0.0, 0.0, 20.0, false);
    assert_eq!(sk_c.extract_profiles().len(), 1);
    assert_eq!(sk_c.toggle_construction(c1), Some(true));
    assert_eq!(sk_c.extract_profiles().len(), 0);

    // Regular hexagon + circular pattern of circles
    let mut sk_p = Sketch2D::new();
    let hex = sk_p.add_polygon(0.0, 0.0, 25.0, 6, false);
    assert_eq!(hex.len(), 6);
    assert_eq!(sk_p.extract_profiles().len(), 1);

    let mut sk_pat = Sketch2D::new();
    sk_pat.add_circle(30.0, 0.0, 4.0, false);
    assert_eq!(sk_pat.circular_pattern_all(0.0, 0.0, 6, 360.0), 5);
    assert_eq!(sk_pat.extract_profiles().len(), 6);

    let mut sk_lin = Sketch2D::new();
    sk_lin.add_circle(0.0, 0.0, 3.0, false);
    assert_eq!(sk_lin.linear_pattern_all(3, 15.0, 2, 15.0), 5);
    assert_eq!(sk_lin.extract_profiles().len(), 6);
}

#[test]
fn interactive_trim_split_extend_arc3pt_and_drag_work() {
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, false);
    let p1 = sk.add_point(40.0, 0.0, false);
    let l_horiz = sk.add_line(p0, p1, false);
    let p2 = sk.add_point(20.0, -10.0, false);
    let p3 = sk.add_point(20.0, 10.0, false);
    let _l_cut = sk.add_line(p2, p3, false);

    // Trim right half of l_horiz at (30, 0): leaves [0..20] intact
    assert!(sk.trim_segment_at(l_horiz, 30.0, 0.0));
    let remaining_horiz: Vec<_> = sk
        .entities
        .iter()
        .filter_map(|e| match *e {
            SketchEntity::Line { id, start, end, .. } => {
                let a = sk.point_coords(start)?;
                let b = sk.point_coords(end)?;
                if (a[1]).abs() < 1e-4 && (b[1]).abs() < 1e-4 {
                    Some((id, a, b))
                } else {
                    None
                }
            }
            _ => None,
        })
        .collect();
    assert_eq!(remaining_horiz.len(), 1);
    assert!((remaining_horiz[0].2[0] - 20.0).abs() < 1e-3);

    // Split remaining line at midpoint (10, 0)
    let (mid_pt, _l1, l2) = sk
        .split_line_at(remaining_horiz[0].0, 10.0, 0.0)
        .expect("split");
    assert!((sk.point_coords(mid_pt).unwrap()[0] - 10.0).abs() < 1e-3);

    // Add vertical boundary at x=50 and extend l2 toward it
    let pb0 = sk.add_point(50.0, -20.0, true);
    let pb1 = sk.add_point(50.0, 20.0, true);
    sk.add_line(pb0, pb1, false);
    // Move l2's right endpoint back to x=15 so extending past x=20 hits x=20 first
    assert!(sk.extend_line_to_nearest(l2, 20.0, 0.0));
    let (_, end2) = sk.line_endpoints(l2).unwrap();
    assert!((sk.point_coords(end2).unwrap()[0] - 50.0).abs() < 1e-3);

    // 3-point arc through (0,10) -> (10,20) -> (20,10) has center (10,10), R=10
    let arc_id = sk
        .add_arc_3pt(0.0, 10.0, 10.0, 20.0, 20.0, 10.0, false)
        .expect("arc3pt");
    let arc_center = sk
        .entities
        .iter()
        .find_map(|e| match *e {
            SketchEntity::Arc { id, center, .. } if id == arc_id => sk.point_coords(center),
            _ => None,
        })
        .unwrap();
    assert!((arc_center[0] - 10.0).abs() < 1e-6 && (arc_center[1] - 10.0).abs() < 1e-6);

    // Centerline is construction geometry
    let cl = sk.add_centerline(0.0, 0.0, 0.0, 50.0);
    assert!(sk
        .entities
        .iter()
        .find(|e| e.id() == cl)
        .unwrap()
        .is_construction());
}

#[test]
fn sketch_validate_inputs_rejects_nan_inf_negative_and_stale_ids() {
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, f64::NAN, false);
    assert!(
        !sk.validate_inputs().is_empty(),
        "NaN circle radius must fail validation"
    );

    let mut sk2 = Sketch2D::new();
    sk2.add_rectangle(f64::INFINITY, 0.0, 10.0, 10.0, false);
    assert!(
        !sk2.validate_inputs().is_empty(),
        "Inf rectangle center must fail validation"
    );

    let mut sk3 = Sketch2D::new();
    sk3.add_line(99, 100, false);
    assert!(
        !sk3.validate_inputs().is_empty(),
        "Stale point IDs in line must fail validation"
    );

    let mut sk4 = Sketch2D::new();
    sk4.add_circle(0.0, 0.0, 20.0, false);
    assert!(
        sk4.validate_inputs().is_empty(),
        "Valid sketch must pass validation"
    );
}

#[test]
fn angle_0_90_180_deg_converge_without_singularity() {
    let cases: &[(f64, [f64; 2], [f64; 2])] = &[
        // (target_deg, initial_p3, expected_p3)
        (0.0, [15.0, 10.0], [20.0, 0.0]),
        (0.0, [19.9, 0.25], [20.0, 0.0]),
        (90.0, [15.0, 10.0], [0.0, 20.0]),
        (180.0, [-15.0, 10.0], [-20.0, 0.0]),
        (180.0, [-19.9, 0.25], [-20.0, 0.0]),
        (180.0, [10.0, 15.0], [-20.0, 0.0]),
    ];

    for &(target_deg, init_p3, expected_p3) in cases {
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(20.0, 0.0, true);
        let p3 = sk.add_point(init_p3[0], init_p3[1], false);
        let la = sk.add_line(p0, p1, false);
        let lb = sk.add_line(p0, p3, false);

        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p0,
            b: p3,
            value: 20.0,
        });
        sk.add_constraint(SketchConstraint::Angle {
            id: 0,
            line_a: la,
            line_b: lb,
            angle_deg: target_deg,
        });

        let rep = sk.solve();
        assert_eq!(
            rep.status,
            SolveStatus::FullyDefined,
            "angle={target_deg}, init={init_p3:?}, rep={rep:?}"
        );
        assert!(
            rep.iterations < 15,
            "angle={target_deg}, init={init_p3:?} took {} iters (expected < 15)",
            rep.iterations
        );
        assert!(
            rep.max_residual < 1e-6,
            "angle={target_deg} residual={}",
            rep.max_residual
        );
        let got = sk.point_coords(p3).unwrap();
        assert!(
            (got[0] - expected_p3[0]).abs() < 1e-4 && (got[1] - expected_p3[1]).abs() < 1e-4,
            "angle={target_deg}, init={init_p3:?}: got={got:?}, expected={expected_p3:?}"
        );
    }
}

#[test]
fn arc_preserves_equal_start_end_radius_during_solve() {
    let mut sk = Sketch2D::new();
    // Center fixed at origin; start initially at R=20, end perturbed off-radius to (0, 31)
    let pc = sk.add_point(0.0, 0.0, true);
    let ps = sk.add_point(20.0, 2.0, false);
    let pe = sk.add_point(2.0, 31.0, false);
    let _arc = sk.add_arc(pc, ps, pe, true, false);

    // Constrain start to (25, 0) and end to be vertically aligned with center (x = 0)
    // Implicit ArcEqualRadius must automatically pull end to (0, 25) so |ps-pc| == |pe-pc|!
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: pc,
        b: ps,
    });
    sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: pc,
        b: ps,
        value: 25.0,
    });
    sk.add_constraint(SketchConstraint::Vertical {
        id: 0,
        a: pc,
        b: pe,
    });

    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::FullyDefined);
    assert_eq!(rep.degrees_of_freedom, 0);
    assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);

    let c = sk.point_coords(pc).unwrap();
    let s = sk.point_coords(ps).unwrap();
    let e = sk.point_coords(pe).unwrap();
    let rs = (s[0] - c[0]).hypot(s[1] - c[1]);
    let re = (e[0] - c[0]).hypot(e[1] - c[1]);
    assert!((rs - 25.0).abs() < 1e-5, "rs={rs}");
    assert!((re - 25.0).abs() < 1e-5, "re={re}");
    assert!(
        (rs - re).abs() < 1e-7,
        "arc radius drifted: rs={rs} re={re}"
    );
}

#[test]
fn extract_profiles_closes_loop_joined_by_coincident_constraints() {
    // 1) Four separate line segments (8 distinct point IDs) joined by Coincident constraints
    let mut sk = Sketch2D::new();
    let a0 = sk.add_point(0.0, 0.0, true);
    let a1 = sk.add_point(50.0, 1.0, false);
    let b0 = sk.add_point(52.0, -1.0, false);
    let b1 = sk.add_point(51.0, 30.0, false);
    let c0 = sk.add_point(49.0, 32.0, false);
    let c1 = sk.add_point(-1.0, 29.0, false);
    let d0 = sk.add_point(1.0, 31.0, false);
    let d1 = sk.add_point(2.0, -2.0, false);

    sk.add_line(a0, a1, false);
    sk.add_line(b0, b1, false);
    sk.add_line(c1, c0, false); // deliberately reversed segment direction
    sk.add_line(d0, d1, false);

    sk.add_constraint(SketchConstraint::Coincident {
        id: 0,
        a: a1,
        b: b0,
    });
    sk.add_constraint(SketchConstraint::Coincident {
        id: 0,
        a: b1,
        b: c0,
    });
    sk.add_constraint(SketchConstraint::Coincident {
        id: 0,
        a: c1,
        b: d0,
    });
    sk.add_constraint(SketchConstraint::Coincident {
        id: 0,
        a: d1,
        b: a0,
    });
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: a0,
        b: a1,
    });
    sk.add_constraint(SketchConstraint::Vertical {
        id: 0,
        a: b0,
        b: b1,
    });
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: c1,
        b: c0,
    });
    sk.add_constraint(SketchConstraint::Vertical {
        id: 0,
        a: d0,
        b: d1,
    });
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: a0,
        b: a1,
        value: 50.0,
    });
    sk.add_constraint(SketchConstraint::VerticalDistance {
        id: 0,
        a: a0,
        b: d0,
        value: 30.0,
    });

    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::FullyDefined);
    assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);

    let profiles = sk.extract_profiles();
    assert_eq!(
        profiles.len(),
        1,
        "coincident-joined loop must extract 1 profile"
    );
    match &profiles[0] {
        ClosedProfile2D::Polygon { points, .. } => {
            assert_eq!(points.len(), 4);
        }
        other => panic!("expected Polygon, got {other:?}"),
    }

    // 2) Geometric coincidence tolerance (<= 1e-3 mm) without explicit Coincident constraints
    let mut sk_geo = Sketch2D::new();
    let p0 = sk_geo.add_point(0.0, 0.0, false);
    let p1 = sk_geo.add_point(40.0, 0.0, false);
    let p2 = sk_geo.add_point(40.0005, 0.0, false);
    let p3 = sk_geo.add_point(40.0, 20.0, false);
    let p4 = sk_geo.add_point(40.0, 20.0004, false);
    let p5 = sk_geo.add_point(0.0, 20.0, false);
    let p6 = sk_geo.add_point(-0.0004, 20.0, false);
    let p7 = sk_geo.add_point(0.0, -0.0005, false);
    sk_geo.add_line(p0, p1, false);
    sk_geo.add_line(p2, p3, false);
    sk_geo.add_line(p4, p5, false);
    sk_geo.add_line(p6, p7, false);
    let geo_profiles = sk_geo.extract_profiles();
    assert_eq!(
        geo_profiles.len(),
        1,
        "geometrically coincident loop must close"
    );

    // 3) Mixed Line + Arc loop joined by Coincident constraints -> watertight WireLoop
    let mut sk_arc = Sketch2D::new();
    let pc = sk_arc.add_point(0.0, 0.0, true);
    let l_start = sk_arc.add_point(-10.0, 0.0, true);
    let l_end = sk_arc.add_point(10.0, 0.0, true);
    let a_start = sk_arc.add_point(10.0, 0.0, false);
    let a_end = sk_arc.add_point(-10.0, 0.0, false);
    sk_arc.add_line(l_start, l_end, false);
    sk_arc.add_arc(pc, a_start, a_end, true, false);
    sk_arc.add_constraint(SketchConstraint::Coincident {
        id: 0,
        a: l_end,
        b: a_start,
    });
    sk_arc.add_constraint(SketchConstraint::Coincident {
        id: 0,
        a: a_end,
        b: l_start,
    });
    let arc_profiles = sk_arc.extract_profiles();
    assert_eq!(arc_profiles.len(), 1);
    match &arc_profiles[0] {
        ClosedProfile2D::WireLoop { segments, .. } => {
            assert_eq!(segments.len(), 2);
            let (s0_end, s1_start) = match (&segments[0], &segments[1]) {
                (WireSegment2D::Line { end, .. }, WireSegment2D::Arc3Pt { start, .. }) => {
                    (*end, *start)
                }
                _ => panic!("expected Line + Arc3Pt"),
            };
            assert_eq!(s0_end, s1_start, "wire segments must share exact endpoints");
        }
        other => panic!("expected WireLoop, got {other:?}"),
    }
}

#[test]
fn connected_components_large_sketch_solves_fast() {
    let mut sk = Sketch2D::new();
    // 100 independent constrained rectangles => n = 600 variables, m = 600 equations
    for k in 0..100 {
        let ox = (k as f64) * 100.0;
        sk.add_constrained_rect(ox, 0.0, 50.0, 30.0);
    }
    for ent in &mut sk.entities {
        if let SketchEntity::Point {
            x, y, fixed: false, ..
        } = ent
        {
            *x += 4.5;
            *y -= 3.25;
        }
    }
    let t0 = std::time::Instant::now();
    let rep = sk.solve();
    let elapsed = t0.elapsed();
    assert_eq!(rep.num_variables, 600);
    assert_eq!(rep.num_equations, 600);
    assert_eq!(rep.rank, 600);
    assert_eq!(rep.degrees_of_freedom, 0);
    assert_eq!(rep.status, SolveStatus::FullyDefined);
    assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);
    assert!(
        elapsed.as_secs_f64() < 0.5,
        "connected components solver took {:?} (expected < 0.5s)",
        elapsed
    );
}

#[test]
fn tangent_line_circle_smooth_convergence() {
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 12.0, false);
    let p1 = sk.add_point(40.0, 12.0, false);
    let line = sk.add_line(p0, p1, false);
    let c = sk.add_circle(20.0, 0.0, 20.0, false);

    // Fix circle center and radius; constrain line horizontal with fixed x endpoints
    let center_id = match sk.entities.iter().find(|e| e.id() == c).unwrap() {
        SketchEntity::Circle { center, .. } => *center,
        _ => unreachable!(),
    };
    sk.set_point_fixed(center_id, true);
    sk.add_constraint(SketchConstraint::Radius {
        id: 0,
        circle: c,
        value: 20.0,
    });
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: p0,
        b: p1,
    });
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: center_id,
        b: p0,
        value: -20.0,
    });
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: center_id,
        b: p1,
        value: 20.0,
    });
    sk.add_constraint(SketchConstraint::TangentLineCircle {
        id: 0,
        line,
        circle: c,
    });

    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::FullyDefined);
    assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);
    let y_line = sk.point_coords(p0).unwrap()[1];
    assert!((y_line.abs() - 20.0).abs() < 1e-5, "y_line={y_line}");
}

#[test]
fn rectangle_and_slot_honest_status_and_validation() {
    let mut sk = Sketch2D::new();
    let r_id = sk.add_rectangle(0.0, 0.0, 60.0, 40.0, false);
    let s_id = sk.add_slot(-10.0, 0.0, 10.0, 0.0, 8.0, false);
    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::FullyDefined);
    assert_eq!(
        rep.entity_status.get(&r_id),
        Some(&SolveStatus::FullyDefined)
    );
    assert_eq!(
        rep.entity_status.get(&s_id),
        Some(&SolveStatus::FullyDefined)
    );

    // Corrupt rectangle width directly -> solve() must honestly report Inconsistent
    if let SketchEntity::Rectangle { width, .. } = &mut sk.entities[0] {
        *width = -5.0;
    }
    assert!(!sk.validate_inputs().is_empty());
    let rep_bad = sk.solve();
    assert_eq!(rep_bad.status, SolveStatus::Inconsistent);
    assert_eq!(
        rep_bad.entity_status.get(&r_id),
        Some(&SolveStatus::Inconsistent)
    );
    assert_eq!(
        rep_bad.entity_status.get(&s_id),
        Some(&SolveStatus::FullyDefined)
    );
    // Invalid rectangle must be excluded from profile extraction
    assert_eq!(sk.extract_profiles().len(), 1);
}

#[test]
fn parameter_dimension_hooks_update_and_validate() {
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(30.0, 0.0, false);
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: p0,
        b: p1,
    });
    let cid_len = sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: p0,
        b: p1,
        value: 30.0,
    });
    let c_id = sk.add_circle(0.0, 0.0, 10.0, false);
    let r_id = sk.add_rectangle(0.0, 0.0, 40.0, 20.0, false);

    assert!(sk.set_constraint_value(cid_len, 75.0));
    assert!(!sk.set_constraint_value(cid_len, f64::NAN));
    assert!(sk.set_circle_radius(c_id, 18.5));
    assert!(!sk.set_circle_radius(c_id, -2.0));
    assert!(sk.set_rectangle_dims(r_id, 90.0, 45.0));
    assert!(!sk.set_rectangle_dims(r_id, 0.0, 45.0));

    let mut map = HashMap::new();
    map.insert(format!("c:{cid_len}"), 120.0);
    map.insert(format!("circle:{c_id}.radius"), 22.0);
    map.insert(format!("rect:{r_id}.width"), 100.0);
    map.insert(format!("rect:{r_id}.height"), 55.0);
    assert_eq!(sk.apply_named_dimensions(&map), 4);

    let _ = sk.solve();
    assert!((sk.point_coords(p1).unwrap()[0] - 120.0).abs() < 1e-6);
    match sk.entities.iter().find(|e| e.id() == c_id).unwrap() {
        SketchEntity::Circle { radius, .. } => assert!((*radius - 22.0).abs() < 1e-9),
        _ => unreachable!(),
    }
    match sk.entities.iter().find(|e| e.id() == r_id).unwrap() {
        SketchEntity::Rectangle { width, height, .. } => {
            assert!((*width - 100.0).abs() < 1e-9);
            assert!((*height - 55.0).abs() < 1e-9);
        }
        _ => unreachable!(),
    }
}

#[test]
fn disjoint_components_isolate_status_and_conflicts() {
    let mut sk = Sketch2D::new();
    // Component 1: conflicting point p_bad
    let p_fix1 = sk.add_point(0.0, 0.0, true);
    let p_bad = sk.add_point(10.0, 0.0, false);
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: p_fix1,
        b: p_bad,
        value: 20.0,
    });
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: p_fix1,
        b: p_bad,
        value: 40.0,
    });
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: p_fix1,
        b: p_bad,
    });

    // Component 2: healthy constrained point p_good (perturbed)
    let p_fix2 = sk.add_point(100.0, 0.0, true);
    let p_good = sk.add_point(112.0, 9.0, false);
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: p_fix2,
        b: p_good,
        value: 35.0,
    });
    sk.add_constraint(SketchConstraint::VerticalDistance {
        id: 0,
        a: p_fix2,
        b: p_good,
        value: 15.0,
    });

    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::Inconsistent);
    assert_eq!(
        rep.entity_status.get(&p_bad),
        Some(&SolveStatus::Inconsistent)
    );
    assert_eq!(
        rep.entity_status.get(&p_good),
        Some(&SolveStatus::FullyDefined)
    );
    // Healthy component still solved to exact target despite sibling conflict!
    let good_xy = sk.point_coords(p_good).unwrap();
    assert!((good_xy[0] - 135.0).abs() < 1e-6);
    assert!((good_xy[1] - 15.0).abs() < 1e-6);
}

#[test]
fn nan_coordinates_and_constraints_never_report_fully_defined() {
    // 1) NaN point coordinate
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(f64::NAN, 10.0, false);
    sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: p0,
        b: p1,
        value: 20.0,
    });
    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::NotConverged);
    assert!(rep.max_residual > 1.0);

    // 2) NaN constraint value
    let mut sk2 = Sketch2D::new();
    let a = sk2.add_point(0.0, 0.0, true);
    let b = sk2.add_point(10.0, 0.0, false);
    sk2.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a,
        b,
        value: f64::NAN,
    });
    let rep2 = sk2.solve();
    assert_eq!(rep2.status, SolveStatus::NotConverged);
    assert!(!rep2.conflicting_constraints.is_empty());
}

#[test]
fn negative_radius_target_is_rejected_and_tangent_keeps_positive_radius() {
    // 1) Negative Radius constraint value must be rejected (never FullyDefined)
    let mut sk_neg = Sketch2D::new();
    let c = sk_neg.add_circle(0.0, 0.0, 10.0, false);
    if let SketchEntity::Point { fixed, .. } = &mut sk_neg.entities[0] {
        *fixed = true;
    }
    sk_neg.add_constraint(SketchConstraint::Radius {
        id: 0,
        circle: c,
        value: -15.0,
    });
    let rep_neg = sk_neg.solve();
    assert_ne!(rep_neg.status, SolveStatus::FullyDefined);
    assert!(rep_neg.max_residual >= 1.0);

    // 2) TangentLineCircle starting from small radius near line must solve to positive radius
    let mut sk_tan = Sketch2D::new();
    let p0 = sk_tan.add_point(0.0, 20.0, true);
    let p1 = sk_tan.add_point(40.0, 20.0, true);
    let line = sk_tan.add_line(p0, p1, false);
    let circ = sk_tan.add_circle(20.0, 0.0, 0.2, false);
    let center_id = match sk_tan.entities.iter().find(|e| e.id() == circ).unwrap() {
        SketchEntity::Circle { center, .. } => *center,
        _ => unreachable!(),
    };
    sk_tan.set_point_fixed(center_id, true);
    sk_tan.add_constraint(SketchConstraint::TangentLineCircle {
        id: 0,
        line,
        circle: circ,
    });
    let rep_tan = sk_tan.solve();
    assert_eq!(rep_tan.status, SolveStatus::FullyDefined);
    assert!(rep_tan.max_residual < 1e-6, "res={}", rep_tan.max_residual);
    let solved_r = match sk_tan.entities.iter().find(|e| e.id() == circ).unwrap() {
        SketchEntity::Circle { radius, .. } => *radius,
        _ => unreachable!(),
    };
    assert!((solved_r - 20.0).abs() < 1e-4, "solved_r={solved_r}");
}

#[test]
fn sketch_xpert_repairs_overdefined_sketch_to_fully_defined() {
    // 1) Single redundant constraint on a constrained point (Horizontal + VerticalDistance(0))
    let mut sk = Sketch2D::new();
    let p1 = sk.add_point(0.0, 0.0, true);
    let p2 = sk.add_point(10.0, 5.0, false);
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: p1,
        b: p2,
        value: 50.0,
    });
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: p1,
        b: p2,
    });
    let red_id = sk.add_constraint(SketchConstraint::VerticalDistance {
        id: 0,
        a: p1,
        b: p2,
        value: 0.0,
    });

    let before = sk.solve();
    assert_eq!(before.status, SolveStatus::OverDefined);

    let suggestions = sk.suggest_repairs(5);
    assert!(!suggestions.is_empty(), "expected repair suggestions");
    assert_eq!(suggestions[0].resulting_status, SolveStatus::FullyDefined);
    assert_eq!(suggestions[0].resulting_dof, 0);
    assert!(suggestions[0].resulting_max_residual < 1e-6);
    assert_eq!(suggestions[0].remove_constraint_ids.len(), 1);
    assert!(!suggestions[0].reason_de.is_empty());
    assert!(
        suggestions
            .iter()
            .any(|s| s.remove_constraint_ids == vec![red_id]),
        "expected redundant constraint #{red_id} in suggestions: {suggestions:?}"
    );

    let applied = sk.auto_repair().expect("auto_repair must succeed");
    assert_eq!(applied.resulting_status, SolveStatus::FullyDefined);
    assert_eq!(applied.resulting_dof, 0);
    assert!(applied.resulting_max_residual < 1e-6);

    let after = sk.solve();
    assert_eq!(after.status, SolveStatus::FullyDefined);
    assert_eq!(after.degrees_of_freedom, 0);
    assert!(after.max_residual < 1e-6);

    // Already FullyDefined -> suggest_repairs & auto_repair must be no-ops
    assert!(sk.suggest_repairs(5).is_empty());
    assert!(sk.auto_repair().is_none());

    // 2) Multi-redundancy sketch (2 extra redundant constraints on a constrained rectangle)
    let mut sk_multi = Sketch2D::new();
    let rect_lines = sk_multi.add_constrained_rect(0.0, 0.0, 60.0, 40.0);
    let (_p0, p1) = sk_multi.line_endpoints(rect_lines[0]).unwrap();
    let (p2, p3) = sk_multi.line_endpoints(rect_lines[2]).unwrap();
    sk_multi.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: p3,
        b: p2,
        value: 60.0,
    });
    sk_multi.add_constraint(SketchConstraint::VerticalDistance {
        id: 0,
        a: p1,
        b: p2,
        value: 40.0,
    });
    assert_eq!(sk_multi.solve().status, SolveStatus::OverDefined);

    let applied_multi = sk_multi
        .auto_repair()
        .expect("multi-redundancy auto_repair must succeed");
    assert_eq!(applied_multi.resulting_status, SolveStatus::FullyDefined);
    assert_eq!(applied_multi.remove_constraint_ids.len(), 2);
    assert_eq!(sk_multi.solve().status, SolveStatus::FullyDefined);
}

#[test]
fn sketch_xpert_repairs_conflicting_dimensions_to_consistent_sketch() {
    // 1) Single conflict: Distance(50) vs HorizontalDistance(80) + VerticalDistance(0)
    let mut sk = Sketch2D::new();
    let p1 = sk.add_point(0.0, 0.0, true);
    let p2 = sk.add_point(20.0, 5.0, false);
    sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: p1,
        b: p2,
        value: 50.0,
    });
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: p1,
        b: p2,
        value: 80.0,
    });
    sk.add_constraint(SketchConstraint::VerticalDistance {
        id: 0,
        a: p1,
        b: p2,
        value: 0.0,
    });

    let before = sk.solve();
    assert_eq!(before.status, SolveStatus::Inconsistent);

    let suggestions = sk.suggest_repairs(5);
    assert!(
        !suggestions.is_empty(),
        "expected conflict repair suggestions"
    );
    // Ranking must put FullyDefined ahead of UnderDefined
    assert_eq!(suggestions[0].resulting_status, SolveStatus::FullyDefined);
    assert!(suggestions[0].resulting_max_residual < 1e-6);
    assert!(!suggestions[0].reason_de.is_empty());

    let applied = sk.auto_repair().expect("auto_repair must resolve conflict");
    assert!(matches!(
        applied.resulting_status,
        SolveStatus::FullyDefined | SolveStatus::UnderDefined
    ));
    assert!(applied.resulting_max_residual < 1e-6);

    let after = sk.solve();
    assert_eq!(after.status, SolveStatus::FullyDefined);
    assert!(after.max_residual < 1e-6, "res={}", after.max_residual);
    assert!(after.conflicting_constraints.is_empty());

    // 2) Multi-conflict sketch (3 mutually contradicting horizontal distances)
    let mut sk_multi = Sketch2D::new();
    let a = sk_multi.add_point(0.0, 0.0, true);
    let b = sk_multi.add_point(25.0, 0.0, false);
    sk_multi.add_constraint(SketchConstraint::Horizontal { id: 0, a, b });
    sk_multi.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a,
        b,
        value: 30.0,
    });
    sk_multi.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a,
        b,
        value: 50.0,
    });
    sk_multi.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a,
        b,
        value: 80.0,
    });
    assert_eq!(sk_multi.solve().status, SolveStatus::Inconsistent);

    let applied_multi = sk_multi
        .auto_repair()
        .expect("multi-conflict auto_repair must succeed");
    assert_eq!(applied_multi.resulting_status, SolveStatus::FullyDefined);
    assert_eq!(applied_multi.remove_constraint_ids.len(), 2);
    let after_multi = sk_multi.solve();
    assert_eq!(after_multi.status, SolveStatus::FullyDefined);
    assert!(after_multi.max_residual < 1e-6);
}

#[test]
fn add_projected_entities_merges_endpoints_and_extracts_closed_loops() {
    let mut sk = Sketch2D::new();

    // Projected 50x30 rectangle with <= 5e-4 mm endpoint drift + degenerate/NaN noise
    // + a projected Circle + a projected mixed Line+Arc3Pt closed D-profile
    let curves = vec![
        ProjectedInput2D::Line {
            start: [0.0, 0.0],
            end: [50.0, 0.0],
        },
        ProjectedInput2D::Line {
            start: [50.0004, -0.0003],
            end: [50.0, 30.0],
        },
        ProjectedInput2D::Line {
            start: [49.9996, 30.0002],
            end: [0.0, 30.0],
        },
        ProjectedInput2D::Line {
            start: [0.0003, 29.9997],
            end: [-0.0004, 0.0003],
        },
        // Degenerate tiny segment (< 1e-3 mm) -> must be skipped
        ProjectedInput2D::Line {
            start: [10.0, 10.0],
            end: [10.0004, 10.0003],
        },
        // Non-finite curve -> must be skipped
        ProjectedInput2D::Line {
            start: [f64::NAN, 0.0],
            end: [10.0, 0.0],
        },
        // Invalid circle -> must be skipped
        ProjectedInput2D::Circle {
            cx: 0.0,
            cy: 0.0,
            radius: f64::INFINITY,
        },
        // Valid projected circle
        ProjectedInput2D::Circle {
            cx: 25.0,
            cy: 15.0,
            radius: 6.0,
        },
        // Mixed Line + Arc3Pt closed semicircle at x in [80..100], with slight endpoint drift
        ProjectedInput2D::Line {
            start: [80.0, 0.0],
            end: [100.0, 0.0],
        },
        ProjectedInput2D::Arc3Pt {
            start: [100.0003, 0.0002],
            mid: [90.0, 10.0],
            end: [79.9997, -0.0002],
        },
    ];

    let added = sk.add_projected_entities(&curves, false, true);
    // Expect 4 rect lines + 1 circle + 1 line + 1 arc = 7 valid entities
    assert_eq!(added.len(), 7, "added={added:?}");
    assert!(
        sk.validate_inputs().is_empty(),
        "validation errors: {:?}",
        sk.validate_inputs()
    );

    // Verify the 4 rect lines share exactly 4 merged vertex points (not 8)
    let mut rect_pts: HashSet<EntityId> = HashSet::new();
    for &lid in &added[0..4] {
        let (s, e) = sk.line_endpoints(lid).expect("projected line");
        rect_pts.insert(s);
        rect_pts.insert(e);
    }
    assert_eq!(
        rect_pts.len(),
        4,
        "projected rectangle corners must merge to 4 points"
    );

    // Verify all projected points are fixed when fix_points = true
    for ent in &sk.entities {
        if let SketchEntity::Point { fixed, .. } = *ent {
            assert!(fixed, "projected points must be fixed when fix_points=true");
        }
    }

    // Verify the mixed Line+Arc3Pt endpoints also merged to identical Point IDs
    let (d_line_s, d_line_e) = sk.line_endpoints(added[5]).expect("D-profile line");
    let (d_arc_s, d_arc_e) = sk
        .entities
        .iter()
        .find_map(|e| match *e {
            SketchEntity::Arc { id, start, end, .. } if id == added[6] => Some((start, end)),
            _ => None,
        })
        .expect("D-profile arc");
    assert_eq!(d_line_e, d_arc_s);
    assert_eq!(d_arc_e, d_line_s);

    // Solve must remain clean (no spurious ArcEqualRadius error despite merged endpoints)
    let rep = sk.solve();
    assert!(
        matches!(
            rep.status,
            SolveStatus::FullyDefined | SolveStatus::UnderDefined
        ),
        "unexpected status after projection: {rep:?}"
    );
    assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);

    // Watertight profile extraction: 1 Polygon + 1 Circle + 1 WireLoop = 3 profiles
    let profiles = sk.extract_profiles();
    assert_eq!(profiles.len(), 3, "profiles={profiles:?}");
    assert!(profiles
        .iter()
        .any(|p| matches!(p, ClosedProfile2D::Polygon { points, .. } if points.len() == 4)));
    assert!(profiles.iter().any(
        |p| matches!(p, ClosedProfile2D::Circle { radius, .. } if (*radius - 6.0).abs() < 1e-6)
    ));
    assert!(profiles
        .iter()
        .any(|p| matches!(p, ClosedProfile2D::WireLoop { segments, .. } if segments.len() == 2)));

    // Construction + unfixed mode excludes curves from solid profiles and leaves points free
    let mut sk_const = Sketch2D::new();
    let added_c = sk_const.add_projected_entities(&curves[0..4], true, false);
    assert_eq!(added_c.len(), 4);
    assert_eq!(sk_const.extract_profiles().len(), 0);
    for ent in &sk_const.entities {
        if let SketchEntity::Point { fixed, .. } = *ent {
            assert!(
                !fixed,
                "projected points must stay unfixed when fix_points=false"
            );
        }
    }
}

#[test]
fn concentric_constraint_supports_arcs_in_validation_solver_and_auto_constrain() {
    let mut sk = Sketch2D::new();
    let circle = sk.add_circle(10.0, 20.0, 15.0, false);
    let circle_center = match sk.entities.iter().find(|e| e.id() == circle).unwrap() {
        SketchEntity::Circle { center, .. } => *center,
        _ => unreachable!(),
    };
    sk.set_point_fixed(circle_center, true);

    let arc = sk
        .add_arc_3pt(11.0, 28.0, 19.0, 20.0, 11.0, 12.0, false)
        .expect("arc_3pt");
    let arc_center = match sk.entities.iter().find(|e| e.id() == arc).unwrap() {
        SketchEntity::Arc { center, .. } => *center,
        _ => unreachable!(),
    };

    sk.add_constraint(SketchConstraint::Concentric {
        id: 0,
        circle_a: circle,
        circle_b: arc,
    });

    let errs = sk.validate_inputs();
    assert!(
        errs.is_empty(),
        "Concentric(Circle, Arc) must pass validate_inputs, got: {errs:?}"
    );

    let rep = sk.solve();
    assert!(
        rep.max_residual < 1e-6,
        "Concentric(Circle, Arc) must converge, res={}",
        rep.max_residual
    );
    let cc = sk.point_coords(circle_center).unwrap();
    let ac = sk.point_coords(arc_center).unwrap();
    assert!(
        ((cc[0] - ac[0]).hypot(cc[1] - ac[1])) < 1e-5,
        "Arc center {ac:?} must match circle center {cc:?}"
    );

    // Verify infer_relations infers Concentric between an Arc and a Circle
    let mut sk2 = Sketch2D::new();
    let c2 = sk2.add_circle(0.0, 0.0, 20.0, false);
    let a2 = sk2
        .add_arc_3pt(10.1, 0.0, 0.1, 10.0, -9.9, 0.0, false)
        .expect("arc2");
    let added = sk2.infer_relations(1.0, 5.0);
    assert!(
        added >= 1,
        "expected infer_relations to add Concentric for arc"
    );
    assert!(
        sk2.constraints.iter().any(|c| matches!(
            *c,
            SketchConstraint::Concentric { circle_a, circle_b, .. }
                if (circle_a == c2 && circle_b == a2) || (circle_a == a2 && circle_b == c2)
        )),
        "expected Concentric constraint between circle and arc"
    );
}

#[test]
fn tangent_line_circle_center_on_line_has_finite_derivatives_and_converges() {
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(40.0, 0.0, true);
    let line = sk.add_line(p0, p1, false);
    // Start with circle center lying directly on the line (signed_dist == 0)
    let circ = sk.add_circle(20.0, 0.0, 15.0, false);
    let center_id = match sk.entities.iter().find(|e| e.id() == circ).unwrap() {
        SketchEntity::Circle { center, .. } => *center,
        _ => unreachable!(),
    };
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: p0,
        b: center_id,
        value: 20.0,
    });
    sk.add_constraint(SketchConstraint::Radius {
        id: 0,
        circle: circ,
        value: 15.0,
    });
    sk.add_constraint(SketchConstraint::TangentLineCircle {
        id: 0,
        line,
        circle: circ,
    });

    // Verify exact Jacobian at signed_dist == 0 has zero NaN/Inf (no 0/0)
    let sys = sk.build_system();
    let rows = sys.jacobian_sparse(&sys.x0);
    for row in &rows {
        for &(_, v) in row {
            assert!(
                v.is_finite(),
                "non-finite Jacobian entry at signed_dist=0: {v}"
            );
        }
    }

    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::FullyDefined);
    assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);
    let c_pos = sk.point_coords(center_id).unwrap();
    assert!(
        (c_pos[1].abs() - 15.0).abs() < 1e-5,
        "expected |cy| == 15.0, got {:?}",
        c_pos
    );
}

#[test]
fn update_dimension_value_validates_finite_and_positive_constraints() {
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(10.0, 5.0, false);
    let p2 = sk.add_point(20.0, 0.0, false);
    let l1 = sk.add_line(p0, p1, false);
    let l2 = sk.add_line(p0, p2, false);
    let circ = sk.add_circle(30.0, 0.0, 8.0, false);

    let dist_id = sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: p0,
        b: p1,
        value: 12.0,
    });
    let rad_id = sk.add_constraint(SketchConstraint::Radius {
        id: 0,
        circle: circ,
        value: 8.0,
    });
    let hdist_id = sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: p0,
        b: p2,
        value: 20.0,
    });
    let ang_id = sk.add_constraint(SketchConstraint::Angle {
        id: 0,
        line_a: l1,
        line_b: l2,
        angle_deg: 30.0,
    });

    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -5.0] {
        assert!(!sk.update_dimension_value(dist_id, bad));
        assert!(!sk.update_dimension_value(rad_id, bad));
    }
    assert!(!sk.update_dimension_value(rad_id, 0.0));
    assert!(sk.update_dimension_value(dist_id, 0.0));
    assert!(sk.update_dimension_value(dist_id, 25.0));
    assert!(sk.update_dimension_value(rad_id, 12.5));

    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(!sk.update_dimension_value(hdist_id, bad));
        assert!(!sk.update_dimension_value(ang_id, bad));
    }
    assert!(sk.update_dimension_value(hdist_id, -15.0));
    assert!(sk.update_dimension_value(hdist_id, 0.0));
    assert!(!sk.update_dimension_value(ang_id, 400.0));
    assert!(sk.update_dimension_value(ang_id, 45.0));
}

#[test]
fn wave4_strict_total_angle_ordering_and_planar_face_loops() {
    // 1) Verify quantize_angle_bucket forms a strict total order on NaN, Inf, ±PI, ±0, 2*PI-eps
    let mut angles = vec![
        f64::NAN,
        f64::INFINITY,
        f64::NEG_INFINITY,
        -std::f64::consts::PI,
        std::f64::consts::PI,
        -std::f64::consts::PI + 1e-12,
        std::f64::consts::PI - 1e-12,
        -0.0,
        0.0,
        1e-12,
        std::f64::consts::TAU - 1e-12,
        std::f64::consts::FRAC_PI_2,
        -std::f64::consts::FRAC_PI_2,
    ];
    angles.sort_by(|&a, &b| {
        let (ba, ka) = quantize_angle_bucket(a);
        let (bb, kb) = quantize_angle_bucket(b);
        ba.cmp(&bb).then_with(|| ka.total_cmp(&kb))
    });
    // Non-finite angles sort deterministically to the end (u64::MAX bucket)
    assert!(!angles[angles.len() - 1].is_finite());
    // -PI and +PI map to the same quantized PI bucket (halfway around the circle)
    assert_eq!(
        quantize_angle_bucket(-std::f64::consts::PI).0,
        quantize_angle_bucket(std::f64::consts::PI).0
    );
    // 2*PI - 1e-12 wraps cleanly into bucket 0 just before 0.0
    let (b_wrap, k_wrap) = quantize_angle_bucket(std::f64::consts::TAU - 1e-12);
    let (b_zero, k_zero) = quantize_angle_bucket(0.0);
    assert_eq!(b_wrap, 0);
    assert_eq!(b_zero, 0);
    assert!(k_wrap < k_zero);

    // 2) Divided rectangle with horizontal edges right along ±PI / 0 and shared interior edge
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(20.0, 0.0, true);
    let p2 = sk.add_point(40.0, 0.0, true);
    let p3 = sk.add_point(40.0, 15.0, true);
    let p4 = sk.add_point(20.0, 15.0, true);
    let p5 = sk.add_point(0.0, 15.0, true);
    // Also attach a dangling tail at p2 to verify degree-1 peeling
    let p_tail = sk.add_point(55.0, 0.0, false);
    sk.add_line(p0, p1, false);
    sk.add_line(p1, p2, false);
    sk.add_line(p2, p3, false);
    sk.add_line(p3, p4, false);
    sk.add_line(p4, p5, false);
    sk.add_line(p5, p0, false);
    sk.add_line(p1, p4, false); // shared interior divider
    sk.add_line(p2, p_tail, false); // dangling tail

    let profiles = sk.extract_profiles();
    assert_eq!(
        profiles.len(),
        2,
        "divided rectangle must yield 2 minimal interior faces, got {profiles:?}"
    );
    for prof in &profiles {
        match prof {
            ClosedProfile2D::Polygon { points, .. } => assert_eq!(points.len(), 4),
            other => panic!("expected Polygon face, got {other:?}"),
        }
    }
}

#[test]
fn wave4_fillet_and_chamfer_reject_collinear_and_zero_degree_lines() {
    // 180-degree collinear segments sharing p1
    let mut sk_col = Sketch2D::new();
    let p0 = sk_col.add_point(0.0, 0.0, true);
    let p1 = sk_col.add_point(20.0, 0.0, true);
    let p2 = sk_col.add_point(40.0, 0.0, true);
    let la = sk_col.add_line(p0, p1, false);
    let lb = sk_col.add_line(p1, p2, false);
    let before_count = sk_col.entities.len();
    assert!(sk_col.try_fillet_corner(la, lb, 3.0).is_err());
    assert!(sk_col.fillet_corner(la, lb, 3.0).is_none());
    assert!(sk_col.try_chamfer_corner(la, lb, 3.0).is_err());
    assert!(sk_col.chamfer_corner(la, lb, 3.0).is_none());
    assert_eq!(
        sk_col.entities.len(),
        before_count,
        "rejected collinear fillet/chamfer must not mutate sketch"
    );

    // 0-degree overlapping segments sharing p0
    let mut sk_zero = Sketch2D::new();
    let q0 = sk_zero.add_point(0.0, 0.0, true);
    let q1 = sk_zero.add_point(30.0, 0.0, true);
    let q2 = sk_zero.add_point(50.0, 0.0, true);
    let qa = sk_zero.add_line(q0, q1, false);
    let qb = sk_zero.add_line(q0, q2, false);
    assert!(sk_zero.try_fillet_corner(qa, qb, 2.0).is_err());
    assert!(sk_zero.try_chamfer_corner(qa, qb, 2.0).is_err());
    assert!(sk_zero.fillet_corner(qa, qa, 2.0).is_none());
    assert!(sk_zero.chamfer_corner(qa, qb, f64::NAN).is_none());
}

#[test]
fn wave4_mirror_all_preserves_axisymmetric_and_half_circle_arcs() {
    // 1) Axisymmetric upper semicircle across Y-axis must not duplicate or invert
    let mut sk_sym = Sketch2D::new();
    let c = sk_sym.add_point(0.0, 0.0, true);
    let s = sk_sym.add_point(10.0, 0.0, true);
    let e = sk_sym.add_point(-10.0, 0.0, true);
    sk_sym.add_arc(c, s, e, true, false);
    assert_eq!(
        sk_sym.mirror_all(true),
        0,
        "axisymmetric arc across Y-axis must be preserved without duplication"
    );

    // 2) Right half-circle with endpoints ON Y-axis must mirror into left half-circle
    //    (midpoint (-10, 0)), forming a closed circular WireLoop
    let mut sk_half = Sketch2D::new();
    let hc = sk_half.add_point(0.0, 0.0, true);
    let hs = sk_half.add_point(0.0, -10.0, true);
    let he = sk_half.add_point(0.0, 10.0, true);
    sk_half.add_arc(hc, hs, he, true, false);
    assert_eq!(sk_half.mirror_all(true), 1);

    let arcs: Vec<(EntityId, EntityId, EntityId, bool)> = sk_half
        .entities
        .iter()
        .filter_map(|ent| match *ent {
            SketchEntity::Arc {
                center,
                start,
                end,
                ccw,
                ..
            } => Some((center, start, end, ccw)),
            _ => None,
        })
        .collect();
    assert_eq!(arcs.len(), 2);
    let (mc, ms, me, mccw) = arcs[1];
    let mid = arc_midpoint(
        sk_half.point_coords(mc).unwrap(),
        sk_half.point_coords(ms).unwrap(),
        sk_half.point_coords(me).unwrap(),
        mccw,
    );
    assert!(
        (mid[0] - (-10.0)).abs() < 1e-6 && mid[1].abs() < 1e-6,
        "mirrored half-circle midpoint should be (-10, 0), got {mid:?}"
    );
    let profiles = sk_half.extract_profiles();
    assert_eq!(
        profiles.len(),
        1,
        "two mirrored half-circles must form 1 closed circular WireLoop, got {profiles:?}"
    );
    assert!(matches!(
        &profiles[0],
        ClosedProfile2D::WireLoop { segments, .. } if segments.len() == 2
    ));
}

#[test]
fn wave4_circumcircle_large_coordinates_no_cancellation() {
    // R = 5 mm arc centered at (100_000, -100_000)
    let cx0 = 100_000.0;
    let cy0 = -100_000.0;
    let r0 = 5.0;
    let p1 = [cx0 + r0, cy0];
    let pm = [cx0, cy0 + r0];
    let p2 = [cx0 - r0, cy0];

    let mut sk = Sketch2D::new();
    let aid = sk
        .add_arc_3pt(p1[0], p1[1], pm[0], pm[1], p2[0], p2[1], false)
        .expect("large-coord add_arc_3pt must succeed");
    let center = sk
        .entities
        .iter()
        .find_map(|e| match *e {
            SketchEntity::Arc { id, center, .. } if id == aid => sk.point_coords(center),
            _ => None,
        })
        .expect("arc center");
    assert!(
        (center[0] - cx0).abs() < 1e-9 && (center[1] - cy0).abs() < 1e-9,
        "add_arc_3pt circumcenter drifted: {center:?}"
    );

    let mut sk_proj = Sketch2D::new();
    let added = sk_proj.add_projected_entities(
        &[ProjectedInput2D::Arc3Pt {
            start: p1,
            mid: pm,
            end: p2,
        }],
        false,
        true,
    );
    assert_eq!(added.len(), 1);
    let proj_center = sk_proj
        .entities
        .iter()
        .find_map(|e| match *e {
            SketchEntity::Arc { id, center, .. } if id == added[0] => sk_proj.point_coords(center),
            _ => None,
        })
        .expect("projected arc center");
    assert!(
        (proj_center[0] - cx0).abs() < 1e-9 && (proj_center[1] - cy0).abs() < 1e-9,
        "projected arc circumcenter drifted: {proj_center:?}"
    );
}

#[test]
fn wave4_solver_writeback_respects_max_sketch_dim_bounds() {
    // Two nearly-parallel lines constrained to meet via Coincident at an intersection
    // far beyond MAX_SKETCH_DIM_MM (> 1e6 mm) must never write out-of-bounds coords.
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(100.0, 0.0, true);
    let p2 = sk.add_point(0.0, 10.0, true);
    let p3 = sk.add_point(100.0, 10.0 - 1e-8, true);
    let q = sk.add_point(50.0, 5.0, false);
    let l1 = sk.add_line(p0, p1, false);
    let l2 = sk.add_line(p2, p3, false);
    let lq1 = sk.add_line(p0, q, false);
    let lq2 = sk.add_line(p2, q, false);
    sk.add_constraint(SketchConstraint::Parallel {
        id: 0,
        line_a: l1,
        line_b: lq1,
    });
    sk.add_constraint(SketchConstraint::Parallel {
        id: 0,
        line_a: l2,
        line_b: lq2,
    });

    let _rep = sk.solve();
    let q_xy = sk.point_coords(q).expect("point q");
    assert!(
        is_valid_xy(q_xy),
        "solver writeback must stay finite and <= MAX_SKETCH_DIM_MM, got {q_xy:?}"
    );
    assert!(
        sk.validate_inputs().is_empty(),
        "sketch must remain valid after bounded solve: {:?}",
        sk.validate_inputs()
    );
}

#[test]
fn wave4_infer_relations_baseline_delta_and_pattern_guards() {
    // 1) Baseline delta: existing unrelated OverDefined component must not block
    //    inferring valid relations on another healthy component
    let mut sk = Sketch2D::new();
    let f0 = sk.add_point(0.0, 0.0, true);
    let f1 = sk.add_point(10.0, 0.0, true);
    sk.add_line(f0, f1, false);
    // Redundant constraint on already-fixed points -> OverDefined baseline
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: f0,
        b: f1,
    });
    // Independent healthy nearly-horizontal line
    let h0 = sk.add_point(50.0, 20.0, true);
    let h1 = sk.add_point(90.0, 20.2, false);
    sk.add_line(h0, h1, false);

    assert_eq!(sk.infer_relations(-1.0, 3.0), 0);
    assert_eq!(sk.infer_relations(1.0, 45.0), 0);
    assert_eq!(sk.infer_relations(f64::NAN, 3.0), 0);
    let inferred = sk.infer_relations(1.0, 3.0);
    assert_eq!(
        inferred, 1,
        "baseline delta must allow inferring healthy Horizontal despite unrelated OverDefined"
    );

    // 2) Linear pattern guards: zero count, zero spacing on active axis, NaN, out-of-bounds
    let mut sk_lin = Sketch2D::new();
    sk_lin.add_circle(0.0, 0.0, 5.0, false);
    let orig_len = sk_lin.entities.len();
    assert_eq!(sk_lin.linear_pattern_all(0, 10.0, 2, 10.0), 0);
    assert_eq!(sk_lin.linear_pattern_all(3, 0.0, 1, 0.0), 0);
    assert_eq!(sk_lin.linear_pattern_all(1, 0.0, 3, 0.0), 0);
    assert_eq!(sk_lin.linear_pattern_all(2, f64::NAN, 1, 0.0), 0);
    assert_eq!(
        sk_lin.linear_pattern_all(3, MAX_SKETCH_DIM_MM * 0.75, 1, 0.0),
        0
    );
    assert_eq!(
        sk_lin.entities.len(),
        orig_len,
        "rejected linear patterns must not mutate sketch"
    );
    // Active X with inactive Y (count_y == 1, spacing_y == 0.0) IS valid
    assert_eq!(sk_lin.linear_pattern_all(3, 20.0, 1, 0.0), 2);

    // 3) Circular pattern guards: count <= 1, zero angle, NaN, > 360 deg, invalid center
    let mut sk_circ = Sketch2D::new();
    sk_circ.add_circle(25.0, 0.0, 4.0, false);
    let orig_c_len = sk_circ.entities.len();
    assert_eq!(sk_circ.circular_pattern_all(0.0, 0.0, 1, 360.0), 0);
    assert_eq!(sk_circ.circular_pattern_all(0.0, 0.0, 4, 0.0), 0);
    assert_eq!(sk_circ.circular_pattern_all(0.0, 0.0, 4, f64::NAN), 0);
    assert_eq!(sk_circ.circular_pattern_all(0.0, 0.0, 4, 720.0), 0);
    assert_eq!(
        sk_circ.circular_pattern_all(f64::INFINITY, 0.0, 4, 360.0),
        0
    );
    assert_eq!(
        sk_circ.entities.len(),
        orig_c_len,
        "rejected circular patterns must not mutate sketch"
    );
    assert_eq!(sk_circ.circular_pattern_all(0.0, 0.0, 4, 360.0), 3);
}

#[test]
fn v481_arc_equal_radius_converges_accurately_at_large_radius() {
    let mut sk = Sketch2D::new();
    let c = sk.add_point(0.0, 0.0, true);
    let s = sk.add_point(500.0, 0.0, true);
    // Perturbed end point at radius 499.5 mm along +Y (500 mm large-radius arc)
    let e = sk.add_point(0.0, 499.5, false);
    sk.add_arc(c, s, e, true, false);
    // Lock end.x == center.x so only end.y moves under implicit ArcEqualRadius
    sk.add_constraint(SketchConstraint::Vertical { id: 0, a: c, b: e });

    let rep = sk.solve();
    assert_eq!(
        rep.status,
        SolveStatus::FullyDefined,
        "large-radius 500 mm arc must converge to FullyDefined, got {rep:?}"
    );
    assert!(
        rep.max_residual < 1e-6,
        "max_residual must be < 1e-6 mm, got {}",
        rep.max_residual
    );
    let pc = sk.point_coords(c).unwrap();
    let ps = sk.point_coords(s).unwrap();
    let pe = sk.point_coords(e).unwrap();
    let r1 = (ps[0] - pc[0]).hypot(ps[1] - pc[1]);
    let r2 = (pe[0] - pc[0]).hypot(pe[1] - pc[1]);
    assert!(
        (r1 - r2).abs() < 1e-6 && (r2 - 500.0).abs() < 1e-6,
        "500 mm arc radii must match accurately: r1={r1}, r2={r2}"
    );
}

#[test]
fn v481_linear_and_circular_pattern_preserve_arc_slot_rectangle_without_orphan_points() {
    let count_orphaned_points = |sk: &Sketch2D| -> usize {
        let mut referenced: HashSet<EntityId> = HashSet::new();
        for e in &sk.entities {
            match *e {
                SketchEntity::Line { start, end, .. } => {
                    referenced.insert(start);
                    referenced.insert(end);
                }
                SketchEntity::Circle { center, .. } => {
                    referenced.insert(center);
                }
                SketchEntity::Arc {
                    center, start, end, ..
                } => {
                    referenced.insert(center);
                    referenced.insert(start);
                    referenced.insert(end);
                }
                _ => {}
            }
        }
        sk.entities
            .iter()
            .filter(|e| matches!(e, SketchEntity::Point { id, .. } if !referenced.contains(id)))
            .count()
    };

    let make_mixed_sketch = || -> Sketch2D {
        let mut sk = Sketch2D::new();
        sk.add_circle(10.0, 0.0, 3.0, false);
        sk.add_rectangle(25.0, 0.0, 8.0, 4.0, false);
        sk.add_slot(40.0, -3.0, 40.0, 3.0, 3.0, false);
        let p0 = sk.add_point(55.0, 0.0, false);
        let p1 = sk.add_point(60.0, 5.0, false);
        sk.add_line(p0, p1, false);
        let ac = sk.add_point(70.0, 0.0, false);
        let as_ = sk.add_point(75.0, 0.0, false);
        let ae = sk.add_point(70.0, 5.0, false);
        sk.add_arc(ac, as_, ae, true, false);
        // Construction centerline must NOT be patterned or leak orphan endpoints
        sk.add_centerline(0.0, -10.0, 0.0, 10.0);
        sk
    };

    // 1) Linear pattern (3x1)
    let mut sk_lin = make_mixed_sketch();
    assert_eq!(count_orphaned_points(&sk_lin), 0);
    let added_lin = sk_lin.linear_pattern_all(3, 100.0, 1, 0.0);
    assert_eq!(added_lin, 10, "5 non-construction entities x 2 copies = 10");
    assert_eq!(
        sk_lin
            .entities
            .iter()
            .filter(|e| matches!(e, SketchEntity::Circle { .. }))
            .count(),
        3
    );
    assert_eq!(
        sk_lin
            .entities
            .iter()
            .filter(|e| matches!(e, SketchEntity::Rectangle { .. }))
            .count(),
        3
    );
    assert_eq!(
        sk_lin
            .entities
            .iter()
            .filter(|e| matches!(e, SketchEntity::Slot { .. }))
            .count(),
        3
    );
    assert_eq!(
        sk_lin
            .entities
            .iter()
            .filter(|e| matches!(e, SketchEntity::Arc { .. }))
            .count(),
        3
    );
    assert_eq!(
        count_orphaned_points(&sk_lin),
        0,
        "linear_pattern_all must not leak orphaned center or construction points"
    );

    // 2) Circular pattern (4x around origin at 90-deg steps)
    let mut sk_circ = make_mixed_sketch();
    let added_circ = sk_circ.circular_pattern_all(0.0, 0.0, 4, 360.0);
    assert_eq!(
        added_circ, 15,
        "5 non-construction entities x 3 copies = 15"
    );
    assert_eq!(
        sk_circ
            .entities
            .iter()
            .filter(|e| matches!(e, SketchEntity::Circle { .. }))
            .count(),
        4
    );
    assert_eq!(
        sk_circ
            .entities
            .iter()
            .filter(|e| matches!(e, SketchEntity::Rectangle { .. }))
            .count(),
        4
    );
    assert_eq!(
        sk_circ
            .entities
            .iter()
            .filter(|e| matches!(e, SketchEntity::Slot { .. }))
            .count(),
        4
    );
    assert_eq!(
        sk_circ
            .entities
            .iter()
            .filter(|e| matches!(e, SketchEntity::Arc { .. }))
            .count(),
        4
    );
    assert_eq!(
        count_orphaned_points(&sk_circ),
        0,
        "circular_pattern_all must not leak orphaned center or construction points"
    );

    // 3) Arbitrary-angle circular pattern of a Rectangle (6x at 60 deg) yields 6 closed profiles
    let mut sk_rect = Sketch2D::new();
    sk_rect.add_rectangle(30.0, 0.0, 10.0, 4.0, false);
    assert_eq!(sk_rect.circular_pattern_all(0.0, 0.0, 6, 360.0), 5);
    assert_eq!(count_orphaned_points(&sk_rect), 0);
    let profiles = sk_rect.extract_profiles();
    assert_eq!(
        profiles.len(),
        6,
        "6x rotated rectangles must extract 6 exact closed profiles"
    );
}

#[test]
fn v481_finite_input_guards_in_offset_move_and_trim() {
    let mut sk = Sketch2D::new();
    let cid = sk.add_circle(10.0, 20.0, 5.0, false);
    let p0 = sk.add_point(0.0, 0.0, false);
    let p1 = sk.add_point(50.0, 0.0, false);
    let lid = sk.add_line(p0, p1, false);
    let before_count = sk.entities.len();

    // offset_all rejects NaN / Inf
    assert_eq!(sk.offset_all(f64::NAN), 0);
    assert_eq!(sk.offset_all(f64::INFINITY), 0);
    assert_eq!(sk.offset_all(f64::NEG_INFINITY), 0);
    assert_eq!(sk.entities.len(), before_count);

    // move_entity_delta rejects NaN / Inf without corrupting coordinates
    assert!(!sk.move_entity_delta(cid, f64::NAN, 1.0));
    assert!(!sk.move_entity_delta(cid, 1.0, f64::INFINITY));
    assert!(!sk.move_entity_delta(p0, f64::NEG_INFINITY, 0.0));
    assert_eq!(sk.point_coords(p0), Some([0.0, 0.0]));

    // trim_segment_at rejects NaN / Inf without deleting the line
    assert!(!sk.trim_segment_at(lid, f64::NAN, 0.0));
    assert!(!sk.trim_segment_at(lid, 10.0, f64::INFINITY));
    assert_eq!(sk.entities.len(), before_count);
}

#[test]
fn v500_ellipse_validation_ops_concentric_and_json_roundtrip() {
    let mut sk = Sketch2D::new();
    // Validation rejects non-finite, tiny/non-positive, and out-of-bounds radii/coords
    assert!(sk
        .add_ellipse(f64::NAN, 0.0, 10.0, 5.0, 0.0, false)
        .is_err());
    assert!(sk.add_ellipse(0.0, 0.0, 1e-4, 5.0, 0.0, false).is_err());
    assert!(sk.add_ellipse(0.0, 0.0, 10.0, -2.0, 0.0, false).is_err());
    assert!(sk
        .add_ellipse(0.0, 0.0, MAX_SKETCH_DIM_MM + 1.0, 5.0, 0.0, false)
        .is_err());
    assert!(sk
        .add_ellipse(0.0, 0.0, 10.0, 5.0, f64::INFINITY, false)
        .is_err());
    assert!(
        sk.entities.is_empty(),
        "failed add_ellipse must not create orphan center points"
    );

    let rot = std::f64::consts::FRAC_PI_6; // 30 deg
    let eid = sk
        .add_ellipse(25.0, 10.0, 20.0, 10.0, rot, false)
        .expect("valid ellipse");
    let ent = sk.entities.iter().find(|e| e.entity_id() == eid).unwrap();
    assert_eq!(ent.entity_id(), eid);
    assert!(!ent.is_construction());

    // Construction toggle & set_construction
    assert!(sk.set_construction(eid, true));
    assert!(sk.extract_profiles().is_empty());
    assert!(sk.set_construction(eid, false));

    // extract_profiles emits ClosedProfile2D::Ellipse
    let profs = sk.extract_profiles();
    assert_eq!(profs.len(), 1);
    match &profs[0] {
        ClosedProfile2D::Ellipse {
            entity_id,
            cx,
            cy,
            rx,
            ry,
            rotation_rad,
        } => {
            assert_eq!(*entity_id, eid);
            assert!((*cx - 25.0).abs() < 1e-9);
            assert!((*cy - 10.0).abs() < 1e-9);
            assert!((*rx - 20.0).abs() < 1e-9);
            assert!((*ry - 10.0).abs() < 1e-9);
            assert!((*rotation_rad - rot).abs() < 1e-9);
        }
        other => panic!("expected ClosedProfile2D::Ellipse, got {other:?}"),
    }

    // Exact analytical bounding box of rotated ellipse
    let (bb_min, bb_max) = sk.bounding_box().expect("non-empty bbox");
    let expected_hx = (20.0 * rot.cos()).hypot(10.0 * rot.sin());
    let expected_hy = (20.0 * rot.sin()).hypot(10.0 * rot.cos());
    assert!((bb_min[0] - (25.0 - expected_hx)).abs() < 1e-6);
    assert!((bb_max[0] - (25.0 + expected_hx)).abs() < 1e-6);
    assert!((bb_min[1] - (10.0 - expected_hy)).abs() < 1e-6);
    assert!((bb_max[1] - (10.0 + expected_hy)).abs() < 1e-6);

    // sample_ellipse_points lies analytically on rotated ellipse
    let sampled = sample_ellipse_points(25.0, 10.0, 20.0, 10.0, rot, 64);
    assert_eq!(sampled.len(), 64);
    let (sr, cr) = rot.sin_cos();
    for p in &sampled {
        let dx = p[0] - 25.0;
        let dy = p[1] - 10.0;
        let lx = dx * cr + dy * sr;
        let ly = -dx * sr + dy * cr;
        let eq = (lx / 20.0).powi(2) + (ly / 10.0).powi(2);
        assert!((eq - 1.0).abs() < 1e-9, "point off ellipse: eq={eq}");
    }

    // offset_all creates rx + d, ry + d
    assert_eq!(sk.offset_all(5.0), 1);
    let profs_after_offset = sk.extract_profiles();
    assert_eq!(profs_after_offset.len(), 2);
    assert!(profs_after_offset.iter().any(|p| matches!(
        p,
        ClosedProfile2D::Ellipse { rx, ry, .. }
        if (*rx - 25.0).abs() < 1e-9 && (*ry - 15.0).abs() < 1e-9
    )));
    // Inward offset exceeding minor axis is safely skipped
    assert_eq!(sk.offset_all(-100.0), 0);

    // mirror_all mirrors center x -> -x and rotation -> -rot
    assert_eq!(sk.mirror_all(true), 2);
    let profs_after_mirror = sk.extract_profiles();
    assert_eq!(profs_after_mirror.len(), 4);
    assert!(profs_after_mirror.iter().any(|p| matches!(
        p,
        ClosedProfile2D::Ellipse { cx, cy, rx, ry, rotation_rad, .. }
        if (*cx + 25.0).abs() < 1e-6
            && (*cy - 10.0).abs() < 1e-6
            && (*rx - 20.0).abs() < 1e-6
            && (*ry - 10.0).abs() < 1e-6
            && (*rotation_rad + rot).abs() < 1e-6
    )));

    // Concentric constraint between fixed Circle and free Ellipse solves center accurately
    let mut sk_conc = Sketch2D::new();
    let c1 = sk_conc.add_circle(12.0, -7.0, 15.0, false);
    let c1_center = sk_conc
        .entities
        .iter()
        .find_map(|e| match e {
            SketchEntity::Circle { id, center, .. } if *id == c1 => Some(*center),
            _ => None,
        })
        .unwrap();
    assert!(sk_conc.set_point_fixed(c1_center, true));
    sk_conc.add_constraint(SketchConstraint::Radius {
        id: 0,
        circle: c1,
        value: 15.0,
    });
    let e2 = sk_conc
        .add_ellipse(40.0, 22.0, 18.0, 8.0, 0.25, false)
        .unwrap();
    let e2_center = sk_conc
        .entities
        .iter()
        .find_map(|e| match e {
            SketchEntity::Ellipse { id, center, .. } if *id == e2 => Some(*center),
            _ => None,
        })
        .unwrap();
    sk_conc.add_constraint(SketchConstraint::Concentric {
        id: 0,
        circle_a: c1,
        circle_b: e2,
    });
    assert!(sk_conc.validate_inputs().is_empty());
    let rep = sk_conc.solve();
    assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);
    assert_eq!(
        rep.degrees_of_freedom, 2,
        "only ellipse rx & ry remain free"
    );
    let solved_c = sk_conc.point_coords(e2_center).unwrap();
    assert!((solved_c[0] - 12.0).abs() < 1e-6);
    assert!((solved_c[1] + 7.0).abs() < 1e-6);

    // Linear & circular pattern support for Ellipse
    let mut sk_pat = Sketch2D::new();
    sk_pat.add_ellipse(20.0, 0.0, 6.0, 3.0, 0.0, false).unwrap();
    assert_eq!(sk_pat.linear_pattern_all(2, 30.0, 1, 0.0), 1);
    assert_eq!(sk_pat.circular_pattern_all(0.0, 0.0, 4, 360.0), 6);
    assert_eq!(sk_pat.extract_profiles().len(), 8);

    // JSON roundtrip (including backward-compatible defaults)
    let json = serde_json::to_string(&sk).expect("serialize Sketch2D with ellipses");
    let restored: Sketch2D = serde_json::from_str(&json).expect("deserialize Sketch2D");
    assert_eq!(restored.extract_profiles().len(), 4);
}

#[test]
fn v500_spline_open_closed_smoothness_profiles_mirror_and_json_roundtrip() {
    let mut sk = Sketch2D::new();
    // Validation checks
    assert!(sk.add_spline(&[[0.0, 0.0]], false, false).is_err());
    assert!(sk
        .add_spline(&[[0.0, 0.0], [10.0, 0.0]], true, false)
        .is_err());
    assert!(sk
        .add_spline(&[[0.0, 0.0], [f64::NAN, 5.0]], false, false)
        .is_err());
    assert!(
        sk.entities.is_empty(),
        "failed add_spline must not create orphan points"
    );

    // Closed spline (4 control points forming an off-axis organic loop)
    let closed_pts = [[10.0, 0.0], [30.0, 0.0], [30.0, 20.0], [10.0, 20.0]];
    let closed_id = sk
        .add_spline(&closed_pts, true, false)
        .expect("closed spline");
    // Open spline (3 control points)
    let open_pts = [[40.0, 0.0], [50.0, 15.0], [60.0, 5.0]];
    let open_id = sk.add_spline(&open_pts, false, false).expect("open spline");

    // Evaluate smoothness and exact interpolation at control points
    let eval_closed = evaluate_spline_2d(&closed_pts, true, 16);
    assert_eq!(eval_closed.len(), 64);
    for (idx, &cp) in closed_pts.iter().enumerate() {
        let p = eval_closed[idx * 16];
        assert!((p[0] - cp[0]).abs() < 1e-9 && (p[1] - cp[1]).abs() < 1e-9);
    }
    // Check consecutive chord lengths & turning angles stay smooth
    for i in 0..eval_closed.len() {
        let a = eval_closed[i];
        let b = eval_closed[(i + 1) % eval_closed.len()];
        let c = eval_closed[(i + 2) % eval_closed.len()];
        let v1 = [b[0] - a[0], b[1] - a[1]];
        let v2 = [c[0] - b[0], c[1] - b[1]];
        let l1 = v1[0].hypot(v1[1]);
        let l2 = v2[0].hypot(v2[1]);
        assert!(l1 > 0.1 && l2 > 0.1);
        let cos_turn = ((v1[0] * v2[0] + v1[1] * v2[1]) / (l1 * l2)).clamp(-1.0, 1.0);
        assert!(
            cos_turn > 0.9,
            "expected smooth curve (small turning angle), cos={cos_turn}"
        );
    }

    let eval_open = evaluate_spline_2d(&open_pts, false, 12);
    assert_eq!(eval_open.len(), 25);
    assert!((eval_open[0][0] - 40.0).abs() < 1e-9);
    assert!((eval_open.last().unwrap()[0] - 60.0).abs() < 1e-9);

    // extract_profiles emits BSplineLoop ONLY for closed non-construction spline
    let profs = sk.extract_profiles();
    assert_eq!(profs.len(), 1);
    match &profs[0] {
        ClosedProfile2D::BSplineLoop {
            entity_id,
            control_points,
        } => {
            assert_eq!(*entity_id, closed_id);
            assert_eq!(control_points.len(), 4);
        }
        other => panic!("expected BSplineLoop, got {other:?}"),
    }

    // Construction flag excludes spline from profiles
    assert!(sk.set_construction(closed_id, true));
    assert!(sk.extract_profiles().is_empty());
    assert!(sk.set_construction(closed_id, false));

    // solve() tracks control-point DOFs cleanly (4 + 3 = 7 points => 14 DOF)
    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::UnderDefined);
    assert_eq!(rep.degrees_of_freedom, 14);
    assert_eq!(
        rep.entity_status.get(&open_id),
        Some(&SolveStatus::UnderDefined)
    );

    // mirror_all mirrors both closed and open splines across Y-axis
    assert_eq!(sk.mirror_all(true), 2);
    let profs_mirrored = sk.extract_profiles();
    assert_eq!(profs_mirrored.len(), 2);
    assert!(profs_mirrored.iter().any(|p| matches!(
        p,
        ClosedProfile2D::BSplineLoop { control_points, .. }
        if control_points.iter().all(|pt| pt[0] < 0.0)
    )));

    // Bounding box covers both original positive X and mirrored negative X
    let (bb_min, bb_max) = sk.bounding_box().expect("bbox");
    assert!(bb_min[0] <= -59.9);
    assert!(bb_max[0] >= 59.9);

    // JSON roundtrip
    let json = serde_json::to_string(&sk).expect("serialize Sketch2D with splines");
    let restored: Sketch2D = serde_json::from_str(&json).expect("deserialize Sketch2D");
    assert_eq!(restored.extract_profiles().len(), 2);
}

#[test]
fn v500_sketch3d_line_chain_spline_helix_and_json_roundtrip() {
    // 1) Connected Line3D chain (even with a reversed segment + ignored construction line)
    let mut s3_chain = Sketch3D::new();
    assert!(s3_chain
        .add_line([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], false)
        .is_err());
    assert!(s3_chain
        .add_line([f64::NAN, 0.0, 0.0], [10.0, 0.0, 0.0], false)
        .is_err());
    s3_chain
        .add_line([0.0, 0.0, 0.0], [10.0, 0.0, 0.0], false)
        .unwrap();
    // Second segment reversed so chaining must stitch endpoint cleanly
    s3_chain
        .add_line([10.0, 20.0, 0.0], [10.0, 0.0, 0.0], false)
        .unwrap();
    s3_chain
        .add_line([10.0, 20.0, 0.0], [10.0, 20.0, 30.0], false)
        .unwrap();
    s3_chain
        .add_line([0.0, 0.0, 0.0], [0.0, 0.0, 100.0], true)
        .unwrap();
    let chain_polys = s3_chain.sample_spine_polylines(16);
    assert_eq!(
        chain_polys.len(),
        1,
        "3 connected Line3D segments form 1 chain"
    );
    assert_eq!(chain_polys[0].len(), 4);
    assert!((s3_chain.total_length_mm() - 60.0).abs() < 1e-6);

    // 2) Smooth 3D Spline3D curve
    let mut s3_spline = Sketch3D::new();
    assert!(s3_spline
        .add_spline(&[[0.0, 0.0, 0.0]], false, false)
        .is_err());
    assert!(s3_spline
        .add_spline(&[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]], true, false)
        .is_err());
    s3_spline
        .add_spline(
            &[
                [0.0, 0.0, 0.0],
                [10.0, 10.0, 5.0],
                [20.0, 0.0, 15.0],
                [30.0, 10.0, 25.0],
            ],
            false,
            false,
        )
        .unwrap();
    let sp_polys = s3_spline.sample_spine_polylines(16);
    assert_eq!(sp_polys.len(), 1);
    assert_eq!(sp_polys[0].len(), 3 * 16 + 1);
    assert!((sp_polys[0][0][0] - 0.0).abs() < 1e-9);
    assert!((sp_polys[0].last().unwrap()[2] - 25.0).abs() < 1e-9);
    assert!(s3_spline.total_length_mm() > 40.0);

    // 3) Analytical Helix3D spring geometry + exact length within 1%
    let mut s3_helix = Sketch3D::new();
    assert!(s3_helix
        .add_helix([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 10.0, 5.0, 4.0, true)
        .is_err());
    assert!(s3_helix
        .add_helix([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.0, 5.0, 4.0, true)
        .is_err());
    assert!(s3_helix
        .add_helix([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 10.0, 5.0, 250.0, true)
        .is_err());

    let r = 12.0_f64;
    let p = 6.0_f64;
    let turns = 5.0_f64;
    s3_helix
        .add_helix([1.0, 2.0, 3.0], [0.0, 0.0, 2.0], r, p, turns, true)
        .unwrap();
    let expected_len = turns * (std::f64::consts::TAU * r).hypot(p);
    let actual_len = s3_helix.total_length_mm();
    let rel_err = (actual_len - expected_len).abs() / expected_len;
    assert!(
        rel_err < 0.01,
        "helix length {actual_len} vs exact {expected_len} (rel_err={rel_err})"
    );
    let helix_polys = s3_helix.sample_spine_polylines(32);
    assert_eq!(helix_polys.len(), 1);
    // Every point on the helix must lie at exact radius R from the axis line through (1, 2, z)
    for pt in &helix_polys[0] {
        let radial = (pt[0] - 1.0).hypot(pt[1] - 2.0);
        assert!((radial - r).abs() < 1e-6, "radial={radial} != {r}");
    }
    assert!((helix_polys[0].first().unwrap()[2] - 3.0).abs() < 1e-6);
    assert!((helix_polys[0].last().unwrap()[2] - (3.0 + turns * p)).abs() < 1e-6);

    // JSON roundtrip for Sketch3D containing all 3 entity types
    let mut combined = Sketch3D::new();
    combined
        .add_line([0.0, 0.0, 0.0], [5.0, 0.0, 0.0], false)
        .unwrap();
    combined
        .add_spline(
            &[[0.0, 0.0, 0.0], [5.0, 5.0, 5.0], [10.0, 0.0, 10.0]],
            false,
            false,
        )
        .unwrap();
    combined
        .add_helix([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 8.0, 4.0, 3.0, false)
        .unwrap();
    let json = serde_json::to_string(&combined).expect("serialize Sketch3D");
    let restored: Sketch3D = serde_json::from_str(&json).expect("deserialize Sketch3D");
    assert_eq!(restored.entities.len(), 3);
    assert!((restored.total_length_mm() - combined.total_length_mm()).abs() < 1e-9);
}

#[test]
fn phase1_ellipse_reaches_fully_defined_with_ellipse_radii_constraint() {
    let mut sk = Sketch2D::new();
    let e_id = sk.add_ellipse(0.0, 0.0, 30.0, 15.0, 0.0, false).unwrap();
    let center_id = match sk.entities.iter().find(|e| e.id() == e_id) {
        Some(SketchEntity::Ellipse { center, .. }) => *center,
        other => panic!("expected Ellipse, got {other:?}"),
    };
    sk.add_constraint(SketchConstraint::Fixed {
        id: 0,
        point: center_id,
        x: 10.0,
        y: 20.0,
    });
    sk.add_constraint(SketchConstraint::EllipseRadii {
        id: 0,
        ellipse: e_id,
        rx: 42.0,
        ry: 18.0,
    });
    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::FullyDefined);
    assert_eq!(rep.degrees_of_freedom, 0);
    let (rx, ry) = match sk.entities.iter().find(|e| e.id() == e_id) {
        Some(SketchEntity::Ellipse { rx, ry, .. }) => (*rx, *ry),
        other => panic!("expected Ellipse, got {other:?}"),
    };
    assert!((rx - 42.0).abs() < 1e-4 && (ry - 18.0).abs() < 1e-4);

    // DoS cap on spline control points
    let too_many = vec![[0.0, 0.0]; 600];
    assert!(sk.add_spline(&too_many, false, false).is_err());
}

#[test]
fn deserialized_sketch_id_overflow_and_duplicate_id_detection() {
    // 1. Deserialized sketch with next_entity_id / next_constraint_id at u32::MAX must not panic
    //    and must allocate valid unused IDs via gap-finding fallback.
    let json_max = r#"{
        "entities": [
            {"Point": {"id": 5, "x": 1.0, "y": 2.0, "fixed": false, "construction": false}}
        ],
        "constraints": [],
        "next_entity_id": 4294967295,
        "next_constraint_id": 4294967295
    }"#;
    let mut sk_max: Sketch2D = serde_json::from_str(json_max).expect("deserialize u32::MAX sketch");
    let p_a = sk_max.add_point(10.0, 0.0, false);
    let p_b = sk_max.add_point(20.0, 0.0, false);
    assert_ne!(p_a, 0);
    assert_ne!(p_b, 0);
    assert_ne!(p_a, 5);
    assert_ne!(p_b, 5);
    assert_ne!(p_a, p_b);
    let l_id = sk_max.add_line(p_a, p_b, false);
    assert_ne!(l_id, p_a);
    let c_id = sk_max.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: p_a,
        b: p_b,
    });
    assert_ne!(c_id, 0);
    let circ_id = sk_max.add_circle(0.0, 0.0, 5.0, false);
    assert_ne!(circ_id, 0);
    assert!(sk_max.offset_all(1.5) >= 1);
    assert!(sk_max.validate_inputs().is_empty());

    // 2. Deserialized sketch omitting next_entity_id / next_constraint_id (or with stale < max ID)
    //    must synchronize above existing IDs and never collide.
    let json_omitted = r#"{
        "entities": [
            {"Point": {"id": 12, "x": 0.0, "y": 0.0, "fixed": true, "construction": false}}
        ],
        "constraints": []
    }"#;
    let mut sk_omitted: Sketch2D =
        serde_json::from_str(json_omitted).expect("deserialize omitted next_id sketch");
    let next_p = sk_omitted.add_point(5.0, 5.0, false);
    assert!(next_p > 12, "expected next_p > 12, got {next_p}");

    // 3. Duplicate EntityId or ConstraintId must fail validate_inputs() and solve() as Inconsistent.
    let mut sk_dup = Sketch2D::new();
    let p1 = sk_dup.add_point(0.0, 0.0, false);
    sk_dup.entities.push(SketchEntity::Point {
        id: p1,
        x: 3.0,
        y: 4.0,
        fixed: false,
        construction: false,
    });
    assert!(!sk_dup.validate_inputs().is_empty());
    assert_eq!(sk_dup.solve().status, SolveStatus::Inconsistent);
}

#[test]
fn slot_sub_04mm_profile_width_and_radius_on_ellipse() {
    // 1. A 0.2 mm micro-slot must preserve 0.2 mm profile width (not inflate to 0.4 mm).
    let mut sk = Sketch2D::new();
    sk.add_slot(0.0, 0.0, 4.0, 0.0, 0.2, false);
    let (bmin, bmax) = sk.bounding_box().expect("slot bbox");
    assert!(((bmax[1] - bmin[1]) - 0.2).abs() < 1e-6);

    let profiles = sk.extract_profiles();
    assert_eq!(profiles.len(), 1);
    let (min_y, max_y) = match &profiles[0] {
        ClosedProfile2D::Polygon { points, .. } => (
            points.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min),
            points
                .iter()
                .map(|p| p[1])
                .fold(f64::NEG_INFINITY, f64::max),
        ),
        ClosedProfile2D::WireLoop { segments, .. } => {
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            for seg in segments {
                match seg {
                    WireSegment2D::Line { start, end } => {
                        lo = lo.min(start[1]).min(end[1]);
                        hi = hi.max(start[1]).max(end[1]);
                    }
                    WireSegment2D::Arc3Pt { start, mid, end } => {
                        lo = lo.min(start[1]).min(mid[1]).min(end[1]);
                        hi = hi.max(start[1]).max(mid[1]).max(end[1]);
                    }
                }
            }
            (lo, hi)
        }
        other => panic!("expected Polygon or WireLoop slot profile, got {other:?}"),
    };
    assert!(
        ((max_y - min_y) - 0.2).abs() < 1e-5,
        "expected 0.2 mm slot profile span, got {}",
        max_y - min_y
    );

    // 2. SketchConstraint::Radius targeting an Ellipse must pass validation and solve cleanly.
    let mut sk_el = Sketch2D::new();
    let e_id = sk_el.add_ellipse(0.0, 0.0, 12.0, 8.0, 0.0, false).unwrap();
    sk_el.add_constraint(SketchConstraint::Radius {
        id: 0,
        circle: e_id,
        value: 25.0,
    });
    assert!(sk_el.validate_inputs().is_empty());
    let rep = sk_el.solve();
    assert_ne!(rep.status, SolveStatus::Inconsistent);
    let rx = match sk_el.entities.iter().find(|e| e.id() == e_id) {
        Some(SketchEntity::Ellipse { rx, .. }) => *rx,
        other => panic!("expected Ellipse, got {other:?}"),
    };
    assert!((rx - 25.0).abs() < 1e-4, "expected rx=25.0, got {rx}");
}

#[test]
fn fixed_point_arc_sub_micron_radial_drift_solves_fully_defined() {
    // At R = 20 mm, a 2e-7 mm radial difference gives |r_s - r_e| = 2e-7 < 1e-6 mm
    // even though |r_s^2 - r_e^2| = 8e-6 mm^2 > 1e-6. Must solve to FullyDefined, not OverDefined.
    let mut sk = Sketch2D::new();
    let c = sk.add_point(0.0, 0.0, true);
    let s = sk.add_point(20.0, 0.0, true);
    let e = sk.add_point(0.0, 20.000_000_2, true);
    sk.add_arc(c, s, e, true, false);

    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::FullyDefined);
    assert_eq!(rep.degrees_of_freedom, 0);
}

#[test]
fn trim_point_cascades_dependent_entities_and_corner_fillet_leaves_no_orphan() {
    // 1. Trimming a point must cascade-remove dependent lines/arcs/circles so no dangling IDs remain.
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(10.0, 0.0, false);
    let p2 = sk.add_point(10.0, 10.0, false);
    let l01 = sk.add_line(p0, p1, false);
    let l12 = sk.add_line(p1, p2, false);
    let a1 = sk.add_arc(p1, p0, p2, true, false);
    assert!(sk.trim_entity(p1));
    assert!(!sk.entities.iter().any(|e| e.id() == l01));
    assert!(!sk.entities.iter().any(|e| e.id() == l12));
    assert!(!sk.entities.iter().any(|e| e.id() == a1));
    assert!(sk.validate_inputs().is_empty());

    // 2. Corner fillet and chamfer on add_constrained_rect must leave zero unreferenced orphan points.
    let mut rect_sk = Sketch2D::new();
    let [bottom, right, top, left] = rect_sk.add_constrained_rect(0.0, 0.0, 40.0, 30.0);
    rect_sk
        .try_fillet_corner(bottom, right, 5.0)
        .expect("fillet corner");
    rect_sk
        .try_chamfer_corner(top, left, 4.0)
        .expect("chamfer corner");

    for ent in &rect_sk.entities {
        if let SketchEntity::Point { id: pid, .. } = ent {
            let referenced = rect_sk.entities.iter().any(|other| match other {
                SketchEntity::Line { start, end, .. } => *start == *pid || *end == *pid,
                SketchEntity::Circle { center, .. } | SketchEntity::Ellipse { center, .. } => {
                    *center == *pid
                }
                SketchEntity::Arc {
                    center, start, end, ..
                } => *center == *pid || *start == *pid || *end == *pid,
                SketchEntity::Spline { control_points, .. } => control_points.contains(pid),
                SketchEntity::Point { .. }
                | SketchEntity::Rectangle { .. }
                | SketchEntity::Slot { .. } => false,
            });
            assert!(
                referenced,
                "orphan point {pid} left behind after corner fillet/chamfer"
            );
        }
    }
    let rep = rect_sk.solve();
    assert_ne!(rep.status, SolveStatus::Inconsistent);
}

#[test]
fn sketch3d_spline_rejects_coincident_points() {
    let mut sk3 = Sketch3D::new();
    assert!(
        sk3.add_spline(
            &[[1.0, 2.0, 3.0], [1.0, 2.0, 3.0], [1.0, 2.0, 3.0]],
            false,
            false,
        )
        .is_err(),
        "all-coincident open 3D spline must be rejected"
    );
    assert!(
        sk3.add_spline(
            &[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
            true,
            false,
        )
        .is_err(),
        "closed 3D spline with only 2 distinct points must be rejected"
    );
}

#[test]
fn trim_entity_and_trim_segment_at_garbage_collect_orphan_points() {
    // 1. Trimming Circle, Ellipse, Spline, Arc, and standalone Line leaves zero orphan points.
    let mut sk = Sketch2D::new();
    let c = sk.add_circle(10.0, 10.0, 5.0, false);
    let e = sk.add_ellipse(-10.0, 10.0, 8.0, 4.0, 0.2, false).unwrap();
    let sp = sk
        .add_spline(
            &[[0.0, 0.0], [10.0, 5.0], [20.0, 0.0], [10.0, -5.0]],
            true,
            false,
        )
        .unwrap();
    let arc = sk
        .add_arc_3pt(0.0, 20.0, 5.0, 25.0, 10.0, 20.0, false)
        .unwrap();
    let lp0 = sk.add_point(30.0, 0.0, false);
    let lp1 = sk.add_point(40.0, 0.0, false);
    let line = sk.add_line(lp0, lp1, false);

    for id in [c, e, sp, arc, line] {
        assert!(sk.trim_entity(id));
    }
    assert!(
        sk.entities.is_empty(),
        "expected all orphan points removed after trimming curves, left: {:?}",
        sk.entities
    );

    // 2. Shared corner point survives when trimming one leg; standalone point trim still works.
    let p_a = sk.add_point(0.0, 0.0, false);
    let p_shared = sk.add_point(10.0, 0.0, false);
    let p_b = sk.add_point(10.0, 10.0, false);
    let _l1 = sk.add_line(p_a, p_shared, false);
    let l2 = sk.add_line(p_shared, p_b, false);
    assert!(sk.trim_entity(l2));
    assert!(sk.point_coords(p_shared).is_some());
    assert!(sk.point_coords(p_b).is_none());

    let p_standalone = sk.add_point(99.0, 99.0, false);
    assert!(sk.trim_entity(p_standalone));
    assert!(sk.point_coords(p_standalone).is_none());

    // 3. trim_segment_at removes unused overhanging tail endpoint.
    let mut sk_seg = Sketch2D::new();
    let s0 = sk_seg.add_point(0.0, 0.0, false);
    let s1 = sk_seg.add_point(40.0, 0.0, false);
    let l_main = sk_seg.add_line(s0, s1, false);
    let c0 = sk_seg.add_point(20.0, -10.0, false);
    let c1 = sk_seg.add_point(20.0, 10.0, false);
    let _l_cutter = sk_seg.add_line(c0, c1, false);
    assert!(sk_seg.trim_segment_at(l_main, 35.0, 0.0));
    assert!(
        sk_seg.point_coords(s0).is_some(),
        "kept start point s0 must survive"
    );
    assert!(
        sk_seg.point_coords(s1).is_none(),
        "trimmed tail endpoint s1 must be garbage-collected"
    );
}

#[test]
fn coincident_distance_singularity_and_zero_distance_solve_cleanly() {
    // 1. Coincident start with Horizontal + Distance(25.0) must escape singularity to FullyDefined.
    let mut sk_h = Sketch2D::new();
    let p0 = sk_h.add_point(0.0, 0.0, true);
    let p1 = sk_h.add_point(0.0, 0.0, false);
    sk_h.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: p0,
        b: p1,
    });
    sk_h.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: p0,
        b: p1,
        value: 25.0,
    });
    let rep_h = sk_h.solve();
    assert_eq!(rep_h.status, SolveStatus::FullyDefined);
    let xy_h = sk_h.point_coords(p1).unwrap();
    assert!((xy_h[0].hypot(xy_h[1]) - 25.0).abs() < 1e-6);
    assert!(xy_h[1].abs() < 1e-6);

    // 2. Coincident start with Vertical + Distance(18.0) must ALSO escape cleanly to FullyDefined.
    let mut sk_v = Sketch2D::new();
    let q0 = sk_v.add_point(0.0, 0.0, true);
    let q1 = sk_v.add_point(0.0, 0.0, false);
    sk_v.add_constraint(SketchConstraint::Vertical {
        id: 0,
        a: q0,
        b: q1,
    });
    sk_v.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: q0,
        b: q1,
        value: 18.0,
    });
    let rep_v = sk_v.solve();
    assert_eq!(rep_v.status, SolveStatus::FullyDefined);
    let xy_v = sk_v.point_coords(q1).unwrap();
    assert!((xy_v[0].hypot(xy_v[1]) - 18.0).abs() < 1e-6);
    assert!(xy_v[0].abs() < 1e-6);

    // 3. Distance == 0.0 converges to coincidence and reports FullyDefined (no zero-row OverDefined).
    let mut sk_z = Sketch2D::new();
    let z0 = sk_z.add_point(3.0, -4.0, true);
    let z1 = sk_z.add_point(15.0, 9.0, false);
    sk_z.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: z0,
        b: z1,
        value: 0.0,
    });
    let rep_z1 = sk_z.solve();
    assert_eq!(rep_z1.status, SolveStatus::FullyDefined);
    assert_eq!(rep_z1.redundant_equations, 0);
    let xy_z = sk_z.point_coords(z1).unwrap();
    assert!((xy_z[0] - 3.0).hypot(xy_z[1] + 4.0) < 1e-8);
    // Re-solving when already coincident at Distance == 0.0 must stay FullyDefined!
    let rep_z2 = sk_z.solve();
    assert_eq!(rep_z2.status, SolveStatus::FullyDefined);
    assert_eq!(rep_z2.redundant_equations, 0);
}

#[test]
fn sketch3d_spline_stores_deduplicated_points_and_mirror_all_near_axis_arc_solves() {
    // 1. Sketch3D::add_spline stores `distinct` points (removing consecutive and closing seam duplicates).
    let mut sk3 = Sketch3D::new();
    let idx = sk3
        .add_spline(
            &[
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1e-8],
                [10.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
                [0.0, 10.0, 0.0],
                [0.0, 0.0, 0.0],
            ],
            true,
            false,
        )
        .expect("closed 3D spline with duplicates");
    match &sk3.entities[idx] {
        Sketch3DEntity::Spline3D { points, closed, .. } => {
            assert!(*closed);
            assert_eq!(
                points.len(),
                3,
                "duplicate consecutive and closing seam points must be stripped: {points:?}"
            );
        }
        other => panic!("expected Spline3D, got {other:?}"),
    }

    // 2. Sketch2D::mirror_all does not snap a fixed point at x = 3e-5 mm across the Y-axis,
    //    preserving exact ArcEqualRadius within solver tolerance (1e-6).
    let mut sk = Sketch2D::new();
    let c = sk.add_point(10.000_03, 0.0, true);
    let s = sk.add_point(20.000_03, 0.0, true);
    let e = sk.add_point(0.000_03, 0.0, true);
    sk.add_arc(c, s, e, true, false);
    assert_eq!(sk.mirror_all(true), 1);
    let rep = sk.solve();
    assert_ne!(
        rep.status,
        SolveStatus::Inconsistent,
        "mirrored near-axis arc must satisfy ArcEqualRadius, got {rep:?}"
    );
    assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);
}

#[test]
fn ellipse_radius_validation_and_arc_slot_ellipse_spline_trim_extend() {
    // 1. Ellipse Radius dimension requires > 1e-3 in both update_dimension_value and set_constraint_value.
    let mut sk_val = Sketch2D::new();
    let el = sk_val.add_ellipse(0.0, 0.0, 10.0, 6.0, 0.0, false).unwrap();
    let r_cid = sk_val.add_constraint(SketchConstraint::Radius {
        id: 0,
        circle: el,
        value: 10.0,
    });
    assert!(!sk_val.update_dimension_value(r_cid, 5e-4));
    assert!(!sk_val.set_constraint_value(r_cid, 5e-4));
    assert!(sk_val.update_dimension_value(r_cid, 12.0));
    assert!(sk_val.set_constraint_value(r_cid, 14.0));

    // 2. Extend & trim against Arc (semicircle centered at (0,0) R=10 from (0,-10) -> (10,0) -> (0,10))
    {
        let mut sk = Sketch2D::new();
        sk.add_arc_3pt(0.0, -10.0, 10.0, 0.0, 0.0, 10.0, false)
            .unwrap();
        let p0 = sk.add_point(-5.0, 0.0, false);
        let p1 = sk.add_point(4.0, 0.0, false);
        let lid = sk.add_line(p0, p1, false);
        assert!(sk.extend_line_to_nearest(lid, 4.0, 0.0));
        assert!((sk.point_coords(p1).unwrap()[0] - 10.0).abs() < 1e-3);

        let q0 = sk.add_point(0.0, 0.0, false);
        let q1 = sk.add_point(20.0, 0.0, false);
        let l_trim = sk.add_line(q0, q1, false);
        assert!(sk.trim_segment_at(l_trim, 15.0, 0.0));
        assert!(sk.point_coords(q1).is_none());
    }

    // 3. Extend & trim against Slot (vertical slot from (15,-5) to (15,5), width=6 => left flank at x=12)
    {
        let mut sk = Sketch2D::new();
        sk.add_slot(15.0, -5.0, 15.0, 5.0, 6.0, false);
        let p0 = sk.add_point(0.0, 0.0, false);
        let p1 = sk.add_point(6.0, 0.0, false);
        let lid = sk.add_line(p0, p1, false);
        assert!(sk.extend_line_to_nearest(lid, 6.0, 0.0));
        assert!((sk.point_coords(p1).unwrap()[0] - 12.0).abs() < 1e-3);
    }

    // 4. Extend & trim against Ellipse (centered at (20,0), rx=8, ry=5 => left vertex at x=12)
    {
        let mut sk = Sketch2D::new();
        sk.add_ellipse(20.0, 0.0, 8.0, 5.0, 0.0, false).unwrap();
        let p0 = sk.add_point(0.0, 0.0, false);
        let p1 = sk.add_point(5.0, 0.0, false);
        let lid = sk.add_line(p0, p1, false);
        assert!(sk.extend_line_to_nearest(lid, 5.0, 0.0));
        assert!((sk.point_coords(p1).unwrap()[0] - 12.0).abs() < 1e-3);

        let q0 = sk.add_point(0.0, 0.0, false);
        let q1 = sk.add_point(40.0, 0.0, false);
        let l_trim = sk.add_line(q0, q1, false);
        // Trim interior chord [12..28] inside ellipse
        assert!(sk.trim_segment_at(l_trim, 20.0, 0.0));
        let lines: Vec<_> = sk
            .entities
            .iter()
            .filter(|e| matches!(e, SketchEntity::Line { .. }))
            .collect();
        assert_eq!(lines.len(), 3); // lid + 2 outer segments [0..12] and [28..40]
    }

    // 5. Extend & trim against open Spline passing vertically across y=0 at x=15
    {
        let mut sk = Sketch2D::new();
        sk.add_spline(&[[15.0, -10.0], [15.0, 0.0], [15.0, 10.0]], false, false)
            .unwrap();
        let p0 = sk.add_point(0.0, 0.0, false);
        let p1 = sk.add_point(8.0, 0.0, false);
        let lid = sk.add_line(p0, p1, false);
        assert!(sk.extend_line_to_nearest(lid, 8.0, 0.0));
        assert!((sk.point_coords(p1).unwrap()[0] - 15.0).abs() < 1e-2);
    }
}

#[test]
fn transactional_sketch_solver_preserves_geometry_on_inconsistent_and_rejects_zero_length_lines() {
    // 1. Conflicting constraints MUST NOT corrupt point coordinates on solve() or solve_transactional()
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(17.5, 4.25, false);
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 1,
        a: p0,
        b: p1,
        value: 20.0,
    });
    sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 2,
        a: p0,
        b: p1,
        value: 40.0,
    });
    let rep = sk.solve();
    assert_eq!(rep.status, SolveStatus::Inconsistent);
    let coords = sk.point_coords(p1).unwrap();
    assert!(
        (coords[0] - 17.5).abs() < 1e-12 && (coords[1] - 4.25).abs() < 1e-12,
        "Inconsistent solve must NOT overwrite point coordinates (got {coords:?})"
    );
    assert!(sk.solve_transactional().is_err());

    // 2. Zero-length line MUST NOT trivially satisfy Parallel constraint
    let mut sk_zero = Sketch2D::new();
    let a0 = sk_zero.add_point(0.0, 0.0, true);
    let a1 = sk_zero.add_point(10.0, 0.0, true);
    let b0 = sk_zero.add_point(5.0, 5.0, true);
    let b1 = sk_zero.add_point(5.0, 5.0, false);
    let la = sk_zero.add_line(a0, a1, false);
    let lb = sk_zero.add_line(b0, b1, false);
    sk_zero.add_constraint(SketchConstraint::Coincident {
        id: 1,
        a: b0,
        b: b1,
    });
    sk_zero.add_constraint(SketchConstraint::Parallel {
        id: 2,
        line_a: la,
        line_b: lb,
    });
    let rep_z = sk_zero.solve();
    assert_eq!(
        rep_z.status,
        SolveStatus::Inconsistent,
        "Zero-length line must NOT trivially pass Parallel: {rep_z:?}"
    );

    // 3. Sketch3D::add_spline enforces control-point DoS cap
    let mut sk3 = crate::Sketch3D::new();
    let huge: Vec<[f64; 3]> = (0..600).map(|i| [i as f64, 0.0, 0.0]).collect();
    assert!(sk3.add_spline(&huge, false, false).is_err());
}

#[test]
fn minimal_conflict_core_isolates_exact_contradictory_pair_in_large_sketch() {
    // Build a multi-segment healthy sketch (12 healthy constraints across 3 independent rectangles/segments)
    // PLUS ONE pair of contradictory dimensions (cid 900: length = 40 vs cid 901: length = 65).
    // MUS MUST strip all 12 healthy constraints and return ONLY [900, 901]!
    let mut sk = Sketch2D::new();

    // Segment 1 (target of the contradictory length pair)
    let a0 = sk.add_point(0.0, 0.0, true);
    let a1 = sk.add_point(40.0, 0.0, false);
    let _l_a = sk.add_line(a0, a1, false);
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 1,
        a: a0,
        b: a1,
    });

    // Healthy independent fully-constrained chain (constraints 2..13)
    let mut prev_p = sk.add_point(0.0, 20.0, true);
    let mut next_cid = 2u32;
    for k in 0..6 {
        let cur_p = sk.add_point((k + 1) as f64 * 15.0, 20.0, false);
        let _seg = sk.add_line(prev_p, cur_p, false);
        sk.add_constraint(SketchConstraint::Horizontal {
            id: next_cid,
            a: prev_p,
            b: cur_p,
        });
        next_cid += 1;
        sk.add_constraint(SketchConstraint::Distance {
            id: next_cid,
            a: prev_p,
            b: cur_p,
            value: 15.0,
        });
        next_cid += 1;
        prev_p = cur_p;
    }

    // Consistent baseline -> MUS must be empty!
    let mut ok_clone = sk.clone();
    assert_eq!(ok_clone.solve().status, SolveStatus::UnderDefined);
    assert!(sk.find_minimal_conflict_core().is_empty());

    // Inject two mutually contradictory length dimensions on l_a
    let cid_a = sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: a0,
        b: a1,
        value: 40.0,
    });
    let cid_b = sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: a0,
        b: a1,
        value: 65.0,
    });

    let mus = sk.find_minimal_conflict_core();
    assert_eq!(
        mus,
        vec![cid_a, cid_b],
        "MUS must pinpoint ONLY the exact 2 contradictory constraints [{cid_a}, {cid_b}], got {mus:?}"
    );
    assert_eq!(
        sk.analyze_conflicts(),
        ConflictAnalysis::VerifiedMinimalCore(vec![cid_a, cid_b]),
        "Full budget must certify VerifiedMinimalCore"
    );

    // FIX-07: Exhausting the probe budget MUST report BudgetExceeded (NEVER falsely certify minimality!)
    let budgeted = sk.analyze_conflicts_with_budget(2);
    assert!(
        matches!(budgeted, ConflictAnalysis::BudgetExceeded(ref ids) if ids.len() > 2),
        "Truncated probe budget must return ConflictAnalysis::BudgetExceeded, got {budgeted:?}"
    );
}

#[test]
fn v17_5_solution_branch_homotopy_prevents_triangle_mirror_flip_across_50_step_sweep() {
    // Classic CAD mirror-flip trap: fixed base A=(0,0), B=(40,0), apex C initially at (20, +18).
    // Driving large & sequential leg-length edits must keep C strictly on the +Y solution branch!
    let mut sk = Sketch2D::new();
    let pa = sk.add_point(0.0, 0.0, true);
    let pb = sk.add_point(40.0, 0.0, true);
    let pc = sk.add_point(20.0, 18.0, false);
    sk.add_line(pa, pb, false);
    sk.add_line(pb, pc, false);
    sk.add_line(pc, pa, false);
    let cid_ac = sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: pa,
        b: pc,
        value: 28.0,
    });
    let cid_bc = sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: pb,
        b: pc,
        value: 28.0,
    });

    // Helper to update the two leg lengths cleanly.
    let set_legs = |sketch: &mut Sketch2D, d_ac: f64, d_bc: f64| {
        for c in &mut sketch.constraints {
            match c {
                SketchConstraint::Distance { id, value, .. } if *id == cid_ac => *value = d_ac,
                SketchConstraint::Distance { id, value, .. } if *id == cid_bc => *value = d_bc,
                _ => {}
            }
        }
    };
    let apex_xy = |sketch: &Sketch2D| -> [f64; 2] {
        sketch
            .entities
            .iter()
            .find_map(|e| match *e {
                SketchEntity::Point { id, x, y, .. } if id == pc => Some([x, y]),
                _ => None,
            })
            .expect("apex point")
    };

    // 1. Large single-step jump (28/28 -> 82/56) where undamped Gauss-Newton can overshoot y=0.
    set_legs(&mut sk, 82.0, 56.0);
    let rep_jump = sk
        .solve_preserving_branch()
        .expect("large jump must preserve +Y solution branch");
    assert_eq!(rep_jump.status, SolveStatus::FullyDefined);
    assert!(rep_jump.max_residual < 1e-6);
    assert!(rep_jump.branch_preserved);
    assert_eq!(rep_jump.branch_flips_detected, 0);
    let p_jump = apex_xy(&sk);
    assert!(
        p_jump[1] > 20.0,
        "Apex C flipped below base after large jump: {p_jump:?}"
    );

    // 2. 50-step sequential parametric sweep (including shallow triangles near y=6 mm and tall obtuse shapes)
    for step in 0..50 {
        let phase = (step as f64) * 0.24;
        let d_ac = 24.0 + 35.0 * (0.5 + 0.5 * phase.sin());
        let d_bc = 24.0 + 30.0 * (0.5 + 0.5 * (phase * 1.3 + 0.7).cos());
        // Guarantee strict triangle inequality with base = 40 mm and altitude >= 5 mm.
        let d_ac = d_ac.max(22.0);
        let d_bc = d_bc.max((42.0 - d_ac).max(22.0));
        set_legs(&mut sk, d_ac, d_bc);
        let rep = sk.solve_preserving_branch().unwrap_or_else(|e| {
            panic!("Step {step} (d_ac={d_ac:.2}, d_bc={d_bc:.2}) failed or flipped: {e:?}")
        });
        assert_eq!(rep.status, SolveStatus::FullyDefined);
        assert!(rep.max_residual < 1e-6);
        assert!(rep.branch_preserved);
        assert_eq!(rep.branch_flips_detected, 0);
        let p = apex_xy(&sk);
        assert!(
            p[1] > 1.0,
            "Step {step}: apex C flipped to negative Y ({p:?}) for d_ac={d_ac:.2}, d_bc={d_bc:.2}"
        );
    }
}

#[test]
fn v17_5_solve_preserving_branch_rejects_forced_inversion_and_rolls_back() {
    let mut sk = Sketch2D::new();
    let pa = sk.add_point(0.0, 0.0, true);
    let pb = sk.add_point(40.0, 0.0, true);
    let pc = sk.add_point(20.0, 25.0, false);
    sk.add_line(pa, pb, false);
    sk.add_line(pb, pc, false);
    sk.add_line(pc, pa, false);
    // Explicitly force apex C to the mirrored side y = -25 mm
    sk.add_constraint(SketchConstraint::Fixed {
        id: 0,
        point: pc,
        x: 20.0,
        y: -25.0,
    });

    // Strict branch-preserving transactional solve MUST reject and roll back C to (20, +25)
    let err_rep = sk
        .solve_preserving_branch()
        .expect_err("forced mirror inversion must be rejected by solve_preserving_branch");
    assert!(!err_rep.branch_preserved);
    assert!(err_rep.branch_flips_detected > 0);
    let pc_after_rollback = sk
        .entities
        .iter()
        .find_map(|e| match *e {
            SketchEntity::Point { id, x, y, .. } if id == pc => Some([x, y]),
            _ => None,
        })
        .unwrap();
    assert!(
        (pc_after_rollback[1] - 25.0).abs() < 1e-9,
        "Rejected branch flip must roll back C cleanly, got {pc_after_rollback:?}"
    );

    // Regular solve() still satisfies the explicit Fixed constraint AND honestly flags the flip
    let ok_rep = sk.solve();
    assert_eq!(ok_rep.status, SolveStatus::FullyDefined);
    assert!(ok_rep.max_residual < 1e-6);
    assert!(!ok_rep.branch_preserved);
    assert!(ok_rep.branch_flips_detected > 0);
}

#[test]
fn v17_6_branch_policy_unifies_solve_transactional_allow_flip_and_explore_alternatives() {
    let make_flipped_triangle = || {
        let mut sk = Sketch2D::new();
        let pa = sk.add_point(0.0, 0.0, true);
        let pb = sk.add_point(40.0, 0.0, true);
        let pc = sk.add_point(20.0, 25.0, false);
        sk.add_line(pa, pb, false);
        sk.add_line(pb, pc, false);
        sk.add_line(pc, pa, false);
        sk.add_constraint(SketchConstraint::Fixed {
            id: 0,
            point: pc,
            x: 20.0,
            y: -25.0,
        });
        (sk, pc)
    };

    // 1. solve_transactional() now enforces BranchPolicy::Preserve by default!
    let (mut sk_tx, pc) = make_flipped_triangle();
    let err_tx = sk_tx.solve_transactional().expect_err(
        "solve_transactional must enforce BranchPolicy::Preserve and reject mirror flip",
    );
    assert!(!err_tx.branch_preserved);
    assert!(err_tx.branch_flips_detected > 0);
    let y_after = sk_tx
        .entities
        .iter()
        .find_map(|e| match *e {
            SketchEntity::Point { id, y, .. } if id == pc => Some(y),
            _ => None,
        })
        .unwrap();
    assert!(
        (y_after - 25.0).abs() < 1e-9,
        "solve_transactional must roll back C to y=+25, got {y_after}"
    );

    // 2. BranchPolicy::AllowExplicitFlip commits cleanly AND reports the flip honestly.
    let (mut sk_flip, pc_flip) = make_flipped_triangle();
    let rep_flip = sk_flip
        .solve_with_policy(BranchPolicy::AllowExplicitFlip)
        .expect("AllowExplicitFlip must accept explicit mirror constraint");
    assert_eq!(rep_flip.status, SolveStatus::FullyDefined);
    assert!(!rep_flip.branch_preserved);
    assert!(rep_flip.branch_flips_detected > 0);
    let y_flipped = sk_flip
        .entities
        .iter()
        .find_map(|e| match *e {
            SketchEntity::Point { id, y, .. } if id == pc_flip => Some(y),
            _ => None,
        })
        .unwrap();
    assert!((y_flipped + 25.0).abs() < 1e-6);

    // 3. BranchPolicy::ExploreAlternatives commits a valid consistent branch cleanly.
    let (mut sk_exp, _) = make_flipped_triangle();
    let rep_exp = sk_exp
        .solve_with_policy(BranchPolicy::ExploreAlternatives)
        .expect("ExploreAlternatives must converge to consistent mirrored branch");
    assert_eq!(rep_exp.status, SolveStatus::FullyDefined);
    assert!(rep_exp.max_residual < 1e-6);
}

#[test]
fn v17_6_sparse_1000_constraint_coupled_sketch_solves_accurately_and_fast() {
    // Build a single fully-coupled 1,000-constraint 2D polyline chain:
    // 501 points (P0 fixed at origin, P1..P500 free = 1,000 scalar variables),
    // 500 Horizontal constraints + 500 Distance(10.0 mm) constraints = 1,000 coupled constraints!
    let mut sk = Sketch2D::new();
    let mut pts = Vec::with_capacity(501);
    pts.push(sk.add_point(0.0, 0.0, true));
    for i in 1..=500 {
        // Perturbed initial guess (both X stretch and Y wave) so the nonlinear solver does real work.
        let x0 = (i as f64) * 9.85;
        let y0 = ((i as f64) * 0.17).sin() * 0.4;
        pts.push(sk.add_point(x0, y0, false));
    }
    for i in 0..500 {
        sk.add_line(pts[i], pts[i + 1], false);
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: pts[i],
            b: pts[i + 1],
        });
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: pts[i],
            b: pts[i + 1],
            value: 10.0,
        });
    }
    assert_eq!(sk.constraints.len(), 1000);

    let t0 = std::time::Instant::now();
    let rep = sk
        .solve_with_policy(BranchPolicy::Preserve)
        .expect("1,000-constraint coupled sketch must converge under BranchPolicy::Preserve");
    let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;

    assert_eq!(rep.status, SolveStatus::FullyDefined);
    assert_eq!(rep.degrees_of_freedom, 0);
    assert_eq!(rep.num_variables, 1000);
    assert_eq!(rep.num_equations, 1000);
    assert!(
        rep.max_residual < 1e-7,
        "1,000-constraint max_residual too large: {}",
        rep.max_residual
    );
    assert!(rep.branch_preserved);
    assert_eq!(rep.branch_flips_detected, 0);

    // Verify endpoint P500 landed at exact (5000.0, 0.0)
    let p500 = sk
        .entities
        .iter()
        .find_map(|e| match *e {
            SketchEntity::Point { id, x, y, .. } if id == pts[500] => Some([x, y]),
            _ => None,
        })
        .unwrap();
    assert!(
        (p500[0] - 5000.0).abs() < 1e-5 && p500[1].abs() < 1e-5,
        "Expected P500=(5000, 0), got {p500:?}"
    );
    let max_budget_ms = if cfg!(debug_assertions) {
        3000.0
    } else {
        150.0
    };
    assert!(
        elapsed_ms < max_budget_ms,
        "1,000-constraint coupled sketch took {elapsed_ms:.1} ms (limit {max_budget_ms:.0} ms)"
    );
}

#[test]
fn v17_7_explore_alternatives_reports_flips_vs_original_and_sparse_qr_matches_dense() {
    // Part A: ExploreAlternatives must compare every alternative branch against the ORIGINAL
    // unmodified sketch (NOT against the reflected starting point).
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(40.0, 0.0, true);
    let p2 = sk.add_point(20.0, 30.0, false); // Original CCW triangle (y > 0)
    sk.add_line(p0, p1, false);
    sk.add_line(p1, p2, false);
    sk.add_line(p2, p0, false);
    sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: p0,
        b: p2,
        value: 36.055_512_754_639_89,
    });
    sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: p1,
        b: p2,
        value: 36.055_512_754_639_89,
    });

    // Construct the exact reflected (flipped) solution manually and verify count_branch_flips_vs
    // flags it relative to the original CCW triangle.
    let mut sk_flipped = sk.clone();
    for e in &mut sk_flipped.entities {
        if let SketchEntity::Point { id, y, .. } = e {
            if *id == p2 {
                *y = -30.0;
            }
        }
    }
    let rep_flipped = sk_flipped.solve();
    assert_eq!(rep_flipped.status, SolveStatus::FullyDefined);
    assert!(
        sk.count_branch_flips_vs(&sk_flipped) >= 1,
        "Reflected triangle MUST register >= 1 branch flip vs original CCW triangle"
    );
    assert_eq!(
        sk.count_branch_flips_vs(&sk),
        0,
        "Unmodified original triangle must have 0 branch flips vs itself"
    );

    // Verify solve_with_policy(ExploreAlternatives) preserves the original unflipped branch
    // when available AND when forced onto a reflected branch reports branch_preserved == false.
    let mut sk_pol = sk.clone();
    let rep_pol = sk_pol
        .solve_with_policy(BranchPolicy::ExploreAlternatives)
        .expect("ExploreAlternatives must succeed");
    assert!(rep_pol.branch_preserved);
    assert_eq!(rep_pol.branch_flips_detected, 0);

    // Construct a sketch whose ONLY consistent branch is flipped (y < 0 via VerticalDistance = -30
    // while starting at y = +30): ExploreAlternatives must find it AND still report
    // branch_flips_detected >= 1, branch_preserved == false vs the original y > 0 geometry!
    let mut sk_forced_flip = sk.clone();
    sk_forced_flip.add_constraint(SketchConstraint::VerticalDistance {
        id: 0,
        a: p0,
        b: p2,
        value: -30.0,
    });
    let orig_forced = sk_forced_flip.clone();
    let rep_forced = sk_forced_flip
        .solve_with_policy(BranchPolicy::ExploreAlternatives)
        .expect("ExploreAlternatives must converge to the forced flipped branch");
    assert!(
        !rep_forced.branch_preserved && rep_forced.branch_flips_detected >= 1,
        "Reflected alternative MUST be flagged as flipped vs original: {:?}",
        rep_forced
    );
    assert!(orig_forced.count_branch_flips_vs(&sk_forced_flip) >= 1);

    // Part B: Direct differential comparison between Row-Sparse Givens QR (`solve_damped_sparse_qr`)
    // and dense Householder QR (`solve_damped_dense_qr`) on an ill-conditioned 100-variable system
    // (kappa(J) ~ 1e5, where normal equations J^T J would square to kappa ~ 1e10).
    let nc = 100usize;
    let mut jac_rows: Vec<Vec<(usize, f64)>> = Vec::with_capacity(nc);
    let mut r_vec = Vec::with_capacity(nc);
    for i in 0..nc {
        let scale = if i % 2 == 0 { 1.0 } else { 1e-5 };
        if i == 0 {
            jac_rows.push(vec![(0, scale)]);
        } else {
            jac_rows.push(vec![(i - 1, -scale), (i, scale)]);
        }
        r_vec.push(((i as f64) * 0.37).sin() * scale);
    }
    let lambda = 1e-10;
    let dx_sparse =
        solve_damped_sparse_qr(nc, &jac_rows, &r_vec, lambda).expect("sparse Givens QR must solve");
    let dx_dense =
        solve_damped_dense_qr(nc, nc, &jac_rows, &r_vec, lambda).expect("dense Householder QR");
    assert_eq!(dx_sparse.len(), nc);
    assert_eq!(dx_dense.len(), nc);
    let max_diff = dx_sparse
        .iter()
        .zip(dx_dense.iter())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0_f64, f64::max);
    assert!(
        max_diff < 1e-9,
        "Row-sparse Givens QR diverged from dense Householder QR on ill-conditioned 100-var system: max_diff={max_diff:e}"
    );
}
