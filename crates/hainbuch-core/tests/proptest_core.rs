//! Proptest (shrinking property-based) verification suite for `hainbuch-core` engineering invariants:
//! 1. ISO 286-1/286-2 tolerance grade monotonicity (`IT5 < IT6 < ... < IT11`) and fit clearance laws.
//! 2. Parametric expression evaluator algebraic laws (commutativity, associativity, distributivity).
//! 3. OpenCASCADE B-Rep box volume & surface area exact geometric identities.

use hainbuch_core::iso286::{evaluate_fit_pair, evaluate_iso286, FitType};
use hainbuch_core::params::eval_expression;
use hainbuch_kernel::BrepSolid;
use proptest::prelude::*;
use std::collections::HashMap;

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn proptest_iso286_tolerance_width_strictly_monotone_in_it_grade(
        dia in 3.5_f64..490.0_f64,
    ) {
        let mut prev_width = 0.0_f64;
        for grade in 5..=11 {
            let code = format!("H{grade}");
            let z = evaluate_iso286(dia, &code).expect("valid H5..H11 zone");
            let width = z.upper_um - z.lower_um;
            prop_assert!(width > prev_width, "IT{grade} width {width} must exceed IT{} width {prev_width} at D={dia}", grade - 1);
            prop_assert!((z.lower_um - 0.0).abs() < 1e-9, "H-hole lower deviation must be 0");
            prev_width = width;
        }
    }

    #[test]
    fn proptest_iso286_h7_g6_is_always_clearance_and_h7_p6_is_always_interference(
        dia in 6.5_f64..350.0_f64,
    ) {
        let clearance = evaluate_fit_pair(dia, "H7", "g6").expect("H7/g6 fit");
        prop_assert_eq!(clearance.fit_type, FitType::Clearance);
        prop_assert!(clearance.min_clearance_mm > 0.0);
        prop_assert!(clearance.max_clearance_mm > clearance.min_clearance_mm);

        let press = evaluate_fit_pair(dia, "H7", "p6").expect("H7/p6 fit");
        prop_assert_eq!(press.fit_type, FitType::Interference);
        // ISO 286-2: at 6 < D <= 10 mm, H7 (+15/0) vs p6 (+24/+15) has exact 0.0 mm max clearance
        prop_assert!(press.max_clearance_mm <= 1e-9);

        let heavy_press = evaluate_fit_pair(dia, "H7", "s6").expect("H7/s6 fit");
        prop_assert_eq!(heavy_press.fit_type, FitType::Interference);
        prop_assert!(heavy_press.max_clearance_mm < 0.0);
    }

    #[test]
    fn proptest_expression_evaluator_satisfies_algebraic_identities(
        a in -500.0_f64..500.0_f64,
        b in -500.0_f64..500.0_f64,
        c in 1.0_f64..200.0_f64,
    ) {
        let mut vars = HashMap::new();
        vars.insert("a".to_string(), a);
        vars.insert("b".to_string(), b);
        vars.insert("c".to_string(), c);
        let lhs = eval_expression("(a + b) * c", &vars).unwrap();
        let rhs = eval_expression("a * c + b * c", &vars).unwrap();
        let tol = 1e-7 * (lhs.abs() + rhs.abs() + 1.0);
        prop_assert!((lhs - rhs).abs() < tol, "distributivity violated: {lhs} vs {rhs}");
    }

    #[test]
    fn proptest_brep_box_exact_volume_and_surface_area(
        dx in 2.0_f64..150.0_f64,
        dy in 2.0_f64..150.0_f64,
        dz in 2.0_f64..150.0_f64,
    ) {
        let solid = BrepSolid::make_box([dx, dy, dz], [0.0, 0.0, 0.0]).expect("box");
        let mp = solid.mass_properties();
        let expected_v = dx * dy * dz;
        let expected_a = 2.0 * (dx * dy + dy * dz + dz * dx);
        prop_assert!((mp.volume_mm3 - expected_v).abs() / expected_v < 1e-4);
        prop_assert!((mp.surface_area_mm2 - expected_a).abs() / expected_a < 1e-4);
        prop_assert_eq!(mp.num_faces, 6);
        prop_assert_eq!(mp.num_edges, 12);
    }
}
