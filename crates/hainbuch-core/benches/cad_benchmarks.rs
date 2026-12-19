//! Criterion statistical performance benchmark suite for `hainbuch-core`.
//!
//! Run with: `cargo bench -p hainbuch-core --bench cad_benchmarks`

use criterion::{black_box, criterion_group, criterion_main, Criterion};
use hainbuch_core::diff::diff_part_documents;
use hainbuch_core::fem_physics::{
    solve_steady_state_thermal, ThermalAnalysisInput, ThermalDirichletBc,
};
use hainbuch_core::iso286::evaluate_fit_pair;
use hainbuch_core::{PartDocument, RebuildCache};

fn bench_flange_rebuilds(c: &mut Criterion) {
    let doc = PartDocument::sample_hainbuch_flange();
    c.bench_function("flange_full_rebuild", |b| {
        b.iter(|| {
            let out = doc.rebuild(black_box(0.25));
            black_box(out.mass_props.volume_mm3)
        });
    });

    let mut cache = RebuildCache::default();
    let _ = doc.rebuild_incremental(&mut cache, 0.25);
    c.bench_function("flange_incremental_cache_hit", |b| {
        b.iter(|| {
            let out = doc.rebuild_incremental(&mut cache, black_box(0.25));
            black_box(out.mass_props.volume_mm3)
        });
    });
}

fn bench_iso286_and_diff(c: &mut Criterion) {
    c.bench_function("iso286_fit_h7_g6", |b| {
        b.iter(|| black_box(evaluate_fit_pair(black_box(42.0), "H7", "g6").unwrap()));
    });

    let doc_a = PartDocument::sample_hainbuch_flange();
    let mut doc_b = doc_a.clone();
    doc_b.name = "Variant_B".into();
    c.bench_function("cad_3d_diff_flange", |b| {
        b.iter(|| {
            black_box(diff_part_documents(
                black_box(&doc_a),
                black_box(&doc_b),
                0.35,
            ))
        });
    });
}

fn bench_sparse_ldlt_thermal(c: &mut Criterion) {
    // 6x3x3 structured Tet4 mesh (324 tets, 112 nodes)
    let (nx, ny, nz) = (6usize, 3usize, 3usize);
    let mut nodes = Vec::new();
    for k in 0..=nz {
        for j in 0..=ny {
            for i in 0..=nx {
                nodes.push([
                    100.0 * (i as f64) / (nx as f64),
                    20.0 * (j as f64) / (ny as f64),
                    20.0 * (k as f64) / (nz as f64),
                ]);
            }
        }
    }
    let idx = |i: usize, j: usize, k: usize| (k * (ny + 1) + j) * (nx + 1) + i;
    let mut tets = Vec::new();
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let n000 = idx(i, j, k);
                let n100 = idx(i + 1, j, k);
                let n110 = idx(i + 1, j + 1, k);
                let n010 = idx(i, j + 1, k);
                let n001 = idx(i, j, k + 1);
                let n101 = idx(i + 1, j, k + 1);
                let n111 = idx(i + 1, j + 1, k + 1);
                let n011 = idx(i, j + 1, k + 1);
                tets.push([n000, n100, n110, n111]);
                tets.push([n000, n110, n010, n111]);
                tets.push([n000, n010, n011, n111]);
                tets.push([n000, n011, n001, n111]);
                tets.push([n000, n001, n101, n111]);
                tets.push([n000, n101, n100, n111]);
            }
        }
    }
    let left: Vec<usize> = nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0] < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let right: Vec<usize> = nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - 100.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let input = ThermalAnalysisInput {
        nodes_mm: nodes,
        tets,
        conductivity_w_mk: 42.0,
        internal_heat_w_m3: 0.0,
        dirichlet_bcs: vec![
            ThermalDirichletBc {
                node_indices: left,
                temperature_c: 120.0,
            },
            ThermalDirichletBc {
                node_indices: right,
                temperature_c: 20.0,
            },
        ],
        convection_bcs: vec![],
        heat_flux_bcs: vec![],
    };

    c.bench_function("fem_sparse_ldlt_thermal_324tet", |b| {
        b.iter(|| black_box(solve_steady_state_thermal(black_box(&input)).unwrap()));
    });
}

criterion_group!(
    benches,
    bench_flange_rebuilds,
    bench_iso286_and_diff,
    bench_sparse_ldlt_thermal
);
criterion_main!(benches);
