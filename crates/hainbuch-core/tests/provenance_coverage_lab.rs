//! Cold External Provenance Coverage Lab
//!
//! Verifies that Priority-2 cold external B-Rep-to-mesh provenance loopholes
//! discovered on Baseline `f4c6f4f` are closed fail-closed while preserving
//! authoritative coupled provenance speed and 100% compatibility across all
//! legitimate geometries.
//!
//! # Baseline (`f4c6f4f`) Bypasses Reproduced Before Fix
//! 1. **Attack A (Missing positive-area micro-face `0 < area <= 1e-4 mm^2`)**:
//!    On a valid 20x20x20 mm block fused with a 0.008x2.0x0.008 mm micro-pin
//!    (top cap face #11 area = `6.4e-5 mm^2 <= 1e-4 mm^2`), stripping face #11's
//!    triangles was **SILENTLY ACCEPTED** on Baseline `f4c6f4f` because
//!    `area_eps = clamp(1e-6 * total_area, 1e-8, 1e-4)` exempted face #11.
//! 2. **Attack B1 (Planar exact-duplicate middle-half matching area & centroid)**:
//!    Deleting left/right quarters (`50%` uncovered) of a 20x20 mm planar face and
//!    duplicating the centered middle half 2x (exact area `400 mm^2`, centroid `(0,20,0)`)
//!    was **SILENTLY ACCEPTED** on Baseline `f4c6f4f`.
//! 3. **Attack B2a/B2b (Planar non-identical overlapping/shifted sheets)**:
//!    Covering the middle half with distinct-vertex, differently-triangulated overlapping
//!    sheets (B2a) or shifted disjoint-edge overlapping strips `[-6,4]` + `[-4,6]` (B2b,
//!    zero shared vertices/edges, exact area `400 mm^2`, centroid `(0,20,0)`) was
//!    **SILENTLY ACCEPTED** on Baseline `f4c6f4f`.
//! 4. **Attack B3a/B3b (Curved cylinder half-arc doubled / distinct-vertex overlap)**:
//!    Deleting two opposite 90-degree quadrants of a cylinder wall (`50%` uncovered)
//!    and doubling the surviving two quadrants (exact B3a or distinct-tessellation B3b)
//!    was **SILENTLY ACCEPTED** on Baseline `f4c6f4f`.
//!
//! # Baseline (`3743a17`) Targeted Bypasses Reproduced Before Priority 2B Hardening
//! 5. **Attack C1 (Planar narrow strip overlap `0.4 mm` wide = `8.0 mm^2`, `rel_area_err = 1.79e-8`)**:
//!    Two panels `[-9.8, +0.7]` and `[+0.3, +9.8]` overlapped in `[+0.3, +0.7]` strictly between
//!    the 4 fixed barycentric probes (`>= 0.225` margin) and `13x13` UV grid samples;
//!    **SILENTLY ACCEPTED** on Baseline `3743a17` -> **REJECTED** by exact 2D Sutherland-Hodgman overlap.
//! 6. **Attack C2 (Planar near-sliver overlap `0.0006 mm < min_probe_alt = 1e-3 mm`)**:
//!    Bypassed Baseline `3743a17`'s `min_probe_alt` skip -> **REJECTED** by exact 2D overlap.
//! 7. **Attack C3 (Curved cylinder narrow strip overlap `2 deg = 0.035 rad`)**:
//!    Dodged both 4-point barycentric probes and `13x13` UV grid -> **REJECTED** by exact 2D overlap.
//! 8. **Attack D1 (Planar `0.9x0.9 mm = 0.81 mm^2` sub-grid interior hole, zero overlaps)**:
//!    Dodged Baseline `3743a17`'s `13x13` UV grid and `2.5%` planar area slack -> **REJECTED** by
//!    planar boundary half-edge chain AND exact polygonal area conservation.
//! 9. **Attack D2 (Curved cylinder `1.96x1.50 mm = 2.94 mm^2 = 0.10%` sub-grid hole, zero overlaps)**:
//!    Concretely demonstrates that finite cold checks on curved faces CANNOT mathematically prove
//!    100% hole-free coverage; on Candidate, `BrepSolid::verify_mesh_provenance_trust` explicitly
//!    classifies cold external meshes as `MeshProvenanceTrust::ColdExternalHeuristic` (NEVER
//!    `AuthoritativeCoupled`, NEVER release-grade), while authoritative coupled seals reject even
//!    a 1-bit mutation or single-triangle hole immediately!
//!
//! # Candidate Mathematical Guarantees & Explicit Trust-Tier Separation
//! - **`MeshProvenanceTrust::AuthoritativeCoupled` (release-grade)**:
//!   Cryptographic FIPS 180-4 SHA-256 binding over canonical B-Rep ASCII + complete
//!   mesh geometry buffers; zero sampling boundary, O(1) ledger hit (~6.5 ms on 525-face
//!   `toplus_65_spannfutter_iso702`). Minting completeness guard rejects any face with
//!   `area > 1e-12 mm^2` that has zero triangles.
//! - **`MeshProvenanceTrust::ColdExternalHeuristic` (exploratory only, NOT release-grade)**:
//!   1. *Degenerate-face boundary*: ONLY truly degenerate OCCT faces (`area <= 1e-12 mm^2`,
//!      all boundary edges `BRep_Tool::Degenerated`, or collapsed 2D UV bbox area `<= 1e-18`)
//!      are exempted from triangle coverage. Every genuine positive-area micro-face
//!      (`> 1e-12 mm^2`, including `<= 1e-4 mm^2`) MUST have valid positive-area triangles.
//!   2. *Single-sheet 2-manifold edge topology*: Per face, every directed half-edge must
//!      occur `<= 1` time and every undirected edge `<= 2` times in BOTH vertex-index space
//!      AND `1e-7 mm`-quantized 3D coordinate space.
//!   3. *Exact 2D triangle-triangle non-overlap*: Sutherland-Hodgman convex clipping over ALL
//!      grid-adjacent triangle pairs in periodic-unwrapped natural 2D `(u, v)` space (local-origin
//!      shifted for full 53-bit `f64` precision at `750 m`) rejects positive-area overlaps at ANY
//!      scale — including narrow edge-overlap strips and near-slivers (`altitude < 1e-3 mm`).
//!   4. *Planar exact coverage*: On planar faces, every unmatched 3D boundary half-edge MUST lie
//!      on a B-Rep boundary wire (endpoints within tol; midpoint within Line/Circle chordal sag
//!      bound), closing ALL interior holes of ANY size on planar faces. For pure polygonal planar
//!      faces, zero-overlap + boundary containment + tight area conservation proves complete planar
//!      coverage up to quantization/`1e-9` slack.
//!   5. *Stratified interior B-Rep domain coverage*: A 13x13 prime offset grid across each
//!      face's UV domain tests strictly-interior B-Rep points (`inclusive_hits == 0` rejects
//!      uncovered regions; `strict_hits >= 2` rejects overlaps).
//!   6. *Honest residual boundary (curved faces, cold external ONLY)*: On curved surfaces with
//!      arbitrary chordal sag and ZERO overlapping triangles, a tiny hole smaller than `1/13` UV
//!      span and curved area slack cannot be ruled out mathematically by finite cold checks;
//!      therefore `verify_mesh_provenance_trust` strictly returns `ColdExternalHeuristic`.

use hainbuch_core::document::PartDocument;
use hainbuch_core::fem::verify_solid_mesh_exhaustive;
use hainbuch_kernel::{BrepSolid, MeshProvenanceTrust, PlaneFrame, RenderMesh, SurfaceKind};
use std::path::Path;
use std::time::Instant;

fn strip_face_triangles(mesh: &RenderMesh, target_fid: u32) -> RenderMesh {
    let mut out = mesh.clone();
    let mut new_indices = Vec::with_capacity(mesh.indices.len());
    for tri in mesh.indices.as_chunks::<3>().0 {
        let f0 = mesh.vert_face_ids[tri[0] as usize];
        if f0 != target_fid {
            new_indices.extend_from_slice(tri);
        }
    }
    out.indices = new_indices;
    out
}

fn append_vertex(mesh: &mut RenderMesh, world: [f64; 3], normal: [f32; 3], fid: u32) -> u32 {
    let idx = mesh.positions.len() as u32;
    mesh.positions
        .push([world[0] as f32, world[1] as f32, world[2] as f32]);
    if !mesh.local_positions.is_empty() {
        let ox = mesh.origin_offset_mm[0];
        let oy = mesh.origin_offset_mm[1];
        let oz = mesh.origin_offset_mm[2];
        mesh.local_positions.push([
            (world[0] - ox) as f32,
            (world[1] - oy) as f32,
            (world[2] - oz) as f32,
        ]);
    }
    mesh.normals.push(normal);
    mesh.vert_face_ids.push(fid);
    idx
}

#[test]
fn cold_external_rejects_attack_a_missing_and_partial_positive_micro_faces() {
    // Construct a valid B-Rep solid containing a genuine non-degenerate micro-face
    // with 0 < area <= 1e-4 mm^2: 20x20x20 mm base block fused with a 0.008x2.0x0.008 mm
    // micro-pin protruding 1.0 mm from the top face (top cap exact area = 6.4e-5 mm^2).
    let base = BrepSolid::make_box([20.0, 20.0, 20.0], [-10.0, 0.0, -10.0]).expect("base");
    let pin = BrepSolid::make_box([0.008, 2.0, 0.008], [-0.004, 19.0, -0.004]).expect("pin");
    let micro_solid = base.fuse(&pin).expect("fuse micro pin");
    assert!(
        micro_solid.validate_geometry_report().is_valid,
        "micro-face solid must be B-Rep valid"
    );
    let micro_mp = micro_solid.mass_properties();
    let micro_auth = micro_solid
        .tessellate_authoritative(0.05, 0.25)
        .expect("authoritative tessellation with intact micro-face must succeed");
    let micro_mesh = micro_auth.mesh();

    let micro_face = micro_mesh
        .faces
        .iter()
        .find(|f| f.area_mm2 > 1e-6 && f.area_mm2 <= 1e-4)
        .expect("Expected genuine positive-area micro-face with 1e-6 < area <= 1e-4 mm^2");
    let micro_fid = micro_face.id;
    assert!(
        (micro_face.area_mm2 - 6.4e-5).abs() < 1e-7,
        "Expected exact 6.4e-5 mm^2 micro-face, got {:.6e}",
        micro_face.area_mm2
    );

    // Positive control: intact micro-face passes BOTH authoritative and cold external verification!
    let auth_rep = micro_solid
        .verify_mesh_provenance(micro_mesh, &micro_mp)
        .expect("intact micro-face authoritative pass");
    assert!(auth_rep.used_authoritative_provenance);
    let cold_rep = verify_solid_mesh_exhaustive(&micro_solid, micro_mesh, &micro_mp)
        .expect("intact micro-face cold external pass");
    assert!(!cold_rep.used_authoritative_provenance);
    assert_eq!(cold_rep.checked_faces, micro_mp.num_faces);

    // Attack A1: Delete ALL triangles of micro-face #micro_fid (Baseline f4c6f4f SILENTLY ACCEPTED!)
    let dropped_all = strip_face_triangles(micro_mesh, micro_fid);
    assert!(
        micro_solid
            .lookup_authoritative_tessellation_provenance(&dropped_all)
            .is_none(),
        "Mutated mesh must bypass authoritative fast-path into cold external verifier"
    );
    let err_a1 = micro_solid
        .verify_mesh_provenance(&dropped_all, &micro_mp)
        .expect_err("Candidate MUST reject dropped positive-area micro-face");
    eprintln!(
        "[Attack A1 micro-face dropped] area={:.6e} mm^2 => REJECTED: {err_a1}",
        micro_face.area_mm2
    );

    // Attack A2: Keep only 1 of the 2 triangles on micro-face (50% of micro-face missing)
    let mut half_micro = micro_mesh.clone();
    let mut skipped_one = false;
    let mut kept = Vec::with_capacity(micro_mesh.indices.len());
    for tri in micro_mesh.indices.as_chunks::<3>().0 {
        if micro_mesh.vert_face_ids[tri[0] as usize] == micro_fid && !skipped_one {
            skipped_one = true;
            continue;
        }
        kept.extend_from_slice(tri);
    }
    assert!(skipped_one);
    half_micro.indices = kept;
    let err_a2 = micro_solid
        .verify_mesh_provenance(&half_micro, &micro_mp)
        .expect_err("Candidate MUST reject half-dropped micro-face");
    eprintln!("[Attack A2 micro-face 50% dropped] => REJECTED: {err_a2}");

    // Attack A3: Replace micro-face triangles with a single zero-area collinear triangle
    let mut zero_tri_micro = strip_face_triangles(micro_mesh, micro_fid);
    let z0 = append_vertex(
        &mut zero_tri_micro,
        [-0.004, 21.0, -0.004],
        [0.0, 1.0, 0.0],
        micro_fid,
    );
    let z1 = append_vertex(
        &mut zero_tri_micro,
        [0.0, 21.0, 0.0],
        [0.0, 1.0, 0.0],
        micro_fid,
    );
    let z2 = append_vertex(
        &mut zero_tri_micro,
        [0.004, 21.0, 0.004],
        [0.0, 1.0, 0.0],
        micro_fid,
    );
    zero_tri_micro.indices.extend_from_slice(&[z0, z1, z2]);
    let err_a3 = micro_solid
        .verify_mesh_provenance(&zero_tri_micro, &micro_mp)
        .expect_err("Candidate MUST reject zero-area collinear micro-face dummy triangle");
    eprintln!("[Attack A3 micro-face zero-area dummy tri] => REJECTED: {err_a3}");
}

#[test]
fn cold_external_rejects_attack_b_overlapping_and_uncovered_planar_and_curved_faces() {
    // === Planar 20x20 mm face attacks (area = 400 mm^2, centroid = (0, 20, 0)) ===
    let box_solid = BrepSolid::make_box([20.0, 20.0, 20.0], [-10.0, 0.0, -10.0]).expect("box20");
    let box_mp = box_solid.mass_properties();
    let box_mesh = box_solid.tessellate(0.25, 0.25);
    let top_face = box_mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.99)
        .expect("top face");
    let top_fid = top_face.id;
    let top_n = top_face.normal;
    let y_top = 20.0_f64;

    // Attack B1: Exact duplicated middle-half [-5, 5] x [-10, 10] (50% uncovered, exact area + centroid)
    let mut b1_mesh = strip_face_triangles(&box_mesh, top_fid);
    let v0 = append_vertex(&mut b1_mesh, [-5.0, y_top, -10.0], top_n, top_fid);
    let v1 = append_vertex(&mut b1_mesh, [-5.0, y_top, 10.0], top_n, top_fid);
    let v2 = append_vertex(&mut b1_mesh, [5.0, y_top, 10.0], top_n, top_fid);
    let v3 = append_vertex(&mut b1_mesh, [5.0, y_top, -10.0], top_n, top_fid);
    for _ in 0..2 {
        b1_mesh.indices.extend_from_slice(&[v0, v1, v2, v0, v2, v3]);
    }
    let err_b1 = box_solid
        .verify_mesh_provenance(&b1_mesh, &box_mp)
        .expect_err("Candidate MUST reject Attack B1 exact duplicate middle-half");
    eprintln!("[Attack B1 planar exact duplicate] => REJECTED: {err_b1}");

    // Attack B2a: Subdivided distinct-vertex overlapping sheet on [-5, 5] x [-10, 10]
    let mut b2a_mesh = strip_face_triangles(&box_mesh, top_fid);
    let a0 = append_vertex(&mut b2a_mesh, [-5.0, y_top, -10.0], top_n, top_fid);
    let a1 = append_vertex(&mut b2a_mesh, [-5.0, y_top, 10.0], top_n, top_fid);
    let a2 = append_vertex(&mut b2a_mesh, [5.0, y_top, 10.0], top_n, top_fid);
    let a3 = append_vertex(&mut b2a_mesh, [5.0, y_top, -10.0], top_n, top_fid);
    b2a_mesh
        .indices
        .extend_from_slice(&[a0, a1, a2, a0, a2, a3]);
    let s0 = append_vertex(&mut b2a_mesh, [-5.0, y_top, -10.0], top_n, top_fid);
    let s1 = append_vertex(&mut b2a_mesh, [-5.0, y_top, 10.0], top_n, top_fid);
    let s2 = append_vertex(&mut b2a_mesh, [5.0, y_top, 10.0], top_n, top_fid);
    let s3 = append_vertex(&mut b2a_mesh, [5.0, y_top, -10.0], top_n, top_fid);
    let sc = append_vertex(&mut b2a_mesh, [0.0, y_top, 0.0], top_n, top_fid);
    b2a_mesh
        .indices
        .extend_from_slice(&[sc, s0, s1, sc, s1, s2, sc, s2, s3, sc, s3, s0]);
    let err_b2a = box_solid
        .verify_mesh_provenance(&b2a_mesh, &box_mp)
        .expect_err(
            "Candidate MUST reject Attack B2a subdivided distinct-vertex overlapping sheet",
        );
    eprintln!("[Attack B2a planar distinct-vertex overlap] => REJECTED: {err_b2a}");

    // Attack B2b: Shifted disjoint-edge overlapping strips [-6, 4] and [-4, 6]
    // ZERO shared vertex indices, ZERO shared 3D vertex positions, ZERO shared edges,
    // exact area 400 mm^2, exact centroid (0, 20, 0), 40% of face uncovered!
    let mut b2b_mesh = strip_face_triangles(&box_mesh, top_fid);
    let l0 = append_vertex(&mut b2b_mesh, [-6.0, y_top, -10.0], top_n, top_fid);
    let l1 = append_vertex(&mut b2b_mesh, [-6.0, y_top, 10.0], top_n, top_fid);
    let l2 = append_vertex(&mut b2b_mesh, [4.0, y_top, 10.0], top_n, top_fid);
    let l3 = append_vertex(&mut b2b_mesh, [4.0, y_top, -10.0], top_n, top_fid);
    b2b_mesh
        .indices
        .extend_from_slice(&[l0, l1, l2, l0, l2, l3]);
    let r0 = append_vertex(&mut b2b_mesh, [-4.0, y_top, -10.0], top_n, top_fid);
    let r1 = append_vertex(&mut b2b_mesh, [-4.0, y_top, 10.0], top_n, top_fid);
    let r2 = append_vertex(&mut b2b_mesh, [6.0, y_top, 10.0], top_n, top_fid);
    let r3 = append_vertex(&mut b2b_mesh, [6.0, y_top, -10.0], top_n, top_fid);
    b2b_mesh
        .indices
        .extend_from_slice(&[r0, r1, r2, r0, r2, r3]);
    let err_b2b = box_solid
        .verify_mesh_provenance(&b2b_mesh, &box_mp)
        .expect_err("Candidate MUST reject Attack B2b shifted disjoint-edge overlapping strips");
    eprintln!("[Attack B2b planar shifted disjoint-edge overlap] => REJECTED: {err_b2b}");

    // Attack B2c: Sub-grid localized overlapping sliver (0.5 mm wide < 20/13 = 1.54 mm grid cell)
    // compensating for two 0.25 mm missing strips on left/right edges!
    // Tests that the 4-point-per-triangle overlap probe catches localized overlaps smaller than UV grid spacing.
    let mut b2c_mesh = strip_face_triangles(&box_mesh, top_fid);
    let m0 = append_vertex(&mut b2c_mesh, [-9.75, y_top, -10.0], top_n, top_fid);
    let m1 = append_vertex(&mut b2c_mesh, [-9.75, y_top, 10.0], top_n, top_fid);
    let m2 = append_vertex(&mut b2c_mesh, [9.75, y_top, 10.0], top_n, top_fid);
    let m3 = append_vertex(&mut b2c_mesh, [9.75, y_top, -10.0], top_n, top_fid);
    b2c_mesh
        .indices
        .extend_from_slice(&[m0, m1, m2, m0, m2, m3]);
    // Overlapping 0.5 mm wide strip centered at x=0 (exact area +10 mm^2 -> total 400 mm^2, centroid (0,20,0))
    let o0 = append_vertex(&mut b2c_mesh, [-0.25, y_top, -10.0], top_n, top_fid);
    let o1 = append_vertex(&mut b2c_mesh, [-0.25, y_top, 10.0], top_n, top_fid);
    let o2 = append_vertex(&mut b2c_mesh, [0.25, y_top, 10.0], top_n, top_fid);
    let o3 = append_vertex(&mut b2c_mesh, [0.25, y_top, -10.0], top_n, top_fid);
    b2c_mesh
        .indices
        .extend_from_slice(&[o0, o1, o2, o0, o2, o3]);
    let err_b2c = box_solid
        .verify_mesh_provenance(&b2c_mesh, &box_mp)
        .expect_err("Candidate MUST reject Attack B2c sub-grid localized overlapping strip");
    eprintln!("[Attack B2c planar sub-grid overlap] => REJECTED: {err_b2c}");

    // === Curved cylinder wall attacks ===
    let cyl_solid =
        BrepSolid::make_cylinder(15.0, 30.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
    let cyl_mp = cyl_solid.mass_properties();
    let cyl_mesh = cyl_solid.tessellate(0.15, 0.15);
    let cyl_face = cyl_mesh
        .faces
        .iter()
        .find(|f| f.surface_type == SurfaceKind::Cylinder)
        .expect("cyl face");
    let cyl_fid = cyl_face.id;

    // Attack B3a: Delete 2 opposite 90-deg quadrants, double surviving 2 quadrants identically
    let mut b3a_mesh = strip_face_triangles(&cyl_mesh, cyl_fid);
    for tri in cyl_mesh.indices.as_chunks::<3>().0 {
        if cyl_mesh.vert_face_ids[tri[0] as usize] != cyl_fid {
            continue;
        }
        let p0 = cyl_mesh.world_position_f64(tri[0] as usize).expect("p0");
        let p1 = cyl_mesh.world_position_f64(tri[1] as usize).expect("p1");
        let p2 = cyl_mesh.world_position_f64(tri[2] as usize).expect("p2");
        let cx = (p0[0] + p1[0] + p2[0]) / 3.0;
        let cz = (p0[2] + p1[2] + p2[2]) / 3.0;
        if cx * cz >= 0.0 {
            b3a_mesh.indices.extend_from_slice(tri);
            b3a_mesh.indices.extend_from_slice(tri);
        }
    }
    let err_b3a = cyl_solid
        .verify_mesh_provenance(&b3a_mesh, &cyl_mp)
        .expect_err("Candidate MUST reject Attack B3a cylinder half-arc doubled");
    eprintln!("[Attack B3a cylinder exact doubled half-arc] => REJECTED: {err_b3a}");

    // Attack B3b: Cylinder half-arc overlapped with two distinct-vertex, differently-subdivided sheets
    let mut b3b_mesh = strip_face_triangles(&cyl_mesh, cyl_fid);
    let radius = 15.0_f64;
    let height = 30.0_f64;
    for &(n_theta, n_z) in &[(12usize, 1usize), (15usize, 2usize)] {
        for &arc_start in &[0.0_f64, std::f64::consts::PI] {
            let arc_len = std::f64::consts::FRAC_PI_2;
            let mut grid = vec![vec![0u32; n_z + 1]; n_theta + 1];
            for (it, row) in grid.iter_mut().enumerate() {
                let th = arc_start + arc_len * (it as f64) / (n_theta as f64);
                let (ct, st) = (th.cos(), th.sin());
                for (iz, slot) in row.iter_mut().enumerate() {
                    let y = height * (iz as f64) / (n_z as f64);
                    *slot = append_vertex(
                        &mut b3b_mesh,
                        [radius * ct, y, radius * st],
                        [ct as f32, 0.0, st as f32],
                        cyl_fid,
                    );
                }
            }
            for it in 0..n_theta {
                for iz in 0..n_z {
                    let v00 = grid[it][iz];
                    let v10 = grid[it + 1][iz];
                    let v11 = grid[it + 1][iz + 1];
                    let v01 = grid[it][iz + 1];
                    b3b_mesh
                        .indices
                        .extend_from_slice(&[v00, v01, v11, v00, v11, v10]);
                }
            }
        }
    }
    let err_b3b = cyl_solid
        .verify_mesh_provenance(&b3b_mesh, &cyl_mp)
        .expect_err(
            "Candidate MUST reject Attack B3b cylinder distinct-vertex overlapping half-arc",
        );
    eprintln!("[Attack B3b cylinder distinct-vertex overlapping half-arc] => REJECTED: {err_b3b}");

    // Attack B4: Pure uncovered regions on curved cylinder WITHOUT ANY overlap!
    // Delete two symmetric opposite 36-deg strips (20% missing total -> 80% area remaining,
    // inside curved [70%, 115%] area tolerance, exact same centroid, zero duplicate edges, zero overlaps).
    // Specifically verifies the 13x13 stratified interior B-Rep UV domain check (inclusive_hits == 0)!
    let mut b4_mesh = strip_face_triangles(&cyl_mesh, cyl_fid);
    for tri in cyl_mesh.indices.as_chunks::<3>().0 {
        if cyl_mesh.vert_face_ids[tri[0] as usize] != cyl_fid {
            continue;
        }
        let p0 = cyl_mesh.world_position_f64(tri[0] as usize).expect("p0");
        let p1 = cyl_mesh.world_position_f64(tri[1] as usize).expect("p1");
        let p2 = cyl_mesh.world_position_f64(tri[2] as usize).expect("p2");
        let cx = (p0[0] + p1[0] + p2[0]) / 3.0;
        let cz = (p0[2] + p1[2] + p2[2]) / 3.0;
        let ang = cz.atan2(cx).rem_euclid(std::f64::consts::PI);
        // Drop angular band [0.40*pi, 0.60*pi] on both opposite sides (20% total)
        if !(0.40 * std::f64::consts::PI..=0.60 * std::f64::consts::PI).contains(&ang) {
            b4_mesh.indices.extend_from_slice(tri);
        }
    }
    let err_b4 = cyl_solid
        .verify_mesh_provenance(&b4_mesh, &cyl_mp)
        .expect_err(
        "Candidate MUST reject Attack B4 symmetric 20% uncovered cylinder strips with zero overlap",
    );
    eprintln!("[Attack B4 cylinder pure uncovered strips, zero overlap] => REJECTED: {err_b4}");
}

#[test]
fn positive_controls_degenerate_poles_curved_floating_origin_and_hainbuch_parts() {
    // === 1. Genuine OCCT degenerate pole/apex geometries ===
    // 1a. Sharp cone apex (revolving right triangle with apex on axis -> degenerate OCCT apex edge!)
    let sharp_cone = BrepSolid::revolve_polygon(
        PlaneFrame::front(),
        &[[0.0, 0.0], [15.0, 0.0], [0.0, 30.0]],
        [0.0; 3],
        [0.0, 1.0, 0.0],
        360.0,
    )
    .expect("sharp cone");
    assert!(sharp_cone.validate_geometry_report().is_valid);
    let sharp_cone_mp = sharp_cone.mass_properties();
    let sharp_cone_auth = sharp_cone
        .tessellate_authoritative(0.2, 0.25)
        .expect("sharp cone authoritative");
    assert!(
        sharp_cone_auth
            .mesh()
            .faces
            .iter()
            .any(|f| f.surface_type == SurfaceKind::Cone),
        "Expected analytical Cone face on sharp cone"
    );
    let sc_a = sharp_cone
        .verify_mesh_provenance(sharp_cone_auth.mesh(), &sharp_cone_mp)
        .expect("sharp cone auth");
    assert!(sc_a.used_authoritative_provenance);
    let sc_c = verify_solid_mesh_exhaustive(&sharp_cone, sharp_cone_auth.mesh(), &sharp_cone_mp)
        .expect("sharp cone cold external");
    assert!(!sc_c.used_authoritative_provenance);
    assert_eq!(sc_c.checked_faces, sharp_cone_mp.num_faces);
    eprintln!(
        "[Pos Sharp Cone Apex] faces={} tris={} max_v_err={:.3e} mm => PASS",
        sc_c.checked_faces, sc_c.checked_triangles, sc_c.max_vertex_error_mm
    );

    // 1b. Double-cone spindle (TWO sharp degenerate OCCT apex poles on opposite ends!)
    let double_cone = BrepSolid::revolve_polygon(
        PlaneFrame::front(),
        &[[0.0, -15.0], [15.0, 0.0], [0.0, 15.0]],
        [0.0; 3],
        [0.0, 1.0, 0.0],
        360.0,
    )
    .expect("double cone");
    assert!(double_cone.validate_geometry_report().is_valid);
    let dc_mp = double_cone.mass_properties();
    let dc_auth = double_cone
        .tessellate_authoritative(0.2, 0.25)
        .expect("double cone auth");
    let dc_a = double_cone
        .verify_mesh_provenance(dc_auth.mesh(), &dc_mp)
        .expect("double cone auth verify");
    assert!(dc_a.used_authoritative_provenance);
    let dc_c = verify_solid_mesh_exhaustive(&double_cone, dc_auth.mesh(), &dc_mp)
        .expect("double cone cold external");
    assert!(!dc_c.used_authoritative_provenance);
    assert_eq!(dc_c.checked_faces, dc_mp.num_faces);
    eprintln!(
        "[Pos Double-Cone Two Degenerate Apexes] faces={} tris={} max_v_err={:.3e} mm => PASS",
        dc_c.checked_faces, dc_c.checked_triangles, dc_c.max_vertex_error_mm
    );

    // 1c. Analytical OCCT Sphere faces (all-12-edges filleted cube -> 8 analytical Sphere corner faces)
    let cube20 = BrepSolid::make_box([20.0, 20.0, 20.0], [-10.0, -10.0, -10.0]).expect("cube20");
    let all_cube_edges: Vec<u32> = cube20
        .tessellate(0.5, 0.35)
        .edges
        .iter()
        .map(|e| e.id)
        .collect();
    let rounded_cube = cube20.fillet(&all_cube_edges, 4.0).expect("rounded cube");
    assert!(rounded_cube.validate_geometry_report().is_valid);
    let rc_mp = rounded_cube.mass_properties();
    let rc_auth = rounded_cube
        .tessellate_authoritative(0.2, 0.25)
        .expect("rounded cube auth");
    let sphere_face_count = rc_auth
        .mesh()
        .faces
        .iter()
        .filter(|f| f.surface_type == SurfaceKind::Sphere)
        .count();
    assert!(
        sphere_face_count >= 8,
        "Expected >= 8 analytical Sphere faces on rounded cube, got {sphere_face_count}"
    );
    let rc_a = rounded_cube
        .verify_mesh_provenance(rc_auth.mesh(), &rc_mp)
        .expect("rounded cube auth verify");
    assert!(rc_a.used_authoritative_provenance);
    let rc_c = verify_solid_mesh_exhaustive(&rounded_cube, rc_auth.mesh(), &rc_mp)
        .expect("rounded cube cold external");
    assert!(!rc_c.used_authoritative_provenance);
    assert_eq!(rc_c.checked_faces, rc_mp.num_faces);
    eprintln!(
        "[Pos Analytical Sphere Faces (Rounded Cube)] faces={} (sphere_faces={sphere_face_count}) tris={} max_v_err={:.3e} mm => PASS",
        rc_c.checked_faces, rc_c.checked_triangles, rc_c.max_vertex_error_mm
    );

    // 1d. Full 1-face OCCT Sphere with genuine north & south degenerate pole edges (canonical OCCT B-Rep)
    let full_sphere_brep = "\
DBRep_DrawableShape

CASCADE Topology V1, (c) Matra-Datavision
Locations 0
Curve2ds 4
1 0 0 0 1
1 0 1.5707963267948966 1 0
1 0 -1.5707963267948966 1 0
1 6.283185307179586 0 0 1
Curves 1
2 0 0 0 0 -1 0 1 0 0 0 0 1 15
Polygon3D 0
PolygonOnTriangulations 0
Surfaces 1
4 0 0 0 0 0 1 1 0 0 0 1 0 15
Triangulations 0

TShapes 9
Ve
1e-07
0 0 15
0 0

0101101
*
Ve
1e-07
0 0 -15
0 0

0101101
*
Ed
 1e-07 1 1 0
1  1 0 -1.5707963267948966 1.5707963267948966
3  4 1 1 0 -1.5707963267948966 1.5707963267948966
0

0101000
+8 0 -9 0 *
Ed
 1e-07 1 1 1
2  2 1 0 0 6.283185307179586
0

0101000
+9 0 -9 0 *
Ed
 1e-07 1 1 1
2  3 1 0 0 6.283185307179586
0

0101000
+8 0 -8 0 *
Wi

0101100
+5 0 +7 0 -6 0 -7 0 *
Fa
0  1e-07 1 0

0101000
+4 0 *
Sh

0101100
+3 0 *
So

0100000
+2 0 *

+1 0
";
    let tmp_sphere = std::env::temp_dir().join("hainbuch_prov_coverage_full_sphere.brep");
    std::fs::write(&tmp_sphere, full_sphere_brep).expect("write temp sphere brep");
    let full_sphere = BrepSolid::import_brep(&tmp_sphere).expect("import full OCCT sphere B-Rep");
    let _ = std::fs::remove_file(&tmp_sphere);
    assert!(
        full_sphere.validate_geometry_report().is_valid,
        "Full OCCT sphere with north & south degenerate poles must be B-Rep valid"
    );
    let fs_mp = full_sphere.mass_properties();
    assert_eq!(
        fs_mp.num_faces, 1,
        "Full sphere must have 1 closed spherical face"
    );
    let fs_auth = full_sphere
        .tessellate_authoritative(0.2, 0.25)
        .expect("full sphere authoritative tessellation");
    assert_eq!(fs_auth.mesh().faces[0].surface_type, SurfaceKind::Sphere);
    let fs_a = full_sphere
        .verify_mesh_provenance(fs_auth.mesh(), &fs_mp)
        .expect("full sphere auth verify");
    assert!(fs_a.used_authoritative_provenance);
    let fs_c = verify_solid_mesh_exhaustive(&full_sphere, fs_auth.mesh(), &fs_mp)
        .expect("full sphere cold external verify");
    assert!(!fs_c.used_authoritative_provenance);
    assert_eq!(fs_c.checked_faces, 1);
    eprintln!(
        "[Pos Full OCCT Sphere w/ Degenerate Poles] faces={} tris={} area={:.2} mm^2 max_v_err={:.3e} mm => PASS",
        fs_c.checked_faces, fs_c.checked_triangles, fs_mp.surface_area_mm2, fs_c.max_vertex_error_mm
    );

    // === 2. Curved surfaces: filleted block + revolved cylinder/cone/torus mandrel ===
    let curved_box = BrepSolid::make_box([40.0, 30.0, 40.0], [0.0; 3]).expect("curved_box");
    let edges4: Vec<u32> = curved_box
        .tessellate(0.5, 0.35)
        .edges
        .iter()
        .take(4)
        .map(|e| e.id)
        .collect();
    let filleted = curved_box.fillet(&edges4, 3.0).expect("fillet");
    let filleted_auth = filleted
        .tessellate_authoritative(0.2, 0.25)
        .expect("fillet auth");
    let filleted_mp = filleted.mass_properties();
    let f_ex = verify_solid_mesh_exhaustive(&filleted, filleted_auth.mesh(), &filleted_mp)
        .expect("filleted block cold external");
    assert_eq!(f_ex.checked_faces, filleted_mp.num_faces);

    let cone_profile = vec![
        [10.0, 0.0],
        [28.0, 0.0],
        [28.0, 12.0],
        [18.0, 36.0],
        [10.0, 36.0],
    ];
    let cone_base = BrepSolid::revolve_polygon(
        PlaneFrame::front(),
        &cone_profile,
        [0.0; 3],
        [0.0, 1.0, 0.0],
        360.0,
    )
    .expect("revolve cone");
    let circ_edge: Vec<u32> = cone_base
        .tessellate(0.2, 0.25)
        .edges
        .iter()
        .filter(|e| e.is_circular && e.radius_mm > 20.0)
        .take(1)
        .map(|e| e.id)
        .collect();
    let cone_torus = cone_base.fillet(&circ_edge, 2.0).expect("torus fillet");
    let cone_auth = cone_torus
        .tessellate_authoritative(0.2, 0.25)
        .expect("cone_torus auth");
    let cone_mp = cone_torus.mass_properties();
    assert!(cone_auth
        .mesh()
        .faces
        .iter()
        .any(|f| f.surface_type == SurfaceKind::Cylinder));
    assert!(cone_auth
        .mesh()
        .faces
        .iter()
        .any(|f| f.surface_type == SurfaceKind::Cone));
    assert!(cone_auth
        .mesh()
        .faces
        .iter()
        .any(|f| f.surface_type == SurfaceKind::Torus));
    let ct_a = cone_torus
        .verify_mesh_provenance(cone_auth.mesh(), &cone_mp)
        .expect("cone_torus auth verify");
    assert!(ct_a.used_authoritative_provenance);
    let ct_c = verify_solid_mesh_exhaustive(&cone_torus, cone_auth.mesh(), &cone_mp)
        .expect("cone_torus cold external");
    assert_eq!(ct_c.checked_faces, cone_mp.num_faces);
    eprintln!(
        "[Pos Curved] filleted={} faces ({} tris) | cyl+cone+torus={} faces ({} tris) => PASS",
        f_ex.checked_faces, f_ex.checked_triangles, ct_c.checked_faces, ct_c.checked_triangles
    );

    // === 3. Floating-origin exact f64 shift: 0 m, 250 m, 750 m ===
    for &offset_mm in &[0.0_f64, 250_000.0_f64, 750_000.0_f64] {
        let bx = BrepSolid::make_box([40.0, 20.0, 40.0], [offset_mm, 0.0, 0.0]).expect("box");
        let cyl =
            BrepSolid::make_cylinder(8.0, 28.0, [offset_mm + 20.0, -4.0, 20.0], [0.0, 1.0, 0.0])
                .expect("cyl");
        let solid = bx.cut(&cyl).expect("cut");
        let mesh = solid.tessellate(0.25, 0.30);
        let mp = solid.mass_properties();
        let t_a = Instant::now();
        let auth_rep = solid
            .verify_mesh_provenance(&mesh, &mp)
            .expect("floating-origin auth");
        let a_ms = t_a.elapsed().as_secs_f64() * 1000.0;
        assert!(auth_rep.used_authoritative_provenance);
        let t_c = Instant::now();
        let cold_rep = verify_solid_mesh_exhaustive(&solid, &mesh, &mp)
            .expect("floating-origin cold external");
        let c_ms = t_c.elapsed().as_secs_f64() * 1000.0;
        assert!(!cold_rep.used_authoritative_provenance);
        assert_eq!(cold_rep.checked_faces, mp.num_faces);
        eprintln!(
            "[Pos FloatingOrigin] offset={:.0} m | faces={} tris={} | auth={a_ms:.3} ms | cold={c_ms:.3} ms | max_v_err={:.3e} mm",
            offset_mm / 1000.0,
            cold_rep.checked_faces,
            cold_rep.checked_triangles,
            cold_rep.max_vertex_error_mm
        );
    }

    // === 4. Realistic Hainbuch Parts: 116-face multi-hole flange, DN110, 525-face TOPlus 65 ===
    // 4a. 116-face precision multi-hole flange (10x11 = 110 through-holes)
    let plate116 = BrepSolid::make_box([120.0, 60.0, 120.0], [-60.0, 0.0, -60.0]).expect("plate");
    let mut holes116 = Vec::with_capacity(110);
    for ix in 0..10 {
        for iz in 0..11 {
            let x = -45.0 + (ix as f64) * 10.0;
            let z = -50.0 + (iz as f64) * 10.0;
            holes116.push(
                BrepSolid::make_cylinder(2.2, 70.0, [x, -5.0, z], [0.0, 1.0, 0.0]).expect("hole"),
            );
        }
    }
    let hole_refs: Vec<&BrepSolid> = holes116.iter().collect();
    let flange116 = plate116.cut_many(&hole_refs).expect("116-face flange");
    let flange116_mesh = flange116.tessellate(0.5, 0.35);
    let flange116_mp = flange116.mass_properties();
    assert_eq!(flange116_mp.num_faces, 116);
    let t_116_a = Instant::now();
    let r_116_a = flange116
        .verify_mesh_provenance(&flange116_mesh, &flange116_mp)
        .expect("116-face auth");
    let ms_116_a = t_116_a.elapsed().as_secs_f64() * 1000.0;
    assert!(r_116_a.used_authoritative_provenance);
    let t_116_c = Instant::now();
    let r_116_c = verify_solid_mesh_exhaustive(&flange116, &flange116_mesh, &flange116_mp)
        .expect("116-face cold external");
    let ms_116_c = t_116_c.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(r_116_c.checked_faces, 116);

    // 4b. Hainbuch_Spannflansch_DN110
    let flange_doc = PartDocument::sample_hainbuch_flange();
    let flange_build = flange_doc.rebuild(0.25);
    let flange_solid = flange_build.solid.as_ref().expect("DN110 solid");
    let t_dn_a = Instant::now();
    let r_dn_a = flange_solid
        .verify_mesh_provenance(&flange_build.mesh, &flange_build.mass_props)
        .expect("DN110 auth");
    let ms_dn_a = t_dn_a.elapsed().as_secs_f64() * 1000.0;
    assert!(r_dn_a.used_authoritative_provenance);
    let t_dn_c = Instant::now();
    let r_dn_c =
        verify_solid_mesh_exhaustive(flange_solid, &flange_build.mesh, &flange_build.mass_props)
            .expect("DN110 cold external");
    let ms_dn_c = t_dn_c.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(r_dn_c.checked_faces, flange_build.mass_props.num_faces);

    // 4c. examples/toplus_65_spannfutter_iso702.hcad (525 faces!)
    let workspace_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("workspace root");
    let toplus_doc = PartDocument::load_from_file(
        &workspace_root.join("examples/toplus_65_spannfutter_iso702.hcad"),
    )
    .expect("load toplus_65_spannfutter_iso702.hcad");
    let toplus_build = toplus_doc.rebuild(0.25);
    let toplus_solid = toplus_build.solid.as_ref().expect("TOPlus 65 solid");
    assert!(toplus_build.mass_props.num_faces >= 500);
    let t_tp_a = Instant::now();
    let r_tp_a = toplus_solid
        .verify_mesh_provenance(&toplus_build.mesh, &toplus_build.mass_props)
        .expect("TOPlus 65 auth");
    let ms_tp_a = t_tp_a.elapsed().as_secs_f64() * 1000.0;
    assert!(r_tp_a.used_authoritative_provenance);
    let t_tp_c = Instant::now();
    let r_tp_c =
        verify_solid_mesh_exhaustive(toplus_solid, &toplus_build.mesh, &toplus_build.mass_props)
            .expect("TOPlus 65 cold external");
    let ms_tp_c = t_tp_c.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(r_tp_c.checked_faces, toplus_build.mass_props.num_faces);

    eprintln!(
        "[Pos Hainbuch Timings] 116-face ({} faces, {} tris): auth={ms_116_a:.3}ms cold={ms_116_c:.3}ms | DN110 ({} faces, {} tris): auth={ms_dn_a:.3}ms cold={ms_dn_c:.3}ms | TOPlus65 ({} faces, {} tris): auth={ms_tp_a:.3}ms cold={ms_tp_c:.3}ms",
        r_116_c.checked_faces,
        r_116_c.checked_triangles,
        r_dn_c.checked_faces,
        r_dn_c.checked_triangles,
        r_tp_c.checked_faces,
        r_tp_c.checked_triangles
    );
}

#[test]
fn cold_external_closes_narrow_sliver_overlaps_and_planar_subgrid_holes() {
    // === Planar 20x20x20 box ===
    let box_solid = BrepSolid::make_box([20.0, 20.0, 20.0], [-10.0, 0.0, -10.0]).expect("box20");
    let box_mp = box_solid.mass_properties();
    let box_mesh = box_solid.tessellate(0.25, 0.25);
    let top_face = box_mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.99)
        .expect("top face");
    let top_fid = top_face.id;
    let top_n = top_face.normal;
    let y_top = 20.0_f64;

    // Attack C1: Planar narrow strip overlap [+0.3, +0.7] x [-10, 10] (0.4 mm wide = 8 mm^2,
    // exact area 400.0 mm^2, bypassed Baseline 3743a17's 4-pt barycentric + 13x13 UV grid!)
    let mut c1 = strip_face_triangles(&box_mesh, top_fid);
    let l0 = append_vertex(&mut c1, [-9.8, y_top, -10.0], top_n, top_fid);
    let l1 = append_vertex(&mut c1, [-9.8, y_top, 10.0], top_n, top_fid);
    let l2 = append_vertex(&mut c1, [0.7, y_top, 10.0], top_n, top_fid);
    let l3 = append_vertex(&mut c1, [0.7, y_top, -10.0], top_n, top_fid);
    let r0 = append_vertex(&mut c1, [0.3, y_top, -10.0], top_n, top_fid);
    let r1 = append_vertex(&mut c1, [0.3, y_top, 10.0], top_n, top_fid);
    let r2 = append_vertex(&mut c1, [9.8, y_top, 10.0], top_n, top_fid);
    let r3 = append_vertex(&mut c1, [9.8, y_top, -10.0], top_n, top_fid);
    c1.indices
        .extend_from_slice(&[l0, l1, l2, l0, l2, l3, r0, r1, r2, r0, r2, r3]);
    let err_c1 = verify_solid_mesh_exhaustive(&box_solid, &c1, &box_mp)
        .expect_err("Candidate MUST reject Attack C1 planar narrow strip overlap");
    assert!(box_solid.verify_mesh_provenance_trust(&c1, None).is_err());
    eprintln!("[Attack C1 planar narrow strip overlap 0.4mm] => REJECTED: {err_c1}");

    // Attack C2: Planar near-sliver overlap (width = 0.0006 mm < min_probe_alt 1e-3 mm,
    // bypassed Baseline 3743a17!)
    let mut c2 = box_mesh.clone();
    let s0 = append_vertex(&mut c2, [0.5000, y_top, -10.0], top_n, top_fid);
    let s1 = append_vertex(&mut c2, [0.5000, y_top, 10.0], top_n, top_fid);
    let s2 = append_vertex(&mut c2, [0.5006, y_top, 10.0], top_n, top_fid);
    let s3 = append_vertex(&mut c2, [0.5006, y_top, -10.0], top_n, top_fid);
    c2.indices.extend_from_slice(&[s0, s1, s2, s0, s2, s3]);
    let err_c2 = verify_solid_mesh_exhaustive(&box_solid, &c2, &box_mp)
        .expect_err("Candidate MUST reject Attack C2 planar near-sliver overlap");
    assert!(box_solid.verify_mesh_provenance_trust(&c2, None).is_err());
    eprintln!("[Attack C2 planar near-sliver overlap 0.0006mm] => REJECTED: {err_c2}");

    // Attack D1: Planar sub-grid small interior hole [+0.3, +1.2]^2 (0.81 mm^2 = 0.20%, zero overlap,
    // bypassed Baseline 3743a17!)
    let mut d1 = strip_face_triangles(&box_mesh, top_fid);
    let xs = [-10.0, 0.3, 1.2, 10.0];
    let zs = [-10.0, 0.3, 1.2, 10.0];
    let mut grid = vec![vec![0u32; zs.len()]; xs.len()];
    for (ix, &x) in xs.iter().enumerate() {
        for (iz, &z) in zs.iter().enumerate() {
            grid[ix][iz] = append_vertex(&mut d1, [x, y_top, z], top_n, top_fid);
        }
    }
    for ix in 0..3 {
        for iz in 0..3 {
            if ix == 1 && iz == 1 {
                continue;
            }
            let v00 = grid[ix][iz];
            let v01 = grid[ix][iz + 1];
            let v11 = grid[ix + 1][iz + 1];
            let v10 = grid[ix + 1][iz];
            d1.indices
                .extend_from_slice(&[v00, v01, v11, v00, v11, v10]);
        }
    }
    let err_d1 = verify_solid_mesh_exhaustive(&box_solid, &d1, &box_mp)
        .expect_err("Candidate MUST reject Attack D1 planar sub-grid interior hole");
    assert!(box_solid.verify_mesh_provenance_trust(&d1, None).is_err());
    eprintln!("[Attack D1 planar 0.9x0.9mm sub-grid hole] => REJECTED: {err_d1}");

    // Attack D1b: Planar polygonal outer boundary shrunk inward by 0.005 mm (< eff_vertex_tol 0.034 mm,
    // zero overlaps -> closed by exact planar polygonal area conservation!)
    let mut d1b = strip_face_triangles(&box_mesh, top_fid);
    let p0 = append_vertex(&mut d1b, [-9.995, y_top, -9.995], top_n, top_fid);
    let p1 = append_vertex(&mut d1b, [-9.995, y_top, 9.995], top_n, top_fid);
    let p2 = append_vertex(&mut d1b, [9.995, y_top, 9.995], top_n, top_fid);
    let p3 = append_vertex(&mut d1b, [9.995, y_top, -9.995], top_n, top_fid);
    d1b.indices.extend_from_slice(&[p0, p1, p2, p0, p2, p3]);
    let err_d1b = verify_solid_mesh_exhaustive(&box_solid, &d1b, &box_mp).expect_err(
        "Candidate MUST reject Attack D1b polygonal shrink via exact area conservation",
    );
    assert!(box_solid.verify_mesh_provenance_trust(&d1b, None).is_err());
    eprintln!("[Attack D1b planar polygonal 0.005mm shrink] => REJECTED: {err_d1b}");

    // === Curved cylinder R=15, H=30 ===
    let cyl_solid =
        BrepSolid::make_cylinder(15.0, 30.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
    let cyl_mp = cyl_solid.mass_properties();
    let cyl_mesh = cyl_solid.tessellate(0.15, 0.15);
    let cyl_face = cyl_mesh
        .faces
        .iter()
        .find(|f| f.surface_type == SurfaceKind::Cylinder)
        .expect("cyl face");
    let cyl_fid = cyl_face.id;
    let radius = 15.0_f64;
    let height = 30.0_f64;

    // Attack C3: Curved cylinder narrow strip overlap (2 deg = 0.035 rad, bypassed Baseline 3743a17!)
    let mut c3 = strip_face_triangles(&cyl_mesh, cyl_fid);
    let n_u = 24usize;
    let n_v = 2usize;
    let du = 2.0 * std::f64::consts::PI / (n_u as f64);
    for iu in 0..n_u {
        let mut th0 = (iu as f64) * du;
        let th1 = ((iu + 1) as f64) * du;
        if iu == 12 {
            th0 -= 0.035;
        }
        let mut panel = vec![vec![0u32; n_v + 1]; 2];
        for (k, &th) in [th0, th1].iter().enumerate() {
            let (ct, st) = (th.cos(), th.sin());
            for (iv, slot) in panel[k].iter_mut().enumerate() {
                let y = height * (iv as f64) / (n_v as f64);
                *slot = append_vertex(
                    &mut c3,
                    [radius * ct, y, radius * st],
                    [ct as f32, 0.0, st as f32],
                    cyl_fid,
                );
            }
        }
        for iv in 0..n_v {
            let v00 = panel[0][iv];
            let v10 = panel[1][iv];
            let v11 = panel[1][iv + 1];
            let v01 = panel[0][iv + 1];
            c3.indices
                .extend_from_slice(&[v00, v01, v11, v00, v11, v10]);
        }
    }
    let err_c3 = verify_solid_mesh_exhaustive(&cyl_solid, &c3, &cyl_mp)
        .expect_err("Candidate MUST reject Attack C3 curved cylinder narrow strip overlap");
    assert!(cyl_solid.verify_mesh_provenance_trust(&c3, None).is_err());
    eprintln!("[Attack C3 cylinder narrow strip overlap 2deg] => REJECTED: {err_c3}");

    // Attack C4: Curved cylinder near-sliver overlap (arc width 0.0006 mm < 1e-3 mm)
    let mut c4 = cyl_mesh.clone();
    let dth_sliver = 0.0006 / radius;
    let th_a = 3.25_f64;
    let th_b = th_a + dth_sliver;
    let cs0 = append_vertex(
        &mut c4,
        [radius * th_a.cos(), 0.0, radius * th_a.sin()],
        [th_a.cos() as f32, 0.0, th_a.sin() as f32],
        cyl_fid,
    );
    let cs1 = append_vertex(
        &mut c4,
        [radius * th_a.cos(), height, radius * th_a.sin()],
        [th_a.cos() as f32, 0.0, th_a.sin() as f32],
        cyl_fid,
    );
    let cs2 = append_vertex(
        &mut c4,
        [radius * th_b.cos(), height, radius * th_b.sin()],
        [th_b.cos() as f32, 0.0, th_b.sin() as f32],
        cyl_fid,
    );
    let cs3 = append_vertex(
        &mut c4,
        [radius * th_b.cos(), 0.0, radius * th_b.sin()],
        [th_b.cos() as f32, 0.0, th_b.sin() as f32],
        cyl_fid,
    );
    c4.indices
        .extend_from_slice(&[cs0, cs1, cs2, cs0, cs2, cs3]);
    let err_c4 = verify_solid_mesh_exhaustive(&cyl_solid, &c4, &cyl_mp)
        .expect_err("Candidate MUST reject Attack C4 curved cylinder near-sliver overlap");
    assert!(cyl_solid.verify_mesh_provenance_trust(&c4, None).is_err());
    eprintln!("[Attack C4 cylinder near-sliver overlap 0.0006mm] => REJECTED: {err_c4}");

    // Attack D1c: Planar curved-edge circular top cap of cylinder with a tiny interior pinhole!
    // Triangulate the circular cap (R=15) cleanly with a center vertex + inner ring (r=4) + outer
    // ring (r=15, 48 segments) and remove ONE interior triangle inside the r=4 disc (area ~1.0 mm^2
    // = 0.14% of 706.86 mm^2, zero overlaps -> closed by planar boundary half-edge chain!).
    let cap_face = cyl_mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.99)
        .expect("cyl top cap");
    let cap_fid = cap_face.id;
    let cap_n = cap_face.normal;
    let build_cap_mesh = |skip_interior_hole: bool| -> RenderMesh {
        let mut m = strip_face_triangles(&cyl_mesh, cap_fid);
        let n_seg = 48usize;
        let center_v = append_vertex(&mut m, [0.0, height, 0.0], cap_n, cap_fid);
        let mut inner_ring = Vec::with_capacity(n_seg);
        let mut outer_ring = Vec::with_capacity(n_seg);
        for k in 0..n_seg {
            let th = 2.0 * std::f64::consts::PI * (k as f64) / (n_seg as f64);
            let (ct, st) = (th.cos(), th.sin());
            inner_ring.push(append_vertex(
                &mut m,
                [4.0 * ct, height, 4.0 * st],
                cap_n,
                cap_fid,
            ));
            outer_ring.push(append_vertex(
                &mut m,
                [radius * ct, height, radius * st],
                cap_n,
                cap_fid,
            ));
        }
        for k in 0..n_seg {
            let kn = (k + 1) % n_seg;
            if !(skip_interior_hole && k == 7) {
                m.indices
                    .extend_from_slice(&[center_v, inner_ring[kn], inner_ring[k]]);
            }
            m.indices.extend_from_slice(&[
                inner_ring[k],
                inner_ring[kn],
                outer_ring[kn],
                inner_ring[k],
                outer_ring[kn],
                outer_ring[k],
            ]);
        }
        m
    };
    let d1c_intact = build_cap_mesh(false);
    assert_eq!(
        cyl_solid
            .verify_mesh_provenance_trust(&d1c_intact, None)
            .expect("intact custom circular cap triangulation must pass as ColdExternalHeuristic"),
        MeshProvenanceTrust::ColdExternalHeuristic
    );
    let d1c = build_cap_mesh(true);
    let err_d1c = verify_solid_mesh_exhaustive(&cyl_solid, &d1c, &cyl_mp)
        .expect_err("Candidate MUST reject Attack D1c interior hole on curved-edge planar cap");
    assert!(cyl_solid.verify_mesh_provenance_trust(&d1c, None).is_err());
    eprintln!("[Attack D1c circular planar cap interior hole] => REJECTED: {err_d1c}");
}

#[test]
fn provenance_trust_tier_separates_authoritative_coupled_from_curved_cold_heuristic() {
    // 1. Curved cylinder R=15, H=30: authoritative coupled vs clean cold external vs curved sub-grid hole
    let cyl_solid =
        BrepSolid::make_cylinder(15.0, 30.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
    let cyl_auth = cyl_solid
        .tessellate_authoritative(0.15, 0.15)
        .expect("cyl authoritative");
    let cyl_mesh = cyl_auth.mesh();
    let cyl_face = cyl_mesh
        .faces
        .iter()
        .find(|f| f.surface_type == SurfaceKind::Cylinder)
        .expect("cyl face");
    let cyl_fid = cyl_face.id;
    let radius = 15.0_f64;
    let height = 30.0_f64;

    // Authoritative coupled mesh returns AuthoritativeCoupled (release-grade!)
    let auth_trust_explicit = cyl_solid
        .verify_mesh_provenance_trust(cyl_mesh, Some(cyl_auth.provenance()))
        .expect("explicit authoritative seal");
    assert_eq!(
        auth_trust_explicit,
        MeshProvenanceTrust::AuthoritativeCoupled
    );
    assert!(auth_trust_explicit.is_release_grade());

    let auth_trust_ledger = cyl_solid
        .verify_mesh_provenance_trust(cyl_mesh, None)
        .expect("ledger authoritative seal");
    assert_eq!(auth_trust_ledger, MeshProvenanceTrust::AuthoritativeCoupled);
    assert!(auth_trust_ledger.is_release_grade());

    // 1-bit vertex perturbation immediately invalidates authoritative seal (NEVER downgrades!)
    let mut bit_mutated = cyl_mesh.clone();
    bit_mutated.local_positions[0][0] += 1e-4_f32;
    assert!(
        cyl_solid
            .verify_mesh_provenance_trust(&bit_mutated, Some(cyl_auth.provenance()))
            .is_err(),
        "1-bit vertex shift MUST fail closed under explicit authoritative provenance"
    );

    // Build an independent clean cold external triangulation of the cylinder (zero holes, not in ledger)
    let build_external_cyl = |skip_hole: bool| -> RenderMesh {
        let mut ext = strip_face_triangles(cyl_mesh, cyl_fid);
        let nu = 48usize;
        let nv = 20usize;
        let mut cgrid = vec![vec![0u32; nv + 1]; nu];
        for (iu, col) in cgrid.iter_mut().enumerate() {
            let th = 2.0 * std::f64::consts::PI * (iu as f64) / (nu as f64);
            let (ct, st) = (th.cos(), th.sin());
            for (iv, slot) in col.iter_mut().enumerate() {
                let y = height * (iv as f64) / (nv as f64);
                *slot = append_vertex(
                    &mut ext,
                    [radius * ct, y, radius * st],
                    [ct as f32, 0.0, st as f32],
                    cyl_fid,
                );
            }
        }
        for iu in 0..nu {
            let iu_next = (iu + 1) % nu;
            for iv in 0..nv {
                // Deliberate sub-grid curved hole (< 1/13 UV span, ~0.10% area, zero overlaps)
                if skip_hole && iu == 25 && iv == 9 {
                    continue;
                }
                let v00 = cgrid[iu][iv];
                let v10 = cgrid[iu_next][iv];
                let v11 = cgrid[iu_next][iv + 1];
                let v01 = cgrid[iu][iv + 1];
                ext.indices
                    .extend_from_slice(&[v00, v01, v11, v00, v11, v10]);
            }
        }
        ext
    };

    // Clean external triangulation -> ColdExternalHeuristic (NOT release-grade!)
    let ext_clean = build_external_cyl(false);
    let clean_trust = cyl_solid
        .verify_mesh_provenance_trust(&ext_clean, None)
        .expect("clean external mesh passes cold heuristic");
    assert_eq!(clean_trust, MeshProvenanceTrust::ColdExternalHeuristic);
    assert!(!clean_trust.is_release_grade());

    // Attack D2: Sub-grid small hole on curved cylinder (< 1/13 UV span, 0.10% area, zero overlaps):
    // Concretely proves finite cold checks cannot mathematically rule out curved sub-grid holes,
    // so trust tier is strictly ColdExternalHeuristic (NEVER AuthoritativeCoupled), while an
    // authoritative seal IMMEDIATELY fails closed!
    let d2_curved_hole = build_external_cyl(true);
    let d2_trust = cyl_solid
        .verify_mesh_provenance_trust(&d2_curved_hole, None)
        .expect("curved sub-grid hole reaches documented ColdExternalHeuristic boundary");
    assert_eq!(d2_trust, MeshProvenanceTrust::ColdExternalHeuristic);
    assert!(
        !d2_trust.is_release_grade(),
        "Curved cold external mesh MUST NEVER be promoted to release-grade AuthoritativeCoupled"
    );
    let d2_auth_err = cyl_solid
        .verify_mesh_provenance_trust(&d2_curved_hole, Some(cyl_auth.provenance()))
        .expect_err("Authoritative coupled seal MUST reject curved sub-grid hole immediately");
    eprintln!(
        "[Attack D2 curved sub-grid hole 0.10%] cold_trust={} (release_grade={}) | with_auth_seal => REJECTED: {d2_auth_err}",
        d2_trust.as_str(),
        d2_trust.is_release_grade()
    );

    // 2. Measure authoritative verify_mesh_provenance_trust speed on 525-face TOPlus 65
    let workspace_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("workspace root");
    let toplus_doc = PartDocument::load_from_file(
        &workspace_root.join("examples/toplus_65_spannfutter_iso702.hcad"),
    )
    .expect("load toplus_65_spannfutter_iso702.hcad");
    let toplus_build = toplus_doc.rebuild(0.25);
    let toplus_solid = toplus_build.solid.as_ref().expect("TOPlus 65 solid");
    // Prime canonical B-Rep SHA-256 once, then measure warm authoritative trust verification
    let _ = toplus_solid
        .verify_mesh_provenance_trust(&toplus_build.mesh, None)
        .expect("prime TOPlus 65 authoritative trust");
    let t_trust = Instant::now();
    let tp_trust = toplus_solid
        .verify_mesh_provenance_trust(&toplus_build.mesh, None)
        .expect("warm TOPlus 65 authoritative trust");
    let trust_ms = t_trust.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(tp_trust, MeshProvenanceTrust::AuthoritativeCoupled);
    eprintln!(
        "[Trust Tier Timing] TOPlus 65 ({} faces): verify_mesh_provenance_trust => {} in {trust_ms:.3} ms",
        toplus_build.mass_props.num_faces,
        tp_trust.as_str()
    );
}
