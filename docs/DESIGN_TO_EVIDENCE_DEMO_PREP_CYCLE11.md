# Cycle 11 Prep Audit & Minimal Reproducible Blueprint: Design-to-Evidence Demo (`Hainbuch_Spannflansch_DN110`)

> **Audit Commit:** `eb0a6301a6834b7ea1db4ae2cb862e986fd0ee8e` (`fix/v19-16-assembly-step-reference`)  
> **Audit Mode:** 100% read-only codebase audit (no source files modified, no solver runs executed).  
> **Target Model:** Strictly a **copy** of built-in `PartDocument::sample_hainbuch_flange()` (`crates/hainbuch-core/src/document/samples.rs:7–150`, DN110 with `R1.0 mm` fillet) — **explicitly NOT** `examples/spannflansch_dn110.hcad` (`R2.0 mm` fillet).

---

## 1. Strict Engineering Boundaries & Non-Transfer Rules

1. **Exact Target Identity:** Every Cycle 11 test and demo run MUST operate on a copy of `PartDocument::sample_hainbuch_flange()` (`samples.rs:7–150`). Never substitute `examples/spannflansch_dn110.hcad`.
2. **No Benchmark Transfer:** Existing `R1.0 mm` (`Flansch_H = 18 mm`) Tet10 / `ccx_2.23` / Bernstein benchmark results documented in `docs/FEM_MODEL_BINDING_AND_BENCH19.md:208–236` apply strictly to the `18 mm` `R1.0` baseline and MUST NOT be transferred onto `examples/spannflansch_dn110.hcad` (`R2.0`) or onto the edited `Flansch_H = 20 mm` geometry.
3. **No Operating or Manufacturing Recommendations:** The `Flansch_H: 18 mm -> 20 mm` edit is a **synthetic parametric change** solely to demonstrate live provenance binding, automatic `Stale` invalidation, re-solve freshness, persistence, and Undo/Redo scoping. Do NOT emit operating, load-rating, or manufacturing recommendations from it.
4. **Three-Pillar Honesty (`evidence/compute.rs:1225–1230, 1315`; `fem.rs:1462–1470`):** Software FEM results remain `ValidationLevel::NumericalSimulation` with `externally_physically_validated = false`. They never claim physical test-rig validation or accreditation (Pillar 3).

---

## 2. Target Model Verification: `sample_hainbuch_flange()` vs. `examples/spannflansch_dn110.hcad`

### 2.1 Built-in `PartDocument::sample_hainbuch_flange()` (`crates/hainbuch-core/src/document/samples.rs:7–150`)
- **Document name & material:** `"Hainbuch_Spannflansch_DN110"`, `MaterialKind::AlloySteel42CrMo4` (`samples.rs:8–9`).
- **Global parameters (`samples.rs:10–19`):**
  - `Flansch_D = "110" mm` (flange outer diameter)
  - `Flansch_H = "18" mm` (flange height — **edited `18 -> 20` in Cycle 11**)
  - `Nabe_H = "28" mm` (clamping hub height)
  - `Lochkreis_D = "Flansch_D * 0.8"` (`88.0 mm`, 6× M10 bolt circle)
  - `Verrundung_R = "1.0" mm` (all-edge fillet radius)
- **Feature tree (10 features, `samples.rs:22–134`):**
  1. `id=1` `Skizze1 (Grundflansch Ø110)`: Top plane `offset_mm = 0.0`, circle `r = 55.0 mm` (`entity_id = 2`).
  2. `id=2` `Austragen1 (Flansch 18 mm)`: `ExtrudeBoss`, `depth_mm = 18.0`.
  3. `id=3` `Skizze2 (Spannnabe Ø64)`: Top plane `offset_mm = 18.0`, circle `r = 32.0 mm`.
  4. `id=4` `Austragen2 (Spannnabe)`: `ExtrudeBoss`, `depth_mm = 28.0`.
  5. `id=5` `Skizze3 (Mitnehmernut)`: Top plane `offset_mm = 36.0`, **1 asymmetric rectangle** `(cx=0, cy=29, w=12, h=18)`.
  6. `id=6` `Schnitt1 (Mitnehmernut)`: `ExtrudeCut`, `depth_mm = 14.0`, `through_all = false`.
  7. `id=7` `Skizze4 (Zentralbohrung Ø34)`: Top plane `offset_mm = 0.0`, circle `r = 17.0 mm`.
  8. `id=8` `Schnitt2 (Durchgangsbohrung)`: `ExtrudeCut`, `depth_mm = 60.0`, `through_all = true`.
  9. `id=9` `Lochkreis1 (6× M10, TK Ø88)`: `CircularHolePattern`, `bolt_circle_dia_mm = 88.0`, `hole_dia_mm = 10.5`, `count = 6`, `depth_mm = 24.0`, `through_all = true`.
  10. `id=10` `Verrundung1 (R1,0 mm)`: `Fillet`, `edge_ids = []` (all edges), `radius_mm = 1.0`.
- **All 7 live parameter bindings (`samples.rs:137–147`; applied in `document/rebuild.rs:1698, 1839`):**
  - `id=1` `circle_radius:2 = "Flansch_D * 0.5"`
  - **`id=2` `depth_mm = "Flansch_H"`** (`18.0 -> 20.0 mm`)
  - **`id=3` `offset_mm = "Flansch_H"`** (`18.0 -> 20.0 mm`)
  - `id=4` `depth_mm = "Nabe_H"` (`28.0 mm`)
  - **`id=5` `offset_mm = "Flansch_H + Nabe_H - 10"`** (`36.0 -> 38.0 mm`; keeps keyway `10 mm` deep from hub top `Y = 46 -> 48 mm`)
  - `id=9` `bolt_circle_dia_mm = "Lochkreis_D"` (`88.0 mm`)
  - `id=10` `radius_mm = "Verrundung_R"` (`1.0 mm`)
- **Parametric geometric effect of `Flansch_H: 18 -> 20 mm`:** Total height increases `46.0 -> 48.0 mm`; outer bounding box remains `110 × H × 110 mm` (`max_span = 110.0 mm` unchanged, so `compute_gmsh_clmax` at fixed `grid_resolution` yields the exact same `-clmax` in `fem.rs:6590–6602`); `Schnitt2` (`through_all = true`, `60 mm`) and `Lochkreis1` (`through_all = true`, `24 mm`) cleanly cut through the thickened flange; `Verrundung1` stays `R1.0 mm`.

### 2.2 Explicit Differences vs. `examples/spannflansch_dn110.hcad` (DO NOT USE)
| Aspect | Built-in `sample_hainbuch_flange()` (`samples.rs:7–150`) | Standalone `examples/spannflansch_dn110.hcad:1–534` |
|---|---|---|
| Feature count | **10** | **11** |
| Keyways (`Skizze3`) | **1 asymmetric** slot (`cy = +29`, `samples.rs:67`) | **2 symmetric** slots (`2×180°`, `cy = ±29`, lines `110–140`) |
| Fillet (`Verrundung1`) | All-edge **`R1.0 mm`** (`edge_ids = []`, `Verrundung_R = "1.0"`) | Targeted hub-root **`R2.0 mm`** (`edge_ids = [13]`, `Verrundung_R = "2.0"`, lines `236–274, 434`) |
| Chamfer (`Entgratfase1`) | None | `C0.8 mm` on 4 edges (`Fase_C = "0.8"`, lines `278–401, 440`) |
| PMI Datums / GD&T | None | Datums `A`, `B` + 4 GD&T callouts (lines `496–533`) |

---

## 3. Codebase Audit Across Core, Desktop UI (`hainbuch-app`), and MCP (`hainbuch-agent`)

### 3.1 Step-by-Step Verification Matrix on `eb0a630`

| Workflow Step | `hainbuch-core` (Engine) | Desktop UI (`hainbuch-app`) | MCP (`hainbuch-agent`) |
|---|---|---|---|
| **Start on copy of `sample_hainbuch_flange()`** | **WORKS** — `PartDocument::sample_hainbuch_flange()` (`samples.rs:7`). | **WORKS** — `RibbonAction::LoadSampleFlange` (`app.rs:2749–2768`). | **WORKS** — `cad_new_part { "template": "sample_flange", "name": "..." }` (`session.rs:1242–1261`, `mcp.rs:831–841`). |
| **Step A1: Model-bound FEM solve (fixed config)** | **WORKS** — `FemSolveSnapshot::capture` + `run_fem_analysis_on_snapshot` (`fem.rs:208–280, 1384–1432`) produces Schema v3 `FemIntegrityCertificate` with `model_revision_sha256`, `brep_solid_sha256`, `input_geometry_sha256`, `material_sha256`, `tnp_registry_sha256`, `bc_provenance_sha256`, `volume_mesh_sha256`, `discrete_bc_sha256`, `provenance_trust = AuthoritativeCoupled`, and `tet10_jacobian_cert` (for Tet10). | **WORKS (partial telemetry)** — `FemAction::RunAnalysis` captures `ctrl.capture_fem_snapshot()` (`app.rs:7995–8020`, `transactions.rs:699–711`) and runs `run_fem_analysis_on_snapshot` (`worker.rs:425–458`). Worker arrival validates `verify_integrity()` + `model_revision_sha256` / `brep_solid_sha256` (`app.rs:7171–7206`). **GAP G5:** `tet10_jacobian_cert` is not rendered in `ui_fem` (`workspaces/fem.rs:658–741`) and slider is `6..=16` (`workspaces/fem.rs:402–405`) vs. MCP `4..=24`. | **WORKS (partial telemetry)** — `cad_run_fem` (`session.rs:4320–5071`) captures `FemSolveSnapshot::capture` (`session.rs:5005–5015`) and returns `integrity_schema_version`, `integrity_verified`, `model_binding_verified`, `numerical_equilibrium_verified`, `externally_physically_validated`, `num_elements/nodes/dofs`, `max_displacement_mm`, `max_von_mises_mpa`, `meshing_ms`, `solve_ms`, `elapsed_ms`. **GAP G5:** static JSON omits `tet10_jacobian_cert`, `model_revision_sha256`, `brep_solid_sha256`, `bc_provenance_sha256`, `certificate_sha256`, and `mass_kg`. |
| **Step A2: Attach FEM to `EngineeringEvidenceGraph` & verify `current / verified`** | **WORKS** — `EngineeringEvidenceGraph::build` + `attach_fem_evidence(&doc, &build, &fem_res, &cfg, min_sf)` (`evidence/mod.rs:890–933, 2549–2639`) inserts `NODE_STRUCTURAL_FEM` (`status = Valid`, `verdict = Pass`, `validation = NumericalSimulation`) and seals `graph_certificate_sha256`. `evaluate_release(&pol)` checks policy compliance (`evidence/mod.rs:3741–4767`). *Note on `sample_hainbuch_flange()` balancing/policy: see §3.3.* | **BROKEN (GAP G1)** — `attach_fem_evidence` is **never called anywhere** in `crates/hainbuch-app`. `workspaces.fem.fem_out` (`workspaces/fem.rs:77`) is completely disconnected from `workspaces.optimize.evidence_graph` (`workspaces/optimize.rs:86`). `OptimizeAction::RefreshEvidenceGraph` (`app.rs:805–891`) builds a 5-node graph with `structural_fem_load_case: None` and ignores `fem_out`. | **BROKEN (GAP G1)** — `attach_fem_evidence` is **never called anywhere** in `crates/hainbuch-agent`. `AgentSession` (`session.rs:376–389`) stores **no `evidence_graph` and no `last_fem`**. `tool_run_fem(&self)` (`session.rs:4320`) drops `FemResult` after returning JSON; `tool_verify_engineering(&self)` (`session.rs:10094–10315`) builds a stateless fresh 5-node graph each call and drops it. `spec.fem_static` (`verify.rs:1253–1345`) only emits a `VerificationCheckResult` (defaulting to `AutoConformalTet4`, never attaching to `EngineeringEvidenceGraph`). |
| **Step B: Edit `Flansch_H: 18 -> 20 mm` -> immediate `Stale` / release-blocked** | **WORKS** — After `doc.set_parameter("Flansch_H", "20", ...)` + `rebuild()` + `graph.refresh_incremental(&doc, &build, &sc)` (`evidence/mod.rs:981–1822`): `NODE_GEOMETRY` hash changes (`evidence/mod.rs:459–519`), `invalidate_nodes` runs (`evidence/mod.rs:937–975, 1188`), `fem_binding_stale` flips `nodes[NODE_STRUCTURAL_FEM].status = EvidenceStatus::Stale` (`evidence/mod.rs:1410–1436`), sets `release_allowed = false` / `overall_verdict = NotVerified` (`evidence/mod.rs:1600–1602, 1677–1681, 1747`), and `evaluate_release` blocks with `STALE_EVIDENCE` + `FEM_MODEL_BINDING_MISMATCH` + `FEM_BREP_SOLID_BINDING_MISMATCH` + `FEM_GEOMETRY_BINDING_MISMATCH` + `FEM_TNP_BINDING_MISMATCH` (`evidence/mod.rs:4255–4264, 4613–4654`). Re-attaching old `18 mm` FEM fails closed (`evidence/mod.rs:2590–2600`). | **BROKEN (GAP G2)** — Editing `Flansch_H` in `CenterMode::Parameters` (`app.rs:7856–7875`) or `OptimizeAction::RunMaterialAndParams` (`app.rs:649–670, 772–804`) calls `ctrl.rebuild()` ONLY. Neither `workspaces.fem.fem_out` nor `workspaces.optimize.evidence_graph` is invalidated! Worse, `ui_fem` (`workspaces/fem.rs:715–734`) only runs `r.verify_integrity_detailed()` (self-integrity of the old `18 mm` result) and **continues displaying a green `"Schema v3 integer & Pre-Solve dokumentgebunden"` badge for the stale `18 mm` FEM** after the `20 mm` edit! `ui_optimize_lab` (`workspaces/optimize.rs:883–974`) likewise keeps showing the old `18 mm` graph verdict with no stale banner until the user manually clicks `"Evidence Graph pruefen"`. | **BROKEN (GAP G1 + G2)** — `cad_set_parameter` (`session.rs:4120–4179`) rebuilds `self.doc`/`self.last_build`, but there is no session-held `EngineeringEvidenceGraph` or attached `18 mm` FEM to flip to `Stale`. A subsequent `cad_verify_engineering(build_evidence_graph=true)` constructs a fresh `20 mm` graph from scratch (no `STALE_EVIDENCE`, no `NODE_STRUCTURAL_FEM`, or `FEM_EVIDENCE_MISSING` if `coupled_scenario.structural_fem_load_case` is passed). |
| **Step C: Re-run FEM on `20 mm` (same config) -> re-attach -> verify `current`** | **WORKS** — New `FemSolveSnapshot::capture` + `run_fem_analysis_on_snapshot` on `20 mm` + `graph.attach_fem_evidence(&doc20, &build20, &fem20, &cfg, min_sf)` (`evidence/mod.rs:2549–2639`) replaces `NODE_STRUCTURAL_FEM` with fresh `Valid`/`Pass` evidence sealed to the `20 mm` hashes. | **BLOCKED BY GAP G1** — Re-running FEM updates `workspaces.fem.fem_out` (`app.rs:7194`), but still does not attach `NODE_STRUCTURAL_FEM` into `workspaces.optimize.evidence_graph`. | **BLOCKED BY GAP G1** — `cad_run_fem` solves `20 mm` with v3 binding, but still does not persist/attach `NODE_STRUCTURAL_FEM` into a session `EngineeringEvidenceGraph`. |
| **Step D1: `.hcad` & `.hcproj` Save / Reopen persistence** | **MISSING (GAP G3)** — `PartDocument` (`document/mod.rs:645–714, 1823–1847`) has **no** evidence graph field. `ProjectPackage` (`project.rs:71–79, 153–245`) archives only `manifest.json`, `parts/<name>.hcad`, `imports/*`, `drawings/drawing.hcdrw`, `assembly/assembly.hcasm`, and `history/revisions.json` — **no** `evidence/` entry. `AutosaveSession` (`autosave.rs:12–18`) and `LiveSyncEnvelope` (`live_sync.rs:25–37`) also omit evidence. | **MISSING (GAP G3)** — `RibbonAction::SaveHcad` / `SaveAsHcad` / `SaveProjectPackage` (`app.rs:2787–2869`) persist only `ctrl.doc` (+ drawing/assembly in `.hcproj`). Opening `.hcad` or `.hcproj` (`app.rs:2028–2149`) calls `clear_analysis_overlays_keep_temp_dir()` (`app.rs:576–606`), wiping both `workspaces.fem` and `workspaces.optimize.evidence_graph = None`. | **MISSING (GAP G3)** — `cad_save` (`session.rs:1394–1463`) and `cad_open` (`session.rs:1267–1389`) delegate directly to `PartDocument::save_to_file`/`load_from_file` and `ProjectPackage::save_hcproj`/`open_hcproj`; zero evidence persists. |
| **Step D2: Undo (`20 -> 18 mm`) & Redo (`18 -> 20 mm`) revision-scoped evidence** | **PARTIAL / MISSING MULTI-REVISION CACHE (GAP G4)** — `UndoHistory` (`history.rs:6–9`) stores only `Vec<PartDocument>`. Inside `EngineeringEvidenceGraph`, `EvidenceArtifactStore` (`evidence/mod.rs:284–318`) holds **only ONE** active `structural_fem: Option<EngineeringEvidence<FemResult>>`, which `attach_fem_evidence` **overwrites** (`evidence/mod.rs:2635–2636`). Thus on Undo `20 -> 18 mm` + `refresh_incremental`, the `20 mm` FEM safely flips `Stale`, **but the prior `18 mm` FEM artifact was overwritten and cannot be restored as current** without a revision-keyed evidence store. | **BROKEN (GAP G2 + G4)** — `RibbonAction::Undo` / `UndoSteps` / `Redo` (`app.rs:3269–3305`) call `ctrl.undo_step()` / `ctrl.redo_step()` (`transactions.rs:519–592`) and **never update, invalidate, or swap** `workspaces.fem.fem_out` or `workspaces.optimize.evidence_graph`! (`OptimizeAction::UndoLast` at `app.rs:686–698` only refreshes `current_snapshot`, leaving `fem_out` and `evidence_graph` stale.) | **BROKEN (GAP G1 + G4)** — `cad_undo_redo` (`session.rs:4184–4235`) restores only `self.doc` from `self.history` and rebuilds `self.last_build`; there is no session evidence store to flip/restore across Undo/Redo. |

### 3.2 Concrete Gaps Summary (Cycle 11 Engineering Scope)

1. **G1 — First-Class Document/Session Evidence Attachment (`hainbuch-app`, `hainbuch-agent`):**
   - Wire `FemResult` (`RunAnalysis` in `app.rs:7171–7206`; `cad_run_fem` in `session.rs:4320–5071`) into a persistent `EngineeringEvidenceGraph` bound to the active document/session (auto-attach or explicit attach action + MCP parameter/tool support) using `EngineeringEvidenceGraph::attach_fem_evidence(&doc, &build, &fem_res, &cfg, min_sf)` with the exact `FemConfig` used for the solve.
   - Hold persistent `evidence_graph` (and revision-keyed FEM evidence cache per G4) on `AgentSession` (`session.rs:376–389`) so `cad_run_fem`, `cad_set_parameter`, `cad_undo_redo`, `cad_save`/`cad_open`, and `cad_verify_engineering` share one authoritative provenance graph instead of building stateless throwaway graphs.
   - Change `tool_run_fem` and `tool_verify_engineering` from `&self` to `&mut self` (or interior-synchronized session state) where needed so attached evidence and staleness transitions actually persist across tool calls.

2. **G2 — Immediate Fail-Closed Staleness Propagation on Every Document Mutation (`hainbuch-app`, `hainbuch-agent`):**
   - Whenever `ctrl.doc` mutates and rebuilds (`CenterMode::Parameters` `app.rs:7871–7874`, `OptimizeAction::RunMaterialAndParams` `app.rs:657`, `RibbonAction::Undo`/`UndoSteps`/`Redo` `app.rs:3269–3305`, `apply_domain_command`, and any feature/material edit), immediately check live `model_hash` against `workspaces.fem.fem_out` AND `workspaces.optimize.evidence_graph`:
     - In `ui_fem` (`workspaces/fem.rs:646–746`), compare `r.integrity.model_revision_sha256` and `brep_solid_sha256` against the live `DocumentController` binding (`capture_fem_binding()`) and display an unmistakable red **`STALE / VERALTET (Modell nach FEM geaendert — Freigabe blockiert)`** banner instead of green `"Schema v3 integer & Pre-Solve dokumentgebunden"`.
     - Immediately invoke `evidence_graph.invalidate_nodes(&[NODE_GEOMETRY])` (or lightweight `mark_geometry_stale` / `refresh_incremental` against the new `model_hash`) so `NODE_STRUCTURAL_FEM.status == EvidenceStatus::Stale`, `release_allowed == false`, and `release_decision` immediately flips to **`BLOCKIERT`** in Desktop UI without requiring a manual button click.
   - In `AgentSession`, `cad_set_parameter` (`session.rs:4120–4179`) and `cad_undo_redo` (`session.rs:4184–4235`) MUST immediately synchronize the session's `EngineeringEvidenceGraph` so the very next `cad_verify_engineering` (or `cad_get_state`) immediately reports `NODE_STRUCTURAL_FEM.status == "Stale"` and `release_allowed == false` with `STALE_EVIDENCE` + `FEM_*_BINDING_MISMATCH` policy violations.

3. **G3 — Fail-Closed Persistence in `.hcad` and `.hcproj` (`hainbuch-core`, `hainbuch-app`, `hainbuch-agent`):**
   - **`.hcproj` (`crates/hainbuch-core/src/project.rs`):** Add an optional SHA-256-inventoried archive entry (e.g., `evidence/evidence_graph.json` + optional `evidence/fem_revisions.json` or embedded revision-keyed store inside the evidence bundle) to `ProjectManifest` (`project.rs:40–49`) and `ProjectPackage` (`project.rs:71–79, 153–272`), validated in-memory before extraction. On `open_hcproj` / `recover_and_open_hcproj`, restore the evidence bundle into Desktop `workspaces.optimize.evidence_graph` (and active `workspaces.fem.fem_out` if matching) and into `AgentSession`, immediately verifying `verify_certificate_integrity()` + `verify_model_binding()` against the freshly rebuilt solid.
   - **`.hcad` (`crates/hainbuch-core/src/document/mod.rs:645–714`):** Decide cleanly between:
     - *(Option 1 — recommended for self-contained `.hcad` parity with Step D)* Add an optional `#[serde(default, skip_serializing_if = "Option::is_none")] pub evidence_bundle: Option<...>` field on `PartDocument` — **CRITICAL GUARDRAIL:** `compute_document_model_fingerprints_from_parts` (`evidence/mod.rs:468–519`) hashes only `features`, `parameters`, `parameter_bindings`, `rollback_count`, `solid`, `mesh`, `mass_props`, `tnp_registry` (NOT `evidence_bundle`), so attaching or persisting evidence NEVER alters `model_hash` or causes self-invalidation! Also verify `part_content_key` (`cache.rs`) and `ContentHash::from_json(&doc)` (`transactions.rs:303`) exclude persisted evidence metadata so attaching evidence never dirties the CAD rebuild cache or invalidates repair provenance!
     - *(Option 2)* Persist full evidence artifacts in `.hcproj` (and compact evidence metadata/certificate summary in `.hcad`, or explicit companion sidecar), documenting any size cap for `FemResult` nodal arrays (`vertex_von_mises_mpa`, `vertex_displacements`). Note: for `53k`–`88k` DOF DN110 Tet10 meshes, `FemResult` contains only surface render-mesh vertex arrays (`~15k` vertices × `4 f32`s ≈ a few hundred KB in JSON, well under `MAX_ENTRY_BYTES = 128 MiB` in `project.rs:27`).

4. **G4 — Revision-Keyed Multi-Revision Evidence Store for Exact Undo/Redo Switching (`hainbuch-core`, `hainbuch-app`, `hainbuch-agent`):**
   - Keep `UndoHistory` (`history.rs:6–9`) clean for CAD geometry, AND maintain a **revision-keyed evidence ledger** (e.g., `BTreeMap<String, StoredFemRevision>` keyed by `(model_hash, bc_provenance_sha256)` — or `model_hash` with strict `bc_provenance_sha256` match check) persisted alongside `EngineeringEvidenceGraph`:
     - When `Flansch_H = 18 mm` is solved & attached, revision `H18` is stored and active (`Valid`); `H20` does not exist yet.
     - On edit `18 -> 20 mm`, live `model_hash = H20`: no matching entry exists -> `H18` is marked `Stale` (`release_allowed = false`).
     - When `Flansch_H = 20 mm` is solved & attached, revision `H20` is stored and active (`Valid`), while `H18` remains archived in the revision ledger (marked `Stale` relative to active `H20`).
     - On **Undo (`20 -> 18 mm`)**, live `model_hash` returns to `H18` (deterministically identical OCCT B-Rep + mesh + TNP + parameters): reconciliation re-verifies `H18`'s stored `FemResult` via full `verify_integrity_detailed()` + `verify_model_binding()` against the freshly rebuilt `18 mm` `(doc, build, expected_fem_config)` -> promotes **ONLY `H18`** to `Valid`/current and marks **`H20` as `Stale`**!
     - On **Redo (`18 -> 20 mm`)**, live `model_hash` returns to `H20`: reconciliation re-verifies `H20`'s stored `FemResult` against the freshly rebuilt `20 mm` `(doc, build, expected_fem_config)` -> promotes **ONLY `H20`** to `Valid`/current and marks **`H18` as `Stale`**!
     - **Important Determinism Check for Cycle 11:** Confirm that `Undo` back to `18 mm` produces the exact same `model_hash`, `brep_solid_sha256`, `input_geometry_sha256`, `tnp_registry_sha256`, and `bc_provenance_sha256` as Step A (both in-memory via `RebuildCache` and after `.hcad`/`.hcproj` Save/Reopen with cold rebuild!).

5. **G5 — Surface/Telemetry Parity Gaps (`hainbuch-core`, `hainbuch-app`, `hainbuch-agent`):**
   - Expose `tet10_jacobian_cert` (`total_elements`, `certified_positive_elements`, `certified_inverted_elements`, `inconclusive_elements`, `subdivided_elements`, `min_bernstein_lb`, `all_certified_positive()`) in:
     - `ui_fem` (`workspaces/fem.rs:658–741`),
     - MCP `cad_run_fem` static JSON (`session.rs:5036–5070`),
     - `NODE_STRUCTURAL_FEM.key_metrics` (`evidence/compute.rs:1241–1291`).
   - Expose `model_revision_sha256`, `brep_solid_sha256`, `bc_provenance_sha256`, `volume_mesh_sha256`, `discrete_bc_sha256`, `certificate_sha256`, and `mass_kg` in MCP `cad_run_fem` static JSON (`session.rs:5036–5070`), matching multi-physics branches.
   - Align Desktop `ui_fem` `grid_resolution` slider (`workspaces/fem.rs:402–405`, currently `6..=16`) with `compute_gmsh_clmax` (`4..=18`, `fem.rs:6598`) so `grid_resolution = 5` (`clmax = 19.13 mm`, ~`53k` DOFs, direct AMD Cholesky) and `grid_resolution = 6` (`clmax = 15.94 mm`, ~`88k` DOFs, `FlatCSR-IC0-PCG`) are identically selectable in Desktop UI and MCP.
   - Expose `require_verified_fem: bool` (optional) and full policy enum (`accredited_production_release`, `accredited_lab_signed_release`) in `cad_verify_engineering` (`mcp.rs:1797`, `session.rs:10145–10167`).

### 3.3 Crucial Baseline Governance Nuance on Unmodified `sample_hainbuch_flange()`
Two deliberate fail-closed behaviors in `hainbuch-core` MUST be accounted for in Cycle 11 assertions (do **NOT** weaken them!):
1. **Asymmetric Single Keyway & `NODE_BALANCING`:** `sample_hainbuch_flange()` has 1 asymmetric keyway (`samples.rs:66–86`). At `EngineeringScenario::default().operating_rpm = 6,000 rpm` (`engineering.rs:362`), `NODE_BALANCING` (`evidence/compute.rs:197–213`) evaluates `ISO 21940-11 G2.5` as **`Fail`** (`session_tests.rs:2229`), which forces `graph.release_allowed = false` even when `NODE_STRUCTURAL_FEM` is `Valid`/`Pass`.
   - **Cycle 11 handling:** Either (a) assert **both** `NODE_STRUCTURAL_FEM` status/verdict AND graph-wide `release_allowed` using a declared static/low-speed `EngineeringScenario` (e.g. `operating_rpm = 100.0` where all 5 baseline nodes + `NODE_STRUCTURAL_FEM` pass cleanly on unmodified `sample_hainbuch_flange()`, allowing end-to-end `release_allowed: true -> false (Stale) -> true` demonstration without modifying the flange geometry!), OR (b) if using `6,000 rpm`, explicitly document that `NODE_BALANCING` fails due to the single keyway while `NODE_STRUCTURAL_FEM` transitions `Valid -> Stale -> Valid`. Option (a) is cleaner for testing full release-gate blocking/unblocking on the unmodified `R1.0` copy; verify the exact RPM threshold empirically in Cycle 11.
2. **Validation Policy Choice (`policy.rs:78–131`):** Software-only FEM is capped at `ValidationLevel::NumericalSimulation` (`evidence/compute.rs:1315`).
   - Use **`ValidationPolicy::concept_design()`** with `expected_fem_config` set (or `require_verified_fem = true`, as in `fem_model_binding_lab.rs:398–405`) for the digital Design-to-Evidence gate (`forbid_stale = true`, `require_all_pass = true`, `require_valid_certificate = true`).
   - Also assert as a **negative control** that `ValidationPolicy::industrial_release()` (`min_validation_level = IndependentlyBenchmarked`) continues to block software-only `NODE_STRUCTURAL_FEM` with `VALIDATION_LEVEL_TOO_LOW` (`evidence/mod.rs:4284–4293`) — preserving Three-Pillar integrity.

---

## 4. Cycle 11 Minimal Reproducible Test Blueprint

### 4.1 Fixed Declared Problem & Solver Configuration (Identical Across Steps A–D)
- **Model:** Fresh in-memory copy of `PartDocument::sample_hainbuch_flange()` (`Hainbuch_Spannflansch_DN110`, `42CrMo4`, `R1.0 mm` all-edge fillet enabled — **zero defeaturing, zero model modifications other than `Flansch_H: 18 -> 20 mm`**).
- **Declared Structural FEM Load Case (`FemConfig`, identical for `18 mm` and `20 mm`):**
  - `material`: `MaterialKind::AlloySteel42CrMo4` (`E = 210,000 MPa`, `nu = 0.29`, `Rp0.2 = 650 MPa`)
  - `mesher`: `FemMesherKind::ConformalTet10Gmsh` (`"tet10"` — conformal quadratic Tet10 with cubic Bernstein whole-element Jacobian positivity certification)
  - `grid_resolution`: **`6`** (`compute_gmsh_clmax` with `max_span = 110.0 mm` -> `clmax = 15.942 mm`, reachable in both Desktop UI slider `6..=16` and MCP `4..=24`; alternatively `5` -> `clmax = 19.130 mm` once Desktop slider is widened to `4..=18` in G5)
  - `fixed_side`: `BoundarySide::BottomY` (`"bottom"`, `Y = 0 mm` flange mounting face, `fixed_face_ids = []`)
  - `load_side`: `BoundarySide::TopY` (`"top"`, hub top face `Y = 46 mm` at `18 mm` / `Y = 48 mm` at `20 mm`, `load_face_ids = []`)
  - `force_n`: `[4000.0, -6000.0, 2000.0]` N (combined radial + axial load; matches existing DN110 `R1.0` test load vector in `docs/FEM_MODEL_BINDING_AND_BENCH19.md:70, 212`, while keeping `20 mm` results strictly measured fresh with zero claim transfer)
  - `min_required_sf`: `1.5`
- **Declared Governance Policy:** `ValidationPolicy::concept_design()` + `require_verified_fem = true` (plus `expected_fem_config` bound to the above `FemConfig`), with explicit `EngineeringScenario` whose `operating_rpm` is documented alongside the run (and negative control under `ValidationPolicy::industrial_release()` verifying `VALIDATION_LEVEL_TOO_LOW` for software-only FEM).
- **Host / Determinism Environment:** Record OS, CPU, RAM, Rust build profile (`--release`), `gmsh --version`, `OMP_NUM_THREADS=1`, and exact `HAINBUCH_REQUIRE_GMSH=1` enforcement.

---

### 4.2 Step A — Baseline `Flansch_H = 18 mm` -> FEM Solve -> Attach -> Verify `current`

| Surface | Action / Call Sequence (After G1–G5 Implemented in Cycle 11) | Exact Assertions |
|---|---|---|
| **Desktop UI** | 1. `Datei -> Beispielteil: Hainbuch Spannflansch DN110` (`RibbonAction::LoadSampleFlange`, `app.rs:2749`).<br>2. Open **FEM** workspace (`CenterMode::Fem`), select `Konformes Tet10 (Quadratisch via Gmsh)`, `grid_resolution = 6`, `Lager = BottomY`, `Lastseite = TopY`, `F = [4000, -6000, 2000] N`, click **`Statik-FEM starten`** (`FemAction::RunAnalysis`).<br>3. Attach/refresh in **Evidence Graph** panel (`CenterMode::Optimize` or inline FEM Evidence card) under `concept_design`. | - `ui_fem`: `status = Valid`, `Schema v3 integer & Pre-Solve dokumentgebunden`, `6-DOF Gleichgewicht` green, **Bernstein cert** `certified_positive == total_elements`, `inverted == 0`, `inconclusive == 0`, `min_bernstein_lb > 0`.<br>- Evidence panel: `NODE_STRUCTURAL_FEM` = `[Pass / Valid / NumericalSimulation]`, `graph_certificate_sha256` = `INTAKT`, `Policy 'concept_design': KONFORM` (with low-RPM scenario) & `Freigabe = JA`. |
| **MCP** | 1. `cad_new_part { "template": "sample_flange", "name": "DN110_Demo_Copy" }`<br>2. `cad_get_state {}` -> record `mass_grams_18`, `bbox_size_mm = [110, 46, 110]`, `Flansch_H = 18.0`.<br>3. `cad_run_fem { "analysis_type": "static", "mesher": "tet10", "grid_resolution": 6, "fixed_side": "bottom", "load_side": "top", "force_n": [4000, -6000, 2000] }` (+ attach flag / automatic session binding).<br>4. `cad_verify_engineering { "build_evidence_graph": true, "validation_policy": "concept_design", "coupled_scenario": { ... } }`. | - `cad_run_fem`: `ok == true`, `status == "Valid"`, `integrity_schema_version == 3`, `integrity_verified == true`, `model_binding_verified == true`, `numerical_equilibrium_verified == true`, `externally_physically_validated == false`, `tet10_jacobian_cert.certified_inverted_elements == 0`, `tet10_jacobian_cert.inconclusive_elements == 0`, record `model_revision_sha256` (`H18`).<br>- `cad_verify_engineering`: `evidence_graph.model_hash == H18`, `evidence_graph.nodes["analysis.structural_fem"].status == "Valid"`, `.verdict == "PASS"`, `.validation == "NumericalSimulation"`, `release_decision.release_allowed == true`, `policy_evaluation.violations == []`. |

---

### 4.3 Step B — Synthetic Edit `Flansch_H: 18 mm -> 20 mm` -> Immediate `Stale` / Release-Blocked

| Surface | Action / Call Sequence | Exact Assertions (WITHOUT Re-Running FEM!) |
|---|---|---|
| **Desktop UI** | Open **Parameter** (`CenterMode::Parameters`, `app.rs:7856`) or **Optimierer -> Werkstoff & Parameter** (`app.rs:772`), change `Flansch_H` from `18` to `20`, commit/blur to trigger `ctrl.rebuild()`. | - Geometry immediately rebuilds to height `48.0 mm` (`Flansch_H = 20.0`, `Skizze2.offset_mm = 20.0`, `Skizze3.offset_mm = 38.0`).<br>- `ui_fem`: **immediately** flips from green to red **`STALE / VERALTET`** badge (no longer shows green `"Pre-Solve dokumentgebunden"` for the `18 mm` result!).<br>- Evidence Graph panel: **immediately** shows `analysis.structural_fem [Stale]`, `Freigabe = BLOCKIERT`, `Policy 'concept_design': BLOCKIERT` with violation codes `STALE_EVIDENCE` + `FEM_MODEL_BINDING_MISMATCH` / `FEM_BREP_SOLID_BINDING_MISMATCH` / `FEM_GEOMETRY_BINDING_MISMATCH`. |
| **MCP** | 1. `cad_set_parameter { "name": "Flansch_H", "expr": "20", "unit": "mm" }`<br>2. `cad_verify_engineering { "build_evidence_graph": true, "validation_policy": "concept_design", "coupled_scenario": { ... } }` | - `cad_set_parameter`: `evaluated_parameters["Flansch_H"] == 20.0`, bbox height `48.0 mm`, `model_hash == H20 != H18`.<br>- `cad_verify_engineering`: `evidence_graph.model_hash == H20`, `evidence_graph.nodes["analysis.structural_fem"].status == "Stale"`, `evidence_graph.release_allowed == false`, `release_decision.release_allowed == false`, `release_decision.verdict == "NOT_VERIFIED"`, `policy_evaluation.violations` contains `"STALE_EVIDENCE"` AND `"FEM_MODEL_BINDING_MISMATCH"` / `"FEM_BREP_SOLID_BINDING_MISMATCH"`.<br>- Negative check: attempting to re-attach the cached `18 mm` FEM onto `H20` fails closed (`Err`). |

---

### 4.4 Step C — Re-Run FEM on `20 mm` (Exact Same Config) -> Side-by-Side Comparison -> Verify `current`

| Surface | Action / Call Sequence | Exact Assertions |
|---|---|---|
| **Desktop UI** | In **FEM** workspace (exact same config: `ConformalTet10Gmsh`, `grid_resolution = 6`, `BottomY`, `TopY`, `F = [4000, -6000, 2000] N`), click **`Statik-FEM starten`**, attach to Evidence Graph. | - `ui_fem`: fresh `20 mm` result shows green `Schema v3 integer & Pre-Solve dokumentgebunden`, Bernstein cert `100% certified_positive`, `0` inverted, `0` inconclusive.<br>- Evidence panel: `analysis.structural_fem [Pass / Valid / NumericalSimulation]`, `Freigabe = JA`, `Policy 'concept_design': KONFORM`, new `graph_certificate_sha256` != `18 mm` cert. |
| **MCP** | 1. `cad_run_fem` with exact same JSON arguments as Step A.<br>2. `cad_verify_engineering` with exact same policy/scenario as Step A. | - `cad_run_fem`: `ok == true`, `status == "Valid"`, `model_revision_sha256 == H20`, `integrity_verified == true`, `model_binding_verified == true`, `numerical_equilibrium_verified == true`, `externally_physically_validated == false`, Bernstein cert `all_certified_positive == true`.<br>- `cad_verify_engineering`: `evidence_graph.nodes["analysis.structural_fem"].status == "Valid"`, `release_decision.release_allowed == true`, `policy_evaluation.violations == []`, `evidence_graph.graph_certificate_sha256` != Step A cert. |

#### Side-by-Side `18 mm` vs. `20 mm` Evidence Recording Table (Populate Strictly from Measured Cycle 11 Runs — Zero Fabricated Numbers)

| Metric (Same `ConformalTet10Gmsh`, `grid_resolution = 6`, `BottomY` fixed, `TopY` `F = [+4,000, -6,000, +2,000] N`, `42CrMo4`, `R1.0` Enabled) | Baseline Copy (`Flansch_H = 18 mm`) | Edited Copy (`Flansch_H = 20 mm`) | Delta (`20 mm - 18 mm`) |
|---|---|---|---|
| `model_hash[..12]` / `brep_solid_sha256[..12]` | *TBD (Cycle 11)* | *TBD (Cycle 11)* | *(must differ)* |
| B-Rep Volume (`mm³`) / Mass (`kg`) | *TBD (Cycle 11)* | *TBD (Cycle 11)* | *TBD (`> 0`)* |
| Total Height `bbox_y` (`mm`) | `46.000` | `48.000` | `+2.000` |
| Tet10 Elements / Nodes / DOFs | *TBD (Cycle 11)* | *TBD (Cycle 11)* | *TBD* |
| Bernstein Cert (`pos / inv / inconcl`, `min_bernstein_lb`) | *TBD (must be `N/0/0`, `lb > 0`)* | *TBD (must be `N/0/0`, `lb > 0`)* | *TBD* |
| `max_displacement_mm` (`mm`) | *TBD (Cycle 11)* | *TBD (Cycle 11)* | *TBD* |
| `max_von_mises_mpa` (`MPa`) / `guard_banded_sf` | *TBD (Cycle 11)* | *TBD (Cycle 11)* | *TBD* |
| `ForceEq` / `MomentEq` | *TBD (Cycle 11, `<= 5%` gate)* | *TBD (Cycle 11, `<= 5%` gate)* | *TBD* |
| Timing: `meshing_ms` / `solve_ms` / `elapsed_ms` | *TBD (Cycle 11)* | *TBD (Cycle 11)* | *TBD* |
| `NODE_STRUCTURAL_FEM` Status / `release_allowed` (`concept_design`) | `Valid` / `true` | `Valid` / `true` | `cert_sha` updated |

---

### 4.5 Step D — `.hcad` & `.hcproj` Save/Reopen AND Undo (`20 -> 18 mm`) / Redo (`18 -> 20 mm`)

1. **Save & Reopen `.hcad` (`20 mm` state):**
   - Desktop: `RibbonAction::SaveAsHcad` -> close/switch to empty part -> `open_part_or_project_path(.hcad)`.
   - MCP: `cad_save { "path": "dn110_20mm.hcad" }` -> `cad_new_part { "template": "empty" }` -> `cad_open { "path": "dn110_20mm.hcad" }` -> `cad_verify_engineering`.
   - **Assert:** `Flansch_H == 20.0`, `model_hash == H20` (identical pre-save and post-reopen!), `EngineeringEvidenceGraph` restored with `verify_certificate_integrity() == true`, `NODE_STRUCTURAL_FEM.status == Valid` (bound to `H20`), `release_allowed == true`, and tamper-negative check (mutating `Flansch_H` to `21` in the saved `.hcad` JSON on disk before reopening MUST immediately flip `NODE_STRUCTURAL_FEM` to `Stale` / `release_allowed == false` fail-closed!).
2. **Save & Reopen `.hcproj` (`20 mm` state):**
   - Desktop: `RibbonAction::SaveProjectPackage` -> switch away -> `RibbonAction::OpenProjectPackage`.
   - MCP: `cad_save { "path": "dn110_20mm.hcproj" }` -> `cad_new_part { "template": "empty" }` -> `cad_open { "path": "dn110_20mm.hcproj" }` -> `cad_verify_engineering`.
   - **Assert:** ZIP `manifest.json` `sha256_inventory` covers the evidence entry; reopening restores both `H20` active `Valid` evidence AND archived `H18` revision entry (marked `Stale` while on `H20`), with `verify_certificate_integrity() == true` and `release_allowed == true`. Tampering 1 byte of the evidence JSON inside `.hcproj` MUST be rejected fail-closed by `ProjectPackage::open_hcproj` SHA-256 verification.
3. **Undo (`20 -> 18 mm`):**
   - Desktop: `RibbonAction::Undo` (`Ctrl+Z`). MCP: `cad_undo_redo { "action": "undo" }` -> `cad_verify_engineering`.
   - **Assert:** `Flansch_H == 18.0`, `bbox_y == 46.0 mm`, `model_hash == H18`; **ONLY the `18 mm`-bound evidence (`H18`) is active/`Valid`** (verified via `verify_integrity_detailed()` + `verify_model_binding()` against the freshly rebuilt `18 mm` solid, matching Step A's `volume_mesh_sha256` & `max_displacement_mm`); **`20 mm` evidence (`H20`) is explicitly marked `Stale`** (never mixed into `H18`); `release_allowed == true`.
4. **Redo (`18 -> 20 mm`):**
   - Desktop: `RibbonAction::Redo` (`Ctrl+Y`). MCP: `cad_undo_redo { "action": "redo" }` -> `cad_verify_engineering`.
   - **Assert:** `Flansch_H == 20.0`, `bbox_y == 48.0 mm`, `model_hash == H20`; **ONLY the `20 mm`-bound evidence (`H20`) is active/`Valid`** (matching Step C's `volume_mesh_sha256` & `max_displacement_mm`); **`18 mm` evidence (`H18`) is explicitly marked `Stale`**; `release_allowed == true`.

---

## 5. Minimum Cycle 11 Automated Test Targets

1. **Core integration test (`crates/hainbuch-core/tests/`):** Full Steps A → B → C → D1 (`.hcad` + `.hcproj` round-trip + disk-tamper negative check) → D2 (Undo `20 -> 18` + Redo `18 -> 20` revision-keyed switching) on a copy of `PartDocument::sample_hainbuch_flange()` with `HAINBUCH_REQUIRE_GMSH=1`.
2. **MCP E2E test (`crates/hainbuch-agent/src/session_tests.rs` or `mcp.rs`):** Exact JSON tool sequence (`cad_new_part(sample_flange)` → `cad_run_fem(tet10)` → `cad_verify_engineering` → `cad_set_parameter(Flansch_H=20)` → `cad_verify_engineering` [assert `Stale`/blocked] → `cad_run_fem(tet10)` → `cad_verify_engineering` [assert `Valid`] → `cad_save`/`cad_open` `.hcad` & `.hcproj` → `cad_undo_redo(undo)` → `cad_undo_redo(redo)`).
3. **Headless Desktop UI test (`crates/hainbuch-app/src/app.rs` `#[cfg(test)]`):** `HainbuchCadApp::new_headless_for_test(PartDocument::sample_hainbuch_flange())` exercising FEM apply + attach, `Flansch_H = 20` edit -> immediate `Stale` in `ui_fem` and `ui_optimize_lab`, re-solve attach, `.hcad`/`.hcproj` save/reopen, and `RibbonAction::Undo` / `RibbonAction::Redo` verifying strict `H18` / `H20` evidence scoping.
