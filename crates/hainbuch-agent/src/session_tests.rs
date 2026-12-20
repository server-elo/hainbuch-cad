use super::*;

#[test]
fn cad_open_supports_hcasm_and_hcproj_preserves_assembly_roundtrip() {
    let dir = std::env::temp_dir().join(format!(
        "hainbuch_session_open_rt_{}_{}",
        std::process::id(),
        hainbuch_core::live_sync::now_unix_ms()
    ));
    std::fs::create_dir_all(&dir).unwrap();

    // 1. Save a sample assembly to .hcasm and open it via cad_open
    let hcasm_path = dir.join("chuck.hcasm");
    let sample_asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
    sample_asm.save_to_file(&hcasm_path).unwrap();

    let mut sess = AgentSession::new_sample_flange();
    let res_open = sess.call_tool("cad_open", &json!({ "path": hcasm_path.to_string_lossy() }));
    assert!(
        !res_open.is_error,
        "cad_open(.hcasm) failed: {}",
        res_open.payload
    );
    assert!(sess.last_assembly.is_some());
    assert_eq!(
        sess.last_assembly.as_ref().unwrap().components.len(),
        sample_asm.components.len()
    );

    // 2. Save .hcproj and reopen in a fresh session -> last_assembly must survive roundtrip
    let hcproj_path = dir.join("project.hcproj");
    let res_save = sess.call_tool(
        "cad_save",
        &json!({ "path": hcproj_path.to_string_lossy() }),
    );
    assert!(
        !res_save.is_error,
        "cad_save(.hcproj) failed: {}",
        res_save.payload
    );

    let mut sess2 = AgentSession::default();
    assert!(sess2.last_assembly.is_none());
    let res_reopen = sess2.call_tool(
        "cad_open",
        &json!({ "path": hcproj_path.to_string_lossy() }),
    );
    assert!(
        !res_reopen.is_error,
        "cad_open(.hcproj) failed: {}",
        res_reopen.payload
    );
    let loaded_asm = sess2
        .last_assembly
        .as_ref()
        .expect("cad_open(.hcproj) must restore saved assembly");
    assert_eq!(loaded_asm.components.len(), sample_asm.components.len());

    // 3. Verify RAII .hcproj temp dir exists while open and cleans up on replacement/drop
    let extracted_path = sess2
        .hcproj_temp_dir
        .as_ref()
        .expect("hcproj temp dir must be tracked for RAII cleanup")
        .path()
        .to_path_buf();
    assert!(extracted_path.is_dir());
    let _ = sess2.call_tool("cad_new_part", &json!({ "template": "empty" }));
    assert!(
        !extracted_path.exists(),
        "replacing session document must drop and delete extracted .hcproj temp dir"
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn workspace_root_sandbox_rejects_traversal_nul_and_escaping_symlinks() {
    let base = PrivateTempDir::new("sandbox_test").expect("create test root");
    let ws = base.path().join("workspace");
    let outside = base.path().join("outside");
    std::fs::create_dir_all(&ws).unwrap();
    std::fs::create_dir_all(&outside).unwrap();
    let outside_secret = outside.join("secret.hcad");
    std::fs::write(&outside_secret, "{}").unwrap();

    #[cfg(unix)]
    {
        std::os::unix::fs::symlink(&outside, ws.join("escape_dir")).unwrap();
        std::os::unix::fs::symlink(&outside_secret, ws.join("escape_file.hcad")).unwrap();
        std::os::unix::fs::symlink(
            outside.join("nonexistent_target.step"),
            ws.join("dangling_out.step"),
        )
        .unwrap();
    }

    let mut sess = AgentSession::new_sample_flange().with_workspace_root(Some(ws.clone()));

    // Valid relative save inside workspace succeeds
    let ok_save = sess.call_tool("cad_save", &json!({ "path": "parts/flange.hcad" }));
    assert!(
        !ok_save.is_error,
        "in-workspace save must succeed: {}",
        ok_save.payload
    );
    assert!(ws.join("parts/flange.hcad").is_file());

    // Valid absolute path inside workspace succeeds
    let abs_export = ws.join("exports/flange.step");
    let ok_exp = sess.call_tool(
        "cad_export",
        &json!({ "format": "step", "output_path": abs_export.to_string_lossy() }),
    );
    assert!(
        !ok_exp.is_error,
        "in-workspace absolute export must succeed: {}",
        ok_exp.payload
    );
    assert!(abs_export.is_file());

    // Reject NUL byte
    let nul_res = sess.call_tool("cad_save", &json!({ "path": "bad\0name.hcad" }));
    assert!(nul_res.is_error, "NUL byte path must be rejected");

    // Reject relative '..' traversal escaping root
    let trav_save = sess.call_tool("cad_save", &json!({ "path": "../outside/pwn.hcad" }));
    assert!(
        trav_save.is_error,
        "relative traversal save must be rejected"
    );
    assert!(!outside.join("pwn.hcad").exists());

    let trav_open = sess.call_tool(
        "cad_open",
        &json!({ "path": "parts/../../outside/secret.hcad" }),
    );
    assert!(
        trav_open.is_error,
        "nested relative traversal open must be rejected"
    );

    // Reject absolute path outside workspace root
    let abs_out = sess.call_tool(
        "cad_open",
        &json!({ "path": outside_secret.to_string_lossy() }),
    );
    assert!(abs_out.is_error, "absolute outside path must be rejected");

    let imp_out = sess.call_tool(
        "cad_add_feature",
        &json!({ "type": "import_step", "path": "../outside/secret.step" }),
    );
    assert!(imp_out.is_error, "import_step traversal must be rejected");

    // Reject symlinks escaping canonical workspace root
    #[cfg(unix)]
    {
        let sym_dir = sess.call_tool(
            "cad_export",
            &json!({ "format": "step", "output_path": "escape_dir/leaked.step" }),
        );
        assert!(
            sym_dir.is_error,
            "symlinked dir escaping root must be rejected"
        );
        assert!(!outside.join("leaked.step").exists());

        let sym_file = sess.call_tool("cad_open", &json!({ "path": "escape_file.hcad" }));
        assert!(
            sym_file.is_error,
            "symlinked file escaping root must be rejected"
        );

        let sym_dangling = sess.call_tool(
            "cad_export",
            &json!({ "format": "step", "output_path": "dangling_out.step" }),
        );
        assert!(
            sym_dangling.is_error,
            "dangling symlink escaping root must be rejected"
        );
    }
}

#[test]
fn parse_vec3_opt_validates_finite_components() {
    assert_eq!(
        parse_vec3_opt(Some(&json!([1.0, -2.5, 3.0]))),
        Some([1.0, -2.5, 3.0])
    );
    assert_eq!(parse_vec3_opt(Some(&json!([1.0, 2.0]))), None);
    assert_eq!(parse_vec3_opt(Some(&json!([1.0, "x", 3.0]))), None);
    assert_eq!(parse_vec3_opt(None), None);
}

#[test]
fn hcproj_open_and_resave_under_workspace_root_preserves_bundled_step_and_assembly() {
    let base = PrivateTempDir::new("hcproj_ws_rt").expect("create test root");
    let ws = base.path().join("workspace");
    let outside = base.path().join("outside");
    std::fs::create_dir_all(ws.join("parts")).unwrap();
    std::fs::create_dir_all(&outside).unwrap();
    std::fs::write(outside.join("secret.step"), "not allowed").unwrap();

    // 1. Export a valid STEP file inside workspace
    let mut exporter = AgentSession::new_sample_flange().with_workspace_root(Some(ws.clone()));
    let exp_res = exporter.call_tool(
        "cad_export",
        &json!({ "format": "step", "output_path": "parts/flange.step" }),
    );
    assert!(
        !exp_res.is_error,
        "STEP export inside workspace failed: {}",
        exp_res.payload
    );
    let step_file = ws.join("parts/flange.step");
    assert!(step_file.is_file());

    // 2. Build a session with an ImportedStep part + an assembly referencing a StepFile
    let mut sess1 = AgentSession::new_empty("ImportedPart").with_workspace_root(Some(ws.clone()));
    let imp_res = sess1.call_tool(
        "cad_add_feature",
        &json!({ "type": "import_step", "path": "parts/flange.step" }),
    );
    assert!(
        !imp_res.is_error,
        "import_step inside workspace failed: {}",
        imp_res.payload
    );
    let asm_res = sess1.call_tool(
        "cad_assembly_run",
        &json!({
            "mode": "custom",
            "name": "BundledStepAsm",
            "components": [
                { "name": "ImportedFlange", "source": "step_path", "path": "parts/flange.step", "fixed": true },
                { "name": "Spacer", "source": "box", "size_mm": [20.0, 10.0, 20.0], "translation_mm": [0.0, 40.0, 0.0], "fixed": false }
            ]
        }),
    );
    assert!(
        !asm_res.is_error,
        "custom assembly with step_path failed: {}",
        asm_res.payload
    );

    let save1 = sess1.call_tool("cad_save", &json!({ "path": "bundle_v1.hcproj" }));
    assert!(
        !save1.is_error,
        "initial .hcproj save failed: {}",
        save1.payload
    );

    // 3. Remove original STEP file so reopen+resave MUST use the .hcproj extraction temp dir
    std::fs::remove_file(&step_file).unwrap();
    assert!(!step_file.exists());

    // 4. Open .hcproj in a fresh sandboxed session
    let mut sess2 = AgentSession::default().with_workspace_root(Some(ws.clone()));
    let open_res = sess2.call_tool("cad_open", &json!({ "path": "bundle_v1.hcproj" }));
    assert!(
        !open_res.is_error,
        "cad_open(.hcproj) under workspace_root failed: {}",
        open_res.payload
    );
    assert!(
        open_res.payload["mass_properties"]["volume_mm3"]
            .as_f64()
            .unwrap_or(0.0)
            > 1000.0
    );
    assert!(sess2.last_assembly.is_some());

    // Verify resolve_sandboxed_path permits active hcproj_temp_dir but still blocks escapes
    let extracted_dir = sess2
        .hcproj_temp_dir
        .as_ref()
        .expect("active hcproj temp dir")
        .path()
        .to_path_buf();
    let extracted_probe = extracted_dir.join("imports/probe.step");
    assert!(
        sess2
            .resolve_sandboxed_path(&extracted_probe.to_string_lossy())
            .is_ok(),
        "active hcproj_temp_dir must be permitted in sandbox"
    );
    let escape_from_tmp = extracted_dir.join("../escaped.step");
    assert!(
        sess2
            .resolve_sandboxed_path(&escape_from_tmp.to_string_lossy())
            .is_err(),
        "traversal escaping hcproj_temp_dir must be rejected"
    );
    assert!(
        sess2
            .resolve_sandboxed_path(&outside.join("secret.step").to_string_lossy())
            .is_err(),
        "outside path must remain rejected while hcproj is open"
    );

    // 5. Inspect assembly and re-save .hcproj under workspace_root
    let insp_res = sess2.call_tool("cad_assembly_run", &json!({ "mode": "inspect" }));
    assert!(
        !insp_res.is_error,
        "assembly inspect after .hcproj open failed: {}",
        insp_res.payload
    );
    assert_eq!(insp_res.payload["component_count"], 2);

    let save2 = sess2.call_tool("cad_save", &json!({ "path": "bundle_v2.hcproj" }));
    assert!(
        !save2.is_error,
        "re-saving .hcproj under workspace_root failed: {}",
        save2.payload
    );

    // 6. Open re-saved .hcproj in a third sandboxed session
    let mut sess3 = AgentSession::default().with_workspace_root(Some(ws.clone()));
    let reopen_res = sess3.call_tool("cad_open", &json!({ "path": "bundle_v2.hcproj" }));
    assert!(
        !reopen_res.is_error,
        "reopening re-saved .hcproj failed: {}",
        reopen_res.payload
    );
    assert!(
        reopen_res.payload["mass_properties"]["volume_mm3"]
            .as_f64()
            .unwrap_or(0.0)
            > 1000.0
    );
    assert_eq!(
        sess3
            .last_assembly
            .as_ref()
            .expect("restored assembly")
            .components
            .len(),
        2
    );
}

#[test]
fn embedded_step_paths_are_canonicalized_in_place_and_escapes_rejected() {
    let base = PrivateTempDir::new("canon_step_ws").expect("create test root");
    let ws = base.path().join("workspace");
    let outside = base.path().join("outside");
    std::fs::create_dir_all(ws.join("sub")).unwrap();
    std::fs::create_dir_all(&outside).unwrap();

    let mut exporter = AgentSession::new_sample_flange();
    let ws_step = ws.join("sub/flange.step");
    let out_step = outside.join("outside.step");
    assert!(
        !exporter
            .call_tool(
                "cad_export",
                &json!({ "format": "step", "output_path": ws_step.to_string_lossy() }),
            )
            .is_error
    );
    std::fs::copy(&ws_step, &out_step).unwrap();

    let canon_ws_step = std::fs::canonicalize(&ws_step).unwrap();

    // 1. Valid uncanonicalized relative ImportedStep path in .hcad -> canonicalized in-place
    let mut rel_doc = PartDocument::empty("RelPart");
    rel_doc.push_feature(
        "RelStep",
        FeatureKind::ImportedStep {
            path: PathBuf::from("./sub/../sub/flange.step"),
        },
    );
    rel_doc.save_to_file(&ws.join("rel_part.hcad")).unwrap();

    let mut sess = AgentSession::default().with_workspace_root(Some(ws.clone()));
    let ok_open = sess.call_tool("cad_open", &json!({ "path": "rel_part.hcad" }));
    assert!(
        !ok_open.is_error,
        "opening .hcad with relative in-workspace STEP failed: {}",
        ok_open.payload
    );
    match &sess.doc.features[0].kind {
        FeatureKind::ImportedStep { path } => assert_eq!(
            path, &canon_ws_step,
            "ImportedStep path must be canonicalized in-place"
        ),
        other => panic!("expected ImportedStep, got {other:?}"),
    }

    // 2. Escaping ImportedStep path in .hcad -> rejected
    let mut bad_doc = PartDocument::empty("BadPart");
    bad_doc.push_feature(
        "BadStep",
        FeatureKind::ImportedStep {
            path: PathBuf::from("../outside/outside.step"),
        },
    );
    bad_doc.save_to_file(&ws.join("bad_part.hcad")).unwrap();

    let bad_open = sess.call_tool("cad_open", &json!({ "path": "bad_part.hcad" }));
    assert!(
        bad_open.is_error,
        "escaping embedded ImportedStep in .hcad must be rejected"
    );

    // 3. Valid uncanonicalized relative StepFile in .hcasm -> canonicalized in-place
    let mut rel_asm = AssemblyDocument::empty("RelAsm");
    rel_asm.add_step_component(
        "Flange",
        "P-001",
        PathBuf::from("./sub/../sub/flange.step"),
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.7, 0.7, 0.7],
    );
    rel_asm.save_to_file(&ws.join("rel_asm.hcasm")).unwrap();

    let ok_asm = sess.call_tool(
        "cad_assembly_run",
        &json!({ "mode": "open", "path": "rel_asm.hcasm" }),
    );
    assert!(
        !ok_asm.is_error,
        "opening .hcasm with relative in-workspace StepFile failed: {}",
        ok_asm.payload
    );
    let stored_asm = sess.last_assembly.as_ref().expect("stored assembly");
    match &stored_asm.components[0].source {
        hainbuch_core::assembly::ComponentSource::StepFile { path } => assert_eq!(
            path, &canon_ws_step,
            "Assembly StepFile path must be canonicalized in-place"
        ),
        other => panic!("expected StepFile, got {other:?}"),
    }

    // 4. Escaping StepFile path in .hcasm -> rejected
    let mut bad_asm = AssemblyDocument::empty("BadAsm");
    bad_asm.add_step_component(
        "Escaped",
        "P-BAD",
        PathBuf::from("../outside/outside.step"),
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.7, 0.7, 0.7],
    );
    bad_asm.save_to_file(&ws.join("bad_asm.hcasm")).unwrap();

    let bad_asm_res = sess.call_tool(
        "cad_assembly_run",
        &json!({ "mode": "open", "path": "bad_asm.hcasm" }),
    );
    assert!(
        bad_asm_res.is_error,
        "escaping embedded StepFile in .hcasm must be rejected"
    );
}

#[test]
fn cad_new_part_and_motion_study_clear_stale_assembly_caches() {
    let mut sess = AgentSession::new_sample_flange();

    // Populate last_assembly + last_assembly_build
    let run_res = sess.call_tool("cad_assembly_run", &json!({ "mode": "sample_chuck" }));
    assert!(!run_res.is_error);
    assert!(sess.last_assembly.is_some());
    assert!(sess.last_assembly_build.is_some());

    // Switching assembly in cad_motion_study must clear stale last_assembly_build
    let motion_res = sess.call_tool(
        "cad_motion_study",
        &json!({
            "mode": "custom",
            "name": "FreshMotionAsm",
            "components": [
                { "name": "Base", "source": "box", "size_mm": [20.0, 20.0, 20.0], "fixed": true },
                { "name": "Slide", "source": "box", "size_mm": [10.0, 10.0, 10.0], "translation_mm": [25.0, 0.0, 0.0], "fixed": false }
            ],
            "component_id": "Slide",
            "steps": 2
        }),
    );
    assert!(
        !motion_res.is_error,
        "cad_motion_study failed: {}",
        motion_res.payload
    );
    assert_eq!(
        sess.last_assembly.as_ref().map(|a| a.name.as_str()),
        Some("FreshMotionAsm")
    );
    assert!(
        sess.last_assembly_build.is_none(),
        "cad_motion_study switching assembly must clear stale last_assembly_build"
    );

    // Re-populate assembly cache, then switch part via cad_new_part -> clears all assembly caches
    let _ = sess.call_tool("cad_assembly_run", &json!({ "mode": "sample_chuck" }));
    assert!(sess.last_assembly.is_some());
    assert!(sess.last_assembly_build.is_some());

    let new_res = sess.call_tool(
        "cad_new_part",
        &json!({ "template": "empty", "name": "CleanPart" }),
    );
    assert!(!new_res.is_error);
    assert!(
        sess.last_assembly.is_none(),
        "cad_new_part must clear stale last_assembly"
    );
    assert!(
        sess.last_assembly_build.is_none(),
        "cad_new_part must clear stale last_assembly_build"
    );
}

#[test]
fn strict_u32_id_validation_rejects_invalid_ids_in_direct_edit_and_edit_sketch() {
    let mut sess = AgentSession::new_empty("StrictIdTest");
    let sk_res = sess.call_tool(
        "cad_add_sketch",
        &json!({
            "plane": "top",
            "entities": [
                { "type": "rectangle", "cx": 0.0, "cy": 0.0, "width": 40.0, "height": 40.0 },
                { "type": "circle", "cx": 0.0, "cy": 0.0, "radius": 5.0 }
            ]
        }),
    );
    assert!(!sk_res.is_error);
    let sk_id = sk_res.payload["feature_id"].as_u64().unwrap();

    let ext_res = sess.call_tool(
        "cad_add_feature",
        &json!({ "type": "extrude_boss", "sketch_id": sk_id, "depth_mm": 20.0 }),
    );
    assert!(!ext_res.is_error);

    let ent_count_before = match &sess.doc.feature(sk_id as FeatureId).unwrap().kind {
        FeatureKind::Sketch { sketch, .. } => sketch.entities.len(),
        _ => unreachable!(),
    };

    let invalid_arrays = [
        json!([-1]),
        json!([1, -2]),
        json!([1.5]),
        json!(["1"]),
        json!([4294967296_u64]),
        json!([4294967297_u64]),
        json!("not_an_array"),
    ];

    for bad in &invalid_arrays {
        let sk_err = sess.call_tool(
            "cad_edit_sketch",
            &json!({
                "feature_id": sk_id,
                "remove_entity_ids": bad
            }),
        );
        assert!(
            sk_err.is_error,
            "cad_edit_sketch must reject invalid remove_entity_ids={bad}, got {}",
            sk_err.payload
        );

        let de_err = sess.call_tool(
            "cad_direct_edit",
            &json!({
                "action": "delete_face",
                "face_ids": bad
            }),
        );
        assert!(
            de_err.is_error,
            "cad_direct_edit delete_face must reject invalid face_ids={bad}, got {}",
            de_err.payload
        );
    }

    // Also test single face_id overflow & negative on delete_face
    for bad_single in [json!(-1), json!(1.5), json!("1"), json!(4294967297_u64)] {
        let de_err = sess.call_tool(
            "cad_direct_edit",
            &json!({
                "action": "delete_face",
                "face_id": bad_single
            }),
        );
        assert!(
            de_err.is_error,
            "cad_direct_edit delete_face must reject invalid face_id={bad_single}"
        );
    }

    // Verify no sketch entities were silently removed by truncated overflow IDs
    let ent_count_after = match &sess.doc.feature(sk_id as FeatureId).unwrap().kind {
        FeatureKind::Sketch { sketch, .. } => sketch.entities.len(),
        _ => unreachable!(),
    };
    assert_eq!(ent_count_before, ent_count_after);
}

#[test]
fn mcp_cad_run_fem_schema_and_analysis_type_validation() {
    // 1. Verify mcp.rs advertises all 5 multiphysics FEM schema properties
    let tools = crate::mcp::tool_definitions();
    let fem_tool = tools
        .as_array()
        .expect("tool_definitions array")
        .iter()
        .find(|t| t["name"] == "cad_run_fem")
        .expect("cad_run_fem tool definition");
    let props = fem_tool["inputSchema"]["properties"]
        .as_object()
        .expect("properties object");
    for key in [
        "analysis_type",
        "hot_temp_c",
        "cold_temp_c",
        "ref_temp_c",
        "conductivity_w_mk",
        "alpha_per_k",
        "tangent_modulus_ratio",
        "tangent_modulus_mpa",
        "num_load_steps",
        "load_steps",
        "max_newton_iters",
        "num_modes",
    ] {
        assert!(
            props.contains_key(key),
            "cad_run_fem inputSchema missing property '{key}'"
        );
    }
    let fem_modes = props["analysis_type"]["enum"]
        .as_array()
        .expect("analysis_type enum");
    assert!(
        fem_modes.iter().any(|v| v.as_str() == Some("nlgeom")),
        "cad_run_fem analysis_type enum must include 'nlgeom'"
    );

    let asm_tool = tools
        .as_array()
        .expect("tool_definitions array")
        .iter()
        .find(|t| t["name"] == "cad_assembly_run")
        .expect("cad_assembly_run tool definition");
    let asm_props = asm_tool["inputSchema"]["properties"]
        .as_object()
        .expect("cad_assembly_run properties object");
    for key in ["run_nbody_contact", "lightweight", "use_disk_cache"] {
        assert!(
            asm_props.contains_key(key),
            "cad_assembly_run inputSchema missing property '{key}'"
        );
    }

    // 2. Verify unrecognized analysis_type errors explicitly instead of falling back to static
    let mut sess = AgentSession::new_sample_flange();
    let bad = sess.call_tool("cad_run_fem", &json!({ "analysis_type": "therml" }));
    assert!(bad.is_error, "Unrecognized analysis_type must return error");
    assert!(
        bad.payload.to_string().contains("Unknown analysis_type"),
        "Unexpected error payload: {}",
        bad.payload
    );

    // 3. Verify live coupled thermo-mechanical FEM execution via cad_run_fem
    let tm = sess.call_tool(
        "cad_run_fem",
        &json!({
            "analysis_type": "thermomechanical",
            "grid_resolution": 6,
            "fixed_side": "bottom",
            "load_side": "top",
            "cold_temp_c": 20.0,
            "hot_temp_c": 120.0,
            "ref_temp_c": 20.0
        }),
    );
    assert!(!tm.is_error, "thermomechanical FEM failed: {}", tm.payload);
    assert_eq!(
        tm.payload["analysis_type"].as_str(),
        Some("thermomechanical")
    );
    assert!(tm.payload["max_displacement_mm"].as_f64().unwrap() > 1e-4);
    assert!(tm.payload["max_von_mises_mpa"].as_f64().unwrap() > 1.0);

    // 4. Verify live nonlinear J2 elastoplastic FEM execution via cad_run_fem on a clean 20x40x20 bar
    let mut bar_sess = AgentSession::new_empty("EpBar");
    let sk_bar = bar_sess.call_tool(
        "cad_add_sketch",
        &json!({
            "plane": "top",
            "entities": [{ "type": "rectangle", "cx": 0.0, "cy": 0.0, "width": 20.0, "height": 20.0 }]
        }),
    );
    assert!(!sk_bar.is_error, "bar sketch failed: {}", sk_bar.payload);
    let sk_id = sk_bar.payload["feature_id"].as_u64().unwrap();
    let ext_bar = bar_sess.call_tool(
        "cad_add_feature",
        &json!({
            "type": "extrude_boss",
            "sketch_id": sk_id,
            "depth_mm": 40.0
        }),
    );
    assert!(!ext_bar.is_error, "bar extrude failed: {}", ext_bar.payload);
    let ep = bar_sess.call_tool(
        "cad_run_fem",
        &json!({
            "analysis_type": "elastoplastic",
            "grid_resolution": 5,
            "fixed_side": "bottom",
            "load_side": "top",
            "force_n": [0.0, 320000.0, 0.0],
            "tangent_modulus_ratio": 0.05,
            "num_load_steps": 4
        }),
    );
    assert!(!ep.is_error, "elastoplastic FEM failed: {}", ep.payload);
    assert_eq!(ep.payload["analysis_type"].as_str(), Some("elastoplastic"));
    assert_eq!(ep.payload["converged"].as_bool(), Some(true));
    assert!(ep.payload["yielded_element_count"].as_u64().unwrap() > 0);
    assert!(ep.payload["max_equiv_plastic_strain"].as_f64().unwrap() > 0.0);
}

#[test]
fn mcp_closed_loop_plan_and_independent_verify_engineering() {
    let mut sess = AgentSession::new_empty("AI_Flange");
    // 1. Plan engineering requirements deterministically
    let plan_res = sess.call_tool(
        "cad_plan_engineering_design",
        &json!({
            "part_name": "AI_Flange_DN100",
            "part_type": "flange",
            "material": "42CrMo4",
            "outer_dia_mm": 100.0,
            "bore_dia_mm": 36.0,
            "length_or_thickness_mm": 16.0,
            "bolt_count": 6,
            "bolt_circle_dia_mm": 74.0,
            "bolt_hole_dia_mm": 9.0,
            "fit_hole_zone": "H7",
            "fit_shaft_zone": "g6",
            "max_mass_kg": 1.2
        }),
    );
    assert!(!plan_res.is_error, "{}", plan_res.payload);
    assert_eq!(plan_res.payload["ready_to_model"], true);
    let verification_spec = plan_res.payload["verification_spec"].clone();

    // 2. Model the flange using the planned parameters
    let sk = sess.call_tool(
        "cad_add_sketch",
        &json!({
            "name": "FlangeProfile",
            "plane": "top",
            "entities": [
                { "type": "circle", "cx": 0.0, "cy": 0.0, "radius": 50.0 },
                { "type": "circle", "cx": 0.0, "cy": 0.0, "radius": 18.0 }
            ]
        }),
    );
    assert!(!sk.is_error, "{}", sk.payload);
    let sk_id = sk.payload["feature_id"].as_u64().unwrap();

    let ext = sess.call_tool(
        "cad_add_feature",
        &json!({
            "type": "extrude_boss",
            "name": "FlangeDisc",
            "sketch_id": sk_id,
            "depth_mm": 16.0
        }),
    );
    assert!(!ext.is_error, "{}", ext.payload);

    let pat = sess.call_tool(
        "cad_add_feature",
        &json!({
            "type": "circular_hole_pattern",
            "name": "Bolts6xM8",
            "plane": "top",
            "offset_mm": 16.0,
            "bolt_circle_dia_mm": 74.0,
            "hole_dia_mm": 9.0,
            "count": 6,
            "depth_mm": 18.0,
            "through_all": true
        }),
    );
    assert!(!pat.is_error, "{}", pat.payload);

    // 3. Independently verify the built model against the plan's EngineeringSpec
    let ver = sess.call_tool(
        "cad_verify_engineering",
        &json!({ "spec": verification_spec }),
    );
    assert!(!ver.is_error, "{}", ver.payload);
    assert_eq!(ver.payload["verdict"], "PASS", "{}", ver.payload);
    assert_eq!(ver.payload["failed_count"], 0);
}

#[test]
fn mcp_variable_radius_fillet_and_multi_thickness_shell() {
    let mut sess = AgentSession::new_empty("McpVarFilletShell");
    let sk = sess.call_tool(
        "cad_add_sketch",
        &json!({
            "name": "Rect",
            "plane": "top",
            "entities": [
                { "type": "rectangle", "x": -30.0, "y": -20.0, "width": 60.0, "height": 40.0 }
            ]
        }),
    );
    assert!(!sk.is_error, "{}", sk.payload);
    let sk_id = sk.payload["feature_id"].as_u64().unwrap();
    let ext = sess.call_tool(
        "cad_add_feature",
        &json!({ "type": "extrude_boss", "sketch_id": sk_id, "depth_mm": 30.0 }),
    );
    assert!(!ext.is_error, "{}", ext.payload);

    // Inspect edges & pick a 30 mm vertical edge
    let topo_e = sess.call_tool("cad_inspect_topology", &json!({ "kind": "edges" }));
    let vert_eid = topo_e.payload["edges"]
        .as_array()
        .unwrap()
        .iter()
        .find(|e| (e["length_mm"].as_f64().unwrap_or(0.0) - 30.0).abs() < 0.5)
        .expect("30 mm vertical edge")["id"]
        .as_u64()
        .unwrap();

    let vf = sess.call_tool(
        "cad_add_feature",
        &json!({
            "type": "fillet",
            "name": "VarFillet",
            "edge_ids": [vert_eid],
            "radius_mm": 2.5,
            "radius_end_mm": 6.0
        }),
    );
    assert!(!vf.is_error, "{}", vf.payload);

    let topo_f = sess.call_tool(
        "cad_inspect_topology",
        &json!({ "kind": "faces", "planar_only": true }),
    );
    let faces = topo_f.payload["faces"].as_array().unwrap();
    let top_fid = faces
        .iter()
        .find(|f| f["normal"][1].as_f64().unwrap_or(0.0) > 0.9)
        .expect("top face")["id"]
        .as_u64()
        .unwrap();
    let bot_fid = faces
        .iter()
        .find(|f| f["normal"][1].as_f64().unwrap_or(0.0) < -0.9)
        .expect("bottom face")["id"]
        .as_u64()
        .unwrap();

    let ms = sess.call_tool(
        "cad_add_feature",
        &json!({
            "type": "shell",
            "name": "MultiShell",
            "remove_face_ids": [top_fid],
            "thickness_mm": 2.0,
            "face_thickness_overrides": [{ "face_id": bot_fid, "thickness_mm": 5.0 }]
        }),
    );
    assert!(!ms.is_error, "{}", ms.payload);
}

#[test]
fn mcp_assembly_in_context_links_and_instancing_report() {
    let mut sess = AgentSession::new_empty("McpAsmTest");
    let res = sess.call_tool(
        "cad_assembly_run",
        &json!({
            "mode": "custom",
            "name": "McpTopDownAsm",
            "components": [
                {
                    "name": "MasterPlate",
                    "source": "box",
                    "size_mm": [60.0, 20.0, 60.0],
                    "depth_param": "MasterH",
                    "translation_mm": [0.0, 0.0, 0.0],
                    "fixed": true
                },
                {
                    "name": "DrivenBlock",
                    "source": "box",
                    "size_mm": [40.0, 5.0, 40.0],
                    "depth_param": "DrivenH",
                    "translation_mm": [100.0, 0.0, 0.0],
                    "fixed": true
                },
                {
                    "name": "TwinPlate",
                    "source": "box",
                    "size_mm": [60.0, 20.0, 60.0],
                    "depth_param": "MasterH",
                    "translation_mm": [200.0, 0.0, 0.0],
                    "fixed": true
                }
            ],
            "in_context_links": [
                {
                    "name": "MasterToDriven",
                    "source_comp_id": 1,
                    "source_kind": "global_param",
                    "source_param": "MasterH",
                    "target_comp_id": 2,
                    "target_param": "DrivenH",
                    "scale": 1.5,
                    "offset_mm": 2.0
                }
            ]
        }),
    );
    assert!(!res.is_error, "{}", res.payload);
    let links = res.payload["in_context_resolved"].as_array().unwrap();
    assert_eq!(links.len(), 1);
    assert_eq!(links[0]["ok"].as_bool(), Some(true));
    assert!((links[0]["applied_value"].as_f64().unwrap() - 32.0).abs() < 1e-6);
    // DrivenBlock: 40 x 40 x 32 = 51200 mm^3
    let comps = res.payload["components"].as_array().unwrap();
    let driven_vol = comps[1]["volume_mm3"].as_f64().unwrap();
    assert!(
        (driven_vol - 40.0 * 40.0 * 32.0).abs() < 1.0,
        "Expected driven block vol 51200, got {driven_vol}"
    );
    // MasterPlate + TwinPlate share identical geometry_key -> 3 instances collapse to 2 unique meshes
    assert_eq!(
        res.payload["instancing"]["total_instances"].as_u64(),
        Some(3)
    );
    assert_eq!(res.payload["instancing"]["unique_meshes"].as_u64(), Some(2));
    assert_eq!(
        res.payload["instancing"]["draw_calls_saved"].as_u64(),
        Some(1)
    );
}

#[test]
fn mcp_v7_exports_3mf_step_ap242_pmi_and_urdf() {
    let mut sess = AgentSession::new_sample_flange();
    let tmp_dir = std::env::temp_dir().join(format!("hainbuch_mcp_v7_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    std::fs::create_dir_all(&tmp_dir).unwrap();

    // 1. 3MF Export
    let p_3mf = tmp_dir.join("flange.3mf");
    let r_3mf = sess.call_tool(
        "cad_export",
        &json!({ "format": "3mf", "output_path": p_3mf.to_string_lossy() }),
    );
    assert!(!r_3mf.is_error, "3MF failed: {}", r_3mf.payload);
    assert!(p_3mf.exists() && r_3mf.payload["triangle_count"].as_u64().unwrap() > 50);

    // 2. Annotate drawing with Offset Section + Broken View + GD&T, then export STEP AP242 + PMI
    let r_ann = sess.call_tool(
        "cad_drawing_annotate",
        &json!({
            "title": "Flansch_AP242",
            "gdt_callouts": [{ "symbol": "flatness", "tolerance_mm": 0.02, "datum": "A" }],
            "offset_sections": [{ "label": "C", "step_offsets_mm": [-4.0, 4.0], "axis": "Z" }],
            "broken_views": [{ "view_name": "front", "axis": "X", "break_start_mm": -15.0, "break_end_mm": 15.0, "visual_gap_mm": 6.0 }]
        }),
    );
    assert!(!r_ann.is_error, "annotate failed: {}", r_ann.payload);

    let p_ap242 = tmp_dir.join("flange_ap242.step");
    let r_ap = sess.call_tool(
        "cad_export",
        &json!({ "format": "step_ap242", "output_path": p_ap242.to_string_lossy() }),
    );
    assert!(!r_ap.is_error, "AP242 failed: {}", r_ap.payload);
    assert_eq!(r_ap.payload["schema"].as_str(), Some("AP242DIS"));
    assert!(p_ap242.exists() && p_ap242.with_extension("pmi.json").exists());

    // 3. URDF Robotics Assembly Export
    let p_urdf = tmp_dir.join("chuck_system.urdf");
    let r_urdf = sess.call_tool(
        "cad_assembly_run",
        &json!({
            "mode": "sample_chuck",
            "export_urdf_path": p_urdf.to_string_lossy()
        }),
    );
    assert!(!r_urdf.is_error, "URDF failed: {}", r_urdf.payload);
    assert!(p_urdf.exists());
    assert!(
        r_urdf.payload["urdf_export"]["link_count"]
            .as_u64()
            .unwrap()
            >= 3
    );

    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn convert_sheet_metal_commits_feature_and_edit_suppress_cascades_and_pipe_routing_edits() {
    let base = PrivateTempDir::new("agent_audit_fixes").expect("temp dir");
    let ws = base.path().join("ws");
    std::fs::create_dir_all(&ws).unwrap();

    // 1. Build a 120 x 80 x 2 mm flat plate via sketch + extrude, then convert to SheetMetal
    let mut sess = AgentSession::new_empty("FlatPlate").with_workspace_root(Some(ws.clone()));
    let sk = sess.call_tool(
        "cad_add_sketch",
        &json!({
            "plane": "Top",
            "entities": [{ "type": "rectangle", "cx": 0.0, "cy": 0.0, "width": 120.0, "height": 80.0 }]
        }),
    );
    assert!(!sk.is_error, "sketch failed: {}", sk.payload);
    let sk_id = sk.payload["feature_id"].as_u64().unwrap();
    let boss = sess.call_tool(
        "cad_add_feature",
        &json!({ "type": "extrude_boss", "sketch_id": sk_id, "depth_mm": 2.0 }),
    );
    assert!(!boss.is_error, "boss failed: {}", boss.payload);

    // 2. Suppressing parent sketch must cascade-suppress child extrude_boss cleanly without auto-rollback error
    let sup = sess.call_tool(
        "cad_edit_feature",
        &json!({ "feature_id": sk_id, "action": "suppress" }),
    );
    assert!(
        !sup.is_error,
        "DAG cascade suppress failed: {}",
        sup.payload
    );
    assert_eq!(
        sup.payload["extra"]["cascaded_feature_ids"]
            .as_array()
            .unwrap()
            .len(),
        1
    );
    let unsup_sk = sess.call_tool(
        "cad_edit_feature",
        &json!({ "feature_id": sk_id, "action": "unsuppress" }),
    );
    assert!(!unsup_sk.is_error);
    let boss_id = boss.payload["feature_id"].as_u64().unwrap();
    let unsup_boss = sess.call_tool(
        "cad_edit_feature",
        &json!({ "feature_id": boss_id, "action": "unsuppress" }),
    );
    assert!(!unsup_boss.is_error);

    // 3. cad_convert_sheet_metal must commit SheetMetal into self.doc AND create nested dxf_out_path directory
    let conv = sess.call_tool(
        "cad_convert_sheet_metal",
        &json!({
            "name": "ConvertedPlate",
            "dxf_out_path": "nested/laser/flat.dxf"
        }),
    );
    assert!(
        !conv.is_error,
        "cad_convert_sheet_metal failed: {}",
        conv.payload
    );
    assert!(ws.join("nested/laser/flat.dxf").is_file());
    assert!(
        sess.doc
            .features
            .iter()
            .any(|f| !f.suppressed && matches!(f.kind, FeatureKind::SheetMetal { .. })),
        "cad_convert_sheet_metal must commit an active SheetMetal feature into self.doc"
    );

    // 4. PipeRouting set_fields via cad_edit_feature
    let mut pipe_sess = AgentSession::new_empty("PipeEdit");
    let pr = pipe_sess.call_tool(
        "cad_add_feature",
        &json!({ "type": "pipe_routing", "schedule": "DN25" }),
    );
    assert!(!pr.is_error, "pipe_routing add failed: {}", pr.payload);
    let pr_id = pr.payload["feature_id"].as_u64().unwrap();
    let pr_edit = pipe_sess.call_tool(
        "cad_edit_feature",
        &json!({
            "feature_id": pr_id,
            "action": "set_fields",
            "fields": { "schedule": "DN40", "bend_radius_mm": 80.0 }
        }),
    );
    assert!(
        !pr_edit.is_error,
        "pipe_routing set_fields failed: {}",
        pr_edit.payload
    );
}

#[test]
fn workspace_sandbox_rejects_step_ap242_pmi_sidecar_and_urdf_meshes_symlink_escapes() {
    let base = PrivateTempDir::new("companion_sandbox").expect("temp dir");
    let ws = base.path().join("workspace");
    let outside = base.path().join("outside");
    std::fs::create_dir_all(&ws).unwrap();
    std::fs::create_dir_all(&outside).unwrap();

    let outside_pmi = outside.join("victim.pmi.json");
    std::fs::write(&outside_pmi, "{\"untouched\":true}").unwrap();

    let mut sess = AgentSession::new_sample_flange().with_workspace_root(Some(ws.clone()));

    #[cfg(unix)]
    {
        // 1a. STEP AP242 sidecar <stem>.pmi.json is a symlink escaping workspace_root -> MUST fail before writing STEP or PMI
        std::os::unix::fs::symlink(&outside_pmi, ws.join("escaped_ap.pmi.json")).unwrap();
        let bad_ap = sess.call_tool(
            "cad_export",
            &json!({
                "format": "step_ap242",
                "output_path": "escaped_ap.step"
            }),
        );
        assert!(
            bad_ap.is_error,
            "step_ap242 with escaping .pmi.json symlink must be rejected: {}",
            bad_ap.payload
        );
        assert!(
            !ws.join("escaped_ap.step").exists(),
            "STEP file must not be written when companion .pmi.json fails sandbox check"
        );
        assert_eq!(
            std::fs::read_to_string(&outside_pmi).unwrap(),
            "{\"untouched\":true}"
        );

        // 1b. STEP AP242 sidecar <stem>.pmi.json is a dangling symlink pointing outside workspace_root
        std::os::unix::fs::symlink(
            outside.join("dangling_new.pmi.json"),
            ws.join("dangling_ap.pmi.json"),
        )
        .unwrap();
        let bad_dangling_ap = sess.call_tool(
            "cad_export",
            &json!({
                "format": "step_ap242",
                "output_path": "dangling_ap.step"
            }),
        );
        assert!(
            bad_dangling_ap.is_error,
            "step_ap242 with dangling .pmi.json symlink must be rejected"
        );
        assert!(!outside.join("dangling_new.pmi.json").exists());

        // 2a. URDF companion <stem>_meshes is a symlink escaping workspace_root -> MUST fail before export_urdf
        let outside_meshes = outside.join("ext_meshes");
        std::fs::create_dir_all(&outside_meshes).unwrap();
        std::os::unix::fs::symlink(&outside_meshes, ws.join("evil_bot_meshes")).unwrap();
        let bad_urdf_dir = sess.call_tool(
            "cad_assembly_run",
            &json!({
                "mode": "sample_chuck",
                "export_urdf_path": "evil_bot.urdf"
            }),
        );
        assert!(
            bad_urdf_dir.is_error,
            "URDF export with escaping <stem>_meshes symlink must be rejected: {}",
            bad_urdf_dir.payload
        );
        assert!(!ws.join("evil_bot.urdf").exists());
        assert_eq!(std::fs::read_dir(&outside_meshes).unwrap().count(), 0);

        // 2b. URDF companion <stem>_meshes is an existing directory containing an escaping symlink -> MUST fail
        let sneaky_meshes = ws.join("sneaky_bot_meshes");
        std::fs::create_dir_all(&sneaky_meshes).unwrap();
        std::os::unix::fs::symlink(
            outside.join("leaked_link.stl"),
            sneaky_meshes.join("chuck_body.stl"),
        )
        .unwrap();
        let bad_urdf_inner = sess.call_tool(
            "cad_assembly_run",
            &json!({
                "mode": "sample_chuck",
                "export_urdf_path": "sneaky_bot.urdf"
            }),
        );
        assert!(
            bad_urdf_inner.is_error,
            "URDF export with escaping symlink inside existing <stem>_meshes must be rejected: {}",
            bad_urdf_inner.payload
        );
        assert!(!outside.join("leaked_link.stl").exists());
    }

    // 3. Valid in-workspace STEP AP242 and URDF exports still succeed cleanly
    let ok_ap = sess.call_tool(
        "cad_export",
        &json!({
            "format": "step_ap242",
            "output_path": "clean/flange_ok.step"
        }),
    );
    assert!(
        !ok_ap.is_error,
        "clean step_ap242 failed: {}",
        ok_ap.payload
    );
    assert!(ws.join("clean/flange_ok.step").is_file());
    assert!(ws.join("clean/flange_ok.pmi.json").is_file());

    let ok_urdf = sess.call_tool(
        "cad_assembly_run",
        &json!({
            "mode": "sample_chuck",
            "export_urdf_path": "clean/chuck_ok.urdf"
        }),
    );
    assert!(!ok_urdf.is_error, "clean URDF failed: {}", ok_urdf.payload);
    assert!(ws.join("clean/chuck_ok.urdf").is_file());
    assert!(ws.join("clean/chuck_ok_meshes").is_dir());
}

#[test]
fn parameter_parity_aliases_chamfer_mirror_weldment_sheet_tree_and_nonlinear_fem_iters() {
    // 1. Verify cad_add_feature inputSchema exposes all feature types and parameter aliases
    let tools = crate::mcp::tool_definitions();
    let add_feat = tools
        .as_array()
        .unwrap()
        .iter()
        .find(|t| t["name"] == "cad_add_feature")
        .expect("cad_add_feature");
    let props = add_feat["inputSchema"]["properties"].as_object().unwrap();
    let type_enum: Vec<&str> = props["type"]["enum"]
        .as_array()
        .expect("cad_add_feature type enum")
        .iter()
        .filter_map(|v| v.as_str())
        .collect();
    for expected_type in [
        "asymmetric_chamfer",
        "mirror_body",
        "mirror",
        "surface_trim",
        "surface_extend",
        "boundary_patch_g2",
        "guide_loft",
        "curve_driven_pattern",
        "weldment_frame",
        "pipe_routing",
        "sheet_base_flange",
        "sheet_edge_flange",
        "sheet_unfold",
        "multi_sketch_loft",
        "boolean_combine",
        "import_step",
        "linear_pattern",
        "circular_body_pattern",
        "sketch_3d",
    ] {
        assert!(
            type_enum.contains(&expected_type),
            "cad_add_feature type enum missing '{expected_type}'"
        );
    }
    for expected_prop in [
        "dist1_mm",
        "dist2_mm",
        "d1_mm",
        "d2_mm",
        "plane",
        "mirror_plane",
        "fuse",
        "lines",
        "splines",
        "helices",
        "profile",
        "members",
        "segments",
        "count_x",
        "spacing_x_mm",
        "count_z",
        "spacing_z_mm",
        "axis_plane",
        "axis_ref",
        "total_angle_deg",
        "op",
        "secondary_sketch_id",
        "path",
        "sketch_ids",
        "base_width_mm",
        "base_depth_mm",
        "edge",
        "unfolded",
    ] {
        assert!(
            props.contains_key(expected_prop),
            "cad_add_feature properties missing '{expected_prop}'"
        );
    }

    // 2. Test asymmetric_chamfer with d1_mm/d2_mm + mirror with mirror_plane
    let mut sess = AgentSession::new_empty("AliasPart");
    let sk = sess.call_tool(
        "cad_add_sketch",
        &json!({
            "plane": "top",
            "entities": [{ "type": "rectangle", "cx": 15.0, "cy": 0.0, "width": 30.0, "height": 20.0 }]
        }),
    );
    assert!(!sk.is_error);
    let sk_id = sk.payload["feature_id"].as_u64().unwrap();
    let ext = sess.call_tool(
        "cad_add_feature",
        &json!({ "type": "extrude_boss", "sketch_id": sk_id, "depth_mm": 16.0 }),
    );
    assert!(!ext.is_error);
    let vol_half = ext.payload["mass_properties"]["volume_mm3"]
        .as_f64()
        .unwrap();

    let topo = sess.call_tool("cad_inspect_topology", &json!({ "kind": "edges" }));
    let eid = topo.payload["edges"][0]["id"].as_u64().unwrap();
    let ach = sess.call_tool(
        "cad_add_feature",
        &json!({
            "type": "asymmetric_chamfer",
            "edge_ids": [eid],
            "d1_mm": 1.5,
            "d2_mm": 2.5
        }),
    );
    assert!(
        !ach.is_error,
        "asymmetric_chamfer d1_mm/d2_mm failed: {}",
        ach.payload
    );
    let ach_id = ach.payload["feature_id"].as_u64().unwrap();
    let ach_edit = sess.call_tool(
        "cad_edit_feature",
        &json!({
            "feature_id": ach_id,
            "action": "set_fields",
            "fields": { "d1_mm": 1.0, "d2_mm": 2.0 }
        }),
    );
    assert!(
        !ach_edit.is_error,
        "edit d1_mm/d2_mm failed: {}",
        ach_edit.payload
    );

    let mir = sess.call_tool(
        "cad_add_feature",
        &json!({
            "type": "mirror",
            "mirror_plane": "right",
            "fuse": true
        }),
    );
    assert!(
        !mir.is_error,
        "mirror + mirror_plane failed: {}",
        mir.payload
    );
    let vol_mirrored = mir.payload["mass_properties"]["volume_mm3"]
        .as_f64()
        .unwrap();
    assert!(
        vol_mirrored > vol_half * 1.8,
        "expected mirrored fused volume ~2x ({vol_half} -> {vol_mirrored})"
    );

    // 3. Test weldment_frame with segments + tree-native sheet_base_flange / sheet_edge_flange / sheet_unfold
    let mut w_sess = AgentSession::new_empty("WeldmentSegments");
    let wf = w_sess.call_tool(
        "cad_add_feature",
        &json!({
            "type": "weldment_frame",
            "profile": "SHS40x40x3",
            "segments": [
                [[0.0, 0.0, 0.0], [200.0, 0.0, 0.0]],
                { "start": [200.0, 0.0, 0.0], "end": [200.0, 0.0, 150.0] }
            ]
        }),
    );
    assert!(
        !wf.is_error,
        "weldment_frame segments failed: {}",
        wf.payload
    );

    let mut sm_tree = AgentSession::new_empty("TreeSheet");
    let sbf = sm_tree.call_tool(
        "cad_add_feature",
        &json!({
            "type": "sheet_base_flange",
            "base_width_mm": 80.0,
            "base_depth_mm": 50.0,
            "thickness_mm": 2.0
        }),
    );
    assert!(!sbf.is_error, "sheet_base_flange failed: {}", sbf.payload);
    let sef = sm_tree.call_tool(
        "cad_add_feature",
        &json!({
            "type": "sheet_edge_flange",
            "edge": "pos_x",
            "length_mm": 25.0,
            "angle_deg": 90.0,
            "direction": "up"
        }),
    );
    assert!(!sef.is_error, "sheet_edge_flange failed: {}", sef.payload);
    let sunf = sm_tree.call_tool(
        "cad_add_feature",
        &json!({
            "type": "sheet_unfold",
            "unfolded": true
        }),
    );
    assert!(!sunf.is_error, "sheet_unfold failed: {}", sunf.payload);

    // 4. Test cad_iso286_fit nominal_dia_mm alias
    let fit = sm_tree.call_tool(
        "cad_iso286_fit",
        &json!({
            "nominal_dia_mm": 25.0,
            "hole_zone": "H7",
            "shaft_zone": "g6"
        }),
    );
    assert!(
        !fit.is_error,
        "cad_iso286_fit nominal_dia_mm failed: {}",
        fit.payload
    );

    // 5. Test cad_run_fem validation & wiring of load_steps and max_newton_iters
    let bad_iters = sess.call_tool(
        "cad_run_fem",
        &json!({
            "analysis_type": "elastoplastic",
            "grid_resolution": 4,
            "force_n": [0.0, -5000.0, 0.0],
            "max_newton_iters": 1
        }),
    );
    assert!(
        bad_iters.is_error,
        "max_newton_iters < 2 must fail validation: {}",
        bad_iters.payload
    );
    let bad_steps = sess.call_tool(
        "cad_run_fem",
        &json!({
            "analysis_type": "nlgeom",
            "grid_resolution": 4,
            "force_n": [0.0, -5000.0, 0.0],
            "load_steps": 0
        }),
    );
    assert!(
        bad_steps.is_error,
        "load_steps=0 must fail validation: {}",
        bad_steps.payload
    );
    let ok_nl = sess.call_tool(
        "cad_run_fem",
        &json!({
            "analysis_type": "nlgeom",
            "grid_resolution": 4,
            "fixed_side": "bottom",
            "load_side": "top",
            "force_n": [0.0, -2000.0, 0.0],
            "load_steps": 3,
            "max_newton_iters": 15
        }),
    );
    assert!(
        !ok_nl.is_error,
        "nlgeom with load_steps + max_newton_iters failed: {}",
        ok_nl.payload
    );
    assert_eq!(ok_nl.payload["num_load_steps"], 3);
    assert_eq!(ok_nl.payload["max_newton_iters"], 15);
    assert_eq!(ok_nl.payload["within_newton_budget"], true);
}

#[test]
fn transactional_undo_integrity_on_failed_sheet_metal_export_and_missing_design_table_config() {
    let base = PrivateTempDir::new("undo_integrity").expect("temp dir");
    let ws = base.path().join("ws");
    std::fs::create_dir_all(ws.join("existing_dir_as_dxf")).unwrap();

    let mut sess = AgentSession::new_empty("BasePlate").with_workspace_root(Some(ws.clone()));
    assert!(!sess.history.can_undo());
    assert!(!sess.history.can_redo());

    // 1. cad_design_table("activate") on nonexistent config MUST NOT push onto undo history or clear redo
    let sk = sess.call_tool(
        "cad_add_sketch",
        &json!({
            "plane": "top",
            "entities": [{ "type": "rectangle", "cx": 0.0, "cy": 0.0, "width": 80.0, "height": 50.0 }]
        }),
    );
    assert!(!sk.is_error);
    let sk_id = sk.payload["feature_id"].as_u64().unwrap();
    let boss = sess.call_tool(
        "cad_add_feature",
        &json!({ "type": "extrude_boss", "sketch_id": sk_id, "depth_mm": 2.0 }),
    );
    assert!(!boss.is_error);

    // Add a second feature and undo it so BOTH can_undo() == true AND can_redo() == true!
    let pt = sess.call_tool(
        "cad_add_feature",
        &json!({ "type": "ref_point", "position": [1.0, 2.0, 3.0] }),
    );
    assert!(!pt.is_error);
    let _ = sess.call_tool("cad_undo_redo", &json!({ "action": "undo" }));
    assert!(sess.history.can_undo());
    assert!(
        sess.history.can_redo(),
        "redo stack should hold undone ref_point"
    );
    let feat_count_baseline = sess.doc.features.len();

    let bad_cfg = sess.call_tool(
        "cad_design_table",
        &json!({ "action": "activate", "config_name": "DoesNotExist" }),
    );
    assert!(bad_cfg.is_error);
    assert!(
        sess.history.can_redo(),
        "failed cad_design_table(activate) must not push undo or wipe redo stack"
    );
    assert_eq!(sess.doc.features.len(), feat_count_baseline);

    // 2. cad_sheet_metal failing during DXF write (target is a directory) MUST NOT mutate doc or push undo / wipe redo
    let bad_sm_write = sess.call_tool(
        "cad_sheet_metal",
        &json!({
            "name": "ShouldRollback",
            "export_dxf_path": "existing_dir_as_dxf"
        }),
    );
    assert!(
        bad_sm_write.is_error,
        "writing DXF to an existing directory must return error"
    );
    assert_eq!(
        sess.doc.features.len(),
        feat_count_baseline,
        "failed cad_sheet_metal DXF write must roll back self.doc"
    );
    assert!(
        sess.history.can_redo(),
        "failed cad_sheet_metal DXF write must not push undo or wipe redo stack"
    );

    // 3. cad_convert_sheet_metal failing sandbox or DXF write MUST NOT suppress features or push undo / wipe redo
    let bad_conv_sandbox = sess.call_tool(
        "cad_convert_sheet_metal",
        &json!({
            "export_dxf_path": "../outside.dxf"
        }),
    );
    assert!(bad_conv_sandbox.is_error);
    assert!(sess.doc.features.iter().all(|f| !f.suppressed));
    assert!(sess.history.can_redo());

    let bad_conv_write = sess.call_tool(
        "cad_convert_sheet_metal",
        &json!({
            "dxf_out_path": "existing_dir_as_dxf"
        }),
    );
    assert!(bad_conv_write.is_error);
    assert_eq!(sess.doc.features.len(), feat_count_baseline);
    assert!(
        sess.doc.features.iter().all(|f| !f.suppressed),
        "failed cad_convert_sheet_metal DXF write must not leave prior features suppressed"
    );
    assert!(
        sess.history.can_redo(),
        "failed cad_convert_sheet_metal DXF write must not push undo or wipe redo stack"
    );
}
