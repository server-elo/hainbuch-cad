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

#[test]
fn mcp_cad_tolerance_scan_runs_360_scan_defeature_and_sandboxed_calculix_export() {
    let base = PrivateTempDir::new("tol_scan_v12").expect("temp dir");
    let ws = base.path().join("ws");
    let outside = base.path().join("outside");
    std::fs::create_dir_all(&ws).unwrap();
    std::fs::create_dir_all(&outside).unwrap();

    let mut sess = AgentSession::new_sample_flange().with_workspace_root(Some(ws.clone()));
    assert!(AgentSession::is_known_tool("cad_tolerance_scan"));

    // Add a cosmetic text engraving so defeature_preview suppresses at least one non-functional feature
    let engr = sess.call_tool(
        "cad_add_feature",
        &json!({
            "type": "text_engrave",
            "name": "Seriennummer_Logo",
            "text": "HB12",
            "height_mm": 4.0,
            "depth_mm": 0.4,
            "plane": "top"
        }),
    );
    assert!(
        !engr.is_error,
        "text_engrave setup failed: {}",
        engr.payload
    );

    // 1. Defeature preview mode
    let def_res = sess.call_tool(
        "cad_tolerance_scan",
        &json!({
            "mode": "defeature_preview",
            "max_chamfer_fillet_mm": 1.5
        }),
    );
    assert!(
        !def_res.is_error,
        "defeature_preview failed: {}",
        def_res.payload
    );
    assert_eq!(def_res.payload["mode"], "defeature_preview");
    let suppressed_names = def_res.payload["suppressed_names"]
        .as_array()
        .expect("suppressed_names array");
    assert!(
        suppressed_names
            .iter()
            .any(|v| v.as_str().is_some_and(|s| s.contains("Seriennummer_Logo"))),
        "cosmetic engraving should be suppressed by defeature_preview, got: {:?}",
        suppressed_names
    );
    assert!(
        def_res.payload["triangle_count_before"]
            .as_u64()
            .unwrap_or(0)
            > 0
    );
    assert!(
        def_res.payload["triangle_count_after"]
            .as_u64()
            .unwrap_or(0)
            > 0
    );

    // 2. 360° Angst-Toleranzen scan mode
    let scan_res = sess.call_tool(
        "cad_tolerance_scan",
        &json!({
            "mode": "scan",
            "axial_draw_force_n": 42000.0,
            "spindle_rpm": 6000.0,
            "sample_count": 96
        }),
    );
    assert!(!scan_res.is_error, "scan failed: {}", scan_res.payload);
    assert_eq!(scan_res.payload["mode"], "scan");
    assert_eq!(scan_res.payload["sample_count"], 96);
    assert!(
        scan_res.payload["effective_radial_clamping_force_n"]
            .as_f64()
            .unwrap()
            > 10_000.0
    );
    assert!(
        scan_res.payload["elastic_averaging_gain_pct"]
            .as_f64()
            .unwrap()
            > 0.0
    );
    let items = scan_res.payload["items"].as_array().expect("items array");
    assert_eq!(items.len(), 6);
    assert!(
        items.iter().any(|it| matches!(
            it["traffic_light"].as_str(),
            Some("GreenLoosen" | "RedOverconstrained")
        )),
        "scan should identify safe loosening or overconstraint items: {}",
        scan_res.payload
    );
    assert!(
        scan_res.payload["total_safe_cost_saving_pct"]
            .as_f64()
            .unwrap()
            > 0.0
    );

    // 3. Full mode + sandboxed CalculiX .inp export
    let full_res = sess.call_tool(
        "cad_tolerance_scan",
        &json!({
            "mode": "full",
            "spindle_rpm": 5500.0,
            "sample_count": 64,
            "grid_resolution": 4,
            "auto_defeature": true,
            "output_path": "fem/chuck_nonlinear.inp"
        }),
    );
    assert!(!full_res.is_error, "full mode failed: {}", full_res.payload);
    assert_eq!(full_res.payload["mode"], "full");
    assert!(full_res.payload["defeature_report"].is_object());
    assert!(full_res.payload["scan_report"]["items"]
        .as_array()
        .is_some_and(|a| a.len() == 6));
    assert!(
        full_res.payload["calculix_export"]["element_count"]
            .as_u64()
            .unwrap_or(0)
            > 0
    );
    assert!(
        full_res.payload["calculix_export"]["bolt_pretension_sections"]
            .as_u64()
            .unwrap_or(0)
            >= 1
    );
    let inp_path = ws.join("fem/chuck_nonlinear.inp");
    assert!(
        inp_path.is_file(),
        "CalculiX .inp file must exist in workspace"
    );
    let inp_text = std::fs::read_to_string(&inp_path).unwrap();
    assert!(inp_text.contains("*NODE"));
    assert!(inp_text.contains("*ELEMENT, TYPE=C3D4"));
    assert!(inp_text.contains("*PRE-TENSION SECTION"));
    assert!(inp_text.contains("*SURFACE, TYPE=ELEMENT"));
    assert!(inp_text.contains("CENTRIF"));
    assert!(
        hainbuch_core::tolerance_scan::validate_calculix_inp(&inp_text).is_empty(),
        "single-part CalculiX .inp must pass validation"
    );

    // 4. Assembly inference from sandboxed .hcasm file
    let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
    let asm_path = ws.join("sample_chuck.hcasm");
    asm.save_to_file(&asm_path).unwrap();
    let asm_scan = sess.call_tool(
        "cad_tolerance_scan",
        &json!({
            "mode": "scan",
            "assembly_path": "sample_chuck.hcasm",
            "sample_count": 48
        }),
    );
    assert!(
        !asm_scan.is_error,
        "assembly_path scan failed: {}",
        asm_scan.payload
    );
    assert!(asm_scan.payload["source"]
        .as_str()
        .is_some_and(|s| s.starts_with("assembly_file:")));
    assert_eq!(asm_scan.payload["sample_count"], 48);

    // 5. Security: path traversal outside workspace root must be rejected for BOTH output_path and assembly_path!
    let bad_out = sess.call_tool(
        "cad_tolerance_scan",
        &json!({
            "mode": "export_calculix",
            "output_path": "../outside/pwned.inp",
            "grid_resolution": 4
        }),
    );
    assert!(
        bad_out.is_error,
        "output_path path traversal outside workspace root must be rejected"
    );
    assert!(!outside.join("pwned.inp").exists());

    let outside_asm = outside.join("secret.hcasm");
    asm.save_to_file(&outside_asm).unwrap();
    let bad_asm = sess.call_tool(
        "cad_tolerance_scan",
        &json!({
            "mode": "scan",
            "assembly_path": "../outside/secret.hcasm"
        }),
    );
    assert!(
        bad_asm.is_error,
        "assembly_path path traversal outside workspace root must be rejected"
    );

    #[cfg(unix)]
    {
        let sym_out = ws.join("escape_link.inp");
        std::os::unix::fs::symlink(outside.join("via_symlink.inp"), &sym_out).unwrap();
        let bad_sym = sess.call_tool(
            "cad_tolerance_scan",
            &json!({
                "mode": "export_calculix",
                "output_path": "escape_link.inp",
                "grid_resolution": 4
            }),
        );
        assert!(
            bad_sym.is_error,
            "symlink output_path escaping workspace must be rejected"
        );
        assert!(!outside.join("via_symlink.inp").exists());
    }
}

#[test]
fn mcp_cad_measure_supports_mesh_quality_balancing_gdt_and_stackup() {
    let base = PrivateTempDir::new("measure_metrology_v12").expect("temp dir");
    let ws = base.path().join("ws");
    std::fs::create_dir_all(&ws).unwrap();

    let mut sess = AgentSession::new_sample_flange().with_workspace_root(Some(ws.clone()));

    // 1. cad_get_state includes compact mesh_quality & inertia_kg_mm2
    let st = sess.call_tool("cad_get_state", &json!({}));
    assert!(!st.is_error, "cad_get_state failed: {}", st.payload);
    let mq = &st.payload["mesh_quality"];
    assert_eq!(mq["watertight"], true);
    assert!(mq["triangle_count"].as_u64().unwrap_or(0) > 10);
    assert_eq!(mq["boundary_edge_count"], 0);
    assert_eq!(mq["non_manifold_edge_count"], 0);
    assert!(mq["min_angle_deg"].as_f64().unwrap_or(0.0) > 0.0);
    assert!(mq["max_aspect_ratio"].as_f64().unwrap_or(0.0) >= 1.0);
    assert!(mq["brep_volume_error_pct"].as_f64().unwrap_or(99.0) < 2.0);
    assert!(mq["grade"].is_string());

    let inertia = &st.payload["inertia_kg_mm2"];
    assert!(inertia["ixx"].as_f64().unwrap_or(0.0) > 0.0);
    assert!(inertia["iyy"].as_f64().unwrap_or(0.0) > 0.0);
    assert!(inertia["izz"].as_f64().unwrap_or(0.0) > 0.0);
    assert!(inertia["i1"].as_f64().unwrap_or(0.0) > 0.0);
    assert!(inertia["i2"].as_f64().unwrap_or(0.0) >= inertia["i1"].as_f64().unwrap_or(0.0));
    assert!(inertia["i3"].as_f64().unwrap_or(0.0) >= inertia["i2"].as_f64().unwrap_or(0.0));
    let rog = inertia["radii_of_gyration_mm"]
        .as_array()
        .expect("rog array");
    assert_eq!(rog.len(), 3);
    assert!(rog[0].as_f64().unwrap_or(0.0) > 0.0);

    // 2. cad_measure mode='mesh_quality'
    let m_mq = sess.call_tool("cad_measure", &json!({ "mode": "mesh_quality" }));
    assert!(!m_mq.is_error, "mesh_quality failed: {}", m_mq.payload);
    assert_eq!(m_mq.payload["mode"], "mesh_quality");
    assert_eq!(m_mq.payload["watertight"], true);
    assert!(m_mq.payload["unique_welded_vertices"].as_u64().unwrap_or(0) > 4);
    assert!(m_mq.payload["mesh_volume_mm3"].as_f64().unwrap_or(0.0) > 0.0);

    // 3. cad_measure mode='mass_inertia_balancing' (explicit args + graceful defaults)
    let m_bal = sess.call_tool(
        "cad_measure",
        &json!({
            "mode": "mass_inertia_balancing",
            "rpm": 6000.0,
            "axis": "Y",
            "target_grade": "G2.5"
        }),
    );
    assert!(!m_bal.is_error, "balancing failed: {}", m_bal.payload);
    assert_eq!(m_bal.payload["mode"], "mass_inertia_balancing");
    assert!(
        m_bal.payload["inertia_kg_mm2"]["iyy"]
            .as_f64()
            .unwrap_or(0.0)
            > 0.0
    );
    assert_eq!(m_bal.payload["balancing_iso1940"]["rpm"], 6000.0);
    assert_eq!(m_bal.payload["balancing_iso1940"]["target_grade"], "G2_5");
    assert!(
        m_bal.payload["balancing_iso1940"]["polar_inertia_kg_mm2"]
            .as_f64()
            .unwrap_or(0.0)
            > 0.0
    );

    let m_bal_default = sess.call_tool("cad_measure", &json!({ "mode": "mass_inertia_balancing" }));
    assert!(
        !m_bal_default.is_error,
        "default balancing failed: {}",
        m_bal_default.payload
    );
    assert_eq!(m_bal_default.payload["balancing_iso1940"]["rpm"], 6000.0);

    // 4. cad_measure mode='gdt_runout'
    let m_gdt = sess.call_tool("cad_measure", &json!({ "mode": "gdt_runout" }));
    assert!(!m_gdt.is_error, "gdt_runout failed: {}", m_gdt.payload);
    assert_eq!(m_gdt.payload["mode"], "gdt_runout");
    assert!(m_gdt.payload["faces"]
        .as_array()
        .is_some_and(|a| !a.is_empty()));
    assert!(m_gdt.payload["datum_axis_face_id"].as_u64().is_some());
    assert!(m_gdt.payload["max_radial_runout_um"].as_f64().is_some());

    // 5. cad_measure mode='iso2768'
    let m_iso = sess.call_tool(
        "cad_measure",
        &json!({
            "mode": "iso2768",
            "nominal_mm": 50.0,
            "linear_class": "m",
            "geom_class": "K"
        }),
    );
    assert!(!m_iso.is_error, "iso2768 failed: {}", m_iso.payload);
    assert_eq!(m_iso.payload["designation"], "ISO 2768-mK");
    assert!((m_iso.payload["linear_limit_mm"].as_f64().unwrap() - 0.3).abs() < 1e-9);
    assert!((m_iso.payload["runout_mm"].as_f64().unwrap() - 0.2).abs() < 1e-9);
    assert!((m_iso.payload["flatness_straightness_mm"].as_f64().unwrap() - 0.2).abs() < 1e-9);

    // 6. cad_measure mode='tolerance_stackup'
    let m_stack = sess.call_tool(
        "cad_measure",
        &json!({
            "mode": "tolerance_stackup",
            "links": [
                { "name": "HousingDepth", "nominal_mm": 50.0, "plus_tol_mm": 0.05, "minus_tol_mm": -0.05, "sign": 1, "process_cpk": 1.33 },
                { "name": "SpacerWidth", "nominal_mm": 29.5, "plus_tol_mm": 0.02, "minus_tol_mm": -0.02, "sign": -1, "process_cpk": 1.33 },
                { "name": "RingThickness", "nominal_mm": 20.0, "plus_tol_mm": 0.03, "minus_tol_mm": -0.03, "sign": -1, "process_cpk": 1.0 }
            ],
            "target_min_mm": 0.35,
            "target_max_mm": 0.65
        }),
    );
    assert!(
        !m_stack.is_error,
        "tolerance_stackup failed: {}",
        m_stack.payload
    );
    assert_eq!(m_stack.payload["mode"], "tolerance_stackup");
    assert!((m_stack.payload["nominal_mm"].as_f64().unwrap() - 0.5).abs() < 1e-9);
    assert!((m_stack.payload["worst_case_half_band_mm"].as_f64().unwrap() - 0.1).abs() < 1e-9);
    assert_eq!(m_stack.payload["worst_case_passes"], true);
    assert_eq!(m_stack.payload["rss_passes"], true);
    assert!(m_stack.payload["cpk"].as_f64().unwrap() > 1.3);
    assert_eq!(m_stack.payload["contributors"].as_array().unwrap().len(), 3);

    // 7. Backward compatibility: single-face measurement still works unchanged
    let m_face = sess.call_tool("cad_measure", &json!({ "face_a": 1 }));
    assert!(!m_face.is_error, "single_face failed: {}", m_face.payload);
    assert_eq!(m_face.payload["mode"], "single_face");

    // 8. cad_verify_engineering exposes new v12 watertight/balancing/GD&T options
    let ver = sess.call_tool(
        "cad_verify_engineering",
        &json!({
            "require_watertight_mesh": true,
            "max_mesh_volume_error_pct": 2.0,
            "balancing_rpm": 6000.0,
            "target_balancing_grade": "G2.5",
            "verify_pmi_gdt": true
        }),
    );
    assert!(!ver.is_error, "verify failed: {}", ver.payload);
    assert!(ver.payload["mesh_quality"].is_object());
    assert!(ver.payload["inertia_kg_mm2"].is_object());
    assert!(ver.payload["balancing_report"].is_object());
    assert!(ver.payload["gdt_metrology"].is_object());
    assert_eq!(ver.payload["balancing_report"]["target_grade"], "G2_5");

    // 9. cad_export routes deflection_mm cleanly to OBJ & glTF exporters
    let obj_fine = sess.call_tool(
        "cad_export",
        &json!({
            "format": "obj",
            "output_path": "part_fine.obj",
            "deflection_mm": 0.05
        }),
    );
    let obj_coarse = sess.call_tool(
        "cad_export",
        &json!({
            "format": "obj",
            "output_path": "part_coarse.obj",
            "deflection_mm": 1.2
        }),
    );
    assert!(
        !obj_fine.is_error,
        "fine OBJ export failed: {}",
        obj_fine.payload
    );
    assert!(
        !obj_coarse.is_error,
        "coarse OBJ export failed: {}",
        obj_coarse.payload
    );
    assert!(
        obj_fine.payload["bytes_written"].as_u64().unwrap_or(0)
            > obj_coarse.payload["bytes_written"].as_u64().unwrap_or(0),
        "finer deflection_mm should produce a larger OBJ mesh than coarse deflection_mm"
    );

    let gltf_res = sess.call_tool(
        "cad_export",
        &json!({
            "format": "gltf",
            "output_path": "part_fine.gltf",
            "deflection_mm": 0.1
        }),
    );
    assert!(
        !gltf_res.is_error,
        "glTF export with deflection_mm failed: {}",
        gltf_res.payload
    );
    assert!(ws.join("part_fine.gltf").is_file());
}

#[test]
fn mcp_cad_openfoam_cfd_analyzes_exports_case_and_enforces_sandbox() {
    let base = PrivateTempDir::new("openfoam_cfd_v13").expect("temp dir");
    let ws = base.path().join("ws");
    let outside = base.path().join("outside");
    std::fs::create_dir_all(&ws).unwrap();
    std::fs::create_dir_all(&outside).unwrap();

    // 1. DN110 sample_flange has 6×Ø10.5 bolt holes and ZERO confirmed KSS passages:
    //    MUST fail closed (BoltOrFastenerHoleExcluded, 0 confirmed passages, score 0, 0 files created)!
    let mut dn110_sess = AgentSession::new_sample_flange().with_workspace_root(Some(ws.clone()));
    assert!(AgentSession::is_known_tool("cad_openfoam_cfd"));

    let an_dn110 = dn110_sess.call_tool("cad_openfoam_cfd", &json!({}));
    assert!(
        !an_dn110.is_error,
        "cad_openfoam_cfd analyze should return structured fail-closed payload: {}",
        an_dn110.payload
    );
    assert_eq!(an_dn110.payload["ok"], false);
    assert_eq!(an_dn110.payload["mode"], "analyze");
    assert!(an_dn110.payload["openfoam_installed"].is_boolean());
    assert_eq!(an_dn110.payload["overall_verdict"], "NOT_VERIFIED");
    assert_eq!(an_dn110.payload["flushing_verdict"], "NOT_VERIFIED");
    assert_eq!(an_dn110.payload["chip_evacuation_score"], 0.0);
    assert_eq!(an_dn110.payload["jet_velocity_m_s"], 0.0);
    assert_eq!(an_dn110.payload["total_flow_l_min"], 0.0);
    assert_eq!(
        an_dn110.payload["case_suitability"]["case_export_allowed"],
        false
    );
    assert_eq!(
        an_dn110.payload["confirmed_passages"]
            .as_array()
            .map(|a| a.len()),
        Some(0)
    );
    assert!(
        an_dn110.payload["discovered_candidates"]
            .as_array()
            .is_some_and(|a| !a.is_empty()
                && a.iter()
                    .all(|c| c["role"] == "BOLT_OR_FASTENER_HOLE_EXCLUDED")),
        "DN110 bolt holes must be excluded as BOLT_OR_FASTENER_HOLE_EXCLUDED: {}",
        an_dn110.payload["discovered_candidates"]
    );

    let dn110_blocked_dir = ws.join("cfd/dn110_must_not_exist");
    let exp_dn110 = dn110_sess.call_tool(
        "cad_openfoam_cfd",
        &json!({
            "mode": "export_case",
            "output_dir": "cfd/dn110_must_not_exist"
        }),
    );
    assert!(
        exp_dn110.is_error,
        "DN110 export_case without confirmed KSS passages must fail closed"
    );
    assert_eq!(
        exp_dn110.payload["details"]["solver_outcome"],
        "BLOCKED_BEFORE_EXPORT"
    );
    assert_eq!(exp_dn110.payload["details"]["files_written_count"], 0);
    assert!(
        !dn110_blocked_dir.exists(),
        "blocked DN110 export_case must write 0 files and not create target directory"
    );

    // 2. Positive control: 50x40x20 mm box with real Ø5x20 mm through-bore + explicit user
    //    confirmation (`confirmed_passage_face_ids`) + Emulsion 2 bar -> honest 1D screening + offline draft!
    let mut sess = AgentSession::new_empty("BoxThroughBore").with_workspace_root(Some(ws.clone()));
    let r_sk1 = sess.call_tool(
        "cad_add_sketch",
        &json!({
            "name": "BoxSk",
            "plane": "top",
            "entities": [
                { "type": "rectangle", "cx": 0.0, "cy": 0.0, "width": 50.0, "height": 40.0 }
            ]
        }),
    );
    assert!(!r_sk1.is_error, "box sketch failed: {}", r_sk1.payload);
    let r_ext = sess.call_tool(
        "cad_add_feature",
        &json!({ "type": "extrude_boss", "name": "BoxBoss", "depth_mm": 20.0 }),
    );
    assert!(!r_ext.is_error, "box extrude failed: {}", r_ext.payload);
    let r_sk2 = sess.call_tool(
        "cad_add_sketch",
        &json!({
            "name": "BoreSk",
            "plane": "top",
            "entities": [
                { "type": "circle", "cx": 0.0, "cy": 0.0, "radius": 2.5 }
            ]
        }),
    );
    assert!(!r_sk2.is_error, "bore sketch failed: {}", r_sk2.payload);
    let r_cut = sess.call_tool(
        "cad_add_feature",
        &json!({
            "type": "extrude_cut",
            "name": "ThroughBore_D5",
            "depth_mm": 20.0,
            "through_all": true
        }),
    );
    assert!(
        !r_cut.is_error,
        "through-bore cut failed: {}",
        r_cut.payload
    );

    // Unconfirmed through-bore MUST NOT auto-promote to confirmed passage
    let an_unconf = sess.call_tool(
        "cad_openfoam_cfd",
        &json!({ "mode": "analyze", "fluid": "emulsion", "supply_pressure_bar": 2.0 }),
    );
    assert_eq!(an_unconf.payload["ok"], false);
    assert_eq!(
        an_unconf.payload["case_suitability"]["case_export_allowed"],
        false
    );
    let bore_face_id = an_unconf.payload["discovered_candidates"]
        .as_array()
        .and_then(|arr| arr.first())
        .and_then(|c| c["face_id"].as_u64())
        .expect("discovered Ø5 through-bore candidate") as u32;

    // Explicit user confirmation of live bore face ID -> honest 1D screening (~15.92 m/s, ~18.75 L/min)
    let an_conf = sess.call_tool(
        "cad_openfoam_cfd",
        &json!({
            "mode": "analyze",
            "fluid": "emulsion",
            "supply_pressure_bar": 2.0,
            "spindle_rpm": 6000.0,
            "confirmed_passage_face_ids": [bore_face_id]
        }),
    );
    assert!(
        !an_conf.is_error && an_conf.payload["ok"] == true,
        "confirmed positive control analyze failed: {}",
        an_conf.payload
    );
    assert_eq!(an_conf.payload["overall_verdict"], "NOT_VERIFIED");
    assert_eq!(an_conf.payload["estimation"]["is_3d_cfd_proof"], false);
    assert_eq!(
        an_conf.payload["estimation"]["grants_production_approval"],
        false
    );
    assert_eq!(
        an_conf.payload["model_validity"]["status"],
        "INCOMPRESSIBLE_VALID"
    );
    assert_eq!(
        an_conf.payload["case_suitability"]["case_export_allowed"],
        true
    );
    let v_jet = an_conf.payload["jet_velocity_m_s"].as_f64().unwrap_or(0.0);
    let q_lmin = an_conf.payload["total_flow_l_min"].as_f64().unwrap_or(0.0);
    assert!(
        (v_jet - 15.92).abs() < 0.25,
        "expected ~15.92 m/s on Ø5x20 bore @ 2 bar, got {v_jet:.3}"
    );
    assert!(
        (q_lmin - 18.75).abs() < 0.3,
        "expected ~18.75 L/min on Ø5x20 bore @ 2 bar, got {q_lmin:.3}"
    );

    // 3. Export complete OpenFOAM case tree + binary STL inside workspace (explicitly marked offline draft!)
    let exp_res = sess.call_tool(
        "cad_openfoam_cfd",
        &json!({
            "mode": "export_case",
            "fluid": "emulsion",
            "supply_pressure_bar": 2.0,
            "spindle_rpm": 6000.0,
            "confirmed_passage_face_ids": [bore_face_id],
            "output_dir": "cfd/box_kss"
        }),
    );
    assert!(
        !exp_res.is_error && exp_res.payload["ok"] == true,
        "cad_openfoam_cfd export_case failed: {}",
        exp_res.payload
    );
    assert_eq!(exp_res.payload["mode"], "export_case");
    assert_eq!(exp_res.payload["overall_verdict"], "NOT_VERIFIED");
    assert_eq!(exp_res.payload["offline_case_draft_only"], true);
    assert_eq!(exp_res.payload["is_3d_cfd_proof"], false);
    assert_eq!(exp_res.payload["grants_production_approval"], false);
    assert!(exp_res.payload["stl_triangle_count"].as_u64().unwrap_or(0) > 10);
    let case_root = ws.join("cfd/box_kss");
    for rel in [
        "0/U",
        "0/p",
        "0/k",
        "0/omega",
        "0/nut",
        "constant/transportProperties",
        "constant/turbulenceProperties",
        "constant/MRFProperties",
        "system/blockMeshDict",
        "system/snappyHexMeshDict",
        "system/controlDict",
        "system/fvSchemes",
        "system/fvSolution",
        "Allrun",
        "hainbuch_case_manifest.json",
    ] {
        assert!(
            case_root.join(rel).is_file(),
            "missing OpenFOAM case file {rel}"
        );
    }
    let stl_path = PathBuf::from(exp_res.payload["stl_path"].as_str().expect("stl_path"));
    assert!(stl_path.is_file(), "exported STL must exist");

    // 4. Security: reject path traversal outside workspace root
    let bad_trav = sess.call_tool(
        "cad_openfoam_cfd",
        &json!({
            "mode": "export_case",
            "confirmed_passage_face_ids": [bore_face_id],
            "output_dir": "../outside/pwned_cfd"
        }),
    );
    assert!(
        bad_trav.is_error,
        "path traversal outside workspace root must be rejected"
    );
    assert!(!outside.join("pwned_cfd").exists());

    // 5. Security: reject symlink target dir and pre-existing symlink inside existing dir
    #[cfg(unix)]
    {
        let sym_dir = ws.join("escaped_cfd_link");
        std::os::unix::fs::symlink(&outside, &sym_dir).unwrap();
        let bad_sym = sess.call_tool(
            "cad_openfoam_cfd",
            &json!({
                "mode": "export_case",
                "confirmed_passage_face_ids": [bore_face_id],
                "output_dir": "escaped_cfd_link"
            }),
        );
        assert!(
            bad_sym.is_error,
            "symlink output_dir escaping workspace must be rejected"
        );

        let poisoned = ws.join("poisoned_case");
        std::fs::create_dir_all(poisoned.join("0")).unwrap();
        std::os::unix::fs::symlink(outside.join("stolen_U"), poisoned.join("0/U")).unwrap();
        let bad_inner = sess.call_tool(
            "cad_openfoam_cfd",
            &json!({
                "mode": "export_case",
                "confirmed_passage_face_ids": [bore_face_id],
                "output_dir": "poisoned_case"
            }),
        );
        assert!(
            bad_inner.is_error,
            "pre-existing symlink inside output_dir must be rejected"
        );
        assert!(!outside.join("stolen_U").exists());
    }

    // 6. run_solver returns honest SolverNotInstalled (NOT_VERIFIED) when OpenFOAM is not installed
    if hainbuch_core::openfoam::find_openfoam_binary().is_none() {
        let run_res = sess.call_tool(
            "cad_openfoam_cfd",
            &json!({
                "mode": "run_solver",
                "fluid": "emulsion",
                "supply_pressure_bar": 2.0,
                "confirmed_passage_face_ids": [bore_face_id],
                "output_dir": "cfd/run_hint_case"
            }),
        );
        assert!(run_res.is_error);
        assert_eq!(run_res.payload["details"]["openfoam_installed"], false);
        assert_eq!(
            run_res.payload["details"]["solver_outcome"],
            "SOLVER_NOT_INSTALLED"
        );
        assert_eq!(
            run_res.payload["details"]["overall_verdict"],
            "NOT_VERIFIED"
        );
        assert!(
            run_res.payload["details"]["export_report"]["stl_triangle_count"]
                .as_u64()
                .unwrap_or(0)
                > 10
        );
    }
}

#[test]
fn mcp_cad_optimize_part_auto_balances_and_supports_dry_run_and_undo() {
    let mut rotor_sess = AgentSession::new_empty("Balanceable_Rotor_Test");
    rotor_sess.doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 60.0, false);
    let sk_id = rotor_sess.doc.push_feature(
        "Skizze_Rotor",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    rotor_sess.doc.push_feature(
        "Rotor_Zylinder",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 80.0,
            symmetric: false,
            reverse: false,
        },
    );
    rotor_sess.doc.push_feature(
        "Asymmetrische_Bohrung",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            x_mm: 40.0,
            y_mm: 0.0,
            diameter_mm: 14.0,
            depth_mm: 35.0,
            through_all: false,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    rotor_sess.rebuild();
    assert!(AgentSession::is_known_tool("cad_optimize_part"));

    // 1. Capture baseline snapshot of unbalanced test rotor (starts well above G2.5 at 6000 rpm)
    let snap = rotor_sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "snapshot",
            "rpm": 6000.0,
            "axis": "Y",
            "target_grade": "G2_5"
        }),
    );
    assert!(!snap.is_error, "snapshot failed: {}", snap.payload);
    let initial_g = snap.payload["balancing_g_mm_s"].as_f64().unwrap_or(0.0);
    assert!(
        initial_g > 2.5,
        "unbalanced test rotor should start unbalanced (> 2.5 mm/s) at 6000 rpm, got G={initial_g}"
    );

    let feat_count_before = rotor_sess.doc.features.len();
    assert!(!rotor_sess.history.can_undo());

    // 2. dry_run: true evaluates balancing hole without mutating doc or undo history
    let dry = rotor_sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "auto_balance",
            "dry_run": true,
            "rpm": 6000.0,
            "axis": "Y",
            "target_grade": "G2_5",
            "max_hole_depth_mm": 45.0
        }),
    );
    assert!(
        !dry.is_error,
        "auto_balance dry_run failed: {}",
        dry.payload
    );
    assert_eq!(dry.payload["ok"], true, "{}", dry.payload);
    assert_eq!(dry.payload["target_achieved"], true, "{}", dry.payload);
    assert_eq!(dry.payload["overall_verdict"], "PASS", "{}", dry.payload);
    assert_eq!(dry.payload["dry_run"], true);
    assert_eq!(dry.payload["committed"], false);
    assert_eq!(dry.payload["applied"], true);
    assert!(
        dry.payload["after"]["balancing_g_mm_s"]
            .as_f64()
            .unwrap_or(999.0)
            <= 2.5,
        "dry_run preview must achieve G_stat <= 2.5 mm/s: {}",
        dry.payload
    );
    assert!(
        dry.payload["after"]["dynamic_g_mm_s"]
            .as_f64()
            .unwrap_or(999.0)
            <= 2.5,
        "dry_run preview must achieve G_dyn <= 2.5 mm/s: {}",
        dry.payload
    );
    assert_eq!(
        rotor_sess.doc.features.len(),
        feat_count_before,
        "dry_run must leave document feature tree untouched"
    );
    assert!(
        !rotor_sess.history.can_undo(),
        "dry_run must not push onto Undo history"
    );

    // 3. Live auto_balance commits balancing hole(s) and drops BOTH G_stat & G_dyn <= 2.5 mm/s
    let live = rotor_sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "auto_balance",
            "dry_run": false,
            "rpm": 6000.0,
            "axis": "Y",
            "target_grade": "G2_5",
            "max_hole_depth_mm": 45.0
        }),
    );
    assert!(!live.is_error, "live auto_balance failed: {}", live.payload);
    assert_eq!(live.payload["ok"], true, "{}", live.payload);
    assert_eq!(live.payload["target_achieved"], true, "{}", live.payload);
    assert_eq!(live.payload["overall_verdict"], "PASS", "{}", live.payload);
    assert_eq!(live.payload["dry_run"], false);
    assert_eq!(live.payload["committed"], true);
    assert_eq!(live.payload["applied"], true);
    assert!(live.payload["feature_id_added"].as_u64().is_some());
    let after_g = live.payload["after"]["balancing_g_mm_s"]
        .as_f64()
        .unwrap_or(999.0);
    assert!(
        after_g <= 2.5,
        "live auto_balance must drop G_stat <= 2.5 mm/s, got {after_g} ({})",
        live.payload["summary_de"]
    );
    assert!(
        (feat_count_before + 1..=feat_count_before + 2).contains(&rotor_sess.doc.features.len()),
        "auto_balance must add 1 (single-plane) or 2 (ISO 21940-11 2-plane) balance holes, got {} -> {}",
        feat_count_before,
        rotor_sess.doc.features.len()
    );
    assert!(rotor_sess.history.can_undo());

    // 4. Undo cleanly reverts the balancing hole
    let undo = rotor_sess.call_tool("cad_undo_redo", &json!({ "action": "undo" }));
    assert!(!undo.is_error, "undo failed: {}", undo.payload);
    assert_eq!(
        rotor_sess.doc.features.len(),
        feat_count_before,
        "undo must cleanly remove the balancing hole feature"
    );
    let snap_after_undo = rotor_sess.call_tool(
        "cad_optimize_part",
        &json!({ "action": "snapshot", "rpm": 6000.0, "axis": "Y", "target_grade": "G2_5" }),
    );
    assert!(
        (snap_after_undo.payload["balancing_g_mm_s"]
            .as_f64()
            .unwrap_or(0.0)
            - initial_g)
            .abs()
            < 1e-3,
        "balance G after undo must match initial G"
    );

    // 4b. Unbalanceable sample_hainbuch_flange (G_dyn > 100) MUST fail closed with ok=false, committed=false
    let mut sess = AgentSession::new_sample_flange();
    let flange_feats = sess.doc.features.len();
    let unbal = sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "auto_balance",
            "dry_run": false,
            "rpm": 6000.0,
            "axis": "Y",
            "target_grade": "G2_5"
        }),
    );
    assert!(!unbal.is_error, "{}", unbal.payload);
    assert_eq!(unbal.payload["ok"], false, "{}", unbal.payload);
    assert_eq!(unbal.payload["target_achieved"], false);
    assert_eq!(unbal.payload["overall_verdict"], "FAIL");
    assert_eq!(unbal.payload["committed"], false);
    assert_eq!(sess.doc.features.len(), flange_feats);

    // 5. Verify apply_tolerances (read-only unconfirmed + confirmed bound apply), add_kss_channels, and tune_parameters actions
    let tol_unconfirmed = sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "apply_tolerances",
            "rpm": 6000.0,
            "sample_count": 64
        }),
    );
    assert!(
        !tol_unconfirmed.is_error,
        "unconfirmed apply_tolerances preview failed: {}",
        tol_unconfirmed.payload
    );
    assert_eq!(tol_unconfirmed.payload["applied"], false);
    assert_eq!(tol_unconfirmed.payload["committed"], false);
    assert_eq!(tol_unconfirmed.payload["read_only_preview"], true);

    let bind_face = sess
        .last_build
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar)
        .expect("planar face on sample_hainbuch_flange");
    let bind_fid = bind_face.id;
    let bind_tnp = sess
        .last_build
        .tnp_registry
        .face_id_to_key
        .get(&bind_fid)
        .cloned();
    let bind_sig = Some(FaceSignature::from(bind_face));
    let feat_id_valid = sess.doc.features.first().map(|f| f.id);
    sess.doc.bind_pmi_dimension_tolerance(
        "spec:v13_bound_pocket",
        Some("case:v13_opt".into()),
        "Freistasche Breite",
        hainbuch_core::tolerance_scan::ToleranceCategory::NonFunctionalPocket,
        18.0,
        -0.005,
        0.005,
        Some(0.020),
        None,
        feat_id_valid,
        Some(bind_fid),
        bind_tnp,
        bind_sig,
        "Bound PMI tolerance for confirmed optimize test",
    );
    let tol_prev = sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "apply_tolerances",
            "dry_run": true,
            "rpm": 6000.0,
            "sample_count": 64,
            "halton_seed": 11
        }),
    );
    assert!(!tol_prev.is_error, "preview failed: {}", tol_prev.payload);
    let plan_fp = tol_prev.payload["plan_fingerprint_sha256"]
        .as_str()
        .expect("64-char plan fingerprint")
        .to_string();
    let tol_res = sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "apply_tolerances",
            "rpm": 6000.0,
            "sample_count": 64,
            "halton_seed": 11,
            "confirmed_spec_ids": ["spec:v13_bound_pocket"],
            "plan_fingerprint_sha256": plan_fp
        }),
    );
    assert!(
        !tol_res.is_error,
        "confirmed apply_tolerances failed: {}",
        tol_res.payload
    );
    assert_eq!(tol_res.payload["applied"], true);
    assert_eq!(tol_res.payload["committed"], true);
    assert!(
        (sess.doc.pmi_dimensions[0].upper_tol_si.unwrap()
            - sess.doc.pmi_dimensions[0].lower_tol_si.unwrap()
            - 0.020)
            .abs()
            < 1e-9
    );

    let kss_res = sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "add_kss_channels",
            "count": 6,
            "dia_mm": 5.0,
            "bcd_mm": 50.0,
            "depth_mm": 25.0
        }),
    );
    assert!(
        !kss_res.is_error,
        "add_kss_channels failed: {}",
        kss_res.payload
    );
    assert_eq!(kss_res.payload["applied"], true);
    assert!(kss_res.payload["feature_id_added"].as_u64().is_some());

    let tune_res = sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "tune_parameters",
            "material": "Ti6Al4V",
            "parameters": { "Flansch_H": 20.0 }
        }),
    );
    assert!(
        !tune_res.is_error,
        "tune_parameters failed: {}",
        tune_res.payload
    );
    assert_eq!(tune_res.payload["applied"], true);
    assert_eq!(sess.doc.material, MaterialKind::TitaniumTi6Al4V);
}

#[test]
fn mcp_cad_tolerance_scan_runs_live_ccx_when_installed() {
    let base = PrivateTempDir::new("tol_scan_ccx_v13").expect("temp dir");
    let ws = base.path().join("ws");
    let outside = base.path().join("outside");
    std::fs::create_dir_all(&ws).unwrap();
    std::fs::create_dir_all(&outside).unwrap();

    let mut sess = AgentSession::new_sample_flange().with_workspace_root(Some(ws.clone()));

    // 1. Multi-body assembly .inp export + syntax validation
    let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
    let asm_path = ws.join("sample_chuck.hcasm");
    asm.save_to_file(&asm_path).unwrap();

    let mb_exp = sess.call_tool(
        "cad_tolerance_scan",
        &json!({
            "mode": "export_calculix",
            "assembly_path": "sample_chuck.hcasm",
            "multi_body": true,
            "grid_resolution": 4,
            "output_path": "fem/multibody_chuck.inp"
        }),
    );
    assert!(
        !mb_exp.is_error,
        "multi-body export_calculix failed: {}",
        mb_exp.payload
    );
    assert_eq!(mb_exp.payload["multi_body_assembly"], true);
    assert_eq!(mb_exp.payload["deck_valid"], true);
    assert_eq!(
        mb_exp.payload["validation_errors"]
            .as_array()
            .map(|a| a.len()),
        Some(0),
        "multi-body deck must have zero validation errors: {}",
        mb_exp.payload
    );
    assert!(ws.join("fem/multibody_chuck.inp").is_file());
    let mb_text = std::fs::read_to_string(ws.join("fem/multibody_chuck.inp")).unwrap();
    assert!(mb_text.contains("*CONTACT PAIR"));
    assert!(mb_text.contains("*SURFACE, TYPE=ELEMENT"));
    assert!(mb_text.contains("*FRICTION"));

    // 2. Reject path traversal on run_calculix output_path
    let bad_run = sess.call_tool(
        "cad_tolerance_scan",
        &json!({
            "mode": "run_calculix",
            "output_path": "../outside/pwned_run.inp",
            "grid_resolution": 4
        }),
    );
    assert!(
        bad_run.is_error,
        "run_calculix output_path traversal outside workspace must be rejected"
    );
    assert!(!outside.join("pwned_run.inp").exists());

    // 3. Live ccx solve (mandatory when HAINBUCH_REQUIRE_CCX=1; unmistakable optional skip notice otherwise)
    if hainbuch_core::tolerance_scan::resolve_calculix_for_test(
        "mcp_cad_tolerance_scan_runs_live_ccx_when_installed",
    )
    .unwrap_or_else(|e| panic!("{e}"))
    .is_some()
    {
        let solve = sess.call_tool(
            "cad_tolerance_scan",
            &json!({
                "mode": "run_calculix",
                "grid_resolution": 4,
                "timeout_secs": 120
            }),
        );
        assert!(
            !solve.is_error,
            "mode='run_calculix' failed with installed ccx: {}",
            solve.payload
        );
        assert_eq!(solve.payload["mode"], "run_calculix");
        assert_eq!(
            solve.payload["converged"], true,
            "ccx solve did not converge: {}",
            solve.payload
        );
        assert_eq!(
            solve.payload["exit_code"], 0,
            "ccx non-zero exit: {}",
            solve.payload
        );
        assert_eq!(solve.payload["solve_result"]["converged"], true);
        assert_eq!(solve.payload["solve_result"]["exit_code"], 0);
        assert_eq!(
            solve.payload["validation_errors"]
                .as_array()
                .map(|a| a.len()),
            Some(0)
        );
        assert!(
            solve.payload["export_report"]["element_count"]
                .as_u64()
                .unwrap_or(0)
                > 0
        );

        // Also test mode='full' with run_solver=true writing to sandboxed output_path
        let full_solve = sess.call_tool(
            "cad_tolerance_scan",
            &json!({
                "mode": "full",
                "run_solver": true,
                "grid_resolution": 4,
                "sample_count": 32,
                "output_path": "fem/live_full.inp"
            }),
        );
        assert!(
            !full_solve.is_error,
            "mode='full' with run_solver=true failed: {}",
            full_solve.payload
        );
        assert_eq!(full_solve.payload["solve_result"]["converged"], true);
        assert_eq!(full_solve.payload["solve_result"]["exit_code"], 0);
        assert!(ws.join("fem/live_full.inp").is_file());
    }
}

#[test]
fn regression_verify_lowercase_boundary_side_pmi_drawing_sync_and_measure_mode_strictness() {
    let mut sess = AgentSession::new_sample_flange();

    // 1. cad_verify_engineering accepts lowercase BoundarySide ("bottom", "top")
    let ver = sess.call_tool(
        "cad_verify_engineering",
        &json!({
            "fem_static": {
                "fixed_side": "bottom",
                "load_side": "top",
                "force_n": [0.0, -500.0, 0.0],
                "min_safety_factor": 1.0,
                "grid_resolution": 5
            }
        }),
    );
    assert!(
        !ver.is_error,
        "lowercase BoundarySide must deserialize cleanly: {}",
        ver.payload
    );

    // 2a. Unconfirmed apply_tolerances stays read-only; functional EndstopFlatness/Plananschlag
    //     MUST NEVER be loosened (negative control: 0 proposed changes, confirmation rejected, 0 mutation!)
    let opt_unconfirmed = sess.call_tool(
        "cad_optimize_part",
        &json!({ "action": "apply_tolerances", "sample_count": 32 }),
    );
    assert!(
        !opt_unconfirmed.is_error,
        "unconfirmed apply_tolerances preview failed: {}",
        opt_unconfirmed.payload
    );
    assert_eq!(opt_unconfirmed.payload["applied"], false);
    assert_eq!(opt_unconfirmed.payload["committed"], false);

    let planar_face = sess
        .last_build
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar)
        .expect("planar face on sample_hainbuch_flange");
    let planar_fid = planar_face.id;
    let planar_tnp = sess
        .last_build
        .tnp_registry
        .face_id_to_key
        .get(&planar_fid)
        .cloned();
    let planar_sig = Some(FaceSignature::from(planar_face));
    let feat_id_sync = sess.doc.features.first().map(|f| f.id);

    // Negative control on separate session: validly CAD-bound functional EndstopFlatness (Plananschlag)
    // must NOT be loosened even with explicit confirmation & valid live plan_fingerprint_sha256.
    let mut functional_neg_sess = AgentSession::new_sample_flange();
    functional_neg_sess.doc.bind_pmi_gdt_tolerance(
        "spec:endstop_flatness_functional_guard",
        Some("case:functional_endstop_guard".into()),
        "Plananschlag Ebenheit",
        hainbuch_core::tolerance_scan::ToleranceCategory::EndstopFlatness,
        hainbuch_core::drawing::GdtSymbol::Flatness,
        0.005,
        "",
        Some(0.015),
        feat_id_sync,
        Some(planar_fid),
        planar_tnp.clone(),
        planar_sig.clone(),
        "Functional EndstopFlatness negative control (must remain tight, never loosened)",
    );
    let neg_prev = functional_neg_sess.call_tool(
        "cad_optimize_part",
        &json!({ "action": "apply_tolerances", "dry_run": true, "sample_count": 32, "halton_seed": 5 }),
    );
    assert!(
        !neg_prev.is_error,
        "functional preview failed: {}",
        neg_prev.payload
    );
    assert_eq!(neg_prev.payload["all_tolerances_bound"], true);
    assert_eq!(
        neg_prev.payload["target_binding_reports"][0]["status"],
        "BoundVerified"
    );
    assert_eq!(
        neg_prev.payload["tolerance_plan"]["proposed_changes"]
            .as_array()
            .map(Vec::len),
        Some(0),
        "functional EndstopFlatness/Plananschlag must produce 0 loosening proposals: {}",
        neg_prev.payload
    );
    let neg_fp = neg_prev.payload["plan_fingerprint_sha256"]
        .as_str()
        .expect("functional plan fingerprint")
        .to_string();
    let neg_confirm = functional_neg_sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "apply_tolerances",
            "sample_count": 32,
            "halton_seed": 5,
            "confirmed_spec_ids": ["spec:endstop_flatness_functional_guard"],
            "plan_fingerprint_sha256": neg_fp
        }),
    );
    assert!(
        neg_confirm.is_error,
        "explicit confirmation for functional EndstopFlatness loosening MUST fail closed: {}",
        neg_confirm.payload
    );
    assert_eq!(functional_neg_sess.doc.pmi_gdt.len(), 1);
    assert!(
        (functional_neg_sess.doc.pmi_gdt[0].tolerance_mm - 0.005).abs() < 1e-9,
        "functional EndstopFlatness tolerance must remain untouched (0 mutation)"
    );

    // 2b. Separate positive control: genuinely non-functional validly CAD-bound NonFunctionalPocket
    //     within active policy (0.010 -> 0.020 mm <= 0.250 mm cap, 2x <= 6x) commits cleanly & syncs to drawing
    sess.doc.bind_pmi_gdt_tolerance(
        "spec:pocket_flatness_sync",
        Some("case:drawing_sync".into()),
        "Freistasche Ebenheit",
        hainbuch_core::tolerance_scan::ToleranceCategory::NonFunctionalPocket,
        hainbuch_core::drawing::GdtSymbol::Flatness,
        0.010,
        "",
        Some(0.020),
        feat_id_sync,
        Some(planar_fid),
        planar_tnp,
        planar_sig,
        "Bound NonFunctionalPocket GD&T for drawing sync positive control",
    );
    let opt_prev = sess.call_tool(
        "cad_optimize_part",
        &json!({ "action": "apply_tolerances", "dry_run": true, "sample_count": 32, "halton_seed": 5 }),
    );
    assert!(!opt_prev.is_error, "preview failed: {}", opt_prev.payload);
    let sync_fp = opt_prev.payload["plan_fingerprint_sha256"]
        .as_str()
        .expect("plan fingerprint")
        .to_string();
    let opt = sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "apply_tolerances",
            "sample_count": 32,
            "halton_seed": 5,
            "confirmed_spec_ids": ["spec:pocket_flatness_sync"],
            "plan_fingerprint_sha256": sync_fp
        }),
    );
    assert!(
        !opt.is_error,
        "confirmed apply_tolerances failed: {}",
        opt.payload
    );
    assert_eq!(opt.payload["applied"], true);
    assert_eq!(opt.payload["committed"], true);
    let pmi_cnt = sess.doc.pmi_gdt.len();
    assert!(pmi_cnt > 0);
    assert!((sess.doc.pmi_gdt[0].tolerance_mm - 0.020).abs() < 1e-9);
    let ann = sess.call_tool("cad_drawing_annotate", &json!({}));
    assert!(!ann.is_error);
    assert_eq!(
        ann.payload["gdt_callouts_count"].as_u64(),
        Some(pmi_cnt as u64),
        "cad_drawing_annotate must preserve doc.pmi_gdt via DrawingDocument::for_part"
    );

    // 3. cad_measure strictly validates explicit mode & non-string enum args
    let bad_mode = sess.call_tool(
        "cad_measure",
        &json!({ "mode": "face_to_face", "face_a": 1 }),
    );
    assert!(
        bad_mode.is_error,
        "explicit face_to_face with only face_a must error instead of falling through"
    );
    let bad_axis = sess.call_tool(
        "cad_measure",
        &json!({ "mode": "mass_inertia_balancing", "axis": 123 }),
    );
    assert!(bad_axis.is_error, "non-string balancing axis must error");
}

#[test]
fn regression_mcp_strict_u32_validation_transactional_guards_and_sandbox_isolation() {
    let base = PrivateTempDir::new("mcp_hardening_v14").expect("temp dir");
    let ws = base.path().join("ws");
    std::fs::create_dir_all(&ws).unwrap();

    let mut sess = AgentSession::new_sample_flange().with_workspace_root(Some(ws.clone()));

    // 1. Strict u32 overflow rejection (4294967297 == (1u64 << 32) + 1 must NEVER truncate to 1)
    let u32_overflow = 4_294_967_297_u64;
    assert!(
        sess.call_tool(
            "cad_add_ref_plane",
            &json!({ "mode": "parallel_to_face", "face_id": u32_overflow, "offset_mm": 5.0 }),
        )
        .is_error,
        "cad_add_ref_plane must reject u32 overflow face_id"
    );
    assert!(
        sess.call_tool(
            "cad_measure",
            &json!({ "mode": "gdt_runout", "datum_axis_face_id": u32_overflow }),
        )
        .is_error,
        "cad_measure(gdt_runout) must reject u32 overflow datum_axis_face_id"
    );
    assert!(
        sess.call_tool(
            "cad_measure",
            &json!({ "mode": "single_face", "face_a": u32_overflow }),
        )
        .is_error,
        "cad_measure(single_face) must reject u32 overflow face_a"
    );
    assert!(
        sess.call_tool(
            "cad_edit_feature",
            &json!({ "feature_id": u32_overflow, "field": "depth_mm", "value": 10.0 }),
        )
        .is_error,
        "cad_edit_feature must reject u32 overflow feature_id"
    );
    assert!(
        sess.call_tool(
            "cad_add_feature",
            &json!({ "type": "extrude_boss", "sketch_id": u32_overflow, "depth_mm": 10.0 }),
        )
        .is_error,
        "cad_add_feature(extrude_boss) must reject u32 overflow sketch_id"
    );
    assert!(
        sess.call_tool(
            "cad_add_feature",
            &json!({ "type": "fillet", "edge_ids": [u32_overflow], "radius_mm": 1.0 }),
        )
        .is_error,
        "cad_add_feature(fillet) must reject u32 overflow edge_ids"
    );

    // 2. Sketch geometry validation: reject non-positive dimensions on constrained_rect & polygon
    assert!(
        sess.call_tool(
            "cad_add_sketch",
            &json!({
                "plane": "top",
                "entities": [{ "type": "constrained_rect", "width": 0.0, "height": 20.0 }]
            }),
        )
        .is_error,
        "constrained_rect with width <= 0 must error"
    );
    assert!(
        sess.call_tool(
            "cad_add_sketch",
            &json!({
                "plane": "top",
                "entities": [{ "type": "polygon", "sides": 6, "radius": -5.0 }]
            }),
        )
        .is_error,
        "polygon with radius <= 0 must error"
    );

    // 3. cad_generate_drawing unsupported format must NOT clobber last_drawing
    let ok_drw = sess.call_tool(
        "cad_generate_drawing",
        &json!({ "format": "svg", "output_path": "ok.svg" }),
    );
    assert!(!ok_drw.is_error, "svg drawing failed: {}", ok_drw.payload);
    let ann_before = sess.call_tool(
        "cad_drawing_annotate",
        &json!({ "title": "Sentinel Drawing Title" }),
    );
    assert!(!ann_before.is_error);
    let bad_drw = sess.call_tool(
        "cad_generate_drawing",
        &json!({ "format": "invalid_fmt", "output_path": "bad.xyz" }),
    );
    assert!(bad_drw.is_error, "unsupported drawing format must fail");
    assert!(
        sess.last_drawing
            .as_ref()
            .is_some_and(|d| d.title == "Sentinel Drawing Title"),
        "failed cad_generate_drawing must not overwrite existing last_drawing"
    );

    // 4. cad_drawing_annotate rejects inverted broken_views, non-positive weld_symbols, empty datum_tags
    assert!(
        sess.call_tool(
            "cad_drawing_annotate",
            &json!({ "broken_views": [{ "start_mm": 50.0, "end_mm": 10.0, "gap_mm": 4.0 }] }),
        )
        .is_error,
        "broken_views with start >= end must error"
    );
    assert!(
        sess.call_tool(
            "cad_drawing_annotate",
            &json!({ "weld_symbols": [{ "kind": "fillet", "size_mm": 0.0 }] }),
        )
        .is_error,
        "weld_symbols with size_mm <= 0 must error"
    );
    assert!(
        sess.call_tool(
            "cad_drawing_annotate",
            &json!({ "datum_tags": [{ "letter": "   ", "x_mm": 10.0, "y_mm": 10.0 }] }),
        )
        .is_error,
        "datum_tags with empty letter must error"
    );

    // 5. cad_motion_study rejects zero axis_dir
    assert!(
        sess.call_tool(
            "cad_motion_study",
            &json!({
                "mode": "sample_chuck",
                "axis_dir": [0.0, 0.0, 0.0],
                "steps": 4
            }),
        )
        .is_error,
        "cad_motion_study must reject zero axis_dir"
    );

    // 6. cad_assembly_run rejects invalid physics / non-positive custom dims, and keeps lightweight cache private
    assert!(
        sess.call_tool(
            "cad_assembly_run",
            &json!({ "mode": "sample_chuck", "friction_mu": -0.5 }),
        )
        .is_error,
        "cad_assembly_run must reject negative friction_mu"
    );
    assert!(
        sess.call_tool(
            "cad_assembly_run",
            &json!({
                "mode": "custom",
                "components": [{ "name": "BadBox", "source": "box", "size_mm": [-10.0, 10.0, 10.0] }]
            }),
        )
        .is_error,
        "custom assembly box with negative size_mm must error"
    );
    let lw_res = sess.call_tool(
        "cad_assembly_run",
        &json!({ "mode": "sample_chuck", "lightweight": true }),
    );
    assert!(
        !lw_res.is_error,
        "lightweight sandboxed assembly run failed: {}",
        lw_res.payload
    );
    assert!(
        sess.lightweight_cache_dir.is_some(),
        "sandboxed lightweight assembly run must allocate private session temp cache instead of global home dir"
    );

    // 7. cad_tolerance_scan rejects > 64 custom_tolerances and uppercase/leading-dash run_calculix output_path
    let too_many_tols: Vec<_> = (0..65)
        .map(|i| {
            json!({
                "name": format!("T{i}"),
                "category": "NonFunctionalPocket",
                "current_tol_um": 50.0,
                "loosen_candidate_um": 100.0,
                "sensitivity": 0.1
            })
        })
        .collect();
    assert!(
        sess.call_tool(
            "cad_tolerance_scan",
            &json!({ "mode": "scan", "custom_tolerances": too_many_tols }),
        )
        .is_error,
        "cad_tolerance_scan must cap custom_tolerances at 64"
    );
    assert!(
        sess.call_tool(
            "cad_tolerance_scan",
            &json!({ "mode": "run_calculix", "output_path": "UPPER.INP", "grid_resolution": 4 }),
        )
        .is_error,
        "cad_tolerance_scan(run_calculix) must reject uppercase .INP extension"
    );
    assert!(
        sess.call_tool(
            "cad_tolerance_scan",
            &json!({ "mode": "run_calculix", "output_path": "-flag.inp", "grid_resolution": 4 }),
        )
        .is_error,
        "cad_tolerance_scan(run_calculix) must reject leading-dash filename stem"
    );

    // 8. cad_design_table(activate) rolls back cleanly when activating a broken configuration
    let mut broken_overrides = std::collections::HashMap::new();
    broken_overrides.insert("Flansch_D".to_string(), "-999.0".to_string());
    sess.doc
        .configurations
        .push(hainbuch_core::PartConfiguration {
            name: "BrokenCfg".to_string(),
            parameter_overrides: broken_overrides,
            suppressed_features: Vec::new(),
            material_override: None,
        });
    let doc_name_before = sess.doc.name.clone();
    let active_before = sess.doc.active_configuration.clone();
    let dt_act = sess.call_tool(
        "cad_design_table",
        &json!({ "action": "activate", "name": "BrokenCfg" }),
    );
    assert!(
        dt_act.is_error,
        "activating BrokenCfg with negative Flansch_D must fail cleanly"
    );
    assert_eq!(sess.doc.name, doc_name_before);
    assert_eq!(
        sess.doc.active_configuration, active_before,
        "failed cad_design_table(activate) must roll back active_configuration"
    );
    assert!(
        sess.last_build.solid.is_some(),
        "failed cad_design_table(activate) must preserve last valid 3D solid"
    );
}

#[test]
fn mcp_step_ap242_export_fail_closed_vs_exploratory_and_lossless_d1_mmc_roundtrip() {
    use hainbuch_core::drawing::{
        export_document_step_ap242_with_fidelity, generate_drawing, DatumTag, DrawingDocument,
        GdtCallout, GdtSymbol, StepAp242ExportFidelityPolicy,
    };
    use hainbuch_core::step_validation::{
        audit_step_part21_graph, inspect_step_xcaf_pmi, parse_step_ap242_semantic_pmi,
        HydratedStepDimension, HydratedStepGdtModifier, StepPmiDimensionKind,
    };
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
    use hainbuch_sketch::Sketch2D;

    let tmp = PrivateTempDir::new("mcp_ap242_fidelity").expect("temp dir");
    let ws = tmp.path().join("ws");
    std::fs::create_dir_all(&ws).expect("create ws");

    // 1. Build a real machined block with Ø6.350 mm Datum B bore + Datum A top plane
    let mut src_doc = PartDocument::empty("McpPmiSource");
    let mut sk_base = Sketch2D::new();
    sk_base.add_constrained_rect(-40.0, -25.0, 80.0, 50.0);
    let f_sk = src_doc.push_feature(
        "Sketch_Base",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_base,
        },
    );
    src_doc.push_feature(
        "Extrude_Base",
        FeatureKind::ExtrudeBoss {
            sketch_id: f_sk,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_bore = Sketch2D::new();
    sk_bore.add_circle(-20.0, 0.0, 3.175, false);
    let f_sk_bore = src_doc.push_feature(
        "Sketch_BoreB",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_bore,
        },
    );
    src_doc.push_feature(
        "Cut_BoreB",
        FeatureKind::ExtrudeCut {
            sketch_id: f_sk_bore,
            depth_mm: 30.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    let src_out = src_doc.rebuild(0.25);
    assert!(!src_out.has_errors());
    let src_solid = src_out.solid.as_ref().expect("solid");
    let face_a = src_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.95)
        .expect("Datum A");
    let face_b = src_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && (2.0 * f.radius_mm - 6.350).abs() < 0.05)
        .expect("Datum B bore");

    src_doc.pmi_datums.extend([
        DatumTag {
            letter: "A".into(),
            x_mm: 15.0,
            y_mm: 15.0,
            target_face_id: Some(face_a.id),
            ..Default::default()
        },
        DatumTag {
            letter: "B".into(),
            x_mm: 35.0,
            y_mm: 15.0,
            target_face_id: Some(face_b.id),
            ..Default::default()
        },
    ]);
    src_doc.pmi_gdt.push(GdtCallout {
        symbol: GdtSymbol::Position,
        tolerance_mm: 0.254,
        datum: "A".into(),
        note: "Pos_MMC Ø0.254 (M) | A".into(),
        target_face_id: Some(face_b.id),
        ..Default::default()
    });
    src_doc.pmi_gdt_modifiers.push(HydratedStepGdtModifier {
        gdt_index: 0,
        step_entity_id: None,
        modifier: hainbuch_kernel::PmiGdtModifier::MaximumMaterialRequirement,
    });
    src_doc.pmi_dimensions.push(HydratedStepDimension {
        step_entity_id: 15130,
        kind: StepPmiDimensionKind::Size,
        name: "diameter".into(),
        is_angular: false,
        source_unit_name: "mm".into(),
        nominal_si: Some(6.350),
        lower_tol_si: Some(0.0),
        upper_tol_si: Some(0.0762),
        lower_limit_si: None,
        upper_limit_si: None,
        formatted_si: "Ø6.350 +0.0762/+0.0000 mm".into(),
        target_face_id: Some(face_b.id),
        tnp_face_key: src_out.tnp_registry.face_id_to_key.get(&face_b.id).cloned(),
        target_face_signature: Some(hainbuch_core::FaceSignature::from(face_b)),
        target_faces: Vec::new(),
        secondary_faces: Vec::new(),
    });
    src_doc.sync_pmi_bindings(&src_out.mesh, &src_out.tnp_registry);

    // Export a CLEAN AP242 STEP containing ONLY natively round-trippable Datums + D1 + (M)
    let clean_src_step = ws.join("clean_d1_mmc.step");
    let drw_cfg = DrawingDocument::for_part(&src_doc);
    let drw = generate_drawing(
        &src_doc,
        src_solid,
        &src_out.mesh,
        &src_out.mass_props,
        src_out.mass_grams,
        &drw_cfg,
    );
    let src_rep = export_document_step_ap242_with_fidelity(
        &src_doc,
        src_solid,
        &drw,
        &clean_src_step,
        Some(&src_out.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("clean D1 + (M) source export must succeed strictly");
    assert!(src_rep.semantic_loss_report.is_lossless);
    assert_eq!(src_rep.bound_dimension_count, 1);
    assert_eq!(src_rep.bound_gdt_modifier_count, 1);

    // 2. Agent/MCP imports the CLEAN AP242 STEP and exports strictly lossless by default!
    let mut sess_clean =
        AgentSession::new_empty("McpCleanImport").with_workspace_root(Some(ws.clone()));
    let r_imp_clean = sess_clean.call_tool(
        "cad_add_feature",
        &json!({ "type": "import_step", "path": "clean_d1_mmc.step" }),
    );
    assert!(
        !r_imp_clean.is_error,
        "import_step clean failed: {}",
        r_imp_clean.payload
    );
    assert_eq!(
        r_imp_clean.payload["pmi_hydration_report"]["is_release_grade_complete"].as_bool(),
        Some(true)
    );
    assert_eq!(
        r_imp_clean.payload["pmi_hydration_report"]["hydrated_gdt_modifiers"].as_u64(),
        Some(1)
    );
    let clean_out_step = ws.join("mcp_clean_reexport.step");
    let r_exp_clean = sess_clean.call_tool(
        "cad_export",
        &json!({ "format": "step_ap242", "output_path": "mcp_clean_reexport.step" }),
    );
    assert!(
        !r_exp_clean.is_error,
        "clean lossless MCP step_ap242 export failed: {}",
        r_exp_clean.payload
    );
    assert_eq!(r_exp_clean.payload["is_lossless_pmi"].as_bool(), Some(true));
    assert_eq!(
        r_exp_clean.payload["bound_dimension_count"].as_u64(),
        Some(1)
    );
    assert_eq!(
        r_exp_clean.payload["bound_gdt_modifier_count"].as_u64(),
        Some(1)
    );
    assert!(clean_out_step.exists());
    let rt_xcaf = inspect_step_xcaf_pmi(&clean_out_step).expect("XCAF readback");
    assert_eq!(rt_xcaf.dimensions.len(), 1);
    assert!((rt_xcaf.dimensions[0].value - 6.350).abs() < 1e-4);
    assert!((rt_xcaf.dimensions[0].upper_tol - 0.0762).abs() < 1e-4);
    assert!(rt_xcaf
        .geom_tolerances
        .iter()
        .any(|g| g.material_requirement == "M"));

    // 3. Enrich STEP with non-exportable (P) ProjectedToleranceZone + T19 ProductWide general profile
    let raw_clean = std::fs::read_to_string(&clean_src_step).expect("read clean STEP");
    let parsed_clean = parse_step_ap242_semantic_pmi(&raw_clean);
    let pos_eid = parsed_clean.geom_tolerances[0].entity_id;
    let df_b = parsed_clean
        .datums
        .iter()
        .find(|d| d.letter == "B")
        .and_then(|d| d.datum_feature_entity_id)
        .expect("Datum B");
    let mut max_id = 0u64;
    let mut pds_id = 0u64;
    for stmt in raw_clean.split(';') {
        let t = stmt.trim();
        if let Some(rest) = t.strip_prefix('#') {
            if let Some(eq) = rest.find('=') {
                if let Ok(id) = rest[..eq].trim().parse::<u64>() {
                    max_id = max_id.max(id);
                    if rest[eq + 1..]
                        .trim()
                        .starts_with("PRODUCT_DEFINITION_SHAPE(")
                        && pds_id == 0
                    {
                        pds_id = id;
                    }
                }
            }
        }
    }
    let b = max_id + 100;
    let lossy_extra = format!(
        "#{0} = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
         #{1} = TOLERANCE_ZONE_FORM('cylindrical or circular');\n\
         #{2} = TOLERANCE_ZONE('',$,#{pds_id},.F.,(#{pos_eid}),#{1});\n\
         #{3} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(10.795),#{0});\n\
         #{4} = PROJECTED_ZONE_DEFINITION(#{2},(),#{df_b},#{3});\n\
         #{5} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.524),#{0});\n\
         #{6} = SURFACE_PROFILE_TOLERANCE('GeneralProfile.T19','',#{5},#{pds_id});\n",
        b,
        b + 1,
        b + 2,
        b + 3,
        b + 4,
        b + 5,
        b + 6,
    );
    let endsec = raw_clean.rfind("ENDSEC;").expect("DATA ENDSEC");
    let mut lossy_step = String::with_capacity(raw_clean.len() + lossy_extra.len() + 8);
    lossy_step.push_str(&raw_clean[..endsec]);
    lossy_step.push_str(&lossy_extra);
    lossy_step.push_str(&raw_clean[endsec..]);
    let lossy_src_path = ws.join("lossy_p_t19.step");
    std::fs::write(&lossy_src_path, &lossy_step).expect("write lossy STEP");

    let mut sess_lossy =
        AgentSession::new_empty("McpLossyImport").with_workspace_root(Some(ws.clone()));
    let r_imp_lossy = sess_lossy.call_tool(
        "cad_add_feature",
        &json!({ "type": "import_step", "path": "lossy_p_t19.step" }),
    );
    assert!(
        !r_imp_lossy.is_error,
        "import lossy failed: {}",
        r_imp_lossy.payload
    );
    assert_eq!(
        r_imp_lossy.payload["pmi_hydration_report"]["is_release_grade_complete"].as_bool(),
        Some(false)
    );

    // Default `cad_export` step_ap242 MUST FAIL CLOSED BEFORE creating any file!
    let strict_refused = ws.join("mcp_strict_refused.step");
    let r_strict = sess_lossy.call_tool(
        "cad_export",
        &json!({ "format": "step_ap242", "output_path": "mcp_strict_refused.step" }),
    );
    assert!(
        r_strict.is_error,
        "Default MCP step_ap242 MUST fail closed on (P) + T19: {}",
        r_strict.payload
    );
    assert!(
        !strict_refused.exists(),
        "Refused strict export MUST NOT create the STEP file on disk"
    );
    assert!(
        !strict_refused.with_extension("pmi.json").exists(),
        "Refused strict export MUST NOT create the .pmi.json sidecar on disk"
    );
    assert_eq!(
        r_strict.payload["details"]["is_lossless_pmi"].as_bool(),
        Some(false)
    );
    assert_eq!(
        r_strict.payload["details"]["file_written"].as_bool(),
        Some(false)
    );
    assert_eq!(
        r_strict.payload["details"]["semantic_loss_report"]
            ["degraded_or_unsupported_modifier_count"]
            .as_u64(),
        Some(1)
    );
    assert_eq!(
        r_strict.payload["details"]["semantic_loss_report"]["omitted_product_wide_callout_count"]
            .as_u64(),
        Some(1)
    );

    // Explicit `allow_lossy_pmi_export: true` writes STEP (with native D1 + (M)!) AND returns
    // quantified `semantic_loss_report` with `is_lossless_pmi: false`!
    let expl_step = ws.join("mcp_exploratory.step");
    let r_expl = sess_lossy.call_tool(
        "cad_export",
        &json!({
            "format": "step_ap242",
            "output_path": "mcp_exploratory.step",
            "allow_lossy_pmi_export": true
        }),
    );
    assert!(
        !r_expl.is_error,
        "Explicit allow_lossy_pmi_export=true failed: {}",
        r_expl.payload
    );
    assert!(expl_step.exists() && expl_step.with_extension("pmi.json").exists());
    assert_eq!(r_expl.payload["is_lossless_pmi"].as_bool(), Some(false));
    assert_eq!(r_expl.payload["bound_dimension_count"].as_u64(), Some(1));
    assert_eq!(r_expl.payload["bound_gdt_modifier_count"].as_u64(), Some(1));
    assert_eq!(
        r_expl.payload["semantic_loss_report"]["omitted_product_wide_callout_count"].as_u64(),
        Some(1)
    );
    let expl_txt = std::fs::read_to_string(&expl_step).expect("read exploratory STEP");
    let expl_graph = audit_step_part21_graph(&expl_txt);
    assert!(expl_graph.dangling_refs.is_empty() && expl_graph.issues.is_empty());
    let expl_pmi = parse_step_ap242_semantic_pmi(&expl_txt);
    assert_eq!(expl_pmi.dimensions.len(), 1);
    assert!((expl_pmi.dimensions[0].nominal_mm.unwrap() - 6.350).abs() < 1e-4);
    assert!(expl_pmi.geom_tolerances[0]
        .modifiers
        .iter()
        .any(|m| m == "MAXIMUM_MATERIAL_REQUIREMENT"));
}

#[test]
fn mcp_design_to_evidence_workflow_dn110_stale_persist_and_undo_redo() {
    // Verify ZERO new MCP tools were added (exact 36 tools preserved).
    let defs = crate::mcp::tool_definitions();
    let arr = defs.as_array().expect("tool_definitions array");
    assert_eq!(arr.len(), 36, "MCP tool count must remain strictly 36");

    let base = PrivateTempDir::new("mcp_design_to_evidence_dn110").expect("temp dir");
    let ws = base.path().join("ws");
    std::fs::create_dir_all(&ws).expect("create ws");

    // Start strictly on a disposable copy of built-in `sample_hainbuch_flange()` (R1.0, 10 features),
    // explicitly NOT `examples/spannflansch_dn110.hcad` (R2.0, 11 features).
    let mut sess = AgentSession::new_empty("TempInit").with_workspace_root(Some(ws.clone()));
    let new_res = sess.call_tool(
        "cad_new_part",
        &json!({
            "template": "sample_flange",
            "name": "DN110_MCP_Demo_Copy"
        }),
    );
    assert!(
        !new_res.is_error,
        "cad_new_part failed: {}",
        new_res.payload
    );
    assert_eq!(sess.doc.features.len(), 10);
    assert!(
        (new_res.payload["mass_properties"]["bbox_size_mm"][1]
            .as_f64()
            .unwrap()
            - 46.0)
            .abs()
            < 1e-3,
        "Baseline DN110 R1.0 height must be 46.0 mm: {}",
        new_res.payload["mass_properties"]
    );

    // Declared low-RPM static screening scenario so all 5 baseline nodes + NODE_STRUCTURAL_FEM
    // can legitimately pass on unmodified asymmetric-keyway `sample_hainbuch_flange()` (Blueprint §3.3).
    let low_rpm_scenario = json!({
        "operating_rpm": 30.0,
        "manufacturer_max_rpm": 8000.0,
        "delta_temp_k": 15.0,
        "axial_draw_force": 42000.0,
        "cone_half_angle_deg": 6.8428,
        "cutting_torque": 110.0,
        "axial_cutting_force": 2000.0,
        "workpiece_od": 40.0,
        "workpiece_id": 0.0,
        "workpiece_material": "AlloySteel42CrMo4",
        "workpiece_friction_mu": 0.22,
        "min_wall": 2.0,
        "target_max_tir_um": 18.0,
        "overhang": 55.0,
        "bearing_stiffness_n_mm": 220000.0,
        "spin_axis": "Y"
    });

    // Fixed declared Tet10 FEM load case (identical across Steps A & C).
    let fem_args = json!({
        "analysis_type": "static",
        "mesher": "tet10",
        "grid_resolution": 6,
        "fixed_side": "bottom",
        "load_side": "top",
        "force_n": [4000.0, -6000.0, 2000.0]
    });

    // -------------------------------------------------------------------------
    // Step A: Baseline Flansch_H = 18 mm -> live Tet10 FEM -> attach -> verify
    // -------------------------------------------------------------------------
    let fem18 = sess.call_tool("cad_run_fem", &fem_args);
    assert!(
        !fem18.is_error,
        "Step A cad_run_fem(tet10, 18 mm) failed: {}",
        fem18.payload
    );
    assert_eq!(fem18.payload["ok"], true, "{}", fem18.payload);
    assert_eq!(fem18.payload["status"], "Valid");
    assert_eq!(fem18.payload["validation_level"], "NumericalSimulation");
    assert_eq!(fem18.payload["externally_physically_validated"], false);
    assert_eq!(fem18.payload["integrity_schema_version"], 3);
    assert_eq!(fem18.payload["integrity_verified"], true);
    assert_eq!(fem18.payload["model_binding_verified"], true);
    assert_eq!(fem18.payload["numerical_equilibrium_verified"], true);
    assert_eq!(fem18.payload["evidence_attached"], true);
    assert_eq!(
        fem18.payload["tet10_jacobian_cert"]["all_certified_positive"], true,
        "{}",
        fem18.payload["tet10_jacobian_cert"]
    );
    assert_eq!(
        fem18.payload["tet10_jacobian_cert"]["certified_inverted_elements"],
        0
    );
    assert_eq!(
        fem18.payload["tet10_jacobian_cert"]["inconclusive_elements"],
        0
    );
    assert!(
        fem18.payload["tet10_jacobian_cert"]["min_bernstein_lb"]
            .as_f64()
            .unwrap()
            > 0.0
    );
    let h18 = fem18.payload["model_revision_sha256"]
        .as_str()
        .expect("model_revision_sha256")
        .to_string();
    let brep18 = fem18.payload["brep_solid_sha256"]
        .as_str()
        .expect("brep_solid_sha256")
        .to_string();
    let vol_mesh18 = fem18.payload["volume_mesh_sha256"]
        .as_str()
        .expect("volume_mesh_sha256")
        .to_string();
    let cert18 = fem18.payload["certificate_sha256"]
        .as_str()
        .expect("certificate_sha256")
        .to_string();
    let bc18 = fem18.payload["bc_provenance_sha256"]
        .as_str()
        .expect("bc_provenance_sha256")
        .to_string();
    let mass18 = fem18.payload["mass_kg"].as_f64().expect("mass_kg");
    let disp18 = fem18.payload["max_displacement_mm"]
        .as_f64()
        .expect("max_displacement_mm");
    assert_eq!(h18.len(), 64);
    assert_eq!(brep18.len(), 64);
    assert_eq!(cert18.len(), 64);
    assert_eq!(bc18.len(), 64);
    assert!(mass18 > 0.5);
    assert!(fem18.payload["meshing_ms"]
        .as_f64()
        .is_some_and(|v| v.is_finite() && v >= 0.0));
    assert!(fem18.payload["solve_ms"]
        .as_f64()
        .is_some_and(|v| v.is_finite() && v >= 0.0));
    eprintln!(
        "[MCP Step A 18mm] H={} mass={:.4}kg dofs={} disp={:.6}mm vm={:.3}MPa mesh={:.1}ms solve={:.1}ms bernstein={}/{}/{} lb={:.3e}",
        &h18[..12],
        mass18,
        fem18.payload["num_dofs"],
        disp18,
        fem18.payload["max_von_mises_mpa"].as_f64().unwrap_or(0.0),
        fem18.payload["meshing_ms"].as_f64().unwrap_or(0.0),
        fem18.payload["solve_ms"].as_f64().unwrap_or(0.0),
        fem18.payload["tet10_jacobian_cert"]["certified_positive_elements"],
        fem18.payload["tet10_jacobian_cert"]["certified_inverted_elements"],
        fem18.payload["tet10_jacobian_cert"]["inconclusive_elements"],
        fem18.payload["tet10_jacobian_cert"]["min_bernstein_lb"]
            .as_f64()
            .unwrap_or(0.0),
    );

    let ver_a = sess.call_tool(
        "cad_verify_engineering",
        &json!({
            "build_evidence_graph": true,
            "validation_policy": "concept_design",
            "require_verified_fem": true,
            "coupled_scenario": low_rpm_scenario
        }),
    );
    assert!(!ver_a.is_error, "Step A verify failed: {}", ver_a.payload);
    assert_eq!(ver_a.payload["evidence_graph"]["model_hash"], h18);
    assert_eq!(
        ver_a.payload["evidence_graph"]["nodes"]["analysis.structural_fem"]["status"],
        "Valid"
    );
    assert_eq!(
        ver_a.payload["evidence_graph"]["nodes"]["analysis.structural_fem"]["verdict"],
        "PASS"
    );
    assert_eq!(
        ver_a.payload["evidence_graph"]["nodes"]["analysis.structural_fem"]["validation"],
        "NumericalSimulation"
    );
    assert_eq!(
        ver_a.payload["release_decision"]["release_allowed"], true,
        "Step A concept_design release must be allowed: {}",
        ver_a.payload["policy_evaluation"]
    );
    assert_eq!(
        ver_a.payload["policy_evaluation"]["violations"]
            .as_array()
            .map(Vec::len),
        Some(0)
    );
    assert_eq!(
        ver_a.payload["structural_fem_telemetry"]["externally_physically_validated"],
        false
    );

    // Negative control: industrial_release MUST remain blocked for software-only FEM
    let ver_a_ind = sess.call_tool(
        "cad_verify_engineering",
        &json!({
            "build_evidence_graph": true,
            "validation_policy": "industrial_release",
            "coupled_scenario": low_rpm_scenario
        }),
    );
    assert!(!ver_a_ind.is_error);
    assert_eq!(
        ver_a_ind.payload["release_decision"]["release_allowed"],
        false
    );
    let ind_a_codes: Vec<&str> = ver_a_ind.payload["policy_evaluation"]["violations"]
        .as_array()
        .expect("violations array")
        .iter()
        .filter_map(|v| v["code"].as_str())
        .collect();
    assert!(
        ind_a_codes.contains(&"VALIDATION_LEVEL_TOO_LOW"),
        "industrial_release must block software-only FEM with VALIDATION_LEVEL_TOO_LOW, got {ind_a_codes:?}"
    );

    // -------------------------------------------------------------------------
    // Step B: Edit Flansch_H: 18 -> 20 mm -> IMMEDIATE Stale & release-blocked
    // -------------------------------------------------------------------------
    let edit_20 = sess.call_tool(
        "cad_set_parameter",
        &json!({
            "name": "Flansch_H",
            "expr": "20",
            "unit": "mm"
        }),
    );
    assert!(
        !edit_20.is_error,
        "Step B cad_set_parameter failed: {}",
        edit_20.payload
    );
    assert_eq!(edit_20.payload["evaluated_parameters"]["Flansch_H"], 20.0);
    assert!(
        (edit_20.payload["mass_properties"]["bbox_size_mm"][1]
            .as_f64()
            .unwrap()
            - 48.0)
            .abs()
            < 1e-3
    );
    let h20 = edit_20.payload["model_hash"]
        .as_str()
        .expect("model_hash after edit")
        .to_string();
    assert_ne!(h20, h18, "Flansch_H 18 -> 20 mm must change model_hash");
    assert_eq!(edit_20.payload["structural_fem_status"], "Stale");
    assert_eq!(edit_20.payload["evidence_release_allowed"], false);

    let ver_b = sess.call_tool(
        "cad_verify_engineering",
        &json!({
            "build_evidence_graph": true,
            "validation_policy": "concept_design",
            "require_verified_fem": true,
            "coupled_scenario": low_rpm_scenario
        }),
    );
    assert!(!ver_b.is_error);
    assert_eq!(ver_b.payload["evidence_graph"]["model_hash"], h20);
    assert_eq!(
        ver_b.payload["evidence_graph"]["nodes"]["analysis.structural_fem"]["status"],
        "Stale"
    );
    assert_eq!(ver_b.payload["evidence_graph"]["release_allowed"], false);
    assert_eq!(ver_b.payload["release_decision"]["release_allowed"], false);
    assert_eq!(ver_b.payload["fem_sync_status"], "Stale");
    let stale_codes: Vec<&str> = ver_b.payload["policy_evaluation"]["violations"]
        .as_array()
        .expect("stale violations")
        .iter()
        .filter_map(|v| v["code"].as_str())
        .collect();
    assert!(
        stale_codes.contains(&"STALE_EVIDENCE"),
        "Step B must report STALE_EVIDENCE, got {stale_codes:?}"
    );
    assert!(
        stale_codes.contains(&"FEM_MODEL_BINDING_MISMATCH"),
        "Step B must report FEM_MODEL_BINDING_MISMATCH, got {stale_codes:?}"
    );

    // -------------------------------------------------------------------------
    // Step C: Re-run Tet10 FEM on 20 mm (same config) -> Valid & current
    // -------------------------------------------------------------------------
    let fem20 = sess.call_tool("cad_run_fem", &fem_args);
    assert!(
        !fem20.is_error,
        "Step C cad_run_fem(tet10, 20 mm) failed: {}",
        fem20.payload
    );
    assert_eq!(fem20.payload["ok"], true, "{}", fem20.payload);
    assert_eq!(fem20.payload["status"], "Valid");
    assert_eq!(fem20.payload["validation_level"], "NumericalSimulation");
    assert_eq!(fem20.payload["externally_physically_validated"], false);
    assert_eq!(fem20.payload["model_revision_sha256"], h20);
    assert_eq!(fem20.payload["evidence_attached"], true);
    assert_eq!(
        fem20.payload["tet10_jacobian_cert"]["all_certified_positive"],
        true
    );
    let brep20 = fem20.payload["brep_solid_sha256"]
        .as_str()
        .expect("brep20")
        .to_string();
    let vol_mesh20 = fem20.payload["volume_mesh_sha256"]
        .as_str()
        .expect("vol_mesh20")
        .to_string();
    let mass20 = fem20.payload["mass_kg"].as_f64().expect("mass20");
    let disp20 = fem20.payload["max_displacement_mm"]
        .as_f64()
        .expect("disp20");
    assert_ne!(brep20, brep18);
    assert!(
        mass20 > mass18,
        "20 mm flange mass ({mass20}) must exceed 18 mm ({mass18})"
    );
    eprintln!(
        "[MCP Step C 20mm] H={} mass={:.4}kg dofs={} disp={:.6}mm vm={:.3}MPa mesh={:.1}ms solve={:.1}ms bernstein={}/{}/{} lb={:.3e}",
        &h20[..12],
        mass20,
        fem20.payload["num_dofs"],
        disp20,
        fem20.payload["max_von_mises_mpa"].as_f64().unwrap_or(0.0),
        fem20.payload["meshing_ms"].as_f64().unwrap_or(0.0),
        fem20.payload["solve_ms"].as_f64().unwrap_or(0.0),
        fem20.payload["tet10_jacobian_cert"]["certified_positive_elements"],
        fem20.payload["tet10_jacobian_cert"]["certified_inverted_elements"],
        fem20.payload["tet10_jacobian_cert"]["inconclusive_elements"],
        fem20.payload["tet10_jacobian_cert"]["min_bernstein_lb"]
            .as_f64()
            .unwrap_or(0.0),
    );

    let ver_c = sess.call_tool(
        "cad_verify_engineering",
        &json!({
            "build_evidence_graph": true,
            "validation_policy": "concept_design",
            "require_verified_fem": true,
            "coupled_scenario": low_rpm_scenario
        }),
    );
    assert!(!ver_c.is_error);
    assert_eq!(
        ver_c.payload["evidence_graph"]["nodes"]["analysis.structural_fem"]["status"],
        "Valid"
    );
    assert_eq!(ver_c.payload["release_decision"]["release_allowed"], true);
    assert_eq!(
        ver_c.payload["structural_fem_ledger"]
            .as_array()
            .map(Vec::len),
        Some(2),
        "Ledger must retain both H18 and H20 revisions"
    );

    // -------------------------------------------------------------------------
    // Step D1: Cold .hcad & .hcproj Save/Reopen + Disk-Tamper Negative Checks
    // -------------------------------------------------------------------------
    let doc_hash_before_save = hainbuch_core::evidence::ContentHash::from_json(&sess.doc);
    let save_hcad = sess.call_tool("cad_save", &json!({ "path": "dn110_20mm.hcad" }));
    assert!(
        !save_hcad.is_error,
        "save .hcad failed: {}",
        save_hcad.payload
    );
    assert_eq!(save_hcad.payload["evidence_persisted"], true);

    let save_hcproj = sess.call_tool("cad_save", &json!({ "path": "dn110_20mm.hcproj" }));
    assert!(
        !save_hcproj.is_error,
        "save .hcproj failed: {}",
        save_hcproj.payload
    );
    assert_eq!(save_hcproj.payload["evidence_persisted"], true);

    // Reopen .hcad in a completely fresh session -> H20 Valid, H18 archived, ContentHash invariant
    let mut cold_hcad = AgentSession::new_empty("ColdHcad").with_workspace_root(Some(ws.clone()));
    let open_hcad = cold_hcad.call_tool("cad_open", &json!({ "path": "dn110_20mm.hcad" }));
    assert!(
        !open_hcad.is_error,
        "open .hcad failed: {}",
        open_hcad.payload
    );
    assert_eq!(
        hainbuch_core::evidence::ContentHash::from_json(&cold_hcad.doc),
        doc_hash_before_save,
        "PartDocument ContentHash must be invariant with persisted evidence (zero self-invalidation)"
    );
    let ver_cold_hcad = cold_hcad.call_tool(
        "cad_verify_engineering",
        &json!({
            "build_evidence_graph": true,
            "validation_policy": "concept_design",
            "require_verified_fem": true,
            "coupled_scenario": low_rpm_scenario
        }),
    );
    assert!(!ver_cold_hcad.is_error);
    assert_eq!(
        ver_cold_hcad.payload["evidence_graph"]["nodes"]["analysis.structural_fem"]["status"],
        "Valid"
    );
    assert_eq!(
        ver_cold_hcad.payload["release_decision"]["release_allowed"],
        true
    );
    assert_eq!(
        ver_cold_hcad.payload["structural_fem_ledger"]
            .as_array()
            .map(Vec::len),
        Some(2)
    );

    // Reopen .hcproj in a completely fresh session -> H20 Valid, H18 archived
    let mut cold_hcproj =
        AgentSession::new_empty("ColdHcproj").with_workspace_root(Some(ws.clone()));
    let open_hcproj = cold_hcproj.call_tool("cad_open", &json!({ "path": "dn110_20mm.hcproj" }));
    assert!(
        !open_hcproj.is_error,
        "open .hcproj failed: {}",
        open_hcproj.payload
    );
    let ver_cold_hcproj = cold_hcproj.call_tool(
        "cad_verify_engineering",
        &json!({
            "build_evidence_graph": true,
            "validation_policy": "concept_design",
            "require_verified_fem": true,
            "coupled_scenario": low_rpm_scenario
        }),
    );
    assert!(!ver_cold_hcproj.is_error);
    assert_eq!(
        ver_cold_hcproj.payload["evidence_graph"]["nodes"]["analysis.structural_fem"]["status"],
        "Valid"
    );
    assert_eq!(
        ver_cold_hcproj.payload["release_decision"]["release_allowed"],
        true
    );
    assert_eq!(
        ver_cold_hcproj.payload["structural_fem_ledger"]
            .as_array()
            .map(Vec::len),
        Some(2)
    );

    // Tamper negative 1: mutate ONLY Flansch_H "20" -> "21" in raw .hcad JSON on disk
    // (leaving `hainbuch_evidence_envelope` byte-for-byte untouched) -> MUST open Stale/blocked!
    let raw_hcad = std::fs::read_to_string(ws.join("dn110_20mm.hcad")).expect("read .hcad");
    let flansch_pos = raw_hcad
        .find("\"Flansch_H\"")
        .expect("Flansch_H parameter in .hcad");
    let expr_rel = raw_hcad[flansch_pos..]
        .find("\"20\"")
        .expect("Flansch_H expr \"20\" in .hcad");
    let expr_abs = flansch_pos + expr_rel;
    let mut tampered_param_raw = String::with_capacity(raw_hcad.len());
    tampered_param_raw.push_str(&raw_hcad[..expr_abs]);
    tampered_param_raw.push_str("\"21\"");
    tampered_param_raw.push_str(&raw_hcad[expr_abs + 4..]);
    std::fs::write(ws.join("tampered_param.hcad"), &tampered_param_raw)
        .expect("write tampered_param.hcad");

    let mut tamper_param_sess =
        AgentSession::new_empty("TamperParam").with_workspace_root(Some(ws.clone()));
    let open_tp =
        tamper_param_sess.call_tool("cad_open", &json!({ "path": "tampered_param.hcad" }));
    assert!(!open_tp.is_error, "{}", open_tp.payload);
    assert_eq!(
        open_tp.payload["evidence_summary"]["structural_fem_status"],
        "Stale"
    );
    assert_eq!(
        open_tp.payload["evidence_summary"]["release_allowed"],
        false
    );
    let ver_tp = tamper_param_sess.call_tool(
        "cad_verify_engineering",
        &json!({
            "build_evidence_graph": true,
            "validation_policy": "concept_design",
            "require_verified_fem": true,
            "coupled_scenario": low_rpm_scenario
        }),
    );
    assert_eq!(
        ver_tp.payload["evidence_graph"]["nodes"]["analysis.structural_fem"]["status"],
        "Stale"
    );
    assert_eq!(ver_tp.payload["release_decision"]["release_allowed"], false);

    // Tamper negative 2: corrupt 1 char of evidence envelope in .hcad -> MUST fail closed on open!
    let mut env_tamper_json: Value = serde_json::from_str(&raw_hcad).expect("parse .hcad");
    let orig_sha = env_tamper_json["hainbuch_evidence_envelope"]["envelope_sha256"]
        .as_str()
        .expect("envelope_sha256")
        .to_string();
    let flipped = if let Some(rest) = orig_sha.strip_prefix('0') {
        format!("1{rest}")
    } else {
        format!("0{}", &orig_sha[1..])
    };
    env_tamper_json["hainbuch_evidence_envelope"]["envelope_sha256"] = json!(flipped);
    std::fs::write(
        ws.join("tampered_env.hcad"),
        serde_json::to_string_pretty(&env_tamper_json).expect("serialize tampered_env"),
    )
    .expect("write tampered_env.hcad");
    let open_te = tamper_param_sess.call_tool("cad_open", &json!({ "path": "tampered_env.hcad" }));
    assert!(
        open_te.is_error,
        "1-byte tampered evidence envelope in .hcad MUST fail closed: {}",
        open_te.payload
    );

    // Tamper negative 3: corrupt 1 byte of persisted .hcproj archive on disk -> MUST fail closed!
    let mut hcproj_bytes = std::fs::read(ws.join("dn110_20mm.hcproj")).expect("read .hcproj");
    let mid = hcproj_bytes.len() / 2;
    hcproj_bytes[mid] ^= 0x01;
    std::fs::write(ws.join("tampered.hcproj"), &hcproj_bytes).expect("write tampered.hcproj");
    let open_thc = tamper_param_sess.call_tool("cad_open", &json!({ "path": "tampered.hcproj" }));
    assert!(
        open_thc.is_error,
        "1-byte tampered .hcproj archive MUST fail closed: {}",
        open_thc.payload
    );

    // -------------------------------------------------------------------------
    // Step D2: Undo (20 -> 18 mm) & Redo (18 -> 20 mm) Revision-Scoped Ledger
    // -------------------------------------------------------------------------
    let undo_res = sess.call_tool("cad_undo_redo", &json!({ "action": "undo" }));
    assert!(!undo_res.is_error, "Undo failed: {}", undo_res.payload);
    assert!(
        (undo_res.payload["mass_properties"]["bbox_size_mm"][1]
            .as_f64()
            .unwrap()
            - 46.0)
            .abs()
            < 1e-3
    );
    assert_eq!(undo_res.payload["evidence_summary"]["model_hash"], h18);
    assert_eq!(
        undo_res.payload["evidence_summary"]["structural_fem_status"],
        "Valid"
    );

    let ver_undo = sess.call_tool(
        "cad_verify_engineering",
        &json!({
            "build_evidence_graph": true,
            "validation_policy": "concept_design",
            "require_verified_fem": true,
            "coupled_scenario": low_rpm_scenario
        }),
    );
    assert!(!ver_undo.is_error);
    assert_eq!(
        ver_undo.payload["release_decision"]["release_allowed"],
        true
    );
    assert_eq!(
        ver_undo.payload["structural_fem_telemetry"]["volume_mesh_sha256"],
        vol_mesh18
    );
    assert!(
        (ver_undo.payload["structural_fem_telemetry"]["max_displacement_mm"]
            .as_f64()
            .unwrap()
            - disp18)
            .abs()
            < 1e-12
    );
    let undo_ledger = ver_undo.payload["structural_fem_ledger"]
        .as_array()
        .expect("undo ledger");
    assert_eq!(undo_ledger.len(), 2);
    assert!(undo_ledger.iter().any(|e| e["key"]["model_hash"] == h18
        && e["is_active"] == true
        && e["status"] == "Valid"));
    assert!(undo_ledger.iter().any(|e| e["key"]["model_hash"] == h20
        && e["is_active"] == false
        && e["status"] == "Stale"));

    let redo_res = sess.call_tool("cad_undo_redo", &json!({ "action": "redo" }));
    assert!(!redo_res.is_error, "Redo failed: {}", redo_res.payload);
    assert!(
        (redo_res.payload["mass_properties"]["bbox_size_mm"][1]
            .as_f64()
            .unwrap()
            - 48.0)
            .abs()
            < 1e-3
    );
    assert_eq!(redo_res.payload["evidence_summary"]["model_hash"], h20);
    assert_eq!(
        redo_res.payload["evidence_summary"]["structural_fem_status"],
        "Valid"
    );

    let ver_redo = sess.call_tool(
        "cad_verify_engineering",
        &json!({
            "build_evidence_graph": true,
            "validation_policy": "concept_design",
            "require_verified_fem": true,
            "coupled_scenario": low_rpm_scenario
        }),
    );
    assert!(!ver_redo.is_error);
    assert_eq!(
        ver_redo.payload["release_decision"]["release_allowed"],
        true
    );
    assert_eq!(
        ver_redo.payload["structural_fem_telemetry"]["volume_mesh_sha256"],
        vol_mesh20
    );
    assert!(
        (ver_redo.payload["structural_fem_telemetry"]["max_displacement_mm"]
            .as_f64()
            .unwrap()
            - disp20)
            .abs()
            < 1e-12
    );
    let redo_ledger = ver_redo.payload["structural_fem_ledger"]
        .as_array()
        .expect("redo ledger");
    assert_eq!(redo_ledger.len(), 2);
    assert!(redo_ledger.iter().any(|e| e["key"]["model_hash"] == h20
        && e["is_active"] == true
        && e["status"] == "Valid"));
    assert!(redo_ledger.iter().any(|e| e["key"]["model_hash"] == h18
        && e["is_active"] == false
        && e["status"] == "Stale"));

    // Final negative control: industrial_release MUST stay blocked (no physical validation claimed)
    let ver_final_ind = sess.call_tool(
        "cad_verify_engineering",
        &json!({
            "build_evidence_graph": true,
            "validation_policy": "industrial_release",
            "coupled_scenario": low_rpm_scenario
        }),
    );
    assert_eq!(
        ver_final_ind.payload["release_decision"]["release_allowed"],
        false
    );
    let final_ind_codes: Vec<&str> = ver_final_ind.payload["policy_evaluation"]["violations"]
        .as_array()
        .expect("final industrial violations")
        .iter()
        .filter_map(|v| v["code"].as_str())
        .collect();
    assert!(
        final_ind_codes.contains(&"VALIDATION_LEVEL_TOO_LOW"),
        "Final industrial_release must remain blocked with VALIDATION_LEVEL_TOO_LOW, got {final_ind_codes:?}"
    );
}

#[test]
fn c19b_dfm_check_preserves_transport_ok_vs_engineering_verdict_separation() {
    let sess = AgentSession::new_sample_flange();

    // 1. Passing DFM: transport OK (is_error=false, ok=true) AND engineering passed=true
    let mut sess_pass = sess;
    let pass_res = sess_pass.call_tool("cad_dfm_check", &json!({ "min_wall_mm": 1.5 }));
    assert!(
        !pass_res.is_error,
        "passing cad_dfm_check must be transport-OK: {}",
        pass_res.payload
    );
    assert_eq!(pass_res.payload["ok"], true);
    assert_eq!(pass_res.payload["passed"], true);

    // 2. Failing DFM threshold: API/MCP transport stays OK (is_error=false, ok=true),
    //    while engineering verdict is explicitly passed=false (CLI translates this to non-zero exit).
    let fail_res = sess_pass.call_tool("cad_dfm_check", &json!({ "min_wall_mm": 1000.0 }));
    assert!(
        !fail_res.is_error,
        "cad_dfm_check must preserve ToolResult transport-OK when engineering verdict fails"
    );
    assert_eq!(fail_res.payload["ok"], true);
    assert_eq!(fail_res.payload["passed"], false);
    let codes: Vec<&str> = fail_res.payload["risk_flags"]
        .as_array()
        .expect("risk_flags array")
        .iter()
        .filter_map(|f| f["code"].as_str())
        .collect();
    assert!(
        codes.contains(&"THIN_OVERALL_SECTION") && codes.contains(&"THIN_LOCAL_WALL_3D"),
        "expected thin wall risk flags on min_wall=1000, got: {codes:?}"
    );

    // 3. Genuine precondition / transport error (empty part with no 3D solid) sets is_error=true, ok=false
    let mut empty_sess = AgentSession::default();
    let err_res = empty_sess.call_tool("cad_dfm_check", &json!({}));
    assert!(
        err_res.is_error,
        "cad_dfm_check without a 3D solid must return transport is_error=true"
    );
    assert_eq!(err_res.payload["ok"], false);
}

#[test]
fn c19b_tolerance_scan_and_optimize_consume_bound_pmi_and_separate_plan_from_confirmed_apply() {
    let base = PrivateTempDir::new("c19b_tol_opt_consistency").expect("temp dir");
    let ws = base.path().join("ws");
    std::fs::create_dir_all(&ws).unwrap();

    // 1. Unbound default part honestly reports ExploratoryTemplateDefault (all_tolerances_bound=false)
    let mut default_sess = AgentSession::new_sample_flange();
    let default_scan = default_sess.call_tool(
        "cad_tolerance_scan",
        &json!({ "mode": "scan", "sample_count": 64, "halton_seed": 42 }),
    );
    assert!(
        !default_scan.is_error,
        "default scan failed: {}",
        default_scan.payload
    );
    assert_eq!(default_scan.payload["all_tolerances_bound"], false);
    assert_eq!(
        default_scan.payload["release_grade_tolerance_verified"],
        false
    );
    assert_eq!(default_scan.payload["halton_seed"], 42);
    assert!(
        default_scan.payload["items"]
            .as_array()
            .expect("items")
            .iter()
            .all(|it| it["provenance"] == "ExploratoryTemplateDefault"),
        "template defaults must NEVER be disguised as CAD-bound: {}",
        default_scan.payload
    );

    // 2. Build TWO identical B-Reps differing ONLY in explicitly bound PMI tolerance (0.010 vs 0.020 mm)
    let mut doc_010 = PartDocument::sample_hainbuch_flange();
    let build = doc_010.rebuild(0.25);
    let target_face = build
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar)
        .expect("planar face on sample_hainbuch_flange");
    let target_face_id = target_face.id;
    let target_tnp = build
        .tnp_registry
        .face_id_to_key
        .get(&target_face_id)
        .cloned();
    let target_sig = Some(FaceSignature::from(target_face));

    let mut doc_020 = doc_010.clone();
    let eid_010 = doc_010.bind_pmi_dimension_tolerance(
        "spec:pocket_width:c19b",
        Some("case:c19b_two_brep".into()),
        "Freistasche Breite",
        hainbuch_core::tolerance_scan::ToleranceCategory::NonFunctionalPocket,
        18.0,
        -0.005,
        0.005,
        Some(0.020),
        None,
        Some(2),
        Some(target_face_id),
        target_tnp.clone(),
        target_sig.clone(),
        "C19B bound 0.010 mm PMI tolerance",
    );
    let eid_020 = doc_020.bind_pmi_dimension_tolerance(
        "spec:pocket_width:c19b",
        Some("case:c19b_two_brep".into()),
        "Freistasche Breite",
        hainbuch_core::tolerance_scan::ToleranceCategory::NonFunctionalPocket,
        18.0,
        -0.010,
        0.010,
        Some(0.040),
        None,
        Some(2),
        Some(target_face_id),
        target_tnp,
        target_sig,
        "C19B bound 0.020 mm PMI tolerance",
    );
    assert_eq!(eid_010, eid_020);

    let p010 = ws.join("part_010.hcad");
    let p020 = ws.join("part_020.hcad");
    doc_010.save_to_file(&p010).unwrap();
    doc_020.save_to_file(&p020).unwrap();

    let mut sess_010 = AgentSession::default().with_workspace_root(Some(ws.clone()));
    assert!(
        !sess_010
            .call_tool("cad_open", &json!({ "path": "part_010.hcad" }))
            .is_error
    );
    let mut sess_020 = AgentSession::default().with_workspace_root(Some(ws.clone()));
    assert!(
        !sess_020
            .call_tool("cad_open", &json!({ "path": "part_020.hcad" }))
            .is_error
    );

    let scan_010 = sess_010.call_tool(
        "cad_tolerance_scan",
        &json!({ "mode": "scan", "sample_count": 64, "halton_seed": 42 }),
    );
    let scan_020 = sess_020.call_tool(
        "cad_tolerance_scan",
        &json!({ "mode": "scan", "sample_count": 64, "halton_seed": 42 }),
    );
    assert!(!scan_010.is_error, "scan_010 failed: {}", scan_010.payload);
    assert!(!scan_020.is_error, "scan_020 failed: {}", scan_020.payload);

    assert_eq!(scan_010.payload["all_tolerances_bound"], true);
    assert_eq!(scan_020.payload["all_tolerances_bound"], true);
    assert_eq!(
        scan_010.payload["scan_identity"]["geometry_brep_sha256"],
        scan_020.payload["scan_identity"]["geometry_brep_sha256"],
        "identical B-Reps must have identical geometry_brep_sha256"
    );
    assert_ne!(
        scan_010.payload["scan_identity"]["tolerance_specs_sha256"],
        scan_020.payload["scan_identity"]["tolerance_specs_sha256"],
        "distinct bound tolerances must produce distinct tolerance_specs_sha256"
    );

    let item_010 = &scan_010.payload["items"][0];
    let item_020 = &scan_020.payload["items"][0];
    assert_eq!(item_010["spec_id"], "spec:pocket_width:c19b");
    assert_eq!(item_010["case_id"], "case:c19b_two_brep");
    assert_eq!(item_010["provenance"], "BoundPmiDimension");
    assert_eq!(
        item_010["binding_target"]["pmi_dimension_entity_id"],
        json!(eid_010)
    );
    assert_eq!(item_010["binding_target"]["face_id"], json!(target_face_id));
    assert!((item_010["current_tol"].as_f64().unwrap() - 0.010).abs() < 1e-9);
    assert!((item_020["current_tol"].as_f64().unwrap() - 0.020).abs() < 1e-9);

    // 3. Dry-run / recommendation plan: 0 mutation on doc_010
    let dry_opt = sess_010.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "apply_tolerances",
            "dry_run": true,
            "rpm": 6000.0,
            "sample_count": 64,
            "halton_seed": 42
        }),
    );
    assert!(!dry_opt.is_error, "dry_opt failed: {}", dry_opt.payload);
    assert_eq!(dry_opt.payload["dry_run"], true);
    assert_eq!(dry_opt.payload["committed"], false);
    assert_eq!(dry_opt.payload["all_tolerances_bound"], true);
    let proposed = dry_opt.payload["tolerance_plan"]["proposed_changes"]
        .as_array()
        .expect("proposed_changes");
    assert_eq!(proposed.len(), 1);
    assert_eq!(proposed[0]["spec_id"], "spec:pocket_width:c19b");
    assert!((proposed[0]["proposed_tol"].as_f64().unwrap() - 0.020).abs() < 1e-9);
    assert!(
        (sess_010.doc.pmi_dimensions[0].upper_tol_si.unwrap()
            - sess_010.doc.pmi_dimensions[0].lower_tol_si.unwrap()
            - 0.010)
            .abs()
            < 1e-9,
        "dry_run must leave doc.pmi_dimensions untouched"
    );

    // 4a. Unconfirmed apply_tolerances (no confirmed_spec_ids): strictly read-only, 0 mutation
    let unconfirmed = sess_010.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "apply_tolerances",
            "dry_run": false,
            "rpm": 6000.0,
            "sample_count": 64,
            "halton_seed": 42
        }),
    );
    assert!(!unconfirmed.is_error);
    assert_eq!(unconfirmed.payload["applied"], false);
    assert_eq!(unconfirmed.payload["committed"], false);
    assert_eq!(unconfirmed.payload["read_only_preview"], true);
    let plan_fp = unconfirmed.payload["plan_fingerprint_sha256"]
        .as_str()
        .expect("plan_fingerprint_sha256")
        .to_string();
    assert_eq!(plan_fp.len(), 64);

    // 4b. Empty confirmation array: fail-closed error, 0 mutation
    let empty_confirm = sess_010.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "apply_tolerances",
            "dry_run": false,
            "confirmed_spec_ids": [],
            "plan_fingerprint_sha256": plan_fp,
            "rpm": 6000.0,
            "sample_count": 64,
            "halton_seed": 42
        }),
    );
    assert!(
        empty_confirm.is_error,
        "empty confirmed_spec_ids must fail closed: {}",
        empty_confirm.payload
    );
    assert!(
        (sess_010.doc.pmi_dimensions[0].upper_tol_si.unwrap()
            - sess_010.doc.pmi_dimensions[0].lower_tol_si.unwrap()
            - 0.010)
            .abs()
            < 1e-9,
        "rejected empty confirmation must leave doc.pmi_dimensions untouched"
    );

    // 5. Explicit plan-bound confirmation persists 0.010 -> 0.020 mm onto doc.pmi_dimensions & survives save/reopen
    let confirmed_opt = sess_010.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "apply_tolerances",
            "dry_run": false,
            "confirmed_spec_ids": ["spec:pocket_width:c19b"],
            "plan_fingerprint_sha256": plan_fp,
            "rpm": 6000.0,
            "sample_count": 64,
            "halton_seed": 42
        }),
    );
    assert!(
        !confirmed_opt.is_error,
        "confirmed apply_tolerances failed: {}",
        confirmed_opt.payload
    );
    assert_eq!(confirmed_opt.payload["applied"], true);
    assert_eq!(confirmed_opt.payload["committed"], true);
    assert!(
        !sess_010
            .call_tool("cad_save", &json!({ "path": "part_010_persisted.hcad" }))
            .is_error
    );

    let mut reopened = AgentSession::default().with_workspace_root(Some(ws.clone()));
    assert!(
        !reopened
            .call_tool("cad_open", &json!({ "path": "part_010_persisted.hcad" }))
            .is_error
    );
    let scan_after = reopened.call_tool(
        "cad_tolerance_scan",
        &json!({ "mode": "scan", "sample_count": 64, "halton_seed": 42 }),
    );
    assert!(!scan_after.is_error);
    assert_eq!(scan_after.payload["all_tolerances_bound"], true);
    assert!(
        (scan_after.payload["items"][0]["current_tol"]
            .as_f64()
            .unwrap()
            - 0.020)
            .abs()
            < 1e-9,
        "subsequent tolerance scan after save/reopen must consume persisted 0.020 mm tolerance: {}",
        scan_after.payload
    );
}

#[test]
fn c19b2_strict_verify_schema_rejects_typos_duplicates_bad_types_and_nested_unknown_keys() {
    let mut sess = AgentSession::new_sample_flange();

    // 1. Unknown top-level & nested keys MUST fail closed naming the exact unknown key
    let unknown_cases: Vec<(&str, Value, &str)> = vec![
        (
            "top-level typo max_mas_kg",
            json!({ "max_mas_kg": 0.001 }),
            "max_mas_kg",
        ),
        (
            "nested criteria typo",
            json!({ "criteria": { "max_mas_kg": 0.001 } }),
            "criteria.max_mas_kg",
        ),
        (
            "nested spec typo",
            json!({ "spec": { "min_wal_mm": 1.0 } }),
            "spec.min_wal_mm",
        ),
        (
            "control key placed inside criteria",
            json!({ "criteria": { "validation_policy": "concept_design" } }),
            "criteria.validation_policy",
        ),
        (
            "unknown key in coupled_scenario",
            json!({
                "coupled_scenario": {
                    "operating_rpm": 1000.0,
                    "bogus_scenario_key": 42
                }
            }),
            "coupled_scenario.bogus_scenario_key",
        ),
        (
            "unknown key in fem_static",
            json!({
                "fem_static": {
                    "force_n": [0.0, -500.0, 0.0],
                    "bad_fem_param": 1
                }
            }),
            "fem_static.bad_fem_param",
        ),
        (
            "unknown key in iso286_fit",
            json!({
                "iso286_fit": {
                    "nominal_dia_mm": 20.0,
                    "hole_zone": "H7",
                    "shaft_zone": "g6",
                    "unknown_fit_key": true
                }
            }),
            "iso286_fit.unknown_fit_key",
        ),
        (
            "unknown key in physical_validations",
            json!({
                "physical_validations": [{
                    "node_id": "analysis.clamping_envelope",
                    "test_report_ref": "R1",
                    "passed_physical_test": true,
                    "extra_typo": 99
                }]
            }),
            "physical_validations[0].extra_typo",
        ),
    ];
    for (label, payload, expected_key) in unknown_cases {
        let res = sess.call_tool("cad_verify_engineering", &payload);
        assert!(
            res.is_error,
            "case '{label}' must fail closed, got: {}",
            res.payload
        );
        let msg = res.payload["error"].as_str().unwrap_or("");
        assert!(
            msg.contains(expected_key),
            "case '{label}' error must mention '{expected_key}', got: {msg}"
        );
    }

    // 2. Duplicate containers & duplicate semantic criteria MUST fail closed
    let duplicate_cases: Vec<(&str, Value)> = vec![
        (
            "spec + criteria both present",
            json!({ "spec": { "max_mass_kg": 2.0 }, "criteria": { "min_mass_kg": 0.1 } }),
        ),
        (
            "flat + nested criteria max_mass_kg",
            json!({ "max_mass_kg": 1.7, "criteria": { "max_mass_kg": 2.0 } }),
        ),
        (
            "flat + nested spec max_mass_kg",
            json!({ "max_mass_kg": 1.7, "spec": { "max_mass_kg": 1.7 } }),
        ),
        (
            "alias duplicate min_wall_mm + min_wall_thickness_mm",
            json!({ "min_wall_mm": 1.0, "min_wall_thickness_mm": 1.5 }),
        ),
        (
            "alias duplicate balancing_grade + target_balancing_grade",
            json!({ "balancing_grade": "G2.5", "target_balancing_grade": "G2_5" }),
        ),
        (
            "alias duplicate check_step_roundtrip + verify_step_roundtrip",
            json!({ "check_step_roundtrip": true, "verify_step_roundtrip": false }),
        ),
        (
            "alias duplicate check_watertight_mesh + require_watertight_mesh",
            json!({ "check_watertight_mesh": true, "require_watertight_mesh": false }),
        ),
        (
            "flat + nested spec require_authoritative_gdt_bindings",
            json!({
                "require_authoritative_gdt_bindings": true,
                "spec": { "require_authoritative_gdt_bindings": false }
            }),
        ),
        (
            "flat + nested criteria require_authoritative_gdt_bindings",
            json!({
                "require_authoritative_gdt_bindings": false,
                "criteria": { "require_authoritative_gdt_bindings": false }
            }),
        ),
        (
            "control duplicate evidence_graph + build_evidence_graph",
            json!({ "evidence_graph": true, "build_evidence_graph": true }),
        ),
    ];
    for (label, payload) in duplicate_cases {
        let res = sess.call_tool("cad_verify_engineering", &payload);
        assert!(
            res.is_error,
            "duplicate case '{label}' must fail closed, got: {}",
            res.payload
        );
    }

    // 3. Wrong JSON types, NaN/null-coerced floats, negative/invalid bounds MUST fail closed
    let invalid_type_cases: Vec<(&str, Value)> = vec![
        ("non-object root array", json!([])),
        ("string max_mass_kg", json!({ "max_mass_kg": "1.7" })),
        ("string verify_pmi_gdt", json!({ "verify_pmi_gdt": "yes" })),
        ("numeric verify_pmi_gdt", json!({ "verify_pmi_gdt": 1 })),
        (
            "NaN -> null max_mass_kg",
            json!({ "max_mass_kg": f64::NAN }),
        ),
        ("negative max_mass_kg", json!({ "max_mass_kg": -1.0 })),
        ("zero max_mass_kg", json!({ "max_mass_kg": 0.0 })),
        ("negative min_mass_kg", json!({ "min_mass_kg": -0.5 })),
        (
            "min_mass_kg > max_mass_kg",
            json!({ "min_mass_kg": 2.0, "max_mass_kg": 1.0 }),
        ),
        ("negative balancing_rpm", json!({ "balancing_rpm": -100.0 })),
        ("float min_faces", json!({ "min_faces": 2.5 })),
        (
            "short expected_bbox_size_mm",
            json!({ "expected_bbox_size_mm": [10.0, 20.0] }),
        ),
        ("negative deflection_mm", json!({ "deflection_mm": -0.1 })),
        ("string evidence_graph", json!({ "evidence_graph": "true" })),
        (
            "require_pmi_gdt_present=true with verify_pmi_gdt=false",
            json!({ "verify_pmi_gdt": false, "require_pmi_gdt_present": true }),
        ),
        (
            "string require_authoritative_gdt_bindings",
            json!({ "require_authoritative_gdt_bindings": "true" }),
        ),
        (
            "numeric require_authoritative_gdt_bindings",
            json!({ "require_authoritative_gdt_bindings": 1 }),
        ),
        (
            "nested string spec.require_authoritative_gdt_bindings",
            json!({ "spec": { "require_authoritative_gdt_bindings": "true" } }),
        ),
        (
            "require_authoritative_gdt_bindings=true with verify_pmi_gdt=false",
            json!({ "verify_pmi_gdt": false, "require_authoritative_gdt_bindings": true }),
        ),
    ];
    for (label, payload) in invalid_type_cases {
        let res = sess.call_tool("cad_verify_engineering", &payload);
        assert!(
            res.is_error,
            "invalid type/bound case '{label}' must fail closed, got: {}",
            res.payload
        );
    }

    // 4. Clean positive call separating criteria & control parameters MUST succeed
    let ok_res = sess.call_tool(
        "cad_verify_engineering",
        &json!({
            "criteria": {
                "min_wall_mm": 1.0,
                "max_mass_kg": 2.0,
                "check_watertight_mesh": true,
                "verify_pmi_gdt": true,
                "require_authoritative_gdt_bindings": false
            },
            "deflection_mm": 0.22
        }),
    );
    assert!(
        !ok_res.is_error,
        "valid strict verify failed: {}",
        ok_res.payload
    );
    assert_eq!(ok_res.payload["ok"], true);
    assert_eq!(ok_res.payload["overall_verdict"], "PASS");
    assert_eq!(ok_res.payload["overall_passed"], true);

    // 5. Full EngineeringSpec serialization parity (compile-time exhaustive field check + strict parser roundtrip!)
    let full_spec = hainbuch_core::verify::EngineeringSpec {
        target_volume_mm3: Some(200_000.0),
        volume_tolerance_pct: 5.0,
        min_volume_mm3: Some(100_000.0),
        max_volume_mm3: Some(300_000.0),
        min_mass_kg: Some(0.5),
        max_mass_kg: Some(3.0),
        expected_bbox_size_mm: Some([110.0, 46.0, 110.0]),
        bbox_tolerance_mm: 1.0,
        min_faces: Some(5),
        max_faces: Some(200),
        require_valid_brep: true,
        require_zero_rebuild_errors: true,
        require_zero_slivers: true,
        min_wall_thickness_mm: 1.0,
        verify_step_roundtrip: false,
        step_volume_tolerance_pct: 0.5,
        iso286_fit: Some(hainbuch_core::verify::Iso286FitRequirement {
            nominal_dia_mm: 20.0,
            hole_zone: "H7".into(),
            shaft_zone: "g6".into(),
            expected_fit_kind: Some("clearance".into()),
        }),
        fem_static: Some(hainbuch_core::verify::FemStaticRequirement {
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -500.0, 0.0],
            min_safety_factor: 1.5,
            max_displacement_mm: Some(0.5),
            grid_resolution: 6,
        }),
        fem_thermal: Some(hainbuch_core::verify::FemThermalRequirement {
            cold_side: BoundarySide::BottomY,
            hot_side: BoundarySide::TopY,
            cold_temp_c: 20.0,
            hot_temp_c: 80.0,
            conductivity_w_mk: 42.0,
            max_allowed_heat_flux_w_m2: Some(1e6),
            grid_resolution: 6,
        }),
        fem_buckling: Some(hainbuch_core::verify::FemBucklingRequirement {
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -500.0, 0.0],
            min_critical_load_factor: 1.5,
            num_modes: 2,
            grid_resolution: 6,
        }),
        require_watertight_mesh: true,
        max_mesh_volume_error_pct: 1.0,
        balancing_rpm: Some(6000.0),
        target_balancing_grade: Some(Iso1940Grade::G2_5),
        verify_pmi_gdt: true,
        require_pmi_gdt_present: false,
        require_authoritative_gdt_bindings: true,
    };
    let full_spec_json = serde_json::to_value(&full_spec).expect("serialize full EngineeringSpec");
    let parsed_nested = parse_strict_verify_engineering_args(&json!({ "spec": full_spec_json }))
        .expect("strict parser must accept every serialized EngineeringSpec field inside spec");
    assert!(parsed_nested.spec.require_authoritative_gdt_bindings);

    // Top-level and nested require_authoritative_gdt_bindings: true/false both pass strict verify call
    for payload in [
        json!({ "require_authoritative_gdt_bindings": true }),
        json!({ "require_authoritative_gdt_bindings": false }),
        json!({ "spec": { "require_authoritative_gdt_bindings": true } }),
    ] {
        let res = sess.call_tool("cad_verify_engineering", &payload);
        assert!(
            !res.is_error,
            "strict verify must accept require_authoritative_gdt_bindings ({payload}): {}",
            res.payload
        );
    }
}

#[test]
fn c19b2_verified_model_binding_invalidates_on_edits_open_undo_config_and_pmi_drift() {
    let ws = std::env::temp_dir().join(format!(
        "hainbuch_c19b2_binding_{}_{}",
        std::process::id(),
        hainbuch_core::live_sync::now_unix_ms()
    ));
    std::fs::create_dir_all(&ws).expect("create temp ws");

    let mut sess = AgentSession::new_sample_flange()
        .with_workspace_root(Some(ws.clone()))
        .with_verification_gate(true);

    // 1. Draft save BEFORE any verification MUST stay allowed
    let draft_save = sess.call_tool("cad_save", &json!({ "path": "draft_a.hcad" }));
    assert!(
        !draft_save.is_error,
        "draft save without prior verify must remain allowed: {}",
        draft_save.payload
    );

    // 2. Verify PASS establishes immutable VerifiedModelBinding -> save allowed
    let ver_ok = sess.call_tool("cad_verify_engineering", &json!({ "max_mass_kg": 1.7 }));
    assert!(!ver_ok.is_error);
    assert_eq!(ver_ok.payload["overall_verdict"], "PASS");
    assert!(sess.is_verification_valid_for_current_model());
    let binding = sess
        .verified_model_binding()
        .expect("verified_model_binding must be populated after PASS")
        .clone();
    assert!(binding.identity.brep_sha256.is_some());
    assert!(binding.identity.model_fingerprint_sha256.is_some());
    assert_eq!(binding.identity.pmi_digest_sha256.len(), 64);

    let verified_save = sess.call_tool("cad_save", &json!({ "path": "verified_ok.hcad" }));
    assert!(
        !verified_save.is_error,
        "save on exact verified model must succeed: {}",
        verified_save.payload
    );

    // Prepare sentinel for blocked writes
    let sentinel = ws.join("sentinel.hcad");
    std::fs::write(&sentinel, b"SENTINEL_C19B2_SESSION").expect("write sentinel");

    // 3. Parameter edit IMMEDIATELY invalidates PASS -> save/export/cam/drawing blocked, sentinel untouched
    let edit_res = sess.call_tool(
        "cad_set_parameter",
        &json!({ "name": "Flansch_H", "expr": "20" }),
    );
    assert!(!edit_res.is_error, "{}", edit_res.payload);
    assert!(!sess.is_verification_valid_for_current_model());
    assert!(sess.verified_model_binding().is_none());
    let blocked_save = sess.call_tool("cad_save", &json!({ "path": "sentinel.hcad" }));
    assert!(
        blocked_save.is_error,
        "cad_save after unverified parameter edit must be blocked: {}",
        blocked_save.payload
    );
    assert_eq!(
        std::fs::read(&sentinel).expect("read sentinel"),
        b"SENTINEL_C19B2_SESSION"
    );

    // 4. Undo ALSO invalidates (must re-verify even after reverting back!)
    let undo_res = sess.call_tool("cad_undo_redo", &json!({ "action": "undo" }));
    assert!(!undo_res.is_error);
    assert!(!sess.is_verification_valid_for_current_model());
    assert!(
        sess.call_tool("cad_save", &json!({ "path": "sentinel.hcad" }))
            .is_error
    );

    // 5. Re-verify PASS -> cad_open invalidates immediately
    assert_eq!(
        sess.call_tool("cad_verify_engineering", &json!({ "max_mass_kg": 1.7 }))
            .payload["overall_verdict"],
        "PASS"
    );
    assert!(sess.is_verification_valid_for_current_model());
    assert!(
        !sess
            .call_tool("cad_open", &json!({ "path": "draft_a.hcad" }))
            .is_error
    );
    assert!(!sess.is_verification_valid_for_current_model());
    assert!(
        sess.call_tool("cad_save", &json!({ "path": "sentinel.hcad" }))
            .is_error
    );

    // 6. Re-verify PASS -> direct PMI mutation drifts pmi_digest_sha256 -> STILL blocked fail-closed!
    assert_eq!(
        sess.call_tool("cad_verify_engineering", &json!({ "max_mass_kg": 1.7 }))
            .payload["overall_verdict"],
        "PASS"
    );
    sess.doc.pmi_datums.push(hainbuch_core::drawing::DatumTag {
        letter: "A".into(),
        x_mm: 0.0,
        y_mm: 0.0,
        target_face_id: Some(1),
        tnp_face_key: None,
        target_face_signature: None,
    });
    assert!(
        !sess.is_verification_valid_for_current_model(),
        "direct PMI mutation must invalidate verification via live pmi_digest_sha256"
    );
    assert!(
        sess.call_tool("cad_save", &json!({ "path": "sentinel.hcad" }))
            .is_error
    );
    assert_eq!(
        std::fs::read(&sentinel).expect("read sentinel"),
        b"SENTINEL_C19B2_SESSION"
    );

    let _ = std::fs::remove_dir_all(&ws);
}

#[test]
fn c19c_pkga_direct_edit_delete_face_atomic_rollback_and_undo_len_parity() {
    let dn110 =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/spannflansch_dn110.hcad");
    let mut sess = AgentSession::new_empty("C19C_DeleteFace");
    let open_res = sess.call_tool("cad_open", &json!({ "path": dn110.to_string_lossy() }));
    assert!(
        !open_res.is_error,
        "open dn110 failed: {}",
        open_res.payload
    );
    assert_eq!(sess.last_build.mass_props.num_faces, 25);

    let base_feat_count = sess.doc.features.len();
    let base_undo_len = sess.undo_len();
    let base_rev = sess.doc_revision;
    let base_brep = sess
        .last_build
        .solid
        .as_ref()
        .expect("dn110 solid")
        .brep_ascii()
        .expect("dn110 brep");

    // Unremovable single faces [1], [15], [16] and mixed [15,4], [4,15], [16,4], [4,16]
    // MUST fail closed atomically even if caller passes auto_rollback_on_error: false!
    for (ids, must_name) in [
        (vec![1u32], "1"),
        (vec![15], "15"),
        (vec![16], "16"),
        (vec![15, 4], "15"),
        (vec![4, 15], "15"),
        (vec![16, 4], "16"),
        (vec![4, 16], "16"),
    ] {
        let res = sess.call_tool(
            "cad_direct_edit",
            &json!({
                "action": "delete_face",
                "face_ids": ids,
                "auto_rollback_on_error": false
            }),
        );
        assert!(
            res.is_error,
            "delete_face({ids:?}) must fail closed, got: {}",
            res.payload
        );
        assert_eq!(res.payload["ok"], false);
        let err_str = res.payload["error"].as_str().unwrap_or("");
        assert!(
            err_str.contains(must_name),
            "delete_face({ids:?}) error must name un-deleted face {must_name}: {err_str}"
        );
        assert_eq!(res.payload["details"]["rolled_back"], true);
        assert_eq!(
            sess.doc.features.len(),
            base_feat_count,
            "failed delete_face({ids:?}) must commit 0 features"
        );
        assert_eq!(
            sess.undo_len(),
            base_undo_len,
            "failed delete_face({ids:?}) must push 0 undo snapshots"
        );
        assert_eq!(sess.doc_revision, base_rev);
        assert_eq!(sess.last_build.mass_props.num_faces, 25);
        assert_eq!(
            sess.last_build
                .solid
                .as_ref()
                .expect("solid intact")
                .brep_ascii()
                .expect("brep intact"),
            base_brep
        );
    }

    // Positive control: delete_face([4]) removes bore cleanly (25 -> 24 faces) with clean Undo/Redo
    let del4 = sess.call_tool(
        "cad_direct_edit",
        &json!({ "action": "delete_face", "face_ids": [4] }),
    );
    assert!(!del4.is_error, "delete_face([4]) failed: {}", del4.payload);
    assert_eq!(del4.payload["ok"], true);
    assert_eq!(del4.payload["faces_before"], 25);
    assert_eq!(del4.payload["faces_after"], 24);
    assert_eq!(sess.last_build.mass_props.num_faces, 24);
    assert_eq!(sess.undo_len(), base_undo_len + 1);

    let undo = sess.call_tool("cad_undo_redo", &json!({ "action": "undo" }));
    assert!(!undo.is_error);
    assert_eq!(sess.last_build.mass_props.num_faces, 25);
    assert_eq!(sess.undo_len(), base_undo_len);
    assert_eq!(
        sess.last_build
            .solid
            .as_ref()
            .expect("undone solid")
            .brep_ascii()
            .expect("undone brep"),
        base_brep
    );

    let redo = sess.call_tool("cad_undo_redo", &json!({ "action": "redo" }));
    assert!(!redo.is_error);
    assert_eq!(sess.last_build.mass_props.num_faces, 24);
    assert_eq!(sess.undo_len(), base_undo_len + 1);
}

#[test]
fn c19c_pkga_direct_edit_conical_move_face_exact_frustum_and_fail_closed() {
    let mut sess = AgentSession::new_empty("C19C_ConeMoveFace");
    // Build lofted truncated cone matching loft_circles(PlaneFrame::top(), [0, 30], [20, 10], true)
    let mut sk = hainbuch_sketch::Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(20.0, 0.0, false);
    let p2 = sk.add_point(10.0, 30.0, false);
    let p3 = sk.add_point(0.0, 30.0, false);
    sk.add_line(p0, p1, false);
    sk.add_line(p1, p2, false);
    sk.add_line(p2, p3, false);
    sk.add_line(p3, p0, false);
    let f_sk = sess.doc.push_feature(
        "ConeSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    sess.doc.push_feature(
        "ConeRevolve",
        FeatureKind::RevolveBoss {
            sketch_id: f_sk,
            angle_deg: 360.0,
        },
    );
    sess.rebuild();
    assert!(!sess.last_build.has_errors());
    assert_eq!(sess.last_build.mass_props.num_faces, 3);
    assert!(
        (sess.last_build.mass_props.volume_mm3 - 21_991.148_575_129).abs() < 1e-2,
        "base cone vol={}",
        sess.last_build.mass_props.volume_mm3
    );

    let top_fid = sess
        .last_build
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("cone top planar face")
        .id;

    // 1. Outward +3 mm -> 22842.520184251 mm³, R_top = 9.0, 3 faces, 0 cylinders, [9.6,32,0] outside
    let base_undo = sess.undo_len();
    let mv_plus = sess.call_tool(
        "cad_direct_edit",
        &json!({ "action": "move_face", "face_id": top_fid, "offset_mm": 3.0 }),
    );
    assert!(
        !mv_plus.is_error,
        "move_face +3 failed: {}",
        mv_plus.payload
    );
    assert_eq!(mv_plus.payload["faces_after"], 3);
    let vol_plus = mv_plus.payload["volume_mm3"].as_f64().unwrap_or(0.0);
    assert!(
        (vol_plus - 22_842.520_184_251).abs() < 1e-2,
        "expected 22842.520184251 mm³, got {vol_plus}"
    );
    assert_eq!(
        sess.last_build
            .mesh
            .faces
            .iter()
            .filter(|f| f.is_cylindrical)
            .count(),
        0,
        "zero stepped cylinders allowed on conical move_face +3"
    );
    let solid_p = sess.last_build.solid.as_ref().expect("moved +3 solid");
    let p_cls = solid_p.classify_points_in_solid(&[[9.6, 32.0, 0.0], [9.0, 32.0, 0.0]]);
    assert!(
        !p_cls[0],
        "[9.6, 32, 0] must be OUTSIDE tapered frustum (R_top=9.0)"
    );
    assert!(p_cls[1], "[9.0, 32, 0] must be INSIDE tapered frustum");
    assert!(
        !sess
            .call_tool("cad_undo_redo", &json!({ "action": "undo" }))
            .is_error
    );
    assert_eq!(sess.undo_len(), base_undo);

    // 2. Inward -3 mm -> 20951.281406790 mm³, R_top = 11.0, 3 faces, [10.5,28,0] outside
    let mv_minus = sess.call_tool(
        "cad_direct_edit",
        &json!({ "action": "move_face", "face_id": top_fid, "offset_mm": -3.0 }),
    );
    assert!(
        !mv_minus.is_error,
        "move_face -3 failed: {}",
        mv_minus.payload
    );
    assert_eq!(mv_minus.payload["faces_after"], 3);
    let vol_minus = mv_minus.payload["volume_mm3"].as_f64().unwrap_or(0.0);
    assert!(
        (vol_minus - 20_951.281_406_790).abs() < 1e-2,
        "expected 20951.281406790 mm³, got {vol_minus}"
    );
    let solid_m = sess.last_build.solid.as_ref().expect("moved -3 solid");
    let m_cls = solid_m.classify_points_in_solid(&[[10.5, 28.0, 0.0], [10.5, 26.0, 0.0]]);
    assert!(!m_cls[0], "[10.5, 28, 0] must be OUTSIDE trimmed frustum");
    assert!(m_cls[1], "[10.5, 26, 0] must be INSIDE trimmed frustum");
    assert!(
        !sess
            .call_tool("cad_undo_redo", &json!({ "action": "undo" }))
            .is_error
    );

    // 3. Apex-crossing +35 mm MUST fail closed atomically with 0 mutation & 0 undo push!
    let pre_feats = sess.doc.features.len();
    let pre_undo = sess.undo_len();
    let apex_res = sess.call_tool(
        "cad_direct_edit",
        &json!({
            "action": "move_face",
            "face_id": top_fid,
            "offset_mm": 35.0,
            "auto_rollback_on_error": false
        }),
    );
    assert!(
        apex_res.is_error,
        "apex-crossing move_face(+35) must fail closed"
    );
    assert_eq!(apex_res.payload["ok"], false);
    assert_eq!(apex_res.payload["details"]["rolled_back"], true);
    assert_eq!(sess.doc.features.len(), pre_feats);
    assert_eq!(sess.undo_len(), pre_undo);
    assert!((sess.last_build.mass_props.volume_mm3 - 21_991.148_575_129).abs() < 1e-2);
}

#[test]
fn c19c_pkgf_session_linked_step_drift_provenance_refresh_and_save_hygiene() {
    let ws = std::env::temp_dir().join(format!(
        "hainbuch_c19c_pkgf_sess_{}_{}",
        std::process::id(),
        SESSION_TEMP_COUNTER.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = std::fs::remove_dir_all(&ws);
    std::fs::create_dir_all(&ws).expect("create temp ws");

    let dn110_path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/spannflansch_dn110.hcad");
    let alu_doc = PartDocument::load_from_file(&dn110_path).expect("load dn110");
    let alu_out = alu_doc.rebuild(0.25);
    let alu_solid = alu_out.solid.as_ref().expect("dn110 solid");

    let linked_step = ws.join("linked.step");
    let exp_alu =
        export_step_with_semantic_material(&alu_doc, alu_solid, &linked_step).expect("export alu");
    let mut steel_doc = alu_doc.clone();
    steel_doc.material = MaterialKind::AlloySteel42CrMo4;
    let steel_step = ws.join("steel.step");
    let exp_steel = export_step_with_semantic_material(&steel_doc, alu_solid, &steel_step)
        .expect("export steel");

    let mut sess = AgentSession::new_empty("C19C_PkgF").with_workspace_root(Some(ws.clone()));
    let open_step = sess.call_tool("cad_open", &json!({ "path": "linked.step" }));
    assert!(
        !open_step.is_error,
        "open linked.step: {}",
        open_step.payload
    );
    assert_eq!(open_step.payload["source_drift_detected"], false);
    assert!(open_step.payload["linked_source_audit"].is_object());
    let save_hcad = sess.call_tool("cad_save", &json!({ "path": "linked.hcad" }));
    assert!(!save_hcad.is_error);

    // Swap linked.step on disk while session is ALREADY open!
    std::fs::copy(&steel_step, &linked_step).expect("swap with steel");

    // 1. Live cad_get_state & cad_measure MUST immediately report drift!
    let st = sess.call_tool("cad_get_state", &json!({}));
    assert!(!st.is_error);
    assert_eq!(st.payload["source_drift_detected"], true);
    assert_eq!(st.payload["material_status"], "unassigned_unknown");
    assert!(st.payload["verified_mass_kg"].is_null());
    assert_eq!(
        st.payload["detected_live_source_sha256"].as_str(),
        Some(exp_steel.step_sha256.as_str())
    );
    assert_eq!(st.payload["detected_live_material"], "AlloySteel42CrMo4");
    assert!(st.payload["source_drift_reason"].as_str().is_some());

    let meas = sess.call_tool("cad_measure", &json!({ "mode": "mesh_quality" }));
    assert!(!meas.is_error);
    assert_eq!(meas.payload["source_drift_detected"], true);
    assert_eq!(meas.payload["material_status"], "unassigned_unknown");
    assert!(meas.payload["verified_mass_kg"].is_null());

    // 2. FEM & Modal & Balancing MUST fail closed immediately on live drift!
    let fem_err = sess.call_tool(
        "cad_run_fem",
        &json!({ "mesher": "hex8", "grid_resolution": 4 }),
    );
    assert!(fem_err.is_error, "FEM must fail closed on linked drift");
    assert_eq!(fem_err.payload["details"]["source_drift_detected"], true);

    let modal_err = sess.call_tool(
        "cad_modal_analysis",
        &json!({ "num_modes": 2, "mesher": "hex8", "grid_resolution": 4 }),
    );
    assert!(modal_err.is_error, "Modal must fail closed on linked drift");
    assert_eq!(modal_err.payload["details"]["source_drift_detected"], true);

    let bal_err = sess.call_tool(
        "cad_measure",
        &json!({ "mode": "mass_inertia_balancing", "rpm": 6000.0 }),
    );
    assert!(
        bal_err.is_error,
        "Balancing must fail closed on linked drift"
    );
    assert_eq!(bal_err.payload["details"]["source_drift_detected"], true);

    // 3. cad_verify_engineering MUST return NOT_VERIFIED and expose all 5 linked-source fields!
    let ver = sess.call_tool(
        "cad_verify_engineering",
        &json!({ "max_mass_kg": 1.0, "verify_pmi_gdt": false, "build_evidence_graph": true }),
    );
    assert!(!ver.is_error);
    assert_eq!(ver.payload["overall_verdict"], "NOT_VERIFIED");
    assert_eq!(ver.payload["ok"], false);
    assert_eq!(ver.payload["source_drift_detected"], true);
    assert!(ver.payload["linked_source_audit"].is_object());
    assert_eq!(
        ver.payload["detected_live_source_sha256"].as_str(),
        Some(exp_steel.step_sha256.as_str())
    );
    assert_eq!(ver.payload["detected_live_material"], "AlloySteel42CrMo4");
    assert_eq!(ver.payload["evidence_graph"]["release_allowed"], false);

    // 4. Fresh session: cad_open linked.hcad -> cad_save reopened.hcad NEVER carries old Alu SHA or Verified!
    let mut sess2 = AgentSession::new_empty("C19C_Reopen").with_workspace_root(Some(ws.clone()));
    let open2 = sess2.call_tool("cad_open", &json!({ "path": "linked.hcad" }));
    assert!(!open2.is_error);
    assert_eq!(open2.payload["source_drift_detected"], true);
    assert_eq!(open2.payload["material_status"], "unassigned_unknown");
    let save2 = sess2.call_tool("cad_save", &json!({ "path": "reopened.hcad" }));
    assert!(!save2.is_error);
    let raw_reopened: Value =
        serde_json::from_str(&std::fs::read_to_string(ws.join("reopened.hcad")).expect("read"))
            .expect("json");
    assert_eq!(raw_reopened["material_status"], "unassigned_unknown");
    assert_eq!(
        raw_reopened["material_provenance"]["linked_source_sha256"].as_str(),
        Some(exp_steel.step_sha256.as_str())
    );
    assert_ne!(
        raw_reopened["material_provenance"]["linked_source_sha256"].as_str(),
        Some(exp_alu.step_sha256.as_str())
    );

    // 5. Explicit user-confirmed refresh via cad_set_parameter adopts Steel & bumps doc_revision!
    let rev_before = sess2.doc_revision;
    let ref_res = sess2.call_tool(
        "cad_set_parameter",
        &json!({ "confirm_linked_source_refresh": true }),
    );
    assert!(
        !ref_res.is_error,
        "confirm refresh failed: {}",
        ref_res.payload
    );
    assert_eq!(ref_res.payload["linked_source_refresh_confirmed"], true);
    assert_eq!(ref_res.payload["material"], "AlloySteel42CrMo4");
    assert_eq!(
        ref_res.payload["material_status"],
        "imported_step_semantic_verified"
    );
    assert_eq!(ref_res.payload["source_drift_detected"], false);
    assert!(sess2.doc_revision > rev_before);
    let ver_after = sess2.call_tool(
        "cad_verify_engineering",
        &json!({ "max_mass_kg": 1.0, "verify_pmi_gdt": false }),
    );
    assert_eq!(ver_after.payload["overall_verdict"], "FAIL");
    let steel_mass = ver_after.payload["verified_mass_kg"]
        .as_f64()
        .unwrap_or(0.0);
    assert!((steel_mass - 1.625_500_36).abs() < 1e-3, "got {steel_mass}");

    let _ = std::fs::remove_dir_all(&ws);
}

#[test]
fn cycle19c2_assembly_override_clear_state_drawing_and_fem_gmsh_provenance() {
    let ws = std::env::temp_dir().join(format!(
        "hainbuch_c19c2_session_unit_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&ws);
    std::fs::create_dir_all(&ws).expect("create temp ws");

    let mut sess = AgentSession::new_sample_flange().with_workspace_root(Some(ws.clone()));

    // 1. Export plain STEP without semantic material
    let plain_step = ws.join("plain_flange.step");
    sess.last_build
        .solid
        .as_ref()
        .expect("flange solid")
        .export_step(&plain_step)
        .expect("export plain step");

    // 2. Custom assembly referencing plain STEP without material -> fail-closed unverified
    let r_unv = sess.call_tool(
        "cad_assembly_run",
        &json!({
            "mode": "custom",
            "name": "SessionPlainStepAsm",
            "components": [
                { "name": "PlainFlange", "source": "step_path", "path": "plain_flange.step", "fixed": true }
            ]
        }),
    );
    assert!(
        !r_unv.is_error,
        "custom assembly build failed: {}",
        r_unv.payload
    );
    assert_eq!(r_unv.payload["all_materials_verified"], false);
    assert!(r_unv.payload["verified_total_mass_grams"].is_null());
    assert!(r_unv.payload["verified_mass_kg"].is_null());
    assert!(r_unv.payload["verified_center_of_gravity_mm"].is_null());
    assert_eq!(r_unv.payload["has_blocking_errors"], false);

    // 3. Explicit component_materials override via assign_component_material_explicit -> verified Alu
    let r_ov = sess.call_tool(
        "cad_assembly_run",
        &json!({
            "mode": "inspect",
            "component_materials": [{ "component_id": 1, "material": "6061" }],
            "export_bom_json_path": "verified_bom.json"
        }),
    );
    assert!(!r_ov.is_error, "override failed: {}", r_ov.payload);
    assert_eq!(r_ov.payload["all_materials_verified"], true);
    assert_eq!(
        r_ov.payload["leaves"][0]["verified_material"],
        "Aluminum6061"
    );
    assert!(ws.join("verified_bom.json").is_file());

    // 4. Clear explicit override -> returns to unverified fail-closed & cad_get_state reflects it
    let r_clr = sess.call_tool(
        "cad_assembly_run",
        &json!({
            "mode": "inspect",
            "component_materials": [{ "component_id": 1, "clear": true }]
        }),
    );
    assert!(!r_clr.is_error, "clear override failed: {}", r_clr.payload);
    assert_eq!(r_clr.payload["all_materials_verified"], false);
    assert!(r_clr.payload["verified_total_mass_grams"].is_null());

    let st = sess.call_tool("cad_get_state", &json!({}));
    assert!(!st.is_error);
    assert_eq!(st.payload["active_document_kind"], "assembly");
    assert_eq!(st.payload["all_materials_verified"], false);
    assert!(st.payload["verified_total_mass_grams"].is_null());
    assert_eq!(st.payload["assembly"]["all_materials_verified"], false);

    // 5. Hex8 FEM emits null gmsh_* fields; Gmsh Tet4 emits populated gmsh_* fields when available
    let hex_fem = sess.call_tool(
        "cad_run_fem",
        &json!({ "mesher": "hex8", "grid_resolution": 4 }),
    );
    assert!(!hex_fem.is_error, "hex8 fem failed: {}", hex_fem.payload);
    assert!(hex_fem.payload["gmsh_version"].is_null());
    assert!(hex_fem.payload["gmsh_resolved_path"].is_null());
    assert!(hex_fem.payload["gmsh_source"].is_null());

    let _ = std::fs::remove_dir_all(&ws);
}
