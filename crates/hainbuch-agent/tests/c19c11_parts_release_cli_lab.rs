//! Cycle 19C11 (`v19.25.16`-Kandidat) Phase 1B — End-to-End Customer Parts & Release CLI Lab.
//!
//! Exercises the REAL compiled `hainbuch-cli` binary (and `AgentSession` `cad_toolbox`) end-to-end
//! across ALL 6 Cycle 19C11 customer-reported fixes:
//! 1. **Bug #1 (CAM 5/5 Lorenc parts):** `haltewinkel_m8`, `anschlagscheibe_toplus_65_bg_m12`,
//!    `spannkopf_topg_65_se_d40`, `zugkolben_toplus_65_axzug`, and `spindelflansch_ap140_evo_serie`
//!    all exit `0`, `GEHT (PASS)`, `export_allowed == true`, and emit non-empty `fanuc` NC with `G98`.
//! 2. **Bug #2 (`Futterkörper` persistent `PartRebuild` disk cache across subprocesses):** Two
//!    separate `hainbuch-cli inspect` OS processes on `futterkoerper_toplus_mini_65_ap140_10000747.hcad`
//!    with an isolated `HAINBUCH_PART_CACHE_DIR` prove dramatic warm speedup (`< 3.0 s`) with exact
//!    volume, mass, and `M94x2` thread parity.
//! 3. **Bug #3 (`Spindelflansch` drawing auto-A3 & `1:2` scale):** Default CLI drawing without
//!    `--sheet` automatically picks `A3`, `scale_label == "1:2"` (never `"1:10"`), `hole_table_count == 46`,
//!    displays `Massstab 1:2` in `--human`, AND forced `--sheet A4` still avoids `1:10`.
//! 4. **Bug #4 (Sketch air-cut FAIL):** `ExtrudeCut` in thin air at `X=200 mm` fails closed in
//!    `hainbuch-cli verify` (`exit 1`, `GEHT NICHT (FAIL)`, `release_allowed == false`, exact
//!    zero-material diagnostic); positive control cutting into solid exits `0` (`GEHT (PASS)`).
//! 5. **Bug #5 (`DIN 912` real ISO thread):** `DIN 912 M10x30` created via `cad_toolbox` reports
//!    `1× M10 (echt)` (`authoritative_thread_count == 1`, `is_internal == false`, `pitch_mm == 1.5`)
//!    across `inspect`, `verify`, and `drawing` (never `Gewinde: keine`).
//! 6. **Bug #6 (Verify vs Drawing non-contradictory release status):** Eliminates misleading bare
//!    `Freigabe: erlaubt` on unapproved drafts; verifies consistent `DRAFT_UNAPPROVED`,
//!    `APPROVED_RELEASED`, and `INVALIDATED_STALE` alignment across `verify`, `drawing`, and SVG.

use hainbuch_agent::AgentSession;
use hainbuch_core::drawing::{DrawingApprovalChecklist, DrawingDocument, DrawingStateIdentity};
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use hainbuch_sketch::Sketch2D;
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Instant;

static WS_SEQ: AtomicU64 = AtomicU64::new(1);

struct TempWorkspace {
    dir: PathBuf,
}

impl TempWorkspace {
    fn new(tag: &str) -> Self {
        let id = WS_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_c19c11_cli_lab_{tag}_{}_{}",
            std::process::id(),
            id
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp workspace");
        Self { dir }
    }

    fn path(&self) -> &Path {
        &self.dir
    }

    fn copy_example(&self, example_name: &str, dest_name: &str) -> PathBuf {
        let src = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples")
            .join(example_name);
        let dst = self.dir.join(dest_name);
        std::fs::copy(&src, &dst)
            .unwrap_or_else(|e| panic!("copy example {} -> {}: {e}", src.display(), dst.display()));
        dst
    }
}

impl Drop for TempWorkspace {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn cli_bin() -> &'static str {
    env!("CARGO_BIN_EXE_hainbuch-cli")
}

fn run_cli(args: &[&str], cwd: &Path) -> Output {
    Command::new(cli_bin())
        .args(args)
        .current_dir(cwd)
        .env_remove("HAINBUCH_CLI_FORMAT")
        .output()
        .expect("spawn hainbuch-cli")
}

fn run_cli_with_env(args: &[&str], cwd: &Path, envs: &[(&str, Option<&str>)]) -> Output {
    let mut cmd = Command::new(cli_bin());
    cmd.args(args)
        .current_dir(cwd)
        .env_remove("HAINBUCH_CLI_FORMAT");
    for (k, v) in envs {
        match v {
            Some(val) => {
                cmd.env(k, val);
            }
            None => {
                cmd.env_remove(k);
            }
        }
    }
    cmd.output().expect("spawn hainbuch-cli with env")
}

fn stdout_str(out: &Output) -> String {
    String::from_utf8_lossy(&out.stdout).into_owned()
}

fn parse_stdout_json(out: &Output) -> Value {
    let txt = stdout_str(out);
    serde_json::from_str(&txt).unwrap_or_else(|e| {
        panic!(
            "failed to parse CLI JSON ({e}):\nstdout:\n{txt}\nstderr:\n{}",
            String::from_utf8_lossy(&out.stderr)
        )
    })
}

fn assert_concise_human_output(txt: &str, expected_verdict_prefix: &str, label: &str) {
    let lines: Vec<&str> = txt.lines().filter(|l| !l.trim().is_empty()).collect();
    assert!(
        !lines.is_empty() && lines.len() <= 14,
        "{label}: expected 1..=14 concise human lines, got {}:\n{txt}",
        lines.len()
    );
    let trimmed = txt.trim_start();
    assert!(
        !trimmed.starts_with('{') && !txt.contains('{') && !txt.contains('}'),
        "{label}: human output must contain ZERO JSON braces:\n{txt}"
    );
    assert!(
        lines[0].starts_with(expected_verdict_prefix),
        "{label}: line 1 must start with '{expected_verdict_prefix}', got:\n{txt}"
    );
}

fn make_box_with_sketch_cut(name: &str, cut_x: f64, cut_y: f64) -> PartDocument {
    let mut doc = PartDocument::empty(name);
    doc.assign_material_explicit(MaterialKind::AlloySteel42CrMo4);
    let mut sk_base = Sketch2D::new();
    sk_base.add_rectangle(0.0, 0.0, 50.0, 40.0, false);
    let sk_base_id = doc.push_feature(
        "GrundkoerperSkizze",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_base,
        },
    );
    doc.push_feature(
        "Grundkoerper",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_base_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_cut = Sketch2D::new();
    sk_cut.add_circle(cut_x, cut_y, 5.0, false);
    let sk_cut_id = doc.push_feature(
        "SchnittSkizze",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            plane_feature_id: None,
            sketch: sk_cut,
        },
    );
    doc.push_feature(
        "BohrungSchnitt",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_cut_id,
            depth_mm: 15.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );
    doc
}

#[test]
fn c19c11_bug1_cam_all_5_lorenc_parts_pass_fanuc_g98() {
    let ws = TempWorkspace::new("bug1_cam_5parts");
    let ws_str = ws.path().to_string_lossy().to_string();

    let parts = [
        ("haltewinkel_m8.hcad", "haltewinkel", true),
        (
            "anschlagscheibe_toplus_65_bg_m12.hcad",
            "anschlagscheibe",
            true,
        ),
        ("spannkopf_topg_65_se_d40.hcad", "spannkopf", true),
        ("zugkolben_toplus_65_axzug.hcad", "zugkolben", false),
        (
            "spindelflansch_ap140_evo_serie.hcad",
            "spindelflansch",
            true,
        ),
    ];

    for (example, stem, expect_g98_drilling) in parts {
        let local_hcad = format!("{stem}.hcad");
        let nc_json = format!("{stem}_fanuc.nc");
        let nc_human = format!("{stem}_fanuc_human.nc");
        ws.copy_example(example, &local_hcad);

        // JSON contract check
        let out_j = run_cli(
            &[
                "cam",
                &local_hcad,
                "--controller",
                "fanuc",
                "--out",
                &nc_json,
                "--json",
                "--workspace-root",
                &ws_str,
            ],
            ws.path(),
        );
        assert!(
            out_j.status.success(),
            "CAM --json failed for {example} (rc={:?}):\nstdout:\n{}\nstderr:\n{}",
            out_j.status.code(),
            stdout_str(&out_j),
            String::from_utf8_lossy(&out_j.stderr)
        );
        let j = parse_stdout_json(&out_j);
        assert_eq!(j["ok"], true, "{example}: {j}");
        assert_eq!(j["export_allowed"], true, "{example}: {j}");
        assert_eq!(
            j["safety_report"]["envelope_checks_passed"], true,
            "{example}: {j}"
        );
        assert_eq!(
            j["export_safety"]["status"], "SafeDraftExportable",
            "{example}: {j}"
        );
        let nc_path = ws.path().join(&nc_json);
        let nc_txt = std::fs::read_to_string(&nc_path)
            .unwrap_or_else(|e| panic!("read {}: {e}", nc_path.display()));
        assert!(
            !nc_txt.trim().is_empty() && nc_txt.len() > 200,
            "{example}: NC file too small ({} bytes)",
            nc_txt.len()
        );
        assert!(
            nc_txt.contains("G90 G17") && nc_txt.contains("M30"),
            "{example}: Fanuc NC must include G90 G17 header and M30 program end"
        );
        if expect_g98_drilling || nc_txt.contains("G83 ") {
            assert!(
                nc_txt.contains("G98"),
                "{example}: Fanuc NC drilling cycle must include G98 initial-plane retract"
            );
        }

        // Human summary check
        let out_h = run_cli(
            &[
                "cam",
                &local_hcad,
                "--controller",
                "fanuc",
                "--out",
                &nc_human,
                "--human",
                "--workspace-root",
                &ws_str,
            ],
            ws.path(),
        );
        assert!(
            out_h.status.success(),
            "CAM --human failed for {example}:\n{}",
            stdout_str(&out_h)
        );
        assert_concise_human_output(&stdout_str(&out_h), "GEHT (PASS)", example);
        assert!(ws.path().join(&nc_human).is_file());
    }
}

#[test]
fn c19c11_bug2_futterkoerper_persistent_part_cache_across_subprocesses() {
    let ws = TempWorkspace::new("bug2_part_cache");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example(
        "futterkoerper_toplus_mini_65_ap140_10000747.hcad",
        "futterkoerper.hcad",
    );

    let private_cache_dir = ws.path().join("isolated_part_cache");
    let cache_dir_str = private_cache_dir.to_string_lossy().to_string();
    let envs = [
        ("HAINBUCH_PART_CACHE_DIR", Some(cache_dir_str.as_str())),
        ("HAINBUCH_DISABLE_DISK_CACHE", None),
    ];
    let args = [
        "inspect",
        "futterkoerper.hcad",
        "--json",
        "--workspace-root",
        &ws_str,
    ];

    // 1. Cold subprocess: rebuilds all 33 OCCT features & writes persistent PartRebuild cache
    let t_cold = Instant::now();
    let out_cold = run_cli_with_env(&args, ws.path(), &envs);
    let cold_secs = t_cold.elapsed().as_secs_f64();
    assert!(
        out_cold.status.success(),
        "cold futterkoerper inspect failed:\n{}\n{}",
        stdout_str(&out_cold),
        String::from_utf8_lossy(&out_cold.stderr)
    );
    let j_cold = parse_stdout_json(&out_cold);
    assert_eq!(j_cold["ok"], true, "{j_cold}");
    let vol_cold = j_cold["mass_properties"]["volume_mm3"]
        .as_f64()
        .expect("cold volume_mm3");
    let mass_cold = j_cold["verified_mass_kg"]
        .as_f64()
        .expect("cold verified_mass_kg");
    assert!(
        vol_cold > 1_000_000.0 && mass_cold > 5.0,
        "unexpected futterkoerper volume={vol_cold}, mass={mass_cold}"
    );
    let has_m94 = j_cold["authoritative_threads"]
        .as_array()
        .is_some_and(|arr| {
            arr.iter().any(|t| {
                t.get("designation")
                    .and_then(Value::as_str)
                    .is_some_and(|d| d.contains("M94") && (d.contains("x2") || d.contains("×2")))
            })
        });
    assert!(
        has_m94,
        "futterkoerper cold inspect must report M94x2 thread: {}",
        j_cold["authoritative_threads"]
    );

    // Verify private disk cache directory holds the persisted triplet
    let cache_entries: Vec<String> = std::fs::read_dir(&private_cache_dir)
        .expect("read private part cache dir")
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .collect();
    assert!(
        cache_entries.iter().any(|n| n.ends_with(".pbrep"))
            && cache_entries.iter().any(|n| n.ends_with(".pmesh.gz"))
            && cache_entries.iter().any(|n| n.ends_with(".pmeta.json")),
        "expected .pbrep/.pmesh.gz/.pmeta.json in private cache dir, got {cache_entries:?}"
    );

    // 2. Warm separate OS subprocess: hits persistent disk cache dramatically faster (< 3.0 s)
    let t_warm = Instant::now();
    let out_warm = run_cli_with_env(&args, ws.path(), &envs);
    let warm_secs = t_warm.elapsed().as_secs_f64();
    assert!(
        out_warm.status.success(),
        "warm futterkoerper inspect failed:\n{}\n{}",
        stdout_str(&out_warm),
        String::from_utf8_lossy(&out_warm.stderr)
    );
    let j_warm = parse_stdout_json(&out_warm);
    assert_eq!(j_warm["ok"], true, "{j_warm}");
    assert!(
        warm_secs < 3.0,
        "warm CLI inspect on futterkoerper must complete in < 3.0 s (got warm={warm_secs:.3}s vs cold={cold_secs:.3}s)"
    );
    assert!(
        warm_secs * 3.0 < cold_secs,
        "warm CLI inspect ({warm_secs:.3}s) should be dramatically faster than cold ({cold_secs:.3}s)"
    );

    let vol_warm = j_warm["mass_properties"]["volume_mm3"]
        .as_f64()
        .expect("warm volume_mm3");
    let mass_warm = j_warm["verified_mass_kg"]
        .as_f64()
        .expect("warm verified_mass_kg");
    assert!(
        (vol_warm - vol_cold).abs() < 1e-6,
        "volume parity mismatch: cold={vol_cold} vs warm={vol_warm}"
    );
    assert!(
        (mass_warm - mass_cold).abs() < 1e-9,
        "mass parity mismatch: cold={mass_cold} vs warm={mass_warm}"
    );
    assert_eq!(
        j_warm["authoritative_threads"], j_cold["authoritative_threads"],
        "thread metadata must match identically across cold and warm CLI runs"
    );
}

#[test]
fn c19c11_bug3_spindelflansch_drawing_auto_a3_and_scale_1_2() {
    let ws = TempWorkspace::new("bug3_spindle_scale");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("spindelflansch_ap140_evo_serie.hcad", "spindelflansch.hcad");
    ws.copy_example("spannflansch_dn110.hcad", "dn110.hcad");

    // 1. Auto-sheet (NO `--sheet` flag) -> JSON: A3 + 1:2 + 46 holes, SVG has 1:2 and NO 1:10
    let out_auto_j = run_cli(
        &[
            "drawing",
            "spindelflansch.hcad",
            "spindle_auto.svg",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_auto_j.status.success(),
        "spindelflansch auto drawing --json failed:\n{}",
        stdout_str(&out_auto_j)
    );
    let j_auto = parse_stdout_json(&out_auto_j);
    assert_eq!(j_auto["ok"], true, "{j_auto}");
    assert_eq!(j_auto["sheet_size"], "A3", "{j_auto}");
    assert_eq!(j_auto["scale_label"], "1:2", "{j_auto}");
    assert_eq!(j_auto["hole_table_count"], 46, "{j_auto}");
    assert_eq!(
        j_auto["drawing_release_status"], "DRAFT_UNAPPROVED",
        "{j_auto}"
    );
    let svg_auto =
        std::fs::read_to_string(ws.path().join("spindle_auto.svg")).expect("read spindle_auto.svg");
    assert!(svg_auto.contains("1:2"), "SVG must display scale 1:2");
    assert!(
        !svg_auto.contains("1:10"),
        "SVG must NEVER regress to tiny 1:10 scale"
    );

    // 2. Auto-sheet (NO `--sheet` flag) -> `--human`: prints Blatt A3 | Massstab 1:2
    let out_auto_h = run_cli(
        &[
            "drawing",
            "spindelflansch.hcad",
            "spindle_auto_h.svg",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_auto_h.status.success(),
        "spindelflansch auto drawing --human failed:\n{}",
        stdout_str(&out_auto_h)
    );
    let txt_auto_h = stdout_str(&out_auto_h);
    assert_concise_human_output(&txt_auto_h, "GEHT (PASS)", "spindelflansch auto drawing");
    assert!(
        txt_auto_h.contains("Blatt A3") && txt_auto_h.contains("Massstab 1:2"),
        "drawing --human must display Blatt A3 and Massstab 1:2:\n{txt_auto_h}"
    );
    assert!(
        !txt_auto_h.contains("1:10"),
        "drawing --human must NEVER print 1:10:\n{txt_auto_h}"
    );

    // 3. Explicit `--sheet A4` is strictly honored AND still avoids 1:10 (renders 1:2 or >= 1:4)
    let out_a4 = run_cli(
        &[
            "drawing",
            "spindelflansch.hcad",
            "spindle_a4.svg",
            "--sheet",
            "A4",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_a4.status.success(),
        "spindelflansch forced A4 drawing failed:\n{}",
        stdout_str(&out_a4)
    );
    let j_a4 = parse_stdout_json(&out_a4);
    assert_eq!(j_a4["sheet_size"], "A4", "{j_a4}");
    assert_eq!(j_a4["hole_table_count"], 46, "{j_a4}");
    let a4_scale = j_a4["scale_label"]
        .as_str()
        .expect("scale_label on forced A4");
    assert!(
        matches!(a4_scale, "1:1" | "1:2" | "1:2.5" | "1:4"),
        "forced A4 Spindelflansch must render at >= 1:4 (never 1:10), got '{a4_scale}'"
    );
    let svg_a4 =
        std::fs::read_to_string(ws.path().join("spindle_a4.svg")).expect("read spindle_a4.svg");
    assert!(
        !svg_a4.contains("1:10"),
        "forced A4 Spindelflansch SVG must NEVER contain 1:10"
    );

    // 4. Small part control (`spannflansch_dn110.hcad`, Ø110 mm, 7 holes) stays A4 automatically
    let out_dn = run_cli(
        &[
            "drawing",
            "dn110.hcad",
            "dn110_auto.svg",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_dn.status.success());
    let j_dn = parse_stdout_json(&out_dn);
    assert_eq!(j_dn["sheet_size"], "A4", "{j_dn}");
}

#[test]
fn c19c11_bug4_sketch_air_cut_fails_closed_verify() {
    let ws = TempWorkspace::new("bug4_air_cut");
    let ws_str = ws.path().to_string_lossy().to_string();

    // 1. NEGATIVE: ExtrudeCut positioned in thin air at X=200 mm outside 50×40×20 box
    let doc_air = make_box_with_sketch_cut("AirCutBox", 200.0, 0.0);
    doc_air
        .save_to_file(&ws.path().join("air_cut.hcad"))
        .expect("save air_cut.hcad");

    let out_air_h = run_cli(
        &[
            "verify",
            "air_cut.hcad",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert_eq!(
        out_air_h.status.code(),
        Some(1),
        "air-cut verify --human must exit 1, got {:?}:\n{}",
        out_air_h.status.code(),
        stdout_str(&out_air_h)
    );
    let txt_air_h = stdout_str(&out_air_h);
    assert_concise_human_output(&txt_air_h, "GEHT NICHT (FAIL)", "air-cut verify");
    assert!(
        txt_air_h.contains("Freigabe: GESPERRT"),
        "air-cut verify --human must lock release:\n{txt_air_h}"
    );
    assert!(
        txt_air_h.contains("Schnitt verfehlt den Grundkoerper") && txt_air_h.contains("0,00 mm³"),
        "air-cut verify --human must show exact zero-material diagnostic:\n{txt_air_h}"
    );

    let out_air_j = run_cli(
        &[
            "verify",
            "air_cut.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert_eq!(out_air_j.status.code(), Some(1));
    let j_air = parse_stdout_json(&out_air_j);
    assert_eq!(j_air["ok"], false, "{j_air}");
    assert_eq!(j_air["overall_verdict"], "FAIL", "{j_air}");
    assert_eq!(j_air["release_allowed"], false, "{j_air}");
    assert_eq!(j_air["cad_check_passed"], false, "{j_air}");
    let has_zero_mat_diag = j_air["checks"].as_array().is_some_and(|checks| {
        checks.iter().any(|c| {
            matches!(
                c.get("status").and_then(Value::as_str),
                Some("FAIL" | "Fail")
            ) && c
                .get("detail")
                .and_then(Value::as_str)
                .is_some_and(|d| d.contains("0,00 mm³") && d.contains("Schnitt verfehlt"))
        })
    });
    assert!(
        has_zero_mat_diag,
        "air-cut verify --json must report zero-material cut check failure: {j_air}"
    );

    // 2. POSITIVE CONTROL: ExtrudeCut centered at (0, 0) inside the 50×40×20 box
    let doc_ok = make_box_with_sketch_cut("ValidCutBox", 0.0, 0.0);
    doc_ok
        .save_to_file(&ws.path().join("valid_cut.hcad"))
        .expect("save valid_cut.hcad");

    let out_ok_h = run_cli(
        &[
            "verify",
            "valid_cut.hcad",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_ok_h.status.success(),
        "positive cut control verify --human failed:\n{}",
        stdout_str(&out_ok_h)
    );
    assert_concise_human_output(&stdout_str(&out_ok_h), "GEHT (PASS)", "valid cut verify");

    let out_ok_j = run_cli(
        &[
            "verify",
            "valid_cut.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_ok_j.status.success());
    let j_ok = parse_stdout_json(&out_ok_j);
    assert_eq!(j_ok["ok"], true, "{j_ok}");
    assert_eq!(j_ok["overall_verdict"], "PASS", "{j_ok}");
    assert_eq!(j_ok["release_allowed"], true, "{j_ok}");
    assert_eq!(j_ok["cad_check_passed"], true, "{j_ok}");
}

#[test]
fn c19c11_bug5_din912_real_thread_inspect_verify_drawing() {
    let ws = TempWorkspace::new("bug5_din912_thread");
    let ws_str = ws.path().to_string_lossy().to_string();

    // 1. Create DIN 912 M10x30 via AgentSession `cad_toolbox` & save `.hcad`
    let mut sess =
        AgentSession::new_empty("C19C11_DIN912").with_workspace_root(Some(ws.path().to_path_buf()));
    let tb_res = sess.call_tool(
        "cad_toolbox",
        &json!({
            "action": "create_part",
            "family": "din912",
            "metric_size": 10,
            "length_mm": 30.0,
        }),
    );
    assert!(
        !tb_res.is_error && tb_res.payload["ok"] == true,
        "cad_toolbox DIN 912 M10x30 failed: {}",
        tb_res.payload
    );
    assert_eq!(
        tb_res.payload["authoritative_thread_count"], 1,
        "cad_toolbox payload must expose 1 authoritative thread: {}",
        tb_res.payload
    );
    let tb_th = &tb_res.payload["authoritative_threads"][0];
    assert_eq!(tb_th["designation"], "M10", "{tb_th}");
    assert_eq!(tb_th["is_internal"], false, "{tb_th}");
    assert!(
        (tb_th["pitch_mm"].as_f64().unwrap_or(0.0) - 1.5).abs() < 1e-6,
        "DIN 912 M10 pitch must be 1.5 mm: {tb_th}"
    );

    let save_res = sess.call_tool("cad_save", &json!({ "path": "din912_m10x30.hcad" }));
    assert!(
        !save_res.is_error,
        "cad_save DIN 912 failed: {}",
        save_res.payload
    );

    // 2. `hainbuch-cli inspect` (--json & --human)
    let out_insp_j = run_cli(
        &[
            "inspect",
            "din912_m10x30.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_insp_j.status.success());
    let j_insp = parse_stdout_json(&out_insp_j);
    assert_eq!(j_insp["authoritative_thread_count"], 1, "{j_insp}");
    assert_eq!(j_insp["authoritative_threads"][0]["designation"], "M10");
    assert_eq!(j_insp["authoritative_threads"][0]["is_internal"], false);
    assert!(
        (j_insp["authoritative_threads"][0]["pitch_mm"]
            .as_f64()
            .unwrap_or(0.0)
            - 1.5)
            .abs()
            < 1e-6
    );

    let out_insp_h = run_cli(
        &[
            "inspect",
            "din912_m10x30.hcad",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_insp_h.status.success());
    let txt_insp_h = stdout_str(&out_insp_h);
    assert_concise_human_output(&txt_insp_h, "GEHT (PASS)", "din912 inspect");
    assert!(
        txt_insp_h.contains("1× M10 (echt)"),
        "inspect --human must report '1× M10 (echt)':\n{txt_insp_h}"
    );
    assert!(
        !txt_insp_h.contains("Gewinde: keine"),
        "inspect --human must NEVER report 'Gewinde: keine':\n{txt_insp_h}"
    );

    // 3. `hainbuch-cli verify` (--json & --human)
    let out_ver_j = run_cli(
        &[
            "verify",
            "din912_m10x30.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_ver_j.status.success(),
        "din912 verify --json failed:\n{}",
        stdout_str(&out_ver_j)
    );
    let j_ver = parse_stdout_json(&out_ver_j);
    assert_eq!(j_ver["overall_verdict"], "PASS", "{j_ver}");
    assert_eq!(j_ver["authoritative_thread_count"], 1, "{j_ver}");
    assert_eq!(j_ver["authoritative_threads"][0]["designation"], "M10");
    assert_eq!(j_ver["authoritative_threads"][0]["is_internal"], false);
    assert!(
        (j_ver["authoritative_threads"][0]["pitch_mm"]
            .as_f64()
            .unwrap_or(0.0)
            - 1.5)
            .abs()
            < 1e-6
    );

    let out_ver_h = run_cli(
        &[
            "verify",
            "din912_m10x30.hcad",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_ver_h.status.success());
    let txt_ver_h = stdout_str(&out_ver_h);
    assert_concise_human_output(&txt_ver_h, "GEHT (PASS)", "din912 verify");
    assert!(
        txt_ver_h.contains("1× M10 (echt)"),
        "verify --human must report '1× M10 (echt)':\n{txt_ver_h}"
    );
    assert!(!txt_ver_h.contains("Gewinde: keine"));

    // 4. `hainbuch-cli drawing` (--json & --human)
    let out_drw_j = run_cli(
        &[
            "drawing",
            "din912_m10x30.hcad",
            "din912.svg",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_drw_j.status.success(),
        "din912 drawing --json failed:\n{}",
        stdout_str(&out_drw_j)
    );
    let j_drw = parse_stdout_json(&out_drw_j);
    assert_eq!(j_drw["authoritative_thread_count"], 1, "{j_drw}");
    assert_eq!(j_drw["detected_threads"][0]["designation"], "M10");
    assert_eq!(j_drw["detected_threads"][0]["is_internal"], false);
    assert!(
        (j_drw["detected_threads"][0]["pitch_mm"]
            .as_f64()
            .unwrap_or(0.0)
            - 1.5)
            .abs()
            < 1e-6
    );

    let out_drw_h = run_cli(
        &[
            "drawing",
            "din912_m10x30.hcad",
            "din912_h.svg",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_drw_h.status.success());
    let txt_drw_h = stdout_str(&out_drw_h);
    assert_concise_human_output(&txt_drw_h, "GEHT (PASS)", "din912 drawing");
    assert!(
        txt_drw_h.contains("1× M10 (echt)"),
        "drawing --human must report '1× M10 (echt)':\n{txt_drw_h}"
    );
    assert!(!txt_drw_h.contains("Gewinde: keine"));
    let svg_din = std::fs::read_to_string(ws.path().join("din912.svg")).expect("read din912.svg");
    assert!(svg_din.contains("M10"), "DIN 912 SVG must label M10 thread");
}

#[test]
fn c19c11_bug6_verify_vs_drawing_non_contradictory_release_status() {
    let ws = TempWorkspace::new("bug6_release_consistency");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("spindelflansch_ap140_evo_serie.hcad", "spindelflansch.hcad");

    // 1. Unapproved draft (`DRAFT_UNAPPROVED`): verify & drawing MUST align cleanly
    let out_ver_h = run_cli(
        &[
            "verify",
            "spindelflansch.hcad",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_ver_h.status.success(),
        "spindelflansch verify --human failed:\n{}",
        stdout_str(&out_ver_h)
    );
    let txt_ver_h = stdout_str(&out_ver_h);
    assert_concise_human_output(&txt_ver_h, "GEHT (PASS)", "spindelflansch verify");
    assert!(
        txt_ver_h.contains("CAD-Check: OK | Zeichnung: ENTWURF (Fertigungsfreigabe noch offen)"),
        "verify --human must distinguish CAD-Check OK from unapproved ENTWURF:\n{txt_ver_h}"
    );
    assert!(
        !txt_ver_h.contains("Freigabe: erlaubt"),
        "verify --human must NEVER print misleading bare 'Freigabe: erlaubt' on draft:\n{txt_ver_h}"
    );

    let out_ver_j = run_cli(
        &[
            "verify",
            "spindelflansch.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_ver_j.status.success());
    let j_ver = parse_stdout_json(&out_ver_j);
    assert_eq!(j_ver["release_allowed"], true, "{j_ver}");
    assert_eq!(j_ver["cad_check_passed"], true, "{j_ver}");
    assert_eq!(j_ver["drawing_approval_valid"], false, "{j_ver}");
    assert_eq!(
        j_ver["drawing_release_status"], "DRAFT_UNAPPROVED",
        "{j_ver}"
    );
    let note = j_ver["release_scope_note"]
        .as_str()
        .expect("release_scope_note");
    assert!(
        note.contains("CAD-Pruefung") && note.contains("ENTWURF"),
        "release_scope_note must clearly explain CAD-Pruefung vs ENTWURF: '{note}'"
    );

    let out_drw_h = run_cli(
        &[
            "drawing",
            "spindelflansch.hcad",
            "spindle_draft.svg",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_drw_h.status.success());
    let txt_drw_h = stdout_str(&out_drw_h);
    assert_concise_human_output(&txt_drw_h, "GEHT (PASS)", "spindelflansch drawing draft");
    assert!(
        txt_drw_h.contains("Freigabe   : ENTWURF (keine Fertigungsfreigabe — CAD-Export OK)"),
        "drawing --human must print explicit ENTWURF Freigabe line:\n{txt_drw_h}"
    );
    let svg_draft = std::fs::read_to_string(ws.path().join("spindle_draft.svg"))
        .expect("read spindle_draft.svg");
    assert!(
        svg_draft.contains("ENTWURF / UNVERIFIZIERT (KEINE FERTIGUNGSFREIGABE)"),
        "draft SVG watermark must match CLI ENTWURF status"
    );

    // 2. Formally approved `.hcproj` (`APPROVED_RELEASED`) + mutated stale `.hcproj` (`INVALIDATED_STALE`)
    let dn110_path = ws.copy_example("spannflansch_dn110.hcad", "dn110.hcad");
    let mut doc = PartDocument::load_from_file(&dn110_path).expect("load dn110");
    let build = doc.rebuild(0.35);
    let mut drw = DrawingDocument::for_part(&doc);
    let identity = DrawingStateIdentity::for_part(
        &doc,
        build.solid.as_ref(),
        &build.mesh,
        &build.mass_props,
        build.mass_grams,
        &drw,
    );
    drw.approve_for_manufacturing_with_identity(
        "M. Mueller",
        "2027-01-02",
        "Serienfreigabe 19C11",
        DrawingApprovalChecklist {
            dimensions_verified: true,
            tolerances_verified: true,
            material_verified: true,
        },
        &identity,
    )
    .expect("approve drawing for manufacturing");

    let approved_hcproj = ws.path().join("dn110_approved.hcproj");
    ProjectPackage::from_part(doc.clone(), Some(drw.clone()), None)
        .save_hcproj(&approved_hcproj)
        .expect("save approved.hcproj");

    // Verify approved `.hcproj`
    let out_app_ver_j = run_cli(
        &[
            "verify",
            "dn110_approved.hcproj",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_app_ver_j.status.success());
    let j_app_ver = parse_stdout_json(&out_app_ver_j);
    assert_eq!(j_app_ver["release_allowed"], true, "{j_app_ver}");
    assert_eq!(j_app_ver["cad_check_passed"], true, "{j_app_ver}");
    assert_eq!(j_app_ver["drawing_approval_valid"], true, "{j_app_ver}");
    assert_eq!(
        j_app_ver["drawing_release_status"], "APPROVED_RELEASED",
        "{j_app_ver}"
    );

    let out_app_ver_h = run_cli(
        &[
            "verify",
            "dn110_approved.hcproj",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_app_ver_h.status.success());
    let txt_app_ver_h = stdout_str(&out_app_ver_h);
    assert_concise_human_output(&txt_app_ver_h, "GEHT (PASS)", "approved verify");
    assert!(
        txt_app_ver_h.contains("CAD-Check: OK | Zeichnung: FREIGEGEBEN"),
        "approved verify --human must report FREIGEGEBEN:\n{txt_app_ver_h}"
    );

    let out_app_drw_h = run_cli(
        &[
            "drawing",
            "dn110_approved.hcproj",
            "dn110_approved.svg",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_app_drw_h.status.success());
    let txt_app_drw_h = stdout_str(&out_app_drw_h);
    assert_concise_human_output(&txt_app_drw_h, "GEHT (PASS)", "approved drawing");
    assert!(
        txt_app_drw_h.contains("Freigabe   : FREIGEGEBEN (Fertigungszeichnung gueltig)"),
        "approved drawing --human must report FREIGEGEBEN:\n{txt_app_drw_h}"
    );

    // Mutate part material without re-approving -> `INVALIDATED_STALE` across verify & drawing!
    doc.assign_material_explicit(MaterialKind::Aluminum6061);
    let stale_hcproj = ws.path().join("dn110_stale.hcproj");
    ProjectPackage::from_part(doc, Some(drw), None)
        .save_hcproj(&stale_hcproj)
        .expect("save stale.hcproj");

    let out_stale_ver_j = run_cli(
        &[
            "verify",
            "dn110_stale.hcproj",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_stale_ver_j.status.success());
    let j_stale_ver = parse_stdout_json(&out_stale_ver_j);
    assert_eq!(j_stale_ver["release_allowed"], true, "{j_stale_ver}");
    assert_eq!(
        j_stale_ver["drawing_approval_valid"], false,
        "{j_stale_ver}"
    );
    assert_eq!(
        j_stale_ver["drawing_release_status"], "INVALIDATED_STALE",
        "{j_stale_ver}"
    );

    let out_stale_drw_h = run_cli(
        &[
            "drawing",
            "dn110_stale.hcproj",
            "dn110_stale.svg",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_stale_drw_h.status.success());
    let txt_stale_drw_h = stdout_str(&out_stale_drw_h);
    assert_concise_human_output(&txt_stale_drw_h, "GEHT (PASS)", "stale drawing");
    assert!(
        txt_stale_drw_h.contains(
            "Freigabe   : ENTWURF — Freigabe nach Aenderung ungueltig (Neufreigabe noetig)"
        ),
        "stale drawing --human must report invalidated approval:\n{txt_stale_drw_h}"
    );
}
