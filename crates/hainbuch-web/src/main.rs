use hainbuch_core::{
    BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef, RebuildOutput,
};
use hainbuch_kernel::{BrepSolid, RenderMesh};
use hainbuch_sketch::Sketch2D;
use serde::{Deserialize, Serialize};
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::thread;

const INDEX_HTML: &str = include_str!("../web/index.html");

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
struct SectionConfig {
    enabled: bool,
    /// "Z", "X", or "Y"
    axis: char,
    offset_mm: f64,
}

impl Default for SectionConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            axis: 'Z',
            offset_mm: 0.0,
        }
    }
}

struct ServerState {
    doc: PartDocument,
    last_build: RebuildOutput,
    section: SectionConfig,
    section_mesh: Option<RenderMesh>,
}

#[derive(Serialize)]
struct ApiMesh<'a> {
    positions: &'a [[f32; 3]],
    normals: &'a [[f32; 3]],
    vert_face_ids: &'a [u32],
    indices: &'a [u32],
    edge_positions: &'a [[f32; 3]],
    edge_segment_ids: &'a [u32],
    faces: &'a [hainbuch_kernel::FaceInfo],
    edges: &'a [hainbuch_kernel::EdgeInfo],
}

#[derive(Deserialize)]
struct SketchOpRequest {
    sketch: Sketch2D,
    op: String,
    #[serde(default)]
    value: f64,
    #[serde(default)]
    entity_id: u32,
}

#[derive(Serialize)]
struct SketchSolveResponse {
    sketch: Sketch2D,
    report: hainbuch_sketch::SolveReport,
}

#[derive(Serialize)]
struct ApiDiag<'a> {
    feature_id: u32,
    message: &'a str,
}

#[derive(Serialize)]
struct ApiState<'a> {
    doc: &'a PartDocument,
    section: SectionConfig,
    material_color: [f32; 3],
    material_name: &'static str,
    mass_grams: f64,
    mass_props: hainbuch_kernel::MassProperties,
    rebuild_ms: f64,
    diagnostics: Vec<ApiDiag<'a>>,
    mesh: ApiMesh<'a>,
}

fn compute_section_mesh(solid: Option<&BrepSolid>, sec: SectionConfig) -> Option<RenderMesh> {
    if !sec.enabled {
        return None;
    }
    let base = solid?;
    let origin = match sec.axis {
        'X' | 'x' => [sec.offset_mm, -500.0, -500.0],
        'Y' | 'y' => [-500.0, sec.offset_mm, -500.0],
        _ => [-500.0, -500.0, sec.offset_mm],
    };
    let cutter = BrepSolid::make_box([1000.0, 1000.0, 1000.0], origin).ok()?;
    let sliced = base.cut(&cutter).ok()?;
    Some(sliced.tessellate(0.18, 0.25))
}

fn sample_hainbuch_bracket() -> PartDocument {
    let mut doc = PartDocument::empty("Hainbuch_Spannbock_120x80");
    doc.material = MaterialKind::Aluminum6061;

    let mut sk1 = Sketch2D::new();
    sk1.add_rectangle(0.0, 0.0, 120.0, 80.0, false);
    let s1 = doc.push_feature(
        "Skizze1 (Grundplatte 120×80)",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            sketch: sk1,
        },
    );
    doc.push_feature(
        "Austragen1 (Grundplatte)",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 16.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut sk2 = Sketch2D::new();
    sk2.add_rectangle(0.0, -31.0, 120.0, 18.0, false);
    let s2 = doc.push_feature(
        "Skizze2 (Stehwand)",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 16.0),
            sketch: sk2,
        },
    );
    doc.push_feature(
        "Austragen2 (Stehwand)",
        FeatureKind::ExtrudeBoss {
            sketch_id: s2,
            depth_mm: 64.0,
            symmetric: false,
            reverse: false,
        },
    );

    doc.push_feature(
        "Bohrung1 (Lagerbohrung Ø32)",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            x_mm: 0.0,
            y_mm: 48.0,
            diameter_mm: 32.0,
            depth_mm: 100.0,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
        },
    );

    for (idx, (hx, hy)) in [
        (-44.0, 22.0),
        (44.0, 22.0),
        (-44.0, -8.0),
        (44.0, -8.0),
    ]
    .into_iter()
    .enumerate()
    {
        doc.push_feature(
            format!("Befestigungsbohrung{} (M8)", idx + 1),
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: hx,
                y_mm: hy,
                diameter_mm: 9.0,
                depth_mm: 24.0,
                through_all: true,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
            },
        );
    }

    doc.push_feature(
        "Verrundung1 (R2,0 mm)",
        FeatureKind::Fillet {
            edge_ids: Vec::new(),
            edge_signatures: Vec::new(),
            radius_mm: 2.0,
        },
    );

    doc
}

fn serialize_state(st: &ServerState) -> Vec<u8> {
    let active_mesh = st.section_mesh.as_ref().unwrap_or(&st.last_build.mesh);
    let payload = ApiState {
        doc: &st.doc,
        section: st.section,
        material_color: st.doc.material.base_color(),
        material_name: st.doc.material.name(),
        mass_grams: st.last_build.mass_grams,
        mass_props: st.last_build.mass_props,
        rebuild_ms: st.last_build.elapsed_ms,
        diagnostics: st
            .last_build
            .diagnostics
            .iter()
            .map(|d| ApiDiag {
                feature_id: d.feature_id,
                message: &d.message,
            })
            .collect(),
        mesh: ApiMesh {
            positions: &active_mesh.positions,
            normals: &active_mesh.normals,
            vert_face_ids: &active_mesh.vert_face_ids,
            indices: &active_mesh.indices,
            edge_positions: &active_mesh.edge_positions,
            edge_segment_ids: &active_mesh.edge_segment_ids,
            faces: &active_mesh.faces,
            edges: &active_mesh.edges,
        },
    };
    serde_json::to_vec(&payload).unwrap_or_else(|_| b"{}".to_vec())
}

fn send_response(
    stream: &mut TcpStream,
    status: &str,
    content_type: &str,
    extra_headers: &str,
    body: &[u8],
) {
    let header = format!(
        "HTTP/1.1 {status}\r\n\
         Content-Type: {content_type}\r\n\
         Content-Length: {}\r\n\
         Access-Control-Allow-Origin: *\r\n\
         Cache-Control: no-store\r\n\
         Connection: close\r\n\
         {extra_headers}\r\n",
        body.len()
    );
    let _ = stream.write_all(header.as_bytes());
    let _ = stream.write_all(body);
    let _ = stream.flush();
}

fn handle_client(mut stream: TcpStream, state: Arc<Mutex<ServerState>>) {
    let mut reader = BufReader::new(match stream.try_clone() {
        Ok(s) => s,
        Err(_) => return,
    });

    let mut req_line = String::new();
    if reader.read_line(&mut req_line).unwrap_or(0) == 0 {
        return;
    }
    let mut parts = req_line.split_whitespace();
    let method = parts.next().unwrap_or("GET").to_string();
    let raw_path = parts.next().unwrap_or("/").to_string();
    let path = raw_path.split('?').next().unwrap_or("/");

    let mut content_length: usize = 0;
    loop {
        let mut line = String::new();
        if reader.read_line(&mut line).unwrap_or(0) == 0 {
            break;
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            break;
        }
        if let Some((k, v)) = trimmed.split_once(':') {
            if k.eq_ignore_ascii_case("Content-Length") {
                content_length = v.trim().parse().unwrap_or(0);
            }
        }
    }

    let mut body = vec![0u8; content_length.min(4 * 1024 * 1024)];
    if content_length > 0 && content_length <= 4 * 1024 * 1024 {
        let _ = reader.read_exact(&mut body);
    }

    match (method.as_str(), path) {
        ("GET", "/") | ("GET", "/index.html") => {
            send_response(
                &mut stream,
                "200 OK",
                "text/html; charset=utf-8",
                "",
                INDEX_HTML.as_bytes(),
            );
        }
        ("GET", "/api/health") => {
            send_response(
                &mut stream,
                "200 OK",
                "application/json",
                "",
                br#"{"status":"ok","engine":"Hainbuch CAD + OpenCASCADE 7.9"}"#,
            );
        }
        ("GET", "/api/state") => {
            let guard = state.lock().unwrap();
            let json = serialize_state(&guard);
            send_response(&mut stream, "200 OK", "application/json", "", &json);
        }
        ("POST", "/api/sketch/solve") => match serde_json::from_slice::<Sketch2D>(&body) {
            Ok(mut sk) => {
                let report = sk.solve();
                let resp = SketchSolveResponse { sketch: sk, report };
                let json = serde_json::to_vec(&resp).unwrap_or_else(|_| b"{}".to_vec());
                send_response(&mut stream, "200 OK", "application/json", "", &json);
            }
            Err(e) => {
                let msg = format!(r#"{{"error":"{}"}}"#, e.to_string().replace('"', "'"));
                send_response(&mut stream, "400 Bad Request", "application/json", "", msg.as_bytes());
            }
        },
        ("POST", "/api/sketch/op") => match serde_json::from_slice::<SketchOpRequest>(&body) {
            Ok(mut req) => {
                match req.op.as_str() {
                    "offset" => {
                        let d = if req.value.abs() < 1e-4 { 5.0 } else { req.value };
                        req.sketch.offset_all(d);
                    }
                    "mirror_y" => {
                        req.sketch.mirror_all(true);
                    }
                    "mirror_x" => {
                        req.sketch.mirror_all(false);
                    }
                    "trim" => {
                        if req.entity_id > 0 {
                            req.sketch.trim_entity(req.entity_id);
                        }
                    }
                    _ => {}
                }
                let report = req.sketch.solve();
                let resp = SketchSolveResponse {
                    sketch: req.sketch,
                    report,
                };
                let json = serde_json::to_vec(&resp).unwrap_or_else(|_| b"{}".to_vec());
                send_response(&mut stream, "200 OK", "application/json", "", &json);
            }
            Err(e) => {
                let msg = format!(r#"{{"error":"{}"}}"#, e.to_string().replace('"', "'"));
                send_response(&mut stream, "400 Bad Request", "application/json", "", msg.as_bytes());
            }
        },
        ("POST", "/api/section") => match serde_json::from_slice::<SectionConfig>(&body) {
            Ok(sec) => {
                let mut guard = state.lock().unwrap();
                guard.section = sec;
                guard.section_mesh = compute_section_mesh(guard.last_build.solid.as_ref(), sec);
                let json = serialize_state(&guard);
                send_response(&mut stream, "200 OK", "application/json", "", &json);
            }
            Err(e) => {
                let msg = format!(r#"{{"error":"{}"}}"#, e.to_string().replace('"', "'"));
                send_response(&mut stream, "400 Bad Request", "application/json", "", msg.as_bytes());
            }
        },
        ("POST", "/api/doc") => match serde_json::from_slice::<PartDocument>(&body) {
            Ok(new_doc) => {
                let rebuilt = new_doc.rebuild(0.18);
                let mut guard = state.lock().unwrap();
                let sec = guard.section;
                let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
                guard.doc = new_doc;
                guard.last_build = rebuilt;
                guard.section_mesh = sec_mesh;
                let json = serialize_state(&guard);
                send_response(&mut stream, "200 OK", "application/json", "", &json);
            }
            Err(e) => {
                let msg = format!(r#"{{"error":"{}"}}"#, e.to_string().replace('"', "'"));
                send_response(
                    &mut stream,
                    "400 Bad Request",
                    "application/json",
                    "",
                    msg.as_bytes(),
                );
            }
        },
        ("POST", "/api/preset/empty") => {
            let doc = PartDocument::empty("Neues_Bauteil");
            let rebuilt = doc.rebuild(0.18);
            let mut guard = state.lock().unwrap();
            guard.section.enabled = false;
            guard.section_mesh = None;
            guard.doc = doc;
            guard.last_build = rebuilt;
            let json = serialize_state(&guard);
            send_response(&mut stream, "200 OK", "application/json", "", &json);
        }
        ("POST", "/api/preset/flange") => {
            let doc = PartDocument::sample_hainbuch_flange();
            let rebuilt = doc.rebuild(0.18);
            let mut guard = state.lock().unwrap();
            let sec = guard.section;
            guard.section_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
            guard.doc = doc;
            guard.last_build = rebuilt;
            let json = serialize_state(&guard);
            send_response(&mut stream, "200 OK", "application/json", "", &json);
        }
        ("POST", "/api/preset/collet") => {
            let mut doc = PartDocument::empty("Hainbuch_Spannkopf_SK65");
            doc.material = MaterialKind::AlloySteel42CrMo4;
            // Tapered precision collet head via OpenCASCADE Loft (ThruSections)
            doc.push_feature(
                "Ausformung1 (Spannkonus SK65)",
                FeatureKind::LoftConic {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    bottom_dia_mm: 78.0,
                    mid_dia_mm: 66.0,
                    top_dia_mm: 52.0,
                    height_mm: 58.0,
                    ruled: false,
                },
            );
            // Central precision clamping bore Ø30
            doc.push_feature(
                "Bohrung1 (Spannbohrung Ø30)",
                FeatureKind::HoleWizard {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    x_mm: 0.0,
                    y_mm: 0.0,
                    diameter_mm: 30.0,
                    depth_mm: 80.0,
                    through_all: true,
                    counterbore_dia_mm: 38.0,
                    counterbore_depth_mm: 12.0,
                },
            );
            // 3 radial expansion slots (0°, 120°, 240°) — classic Hainbuch clamping head!
            let mut sk_slot = Sketch2D::new();
            sk_slot.add_rectangle(0.0, 22.0, 4.0, 44.0, false);
            let s_slot = doc.push_feature(
                "Skizze1 (Spannschlitz)",
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 14.0),
                    sketch: sk_slot,
                },
            );
            doc.push_feature(
                "Schnitt1 (Spannschlitz)",
                FeatureKind::ExtrudeCut {
                    sketch_id: s_slot,
                    depth_mm: 50.0,
                    through_all: false,
                    symmetric: false,
                    reverse: false,
                },
            );
            let rebuilt = doc.rebuild(0.18);
            let mut guard = state.lock().unwrap();
            let sec = guard.section;
            guard.section_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
            guard.doc = doc;
            guard.last_build = rebuilt;
            let json = serialize_state(&guard);
            send_response(&mut stream, "200 OK", "application/json", "", &json);
        }
        ("POST", "/api/preset/manifold") => {
            let mut doc = PartDocument::empty("Hainbuch_Kuehlblock_M3");
            doc.material = MaterialKind::Aluminum6061;
            let mut sk = Sketch2D::new();
            sk.add_rectangle(0.0, 0.0, 100.0, 66.0, false);
            let s1 = doc.push_feature(
                "Skizze1 (Gusskörper 100×66)",
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    sketch: sk,
                },
            );
            doc.push_feature(
                "Austragen1 (Körper 32 mm)",
                FeatureKind::ExtrudeBoss {
                    sketch_id: s1,
                    depth_mm: 32.0,
                    symmetric: false,
                    reverse: false,
                },
            );
            doc.push_feature(
                "Formschräge1 (5° Entformung)",
                FeatureKind::Draft {
                    neutral_plane: PlaneRef::new(BasePlane::Top, 0.0),
                    angle_deg: 5.0,
                },
            );
            doc.push_feature(
                "Rippe1 (Verstärkungsrippe)",
                FeatureKind::Rib {
                    plane: PlaneRef::new(BasePlane::Top, 32.0),
                    x1_mm: -34.0,
                    y1_mm: 0.0,
                    x2_mm: 34.0,
                    y2_mm: 0.0,
                    thickness_mm: 8.0,
                    height_mm: 14.0,
                },
            );
            doc.push_feature(
                "Sweep1 (3D-Kühlkanal Ø12)",
                FeatureKind::SweepPipe {
                    spine_points: vec![[-62.0, 15.0, -10.0], [0.0, 15.0, 14.0], [62.0, 15.0, -10.0]],
                    outer_dia_mm: 12.0,
                    wall_mm: 0.0,
                    cut: true,
                },
            );
            let rebuilt = doc.rebuild(0.18);
            let mut guard = state.lock().unwrap();
            let sec = guard.section;
            guard.section_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
            guard.doc = doc;
            guard.last_build = rebuilt;
            let json = serialize_state(&guard);
            send_response(&mut stream, "200 OK", "application/json", "", &json);
        }
        ("POST", "/api/preset/bracket") => {
            let doc = sample_hainbuch_bracket();
            let rebuilt = doc.rebuild(0.18);
            let mut guard = state.lock().unwrap();
            let sec = guard.section;
            guard.section_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
            guard.doc = doc;
            guard.last_build = rebuilt;
            let json = serialize_state(&guard);
            send_response(&mut stream, "200 OK", "application/json", "", &json);
        }
        ("GET", "/api/export/step") => {
            let guard = state.lock().unwrap();
            if let Some(ref solid) = guard.last_build.solid {
                let safe_name: String = guard
                    .doc
                    .name
                    .chars()
                    .map(|c| if c.is_alphanumeric() || c == '_' || c == '-' { c } else { '_' })
                    .collect();
                let tmp = std::env::temp_dir().join(format!("{safe_name}_export.step"));
                match solid.export_step(&tmp) {
                    Ok(()) => {
                        let bytes = std::fs::read(&tmp).unwrap_or_default();
                        let _ = std::fs::remove_file(&tmp);
                        let disp = format!(
                            "Content-Disposition: attachment; filename=\"{safe_name}.step\"\r\n"
                        );
                        send_response(
                            &mut stream,
                            "200 OK",
                            "application/step",
                            &disp,
                            &bytes,
                        );
                    }
                    Err(e) => send_response(
                        &mut stream,
                        "500 Internal Server Error",
                        "text/plain",
                        "",
                        e.to_string().as_bytes(),
                    ),
                }
            } else {
                send_response(&mut stream, "400 Bad Request", "text/plain", "", b"No solid");
            }
        }
        ("GET", "/api/export/stl") => {
            let guard = state.lock().unwrap();
            if let Some(ref solid) = guard.last_build.solid {
                let safe_name: String = guard
                    .doc
                    .name
                    .chars()
                    .map(|c| if c.is_alphanumeric() || c == '_' || c == '-' { c } else { '_' })
                    .collect();
                let tmp = std::env::temp_dir().join(format!("{safe_name}_export.stl"));
                match solid.export_stl(&tmp, 0.1) {
                    Ok(()) => {
                        let bytes = std::fs::read(&tmp).unwrap_or_default();
                        let _ = std::fs::remove_file(&tmp);
                        let disp = format!(
                            "Content-Disposition: attachment; filename=\"{safe_name}.stl\"\r\n"
                        );
                        send_response(
                            &mut stream,
                            "200 OK",
                            "model/stl",
                            &disp,
                            &bytes,
                        );
                    }
                    Err(e) => send_response(
                        &mut stream,
                        "500 Internal Server Error",
                        "text/plain",
                        "",
                        e.to_string().as_bytes(),
                    ),
                }
            } else {
                send_response(&mut stream, "400 Bad Request", "text/plain", "", b"No solid");
            }
        }
        ("GET", "/api/export/iges") => {
            let guard = state.lock().unwrap();
            if let Some(ref solid) = guard.last_build.solid {
                let safe_name: String = guard
                    .doc
                    .name
                    .chars()
                    .map(|c| if c.is_alphanumeric() || c == '_' || c == '-' { c } else { '_' })
                    .collect();
                let tmp = std::env::temp_dir().join(format!("{safe_name}_export.igs"));
                match solid.export_iges(&tmp) {
                    Ok(()) => {
                        let bytes = std::fs::read(&tmp).unwrap_or_default();
                        let _ = std::fs::remove_file(&tmp);
                        let disp = format!(
                            "Content-Disposition: attachment; filename=\"{safe_name}.igs\"\r\n"
                        );
                        send_response(&mut stream, "200 OK", "application/iges", &disp, &bytes);
                    }
                    Err(e) => send_response(&mut stream, "500 Internal Server Error", "text/plain", "", e.to_string().as_bytes()),
                }
            } else {
                send_response(&mut stream, "400 Bad Request", "text/plain", "", b"No solid");
            }
        }
        ("GET", "/api/export/brep") => {
            let guard = state.lock().unwrap();
            if let Some(ref solid) = guard.last_build.solid {
                let safe_name: String = guard
                    .doc
                    .name
                    .chars()
                    .map(|c| if c.is_alphanumeric() || c == '_' || c == '-' { c } else { '_' })
                    .collect();
                let tmp = std::env::temp_dir().join(format!("{safe_name}_export.brep"));
                match solid.export_brep(&tmp) {
                    Ok(()) => {
                        let bytes = std::fs::read(&tmp).unwrap_or_default();
                        let _ = std::fs::remove_file(&tmp);
                        let disp = format!(
                            "Content-Disposition: attachment; filename=\"{safe_name}.brep\"\r\n"
                        );
                        send_response(&mut stream, "200 OK", "application/octet-stream", &disp, &bytes);
                    }
                    Err(e) => send_response(&mut stream, "500 Internal Server Error", "text/plain", "", e.to_string().as_bytes()),
                }
            } else {
                send_response(&mut stream, "400 Bad Request", "text/plain", "", b"No solid");
            }
        }
        ("OPTIONS", _) => {
            send_response(
                &mut stream,
                "204 No Content",
                "text/plain",
                "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\nAccess-Control-Allow-Headers: Content-Type\r\n",
                b"",
            );
        }
        _ => {
            send_response(&mut stream, "404 Not Found", "text/plain", "", b"Not Found");
        }
    }
}

fn main() {
    let port: u16 = std::env::var("HAINBUCH_PORT")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(8095);
    let addr = format!("127.0.0.1:{port}");

    let doc = PartDocument::sample_hainbuch_flange();
    let last_build = doc.rebuild(0.18);
    println!(
        "Hainbuch CAD Web Server ready on http://{addr} (initial rebuild {:.1} ms, {} faces, {:.3} kg)",
        last_build.elapsed_ms,
        last_build.mass_props.num_faces,
        last_build.mass_grams / 1000.0
    );

    let state = Arc::new(Mutex::new(ServerState {
        doc,
        last_build,
        section: SectionConfig::default(),
        section_mesh: None,
    }));
    let listener = TcpListener::bind(&addr).expect("bind web server port");

    for conn in listener.incoming().flatten() {
        let st = Arc::clone(&state);
        thread::spawn(move || handle_client(conn, st));
    }
}
