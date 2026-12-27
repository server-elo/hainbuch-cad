//! Core Drawing Identity, Associativity, Atomic Export & Signoff Hardening Lab (Cycle 12).
//!
//! Verifies end-to-end on disposable copies of `PartDocument::sample_hainbuch_flange()`
//! (`DN110 R1.0`, `Flansch_H = 18 mm` -> total height `46 mm`, edited to `20 mm` -> `48 mm`;
//! never touching `examples/spannflansch_dn110.hcad`):
//! 1. Composite `DrawingStateIdentity` & `evaluate_drawing_freshness` drift detection.
//! 2. Independent parsing of actual written SVG, PDF (real text operators), and DXF (`TEXT` entities)
//!    verifying updated associative `48 mm` dimensions (no stale `46`), title, revision, units/scale,
//!    PMI/GD&T, and model identity metadata.
//! 3. Fail-closed `CurrentOnly` export (zero disk touch when stale; sentinel target byte-identical)
//!    vs. conscious `ExplicitStaleDraft` export with unmistakable watermark/banner in SVG, PDF, DXF.
//! 4. Platform-safe atomic write error handling (directory target, missing parent, read-only dir,
//!    symlink rejection, zero stray `.tmp` files, existing destination never corrupted).
//! 5. Manufacturing signoff invalidation on geometry (`Flansch_H: 18 -> 20 mm`), title, revision,
//!    part number, and drawing/3D PMI edits.
//! 6. Fail-closed detection of missing `source_identity`, tampered identity, orphaned associative
//!    dimensions, incompatible PMI face bindings, and ambiguous TNP split resolution.

use hainbuch_core::drawing::{
    compute_drawing_state_identity, evaluate_drawing_freshness, export_drawing_file_atomic,
    generate_drawing, generate_drawing_with_tnp, sha256_hex, AssociativeDimTarget, DatumTag,
    DrawingApprovalChecklist, DrawingDocument, DrawingDriftCause, DrawingExportFormat,
    DrawingExportPolicy, DrawingOutput, GdtCallout, GdtSymbol, ManualDimension,
    ManualDimensionKind, SheetOrientation, STALE_DRAFT_BANNER_TEXT,
};
use hainbuch_core::tnp::{TnpFaceKey, TnpRegistry, TnpRole, TnpSplitLink};
use hainbuch_core::{CoreError, PartDocument};
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

struct TempLabDir {
    path: PathBuf,
}

impl TempLabDir {
    fn new(prefix: &str) -> Self {
        static COUNTER: AtomicU64 = AtomicU64::new(0);
        let id = COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_drawing_integrity_lab_{prefix}_{}_{}",
            std::process::id(),
            id
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp lab dir");
        Self { path: dir }
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TempLabDir {
    fn drop(&mut self) {
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            if let Ok(entries) = std::fs::read_dir(&self.path) {
                for entry in entries.flatten() {
                    let p = entry.path();
                    if p.is_dir() {
                        let _ =
                            std::fs::set_permissions(&p, std::fs::Permissions::from_mode(0o755));
                    }
                }
            }
            let _ = std::fs::set_permissions(&self.path, std::fs::Permissions::from_mode(0o755));
        }
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

/// Independent lightweight SVG parser extracting `<metadata .../>` attributes and `<text>` contents.
struct ParsedSvg {
    metadata_attrs: BTreeMap<String, String>,
    texts: Vec<String>,
    path_count: usize,
}

fn unescape_xml(s: &str) -> String {
    s.replace("&quot;", "\"")
        .replace("&gt;", ">")
        .replace("&lt;", "<")
        .replace("&amp;", "&")
}

fn parse_svg_file(path: &Path) -> ParsedSvg {
    let raw = std::fs::read_to_string(path).expect("read written svg file");
    assert!(raw.trim_start().starts_with("<svg "), "valid SVG root");
    assert!(raw.trim_end().ends_with("</svg>"), "closed SVG root");

    let mut metadata_attrs = BTreeMap::new();
    if let Some(meta_start) = raw.find("<metadata ") {
        if let Some(rel_end) = raw[meta_start..].find("/>") {
            let tag = &raw[meta_start + "<metadata ".len()..meta_start + rel_end];
            let mut rest = tag.trim();
            while let Some(eq_pos) = rest.find("=\"") {
                let key = rest[..eq_pos].trim().to_string();
                let after_q = &rest[eq_pos + 2..];
                let Some(val_end) = after_q.find('"') else {
                    break;
                };
                let val = unescape_xml(&after_q[..val_end]);
                metadata_attrs.insert(key, val);
                rest = after_q[val_end + 1..].trim_start();
            }
        }
    }

    let mut texts = Vec::new();
    let mut cursor = raw.as_str();
    while let Some(t_start) = cursor.find("<text ") {
        let after_open = &cursor[t_start..];
        let Some(gt) = after_open.find('>') else {
            break;
        };
        let body_start = &after_open[gt + 1..];
        let Some(t_end) = body_start.find("</text>") else {
            break;
        };
        texts.push(unescape_xml(&body_start[..t_end]));
        cursor = &body_start[t_end + "</text>".len()..];
    }

    let path_count = raw.matches("<path ").count();
    ParsedSvg {
        metadata_attrs,
        texts,
        path_count,
    }
}

/// Independent lightweight PDF 1.4 parser extracting literal `(...) Tj` text operators from streams.
struct ParsedPdf {
    page_count: usize,
    text_ops: Vec<String>,
    line_op_count: usize,
}

fn decode_pdf_literal(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    let bytes = raw.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'\\' && i + 1 < bytes.len() {
            let nxt = bytes[i + 1];
            if (b'0'..=b'7').contains(&nxt) {
                let mut oct = 0u32;
                let mut digits = 0usize;
                while i + 1 + digits < bytes.len() && digits < 3 {
                    let b = bytes[i + 1 + digits];
                    if (b'0'..=b'7').contains(&b) {
                        oct = oct * 8 + u32::from(b - b'0');
                        digits += 1;
                    } else {
                        break;
                    }
                }
                match oct {
                    0o260 => out.push('°'),
                    0o261 => out.push('±'),
                    v => {
                        if let Some(ch) = char::from_u32(v) {
                            out.push(ch);
                        }
                    }
                }
                i += 1 + digits;
            } else {
                match nxt {
                    b'(' => out.push('('),
                    b')' => out.push(')'),
                    b'\\' => out.push('\\'),
                    b'n' => out.push('\n'),
                    b'r' => out.push('\r'),
                    b't' => out.push('\t'),
                    other => out.push(other as char),
                }
                i += 2;
            }
        } else {
            out.push(bytes[i] as char);
            i += 1;
        }
    }
    out
}

fn parse_pdf_file(path: &Path) -> ParsedPdf {
    let bytes = std::fs::read(path).expect("read written pdf file");
    assert!(bytes.starts_with(b"%PDF-1.4\n"), "valid PDF 1.4 header");
    assert!(bytes.ends_with(b"%%EOF\n"), "valid PDF %%EOF trailer");
    let raw = String::from_utf8_lossy(&bytes);
    assert!(
        raw.contains("\nxref\n") && raw.contains("\nstartxref\n"),
        "valid PDF xref table"
    );

    let page_count = raw.matches("/Type /Page ").count();
    let mut text_ops = Vec::new();
    let mut line_op_count = 0usize;

    let mut cursor = raw.as_ref();
    while let Some(s_start) = cursor.find("stream\n") {
        let after_stream = &cursor[s_start + "stream\n".len()..];
        let Some(s_end) = after_stream.find("\nendstream") else {
            break;
        };
        let stream_body = &after_stream[..s_end];
        line_op_count += stream_body.matches(" l S").count();

        // Parse PDF literal string operators `(...) Tj` inside `BT ... ET` blocks.
        let sb = stream_body.as_bytes();
        let mut idx = 0usize;
        while idx < sb.len() {
            if sb[idx] == b'(' {
                let start = idx + 1;
                let mut j = start;
                let mut depth = 1usize;
                while j < sb.len() && depth > 0 {
                    if sb[j] == b'\\' {
                        j += 2;
                        continue;
                    }
                    if sb[j] == b'(' {
                        depth += 1;
                    } else if sb[j] == b')' {
                        depth -= 1;
                        if depth == 0 {
                            break;
                        }
                    }
                    j += 1;
                }
                if depth == 0 {
                    let after = stream_body[j + 1..].trim_start();
                    if after.starts_with("Tj") {
                        text_ops.push(decode_pdf_literal(&stream_body[start..j]));
                    }
                    idx = j + 1;
                    continue;
                }
            }
            idx += 1;
        }
        cursor = &after_stream[s_end + "\nendstream".len()..];
    }

    ParsedPdf {
        page_count,
        text_ops,
        line_op_count,
    }
}

/// Independent DXF R12 ASCII parser extracting declared layers, header units, and `TEXT` entities.
struct ParsedDxf {
    acad_ver: Option<String>,
    insunits: Option<i32>,
    declared_layers: BTreeSet<String>,
    entity_layers: BTreeSet<String>,
    text_entities: Vec<(String, String, f64)>,
    line_count: usize,
}

fn parse_dxf_file(path: &Path) -> ParsedDxf {
    let raw = std::fs::read_to_string(path).expect("read written dxf file");
    let lines: Vec<&str> = raw.lines().collect();
    assert!(
        lines.len() >= 10 && lines.len().is_multiple_of(2),
        "even DXF group-code pairs"
    );

    let mut pairs: Vec<(i32, &str)> = Vec::with_capacity(lines.len() / 2);
    for pair in lines.as_chunks::<2>().0 {
        let code = pair[0]
            .trim()
            .parse::<i32>()
            .expect("numeric DXF group code");
        pairs.push((code, pair[1]));
    }
    assert_eq!(pairs.last(), Some(&(0, "EOF")), "DXF terminates with EOF");

    let mut section = String::new();
    let mut acad_ver = None;
    let mut insunits = None;
    let mut declared_layers = BTreeSet::new();
    let mut entity_layers = BTreeSet::new();
    let mut text_entities = Vec::new();
    let mut line_count = 0usize;

    let mut i = 0usize;
    while i < pairs.len() {
        let (code, val) = pairs[i];
        if code == 0 && val == "SECTION" && i + 1 < pairs.len() && pairs[i + 1].0 == 2 {
            section = pairs[i + 1].1.to_string();
            i += 2;
            continue;
        }
        if code == 0 && val == "ENDSEC" {
            section.clear();
            i += 1;
            continue;
        }
        match section.as_str() {
            "HEADER" => {
                if code == 9 && val == "$ACADVER" && i + 1 < pairs.len() {
                    acad_ver = Some(pairs[i + 1].1.to_string());
                    i += 2;
                    continue;
                }
                if code == 9 && val == "$INSUNITS" && i + 1 < pairs.len() {
                    insunits = pairs[i + 1].1.trim().parse::<i32>().ok();
                    i += 2;
                    continue;
                }
            }
            "TABLES" if code == 0 && val == "LAYER" => {
                let mut j = i + 1;
                while j < pairs.len() && pairs[j].0 != 0 {
                    if pairs[j].0 == 2 {
                        declared_layers.insert(pairs[j].1.to_string());
                    }
                    j += 1;
                }
                i = j;
                continue;
            }
            "ENTITIES" if code == 0 => {
                let kind = val;
                let mut layer = String::new();
                let mut text = String::new();
                let mut rot = 0.0f64;
                let mut j = i + 1;
                while j < pairs.len() && pairs[j].0 != 0 {
                    match pairs[j].0 {
                        8 => layer = pairs[j].1.to_string(),
                        1 => text = pairs[j].1.to_string(),
                        50 => rot = pairs[j].1.trim().parse::<f64>().unwrap_or(0.0),
                        _ => {}
                    }
                    j += 1;
                }
                if !layer.is_empty() {
                    entity_layers.insert(layer.clone());
                }
                if kind == "TEXT" {
                    text_entities.push((layer, text, rot));
                } else if kind == "LINE" {
                    line_count += 1;
                }
                i = j;
                continue;
            }
            _ => {}
        }
        i += 1;
    }

    ParsedDxf {
        acad_ver,
        insunits,
        declared_layers,
        entity_layers,
        text_entities,
        line_count,
    }
}

fn make_flange_cfg_with_assoc_and_pmi(
    doc: &PartDocument,
    out: &hainbuch_core::RebuildOutput,
    title: &str,
    part_number: &str,
    revision: &str,
) -> DrawingDocument {
    let mut cfg = DrawingDocument::for_part(doc);
    cfg.title = title.to_string();
    cfg.part_number = part_number.to_string();
    cfg.revision = revision.to_string();

    // Bind PMI Datum A and Flatness GD&T cleanly via TNP to a planar face on the rebuilt flange.
    let planar_face = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("top planar face on flange");
    let planar_tnp = out
        .tnp_registry
        .face_id_to_key
        .get(&planar_face.id)
        .cloned();

    cfg.datum_tags.push(DatumTag {
        letter: "A".into(),
        x_mm: 55.0,
        y_mm: 72.0,
        target_face_id: Some(planar_face.id),
        tnp_face_key: planar_tnp.clone(),
        target_face_signature: None,
    });
    cfg.gdt_callouts.push(GdtCallout {
        symbol: GdtSymbol::Flatness,
        tolerance_mm: 0.015,
        datum: "A".into(),
        note: "Stirnflaeche".into(),
        target_face_id: Some(planar_face.id),
        tnp_face_key: planar_tnp,
        target_face_signature: None,
    });

    // Associative overall height dimension (`Flansch_H + Nabe_H`: 18+28 = 46 mm -> 20+28 = 48 mm).
    cfg.manual_dimensions.push(ManualDimension {
        id: 1,
        kind: ManualDimensionKind::Linear,
        x1_mm: 0.0,
        y1_mm: 0.0,
        x2_mm: 0.0,
        y2_mm: 0.0,
        text_x_mm: 0.0,
        text_y_mm: 0.0,
        value_text: String::new(),
        tolerance_fit: "±0.05".into(),
        tnp_face_key: None,
        associative: Some(AssociativeDimTarget::BboxSpan {
            view_name: "front".into(),
            axis: "Y".into(),
        }),
        orphaned: false,
    });

    cfg
}

fn list_tmp_files(dir: &Path) -> Vec<PathBuf> {
    std::fs::read_dir(dir)
        .expect("read dir")
        .flatten()
        .map(|e| e.path())
        .filter(|p| {
            p.file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|s| s.ends_with(".tmp"))
        })
        .collect()
}

#[test]
fn flange_associative_18_to_20mm_svg_pdf_dxf_freshness_and_stale_draft_guard() {
    let lab_dir = TempLabDir::new("flange_18_20");
    let mut doc = PartDocument::sample_hainbuch_flange();

    // --- Stage 1: Baseline Flansch_H = 18 mm -> total height 46.0 mm ---
    let out_18 = doc.rebuild(0.25);
    let solid_18 = out_18.solid.as_ref().expect("baseline flange solid");
    let h_18 = (out_18.mass_props.bbox_max[1] - out_18.mass_props.bbox_min[1]).abs();
    assert!(
        (h_18 - 46.0).abs() < 0.05,
        "expected baseline flange height 46.0 mm, got {h_18:.3}"
    );

    let cfg_18 = make_flange_cfg_with_assoc_and_pmi(
        &doc,
        &out_18,
        "Spannflansch DN110 Serie-X",
        "HB-DN110-S12",
        "A",
    );
    let id_18 = compute_drawing_state_identity(
        &doc,
        Some(solid_18),
        &out_18.mesh,
        &out_18.mass_props,
        out_18.mass_grams,
        &cfg_18,
    );
    assert!(
        id_18.is_valid_brep(),
        "valid 64-hex canonical B-Rep SHA-256"
    );

    let drw_18 = generate_drawing_with_tnp(
        &doc,
        solid_18,
        &out_18.mesh,
        &out_18.mass_props,
        out_18.mass_grams,
        &cfg_18,
        Some(&out_18.tnp_registry),
    );
    assert_eq!(
        drw_18.source_identity.as_ref(),
        Some(&id_18),
        "pre-HLR identity and DrawingOutput.source_identity must match identically"
    );
    assert!(
        drw_18.association_issues.is_empty(),
        "baseline flange drawing must have zero association issues: {:?}",
        drw_18.association_issues
    );
    let fresh_18 = evaluate_drawing_freshness(&drw_18, &id_18);
    assert!(fresh_18.is_current && fresh_18.is_exportable_regular);
    assert!(fresh_18.causes.is_empty());

    // Export baseline SVG, PDF, DXF atomically under CurrentOnly and parse all 3 files.
    let svg_18_path = lab_dir.path().join("flange_18.svg");
    let pdf_18_path = lab_dir.path().join("flange_18.pdf");
    let dxf_18_path = lab_dir.path().join("flange_18.dxf");

    let r_svg_18 = export_drawing_file_atomic(
        &drw_18,
        &id_18,
        DrawingExportFormat::Svg,
        DrawingExportPolicy::CurrentOnly,
        &svg_18_path,
    )
    .expect("export 18mm svg");
    let r_pdf_18 = export_drawing_file_atomic(
        &drw_18,
        &id_18,
        DrawingExportFormat::Pdf,
        DrawingExportPolicy::CurrentOnly,
        &pdf_18_path,
    )
    .expect("export 18mm pdf");
    let r_dxf_18 = export_drawing_file_atomic(
        &drw_18,
        &id_18,
        DrawingExportFormat::Dxf,
        DrawingExportPolicy::CurrentOnly,
        &dxf_18_path,
    )
    .expect("export 18mm dxf");

    for (receipt, p) in [
        (&r_svg_18, &svg_18_path),
        (&r_pdf_18, &pdf_18_path),
        (&r_dxf_18, &dxf_18_path),
    ] {
        assert!(!receipt.is_stale_draft);
        assert_eq!(receipt.identity_sha256, id_18.combined_identity_sha256);
        let disk = std::fs::read(p).expect("read exported artifact");
        assert_eq!(receipt.bytes_written, disk.len());
        assert_eq!(receipt.sha256, sha256_hex(&disk));
    }

    let id18_prefix: String = id_18.combined_identity_sha256.chars().take(16).collect();
    let brep18_prefix: String = id_18.brep_solid_sha256.chars().take(16).collect();

    let svg18 = parse_svg_file(&svg_18_path);
    assert!(svg18.path_count > 0);
    assert_eq!(
        svg18
            .metadata_attrs
            .get("data-identity-sha256")
            .map(String::as_str),
        Some(id_18.combined_identity_sha256.as_str())
    );
    assert_eq!(
        svg18
            .metadata_attrs
            .get("data-brep-sha256")
            .map(String::as_str),
        Some(id_18.brep_solid_sha256.as_str())
    );
    assert_eq!(
        svg18.metadata_attrs.get("data-units").map(String::as_str),
        Some("mm")
    );
    assert_eq!(
        svg18
            .metadata_attrs
            .get("data-revision")
            .map(String::as_str),
        Some("A")
    );
    assert_eq!(
        svg18
            .metadata_attrs
            .get("data-stale-draft")
            .map(String::as_str),
        Some("false")
    );
    assert!(svg18.texts.iter().any(|t| t.contains("46.00")));
    assert!(svg18.texts.iter().any(|t| t.contains("(46.0) (REF)")));
    assert!(svg18
        .texts
        .iter()
        .any(|t| t.contains("Spannflansch DN110 Serie-X")));
    assert!(svg18.texts.iter().any(|t| t.contains("Rev.: A")));
    assert!(svg18.texts.iter().any(|t| t.contains(&id18_prefix)));
    assert!(svg18.texts.iter().any(|t| t.contains("0.015")));
    assert!(!svg18.texts.iter().any(|t| t.contains("STALE DRAFT")));

    let pdf18 = parse_pdf_file(&pdf_18_path);
    assert_eq!(pdf18.page_count, 1);
    assert!(pdf18.line_op_count > 20);
    assert!(
        pdf18.text_ops.iter().any(|t| t.contains("46.00")),
        "PDF must contain associative 46.00 dimension"
    );
    assert!(pdf18.text_ops.iter().any(|t| t.contains("(46.0) (REF)")));
    assert!(pdf18
        .text_ops
        .iter()
        .any(|t| t.contains("Spannflansch DN110 Serie-X")));
    assert!(pdf18.text_ops.iter().any(|t| t.contains("Rev: A")));
    assert!(pdf18.text_ops.iter().any(|t| t.contains("(mm)")));
    assert!(pdf18.text_ops.iter().any(|t| t.contains("ISO 2768-mK")));
    assert!(pdf18.text_ops.iter().any(|t| t.contains("Ra 1.6")));
    assert!(pdf18
        .text_ops
        .iter()
        .any(|t| t.contains(&id18_prefix) && t.contains(&brep18_prefix)));
    assert!(pdf18
        .text_ops
        .iter()
        .any(|t| t.contains("[FLAT | 0.015 | A]")));
    assert!(!pdf18.text_ops.iter().any(|t| t.contains("STALE DRAFT")));

    let dxf18 = parse_dxf_file(&dxf_18_path);
    assert_eq!(dxf18.acad_ver.as_deref(), Some("AC1009"));
    assert_eq!(dxf18.insunits, Some(4), "DXF $INSUNITS must be 4 (mm)");
    assert!(dxf18.line_count > 20);
    assert!(
        dxf18.entity_layers.is_subset(&dxf18.declared_layers),
        "all DXF entity layers must be declared in TABLES"
    );
    assert!(dxf18
        .text_entities
        .iter()
        .any(|(l, t, _)| l == "DIMENSIONS" && t.contains("46.00")));
    assert!(dxf18
        .text_entities
        .iter()
        .any(|(l, t, _)| l == "DIMENSIONS_REF" && t.contains("(46.0) (REF)")));
    assert!(dxf18
        .text_entities
        .iter()
        .any(|(l, t, _)| l == "BORDER" && t.contains("Spannflansch DN110 Serie-X")));
    assert!(dxf18
        .text_entities
        .iter()
        .any(|(l, t, _)| l == "BORDER" && t.contains("Rev: A") && t.contains("(mm)")));
    assert!(dxf18
        .text_entities
        .iter()
        .any(|(l, t, _)| l == "BORDER" && t.contains(&id18_prefix) && t.contains(&brep18_prefix)));
    assert!(dxf18
        .text_entities
        .iter()
        .any(|(l, t, _)| l == "GDT" && t.contains("[FLAT | 0.015 | A]")));
    assert!(!dxf18
        .text_entities
        .iter()
        .any(|(_, t, _)| t.contains("STALE DRAFT")));

    // --- Stage 2: Edit Flansch_H = 20 mm WITHOUT regenerating drawing ---
    doc.set_parameter("Flansch_H", "20", "mm", "Flanschhoehe");
    let out_20 = doc.rebuild(0.25);
    let solid_20 = out_20.solid.as_ref().expect("20mm flange solid");
    let h_20 = (out_20.mass_props.bbox_max[1] - out_20.mass_props.bbox_min[1]).abs();
    assert!(
        (h_20 - 48.0).abs() < 0.05,
        "expected edited flange height 48.0 mm, got {h_20:.3}"
    );

    let id_20_old_cfg = compute_drawing_state_identity(
        &doc,
        Some(solid_20),
        &out_20.mesh,
        &out_20.mass_props,
        out_20.mass_grams,
        &cfg_18,
    );
    assert_ne!(
        id_20_old_cfg.model_revision_sha256,
        id_18.model_revision_sha256
    );
    assert_ne!(id_20_old_cfg.brep_solid_sha256, id_18.brep_solid_sha256);
    assert_ne!(
        id_20_old_cfg.part_model_fingerprint,
        id_18.part_model_fingerprint
    );
    assert_ne!(
        id_20_old_cfg.combined_identity_sha256,
        id_18.combined_identity_sha256
    );

    let stale_report = evaluate_drawing_freshness(&drw_18, &id_20_old_cfg);
    assert!(!stale_report.is_current);
    assert!(!stale_report.is_exportable_regular);
    assert!(
        stale_report
            .causes
            .contains(&DrawingDriftCause::ModelGeometryChanged),
        "must detect ModelGeometryChanged, got {:?}",
        stale_report.causes
    );
    assert!(
        stale_report
            .causes
            .contains(&DrawingDriftCause::BrepChanged),
        "must detect BrepChanged, got {:?}",
        stale_report.causes
    );

    // CurrentOnly MUST fail closed BEFORE touching disk (existing sentinel stays byte-identical,
    // new path is NEVER created).
    let sentinel_bytes = b"ORIGINAL_VERIFIED_SENTINEL_PAYLOAD_DO_NOT_MODIFY";
    for fmt in [
        DrawingExportFormat::Svg,
        DrawingExportFormat::Pdf,
        DrawingExportFormat::Dxf,
    ] {
        let sentinel_path = lab_dir.path().join(format!("sentinel.{}", fmt.extension()));
        std::fs::write(&sentinel_path, sentinel_bytes).expect("write sentinel");
        let err = export_drawing_file_atomic(
            &drw_18,
            &id_20_old_cfg,
            fmt,
            DrawingExportPolicy::CurrentOnly,
            &sentinel_path,
        )
        .expect_err("CurrentOnly export of stale drawing must fail closed");
        assert!(
            matches!(err, CoreError::InvalidDocument(_)),
            "expected InvalidDocument error, got {err:?}"
        );
        assert_eq!(
            std::fs::read(&sentinel_path).expect("re-read sentinel"),
            sentinel_bytes,
            "existing sentinel target must remain byte-identical on blocked CurrentOnly export"
        );

        let never_created = lab_dir
            .path()
            .join(format!("never_created.{}", fmt.extension()));
        let err2 = export_drawing_file_atomic(
            &drw_18,
            &id_20_old_cfg,
            fmt,
            DrawingExportPolicy::CurrentOnly,
            &never_created,
        )
        .expect_err("CurrentOnly export must fail before creating file");
        assert!(matches!(err2, CoreError::InvalidDocument(_)));
        assert!(
            !never_created.exists(),
            "blocked CurrentOnly export must never create target path"
        );
    }

    // ExplicitStaleDraft MUST emit unmistakable stale watermark & banner across SVG, PDF, and DXF.
    let stale_svg_path = lab_dir.path().join("stale_draft.svg");
    let stale_pdf_path = lab_dir.path().join("stale_draft.pdf");
    let stale_dxf_path = lab_dir.path().join("stale_draft.dxf");

    let rs_svg = export_drawing_file_atomic(
        &drw_18,
        &id_20_old_cfg,
        DrawingExportFormat::Svg,
        DrawingExportPolicy::ExplicitStaleDraft,
        &stale_svg_path,
    )
    .expect("explicit stale svg");
    let rs_pdf = export_drawing_file_atomic(
        &drw_18,
        &id_20_old_cfg,
        DrawingExportFormat::Pdf,
        DrawingExportPolicy::ExplicitStaleDraft,
        &stale_pdf_path,
    )
    .expect("explicit stale pdf");
    let rs_dxf = export_drawing_file_atomic(
        &drw_18,
        &id_20_old_cfg,
        DrawingExportFormat::Dxf,
        DrawingExportPolicy::ExplicitStaleDraft,
        &stale_dxf_path,
    )
    .expect("explicit stale dxf");

    assert!(rs_svg.is_stale_draft && rs_pdf.is_stale_draft && rs_dxf.is_stale_draft);

    let stale_svg = parse_svg_file(&stale_svg_path);
    assert_eq!(
        stale_svg
            .metadata_attrs
            .get("data-stale-draft")
            .map(String::as_str),
        Some("true")
    );
    assert!(
        stale_svg
            .texts
            .iter()
            .filter(|t| t.contains(STALE_DRAFT_BANNER_TEXT))
            .count()
            >= 2,
        "stale SVG must carry both top header banner and diagonal watermark"
    );

    let stale_pdf = parse_pdf_file(&stale_pdf_path);
    assert!(
        stale_pdf
            .text_ops
            .iter()
            .filter(|t| t.contains("VERALTETER ENTWURF / STALE DRAFT - NICHT AKTUELL"))
            .count()
            >= 2,
        "stale PDF must carry both header banner and diagonal watermark text operators"
    );

    let stale_dxf = parse_dxf_file(&stale_dxf_path);
    assert!(stale_dxf
        .entity_layers
        .is_subset(&stale_dxf.declared_layers));
    assert!(
        stale_dxf
            .text_entities
            .iter()
            .any(|(l, t, rot)| l == "BORDER"
                && t.contains("VERALTETER ENTWURF / STALE DRAFT - NICHT AKTUELL")
                && rot.abs() < 1e-3),
        "stale DXF must carry horizontal header banner"
    );
    assert!(
        stale_dxf
            .text_entities
            .iter()
            .any(|(l, t, rot)| l == "BORDER"
                && t.contains("VERALTETER ENTWURF / STALE DRAFT - NICHT AKTUELL")
                && (*rot - 24.0).abs() < 0.1),
        "stale DXF must carry rotated diagonal watermark"
    );

    // --- Stage 3: Regenerate on 20 mm with updated title & revision -> CurrentOnly exports ---
    let cfg_20 = make_flange_cfg_with_assoc_and_pmi(
        &doc,
        &out_20,
        "Spannflansch DN110 Rev-B",
        "HB-DN110-S12",
        "B",
    );
    let id_20 = compute_drawing_state_identity(
        &doc,
        Some(solid_20),
        &out_20.mesh,
        &out_20.mass_props,
        out_20.mass_grams,
        &cfg_20,
    );
    let drw_20 = generate_drawing_with_tnp(
        &doc,
        solid_20,
        &out_20.mesh,
        &out_20.mass_props,
        out_20.mass_grams,
        &cfg_20,
        Some(&out_20.tnp_registry),
    );
    let fresh_20 = evaluate_drawing_freshness(&drw_20, &id_20);
    assert!(
        fresh_20.is_current && fresh_20.is_exportable_regular,
        "regenerated 20mm drawing must be fresh & exportable: {:?}",
        fresh_20
    );

    let svg_20_path = lab_dir.path().join("flange_20.svg");
    let pdf_20_path = lab_dir.path().join("flange_20.pdf");
    let dxf_20_path = lab_dir.path().join("flange_20.dxf");

    let r_svg_20 = export_drawing_file_atomic(
        &drw_20,
        &id_20,
        DrawingExportFormat::Svg,
        DrawingExportPolicy::CurrentOnly,
        &svg_20_path,
    )
    .expect("export 20mm svg");
    let r_pdf_20 = export_drawing_file_atomic(
        &drw_20,
        &id_20,
        DrawingExportFormat::Pdf,
        DrawingExportPolicy::CurrentOnly,
        &pdf_20_path,
    )
    .expect("export 20mm pdf");
    let r_dxf_20 = export_drawing_file_atomic(
        &drw_20,
        &id_20,
        DrawingExportFormat::Dxf,
        DrawingExportPolicy::CurrentOnly,
        &dxf_20_path,
    )
    .expect("export 20mm dxf");

    assert!(!r_svg_20.is_stale_draft && !r_pdf_20.is_stale_draft && !r_dxf_20.is_stale_draft);
    assert_eq!(r_svg_20.identity_sha256, id_20.combined_identity_sha256);
    assert_eq!(r_pdf_20.identity_sha256, id_20.combined_identity_sha256);
    assert_eq!(r_dxf_20.identity_sha256, id_20.combined_identity_sha256);

    let id20_prefix: String = id_20.combined_identity_sha256.chars().take(16).collect();
    let brep20_prefix: String = id_20.brep_solid_sha256.chars().take(16).collect();

    // Parse written 20 mm SVG: updated 48 mm, zero stale 46 mm, updated title/rev/PMI/identity!
    let svg20 = parse_svg_file(&svg_20_path);
    assert_eq!(
        svg20
            .metadata_attrs
            .get("data-identity-sha256")
            .map(String::as_str),
        Some(id_20.combined_identity_sha256.as_str())
    );
    assert_eq!(
        svg20
            .metadata_attrs
            .get("data-revision")
            .map(String::as_str),
        Some("B")
    );
    assert!(svg20.texts.iter().any(|t| t.contains("48.00")));
    assert!(svg20.texts.iter().any(|t| t.contains("(48.0) (REF)")));
    assert!(!svg20.texts.iter().any(|t| t.contains("46.00")));
    assert!(!svg20.texts.iter().any(|t| t.contains("(46.0) (REF)")));
    assert!(svg20
        .texts
        .iter()
        .any(|t| t.contains("Spannflansch DN110 Rev-B")));
    assert!(svg20.texts.iter().any(|t| t.contains("Rev.: B")));
    assert!(svg20
        .texts
        .iter()
        .any(|t| t.contains(&id20_prefix) && t.contains(&brep20_prefix)));
    assert!(svg20.texts.iter().any(|t| t.contains("0.015")));
    assert!(!svg20.texts.iter().any(|t| t.contains("STALE DRAFT")));

    // Parse written 20 mm PDF: updated 48 mm, zero stale 46 mm, updated title/rev/PMI/identity!
    let pdf20 = parse_pdf_file(&pdf_20_path);
    assert!(pdf20.text_ops.iter().any(|t| t.contains("48.00")));
    assert!(pdf20.text_ops.iter().any(|t| t.contains("(48.0) (REF)")));
    assert!(!pdf20.text_ops.iter().any(|t| t.contains("46.00")));
    assert!(!pdf20.text_ops.iter().any(|t| t.contains("(46.0) (REF)")));
    assert!(pdf20
        .text_ops
        .iter()
        .any(|t| t.contains("Spannflansch DN110 Rev-B")));
    assert!(pdf20
        .text_ops
        .iter()
        .any(|t| t.contains("Rev: B") && t.contains("(mm)")));
    assert!(pdf20
        .text_ops
        .iter()
        .any(|t| t.contains(&id20_prefix) && t.contains(&brep20_prefix)));
    assert!(pdf20
        .text_ops
        .iter()
        .any(|t| t.contains("[FLAT | 0.015 | A]")));
    assert!(!pdf20.text_ops.iter().any(|t| t.contains("STALE DRAFT")));

    // Parse written 20 mm DXF: updated 48 mm, zero stale 46 mm, updated title/rev/PMI/identity!
    let dxf20 = parse_dxf_file(&dxf_20_path);
    assert!(dxf20.entity_layers.is_subset(&dxf20.declared_layers));
    assert!(dxf20
        .text_entities
        .iter()
        .any(|(l, t, _)| l == "DIMENSIONS" && t.contains("48.00")));
    assert!(dxf20
        .text_entities
        .iter()
        .any(|(l, t, _)| l == "DIMENSIONS_REF" && t.contains("(48.0) (REF)")));
    assert!(!dxf20
        .text_entities
        .iter()
        .any(|(_, t, _)| t.contains("46.00") || t.contains("(46.0) (REF)")));
    assert!(dxf20
        .text_entities
        .iter()
        .any(|(l, t, _)| l == "BORDER" && t.contains("Spannflansch DN110 Rev-B")));
    assert!(dxf20
        .text_entities
        .iter()
        .any(|(l, t, _)| l == "BORDER" && t.contains("Rev: B") && t.contains("(mm)")));
    assert!(dxf20
        .text_entities
        .iter()
        .any(|(l, t, _)| l == "BORDER" && t.contains(&id20_prefix) && t.contains(&brep20_prefix)));
    assert!(dxf20
        .text_entities
        .iter()
        .any(|(l, t, _)| l == "GDT" && t.contains("[FLAT | 0.015 | A]")));
    assert!(!dxf20
        .text_entities
        .iter()
        .any(|(_, t, _)| t.contains("STALE DRAFT")));

    assert!(
        list_tmp_files(lab_dir.path()).is_empty(),
        "atomic exports must leave zero stray .tmp files"
    );
}

#[test]
fn atomic_export_write_error_safety_and_zero_stray_tmp_files() {
    let lab_dir = TempLabDir::new("atomic_errors");
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.3);
    let solid = out.solid.as_ref().expect("flange solid");
    let cfg = DrawingDocument::for_part(&doc);
    let id = compute_drawing_state_identity(
        &doc,
        Some(solid),
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );

    // 1. Target path is a directory -> Err, directory untouched, zero stray .tmp files.
    let dir_target = lab_dir.path().join("target_is_a_dir");
    std::fs::create_dir_all(&dir_target).expect("create target dir");
    for fmt in [
        DrawingExportFormat::Svg,
        DrawingExportFormat::Pdf,
        DrawingExportFormat::Dxf,
    ] {
        let err = export_drawing_file_atomic(
            &drw,
            &id,
            fmt,
            DrawingExportPolicy::CurrentOnly,
            &dir_target,
        )
        .expect_err("exporting to directory target must fail");
        assert!(matches!(err, CoreError::Io(_)));
        assert!(dir_target.is_dir());
    }
    assert!(list_tmp_files(lab_dir.path()).is_empty());
    assert!(list_tmp_files(&dir_target).is_empty());

    // 2. Missing parent directory -> Err, parent NOT silently created.
    let missing_parent = lab_dir.path().join("does_not_exist_parent");
    let err = export_drawing_file_atomic(
        &drw,
        &id,
        DrawingExportFormat::Svg,
        DrawingExportPolicy::CurrentOnly,
        &missing_parent.join("out.svg"),
    )
    .expect_err("missing parent dir must fail cleanly");
    assert!(matches!(err, CoreError::Io(_)));
    assert!(!missing_parent.exists());

    // 3. Read-only directory containing an existing sentinel file -> Err, zero .tmp files,
    //    existing sentinel file stays 100% byte-identical!
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let ro_dir = lab_dir.path().join("readonly_dir");
        std::fs::create_dir_all(&ro_dir).expect("create ro dir");
        let existing_file = ro_dir.join("existing_drawing.pdf");
        let original_bytes = b"%PDF-1.4\nSENTINEL_MUST_SURVIVE_INTACT\n%%EOF\n";
        std::fs::write(&existing_file, original_bytes).expect("write existing file");
        std::fs::set_permissions(&ro_dir, std::fs::Permissions::from_mode(0o555))
            .expect("chmod 0o555");

        let ro_res = export_drawing_file_atomic(
            &drw,
            &id,
            DrawingExportFormat::Pdf,
            DrawingExportPolicy::CurrentOnly,
            &existing_file,
        );
        // Restore write permissions immediately so cleanup always succeeds even if assertion fails.
        let _ = std::fs::set_permissions(&ro_dir, std::fs::Permissions::from_mode(0o755));

        assert!(
            matches!(ro_res, Err(CoreError::Io(_))),
            "writing into read-only directory must return CoreError::Io, got {ro_res:?}"
        );
        assert_eq!(
            std::fs::read(&existing_file).expect("read existing file after failed write"),
            original_bytes,
            "existing destination file must never be truncated or corrupted on write failure"
        );
        assert!(
            list_tmp_files(&ro_dir).is_empty(),
            "failed write in read-only dir must leave zero stray .tmp files"
        );
    }

    // 4. Symlink target rejection (security hardening).
    #[cfg(unix)]
    {
        let real_target = lab_dir.path().join("real_target.dxf");
        let sentinel = b"REAL_TARGET_UNMODIFIED";
        std::fs::write(&real_target, sentinel).expect("write real target");
        let link_path = lab_dir.path().join("symlink_target.dxf");
        std::os::unix::fs::symlink(&real_target, &link_path).expect("create symlink");
        let sym_err = export_drawing_file_atomic(
            &drw,
            &id,
            DrawingExportFormat::Dxf,
            DrawingExportPolicy::CurrentOnly,
            &link_path,
        )
        .expect_err("symlink target must be rejected");
        assert!(matches!(sym_err, CoreError::InvalidDocument(_)));
        assert_eq!(
            std::fs::read(&real_target).expect("read real target"),
            sentinel
        );
    }

    // 5. Clean atomic overwrite of an existing file replaces contents cleanly with zero .tmp files.
    let overwrite_target = lab_dir.path().join("atomic_overwrite.svg");
    std::fs::write(&overwrite_target, b"OLD_PLACEHOLDER").expect("write old placeholder");
    let receipt = export_drawing_file_atomic(
        &drw,
        &id,
        DrawingExportFormat::Svg,
        DrawingExportPolicy::CurrentOnly,
        &overwrite_target,
    )
    .expect("atomic overwrite succeeds");
    let disk_bytes = std::fs::read(&overwrite_target).expect("read overwritten file");
    assert_eq!(receipt.bytes_written, disk_bytes.len());
    assert_eq!(receipt.sha256, sha256_hex(&disk_bytes));
    assert!(list_tmp_files(lab_dir.path()).is_empty());
}

#[test]
fn signoff_approval_invalidation_on_geometry_title_revision_and_pmi_edits() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let out_18 = doc.rebuild(0.25);
    let solid_18 = out_18.solid.as_ref().expect("18mm solid");
    let mut cfg = make_flange_cfg_with_assoc_and_pmi(
        &doc,
        &out_18,
        "Spannflansch DN110 Serie-A",
        "HB-DN110-001",
        "A",
    );

    let id_18_pre = compute_drawing_state_identity(
        &doc,
        Some(solid_18),
        &out_18.mesh,
        &out_18.mass_props,
        out_18.mass_grams,
        &cfg,
    );
    let drw_pre = generate_drawing_with_tnp(
        &doc,
        solid_18,
        &out_18.mesh,
        &out_18.mass_props,
        out_18.mass_grams,
        &cfg,
        Some(&out_18.tnp_registry),
    );
    assert!(!drw_pre.approval_valid);

    // Approve 18 mm Rev A bound to full DrawingStateIdentity.
    cfg.approve_for_manufacturing_with_identity(
        "M. Pruefer",
        "2026-12-20",
        "Erstfreigabe 18 mm Rev A",
        DrawingApprovalChecklist {
            dimensions_verified: true,
            tolerances_verified: true,
            material_verified: true,
        },
        &id_18_pre,
    )
    .expect("approve 18mm Rev A");

    let id_18_approved = compute_drawing_state_identity(
        &doc,
        Some(solid_18),
        &out_18.mesh,
        &out_18.mass_props,
        out_18.mass_grams,
        &cfg,
    );
    assert!(cfg.is_approved_for_state(&id_18_approved.part_model_fingerprint));
    assert!(cfg.is_approved_for_identity(&id_18_approved));
    assert!(cfg.verify_revision_history_chain());

    // Pre-approval DrawingOutput is now stale (approval state changed in drawing_config_sha256)!
    let pre_vs_approved = evaluate_drawing_freshness(&drw_pre, &id_18_approved);
    assert!(!pre_vs_approved.is_current);
    assert!(pre_vs_approved
        .causes
        .contains(&DrawingDriftCause::DrawingConfigChanged));

    // Regenerated DrawingOutput reflects valid approval.
    let drw_approved = generate_drawing_with_tnp(
        &doc,
        solid_18,
        &out_18.mesh,
        &out_18.mass_props,
        out_18.mass_grams,
        &cfg,
        Some(&out_18.tnp_registry),
    );
    assert!(drw_approved.approval_valid);
    assert!(evaluate_drawing_freshness(&drw_approved, &id_18_approved).is_exportable_regular);

    // 1. Editing Flansch_H: 18 -> 20 mm immediately invalidates approval.
    let mut doc_20 = doc.clone();
    doc_20.set_parameter("Flansch_H", "20", "mm", "Flanschhoehe");
    let out_20 = doc_20.rebuild(0.25);
    let solid_20 = out_20.solid.as_ref().expect("20mm solid");
    let id_20 = compute_drawing_state_identity(
        &doc_20,
        Some(solid_20),
        &out_20.mesh,
        &out_20.mass_props,
        out_20.mass_grams,
        &cfg,
    );
    assert!(
        !cfg.is_approved_for_state(&id_20.part_model_fingerprint),
        "Flansch_H 18->20mm must invalidate approval (state check)"
    );
    assert!(
        !cfg.is_approved_for_identity(&id_20),
        "Flansch_H 18->20mm must invalidate approval (identity check)"
    );

    // 2. Changing title immediately invalidates approval.
    let mut cfg_title = cfg.clone();
    cfg_title.title = "Spannflansch DN110 Geaendert".into();
    let id_title = compute_drawing_state_identity(
        &doc,
        Some(solid_18),
        &out_18.mesh,
        &out_18.mass_props,
        out_18.mass_grams,
        &cfg_title,
    );
    assert!(!cfg_title.is_approved_for_state(&id_title.part_model_fingerprint));
    assert!(!cfg_title.is_approved_for_identity(&id_title));

    // 3. Changing revision ("A" -> "B") immediately invalidates approval.
    let mut cfg_rev = cfg.clone();
    cfg_rev.revision = "B".into();
    let id_rev = compute_drawing_state_identity(
        &doc,
        Some(solid_18),
        &out_18.mesh,
        &out_18.mass_props,
        out_18.mass_grams,
        &cfg_rev,
    );
    assert!(!cfg_rev.is_approved_for_state(&id_rev.part_model_fingerprint));
    assert!(!cfg_rev.is_approved_for_identity(&id_rev));
    assert!(cfg_rev
        .approval_invalidation_reason(&id_rev.part_model_fingerprint)
        .unwrap_or_default()
        .contains("Revisionsstand"));

    // 4. Changing drawing PMI (GD&T tolerance or Datum tag) immediately invalidates approval.
    let mut cfg_gdt = cfg.clone();
    cfg_gdt.gdt_callouts[0].tolerance_mm = 0.008;
    let id_gdt = compute_drawing_state_identity(
        &doc,
        Some(solid_18),
        &out_18.mesh,
        &out_18.mass_props,
        out_18.mass_grams,
        &cfg_gdt,
    );
    assert!(!cfg_gdt.is_approved_for_state(&id_gdt.part_model_fingerprint));
    assert!(!cfg_gdt.is_approved_for_identity(&id_gdt));

    let mut cfg_datum = cfg.clone();
    cfg_datum.datum_tags.push(DatumTag {
        letter: "B".into(),
        x_mm: 90.0,
        y_mm: 72.0,
        ..Default::default()
    });
    let id_datum = compute_drawing_state_identity(
        &doc,
        Some(solid_18),
        &out_18.mesh,
        &out_18.mass_props,
        out_18.mass_grams,
        &cfg_datum,
    );
    assert!(!cfg_datum.is_approved_for_state(&id_datum.part_model_fingerprint));
    assert!(!cfg_datum.is_approved_for_identity(&id_datum));

    // 5. Editing 3D MBD PMI directly on `PartDocument` immediately invalidates approval!
    doc.pmi_datums.push(DatumTag {
        letter: "C".into(),
        x_mm: 20.0,
        y_mm: 30.0,
        ..Default::default()
    });
    let id_doc_pmi = compute_drawing_state_identity(
        &doc,
        Some(solid_18),
        &out_18.mesh,
        &out_18.mass_props,
        out_18.mass_grams,
        &cfg,
    );
    assert_ne!(id_doc_pmi.pmi_sha256, id_18_approved.pmi_sha256);
    assert!(!cfg.is_approved_for_state(&id_doc_pmi.part_model_fingerprint));
    assert!(!cfg.is_approved_for_identity(&id_doc_pmi));
}

#[test]
fn incomplete_or_ambiguous_association_and_missing_identity_fail_closed() {
    let lab_dir = TempLabDir::new("assoc_fail_closed");
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.3);
    let solid = out.solid.as_ref().expect("flange solid");
    let base_cfg = DrawingDocument::for_part(&doc);
    let base_id = compute_drawing_state_identity(
        &doc,
        Some(solid),
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &base_cfg,
    );
    let base_drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &base_cfg,
    );

    // 1. Legacy deserialized DrawingOutput lacking `source_identity` fails closed.
    let mut legacy_drw = base_drw.clone();
    legacy_drw.source_identity = None;
    let legacy_json = serde_json::to_string(&legacy_drw).expect("serialize legacy drw");
    let legacy_rt: DrawingOutput =
        serde_json::from_str(&legacy_json).expect("deserialize legacy drw");
    assert!(legacy_rt.source_identity.is_none());
    let rep_missing = evaluate_drawing_freshness(&legacy_rt, &base_id);
    assert!(!rep_missing.is_current && !rep_missing.is_exportable_regular);
    assert!(rep_missing
        .causes
        .contains(&DrawingDriftCause::MissingSourceIdentity));
    let missing_out = lab_dir.path().join("legacy_blocked.svg");
    assert!(export_drawing_file_atomic(
        &legacy_rt,
        &base_id,
        DrawingExportFormat::Svg,
        DrawingExportPolicy::CurrentOnly,
        &missing_out,
    )
    .is_err());
    assert!(!missing_out.exists());

    // 2. Tampered `combined_identity_sha256` fails closed.
    let mut tampered_drw = base_drw.clone();
    if let Some(ref mut sid) = tampered_drw.source_identity {
        sid.combined_identity_sha256 = "0".repeat(64);
    }
    let rep_tampered = evaluate_drawing_freshness(&tampered_drw, &base_id);
    assert!(!rep_tampered.is_current && !rep_tampered.is_exportable_regular);
    assert!(rep_tampered
        .causes
        .iter()
        .any(|c| matches!(c, DrawingDriftCause::IncompleteOrAmbiguousAssociation(_))));

    // 3. Config-only edit (orientation changed, identical doc & B-Rep) reports DrawingConfigChanged
    //    WITHOUT false BrepChanged, and blocks regular export.
    let mut cfg_portrait = base_cfg.clone();
    cfg_portrait.orientation = SheetOrientation::Portrait;
    let id_portrait = compute_drawing_state_identity(
        &doc,
        Some(solid),
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_portrait,
    );
    let rep_cfg = evaluate_drawing_freshness(&base_drw, &id_portrait);
    assert!(!rep_cfg.is_current && !rep_cfg.is_exportable_regular);
    assert!(rep_cfg
        .causes
        .contains(&DrawingDriftCause::DrawingConfigChanged));
    assert!(!rep_cfg.causes.contains(&DrawingDriftCause::BrepChanged));

    // 4. Document switch reports DocumentSwitched.
    let mut other_doc = doc.clone();
    other_doc.name = "Anderes_Bauteil_DN80".into();
    let other_id = compute_drawing_state_identity(
        &other_doc,
        Some(solid),
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &base_cfg,
    );
    let rep_switch = evaluate_drawing_freshness(&base_drw, &other_id);
    assert!(rep_switch
        .causes
        .contains(&DrawingDriftCause::DocumentSwitched));

    // 5. Orphaned associative dimension (missing face_id 999999) blocks regular export & approval!
    let mut cfg_orphan = base_cfg.clone();
    cfg_orphan.manual_dimensions.push(ManualDimension {
        id: 77,
        kind: ManualDimensionKind::Diameter,
        x1_mm: 0.0,
        y1_mm: 0.0,
        x2_mm: 0.0,
        y2_mm: 0.0,
        text_x_mm: 0.0,
        text_y_mm: 0.0,
        value_text: "99.0".into(),
        tolerance_fit: String::new(),
        tnp_face_key: None,
        associative: Some(AssociativeDimTarget::CylinderDiameter {
            view_name: "top".into(),
            face_id: 999_999,
            tnp_face_key: None,
        }),
        orphaned: false,
    });
    let id_orphan = compute_drawing_state_identity(
        &doc,
        Some(solid),
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_orphan,
    );
    let drw_orphan = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_orphan,
    );
    assert!(drw_orphan.config.manual_dimensions[0].orphaned);
    assert!(!drw_orphan.association_issues.is_empty());
    let rep_orphan = evaluate_drawing_freshness(&drw_orphan, &id_orphan);
    assert!(
        rep_orphan.is_current && !rep_orphan.is_exportable_regular,
        "matching model/config with orphaned dim must be is_current=true but is_exportable_regular=false: {:?}",
        rep_orphan
    );
    assert!(rep_orphan
        .causes
        .iter()
        .any(|c| matches!(c, DrawingDriftCause::IncompleteOrAmbiguousAssociation(_))));
    let orphan_out = lab_dir.path().join("orphan_blocked.pdf");
    assert!(export_drawing_file_atomic(
        &drw_orphan,
        &id_orphan,
        DrawingExportFormat::Pdf,
        DrawingExportPolicy::CurrentOnly,
        &orphan_out,
    )
    .is_err());
    assert!(!orphan_out.exists());

    // Signoff must also reject an orphaned drawing configuration!
    let mut cfg_orphan_mut = drw_orphan.config.clone();
    let sign_err = cfg_orphan_mut.approve_for_manufacturing_with_identity(
        "Q. Pruefer",
        "2026-12-20",
        "Darf nicht freigegeben werden",
        DrawingApprovalChecklist {
            dimensions_verified: true,
            tolerances_verified: true,
            material_verified: true,
        },
        &id_orphan,
    );
    assert!(sign_err.is_err(), "orphaned dimension must block signoff");

    // 6. Surface-incompatible PMI GD&T binding (Flatness on cylindrical face) fails closed!
    let cyl_face = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && !f.is_planar)
        .expect("cylindrical face on flange");
    let mut cfg_bad_gdt = base_cfg.clone();
    cfg_bad_gdt.gdt_callouts.push(GdtCallout {
        symbol: GdtSymbol::Flatness,
        tolerance_mm: 0.01,
        datum: "A".into(),
        note: "Falsch an Zylinder gebunden".into(),
        target_face_id: Some(cyl_face.id),
        tnp_face_key: None,
        target_face_signature: None,
    });
    let id_bad_gdt = compute_drawing_state_identity(
        &doc,
        Some(solid),
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_bad_gdt,
    );
    let drw_bad_gdt = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_bad_gdt,
    );
    assert!(
        drw_bad_gdt
            .association_issues
            .iter()
            .any(|s| s.contains("inkompatibel")),
        "incompatible Flatness-on-Cylinder must be recorded in association_issues: {:?}",
        drw_bad_gdt.association_issues
    );
    assert!(!evaluate_drawing_freshness(&drw_bad_gdt, &id_bad_gdt).is_exportable_regular);

    // 7. Ambiguous TNP split resolution on a PMI Datum fails closed!
    let planar_faces: Vec<u32> = out
        .mesh
        .faces
        .iter()
        .filter(|f| f.is_planar)
        .take(2)
        .map(|f| f.id)
        .collect();
    assert_eq!(planar_faces.len(), 2);
    let mut amb_reg = TnpRegistry::default();
    let parent_key = TnpFaceKey {
        feature_id: 1,
        role: TnpRole::CapTop,
        local_index: 0,
        split_index: 0,
    };
    let child_a = TnpFaceKey {
        feature_id: 1,
        role: TnpRole::CapTop,
        local_index: 0,
        split_index: 1,
    };
    let child_b = TnpFaceKey {
        feature_id: 1,
        role: TnpRole::CapTop,
        local_index: 0,
        split_index: 2,
    };
    amb_reg
        .face_id_to_key
        .insert(planar_faces[0], child_a.clone());
    amb_reg
        .face_id_to_key
        .insert(planar_faces[1], child_b.clone());
    amb_reg
        .key_to_face_ids
        .insert(child_a.clone(), vec![planar_faces[0]]);
    amb_reg
        .key_to_face_ids
        .insert(child_b.clone(), vec![planar_faces[1]]);
    amb_reg.split_ancestry.push(TnpSplitLink {
        parent: parent_key.clone(),
        children: vec![child_a, child_b],
    });
    let mut cfg_amb = base_cfg.clone();
    cfg_amb.datum_tags.push(DatumTag {
        letter: "Z".into(),
        x_mm: 60.0,
        y_mm: 60.0,
        target_face_id: None,
        tnp_face_key: Some(parent_key),
        target_face_signature: None,
    });
    let id_amb = compute_drawing_state_identity(
        &doc,
        Some(solid),
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_amb,
    );
    let drw_amb = generate_drawing_with_tnp(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_amb,
        Some(&amb_reg),
    );
    assert!(
        drw_amb
            .association_issues
            .iter()
            .any(|s| s.contains("mehrdeutige TNP-Flaechenbindung")),
        "ambiguous TNP split on Datum must fail closed: {:?}",
        drw_amb.association_issues
    );
    let rep_amb = evaluate_drawing_freshness(&drw_amb, &id_amb);
    assert!(!rep_amb.is_exportable_regular);
    assert!(rep_amb
        .causes
        .iter()
        .any(|c| matches!(c, DrawingDriftCause::IncompleteOrAmbiguousAssociation(_))));
    let amb_out = lab_dir.path().join("ambiguous_blocked.dxf");
    assert!(export_drawing_file_atomic(
        &drw_amb,
        &id_amb,
        DrawingExportFormat::Dxf,
        DrawingExportPolicy::CurrentOnly,
        &amb_out,
    )
    .is_err());
    assert!(!amb_out.exists());
}
