//! Headless Zero-GPU Golden-Image Visual Regression Suite (`hainbuch-agent`).
//!
//! Renders canonical Hainbuch CAD reference parts via the deterministic CPU software renderer
//! (`hainbuch_agent::render::render_part_png`) and verifies:
//! 1. Valid PNG output with non-trivial encoded visual entropy
//! 2. Exact byte-for-byte deterministic SHA-256 repeatability across consecutive renders
//! 3. Visual sensitivity: changing a part's parametric geometry deterministically changes the PNG hash.

use hainbuch_agent::render::{render_part_png, RenderViewPreset};
use hainbuch_core::drawing::sha256_hex;
use hainbuch_core::sheet_metal::SheetMetalPart;
use hainbuch_core::toolbox::{generate_toolbox_part_document, ToolboxSpec};
use hainbuch_core::{FeatureKind, PartDocument};

fn render_doc_hash(doc: &PartDocument, preset: RenderViewPreset) -> (String, usize) {
    let out = doc.rebuild(0.3);
    assert!(
        !out.has_errors() && out.solid.is_some(),
        "reference part '{}' failed rebuild: {:?}",
        doc.name,
        out.diagnostics
    );
    let png = render_part_png(
        out.solid.as_ref(),
        &out.mesh,
        &out.mass_props,
        [0.72, 0.75, 0.79],
        preset,
        320,
        240,
    );
    assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"), "valid PNG signature");
    assert!(png.len() > 1500, "rendered PNG must not be blank");
    (sha256_hex(&png), png.len())
}

#[test]
fn golden_headless_renders_are_deterministic_and_geometry_sensitive() {
    // 1. Reference Part A: Hainbuch Spannflansch DN110
    let mut flange = PartDocument::sample_hainbuch_flange();
    let (h1, _) = render_doc_hash(&flange, RenderViewPreset::Iso);
    let (h2, _) = render_doc_hash(&flange, RenderViewPreset::Iso);
    assert_eq!(
        h1, h2,
        "Golden PNG render must be 100% byte-for-byte deterministic across runs"
    );

    // Changing parametric flange height must produce a distinct golden PNG hash
    flange.set_parameter("Flansch_H", "34", "mm", "Verstaerkter Flansch");
    let (h_changed, _) = render_doc_hash(&flange, RenderViewPreset::Iso);
    assert_ne!(
        h1, h_changed,
        "Golden PNG hash must detect real 3D geometry changes"
    );

    // 2. Reference Part B: Sheet Metal U-Bracket
    let mut sm_doc = PartDocument::empty("Golden_SheetMetal");
    sm_doc.push_feature(
        "U-Winkel",
        FeatureKind::SheetMetal {
            part: SheetMetalPart::sample_bracket(),
        },
    );
    let (sm_h1, _) = render_doc_hash(&sm_doc, RenderViewPreset::Iso);
    let (sm_h2, _) = render_doc_hash(&sm_doc, RenderViewPreset::Iso);
    assert_eq!(sm_h1, sm_h2);
    assert_ne!(sm_h1, h1);

    // 3. Reference Part C: DIN 912 M10x30 Socket Head Cap Screw
    let bolt = generate_toolbox_part_document(&ToolboxSpec::Din912SocketScrew {
        metric_size: 10,
        length_mm: 30.0,
    })
    .expect("DIN 912 M10x30");
    let (b_h1, _) = render_doc_hash(&bolt, RenderViewPreset::Front);
    let (b_h2, _) = render_doc_hash(&bolt, RenderViewPreset::Front);
    assert_eq!(b_h1, b_h2);
}
