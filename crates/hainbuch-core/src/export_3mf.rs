//! Standards-compliant **3MF (3D Manufacturing Format, Core Spec 1.2.3)** OPC ZIP exporter.
//!
//! Produces a self-contained `.3mf` archive containing:
//! - `[Content_Types].xml`
//! - `_rels/.rels`
//! - `3D/3dmodel.model` (XML with `unit="millimeter"`, `<basematerials>` sRGB hex color,
//!   `<vertices>`, `<triangles>`, and `<build>` item)
//!
//! Compatible with PrusaSlicer, Bambu Studio, OrcaSlicer, UltiMaker Cura, and Windows 3D Builder.

use crate::MaterialKind;
use flate2::write::DeflateEncoder;
use flate2::Compression;
use hainbuch_kernel::RenderMesh;
use std::io::Write;
use std::path::Path;

/// Summary returned after writing a `.3mf` package.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Export3mfReport {
    pub path: String,
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub archive_bytes: usize,
    pub material_name: String,
    pub color_hex: String,
}

fn xml_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            _ => out.push(ch),
        }
    }
    out
}

fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFF_u32;
    for &byte in data {
        crc ^= byte as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// Builds a standard ZIP archive with DEFLATE compression (method 8) and valid CRC-32 checksums.
fn build_zip_archive(entries: &[(&str, &[u8])]) -> Result<Vec<u8>, String> {
    let mut buf: Vec<u8> = Vec::new();
    struct CentralRec<'a> {
        name: &'a str,
        crc: u32,
        comp_size: u32,
        uncomp_size: u32,
        local_offset: u32,
    }
    let mut recs: Vec<CentralRec<'_>> = Vec::with_capacity(entries.len());

    for &(name, raw) in entries {
        let crc = crc32_ieee(raw);
        let mut enc = DeflateEncoder::new(Vec::new(), Compression::default());
        enc.write_all(raw)
            .map_err(|e| format!("3MF DEFLATE write error: {e}"))?;
        let comp = enc
            .finish()
            .map_err(|e| format!("3MF DEFLATE finish error: {e}"))?;

        let local_offset = buf.len() as u32;
        let name_bytes = name.as_bytes();
        let comp_size = comp.len() as u32;
        let uncomp_size = raw.len() as u32;

        // Local File Header
        buf.extend_from_slice(&0x0403_4B50_u32.to_le_bytes());
        buf.extend_from_slice(&20u16.to_le_bytes()); // version needed (2.0)
        buf.extend_from_slice(&0u16.to_le_bytes()); // flags
        buf.extend_from_slice(&8u16.to_le_bytes()); // compression method: DEFLATE
        buf.extend_from_slice(&0u16.to_le_bytes()); // mod time
        buf.extend_from_slice(&0u16.to_le_bytes()); // mod date
        buf.extend_from_slice(&crc.to_le_bytes());
        buf.extend_from_slice(&comp_size.to_le_bytes());
        buf.extend_from_slice(&uncomp_size.to_le_bytes());
        buf.extend_from_slice(&(name_bytes.len() as u16).to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes()); // extra len
        buf.extend_from_slice(name_bytes);
        buf.extend_from_slice(&comp);

        recs.push(CentralRec {
            name,
            crc,
            comp_size,
            uncomp_size,
            local_offset,
        });
    }

    let cd_offset = buf.len() as u32;
    for r in &recs {
        let name_bytes = r.name.as_bytes();
        // Central Directory File Header
        buf.extend_from_slice(&0x0201_4B50_u32.to_le_bytes());
        buf.extend_from_slice(&20u16.to_le_bytes()); // version made by
        buf.extend_from_slice(&20u16.to_le_bytes()); // version needed
        buf.extend_from_slice(&0u16.to_le_bytes()); // flags
        buf.extend_from_slice(&8u16.to_le_bytes()); // method: DEFLATE
        buf.extend_from_slice(&0u16.to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes());
        buf.extend_from_slice(&r.crc.to_le_bytes());
        buf.extend_from_slice(&r.comp_size.to_le_bytes());
        buf.extend_from_slice(&r.uncomp_size.to_le_bytes());
        buf.extend_from_slice(&(name_bytes.len() as u16).to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes()); // extra len
        buf.extend_from_slice(&0u16.to_le_bytes()); // comment len
        buf.extend_from_slice(&0u16.to_le_bytes()); // disk number start
        buf.extend_from_slice(&0u16.to_le_bytes()); // internal attrs
        buf.extend_from_slice(&0u32.to_le_bytes()); // external attrs
        buf.extend_from_slice(&r.local_offset.to_le_bytes());
        buf.extend_from_slice(name_bytes);
    }
    let cd_size = (buf.len() as u32) - cd_offset;

    // End of Central Directory Record
    buf.extend_from_slice(&0x0605_4B50_u32.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&(recs.len() as u16).to_le_bytes());
    buf.extend_from_slice(&(recs.len() as u16).to_le_bytes());
    buf.extend_from_slice(&cd_size.to_le_bytes());
    buf.extend_from_slice(&cd_offset.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());

    Ok(buf)
}

/// Exports a `RenderMesh` as a valid 3MF OPC ZIP package (`unit="millimeter"`) with material color.
pub fn export_mesh_3mf(
    mesh: &RenderMesh,
    material: MaterialKind,
    part_name: &str,
    path: &Path,
) -> Result<Export3mfReport, String> {
    if mesh.positions.is_empty() || mesh.indices.len() < 3 {
        return Err("Cannot export 3MF: mesh has no triangles".into());
    }
    let rgb = material.base_color();
    let r = (rgb[0].clamp(0.0, 1.0) * 255.0).round() as u8;
    let g = (rgb[1].clamp(0.0, 1.0) * 255.0).round() as u8;
    let b = (rgb[2].clamp(0.0, 1.0) * 255.0).round() as u8;
    let color_hex = format!("#{r:02X}{g:02X}{b:02X}");

    let content_types = r#"<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>
"#;

    let rels = r#"<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>
"#;

    let clean_name = if part_name.trim().is_empty() {
        "Hainbuch_Part"
    } else {
        part_name.trim()
    };
    let mut model_xml = String::with_capacity(mesh.positions.len() * 48 + mesh.indices.len() * 24);
    model_xml.push_str(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
         <model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n\
         \x20\x20<metadata name=\"Application\">Hainbuch CAD</metadata>\n",
    );
    model_xml.push_str(&format!(
        "  <metadata name=\"Title\">{}</metadata>\n",
        xml_escape(clean_name)
    ));
    model_xml.push_str(&format!(
        "  <resources>\n\
         \x20\x20\x20\x20<basematerials id=\"1\">\n\
         \x20\x20\x20\x20\x20\x20<base name=\"{}\" displaycolor=\"{}\"/>\n\
         \x20\x20\x20\x20</basematerials>\n\
         \x20\x20\x20\x20<object id=\"2\" type=\"model\" name=\"{}\" pid=\"1\" pindex=\"0\">\n\
         \x20\x20\x20\x20\x20\x20<mesh>\n\
         \x20\x20\x20\x20\x20\x20\x20\x20<vertices>\n",
        xml_escape(material.name()),
        color_hex,
        xml_escape(clean_name),
    ));

    let n_verts = mesh.positions.len();
    for &[x, y, z] in &mesh.positions {
        let xf = if x.is_finite() { x } else { 0.0 };
        let yf = if y.is_finite() { y } else { 0.0 };
        let zf = if z.is_finite() { z } else { 0.0 };
        model_xml.push_str(&format!(
            "          <vertex x=\"{xf:.6}\" y=\"{yf:.6}\" z=\"{zf:.6}\"/>\n"
        ));
    }
    model_xml.push_str("        </vertices>\n        <triangles>\n");

    let mut tri_count = 0usize;
    for tri in mesh.indices.as_chunks::<3>().0 {
        let (v1, v2, v3) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if v1 < n_verts && v2 < n_verts && v3 < n_verts && v1 != v2 && v2 != v3 && v1 != v3 {
            model_xml.push_str(&format!(
                "          <triangle v1=\"{v1}\" v2=\"{v2}\" v3=\"{v3}\"/>\n"
            ));
            tri_count += 1;
        }
    }
    if tri_count == 0 {
        return Err("Cannot export 3MF: mesh contains no valid non-degenerate triangles".into());
    }
    model_xml.push_str(
        "        </triangles>\n\
         \x20\x20\x20\x20\x20\x20</mesh>\n\
         \x20\x20\x20\x20</object>\n\
         \x20\x20</resources>\n\
         \x20\x20<build>\n\
         \x20\x20\x20\x20<item objectid=\"2\"/>\n\
         \x20\x20</build>\n\
         </model>\n",
    );

    let archive = build_zip_archive(&[
        ("[Content_Types].xml", content_types.as_bytes()),
        ("_rels/.rels", rels.as_bytes()),
        ("3D/3dmodel.model", model_xml.as_bytes()),
    ])?;

    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            let _ = std::fs::create_dir_all(parent);
        }
    }
    std::fs::write(path, &archive).map_err(|e| format!("Failed to write 3MF file: {e}"))?;

    Ok(Export3mfReport {
        path: path.to_string_lossy().to_string(),
        vertex_count: n_verts,
        triangle_count: tri_count,
        archive_bytes: archive.len(),
        material_name: material.name().to_string(),
        color_hex,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::PartDocument;
    use flate2::read::DeflateDecoder;
    use std::io::Read;

    #[test]
    fn export_3mf_produces_valid_opc_zip_and_xml_model() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.35);
        let tmp = std::env::temp_dir().join("hainbuch_test_export_v7.3mf");
        let rep = export_mesh_3mf(&out.mesh, doc.material, &doc.name, &tmp)
            .expect("3MF export must succeed");
        assert!(rep.vertex_count > 50);
        assert!(rep.triangle_count > 50);
        assert!(rep.archive_bytes > 500);

        let raw = std::fs::read(&tmp).expect("read written 3mf");
        let _ = std::fs::remove_file(&tmp);

        // Verify ZIP local headers & inflate all 3 required OPC entries
        assert_eq!(&raw[0..4], b"PK\x03\x04");
        let mut cursor = 0usize;
        let mut found = std::collections::HashMap::new();
        while cursor + 30 <= raw.len() && &raw[cursor..cursor + 4] == b"PK\x03\x04" {
            let comp_sz =
                u32::from_le_bytes(raw[cursor + 18..cursor + 22].try_into().unwrap()) as usize;
            let name_len =
                u16::from_le_bytes(raw[cursor + 26..cursor + 28].try_into().unwrap()) as usize;
            let extra_len =
                u16::from_le_bytes(raw[cursor + 28..cursor + 30].try_into().unwrap()) as usize;
            let name = std::str::from_utf8(&raw[cursor + 30..cursor + 30 + name_len])
                .unwrap()
                .to_string();
            let data_start = cursor + 30 + name_len + extra_len;
            let data_end = data_start + comp_sz;
            let mut dec = DeflateDecoder::new(&raw[data_start..data_end]);
            let mut text = String::new();
            dec.read_to_string(&mut text).expect("valid DEFLATE stream");
            found.insert(name, text);
            cursor = data_end;
        }

        assert!(found.contains_key("[Content_Types].xml"));
        assert!(found.contains_key("_rels/.rels"));
        let model = found
            .get("3D/3dmodel.model")
            .expect("3D/3dmodel.model entry required");
        assert!(model.contains("unit=\"millimeter\""));
        assert!(model.contains("<basematerials id=\"1\">"));
        assert!(model.contains("<metadata name=\"Application\">Hainbuch CAD</metadata>"));
        assert!(model.contains("<item objectid=\"2\"/>"));
        assert!(model.contains(&rep.color_hex));
    }
}
