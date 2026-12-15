//! Zero-GPU Pure-Rust Headless 3D CAD Software Renderer & PNG/Base64 Encoder.
//! Allows multimodal AI agents (MCP / CLI / Docker / CI) to visually inspect B-Rep solids
//! across single, quad-engineering, and true OpenCASCADE half-section views with zero GPU dependency.

use glam::{Mat4, Vec3, Vec4};
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RenderViewPreset {
    Quad,
    Iso,
    Front,
    Back,
    Top,
    Bottom,
    Right,
    Left,
    SectionZ,
    SectionX,
}

impl RenderViewPreset {
    pub fn parse(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "quad" | "4up" | "multi" => Some(Self::Quad),
            "iso" | "isometric" | "isometrisch" => Some(Self::Iso),
            "front" | "vorne" => Some(Self::Front),
            "back" | "hinten" => Some(Self::Back),
            "top" | "oben" => Some(Self::Top),
            "bottom" | "unten" => Some(Self::Bottom),
            "right" | "rechts" => Some(Self::Right),
            "left" | "links" => Some(Self::Left),
            "section" | "section_z" | "schnitt" | "schnitt_z" => Some(Self::SectionZ),
            "section_x" | "schnitt_x" => Some(Self::SectionX),
            _ => None,
        }
    }
}

struct FrameBuffer {
    width: usize,
    height: usize,
    rgb: Vec<u8>,
    depth: Vec<f32>,
}

impl FrameBuffer {
    fn new(width: usize, height: usize) -> Self {
        let mut rgb = vec![0u8; width * height * 3];
        // Light industrial CAD studio vertical gradient backdrop
        for y in 0..height {
            let t = y as f32 / (height.max(1) as f32);
            let r = (232.0 + 21.0 * t) as u8;
            let g = (237.0 + 16.0 * t) as u8;
            let b = (244.0 + 10.0 * t) as u8;
            for x in 0..width {
                let idx = (y * width + x) * 3;
                rgb[idx] = r;
                rgb[idx + 1] = g;
                rgb[idx + 2] = b;
            }
        }
        Self {
            width,
            height,
            rgb,
            depth: vec![f32::INFINITY; width * height],
        }
    }

    #[inline]
    fn set_pixel(&mut self, x: usize, y: usize, z: f32, col: [u8; 3]) {
        if x >= self.width || y >= self.height {
            return;
        }
        let i = y * self.width + x;
        if z <= self.depth[i] {
            self.depth[i] = z;
            let p = i * 3;
            self.rgb[p] = col[0];
            self.rgb[p + 1] = col[1];
            self.rgb[p + 2] = col[2];
        }
    }

    #[inline]
    fn put_overlay(&mut self, x: usize, y: usize, col: [u8; 3]) {
        if x >= self.width || y >= self.height {
            return;
        }
        let p = (y * self.width + x) * 3;
        self.rgb[p] = col[0];
        self.rgb[p + 1] = col[1];
        self.rgb[p + 2] = col[2];
    }

    fn draw_line_2d_overlay(&mut self, x0: i32, y0: i32, x1: i32, y1: i32, col: [u8; 3]) {
        let dx = (x1 - x0).abs();
        let dy = -(y1 - y0).abs();
        let sx = if x0 < x1 { 1 } else { -1 };
        let sy = if y0 < y1 { 1 } else { -1 };
        let mut err = dx + dy;
        let (mut x, mut y) = (x0, y0);
        loop {
            if x >= 0 && y >= 0 {
                self.put_overlay(x as usize, y as usize, col);
            }
            if x == x1 && y == y1 {
                break;
            }
            let e2 = 2 * err;
            if e2 >= dy {
                err += dy;
                x += sx;
            }
            if e2 <= dx {
                err += dx;
                y += sy;
            }
        }
    }

    fn draw_rect_border(&mut self, x0: usize, y0: usize, w: usize, h: usize, col: [u8; 3]) {
        if w < 2 || h < 2 {
            return;
        }
        let x1 = (x0 + w - 1).min(self.width - 1);
        let y1 = (y0 + h - 1).min(self.height - 1);
        for x in x0..=x1 {
            self.put_overlay(x, y0, col);
            self.put_overlay(x, y1, col);
        }
        for y in y0..=y1 {
            self.put_overlay(x0, y, col);
            self.put_overlay(x1, y, col);
        }
    }

    fn draw_text(&mut self, x: usize, y: usize, text: &str, col: [u8; 3], scale: usize) {
        let mut cx = x;
        for ch in text.chars() {
            let glyph = glyph_5x7(ch.to_ascii_uppercase());
            for (row, &bits) in glyph.iter().enumerate() {
                for col_i in 0..5 {
                    if (bits >> (4 - col_i)) & 1 != 0 {
                        for sy in 0..scale {
                            for sx in 0..scale {
                                self.put_overlay(
                                    cx + col_i * scale + sx,
                                    y + row * scale + sy,
                                    col,
                                );
                            }
                        }
                    }
                }
            }
            cx += 6 * scale;
        }
    }
}

/// Renders the part into a PNG byte buffer according to `preset` at `width x height`.
pub fn render_part_png(
    solid: Option<&BrepSolid>,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    base_color: [f32; 3],
    preset: RenderViewPreset,
    width: u32,
    height: u32,
) -> Vec<u8> {
    let w = (width as usize).clamp(160, 2048);
    let h = (height as usize).clamp(120, 2048);
    let mut fb = FrameBuffer::new(w, h);

    match preset {
        RenderViewPreset::Quad => {
            let hw = w / 2;
            let hh = h / 2;
            render_pane(
                &mut fb,
                0,
                0,
                hw,
                hh,
                mesh,
                mass_props,
                base_color,
                Vec3::new(1.0, 0.78, 1.0).normalize(),
                Vec3::Y,
                "ISOMETRISCH",
                &[],
            );
            render_pane(
                &mut fb,
                hw,
                0,
                w - hw,
                hh,
                mesh,
                mass_props,
                base_color,
                Vec3::Z,
                Vec3::Y,
                "VORNE (+Z)",
                &[],
            );
            render_pane(
                &mut fb,
                0,
                hh,
                hw,
                h - hh,
                mesh,
                mass_props,
                base_color,
                Vec3::Y,
                -Vec3::Z,
                "OBEN (+Y)",
                &[],
            );
            render_pane(
                &mut fb,
                hw,
                hh,
                w - hw,
                h - hh,
                mesh,
                mass_props,
                base_color,
                Vec3::X,
                Vec3::Y,
                "RECHTS (+X)",
                &[],
            );
            // Crisp divider lines between the 4 quadrants
            for y in 0..h {
                fb.put_overlay(hw, y, [170, 178, 192]);
            }
            for x in 0..w {
                fb.put_overlay(x, hh, [170, 178, 192]);
            }
        }
        RenderViewPreset::SectionZ | RenderViewPreset::SectionX => {
            let (axis, mid, dir, title) = if preset == RenderViewPreset::SectionZ {
                (
                    [0.0, 0.0, 1.0],
                    0.5 * (mass_props.bbox_min[2] + mass_props.bbox_max[2]),
                    Vec3::new(0.42, 0.50, 0.92).normalize(),
                    "SCHNITT Z-MITTE (OCCT)",
                )
            } else {
                (
                    [1.0, 0.0, 0.0],
                    0.5 * (mass_props.bbox_min[0] + mass_props.bbox_max[0]),
                    Vec3::new(0.92, 0.50, 0.42).normalize(),
                    "SCHNITT X-MITTE (OCCT)",
                )
            };
            if let Some(s) = solid {
                if let Ok(cut) = s.section_half_space(axis, mid) {
                    let cut_mesh = cut.tessellate(0.18, 0.25);
                    let cap_ids: Vec<u32> = cut_mesh
                        .faces
                        .iter()
                        .filter(|f| {
                            f.is_planar
                                && (f.normal[0] as f64 * axis[0]
                                    + f.normal[1] as f64 * axis[1]
                                    + f.normal[2] as f64 * axis[2])
                                    > 0.96
                                && ((f.centroid[0] as f64 * axis[0]
                                    + f.centroid[1] as f64 * axis[1]
                                    + f.centroid[2] as f64 * axis[2])
                                    - mid)
                                    .abs()
                                    < 0.2
                        })
                        .map(|f| f.id)
                        .collect();
                    render_pane(
                        &mut fb,
                        0,
                        0,
                        w,
                        h,
                        &cut_mesh,
                        mass_props,
                        base_color,
                        dir,
                        Vec3::Y,
                        title,
                        &cap_ids,
                    );
                    return encode_png_rgb(w as u32, h as u32, &fb.rgb);
                }
            }
            render_pane(
                &mut fb,
                0,
                0,
                w,
                h,
                mesh,
                mass_props,
                base_color,
                dir,
                Vec3::Y,
                title,
                &[],
            );
        }
        other => {
            let (dir, up, title) = match other {
                RenderViewPreset::Iso => (Vec3::new(1.0, 0.78, 1.0).normalize(), Vec3::Y, "ISOMETRISCH"),
                RenderViewPreset::Front => (Vec3::Z, Vec3::Y, "VORNE (+Z)"),
                RenderViewPreset::Back => (-Vec3::Z, Vec3::Y, "HINTEN (-Z)"),
                RenderViewPreset::Top => (Vec3::Y, -Vec3::Z, "OBEN (+Y)"),
                RenderViewPreset::Bottom => (-Vec3::Y, Vec3::Z, "UNTEN (-Y)"),
                RenderViewPreset::Right => (Vec3::X, Vec3::Y, "RECHTS (+X)"),
                RenderViewPreset::Left => (-Vec3::X, Vec3::Y, "LINKS (-X)"),
                _ => (Vec3::new(1.0, 0.78, 1.0).normalize(), Vec3::Y, "ISOMETRISCH"),
            };
            render_pane(
                &mut fb, 0, 0, w, h, mesh, mass_props, base_color, dir, up, title, &[],
            );
        }
    }

    encode_png_rgb(w as u32, h as u32, &fb.rgb)
}

#[allow(clippy::too_many_arguments)]
fn render_pane(
    fb: &mut FrameBuffer,
    vx: usize,
    vy: usize,
    vw: usize,
    vh: usize,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    base_color: [f32; 3],
    eye_dir: Vec3,
    up_hint: Vec3,
    label: &str,
    cap_face_ids: &[u32],
) {
    fb.draw_rect_border(vx, vy, vw, vh, [190, 198, 210]);
    fb.draw_text(vx + 10, vy + 8, label, [34, 44, 62], 2);

    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        fb.draw_text(vx + 10, vy + 30, "LEER (KEIN KOERPER)", [180, 32, 36], 2);
        return;
    }

    let bmin = Vec3::new(
        mass_props.bbox_min[0] as f32,
        mass_props.bbox_min[1] as f32,
        mass_props.bbox_min[2] as f32,
    );
    let bmax = Vec3::new(
        mass_props.bbox_max[0] as f32,
        mass_props.bbox_max[1] as f32,
        mass_props.bbox_max[2] as f32,
    );
    let center = (bmin + bmax) * 0.5;
    let diag = (bmax - bmin).length().max(1.0);
    let dist = diag * 2.2;
    let eye = center + eye_dir.normalize() * dist;
    let view = Mat4::look_at_rh(eye, center, up_hint);

    // Compute tight orthographic bounds from all mesh vertices in camera space
    let mut min_cx = f32::INFINITY;
    let mut max_cx = f32::NEG_INFINITY;
    let mut min_cy = f32::INFINITY;
    let mut max_cy = f32::NEG_INFINITY;
    let mut min_cz = f32::INFINITY;
    let mut max_cz = f32::NEG_INFINITY;
    for &p in &mesh.positions {
        let q = view.transform_point3(Vec3::from_array(p));
        min_cx = min_cx.min(q.x);
        max_cx = max_cx.max(q.x);
        min_cy = min_cy.min(q.y);
        max_cy = max_cy.max(q.y);
        min_cz = min_cz.min(q.z);
        max_cz = max_cz.max(q.z);
    }

    let span_x = (max_cx - min_cx).max(1.0) * 1.24;
    let span_y = (max_cy - min_cy).max(1.0) * 1.28;
    let aspect = (vw as f32) / (vh.max(1) as f32);
    let (half_w, half_h) = if span_x / span_y > aspect {
        (span_x * 0.5, (span_x / aspect) * 0.5)
    } else {
        ((span_y * aspect) * 0.5, span_y * 0.5)
    };
    let mid_cx = (min_cx + max_cx) * 0.5;
    let mid_cy = (min_cy + max_cy) * 0.5;
    let near = (-max_cz - diag).max(0.01);
    let far = (-min_cz + diag).max(near + 10.0);
    let proj = Mat4::orthographic_rh(
        mid_cx - half_w,
        mid_cx + half_w,
        mid_cy - half_h,
        mid_cy + half_h,
        near,
        far,
    );
    let vp = proj * view;

    let project = |p: Vec3| -> Vec3 {
        let c = vp * Vec4::new(p.x, p.y, p.z, 1.0);
        let inv_w = if c.w.abs() > 1e-6 { 1.0 / c.w } else { 1.0 };
        let ndc = c.truncate() * inv_w;
        Vec3::new(
            vx as f32 + (ndc.x * 0.5 + 0.5) * (vw as f32),
            vy as f32 + (0.5 - ndc.y * 0.5) * (vh as f32),
            ndc.z,
        )
    };

    let key_dir = Vec3::new(0.55, 0.78, 0.45).normalize();
    let fill_dir = Vec3::new(-0.65, 0.35, -0.50).normalize();
    let rim_dir = Vec3::new(0.10, -0.50, -0.85).normalize();
    let view_dir = eye_dir.normalize();
    let half_key = (key_dir + view_dir).normalize();

    let min_px = vx as i32;
    let max_px = (vx + vw).saturating_sub(1) as i32;
    let min_py = vy as i32;
    let max_py = (vy + vh).saturating_sub(1) as i32;

    // 1. Rasterize shaded B-Rep triangles with exact Z-buffer
    for tri in mesh.indices.chunks_exact(3) {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if i0 >= mesh.positions.len() || i1 >= mesh.positions.len() || i2 >= mesh.positions.len() {
            continue;
        }
        let p0 = Vec3::from_array(mesh.positions[i0]);
        let p1 = Vec3::from_array(mesh.positions[i1]);
        let p2 = Vec3::from_array(mesh.positions[i2]);
        let n0 = Vec3::from_array(mesh.normals[i0]).normalize_or_zero();
        let n1 = Vec3::from_array(mesh.normals[i1]).normalize_or_zero();
        let n2 = Vec3::from_array(mesh.normals[i2]).normalize_or_zero();

        let s0 = project(p0);
        let s1 = project(p1);
        let s2 = project(p2);

        let area = edge_fn(s0.x, s0.y, s1.x, s1.y, s2.x, s2.y);
        if area.abs() < 1e-4 {
            continue;
        }
        let inv_area = 1.0 / area;

        let bx0 = (s0.x.min(s1.x).min(s2.x).floor() as i32).clamp(min_px, max_px);
        let bx1 = (s0.x.max(s1.x).max(s2.x).ceil() as i32).clamp(min_px, max_px);
        let by0 = (s0.y.min(s1.y).min(s2.y).floor() as i32).clamp(min_py, max_py);
        let by1 = (s0.y.max(s1.y).max(s2.y).ceil() as i32).clamp(min_py, max_py);

        let fid = mesh.vert_face_ids.get(i0).copied().unwrap_or(0);
        let is_cap = !cap_face_ids.is_empty() && cap_face_ids.contains(&fid);

        for py in by0..=by1 {
            let fy = py as f32 + 0.5;
            for px in bx0..=bx1 {
                let fx = px as f32 + 0.5;
                let w0 = edge_fn(s1.x, s1.y, s2.x, s2.y, fx, fy) * inv_area;
                let w1 = edge_fn(s2.x, s2.y, s0.x, s0.y, fx, fy) * inv_area;
                let w2 = 1.0 - w0 - w1;
                if w0 < -1e-4 || w1 < -1e-4 || w2 < -1e-4 {
                    continue;
                }
                let z = s0.z * w0 + s1.z * w1 + s2.z * w2;
                let idx = (py as usize) * fb.width + (px as usize);
                if z >= fb.depth[idx] {
                    continue;
                }

                let mut n = (n0 * w0 + n1 * w1 + n2 * w2).normalize_or_zero();
                if n.dot(view_dir) < 0.0 {
                    n = -n;
                }
                let d_key = n.dot(key_dir).max(0.0);
                let d_fill = n.dot(fill_dir).max(0.0);
                let d_rim = n.dot(rim_dir).max(0.0);
                let spec = n.dot(half_key).max(0.0).powi(36) * 0.34;
                let hemi_t = n.y * 0.5 + 0.5;
                let hemi = Vec3::new(0.28, 0.31, 0.36).lerp(Vec3::new(0.46, 0.50, 0.56), hemi_t);

                let albedo = if is_cap {
                    let wp = p0 * w0 + p1 * w1 + p2 * w2;
                    let stripe = (((wp.x + wp.y + wp.z) * 0.65).fract().abs() - 0.5).abs();
                    if stripe < 0.16 {
                        Vec3::new(0.76, 0.20, 0.18)
                    } else {
                        Vec3::new(0.92, 0.34, 0.30)
                    }
                } else {
                    Vec3::from_array(base_color)
                };

                let lit = (albedo * (hemi + Vec3::splat(d_key * 0.66 + d_fill * 0.28 + d_rim * 0.14))
                    + Vec3::splat(spec))
                .clamp(Vec3::ZERO, Vec3::ONE);
                fb.set_pixel(
                    px as usize,
                    py as usize,
                    z,
                    [
                        (lit.x * 255.0) as u8,
                        (lit.y * 255.0) as u8,
                        (lit.z * 255.0) as u8,
                    ],
                );
            }
        }
    }

    // 2. Crisp depth-tested B-Rep silhouette & crease edges
    let edge_col = [22, 28, 38];
    for seg in mesh.edge_positions.chunks_exact(2) {
        let a = project(Vec3::from_array(seg[0]));
        let b = project(Vec3::from_array(seg[1]));
        let steps = ((a.x - b.x).abs().max((a.y - b.y).abs()).ceil() as i32).max(1);
        for st in 0..=steps {
            let t = st as f32 / steps as f32;
            let x = (a.x + (b.x - a.x) * t).round() as i32;
            let y = (a.y + (b.y - a.y) * t).round() as i32;
            let z = a.z + (b.z - a.z) * t - 0.0025;
            if x >= min_px && x <= max_px && y >= min_py && y <= max_py {
                fb.set_pixel(x as usize, y as usize, z, edge_col);
            }
        }
    }

    // 3. Mini RGB XYZ orientation triad bottom-left of each pane
    let tx = (vx + 22) as i32;
    let ty = (vy + vh.saturating_sub(22)) as i32;
    for (ax, col) in [
        (Vec3::X, [209, 24, 32]),
        (Vec3::Y, [24, 152, 64]),
        (Vec3::Z, [26, 98, 214]),
    ] {
        let v_ax = (view * Vec4::new(ax.x, ax.y, ax.z, 0.0)).truncate();
        let ex = tx + (v_ax.x * 15.0).round() as i32;
        let ey = ty - (v_ax.y * 15.0).round() as i32;
        fb.draw_line_2d_overlay(tx, ty, ex, ey, col);
    }
}

#[inline]
fn edge_fn(ax: f32, ay: f32, bx: f32, by: f32, cx: f32, cy: f32) -> f32 {
    (cx - ax) * (by - ay) - (cy - ay) * (bx - ax)
}

/// Pure-Rust zero-dependency RFC-compliant PNG encoder (RGB8, stored zlib DEFLATE blocks).
pub fn encode_png_rgb(width: u32, height: u32, rgb: &[u8]) -> Vec<u8> {
    let mut raw = Vec::with_capacity((width as usize * 3 + 1) * height as usize);
    let stride = width as usize * 3;
    for y in 0..height as usize {
        raw.push(0); // filter type 0 (None)
        raw.extend_from_slice(&rgb[y * stride..(y + 1) * stride]);
    }

    // Wrap raw scanlines in valid zlib container using uncompressed DEFLATE blocks (RFC 1950/1951)
    let mut zlib = Vec::with_capacity(raw.len() + raw.len() / 65535 * 5 + 16);
    zlib.push(0x78);
    zlib.push(0x01);
    let mut pos = 0usize;
    while pos < raw.len() {
        let end = (pos + 65535).min(raw.len());
        let is_final = end == raw.len();
        let len = (end - pos) as u16;
        let nlen = !len;
        zlib.push(u8::from(is_final));
        zlib.extend_from_slice(&len.to_le_bytes());
        zlib.extend_from_slice(&nlen.to_le_bytes());
        zlib.extend_from_slice(&raw[pos..end]);
        pos = end;
    }
    let adler = adler32(&raw);
    zlib.extend_from_slice(&adler.to_be_bytes());

    let mut out = Vec::with_capacity(zlib.len() + 64);
    out.extend_from_slice(&[137, 80, 78, 71, 13, 10, 26, 10]);

    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&width.to_be_bytes());
    ihdr.extend_from_slice(&height.to_be_bytes());
    ihdr.push(8); // bit depth
    ihdr.push(2); // color type 2 = Truecolor RGB
    ihdr.push(0); // compression
    ihdr.push(0); // filter
    ihdr.push(0); // interlace
    write_png_chunk(&mut out, b"IHDR", &ihdr);
    write_png_chunk(&mut out, b"IDAT", &zlib);
    write_png_chunk(&mut out, b"IEND", &[]);
    out
}

fn write_png_chunk(out: &mut Vec<u8>, chunk_type: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(chunk_type);
    out.extend_from_slice(data);
    let mut crc = 0xFFFF_FFFF_u32;
    crc = crc32_update(crc, chunk_type);
    crc = crc32_update(crc, data);
    out.extend_from_slice(&(!crc).to_be_bytes());
}

fn crc32_update(mut crc: u32, data: &[u8]) -> u32 {
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            if crc & 1 != 0 {
                crc = (crc >> 1) ^ 0xEDB8_8320;
            } else {
                crc >>= 1;
            }
        }
    }
    crc
}

fn adler32(data: &[u8]) -> u32 {
    const MOD: u32 = 65521;
    let mut s1 = 1u32;
    let mut s2 = 0u32;
    for &b in data {
        s1 = (s1 + b as u32) % MOD;
        s2 = (s2 + s1) % MOD;
    }
    (s2 << 16) | s1
}

/// Zero-dependency RFC 4648 Base64 encoder for inline MCP image content blocks.
pub fn encode_base64(input: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    for chunk in input.chunks(3) {
        let b0 = chunk[0] as u32;
        let b1 = if chunk.len() > 1 { chunk[1] as u32 } else { 0 };
        let b2 = if chunk.len() > 2 { chunk[2] as u32 } else { 0 };
        let n = (b0 << 16) | (b1 << 8) | b2;
        out.push(TABLE[((n >> 18) & 63) as usize] as char);
        out.push(TABLE[((n >> 12) & 63) as usize] as char);
        out.push(if chunk.len() > 1 {
            TABLE[((n >> 6) & 63) as usize] as char
        } else {
            '='
        });
        out.push(if chunk.len() > 2 {
            TABLE[(n & 63) as usize] as char
        } else {
            '='
        });
    }
    out
}

fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch {
        'A' => [0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001],
        'B' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110],
        'C' => [0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110],
        'D' => [0b11100, 0b10010, 0b10001, 0b10001, 0b10001, 0b10010, 0b11100],
        'E' => [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111],
        'F' => [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000],
        'G' => [0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01110],
        'H' => [0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001],
        'I' => [0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110],
        'K' => [0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001],
        'L' => [0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111],
        'M' => [0b10001, 0b11011, 0b10101, 0b10001, 0b10001, 0b10001, 0b10001],
        'N' => [0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001],
        'O' => [0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110],
        'P' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000],
        'R' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001],
        'S' => [0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110],
        'T' => [0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100],
        'U' => [0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110],
        'V' => [0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100],
        'X' => [0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001],
        'Y' => [0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100, 0b00100],
        'Z' => [0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111],
        '+' => [0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000],
        '-' => [0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000],
        '(' => [0b00010, 0b00100, 0b01000, 0b01000, 0b01000, 0b00100, 0b00010],
        ')' => [0b01000, 0b00100, 0b00010, 0b00010, 0b00010, 0b00100, 0b01000],
        _ => [0; 7],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::PartDocument;

    #[test]
    fn headless_quad_and_section_png_render_produce_valid_images() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.25);
        for preset in [RenderViewPreset::Quad, RenderViewPreset::SectionZ] {
            let png = render_part_png(
                out.solid.as_ref(),
                &out.mesh,
                &out.mass_props,
                doc.material.base_color(),
                preset,
                480,
                360,
            );
            assert!(png.len() > 4000, "PNG too small for {preset:?}");
            assert_eq!(&png[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
            assert_eq!(&png[12..16], b"IHDR");
            let b64 = encode_base64(&png[..16]);
            assert!(b64.starts_with("iVBORw0KGgo"));
        }
    }
}
