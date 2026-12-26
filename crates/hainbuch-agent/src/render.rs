//! Zero-GPU Pure-Rust Headless 3D CAD Software Renderer & PNG/Base64 Encoder.
//! Allows multimodal AI agents (MCP / CLI / Docker / CI) to visually inspect B-Rep solids
//! across single, quad-engineering, and true OpenCASCADE half-section views with zero GPU dependency.
//!
//! Features:
//! - Pure-Rust RFC 1950/1951 LZ77 + Fixed-Huffman DEFLATE PNG encoder with PNG Sub scanline filter.
//! - Complete printable ASCII 5x7 bitmap font (digits, uppercase A-Z, punctuation).
//! - 2x Super-Sampled Anti-Aliasing (SSAA) with 2x2 box-filter downsampling.
//! - Optional visible Face ID visual annotation badges (`F1`, `F2`, ...) for multimodal vision agents.

use glam::{Mat4, Vec3, Vec4};
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
use std::collections::HashMap;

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

/// Rendering options for headless CAD PNG generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RenderOptions {
    /// Enable 2x Super-Sampled Anti-Aliasing (renders 3D geometry at 2x resolution and box-filters 2x2).
    pub ssaa: bool,
    /// Project visible face centroids and draw compact `F<id>` badges directly onto the image.
    pub annotate_ids: bool,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            ssaa: true,
            annotate_ids: false,
        }
    }
}

struct FrameBuffer {
    width: usize,
    height: usize,
    rgb: Vec<u8>,
    depth: Vec<f32>,
    face_ids: Vec<u32>,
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
            face_ids: vec![0u32; width * height],
        }
    }

    #[inline]
    fn set_pixel_with_face(&mut self, x: usize, y: usize, z: f32, col: [u8; 3], fid: u32) {
        if x >= self.width || y >= self.height {
            return;
        }
        let i = y * self.width + x;
        if z <= self.depth[i] {
            self.depth[i] = z;
            if fid != 0 {
                self.face_ids[i] = fid;
            }
            let p = i * 3;
            self.rgb[p] = col[0];
            self.rgb[p + 1] = col[1];
            self.rgb[p + 2] = col[2];
        }
    }

    #[inline]
    fn set_pixel(&mut self, x: usize, y: usize, z: f32, col: [u8; 3]) {
        self.set_pixel_with_face(x, y, z, col, 0);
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

    fn fill_rect(&mut self, x0: usize, y0: usize, w: usize, h: usize, col: [u8; 3]) {
        let x1 = (x0 + w).min(self.width);
        let y1 = (y0 + h).min(self.height);
        for y in y0..y1 {
            for x in x0..x1 {
                self.put_overlay(x, y, col);
            }
        }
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

    /// 2x2 box-filter downsample from a `(2*dst_w) x (2*dst_h)` super-sampled framebuffer.
    fn downsample_2x(&self) -> Self {
        let dst_w = self.width / 2;
        let dst_h = self.height / 2;
        let mut rgb = vec![0u8; dst_w * dst_h * 3];
        let mut depth = vec![f32::INFINITY; dst_w * dst_h];
        let mut face_ids = vec![0u32; dst_w * dst_h];

        for dy in 0..dst_h {
            let sy0 = dy * 2;
            let sy1 = sy0 + 1;
            for dx in 0..dst_w {
                let sx0 = dx * 2;
                let sx1 = sx0 + 1;

                let i00 = sy0 * self.width + sx0;
                let i10 = sy0 * self.width + sx1;
                let i01 = sy1 * self.width + sx0;
                let i11 = sy1 * self.width + sx1;

                let mut r = 0u32;
                let mut g = 0u32;
                let mut b = 0u32;
                let mut best_z = f32::INFINITY;
                let mut best_fid = 0u32;
                for i in [i00, i10, i01, i11] {
                    let p = i * 3;
                    r += self.rgb[p] as u32;
                    g += self.rgb[p + 1] as u32;
                    b += self.rgb[p + 2] as u32;
                    let zi = self.depth[i];
                    if zi < best_z {
                        best_z = zi;
                        best_fid = self.face_ids[i];
                    }
                }

                let di = dy * dst_w + dx;
                let dp = di * 3;
                rgb[dp] = ((r + 2) >> 2) as u8;
                rgb[dp + 1] = ((g + 2) >> 2) as u8;
                rgb[dp + 2] = ((b + 2) >> 2) as u8;
                depth[di] = best_z;
                face_ids[di] = best_fid;
            }
        }

        Self {
            width: dst_w,
            height: dst_h,
            rgb,
            depth,
            face_ids,
        }
    }
}

/// Overlay item collected during 3D rendering and drawn crisply at 1x output resolution.
struct PaneOverlay {
    vx: usize,
    vy: usize,
    vw: usize,
    vh: usize,
    label: String,
    empty: bool,
    view: Mat4,
    badges: Vec<FaceBadge>,
}

struct FaceBadge {
    face_id: u32,
    sx: usize,
    sy: usize,
    is_cylindrical: bool,
}

/// Detailed output of a headless PNG render including section-cut fallback status.
#[derive(Debug, Clone)]
pub struct RenderResult {
    pub png_bytes: Vec<u8>,
    pub section_fallback: bool,
}

/// Renders the part into a PNG byte buffer according to `preset` at `width x height`
/// using default [`RenderOptions`] (`ssaa: true`, `annotate_ids: false`).
pub fn render_part_png(
    solid: Option<&BrepSolid>,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    base_color: [f32; 3],
    preset: RenderViewPreset,
    width: u32,
    height: u32,
) -> Vec<u8> {
    render_part_png_with_options(
        solid,
        mesh,
        mass_props,
        base_color,
        preset,
        width,
        height,
        RenderOptions::default(),
    )
}

/// Renders the part into a compressed PNG byte buffer with configurable SSAA and Face ID annotations.
#[allow(clippy::too_many_arguments)]
pub fn render_part_png_with_options(
    solid: Option<&BrepSolid>,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    base_color: [f32; 3],
    preset: RenderViewPreset,
    width: u32,
    height: u32,
    options: RenderOptions,
) -> Vec<u8> {
    render_part_png_detailed(
        solid, mesh, mass_props, base_color, preset, width, height, options,
    )
    .png_bytes
}

/// Renders the part into a compressed PNG byte buffer and reports whether a requested
/// section cut fell back to the unsectioned mesh.
#[allow(clippy::too_many_arguments)]
pub fn render_part_png_detailed(
    solid: Option<&BrepSolid>,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    base_color: [f32; 3],
    preset: RenderViewPreset,
    width: u32,
    height: u32,
    options: RenderOptions,
) -> RenderResult {
    let w = (width as usize).clamp(160, 2048);
    let h = (height as usize).clamp(120, 2048);
    let ss: usize = if options.ssaa { 2 } else { 1 };
    let mut fb_hi = FrameBuffer::new(w * ss, h * ss);
    let mut overlays: Vec<PaneOverlay> = Vec::new();
    let mut quad_dividers: Option<(usize, usize)> = None;
    let mut section_fallback = false;

    match preset {
        RenderViewPreset::Quad => {
            let hw = w / 2;
            let hh = h / 2;
            quad_dividers = Some((hw, hh));
            let panes = [
                (
                    0,
                    0,
                    hw,
                    hh,
                    Vec3::new(1.0, 0.78, 1.0).normalize(),
                    Vec3::Y,
                    "ISOMETRISCH",
                ),
                (hw, 0, w - hw, hh, Vec3::Z, Vec3::Y, "VORNE (+Z)"),
                (0, hh, hw, h - hh, Vec3::Y, -Vec3::Z, "OBEN (+Y)"),
                (hw, hh, w - hw, h - hh, Vec3::X, Vec3::Y, "RECHTS (+X)"),
            ];
            for (vx, vy, vw, vh, dir, up, title) in panes {
                let ov = render_pane_geometry(
                    &mut fb_hi,
                    vx,
                    vy,
                    vw,
                    vh,
                    ss,
                    mesh,
                    mass_props,
                    base_color,
                    dir,
                    up,
                    title,
                    &[],
                    options.annotate_ids,
                );
                overlays.push(ov);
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
            let mut rendered_section = false;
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
                                    .abs()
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
                    let mut cut_mass_props = *mass_props;
                    if !cut_mesh.positions.is_empty() {
                        let mut cmin = [f64::INFINITY; 3];
                        let mut cmax = [f64::NEG_INFINITY; 3];
                        for p in &cut_mesh.positions {
                            if p[0].is_finite() && p[1].is_finite() && p[2].is_finite() {
                                for k in 0..3 {
                                    cmin[k] = cmin[k].min(p[k] as f64);
                                    cmax[k] = cmax[k].max(p[k] as f64);
                                }
                            }
                        }
                        if cmin[0].is_finite() && cmax[0].is_finite() {
                            cut_mass_props.bbox_min = cmin;
                            cut_mass_props.bbox_max = cmax;
                        }
                    }
                    let ov = render_pane_geometry(
                        &mut fb_hi,
                        0,
                        0,
                        w,
                        h,
                        ss,
                        &cut_mesh,
                        &cut_mass_props,
                        base_color,
                        dir,
                        Vec3::Y,
                        title,
                        &cap_ids,
                        options.annotate_ids,
                    );
                    overlays.push(ov);
                    rendered_section = true;
                }
            }
            if !rendered_section {
                section_fallback = true;
                let fallback_title = format!("{title} [FALLBACK]");
                let ov = render_pane_geometry(
                    &mut fb_hi,
                    0,
                    0,
                    w,
                    h,
                    ss,
                    mesh,
                    mass_props,
                    base_color,
                    dir,
                    Vec3::Y,
                    &fallback_title,
                    &[],
                    options.annotate_ids,
                );
                overlays.push(ov);
            }
        }
        other => {
            let (dir, up, title) = match other {
                RenderViewPreset::Iso => (
                    Vec3::new(1.0, 0.78, 1.0).normalize(),
                    Vec3::Y,
                    "ISOMETRISCH",
                ),
                RenderViewPreset::Front => (Vec3::Z, Vec3::Y, "VORNE (+Z)"),
                RenderViewPreset::Back => (-Vec3::Z, Vec3::Y, "HINTEN (-Z)"),
                RenderViewPreset::Top => (Vec3::Y, -Vec3::Z, "OBEN (+Y)"),
                RenderViewPreset::Bottom => (-Vec3::Y, Vec3::Z, "UNTEN (-Y)"),
                RenderViewPreset::Right => (Vec3::X, Vec3::Y, "RECHTS (+X)"),
                RenderViewPreset::Left => (-Vec3::X, Vec3::Y, "LINKS (-X)"),
                _ => (
                    Vec3::new(1.0, 0.78, 1.0).normalize(),
                    Vec3::Y,
                    "ISOMETRISCH",
                ),
            };
            let ov = render_pane_geometry(
                &mut fb_hi,
                0,
                0,
                w,
                h,
                ss,
                mesh,
                mass_props,
                base_color,
                dir,
                up,
                title,
                &[],
                options.annotate_ids,
            );
            overlays.push(ov);
        }
    }

    // Downsample 2x2 if SSAA enabled, then draw crisp 1x HUD overlays, borders, triad & Face ID badges
    let mut fb = if ss == 2 {
        fb_hi.downsample_2x()
    } else {
        fb_hi
    };

    for ov in &overlays {
        fb.draw_rect_border(ov.vx, ov.vy, ov.vw, ov.vh, [190, 198, 210]);
        fb.draw_text(ov.vx + 10, ov.vy + 8, &ov.label, [34, 44, 62], 2);
        if ov.empty {
            fb.draw_text(
                ov.vx + 10,
                ov.vy + 30,
                "LEER (KEIN KOERPER)",
                [180, 32, 36],
                2,
            );
            continue;
        }

        // Draw compact Face ID badges (`F1`, `F2`, ...) for multimodal vision agents
        if options.annotate_ids {
            draw_face_badges(&mut fb, ov);
        }

        // Mini RGB XYZ orientation triad bottom-left of each pane
        let tx = (ov.vx + 22) as i32;
        let ty = (ov.vy + ov.vh.saturating_sub(22)) as i32;
        for (ax, col) in [
            (Vec3::X, [209, 24, 32]),
            (Vec3::Y, [24, 152, 64]),
            (Vec3::Z, [26, 98, 214]),
        ] {
            let v_ax = (ov.view * Vec4::new(ax.x, ax.y, ax.z, 0.0)).truncate();
            let ex = tx + (v_ax.x * 15.0).round() as i32;
            let ey = ty - (v_ax.y * 15.0).round() as i32;
            fb.draw_line_2d_overlay(tx, ty, ex, ey, col);
        }
    }

    if let Some((hw, hh)) = quad_dividers {
        for y in 0..h {
            fb.put_overlay(hw, y, [170, 178, 192]);
        }
        for x in 0..w {
            fb.put_overlay(x, hh, [170, 178, 192]);
        }
    }

    RenderResult {
        png_bytes: encode_png_rgb(w as u32, h as u32, &fb.rgb),
        section_fallback,
    }
}

fn draw_face_badges(fb: &mut FrameBuffer, ov: &PaneOverlay) {
    let mut placed: Vec<(usize, usize, usize, usize)> = Vec::new();
    let max_badges = 24usize;
    let margin_top = ov.vy + 26; // keep clear of pane title
    let margin_bottom = ov.vy + ov.vh.saturating_sub(14);
    let margin_left = ov.vx + 4;
    let margin_right = ov.vx + ov.vw.saturating_sub(4);

    for badge in &ov.badges {
        if placed.len() >= max_badges {
            break;
        }
        let text = format!("F{}", badge.face_id);
        let text_w = text.len() * 6 - 1;
        let box_w = text_w + 4;
        let box_h = 11usize;

        if margin_right <= margin_left + box_w || margin_bottom <= margin_top + box_h {
            continue;
        }

        let x0 = badge
            .sx
            .saturating_sub(box_w / 2)
            .clamp(margin_left, margin_right - box_w);
        let y0 = badge
            .sy
            .saturating_sub(box_h / 2)
            .clamp(margin_top, margin_bottom - box_h);
        let x1 = x0 + box_w;
        let y1 = y0 + box_h;

        // Avoid overlapping previously placed higher-priority badges
        let overlaps = placed.iter().any(|&(px0, py0, px1, py1)| {
            x0 < px1 + 2 && x1 + 2 > px0 && y0 < py1 + 2 && y1 + 2 > py0
        });
        if overlaps {
            continue;
        }

        let bg = if badge.is_cylindrical {
            [156, 42, 32]
        } else {
            [22, 34, 56]
        };
        let border = if badge.is_cylindrical {
            [255, 196, 120]
        } else {
            [250, 210, 80]
        };
        fb.fill_rect(x0, y0, box_w, box_h, bg);
        fb.draw_rect_border(x0, y0, box_w, box_h, border);
        fb.draw_text(x0 + 2, y0 + 2, &text, [255, 255, 255], 1);
        placed.push((x0, y0, x1, y1));
    }
}

#[allow(clippy::too_many_arguments)]
fn render_pane_geometry(
    fb: &mut FrameBuffer,
    vx_1x: usize,
    vy_1x: usize,
    vw_1x: usize,
    vh_1x: usize,
    ss: usize,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    base_color: [f32; 3],
    eye_dir: Vec3,
    up_hint: Vec3,
    label: &str,
    cap_face_ids: &[u32],
    collect_badges: bool,
) -> PaneOverlay {
    let vx = vx_1x * ss;
    let vy = vy_1x * ss;
    let vw = vw_1x * ss;
    let vh = vh_1x * ss;

    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        return PaneOverlay {
            vx: vx_1x,
            vy: vy_1x,
            vw: vw_1x,
            vh: vh_1x,
            label: label.to_string(),
            empty: true,
            view: Mat4::IDENTITY,
            badges: Vec::new(),
        };
    }

    // Compute floating-origin anchor & bounding diagonal in f64 (matching Desktop FloatingOriginFrame)
    // AND read lossless C++-pre-shifted `mesh.local_positions` / `mesh.local_edge_positions` relative
    // to `mesh.origin_offset_mm` so even a 1 um detail at 100,000,000 mm suffers ZERO f32 quantization!
    let (bmin_f64, bmax_f64) = {
        let mp_ok = mass_props.bbox_min.iter().all(|v| v.is_finite())
            && mass_props.bbox_max.iter().all(|v| v.is_finite())
            && mass_props.bbox_max[0] >= mass_props.bbox_min[0]
            && mass_props.bbox_max[1] >= mass_props.bbox_min[1]
            && mass_props.bbox_max[2] >= mass_props.bbox_min[2];
        if mp_ok {
            (mass_props.bbox_min, mass_props.bbox_max)
        } else {
            let mut mn = [f64::INFINITY; 3];
            let mut mx = [f64::NEG_INFINITY; 3];
            for idx in 0..mesh.positions.len() {
                if let Some(p) = mesh.world_position_f64(idx) {
                    if p.iter().all(|v| v.is_finite()) {
                        for k in 0..3 {
                            mn[k] = mn[k].min(p[k]);
                            mx[k] = mx[k].max(p[k]);
                        }
                    }
                }
            }
            if mn[0].is_finite() {
                (mn, mx)
            } else {
                ([-1.0, -1.0, -1.0], [1.0, 1.0, 1.0])
            }
        }
    };
    let origin_shift_f64 = [
        0.5 * (bmin_f64[0] + bmax_f64[0]),
        0.5 * (bmin_f64[1] + bmax_f64[1]),
        0.5 * (bmin_f64[2] + bmax_f64[2]),
    ];
    let diag_f64 = ((bmax_f64[0] - bmin_f64[0]).powi(2)
        + (bmax_f64[1] - bmin_f64[1]).powi(2)
        + (bmax_f64[2] - bmin_f64[2]).powi(2))
    .sqrt()
    .max(1.0);
    let diag = diag_f64 as f32;
    let dist = (diag_f64 * 2.2) as f32;
    let eye_dir_norm = eye_dir.normalize_or_zero();
    let eye_dir_safe = if eye_dir_norm.length_squared() > 1e-8 {
        eye_dir_norm
    } else {
        Vec3::new(1.0, 1.0, 1.0).normalize()
    };
    // Camera-relative view matrix centered at Vec3::ZERO (zero world-origin subtraction loss!)
    let eye_rel = eye_dir_safe * dist;
    let view = glam::camera::rh::view::look_at_mat4(eye_rel, Vec3::ZERO, up_hint);
    let to_rel_f64 = |p: [f64; 3]| -> Vec3 {
        Vec3::new(
            (p[0] - origin_shift_f64[0]) as f32,
            (p[1] - origin_shift_f64[1]) as f32,
            (p[2] - origin_shift_f64[2]) as f32,
        )
    };
    let vert_rel = |idx: usize| -> Vec3 {
        mesh.position_relative_to_f64(idx, origin_shift_f64)
            .map(Vec3::from_array)
            .unwrap_or(Vec3::NAN)
    };
    let edge_rel = |idx: usize| -> Vec3 {
        mesh.edge_position_relative_to_f64(idx, origin_shift_f64)
            .map(Vec3::from_array)
            .unwrap_or(Vec3::NAN)
    };

    // Compute tight orthographic bounds from all finite mesh vertices in floating-origin camera space
    let mut min_cx = f32::INFINITY;
    let mut max_cx = f32::NEG_INFINITY;
    let mut min_cy = f32::INFINITY;
    let mut max_cy = f32::NEG_INFINITY;
    let mut min_cz = f32::INFINITY;
    let mut max_cz = f32::NEG_INFINITY;
    for idx in 0..mesh.positions.len() {
        let pr = vert_rel(idx);
        if !pr.is_finite() {
            continue;
        }
        let q = view.transform_point3(pr);
        if !q.is_finite() {
            continue;
        }
        min_cx = min_cx.min(q.x);
        max_cx = max_cx.max(q.x);
        min_cy = min_cy.min(q.y);
        max_cy = max_cy.max(q.y);
        min_cz = min_cz.min(q.z);
        max_cz = max_cz.max(q.z);
    }
    if !min_cx.is_finite() || !max_cx.is_finite() {
        min_cx = -diag * 0.5;
        max_cx = diag * 0.5;
        min_cy = -diag * 0.5;
        max_cy = diag * 0.5;
        min_cz = -dist - diag;
        max_cz = -dist + diag;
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
    let proj = glam::camera::rh::proj::directx::orthographic(
        mid_cx - half_w,
        mid_cx + half_w,
        mid_cy - half_h,
        mid_cy + half_h,
        near,
        far,
    );
    let vp = proj * view;

    let project = |p_rel: Vec3| -> Vec3 {
        let c = vp * Vec4::new(p_rel.x, p_rel.y, p_rel.z, 1.0);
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
    let view_dir = eye_dir_safe;
    let half_key = (key_dir + view_dir).normalize();

    let min_px = vx as i32;
    let max_px = (vx + vw).saturating_sub(1) as i32;
    let min_py = vy as i32;
    let max_py = (vy + vh).saturating_sub(1) as i32;

    // 1. Rasterize shaded B-Rep triangles with exact Z-buffer and per-pixel face IDs
    for tri in mesh.indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if i0 >= mesh.positions.len()
            || i1 >= mesh.positions.len()
            || i2 >= mesh.positions.len()
            || i0 >= mesh.normals.len()
            || i1 >= mesh.normals.len()
            || i2 >= mesh.normals.len()
        {
            continue;
        }
        let p0 = vert_rel(i0);
        let p1 = vert_rel(i1);
        let p2 = vert_rel(i2);
        let n0 = Vec3::from_array(mesh.normals[i0]).normalize_or_zero();
        let n1 = Vec3::from_array(mesh.normals[i1]).normalize_or_zero();
        let n2 = Vec3::from_array(mesh.normals[i2]).normalize_or_zero();

        let s0 = project(p0);
        let s1 = project(p1);
        let s2 = project(p2);
        if !s0.is_finite() || !s1.is_finite() || !s2.is_finite() {
            continue;
        }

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

                let lit = (albedo
                    * (hemi + Vec3::splat(d_key * 0.66 + d_fill * 0.28 + d_rim * 0.14))
                    + Vec3::splat(spec))
                .clamp(Vec3::ZERO, Vec3::ONE);
                fb.set_pixel_with_face(
                    px as usize,
                    py as usize,
                    z,
                    [
                        (lit.x * 255.0) as u8,
                        (lit.y * 255.0) as u8,
                        (lit.z * 255.0) as u8,
                    ],
                    fid,
                );
            }
        }
    }

    // 2. Crisp depth-tested B-Rep silhouette & crease edges (clipped to viewport to prevent huge step counts)
    let edge_col = [22, 28, 38];
    let max_edge_steps = ((vw + vh) as i32).max(1).saturating_mul(2);
    let n_edge_segs = mesh.edge_positions.len() / 2;
    for seg_i in 0..n_edge_segs {
        let a = project(edge_rel(seg_i * 2));
        let b = project(edge_rel(seg_i * 2 + 1));
        let Some((ca, cb)) = clip_segment_2d(
            a,
            b,
            min_px as f32 - 1.0,
            max_px as f32 + 1.0,
            min_py as f32 - 1.0,
            max_py as f32 + 1.0,
        ) else {
            continue;
        };
        let span = (ca.x - cb.x).abs().max((ca.y - cb.y).abs());
        if !span.is_finite() {
            continue;
        }
        let steps = (span.ceil() as i32).clamp(1, max_edge_steps);
        for st in 0..=steps {
            let t = st as f32 / steps as f32;
            let x = (ca.x + (cb.x - ca.x) * t).round() as i32;
            let y = (ca.y + (cb.y - ca.y) * t).round() as i32;
            let z = ca.z + (cb.z - ca.z) * t - 0.0004;
            if x >= min_px && x <= max_px && y >= min_py && y <= max_py {
                fb.set_pixel(x as usize, y as usize, z, edge_col);
                if ss > 1 {
                    // 2px wide edge at 2x SSAA yields a crisp 1px antialiased line after 2x2 downsample
                    if x < max_px {
                        fb.set_pixel((x + 1) as usize, y as usize, z, edge_col);
                    }
                    if y < max_py {
                        fb.set_pixel(x as usize, (y + 1) as usize, z, edge_col);
                    }
                }
            }
        }
    }

    // 3. Collect visible face badge coordinates from actual visible pixels + projected face centroids
    let mut badges = Vec::new();
    if collect_badges {
        let mut vis_accum: HashMap<u32, (u64, u64, u64)> = HashMap::new();
        for py in vy..(vy + vh) {
            let row_off = py * fb.width;
            for px in vx..(vx + vw) {
                let fid = fb.face_ids[row_off + px];
                if fid != 0 {
                    let e = vis_accum.entry(fid).or_insert((0, 0, 0));
                    e.0 += px as u64;
                    e.1 += py as u64;
                    e.2 += 1;
                }
            }
        }

        let min_visible_pixels = (16 * ss * ss) as u64;
        let mut candidates: Vec<(u64, FaceBadge)> = Vec::new();
        for f in &mesh.faces {
            let Some(&(sum_x, sum_y, count)) = vis_accum.get(&f.id) else {
                continue;
            };
            if count < min_visible_pixels {
                continue;
            }
            // Prefer exact projected 3D face centroid (in lossless f64) if it lands directly on that visible face;
            // otherwise fall back to the visible-pixel screen centroid (handles rings, bores & concave faces).
            let proj_c = project(to_rel_f64(f.centroid_world_f64()));
            let px_c = proj_c.x.round() as i32;
            let py_c = proj_c.y.round() as i32;
            let centroid_on_face = px_c >= min_px
                && px_c <= max_px
                && py_c >= min_py
                && py_c <= max_py
                && fb.face_ids[(py_c as usize) * fb.width + (px_c as usize)] == f.id;

            let (sx_hi, sy_hi) = if centroid_on_face {
                (px_c as usize, py_c as usize)
            } else {
                ((sum_x / count) as usize, (sum_y / count) as usize)
            };
            candidates.push((
                count,
                FaceBadge {
                    face_id: f.id,
                    sx: sx_hi / ss,
                    sy: sy_hi / ss,
                    is_cylindrical: f.is_cylindrical,
                },
            ));
        }
        // Largest visible faces take priority when placing non-overlapping badges
        candidates.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| a.1.face_id.cmp(&b.1.face_id)));
        badges = candidates.into_iter().map(|(_, b)| b).collect();
    }

    PaneOverlay {
        vx: vx_1x,
        vy: vy_1x,
        vw: vw_1x,
        vh: vh_1x,
        label: label.to_string(),
        empty: false,
        view,
        badges,
    }
}

#[inline]
fn edge_fn(ax: f32, ay: f32, bx: f32, by: f32, cx: f32, cy: f32) -> f32 {
    (cx - ax) * (by - ay) - (cy - ay) * (bx - ax)
}

/// Liang-Barsky 2D viewport clip in f64 with linear Z interpolation.
/// Rejects non-finite endpoints and guarantees clipped endpoints lie inside the pane bounds.
fn clip_segment_2d(
    a: Vec3,
    b: Vec3,
    min_x: f32,
    max_x: f32,
    min_y: f32,
    max_y: f32,
) -> Option<(Vec3, Vec3)> {
    if !a.is_finite() || !b.is_finite() {
        return None;
    }
    let ax = a.x as f64;
    let ay = a.y as f64;
    let az = a.z as f64;
    let dx = b.x as f64 - ax;
    let dy = b.y as f64 - ay;
    let dz = b.z as f64 - az;
    let mut t0 = 0.0f64;
    let mut t1 = 1.0f64;
    let checks = [
        (-dx, ax - min_x as f64),
        (dx, max_x as f64 - ax),
        (-dy, ay - min_y as f64),
        (dy, max_y as f64 - ay),
    ];
    for (p, q) in checks {
        if p.abs() < 1e-12 {
            if q < 0.0 {
                return None;
            }
        } else {
            let r = q / p;
            if p < 0.0 {
                if r > t1 {
                    return None;
                }
                if r > t0 {
                    t0 = r;
                }
            } else {
                if r < t0 {
                    return None;
                }
                if r < t1 {
                    t1 = r;
                }
            }
        }
    }
    let ca = Vec3::new(
        (ax + dx * t0) as f32,
        (ay + dy * t0) as f32,
        (az + dz * t0) as f32,
    );
    let cb = Vec3::new(
        (ax + dx * t1) as f32,
        (ay + dy * t1) as f32,
        (az + dz * t1) as f32,
    );
    if !ca.is_finite() || !cb.is_finite() {
        return None;
    }
    Some((ca, cb))
}

// =============================================================================
// Pure-Rust RFC 1950 / RFC 1951 Zlib + Fixed-Huffman LZ77 DEFLATE PNG Encoder
// =============================================================================

struct BitWriter {
    out: Vec<u8>,
    buf: u64,
    nbits: u32,
}

impl BitWriter {
    fn new(cap: usize) -> Self {
        Self {
            out: Vec::with_capacity(cap),
            buf: 0,
            nbits: 0,
        }
    }

    #[inline]
    fn write_bits_lsb(&mut self, val: u32, count: u32) {
        self.buf |= (val as u64) << self.nbits;
        self.nbits += count;
        while self.nbits >= 8 {
            self.out.push((self.buf & 0xFF) as u8);
            self.buf >>= 8;
            self.nbits -= 8;
        }
    }

    #[inline]
    fn write_bits_msb(&mut self, val: u32, count: u32) {
        let rev = val.reverse_bits() >> (32 - count);
        self.write_bits_lsb(rev, count);
    }

    #[inline]
    fn write_fixed_litlen(&mut self, sym: u16) {
        match sym {
            0..=143 => self.write_bits_msb(0x30 + sym as u32, 8),
            144..=255 => self.write_bits_msb(0x190 + (sym - 144) as u32, 9),
            256..=279 => self.write_bits_msb((sym - 256) as u32, 7),
            280..=287 => self.write_bits_msb(0xC0 + (sym - 280) as u32, 8),
            _ => unreachable!("invalid DEFLATE lit/len symbol {sym}"),
        }
    }

    fn finish(mut self) -> Vec<u8> {
        if self.nbits > 0 {
            self.out.push((self.buf & 0xFF) as u8);
        }
        self.out
    }
}

/// RFC 1951 length code table: `(base_len, extra_bits)` for symbols 257..=285.
const LEN_TABLE: [(u16, u32); 29] = [
    (3, 0),
    (4, 0),
    (5, 0),
    (6, 0),
    (7, 0),
    (8, 0),
    (9, 0),
    (10, 0),
    (11, 1),
    (13, 1),
    (15, 1),
    (17, 1),
    (19, 2),
    (23, 2),
    (27, 2),
    (31, 2),
    (35, 3),
    (43, 3),
    (51, 3),
    (59, 3),
    (67, 4),
    (83, 4),
    (99, 4),
    (115, 4),
    (131, 5),
    (163, 5),
    (195, 5),
    (227, 5),
    (258, 0),
];

/// RFC 1951 distance code table: `(base_dist, extra_bits)` for codes 0..=29.
const DIST_TABLE: [(u16, u32); 30] = [
    (1, 0),
    (2, 0),
    (3, 0),
    (4, 0),
    (5, 1),
    (7, 1),
    (9, 2),
    (13, 2),
    (17, 3),
    (25, 3),
    (33, 4),
    (49, 4),
    (65, 5),
    (97, 5),
    (129, 6),
    (193, 6),
    (257, 7),
    (385, 7),
    (513, 8),
    (769, 8),
    (1025, 9),
    (1537, 9),
    (2049, 10),
    (3073, 10),
    (4097, 11),
    (6145, 11),
    (8193, 12),
    (12289, 12),
    (16385, 13),
    (24577, 13),
];

#[inline]
fn encode_length(bw: &mut BitWriter, len: usize) {
    debug_assert!((3..=258).contains(&len));
    let l = len as u16;
    if l == 258 {
        bw.write_fixed_litlen(285);
        return;
    }
    // Find largest entry with base <= l
    let mut code = 0usize;
    while code + 1 < 28 && LEN_TABLE[code + 1].0 <= l {
        code += 1;
    }
    let (base, extra) = LEN_TABLE[code];
    bw.write_fixed_litlen(257 + code as u16);
    if extra > 0 {
        bw.write_bits_lsb((l - base) as u32, extra);
    }
}

#[inline]
fn encode_distance(bw: &mut BitWriter, dist: usize) {
    debug_assert!((1..=32768).contains(&dist));
    let d = dist as u16;
    // Binary search in 30-entry sorted DIST_TABLE
    let mut lo = 0usize;
    let mut hi = DIST_TABLE.len();
    while lo + 1 < hi {
        let mid = (lo + hi) / 2;
        if DIST_TABLE[mid].0 <= d {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let (base, extra) = DIST_TABLE[lo];
    bw.write_bits_msb(lo as u32, 5);
    if extra > 0 {
        bw.write_bits_lsb((d - base) as u32, extra);
    }
}

#[inline]
fn hash3(data: &[u8], pos: usize) -> usize {
    let v =
        (data[pos] as usize) | ((data[pos + 1] as usize) << 8) | ((data[pos + 2] as usize) << 16);
    ((v.wrapping_mul(0x1E35_A7BD)) >> 17) & 0x7FFF
}

/// Compresses `data` into a standard RFC 1950 zlib stream using RFC 1951 LZ77 + Fixed-Huffman DEFLATE.
fn zlib_compress_fixed_huffman(data: &[u8]) -> Vec<u8> {
    const WINDOW_SIZE: usize = 32768;
    const WINDOW_MASK: usize = WINDOW_SIZE - 1;
    const HASH_SIZE: usize = 32768;
    const MAX_CHAIN: usize = 32;
    const MIN_MATCH: usize = 3;
    const MAX_MATCH: usize = 258;

    let mut bw = BitWriter::new(data.len() / 4 + 32);
    // Single final block with BTYPE = 01 (Fixed Huffman)
    bw.write_bits_lsb(1, 1); // BFINAL = 1
    bw.write_bits_lsb(1, 2); // BTYPE = 01

    let len = data.len();
    let mut head = vec![u32::MAX; HASH_SIZE];
    let mut prev = vec![u32::MAX; WINDOW_SIZE];

    let mut pos = 0usize;
    while pos < len {
        let mut best_len = 0usize;
        let mut best_dist = 0usize;

        if pos + MIN_MATCH <= len {
            let h = hash3(data, pos);
            let mut cur = head[h];
            prev[pos & WINDOW_MASK] = cur;
            head[h] = pos as u32;

            let max_len = (len - pos).min(MAX_MATCH);
            let mut chain = 0usize;
            while cur != u32::MAX && chain < MAX_CHAIN {
                let cpos = cur as usize;
                let dist = pos - cpos;
                if dist == 0 || dist > WINDOW_SIZE {
                    break;
                }
                // Quick reject using current best_len tail byte before scanning from start
                if best_len == 0
                    || (best_len < max_len && data[cpos + best_len] == data[pos + best_len])
                {
                    let mut mlen = 0usize;
                    while mlen < max_len && data[cpos + mlen] == data[pos + mlen] {
                        mlen += 1;
                    }
                    if mlen >= MIN_MATCH && mlen > best_len {
                        best_len = mlen;
                        best_dist = dist;
                        if best_len == max_len {
                            break;
                        }
                    }
                }
                let next = prev[cpos & WINDOW_MASK];
                if next >= cur {
                    break;
                }
                cur = next;
                chain += 1;
            }
        }

        if best_len >= MIN_MATCH {
            encode_length(&mut bw, best_len);
            encode_distance(&mut bw, best_dist);
            // Insert skipped positions into hash table (capped to keep long zero runs O(1))
            let insert_limit = best_len.min(32);
            for step in 1..insert_limit {
                let p = pos + step;
                if p + MIN_MATCH <= len {
                    let h = hash3(data, p);
                    prev[p & WINDOW_MASK] = head[h];
                    head[h] = p as u32;
                }
            }
            pos += best_len;
        } else {
            bw.write_fixed_litlen(data[pos] as u16);
            pos += 1;
        }
    }

    // End-of-block symbol (256)
    bw.write_fixed_litlen(256);
    let deflate = bw.finish();

    let mut zlib = Vec::with_capacity(deflate.len() + 6);
    zlib.push(0x78); // CM=8 (DEFLATE), CINFO=7 (32K window)
    zlib.push(0x9C); // FLEVEL=2 (default), FCHECK: (0x78*256 + 0x9C) % 31 == 0
    zlib.extend_from_slice(&deflate);
    let adler = adler32(data);
    zlib.extend_from_slice(&adler.to_be_bytes());
    zlib
}

/// Pure-Rust zero-dependency RFC-compliant PNG encoder (RGB8, PNG Sub filter type 1 +
/// RFC 1951 LZ77 Fixed-Huffman DEFLATE compression).
pub fn encode_png_rgb(width: u32, height: u32, rgb: &[u8]) -> Vec<u8> {
    let stride = width as usize * 3;
    let mut raw = Vec::with_capacity((stride + 1) * height as usize);
    for y in 0..height as usize {
        raw.push(1); // PNG Filter Type 1: Sub (byte[x] - byte[x - bpp])
        let row = &rgb[y * stride..(y + 1) * stride];
        for i in 0..stride {
            let left = if i >= 3 { row[i - 3] } else { 0 };
            raw.push(row[i].wrapping_sub(left));
        }
    }

    let zlib = zlib_compress_fixed_huffman(&raw);

    let mut out = Vec::with_capacity(zlib.len() + 64);
    out.extend_from_slice(&[137, 80, 78, 71, 13, 10, 26, 10]);

    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&width.to_be_bytes());
    ihdr.extend_from_slice(&height.to_be_bytes());
    ihdr.push(8); // bit depth
    ihdr.push(2); // color type 2 = Truecolor RGB
    ihdr.push(0); // compression method 0 (DEFLATE)
    ihdr.push(0); // filter method 0 (adaptive)
    ihdr.push(0); // interlace method 0 (none)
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

/// Complete printable ASCII 5x7 bitmap font (digits `0-9`, uppercase `A-Z`, and engineering punctuation).
fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch {
        // Digits 0-9
        '0' => [
            0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110,
        ],
        '1' => [
            0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110,
        ],
        '2' => [
            0b01110, 0b10001, 0b00001, 0b00110, 0b01000, 0b10000, 0b11111,
        ],
        '3' => [
            0b01110, 0b10001, 0b00001, 0b00110, 0b00001, 0b10001, 0b01110,
        ],
        '4' => [
            0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010,
        ],
        '5' => [
            0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110,
        ],
        '6' => [
            0b00110, 0b01000, 0b10000, 0b11110, 0b10001, 0b10001, 0b01110,
        ],
        '7' => [
            0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000,
        ],
        '8' => [
            0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110,
        ],
        '9' => [
            0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00010, 0b01100,
        ],
        // Uppercase A-Z
        'A' => [
            0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001,
        ],
        'B' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110,
        ],
        'C' => [
            0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110,
        ],
        'D' => [
            0b11100, 0b10010, 0b10001, 0b10001, 0b10001, 0b10010, 0b11100,
        ],
        'E' => [
            0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111,
        ],
        'F' => [
            0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000,
        ],
        'G' => [
            0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01110,
        ],
        'H' => [
            0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001,
        ],
        'I' => [
            0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110,
        ],
        'J' => [
            0b00111, 0b00010, 0b00010, 0b00010, 0b10010, 0b10010, 0b01100,
        ],
        'K' => [
            0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001,
        ],
        'L' => [
            0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111,
        ],
        'M' => [
            0b10001, 0b11011, 0b10101, 0b10001, 0b10001, 0b10001, 0b10001,
        ],
        'N' => [
            0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001,
        ],
        'O' => [
            0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110,
        ],
        'P' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000,
        ],
        'Q' => [
            0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101,
        ],
        'R' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001,
        ],
        'S' => [
            0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110,
        ],
        'T' => [
            0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100,
        ],
        'U' => [
            0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110,
        ],
        'V' => [
            0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100,
        ],
        'W' => [
            0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b11011, 0b10001,
        ],
        'X' => [
            0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001,
        ],
        'Y' => [
            0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100, 0b00100,
        ],
        'Z' => [
            0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111,
        ],
        // Punctuation & symbols
        '+' => [
            0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000,
        ],
        '-' => [
            0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000,
        ],
        '(' => [
            0b00010, 0b00100, 0b01000, 0b01000, 0b01000, 0b00100, 0b00010,
        ],
        ')' => [
            0b01000, 0b00100, 0b00010, 0b00010, 0b00010, 0b00100, 0b01000,
        ],
        '.' => [
            0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100,
        ],
        ':' => [
            0b00000, 0b01100, 0b01100, 0b00000, 0b01100, 0b01100, 0b00000,
        ],
        ',' => [
            0b00000, 0b00000, 0b00000, 0b00000, 0b00110, 0b00100, 0b01000,
        ],
        '/' => [
            0b00001, 0b00010, 0b00010, 0b00100, 0b01000, 0b01000, 0b10000,
        ],
        '#' => [
            0b01010, 0b11111, 0b01010, 0b01010, 0b11111, 0b01010, 0b00000,
        ],
        '%' => [
            0b11001, 0b11010, 0b00010, 0b00100, 0b01000, 0b01011, 0b10011,
        ],
        '_' => [
            0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b11111,
        ],
        '[' => [
            0b01110, 0b01000, 0b01000, 0b01000, 0b01000, 0b01000, 0b01110,
        ],
        ']' => [
            0b01110, 0b00010, 0b00010, 0b00010, 0b00010, 0b00010, 0b01110,
        ],
        '=' => [
            0b00000, 0b00000, 0b11111, 0b00000, 0b11111, 0b00000, 0b00000,
        ],
        '*' => [
            0b00000, 0b10101, 0b01110, 0b11111, 0b01110, 0b10101, 0b00000,
        ],
        '!' => [
            0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00000, 0b00100,
        ],
        '?' => [
            0b01110, 0b10001, 0b00010, 0b00100, 0b00100, 0b00000, 0b00100,
        ],
        ';' => [
            0b00000, 0b00100, 0b00100, 0b00000, 0b00100, 0b00100, 0b01000,
        ],
        '<' => [
            0b00010, 0b00100, 0b01000, 0b10000, 0b01000, 0b00100, 0b00010,
        ],
        '>' => [
            0b01000, 0b00100, 0b00010, 0b00001, 0b00010, 0b00100, 0b01000,
        ],
        '\\' => [
            0b10000, 0b01000, 0b01000, 0b00100, 0b00010, 0b00010, 0b00001,
        ],
        '\'' => [
            0b00100, 0b00100, 0b01000, 0b00000, 0b00000, 0b00000, 0b00000,
        ],
        '"' => [
            0b01010, 0b01010, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000,
        ],
        _ => [0; 7],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::PartDocument;

    /// Pure-Rust RFC 1950/1951 Fixed-Huffman PNG decoder used in tests to prove
    /// bit-exact lossless roundtrip, CRC-32, Adler-32, and PNG Sub unfiltering.
    fn decode_and_verify_png_rgb(png: &[u8]) -> (u32, u32, Vec<u8>) {
        assert!(png.len() > 33, "PNG buffer too small");
        assert_eq!(
            &png[..8],
            &[137, 80, 78, 71, 13, 10, 26, 10],
            "bad PNG signature"
        );

        let mut pos = 8usize;
        let mut width = 0u32;
        let mut height = 0u32;
        let mut idat = Vec::new();
        let mut saw_ihdr = false;
        let mut saw_iend = false;

        while pos + 12 <= png.len() {
            let chunk_len = u32::from_be_bytes(png[pos..pos + 4].try_into().unwrap()) as usize;
            let chunk_type: [u8; 4] = png[pos + 4..pos + 8].try_into().unwrap();
            let data_start = pos + 8;
            let data_end = data_start + chunk_len;
            assert!(data_end + 4 <= png.len(), "truncated PNG chunk");
            let data = &png[data_start..data_end];
            let stored_crc = u32::from_be_bytes(png[data_end..data_end + 4].try_into().unwrap());
            let mut crc = 0xFFFF_FFFF_u32;
            crc = crc32_update(crc, &chunk_type);
            crc = crc32_update(crc, data);
            assert_eq!(
                !crc, stored_crc,
                "CRC-32 mismatch on chunk {:?}",
                chunk_type
            );

            match &chunk_type {
                b"IHDR" => {
                    assert_eq!(chunk_len, 13);
                    width = u32::from_be_bytes(data[0..4].try_into().unwrap());
                    height = u32::from_be_bytes(data[4..8].try_into().unwrap());
                    assert_eq!(data[8], 8);
                    assert_eq!(data[9], 2);
                    saw_ihdr = true;
                }
                b"IDAT" => idat.extend_from_slice(data),
                b"IEND" => {
                    assert_eq!(chunk_len, 0);
                    saw_iend = true;
                }
                _ => {}
            }
            pos = data_end + 4;
        }
        assert!(saw_ihdr && saw_iend, "missing IHDR or IEND");
        assert!(idat.len() >= 6, "IDAT zlib stream too short");

        // Verify zlib header FCHECK
        let cmf = idat[0] as u16;
        let flg = idat[1] as u16;
        assert_eq!(cmf & 0x0F, 8, "zlib CM must be 8 (DEFLATE)");
        assert_eq!((cmf * 256 + flg) % 31, 0, "zlib header FCHECK failed");

        let stored_adler = u32::from_be_bytes(idat[idat.len() - 4..].try_into().unwrap());
        let raw = inflate_fixed_huffman(&idat[2..idat.len() - 4]);
        assert_eq!(adler32(&raw), stored_adler, "Adler-32 mismatch");

        let stride = width as usize * 3;
        assert_eq!(raw.len(), (stride + 1) * height as usize);
        let mut rgb = vec![0u8; stride * height as usize];
        for y in 0..height as usize {
            let filter = raw[y * (stride + 1)];
            let src = &raw[y * (stride + 1) + 1..(y + 1) * (stride + 1)];
            let dst = &mut rgb[y * stride..(y + 1) * stride];
            match filter {
                0 => dst.copy_from_slice(src),
                1 => {
                    for i in 0..stride {
                        let left = if i >= 3 { dst[i - 3] } else { 0 };
                        dst[i] = src[i].wrapping_add(left);
                    }
                }
                other => panic!("unexpected PNG filter {other}"),
            }
        }
        (width, height, rgb)
    }

    fn inflate_fixed_huffman(stream: &[u8]) -> Vec<u8> {
        let mut bit_pos = 0usize;
        let read_bit = |bp: &mut usize| -> u32 {
            let b = (stream[*bp >> 3] >> (*bp & 7)) & 1;
            *bp += 1;
            b as u32
        };
        let read_lsb = |bp: &mut usize, n: u32| -> u32 {
            let mut v = 0u32;
            for i in 0..n {
                v |= read_bit(bp) << i;
            }
            v
        };
        let read_msb = |bp: &mut usize, n: u32| -> u32 {
            let mut v = 0u32;
            for _ in 0..n {
                v = (v << 1) | read_bit(bp);
            }
            v
        };

        let mut out = Vec::new();
        loop {
            let bfinal = read_lsb(&mut bit_pos, 1);
            let btype = read_lsb(&mut bit_pos, 2);
            assert_eq!(btype, 1, "expected Fixed-Huffman block (BTYPE=01)");

            loop {
                // Decode Fixed-Huffman lit/len code (7, 8, or 9 bits MSB-first)
                let code7 = read_msb(&mut bit_pos, 7);
                let sym = if code7 <= 0b001_0111 {
                    256 + code7
                } else {
                    let code8 = (code7 << 1) | read_bit(&mut bit_pos);
                    if (0b0011_0000..=0b1011_1111).contains(&code8) {
                        code8 - 0b0011_0000
                    } else if (0b1100_0000..=0b1100_0111).contains(&code8) {
                        280 + (code8 - 0b1100_0000)
                    } else {
                        let code9 = (code8 << 1) | read_bit(&mut bit_pos);
                        assert!((0b1_1001_0000..=0b1_1111_1111).contains(&code9));
                        144 + (code9 - 0b1_1001_0000)
                    }
                };

                if sym < 256 {
                    out.push(sym as u8);
                } else if sym == 256 {
                    break;
                } else {
                    let (base_len, lextra) = LEN_TABLE[(sym - 257) as usize];
                    let length = base_len as usize + read_lsb(&mut bit_pos, lextra) as usize;
                    let dcode = read_msb(&mut bit_pos, 5) as usize;
                    let (base_dist, dextra) = DIST_TABLE[dcode];
                    let dist = base_dist as usize + read_lsb(&mut bit_pos, dextra) as usize;
                    assert!(
                        dist >= 1 && dist <= out.len(),
                        "invalid LZ77 distance {dist}"
                    );
                    for _ in 0..length {
                        let b = out[out.len() - dist];
                        out.push(b);
                    }
                }
            }
            if bfinal == 1 {
                break;
            }
        }
        out
    }

    #[test]
    fn png_deflate_compression_roundtrips_bit_exact_and_achieves_high_ratio() {
        let w = 240u32;
        let h = 160u32;
        let mut fb = FrameBuffer::new(w as usize, h as usize);
        fb.fill_rect(30, 20, 100, 80, [140, 160, 185]);
        fb.draw_rect_border(30, 20, 100, 80, [20, 30, 45]);
        fb.draw_text(36, 28, "F12: 45.0MM [100%] #9 JQW", [255, 255, 255], 1);

        let png = encode_png_rgb(w, h, &fb.rgb);
        let raw_rgb_bytes = (w * h * 3) as usize;
        assert!(
            png.len() * 4 < raw_rgb_bytes,
            "Expected at least 4x PNG compression, got {} vs raw {}",
            png.len(),
            raw_rgb_bytes
        );

        let (dw, dh, decoded) = decode_and_verify_png_rgb(&png);
        assert_eq!((dw, dh), (w, h));
        assert_eq!(
            decoded, fb.rgb,
            "PNG roundtrip pixels must match bit-for-bit"
        );
    }

    #[test]
    fn complete_ascii_font_has_non_blank_glyphs_for_digits_letters_and_punctuation() {
        let required = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ+-().:,/#%_[]";
        for ch in required.chars() {
            let g = glyph_5x7(ch);
            assert!(
                g.iter().any(|&row| row != 0),
                "Glyph for '{ch}' must not be blank"
            );
        }
    }

    #[test]
    fn headless_quad_section_ssaa_and_annotated_png_render_produce_valid_compressed_images() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.25);
        let raw_size = 480usize * 360 * 3;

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
            assert!(png.len() > 2000, "PNG too small for {preset:?}");
            assert!(
                png.len() * 4 < raw_size,
                "Expected >= 4x compression for {preset:?}: {} vs raw {}",
                png.len(),
                raw_size
            );
            let (dw, dh, _rgb) = decode_and_verify_png_rgb(&png);
            assert_eq!((dw, dh), (480, 360));
            let b64 = encode_base64(&png[..16]);
            assert!(b64.starts_with("iVBORw0KGgo"));
        }

        // Verify annotate_ids=true renders valid PNG with distinct badge pixels
        let plain = render_part_png_with_options(
            out.solid.as_ref(),
            &out.mesh,
            &out.mass_props,
            doc.material.base_color(),
            RenderViewPreset::Iso,
            480,
            360,
            RenderOptions {
                ssaa: true,
                annotate_ids: false,
            },
        );
        let annotated = render_part_png_with_options(
            out.solid.as_ref(),
            &out.mesh,
            &out.mass_props,
            doc.material.base_color(),
            RenderViewPreset::Iso,
            480,
            360,
            RenderOptions {
                ssaa: true,
                annotate_ids: true,
            },
        );
        let (_, _, plain_rgb) = decode_and_verify_png_rgb(&plain);
        let (_, _, ann_rgb) = decode_and_verify_png_rgb(&annotated);
        assert_ne!(
            plain_rgb, ann_rgb,
            "annotate_ids=true must visibly draw face ID badges onto rendered PNG"
        );
    }

    #[test]
    fn degenerate_and_offscreen_edges_clip_without_hang_or_panic() {
        let mesh = RenderMesh {
            positions: vec![
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
                [0.0, 10.0, 0.0],
                [f32::NAN, 0.0, 0.0],
            ],
            // Intentionally shorter than `positions` to verify bounds checking against OOB panic
            normals: vec![[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]],
            indices: vec![0, 1, 2, 0, 1, 3],
            edge_positions: vec![
                [-1.0e9, -1.0e9, 0.0],
                [1.0e9, 1.0e9, 0.0],
                [f32::NAN, 0.0, 0.0],
                [10.0, f32::INFINITY, 0.0],
                [0.0, 0.0, 0.0],
                [10.0, 10.0, 0.0],
            ],
            ..Default::default()
        };
        let mp = MassProperties {
            volume_mm3: 100.0,
            surface_area_mm2: 100.0,
            center_of_mass: [5.0, 5.0, 0.0],
            bbox_min: [0.0, 0.0, -1.0],
            bbox_max: [10.0, 10.0, 1.0],
            num_solids: 1,
            num_faces: 1,
            num_edges: 3,
        };

        let res = render_part_png_detailed(
            None,
            &mesh,
            &mp,
            [0.6, 0.65, 0.72],
            RenderViewPreset::SectionZ,
            240,
            180,
            RenderOptions {
                ssaa: false,
                annotate_ids: false,
            },
        );
        assert!(
            res.section_fallback,
            "SectionZ without solid must report section_fallback"
        );
        let (dw, dh, _) = decode_and_verify_png_rgb(&res.png_bytes);
        assert_eq!((dw, dh), (240, 180));
    }

    #[test]
    fn headless_floating_origin_renders_large_coordinate_part_without_jitter() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.35);
        let shift = [125_000.0_f64, 250_000.0_f64, -175_000.0_f64];

        let mut shifted_mesh = out.mesh.clone();
        for k in 0..3 {
            shifted_mesh.origin_offset_mm[k] += shift[k];
        }
        for p in &mut shifted_mesh.positions {
            p[0] = (f64::from(p[0]) + shift[0]) as f32;
            p[1] = (f64::from(p[1]) + shift[1]) as f32;
            p[2] = (f64::from(p[2]) + shift[2]) as f32;
        }
        for ep in &mut shifted_mesh.edge_positions {
            ep[0] = (f64::from(ep[0]) + shift[0]) as f32;
            ep[1] = (f64::from(ep[1]) + shift[1]) as f32;
            ep[2] = (f64::from(ep[2]) + shift[2]) as f32;
        }
        for f in &mut shifted_mesh.faces {
            let c64 = f.centroid_world_f64();
            let shifted_c64 = [c64[0] + shift[0], c64[1] + shift[1], c64[2] + shift[2]];
            f.centroid_f64 = Some(shifted_c64);
            f.centroid = [
                shifted_c64[0] as f32,
                shifted_c64[1] as f32,
                shifted_c64[2] as f32,
            ];
        }
        let mut shifted_mp = out.mass_props;
        for k in 0..3 {
            shifted_mp.bbox_min[k] += shift[k];
            shifted_mp.bbox_max[k] += shift[k];
            shifted_mp.center_of_mass[k] += shift[k];
        }

        let opts = RenderOptions {
            ssaa: false,
            annotate_ids: false,
        };
        let origin_png = render_part_png_with_options(
            None,
            &out.mesh,
            &out.mass_props,
            doc.material.base_color(),
            RenderViewPreset::Iso,
            240,
            180,
            opts,
        );
        let shifted_png = render_part_png_with_options(
            None,
            &shifted_mesh,
            &shifted_mp,
            doc.material.base_color(),
            RenderViewPreset::Iso,
            240,
            180,
            opts,
        );
        let (w1, h1, rgb1) = decode_and_verify_png_rgb(&origin_png);
        let (w2, h2, rgb2) = decode_and_verify_png_rgb(&shifted_png);
        assert_eq!((w1, h1), (240, 180));
        assert_eq!((w2, h2), (240, 180));
        assert_eq!(rgb1.len(), rgb2.len());
        let mean_abs_diff: f64 = rgb1
            .iter()
            .zip(rgb2.iter())
            .map(|(&a, &b)| (i32::from(a) - i32::from(b)).abs() as f64)
            .sum::<f64>()
            / (rgb1.len() as f64);
        assert!(
            mean_abs_diff < 2.5,
            "Floating-origin render at 125k..250k mm diverged from origin render (MAD={mean_abs_diff:.3} RGB units)"
        );
    }

    #[test]
    fn end_to_end_floating_origin_tessellation_preserves_1_micron_detail_at_1m_mm() {
        // Real OCCT B-Rep mechanical part (10 mm precision gauge block with a 1 um = 0.001 mm step)
        // placed at world origin vs. [500,000 mm, 900,000 mm, -750,000 mm] where raw f32 ULP is
        // 62.5 um (62.5x larger than the 1 um feature — raw f32 completely destroys the step!).
        let make_micro_step_solid = |ox: f64, oy: f64, oz: f64| {
            let base = BrepSolid::make_box([10.0, 10.0, 10.0], [ox, oy, oz]).expect("base");
            let step =
                BrepSolid::make_box([5.0, 10.0, 0.001], [ox, oy, oz + 10.0]).expect("1um step");
            base.fuse(&step).expect("fuse 1um step")
        };

        let solid_origin = make_micro_step_solid(0.0, 0.0, 0.0);
        let far_origin = [500_000.0_f64, 900_000.0_f64, -750_000.0_f64];
        let solid_far = make_micro_step_solid(far_origin[0], far_origin[1], far_origin[2]);

        let mesh_origin = solid_origin.tessellate(0.05, 0.25);
        let mesh_far = solid_far.tessellate(0.05, 0.25);
        let mp_origin = solid_origin.mass_properties();
        let mp_far = solid_far.mass_properties();

        assert!(mesh_far.has_floating_origin_local());
        assert!(mesh_far.has_floating_origin_local_edges());

        // Prove that raw f32 world positions at -750,000 mm DO lose the 1 um step (only 2 distinct Z levels!)
        let mut raw_far_z: Vec<f32> = Vec::new();
        for p in &mesh_far.positions {
            if !raw_far_z.iter().any(|&ez| (ez - p[2]).abs() < 1e-6) {
                raw_far_z.push(p[2]);
            }
        }
        assert!(
            raw_far_z.len() <= 2,
            "Raw f32 world positions at -750,000 mm must lose the 1 um step (got {:?})",
            raw_far_z
        );

        // Whereas lossless C++ floating-origin `local_positions` preserve the exact 1 um step!
        let z_span_local = |m: &RenderMesh| -> f64 {
            let mut zmin = f64::INFINITY;
            let mut zmax = f64::NEG_INFINITY;
            let mut distinct_z: Vec<f64> = Vec::new();
            for p in &m.local_positions {
                let z = f64::from(p[2]);
                zmin = zmin.min(z);
                zmax = zmax.max(z);
                if !distinct_z.iter().any(|&ez| (ez - z).abs() < 1e-5) {
                    distinct_z.push(z);
                }
            }
            distinct_z.sort_by(f64::total_cmp);
            assert!(
                distinct_z.len() >= 3,
                "Expected 3 distinct Z levels (0, 10 mm, 10.001 mm), got {:?}",
                distinct_z
            );
            let step_h = distinct_z[distinct_z.len() - 1] - distinct_z[distinct_z.len() - 2];
            assert!(
                (step_h - 0.001).abs() < 1e-5,
                "1 um precision step must survive at 750k mm within < 0.01 um, got {step_h:.9} mm"
            );
            zmax - zmin
        };
        let span_o = z_span_local(&mesh_origin);
        let span_f = z_span_local(&mesh_far);
        assert!(
            (span_o - 10.001).abs() < 1e-5 && (span_f - 10.001).abs() < 1e-5,
            "Total Z height (10.001 mm) must match at origin ({span_o:.9}) and 750k mm ({span_f:.9})"
        );

        let opts = RenderOptions {
            ssaa: false,
            annotate_ids: false,
        };
        let png_o = render_part_png_with_options(
            None,
            &mesh_origin,
            &mp_origin,
            [0.6, 0.65, 0.72],
            RenderViewPreset::Iso,
            200,
            150,
            opts,
        );
        let png_f = render_part_png_with_options(
            None,
            &mesh_far,
            &mp_far,
            [0.6, 0.65, 0.72],
            RenderViewPreset::Iso,
            200,
            150,
            opts,
        );
        let (_, _, rgb_o) = decode_and_verify_png_rgb(&png_o);
        let (_, _, rgb_f) = decode_and_verify_png_rgb(&png_f);
        let mad: f64 = rgb_o
            .iter()
            .zip(rgb_f.iter())
            .map(|(&a, &b)| (i32::from(a) - i32::from(b)).abs() as f64)
            .sum::<f64>()
            / (rgb_o.len() as f64);
        assert!(
            mad < 0.5,
            "Headless floating-origin render of 1 um detail at 100,000,000 mm must match origin render (MAD={mad:.4})"
        );
    }

    #[test]
    fn floating_origin_preserves_projected_vertices_and_face_centroids_at_250m() {
        // Geometric regression test (beyond RGB MAD): verifies exact projected 2D vertex
        // coordinates, 1 um separation of two adjacent B-Rep faces, lossless f64 face centroids,
        // and identical face-ID badge overlays between [0, 0, 0] and [250,000, 250,000, -250,000] mm
        // (where raw f32 ULP is 15.625 um — 15.6x larger than the 1 um step).
        let make_step = |ox: f64, oy: f64, oz: f64| {
            let base = BrepSolid::make_box([10.0, 10.0, 10.0], [ox, oy, oz]).expect("base");
            let step =
                BrepSolid::make_box([5.0, 10.0, 0.001], [ox, oy, oz + 10.0]).expect("1um step");
            base.fuse(&step).expect("fuse 1um step")
        };

        let shift = [250_000.0_f64, 250_000.0_f64, -250_000.0_f64];
        let solid_o = make_step(0.0, 0.0, 0.0);
        let solid_f = make_step(shift[0], shift[1], shift[2]);
        let mesh_o = solid_o.tessellate(0.05, 0.25);
        let mesh_f = solid_f.tessellate(0.05, 0.25);
        let mp_o = solid_o.mass_properties();
        let mp_f = solid_f.mass_properties();

        assert_eq!(mesh_o.positions.len(), mesh_f.positions.len());
        assert_eq!(mesh_o.faces.len(), mesh_f.faces.len());

        // 1. Verify FaceInfo::centroid_world_f64() preserves exact 1 um Z separation at -250,000 mm
        //    whereas raw f32 `f.centroid[2]` collapses both top planar faces to the same float.
        let top_faces_f: Vec<&hainbuch_kernel::FaceInfo> = mesh_f
            .faces
            .iter()
            .filter(|f| f.is_planar && f.normal[2] > 0.99)
            .collect();
        assert_eq!(
            top_faces_f.len(),
            2,
            "Expected 2 top (+Z) planar faces (base Z=10.000 & step Z=10.001)"
        );
        let mut z_f32: Vec<f32> = top_faces_f.iter().map(|f| f.centroid[2]).collect();
        z_f32.sort_by(f32::total_cmp);
        assert!(
            (z_f32[1] - z_f32[0]).abs() < 1e-6,
            "Raw f32 face centroids at -250,000 mm must collapse the 1 um step (got {:?})",
            z_f32
        );
        let mut z_f64: Vec<f64> = top_faces_f
            .iter()
            .map(|f| f.centroid_world_f64()[2])
            .collect();
        z_f64.sort_by(f64::total_cmp);
        assert!(
            ((z_f64[1] - z_f64[0]) - 0.001).abs() < 1e-7,
            "FaceInfo::centroid_world_f64() must preserve exact 1 um separation at -250,000 mm (got {:.9} mm)",
            z_f64[1] - z_f64[0]
        );

        // 2. Verify projected 2D vertex & face-centroid coordinates match to < 0.01 px
        let compute_projection = |mesh: &RenderMesh, mp: &MassProperties| {
            let anchor = [
                0.5 * (mp.bbox_min[0] + mp.bbox_max[0]),
                0.5 * (mp.bbox_min[1] + mp.bbox_max[1]),
                0.5 * (mp.bbox_min[2] + mp.bbox_max[2]),
            ];
            let diag = ((mp.bbox_max[0] - mp.bbox_min[0]).powi(2)
                + (mp.bbox_max[1] - mp.bbox_min[1]).powi(2)
                + (mp.bbox_max[2] - mp.bbox_min[2]).powi(2))
            .sqrt()
            .max(1.0) as f32;
            let eye = Vec3::new(1.0, 0.85, 1.0).normalize() * (diag * 2.2);
            let view = glam::camera::rh::view::look_at_mat4(eye, Vec3::ZERO, Vec3::Y);
            let proj =
                glam::camera::rh::proj::directx::orthographic(-10.0, 10.0, -10.0, 10.0, 0.1, 200.0);
            let vp = proj * view;
            let project_rel = |p: Vec3| -> [f32; 2] {
                let c = vp * Vec4::new(p.x, p.y, p.z, 1.0);
                let ndc = c.truncate() / c.w;
                [(ndc.x * 0.5 + 0.5) * 400.0, (0.5 - ndc.y * 0.5) * 400.0]
            };
            let verts: Vec<[f32; 2]> = (0..mesh.positions.len())
                .map(|i| {
                    let pr = Vec3::from_array(mesh.position_relative_to_f64(i, anchor).unwrap());
                    project_rel(pr)
                })
                .collect();
            let centroids: Vec<[f32; 2]> = mesh
                .faces
                .iter()
                .map(|f| {
                    let c = f.centroid_world_f64();
                    let cr = Vec3::new(
                        (c[0] - anchor[0]) as f32,
                        (c[1] - anchor[1]) as f32,
                        (c[2] - anchor[2]) as f32,
                    );
                    project_rel(cr)
                })
                .collect();
            (verts, centroids)
        };

        let (verts_o, cents_o) = compute_projection(&mesh_o, &mp_o);
        let (verts_f, cents_f) = compute_projection(&mesh_f, &mp_f);
        let max_vert_px_err = verts_o
            .iter()
            .zip(verts_f.iter())
            .map(|(a, b)| ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt())
            .fold(0.0_f32, f32::max);
        assert!(
            max_vert_px_err < 0.01,
            "Projected vertex coordinates at 250 m diverged by {max_vert_px_err:.6} px (budget < 0.01 px)"
        );
        let max_cent_px_err = cents_o
            .iter()
            .zip(cents_f.iter())
            .map(|(a, b)| ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt())
            .fold(0.0_f32, f32::max);
        assert!(
            max_cent_px_err < 0.01,
            "Projected f64 face centroids at 250 m diverged by {max_cent_px_err:.6} px (budget < 0.01 px)"
        );

        // 3. Verify annotated render face-ID badges & coordinates are identical at origin vs 250 m
        let mut fb_o = FrameBuffer::new(240, 180);
        let mut fb_f = FrameBuffer::new(240, 180);
        let ov_o = render_pane_geometry(
            &mut fb_o,
            0,
            0,
            240,
            180,
            1,
            &mesh_o,
            &mp_o,
            [0.6, 0.65, 0.72],
            Vec3::new(1.0, 0.85, 1.0),
            Vec3::Y,
            "ISO",
            &[],
            true,
        );
        let ov_f = render_pane_geometry(
            &mut fb_f,
            0,
            0,
            240,
            180,
            1,
            &mesh_f,
            &mp_f,
            [0.6, 0.65, 0.72],
            Vec3::new(1.0, 0.85, 1.0),
            Vec3::Y,
            "ISO",
            &[],
            true,
        );
        assert!(
            !ov_o.badges.is_empty(),
            "Expected visible annotated face badges"
        );
        assert_eq!(ov_o.badges.len(), ov_f.badges.len());
        for (bo, bf) in ov_o.badges.iter().zip(ov_f.badges.iter()) {
            assert_eq!(
                bo.face_id, bf.face_id,
                "Face badge ID order diverged at 250 m"
            );
            let dx = (bo.sx as isize - bf.sx as isize).abs();
            let dy = (bo.sy as isize - bf.sy as isize).abs();
            assert!(
                dx <= 1 && dy <= 1,
                "Face #{} badge position diverged at 250 m: ({},{}) vs ({},{})",
                bo.face_id,
                bo.sx,
                bo.sy,
                bf.sx,
                bf.sy
            );
        }
    }
}
