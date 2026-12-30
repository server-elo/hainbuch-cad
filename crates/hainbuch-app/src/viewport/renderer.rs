//! Native wgpu 3D CAD Renderer:
//! - Multi-selection highlighting (up to 64 B-Rep faces + 64 B-Rep edges simultaneously)
//! - Machined cross-hatch shading for true OpenCASCADE section-cap faces
//! - Semi-transparent live Ghost Preview pass for pending PropertyManager features
//! - Display modes: ShadedWithEdges, Shaded, Transparent, Wireframe

use crate::viewport::OrbitCamera;
use bytemuck::{Pod, Zeroable};
use egui_wgpu::wgpu;
use glam::{Mat4, Vec3};
use hainbuch_core::{DetectedThread, MaterialKind};
use hainbuch_kernel::{PlaneFrame, RenderMesh};
use std::hash::{Hash, Hasher};
use std::sync::Arc;

/// Dynamic 3D reference plane instance passed to the GPU renderer each frame.
#[derive(Debug, Clone)]
pub struct PlaneRenderItem {
    pub frame: PlaneFrame,
    pub color: [f32; 3],
    pub selected: bool,
    pub hovered: bool,
    pub is_preview: bool,
}

pub const MAX_HIGHLIGHT_IDS: usize = 64;

/// Clean Hainbuch CAD light-gray-to-white studio viewport backdrop gradient colors (RGB).
pub const STUDIO_BG_TOP: [u8; 3] = [232, 236, 242];
pub const STUDIO_BG_BOTTOM: [u8; 3] = [254, 255, 255];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DisplayMode {
    ShadedWithEdges,
    Shaded,
    Transparent,
    Wireframe,
    ZebraStripes,
    CurvatureAnalysis,
}

impl DisplayMode {
    pub fn label(self) -> &'static str {
        match self {
            DisplayMode::ShadedWithEdges => "Schattiert+Kanten",
            DisplayMode::Shaded => "Schattiert",
            DisplayMode::Transparent => "Transparent",
            DisplayMode::Wireframe => "Drahtgitter",
            DisplayMode::ZebraStripes => "Zebrastreifen (G1/G2)",
            DisplayMode::CurvatureAnalysis => "Kruemmungsanalyse",
        }
    }

    pub fn next(self) -> Self {
        match self {
            DisplayMode::ShadedWithEdges => DisplayMode::Shaded,
            DisplayMode::Shaded => DisplayMode::Transparent,
            DisplayMode::Transparent => DisplayMode::Wireframe,
            DisplayMode::Wireframe => DisplayMode::ZebraStripes,
            DisplayMode::ZebraStripes => DisplayMode::CurvatureAnalysis,
            DisplayMode::CurvatureAnalysis => DisplayMode::ShadedWithEdges,
        }
    }

    pub fn shader_diagnostic_id(self) -> u32 {
        match self {
            DisplayMode::ZebraStripes => 1,
            DisplayMode::CurvatureAnalysis => 2,
            _ => 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct MeshVertex {
    pos: [f32; 3],
    normal: [f32; 3],
    face_id: u32,
    stress_norm: f32,
    /// Per-vertex RGB color for multi-part colored assemblies; negative X means use `u.base_color.rgb`.
    color: [f32; 3],
    /// >0.5 marks a true OpenCASCADE section-cap face (eliminates 64-face uniform truncation).
    is_cap: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct LineVertex {
    pos: [f32; 3],
    color: [f32; 4],
    edge_id: u32,
    _pad: [u32; 3],
}

/// Physical PBR `(metalness, roughness)` defaults for each CAD engineering material.
pub fn pbr_params_for_material(material: MaterialKind) -> (f32, f32) {
    match material {
        MaterialKind::AlloySteel42CrMo4 => (0.86, 0.28),
        MaterialKind::Aluminum6061 => (0.85, 0.26),
        MaterialKind::Stainless304 => (0.92, 0.24),
        MaterialKind::TitaniumTi6Al4V => (0.80, 0.36),
        MaterialKind::BrassCuZn39Pb3 => (0.92, 0.20),
        MaterialKind::Inconel718 => (0.84, 0.32),
        MaterialKind::MagnesiumAZ91D => (0.78, 0.38),
        MaterialKind::CarbonFiberCFRP => (0.14, 0.36),
        MaterialKind::CarbonCeramicCCMR => (0.18, 0.52),
        MaterialKind::PomDelrin => (0.05, 0.48),
        MaterialKind::RubberMotorsport => (0.04, 0.78),
    }
}

/// Resolves clamped WGSL `pbr_params` uniform `[metalness, roughness, 0.0, 0.0]`
/// from an optional AppearancePreset override or the active `MaterialKind`.
pub fn resolve_pbr_params(material: MaterialKind, override_pbr: Option<(f32, f32)>) -> [f32; 4] {
    let (m, r) = override_pbr.unwrap_or_else(|| pbr_params_for_material(material));
    [m.clamp(0.0, 1.0), r.clamp(0.04, 1.0), 0.0, 0.0]
}

/// Theme-calibrated 3D studio lighting profile ensuring metallic CAD parts stay bright and
/// well-separated across `Light`, `Dark`, and `HighContrast` themes (never turning flat dark grey
/// after switching themes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StudioLightingProfile {
    /// Multiplicative studio IBL / hemisphere-fill / rim boost (`>= 1.0`).
    pub studio_boost: f32,
    /// B-Rep wireframe edge luminance lift factor (`0.0` in Light, `> 0.0` in Dark/HighContrast).
    pub edge_lift: f32,
}

/// Resolves the balanced 3D studio lighting profile for the active desktop [`ThemeMode`].
pub fn studio_lighting_for_theme(mode: crate::ui::theme::ThemeMode) -> StudioLightingProfile {
    match mode {
        crate::ui::theme::ThemeMode::Light => StudioLightingProfile {
            studio_boost: 1.0,
            edge_lift: 0.0,
        },
        crate::ui::theme::ThemeMode::Dark => StudioLightingProfile {
            studio_boost: 1.24,
            edge_lift: 0.42,
        },
        crate::ui::theme::ThemeMode::HighContrast => StudioLightingProfile {
            studio_boost: 1.32,
            edge_lift: 0.56,
        },
    }
}

/// Builds deduplicated triangle-edge line segments from a `RenderMesh` for the
/// live Mesh-Wireframe inspection overlay.
pub fn build_triangle_wireframe_segments(mesh: &RenderMesh) -> Vec<([f32; 3], [f32; 3])> {
    if mesh.positions.is_empty() || mesh.indices.len() < 3 {
        return Vec::new();
    }
    let n_pos = mesh.positions.len();
    let tri_count = mesh.indices.len() / 3;
    let mut seen: std::collections::HashSet<(u32, u32)> =
        std::collections::HashSet::with_capacity(tri_count * 2);
    let mut segments = Vec::with_capacity(tri_count * 2);
    for tri in mesh.indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0], tri[1], tri[2]);
        if (i0 as usize) >= n_pos || (i1 as usize) >= n_pos || (i2 as usize) >= n_pos {
            continue;
        }
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            if a == b {
                continue;
            }
            let key = if a < b { (a, b) } else { (b, a) };
            if seen.insert(key) {
                segments.push((mesh.positions[a as usize], mesh.positions[b as usize]));
            }
        }
    }
    segments
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct CadUniforms {
    view_proj: [[f32; 4]; 4],
    eye_pos: [f32; 4], // xyz = camera eye, w = dark/hc B-Rep edge luminance lift (0..0.65)
    base_color: [f32; 4], // rgb + alpha
    cap_color: [f32; 4], // rgb = section cap tint, w = ghost_mode (1.0 = preview ghost)
    pbr_params: [f32; 4], // x = metalness (0..1), y = roughness (0.04..1), z = studio_boost, w = srgb_encode (0/1)
    hover_counts: [u32; 4], // x=hover_face, y=hover_edge, z=num_sel_faces, w=num_sel_edges
    cap_body_flags: [u32; 4], // x=num_cap_faces, y=body_selected (0/1), z=fem_heatmap (0/1), w=diag
    sel_faces: [[u32; 4]; 16], // 64 selected face IDs (packed as 16 x vec4<u32>)
    sel_edges: [[u32; 4]; 16], // 64 selected edge IDs (packed as 16 x vec4<u32>)
    cap_faces: [[u32; 4]; 16], // 64 section-cap face IDs (packed as 16 x vec4<u32>)
}

fn pack_u32_64(ids: &[u32]) -> ([[u32; 4]; 16], u32) {
    let mut arr = [[0u32; 4]; 16];
    let n = ids.len().min(MAX_HIGHLIGHT_IDS);
    for (i, &id) in ids.iter().take(n).enumerate() {
        arr[i / 4][i % 4] = id;
    }
    (arr, n as u32)
}

const MESH_SHADER: &str = r#"
struct Uniforms {
    view_proj: mat4x4<f32>,
    eye_pos: vec4<f32>,
    base_color: vec4<f32>,
    cap_color: vec4<f32>,
    pbr_params: vec4<f32>,
    hover_counts: vec4<u32>,
    cap_body_flags: vec4<u32>,
    sel_faces: array<vec4<u32>, 16>,
    sel_edges: array<vec4<u32>, 16>,
    cap_faces: array<vec4<u32>, 16>,
};

@group(0) @binding(0)
var<uniform> u: Uniforms;

fn contains_id(arr: array<vec4<u32>, 16>, count: u32, needle: u32) -> bool {
    if (needle == 0u || count == 0u) {
        return false;
    }
    for (var i: u32 = 0u; i < 64u; i = i + 1u) {
        if (i >= count) {
            break;
        }
        let v = arr[i / 4u];
        let lane = i % 4u;
        var val: u32 = v.x;
        if (lane == 1u) { val = v.y; }
        else if (lane == 2u) { val = v.z; }
        else if (lane == 3u) { val = v.w; }
        if (val == needle) {
            return true;
        }
    }
    return false;
}

struct VsIn {
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) face_id: u32,
    @location(3) stress_norm: f32,
    @location(4) color: vec3<f32>,
    @location(5) is_cap: f32,
};

struct InstIn {
    @location(6) m0: vec4<f32>,
    @location(7) m1: vec4<f32>,
    @location(8) m2: vec4<f32>,
    @location(9) m3: vec4<f32>,
    @location(10) color_tint: vec4<f32>,
    @location(11) instance_id: u32,
    @location(12) flags: u32,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) world_norm: vec3<f32>,
    @location(2) @interpolate(flat) face_id: u32,
    @location(3) stress_norm: f32,
    @location(4) vert_color: vec3<f32>,
    @location(5) is_cap: f32,
};

fn fem_heatmap_rgb(t_raw: f32) -> vec3<f32> {
    let t = clamp(t_raw, 0.0, 1.0);
    let c0 = vec3<f32>(0.08, 0.24, 0.78);
    let c1 = vec3<f32>(0.06, 0.72, 0.88);
    let c2 = vec3<f32>(0.14, 0.78, 0.34);
    let c3 = vec3<f32>(0.98, 0.82, 0.10);
    let c4 = vec3<f32>(0.90, 0.12, 0.14);
    if (t < 0.25) {
        return mix(c0, c1, t * 4.0);
    } else if (t < 0.50) {
        return mix(c1, c2, (t - 0.25) * 4.0);
    } else if (t < 0.75) {
        return mix(c2, c3, (t - 0.50) * 4.0);
    }
    return mix(c3, c4, (t - 0.75) * 4.0);
}

fn ggx_distribution(ndoth: f32, alpha: f32) -> f32 {
    let a2 = alpha * alpha;
    let d = ndoth * ndoth * (a2 - 1.0) + 1.0;
    return a2 / (3.14159265 * d * d + 1e-5);
}

fn smith_geom_schlick(ndotv: f32, ndotl: f32, rough: f32) -> f32 {
    let k = ((rough + 1.0) * (rough + 1.0)) * 0.125;
    let gv = ndotv / (ndotv * (1.0 - k) + k + 1e-5);
    let gl = ndotl / (ndotl * (1.0 - k) + k + 1e-5);
    return gv * gl;
}

fn fresnel_schlick(cos_theta: f32, f0: vec3<f32>) -> vec3<f32> {
    let m = clamp(1.0 - cos_theta, 0.0, 1.0);
    let m2 = m * m;
    return f0 + (vec3<f32>(1.0) - f0) * (m2 * m2 * m);
}

fn studio_env_sample(refl_dir: vec3<f32>) -> vec3<f32> {
    let y = clamp(refl_dir.y, -1.0, 1.0);
    let zenith = vec3<f32>(0.94, 0.96, 0.99);
    let horizon = vec3<f32>(1.00, 1.00, 1.00);
    let ground = vec3<f32>(0.62, 0.66, 0.72);
    var env = mix(ground, horizon, smoothstep(-0.35, 0.08, y));
    env = mix(env, zenith, smoothstep(0.08, 0.75, y));
    // Softbox studio reflection bands for realistic machined-steel sheen across all themes
    let softbox1 = smoothstep(0.70, 0.94, dot(refl_dir, normalize(vec3<f32>(0.45, 0.82, 0.36))));
    let softbox2 = smoothstep(0.76, 0.96, dot(refl_dir, normalize(vec3<f32>(-0.72, 0.46, -0.52))));
    let rim_card = smoothstep(0.60, 0.92, dot(refl_dir, normalize(vec3<f32>(0.15, -0.25, -0.95))));
    return env + vec3<f32>(0.58) * softbox1 + vec3<f32>(0.34) * softbox2 + vec3<f32>(0.24) * rim_card;
}

fn safe_normalize(n: vec3<f32>) -> vec3<f32> {
    return select(vec3<f32>(0.0, 0.0, 1.0), normalize(n), dot(n, n) > 1e-12);
}

fn pbr_light(
    n: vec3<f32>,
    v: vec3<f32>,
    l_dir: vec3<f32>,
    radiance: vec3<f32>,
    albedo: vec3<f32>,
    metalness: f32,
    rough: f32,
    f0: vec3<f32>,
) -> vec3<f32> {
    let ndotl = max(dot(n, l_dir), 0.0);
    if (ndotl <= 0.0) {
        return vec3<f32>(0.0);
    }
    let ndotv = max(dot(n, v), 0.001);
    let h = safe_normalize(l_dir + v);
    let ndoth = max(dot(n, h), 0.0);
    let vdoth = max(dot(v, h), 0.0);

    let alpha = rough * rough;
    let ndf = ggx_distribution(ndoth, alpha);
    let geom = smith_geom_schlick(ndotv, ndotl, rough);
    let fres = fresnel_schlick(vdoth, f0);

    let spec = (ndf * geom * fres) / (4.0 * ndotv * ndotl + 0.001);
    let kd = (vec3<f32>(1.0) - fres) * (1.0 - metalness);
    let diff = kd * albedo / 3.14159265;
    return (diff + spec) * radiance * ndotl;
}

@vertex
fn vs_main(v_in: VsIn) -> VsOut {
    var v_out: VsOut;
    v_out.clip_pos = u.view_proj * vec4<f32>(v_in.pos, 1.0);
    v_out.world_pos = v_in.pos;
    v_out.world_norm = safe_normalize(v_in.normal);
    v_out.face_id = v_in.face_id;
    v_out.stress_norm = v_in.stress_norm;
    v_out.vert_color = v_in.color;
    v_out.is_cap = v_in.is_cap;
    return v_out;
}

@vertex
fn vs_instanced(v_in: VsIn, inst: InstIn) -> VsOut {
    let model = mat4x4<f32>(inst.m0, inst.m1, inst.m2, inst.m3);
    let rot3 = mat3x3<f32>(inst.m0.xyz, inst.m1.xyz, inst.m2.xyz);
    let world_p = (model * vec4<f32>(v_in.pos, 1.0)).xyz;
    var v_out: VsOut;
    v_out.clip_pos = u.view_proj * vec4<f32>(world_p, 1.0);
    v_out.world_pos = world_p;
    v_out.world_norm = safe_normalize(rot3 * v_in.normal);
    v_out.face_id = v_in.face_id;
    v_out.stress_norm = v_in.stress_norm;
    let use_tint = inst.color_tint.a > 0.0;
    v_out.vert_color = select(v_in.color, inst.color_tint.rgb, use_tint);
    v_out.is_cap = v_in.is_cap;
    return v_out;
}

@fragment
fn fs_main(f_in: VsOut, @builtin(front_facing) front_facing: bool) -> @location(0) vec4<f32> {
    var n = safe_normalize(f_in.world_norm);
    if (!front_facing) {
        n = -n;
    }
    let v = safe_normalize(u.eye_pos.xyz - f_in.world_pos);
    let ndotv = max(dot(n, v), 0.001);

    let key_dir = normalize(vec3<f32>(0.55, 0.78, 0.45));
    let fill_dir = normalize(vec3<f32>(-0.65, 0.35, -0.50));
    let rim_dir = normalize(vec3<f32>(0.10, -0.45, -0.88));

    var albedo = select(u.base_color.rgb, f_in.vert_color, f_in.vert_color.x >= 0.0);
    var alpha = u.base_color.a;
    var metalness: f32 = clamp(u.pbr_params.x, 0.0, 1.0);
    var rough: f32 = clamp(u.pbr_params.y, 0.04, 1.0);

    if (u.cap_color.w > 0.5) {
        // Live PropertyManager ghost preview mesh
        let fresnel = pow(1.0 - ndotv, 2.0);
        let diff_key = max(dot(n, key_dir), 0.0);
        let hemi = mix(vec3<f32>(0.32, 0.36, 0.42), vec3<f32>(0.56, 0.60, 0.66), n.y * 0.5 + 0.5);
        let ghost_lit = mix(albedo * (hemi + diff_key * 0.62), vec3<f32>(1.0, 0.96, 0.78), fresnel * 0.38);
        return vec4<f32>(clamp(ghost_lit, vec3<f32>(0.0), vec3<f32>(1.0)), alpha);
    }

    let is_cap = (f_in.is_cap > 0.5) || contains_id(u.cap_faces, u.cap_body_flags.x, f_in.face_id);
    if (u.cap_body_flags.z != 0u && f_in.stress_norm >= 0.0) {
        // FEM Von-Mises Stress Heatmap mode
        albedo = fem_heatmap_rgb(f_in.stress_norm);
        metalness = 0.12;
        rough = 0.42;
    } else if (is_cap) {
        // True OpenCASCADE section cap face with subtle ISO 45-deg cross-hatch shading
        let hatch_coord = (f_in.world_pos.x + f_in.world_pos.y + f_in.world_pos.z) * 0.85;
        let stripe = smoothstep(0.42, 0.55, abs(fract(hatch_coord) - 0.5));
        albedo = mix(u.cap_color.rgb * 0.78, u.cap_color.rgb * 1.12, stripe);
        metalness = 0.18;
        rough = 0.48;
    } else if (!front_facing) {
        albedo = vec3<f32>(0.36, 0.48, 0.62);
        metalness = 0.25;
        rough = 0.45;
    }

    if (u.cap_body_flags.y != 0u) {
        // Whole body selection: HAINBUCH-Red tint
        albedo = mix(albedo, vec3<f32>(0.82, 0.07, 0.10), 0.36);
    }
    if (contains_id(u.sel_faces, u.hover_counts.z, f_in.face_id)) {
        // Face selection: crisp HAINBUCH-Red highlight
        albedo = mix(albedo, vec3<f32>(0.82, 0.07, 0.10), 0.62);
        metalness = 0.20;
        rough = 0.32;
    } else if (f_in.face_id != 0u && f_in.face_id == u.hover_counts.x) {
        // Face hover: crisp CAD-Blue highlight
        albedo = mix(albedo, vec3<f32>(0.09, 0.40, 0.85), 0.54);
        metalness = 0.20;
        rough = 0.30;
    }

    // Decode sRGB-authored material/vertex albedo to linear space for physically accurate PBR
    // lighting and material contrast before filmic tonemapping and gamma-space output encoding.
    let albedo_lin = select(
        albedo,
        pow(max(albedo, vec3<f32>(0.0)), vec3<f32>(2.2)),
        u.pbr_params.w > 0.5,
    );
    let f0 = mix(vec3<f32>(0.04), albedo_lin, metalness);
    var lo = pbr_light(n, v, key_dir, vec3<f32>(2.45, 2.42, 2.36), albedo_lin, metalness, rough, f0);
    lo = lo + pbr_light(n, v, fill_dir, vec3<f32>(1.05, 1.12, 1.24), albedo_lin, metalness, rough, f0);
    lo = lo + pbr_light(n, v, rim_dir, vec3<f32>(0.72, 0.78, 0.90), albedo_lin, metalness, rough, f0);

    // Subtle hemisphere AO + screen-space cavity AO (darkens concave bores/pockets) + studio IBL
    let hemi_ao = 0.58 + 0.42 * (n.y * 0.5 + 0.5);
    let dpdx_v = dpdx(f_in.world_pos);
    let dpdy_v = dpdy(f_in.world_pos);
    let dndx_v = dpdx(n);
    let dndy_v = dpdy(n);
    let refl_dir = reflect(-v, n);

    // Real-time Class-A Surface Diagnostic Shaders (u.cap_body_flags.w: 1=Zebra, 2=Curvature)
    if (u.cap_body_flags.w == 1u) {
        // High-contrast studio Zebra-Stripe reflection bands for G0/G1/G2 surface continuity inspection
        let band_arg = refl_dir.y * 28.0 + refl_dir.x * 10.0;
        let stripe = smoothstep(-0.08, 0.08, sin(band_arg));
        let zebra_col = mix(vec3<f32>(0.05, 0.06, 0.08), vec3<f32>(0.97, 0.98, 1.00), stripe);
        let rim_tint = 0.88 + 0.12 * ndotv;
        return vec4<f32>(zebra_col * rim_tint, alpha);
    }
    if (u.cap_body_flags.w == 2u) {
        // Screen-space Mean Surface Curvature Heatmap (blue=flat, green=moderate, red=tight fillet/high curvature)
        let dn_len = length(dndx_v) + length(dndy_v);
        let dp_len = max(length(dpdx_v) + length(dpdy_v), 1e-4);
        let k_metric = clamp((dn_len / dp_len) * 4.5, 0.0, 1.0);
        let curv_rgb = fem_heatmap_rgb(k_metric);
        let shade = 0.55 + 0.45 * max(dot(n, key_dir), 0.15);
        return vec4<f32>(clamp(curv_rgb * shade, vec3<f32>(0.0), vec3<f32>(1.0)), alpha);
    }

    let studio_boost = max(u.pbr_params.z, 1.0);
    let curv = clamp(dot(dndx_v, dpdx_v) + dot(dndy_v, dpdy_v), -1.0, 1.0);
    let cavity_ao = clamp(1.0 + curv * 0.16, 0.78, 1.06);
    let env_col = studio_env_sample(refl_dir);
    let env_fres = fresnel_schlick(ndotv, f0);
    let env_diff = albedo_lin * (1.0 - metalness) * mix(vec3<f32>(0.42, 0.46, 0.52), vec3<f32>(0.66, 0.70, 0.76), n.y * 0.5 + 0.5) * studio_boost;
    let env_spec = env_col * env_fres * (1.0 - rough * 0.52) * 0.85 * studio_boost;
    let metal_studio_fill = albedo_lin * metalness * 0.22 * studio_boost;
    let clearcoat = pow(1.0 - ndotv, 4.0) * 0.14 * env_col * studio_boost;

    let color_lin = ((env_diff + env_spec + metal_studio_fill + clearcoat) * hemi_ao + lo) * cavity_ao;
    // Soft ACES-like filmic shoulder + proper gamma-space sRGB encoding for Bgra8Unorm/Rgba8Unorm targets
    let mapped = color_lin / (color_lin + vec3<f32>(0.42));
    let tonemapped = clamp(mapped * 1.18, vec3<f32>(0.0), vec3<f32>(1.0));
    let final_rgb = select(
        tonemapped,
        pow(max(tonemapped, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2)),
        u.pbr_params.w > 0.5,
    );
    return vec4<f32>(final_rgb, alpha);
}
"#;

const LINE_SHADER: &str = r#"
struct Uniforms {
    view_proj: mat4x4<f32>,
    eye_pos: vec4<f32>,
    base_color: vec4<f32>,
    cap_color: vec4<f32>,
    pbr_params: vec4<f32>,
    hover_counts: vec4<u32>,
    cap_body_flags: vec4<u32>,
    sel_faces: array<vec4<u32>, 16>,
    sel_edges: array<vec4<u32>, 16>,
    cap_faces: array<vec4<u32>, 16>,
};

@group(0) @binding(0)
var<uniform> u: Uniforms;

fn contains_id(arr: array<vec4<u32>, 16>, count: u32, needle: u32) -> bool {
    if (needle == 0u || count == 0u) {
        return false;
    }
    for (var i: u32 = 0u; i < 64u; i = i + 1u) {
        if (i >= count) {
            break;
        }
        let v = arr[i / 4u];
        let lane = i % 4u;
        var val: u32 = v.x;
        if (lane == 1u) { val = v.y; }
        else if (lane == 2u) { val = v.z; }
        else if (lane == 3u) { val = v.w; }
        if (val == needle) {
            return true;
        }
    }
    return false;
}

struct VsIn {
    @location(0) pos: vec3<f32>,
    @location(1) color: vec4<f32>,
    @location(2) edge_id: u32,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) color: vec4<f32>,
    @location(1) @interpolate(flat) edge_id: u32,
};

@vertex
fn vs_main(in: VsIn) -> VsOut {
    var out: VsOut;
    var p = u.view_proj * vec4<f32>(in.pos, 1.0);
    p.z = p.z - 0.00028 * p.w;
    out.clip_pos = p;
    out.color = in.color;
    out.edge_id = in.edge_id;
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    var col = in.color;
    if (in.edge_id != 0u) {
        if (contains_id(u.sel_edges, u.hover_counts.w, in.edge_id)) {
            // Selected edge: HAINBUCH-Red
            col = vec4<f32>(0.82, 0.07, 0.10, 1.0);
        } else if (in.edge_id == u.hover_counts.y) {
            // Hovered edge: crisp CAD-Blue
            col = vec4<f32>(0.09, 0.46, 0.96, 1.0);
        } else if (u.eye_pos.w > 0.01) {
            // Dark / HighContrast theme: lift near-black B-Rep edges to crisp metallic slate
            let lifted = mix(col.rgb, vec3<f32>(0.68, 0.74, 0.82), clamp(u.eye_pos.w, 0.0, 0.65));
            col = vec4<f32>(lifted, col.a);
        }
    }
    return col;
}
"#;

const PLANE_QUAD_SHADER: &str = r#"
struct Uniforms {
    view_proj: mat4x4<f32>,
    eye_pos: vec4<f32>,
    base_color: vec4<f32>,
    cap_color: vec4<f32>,
    pbr_params: vec4<f32>,
    hover_counts: vec4<u32>,
    cap_body_flags: vec4<u32>,
    sel_faces: array<vec4<u32>, 16>,
    sel_edges: array<vec4<u32>, 16>,
    cap_faces: array<vec4<u32>, 16>,
};

@group(0) @binding(0)
var<uniform> u: Uniforms;

struct VsIn {
    @location(0) pos: vec3<f32>,
    @location(1) color: vec4<f32>,
    @location(2) edge_id: u32,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) color: vec4<f32>,
};

@vertex
fn vs_main(in: VsIn) -> VsOut {
    var out: VsOut;
    out.clip_pos = u.view_proj * vec4<f32>(in.pos, 1.0);
    out.color = in.color;
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    return in.color;
}
"#;

struct GpuInstancedBatch {
    vbuf: wgpu::Buffer,
    ibuf: wgpu::Buffer,
    index_count: u32,
    instance_buf: wgpu::Buffer,
    instance_count: u32,
}

pub struct CadGpuResources {
    mesh_pipeline: wgpu::RenderPipeline,
    transparent_pipeline: wgpu::RenderPipeline,
    instanced_mesh_pipeline: wgpu::RenderPipeline,
    instanced_transparent_pipeline: wgpu::RenderPipeline,
    line_pipeline: wgpu::RenderPipeline,
    plane_quad_pipeline: wgpu::RenderPipeline,

    uniform_buffer: wgpu::Buffer,
    bind_group: wgpu::BindGroup,

    ghost_uniform_buffer: wgpu::Buffer,
    ghost_bind_group: wgpu::BindGroup,

    mesh_vbuf: Option<wgpu::Buffer>,
    mesh_ibuf: Option<wgpu::Buffer>,
    mesh_index_count: u32,

    instanced_batches: Vec<GpuInstancedBatch>,
    uploaded_instanced_revision: u64,

    edge_vbuf: Option<wgpu::Buffer>,
    edge_vert_count: u32,

    tri_wire_vbuf: Option<wgpu::Buffer>,
    tri_wire_vert_count: u32,
    uploaded_tri_wire_revision: u64,

    ghost_vbuf: Option<wgpu::Buffer>,
    ghost_ibuf: Option<wgpu::Buffer>,
    ghost_index_count: u32,
    uploaded_ghost_revision: u64,

    grid_vbuf: wgpu::Buffer,
    grid_vert_count: u32,

    planes_line_vbuf: Option<wgpu::Buffer>,
    planes_line_vert_count: u32,
    planes_quad_vbuf: Option<wgpu::Buffer>,
    planes_quad_vert_count: u32,
    uploaded_planes_hash: u64,

    cam_line_vbuf: Option<wgpu::Buffer>,
    cam_line_vert_count: u32,
    uploaded_cam_revision: u64,

    thread_line_vbuf: Option<wgpu::Buffer>,
    thread_line_vert_count: u32,
    uploaded_thread_revision: u64,

    uploaded_revision: u64,
    uploaded_fem_revision: u64,
    target_is_srgb: bool,
}

impl CadGpuResources {
    pub fn new(
        device: &wgpu::Device,
        target_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
    ) -> Self {
        let uniform_size = std::mem::size_of::<CadUniforms>() as u64;
        let uniform_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("cad_uniforms"),
            size: uniform_size,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let ghost_uniform_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("cad_ghost_uniforms"),
            size: uniform_size,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let bind_group_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("cad_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });

        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("cad_bg"),
            layout: &bind_group_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: uniform_buffer.as_entire_binding(),
            }],
        });
        let ghost_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("cad_ghost_bg"),
            layout: &bind_group_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: ghost_uniform_buffer.as_entire_binding(),
            }],
        });

        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("cad_pl"),
            bind_group_layouts: &[&bind_group_layout],
            push_constant_ranges: &[],
        });

        let mesh_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("cad_mesh_shader"),
            source: wgpu::ShaderSource::Wgsl(MESH_SHADER.into()),
        });

        let make_mesh_pipeline = |label: &str, depth_write: bool| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &mesh_shader,
                    entry_point: Some("vs_main"),
                    buffers: &[wgpu::VertexBufferLayout {
                        array_stride: std::mem::size_of::<MeshVertex>() as u64,
                        step_mode: wgpu::VertexStepMode::Vertex,
                        attributes: &[
                            wgpu::VertexAttribute {
                                format: wgpu::VertexFormat::Float32x3,
                                offset: 0,
                                shader_location: 0,
                            },
                            wgpu::VertexAttribute {
                                format: wgpu::VertexFormat::Float32x3,
                                offset: 12,
                                shader_location: 1,
                            },
                            wgpu::VertexAttribute {
                                format: wgpu::VertexFormat::Uint32,
                                offset: 24,
                                shader_location: 2,
                            },
                            wgpu::VertexAttribute {
                                format: wgpu::VertexFormat::Float32,
                                offset: 28,
                                shader_location: 3,
                            },
                            wgpu::VertexAttribute {
                                format: wgpu::VertexFormat::Float32x3,
                                offset: 32,
                                shader_location: 4,
                            },
                            wgpu::VertexAttribute {
                                format: wgpu::VertexFormat::Float32,
                                offset: 44,
                                shader_location: 5,
                            },
                        ],
                    }],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &mesh_shader,
                    entry_point: Some("fs_main"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: target_format,
                        blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: depth_format,
                    depth_write_enabled: depth_write,
                    depth_compare: wgpu::CompareFunction::LessEqual,
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: Default::default(),
                multiview: None,
                cache: None,
            })
        };

        let mesh_pipeline = make_mesh_pipeline("cad_mesh_pipeline", true);
        let transparent_pipeline = make_mesh_pipeline("cad_transparent_pipeline", false);

        let make_instanced_pipeline = |label: &str, depth_write: bool| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &mesh_shader,
                    entry_point: Some("vs_instanced"),
                    buffers: &[
                        wgpu::VertexBufferLayout {
                            array_stride: std::mem::size_of::<MeshVertex>() as u64,
                            step_mode: wgpu::VertexStepMode::Vertex,
                            attributes: &[
                                wgpu::VertexAttribute {
                                    format: wgpu::VertexFormat::Float32x3,
                                    offset: 0,
                                    shader_location: 0,
                                },
                                wgpu::VertexAttribute {
                                    format: wgpu::VertexFormat::Float32x3,
                                    offset: 12,
                                    shader_location: 1,
                                },
                                wgpu::VertexAttribute {
                                    format: wgpu::VertexFormat::Uint32,
                                    offset: 24,
                                    shader_location: 2,
                                },
                                wgpu::VertexAttribute {
                                    format: wgpu::VertexFormat::Float32,
                                    offset: 28,
                                    shader_location: 3,
                                },
                                wgpu::VertexAttribute {
                                    format: wgpu::VertexFormat::Float32x3,
                                    offset: 32,
                                    shader_location: 4,
                                },
                                wgpu::VertexAttribute {
                                    format: wgpu::VertexFormat::Float32,
                                    offset: 44,
                                    shader_location: 5,
                                },
                            ],
                        },
                        wgpu::VertexBufferLayout {
                            array_stride: std::mem::size_of::<InstanceRaw>() as u64,
                            step_mode: wgpu::VertexStepMode::Instance,
                            attributes: &[
                                wgpu::VertexAttribute {
                                    format: wgpu::VertexFormat::Float32x4,
                                    offset: 0,
                                    shader_location: 6,
                                },
                                wgpu::VertexAttribute {
                                    format: wgpu::VertexFormat::Float32x4,
                                    offset: 16,
                                    shader_location: 7,
                                },
                                wgpu::VertexAttribute {
                                    format: wgpu::VertexFormat::Float32x4,
                                    offset: 32,
                                    shader_location: 8,
                                },
                                wgpu::VertexAttribute {
                                    format: wgpu::VertexFormat::Float32x4,
                                    offset: 48,
                                    shader_location: 9,
                                },
                                wgpu::VertexAttribute {
                                    format: wgpu::VertexFormat::Float32x4,
                                    offset: 64,
                                    shader_location: 10,
                                },
                                wgpu::VertexAttribute {
                                    format: wgpu::VertexFormat::Uint32,
                                    offset: 80,
                                    shader_location: 11,
                                },
                                wgpu::VertexAttribute {
                                    format: wgpu::VertexFormat::Uint32,
                                    offset: 84,
                                    shader_location: 12,
                                },
                            ],
                        },
                    ],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &mesh_shader,
                    entry_point: Some("fs_main"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: target_format,
                        blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: depth_format,
                    depth_write_enabled: depth_write,
                    depth_compare: wgpu::CompareFunction::LessEqual,
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: Default::default(),
                multiview: None,
                cache: None,
            })
        };

        let instanced_mesh_pipeline = make_instanced_pipeline("cad_instanced_mesh_pipeline", true);
        let instanced_transparent_pipeline =
            make_instanced_pipeline("cad_instanced_transparent_pipeline", false);

        let line_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("cad_line_shader"),
            source: wgpu::ShaderSource::Wgsl(LINE_SHADER.into()),
        });

        let line_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("cad_line_pipeline"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &line_shader,
                entry_point: Some("vs_main"),
                buffers: &[wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<LineVertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &[
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x3,
                            offset: 0,
                            shader_location: 0,
                        },
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x4,
                            offset: 12,
                            shader_location: 1,
                        },
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Uint32,
                            offset: 28,
                            shader_location: 2,
                        },
                    ],
                }],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &line_shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::LineList,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: depth_format,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::LessEqual,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });

        let plane_quad_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("cad_plane_quad_shader"),
            source: wgpu::ShaderSource::Wgsl(PLANE_QUAD_SHADER.into()),
        });

        let plane_quad_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("cad_plane_quad_pipeline"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &plane_quad_shader,
                entry_point: Some("vs_main"),
                buffers: &[wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<LineVertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &[
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x3,
                            offset: 0,
                            shader_location: 0,
                        },
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x4,
                            offset: 12,
                            shader_location: 1,
                        },
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Uint32,
                            offset: 28,
                            shader_location: 2,
                        },
                    ],
                }],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &plane_quad_shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: depth_format,
                depth_write_enabled: false,
                depth_compare: wgpu::CompareFunction::LessEqual,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });

        let grid_verts = build_grid_and_triad();
        let grid_vbuf = create_buf(device, "cad_grid", &grid_verts, wgpu::BufferUsages::VERTEX);

        Self {
            mesh_pipeline,
            transparent_pipeline,
            instanced_mesh_pipeline,
            instanced_transparent_pipeline,
            line_pipeline,
            plane_quad_pipeline,
            uniform_buffer,
            bind_group,
            ghost_uniform_buffer,
            ghost_bind_group,
            mesh_vbuf: None,
            mesh_ibuf: None,
            mesh_index_count: 0,
            instanced_batches: Vec::new(),
            uploaded_instanced_revision: 0,
            edge_vbuf: None,
            edge_vert_count: 0,
            tri_wire_vbuf: None,
            tri_wire_vert_count: 0,
            uploaded_tri_wire_revision: 0,
            ghost_vbuf: None,
            ghost_ibuf: None,
            ghost_index_count: 0,
            uploaded_ghost_revision: 0,
            grid_vbuf,
            grid_vert_count: grid_verts.len() as u32,
            planes_line_vbuf: None,
            planes_line_vert_count: 0,
            planes_quad_vbuf: None,
            planes_quad_vert_count: 0,
            uploaded_planes_hash: 0,
            cam_line_vbuf: None,
            cam_line_vert_count: 0,
            uploaded_cam_revision: 0,
            thread_line_vbuf: None,
            thread_line_vert_count: 0,
            uploaded_thread_revision: 0,
            uploaded_revision: 0,
            uploaded_fem_revision: 0,
            target_is_srgb: target_format.is_srgb(),
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn upload_mesh_if_needed(
        &mut self,
        device: &wgpu::Device,
        mesh: &RenderMesh,
        revision: u64,
        fem_stress: Option<&[f32]>,
        fem_max_mpa: f32,
        fem_revision: u64,
        vertex_colors: Option<&[[f32; 3]]>,
        cap_faces: &[u32],
    ) {
        if self.uploaded_revision == revision && self.uploaded_fem_revision == fem_revision {
            return;
        }
        self.uploaded_revision = revision;
        self.uploaded_fem_revision = fem_revision;

        if mesh.positions.is_empty() || mesh.indices.is_empty() {
            self.mesh_vbuf = None;
            self.mesh_ibuf = None;
            self.mesh_index_count = 0;
        } else {
            let inv_max = if fem_max_mpa > 1e-6 {
                1.0 / fem_max_mpa
            } else {
                0.0
            };
            let n_verts = mesh.positions.len();
            let stress_slice = fem_stress.filter(|s| s.len() == n_verts);
            let color_slice = vertex_colors.filter(|c| c.len() == n_verts);
            let cap_set: std::collections::HashSet<u32> = cap_faces.iter().copied().collect();

            // Guarantee 1:1 vertex attribute alignment so GPU index fetches never read OOB
            let verts: Vec<MeshVertex> = (0..n_verts)
                .map(|idx| {
                    let pos = mesh.positions[idx];
                    let normal = mesh.normals.get(idx).copied().unwrap_or([0.0, 1.0, 0.0]);
                    let face_id = mesh.vert_face_ids.get(idx).copied().unwrap_or(0);
                    let color = color_slice.map(|c| c[idx]).unwrap_or([-1.0, -1.0, -1.0]);
                    let is_cap = if face_id != 0 && cap_set.contains(&face_id) {
                        1.0
                    } else {
                        0.0
                    };
                    MeshVertex {
                        pos,
                        normal,
                        face_id,
                        stress_norm: stress_slice
                            .map(|s| (s[idx] * inv_max).clamp(0.0, 1.0))
                            .unwrap_or(-1.0),
                        color,
                        is_cap,
                    }
                })
                .collect();

            // Guard against wgpu max_buffer_size panics on extreme meshes
            let max_buf = device.limits().max_buffer_size as usize;
            let vb_bytes = verts
                .len()
                .saturating_mul(std::mem::size_of::<MeshVertex>());
            let ib_bytes = mesh
                .indices
                .len()
                .saturating_mul(std::mem::size_of::<u32>());
            if vb_bytes > max_buf || ib_bytes > max_buf {
                self.mesh_vbuf = None;
                self.mesh_ibuf = None;
                self.mesh_index_count = 0;
            } else {
                self.mesh_vbuf = Some(create_buf(
                    device,
                    "cad_mesh_vb",
                    &verts,
                    wgpu::BufferUsages::VERTEX,
                ));
                self.mesh_ibuf = Some(create_buf(
                    device,
                    "cad_mesh_ib",
                    &mesh.indices,
                    wgpu::BufferUsages::INDEX,
                ));
                self.mesh_index_count = mesh.indices.len().min(u32::MAX as usize) as u32;
            }
        }

        if mesh.edge_positions.is_empty() {
            self.edge_vbuf = None;
            self.edge_vert_count = 0;
        } else {
            let n_edges = mesh.edge_positions.len();
            let edges: Vec<LineVertex> = (0..n_edges)
                .map(|idx| LineVertex {
                    pos: mesh.edge_positions[idx],
                    color: [0.08, 0.10, 0.14, 0.95],
                    edge_id: mesh.edge_segment_ids.get(idx).copied().unwrap_or(0),
                    _pad: [0; 3],
                })
                .collect();
            let max_buf = device.limits().max_buffer_size as usize;
            let eb_bytes = edges
                .len()
                .saturating_mul(std::mem::size_of::<LineVertex>());
            if eb_bytes > max_buf {
                self.edge_vbuf = None;
                self.edge_vert_count = 0;
            } else {
                self.edge_vbuf = Some(create_buf(
                    device,
                    "cad_edge_vb",
                    &edges,
                    wgpu::BufferUsages::VERTEX,
                ));
                self.edge_vert_count = edges.len().min(u32::MAX as usize) as u32;
            }
        }
    }

    pub fn upload_ghost_if_needed(
        &mut self,
        device: &wgpu::Device,
        ghost_mesh: Option<&RenderMesh>,
        revision: u64,
    ) {
        let Some(mesh) = ghost_mesh else {
            self.ghost_vbuf = None;
            self.ghost_ibuf = None;
            self.ghost_index_count = 0;
            self.uploaded_ghost_revision = 0;
            return;
        };
        if self.uploaded_ghost_revision == revision && self.ghost_vbuf.is_some() {
            return;
        }
        self.uploaded_ghost_revision = revision;
        if mesh.positions.is_empty() || mesh.indices.is_empty() {
            self.ghost_vbuf = None;
            self.ghost_ibuf = None;
            self.ghost_index_count = 0;
            return;
        }
        let n_ghost = mesh.positions.len();
        let verts: Vec<MeshVertex> = (0..n_ghost)
            .map(|idx| MeshVertex {
                pos: mesh.positions[idx],
                normal: mesh.normals.get(idx).copied().unwrap_or([0.0, 1.0, 0.0]),
                face_id: mesh.vert_face_ids.get(idx).copied().unwrap_or(0),
                stress_norm: -1.0,
                color: [-1.0, -1.0, -1.0],
                is_cap: 0.0,
            })
            .collect();
        self.ghost_vbuf = Some(create_buf(
            device,
            "cad_ghost_vb",
            &verts,
            wgpu::BufferUsages::VERTEX,
        ));
        self.ghost_ibuf = Some(create_buf(
            device,
            "cad_ghost_ib",
            &mesh.indices,
            wgpu::BufferUsages::INDEX,
        ));
        self.ghost_index_count = mesh.indices.len() as u32;
    }

    pub fn upload_planes_if_needed(
        &mut self,
        device: &wgpu::Device,
        planes: &[PlaneRenderItem],
        half_size: f32,
    ) {
        let key = hash_plane_items(planes, half_size);
        if self.uploaded_planes_hash == key
            && (planes.is_empty() == self.planes_line_vbuf.is_none())
        {
            return;
        }
        self.uploaded_planes_hash = key;
        if planes.is_empty() {
            self.planes_line_vbuf = None;
            self.planes_line_vert_count = 0;
            self.planes_quad_vbuf = None;
            self.planes_quad_vert_count = 0;
            return;
        }
        let (lines, quads) = build_dynamic_ref_planes(planes, half_size);
        if lines.is_empty() {
            self.planes_line_vbuf = None;
            self.planes_line_vert_count = 0;
        } else {
            self.planes_line_vbuf = Some(create_buf(
                device,
                "cad_planes_lines",
                &lines,
                wgpu::BufferUsages::VERTEX,
            ));
            self.planes_line_vert_count = lines.len() as u32;
        }
        if quads.is_empty() {
            self.planes_quad_vbuf = None;
            self.planes_quad_vert_count = 0;
        } else {
            self.planes_quad_vbuf = Some(create_buf(
                device,
                "cad_planes_quads",
                &quads,
                wgpu::BufferUsages::VERTEX,
            ));
            self.planes_quad_vert_count = quads.len() as u32;
        }
    }

    pub fn upload_cam_lines_if_needed(
        &mut self,
        device: &wgpu::Device,
        lines: &[([f32; 3], [f32; 3], [f32; 4])],
        revision: u64,
    ) {
        if self.uploaded_cam_revision == revision
            && (lines.is_empty() == self.cam_line_vbuf.is_none())
        {
            return;
        }
        self.uploaded_cam_revision = revision;
        if lines.is_empty() {
            self.cam_line_vbuf = None;
            self.cam_line_vert_count = 0;
            return;
        }
        let mut verts = Vec::with_capacity(lines.len() * 2);
        for &(a, b, col) in lines {
            push_line(&mut verts, a, b, col);
        }
        self.cam_line_vbuf = Some(create_buf(
            device,
            "cad_cam_overlay_lines",
            &verts,
            wgpu::BufferUsages::VERTEX,
        ));
        self.cam_line_vert_count = verts.len() as u32;
    }

    pub fn upload_instanced_batches_if_needed(
        &mut self,
        device: &wgpu::Device,
        batches: Option<&[InstancedMeshBatch]>,
        revision: u64,
    ) {
        let Some(batches) = batches else {
            if !self.instanced_batches.is_empty() {
                self.instanced_batches.clear();
                self.uploaded_instanced_revision = 0;
            }
            return;
        };
        if self.uploaded_instanced_revision == revision
            && (batches.is_empty() == self.instanced_batches.is_empty())
        {
            return;
        }
        self.uploaded_instanced_revision = revision;
        self.instanced_batches.clear();
        for b in batches {
            if b.local_mesh.positions.is_empty()
                || b.local_mesh.indices.is_empty()
                || b.instances.is_empty()
            {
                continue;
            }
            let n_v = b.local_mesh.positions.len();
            let mut verts = Vec::with_capacity(n_v);
            for i in 0..n_v {
                verts.push(MeshVertex {
                    pos: b.local_mesh.positions[i],
                    normal: b
                        .local_mesh
                        .normals
                        .get(i)
                        .copied()
                        .unwrap_or([0.0, 1.0, 0.0]),
                    face_id: b.local_mesh.vert_face_ids.get(i).copied().unwrap_or(0),
                    stress_norm: 0.0,
                    color: [-1.0, -1.0, -1.0],
                    is_cap: 0.0,
                });
            }
            let vbuf_label = format!("cad_instanced_vbuf_{:x}", b.geometry_key);
            let vbuf = create_buf(device, &vbuf_label, &verts, wgpu::BufferUsages::VERTEX);
            let ibuf = create_buf(
                device,
                "cad_instanced_ibuf",
                &b.local_mesh.indices,
                wgpu::BufferUsages::INDEX,
            );
            let instance_buf = create_buf(
                device,
                "cad_instanced_transforms",
                &b.instances,
                wgpu::BufferUsages::VERTEX,
            );
            self.instanced_batches.push(GpuInstancedBatch {
                vbuf,
                ibuf,
                index_count: b.local_mesh.indices.len() as u32,
                instance_buf,
                instance_count: b.instances.len() as u32,
            });
        }
    }

    pub fn upload_thread_lines_if_needed(
        &mut self,
        device: &wgpu::Device,
        lines: &[([f32; 3], [f32; 3], [f32; 4])],
        revision: u64,
    ) {
        if self.uploaded_thread_revision == revision
            && (lines.is_empty() == self.thread_line_vbuf.is_none())
        {
            return;
        }
        self.uploaded_thread_revision = revision;
        if lines.is_empty() {
            self.thread_line_vbuf = None;
            self.thread_line_vert_count = 0;
            return;
        }
        let mut verts = Vec::with_capacity(lines.len() * 2);
        for &(a, b, col) in lines {
            push_line(&mut verts, a, b, col);
        }
        self.thread_line_vbuf = Some(create_buf(
            device,
            "cad_cosmetic_thread_lines",
            &verts,
            wgpu::BufferUsages::VERTEX,
        ));
        self.thread_line_vert_count = verts.len() as u32;
    }

    pub fn upload_tri_wire_if_needed(
        &mut self,
        device: &wgpu::Device,
        mesh: &RenderMesh,
        revision: u64,
    ) {
        if self.uploaded_tri_wire_revision == revision
            && (mesh.indices.len() < 3) == self.tri_wire_vbuf.is_none()
        {
            return;
        }
        self.uploaded_tri_wire_revision = revision;
        let segs = build_triangle_wireframe_segments(mesh);
        if segs.is_empty() {
            self.tri_wire_vbuf = None;
            self.tri_wire_vert_count = 0;
            return;
        }
        // Subtle crisp dark-cyan/slate triangle mesh overlay (drawn with clip-space Z-bias in LINE_SHADER)
        let col = [0.06, 0.36, 0.48, 0.62];
        let mut verts = Vec::with_capacity(segs.len() * 2);
        for (a, b) in segs {
            push_line(&mut verts, a, b, col);
        }
        let max_buf = device.limits().max_buffer_size as usize;
        let bytes = verts
            .len()
            .saturating_mul(std::mem::size_of::<LineVertex>());
        if bytes > max_buf {
            self.tri_wire_vbuf = None;
            self.tri_wire_vert_count = 0;
        } else {
            self.tri_wire_vbuf = Some(create_buf(
                device,
                "cad_tri_wireframe_lines",
                &verts,
                wgpu::BufferUsages::VERTEX,
            ));
            self.tri_wire_vert_count = verts.len().min(u32::MAX as usize) as u32;
        }
    }
}

/// Builds Hainbuch CAD 3D cosmetic thread rings (DIN ISO 6410-1 270-deg thin rings
/// at entry & exit of every non-3D-modeled **authoritative** thread) for the wgpu line pipeline.
/// Heuristic diameter matches (`IsoCoreDrillMatch` / `IsoExternalNominalMatch`) are strictly
/// skipped so smooth bores never receive false cosmetic thread rings.
pub fn build_cosmetic_thread_rings(
    threads: &[DetectedThread],
) -> Vec<([f32; 3], [f32; 3], [f32; 4])> {
    let mut out = Vec::new();
    for t in threads {
        if !t.is_authoritative() || t.modeled_3d || t.nominal_dia_mm <= 0.1 {
            continue;
        }
        let axis = Vec3::new(
            t.axis_dir[0] as f32,
            t.axis_dir[1] as f32,
            t.axis_dir[2] as f32,
        )
        .normalize_or_zero();
        if axis.length_squared() < 0.5 {
            continue;
        }
        let origin = Vec3::new(
            t.axis_origin[0] as f32,
            t.axis_origin[1] as f32,
            t.axis_origin[2] as f32,
        );
        let up_ref = if axis.y.abs() < 0.9 { Vec3::Y } else { Vec3::X };
        let u = up_ref.cross(axis).normalize_or_zero();
        let v = axis.cross(u).normalize_or_zero();
        if u.length_squared() < 0.5 || v.length_squared() < 0.5 {
            continue;
        }

        // Internal thread: nominal major radius (outside core bore); External thread: minor/core radius
        let r_ring = if t.is_internal {
            (0.5 * t.nominal_dia_mm) as f32
        } else {
            let minor = if t.core_dia_mm > 0.2 && t.core_dia_mm < t.nominal_dia_mm {
                t.core_dia_mm
            } else {
                (t.nominal_dia_mm - 1.226 * t.pitch_mm).max(0.5 * t.nominal_dia_mm)
            };
            (0.5 * minor) as f32
        };

        // Crisp cyan for internal threads, warm amber for external threads
        let col = if t.is_internal {
            [0.06, 0.62, 0.88, 0.96]
        } else {
            [0.88, 0.54, 0.08, 0.96]
        };

        let len = (t.length_mm as f32).max(1.0);
        let segs = 36usize;
        // 270-degree (3/4) solid DIN ISO 6410-1 cosmetic arc at entry and exit
        let arc_segs = (segs * 3) / 4;
        for end_t in [0.0_f32, len] {
            let center = origin + axis * end_t;
            for s in 0..arc_segs {
                let a0 = (s as f32 / segs as f32) * std::f32::consts::TAU;
                let a1 = ((s + 1) as f32 / segs as f32) * std::f32::consts::TAU;
                let p0 = center + (u * a0.cos() + v * a0.sin()) * r_ring;
                let p1 = center + (u * a1.cos() + v * a1.sin()) * r_ring;
                out.push((p0.to_array(), p1.to_array(), col));
            }
        }
        // Two thin axial cosmetic silhouette lines linking entry & exit rings
        for a in [0.0_f32, std::f32::consts::PI] {
            let offset = (u * a.cos() + v * a.sin()) * r_ring;
            let p0 = origin + offset;
            let p1 = origin + axis * len + offset;
            out.push((p0.to_array(), p1.to_array(), [col[0], col[1], col[2], 0.65]));
        }
    }
    out
}

pub struct CadViewportCallback {
    pub mesh: Arc<RenderMesh>,
    pub revision: u64,
    pub ghost_mesh: Option<Arc<RenderMesh>>,
    pub ghost_revision: u64,
    pub ghost_color: [f32; 4],
    pub view_proj: Mat4,
    pub eye_pos: [f32; 3],
    pub base_color: [f32; 3],
    pub pbr_metalness: f32,
    pub pbr_roughness: f32,
    pub vertex_colors: Option<Arc<Vec<[f32; 3]>>>,
    /// Optional GPU-instanced assembly or visual-diff batches (1 draw call per unique part geometry).
    pub instanced_batches: Option<Arc<Vec<InstancedMeshBatch>>>,
    pub instanced_revision: u64,
    pub cap_color: [f32; 3],
    pub display_mode: DisplayMode,
    pub show_mesh_wireframe: bool,
    pub show_grid: bool,
    pub show_planes: bool,
    pub plane_items: Vec<PlaneRenderItem>,
    pub plane_half_size: f32,
    pub hover_face: u32,
    pub hover_edge: u32,
    pub selected_faces: Vec<u32>,
    pub selected_edges: Vec<u32>,
    pub cap_faces: Vec<u32>,
    pub body_selected: bool,
    pub fem_vertex_stress: Option<Arc<Vec<f32>>>,
    pub fem_max_stress_mpa: f32,
    pub fem_overlay_revision: u64,
    pub cam_overlay_lines: Vec<([f32; 3], [f32; 3], [f32; 4])>,
    pub cam_overlay_revision: u64,
    pub thread_overlay_lines: Vec<([f32; 3], [f32; 3], [f32; 4])>,
    pub thread_overlay_revision: u64,
}

impl egui_wgpu::CallbackTrait for CadViewportCallback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen_descriptor: &egui_wgpu::ScreenDescriptor,
        _egui_encoder: &mut wgpu::CommandEncoder,
        callback_resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        let Some(res) = callback_resources.get_mut::<CadGpuResources>() else {
            return Vec::new();
        };
        let fem_active = self
            .fem_vertex_stress
            .as_deref()
            .map(|s| s.len() == self.mesh.positions.len())
            .unwrap_or(false);
        let fem_rev = if fem_active {
            self.fem_overlay_revision
        } else {
            0
        };
        res.upload_mesh_if_needed(
            device,
            &self.mesh,
            self.revision,
            if fem_active {
                self.fem_vertex_stress.as_deref().map(|v| v.as_slice())
            } else {
                None
            },
            self.fem_max_stress_mpa,
            fem_rev,
            self.vertex_colors.as_deref().map(|v| v.as_slice()),
            &self.cap_faces,
        );
        res.upload_instanced_batches_if_needed(
            device,
            self.instanced_batches.as_deref().map(|v| v.as_slice()),
            self.instanced_revision,
        );
        res.upload_ghost_if_needed(device, self.ghost_mesh.as_deref(), self.ghost_revision);
        if self.show_planes {
            res.upload_planes_if_needed(device, &self.plane_items, self.plane_half_size);
        }
        res.upload_cam_lines_if_needed(device, &self.cam_overlay_lines, self.cam_overlay_revision);
        res.upload_thread_lines_if_needed(
            device,
            &self.thread_overlay_lines,
            self.thread_overlay_revision,
        );
        if self.show_mesh_wireframe {
            res.upload_tri_wire_if_needed(device, &self.mesh, self.revision);
        }

        let (sel_f, n_sf) = pack_u32_64(&self.selected_faces);
        let (sel_e, n_se) = pack_u32_64(&self.selected_edges);
        let (cap_f, n_cf) = pack_u32_64(&self.cap_faces);
        let alpha = if self.display_mode == DisplayMode::Transparent {
            0.38
        } else {
            1.0
        };

        let studio_lighting = studio_lighting_for_theme(crate::ui::theme::active_theme_mode());
        let encode_srgb = if res.target_is_srgb { 0.0_f32 } else { 1.0_f32 };

        let uniforms = CadUniforms {
            view_proj: self.view_proj.to_cols_array_2d(),
            eye_pos: [
                self.eye_pos[0],
                self.eye_pos[1],
                self.eye_pos[2],
                studio_lighting.edge_lift,
            ],
            base_color: [
                self.base_color[0],
                self.base_color[1],
                self.base_color[2],
                alpha,
            ],
            cap_color: [self.cap_color[0], self.cap_color[1], self.cap_color[2], 0.0],
            pbr_params: [
                self.pbr_metalness.clamp(0.0, 1.0),
                self.pbr_roughness.clamp(0.04, 1.0),
                studio_lighting.studio_boost,
                encode_srgb,
            ],
            hover_counts: [self.hover_face, self.hover_edge, n_sf, n_se],
            cap_body_flags: [
                n_cf,
                u32::from(self.body_selected),
                u32::from(fem_active),
                self.display_mode.shader_diagnostic_id(),
            ],
            sel_faces: sel_f,
            sel_edges: sel_e,
            cap_faces: cap_f,
        };
        queue.write_buffer(&res.uniform_buffer, 0, bytemuck::bytes_of(&uniforms));

        if self.ghost_mesh.is_some() {
            let ghost_u = CadUniforms {
                view_proj: self.view_proj.to_cols_array_2d(),
                eye_pos: [
                    self.eye_pos[0],
                    self.eye_pos[1],
                    self.eye_pos[2],
                    studio_lighting.edge_lift,
                ],
                base_color: self.ghost_color,
                cap_color: [1.0, 0.85, 0.25, 1.0],
                pbr_params: [0.15, 0.45, studio_lighting.studio_boost, encode_srgb],
                hover_counts: [0; 4],
                cap_body_flags: [0; 4],
                sel_faces: [[0; 4]; 16],
                sel_edges: [[0; 4]; 16],
                cap_faces: [[0; 4]; 16],
            };
            queue.write_buffer(&res.ghost_uniform_buffer, 0, bytemuck::bytes_of(&ghost_u));
        }
        Vec::new()
    }

    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        callback_resources: &egui_wgpu::CallbackResources,
    ) {
        let Some(res) = callback_resources.get::<CadGpuResources>() else {
            return;
        };

        if self.show_grid {
            render_pass.set_pipeline(&res.line_pipeline);
            render_pass.set_bind_group(0, &res.bind_group, &[]);
            render_pass.set_vertex_buffer(0, res.grid_vbuf.slice(..));
            render_pass.draw(0..res.grid_vert_count, 0..1);
        }

        if self.show_planes {
            if let Some(plvb) = &res.planes_line_vbuf {
                if res.planes_line_vert_count > 0 {
                    render_pass.set_pipeline(&res.line_pipeline);
                    render_pass.set_bind_group(0, &res.bind_group, &[]);
                    render_pass.set_vertex_buffer(0, plvb.slice(..));
                    render_pass.draw(0..res.planes_line_vert_count, 0..1);
                }
            }
        }

        if self.display_mode != DisplayMode::Wireframe {
            if self.instanced_batches.is_some() {
                if !res.instanced_batches.is_empty() {
                    let pipe = if self.display_mode == DisplayMode::Transparent {
                        &res.instanced_transparent_pipeline
                    } else {
                        &res.instanced_mesh_pipeline
                    };
                    render_pass.set_pipeline(pipe);
                    render_pass.set_bind_group(0, &res.bind_group, &[]);
                    for batch in &res.instanced_batches {
                        render_pass.set_vertex_buffer(0, batch.vbuf.slice(..));
                        render_pass.set_vertex_buffer(1, batch.instance_buf.slice(..));
                        render_pass
                            .set_index_buffer(batch.ibuf.slice(..), wgpu::IndexFormat::Uint32);
                        render_pass.draw_indexed(0..batch.index_count, 0, 0..batch.instance_count);
                    }
                }
            } else if let (Some(vb), Some(ib)) = (&res.mesh_vbuf, &res.mesh_ibuf) {
                if res.mesh_index_count > 0 {
                    let pipe = if self.display_mode == DisplayMode::Transparent {
                        &res.transparent_pipeline
                    } else {
                        &res.mesh_pipeline
                    };
                    render_pass.set_pipeline(pipe);
                    render_pass.set_bind_group(0, &res.bind_group, &[]);
                    render_pass.set_vertex_buffer(0, vb.slice(..));
                    render_pass.set_index_buffer(ib.slice(..), wgpu::IndexFormat::Uint32);
                    render_pass.draw_indexed(0..res.mesh_index_count, 0, 0..1);
                }
            }
        }

        if self.show_mesh_wireframe {
            if let Some(twvb) = &res.tri_wire_vbuf {
                if res.tri_wire_vert_count > 0 {
                    render_pass.set_pipeline(&res.line_pipeline);
                    render_pass.set_bind_group(0, &res.bind_group, &[]);
                    render_pass.set_vertex_buffer(0, twvb.slice(..));
                    render_pass.draw(0..res.tri_wire_vert_count, 0..1);
                }
            }
        }

        if !matches!(
            self.display_mode,
            DisplayMode::Shaded | DisplayMode::ZebraStripes | DisplayMode::CurvatureAnalysis
        ) {
            if let Some(evb) = &res.edge_vbuf {
                if res.edge_vert_count > 0 {
                    render_pass.set_pipeline(&res.line_pipeline);
                    render_pass.set_bind_group(0, &res.bind_group, &[]);
                    render_pass.set_vertex_buffer(0, evb.slice(..));
                    render_pass.draw(0..res.edge_vert_count, 0..1);
                }
            }
        }

        // Translucent Reference Plane Sheets (drawn after opaque solid & edges for accurate alpha blending)
        if self.show_planes {
            if let Some(pqvb) = &res.planes_quad_vbuf {
                if res.planes_quad_vert_count > 0 {
                    render_pass.set_pipeline(&res.plane_quad_pipeline);
                    render_pass.set_bind_group(0, &res.bind_group, &[]);
                    render_pass.set_vertex_buffer(0, pqvb.slice(..));
                    render_pass.draw(0..res.planes_quad_vert_count, 0..1);
                }
            }
        }

        // 3D Cosmetic Thread Rings (DIN ISO 6410-1)
        if !self.thread_overlay_lines.is_empty() {
            if let Some(tvb) = &res.thread_line_vbuf {
                if res.thread_line_vert_count > 0 {
                    render_pass.set_pipeline(&res.line_pipeline);
                    render_pass.set_bind_group(0, &res.bind_group, &[]);
                    render_pass.set_vertex_buffer(0, tvb.slice(..));
                    render_pass.draw(0..res.thread_line_vert_count, 0..1);
                }
            }
        }

        // 3D CAM Toolpath + Stock + Fixture Overlay Lines
        if !self.cam_overlay_lines.is_empty() {
            if let Some(cvb) = &res.cam_line_vbuf {
                if res.cam_line_vert_count > 0 {
                    render_pass.set_pipeline(&res.line_pipeline);
                    render_pass.set_bind_group(0, &res.bind_group, &[]);
                    render_pass.set_vertex_buffer(0, cvb.slice(..));
                    render_pass.draw(0..res.cam_line_vert_count, 0..1);
                }
            }
        }

        // Live PropertyManager 3D Ghost Preview Overlay
        if self.ghost_mesh.is_some() {
            if let (Some(gvb), Some(gib)) = (&res.ghost_vbuf, &res.ghost_ibuf) {
                if res.ghost_index_count > 0 {
                    render_pass.set_pipeline(&res.transparent_pipeline);
                    render_pass.set_bind_group(0, &res.ghost_bind_group, &[]);
                    render_pass.set_vertex_buffer(0, gvb.slice(..));
                    render_pass.set_index_buffer(gib.slice(..), wgpu::IndexFormat::Uint32);
                    render_pass.draw_indexed(0..res.ghost_index_count, 0, 0..1);
                }
            }
        }
    }
}

fn create_buf<T: Pod>(
    device: &wgpu::Device,
    label: &str,
    data: &[T],
    usage: wgpu::BufferUsages,
) -> wgpu::Buffer {
    use wgpu::util::DeviceExt;
    device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some(label),
        contents: bytemuck::cast_slice(data),
        usage,
    })
}

fn push_line(out: &mut Vec<LineVertex>, a: [f32; 3], b: [f32; 3], color: [f32; 4]) {
    out.push(LineVertex {
        pos: a,
        color,
        edge_id: 0,
        _pad: [0; 3],
    });
    out.push(LineVertex {
        pos: b,
        color,
        edge_id: 0,
        _pad: [0; 3],
    });
}

fn build_grid_and_triad() -> Vec<LineVertex> {
    let mut v = Vec::new();
    let half = 150.0_f32;
    let step = 10.0_f32;
    let count = (half / step) as i32;
    for i in -count..=count {
        let p = i as f32 * step;
        let major = i % 5 == 0;
        let col = if major {
            [0.52, 0.57, 0.64, 0.42]
        } else {
            [0.62, 0.67, 0.73, 0.22]
        };
        push_line(&mut v, [-half, 0.0, p], [half, 0.0, p], col);
        push_line(&mut v, [p, 0.0, -half], [p, 0.0, half], col);
    }

    let ax = 35.0;
    push_line(
        &mut v,
        [0.0, 0.05, 0.0],
        [ax, 0.05, 0.0],
        [0.92, 0.22, 0.22, 1.0],
    );
    push_line(
        &mut v,
        [0.0, 0.05, 0.0],
        [0.0, ax, 0.0],
        [0.18, 0.76, 0.28, 1.0],
    );
    push_line(
        &mut v,
        [0.0, 0.05, 0.0],
        [0.0, 0.05, ax],
        [0.18, 0.48, 0.96, 1.0],
    );
    v
}

fn hash_plane_items(planes: &[PlaneRenderItem], half_size: f32) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    half_size.to_bits().hash(&mut h);
    planes.len().hash(&mut h);
    for p in planes {
        for v in p.frame.origin {
            v.to_bits().hash(&mut h);
        }
        for v in p.frame.u_axis {
            v.to_bits().hash(&mut h);
        }
        for v in p.frame.v_axis {
            v.to_bits().hash(&mut h);
        }
        for v in p.frame.normal {
            v.to_bits().hash(&mut h);
        }
        for c in p.color {
            c.to_bits().hash(&mut h);
        }
        p.selected.hash(&mut h);
        p.hovered.hash(&mut h);
        p.is_preview.hash(&mut h);
    }
    h.finish()
}

fn push_quad(
    out: &mut Vec<LineVertex>,
    c00: [f32; 3],
    c10: [f32; 3],
    c11: [f32; 3],
    c01: [f32; 3],
    color: [f32; 4],
) {
    for p in [c00, c10, c11, c00, c11, c01] {
        out.push(LineVertex {
            pos: p,
            color,
            edge_id: 0,
            _pad: [0; 3],
        });
    }
}

fn build_dynamic_ref_planes(
    planes: &[PlaneRenderItem],
    half_size: f32,
) -> (Vec<LineVertex>, Vec<LineVertex>) {
    let mut lines = Vec::new();
    let mut quads = Vec::new();
    let s = half_size.max(20.0) as f64;

    for item in planes {
        let f = item.frame;
        let pt = |u: f64, v: f64| -> [f32; 3] {
            let w = f.to_world(u, v);
            [w.x as f32, w.y as f32, w.z as f32]
        };

        let (line_col, quad_col) = if item.is_preview {
            ([0.96, 0.62, 0.04, 1.0], [1.0, 0.72, 0.10, 0.24])
        } else if item.selected {
            ([0.82, 0.07, 0.10, 1.0], [0.82, 0.07, 0.10, 0.18])
        } else if item.hovered {
            ([0.09, 0.40, 0.85, 1.0], [0.09, 0.40, 0.85, 0.20])
        } else {
            (
                [item.color[0], item.color[1], item.color[2], 0.80],
                [item.color[0], item.color[1], item.color[2], 0.075],
            )
        };

        let c00 = pt(-s, -s);
        let c10 = pt(s, -s);
        let c11 = pt(s, s);
        let c01 = pt(-s, s);

        // Translucent sheet
        push_quad(&mut quads, c00, c10, c11, c01, quad_col);

        // Crisp outer frame
        push_line(&mut lines, c00, c10, line_col);
        push_line(&mut lines, c10, c11, line_col);
        push_line(&mut lines, c11, c01, line_col);
        push_line(&mut lines, c01, c00, line_col);

        // Double inset border for selected, hovered, or live-preview plane
        if item.selected || item.hovered || item.is_preview {
            let si = s * 0.955;
            let i00 = pt(-si, -si);
            let i10 = pt(si, -si);
            let i11 = pt(si, si);
            let i01 = pt(-si, si);
            push_line(&mut lines, i00, i10, line_col);
            push_line(&mut lines, i10, i11, line_col);
            push_line(&mut lines, i11, i01, line_col);
            push_line(&mut lines, i01, i00, line_col);
        }

        // Subtle local origin crosshair (+U / +V)
        let ch = s * 0.14;
        let sub_col = [line_col[0], line_col[1], line_col[2], line_col[3] * 0.58];
        push_line(&mut lines, pt(-ch, 0.0), pt(ch, 0.0), sub_col);
        push_line(&mut lines, pt(0.0, -ch), pt(0.0, ch), sub_col);

        // 3D Normal Direction Arrow (+N) so Front/Back, Top/Bottom, Right/Left & tilted orientations are unmistakable
        let nlen = s * 0.26;
        let o = [f.origin[0] as f32, f.origin[1] as f32, f.origin[2] as f32];
        let tip = [
            (f.origin[0] + f.normal[0] * nlen) as f32,
            (f.origin[1] + f.normal[1] * nlen) as f32,
            (f.origin[2] + f.normal[2] * nlen) as f32,
        ];
        let arrow_col = [line_col[0], line_col[1], line_col[2], 0.95];
        push_line(&mut lines, o, tip, arrow_col);
        let head_back = nlen * 0.72;
        let head_w = nlen * 0.18;
        let fin1 = [
            (f.origin[0] + f.normal[0] * head_back + f.u_axis[0] * head_w) as f32,
            (f.origin[1] + f.normal[1] * head_back + f.u_axis[1] * head_w) as f32,
            (f.origin[2] + f.normal[2] * head_back + f.u_axis[2] * head_w) as f32,
        ];
        let fin2 = [
            (f.origin[0] + f.normal[0] * head_back - f.u_axis[0] * head_w) as f32,
            (f.origin[1] + f.normal[1] * head_back - f.u_axis[1] * head_w) as f32,
            (f.origin[2] + f.normal[2] * head_back - f.u_axis[2] * head_w) as f32,
        ];
        push_line(&mut lines, tip, fin1, arrow_col);
        push_line(&mut lines, tip, fin2, arrow_col);
    }

    (lines, quads)
}

/// Per-instance GPU transform & metadata record for 1-draw-call assembly GPU Instancing
/// (`draw_indexed(0..index_count, 0, 0..instance_count)`).
#[repr(C)]
#[derive(Copy, Clone, Debug, bytemuck::Pod, bytemuck::Zeroable)]
pub struct InstanceRaw {
    pub model_col0: [f32; 4],
    pub model_col1: [f32; 4],
    pub model_col2: [f32; 4],
    pub model_col3: [f32; 4],
    pub color_tint: [f32; 4],
    pub instance_id: u32,
    pub flags: u32,
    pub _pad: [u32; 2],
}

impl InstanceRaw {
    /// Builds an `InstanceRaw` from extrinsic XYZ Euler degrees (`M = T * Rz * Ry * Rx`),
    /// matching OCCT's `transform_shape` and `AssemblyDocument`'s `Quat::from_euler_xyz_deg`.
    pub fn from_pose(
        translation_mm: [f64; 3],
        rotation_deg: [f64; 3],
        color_rgb: [f32; 3],
        instance_id: u32,
        flags: u32,
    ) -> Self {
        let model = Mat4::from_translation(Vec3::new(
            translation_mm[0] as f32,
            translation_mm[1] as f32,
            translation_mm[2] as f32,
        )) * Mat4::from_rotation_z(rotation_deg[2].to_radians() as f32)
            * Mat4::from_rotation_y(rotation_deg[1].to_radians() as f32)
            * Mat4::from_rotation_x(rotation_deg[0].to_radians() as f32);
        let cols = model.to_cols_array_2d();
        Self {
            model_col0: cols[0],
            model_col1: cols[1],
            model_col2: cols[2],
            model_col3: cols[3],
            color_tint: [color_rgb[0], color_rgb[1], color_rgb[2], 1.0],
            instance_id,
            flags,
            _pad: [0; 2],
        }
    }

    /// Builds an `InstanceRaw` from an exact column-major `f64` world transform shifted by
    /// floating-origin `origin_shift_mm` in `f64` before `f32` GPU upload.
    pub fn from_mat4_shifted_f64(
        world_transform_f64: &[[f64; 4]; 4],
        origin_shift_mm: [f64; 3],
        color_rgb: [f32; 3],
        instance_id: u32,
        flags: u32,
    ) -> Self {
        Self {
            model_col0: [
                world_transform_f64[0][0] as f32,
                world_transform_f64[0][1] as f32,
                world_transform_f64[0][2] as f32,
                0.0,
            ],
            model_col1: [
                world_transform_f64[1][0] as f32,
                world_transform_f64[1][1] as f32,
                world_transform_f64[1][2] as f32,
                0.0,
            ],
            model_col2: [
                world_transform_f64[2][0] as f32,
                world_transform_f64[2][1] as f32,
                world_transform_f64[2][2] as f32,
                0.0,
            ],
            model_col3: [
                (world_transform_f64[3][0] - origin_shift_mm[0]) as f32,
                (world_transform_f64[3][1] - origin_shift_mm[1]) as f32,
                (world_transform_f64[3][2] - origin_shift_mm[2]) as f32,
                1.0,
            ],
            color_tint: [color_rgb[0], color_rgb[1], color_rgb[2], 1.0],
            instance_id,
            flags,
            _pad: [0; 2],
        }
    }

    pub fn identity(color_rgb: [f32; 3], instance_id: u32, flags: u32) -> Self {
        Self::from_pose([0.0; 3], [0.0; 3], color_rgb, instance_id, flags)
    }

    /// Builds a coarse LOD bounding-box instance transforming the unit cube `[-0.5, 0.5]^3`
    /// onto exact world AABB `[bmin, bmax]`.
    pub fn from_aabb_box(
        bmin: [f32; 3],
        bmax: [f32; 3],
        color_rgb: [f32; 3],
        instance_id: u32,
        flags: u32,
    ) -> Self {
        let center = Vec3::new(
            0.5 * (bmin[0] + bmax[0]),
            0.5 * (bmin[1] + bmax[1]),
            0.5 * (bmin[2] + bmax[2]),
        );
        let size = Vec3::new(
            (bmax[0] - bmin[0]).max(0.1),
            (bmax[1] - bmin[1]).max(0.1),
            (bmax[2] - bmin[2]).max(0.1),
        );
        let model = Mat4::from_translation(center) * Mat4::from_scale(size);
        let cols = model.to_cols_array_2d();
        Self {
            model_col0: cols[0],
            model_col1: cols[1],
            model_col2: cols[2],
            model_col3: cols[3],
            color_tint: [color_rgb[0], color_rgb[1], color_rgb[2], 1.0],
            instance_id,
            flags,
            _pad: [0; 2],
        }
    }
}

/// 6-plane camera view frustum extracted via Gribb-Hartmann from a column-major `view_proj` matrix
/// (wgpu NDC clip depth `z in [0, 1]`).
#[derive(Debug, Clone, Copy)]
pub struct FrustumPlanes {
    /// Plane equations `(nx, ny, nz, d)` pointing inward (`n . p + d >= 0` is inside).
    pub planes: [[f32; 4]; 6],
}

impl FrustumPlanes {
    pub fn from_view_proj(vp: Mat4) -> Self {
        let r0 = vp.row(0);
        let r1 = vp.row(1);
        let r2 = vp.row(2);
        let r3 = vp.row(3);
        let raw = [
            r3 + r0, // Left
            r3 - r0, // Right
            r3 + r1, // Bottom
            r3 - r1, // Top
            r2,      // Near (wgpu z >= 0)
            r3 - r2, // Far  (wgpu z <= w)
        ];
        let mut planes = [[0.0_f32; 4]; 6];
        for (i, p) in raw.iter().enumerate() {
            let len = (p.x * p.x + p.y * p.y + p.z * p.z).sqrt().max(1e-8);
            planes[i] = [p.x / len, p.y / len, p.z / len, p.w / len];
        }
        Self { planes }
    }

    /// Exact positive-vertex AABB frustum test (`true` if AABB intersects or lies inside frustum).
    pub fn aabb_visible(&self, bmin: [f32; 3], bmax: [f32; 3]) -> bool {
        for p in &self.planes {
            let px = if p[0] >= 0.0 { bmax[0] } else { bmin[0] };
            let py = if p[1] >= 0.0 { bmax[1] } else { bmin[1] };
            let pz = if p[2] >= 0.0 { bmax[2] } else { bmin[2] };
            if p[0] * px + p[1] * py + p[2] * pz + p[3] < 0.0 {
                return false;
            }
        }
        true
    }
}

/// Shared 24-vertex, 12-triangle unit cube `[-0.5, 0.5]^3` used for distance-based Coarse LOD batching.
pub fn unit_cube_lod_mesh() -> Arc<RenderMesh> {
    let faces_spec: [([f32; 3], [[f32; 3]; 4]); 6] = [
        (
            [0.0, 0.0, 1.0],
            [
                [-0.5, -0.5, 0.5],
                [0.5, -0.5, 0.5],
                [0.5, 0.5, 0.5],
                [-0.5, 0.5, 0.5],
            ],
        ),
        (
            [0.0, 0.0, -1.0],
            [
                [0.5, -0.5, -0.5],
                [-0.5, -0.5, -0.5],
                [-0.5, 0.5, -0.5],
                [0.5, 0.5, -0.5],
            ],
        ),
        (
            [1.0, 0.0, 0.0],
            [
                [0.5, -0.5, 0.5],
                [0.5, -0.5, -0.5],
                [0.5, 0.5, -0.5],
                [0.5, 0.5, 0.5],
            ],
        ),
        (
            [-1.0, 0.0, 0.0],
            [
                [-0.5, -0.5, -0.5],
                [-0.5, -0.5, 0.5],
                [-0.5, 0.5, 0.5],
                [-0.5, 0.5, -0.5],
            ],
        ),
        (
            [0.0, 1.0, 0.0],
            [
                [-0.5, 0.5, 0.5],
                [0.5, 0.5, 0.5],
                [0.5, 0.5, -0.5],
                [-0.5, 0.5, -0.5],
            ],
        ),
        (
            [0.0, -1.0, 0.0],
            [
                [-0.5, -0.5, -0.5],
                [0.5, -0.5, -0.5],
                [0.5, -0.5, 0.5],
                [-0.5, -0.5, 0.5],
            ],
        ),
    ];
    let mut positions = Vec::with_capacity(24);
    let mut normals = Vec::with_capacity(24);
    let mut vert_face_ids = Vec::with_capacity(24);
    let mut indices = Vec::with_capacity(36);
    for (fi, (n, quad)) in faces_spec.iter().enumerate() {
        let base = positions.len() as u32;
        for &p in quad {
            positions.push(p);
            normals.push(*n);
            vert_face_ids.push((fi + 1) as u32);
        }
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    Arc::new(RenderMesh {
        positions,
        normals,
        vert_face_ids,
        indices,
        edge_positions: Vec::new(),
        edge_segment_ids: Vec::new(),
        faces: Vec::new(),
        edges: Vec::new(),
        origin_offset_mm: [0.0; 3],
        local_positions: Vec::new(),
        local_edge_positions: Vec::new(),
    })
}

/// Deduplicated GPU-instanced mesh batch (1 shared vertex/index buffer + N instance transforms).
#[derive(Clone)]
pub struct InstancedMeshBatch {
    pub geometry_key: u64,
    pub local_mesh: Arc<RenderMesh>,
    pub instances: Vec<InstanceRaw>,
}

/// Live GPU instancing & Frustum/LOD telemetry reported in the Assembly Workspace status bar.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct InstancingStats {
    pub unique_meshes: usize,
    pub total_instances: usize,
    pub visible_instances: usize,
    pub culled_instances: usize,
    pub lod_instances: usize,
    pub draw_calls_saved: usize,
    pub total_triangles_rendered: usize,
    pub unique_mesh_triangles: usize,
}

/// Groups an `AssemblyBuildOutput` into GPU-instanced batches by `geometry_key` so identical
/// parts (e.g. 50 DIN 912 bolts) render in a single `draw_indexed(0..idx, 0, 0..N)` GPU call.
#[cfg(test)]
pub fn build_instanced_assembly_batches(
    out: &hainbuch_core::assembly::AssemblyBuildOutput,
    asm: &hainbuch_core::assembly::AssemblyDocument,
    selected_comp: Option<u32>,
) -> (Vec<InstancedMeshBatch>, RenderMesh, InstancingStats) {
    let colliding_ids: std::collections::HashSet<u32> = out
        .collisions
        .iter()
        .filter(|c| c.report.interferes)
        .flat_map(|c| [c.comp_a_id, c.comp_b_id])
        .collect();

    let mut batch_order: Vec<u64> = Vec::new();
    let mut batch_map: std::collections::HashMap<u64, InstancedMeshBatch> =
        std::collections::HashMap::new();
    let total_edge_verts: usize = out
        .components
        .iter()
        .map(|c| c.mesh.edge_positions.len())
        .sum();
    let mut edge_only_mesh = RenderMesh {
        positions: Vec::new(),
        normals: Vec::new(),
        vert_face_ids: Vec::new(),
        indices: Vec::new(),
        edge_positions: Vec::with_capacity(total_edge_verts),
        edge_segment_ids: Vec::with_capacity(total_edge_verts),
        faces: Vec::new(),
        edges: Vec::new(),
        origin_offset_mm: [0.0; 3],
        local_positions: Vec::new(),
        local_edge_positions: Vec::new(),
    };

    let mut total_instances = 0usize;
    let mut total_triangles_rendered = 0usize;

    for comp in &out.components {
        append_component_world_edges(&mut edge_only_mesh, comp, [0.0; 3]);

        let is_col = colliding_ids.contains(&comp.id) || comp.interferes;
        let is_sel = selected_comp == Some(comp.id);
        let raw_col = asm
            .components
            .iter()
            .find(|c| c.id == comp.id)
            .map(|c| c.color)
            .unwrap_or(comp.color);
        let col = if is_col {
            [0.86, 0.14, 0.16]
        } else if is_sel {
            [
                raw_col[0] * 0.55 + 0.09 * 0.45,
                raw_col[1] * 0.55 + 0.42 * 0.45,
                raw_col[2] * 0.55 + 0.88 * 0.45,
            ]
        } else {
            raw_col
        };
        let flags = u32::from(is_sel) | (u32::from(is_col) << 1);

        if let Some(ref local_mesh) = comp.local_mesh {
            if local_mesh.positions.is_empty() || local_mesh.indices.is_empty() {
                continue;
            }
            let inst =
                InstanceRaw::from_pose(comp.translation_mm, comp.rotation_deg, col, comp.id, flags);
            let key = comp.geometry_key;
            if let Some(existing) = batch_map.get_mut(&key) {
                existing.instances.push(inst);
            } else {
                batch_order.push(key);
                batch_map.insert(
                    key,
                    InstancedMeshBatch {
                        geometry_key: key,
                        local_mesh: Arc::clone(local_mesh),
                        instances: vec![inst],
                    },
                );
            }
            total_instances += 1;
            total_triangles_rendered += local_mesh.indices.len() / 3;
        } else if !comp.mesh.positions.is_empty() && !comp.mesh.indices.is_empty() {
            // Fallback for mirrored or assembly-machined components: 1-instance identity batch
            let key = (comp.id as u64) | (1u64 << 62);
            let inst = InstanceRaw::identity(col, comp.id, flags);
            batch_order.push(key);
            total_triangles_rendered += comp.mesh.indices.len() / 3;
            batch_map.insert(
                key,
                InstancedMeshBatch {
                    geometry_key: key,
                    local_mesh: Arc::new(comp.mesh.clone()),
                    instances: vec![inst],
                },
            );
            total_instances += 1;
        }
    }

    let mut batches = Vec::with_capacity(batch_order.len());
    let mut unique_mesh_triangles = 0usize;
    for k in batch_order {
        if let Some(b) = batch_map.remove(&k) {
            unique_mesh_triangles += b.local_mesh.indices.len() / 3;
            batches.push(b);
        }
    }
    let unique_meshes = batches.len();
    let stats = InstancingStats {
        unique_meshes,
        total_instances,
        visible_instances: total_instances,
        culled_instances: 0,
        lod_instances: 0,
        draw_calls_saved: total_instances.saturating_sub(unique_meshes),
        total_triangles_rendered,
        unique_mesh_triangles,
    };
    (batches, edge_only_mesh, stats)
}

fn append_component_world_edges(
    edge_only_mesh: &mut RenderMesh,
    comp: &hainbuch_core::assembly::ComponentRenderData,
    origin_shift_mm: [f64; 3],
) {
    if comp.leaf_instances.len() > 1 {
        for leaf in &comp.leaf_instances {
            let lm = &leaf.local_mesh;
            if lm.edge_positions.is_empty() {
                continue;
            }
            let m = &leaf.world_transform_f64;
            edge_only_mesh
                .edge_positions
                .reserve(lm.edge_positions.len());
            edge_only_mesh
                .edge_segment_ids
                .reserve(lm.edge_positions.len());
            for i in 0..lm.edge_positions.len() {
                if let Some(lp) = lm.edge_world_position_f64(i) {
                    let wp = hainbuch_core::assembly::mat4_transform_point_f64(m, lp);
                    edge_only_mesh.edge_positions.push([
                        (wp[0] - origin_shift_mm[0]) as f32,
                        (wp[1] - origin_shift_mm[1]) as f32,
                        (wp[2] - origin_shift_mm[2]) as f32,
                    ]);
                    edge_only_mesh.edge_segment_ids.push(
                        lm.edge_segment_ids
                            .get(i)
                            .copied()
                            .unwrap_or(0)
                            .saturating_add(leaf.edge_id_offset),
                    );
                }
            }
        }
        return;
    }
    if !comp.mesh.edge_positions.is_empty() {
        edge_only_mesh
            .edge_positions
            .reserve(comp.mesh.edge_positions.len());
        for i in 0..comp.mesh.edge_positions.len() {
            if let Some(rel_p) = comp.mesh.edge_position_relative_to_f64(i, origin_shift_mm) {
                edge_only_mesh.edge_positions.push(rel_p);
                edge_only_mesh
                    .edge_segment_ids
                    .push(comp.mesh.edge_segment_ids.get(i).copied().unwrap_or(0));
            }
        }
    } else if let Some(ref lm) = comp.local_mesh {
        if !lm.edge_positions.is_empty() {
            let rel_t = [
                (comp.translation_mm[0] - origin_shift_mm[0]) as f32,
                (comp.translation_mm[1] - origin_shift_mm[1]) as f32,
                (comp.translation_mm[2] - origin_shift_mm[2]) as f32,
            ];
            let model = Mat4::from_translation(Vec3::from_array(rel_t))
                * Mat4::from_rotation_z(comp.rotation_deg[2].to_radians() as f32)
                * Mat4::from_rotation_y(comp.rotation_deg[1].to_radians() as f32)
                * Mat4::from_rotation_x(comp.rotation_deg[0].to_radians() as f32);
            edge_only_mesh
                .edge_positions
                .reserve(lm.edge_positions.len());
            edge_only_mesh
                .edge_segment_ids
                .reserve(lm.edge_positions.len());
            for (i, &lp) in lm.edge_positions.iter().enumerate() {
                let wp = model.transform_point3(Vec3::from_array(lp));
                edge_only_mesh.edge_positions.push(wp.to_array());
                edge_only_mesh
                    .edge_segment_ids
                    .push(lm.edge_segment_ids.get(i).copied().unwrap_or(0));
            }
        }
    }
}

/// Large-Assembly (1,000+ instances) GPU batcher with camera-relative Floating-Origin transform,
/// 6-plane Frustum Culling, and distance-based Coarse LOD proxy switching: off-screen components
/// are culled before GPU upload, and distant components (`dist > lod_distance_mm`) collapse into
/// a single shared unit-cube LOD draw call in floating-origin-shifted coordinates.
#[cfg(test)]
pub fn build_culled_lod_assembly_batches(
    out: &hainbuch_core::assembly::AssemblyBuildOutput,
    asm: &hainbuch_core::assembly::AssemblyDocument,
    selected_comp: Option<u32>,
    camera: &OrbitCamera,
    aspect: f32,
    lod_distance_mm: f32,
    enable_culling: bool,
) -> (Vec<InstancedMeshBatch>, RenderMesh, InstancingStats) {
    let empty_hidden = std::collections::HashSet::new();
    build_culled_lod_assembly_batches_with_visibility(
        out,
        asm,
        &empty_hidden,
        selected_comp,
        camera,
        aspect,
        lod_distance_mm,
        enable_culling,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn build_culled_lod_assembly_batches_with_visibility(
    out: &hainbuch_core::assembly::AssemblyBuildOutput,
    asm: &hainbuch_core::assembly::AssemblyDocument,
    hidden_comp_ids: &std::collections::HashSet<u32>,
    selected_comp: Option<u32>,
    camera: &OrbitCamera,
    aspect: f32,
    lod_distance_mm: f32,
    enable_culling: bool,
) -> (Vec<InstancedMeshBatch>, RenderMesh, InstancingStats) {
    let fo = camera.floating_origin_frame(aspect.max(0.1));
    let frustum = FrustumPlanes::from_view_proj(fo.view_proj_rel);
    let shift = fo.origin_shift_mm;

    let colliding_ids: std::collections::HashSet<u32> = out
        .collisions
        .iter()
        .filter(|c| c.report.interferes)
        .flat_map(|c| [c.comp_a_id, c.comp_b_id])
        .collect();

    let mut batch_order: Vec<u64> = Vec::new();
    let mut batch_map: std::collections::HashMap<u64, InstancedMeshBatch> =
        std::collections::HashMap::new();
    let mut lod_instances_vec: Vec<InstanceRaw> = Vec::new();
    let mut edge_only_mesh = RenderMesh::default();

    let mut total_instances = 0usize;
    let mut visible_instances = 0usize;
    let mut culled_instances = 0usize;
    let mut lod_instances = 0usize;
    let mut total_triangles_rendered = 0usize;

    for comp in &out.components {
        if hidden_comp_ids.contains(&comp.id) {
            continue;
        }
        let has_leaves = !comp.leaf_instances.is_empty();
        let has_local = comp
            .local_mesh
            .as_ref()
            .is_some_and(|m| !m.positions.is_empty() && !m.indices.is_empty());
        let has_world = !comp.mesh.positions.is_empty() && !comp.mesh.indices.is_empty();
        if !has_leaves && !has_local && !has_world {
            continue;
        }
        total_instances += 1;

        // Compute floating-origin-shifted AABB in f64 BEFORE f32 conversion to prevent jitter
        // at large multi-meter world offsets (> 1,000 mm).
        let (mut bmin_rel, mut bmax_rel) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
        let rel_translation_mm = [
            comp.translation_mm[0] - shift[0],
            comp.translation_mm[1] - shift[1],
            comp.translation_mm[2] - shift[2],
        ];
        if has_leaves {
            for leaf in &comp.leaf_instances {
                for k in 0..3 {
                    bmin_rel[k] = bmin_rel[k].min((leaf.world_bbox_min_f64[k] - shift[k]) as f32);
                    bmax_rel[k] = bmax_rel[k].max((leaf.world_bbox_max_f64[k] - shift[k]) as f32);
                }
            }
        } else if let Some(ref lm) = comp.local_mesh {
            let mut lmin = [f32::INFINITY; 3];
            let mut lmax = [f32::NEG_INFINITY; 3];
            for p in &lm.positions {
                for k in 0..3 {
                    lmin[k] = lmin[k].min(p[k]);
                    lmax[k] = lmax[k].max(p[k]);
                }
            }
            let model_rel = Mat4::from_translation(fo.shift_point_f64(comp.translation_mm))
                * Mat4::from_rotation_z(comp.rotation_deg[2].to_radians() as f32)
                * Mat4::from_rotation_y(comp.rotation_deg[1].to_radians() as f32)
                * Mat4::from_rotation_x(comp.rotation_deg[0].to_radians() as f32);
            for cx in [lmin[0], lmax[0]] {
                for cy in [lmin[1], lmax[1]] {
                    for cz in [lmin[2], lmax[2]] {
                        let wp = model_rel.transform_point3(Vec3::new(cx, cy, cz));
                        bmin_rel[0] = bmin_rel[0].min(wp.x);
                        bmin_rel[1] = bmin_rel[1].min(wp.y);
                        bmin_rel[2] = bmin_rel[2].min(wp.z);
                        bmax_rel[0] = bmax_rel[0].max(wp.x);
                        bmax_rel[1] = bmax_rel[1].max(wp.y);
                        bmax_rel[2] = bmax_rel[2].max(wp.z);
                    }
                }
            }
        } else if !comp.mesh.positions.is_empty() {
            for idx in 0..comp.mesh.positions.len() {
                if let Some(rel_p) = comp.mesh.position_relative_to_f64(idx, shift) {
                    for k in 0..3 {
                        bmin_rel[k] = bmin_rel[k].min(rel_p[k]);
                        bmax_rel[k] = bmax_rel[k].max(rel_p[k]);
                    }
                }
            }
        }

        if enable_culling && !frustum.aabb_visible(bmin_rel, bmax_rel) {
            culled_instances += 1;
            continue;
        }
        visible_instances += 1;

        let center_rel = Vec3::new(
            0.5 * (bmin_rel[0] + bmax_rel[0]),
            0.5 * (bmin_rel[1] + bmax_rel[1]),
            0.5 * (bmin_rel[2] + bmax_rel[2]),
        );
        let dist = fo.eye_rel.distance(center_rel);
        let is_col = colliding_ids.contains(&comp.id) || comp.interferes;
        let is_sel = selected_comp == Some(comp.id);
        let raw_col = asm
            .components
            .iter()
            .find(|c| c.id == comp.id)
            .map(|c| c.color)
            .unwrap_or(comp.color);
        let col = if is_col {
            [0.86, 0.14, 0.16]
        } else if is_sel {
            [
                raw_col[0] * 0.55 + 0.09 * 0.45,
                raw_col[1] * 0.55 + 0.42 * 0.45,
                raw_col[2] * 0.55 + 0.88 * 0.45,
            ]
        } else {
            raw_col
        };
        let flags = u32::from(is_sel) | (u32::from(is_col) << 1);

        // Switch distant unselected components to Coarse LOD bounding-box batch
        if lod_distance_mm > 0.0 && dist > lod_distance_mm && !is_sel {
            lod_instances_vec.push(InstanceRaw::from_aabb_box(
                bmin_rel, bmax_rel, col, comp.id, flags,
            ));
            lod_instances += 1;
            total_triangles_rendered += 12;
            continue;
        }

        append_component_world_edges(&mut edge_only_mesh, comp, shift);

        if comp.leaf_instances.len() > 1 && comp.leaf_instances.iter().all(|l| !l.mirrored) {
            for leaf in &comp.leaf_instances {
                let lm = &leaf.local_mesh;
                if lm.positions.is_empty() || lm.indices.is_empty() {
                    continue;
                }
                let inst = InstanceRaw::from_mat4_shifted_f64(
                    &leaf.world_transform_f64,
                    shift,
                    col,
                    comp.id,
                    flags,
                );
                let key = leaf.geometry_key;
                if let Some(existing) = batch_map.get_mut(&key) {
                    existing.instances.push(inst);
                } else {
                    batch_order.push(key);
                    batch_map.insert(
                        key,
                        InstancedMeshBatch {
                            geometry_key: key,
                            local_mesh: Arc::clone(lm),
                            instances: vec![inst],
                        },
                    );
                }
                total_triangles_rendered += lm.indices.len() / 3;
            }
        } else if let Some(ref local_mesh) = comp.local_mesh {
            let inst =
                InstanceRaw::from_pose(rel_translation_mm, comp.rotation_deg, col, comp.id, flags);
            let key = comp.geometry_key;
            if let Some(existing) = batch_map.get_mut(&key) {
                existing.instances.push(inst);
            } else {
                batch_order.push(key);
                batch_map.insert(
                    key,
                    InstancedMeshBatch {
                        geometry_key: key,
                        local_mesh: Arc::clone(local_mesh),
                        instances: vec![inst],
                    },
                );
            }
            total_triangles_rendered += local_mesh.indices.len() / 3;
        } else {
            let key = (comp.id as u64) | (1u64 << 62);
            let (inst_t, batch_mesh) = if comp.mesh.has_floating_origin_local() {
                // Upload lossless pre-shifted local vertices with f64-subtracted origin delta!
                let mut m = comp.mesh.clone();
                m.positions = m.local_positions.clone();
                (
                    [
                        comp.mesh.origin_offset_mm[0] - shift[0],
                        comp.mesh.origin_offset_mm[1] - shift[1],
                        comp.mesh.origin_offset_mm[2] - shift[2],
                    ],
                    Arc::new(m),
                )
            } else {
                (
                    [-shift[0], -shift[1], -shift[2]],
                    Arc::new(comp.mesh.clone()),
                )
            };
            let inst = InstanceRaw::from_pose(inst_t, [0.0; 3], col, comp.id, flags);
            batch_order.push(key);
            batch_map.insert(
                key,
                InstancedMeshBatch {
                    geometry_key: key,
                    local_mesh: batch_mesh,
                    instances: vec![inst],
                },
            );
            total_triangles_rendered += comp.mesh.indices.len() / 3;
        }
    }

    let mut batches: Vec<InstancedMeshBatch> = batch_order
        .into_iter()
        .filter_map(|k| batch_map.remove(&k))
        .collect();
    if !lod_instances_vec.is_empty() {
        batches.push(InstancedMeshBatch {
            geometry_key: 0xC0A5_E000_0001_u64,
            local_mesh: unit_cube_lod_mesh(),
            instances: lod_instances_vec,
        });
    }
    let unique_meshes = batches.len();
    let unique_mesh_triangles: usize = batches.iter().map(|b| b.local_mesh.indices.len() / 3).sum();
    let stats = InstancingStats {
        unique_meshes,
        total_instances,
        visible_instances,
        culled_instances,
        lod_instances,
        draw_calls_saved: total_instances.saturating_sub(unique_meshes),
        total_triangles_rendered,
        unique_mesh_triangles,
    };
    (batches, edge_only_mesh, stats)
}

/// Packs `(instance_id, face_id)` into a single `R32Uint` GPU ID-Picking pixel (`12-bit instance`, `20-bit face`).
#[allow(dead_code)]
pub fn pack_gpu_pick_id(instance_id: u32, face_id: u32) -> u32 {
    ((instance_id & 0x0FFF) << 20) | (face_id & 0x000F_FFFF)
}

/// Unpacks an `R32Uint` GPU ID-Picking pixel into `(instance_id, face_id)`.
#[allow(dead_code)]
pub fn unpack_gpu_pick_id(packed: u32) -> (u32, u32) {
    ((packed >> 20) & 0x0FFF, packed & 0x000F_FFFF)
}

/// GPU Instancing + `R32Uint` Offscreen ID-Picking WGSL shader (0 ms hover/pick for large assemblies).
#[allow(dead_code)]
const INSTANCED_ID_PICK_SHADER: &str = r#"
struct PickUniforms {
    view_proj: mat4x4<f32>,
};

@group(0) @binding(0)
var<uniform> pu: PickUniforms;

struct PickVsIn {
    @location(0) pos: vec3<f32>,
    @location(2) face_id: u32,
    @location(6) m0: vec4<f32>,
    @location(7) m1: vec4<f32>,
    @location(8) m2: vec4<f32>,
    @location(9) m3: vec4<f32>,
    @location(10) instance_id: u32,
};

struct PickVsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) @interpolate(flat) packed_id: u32,
};

@vertex
fn vs_pick(v: PickVsIn) -> PickVsOut {
    let model = mat4x4<f32>(v.m0, v.m1, v.m2, v.m3);
    var out: PickVsOut;
    out.clip_pos = pu.view_proj * (model * vec4<f32>(v.pos, 1.0));
    out.packed_id = ((v.instance_id & 0x0FFFu) << 20u) | (v.face_id & 0x000FFFFFu);
    return out;
}

@fragment
fn fs_pick(f: PickVsOut) -> @location(0) u32 {
    return f.packed_id;
}
"#;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wgsl_shaders_parse_and_validate_cleanly() {
        for (name, src) in [
            ("MESH_SHADER", MESH_SHADER),
            ("LINE_SHADER", LINE_SHADER),
            ("PLANE_QUAD_SHADER", PLANE_QUAD_SHADER),
            ("INSTANCED_ID_PICK_SHADER", INSTANCED_ID_PICK_SHADER),
        ] {
            let module = naga::front::wgsl::parse_str(src)
                .unwrap_or_else(|e| panic!("{name} WGSL parse failed:\n{}", e.emit_to_string(src)));
            let mut validator = naga::valid::Validator::new(
                naga::valid::ValidationFlags::all(),
                naga::valid::Capabilities::all(),
            );
            validator
                .validate(&module)
                .unwrap_or_else(|e| panic!("{name} WGSL validation failed: {e:?}"));
        }
        // Verify GPU ID-Picking bit-packing roundtrip
        let packed = pack_gpu_pick_id(1532, 48123);
        assert_eq!(unpack_gpu_pick_id(packed), (1532, 48123));
    }

    #[test]
    fn gpu_instancing_batches_20_identical_fasteners_into_one_draw_call() {
        use hainbuch_core::assembly::AssemblyDocument;
        use hainbuch_core::toolbox::{generate_toolbox_part_document, ToolboxSpec};
        use hainbuch_core::PartDocument;

        let mut asm = AssemblyDocument::empty("InstancedFlange20x");
        let flange = PartDocument::sample_hainbuch_flange();
        asm.add_part_component(
            "Spannflansch",
            "HB-FLANGE",
            flange,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.65, 0.68, 0.72],
        );
        let bolt = generate_toolbox_part_document(&ToolboxSpec::Din912SocketScrew {
            metric_size: 8,
            length_mm: 25.0,
        })
        .expect("DIN 912 M8x25");
        let bolt_id = asm.add_part_component(
            "DIN912_M8x25",
            "DIN912-M8x25",
            bolt,
            [45.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.45, 0.48, 0.52],
        );
        asm.add_circular_pattern(
            "Lochkreis_20x",
            bolt_id,
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            20,
            360.0,
        );
        let out = asm.solve_and_build(0.5);
        let (batches, edge_mesh, stats) = build_instanced_assembly_batches(&out, &asm, None);
        assert_eq!(stats.total_instances, 21);
        assert_eq!(
            stats.unique_meshes, 2,
            "1 flange + 20 identical DIN 912 bolts must collapse to 2 GPU instanced draw calls"
        );
        assert_eq!(stats.draw_calls_saved, 19);
        assert_eq!(batches.len(), 2);
        let bolt_batch = batches
            .iter()
            .find(|b| b.instances.len() == 20)
            .expect("20-instance fastener batch must exist");
        assert!(bolt_batch.local_mesh.indices.len() >= 12);
        assert!(!edge_mesh.edge_positions.is_empty());
    }

    #[test]
    fn cosmetic_thread_rings_generate_for_cosmetic_and_skip_modeled_3d() {
        let cosmetic = DetectedThread::explicit(
            4,
            "M8",
            8.0,
            1.25,
            6.8,
            16.0,
            [0.0, 10.0, 0.0],
            [0.0, 0.0, 1.0],
            true,
            false,
            false,
        );
        let modeled = DetectedThread::explicit(
            5,
            "M10",
            10.0,
            1.5,
            8.5,
            20.0,
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            false,
            false,
            true,
        );
        let mut heuristic_hint = DetectedThread::explicit(
            6,
            "M12x1.5",
            12.0,
            1.5,
            10.5,
            18.0,
            [20.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            true,
            false,
            false,
        );
        heuristic_hint.source = hainbuch_core::threads::ThreadDetectionSource::IsoCoreDrillMatch;
        let lines = build_cosmetic_thread_rings(&[cosmetic, modeled, heuristic_hint]);
        // 2 ends * 27 segments (270 deg) + 2 axial witness lines = 56 segments for the authoritative cosmetic thread only
        assert_eq!(lines.len(), 56);
    }

    #[test]
    fn large_1000_instance_assembly_frustum_culling_and_lod_collapses_draw_calls() {
        use hainbuch_core::assembly::{
            AssemblyBuildOutput, AssemblyDocument, AssemblySolveStatus, ComponentRenderData,
        };
        let cube = unit_cube_lod_mesh();
        let mut components = Vec::with_capacity(1000);
        // Build 1,000 instances on a 10x10x10 grid spanning [-500..1500] mm in X/Y/Z
        let mut id = 1u32;
        for iz in 0..10 {
            for iy in 0..10 {
                for ix in 0..10 {
                    let tx = (ix as f64) * 200.0 - 500.0;
                    let ty = (iy as f64) * 200.0 - 500.0;
                    let tz = (iz as f64) * 200.0 - 500.0;
                    components.push(ComponentRenderData {
                        id,
                        name: format!("Fastener_{id}"),
                        part_number: "DIN912-M8".into(),
                        mesh: RenderMesh::default(),
                        local_mesh: Some(Arc::clone(&cube)),
                        leaf_instances: Vec::new(),
                        geometry_key: 42,
                        color: [0.5, 0.55, 0.6],
                        translation_mm: [tx, ty, tz],
                        rotation_deg: [0.0, 0.0, 0.0],
                        mass_grams: 12.0,
                        volume_mm3: 1500.0,
                        interferes: false,
                        leaf_id: format!("root/comp_{id}#0"),
                        material_status:
                            hainbuch_core::MaterialAssignmentStatus::NativeDocumentAuthoritative,
                        verified_material: Some(hainbuch_core::MaterialKind::AlloySteel42CrMo4),
                        verified_mass_grams: Some(12.0),
                        source_drift_detected: false,
                    });
                    id += 1;
                }
            }
        }
        let out = AssemblyBuildOutput {
            components,
            collisions: Vec::new(),
            bom: Vec::new(),
            total_mass_grams: 12_000.0,
            center_of_gravity_mm: [0.0, 0.0, 0.0],
            min_clearance_mm: None,
            solve_status: AssemblySolveStatus::FullyConstrained,
            total_remaining_dof: 0,
            dof_status: std::collections::HashMap::new(),
            mate_diagnostics: Vec::new(),
            mate_residual_mm: 0.0,
            mate_angular_residual_deg: 0.0,
            compound_solid: None,
            exploded_compound_solid: None,
            component_parts: Vec::new(),
            in_context_resolved: Vec::new(),
            diagnostics: Vec::new(),
            missing_components: Vec::new(),
            material_warnings: Vec::new(),
            all_materials_verified: true,
            unverified_material_components: Vec::new(),
            verified_total_mass_grams: Some(12_000.0),
            verified_center_of_gravity_mm: Some([0.0, 0.0, 0.0]),
            elapsed_ms: 0.0,
        };
        let asm = AssemblyDocument::empty("Large1000Asm");
        let mut cam = OrbitCamera::default();
        cam.target = Vec3::new(0.0, 0.0, 0.0);
        cam.distance = 450.0;

        let (batches, _edges, stats) =
            build_culled_lod_assembly_batches(&out, &asm, None, &cam, 16.0 / 9.0, 700.0, true);
        assert_eq!(stats.total_instances, 1000);
        assert!(
            stats.culled_instances > 100,
            "Frustum culling should discard off-screen instances, culled={}",
            stats.culled_instances
        );
        assert!(
            stats.visible_instances > 0 && stats.visible_instances < 1000,
            "Expected partial frustum visibility, visible={}",
            stats.visible_instances
        );
        assert!(
            stats.lod_instances > 0,
            "Distant visible instances (>700 mm) must switch to coarse LOD batch"
        );
        assert!(
            batches.len() <= 2,
            "1,000 identical fasteners + coarse LOD batch must collapse to <= 2 GPU draw calls, got {}",
            batches.len()
        );
    }

    #[test]
    fn rotated_local_mesh_component_is_not_falsely_frustum_culled() {
        use hainbuch_core::assembly::{
            AssemblyBuildOutput, AssemblyDocument, AssemblySolveStatus, ComponentRenderData,
        };
        // Beam extending along local +X [600..700], translated to (0, -650, 0) and rotated +90 deg
        // around Z so its world tip lands right at (0, 0, 0) inside the camera frustum.
        let beam = Arc::new(RenderMesh {
            positions: vec![
                [600.0, -5.0, -5.0],
                [700.0, -5.0, -5.0],
                [700.0, 5.0, -5.0],
                [600.0, 5.0, 5.0],
            ],
            normals: vec![[0.0, 0.0, 1.0]; 4],
            indices: vec![0, 1, 2, 0, 2, 3],
            ..RenderMesh::default()
        });
        let comp = ComponentRenderData {
            id: 1,
            name: "RotatedBeam".into(),
            part_number: "RB-1".into(),
            mesh: RenderMesh::default(),
            local_mesh: Some(beam),
            leaf_instances: Vec::new(),
            geometry_key: 77,
            color: [0.6, 0.6, 0.65],
            translation_mm: [0.0, -650.0, 0.0],
            rotation_deg: [0.0, 0.0, 90.0],
            mass_grams: 100.0,
            volume_mm3: 10_000.0,
            interferes: false,
            leaf_id: "root/comp_1#0".into(),
            material_status: hainbuch_core::MaterialAssignmentStatus::NativeDocumentAuthoritative,
            verified_material: Some(hainbuch_core::MaterialKind::AlloySteel42CrMo4),
            verified_mass_grams: Some(100.0),
            source_drift_detected: false,
        };
        let out = AssemblyBuildOutput {
            components: vec![comp],
            collisions: Vec::new(),
            bom: Vec::new(),
            total_mass_grams: 100.0,
            center_of_gravity_mm: [0.0, 0.0, 0.0],
            min_clearance_mm: None,
            solve_status: AssemblySolveStatus::FullyConstrained,
            total_remaining_dof: 0,
            dof_status: std::collections::HashMap::new(),
            mate_diagnostics: Vec::new(),
            mate_residual_mm: 0.0,
            mate_angular_residual_deg: 0.0,
            compound_solid: None,
            exploded_compound_solid: None,
            component_parts: Vec::new(),
            in_context_resolved: Vec::new(),
            diagnostics: Vec::new(),
            missing_components: Vec::new(),
            material_warnings: Vec::new(),
            all_materials_verified: true,
            unverified_material_components: Vec::new(),
            verified_total_mass_grams: Some(100.0),
            verified_center_of_gravity_mm: Some([0.0, 0.0, 0.0]),
            elapsed_ms: 0.0,
        };
        let asm = AssemblyDocument::empty("RotCullTest");
        let mut cam = OrbitCamera::default();
        cam.target = Vec3::ZERO;
        cam.distance = 120.0;

        let (_batches, _edges, stats) =
            build_culled_lod_assembly_batches(&out, &asm, None, &cam, 1.5, 5000.0, true);
        assert_eq!(
            stats.visible_instances, 1,
            "Rotated component reaching camera target must remain visible under frustum culling"
        );
        assert_eq!(stats.culled_instances, 0);
    }

    #[test]
    fn pbr_material_metalness_roughness_mapping_and_clamping() {
        for metal in [
            MaterialKind::AlloySteel42CrMo4,
            MaterialKind::Aluminum6061,
            MaterialKind::Stainless304,
            MaterialKind::TitaniumTi6Al4V,
            MaterialKind::BrassCuZn39Pb3,
            MaterialKind::Inconel718,
            MaterialKind::MagnesiumAZ91D,
        ] {
            let (m, r) = pbr_params_for_material(metal);
            assert!(
                (0.75..=0.95).contains(&m),
                "metal {metal:?} metalness {m} out of expected metallic range"
            );
            assert!(
                (0.15..=0.45).contains(&r),
                "metal {metal:?} roughness {r} out of expected range"
            );
        }

        for polymer in [MaterialKind::PomDelrin, MaterialKind::RubberMotorsport] {
            let (m, r) = pbr_params_for_material(polymer);
            assert!(
                (0.04..=0.08).contains(&m),
                "polymer {polymer:?} metalness {m} out of dielectric range"
            );
            assert!(r >= 0.40);
        }

        // Override clamping
        let clamped_lo = resolve_pbr_params(MaterialKind::AlloySteel42CrMo4, Some((-0.5, 0.0)));
        assert_eq!(clamped_lo, [0.0, 0.04, 0.0, 0.0]);
        let clamped_hi = resolve_pbr_params(MaterialKind::AlloySteel42CrMo4, Some((1.7, 2.5)));
        assert_eq!(clamped_hi, [1.0, 1.0, 0.0, 0.0]);
        let preset_ov = resolve_pbr_params(MaterialKind::AlloySteel42CrMo4, Some((0.18, 0.32)));
        assert_eq!(preset_ov, [0.18, 0.32, 0.0, 0.0]);

        // Verify CadUniforms byte alignment (multiple of 16 bytes for WGSL std140 uniform buffer)
        assert_eq!(std::mem::size_of::<CadUniforms>() % 16, 0);
    }

    #[test]
    fn triangle_wireframe_segments_deduplicate_shared_edges() {
        let quad = RenderMesh {
            positions: vec![
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
                [10.0, 10.0, 0.0],
                [0.0, 10.0, 0.0],
            ],
            normals: vec![[0.0, 0.0, 1.0]; 4],
            indices: vec![0, 1, 2, 0, 2, 3],
            ..RenderMesh::default()
        };
        let segs = build_triangle_wireframe_segments(&quad);
        // 2 triangles sharing diagonal (0, 2) -> 5 unique undirected edges
        assert_eq!(segs.len(), 5);
        assert!(build_triangle_wireframe_segments(&RenderMesh::default()).is_empty());
    }

    #[test]
    fn v17_6_floating_origin_eliminates_f32_jitter_at_large_coordinates() {
        let mut cam = OrbitCamera::default();
        let origin_f64 = [100_000.000_25_f64, 50_000.0_f64, -75_000.0_f64];
        cam.set_target_f64(origin_f64);
        cam.distance = 80.0;

        let fo = cam.floating_origin_frame(16.0 / 9.0);
        assert!(
            fo.active,
            "Floating-origin frame must activate when target distance > 1,000 mm"
        );
        assert!(
            (fo.origin_shift_mm[0] - origin_f64[0]).abs() < 1e-12,
            "OrbitCamera must preserve full f64 target precision without f32 quantization"
        );

        // Two precision features separated by 0.005 mm (5 um) at 100,000 mm world coordinates:
        // floating-origin f64 subtraction preserves exact 5 um relative spacing!
        let p_a = [origin_f64[0], origin_f64[1], origin_f64[2]];
        let p_b = [origin_f64[0] + 0.005, origin_f64[1], origin_f64[2]];
        let rel_a = fo.shift_point_f64(p_a);
        let rel_b = fo.shift_point_f64(p_b);
        let delta_mm = (rel_b - rel_a).length();
        assert!(
            (delta_mm - 0.005_f32).abs() < 1e-6,
            "Floating-origin must preserve sub-micron delta at 100 m world offset, got {delta_mm}"
        );
        let clip_a = fo.project_world_f64(p_a);
        let clip_b = fo.project_world_f64(p_b);
        let ndc_a = clip_a.truncate() / clip_a.w;
        let ndc_b = clip_b.truncate() / clip_b.w;
        assert!(
            (ndc_b - ndc_a).length() > 1e-6 && ndc_a.is_finite() && ndc_b.is_finite(),
            "Floating-origin clip projection must cleanly resolve 5 um separation at 100 m offset"
        );

        // End-to-end GPU batcher verification: instanced component at origin_f64 + [5, 0, 0]
        // must pass floating-origin frustum culling and emit exact shifted translation [5, 0, 0]!
        let mut asm = hainbuch_core::assembly::AssemblyDocument::empty("FarFloor");
        let mut part = hainbuch_core::PartDocument::empty("Block");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 10.0, 10.0, false);
        let sk_id = part.push_feature(
            "Sk",
            hainbuch_core::FeatureKind::Sketch {
                plane: hainbuch_core::PlaneRef::new(hainbuch_core::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        part.push_feature(
            "Box",
            hainbuch_core::FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );
        asm.add_part_component(
            "FarBlock",
            "FB1",
            part,
            [origin_f64[0] + 5.0, origin_f64[1], origin_f64[2]],
            [0.0; 3],
            true,
            [0.7, 0.72, 0.75],
        );
        let out = asm.solve_and_build(0.5);
        let (batches, _edges, stats) =
            build_culled_lod_assembly_batches(&out, &asm, None, &cam, 16.0 / 9.0, 5000.0, true);
        assert_eq!(stats.visible_instances, 1);
        assert_eq!(batches.len(), 1);
        let tx = batches[0].instances[0].model_col3[0];
        let ty = batches[0].instances[0].model_col3[1];
        let tz = batches[0].instances[0].model_col3[2];
        assert!(
            (tx - 5.0).abs() < 1e-5 && ty.abs() < 1e-5 && tz.abs() < 1e-5,
            "GPU instance matrix must be floating-origin shifted to [5, 0, 0], got [{tx}, {ty}, {tz}]"
        );
    }

    #[test]
    fn c19c7_bug13_3d_metallic_lighting_stays_bright_across_light_dark_high_contrast() {
        use crate::ui::theme::{ThemeMode, ThemeTokens};

        // Reference CPU mirror of MESH_SHADER fs_main to verify deterministic metallic PBR luminance
        // across Light -> Dark -> HighContrast -> Light transitions on gamma-space Bgra8Unorm targets.
        fn smoothstep(edge0: f32, edge1: f32, x: f32) -> f32 {
            let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
            t * t * (3.0 - 2.0 * t)
        }
        fn studio_env_cpu(refl_dir: Vec3) -> Vec3 {
            let y = refl_dir.y.clamp(-1.0, 1.0);
            let zenith = Vec3::new(0.94, 0.96, 0.99);
            let horizon = Vec3::new(1.00, 1.00, 1.00);
            let ground = Vec3::new(0.62, 0.66, 0.72);
            let mut env = ground.lerp(horizon, smoothstep(-0.35, 0.08, y));
            env = env.lerp(zenith, smoothstep(0.08, 0.75, y));
            let sb1 = smoothstep(
                0.70,
                0.94,
                refl_dir.dot(Vec3::new(0.45, 0.82, 0.36).normalize()),
            );
            let sb2 = smoothstep(
                0.76,
                0.96,
                refl_dir.dot(Vec3::new(-0.72, 0.46, -0.52).normalize()),
            );
            let rim = smoothstep(
                0.60,
                0.92,
                refl_dir.dot(Vec3::new(0.15, -0.25, -0.95).normalize()),
            );
            env + Vec3::splat(0.58 * sb1 + 0.34 * sb2 + 0.24 * rim)
        }
        fn fresnel_schlick_cpu(cos_theta: f32, f0: Vec3) -> Vec3 {
            let m = (1.0 - cos_theta).clamp(0.0, 1.0);
            let m2 = m * m;
            f0 + (Vec3::ONE - f0) * (m2 * m2 * m)
        }
        fn pbr_light_cpu(
            n: Vec3,
            v: Vec3,
            l_dir: Vec3,
            radiance: Vec3,
            albedo: Vec3,
            (metalness, rough): (f32, f32),
            f0: Vec3,
        ) -> Vec3 {
            let ndotl = n.dot(l_dir).max(0.0);
            if ndotl <= 0.0 {
                return Vec3::ZERO;
            }
            let ndotv = n.dot(v).max(0.001);
            let h = (l_dir + v).normalize_or_zero();
            let ndoth = n.dot(h).max(0.0);
            let vdoth = v.dot(h).max(0.0);
            let alpha = rough * rough;
            let a2 = alpha * alpha;
            let d = ndoth * ndoth * (a2 - 1.0) + 1.0;
            let ndf = a2 / (std::f32::consts::PI * d * d + 1e-5);
            let k = (rough + 1.0) * (rough + 1.0) * 0.125;
            let geom =
                (ndotv / (ndotv * (1.0 - k) + k + 1e-5)) * (ndotl / (ndotl * (1.0 - k) + k + 1e-5));
            let fres = fresnel_schlick_cpu(vdoth, f0);
            let spec = (ndf * geom * fres) / (4.0 * ndotv * ndotl + 0.001);
            let kd = (Vec3::ONE - fres) * (1.0 - metalness);
            let diff = kd * albedo / std::f32::consts::PI;
            (diff + spec) * radiance * ndotl
        }
        fn eval_pbr_srgb(
            mat: MaterialKind,
            n: Vec3,
            v: Vec3,
            profile: StudioLightingProfile,
        ) -> [f32; 3] {
            let albedo_srgb = Vec3::from_array(mat.base_color());
            let albedo = Vec3::new(
                albedo_srgb.x.max(0.0).powf(2.2),
                albedo_srgb.y.max(0.0).powf(2.2),
                albedo_srgb.z.max(0.0).powf(2.2),
            );
            let (metalness, rough) = pbr_params_for_material(mat);
            let f0 = Vec3::splat(0.04).lerp(albedo, metalness);
            let key_dir = Vec3::new(0.55, 0.78, 0.45).normalize();
            let fill_dir = Vec3::new(-0.65, 0.35, -0.50).normalize();
            let rim_dir = Vec3::new(0.10, -0.45, -0.88).normalize();
            let lo = pbr_light_cpu(
                n,
                v,
                key_dir,
                Vec3::new(2.45, 2.42, 2.36),
                albedo,
                (metalness, rough),
                f0,
            ) + pbr_light_cpu(
                n,
                v,
                fill_dir,
                Vec3::new(1.05, 1.12, 1.24),
                albedo,
                (metalness, rough),
                f0,
            ) + pbr_light_cpu(
                n,
                v,
                rim_dir,
                Vec3::new(0.72, 0.78, 0.90),
                albedo,
                (metalness, rough),
                f0,
            );
            let ndotv = n.dot(v).max(0.001);
            let hemi_ao = 0.58 + 0.42 * (n.y * 0.5 + 0.5);
            let refl_dir = (-v) - 2.0 * (-v).dot(n) * n;
            let boost = profile.studio_boost.max(1.0);
            let env_col = studio_env_cpu(refl_dir);
            let env_fres = fresnel_schlick_cpu(ndotv, f0);
            let env_diff = albedo
                * (1.0 - metalness)
                * Vec3::new(0.42, 0.46, 0.52).lerp(Vec3::new(0.66, 0.70, 0.76), n.y * 0.5 + 0.5)
                * boost;
            let env_spec = env_col * env_fres * (1.0 - rough * 0.52) * 0.85 * boost;
            let metal_fill = albedo * metalness * 0.22 * boost;
            let clearcoat = (1.0 - ndotv).powi(4) * 0.14 * env_col * boost;
            let color_lin = (env_diff + env_spec + metal_fill + clearcoat) * hemi_ao + lo;
            let mapped = color_lin / (color_lin + Vec3::splat(0.42));
            let tonemapped = (mapped * 1.18).clamp(Vec3::ZERO, Vec3::ONE);
            [
                tonemapped.x.max(0.0).powf(1.0 / 2.2),
                tonemapped.y.max(0.0).powf(1.0 / 2.2),
                tonemapped.z.max(0.0).powf(1.0 / 2.2),
            ]
        }
        fn luma(rgb: [f32; 3]) -> f32 {
            0.2126 * rgb[0] + 0.7152 * rgb[1] + 0.0722 * rgb[2]
        }

        // 1. Shader contract checks
        assert!(MESH_SHADER.contains("u.pbr_params.z") && MESH_SHADER.contains("u.pbr_params.w"));
        assert!(LINE_SHADER.contains("u.eye_pos.w"));

        // 2. Theme lighting profile invariants across Light -> Dark -> HighContrast -> Light
        let p_light = studio_lighting_for_theme(ThemeMode::Light);
        let p_dark = studio_lighting_for_theme(ThemeMode::Dark);
        let p_hc = studio_lighting_for_theme(ThemeMode::HighContrast);
        let p_light_back = studio_lighting_for_theme(ThemeMode::Light);
        assert_eq!(
            p_light, p_light_back,
            "Light -> Dark -> Light must restore exact Light profile"
        );
        assert!(p_light.studio_boost >= 1.0);
        assert!(p_dark.studio_boost > p_light.studio_boost);
        assert!(p_hc.studio_boost >= p_dark.studio_boost);
        assert!(p_dark.edge_lift > 0.30 && p_hc.edge_lift >= p_dark.edge_lift);

        // 3. Machined AlloySteel42CrMo4 stays bright metallic across ALL faces and ALL themes!
        let iso_view = Vec3::new(1.0, 0.7, 1.0).normalize();
        let dark_bg_luma = {
            let tk = ThemeTokens::for_mode(ThemeMode::Dark);
            luma([
                f32::from(tk.viewport_bg_bottom[0]) / 255.0,
                f32::from(tk.viewport_bg_bottom[1]) / 255.0,
                f32::from(tk.viewport_bg_bottom[2]) / 255.0,
            ])
        };

        for (face_name, normal) in [
            ("top", Vec3::Y),
            ("front", Vec3::Z),
            ("right", Vec3::X),
            ("left_shadow", Vec3::NEG_X),
            ("back_shadow", Vec3::NEG_Z),
        ] {
            let l_light = luma(eval_pbr_srgb(
                MaterialKind::AlloySteel42CrMo4,
                normal,
                iso_view,
                p_light,
            ));
            let l_dark = luma(eval_pbr_srgb(
                MaterialKind::AlloySteel42CrMo4,
                normal,
                iso_view,
                p_dark,
            ));
            let l_hc = luma(eval_pbr_srgb(
                MaterialKind::AlloySteel42CrMo4,
                normal,
                iso_view,
                p_hc,
            ));
            let l_roundtrip = luma(eval_pbr_srgb(
                MaterialKind::AlloySteel42CrMo4,
                normal,
                iso_view,
                p_light_back,
            ));

            assert!(
                (l_light - l_roundtrip).abs() < 1e-6,
                "Light->Dark->Light roundtrip must preserve exact steel luminance on {face_name}"
            );
            assert!(
                l_dark >= l_light,
                "Switching Light->Dark MUST NOT darken steel face '{face_name}' (light={l_light:.3}, dark={l_dark:.3})"
            );
            assert!(
                l_dark >= 0.60,
                "Steel face '{face_name}' in Dark mode must stay bright metallic (>=0.60), got {l_dark:.3}"
            );
            assert!(
                l_hc >= 0.62,
                "Steel face '{face_name}' in HighContrast mode must stay bright metallic (>=0.62), got {l_hc:.3}"
            );
            assert!(
                l_dark - dark_bg_luma >= 0.42,
                "Steel face '{face_name}' must maintain clear contrast against dark backdrop (part={l_dark:.3}, bg={dark_bg_luma:.3})"
            );
        }

        // 4. Material contrast preserved: PomDelrin remains visibly darker than machined steel
        let steel_front = luma(eval_pbr_srgb(
            MaterialKind::AlloySteel42CrMo4,
            Vec3::Z,
            iso_view,
            p_dark,
        ));
        let pom_front = luma(eval_pbr_srgb(
            MaterialKind::PomDelrin,
            Vec3::Z,
            iso_view,
            p_dark,
        ));
        assert!(
            steel_front > pom_front + 0.12,
            "Metallic steel ({steel_front:.3}) must remain distinctly brighter than dark POM ({pom_front:.3})"
        );
    }
}
