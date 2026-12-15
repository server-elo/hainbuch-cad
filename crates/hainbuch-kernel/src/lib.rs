//! Safe Rust wrapper over the OpenCASCADE (OCCT) industrial B-Rep geometry kernel.

use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::path::Path;
use thiserror::Error;

#[cxx::bridge(namespace = "hainbuch")]
mod ffi {
    #[derive(Debug, Clone)]
    struct FaceMeta {
        id: u32,
        area: f64,
        cx: f32,
        cy: f32,
        cz: f32,
        nx: f32,
        ny: f32,
        nz: f32,
        is_planar: bool,
        is_cylindrical: bool,
        radius: f64,
        surface_type: u8,
        bmin_x: f32,
        bmin_y: f32,
        bmin_z: f32,
        bmax_x: f32,
        bmax_y: f32,
        bmax_z: f32,
    }

    #[derive(Debug, Clone)]
    struct EdgeMeta {
        id: u32,
        length: f64,
        mx: f32,
        my: f32,
        mz: f32,
        is_circular: bool,
        radius: f64,
        curve_type: u8,
        tx: f32,
        ty: f32,
        tz: f32,
        bmin_x: f32,
        bmin_y: f32,
        bmin_z: f32,
        bmax_x: f32,
        bmax_y: f32,
        bmax_z: f32,
        face_a: u32,
        face_b: u32,
    }

    #[derive(Debug, Clone)]
    struct TessellationResult {
        positions: Vec<f32>,
        normals: Vec<f32>,
        vert_face_ids: Vec<u32>,
        indices: Vec<u32>,
        edge_positions: Vec<f32>,
        edge_segment_ids: Vec<u32>,
        faces: Vec<FaceMeta>,
        edges: Vec<EdgeMeta>,
    }

    #[derive(Debug, Clone)]
    struct MassPropsResult {
        volume_mm3: f64,
        surface_area_mm2: f64,
        com_x: f64,
        com_y: f64,
        com_z: f64,
        bbox_min_x: f64,
        bbox_min_y: f64,
        bbox_min_z: f64,
        bbox_max_x: f64,
        bbox_max_y: f64,
        bbox_max_z: f64,
        num_faces: u32,
        num_edges: u32,
        num_solids: u32,
    }

    #[derive(Debug, Clone)]
    struct CollisionResult {
        min_distance_mm: f64,
        interferes: bool,
        interference_volume_mm3: f64,
        pa_x: f64,
        pa_y: f64,
        pa_z: f64,
        pb_x: f64,
        pb_y: f64,
        pb_z: f64,
    }

    #[derive(Debug, Clone)]
    struct HlrProjectionResult {
        visible_xy: Vec<f32>,
        hidden_xy: Vec<f32>,
        min_x: f64,
        min_y: f64,
        max_x: f64,
        max_y: f64,
    }

    #[derive(Debug, Clone)]
    struct FaceFrameResult {
        valid: bool,
        ox: f64,
        oy: f64,
        oz: f64,
        ux: f64,
        uy: f64,
        uz: f64,
        vx: f64,
        vy: f64,
        vz: f64,
        nx: f64,
        ny: f64,
        nz: f64,
    }

    unsafe extern "C++" {
        include!("occt_bridge.h");

        type ShapeHandle;

        fn make_box(
            dx: f64,
            dy: f64,
            dz: f64,
            ox: f64,
            oy: f64,
            oz: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn make_cylinder(
            radius: f64,
            height: f64,
            ox: f64,
            oy: f64,
            oz: f64,
            ax: f64,
            ay: f64,
            az: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn extrude_polygon(
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            pts_xy: &[f64],
            depth: f64,
            symmetric: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn extrude_circle(
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            cx: f64,
            cy: f64,
            radius: f64,
            depth: f64,
            symmetric: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn extrude_wire_segments(
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            seg_types: &[u8],
            seg_coords: &[f64],
            depth: f64,
            symmetric: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn revolve_polygon(
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            pts_xy: &[f64],
            ax_ox: f64,
            ax_oy: f64,
            ax_oz: f64,
            ax_dx: f64,
            ax_dy: f64,
            ax_dz: f64,
            angle_deg: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn boolean_fuse(a: &ShapeHandle, b: &ShapeHandle) -> Result<UniquePtr<ShapeHandle>>;
        fn boolean_cut(a: &ShapeHandle, b: &ShapeHandle) -> Result<UniquePtr<ShapeHandle>>;
        fn boolean_common(a: &ShapeHandle, b: &ShapeHandle) -> Result<UniquePtr<ShapeHandle>>;

        fn apply_fillet(
            shape: &ShapeHandle,
            edge_ids: &[u32],
            radius: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn apply_chamfer(
            shape: &ShapeHandle,
            edge_ids: &[u32],
            distance: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn apply_chamfer_two_dist(
            shape: &ShapeHandle,
            edge_ids: &[u32],
            dist1: f64,
            dist2: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn apply_shell(
            shape: &ShapeHandle,
            remove_face_ids: &[u32],
            thickness: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn make_loft_circles(
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            heights: &[f64],
            radii: &[f64],
            ruled: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn mirror_shape(
            shape: &ShapeHandle,
            ox: f64,
            oy: f64,
            oz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            fuse_with_original: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn make_sweep_pipe(
            spine_xyz: &[f64],
            profile_radius: f64,
            inner_radius: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn apply_draft_angle(
            shape: &ShapeHandle,
            ox: f64,
            oy: f64,
            oz: f64,
            dx: f64,
            dy: f64,
            dz: f64,
            angle_deg: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn linear_pattern_shape(
            shape: &ShapeHandle,
            count_x: u32,
            spacing_x: f64,
            count_z: u32,
            spacing_z: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn circular_pattern_shape(
            shape: &ShapeHandle,
            ax_ox: f64,
            ax_oy: f64,
            ax_oz: f64,
            ax_dx: f64,
            ax_dy: f64,
            ax_dz: f64,
            count: u32,
            total_angle_deg: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn make_loft_polygons(
            section_point_counts: &[u32],
            all_xyz: &[f64],
            ruled: bool,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn copy_shape(shape: &ShapeHandle) -> Result<UniquePtr<ShapeHandle>>;

        #[allow(clippy::too_many_arguments)]
        fn transform_shape(
            shape: &ShapeHandle,
            tx: f64,
            ty: f64,
            tz: f64,
            rx_deg: f64,
            ry_deg: f64,
            rz_deg: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn combine_compound(a: &ShapeHandle, b: &ShapeHandle) -> Result<UniquePtr<ShapeHandle>>;

        fn check_collision(a: &ShapeHandle, b: &ShapeHandle) -> CollisionResult;

        #[allow(clippy::too_many_arguments)]
        fn project_hlr_view(
            shape: &ShapeHandle,
            dir_x: f64,
            dir_y: f64,
            dir_z: f64,
            up_x: f64,
            up_y: f64,
            up_z: f64,
            deflection: f64,
        ) -> HlrProjectionResult;

        fn classify_points_in_solid(shape: &ShapeHandle, pts_xyz: &[f64]) -> Vec<u8>;

        fn get_planar_face_frame(shape: &ShapeHandle, face_id: u32) -> FaceFrameResult;

        fn get_cylindrical_face_tangent(
            shape: &ShapeHandle,
            face_id: u32,
            angle_deg: f64,
        ) -> FaceFrameResult;

        #[allow(clippy::too_many_arguments)]
        fn section_slice_2d(
            shape: &ShapeHandle,
            ox: f64,
            oy: f64,
            oz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            vx: f64,
            vy: f64,
            vz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            deflection: f64,
        ) -> HlrProjectionResult;

        fn section_half_space(
            shape: &ShapeHandle,
            nx: f64,
            ny: f64,
            nz: f64,
            offset: f64,
        ) -> Result<UniquePtr<ShapeHandle>>;

        fn tessellate_shape(
            shape: &ShapeHandle,
            linear_deflection: f64,
            angular_deflection: f64,
        ) -> TessellationResult;

        fn compute_mass_props(shape: &ShapeHandle) -> MassPropsResult;

        fn export_step_file(shape: &ShapeHandle, path: &str) -> Result<()>;
        fn import_step_file(path: &str) -> Result<UniquePtr<ShapeHandle>>;
        fn export_stl_file(shape: &ShapeHandle, path: &str, deflection: f64) -> Result<()>;
        fn export_iges_file(shape: &ShapeHandle, path: &str) -> Result<()>;
        fn export_brep_file(shape: &ShapeHandle, path: &str) -> Result<()>;
        fn export_brep_ascii(shape: &ShapeHandle) -> Result<String>;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum KernelErrorCode {
    NullShape,
    InvalidShape,
    NoSolid,
    ZeroVolume,
    InvalidInput,
    OperationFailed,
    Io,
}

#[derive(Debug, Clone, Error)]
#[error("{message}")]
pub struct KernelError {
    pub code: KernelErrorCode,
    pub message: String,
}

pub(crate) fn parse_kernel_message(raw: &str) -> KernelError {
    if let Some((prefix, rest)) = raw.split_once('|') {
        let code = match prefix {
            "E_NULL_SHAPE" => Some(KernelErrorCode::NullShape),
            "E_INVALID_SHAPE" => Some(KernelErrorCode::InvalidShape),
            "E_NO_SOLID" => Some(KernelErrorCode::NoSolid),
            "E_ZERO_VOLUME" => Some(KernelErrorCode::ZeroVolume),
            "E_INVALID_INPUT" => Some(KernelErrorCode::InvalidInput),
            "E_IO" => Some(KernelErrorCode::Io),
            "E_OPERATION_FAILED" => Some(KernelErrorCode::OperationFailed),
            _ => None,
        };
        if let Some(c) = code {
            return KernelError {
                code: c,
                message: rest.to_string(),
            };
        }
    }
    KernelError {
        code: KernelErrorCode::OperationFailed,
        message: raw.to_string(),
    }
}

impl From<cxx::Exception> for KernelError {
    fn from(e: cxx::Exception) -> Self {
        parse_kernel_message(e.what())
    }
}

/// 3D orthonormal coordinate frame for a sketch plane.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct PlaneFrame {
    pub origin: [f64; 3],
    pub u_axis: [f64; 3],
    pub v_axis: [f64; 3],
    pub normal: [f64; 3],
}

impl PlaneFrame {
    /// SolidWorks Front Plane (XY, normal +Z).
    pub fn front() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [0.0, 0.0, 1.0],
        }
    }

    /// Back Plane (XY, normal -Z, right-handed: u x v == n).
    pub fn back() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            u_axis: [-1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [0.0, 0.0, -1.0],
        }
    }

    /// SolidWorks Top Plane (XZ, normal +Y).
    pub fn top() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 0.0, -1.0],
            normal: [0.0, 1.0, 0.0],
        }
    }

    /// Bottom Plane (XZ, normal -Y, right-handed: u x v == n).
    pub fn bottom() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 0.0, 1.0],
            normal: [0.0, -1.0, 0.0],
        }
    }

    /// SolidWorks Right Plane (YZ, normal +X).
    pub fn right() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            u_axis: [0.0, 0.0, -1.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [1.0, 0.0, 0.0],
        }
    }

    /// Left Plane (YZ, normal -X, right-handed: u x v == n).
    pub fn left() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            u_axis: [0.0, 0.0, 1.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [-1.0, 0.0, 0.0],
        }
    }

    pub fn offset(&self, distance: f64) -> Self {
        Self {
            origin: [
                self.origin[0] + self.normal[0] * distance,
                self.origin[1] + self.normal[1] * distance,
                self.origin[2] + self.normal[2] * distance,
            ],
            ..*self
        }
    }

    /// Rotates the plane around its local U-axis by `angle_deg` degrees, preserving orthonormality.
    pub fn rotated_around_u(&self, angle_deg: f64) -> Self {
        if !angle_deg.is_finite() || angle_deg.abs() <= 1e-9 {
            return *self;
        }
        let rad = angle_deg.to_radians();
        let (s, c) = rad.sin_cos();
        let u = DVec3::from_array(self.u_axis).normalize_or_zero();
        let v = DVec3::from_array(self.v_axis);
        let n = DVec3::from_array(self.normal);
        let new_v = (v * c + n * s).normalize_or_zero();
        let new_n = u.cross(new_v).normalize_or_zero();
        if new_v.length_squared() < 0.5 || new_n.length_squared() < 0.5 {
            return *self;
        }
        Self {
            origin: self.origin,
            u_axis: u.to_array(),
            v_axis: new_v.to_array(),
            normal: new_n.to_array(),
        }
    }

    /// Rotates the plane around its local V-axis by `angle_deg` degrees, preserving orthonormality.
    pub fn rotated_around_v(&self, angle_deg: f64) -> Self {
        if !angle_deg.is_finite() || angle_deg.abs() <= 1e-9 {
            return *self;
        }
        let rad = angle_deg.to_radians();
        let (s, c) = rad.sin_cos();
        let u = DVec3::from_array(self.u_axis);
        let v = DVec3::from_array(self.v_axis).normalize_or_zero();
        let n = DVec3::from_array(self.normal);
        let new_u = (u * c - n * s).normalize_or_zero();
        let new_n = new_u.cross(v).normalize_or_zero();
        if new_u.length_squared() < 0.5 || new_n.length_squared() < 0.5 {
            return *self;
        }
        Self {
            origin: self.origin,
            u_axis: new_u.to_array(),
            v_axis: v.to_array(),
            normal: new_n.to_array(),
        }
    }

    /// Rotates the plane around both local U and local V axes (full 2-axis spatial orientation).
    pub fn rotated_uv(&self, angle_u_deg: f64, angle_v_deg: f64) -> Self {
        self.rotated_around_u(angle_u_deg).rotated_around_v(angle_v_deg)
    }

    /// Constructs the exact symmetric midplane between two planar frames (supports both parallel
    /// and angled planes; rejects degenerate coincident normals only when inputs are invalid).
    pub fn midplane(a: &Self, b: &Self) -> Option<Self> {
        let oa = DVec3::from_array(a.origin);
        let ob = DVec3::from_array(b.origin);
        let na = DVec3::from_array(a.normal).normalize_or_zero();
        let mut nb = DVec3::from_array(b.normal).normalize_or_zero();
        if !oa.is_finite() || !ob.is_finite() || na.length_squared() < 0.5 || nb.length_squared() < 0.5 {
            return None;
        }
        if na.dot(nb) < 0.0 {
            nb = -nb;
        }
        let n = (na + nb).normalize_or_zero();
        if n.length_squared() < 0.5 {
            return None;
        }
        let origin = (oa + ob) * 0.5;
        let cand_u = DVec3::from_array(a.u_axis);
        let mut u = cand_u - n * cand_u.dot(n);
        if u.length_squared() < 1e-6 {
            let fallback = if n.x.abs() < 0.85 { DVec3::X } else { DVec3::Y };
            u = fallback - n * fallback.dot(n);
        }
        let u = u.normalize();
        let v = n.cross(u).normalize();
        Some(Self {
            origin: origin.to_array(),
            u_axis: u.to_array(),
            v_axis: v.to_array(),
            normal: n.to_array(),
        })
    }

    /// Constructs a right-handed tangent plane to a cylinder at azimuth `angle_deg`.
    pub fn from_cylinder_tangent(
        axis_point: [f64; 3],
        axis_dir: [f64; 3],
        radius_mm: f64,
        angle_deg: f64,
    ) -> Option<Self> {
        if !radius_mm.is_finite() || radius_mm < 1e-4 || !angle_deg.is_finite() {
            return None;
        }
        let ap = DVec3::from_array(axis_point);
        let ax = DVec3::from_array(axis_dir).normalize_or_zero();
        if !ap.is_finite() || ax.length_squared() < 0.5 {
            return None;
        }
        let ref_v = if ax.x.abs() < 0.85 { DVec3::X } else { DVec3::Y };
        let e1 = (ref_v - ax * ref_v.dot(ax)).normalize();
        let e2 = ax.cross(e1).normalize();
        let (s, c) = angle_deg.to_radians().sin_cos();
        let n = (e1 * c + e2 * s).normalize();
        let origin = ap + n * radius_mm;
        let v = ax;
        let u = v.cross(n).normalize();
        Some(Self {
            origin: origin.to_array(),
            u_axis: u.to_array(),
            v_axis: v.to_array(),
            normal: n.to_array(),
        })
    }

    /// Constructs a right-handed orthonormal plane from three non-collinear 3D points.
    /// Origin = `p1`, +U = normalize(`p2 - p1`), +N = normalize((`p2 - p1`) x (`p3 - p1`)).
    pub fn from_three_points(p1: [f64; 3], p2: [f64; 3], p3: [f64; 3]) -> Option<Self> {
        let a = DVec3::from_array(p1);
        let b = DVec3::from_array(p2);
        let c = DVec3::from_array(p3);
        if !a.is_finite() || !b.is_finite() || !c.is_finite() {
            return None;
        }
        let d1 = b - a;
        let d2 = c - a;
        let l1 = d1.length();
        let l2 = d2.length();
        if l1 < 1e-6 || l2 < 1e-6 {
            return None;
        }
        let u = d1 / l1;
        let n_raw = d1.cross(d2);
        let n_len = n_raw.length();
        // Reject nearly collinear points (sin(theta) < 1e-5)
        if n_len < 1e-5 * l1 * l2 {
            return None;
        }
        let n = n_raw / n_len;
        let v = n.cross(u).normalize();
        Some(Self {
            origin: p1,
            u_axis: u.to_array(),
            v_axis: v.to_array(),
            normal: n.to_array(),
        })
    }

    pub fn to_world(&self, u: f64, v: f64) -> DVec3 {
        DVec3::from_array(self.origin)
            + DVec3::from_array(self.u_axis) * u
            + DVec3::from_array(self.v_axis) * v
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum CurveKind {
    Line,
    Circle,
    Ellipse,
    BSpline,
    #[default]
    Other,
}

impl CurveKind {
    fn from_u8(v: u8) -> Self {
        match v {
            0 => CurveKind::Line,
            1 => CurveKind::Circle,
            2 => CurveKind::Ellipse,
            3 => CurveKind::BSpline,
            _ => CurveKind::Other,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum SurfaceKind {
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    BSpline,
    #[default]
    Other,
}

impl SurfaceKind {
    fn from_u8(v: u8) -> Self {
        match v {
            0 => SurfaceKind::Plane,
            1 => SurfaceKind::Cylinder,
            2 => SurfaceKind::Cone,
            3 => SurfaceKind::Sphere,
            4 => SurfaceKind::Torus,
            5 => SurfaceKind::BSpline,
            _ => SurfaceKind::Other,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FaceInfo {
    pub id: u32,
    pub area_mm2: f64,
    pub centroid: [f32; 3],
    pub normal: [f32; 3],
    pub is_planar: bool,
    pub is_cylindrical: bool,
    pub radius_mm: f64,
    #[serde(default)]
    pub surface_type: SurfaceKind,
    #[serde(default)]
    pub bbox_min: [f32; 3],
    #[serde(default)]
    pub bbox_max: [f32; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EdgeInfo {
    pub id: u32,
    pub length_mm: f64,
    pub midpoint: [f32; 3],
    pub is_circular: bool,
    pub radius_mm: f64,
    #[serde(default)]
    pub curve_type: CurveKind,
    #[serde(default)]
    pub tangent: [f32; 3],
    #[serde(default)]
    pub bbox_min: [f32; 3],
    #[serde(default)]
    pub bbox_max: [f32; 3],
    #[serde(default)]
    pub face_ids: Vec<u32>,
    #[serde(default)]
    pub adjacent_normals: Vec<[f32; 3]>,
    #[serde(default)]
    pub adjacent_surface_types: Vec<SurfaceKind>,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct RenderMesh {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub vert_face_ids: Vec<u32>,
    pub indices: Vec<u32>,
    pub edge_positions: Vec<[f32; 3]>,
    pub edge_segment_ids: Vec<u32>,
    pub faces: Vec<FaceInfo>,
    pub edges: Vec<EdgeInfo>,
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct MassProperties {
    pub volume_mm3: f64,
    pub surface_area_mm2: f64,
    pub center_of_mass: [f64; 3],
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub num_faces: u32,
    pub num_edges: u32,
    pub num_solids: u32,
}

/// Owned B-Rep solid backed by OpenCASCADE `TopoDS_Shape`.
pub struct BrepSolid {
    inner: cxx::UniquePtr<ffi::ShapeHandle>,
}

// TopoDS_Shape handles are immutable once constructed and safe to transfer across threads.
unsafe impl Send for BrepSolid {}

impl BrepSolid {
    pub fn make_box(size: [f64; 3], origin: [f64; 3]) -> Result<Self, KernelError> {
        let inner = ffi::make_box(size[0], size[1], size[2], origin[0], origin[1], origin[2])?;
        Ok(Self { inner })
    }

    pub fn make_cylinder(
        radius: f64,
        height: f64,
        origin: [f64; 3],
        axis: [f64; 3],
    ) -> Result<Self, KernelError> {
        let inner = ffi::make_cylinder(
            radius, height, origin[0], origin[1], origin[2], axis[0], axis[1], axis[2],
        )?;
        Ok(Self { inner })
    }

    pub fn extrude_polygon(
        plane: PlaneFrame,
        points_2d: &[[f64; 2]],
        depth: f64,
        symmetric: bool,
    ) -> Result<Self, KernelError> {
        let mut flat = Vec::with_capacity(points_2d.len() * 2);
        for p in points_2d {
            flat.push(p[0]);
            flat.push(p[1]);
        }
        let inner = ffi::extrude_polygon(
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.u_axis[0],
            plane.u_axis[1],
            plane.u_axis[2],
            plane.v_axis[0],
            plane.v_axis[1],
            plane.v_axis[2],
            plane.normal[0],
            plane.normal[1],
            plane.normal[2],
            &flat,
            depth,
            symmetric,
        )?;
        Ok(Self { inner })
    }

    pub fn extrude_circle(
        plane: PlaneFrame,
        center_2d: [f64; 2],
        radius: f64,
        depth: f64,
        symmetric: bool,
    ) -> Result<Self, KernelError> {
        let inner = ffi::extrude_circle(
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.u_axis[0],
            plane.u_axis[1],
            plane.u_axis[2],
            plane.v_axis[0],
            plane.v_axis[1],
            plane.v_axis[2],
            plane.normal[0],
            plane.normal[1],
            plane.normal[2],
            center_2d[0],
            center_2d[1],
            radius,
            depth,
            symmetric,
        )?;
        Ok(Self { inner })
    }

    /// Extrudes a closed wire composed of analytical lines (`seg_types[i] == 0`) and
    /// 3-point circular arcs (`seg_types[i] == 1`), with 6 coordinates per segment.
    pub fn extrude_wire_segments(
        plane: PlaneFrame,
        seg_types: &[u8],
        seg_coords: &[f64],
        depth: f64,
        symmetric: bool,
    ) -> Result<Self, KernelError> {
        let inner = ffi::extrude_wire_segments(
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.u_axis[0],
            plane.u_axis[1],
            plane.u_axis[2],
            plane.v_axis[0],
            plane.v_axis[1],
            plane.v_axis[2],
            plane.normal[0],
            plane.normal[1],
            plane.normal[2],
            seg_types,
            seg_coords,
            depth,
            symmetric,
        )?;
        Ok(Self { inner })
    }

    pub fn revolve_polygon(
        plane: PlaneFrame,
        points_2d: &[[f64; 2]],
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        angle_deg: f64,
    ) -> Result<Self, KernelError> {
        let mut flat = Vec::with_capacity(points_2d.len() * 2);
        for p in points_2d {
            flat.push(p[0]);
            flat.push(p[1]);
        }
        let inner = ffi::revolve_polygon(
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.u_axis[0],
            plane.u_axis[1],
            plane.u_axis[2],
            plane.v_axis[0],
            plane.v_axis[1],
            plane.v_axis[2],
            &flat,
            axis_origin[0],
            axis_origin[1],
            axis_origin[2],
            axis_dir[0],
            axis_dir[1],
            axis_dir[2],
            angle_deg,
        )?;
        Ok(Self { inner })
    }

    pub fn fuse(&self, other: &BrepSolid) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::boolean_fuse(&self.inner, &other.inner)?,
        })
    }

    pub fn cut(&self, tool: &BrepSolid) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::boolean_cut(&self.inner, &tool.inner)?,
        })
    }

    pub fn intersect(&self, other: &BrepSolid) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::boolean_common(&self.inner, &other.inner)?,
        })
    }

    pub fn fillet(&self, edge_ids: &[u32], radius: f64) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::apply_fillet(&self.inner, edge_ids, radius)?,
        })
    }

    pub fn chamfer(&self, edge_ids: &[u32], distance: f64) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::apply_chamfer(&self.inner, edge_ids, distance)?,
        })
    }

    pub fn shell(&self, remove_face_ids: &[u32], thickness: f64) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::apply_shell(&self.inner, remove_face_ids, thickness)?,
        })
    }

    pub fn loft_circles(
        plane: PlaneFrame,
        heights: &[f64],
        radii: &[f64],
        ruled: bool,
    ) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::make_loft_circles(
                plane.origin[0],
                plane.origin[1],
                plane.origin[2],
                plane.u_axis[0],
                plane.u_axis[1],
                plane.u_axis[2],
                plane.normal[0],
                plane.normal[1],
                plane.normal[2],
                heights,
                radii,
                ruled,
            )?,
        })
    }

    pub fn mirror(
        &self,
        plane: PlaneFrame,
        fuse_with_original: bool,
    ) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::mirror_shape(
                &self.inner,
                plane.origin[0],
                plane.origin[1],
                plane.origin[2],
                plane.normal[0],
                plane.normal[1],
                plane.normal[2],
                fuse_with_original,
            )?,
        })
    }

    pub fn sweep_pipe(
        spine_3d: &[[f64; 3]],
        outer_radius: f64,
        inner_radius: f64,
    ) -> Result<Self, KernelError> {
        let mut flat = Vec::with_capacity(spine_3d.len() * 3);
        for p in spine_3d {
            flat.extend_from_slice(p);
        }
        Ok(Self {
            inner: ffi::make_sweep_pipe(&flat, outer_radius, inner_radius)?,
        })
    }

    pub fn draft(&self, neutral_plane: PlaneFrame, angle_deg: f64) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::apply_draft_angle(
                &self.inner,
                neutral_plane.origin[0],
                neutral_plane.origin[1],
                neutral_plane.origin[2],
                neutral_plane.normal[0],
                neutral_plane.normal[1],
                neutral_plane.normal[2],
                angle_deg,
            )?,
        })
    }

    pub fn linear_pattern(
        &self,
        count_x: u32,
        spacing_x: f64,
        count_z: u32,
        spacing_z: f64,
    ) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::linear_pattern_shape(&self.inner, count_x, spacing_x, count_z, spacing_z)?,
        })
    }

    pub fn circular_pattern(
        &self,
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        count: u32,
        total_angle_deg: f64,
    ) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::circular_pattern_shape(
                &self.inner,
                axis_origin[0],
                axis_origin[1],
                axis_origin[2],
                axis_dir[0],
                axis_dir[1],
                axis_dir[2],
                count,
                total_angle_deg,
            )?,
        })
    }

    pub fn loft_polygons(sections: &[Vec<[f64; 3]>], ruled: bool) -> Result<Self, KernelError> {
        let mut counts = Vec::with_capacity(sections.len());
        let mut flat = Vec::new();
        for sec in sections {
            counts.push(sec.len() as u32);
            for p in sec {
                flat.extend_from_slice(p);
            }
        }
        Ok(Self {
            inner: ffi::make_loft_polygons(&counts, &flat, ruled)?,
        })
    }

    pub fn tessellate(&self, linear_deflection: f64, angular_deflection: f64) -> RenderMesh {
        let raw = ffi::tessellate_shape(&self.inner, linear_deflection, angular_deflection);
        let positions = raw
            .positions
            .chunks_exact(3)
            .map(|c| [c[0], c[1], c[2]])
            .collect();
        let normals = raw
            .normals
            .chunks_exact(3)
            .map(|c| [c[0], c[1], c[2]])
            .collect();
        let edge_positions = raw
            .edge_positions
            .chunks_exact(3)
            .map(|c| [c[0], c[1], c[2]])
            .collect();
        let faces: Vec<FaceInfo> = raw
            .faces
            .into_iter()
            .map(|f| FaceInfo {
                id: f.id,
                area_mm2: f.area,
                centroid: [f.cx, f.cy, f.cz],
                normal: [f.nx, f.ny, f.nz],
                is_planar: f.is_planar,
                is_cylindrical: f.is_cylindrical,
                radius_mm: f.radius,
                surface_type: SurfaceKind::from_u8(f.surface_type),
                bbox_min: [f.bmin_x, f.bmin_y, f.bmin_z],
                bbox_max: [f.bmax_x, f.bmax_y, f.bmax_z],
            })
            .collect();
        let edges = raw
            .edges
            .into_iter()
            .map(|e| {
                let mut face_ids = Vec::with_capacity(2);
                let mut adjacent_normals = Vec::with_capacity(2);
                let mut adjacent_surface_types = Vec::with_capacity(2);
                for fid in [e.face_a, e.face_b] {
                    if fid >= 1 {
                        if let Some(face) = faces.get((fid - 1) as usize) {
                            face_ids.push(fid);
                            adjacent_normals.push(face.normal);
                            adjacent_surface_types.push(face.surface_type);
                        }
                    }
                }
                EdgeInfo {
                    id: e.id,
                    length_mm: e.length,
                    midpoint: [e.mx, e.my, e.mz],
                    is_circular: e.is_circular,
                    radius_mm: e.radius,
                    curve_type: CurveKind::from_u8(e.curve_type),
                    tangent: [e.tx, e.ty, e.tz],
                    bbox_min: [e.bmin_x, e.bmin_y, e.bmin_z],
                    bbox_max: [e.bmax_x, e.bmax_y, e.bmax_z],
                    face_ids,
                    adjacent_normals,
                    adjacent_surface_types,
                }
            })
            .collect();

        RenderMesh {
            positions,
            normals,
            vert_face_ids: raw.vert_face_ids,
            indices: raw.indices,
            edge_positions,
            edge_segment_ids: raw.edge_segment_ids,
            faces,
            edges,
        }
    }

    pub fn mass_properties(&self) -> MassProperties {
        let r = ffi::compute_mass_props(&self.inner);
        MassProperties {
            volume_mm3: r.volume_mm3,
            surface_area_mm2: r.surface_area_mm2,
            center_of_mass: [r.com_x, r.com_y, r.com_z],
            bbox_min: [r.bbox_min_x, r.bbox_min_y, r.bbox_min_z],
            bbox_max: [r.bbox_max_x, r.bbox_max_y, r.bbox_max_z],
            num_faces: r.num_faces,
            num_edges: r.num_edges,
            num_solids: r.num_solids,
        }
    }

    pub fn export_step(&self, path: &Path) -> Result<(), KernelError> {
        let s = path.to_string_lossy();
        ffi::export_step_file(&self.inner, &s)?;
        Ok(())
    }

    pub fn import_step(path: &Path) -> Result<Self, KernelError> {
        let s = path.to_string_lossy();
        Ok(Self {
            inner: ffi::import_step_file(&s)?,
        })
    }

    pub fn export_stl(&self, path: &Path, deflection: f64) -> Result<(), KernelError> {
        let s = path.to_string_lossy();
        ffi::export_stl_file(&self.inner, &s, deflection)?;
        Ok(())
    }

    pub fn export_iges(&self, path: &Path) -> Result<(), KernelError> {
        let s = path.to_string_lossy();
        ffi::export_iges_file(&self.inner, &s)?;
        Ok(())
    }

    pub fn export_brep(&self, path: &Path) -> Result<(), KernelError> {
        let s = path.to_string_lossy();
        ffi::export_brep_file(&self.inner, &s)?;
        Ok(())
    }

    pub fn deep_copy(&self) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::copy_shape(&self.inner)?,
        })
    }

    pub fn transformed(
        &self,
        translation_mm: [f64; 3],
        rotation_deg: [f64; 3],
    ) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::transform_shape(
                &self.inner,
                translation_mm[0],
                translation_mm[1],
                translation_mm[2],
                rotation_deg[0],
                rotation_deg[1],
                rotation_deg[2],
            )?,
        })
    }

    pub fn combine_compound(&self, other: &Self) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::combine_compound(&self.inner, &other.inner)?,
        })
    }

    pub fn check_collision(&self, other: &Self) -> CollisionReport {
        let r = ffi::check_collision(&self.inner, &other.inner);
        CollisionReport {
            min_distance_mm: r.min_distance_mm,
            interferes: r.interferes,
            interference_volume_mm3: r.interference_volume_mm3,
            point_a: [r.pa_x, r.pa_y, r.pa_z],
            point_b: [r.pb_x, r.pb_y, r.pb_z],
        }
    }

    pub fn project_hlr(
        &self,
        view_dir: [f64; 3],
        up_dir: [f64; 3],
        deflection: f64,
    ) -> HlrView2D {
        let r = ffi::project_hlr_view(
            &self.inner,
            view_dir[0],
            view_dir[1],
            view_dir[2],
            up_dir[0],
            up_dir[1],
            up_dir[2],
            deflection,
        );
        let to_segs = |raw: &[f32]| -> Vec<[f32; 4]> {
            raw.chunks_exact(4)
                .map(|c| [c[0], c[1], c[2], c[3]])
                .collect()
        };
        HlrView2D {
            visible: to_segs(&r.visible_xy),
            hidden: to_segs(&r.hidden_xy),
            min_x: r.min_x,
            min_y: r.min_y,
            max_x: r.max_x,
            max_y: r.max_y,
        }
    }

    pub fn classify_points_in_solid(&self, pts: &[[f64; 3]]) -> Vec<bool> {
        let mut flat = Vec::with_capacity(pts.len() * 3);
        for p in pts {
            flat.extend_from_slice(p);
        }
        ffi::classify_points_in_solid(&self.inner, &flat)
            .into_iter()
            .map(|v| v != 0)
            .collect()
    }

    pub fn chamfer_two_dist(
        &self,
        edge_ids: &[u32],
        dist1: f64,
        dist2: f64,
    ) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::apply_chamfer_two_dist(&self.inner, edge_ids, dist1, dist2)?,
        })
    }

    pub fn planar_face_frame(&self, face_id: u32) -> Option<PlaneFrame> {
        let r = ffi::get_planar_face_frame(&self.inner, face_id);
        if !r.valid {
            return None;
        }
        Some(PlaneFrame {
            origin: [r.ox, r.oy, r.oz],
            u_axis: [r.ux, r.uy, r.uz],
            v_axis: [r.vx, r.vy, r.vz],
            normal: [r.nx, r.ny, r.nz],
        })
    }

    pub fn cylindrical_face_tangent(&self, face_id: u32, angle_deg: f64) -> Option<PlaneFrame> {
        let r = ffi::get_cylindrical_face_tangent(&self.inner, face_id, angle_deg);
        if !r.valid {
            return None;
        }
        Some(PlaneFrame {
            origin: [r.ox, r.oy, r.oz],
            u_axis: [r.ux, r.uy, r.uz],
            v_axis: [r.vx, r.vy, r.vz],
            normal: [r.nx, r.ny, r.nz],
        })
    }

    pub fn section_slice_2d(&self, plane: PlaneFrame, deflection: f64) -> HlrView2D {
        let r = ffi::section_slice_2d(
            &self.inner,
            plane.origin[0],
            plane.origin[1],
            plane.origin[2],
            plane.u_axis[0],
            plane.u_axis[1],
            plane.u_axis[2],
            plane.v_axis[0],
            plane.v_axis[1],
            plane.v_axis[2],
            plane.normal[0],
            plane.normal[1],
            plane.normal[2],
            deflection,
        );
        let visible = r
            .visible_xy
            .chunks_exact(4)
            .map(|c| [c[0], c[1], c[2], c[3]])
            .collect();
        HlrView2D {
            visible,
            hidden: Vec::new(),
            min_x: r.min_x,
            min_y: r.min_y,
            max_x: r.max_x,
            max_y: r.max_y,
        }
    }

    /// Cuts the solid with a half-space (`dot(p, normal) > offset` removed), producing a
    /// watertight closed B-Rep solid with true triangulable planar section cap faces and hollow bores.
    pub fn section_half_space(
        &self,
        normal: [f64; 3],
        offset: f64,
    ) -> Result<Self, KernelError> {
        Ok(Self {
            inner: ffi::section_half_space(
                &self.inner,
                normal[0],
                normal[1],
                normal[2],
                offset,
            )?,
        })
    }

    /// Returns deterministic analytical OpenCASCADE BREP ASCII representation (triangulations stripped)
    /// for cryptographic geometry fingerprinting and integrity verification.
    pub fn brep_ascii(&self) -> Result<String, KernelError> {
        ffi::export_brep_ascii(&self.inner).map_err(KernelError::from)
    }
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct CollisionReport {
    pub min_distance_mm: f64,
    pub interferes: bool,
    pub interference_volume_mm3: f64,
    pub point_a: [f64; 3],
    pub point_b: [f64; 3],
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct HlrView2D {
    pub visible: Vec<[f32; 4]>,
    pub hidden: Vec<[f32; 4]>,
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn brep_extrude_cut_fillet_and_step_roundtrip() {
        let flange = BrepSolid::extrude_circle(PlaneFrame::top(), [0.0, 0.0], 50.0, 20.0, false)
            .expect("flange");
        let bore = BrepSolid::extrude_circle(PlaneFrame::top(), [0.0, 0.0], 20.0, 50.0, true)
            .expect("bore");
        let with_bore = flange.cut(&bore).expect("cut bore");
        let filleted = with_bore.fillet(&[], 2.0).expect("fillet");

        let props = filleted.mass_properties();
        // pi * (50^2 - 20^2) * 20 ≈ 131,946 mm³ (slightly less after 2mm fillets)
        assert!(props.volume_mm3 > 120_000.0 && props.volume_mm3 < 133_000.0);
        assert!(props.num_faces >= 4);

        let mesh = filleted.tessellate(0.15, 0.25);
        assert!(!mesh.positions.is_empty());
        assert!(!mesh.indices.is_empty());
        assert!(!mesh.edge_positions.is_empty());

        let tmp = std::env::temp_dir().join("hainbuch_cad_test_roundtrip.step");
        filleted.export_step(&tmp).expect("export step");
        let reimported = BrepSolid::import_step(&tmp).expect("import step");
        let props2 = reimported.mass_properties();
        assert!((props.volume_mm3 - props2.volume_mm3).abs() < 1.0);
        let _ = std::fs::remove_file(&tmp);
    }

    #[test]
    fn cut_removing_all_material_reports_no_solid() {
        let base = BrepSolid::make_box([10.0, 10.0, 10.0], [0.0, 0.0, 0.0]).expect("base");
        let cutter =
            BrepSolid::make_box([100.0, 100.0, 100.0], [-45.0, -45.0, -45.0]).expect("cutter");
        let err = base.cut(&cutter).err().expect("cut removing all material must fail");
        assert!(
            matches!(
                err.code,
                KernelErrorCode::NoSolid | KernelErrorCode::ZeroVolume | KernelErrorCode::NullShape
            ),
            "unexpected error code: {:?} ({})",
            err.code,
            err.message
        );
    }

    #[test]
    fn deep_copy_preserves_volume() {
        let cyl = BrepSolid::make_cylinder(18.0, 42.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("cyl");
        let cp = cyl.deep_copy().expect("deep_copy");
        let v1 = cyl.mass_properties().volume_mm3;
        let v2 = cp.mass_properties().volume_mm3;
        assert!(v1 > 10_000.0);
        assert!((v1 - v2).abs() / v1 < 1e-6);
    }

    #[test]
    fn kernel_message_codes_parse() {
        let e1 = parse_kernel_message("E_ZERO_VOLUME|x");
        assert_eq!(e1.code, KernelErrorCode::ZeroVolume);
        assert_eq!(e1.message, "x");

        let e2 = parse_kernel_message("plain");
        assert_eq!(e2.code, KernelErrorCode::OperationFailed);
        assert_eq!(e2.message, "plain");
    }

    #[test]
    fn tessellation_reports_curve_and_surface_types() {
        let bx = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("box");
        let bmesh = bx.tessellate(0.2, 0.25);
        assert_eq!(bmesh.faces.len(), 6);
        assert!(bmesh.faces.iter().all(|f| f.surface_type == SurfaceKind::Plane));
        assert!(!bmesh.edges.is_empty());
        assert!(bmesh.edges.iter().all(|e| e.curve_type == CurveKind::Line));
        assert!(bmesh.edges.iter().all(|e| e.face_ids.len() == 2));

        let cyl = BrepSolid::make_cylinder(15.0, 30.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("cyl");
        let cmesh = cyl.tessellate(0.2, 0.25);
        assert!(cmesh.faces.iter().any(|f| f.surface_type == SurfaceKind::Cylinder));
        assert!(cmesh
            .edges
            .iter()
            .any(|e| e.curve_type == CurveKind::Circle && e.face_ids.len() == 2));
    }

    #[test]
    fn transform_and_collision_detects_separation_and_interference() {
        let a = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("a");
        let b_sep = a.transformed([30.0, 0.0, 0.0], [0.0, 0.0, 0.0]).expect("b_sep");
        let rep_sep = a.check_collision(&b_sep);
        assert!(!rep_sep.interferes);
        assert!((rep_sep.min_distance_mm - 10.0).abs() < 1e-3);

        let b_hit = a.transformed([10.0, 0.0, 0.0], [0.0, 0.0, 0.0]).expect("b_hit");
        let rep_hit = a.check_collision(&b_hit);
        assert!(rep_hit.interferes);
        assert!((rep_hit.interference_volume_mm3 - 4000.0).abs() < 5.0);
    }

    #[test]
    fn hlr_projects_visible_and_hidden_edges() {
        let outer = BrepSolid::make_cylinder(30.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let inner = BrepSolid::make_cylinder(12.0, 60.0, [0.0, -10.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let tube = outer.cut(&inner).unwrap();
        let hlr = tube.project_hlr([0.0, 0.0, 1.0], [0.0, 1.0, 0.0], 0.25);
        assert!(!hlr.visible.is_empty(), "expected visible HLR edges");
        assert!(!hlr.hidden.is_empty(), "expected hidden bore edges in side view");
        assert!(hlr.max_x - hlr.min_x > 55.0);
    }

    #[test]
    fn classify_points_in_solid_distinguishes_inside_and_outside() {
        let bx = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let flags = bx.classify_points_in_solid(&[
            [10.0, 10.0, 10.0],
            [50.0, 10.0, 10.0],
            [-5.0, 5.0, 5.0],
        ]);
        assert_eq!(flags, vec![true, false, false]);
    }

    #[test]
    fn planar_face_frame_and_section_slice_work_on_box() {
        let bx = BrepSolid::make_box([40.0, 20.0, 30.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bx.tessellate(0.2, 0.25);
        // Find top planar face (normal +Y)
        let top_face = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top face");
        let frame = bx.planar_face_frame(top_face.id).expect("planar frame");
        assert!((frame.origin[1] - 20.0).abs() < 1e-3);
        assert!(frame.normal[1] > 0.99);

        // Asymmetric chamfer
        let ch = bx.chamfer_two_dist(&[1], 1.5, 3.0).expect("two-dist chamfer");
        assert!(ch.mass_properties().volume_mm3 < bx.mass_properties().volume_mm3);

        // Section slice through middle Z=15
        let slice = bx.section_slice_2d(PlaneFrame::front().offset(15.0), 0.2);
        assert!(!slice.visible.is_empty(), "section slice should produce edges");
        assert!((slice.max_x - slice.min_x - 40.0).abs() < 0.5);
    }

    #[test]
    fn section_half_space_creates_watertight_capped_half_and_quarter_solids() {
        let outer = BrepSolid::make_cylinder(40.0, 20.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let bore = BrepSolid::make_cylinder(15.0, 40.0, [0.0, -10.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let ring = outer.cut(&bore).unwrap();
        let v_full = ring.mass_properties().volume_mm3;

        // Half section along Z = 0
        let half = ring.section_half_space([0.0, 0.0, 1.0], 0.0).expect("half section");
        let v_half = half.mass_properties().volume_mm3;
        assert!(
            ((v_half / v_full) - 0.5).abs() < 1e-3,
            "half section volume ratio should be 0.5, got {}",
            v_half / v_full
        );
        // Verify two separate planar cap faces exist on Z=0 (left & right of the hollow bore!)
        let half_mesh = half.tessellate(0.2, 0.25);
        let cap_faces: Vec<_> = half_mesh
            .faces
            .iter()
            .filter(|f| f.is_planar && f.normal[2] > 0.99 && f.centroid[2].abs() < 0.05)
            .collect();
        assert_eq!(
            cap_faces.len(),
            2,
            "ring half-section must create 2 disjoint closed cap faces across the hollow bore"
        );

        // Multi-plane quarter section (Z <= 0 AND X <= 0)
        let quarter = half
            .section_half_space([1.0, 0.0, 0.0], 0.0)
            .expect("quarter section");
        let v_q = quarter.mass_properties().volume_mm3;
        assert!(
            ((v_q / v_full) - 0.25).abs() < 1e-3,
            "quarter section volume ratio should be 0.25, got {}",
            v_q / v_full
        );
    }

    #[test]
    fn six_standard_plane_frames_and_three_points_are_right_handed_orthonormal() {
        let frames = [
            PlaneFrame::front(),
            PlaneFrame::back(),
            PlaneFrame::top(),
            PlaneFrame::bottom(),
            PlaneFrame::right(),
            PlaneFrame::left(),
            PlaneFrame::top().offset(25.0).rotated_around_u(37.5),
            PlaneFrame::from_three_points([10.0, 0.0, 0.0], [20.0, 5.0, 0.0], [10.0, 0.0, 15.0])
                .expect("valid 3-point plane"),
        ];
        for f in frames {
            let u = DVec3::from_array(f.u_axis);
            let v = DVec3::from_array(f.v_axis);
            let n = DVec3::from_array(f.normal);
            assert!((u.length() - 1.0).abs() < 1e-9);
            assert!((v.length() - 1.0).abs() < 1e-9);
            assert!((n.length() - 1.0).abs() < 1e-9);
            assert!(u.dot(v).abs() < 1e-9);
            assert!(u.dot(n).abs() < 1e-9);
            assert!(v.dot(n).abs() < 1e-9);
            assert!((u.cross(v) - n).length() < 1e-9, "must be right-handed: u x v == n");
        }
        // Collinear points must be rejected
        assert!(PlaneFrame::from_three_points([0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [25.0, 0.0, 0.0]).is_none());
        assert!(PlaneFrame::from_three_points([1.0, 2.0, 3.0], [1.0, 2.0, 3.0], [5.0, 6.0, 7.0]).is_none());

        // 2-axis rotation, midplane & cylinder tangent must stay right-handed orthonormal
        let uv = PlaneFrame::front().rotated_uv(30.0, -40.0);
        let mid = PlaneFrame::midplane(&PlaneFrame::top(), &PlaneFrame::top().offset(40.0)).unwrap();
        assert!((mid.origin[1] - 20.0).abs() < 1e-9);
        let cyl = BrepSolid::make_cylinder(25.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let cmesh = cyl.tessellate(0.2, 0.25);
        let cface = cmesh.faces.iter().find(|f| f.is_cylindrical).expect("cyl face");
        let tang = cyl.cylindrical_face_tangent(cface.id, 90.0).expect("tangent frame");
        let r_dist = (tang.origin[0].hypot(tang.origin[2]) - 25.0).abs();
        assert!(r_dist < 1e-3, "tangent plane must lie on R=25 cylinder, got err={r_dist}");
        for f in [uv, mid, tang] {
            let u = DVec3::from_array(f.u_axis);
            let v = DVec3::from_array(f.v_axis);
            let n = DVec3::from_array(f.normal);
            assert!((u.cross(v) - n).length() < 1e-9);
        }
    }

    #[test]
    fn pattern_shell_and_primitives_reject_nan_empty_and_oversize_inputs() {
        // NaN / negative / oversize primitives must error instead of passing IEEE-754 `<=` checks
        assert!(BrepSolid::make_box([f64::NAN, 10.0, 10.0], [0.0; 3]).is_err());
        assert!(BrepSolid::make_box([10.0, f64::INFINITY, 10.0], [0.0; 3]).is_err());
        assert!(BrepSolid::make_cylinder(f64::NAN, 10.0, [0.0; 3], [0.0, 1.0, 0.0]).is_err());
        assert!(BrepSolid::make_cylinder(10.0, 10.0, [0.0; 3], [0.0, 0.0, 0.0]).is_err());

        let bx = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0; 3]).expect("valid box");
        // Fillet / Chamfer reject NaN or <= 0
        assert!(bx.fillet(&[], f64::NAN).is_err());
        assert!(bx.fillet(&[], 0.0).is_err());
        assert!(bx.chamfer(&[], f64::INFINITY).is_err());
        // Shell rejects empty face list (no silent fallback to top face!) and NaN thickness
        assert!(bx.shell(&[], 2.0).is_err());
        assert!(bx.shell(&[1], f64::NAN).is_err());
        // Linear & Circular patterns reject 0, >256, NaN spacing, zero axis
        assert!(bx.linear_pattern(0, 10.0, 1, 10.0).is_err());
        assert!(bx.linear_pattern(20, 10.0, 20, 10.0).is_err()); // 400 > 256
        assert!(bx.linear_pattern(2, f64::NAN, 1, 10.0).is_err());
        assert!(bx.circular_pattern([0.0; 3], [0.0, 0.0, 0.0], 4, 360.0).is_err());
        assert!(bx.circular_pattern([0.0; 3], [0.0, 1.0, 0.0], 300, 360.0).is_err());
    }
}
