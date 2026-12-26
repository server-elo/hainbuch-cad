use glam::{DMat4, DVec3, DVec4, Mat4, Vec3, Vec4};
use hainbuch_core::SavedCameraView;
use hainbuch_kernel::PlaneFrame;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProjectionMode {
    Perspective,
    Orthographic,
}

/// Camera-relative floating-origin transform eliminating `f32` GPU jitter for large world
/// coordinates (`> 1,000 mm`) by subtracting `origin_shift_mm` in `f64` before `f32` matrix upload.
#[derive(Debug, Clone, Copy)]
pub struct FloatingOriginFrame {
    pub origin_shift_mm: [f64; 3],
    pub view_proj_rel: Mat4,
    /// Full `f64` camera-relative view-projection matrix matching `view_proj_rel` without `f32`
    /// matrix-inversion quantization during ray generation.
    pub view_proj_rel_f64: DMat4,
    pub eye_rel: Vec3,
    pub active: bool,
}

impl FloatingOriginFrame {
    /// Subtracts `origin_shift_mm` from a `f64` world point/translation before converting to `f32`.
    pub fn shift_point_f64(&self, world_mm: [f64; 3]) -> Vec3 {
        Vec3::new(
            (world_mm[0] - self.origin_shift_mm[0]) as f32,
            (world_mm[1] - self.origin_shift_mm[1]) as f32,
            (world_mm[2] - self.origin_shift_mm[2]) as f32,
        )
    }

    /// Projects a `f64` world-space point into clip space via the full-`f64` floating-origin matrix.
    pub fn project_world_f64(&self, world_mm: [f64; 3]) -> glam::Vec4 {
        let p_rel = DVec4::new(
            world_mm[0] - self.origin_shift_mm[0],
            world_mm[1] - self.origin_shift_mm[1],
            world_mm[2] - self.origin_shift_mm[2],
            1.0,
        );
        let c = self.view_proj_rel_f64 * p_rel;
        glam::Vec4::new(c.x as f32, c.y as f32, c.z as f32, c.w as f32)
    }

    /// Computes a full-`f64` camera-relative `(origin_rel_f64, unit_dir_f64)` ray from normalized
    /// viewport coordinates `(u, v) in [0, 1]^2` directly in floating-origin space (`origin_shift_mm`
    /// subtracted), eliminating `f32` inverse-projection quantization error at `250 m / 750 m`.
    #[cfg(test)]
    pub fn screen_ray_rel_f64(&self, u: f32, v: f32) -> Option<([f64; 3], [f64; 3])> {
        if !u.is_finite()
            || !v.is_finite()
            || !self.view_proj_rel_f64.is_finite()
            || self.view_proj_rel_f64.determinant().abs() <= 1e-18
        {
            return None;
        }
        let ndc_x = 2.0 * f64::from(u) - 1.0;
        let ndc_y = 1.0 - 2.0 * f64::from(v);
        let inv_vp = self.view_proj_rel_f64.inverse();
        let near_h = inv_vp * DVec4::new(ndc_x, ndc_y, 0.0, 1.0);
        let far_h = inv_vp * DVec4::new(ndc_x, ndc_y, 1.0, 1.0);
        if !near_h.is_finite()
            || !far_h.is_finite()
            || near_h.w.abs() <= 1e-18
            || far_h.w.abs() <= 1e-18
        {
            return None;
        }
        let near = near_h.truncate() / near_h.w;
        let far = far_h.truncate() / far_h.w;
        let dir = far - near;
        let len = dir.length();
        if !len.is_finite() || len <= 1e-15 {
            return None;
        }
        Some((near.to_array(), (dir / len).to_array()))
    }

    /// Computes a camera-relative `(origin_rel, dir)` ray from normalized viewport coordinates
    /// `(u, v) in [0, 1]^2` directly in floating-origin space (`origin_shift_mm` subtracted) so
    /// picking remains free of `f32` cancellation jitter even beyond `100,000 mm`.
    #[cfg(test)]
    pub fn screen_ray_rel(&self, u: f32, v: f32) -> (Vec3, Vec3) {
        if let Some((o, d)) = self.screen_ray_rel_f64(u, v) {
            return (
                Vec3::new(o[0] as f32, o[1] as f32, o[2] as f32),
                Vec3::new(d[0] as f32, d[1] as f32, d[2] as f32),
            );
        }
        (Vec3::ZERO, Vec3::NEG_Z)
    }
}

impl ProjectionMode {
    pub fn short_label(self) -> &'static str {
        match self {
            ProjectionMode::Perspective => "Persp",
            ProjectionMode::Orthographic => "Ortho",
        }
    }

    pub fn toggle(self) -> Self {
        match self {
            ProjectionMode::Perspective => ProjectionMode::Orthographic,
            ProjectionMode::Orthographic => ProjectionMode::Perspective,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StandardView {
    Isometric,
    Front,
    Back,
    Top,
    Bottom,
    Left,
    Right,
}

#[derive(Debug, Clone)]
struct CameraTransition {
    start_target_f64: [f64; 3],
    end_target_f64: [f64; 3],
    start_yaw: f32,
    end_yaw: f32,
    start_pitch: f32,
    end_pitch: f32,
    start_distance: f32,
    end_distance: f32,
    elapsed_s: f32,
    duration_s: f32,
}

pub const MAX_VIEW_HISTORY: usize = 24;

#[derive(Debug, Clone)]
pub struct OrbitCamera {
    pub target: Vec3,
    target_f64: [f64; 3],
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    pub max_distance: f32,
    pub fov_y_rad: f32,
    pub projection: ProjectionMode,
    transition: Option<CameraTransition>,
    view_history: Vec<SavedCameraView>,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self {
            target: Vec3::new(0.0, 20.0, 0.0),
            target_f64: [0.0, 20.0, 0.0],
            yaw: 0.72,
            pitch: 0.52,
            distance: 230.0,
            max_distance: 50_000.0,
            fov_y_rad: 38.0_f32.to_radians(),
            projection: ProjectionMode::Perspective,
            transition: None,
            view_history: Vec::new(),
        }
    }
}

impl OrbitCamera {
    /// Analytical `f64` orthonormal camera right/up/backward (`+Z`) basis derived directly from
    /// `(yaw, pitch)`, free of `f32` cancellation even at `1e8+ mm` floating-origin coordinates.
    fn camera_basis_f64(&self) -> ([f64; 3], [f64; 3], [f64; 3]) {
        let yaw = if self.yaw.is_finite() {
            f64::from(self.yaw)
        } else {
            0.0
        };
        let pitch = if self.pitch.is_finite() {
            f64::from(self.pitch).clamp(-1.54, 1.54)
        } else {
            0.0
        };
        let (sy, cy) = yaw.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let z_cam = [cp * sy, sp, cp * cy];
        let right = [cy, 0.0, -sy];
        let up = [-sp * sy, cp, -sp * cy];
        (right, up, z_cam)
    }

    /// Orthonormal camera right/up/backward (`+Z`) basis derived directly from `(yaw, pitch)`
    /// without subtracting `(target + offset) - target`, completely immune to `f32` cancellation
    /// even at `1e8+ mm` floating-origin world coordinates.
    fn camera_basis(&self) -> (Vec3, Vec3, Vec3) {
        let (r, u, z) = self.camera_basis_f64();
        (
            Vec3::new(r[0] as f32, r[1] as f32, r[2] as f32),
            Vec3::new(u[0] as f32, u[1] as f32, u[2] as f32),
            Vec3::new(z[0] as f32, z[1] as f32, z[2] as f32),
        )
    }

    pub fn eye(&self) -> Vec3 {
        let (_, _, z_cam) = self.camera_basis();
        let dist = if self.distance.is_finite() {
            self.distance
        } else {
            230.0
        };
        self.target + z_cam * dist
    }

    pub fn view_matrix(&self) -> Mat4 {
        let (right, up, z_cam) = self.camera_basis();
        let eye = self.eye();
        Mat4::from_cols(
            Vec4::new(right.x, up.x, z_cam.x, 0.0),
            Vec4::new(right.y, up.y, z_cam.y, 0.0),
            Vec4::new(right.z, up.z, z_cam.z, 0.0),
            Vec4::new(-right.dot(eye), -up.dot(eye), -z_cam.dot(eye), 1.0),
        )
    }

    pub fn ortho_half_height(&self) -> f32 {
        let dist = if self.distance.is_finite() {
            self.distance.max(0.5)
        } else {
            230.0
        };
        let fov = if self.fov_y_rad.is_finite() {
            self.fov_y_rad.clamp(0.05, 3.0)
        } else {
            38.0_f32.to_radians()
        };
        (dist * (fov * 0.5).tan()).max(1.0)
    }

    pub fn proj_matrix(&self, aspect: f32) -> Mat4 {
        let aspect = if aspect.is_finite() {
            aspect.clamp(0.01, 100.0)
        } else {
            1.0
        };
        let dist = if self.distance.is_finite() {
            self.distance.max(0.5)
        } else {
            230.0
        };
        let fov = if self.fov_y_rad.is_finite() {
            self.fov_y_rad.clamp(0.05, 3.0)
        } else {
            38.0_f32.to_radians()
        };
        match self.projection {
            ProjectionMode::Perspective => {
                let near = (dist * 0.002).max(0.1);
                let far = (dist * 40.0).max(5000.0);
                Mat4::perspective_rh(fov, aspect, near, far)
            }
            ProjectionMode::Orthographic => {
                let hh = self.ortho_half_height();
                let hw = hh * aspect;
                // Wide depth range centered around target so zoomed ortho views never clip geometry
                let span = (dist * 12.0).max(4000.0);
                Mat4::orthographic_rh(-hw, hw, -hh, hh, -span * 0.5, span)
            }
        }
    }

    pub fn view_proj(&self, aspect: f32) -> Mat4 {
        self.proj_matrix(aspect) * self.view_matrix()
    }

    /// Sets the orbit target in full `f64` world precision (mm) while keeping the legacy `f32`
    /// `target` field synchronized for standard viewport helpers.
    pub fn set_target_f64(&mut self, target_mm: [f64; 3]) {
        if target_mm.iter().all(|v| v.is_finite()) {
            self.target_f64 = target_mm;
            self.target = Vec3::new(
                target_mm[0] as f32,
                target_mm[1] as f32,
                target_mm[2] as f32,
            );
        }
    }

    /// Returns the orbit target in `f64` world coordinates (mm), automatically honoring any direct
    /// mutations to the legacy `f32` `self.target` field.
    pub fn target_f64(&self) -> [f64; 3] {
        let synced = Vec3::new(
            self.target_f64[0] as f32,
            self.target_f64[1] as f32,
            self.target_f64[2] as f32,
        );
        if (self.target - synced).length_squared() <= 1e-6 {
            self.target_f64
        } else {
            [
                f64::from(self.target.x),
                f64::from(self.target.y),
                f64::from(self.target.z),
            ]
        }
    }

    /// Builds a camera-relative floating-origin frame subtracting `origin_shift_mm` in `f64`
    /// whenever the camera target exceeds `1,000 mm` from the world origin, eliminating `f32`
    /// vertex/clip jitter on large factory-floor or multi-meter assemblies (`100,000+ mm`).
    pub fn floating_origin_frame(&self, aspect: f32) -> FloatingOriginFrame {
        let target_f64 = self.target_f64();
        let target_norm =
            (target_f64[0].powi(2) + target_f64[1].powi(2) + target_f64[2].powi(2)).sqrt();
        let active = target_norm > 1_000.0;
        let origin_shift_mm = if active { target_f64 } else { [0.0; 3] };

        let dist = f64::from(self.distance);
        let yaw = f64::from(self.yaw);
        let pitch = f64::from(self.pitch);
        let cp = pitch.cos();
        let offset_f64 = [
            dist * cp * yaw.sin(),
            dist * pitch.sin(),
            dist * cp * yaw.cos(),
        ];
        let eye_rel_f64 = if active {
            DVec3::from_array(offset_f64)
        } else {
            DVec3::from_array(target_f64) + DVec3::from_array(offset_f64)
        };
        let target_rel_f64 = if active {
            DVec3::ZERO
        } else {
            DVec3::from_array(target_f64)
        };
        let eye_rel = if active {
            Vec3::new(
                offset_f64[0] as f32,
                offset_f64[1] as f32,
                offset_f64[2] as f32,
            )
        } else {
            self.eye()
        };
        let target_rel = if active { Vec3::ZERO } else { self.target };
        let view_rel = Mat4::look_at_rh(eye_rel, target_rel, Vec3::Y);
        let view_proj_rel = self.proj_matrix(aspect) * view_rel;

        let aspect_f64 = if aspect.is_finite() {
            f64::from(aspect).clamp(0.01, 100.0)
        } else {
            1.0
        };
        let dist_f64 = if self.distance.is_finite() {
            f64::from(self.distance).max(0.5)
        } else {
            230.0
        };
        let fov_f64 = if self.fov_y_rad.is_finite() {
            f64::from(self.fov_y_rad).clamp(0.05, 3.0)
        } else {
            38.0_f64.to_radians()
        };
        let proj_f64 = match self.projection {
            ProjectionMode::Perspective => {
                let near = (dist_f64 * 0.002).max(0.1);
                let far = (dist_f64 * 40.0).max(5000.0);
                DMat4::perspective_rh(fov_f64, aspect_f64, near, far)
            }
            ProjectionMode::Orthographic => {
                let hh = (dist_f64 * (fov_f64 * 0.5).tan()).max(1.0);
                let hw = hh * aspect_f64;
                let span = (dist_f64 * 12.0).max(4000.0);
                DMat4::orthographic_rh(-hw, hw, -hh, hh, -span * 0.5, span)
            }
        };
        let view_rel_f64 = DMat4::look_at_rh(eye_rel_f64, target_rel_f64, DVec3::Y);
        let view_proj_rel_f64 = proj_f64 * view_rel_f64;

        FloatingOriginFrame {
            origin_shift_mm,
            view_proj_rel,
            view_proj_rel_f64,
            eye_rel,
            active,
        }
    }

    pub fn orbit(&mut self, dx: f32, dy: f32) {
        if !dx.is_finite() || !dy.is_finite() {
            return;
        }
        self.transition = None;
        let next_yaw = self.yaw - dx * 0.0075;
        let next_pitch = self.pitch + dy * 0.0075;
        if next_yaw.is_finite() && next_pitch.is_finite() {
            self.yaw = next_yaw;
            self.pitch = next_pitch.clamp(-1.54, 1.54);
        }
    }

    pub fn pan(&mut self, dx: f32, dy: f32, viewport_height: f32) {
        if !dx.is_finite() || !dy.is_finite() || !viewport_height.is_finite() {
            return;
        }
        self.transition = None;
        // Derive camera basis directly from (yaw, pitch) instead of `f32` `view_matrix()` so
        // panning stays cancellation-free at large floating-origin coordinates (`|target| >> dist`).
        let (right, up, _) = self.camera_basis();
        let scale = f64::from((2.0 * self.ortho_half_height()) / viewport_height.max(1.0));
        if !scale.is_finite() {
            return;
        }
        let mut t = self.target_f64();
        t[0] += (f64::from(up.x) * f64::from(dy) - f64::from(right.x) * f64::from(dx)) * scale;
        t[1] += (f64::from(up.y) * f64::from(dy) - f64::from(right.y) * f64::from(dx)) * scale;
        t[2] += (f64::from(up.z) * f64::from(dy) - f64::from(right.z) * f64::from(dx)) * scale;
        self.set_target_f64(t);
    }

    pub fn zoom(&mut self, scroll_delta: f32) {
        if !scroll_delta.is_finite() {
            return;
        }
        self.transition = None;
        let factor = (-scroll_delta * 0.0052).exp();
        if !factor.is_finite() {
            return;
        }
        let max_d = self.max_distance.max(50_000.0);
        let next_d = self.distance * factor;
        if next_d.is_finite() {
            self.distance = next_d.clamp(5.0, max_d);
        }
    }

    pub fn zoom_by_factor(&mut self, factor: f32) {
        self.transition = None;
        if factor.is_finite() && factor > 0.05 {
            let max_d = self.max_distance.max(50_000.0);
            self.distance = (self.distance / factor).clamp(5.0, max_d);
        }
    }

    /// Starts a smooth cubic ease-in-out camera transition to the specified target pose,
    /// using shortest-arc angular wrap on `yaw` so rotations never spin the long way around.
    pub fn start_transition_to(
        &mut self,
        target: Vec3,
        yaw: f32,
        pitch: f32,
        distance: f32,
        duration_s: f32,
    ) {
        if !target.is_finite() {
            return;
        }
        self.start_transition_to_f64(
            [
                f64::from(target.x),
                f64::from(target.y),
                f64::from(target.z),
            ],
            yaw,
            pitch,
            distance,
            duration_s,
        );
    }

    /// Full `f64`-target precision smooth camera transition preserving floating-origin accuracy.
    pub fn start_transition_to_f64(
        &mut self,
        target_f64: [f64; 3],
        yaw: f32,
        pitch: f32,
        distance: f32,
        duration_s: f32,
    ) {
        if !target_f64.iter().all(|v| v.is_finite())
            || !yaw.is_finite()
            || !pitch.is_finite()
            || !distance.is_finite()
            || !duration_s.is_finite()
        {
            return;
        }
        let end_pitch = pitch.clamp(-1.535, 1.535);
        let max_d = self.max_distance.max(50_000.0);
        let end_distance = distance.clamp(5.0, max_d);
        if duration_s <= 1e-4 {
            self.set_target_f64(target_f64);
            self.yaw = yaw;
            self.pitch = end_pitch;
            self.distance = end_distance;
            self.transition = None;
            return;
        }
        // Shortest-arc delta for yaw in [-PI, PI]
        let tau = std::f32::consts::TAU;
        let mut dyaw = (yaw - self.yaw) % tau;
        if dyaw > std::f32::consts::PI {
            dyaw -= tau;
        } else if dyaw < -std::f32::consts::PI {
            dyaw += tau;
        }
        self.transition = Some(CameraTransition {
            start_target_f64: self.target_f64(),
            end_target_f64: target_f64,
            start_yaw: self.yaw,
            end_yaw: self.yaw + dyaw,
            start_pitch: self.pitch,
            end_pitch,
            start_distance: self.distance,
            end_distance,
            elapsed_s: 0.0,
            duration_s,
        });
    }

    /// Advances an active smooth camera transition by `dt_s` seconds.
    /// Returns `true` while the transition is still active (caller should keep repainting).
    pub fn tick(&mut self, dt_s: f32) -> bool {
        let Some(ref mut tr) = self.transition else {
            return false;
        };
        let dt = if dt_s.is_finite() && dt_s >= 0.0 {
            dt_s.min(0.1)
        } else {
            0.0
        };
        tr.elapsed_s += dt;
        let u = (tr.elapsed_s / tr.duration_s.max(1e-4)).clamp(0.0, 1.0);
        // Smooth cubic ease-in-out
        let s = if u < 0.5 {
            4.0 * u * u * u
        } else {
            1.0 - (-2.0 * u + 2.0).powi(3) * 0.5
        };
        let s64 = f64::from(s);
        let interp_target = [
            tr.start_target_f64[0] + (tr.end_target_f64[0] - tr.start_target_f64[0]) * s64,
            tr.start_target_f64[1] + (tr.end_target_f64[1] - tr.start_target_f64[1]) * s64,
            tr.start_target_f64[2] + (tr.end_target_f64[2] - tr.start_target_f64[2]) * s64,
        ];
        let end_target = tr.end_target_f64;
        let next_yaw = tr.start_yaw + (tr.end_yaw - tr.start_yaw) * s;
        let next_pitch =
            (tr.start_pitch + (tr.end_pitch - tr.start_pitch) * s).clamp(-1.535, 1.535);
        let next_distance = tr.start_distance + (tr.end_distance - tr.start_distance) * s;
        let end_yaw = tr.end_yaw;
        let end_pitch = tr.end_pitch;
        let end_distance = tr.end_distance;

        if u >= 1.0 {
            self.set_target_f64(end_target);
            self.yaw = end_yaw;
            self.pitch = end_pitch;
            self.distance = end_distance;
            self.transition = None;
            false
        } else {
            self.set_target_f64(interp_target);
            self.yaw = next_yaw;
            self.pitch = next_pitch;
            self.distance = next_distance;
            true
        }
    }

    #[cfg(test)]
    pub fn is_transitioning(&self) -> bool {
        self.transition.is_some()
    }

    /// Returns `true` if there is at least one previous camera view to step back to.
    pub fn can_go_back(&self) -> bool {
        !self.view_history.is_empty()
    }

    /// Snapshots the current camera view onto the bounded view history stack (max 24 entries).
    /// Deduplicates when the current pose is essentially identical to the most recent entry.
    pub fn push_view_history(&mut self) {
        if !self.target.is_finite()
            || !self.yaw.is_finite()
            || !self.pitch.is_finite()
            || !self.distance.is_finite()
        {
            return;
        }
        let snap = self.save_view("History");
        if let Some(last) = self.view_history.last() {
            if Self::views_essentially_equal(last, &snap) {
                return;
            }
        }
        if self.view_history.len() >= MAX_VIEW_HISTORY {
            let overflow = self.view_history.len() + 1 - MAX_VIEW_HISTORY;
            self.view_history.drain(0..overflow);
        }
        self.view_history.push(snap);
    }

    /// Smoothly transitions back to the most recent view in history without re-pushing.
    /// Returns `true` if a previous view existed and was restored.
    pub fn pop_previous_view(&mut self) -> bool {
        let Some(prev) = self.view_history.pop() else {
            return false;
        };
        self.transition_to_saved_view_internal(&prev, false);
        true
    }

    fn views_essentially_equal(a: &SavedCameraView, b: &SavedCameraView) -> bool {
        let ta = Vec3::from_array(a.target);
        let tb = Vec3::from_array(b.target);
        let tau = std::f32::consts::TAU;
        let mut dyaw = (a.yaw - b.yaw) % tau;
        if dyaw > std::f32::consts::PI {
            dyaw -= tau;
        } else if dyaw < -std::f32::consts::PI {
            dyaw += tau;
        }
        (ta - tb).length() < 1e-2
            && dyaw.abs() < 1e-3
            && (a.pitch - b.pitch).abs() < 1e-3
            && (a.distance - b.distance).abs() < 1e-2
            && a.orthographic == b.orthographic
    }

    fn transition_to_saved_view_internal(&mut self, sv: &SavedCameraView, record_history: bool) {
        if record_history {
            self.push_view_history();
        }
        self.projection = if sv.orthographic {
            ProjectionMode::Orthographic
        } else {
            ProjectionMode::Perspective
        };
        self.start_transition_to(
            Vec3::from_array(sv.target),
            sv.yaw,
            sv.pitch,
            sv.distance,
            0.28,
        );
    }

    fn set_standard_view_raw(&mut self, view: StandardView) {
        match view {
            StandardView::Isometric => {
                self.yaw = std::f32::consts::FRAC_PI_4;
                self.pitch = 0.615_479_7; // atan(1/sqrt(2)) true isometric
            }
            StandardView::Front => {
                self.yaw = 0.0;
                self.pitch = 0.0;
            }
            StandardView::Back => {
                self.yaw = std::f32::consts::PI;
                self.pitch = 0.0;
            }
            StandardView::Top => {
                self.yaw = 0.0;
                self.pitch = 1.53;
            }
            StandardView::Bottom => {
                self.yaw = 0.0;
                self.pitch = -1.53;
            }
            StandardView::Right => {
                self.yaw = std::f32::consts::FRAC_PI_2;
                self.pitch = 0.0;
            }
            StandardView::Left => {
                self.yaw = -std::f32::consts::FRAC_PI_2;
                self.pitch = 0.0;
            }
        }
    }

    pub fn transition_to_standard_view(&mut self, view: StandardView) {
        self.push_view_history();
        let mut goal = self.clone();
        goal.set_standard_view_raw(view);
        self.start_transition_to_f64(goal.target_f64(), goal.yaw, goal.pitch, goal.distance, 0.24);
    }

    pub fn transition_to_direction(&mut self, dir: Vec3) {
        if !dir.is_finite() || dir.normalize_or_zero().length_squared() < 0.5 {
            return;
        }
        self.push_view_history();
        let mut goal = self.clone();
        goal.look_from_direction(dir);
        self.start_transition_to_f64(goal.target_f64(), goal.yaw, goal.pitch, goal.distance, 0.24);
    }

    pub fn transition_to_frame(&mut self, frame: &PlaneFrame) {
        let normal = Vec3::new(
            frame.normal[0] as f32,
            frame.normal[1] as f32,
            frame.normal[2] as f32,
        );
        if !normal.is_finite() || normal.normalize_or_zero().length_squared() < 0.5 {
            return;
        }
        self.push_view_history();
        let mut goal = self.clone();
        goal.align_normal_to_frame_raw(frame);
        self.start_transition_to_f64(goal.target_f64(), goal.yaw, goal.pitch, goal.distance, 0.26);
    }

    pub fn transition_to_saved_view(&mut self, sv: &SavedCameraView) {
        self.transition_to_saved_view_internal(sv, true);
    }

    /// Sets the camera orbit pivot directly to an exact `f64` 3D world point (mm).
    pub fn focus_point_f64(&mut self, point_mm: [f64; 3]) {
        if point_mm.iter().all(|v| v.is_finite()) {
            self.transition = None;
            self.set_target_f64(point_mm);
        }
    }

    /// Sets the camera orbit pivot directly to a 3D point (legacy `f32` wrapper kept for tests).
    #[cfg(test)]
    pub fn focus_point(&mut self, point: Vec3) {
        if point.is_finite() {
            self.focus_point_f64([f64::from(point.x), f64::from(point.y), f64::from(point.z)]);
        }
    }

    /// Sets camera orientation to look from direction `dir` (pointing from target toward eye).
    pub fn look_from_direction(&mut self, dir: Vec3) {
        if !dir.is_finite() {
            return;
        }
        let d = dir.normalize_or_zero();
        if d.length_squared() < 0.5 {
            return;
        }
        self.transition = None;
        let horiz = (d.x * d.x + d.z * d.z).sqrt();
        self.pitch = d.y.atan2(horiz).clamp(-1.535, 1.535);
        if horiz > 1e-4 {
            self.yaw = d.x.atan2(d.z);
        }
    }

    /// Cleanly aligns the camera Normal-To any `PlaneFrame` (all 6 standard planes, rotated/tilted
    /// user `RefPlane`s, and planar 3D faces) without gimbal flip or NaN pitch/yaw.
    ///
    /// For near-horizontal planes whose normal points along `+Y` or `-Y`, derives `yaw` from the
    /// frame's local `+U` axis so screen-right aligns with `+U` and screen-up aligns with `+V`.
    pub fn align_normal_to_frame(&mut self, frame: &PlaneFrame) {
        let normal = Vec3::new(
            frame.normal[0] as f32,
            frame.normal[1] as f32,
            frame.normal[2] as f32,
        );
        if !normal.is_finite() || normal.normalize_or_zero().length_squared() < 0.5 {
            return;
        }
        self.transition = None;
        self.push_view_history();
        self.align_normal_to_frame_raw(frame);
    }

    fn align_normal_to_frame_raw(&mut self, frame: &PlaneFrame) {
        if frame.origin.iter().all(|v| v.is_finite()) {
            self.set_target_f64(frame.origin);
        }

        let normal = Vec3::new(
            frame.normal[0] as f32,
            frame.normal[1] as f32,
            frame.normal[2] as f32,
        );
        if !normal.is_finite() {
            return;
        }
        let d = normal.normalize_or_zero();
        if d.length_squared() < 0.5 {
            return;
        }

        let horiz = (d.x * d.x + d.z * d.z).sqrt();
        // Keep pitch strictly inside (-PI/2, +PI/2) so look_at_rh(..., Vec3::Y) never flips or NaNs
        self.pitch = d.y.atan2(horiz).clamp(-1.535, 1.535);
        if horiz > 1e-4 {
            self.yaw = d.x.atan2(d.z);
        } else {
            // Near-pole normal (+/-Y): derive yaw from local +U so camera right == (cos(yaw), 0, -sin(yaw)) ~= +U
            let ux = frame.u_axis[0] as f32;
            let uz = frame.u_axis[2] as f32;
            if ux.is_finite() && uz.is_finite() && (ux * ux + uz * uz) > 1e-8 {
                self.yaw = (-uz).atan2(ux);
            } else {
                self.yaw = 0.0;
            }
        }
    }

    pub fn save_view(&self, name: impl Into<String>) -> SavedCameraView {
        SavedCameraView {
            name: name.into(),
            target: self.target.to_array(),
            yaw: self.yaw,
            pitch: self.pitch,
            distance: self.distance,
            orthographic: self.projection == ProjectionMode::Orthographic,
        }
    }

    #[cfg(test)]
    pub fn apply_saved_view(&mut self, sv: &SavedCameraView) {
        self.transition = None;
        self.set_target_f64([
            f64::from(sv.target[0]),
            f64::from(sv.target[1]),
            f64::from(sv.target[2]),
        ]);
        self.yaw = sv.yaw;
        self.pitch = sv.pitch;
        self.distance = sv.distance;
        self.projection = if sv.orthographic {
            ProjectionMode::Orthographic
        } else {
            ProjectionMode::Perspective
        };
    }

    pub fn set_standard_view(&mut self, view: StandardView) {
        self.transition = None;
        self.push_view_history();
        self.set_standard_view_raw(view);
    }

    pub fn fit_bbox(&mut self, min: [f64; 3], max: [f64; 3]) {
        if !min.iter().all(|v| v.is_finite()) || !max.iter().all(|v| v.is_finite()) {
            return;
        }
        let dx = max[0] - min[0];
        let dy = max[1] - min[1];
        let dz = max[2] - min[2];
        let diag_f64 = (dx * dx + dy * dy + dz * dz).sqrt();
        if !diag_f64.is_finite() || diag_f64 <= 1e-3 {
            return;
        }
        let max_d_f64 = (diag_f64 * 20.0).max(50_000.0);
        if !max_d_f64.is_finite() || max_d_f64 > f64::from(f32::MAX) * 0.25 {
            return;
        }
        let center_f64 = [min[0] + 0.5 * dx, min[1] + 0.5 * dy, min[2] + 0.5 * dz];
        if !center_f64.iter().all(|v| v.is_finite()) {
            return;
        }
        self.transition = None;
        self.push_view_history();
        self.set_target_f64(center_f64);
        self.max_distance = max_d_f64 as f32;
        self.distance = ((diag_f64 * 1.45) as f32).clamp(20.0, self.max_distance);
    }

    /// Analytically computes a camera-relative `f64` picking ray `(origin_shift_mm, ray_origin_rel_mm,
    /// ray_dir_unit)` from normalized viewport coordinates `(u, v) in [0, 1]^2` without inverting a
    /// global `f32` matrix, preserving sub-nanometer ray accuracy at `250,000+ mm` / `750,000+ mm`
    /// in both perspective and orthographic projection modes.
    pub fn screen_ray_rel_f64(
        &self,
        u: f32,
        v: f32,
        aspect: f32,
    ) -> Option<([f64; 3], [f64; 3], [f64; 3])> {
        if !u.is_finite() || !v.is_finite() || !aspect.is_finite() {
            return None;
        }
        let aspect = f64::from(aspect).clamp(0.01, 100.0);
        let dist = if self.distance.is_finite() {
            f64::from(self.distance).max(0.5)
        } else {
            230.0
        };
        let fov = if self.fov_y_rad.is_finite() {
            f64::from(self.fov_y_rad).clamp(0.05, 3.0)
        } else {
            38.0_f64.to_radians()
        };

        let target_f64 = self.target_f64();
        let target_norm =
            (target_f64[0].powi(2) + target_f64[1].powi(2) + target_f64[2].powi(2)).sqrt();
        let active = target_norm > 1_000.0;
        let origin_shift_mm = if active { target_f64 } else { [0.0; 3] };
        let target_rel = if active { [0.0; 3] } else { target_f64 };

        let (right, up, z_cam) = self.camera_basis_f64();
        let eye_rel = [
            target_rel[0] + z_cam[0] * dist,
            target_rel[1] + z_cam[1] * dist,
            target_rel[2] + z_cam[2] * dist,
        ];
        let ndc_x = 2.0 * f64::from(u) - 1.0;
        let ndc_y = 1.0 - 2.0 * f64::from(v);
        let tan_half = (0.5 * fov).tan();

        match self.projection {
            ProjectionMode::Perspective => {
                let near = (dist * 0.002).max(0.1);
                let sx = ndc_x * aspect * tan_half;
                let sy = ndc_y * tan_half;
                // Unnormalized direction on the z_view = -1 plane: forward + sx * right + sy * up
                let du = [
                    -z_cam[0] + right[0] * sx + up[0] * sy,
                    -z_cam[1] + right[1] * sx + up[1] * sy,
                    -z_cam[2] + right[2] * sx + up[2] * sy,
                ];
                let len = (du[0] * du[0] + du[1] * du[1] + du[2] * du[2]).sqrt();
                if !len.is_finite() || len <= 1e-12 {
                    return None;
                }
                let dir = [du[0] / len, du[1] / len, du[2] / len];
                let origin_rel = [
                    eye_rel[0] + du[0] * near,
                    eye_rel[1] + du[1] * near,
                    eye_rel[2] + du[2] * near,
                ];
                Some((origin_shift_mm, origin_rel, dir))
            }
            ProjectionMode::Orthographic => {
                let hh = (dist * tan_half).max(1.0);
                let hw = hh * aspect;
                let span = (dist * 12.0).max(4000.0);
                // Matches `Mat4::orthographic_rh(-hw, hw, -hh, hh, -span * 0.5, span)`:
                // ndc_z = 0 lies at z_view = -(-span * 0.5) = +span * 0.5 along +z_cam.
                let near_shift = span * 0.5;
                let origin_rel = [
                    eye_rel[0]
                        + right[0] * (ndc_x * hw)
                        + up[0] * (ndc_y * hh)
                        + z_cam[0] * near_shift,
                    eye_rel[1]
                        + right[1] * (ndc_x * hw)
                        + up[1] * (ndc_y * hh)
                        + z_cam[1] * near_shift,
                    eye_rel[2]
                        + right[2] * (ndc_x * hw)
                        + up[2] * (ndc_y * hh)
                        + z_cam[2] * near_shift,
                ];
                let dir = [-z_cam[0], -z_cam[1], -z_cam[2]];
                Some((origin_shift_mm, origin_rel, dir))
            }
        }
    }

    /// Analytically projects a camera-relative `f64` point `pt_rel_mm` (already shifted by
    /// `origin_shift_mm` from [`screen_ray_rel_f64`]) into homogeneous `f64` clip coordinates
    /// `[clip_x, clip_y, clip_z, clip_w]` matching `wgpu` `[0, 1]` depth without `f32` matrix loss.
    pub fn project_rel_f64_to_clip(&self, pt_rel_mm: [f64; 3], aspect: f32) -> Option<[f64; 4]> {
        if !aspect.is_finite() || !pt_rel_mm.iter().all(|v| v.is_finite()) {
            return None;
        }
        let aspect = f64::from(aspect).clamp(0.01, 100.0);
        let dist = if self.distance.is_finite() {
            f64::from(self.distance).max(0.5)
        } else {
            230.0
        };
        let fov = if self.fov_y_rad.is_finite() {
            f64::from(self.fov_y_rad).clamp(0.05, 3.0)
        } else {
            38.0_f64.to_radians()
        };

        let target_f64 = self.target_f64();
        let target_norm =
            (target_f64[0].powi(2) + target_f64[1].powi(2) + target_f64[2].powi(2)).sqrt();
        let active = target_norm > 1_000.0;
        let target_rel = if active { [0.0; 3] } else { target_f64 };

        let (right, up, z_cam) = self.camera_basis_f64();
        let eye_rel = [
            target_rel[0] + z_cam[0] * dist,
            target_rel[1] + z_cam[1] * dist,
            target_rel[2] + z_cam[2] * dist,
        ];
        let d = [
            pt_rel_mm[0] - eye_rel[0],
            pt_rel_mm[1] - eye_rel[1],
            pt_rel_mm[2] - eye_rel[2],
        ];
        let vx = d[0] * right[0] + d[1] * right[1] + d[2] * right[2];
        let vy = d[0] * up[0] + d[1] * up[1] + d[2] * up[2];
        let vz = d[0] * z_cam[0] + d[1] * z_cam[1] + d[2] * z_cam[2];
        let tan_half = (0.5 * fov).tan();

        match self.projection {
            ProjectionMode::Perspective => {
                let near = (dist * 0.002).max(0.1);
                let far = (dist * 40.0).max(5000.0);
                let fy = 1.0 / tan_half;
                let fx = fy / aspect;
                let depth = -vz;
                let cx = vx * fx;
                let cy = vy * fy;
                let cz = (depth - near) * (far / (far - near));
                let cw = depth;
                Some([cx, cy, cz, cw])
            }
            ProjectionMode::Orthographic => {
                let hh = (dist * tan_half).max(1.0);
                let hw = hh * aspect;
                let span = (dist * 12.0).max(4000.0);
                let near = -span * 0.5;
                let far = span;
                let depth = -vz;
                let cx = vx / hw;
                let cy = vy / hh;
                let cz = (depth - near) / (far - near);
                Some([cx, cy, cz, 1.0])
            }
        }
    }

    /// Constructs the exact `f64` visibility ray from the camera frustum near plane directly
    /// through a camera-relative 3D point `pt_rel_mm` (already shifted by `origin_shift_mm`),
    /// returning `(ray_origin_rel_mm, ray_dir_unit, t_to_point_mm)`.
    /// Used for parallax-free edge occlusion testing without coarse distance-scaled fudge factors.
    pub fn visibility_ray_to_rel_point_f64(
        &self,
        pt_rel_mm: [f64; 3],
    ) -> Option<([f64; 3], [f64; 3], f64)> {
        if !pt_rel_mm.iter().all(|v| v.is_finite()) {
            return None;
        }
        let dist = if self.distance.is_finite() {
            f64::from(self.distance).max(0.5)
        } else {
            230.0
        };
        let target_f64 = self.target_f64();
        let target_norm =
            (target_f64[0].powi(2) + target_f64[1].powi(2) + target_f64[2].powi(2)).sqrt();
        let active = target_norm > 1_000.0;
        let target_rel = if active { [0.0; 3] } else { target_f64 };
        let (_, _, z_cam) = self.camera_basis_f64();
        let eye_rel = [
            target_rel[0] + z_cam[0] * dist,
            target_rel[1] + z_cam[1] * dist,
            target_rel[2] + z_cam[2] * dist,
        ];

        match self.projection {
            ProjectionMode::Perspective => {
                let near = (dist * 0.002).max(0.1);
                let v = [
                    pt_rel_mm[0] - eye_rel[0],
                    pt_rel_mm[1] - eye_rel[1],
                    pt_rel_mm[2] - eye_rel[2],
                ];
                let d_eye = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
                if !d_eye.is_finite() || d_eye <= 1e-12 {
                    return None;
                }
                let dir = [v[0] / d_eye, v[1] / d_eye, v[2] / d_eye];
                let forward_cos = -(dir[0] * z_cam[0] + dir[1] * z_cam[1] + dir[2] * z_cam[2]);
                if forward_cos <= 1e-9 {
                    return None;
                }
                let t_near = near / forward_cos;
                let t_target = d_eye - t_near;
                if !t_target.is_finite() || t_target <= 0.0 {
                    return None;
                }
                let origin_rel = [
                    eye_rel[0] + dir[0] * t_near,
                    eye_rel[1] + dir[1] * t_near,
                    eye_rel[2] + dir[2] * t_near,
                ];
                Some((origin_rel, dir, t_target))
            }
            ProjectionMode::Orthographic => {
                let span = (dist * 12.0).max(4000.0);
                let near_shift = span * 0.5;
                let dir = [-z_cam[0], -z_cam[1], -z_cam[2]];
                // Point on the orthographic near plane directly behind pt_rel_mm along +z_cam:
                let rel_eye = [
                    pt_rel_mm[0] - eye_rel[0],
                    pt_rel_mm[1] - eye_rel[1],
                    pt_rel_mm[2] - eye_rel[2],
                ];
                let vz = rel_eye[0] * z_cam[0] + rel_eye[1] * z_cam[1] + rel_eye[2] * z_cam[2];
                let t_target = near_shift - vz;
                if !t_target.is_finite() || t_target <= 0.0 {
                    return None;
                }
                let origin_rel = [
                    pt_rel_mm[0] + z_cam[0] * t_target,
                    pt_rel_mm[1] + z_cam[1] * t_target,
                    pt_rel_mm[2] + z_cam[2] * t_target,
                ];
                Some((origin_rel, dir, t_target))
            }
        }
    }

    /// Analytically projects an exact `f64` world point (mm) into normalized viewport coordinates
    /// `(u, v) in [0, 1]^2` without any global `f32` quantization, returning `None` if clipped.
    #[cfg(test)]
    pub fn project_world_f64_to_uv(&self, world_mm: [f64; 3], aspect: f32) -> Option<(f32, f32)> {
        if !aspect.is_finite() || !world_mm.iter().all(|v| v.is_finite()) {
            return None;
        }
        let aspect = f64::from(aspect).clamp(0.01, 100.0);
        let dist = if self.distance.is_finite() {
            f64::from(self.distance).max(0.5)
        } else {
            230.0
        };
        let fov = if self.fov_y_rad.is_finite() {
            f64::from(self.fov_y_rad).clamp(0.05, 3.0)
        } else {
            38.0_f64.to_radians()
        };
        let (right, up, z_cam) = self.camera_basis_f64();
        let target_f64 = self.target_f64();
        let rel_t = [
            world_mm[0] - target_f64[0],
            world_mm[1] - target_f64[1],
            world_mm[2] - target_f64[2],
        ];
        // Vector from eye to point: (world - target) - z_cam * dist
        let rel_e = [
            rel_t[0] - z_cam[0] * dist,
            rel_t[1] - z_cam[1] * dist,
            rel_t[2] - z_cam[2] * dist,
        ];
        let vx = rel_e[0] * right[0] + rel_e[1] * right[1] + rel_e[2] * right[2];
        let vy = rel_e[0] * up[0] + rel_e[1] * up[1] + rel_e[2] * up[2];
        let vz = rel_e[0] * z_cam[0] + rel_e[1] * z_cam[1] + rel_e[2] * z_cam[2];
        let tan_half = (0.5 * fov).tan();
        let (ndc_x, ndc_y) = match self.projection {
            ProjectionMode::Perspective => {
                let near = (dist * 0.002).max(0.1);
                let depth = -vz;
                if depth < near {
                    return None;
                }
                (vx / (depth * aspect * tan_half), vy / (depth * tan_half))
            }
            ProjectionMode::Orthographic => {
                let hh = (dist * tan_half).max(1.0);
                let hw = hh * aspect;
                (vx / hw, vy / hh)
            }
        };
        Some(((ndc_x * 0.5 + 0.5) as f32, (0.5 - ndc_y * 0.5) as f32))
    }

    /// Computes a world-space ray `(origin, unit_direction)` from normalized viewport coords `u, v in [0, 1]`.
    #[cfg(test)]
    pub fn screen_ray(&self, u: f32, v: f32, aspect: f32) -> (Vec3, Vec3) {
        if !u.is_finite() || !v.is_finite() {
            return (Vec3::ZERO, Vec3::NEG_Z);
        }
        let vp = self.view_proj(aspect);
        if !vp.is_finite() || vp.determinant().abs() <= 1e-12 {
            return (Vec3::ZERO, Vec3::NEG_Z);
        }
        let ndc_x = 2.0 * u - 1.0;
        let ndc_y = 1.0 - 2.0 * v;
        let inv_vp = vp.inverse();
        let near_h = inv_vp * Vec4::new(ndc_x, ndc_y, 0.0, 1.0);
        let far_h = inv_vp * Vec4::new(ndc_x, ndc_y, 1.0, 1.0);
        if !near_h.is_finite()
            || !far_h.is_finite()
            || near_h.w.abs() <= 1e-12
            || far_h.w.abs() <= 1e-12
        {
            return (Vec3::ZERO, Vec3::NEG_Z);
        }
        let near = near_h.truncate() / near_h.w;
        let far = far_h.truncate() / far_h.w;
        (near, (far - near).normalize_or_zero())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn perspective_and_orthographic_projection_and_rays_are_consistent() {
        let mut cam = OrbitCamera::default();
        cam.set_standard_view(StandardView::Front);
        cam.target = Vec3::new(10.0, 20.0, 30.0);
        cam.distance = 200.0;
        let aspect = 1.5;

        for mode in [ProjectionMode::Perspective, ProjectionMode::Orthographic] {
            cam.projection = mode;
            let vp = cam.view_proj(aspect);
            let clip = vp * Vec4::new(cam.target.x, cam.target.y, cam.target.z, 1.0);
            let ndc = clip.truncate() / clip.w;
            assert!(
                ndc.x.abs() < 1e-4 && ndc.y.abs() < 1e-4,
                "target must map to center in {mode:?}"
            );
            assert!(
                ndc.z > 0.0 && ndc.z < 1.0,
                "target depth must be in (0, 1) in {mode:?}, got {}",
                ndc.z
            );

            let (ro, rd) = cam.screen_ray(0.5, 0.5, aspect);
            // Center ray must pass right through target
            let to_target = cam.target - ro;
            let perp = to_target - rd * to_target.dot(rd);
            assert!(
                perp.length() < 1e-3,
                "center ray missed target in {mode:?}: {}",
                perp.length()
            );
        }

        // In orthographic mode, off-center rays MUST be strictly parallel and span 2*hw
        cam.projection = ProjectionMode::Orthographic;
        let (o1, d1) = cam.screen_ray(0.2, 0.5, aspect);
        let (o2, d2) = cam.screen_ray(0.8, 0.5, aspect);
        assert!(
            (d1.dot(d2) - 1.0).abs() < 1e-5,
            "ortho rays must be parallel"
        );
        let expected_dx = 0.6 * 2.0 * cam.ortho_half_height() * aspect;
        assert!(((o2 - o1).length() - expected_dx).abs() < 0.05);

        // Saved view roundtrip + look_from_direction
        let sv = cam.save_view("Detail1");
        cam.set_standard_view(StandardView::Top);
        cam.apply_saved_view(&sv);
        assert_eq!(cam.projection, ProjectionMode::Orthographic);
        assert!((cam.target - Vec3::new(10.0, 20.0, 30.0)).length() < 1e-5);
        cam.look_from_direction(Vec3::new(1.0, 1.0, 1.0));
        assert!((cam.yaw - std::f32::consts::FRAC_PI_4).abs() < 1e-4);
    }

    #[test]
    fn align_normal_to_frame_handles_all_standard_tilted_and_face_frames() {
        let frames = [
            ("Front", PlaneFrame::front()),
            ("Back", PlaneFrame::back()),
            ("Top", PlaneFrame::top()),
            ("Bottom", PlaneFrame::bottom()),
            ("Right", PlaneFrame::right()),
            ("Left", PlaneFrame::left()),
            (
                "TiltedUV",
                PlaneFrame::front().offset(25.0).rotated_uv(35.0, -25.0),
            ),
            (
                "NearPole89_9",
                PlaneFrame::front().offset(-10.0).rotated_around_u(89.9),
            ),
            (
                "RotatedTopFace",
                PlaneFrame {
                    origin: [12.0, 40.0, -8.0],
                    u_axis: [0.0, 0.0, -1.0],
                    v_axis: [-1.0, 0.0, 0.0],
                    normal: [0.0, 1.0, 0.0],
                },
            ),
        ];

        for (label, frame) in frames {
            // Start from an arbitrary skewed orientation to ensure stale yaw/pitch never leak
            let mut cam = OrbitCamera {
                yaw: 2.37,
                pitch: -0.88,
                distance: 220.0,
                ..Default::default()
            };

            cam.align_normal_to_frame(&frame);

            assert!(cam.yaw.is_finite(), "{label}: yaw must be finite");
            assert!(cam.pitch.is_finite(), "{label}: pitch must be finite");
            assert!(
                cam.pitch.abs() <= 1.535 + 1e-6,
                "{label}: pitch must stay strictly away from +/-PI/2 pole"
            );

            let view = cam.view_matrix();
            assert!(view.is_finite(), "{label}: view_matrix must be finite");
            assert!(
                (view.determinant() - 1.0).abs() < 1e-3,
                "{label}: view_matrix must remain right-handed orthonormal"
            );

            let expected_origin = Vec3::new(
                frame.origin[0] as f32,
                frame.origin[1] as f32,
                frame.origin[2] as f32,
            );
            assert!(
                (cam.target - expected_origin).length() < 1e-4,
                "{label}: target must focus on frame origin"
            );

            // Viewing direction (target -> eye) must align tightly with plane normal
            let expected_n = Vec3::new(
                frame.normal[0] as f32,
                frame.normal[1] as f32,
                frame.normal[2] as f32,
            )
            .normalize();
            let actual_dir = (cam.eye() - cam.target).normalize();
            assert!(
                actual_dir.dot(expected_n) > 0.998,
                "{label}: eye direction {actual_dir:?} did not align with normal {expected_n:?} (dot={})",
                actual_dir.dot(expected_n)
            );

            // Frame origin must project right onto viewport center
            let vp = cam.view_proj(1.6);
            let clip = vp * Vec4::new(expected_origin.x, expected_origin.y, expected_origin.z, 1.0);
            let ndc = clip.truncate() / clip.w;
            assert!(
                ndc.x.abs() < 1e-4 && ndc.y.abs() < 1e-4,
                "{label}: origin did not project to center: {ndc:?}"
            );
        }

        // Verify Top / Bottom yaw aligns camera screen-right with +U rather than keeping stale yaw
        let mut cam_top = OrbitCamera {
            yaw: 2.5,
            ..Default::default()
        };
        cam_top.align_normal_to_frame(&PlaneFrame::top());
        assert!(cam_top.yaw.abs() < 1e-4, "Top yaw should reset to 0");

        let mut cam_rot_top = OrbitCamera::default();
        cam_rot_top.align_normal_to_frame(&PlaneFrame {
            origin: [0.0, 10.0, 0.0],
            u_axis: [0.0, 0.0, -1.0],
            v_axis: [-1.0, 0.0, 0.0],
            normal: [0.0, 1.0, 0.0],
        });
        assert!(
            (cam_rot_top.yaw - std::f32::consts::FRAC_PI_2).abs() < 1e-4,
            "Rotated top face should align camera right with +U"
        );

        // Degenerate / NaN frame must not poison camera state
        let mut cam_bad = OrbitCamera::default();
        let orig_yaw = cam_bad.yaw;
        let orig_pitch = cam_bad.pitch;
        cam_bad.align_normal_to_frame(&PlaneFrame {
            origin: [f64::NAN, 0.0, 0.0],
            u_axis: [0.0, 0.0, 0.0],
            v_axis: [0.0, 0.0, 0.0],
            normal: [0.0, 0.0, 0.0],
        });
        assert_eq!(cam_bad.yaw, orig_yaw);
        assert_eq!(cam_bad.pitch, orig_pitch);
        assert!(cam_bad.target.is_finite());
    }

    #[test]
    fn smooth_camera_transition_interpolates_shortest_yaw_and_completes_cleanly() {
        let mut cam = OrbitCamera {
            target: Vec3::ZERO,
            yaw: 3.0, // ~172 deg
            pitch: 0.0,
            distance: 200.0,
            ..Default::default()
        };

        // Transition across the +/-PI seam to -3.0 (~-172 deg): shortest arc is +0.283 rad, NOT -6.0 rad!
        cam.start_transition_to(Vec3::new(20.0, 10.0, 0.0), -3.0, 0.8, 120.0, 0.25);
        assert!(cam.is_transitioning());

        // Midpoint step
        assert!(cam.tick(0.05));
        assert!(cam.tick(0.075)); // elapsed = 0.125 = 50%
        assert!((cam.target - Vec3::new(10.0, 5.0, 0.0)).length() < 1e-3);
        assert!((cam.distance - 160.0).abs() < 1e-2);
        // Yaw must be near +PI (crossing the short arc), never near 0!
        assert!(
            cam.yaw.abs() > 2.8,
            "yaw should cross shortest arc around PI, got {}",
            cam.yaw
        );

        // Complete transition
        assert!(cam.tick(0.075));
        assert!(!cam.tick(0.06));
        assert!(!cam.is_transitioning());
        assert!((cam.target - Vec3::new(20.0, 10.0, 0.0)).length() < 1e-4);
        assert!((cam.pitch - 0.8).abs() < 1e-4);
        assert!((cam.distance - 120.0).abs() < 1e-4);
    }

    #[test]
    fn camera_fit_and_zoom_scale_dynamically_for_5m_vehicle_bbox() {
        let mut cam = OrbitCamera::default();
        // 5.0m x 2.1m x 1.2m hypercar bounding box (diagonal ~5,554 mm -> ideal fit ~8,053 mm)
        cam.fit_bbox([-2000.0, -420.0, -1050.0], [3000.0, 780.0, 1050.0]);
        assert!(
            cam.distance > 7500.0,
            "5m vehicle fit distance must not be clamped at 4000 mm, got {}",
            cam.distance
        );
        assert!(cam.max_distance >= 50_000.0);
        // Zooming out further past 5,000 mm must work smoothly without clamping at 5,000 mm
        let before = cam.distance;
        cam.zoom(-400.0);
        assert!(
            cam.distance > before * 1.5,
            "zoom-out must scale past 5000 mm, got {}",
            cam.distance
        );
    }

    #[test]
    fn view_history_push_dedup_cap_and_pop_restores_previous_pose() {
        let mut cam = OrbitCamera::default();
        assert!(!cam.can_go_back());
        assert!(!cam.pop_previous_view());

        // Push initial view and verify deduplication
        cam.target = Vec3::new(10.0, 20.0, 30.0);
        cam.yaw = 0.45;
        cam.pitch = 0.35;
        cam.distance = 180.0;
        cam.push_view_history();
        cam.push_view_history();
        assert_eq!(cam.view_history.len(), 1);
        assert!(cam.can_go_back());

        // Transition to Front (pushes current pose if changed; here it's identical so stays 1)
        cam.transition_to_standard_view(StandardView::Front);
        // Complete transition
        for _ in 0..10 {
            cam.tick(0.05);
        }
        assert!(cam.yaw.abs() < 1e-4 && cam.pitch.abs() < 1e-4);

        // Transition to Top -> pushes Front onto history (now 2 entries)
        cam.transition_to_standard_view(StandardView::Top);
        for _ in 0..10 {
            cam.tick(0.05);
        }
        assert_eq!(cam.view_history.len(), 2);

        // Pop back to Front (must NOT re-push Top into history)
        assert!(cam.pop_previous_view());
        assert_eq!(cam.view_history.len(), 1);
        for _ in 0..10 {
            cam.tick(0.05);
        }
        assert!(cam.yaw.abs() < 1e-4 && cam.pitch.abs() < 1e-4);

        // Pop back to initial custom pose
        assert!(cam.pop_previous_view());
        assert!(!cam.can_go_back());
        for _ in 0..10 {
            cam.tick(0.05);
        }
        assert!((cam.target - Vec3::new(10.0, 20.0, 30.0)).length() < 1e-3);
        assert!((cam.yaw - 0.45).abs() < 1e-3);
        assert!((cam.pitch - 0.35).abs() < 1e-3);
        assert!((cam.distance - 180.0).abs() < 1e-2);

        // Verify cap at MAX_VIEW_HISTORY (24)
        for i in 0..40 {
            cam.distance = 100.0 + (i as f32) * 15.0;
            cam.yaw = (i as f32) * 0.1;
            cam.push_view_history();
        }
        assert_eq!(cam.view_history.len(), MAX_VIEW_HISTORY);
        // Oldest entries (0..16) were dropped; top of stack is i = 39
        assert!((cam.view_history.last().unwrap().distance - (100.0 + 39.0 * 15.0)).abs() < 1e-3);
        assert!((cam.view_history.first().unwrap().distance - (100.0 + 16.0 * 15.0)).abs() < 1e-3);
    }

    #[test]
    fn view_history_auto_records_fit_direction_frame_and_saved_view() {
        let mut cam = OrbitCamera::default();
        let initial_target = cam.target;
        let initial_dist = cam.distance;

        cam.fit_bbox([-50.0, -50.0, -50.0], [50.0, 50.0, 50.0]);
        assert_eq!(cam.view_history.len(), 1);

        cam.transition_to_direction(Vec3::new(1.0, 0.2, 0.5));
        for _ in 0..10 {
            cam.tick(0.05);
        }
        assert_eq!(cam.view_history.len(), 2);

        cam.transition_to_frame(&PlaneFrame::right());
        for _ in 0..10 {
            cam.tick(0.05);
        }
        assert_eq!(cam.view_history.len(), 3);

        let saved = SavedCameraView {
            name: "Custom".into(),
            target: [5.0, 6.0, 7.0],
            yaw: 1.1,
            pitch: 0.2,
            distance: 310.0,
            orthographic: true,
        };
        cam.transition_to_saved_view(&saved);
        for _ in 0..10 {
            cam.tick(0.05);
        }
        assert_eq!(cam.view_history.len(), 4);
        assert_eq!(cam.projection, ProjectionMode::Orthographic);

        // Pop all 4 back to original state
        for _ in 0..4 {
            assert!(cam.pop_previous_view());
            for _ in 0..10 {
                cam.tick(0.05);
            }
        }
        assert!(!cam.can_go_back());
        assert!((cam.target - initial_target).length() < 1e-2);
        assert!((cam.distance - initial_dist).abs() < 1e-1);
        assert_eq!(cam.projection, ProjectionMode::Perspective);
    }

    #[test]
    fn v19_2_1_camera_guards_nonfinite_inputs_large_origin_pan_and_transition_cancellation() {
        // 1. Collapsed pane (aspect = +Inf / NaN) MUST stay finite in both projections & rays
        let mut cam = OrbitCamera::default();
        for mode in [ProjectionMode::Perspective, ProjectionMode::Orthographic] {
            cam.projection = mode;
            for bad_aspect in [f32::INFINITY, f32::NEG_INFINITY, f32::NAN, 0.0, -2.0] {
                let pm = cam.proj_matrix(bad_aspect);
                assert!(
                    pm.is_finite(),
                    "proj_matrix({bad_aspect}) in {mode:?} must be finite"
                );
                let (orig, dir) = cam.screen_ray(0.5, 0.5, bad_aspect);
                assert!(orig.is_finite() && dir.is_finite());
                assert!(dir.length() > 0.99);
            }
        }

        // 2. Non-finite orbit / zoom / duration_s MUST NOT poison camera or freeze transitions
        let mut cam2 = OrbitCamera::default();
        let (y0, p0, d0) = (cam2.yaw, cam2.pitch, cam2.distance);
        cam2.orbit(f32::NAN, f32::INFINITY);
        cam2.zoom(f32::NAN);
        cam2.zoom(f32::NEG_INFINITY);
        assert_eq!((cam2.yaw, cam2.pitch, cam2.distance), (y0, p0, d0));
        cam2.start_transition_to(Vec3::new(10.0, 20.0, 30.0), 1.0, 0.2, 150.0, f32::INFINITY);
        assert!(
            !cam2.is_transitioning(),
            "duration_s = INFINITY MUST be rejected instead of pinning transition forever"
        );

        // 3. Floating-origin pan at |target| = 1e8 mm with distance = 5 mm stays cancellation-free
        let mut cam_far = OrbitCamera::default();
        cam_far.set_standard_view(StandardView::Front);
        cam_far.set_target_f64([1.0e8, 2.0e7, -3.0e7]);
        cam_far.distance = 5.0;
        let t_before = cam_far.target_f64();
        cam_far.pan(50.0, 25.0, 500.0);
        let t_after = cam_far.target_f64();
        assert!(t_after.iter().all(|v| v.is_finite()));
        assert!(
            (t_after[0] - t_before[0]).abs() > 1e-4 && (t_after[1] - t_before[1]).abs() > 1e-4,
            "pan at 1e8 mm must move cleanly without f32 cancellation: before={t_before:?}, after={t_after:?}"
        );

        // 4. Instant setters cancel active transitions and sync target_f64 (incl. fit_bbox at 1e7 mm)
        let mut cam_tr = OrbitCamera::default();
        cam_tr.start_transition_to(Vec3::new(50.0, 50.0, 50.0), 1.2, 0.4, 300.0, 1.0);
        assert!(cam_tr.is_transitioning());
        cam_tr.fit_bbox(
            [1.0e7, 2.0e7, 3.0e7],
            [1.0e7 + 10.0, 2.0e7 + 10.0, 3.0e7 + 10.0],
        );
        assert!(
            !cam_tr.is_transitioning(),
            "fit_bbox must cancel active transition"
        );
        let tf = cam_tr.target_f64();
        assert!((tf[0] - (1.0e7 + 5.0)).abs() < 1e-6);
        assert!((tf[1] - (2.0e7 + 5.0)).abs() < 1e-6);
        assert!((tf[2] - (3.0e7 + 5.0)).abs() < 1e-6);

        cam_tr.start_transition_to(Vec3::ZERO, 0.1, 0.1, 100.0, 1.0);
        cam_tr.focus_point(Vec3::new(1.0, 2.0, 3.0));
        assert!(!cam_tr.is_transitioning());
        assert_eq!(cam_tr.target_f64(), [1.0, 2.0, 3.0]);

        cam_tr.start_transition_to(Vec3::ZERO, 0.1, 0.1, 100.0, 1.0);
        cam_tr.set_standard_view(StandardView::Top);
        assert!(!cam_tr.is_transitioning());

        cam_tr.start_transition_to(Vec3::ZERO, 0.1, 0.1, 100.0, 1.0);
        cam_tr.look_from_direction(Vec3::X);
        assert!(!cam_tr.is_transitioning());

        cam_tr.start_transition_to(Vec3::ZERO, 0.1, 0.1, 100.0, 1.0);
        cam_tr.align_normal_to_frame(&PlaneFrame {
            origin: [1.0e6 + 0.125, -5.0, 2.5],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
            normal: [0.0, 0.0, 1.0],
        });
        assert!(!cam_tr.is_transitioning());
        assert!((cam_tr.target_f64()[0] - (1.0e6 + 0.125)).abs() < 1e-9);
    }

    #[test]
    fn analytical_screen_ray_rel_f64_matches_matrix_and_preserves_sub_micron_at_750m() {
        let aspect = 800.0_f32 / 600.0_f32;
        for mode in [ProjectionMode::Perspective, ProjectionMode::Orthographic] {
            let mut cam = OrbitCamera {
                projection: mode,
                yaw: 0.48,
                pitch: 0.35,
                distance: 120.0,
                ..Default::default()
            };
            cam.set_target_f64([12.5, -7.25, 31.0]);

            let fo = cam.floating_origin_frame(aspect);
            // Independent f64 matrix inverse reference to verify our analytical ray to < 1e-11
            let dist_f64 = f64::from(cam.distance);
            let fov_f64 = f64::from(cam.fov_y_rad);
            let aspect_f64 = f64::from(aspect);
            let (r64, u64, z64) = cam.camera_basis_f64();
            let tgt_rel = [
                cam.target_f64()[0] - fo.origin_shift_mm[0],
                cam.target_f64()[1] - fo.origin_shift_mm[1],
                cam.target_f64()[2] - fo.origin_shift_mm[2],
            ];
            let eye_rel_64 = glam::DVec3::new(
                tgt_rel[0] + z64[0] * dist_f64,
                tgt_rel[1] + z64[1] * dist_f64,
                tgt_rel[2] + z64[2] * dist_f64,
            );
            let _ = (r64, u64);
            let view_64 = glam::DMat4::look_at_rh(
                eye_rel_64,
                glam::DVec3::from_array(tgt_rel),
                glam::DVec3::Y,
            );
            let proj_64 = match mode {
                ProjectionMode::Perspective => glam::DMat4::perspective_rh(
                    fov_f64,
                    aspect_f64,
                    (dist_f64 * 0.002).max(0.1),
                    (dist_f64 * 40.0).max(5000.0),
                ),
                ProjectionMode::Orthographic => {
                    let hh = (dist_f64 * (fov_f64 * 0.5).tan()).max(1.0);
                    let hw = hh * aspect_f64;
                    let span = (dist_f64 * 12.0).max(4000.0);
                    glam::DMat4::orthographic_rh(-hw, hw, -hh, hh, -span * 0.5, span)
                }
            };
            let inv_vp_64 = (proj_64 * view_64).inverse();

            for (u, v) in [(0.5_f32, 0.5_f32), (0.2, 0.3), (0.85, 0.72)] {
                let (ro_m, rd_m) = fo.screen_ray_rel(u, v);
                let (shift, ro_f64, rd_f64) = cam
                    .screen_ray_rel_f64(u, v, aspect)
                    .expect("analytical f64 ray");
                assert_eq!(shift, fo.origin_shift_mm);

                let ndc_x = 2.0 * f64::from(u) - 1.0;
                let ndc_y = 1.0 - 2.0 * f64::from(v);
                let nh = inv_vp_64 * glam::DVec4::new(ndc_x, ndc_y, 0.0, 1.0);
                let fh = inv_vp_64 * glam::DVec4::new(ndc_x, ndc_y, 1.0, 1.0);
                let ref_o = (nh.truncate() / nh.w).to_array();
                let ref_d = ((fh.truncate() / fh.w) - (nh.truncate() / nh.w))
                    .normalize()
                    .to_array();

                for k in 0..3 {
                    // Exact match against f64 DMat4::inverse reference
                    assert!(
                        (ro_f64[k] - ref_o[k]).abs() < 1e-9,
                        "mode={mode:?} u={u} v={v} f64 origin mismatch axis {k}: got={} ref={}",
                        ro_f64[k],
                        ref_o[k]
                    );
                    assert!(
                        (rd_f64[k] - ref_d[k]).abs() < 1e-11,
                        "mode={mode:?} u={u} v={v} f64 dir mismatch axis {k}: got={} ref={}",
                        rd_f64[k],
                        ref_d[k]
                    );
                    // Coarse agreement with legacy f32 Mat4::inverse (which suffers ~1e-5 far/near conditioning error)
                    assert!(
                        (ro_f64[k] - f64::from(ro_m[k])).abs() < 1e-2,
                        "mode={mode:?} u={u} v={v} f32 origin drift axis {k}: f64={} mat={}",
                        ro_f64[k],
                        ro_m[k]
                    );
                    assert!(
                        (rd_f64[k] - f64::from(rd_m[k])).abs() < 5e-5,
                        "mode={mode:?} u={u} v={v} f32 dir drift axis {k}: f64={} mat={}",
                        rd_f64[k],
                        rd_m[k]
                    );
                }
            }
        }

        // Far-origin round-trip at 750 m across multiple perspectives & distances:
        // projecting a world point to (u,v) and intersecting its analytical f64 ray with the plane
        // Z = pt[2] recovers the point well within < 0.05 um.
        let origin = [500_000.0_f64, 900_000.0, -750_000.0];
        let pt_a = [origin[0] + 2.5, origin[1] + 5.0, origin[2] + 10.001];
        let pt_b = [origin[0] + 2.5, origin[1] + 5.0, origin[2] + 10.000];
        for (mode, yaw, pitch, dist) in [
            (ProjectionMode::Perspective, 0.0_f32, 0.0_f32, 35.0_f32),
            (ProjectionMode::Orthographic, 0.0, 0.0, 35.0),
            (ProjectionMode::Perspective, 0.42, 0.31, 45.0),
            (ProjectionMode::Perspective, 0.785, 0.615, 250.0),
        ] {
            let mut cam = OrbitCamera {
                projection: mode,
                yaw,
                pitch,
                distance: dist,
                ..Default::default()
            };
            cam.set_target_f64([origin[0] + 5.0, origin[1] + 5.0, origin[2] + 10.0]);

            let (ua, va) = cam
                .project_world_f64_to_uv(pt_a, aspect)
                .expect("project pt_a");
            let (ub, vb) = cam
                .project_world_f64_to_uv(pt_b, aspect)
                .expect("project pt_b");
            let (shift_a, ro_a, rd_a) = cam.screen_ray_rel_f64(ua, va, aspect).expect("ray a");
            let (shift_b, ro_b, rd_b) = cam.screen_ray_rel_f64(ub, vb, aspect).expect("ray b");
            let ta = ((pt_a[2] - shift_a[2]) - ro_a[2]) / rd_a[2];
            let tb = ((pt_b[2] - shift_b[2]) - ro_b[2]) / rd_b[2];
            let rec_a = [
                shift_a[0] + ro_a[0] + rd_a[0] * ta,
                shift_a[1] + ro_a[1] + rd_a[1] * ta,
                shift_a[2] + ro_a[2] + rd_a[2] * ta,
            ];
            let rec_b = [
                shift_b[0] + ro_b[0] + rd_b[0] * tb,
                shift_b[1] + ro_b[1] + rd_b[1] * tb,
                shift_b[2] + ro_b[2] + rd_b[2] * tb,
            ];
            assert!(((rec_a[2] - rec_b[2]) - 0.001).abs() < 1e-9);
            assert!(
                (rec_a[0] - pt_a[0]).abs() < 5e-5 && (rec_a[1] - pt_a[1]).abs() < 5e-5,
                "mode={mode:?} dist={dist} XY drift too large: rec_a={rec_a:?} pt_a={pt_a:?}"
            );
        }
    }
}
