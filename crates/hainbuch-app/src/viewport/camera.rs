use glam::{Mat4, Vec3, Vec4};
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

    /// Projects a `f64` world-space point into clip space via the shifted floating-origin matrix.
    pub fn project_world_f64(&self, world_mm: [f64; 3]) -> glam::Vec4 {
        let p = self.shift_point_f64(world_mm);
        self.view_proj_rel * glam::Vec4::new(p.x, p.y, p.z, 1.0)
    }

    /// Computes a camera-relative `(origin_rel, dir)` ray from normalized viewport coordinates
    /// `(u, v) in [0, 1]^2` directly in floating-origin space (`origin_shift_mm` subtracted) so
    /// picking remains free of `f32` cancellation jitter even beyond `100,000 mm`.
    pub fn screen_ray_rel(&self, u: f32, v: f32) -> (Vec3, Vec3) {
        let ndc_x = 2.0 * u - 1.0;
        let ndc_y = 1.0 - 2.0 * v;
        let inv_vp = self.view_proj_rel.inverse();
        let near_h = inv_vp * Vec4::new(ndc_x, ndc_y, 0.0, 1.0);
        let far_h = inv_vp * Vec4::new(ndc_x, ndc_y, 1.0, 1.0);
        let near = near_h.truncate() / near_h.w;
        let far = far_h.truncate() / far_h.w;
        (near, (far - near).normalize_or_zero())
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
    start_target: Vec3,
    end_target: Vec3,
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
    pub fn eye(&self) -> Vec3 {
        let cp = self.pitch.cos();
        let offset = Vec3::new(
            self.distance * cp * self.yaw.sin(),
            self.distance * self.pitch.sin(),
            self.distance * cp * self.yaw.cos(),
        );
        self.target + offset
    }

    pub fn view_matrix(&self) -> Mat4 {
        Mat4::look_at_rh(self.eye(), self.target, Vec3::Y)
    }

    pub fn ortho_half_height(&self) -> f32 {
        (self.distance * (self.fov_y_rad * 0.5).tan()).max(1.0)
    }

    pub fn proj_matrix(&self, aspect: f32) -> Mat4 {
        let aspect = aspect.max(0.01);
        match self.projection {
            ProjectionMode::Perspective => {
                let near = (self.distance * 0.002).max(0.1);
                let far = (self.distance * 40.0).max(5000.0);
                Mat4::perspective_rh(self.fov_y_rad, aspect, near, far)
            }
            ProjectionMode::Orthographic => {
                let hh = self.ortho_half_height();
                let hw = hh * aspect;
                // Wide depth range centered around target so zoomed ortho views never clip geometry
                let span = (self.distance * 12.0).max(4000.0);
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
        FloatingOriginFrame {
            origin_shift_mm,
            view_proj_rel,
            eye_rel,
            active,
        }
    }

    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.transition = None;
        self.yaw -= dx * 0.0075;
        self.pitch = (self.pitch + dy * 0.0075).clamp(-1.54, 1.54);
    }

    pub fn pan(&mut self, dx: f32, dy: f32, viewport_height: f32) {
        self.transition = None;
        let view = self.view_matrix();
        let right = Vec3::new(view.x_axis.x, view.y_axis.x, view.z_axis.x).normalize();
        let up = Vec3::new(view.x_axis.y, view.y_axis.y, view.z_axis.y).normalize();
        let scale = f64::from((2.0 * self.ortho_half_height()) / viewport_height.max(1.0));
        let mut t = self.target_f64();
        t[0] += (f64::from(up.x) * f64::from(dy) - f64::from(right.x) * f64::from(dx)) * scale;
        t[1] += (f64::from(up.y) * f64::from(dy) - f64::from(right.y) * f64::from(dx)) * scale;
        t[2] += (f64::from(up.z) * f64::from(dy) - f64::from(right.z) * f64::from(dx)) * scale;
        self.set_target_f64(t);
    }

    pub fn zoom(&mut self, scroll_delta: f32) {
        self.transition = None;
        let factor = (-scroll_delta * 0.0052).exp();
        let max_d = self.max_distance.max(50_000.0);
        self.distance = (self.distance * factor).clamp(5.0, max_d);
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
        if !target.is_finite() || !yaw.is_finite() || !pitch.is_finite() || !distance.is_finite() {
            return;
        }
        let end_pitch = pitch.clamp(-1.535, 1.535);
        let max_d = self.max_distance.max(50_000.0);
        let end_distance = distance.clamp(5.0, max_d);
        if duration_s <= 1e-4 {
            self.target = target;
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
            start_target: self.target,
            end_target: target,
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
        self.target = tr.start_target.lerp(tr.end_target, s);
        self.yaw = tr.start_yaw + (tr.end_yaw - tr.start_yaw) * s;
        self.pitch = (tr.start_pitch + (tr.end_pitch - tr.start_pitch) * s).clamp(-1.535, 1.535);
        self.distance = tr.start_distance + (tr.end_distance - tr.start_distance) * s;
        if u >= 1.0 {
            self.target = tr.end_target;
            self.yaw = tr.end_yaw;
            self.pitch = tr.end_pitch;
            self.distance = tr.end_distance;
            self.transition = None;
            false
        } else {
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
        self.start_transition_to(goal.target, goal.yaw, goal.pitch, goal.distance, 0.24);
    }

    pub fn transition_to_direction(&mut self, dir: Vec3) {
        if !dir.is_finite() || dir.normalize_or_zero().length_squared() < 0.5 {
            return;
        }
        self.push_view_history();
        let mut goal = self.clone();
        goal.look_from_direction(dir);
        self.start_transition_to(goal.target, goal.yaw, goal.pitch, goal.distance, 0.24);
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
        self.start_transition_to(goal.target, goal.yaw, goal.pitch, goal.distance, 0.26);
    }

    pub fn transition_to_saved_view(&mut self, sv: &SavedCameraView) {
        self.transition_to_saved_view_internal(sv, true);
    }

    /// Sets the camera orbit pivot directly to a 3D point (e.g. selected face/edge/plane centroid).
    pub fn focus_point(&mut self, point: Vec3) {
        if point.is_finite() {
            self.target = point;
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
        self.push_view_history();
        self.align_normal_to_frame_raw(frame);
    }

    fn align_normal_to_frame_raw(&mut self, frame: &PlaneFrame) {
        let origin = Vec3::new(
            frame.origin[0] as f32,
            frame.origin[1] as f32,
            frame.origin[2] as f32,
        );
        if origin.is_finite() {
            self.target = origin;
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
        self.target = Vec3::from_array(sv.target);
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
        self.push_view_history();
        self.set_standard_view_raw(view);
    }

    pub fn fit_bbox(&mut self, min: [f64; 3], max: [f64; 3]) {
        let lo = Vec3::new(min[0] as f32, min[1] as f32, min[2] as f32);
        let hi = Vec3::new(max[0] as f32, max[1] as f32, max[2] as f32);
        let diag = (hi - lo).length();
        if diag.is_finite() && diag > 1e-3 {
            self.push_view_history();
            self.target = (lo + hi) * 0.5;
            self.max_distance = (diag * 20.0).max(50_000.0);
            self.distance = (diag * 1.45).clamp(20.0, self.max_distance);
        }
    }

    /// Computes a world-space ray `(origin, unit_direction)` from normalized viewport coords `u, v in [0, 1]`.
    pub fn screen_ray(&self, u: f32, v: f32, aspect: f32) -> (Vec3, Vec3) {
        let ndc_x = 2.0 * u - 1.0;
        let ndc_y = 1.0 - 2.0 * v;
        let inv_vp = self.view_proj(aspect).inverse();
        let near_h = inv_vp * Vec4::new(ndc_x, ndc_y, 0.0, 1.0);
        let far_h = inv_vp * Vec4::new(ndc_x, ndc_y, 1.0, 1.0);
        let near = near_h.truncate() / near_h.w;
        let far = far_h.truncate() / far_h.w;
        (near, (far - near).normalize())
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
}
