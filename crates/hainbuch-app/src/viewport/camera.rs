use glam::{Mat4, Vec3, Vec4};
use hainbuch_core::SavedCameraView;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProjectionMode {
    Perspective,
    Orthographic,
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
pub struct OrbitCamera {
    pub target: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    pub fov_y_rad: f32,
    pub projection: ProjectionMode,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self {
            target: Vec3::new(0.0, 20.0, 0.0),
            yaw: 0.72,
            pitch: 0.52,
            distance: 230.0,
            fov_y_rad: 38.0_f32.to_radians(),
            projection: ProjectionMode::Perspective,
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

    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.yaw -= dx * 0.0075;
        self.pitch = (self.pitch + dy * 0.0075).clamp(-1.54, 1.54);
    }

    pub fn pan(&mut self, dx: f32, dy: f32, viewport_height: f32) {
        let view = self.view_matrix();
        let right = Vec3::new(view.x_axis.x, view.y_axis.x, view.z_axis.x).normalize();
        let up = Vec3::new(view.x_axis.y, view.y_axis.y, view.z_axis.y).normalize();
        let scale = (2.0 * self.ortho_half_height()) / viewport_height.max(1.0);
        self.target -= right * (dx * scale);
        self.target += up * (dy * scale);
    }

    pub fn zoom(&mut self, scroll_delta: f32) {
        let factor = (-scroll_delta * 0.0052).exp();
        self.distance = (self.distance * factor).clamp(5.0, 5000.0);
    }

    pub fn zoom_by_factor(&mut self, factor: f32) {
        if factor.is_finite() && factor > 0.05 {
            self.distance = (self.distance / factor).clamp(5.0, 5000.0);
        }
    }

    /// Sets the camera orbit pivot directly to a 3D point (e.g. selected face/edge/plane centroid).
    pub fn focus_point(&mut self, point: Vec3) {
        if point.is_finite() {
            self.target = point;
        }
    }

    /// Sets camera orientation to look from direction `dir` (pointing from target toward eye).
    pub fn look_from_direction(&mut self, dir: Vec3) {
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

    pub fn fit_bbox(&mut self, min: [f64; 3], max: [f64; 3]) {
        let lo = Vec3::new(min[0] as f32, min[1] as f32, min[2] as f32);
        let hi = Vec3::new(max[0] as f32, max[1] as f32, max[2] as f32);
        let diag = (hi - lo).length();
        if diag > 1e-3 {
            self.target = (lo + hi) * 0.5;
            self.distance = (diag * 1.45).clamp(20.0, 4000.0);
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
            assert!(ndc.x.abs() < 1e-4 && ndc.y.abs() < 1e-4, "target must map to center in {mode:?}");
            assert!(ndc.z > 0.0 && ndc.z < 1.0, "target depth must be in (0, 1) in {mode:?}, got {}", ndc.z);

            let (ro, rd) = cam.screen_ray(0.5, 0.5, aspect);
            // Center ray must pass right through target
            let to_target = cam.target - ro;
            let perp = to_target - rd * to_target.dot(rd);
            assert!(perp.length() < 1e-3, "center ray missed target in {mode:?}: {}", perp.length());
        }

        // In orthographic mode, off-center rays MUST be strictly parallel and span 2*hw
        cam.projection = ProjectionMode::Orthographic;
        let (o1, d1) = cam.screen_ray(0.2, 0.5, aspect);
        let (o2, d2) = cam.screen_ray(0.8, 0.5, aspect);
        assert!((d1.dot(d2) - 1.0).abs() < 1e-5, "ortho rays must be parallel");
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
}
