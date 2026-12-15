use glam::{Mat4, Vec3, Vec4};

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
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self {
            target: Vec3::new(0.0, 20.0, 0.0),
            yaw: 0.72,
            pitch: 0.52,
            distance: 230.0,
            fov_y_rad: 38.0_f32.to_radians(),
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

    pub fn proj_matrix(&self, aspect: f32) -> Mat4 {
        let near = (self.distance * 0.002).max(0.1);
        let far = (self.distance * 40.0).max(5000.0);
        Mat4::perspective_rh(self.fov_y_rad, aspect.max(0.01), near, far)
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
        let scale = (2.0 * self.distance * (self.fov_y_rad * 0.5).tan()) / viewport_height.max(1.0);
        self.target -= right * (dx * scale);
        self.target += up * (dy * scale);
    }

    pub fn zoom(&mut self, scroll_delta: f32) {
        let factor = (-scroll_delta * 0.0018).exp();
        self.distance = (self.distance * factor).clamp(5.0, 5000.0);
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
