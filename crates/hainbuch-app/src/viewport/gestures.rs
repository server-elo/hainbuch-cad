//! Hainbuch CAD Mouse Gestures (4-Way / 8-Way Radial Wheel):
//! Right-click-and-drag radial quick-command wheel for instant view orientation,
//! Zoom-to-Fit, Section View, and Smart Sketch triggers.

use crate::ui::theme::{CAD_BLUE, CAD_MUTED, CAD_NAVY, HAINBUCH_RED};
use egui::{Align2, Color32, FontId, Id, LayerId, Order, Pos2, Shape, Stroke, Vec2};
use std::f32::consts::TAU;

/// Default minimum drag radius (in px) before activating a gesture sector.
pub const DEFAULT_GESTURE_THRESHOLD_PX: f32 = 18.0;
/// Default inner deadzone radius (in px) inside which releasing cancels the gesture.
pub const DEFAULT_GESTURE_CANCEL_RADIUS_PX: f32 = 14.0;

/// Number of directional wedges shown on the radial gesture wheel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GestureWheelMode {
    #[allow(dead_code)]
    FourWay,
    EightWay,
}

impl GestureWheelMode {
    pub fn sector_count(self) -> usize {
        match self {
            GestureWheelMode::FourWay => 4,
            GestureWheelMode::EightWay => 8,
        }
    }
}

/// Commands triggerable via the Hainbuch CAD Mouse Gesture Wheel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GestureCommand {
    ViewTop,
    ViewFront,
    ViewRight,
    ViewLeft,
    ViewIso,
    ZoomToFit,
    ToggleSection,
    SmartSketch,
}

/// Live interaction state for the radial Mouse Gesture Wheel.
#[derive(Debug, Clone)]
pub struct MouseGestureState {
    pub active: bool,
    pub origin: Pos2,
    pub current: Pos2,
    pub mode: GestureWheelMode,
    pub active_sector: Option<usize>,
    pub threshold_px: f32,
    pub cancel_radius_px: f32,
}

impl Default for MouseGestureState {
    fn default() -> Self {
        Self {
            active: false,
            origin: Pos2::ZERO,
            current: Pos2::ZERO,
            mode: GestureWheelMode::EightWay,
            active_sector: None,
            threshold_px: DEFAULT_GESTURE_THRESHOLD_PX,
            cancel_radius_px: DEFAULT_GESTURE_CANCEL_RADIUS_PX,
        }
    }
}

impl MouseGestureState {
    /// Starts a new gesture drag anchored at `origin`.
    pub fn begin(&mut self, origin: Pos2) {
        self.active = true;
        self.origin = origin;
        self.current = origin;
        self.active_sector = None;
    }

    /// Updates the pointer position during an active gesture drag, applying activation
    /// threshold (`threshold_px`) and center deadzone hysteresis (`cancel_radius_px`).
    pub fn update(&mut self, pos: Pos2) {
        if !self.active {
            return;
        }
        self.current = pos;
        let dx = pos.x - self.origin.x;
        let dy = pos.y - self.origin.y;
        let dist = dx.hypot(dy);
        if !dist.is_finite() {
            self.active_sector = None;
            return;
        }

        if self.active_sector.is_none() {
            if dist < self.threshold_px.max(self.cancel_radius_px) {
                return;
            }
        } else if dist < self.cancel_radius_px {
            self.active_sector = None;
            return;
        }

        self.active_sector = Self::sector_index_from_vector(dx, dy, self.mode);
    }

    /// Resolves the currently highlighted sector into its `GestureCommand` and resets state.
    pub fn resolve_and_reset(&mut self) -> Option<GestureCommand> {
        let cmd = if self.active {
            self.active_sector
                .map(|s| Self::command_for_sector(s, self.mode))
        } else {
            None
        };
        self.active = false;
        self.active_sector = None;
        cmd
    }

    /// Cancels an in-progress gesture without emitting a command.
    pub fn cancel(&mut self) {
        self.active = false;
        self.active_sector = None;
    }

    /// Returns `true` when the wheel should be visually painted on screen (avoids flashing
    /// on brief clicks before the drag leaves the inner core).
    pub fn should_draw(&self) -> bool {
        if !self.active {
            return false;
        }
        let dist = (self.current - self.origin).length();
        dist.is_finite() && dist >= (self.cancel_radius_px * 0.6)
    }

    /// Maps a screen-space delta `(dx, dy)` (with `+X` right, `+Y` down) to a sector index
    /// starting at `0 = North/Top` and proceeding clockwise, or `None` inside the deadzone.
    #[cfg(test)]
    pub fn sector_for_delta(dx: f32, dy: f32, mode: GestureWheelMode) -> Option<usize> {
        let dist = dx.hypot(dy);
        if !dist.is_finite() || dist < DEFAULT_GESTURE_CANCEL_RADIUS_PX {
            return None;
        }
        Self::sector_index_from_vector(dx, dy, mode)
    }

    fn sector_index_from_vector(dx: f32, dy: f32, mode: GestureWheelMode) -> Option<usize> {
        if !dx.is_finite() || !dy.is_finite() || (dx * dx + dy * dy) < 1e-6 {
            return None;
        }
        let n = mode.sector_count();
        // Angle clockwise from screen-up (0, -1) in [0, TAU)
        let angle = dx.atan2(-dy).rem_euclid(TAU);
        let step = TAU / (n as f32);
        let shifted = (angle + step * 0.5).rem_euclid(TAU);
        Some(((shifted / step).floor() as usize) % n)
    }

    /// Maps a clockwise sector index (`0 = Top`) to its assigned `GestureCommand`.
    pub fn command_for_sector(sector: usize, mode: GestureWheelMode) -> GestureCommand {
        match mode {
            GestureWheelMode::FourWay => match sector % 4 {
                0 => GestureCommand::ViewTop,
                1 => GestureCommand::ViewRight,
                2 => GestureCommand::ViewFront,
                _ => GestureCommand::ViewLeft,
            },
            GestureWheelMode::EightWay => match sector % 8 {
                0 => GestureCommand::ViewTop,
                1 => GestureCommand::ViewIso,
                2 => GestureCommand::ViewRight,
                3 => GestureCommand::ZoomToFit,
                4 => GestureCommand::ViewFront,
                5 => GestureCommand::ToggleSection,
                6 => GestureCommand::ViewLeft,
                _ => GestureCommand::SmartSketch,
            },
        }
    }

    /// Returns the short German UI label for a `GestureCommand` (strictly ASCII + Latin-1).
    pub fn label_for_command(cmd: GestureCommand) -> &'static str {
        match cmd {
            GestureCommand::ViewTop => "Oben",
            GestureCommand::ViewFront => "Vorne",
            GestureCommand::ViewRight => "Rechts",
            GestureCommand::ViewLeft => "Links",
            GestureCommand::ViewIso => "ISO",
            GestureCommand::ZoomToFit => "Fit",
            GestureCommand::ToggleSection => "Schnitt",
            GestureCommand::SmartSketch => "Skizze",
        }
    }
}

/// Paints the sleek translucent Hainbuch CAD radial Mouse Gesture Wheel centered at `state.origin`.
pub fn draw_mouse_gesture_wheel(ui: &egui::Ui, state: &MouseGestureState) {
    if !state.should_draw() {
        return;
    }

    let painter = ui.ctx().layer_painter(LayerId::new(
        Order::Foreground,
        Id::unique("sw_mouse_gesture_wheel"),
    ));
    let center = state.origin;
    let n = state.mode.sector_count();
    let step = TAU / (n as f32);
    let outer_r = if n == 8 { 94.0_f32 } else { 82.0_f32 };
    let inner_r = state.cancel_radius_px.max(16.0);
    let label_r = (inner_r + outer_r) * 0.54;

    // Frosted outer backdrop disc
    painter.circle_filled(
        center,
        outer_r,
        Color32::from_rgba_unmultiplied(248, 250, 253, 226),
    );

    // Highlighted active wedge
    if let Some(active) = state.active_sector {
        let a0 = (active as f32) * step - step * 0.5;
        let a1 = a0 + step;
        let arc_steps = 14usize;
        let mut outer_pts = Vec::with_capacity(arc_steps + 1);
        let mut inner_pts = Vec::with_capacity(arc_steps + 1);
        for i in 0..=arc_steps {
            let t = i as f32 / arc_steps as f32;
            let ang = a0 + (a1 - a0) * t;
            let dir = Vec2::new(ang.sin(), -ang.cos());
            outer_pts.push(center + dir * outer_r);
            inner_pts.push(center + dir * inner_r);
        }

        // Render wedge as triangle strip fan quads so concave inner arc stays exact
        let wedge_fill = Color32::from_rgba_unmultiplied(209, 18, 26, 46);
        for i in 0..arc_steps {
            painter.add(Shape::convex_polygon(
                vec![
                    inner_pts[i],
                    outer_pts[i],
                    outer_pts[i + 1],
                    inner_pts[i + 1],
                ],
                wedge_fill,
                Stroke::NONE,
            ));
        }
        // Crisp HAINBUCH-Red accent arc along the outer edge of the active sector
        painter.add(Shape::line(outer_pts, Stroke::new(2.6_f32, HAINBUCH_RED)));
    }

    // Outer ring border
    painter.circle_stroke(
        center,
        outer_r,
        Stroke::new(1.4_f32, Color32::from_rgb(174, 186, 204)),
    );

    // Sector divider spokes
    let spoke_stroke = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(166, 178, 196, 190));
    for i in 0..n {
        let boundary_ang = (i as f32) * step - step * 0.5;
        let dir = Vec2::new(boundary_ang.sin(), -boundary_ang.cos());
        painter.line_segment(
            [center + dir * inner_r, center + dir * outer_r],
            spoke_stroke,
        );
    }

    // Pointer guide line from center toward cursor
    let delta = state.current - center;
    let delta_len = delta.length();
    if delta_len > 1.0 {
        let clamped_end = center + (delta / delta_len) * delta_len.min(outer_r - 4.0);
        let guide_col = if state.active_sector.is_some() {
            HAINBUCH_RED
        } else {
            CAD_BLUE
        };
        painter.line_segment([center, clamped_end], Stroke::new(1.8_f32, guide_col));
        painter.circle_filled(clamped_end, 3.6, guide_col);
    }

    // Center deadzone circle
    painter.circle_filled(
        center,
        inner_r,
        Color32::from_rgba_unmultiplied(255, 255, 255, 240),
    );
    painter.circle_stroke(
        center,
        inner_r,
        Stroke::new(
            1.2_f32,
            if state.active_sector.is_some() {
                HAINBUCH_RED
            } else {
                CAD_BLUE
            },
        ),
    );
    let center_lbl = if state.active_sector.is_some() {
        "OK"
    } else {
        "ESC"
    };
    painter.text(
        center,
        Align2::CENTER_CENTER,
        center_lbl,
        FontId::proportional(9.5),
        if state.active_sector.is_some() {
            HAINBUCH_RED
        } else {
            CAD_MUTED
        },
    );

    // Crisp sector labels
    for i in 0..n {
        let ang = (i as f32) * step;
        let dir = Vec2::new(ang.sin(), -ang.cos());
        let pos = center + dir * label_r;
        let cmd = MouseGestureState::command_for_sector(i, state.mode);
        let lbl = MouseGestureState::label_for_command(cmd);
        let is_active = state.active_sector == Some(i);
        let font_size = if is_active { 11.5 } else { 10.5 };
        let col = if is_active { HAINBUCH_RED } else { CAD_NAVY };
        painter.text(
            pos,
            Align2::CENTER_CENTER,
            lbl,
            FontId::proportional(font_size),
            col,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn is_ascii_or_latin1(s: &str) -> bool {
        s.chars().all(|c| (c as u32) <= 0xFF)
    }

    #[test]
    fn four_way_sectors_map_to_expected_directions_and_commands() {
        let cases = [
            (0.0, -40.0, 0, GestureCommand::ViewTop),
            (40.0, 0.0, 1, GestureCommand::ViewRight),
            (0.0, 40.0, 2, GestureCommand::ViewFront),
            (-40.0, 0.0, 3, GestureCommand::ViewLeft),
        ];
        for (dx, dy, expected_sector, expected_cmd) in cases {
            let s = MouseGestureState::sector_for_delta(dx, dy, GestureWheelMode::FourWay)
                .expect("outside deadzone must pick a sector");
            assert_eq!(s, expected_sector, "delta ({dx}, {dy})");
            assert_eq!(
                MouseGestureState::command_for_sector(s, GestureWheelMode::FourWay),
                expected_cmd
            );
        }
    }

    #[test]
    fn eight_way_sectors_cover_all_8_commands_cleanly() {
        let r = 45.0_f32;
        let d = r * std::f32::consts::FRAC_1_SQRT_2;
        let cases = [
            (0.0, -r, 0, GestureCommand::ViewTop),
            (d, -d, 1, GestureCommand::ViewIso),
            (r, 0.0, 2, GestureCommand::ViewRight),
            (d, d, 3, GestureCommand::ZoomToFit),
            (0.0, r, 4, GestureCommand::ViewFront),
            (-d, d, 5, GestureCommand::ToggleSection),
            (-r, 0.0, 6, GestureCommand::ViewLeft),
            (-d, -d, 7, GestureCommand::SmartSketch),
        ];
        for (dx, dy, expected_sector, expected_cmd) in cases {
            let s = MouseGestureState::sector_for_delta(dx, dy, GestureWheelMode::EightWay)
                .expect("outside deadzone must pick a sector");
            assert_eq!(s, expected_sector, "delta ({dx}, {dy})");
            let cmd = MouseGestureState::command_for_sector(s, GestureWheelMode::EightWay);
            assert_eq!(cmd, expected_cmd);
            let lbl = MouseGestureState::label_for_command(cmd);
            assert!(!lbl.is_empty() && is_ascii_or_latin1(lbl));
        }
    }

    #[test]
    fn deadzone_and_activation_threshold_behave_accurately() {
        // Inside deadzone returns None
        assert_eq!(
            MouseGestureState::sector_for_delta(0.0, 0.0, GestureWheelMode::EightWay),
            None
        );
        assert_eq!(
            MouseGestureState::sector_for_delta(8.0, -8.0, GestureWheelMode::FourWay),
            None
        );
        assert_eq!(
            MouseGestureState::sector_for_delta(f32::NAN, 30.0, GestureWheelMode::EightWay),
            None
        );

        let mut st = MouseGestureState::default();
        assert_eq!(st.threshold_px, 18.0);
        assert_eq!(st.cancel_radius_px, 14.0);

        let origin = Pos2::new(200.0, 200.0);
        st.begin(origin);
        assert!(st.active);
        assert!(st.active_sector.is_none());

        // Move 15 px (above cancel_radius 14 px, but below activation threshold 18 px) -> still None
        st.update(Pos2::new(215.0, 200.0));
        assert_eq!(st.active_sector, None);

        // Move 25 px East -> activates sector 2 (ViewRight in EightWay)
        st.update(Pos2::new(225.0, 200.0));
        assert_eq!(st.active_sector, Some(2));

        // Pull back to 15 px (between cancel_radius 14 and threshold 18) -> stays active due to hysteresis
        st.update(Pos2::new(215.0, 200.0));
        assert_eq!(st.active_sector, Some(2));

        // Pull back inside cancel_radius (10 px) -> cancels sector
        st.update(Pos2::new(210.0, 200.0));
        assert_eq!(st.active_sector, None);
        assert_eq!(st.resolve_and_reset(), None);
        assert!(!st.active);

        // Full gesture resolve
        st.begin(origin);
        st.update(Pos2::new(200.0, 160.0)); // North -> ViewTop
        assert_eq!(st.resolve_and_reset(), Some(GestureCommand::ViewTop));
        assert!(!st.active);

        // Explicit cancel
        st.begin(origin);
        st.update(Pos2::new(240.0, 240.0));
        assert!(st.active_sector.is_some());
        st.cancel();
        assert!(!st.active);
        assert_eq!(st.active_sector, None);
    }
}
