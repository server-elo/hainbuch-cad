pub mod assembly;
#[cfg(test)]
mod assembly_bvh_lab;
pub mod calculix_lab;
pub mod cam;
pub mod drawing;
pub mod fem;
pub mod metrology;
pub mod openfoam_lab;
pub mod optimize;
pub mod parameters;
pub mod sketch_2d;

use crate::commands::SketchEditorState;
use crate::ui::theme::{CAD_BLUE, CAD_MUTED, CAD_NAVY, HAINBUCH_RED, SW_BORDER, SW_SURFACE_WHITE};
use crate::ui::CenterMode;
use assembly::AssemblyWorkspaceState;
use calculix_lab::CalculixLabState;
use cam::CamWorkspaceState;
use drawing::DrawingWorkspaceState;
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke};
use fem::FemWorkspaceState;
use metrology::MetrologyLabState;
use openfoam_lab::OpenFoamLabState;
use optimize::OptimizeLabState;
use parameters::ParametersWorkspaceState;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

static LAB_TEMP_COUNTER: AtomicU64 = AtomicU64::new(1);

/// Exclusive `0o700` temporary working directory for live Desktop Lab solvers (`CalculiX` / `OpenFOAM`),
/// automatically removed when dropped (on next solve, document switch, or app exit).
#[derive(Debug)]
pub struct LabTempDir {
    path: PathBuf,
}

impl LabTempDir {
    pub fn new(prefix: &str) -> std::io::Result<Self> {
        let base = std::env::temp_dir();
        let pid = std::process::id();
        for _ in 0..64 {
            let seq = LAB_TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
            let nanos = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.subsec_nanos())
                .unwrap_or(0);
            let candidate = base.join(format!("hainbuch_{prefix}_{pid}_{seq}_{nanos:09}"));
            #[cfg(unix)]
            {
                use std::os::unix::fs::DirBuilderExt;
                let mut builder = std::fs::DirBuilder::new();
                builder.mode(0o700);
                match builder.create(&candidate) {
                    Ok(()) => return Ok(Self { path: candidate }),
                    Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                    Err(e) => return Err(e),
                }
            }
            #[cfg(not(unix))]
            {
                match std::fs::create_dir(&candidate) {
                    Ok(()) => return Ok(Self { path: candidate }),
                    Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                    Err(e) => return Err(e),
                }
            }
        }
        Err(std::io::Error::new(
            std::io::ErrorKind::AlreadyExists,
            "Konnte kein eindeutiges privates Temp-Verzeichnis anlegen",
        ))
    }

    pub fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for LabTempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

/// Sanitizes core-generated strings to Windows-safe ASCII + Latin-1 (`<= U+00FF`) so
/// egui default fonts never render missing-glyph boxes (`□`) for arrows, dashes, or math symbols.
pub fn sanitize_ui_text(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for ch in raw.chars() {
        match ch {
            '\u{2192}' => out.push_str("->"),
            '\u{2190}' => out.push_str("<-"),
            '\u{2014}' | '\u{2013}' | '\u{2212}' => out.push('-'),
            '\u{2264}' => out.push_str("<="),
            '\u{2265}' => out.push_str(">="),
            '\u{0394}' => out.push('d'),
            '\u{2026}' => out.push_str("..."),
            '\u{221D}' => out.push_str("~="),
            c if (c as u32) <= 0x00FF => out.push(c),
            _ => out.push('?'),
        }
    }
    out
}

#[derive(Default)]
pub struct EngineeringWorkspaces {
    pub sketch: SketchEditorState,
    pub parameters: ParametersWorkspaceState,
    pub assembly: AssemblyWorkspaceState,
    pub drawing: DrawingWorkspaceState,
    pub fem: FemWorkspaceState,
    pub metrology: MetrologyLabState,
    pub calculix_lab: CalculixLabState,
    pub openfoam_lab: OpenFoamLabState,
    pub optimize: OptimizeLabState,
    pub cam: CamWorkspaceState,
}

/// Cross-navigation action returned by the shared Engineering Studio Lab header bar.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StudioNavAction {
    None,
    BackTo3D,
    SwitchMode(CenterMode),
}

/// Renders a calm, uncluttered studio header card with a 1-click "Zurueck zum 3D-Modell" button
/// and an optional cross-link button to another studio lab.
pub fn draw_studio_header(
    ui: &mut egui::Ui,
    title: &str,
    subtitle: &str,
    cross_link: Option<(&str, CenterMode)>,
) -> StudioNavAction {
    let mut nav = StudioNavAction::None;
    Frame::NONE
        .fill(SW_SURFACE_WHITE)
        .stroke(Stroke::new(1.0_f32, SW_BORDER))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::symmetric(14, 10))
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.vertical(|ui| {
                    ui.label(RichText::new(title).size(16.0).strong().color(HAINBUCH_RED));
                    ui.label(RichText::new(subtitle).small().color(CAD_MUTED));
                });
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if let Some((lbl, target)) = cross_link {
                        let btn = egui::Button::new(RichText::new(lbl).strong().color(CAD_BLUE))
                            .fill(Color32::from_rgb(236, 243, 254))
                            .stroke(Stroke::new(1.0_f32, CAD_BLUE))
                            .corner_radius(CornerRadius::same(4));
                        if ui.add(btn).clicked() {
                            nav = StudioNavAction::SwitchMode(target);
                        }
                    }
                    let back_btn = egui::Button::new(
                        RichText::new("<- Zurueck zum 3D-Modell")
                            .strong()
                            .color(CAD_NAVY),
                    )
                    .fill(Color32::from_rgb(244, 246, 249))
                    .stroke(Stroke::new(1.0_f32, SW_BORDER))
                    .corner_radius(CornerRadius::same(4));
                    if ui.add(back_btn).clicked() {
                        nav = StudioNavAction::BackTo3D;
                    }
                });
            });
        });
    nav
}

/// Renders a clean, airy white card with consistent border, padding, and navy title.
pub fn studio_card(ui: &mut egui::Ui, title: &str, add_contents: impl FnOnce(&mut egui::Ui)) {
    Frame::NONE
        .fill(SW_SURFACE_WHITE)
        .stroke(Stroke::new(1.0_f32, SW_BORDER))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::same(12))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(RichText::new(title).size(13.5).strong().color(CAD_NAVY));
            ui.add_space(3.0);
            ui.separator();
            ui.add_space(4.0);
            add_contents(ui);
        });
}

/// Renders horizontal segmented pill tabs inside a studio lab so only ONE focused tool shows at a time.
pub fn draw_subtab_pill<T: Copy + PartialEq>(
    ui: &mut egui::Ui,
    current: &mut T,
    value: T,
    label: &str,
) -> bool {
    let active = *current == value;
    let text = if active {
        RichText::new(label).strong().color(HAINBUCH_RED)
    } else {
        RichText::new(label).color(CAD_NAVY)
    };
    let fill = if active {
        Color32::from_rgb(253, 238, 239)
    } else {
        SW_SURFACE_WHITE
    };
    let stroke = if active {
        Stroke::new(1.5_f32, HAINBUCH_RED)
    } else {
        Stroke::new(1.0_f32, SW_BORDER)
    };
    let resp = ui.add(
        egui::Button::new(text)
            .fill(fill)
            .stroke(stroke)
            .corner_radius(CornerRadius::same(14)),
    );
    if resp.clicked() {
        *current = value;
        true
    } else {
        false
    }
}
