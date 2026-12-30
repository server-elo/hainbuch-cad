pub mod command_palette;
pub mod command_registry;
pub mod dialogs;
pub mod feature_manager;
pub mod i18n;
pub mod icons;
pub mod manager_tabs;
pub mod property_manager;
pub mod ribbon;
pub mod status_bar;
pub mod task_pane;
pub mod theme;

#[allow(unused_imports)]
pub use crate::startup::{
    display_version_about_subtitle, display_version_about_title, display_version_badge,
    display_version_badge_compact, APP_CANDIDATE_VERSION as UI_CANDIDATE_VERSION,
    APP_CARGO_VERSION as UI_CARGO_VERSION, APP_CYCLE_TAG as UI_CYCLE_TAG,
};
#[allow(unused_imports)]
pub use dialogs::{
    draw_async_file_load_overlay, draw_async_file_load_overlay_with_progress,
    draw_fallback_file_path_modal, draw_second_instance_warning_modal, draw_unsaved_changes_modal,
    resolve_examples_dir, resolve_examples_dir_from, FallbackExportFormat,
    FallbackFileDialogChoice, FallbackFileDialogMode, FallbackFileDialogState,
    SecondInstanceChoice, UnsavedChangesChoice, UnsavedPromptChoice, UnsavedPromptReason,
};
#[allow(unused_imports)]
pub use i18n::localize_error_message_de;
pub use i18n::{tr, UiLanguage, UnitSystem};
#[allow(unused_imports)]
pub use status_bar::{draw_status_bar_with_level, StatusToastLevel};
pub use theme::ThemeMode;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RibbonTab {
    Features,
    Sketch,
    SheetMetal,
    Evaluate,
    View,
    Assembly,
    Drawing,
    Engineering,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CenterMode {
    Viewport3D,
    Sketch2D,
    Parameters,
    Assembly,
    Drawing,
    Fem,
    Metrology,
    CalculixLab,
    OpenFoamLab,
    Optimize,
    Cam,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ViewportTool {
    Select,
    Measure,
}

/// Tabs in the unified Hainbuch CAD left Manager panel.
#[allow(clippy::enum_variant_names)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeftManagerTab {
    FeatureManager,
    PropertyManager,
    ConfigurationManager,
    DimXpertManager,
}

/// Tabs in the collapsible Hainbuch CAD right-edge Task Pane.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TaskPaneTab {
    DesignLibrary,
    Toolbox,
    FileExplorer,
    Appearances,
    VersionsPdm,
}

/// Visibility state for collapsible Hainbuch CAD left/right side panels,
/// unified 4-tab Manager, Task Pane, radial Mouse Gestures, units, and language.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PanelVisibility {
    pub show_feature_manager: bool,
    pub show_property_manager: bool,
    pub active_left_tab: LeftManagerTab,
    pub unified_left_tabs: bool,
    pub show_task_pane: bool,
    pub active_task_tab: TaskPaneTab,
    pub mouse_gestures_enabled: bool,
    pub show_3d_pmi: bool,
    pub unit_system: UnitSystem,
    pub ui_lang: UiLanguage,
    pub theme_mode: ThemeMode,
}

impl Default for PanelVisibility {
    fn default() -> Self {
        Self {
            show_feature_manager: true,
            show_property_manager: true,
            active_left_tab: LeftManagerTab::FeatureManager,
            unified_left_tabs: true,
            show_task_pane: false,
            active_task_tab: TaskPaneTab::DesignLibrary,
            mouse_gestures_enabled: true,
            show_3d_pmi: true,
            unit_system: UnitSystem::Mm,
            ui_lang: UiLanguage::De,
            theme_mode: ThemeMode::Light,
        }
    }
}

impl PanelVisibility {
    pub fn toggle_feature_manager(&mut self) {
        self.show_feature_manager = !self.show_feature_manager;
    }

    pub fn toggle_property_manager(&mut self) {
        self.show_property_manager = !self.show_property_manager;
    }

    pub fn show_all(&mut self) {
        self.show_feature_manager = true;
        self.show_property_manager = true;
    }

    /// Activates the given left Manager tab and ensures the left Manager panel is open.
    pub fn select_left_tab(&mut self, tab: LeftManagerTab) {
        self.active_left_tab = tab;
        self.show_feature_manager = true;
    }

    /// Opens the Task Pane to `tab`, or collapses it if `tab` is already active and open.
    pub fn toggle_task_pane(&mut self, tab: TaskPaneTab) {
        if self.show_task_pane && self.active_task_tab == tab {
            self.show_task_pane = false;
        } else {
            self.active_task_tab = tab;
            self.show_task_pane = true;
        }
    }

    /// Switches between unified Hainbuch CAD 4-tab left Manager and classic split left/right panels.
    pub fn toggle_unified_left_tabs(&mut self) {
        self.unified_left_tabs = !self.unified_left_tabs;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn panel_visibility_defaults_open_and_toggles_cleanly() {
        let mut vis = PanelVisibility::default();
        assert!(vis.show_feature_manager);
        assert!(vis.show_property_manager);
        assert_eq!(vis.active_left_tab, LeftManagerTab::FeatureManager);
        assert!(vis.unified_left_tabs);
        assert!(!vis.show_task_pane);
        assert_eq!(vis.active_task_tab, TaskPaneTab::DesignLibrary);
        assert!(vis.mouse_gestures_enabled);

        vis.toggle_feature_manager();
        assert!(!vis.show_feature_manager);
        assert!(vis.show_property_manager);

        vis.toggle_property_manager();
        assert!(!vis.show_feature_manager);
        assert!(!vis.show_property_manager);

        vis.show_all();
        assert!(vis.show_feature_manager);
        assert!(vis.show_property_manager);
    }

    #[test]
    fn left_manager_tab_switching_opens_panel_and_tracks_active_tab() {
        let mut vis = PanelVisibility {
            show_feature_manager: false,
            ..Default::default()
        };

        vis.select_left_tab(LeftManagerTab::PropertyManager);
        assert!(vis.show_feature_manager);
        assert_eq!(vis.active_left_tab, LeftManagerTab::PropertyManager);

        vis.select_left_tab(LeftManagerTab::ConfigurationManager);
        assert_eq!(vis.active_left_tab, LeftManagerTab::ConfigurationManager);

        vis.select_left_tab(LeftManagerTab::DimXpertManager);
        assert_eq!(vis.active_left_tab, LeftManagerTab::DimXpertManager);
    }

    #[test]
    fn task_pane_toggle_same_tab_closes_and_other_tab_switches() {
        let mut vis = PanelVisibility::default();
        assert!(!vis.show_task_pane);

        // First click opens DesignLibrary
        vis.toggle_task_pane(TaskPaneTab::DesignLibrary);
        assert!(vis.show_task_pane);
        assert_eq!(vis.active_task_tab, TaskPaneTab::DesignLibrary);

        // Clicking another tab keeps it open and switches tab
        vis.toggle_task_pane(TaskPaneTab::Appearances);
        assert!(vis.show_task_pane);
        assert_eq!(vis.active_task_tab, TaskPaneTab::Appearances);

        // Clicking the active tab again collapses the Task Pane
        vis.toggle_task_pane(TaskPaneTab::Appearances);
        assert!(!vis.show_task_pane);
        assert_eq!(vis.active_task_tab, TaskPaneTab::Appearances);

        // Clicking FileExplorer re-opens directly on FileExplorer
        vis.toggle_task_pane(TaskPaneTab::FileExplorer);
        assert!(vis.show_task_pane);
        assert_eq!(vis.active_task_tab, TaskPaneTab::FileExplorer);
    }

    #[test]
    fn unified_left_tabs_toggle_flips_mode() {
        let mut vis = PanelVisibility::default();
        assert!(vis.unified_left_tabs);
        vis.toggle_unified_left_tabs();
        assert!(!vis.unified_left_tabs);
        vis.toggle_unified_left_tabs();
        assert!(vis.unified_left_tabs);
    }
}
