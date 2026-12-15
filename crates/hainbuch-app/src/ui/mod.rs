pub mod dialogs;
pub mod feature_manager;
pub mod property_manager;
pub mod ribbon;
pub mod status_bar;
pub mod theme;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RibbonTab {
    Features,
    Sketch,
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
    Cam,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ViewportTool {
    Select,
    Measure,
}

/// Visibility state for collapsible SOLIDWORKS left/right side panels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PanelVisibility {
    pub show_feature_manager: bool,
    pub show_property_manager: bool,
}

impl Default for PanelVisibility {
    fn default() -> Self {
        Self {
            show_feature_manager: true,
            show_property_manager: true,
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
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn panel_visibility_defaults_open_and_toggles_cleanly() {
        let mut vis = PanelVisibility::default();
        assert!(vis.show_feature_manager);
        assert!(vis.show_property_manager);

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
}
