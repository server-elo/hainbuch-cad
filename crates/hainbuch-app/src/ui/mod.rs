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
    Parameters,
    Assembly,
    Drawing,
    Fem,
    Cam,
    Evaluate,
    File,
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
