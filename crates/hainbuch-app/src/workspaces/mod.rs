pub mod assembly;
pub mod cam;
pub mod drawing;
pub mod fem;
pub mod parameters;
pub mod sketch_2d;

use crate::commands::SketchEditorState;
use assembly::AssemblyWorkspaceState;
use cam::CamWorkspaceState;
use drawing::DrawingWorkspaceState;
use fem::FemWorkspaceState;
use parameters::ParametersWorkspaceState;

#[derive(Default)]
pub struct EngineeringWorkspaces {
    pub sketch: SketchEditorState,
    pub parameters: ParametersWorkspaceState,
    pub assembly: AssemblyWorkspaceState,
    pub drawing: DrawingWorkspaceState,
    pub fem: FemWorkspaceState,
    pub cam: CamWorkspaceState,
}
