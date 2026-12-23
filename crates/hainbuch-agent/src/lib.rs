#![recursion_limit = "256"]
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]
//! AI-Agent & Automation layer for Hainbuch CAD.
//!
//! Exposes:
//! - `render`: Zero-GPU pure-Rust 3D CAD software renderer + compressed PNG/Base64 encoder (Iso, Quad, Section, SSAA, Face ID badges).
//! - `session`: Stateful transactional CAD session implementing 36 typed agent tools with
//!   topological query, sketch editing, 3D measurement & metrology (inertia/ISO 1940-1 balancing,
//!   mesh quality, B-Rep GD&T runout, ISO 2768, 1D tolerance stack-up), 360° elastic tolerance
//!   sensitivity scanning, multi-body CalculiX `.inp` export & live `ccx` solving (`cad_tolerance_scan`),
//!   KSS/windage CFD analysis & OpenFOAM case generation (`cad_openfoam_cfd`), closed-loop parametric
//!   part optimization (`cad_optimize_part`), DFM audit, deterministic engineering planning & independent
//!   verification (`cad_plan_engineering_design`, `cad_verify_engineering`), ISO 286 fits, model diffing,
//!   assembly solver, CAM G-code, drawing annotations, dry-run preview, auto-rollback on error,
//!   Static/Thermal/Buckling/Modal FEM, Drawing, and STEP/IGES/STL/BREP/OBJ/glTF export.
//! - `mcp`: Model Context Protocol (MCP `2024-11-05`) JSON-RPC 2.0 server over `stdio`
//!   returning structured JSON + inline `image/png` visual feedback.

pub mod mcp;
pub mod render;
pub mod session;

pub use mcp::{McpServer, MCP_PROTOCOL_VERSION, MCP_SUPPORTED_PROTOCOL_VERSIONS};
pub use render::{
    encode_base64, encode_png_rgb, render_part_png, render_part_png_detailed,
    render_part_png_with_options, RenderOptions, RenderResult, RenderViewPreset,
};
pub use session::{AgentSession, ToolResult};
