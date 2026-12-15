//! AI-Agent & Automation layer for Hainbuch CAD.
//!
//! Exposes:
//! - `render`: Zero-GPU pure-Rust 3D CAD software renderer + PNG/Base64 encoder (Iso, Quad, Section views).
//! - `session`: Stateful transactional CAD session implementing 15 typed agent tools with
//!   topological query, dry-run preview, auto-rollback on error, FEM, Drawing, and STEP/STL/IGES export.
//! - `mcp`: Model Context Protocol (MCP `2024-11-05`) JSON-RPC 2.0 server over `stdio`
//!   returning structured JSON + inline `image/png` visual feedback.

pub mod mcp;
pub mod render;
pub mod session;

pub use mcp::{McpServer, MCP_PROTOCOL_VERSION};
pub use render::{encode_base64, encode_png_rgb, render_part_png, RenderViewPreset};
pub use session::{AgentSession, ToolResult};
