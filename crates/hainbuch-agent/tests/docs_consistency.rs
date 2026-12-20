//! Automated Release Metadata, MCP Tool Count & Documentation Consistency CI Guard.
//!
//! Guarantees a single source of truth (`Cargo.toml` + `mcp::tool_definitions()`) across
//! `README.md`, `AGENTS.md`, `docs/AI_AGENT_GUIDE.md`, `CHANGELOG.md`, `installer/hainbuch-cad.nsi`,
//! and `crates/hainbuch-agent/src/lib.rs`, preventing version and tool-catalog drift forever.

use hainbuch_agent::mcp::tool_definitions;
use std::path::PathBuf;

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("workspace root")
        .to_path_buf()
}

fn read_repo_file(rel: &str) -> String {
    let p = repo_root().join(rel);
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("Failed to read {}: {e}", p.display()))
}

#[test]
fn version_metadata_is_synchronized_across_cargo_installer_changelog_and_docs() {
    let ver = env!("CARGO_PKG_VERSION");
    let vtag = format!("v{ver}");

    let cargo_toml = read_repo_file("Cargo.toml");
    assert!(
        cargo_toml.contains(&format!("version = \"{ver}\"")),
        "Cargo.toml workspace version mismatch (expected {ver})"
    );

    let nsi = read_repo_file("installer/hainbuch-cad.nsi");
    assert!(
        nsi.contains(&format!("!define PRODUCT_VERSION \"{ver}\"")),
        "installer/hainbuch-cad.nsi PRODUCT_VERSION must match Cargo.toml ({ver})"
    );

    let changelog = read_repo_file("CHANGELOG.md");
    assert!(
        changelog.contains(&format!("## [{vtag}]")),
        "CHANGELOG.md missing heading '## [{vtag}]'"
    );

    let readme = read_repo_file("README.md");
    assert!(
        readme.contains(&vtag),
        "README.md does not mention current release {vtag}"
    );

    let agents = read_repo_file("AGENTS.md");
    assert!(
        agents.contains(&vtag),
        "AGENTS.md does not mention current release {vtag}"
    );

    let ai_guide = read_repo_file("docs/AI_AGENT_GUIDE.md");
    assert!(
        ai_guide.contains(&vtag),
        "docs/AI_AGENT_GUIDE.md does not mention current release {vtag}"
    );
}

#[test]
fn mcp_tool_catalog_count_and_names_match_all_agent_documentation() {
    let defs = tool_definitions();
    let arr = defs.as_array().expect("tool_definitions array");
    let count = arr.len();
    assert!(count >= 36, "Expected >= 36 MCP tools, found {count}");

    let readme = read_repo_file("README.md");
    let agents = read_repo_file("AGENTS.md");
    let ai_guide = read_repo_file("docs/AI_AGENT_GUIDE.md");
    let agent_lib = read_repo_file("crates/hainbuch-agent/src/lib.rs");
    let mcp_src = read_repo_file("crates/hainbuch-agent/src/mcp.rs");
    let session_src = read_repo_file("crates/hainbuch-agent/src/session.rs");

    assert!(
        readme.contains(&format!("{count} MCP tools"))
            || readme.contains(&format!("{count} typed CAD tools")),
        "README.md must advertise exact live MCP tool count ({count})"
    );
    assert!(
        agents.contains(&format!("{count} CAD tools"))
            && agents.contains(&format!("{count} Tools")),
        "AGENTS.md must advertise exact live MCP tool count ({count})"
    );
    assert!(
        ai_guide.contains(&format!("Alle {count} MCP-Werkzeuge"))
            && ai_guide.contains(&format!("{count} typisierten CAD-Werkzeugen")),
        "docs/AI_AGENT_GUIDE.md must advertise exact live MCP tool count ({count})"
    );
    assert!(
        agent_lib.contains(&format!("{count} typed agent tools")),
        "crates/hainbuch-agent/src/lib.rs doc comment must advertise exact live MCP tool count ({count})"
    );
    assert!(
        mcp_src.contains(&format!("all {count} Hainbuch CAD MCP tools"))
            && mcp_src.contains(&format!("exposes {count} full-lifecycle")),
        "crates/hainbuch-agent/src/mcp.rs doc comments must advertise exact live MCP tool count ({count})"
    );
    assert!(
        session_src.contains(&format!("providing {count} typed, schema-driven tools")),
        "crates/hainbuch-agent/src/session.rs doc comment must advertise exact live MCP tool count ({count})"
    );

    // Every single live MCP tool must be documented in BOTH AGENTS.md and docs/AI_AGENT_GUIDE.md
    for tool in arr {
        let name = tool["name"].as_str().expect("tool name");
        assert!(
            agents.contains(name),
            "Live MCP tool '{name}' is missing from AGENTS.md"
        );
        assert!(
            ai_guide.contains(name),
            "Live MCP tool '{name}' is missing from docs/AI_AGENT_GUIDE.md"
        );
    }

    // Pure Hainbuch CAD branding guard across primary docs
    for (fname, content) in [
        ("README.md", &readme),
        ("AGENTS.md", &agents),
        ("docs/AI_AGENT_GUIDE.md", &ai_guide),
    ] {
        let upper = content.to_ascii_uppercase();
        assert!(
            !upper.contains("SOLIDWORKS"),
            "Third-party trademark found in {fname}"
        );
        assert!(
            !upper.contains("SKETCHXPERT"),
            "Third-party trademark found in {fname}"
        );
    }
}
