# Security Policy

## Supported Versions

Security fixes and stability updates are provided for the latest minor release series. Current factual version status:

- **Latest published GitHub Release (`GET /releases/latest`):** `v19.2.1` (`2026-12-24`)
- **Annotated Git tag & Cargo package version on `main`:** Tag `v19.4.0` on `main @ 1fc67a9`, Cargo package version `19.4.0` (no published GitHub Release)
- **Current development state (candidate branch):** Cycle 15 (`v19.21` candidate on isolated branch `fix/v19-21-workholding-evidence-integrity`, unreleased / not merged to `main`)

| Version / State | Status |
| --- | --- |
| `v19.2.1` (`2026-12-24`) | Latest published GitHub Release (`GET /releases/latest`) |
| `19.4.0` (annotated Git tag `v19.4.0` & Cargo package version on `main @ 1fc67a9`) | Current `main` Cargo baseline (no published GitHub Release) |
| Isolated pre-release development branches (e.g. `fix/v19-21-workholding-evidence-integrity`) | Development candidate only (unreleased, not merged to `main`) |
| `< v19.2.1` | Not supported |

## Reporting a Vulnerability

If you discover a security vulnerability in Hainbuch CAD (for example, a crash or memory corruption triggered by malformed STEP/IGES/STL/BREP/ZIP inputs, path traversal in `.hcproj` extraction, or an unauthorized access bug in `hainbuch-web` or `hainbuch-mcp`), please **do not** open a public GitHub issue with exploit details.

Instead, report it privately via one of the following channels:

1. **GitHub Security Advisories (preferred):** Open a private vulnerability report at <https://github.com/server-elo/hainbuch-cad/security/advisories/new>.
2. **Direct Contact:** If private advisories are unavailable, open a minimal tracking issue requesting a private security contact without disclosing reproduction details.

Please include:
- Affected Hainbuch CAD version and operating system
- Affected component (`hainbuch-kernel`, `hainbuch-core`, `hainbuch-app`, `hainbuch-web`, or `hainbuch-agent`)
- Minimal reproduction steps or sanitized test file
- Expected vs. actual behavior and impact assessment

We aim to acknowledge reports within **3 business days** and provide a remediation timeline or patch as soon as practical.

## Security Boundaries & Hardening

Hainbuch CAD processes complex binary/text CAD geometry and provides local automation interfaces. Users and integrators should be aware of the following trust boundaries:

- **External CAD Geometry Imports (`.STEP`, `.IGES`, `.STL`, `.BREP`):**
  - Geometry is parsed by the C++ OpenCASCADE Technology (OCCT) library through `crates/hainbuch-kernel`.
  - Treat untrusted third-party CAD files as potentially hazardous; run automated pipelines on untrusted files inside an OS sandbox or container.
- **Portable Project Archives (`.hcproj` ZIP containers):**
  - `.hcproj` files are ZIP packages with a SHA-256 `manifest.json`.
  - Archive paths are validated against directory traversal (`..` / absolute paths) and size limits during extraction. Do not blindly overwrite sensitive filesystem paths when scripting batch imports.
- **AI-Agent MCP Server (`hainbuch-mcp`) & CLI (`hainbuch-cli`):**
  - `hainbuch-mcp` communicates over local `stdio` (JSON-RPC 2.0) and performs file I/O (`cad_open`, `cad_save`, `cad_export`, `cad_render_views`) with the permissions of the launching OS user.
  - Only connect `hainbuch-mcp` to trusted local AI clients, and review file paths before approving tool invocations.
- **Local Web CAD Server (`hainbuch-web`):**
  - `hainbuch-web` is designed strictly for **localhost / trusted LAN** interactive use (not exposed directly to the public internet without an authenticating reverse proxy).
  - Enforces bounded concurrency, request body size limits (4 MiB), header count limits, line length limits, and socket read/write timeouts.
  - Serves all frontend assets (including vendored Three.js) locally with zero external CDN requests.
