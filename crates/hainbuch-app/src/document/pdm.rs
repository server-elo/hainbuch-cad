//! Built-in Local Git-PDM Revision Engine for Hainbuch CAD Desktop:
//! Enables 1-click saving of named CAD revisions (Git commit + optional tag), browsing file
//! commit history inside the Task Pane, and 1-click extraction of any past commit to drive
//! the live 3D Geometric Revision Diff Viewport (`diff_overlay.rs`).

use std::path::{Path, PathBuf};
use std::process::Command;

/// One historical Git-PDM revision entry for the active CAD document.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PdmRevision {
    pub short_hash: String,
    pub full_hash: String,
    pub date: String,
    pub subject: String,
    pub tag: Option<String>,
}

/// Snapshot of Git-PDM state for the active file's directory.
#[derive(Debug, Clone, Default)]
pub struct PdmRepoStatus {
    pub is_git_repo: bool,
    pub branch: String,
    pub revisions: Vec<PdmRevision>,
    pub last_error: Option<String>,
}

fn run_git(cwd: &Path, args: &[&str]) -> Result<String, String> {
    let out = Command::new("git")
        .current_dir(cwd)
        .args(args)
        .output()
        .map_err(|e| format!("git konnte nicht ausgefuehrt werden: {e}"))?;
    if out.status.success() {
        Ok(String::from_utf8_lossy(&out.stdout).to_string())
    } else {
        let stderr = String::from_utf8_lossy(&out.stderr).trim().to_string();
        Err(if stderr.is_empty() {
            format!("git fehlgeschlagen (Exit {:?})", out.status.code())
        } else {
            stderr
        })
    }
}

fn repo_root_for(path: &Path) -> Option<PathBuf> {
    let dir = if path.is_dir() {
        path
    } else {
        path.parent().unwrap_or(Path::new("."))
    };
    let root = run_git(dir, &["rev-parse", "--show-toplevel"]).ok()?;
    let trimmed = root.trim();
    if trimmed.is_empty() {
        None
    } else {
        Some(PathBuf::from(trimmed))
    }
}

/// Initializes a local Git-PDM repository in `dir` with default local CAD author identity if unset.
pub fn init_pdm_repo(dir: &Path) -> Result<String, String> {
    std::fs::create_dir_all(dir).map_err(|e| format!("Verzeichnis-Fehler: {e}"))?;
    run_git(dir, &["init"])?;
    // Ensure commits succeed even on clean workstations without global git user.name/email
    if run_git(dir, &["config", "user.name"]).is_err() {
        let _ = run_git(dir, &["config", "user.name", "Hainbuch CAD User"]);
    }
    if run_git(dir, &["config", "user.email"]).is_err() {
        let _ = run_git(dir, &["config", "user.email", "cad@local.hainbuch"]);
    }
    Ok(format!(
        "Git-PDM Repository in '{}' initialisiert",
        dir.display()
    ))
}

/// Inspects Git-PDM branch and revision history (up to `limit` commits) for `file_path`.
pub fn inspect_pdm_for_file(file_path: &Path, limit: usize) -> PdmRepoStatus {
    let Some(root) = repo_root_for(file_path) else {
        return PdmRepoStatus::default();
    };
    let branch = run_git(&root, &["rev-parse", "--abbrev-ref", "HEAD"])
        .map(|s| s.trim().to_string())
        .unwrap_or_else(|_| "main".into());

    let rel = file_path
        .canonicalize()
        .ok()
        .and_then(|p| {
            root.canonicalize()
                .ok()
                .and_then(|r| p.strip_prefix(r).ok().map(|rp| rp.to_path_buf()))
        })
        .unwrap_or_else(|| file_path.to_path_buf());
    let rel_str = rel.to_string_lossy().replace('\\', "/");
    let lim_str = format!("-n{}", limit.clamp(1, 50));

    let log_res = if file_path.is_file() {
        run_git(
            &root,
            &[
                "log",
                &lim_str,
                "--pretty=format:%h%x1f%H%x1f%ad%x1f%s%x1f%D",
                "--date=short",
                "--",
                &rel_str,
            ],
        )
    } else {
        run_git(
            &root,
            &[
                "log",
                &lim_str,
                "--pretty=format:%h%x1f%H%x1f%ad%x1f%s%x1f%D",
                "--date=short",
            ],
        )
    };

    let mut revisions = Vec::new();
    if let Ok(text) = log_res {
        for line in text.lines() {
            let parts: Vec<&str> = line.split('\x1f').collect();
            if parts.len() >= 4 {
                let tag = parts.get(4).and_then(|refs| {
                    refs.split(',').find_map(|tok| {
                        tok.trim()
                            .strip_prefix("tag: ")
                            .map(|t| t.trim().to_string())
                    })
                });
                revisions.push(PdmRevision {
                    short_hash: parts[0].to_string(),
                    full_hash: parts[1].to_string(),
                    date: parts[2].to_string(),
                    subject: parts[3].to_string(),
                    tag,
                });
            }
        }
    }

    PdmRepoStatus {
        is_git_repo: true,
        branch,
        revisions,
        last_error: None,
    }
}

/// Stages `file_path`, commits it with `message`, and optionally attaches a Git revision `tag`.
pub fn commit_pdm_revision(
    file_path: &Path,
    message: &str,
    tag: Option<&str>,
) -> Result<String, String> {
    let root = repo_root_for(file_path).ok_or_else(|| {
        "Kein Git-PDM Repository gefunden - bitte zuerst 'Git-PDM initialisieren' klicken"
            .to_string()
    })?;
    let msg = message.trim();
    if msg.is_empty() {
        return Err("Bitte eine Revisions-Beschreibung eingeben".into());
    }
    let rel = file_path
        .canonicalize()
        .map_err(|e| format!("Datei nicht gefunden: {e}"))?
        .strip_prefix(
            root.canonicalize()
                .map_err(|e| format!("Repo-Pfad-Fehler: {e}"))?,
        )
        .map_err(|_| "Datei liegt ausserhalb des Git-PDM Repositories".to_string())?
        .to_string_lossy()
        .replace('\\', "/");

    run_git(&root, &["add", "--", &rel])?;
    let commit_out = run_git(&root, &["commit", "-m", msg, "--", &rel])?;
    if let Some(t) = tag.map(str::trim).filter(|s| !s.is_empty()) {
        // Strictly allow safe tag characters only
        let clean_tag: String = t
            .chars()
            .filter(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '.'))
            .collect();
        if !clean_tag.is_empty() {
            run_git(&root, &["tag", "-f", &clean_tag])?;
        }
    }
    let head = run_git(&root, &["rev-parse", "--short", "HEAD"])
        .map(|s| s.trim().to_string())
        .unwrap_or_else(|_| commit_out.trim().to_string());
    Ok(format!("Revision gespeichert ({head}): {msg}"))
}

/// Extracts `file_path` at historical Git commit `commit_hash` into a temporary file so the
/// 3D Geometric Revision Diff Viewport can compare it directly against the live model.
pub fn extract_pdm_revision_to_temp(
    file_path: &Path,
    commit_hash: &str,
) -> Result<PathBuf, String> {
    let root = repo_root_for(file_path)
        .ok_or_else(|| "Kein Git-PDM Repository fuer diese Datei gefunden".to_string())?;
    let clean_hash: String = commit_hash
        .trim()
        .chars()
        .filter(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '.'))
        .collect();
    if clean_hash.is_empty() {
        return Err("Ungueltiger Commit-Hash".into());
    }
    let rel = file_path
        .canonicalize()
        .map_err(|e| format!("Datei nicht gefunden: {e}"))?
        .strip_prefix(
            root.canonicalize()
                .map_err(|e| format!("Repo-Pfad-Fehler: {e}"))?,
        )
        .map_err(|_| "Datei liegt ausserhalb des Git-PDM Repositories".to_string())?
        .to_string_lossy()
        .replace('\\', "/");

    let spec = format!("{clean_hash}:{rel}");
    let out = Command::new("git")
        .current_dir(&root)
        .args(["show", &spec])
        .output()
        .map_err(|e| format!("git show Fehler: {e}"))?;
    if !out.status.success() {
        let err = String::from_utf8_lossy(&out.stderr).trim().to_string();
        return Err(format!("Revision '{clean_hash}' nicht lesbar: {err}"));
    }

    let ext = file_path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("hcad");
    let tmp_path = std::env::temp_dir().join(format!(
        "hainbuch_pdm_{}_{}.{ext}",
        clean_hash,
        std::process::id()
    ));
    std::fs::write(&tmp_path, &out.stdout)
        .map_err(|e| format!("Temp-Revision schreiben fehlgeschlagen: {e}"))?;
    Ok(tmp_path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::viewport::compute_visual_3d_diff_from_path;
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
    use hainbuch_sketch::Sketch2D;

    #[test]
    fn git_pdm_commit_history_and_one_click_3d_diff_roundtrip() {
        let dir = std::env::temp_dir().join(format!("hainbuch_pdm_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        init_pdm_repo(&dir).expect("init pdm repo");

        let part_path = dir.join("bracket.hcad");
        // Revision A: 40x40x20 mm block
        let mut doc_a = PartDocument::empty("Bracket_PDM");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
        let sk_id = doc_a.push_feature(
            "BaseSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc_a.push_feature(
            "BaseBlock",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc_a.save_to_file(&part_path).expect("save Rev A");
        commit_pdm_revision(&part_path, "Initial Rev A (H=20mm)", Some("RevA"))
            .expect("commit Rev A");

        // Revision B: increase height to 35 mm (+24,000 mm^3 added)
        let mut doc_b = doc_a.clone();
        if let Some(FeatureKind::ExtrudeBoss { depth_mm, .. }) =
            doc_b.features.get_mut(1).map(|f| &mut f.kind)
        {
            *depth_mm = 35.0;
        }
        doc_b.save_to_file(&part_path).expect("save Rev B");
        commit_pdm_revision(&part_path, "Rev B: Height 35mm", Some("RevB")).expect("commit Rev B");

        let status = inspect_pdm_for_file(&part_path, 10);
        assert!(status.is_git_repo);
        assert_eq!(status.revisions.len(), 2);
        assert_eq!(status.revisions[0].tag.as_deref(), Some("RevB"));
        assert_eq!(status.revisions[1].tag.as_deref(), Some("RevA"));

        // 1-Click extract Rev A from Git and run Visual 3D Geometric Diff against Rev B
        let rev_a_tmp = extract_pdm_revision_to_temp(&part_path, &status.revisions[1].short_hash)
            .expect("extract Rev A");
        let out_b = doc_b.rebuild(0.25);
        let solid_b = out_b.solid.as_ref().expect("Rev B solid");
        let diff = compute_visual_3d_diff_from_path(&doc_b, solid_b, &rev_a_tmp, 1)
            .expect("3D visual diff vs Git RevA");
        assert!(
            (diff.added_volume_mm3 - 24_000.0).abs() < 300.0,
            "Expected +24,000 mm^3 added vs Git RevA, got {:.1}",
            diff.added_volume_mm3
        );
        assert!(diff.removed_volume_mm3 < 100.0);

        let _ = std::fs::remove_file(&rev_a_tmp);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
