//! Built-in Local Git-PDM Revision Engine for Hainbuch CAD Desktop:
//! Enables 1-click saving of named CAD revisions (Git commit + optional tag), browsing file
//! commit history inside the Task Pane, and 1-click extraction of any past commit to drive
//! the live 3D Geometric Revision Diff Viewport (`diff_overlay.rs`).

use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};

/// Maximum Git blob size (64 MiB) buffered in memory when extracting a historical PDM revision.
const MAX_PDM_BLOB_BYTES: usize = 64 * 1024 * 1024;
static PDM_TEMP_SEQ: AtomicU64 = AtomicU64::new(1);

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
        .arg("--no-pager")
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
    let trimmed = root.trim_end_matches(['\r', '\n']);
    if trimmed.is_empty() {
        None
    } else {
        Some(PathBuf::from(trimmed))
    }
}

fn ensure_no_symlink_in_repo(canon_root: &Path, file_path: &Path) -> Result<(), String> {
    if let Ok(meta) = std::fs::symlink_metadata(file_path) {
        if meta.file_type().is_symlink() {
            return Err(
                "Symlink-Dateien werden im Git-PDM aus Sicherheitsgruenden abgelehnt".into(),
            );
        }
    }
    let mut cur_opt = file_path.parent();
    while let Some(cur) = cur_opt {
        if cur.as_os_str().is_empty() {
            break;
        }
        if let Ok(meta) = std::fs::symlink_metadata(cur) {
            if meta.file_type().is_symlink() {
                return Err(
                    "Symlink-Verzeichnisse werden im Git-PDM aus Sicherheitsgruenden abgelehnt"
                        .into(),
                );
            }
        }
        if let Ok(canon_cur) = cur.canonicalize() {
            if canon_cur == canon_root || !canon_cur.starts_with(canon_root) {
                break;
            }
        }
        cur_opt = cur.parent();
    }
    Ok(())
}

fn resolve_repo_relative_path(root: &Path, file_path: &Path) -> Result<String, String> {
    let canon_root = root
        .canonicalize()
        .map_err(|e| format!("Repo-Pfad-Fehler: {e}"))?;
    ensure_no_symlink_in_repo(&canon_root, file_path)?;
    let canon_file = file_path
        .canonicalize()
        .map_err(|e| format!("Datei nicht gefunden: {e}"))?;
    let rel_path = canon_file
        .strip_prefix(&canon_root)
        .map_err(|_| "Datei liegt ausserhalb des Git-PDM Repositories".to_string())?;
    let rel = rel_path.to_string_lossy().replace('\\', "/");
    if rel.is_empty() || rel.starts_with('-') {
        return Err("Ungueltiger relativer Dateipfad fuer Git-PDM".into());
    }
    Ok(rel)
}

fn validate_git_ref_token(raw: &str, kind_label: &str) -> Result<String, String> {
    let trimmed = raw.trim();
    if trimmed.is_empty()
        || trimmed.starts_with('-')
        || trimmed.starts_with('.')
        || trimmed.ends_with('.')
        || trimmed.ends_with(".lock")
        || trimmed.contains("..")
        || !trimmed
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '.'))
    {
        return Err(format!("Ungueltiger {kind_label} '{trimmed}'"));
    }
    Ok(trimmed.to_string())
}

/// Creates a fresh private (`0o700` on Unix) temporary directory for extracted Git-PDM blobs
/// so CAD geometry is never written directly into world-listable `/tmp`.
fn create_private_pdm_temp_dir() -> Result<PathBuf, String> {
    let base = std::env::temp_dir();
    let pid = std::process::id();
    for _ in 0..64 {
        let seq = PDM_TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.subsec_nanos())
            .unwrap_or(0);
        let candidate = base.join(format!("hainbuch_pdm_priv_{pid}_{seq}_{nanos:09}"));
        #[cfg(unix)]
        {
            use std::os::unix::fs::DirBuilderExt;
            let mut builder = std::fs::DirBuilder::new();
            builder.mode(0o700);
            match builder.create(&candidate) {
                Ok(()) => return Ok(candidate),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(e) => {
                    return Err(format!(
                        "Privates PDM-Temp-Verzeichnis konnte nicht erstellt werden: {e}"
                    ))
                }
            }
        }
        #[cfg(not(unix))]
        {
            match std::fs::create_dir(&candidate) {
                Ok(()) => return Ok(candidate),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(e) => {
                    return Err(format!(
                        "Privates PDM-Temp-Verzeichnis konnte nicht erstellt werden: {e}"
                    ))
                }
            }
        }
    }
    Err("Privates PDM-Temp-Verzeichnis konnte nach 64 Versuchen nicht reserviert werden".into())
}

/// Removes an extracted Git-PDM temporary revision file and its private `0o700` wrapper directory.
pub fn cleanup_pdm_temp_file(path: &Path) {
    let _ = std::fs::remove_file(path);
    if let Some(parent) = path.parent() {
        if parent
            .file_name()
            .and_then(|s| s.to_str())
            .is_some_and(|n| n.starts_with("hainbuch_pdm_priv_"))
        {
            let _ = std::fs::remove_dir_all(parent);
        }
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

/// Inspects Git-PDM state for an optional active document path (`ctrl.current_file`).
/// When `current_file` is `None` (unsaved part), returns `"Bitte Bauteil zuerst speichern"`
/// without executing repo-wide `git log` on `current_dir`.
pub fn inspect_pdm_for_optional_file(current_file: Option<&Path>, limit: usize) -> PdmRepoStatus {
    match current_file {
        Some(path) if path.is_file() => inspect_pdm_for_file(path, limit),
        _ => PdmRepoStatus {
            is_git_repo: false,
            branch: String::new(),
            revisions: Vec::new(),
            last_error: Some("Bitte Bauteil zuerst speichern".into()),
        },
    }
}

/// Inspects Git-PDM branch and revision history (up to `limit` commits) for `file_path`.
pub fn inspect_pdm_for_file(file_path: &Path, limit: usize) -> PdmRepoStatus {
    if !file_path.is_file() {
        return PdmRepoStatus {
            is_git_repo: false,
            branch: String::new(),
            revisions: Vec::new(),
            last_error: Some("Bitte Bauteil zuerst speichern".into()),
        };
    }
    let Some(root) = repo_root_for(file_path) else {
        return PdmRepoStatus::default();
    };
    let branch = run_git(&root, &["rev-parse", "--abbrev-ref", "HEAD"])
        .map(|s| s.trim().to_string())
        .unwrap_or_else(|_| "main".into());

    let lim_str = format!("-n{}", limit.clamp(1, 50));

    let log_res = match resolve_repo_relative_path(&root, file_path) {
        Ok(rel_str) => run_git(
            &root,
            &[
                "log",
                "--follow",
                &lim_str,
                "--pretty=format:%h%x1f%H%x1f%ad%x1f%s%x1f%D",
                "--date=short",
                "--",
                &rel_str,
            ],
        ),
        Err(e) => {
            return PdmRepoStatus {
                is_git_repo: true,
                branch,
                revisions: Vec::new(),
                last_error: Some(e),
            };
        }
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
    let rel = resolve_repo_relative_path(&root, file_path)?;
    let validated_tag = match tag.map(str::trim).filter(|s| !s.is_empty()) {
        Some(t) => {
            let clean = validate_git_ref_token(t, "Revisions-Tag")?;
            let ref_name = format!("refs/tags/{clean}");
            if run_git(&root, &["rev-parse", "--verify", "--quiet", &ref_name]).is_ok() {
                return Err(format!(
                    "Revisions-Tag '{clean}' existiert bereits - bitte einen neuen Tag-Namen waehlen"
                ));
            }
            Some(clean)
        }
        None => None,
    };

    run_git(&root, &["add", "--", &rel])?;
    let commit_out = run_git(&root, &["commit", "-m", msg, "--", &rel])?;
    if let Some(clean_tag) = validated_tag {
        run_git(&root, &["tag", &clean_tag])?;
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
    let clean_hash = validate_git_ref_token(commit_hash, "Commit-Hash")?;
    let rel = resolve_repo_relative_path(&root, file_path)?;

    let spec = format!("{clean_hash}:{rel}");
    let out = Command::new("git")
        .current_dir(&root)
        .args(["--no-pager", "cat-file", "blob", &spec])
        .output()
        .map_err(|e| format!("git cat-file Fehler: {e}"))?;
    if !out.status.success() {
        let err = String::from_utf8_lossy(&out.stderr).trim().to_string();
        return Err(format!("Revision '{clean_hash}' nicht lesbar: {err}"));
    }
    if out.stdout.len() > MAX_PDM_BLOB_BYTES {
        return Err(format!(
            "Revision '{clean_hash}' ueberschreitet das Sicherheitslimit von 64 MiB"
        ));
    }
    if out
        .stdout
        .starts_with(b"version https://git-lfs.github.com/spec/v1")
    {
        return Err("Git-LFS-Zeigerdatei erkannt - bitte zuerst 'git lfs pull' ausfuehren".into());
    }

    let raw_ext = file_path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("hcad");
    let safe_ext: String = raw_ext
        .chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .collect();
    let ext = if safe_ext.is_empty() {
        "hcad"
    } else {
        safe_ext.as_str()
    };
    let priv_dir = create_private_pdm_temp_dir()?;
    let tmp_path = priv_dir.join(format!("rev_{clean_hash}.{ext}"));
    let mut opts = std::fs::OpenOptions::new();
    opts.write(true).create_new(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        opts.mode(0o600);
    }
    let mut f = match opts.open(&tmp_path) {
        Ok(file) => file,
        Err(e) => {
            let _ = std::fs::remove_dir_all(&priv_dir);
            return Err(format!("Temp-Revision erstellen fehlgeschlagen: {e}"));
        }
    };
    if let Err(e) = f.write_all(&out.stdout) {
        cleanup_pdm_temp_file(&tmp_path);
        return Err(format!("Temp-Revision schreiben fehlgeschlagen: {e}"));
    }
    Ok(tmp_path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::viewport::diff_overlay::compute_visual_3d_diff_from_path;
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

        cleanup_pdm_temp_file(&rev_a_tmp);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn git_pdm_rejects_option_flag_injection_and_symlinks() {
        let dir =
            std::env::temp_dir().join(format!("hainbuch_pdm_sec_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        init_pdm_repo(&dir).expect("init pdm repo");

        let part_path = dir.join("safe.hcpart");
        PartDocument::empty("SafePart")
            .save_to_file(&part_path)
            .expect("save .hcpart");

        // Leading-dash tag option injection must be rejected
        assert!(
            commit_pdm_revision(&part_path, "Attempt flag tag", Some("-d")).is_err(),
            "leading-dash tag must be rejected"
        );
        commit_pdm_revision(&part_path, "Valid hcpart commit", Some("Rev1")).expect("valid commit");

        // Leading-dash commit hash option injection must be rejected
        assert!(
            extract_pdm_revision_to_temp(&part_path, "--output=/tmp/pwn").is_err(),
            "leading-dash hash must be rejected"
        );

        #[cfg(unix)]
        {
            let outside = std::env::temp_dir()
                .join(format!("hainbuch_pdm_outside_{}.hcad", std::process::id()));
            PartDocument::empty("Outside")
                .save_to_file(&outside)
                .unwrap();
            let sym_path = dir.join("link.hcad");
            std::os::unix::fs::symlink(&outside, &sym_path).unwrap();
            assert!(
                commit_pdm_revision(&sym_path, "Symlink commit", None).is_err(),
                "symlink inside PDM repo must be rejected"
            );
            let _ = std::fs::remove_file(&outside);
        }

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn unsaved_part_pdm_status_prompts_to_save_without_scanning_repo_directory() {
        let st_none = inspect_pdm_for_optional_file(None, 25);
        assert!(!st_none.is_git_repo);
        assert!(st_none.revisions.is_empty());
        assert_eq!(
            st_none.last_error.as_deref(),
            Some("Bitte Bauteil zuerst speichern")
        );

        // Passing a directory instead of a saved file must also return the clean save prompt
        let st_dir = inspect_pdm_for_file(&std::env::temp_dir(), 25);
        assert_eq!(
            st_dir.last_error.as_deref(),
            Some("Bitte Bauteil zuerst speichern")
        );
    }
}
