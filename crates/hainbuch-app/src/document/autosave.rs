//! Crash-safe atomic autosave and recovery for Hainbuch CAD desktop documents.

use hainbuch_core::PartDocument;
use std::path::PathBuf;

pub fn autosave_path() -> PathBuf {
    #[cfg(target_os = "windows")]
    let base = std::env::var_os("LOCALAPPDATA")
        .map(PathBuf::from)
        .unwrap_or_else(std::env::temp_dir);

    #[cfg(target_os = "macos")]
    let base = std::env::var_os("HOME")
        .map(|h| PathBuf::from(h).join("Library/Application Support"))
        .unwrap_or_else(std::env::temp_dir);

    #[cfg(not(any(target_os = "windows", target_os = "macos")))]
    let base = std::env::var_os("XDG_DATA_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/share")))
        .unwrap_or_else(std::env::temp_dir);

    base.join("HainbuchCAD").join("autosave.hcpart")
}

pub fn has_recovery_autosave() -> bool {
    autosave_path().exists()
}

pub fn clear_autosave() {
    let _ = std::fs::remove_file(autosave_path());
}

pub fn save_autosave(doc: &PartDocument) -> Result<PathBuf, String> {
    let path = autosave_path();
    save_autosave_to(doc, &path)?;
    Ok(path)
}

pub fn load_autosave() -> Option<PartDocument> {
    load_autosave_from(&autosave_path())
}

pub fn save_autosave_to(doc: &PartDocument, path: &std::path::Path) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    let tmp = path.with_extension("hcpart.tmp");
    doc.save_to_file(&tmp).map_err(|e| e.to_string())?;
    std::fs::rename(&tmp, path).map_err(|e| e.to_string())?;
    Ok(())
}

pub fn load_autosave_from(path: &std::path::Path) -> Option<PartDocument> {
    let content = std::fs::read_to_string(path).ok()?;
    PartDocument::from_json_str(&content).ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn autosave_atomic_write_and_recovery_roundtrip() {
        let dir =
            std::env::temp_dir().join(format!("hainbuch_autosave_test_{}", std::process::id()));
        let path = dir.join("autosave.hcpart");
        let doc = PartDocument::sample_hainbuch_flange();
        save_autosave_to(&doc, &path).expect("atomic autosave write");
        assert!(path.exists());
        assert!(
            !path.with_extension("hcpart.tmp").exists(),
            "temp file must be atomically renamed"
        );
        let recovered = load_autosave_from(&path).expect("recovery load");
        assert_eq!(recovered.name, doc.name);
        assert_eq!(recovered.features.len(), doc.features.len());
        let out = recovered.rebuild(0.3);
        assert!(
            !out.has_errors(),
            "recovered flange rebuild failed: {:?}",
            out.diagnostics
        );
        assert!(out.solid.is_some());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
