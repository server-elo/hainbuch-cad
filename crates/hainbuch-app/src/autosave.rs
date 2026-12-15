//! Crash-safe autosave and recovery for Hainbuch CAD desktop documents.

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

pub fn save_autosave(doc: &PartDocument) -> Result<PathBuf, String> {
    let path = autosave_path();
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    let tmp = path.with_extension("hcpart.tmp");
    doc.save_to_file(&tmp).map_err(|e| e.to_string())?;
    std::fs::rename(&tmp, &path).map_err(|e| e.to_string())?;
    Ok(path)
}

pub fn load_autosave() -> Option<PartDocument> {
    let path = autosave_path();
    let content = std::fs::read_to_string(&path).ok()?;
    PartDocument::from_json_str(&content).ok()
}
