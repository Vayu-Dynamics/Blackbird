// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Atomic file write helpers (unique sibling temp file + `sync_all` + optional
//! `.bak` backup + atomic `rename`), shared across crates so persistence paths
//! never risk half-written files or duplicate slightly different temp schemes.

use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

static TEMP_NONCE: AtomicU64 = AtomicU64::new(0);

fn sibling_temp_path(path: &Path) -> PathBuf {
    let nonce = TEMP_NONCE.fetch_add(1, Ordering::Relaxed);
    let pid = std::process::id();
    let name = path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| "file".to_string());
    let tmp_name = format!(".{name}.tmp.{pid}.{nonce}");
    match path.parent() {
        Some(parent) if !parent.as_os_str().is_empty() => parent.join(tmp_name),
        _ => PathBuf::from(tmp_name),
    }
}

/// Returns `<path>.bak` preserving the full filename (e.g. `a.json` -> `a.json.bak`).
pub fn backup_path_for(path: &Path) -> PathBuf {
    let mut os = path.as_os_str().to_os_string();
    os.push(".bak");
    PathBuf::from(os)
}

/// Writes `bytes` atomically to `path` via a unique sibling temp file + `sync_all` + `rename`.
/// Cleans up the temp file on failure and leaves any existing file at `path` untouched.
pub fn atomic_write_bytes(path: &Path, bytes: &[u8]) -> io::Result<()> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)?;
        }
    }
    let tmp = sibling_temp_path(path);
    let write_res = (|| -> io::Result<()> {
        let mut f = File::create(&tmp)?;
        f.write_all(bytes)?;
        f.sync_all()?;
        Ok(())
    })();
    if let Err(err) = write_res {
        let _ = fs::remove_file(&tmp);
        return Err(err);
    }
    if let Err(err) = fs::rename(&tmp, path) {
        // On Windows, rename over an existing file can fail in older modes;
        // std::fs::rename uses MoveFileExW(REPLACE_EXISTING), so failure here
        // is genuine (e.g. locked target) — clean temp and surface loudly.
        let _ = fs::remove_file(&tmp);
        return Err(err);
    }
    Ok(())
}

/// Like [`atomic_write_bytes`], but copies any existing `path` to `<path>.bak`
/// before replacing it. Failure leaves the original file untouched.
pub fn atomic_write_bytes_with_backup(path: &Path, bytes: &[u8]) -> io::Result<()> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)?;
        }
    }
    let tmp = sibling_temp_path(path);
    let write_res = (|| -> io::Result<()> {
        let mut f = File::create(&tmp)?;
        f.write_all(bytes)?;
        f.sync_all()?;
        Ok(())
    })();
    if let Err(err) = write_res {
        let _ = fs::remove_file(&tmp);
        return Err(err);
    }
    if path.exists() {
        if let Err(err) = fs::copy(path, backup_path_for(path)) {
            let _ = fs::remove_file(&tmp);
            return Err(err);
        }
    }
    if let Err(err) = fs::rename(&tmp, path) {
        let _ = fs::remove_file(&tmp);
        return Err(err);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn atomic_write_creates_replaces_and_preserves_backup() {
        let dir = std::env::temp_dir().join(format!("bb-io-atomic-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        let target = dir.join("nested").join("state.bin");
        atomic_write_bytes(&target, b"first").expect("initial write");
        assert_eq!(fs::read(&target).expect("read first"), b"first");
        atomic_write_bytes_with_backup(&target, b"second").expect("replace with backup");
        assert_eq!(fs::read(&target).expect("read second"), b"second");
        assert_eq!(
            fs::read(backup_path_for(&target)).expect("read backup"),
            b"first"
        );
        let _ = fs::remove_dir_all(&dir);
    }
}
