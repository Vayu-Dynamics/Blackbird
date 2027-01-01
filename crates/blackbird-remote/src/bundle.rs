// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Case bundles: what a client submits to a remote worker.
//!
//! A bundle carries the scene JSON, every file the scene references
//! (UIUC airfoil `.dat`, a RANS `.msh`), the extension pins the scene
//! relies on, the solver choice, and the resource request. Every file is
//! hash-pinned; every path is validated before anything is written to
//! disk, so a bundle can never place a file outside its job sandbox.

use std::path::{Component, Path};

use base64::Engine as _;
use blackbird_core::scene::{sha256_hex, RunReceipt};
use blackbird_core::{AirfoilSource, CaseScene, SolverChoice};
use serde::{Deserialize, Serialize};

use crate::error::RemoteError;

pub const BUNDLE_SCHEMA_VERSION: &str = "0.1.0";

/// Default decoded-size cap for one submitted bundle (64 MiB). Configurable
/// per worker through `WorkerConfig::max_bundle_bytes`.
pub const DEFAULT_MAX_BUNDLE_BYTES: usize = 64 * 1024 * 1024;

/// The sealed governor ceiling from `blackbird-core`; a bundle may ask for
/// less than this, never more.
pub const MAX_VRAM_BUDGET_MB: u32 = 5_000;

/// One file carried in a bundle. `path` is always forward-slash relative.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct BundleFile {
    pub path: String,
    pub sha256: String,
    pub content_base64: String,
}

/// An extension the bundle requires, by id and manifest SHA-256.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct BundleExtensionPin {
    pub id: String,
    pub sha256: String,
}

/// What the job asks of the worker. `vram_budget_mb` is checked against
/// the sealed 5,000 MB ceiling before any solve.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct ResourceRequest {
    #[serde(default)]
    pub gpu: bool,
    #[serde(default = "default_vram_budget_mb")]
    pub vram_budget_mb: u32,
}

fn default_vram_budget_mb() -> u32 {
    MAX_VRAM_BUDGET_MB
}

impl Default for ResourceRequest {
    fn default() -> Self {
        Self {
            gpu: false,
            vram_budget_mb: MAX_VRAM_BUDGET_MB,
        }
    }
}

impl ResourceRequest {
    pub fn validate(&self) -> Result<(), RemoteError> {
        if self.vram_budget_mb == 0 {
            return Err(RemoteError::InvalidBundle(
                "resource.vram_budget_mb must be at least 1 MB".to_string(),
            ));
        }
        if self.vram_budget_mb > MAX_VRAM_BUDGET_MB {
            return Err(RemoteError::InvalidBundle(format!(
                "resource.vram_budget_mb {} is above the sealed {MAX_VRAM_BUDGET_MB} MB ceiling",
                self.vram_budget_mb
            )));
        }
        Ok(())
    }
}

/// The complete request body of `POST /jobs`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct CaseBundle {
    pub schema_version: String,
    pub case_name: String,
    /// The scene JSON exactly as the client read it.
    pub scene_json: String,
    /// `CaseScene::canonical_hash()` as computed by the client; the worker
    /// recomputes it and refuses a mismatch.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scene_hash: Option<String>,
    /// `SolverChoice::name()` of the scene; the worker refuses a mismatch.
    pub solver: String,
    #[serde(default)]
    pub files: Vec<BundleFile>,
    #[serde(default)]
    pub extension_pins: Vec<BundleExtensionPin>,
    #[serde(default)]
    pub resource: ResourceRequest,
}

/// One output file of a completed job, hash-pinned like a bundle file.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct Artifact {
    pub path: String,
    pub sha256: String,
    pub content_base64: String,
}

impl Artifact {
    pub fn from_bytes(path: &str, bytes: &[u8]) -> Self {
        Self {
            path: path.to_string(),
            sha256: sha256_hex(bytes),
            content_base64: base64::engine::general_purpose::STANDARD.encode(bytes),
        }
    }

    pub fn decode(&self) -> Result<Vec<u8>, RemoteError> {
        base64::engine::general_purpose::STANDARD
            .decode(self.content_base64.as_bytes())
            .map_err(|e| {
                RemoteError::BadResultBundle(format!(
                    "artifact `{}` is not valid base64: {e}",
                    self.path
                ))
            })
    }
}

/// File names the worker puts in every result bundle.
pub const ARTIFACT_RECEIPT: &str = "receipt.json";
pub const ARTIFACT_RESULTS: &str = "results.json";

/// The body of `GET /jobs/<id>/result` once the job is done.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ResultBundle {
    pub job_id: String,
    pub receipt: RunReceipt,
    pub results: serde_json::Value,
    pub artifacts: Vec<Artifact>,
}

/// Builds the standard artifacts (`receipt.json`, `results.json`) for a
/// finished run.
pub fn build_artifacts(
    receipt: &RunReceipt,
    results: &serde_json::Value,
) -> Result<Vec<Artifact>, RemoteError> {
    let receipt_bytes = serde_json::to_vec_pretty(receipt)
        .map_err(|e| RemoteError::BadResultBundle(format!("receipt does not serialize: {e}")))?;
    let results_bytes = serde_json::to_vec_pretty(results)
        .map_err(|e| RemoteError::BadResultBundle(format!("results do not serialize: {e}")))?;
    Ok(vec![
        Artifact::from_bytes(ARTIFACT_RECEIPT, &receipt_bytes),
        Artifact::from_bytes(ARTIFACT_RESULTS, &results_bytes),
    ])
}

/// Validates one relative bundle path.
///
/// Refuses, by name: an empty path, NUL bytes, backslashes, an absolute
/// path, a drive prefix, any `.` or `..` segment, and the segment shapes
/// Windows rewrites on write — a colon (alternate data stream), a trailing
/// dot or space (stripped, so `mesh.dat.` would overwrite `mesh.dat`), and
/// reserved device names (`CON`, `NUL`, `COM1`, …). The check is
/// deliberately stricter than "it does not escape today": bundles are
/// written to disk unmodified only when every segment is a plain name.
pub fn validate_bundle_path(path: &str) -> Result<(), RemoteError> {
    let refuse = |reason: &str| {
        Err(RemoteError::BadBundlePath {
            path: path.to_string(),
            reason: reason.to_string(),
        })
    };
    if path.is_empty() {
        return refuse("path is empty");
    }
    if path.contains('\0') {
        return refuse("path contains a NUL byte");
    }
    if path.contains('\\') {
        return refuse("path contains a backslash; bundle paths are forward-slash relative");
    }
    if path.starts_with('/') {
        return refuse("path is absolute");
    }
    let bytes = path.as_bytes();
    if bytes.len() >= 2 && bytes[1] == b':' {
        return refuse("path has a drive prefix");
    }
    for segment in path.split('/') {
        match segment {
            "" => return refuse("path contains an empty segment"),
            "." => return refuse("path contains a `.` segment"),
            ".." => return refuse("path contains a `..` parent segment"),
            _ => {}
        }
        // Windows aliasing: the name written to disk would not be the name
        // the bundle declared, so two distinct bundle paths can land on
        // one file (or on no file at all).
        if segment.contains(':') {
            return refuse(&format!(
                "segment `{segment}` contains a colon (Windows alternate data stream)"
            ));
        }
        // Windows cannot create a file whose name contains < > " | ? *
        // or a control character at all; refuse by name up front rather
        // than failing partway through extraction on a Windows worker.
        if let Some(ch) = segment
            .chars()
            .find(|ch| matches!(ch, '<' | '>' | '"' | '|' | '?' | '*') || ch.is_control())
        {
            return refuse(&format!(
                "segment `{segment}` contains Windows-forbidden character {ch:?}"
            ));
        }
        if segment.ends_with('.') || segment.ends_with(' ') {
            return refuse(&format!(
                "segment `{segment}` ends with a dot or space, which Windows strips"
            ));
        }
        let stem = segment.split('.').next().unwrap_or(segment);
        const RESERVED: &[&str] = &[
            "CON", "PRN", "AUX", "NUL", "COM1", "COM2", "COM3", "COM4", "COM5", "COM6", "COM7",
            "COM8", "COM9", "LPT1", "LPT2", "LPT3", "LPT4", "LPT5", "LPT6", "LPT7", "LPT8", "LPT9",
            "CONIN$", "CONOUT$",
        ];
        if RESERVED.iter().any(|name| stem.eq_ignore_ascii_case(name)) {
            return refuse(&format!(
                "segment `{segment}` is a reserved Windows device name"
            ));
        }
    }
    // Reject a Windows path that `Path` would reinterpret as a prefix even
    // though the textual check above passed (e.g. UNC-like forms).
    let p = Path::new(path);
    if p.components().any(|c| {
        matches!(
            c,
            Component::ParentDir | Component::RootDir | Component::Prefix(_)
        )
    }) {
        return refuse("path component is not a plain relative name");
    }
    Ok(())
}

/// A bundle after validation: the parsed scene plus decoded, verified files.
#[derive(Debug, Clone)]
pub struct ResolvedBundle {
    pub scene: CaseScene,
    pub scene_hash: String,
    pub solver: String,
    pub files: Vec<(String, Vec<u8>)>,
    pub extension_pins: Vec<BundleExtensionPin>,
    pub resource: ResourceRequest,
}

/// Relative paths a scene references, in a stable order.
///
/// An absolute path is returned as-is prefixed with `!absolute:` so the
/// caller can refuse it: a bundle has no way to ship a file by absolute
/// path, and silently dropping the reference would run a different case.
pub fn referenced_paths(scene: &CaseScene) -> Vec<String> {
    let mut out = Vec::new();
    if let Some(AirfoilSource::UiucDat { path }) = &scene.airfoil {
        out.push(path.clone());
    }
    if let SolverChoice::Rans { rans } = &scene.solver {
        if let Some(path) = &rans.mesh_path {
            out.push(path.clone());
        }
    }
    out
}

/// The key two bundle paths must not share: NFC, then lowercased, then
/// NFC again (lowercasing can itself produce a decomposed sequence).
/// Paths equal under this key are the same file on case-insensitive or
/// normalization-insensitive filesystems even when their bytes differ.
fn bundle_path_collision_key(path: &str) -> String {
    let nfc = icu_normalizer::ComposingNormalizerBorrowed::new_nfc();
    nfc.normalize(&nfc.normalize(path).to_lowercase())
        .into_owned()
}

/// Validates a bundle completely before the worker writes anything.
///
/// Checks, in order: schema version, scene parse and hash, solver match,
/// resource request, extension-pin shape, every file path and its declared
/// SHA-256, the decoded-size cap, and that every scene-referenced file is
/// present in the bundle.
pub fn resolve_bundle(bundle: &CaseBundle, max_bytes: usize) -> Result<ResolvedBundle, RemoteError> {
    if bundle.schema_version != BUNDLE_SCHEMA_VERSION {
        return Err(RemoteError::InvalidBundle(format!(
            "schema_version `{}`: this worker reads `{BUNDLE_SCHEMA_VERSION}`",
            bundle.schema_version
        )));
    }
    let scene = CaseScene::from_json_str(&bundle.scene_json)
        .map_err(|e| RemoteError::InvalidScene(e.to_string()))?;
    let scene_hash = scene
        .canonical_hash()
        .map_err(|e| RemoteError::InvalidScene(e.to_string()))?;
    if let Some(stated) = &bundle.scene_hash {
        // Hex digests are case-insensitive: an uppercase spelling of
        // the canonical hash is the same hash, not a mismatch.
        if !stated.eq_ignore_ascii_case(&scene_hash) {
            return Err(RemoteError::InvalidBundle(format!(
                "scene_hash `{stated}` does not match the scene's canonical hash `{scene_hash}`"
            )));
        }
    }
    let solver = scene.solver.name().to_string();
    if bundle.solver != solver {
        return Err(RemoteError::InvalidBundle(format!(
            "solver `{}` does not match the scene's solver `{solver}`",
            bundle.solver
        )));
    }
    bundle.resource.validate()?;

    for (index, pin) in bundle.extension_pins.iter().enumerate() {
        // One pin per extension id: two pins for the same id name two
        // manifests (or the same one twice), so which manifest the job
        // requires is ambiguous. Ids are matched exactly downstream
        // (`ExtensionRegistry::inspect`), so only an exact repeat is a
        // duplicate; a case variant is a different extension.
        if bundle.extension_pins[..index]
            .iter()
            .any(|earlier| earlier.id == pin.id)
        {
            return Err(RemoteError::InvalidBundle(format!(
                "bundle pins extension `{}` twice: one pin per extension id",
                pin.id
            )));
        }
        // The id must be one a manifest and a scene pin can carry:
        // namespaced (`<namespace>.<name>`, as `SceneExtensionPin`
        // requires) with no empty segment (as the manifest id rules
        // require). Anything else names no extension that could ever
        // be loaded, so the pin could never be satisfied.
        let ok_id = pin.id.contains('.')
            && pin.id.split('.').all(|segment| !segment.is_empty())
            && pin
                .id
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || matches!(c, '.' | '_' | '-'));
        if !ok_id {
            return Err(RemoteError::InvalidBundle(format!(
                "extension pin id `{}` is not a valid extension id",
                pin.id
            )));
        }
        let ok_hash = pin.sha256.len() == 64
            && pin
                .sha256
                .chars()
                .all(|c| c.is_ascii_hexdigit());
        if !ok_hash {
            return Err(RemoteError::InvalidBundle(format!(
                "extension pin `{}` sha256 `{}` is not 64 hex characters",
                pin.id, pin.sha256
            )));
        }
    }

    let mut files: Vec<(String, Vec<u8>)> = Vec::with_capacity(bundle.files.len());
    let mut total: usize = 0;
    for file in &bundle.files {
        validate_bundle_path(&file.path)?;
        if files.iter().any(|(p, _)| p == &file.path) {
            return Err(RemoteError::InvalidBundle(format!(
                "bundle carries `{}` twice",
                file.path
            )));
        }
        // Case-only and normalization-only collisions too: `Mesh.dat` and
        // `mesh.dat`, or NFC and NFD spellings of one name, are distinct
        // here and both hash-valid, but the worker writes files
        // sequentially, so on a case-insensitive filesystem (NTFS, APFS)
        // or a normalization-insensitive one (APFS) the second write
        // truncates the first and one file silently overwrites the other
        // while the scene hash still verifies. Compare the whole path,
        // directories included, under the collision key. A lone non-NFC
        // path is fine; only a colliding pair is refused.
        let folded = bundle_path_collision_key(&file.path);
        if let Some((accepted, _)) = files
            .iter()
            .find(|(p, _)| bundle_path_collision_key(p) == folded)
        {
            return Err(RemoteError::InvalidBundle(format!(
                "bundle carries `{}` and `{}`, which collide on case-insensitive \
                 or normalization-insensitive filesystems: the second write would \
                 silently overwrite the first",
                accepted, file.path
            )));
        }
        // File versus directory: `a` and `a/b` cannot both land on disk,
        // so extraction used to fail partway through (or leave a partial
        // sandbox) instead of the bundle refusing up front. Compare under
        // the same collision key, segment-wise: `A` blocks `a/b` on NTFS
        // and an NFD directory blocks its NFC file on APFS, while a mere
        // textual prefix (`ab` beside `a/b`) is fine.
        if let Some((accepted, _)) = files.iter().find(|(p, _)| {
            let accepted_folded = bundle_path_collision_key(p);
            folded
                .strip_prefix(&accepted_folded)
                .is_some_and(|rest| rest.starts_with('/'))
                || accepted_folded
                    .strip_prefix(&folded)
                    .is_some_and(|rest| rest.starts_with('/'))
        }) {
            return Err(RemoteError::InvalidBundle(format!(
                "bundle carries `{}` and `{}`, where one path is a file and \
                 the other needs it as a directory: both cannot be written \
                 to the job sandbox",
                accepted, file.path
            )));
        }
        let bytes = base64::engine::general_purpose::STANDARD
            .decode(file.content_base64.as_bytes())
            .map_err(|e| {
                RemoteError::InvalidBundle(format!(
                    "file `{}` content_base64 is not valid base64: {e}",
                    file.path
                ))
            })?;
        let actual = sha256_hex(&bytes);
        // As with the scene hash above, hex case is spelling, not
        // content: accept an uppercase declared digest.
        if !actual.eq_ignore_ascii_case(&file.sha256) {
            return Err(RemoteError::BundleHashMismatch {
                path: file.path.clone(),
                declared: file.sha256.clone(),
                actual,
            });
        }
        total = total.saturating_add(bytes.len());
        if total > max_bytes {
            return Err(RemoteError::BundleTooLarge {
                size: total,
                limit: max_bytes,
            });
        }
        files.push((file.path.clone(), bytes));
    }

    for referenced in referenced_paths(&scene) {
        if referenced.starts_with('/')
            || referenced.contains('\\')
            || referenced.contains(':')
            || referenced.split('/').any(|s| s == "..")
        {
            return Err(RemoteError::BadBundlePath {
                path: referenced,
                reason: "a scene reference must be a forward-slash relative path inside the bundle"
                    .to_string(),
            });
        }
        if !files.iter().any(|(p, _)| p == &referenced) {
            return Err(RemoteError::InvalidBundle(format!(
                "scene references file `{referenced}` which is not in the bundle"
            )));
        }
    }

    Ok(ResolvedBundle {
        scene,
        scene_hash,
        solver,
        files,
        // Canonicalize pin hashes to lowercase: uppercase hex is a legal
        // pin spelling elsewhere (the registry lowercases scene pins and
        // manifest pins compare case-insensitively, and `from_scene_json`
        // copies the scene pin verbatim), but the worker compares the
        // resolved pin exactly against the registry's lowercase
        // `sha256_hex`, so an uppercase pin could never match.
        extension_pins: bundle
            .extension_pins
            .iter()
            .map(|pin| BundleExtensionPin {
                id: pin.id.clone(),
                sha256: pin.sha256.to_ascii_lowercase(),
            })
            .collect(),
        resource: bundle.resource.clone(),
    })
}

impl CaseBundle {
    /// Builds a bundle from a scene file and the files it references.
    ///
    /// Referenced files are read relative to the scene's directory and must
    /// live inside it; a reference that escapes is refused by name.
    pub fn from_scene_file(scene_path: &Path) -> Result<Self, RemoteError> {
        let raw = std::fs::read_to_string(scene_path).map_err(|e| {
            RemoteError::Io(format!("reading scene {}: {e}", scene_path.display()))
        })?;
        let dir = scene_path
            .parent()
            .map(Path::to_path_buf)
            .unwrap_or_else(|| Path::new(".").to_path_buf());
        Self::from_scene_json(&raw, &dir)
    }

    /// Builds a bundle from an already-parsed scene JSON string, with
    /// referenced files resolved against `dir`.
    pub fn from_scene_json(raw: &str, dir: &Path) -> Result<Self, RemoteError> {
        let scene = CaseScene::from_json_str(raw)
            .map_err(|e| RemoteError::InvalidScene(e.to_string()))?;
        let scene_hash = scene
            .canonical_hash()
            .map_err(|e| RemoteError::InvalidScene(e.to_string()))?;

        let mut files = Vec::new();
        for referenced in referenced_paths(&scene) {
            validate_bundle_path(&referenced)?;
            let path = dir.join(&referenced);
            let bytes = std::fs::read(&path).map_err(|e| {
                RemoteError::Io(format!(
                    "reading referenced file `{referenced}` at {}: {e}",
                    path.display()
                ))
            })?;
            files.push(BundleFile {
                path: referenced,
                sha256: sha256_hex(&bytes),
                content_base64: base64::engine::general_purpose::STANDARD.encode(&bytes),
            });
        }

        let extension_pins = scene
            .extensions
            .iter()
            .filter_map(|pin| {
                pin.manifest_sha256
                    .as_ref()
                    .map(|sha| BundleExtensionPin {
                        id: pin.id.clone(),
                        sha256: sha.clone(),
                    })
            })
            .collect();

        Ok(CaseBundle {
            schema_version: BUNDLE_SCHEMA_VERSION.to_string(),
            case_name: scene.case_name.clone(),
            scene_json: raw.to_string(),
            scene_hash: Some(scene_hash),
            solver: scene.solver.name().to_string(),
            files,
            extension_pins,
            resource: ResourceRequest::default(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bundle_with(files: Vec<(&str, &[u8])>) -> CaseBundle {
        let scene_json = CaseScene::first_flight_naca0012_json().to_string();
        let scene = CaseScene::from_json_str(&scene_json).expect("fixture scene parses");
        CaseBundle {
            schema_version: BUNDLE_SCHEMA_VERSION.to_string(),
            case_name: scene.case_name.clone(),
            scene_json,
            scene_hash: None,
            solver: scene.solver.name().to_string(),
            files: files
                .into_iter()
                .map(|(path, bytes)| BundleFile {
                    path: path.to_string(),
                    sha256: sha256_hex(bytes),
                    content_base64: base64::engine::general_purpose::STANDARD.encode(bytes),
                })
                .collect(),
            extension_pins: Vec::new(),
            resource: ResourceRequest::default(),
        }
    }

    #[test]
    fn case_colliding_bundle_paths_are_refused() {
        // Both files are hash-valid, but on NTFS/APFS the worker's second
        // sequential write truncates the first, so one silently overwrites
        // the other while the scene hash still verifies.
        let bundle = bundle_with(vec![("Mesh.dat", b"first"), ("mesh.dat", b"second")]);
        let err = resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES)
            .expect_err("case-colliding paths are refused, not overwritten");
        let text = err.to_string();
        assert!(
            text.contains("`Mesh.dat`"),
            "must name both spellings: {text}"
        );
        assert!(
            text.contains("`mesh.dat`"),
            "must name both spellings: {text}"
        );
        assert!(text.contains("case-insensitive"), "{text}");

        // The collision is on the whole path, directories included.
        let bundle = bundle_with(vec![
            ("data/Mesh.dat", b"first"),
            ("Data/mesh.dat", b"second"),
        ]);
        let err = resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES)
            .expect_err("a case-colliding directory segment is refused");
        let text = err.to_string();
        assert!(text.contains("`data/Mesh.dat`"), "{text}");
        assert!(text.contains("`Data/mesh.dat`"), "{text}");

        // Controls: distinct names resolve, and an exact duplicate keeps
        // its existing refusal.
        let bundle = bundle_with(vec![("Mesh.dat", b"first"), ("other.dat", b"second")]);
        let resolved =
            resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES).expect("distinct paths resolve");
        assert_eq!(resolved.files.len(), 2);

        let bundle = bundle_with(vec![("mesh.dat", b"first"), ("mesh.dat", b"second")]);
        let err = resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES)
            .expect_err("an exact duplicate is still refused");
        assert!(err.to_string().contains("twice"), "{err}");
    }

    #[test]
    fn duplicate_extension_pin_ids_are_refused() {
        // Two pins for one extension id are contradictory when their
        // hashes differ and redundant when they agree; either way the
        // bundle does not name one manifest per extension, so resolving
        // must refuse instead of passing both pins to the worker.
        let pin = |id: &str, sha: &str| BundleExtensionPin {
            id: id.to_string(),
            sha256: sha.to_string(),
        };
        let hash_a = "a".repeat(64);
        let hash_b = "b".repeat(64);
        for pins in [
            vec![pin("user.demo", &hash_a), pin("user.demo", &hash_b)],
            vec![pin("user.demo", &hash_a), pin("user.demo", &hash_a)],
        ] {
            let mut bundle = bundle_with(Vec::new());
            bundle.extension_pins = pins;
            let err = resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES)
                .expect_err("duplicate extension pin ids are refused");
            let text = err.to_string();
            assert!(text.contains("`user.demo`"), "must name the id: {text}");
            assert!(text.contains("twice"), "must name the duplication: {text}");
        }

        // Controls: distinct ids resolve, and ids differing only by case
        // are distinct extensions everywhere downstream (`inspect` looks
        // ids up exactly), so they are not duplicates here either.
        let mut bundle = bundle_with(Vec::new());
        bundle.extension_pins = vec![
            pin("user.demo", &hash_a),
            pin("user.other", &hash_b),
            pin("User.Demo", &hash_b),
        ];
        let resolved =
            resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES).expect("distinct pin ids resolve");
        assert_eq!(resolved.extension_pins.len(), 3);
    }

    #[test]
    fn malformed_extension_pin_ids_are_refused() {
        // A pin id must be one a manifest and a scene pin can carry:
        // namespaced (`<namespace>.<name>`, as `SceneExtensionPin`
        // requires) with no empty segment (as the manifest id rules
        // require). The bundle check used to accept any non-blank
        // string of id characters, so `plasma`, `.demo`, `user.` and
        // `user..demo` resolved as pins no extension could ever match.
        let hash = "a".repeat(64);
        for id in ["plasma", ".demo", "user.", "user..demo", ".", ".."] {
            let mut bundle = bundle_with(Vec::new());
            bundle.extension_pins = vec![BundleExtensionPin {
                id: id.to_string(),
                sha256: hash.clone(),
            }];
            let err = resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES)
                .expect_err("a malformed extension pin id is refused");
            let text = err.to_string();
            assert!(
                text.contains(&format!("`{id}`")),
                "must name the id: {text}"
            );
            assert!(
                text.contains("not a valid extension id"),
                "must name the shape: {text}"
            );
        }

        // Controls: namespaced ids resolve, including extra segments
        // and the `-`/`_` characters manifests allow.
        let mut bundle = bundle_with(Vec::new());
        bundle.extension_pins = ["user.demo", "user.team.plasma-vlm_2"]
            .iter()
            .map(|id| BundleExtensionPin {
                id: id.to_string(),
                sha256: hash.clone(),
            })
            .collect();
        let resolved =
            resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES).expect("valid pin ids resolve");
        assert_eq!(resolved.extension_pins.len(), 2);
    }

    #[test]
    fn extension_pin_hashes_are_canonicalized_to_lowercase() {
        // Uppercase hex is a legal pin spelling (the registry lowercases
        // scene pins before comparing, and manifest pins compare
        // case-insensitively), and `from_scene_json` copies the scene pin
        // verbatim. The worker, however, compares the resolved pin exactly
        // against the registry's lowercase `sha256_hex`, so an uppercase
        // pin that resolves verbatim could never match and would 409.
        // Resolving must canonicalize the pin to lowercase instead.
        let mut bundle = bundle_with(Vec::new());
        bundle.extension_pins = vec![BundleExtensionPin {
            id: "user.demo".to_string(),
            sha256: "Ab".repeat(32),
        }];
        let resolved =
            resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES).expect("uppercase pin resolves");
        assert_eq!(resolved.extension_pins[0].sha256, "ab".repeat(32));

        // A lowercase pin is byte-identical after resolving.
        let mut bundle = bundle_with(Vec::new());
        bundle.extension_pins = vec![BundleExtensionPin {
            id: "user.demo".to_string(),
            sha256: "ab".repeat(32),
        }];
        let resolved =
            resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES).expect("lowercase pin resolves");
        assert_eq!(resolved.extension_pins[0].sha256, "ab".repeat(32));

        // Canonicalization does not loosen validation: wrong length and
        // non-hex hashes are still refused.
        for sha256 in ["ab".repeat(31), "g".repeat(64)] {
            let mut bundle = bundle_with(Vec::new());
            bundle.extension_pins = vec![BundleExtensionPin {
                id: "user.demo".to_string(),
                sha256,
            }];
            let err = resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES)
                .expect_err("a malformed pin hash is refused");
            assert!(
                err.to_string().contains("not 64 hex characters"),
                "must name the shape: {err}"
            );
        }
    }

    #[test]
    fn uppercase_bundle_file_and_scene_hashes_resolve() {
        // Hex digests are case-insensitive spellings of the same hash,
        // and other producers (PowerShell `Get-FileHash`, .NET
        // `Convert.ToHexString`) emit uppercase. The file and scene
        // hashes were compared exactly against the lowercase
        // `sha256_hex` / canonical hash, so an uppercase spelling of
        // the correct digest was refused as a mismatch.
        let bytes: &[u8] = b"mesh-bytes";
        let digest = sha256_hex(bytes);
        assert!(
            digest.chars().any(|c| ('a'..='f').contains(&c)),
            "fixture digest must contain a hex letter: {digest}"
        );

        // Uppercase file hash resolves and the bytes round-trip.
        let mut bundle = bundle_with(vec![("mesh.dat", bytes)]);
        bundle.files[0].sha256 = digest.to_ascii_uppercase();
        let resolved = resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES)
            .expect("uppercase file hash resolves");
        assert_eq!(
            resolved.files,
            vec![("mesh.dat".to_string(), bytes.to_vec())]
        );

        // Mixed-case file hash resolves too.
        let mixed: String = digest
            .chars()
            .enumerate()
            .map(|(index, c)| {
                if index % 2 == 0 {
                    c.to_ascii_uppercase()
                } else {
                    c
                }
            })
            .collect();
        let mut bundle = bundle_with(vec![("mesh.dat", bytes)]);
        bundle.files[0].sha256 = mixed;
        resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES).expect("mixed-case file hash resolves");

        // Uppercase scene hash resolves, and the resolved hash stays
        // the lowercase canonical spelling.
        let canonical = resolve_bundle(&bundle_with(Vec::new()), DEFAULT_MAX_BUNDLE_BYTES)
            .expect("fixture bundle resolves")
            .scene_hash;
        assert!(
            canonical.chars().any(|c| ('a'..='f').contains(&c)),
            "fixture scene hash must contain a hex letter: {canonical}"
        );
        let mut bundle = bundle_with(Vec::new());
        bundle.scene_hash = Some(canonical.to_ascii_uppercase());
        let resolved = resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES)
            .expect("uppercase scene hash resolves");
        assert_eq!(resolved.scene_hash, canonical);

        // Controls: case-insensitivity does not loosen the check. An
        // uppercase wrong digest, a short digest, and a non-hex digest
        // are refused in either field.
        for bad in ["AB".repeat(32), "AB".repeat(31), "G".repeat(64)] {
            let mut bundle = bundle_with(vec![("mesh.dat", bytes)]);
            bundle.files[0].sha256 = bad.clone();
            assert!(
                resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES).is_err(),
                "bad file hash {bad} is refused"
            );
            let mut bundle = bundle_with(Vec::new());
            bundle.scene_hash = Some(bad.clone());
            assert!(
                resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES).is_err(),
                "bad scene hash {bad} is refused"
            );
        }
    }

    #[test]
    fn windows_alias_bundle_paths_are_refused() {
        // Windows rewrites these names on write: trailing dots/spaces are
        // stripped (so `mesh.dat.` overwrites `mesh.dat`), a colon opens an
        // alternate data stream instead of a file, and reserved device
        // names never reach the filesystem at all.
        let refused: &[(&str, &str)] = &[
            ("mesh.dat.", "ends with a dot or space"),
            ("mesh.dat ", "ends with a dot or space"),
            ("data./mesh.dat", "ends with a dot or space"),
            ("data /mesh.dat", "ends with a dot or space"),
            ("...", "ends with a dot or space"),
            ("mesh.dat:hidden", "alternate data stream"),
            ("data/mesh.dat:$DATA", "alternate data stream"),
            ("CON", "reserved Windows device name"),
            ("con.dat", "reserved Windows device name"),
            ("aux/mesh.dat", "reserved Windows device name"),
            ("NUL.txt", "reserved Windows device name"),
            ("com1.dat", "reserved Windows device name"),
            ("LPT9", "reserved Windows device name"),
            ("prn", "reserved Windows device name"),
            ("CONOUT$", "reserved Windows device name"),
        ];
        for (path, reason) in refused {
            let err = validate_bundle_path(path)
                .expect_err("a Windows-alias path is refused, not rewritten on write");
            let text = err.to_string();
            assert!(
                text.contains(&format!("`{path}`")),
                "must name path: {text}"
            );
            assert!(text.contains(reason), "must name reason class: {text}");
        }

        // The aliasing pairs refuse at resolve time even with valid hashes.
        for alias in ["mesh.dat.", "mesh.dat:ads"] {
            let bundle = bundle_with(vec![("mesh.dat", b"first"), (alias, b"second")]);
            let err = resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES)
                .expect_err("an aliasing second file is refused, not overwritten");
            assert!(
                err.to_string().contains(&format!("`{alias}`")),
                "must name the alias path: {err}"
            );
        }

        // Controls: plain names that merely resemble the refused classes.
        for path in [
            "meshes/wing.txt",
            "data.v2/mesh-1.dat",
            "com10.dat",
            "console.dat",
            "auxiliary/mesh.dat",
            "a.con",
            "my mesh.dat",
            ".hidden.dat",
            "café.dat",
        ] {
            validate_bundle_path(path).expect("a plain relative name stays valid");
        }
    }

    #[test]
    fn windows_forbidden_characters_in_bundle_paths_are_refused() {
        // Windows cannot create a file whose name contains < > : " | ? *
        // or a control character at all, so a bundle carrying one passed
        // validation here and then failed partway through extraction on
        // a Windows worker, leaving a partial case behind. (The colon
        // was already refused as an alternate data stream; the rest of
        // the set was not checked.) Refuse by name up front, in any
        // segment, before anything is written.
        for forbidden in ['<', '>', '"', '|', '?', '*'] {
            for path in [
                format!("mesh{forbidden}1.dat"),
                format!("data{forbidden}/mesh.dat"),
            ] {
                let err = validate_bundle_path(&path)
                    .expect_err("a Windows-forbidden character is refused, not extracted");
                let text = err.to_string();
                assert!(text.contains(&format!("`{path}`")), "must name path: {text}");
                assert!(
                    text.contains("Windows-forbidden"),
                    "must name reason class: {text}"
                );
            }
        }
        for control in ['\u{1}', '\u{1f}', '\u{7f}', '\t', '\n'] {
            let path = format!("mesh{control}1.dat");
            let err = validate_bundle_path(&path)
                .expect_err("a control character is refused, not extracted");
            assert!(
                err.to_string().contains("Windows-forbidden"),
                "must name reason class: {err}"
            );
        }

        // The refusal fires at resolve time, before extraction, even
        // with valid hashes and a valid first file.
        let bundle = bundle_with(vec![("mesh.dat", b"first"), ("bad?.dat", b"second")]);
        let err = resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES)
            .expect_err("a forbidden-character path is refused at resolve");
        assert!(
            err.to_string().contains("`bad?.dat`"),
            "must name the path: {err}"
        );

        // Controls: punctuation Windows does allow stays valid.
        for path in ["mesh-1_v2.dat", "data (1)/mesh+1.dat", "a,b;c=d.dat"] {
            validate_bundle_path(path).expect("a plain relative name stays valid");
        }
    }

    #[test]
    fn normalization_colliding_bundle_paths_are_refused() {
        // NFC and NFD spellings are distinct here and both hash-valid, but
        // on a normalization-insensitive filesystem (APFS) the worker's
        // second sequential write truncates the first, so one silently
        // overwrites the other while the hashes still verify.
        let refused: &[(&str, &str)] = &[
            ("caf\u{e9}.dat", "cafe\u{301}.dat"),
            ("caf\u{e9}/mesh.dat", "cafe\u{301}/mesh.dat"),
            ("CAF\u{c9}.dat", "cafe\u{301}.dat"),
            ("\u{ac00}.dat", "\u{1100}\u{1161}.dat"),
        ];
        for (first, second) in refused {
            let bundle = bundle_with(vec![(first, b"first"), (second, b"second")]);
            let err = resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES)
                .expect_err("normalization-colliding paths are refused, not overwritten");
            let text = err.to_string();
            assert!(
                text.contains(&format!("`{first}`")),
                "must name both: {text}"
            );
            assert!(
                text.contains(&format!("`{second}`")),
                "must name both: {text}"
            );
            assert!(text.contains("normalization-insensitive"), "{text}");
        }

        // Controls: a lone non-NFC path is not refused, and names that
        // merely lose an accent are distinct files.
        let bundle = bundle_with(vec![("cafe\u{301}.dat", b"only")]);
        let resolved =
            resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES).expect("a lone NFD path resolves");
        assert_eq!(resolved.files.len(), 1);
        let bundle = bundle_with(vec![("caf\u{e9}.dat", b"first"), ("cafe.dat", b"second")]);
        let resolved = resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES)
            .expect("accented and unaccented names are distinct");
        assert_eq!(resolved.files.len(), 2);
    }

    #[test]
    fn file_versus_directory_bundle_paths_are_refused() {
        // `a` as a file and `a/b` under it cannot both land on disk: the
        // worker writes sequentially, so whichever comes second fails
        // partway through extraction instead of the bundle refusing up
        // front. The aliasing spellings (case, normalization) collide the
        // same way on NTFS/APFS.
        let refused: &[(&str, &str)] = &[
            ("a", "a/b"),
            ("a/b", "a"),
            ("data", "data/mesh.dat"),
            ("A", "a/b"),
            ("caf\u{e9}", "cafe\u{301}/mesh.dat"),
        ];
        for (first, second) in refused {
            let bundle = bundle_with(vec![(first, b"first"), (second, b"second")]);
            let err = resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES)
                .expect_err("a file/directory pair is refused, not half-extracted");
            let text = err.to_string();
            assert!(
                text.contains(&format!("`{first}`")),
                "must name both: {text}"
            );
            assert!(
                text.contains(&format!("`{second}`")),
                "must name both: {text}"
            );
            assert!(text.contains("directory"), "{text}");
        }

        // Controls: sibling files, a shared directory, and a name that
        // merely shares a textual prefix all resolve.
        for files in [
            vec![("a/b", b"first".as_slice()), ("a/c", b"second".as_slice())],
            vec![("ab", b"first".as_slice()), ("a/b", b"second".as_slice())],
            vec![
                ("data.dat", b"first".as_slice()),
                ("data/mesh.dat", b"second".as_slice()),
            ],
        ] {
            let bundle = bundle_with(files);
            let resolved = resolve_bundle(&bundle, DEFAULT_MAX_BUNDLE_BYTES)
                .expect("non-aliasing paths resolve");
            assert_eq!(resolved.files.len(), 2);
        }
    }
}
