// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Interactive CAD/CAE Bracket Workbench panel (Milestone 40–50%).
//!
//! Thin `egui` frontend connecting Blackbird's real library modules on ONE
//! shared `CadDocument` with zero duplicated geometry, meshing, or solver logic:
//! - Interactive 2D sketcher (`crate::sketch_view::SketchViewState`)
//! - Sketch -> feature bridge (`blackbird_cad::sketch_feature`)
//! - Parametric L-bracket & feature tree (`blackbird_structures::workflow`)
//! - Persistent topology selection & rebinding (`crate::cad_workspace`, `blackbird_cad::topological_rebind`)
//! - Background cancellable execution (`crate::cad_jobs::CadJobHandle`)
//! - Mesh study configuration & convergence plots (`blackbird_structures::mesh_study`)
//! - Real saved results reader (`blackbird_structures::workflow::WorkflowResults`)
//! - Safe document save (validated temp file, then replacement that never
//!   destroys the only valid copy) + unsaved-change tracking + hash-based
//!   freshness

use std::collections::VecDeque;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use blackbird_cad::document::{CadDocument, CadOperation, FeatureState};
use blackbird_cad::document_kernel::{AnalysisFreshness, ExactRecomputeReport};
use blackbird_cad::picking::{pick_face, FacePick, PickRay};
use blackbird_cad::selection::SelectionKind;
use blackbird_cad::sketch_feature::add_sketch_extrude_feature;
use blackbird_cad::topological_rebind::RebuildNamingReport;
use blackbird_structures::mesh_study::{MeshStudyConfig, MeshStudyReport};
use blackbird_structures::workflow::{
    build_l_bracket_document_preview, LBracketParams, WorkflowResults,
};
use blackbird_structures::{summarize_element_stress, MeshQualityReport, StressSingularitySummary};
use sha2::{Digest, Sha256};

use crate::cad_jobs::{
    push_job_record, Admission, CadJobHandle, CadJobOutput, CadJobStage, JobKind,
    JobLimits, JobRecord, JobSnapshot, SharedJobRegistry, SnapshotFreshness,
};
use crate::cad_workspace::{
    AnalysisStatus, CadTopologySelectionState, SelectionResolveStatus, TopologyEntityKind,
};
use crate::camera::OrbitCamera;
use crate::design::{Density, Tokens};
use crate::sketch_view::SketchViewState;
use crate::styled_plot::{styled_line_plot, StyledPlotConfig};
use crate::ui_kit::{self, BadgeTone};


/// Materials library directory for CAD-panel jobs. The library lives at
/// the repository/install root as `materials/` (same default as the rest
/// of the GUI and the CLI), NOT `data/materials`. Resolve it from the
/// working directory and the executable location, walking up ancestors,
/// so launching the GUI from a subdirectory still finds it; fall back to
/// the plain `materials` default when no ancestor contains one.
fn default_materials_dir() -> PathBuf {
    let mut starts: Vec<PathBuf> = Vec::new();
    if let Ok(cwd) = std::env::current_dir() {
        starts.push(cwd);
    }
    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            starts.push(dir.to_path_buf());
        }
    }
    starts.push(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../.."));
    resolve_materials_dir(&starts)
}

fn resolve_materials_dir(starts: &[PathBuf]) -> PathBuf {
    for start in starts {
        for ancestor in start.ancestors() {
            let candidate = ancestor.join("materials");
            if candidate.is_dir() {
                return candidate;
            }
        }
    }
    PathBuf::from("materials")
}

/// Active tab inside the CAD/CAE Bracket Workbench.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CadPanelTab {
    Sketch,
    FeatureTree,
    Topology,
    Setup,
    MeshStudy,
    Results,
}

impl CadPanelTab {
    pub const ALL: [Self; 6] = [
        Self::Sketch,
        Self::FeatureTree,
        Self::Topology,
        Self::Setup,
        Self::MeshStudy,
        Self::Results,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Sketch => "Sketcher",
            Self::FeatureTree => "Feature Tree",
            Self::Topology => "Topology",
            Self::Setup => "Sim Setup",
            Self::MeshStudy => "Mesh Study",
            Self::Results => "Results",
        }
    }
}


/// Role of an engineering reference to a persistent named selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PreflightReferenceRole {
    Support,
    Load,
    FaceLoad,
}

impl PreflightReferenceRole {
    fn label(self) -> &'static str {
        match self {
            Self::Support => "support",
            Self::Load => "load",
            Self::FaceLoad => "face load",
        }
    }
}

/// One fail-closed preflight failure for a single engineering reference
/// (plan §5). Every variant names the offending reference; there is no
/// generic "invalid setup" outcome and no silent substitution.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PreflightReferenceError {
    EmptySelectionName { role: PreflightReferenceRole },
    MissingSelection { role: PreflightReferenceRole, name: String },
    DuplicateSelectionName { role: PreflightReferenceRole, name: String, count: usize },
    /// `Resolved` on paper but carrying no kernel entity: the selection has
    /// not actually resolved to anything (the model has no `Unresolved`
    /// status variant, so this is its unresolved state).
    UnresolvedSelection { role: PreflightReferenceRole, name: String },
    AmbiguousSelection { role: PreflightReferenceRole, name: String },
    LostSelection { role: PreflightReferenceRole, name: String },
    WrongEntityKind { role: PreflightReferenceRole, name: String, kind: TopologyEntityKind },
    WrongPart { role: PreflightReferenceRole, name: String, feature_id: String },
    MissingKernelEntity { role: PreflightReferenceRole, name: String, reason: String },
}

impl std::fmt::Display for PreflightReferenceError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        use PreflightReferenceError as E;
        match self {
            E::EmptySelectionName { role } => write!(
                f,
                "Analysis blocked: {} reference has an empty selection name; assign a named face selection.",
                role.label()
            ),
            E::MissingSelection { role, name } => write!(
                f,
                "Analysis blocked: {} `{name}` references a named selection that does not exist; assign it to a real face first.",
                role.label()
            ),
            E::DuplicateSelectionName { role, name, count } => write!(
                f,
                "Analysis blocked: {} `{name}` is ambiguous: {count} named selections share that name.",
                role.label()
            ),
            E::UnresolvedSelection { role, name } => write!(
                f,
                "Analysis blocked: {} `{name}` is unresolved: it carries no kernel entity.",
                role.label()
            ),
            E::AmbiguousSelection { role, name } => write!(
                f,
                "Analysis blocked: {} `{name}` is Ambiguous after recompute; reassign it to one face.",
                role.label()
            ),
            E::LostSelection { role, name } => write!(
                f,
                "Analysis blocked: {} `{name}` is Lost: its face no longer resolves after recompute.",
                role.label()
            ),
            E::WrongEntityKind { role, name, kind } => write!(
                f,
                "Analysis blocked: {} `{name}` references a {kind:?} selection; a Face selection is required.",
                role.label()
            ),
            E::WrongPart { role, name, feature_id } => write!(
                f,
                "Analysis blocked: {} `{name}` is anchored to feature `{feature_id}`, which does not belong to the active part.",
                role.label()
            ),
            E::MissingKernelEntity { role, name, reason } => write!(
                f,
                "Analysis blocked: {} `{name}` has no valid kernel entity: {reason}.",
                role.label()
            ),
        }
    }
}

/// A job admitted to the registry queue, waiting for its class slot.
/// The document clone and snapshot are captured at submission, so queued
/// work describes the document as submitted, not as later edited.
pub enum PendingJob {
    Analysis {
        snapshot: JobSnapshot,
        doc: CadDocument,
        materials_dir: Option<PathBuf>,
    },
    MeshStudy {
        snapshot: JobSnapshot,
        doc: CadDocument,
        config: MeshStudyConfig,
        materials_dir: Option<PathBuf>,
    },
    ExactRecompute {
        snapshot: JobSnapshot,
        doc: CadDocument,
    },
}

impl PendingJob {
    pub fn snapshot(&self) -> &JobSnapshot {
        match self {
            Self::Analysis { snapshot, .. }
            | Self::MeshStudy { snapshot, .. }
            | Self::ExactRecompute { snapshot, .. } => snapshot,
        }
    }
}

/// Complete, headless-testable state for the interactive CAD/CAE Bracket Workbench.
pub struct CadPanelState {
    pub tab: CadPanelTab,
    pub sketch: SketchViewState,
    pub l_bracket: LBracketParams,
    /// Last params that successfully built `doc`. A failed rebuild
    /// reverts `l_bracket` to these so panel state never silently
    /// diverges from the document while `is_dirty` stays clean.
    built_l_bracket: LBracketParams,
    pub doc: CadDocument,
    pub part_id: String,
    pub selected_feature_id: Option<String>,
    pub selection: CadTopologySelectionState,
    pub selection_filter: TopologyEntityKind,
    /// Exact-kernel recompute of the active part (plan 12H §7.2), the only
    /// geometry the pick viewport displays or picks against. `None` until
    /// `start_exact_recompute_job` completes; cleared by document mutation paths
    /// so stale triangles are never presented as current.
    pub exact_report: Option<ExactRecomputeReport>,
    /// `geometry_hash()` of the document at the moment `exact_report` was
    /// installed. A pick whose current document hash differs is refused
    /// as stale by name, covering mutations that bypass the panel paths.
    pub exact_report_geometry_hash: Option<String>,
    /// Camera for the exact-tessellation pick viewport (topology tab).
    pub pick_camera: OrbitCamera,
    /// Last successful viewport face pick, for the details readout.
    pub last_pick: Option<FacePick>,
    pub manual_entity_id: String,
    pub new_selection_name: String,
    /// Armed overwrite confirmation: (name, kind, kernel_id) of a refused
    /// `assign_selection_name` attempt. Repeating the identical attempt
    /// confirms; any other attempt re-arms or clears it.
    pub pending_selection_overwrite: Option<(String, TopologyEntityKind, String)>,
    pub mesh_study_cfg: MeshStudyConfig,
    pub mesh_study_report: Option<MeshStudyReport>,
    pub analysis_status: AnalysisStatus,
    pub active_job: Option<CadJobHandle>,
    pub pending_jobs: VecDeque<PendingJob>,
    /// The shell-shared admission registry (PR-36b): CAD jobs queue
    /// against every other heavy owner, not just this panel. The shell
    /// injects its one instance via `set_job_registry`.
    pub job_registry: SharedJobRegistry,
    pub job_limits: JobLimits,
    pub job_history: VecDeque<JobRecord>,
    pub mesh_study_status: AnalysisStatus,
    /// Bumped whenever the document identity changes (open/rebuild), so a
    /// job spawned under a previous document can never ingest as Current
    /// under the new one even if hashes coincidentally match.
    pub doc_generation: u64,
    pub last_job_stage: Option<CadJobStage>,
    pub loaded_results: Option<WorkflowResults>,
    /// §10.2 quality of the solved mesh embedded in `loaded_results`,
    /// computed once at ingest (never per frame) and cleared with it.
    pub loaded_mesh_quality: Option<MeshQualityReport>,
    /// §10.5 stress-singularity summary of the elemental von Mises
    /// field in `loaded_results`, computed once at ingest (never per
    /// frame) and cleared with it. `Err` keeps the labeller's refusal
    /// verbatim so the Results tab names it instead of guessing.
    pub loaded_stress_summary: Option<Result<StressSingularitySummary, String>>,
    /// §10.5 singular regions named from `loaded_results`' scene data
    /// at ingest (support/load junction edges etc.), with the
    /// UNAVAILABLE namings and reasons; cleared with the summary.
    pub loaded_singular_naming: Option<crate::cad_rows::SingularRegionNaming>,
    pub results_path_text: String,
    pub results_out_dir_text: String,
    pub doc_path_text: String,
    pub is_dirty: bool,
    pub last_message: String,
    pub last_error: Option<String>,
    pub preflight_issues: Vec<String>,
}

fn hash_bytes_hex(bytes: &[u8]) -> String {
    let mut h = Sha256::new();
    h.update(bytes);
    let digest = h.finalize();
    let mut out = String::with_capacity(digest.len() * 2);
    for b in digest {
        use std::fmt::Write;
        let _ = write!(&mut out, "{b:02x}");
    }
    out
}

/// §10.5 stress-singularity summary for loaded workflow results,
/// computed once at ingest, together with the singular regions
/// named from the results' own scene data (support/load junction
/// edges, point/element loads — see
/// `cad_rows::singular_region_naming`). The away-from-singular
/// maximum is computed against those named regions; namings the
/// data cannot support (re-entrant corners, persistent face names)
/// stay explicit UNAVAILABLE in the naming, never guessed.
fn stress_singularity_summary(
    results: &WorkflowResults,
) -> (
    crate::cad_rows::SingularRegionNaming,
    Result<StressSingularitySummary, String>,
) {
    let naming = crate::cad_rows::singular_region_naming(
        &results.scene,
        &results.face_bindings,
        results.provenance.as_ref(),
    );
    let values: Vec<(usize, f64)> = results
        .run
        .results
        .element_stresses
        .iter()
        .map(|e| (e.element_id, e.von_mises_pa))
        .collect();
    let summary = summarize_element_stress(&results.scene.mesh, &values, &naming.regions)
        .map_err(|e| e.to_string());
    (naming, summary)
}

/// Render pure `cad_rows` display rows with their severity tones.
fn draw_display_rows(ui: &mut egui::Ui, rows: &[crate::cad_rows::DisplayRow], t: &Tokens) {
    for r in rows {
        let color = match r.tone {
            crate::cad_rows::RowTone::Error => t.error,
            crate::cad_rows::RowTone::Warning => t.warning,
            crate::cad_rows::RowTone::Ok => t.success,
            crate::cad_rows::RowTone::Neutral => t.text_secondary,
        };
        ui.label(
            egui::RichText::new(format!("{}: {}", r.label, r.value))
                .small()
                .color(color),
        );
    }
}

/// D3 structures sync: when a completed exact recompute reports a
/// `body_hash` that differs from the body the recorded structural
/// analysis solved, that analysis no longer describes the current exact
/// geometry — mark it Stale by name instead of leaving it Current.
/// Same body leaves it Current; a missing body on either side cannot
/// confirm sameness and stales fail-closed, matching
/// `AnalysisProvenance::is_stale_for`. Returns whether it staled.
fn stale_analysis_if_exact_body_changed(
    status: &mut AnalysisStatus,
    recorded_body_hash: Option<&str>,
    exact_body_hash: Option<&str>,
) -> bool {
    if !matches!(status, AnalysisStatus::Current { .. })
        || recorded_body_hash == exact_body_hash
    {
        return false;
    }
    *status = AnalysisStatus::Stale {
        reason: format!(
            "exact_body_changed: exact recompute body_hash {} differs from the \
             body_hash {} the recorded analysis solved; results are stale, \
             re-run analysis against the current exact geometry",
            exact_body_hash.unwrap_or("none"),
            recorded_body_hash.unwrap_or("none"),
        ),
    };
    true
}

// ---------------------------------------------------------------------------
// Safe document save (plan 12H §6.1)
//
// Algorithm: serialize, write to a uniquely named temp file in the
// destination directory (`create_new`, so concurrent saves cannot collide),
// flush + `sync_all`, close, parse-validate the temp file with
// `CadDocument::load_json`, and only then replace the destination. The old
// destination is preserved until the new file is fully ready; on any failure
// the temp file is cleaned up and the previous document is untouched.
//
// Replacement: on Unix, `rename` within one directory atomically replaces
// the destination. On Windows `rename` cannot replace an existing file, so
// `replace_via_backup` moves the destination to a unique backup name first,
// renames the temp into place, restores the backup if that fails, and deletes
// the backup only after success. That sequence is NOT atomic and is never
// described as such; its guarantee is narrower and sufficient: no failure
// path destroys the only valid copy. The old code removed the destination
// and retried the rename, which could lose the previous document outright.
//
// Stale-backup policy: a `.bbdoc-backup-*` sibling exists only during the
// Windows replacement, or afterwards if the process died mid-sequence or
// backup cleanup/restore failed — in the failure cases the returned error
// names the backup path, and recovery is renaming it back over the
// destination. Backups are never auto-deleted by a later save: a leftover
// backup may be the sole valid copy, so only a human (or a successful
// replacement that created it) may remove one.

/// Stage at which a document save failed (plan §6.1 item 11).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SaveStage {
    Serialize,
    Prepare,
    Write,
    Flush,
    Validate,
    /// Only constructed by the Windows replacement sequence (and its tests).
    #[allow(dead_code)]
    Backup,
    Replace,
    /// Only constructed by the Windows replacement sequence (and its tests);
    /// temp-cleanup failures on other paths are appended to the stage error.
    #[allow(dead_code)]
    Cleanup,
}

impl SaveStage {
    fn label(self) -> &'static str {
        match self {
            SaveStage::Serialize => "serialize",
            SaveStage::Prepare => "prepare",
            SaveStage::Write => "write",
            SaveStage::Flush => "flush",
            SaveStage::Validate => "validate",
            SaveStage::Backup => "backup",
            SaveStage::Replace => "replace",
            SaveStage::Cleanup => "cleanup",
        }
    }
}

#[derive(Debug)]
struct SaveError {
    stage: SaveStage,
    message: String,
}

impl SaveError {
    fn new(stage: SaveStage, message: String) -> Self {
        Self { stage, message }
    }
}

impl std::fmt::Display for SaveError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "save failed during {} stage: {}",
            self.stage.label(),
            self.message
        )
    }
}

impl std::error::Error for SaveError {}

static SAVE_NAME_COUNTER: AtomicU64 = AtomicU64::new(0);

/// Unique sibling path for `path` (temp or backup). Uniqueness comes from
/// pid + a process-wide counter + a nanosecond timestamp; callers still use
/// `create_new`/existence checks so a collision can never overwrite a file.
fn unique_sibling_path(path: &Path, kind: &str) -> PathBuf {
    let counter = SAVE_NAME_COUNTER.fetch_add(1, Ordering::Relaxed);
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let file_name = path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| "document".to_string());
    let name = format!(
        ".{file_name}.bbdoc-{kind}-{}-{counter}-{nanos:x}",
        std::process::id()
    );
    match path.parent() {
        Some(parent) if !parent.as_os_str().is_empty() => parent.join(name),
        _ => PathBuf::from(name),
    }
}

/// Create the temp file with `create_new`, retrying on the (practically
/// impossible) name collision instead of truncating someone else's file.
fn create_unique_temp(path: &Path) -> Result<(PathBuf, std::fs::File), SaveError> {
    for _ in 0..128 {
        let tmp = unique_sibling_path(path, "tmp");
        match std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&tmp)
        {
            Ok(file) => return Ok((tmp, file)),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => {
                return Err(SaveError::new(
                    SaveStage::Prepare,
                    format!("create temp file '{}': {e}", tmp.display()),
                ))
            }
        }
    }
    Err(SaveError::new(
        SaveStage::Prepare,
        format!(
            "could not allocate a unique temp file beside '{}'",
            path.display()
        ),
    ))
}

/// Windows replacement sequence (see module comment above): never deletes
/// the sole valid copy. Compiled on all platforms under `test` so the
/// failure paths are exercised on Linux CI too; `rename` is injectable
/// solely so tests can force each step to fail.
#[cfg(any(windows, test))]
fn replace_via_backup(
    tmp: &Path,
    path: &Path,
    rename: &dyn Fn(&Path, &Path) -> std::io::Result<()>,
) -> Result<(), SaveError> {
    if std::fs::symlink_metadata(path).is_err() {
        // No existing destination: a plain rename cannot lose anything.
        return rename(tmp, path).map_err(|e| {
            SaveError::new(
                SaveStage::Replace,
                format!(
                    "rename temp '{}' to '{}': {e}",
                    tmp.display(),
                    path.display()
                ),
            )
        });
    }
    // Pick a backup name that does not exist yet, so the backup rename can
    // never overwrite an earlier (possibly sole-copy) backup.
    let mut backup = unique_sibling_path(path, "backup");
    for _ in 0..128 {
        if std::fs::symlink_metadata(&backup).is_err() {
            break;
        }
        backup = unique_sibling_path(path, "backup");
    }
    rename(path, &backup).map_err(|e| {
        SaveError::new(
            SaveStage::Backup,
            format!(
                "move current document '{}' to backup '{}': {e} (document untouched)",
                path.display(),
                backup.display()
            ),
        )
    })?;
    match rename(tmp, path) {
        Ok(()) => {
            std::fs::remove_file(&backup).map_err(|e| {
                SaveError::new(
                    SaveStage::Cleanup,
                    format!(
                        "document was saved to '{}', but deleting backup '{}' failed: {e}; \
                         the backup is a stale copy of the previous document and may be removed manually",
                        path.display(),
                        backup.display()
                    ),
                )
            })
        }
        Err(e) => match rename(&backup, path) {
            Ok(()) => Err(SaveError::new(
                SaveStage::Replace,
                format!(
                    "rename temp '{}' to '{}': {e} (previous document restored from backup)",
                    tmp.display(),
                    path.display()
                ),
            )),
            Err(restore_err) => Err(SaveError::new(
                SaveStage::Replace,
                format!(
                    "rename temp '{}' to '{}': {e}; restoring the previous document also \
                     failed ({restore_err}) — the previous document is preserved at backup \
                     '{}', rename it back to recover",
                    tmp.display(),
                    path.display(),
                    backup.display()
                ),
            )),
        },
    }
}

fn replace_destination(tmp: &Path, path: &Path) -> Result<(), SaveError> {
    #[cfg(windows)]
    {
        replace_via_backup(tmp, path, &|from, to| std::fs::rename(from, to))
    }
    #[cfg(not(windows))]
    {
        // Same-directory rename atomically replaces the destination on Unix.
        std::fs::rename(tmp, path).map_err(|e| {
            SaveError::new(
                SaveStage::Replace,
                format!(
                    "rename temp '{}' over '{}': {e} (previous document untouched)",
                    tmp.display(),
                    path.display()
                ),
            )
        })
    }
}

/// Write `json` to a validated temp file beside `path`, then replace `path`.
/// Split from serialization so tests can drive the real write/validate/
/// replace path with deliberately invalid content.
fn write_validated_document_file(path: &Path, json: &str) -> Result<(), SaveError> {
    if path.file_name().is_none() {
        return Err(SaveError::new(
            SaveStage::Prepare,
            format!("destination '{}' has no file name", path.display()),
        ));
    }
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|e| {
                SaveError::new(
                    SaveStage::Prepare,
                    format!("create destination directory '{}': {e}", parent.display()),
                )
            })?;
        }
    }
    let (tmp, mut file) = create_unique_temp(path)?;
    let result = (|| -> Result<(), SaveError> {
        file.write_all(json.as_bytes()).map_err(|e| {
            SaveError::new(
                SaveStage::Write,
                format!("write temp file '{}': {e}", tmp.display()),
            )
        })?;
        file.flush().map_err(|e| {
            SaveError::new(
                SaveStage::Flush,
                format!("flush temp file '{}': {e}", tmp.display()),
            )
        })?;
        file.sync_all().map_err(|e| {
            SaveError::new(
                SaveStage::Flush,
                format!("sync temp file '{}': {e}", tmp.display()),
            )
        })?;
        drop(file);
        // Parse-validate what is actually on disk before it may replace the
        // previous document.
        let raw = std::fs::read_to_string(&tmp).map_err(|e| {
            SaveError::new(
                SaveStage::Validate,
                format!("read back temp file '{}': {e}", tmp.display()),
            )
        })?;
        CadDocument::load_json(&raw).map_err(|e| {
            SaveError::new(
                SaveStage::Validate,
                format!(
                    "temp file '{}' does not parse as a valid document: {e} \
                     (previous document untouched)",
                    tmp.display()
                ),
            )
        })?;
        replace_destination(&tmp, path)
    })();
    if let Err(mut err) = result {
        // Best-effort temp cleanup; a cleanup failure is reported in the
        // message but never masks the original stage error. The temp file
        // may already be gone (e.g. renamed into place before a backup
        // cleanup failure), which is not an error.
        match std::fs::remove_file(&tmp) {
            Ok(()) => {}
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Err(e) => {
                err.message = format!(
                    "{}; also failed to clean up temp file '{}': {e}",
                    err.message,
                    tmp.display()
                );
            }
        }
        return Err(err);
    }
    Ok(())
}

fn save_document_file(doc: &CadDocument, path: &Path) -> Result<(), SaveError> {
    let json = doc
        .save_json()
        .map_err(|e| SaveError::new(SaveStage::Serialize, format!("serialize document: {e}")))?;
    write_validated_document_file(path, &json)
}

/// Recover the parametric L-bracket slider state from a loaded document.
///
/// `LBracketParams` itself is panel state and is not persisted, but every
/// dimension slider is encoded in the document `build_l_bracket_document_preview`
/// writes: the L-profile extrude polygon/depth, the mounting holes, and the
/// engineering material/mesh/load. Without this resync, Open Doc left the
/// sliders showing the previous in-memory bracket (e.g. 200 mm) over a
/// CURRENT 80 mm document. Returns `None` for documents that are not that
/// exact parametric shape, leaving panel state untouched rather than guessing.
/// A single mounting hole does not encode edge clearance (it sits centred),
/// so that one value is retained from the panel, clamped to stay valid.
fn l_bracket_params_from_document(
    doc: &CadDocument,
    fallback: &LBracketParams,
) -> Option<LBracketParams> {
    if doc.name != "l-bracket-parametric" {
        return None;
    }
    let part = doc.parts.first()?;
    let mut profile: Option<(&Vec<[f64; 2]>, f64)> = None;
    let mut holes: Vec<([f64; 2], f64)> = Vec::new();
    for feature in &part.features {
        match &feature.op {
            CadOperation::Extrude {
                polygon_xy,
                depth_m,
                symmetric: false,
            } if profile.is_none() => profile = Some((polygon_xy, *depth_m)),
            CadOperation::HoleAt {
                center_xy_m,
                diameter_m,
                ..
            } => holes.push((*center_xy_m, *diameter_m)),
            _ => return None,
        }
    }
    let (polygon, base_width_m) = profile?;
    if polygon.len() != 6 || holes.is_empty() {
        return None;
    }
    let [p0, p1, p2, p3, p4, p5] = polygon.as_slice() else {
        return None;
    };
    // Exact L-profile shape written by `LBracketParams::profile_xy`.
    let close = |a: f64, b: f64| (a - b).abs() <= 1e-12;
    if !close(p0[0], 0.0)
        || !close(p0[1], 0.0)
        || !close(p1[1], 0.0)
        || !close(p2[0], p1[0])
        || !close(p3[1], p2[1])
        || !close(p4[0], p3[0])
        || !close(p5[0], 0.0)
        || !close(p5[1], p4[1])
    {
        return None;
    }
    let hole_diameter_m = holes[0].1;
    if holes.iter().any(|(_, d)| !close(*d, hole_diameter_m)) {
        return None;
    }
    let edge_clearance_m = if holes.len() > 1 {
        holes
            .iter()
            .map(|(center, _)| center[1])
            .fold(f64::INFINITY, f64::min)
    } else {
        fallback
            .edge_clearance_m
            .min((base_width_m - hole_diameter_m) * 0.5)
    };
    let mut params = LBracketParams {
        base_length_m: p1[0],
        base_width_m,
        base_thickness_m: p2[1],
        wall_height_m: p4[1],
        wall_thickness_m: p3[0],
        hole_diameter_m,
        hole_count: holes.len(),
        edge_clearance_m,
        material: fallback.material.clone(),
        mesh_size_m: fallback.mesh_size_m,
        load_magnitude_n: fallback.load_magnitude_n,
    };
    if let Some(engineering) = &doc.engineering {
        if let Some(material) = &engineering.material {
            params.material = material.clone();
        }
        if let Some(mesh) = &engineering.mesh {
            params.mesh_size_m = mesh.global_size_m;
        }
        if let Some(structural) = &engineering.structural {
            params.load_magnitude_n = structural.force_magnitude_n;
        }
    }
    params.validate().ok()?;
    Some(params)
}

impl Default for CadPanelState {
    fn default() -> Self {
        Self::new()
    }
}

impl CadPanelState {
    pub fn new() -> Self {
        let params = LBracketParams::default();
        let model = build_l_bracket_document_preview(&params)
            .expect("default LBracketParams must always be valid");

        // Do NOT fabricate fake resolved viewport selections (`F0`/`F1`).
        // Named selections start empty until the user selects real topology
        // entities or loads a document with persisted topological names.
        let selection = CadTopologySelectionState::default();

        Self {
            tab: CadPanelTab::FeatureTree,
            sketch: SketchViewState::new(),
            built_l_bracket: params.clone(),
            l_bracket: params,
            doc: model.document,
            part_id: model.part_id,
            selected_feature_id: None,
            selection,
            selection_filter: TopologyEntityKind::Face,
            exact_report: None,
            exact_report_geometry_hash: None,
            pick_camera: OrbitCamera::default(),
            last_pick: None,
            manual_entity_id: String::new(),
            new_selection_name: "FixedSupport_01".to_string(),
            pending_selection_overwrite: None,
            mesh_study_cfg: MeshStudyConfig::default(),
            mesh_study_report: None,
            analysis_status: AnalysisStatus::NoAnalysis,
            active_job: None,
            pending_jobs: VecDeque::new(),
            job_registry: SharedJobRegistry::default(),
            job_limits: JobLimits::default(),
            job_history: VecDeque::new(),
            mesh_study_status: AnalysisStatus::NoAnalysis,
            doc_generation: 0,
            last_job_stage: None,
            loaded_results: None,
            loaded_mesh_quality: None,
            loaded_stress_summary: None,
            loaded_singular_naming: None,
            results_path_text: "target/structural/l_bracket/results.json".to_string(),
            results_out_dir_text: "target/structural/l_bracket".to_string(),
            doc_path_text: "examples/structural/l_bracket/saved_bracket.bbdoc.json".to_string(),
            is_dirty: false,
            last_message: "Loaded parametric L-bracket document (preview mode — run exact kernel for B-rep).".to_string(),
            last_error: None,
            preflight_issues: Vec::new(),
        }
    }

    /// Adopts the shell's one job registry. Called once at shell
    /// construction, before any job is submitted.
    pub fn set_job_registry(&mut self, registry: SharedJobRegistry) {
        self.job_registry = registry;
    }

    pub fn geometry_hash(&self) -> String {
        // Parts alone missed sketch edits: the editor profile is the
        // source a sketch-linked feature re-derives from (§8.6), so an
        // edited-but-unsynced sketch must stale the exact report and any
        // analysis exactly like a feature edit does.
        hash_bytes_hex(
            &serde_json::to_vec(&(&self.doc.parts, &self.sketch.editor.profile))
                .unwrap_or_default(),
        )
    }

    pub fn setup_hash(&self) -> String {
        // `engineering.last_analysis` is result provenance, not setup
        // input: installing a solved record must not change the setup hash
        // (which made a freshly solved analysis go STALE immediately).
        // Normalise it the same way `AnalysisRecord::document_hash_for` does.
        let mut engineering = self.doc.engineering.clone();
        if let Some(engineer) = &mut engineering {
            engineer.last_analysis = None;
        }
        hash_bytes_hex(&serde_json::to_vec(&engineering).unwrap_or_default())
    }

    pub fn mesh_study_config_hash(&self) -> String {
        hash_bytes_hex(&serde_json::to_vec(&self.mesh_study_cfg).unwrap_or_default())
    }

    fn hash_basis(&self) -> String {
        format!(
            "panel-geometry(parts+sketch-profile)/setup(engineering) gen={}",
            self.doc_generation
        )
    }

    /// Captures the spawn-time snapshot a job will be judged against.
    fn capture_snapshot(&self, kind: JobKind) -> JobSnapshot {
        let config_hash = match kind {
            JobKind::MeshStudy => Some(self.mesh_study_config_hash()),
            _ => None,
        };
        JobSnapshot::capture(
            kind,
            self.part_id.clone(),
            self.geometry_hash(),
            self.setup_hash(),
            config_hash,
            self.hash_basis(),
            PathBuf::from(self.results_out_dir_text.trim()),
        )
    }

    fn snapshot_freshness(&self, snapshot: &JobSnapshot) -> SnapshotFreshness {
        if snapshot.hash_basis != self.hash_basis() {
            return SnapshotFreshness::Stale {
                reason: format!(
                    "Document changed while job {} was running; results describe                      the previous document, not the current one.",
                    snapshot.id
                ),
            };
        }
        let config_hash = self.mesh_study_config_hash();
        snapshot.freshness_against(
            &self.geometry_hash(),
            &self.setup_hash(),
            Some(&config_hash),
        )
    }

    /// Re-check hashes and mark any previous analysis stale if geometry or setup changed.
    pub fn refresh_staleness(&mut self) {
        let g = self.geometry_hash();
        let s = self.setup_hash();
        self.analysis_status.invalidate_if_changed(&g, &s);
    }

    /// Installs an exact recompute report as the pickable geometry,
    /// stamping it with the current document geometry hash and framing
    /// the pick camera on its tessellation bounds.
    ///
    /// Production rebind caller (PLAN_55 rank 4): installing a report first
    /// rebinds persistent face/edge anchors against its kernel topology
    /// and applies the outcome to named selections, so Ambiguous/Lost
    /// (including bijection violations) surface as selection status and
    /// block preflight instead of silently keeping stale kernel ids.
    /// Returns the naming report, or `None` when rebinding refused (no
    /// topology / wrong part / duplicate kernel ids) — anchors are then
    /// unchanged and the refusal is in `last_error`. A rebound anchor
    /// dirties the document so the refreshed geometry is saved.
    pub fn install_exact_report(
        &mut self,
        report: ExactRecomputeReport,
    ) -> Option<RebuildNamingReport> {
        let naming = match self.doc.rebind_names_from_exact_report(&report) {
            Ok(naming) => {
                self.selection
                    .apply_rebind_resolutions(&naming.resolutions, &naming.edge_resolutions);
                if naming.rebound + naming.edge_rebound > 0 {
                    self.is_dirty = true;
                }
                Some(naming)
            }
            Err(e) => {
                self.last_error = Some(format!("topological_rebind_refused: {e}"));
                None
            }
        };
        if let Some(shape) = &report.shape {
            let mut min = [f64::INFINITY; 3];
            let mut max = [f64::NEG_INFINITY; 3];
            let mut finite = !shape.positions_m.is_empty();
            for position in &shape.positions_m {
                for axis in 0..3 {
                    finite &= position[axis].is_finite();
                    min[axis] = min[axis].min(position[axis]);
                    max[axis] = max[axis].max(position[axis]);
                }
            }
            // Non-finite positions are left for picking to refuse by name
            // (`picking_invalid_tessellation`); framing just skips them.
            if finite {
                self.pick_camera.frame_bounds(
                    glam::Vec3::new(min[0] as f32, min[1] as f32, min[2] as f32),
                    glam::Vec3::new(max[0] as f32, max[1] as f32, max[2] as f32),
                );
            }
        }
        // Dependent structural results sync (D3): if the recorded
        // analysis solved a different exact body than this report, it is
        // stale now — never leave it Current against new geometry.
        if let Some(provenance) = self
            .loaded_results
            .as_ref()
            .and_then(|results| results.provenance.as_ref())
            .filter(|provenance| provenance.part_id == report.part_id)
        {
            let recorded = provenance.body_hash.clone();
            stale_analysis_if_exact_body_changed(
                &mut self.analysis_status,
                recorded.as_deref(),
                report.body_hash.as_deref(),
            );
        }
        self.exact_report_geometry_hash = Some(self.geometry_hash());
        self.exact_report = Some(report);
        self.last_pick = None;
        naming
    }

    /// Drops the exact report after a document mutation: its triangles
    /// describe geometry that may no longer exist. Named selections are
    /// kept; their resolution is the rebinding/preflight machinery's job,
    /// not silently rewritten here.
    pub fn invalidate_exact_report(&mut self) {
        self.exact_report = None;
        self.exact_report_geometry_hash = None;
        self.last_pick = None;
    }

    /// Starts exact recompute of the active part as a background job
    /// (D3): kernel discovery and `recompute_exact` run on a worker
    /// thread under a spawn-time snapshot, admitted through the shell
    /// registry as HeavyExternal work — queued FIFO behind a running
    /// analysis/mesh study instead of blocking the UI thread or
    /// refusing. Completion is ingested by `poll_active_job`: a report
    /// whose snapshot still matches installs (rebinding selections and
    /// staling dependent results on a body change); a report made stale
    /// by an edit during the run is discarded by name. A missing kernel
    /// surfaces as the named `exact_kernel_unavailable` job failure,
    /// never a silent mock.
    pub fn start_exact_recompute_job(&mut self) -> Result<(), String> {
        // §8.6: an edited sketch must reach its linked feature before
        // the kernel sees the document. Sync the editor sketch into the
        // document (marks linked features stale on change), re-derive
        // linked operations, and refuse by name if the sketch no longer
        // derives a valid feature — the last valid operation and the
        // previous exact report are preserved, never silently extruded.
        self.sync_active_sketch_into_document();
        if let Err(e) = self.doc.sync_linked_sketch_features(&self.part_id) {
            self.refresh_staleness();
            let msg = format!("sketch_sync_failed: {e}");
            self.last_error = Some(msg.clone());
            return Err(msg);
        }
        self.refresh_staleness();
        let snapshot = self.capture_snapshot(JobKind::ExactRecompute);
        self.submit_job(PendingJob::ExactRecompute {
            snapshot,
            doc: self.doc.clone(),
        })
    }

    /// Installs a completed exact report and mirrors the outcome into
    /// `last_message`/`last_error`: backend, face count, picking
    /// provenance, and any Ambiguous/Lost named selections blocking
    /// analysis until re-picked.
    fn finish_exact_install(&mut self, report: ExactRecomputeReport) {
        // The exact kernel evaluated the current document: active
        // features are current again (§8.2 step 7).
        let _ = self.doc.record_external_recompute_success(&self.part_id);
        let backend = report.backend.clone();
        let face_count = report.topology.as_ref().map_or(0, |t| t.faces.len());
        let provenance = if report.tessellation_provenance.is_some() {
            "triangle-to-face provenance available; click a face to pick it"
        } else {
            "picking_provenance_unavailable: kernel reported no triangle-to-face \
             provenance; triangles are shown but face identity will not be guessed"
        };
        let naming = self.install_exact_report(report);
        let blocking = naming
            .as_ref()
            .map(|n| n.blocking_names())
            .unwrap_or_default();
        if blocking.is_empty() {
            // Preserve a rebind refusal recorded by install; only clear the
            // error when names actually rebound cleanly.
            if naming.is_some() {
                self.last_error = None;
            }
            self.last_message = format!(
                "Exact recompute complete via {backend}: {face_count} kernel faces; {provenance}."
            );
        } else {
            self.last_error = Some(format!(
                "topological_names_blocking: {} named selection(s) Ambiguous/Lost after recompute ({}); analysis is blocked until re-picked, no face is guessed",
                blocking.len(),
                blocking.join(", ")
            ));
            self.last_message = format!(
                "Exact recompute complete via {backend}: {face_count} kernel faces; {provenance}. {} named selection(s) need re-picking.",
                blocking.len()
            );
        }
    }

    /// Manual kernel-ID entry (Topology tab "Select"), fail-closed: the
    /// typed ID is validated against the installed exact-recompute
    /// topology before it can become the active selection, so a typed,
    /// nonexistent entity can never be named `Resolved` and trusted by
    /// preflight. Face IDs accept `F7` or `7`, edge IDs `E3` or `3`
    /// (canonicalised to the pick/rebind spelling); vertex/body refuse by
    /// name because the kernel topology reports no vertex/body IDs to
    /// validate against. No exact report, a stale report, or a report
    /// without topology all refuse. A refusal leaves the selection
    /// unchanged and mirrors the reason into `last_error`.
    pub fn select_manual_entity(&mut self) -> Result<String, String> {
        let refuse = |panel: &mut Self, msg: String| {
            panel.last_error = Some(msg.clone());
            Err(msg)
        };
        let raw = self.manual_entity_id.trim().to_string();
        if raw.is_empty() {
            return refuse(
                self,
                "topology_manual_id_empty: enter a kernel face/edge ID (e.g. F7) \
                 from the exact-recompute topology"
                    .to_string(),
            );
        }
        let (prefix, kind_label) = match self.selection_filter {
            TopologyEntityKind::Face => ('F', "face"),
            TopologyEntityKind::Edge => ('E', "edge"),
            TopologyEntityKind::Vertex | TopologyEntityKind::Body => {
                return refuse(
                    self,
                    format!(
                        "topology_manual_unsupported_kind: manual {:?} entry is \
                         refused — the exact kernel topology reports face/edge IDs \
                         only, so a typed {:?} ID cannot be verified to exist",
                        self.selection_filter, self.selection_filter
                    ),
                );
            }
        };
        let digits = raw
            .strip_prefix(prefix)
            .or_else(|| raw.strip_prefix(prefix.to_ascii_lowercase()))
            .unwrap_or(&raw);
        let Ok(kernel_id) = digits.parse::<usize>() else {
            return refuse(
                self,
                format!(
                    "topology_manual_id_malformed: '{raw}' is not a kernel {kind_label} \
                     ID; use {prefix}<number> as reported by exact recompute (e.g. {prefix}7)"
                ),
            );
        };
        let Some(report) = &self.exact_report else {
            return refuse(
                self,
                "topology_manual_exact_report_unavailable: no exact recompute \
                 installed; run exact recompute before entering a kernel ID \
                 (an unverified ID will not be selected)"
                    .to_string(),
            );
        };
        let current_hash = self.geometry_hash();
        if self.exact_report_geometry_hash.as_deref() != Some(current_hash.as_str()) {
            return refuse(
                self,
                format!(
                    "topology_manual_stale_revision: document geometry changed since \
                     exact recompute (report geometry hash {}, current {}); run exact \
                     recompute again before entering a kernel ID",
                    self.exact_report_geometry_hash.as_deref().unwrap_or("none"),
                    current_hash
                ),
            );
        }
        let Some(topology) = &report.topology else {
            return refuse(
                self,
                "topology_manual_topology_unavailable: exact report carries no \
                 kernel topology to validate the ID against; manual entry refuses \
                 rather than guessing"
                    .to_string(),
            );
        };
        let (exists, reported) = match self.selection_filter {
            TopologyEntityKind::Face => (
                topology.faces.iter().any(|f| f.kernel_id == kernel_id),
                topology.faces.len(),
            ),
            TopologyEntityKind::Edge => (
                topology.edges.iter().any(|e| e.kernel_id == kernel_id),
                topology.edges.len(),
            ),
            TopologyEntityKind::Vertex | TopologyEntityKind::Body => unreachable!(),
        };
        if !exists {
            return refuse(
                self,
                format!(
                    "topology_manual_id_not_found: kernel {kind_label} {prefix}{kernel_id} \
                     does not exist in the exact-recompute topology ({reported} \
                     {kind_label}(s) reported); nothing was selected"
                ),
            );
        }
        let canonical = format!("{prefix}{kernel_id}");
        self.selection
            .select(self.selection_filter, canonical.clone(), false);
        self.pending_selection_overwrite = None;
        self.last_error = None;
        self.last_message = format!(
            "Selected {:?} '{canonical}' (verified against exact-recompute topology).",
            self.selection_filter
        );
        Ok(canonical)
    }

    /// "Assign to Selected" with explicit overwrite confirmation: the
    /// first attempt to reuse a name already `Resolved` to a different
    /// entity refuses and arms confirmation; repeating the identical
    /// attempt confirms the overwrite. Any other outcome clears the arm.
    pub fn assign_selection_name(&mut self) -> Result<(), String> {
        let name = self.new_selection_name.trim().to_string();
        let attempt = self
            .selection
            .active_items
            .first()
            .map(|(kind, id)| (name.clone(), *kind, id.clone()));
        if attempt.is_some() && self.pending_selection_overwrite == attempt {
            self.pending_selection_overwrite = None;
            return match self.selection.assign_name_confirmed(&name) {
                Ok(()) => {
                    self.last_error = None;
                    self.last_message =
                        format!("Assigned persistent name '{name}' (overwrite confirmed).");
                    Ok(())
                }
                Err(e) => {
                    self.last_error = Some(e.clone());
                    Err(e)
                }
            };
        }
        match self.selection.assign_name(&name) {
            Ok(()) => {
                self.pending_selection_overwrite = None;
                self.last_error = None;
                self.last_message = format!("Assigned persistent name '{name}'.");
                Ok(())
            }
            Err(e) => {
                self.pending_selection_overwrite = if e.starts_with("selection_name_overwrite_refused")
                {
                    attempt
                } else {
                    None
                };
                let e = if self.pending_selection_overwrite.is_some() {
                    format!("{e}. Click Assign again to confirm.")
                } else {
                    e
                };
                self.last_error = Some(e.clone());
                Err(e)
            }
        }
    }

    /// Headless core of a pick-viewport click (plan 12H §7.2): normalized
    /// viewport coordinates `u, v` in `[0, 1]`, viewport `aspect`
    /// (width/height), `multi` for Ctrl/Cmd-click additive selection.
    /// Returns the resolved pick, `Ok(None)` for a clean miss (which
    /// clears the active selection unless `multi`), or a named refusal
    /// that leaves the selection unchanged. Outcomes are mirrored into
    /// `last_message`/`last_error` for the panel readout.
    pub fn pick_at_uv(
        &mut self,
        u: f32,
        v: f32,
        aspect: f32,
        multi: bool,
    ) -> Result<Option<FacePick>, String> {
        let refuse = |panel: &mut Self, msg: String| {
            panel.last_error = Some(msg.clone());
            Err(msg)
        };
        if !u.is_finite()
            || !v.is_finite()
            || !(0.0..=1.0).contains(&u)
            || !(0.0..=1.0).contains(&v)
        {
            return refuse(
                self,
                format!("picking_invalid_uv: click ({u}, {v}) is outside the viewport"),
            );
        }
        if !aspect.is_finite() || aspect <= 0.0 {
            return refuse(
                self,
                format!("picking_invalid_aspect: viewport aspect {aspect} is not positive"),
            );
        }
        let Some(report) = &self.exact_report else {
            return refuse(
                self,
                "picking_exact_report_unavailable: no exact recompute installed; \
                 run exact recompute before picking faces (preview geometry is not pickable)"
                    .to_string(),
            );
        };
        // Staleness is checked against the document the report was made
        // from, so a mutation that bypassed the panel paths (which clear
        // the report) still cannot pick a face of newer geometry. A
        // missing stamp is unverifiable and refuses the same way.
        let current_hash = self.geometry_hash();
        if self.exact_report_geometry_hash.as_deref() != Some(current_hash.as_str()) {
            return refuse(
                self,
                format!(
                    "picking_stale_revision: document geometry changed since exact \
                     recompute (report geometry hash {}, current {}); run exact \
                     recompute again before picking",
                    self.exact_report_geometry_hash.as_deref().unwrap_or("none"),
                    current_hash
                ),
            );
        }
        let Some(tessellation) = report.pickable_tessellation() else {
            return refuse(
                self,
                "picking_tessellation_unavailable: exact report carries no shape or \
                 body_hash revision stamp; face picking is unavailable"
                    .to_string(),
            );
        };
        let revision = tessellation.geometry_revision.clone();
        let (origin, direction) = self.pick_camera.ray_from_uv(u, v, aspect);
        let ray = match PickRay::new(
            [origin.x as f64, origin.y as f64, origin.z as f64],
            [direction.x as f64, direction.y as f64, direction.z as f64],
        ) {
            Ok(ray) => ray,
            Err(e) => return refuse(self, e.to_string()),
        };
        let kind = match self.selection_filter {
            TopologyEntityKind::Face => SelectionKind::Face,
            TopologyEntityKind::Edge => SelectionKind::Edge,
            TopologyEntityKind::Vertex => SelectionKind::Vertex,
            TopologyEntityKind::Body => SelectionKind::Body,
        };
        match pick_face(&tessellation, &self.part_id.clone(), &revision, &ray, kind) {
            Ok(Some(pick)) => {
                self.selection.apply_face_pick(&pick, multi);
                self.last_error = None;
                self.last_message = format!(
                    "Picked face {} (kernel face {}) at {:.4} m; Ctrl/Cmd-click adds, \
                     plain click replaces, miss clears.",
                    pick.kernel_id, pick.kernel_face_id, pick.distance_m
                );
                self.last_pick = Some(pick.clone());
                Ok(Some(pick))
            }
            Ok(None) => {
                if !multi {
                    self.selection.clear();
                    self.last_pick = None;
                }
                self.last_error = None;
                self.last_message = if multi {
                    "Pick missed; additive selection kept.".to_string()
                } else {
                    "Pick missed; active selection cleared.".to_string()
                };
                Ok(None)
            }
            Err(e) => refuse(self, e.to_string()),
        }
    }

    /// Details readout for the last picked face from the exact report's
    /// kernel topology. `None` before any pick; a pick whose face is
    /// absent from the topology says so explicitly instead of inventing
    /// numbers.
    pub fn picked_face_summary(&self) -> Option<String> {
        let pick = self.last_pick.as_ref()?;
        let face = self
            .exact_report
            .as_ref()
            .and_then(|report| report.topology.as_ref())
            .and_then(|topology| {
                topology
                    .faces
                    .iter()
                    .find(|face| face.kernel_id == pick.kernel_face_id)
            });
        Some(match face {
            Some(face) => format!(
                "Face {} (kernel face {}, {}): area {:.6} m², centroid \
                 ({:.4}, {:.4}, {:.4}) m, normal ({:.3}, {:.3}, {:.3})",
                pick.kernel_id,
                face.kernel_id,
                face.surface_type,
                face.area_m2,
                face.centroid_m[0],
                face.centroid_m[1],
                face.centroid_m[2],
                face.normal[0],
                face.normal[1],
                face.normal[2]
            ),
            None => format!(
                "Face {} (kernel face {}): topology details unavailable \
                 (exact report carries no matching kernel face)",
                pick.kernel_id, pick.kernel_face_id
            ),
        })
    }

    /// Poll any running background analysis or mesh-study job and ingest its output.
    /// Poll any running background job and ingest its output against the
    /// spawn-time snapshot: equal hashes ingest Current, moved hashes
    /// ingest retained-but-Stale naming the axis. Failed/Cancelled never
    /// overwrite retained freshness. Promotes queued jobs FIFO.
    pub fn poll_active_job(&mut self) {
        if self.active_job.is_none() {
            // A queued CAD job may have been promoted by another owner
            // freeing the HeavyExternal slot; spawn it on poll so
            // poll-while-closed keeps the queue moving.
            if let Some(index) = self
                .pending_jobs
                .iter()
                .position(|pending| self.job_registry.is_running(pending.snapshot().id))
            {
                if let Some(pending) = self.pending_jobs.remove(index) {
                    self.spawn_pending(pending);
                }
            }
            return;
        }
        let Some(job) = self.active_job.as_ref() else {
            return;
        };
        let stage = job.stage();
        self.last_job_stage = Some(stage.clone());
        if !stage.is_finished() {
            return;
        }
        let snapshot = job.snapshot().clone();
        let output = job.take_output();
        self.active_job = None;
        let promoted = self.job_registry.finish(snapshot.id);
        match (stage, output) {
            (
                CadJobStage::Completed,
                Some(CadJobOutput::Analysis {
                    snapshot: out_snapshot,
                    results_path,
                    results,
                    record,
                }),
            ) => {
                self.results_path_text = results_path.display().to_string();
                self.loaded_mesh_quality = Some(results.scene.mesh.quality_report());
                let (naming, summary) = stress_singularity_summary(&results);
                self.loaded_singular_naming = Some(naming);
                self.loaded_stress_summary = Some(summary);
                self.loaded_results = Some(*results);
                // Install the record the worker's workflow wrote into the
                // panel's document so provenance persists; setup_hash is
                // last_analysis-normalised and stays stable.
                if let Some(record) = record {
                    if let Some(engineering) = self.doc.engineering.as_mut() {
                        engineering.last_analysis = Some(*record);
                        self.is_dirty = true;
                    }
                }
                match self.snapshot_freshness(&out_snapshot) {
                    SnapshotFreshness::Current => {
                        self.analysis_status = AnalysisStatus::Current {
                            geometry_hash: out_snapshot.geometry_hash.clone(),
                            setup_hash: out_snapshot.setup_hash.clone(),
                        };
                        self.last_message = format!(
                            "Analysis job {} completed. Loaded results from '{}'.",
                            out_snapshot.id, self.results_path_text
                        );
                    }
                    SnapshotFreshness::Stale { reason } => {
                        self.analysis_status = AnalysisStatus::Stale {
                            reason: reason.clone(),
                        };
                        self.last_message = format!(
                            "Analysis job {} completed but is stale: {reason}",
                            out_snapshot.id
                        );
                    }
                }
                self.last_error = None;
                self.tab = CadPanelTab::Results;
                self.record_job(&out_snapshot, "completed", None);
            }
            (
                CadJobStage::Completed,
                Some(CadJobOutput::MeshStudy {
                    snapshot: out_snapshot,
                    report,
                }),
            ) => {
                self.mesh_study_report = Some(*report);
                match self.snapshot_freshness(&out_snapshot) {
                    SnapshotFreshness::Current => {
                        self.mesh_study_status = AnalysisStatus::Current {
                            geometry_hash: out_snapshot.geometry_hash.clone(),
                            setup_hash: out_snapshot.setup_hash.clone(),
                        };
                        self.last_message =
                            format!("Mesh study job {} completed.", out_snapshot.id);
                    }
                    SnapshotFreshness::Stale { reason } => {
                        self.mesh_study_status = AnalysisStatus::Stale {
                            reason: reason.clone(),
                        };
                        self.last_message = format!(
                            "Mesh study job {} completed but is stale: {reason}",
                            out_snapshot.id
                        );
                    }
                }
                self.last_error = None;
                self.tab = CadPanelTab::MeshStudy;
                self.record_job(&out_snapshot, "completed", None);
            }
            (
                CadJobStage::Completed,
                Some(CadJobOutput::ExactRecompute {
                    snapshot: out_snapshot,
                    report,
                }),
            ) => {
                match self.snapshot_freshness(&out_snapshot) {
                    SnapshotFreshness::Current => {
                        self.finish_exact_install(*report);
                        self.record_job(&out_snapshot, "completed", None);
                    }
                    SnapshotFreshness::Stale { reason } => {
                        // Never install geometry/selections from a
                        // superseded document: discard by name so
                        // structures cannot consume stale topology.
                        let msg = format!(
                            "exact_recompute_stale: {reason} Report discarded; \
                             run exact recompute again against the current document."
                        );
                        self.last_message = msg.clone();
                        self.record_job(&out_snapshot, "stale", Some(msg));
                    }
                }
            }
            (CadJobStage::Failed { message }, _) => {
                // Failure retention: history + last_error, prior freshness kept.
                self.last_error = Some(message.clone());
                self.last_message = format!("Background job {} failed.", snapshot.id);
                self.record_job(&snapshot, "failed", Some(message));
            }
            (CadJobStage::Cancelled { stage_reached }, _) => {
                self.last_error = None;
                self.last_message = format!(
                    "Background job {} cancelled at stage {stage_reached}.",
                    snapshot.id
                );
                self.record_job(&snapshot, "cancelled", Some(stage_reached));
            }
            (other, _) => {
                let message = format!("Background job finished unexpectedly: {other:?}");
                self.last_error = Some(message.clone());
                self.record_job(&snapshot, "failed", Some(message));
            }
        }
        for promoted_id in promoted {
            if let Some(index) = self
                .pending_jobs
                .iter()
                .position(|pending| pending.snapshot().id == promoted_id)
            {
                if let Some(pending) = self.pending_jobs.remove(index) {
                    self.spawn_pending(pending);
                }
            }
        }
    }

    fn record_job(&mut self, snapshot: &JobSnapshot, outcome: &str, message: Option<String>) {
        let cap = self.job_limits.history_cap;
        let record = JobRecord::from_snapshot(snapshot, outcome, message);
        self.job_registry.record(record.clone());
        push_job_record(&mut self.job_history, cap, record);
    }

    fn spawn_pending(&mut self, pending: PendingJob) {
        let snapshot = pending.snapshot().clone();
        let spawned = match pending {
            PendingJob::Analysis {
                snapshot,
                doc,
                materials_dir,
            } => CadJobHandle::spawn_analysis(snapshot, doc, materials_dir),
            PendingJob::MeshStudy {
                snapshot,
                doc,
                config,
                materials_dir,
            } => CadJobHandle::spawn_mesh_study(snapshot, doc, config, materials_dir),
            PendingJob::ExactRecompute { snapshot, doc } => {
                CadJobHandle::spawn_exact_recompute(snapshot, doc)
            }
        };
        match spawned {
            Ok(handle) => {
                self.last_job_stage = Some(handle.stage());
                self.active_job = Some(handle);
                self.last_message = format!(
                    "Started {} job {}.",
                    snapshot.kind.label(),
                    snapshot.id
                );
            }
            Err(message) => {
                self.job_registry.finish(snapshot.id);
                self.last_error = Some(message.clone());
                self.record_job(&snapshot, "failed", Some(message));
            }
        }
    }

    /// Admits a job through the registry: runs now, queues FIFO with a
    /// labelled position, or refuses by name (queue full).
    fn submit_job(&mut self, pending: PendingJob) -> Result<(), String> {
        let snapshot = pending.snapshot().clone();
        match self.job_registry.admit(snapshot.id, snapshot.kind.class()) {
            Admission::Running => {
                self.spawn_pending(pending);
                self.last_error = None;
                Ok(())
            }
            Admission::Queued { position } => {
                self.pending_jobs.push_back(pending);
                self.last_error = None;
                self.last_message = format!(
                    "{} job {} queued at position {position}.",
                    snapshot.kind.label(),
                    snapshot.id
                );
                Ok(())
            }
            Admission::Refused { reason } => {
                self.last_error = Some(reason.clone());
                self.record_job(&snapshot, "refused", Some(reason.clone()));
                Err(reason)
            }
        }
    }

    /// Start a real background structural analysis through the registry.
    pub fn start_analysis_job(&mut self) -> Result<(), String> {
        let issues = self.run_preflight();
        if !issues.is_empty() {
            let msg = format!("Preflight blocked analysis ({} issue(s)): {}", issues.len(), issues[0]);
            self.last_error = Some(msg.clone());
            return Err(msg);
        }
        let snapshot = self.capture_snapshot(JobKind::Analysis);
        self.submit_job(PendingJob::Analysis {
            snapshot,
            doc: self.doc.clone(),
            materials_dir: Some(default_materials_dir()),
        })
    }

    /// Start a real background multi-level mesh study through the registry.
    pub fn start_mesh_study_job(&mut self) -> Result<(), String> {
        // Same fail-closed preflight as analysis (plan §5): a mesh study
        // must never start on missing/stale/ambiguous references.
        let issues = self.run_preflight();
        if !issues.is_empty() {
            let msg = format!(
                "Preflight blocked mesh study ({} issue(s)): {}",
                issues.len(),
                issues[0]
            );
            self.last_error = Some(msg.clone());
            return Err(msg);
        }
        if let Err(msg) = self.job_limits.validate_mesh_study(&self.mesh_study_cfg) {
            self.last_error = Some(msg.clone());
            return Err(msg);
        }
        let snapshot = self.capture_snapshot(JobKind::MeshStudy);
        self.submit_job(PendingJob::MeshStudy {
            snapshot,
            doc: self.doc.clone(),
            config: self.mesh_study_cfg.clone(),
            materials_dir: Some(default_materials_dir()),
        })
    }

    pub fn cancel_active_job(&mut self) {
        if let Some(job) = self.active_job.as_ref() {
            job.cancel();
            self.last_message =
                "Cancelling… waiting for worker checkpoint.".to_string();
        }
    }

    /// Cancels every queued job without spawning it; returns how many.
    pub fn cancel_queued_jobs(&mut self) -> usize {
        let queued: Vec<PendingJob> = self.pending_jobs.drain(..).collect();
        let count = queued.len();
        for pending in queued {
            let snapshot = pending.snapshot().clone();
            self.job_registry.cancel_queued(snapshot.id);
            self.record_job(&snapshot, "cancelled", Some("cancelled while queued".into()));
        }
        if count > 0 {
            self.last_message = format!("Cancelled {count} queued job(s).");
        }
        count
    }

    /// Load a real saved `WorkflowResults` file (`bb-workflow-results/1`).
    /// Freshness is judged from provenance: matching document hash is
    /// Current, a mismatch is Stale, and a legacy file without provenance
    /// is Unverified — never Current by default.
    pub fn load_results_from_path(&mut self, path: &Path) -> Result<(), String> {
        let loaded = WorkflowResults::load(path).map_err(|e| e.to_string())?;
        self.results_path_text = path.display().to_string();
        self.analysis_status = match &loaded.provenance {
            Some(provenance)
                if provenance.part_id == self.part_id
                    && !provenance.is_stale_for(
                        &blackbird_structures::workflow::AnalysisProvenance::document_hash_for(
                            &self.doc,
                        ),
                        // Body axis (D3): judge against the installed
                        // exact report's body when there is one, never
                        // the provenance's own hash (that axis could
                        // never stale). Without an installed report the
                        // body axis is unverifiable and the document
                        // hash alone decides.
                        self.exact_report
                            .as_ref()
                            .and_then(|report| report.body_hash.as_deref())
                            .or(provenance.body_hash.as_deref()),
                    ) =>
            {
                AnalysisStatus::Current {
                    geometry_hash: self.geometry_hash(),
                    setup_hash: self.setup_hash(),
                }
            }
            Some(_) => AnalysisStatus::Stale {
                reason: "Loaded results provenance does not match the current document."
                    .to_string(),
            },
            None => AnalysisStatus::Unverified {
                reason: "Loaded from disk without provenance; freshness cannot be checked."
                    .to_string(),
            },
        };
        self.loaded_mesh_quality = Some(loaded.scene.mesh.quality_report());
        let (naming, summary) = stress_singularity_summary(&loaded);
        self.loaded_singular_naming = Some(naming);
        self.loaded_stress_summary = Some(summary);
        self.loaded_results = Some(loaded);
        self.last_error = None;
        self.last_message = format!("Loaded structural results from '{}'.", path.display());
        Ok(())
    }

    pub fn rebuild_l_bracket(&mut self) -> Result<(), String> {
        let model = match build_l_bracket_document_preview(&self.l_bracket) {
            Ok(model) => model,
            Err(e) => {
                // Params were already mutated by the caller; revert to
                // the last built set so the panel truthfully matches
                // the untouched document (and clean stays clean).
                self.l_bracket = self.built_l_bracket.clone();
                return Err(format!(
                    "{e} (parameters reverted to the last built values)"
                ));
            }
        };
        self.built_l_bracket = self.l_bracket.clone();
        self.doc = model.document;
        self.part_id = model.part_id;
        self.invalidate_exact_report();
        self.selected_feature_id = self
            .doc
            .parts
            .first()
            .and_then(|p| p.features.first())
            .map(|f| f.id.clone());
        self.is_dirty = true;
        self.refresh_staleness();
        self.last_error = None;
        self.last_message = format!(
            "Rebuilt L-bracket ({:.1}×{:.1}×{:.1} mm, {} holes, {}).",
            self.l_bracket.base_length_m * 1000.0,
            self.l_bracket.base_width_m * 1000.0,
            self.l_bracket.wall_height_m * 1000.0,
            self.l_bracket.hole_count,
            self.l_bracket.material,
        );
        self.run_preflight();
        Ok(())
    }

    /// Push the current interactive sketch profile into the active `CadDocument`
    /// as an `ExtrudeWire` feature through `blackbird_cad::sketch_feature`.
    pub fn extrude_sketch_into_doc(&mut self, feature_name: &str) -> Result<String, String> {
        let depth: f64 = self
            .sketch
            .extrude_depth_buffer
            .trim()
            .parse()
            .map_err(|_| format!("invalid extrude depth '{}'", self.sketch.extrude_depth_buffer))?;
        // Validate before mutating anything: a refused profile (e.g.
        // multi-loop or an invalid plane frame) must leave the document
        // untouched. Any valid sketch plane extrudes along its normal.
        self.sketch
            .editor
            .profile
            .extrude_wire_operation(depth, self.sketch.symmetric_extrude)
            .map_err(|e| e.to_string())?;
        // Persist the editor sketch first so the feature links to the
        // document's slot-0 sketch (stable id assigned by the bridge),
        // then adopt that id in the editor so later edits keep syncing
        // into the same persistent sketch.
        self.sync_active_sketch_into_document();
        let profile = self.sketch.editor.profile.clone();
        let feat_id = add_sketch_extrude_feature(
            &mut self.doc,
            &self.part_id,
            feature_name,
            &profile,
            depth,
            self.sketch.symmetric_extrude,
            vec![],
        )
        .map_err(|e| e.to_string())?;
        if let Some(sketch_id) = self
            .doc
            .parts
            .iter()
            .flat_map(|p| &p.features)
            .find(|f| f.id == feat_id)
            .and_then(|f| f.source_sketch_id.clone())
        {
            self.sketch.editor.profile.id = sketch_id;
        }
        self.selected_feature_id = Some(feat_id.clone());
        self.invalidate_exact_report();
        self.is_dirty = true;
        self.refresh_staleness();
        self.last_error = None;
        self.last_message = format!("Added sketch extrusion feature '{feat_id}' to document.");
        Ok(feat_id)
    }

    /// Toggle suppression on a feature inside the real `CadDocument`.
    pub fn toggle_feature_suppression(&mut self, feature_id: &str) -> Result<(), String> {
        let suppressed = self
            .doc
            .parts
            .iter()
            .flat_map(|p| &p.features)
            .find(|f| f.id == feature_id)
            .map(|f| !f.suppressed)
            .ok_or_else(|| format!("unknown feature '{feature_id}'"))?;
        self.doc
            .set_suppressed(&self.part_id, feature_id, suppressed)
            .map_err(|e| e.to_string())?;
        self.invalidate_exact_report();
        self.is_dirty = true;
        self.refresh_staleness();
        self.last_error = None;
        self.last_message = format!(
            "Feature '{feature_id}' {}",
            if suppressed { "suppressed" } else { "restored" }
        );
        Ok(())
    }

    pub fn undo(&mut self) -> Result<(), String> {
        self.doc.undo().map_err(|e| e.to_string())?;
        self.invalidate_exact_report();
        self.is_dirty = true;
        self.refresh_staleness();
        self.last_error = None;
        self.last_message = "Document undo applied.".to_string();
        Ok(())
    }

    pub fn redo(&mut self) -> Result<(), String> {
        self.doc.redo().map_err(|e| e.to_string())?;
        self.invalidate_exact_report();
        self.is_dirty = true;
        self.refresh_staleness();
        self.last_error = None;
        self.last_message = "Document redo applied.".to_string();
        Ok(())
    }

    /// Mirror the panel's active sketch into `doc.sketches[0]` (plan §6.2:
    /// sketch state used to live only in the editor and was lost on
    /// save/reopen). An empty editor clears slot 0; sketches beyond slot 0
    /// are preserved untouched. Runs before serialization, so a failed save
    /// still leaves the in-memory document consistent with the editor.
    fn sync_active_sketch_into_document(&mut self) {
        let profile = &self.sketch.editor.profile;
        let has_content = !profile.points.is_empty()
            || !profile.lines.is_empty()
            || !profile.circles.is_empty()
            || !profile.arcs.is_empty()
            || !profile.ellipses.is_empty()
            || !profile.splines.is_empty()
            || !profile.construction_lines.is_empty()
            || !profile.constraints.is_empty();
        if has_content {
            let mut profile = profile.clone();
            // Preserve slot 0's stable identity (§8.1): an editor profile
            // that has not adopted the id yet still edits the same
            // persistent sketch, and a changed profile marks its linked
            // features stale through upsert (§8.2).
            if profile.id.is_empty() {
                if let Some(existing) = self.doc.sketches.first() {
                    profile.id = existing.id.clone();
                }
            }
            if profile.id.is_empty() {
                // Unlinked sketch: keep the pre-§8 slot-0 behaviour and
                // byte shape (no id assigned until it is linked).
                if self.doc.sketches.is_empty() {
                    self.doc.sketches.push(profile);
                } else {
                    self.doc.sketches[0] = profile;
                }
            } else {
                self.doc.upsert_sketch(profile);
            }
        } else if !self.doc.sketches.is_empty() {
            // Never orphan a sketch-linked feature by deleting its source
            // sketch from under it; an unlinked slot 0 still clears.
            let slot0_id = self.doc.sketches[0].id.clone();
            let linked = !slot0_id.is_empty()
                && self.doc.parts.iter().flat_map(|p| &p.features).any(|f| {
                    f.source_sketch_id.as_deref() == Some(slot0_id.as_str())
                });
            if !linked {
                self.doc.sketches.remove(0);
            }
        }
    }

    /// Safe document save (plan §6.1; algorithm and stale-backup policy are
    /// documented above `SaveStage`). No failed save path can destroy the
    /// only valid copy of the previous document, and errors name the stage
    /// that failed.
    ///
    /// Serialization audit (§6.2), honestly: `CadDocument` persists schema
    /// version, parts (source reference + units + sha256, parameters,
    /// feature tree with parameters/suppression/rollback), active part,
    /// sketches (entities/constraints/plane; slot 0 synced from the editor
    /// above), topological name anchors (face/edge/vertex rebinding
    /// metadata), engineering model (material, mesh settings, supports/
    /// loads/face loads, last-analysis record) and `next_serial`. Known
    /// gaps, not invented here: the UI named-selection list
    /// (`selection.named_selections`) is panel state and does not persist
    /// (only the document's topological anchors do); L-bracket parameters
    /// and mesh-study config are panel state (their effect persists via
    /// features/engineering); there is no document-level units field (only
    /// per-source units) and no geometry-revision stamp (freshness is the
    /// panel's runtime hash comparison); undo/redo stacks are runtime-only
    /// by design.
    pub fn save_document(&mut self, path: &Path) -> Result<(), String> {
        self.sync_active_sketch_into_document();
        save_document_file(&self.doc, path).map_err(|e| e.to_string())?;
        self.is_dirty = false;
        self.last_error = None;
        self.last_message = format!(
            "Saved document to '{}' (validated temp file, then replaced).",
            path.display()
        );
        Ok(())
    }

    pub fn open_document(&mut self, path: &Path) -> Result<(), String> {
        let raw = std::fs::read_to_string(path)
            .map_err(|e| format!("read '{}': {e}", path.display()))?;
        let loaded = CadDocument::load_json(&raw).map_err(|e| e.to_string())?;
        let part_id = loaded
            .parts
            .first()
            .map(|p| p.id.clone())
            .ok_or_else(|| "loaded document contains no parts".to_string())?;
        // Restore the active sketch (slot 0) into the editor; documents
        // saved before sketches persisted simply open with an empty sketch.
        let profile = loaded.sketches.first().cloned().unwrap_or_default();
        self.doc = loaded;
        // Resync every bracket dimension slider from the opened document;
        // panel params are not persisted, so without this they keep showing
        // the previous bracket over the newly opened one.
        if let Some(params) = l_bracket_params_from_document(&self.doc, &self.l_bracket) {
            self.l_bracket = params;
        }
        self.built_l_bracket = self.l_bracket.clone();
        self.sketch.editor.profile = profile;
        self.sketch.editor.selection.clear();
        self.sketch.selected_constraint = None;
        self.part_id = part_id;
        self.doc_generation += 1;
        // Prior results/study describe the previous document: clear them
        // rather than retaining under a false badge (accept-or-fix 14-b).
        self.loaded_results = None;
        self.loaded_mesh_quality = None;
        self.loaded_stress_summary = None;
        self.loaded_singular_naming = None;
        self.mesh_study_report = None;
        // Auto-restore the record's numbers only when the saved results
        // file agrees with the record on both run_id and results_hash;
        // any missing file or mismatch fails closed (numbers stay unloaded).
        let mut restore_failure: Option<String> = None;
        if let Some(record) = self
            .doc
            .engineering
            .as_ref()
            .and_then(|engineering| engineering.last_analysis.as_ref())
        {
            match record.results_path.as_deref() {
                None => restore_failure = Some("record has no results_path".to_string()),
                Some(results_path) => {
                    let candidates =
                        crate::bracket_results::results_path_candidates(path, results_path);
                    let resolved = candidates
                        .iter()
                        .find(|candidate| candidate.is_file())
                        .cloned()
                        .unwrap_or_else(|| {
                            candidates.first().cloned().unwrap_or_default()
                        });
                    match WorkflowResults::load(&resolved) {
                        Ok(loaded) => {
                            let loaded_run_id = loaded
                                .provenance
                                .as_ref()
                                .map(|p| p.run_id.as_str())
                                .unwrap_or(loaded.run.receipt.run_id.as_str());
                            let loaded_hash = loaded
                                .provenance
                                .as_ref()
                                .map(|p| p.results_hash.as_str())
                                .unwrap_or(loaded.run.receipt.results_hash.as_str());
                            if loaded_run_id == record.run_id
                                && loaded_hash == record.results_hash
                            {
                                let (naming, summary) = stress_singularity_summary(&loaded);
                                self.loaded_singular_naming = Some(naming);
                                self.loaded_stress_summary = Some(summary);
                                self.loaded_mesh_quality =
                                    Some(loaded.scene.mesh.quality_report());
                                self.results_path_text = resolved.display().to_string();
                                self.loaded_results = Some(loaded);
                            } else {
                                restore_failure = Some(format!(
                                    "results file run_id/results_hash ({loaded_run_id}/{loaded_hash}) does not match record ({}/{})",
                                    record.run_id, record.results_hash
                                ));
                            }
                        }
                        Err(err) => {
                            let tried = candidates
                                .iter()
                                .map(|c| c.display().to_string())
                                .collect::<Vec<_>>()
                                .join(", ");
                            restore_failure = Some(format!(
                                "results file '{}' could not be loaded: {err} (tried: {tried})",
                                resolved.display()
                            ));
                        }
                    }
                }
            }
        }
        // Reconstruct freshness from the persisted record binding alone
        // (slice 07 §5.2): bound+matching => Current, bound+moved =>
        // Stale naming the axis, legacy unbound => Unverified, no
        // record => NoAnalysis. A Current record whose results could not
        // be restored fails closed: never Current with no numbers.
        self.analysis_status = match self.doc.analysis_freshness() {
            AnalysisFreshness::NoAnalysis => AnalysisStatus::NoAnalysis,
            AnalysisFreshness::Current => {
                if let Some(reason) = restore_failure {
                    AnalysisStatus::Stale {
                        reason: format!("Stored analysis result not restored: {reason}"),
                    }
                } else if self.loaded_results.is_none() {
                    AnalysisStatus::Stale {
                        reason: "Stored analysis result not restored: no results_path or file."
                            .to_string(),
                    }
                } else {
                    AnalysisStatus::Current {
                        geometry_hash: self.geometry_hash(),
                        setup_hash: self.setup_hash(),
                    }
                }
            }
            AnalysisFreshness::Stale { reasons } => AnalysisStatus::Stale {
                reason: reasons.join("; "),
            },
            AnalysisFreshness::Unverified { missing } => AnalysisStatus::Unverified {
                reason: format!(
                    "Stored analysis record cannot be verified: {}.",
                    missing.join("; ")
                ),
            },
        };
        self.mesh_study_status = AnalysisStatus::NoAnalysis;
        self.invalidate_exact_report();
        self.is_dirty = false;
        self.refresh_staleness();
        self.run_preflight();
        self.last_error = None;
        self.last_message = format!("Opened document '{}'.", path.display());
        Ok(())
    }

    /// Validate one support/load/face-load reference fail-closed (plan §5).
    ///
    /// A reference is valid only when it resolves through at least one real
    /// record and no record contradicts it:
    /// - a unique UI named selection (`selection.named_selections`) that is
    ///   `Resolved`, a `Face`, and carries a non-empty kernel id, or
    /// - a persisted face anchor in `doc.topological_names` — the record the
    ///   structural workflow actually resolves against the exact kernel.
    ///
    /// Model limits, honestly: neither record carries a part id or a
    /// geometry-revision stamp (`FaceAnchor::generation` is a rebind count
    /// with no document revision to compare against), and the panel holds no
    /// live kernel topology, so part/revision/kernel-existence can only be
    /// checked as far as the records expose them: an anchor whose
    /// `feature_id` belongs to another part is `WrongPart`, a dangling
    /// `feature_id` or degenerate anchor signature is `MissingKernelEntity`,
    /// and a `Resolved` selection with no kernel id is unresolved. A stale
    /// revision therefore cannot be constructed or detected until the model
    /// grows a revision stamp; ambiguous/lost rebind outcomes surface here
    /// through the selection status instead.
    fn validate_reference(
        &self,
        role: PreflightReferenceRole,
        raw_name: &str,
    ) -> Result<(), PreflightReferenceError> {
        use PreflightReferenceError as E;
        let name = raw_name.trim();
        if name.is_empty() {
            return Err(E::EmptySelectionName { role });
        }
        let name = name.to_string();

        // UI named-selection records: duplicates are ambiguous, and any
        // present-but-invalid record blocks even if a document anchor also
        // exists (contradictory state must not silently pass).
        let matches: Vec<_> = self
            .selection
            .named_selections
            .iter()
            .filter(|sel| sel.name.trim() == name)
            .collect();
        if matches.len() > 1 {
            return Err(E::DuplicateSelectionName {
                role,
                name,
                count: matches.len(),
            });
        }
        let mut resolved = false;
        if let Some(sel) = matches.first() {
            match sel.status {
                SelectionResolveStatus::Ambiguous => {
                    return Err(E::AmbiguousSelection { role, name });
                }
                SelectionResolveStatus::Lost => {
                    return Err(E::LostSelection { role, name });
                }
                SelectionResolveStatus::Resolved => {}
            }
            if sel.kind != TopologyEntityKind::Face {
                return Err(E::WrongEntityKind {
                    role,
                    name,
                    kind: sel.kind,
                });
            }
            match sel.kernel_id.as_deref().map(str::trim) {
                Some(id) if !id.is_empty() => resolved = true,
                _ => return Err(E::UnresolvedSelection { role, name }),
            }
        }

        // Persisted document anchors (solver-authoritative).
        let store = &self.doc.topological_names;
        if let Some(anchor) = store.anchors.get(&name) {
            if !anchor.area_m2.is_finite()
                || anchor.area_m2 <= 0.0
                || anchor.centroid_m.iter().any(|v| !v.is_finite())
                || anchor.normal.iter().any(|v| !v.is_finite())
            {
                return Err(E::MissingKernelEntity {
                    role,
                    name,
                    reason: "its persisted face anchor has a degenerate geometry signature"
                        .into(),
                });
            }
            if let Some(feature_id) = &anchor.feature_id {
                let in_active = self
                    .doc
                    .parts
                    .iter()
                    .filter(|part| part.id == self.part_id)
                    .flat_map(|part| &part.features)
                    .any(|f| &f.id == feature_id);
                if !in_active {
                    let exists_elsewhere = self
                        .doc
                        .parts
                        .iter()
                        .flat_map(|part| &part.features)
                        .any(|f| &f.id == feature_id);
                    return Err(if exists_elsewhere {
                        E::WrongPart {
                            role,
                            name,
                            feature_id: feature_id.clone(),
                        }
                    } else {
                        E::MissingKernelEntity {
                            role,
                            name,
                            reason: format!(
                                "its anchor feature `{feature_id}` no longer exists in the document"
                            ),
                        }
                    });
                }
            }
            resolved = true;
        } else if store.edge_anchors.contains_key(&name) {
            return Err(E::WrongEntityKind {
                role,
                name,
                kind: TopologyEntityKind::Edge,
            });
        } else if store.vertex_anchors.contains_key(&name) {
            return Err(E::WrongEntityKind {
                role,
                name,
                kind: TopologyEntityKind::Vertex,
            });
        }

        if resolved {
            Ok(())
        } else {
            Err(E::MissingSelection { role, name })
        }
    }

    /// Honest preflight validation — never substitutes defaults or hides errors.
    ///
    /// Fail-closed (plan §5): every support, load and face-load reference is
    /// validated; a reference naming a selection that does not exist blocks
    /// exactly like a lost or ambiguous one. L-bracket parameters are only
    /// validated when the active document is the L-bracket example
    /// (`build_l_bracket_document_preview` names it `l-bracket-parametric`),
    /// never for general/imported documents.
    pub fn run_preflight(&mut self) -> Vec<String> {
        let mut issues = Vec::new();
        if self.doc.name == "l-bracket-parametric" {
            if let Err(e) = self.l_bracket.validate() {
                issues.push(format!("Geometry: {e}"));
            }
        }
        if !self.doc.parts.iter().any(|part| part.id == self.part_id) {
            issues.push(format!(
                "Analysis blocked: active part `{}` does not exist in the document.",
                self.part_id
            ));
        }
        match &self.doc.engineering {
            None => issues.push("Engineering model is missing.".to_string()),
            Some(eng) => {
                if let Err(e) = eng.validate() {
                    issues.push(format!("Engineering: {e}"));
                }
                if eng.material.is_none() {
                    issues.push("No material assigned.".to_string());
                }
                if eng.mesh.is_none() {
                    issues.push("No mesh configuration defined.".to_string());
                }
                match &eng.structural {
                    None => issues.push("No structural boundary conditions defined.".to_string()),
                    Some(st) => {
                        if st.fixed_face_names.is_empty() {
                            issues.push(
                                "Analysis blocked: no fixed support face assigned.".to_string(),
                            );
                        }
                        if st.force_face_name.is_none() && st.face_loads.is_empty() {
                            issues.push(
                                "Analysis blocked: no force or surface load face assigned."
                                    .to_string(),
                            );
                        }
                        let mut seen_supports: Vec<&str> = Vec::new();
                        for name in &st.fixed_face_names {
                            if seen_supports.contains(&name.trim()) {
                                issues.push(format!(
                                    "Analysis blocked: support `{}` is listed more than once; duplicate references are ambiguous.",
                                    name.trim()
                                ));
                                continue;
                            }
                            seen_supports.push(name.trim());
                            if let Err(e) =
                                self.validate_reference(PreflightReferenceRole::Support, name)
                            {
                                issues.push(e.to_string());
                            }
                        }
                        if let Some(fname) = &st.force_face_name {
                            if let Err(e) =
                                self.validate_reference(PreflightReferenceRole::Load, fname)
                            {
                                issues.push(e.to_string());
                            }
                        }
                        for load in &st.face_loads {
                            if let Err(e) = self.validate_reference(
                                PreflightReferenceRole::FaceLoad,
                                &load.face_name,
                            ) {
                                issues.push(e.to_string());
                            }
                        }
                    }
                }
            }
        }
        if let Err(e) = self.mesh_study_cfg.validate() {
            issues.push(format!("Mesh study: {e}"));
        }
        // Unreferenced selections keep their existing fail-closed behaviour:
        // a lost/ambiguous persistent selection blocks until reassigned, and
        // duplicate names are ambiguous wherever they sit.
        let mut seen_names: Vec<&str> = Vec::new();
        for sel in &self.selection.named_selections {
            if seen_names.contains(&sel.name.trim()) {
                issues.push(format!(
                    "Analysis blocked: named selection `{}` is duplicated; duplicate names are ambiguous.",
                    sel.name.trim()
                ));
            } else {
                seen_names.push(sel.name.trim());
            }
            if sel.status != SelectionResolveStatus::Resolved {
                issues.push(format!(
                    "Analysis blocked: persistent selection `{}` is {:?}.",
                    sel.name, sel.status
                ));
            }
        }
        self.preflight_issues = issues.clone();
        issues
    }

    /// Render the interactive CAD/CAE Bracket Workbench window.
    pub fn show(&mut self, ctx: &egui::Context, open: &mut bool, t: &Tokens, density: Density) {
        self.poll_active_job();
        if self.active_job.is_some() {
            ctx.request_repaint();
        }

        let mut window_open = *open;
        let title = if self.is_dirty {
            "CAD/CAE Bracket Workbench *"
        } else {
            "CAD/CAE Bracket Workbench"
        };
        egui::Window::new(title)
            .open(&mut window_open)
            .default_width(880.0)
            .default_height(620.0)
            .resizable(true)
            .frame(
                egui::Frame::window(&ctx.global_style())
                    .fill(t.bg_elevated)
                    .stroke(egui::Stroke::new(1.0, t.border_strong))
                    .shadow(t.window_shadow()),
            )
            .show(ctx, |ui| {
                // Header tabs + Analysis freshness badge
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 3.0;
                    for tab in CadPanelTab::ALL {
                        if ui_kit::segmented_tab(
                            ui,
                            tab.label(),
                            self.tab == tab,
                            tab.label(),
                            t,
                            density,
                        )
                        .clicked()
                        {
                            self.tab = tab;
                        }
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let (lbl, tone) = match &self.analysis_status {
                            AnalysisStatus::NoAnalysis => ("NO ANALYSIS", BadgeTone::Neutral),
                            AnalysisStatus::Current { .. } => ("CURRENT", BadgeTone::Success),
                            AnalysisStatus::Stale { .. } | AnalysisStatus::StaleBound { .. } => ("STALE", BadgeTone::Warning),
                            AnalysisStatus::Failed { .. } => ("FAILED", BadgeTone::Error),
                            AnalysisStatus::Unverified { .. } => ("UNVERIFIED", BadgeTone::Warning),
                        };
                        ui_kit::status_badge(ui, lbl, tone, t);
                    });
                });
                ui.separator();

                // Active background job banner (honest indeterminate progress)
                if self.active_job.is_some() {
                    let stage_label = self
                        .last_job_stage
                        .as_ref()
                        .map(CadJobStage::label)
                        .unwrap_or("Running…");
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label(egui::RichText::new(stage_label).color(t.accent));
                        if ui_kit::secondary_button(ui, "Cancel", t, density).clicked() {
                            self.cancel_active_job();
                        }
                    });
                    ui.separator();
                }

                // Main tab content
                egui::ScrollArea::vertical()
                    .max_height(460.0)
                    .show(ui, |ui| match self.tab {
                        CadPanelTab::Sketch => self.draw_sketch_tab(ui, t, density),
                        CadPanelTab::FeatureTree => self.draw_feature_tree_tab(ui, t, density),
                        CadPanelTab::Topology => self.draw_topology_tab(ui, t, density),
                        CadPanelTab::Setup => self.draw_setup_tab(ui, t, density),
                        CadPanelTab::MeshStudy => self.draw_mesh_study_tab(ui, t, density),
                        CadPanelTab::Results => self.draw_results_tab(ui, t, density),
                    });

                ui.separator();
                // Footer: persistence + undo/redo + status line
                ui.horizontal(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.doc_path_text)
                            .desired_width(340.0),
                    );
                    if ui_kit::secondary_button(ui, "Save Doc", t, density).clicked() {
                        let p = PathBuf::from(self.doc_path_text.trim());
                        if let Err(e) = self.save_document(&p) {
                            self.last_error = Some(e);
                        }
                    }
                    if ui_kit::secondary_button(ui, "Open Doc", t, density).clicked() {
                        let p = PathBuf::from(self.doc_path_text.trim());
                        if let Err(e) = self.open_document(&p) {
                            self.last_error = Some(e);
                        }
                    }
                    if ui_kit::secondary_button(ui, "Undo", t, density).clicked() {
                        if let Err(e) = self.undo() {
                            self.last_error = Some(e);
                        }
                    }
                    if ui_kit::secondary_button(ui, "Redo", t, density).clicked() {
                        if let Err(e) = self.redo() {
                            self.last_error = Some(e);
                        }
                    }
                });
                if let Some(err) = &self.last_error {
                    ui.label(egui::RichText::new(err).small().color(t.error));
                } else {
                    ui.label(
                        egui::RichText::new(&self.last_message)
                            .small()
                            .color(t.text_secondary),
                    );
                }
            });
        *open = window_open;
    }

    fn draw_sketch_tab(&mut self, ui: &mut egui::Ui, t: &Tokens, density: Density) {
        ui.horizontal(|ui| {
            if ui_kit::primary_button(ui, "Add Extrude Feature to Document", t, density).clicked() {
                if let Err(e) = self.extrude_sketch_into_doc("SketchExtrude") {
                    self.last_error = Some(e);
                }
            }
            ui.label(
                egui::RichText::new("Interactive 2D sketcher backed by blackbird_cad::sketch_editor")
                    .small()
                    .color(t.text_muted),
            );
        });
        ui.add_space(4.0);
        // Build Extrude inside the sketcher validates there and asks
        // us (the document owner) to add the feature — same path as
        // the button above, so it can no longer print "ready" and
        // add nothing.
        if self.sketch.ui(ui) {
            match self.extrude_sketch_into_doc("SketchExtrude") {
                Ok(_) => self.sketch.message = self.last_message.clone(),
                Err(e) => {
                    self.sketch.message = e.clone();
                    self.last_error = Some(e);
                }
            }
        }
    }

    fn draw_feature_tree_tab(&mut self, ui: &mut egui::Ui, t: &Tokens, density: Density) {
        ui_kit::card(ui, t, density, |ui| {
            ui.label(
                egui::RichText::new("PARAMETRIC L-BRACKET DIMENSIONS (SI → mm display)")
                    .small()
                    .color(t.text_muted),
            );
            let mut changed = false;
            let mut len_mm = self.l_bracket.base_length_m * 1000.0;
            let mut wid_mm = self.l_bracket.base_width_m * 1000.0;
            let mut bth_mm = self.l_bracket.base_thickness_m * 1000.0;
            let mut wh_mm = self.l_bracket.wall_height_m * 1000.0;
            let mut wth_mm = self.l_bracket.wall_thickness_m * 1000.0;
            let mut hd_mm = self.l_bracket.hole_diameter_m * 1000.0;
            let mut clr_mm = self.l_bracket.edge_clearance_m * 1000.0;
            let mut load_n = self.l_bracket.load_magnitude_n;

            ui.vertical(|ui| {
                ui.spacing_mut().item_spacing.y = 2.0;
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("Base Length").size(11.5).color(t.text_secondary));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let r = ui.add(
                            egui::DragValue::new(&mut len_mm)
                                .range(30.0..=200.0)
                                .speed(0.5)
                                .suffix(" mm"),
                        );
                        changed |= r.changed();
                    });
                });
            });
            changed |= ui_kit::property_slider(ui, "Base Width", &mut wid_mm, 20.0..=120.0, " mm", t).changed();
            changed |= ui_kit::property_slider(ui, "Base Thickness", &mut bth_mm, 3.0..=30.0, " mm", t).changed();
            changed |= ui_kit::property_slider(ui, "Wall Height", &mut wh_mm, 20.0..=150.0, " mm", t).changed();
            changed |= ui_kit::property_slider(ui, "Wall Thickness", &mut wth_mm, 3.0..=30.0, " mm", t).changed();
            changed |= ui_kit::property_slider(ui, "Hole Diameter", &mut hd_mm, 2.0..=20.0, " mm", t).changed();
            changed |= ui_kit::property_slider(ui, "Edge Clearance", &mut clr_mm, 2.0..=30.0, " mm", t).changed();
            changed |= ui_kit::property_slider(ui, "Load Force", &mut load_n, 10.0..=5000.0, " N", t).changed();

            ui.horizontal(|ui| {
                ui.label("Mounting holes:");
                for c in [1usize, 2, 3, 4] {
                    if ui.selectable_label(self.l_bracket.hole_count == c, format!("{c}")).clicked() {
                        self.l_bracket.hole_count = c;
                        changed = true;
                    }
                }
            });

            if changed {
                self.l_bracket.base_length_m = len_mm / 1000.0;
                self.l_bracket.base_width_m = wid_mm / 1000.0;
                self.l_bracket.base_thickness_m = bth_mm / 1000.0;
                self.l_bracket.wall_height_m = wh_mm / 1000.0;
                self.l_bracket.wall_thickness_m = wth_mm / 1000.0;
                self.l_bracket.hole_diameter_m = hd_mm / 1000.0;
                self.l_bracket.edge_clearance_m = clr_mm / 1000.0;
                self.l_bracket.load_magnitude_n = load_n;
            }
            if changed || ui_kit::primary_button(ui, "Rebuild Bracket Document", t, density).clicked() {
                if let Err(e) = self.rebuild_l_bracket() {
                    self.last_error = Some(e);
                }
            }
        });
        ui.add_space(6.0);
        ui_kit::card(ui, t, density, |ui| {
            ui.label(egui::RichText::new("FEATURE TREE").small().color(t.text_muted));
            let feats: Vec<(String, String, bool, Vec<String>, FeatureState)> = self
                .doc
                .parts
                .iter()
                .flat_map(|p| {
                    p.features.iter().map(move |f| {
                        (
                            f.id.clone(),
                            f.name.clone(),
                            f.suppressed,
                            f.dependencies.clone(),
                            p.feature_state(&f.id).unwrap_or(FeatureState::Stale),
                        )
                    })
                })
                .collect();
            let mut toggle_id: Option<String> = None;
            for (id, name, suppressed, deps, state) in feats {
                let is_sel = self.selected_feature_id.as_deref() == Some(id.as_str());
                ui.horizontal(|ui| {
                    // §8.5: failed/stale/suppressed/current are shown from
                    // the document's recorded freshness, not guessed.
                    let lbl = match state {
                        FeatureState::Current => format!("{name} ({id})"),
                        other => format!("{name} ({id}) [{}]", other.as_str()),
                    };
                    if ui.selectable_label(is_sel, lbl).clicked() {
                        self.selected_feature_id = Some(id.clone());
                    }
                    if !deps.is_empty() {
                        ui.small(format!("← {}", deps.join(", ")));
                    }
                    let btn_lbl = if suppressed { "Restore" } else { "Suppress" };
                    if ui_kit::secondary_button(ui, btn_lbl, t, density).clicked() {
                        toggle_id = Some(id);
                    }
                });
            }
            if let Some(id) = toggle_id {
                if let Err(e) = self.toggle_feature_suppression(&id) {
                    self.last_error = Some(e);
                }
            }
        });
    }

    /// Exact-tessellation pick viewport (plan 12H §7.2): depth-sorted
    /// filled triangles projected with `pick_camera`, selected faces
    /// highlighted via triangle-to-face provenance, drag orbits, scroll
    /// zooms, click (not drag) picks through `pick_at_uv`. This is a
    /// panel-local egui painter, not the main wgpu viewport.
    fn draw_pick_viewport(&mut self, ui: &mut egui::Ui, t: &Tokens, density: Density) {
        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new("EXACT TESSELLATION — CLICK A FACE TO PICK IT")
                    .small()
                    .color(t.text_muted),
            );
            if ui_kit::secondary_button(ui, "Run exact recompute", t, density).clicked() {
                // Background job (D3); outcome is named in
                // `last_message`/`last_error` on poll.
                let _ = self.start_exact_recompute_job();
            }
        });
        let Some(report) = &self.exact_report else {
            ui.small(
                "Exact tessellation unavailable: run exact recompute to display and \
                 pick real B-rep faces. Preview geometry is not pickable and face \
                 identity will not be guessed.",
            );
            return;
        };
        if self.exact_report_geometry_hash.as_deref() != Some(self.geometry_hash().as_str()) {
            ui.label(
                egui::RichText::new(
                    "Stale: document changed since exact recompute; picking is \
                     refused until exact recompute runs again.",
                )
                .small()
                .color(t.warning),
            );
        }
        if report.tessellation_provenance.is_none() {
            ui.label(
                egui::RichText::new(
                    "picking_provenance_unavailable: kernel reported no \
                     triangle-to-face provenance; triangles are shown but clicks \
                     refuse by name and no face is highlighted or guessed.",
                )
                .small()
                .color(t.warning),
            );
        }
        let Some(shape) = &report.shape else {
            ui.small(
                "picking_tessellation_unavailable: exact report carries no shape; \
                 nothing to display or pick.",
            );
            return;
        };
        let triangle_count = shape.triangles.len();
        let provenance_ids = report
            .tessellation_provenance
            .as_ref()
            .map(|provenance| provenance.triangle_face_ids.clone());

        let size = egui::Vec2::new(ui.available_width().max(240.0), 320.0);
        let (response, painter) = ui.allocate_painter(size, egui::Sense::click_and_drag());
        let rect = response.rect;
        painter.rect_filled(rect, egui::CornerRadius::same(4), t.bg_canvas);
        painter.rect_stroke(
            rect,
            egui::CornerRadius::same(4),
            egui::Stroke::new(1.0, t.border),
            egui::StrokeKind::Inside,
        );

        // Interaction first, so drawing below uses the updated camera and
        // selection. `clicked` excludes drags past egui's click threshold.
        if response.dragged_by(egui::PointerButton::Primary) {
            let delta = response.drag_delta();
            self.pick_camera.orbit(delta.x, delta.y);
        }
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.01 {
                self.pick_camera.dolly(scroll);
            }
        }
        if response.clicked() {
            if let Some(pos) = response.interact_pointer_pos() {
                let u = ((pos.x - rect.min.x) / rect.width().max(1.0)).clamp(0.0, 1.0);
                let v = ((pos.y - rect.min.y) / rect.height().max(1.0)).clamp(0.0, 1.0);
                let aspect = rect.width() / rect.height().max(1.0);
                let multi = ui.input(|i| i.modifiers.command);
                // Outcome (pick, miss, or named refusal) is already in
                // `last_message`/`last_error`.
                let _ = self.pick_at_uv(u, v, aspect, multi);
            }
        }

        // Selected kernel face ids, parsed from the `F<id>` active items.
        let selected: std::collections::HashSet<usize> = self
            .selection
            .active_items
            .iter()
            .filter(|(kind, _)| *kind == TopologyEntityKind::Face)
            .filter_map(|(_, id)| id.strip_prefix('F').and_then(|n| n.parse().ok()))
            .collect();

        let aspect = rect.width() / rect.height().max(1.0);
        let view_proj = self.pick_camera.view_proj(aspect);
        let light = glam::Vec3::new(0.4, 0.8, 0.6).normalize();
        // Re-borrow after the interaction mutations above.
        let Some(shape) = self.exact_report.as_ref().and_then(|r| r.shape.as_ref()) else {
            return;
        };
        let mut skipped = 0usize;
        let mut drawn: Vec<(f32, [egui::Pos2; 3], egui::Color32)> =
            Vec::with_capacity(triangle_count);
        for (index, triangle) in shape.triangles.iter().enumerate() {
            let mut world = [glam::Vec3::ZERO; 3];
            let mut screen = [egui::Pos2::ZERO; 3];
            let mut depth = 0.0f32;
            let mut usable = true;
            for slot in 0..3 {
                let Some(position) = shape.positions_m.get(triangle[slot]) else {
                    usable = false;
                    break;
                };
                if position.iter().any(|value| !value.is_finite()) {
                    usable = false;
                    break;
                }
                world[slot] =
                    glam::Vec3::new(position[0] as f32, position[1] as f32, position[2] as f32);
                let clip = view_proj * world[slot].extend(1.0);
                if clip.w <= 0.0 {
                    usable = false;
                    break;
                }
                let ndc = clip.truncate() / clip.w;
                screen[slot] = egui::Pos2::new(
                    rect.min.x + (ndc.x * 0.5 + 0.5) * rect.width(),
                    rect.min.y + (0.5 - ndc.y * 0.5) * rect.height(),
                );
                depth += ndc.z / 3.0;
            }
            if !usable {
                skipped += 1;
                continue;
            }
            let highlighted = provenance_ids
                .as_ref()
                .and_then(|ids| ids.get(index))
                .is_some_and(|face_id| selected.contains(face_id));
            let fill = if highlighted {
                t.accent
            } else {
                let normal = (world[1] - world[0]).cross(world[2] - world[0]);
                let diffuse = if normal.length_squared() > 0.0 {
                    normal.normalize().dot(light).abs()
                } else {
                    0.0
                };
                let shade = 0.35 + 0.65 * diffuse;
                egui::Color32::from_rgb(
                    (90.0 * shade) as u8,
                    (125.0 * shade) as u8,
                    (165.0 * shade) as u8,
                )
            };
            drawn.push((depth, screen, fill));
        }
        // Painter's algorithm: far (larger NDC z) first.
        drawn.sort_by(|a, b| b.0.total_cmp(&a.0));
        let edge = egui::Stroke::new(0.35, egui::Color32::from_rgba_unmultiplied(6, 8, 12, 120));
        for (_, points, fill) in &drawn {
            painter.add(egui::Shape::convex_polygon(points.to_vec(), *fill, edge));
        }
        if skipped > 0 {
            ui.small(format!(
                "{skipped} triangles not drawn (out-of-range index, non-finite \
                 position, or behind camera); picking refuses invalid \
                 tessellation by name."
            ));
        }
        ui.small(
            "Drag orbits, scroll zooms, click picks a face, Ctrl/Cmd-click adds, \
             miss clears. Face filter only; edge/vertex/body picking refuses by name.",
        );
        if let Some(summary) = self.picked_face_summary() {
            ui.label(egui::RichText::new(summary).small().color(t.text_secondary));
        }
        if !self.selection.active_items.is_empty() {
            let active: Vec<String> = self
                .selection
                .active_items
                .iter()
                .map(|(kind, id)| format!("{kind:?} {id}"))
                .collect();
            ui.small(format!("Active selection: {}", active.join(", ")));
        }
    }

    fn draw_topology_tab(&mut self, ui: &mut egui::Ui, t: &Tokens, density: Density) {
        ui_kit::card(ui, t, density, |ui| {
            ui.label(
                egui::RichText::new("SELECTION FILTER & PERSISTENT TOPOLOGY SELECTIONS")
                    .small()
                    .color(t.text_muted),
            );
            ui.horizontal(|ui| {
                ui.label("Filter:");
                for kind in [
                    TopologyEntityKind::Face,
                    TopologyEntityKind::Edge,
                    TopologyEntityKind::Vertex,
                    TopologyEntityKind::Body,
                ] {
                    // Vertex/Body: kernel topology reports no such IDs and
                    // picking is face-only, so the filter is disabled with
                    // the reason below instead of offering a dead path.
                    let enabled = matches!(
                        kind,
                        TopologyEntityKind::Face | TopologyEntityKind::Edge
                    );
                    let resp = ui.add_enabled(
                        enabled,
                        egui::Button::selectable(
                            self.selection_filter == kind,
                            format!("{kind:?}"),
                        ),
                    );
                    if resp.clicked() {
                        self.selection_filter = kind;
                    }
                }
            });
            ui.small("Vertex/Body selection is unavailable: exact kernel topology reports face/edge IDs only. Face picking in the viewport; edge IDs by validated manual entry.");
            ui.add_space(4.0);
            self.draw_pick_viewport(ui, t, density);
            ui.separator();
            ui.horizontal(|ui| {
                ui.label("Kernel ID:");
                ui.add(
                    egui::TextEdit::singleline(&mut self.manual_entity_id)
                        .hint_text("e.g. F7 (face) or E3 (edge)")
                        .desired_width(180.0),
                );
                if ui_kit::secondary_button(ui, "Select", t, density).clicked() {
                    // Fail-closed: validated against exact-recompute
                    // topology; refusal reason lands in last_error.
                    let _ = self.select_manual_entity();
                }
            });
            ui.separator();
            if self.selection.named_selections.is_empty() {
                ui.small("No persistent named selections assigned yet. Pick a real B-rep face in the viewport or enter a kernel ID (F7/E3) — it is validated against the exact-recompute topology before selection.");
            } else {
                for sel in &self.selection.named_selections {
                    let tone = match sel.status {
                        SelectionResolveStatus::Resolved => BadgeTone::Success,
                        SelectionResolveStatus::Ambiguous => BadgeTone::Warning,
                        SelectionResolveStatus::Lost => BadgeTone::Error,
                    };
                    if let Some(why) = crate::cad_rows::selection_blocker(sel) {
                        ui.label(egui::RichText::new(format!("⛔ {why}")).small().color(t.error));
                    }
                    ui.horizontal(|ui| {
                        ui.monospace(&sel.name);
                        ui_kit::status_badge(ui, &format!("{:?}", sel.status), tone, t);
                        ui.small(format!(
                            "{:?} · id={}",
                            sel.kind,
                            sel.kernel_id.as_deref().unwrap_or("none")
                        ));
                    });
                }
            }
            ui.separator();
            ui.horizontal(|ui| {
                ui.add(egui::TextEdit::singleline(&mut self.new_selection_name).desired_width(180.0));
                if ui_kit::secondary_button(ui, "Assign to Selected", t, density).clicked() {
                    // Overwriting a Resolved name needs a second,
                    // identical click to confirm (see assign_selection_name).
                    let _ = self.assign_selection_name();
                }
                if ui_kit::secondary_button(ui, "Clear Selection", t, density).clicked() {
                    self.selection.clear();
                }
            });
            ui.small("No fake placeholder IDs (`F0`/`F1`) are pre-seeded. Unresolved/Ambiguous selections block analysis preflight.");
            let blocker_rows = crate::cad_rows::topology_blocker_rows(
                &self.selection.named_selections,
                &self.preflight_issues,
            );
            if blocker_rows.is_empty() {
                ui.small("No topology/preflight blockers recorded. Run Preflight Checks in Sim Setup to refresh.");
            } else {
                ui.label(egui::RichText::new("BLOCKERS").small().color(t.error));
                for r in &blocker_rows {
                    let color = match r.tone {
                        crate::cad_rows::RowTone::Error => t.error,
                        crate::cad_rows::RowTone::Warning => t.warning,
                        crate::cad_rows::RowTone::Ok => t.success,
                        crate::cad_rows::RowTone::Neutral => t.text_secondary,
                    };
                    ui.label(egui::RichText::new(format!("{}: {}", r.label, r.value)).small().color(color));
                }
            }
        });
    }

    fn draw_setup_tab(&mut self, ui: &mut egui::Ui, t: &Tokens, density: Density) {
        ui_kit::card(ui, t, density, |ui| {
            ui.label(
                egui::RichText::new("MATERIAL, STRUCTURAL SETUP & EXECUTION")
                    .small()
                    .color(t.text_muted),
            );
            let mut mat_changed = false;
            egui::ComboBox::from_label("Material")
                .selected_text(&self.l_bracket.material)
                .show_ui(ui, |ui| {
                    for name in [
                        "Al 7075-T6",
                        "Al 6061-T6",
                        "Steel 4130",
                        "Steel 4340",
                        "Ti-6Al-4V",
                    ] {
                        if ui
                            .selectable_value(&mut self.l_bracket.material, name.to_string(), name)
                            .clicked()
                        {
                            mat_changed = true;
                        }
                    }
                });
            if mat_changed {
                if let Err(e) = self.rebuild_l_bracket() {
                    self.last_error = Some(e);
                }
            }
            ui.monospace(format!(
                "Mesh element size: {:.2} mm (tet4)",
                self.l_bracket.mesh_size_m * 1000.0
            ));
            ui.monospace(format!(
                "Applied load: {:.1} N on LoadFace_01",
                self.l_bracket.load_magnitude_n
            ));
            ui.monospace("Fixed support: FixedSupport_01");
            ui.horizontal(|ui| {
                ui.label("Output dir:");
                ui.add(
                    egui::TextEdit::singleline(&mut self.results_out_dir_text).desired_width(260.0),
                );
            });
            ui.horizontal(|ui| {
                if ui_kit::secondary_button(ui, "Run Preflight Checks", t, density).clicked() {
                    let issues = self.run_preflight();
                    self.last_message = if issues.is_empty() {
                        "Preflight OK — setup valid (exact solve requires OCCT + Gmsh external workers)."
                            .to_string()
                    } else {
                        format!("Preflight found {} issue(s).", issues.len())
                    };
                }
                let can_run = true; // registry queues when busy
                if ui
                    .add_enabled(
                        can_run,
                        egui::Button::new("Run Structural Analysis"),
                    )
                    .clicked()
                {
                    let _ = self.start_analysis_job();
                }
            });
            for issue in &self.preflight_issues {
                ui.label(egui::RichText::new(format!("• {issue}")).small().color(t.warning));
            }
        });
    }

    fn draw_mesh_study_tab(&mut self, ui: &mut egui::Ui, t: &Tokens, density: Density) {
        ui_kit::card(ui, t, density, |ui| {
            ui.label(
                egui::RichText::new("AUTOMATED MESH CONVERGENCE CONFIG")
                    .small()
                    .color(t.text_muted),
            );
            let mut init_mm = self.mesh_study_cfg.initial_size_m * 1000.0;
            if ui_kit::property_slider(ui, "Initial Size", &mut init_mm, 1.5..=15.0, " mm", t).changed() {
                self.mesh_study_cfg.initial_size_m = init_mm / 1000.0;
            }
            ui_kit::property_slider(
                ui,
                "Refinement Factor",
                &mut self.mesh_study_cfg.refinement_factor,
                1.2..=2.5,
                "×",
                t,
            );
            ui_kit::property_slider(
                ui,
                "Disp Tol",
                &mut self.mesh_study_cfg.displacement_tol_percent,
                0.2..=10.0,
                "%",
                t,
            );
            ui_kit::property_slider(
                ui,
                "Stress Tol",
                &mut self.mesh_study_cfg.stress_tol_percent,
                0.5..=20.0,
                "%",
                t,
            );
            ui.horizontal(|ui| {
                ui.label("Levels:");
                for lv in [3usize, 4, 5] {
                    ui.selectable_value(&mut self.mesh_study_cfg.levels, lv, format!("{lv}"));
                }
            });
            ui.horizontal(|ui| {
                match self.mesh_study_cfg.validate() {
                    Ok(()) => ui_kit::status_badge(ui, "CONFIG VALID", BadgeTone::Success, t),
                    Err(e) => {
                        ui.label(egui::RichText::new(e.to_string()).small().color(t.error));
                        ui_kit::status_badge(ui, "INVALID", BadgeTone::Error, t)
                    }
                };
                let can_run = self.mesh_study_cfg.validate().is_ok(); // registry queues when busy
                if ui
                    .add_enabled(can_run, egui::Button::new("Run Mesh Study"))
                    .clicked()
                {
                    let _ = self.start_mesh_study_job();
                }
            });
        });
        if let Some(rep) = &self.mesh_study_report {
            ui.add_space(6.0);
            ui_kit::card(ui, t, density, |ui| {
                let disp_pts: Vec<(f64, f64)> = rep
                    .levels
                    .iter()
                    .map(|l| (l.element_count as f64, l.max_displacement_m * 1e6))
                    .collect();
                styled_line_plot(
                    ui,
                    "mesh_study_disp_plot",
                    "max U (µm)",
                    &disp_pts,
                    "element count",
                    "max U (µm)",
                    &StyledPlotConfig {
                        height: 140.0,
                        ..Default::default()
                    },
                );
                let stress_pts: Vec<(f64, f64)> = rep
                    .levels
                    .iter()
                    .map(|l| (l.element_count as f64, l.max_von_mises_pa * 1e-6))
                    .collect();
                styled_line_plot(
                    ui,
                    "mesh_study_stress_plot",
                    "max σ_vm (MPa)",
                    &stress_pts,
                    "element count",
                    "max σ_vm (MPa)",
                    &StyledPlotConfig {
                        height: 140.0,
                        ..Default::default()
                    },
                );
                match &rep.richardson_displacement {
                    Some(rd) => ui.monospace(format!(
                        "Displacement GCI: {:.3}% (p={:.2}, ext={:.3e} m)",
                        rd.gci_fine_percent, rd.observed_order, rd.extrapolated_value
                    )),
                    None => ui.small("Displacement Richardson/GCI omitted (non-monotonic or insufficient asymptotic range)."),
                };
                match &rep.richardson_stress {
                    Some(rs) => ui.monospace(format!(
                        "Peak stress GCI: {:.3}% (p={:.2}, ext={:.3e} Pa)",
                        rs.gci_fine_percent, rs.observed_order, rs.extrapolated_value
                    )),
                    None => ui.small("Peak stress Richardson/GCI omitted (possible singularity or non-monotonic sequence)."),
                };
                for w in &rep.warnings {
                    ui.label(egui::RichText::new(format!("⚠ {w}")).small().color(t.warning));
                }
                // §10.4/§10.5 convergence verdicts stored in the report
                // at run time: overall plus each quantity at its own
                // tolerance, read as recorded, never recomputed here.
                ui.separator();
                egui::CollapsingHeader::new("Convergence verdict (§10.4)")
                    .id_salt("mesh_study_convergence")
                    .default_open(true)
                    .show(ui, |ui| {
                        draw_display_rows(
                            ui,
                            &crate::cad_rows::mesh_study_convergence_rows(Some(rep)),
                            t,
                        );
                    });
                // §10.5 peak-stress growth diagnostic stored in the
                // report at run time, with each level's recorded peak
                // element/centroid; read as recorded, never recomputed
                // here. A legacy report without the assessment renders
                // UNAVAILABLE, never assumed settling or converged.
                ui.separator();
                egui::CollapsingHeader::new("Peak-stress growth (§10.5)")
                    .id_salt("peak_stress_growth_mesh_study")
                    .default_open(true)
                    .show(ui, |ui| {
                        draw_display_rows(
                            ui,
                            &crate::cad_rows::peak_stress_growth_rows(
                                rep.peak_stress_growth.as_ref(),
                                &rep.levels,
                            ),
                            t,
                        );
                    });
                // §10.2 quality and §10.1 mesh provenance embedded per
                // level at run time; a legacy report without either
                // renders UNAVAILABLE, never assumed good or traced.
                for level in &rep.levels {
                    egui::CollapsingHeader::new(format!("Mesh provenance — {}", level.label))
                        .id_salt(format!("mesh_provenance_level_{}", level.label))
                        .show(ui, |ui| {
                            draw_display_rows(
                                ui,
                                &crate::cad_rows::mesh_provenance_rows(
                                    level.mesh_provenance.as_ref(),
                                ),
                                t,
                            );
                        });
                    egui::CollapsingHeader::new(format!("Mesh quality — {}", level.label))
                        .id_salt(format!("mesh_quality_level_{}", level.label))
                        .show(ui, |ui| {
                            draw_display_rows(
                                ui,
                                &crate::cad_rows::mesh_quality_rows(level.quality.as_ref()),
                                t,
                            );
                        });
                }
            });
        } else {
            ui.small("No mesh study executed on this session. External OCCT + Gmsh workers are required for live multi-level refinement.");
        }
    }

    fn draw_results_tab(&mut self, ui: &mut egui::Ui, t: &Tokens, density: Density) {
        ui_kit::card(ui, t, density, |ui| {
            ui.label(
                egui::RichText::new("ANALYSIS & CONVERGENCE STATUS")
                    .small()
                    .color(t.text_muted),
            );
            match &self.analysis_status {
                AnalysisStatus::NoAnalysis => {
                    ui.label("No structural analysis run yet. Use 'Run Structural Analysis' or load a saved results.json.");
                }
                AnalysisStatus::Current {
                    geometry_hash,
                    setup_hash,
                } => {
                    ui_kit::status_badge(ui, "CURRENT", BadgeTone::Success, t);
                    ui.monospace(format!("geom={:.12} setup={:.12}", geometry_hash, setup_hash));
                }
                AnalysisStatus::Stale { reason } | AnalysisStatus::StaleBound { reason, .. } => {
                    ui_kit::status_badge(ui, "STALE", BadgeTone::Warning, t);
                    ui.label(egui::RichText::new(reason).color(t.warning));
                }
                AnalysisStatus::Failed { reason } => {
                    ui_kit::status_badge(ui, "FAILED", BadgeTone::Error, t);
                    ui.label(egui::RichText::new(reason).color(t.error));
                }
                AnalysisStatus::Unverified { reason } => {
                    ui_kit::status_badge(ui, "UNVERIFIED", BadgeTone::Warning, t);
                    ui.label(egui::RichText::new(reason).color(t.warning));
                }
            }
            ui.separator();
            ui.horizontal(|ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut self.results_path_text).desired_width(320.0),
                );
                if ui_kit::secondary_button(ui, "Load results.json", t, density).clicked() {
                    let p = PathBuf::from(self.results_path_text.trim());
                    if let Err(e) = self.load_results_from_path(&p) {
                        self.last_error = Some(e);
                    }
                }
            });
            if let Some(res) = &self.loaded_results {
                let r = &res.run.results;
                let force_res = (0..3)
                    .map(|k| r.reaction_sum_n[k] + r.applied_load_sum_n[k])
                    .fold(0.0_f64, |acc, v| acc + v * v)
                    .sqrt();
                let mom_res = (0..3)
                    .map(|k| r.reaction_moment_sum_nm[k] + r.applied_load_moment_sum_nm[k])
                    .fold(0.0_f64, |acc, v| acc + v * v)
                    .sqrt();
                ui.separator();
                ui.monospace(format!("Run ID: {}", res.run.receipt.run_id));
                ui.monospace(format!(
                    "Max displacement: {:.4} mm",
                    r.max_displacement_m * 1e3
                ));
                ui.monospace(format!(
                    "Max von Mises (elemental): {:.2} MPa",
                    r.max_von_mises_pa * 1e-6
                ));
                ui.monospace(format!(
                    "Equilibrium residual: |ΣF| = {:.3e} N, |ΣM| = {:.3e} N·m",
                    force_res, mom_res
                ));
                let fos_text = res
                    .failure
                    .min_safety_factor
                    .map(|v| format!("{v:.3}"))
                    .unwrap_or_else(|| "n/a".into());
                let req_text = res
                    .failure
                    .required_safety_factor
                    .map(|v| format!("{v:.2}"))
                    .unwrap_or_else(|| "n/a".into());
                let acc_text = res
                    .failure
                    .all_accepted
                    .map(|v| if v { "yes" } else { "no" })
                    .unwrap_or("n/a");
                ui.monospace(format!(
                    "Failure summary ({:?}): min FoS = {} (req {}), accepted = {}",
                    res.failure.criterion,
                    fos_text,
                    req_text,
                    acc_text
                ));
                ui.small("Stress values shown directly from elemental Tet4 outputs (unaveraged).");
                ui.separator();
                let rows: Vec<_> = crate::cad_rows::equilibrium_rows(res.equilibrium.as_ref())
                    .into_iter()
                    .chain(crate::cad_rows::provenance_rows(res.provenance.as_ref()))
                    .collect();
                draw_display_rows(ui, &rows, t);
            }
            // Run receipt embedded in the loaded results, read as
            // recorded (never recomputed here); its headline maxima
            // are cross-checked against the loaded results. With
            // nothing loaded the section still shows, as explicit
            // UNAVAILABLE.
            ui.separator();
            egui::CollapsingHeader::new("Run receipt")
                .id_salt("run_receipt_loaded_results")
                .default_open(true)
                .show(ui, |ui| {
                    draw_display_rows(
                        ui,
                        &crate::cad_rows::run_receipt_rows(
                            self.loaded_results
                                .as_ref()
                                .map(|res| &res.run.receipt),
                            self.loaded_results
                                .as_ref()
                                .map(|res| &res.run.results),
                        ),
                        t,
                    );
                });
            // Result fields embedded in the loaded results, cross-checked
            // against the stored displacement/stress fields and the
            // embedded scene mesh (PLAN_55 P3). With nothing loaded the
            // section still shows, as explicit UNAVAILABLE.
            ui.separator();
            egui::CollapsingHeader::new("Result fields")
                .id_salt("result_fields_loaded_results")
                .default_open(true)
                .show(ui, |ui| {
                    draw_display_rows(
                        ui,
                        &crate::cad_rows::result_field_rows(
                            self.loaded_results
                                .as_ref()
                                .map(|res| &res.run.results),
                            self.loaded_results
                                .as_ref()
                                .map(|res| &res.scene.mesh),
                        ),
                        t,
                    );
                });
            // §10.1 mesh provenance embedded in the loaded results,
            // read as recorded (never recomputed here). Both ingest
            // sites — a completed analysis job and loading a saved
            // results file — populate `loaded_results`, so this covers
            // both. With nothing loaded, or a legacy results file
            // without the record, the section still shows, as explicit
            // UNAVAILABLE.
            ui.separator();
            egui::CollapsingHeader::new("Mesh provenance (§10.1)")
                .id_salt("mesh_provenance_loaded_results")
                .default_open(true)
                .show(ui, |ui| {
                    draw_display_rows(
                        ui,
                        &crate::cad_rows::mesh_provenance_rows(
                            self.loaded_results
                                .as_ref()
                                .and_then(|res| res.mesh_provenance.as_ref()),
                        ),
                        t,
                    );
                });
            // §10.2 quality of the solved mesh embedded in the loaded
            // results (computed once at ingest). With nothing loaded the
            // section still shows, as explicit UNAVAILABLE.
            ui.separator();
            egui::CollapsingHeader::new("Mesh quality (§10.2)")
                .id_salt("mesh_quality_loaded_results")
                .default_open(true)
                .show(ui, |ui| {
                    draw_display_rows(
                        ui,
                        &crate::cad_rows::mesh_quality_rows(self.loaded_mesh_quality.as_ref()),
                        t,
                    );
                });
            // §10.5 labelled peaks of the loaded elemental von Mises
            // field (computed once at ingest), against the singular
            // regions named from the loaded scene data; naming rows
            // below state what was named and what is UNAVAILABLE
            // (re-entrant corners, persistent face names). With
            // nothing loaded the section still shows, as explicit
            // UNAVAILABLE.
            ui.separator();
            egui::CollapsingHeader::new("Stress singularity (§10.5)")
                .id_salt("stress_singularity_loaded_results")
                .default_open(true)
                .show(ui, |ui| {
                    let rows: Vec<_> = crate::cad_rows::stress_singularity_rows(
                        self.loaded_stress_summary.as_ref(),
                    )
                    .into_iter()
                    .chain(crate::cad_rows::singular_region_naming_rows(
                        self.loaded_singular_naming.as_ref(),
                    ))
                    .collect();
                    draw_display_rows(ui, &rows, t);
                });
            // Failure assessment embedded in the loaded results, read
            // as recorded; the one-line summary above stays. With
            // nothing loaded the section still shows, as explicit
            // UNAVAILABLE.
            ui.separator();
            egui::CollapsingHeader::new("Failure assessment")
                .id_salt("failure_assessment_loaded_results")
                .default_open(true)
                .show(ui, |ui| {
                    draw_display_rows(
                        ui,
                        &crate::cad_rows::failure_summary_rows(
                            self.loaded_results.as_ref().map(|res| &res.failure),
                        ),
                        t,
                    );
                });
            // Face-binding audit embedded in the loaded results, read
            // as recorded, so the CAD-face → mesh-surface association
            // behind supports/loads can be checked. With nothing
            // loaded the section still shows, as explicit
            // UNAVAILABLE.
            ui.separator();
            egui::CollapsingHeader::new("Face bindings (CAD → mesh)")
                .id_salt("face_bindings_loaded_results")
                .default_open(true)
                .show(ui, |ui| {
                    draw_display_rows(
                        ui,
                        &crate::cad_rows::face_binding_rows(
                            self.loaded_results
                                .as_ref()
                                .map(|res| res.face_bindings.as_slice()),
                        ),
                        t,
                    );
                });
            ui.add_space(4.0);
            ui.small("Note: Independent CalculiX (ccx) verification is not yet executed on hosts without ccx.");
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use blackbird_cad::document::FaceAnchor;
    use blackbird_cad::document_kernel::FaceLoadSpec;
    use crate::cad_workspace::PersistentSelection;

    /// Panel whose support + load references both resolve to real named
    /// face selections (the genuinely-valid setup preflight must pass).
    fn valid_panel() -> CadPanelState {
        let mut panel = CadPanelState::new();
        assign_face(&mut panel, "FixedSupport_01", "kernel_face_fixed");
        assign_face(&mut panel, "LoadFace_01", "kernel_face_load");
        panel
    }


    #[test]
    fn materials_dir_resolves_repo_materials_not_data_materials() {
        let root = std::env::temp_dir().join(format!(
            "bb-materials-resolve-{}",
            std::process::id()
        ));
        let nested = root.join("crates/blackbird-ui");
        std::fs::create_dir_all(root.join("materials")).unwrap();
        std::fs::create_dir_all(&nested).unwrap();
        let resolved = resolve_materials_dir(&[nested]);
        assert_eq!(resolved, root.join("materials"));
        assert!(!resolved.ends_with("data/materials"));
        // No ancestor library: plain GUI/CLI default, never data/materials.
        assert_eq!(
            resolve_materials_dir(&[PathBuf::from("/nonexistent-bb-start")]),
            PathBuf::from("materials")
        );
        std::fs::remove_dir_all(&root).ok();
    }

    fn assign_face(panel: &mut CadPanelState, name: &str, kernel_id: &str) {
        panel.selection.select(TopologyEntityKind::Face, kernel_id, false);
        panel.selection.assign_name(name).unwrap();
    }

    fn structural_mut(panel: &mut CadPanelState) -> &mut blackbird_cad::document_kernel::StructuralSetup {
        panel
            .doc
            .engineering
            .as_mut()
            .unwrap()
            .structural
            .as_mut()
            .unwrap()
    }

    fn face_anchor(feature_id: Option<String>) -> FaceAnchor {
        FaceAnchor {
            name: String::new(),
            area_m2: 1.0e-4,
            centroid_m: [0.0, 0.0, 0.0],
            normal: [1.0, 0.0, 0.0],
            adjacent_faces: 4,
            feature_id,
            generation: 0,
        }
    }

    #[test]
    fn picked_face_forms_named_selection_that_passes_b1_preflight() {
        // Plan 12H §7 slice C1: a provenance-checked face pick, applied to
        // the selection state and named, must satisfy the same fail-closed
        // B1 preflight shape as manual kernel-ID entry.
        use blackbird_cad::kernel::TessellationProvenance;
        use blackbird_cad::picking::{pick_face, PickRay, PickableTessellation};
        use blackbird_cad::selection::SelectionKind;

        let tessellation = PickableTessellation {
            part_id: "bracket".into(),
            geometry_revision: "rev-1".into(),
            positions_m: vec![
                [0.0, 0.0, 0.0],
                [0.1, 0.0, 0.0],
                [0.1, 0.1, 0.0],
                [0.0, 0.1, 0.0],
            ],
            triangles: vec![[0, 1, 2], [0, 2, 3]],
            provenance: Some(TessellationProvenance {
                triangle_face_ids: vec![3, 3],
            }),
        };
        let pick = pick_face(
            &tessellation,
            "bracket",
            "rev-1",
            &PickRay::new([0.025, 0.025, 0.05], [0.0, 0.0, -1.0]).unwrap(),
            SelectionKind::Face,
        )
        .unwrap()
        .unwrap();
        assert_eq!(pick.kernel_id, "F3");

        let mut panel = CadPanelState::new();
        panel.selection.apply_face_pick(&pick, false);
        panel.selection.assign_name("FixedSupport_01").unwrap();
        assign_face(&mut panel, "LoadFace_01", "kernel_face_load");
        let named = &panel.selection.named_selections[0];
        assert_eq!(named.kind, TopologyEntityKind::Face);
        assert_eq!(named.kernel_id.as_deref(), Some("F3"));
        assert_eq!(named.status, SelectionResolveStatus::Resolved);
        assert!(
            panel.run_preflight().is_empty(),
            "{:?}",
            panel.preflight_issues
        );
    }

    /// Synthetic exact report: two coplanar quads in z=0, face 7 spanning
    /// x 0..0.6 and face 9 spanning x 0.6..1 (y 0..1), with provenance.
    fn synthetic_exact_report(panel: &CadPanelState, provenance: bool) -> ExactRecomputeReport {
        use blackbird_cad::document::EvaluatedShape;
        use blackbird_cad::kernel::{KernelFace, KernelTopology, TessellationProvenance};

        let face = |kernel_id: usize, area_m2: f64, centroid_x: f64| KernelFace {
            kernel_id,
            surface_type: "plane".into(),
            area_m2,
            centroid_m: [centroid_x, 0.5, 0.0],
            normal: [0.0, 0.0, 1.0],
            edge_ids: vec![],
            adjacent_face_ids: vec![],
        };
        ExactRecomputeReport {
            part_id: panel.part_id.clone(),
            statuses: vec![],
            active_feature_count: 0,
            shape: Some(EvaluatedShape {
                positions_m: vec![
                    [0.0, 0.0, 0.0],
                    [0.6, 0.0, 0.0],
                    [0.6, 1.0, 0.0],
                    [0.0, 1.0, 0.0],
                    [0.6, 0.0, 0.0],
                    [1.0, 0.0, 0.0],
                    [1.0, 1.0, 0.0],
                    [0.6, 1.0, 0.0],
                ],
                triangles: vec![[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]],
                closed: false,
                evaluator: "synthetic-test".into(),
            }),
            topology: Some(KernelTopology {
                valid: true,
                solid_count: 1,
                volume_m3: 0.0,
                area_m2: 1.0,
                bbox_min_m: [0.0, 0.0, 0.0],
                bbox_max_m: [1.0, 1.0, 0.0],
                faces: vec![face(7, 0.6, 0.3), face(9, 0.4, 0.8)],
                edges: vec![],
            }),
            step_path: None,
            body_hash: Some("rev-test-1".into()),
            tessellation_provenance: provenance.then(|| TessellationProvenance {
                triangle_face_ids: vec![7, 7, 9, 9],
            }),
            names: vec![],
            backend: "synthetic-test".into(),
        }
    }

    /// Panel with the synthetic report installed and the pick camera on
    /// +Z looking at the quads, so screen right is +X and up is +Y.
    fn pick_panel(provenance: bool) -> CadPanelState {
        let mut panel = CadPanelState::new();
        let report = synthetic_exact_report(&panel, provenance);
        let _ = panel.install_exact_report(report);
        panel.pick_camera.azimuth_rad = std::f32::consts::FRAC_PI_2;
        panel.pick_camera.elevation_rad = 0.0;
        panel
    }

    fn uv_for(panel: &CadPanelState, point: [f32; 3]) -> (f32, f32) {
        let clip = panel.pick_camera.view_proj(1.0) * glam::Vec3::from(point).extend(1.0);
        let ndc = clip.truncate() / clip.w;
        ((ndc.x + 1.0) * 0.5, (1.0 - ndc.y) * 0.5)
    }

    #[test]
    fn install_exact_report_rebinds_anchors_and_selection_status() {
        let mut panel = CadPanelState::new();
        // Isolate the synthetic anchors below from the preview anchors.
        panel.doc.topological_names.anchors.clear();
        // Anchors: support matches synthetic face 7 (area edited in
        // tolerance), load matches no face in the report.
        let anchor = |name: &str, area_m2: f64, centroid_m: [f64; 3]| FaceAnchor {
            name: name.into(),
            area_m2,
            centroid_m,
            normal: [0.0, 0.0, 1.0],
            adjacent_faces: 0,
            feature_id: None,
            generation: 0,
        };
        panel.doc.topological_names.anchors.insert(
            "support".into(),
            anchor("support", 0.59, [0.3, 0.5, 0.0]),
        );
        panel.doc.topological_names.anchors.insert(
            "load".into(),
            anchor("load", 0.6, [0.3, 0.5, -0.5]),
        );
        for (name, id) in [("support", "F1"), ("load", "F2")] {
            panel.selection.named_selections.push(PersistentSelection {
                name: name.into(),
                kind: TopologyEntityKind::Face,
                kernel_id: Some(id.into()),
                status: SelectionResolveStatus::Resolved,
            });
        }
        let report = synthetic_exact_report(&panel, true);
        let naming = panel
            .install_exact_report(report)
            .expect("rebind report from install");
        assert_eq!((naming.resolved, naming.lost), (1, 1));
        assert_eq!(panel.doc.topological_names.anchors["support"].area_m2, 0.6);
        assert_eq!(panel.doc.topological_names.anchors["support"].generation, 1);
        let by_name = |n: &str| {
            panel
                .selection
                .named_selections
                .iter()
                .find(|s| s.name == n)
                .unwrap()
        };
        assert_eq!(by_name("support").status, SelectionResolveStatus::Resolved);
        assert_eq!(by_name("support").kernel_id.as_deref(), Some("F7"));
        assert_eq!(by_name("load").status, SelectionResolveStatus::Lost);
        assert!(by_name("load").kernel_id.is_none());
        assert!(panel.is_dirty, "rebound anchor geometry must dirty the doc");
    }

    #[test]
    fn manual_kernel_id_entry_is_validated_against_exact_topology() {
        use blackbird_cad::kernel::KernelEdge;

        // No exact report: typed ID refuses, nothing selected/named.
        let mut panel = CadPanelState::new();
        panel.manual_entity_id = "F7".into();
        let err = panel.select_manual_entity().unwrap_err();
        assert!(err.contains("topology_manual_exact_report_unavailable"), "{err}");
        assert!(panel.selection.active_items.is_empty());
        assert!(panel.assign_selection_name().is_err());
        assert!(panel.selection.named_selections.is_empty());

        // Synthetic topology: faces F7/F9; add edge E5.
        let mut panel = pick_panel(true);
        panel
            .exact_report
            .as_mut()
            .unwrap()
            .topology
            .as_mut()
            .unwrap()
            .edges
            .push(KernelEdge {
                kernel_id: 5,
                curve_type: "line".into(),
                length_m: 1.0,
                midpoint_m: [0.0, 0.0, 0.0],
                tangent: [1.0, 0.0, 0.0],
                face_ids: vec![7],
            });

        // Nonexistent / malformed IDs refuse and leave selection unchanged.
        for bad in ["F99", "Face_A", "F", "F-1", ""] {
            panel.manual_entity_id = bad.into();
            assert!(panel.select_manual_entity().is_err(), "{bad}");
            assert!(panel.selection.active_items.is_empty(), "{bad}");
        }
        // Vertex/Body cannot be verified: refuse by name.
        panel.selection_filter = TopologyEntityKind::Vertex;
        panel.manual_entity_id = "V1".into();
        let err = panel.select_manual_entity().unwrap_err();
        assert!(err.contains("topology_manual_unsupported_kind"), "{err}");

        // Existing face (bare number canonicalises) and edge select.
        panel.selection_filter = TopologyEntityKind::Face;
        panel.manual_entity_id = "7".into();
        assert_eq!(panel.select_manual_entity().unwrap(), "F7");
        panel.new_selection_name = "FixedSupport_01".into();
        panel.assign_selection_name().unwrap();
        assert_eq!(
            panel.selection.named_selections[0].status,
            SelectionResolveStatus::Resolved
        );
        panel.selection_filter = TopologyEntityKind::Edge;
        panel.manual_entity_id = "E5".into();
        assert_eq!(panel.select_manual_entity().unwrap(), "E5");
        panel.manual_entity_id = "E6".into();
        assert!(panel.select_manual_entity().is_err());
        assert_eq!(
            panel.selection.active_items,
            vec![(TopologyEntityKind::Edge, "E5".to_string())],
            "refusal keeps prior selection"
        );

        // Stale report refuses even a real ID.
        panel.selection_filter = TopologyEntityKind::Face;
        panel.manual_entity_id = "F9".into();
        panel.exact_report_geometry_hash = Some("stale-hash".into());
        let err = panel.select_manual_entity().unwrap_err();
        assert!(err.contains("topology_manual_stale_revision"), "{err}");
    }

    #[test]
    fn assign_selection_name_overwrite_needs_second_identical_click() {
        let mut panel = pick_panel(true);
        panel.manual_entity_id = "F7".into();
        panel.select_manual_entity().unwrap();
        panel.new_selection_name = "FixedSupport_01".into();
        panel.assign_selection_name().unwrap();

        panel.manual_entity_id = "F9".into();
        panel.select_manual_entity().unwrap();
        let err = panel.assign_selection_name().unwrap_err();
        assert!(err.contains("Click Assign again to confirm"), "{err}");
        assert_eq!(
            panel.selection.named_selections[0].kernel_id.as_deref(),
            Some("F7")
        );
        // Identical repeat confirms.
        panel.assign_selection_name().unwrap();
        assert_eq!(
            panel.selection.named_selections[0].kernel_id.as_deref(),
            Some("F9")
        );
        assert!(panel.pending_selection_overwrite.is_none());
    }

    #[test]
    fn viewport_click_picks_face_adds_replaces_and_miss_clears() {
        // Plan 12H §7.2 slice C2 headless click path: centre click picks
        // the face under it, Ctrl/Cmd-click adds, plain click replaces,
        // miss clears unless additive.
        let mut panel = pick_panel(true);

        let pick = panel.pick_at_uv(0.5, 0.5, 1.0, false).unwrap().unwrap();
        assert_eq!(pick.kernel_id, "F7");
        assert_eq!(
            panel.selection.active_items,
            vec![(TopologyEntityKind::Face, "F7".to_string())]
        );
        let summary = panel.picked_face_summary().unwrap();
        assert!(
            summary.contains("F7") && summary.contains("0.600000"),
            "{summary}"
        );

        let (u, v) = uv_for(&panel, [0.8, 0.5, 0.0]);
        let pick = panel.pick_at_uv(u, v, 1.0, true).unwrap().unwrap();
        assert_eq!(pick.kernel_id, "F9");
        assert_eq!(panel.selection.active_items.len(), 2);

        // Plain click replaces the additive selection.
        panel.pick_at_uv(u, v, 1.0, false).unwrap().unwrap();
        assert_eq!(
            panel.selection.active_items,
            vec![(TopologyEntityKind::Face, "F9".to_string())]
        );

        // Additive miss keeps the selection; plain miss clears it.
        assert!(panel.pick_at_uv(0.02, 0.02, 1.0, true).unwrap().is_none());
        assert_eq!(panel.selection.active_items.len(), 1);
        assert!(panel.pick_at_uv(0.02, 0.02, 1.0, false).unwrap().is_none());
        assert!(panel.selection.active_items.is_empty());
        assert!(panel.last_pick.is_none());
    }

    #[test]
    fn viewport_click_refuses_stale_provenance_less_and_missing_report_by_name() {
        // No exact report installed.
        let mut panel = CadPanelState::new();
        let err = panel.pick_at_uv(0.5, 0.5, 1.0, false).unwrap_err();
        assert!(err.contains("picking_exact_report_unavailable"), "{err}");
        assert_eq!(panel.last_error.as_deref(), Some(err.as_str()));

        // Provenance unavailable: refused by name, nothing selected.
        let mut panel = pick_panel(false);
        let err = panel.pick_at_uv(0.5, 0.5, 1.0, false).unwrap_err();
        assert!(err.contains("picking_provenance_unavailable"), "{err}");
        assert!(panel.selection.active_items.is_empty());

        // Document mutated behind the panel's back after install: the
        // geometry-hash stamp makes the report stale and the click is
        // refused without touching the existing selection.
        let mut panel = pick_panel(true);
        panel.pick_at_uv(0.5, 0.5, 1.0, false).unwrap().unwrap();
        panel.doc.parts[0].name.push_str(" edited");
        let err = panel.pick_at_uv(0.5, 0.5, 1.0, false).unwrap_err();
        assert!(err.contains("picking_stale_revision"), "{err}");
        assert_eq!(
            panel.selection.active_items,
            vec![(TopologyEntityKind::Face, "F7".to_string())]
        );
    }

    #[test]
    fn document_mutation_paths_clear_the_exact_report() {
        let mut panel = pick_panel(true);
        assert!(panel.exact_report.is_some());
        panel.rebuild_l_bracket().unwrap();
        assert!(panel.exact_report.is_none());
        assert!(panel.exact_report_geometry_hash.is_none());
        let err = panel.pick_at_uv(0.5, 0.5, 1.0, false).unwrap_err();
        assert!(err.contains("picking_exact_report_unavailable"), "{err}");
    }

    #[test]
    fn cad_panel_rebuilds_bracket_suppresses_feature_and_invalidates_analysis() {
        let mut panel = valid_panel();
        assert_eq!(panel.doc.parts[0].features.len(), 3);
        panel.analysis_status = AnalysisStatus::Current {
            geometry_hash: panel.geometry_hash(),
            setup_hash: panel.setup_hash(),
        };
        assert!(!panel.analysis_status.is_stale());

        panel.l_bracket.base_length_m = 0.100;
        panel.rebuild_l_bracket().unwrap();
        assert!(panel.is_dirty);
        assert!(panel.analysis_status.is_stale());
        assert!(panel.preflight_issues.is_empty());

        let hole_id = panel.doc.parts[0].features[1].id.clone();
        panel.toggle_feature_suppression(&hole_id).unwrap();
        assert!(panel.doc.parts[0].features[1].suppressed);
        panel.undo().unwrap();
        assert!(!panel.doc.parts[0].features[1].suppressed);
    }

    #[test]
    fn cad_panel_rejects_invalid_bracket_without_corrupting_doc() {
        let mut panel = CadPanelState::new();
        let prev_hash = panel.geometry_hash();
        let built = panel.l_bracket.clone();
        panel.l_bracket.wall_thickness_m = panel.l_bracket.base_length_m;
        let err = panel.rebuild_l_bracket().unwrap_err();
        assert!(err.contains("reverted"), "{err}");
        assert_eq!(panel.geometry_hash(), prev_hash);
        // Failed rebuild must not leave mutated params clean: they
        // revert to the last built set, dirty state untouched.
        assert_eq!(panel.l_bracket, built);
        assert!(!panel.is_dirty);

        // A prior successful (dirty) rebuild is the revert target,
        // and its dirty flag survives a later failed attempt.
        panel.l_bracket.base_length_m = 0.100;
        panel.rebuild_l_bracket().unwrap();
        assert!(panel.is_dirty);
        panel.l_bracket.wall_thickness_m = panel.l_bracket.base_length_m;
        assert!(panel.rebuild_l_bracket().is_err());
        assert_eq!(panel.l_bracket.base_length_m, 0.100);
        assert_eq!(panel.l_bracket.wall_thickness_m, built.wall_thickness_m);
        assert!(panel.is_dirty);
    }

    #[test]
    fn cad_panel_persists_document_safely_and_clears_dirty_flag() {
        let mut panel = CadPanelState::new();
        let dir = std::env::temp_dir().join("blackbird_cad_panel_test");
        let path = dir.join("bracket.bbdoc.json");
        panel.is_dirty = true;
        panel.save_document(&path).unwrap();
        assert!(!panel.is_dirty);
        assert!(!path.with_extension("bbdoc.tmp").exists());

        panel.l_bracket.hole_count = 3;
        panel.rebuild_l_bracket().unwrap();
        assert!(panel.is_dirty);
        assert_eq!(panel.doc.parts[0].features.len(), 4);

        panel.open_document(&path).unwrap();
        assert!(!panel.is_dirty);
        assert_eq!(panel.doc.parts[0].features.len(), 3);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn open_document_resyncs_bracket_dimension_sliders() {
        // Regression: editing Base Length to 200 mm, then Open Doc on the
        // saved 80 mm CURRENT document, left the slider showing 200 mm.
        // Every dimension (and hole count/material/mesh/load) must resync
        // from the opened document, not the previous in-memory bracket.
        let dir = save_test_dir("slider_resync");
        let path = dir.join("bracket.bbdoc.json");
        let mut panel = CadPanelState::new();
        let saved = LBracketParams {
            base_length_m: 0.080,
            base_width_m: 0.060,
            base_thickness_m: 0.012,
            wall_height_m: 0.070,
            wall_thickness_m: 0.014,
            hole_diameter_m: 0.010,
            hole_count: 3,
            edge_clearance_m: 0.010,
            material: "Steel A36".to_string(),
            mesh_size_m: 0.003,
            load_magnitude_n: 250.0,
        };
        panel.l_bracket = saved.clone();
        panel.rebuild_l_bracket().unwrap();
        panel.save_document(&path).unwrap();

        // Move every slider away from the saved document, as the live
        // 200 mm edit did, and rebuild so panel and document agree at 200.
        panel.l_bracket = LBracketParams {
            base_length_m: 0.200,
            base_width_m: 0.040,
            base_thickness_m: 0.010,
            wall_height_m: 0.050,
            wall_thickness_m: 0.010,
            hole_diameter_m: 0.008,
            hole_count: 2,
            edge_clearance_m: 0.008,
            material: "Al 7075-T6".to_string(),
            mesh_size_m: 0.004,
            load_magnitude_n: 150.0,
        };
        panel.rebuild_l_bracket().unwrap();
        assert_eq!(panel.l_bracket.base_length_m, 0.200);

        panel.open_document(&path).unwrap();
        assert_eq!(panel.l_bracket, saved);
        let _ = std::fs::remove_dir_all(&dir);
    }

    fn save_test_dir(name: &str) -> PathBuf {
        let dir = unique_sibling_path(
            &std::env::temp_dir().join(format!("{name}.bbdoc.json")),
            "testdir",
        );
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn dir_entry_names(dir: &Path) -> Vec<String> {
        let mut names: Vec<String> = std::fs::read_dir(dir)
            .unwrap()
            .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
            .collect();
        names.sort();
        names
    }

    #[test]
    fn save_round_trip_preserves_features_engineering_anchors_and_sketch() {
        let dir = save_test_dir("round_trip");
        let path = dir.join("bracket.bbdoc.json");
        let mut panel = valid_panel();
        // Persisted topological anchor (the UI named-selection list itself
        // is panel state and honestly does not persist; see save_document).
        let mut anchor = face_anchor(Some(panel.doc.parts[0].features[0].id.clone()));
        anchor.name = "FixedSupport_01".to_string();
        panel
            .doc
            .topological_names
            .anchors
            .insert("FixedSupport_01".to_string(), anchor);
        panel
            .sketch
            .editor
            .add_rectangle([0.0, 0.0], [0.05, 0.03])
            .unwrap();
        let expected_profile = panel.sketch.editor.profile.clone();
        assert!(!expected_profile.points.is_empty());
        let expected_parts = panel.doc.parts.clone();
        let expected_engineering = panel.doc.engineering.clone();
        let expected_hash = panel.geometry_hash();

        panel.save_document(&path).unwrap();
        // Temp file cleaned up: only the destination remains.
        assert_eq!(dir_entry_names(&dir), vec!["bracket.bbdoc.json"]);
        let saved_bytes = std::fs::read(&path).unwrap();
        assert!(String::from_utf8_lossy(&saved_bytes).contains("\"sketches\""));

        let mut reopened = CadPanelState::new();
        reopened.open_document(&path).unwrap();
        assert_eq!(reopened.doc.parts, expected_parts);
        assert_eq!(reopened.doc.engineering, expected_engineering);
        assert_eq!(reopened.geometry_hash(), expected_hash);
        assert!(reopened
            .doc
            .topological_names
            .anchors
            .contains_key("FixedSupport_01"));
        assert_eq!(reopened.sketch.editor.profile, expected_profile);
        assert_eq!(reopened.doc.sketches.len(), 1);

        // Deterministic: re-saving the reopened document is byte-identical.
        let path2 = dir.join("bracket2.bbdoc.json");
        reopened.save_document(&path2).unwrap();
        assert_eq!(std::fs::read(&path2).unwrap(), saved_bytes);

        // Clearing the sketch clears the persisted slot on the next save.
        reopened.sketch.editor.profile = Default::default();
        reopened.save_document(&path).unwrap();
        let cleared = std::fs::read_to_string(&path).unwrap();
        assert!(!cleared.contains("\"sketches\""));
        let mut reopened2 = CadPanelState::new();
        reopened2.open_document(&path).unwrap();
        assert!(reopened2.sketch.editor.profile.points.is_empty());
        let _ = std::fs::remove_dir_all(&dir);
    }


    #[test]
    fn sketch_edit_stales_analysis_and_linked_feature() {
        // §8.2/§8.6: the editor sketch is geometry input. Editing it must
        // stale analysis (geometry hash covers the profile) and, once
        // synced, the feature derived from it.
        let mut panel = valid_panel();
        panel.analysis_status = AnalysisStatus::Current {
            geometry_hash: panel.geometry_hash(),
            setup_hash: panel.setup_hash(),
        };
        panel
            .sketch
            .editor
            .add_rectangle([0.0, 0.0], [0.05, 0.03])
            .unwrap();
        panel.refresh_staleness();
        assert!(panel.analysis_status.is_stale());

        let feat_id = panel.extrude_sketch_into_doc("SketchExtrude").unwrap();
        assert!(!panel.sketch.editor.profile.id.is_empty());
        assert_eq!(panel.doc.sketches.len(), 1);
        assert_eq!(panel.doc.sketches[0].id, panel.sketch.editor.profile.id);
        let feature = panel
            .doc
            .parts
            .iter()
            .flat_map(|p| &p.features)
            .find(|f| f.id == feat_id)
            .unwrap();
        assert_eq!(
            feature.source_sketch_id.as_deref(),
            Some(panel.sketch.editor.profile.id.as_str())
        );

        // Simulate a successful exact recompute, then edit the sketch:
        // syncing marks the linked feature stale again.
        panel
            .doc
            .record_external_recompute_success(&panel.part_id.clone())
            .unwrap();
        assert_eq!(
            panel.doc.feature_state(&panel.part_id, &feat_id).unwrap(),
            FeatureState::Current
        );
        panel.sketch.editor.profile.points[1].x += 0.01;
        panel.sync_active_sketch_into_document();
        assert_eq!(
            panel.doc.feature_state(&panel.part_id, &feat_id).unwrap(),
            FeatureState::Stale
        );

        // Clearing the editor must not orphan the linked feature's
        // source sketch.
        panel.sketch.editor.profile = Default::default();
        panel.sync_active_sketch_into_document();
        assert_eq!(panel.doc.sketches.len(), 1);
    }

    #[test]
    fn document_without_sketches_field_still_loads() {
        // Pre-§6.2 documents have no `sketches` key; the additive field must
        // default instead of refusing the file.
        let panel = CadPanelState::new();
        let json = panel.doc.save_json().unwrap();
        assert!(!json.contains("\"sketches\""));
        let loaded = CadDocument::load_json(&json).unwrap();
        assert!(loaded.sketches.is_empty());
    }

    #[test]
    fn failed_validation_leaves_old_file_byte_identical_and_cleans_temp() {
        let dir = save_test_dir("failed_validation");
        let path = dir.join("bracket.bbdoc.json");
        let old = b"previous valid document bytes\n";
        std::fs::write(&path, old).unwrap();

        let err = write_validated_document_file(&path, "{ this is not a document").unwrap_err();
        assert_eq!(err.stage, SaveStage::Validate);
        assert_eq!(std::fs::read(&path).unwrap(), old);
        assert_eq!(dir_entry_names(&dir), vec!["bracket.bbdoc.json"]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn unique_temp_names_do_not_collide() {
        let dir = save_test_dir("unique_temp");
        let path = dir.join("bracket.bbdoc.json");
        let (tmp1, _f1) = create_unique_temp(&path).unwrap();
        let (tmp2, _f2) = create_unique_temp(&path).unwrap();
        assert_ne!(tmp1, tmp2);
        assert!(tmp1.exists() && tmp2.exists());
        assert_eq!(tmp1.parent(), Some(dir.as_path()));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn backup_replacement_success_and_failure_paths_preserve_old_document() {
        let dir = save_test_dir("backup_replace");
        let path = dir.join("bracket.bbdoc.json");
        let tmp = dir.join("new.tmp");
        let old = b"old document";
        let new = b"new document";

        // Success: new content in place, no backup or temp left behind.
        std::fs::write(&path, old).unwrap();
        std::fs::write(&tmp, new).unwrap();
        replace_via_backup(&tmp, &path, &|a, b| std::fs::rename(a, b)).unwrap();
        assert_eq!(std::fs::read(&path).unwrap(), new);
        assert_eq!(dir_entry_names(&dir), vec!["bracket.bbdoc.json"]);

        // Temp->destination rename fails: backup is restored byte-identical.
        std::fs::write(&path, old).unwrap();
        std::fs::write(&tmp, new).unwrap();
        let tmp_clone = tmp.clone();
        let err = replace_via_backup(&tmp, &path, &move |a, b| {
            if a == tmp_clone.as_path() {
                Err(std::io::Error::other("forced replace failure"))
            } else {
                std::fs::rename(a, b)
            }
        })
        .unwrap_err();
        assert_eq!(err.stage, SaveStage::Replace);
        assert!(err.message.contains("restored"), "{}", err.message);
        assert_eq!(std::fs::read(&path).unwrap(), old);
        assert_eq!(
            dir_entry_names(&dir),
            vec!["bracket.bbdoc.json", "new.tmp"],
            "backup must be gone after restore"
        );

        // Restore also fails: the old document survives at the named backup.
        std::fs::write(&path, old).unwrap();
        std::fs::write(&tmp, new).unwrap();
        let path_clone = path.clone();
        let err = replace_via_backup(&tmp, &path, &move |a, b| {
            if b == path_clone.as_path() {
                Err(std::io::Error::other("forced failure into destination"))
            } else {
                std::fs::rename(a, b)
            }
        })
        .unwrap_err();
        assert_eq!(err.stage, SaveStage::Replace);
        assert!(
            err.message.contains("preserved at backup"),
            "{}",
            err.message
        );
        assert!(!path.exists());
        let backup_name = dir_entry_names(&dir)
            .into_iter()
            .find(|n| n.contains("bbdoc-backup"))
            .expect("backup file must remain");
        assert_eq!(std::fs::read(dir.join(&backup_name)).unwrap(), old);
        std::fs::remove_file(dir.join(&backup_name)).unwrap();

        // Backup step itself fails: destination untouched, stage is Backup.
        std::fs::write(&path, old).unwrap();
        std::fs::write(&tmp, new).unwrap();
        let err = replace_via_backup(&tmp, &path, &|_, _| {
            Err(std::io::Error::other("forced backup failure"))
        })
        .unwrap_err();
        assert_eq!(err.stage, SaveStage::Backup);
        assert_eq!(std::fs::read(&path).unwrap(), old);

        // No existing destination: plain rename, nothing to lose.
        std::fs::remove_file(&path).unwrap();
        replace_via_backup(&tmp, &path, &|a, b| std::fs::rename(a, b)).unwrap();
        assert_eq!(std::fs::read(&path).unwrap(), new);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[cfg(not(windows))]
    #[test]
    fn failed_unix_replacement_leaves_destination_and_cleans_temp() {
        // Destination is an existing directory: the rename must fail, the
        // directory must survive, and no temp file may be left behind.
        let dir = save_test_dir("failed_replace");
        let path = dir.join("bracket.bbdoc.json");
        std::fs::create_dir_all(&path).unwrap();
        let mut panel = CadPanelState::new();
        panel.is_dirty = true;
        let err = panel.save_document(&path).unwrap_err();
        assert!(err.contains("replace stage"), "{err}");
        assert!(path.is_dir());
        assert!(panel.is_dirty, "failed save must not clear the dirty flag");
        assert_eq!(dir_entry_names(&dir), vec!["bracket.bbdoc.json"]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn cad_panel_starts_without_fake_selections_and_blocks_lost_references() {
        let mut panel = CadPanelState::new();
        assert!(panel.selection.named_selections.is_empty());

        assign_face(&mut panel, "FixedSupport_01", "real_face_id");
        // Load reference resolves via its persisted preview anchor even
        // with no UI selection: bindings survive save/reopen.
        assert!(panel.run_preflight().is_empty());
        // With the anchor gone too, the reference is missing: fail-closed,
        // not silently skipped.
        panel.doc.topological_names.anchors.remove("LoadFace_01");
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("LoadFace_01") && i.contains("does not exist")),
            "missing load selection must block preflight, got {issues:?}"
        );
        assign_face(&mut panel, "LoadFace_01", "real_load_face_id");
        assert!(panel.run_preflight().is_empty());

        panel.selection.mark_resolution("FixedSupport_01", SelectionResolveStatus::Lost);
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("FixedSupport_01") && i.contains("Lost")),
            "expected Lost selection to block preflight, got {issues:?}"
        );
    }

    #[test]
    fn preflight_valid_setup_passes_and_missing_references_block() {
        let mut panel = valid_panel();
        assert!(panel.run_preflight().is_empty());

        // Missing support selection (renamed reference, no such selection).
        structural_mut(&mut panel).fixed_face_names = vec!["NoSuchSupport".into()];
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("support `NoSuchSupport`") && i.contains("does not exist")),
            "{issues:?}"
        );

        // Missing load selection.
        let mut panel = valid_panel();
        structural_mut(&mut panel).force_face_name = Some("NoSuchLoad".into());
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("load `NoSuchLoad`") && i.contains("does not exist")),
            "{issues:?}"
        );

        // Missing face_load selection (previously never checked at all).
        let mut panel = valid_panel();
        structural_mut(&mut panel).face_loads =
            vec![FaceLoadSpec::total_force("NoSuchFaceLoad", [0.0, -10.0, 0.0])];
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("face load `NoSuchFaceLoad`") && i.contains("does not exist")),
            "{issues:?}"
        );
        // A face load on a resolved face passes.
        structural_mut(&mut panel).face_loads =
            vec![FaceLoadSpec::total_force("LoadFace_01", [0.0, -10.0, 0.0])];
        assert!(panel.run_preflight().is_empty());
    }

    #[test]
    fn preflight_empty_and_duplicate_names_block() {
        let mut panel = valid_panel();
        structural_mut(&mut panel).fixed_face_names = vec!["  ".into()];
        let issues = panel.run_preflight();
        assert!(issues.iter().any(|i| i.contains("empty selection name")), "{issues:?}");

        let mut panel = valid_panel();
        structural_mut(&mut panel).force_face_name = Some(String::new());
        let issues = panel.run_preflight();
        assert!(issues.iter().any(|i| i.contains("empty selection name")), "{issues:?}");

        // Duplicate selection names: ambiguous, never first-match wins.
        let mut panel = valid_panel();
        panel.selection.named_selections.push(PersistentSelection {
            name: "FixedSupport_01".into(),
            kind: TopologyEntityKind::Face,
            kernel_id: Some("other_face".into()),
            status: SelectionResolveStatus::Resolved,
        });
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("FixedSupport_01") && i.contains("ambiguous")),
            "{issues:?}"
        );

        // Duplicate support reference entries are ambiguous too.
        let mut panel = valid_panel();
        structural_mut(&mut panel).fixed_face_names =
            vec!["FixedSupport_01".into(), "FixedSupport_01".into()];
        let issues = panel.run_preflight();
        assert!(issues.iter().any(|i| i.contains("more than once")), "{issues:?}");
    }

    #[test]
    fn preflight_unresolved_ambiguous_lost_and_wrong_kind_block() {
        // Unresolved: Resolved status but no kernel entity behind it.
        let mut panel = valid_panel();
        panel.selection.named_selections[0].kernel_id = None;
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("FixedSupport_01") && i.contains("unresolved")),
            "{issues:?}"
        );

        // Ambiguous after recompute.
        let mut panel = valid_panel();
        panel.selection.mark_resolution("LoadFace_01", SelectionResolveStatus::Ambiguous);
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("LoadFace_01") && i.contains("Ambiguous")),
            "{issues:?}"
        );

        // Lost after recompute.
        let mut panel = valid_panel();
        panel.selection.mark_resolution("LoadFace_01", SelectionResolveStatus::Lost);
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("LoadFace_01") && i.contains("Lost")),
            "{issues:?}"
        );

        // Wrong kind: an Edge selection cannot carry a face support.
        let mut panel = valid_panel();
        panel.selection.named_selections[0].kind = TopologyEntityKind::Edge;
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("FixedSupport_01") && i.contains("Edge")),
            "{issues:?}"
        );

        // Wrong kind via persisted anchors: name anchored only as an edge.
        let mut panel = CadPanelState::new();
        panel.doc.topological_names.anchors.remove("FixedSupport_01");
        panel.doc.topological_names.edge_anchors.insert(
            "FixedSupport_01".into(),
            blackbird_cad::document::EdgeAnchor {
                name: "FixedSupport_01".into(),
                curve_type: "line".into(),
                length_m: 0.01,
                midpoint_m: [0.0, 0.0, 0.0],
                tangent: [1.0, 0.0, 0.0],
                adjacent_faces: 2,
                feature_id: None,
                generation: 0,
            },
        );
        assign_face(&mut panel, "LoadFace_01", "kernel_face_load");
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("FixedSupport_01") && i.contains("Edge")),
            "{issues:?}"
        );
    }

    #[test]
    fn preflight_document_anchors_resolve_and_stale_anchor_blocks() {
        // Persisted face anchors (what the solver resolves) pass with no UI
        // selections at all — the loaded exact-document path.
        let mut panel = CadPanelState::new();
        let feature_id = panel.doc.parts[0].features[0].id.clone();
        panel.doc.topological_names.anchors.insert(
            "FixedSupport_01".into(),
            face_anchor(Some(feature_id.clone())),
        );
        panel.doc.topological_names.anchors.insert(
            "LoadFace_01".into(),
            face_anchor(Some(feature_id)),
        );
        assert!(panel.run_preflight().is_empty(), "{:?}", panel.preflight_issues);

        // Dangling anchor feature: the kernel entity it was anchored to is
        // gone (the model's constructible stale/missing-entity state; there
        // is no geometry-revision stamp to compare — see validate_reference).
        panel.doc.topological_names.anchors.insert(
            "LoadFace_01".into(),
            face_anchor(Some("feature-that-no-longer-exists".into())),
        );
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("LoadFace_01") && i.contains("no longer exists")),
            "{issues:?}"
        );

        // Degenerate anchor signature: no valid kernel entity behind it.
        let mut bad = face_anchor(None);
        bad.area_m2 = 0.0;
        panel.doc.topological_names.anchors.insert("LoadFace_01".into(), bad);
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("LoadFace_01") && i.contains("kernel entity")),
            "{issues:?}"
        );
    }

    #[test]
    fn preflight_wrong_part_anchor_blocks() {
        let mut panel = CadPanelState::new();
        let feature_id = panel.doc.parts[0].features[0].id.clone();
        panel.doc.topological_names.anchors.insert(
            "FixedSupport_01".into(),
            face_anchor(Some(feature_id.clone())),
        );
        panel.doc.topological_names.anchors.insert(
            "LoadFace_01".into(),
            face_anchor(Some(feature_id)),
        );
        // Active part switches away: anchors now belong to another part.
        let other = panel.doc.add_part("OtherPart");
        panel.part_id = other;
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("does not belong to the active part")),
            "{issues:?}"
        );

        // Nonexistent active part blocks outright.
        panel.part_id = "part-that-does-not-exist".into();
        let issues = panel.run_preflight();
        assert!(
            issues.iter().any(|i| i.contains("active part") && i.contains("does not exist")),
            "{issues:?}"
        );
    }

    #[test]
    fn preflight_no_supports_or_no_loads_block() {
        let mut panel = valid_panel();
        structural_mut(&mut panel).fixed_face_names.clear();
        let issues = panel.run_preflight();
        assert!(issues.iter().any(|i| i.contains("no fixed support")), "{issues:?}");

        let mut panel = valid_panel();
        structural_mut(&mut panel).force_face_name = None;
        structural_mut(&mut panel).face_loads.clear();
        let issues = panel.run_preflight();
        assert!(issues.iter().any(|i| i.contains("no force or surface load")), "{issues:?}");
    }

    #[test]
    fn preflight_non_l_bracket_document_skips_bracket_defaults() {
        let mut panel = valid_panel();
        // Invalid L-bracket parameters must not leak into a general document.
        panel.l_bracket.wall_thickness_m = panel.l_bracket.base_length_m;
        assert!(panel.l_bracket.validate().is_err());
        panel.doc.name = "imported-general-part".into();
        assert!(panel.run_preflight().is_empty(), "{:?}", panel.preflight_issues);

        // The L-bracket example itself is still checked.
        panel.doc.name = "l-bracket-parametric".into();
        let issues = panel.run_preflight();
        assert!(issues.iter().any(|i| i.starts_with("Geometry:")), "{issues:?}");
    }

    #[test]
    fn preflight_failure_prevents_both_job_creations() {
        // Preview panel with its persisted anchors removed: references
        // exist in the setup but no named selection or anchor resolves
        // them — both jobs must refuse before any background job is created.
        let mut panel = CadPanelState::new();
        panel.doc.topological_names.anchors.clear();
        let err = panel.start_analysis_job().unwrap_err();
        assert!(err.contains("Preflight blocked analysis"), "{err}");
        assert!(panel.active_job.is_none());

        let err = panel.start_mesh_study_job().unwrap_err();
        assert!(err.contains("Preflight blocked mesh study"), "{err}");
        assert!(panel.active_job.is_none());
        assert!(panel.last_error.is_some());
    }

    #[test]
    fn cad_panel_refuses_missing_results_file_loudly() {
        let mut panel = CadPanelState::new();
        let missing = PathBuf::from("nonexistent/path/results.json");
        assert!(panel.load_results_from_path(&missing).is_err());
        assert!(panel.loaded_results.is_none());
    }

    #[test]
    fn fh_b01_snapshot_stales_when_geometry_moves_during_run() {
        let mut panel = CadPanelState::new();
        let snapshot = panel.capture_snapshot(JobKind::Analysis);
        assert_eq!(
            panel.snapshot_freshness(&snapshot),
            SnapshotFreshness::Current
        );
        panel.doc.parts[0].name = "edited-during-run".into();
        match panel.snapshot_freshness(&snapshot) {
            SnapshotFreshness::Stale { reason } => {
                assert!(reason.contains("geometry"), "{reason}");
                assert!(reason.contains("snapshot at spawn"), "{reason}");
            }
            other => panic!("expected Stale, got {other:?}"),
        }
    }

    #[test]
    fn fh_b04_open_document_clears_results_and_stales_prior_snapshot() {
        let mut panel = CadPanelState::new();
        let snapshot = panel.capture_snapshot(JobKind::Analysis);
        panel.analysis_status = AnalysisStatus::Current {
            geometry_hash: panel.geometry_hash(),
            setup_hash: panel.setup_hash(),
        };
        let dir = save_test_dir("phaseh-open");
        let path = dir.join("doc.bbdoc.json");
        panel.save_document(&path).unwrap();
        panel.open_document(&path).unwrap();
        assert!(panel.loaded_results.is_none());
        assert!(panel.mesh_study_report.is_none());
        assert_eq!(panel.analysis_status, AnalysisStatus::NoAnalysis);
        // Even with identical content, the prior document's job is stale.
        match panel.snapshot_freshness(&snapshot) {
            SnapshotFreshness::Stale { reason } => {
                assert!(reason.contains("previous document"), "{reason}")
            }
            other => panic!("expected Stale, got {other:?}"),
        }
    }

    #[test]
    fn open_document_reconstructs_status_from_record_binding() {
        use blackbird_cad::document_kernel::{
            AnalysisBinding, AnalysisRecord, EngineeringModel, ENGINEERING_SCHEMA_VERSION,
        };
        use blackbird_structures::assemble::{ConstraintPreset, PointLoad};
        use blackbird_structures::failure::{
            AllowableProvenance, FailureAssessment, FailureCriterion, FailureReport,
        };
        use blackbird_structures::mesh::{ElementKind, ElementRecord, StructMesh};
        use blackbird_structures::recover::{
            ElementStressResult, LoadPathSummary, StructAnalysisKind, StructReceipt, StructResults,
            StructRunOutput, StructScene,
        };
        use blackbird_structures::step_mesh::FaceMeshBinding;
        use blackbird_structures::workflow::WORKFLOW_RESULTS_SCHEMA;
        // Producer-shaped identities: results load now pins the receipt
        // run_id/hash shapes unconditionally, so the fixture must carry
        // 64-char lowercase-hex hashes like a real run, not labels.
        const RUN_ID: &str = "struct-0123456789ab";
        const RESULTS_HASH: &str = concat!(
            "bbbbbbbbbbbbbbbb",
            "bbbbbbbbbbbbbbbb",
            "bbbbbbbbbbbbbbbb",
            "bbbbbbbbbbbbbbbb"
        );
        const SCENE_HASH: &str = concat!(
            "aaaaaaaaaaaaaaaa",
            "aaaaaaaaaaaaaaaa",
            "aaaaaaaaaaaaaaaa",
            "aaaaaaaaaaaaaaaa"
        );
        const SETUP_HASH: &str = concat!(
            "cccccccccccccccc",
            "cccccccccccccccc",
            "cccccccccccccccc",
            "cccccccccccccccc"
        );
        let mut panel = CadPanelState::new();
        let record = |doc: &CadDocument,
                      binding: Option<AnalysisBinding>,
                      results_path: Option<&str>| AnalysisRecord {
            run_id: RUN_ID.into(),
            solver: "linear_static".into(),
            material: "Al".into(),
            mesh_size_m: 0.004,
            node_count: 10,
            element_count: 4,
            max_displacement_m: 1.0e-6,
            max_von_mises_pa: 1.0e6,
            min_safety_factor_yield: Some(2.0),
            reaction_sum_n: [0.0, 0.0, 10.0],
            applied_load_sum_n: [0.0, 0.0, -10.0],
            results_hash: RESULTS_HASH.into(),
            results_path: results_path.map(str::to_string),
            binding: binding.map(|mut b| {
                b.document_hash = AnalysisRecord::document_hash_for(doc);
                b
            }),
        };
        let binding = AnalysisBinding {
            document_hash: String::new(),
            body_hash: None,
            part_id: panel.part_id.clone(),
            engineering_setup_hash: Some(SETUP_HASH.into()),
            solver_scene_hash: SCENE_HASH.into(),
            results_hash: RESULTS_HASH.into(),
        };
        let dir = save_test_dir("record-binding-open");
        let path = dir.join("doc.bbdoc.json");
        // A real saved results file whose receipt run_id/results_hash agree
        // with the record, so the bound+matching document reopens Current
        // only because its numbers were genuinely restored.
        let results_file = dir.join("results.json");
        WorkflowResults {
            schema_version: WORKFLOW_RESULTS_SCHEMA.into(),
            scene: StructScene {
                schema_version: blackbird_core::scene::CURRENT_SCHEMA_VERSION.into(),
                case_name: "record-binding-open".into(),
                seed: 0,
                analysis: StructAnalysisKind::LinearStatic,
                material: "Al 7075-T6".into(),
                bar_area_m2: 1.0e-4,
                sections: Default::default(),
                // Producer shape (load pins it unconditionally): one
                // Tet4 element with id 0, element_sets exactly
                // {"volume": [0]}, a bound surface group, exactly one
                // Fixed preset over that group, and point loads summing
                // to the stored applied_load_sum_n.
                mesh: StructMesh {
                    nodes: vec![
                        [0.0, 0.0, 0.0],
                        [1.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0],
                        [0.0, 0.0, 1.0],
                    ],
                    elements: vec![ElementRecord {
                        id: 0,
                        kind: ElementKind::Tet4,
                        nodes: vec![0, 1, 2, 3],
                        physical_tag: None,
                    }],
                    node_sets: [("face_1".to_string(), vec![0, 1, 2])]
                        .into_iter()
                        .collect(),
                    element_sets: [("volume".to_string(), vec![0])].into_iter().collect(),
                },
                dirichlet_bcs: Vec::new(),
                constraint_presets: vec![ConstraintPreset::Fixed {
                    nodes: vec![0, 1, 2],
                }],
                point_loads: vec![PointLoad {
                    node: 3,
                    force: [0.0, 0.0, -10.0],
                    moment: [0.0; 3],
                }],
                beam_loads: Vec::new(),
                face_pressures: Vec::new(),
                aero_field: None,
                gravity_mps2: None,
                centrifugal: None,
            },
            run: StructRunOutput {
                receipt: StructReceipt {
                    run_id: RUN_ID.into(),
                    scene_hash: SCENE_HASH.into(),
                    material_name: String::new(),
                    material_hash: String::new(),
                    input_hash: String::new(),
                    solver: "linear_static".into(),
                    solver_version: "0.1.0".into(),
                    seed: 0,
                    status: "completed".into(),
                    results_hash: RESULTS_HASH.into(),
                    max_displacement_m: 0.0,
                    max_abs_axial_stress_pa: 0.0,
                    max_von_mises_pa: 0.0,
                },
                results: StructResults {
                    max_displacement_m: 0.0,
                    max_abs_axial_stress_pa: 0.0,
                    max_von_mises_pa: 0.0,
                    min_safety_factor_yield: None,
                    reaction_sum_n: [0.0, 0.0, 10.0],
                    applied_load_sum_n: [0.0, 0.0, -10.0],
                    reaction_moment_sum_nm: [0.0; 3],
                    applied_load_moment_sum_nm: [0.0; 3],
                    nodal_displacements_m: vec![[0.0; 3]; 4],
                    element_stresses: vec![ElementStressResult {
                        element_id: 0,
                        axial_strain: 0.0,
                        axial_stress_pa: 0.0,
                        von_mises_pa: 0.0,
                        centre_von_mises_pa: Some(0.0),
                        principal_stresses_pa: [0.0; 3],
                        tresca_pa: 0.0,
                        voigt_stress_pa: [0.0; 6],
                    }],
                    load_path: LoadPathSummary {
                        top_element_ids: vec![0],
                        peak_von_mises_pa: 0.0,
                        summary:
                            "peak von Mises 0.000 MPa; primary load path carried by elements [0]"
                                .into(),
                    },
                },
            },
            failure: FailureReport {
                criterion: FailureCriterion::VonMisesYield,
                elements: vec![FailureAssessment {
                    element_id: 0,
                    criterion: FailureCriterion::VonMisesYield,
                    utilisation: 0.0,
                    safety_factor: None,
                    governing_stress_pa: 0.0,
                    allowables: vec![AllowableProvenance {
                        material: "Al 7075-T6".into(),
                        source: "fixture".into(),
                        property: "strength.yield_pa".into(),
                        value_pa: 5.0e8,
                        reference_temperature_k: None,
                    }],
                    accepted: None,
                    display_band: None,
                }],
                min_safety_factor: None,
                all_accepted: None,
                required_safety_factor: None,
            },
            face_bindings: vec![FaceMeshBinding {
                kernel_face_id: 1,
                surface_group: "face_1".into(),
                node_count: 3,
                area_rel_error: 0.0,
                centroid_error_m: 0.0,
                confidence: 1.0,
                score_margin: None,
                candidates_considered: 1,
                tolerance: None,
            }],
            equilibrium: None,
            provenance: None,
            mesh_provenance: None,
        }
        .save(&results_file)
        .unwrap();
        let install =
            |panel: &mut CadPanelState, binding: Option<AnalysisBinding>, results_path: Option<&str>| {
                panel.doc.engineering = Some(EngineeringModel {
                    schema_version: ENGINEERING_SCHEMA_VERSION.into(),
                    material: Some("Al".into()),
                    mesh: None,
                    structural: None,
                    last_analysis: None,
                });
                let rec = record(&panel.doc.clone(), binding, results_path);
                panel.doc.engineering.as_mut().unwrap().last_analysis = Some(rec);
                panel.save_document(&path).unwrap();
            };

        // Bound record matching the saved document reopens Current, and the
        // saved numbers are restored from the relative results path.
        install(&mut panel, Some(binding.clone()), Some("results.json"));
        panel.open_document(&path).unwrap();
        assert!(matches!(
            panel.analysis_status,
            AnalysisStatus::Current { .. }
        ));
        assert!(panel.loaded_results.is_some());
        assert_eq!(panel.results_path_text, results_file.display().to_string());

        // Regression: document in a subdir, results under a sibling
        // target/ tree, stored path repo-root relative (the live
        // examples/structural/l_bracket + target/structural/... layout).
        // Reopen must restore CURRENT, not mangle the path onto the
        // document directory.
        let target_results = dir.join("target/structural/l_bracket/jobs/1/results.json");
        std::fs::create_dir_all(target_results.parent().unwrap()).unwrap();
        std::fs::copy(&results_file, &target_results).unwrap();
        let subdir_doc = dir.join("examples/structural/l_bracket/saved_bracket.bbdoc.json");
        std::fs::create_dir_all(subdir_doc.parent().unwrap()).unwrap();
        install(
            &mut panel,
            Some(binding.clone()),
            Some("target/structural/l_bracket/jobs/1/results.json"),
        );
        panel.save_document(&subdir_doc).unwrap();
        panel.open_document(&subdir_doc).unwrap();
        assert!(
            matches!(panel.analysis_status, AnalysisStatus::Current { .. }),
            "{:?}",
            panel.analysis_status
        );
        assert!(panel.loaded_results.is_some());
        assert_eq!(
            panel.results_path_text,
            target_results.display().to_string()
        );

        // Same layout with a mismatched results_hash stays Stale
        // (fail-closed gate preserved).
        install(
            &mut panel,
            Some(binding.clone()),
            Some("target/structural/l_bracket/jobs/1/results.json"),
        );
        panel
            .doc
            .engineering
            .as_mut()
            .unwrap()
            .last_analysis
            .as_mut()
            .unwrap()
            .results_hash = "mismatched-hash".into();
        panel
            .doc
            .engineering
            .as_mut()
            .unwrap()
            .last_analysis
            .as_mut()
            .unwrap()
            .binding
            .as_mut()
            .unwrap()
            .results_hash = "mismatched-hash".into();
        panel.save_document(&subdir_doc).unwrap();
        panel.open_document(&subdir_doc).unwrap();
        assert!(
            matches!(
                panel.analysis_status,
                AnalysisStatus::Stale { .. } | AnalysisStatus::StaleBound { .. }
            ),
            "{:?}",
            panel.analysis_status
        );
        assert!(panel.loaded_results.is_none());

        // Bound+matching record with no results_path fails closed: never
        // Current without numbers; the reason names the missing field.
        install(&mut panel, Some(binding.clone()), None);
        panel.open_document(&path).unwrap();
        match &panel.analysis_status {
            AnalysisStatus::Stale { reason } => {
                assert!(reason.contains("results_path"), "{reason}")
            }
            other => panic!("expected Stale, got {other:?}"),
        }
        assert!(panel.loaded_results.is_none());

        // Legacy unbound record reopens Unverified, never Current.
        install(&mut panel, None, Some("results.json"));
        panel.open_document(&path).unwrap();
        assert!(matches!(
            panel.analysis_status,
            AnalysisStatus::Unverified { .. }
        ));

        // Bound record whose document moved after the run reopens Stale.
        install(&mut panel, Some(binding), Some("results.json"));
        panel.doc.name = "edited-after-run".into();
        panel.save_document(&path).unwrap();
        panel.open_document(&path).unwrap();
        match &panel.analysis_status {
            AnalysisStatus::Stale { reason } | AnalysisStatus::StaleBound { reason, .. } => {
                assert!(reason.contains("document"), "{reason}")
            }
            other => panic!("expected Stale, got {other:?}"),
        }
    }

    #[test]
    fn phaseh_second_submission_queues_and_cancel_queued_never_spawns() {
        let mut panel = CadPanelState::new();
        // Occupy the HeavyExternal slot directly in the registry.
        let running = panel.capture_snapshot(JobKind::Analysis);
        assert_eq!(
            panel
                .job_registry
                .admit(running.id, running.kind.class()),
            Admission::Running
        );
        let queued_snapshot = panel.capture_snapshot(JobKind::MeshStudy);
        let queued_id = queued_snapshot.id;
        panel
            .submit_job(PendingJob::MeshStudy {
                snapshot: queued_snapshot,
                doc: panel.doc.clone(),
                config: panel.mesh_study_cfg.clone(),
                materials_dir: None,
            })
            .unwrap();
        assert!(panel.active_job.is_none());
        assert_eq!(panel.pending_jobs.len(), 1);
        assert_eq!(panel.job_registry.queue_position(queued_id), Some(1));
        assert_eq!(panel.cancel_queued_jobs(), 1);
        assert!(panel.pending_jobs.is_empty());
        assert_eq!(panel.job_history.len(), 1);
        assert_eq!(panel.job_history[0].outcome, "cancelled");
    }

    /// D3: a completed exact-recompute job whose snapshot still matches
    /// installs its report (rebinding selections) without blocking the
    /// caller; the worker is injected through the same seam production
    /// uses, so no kernel is needed.
    #[test]
    fn exact_job_completion_installs_report_when_snapshot_current() {
        let mut panel = CadPanelState::new();
        let snapshot = panel.capture_snapshot(JobKind::ExactRecompute);
        let report = synthetic_exact_report(&panel, true);
        let worker_snapshot = snapshot.clone();
        panel.active_job = Some(
            CadJobHandle::spawn_with(snapshot, move |_cancel, sink| {
                sink.set(CadJobStage::ExecutingExactRecompute);
                Ok(CadJobOutput::ExactRecompute {
                    snapshot: worker_snapshot,
                    report: Box::new(report),
                })
            })
            .unwrap(),
        );
        panel.active_job.as_ref().unwrap().join();
        panel.poll_active_job();
        assert!(panel.active_job.is_none());
        let installed = panel.exact_report.as_ref().expect("report installed");
        assert_eq!(installed.body_hash.as_deref(), Some("rev-test-1"));
        assert_eq!(
            panel.exact_report_geometry_hash.as_deref(),
            Some(panel.geometry_hash().as_str())
        );
        assert_eq!(panel.job_history[0].outcome, "completed");
    }

    /// D3: editing the document while the exact job runs must discard the
    /// report by name — stale triangles/selections are never installed as
    /// current geometry for structures to consume.
    #[test]
    fn exact_job_completion_discarded_when_document_changed() {
        let mut panel = CadPanelState::new();
        let snapshot = panel.capture_snapshot(JobKind::ExactRecompute);
        let report = synthetic_exact_report(&panel, true);
        let worker_snapshot = snapshot.clone();
        panel.active_job = Some(
            CadJobHandle::spawn_with(snapshot, move |_cancel, _sink| {
                Ok(CadJobOutput::ExactRecompute {
                    snapshot: worker_snapshot,
                    report: Box::new(report),
                })
            })
            .unwrap(),
        );
        panel.doc.parts[0].name = "edited-while-exact-ran".into();
        panel.active_job.as_ref().unwrap().join();
        panel.poll_active_job();
        assert!(
            panel.exact_report.is_none(),
            "stale exact report must not install"
        );
        assert!(
            panel.last_message.contains("exact_recompute_stale"),
            "{}",
            panel.last_message
        );
        assert_eq!(panel.job_history[0].outcome, "stale");
    }

    /// D3: exact recompute queues FIFO behind a running HeavyExternal job
    /// instead of blocking the UI thread or refusing outright.
    #[test]
    fn exact_recompute_queues_behind_running_heavy_job() {
        let mut panel = CadPanelState::new();
        let running = panel.capture_snapshot(JobKind::Analysis);
        assert_eq!(
            panel.job_registry.admit(running.id, running.kind.class()),
            Admission::Running
        );
        panel.start_exact_recompute_job().unwrap();
        assert!(panel.active_job.is_none(), "queued, not spawned inline");
        assert_eq!(panel.pending_jobs.len(), 1);
        assert_eq!(
            panel.pending_jobs[0].snapshot().kind,
            JobKind::ExactRecompute
        );
        assert_eq!(panel.cancel_queued_jobs(), 1);
    }

    /// D3 structures sync: an exact recompute whose body_hash differs from
    /// the recorded analysis provenance marks Current results Stale by
    /// name; the same body leaves them Current.
    #[test]
    fn exact_body_change_stales_current_analysis() {
        let mut status = AnalysisStatus::Current {
            geometry_hash: "g".into(),
            setup_hash: "s".into(),
        };
        assert!(!stale_analysis_if_exact_body_changed(
            &mut status,
            Some("body-a"),
            Some("body-a")
        ));
        assert!(matches!(status, AnalysisStatus::Current { .. }));
        assert!(stale_analysis_if_exact_body_changed(
            &mut status,
            Some("body-a"),
            Some("body-b")
        ));
        match &status {
            AnalysisStatus::Stale { reason } | AnalysisStatus::StaleBound { reason, .. } => {
                assert!(reason.contains("exact_body_changed"), "{reason}");
                assert!(reason.contains("body-a") && reason.contains("body-b"), "{reason}");
            }
            other => panic!("expected Stale, got {other:?}"),
        }
        // A missing new body cannot confirm sameness (fail closed, same
        // semantics as AnalysisProvenance::is_stale_for).
        let mut status = AnalysisStatus::Current {
            geometry_hash: "g".into(),
            setup_hash: "s".into(),
        };
        assert!(stale_analysis_if_exact_body_changed(
            &mut status,
            Some("body-a"),
            None
        ));
        assert!(matches!(status, AnalysisStatus::Stale { .. }));
    }

    #[test]
    fn phaseh_mesh_study_limits_refuse_before_spawn() {
        let mut panel = valid_panel();
        panel.mesh_study_cfg.max_elements = panel.job_limits.hard_max_elements + 1;
        let err = panel.start_mesh_study_job().unwrap_err();
        assert!(err.contains("hard ceiling"), "{err}");
        assert!(panel.active_job.is_none());
        assert!(panel.pending_jobs.is_empty());
    }
}
