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

use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use blackbird_cad::document::CadDocument;
use blackbird_cad::sketch_feature::add_sketch_extrude_feature;
use blackbird_structures::mesh_study::{MeshStudyConfig, MeshStudyReport};
use blackbird_structures::workflow::{
    build_l_bracket_document_preview, LBracketParams, WorkflowResults,
};
use sha2::{Digest, Sha256};

use crate::cad_jobs::{CadJobHandle, CadJobOutput, CadJobStage};
use crate::cad_workspace::{
    AnalysisStatus, CadTopologySelectionState, SelectionResolveStatus, TopologyEntityKind,
};
use crate::design::{Density, Tokens};
use crate::sketch_view::SketchViewState;
use crate::styled_plot::{styled_line_plot, StyledPlotConfig};
use crate::ui_kit::{self, BadgeTone};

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

/// Complete, headless-testable state for the interactive CAD/CAE Bracket Workbench.
pub struct CadPanelState {
    pub tab: CadPanelTab,
    pub sketch: SketchViewState,
    pub l_bracket: LBracketParams,
    pub doc: CadDocument,
    pub part_id: String,
    pub selected_feature_id: Option<String>,
    pub selection: CadTopologySelectionState,
    pub selection_filter: TopologyEntityKind,
    pub manual_entity_id: String,
    pub new_selection_name: String,
    pub mesh_study_cfg: MeshStudyConfig,
    pub mesh_study_report: Option<MeshStudyReport>,
    pub analysis_status: AnalysisStatus,
    pub active_job: Option<CadJobHandle>,
    pub last_job_stage: Option<CadJobStage>,
    pub loaded_results: Option<WorkflowResults>,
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
            l_bracket: params,
            doc: model.document,
            part_id: model.part_id,
            selected_feature_id: None,
            selection,
            selection_filter: TopologyEntityKind::Face,
            manual_entity_id: String::new(),
            new_selection_name: "FixedSupport_01".to_string(),
            mesh_study_cfg: MeshStudyConfig::default(),
            mesh_study_report: None,
            analysis_status: AnalysisStatus::NoAnalysis,
            active_job: None,
            last_job_stage: None,
            loaded_results: None,
            results_path_text: "target/structural/l_bracket/results.json".to_string(),
            results_out_dir_text: "target/structural/l_bracket".to_string(),
            doc_path_text: "examples/structural/l_bracket/saved_bracket.bbdoc.json".to_string(),
            is_dirty: false,
            last_message: "Loaded parametric L-bracket document (preview mode — run exact kernel for B-rep).".to_string(),
            last_error: None,
            preflight_issues: Vec::new(),
        }
    }

    pub fn geometry_hash(&self) -> String {
        hash_bytes_hex(&serde_json::to_vec(&self.doc.parts).unwrap_or_default())
    }

    pub fn setup_hash(&self) -> String {
        hash_bytes_hex(&serde_json::to_vec(&self.doc.engineering).unwrap_or_default())
    }

    /// Re-check hashes and mark any previous analysis stale if geometry or setup changed.
    pub fn refresh_staleness(&mut self) {
        let g = self.geometry_hash();
        let s = self.setup_hash();
        self.analysis_status.invalidate_if_changed(&g, &s);
    }

    /// Poll any running background analysis or mesh-study job and ingest its output.
    pub fn poll_active_job(&mut self) {
        let Some(job) = self.active_job.as_ref() else {
            return;
        };
        let stage = job.stage();
        self.last_job_stage = Some(stage.clone());
        if !stage.is_finished() {
            return;
        }
        let output = job.take_output();
        self.active_job = None;
        match (stage, output) {
            (
                CadJobStage::Completed,
                Some(CadJobOutput::Analysis {
                    results_path,
                    results,
                }),
            ) => {
                self.results_path_text = results_path.display().to_string();
                self.loaded_results = Some(*results);
                self.analysis_status = AnalysisStatus::Current {
                    geometry_hash: self.geometry_hash(),
                    setup_hash: self.setup_hash(),
                };
                self.last_error = None;
                self.last_message = format!(
                    "Analysis completed. Loaded results from '{}'.",
                    self.results_path_text
                );
                self.tab = CadPanelTab::Results;
            }
            (CadJobStage::Completed, Some(CadJobOutput::MeshStudy { report })) => {
                self.mesh_study_report = Some(*report);
                self.last_error = None;
                self.last_message = "Mesh convergence study completed.".to_string();
                self.tab = CadPanelTab::MeshStudy;
            }
            (CadJobStage::Failed { message }, _) => {
                self.analysis_status = AnalysisStatus::Failed {
                    reason: message.clone(),
                };
                self.last_error = Some(message);
                self.last_message = "Background job failed.".to_string();
            }
            (CadJobStage::Cancelled, _) => {
                self.last_error = None;
                self.last_message = "Background job cancelled.".to_string();
            }
            (other, _) => {
                self.last_error = Some(format!("Background job finished unexpectedly: {other:?}"));
            }
        }
    }

    /// Start a real background structural analysis through `CadJobHandle::spawn_analysis`.
    pub fn start_analysis_job(&mut self) -> Result<(), String> {
        if self.active_job.is_some() {
            return Err("a background job is already running; cancel or wait for it first".into());
        }
        let issues = self.run_preflight();
        if !issues.is_empty() {
            let msg = format!("Preflight blocked analysis ({} issue(s)): {}", issues.len(), issues[0]);
            self.last_error = Some(msg.clone());
            return Err(msg);
        }
        let out_dir = PathBuf::from(self.results_out_dir_text.trim());
        let handle = CadJobHandle::spawn_analysis(
            self.doc.clone(),
            self.part_id.clone(),
            out_dir,
            Some(PathBuf::from("data/materials")),
        )?;
        self.last_job_stage = Some(handle.stage());
        self.active_job = Some(handle);
        self.last_error = None;
        self.last_message = "Started background structural analysis.".to_string();
        Ok(())
    }

    /// Start a real background multi-level mesh study through `CadJobHandle::spawn_mesh_study`.
    pub fn start_mesh_study_job(&mut self) -> Result<(), String> {
        if self.active_job.is_some() {
            return Err("a background job is already running; cancel or wait for it first".into());
        }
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
        let out_dir = PathBuf::from(self.results_out_dir_text.trim()).join("mesh_study");
        let handle = CadJobHandle::spawn_mesh_study(
            self.doc.clone(),
            self.part_id.clone(),
            self.mesh_study_cfg.clone(),
            out_dir,
            Some(PathBuf::from("data/materials")),
        )?;
        self.last_job_stage = Some(handle.stage());
        self.active_job = Some(handle);
        self.last_error = None;
        self.last_message = "Started background mesh convergence study.".to_string();
        Ok(())
    }

    pub fn cancel_active_job(&mut self) {
        if let Some(job) = self.active_job.as_ref() {
            job.cancel();
            self.last_message = "Cancellation requested — waiting for worker to exit…".to_string();
        }
    }

    /// Load a real saved `WorkflowResults` file (`bb-workflow-results/1`) from disk.
    pub fn load_results_from_path(&mut self, path: &Path) -> Result<(), String> {
        let loaded = WorkflowResults::load(path).map_err(|e| e.to_string())?;
        self.results_path_text = path.display().to_string();
        self.loaded_results = Some(loaded);
        self.last_error = None;
        self.last_message = format!("Loaded structural results from '{}'.", path.display());
        Ok(())
    }

    /// Rebuild the parametric L-bracket document from `self.l_bracket`.
    /// Validates parameters first and leaves the previous document untouched on error.
    pub fn rebuild_l_bracket(&mut self) -> Result<(), String> {
        let model = build_l_bracket_document_preview(&self.l_bracket)
            .map_err(|e| e.to_string())?;
        self.doc = model.document;
        self.part_id = model.part_id;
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
        let feat_id = add_sketch_extrude_feature(
            &mut self.doc,
            &self.part_id,
            feature_name,
            &self.sketch.editor.profile,
            depth,
            self.sketch.symmetric_extrude,
            vec![],
        )
        .map_err(|e| e.to_string())?;
        self.selected_feature_id = Some(feat_id.clone());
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
        self.is_dirty = true;
        self.refresh_staleness();
        self.last_error = None;
        self.last_message = "Document undo applied.".to_string();
        Ok(())
    }

    pub fn redo(&mut self) -> Result<(), String> {
        self.doc.redo().map_err(|e| e.to_string())?;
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
            let profile = profile.clone();
            if self.doc.sketches.is_empty() {
                self.doc.sketches.push(profile);
            } else {
                self.doc.sketches[0] = profile;
            }
        } else if !self.doc.sketches.is_empty() {
            self.doc.sketches.remove(0);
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
        self.sketch.editor.profile = profile;
        self.sketch.editor.selection.clear();
        self.sketch.selected_constraint = None;
        self.part_id = part_id;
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
                            AnalysisStatus::Stale { .. } => ("STALE", BadgeTone::Warning),
                            AnalysisStatus::Failed { .. } => ("FAILED", BadgeTone::Error),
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
        self.sketch.ui(ui);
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

            changed |= ui_kit::property_slider(ui, "Base Length", &mut len_mm, 30.0..=200.0, " mm", t).changed();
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
            let feats: Vec<(String, String, bool, Vec<String>)> = self
                .doc
                .parts
                .iter()
                .flat_map(|p| &p.features)
                .map(|f| (f.id.clone(), f.name.clone(), f.suppressed, f.dependencies.clone()))
                .collect();
            let mut toggle_id: Option<String> = None;
            for (id, name, suppressed, deps) in feats {
                let is_sel = self.selected_feature_id.as_deref() == Some(id.as_str());
                ui.horizontal(|ui| {
                    let lbl = if suppressed {
                        format!("{name} ({id}) [suppressed]")
                    } else {
                        format!("{name} ({id})")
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
                    ui.selectable_value(&mut self.selection_filter, kind, format!("{kind:?}"));
                }
            });
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.label("Kernel ID:");
                ui.add(
                    egui::TextEdit::singleline(&mut self.manual_entity_id)
                        .hint_text("e.g. Face from OCCT topology")
                        .desired_width(180.0),
                );
                if ui_kit::secondary_button(ui, "Select", t, density).clicked() {
                    let id = self.manual_entity_id.trim();
                    if !id.is_empty() {
                        self.selection.select(self.selection_filter, id, false);
                        self.last_message = format!("Selected {:?} '{id}'.", self.selection_filter);
                    }
                }
            });
            ui.separator();
            if self.selection.named_selections.is_empty() {
                ui.small("No persistent named selections assigned yet. Pick a real B-rep entity in the viewport or enter a kernel topology ID after exact recompute.");
            } else {
                for sel in &self.selection.named_selections {
                    let tone = match sel.status {
                        SelectionResolveStatus::Resolved => BadgeTone::Success,
                        SelectionResolveStatus::Ambiguous => BadgeTone::Warning,
                        SelectionResolveStatus::Lost => BadgeTone::Error,
                    };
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
                    if let Err(e) = self.selection.assign_name(self.new_selection_name.trim()) {
                        self.last_error = Some(e);
                    } else {
                        self.last_error = None;
                        self.last_message = format!(
                            "Assigned persistent name '{}'.",
                            self.new_selection_name.trim()
                        );
                    }
                }
                if ui_kit::secondary_button(ui, "Clear Selection", t, density).clicked() {
                    self.selection.clear();
                }
            });
            ui.small("No fake placeholder IDs (`F0`/`F1`) are pre-seeded. Unresolved/Ambiguous selections block analysis preflight.");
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
                let can_run = self.active_job.is_none();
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
                let can_run = self.active_job.is_none() && self.mesh_study_cfg.validate().is_ok();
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
                AnalysisStatus::Stale { reason } => {
                    ui_kit::status_badge(ui, "STALE", BadgeTone::Warning, t);
                    ui.label(egui::RichText::new(reason).color(t.warning));
                }
                AnalysisStatus::Failed { reason } => {
                    ui_kit::status_badge(ui, "FAILED", BadgeTone::Error, t);
                    ui.label(egui::RichText::new(reason).color(t.error));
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
            }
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
        panel.l_bracket.wall_thickness_m = panel.l_bracket.base_length_m;
        assert!(panel.rebuild_l_bracket().is_err());
        assert_eq!(panel.geometry_hash(), prev_hash);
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
        // Load reference still missing: fail-closed, not silently skipped.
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
        // Default preview panel: references exist in the setup but no named
        // selection or anchor resolves them — both jobs must refuse before
        // any background job is created.
        let mut panel = CadPanelState::new();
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
}
