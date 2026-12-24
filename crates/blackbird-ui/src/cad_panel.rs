//! Interactive CAD/CAE Bracket Workbench panel (Milestone 2, Phase 8).
//!
//! Thin `egui` frontend connecting Blackbird's real library modules on ONE
//! shared `CadDocument` with zero duplicated geometry, meshing, or solver logic:
//! - Interactive 2D sketcher (`crate::sketch_view::SketchViewState`)
//! - Sketch -> feature bridge (`blackbird_cad::sketch_feature`)
//! - Parametric L-bracket & feature tree (`blackbird_structures::workflow`)
//! - Persistent topology selection (`crate::cad_workspace::CadTopologySelectionState`)
//! - Mesh study configuration & convergence plot (`blackbird_structures::mesh_study`)
//! - Analysis freshness tracking (`crate::cad_workspace::AnalysisStatus`)

use std::path::PathBuf;

use blackbird_cad::document::CadDocument;
use blackbird_cad::sketch_feature::add_sketch_extrude_feature;
use blackbird_structures::mesh_study::{MeshStudyConfig, MeshStudyReport};
use blackbird_structures::workflow::{build_l_bracket_document_preview, LBracketParams};
use sha2::{Digest, Sha256};

use crate::cad_workspace::{AnalysisStatus, CadTopologySelectionState, SelectionResolveStatus, TopologyEntityKind};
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

/// Complete, headless-testable state for the interactive CAD/CAE Bracket Workbench.
pub struct CadPanelState {
    pub tab: CadPanelTab,
    pub sketch: SketchViewState,
    pub l_bracket: LBracketParams,
    pub doc: CadDocument,
    pub part_id: String,
    pub selected_feature_id: Option<String>,
    pub selection: CadTopologySelectionState,
    pub new_selection_name: String,
    pub mesh_study_cfg: MeshStudyConfig,
    pub mesh_study_report: Option<MeshStudyReport>,
    pub analysis_status: AnalysisStatus,
    pub doc_path_text: String,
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
        let mut selection = CadTopologySelectionState::default();
        selection.select(TopologyEntityKind::Face, "F0", false);
        let _ = selection.assign_name("FixedSupport_01");
        selection.select(TopologyEntityKind::Face, "F1", false);
        let _ = selection.assign_name("LoadFace_01");
        selection.clear();

        Self {
            tab: CadPanelTab::FeatureTree,
            sketch: SketchViewState::new(),
            l_bracket: params,
            doc: model.document,
            part_id: model.part_id,
            selected_feature_id: None,
            selection,
            new_selection_name: "PressureFace_01".to_string(),
            mesh_study_cfg: MeshStudyConfig::default(),
            mesh_study_report: None,
            analysis_status: AnalysisStatus::NoAnalysis,
            doc_path_text: "examples/structural/l_bracket/saved_bracket.bbdoc.json".to_string(),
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
        self.refresh_staleness();
        self.last_error = None;
        self.last_message = "Document undo applied.".to_string();
        Ok(())
    }

    pub fn redo(&mut self) -> Result<(), String> {
        self.doc.redo().map_err(|e| e.to_string())?;
        self.refresh_staleness();
        self.last_error = None;
        self.last_message = "Document redo applied.".to_string();
        Ok(())
    }

    pub fn save_document(&mut self, path: &PathBuf) -> Result<(), String> {
        let json = self.doc.save_json().map_err(|e| e.to_string())?;
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        std::fs::write(path, json).map_err(|e| format!("write '{}': {e}", path.display()))?;
        self.last_error = None;
        self.last_message = format!("Saved document to '{}'.", path.display());
        Ok(())
    }

    pub fn open_document(&mut self, path: &PathBuf) -> Result<(), String> {
        let raw = std::fs::read_to_string(path)
            .map_err(|e| format!("read '{}': {e}", path.display()))?;
        let loaded = CadDocument::load_json(&raw).map_err(|e| e.to_string())?;
        let part_id = loaded
            .parts
            .first()
            .map(|p| p.id.clone())
            .ok_or_else(|| "loaded document contains no parts".to_string())?;
        self.doc = loaded;
        self.part_id = part_id;
        self.refresh_staleness();
        self.run_preflight();
        self.last_error = None;
        self.last_message = format!("Opened document '{}'.", path.display());
        Ok(())
    }

    /// Honest preflight validation — never substitutes defaults or hides errors.
    pub fn run_preflight(&mut self) -> Vec<String> {
        let mut issues = Vec::new();
        if let Err(e) = self.l_bracket.validate() {
            issues.push(format!("Geometry: {e}"));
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
                            issues.push("No fixed support face assigned.".to_string());
                        }
                        if st.force_face_name.is_none() {
                            issues.push("No force load face assigned.".to_string());
                        }
                    }
                }
            }
        }
        if let Err(e) = self.mesh_study_cfg.validate() {
            issues.push(format!("Mesh study: {e}"));
        }
        for sel in &self.selection.named_selections {
            if sel.status != SelectionResolveStatus::Resolved {
                issues.push(format!(
                    "Persistent selection '{}' is {:?}.",
                    sel.name, sel.status
                ));
            }
        }
        self.preflight_issues = issues.clone();
        issues
    }

    /// Render the interactive CAD/CAE Bracket Workbench window.
    pub fn show(&mut self, ctx: &egui::Context, open: &mut bool, t: &Tokens, density: Density) {
        let mut window_open = *open;
        egui::Window::new("CAD/CAE Bracket Workbench")
            .open(&mut window_open)
            .default_width(860.0)
            .default_height(600.0)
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

                // Main tab content
                egui::ScrollArea::vertical()
                    .max_height(470.0)
                    .show(ui, |ui| match self.tab {
                        CadPanelTab::Sketch => self.draw_sketch_tab(ui, t, density),
                        CadPanelTab::FeatureTree => self.draw_feature_tree_tab(ui, t, density),
                        CadPanelTab::Topology => self.draw_topology_tab(ui, t, density),
                        CadPanelTab::Setup => self.draw_setup_tab(ui, t, density),
                        CadPanelTab::MeshStudy => self.draw_mesh_study_tab(ui, t, density),
                        CadPanelTab::Results => self.draw_results_tab(ui, t, density),
                    });

                ui.separator();
                // Footer: persistence + status line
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
                    ui.label(egui::RichText::new(&self.last_message).small().color(t.text_secondary));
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
            ui.label(egui::RichText::new("PARAMETRIC L-BRACKET DIMENSIONS (SI → mm display)").small().color(t.text_muted));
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
            ui.label(egui::RichText::new("PERSISTENT TOPOLOGY SELECTIONS").small().color(t.text_muted));
            for sel in &self.selection.named_selections {
                let tone = match sel.status {
                    SelectionResolveStatus::Resolved => BadgeTone::Success,
                    SelectionResolveStatus::Ambiguous => BadgeTone::Warning,
                    SelectionResolveStatus::Lost => BadgeTone::Error,
                };
                ui.horizontal(|ui| {
                    ui.monospace(&sel.name);
                    ui_kit::status_badge(ui, &format!("{:?}", sel.status), tone, t);
                    ui.small(format!("{:?} · id={}", sel.kind, sel.kernel_id.as_deref().unwrap_or("none")));
                });
            }
            ui.separator();
            ui.horizontal(|ui| {
                ui.add(egui::TextEdit::singleline(&mut self.new_selection_name).desired_width(180.0));
                if ui_kit::secondary_button(ui, "Assign to Selected", t, density).clicked() {
                    if let Err(e) = self.selection.assign_name(self.new_selection_name.trim()) {
                        self.last_error = Some(e);
                    } else {
                        self.last_message = format!("Assigned persistent name '{}'.", self.new_selection_name.trim());
                    }
                }
                if ui_kit::secondary_button(ui, "Clear Selection", t, density).clicked() {
                    self.selection.clear();
                }
            });
            ui.small("Viewport picking binds to real B-rep topology IDs when exact-kernel OCCT worker is available.");
        });
    }

    fn draw_setup_tab(&mut self, ui: &mut egui::Ui, t: &Tokens, density: Density) {
        ui_kit::card(ui, t, density, |ui| {
            ui.label(egui::RichText::new("MATERIAL & STRUCTURAL SETUP").small().color(t.text_muted));
            let mut mat_changed = false;
            egui::ComboBox::from_label("Material")
                .selected_text(&self.l_bracket.material)
                .show_ui(ui, |ui| {
                    for name in ["Al 7075-T6", "Al 6061-T6", "Steel 4130", "Steel 4340", "Ti-6Al-4V"] {
                        if ui.selectable_value(&mut self.l_bracket.material, name.to_string(), name).clicked() {
                            mat_changed = true;
                        }
                    }
                });
            if mat_changed {
                if let Err(e) = self.rebuild_l_bracket() {
                    self.last_error = Some(e);
                }
            }
            ui.monospace(format!("Mesh element size: {:.2} mm (tet4)", self.l_bracket.mesh_size_m * 1000.0));
            ui.monospace(format!("Applied load: {:.1} N on LoadFace_01", self.l_bracket.load_magnitude_n));
            ui.monospace("Fixed support: FixedSupport_01");
            if ui_kit::primary_button(ui, "Run Preflight Checks", t, density).clicked() {
                let issues = self.run_preflight();
                self.last_message = if issues.is_empty() {
                    "Preflight OK — setup valid (exact solve requires OCCT + Gmsh external workers).".to_string()
                } else {
                    format!("Preflight found {} issue(s).", issues.len())
                };
            }
            for issue in &self.preflight_issues {
                ui.label(egui::RichText::new(format!("• {issue}")).small().color(t.warning));
            }
        });
    }

    fn draw_mesh_study_tab(&mut self, ui: &mut egui::Ui, t: &Tokens, density: Density) {
        ui_kit::card(ui, t, density, |ui| {
            ui.label(egui::RichText::new("AUTOMATED MESH CONVERGENCE CONFIG").small().color(t.text_muted));
            let mut init_mm = self.mesh_study_cfg.initial_size_m * 1000.0;
            if ui_kit::property_slider(ui, "Initial Size", &mut init_mm, 1.5..=15.0, " mm", t).changed() {
                self.mesh_study_cfg.initial_size_m = init_mm / 1000.0;
            }
            ui_kit::property_slider(ui, "Refinement Factor", &mut self.mesh_study_cfg.refinement_factor, 1.2..=2.5, "×", t);
            ui_kit::property_slider(ui, "Disp Tol", &mut self.mesh_study_cfg.displacement_tol_percent, 0.2..=10.0, "%", t);
            ui_kit::property_slider(ui, "Stress Tol", &mut self.mesh_study_cfg.stress_tol_percent, 0.5..=20.0, "%", t);
            ui.horizontal(|ui| {
                ui.label("Levels:");
                for lv in [3usize, 4, 5] {
                    ui.selectable_value(&mut self.mesh_study_cfg.levels, lv, format!("{lv}"));
                }
            });
            match self.mesh_study_cfg.validate() {
                Ok(()) => ui_kit::status_badge(ui, "CONFIG VALID", BadgeTone::Success, t),
                Err(e) => {
                    ui.label(egui::RichText::new(e.to_string()).small().color(t.error));
                    ui_kit::status_badge(ui, "INVALID", BadgeTone::Error, t)
                }
            };
        });
        if let Some(rep) = &self.mesh_study_report {
            ui.add_space(6.0);
            ui_kit::card(ui, t, density, |ui| {
                let pts: Vec<(f64, f64)> = rep
                    .levels
                    .iter()
                    .map(|l| (l.element_count as f64, l.max_displacement_m * 1e6))
                    .collect();
                styled_line_plot(
                    ui,
                    "mesh_study_disp_plot",
                    "max U (µm)",
                    &pts,
                    "element count",
                    "max U (µm)",
                    &StyledPlotConfig { height: 150.0, ..Default::default() },
                );
            });
        } else {
            ui.small("No mesh study executed on this session. External OCCT + Gmsh workers are required for live multi-level refinement.");
        }
    }

    fn draw_results_tab(&mut self, ui: &mut egui::Ui, t: &Tokens, density: Density) {
        ui_kit::card(ui, t, density, |ui| {
            ui.label(egui::RichText::new("ANALYSIS & CONVERGENCE STATUS").small().color(t.text_muted));
            match &self.analysis_status {
                AnalysisStatus::NoAnalysis => {
                    ui.label("No structural analysis run yet. Run via `run_structural_workflow` once OCCT + Gmsh are installed.");
                }
                AnalysisStatus::Current { geometry_hash, setup_hash } => {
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
            ui.add_space(4.0);
            ui.small("Note: Independent CalculiX (ccx) verification is not yet executed on hosts without ccx.");
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cad_panel_rebuilds_bracket_suppresses_feature_and_invalidates_analysis() {
        let mut panel = CadPanelState::new();
        assert_eq!(panel.doc.parts[0].features.len(), 3);
        panel.analysis_status = AnalysisStatus::Current {
            geometry_hash: panel.geometry_hash(),
            setup_hash: panel.setup_hash(),
        };
        assert!(!panel.analysis_status.is_stale());

        panel.l_bracket.base_length_m = 0.100;
        panel.rebuild_l_bracket().unwrap();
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
    fn cad_panel_persists_document_round_trip() {
        let mut panel = CadPanelState::new();
        let dir = std::env::temp_dir().join("blackbird_cad_panel_test");
        let path = dir.join("bracket.bbdoc.json");
        panel.save_document(&path).unwrap();
        panel.l_bracket.hole_count = 3;
        panel.rebuild_l_bracket().unwrap();
        assert_eq!(panel.doc.parts[0].features.len(), 4);

        panel.open_document(&path).unwrap();
        assert_eq!(panel.doc.parts[0].features.len(), 3);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
